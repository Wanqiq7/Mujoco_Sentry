"""mjlab simulation + RewardManager, exposed at the RSL-RL VecEnv seam.

The explicit step sequence lets sensor-only delay and final submitted torque
history obey the MCU contract without delaying the current PVA reference.
"""

from typing import Any

import mujoco
import torch
from mjlab.managers.reward_manager import RewardManager, RewardTermCfg
from mjlab.sim import MujocoCfg, Simulation, SimulationCfg
from rsl_rl.env import VecEnv
from tensordict import TensorDict

from .contract import Contract
from .mdp import commands, events, observations, rewards, terminations


class PitchEnv(VecEnv):
    def __init__(self, model_path, robot, cfg, device="cuda:0", start_iteration=0):
        self.cfg = cfg
        self.robot = robot
        self.device = torch.device(device)
        self.num_envs = cfg["num_envs"]
        self.num_actions = 1
        self.step_dt = robot["dt_s"]
        self.max_episode_length_s = cfg["episode_s"]
        self.max_episode_length = round(self.max_episode_length_s / self.step_dt)
        self.stage = next(
            (s for s in cfg["stages"] if start_iteration < s["until"]), cfg["stages"][-1]
        )
        self.step_count = 0
        self.iteration_offset = start_iteration
        model = mujoco.MjModel.from_xml_path(str(model_path))
        simcfg = SimulationCfg(
            nconmax=1,
            njmax=128,
            mujoco=MujocoCfg(
                timestep=self.step_dt, iterations=80, tolerance=1e-9, disableflags=("contact",)
            ),
        )
        self.sim = Simulation(self.num_envs, simcfg, model=model, device=str(self.device))
        # mjlab exposes generated Warp tensor fields through its runtime DataBridge.
        self.data: Any = self.sim.data
        self.sim.expand_model_fields(events.FIELDS)
        self.qadr = int(model.joint(robot["joint"]).qposadr[0])
        self.vadr = int(model.joint(robot["joint"]).dofadr[0])
        self.body_id = model.body(robot["body"]).id
        self.site_id = model.site(robot["imu_site"]).id
        self.gyro_adr = int(model.sensor("gimbal_imu_gyro").adr[0])
        self.initial = torch.tensor(model.key_qpos[0], device=self.device, dtype=torch.float32)
        self.indices = torch.arange(self.num_envs, device=self.device)
        self.episode_length_buf = torch.zeros(self.num_envs, dtype=torch.long, device=self.device)
        self.command = torch.zeros(self.num_envs, device=self.device)
        self.previous_command = self.command.clone()
        self.command_queue = torch.zeros(self.num_envs, 3, device=self.device)
        self.sensor_queue = torch.zeros(self.num_envs, 3, 4, device=self.device)
        self.sensor_delay = self.episode_length_buf.clone()
        self.command_delay = self.episode_length_buf.clone()
        self.noise = torch.zeros(self.num_envs, 4, device=self.device)
        self.motor_gain = torch.ones_like(self.command)
        self.protocol_on = torch.zeros_like(self.command, dtype=torch.bool)
        self.failed = self.protocol_on.clone()
        self.commands = commands.Commands(self)
        contract = Contract.default()
        self.offset = torch.tensor(contract.offset, device=self.device)
        self.scale = torch.tensor(contract.scale, device=self.device)
        terms = {
            name: RewardTermCfg(
                func=getattr(rewards, name),
                weight=weight * (1 if name in ("angle", "velocity") else -1),
            )
            for name, weight in cfg["reward"].items()
        }
        self.reward_manager = RewardManager(terms, self)
        self.reset(self.indices)

    def reset(self, ids):
        self.sim.reset(ids)
        events.reset_physics(self, ids)
        self.data.qpos[ids] = self.initial
        low, high = self.robot["reference_rad"]
        q = torch.empty(len(ids), device=self.device).uniform_(low, high)
        c = self.robot["calibration"]
        self.data.qpos[ids, self.qadr] = c["cad_zero_rad"] + q / c["joint_sign"]
        self.data.qvel[ids] = 0
        if self.stage["randomization"] != "none":
            self.data.qvel[ids, self.vadr] = torch.empty_like(q).uniform_(-0.1, 0.1)
        self.data.ctrl[ids] = 0
        self.episode_length_buf[ids] = 0
        self.command[ids] = self.previous_command[ids] = 0
        self.command_queue[ids] = 0
        self.commands.reset(ids, q)
        self.sim.forward()
        self.truth = observations.truth(self)
        sample = events.sample_sensors(self)
        self.sensor_queue[ids] = sample[ids, None, :]
        self.reference = self.commands.get()

    def get_observations(self):
        value = observations.build(self)
        return TensorDict({"actor": value, "critic": value.clone()}, batch_size=[self.num_envs])

    def step(self, actions):
        iteration = self.iteration_offset + self.step_count // self.cfg["steps_per_env"]
        self.stage = next(
            (s for s in self.cfg["stages"] if iteration < s["until"]), self.cfg["stages"][-1]
        )
        self.step_count += 1
        action_invalid = ~torch.isfinite(actions).all(dim=1)
        self.previous_command.copy_(self.command)
        self.command = 2 * torch.nan_to_num(actions[:, 0]).clamp(-1, 1)
        self.command_queue[:, 1:] = self.command_queue[:, :-1].clone()
        self.command_queue[:, 0] = self.command
        applied = self.command_queue[self.indices, self.command_delay]
        p = self.robot["protocol"]
        low, high = p["torque_range_nm"]
        quantum = (high - low) / (2 ** p["torque_bits"] - 1)
        encoded = torch.floor((applied - low) / quantum + 0.5) * quantum + low
        applied = (torch.where(self.protocol_on, encoded, applied) * self.motor_gain).clamp(-2, 2)
        self.data.ctrl[:, 0] = applied * self.robot["calibration"]["joint_sign"]
        self.sim.step()
        self.sim.forward()  # current integrated pose, never the old xquat
        self.truth = observations.truth(self)
        self.episode_length_buf += 1
        self.commands.advance()
        self.reference = self.commands.get()
        self.failed = terminations.failure(self, action_invalid)
        reward = self.reward_manager.compute(self.step_dt).clone()
        timeout = self.episode_length_buf >= self.max_episode_length
        done = self.failed | timeout
        extras = {
            "time_outs": timeout,
            "log": {
                "pitch/failures": self.failed.float().mean(),
                "pitch/error_rad": (self.truth[:, 0] - self.reference[:, 0]).abs().mean(),
            },
        }
        self.sensor_queue[:, 1:] = self.sensor_queue[:, :-1].clone()
        self.sensor_queue[:, 0] = events.sample_sensors(self)
        ids = done.nonzero().flatten()
        if len(ids):
            extras["log"].update(self.reward_manager.reset(ids))
            self.reset(ids)
        return self.get_observations(), reward, done.long(), extras

    def close(self):
        pass
