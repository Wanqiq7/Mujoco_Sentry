import torch


class Commands:
    def __init__(self, env):
        self.env = env
        self.start = torch.zeros(env.num_envs, device=env.device)
        self.goal = self.start.clone()
        self.elapsed = self.start.clone()
        self.duration = torch.ones_like(self.start)
        self.hold = self.start.clone()
        self.sine = torch.zeros(env.num_envs, dtype=torch.bool, device=env.device)
        self.episode_time = self.start.clone()
        self.initial = self.start.clone()

    def reset(self, ids, position):
        self.start[ids] = position
        self.elapsed[ids] = 0
        self.sine[ids] = (
            (torch.rand(len(ids), device=self.env.device) < 0.25)
            if self.env.stage["task"] == "continuous"
            else False
        )
        self.episode_time[ids] = 0
        self.initial[ids] = position
        self.new_goal(ids)

    def new_goal(self, ids):
        low, high = self.env.robot["reference_rad"]
        goal = torch.empty(len(ids), device=self.env.device).uniform_(low, high)
        if self.env.stage["task"] == "nearby":
            goal = self.start[ids] + torch.empty_like(goal).uniform_(-0.08726646, 0.08726646)
        self.goal[ids] = goal.clamp(low, high)
        distance = (self.goal[ids] - self.start[ids]).abs()
        self.duration[ids] = torch.maximum(
            1.875 * distance / 2, torch.sqrt(5.774 * distance / 20)
        ).clamp_min(0.2)
        self.hold[ids] = 0.5 if self.env.stage["task"] != "continuous" else 0.05

    def advance(self):
        self.elapsed += self.env.step_dt
        self.episode_time += self.env.step_dt
        done = self.elapsed >= self.duration + self.hold
        ids = done.nonzero().flatten()
        if len(ids):
            self.start[ids] = self.goal[ids]
            self.elapsed[ids] = 0
            self.new_goal(ids)

    def get(self):
        u = (self.elapsed / self.duration).clamp(0, 1)
        delta = self.goal - self.start
        p = self.start + delta * (10 * u**3 - 15 * u**4 + 6 * u**5)
        v = delta * (30 * u * u - 60 * u**3 + 30 * u**4) / self.duration
        a = delta * (60 * u - 180 * u * u + 120 * u**3) / (self.duration * self.duration)
        low, high = self.env.robot["reference_rad"]
        center, amplitude = (high + low) / 2, (high - low) / 2
        intro_u = self.episode_time.clamp(0, 1)
        ramp_u = ((self.episode_time - 1) / 3).clamp(0, 1)
        ramp = 10 * ramp_u**3 - 15 * ramp_u**4 + 6 * ramp_u**5
        rd = (30 * ramp_u**2 - 60 * ramp_u**3 + 30 * ramp_u**4) / 3
        rdd = (60 * ramp_u - 180 * ramp_u**2 + 120 * ramp_u**3) / 9
        phase = (self.episode_time - 1).clamp_min(0) * (2 * 3.141592653589793 * 0.55)
        w = 2 * 3.141592653589793 * 0.55
        sine_p = center + amplitude * ramp * torch.sin(phase)
        sine_v = amplitude * (rd * torch.sin(phase) + ramp * w * torch.cos(phase))
        sine_a = amplitude * (
            rdd * torch.sin(phase) + 2 * rd * w * torch.cos(phase) - ramp * w * w * torch.sin(phase)
        )
        difference = center - self.initial
        sine_p = torch.where(
            self.episode_time < 1,
            self.initial + difference * (10 * intro_u**3 - 15 * intro_u**4 + 6 * intro_u**5),
            sine_p,
        )
        sine_v = torch.where(
            self.episode_time < 1,
            difference * (30 * intro_u**2 - 60 * intro_u**3 + 30 * intro_u**4),
            sine_v,
        )
        sine_a = torch.where(
            self.episode_time < 1,
            difference * (60 * intro_u - 180 * intro_u**2 + 120 * intro_u**3),
            sine_a,
        )
        p, v, a = (
            torch.where(self.sine, value, original)
            for value, original in ((sine_p, p), (sine_v, v), (sine_a, a))
        )
        return torch.stack((p + self.env.robot["calibration"]["world_offset_rad"], v, a), dim=-1)
