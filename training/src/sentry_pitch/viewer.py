"""Interactive policy inspection using the independent CPU evaluation plant."""

import copy
import csv
import math
import os
import time
from dataclasses import dataclass
from queue import Empty, SimpleQueue
from typing import Any

import mujoco
import numpy as np

from .config import OUTPUT, json_write, read_config, robot_config, run_for_checkpoint, unique_dir
from .evaluate_cpu import TRACE_COLUMNS, TRACE_INDEX, CpuEpisode, cases_for
from .model import build_model, preflight, sensor_truth
from .policy import Policy


@dataclass
class Playback:
    paused: bool = False
    rate: float = 1.0
    quit: bool = False

    def key(self, key):
        if key == ord("P"):
            self.paused = not self.paused
        elif key in (ord("["), ord("-")):
            self.rate = max(0.125, self.rate / 2)
        elif key in (ord("]"), ord("=")):
            self.rate = min(8.0, self.rate * 2)
        elif key == ord("Q"):
            self.quit = True


def _figure(title, names, limits):
    figure = mujoco.MjvFigure()
    figure.title = title
    figure.xlabel = "simulation time (s)"
    figure.xformat = "%.1f"
    figure.flg_legend = True
    figure.flg_extend = False
    figure.gridsize[:] = [5, 5]
    figure.range[1] = limits
    figure.figurergba[:] = [0.08, 0.10, 0.14, 0.95]
    for index, name in enumerate(names):
        figure.linename[index] = name
        figure.linergb[index] = ([0.2, 0.9, 0.8], [1.0, 0.7, 0.2])[index]
    return figure


class DesktopViewer:
    def __init__(self, episode, keys):
        # Imported only for interactive play; help and headless checks need no DISPLAY.
        if os.name == "posix" and not os.environ.get("DISPLAY"):
            raise RuntimeError(
                "Pitch viewer needs a desktop DISPLAY; use --headless for a numeric check"
            )
        import mujoco.viewer

        # GUI perturbations and sliders only touch this display copy. The policy
        # plant always remains the exact evaluation model, including its fixture.
        self.model = copy.copy(episode.model)
        self.data = mujoco.MjData(self.model)
        self.reference_data = mujoco.MjData(self.model)
        mujoco.mj_copyData(self.data, self.model, episode.data)
        self.handle = mujoco.viewer.launch_passive(
            self.model,
            self.data,
            key_callback=keys.put,
            show_left_ui=False,
            show_right_ui=False,
        )
        self.pitch_body = self.model.body(episode.robot["body"]).id
        self.angle = _figure("Pitch angle (deg)", ("reference", "actual"), [-27, 37])
        self.torque = _figure("Pitch torque (N m)", ("submitted", "applied"), [-2.2, 2.2])
        self.focus()

    def focus(self):
        with self.handle.lock():
            self.handle.cam.lookat[:] = self.data.xpos[self.pitch_body]
            self.handle.cam.distance = 0.85
            self.handle.cam.azimuth = 110
            self.handle.cam.elevation = -18

    def is_running(self):
        return self.handle.is_running()

    def close(self):
        self.handle.close()

    def draw(self, episode, controls, policy_digest, episode_number):
        rows = episode.rows
        # Trace angles precede mj_step. The overlay and arrows show the resulting pose.
        ref = episode.current_reference()[0]
        actual = sensor_truth(episode.model, episode.data, episode.robot)[0]
        command = rows[-1][TRACE_INDEX["command_nm"]] if rows else 0.0
        applied = rows[-1][TRACE_INDEX["applied_nm"]] if rows else 0.0
        status = (
            "FAULT: " + episode.failure
            if episode.failure
            else ("COMPLETE" if episode.finished else "PAUSED" if controls.paused else "RUNNING")
        )
        with self.handle.lock():
            mujoco.mj_copyData(self.data, self.model, episode.data)
            self._reference_arrow(episode, ref)
        self._graphs(rows)
        viewport = self.handle.viewport
        if viewport is not None:
            height = max(120, viewport.height // 4)
            width = viewport.width // 2
            self.handle.set_figures(
                [
                    (mujoco.MjrRect(viewport.left, viewport.bottom, width, height), self.angle),
                    (
                        mujoco.MjrRect(
                            viewport.left + width, viewport.bottom, viewport.width - width, height
                        ),
                        self.torque,
                    ),
                ]
            )
        self.handle.set_texts(
            (
                None,
                None,
                (
                    "PITCH RL | CANDIDATE | visual inspection only\n"
                    f"{episode.case['name']}  |  {status}  |  episode {episode_number}\n"
                    f"t {episode.data.time:.3f} s  |  speed {controls.rate:g}x\n"
                    f"reference {math.degrees(ref):+.3f} deg  |  "
                    f"actual {math.degrees(actual):+.3f} deg\n"
                    f"error {math.degrees(ref - actual):+.3f} deg\n"
                    f"submitted {command:+.3f} N m  |  applied {applied:+.3f} N m\n"
                    f"policy {policy_digest[:16]}\n"
                    "P pause/resume | N step 1 ms | R reset | [ / ] speed | F focus | Q close\n"
                    "Mouse: orbit / pan / zoom. Cyan arrow: reference; gold: actual."
                ),
                None,
            )
        )
        self.handle.sync(state_only=True)

    def _reference_arrow(self, episode, reference):
        scene = self.handle.user_scn
        if scene is None:
            return
        scene.ngeom = 0
        mujoco.mj_copyData(self.reference_data, self.model, episode.data)
        c = episode.robot["calibration"]
        self.reference_data.qpos[episode.qadr] = (
            c["cad_zero_rad"] + (reference - c["world_offset_rad"]) / c["joint_sign"]
        )
        mujoco.mj_forward(self.model, self.reference_data)
        # Offset the two direction indicators above the housing. With a shared
        # origin the housing and the actual arrow obscure the reference.
        for data, height, color in (
            (self.reference_data, 0.095, [0.2, 0.9, 0.8, 1.0]),
            (self.data, 0.070, [1.0, 0.7, 0.2, 1.0]),
        ):
            geom = scene.geoms[scene.ngeom]
            start = data.xpos[self.pitch_body] + [0.0, -0.06, height]
            end = start + data.xmat[self.pitch_body].reshape(3, 3)[:, 0] * 0.22
            mujoco.mjv_initGeom(
                geom,
                mujoco.mjtGeom.mjGEOM_ARROW,
                np.zeros(3),
                np.zeros(3),
                np.eye(3).ravel(),
                np.array(color),
            )
            mujoco.mjv_connector(geom, mujoco.mjtGeom.mjGEOM_ARROW, 0.004, start, end)
            geom.emission = 0.5
            scene.ngeom += 1

    def _graphs(self, rows):
        if not rows:
            self.angle.linepnt[:] = 0
            self.torque.linepnt[:] = 0
            return
        # At most 750 points for a six-second window, below MuJoCo's figure limit.
        recent = np.asarray(rows[-6000::8])
        t = rows[-1][0]
        for figure, columns, scale in (
            (self.angle, ("ref_rad", "truth_rad"), 180 / math.pi),
            (self.torque, ("command_nm", "applied_nm"), 1),
        ):
            figure.range[0] = [max(0, t - 6), max(6, t)]
            for index, column in enumerate(columns):
                count = len(recent)
                figure.linepnt[index] = count
                figure.linedata[index, : 2 * count] = np.column_stack(
                    (recent[:, 0], recent[:, TRACE_INDEX[column]] * scale)
                ).ravel()


def _save_episode(directory, episode, number, reason):
    metrics, rows = episode.result()
    if episode.failure:
        reason = "fault"
    elif episode.finished:
        reason = "completed"
    result = {**metrics, "end_reason": reason, "episode": number}
    json_write(directory / f"episode_{number:03d}.json", result)
    with (directory / f"episode_{number:03d}.csv").open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(TRACE_COLUMNS)
        writer.writerows(rows)
    return result


def _interactive(episode, args, directory, digest):
    keys: SimpleQueue[int] = SimpleQueue()
    controls = Playback(args.paused, args.rate)
    viewer = DesktopViewer(episode, keys)
    results: list[dict[str, Any]] = []
    events: list[dict[str, Any]] = []
    last, budget = time.monotonic(), 0.0
    try:
        while viewer.is_running() and not controls.quit:
            started = time.monotonic()
            elapsed, last = started - last, started
            try:
                while True:
                    key = keys.get_nowait()
                    events.append({"key": key, "simulation_time_s": float(episode.data.time)})
                    if key == ord("R"):
                        results.append(_save_episode(directory, episode, len(results), "reset"))
                        episode.reset()
                    elif key == ord("N"):
                        controls.paused = True
                        episode.step()
                    else:
                        controls.key(key)
                    if key == ord("F"):
                        viewer.focus()
                    if key in map(ord, "PNR[]-="):
                        # Input applies at this frame's boundary. Never credit
                        # paused time on resume or merge queued N/R actions.
                        elapsed, budget = 0.0, 0.0
                    if controls.quit:
                        break
            except Empty:
                pass
            if controls.quit:
                break
            if controls.paused:
                budget = 0.0
            else:
                budget += elapsed * controls.rate
            count = int((budget + 1e-12) / episode.dt)
            for _ in range(count):
                if episode.finished:
                    break
                episode.step()
            budget = max(0.0, budget - count * episode.dt)
            viewer.draw(episode, controls, digest, len(results))
            if episode.failure:
                controls.paused = True
            elif episode.finished:
                if not args.loop:
                    break
                results.append(_save_episode(directory, episode, len(results), "completed"))
                episode.reset()
                budget = 0.0
            time.sleep(max(0.0, 1 / args.fps - (time.monotonic() - started)))
    finally:
        viewer.close()
        results.append(_save_episode(directory, episode, len(results), "closed"))
        json_write(directory / "controls.json", events)
    return results


def play(args):
    if not math.isfinite(args.duration) or args.duration < 0.001:
        raise ValueError("Play duration must contain at least one 1 ms step")
    if not math.isfinite(args.rate) or not 0.125 <= args.rate <= 8:
        raise ValueError("Play rate must be within 0.125 to 8")
    if not 1 <= args.fps <= 120:
        raise ValueError("Viewer fps must be within 1 to 120")
    if args.headless and (args.loop or args.paused):
        raise ValueError("Headless play cannot loop or wait for keyboard input")
    run = run_for_checkpoint(args.checkpoint)
    if run.parent != OUTPUT.resolve():
        raise ValueError("Playback checkpoint must be in this training workspace's output/pitch")
    if (run / "play").is_symlink():
        raise ValueError("Playback output directory must not be a symlink")
    policy = Policy.from_checkpoint(args.checkpoint.resolve(strict=True))
    robot = copy.deepcopy(policy.data["robot"])
    if args.robot_config:
        requested = robot_config(args.robot_config, args.robot_assets)
        if requested["calibration"] != robot["calibration"]:
            raise ValueError("Playback calibration differs from trained policy")
        robot = requested
    elif args.robot_assets:
        robot["assets"] = str(args.robot_assets.resolve(strict=True))
    config, _ = read_config(name="pitch_eval_suite.yaml")
    cases = {case["name"]: case for case in cases_for(config)}
    if args.case not in cases:
        raise ValueError(f"Unknown case {args.case!r}; choose from {', '.join(cases)}")
    directory = unique_dir(run / "play", "play")
    model, metadata = build_model(robot, directory / "models")
    check = preflight(model, robot)
    json_write(directory / "preflight.json", check)
    episode = CpuEpisode(model, robot, policy, cases[args.case], args.duration)
    print(f"PITCH_PLAY={directory}", flush=True)
    if args.headless:
        while not episode.finished:
            episode.step()
        results = [
            _save_episode(directory, episode, 0, "fault" if episode.failure else "completed")
        ]
    else:
        results = _interactive(episode, args, directory, policy.data["policy_sha256"])
    report = {
        "schema": 1,
        "kind": "policy_visualization",
        "directory": str(directory),
        "checkpoint": str(args.checkpoint.resolve()),
        "policy_sha256": policy.data["policy_sha256"],
        "adopted": False,
        "formal_acceptance": False,
        "backend": "native_cpu",
        "headless": args.headless,
        "physics_dt_s": episode.dt,
        "display_fps": args.fps,
        "initial_rate": args.rate,
        "model": metadata,
        "case": cases[args.case],
        "episodes": results,
    }
    json_write(directory / "pitch_play.json", report)
    return report
