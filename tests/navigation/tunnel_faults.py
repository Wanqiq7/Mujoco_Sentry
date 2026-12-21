"""Run the simulation sequencer and adapter against a stepped native Session.

Only the ROS transport, posture feedback and action server are simulated here.
No commands are published on a ROS graph. All times are simulation seconds.
"""
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import time
from types import SimpleNamespace
from unittest.mock import Mock, patch

from tunnel_run import ROOT
sys.path.insert(0, str(ROOT / "ros"))
from mujoco_cmd_adapter import MujocoCmdAdapter
from mujoco_tunnel_navigation import MujocoTunnelNavigation
from sentry_sim_runtime import tunnel_navigation as nav
from sentry_sim_runtime.tunnel_geometry import PassageTunnel

TUNNEL = PassageTunnel(12.25, 16.9, 12.85, 16.4, 13.478719, 13.828719, 13.05, 13.8,
                        heading_offsets=(math.pi/4, math.pi/4), center_override=13.41)
SCENARIOS = ("waiting", "moving", "delay", "alignment", "fault", "stale", "pose_loss",
             "inside_loss", "pause", "pause_cancel", "cancel", "reset", "reset_late")


def step(proc, op, values=(0., 0., 0.)):
    print(op, *values, file=proc.stdin, flush=True)
    return tuple(map(float, proc.stdout.readline().split()))


def adapter(now, commands):
    node = object.__new__(MujocoCmdAdapter)
    node._publisher = SimpleNamespace(publish=commands.append)
    node._passage_active = node._stamped = False
    node._input_frame = "base_link"
    node._now_seconds = now
    return node


def exercise(proc, case):
    state = step(proc, "reset", (.35 if case == "moving" else 0., 0., 0.))
    node = object.__new__(MujocoTunnelNavigation)
    node._now = lambda: state[0]
    node.get_clock = lambda: SimpleNamespace(now=lambda: nav.rclpy.time.Time(seconds=state[0]))
    node.get_logger = Mock()
    node._goal_lock = Mock()
    node._speed = 0.
    node._passage_speed, node._recovery_max_speed = 1.5, 2.
    node.tunnels = {"home_left": TUNNEL}
    requests, rows, commands = [], [], []
    bridge = adapter(node._now, commands)
    node._passage_active = False
    node._gimbal = None
    node._passage_owner = SimpleNamespace(publish=bridge._passage_owner)
    node._passage_pub = SimpleNamespace(publish=bridge._passage_callback)
    node._request_posture = lambda fold: requests.append([state[0], fold])
    goal = Mock(request=nav.NavigateToPose.Goal(), is_cancel_requested=False)
    goal.request.pose.header.frame_id = "map"
    target = goal.request.pose.pose.position
    target.x, target.y = 17.1, 13.41
    stamp_loss = None
    released = None
    pause_ok = None
    resetting = case in ("reset", "reset_late")
    late = None
    epoch = "run1"

    def observe():
        nonlocal stamp_loss, released
        t, x, y, yaw, vx, vy, *_ = state
        pose = nav.Odometry().pose.pose
        pose.position.x, pose.position.y = x, y
        pose.orientation.w, pose.orientation.z = math.cos(yaw/2), math.sin(yaw/2)
        if case != "pose_loss" or t < 1.14:
            node._truth = pose
        node._speed = math.hypot(vx, vy)
        if case == "stale" and t >= 1.14:
            return
        ready = t >= (4.2 if case == "delay" else 2.2)
        if case == "inside_loss" and x > 12.87:
            stamp_loss = stamp_loss or t
            ready = False
        if case == "alignment":
            feedback_offset = -.4
        else:
            feedback_offset = -math.pi/4
        if ready and released is None:
            released = t
        feedback = dict(target="folded", ready=ready, front_yaw_in_chassis=feedback_offset,
                        folded_front_yaw_in_chassis=feedback_offset,
                        sim_time_s=t, sim_epoch=epoch,
                        fault="injected" if case == "fault" and t >= 1.14 else "")
        message = SimpleNamespace(data=json.dumps(feedback))
        with patch.dict(os.environ, SENTRY_SIM_EPOCH=epoch):
            node._gimbal_cb(message)

    def tick(_interval):
        nonlocal state, pause_ok
        if state[0] > 7:
            raise RuntimeError("fixture exceeded time limit")
        if case in ("pause", "pause_cancel") and pause_ok is None and state[0] >= 1.12:
            pause_ok = all(step(proc, "pause")[:8] == state[:8] for _ in range(5))
            if case == "pause_cancel":
                goal.is_cancel_requested = True
                return  # Process cancellation without advancing the clock.
        command = commands[-1] if commands else None
        values = (command.linear.x, command.linear.y, command.angular.z) if command else None
        commands.clear()
        rows.append([*state, values])
        state = step(proc, "command", values) if values else step(proc, "silence")
        observe()
        if case == "cancel" and state[0] >= 1.12:
            goal.is_cancel_requested = True
        finish_time = 1.72 if case in ("stale", "pose_loss") else 1.30
        if state[0] >= finish_time and state[1] >= 12.95:
            goal.is_cancel_requested = True

    observe()

    # Simulate transport shutdown during the active wait, without a goal cancel.
    def running():
        return not resetting or state[0] < 1.12

    with patch.object(nav.time, "sleep", tick), patch.object(nav.rclpy, "ok", running):
        result = node._execute(goal)
    abort = state[0]
    if resetting:
        commands.clear()
        state = step(proc, "reset")
        bridge = adapter(node._now, commands)
        if case == "reset_late":
            packet = dict(node._gimbal, ready=True, sim_time_s=abort)
            epoch = "run2"
            node._gimbal = None
            node._last_posture_stamp = 0.
            with patch.dict(os.environ, SENTRY_SIM_EPOCH=epoch):
                node._gimbal_cb(SimpleNamespace(data=json.dumps(packet)))
            late = dict(packet=packet, received_s=state[0], accepted=node._gimbal is not None)
    # Separate motion after termination from the active task, also across reset.
    at_terminal = len(rows)
    for _ in range(50):
        tick(.02)
    if released is not None and released > abort:
        released = None
    crossing = next((r[0] for r in rows[:at_terminal] if r[8] >= 12.85), None)
    before = [r for r in rows if released is None or r[0] <= released]
    stop = next((r for r in rows[at_terminal:] if math.hypot(r[4], r[5]) < .1), None)
    restarted = any(r[-1] and any(r[-1]) for r in rows[at_terminal:])
    return dict(case=case, late_feedback=late, post_terminal_motion_request=restarted,
                release_s=released, crossing_s=crossing, lost_s=stamp_loss,
                min_before_m=min(12.85-r[8] for r in before), start=rows[0][:6],
                before_release=before[-1][:6], pause_ok=pause_ok, terminal=result.error_msg,
                terminal_s=abort, stop=stop[:6] if stop else None, end=rows[-1][:6],
                recovery_s=round(crossing-released, 4) if crossing and released else None,
                first_stop_request=next((r[0] for r in rows[at_terminal:] if r[-1] == (0., 0., 0.)), None),
                post_terminal_index=at_terminal, requests=requests, rows=rows)


def main():
    out = ROOT / "output" / f"faults-{time.time_ns()}"
    out.mkdir()
    print(out, flush=True)
    cmd = [ROOT / "build/sentry-tunnel-brake-check", "--assets", ROOT / "assets",
           "--config", ROOT / "config/simulation.yaml", "--scene", "rmuc-2026",
           "--xml", out / "model.xml", "--rebuild-xml", "--no-lidar", "--headless",
           "--spawn-x", "12.77", "--spawn-y", "13.48", "--spawn-z", ".08",
           "--spawn-yaw", str(math.pi/2)]
    with subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True) as proc:
        try:
            failed = []
            for case in SCENARIOS:
                result = exercise(proc, case)
                (out / f"{case}.json").write_text(json.dumps(result))
                expected_entry = case not in ("pause_cancel", "cancel", "reset", "reset_late")
                if ((case.startswith("pause") and result["pause_ok"] is not True)
                        or result["post_terminal_motion_request"]
                        or (case == "reset_late" and result["late_feedback"]["accepted"])
                        or bool(result["crossing_s"]) != expected_entry
                        or (expected_entry and result["release_s"] is not None
                            and result["release_s"] <= result["crossing_s"])
                        or result["stop"] is None or math.hypot(*result["end"][4:6]) >= .1):
                    failed.append(case)
                print(case, result["terminal"], result["crossing_s"], result["min_before_m"], flush=True)
        finally:
            proc.stdin.close()
    print("failed", failed)
    return proc.returncode or int(bool(failed))


if __name__ == "__main__":
    raise SystemExit(main())
