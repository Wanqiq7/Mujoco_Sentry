"""Exercise the actual generated firmware through the public virtual hardware boundary."""
from pathlib import Path
import csv
import ctypes as c
import math
import socket
import subprocess
import sys
import tempfile
import time
import unittest


class Header(c.Structure):
    _fields_ = [("magic", c.c_uint32), ("version", c.c_uint32),
                ("step", c.c_uint64), ("time_us", c.c_uint64)]


class Frame(c.Structure):
    _fields_ = [("id", c.c_uint32), ("bus", c.c_uint8), ("type", c.c_uint8),
                ("length", c.c_uint8), ("bytes", c.c_uint8 * 8)]


class Serial(c.Structure):
    _fields_ = [("size", c.c_uint32), ("bytes", c.c_uint8 * 1024)]


class Input(c.Structure):
    _fields_ = [("header", Header), ("gyro", c.c_double * 3), ("acc", c.c_double * 3),
                ("can_count", c.c_uint32), ("can", Frame * 128), ("uart", Serial * 4)]


class Output(c.Structure):
    _fields_ = [("header", Header), ("tasks", c.c_uint32), ("can_count", c.c_uint32),
                ("can", Frame * 128), ("uart", Serial * 4)]


class FullRuntime(unittest.TestCase):
    def test_closed_loop_repeat_and_restart(self):
        with tempfile.TemporaryDirectory(prefix="full-runtime-check-") as folder:
            work = Path(folder)
            script = work / "receiver.yaml"
            script.write_text(
                "- {step: 0, switch-c: 1024}\n"
                "- {step: 1600, switch-c: 1694}\n"
                "- {step: 4300, switch-c: 353}\n"
                "- {step: 4700, switch-c: 1024}\n"
                "- {step: 4900, online: false}\n"
            )
            trajectories = []
            for epoch in range(2):
                output = work / f"epoch-{epoch}.csv"
                with (work / f"epoch-{epoch}.log").open("w+") as log:
                    result = subprocess.run(
                        [str(WORLD), "--assets", str(ROOT / "assets"),
                         "--wiring", str(ROOT / "config/virtual_mc02.yaml"),
                         "--receiver-script", str(script),
                         "--csv", str(output), "--steps", "5500"],
                        stdout=log, stderr=log, timeout=30,
                    )
                    log.seek(0)
                    self.assertEqual(result.returncode, 0, log.read())
                with output.open() as stream:
                    rows = list(csv.DictReader(stream))
                self.assertEqual(len(rows), 5500)
                self.assertTrue(all(math.isfinite(float(v)) for r in rows for v in r.values()))
                self.assertGreaterEqual(int(rows[-1]["tasks"]), 10)
                self.assertTrue(all(int(r["can_tx"]) > 0 for r in rows[1500:]))
                active = rows[2500:4200]
                for side in ("left", "right"):
                    rpm = sum(float(r[f"{side}_rpm"]) for r in active) / len(active)
                    self.assertGreater(rpm, 5500)
                    self.assertLess(rpm, 6500)
                # Without vision advice AUTO_AIM may hold the feeder position
                # with small correction torques, but must not drive a shot.
                self.assertTrue(all(abs(float(r["feeder_torque"])) < .001 for r in active))
                patrol = rows[4350:4700]
                self.assertTrue(all(float(r["feeder_torque"]) == 0 for r in patrol))
                for side in ("left", "right"):
                    # SAFE requests zero speed; the simulated rotor retains
                    # inertia, so verify braking rather than an instant stop.
                    self.assertTrue(all(float(r[f"{side}_torque"]) *
                                        float(r[f"{side}_rpm"]) <= 0 for r in patrol))
                    rpm = sum(abs(float(r[f"{side}_rpm"])) for r in rows[4600:4700]) / 100
                    ready_rpm = sum(abs(float(r[f"{side}_rpm"])) for r in active) / len(active)
                    self.assertLess(rpm, .8 * ready_rpm, "SC up must brake the friction wheels")
                for r in rows[5200:]:
                    for name in ("left_torque", "right_torque", "feeder_torque"):
                        self.assertAlmostEqual(float(r[name]), 0, places=12)
                trajectories.append(rows)
            # Replacing both processes reconstructs all static application state.
            self.assertEqual(trajectories[0], trajectories[1])

    def test_protocol_pause_and_fail_closed(self):
        def run(paused):
            a, b = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
            with a, b:
                a.settimeout(3)
                p = subprocess.Popen([str(FIRMWARE), str(b.fileno())], pass_fds=(b.fileno(),),
                                     stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL,
                                     stderr=subprocess.DEVNULL)
                b.close()
                replies = []
                try:
                    for n in range(1500):
                        if paused and n in (600, 1200):
                            time.sleep(0.03)
                        msg = Input()
                        msg.header = Header(0x53494C31, 1, n, n*1000)
                        msg.acc[2] = 9.80665
                        a.sendall(bytes(msg))
                        raw = a.recv(16384)
                        self.assertEqual(len(raw), c.sizeof(Output))
                        reply = Output.from_buffer_copy(raw)
                        self.assertEqual(reply.header.time_us, n*1000)
                        replies.append(raw)
                    # Duplicate a step: the child must terminate, rather than advance.
                    a.sendall(bytes(msg))
                    self.assertEqual(a.recv(16384), b"")
                    self.assertEqual(p.wait(timeout=3), 1)
                finally:
                    a.close()
                    if p.poll() is None:
                        p.kill()
                    p.wait(timeout=3)
                return replies
        self.assertEqual(run(False), run(True))


if __name__ == "__main__":
    WORLD = Path(sys.argv.pop(1)).resolve()
    FIRMWARE = WORLD.with_name("sentry-firmware")
    ROOT = Path(__file__).resolve().parents[1]
    unittest.main()
