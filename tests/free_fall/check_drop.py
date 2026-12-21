"""Isolated checks for a passive MuJoCo ball, with no robot or hardware dependencies."""

from contextlib import contextmanager
import socket
import subprocess
import sys
import time
import unittest


@contextmanager
def drop():
    parent, child = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    with parent, child:
        parent.settimeout(3)
        with subprocess.Popen([BALL], stdin=child) as process:
            child.close()
            try:
                yield parent, process
            finally:
                parent.close()
                try:
                    process.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    process.kill()
                    raise


def sample(sock, command):
    sock.sendall(command)
    elapsed, height, speed = map(float, sock.recv(128).split())
    return elapsed, height, speed


class DropTest(unittest.TestCase):
    def test_pause_and_step(self):
        with drop() as (sock, process):
            self.assertEqual(sample(sock, b"?"), (0, 2, 0))
            first = sample(sock, b"+")
            self.assertAlmostEqual(first[0], 0.001, places=12)
            time.sleep(0.05)
            self.assertEqual(sample(sock, b"?"), first)
            self.assertAlmostEqual(sample(sock, b"+")[0], 0.002, places=12)
        self.assertEqual(process.returncode, 0)

    def test_repeat_drop(self):
        def trajectory(paced):
            with drop() as (sock, process):
                self.assertEqual(sample(sock, b"?"), (0, 2, 0))
                samples = []
                for n in range(1, 501):
                    if paced and n % 25 == 0:
                        time.sleep(0.002)
                    t, z, v = sample(sock, b"+")
                    # Semi-implicit Euler uses the updated velocity for each step.
                    self.assertAlmostEqual(t, n * 0.001, places=12)
                    self.assertAlmostEqual(v, -9.81 * t, places=11)
                    self.assertAlmostEqual(z, 2 - 9.81 * 0.001**2 * n * (n + 1) / 2, places=11)
                    samples.append((t, z, v))
            self.assertEqual(process.returncode, 0)
            return samples

        self.assertEqual(trajectory(False), trajectory(True))

    def test_reset_mid_drop(self):
        with drop() as (sock, old):
            first = sample(sock, b"+")
            for _ in range(99):
                sample(sock, b"+")
            self.assertAlmostEqual(sample(sock, b"?")[0], 0.1, places=12)
        self.assertEqual(old.returncode, 0)
        with drop() as (sock, fresh):
            self.assertEqual(sample(sock, b"?"), (0, 2, 0))
            self.assertEqual(sample(sock, b"+"), first)
        self.assertEqual(fresh.returncode, 0)

    def test_invalid_request(self):
        for request in (b"x", b"++"):
            with self.subTest(request=request), drop() as (sock, process):
                sock.sendall(request)
                self.assertEqual(sock.recv(128), b"")
                self.assertEqual(process.wait(timeout=3), 2)


if __name__ == "__main__":
    BALL = sys.argv.pop(1)
    unittest.main()
