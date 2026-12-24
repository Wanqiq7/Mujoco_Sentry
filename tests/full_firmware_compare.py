#!/usr/bin/env python3
"""Use as sentry-full-sim --firmware with FIRMWARE_A and FIRMWARE_B set to ELFs."""

from collections import Counter
from contextlib import contextmanager
from ctypes import sizeof
import os
import socket
import subprocess
import sys

from full_runtime_test import Input, Output


@contextmanager
def firmware(name):
    program = os.environ[name]
    print(f"{name}={program}", flush=True)
    host, child = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    with host, child:
        host.settimeout(5)
        fd = child.fileno()
        with subprocess.Popen([program, str(fd)], pass_fds=(fd,)) as process:
            child.close()
            try:
                yield host
                host.close()
                if process.wait(timeout=3):
                    raise RuntimeError(f"{name} exited with {process.returncode}")
            finally:
                if process.poll() is None:
                    process.kill()


def compare(step, a, b):
    def check(field, left, right):
        if left != right:
            raise ValueError(f"step {step} {field}: A={left} B={right}")

    def payload(channel, left, right, size):
        if size > len(left.bytes):
            raise ValueError(f"step {step} {channel} invalid size {size}")
        if left.bytes[:size] != right.bytes[:size]:
            for i in range(size):
                check(f"{channel}.bytes[{i}]", left.bytes[i], right.bytes[i])

    for field in ("magic", "version", "step", "time_us"):
        check(f"header.{field}", getattr(a.header, field), getattr(b.header, field))
    check("can_count", a.can_count, b.can_count)
    if a.can_count > len(a.can):
        raise ValueError(f"step {step} invalid can_count {a.can_count}")
    for i in range(a.can_count):
        left, right = a.can[i], b.can[i]
        for field in ("bus", "id", "type", "length"):
            check(f"can[{i}].{field}", getattr(left, field), getattr(right, field))
        payload(f"can[{i}]", left, right, left.length)
    for i, (left, right) in enumerate(zip(a.uart, b.uart)):
        check(f"uart[{i}].size", left.size, right.size)
        payload(f"uart[{i}]", left, right, left.size)


def forward(world):
    tasks = Counter()
    frames = steps = 0
    uart_bytes = [0] * 4
    with firmware("FIRMWARE_A") as a, firmware("FIRMWARE_B") as b:
        while packet := world.recv(sizeof(Input) + 1):
            if len(packet) != sizeof(Input):
                raise ValueError(f"step {steps} invalid Input size {len(packet)}")
            a.sendall(packet)
            b.sendall(packet)
            replies = []
            for name, peer in (("A", a), ("B", b)):
                raw = peer.recv(sizeof(Output) + 1)
                if len(raw) != sizeof(Output):
                    raise ValueError(f"step {steps} {name} invalid Output size {len(raw)}")
                replies.append(Output.from_buffer_copy(raw))
            left, right = replies
            compare(steps, left, right)
            # The world validates A's header against its request and drives the plant.
            world.sendall(bytes(left))
            tasks[left.tasks, right.tasks] += 1
            frames += left.can_count
            for i, port in enumerate(left.uart):
                uart_bytes[i] += port.size
            steps += 1
    print(f"Compared {steps} steps, {frames} CAN frames, UART bytes {uart_bytes}, "
          f"steps by task counts (A, B) {dict(tasks)}")


if __name__ == "__main__":
    with socket.socket(fileno=int(sys.argv[1])) as world:
        try:
            forward(world)
        except Exception as error:
            print(error, file=sys.stderr, flush=True)
            sys.exit(1)
