#!/usr/bin/env python3
"""MuJoCo-LiDAR CUDA worker; socket fd 3 carries poses and world-frame returns.

Simulation/control stay in C++. All geometry is loaded once, then only current
poses cross the socket. CPU fallback is deliberately disabled.
"""
import contextlib
import socket
import struct
import sys


def receive(connection, size):
    data = bytearray()
    while len(data) < size:
        block = connection.recv(size - len(data))
        if not block:
            raise EOFError
        data.extend(block)
    return data


def main():
    import mujoco
    import numpy as np
    import warp as wp
    from mujoco_lidar import MjLidarWrapper

    wp.init()
    device = wp.get_device("cuda:0")
    if not device.is_cuda:
        raise RuntimeError("MID360 requires a CUDA GPU; CPU fallback is disabled")
    source = sys.argv[1]
    model = (
        mujoco.MjModel.from_binary_path(source[4:])
        if source.startswith("mjb:")
        else mujoco.MjModel.from_xml_path(source)
    )
    data = mujoco.MjData(model)
    site = model.site("mid360_site")
    angles = np.load(sys.argv[2])
    lidar = MjLidarWrapper(
        model, site_name="mid360_site", backend="warp", cutoff_dist=40.0,
        args={"device": "cuda:0", "geomgroup": np.array([1, 1, 1, 0, 0, 0], dtype=np.uint8),
              "bodyexclude": int(site.bodyid[0])},
    )
    connection = socket.socket(fileno=3)
    connection.sendall(struct.pack("<II", 0x4D494434, model.ngeom))
    print(f"MID360 GPU: Warp {wp.__version__}, {device.name} ({device.alias})", file=sys.stderr, flush=True)
    while True:
        try:
            cursor = struct.unpack("<Q", receive(connection, 8))[0]
            rays = struct.unpack("<I", receive(connection, 4))[0]
            if not 1 <= rays <= 24000:
                raise ValueError("Invalid ray count")
        except EOFError:
            return
        poses = np.frombuffer(receive(connection, (12 * model.ngeom + 12) * 8), dtype="<f8")
        data.geom_xpos[:] = poses[:3 * model.ngeom].reshape(-1, 3)
        data.geom_xmat[:] = poses[3 * model.ngeom:12 * model.ngeom].reshape(-1, 9)
        data.site_xpos[site.id] = poses[-12:-9]
        data.site_xmat[site.id] = poses[-9:]
        scan = angles[(int(cursor) + np.arange(rays)) % len(angles)]
        ranges = lidar.trace_rays(data, scan[:, 0], scan[:, 1])
        valid = (ranges >= .1) & (ranges <= 40.0)
        points = lidar.get_hit_points()[valid].astype(np.float64)
        points = points @ data.site_xmat[site.id].reshape(3, 3).T + data.site_xpos[site.id]
        connection.sendall(struct.pack("<I", len(points)) + points.astype("<f8").tobytes())
        connection.sendall(np.flatnonzero(valid).astype("<u4").tobytes())


if __name__ == "__main__":
    with contextlib.redirect_stdout(sys.stderr):
        main()
