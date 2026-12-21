#!/usr/bin/env python3
"""MuJoCo-LiDAR CUDA worker; socket fd 3 carries packed poses and range returns.

Simulation/control stay in C++. Active geometry is filtered once at startup and
traced on GPU via pre-allocated pinned buffers, SAH mesh BVHs, and CUDA Graphs
while reusing upstream mujoco_lidar ray-intersection functions. CPU fallback is
deliberately disabled.
"""
import contextlib
import socket
import struct
import sys

import mujoco
import numpy as np
import warp as wp
from mujoco_lidar.core_warp.kernels import (
    compute_oriented_box_aabb,
    ray_mesh_distance,
    trace_geom,
)

PROTOCOL_MAGIC = 0x4D494435  # "MID5"
MIN_RANGE = 0.1
MAX_RANGE = 40.0
MAX_RAYS = 24000


@wp.func
def read_pose_mat33(poses: wp.array(dtype=wp.float32), base: int) -> wp.mat33:
    return wp.mat33(
        poses[base + 3], poses[base + 4], poses[base + 5],
        poses[base + 6], poses[base + 7], poses[base + 8],
        poses[base + 9], poses[base + 10], poses[base + 11],
    )


@wp.kernel
def update_active_aabbs_kernel(
    geom_types: wp.array(dtype=wp.int32),
    geom_sizes: wp.array(dtype=wp.vec3),
    geom_aabb_center: wp.array(dtype=wp.vec3),
    geom_aabb_size: wp.array(dtype=wp.vec3),
    poses: wp.array(dtype=wp.float32),
    lowers: wp.array(dtype=wp.vec3),
    uppers: wp.array(dtype=wp.vec3),
):
    idx = wp.tid()
    base = idx * 12
    pos = wp.vec3(poses[base + 0], poses[base + 1], poses[base + 2])
    rot = read_pose_mat33(poses, base)
    geom_type = geom_types[idx]

    if geom_type == 0:
        plane_x = geom_sizes[idx][0]
        plane_y = geom_sizes[idx][1]
        if plane_x <= 0.0:
            plane_x = 1000.0
        if plane_y <= 0.0:
            plane_y = 1000.0
        lower, upper = compute_oriented_box_aabb(pos, wp.vec3(plane_x, plane_y, 1.0e-3), rot)
    else:
        aabb_center = pos + rot * geom_aabb_center[idx]
        lower, upper = compute_oriented_box_aabb(aabb_center, geom_aabb_size[idx], rot)

    eps = wp.vec3(1.0e-4, 1.0e-4, 1.0e-4)
    lowers[idx] = lower - eps
    uppers[idx] = upper + eps


@wp.kernel
def trace_active_bvh_kernel(
    n_active: int,
    bvh_id: wp.uint64,
    geom_types: wp.array(dtype=wp.int32),
    geom_sizes: wp.array(dtype=wp.vec3),
    geom_mesh_ids: wp.array(dtype=wp.int32),
    mesh_ids: wp.array(dtype=wp.uint64),
    poses: wp.array(dtype=wp.float32),
    local_dirs: wp.array(dtype=wp.vec3),
    params: wp.array(dtype=wp.int32),
    cutoff: float,
    min_range: float,
    distances: wp.array(dtype=wp.float32),
):
    ray_id = wp.tid()
    cursor = params[0]
    local_dir = local_dirs[cursor + ray_id]

    site_base = n_active * 12
    origin = wp.vec3(poses[site_base + 0], poses[site_base + 1], poses[site_base + 2])
    sensor_rot = read_pose_mat33(poses, site_base)
    ray_dir = wp.normalize(sensor_rot * local_dir)

    best = cutoff
    query = wp.bvh_query_ray(bvh_id, origin, ray_dir)
    idx = int(0)
    while wp.bvh_query_next(query, idx):
        geom_type = geom_types[idx]
        base = idx * 12
        pos = wp.vec3(poses[base + 0], poses[base + 1], poses[base + 2])
        rot = read_pose_mat33(poses, base)
        t = -1.0
        if geom_type == 1 or geom_type == 7:
            mesh_idx = geom_mesh_ids[idx]
            if mesh_idx >= 0:
                t = ray_mesh_distance(mesh_ids[mesh_idx], origin, ray_dir, pos, rot, best)
        else:
            t = trace_geom(geom_type, origin, ray_dir, pos, geom_sizes[idx], rot)
        if t >= 0.0 and t < best:
            best = t

    if best >= min_range and best < cutoff:
        distances[ray_id] = best
    else:
        distances[ray_id] = -1.0


def receive_into(connection, view):
    offset = 0
    total = len(view)
    while offset < total:
        n = connection.recv_into(view[offset:])
        if not n:
            raise EOFError
        offset += n


def build_hfield_mesh(model, hfield_id):
    nrow = model.hfield_nrow[hfield_id]
    ncol = model.hfield_ncol[hfield_id]
    adr = model.hfield_adr[hfield_id]
    data = model.hfield_data[adr : adr + nrow * ncol].reshape(nrow, ncol)
    size = model.hfield_size[hfield_id]
    rx, ry, ez = size[0], size[1], size[2]

    x = np.linspace(-rx, rx, ncol, dtype=np.float32)
    y = np.linspace(-ry, ry, nrow, dtype=np.float32)
    xx, yy = np.meshgrid(x, y)
    points = np.stack((xx, yy, data * ez), axis=-1).reshape(-1, 3).astype(np.float32)

    cells = np.arange((nrow - 1) * (ncol - 1), dtype=np.int32).reshape(nrow - 1, ncol - 1)
    row = cells // (ncol - 1)
    col = cells % (ncol - 1)
    v00 = row * ncol + col
    v10 = v00 + 1
    v01 = v00 + ncol
    v11 = v01 + 1
    faces = np.stack(
        (
            np.stack((v00, v10, v11), axis=-1),
            np.stack((v00, v11, v01), axis=-1),
        ),
        axis=2,
    ).reshape(-1, 3)
    return points, faces.astype(np.int32)


def make_warp_mesh(points, faces, device):
    pts_wp = wp.array(points, dtype=wp.vec3, device=device)
    idx_wp = wp.array(faces.reshape(-1), dtype=wp.int32, device=device)
    try:
        return wp.Mesh(
            points=pts_wp,
            indices=idx_wp,
            bvh_constructor="sah",
            bvh_leaf_size=1,
        )
    except TypeError:
        return wp.Mesh(points=pts_wp, indices=idx_wp)


def build_active_meshes(model, active_ids, active_types, device):
    geom_mesh_ids = np.full(len(active_ids), -1, dtype=np.int32)
    mesh_index = {}
    meshes = []
    for i, gid in enumerate(active_ids):
        gtype = int(active_types[i])
        data_id = int(model.geom_dataid[gid])
        if gtype not in (1, 7) or data_id < 0:
            continue
        key = (gtype, data_id)
        if key not in mesh_index:
            if gtype == 1:
                points, faces = build_hfield_mesh(model, data_id)
            else:
                vert_adr = model.mesh_vertadr[data_id]
                vert_num = model.mesh_vertnum[data_id]
                face_adr = model.mesh_faceadr[data_id]
                face_num = model.mesh_facenum[data_id]
                points = model.mesh_vert[vert_adr : vert_adr + vert_num].astype(np.float32)
                faces = model.mesh_face[face_adr : face_adr + face_num].astype(np.int32)
            mesh_index[key] = len(meshes)
            meshes.append(make_warp_mesh(points, faces, device))
        geom_mesh_ids[i] = mesh_index[key]
    return meshes, geom_mesh_ids


def main():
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
    site = model.site("mid360_site")
    bodyexclude = int(site.bodyid[0])
    geomgroup = np.array([1, 1, 1, 0, 0, 0], dtype=np.uint8)

    geom_types = model.geom_type.astype(np.int32).copy()
    geom_sizes = model.geom_size.astype(np.float32).copy()
    geom_aabb_center = model.geom_aabb[:, :3].astype(np.float32).copy()
    geom_aabb_size = model.geom_aabb[:, 3:].astype(np.float32).copy()
    cyl_caps = np.where((geom_types == 3) | (geom_types == 5))[0]
    geom_sizes[cyl_caps, 2] = geom_sizes[cyl_caps, 1]
    geom_sizes[cyl_caps, 1] = geom_sizes[cyl_caps, 0]
    planes = np.where(geom_types == 0)[0]
    geom_aabb_center[planes, :] = 0.0
    geom_aabb_size[planes, :] = geom_sizes[planes, :]

    if bodyexclude >= 0:
        geom_types[model.geom_bodyid == bodyexclude] = -1
    for group_id in range(mujoco.mjNGROUP):
        if not geomgroup[group_id]:
            geom_types[model.geom_group == group_id] = -1

    active_ids = np.flatnonzero(geom_types >= 0).astype(np.int32)
    n_active = int(len(active_ids))

    angles = np.load(sys.argv[2])
    n_angles = int(len(angles))
    if n_angles < MAX_RAYS:
        raise ValueError("Invalid MID360 pattern size")
    theta = angles[:, 0].astype(np.float32)
    phi = angles[:, 1].astype(np.float32)
    cos_phi = np.cos(phi)
    dirs = np.stack(
        (cos_phi * np.cos(theta), cos_phi * np.sin(theta), np.sin(phi)), axis=-1
    ).astype(np.float32)
    # Wrap tail by MAX_RAYS so cursor + ray_id is always a direct contiguous read.
    local_dirs_d = wp.array(
        np.concatenate((dirs, dirs[:MAX_RAYS]), axis=0), dtype=wp.vec3, device=device
    )

    if n_active > 0:
        active_types = geom_types[active_ids]
        a_types = wp.array(active_types, dtype=wp.int32, device=device)
        a_sizes = wp.array(geom_sizes[active_ids], dtype=wp.vec3, device=device)
        a_aabb_c = wp.array(geom_aabb_center[active_ids], dtype=wp.vec3, device=device)
        a_aabb_s = wp.array(geom_aabb_size[active_ids], dtype=wp.vec3, device=device)
        meshes, active_mesh_ids = build_active_meshes(model, active_ids, active_types, device)
        a_mesh_ids = wp.array(active_mesh_ids, dtype=wp.int32, device=device)
        mesh_ids = wp.array(
            np.array([mesh.id for mesh in meshes], dtype=np.uint64),
            dtype=wp.uint64,
            device=device,
        )
        lowers_d = wp.zeros(n_active, dtype=wp.vec3, device=device)
        uppers_d = wp.zeros(n_active, dtype=wp.vec3, device=device)
        bvh = wp.Bvh(lowers_d, uppers_d)
        bvh_built = False
    else:
        meshes = []
        bvh = None
        bvh_built = True

    pose_floats = (n_active + 1) * 12
    poses_h = wp.zeros(pose_floats, dtype=wp.float32, device="cpu", pinned=True)
    poses_d = wp.zeros(pose_floats, dtype=wp.float32, device=device)
    poses_view = memoryview(poses_h.numpy()).cast("B")

    params_h = wp.zeros(1, dtype=wp.int32, device="cpu", pinned=True)
    params_d = wp.zeros(1, dtype=wp.int32, device=device)
    params_np = params_h.numpy()

    plans = {}

    def get_plan(rays):
        plan = plans.get(rays)
        if plan is not None:
            return plan
        dist_d = wp.zeros(rays, dtype=wp.float32, device=device)
        dist_h = wp.zeros(rays, dtype=wp.float32, device="cpu", pinned=True)
        reply_buf = bytearray(12 + rays * 4)
        reply_view = memoryview(reply_buf)
        dist_bytes = memoryview(dist_h.numpy()).cast("B")
        plan = {
            "dist_d": dist_d,
            "dist_h": dist_h,
            "dist_bytes": dist_bytes,
            "reply_buf": reply_buf,
            "reply_view": reply_view,
            "graph": None,
            "graph_tried": False,
        }
        plans[rays] = plan
        return plan

    def launch_scan(rays, plan):
        wp.copy(poses_d, poses_h)
        wp.copy(params_d, params_h)
        wp.launch(
            update_active_aabbs_kernel,
            dim=n_active,
            inputs=[a_types, a_sizes, a_aabb_c, a_aabb_s, poses_d, lowers_d, uppers_d],
            device=device,
        )
        bvh.refit()
        wp.launch(
            trace_active_bvh_kernel,
            dim=rays,
            inputs=[
                n_active,
                bvh.id,
                a_types,
                a_sizes,
                a_mesh_ids,
                mesh_ids,
                poses_d,
                local_dirs_d,
                params_d,
                MAX_RANGE,
                MIN_RANGE,
                plan["dist_d"],
            ],
            device=device,
        )
        wp.copy(plan["dist_h"], plan["dist_d"])

    connection = socket.socket(fileno=3)
    handshake = (
        struct.pack("<III", PROTOCOL_MAGIC, model.ngeom, n_active)
        + active_ids.astype("<i4").tobytes()
    )
    connection.sendall(handshake)
    print(
        f"MID360 GPU: Warp {wp.__version__}, {device.name} ({device.alias}), "
        f"active geoms {n_active}/{model.ngeom}",
        file=sys.stderr,
        flush=True,
    )

    header_buf = bytearray(20)
    header_view = memoryview(header_buf)
    try:
        while True:
            receive_into(connection, header_view)
            epoch, cursor, rays = struct.unpack("<QQI", header_buf)
            if not 1 <= rays <= MAX_RAYS:
                raise ValueError(f"Invalid ray count: {rays}")
            receive_into(connection, poses_view)

            plan = get_plan(rays)
            if n_active == 0:
                plan["dist_h"].numpy().fill(-1.0)
            else:
                params_np[0] = int(cursor % n_angles)
                if not bvh_built:
                    wp.copy(poses_d, poses_h)
                    wp.launch(
                        update_active_aabbs_kernel,
                        dim=n_active,
                        inputs=[a_types, a_sizes, a_aabb_c, a_aabb_s, poses_d, lowers_d, uppers_d],
                        device=device,
                    )
                    bvh.rebuild()
                    bvh_built = True
                    launch_scan(rays, plan)
                    wp.synchronize_device(device)
                elif plan["graph"] is not None:
                    wp.capture_launch(plan["graph"])
                    wp.synchronize_device(device)
                else:
                    if not plan["graph_tried"]:
                        plan["graph_tried"] = True
                        launch_scan(rays, plan)
                        wp.synchronize_device(device)
                        try:
                            with wp.ScopedCapture(device=device) as capture:
                                launch_scan(rays, plan)
                            plan["graph"] = capture.graph
                        except Exception:
                            plan["graph"] = None
                    else:
                        launch_scan(rays, plan)
                        wp.synchronize_device(device)

            struct.pack_into("<QI", plan["reply_buf"], 0, epoch, rays)
            plan["reply_view"][12:] = plan["dist_bytes"]
            connection.sendall(plan["reply_buf"])
    except (EOFError, BrokenPipeError, ConnectionResetError):
        return


if __name__ == "__main__":
    with contextlib.redirect_stdout(sys.stderr):
        main()
