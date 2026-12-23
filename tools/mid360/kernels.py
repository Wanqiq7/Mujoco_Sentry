"""Warp kernels used only to build the native MID360 module. See assets/lidar/SOURCE."""

import warp as wp
from mujoco_lidar.core_warp.kernels import compute_oriented_box_aabb, ray_mesh_distance, trace_geom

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
