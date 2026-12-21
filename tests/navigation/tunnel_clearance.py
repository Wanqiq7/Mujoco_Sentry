"""Read-only distance replay. Run the CLI with the MuJoCo 4.1 Python bindings."""
import argparse
from bisect import bisect_left
import hashlib
import json
from itertools import product
import math
from pathlib import Path
from xml.etree import ElementTree as ET

from tunnel_contacts import PORTALS, report


# Index into the pinned collision OBJ. The two triangles share a diagonal.
MESH_SHA = "6783417152c46c4ec03b8a00ceb15eeaf3509937bfd3d054cbbad8bc4bc756b3"
UNDER = {"home_left": 5504, "lower_right": 5536, "upper_right": 449, "lower_left": 2313}
JOINTS = ["360_ref_ref1_frame", *(f"yaw_joint{i}" for i in range(1, 6))]


def roof_box(vertices):
    """Recover the finite rectangular underside, omitting the flex radius."""
    a, c, b, d = sorted(set(map(tuple, vertices)))
    if a[0] != c[0] or b[0] != d[0] or a[1:] != b[1:] or c[1:] != d[1:]:
        raise ValueError("roof no longer a rectangle tilted about X")
    return (*[(u + v) / 2 for u, v in zip(a, d)],
            math.atan2(c[2] - a[2], c[1] - a[1]), (b[0] - a[0]) / 2,
            math.dist(a, c) / 2)


def corner_gap_mm(vertex, face, radius):
    x, y, z, tilt, width, height = face
    dx, dy, dz = (a - b for a, b in zip(vertex, (x, y, z)))
    if abs(dx) > width or abs(dy * math.cos(tilt) + dz * math.sin(tilt)) > height:
        return None
    return 1000 * (dy * math.sin(tilt) - dz * math.cos(tilt) - radius)


def mid360_check(m, d, face, radius):
    # Independent check using only the eight transformed housing corners.
    box = m.geom("MID360_world_collision")
    R = d.geom_xmat[box.id].reshape(3, 3)
    points = [d.geom_xpos[box.id] + R @ (box.size * s) for s in product((-1, 1), repeat=3)]
    valid = [(v, p.tolist()) for p in points if (v := corner_gap_mm(p, face, radius)) is not None]
    if valid:
        gap, point = min(valid)
        return dict(mm=gap, xyz=point)


def underside(mesh, name):
    if hashlib.sha256(mesh.read_bytes()).hexdigest() != MESH_SHA:
        raise ValueError("collision mesh changed, resurvey the underside")
    vertices, points = [], []
    face = 0
    with mesh.open() as source:
        for line in source:
            if line.startswith("v "):
                vertices.append(tuple(map(float, line.split()[1:])))
            if line.startswith("f "):
                if face in (UNDER[name], UNDER[name] + 1):
                    points.extend(vertices[int(i) - 1] for i in line.split()[1:])
                face += 1
                if face > UNDER[name] + 1:
                    break
    return roof_box(points)


def shape_model(xml, name):
    """Use an isolated kinematic copy. The underside is the actual finite face.
    Its back is extended 10 cm upward exactly as in the original box survey.
    """
    import mujoco as mj
    root = ET.parse(xml)
    world = root.find("worldbody")
    for node in root.iterfind(".//*[@file]"):
        node.set("file", str((xml.parent / node.get("file")).resolve()))
    field = world.find("flexcomp[@name='rmuc_2026_collision']")
    radius = float(field.get("radius"))
    actual = underside(Path(field.get("file")), name)
    world.remove(field)
    portal = PORTALS[name]
    x, y = (portal.along, portal.across) if not portal.axis else (portal.across, portal.along)
    width = (.35, .175) if portal.axis else (.175, .39874)
    legacy = x, y, portal.roof_z, math.copysign(.02618 if portal.axis else .026404,
                                               portal.slope_y), *width
    for label, params in (("legacy", legacy), ("face", actual)):
        x, y, z, tilt, w, h = params
        ET.SubElement(world, "geom", name=label, type="box", size=f"{w} {h} .05",
                      pos=f"{x} {y-.05*math.sin(tilt)} {z+.05*math.cos(tilt)}",
                      euler=f"{tilt} 0 0", contype="0", conaffinity="0")
    m = mj.MjModel.from_xml_string(ET.tostring(root.getroot(), encoding="unicode"))
    return m, radius, actual


def nearest(obs, name):
    portal = PORTALS[name]
    joints = obs.get("joints")
    if not joints:
        return
    for t, *pose in obs["pos"]:
        if t < obs["start"][0] or abs(pose[portal.axis] - portal.along) > .95:
            continue
        if abs(pose[1 - portal.axis] - portal.across) > portal.half_width:
            continue
        index = bisect_left(joints, t, key=lambda r: r[0])
        jt, names, angles = min(joints[max(index - 1, 0):index + 1], key=lambda r: abs(r[0] - t))
        if abs(jt - t) < .01:
            yield t, pose, [angles[names.index(n)] for n in JOINTS], jt


def observed(folder, name):
    traces = list(folder.glob("contacts-*.tsv"))
    if not traces:
        return None
    trace, = traces
    run, = report(trace, name)["rounds"]
    roof = [e for e in run["events"] if e["surface"] == "roof"]
    result = {k: run[k] for k in ("complete", "sampled_steps", "roof_steps", "roof_events")}
    if roof:
        point = min(roof, key=lambda e: e["min_distance_m"])
        with trace.open() as raw:
            for index, line in enumerate(raw, 1):
                if line.startswith("step"):
                    step = int(line.split()[2])
                if index == point["deepest_line"]:
                    fields = line.split()
                    result.update(step=step, line=index, mm=point["min_distance_m"] * 1000,
                                  xyz=list(map(float, fields[12:15])),
                                  triangle=max(map(int, fields[5:7])), parts=point["parts"])
                    break
    return result


def compression(folder, steps):
    """Greatest observed wheel overlap per wheel, with the real collision layer."""
    requested = {step: {} for step in steps}
    path, = folder.glob("contacts-*.tsv")
    wheels = {}
    with path.open() as trace:
        for row in trace:
            if row.startswith("geom"):
                _, i, name, *_ = row.split()
                if name.endswith("_Wheel_contact"):
                    wheels[int(i)] = name[:2]
            elif row.startswith("step"):
                step = int(row.split()[2])
            elif row.startswith("pair") and step in requested:
                fields = row.split()
                geom = max(map(int, fields[1:3]))
                if geom in wheels and int(fields[9]) == 0 and int(fields[10]) >= 0:
                    key = wheels[geom]
                    overlap = -float(fields[11]) * 1000
                    requested[step][key] = max(requested[step].get(key, 0.), overlap)
    return requested


def probe_samples(path, model):
    indices = [model.joint(n).qposadr[0] for n in JOINTS]
    with path.open() as stream:
        for line in stream:
            if line.startswith("pose "):
                _, step, *qpos = line.split()
                q = list(map(float, qpos))
                if len(q) != model.nq:
                    raise ValueError("probe pose does not match the recorded MJCF")
                yield int(step) * .001, q, [q[i] for i in indices], int(step) * .001


def survey(folder, name):
    import mujoco as mj
    m, radius, face = shape_model(folder / "sentry.xml", name)
    d = mj.MjData(m)
    labels = ("legacy", "face")
    ids = [i for i in range(m.ngeom) if m.geom_bodyid[i] and m.geom_contype[i] == 1]
    result = dict(version=mj.__version__, flex_radius_m=radius, face_geometry=face,
                  wheel_solref=m.geom("RF_Wheel_contact").solref.tolist(),
                  wheel_solimp=m.geom("RF_Wheel_contact").solimp.tolist(),
                  wheel_priority=int(m.geom("RF_Wheel_contact").priority[0]),
                  samples=0, observed=observed(folder, name), legacy=None, face=None)
    probe = folder / "poses.txt"
    is_probe = probe.exists()
    if is_probe:
        with probe.open() as log:
            for row in log:
                if row.startswith("wheel "):
                    _, variant, priority, ref, *imp = row.split()
                    result.update(variant=variant, wheel_priority=int(priority),
                                  wheel_solref=[float(ref), 1.], wheel_solimp=list(map(float, imp)))
                    break
            else:
                result["wheel_source"] = "XML only, runtime override unknown"
        trajectory = probe_samples(probe, m)
    else:
        obs = json.loads((folder / "obs.json").read_text())
        if not obs["start"]:
            return result
        trajectory = nearest(obs, name)
    contact = result["observed"] or {}
    peak = contact.get("step")
    for t, pose, angles, jt in trajectory:
        if is_probe and abs(pose[PORTALS[name].axis] - PORTALS[name].along) > .95:
            continue
        if is_probe:
            d.qpos[:] = pose
            pose = pose[:7]
        else:
            d.qpos[:7] = pose
            for n, q in zip(JOINTS, angles):
                d.joint(n).qpos[0] = q
        mj.mj_fwdPosition(m, d)
        result["samples"] += 1
        for label in labels:
            if label == "legacy" and is_probe and round(t * 1000) % 5:
                continue
            roof = m.geom(label).id
            dist, part = min((mj.mj_geomDistance(m, d, i, roof, .6, None), i) for i in ids)
            mm = (dist - radius) * 1000
            sample = dict(mm=mm, t=t, part=m.geom(part).name, pose=pose, joints=angles,
                          joint_offset_ms=(jt-t)*1000)
            if not result[label] or mm < result[label]["mm"]:
                if label == "face":
                    sample["mid360_corner"] = mid360_check(m, d, face, radius)
                result[label] = sample
            if label == "face" and peak is not None:
                offset = t * 1000 - peak
                if abs(offset) < abs(contact.get("pose_offset_ms", math.inf)):
                    sample["mid360_corner"] = mid360_check(m, d, face, radius)
                    contact.update(nearest=sample, pose_offset_ms=offset)
    if not result["samples"] and contact:
        result["warning"] = "no aligned samples near the requested roof, no clearance conclusion"
    if contact.get("complete"):
        times = {round(result[k]["t"] * 1000) for k in labels if result[k]}
        if peak is not None:
            times.add(peak)
        result["wheel_compression_mm"] = compression(folder, times)
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("tunnel", choices=UNDER)
    args = parser.parse_args()
    data = survey(args.folder, args.tunnel)
    print(json.dumps(data, indent=2, allow_nan=False))
    if not data["samples"] or data["observed"] and not data["observed"]["complete"]:
        raise SystemExit(2)
