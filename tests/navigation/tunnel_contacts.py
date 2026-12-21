"""Read-only RMUC collision evidence. Keep raw millisecond ticks for both post-step and legacy traces."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path
from typing import NamedTuple


class Portal(NamedTuple):
    axis: int
    along: float
    across: float
    half_width: float
    roof_z: float
    slope_y: float


# Surveyed underside triangles of rmuc_2026_collision.obj, world metres.
# Use the actual sloped face, including the two different cross slopes on X.
PORTALS = {
    "home_left": Portal(0, 13.653719, 13.40749, .39874, .191054, -.026409),
    "lower_right": Portal(0, 15.506282, 1.481198, .39874, .191054, .026409),
    "lower_left": Portal(1, 2.199127, 9.933546, .35, .421625, .026187),
    "upper_right": Portal(1, 12.68956, 19.266455, .35, .421625, -.026187),
}


def surface(portal, part, pos, normal, distance, radius):
    along = abs(pos[portal.axis] - portal.along)
    across = abs(pos[1 - portal.axis] - portal.across)
    y0 = portal.across if portal.axis == 0 else portal.along
    height = pos[2] - (portal.roof_z + portal.slope_y * (pos[1] - y0))
    # The reported point bisects the overlap. Allow one flex radius and
    # half the penetration, plus 1 mm for rounded mesh edges and survey.
    tolerance = radius + abs(distance) / 2 + .001
    if (along <= .175 + tolerance and across <= portal.half_width + tolerance
            and abs(height) <= tolerance):
        return "roof"
    if (along < .8 and abs(across - portal.half_width) < .08
            and abs(normal[1 - portal.axis]) > .7 and height < .1):
        return "side"
    if part.endswith("_Wheel_contact") and normal[2] < -.9:
        return "wheel_ground"
    return "unknown"


def add_point(events, latest, counts, step, kind, part, distance, line):
    event = latest.get(kind)
    if event is None or step > event["last_step"] + 1:
        event = dict(surface=kind, first_step=step, last_step=step - 1, parts=[],
                     min_distance_m=distance, deepest_line=line)
        events.append(event)
        latest[kind] = event
    if event["last_step"] != step:
        counts[kind] += 1
        event.update(last_step=step, duration_ms=step - event["first_step"] + 1)
    if distance < event["min_distance_m"]:
        event.update(min_distance_m=distance, deepest_line=line)
    if part not in event["parts"]:
        event["parts"].append(part)


def report(path, tunnel):
    # Batch evidence covers the whole course, including unplanned detours.
    portals = PORTALS.values() if tunnel is None else (PORTALS[tunnel],)
    parts, layers, rounds = {}, {}, []
    robot_layer = False
    period = None
    events, latest, counts = [], {}, Counter()
    next_step = received = raw = candidates = pending = 0
    valid = True
    with Path(path).open() as stream:
        for line, row in enumerate(stream, 1):
            tag, *values = row.rstrip("\n").split("\t")
            if tag == "period_s":
                period = float(values[0])
            elif tag == "geom":
                index, name, mask, affinity = values
                parts[int(index)] = name
                robot_layer |= name == "MID360_world_collision" and (mask, affinity) == ("1", "2")
            elif tag == "flex":
                idx, name, mask, affinity, radius = values
                layers[int(idx)] = dict(name=name, contype=int(mask), conaffinity=int(affinity),
                                        radius_m=float(radius))
            elif tag == "step":
                epoch, step, pairs, warning = map(int, values)
                # Full Session::step records after incrementing ticks. Older
                # traces start at zero. Both must contain exactly N consecutive
                # samples and the footer must independently confirm N.
                if not received:
                    valid &= step in (0, 1)
                    next_step = step
                valid &= (not pending and epoch == len(rounds) + 1 and step == next_step
                          and not warning and pairs >= 0)
                next_step, pending = step + 1, pairs
                received += 1
            elif tag == "pair":
                if pending <= 0:
                    raise ValueError(f"unexpected pair at line {line}")
                pending -= 1
                raw += 1
                g0, g1, f0, f1, _, _, _, _, exclude, address = map(int, values[:10])
                for geom, flex in ((g0, f0), (g1, f1)):
                    valid &= ((geom in parts and flex == -1) or (geom == -1 and flex in layers))
                distance, x, y, z, nx, ny, nz = map(float, values[10:])
                if not all(map(math.isfinite, (distance, x, y, z, nx, ny, nz))):
                    raise ValueError(f"invalid contact at line {line}")
                if exclude or address < 0 or distance > 0:
                    candidates += 1
                    continue
                part = parts.get(g0 if g0 >= 0 else g1, "unknown")
                layer = layers.get(f1 if g0 >= 0 else f0)
                kind = "unknown"
                if layer and layer["name"] == "rmuc_2026_collision":
                    normal = (nx, ny, nz) if g0 >= 0 else (-nx, -ny, -nz)
                    for portal in portals:
                        kind = surface(portal, part, (x, y, z), normal, distance, layer["radius_m"])
                        if kind in ("roof", "side"):
                            break
                add_point(events, latest, counts, step, kind, part, distance, line)
            elif tag == "end":
                epoch, expected = map(int, values)
                complete = (valid and not pending and epoch == len(rounds) + 1
                            and expected == received > 0 and period == .001
                            and robot_layer and any(
                                v["name"] == "rmuc_2026_collision" and v["contype"] == 2
                                and v["conaffinity"] == 1 and v["radius_m"] > 0
                                for v in layers.values()))
                rounds.append(dict(round=epoch, expected_steps=expected, sampled_steps=received,
                                   complete=complete, raw_pairs=raw, candidate_only=candidates,
                                   observed_steps_by_surface=dict(counts), events=events,
                                   roof_events=sum(e["surface"] == "roof" for e in events)
                                   if complete else None,
                                   roof_steps=counts["roof"] if complete else None))
                events, latest, counts = [], {}, Counter()
                next_step = received = raw = candidates = pending = 0
                valid = True
            else:
                raise ValueError(f"unknown row at line {line}")
    if received or not rounds:
        rounds.append(dict(round=len(rounds) + 1, expected_steps=None, sampled_steps=received,
                           complete=False, roof_steps=None, roof_events=None, events=events,
                           observed_steps_by_surface=dict(counts)))
    return dict(trace=str(path), tunnel=tunnel, period_s=period, layers=layers, rounds=rounds,
                criterion="exclude == 0 and efc_address >= 0 and dist_m <= 0",
                complete=all(r["complete"] for r in rounds))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trace", type=Path)
    parser.add_argument("--tunnel", choices=PORTALS, required=True)
    args = parser.parse_args()
    try:
        result = report(args.trace, args.tunnel)
    except (OSError, ValueError, IndexError) as exc:
        result = dict(complete=False, error=str(exc))
    print(json.dumps(result, indent=2))
    raise SystemExit(0 if result["complete"] else 2)
