"""Route selection and geometry for low passages, independent of ROS."""

import math
from dataclasses import dataclass


HOME_GOAL_RADIUS = 0.5


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


@dataclass(frozen=True)
class Tunnel:
    west_entry: float
    east_entry: float
    west_clear: float
    east_clear: float
    roof_west: float
    roof_east: float
    south: float
    north: float
    home: tuple[float, float] | None = None
    axis: str = "x"

    def __post_init__(self):
        if self.axis not in ("x", "y"):
            raise ValueError("tunnel axis must be 'x' or 'y'")
        longitudinal = (
            self.west_entry, self.west_clear, self.roof_west,
            self.roof_east, self.east_clear, self.east_entry,
        )
        if not all(math.isfinite(value) for value in (*longitudinal, self.south, self.north)):
            raise ValueError("tunnel geometry must be finite")
        if any(first >= second for first, second in zip(longitudinal, longitudinal[1:])) or self.south >= self.north:
            raise ValueError("invalid tunnel bounds or approach points")
        if self.home is not None and (
            len(self.home) != 2 or not all(math.isfinite(value) for value in self.home)
            or self.west_clear < self.local_coordinates(*self.home)[0] < self.east_clear
        ):
            raise ValueError("tunnel home must be beyond an exit")

    @property
    def cross_track_center(self):
        return (self.south + self.north) / 2.0

    def local_coordinates(self, x, y):
        return (x, y) if self.axis == "x" else (y, x)

    def map_coordinates(self, along, across):
        return (along, across) if self.axis == "x" else (across, along)

    def heading(self, direction):
        positive = 0.0 if self.axis == "x" else math.pi / 2.0
        return positive if direction > 0 else positive - math.pi

    def direction(self, start, goal, path=()):
        start_along, start_across = self.local_coordinates(*start)
        goal_along, goal_across = self.local_coordinates(*goal)
        if self.inside(*start):
            if self.beyond_exit(goal_along, 1):
                return 1
            return -1 if self.beyond_exit(goal_along, -1) else 0
        if self.beyond_exit(start_along, -1):
            direction = 1
        elif self.beyond_exit(start_along, 1):
            direction = -1
        else:
            direction = 0
        goal_beyond_exit = direction != 0 and self.beyond_exit(goal_along, direction)
        if goal_beyond_exit and self.home is not None and math.dist(goal, self.home) <= HOME_GOAL_RADIUS:
            home_along, _ = self.local_coordinates(*self.home)
            if self.beyond_exit(home_along, direction):
                return direction
        if path:
            crossing = self.planned_crossing(path)
            return crossing[1] if crossing is not None else 0
        if goal_beyond_exit and self.south < goal_across < self.north and all(
            self.south < start_across + (goal_across - start_across) * (roof - start_along)
            / (goal_along - start_along) < self.north
            for roof in (self.roof_west, self.roof_east)
        ):
            return direction
        return 0

    def planned_crossing(self, path):
        crossings = []
        for direction in (1, -1):
            entry_index = self._path_entry_index(path, direction)
            if entry_index is not None:
                crossings.append((entry_index, direction))
        return min(crossings, default=None)

    def path_enters_roof(self, path, direction):
        entrance = self.roof_west if direction > 0 else self.roof_east
        points = [self.local_coordinates(*point) for point in path]
        return any(self._crosses_roof_face(first, second, entrance, direction)
                   for first, second in zip(points, points[1:]))

    def _path_entry_index(self, path, direction):
        entrance, exit = (self.roof_west, self.roof_east) if direction > 0 else (self.roof_east, self.roof_west)
        entry_index = None
        crossed_roof = False
        first = self.local_coordinates(*path[0])
        for index, point in enumerate(path[1:]):
            second = self.local_coordinates(*point)
            if direction * (second[0] - entrance) < 0:
                entry_index = None
                crossed_roof = False
            if self._crosses_roof_face(first, second, entrance, direction):
                entry_index = index
            if entry_index is not None:
                crossed_roof = crossed_roof or self._crosses_roof_face(first, second, exit, direction)
                if crossed_roof and self.beyond_exit(second[0], direction):
                    return entry_index
                if not crossed_roof and not self.south <= second[1] <= self.north:
                    entry_index = None
            first = second
        return None

    def _crosses_roof_face(self, first, second, face, direction):
        if not direction * (first[0] - face) < 0 <= direction * (second[0] - face):
            return False
        fraction = (face - first[0]) / (second[0] - first[0])
        across = first[1] + fraction * (second[1] - first[1])
        return self.south <= across <= self.north

    def beyond_exit(self, along, direction):
        return along >= self.east_clear if direction > 0 else along <= self.west_clear

    def inside(self, x, y):
        along, across = self.local_coordinates(x, y)
        return self.west_clear < along < self.east_clear and self.south < across < self.north


class PassageFailed(RuntimeError):
    pass


@dataclass(frozen=True)
class PassageTunnel(Tunnel):
    # Front-heading offsets from the travel axis, ordered positive / negative.
    # Geometry and world velocity still use Tunnel's unmodified coordinates.
    heading_offsets: tuple[float, float] = (0.0, 0.0)
    center_override: float | None = None

    def __post_init__(self):
        super().__post_init__()
        if len(self.heading_offsets) != 2 or any(
            not math.isfinite(angle) or abs(angle) > math.pi / 2
            for angle in self.heading_offsets
        ):
            raise ValueError("Passage heading offsets require two finite angles within pi/2")
        if self.center_override is not None and not (self.south < self.center_override < self.north):
            raise ValueError("Passage center_override must lie strictly inside tunnel bounds")

    @property
    def cross_track_center(self):
        return self.center_override if self.center_override is not None else super().cross_track_center

    def heading(self, direction):
        return wrap(super().heading(direction) + self.heading_offsets[direction < 0])

    def direction(self, start, goal, path=()):
        result = super().direction(start, goal, path)
        if result == 0 and self.inside(*start):
            start_along, _ = self.local_coordinates(*start)
            _, goal_across = self.local_coordinates(*goal)
            if not (self.south < goal_across < self.north):
                return 1 if abs(self.east_clear - start_along) <= abs(start_along - self.west_clear) else -1
        return result


def select_planned_crossing(tunnels, path, completed_crossings=()):
    if not path:
        return None
    crossings = []
    for name, tunnel in tunnels.items():
        crossing = tunnel.planned_crossing(path)
        if crossing is not None:
            entry_index, direction = crossing
            if (name, direction) not in completed_crossings:
                crossings.append((entry_index, name, tunnel, direction))
    first = min(crossings, key=lambda crossing: crossing[0], default=None)
    return first[1:] if first is not None else None


def next_planned_crossing(tunnels, position, path, completed_crossings):
    crossing = select_planned_crossing(tunnels, path, completed_crossings)
    if crossing is not None:
        _, tunnel, direction = crossing
        entry = tunnel.west_entry if direction > 0 else tunnel.east_entry
        entry_xy = tunnel.map_coordinates(entry, tunnel.cross_track_center)
        if math.dist(position, entry_xy) <= 4.0:
            return crossing
    return None


def select_crossing(tunnels, start, target, path=()):
    for name, tunnel in tunnels.items():
        if tunnel.inside(*start):
            if path:
                planned = tunnel.planned_crossing(path)
                if planned is not None:
                    return name, tunnel, planned[1]
                along, _ = tunnel.local_coordinates(*start)
                # A path can graze the clearance zone while turning away from the roof.
                if along < tunnel.roof_west and not tunnel.path_enters_roof(path, 1):
                    continue
                if along > tunnel.roof_east and not tunnel.path_enters_roof(path, -1):
                    continue
            direction = tunnel.direction(start, target)
            if not direction:
                raise PassageFailed(f"select a goal beyond one of the {name} tunnel exits")
            return name, tunnel, direction
    if path:
        return select_planned_crossing(tunnels, path)
    for name, tunnel in tunnels.items():
        direction = tunnel.direction(start, target)
        if direction:
            return name, tunnel, direction
    return None
