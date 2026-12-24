#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <numbers>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace sentry::tunnel {

using Point = std::array<double, 2>;
using Path = std::vector<Point>;
constexpr double pi = std::numbers::pi;
constexpr double home_goal_radius = 0.5;

inline double distance(Point a, Point b) { return std::hypot(a[0] - b[0], a[1] - b[1]); }
inline double wrap(double angle) { return std::atan2(std::sin(angle), std::cos(angle)); }

struct PassageFailed : std::runtime_error {
  using std::runtime_error::runtime_error;
};

struct Tunnel {
  std::string name;
  double west_entry, east_entry, west_clear, east_clear, roof_west, roof_east, south, north;
  bool along_y;
  std::optional<Point> home;
  Point heading_offsets{};
  double center;

  void validate() const {
    const std::array lines{west_entry, west_clear, roof_west, roof_east, east_clear, east_entry};
    if (!std::ranges::all_of(lines, [](double x) { return std::isfinite(x); }) ||
        std::adjacent_find(lines.begin(), lines.end(), std::greater_equal{}) != lines.end() ||
        !std::isfinite(south) || !std::isfinite(north) || south >= north) {
      throw std::invalid_argument("invalid tunnel bounds or approach points: " + name);
    }
    if (home && (!std::isfinite((*home)[0]) || !std::isfinite((*home)[1]) ||
                 (west_clear < coordinates(*home)[0] && coordinates(*home)[0] < east_clear))) {
      throw std::invalid_argument("tunnel home must be beyond an exit: " + name);
    }
    if (!std::ranges::all_of(heading_offsets, [](double x) { return std::abs(x) <= pi / 2; })) {
      throw std::invalid_argument("Passage heading offsets require two finite angles within pi/2");
    }
  }

  // The same swap converts both from and to map coordinates.
  Point coordinates(Point point) const { return along_y ? Point{point[1], point[0]} : point; }
  double heading(int direction) const {
    return wrap((along_y ? pi / 2 : 0.) - (direction < 0 ? pi : 0.) +
                heading_offsets[direction < 0]);
  }
  bool beyond_exit(double along, int direction) const {
    return direction > 0 ? along >= east_clear : along <= west_clear;
  }
  bool inside(Point point) const {
    const auto [along, across] = coordinates(point);
    return west_clear < along && along < east_clear && south < across && across < north;
  }
  double entry(int direction) const { return direction > 0 ? west_entry : east_entry; }
  std::array<double, 3> approach_distances(int direction, double along) const {
    return {direction * (entry(direction) - along),
            direction * ((direction > 0 ? west_clear : east_clear) - along),
            direction * ((direction > 0 ? roof_west : roof_east) - along)};
  }

  int direction(Point start, Point goal) const {
    const auto [start_along, start_across] = coordinates(start);
    const auto [goal_along, goal_across] = coordinates(goal);
    if (inside(start)) {
      if (beyond_exit(goal_along, 1)) return 1;
      if (beyond_exit(goal_along, -1)) return -1;
      if (!(south < goal_across && goal_across < north)) {
        return east_clear - start_along <= start_along - west_clear ? 1 : -1;
      }
      return 0;
    }
    const int travel = beyond_exit(start_along, -1) ? 1 : beyond_exit(start_along, 1) ? -1 : 0;
    if (!travel || !beyond_exit(goal_along, travel)) return 0;
    if (home && distance(goal, *home) <= home_goal_radius &&
        beyond_exit(coordinates(*home)[0], travel)) return travel;
    if (!(south < goal_across && goal_across < north)) return 0;
    for (double roof : {roof_west, roof_east}) {
      const double across = start_across + (goal_across - start_across) *
                                              (roof - start_along) / (goal_along - start_along);
      if (!(south < across && across < north)) return 0;
    }
    return travel;
  }

  bool crosses_roof_face(Point first, Point second, double face, int direction) const {
    if (!(direction * (first[0] - face) < 0 && direction * (second[0] - face) >= 0)) return false;
    const double fraction = (face - first[0]) / (second[0] - first[0]);
    const double across = first[1] + fraction * (second[1] - first[1]);
    return south <= across && across <= north;
  }

  bool path_enters_roof(const Path &path, int direction) const {
    const double face = direction > 0 ? roof_west : roof_east;
    for (size_t i = 1; i < path.size(); ++i) {
      if (crosses_roof_face(coordinates(path[i - 1]), coordinates(path[i]), face, direction)) {
        return true;
      }
    }
    return false;
  }

  std::optional<size_t> path_entry_index(const Path &path, int direction) const {
    const double entrance = direction > 0 ? roof_west : roof_east;
    const double exit = direction > 0 ? roof_east : roof_west;
    std::optional<size_t> entry_index;
    bool crossed_roof = false;
    Point first = coordinates(path.front());
    for (size_t i = 1; i < path.size(); ++i) {
      const Point second = coordinates(path[i]);
      if (direction * (second[0] - entrance) < 0) {
        entry_index.reset();
        crossed_roof = false;
      }
      if (crosses_roof_face(first, second, entrance, direction)) entry_index = i - 1;
      if (entry_index) {
        crossed_roof = crossed_roof || crosses_roof_face(first, second, exit, direction);
        if (crossed_roof && beyond_exit(second[0], direction)) return entry_index;
        if (!crossed_roof && !(south <= second[1] && second[1] <= north)) entry_index.reset();
      }
      first = second;
    }
    return std::nullopt;
  }

  std::optional<std::pair<size_t, int>> planned_crossing(const Path &path) const {
    std::optional<std::pair<size_t, int>> selected;
    for (int direction : {1, -1}) {
      if (auto index = path_entry_index(path, direction)) {
        const auto candidate = std::pair{*index, direction};
        if (!selected || candidate < *selected) selected = candidate;
      }
    }
    return selected;
  }
};

struct Crossing {
  const Tunnel *tunnel;
  int direction;

  auto key() const { return std::pair{tunnel->name, direction}; }
};

using Entries = std::set<std::pair<std::string, int>>;

inline std::optional<Crossing> select_planned_crossing(const std::vector<Tunnel> &tunnels,
                                                       const Path &path, const Entries &completed = {}) {
  if (path.empty()) return std::nullopt;
  std::optional<Crossing> selected;
  std::optional<size_t> first_entry;
  for (const auto &tunnel : tunnels) {
    if (auto planned = tunnel.planned_crossing(path); planned &&
        (!first_entry || planned->first < *first_entry)) {
      const Crossing candidate{&tunnel, planned->second};
      if (completed.contains(candidate.key())) continue;
      first_entry = planned->first;
      selected = candidate;
    }
  }
  return selected;
}

inline std::optional<Crossing> select_crossing(const std::vector<Tunnel> &tunnels, Point start,
                                               Point target, const Path &path) {
  for (const auto &tunnel : tunnels) {
    if (!tunnel.inside(start)) continue;
    if (!path.empty()) {
      if (auto planned = tunnel.planned_crossing(path)) return Crossing{&tunnel, planned->second};
      const double along = tunnel.coordinates(start)[0];
      // The path may graze the clearance zone while turning away from the roof.
      if (along < tunnel.roof_west && !tunnel.path_enters_roof(path, 1)) continue;
      if (along > tunnel.roof_east && !tunnel.path_enters_roof(path, -1)) continue;
    }
    const int direction = tunnel.direction(start, target);
    if (!direction) {
      throw PassageFailed("select a goal beyond one of the " + tunnel.name + " tunnel exits");
    }
    return Crossing{&tunnel, direction};
  }
  if (!path.empty()) return select_planned_crossing(tunnels, path);
  for (const auto &tunnel : tunnels) {
    if (int direction = tunnel.direction(start, target)) return Crossing{&tunnel, direction};
  }
  return std::nullopt;
}

struct PassageControl {
  explicit PassageControl(double maximum_speed) : maximum_speed(maximum_speed) {}

  std::array<double, 3> command(double heading_error, double center_error, double speed,
                                double along, double now, double roof) {
    const int direction = speed > 0 ? 1 : -1;
    const bool approach = roof > .35;
    const double yaw_limit = approach ? 1.3 : .4;
    const double lateral_limit = approach ? .7 : .35;
    const double yaw_rate = std::clamp((approach ? 5. : 20.) * heading_error, -yaw_limit, yaw_limit);
    const double lateral = std::clamp((approach ? 4.5 : 3.5) * center_error, -lateral_limit, lateral_limit);
    constexpr std::array factors{1., 2. / 3, 4. / 3, 13. / 15, 17. / 15, 1.};
    double velocity = std::min(maximum_speed, std::abs(speed) * factors[recoveries]);
    if (!progress || direction * (along - *progress) > .04) {
      progress = along;
      progress_time = now;
    }
    if (retreat_target) {
      if (direction * (along - *retreat_target) > 0) return {-direction * .45, lateral, yaw_rate};
      retreat_target.reset();
      progress = along;
      progress_time = now;
    }
    if (now - progress_time > 2.) {
      if (++recoveries > 5) throw PassageFailed("tunnel traction recovery limit reached");
      retreat_target = along - direction * .55;
      velocity = -.45;
    }
    return {direction * velocity, lateral, yaw_rate};
  }

  double maximum_speed;
  std::optional<double> progress, retreat_target;
  double progress_time = 0.;
  size_t recoveries = 0;
};

}  // namespace sentry::tunnel
