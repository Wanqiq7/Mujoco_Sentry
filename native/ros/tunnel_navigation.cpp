#include "tunnel_geometry.hpp"

#include <atomic>
#include <chrono>
#include <cinttypes>
#include <cstdlib>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <thread>
#include <tuple>

#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <nlohmann/json.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <ros_interfaces/action/navigate_to_pose.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>

namespace sentry::tunnel {
namespace {

using namespace std::chrono_literals;
using Action = ros_interfaces::action::NavigateToPose;
using GoalHandle = rclcpp_action::ServerGoalHandle<Action>;
using Goal = std::shared_ptr<GoalHandle>;
using Child = rclcpp_action::ClientGoalHandle<Action>;
using ChildResult = Child::WrappedResult;
using Code = rclcpp_action::ResultCode;
using Pose = geometry_msgs::msg::Pose;
using Twist = geometry_msgs::msg::Twist;
using Bool = std_msgs::msg::Bool;
using String = std_msgs::msg::String;
using Condition = std::function<bool()>;
using SteadyClock = std::chrono::steady_clock;
constexpr std::array recheck_pauses{.4, .65, .95, 1.2};
constexpr double recheck_window = 5.;

struct EntryUnavailable : std::runtime_error {
  using std::runtime_error::runtime_error;
};

struct SearchPath {
  int64_t stamp = -1;
  Path points;
};

struct TunnelHandoff {
  Crossing crossing;
  bool canceled;
  std::optional<std::pair<double, double>> detour;
  std::shared_ptr<const SearchPath> path;
};

struct ChassisPose {
  Pose pose;
  int64_t odom_stamp;
  double speed;
};

struct Posture {
  double stamp = 0.;
  double front_yaw = 0.;
  double folded_front_yaw = 0.;
};

// The executor can receive an accepted child after the worker abandons its send request.
struct PendingChild {
  std::mutex mutex;
  std::promise<Child::SharedPtr> response;
  bool abandoned = false;
};

Point position(const Pose &pose) { return {pose.position.x, pose.position.y}; }

double yaw_of(const Pose &pose) {
  const auto &q = pose.orientation;
  return std::atan2(2. * (q.w * q.z + q.x * q.y), 1. - 2. * (q.y * q.y + q.z * q.z));
}

double front_offset(const nlohmann::json &value) {
  if (value.is_boolean()) return value.get<bool>() ? 1. : 0.;
  const double offset = value.is_number() ? value.get<double>() : 0.;
  return std::isfinite(offset) ? offset : 0.;
}

bool ready(const auto &future) { return future.wait_for(0s) == std::future_status::ready; }

Action::Result::SharedPtr failure(const std::string &message) {
  auto result = std::make_shared<Action::Result>();
  result->error_code = 1;
  result->error_msg = message;
  return result;
}

class TunnelNavigation : public rclcpp::Node {
 public:
  TunnelNavigation() : Node("sentry_sim_tunnel_navigation"), tf_(get_clock()), listener_(tf_, this) {
    tunnel_time_ = declare_parameter("tunnel_time", false);
    const auto names = declare_parameter("tunnel_names", std::vector<std::string>{"red"});
    for (const auto &name : names) load_tunnel(name);
    rcl_interfaces::msg::ParameterDescriptor read_only;
    read_only.read_only = true;
    passage_speed_ = declare_parameter("tunnel_passage_speed", .35, read_only);
    if (!std::isfinite(passage_speed_) || passage_speed_ <= 0.) {
      throw std::invalid_argument("tunnel_passage_speed must be positive and finite");
    }
    recovery_max_speed_ = declare_parameter("tunnel_recovery_max_speed", passage_speed_);
    if (!std::isfinite(recovery_max_speed_) || recovery_max_speed_ < passage_speed_) {
      throw std::invalid_argument("tunnel_recovery_max_speed must be finite and at least the passage speed");
    }
    if (const char *epoch = std::getenv("SENTRY_SIM_EPOCH")) epoch_ = epoch;

    posture_pub_ = create_publisher<String>("/sentry/gimbal/posture", 10);
    passage_owner_ = create_publisher<Bool>("/sentry/gimbal/passage_active", rclcpp::QoS(1).transient_local());
    passage_pub_ = create_publisher<Twist>("/sentry/gimbal/passage_cmd_vel", 10);
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "/chassis/odom", rclcpp::SensorDataQoS(), [this](const nav_msgs::msg::Odometry &message) {
          if (message.child_frame_id != "base_link") return;
          const auto &velocity = message.twist.twist.linear;
          std::lock_guard lock(samples_mutex_);
          odom_stamp_ = rclcpp::Time(message.header.stamp).nanoseconds();
          speed_ = std::hypot(velocity.x, velocity.y);
        });
    path_sub_ = create_subscription<nav_msgs::msg::Path>(
        "/astar_path_vis", 1, [this](const nav_msgs::msg::Path &message) { receive_path(message); });
    gimbal_sub_ = create_subscription<String>(
        "/sentry/gimbal/status", 10, [this](const String &message) { receive_posture(message); });

    nav_ = rclcpp_action::create_client<Action>(this, "/sentry/simulation/executor_navigate_to_pose");
    completion_ = create_wall_timer(10ms, [this] { finish_goal(); }, nullptr, false);
    goals_ = rclcpp_action::create_server<Action>(
        this, "/navigate_to_pose",
        [this](const rclcpp_action::GoalUUID &, Action::Goal::ConstSharedPtr) {
          if (active_goal_ || !nav_->action_server_is_ready()) return rclcpp_action::GoalResponse::REJECT;
          return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        },
        [](const Goal &) { return rclcpp_action::CancelResponse::ACCEPT; },
        [this](const Goal &goal) {
          active_goal_ = goal;
          complete_ = false;
          worker_ = std::thread([this, goal] { execute(goal); });
          completion_->reset();
        });
    RCLCPP_INFO(get_logger(), "Autonomous tunnel navigation is enabled");
    if (tunnel_time_) {
      RCLCPP_INFO(get_logger(), "Bounded detour recheck enabled");
      RCLCPP_INFO(get_logger(), "Entry damping enabled");
    }
  }

  ~TunnelNavigation() override {
    stopping_ = true;
    if (worker_.joinable()) worker_.join();
  }

 private:
  void load_tunnel(const std::string &name) {
    const auto prefix = "tunnels." + name + ".";
    const auto g = declare_parameter(prefix + "geometry", std::vector<double>(8, 0.));
    const bool along_y = declare_parameter(prefix + "along_y", false);
    rcl_interfaces::msg::ParameterDescriptor dynamic;
    dynamic.dynamic_typing = true;
    const auto home_value = declare_parameter(prefix + "home", rclcpp::ParameterValue{}, dynamic);
    std::optional<Point> home;
    if (home_value.get_type() != rclcpp::PARAMETER_NOT_SET) {
      std::vector<double> values;
      if (home_value.get_type() == rclcpp::PARAMETER_INTEGER_ARRAY) {
        const auto &integers = home_value.get<std::vector<int64_t>>();
        values.assign(integers.begin(), integers.end());
      } else {
        values = home_value.get<std::vector<double>>();
      }
      if (values.size() != 2) throw std::invalid_argument(prefix + "home requires two coordinates");
      home = Point{values[0], values[1]};
    }
    auto offsets = declare_parameter(prefix + "heading_offsets", std::vector<double>{0., 0.});
    if (g.size() != 8) throw std::invalid_argument(prefix + "geometry requires eight coordinates");
    double center = (g[6] + g[7]) / 2.;
    // Physical pillar openings and ramp headings calibrated against the RMUC meshes.
    constexpr std::array calibration{
        std::tuple{"home_left", 13.41, pi / 4}, std::tuple{"lower_right", 1.48, pi / 4},
        std::tuple{"lower_left", 9.90, -pi / 4}, std::tuple{"upper_right", 19.25, -pi / 4}};
    for (const auto &[tunnel_name, calibrated_center, heading] : calibration) {
      if (name == tunnel_name && g[6] < calibrated_center && calibrated_center < g[7]) {
        center = calibrated_center;
        offsets = {heading, pi / 4};
        break;
      }
    }
    if (offsets.size() != 2) throw std::invalid_argument(prefix + "heading_offsets requires two angles");
    Tunnel tunnel{name, g[0], g[1], g[2], g[3], g[4], g[5], g[6], g[7], along_y,
                  home, {offsets[0], offsets[1]}, center};
    tunnel.validate();
    tunnels_.push_back(std::move(tunnel));
  }

  void receive_path(const nav_msgs::msg::Path &message) {
    if (message.header.frame_id != "map") return;
    const int64_t stamp = rclcpp::Time(message.header.stamp).nanoseconds();
    if (tunnel_time_ && stamp <= search_path()->stamp) return;
    auto path = std::make_shared<SearchPath>();
    path->stamp = stamp;
    path->points.reserve(message.poses.size());
    for (const auto &pose : message.poses) path->points.push_back(position(pose.pose));
    std::lock_guard lock(samples_mutex_);
    global_path_ = std::move(path);
  }

  void receive_posture(const String &message) {
    using Json = nlohmann::json;
    const auto state = Json::parse(message.data, nullptr, false);
    const Json missing;
    if (!state.is_object() || !state.value("ready", missing).is_boolean() ||
        state.value("sim_epoch", missing) != epoch_) return;
    const auto stamp = state.value("sim_time_s", missing);
    if (!stamp.is_number()) return;
    const double time = stamp.get<double>();
    if (!std::isfinite(time) || time < 0.) return;
    std::lock_guard lock(samples_mutex_);
    if (time < posture_.stamp) return;
    posture_ = {time, front_offset(state.value("front_yaw_in_chassis", missing)),
                front_offset(state.value("folded_front_yaw_in_chassis", missing))};
  }

  std::shared_ptr<const SearchPath> search_path() {
    std::lock_guard lock(samples_mutex_);
    return global_path_;
  }

  double front_yaw(bool folded) {
    std::lock_guard lock(samples_mutex_);
    return folded ? posture_.folded_front_yaw : posture_.front_yaw;
  }

  std::optional<ChassisPose> estimated_pose() {
    geometry_msgs::msg::TransformStamped transform;
    try {
      // Latest common time for GICP map alignment and the Point-LIO chassis transform.
      transform = tf_.lookupTransform("map", "base_link", tf2::TimePointZero);
    } catch (const tf2::TransformException &) {
      return std::nullopt;
    }
    std::lock_guard lock(samples_mutex_);
    const int64_t stamp = rclcpp::Time(transform.header.stamp).nanoseconds();
    if (!odom_stamp_ || now().nanoseconds() - std::min(stamp, *odom_stamp_) > 300'000'000) {
      return std::nullopt;
    }
    const auto &xyz = transform.transform.translation;
    Pose pose;
    pose.orientation = transform.transform.rotation;
    pose.position.x = xyz.x;
    pose.position.y = xyz.y;
    pose.position.z = xyz.z;
    if (!std::isfinite(xyz.x) || !std::isfinite(xyz.y) || !std::isfinite(yaw_of(pose)) ||
        !std::isfinite(speed_)) return std::nullopt;
    return ChassisPose{pose, *odom_stamp_, speed_};
  }

  ChassisPose chassis_pose() {
    auto sample = estimated_pose();
    if (!sample) throw PassageFailed("localized chassis pose unavailable during tunnel navigation");
    if (tunnel_time_) {
      const auto stamp = sample->odom_stamp;
      const double y = sample->pose.position.y;
      const int64_t dt = sample_y_ ? stamp - sample_y_->first : -1;
      if (dt < 0 || dt > 150'000'000) {
        sample_y_ = {stamp, y};
        rate_y_ = 0.;
      } else if (dt >= 35'000'000) {
        rate_y_ = (y - sample_y_->second) / (dt * 1e-9);
        sample_y_ = {stamp, y};
      }
    }
    return *sample;
  }

  void set_passage_owner(bool active) {
    if (active != passage_active_) {
      passage_active_ = active;
      passage_owner_->publish(Bool().set__data(active));
    }
  }

  void request_posture(bool folded) { posture_pub_->publish(String().set__data(folded ? "folded" : "normal")); }

  bool running() const { return !stopping_ && rclcpp::ok(); }

  void check_goal(const Goal &goal) const {
    if (!running() || goal->is_canceling()) throw PassageFailed("navigation canceled");
  }

  void wait(const Goal &goal, const Condition &condition, std::chrono::milliseconds timeout,
            const std::string &message, bool transport = false, std::chrono::milliseconds interval = 50ms) {
    const auto transport_deadline = SteadyClock::now() + timeout;
    const auto sim_start = now();
    while (true) {
      check_goal(goal);
      if (condition()) return;
      if (transport ? SteadyClock::now() >= transport_deadline :
                      (now() - sim_start).nanoseconds() >= std::chrono::nanoseconds(timeout).count()) {
        throw PassageFailed(message);
      }
      std::this_thread::sleep_for(interval);
    }
  }

  void cancel_child(const Child::SharedPtr &child) {
    if (!child || !running()) return;
    try {
      nav_->async_cancel_goal(child);
    } catch (const rclcpp_action::exceptions::UnknownGoalHandleError &) {
      // The result can retire the child between polling its future and asking it to stop.
    }
  }

  Code stop_navigation(const Goal &goal, const Child::SharedPtr &child,
                       const std::shared_future<ChildResult> &result, const std::string &reason,
                       const Condition &advance = {}) {
    cancel_child(child);
    const std::string message = "Navigation executor did not stop for " + reason;
    wait(goal, [&] {
      if (ready(result)) return true;
      if (advance) advance();
      return false;
    }, 3s, message, true, 20ms);
    const Code code = result.get().code;
    if (code != Code::CANCELED && code != Code::SUCCEEDED && code != Code::ABORTED) {
      throw PassageFailed(message);
    }
    return code;
  }

  std::optional<ChildResult> navigate(const Goal &goal, const Action::Goal &request, bool monitor = false,
                                      const Condition &capture = {}, const Condition &advance = {}) {
    check_goal(goal);
    const int64_t submitted = now().nanoseconds();
    auto previous_path = search_path();
    const auto deadline = now() + rclcpp::Duration(65s);
    const Point target = position(request.pose.pose);
    const auto pending = std::make_shared<PendingChild>();
    auto response = pending->response.get_future();
    rclcpp_action::Client<Action>::SendGoalOptions options;
    options.feedback_callback = [public_goal = std::weak_ptr<GoalHandle>(goal)](
        Child::SharedPtr, Action::Feedback::ConstSharedPtr feedback) {
      if (const auto active = public_goal.lock(); active && active->is_active()) {
        active->publish_feedback(std::make_shared<Action::Feedback>(*feedback));
      }
    };
    options.goal_response_callback = [this, pending](const Child::SharedPtr &child) {
      bool abandoned;
      {
        std::lock_guard lock(pending->mutex);
        abandoned = pending->abandoned;
        pending->response.set_value(child);
      }
      if (abandoned) cancel_child(child);
    };
    nav_->async_send_goal(request, options);
    Child::SharedPtr child;
    std::shared_future<ChildResult> result;
    try {
      wait(goal, [&] { return ready(response); }, 5s, "Navigation executor goal did not respond", true);
      child = response.get();
      if (!child) {
        if (capture) throw EntryUnavailable("Navigation executor rejected the entry goal");
        throw PassageFailed("Navigation executor rejected the goal");
      }
      result = nav_->async_get_result(child);
      while (!ready(result)) {
        check_goal(goal);
        if (monitor) {
          const auto path = search_path();
          const bool new_search = tunnel_time_ ? path->stamp >= submitted && path->stamp > previous_path->stamp :
                                                 path != previous_path && path->points != previous_path->points;
          if (new_search) {
            if (const auto pose = estimated_pose()) {
              previous_path = path;
              const Point start = position(pose->pose);
              if (!path->points.empty() && distance(path->points.back(), target) <= .3 &&
                  distance(path->points.front(), start) <= .75) {
                if (const auto crossing = select_crossing(tunnels_, start, target, path->points)) {
                  if (tunnel_time_) {
                    RCLCPP_INFO(get_logger(), "Route handoff %s submitted_ns=%" PRId64 " search_ns=%" PRId64,
                                crossing->tunnel->name.c_str(), submitted, path->stamp);
                  }
                  const auto code = stop_navigation(goal, child, result, "tunnel handoff");
                  if (code == Code::SUCCEEDED) return result.get();
                  TunnelHandoff handoff{*crossing, code == Code::CANCELED, std::nullopt, path};
                  if (tunnel_time_ && handoff.canceled) {
                    const double direct = distance(start, target);
                    double length = 0.;
                    for (size_t i = 1; i < path->points.size(); ++i) {
                      length += distance(path->points[i - 1], path->points[i]);
                    }
                    if (length > std::max(2 * direct, direct + 6.)) handoff.detour = {length, direct};
                  }
                  throw handoff;
                }
              }
            }
          } else if (!tunnel_time_) {
            previous_path = path;
          }
        }
        if (capture && capture()) {
          stop_navigation(goal, child, result, "entry capture", advance);
          return std::nullopt;
        }
        if (capture && now() >= deadline) {
          if (stop_navigation(goal, child, result, "entry timeout") == Code::SUCCEEDED) return result.get();
          throw EntryUnavailable("timed out approaching the entry");
        }
        std::this_thread::sleep_for(capture ? 20ms : 50ms);
      }
      check_goal(goal);
      return result.get();
    } catch (...) {
      if (passage_active_ && running()) passage_pub_->publish(Twist{});
      if (child && (!result.valid() || !ready(result))) {
        cancel_child(child);
        const auto stop_deadline = SteadyClock::now() + 3s;
        while (result.valid() && !ready(result) && running() && SteadyClock::now() < stop_deadline) {
          std::this_thread::sleep_for(50ms);
        }
      } else if (response.valid()) {
        {
          std::lock_guard lock(pending->mutex);
          pending->abandoned = true;
          if (ready(response)) child = response.get();
        }
        cancel_child(child);
      }
      throw;
    }
  }

  Crossing fallback_crossing(Point start, Point target, const Entries &unavailable, const Entries &completed) {
    std::optional<Crossing> selected;
    std::tuple<double, std::string, int> best;
    for (const auto &tunnel : tunnels_) {
      const double along = tunnel.coordinates(start)[0];
      const bool alongside = tunnel.west_clear < along && along < tunnel.east_clear && !tunnel.inside(start);
      for (int direction : {1, -1}) {
        const Crossing candidate{&tunnel, direction};
        if (unavailable.contains(candidate.key()) || completed.contains(candidate.key())) continue;
        if (!alongside && !tunnel.beyond_exit(along, -direction)) continue;
        const double entry = tunnel.entry(direction);
        const double exit = direction > 0 ? tunnel.east_clear : tunnel.west_clear;
        const double length = distance(start, tunnel.coordinates({entry, tunnel.center})) +
                              std::abs(exit - entry) + distance(tunnel.coordinates({exit, tunnel.center}), target);
        const auto rank = std::tuple{length, tunnel.name, direction};
        if (!selected || rank < best) {
          best = rank;
          selected = candidate;
        }
      }
    }
    if (!selected) throw PassageFailed("no reachable tunnel entry for the navigation goal");
    return *selected;
  }

  std::optional<Crossing> home_crossing(Point start, Point target, const Entries &completed) {
    for (const auto &tunnel : tunnels_) {
      if (tunnel.home && distance(target, *tunnel.home) <= home_goal_radius) {
        const Crossing candidate{&tunnel, tunnel.direction(start, target)};
        if (candidate.direction && !completed.contains(candidate.key())) return candidate;
      }
    }
    return std::nullopt;
  }

  Condition passage_step(const Goal &goal, const Tunnel &tunnel, int direction, bool inside) {
    double heading = tunnel.heading(direction);
    if (inside && std::abs(wrap(heading - yaw_of(chassis_pose().pose) - front_yaw(false))) > pi / 2) {
      heading = wrap(heading + pi);
    }
    return [this, goal, &tunnel, direction, heading, control = PassageControl(recovery_max_speed_)]() mutable {
      const Pose pose = chassis_pose().pose;
      const auto [along, across] = tunnel.coordinates(position(pose));
      if (tunnel.beyond_exit(along, direction)) {
        if (passage_active_) passage_pub_->publish(Twist{});
        return true;
      }
      const double roof = tunnel.approach_distances(direction, along)[2];
      const double yaw = yaw_of(pose);
      const double error = wrap(heading - yaw - front_yaw(true));
      const double center_error = tunnel.center - across;
      const auto previous_recoveries = control.recoveries;
      auto [speed, lateral, yaw_rate] = control.command(error, center_error, passage_speed_ * direction,
                                                         along, now().seconds(), roof);
      if (control.recoveries != previous_recoveries) {
        RCLCPP_INFO(get_logger(), "Passage progress stopped; retreating for traction recovery %zu/5",
                    control.recoveries);
      }
      if (tunnel_time_ && tunnel.name == "home_left" && direction == 1 && speed > 0. && along < tunnel.west_clear) {
        const double blend = std::min(1., (tunnel.west_clear - along) / .2);
        const double braking = std::clamp(4.5 * center_error - .85 * rate_y_, -.7, .7);
        const double cap = std::abs(center_error) > .04 || std::abs(rate_y_) > .2 ? .75 : 1.05;
        speed += blend * (std::min(speed, cap) - speed);
        lateral += blend * (braking - lateral);
      }
      const auto [world_x, world_y] = tunnel.coordinates({speed, lateral});
      Twist command;
      command.linear.x = std::cos(yaw) * world_x + std::sin(yaw) * world_y;
      command.linear.y = -std::sin(yaw) * world_x + std::cos(yaw) * world_y;
      command.angular.z = yaw_rate;
      if (!passage_active_) request_posture(true);
      set_passage_owner(true);
      passage_pub_->publish(command);
      auto feedback = std::make_shared<Action::Feedback>();
      feedback->current_pose.header.frame_id = "map";
      feedback->current_pose.header.stamp = now();
      feedback->current_pose.pose = pose;
      feedback->distance_remaining = distance(position(goal->get_goal()->pose.pose), position(pose));
      goal->publish_feedback(feedback);
      return false;
    };
  }

  void approach(const Goal &goal, const Tunnel &tunnel, int direction, const Condition &advance, bool already_folded) {
    bool requested = already_folded;
    const Condition capture = [&] {
      const auto sample = chassis_pose();
      const auto [along, across] = tunnel.coordinates(position(sample.pose));
      const auto [entry, clear, roof] = tunnel.approach_distances(direction, along);
      const double lateral = across - tunnel.center;
      const bool captured = entry <= .4 && clear >= 0. && std::abs(lateral) <= .22 &&
                            tunnel.south + .06 < across && across < tunnel.north - .06;
      // Allow time for yaw alignment before the firmware's ~0.8 s lowering stroke.
      const double lead = sample.speed * 1.8 + .65;
      if (!requested && (captured || std::hypot(roof, lateral) <= std::max(2.5, lead) ||
                         std::hypot(clear, lateral) <= std::max(1.8, lead))) {
        request_posture(true);
        requested = true;
      }
      // Claim passage priority before the executor sends its cancel stop.
      if (captured) advance();
      return captured;
    };
    try {
      if (capture()) return;
      Action::Goal request;
      request.pose.header.frame_id = "map";
      const auto [x, y] = tunnel.coordinates({tunnel.entry(direction), tunnel.center});
      request.pose.pose.position.x = x;
      request.pose.pose.position.y = y;
      const double yaw = tunnel.heading(direction) + pi / 4;
      request.pose.pose.orientation.z = std::sin(yaw / 2);
      request.pose.pose.orientation.w = std::cos(yaw / 2);
      const auto result = navigate(goal, request, true, capture, advance);
      if (result && result->code != Code::SUCCEEDED) {
        const auto &message = result->result->error_msg;
        throw EntryUnavailable(message.empty() ? "Navigation executor status " +
                                                    std::to_string(static_cast<int>(result->code)) : message);
      }
    } catch (const EntryUnavailable &) {
      if (requested) request_posture(false);
      throw;
    } catch (const TunnelHandoff &) {
      if (requested) request_posture(false);
      throw;
    }
  }

  bool outside_passage() {
    if (passage_active_) return false;
    const Point point = position(chassis_pose().pose);
    return std::ranges::none_of(tunnels_, [&](const Tunnel &tunnel) { return tunnel.inside(point); });
  }

  bool recheck_detour(const Goal &goal, const TunnelHandoff &handoff, size_t attempts,
                      std::optional<double> deadline) {
    if (!handoff.detour || !deadline || attempts >= recheck_pauses.size()) return false;
    const double pause = recheck_pauses[attempts];
    const double resume = now().seconds() + pause;
    if (resume > *deadline || !outside_passage()) return false;
    const auto [length, direct] = *handoff.detour;
    RCLCPP_INFO(get_logger(), "Recheck detour %zu: %.2f vs %.2f m, pause=%.2f s", attempts + 1,
                length, direct, pause);
    wait(goal, [&] { return now().seconds() >= resume; }, 5s, "detour recheck timed out");
    return true;
  }

  ChildResult route(const Goal &goal, bool &posture_requested) {
    const auto &request = *goal->get_goal();
    if (request.pose.header.frame_id != "map") return navigate(goal, request).value();
    // The first /clock stamp can jump from zero past the pose timeout.
    wait(goal, [&] { return estimated_pose().has_value(); }, 5s,
         "localized chassis pose unavailable before navigation", true);
    const Point target = position(request.pose.pose);
    auto crossing = select_crossing(tunnels_, position(chassis_pose().pose), target, {});
    std::shared_ptr<const SearchPath> planned_path;
    Entries unavailable, completed, failed_approaches;
    bool retried_entry = false;
    size_t retries = 0;
    std::optional<double> recheck_deadline;
    while (true) {
      check_goal(goal);
      if (!crossing) {
        try {
          return navigate(goal, request, true).value();
        } catch (const TunnelHandoff &handoff) {
          if (recheck_detour(goal, handoff, retries, recheck_deadline)) {
            ++retries;
            continue;
          }
          crossing = handoff.crossing;
          planned_path = handoff.path;
          RCLCPP_INFO(get_logger(), "Planned route uses %s; switching to folded passage",
                      crossing->tunnel->name.c_str());
        }
      }
      const Point start = position(chassis_pose().pose);
      if (unavailable.contains(crossing->key()) || completed.contains(crossing->key())) {
        crossing = fallback_crossing(start, target, unavailable, completed);
      }
      const auto &[tunnel, direction] = *crossing;
      const auto name = tunnel->name.c_str();
      const bool inside = tunnel->inside(start);
      const bool already_folded = posture_requested;
      posture_requested = true;
      const auto advance = passage_step(goal, *tunnel, direction, inside);
      if (!inside) {
        RCLCPP_INFO(get_logger(), "Navigating to %s tunnel entry (direction %+d)", name, direction);
        try {
          approach(goal, *tunnel, direction, advance, already_folded);
        } catch (const TunnelHandoff &handoff) {
          posture_requested = false;
          if (recheck_detour(goal, handoff, retries, recheck_deadline)) {
            ++retries;
            crossing.reset();  // Replan to the original goal before rejecting this entry.
            continue;
          }
          unavailable.insert(crossing->key());
          const auto other = handoff.crossing.tunnel->name.c_str();
          if (handoff.crossing.tunnel != tunnel) {
            const auto required = handoff.crossing.key();
            if (tunnel_time_ && handoff.canceled && !retried_entry && failed_approaches.contains(required) &&
                !completed.contains(required) && outside_passage()) {
              unavailable.erase(required);
              retried_entry = true;
              RCLCPP_INFO(get_logger(), "Retrying %s entry after a new route through it", other);
            }
            RCLCPP_INFO(get_logger(), "Route to %s entry requires %s first", name, other);
            crossing = handoff.crossing;
          } else {
            RCLCPP_INFO(get_logger(), "Route to %s entry doubles back through the same tunnel", name);
          }
          continue;
        } catch (const EntryUnavailable &error) {
          posture_requested = false;
          failed_approaches.insert(crossing->key());
          unavailable.insert(crossing->key());
          RCLCPP_WARN(get_logger(), "Cannot approach %s entry (%+d): %s", name, direction, error.what());
          continue;
        }
      }
      RCLCPP_INFO(get_logger(), "Crossing tunnel at %g m/s: %s (%+d)", passage_speed_, name, direction);
      wait(goal, advance, 90s, "tunnel crossing timed out", false, 20ms);
      set_passage_owner(false);
      completed.insert(crossing->key());
      if (tunnel_time_) recheck_deadline = now().seconds() + recheck_window;
      failed_approaches.clear();
      unavailable.clear();
      const Point exit = position(chassis_pose().pose);
      crossing = home_crossing(exit, target, completed);
      if (!crossing && planned_path) {
        if (const auto next = select_planned_crossing(tunnels_, planned_path->points, completed)) {
          const auto *next_tunnel = next->tunnel;
          const Point entry = next_tunnel->coordinates({next_tunnel->entry(next->direction), next_tunnel->center});
          if (distance(exit, entry) <= 4.) crossing = next;
        }
      }
      if (crossing) {
        RCLCPP_INFO(get_logger(), "Cleared tunnel %s; keeping folded posture for %s (%+d)",
                    name, crossing->tunnel->name.c_str(), crossing->direction);
      } else {
        RCLCPP_INFO(get_logger(), "Cleared tunnel %s; restoring normal posture", name);
        request_posture(false);
        posture_requested = false;
      }
    }
  }

  void execute(const Goal &goal) {
    bool posture_requested = false;
    try {
      const auto result = route(goal, posture_requested);
      succeeded_ = result.code == Code::SUCCEEDED;
      result_ = result.result ? std::make_shared<Action::Result>(*result.result) : failure("Navigation executor returned no result");
    } catch (const std::exception &error) {
      succeeded_ = false;
      if (running()) {
        if (passage_active_) passage_pub_->publish(Twist{});
        if (posture_requested) request_posture(false);
        if (!goal->is_canceling()) RCLCPP_WARN(get_logger(), "%s", error.what());
      }
      result_ = failure(error.what());
    }
    if (running()) set_passage_owner(false);
    complete_ = true;
  }

  void finish_goal() {
    if (!complete_) return;
    completion_->cancel();
    worker_.join();
    // Finish on the executor so terminal states are serialized with cancel requests and child feedback.
    if (active_goal_->is_canceling()) active_goal_->canceled(failure("navigation canceled"));
    else if (succeeded_) active_goal_->succeed(result_);
    else active_goal_->abort(result_);
    active_goal_.reset();
  }

  tf2_ros::Buffer tf_;
  tf2_ros::TransformListener listener_;
  std::vector<Tunnel> tunnels_;
  double passage_speed_, recovery_max_speed_;
  bool tunnel_time_;
  nlohmann::json epoch_;

  std::mutex samples_mutex_;
  std::optional<int64_t> odom_stamp_;
  double speed_ = 0.;
  Posture posture_;
  std::shared_ptr<const SearchPath> global_path_ = std::make_shared<SearchPath>();
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
  rclcpp::Subscription<String>::SharedPtr gimbal_sub_;
  rclcpp::Publisher<String>::SharedPtr posture_pub_;
  rclcpp::Publisher<Bool>::SharedPtr passage_owner_;
  rclcpp::Publisher<Twist>::SharedPtr passage_pub_;

  rclcpp_action::Client<Action>::SharedPtr nav_;
  rclcpp_action::Server<Action>::SharedPtr goals_;
  rclcpp::TimerBase::SharedPtr completion_;
  Goal active_goal_;  // Executor thread.
  std::thread worker_;
  std::atomic<bool> complete_{false}, stopping_{false};
  Action::Result::SharedPtr result_;
  bool succeeded_ = false;
  bool passage_active_ = false;
  std::optional<std::pair<int64_t, double>> sample_y_;
  double rate_y_ = 0.;
};

}  // namespace
}  // namespace sentry::tunnel

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<sentry::tunnel::TunnelNavigation>());
  rclcpp::shutdown();
  return 0;
}
