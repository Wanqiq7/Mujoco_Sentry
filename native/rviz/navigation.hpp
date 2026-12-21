#pragma once

#include <chrono>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <rviz_common/panel.hpp>
#include <rviz_default_plugins/tools/pose/pose_tool.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/string.hpp>

class QLabel;
class QDoubleSpinBox;
class QPushButton;
class QTimer;

namespace sentry_rviz {

class NavigationPanel : public rviz_common::Panel {
 public:
  explicit NavigationPanel(QWidget* parent = nullptr);
  ~NavigationPanel() override;
  void onInitialize() override;

 private:
  void tick();
  void render(const std::string& report);
  rclcpp::Node::SharedPtr node_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr goals_;
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr cancel_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr status_;
  QTimer* timer_;
  QLabel *connection_, *executor_state_, *task_, *gate_, *goal_, *distance_, *message_;
  QDoubleSpinBox *x_, *y_, *yaw_;
  QPushButton *send_, *stop_, *pick_;
  std::chrono::steady_clock::time_point received_{};
  std::string goal_signature_;
};

class NavigationGoalTool : public rviz_default_plugins::tools::PoseTool {
 public:
  NavigationGoalTool();
  void onInitialize() override;

 protected:
  void onPoseSet(double x, double y, double theta) override;

 private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr goals_;
};

}  // namespace sentry_rviz
