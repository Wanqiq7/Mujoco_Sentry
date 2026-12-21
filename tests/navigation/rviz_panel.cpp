// Real Qt/RViz plugin test: buttons, map mouse gestures, stale status and reload.
#include <QApplication>
#include <QDoubleSpinBox>
#include <QLabel>
#include <QPushButton>
#include <QTest>
#include <cmath>
#include <fstream>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <iostream>
#include <rclcpp/rclcpp.hpp>
#include <rviz_common/render_panel.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction.hpp>
#include <rviz_common/tool.hpp>
#include <rviz_common/tool_manager.hpp>
#include <rviz_common/visualization_frame.hpp>
#include <rviz_common/visualization_manager.hpp>
#include <rviz_common/yaml_config_reader.hpp>
#include <rviz_rendering/render_window.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/string.hpp>
#include <stdexcept>

int main(int argc, char** argv) {
  if (argc != 3) return 2;
  rclcpp::init(argc, argv);
  QApplication app(argc, argv);
  auto observer = std::make_shared<rclcpp::Node>("sentry_rviz_ui_check");
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(observer);
  auto report = observer->create_publisher<std_msgs::msg::String>("/sentry/navigation/status",
                                                                  rclcpp::QoS(1).transient_local());
  int poses = 0, cancellations = 0;
  geometry_msgs::msg::PoseStamped last_pose;
  auto goals = observer->create_subscription<geometry_msgs::msg::PoseStamped>(
      "/sentry/rviz/goal_pose", 10, [&](geometry_msgs::msg::PoseStamped::ConstSharedPtr msg) {
        ++poses;
        last_pose = *msg;
      });
  auto cancel = observer->create_subscription<std_msgs::msg::Empty>(
      "/sentry/rviz/cancel", 10, [&](std_msgs::msg::Empty::ConstSharedPtr) { ++cancellations; });
  const std::string active =
      R"({"version":1,"connected":true,"executor":"active","executor_task":"executing","state":"executing","gate":"WAITING FOR AUTONAV","can_cancel":true,"distance_remaining":3.25,"goal":{"x":1.25,"y":-2,"yaw":1.57},"message":"Navigation accepted the goal."})";
  bool reporting = true;
  auto wait = [&](auto predicate, int milliseconds = 5000) {
    auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(milliseconds);
    while (!predicate()) {
      if (std::chrono::steady_clock::now() > end)
        throw std::runtime_error("Qt/RViz check timed out");
      if (reporting) {
        std_msgs::msg::String msg;
        msg.data = active;
        report->publish(msg);
      }
      executor.spin_some();
      app.processEvents();
      QTest::qWait(20);
    }
  };
  try {
    auto ros_node =
        std::make_shared<rviz_common::ros_integration::RosNodeAbstraction>("rviz_ui_check");
    rviz_common::VisualizationFrame frame(ros_node, nullptr);
    frame.setApp(&app);
    frame.initialize(ros_node, argv[1]);
    frame.show();
    for (int epoch = 0; epoch < 2; ++epoch) {
      if (epoch) {
        rviz_common::Config config;
        rviz_common::YamlConfigReader reader;
        reader.readFile(config, argv[1]);
        frame.load(config);
      }
      std::cout << "Checking panel epoch " << epoch << std::endl;
      auto* panel = frame.findChild<QWidget*>("sentry_navigation_panel");
      if (!panel) throw std::runtime_error("Custom panel did not load");
      auto* send = panel->findChild<QPushButton*>("send_goal");
      auto* stop = panel->findChild<QPushButton*>("cancel_goal");
      auto* pick = panel->findChild<QPushButton*>("pick_goal");
      wait([&] { return send->isEnabled() && stop->isEnabled(); });
      if (panel->findChild<QLabel*>("executor_distance")->text() != "3.25 m" ||
          panel->findChild<QLabel*>("handover_state")->text() != "WAITING FOR AUTONAV")
        throw std::runtime_error("Executor progress or handover state was not rendered");
      panel->findChild<QDoubleSpinBox*>("goal_x")->setValue(1.25);
      panel->findChild<QDoubleSpinBox*>("goal_y")->setValue(-2.0);
      panel->findChild<QDoubleSpinBox*>("goal_yaw")->setValue(90);
      int before = poses;
      QTest::mouseClick(send, Qt::LeftButton);
      wait([&] { return poses == before + 1; });
      if (last_pose.header.frame_id != "map" || last_pose.pose.position.x != 1.25 ||
          last_pose.pose.position.y != -2 ||
          std::abs(last_pose.pose.orientation.z - std::sqrt(.5)) > 1e-6)
        throw std::runtime_error("Coordinate goal changed on publication");
      QTest::mouseClick(stop, Qt::LeftButton);
      wait([&] { return cancellations == epoch + 1; });
      QTest::mouseClick(pick, Qt::LeftButton);
      auto* manager = frame.getManager();
      if (manager->getToolManager()->getCurrentTool()->getClassId() != "sentry_rviz/NavigationGoal")
        throw std::runtime_error("Pick goal did not activate the custom tool");
      auto* window = manager->getRenderPanel()->getRenderWindow();
      const QPoint point(window->width() / 2, window->height() / 2);
      QTest::mousePress(window, Qt::LeftButton, Qt::NoModifier, point);
      QTest::mouseMove(window, point + QPoint(40, 0));
      QTest::mouseRelease(window, Qt::LeftButton, Qt::NoModifier, point + QPoint(40, 0));
      wait([&] { return poses == before + 2; });
      if (last_pose.header.frame_id != "map") throw std::runtime_error("Map tool frame changed");
      if (!epoch) panel->grab().save(argv[2]);
      reporting = false;
      wait([&] { return !send->isEnabled() && !stop->isEnabled() && !pick->isEnabled(); }, 4000);
      if (!panel->findChild<QLabel*>("connection")->text().contains("expired"))
        throw std::runtime_error("Expired status remained visible as current");
      reporting = true;
      wait([&] { return send->isEnabled(); });
    }
    std::ifstream maps("/proc/self/maps");
    std::string line;
    while (std::getline(maps, line)) {
      if (line.find("libnav2_rviz_plugins") != std::string::npos)
        throw std::runtime_error("Legacy Nav2 RViz library is still loaded");
    }
    std::cout << "PASS: installed plugins, coordinate/cancel buttons, map mouse goals, "
                 "status expiry/reconnection and reload; no Nav2 RViz library loaded\n";
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
  executor.remove_node(observer);
  rclcpp::shutdown();
  return 0;
}
