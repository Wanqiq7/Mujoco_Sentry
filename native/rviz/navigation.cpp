#include "navigation.hpp"

#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QJsonDocument>
#include <QJsonObject>
#include <QLabel>
#include <QPushButton>
#include <QTimer>
#include <QVBoxLayout>
#include <cmath>
#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction_iface.hpp>
#include <rviz_common/tool_manager.hpp>

namespace sentry_rviz {
namespace {
constexpr auto goal_topic = "/sentry/rviz/goal_pose";
geometry_msgs::msg::PoseStamped pose(double x, double y, double yaw) {
  geometry_msgs::msg::PoseStamped msg;
  msg.header.frame_id = "map";
  msg.pose.position.x = x;
  msg.pose.position.y = y;
  msg.pose.orientation.z = std::sin(yaw / 2);
  msg.pose.orientation.w = std::cos(yaw / 2);
  return msg;
}
QString stateName(const QString& state) {
  auto text = state;
  text.replace('_', ' ');
  if (!text.isEmpty()) text[0] = text[0].toUpper();
  return text;
}
}  // namespace

NavigationPanel::NavigationPanel(QWidget* parent) : Panel(parent) {
  setObjectName("sentry_navigation_panel");
  setMinimumWidth(300);
  auto* layout = new QVBoxLayout(this);
  auto* title = new QLabel("Sentry Navigation", this);
  auto font = title->font();
  font.setBold(true);
  title->setFont(font);
  layout->addWidget(title);
  auto* form = new QFormLayout;
  auto label = [&](const char* name, const char* text) {
    auto* item = new QLabel(text, this);
    item->setObjectName(name);
    item->setWordWrap(true);
    item->setTextFormat(Qt::PlainText);
    item->setTextInteractionFlags(Qt::TextSelectableByMouse);
    return item;
  };
  connection_ = label("connection", "Waiting for navigation control");
  executor_state_ = label("executor_state", "Unknown");
  task_ = label("task_state", "Idle");
  gate_ = label("handover_state", "—");
  goal_ = label("goal_state", "—");
  distance_ = label("executor_distance", "—");
  form->addRow("Connection", connection_);
  form->addRow("Executor", executor_state_);
  form->addRow("Goal", task_);
  form->addRow("Control", gate_);
  form->addRow("Target (map)", goal_);
  form->addRow("Executor distance", distance_);
  layout->addLayout(form);
  auto* coordinates = new QFormLayout;
  auto number = [&](const char* name, double limit, const char* suffix) {
    auto* input = new QDoubleSpinBox(this);
    input->setObjectName(name);
    input->setRange(-limit, limit);
    input->setDecimals(3);
    input->setSuffix(suffix);
    return input;
  };
  x_ = number("goal_x", 10000, " m");
  y_ = number("goal_y", 10000, " m");
  yaw_ = number("goal_yaw", 180, " °");
  coordinates->addRow("X", x_);
  coordinates->addRow("Y", y_);
  coordinates->addRow("Heading", yaw_);
  layout->addLayout(coordinates);
  pick_ = new QPushButton("Pick goal on map", this);
  pick_->setObjectName("pick_goal");
  layout->addWidget(pick_);
  auto* buttons = new QHBoxLayout;
  send_ = new QPushButton("Send goal", this);
  send_->setObjectName("send_goal");
  stop_ = new QPushButton("Cancel goal", this);
  stop_->setObjectName("cancel_goal");
  buttons->addWidget(send_);
  buttons->addWidget(stop_);
  layout->addLayout(buttons);
  message_ =
      label("navigation_message", "Choose a map goal or enter coordinates in the map frame.");
  layout->addWidget(message_);
  layout->addStretch();
  send_->setEnabled(false);
  stop_->setEnabled(false);
  pick_->setEnabled(false);
  connect(send_, &QPushButton::clicked, this, [this] {
    auto msg = pose(x_->value(), y_->value(), yaw_->value() * std::acos(-1) / 180.0);
    msg.header.stamp = node_->now();
    goals_->publish(msg);
  });
  connect(stop_, &QPushButton::clicked, this, [this] { cancel_->publish(std_msgs::msg::Empty{}); });
  connect(pick_, &QPushButton::clicked, this, [this] {
    if (!getDisplayContext()) return;
    auto* tools = getDisplayContext()->getToolManager();
    for (int i = 0; i < tools->numTools(); ++i) {
      auto* tool = tools->getTool(i);
      if (tool->getClassId() == "sentry_rviz/NavigationGoal") {
        tools->setCurrentTool(tool);
        break;
      }
    }
  });
  timer_ = new QTimer(this);
  connect(timer_, &QTimer::timeout, this, [this] { tick(); });
}

void NavigationPanel::onInitialize() {
  node_ = std::make_shared<rclcpp::Node>(
      "sentry_navigation_panel",
      rclcpp::NodeOptions().use_global_arguments(false).append_parameter_override("use_sim_time",
                                                                                  true));
  goals_ = node_->create_publisher<geometry_msgs::msg::PoseStamped>(goal_topic, 10);
  cancel_ = node_->create_publisher<std_msgs::msg::Empty>("/sentry/rviz/cancel", 10);
  status_ = node_->create_subscription<std_msgs::msg::String>(
      "/sentry/navigation/status",
      rclcpp::QoS(1).transient_local().lifespan(std::chrono::seconds(2)),
      [this](std_msgs::msg::String::ConstSharedPtr msg) { render(msg->data); });
  executor_.add_node(node_);
  timer_->start(100);
}

NavigationPanel::~NavigationPanel() {
  timer_->stop();
  if (node_) executor_.remove_node(node_);
}

void NavigationPanel::tick() {
  // Callbacks only render immutable reports; action ownership stays in the
  // controller process. No action handle can be invalidated inside this loop.
  if (rclcpp::ok()) executor_.spin_some(std::chrono::milliseconds(3));
  if (std::chrono::steady_clock::now() - received_ > std::chrono::seconds(2)) {
    connection_->setText("Disconnected / status expired");
    executor_state_->setText("Unknown");
    task_->setText("Unknown");
    gate_->setText("—");
    distance_->setText("—");
    message_->setText("Navigation status is unavailable. Waiting for reconnection.");
    send_->setEnabled(false);
    stop_->setEnabled(false);
    pick_->setEnabled(false);
  }
}

void NavigationPanel::render(const std::string& report) {
  const auto document = QJsonDocument::fromJson(QByteArray::fromStdString(report));
  if (!document.isObject()) return;
  const auto data = document.object();
  if (data["version"].toInt() != 1) return;
  received_ = std::chrono::steady_clock::now();
  const bool connected = data["connected"].toBool();
  connection_->setText(connected ? "Connected" : "Navigation server unavailable");
  const auto lifecycle = data["executor"].toString();
  executor_state_->setText(stateName(lifecycle) + " / " +
                           stateName(data["executor_task"].toString()));
  task_->setText(stateName(data["state"].toString()));
  const auto gate = data["gate"].toString();
  gate_->setText(gate.isEmpty() ? "No handover gate" : gate);
  const auto goal = data["goal"].toObject();
  if (!goal.isEmpty()) {
    goal_->setText(QString("%1 m, %2 m, %3°")
                       .arg(goal["x"].toDouble(), 0, 'f', 2)
                       .arg(goal["y"].toDouble(), 0, 'f', 2)
                       .arg(goal["yaw"].toDouble() * 180 / std::acos(-1), 0, 'f', 1));
    const auto signature = QJsonDocument(goal).toJson(QJsonDocument::Compact).toStdString();
    if (signature != goal_signature_) {
      goal_signature_ = signature;
      x_->setValue(goal["x"].toDouble());
      y_->setValue(goal["y"].toDouble());
      yaw_->setValue(goal["yaw"].toDouble() * 180 / std::acos(-1));
    }
  } else
    goal_->setText("—");
  distance_->setText(data["distance_remaining"].isDouble()
                         ? QString::number(data["distance_remaining"].toDouble(), 'f', 2) + " m"
                         : "—");
  auto message = data["message"].toString();
  const auto result = data["result"].toObject();
  if (!result.isEmpty())
    message += QString(" (result %1, code %2)")
                   .arg(result["status"].toInt())
                   .arg(result["error_code"].toInt());
  message_->setText(message);
  const bool enabled = connected && lifecycle == "active";
  send_->setEnabled(enabled);
  pick_->setEnabled(enabled);
  stop_->setEnabled(connected && data["can_cancel"].toBool());
}

NavigationGoalTool::NavigationGoalTool() {
  shortcut_key_ = 'g';
  setName("Navigation Goal");
}

void NavigationGoalTool::onInitialize() {
  PoseTool::onInitialize();
  node_ = context_->getRosNodeAbstraction().lock()->get_raw_node();
  goals_ = node_->create_publisher<geometry_msgs::msg::PoseStamped>(goal_topic, 10);
}

void NavigationGoalTool::onPoseSet(double x, double y, double theta) {
  // Coordinates must keep their physical frame meaning. A changed RViz fixed
  // frame must never silently be interpreted as map coordinates.
  if (context_->getFixedFrame() != "map") {
    setStatus("Set the RViz fixed frame to map before choosing a navigation goal.");
    return;
  }
  auto msg = pose(x, y, theta);
  msg.header.stamp = node_->now();
  goals_->publish(msg);
}
}  // namespace sentry_rviz

PLUGINLIB_EXPORT_CLASS(sentry_rviz::NavigationPanel, rviz_common::Panel)
PLUGINLIB_EXPORT_CLASS(sentry_rviz::NavigationGoalTool, rviz_common::Tool)
