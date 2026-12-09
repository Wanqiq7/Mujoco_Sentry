#include <yaml-cpp/yaml.h>

#include <fstream>
#include <map>
#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <set>
#include <string>
#include <tf2_msgs/msg/tf_message.hpp>
#include <utility>

namespace {
std::string publisher(const rclcpp::MessageInfo& info) {
  constexpr char hex[] = "0123456789abcdef";
  std::string result;
  for (const auto byte : info.get_rmw_message_info().publisher_gid.data) {
    result += hex[byte >> 4];
    result += hex[byte & 15];
  }
  return result;
}

class TransformAudit : public rclcpp::Node {
 public:
  explicit TransformAudit(std::string output) : Node("sentry_tf_audit"), output_(output) {
    clock_ = create_subscription<rosgraph_msgs::msg::Clock>(
        "/clock", 100,
        [this](const rosgraph_msgs::msg::Clock& msg, const rclcpp::MessageInfo& info) {
          const int64_t now = int64_t(msg.clock.sec) * 1000000000 + msg.clock.nanosec;
          if (now < previous_time_) ++epoch_;
          previous_time_ = now;
          clocks_[epoch_].insert(publisher(info));
        });
    const auto record = [this](const tf2_msgs::msg::TFMessage& msg,
                               const rclcpp::MessageInfo& info) {
      for (const auto& tf : msg.transforms)
        edges_[epoch_][{tf.header.frame_id, tf.child_frame_id}].insert(publisher(info));
    };
    dynamic_ = create_subscription<tf2_msgs::msg::TFMessage>("/tf", 100, record);
    fixed_ = create_subscription<tf2_msgs::msg::TFMessage>(
        "/tf_static", rclcpp::QoS(100).transient_local(), record);
    save();
  }

  void save() const {
    YAML::Node document;
    document["ready"] = true;
    for (int epoch = 0; epoch <= epoch_; ++epoch) {
      YAML::Node entry;
      entry["epoch"] = epoch;
      entry["clock_publisher_gids"] = YAML::Node(YAML::NodeType::Sequence);
      if (const auto it = clocks_.find(epoch); it != clocks_.end())
        for (const auto& gid : it->second) entry["clock_publisher_gids"].push_back(gid);
      entry["edges"] = YAML::Node(YAML::NodeType::Sequence);
      if (const auto it = edges_.find(epoch); it != edges_.end()) {
        for (const auto& [edge, gids] : it->second) {
          YAML::Node value;
          value["parent"] = edge.first;
          value["child"] = edge.second;
          for (const auto& gid : gids) value["publisher_gids"].push_back(gid);
          entry["edges"].push_back(value);
        }
      }
      document["epochs"].push_back(entry);
    }
    std::ofstream(output_) << document << '\n';
  }

 private:
  std::string output_;
  int epoch_ = 0;
  int64_t previous_time_ = -1;
  std::map<int, std::set<std::string>> clocks_;
  std::map<int, std::map<std::pair<std::string, std::string>, std::set<std::string>>> edges_;
  rclcpp::Subscription<rosgraph_msgs::msg::Clock>::SharedPtr clock_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr dynamic_, fixed_;
};
}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  if (argc != 2) return 2;
  auto node = std::make_shared<TransformAudit>(argv[1]);
  rclcpp::spin(node);
  node->save();
  rclcpp::shutdown();
}
