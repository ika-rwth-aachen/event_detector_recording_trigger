// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: Apache-2.0

#include <event_detector/EventDetector.hpp>
#include <event_detector_recording_trigger_plugin/BagRecordingTriggerRule.hpp>
namespace event_detector_recording_trigger_plugin
{
void BagRecordingTriggerRule::onInitialize() {
  // Load target clients with a default empty list if not set
  this->loadRuleParameter<std::vector<std::string>>("target_clients", target_clients_, {});

  // Start topics
  for (const std::string& client : target_clients_) {
    this->loadRuleParameter<std::string>("start_topics." + client, start_topics_[client], "");
  }

  // Stop topics
  for (const std::string& client : target_clients_) {
    this->loadRuleParameter<std::string>("stop_topics." + client, stop_topics_[client], "");
  }

  // Topics to record
  for (const std::string& client : target_clients_) {
    this->loadRuleParameter<std::vector<std::string>>("target_topics." + client, target_topics_[client], {});
  }

  // set up publishers
  for (const std::string& client : target_clients_) {
    if (start_topics_.find(client) != start_topics_.end()) {
      start_publishers_[client] =
          ed_->create_publisher<event_detector_bag_recording_msgs::msg::StartRecording>(start_topics_[client], 100);
    }
    if (stop_topics_.find(client) != stop_topics_.end()) {
      stop_publishers_[client] =
          ed_->create_publisher<event_detector_bag_recording_msgs::msg::EndRecording>(stop_topics_[client], 100);
    }
  }
}

void BagRecordingTriggerRule::start(rclcpp::Duration past_duration, rclcpp::Duration future_duration,
                                    const std::vector<std::string>& clients, const std::string& id) {
  RCLCPP_INFO(ed_->get_logger(), "Sending request to start recording with id %s.", id.c_str());

  rclcpp::Time now = ed_->now();
  rclcpp::Time start = now - past_duration;
  rclcpp::Time end = now + future_duration;

  // get rule name without plugin name
  std::string rule = getRuleName();
  size_t pos = rule.rfind(':');
  std::string rule_stripped = pos < rule.size() ? rule.substr(pos + 1) : rule;

  for (const std::string& client : clients) {
    if (start_publishers_.find(client) == start_publishers_.end()) {
      RCLCPP_WARN(ed_->get_logger(), "Skipping sending start request to client %s. No publisher set up.",
                  client.c_str());
      continue;
    }
    event_detector_bag_recording_msgs::msg::StartRecording::UniquePtr msg =
        std::make_unique<event_detector_bag_recording_msgs::msg::StartRecording>();
    msg->recording_id = id;
    msg->start_time = now - past_duration;
    msg->end_time = now + future_duration;
    msg->topics = target_topics_[client];
    msg->rule = rule_stripped;
    msg->scenario_participants = clients;
    start_publishers_[client]->publish(std::move(msg));
  }
}

void BagRecordingTriggerRule::stop(const std::vector<std::string>& clients, const std::string& id) {
  RCLCPP_INFO(ed_->get_logger(), "Sending request to stop recording with id %s.", id.c_str());
  for (const std::string& client : clients) {
    if (stop_publishers_.find(client) == stop_publishers_.end()) {
      RCLCPP_WARN(ed_->get_logger(), "Skipping sending stop request to client %s: No publisher set up.",
                  client.c_str());
      continue;
    }
    event_detector_bag_recording_msgs::msg::EndRecording::UniquePtr msg =
        std::make_unique<event_detector_bag_recording_msgs::msg::EndRecording>();
    msg->recording_id = id;
    stop_publishers_[client]->publish(std::move(msg));
  }
}

}  // namespace event_detector_recording_trigger_plugin
