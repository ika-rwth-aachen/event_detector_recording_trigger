// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <event_detector/AnalysisRule.hpp>
#include <event_detector/datatypes.hpp>
#include <event_detector_bag_recording_msgs/msg/end_recording.hpp>
#include <event_detector_bag_recording_msgs/msg/start_recording.hpp>

namespace event_detector_recording_trigger_plugin {

namespace ed = event_detector;
/**
 * @brief Base analysis rule that publishes bag-recording start/stop triggers to a set of clients.
 */
class BagRecordingTriggerRule : public ed::AnalysisRule {
 public:
  /**
   * @brief Sets up publishers for the configured start/stop recording topics.
   */
  void onInitialize() override;

 protected:
  /**
   * @brief Sends Bag recording trigger message to all clients.
   */
  void start(rclcpp::Duration past_duration,
             rclcpp::Duration future_duration,
             const std::vector<std::string>& clients,
             const std::string& id);
  /**
   * @brief Sends Bag recording stop message.
  */
  void stop(const std::vector<std::string>& clients, const std::string& id);

 protected:
  std::vector<std::string> target_clients_;

  std::map<std::string, std::string> start_topics_;
  std::map<std::string, rclcpp::Publisher<event_detector_bag_recording_msgs::msg::StartRecording>::SharedPtr> start_publishers_;

  std::map<std::string, std::string> stop_topics_;
  std::map<std::string, rclcpp::Publisher<event_detector_bag_recording_msgs::msg::EndRecording>::SharedPtr> stop_publishers_;

  std::map<std::string, std::vector<std::string>> target_topics_;
};

}  // namespace event_detector_recording_trigger_plugin
