// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <event_detector/AnalysisRule.hpp>
#include <event_detector/datatypes.hpp>
#include <event_detector_bag_recording_msgs/msg/end_recording.hpp>
#include <event_detector_bag_recording_msgs/msg/start_recording.hpp>
#include <event_detector_recording_trigger_plugin/BagRecordingTriggerRule.hpp>
#include <set>

namespace event_detector_recording_trigger_plugin
{

/**
 * @brief Rule to trigger storage of data buffered by event detector based on proximity of actors
 *
 */
class BagRecordingProximityRule : public event_detector::AnalysisRule {
 public:
  /**
   * @brief Loads rule parameters from configuration
   */
  void loadRuleParameters() override;

  /**
   * @brief Returns the name of the rule
   * @return Name of the rule
   */
  std::string getRuleName() const override;

  /**
   * @brief Initializes the rule
   */
  void onInitialize() override;

 protected:

  /**
   * @brief Calculates the Euclidean distance between two poses
   * @param pose1 The first pose
   * @param pose2 The second pose
   * @return The Euclidean distance between the two poses
   */
  double calculateDistance(const geometry_msgs::msg::Pose& pose1, const geometry_msgs::msg::Pose& pose2) const;

  /**
   * @brief Evaluates the rule to determine if recording should start or stop
   */
  void evaluate() override;

  /**
   * @brief Starts recording based on the proximity of topics
   * @param topic1 First topic
   * @param topic2 Second topic
   */
  void startRecording(const std::string& topic1, const std::string& topic2);

  /**
   * @brief Stops recording for the specified topics
   * @param topic1 First topic
   * @param topic2 Second topic
   */
  void stopRecording(const std::string& topic1, const std::string& topic2);

  /**
   * @brief Checks if a recording session is already active for the specified topics
   * @param topic1 First topic
   * @param topic2 Second topic
   * @return True if a recording is active, false otherwise
   */
  bool isRecordingActive(const std::string& topic1, const std::string& topic2);

  /**
   * @brief Validates the recording times
   * @param start_time Start time of the recording
   * @param end_time End time of the recording
   * @param now Current time
   * @return True if the times are valid, false otherwise
   */
  bool validateRecordingTimes(const rclcpp::Time& start_time, const rclcpp::Time& end_time, const rclcpp::Time& now);

  /**
   * @brief Receives notification that a recording has ended. Deletes it from the active recordings.
   *
   */
  void handleEndRecording(event_detector_bag_recording_msgs::msg::EndRecording::ConstSharedPtr request);

  /**
   * @brief Stores active recordings with their associated IDs
   */
  std::map<std::tuple<std::string, std::string>, std::string> active_recordings_;

  /**
   * @brief Publisher for start recording messages
   */
  rclcpp::Publisher<event_detector_bag_recording_msgs::msg::StartRecording>::SharedPtr start_recording_publisher_;

  /**
   * @brief Publisher for end recording messages
   */
  rclcpp::Publisher<event_detector_bag_recording_msgs::msg::EndRecording>::SharedPtr end_recording_publisher_;

  /**
   * @brief Subscriber for end recording messages
   */
  rclcpp::Subscription<event_detector_bag_recording_msgs::msg::EndRecording>::SharedPtr end_recording_subscription_;

  /**
   * @brief Topics that trigger the recording
   */
  std::vector<std::string> trigger_topics_{};

  /**
   * @brief Topics to be recorded
   */
  std::vector<std::string> record_topics_{};

  /**
   * @brief Maximum distance to start recording
   */
  double max_distance_to_start_recording_{40};

  /**
   * @brief Minimum distance to stop recording
   */
  double min_distance_to_stop_recording_{60};

  /**
   * @brief Maximum duration for recording
   */
  double max_duration_{15.0};

  /**
   * @brief Duration before the actual event to start recording
   */
  double lead_time_{0.0};

  /**
   * @brief Topic for start recording messages
   */
  std::string start_recording_topic_{"~/start_recording"};

  /**
   * @brief Topic for end recording messages
   */
  std::string end_recording_topic_{"~/end_recording"};
};

}  // namespace event_detector_recording_trigger_plugin
