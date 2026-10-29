// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: Apache-2.0

#include <chrono>
#include <event_detector/EventDetector.hpp>
#include <event_detector_recording_trigger_plugin/rules/bag_recording_proximity/BagRecordingProximityRule.hpp>
#include <perception_msgs_utils/object_access.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <unordered_set>
#include <vector>

PLUGINLIB_EXPORT_CLASS(event_detector_recording_trigger_plugin::BagRecordingProximityRule,
                       event_detector::AnalysisRule)

using namespace std::chrono_literals;

namespace event_detector_recording_trigger_plugin
{

std::string BagRecordingProximityRule::getRuleName() const {
  return "event_detector_recording_trigger_plugin::BagRecordingProximityRule";
}

void BagRecordingProximityRule::onInitialize() {
  loadRuleParameters();

  // Create publishers for start and end recording messages
  start_recording_publisher_ = ed_->create_publisher<event_detector_bag_recording_msgs::msg::StartRecording>(
      start_recording_topic_, rclcpp::QoS{100});
  end_recording_publisher_ = ed_->create_publisher<event_detector_bag_recording_msgs::msg::EndRecording>(
      end_recording_topic_, rclcpp::QoS{100});
  // Create subscriptions for end recording messages
  end_recording_subscription_ = ed_->create_subscription<event_detector_bag_recording_msgs::msg::EndRecording>(
      end_recording_topic_, rclcpp::QoS{100}, std::bind(&BagRecordingProximityRule::handleEndRecording, this, std::placeholders::_1));
}

void BagRecordingProximityRule::loadRuleParameters() {
  // Load parameters for the rule from the configuration
  this->loadRuleParameter<std::vector<std::string>>("trigger_topics", trigger_topics_, {});
  this->loadRuleParameter<std::vector<std::string>>("record_topics", record_topics_, {});
  this->loadRuleParameter<double>("max_distance_to_start_recording", max_distance_to_start_recording_, 40.0);
  this->loadRuleParameter<double>("min_distance_to_end_recording", min_distance_to_stop_recording_, 60.0);
  this->loadRuleParameter<double>("max_duration", max_duration_, 15.0);
  this->loadRuleParameter<std::string>("start_recording_topic", start_recording_topic_, "~/start_recording");
  this->loadRuleParameter<std::string>("end_recording_topic", end_recording_topic_, "~/end_recording");
  this->loadRuleParameter<double>("lead_time", lead_time_, 0.0);

  // Validate that required topics are provided
  if (trigger_topics_.empty() || record_topics_.empty()) {
    RCLCPP_ERROR(ed_->get_logger(), "Trigger topics or record topics are not configured. This is required.");
    rclcpp::shutdown();
    return;
  }

  // Validate max_duration to ensure it's positive
  if (max_duration_ <= 0) {
    RCLCPP_ERROR(ed_->get_logger(), "Max duration must be positive.");
  }

  // Validate distance parameters to ensure logical consistency
  if (max_distance_to_start_recording_ >= min_distance_to_stop_recording_) {
    RCLCPP_ERROR(ed_->get_logger(), "Max distance to start recording must be smaller than min distance to stop recording. Otherwise, the recording will immediately stop after starting.");
  }
}

bool BagRecordingProximityRule::validateRecordingTimes(const rclcpp::Time& start_time, const rclcpp::Time& end_time, const rclcpp::Time& now) {
  // Ensure start time is before end time
  if (start_time > end_time) {
    RCLCPP_ERROR(ed_->get_logger(), "Start time is later than end time. Skipping recording.");
    return false;
  }

  // Warn if the entire recording period is in the past, which is permitted but unusual
  if (end_time < now && start_time < now) {
    RCLCPP_WARN(ed_->get_logger(), "Start and end time of recording are in the past. Consider decreasing the lead time or increasing the maximum duration.");
  }

  // Warn if the start time is in the future, indicating that the triggering event will not be recorded
  if (start_time > now) {
    RCLCPP_WARN(ed_->get_logger(), "Start time of recording is in the future. The triggering event will not be part of the recording. Consider increasing the lead time.");
  }

  return true;
}

void BagRecordingProximityRule::handleEndRecording(event_detector_bag_recording_msgs::msg::EndRecording::ConstSharedPtr request) {
  // The triggered event detector may end a recording itself and send a message to notify the trigger
  RCLCPP_INFO(ed_->get_logger(), "Received end recording request for recording ID %s", request->recording_id.c_str());

  auto it = std::find_if(active_recordings_.begin(), active_recordings_.end(),
                         [&](const auto& pair) { return pair.second == request->recording_id; });
  if (it != active_recordings_.end()) {
    active_recordings_.erase(it);
    RCLCPP_INFO(ed_->get_logger(), "Handled end recording with ID %s", request->recording_id.c_str());
  }
}

bool BagRecordingProximityRule::isRecordingActive(const std::string& topic1, const std::string& topic2) {
  // Check if a recording is already active for the given topics
  auto it = active_recordings_.find({topic1, topic2});
  if (it != active_recordings_.end()) {
    RCLCPP_WARN(ed_->get_logger(), "Recording already active for trigger topics %s and %s. Skipping new request.", topic1.c_str(), topic2.c_str());
    return true;
  }
  return false;
}

void BagRecordingProximityRule::startRecording(const std::string& topic1, const std::string& topic2) {
  // Avoid starting a new recording if one is already active for the same topics
  if (isRecordingActive(topic1, topic2)) {
    return;
  }

  rcl_time_point_value_t recording_id = ed_->get_clock()->now().nanoseconds();
  auto request = std::make_shared<event_detector_bag_recording_msgs::msg::StartRecording>();
  rclcpp::Time now = ed_->now();

  // Set the start and end times for the recording
  rclcpp::Time start_time = now - rclcpp::Duration::from_seconds(lead_time_);
  rclcpp::Time end_time = start_time + rclcpp::Duration::from_seconds(max_duration_);

  request->start_time = start_time;
  request->end_time = end_time;

  // Validate the recording times before proceeding
  if (!validateRecordingTimes(request->start_time, request->end_time, now)) {
    return;
  }

  // Mark this recording as active
  active_recordings_[{topic1, topic2}] = std::to_string(recording_id);

  // Populate the recording request
  request->topics = record_topics_;
  request->recording_id = std::to_string(recording_id);
  start_recording_publisher_->publish(*request);

  // Calculate times for logging before setting the request fields
  double start_time_sec = start_time.seconds() + start_time.nanoseconds() * 1e-9;
  double end_time_sec = end_time.seconds() + end_time.nanoseconds() * 1e-9;
  double duration_sec = end_time_sec - start_time_sec;

  // Log the start time and duration
  RCLCPP_INFO(ed_->get_logger(), "Triggering recording with ID %s starting from %.9f for duration %.6f seconds until %.9f",
              request->recording_id.c_str(),
              start_time_sec,
              duration_sec,
              end_time_sec);
}

void BagRecordingProximityRule::stopRecording(const std::string& topic1, const std::string& topic2) {
  // Stop the recording if it's active
  if (active_recordings_.count({topic1, topic2}) == 0) {
    RCLCPP_WARN(ed_->get_logger(), "No recording active for trigger topics %s and %s. Skipping stop request.", topic1.c_str(), topic2.c_str());
    return;
  }

  auto request = std::make_shared<event_detector_bag_recording_msgs::msg::EndRecording>();
  request->recording_id = active_recordings_[{topic1, topic2}];
  end_recording_publisher_->publish(*request);
  active_recordings_.erase({topic1, topic2});

  RCLCPP_INFO(ed_->get_logger(), "Stopped recording with ID %s", request->recording_id.c_str());
}

double BagRecordingProximityRule::calculateDistance(const geometry_msgs::msg::Pose& pose1, const geometry_msgs::msg::Pose& pose2) const {
  double dx = pose1.position.x - pose2.position.x;
  double dy = pose1.position.y - pose2.position.y;
  double dz = pose1.position.z - pose2.position.z;
  return std::sqrt(dx * dx + dy * dy + dz * dz);
}

void BagRecordingProximityRule::evaluate() {

  // Iterate over all pairs of trigger topics to check proximity
  for (auto it1 = trigger_topics_.begin(); it1 != trigger_topics_.end(); ++it1) {
    for (auto it2 = std::next(it1); it2 != trigger_topics_.end(); ++it2) {
      const std::string& topic1 = *it1;
      const std::string& topic2 = *it2;

      // Retrieve messages for both topics
      auto message1 = buffer_->geometry_msgs__PoseStamped.get(1, "", "", topic1);
      auto message2 = buffer_->geometry_msgs__PoseStamped.get(1, "", "", topic2);

      // Stop recording if it is active and either topic has no data
      if (message1.empty() || message2.empty()) {
        stopRecording(topic1, topic2);
        continue;
      }

      // Ensure both messages are in the same frame; warn otherwise
      if (message1[0].msg->header.frame_id != message2[0].msg->header.frame_id) {
        RCLCPP_WARN(ed_->get_logger(), "Computation of distance between poses given in different frames not supported yet. Coordinate transformation will not be performed.");
      }

      // Calculate the Euclidean distance between the two poses
      auto pose1 = message1[0].msg->pose;
      auto pose2 = message2[0].msg->pose;
      double distance = calculateDistance(pose1, pose2);

      RCLCPP_INFO(ed_->get_logger(), "Distance = %f", distance);

      // Start recording if the distance is within the threshold
      if (distance < max_distance_to_start_recording_) {
        startRecording(topic1, topic2);
      } else if (distance > min_distance_to_stop_recording_) {
        stopRecording(topic1, topic2);
      }
    }
  }
}
}  // namespace event_detector_recording_trigger_plugin
