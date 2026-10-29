// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: Apache-2.0

#include <tf2/utils.h>

#include <chrono>
#include <event_detector/EventDetector.hpp>
#include <event_detector/datatypes.hpp>
#include <event_detector_recording_trigger_plugin/rules/lidar_object_detection/LidarObjectDetectionRule.hpp>
#include <perception_msgs_utils/object_access.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <unordered_set>
#include <vector>
PLUGINLIB_EXPORT_CLASS(event_detector_recording_trigger_plugin::LidarObjectDetectionRule,
                       event_detector::AnalysisRule)

using namespace std::chrono_literals;

namespace event_detector_recording_trigger_plugin
{

std::string LidarObjectDetectionRule::getRuleName() const {
  return "event_detector_recording_trigger_plugin::LidarObjectDetectionRule";
}

void LidarObjectDetectionRule::onInitialize() {
  BagRecordingTriggerRule::onInitialize();
  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(ed_->get_clock());
}

void LidarObjectDetectionRule::loadRuleParameters() {
  this->loadRuleParameter<double>("max_delta_t", max_delta_t_, 0.001);
  this->loadRuleParameter<double>("x_range", x_range_, 80.0);
  this->loadRuleParameter<double>("y_range", y_range_, 56.0);
  this->loadRuleParameter<double>("min_detection_area", min_detection_area_, 10.0);
  this->loadRuleParameter<double>("min_object_coverage", min_object_coverage_, 0.5);
  this->loadRuleParameter<double>("iou_matching_threshold", iou_matching_threshold_, 0.75);
  this->loadRuleParameter<bool>("collect_easy_samples", collect_easy_samples_, false);
}

void LidarObjectDetectionRule::evaluate() {
  EvaluationResult result;

  // Reset the transform failure status
  tf_failed_ = false;

  // find all vehicle-pairs with overlapping detection areas
  std::vector<std::pair<std::string, std::string>> nearby_vehicles = findNearbyVehicles();

  // TODO: process more than just the most current object lists?
  for (const auto& pair : nearby_vehicles) {
    const std::string& v1_id = pair.first;
    const std::string& v2_id = pair.second;

    // fetch data (EgoData, ObjectList) required for further analysis
    VehicleData v1_data, v2_data;
    std::tie(v1_data, v2_data) = fetchDataForAnalysis(v1_id, v2_id);
    if (v1_data.object_list.objects.empty() && v2_data.object_list.objects.empty()) continue;

    // find bounding boxes detectable by both vehicles (in v1 frame)
    std::vector<BoundingBox> v1_boxes, v2_boxes;
    std::tie(v1_boxes, v2_boxes) = findDetectableBoxes(v1_data, v2_data);

    // assert that all transforms were successful
    if (tf_failed_) {
      RCLCPP_WARN(ed_->get_logger(), "[%s] At least one transform was not successful, skipping", getRuleName().c_str());
      tf_failed_ = false;
      continue;
    }

    // count matching and non-matching objects
    int n_v1_non_matching, n_v1_barely_matching, n_v1_matching;
    int n_v2_non_matching, n_v2_barely_matching, n_v2_matching;
    std::tie(n_v1_non_matching, n_v1_barely_matching, n_v1_matching, n_v2_non_matching, n_v2_barely_matching,
             n_v2_matching) = countMatchingObjects(v1_boxes, v2_boxes);

    // request storage
    int n_non_matching = n_v1_non_matching + n_v2_non_matching + n_v1_barely_matching + n_v2_barely_matching;
    if (collect_easy_samples_ || n_non_matching > 0) {
      // simple helper function such that we can use name instead of id
      auto clientNameByID = [this](const std::string& id) {
        for (const event_detector::ClientConnection& client : ed_->getConnectedClients()) {
          if (client.id == id) {
            return client.name;
          }
        }
        return std::string{"Unknown"};
      };

      RCLCPP_INFO(ed_->get_logger(),
                  "[%s] Found %d non-matching objects in the object lists of vehicle "
                  "'%s' (%d/%d) and '%s' (%d/%d)",
                  getRuleName().c_str(), n_non_matching, clientNameByID(v1_id).c_str(),
                  n_v1_non_matching + n_v1_barely_matching, static_cast<int>(v1_boxes.size()),
                  clientNameByID(v2_id).c_str(), n_v2_non_matching + n_v2_barely_matching,
                  static_cast<int>(v2_boxes.size()));

      // request three second window
      start(rclcpp::Duration::from_seconds(3.0), rclcpp::Duration::from_seconds(0.0),
            {clientNameByID(v1_id), clientNameByID(v2_id)}, std::to_string(ed_->now().nanoseconds()));
    }
  }
}
BoundingBox LidarObjectDetectionRule::egoDataToBoundingBox(const EgoDataMsg& ego_data, const std::string& frame) {
  // create bounding box
  BoundingBox box(perception_msgs::object_access::getX(ego_data), perception_msgs::object_access::getY(ego_data),
                  perception_msgs::object_access::getZ(ego_data), ego_data.length, ego_data.width, ego_data.height,
                  perception_msgs::object_access::getYaw(ego_data));

  // transform box to target frame
  if (!frame.empty()) {
    // lookup transform
    const std::string& from_frame = ego_data.header.frame_id;
    const rclcpp::Time& stamp = ego_data.header.stamp;
    geometry_msgs::msg::TransformStamped transform;
    transform.transform = tf2::getTransformIdentity<geometry_msgs::msg::Transform>();
    try {
      transform = tf_buffer_->lookupTransform(frame, from_frame, stamp);
    } catch (tf2::TransformException& e) {
      RCLCPP_INFO(ed_->get_logger(),
                  "[%s] Couldn't find transform from '%s' to '%s' at time %f for object "
                  "list, skipping",
                  getRuleName().c_str(), from_frame.c_str(), frame.c_str(), stamp.seconds());
      tf_failed_ = true;
    }

    if (!tf_failed_) {
      box = doTransform(box, transform);
    }
  }

  return box;
}

BoundingBox LidarObjectDetectionRule::objectToBoundingBox(const ObjectMsg& object) {
  // create bounding box
  BoundingBox box(perception_msgs::object_access::getX(object), perception_msgs::object_access::getY(object),
                  perception_msgs::object_access::getZ(object), perception_msgs::object_access::getLength(object),
                  perception_msgs::object_access::getWidth(object), perception_msgs::object_access::getHeight(object),
                  perception_msgs::object_access::getYaw(object));

  return box;
}

std::vector<BoundingBox> LidarObjectDetectionRule::objectListToBoundingBoxes(const ObjectListMsg& object_list,
                                                                             const std::string& frame) {
  // create bounding boxes
  std::vector<BoundingBox> boxes;
  for (const auto& object : object_list.objects) {
    BoundingBox box = objectToBoundingBox(object);
    boxes.push_back(box);
  }

  // transform boxes to target frame
  if (!frame.empty() && !boxes.empty()) {
    // lookup transform
    const std::string& from_frame = object_list.header.frame_id;
    const rclcpp::Time& stamp = object_list.header.stamp;
    geometry_msgs::msg::TransformStamped transform;
    transform.transform = tf2::getTransformIdentity<geometry_msgs::msg::Transform>();
    try {
      transform = tf_buffer_->lookupTransform(frame, from_frame, stamp);
    } catch (tf2::TransformException& e) {
      RCLCPP_INFO(ed_->get_logger(),
                  "[%s] Couldn't find transform from '%s' to '%s' at time %f for object "
                  "list, skipping",
                  getRuleName().c_str(), from_frame.c_str(), frame.c_str(), stamp.seconds());
      tf_failed_ = true;
    }

    if (!tf_failed_) {
      for (auto& box : boxes) box = doTransform(box, transform);
    }
  }

  return boxes;
}

std::vector<std::pair<std::string, std::string>> LidarObjectDetectionRule::findNearbyVehicles() {
  // find vehicles with EgoData and ObjectLists
  std::vector<std::string> v_ids_1 = buffer_->perception_msgs__EgoData.getClients();
  std::vector<std::string> v_ids_2 = buffer_->perception_msgs__ObjectList.getClients();
  std::vector<std::string> vehicle_ids;
  for (const auto& v_id : v_ids_1) {
    if (std::count(v_ids_2.begin(), v_ids_2.end(), v_id) > 0) {
      vehicle_ids.push_back(v_id);
    }
  }

  // fetch most recent ego data from vehicles
  std::unordered_map<std::string, EgoDataMsg> ego_data;
  for (const auto& vehicle_id : vehicle_ids) {
    ego_data[vehicle_id] = *(buffer_->perception_msgs__EgoData.get(1, vehicle_id, "")[0].msg);
  }

  // find all vehicle-pairs with overlapping detection areas
  std::vector<std::pair<std::string, std::string>> nearby_vehicles;
  for (auto it = ego_data.cbegin(); it != ego_data.cend(); it++) {
    const std::string& v1_id = it->first;
    const EgoDataMsg& v1_ego_data = it->second;
    for (auto jt = std::next(it); jt != ego_data.end(); jt++) {
      const std::string& v2_id = jt->first;
      const EgoDataMsg& v2_ego_data = jt->second;

      if (v1_ego_data.header.frame_id != "map" || v2_ego_data.header.frame_id != "map") {
        RCLCPP_WARN(ed_->get_logger(), "[%s] Expected EgoData in frame '%s', but received '%s' and '%s'",
                    getRuleName().c_str(), "map", v1_ego_data.header.frame_id.c_str(),
                    v2_ego_data.header.frame_id.c_str());
        continue;
      }

      // compute intersection of detection areas
      BoundingBox v1_detection_area(perception_msgs::object_access::getX(v1_ego_data),
                                    perception_msgs::object_access::getY(v1_ego_data), x_range_, y_range_,
                                    perception_msgs::object_access::getYaw(v1_ego_data));
      BoundingBox v2_detection_area(perception_msgs::object_access::getX(v2_ego_data),
                                    perception_msgs::object_access::getY(v2_ego_data), x_range_, y_range_,
                                    perception_msgs::object_access::getYaw(v2_ego_data));
      double intersection = intersection2D(v1_detection_area, v2_detection_area);

      RCLCPP_INFO(ed_->get_logger(), "Intersection for client pair (%s, %s) computed: %f.", v1_id.c_str(),
                  v2_id.c_str(), intersection);

      // mark vehicle-pairs if overlapping area is large enough
      if (intersection >= min_detection_area_) nearby_vehicles.push_back(std::make_pair(v1_id, v2_id));
    }
  }

  return nearby_vehicles;
}

std::pair<VehicleData, VehicleData> LidarObjectDetectionRule::fetchDataForAnalysis(const std::string& v1_id,
                                                                                   const std::string& v2_id) {
  // fetch ego data
  EgoDataMsg v1_ego_data = *(buffer_->perception_msgs__EgoData.get(1, v1_id, "")[0].msg);
  EgoDataMsg v2_ego_data = *(buffer_->perception_msgs__EgoData.get(1, v2_id, "")[0].msg);

  // fetch object lists
  ObjectListMsg v1_objects = *(buffer_->perception_msgs__ObjectList.get(1, v1_id, "")[0].msg);
  ObjectListMsg v2_objects = *(buffer_->perception_msgs__ObjectList.get(1, v2_id, "")[0].msg);

  // only keep data if within configured time interval
  VehicleData v1_data, v2_data;
  rclcpp::Time min_stamp = std::min({rclcpp::Time{v1_ego_data.header.stamp}, rclcpp::Time{v2_ego_data.header.stamp},
                                     rclcpp::Time{v1_objects.header.stamp}, rclcpp::Time{v2_objects.header.stamp}});
  rclcpp::Time max_stamp = std::max({rclcpp::Time{v1_ego_data.header.stamp}, rclcpp::Time{v2_ego_data.header.stamp},
                                     rclcpp::Time{v1_objects.header.stamp}, rclcpp::Time{v2_objects.header.stamp}});
  if (std::abs((max_stamp - min_stamp).seconds()) <= max_delta_t_) {
    v1_data = {v1_ego_data, v1_objects};
    v2_data = {v2_ego_data, v2_objects};
  } else {
    RCLCPP_WARN(ed_->get_logger(),
                "Time stamp difference is too large (%f seconds) for client pair (%s, %s). Skipping data.",
                std::abs((max_stamp - min_stamp).seconds()), v1_id.c_str(), v2_id.c_str());
  }

  return std::make_pair(v1_data, v2_data);
}

std::pair<std::vector<BoundingBox>, std::vector<BoundingBox>> LidarObjectDetectionRule::findDetectableBoxes(
    const VehicleData& v1_data, const VehicleData& v2_data) {
  const EgoDataMsg& v1_ego_data = v1_data.ego_data;
  const EgoDataMsg& v2_ego_data = v2_data.ego_data;
  const ObjectListMsg& v1_objects = v1_data.object_list;
  const ObjectListMsg& v2_objects = v2_data.object_list;

  // compute bounding boxes in own and the other vehicle's frame
  std::vector<BoundingBox> v1_boxes = objectListToBoundingBoxes(v1_objects);
  std::vector<BoundingBox> v2_boxes = objectListToBoundingBoxes(v2_objects);
  std::vector<BoundingBox> v1_boxes_in_v2_frame = objectListToBoundingBoxes(v1_objects, v2_objects.header.frame_id);
  std::vector<BoundingBox> v2_boxes_in_v1_frame = objectListToBoundingBoxes(v2_objects, v1_objects.header.frame_id);

  // add ego vehicles to the list of bounding boxes
  BoundingBox v1_ego_box = egoDataToBoundingBox(v1_ego_data, v1_objects.header.frame_id);
  BoundingBox v2_ego_box = egoDataToBoundingBox(v2_ego_data, v2_objects.header.frame_id);
  BoundingBox v1_ego_box_in_v2_frame = egoDataToBoundingBox(v1_ego_data, v2_objects.header.frame_id);
  BoundingBox v2_ego_box_in_v1_frame = egoDataToBoundingBox(v2_ego_data, v1_objects.header.frame_id);
  v1_boxes.push_back(v1_ego_box);
  v2_boxes.push_back(v2_ego_box);
  v1_boxes_in_v2_frame.push_back(v1_ego_box_in_v2_frame);
  v2_boxes_in_v1_frame.push_back(v2_ego_box_in_v1_frame);

  // filter object lists by determining if objects are detectable within
  // each other's detection area
  BoundingBox detection_area(0.0, 0.0, x_range_, y_range_, 0.0);

  // ... are v1 objects detectable by v2?
  std::vector<BoundingBox> v1_detectable_boxes;
  for (size_t i = 0; i < v1_boxes.size(); i++) {
    const BoundingBox& box = v1_boxes_in_v2_frame[i];
    double coverage = intersection2D(box, detection_area) / area(box);
    if (coverage >= min_object_coverage_) v1_detectable_boxes.push_back(v1_boxes[i]);
  }

  // ... are v2 objects detectable by v1?
  std::vector<BoundingBox> v2_detectable_boxes;
  for (size_t i = 0; i < v2_boxes.size(); i++) {
    const BoundingBox& box = v2_boxes_in_v1_frame[i];
    double coverage = intersection2D(box, detection_area) / area(box);
    if (coverage >= min_object_coverage_) v2_detectable_boxes.push_back(v2_boxes_in_v1_frame[i]);  // in v1 frame
  }

  // returned detectable boxes are already transformed to v1 frame
  return std::make_pair(v1_detectable_boxes, v2_detectable_boxes);
}

std::vector<std::vector<double>> LidarObjectDetectionRule::computePairwiseIoUs(const std::vector<BoundingBox>& boxes1,
                                                                               const std::vector<BoundingBox>& boxes2) {
  std::vector<std::vector<double>> ious(boxes1.size(), std::vector<double>(boxes2.size()));

  // compute IoUs between all possible pairs of boxes
  for (size_t i = 0; i < boxes1.size(); i++) {
    for (size_t j = 0; j < boxes2.size(); j++) {
      double iou = iou2D(boxes1[i], boxes2[j]);
      ious[i][j] = iou;
    }
  }

  return ious;
}

std::tuple<int, int, int, int, int, int> LidarObjectDetectionRule::countMatchingObjects(
    const std::vector<BoundingBox>& boxes1, const std::vector<BoundingBox>& boxes2) {
  // count objects that are only present in either object list
  int n_non_matching_1 = 0, n_barely_matching_1 = 0, n_matching_1 = 0;
  int n_non_matching_2 = 0, n_barely_matching_2 = 0, n_matching_2 = 0;

  if (boxes1.empty() || boxes2.empty()) {
    n_non_matching_1 = boxes1.size();
    n_non_matching_2 = boxes2.size();
  } else {
    // compute IoUs between all possible pairs of boxes
    std::vector<std::vector<double>> ious = computePairwiseIoUs(boxes1, boxes2);

    // ... for object list 1
    for (size_t i = 0; i < boxes1.size(); i++) {
      double max_iou_with_other_boxes = 0.0;
      for (size_t j = 0; j < boxes2.size(); j++) max_iou_with_other_boxes = std::max(max_iou_with_other_boxes, ious[i][j]);
      if (max_iou_with_other_boxes <= 0.0)
        n_non_matching_1++;
      else if (max_iou_with_other_boxes < iou_matching_threshold_)
        n_barely_matching_1++;
      else
        n_matching_1++;
    }

    // ... for object list 2
    for (size_t j = 0; j < boxes2.size(); j++) {
      double max_iou_with_other_boxes = 0.0;
      for (size_t i = 0; i < boxes1.size(); i++) max_iou_with_other_boxes = std::max(max_iou_with_other_boxes, ious[i][j]);
      if (max_iou_with_other_boxes <= 0.0)
        n_non_matching_2++;
      else if (max_iou_with_other_boxes < iou_matching_threshold_)
        n_barely_matching_2++;
      else
        n_matching_2++;
    }

    RCLCPP_DEBUG(ed_->get_logger(),
                 "[%s] Vehicle 1 with %d objects (including itself) in overlapping "
                 "detection area: %d non-matching, %d barely-matching below threshold, %d "
                 "matching",
                 getRuleName().c_str(), static_cast<int>(boxes1.size()), n_non_matching_1, n_barely_matching_1,
                 n_matching_1);
    RCLCPP_DEBUG(ed_->get_logger(),
                 "[%s] Vehicle 2 with %d objects (including itself) in overlapping "
                 "detection area: %d non-matching, %d barely-matching below threshold, %d "
                 "matching",
                 getRuleName().c_str(), static_cast<int>(boxes2.size()), n_non_matching_2, n_barely_matching_2,
                 n_matching_2);
  }

  return std::make_tuple(n_non_matching_1, n_barely_matching_1, n_matching_1, n_non_matching_2, n_barely_matching_2,
                         n_matching_2);
}

}  // namespace event_detector_recording_trigger_plugin