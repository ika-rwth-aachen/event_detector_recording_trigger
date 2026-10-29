// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <tf2_ros/buffer.h>

#include <event_detector/AnalysisRule.hpp>
#include <event_detector/datatypes.hpp>
#include <event_detector_bag_recording_msgs/msg/end_recording.hpp>
#include <event_detector_bag_recording_msgs/msg/start_recording.hpp>
#include <event_detector_recording_trigger_plugin/BagRecordingTriggerRule.hpp>
#include <event_detector_recording_trigger_plugin/common.hpp>
#include <event_detector_recording_trigger_plugin/rules/lidar_object_detection/box_utils.hpp>
#include <perception_msgs/msg/ego_data.hpp>
#include <perception_msgs/msg/object.hpp>
#include <perception_msgs/msg/object_list.hpp>
#include <set>
#include <tuple>
#include <utility>
#include <vector>

namespace event_detector_recording_trigger_plugin {
using ObjectMsg = perception_msgs::msg::Object;
using EgoDataMsg = perception_msgs::msg::EgoData;
using ObjectListMsg = perception_msgs::msg::ObjectList;

/**
 * Struct to group ego data and object lists
 */
struct VehicleData {
  EgoDataMsg ego_data;
  ObjectListMsg object_list;
};

/**
 * Rule for collecting cross-vehicle training samples for LiDAR object detection
 *
 * This rule collects ego data, object lists, and point clouds from multiple
 * vehicles if their LiDAR object detection areas overlap.
 */
class LidarObjectDetectionRule : public BagRecordingTriggerRule {
 public:
  /**
   * @brief Loads the rule parameters from the event-detector configuration.
   */
  void loadRuleParameters() override;

  /**
   * @brief Returns the unique name of this rule.
   * @return rule name
   */
  std::string getRuleName() const override;

  /**
   * @brief Initializes the rule, including the TF buffer/listener.
   */
  void onInitialize() override;

 protected:
  /**
   * Evaluates the rule.
   *
   * To determine whether to store currently buffered data, rule evaluation
   * performs the following steps:
   * - vehicle-pairs with overlapping detection areas are found
   * - ego data and object lists are fetched from the buffer
   * - bounding boxes (objects) within the common detection area are identified
   * - bounding boxes from the two object lists are matched against each other
   * - storage of ego data, object lists, and point clouds is requested
   *
   * @return  EvaluationResult  information on what data to store
   */
  void evaluate() override;

  /**
   * Creates a BoundingBox from ego data.
   *
   * Optionally transforms the bounding box to a different frame.
   *
   * @param   ego_data  ego data
   * @param   frame     target frame
   *
   * @return  BoundingBox  ego bounding box
   */
  BoundingBox egoDataToBoundingBox(const EgoDataMsg& ego_data, const std::string& frame = "");

  /**
   * Creates a BoundingBox from an object.
   *
   * @param   object  object
   *
   * @return  BoundingBox  object bounding box
   */
  BoundingBox objectToBoundingBox(const ObjectMsg& object);

  /**
   * Creates BoundingBoxes for all objects in an object list.
   *
   * Optionally transforms the bounding boxes to a different frame.
   *
   * @param   object_list  object list
   * @param   frame        target frame
   *
   * @return  std::vector<BoundingBox>  object bounding boxes
   */
  std::vector<BoundingBox> objectListToBoundingBoxes(const ObjectListMsg& object_list, const std::string& frame = "");

  /**
   * Finds pairs of nearby vehicles with relevant data.
   *
   * Finds pairs of vehicles that have buffered ego data, object lists, and
   * point clouds and whose detection areas overlap.
   *
   * @return  std::vector<std::pair<std::string, std::string>>  vehicle IDs
   */
  std::vector<std::pair<std::string, std::string>> findNearbyVehicles();

  /**
   * Fetches buffered ego data and object lists for two vehicles.
   *
   * @param   v1_id  first vehicle ID
   * @param   v2_id  second vehicle ID
   *
   * @return  std::pair<VehicleData, VehicleData>  vehicle data from buffer
   */
  std::pair<VehicleData, VehicleData> fetchDataForAnalysis(const std::string& v1_id, const std::string& v2_id);

  /**
   * Identifies bounding boxes (objects) within a common detection area.
   *
   * From both object lists, this identifies the objects that are in principle
   * detectable by both vehicles (parametrized by `x_range` and `y_range`). The
   * bounding box detections of both vehicles within the common detection area
   * are returned. The returned bounding boxes are already transformed to a
   * common frame (first vehicle).
   *
   * @param   v1_data  first vehicle data
   * @param   v2_data  second vehicle data
   *
   * @return  std::pair<std::vector<BoundingBox>, std::vector<BoundingBox>>
   *                                detectable bounding boxes from both vehicles
   */
  std::pair<std::vector<BoundingBox>, std::vector<BoundingBox>> findDetectableBoxes(const VehicleData& v1_data,
                                                                                    const VehicleData& v2_data);

  /**
   * Computes IoUs between all possible pairs of bounding boxes.
   *
   * The bounding boxes must be valid for a common frame.
   *
   * @param   boxes1  first set of bounding boxes
   * @param   boxes2  second set of bounding boxes
   *
   * @return  std::vector<std::vector<double>>  IoU matrix (dim-order: 1,2)
   */
  std::vector<std::vector<double>> computePairwiseIoUs(const std::vector<BoundingBox>& boxes1,
                                                       const std::vector<BoundingBox>& boxes2);

  /**
   * Matches two sets of bounding boxes against each other.
   *
   * This distinguishes between three different kinds of matches:
   * matching (IoU>i), barely-matching (i>=IoU>0), and non-matching (IoU=0).
   * The bounding boxes must be valid for a common frame.
   *
   * @param   boxes1  first set of bounding boxes
   * @param   boxes2  second set of bounding boxes
   *
   * @return  std::tuple<int, int, int, int, int, int>
   *         numbers of non-matching, barely-matching, and matching boxes (1, 2)
   */
  std::tuple<int, int, int, int, int, int> countMatchingObjects(const std::vector<BoundingBox>& boxes1,
                                                                const std::vector<BoundingBox>& boxes2);

 protected:
  /**
   * transform listener
   */
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  bool tf_failed_ = false;

  /**
   * maximum allowed delay between object lists and ego data (rule parameter)
   */
  double max_delta_t_ = 0.001;

  /**
   * object detection range along x-axis (base-link-centered) (rule parameter)
   */
  double x_range_ = 80.0;

  /**
   * object detection range along y-axis (base-link-centered) (rule parameter)
   */
  double y_range_ = 56.0;

  /**
   * minimum area of common object detection zone (rule parameter)
   */
  double min_detection_area_ = 10.0;

  /**
   * minimum fraction of an object's 2D projection area to lie within the object
   * detection area (rule parameter)
   */
  double min_object_coverage_ = 0.5;

  /**
   * minimum IoU value to consider two objects matching (rule parameter)
   */
  double iou_matching_threshold_ = 0.75;

  /**
   * whether to also collect data when object lists are matching
   * (rule parameter)
   */
  bool collect_easy_samples_ = false;
};

}  // namespace event_detector_recording_trigger_plugin
