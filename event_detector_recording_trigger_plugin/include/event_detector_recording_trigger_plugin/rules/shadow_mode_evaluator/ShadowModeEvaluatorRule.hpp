// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <event_detector_recording_trigger_plugin/BagRecordingTriggerRule.hpp>
#include <event_detector_recording_trigger_plugin/rules/shadow_mode_evaluator/discrepancy.hpp>
#include <event_detector_recording_trigger_plugin/rules/shadow_mode_evaluator/temporal.hpp>
#include <perception_msgs/msg/object_list.hpp>
#include <shadow_mode_detection_eval_msgs/msg/detection_eval_metrics.hpp>
#include <shadow_mode_detection_eval_msgs/msg/model_info.hpp>

#include <array>
#include <deque>
#include <string>
#include <vector>

namespace event_detector_recording_trigger_plugin {

using ObjectListMsg = perception_msgs::msg::ObjectList;
using ObjectMsg = perception_msgs::msg::Object;
using DetectionEvalMetricsMsg = shadow_mode_detection_eval_msgs::msg::DetectionEvalMetrics;
using FrameMetricsMsg = shadow_mode_detection_eval_msgs::msg::FrameMetrics;
using AggregatedMetricsMsg = shadow_mode_detection_eval_msgs::msg::AggregatedMetrics;
using ModelInfoMsg = shadow_mode_detection_eval_msgs::msg::ModelInfo;
using DiscrepancyCategoryMsg = shadow_mode_detection_eval_msgs::msg::DiscrepancyCategory;
using ObjectDiscrepancyMsg = shadow_mode_detection_eval_msgs::msg::ObjectDiscrepancy;
using TriggerEventMsg = shadow_mode_detection_eval_msgs::msg::TriggerEvent;

/**
 * Shadow-mode evaluator rule: compares ObjectLists of a baseline and a candidate 3D object
 * detection model running on the same sensor data and decides live whether the
 * current discrepancy is informative enough to record raw sensor data.
 *
 * Processing per frame pair (identical header stamps, every frame):
 *   [1] QUANTIFY  Hungarian association on rotated BEV IoU, TIDE-style discrepancy category per
 *                 object, signed residuals, frame score D_t (fraction of non-agreement objects)
 *   [2] CONFIRM   M-of-N persistence of structural discrepancies (BASELINE_ONLY, CANDIDATE_ONLY,
 *                 CLASSIFICATION); CUSUM on D_t, baseline-only rate and scene-wide mean offset
 *   [3] DECIDE    ACUTE (newly confirmed persistent discrepancy), SYSTEMATIC (CUSUM
 *                 alarm) or optional POINT trigger, limited by cooldown and a recording budget
 *
 * A DetectionEvalMetrics message is published for every evaluated frame pair, containing frame
 * metrics, non-agreement objects, trigger decisions (incl. suppressed ones) and window statistics.
 */
class ShadowModeEvaluatorRule : public BagRecordingTriggerRule {
 public:
  /**
   * @brief Loads the rule parameters (topics, thresholds, model metadata) from configuration.
   */
  void loadRuleParameters() override;
  /**
   * @brief Returns the unique name of this rule.
   * @return rule name
   */
  std::string getRuleName() const override;
  /**
   * @brief Initializes the rule and advertises the DetectionEvalMetrics publisher.
   */
  void onInitialize() override;

 protected:
  /**
   * @brief Pairs new baseline and candidate frames, evaluates each pair, publishes metrics and
   *        triggers a bag recording for every trigger not suppressed by cooldown or budget.
   */
  void evaluate() override;

  // -------------------------------------------------------------------------
  // Internal data structures
  // -------------------------------------------------------------------------

  struct FrameRecord {
    double mean_delta_position = 0.0;
    double mean_delta_yaw = 0.0;
    double divergence_ratio = 0.0;
    double discrepancy_score = 0.0;
    int class_mismatches = 0;
    int matched_count = 0;
    int baseline_total = 0;                                          ///< N_baseline (for detection count ratio)
    int candidate_total = 0;                                         ///< N_candidate (for detection count ratio)
    std::array<int, shadow_mode::NUM_CATEGORIES> category_counts{};  ///< for the pooled window rate
  };

  /// indices of the fixed CUSUM channels in cusums_
  enum CusumChannel { CUSUM_DISCREPANCY_SCORE = 0, CUSUM_BASELINE_ONLY_RATE = 1, CUSUM_MEAN_OFFSET = 2 };

  // -------------------------------------------------------------------------
  // Core logic
  // -------------------------------------------------------------------------

  /**
   * Runs QUANTIFY / CONFIRM / DECIDE for one baseline/candidate frame pair and publishes the metrics.
   */
  void processFramePair(const ObjectListMsg& baseline, const ObjectListMsg& candidate);

  /**
   * Updates the M-of-N persistence state and returns the objects that newly form a confirmed
   * persistent discrepancy (ACUTE trigger candidates).
   */
  std::vector<shadow_mode::ObjectResult> updatePersistence(shadow_mode::FrameResult& frame);

  /**
   * Updates the CUSUM channels and returns trigger events for all alarming channels.
   */
  std::vector<TriggerEventMsg> updateCusums(const shadow_mode::FrameResult& frame);

  /**
   * Applies cooldown / budget to a trigger event and starts a recording if accepted.
   *
   * @return  true if a recording was started
   */
  bool decideTrigger(TriggerEventMsg& event, const rclcpp::Time& frame_stamp);

  /**
   * Computes AggregatedMetrics over the current frame_history_ window and the temporal state.
   */
  AggregatedMetricsMsg computeAggregatedMetrics(const rclcpp::Time& frame_stamp);

  // -------------------------------------------------------------------------
  // Helpers
  // -------------------------------------------------------------------------

  /**
   * Resolves a client name (e.g. "Ego") to the corresponding buffer client ID.
   * Returns an empty string if the client is not found.
   */
  std::string resolveClientId(const std::string& client_name) const;

  /**
   * Converts an ObjectList to the message-independent representation. Objects without
   * dimensions are treated as 1 m boxes.
   */
  std::vector<shadow_mode::DetectedObject> toDetectedObjects(const ObjectListMsg& list);

  /**
   * Non-agreement category with the largest score contribution (AGREEMENT if there is none).
   */
  static uint8_t dominantCategory(const shadow_mode::FrameResult& frame);

  /**
   * Converts the per-frame evaluation result to a FrameMetrics message.
   */
  FrameMetricsMsg toFrameMetricsMsg(const shadow_mode::FrameResult& frame, const rclcpp::Time& stamp) const;

  /**
   * Converts the per-object evaluation result to an ObjectDiscrepancy message.
   */
  static ObjectDiscrepancyMsg toObjectDiscrepancyMsg(const shadow_mode::ObjectResult& object);

  // -------------------------------------------------------------------------
  // Parameters
  // -------------------------------------------------------------------------

  std::string client_name_;      ///< name of the client in the event-detector config
  std::string baseline_topic_;   ///< buffer topic key for the baseline ObjectList
  std::string candidate_topic_;  ///< buffer topic key for the candidate ObjectList
  std::string metrics_topic_;    ///< topic on which DetectionEvalMetrics is published

  // Model metadata (all optional; populated once at load time, stamped on every message)
  std::string baseline_model_name_;
  std::string baseline_model_version_;
  std::string baseline_model_checkpoint_;
  std::string baseline_model_description_;
  std::string candidate_model_name_;
  std::string candidate_model_version_;
  std::string candidate_model_checkpoint_;
  std::string candidate_model_description_;

  double stamp_tolerance_ = 0.0;  ///< [s] max stamp difference of a frame pair (0 = identical stamps)

  shadow_mode::DiscrepancyParams discrepancy_params_;  ///< association / category thresholds
  shadow_mode::PersistenceParams persistence_params_;
  shadow_mode::CusumParams cusum_params_;
  std::vector<double> reference_mu_;     ///< optional static CUSUM reference per channel
  std::vector<double> reference_sigma_;  ///< optional static CUSUM reference per channel
  double point_threshold_ = 0.0;         ///< D_t threshold for POINT triggers (<= 0 disables)

  double budget_seconds_per_hour_ = 300.0;  ///< raw-data recording budget (<= 0 disables)
  double past_buffer_duration_ = 3.0;       ///< [s] ring-buffer window to include before the trigger
  double future_duration_ = 0.0;            ///< [s] duration after the trigger to include
  double trigger_cooldown_ = 5.0;           ///< [s] minimum time between two consecutive recordings

  int aggregation_window_size_ = 50;  ///< number of frames kept in the rolling window

  // -------------------------------------------------------------------------
  // State
  // -------------------------------------------------------------------------

  rclcpp::Time last_baseline_stamp_{0, 0, RCL_ROS_TIME};   ///< newest consumed baseline frame
  rclcpp::Time last_candidate_stamp_{0, 0, RCL_ROS_TIME};  ///< newest consumed candidate frame

  shadow_mode::PersistenceTracker persistence_tracker_;
  std::vector<shadow_mode::Cusum> cusums_;
  shadow_mode::RecordingBudget budget_;
  bool point_active_ = false;  ///< D_t currently above point_threshold (POINT fires on rising edge)

  int frames_evaluated_ = 0;
  std::array<int64_t, shadow_mode::NUM_CATEGORIES> total_category_counts_{};  ///< since start of the rule
  int unpaired_frames_ = 0;
  int triggers_fired_ = 0;
  int triggers_suppressed_ = 0;
  bool dimension_warning_logged_ = false;

  std::deque<FrameRecord> frame_history_;  ///< rolling window for aggregated metrics

  rclcpp::Publisher<DetectionEvalMetricsMsg>::SharedPtr metrics_publisher_;
};

}  // namespace event_detector_recording_trigger_plugin
