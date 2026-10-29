// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <array>
#include <cstdint>
#include <limits>
#include <vector>

namespace event_detector_recording_trigger_plugin {
namespace shadow_mode {

/**
 * Discrepancy categories (TIDE adapted, baseline = reference).
 * Values mirror shadow_mode_detection_eval_msgs/DiscrepancyCategory.
 */
enum Category : uint8_t {
  AGREEMENT = 0,
  LOCALIZATION = 1,
  CLASSIFICATION = 2,
  DUPLICATE_SPLIT = 3,
  MERGE = 4,
  BASELINE_ONLY = 5,
  CANDIDATE_ONLY = 6,
  NUM_CATEGORIES = 7
};

/**
 * Name of a discrepancy category (e.g. "LOCALIZATION").
 */
const char* categoryName(uint8_t category);

/**
 * Minimal detection representation, independent of perception_msgs.
 */
struct DetectedObject {
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  double length = 0.0;
  double width = 0.0;
  double height = 0.0;
  double yaw = 0.0;
  double confidence = 0.0;
  uint8_t object_class = 0;
};

struct DiscrepancyParams {
  double iou_fg = 0.5;  ///< TIDE foreground threshold t_f (BEV IoU)
  double iou_bg = 0.1;  ///< TIDE background threshold t_b (BEV IoU)
};

struct ObjectResult {
  uint8_t category = AGREEMENT;
  int baseline_index = -1;
  int candidate_index = -1;
  uint8_t baseline_class = 0;
  uint8_t candidate_class = 0;
  double x = 0.0;  ///< baseline position if present, else candidate
  double y = 0.0;
  double z = 0.0;
  double iou_bev = 0.0;

  // signed residuals candidate - baseline (NaN if unmatched)
  double dx = std::numeric_limits<double>::quiet_NaN();     ///< in the object-list frame
  double dy = std::numeric_limits<double>::quiet_NaN();     ///< in the object-list frame
  double d_lon = std::numeric_limits<double>::quiet_NaN();  ///< along the baseline heading
  double d_lat = std::numeric_limits<double>::quiet_NaN();  ///< across the baseline heading
  double dz = std::numeric_limits<double>::quiet_NaN();
  double dl_rel = std::numeric_limits<double>::quiet_NaN();
  double dw_rel = std::numeric_limits<double>::quiet_NaN();
  double dh_rel = std::numeric_limits<double>::quiet_NaN();
  double dyaw = std::numeric_limits<double>::quiet_NaN();
  double d_confidence = std::numeric_limits<double>::quiet_NaN();

  // temporal confirmation state (filled by the rule)
  int persistence_hits = 0;
  bool confirmed = false;
};

struct FrameResult {
  std::vector<ObjectResult> objects;  ///< union of both lists, accepted pairs counted once

  std::array<int, NUM_CATEGORIES> category_counts{};
  std::array<double, NUM_CATEGORIES> score_components{};  ///< contributions to discrepancy_score
  double discrepancy_score = 0.0;                         ///< D_t: fraction of non-agreement objects

  int matched_count = 0;         ///< accepted pairs (AGREEMENT + LOCALIZATION + CLASSIFICATION)
  int baseline_only_count = 0;   ///< unmatched baseline objects (BASELINE_ONLY + MERGE)
  int candidate_only_count = 0;  ///< unmatched candidate objects (CANDIDATE_ONLY + DUPLICATE_SPLIT)
  int class_mismatches = 0;
  double divergence_ratio = 0.0;

  // mean absolute deltas of accepted pairs
  double mean_delta_position = 0.0;
  double mean_delta_yaw = 0.0;
  double mean_delta_confidence = 0.0;

  // common-mode check: mean signed residuals of accepted pairs
  double mean_dx = 0.0;
  double mean_dy = 0.0;
  double mean_offset = 0.0;  ///< |(mean_dx, mean_dy)|: magnitude of a scene-wide translation offset
  double mean_d_lon = 0.0;
  double mean_d_lat = 0.0;
  double mean_dz = 0.0;
  double mean_dl_rel = 0.0;
  double mean_dw_rel = 0.0;
  double mean_dh_rel = 0.0;
  double mean_dyaw = 0.0;
  double mean_d_confidence = 0.0;
};

/**
 * Object-pooled discrepancy rate 1 - n_AGREEMENT / N of accumulated category counts (0 if N = 0).
 */
double pooledDiscrepancyRate(const std::array<int64_t, NUM_CATEGORIES>& category_counts);

/**
 * Rotated bird's-eye-view IoU of two objects.
 */
double iouBev(const DetectedObject& a, const DetectedObject& b);

/**
 * Wraps an angle to [-pi, pi].
 */
double wrapAngle(double angle);

/**
 * Associates the two object lists class-agnostically (Hungarian on 1 - BEV IoU), assigns a
 * discrepancy category to every object, computes signed residuals of accepted pairs and the
 * frame discrepancy score D_t.
 */
FrameResult evaluateFrame(const std::vector<DetectedObject>& baseline,
                          const std::vector<DetectedObject>& candidate,
                          const DiscrepancyParams& params);

}  // namespace shadow_mode
}  // namespace event_detector_recording_trigger_plugin
