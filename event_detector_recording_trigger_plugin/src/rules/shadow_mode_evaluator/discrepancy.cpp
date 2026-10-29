// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: Apache-2.0

#include <event_detector_recording_trigger_plugin/rules/lidar_object_detection/box_utils.hpp>
#include <event_detector_recording_trigger_plugin/rules/shadow_mode_evaluator/discrepancy.hpp>
#include <event_detector_recording_trigger_plugin/rules/shadow_mode_evaluator/hungarian.hpp>

#include <algorithm>
#include <cmath>

namespace event_detector_recording_trigger_plugin {
namespace shadow_mode {

const char* categoryName(uint8_t category) {
  switch (category) {
    case AGREEMENT:
      return "AGREEMENT";
    case LOCALIZATION:
      return "LOCALIZATION";
    case CLASSIFICATION:
      return "CLASSIFICATION";
    case DUPLICATE_SPLIT:
      return "DUPLICATE_SPLIT";
    case MERGE:
      return "MERGE";
    case BASELINE_ONLY:
      return "BASELINE_ONLY";
    case CANDIDATE_ONLY:
      return "CANDIDATE_ONLY";
    default:
      return "UNKNOWN";
  }
}

double pooledDiscrepancyRate(const std::array<int64_t, NUM_CATEGORIES>& category_counts) {
  int64_t total = 0;
  for (int64_t n : category_counts) total += n;
  return total > 0 ? 1.0 - static_cast<double>(category_counts[AGREEMENT]) / total : 0.0;
}

double wrapAngle(double angle) {
  angle = std::fmod(angle + M_PI, 2.0 * M_PI);
  if (angle < 0.0) angle += 2.0 * M_PI;
  return angle - M_PI;
}

double iouBev(const DetectedObject& a, const DetectedObject& b) {
  const double area_a = a.length * a.width;
  const double area_b = b.length * b.width;
  if (area_a <= 0.0 || area_b <= 0.0) return 0.0;

  // cheap rejection: circumscribed circles do not overlap
  const double max_dist = 0.5 * (std::hypot(a.length, a.width) + std::hypot(b.length, b.width));
  if (std::hypot(a.x - b.x, a.y - b.y) >= max_dist) return 0.0;

  const double inter =
      intersection2D(BoundingBox(a.x, a.y, a.length, a.width, a.yaw), BoundingBox(b.x, b.y, b.length, b.width, b.yaw));
  const double uni = area_a + area_b - inter;
  return uni > 0.0 ? inter / uni : 0.0;
}

namespace {

ObjectResult makeResult(uint8_t category, const DetectedObject& obj) {
  ObjectResult r;
  r.category = category;
  r.x = obj.x;
  r.y = obj.y;
  r.z = obj.z;
  return r;
}

double relativeDiff(double candidate, double baseline) { return (candidate - baseline) / std::max(std::abs(baseline), 1e-3); }

}  // namespace

FrameResult evaluateFrame(const std::vector<DetectedObject>& baseline,
                          const std::vector<DetectedObject>& candidate,
                          const DiscrepancyParams& params) {
  const size_t nb = baseline.size();
  const size_t nc = candidate.size();
  FrameResult result;

  // pairwise BEV IoU and class-agnostic optimal assignment
  std::vector<std::vector<double>> iou(nb, std::vector<double>(nc, 0.0));
  std::vector<std::vector<double>> cost(nb, std::vector<double>(nc, 1.0));
  for (size_t i = 0; i < nb; ++i) {
    for (size_t j = 0; j < nc; ++j) {
      iou[i][j] = iouBev(baseline[i], candidate[j]);
      cost[i][j] = 1.0 - iou[i][j];
    }
  }
  const std::vector<int> assignment = solveAssignment(cost);

  std::vector<int> baseline_match(nb, -1), candidate_match(nc, -1);
  for (size_t i = 0; i < assignment.size(); ++i) {
    const int j = assignment[i];
    if (j < 0 || iou[i][j] < params.iou_bg) continue;  // reject pairs without sufficient overlap
    baseline_match[i] = j;
    candidate_match[j] = static_cast<int>(i);
  }

  // accepted pairs: AGREEMENT / LOCALIZATION / CLASSIFICATION with signed residuals
  double sum_abs_dpos = 0.0, sum_abs_dyaw = 0.0, sum_abs_dconf = 0.0;
  for (size_t i = 0; i < nb; ++i) {
    const int j = baseline_match[i];
    if (j < 0) continue;
    const DetectedObject& b = baseline[i];
    const DetectedObject& c = candidate[j];

    uint8_t category = AGREEMENT;
    if (b.object_class != c.object_class) {
      category = CLASSIFICATION;
      result.class_mismatches++;
    } else if (iou[i][j] < params.iou_fg) {
      category = LOCALIZATION;
    }

    ObjectResult r = makeResult(category, b);
    r.baseline_index = static_cast<int>(i);
    r.candidate_index = j;
    r.baseline_class = b.object_class;
    r.candidate_class = c.object_class;
    r.iou_bev = iou[i][j];

    // BEV translation in the object-list frame and decomposed along / across the baseline heading
    const double dx = c.x - b.x;
    const double dy = c.y - b.y;
    r.dx = dx;
    r.dy = dy;
    r.d_lon = dx * std::cos(b.yaw) + dy * std::sin(b.yaw);
    r.d_lat = -dx * std::sin(b.yaw) + dy * std::cos(b.yaw);
    r.dz = c.z - b.z;
    r.dl_rel = relativeDiff(c.length, b.length);
    r.dw_rel = relativeDiff(c.width, b.width);
    r.dh_rel = relativeDiff(c.height, b.height);
    r.dyaw = wrapAngle(c.yaw - b.yaw);
    r.d_confidence = c.confidence - b.confidence;

    sum_abs_dpos += std::sqrt(dx * dx + dy * dy + r.dz * r.dz);
    sum_abs_dyaw += std::abs(r.dyaw);
    sum_abs_dconf += std::abs(r.d_confidence);
    result.mean_dx += r.dx;
    result.mean_dy += r.dy;
    result.mean_d_lon += r.d_lon;
    result.mean_d_lat += r.d_lat;
    result.mean_dz += r.dz;
    result.mean_dl_rel += r.dl_rel;
    result.mean_dw_rel += r.dw_rel;
    result.mean_dh_rel += r.dh_rel;
    result.mean_dyaw += r.dyaw;
    result.mean_d_confidence += r.d_confidence;

    result.matched_count++;
    result.objects.push_back(r);
  }

  if (result.matched_count > 0) {
    const double n = static_cast<double>(result.matched_count);
    result.mean_delta_position = sum_abs_dpos / n;
    result.mean_delta_yaw = sum_abs_dyaw / n;
    result.mean_delta_confidence = sum_abs_dconf / n;
    result.mean_dx /= n;
    result.mean_dy /= n;
    result.mean_offset = std::hypot(result.mean_dx, result.mean_dy);
    result.mean_d_lon /= n;
    result.mean_d_lat /= n;
    result.mean_dz /= n;
    result.mean_dl_rel /= n;
    result.mean_dw_rel /= n;
    result.mean_dh_rel /= n;
    result.mean_dyaw /= n;
    result.mean_d_confidence /= n;
  }

  // unmatched baseline objects: MERGE if covered by an already matched candidate, else BASELINE_ONLY
  for (size_t i = 0; i < nb; ++i) {
    if (baseline_match[i] >= 0) continue;
    double best_iou = 0.0;
    for (size_t j = 0; j < nc; ++j) best_iou = std::max(best_iou, iou[i][j]);
    ObjectResult r = makeResult(best_iou >= params.iou_bg ? MERGE : BASELINE_ONLY, baseline[i]);
    r.baseline_index = static_cast<int>(i);
    r.baseline_class = baseline[i].object_class;
    r.iou_bev = best_iou;
    result.baseline_only_count++;
    result.objects.push_back(r);
  }

  // unmatched candidate objects: DUPLICATE_SPLIT if covering an already matched baseline, else CANDIDATE_ONLY
  for (size_t j = 0; j < nc; ++j) {
    if (candidate_match[j] >= 0) continue;
    double best_iou = 0.0;
    for (size_t i = 0; i < nb; ++i) best_iou = std::max(best_iou, iou[i][j]);
    ObjectResult r = makeResult(best_iou >= params.iou_bg ? DUPLICATE_SPLIT : CANDIDATE_ONLY, candidate[j]);
    r.candidate_index = static_cast<int>(j);
    r.candidate_class = candidate[j].object_class;
    r.iou_bev = best_iou;
    result.candidate_only_count++;
    result.objects.push_back(r);
  }

  // discrepancy score D_t (fraction of non-agreement objects) and its per-category components
  for (const ObjectResult& r : result.objects) result.category_counts[r.category]++;
  if (!result.objects.empty()) {
    const double n = static_cast<double>(result.objects.size());
    for (int k = 0; k < NUM_CATEGORIES; ++k) result.score_components[k] = result.category_counts[k] / n;
  }
  result.score_components[AGREEMENT] = 0.0;
  for (double component : result.score_components) result.discrepancy_score += component;

  const int total = result.matched_count + result.baseline_only_count + result.candidate_only_count;
  result.divergence_ratio =
      total > 0 ? static_cast<double>(result.baseline_only_count + result.candidate_only_count) / total : 0.0;

  return result;
}

}  // namespace shadow_mode
}  // namespace event_detector_recording_trigger_plugin
