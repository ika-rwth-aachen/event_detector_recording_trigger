// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: Apache-2.0

#include <event_detector/EventDetector.hpp>
#include <event_detector_recording_trigger_plugin/rules/shadow_mode_evaluator/ShadowModeEvaluatorRule.hpp>
#include <perception_msgs_utils/object_access.hpp>
#include <pluginlib/class_list_macros.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <ctime>
#include <limits>
#include <numeric>
#include <sstream>

PLUGINLIB_EXPORT_CLASS(event_detector_recording_trigger_plugin::ShadowModeEvaluatorRule, event_detector::AnalysisRule)

namespace event_detector_recording_trigger_plugin {

namespace sm = shadow_mode;

static_assert(sm::AGREEMENT == DiscrepancyCategoryMsg::AGREEMENT && sm::LOCALIZATION == DiscrepancyCategoryMsg::LOCALIZATION &&
                  sm::CLASSIFICATION == DiscrepancyCategoryMsg::CLASSIFICATION &&
                  sm::DUPLICATE_SPLIT == DiscrepancyCategoryMsg::DUPLICATE_SPLIT && sm::MERGE == DiscrepancyCategoryMsg::MERGE &&
                  sm::BASELINE_ONLY == DiscrepancyCategoryMsg::BASELINE_ONLY &&
                  sm::CANDIDATE_ONLY == DiscrepancyCategoryMsg::CANDIDATE_ONLY &&
                  sm::NUM_CATEGORIES == DiscrepancyCategoryMsg::NUM_CATEGORIES,
              "shadow_mode::Category must mirror shadow_mode_detection_eval_msgs/DiscrepancyCategory");

namespace {

struct CusumChannelDef {
  const char* name;
  bool two_sided;
  double sigma_floor;  ///< avoids hypersensitivity if the reference phase shows (almost) no variation
};

// fixed CUSUM channels, order must match ShadowModeEvaluatorRule::CusumChannel
const CusumChannelDef kCusumChannels[] = {
    {"discrepancy_score", false, 0.02},
    {"baseline_only_rate", false, 0.02},
    {"mean_offset", false, 0.05},  // [m] ~p99 of the A/A noise of two identical models
};
constexpr size_t kNumCusumChannels = sizeof(kCusumChannels) / sizeof(kCusumChannels[0]);

const char* triggerClassName(uint8_t trigger_class) {
  switch (trigger_class) {
    case TriggerEventMsg::ACUTE:
      return "acute";
    case TriggerEventMsg::SYSTEMATIC:
      return "systematic";
    case TriggerEventMsg::POINT:
      return "point";
    default:
      return "unknown";
  }
}

const char* morphologyName(uint8_t morphology) {
  switch (morphology) {
    case TriggerEventMsg::MORPH_POINT:
      return "point";
    case TriggerEventMsg::MORPH_PERSISTENT_LOCAL:
      return "persistent_local";
    case TriggerEventMsg::MORPH_SYSTEMATIC:
      return "systematic";
    case TriggerEventMsg::MORPH_COMMON_MODE:
      return "common_mode";
    default:
      return "unknown";
  }
}

}  // namespace

// ---------------------------------------------------------------------------
// AnalysisRule interface
// ---------------------------------------------------------------------------

std::string ShadowModeEvaluatorRule::getRuleName() const {
  return "event_detector_recording_trigger_plugin::ShadowModeEvaluatorRule";
}

void ShadowModeEvaluatorRule::onInitialize() { BagRecordingTriggerRule::onInitialize(); }

void ShadowModeEvaluatorRule::loadRuleParameters() {
  loadRuleParameter<std::string>("client_name", client_name_, "Ego");
  loadRuleParameter<std::string>("baseline_topic", baseline_topic_, "");
  loadRuleParameter<std::string>("candidate_topic", candidate_topic_, "");
  loadRuleParameter<std::string>("metrics_topic", metrics_topic_, "~/detection_eval_metrics");

  loadRuleParameter<double>("stamp_tolerance", stamp_tolerance_, 0.0);

  loadRuleParameter<double>("iou_fg", discrepancy_params_.iou_fg, 0.5);
  loadRuleParameter<double>("iou_bg", discrepancy_params_.iou_bg, 0.1);

  loadRuleParameter<int>("persistence_m", persistence_params_.m, 3);
  loadRuleParameter<int>("persistence_n", persistence_params_.n, 5);
  loadRuleParameter<double>("persistence_gate", persistence_params_.gate, 1.5);

  loadRuleParameter<double>("cusum_k", cusum_params_.k, 0.5);
  loadRuleParameter<double>("cusum_h", cusum_params_.h, 5.0);
  loadRuleParameter<double>("cusum_z_clip", cusum_params_.z_clip, 2.5);
  loadRuleParameter<int>("reference_frames", cusum_params_.reference_frames, 600);
  loadRuleParameter<std::vector<double>>("reference_mu", reference_mu_, {});
  loadRuleParameter<std::vector<double>>("reference_sigma", reference_sigma_, {});

  loadRuleParameter<double>("point_threshold", point_threshold_, 0.0);

  loadRuleParameter<double>("budget_seconds_per_hour", budget_seconds_per_hour_, 300.0);
  loadRuleParameter<double>("past_buffer_duration", past_buffer_duration_, 3.0);
  loadRuleParameter<double>("future_duration", future_duration_, 0.0);
  loadRuleParameter<double>("trigger_cooldown", trigger_cooldown_, 5.0);

  loadRuleParameter<int>("aggregation_window_size", aggregation_window_size_, 50);

  loadRuleParameter<std::string>("baseline_model_name", baseline_model_name_, "");
  loadRuleParameter<std::string>("baseline_model_version", baseline_model_version_, "");
  loadRuleParameter<std::string>("baseline_model_checkpoint", baseline_model_checkpoint_, "");
  loadRuleParameter<std::string>("baseline_model_description", baseline_model_description_, "");
  loadRuleParameter<std::string>("candidate_model_name", candidate_model_name_, "");
  loadRuleParameter<std::string>("candidate_model_version", candidate_model_version_, "");
  loadRuleParameter<std::string>("candidate_model_checkpoint", candidate_model_checkpoint_, "");
  loadRuleParameter<std::string>("candidate_model_description", candidate_model_description_, "");

  // (re-)initialize temporal state with the loaded parameters
  persistence_tracker_ = sm::PersistenceTracker(persistence_params_);
  budget_ = sm::RecordingBudget(budget_seconds_per_hour_, trigger_cooldown_);
  cusums_.clear();
  const bool static_reference = reference_mu_.size() == kNumCusumChannels && reference_sigma_.size() == kNumCusumChannels;
  if (!static_reference && (!reference_mu_.empty() || !reference_sigma_.empty())) {
    RCLCPP_WARN(ed_->get_logger(),
                "[%s] reference_mu / reference_sigma must contain %zu values each, using online warm-up instead",
                getRuleName().c_str(), kNumCusumChannels);
  }
  for (size_t c = 0; c < kNumCusumChannels; ++c) {
    cusums_.emplace_back(kCusumChannels[c].name, kCusumChannels[c].two_sided, kCusumChannels[c].sigma_floor, cusum_params_);
    if (static_reference) cusums_.back().setStaticReference(reference_mu_[c], reference_sigma_[c]);
  }

  metrics_publisher_ = ed_->create_publisher<DetectionEvalMetricsMsg>(metrics_topic_, 10);
}

// ---------------------------------------------------------------------------
// Evaluation: frame pairing
// ---------------------------------------------------------------------------

void ShadowModeEvaluatorRule::evaluate() {
  // Resolve client name to buffer ID
  const std::string client_id = resolveClientId(client_name_);
  if (client_id.empty()) {
    RCLCPP_DEBUG(ed_->get_logger(), "[%s] Client '%s' not yet connected, skipping", getRuleName().c_str(), client_name_.c_str());
    return;
  }

  // Fetch all buffered samples of both models, keep only frames not consumed yet
  auto newFrames = [&](const std::string& topic, const rclcpp::Time& last_stamp) {
    std::vector<std::shared_ptr<const ObjectListMsg>> frames;
    for (const auto& sample : buffer_->perception_msgs__ObjectList.get(client_id, "", topic)) {
      if (rclcpp::Time(sample.msg->header.stamp) > last_stamp) frames.push_back(sample.msg);
    }
    std::sort(frames.begin(), frames.end(),
              [](const auto& a, const auto& b) { return rclcpp::Time(a->header.stamp) < rclcpp::Time(b->header.stamp); });
    return frames;
  };
  const auto baseline_frames = newFrames(baseline_topic_, last_baseline_stamp_);
  const auto candidate_frames = newFrames(candidate_topic_, last_candidate_stamp_);

  // Pair frames by (nearly) identical header stamp in chronological order. A frame without
  // counterpart is counted as unpaired once the other model has moved past it; frames at the
  // end of either list are kept for the next cycle, as their counterpart may still arrive.
  size_t i = 0, j = 0;
  while (i < baseline_frames.size() && j < candidate_frames.size()) {
    const rclcpp::Time t_base(baseline_frames[i]->header.stamp);
    const rclcpp::Time t_cand(candidate_frames[j]->header.stamp);
    const double dt = (t_base - t_cand).seconds();
    if (std::abs(dt) <= stamp_tolerance_) {
      processFramePair(*baseline_frames[i], *candidate_frames[j]);
      last_baseline_stamp_ = t_base;
      last_candidate_stamp_ = t_cand;
      ++i;
      ++j;
    } else if (dt < 0.0) {
      RCLCPP_DEBUG(ed_->get_logger(), "[%s] Baseline frame %.3f has no candidate counterpart", getRuleName().c_str(),
                   t_base.seconds());
      last_baseline_stamp_ = t_base;
      unpaired_frames_++;
      ++i;
    } else {
      RCLCPP_DEBUG(ed_->get_logger(), "[%s] Candidate frame %.3f has no baseline counterpart", getRuleName().c_str(),
                   t_cand.seconds());
      last_candidate_stamp_ = t_cand;
      unpaired_frames_++;
      ++j;
    }
  }
}

// ---------------------------------------------------------------------------
// Evaluation: QUANTIFY -> CONFIRM -> DECIDE
// ---------------------------------------------------------------------------

void ShadowModeEvaluatorRule::processFramePair(const ObjectListMsg& baseline, const ObjectListMsg& candidate) {
  const rclcpp::Time frame_stamp(baseline.header.stamp);
  frames_evaluated_++;

  // [1] QUANTIFY
  sm::FrameResult frame = sm::evaluateFrame(toDetectedObjects(baseline), toDetectedObjects(candidate), discrepancy_params_);

  for (int k = 0; k < sm::NUM_CATEGORIES; ++k) total_category_counts_[k] += frame.category_counts[k];

  // [2] CONFIRM
  const std::vector<sm::ObjectResult> acute_objects = updatePersistence(frame);
  std::vector<TriggerEventMsg> events;

  if (!acute_objects.empty()) {
    TriggerEventMsg event;
    event.trigger_class = TriggerEventMsg::ACUTE;
    event.morphology = TriggerEventMsg::MORPH_PERSISTENT_LOCAL;
    // dominant category: the most frequent category among the newly confirmed objects
    std::array<int, sm::NUM_CATEGORIES> counts{};
    for (const sm::ObjectResult& o : acute_objects) counts[o.category]++;
    event.dominant_category.value = static_cast<uint8_t>(std::max_element(counts.begin(), counts.end()) - counts.begin());
    for (const sm::ObjectResult& o : acute_objects) event.objects.push_back(toObjectDiscrepancyMsg(o));
    events.push_back(event);
  }

  for (TriggerEventMsg& event : updateCusums(frame)) events.push_back(event);

  const bool point_exceeded = point_threshold_ > 0.0 && frame.discrepancy_score >= point_threshold_;
  if (point_exceeded && !point_active_) {
    TriggerEventMsg event;
    event.trigger_class = TriggerEventMsg::POINT;
    event.morphology = TriggerEventMsg::MORPH_POINT;
    event.dominant_category.value = dominantCategory(frame);
    events.push_back(event);
  }
  point_active_ = point_exceeded;

  // [3] DECIDE
  std::ostringstream reasons;
  bool recording_started = false;
  for (TriggerEventMsg& event : events) {
    event.score = frame.discrepancy_score;
    const bool started = decideTrigger(event, frame_stamp);
    recording_started = recording_started || started;
    if (started) {
      reasons << triggerClassName(event.trigger_class) << "/" << morphologyName(event.morphology) << ": "
              << sm::categoryName(event.dominant_category.value);
      if (!event.channel.empty()) reasons << " (" << event.channel << ")";
      reasons << "; ";
    }
  }

  // Update rolling window
  FrameRecord record;
  record.mean_delta_position = frame.mean_delta_position;
  record.mean_delta_yaw = frame.mean_delta_yaw;
  record.divergence_ratio = frame.divergence_ratio;
  record.discrepancy_score = frame.discrepancy_score;
  record.class_mismatches = frame.class_mismatches;
  record.matched_count = frame.matched_count;
  record.baseline_total = static_cast<int>(baseline.objects.size());
  record.candidate_total = static_cast<int>(candidate.objects.size());
  record.category_counts = frame.category_counts;
  frame_history_.push_back(record);
  while (static_cast<int>(frame_history_.size()) > std::max(aggregation_window_size_, 1)) {
    frame_history_.pop_front();
  }

  // Publish metrics for every evaluated frame pair
  DetectionEvalMetricsMsg msg;
  msg.header.stamp = baseline.header.stamp;
  msg.header.frame_id = baseline.header.frame_id;
  msg.threshold_exceeded = recording_started;
  msg.trigger_reason = reasons.str();
  msg.baseline_model.name = baseline_model_name_;
  msg.baseline_model.version = baseline_model_version_;
  msg.baseline_model.checkpoint = baseline_model_checkpoint_;
  msg.baseline_model.description = baseline_model_description_;
  msg.candidate_model.name = candidate_model_name_;
  msg.candidate_model.version = candidate_model_version_;
  msg.candidate_model.checkpoint = candidate_model_checkpoint_;
  msg.candidate_model.description = candidate_model_description_;
  msg.frame = toFrameMetricsMsg(frame, frame_stamp);
  for (const sm::ObjectResult& o : frame.objects) {
    if (o.category != sm::AGREEMENT) msg.discrepancies.push_back(toObjectDiscrepancyMsg(o));
  }
  msg.triggers = events;
  msg.window = computeAggregatedMetrics(frame_stamp);
  metrics_publisher_->publish(msg);

  RCLCPP_DEBUG(ed_->get_logger(),
               "[%s] Frame %.3f: D_t=%.3f  matched=%d  baseline_only=%d  candidate_only=%d  class_mm=%d  "
               "mean_offset=%.3f m  triggers=%zu",
               getRuleName().c_str(), frame_stamp.seconds(), frame.discrepancy_score, frame.matched_count,
               frame.baseline_only_count, frame.candidate_only_count, frame.class_mismatches, frame.mean_offset, events.size());
}

std::vector<sm::ObjectResult> ShadowModeEvaluatorRule::updatePersistence(sm::FrameResult& frame) {
  // structural discrepancies are confirmed over time; localization scatter is left to CUSUM
  std::vector<sm::PersistenceTracker::Observation> observations;
  std::vector<size_t> object_indices;
  for (size_t k = 0; k < frame.objects.size(); ++k) {
    const sm::ObjectResult& o = frame.objects[k];
    if (o.category != sm::BASELINE_ONLY && o.category != sm::CANDIDATE_ONLY && o.category != sm::CLASSIFICATION) continue;
    observations.push_back({o.x, o.y, o.category});
    object_indices.push_back(k);
  }

  const std::vector<sm::PersistenceTracker::State> states = persistence_tracker_.update(observations);

  std::vector<sm::ObjectResult> acute_objects;
  for (size_t k = 0; k < states.size(); ++k) {
    sm::ObjectResult& o = frame.objects[object_indices[k]];
    o.persistence_hits = states[k].hits;
    o.confirmed = states[k].confirmed;
    if (states[k].newly_confirmed) acute_objects.push_back(o);
  }
  return acute_objects;
}

std::vector<TriggerEventMsg> ShadowModeEvaluatorRule::updateCusums(const sm::FrameResult& frame) {
  std::vector<TriggerEventMsg> events;
  for (size_t c = 0; c < cusums_.size(); ++c) {
    sm::Cusum& cusum = cusums_[c];

    double x = 0.0;
    switch (c) {
      case CUSUM_DISCREPANCY_SCORE:
        x = frame.discrepancy_score;
        break;
      case CUSUM_BASELINE_ONLY_RATE:
        x = frame.score_components[sm::BASELINE_ONLY];
        break;
      case CUSUM_MEAN_OFFSET:
        if (frame.matched_count == 0) continue;  // undefined without accepted pairs
        x = frame.mean_offset;
        break;
    }

    if (cusum.update(x) == sm::Cusum::NONE) continue;

    TriggerEventMsg event;
    event.trigger_class = TriggerEventMsg::SYSTEMATIC;
    event.channel = cusum.name();
    event.cusum_statistic = cusum.lastAlarmStatistic();
    event.cusum_threshold = cusum.threshold();
    if (c == CUSUM_MEAN_OFFSET) {
      event.morphology = TriggerEventMsg::MORPH_COMMON_MODE;
      event.dominant_category.value = sm::LOCALIZATION;
    } else if (c == CUSUM_BASELINE_ONLY_RATE) {
      event.morphology = TriggerEventMsg::MORPH_SYSTEMATIC;
      event.dominant_category.value = sm::BASELINE_ONLY;
    } else {
      event.morphology = TriggerEventMsg::MORPH_SYSTEMATIC;
      event.dominant_category.value = dominantCategory(frame);
    }
    events.push_back(event);
  }
  return events;
}

bool ShadowModeEvaluatorRule::decideTrigger(TriggerEventMsg& event, const rclcpp::Time& frame_stamp) {
  const double now_s = frame_stamp.seconds();
  const sm::RecordingBudget::Decision decision = budget_.request(now_s, past_buffer_duration_ + future_duration_);
  const double remaining = budget_.remaining(now_s);
  event.budget_remaining_s = std::isfinite(remaining) ? remaining : -1.0;

  if (decision != sm::RecordingBudget::ACCEPTED) {
    event.suppressed = true;
    event.suppression_reason = sm::RecordingBudget::decisionName(decision);
    triggers_suppressed_++;
    RCLCPP_DEBUG(ed_->get_logger(), "[%s] Suppressed %s/%s trigger (%s)", getRuleName().c_str(),
                 triggerClassName(event.trigger_class), morphologyName(event.morphology), event.suppression_reason.c_str());
    return false;
  }

  // Build recording ID: shadow_<trigger_class>_<morphology>_<unix_timestamp_s>
  const std::string ts = std::to_string(static_cast<std::time_t>(ed_->now().seconds()));
  event.recording_id =
      std::string("shadow_") + triggerClassName(event.trigger_class) + "_" + morphologyName(event.morphology) + "_" + ts;

  RCLCPP_INFO(ed_->get_logger(),
              "[%s] Triggering bag recording '%s': class=%s morphology=%s category=%s channel='%s' "
              "D_t=%.3f objects=%zu budget_remaining=%.1f s",
              getRuleName().c_str(), event.recording_id.c_str(), triggerClassName(event.trigger_class),
              morphologyName(event.morphology), sm::categoryName(event.dominant_category.value), event.channel.c_str(),
              event.score, event.objects.size(), remaining);

  start(rclcpp::Duration::from_seconds(past_buffer_duration_), rclcpp::Duration::from_seconds(future_duration_), target_clients_,
        event.recording_id);
  triggers_fired_++;
  return true;
}

// ---------------------------------------------------------------------------
// Message conversion
// ---------------------------------------------------------------------------

std::vector<sm::DetectedObject> ShadowModeEvaluatorRule::toDetectedObjects(const ObjectListMsg& list) {
  namespace oa = perception_msgs::object_access;
  std::vector<sm::DetectedObject> objects;
  objects.reserve(list.objects.size());
  for (const ObjectMsg& obj : list.objects) {
    sm::DetectedObject d;
    d.x = oa::getX(obj);
    d.y = oa::getY(obj);
    d.z = oa::getZ(obj);
    d.yaw = oa::getYaw(obj);
    d.confidence = obj.existence_probability;
    d.object_class = oa::getClassWithHighestProbability(obj).type;
    try {
      d.length = oa::getLength(obj);
      d.width = oa::getWidth(obj);
      d.height = oa::getHeight(obj);
    } catch (const std::exception& e) {
      // state model without dimensions: fall back to a unit box so that IoU stays defined
      d.length = d.width = d.height = 1.0;
      if (!dimension_warning_logged_) {
        RCLCPP_WARN(ed_->get_logger(), "[%s] Object without dimensions (%s), assuming 1 m box", getRuleName().c_str(), e.what());
        dimension_warning_logged_ = true;
      }
    }
    objects.push_back(d);
  }
  return objects;
}

uint8_t ShadowModeEvaluatorRule::dominantCategory(const sm::FrameResult& frame) {
  const auto it = std::max_element(frame.score_components.begin() + 1, frame.score_components.end());
  return *it > 0.0 ? static_cast<uint8_t>(it - frame.score_components.begin()) : static_cast<uint8_t>(sm::AGREEMENT);
}

FrameMetricsMsg ShadowModeEvaluatorRule::toFrameMetricsMsg(const sm::FrameResult& frame, const rclcpp::Time& stamp) const {
  FrameMetricsMsg msg;
  msg.frame_stamp = stamp;
  msg.matched_count = frame.matched_count;
  msg.baseline_only_count = frame.baseline_only_count;
  msg.candidate_only_count = frame.candidate_only_count;
  msg.divergence_ratio = frame.divergence_ratio;
  msg.mean_delta_position = frame.mean_delta_position;
  msg.mean_delta_yaw = frame.mean_delta_yaw;
  msg.mean_delta_confidence = frame.mean_delta_confidence;
  msg.class_mismatches = frame.class_mismatches;
  msg.category_counts.assign(frame.category_counts.begin(), frame.category_counts.end());
  msg.discrepancy_score = frame.discrepancy_score;
  msg.score_components.assign(frame.score_components.begin(), frame.score_components.end());
  msg.mean_dx = frame.mean_dx;
  msg.mean_dy = frame.mean_dy;
  msg.mean_offset = frame.mean_offset;
  msg.mean_d_lon = frame.mean_d_lon;
  msg.mean_d_lat = frame.mean_d_lat;
  msg.mean_dz = frame.mean_dz;
  msg.mean_dl_rel = frame.mean_dl_rel;
  msg.mean_dw_rel = frame.mean_dw_rel;
  msg.mean_dh_rel = frame.mean_dh_rel;
  msg.mean_dyaw = frame.mean_dyaw;
  msg.mean_d_confidence = frame.mean_d_confidence;
  return msg;
}

ObjectDiscrepancyMsg ShadowModeEvaluatorRule::toObjectDiscrepancyMsg(const sm::ObjectResult& o) {
  ObjectDiscrepancyMsg msg;
  msg.category.value = o.category;
  msg.baseline_index = o.baseline_index;
  msg.candidate_index = o.candidate_index;
  msg.baseline_class = o.baseline_class;
  msg.candidate_class = o.candidate_class;
  msg.position.x = o.x;
  msg.position.y = o.y;
  msg.position.z = o.z;
  msg.iou_bev = o.iou_bev;
  msg.dx = o.dx;
  msg.dy = o.dy;
  msg.d_lon = o.d_lon;
  msg.d_lat = o.d_lat;
  msg.dz = o.dz;
  msg.dl_rel = o.dl_rel;
  msg.dw_rel = o.dw_rel;
  msg.dh_rel = o.dh_rel;
  msg.dyaw = o.dyaw;
  msg.d_confidence = o.d_confidence;
  msg.persistence_hits = static_cast<uint8_t>(o.persistence_hits);
  msg.confirmed = o.confirmed;
  return msg;
}

AggregatedMetricsMsg ShadowModeEvaluatorRule::computeAggregatedMetrics(const rclcpp::Time& frame_stamp) {
  AggregatedMetricsMsg msg;

  // temporal state
  for (const sm::Cusum& cusum : cusums_) {
    msg.cusum_channels.push_back(cusum.name());
    msg.cusum_upper.push_back(cusum.upper());
    msg.cusum_lower.push_back(cusum.lower());
    msg.reference_mu.push_back(cusum.mu());
    msg.reference_sigma.push_back(cusum.sigma());
  }
  msg.reference_ready = std::all_of(cusums_.begin(), cusums_.end(), [](const sm::Cusum& c) { return c.referenceReady(); });
  msg.frames_evaluated = frames_evaluated_;
  msg.unpaired_frames = unpaired_frames_;
  msg.triggers_fired = triggers_fired_;
  msg.triggers_suppressed = triggers_suppressed_;
  const double remaining = budget_.remaining(frame_stamp.seconds());
  msg.budget_remaining_s = std::isfinite(remaining) ? remaining : -1.0;

  msg.total_category_counts.assign(total_category_counts_.begin(), total_category_counts_.end());
  msg.total_discrepancy_rate = sm::pooledDiscrepancyRate(total_category_counts_);

  const int n = static_cast<int>(frame_history_.size());
  msg.window_size = n;
  if (n == 0) return msg;

  std::array<int64_t, sm::NUM_CATEGORIES> window_counts{};
  for (const auto& r : frame_history_) {
    for (int k = 0; k < sm::NUM_CATEGORIES; ++k) window_counts[k] += r.category_counts[k];
  }
  msg.window_discrepancy_rate = sm::pooledDiscrepancyRate(window_counts);

  // Collect scalar series
  std::vector<double> dpos, dyaw, div_ratio, score;
  double sum_class_mm = 0.0, sum_matched = 0.0;
  double sum_baseline = 0.0, sum_candidate = 0.0;

  for (const auto& r : frame_history_) {
    dpos.push_back(r.mean_delta_position);
    dyaw.push_back(r.mean_delta_yaw);
    div_ratio.push_back(r.divergence_ratio);
    score.push_back(r.discrepancy_score);
    sum_class_mm += r.class_mismatches;
    sum_matched += r.matched_count;
    sum_baseline += r.baseline_total;
    sum_candidate += r.candidate_total;
  }

  // Helper lambdas
  auto mean = [](const std::vector<double>& v) { return std::accumulate(v.begin(), v.end(), 0.0) / v.size(); };
  auto std_dev = [&mean](const std::vector<double>& v) {
    double m = mean(v);
    double sq_sum = 0.0;
    for (double x : v) sq_sum += (x - m) * (x - m);
    return std::sqrt(sq_sum / v.size());
  };
  auto percentile = [](std::vector<double> v, double p) {
    std::sort(v.begin(), v.end());
    const size_t idx = static_cast<size_t>(p / 100.0 * (v.size() - 1));
    return v[idx];
  };

  msg.mean_delta_position = mean(dpos);
  msg.std_delta_position = std_dev(dpos);
  msg.p50_delta_position = percentile(dpos, 50.0);
  msg.p90_delta_position = percentile(dpos, 90.0);

  msg.mean_delta_yaw = mean(dyaw);
  msg.std_delta_yaw = std_dev(dyaw);
  msg.p50_delta_yaw = percentile(dyaw, 50.0);
  msg.p90_delta_yaw = percentile(dyaw, 90.0);

  msg.mean_divergence_ratio = mean(div_ratio);
  msg.max_divergence_ratio = *std::max_element(div_ratio.begin(), div_ratio.end());

  msg.mean_discrepancy_score = mean(score);
  msg.max_discrepancy_score = *std::max_element(score.begin(), score.end());

  msg.class_mismatch_rate = sum_matched > 0.0 ? sum_class_mm / sum_matched : 0.0;
  msg.mean_detection_count_ratio = sum_baseline > 0.0 ? sum_candidate / sum_baseline : 0.0;

  return msg;
}

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

std::string ShadowModeEvaluatorRule::resolveClientId(const std::string& client_name) const {
  for (const event_detector::ClientConnection& c : ed_->getConnectedClients()) {
    if (c.name == client_name) return c.id;
  }
  return {};
}

}  // namespace event_detector_recording_trigger_plugin
