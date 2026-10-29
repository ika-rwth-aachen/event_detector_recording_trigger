// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: Apache-2.0

#include <event_detector_recording_trigger_plugin/rules/shadow_mode_evaluator/temporal.hpp>

#include <algorithm>
#include <bitset>
#include <cmath>
#include <limits>
#include <tuple>

namespace event_detector_recording_trigger_plugin {
namespace shadow_mode {

// ---------------------------------------------------------------------------
// PersistenceTracker
// ---------------------------------------------------------------------------

PersistenceTracker::PersistenceTracker(const PersistenceParams& params) : params_(params) {
  params_.n = std::clamp(params_.n, 1, 32);
  params_.m = std::clamp(params_.m, 1, params_.n);
  history_mask_ = params_.n == 32 ? 0xFFFFFFFFu : ((1u << params_.n) - 1u);
}

std::vector<PersistenceTracker::State> PersistenceTracker::update(const std::vector<Observation>& observations) {
  // age all candidates by one frame
  for (Candidate& c : candidates_) c.history = (c.history << 1) & history_mask_;

  // greedy nearest-neighbour association within the gate, per category
  std::vector<std::tuple<double, size_t, size_t>> pairs;  // (distance, observation, candidate)
  for (size_t o = 0; o < observations.size(); ++o) {
    for (size_t c = 0; c < candidates_.size(); ++c) {
      if (observations[o].category != candidates_[c].category) continue;
      const double d = std::hypot(observations[o].x - candidates_[c].x, observations[o].y - candidates_[c].y);
      if (d <= params_.gate) pairs.emplace_back(d, o, c);
    }
  }
  std::sort(pairs.begin(), pairs.end());

  std::vector<int> observation_to_candidate(observations.size(), -1);
  std::vector<bool> candidate_used(candidates_.size(), false);
  for (const auto& [d, o, c] : pairs) {
    if (observation_to_candidate[o] >= 0 || candidate_used[c]) continue;
    observation_to_candidate[o] = static_cast<int>(c);
    candidate_used[c] = true;
  }

  for (size_t o = 0; o < observations.size(); ++o) {
    if (observation_to_candidate[o] < 0) {
      Candidate c;
      c.category = observations[o].category;
      candidates_.push_back(c);
      observation_to_candidate[o] = static_cast<int>(candidates_.size() - 1);
    }
    Candidate& c = candidates_[observation_to_candidate[o]];
    c.x = observations[o].x;
    c.y = observations[o].y;
    c.history |= 1u;
  }

  std::vector<State> states(observations.size());
  for (size_t o = 0; o < observations.size(); ++o) {
    Candidate& c = candidates_[observation_to_candidate[o]];
    State& s = states[o];
    s.hits = static_cast<int>(std::bitset<32>(c.history).count());
    s.confirmed = s.hits >= params_.m;
    // report a persistent discrepancy only once as long as it is continuously present
    s.newly_confirmed = s.confirmed && !c.confirmation_reported;
    if (s.newly_confirmed) c.confirmation_reported = true;
  }

  // drop candidates without any observation within the last n frames
  candidates_.erase(std::remove_if(candidates_.begin(), candidates_.end(), [](const Candidate& c) { return c.history == 0; }),
                    candidates_.end());

  return states;
}

// ---------------------------------------------------------------------------
// Cusum
// ---------------------------------------------------------------------------

Cusum::Cusum(const std::string& name, bool two_sided, double sigma_floor, const CusumParams& params)
    : name_(name), two_sided_(two_sided), sigma_floor_(sigma_floor), params_(params) {}

void Cusum::setStaticReference(double mu, double sigma) {
  mu_ = mu;
  sigma_ = std::max(sigma, sigma_floor_);
  reference_ready_ = true;
}

Cusum::Alarm Cusum::update(double x) {
  if (!std::isfinite(x)) return NONE;

  if (!reference_ready_) {
    warmup_n_++;
    const double delta = x - warmup_mean_;
    warmup_mean_ += delta / warmup_n_;
    warmup_m2_ += delta * (x - warmup_mean_);
    if (warmup_n_ >= std::max(params_.reference_frames, 2)) {
      setStaticReference(warmup_mean_, std::sqrt(warmup_m2_ / (warmup_n_ - 1)));
    }
    return NONE;
  }

  // clip the standardized sample (winsorized CUSUM): a shift must persist over several frames to alarm
  double z = (x - mu_) / sigma_;
  if (params_.z_clip > 0.0) z = std::clamp(z, -params_.z_clip, params_.z_clip);
  s_upper_ = std::max(0.0, s_upper_ + z - params_.k);
  if (two_sided_) s_lower_ = std::max(0.0, s_lower_ - z - params_.k);

  // An alarm is raised when a statistic crosses h and then latched: while latched, the statistic is
  // clamped to h and the side is re-armed once it has decayed back to zero (process back in control).
  // A sustained shift thus raises exactly one alarm, while the reference is kept unchanged.
  Alarm alarm = NONE;
  if (!upper_latched_ && s_upper_ > params_.h) {
    alarm = UPPER;
    last_alarm_statistic_ = s_upper_;
    upper_latched_ = true;
  } else if (two_sided_ && !lower_latched_ && s_lower_ > params_.h) {
    alarm = LOWER;
    last_alarm_statistic_ = s_lower_;
    lower_latched_ = true;
  }
  if (upper_latched_) {
    s_upper_ = std::min(s_upper_, params_.h);
    if (s_upper_ <= 0.0) upper_latched_ = false;
  }
  if (lower_latched_) {
    s_lower_ = std::min(s_lower_, params_.h);
    if (s_lower_ <= 0.0) lower_latched_ = false;
  }
  return alarm;
}

// ---------------------------------------------------------------------------
// RecordingBudget
// ---------------------------------------------------------------------------

RecordingBudget::RecordingBudget(double seconds_per_hour, double cooldown)
    : capacity_(seconds_per_hour), cooldown_(cooldown), tokens_(seconds_per_hour) {}

void RecordingBudget::refill(double now) {
  if (!initialized_) {
    last_refill_ = now;
    initialized_ = true;
  }
  if (capacity_ <= 0.0) return;
  const double dt = std::max(0.0, now - last_refill_);
  tokens_ = std::min(capacity_, tokens_ + dt * capacity_ / 3600.0);
  last_refill_ = std::max(last_refill_, now);
}

RecordingBudget::Decision RecordingBudget::request(double now, double cost) {
  refill(now);
  if (has_accepted_ && now - last_accept_ < cooldown_) return COOLDOWN;
  if (capacity_ > 0.0) {
    // a recording longer than the whole budget is accepted once the bucket is full
    if (tokens_ < std::min(cost, capacity_)) return BUDGET;
    tokens_ = std::max(0.0, tokens_ - cost);
  }
  last_accept_ = now;
  has_accepted_ = true;
  return ACCEPTED;
}

double RecordingBudget::remaining(double now) {
  refill(now);
  return capacity_ > 0.0 ? tokens_ : std::numeric_limits<double>::infinity();
}

const char* RecordingBudget::decisionName(Decision decision) {
  switch (decision) {
    case COOLDOWN:
      return "cooldown";
    case BUDGET:
      return "budget";
    default:
      return "";
  }
}

}  // namespace shadow_mode
}  // namespace event_detector_recording_trigger_plugin
