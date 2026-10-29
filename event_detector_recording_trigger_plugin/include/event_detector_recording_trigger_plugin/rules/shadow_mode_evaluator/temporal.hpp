// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace event_detector_recording_trigger_plugin {
namespace shadow_mode {

struct PersistenceParams {
  int m = 3;          ///< required hits ...
  int n = 5;          ///< ... within the last n frames (n <= 32)
  double gate = 1.5;  ///< [m] association gate between consecutive frames
};

struct CusumParams {
  double k = 0.5;              ///< slack [sigma]
  double h = 5.0;              ///< alarm threshold [sigma]
  double z_clip = 2.5;         ///< max |standardized sample| per frame [sigma] (<= 0 disables clipping)
  int reference_frames = 600;  ///< warm-up length [frames]
};

/**
 * M-of-N persistence confirmation of discrepancy candidates without object tracks
 * (classic radar track-confirmation logic). Candidates are associated frame-to-frame by
 * nearest neighbour within a gate, separately per category. The sensor is assumed to be
 * stationary, so no ego-motion compensation is applied.
 */
class PersistenceTracker {
 public:
  struct Observation {
    double x = 0.0;
    double y = 0.0;
    uint8_t category = 0;
  };

  struct State {
    int hits = 0;                  ///< frames with this discrepancy within the last n frames
    bool confirmed = false;        ///< hits >= m
    bool newly_confirmed = false;  ///< confirmed for the first time in this frame
  };

  /**
   * @param   params  persistence parameters; n is clamped to [1, 32] and m to [1, n]
   */
  explicit PersistenceTracker(const PersistenceParams& params = PersistenceParams());

  /**
   * Advances the tracker by one frame.
   *
   * @return  confirmation state per observation (same order)
   */
  std::vector<State> update(const std::vector<Observation>& observations);

  /**
   * Number of currently tracked discrepancy candidates.
   */
  size_t size() const { return candidates_.size(); }

 private:
  struct Candidate {
    double x = 0.0;
    double y = 0.0;
    uint8_t category = 0;
    uint32_t history = 0;  ///< bit i set = observed i frames ago
    bool confirmation_reported = false;
  };

  PersistenceParams params_;
  uint32_t history_mask_;
  std::vector<Candidate> candidates_;
};

/**
 * CUSUM change detector (Page 1954) on a standardized scalar series. The reference
 * mean / standard deviation is either set statically or estimated online during a
 * warm-up phase (Welford); no alarms are raised during warm-up. Standardized samples are
 * clipped to z_clip, so a single outlier frame cannot raise an alarm on its own: with
 * z_clip = 2.5, k = 0.5 and h = 5, at least 3 elevated frames are required. Alarms are latched:
 * a sustained shift raises a single alarm, the side is re-armed once its statistic
 * has decayed back to zero.
 */
class Cusum {
 public:
  enum Alarm { NONE = 0, UPPER = 1, LOWER = -1 };

  /**
   * @param   name         channel name used for reporting
   * @param   two_sided    whether downward shifts are detected in addition to upward shifts
   * @param   sigma_floor  lower bound for the reference standard deviation
   * @param   params       CUSUM parameters
   */
  Cusum(const std::string& name, bool two_sided, double sigma_floor, const CusumParams& params = CusumParams());

  /**
   * Sets the reference mean / standard deviation and skips the warm-up phase.
   *
   * @param   mu     reference mean
   * @param   sigma  reference standard deviation (raised to sigma_floor if smaller)
   */
  void setStaticReference(double mu, double sigma);

  /**
   * Adds a sample; returns an alarm only on the transition into the out-of-control state.
   */
  Alarm update(double x);

  /**
   * Channel name.
   */
  const std::string& name() const { return name_; }

  /**
   * Whether downward shifts are detected as well.
   */
  bool twoSided() const { return two_sided_; }

  /**
   * Whether the reference is set (statically or after the warm-up phase).
   */
  bool referenceReady() const { return reference_ready_; }

  /**
   * Current upper CUSUM statistic [sigma].
   */
  double upper() const { return s_upper_; }

  /**
   * Current lower CUSUM statistic [sigma] (always 0 if one-sided).
   */
  double lower() const { return s_lower_; }

  /**
   * Reference mean.
   */
  double mu() const { return mu_; }

  /**
   * Reference standard deviation.
   */
  double sigma() const { return sigma_; }

  /**
   * Alarm threshold h [sigma].
   */
  double threshold() const { return params_.h; }

  /**
   * CUSUM statistic at the time of the last alarm.
   */
  double lastAlarmStatistic() const { return last_alarm_statistic_; }

 private:
  std::string name_;
  bool two_sided_;
  double sigma_floor_;
  CusumParams params_;

  bool reference_ready_ = false;
  double mu_ = 0.0;
  double sigma_ = 1.0;
  int warmup_n_ = 0;
  double warmup_mean_ = 0.0;
  double warmup_m2_ = 0.0;

  double s_upper_ = 0.0;
  double s_lower_ = 0.0;
  bool upper_latched_ = false;
  bool lower_latched_ = false;
  double last_alarm_statistic_ = 0.0;
};

/**
 * Raw-data recording budget: token bucket refilled with budget_seconds_per_hour,
 * combined with a minimum spacing between two recordings.
 */
class RecordingBudget {
 public:
  enum Decision { ACCEPTED, COOLDOWN, BUDGET };

  /**
   * @param   seconds_per_hour  recording budget; <= 0 disables the budget
   * @param   cooldown          [s] minimum spacing between two accepted recordings
   */
  RecordingBudget(double seconds_per_hour = 300.0, double cooldown = 5.0);

  /**
   * Requests a recording of duration cost [s] at time now [s]; consumes budget if accepted.
   */
  Decision request(double now, double cost);

  /**
   * Remaining budget [s] at time now [s] (infinity if the budget is disabled).
   */
  double remaining(double now);

  /**
   * Short name of a rejection reason ("cooldown", "budget"); empty string for ACCEPTED.
   */
  static const char* decisionName(Decision decision);

 private:
  /**
   * Refills the token bucket for the time elapsed up to now [s].
   */
  void refill(double now);

  double capacity_;
  double cooldown_;
  double tokens_;
  double last_refill_ = 0.0;
  bool initialized_ = false;
  double last_accept_ = 0.0;
  bool has_accepted_ = false;
};

}  // namespace shadow_mode
}  // namespace event_detector_recording_trigger_plugin
