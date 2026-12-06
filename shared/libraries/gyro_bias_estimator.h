#pragma once

// Gyro bias estimation for a BMI088 without a heater or magnetometer: the attitude filter
// integrates the gyro directly, so any bias becomes heading drift (measured 0.11 deg/s on
// the Omni, 2026-12-05).
//
// - At start-up the bias is the mean over the first `initial_s` of stillness. A sample
//   that moves restarts the average; after `timeout_s` without enough stillness the
//   estimator starts with zero bias and relies on the tracking below.
// - Afterwards, once the sensor has been still for `settle_s`, the bias follows the
//   measured rate with time constant `tau_s`, which tracks the temperature drift.
//
// Still = corrected rate below `still_rate` on every axis and |accel| within
// `still_accel_ratio` of its slow average (unit-agnostic). Pure, no HAL:
// tests/gyro_bias/test_gyro_bias.cc runs it on the host.

#include <cmath>

namespace imu {

class GyroBiasEstimator {
 public:
  struct Config {
    float initial_s = 1.0f;
    float timeout_s = 5.0f;
    float settle_s = 1.0f;
    float tau_s = 20.0f;
    float still_rate = 0.01f;               // rad/s, ~0.57 deg/s
    float initial_still_rate = 0.05f;       // rad/s, raw rate before any bias is known
    float still_accel_ratio = 0.03f;
    float max_bias = 0.05f;                 // rad/s per axis, far above a BMI088's spec
  };

  GyroBiasEstimator() : GyroBiasEstimator(Config{}) {}
  explicit GyroBiasEstimator(const Config& config) : config_(config) {}

  // gyro in rad/s, accel in any unit, dt in s.
  void Update(const float gyro[3], const float accel[3], float dt) {
    if (!(dt > 0.0f) || dt > 0.1f) return;
    elapsed_s_ += dt;

    const float accel_norm =
        std::sqrt(accel[0] * accel[0] + accel[1] * accel[1] + accel[2] * accel[2]);
    if (accel_avg_ <= 0.0f) accel_avg_ = accel_norm;
    const bool accel_still =
        std::fabs(accel_norm - accel_avg_) <= config_.still_accel_ratio * accel_avg_;
    accel_avg_ += (accel_norm - accel_avg_) * std::fmin(1.0f, dt / 0.5f);

    if (!initialized_) {
      bool still = accel_still;
      for (int i = 0; i < 3; ++i)
        still = still && std::fabs(gyro[i]) <= config_.initial_still_rate;
      if (still) {
        for (int i = 0; i < 3; ++i) sum_[i] += gyro[i] * dt;
        sum_s_ += dt;
      } else {
        sum_[0] = sum_[1] = sum_[2] = 0.0f;
        sum_s_ = 0.0f;
      }
      if (sum_s_ >= config_.initial_s) {
        for (int i = 0; i < 3; ++i) bias_[i] = Clamp(sum_[i] / sum_s_);
        initialized_ = true;
        calibrated_at_start_ = true;
      } else if (elapsed_s_ >= config_.timeout_s) {
        initialized_ = true;  // start from zero bias; tracking takes over
      }
      return;
    }

    bool still = accel_still;
    for (int i = 0; i < 3; ++i) still = still && std::fabs(gyro[i] - bias_[i]) <= config_.still_rate;
    still_s_ = still ? still_s_ + dt : 0.0f;
    if (still_s_ >= config_.settle_s) {
      const float k = std::fmin(1.0f, dt / config_.tau_s);
      for (int i = 0; i < 3; ++i) bias_[i] = Clamp(bias_[i] + (gyro[i] - bias_[i]) * k);
    }
  }

  void Correct(const float gyro[3], float out[3]) const {
    for (int i = 0; i < 3; ++i) out[i] = gyro[i] - bias_[i];
  }

  bool initialized() const { return initialized_; }
  bool calibrated_at_start() const { return calibrated_at_start_; }
  const float* bias() const { return bias_; }

 private:
  float Clamp(float v) const {
    return std::fmax(-config_.max_bias, std::fmin(config_.max_bias, v));
  }

  Config config_;
  float bias_[3] = {0.0f, 0.0f, 0.0f};
  float sum_[3] = {0.0f, 0.0f, 0.0f};
  float sum_s_ = 0.0f;
  float elapsed_s_ = 0.0f;
  float still_s_ = 0.0f;
  float accel_avg_ = 0.0f;
  bool initialized_ = false;
  bool calibrated_at_start_ = false;
};

}  // namespace imu
