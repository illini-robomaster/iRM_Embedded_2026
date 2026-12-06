/*
 * Host test for shared/libraries/gyro_bias_estimator.h.
 *
 *   g++ -std=c++17 -Wall -Wextra -Werror -Ishared/libraries \
 *       tests/gyro_bias/test_gyro_bias.cc -o /tmp/test_gyro_bias && /tmp/test_gyro_bias
 */

#include <cmath>
#include <cstdio>
#include <cstdlib>

#include "gyro_bias_estimator.h"

namespace {

int failures = 0;

void CheckNear(double a, double b, double tol, const char* what) {
  if (std::fabs(a - b) > tol) {
    ++failures;
    std::printf("FAIL: %s (%.6f vs %.6f)\n", what, a, b);
  }
}

void Check(bool ok, const char* what) {
  if (!ok) {
    ++failures;
    std::printf("FAIL: %s\n", what);
  }
}

constexpr float kDt = 0.001f;  // BMI088 gyro ODR 1 kHz
constexpr float kDegToRad = 3.14159265f / 180.0f;

// Small deterministic noise, roughly a BMI088's at 1 kHz.
float Noise(unsigned* state) {
  *state = *state * 1103515245u + 12345u;
  return (static_cast<int>((*state >> 16) % 2001) - 1000) / 1000.0f * 0.002f;
}

void Run(imu::GyroBiasEstimator* est, float seconds, const float rate[3], const float bias[3],
         float accel_z, unsigned* seed, double* heading_deg = nullptr) {
  const int n = static_cast<int>(seconds / kDt);
  for (int k = 0; k < n; ++k) {
    float g[3], a[3] = {0.0f, 0.0f, accel_z};
    for (int i = 0; i < 3; ++i) g[i] = rate[i] + bias[i] + Noise(seed);
    est->Update(g, a, kDt);
    if (heading_deg != nullptr && est->initialized()) {
      float c[3];
      est->Correct(g, c);
      *heading_deg += c[2] * kDt / kDegToRad;
    }
  }
}

void TestStartupCalibration() {
  imu::GyroBiasEstimator est;
  unsigned seed = 1;
  const float zero[3] = {0, 0, 0};
  const float bias[3] = {0.0012f, -0.0007f, -0.0019f};  // -0.11 deg/s on z, as measured
  Run(&est, 0.5f, zero, bias, 9.8f, &seed);
  Check(!est.initialized(), "not ready before initial_s");
  Run(&est, 0.6f, zero, bias, 9.8f, &seed);
  Check(est.initialized() && est.calibrated_at_start(), "ready after 1 s still");
  for (int i = 0; i < 3; ++i) CheckNear(est.bias()[i], bias[i], 1e-4, "startup bias");

  // A minute standing still: heading must stay put.
  double heading = 0;
  Run(&est, 60.0f, zero, bias, 9.8f, &seed, &heading);
  CheckNear(heading, 0.0, 0.05, "heading drift over 60 s still");
}

void TestMotionRestartsStartup() {
  imu::GyroBiasEstimator est;
  unsigned seed = 2;
  const float zero[3] = {0, 0, 0};
  const float bias[3] = {0.001f, 0.001f, 0.001f};
  const float turning[3] = {0, 0, 0.5f};
  Run(&est, 0.8f, zero, bias, 9.8f, &seed);
  Run(&est, 0.3f, turning, bias, 9.8f, &seed);  // picked up and turned
  Run(&est, 0.8f, zero, bias, 9.8f, &seed);
  Check(!est.initialized(), "motion restarts the start-up average");
  Run(&est, 0.3f, zero, bias, 9.8f, &seed);
  Check(est.initialized() && est.calibrated_at_start(), "ready after a full still second");
  CheckNear(est.bias()[2], bias[2], 1e-4, "bias unaffected by the turn");
}

void TestTimeoutThenTracking() {
  imu::GyroBiasEstimator est;
  unsigned seed = 3;
  const float bias[3] = {0.0f, 0.0f, 0.002f};
  const float turning[3] = {0, 0, 0.3f};
  Run(&est, 5.1f, turning, bias, 9.8f, &seed);
  Check(est.initialized() && !est.calibrated_at_start(), "timeout starts with zero bias");
  CheckNear(est.bias()[2], 0.0, 1e-9, "zero bias after timeout");
  const float zero[3] = {0, 0, 0};
  Run(&est, 100.0f, zero, bias, 9.8f, &seed);  // still: tracking converges (tau 20 s)
  CheckNear(est.bias()[2], bias[2], 1e-4, "tracking converges when still");
}

void TestTemperatureDriftTracked() {
  imu::GyroBiasEstimator est;
  unsigned seed = 4;
  const float zero[3] = {0, 0, 0};
  float bias[3] = {0, 0, -0.0019f};
  Run(&est, 1.1f, zero, bias, 9.8f, &seed);
  bias[2] = -0.0010f;  // warmed up
  Run(&est, 120.0f, zero, bias, 9.8f, &seed);
  CheckNear(est.bias()[2], bias[2], 5e-5, "bias follows a temperature change");
}

void TestSlowTurnNotAbsorbed() {
  imu::GyroBiasEstimator est;
  unsigned seed = 5;
  const float zero[3] = {0, 0, 0};
  const float bias[3] = {0, 0, 0.001f};
  Run(&est, 1.1f, zero, bias, 9.8f, &seed);
  // 2 deg/s for 10 s (a slow chassis turn) is above still_rate: the bias must not move.
  const float slow[3] = {0, 0, 2.0f * kDegToRad};
  double heading = 0;
  Run(&est, 10.0f, slow, bias, 9.8f, &seed, &heading);
  CheckNear(est.bias()[2], bias[2], 1e-4, "slow turn not absorbed");
  CheckNear(heading, 20.0, 0.05, "slow turn integrates to 20 deg");
}

void TestShakeBlocksTracking() {
  imu::GyroBiasEstimator est;
  unsigned seed = 6;
  const float zero[3] = {0, 0, 0};
  const float bias[3] = {0, 0, 0.001f};
  Run(&est, 1.1f, zero, bias, 9.8f, &seed);
  // Being driven: rate looks still but the accelerometer does not.
  const float wrong_bias[3] = {0, 0, 0.004f};
  for (int k = 0; k < 20000; ++k) {
    float g[3] = {Noise(&seed), Noise(&seed), wrong_bias[2] + Noise(&seed)};
    float a[3] = {0, 0, 9.8f + ((k / 50) % 2 ? 1.5f : -1.5f)};
    est.Update(g, a, kDt);
  }
  CheckNear(est.bias()[2], bias[2], 1e-4, "accelerometer motion blocks tracking");
}

void TestClampAndBadDt() {
  imu::GyroBiasEstimator est;
  unsigned seed = 7;
  const float zero[3] = {0, 0, 0};
  const float huge[3] = {0.04f, 0, 0};
  Run(&est, 1.1f, zero, huge, 9.8f, &seed);
  Check(est.bias()[0] <= 0.05f, "bias clamped");
  const float g[3] = {1, 1, 1}, a[3] = {0, 0, 9.8f};
  const float before = est.bias()[0];
  est.Update(g, a, 0.0f);
  est.Update(g, a, -1.0f);
  est.Update(g, a, NAN);
  est.Update(g, a, 0.5f);
  CheckNear(est.bias()[0], before, 1e-9, "zero, negative, NaN and long dt ignored");
}

}  // namespace

int main() {
  TestStartupCalibration();
  TestMotionRestartsStartup();
  TestTimeoutThenTracking();
  TestTemperatureDriftTracked();
  TestSlowTurnNotAbsorbed();
  TestShakeBlocksTracking();
  TestClampAndBadDt();
  if (failures != 0) {
    std::printf("%d check(s) failed\n", failures);
    return EXIT_FAILURE;
  }
  std::printf("gyro_bias: all checks passed\n");
  return 0;
}
