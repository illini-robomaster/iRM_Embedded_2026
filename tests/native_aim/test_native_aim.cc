/*
 * Host test for shared/libraries/native_aim_can_protocol.h: the 0x100 / 0x101 / 0xFF
 * frames shared with the vision repository's native auto-aim (io::CBoard).
 *
 * The host side is transcribed from iRM-Vision-2026 io/cboard.cpp (decode of 0x100 and
 * 0x101, encode of 0xFF) so that a mismatch in byte order, scale or axis convention
 * fails here instead of on the robot.
 *
 *   cmake -S tests/native_aim -B /tmp/irm-native-aim-tests
 *   cmake --build /tmp/irm-native-aim-tests
 *   (cd /tmp/irm-native-aim-tests && ctest --output-on-failure)
 *
 * or g++ -std=c++17 -Wall -Wextra -Werror -Ishared/libraries \
 *        tests/native_aim/test_native_aim.cc -o /tmp/test_native_aim && /tmp/test_native_aim
 */

#include <cmath>
#include <cstdint>
#include <cstdio>

#include "native_aim_can_protocol.h"

namespace na = communication::native_aim;

namespace {

int failures = 0;

void Check(bool ok, const char* what, double a = 0.0, double b = 0.0) {
  if (!ok) {
    ++failures;
    std::printf("FAIL: %s (%.6f vs %.6f)\n", what, a, b);
  }
}

void CheckNear(double a, double b, double tol, const char* what) { Check(std::fabs(a - b) <= tol, what, a, b); }

// --- Host side, as in io/cboard.cpp ---------------------------------------------

struct HostQuat {
  double w, x, y, z;
};

HostQuat HostDecodeQuaternion(const uint8_t d[8]) {
  HostQuat q;
  q.x = (int16_t)(d[0] << 8 | d[1]) / 1e4;
  q.y = (int16_t)(d[2] << 8 | d[3]) / 1e4;
  q.z = (int16_t)(d[4] << 8 | d[5]) / 1e4;
  q.w = (int16_t)(d[6] << 8 | d[7]) / 1e4;
  return q;
}

double HostDecodeBulletSpeed(const uint8_t d[8], int* mode) {
  *mode = d[2];
  return (int16_t)(d[0] << 8 | d[1]) / 1e2;
}

void HostEncodeCommand(bool control, bool shoot, double yaw, double pitch, double distance,
                       uint8_t d[8]) {
  d[0] = control ? 1 : 0;
  d[1] = shoot ? 1 : 0;
  d[2] = (int16_t)(yaw * 1e4) >> 8;
  d[3] = (int16_t)(yaw * 1e4);
  d[4] = (int16_t)(pitch * 1e4) >> 8;
  d[5] = (int16_t)(pitch * 1e4);
  d[6] = (int16_t)(distance * 1e4) >> 8;
  d[7] = (int16_t)(distance * 1e4);
}

// Rotates the gimbal's x axis (the barrel) into the world frame.
void Forward(const HostQuat& q, double f[3]) {
  const double n = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
  const double w = q.w / n, x = q.x / n, y = q.y / n, z = q.z / n;
  f[0] = 1 - 2 * (y * y + z * z);
  f[1] = 2 * (x * y + w * z);
  f[2] = 2 * (x * z - w * y);
}

// --- Tests -----------------------------------------------------------------------

void TestIdentity() {
  uint8_t d[8];
  na::EncodeGimbalQuaternion(d, 0.0f, 0.0f);
  const uint8_t expected[8] = {0, 0, 0, 0, 0, 0, 0x27, 0x10};
  for (int i = 0; i < 8; ++i) Check(d[i] == expected[i], "identity bytes", d[i], expected[i]);
}

void TestQuaternionAxes() {
  // Sweep the gimbal's whole range: the barrel direction decoded by the host must be
  // yaw left-positive about z and pitch down-positive.
  for (float yaw = -3.1f; yaw <= 3.1f; yaw += 0.1f) {
    for (float pitch = -0.8f; pitch <= 0.3f; pitch += 0.05f) {
      uint8_t d[8];
      na::EncodeGimbalQuaternion(d, yaw, pitch);
      const HostQuat q = HostDecodeQuaternion(d);
      const double norm = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
      Check(std::fabs(norm - 1.0) <= 0.01, "norm within host rejection limit", norm, 1.0);
      double f[3];
      Forward(q, f);
      CheckNear(f[0], std::cos(pitch) * std::cos(yaw), 5e-4, "forward x");
      CheckNear(f[1], std::cos(pitch) * std::sin(yaw), 5e-4, "forward y");
      CheckNear(f[2], -std::sin(pitch), 5e-4, "forward z");
    }
  }
  uint8_t d[8];
  double f[3];
  na::EncodeGimbalQuaternion(d, 0.5f, 0.0f);
  Forward(HostDecodeQuaternion(d), f);
  Check(f[1] > 0.4, "positive yaw turns left", f[1], 0.4);
  na::EncodeGimbalQuaternion(d, 0.0f, -0.3f);
  Forward(HostDecodeQuaternion(d), f);
  Check(f[2] > 0.25, "negative pitch points up", f[2], 0.25);
}

void TestBulletSpeed() {
  uint8_t d[8];
  int mode = -1;
  na::EncodeBulletSpeed(d, 23.47f, na::Mode::AUTO_AIM);
  CheckNear(HostDecodeBulletSpeed(d, &mode), 23.47, 1e-9, "bullet speed");
  Check(mode == 1, "auto_aim mode byte", mode, 1);
  na::EncodeBulletSpeed(d, 0.0f, na::Mode::IDLE);
  CheckNear(HostDecodeBulletSpeed(d, &mode), 0.0, 1e-9, "zero speed");
  Check(mode == 0, "idle mode byte", mode, 0);
}

void TestAbsoluteCommand() {
  const double cases[][3] = {{0.0, 0.0, 0.0},     {1.2345, -0.4321, 2.5},
                             {-3.1, 0.2, 0.5},    {3.1, -0.75, 3.0},
                             {-0.0001, 0.0001, 0.1}};
  for (const auto& c : cases) {
    uint8_t d[8];
    HostEncodeCommand(true, false, c[0], c[1], c[2], d);
    const na::AbsoluteCommand cmd = na::DecodeAbsoluteCommand(d);
    Check(cmd.control && !cmd.shoot, "control/shoot flags");
    // The host truncates toward zero, so allow one step.
    CheckNear(cmd.yaw, c[0], 1.01e-4, "yaw");
    CheckNear(cmd.pitch, c[1], 1.01e-4, "pitch");
    CheckNear(cmd.horizon_distance, c[2], 1.01e-4, "distance");
  }
  uint8_t d[8];
  HostEncodeCommand(false, true, 0.5, 0.5, 1.0, d);
  const na::AbsoluteCommand cmd = na::DecodeAbsoluteCommand(d);
  Check(!cmd.control && cmd.shoot, "control off, shoot on");
}

void TestQuantize() {
  Check(na::QuantizeScaled(5.0f, 1e4f) == 32767, "saturate high");
  Check(na::QuantizeScaled(-5.0f, 1e4f) == -32768, "saturate low");
  Check(na::QuantizeScaled(NAN, 1e4f) == 0, "NaN to zero");
  Check(na::QuantizeScaled(0.00005f, 1e4f) == 1, "round to nearest");
}

}  // namespace

int main() {
  TestIdentity();
  TestQuaternionAxes();
  TestBulletSpeed();
  TestAbsoluteCommand();
  TestQuantize();
  if (failures != 0) {
    std::printf("%d check(s) failed\n", failures);
    return 1;
  }
  std::printf("native_aim: all checks passed\n");
  return 0;
}
