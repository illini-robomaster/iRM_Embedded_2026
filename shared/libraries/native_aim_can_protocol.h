#pragma once

// CAN frames of the vision repository's native auto-aim path (io::CBoard in
// iRM-Vision-2026, documentation/cboard_requirements.md):
//
//   0x100  board -> vision  gimbal attitude quaternion, continuous stream
//   0x101  board -> vision  bullet speed and mode
//   0x0FF  vision -> board  absolute yaw/pitch command
//
// Frames: x forward, y left, z up. Yaw turns about z (left positive); pitch turns
// about the gimbal's y axis, so a positive pitch points the barrel DOWN (the host's
// Aimer sends "pitch up is negative"). The quaternion rotates gimbal -> world, which
// makes R_gimbal2imubody the identity in the vision config.
//
// Pure functions, no HAL: tests/native_aim/test_native_aim.cc runs them on the host.

#include <cmath>
#include <cstdint>

namespace communication {
namespace native_aim {

constexpr uint16_t QUATERNION_CAN_ID = 0x100;    // Embedded -> Vision
constexpr uint16_t BULLET_SPEED_CAN_ID = 0x101;  // Embedded -> Vision
constexpr uint16_t ABSOLUTE_CMD_CAN_ID = 0x0FF;  // Vision -> Embedded
constexpr uint8_t CAN_DLC = 8;

// io::Mode on the host.
enum class Mode : uint8_t {
  IDLE = 0,
  AUTO_AIM = 1,
};

struct AbsoluteCommand {
  bool control;
  bool shoot;
  float yaw;               // rad, world frame, left positive
  float pitch;             // rad, world frame, DOWN positive
  float horizon_distance;  // m
};

// Rounds to the nearest step and saturates instead of wrapping.
inline int16_t QuantizeScaled(float value, float scale) {
  if (!std::isfinite(value)) return 0;
  const float scaled = std::round(value * scale);
  if (scaled > 32767.0f) return 32767;
  if (scaled < -32768.0f) return -32768;
  return static_cast<int16_t>(scaled);
}

inline void PutInt16BE(uint8_t out[2], int16_t value) {
  out[0] = static_cast<uint8_t>((static_cast<uint16_t>(value) >> 8) & 0xFF);
  out[1] = static_cast<uint8_t>(static_cast<uint16_t>(value) & 0xFF);
}

inline int16_t GetInt16BE(const uint8_t in[2]) {
  return static_cast<int16_t>((static_cast<uint16_t>(in[0]) << 8) | in[1]);
}

// Gimbal attitude q = Rz(yaw) * Ry(pitch), sent as x, y, z, w (int16 BE, 1e-4).
// Roll and the chassis tilt are not included: the IMU sits on the chassis, and this
// first version assumes level ground.
inline void EncodeGimbalQuaternion(uint8_t out[CAN_DLC], float yaw, float pitch) {
  const float cy = std::cos(0.5f * yaw);
  const float sy = std::sin(0.5f * yaw);
  const float cp = std::cos(0.5f * pitch);
  const float sp = std::sin(0.5f * pitch);
  const float w = cy * cp;
  const float x = -sy * sp;
  const float y = cy * sp;
  const float z = sy * cp;
  PutInt16BE(&out[0], QuantizeScaled(x, 1e4f));
  PutInt16BE(&out[2], QuantizeScaled(y, 1e4f));
  PutInt16BE(&out[4], QuantizeScaled(z, 1e4f));
  PutInt16BE(&out[6], QuantizeScaled(w, 1e4f));
}

// [speed * 100 (int16 BE), mode, shoot_mode = 0, ft_angle = 0 (int16 BE), 0, 0]
inline void EncodeBulletSpeed(uint8_t out[CAN_DLC], float bullet_speed_mps, Mode mode) {
  PutInt16BE(&out[0], QuantizeScaled(bullet_speed_mps, 100.0f));
  out[2] = static_cast<uint8_t>(mode);
  out[3] = 0;
  out[4] = 0;
  out[5] = 0;
  out[6] = 0;
  out[7] = 0;
}

// [control, shoot, yaw (int16 BE, 1e-4 rad), pitch (int16 BE, 1e-4 rad),
//  horizon_distance (int16 BE, 1e-4 m)]
inline AbsoluteCommand DecodeAbsoluteCommand(const uint8_t in[CAN_DLC]) {
  AbsoluteCommand command;
  command.control = in[0] != 0;
  command.shoot = in[1] != 0;
  command.yaw = GetInt16BE(&in[2]) * 1e-4f;
  command.pitch = GetInt16BE(&in[4]) * 1e-4f;
  command.horizon_distance = GetInt16BE(&in[6]) * 1e-4f;
  return command;
}

}  // namespace native_aim
}  // namespace communication
