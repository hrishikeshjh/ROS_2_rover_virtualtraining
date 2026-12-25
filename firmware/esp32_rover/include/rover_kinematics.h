#pragma once

// Pure C++ differential-drive math shared by the ESP32 firmware and host unit tests.
// No Arduino or micro-ROS dependencies: compile with any C++17 host compiler.

#include <math.h>

#include "rover_config.h"

namespace rover_kin {

constexpr float kPi = 3.14159265358979323846f;

struct WheelSpeeds {
  float left_rad_s;
  float right_rad_s;
};

struct Twist2D {
  float linear_m_s;
  float angular_rad_s;
};

struct Pose2D {
  float x;
  float y;
  float yaw;
};

struct OdometryUpdate {
  Pose2D pose;
  float left_pos_rad;
  float right_pos_rad;
  float left_vel_rad_s;
  float right_vel_rad_s;
  float linear_m_s;
  float angular_rad_s;
};

inline float clampf(float value, float lo, float hi) {
  return value < lo ? lo : (value > hi ? hi : value);
}

inline float wrap_angle(float angle) {
  return atan2f(sinf(angle), cosf(angle));
}

/** Convert body twist into left/right wheel angular velocities (rad/s). */
inline WheelSpeeds twist_to_wheels(
    float linear_m_s,
    float angular_rad_s,
    float wheel_separation_m = WHEEL_SEPARATION_M,
    float wheel_radius_m = WHEEL_RADIUS_M) {
  const float half = 0.5f * angular_rad_s * wheel_separation_m;
  return {
      (linear_m_s - half) / wheel_radius_m,
      (linear_m_s + half) / wheel_radius_m,
  };
}

/** Convert left/right wheel angular velocities into body twist. */
inline Twist2D wheels_to_twist(
    float left_rad_s,
    float right_rad_s,
    float wheel_separation_m = WHEEL_SEPARATION_M,
    float wheel_radius_m = WHEEL_RADIUS_M) {
  const float vl = left_rad_s * wheel_radius_m;
  const float vr = right_rad_s * wheel_radius_m;
  return {
      0.5f * (vl + vr),
      (vr - vl) / wheel_separation_m,
  };
}

/** Magnitude-only PWM duty in [0, 1] for a wheel angular velocity. */
inline float motor_duty(float wheel_rad_s, float max_rad_s = 10.0f) {
  if (max_rad_s <= 0.0f) {
    return 0.0f;
  }
  return clampf(fabsf(wheel_rad_s) / max_rad_s, 0.0f, 1.0f);
}

/** True when the last /cmd_vel is within the watchdog window (fresh). */
inline bool cmd_is_fresh(unsigned long now_ms, unsigned long last_cmd_ms, unsigned long timeout_ms) {
  return (now_ms - last_cmd_ms) <= timeout_ms;
}

/** 3S pack state-of-charge fraction in [0, 1] from measured pack voltage. */
inline float battery_soc(float pack_v, float full_v = BATTERY_FULL_V, float empty_v = BATTERY_EMPTY_V) {
  if (full_v <= empty_v) {
    return 0.0f;
  }
  return clampf((pack_v - empty_v) / (full_v - empty_v), 0.0f, 1.0f);
}

/**
 * Integrate encoder tick deltas into pose + wheel joint state (midpoint/arc integration).
 * Velocities are zeroed when dt_s is not positive to avoid NaNs.
 */
inline OdometryUpdate apply_tick_deltas(
    const Pose2D& prev_pose,
    float prev_left_pos_rad,
    float prev_right_pos_rad,
    long d_left_ticks,
    long d_right_ticks,
    float dt_s,
    float ticks_per_rev = ENCODER_TICKS_PER_REV,
    float wheel_radius_m = WHEEL_RADIUS_M,
    float wheel_separation_m = WHEEL_SEPARATION_M) {
  const float rad_per_tick = (2.0f * kPi) / ticks_per_rev;
  const float dl_rad = static_cast<float>(d_left_ticks) * rad_per_tick;
  const float dr_rad = static_cast<float>(d_right_ticks) * rad_per_tick;

  const float dl_m = dl_rad * wheel_radius_m;
  const float dr_m = dr_rad * wheel_radius_m;
  const float ds = 0.5f * (dl_m + dr_m);
  const float dyaw = (dr_m - dl_m) / wheel_separation_m;

  OdometryUpdate out{};
  out.left_pos_rad = prev_left_pos_rad + dl_rad;
  out.right_pos_rad = prev_right_pos_rad + dr_rad;
  out.pose.x = prev_pose.x + ds * cosf(prev_pose.yaw + 0.5f * dyaw);
  out.pose.y = prev_pose.y + ds * sinf(prev_pose.yaw + 0.5f * dyaw);
  out.pose.yaw = wrap_angle(prev_pose.yaw + dyaw);

  if (dt_s > 0.0f) {
    out.left_vel_rad_s = dl_rad / dt_s;
    out.right_vel_rad_s = dr_rad / dt_s;
    out.linear_m_s = ds / dt_s;
    out.angular_rad_s = dyaw / dt_s;
  } else {
    out.left_vel_rad_s = 0.0f;
    out.right_vel_rad_s = 0.0f;
    out.linear_m_s = 0.0f;
    out.angular_rad_s = 0.0f;
  }
  return out;
}

}  // namespace rover_kin
