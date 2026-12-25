// Host-side unit tests for the firmware's pure differential-drive math.
// Build: g++ -std=c++17 -Wall -Wextra -Werror -I include test/test_rover_kinematics.cpp -lm -o /tmp/test_rover_kinematics

#include <cassert>
#include <cmath>
#include <cstdio>

#include "rover_kinematics.h"

using namespace rover_kin;

static bool near(float a, float b, float tol = 1e-4f) {
  return std::fabs(a - b) <= tol;
}

static void test_twist_wheel_roundtrip() {
  const float v = 0.45f, w = 0.8f;
  const WheelSpeeds ws = twist_to_wheels(v, w);
  const Twist2D back = wheels_to_twist(ws.left_rad_s, ws.right_rad_s);
  assert(near(back.linear_m_s, v));
  assert(near(back.angular_rad_s, w));

  const WheelSpeeds straight = twist_to_wheels(0.3f, 0.0f);
  assert(near(straight.left_rad_s, straight.right_rad_s));
  assert(near(straight.left_rad_s, 0.3f / WHEEL_RADIUS_M));

  const WheelSpeeds spin = twist_to_wheels(0.0f, 1.0f);
  assert(spin.left_rad_s < 0.0f && spin.right_rad_s > 0.0f);
  assert(near(spin.left_rad_s, -spin.right_rad_s));
}

static void test_motor_duty_and_watchdog() {
  assert(near(motor_duty(0.0f), 0.0f));
  assert(near(motor_duty(5.0f), 0.5f));
  assert(near(motor_duty(-5.0f), 0.5f));
  assert(near(motor_duty(100.0f), 1.0f));
  assert(near(motor_duty(2.0f, 0.0f), 0.0f));

  assert(cmd_is_fresh(1000, 1000, CMD_TIMEOUT_MS));
  assert(cmd_is_fresh(1400, 1000, CMD_TIMEOUT_MS));
  assert(!cmd_is_fresh(1501, 1000, CMD_TIMEOUT_MS));
  // Unsigned millis rollover in the middle of a watchdog window
  assert(!cmd_is_fresh(100, 0xFFFFFF00UL, 500UL));
}

static void test_battery_soc() {
  assert(near(battery_soc(BATTERY_FULL_V), 1.0f));
  assert(near(battery_soc(BATTERY_EMPTY_V), 0.0f));
  assert(near(battery_soc(BATTERY_EMPTY_V - 1.0f), 0.0f));
  assert(near(battery_soc(BATTERY_FULL_V + 1.0f), 1.0f));
  assert(near(battery_soc(0.5f * (BATTERY_FULL_V + BATTERY_EMPTY_V)), 0.5f));
  assert(near(battery_soc(12.0f, 12.0f, 12.0f), 0.0f));
}

static void test_straight_line_kinematics() {
  // One full wheel revolution at 1440 ticks == 2*pi*radius metres.
  Pose2D p{0.0f, 0.0f, 0.0f};
  const auto upd = apply_tick_deltas(p, 0.0f, 0.0f, 1440, 1440, 1.0f);
  const float expected_m = 2.0f * kPi * WHEEL_RADIUS_M;
  assert(near(upd.pose.x, expected_m, 1e-3f));
  assert(near(upd.pose.y, 0.0f, 1e-5f));
  assert(near(upd.pose.yaw, 0.0f, 1e-5f));
  assert(near(upd.left_pos_rad, 2.0f * kPi, 1e-3f));
  assert(near(upd.right_pos_rad, 2.0f * kPi, 1e-3f));
  assert(near(upd.linear_m_s, expected_m, 1e-3f));
  assert(near(upd.angular_rad_s, 0.0f, 1e-5f));
}

static void test_in_place_rotation() {
  // Opposite equal wheel motion rotates in place with no translation.
  Pose2D p{1.0f, 2.0f, 0.0f};
  const float quarter_turn_rad = 0.5f * kPi;
  const float ticks_f = quarter_turn_rad / ((2.0f * kPi) / ENCODER_TICKS_PER_REV);
  const long ticks = static_cast<long>(ticks_f);
  const auto upd = apply_tick_deltas(p, 0.0f, 0.0f, -ticks, ticks, 0.5f);
  assert(near(upd.pose.x, 1.0f, 0.01f));
  assert(near(upd.pose.y, 2.0f, 0.01f));
  assert(near(upd.pose.yaw, 2.0f * quarter_turn_rad * (WHEEL_RADIUS_M / WHEEL_SEPARATION_M), 0.02f));
  assert(upd.left_vel_rad_s < 0.0f && upd.right_vel_rad_s > 0.0f);
}

static void test_arc_pose_and_yaw_wrap() {
  Pose2D p{0.0f, 0.0f, 0.0f};
  const auto right_turn = apply_tick_deltas(p, 0.0f, 0.0f, 300, 450, 0.2f);
  assert(right_turn.pose.x > 0.0f);
  assert(right_turn.pose.y > 0.0f);  // left slower than right -> counter-clockwise arc toward +y
  assert(right_turn.pose.yaw > 0.0f);
  assert(right_turn.angular_rad_s > 0.0f);

  // Wrapping past pi stays in [-pi, pi]
  Pose2D near_pi{0.0f, 0.0f, 3.10f};
  const auto wrap_upd = apply_tick_deltas(near_pi, 0.0f, 0.0f, 600, 900, 1.0f);
  assert(wrap_upd.pose.yaw >= -kPi && wrap_upd.pose.yaw <= kPi);

  // Invalid dt must produce finite zero velocities, no NaN
  const auto zero_dt = apply_tick_deltas(p, 0.0f, 0.0f, 100, 100, 0.0f);
  assert(near(zero_dt.linear_m_s, 0.0f));
  assert(near(zero_dt.angular_rad_s, 0.0f));
  assert(std::isfinite(zero_dt.pose.x) && std::isfinite(zero_dt.pose.y));
}

static void test_pose_accumulation_consistency() {
  // Two integrations of equal ticks == one integration of the summed ticks (straight line).
  Pose2D p{0.0f, 0.0f, 0.0f};
  const auto a = apply_tick_deltas(p, 0.0f, 0.0f, 100, 100, 0.1f);
  const auto b = apply_tick_deltas(a.pose, a.left_pos_rad, a.right_pos_rad, 100, 100, 0.1f);
  const auto one = apply_tick_deltas(p, 0.0f, 0.0f, 200, 200, 0.2f);
  assert(near(b.pose.x, one.pose.x, 1e-4f));
  assert(near(b.left_pos_rad, one.left_pos_rad, 1e-4f));
}

int main() {
  test_twist_wheel_roundtrip();
  test_motor_duty_and_watchdog();
  test_battery_soc();
  test_straight_line_kinematics();
  test_in_place_rotation();
  test_arc_pose_and_yaw_wrap();
  test_pose_accumulation_consistency();
  std::printf("rover_kinematics host tests: all passed\n");
  return 0;
}
