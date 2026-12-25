// micro-ROS ESP32 firmware scaffold for ros2_rover_virtualtraining.
// Topic contract (1:1 parity with rover_gazebo):
//   SUB: /cmd_vel       (geometry_msgs/msg/Twist)
//   PUB: /odom          (nav_msgs/msg/Odometry, 50 Hz)
//   PUB: /imu           (sensor_msgs/msg/Imu, 50 Hz)
//   PUB: /joint_states  (sensor_msgs/msg/JointState, 50 Hz)
//   PUB: /battery_state (sensor_msgs/msg/BatteryState, 1 Hz)

#include <Arduino.h>
#include <math.h>
#include <micro_ros_platformio.h>
#include <rcl/rcl.h>
#include <rclc/executor.h>
#include <rclc/rclc.h>
#include <geometry_msgs/msg/twist.h>
#include <nav_msgs/msg/odometry.h>
#include <sensor_msgs/msg/battery_state.h>
#include <sensor_msgs/msg/imu.h>
#include <sensor_msgs/msg/joint_state.h>

#include "rover_config.h"
#include "rover_kinematics.h"

namespace {
rcl_allocator_t allocator;
rclc_support_t support;
rcl_node_t node;
rclc_executor_t executor;

rcl_subscription_t sub_cmd_vel;
rcl_publisher_t pub_odom;
rcl_publisher_t pub_imu;
rcl_publisher_t pub_joints;
rcl_publisher_t pub_battery;

geometry_msgs__msg__Twist msg_cmd_vel;
nav_msgs__msg__Odometry msg_odom;
sensor_msgs__msg__Imu msg_imu;
sensor_msgs__msg__JointState msg_joints;
sensor_msgs__msg__BatteryState msg_battery;

volatile long left_ticks = 0;
volatile long right_ticks = 0;
long prev_left_ticks = 0;
long prev_right_ticks = 0;

float target_v = 0.0f;
float target_w = 0.0f;
unsigned long last_cmd_ms = 0;
unsigned long last_odom_ms = 0;
unsigned long last_bat_ms = 0;

float pose_x = 0.0f;
float pose_y = 0.0f;
float pose_yaw = 0.0f;
float left_pos_rad = 0.0f;
float right_pos_rad = 0.0f;

void IRAM_ATTR isr_left_enc() {
  left_ticks += (digitalRead(PIN_LEFT_ENC_B) == HIGH) ? 1 : -1;
}

void IRAM_ATTR isr_right_enc() {
  right_ticks += (digitalRead(PIN_RIGHT_ENC_B) == HIGH) ? 1 : -1;
}

void apply_motor_command(int pwm_pin, int dir_pin, float wheel_rad_s) {
  const float duty = rover_kin::motor_duty(wheel_rad_s);
  digitalWrite(dir_pin, wheel_rad_s >= 0.0f ? HIGH : LOW);
  analogWrite(pwm_pin, static_cast<int>(duty * 255.0f));
}

void cmd_vel_callback(const void *msgin) {
  const auto *msg = static_cast<const geometry_msgs__msg__Twist *>(msgin);
  target_v = static_cast<float>(msg->linear.x);
  target_w = static_cast<float>(msg->angular.z);
  last_cmd_ms = millis();
}

void publish_odometry_and_joints(float dt) {
  noInterrupts();
  const long lt = left_ticks;
  const long rt = right_ticks;
  interrupts();

  const long d_left = lt - prev_left_ticks;
  const long d_right = rt - prev_right_ticks;
  prev_left_ticks = lt;
  prev_right_ticks = rt;

  const rover_kin::Pose2D prev_pose = {pose_x, pose_y, pose_yaw};
  const rover_kin::OdometryUpdate upd = rover_kin::apply_tick_deltas(
      prev_pose, left_pos_rad, right_pos_rad, d_left, d_right, dt);
  pose_x = upd.pose.x;
  pose_y = upd.pose.y;
  pose_yaw = upd.pose.yaw;
  left_pos_rad = upd.left_pos_rad;
  right_pos_rad = upd.right_pos_rad;

  msg_odom.pose.pose.position.x = pose_x;
  msg_odom.pose.pose.position.y = pose_y;
  msg_odom.pose.pose.orientation.z = sinf(0.5f * pose_yaw);
  msg_odom.pose.pose.orientation.w = cosf(0.5f * pose_yaw);
  msg_odom.twist.twist.linear.x = upd.linear_m_s;
  msg_odom.twist.twist.angular.z = upd.angular_rad_s;
  (void)rcl_publish(&pub_odom, &msg_odom, nullptr);

  // Replace with MPU6050/BNO055 I2C driver values on real hardware
  msg_imu.angular_velocity.z = upd.angular_rad_s;
  msg_imu.linear_acceleration.z = 9.81;
  (void)rcl_publish(&pub_imu, &msg_imu, nullptr);

  double pos_buf[2] = {left_pos_rad, right_pos_rad};
  double vel_buf[2] = {upd.left_vel_rad_s, upd.right_vel_rad_s};
  msg_joints.position.data = pos_buf;
  msg_joints.position.size = 2;
  msg_joints.velocity.data = vel_buf;
  msg_joints.velocity.size = 2;
  (void)rcl_publish(&pub_joints, &msg_joints, nullptr);
}

void publish_battery() {
  const float adc_v = (static_cast<float>(analogRead(PIN_BATTERY_ADC)) / 4095.0f) * 3.3f;
  const float pack_v = adc_v * BATTERY_DIVIDER_SCALE;
  const float soc = rover_kin::battery_soc(pack_v, BATTERY_FULL_V, BATTERY_EMPTY_V);
  msg_battery.voltage = pack_v;
  msg_battery.capacity = BATTERY_CAPACITY_AH;
  msg_battery.charge = soc * BATTERY_CAPACITY_AH;
  msg_battery.percentage = soc;
  (void)rcl_publish(&pub_battery, &msg_battery, nullptr);
}
}  // namespace

void setup() {
  Serial.begin(115200);
  set_microros_serial_transports(Serial);

  pinMode(PIN_LEFT_PWM, OUTPUT);
  pinMode(PIN_LEFT_DIR, OUTPUT);
  pinMode(PIN_RIGHT_PWM, OUTPUT);
  pinMode(PIN_RIGHT_DIR, OUTPUT);
  pinMode(PIN_LEFT_ENC_A, INPUT_PULLUP);
  pinMode(PIN_LEFT_ENC_B, INPUT_PULLUP);
  pinMode(PIN_RIGHT_ENC_A, INPUT_PULLUP);
  pinMode(PIN_RIGHT_ENC_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_LEFT_ENC_A), isr_left_enc, RISING);
  attachInterrupt(digitalPinToInterrupt(PIN_RIGHT_ENC_A), isr_right_enc, RISING);

  allocator = rcl_get_default_allocator();
  rclc_support_init(&support, 0, nullptr, &allocator);
  rclc_node_init_default(&node, "esp32_rover_base", "", &support);

  rclc_subscription_init_default(
      &sub_cmd_vel, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist), "/cmd_vel");
  rclc_publisher_init_default(
      &pub_odom, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry), "/odom");
  rclc_publisher_init_default(
      &pub_imu, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu), "/imu");
  rclc_publisher_init_default(
      &pub_joints, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, JointState), "/joint_states");
  rclc_publisher_init_default(
      &pub_battery, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, BatteryState), "/battery_state");

  rclc_executor_init(&executor, &support.context, 1, &allocator);
  rclc_executor_add_subscription(&executor, &sub_cmd_vel, &msg_cmd_vel, &cmd_vel_callback, ON_NEW_DATA);
}

void loop() {
  rclc_executor_spin_some(&executor, RCL_MS_TO_NS(5));
  const unsigned long now = millis();

  if (!rover_kin::cmd_is_fresh(now, last_cmd_ms, CMD_TIMEOUT_MS)) {
    target_v = 0.0f;
    target_w = 0.0f;
  }

  const rover_kin::WheelSpeeds speeds = rover_kin::twist_to_wheels(target_v, target_w);
  apply_motor_command(PIN_LEFT_PWM, PIN_LEFT_DIR, speeds.left_rad_s);
  apply_motor_command(PIN_RIGHT_PWM, PIN_RIGHT_DIR, speeds.right_rad_s);

  if (now - last_odom_ms >= ODOM_PERIOD_MS) {
    const float dt = max(1e-3f, static_cast<float>(now - last_odom_ms) * 1e-3f);
    last_odom_ms = now;
    publish_odometry_and_joints(dt);
  }

  if (now - last_bat_ms >= BATTERY_PERIOD_MS) {
    last_bat_ms = now;
    publish_battery();
  }
}
