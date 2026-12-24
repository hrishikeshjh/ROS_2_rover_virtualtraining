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
  const float max_rad_s = 10.0f;
  const float duty = constrain(fabsf(wheel_rad_s) / max_rad_s, 0.0f, 1.0f);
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

  const float ticks_to_rad = (2.0f * static_cast<float>(M_PI)) / ENCODER_TICKS_PER_REV;
  const float dl_rad = static_cast<float>(lt - prev_left_ticks) * ticks_to_rad;
  const float dr_rad = static_cast<float>(rt - prev_right_ticks) * ticks_to_rad;
  prev_left_ticks = lt;
  prev_right_ticks = rt;

  left_pos_rad += dl_rad;
  right_pos_rad += dr_rad;

  const float dl_m = dl_rad * WHEEL_RADIUS_M;
  const float dr_m = dr_rad * WHEEL_RADIUS_M;
  const float ds = 0.5f * (dl_m + dr_m);
  const float dyaw = (dr_m - dl_m) / WHEEL_SEPARATION_M;

  pose_x += ds * cosf(pose_yaw + 0.5f * dyaw);
  pose_y += ds * sinf(pose_yaw + 0.5f * dyaw);
  pose_yaw = atan2f(sinf(pose_yaw + dyaw), cosf(pose_yaw + dyaw));

  msg_odom.pose.pose.position.x = pose_x;
  msg_odom.pose.pose.position.y = pose_y;
  msg_odom.pose.pose.orientation.z = sinf(0.5f * pose_yaw);
  msg_odom.pose.pose.orientation.w = cosf(0.5f * pose_yaw);
  msg_odom.twist.twist.linear.x = ds / dt;
  msg_odom.twist.twist.angular.z = dyaw / dt;
  (void)rcl_publish(&pub_odom, &msg_odom, nullptr);

  // Replace with MPU6050/BNO055 I2C driver values on real hardware
  msg_imu.angular_velocity.z = dyaw / dt;
  msg_imu.linear_acceleration.z = 9.81;
  (void)rcl_publish(&pub_imu, &msg_imu, nullptr);

  double pos_buf[2] = {left_pos_rad, right_pos_rad};
  double vel_buf[2] = {dl_rad / dt, dr_rad / dt};
  msg_joints.position.data = pos_buf;
  msg_joints.position.size = 2;
  msg_joints.velocity.data = vel_buf;
  msg_joints.velocity.size = 2;
  (void)rcl_publish(&pub_joints, &msg_joints, nullptr);
}

void publish_battery() {
  const float adc_v = (static_cast<float>(analogRead(PIN_BATTERY_ADC)) / 4095.0f) * 3.3f;
  const float pack_v = adc_v * BATTERY_DIVIDER_SCALE;
  const float soc = constrain((pack_v - BATTERY_EMPTY_V) / (BATTERY_FULL_V - BATTERY_EMPTY_V), 0.0f, 1.0f);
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

  if (now - last_cmd_ms > CMD_TIMEOUT_MS) {
    target_v = 0.0f;
    target_w = 0.0f;
  }

  const float wl = (target_v - 0.5f * target_w * WHEEL_SEPARATION_M) / WHEEL_RADIUS_M;
  const float wr = (target_v + 0.5f * target_w * WHEEL_SEPARATION_M) / WHEEL_RADIUS_M;
  apply_motor_command(PIN_LEFT_PWM, PIN_LEFT_DIR, wl);
  apply_motor_command(PIN_RIGHT_PWM, PIN_RIGHT_DIR, wr);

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
