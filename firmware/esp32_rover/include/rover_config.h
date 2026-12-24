#pragma once

// Physical rover geometry — must match src/rover_description/urdf/rover_core.xacro
constexpr float WHEEL_RADIUS_M = 0.06f;
constexpr float WHEEL_SEPARATION_M = 0.34f;
constexpr float ENCODER_TICKS_PER_REV = 1440.0f;

// Safety watchdog: stop motors if /cmd_vel stalls longer than CMD_TIMEOUT_MS
constexpr unsigned long CMD_TIMEOUT_MS = 500UL;
constexpr unsigned long ODOM_PERIOD_MS = 20UL;     // 50 Hz
constexpr unsigned long BATTERY_PERIOD_MS = 1000UL; // 1 Hz

// Motor driver & quadrature encoder GPIO pin mapping (adjust for your PCB)
constexpr int PIN_LEFT_PWM = 25;
constexpr int PIN_LEFT_DIR = 26;
constexpr int PIN_RIGHT_PWM = 27;
constexpr int PIN_RIGHT_DIR = 14;
constexpr int PIN_LEFT_ENC_A = 32;
constexpr int PIN_LEFT_ENC_B = 33;
constexpr int PIN_RIGHT_ENC_A = 34;
constexpr int PIN_RIGHT_ENC_B = 35;

// 3S Li-ion pack monitoring ADC pin (voltage divider scaled to <= 3.3 V)
constexpr int PIN_BATTERY_ADC = 36;
constexpr float BATTERY_DIVIDER_SCALE = 5.0f;
constexpr float BATTERY_FULL_V = 12.6f;
constexpr float BATTERY_EMPTY_V = 9.6f;
constexpr float BATTERY_CAPACITY_AH = 2.0f;

// Simple discrete velocity PID gains (tune on real robot)
constexpr float PID_KP = 1.4f;
constexpr float PID_KI = 0.25f;
constexpr float PID_KD = 0.02f;
