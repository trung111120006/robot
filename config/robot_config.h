#ifndef ROBOT_CONFIG_H
#define ROBOT_CONFIG_H

#include <Arduino.h>

// ======================================================
// WIFI
// ======================================================
#define WIFI_SSID     "HUNG"
#define WIFI_PASSWORD "Le@12345"

// ======================================================
// WEBSOCKET
// ======================================================
#define WEBSOCKET_PORT 81

// ======================================================
// MOTOR PWM
// ======================================================
#define PWM_FREQUENCY   1000
#define PWM_RESOLUTION  8       // 0–255

#define MOTOR_DEFAULT_SPEED  64
#define MOTOR_TURN_SPEED     55
#define MOTOR_SLOW_SPEED     45
#define MOTOR_BACK_SPEED     55
#define MOTOR_MAX_SPEED      75
#define MOTOR_MIN_SPEED      32  // dưới này motor không thể quay

#define LEFT_MOTOR_CHANNEL   0
#define RIGHT_MOTOR_CHANNEL  1

// ======================================================
// PID – BÁM THẲNG (differential encoder)
//
// Cách tune từng bước:
//   Bước 1: KI=0, KD=0, tăng KP từ 0 → 3 đến khi robot bám tương đối thẳng.
//   Bước 2: Nếu robot lắc (dao động): tăng KD (1.0 → 2.0).
//   Bước 3: Nếu vẫn lệch đều một hướng sau 5m: bật KI nhỏ (0.02 → 0.05).
//   ⚠  PID_MAX_CORRECTION giới hạn mức điều chỉnh PWM tối đa.
// ======================================================
#define PID_KP              2.0f
#define PID_KI              0.0f    // bắt đầu = 0, tune sau
#define PID_KD              0.0f
#define PID_MAX_CORRECTION  18      // đơn vị PWM
#define PID_INTEGRAL_MAX    60.0f   // chống integral windup

// ======================================================
// ENCODER
// ======================================================
#define ENCODER_PPR             20
#define ENCODER_INTERRUPT_MODE  FALLING

// ======================================================
// ROBOT GEOMETRY
// ======================================================
#define WHEEL_DIAMETER  0.065f  // mét
#define WHEEL_BASE      0.15f   // mét (khoảng cách tâm 2 bánh)

// ======================================================
// ULTRASONIC
// ======================================================
#define MAX_DISTANCE_CM              200
#define ULTRASONIC_TIMEOUT_US        25000
#define ULTRASONIC_READ_INTERVAL_MS  30

// ======================================================
// TELEMETRY
// ======================================================
#define TELEMETRY_INTERVAL_MS  300   // gửi nhanh hơn để debug PID

// ======================================================
// NGƯỠNG VẬT CẢN
//
//   OBSTACLE_SLOW_CM ─── bắt đầu giảm tốc
//   OBSTACLE_STOP_CM ─── dừng hẳn, xử lý tránh
//   SIDE_CLEAR_CM    ─── cạnh đủ thoáng để được phép quay hướng đó
//   SIDE_WARN_CM     ─── cạnh quá sát, nudge sang hướng ngược
// ======================================================
#define OBSTACLE_STOP_CM   15.0f
#define OBSTACLE_SLOW_CM   28.0f
#define SIDE_CLEAR_CM      15.0f
#define SIDE_WARN_CM        8.0f

// ======================================================
// LÙI – BACKING
//
//   BACK_DISTANCE_CM : lùi tiêu chuẩn (trước khi re 90°)
//   BACK_EXTRA_CM    : lùi xa hơn khi cả 2 bên đều chật
//   BACK_TIMEOUT_MS  : giới hạn thời gian lùi tối đa (an toàn)
// ======================================================
#define BACK_DISTANCE_CM   20.0f
#define BACK_EXTRA_CM      30.0f
#define BACK_TIMEOUT_MS    5000

// ======================================================
// TURNING
//
//   TURN_TICK_CALIBRATION: điều chỉnh nếu quay sai góc:
//     - Robot quay thiếu goc  → tăng (1.0 → 1.1 → 1.2)
//     - Robot quay thừa góc   → giảm (1.0 → 0.9 → 0.8)
// ======================================================
#define DEFAULT_TURN_DEGREES    90.0f
#define AUTO_TURN_DEGREES       90.0f
#define UTURN_DEGREES          180.0f
#define TURN_TICK_CALIBRATION    1.0f
#define MIN_TURN_TICKS           2

// ======================================================
// AUTO – VÒNG LẶP QUYẾT ĐỊNH
// ======================================================
#define AUTO_DECISION_INTERVAL_MS  20

// ======================================================
// STUCK DETECTION
//
//   Mỗi STUCK_CHECK_INTERVAL_MS kiểm tra encoder.
//   Nếu tổng tick di chuyển < STUCK_MIN_TICKS liên tiếp
//   STUCK_MAX_COUNT lần → coi là bị kẹt → escape maneuver.
// ======================================================
#define STUCK_CHECK_INTERVAL_MS  2000
#define STUCK_MIN_TICKS          3
#define STUCK_MAX_COUNT          2

#endif // ROBOT_CONFIG_H