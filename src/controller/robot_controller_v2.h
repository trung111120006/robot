// #ifndef ROBOT_CONTROLLER_V2_H
// #define ROBOT_CONTROLLER_V2_H

// class Motor;
// class Ultrasonic;
// class Encoder;

// // Gọi 1 lần trong setup() để gán hardware pointer cho module v2
// void initRobotV2(Motor* motor, Ultrasonic* ultrasonic, Encoder* encoder);

// // Lùi xe theo khoảng cách (cm), đo bằng encoder, có timeout an toàn.
// // speed = 0 → dùng MOTOR_BACK_SPEED mặc định.
// // ⚠ Hàm BLOCKING (while loop nội bộ) – chỉ gọi trong auto_demo() hoặc lệnh test riêng.
// void backward(float distanceCm, int speed = 0);

// // Quay tại chỗ theo góc (độ), đo bằng encoder.
// // direction: -1 = trái, +1 = phải.  speed = 0 → dùng MOTOR_TURN_SPEED.
// // ⚠ Hàm BLOCKING.
// void turnByAngle(int direction, float angleDegrees, int speed = 0);

// // Chạy demo tự hành 20 phút, xử lý mọi trường hợp cảm biến,
// // PID giữ thẳng theo encoder (velocity error / "encoder last").
// // ⚠ Hàm BLOCKING trong suốt 20 phút – gọi 1 lần khi nhận lệnh {"cmd":"auto_demo"}.
// void auto_demo();

// #endif // ROBOT_CONTROLLER_V2_H