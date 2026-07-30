// #include "robot_controller_v2.h"

// #include <Arduino.h>
// #include "encoder/encoder.h"
// #include "motor/motor.h"
// #include "robot_config.h"
// #include "ultrasonic/ultrasonic.h"

// // =====================================================================
// //  robot_controller_v2.cpp
// //
// //  Mục tiêu:
// //   - auto_demo(): chạy 20 phút, xử lý TẤT CẢ trường hợp sensor
// //   - backward(distanceCm): lùi xe đo bằng encoder
// //   - turnByAngle(direction, angle): quay tại chỗ đo bằng encoder
// //   - PID CHỈ dùng encoder, theo kiểu "encoder last"
// //     (velocity error = delta tick kể từ lần update() trước,
// //      KHÔNG tích lũy từ lúc bắt đầu → không bị trôi/overflow sau thời gian dài)
// //
// //  ⚠  YÊU CẦU motor.cpp đã có:
// //      void Motor::driveRaw(int leftPWM, int rightPWM)
// //      {
// //          leftPWM  = constrain(leftPWM,  0, 255);
// //          rightPWM = constrain(rightPWM, 0, 255);
// //          ledcWrite(LEFT_MOTOR_CHANNEL,  leftPWM);
// //          ledcWrite(RIGHT_MOTOR_CHANNEL, rightPWM);
// //          // KHÔNG đổi DIR pin – forward()/backward() đã set hướng trước đó
// //      }
// // =====================================================================

// // ─────────────────────────────────────────────────────────────────────
// //  Hardware pointers – gán 1 lần qua initRobotV2()
// // ─────────────────────────────────────────────────────────────────────
// static Motor*      g_motor      = nullptr;
// static Ultrasonic* g_ultrasonic = nullptr;
// static Encoder*    g_encoder    = nullptr;

// void initRobotV2(Motor* motor, Ultrasonic* ultrasonic, Encoder* encoder)
// {
//     g_motor      = motor;
//     g_ultrasonic = ultrasonic;
//     g_encoder    = encoder;
// }

// // ─────────────────────────────────────────────────────────────────────
// //  Tiện ích nội bộ
// // ─────────────────────────────────────────────────────────────────────
// static long absLong(long v) { return v < 0 ? -v : v; }

// static float absF(float v) { return v < 0.0f ? -v : v; }

// static float clampF(float v, float lo, float hi)
// {
//     return v < lo ? lo : (v > hi ? hi : v);
// }

// // ─────────────────────────────────────────────────────────────────────
// //  THAM SỐ ĐIỀU HƯỚNG TRONG PHÒNG (tune riêng cho v2)
// //
// //  DIRECTION_EPS_CM     : nếu |left-right| < giá trị này → coi là "ngang nhau"
// //                         → ưu tiên đổi hướng so với lần quay trước
// //                         (chống đi vòng tròn lặp lại cùng 1 quỹ đạo)
// //
// //  TURN_RETRY_ANGLE     : sau khi quay AUTO_TURN_DEGREES, nếu front vẫn
// //                         còn bị chặn → quay thêm góc này (CÙNG hướng,
// //                         KHÔNG lùi lại) – tiết kiệm thời gian
// //  MAX_TURN_RETRIES     : số lần quay thêm tối đa trước khi bỏ qua
// //
// //  CASE_A_REPEAT_WINDOW_MS : nếu CASE A (vật cản gần) xảy ra lại trong
// //                         khoảng thời gian này → coi là đang loanh quanh
// //                         trong 1 khu vực nhỏ (pocket / góc phòng)
// //  POCKET_ESCAPE_COUNT  : số lần CASE A liên tiếp trong window trên
// //                         trước khi kích hoạt escape lớn
// //  CORNER_ESCAPE_ANGLE  : góc quay khi escape khỏi pocket (lớn hơn 90°)
// //
// //  EXPLORE_INTERVAL_MS  : nếu đi thẳng liên tục (không CASE A) quá lâu
// //                         → tự đổi hướng nhẹ để khám phá phòng rộng hơn
// //  EXPLORE_TURN_ANGLE   : góc đổi hướng khi "explore"
// // ─────────────────────────────────────────────────────────────────────
// #define DIRECTION_EPS_CM          5.0f
// #define TURN_RETRY_ANGLE         30.0f
// #define MAX_TURN_RETRIES            3
// #define CASE_A_REPEAT_WINDOW_MS  8000UL
// #define POCKET_ESCAPE_COUNT         3
// #define CORNER_ESCAPE_ANGLE     150.0f
// #define EXPLORE_INTERVAL_MS     45000UL
// #define EXPLORE_TURN_ANGLE       35.0f

// // ─────────────────────────────────────────────────────────────────────
// //  NavState – trạng thái điều hướng, sống xuyên suốt auto_demo()
// // ─────────────────────────────────────────────────────────────────────
// struct NavState
// {
//     int8_t        lastTurnDirection; // -1 = trái, +1 = phải, 0 = chưa quay
//     uint8_t       pocketCount;       // số lần CASE A liên tiếp trong "pocket window"
//     unsigned long lastCaseATime;     // mốc thời gian lần CASE A gần nhất
//     unsigned long lastExploreTime;   // mốc thời gian lần explore-turn gần nhất
// };

// // Nếu sensor đọc < 1.5cm (glitch phổ biến của HC-SR04) hoặc > MAX_DISTANCE_CM
// // → coi như "không có vật cản" (trả về MAX_DISTANCE_CM).
// // ⚠ Nếu sensor của bạn THỰC SỰ có thể đọc vật cản ở 0–1.5cm (rất sát),
// //   đổi dòng dưới để trả về OBSTACLE_STOP_CM/2 thay vì MAX_DISTANCE_CM.
// static float sanitizeDist(float d)
// {
//     return (d > 1.5f && d < (float)MAX_DISTANCE_CM) ? d : (float)MAX_DISTANCE_CM;
// }

// // ticks cần để đi được distanceCm (theo chu vi bánh xe)
// static long cmToTicks(float distanceCm)
// {
//     float ticks = (distanceCm / 100.0f) / (PI * WHEEL_DIAMETER) * (float)ENCODER_PPR;
//     return (long)(ticks + 0.5f);
// }

// // ticks mỗi bánh cần đi để quay tại chỗ angleDegrees
// static long angleToTicks(float angleDegrees)
// {
//     if (angleDegrees < 0.0f) angleDegrees = -angleDegrees;

//     // wheelArc = PI * WHEEL_BASE * angle / 360
//     // ticks    = wheelArc / (PI * WHEEL_DIAMETER) * ENCODER_PPR
//     float t = (WHEEL_BASE * (float)ENCODER_PPR * angleDegrees)
//             / (WHEEL_DIAMETER * 360.0f);

//     t *= TURN_TICK_CALIBRATION;

//     long ticks = (long)(t + 0.5f);
//     return ticks < MIN_TURN_TICKS ? MIN_TURN_TICKS : ticks;
// }

// // ─────────────────────────────────────────────────────────────────────
// //  PID – CHỈ DÙNG ENCODER, kiểu "encoder last" (velocity error)
// //
// //  Mỗi lần updatePID() được gọi:
// //    dLeft  = leftTicksNow  - lastLeftTicks
// //    dRight = rightTicksNow - lastRightTicks
// //    error  = dLeft - dRight
// //
// //  → error chỉ phản ánh độ lệch tốc độ GIỮA 2 LẦN GỌI GẦN NHẤT,
// //    không tích lũy theo thời gian → không bao giờ "vượt lên hàng trăm".
// //
// //  error > 0 : bánh trái đi nhiều hơn bánh phải → trái đang nhanh hơn
// //              → giảm PWM trái, tăng PWM phải
// //  error < 0 : bánh phải đang nhanh hơn → ngược lại
// // ─────────────────────────────────────────────────────────────────────
// struct PIDStateV2
// {
//     long  lastLeftTicks;
//     long  lastRightTicks;
//     float integral;
//     float lastError;
//     int   leftPWM;
//     int   rightPWM;
// };

// static PIDStateV2 pid;

// static void resetPID()
// {
//     pid.lastLeftTicks  = g_encoder->getLeftTicks();
//     pid.lastRightTicks = g_encoder->getRightTicks();
//     pid.integral  = 0.0f;
//     pid.lastError = 0.0f;
//     pid.leftPWM   = MOTOR_DEFAULT_SPEED;
//     pid.rightPWM  = MOTOR_DEFAULT_SPEED;
// }

// static void updatePID(int baseSpeed)
// {
//     long leftNow  = g_encoder->getLeftTicks();
//     long rightNow = g_encoder->getRightTicks();

//     // delta kể từ lần gọi TRƯỚC – đây là "encoder last"
//     long dLeft  = leftNow  - pid.lastLeftTicks;
//     long dRight = rightNow - pid.lastRightTicks;

//     // cập nhật baseline cho lần gọi tiếp theo
//     pid.lastLeftTicks  = leftNow;
//     pid.lastRightTicks = rightNow;

//     float error = (float)(dLeft - dRight);

//     // Integral (anti-windup) – bù lệch cơ học dài hạn
//     pid.integral += error;
//     pid.integral  = clampF(pid.integral, -PID_INTEGRAL_MAX, PID_INTEGRAL_MAX);

//     // Derivative – giảm dao động
//     float derivative = error - pid.lastError;
//     pid.lastError = error;

//     float correction = PID_KP * error
//                       + PID_KI * pid.integral
//                       + PID_KD * derivative;

//     correction = clampF(correction,
//                         -(float)PID_MAX_CORRECTION,
//                         (float)PID_MAX_CORRECTION);

//     int corr = (int)correction;
//     pid.leftPWM  = constrain(baseSpeed - corr, MOTOR_MIN_SPEED, MOTOR_MAX_SPEED);
//     pid.rightPWM = constrain(baseSpeed + corr, MOTOR_MIN_SPEED, MOTOR_MAX_SPEED);

//     g_motor->driveRaw(pid.leftPWM, pid.rightPWM);
// }

// // ─────────────────────────────────────────────────────────────────────
// //  BACKWARD – lùi đo bằng encoder, có timeout an toàn
// //  ⚠ BLOCKING – chỉ dùng trong auto_demo() / lệnh test
// // ─────────────────────────────────────────────────────────────────────
// void backward(float distanceCm, int speed)
// {
//     if (distanceCm <= 0.0f) distanceCm = BACK_DISTANCE_CM;
//     if (speed <= 0)         speed      = MOTOR_BACK_SPEED;

//     long targetTicks = cmToTicks(distanceCm);
//     long startLeft   = g_encoder->getLeftTicks();
//     long startRight  = g_encoder->getRightTicks();
//     unsigned long t0 = millis();

//     g_motor->stop();
//     delay(30); // motor dừng hẳn trước khi đổi chiều

//     g_motor->setSpeed(speed);
//     g_motor->backward();

//     while (true)
//     {
//         long ld = absLong(g_encoder->getLeftTicks()  - startLeft);
//         long rd = absLong(g_encoder->getRightTicks() - startRight);
//         long progress = (ld + rd) / 2;

//         if (progress >= targetTicks) break;
//         if (millis() - t0 > BACK_TIMEOUT_MS) break;  // failsafe nếu encoder không đếm khi lùi

//         delay(5);
//         yield();
//     }

//     g_motor->stop();
//     delay(50);
//     resetPID();
// }

// // ─────────────────────────────────────────────────────────────────────
// //  TURN BY ANGLE – quay tại chỗ đo bằng encoder
// //  ⚠ BLOCKING – chỉ dùng trong auto_demo() / lệnh test
// // ─────────────────────────────────────────────────────────────────────
// void turnByAngle(int direction, float angleDegrees, int speed)
// {
//     if (angleDegrees <= 0.0f) angleDegrees = DEFAULT_TURN_DEGREES;
//     if (speed <= 0)           speed        = MOTOR_TURN_SPEED;

//     g_motor->stop();
//     delay(30);

//     long targetTicks = angleToTicks(angleDegrees);
//     long startLeft   = g_encoder->getLeftTicks();
//     long startRight  = g_encoder->getRightTicks();

//     g_motor->setSpeed(speed);
//     if (direction < 0) g_motor->left();
//     else                g_motor->right();

//     while (true)
//     {
//         long ld = absLong(g_encoder->getLeftTicks()  - startLeft);
//         long rd = absLong(g_encoder->getRightTicks() - startRight);
//         long progress = (ld + rd) / 2;

//         if (progress >= targetTicks) break;

//         delay(5);
//         yield();
//     }

//     g_motor->stop();
//     delay(50);
//     resetPID();
// }

// // ─────────────────────────────────────────────────────────────────────
// //  CHỌN HƯỚNG QUAY – có "alternating bias"
// //
// //  Nếu trái/phải gần như bằng nhau (|left-right| < EPS), việc luôn chọn
// //  "left >= right → trái" sẽ khiến robot LẶP LẠI cùng quyết định ở mọi
// //  vị trí đối xứng trong phòng → đi thành 1 đường tròn khép kín mãi.
// //
// //  Giải pháp: khi 2 bên ngang nhau, ưu tiên hướng NGƯỢC với lần quay
// //  trước → quỹ đạo zig-zag, bao phủ phòng tốt hơn.
// // ─────────────────────────────────────────────────────────────────────
// static int chooseTurnDirection(NavState& nav, float left, float right)
// {
//     if (absF(left - right) < DIRECTION_EPS_CM && nav.lastTurnDirection != 0)
//     {
//         return -nav.lastTurnDirection;
//     }
//     return (left >= right) ? -1 : 1;
// }

// // ─────────────────────────────────────────────────────────────────────
// //  XỬ LÝ VẬT CẢN PHÍA TRƯỚC (CASE A) – có retry + pocket escape
// //
// //  1. Lùi + quay theo ma trận A1–A4 (như bản trước)
// //  2. RETRY: sau khi quay, nếu front vẫn còn bị chặn → quay thêm
// //     TURN_RETRY_ANGLE cùng hướng (không lùi lại), tối đa
// //     MAX_TURN_RETRIES lần
// //  3. POCKET ESCAPE: nếu CASE A xảy ra lại trong vòng
// //     CASE_A_REPEAT_WINDOW_MS, tăng pocketCount. Đạt
// //     POCKET_ESCAPE_COUNT lần → robot đang loanh quanh 1 khu vực nhỏ
// //     (góc phòng / giữa 2 vật) → lùi xa + quay CORNER_ESCAPE_ANGLE
// //     theo hướng ngược lần trước để thoát hẳn ra
// // ─────────────────────────────────────────────────────────────────────
// static void handleObstacle(NavState& nav, float front, float left, float right)
// {
//     g_motor->stop();

//     unsigned long now = millis();
//     bool inPocketWindow = (now - nav.lastCaseATime < CASE_A_REPEAT_WINDOW_MS);
//     nav.lastCaseATime = now;
//     nav.pocketCount = inPocketWindow ? (nav.pocketCount + 1) : 1;

//     // ── POCKET ESCAPE: ưu tiên cao nhất ─────────────────────────────
//     if (nav.pocketCount >= POCKET_ESCAPE_COUNT)
//     {
//         int dir = (nav.lastTurnDirection != 0) ? -nav.lastTurnDirection : -1;

//         Serial.printf("[POCKET] lap lai %d lan trong %lums -> escape lon, turn %s %.0f do\n",
//                       nav.pocketCount, CASE_A_REPEAT_WINDOW_MS,
//                       dir < 0 ? "left" : "right", CORNER_ESCAPE_ANGLE);

//         backward(BACK_EXTRA_CM);
//         turnByAngle(dir, CORNER_ESCAPE_ANGLE, MOTOR_TURN_SPEED);

//         nav.lastTurnDirection = dir;
//         nav.pocketCount = 0;
//         return;
//     }

//     // ── Ma trận A1–A4 (như trước, nhưng dùng chooseTurnDirection) ───
//     bool leftClear  = (left  >= SIDE_CLEAR_CM);
//     bool rightClear = (right >= SIDE_CLEAR_CM);
//     float backDist  = (front < 8.0f) ? (BACK_DISTANCE_CM + 5.0f) : BACK_DISTANCE_CM;

//     int   dir   = 0;
//     float angle = AUTO_TURN_DEGREES;

//     if (leftClear && rightClear)
//     {
//         dir = chooseTurnDirection(nav, left, right);
//         Serial.printf("[A1] F=%.1f L=%.1f R=%.1f -> back %.0fcm + turn %s\n",
//                       front, left, right, backDist, dir < 0 ? "left" : "right");
//     }
//     else if (leftClear && !rightClear)
//     {
//         dir = -1;
//         Serial.printf("[A2] F=%.1f L=%.1f R=%.1f -> back %.0fcm + turn left\n",
//                       front, left, right, backDist);
//     }
//     else if (!leftClear && rightClear)
//     {
//         dir = 1;
//         Serial.printf("[A3] F=%.1f L=%.1f R=%.1f -> back %.0fcm + turn right\n",
//                       front, left, right, backDist);
//     }
//     else
//     {
//         // A4: cả 2 bên hẹp → lùi xa hơn + chọn bên đỡ hẹp (có alternating bias)
//         dir = chooseTurnDirection(nav, left, right);
//         backDist = BACK_EXTRA_CM;
//         Serial.printf("[A4] F=%.1f L=%.1f R=%.1f -> BOTH TIGHT, back %.0fcm + turn %s\n",
//                       front, left, right, backDist, dir < 0 ? "left" : "right");
//     }

//     backward(backDist);
//     turnByAngle(dir, angle, MOTOR_TURN_SPEED);
//     nav.lastTurnDirection = dir;

//     // ── RETRY: quay thêm nếu front vẫn còn bị chặn (không lùi lại) ──
//     for (int attempt = 1; attempt <= MAX_TURN_RETRIES; attempt++)
//     {
//         float f2 = sanitizeDist(g_ultrasonic->getFrontDistance());
//         if (f2 > OBSTACLE_STOP_CM) break;

//         Serial.printf("[RETRY %d/%d] van con vat can (F=%.1f) -> quay them %.0f do\n",
//                       attempt, MAX_TURN_RETRIES, f2, TURN_RETRY_ANGLE);
//         turnByAngle(dir, TURN_RETRY_ANGLE, MOTOR_TURN_SPEED);
//     }
// }


// // ─────────────────────────────────────────────────────────────────────
// //  AUTO_DEMO – chạy 20 phút, điều hướng tự động trong phòng
// //
// //  Mỗi vòng loop (~50ms):
// //   ┌─────────────────────────────────────────────────────────────┐
// //   │ CASE A: front <= OBSTACLE_STOP_CM                            │
// //   │   → handleObstacle(): A1–A4 + retry-turn + pocket escape     │
// //   ├─────────────────────────────────────────────────────────────┤
// //   │ CASE B: STOP_CM < front <= SLOW_CM                           │
// //   │   → giảm tốc tuyến tính + PID giữ thẳng                      │
// //   ├─────────────────────────────────────────────────────────────┤
// //   │ CASE C: front > SLOW_CM (đường thoáng)                       │
// //   │   C1: left  < SIDE_WARN_CM → nudge phải                      │
// //   │   C2: right < SIDE_WARN_CM → nudge trái                      │
// //   │   C3: ổn cả 2 bên          → PID full speed                  │
// //   │       + EXPLORE: nếu đi thẳng > EXPLORE_INTERVAL_MS không    │
// //   │         gặp CASE A → tự đổi hướng nhẹ để khám phá phòng      │
// //   └─────────────────────────────────────────────────────────────┘
// //
// //   STUCK DETECTION (encoder không nhích) VÀ POCKET ESCAPE (CASE A
// //   lặp lại quá nhanh) là 2 lớp bảo vệ độc lập, bổ sung cho nhau:
// //   - STUCK   : robot KHÔNG di chuyển được (bánh quay tại chỗ)
// //   - POCKET  : robot CÓ di chuyển nhưng cứ quay lại đụng vật cản
// //               ở cùng 1 khu vực nhỏ (vd góc phòng, giữa 2 ghế)
// // ─────────────────────────────────────────────────────────────────────
// void auto_demo()
// {
//     const unsigned long DEMO_DURATION_MS  = 20UL * 60UL * 1000UL; // 20 phút
//     const unsigned long DEMO_TELEMETRY_MS = 1000;                  // log mỗi 1s

//     unsigned long startTime = millis();
//     Serial.println("[AUTO_DEMO] Bat dau - chay 20 phut, dieu huong trong phong");

//     resetPID();
//     g_motor->setSpeed(MOTOR_DEFAULT_SPEED);
//     g_motor->forward();

//     // Stuck detection state
//     unsigned long stuckCheckTime = millis();
//     long          stuckRefLeft   = g_encoder->getLeftTicks();
//     long          stuckRefRight  = g_encoder->getRightTicks();
//     uint8_t       stuckCounter   = 0;

//     // Navigation state (alternating turn, pocket escape, explore)
//     NavState nav;
//     nav.lastTurnDirection = 0;
//     nav.pocketCount       = 0;
//     nav.lastCaseATime     = 0;            // chưa có CASE A nào
//     nav.lastExploreTime   = millis();

//     unsigned long lastTelemetry = 0;

//     while (millis() - startTime < DEMO_DURATION_MS)
//     {
//         unsigned long now = millis();

//         float front = sanitizeDist(g_ultrasonic->getFrontDistance());
//         float left  = sanitizeDist(g_ultrasonic->getLeftDistance());
//         float right = sanitizeDist(g_ultrasonic->getRightDistance());

//         // ═══════════════════════════════════════════════════════════
//         //  CASE A: vật cản phía trước rất gần
//         // ═══════════════════════════════════════════════════════════
//         if (front <= OBSTACLE_STOP_CM)
//         {
//             handleObstacle(nav, front, left, right);

//             // Tiến trở lại, reset PID + stuck ref + explore timer
//             resetPID();
//             g_motor->setSpeed(MOTOR_DEFAULT_SPEED);
//             g_motor->forward();

//             stuckCounter   = 0;
//             stuckCheckTime = millis();
//             stuckRefLeft   = g_encoder->getLeftTicks();
//             stuckRefRight  = g_encoder->getRightTicks();

//             // Vừa đổi hướng do vật cản → không cần explore ngay
//             nav.lastExploreTime = millis();
//         }

//         // ═══════════════════════════════════════════════════════════
//         //  CASE B: đang tiếp cận vật cản → giảm tốc tuyến tính + PID
//         // ═══════════════════════════════════════════════════════════
//         else if (front <= OBSTACLE_SLOW_CM)
//         {
//             float ratio = (front - OBSTACLE_STOP_CM) / (OBSTACLE_SLOW_CM - OBSTACLE_STOP_CM);
//             int spd = (int)(MOTOR_SLOW_SPEED
//                           + ratio * (float)(MOTOR_DEFAULT_SPEED - MOTOR_SLOW_SPEED));
//             spd = constrain(spd, MOTOR_SLOW_SPEED, MOTOR_DEFAULT_SPEED);

//             updatePID(spd);
//         }

//         // ═══════════════════════════════════════════════════════════
//         //  CASE C: phía trước thoáng
//         // ═══════════════════════════════════════════════════════════
//         else
//         {
//             if (left < SIDE_WARN_CM)
//             {
//                 // C1: sát tường trái → nudge sang phải (không qua PID)
//                 g_motor->driveRaw(MOTOR_DEFAULT_SPEED + 8, MOTOR_DEFAULT_SPEED - 8);
//             }
//             else if (right < SIDE_WARN_CM)
//             {
//                 // C2: sát tường phải → nudge sang trái
//                 g_motor->driveRaw(MOTOR_DEFAULT_SPEED - 8, MOTOR_DEFAULT_SPEED + 8);
//             }
//             else
//             {
//                 // C3: đường thoáng hoàn toàn → PID giữ thẳng, full speed
//                 updatePID(MOTOR_DEFAULT_SPEED);

//                 // ── EXPLORE: đi thẳng quá lâu không gặp vật cản ────
//                 // → đổi hướng nhẹ để khám phá phần khác của phòng,
//                 //   tránh chạy lặp lại đúng 1 đường thẳng/1 vòng tròn
//                 if (now - nav.lastExploreTime > EXPLORE_INTERVAL_MS)
//                 {
//                     int dir = (nav.lastTurnDirection != 0)
//                                 ? -nav.lastTurnDirection
//                                 : -1;

//                     Serial.printf("[EXPLORE] di thang %lus -> doi huong %s %.0f do\n",
//                                   EXPLORE_INTERVAL_MS / 1000UL,
//                                   dir < 0 ? "left" : "right",
//                                   EXPLORE_TURN_ANGLE);

//                     turnByAngle(dir, EXPLORE_TURN_ANGLE, MOTOR_TURN_SPEED);
//                     nav.lastTurnDirection = dir;
//                     nav.lastExploreTime   = millis();

//                     resetPID();
//                     g_motor->setSpeed(MOTOR_DEFAULT_SPEED);
//                     g_motor->forward();

//                     stuckCheckTime = millis();
//                     stuckRefLeft   = g_encoder->getLeftTicks();
//                     stuckRefRight  = g_encoder->getRightTicks();
//                 }
//             }
//         }

//         // ═══════════════════════════════════════════════════════════
//         //  STUCK DETECTION – chạy độc lập với case trên
//         // ═══════════════════════════════════════════════════════════
//         if (now - stuckCheckTime >= STUCK_CHECK_INTERVAL_MS)
//         {
//             long leftNow  = g_encoder->getLeftTicks();
//             long rightNow = g_encoder->getRightTicks();
//             long delta    = absLong(leftNow  - stuckRefLeft)
//                            + absLong(rightNow - stuckRefRight);

//             stuckRefLeft  = leftNow;
//             stuckRefRight = rightNow;
//             stuckCheckTime = now;

//             if (delta < STUCK_MIN_TICKS)
//             {
//                 stuckCounter++;
//                 Serial.printf("[STUCK] counter=%d delta=%ld\n", stuckCounter, delta);

//                 if (stuckCounter >= STUCK_MAX_COUNT)
//                 {
//                     int dir = (nav.lastTurnDirection != 0) ? -nav.lastTurnDirection : -1;

//                     Serial.println("[STUCK] Escape: back + U-turn");
//                     stuckCounter = 0;
//                     backward(BACK_EXTRA_CM);
//                     turnByAngle(dir, UTURN_DEGREES, MOTOR_TURN_SPEED);
//                     nav.lastTurnDirection = dir;

//                     resetPID();
//                     g_motor->setSpeed(MOTOR_DEFAULT_SPEED);
//                     g_motor->forward();
//                     stuckCheckTime = millis();
//                     stuckRefLeft   = g_encoder->getLeftTicks();
//                     stuckRefRight  = g_encoder->getRightTicks();
//                     nav.lastExploreTime = millis();
//                 }
//             }
//             else
//             {
//                 stuckCounter = 0;
//             }
//         }

//         // ═══════════════════════════════════════════════════════════
//         //  TELEMETRY – log mỗi 1s
//         // ═══════════════════════════════════════════════════════════
//         if (now - lastTelemetry >= DEMO_TELEMETRY_MS)
//         {
//             lastTelemetry = now;
//             unsigned long elapsedSec   = (now - startTime) / 1000UL;
//             unsigned long remainingSec = (DEMO_DURATION_MS - (now - startTime)) / 1000UL;

//             Serial.printf("[%3lus/%3lus left] F=%5.1f L=%5.1f R=%5.1f | PWM L=%3d R=%3d | err=%5.1f | stuck=%d pocket=%d lastTurn=%d\n",
//                           elapsedSec, remainingSec,
//                           front, left, right,
//                           pid.leftPWM, pid.rightPWM,
//                           pid.lastError,
//                           stuckCounter, nav.pocketCount, nav.lastTurnDirection);
//         }

//         delay(AUTO_DECISION_INTERVAL_MS);
//         yield(); // tránh ESP watchdog reset trong while loop dài
//     }

//     g_motor->stop();
//     Serial.println("[AUTO_DEMO] Het 20 phut - dung xe");
// }