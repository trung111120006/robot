#include "robot_controller.h"

#include "encoder/encoder.h"
#include "motor/motor.h"
#include "robot_config.h"
#include "ultrasonic/ultrasonic.h"

// ─────────────────────────────────────────────────────────────────────────────
//  ⚠  YÊU CẦU THÊM VÀO motor.h / motor.cpp
//
//  void Motor::driveRaw(int leftPWM, int rightPWM)
//  {
//      // Giả sử L298N + ledc trên ESP32
//      // leftPWM / rightPWM: 0–255, dương = tiến theo hướng đang set
//      leftPWM  = constrain(leftPWM,  0, 255);
//      rightPWM = constrain(rightPWM, 0, 255);
//      ledcWrite(LEFT_MOTOR_CHANNEL,  leftPWM);
//      ledcWrite(RIGHT_MOTOR_CHANNEL, rightPWM);
//      // Không đổi chân DIR – hàm này chỉ điều chỉnh tốc độ từng bánh
//  }
// ─────────────────────────────────────────────────────────────────────────────

// ─────────────────────────────────────────────────────────────────────────────
//  Tiện ích nội bộ
// ─────────────────────────────────────────────────────────────────────────────
static long absLong(long v) { return v < 0 ? -v : v; }

static float clampF(float v, float lo, float hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

// Lọc giá trị cảm biến: nếu ngoài khoảng hợp lệ → coi là không có vật cản
static float sanitizeDist(float d)
{
    return (d > 1.5f && d < (float)MAX_DISTANCE_CM) ? d : (float)MAX_DISTANCE_CM;
}

// ─────────────────────────────────────────────────────────────────────────────
//  Constructor
// ─────────────────────────────────────────────────────────────────────────────
RobotController::RobotController(
    Motor*      motorPtr,
    Ultrasonic* ultrasonicPtr,
    Encoder*    encoderPtr)
{
    motor      = motorPtr;
    ultrasonic = ultrasonicPtr;
    encoder    = encoderPtr;

    mode    = ROBOT_STOPPED;
    running = false;

    commandSpeed    = MOTOR_DEFAULT_SPEED;
    manualDirection = 0;

    turnDirection         = 0;
    turnStartLeftTicks    = 0;
    turnStartRightTicks   = 0;
    turnTargetTicks       = 0;
    returnToAutoAfterTurn = false;

    backStartLeftTicks   = 0;
    backStartRightTicks  = 0;
    backTargetTicks      = 0;
    backStartTime        = 0;
    hasPendingTurn       = false;
    pendingTurnDirection = 0;
    pendingTurnAngle     = 0.0f;

    pidLastLeftTicks  = 0;
    pidLastRightTicks = 0;
    pidIntegral       = 0.0f;
    pidLastError      = 0.0f;
    pidLeftPWM        = MOTOR_DEFAULT_SPEED;
    pidRightPWM       = MOTOR_DEFAULT_SPEED;

    autoSubState         = AUTO_FORWARD;
    lastAutoDecisionTime = 0;

    stuckCheckTime      = 0;
    stuckRefLeftTicks   = 0;
    stuckRefRightTicks  = 0;
    stuckCounter        = 0;
}

void RobotController::begin()
{
    stopRobot();
}

// ─────────────────────────────────────────────────────────────────────────────
//  Speed
// ─────────────────────────────────────────────────────────────────────────────
void RobotController::setSpeed(int speed)
{
    commandSpeed = constrain(speed, 0, MOTOR_MAX_SPEED);
    motor->setSpeed(commandSpeed);
}

int RobotController::getSpeed()
{
    return commandSpeed;
}

// ─────────────────────────────────────────────────────────────────────────────
//  Stop / Brake
// ─────────────────────────────────────────────────────────────────────────────
void RobotController::stopRobot()
{
    motor->stop();
    mode    = ROBOT_STOPPED;
    running = false;
    manualDirection       = 0;
    turnDirection         = 0;
    turnTargetTicks       = 0;
    backTargetTicks       = 0;
    hasPendingTurn        = false;
    returnToAutoAfterTurn = false;
    stuckCounter          = 0;
    resetPID();
}

void RobotController::brakeRobot()
{
    motor->brake();
    mode    = ROBOT_STOPPED;
    running = false;
    manualDirection       = 0;
    turnDirection         = 0;
    turnTargetTicks       = 0;
    backTargetTicks       = 0;
    hasPendingTurn        = false;
    returnToAutoAfterTurn = false;
    stuckCounter          = 0;
    resetPID();
}

// ─────────────────────────────────────────────────────────────────────────────
//  PID – bám thẳng (velocity error)
//
//  Mỗi lần updatePID() được gọi, tính số tick từng motor đi kể từ lần TRƯỚC:
//    dLeft  = leftNow  - pidLastLeftTicks
//    dRight = rightNow - pidLastRightTicks
//    error  = dLeft - dRight   ← bounded, KHÔNG tích lũy theo thời gian
//
//  So sánh với positional error (bug cũ):
//    Sau 15s, motor lệch 1%: positional error tăng lên hàng trăm → PWM sai
//    Velocity error          luôn ~ 0–3 tick/call bất kể chạy bao lâu
// ─────────────────────────────────────────────────────────────────────────────
void RobotController::resetPID()
{
    // Snapshot tick hiện tại làm điểm bắt đầu cho lần update tiếp theo
    pidLastLeftTicks  = encoder->getLeftTicks();
    pidLastRightTicks = encoder->getRightTicks();
    pidIntegral  = 0.0f;
    pidLastError = 0.0f;
    pidLeftPWM   = commandSpeed;
    pidRightPWM  = commandSpeed;
}

void RobotController::updatePID(int baseSpeed)
{
    long leftNow  = encoder->getLeftTicks();
    long rightNow = encoder->getRightTicks();

    // ── Velocity error: delta từ lần updatePID() TRƯỚC, không phải từ base ──
    // Đảm bảo error luôn nhỏ (0–3 tick/call) dù chạy bao lâu.
    long dLeft  = leftNow  - pidLastLeftTicks;
    long dRight = rightNow - pidLastRightTicks;

    // Lưu lại cho lần gọi tiếp theo – PHẢI cập nhật trước khi return
    pidLastLeftTicks  = leftNow;
    pidLastRightTicks = rightNow;

    // error > 0: trái nhanh hơn → giảm trái, tăng phải
    float error = (float)(dLeft - dRight);

    // Integral: bù lệch cơ học dài hạn (một motor yếu hơn motor kia)
    pidIntegral += error;
    pidIntegral  = clampF(pidIntegral, -PID_INTEGRAL_MAX, PID_INTEGRAL_MAX);

    // Derivative: thay đổi velocity error → giảm dao động
    float derivative = error - pidLastError;
    pidLastError = error;

    float correction = PID_KP * error
                     + PID_KI * pidIntegral
                     + PID_KD * derivative;

    correction = clampF(correction,
                        -(float)PID_MAX_CORRECTION,
                        (float)PID_MAX_CORRECTION);

    int corr    = (int)correction;
    pidLeftPWM  = constrain(baseSpeed - corr, MOTOR_MIN_SPEED, MOTOR_MAX_SPEED);
    pidRightPWM = constrain(baseSpeed + corr, MOTOR_MIN_SPEED, MOTOR_MAX_SPEED);

    // ⚠  Cần Motor::driveRaw(int leftPWM, int rightPWM) – xem chú thích đầu file
    motor->driveRaw(pidLeftPWM, pidRightPWM);
}

// ─────────────────────────────────────────────────────────────────────────────
//  Chuyển đổi đơn vị
// ─────────────────────────────────────────────────────────────────────────────
long RobotController::angleToTicks(float angleDegrees)
{
    if (angleDegrees < 0.0f) angleDegrees = -angleDegrees;

    // Khi quay tại chỗ, mỗi bánh đi cung = PI * WHEEL_BASE * angle / 360
    // ticks = cung / (PI * WHEEL_DIAMETER) * ENCODER_PPR
    // Rút gọn: ticks = (WHEEL_BASE * ENCODER_PPR * angle) / (WHEEL_DIAMETER * 360)
    float t = (WHEEL_BASE * (float)ENCODER_PPR * angleDegrees)
            / (WHEEL_DIAMETER * 360.0f);

    t *= TURN_TICK_CALIBRATION;

    long ticks = (long)(t + 0.5f);
    return ticks < MIN_TURN_TICKS ? MIN_TURN_TICKS : ticks;
}

long RobotController::cmToTicks(float distanceCm)
{
    // ticks = (distance_m / chu_vi_banh) * ENCODER_PPR
    float ticks = (distanceCm / 100.0f) / (PI * WHEEL_DIAMETER) * (float)ENCODER_PPR;
    return (long)(ticks + 0.5f);
}

// ─────────────────────────────────────────────────────────────────────────────
//  TURNING
// ─────────────────────────────────────────────────────────────────────────────
long RobotController::turnProgressTicks()
{
    long ld = absLong(encoder->getLeftTicks()  - turnStartLeftTicks);
    long rd = absLong(encoder->getRightTicks() - turnStartRightTicks);
    return (ld + rd) / 2;
}

void RobotController::startTurnInternal(
    int   direction,
    float angleDegrees,
    bool  returnToAuto,
    int   speed)
{
    if (angleDegrees <= 0.0f) angleDegrees = DEFAULT_TURN_DEGREES;

    motor->stop();
    delay(30); // nhỏ để motor dừng hẳn trước khi đổi chiều

    int spd = (speed > 0) ? speed : MOTOR_TURN_SPEED;
    motor->setSpeed(spd);
    commandSpeed = spd;

    turnDirection         = (direction < 0) ? -1 : 1;
    turnStartLeftTicks    = encoder->getLeftTicks();
    turnStartRightTicks   = encoder->getRightTicks();
    turnTargetTicks       = angleToTicks(angleDegrees);
    returnToAutoAfterTurn = returnToAuto;

    mode    = ROBOT_TURNING;
    running = true;
    manualDirection = 0;
    resetPID();

    if (turnDirection < 0) motor->left();
    else                   motor->right();
}

void RobotController::updateTurning()
{
    if (turnTargetTicks <= 0)
    {
        stopRobot();
        return;
    }

    if (turnProgressTicks() >= turnTargetTicks)
    {
        motor->stop();
        turnDirection   = 0;
        turnTargetTicks = 0;

        if (returnToAutoAfterTurn)
        {
            commandSpeed         = MOTOR_DEFAULT_SPEED;
            mode                 = ROBOT_AUTO;
            running              = true;
            returnToAutoAfterTurn = false;
            lastAutoDecisionTime  = 0;
            autoSubState          = AUTO_FORWARD;
            stuckCounter          = 0;
            stuckCheckTime        = millis();
            stuckRefLeftTicks     = encoder->getLeftTicks();
            stuckRefRightTicks    = encoder->getRightTicks();
            resetPID();
            motor->setSpeed(commandSpeed);
            motor->forward();
        }
        else
        {
            mode    = ROBOT_STOPPED;
            running = false;
        }
    }
}

// ─────────────────────────────────────────────────────────────────────────────
//  BACKING – lùi có đo encoder + timeout an toàn
// ─────────────────────────────────────────────────────────────────────────────
long RobotController::backProgressTicks()
{
    long ld = absLong(encoder->getLeftTicks()  - backStartLeftTicks);
    long rd = absLong(encoder->getRightTicks() - backStartRightTicks);
    return (ld + rd) / 2;
}

void RobotController::startBackInternal(float distanceCm)
{
    motor->stop();
    delay(30);

    backStartLeftTicks  = encoder->getLeftTicks();
    backStartRightTicks = encoder->getRightTicks();
    backTargetTicks     = cmToTicks(distanceCm);
    backStartTime       = millis();

    motor->setSpeed(MOTOR_BACK_SPEED);
    motor->backward();

    mode    = ROBOT_BACKING;
    running = true;
    manualDirection = 0;
}

// Được gọi sau khi lùi xong – thực hiện hành động tiếp theo
void RobotController::executePendingAction()
{
    if (hasPendingTurn)
    {
        hasPendingTurn = false;
        startTurnInternal(pendingTurnDirection,
                          pendingTurnAngle,
                          true,   // returnToAuto sau khi quay xong
                          MOTOR_TURN_SPEED);
    }
    else
    {
        commandSpeed = MOTOR_DEFAULT_SPEED;
        mode         = ROBOT_AUTO;
        running      = true;
        lastAutoDecisionTime = 0;
        autoSubState         = AUTO_FORWARD;
        resetPID();
        motor->setSpeed(commandSpeed);
        motor->forward();
    }
}

void RobotController::updateBacking()
{
    motor->setSpeed(MOTOR_BACK_SPEED);
    motor->backward();
    bool done = (backProgressTicks() >= backTargetTicks)
             || (millis() - backStartTime > BACK_TIMEOUT_MS);

    if (done)
    {
        motor->stop();
        backTargetTicks = 0;
        executePendingAction();
    }
}

// ─────────────────────────────────────────────────────────────────────────────
//  STUCK DETECTION
//  Nếu encoder không tích lũy tick đủ sau 2 giây → robot bị kẹt
// ─────────────────────────────────────────────────────────────────────────────
void RobotController::checkStuck()
{
    unsigned long now = millis();
    if (now - stuckCheckTime < STUCK_CHECK_INTERVAL_MS) return;
    stuckCheckTime = now;

    long leftNow  = encoder->getLeftTicks();
    long rightNow = encoder->getRightTicks();
    long delta    = absLong(leftNow  - stuckRefLeftTicks)
                  + absLong(rightNow - stuckRefRightTicks);

    stuckRefLeftTicks  = leftNow;
    stuckRefRightTicks = rightNow;

    if (autoSubState == AUTO_FORWARD && delta < STUCK_MIN_TICKS)
    {
        stuckCounter++;

        if (stuckCounter >= STUCK_MAX_COUNT)
        {
            // Escape: lùi xa + U-turn
            stuckCounter         = 0;
            hasPendingTurn       = true;
            pendingTurnDirection = -1;
            pendingTurnAngle     = UTURN_DEGREES;
            startBackInternal(BACK_EXTRA_CM);
        }
    }
    else
    {
        stuckCounter = 0;
    }
}

// ─────────────────────────────────────────────────────────────────────────────
//  AUTO – state machine đầy đủ
//
//  Ma trận tất cả trường hợp:
//
//  front > SLOW_CM                            → tiến + PID
//    └─ left < WARN_CM                        → nudge phải
//    └─ right < WARN_CM                       → nudge trái
//
//  STOP_CM < front <= SLOW_CM                 → giảm tốc + PID
//
//  front <= STOP_CM (phía trước bị chặn):
//    ├─ left >= CLEAR && right >= CLEAR       → re sang bên rộng hơn
//    ├─ left >= CLEAR && right < CLEAR        → re trái (lùi BACK_DISTANCE)
//    ├─ left < CLEAR  && right >= CLEAR       → re phải (lùi BACK_DISTANCE)
//    └─ left < CLEAR  && right < CLEAR        → lùi EXTRA + re sang bên đỡ chật hơn
//         (stuck detection sẽ bắt nếu vẫn không thoát được)
// ─────────────────────────────────────────────────────────────────────────────
void RobotController::updateAuto()
{
    // Stuck detection chạy độc lập với chu kỳ quyết định
    checkStuck();

    // PID chạy mọi vòng loop, không đợi quyết định
    unsigned long now = millis();
    if (now - lastAutoDecisionTime < AUTO_DECISION_INTERVAL_MS)
    {
        if (autoSubState == AUTO_FORWARD)
            updatePID(commandSpeed);
        else if (autoSubState == AUTO_SLOWING)
            updatePID(MOTOR_SLOW_SPEED);
        return;
    }
    lastAutoDecisionTime = now;

    float front = sanitizeDist(ultrasonic->getFrontDistance());
    float left  = sanitizeDist(ultrasonic->getLeftDistance());
    float right = sanitizeDist(ultrasonic->getRightDistance());

    // ══════════════════════════════════════════════════════════
    //  CASE 1: Phía trước hoàn toàn thoáng
    // ══════════════════════════════════════════════════════════
    if (front > OBSTACLE_SLOW_CM)
    {
        commandSpeed = MOTOR_DEFAULT_SPEED;
        autoSubState = AUTO_FORWARD;

        if (left < SIDE_WARN_CM)
        {
            // Sát tường trái → nudge phải (không dùng PID lúc này)
            motor->driveRaw(commandSpeed + 8, commandSpeed - 8);
        }
        else if (right < SIDE_WARN_CM)
        {
            // Sát tường phải → nudge trái
            motor->driveRaw(commandSpeed - 8, commandSpeed + 8);
        }
        else
        {
            // Đường thoáng → PID giữ thẳng
            updatePID(commandSpeed);
        }
        return;
    }

    // ══════════════════════════════════════════════════════════
    //  CASE 2: Đang tiếp cận vật cản → giảm tốc tuyến tính
    // ══════════════════════════════════════════════════════════
    if (front > OBSTACLE_STOP_CM)
    {
        autoSubState = AUTO_SLOWING;

        // Nội suy: full speed tại SLOW_CM → SLOW_SPEED tại STOP_CM
        float ratio    = (front - OBSTACLE_STOP_CM) / (OBSTACLE_SLOW_CM - OBSTACLE_STOP_CM);
        int   slowSpd  = (int)(MOTOR_SLOW_SPEED
                             + ratio * (float)(MOTOR_DEFAULT_SPEED - MOTOR_SLOW_SPEED));
        commandSpeed   = constrain(slowSpd, MOTOR_SLOW_SPEED, MOTOR_DEFAULT_SPEED);
        updatePID(commandSpeed);
        return;
    }

    // ══════════════════════════════════════════════════════════
    //  CASE 3: Phía trước bị chặn (front <= OBSTACLE_STOP_CM)
    // ══════════════════════════════════════════════════════════
    motor->stop();
    autoSubState = AUTO_CHOOSING;
    commandSpeed = MOTOR_DEFAULT_SPEED;

    bool leftClear  = (left  >= SIDE_CLEAR_CM);
    bool rightClear = (right >= SIDE_CLEAR_CM);

    // Lùi thêm nếu vật cản rất gần
    float backDist = BACK_DISTANCE_CM;
    if (front < 8.0f) backDist += 5.0f;

    if (leftClear && rightClear)
    {
        // 3A: Cả hai bên đều thoáng → re sang bên rộng hơn
        hasPendingTurn       = true;
        pendingTurnDirection = (left >= right) ? -1 : 1;
        pendingTurnAngle     = AUTO_TURN_DEGREES;
        startBackInternal(backDist);
    }
    else if (leftClear && !rightClear)
    {
        // 3B: Chỉ trái thoáng → re trái
        hasPendingTurn       = true;
        pendingTurnDirection = -1;
        pendingTurnAngle     = AUTO_TURN_DEGREES;
        startBackInternal(backDist);
    }
    else if (!leftClear && rightClear)
    {
        // 3C: Chỉ phải thoáng → re phải
        hasPendingTurn       = true;
        pendingTurnDirection = 1;
        pendingTurnAngle     = AUTO_TURN_DEGREES;
        startBackInternal(backDist);
    }
    else
    {
        // 3D: Cả hai bên đều chật (hành lang hẹp / kẹt góc)
        // Re sang bên đỡ chật hơn, lùi xa hơn để có không gian quay
        hasPendingTurn       = true;
        pendingTurnDirection = (left >= right) ? -1 : 1;
        pendingTurnAngle     = AUTO_TURN_DEGREES;
        startBackInternal(BACK_EXTRA_CM);
        // stuck detection sẽ escalate lên U-turn nếu vẫn không thoát
    }
}

// ─────────────────────────────────────────────────────────────────────────────
//  MANUAL SAFETY
// ─────────────────────────────────────────────────────────────────────────────
void RobotController::updateManualSafety()
{
    if (manualDirection == 1
        && ultrasonic->getFrontDistance() <= OBSTACLE_STOP_CM)
    {
        motor->stop();
        running = false;
    }
}

// ─────────────────────────────────────────────────────────────────────────────
//  MAIN UPDATE – gọi trong loop()
// ─────────────────────────────────────────────────────────────────────────────
void RobotController::update()
{
    switch (mode)
    {
        case ROBOT_STOPPED:
            break;
        case ROBOT_TURNING:
            updateTurning();
            break;
        case ROBOT_BACKING:
            updateBacking();
            break;
        case ROBOT_AUTO:
            updateAuto();
            break;
        case ROBOT_MANUAL:
            updateManualSafety();
            break;
    }
}

// ─────────────────────────────────────────────────────────────────────────────
//  startAuto – gọn, không blocking, reset toàn bộ state
// ─────────────────────────────────────────────────────────────────────────────
void RobotController::startAuto()
{
    commandSpeed = MOTOR_DEFAULT_SPEED;
    autoSubState = AUTO_FORWARD;

    stuckCounter       = 0;
    stuckCheckTime     = millis();
    stuckRefLeftTicks  = encoder->getLeftTicks();
    stuckRefRightTicks = encoder->getRightTicks();

    hasPendingTurn        = false;
    returnToAutoAfterTurn = false;

    mode    = ROBOT_AUTO;
    running = true;
    lastAutoDecisionTime = 0;

    resetPID();
    motor->setSpeed(commandSpeed);
    motor->forward();
}

// ─────────────────────────────────────────────────────────────────────────────
//  MANUAL MOVE
// ─────────────────────────────────────────────────────────────────────────────
void RobotController::move(const String& direction, int speed)
{
    String dir = direction;
    dir.toLowerCase();

    if (dir == "stop")
    {
        stopRobot();
        return;
    }

    setSpeed(speed);
    mode    = ROBOT_MANUAL;
    running = true;

    if (dir == "forward")
    {
        manualDirection = 1;
        if (ultrasonic->getFrontDistance() <= OBSTACLE_STOP_CM)
        {
            motor->stop();
            running = false;
            return;
        }
        resetPID();
        motor->forward();
    }
    else if (dir == "backward")
    {
        manualDirection = 2;
        motor->backward();
    }
    else if (dir == "left")
    {
        manualDirection = 3;
        motor->left();
    }
    else if (dir == "right")
    {
        manualDirection = 4;
        motor->right();
    }
    else
    {
        stopRobot();
    }
}

// ─────────────────────────────────────────────────────────────────────────────
//  TURN / UTURN (manual)
// ─────────────────────────────────────────────────────────────────────────────
void RobotController::turn(
    const String& direction,
    float         angleDegrees,
    int           speed)
{
    String dir = direction;
    dir.toLowerCase();
    int dirValue = (dir == "right") ? 1 : -1;
    startTurnInternal(dirValue, angleDegrees, false, speed);
}

void RobotController::uTurn(int speed)
{
    startTurnInternal(-1, UTURN_DEGREES, false, speed);
}

// ─────────────────────────────────────────────────────────────────────────────
//  GETTERS
// ─────────────────────────────────────────────────────────────────────────────
bool RobotController::isRunning()
{
    return running;
}

const char* RobotController::getModeName()
{
    switch (mode)
    {
        case ROBOT_AUTO:    return "auto";
        case ROBOT_MANUAL:  return "manual";
        case ROBOT_TURNING: return "turning";
        case ROBOT_BACKING: return "backing";
        default:            return "stopped";
    }
}

const char* RobotController::getAutoSubStateName()
{
    if (mode != ROBOT_AUTO) return "n/a";
    switch (autoSubState)
    {
        case AUTO_FORWARD:  return "forward";
        case AUTO_SLOWING:  return "slowing";
        case AUTO_CHOOSING: return "choosing";
        default:            return "?";
    }
}

long RobotController::getTurnTargetTicks()
{
    return turnTargetTicks;
}

long RobotController::getTurnProgressTicks()
{
    return (mode == ROBOT_TURNING) ? turnProgressTicks() : 0L;
}