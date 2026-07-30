#ifndef ROBOT_CONTROLLER_H
#define ROBOT_CONTROLLER_H

#include <Arduino.h>

class Motor;
class Ultrasonic;
class Encoder;

// ─────────────────────────────────────────────────────────────
//  Mode chính
// ─────────────────────────────────────────────────────────────
enum RobotMode : uint8_t
{
    ROBOT_STOPPED = 0,
    ROBOT_AUTO,
    ROBOT_MANUAL,
    ROBOT_TURNING,
    ROBOT_BACKING   // lùi có đo encoder (mới)
};

// ─────────────────────────────────────────────────────────────
//  Sub-state khi ROBOT_AUTO – giúp debug & telemetry
// ─────────────────────────────────────────────────────────────
enum AutoSubState : uint8_t
{
    AUTO_FORWARD = 0,   // tiến thẳng + PID
    AUTO_SLOWING,       // tiếp cận vật cản, giảm tốc
    AUTO_CHOOSING       // dừng, đang chọn hướng tránh
};

// ─────────────────────────────────────────────────────────────
//  RobotController
// ─────────────────────────────────────────────────────────────
class RobotController
{
private:
    Motor*      motor;
    Ultrasonic* ultrasonic;
    Encoder*    encoder;

    RobotMode mode;
    bool      running;

    int     commandSpeed;
    uint8_t manualDirection;

    // ── TURNING ──────────────────────────────────────────────
    int   turnDirection;
    long  turnStartLeftTicks;
    long  turnStartRightTicks;
    long  turnTargetTicks;
    bool  returnToAutoAfterTurn;

    // ── BACKING ──────────────────────────────────────────────
    long          backStartLeftTicks;
    long          backStartRightTicks;
    long          backTargetTicks;
    unsigned long backStartTime;
    // Hành động sau khi lùi xong
    bool  hasPendingTurn;
    int   pendingTurnDirection;   // -1 = trái, +1 = phải
    float pendingTurnAngle;

    // ── PID bám thẳng ────────────────────────────────────────
    // Motor cần method:  void driveRaw(int leftPWM, int rightPWM)
    // Dùng velocity error: delta tick từ lần update TRƯỚC (không tích lũy)
    long  pidLastLeftTicks;   // tick trái tại lần updatePID() trước
    long  pidLastRightTicks;  // tick phải tại lần updatePID() trước
    float pidIntegral;
    float pidLastError;
    int   pidLeftPWM;    // dùng cho telemetry
    int   pidRightPWM;

    // ── AUTO ─────────────────────────────────────────────────
    AutoSubState  autoSubState;
    unsigned long lastAutoDecisionTime;

    // ── STUCK DETECTION ──────────────────────────────────────
    unsigned long stuckCheckTime;
    long          stuckRefLeftTicks;
    long          stuckRefRightTicks;
    uint8_t       stuckCounter;

    // ── Private helpers ──────────────────────────────────────
    long  angleToTicks(float angleDegrees);
    long  cmToTicks(float distanceCm);
    long  turnProgressTicks();
    long  backProgressTicks();

    void  startTurnInternal(int direction, float angleDegrees,
                            bool returnToAuto, int speed);
    void  startBackInternal(float distanceCm);
    void  executePendingAction();

    void  updateAuto();
    void  updateManualSafety();
    void  updateTurning();
    void  updateBacking();

    void  updatePID(int baseSpeed);
    void  resetPID();
    void  checkStuck();

public:
    RobotController(Motor* motorPtr,
                    Ultrasonic* ultrasonicPtr,
                    Encoder* encoderPtr);

    void begin();
    void update();

    // ── Điều khiển ───────────────────────────────────────────
    void startAuto();
    void stopRobot();
    void brakeRobot();

    void move(const String& direction, int speed);
    void turn(const String& direction, float angleDegrees, int speed);
    void uTurn(int speed);

    void setSpeed(int speed);
    int  getSpeed();

    // ── Trạng thái & telemetry ───────────────────────────────
    bool        isRunning();
    const char* getModeName();
    const char* getAutoSubStateName();

    long getTurnTargetTicks();
    long getTurnProgressTicks();
    long getBackTargetTicks()   { return backTargetTicks; }
    long getBackProgressTicks() { return (mode == ROBOT_BACKING) ? backProgressTicks() : 0L; }

    // PID debug
    int getPIDLeftPWM()  { return pidLeftPWM; }
    int getPIDRightPWM() { return pidRightPWM; }
    int getStuckCounter(){ return stuckCounter; }
};

#endif // ROBOT_CONTROLLER_H