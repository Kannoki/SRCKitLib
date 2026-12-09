#pragma once
#include <stdint.h>

struct WindifySrcKitRobotPose {
    float xCm = 0.0f;
    float yCm = 0.0f;
    // 0 is the initial forward direction, positive turns left, in [0, 360).
    float headingDegrees = 0.0f;
};

class WindifySrcKitRobot {
public:
    // Ports 1 and 2 map to the two motor connectors on the SRC Kit.
    bool begin(int leftPort, int rightPort);
    void setDimensions(float wheelDiameterMm, float trackWidthMm);
    void setSpeed(float speedRpm, float minSpeedRpm);
    // Percent of the configured speed, -100..100, applied on the next move.
    void setSpeedRatio(float leftPercent, float rightPercent);
    void moveCentimeters(float distanceCm, bool brake);
    void moveForSeconds(float seconds, bool brake);
    bool turnDegrees(float degrees, bool brake = true);
    bool turnToDegrees(float targetDegrees, bool brake = true);
    void turnForSeconds(float seconds, bool left, bool brake);
    void update();
    WindifySrcKitRobotPose pose();
    void followLineUntilEnd(bool turnBack = false);

private:
    bool moveWheels(float leftCm, float rightCm);
    void runForSeconds(float seconds, float leftRatio, float rightRatio, bool brake);
    void brakeMotors();
    void stop();
    void finishMove(bool brake);

    int leftMotor_ = 0;
    int rightMotor_ = 1;
    float wheelDiameterMm_ = 80.0f;
    float trackWidthMm_ = 400.0f;
    float speedRpm_ = 45.0f;
    float minSpeedRpm_ = 30.0f;
    float leftRatio_ = 1.0f;
    float rightRatio_ = 1.0f;
    WindifySrcKitRobotPose pose_;
    float headingRadians_ = 0.0f;
    uint32_t lastLeftCount_ = 0;
    uint32_t lastRightCount_ = 0;
    bool ready_ = false;
    bool moving_ = false;
};
