#pragma once

class WindifySrcKitRobot {
public:
    // Ports 1 and 2 map to the two motor connectors on the SRC Kit.
    bool begin(int leftPort, int rightPort);
    void setDimensions(float wheelDiameterMm, float trackWidthMm);
    void setSpeed(float speedRpm, float minSpeedRpm);
    void moveCentimeters(float distanceCm, bool brake);
    void moveForSeconds(float seconds, bool brake);
    void followLineUntilEnd(bool turnBack = false);

private:
    bool moveWheels(float leftCm, float rightCm);
    void brakeMotors();
    void stop();
    void finishMove(bool brake);

    int leftMotor_ = 0;
    int rightMotor_ = 1;
    float wheelDiameterMm_ = 80.0f;
    float trackWidthMm_ = 400.0f;
    float speedRpm_ = 45.0f;
    float minSpeedRpm_ = 30.0f;
    bool ready_ = false;
    bool moving_ = false;
};
