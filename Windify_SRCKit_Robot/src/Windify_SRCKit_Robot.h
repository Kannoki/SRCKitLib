#pragma once

#include <Windify_SRCKit_Encoder.h>

class WindifySrcKitRobot {
public:
    // Ports 1 and 2 map to the two motor connectors on the SRC Kit, wired as
    // windifySrcKitMotorDefaultConfig describes.
    bool begin(int leftPort, int rightPort);
    // Start the robot with explicit motor configurations, for motors and
    // encoders that differ from the defaults (for example an HC-020K single
    // channel encoder). The left motor becomes motor 0, the right motor 1.
    bool begin(const WindifySrcKitMotorConfig &left, const WindifySrcKitMotorConfig &right);
    void setDimensions(float wheelDiameterMm, float trackWidthMm);
    void setSpeed(float speedRpm, float minSpeedRpm);
    void moveCentimeters(float distanceCm, bool brake);
    void moveForSeconds(float seconds, bool brake);
    void followLineUntilEnd();

private:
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
