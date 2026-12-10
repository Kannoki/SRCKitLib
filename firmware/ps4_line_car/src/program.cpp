#include "program.h"

#include <Arduino.h>

#include "actuators.h"
#include "config.h"
#include "drive.h"
#include "line_follow.h"

namespace program {
namespace {

enum class Stage : uint8_t {
    Idle, WaitStart, SeekBarrier, CenterBarrier, TurnBarrier, RunBarrier, CenterBarrierEnd,
    BarrierExtra, ReverseBarrier, RestoreBarrierHeading, SeekPickup, CenterPickup,
    TurnPickup, RunPickup, AlignPickup, Grip, Raise, TurnDrop, Lower, Release,
    RestorePickupHeading, ReversePickup, RestoreMainHeading, Finish, CenterFinish,
    Complete, Failed
};

Stage stage = Stage::Idle;
uint32_t stageSinceMs = 0;
uint32_t stableSinceMs = 0;
bool stableActive = false;
bool junctionArmed = false;
bool branchSeen = false;
uint8_t deliveries = 0;
float stageStartCm = 0.0f;
float mainHeading = 0.0f;
float branchHeading = 0.0f;
float branchStartCm = 0.0f;
float branchDistanceCm = 0.0f;
float featureStartCm = 0.0f;
uint32_t featureMask = 0;
const char *reason = "";
constexpr const char *STAGE_NAMES[] = {
    "idle", "wait for start line", "seek barrier junction", "center at barrier junction",
    "turn into barrier", "follow barrier branch", "advance axle to barrier end",
    "barrier extra 500 ms", "reverse barrier",
    "restore barrier heading", "seek pickup junction", "center at pickup junction",
    "turn into pickup", "follow pickup branch", "align claw with line end",
    "close claw", "raise lift", "turn to drop",
    "lower lift", "release claw", "restore pickup heading", "reverse pickup branch",
    "restore main heading", "follow to finish", "advance axle to finish", "complete", "failed"
};

float distanceCm() {
    return (drive::autonomousTravelledCm(drive::LEFT) +
            drive::autonomousTravelledCm(drive::RIGHT)) * 0.5f;
}

float headingDeg() {
    const float differentialCm = drive::autonomousTravelledCm(drive::LEFT) -
                                 drive::autonomousTravelledCm(drive::RIGHT);
    return differentialCm * 10.0f / cfg::TRACK_WIDTH_MM * 180.0f / PI *
           cfg::TURN_ANGLE_CORRECTION;
}

Result finish(bool success, const char *why) {
    drive::brake();
    reason = why;
    stage = success ? Stage::Complete : Stage::Failed;
    return success ? Result::Done : Result::Failed;
}

void enter(Stage next, uint32_t nowMs) {
    if (next != Stage::CenterBarrierEnd && next != Stage::BarrierExtra &&
        next != Stage::CenterFinish) drive::brake();
    stage = next;
    stageSinceMs = nowMs;
    stageStartCm = distanceCm();
    stableActive = false;
    branchSeen = false;
    if (!line_follow::start(nowMs, false)) {
        finish(false, "program: line sensor not ready");
        return;
    }
    Serial.printf("program: %s, delivery %u/%u\n", STAGE_NAMES[static_cast<unsigned>(stage)],
                  deliveries, cfg::PROGRAM_DELIVERY_COUNT);
    switch (stage) {
        case Stage::Grip:
            actuators::setPulse(actuators::Claw, cfg::PROGRAM_CLAW_GRIP_US);
            break;
        case Stage::Raise:
            actuators::setPulse(actuators::ClawLift, cfg::PROGRAM_LIFT_UP_US);
            break;
        case Stage::Lower:
            actuators::setPulse(actuators::ClawLift, cfg::PROGRAM_LIFT_DOWN_US);
            break;
        case Stage::Release:
            actuators::setPulse(actuators::Claw, cfg::PROGRAM_CLAW_RELEASE_US);
            break;
        default:
            break;
    }
}

bool stable(bool condition, uint32_t nowMs, uint32_t durationMs) {
    if (!condition) {
        stableActive = false;
        return false;
    }
    if (!stableActive) {
        stableSinceMs = nowMs;
        stableActive = true;
    }
    return nowMs - stableSinceMs >= durationMs;
}

void straight(float speed, float targetHeading, float dt) {
    const float correction = constrain((targetHeading - headingDeg()) * cfg::PROGRAM_HEADING_KP,
                                       -cfg::PROGRAM_TURN_SPEED, cfg::PROGRAM_TURN_SPEED);
    drive::autonomousTank(speed + correction, speed - correction, dt);
}

bool turnTo(float target, uint32_t nowMs, float dt) {
    const float error = target - headingDeg();
    if (fabsf(error) <= cfg::PROGRAM_ANGLE_TOLERANCE_DEG) return true;
    if (nowMs - stageSinceMs >= cfg::PROGRAM_TURN_TIMEOUT_MS) {
        finish(false, "program: turn timeout, check encoders");
        return false;
    }
    const float speed = constrain(fabsf(error) * cfg::PROGRAM_HEADING_KP,
                                  12.0f, cfg::PROGRAM_TURN_SPEED);
    const float turn = error > 0.0f ? speed : -speed;
    drive::autonomousTank(turn, -turn, dt);
    return false;
}

void follow(uint32_t nowMs, float dt, bool reverse = false) {
    if (line_follow::step(nowMs, dt, false, reverse) == line_follow::Result::Failed) {
        finish(false, line_follow::stopReason());
    }
}

bool servoArrived(actuators::ServoId id, float pulse, uint32_t nowMs) {
    return stable(fabsf(actuators::pulse(id) - pulse) < 1.0f,
                   nowMs, cfg::PROGRAM_SERVO_SETTLE_MS);
}

void seekJunction(uint32_t eyes, uint32_t marker, Stage next, uint32_t nowMs, float dt) {
    const bool onMarker = (eyes & marker) == marker;
    if (!junctionArmed) {
        if (eyes != 0 && !onMarker) junctionArmed = true;
        straight(cfg::PROGRAM_FORWARD_SPEED, mainHeading, dt);
        return;
    }
    if (onMarker && !stableActive) {
        mainHeading = headingDeg();
        featureStartCm = distanceCm();
    }
    if (stable(onMarker, nowMs, cfg::PROGRAM_SENSOR_STABLE_MS)) {
        enter(next, nowMs);
    } else if (onMarker) {
        straight(cfg::PROGRAM_FORWARD_SPEED, mainHeading, dt);
    } else {
        follow(nowMs, dt);
    }
}

void runBranch(uint32_t eyes, Stage next, uint32_t nowMs, float dt) {
    if (eyes != 0) branchSeen = true;
    if (branchSeen && eyes == 0 && !stableActive) featureStartCm = distanceCm();
    if (stable(branchSeen && eyes == 0, nowMs, cfg::PROGRAM_END_LINE_MS)) {
        enter(next, nowMs);
        return;
    }
    if (eyes == 0) {
        if (!branchSeen && nowMs - stageSinceMs >= cfg::LINE_LOST_STOP_MS) {
            finish(false, "program: branch line not found");
            return;
        }
        straight(cfg::PROGRAM_FORWARD_SPEED, branchHeading, dt);
    } else {
        follow(nowMs, dt);
    }
}

bool backedToJunction() {
    return stageStartCm - distanceCm() >=
           branchDistanceCm - cfg::PROGRAM_DISTANCE_TOLERANCE_CM;
}

}  // namespace

bool start(uint32_t nowMs) {
    if (!line_follow::start(nowMs, false)) {
        reason = "program: line sensor not ready";
        return false;
    }
    // Stop any manual servo rate before taking ownership of the claw.
    actuators::setClawLiftRate(0.0f);
    actuators::nudgeClaw(0.0f);
    if (!actuators::setPulse(actuators::Claw, actuators::pulse(actuators::Claw)) ||
        !actuators::setPulse(actuators::ClawLift, actuators::pulse(actuators::ClawLift))) {
        reason = "program: claw servo not ready";
        return false;
    }
    deliveries = 0;
    junctionArmed = false;
    mainHeading = headingDeg();
    reason = "";
    enter(Stage::WaitStart, nowMs);
    return stage != Stage::Failed;
}

void stop() {
    drive::brake();
    actuators::setPulse(actuators::Claw, actuators::pulse(actuators::Claw));
    actuators::setPulse(actuators::ClawLift, actuators::pulse(actuators::ClawLift));
    stage = Stage::Idle;
}

Result step(uint32_t nowMs, float dt) {
    if (stage == Stage::Complete) return Result::Done;
    if (stage == Stage::Failed || stage == Stage::Idle) return Result::Failed;
    if (stage != Stage::WaitStart && nowMs - stageSinceMs >= cfg::PROGRAM_STAGE_TIMEOUT_MS) {
        return finish(false, "program: stage timeout, check line and encoders");
    }
    const uint32_t eyes = line_follow::mask();
    switch (stage) {
        case Stage::WaitStart: {
            drive::brake();
            const bool oneEye = eyes != 0 && (eyes & (eyes - 1)) == 0;
            if (stable(eyes == 0x1f || oneEye, nowMs, cfg::PROGRAM_SENSOR_STABLE_MS)) {
                enter(Stage::SeekBarrier, nowMs);
            }
            break;
        }
        case Stage::SeekBarrier:
            seekJunction(eyes, 0x07, Stage::CenterBarrier, nowMs, dt);
            break;
        case Stage::SeekPickup:
            seekJunction(eyes, 0x0f, Stage::CenterPickup, nowMs, dt);
            break;
        case Stage::CenterBarrier:
        case Stage::CenterPickup:
            // The sensor row reaches the junction before the axle does.
            if (distanceCm() - featureStartCm >= cfg::LINE_SENSOR_TO_AXLE_MM / 10.0f) {
                enter(stage == Stage::CenterBarrier ? Stage::TurnBarrier : Stage::TurnPickup,
                      nowMs);
            } else {
                straight(cfg::PROGRAM_FORWARD_SPEED, mainHeading, dt);
            }
            break;
        case Stage::TurnBarrier:
        case Stage::TurnPickup:
            if (turnTo(mainHeading + cfg::PROGRAM_BRANCH_TURN_DEG, nowMs, dt)) {
                const Stage next = stage == Stage::TurnBarrier ? Stage::RunBarrier
                                                               : Stage::RunPickup;
                branchHeading = headingDeg();
                branchStartCm = distanceCm();
                enter(next, nowMs);
            }
            break;
        case Stage::RunBarrier:
            runBranch(eyes, Stage::CenterBarrierEnd, nowMs, dt);
            break;
        case Stage::CenterBarrierEnd:
            if (distanceCm() - featureStartCm >= cfg::LINE_SENSOR_TO_AXLE_MM / 10.0f) {
                enter(Stage::BarrierExtra, nowMs);
            } else {
                straight(cfg::PROGRAM_FORWARD_SPEED, branchHeading, dt);
            }
            break;
        case Stage::BarrierExtra:
            if (nowMs - stageSinceMs >= cfg::PROGRAM_BARRIER_EXTRA_MS) {
                branchDistanceCm = distanceCm() - branchStartCm;
                enter(Stage::ReverseBarrier, nowMs);
            } else {
                straight(cfg::PROGRAM_FORWARD_SPEED, branchHeading, dt);
            }
            break;
        case Stage::ReverseBarrier:
            if (backedToJunction()) enter(Stage::RestoreBarrierHeading, nowMs);
            else straight(-cfg::PROGRAM_FORWARD_SPEED, branchHeading, dt);
            break;
        case Stage::RestoreBarrierHeading:
            if (turnTo(mainHeading, nowMs, dt)) {
                junctionArmed = false;
                enter(Stage::SeekPickup, nowMs);
            }
            break;
        case Stage::RunPickup:
            runBranch(eyes, Stage::AlignPickup, nowMs, dt);
            break;
        case Stage::AlignPickup: {
            const float targetCm = featureStartCm +
                (cfg::LINE_SENSOR_TO_AXLE_MM - cfg::PROGRAM_CLAW_TO_AXLE_MM) / 10.0f;
            const float errorCm = targetCm - distanceCm();
            if (fabsf(errorCm) <= cfg::PROGRAM_DISTANCE_TOLERANCE_CM) {
                branchDistanceCm = distanceCm() - branchStartCm;
                enter(Stage::Grip, nowMs);
            } else {
                straight(errorCm > 0.0f ? cfg::PROGRAM_FORWARD_SPEED : -cfg::PROGRAM_FORWARD_SPEED,
                         branchHeading, dt);
            }
            break;
        }
        case Stage::Grip:
            if (servoArrived(actuators::Claw, cfg::PROGRAM_CLAW_GRIP_US, nowMs)) {
                enter(Stage::Raise, nowMs);
            }
            break;
        case Stage::Raise:
            if (servoArrived(actuators::ClawLift, cfg::PROGRAM_LIFT_UP_US, nowMs)) {
                enter(Stage::TurnDrop, nowMs);
            }
            break;
        case Stage::TurnDrop:
            if (turnTo(branchHeading + cfg::PROGRAM_DROP_TURN_DEG, nowMs, dt)) {
                enter(Stage::Lower, nowMs);
            }
            break;
        case Stage::Lower:
            if (servoArrived(actuators::ClawLift, cfg::PROGRAM_LIFT_DOWN_US, nowMs)) {
                enter(Stage::Release, nowMs);
            }
            break;
        case Stage::Release:
            if (servoArrived(actuators::Claw, cfg::PROGRAM_CLAW_RELEASE_US, nowMs)) {
                enter(Stage::RestorePickupHeading, nowMs);
            }
            break;
        case Stage::RestorePickupHeading:
            if (turnTo(branchHeading, nowMs, dt)) enter(Stage::ReversePickup, nowMs);
            break;
        case Stage::ReversePickup:
            if (backedToJunction()) {
                enter(Stage::RestoreMainHeading, nowMs);
            } else if (eyes == 0) {
                straight(-cfg::PROGRAM_FORWARD_SPEED, branchHeading, dt);
            } else {
                follow(nowMs, dt, true);
            }
            break;
        case Stage::RestoreMainHeading:
            if (turnTo(mainHeading, nowMs, dt)) {
                ++deliveries;
                junctionArmed = false;
                enter(deliveries >= cfg::PROGRAM_DELIVERY_COUNT ? Stage::Finish
                                                               : Stage::SeekPickup, nowMs);
            }
            break;
        case Stage::Finish:
            if (!junctionArmed) {
                if (eyes != 0 && (eyes & 0x0f) != 0x0f) junctionArmed = true;
                straight(cfg::PROGRAM_FORWARD_SPEED, mainHeading, dt);
            } else if (eyes == 0 || eyes == 0x1f) {
                if (!stableActive || featureMask != eyes) {
                    stableActive = false;
                    featureMask = eyes;
                    featureStartCm = distanceCm();
                    mainHeading = headingDeg();
                }
                if (stable(true, nowMs, eyes == 0 ? cfg::PROGRAM_END_LINE_MS
                                                 : cfg::LINE_FINISH_BAR_MS)) {
                    enter(Stage::CenterFinish, nowMs);
                } else {
                    straight(cfg::PROGRAM_FORWARD_SPEED, mainHeading, dt);
                }
            } else {
                stableActive = false;
                follow(nowMs, dt);
            }
            break;
        case Stage::CenterFinish:
            if (distanceCm() - featureStartCm >= cfg::LINE_SENSOR_TO_AXLE_MM / 10.0f) {
                return finish(true, "program: 3 deliveries and finish reached");
            } else {
                straight(cfg::PROGRAM_FORWARD_SPEED, mainHeading, dt);
            }
            break;
        default:
            break;
    }
    return stage == Stage::Failed ? Result::Failed : Result::Running;
}

const char *stopReason() { return reason; }

}  // namespace program
