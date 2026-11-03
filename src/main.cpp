#include "main.h"
#include <cstdio>
#include "gforce/gaelforce.hpp"

namespace start_position {
    // left auton
    float l_X = 0;
    float l_Y = 0;
    float l_H = 0;
    // right auton
    float r_X = 0;
    float r_Y = 0;
    float r_H = 0;
    // skills
    float s_X = 0;
    float s_Y = 0;
    float s_H = 0;
    // starting x position (-72 to 72) (inches), right is positive, left is negative
    // starting y position (-72 to 72) (inches), away is positive, closer is negative
    // starting heading (-180 to 180) (degrees), 0 is facing away from driver
    // 0,0,0 is center of field, facing away from driver
}

// Where the screen's RESET POSE button puts the robot
namespace bench_reset {
    constexpr float kX = 0;
    constexpr float kY = 0;
    constexpr float kH = 0;
}

namespace {
    // Runs on whichever loop owns the link, never the screen task
    void servePoseReset() {
        if (!screen::takePoseReset()) return;

        // setPose blocks for up to 250ms; don't let the motors hold their
        // last command for all of it
        driveOutput.setLeft(0);
        driveOutput.setRight(0);

        // A deliberate tap overrides a latched fault that would make setPose refuse
        drivetrain.clearFault();
        screen::poseResetDone(drivetrain.setPose(bench_reset::kX, bench_reset::kY, bench_reset::kH));
    }

    const char* reasonFor(gflib::MotionStatus st) {
        switch (st) {
            case gflib::MotionStatus::PoseUnhealthy: return "LINK LOST - pose not trusted";
            case gflib::MotionStatus::TimedOut:      return "MOTION TIMED OUT";
            case gflib::MotionStatus::Cancelled:     return "MOTION CANCELLED";
            default:                                 return "MOTION FAILED";
        }
    }

    gflib::MotionState wireState(gflib::MotionStatus st) {
        switch (st) {
            case gflib::MotionStatus::Running:       return gflib::MotionState::Running;
            case gflib::MotionStatus::Settled:       return gflib::MotionState::Settled;
            // Reaching a chain radius is a real exit; the wire has no word for it
            case gflib::MotionStatus::EarlyExit:     return gflib::MotionState::Settled;
            case gflib::MotionStatus::TimedOut:      return gflib::MotionState::TimedOut;
            case gflib::MotionStatus::Cancelled:     return gflib::MotionState::Cancelled;
            case gflib::MotionStatus::PoseUnhealthy: return gflib::MotionState::PoseUnhealthy;
        }
        return gflib::MotionState::Idle;
    }

    // Tells the pod how the routine ended, so dying on a stale pose doesn't
    // look the same as finishing
    struct ReportOnExit {
        ~ReportOnExit() {
            statusHook.setMotionState(drivetrain.faulted()
                                          ? wireState(drivetrain.faultStatus())
                                          : gflib::MotionState::Idle);
        }
    };
}

// forward declarations for the routines called from autonomous()
void matchLeft();
void matchRight();
void skills();

// initialize function. This is the first function that runs when the program starts
void initialize() {
    // Lets every blocking gflib call keep answering the pod mid-motion
    drivetrain.setServiceHook(&statusHook);

    // Wait for pose frames to start arriving
    if (!link::kPodFitted) {
        screen::setInitFault("NO POD FITTED - auton will not drive");
    } else if (!podLink.begin()) {
        screen::setInitFault("RS-485 PORT FAILED - check ports::RS485");
    } else if (!drivetrain.begin(tune::kLinkBeginTimeoutMs)) {
        screen::setInitFault("NO POSE FRAMES - check the pod and the RS-485 wiring");
    } else {
        screen::setInitFault(nullptr);
    }

    screen::start();
}

// runs when robot is disabled. Keeps the link serviced so the pod sees
// kDisabled and the screen's pose stays fresh
void disabled() {
    while (true) {
        link::service();
        servePoseReset();
        pros::delay(tune::kServiceMs);
    }
}

//runs after initialize if connected to competition control
void competition_initialize() {
    screen::pause(true);
    mode::runSelector();
    screen::pause(false);
}

//auton
void autonomous() {
    // Enabling can kill competition_initialize() before it unpauses
    screen::pause(false);

    // A tap left over from disabled must not reseed mid routine
    screen::takePoseReset();

    // Retry the link in case the pod came up late
    for (int i = 0; i < 3; ++i) {
        initialize();
        pros::delay(50);
        link::service();
    }
    drivetrain.clearFault();
    screen::setRunFault(nullptr);

    switch (mode::selected) {
        case mode::Auton::MATCH_LEFT:  matchLeft();  break;
        case mode::Auton::MATCH_RIGHT: matchRight(); break;
        case mode::Auton::SKILLS:      skills();     break;
    }

    //check for fault
    if (drivetrain.faulted()) {
        static char buf[64];
        const uint32_t at = drivetrain.faultedAtMotion();
        const char* why = reasonFor(drivetrain.faultStatus());

        // 0 means the fault came from setPose, before any motion ran
        if (at == 0) std::snprintf(buf, sizeof(buf), "%s (pose set)", why);
        else         std::snprintf(buf, sizeof(buf), "%s at motion %lu",
                                   why, static_cast<unsigned long>(at));
        screen::setRunFault(buf);
    }
}

namespace {
using gflib::operator""_r;

void routine(gflib::real x, gflib::real y, gflib::real h) {
    ReportOnExit reportWhenDone;

    // Parked while the pod echoes the reset, then one Running for the drive
    statusHook.setMotionState(gflib::MotionState::Idle);
    drivetrain.setPose(x, y, h);

    statusHook.setMotionState(gflib::MotionState::Running);
    drivetrain.moveToPoint(-48.0_r, -24.0_r, 2000, 8.0_r);   // chained
    drivetrain.moveToPoint(-24.0_r, -12.0_r, 2000);          // ends the chain
    drivetrain.driveDistance(-12.0_r, 1500);
    drivetrain.turnToHeading(90.0_r, 1200);
    drivetrain.moveToPose(36.0_r, 24.0_r, 45.0_r, 3000);
}
}

void matchLeft()  { routine(start_position::l_X, start_position::l_Y, start_position::l_H); }
void matchRight() { routine(start_position::r_X, start_position::r_Y, start_position::r_H); }
void skills()     { routine(start_position::s_X, start_position::s_Y, start_position::s_H); }

//driver control
void opcontrol() {
    screen::pause(false);   // same as autonomous()

    drivetrain.clearFault();
    statusHook.setMotionState(gflib::MotionState::Idle);

    uint32_t lastDriveMs = pros::millis();

    while (true) {
        // The link is polled far faster than the drive is commanded
        link::service();
        servePoseReset();

        const uint32_t now = pros::millis();
        if (now - lastDriveMs >= tune::kLoopMs) {
            lastDriveMs = now;

            // get joystick positions
            int leftY = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
            int rightX = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);
            // move the chassis with arcade drive, shaped by gflib's curve
            drivetrain.arcadeCurved(leftY, rightX);

            // Latched
            if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) {
                solenoid.set_value(true);
            } else if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B)) {
                solenoid.set_value(false);
            }
        }

        pros::delay(tune::kServiceMs);
    }
}
