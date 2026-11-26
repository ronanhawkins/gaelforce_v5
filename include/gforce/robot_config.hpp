#pragma once
#include "main.h"
#include "gforce/link_hal.hpp"
#include "gflib/drivetrain.hpp"
#include "gflib/posesource.hpp"

extern pros:: MotorGroup leftMotors;
extern pros:: MotorGroup rightMotors;
extern pros::Controller controller;
extern pros::adi::DigitalOut solenoid;
//add other motors here, for example: extern pros::Motor armMotor;

// Rates the link and the control law run at. Separate on purpose, the pod
// leaves an 8ms listening window after each pose frame, so a reply has to be
// decided in single-digit milliseconds, while the PIDs want the 10ms tick the
// tuning was built on.
namespace tune {
    constexpr uint32_t kLoopMs = 10;

    // Divides kLoopMs exactly, so the service cadence sits at a fixed rate
    // instead of beating against the control tick. A 10ms poll would drift in
    // phase against the pod's own 10ms and the reply would eventually land on
    // top of its next frame -- flat counters for minutes, then a burst
    // 1ms, not 2: the reply's delay sweeps the whole grid as the clocks drift,
    // and at 2ms the late end of each cycle ran into the pod's next frame
    constexpr uint32_t kServiceMs = 1;

    // How much later than the fastest recent report one may be and still get
    // a reply. Must cover the 1ms service grid plus 1ms of millis
    // rounding, or the top of each clock-drift cycle trips kLinkDegraded
    constexpr uint32_t kStatusGuardMs = 2;

    // Frames must be flowing before anything drives. There is no local
    // odometry to fall back on
    constexpr uint32_t kLinkBeginTimeoutMs = 2000;
}

// The pod's side of the link. Declared in construction order: each holds
// references to the ones above it, and they all live in one translation unit
// so that order is defined rather than a static-init race
extern hal::V5Clock brainClock;
extern hal::V5Serial podLink;
extern hal::V5Drive driveOutput;
extern gflib::LinkPoseSource poseSource;
extern gflib::Drivetrain drivetrain;
extern hal::BrainStatusHook statusHook;

namespace link {
    // False skips the wait for frames in initialize(). Pair with a
    // NullStream podLink
    constexpr bool kPodFitted = true;

    // One poll of the link plus a guarded reply. For loops this code owns;
    // Drivetrain does the same thing itself between control ticks
    void service();
}
