#pragma once
#include "main.h"
#include "pros/serial.h"   // generic serial lives in apix, not api.h
#include "gflib/drivetrain.hpp"
#include "gflib/hal.hpp"
#include "gflib/link.hpp"
#include "gflib/posesource.hpp"

// This Brain's side of gflib's HAL. It owns motion control and NOTHING else:
// there is no IMU and no rotation sensor on this board, so the RS-485 link to
// the sensor pod is the only source of pose there is. Everything here is a
// transport.

namespace hal {

struct PoseSnapshot {
    gflib::Pose pose{};
    bool healthy = false;
    uint32_t ageMs = 0;

    // For the diagnostics page
    bool haveReport = false;
    gflib::PoseReport report{};
    gflib::LinkStats stats{};
    bool bootIdChanged = false;
    bool poseSetPending = false;

    // What the reply guard has been doing
    uint32_t repliesSent = 0;
    uint32_t declinedLate = 0;
    uint32_t writesRefused = 0;
    int32_t lastLateMs = 0;
};

void publishSnapshot(const PoseSnapshot& s);
PoseSnapshot readSnapshot();

class V5Clock : public gflib::IClock {
    public:
        uint32_t millisNow() const override;
        void sleepMs(uint32_t ms) override;
};

// Generic serial over a smart port. The port stops speaking the smart-device
// protocol the moment pros::Serial claims it, so the port must carry nothing
// else -- see ports::RS485.
class V5Serial : public gflib::IByteStream {
    public:
        // Records the port only: enabling it during static init, before the
        // kernel is up, is a data abort
        explicit V5Serial(std::uint8_t port) : port_(port) {}

        // Claims the port and sets the baud. Until then read/write move nothing
        bool begin();

        size_t read(uint8_t* dst, size_t cap) override;

        // All or nothing, never partial.
        //
        // IByteStream permits a short write, but half of a frame on a
        // half-duplex bus is worse than none: the pod has to resync past the
        // fragment, and its resyncBytes counter climbing is what Gate A
        // watches for. The pod's own Rs485Stream::write refuses the same way,
        // so both ends fail identically.
        size_t write(const uint8_t* src, size_t len) override;

    private:
        std::uint8_t port_;
        bool enabled_ = false;
};

// Stands in for V5Serial while no pod is fitted. Nothing ever arrives, so the
// pose source never links: driver control still drives, but every auton
// motion faults on an unhealthy pose rather than steering on a blank one
class NullStream : public gflib::IByteStream {
    public:
        bool begin() { return true; }
        size_t read(uint8_t*, size_t) override { return 0; }
        size_t write(const uint8_t*, size_t) override { return 0; }
};

// Volts in, millivolts out. gflib works in volts because that is what a
// motion controller can reason about; V5 motors take millivolts.
class V5Drive : public gflib::IDriveOutput {
    public:
        V5Drive(pros::MotorGroup& left, pros::MotorGroup& right);

        void setLeft(double volts) override;
        void setRight(double volts) override;

        // What was last commanded, for the BrainStatus the pod weights its
        // MCL with. A ToF return taken while parked and one taken mid-slam
        // are not the same measurement, and this is how the pod tells them
        // apart
        double lastLeftVolts() const { return lastLeft_; }
        double lastRightVolts() const { return lastRight_; }

    private:
        pros::MotorGroup& left_;
        pros::MotorGroup& right_;
        double lastLeft_ = 0.0;
        double lastRight_ = 0.0;
};

// Sends BrainStatus REACTIVELY: only ever in response to a PoseReport that has
// just been decoded, never on a timer of its own.
//
// One differential pair is one collision domain. The pod free-runs at 100Hz
// and leaves a listening window after each of its own transmissions; a second
// free-running 100Hz transmitter on the same pair drifts in phase against it
// and eventually lands on top of the pod's next frame. That failure is flat
// error counters for minutes, then a burst, then flat again -- the hardest
// possible signature to attribute after the fact.
class BrainStatusHook : public gflib::IServiceHook {
    public:
        BrainStatusHook(gflib::LinkPoseSource& source, gflib::IClock& clock,
                        const V5Drive& drive, uint32_t guardMs);

        // Runs on the motion task between control ticks. Drivetrain has
        // already called source.update() by the time this is entered, so this
        // only decides whether to answer -- it must not update, set a pose or
        // touch Drivetrain

        void onService() override { send(); publish(); }

        // Copies the current pose and link health into the shared snapshot
        void publish() const;

        // The guarded reply, also called from loops we own ourselves.
        // Returns false when it declined to send or the write was refused
        bool send();

        void setMotionState(gflib::MotionState state) { state_ = state; }

    private:
        gflib::LinkPoseSource& source_;
        gflib::IClock& clock_;
        const V5Drive& drive_;
        uint32_t guardMs_;
        gflib::MotionState state_ = gflib::MotionState::Idle;

        // The report last answered, by pod timestamp. The guard spans two
        // service slices, so without this a report could get a second reply
        // that lands in the pod's next tick
        uint32_t repliedToMs_ = 0;
        bool haveReplied_ = false;

        // Diagnostics. A late report counts once, not once per slice
        uint32_t repliesSent_ = 0;
        uint32_t declinedLate_ = 0;
        uint32_t writesRefused_ = 0;
        int32_t lastLateMs_ = 0;
        uint32_t lateCountedMs_ = 0;
        bool haveLateCounted_ = false;

        // How much later this report is than the fastest recent one.
        // Updates the running minimum as it goes
        int32_t lateMs(uint32_t nowMs);

        // Arrival minus pod stamp is constant apart from delivery delay, so
        // its minimum is a good tick's delay. Windowed because the crystals
        // drift ~0.1ms/s and an all-time minimum goes stale
        static constexpr uint32_t kOffsetWindowMs = 1000;
        uint32_t minOffsetMs_ = 0;
        uint32_t prevMinOffsetMs_ = 0;
        bool haveMinOffset_ = false;
        bool havePrevMinOffset_ = false;
        uint32_t windowStartMs_ = 0;
        uint16_t bootId_ = 0;
};

}  // namespace hal
