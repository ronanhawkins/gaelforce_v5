#include "gforce/link_hal.hpp"
#include "gflib/util.hpp"

namespace hal {

// clock

uint32_t V5Clock::millisNow() const { return pros::millis(); }

void V5Clock::sleepMs(uint32_t ms) {
    pros::delay(ms);
}

// serial

bool V5Serial::begin() {
    if (enabled_) return true;
    if (pros::c::serial_enable(port_) == PROS_ERR) return false;
    if (pros::c::serial_set_baudrate(port_, static_cast<std::int32_t>(gflib::kLinkBaud)) ==
        PROS_ERR) {
        return false;
    }
    enabled_ = true;
    return true;
}

size_t V5Serial::read(uint8_t* dst, size_t cap) {
    if (!enabled_ || cap == 0) return 0;
    const std::int32_t n = pros::c::serial_read(port_, dst, static_cast<std::int32_t>(cap));

    // PROS_ERR on a failed read. Zero is a normal answer under IByteStream,
    // not an error, so a failure and an empty buffer report the same thing
    return n > 0 ? static_cast<size_t>(n) : 0;
}

size_t V5Serial::write(const uint8_t* src, size_t len) {
    if (!enabled_ || len == 0) return 0;

    const std::int32_t free = pros::c::serial_get_write_free(port_);
    if (free < 0 || static_cast<size_t>(free) < len) return 0;

    // serial_write takes a non-const buffer it never modifies
    const std::int32_t n = pros::c::serial_write(port_, const_cast<std::uint8_t*>(src),
                                                 static_cast<std::int32_t>(len));
    return n > 0 ? static_cast<size_t>(n) : 0;
}

// drive

V5Drive::V5Drive(pros::MotorGroup& left, pros::MotorGroup& right)
    : left_(left), right_(right) {}

namespace {
constexpr double kMaxVolts = 12.0;
constexpr double kMilliVoltsPerVolt = 1000.0;

std::int32_t toMilliVolts(double volts) {
    const double v = gflib::clamp(static_cast<gflib::real>(volts),
                                  static_cast<gflib::real>(-kMaxVolts),
                                  static_cast<gflib::real>(kMaxVolts));
    return static_cast<std::int32_t>(v * kMilliVoltsPerVolt);
}
}  // namespace

void V5Drive::setLeft(double volts) {
    lastLeft_ = volts;
    left_.move_voltage(toMilliVolts(volts));
}

void V5Drive::setRight(double volts) {
    lastRight_ = volts;
    right_.move_voltage(toMilliVolts(volts));
}

// pose snapshot

namespace {
PoseSnapshot g_snapshot;
}

void publishSnapshot(const PoseSnapshot& s) { g_snapshot = s; }
PoseSnapshot readSnapshot() { return g_snapshot; }

// brain status

BrainStatusHook::BrainStatusHook(gflib::LinkPoseSource& source, gflib::IClock& clock,
                                 const V5Drive& drive, uint32_t guardMs)
    : source_(source), clock_(clock), drive_(drive), guardMs_(guardMs) {}

void BrainStatusHook::publish() const {
    PoseSnapshot s;
    const uint32_t nowMs = clock_.millisNow();

    s.pose = source_.getPose();
    s.healthy = source_.healthy(nowMs);
    s.ageMs = source_.ageMs(nowMs);

    s.haveReport = source_.haveReport();
    s.report = source_.lastReport();
    s.stats = source_.stats();
    s.bootIdChanged = source_.bootIdChanged();
    s.poseSetPending = source_.poseSetPending();

    s.repliesSent = repliesSent_;
    s.declinedLate = declinedLate_;
    s.writesRefused = writesRefused_;
    s.lastLateMs = lastLateMs_;

    publishSnapshot(s);
}

int32_t BrainStatusHook::lateMs(uint32_t nowMs) {
    const gflib::PoseReport& rep = source_.lastReport();

    // A rebooted pod restarts its clock and shifts the offset arbitrarily
    if (rep.bootId != bootId_) {
        bootId_ = rep.bootId;
        haveMinOffset_ = false;
        havePrevMinOffset_ = false;
        windowStartMs_ = nowMs;
    }

    if (gflib::linkElapsedMs(nowMs, windowStartMs_) >= kOffsetWindowMs) {
        prevMinOffsetMs_ = minOffsetMs_;
        havePrevMinOffset_ = haveMinOffset_;
        haveMinOffset_ = false;
        windowStartMs_ = nowMs;
    }

    // Unsigned throughout: the clocks are unrelated, so only differences
    // between offsets mean anything
    const uint32_t arrivedMs = nowMs - source_.ageMs(nowMs);
    const uint32_t offsetMs = arrivedMs - rep.timestampMs;
    if (!haveMinOffset_ || static_cast<int32_t>(offsetMs - minOffsetMs_) < 0) {
        minOffsetMs_ = offsetMs;
        haveMinOffset_ = true;
    }

    uint32_t bestMs = minOffsetMs_;
    if (havePrevMinOffset_ && static_cast<int32_t>(prevMinOffsetMs_ - bestMs) < 0) {
        bestMs = prevMinOffsetMs_;
    }

    return static_cast<int32_t>((nowMs - rep.timestampMs) - bestMs);
}

bool BrainStatusHook::send() {
    if (!source_.haveReport()) return false;

    const uint32_t nowMs = clock_.millisNow();

    // ageMs() counts from our read, which misses the 2ms service grid and
    // the port's own delivery delay.
    const uint32_t reportMs = source_.lastReport().timestampMs;
    const int32_t late = lateMs(nowMs);

    // One reply per report, identified by its pod timestamp
    if (haveReplied_ && reportMs == repliedToMs_) return false;

    if (late > static_cast<int32_t>(guardMs_)) {
        if (!haveLateCounted_ || reportMs != lateCountedMs_) {
            ++declinedLate_;
            lateCountedMs_ = reportMs;
            haveLateCounted_ = true;
        }
        return false;
    }
    lastLateMs_ = late;

    gflib::BrainStatus s;
    s.timestampMs = nowMs;
    s.leftVolts = static_cast<float>(drive_.lastLeftVolts());
    s.rightVolts = static_cast<float>(drive_.lastRightVolts());
    s.motionState = static_cast<uint8_t>(state_);

    uint16_t flags = 0;
    const bool disabled = pros::competition::is_disabled();
    if (disabled) flags |= gflib::BrainFlags::kDisabled;
    else if (pros::competition::is_autonomous()) flags |= gflib::BrainFlags::kAutonomous;
    else flags |= gflib::BrainFlags::kDriverControl;
    s.flags = flags;

    // A refused write may retry next slice while the guard allows it
    if (!source_.sendStatus(s)) {
        ++writesRefused_;
        return false;
    }
    ++repliesSent_;
    repliedToMs_ = reportMs;
    haveReplied_ = true;
    return true;
}

}  // namespace hal
