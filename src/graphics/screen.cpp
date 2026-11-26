#include "gforce/brain_graphics/screen.hpp"
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include "gforce/brain_graphics/field_map.hpp"
#include "gforce/brain_graphics/kenneth.hpp"
#include "gforce/brain_graphics/logo.hpp"
#include "gforce/brain_graphics/logo_large.hpp"
#include "gforce/link_hal.hpp"   // pulls in main.h

namespace screen {
namespace {
    // Screen only. A stale pose still stops auton motions with these off
    constexpr bool kShowLink = true;           // "LINK: ok/BAD  age" line
    constexpr bool kShowNoPoseFrames = false;  // "NO POSE FRAMES" error

    // Bench testing: resets pose and stops LINK:BAD error
    constexpr bool kShowPoseReset = true;

    // Layout. The map sits right of x 250, stop everything before then
    constexpr int kTextX = 5;
    constexpr int kTextRight = 243;
    constexpr int kRowY[] = {4, 26, 48, 70, 92};
    constexpr int kRowH = 22;
    constexpr int kFaultY = 114;

    constexpr int kResetX0 = 10;
    constexpr int kResetY0 = 130;
    constexpr int kResetX1 = 200;
    constexpr int kResetY1 = 165;

    constexpr int kLogoX = 5;
    constexpr int kLogoY = 169;

    constexpr int kDiagRowH = 15;
    constexpr int kDiagRows = 11;
    constexpr int kDiagRightX = 248;

    constexpr uint32_t kFrameMs = 50;
    constexpr uint32_t kResetMsgMs = 2000;   // how long the outcome stays up

    // Fast-changing numbers repaint slower than the frame, or the repaint flickers.
    constexpr uint32_t kLinkRowMs = 250;
    constexpr uint32_t kKennethTextMs = 250;
    constexpr uint32_t kDiagMs = 250;

    volatile bool paused = false;
    const char* volatile initFault = nullptr;
    const char* volatile runFault = nullptr;
    volatile bool resetRequested = false;
    const char* volatile resetMsg = nullptr;
    volatile uint32_t resetMsgMs = 0;

    // Text that repaints only when it changes.
    struct TextRow {
        // area of icon/text, cleared before repaint
        int x0, y0, x1, y1;
        pros::text_format_e_t font = pros::E_TEXT_MEDIUM;
        int dx = kTextX, dy = 0;
        char shown[64] = {};
        bool valid = false;

        void show(pros::Color colour, const char* fmt, ...) {
            char now[sizeof(shown)];
            va_list args;
            va_start(args, fmt);
            std::vsnprintf(now, sizeof(now), fmt, args);
            va_end(args);
            if (valid && std::strcmp(now, shown) == 0) return;

            pros::screen::set_pen(pros::Color::black);
            pros::screen::fill_rect(x0, y0, x1, y1);
            pros::screen::set_pen(colour);
            pros::screen::print(font, x0 + dx, y0 + dy, "%s", now);
            std::strcpy(shown, now);
            valid = true;
        }

        void invalidate() { valid = false; }
    };

    TextRow mainRow(int i) { return TextRow{0, kRowY[i], kTextRight, kRowY[i] + kRowH - 1}; }

    TextRow diagRow(int x0, int x1, int i) {
        const int y = 4 + i * kDiagRowH;
        return TextRow{x0, y, x1, y + kDiagRowH - 1, pros::E_TEXT_SMALL};
    }

    bool inside(const pros::screen_touch_status_s_t& t, int x0, int y0, int x1, int y1) {
        return t.x >= x0 && t.x <= x1 && t.y >= y0 && t.y <= y1;
    }

    const char* yesNo(bool b) { return b ? "yes" : "no"; }
    const char* okBad(bool b) { return b ? "ok" : "BAD"; }
    unsigned long ul(uint32_t v) { return static_cast<unsigned long>(v); }

    // A dead IMU must not read as a level robot
    bool tiltValid(const hal::PoseSnapshot& s) {
        return s.haveReport && (s.report.flags & gflib::PoseFlags::kImuOk);
    }

    // Tapping the logo steps through the pages in this order
    enum class Page { Main, Kenneth, Diag, Logo };

    Page next(Page p) {
        switch (p) {
            case Page::Main:    return Page::Kenneth;
            case Page::Kenneth: return Page::Diag;
            case Page::Diag:    return Page::Logo;
            case Page::Logo:    return Page::Main;
        }
        return Page::Main;
    }

    bool hasResetButton(Page p) {
        return kShowPoseReset && (p == Page::Main || p == Page::Kenneth);
    }

    void drawDiag(TextRow* left, TextRow* right, const hal::PoseSnapshot& snap,
                  const char* fault, uint32_t framesPerSec, uint32_t repliesPerSec,
                  uint32_t now) {
        const gflib::PoseReport& r = snap.report;
        const gflib::LinkStats& st = snap.stats;
        const uint16_t f = r.flags;
        using namespace gflib::PoseFlags;
        const pros::Color w = pros::Color::white;

        left[0].show(snap.healthy ? w : pros::Color::red, "LINK %s  age %lums",
                     okBad(snap.healthy), ul(snap.ageMs));
        left[1].show(w, "odom x %.1f y %.1f h %.1f",
                     r.odomXInches, r.odomYInches, r.odomThetaDegrees);
        left[2].show(w, "mcl  x %.1f y %.1f h %.1f", r.xInches, r.yInches, r.thetaDegrees);
        left[3].show(w, "conf %.2f  bootId %u", r.confidence, static_cast<unsigned>(r.bootId));
        left[4].show(w, "vel %.1f %.1f in/s  w %.0f d/s",
                     r.vxInchesPerSec, r.vyInchesPerSec, r.omegaDegPerSec);
        left[5].show(w, "imu %s  vert %s  horiz %s",
                     okBad(f & kImuOk), okBad(f & kVertPodOk), okBad(f & kHorizPodOk));
        left[6].show(w, "mcl converged %s  pod hears us %s",
                     yesNo(f & kMclConverged), yesNo(!(f & kLinkDegraded)));
        left[7].show(w, "pod rebooted %s  set pending %s",
                     yesNo(snap.bootIdChanged), yesNo(snap.poseSetPending));
        left[8].show(w, "battery %.0f%%", pros::battery::get_capacity());
        if (tiltValid(snap)) {
            left[9].show(w, "tip %.1f deg  %.0f d/s", r.tiltDegrees, r.tiltRateDegPerSec);
        } else {
            left[9].show(w, "tip no imu");
        }
        left[10].show(pros::Color::red, "%s", fault != nullptr ? fault : "");

        right[0].show(w, "frames %lu  (%lu/s)", ul(st.framesDecoded), ul(framesPerSec));
        right[1].show(w, "crc %lu  resync %lu", ul(st.crcErrors), ul(st.resyncBytes));
        right[2].show(w, "dropped %lu  ooo %lu", ul(st.droppedFrames), ul(st.outOfOrderFrames));
        right[3].show(w, "ver %lu  len %lu  unk %lu", ul(st.versionMismatches),
                      ul(st.lengthErrors), ul(st.unknownTypes));
        right[4].show(w, "replies %lu  (%lu/s)", ul(snap.repliesSent), ul(repliesPerSec));
        right[5].show(w, "declined late %lu", ul(snap.declinedLate));
        right[6].show(w, "write refused %lu", ul(snap.writesRefused));
        right[7].show(w, "lateness %ld ms", static_cast<long>(snap.lastLateMs));
        right[8].show(w, "pod clock %lu ms", ul(r.timestampMs));
        right[9].show(w, "brain clock %lu ms", ul(now));
    }

    // Whatever is cleared stays black until redrawn, so static parts go up
    // once per full repaint and each readout repaints only its own area
    void run() {
        TextRow rowX = mainRow(0), rowY = mainRow(1), rowH = mainRow(2), rowLink = mainRow(3);
        TextRow rowTip = mainRow(4);
        TextRow rowFault{0, kFaultY, kTextRight, kResetY0 - 2, pros::E_TEXT_SMALL};
        // Inside the button's frame, which is never cleared
        TextRow rowReset{kResetX0 + 1, kResetY0 + 1, kResetX1 - 1, kResetY1 - 1,
                         pros::E_TEXT_MEDIUM, 11, 8};
        TextRow diagL[kDiagRows], diagR[kDiagRows];
        for (int i = 0; i < kDiagRows; ++i) {
            diagL[i] = diagRow(0, kTextRight, i);
            diagR[i] = diagRow(kDiagRightX, 479, i);
        }

        Page page = Page::Main;
        bool repaint = true;
        bool lastHealthy = false;
        uint32_t linkRowMs = 0;
        uint32_t tipRowMs = 0;
        uint32_t slowTextMs = 0;
        int32_t lastPresses = -1;

        uint32_t rateMs = pros::millis();
        uint32_t rateFrames = 0, rateReplies = 0;
        uint32_t framesPerSec = 0, repliesPerSec = 0;

        while (true) {
            pros::delay(kFrameMs);
            if (paused) {
                repaint = true;
                continue;
            }

            // By press count, not state: a held finger would act every frame
            const pros::screen_touch_status_s_t t = pros::screen::touch_status();
            const bool tap = lastPresses >= 0 && t.press_count != lastPresses;
            lastPresses = t.press_count;

            const bool onLogo = inside(t, kLogoX, kLogoY, kLogoX + logo::kWidth - 1,
                                       kLogoY + logo::kHeight - 1);
            if (tap && (page == Page::Logo || onLogo)) {
                page = next(page);
                repaint = true;
            } else if (tap && hasResetButton(page) &&
                       inside(t, kResetX0, kResetY0, kResetX1, kResetY1)) {
                resetRequested = true;
            }

            const uint32_t now = pros::millis();
            if (repaint) {
                pros::screen::erase();
                if (page == Page::Logo) logo_large::draw();
                else                    logo::drawLogo(kLogoX, kLogoY);
                if (page == Page::Kenneth) {
                    kenneth::draw(480 - kenneth::kWidth, (240 - kenneth::kHeight) / 2);
                }
                if (page == Page::Main) map::invalidate();
                if (hasResetButton(page)) {
                    pros::screen::set_pen(pros::Color::white);
                    pros::screen::draw_rect(kResetX0, kResetY0, kResetX1, kResetY1);
                }
                for (TextRow* r : {&rowX, &rowY, &rowH, &rowLink, &rowTip, &rowFault, &rowReset}) {
                    r->invalidate();
                }
                for (int i = 0; i < kDiagRows; ++i) {
                    diagL[i].invalidate();
                    diagR[i].invalidate();
                }
                slowTextMs = now - kDiagMs;
                repaint = false;
            }

            if (page == Page::Logo) continue;

            const hal::PoseSnapshot snap = hal::readSnapshot();
            const gflib::Pose p = snap.pose;

            if (now - rateMs >= 1000) {
                framesPerSec = snap.stats.framesDecoded - rateFrames;
                repliesPerSec = snap.repliesSent - rateReplies;
                rateFrames = snap.stats.framesDecoded;
                rateReplies = snap.repliesSent;
                rateMs = now;
            }

            const char* fault = runFault;
            if (fault == nullptr && kShowNoPoseFrames) fault = initFault;

            if (page == Page::Diag) {
                if (now - slowTextMs >= kDiagMs) {
                    slowTextMs = now;
                    drawDiag(diagL, diagR, snap, fault, framesPerSec, repliesPerSec, now);
                }
                continue;
            }

            if (page == Page::Main || now - slowTextMs >= kKennethTextMs) {
                slowTextMs = now;
                rowX.show(pros::Color::white, "X: %.1f", p.x);
                rowY.show(pros::Color::white, "Y: %.1f", p.y);
                rowH.show(pros::Color::white, "H: %.1f", p.thetaDeg);

                // A stale pose looks exactly like a stationary robot
                if (kShowLink && (!rowLink.valid || snap.healthy != lastHealthy ||
                                  now - linkRowMs >= kLinkRowMs)) {
                    rowLink.show(pros::Color::white, "LINK: %s  age %lums",
                                 snap.healthy ? "ok " : "BAD", ul(snap.ageMs));
                    lastHealthy = snap.healthy;
                    linkRowMs = now;
                }

                if (!rowTip.valid || now - tipRowMs >= kLinkRowMs) {
                    if (tiltValid(snap)) {
                        rowTip.show(pros::Color::white, "TIP: %.1f  %.0f d/s",
                                    snap.report.tiltDegrees, snap.report.tiltRateDegPerSec);
                    } else {
                        rowTip.show(pros::Color::white, "TIP: no imu");
                    }
                    tipRowMs = now;
                }
            }

            if (page == Page::Main) {
                map::updateRobot(p);
                rowFault.show(pros::Color::red, "%s", fault != nullptr ? fault : "");
            }

            if (kShowPoseReset) {
                const char* msg = resetMsg;
                if (msg != nullptr && now - resetMsgMs >= kResetMsgMs) msg = nullptr;
                if (resetRequested) msg = "RESETTING...";
                rowReset.show(pros::Color::white, "%s", msg != nullptr ? msg : "RESET POSE");
            }
        }
    }
}  // namespace

void start() {
    static bool started = false;
    if (started) return;
    started = true;
    pros::Task task(run, "screen");
}

void pause(bool p) { paused = p; }
void setInitFault(const char* msg) { initFault = msg; }
void setRunFault(const char* msg) { runFault = msg; }

bool takePoseReset() {
    if (!resetRequested) return false;
    resetRequested = false;
    return true;
}

void poseResetDone(bool ok) {
    resetMsg = ok ? "RESET OK" : "RESET FAILED";
    resetMsgMs = pros::millis();
}
}  // namespace screen
