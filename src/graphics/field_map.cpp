#include "gforce/brain_graphics/field_map.hpp"   // adjust to your layout
#include "pros/screen.hpp"
#include <cmath>

namespace map {
    // layout constants — internal to this file now
    constexpr int    MAP_X0   = 250;
    constexpr int    MAP_Y0   = 20;
    constexpr int    MAP_SIZE = 200;
    constexpr double FIELD_IN = 144.0;
    constexpr double SCALE    = MAP_SIZE / FIELD_IN;

    // internal helper — not in the header, file-private
    static void fieldToScreen(double fx, double fy, int& sx, int& sy) {
        sx = MAP_X0 + (int)((fx + 72.0) * SCALE);
        sy = MAP_Y0 + (int)((72.0 - fy) * SCALE);   // flip y
    }

    void drawField() {
        pros::screen::set_pen(pros::Color::white);
        pros::screen::draw_rect(MAP_X0, MAP_Y0, MAP_X0 + MAP_SIZE, MAP_Y0 + MAP_SIZE);

        pros::screen::set_pen(0x303030);
        for (int i = 1; i < 6; i++) {
            int g = (int)(i * 24 * SCALE);
            pros::screen::draw_line(MAP_X0 + g, MAP_Y0, MAP_X0 + g, MAP_Y0 + MAP_SIZE);
            pros::screen::draw_line(MAP_X0, MAP_Y0 + g, MAP_X0 + MAP_SIZE, MAP_Y0 + g);
        }
    }

    // The robot as last drawn, so it can be painted out
    static bool robotDrawn = false;
    static int lastSx, lastSy, lastHx, lastHy;

    static void robotPixels(const gflib::Pose& pose, int& sx, int& sy, int& hx, int& hy) {
        fieldToScreen(pose.x, pose.y, sx, sy);
        double r = pose.thetaDeg * M_PI / 180.0;
        hx = sx + (int)(14 * std::sin(r));
        hy = sy - (int)(14 * std::cos(r));
    }

    void invalidate() { robotDrawn = false; }

    void updateRobot(const gflib::Pose& pose) {
        int sx, sy, hx, hy;
        robotPixels(pose, sx, sy, hx, hy);
        if (robotDrawn && sx == lastSx && sy == lastSy && hx == lastHx && hy == lastHy) return;

        // Paint the old robot out and restore the grid under it, rather than
        // clearing the map, so nothing flashes
        if (robotDrawn) {
            pros::screen::set_pen(pros::Color::black);
            pros::screen::fill_circle(lastSx, lastSy, 5);
            pros::screen::draw_line(lastSx, lastSy, lastHx, lastHy);
        }
        drawField();

        pros::screen::set_pen(pros::Color::red);
        pros::screen::fill_circle(sx, sy, 5);
        pros::screen::draw_line(sx, sy, hx, hy);

        lastSx = sx; lastSy = sy; lastHx = hx; lastHy = hy;
        robotDrawn = true;
    }

    void drawRobot(const gflib::Pose& pose) {
        int sx, sy;
        fieldToScreen(pose.x, pose.y, sx, sy);

        pros::screen::set_pen(pros::Color::red);
        pros::screen::fill_circle(sx, sy, 5);

        double r = pose.thetaDeg * M_PI / 180.0;
        int hx = sx + (int)(14 * std::sin(r));
        int hy = sy - (int)(14 * std::cos(r));
        pros::screen::draw_line(sx, sy, hx, hy);
    }
}