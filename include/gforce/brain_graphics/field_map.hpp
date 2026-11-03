#pragma once
#include "gflib/pose.hpp"   // needed: drawRobot's signature uses gflib::Pose

namespace map {
    void drawField();
    void drawRobot(const gflib::Pose& pose);

    // Redraws the robot only if it moved a pixel. Call invalidate() after
    // anything paints over the map
    void updateRobot(const gflib::Pose& pose);
    void invalidate();
}
