#include "gforce/brain_graphics/logo.hpp"
#include "gforce/brain_graphics/logo_large.hpp"
#include "pros/screen.hpp"

namespace logo {
    void drawLogo(int x, int y) {
        // copy_area takes a non-const buffer
        pros::screen::copy_area(x, y, x + kWidth - 1, y + kHeight - 1,
                                const_cast<uint32_t*>(kPixels), kWidth);
    }
}

namespace logo_large {
    void draw() {
        const int x = (480 - kWidth) / 2;
        const int y = (240 - kHeight) / 2;
        pros::screen::copy_area(x, y, x + kWidth - 1, y + kHeight - 1,
                                const_cast<uint32_t*>(kPixels), kWidth);
    }
}
