#include "gforce/brain_graphics/kenneth.hpp"
#include "pros/screen.hpp"

namespace kenneth {
    void draw(int x, int y) {
        // copy_area takes a non-const buffer
        pros::screen::copy_area(x, y, x + kWidth - 1, y + kHeight - 1, 
            const_cast<uint32_t*>(kPixels), kWidth);
    }
}
