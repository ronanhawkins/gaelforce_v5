#pragma once

// The Brain screen
namespace screen {
    // Starts the screen task
    void start();

    // Stops the screen drawing while the auton selector is on
    void pause(bool paused);

    // A fault to show in red.
    void setInitFault(const char* msg);
    void setRunFault(const char* msg);

    bool takePoseReset();
    void poseResetDone(bool ok);
}
