#pragma once

#include "stream.hpp"

namespace rt_of {

class TimingReport {
public:
    void record(const FlowFrame& frame) {
        ++windows_;
        if (frame.flow.empty())
            return;
        ++frames_;
        timing_.record(frame.stamp.processing_ms,
                       Timing::milliseconds(frame.completed - frame.stamp.deadline));
        if (frames_ % 100 == 0) {
            std::cout << "Frames: " << frames_;
            timing_.report(std::cout);
            std::cout << '\n';
        }
    }

    void finish(Timing::Clock::time_point started, size_t dropped) {
        const double seconds = std::chrono::duration<double>(Timing::Clock::now() - started).count();
        std::cout << "Finished. Frames: " << frames_ << " | Windows: " << windows_
                  << " | Dropped: " << dropped << " | FPS: " << frames_ / seconds;
        timing_.report(std::cout);
        std::cout << '\n';
    }

private:
    Timing timing_;
    size_t frames_ = 0, windows_ = 0;
};

} // namespace rt_of
