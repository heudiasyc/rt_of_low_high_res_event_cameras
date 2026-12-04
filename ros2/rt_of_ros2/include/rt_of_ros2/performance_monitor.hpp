#pragma once

#include <chrono>
#include <cmath>
#include <cstdint>
#include <rclcpp/rclcpp.hpp>

class PerformanceMonitor {
public:
    using Clock = std::chrono::steady_clock;

    void record(double ms) {
        ++samples_;
        ++total_frames_;
        sum_ += ms;
        sum_sq_ += ms * ms;
    }

    void report(
        const rclcpp::Logger& logger,
        const char* name,
        uint64_t received,
        uint64_t skipped = 0)
    {
        auto now = Clock::now();
        double elapsed =
            std::chrono::duration<double>(now - start_).count();

        if (elapsed < 5.0)
            return;

        double mean = samples_ ? sum_ / samples_ : 0.0;

        double variance = samples_
            ? sum_sq_ / samples_ - mean * mean
            : 0.0;

        double stddev = std::sqrt(
            variance > 0.0 ? variance : 0.0);

        RCLCPP_WARN(
            logger,
            "[PERF_%s] received=%llu published=%llu "
            "skipped=%llu fps=%.2f avg_ms=%.3f std_ms=%.3f",
            name,
            static_cast<unsigned long long>(received),
            static_cast<unsigned long long>(total_frames_),
            static_cast<unsigned long long>(skipped),
            samples_ / elapsed,
            mean,
            stddev);

        samples_ = 0;
        sum_ = 0.0;
        sum_sq_ = 0.0;
        start_ = now;
    }

private:
    Clock::time_point start_ = Clock::now();

    uint64_t samples_ = 0;
    uint64_t total_frames_ = 0;

    double sum_ = 0.0;
    double sum_sq_ = 0.0;
};
