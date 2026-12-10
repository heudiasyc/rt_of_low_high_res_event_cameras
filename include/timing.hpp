#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <vector>

class Timing {
public:
    using Clock = std::chrono::steady_clock;

    void record(double processing_ms, double lag_ms) {
        processing_.push_back(processing_ms);
        lag_.push_back(lag_ms);
    }

    void report(std::ostream& out) {
        if (processing_.empty())
            return;
        out << " | Processing p95: " << percentile(processing_)
            << " ms | Output lag p95: " << percentile(lag_) << " ms";
        processing_.clear();
        lag_.clear();
    }

    static double milliseconds(Clock::duration elapsed) {
        return std::chrono::duration<double, std::milli>(elapsed).count();
    }

private:
    static double percentile(std::vector<double>& values) {
        const auto rank = static_cast<size_t>(std::ceil(0.95 * values.size())) - 1;
        auto at = values.begin() + rank;
        std::nth_element(values.begin(), at, values.end());
        return *at;
    }

    std::vector<double> processing_, lag_;
};
