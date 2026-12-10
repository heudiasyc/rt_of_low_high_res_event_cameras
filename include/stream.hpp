#pragma once

#include "pipeline.hpp"
#include "timing.hpp"

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <exception>
#include <functional>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <thread>
#include <utility>

namespace rt_of {

struct FrameStamp {
    uint64_t sequence = 0;
    uint64_t timestamp_us = 0;
    Timing::Clock::time_point deadline;
    double processing_ms = 0;
    bool discontinuity = false;
};

struct FlowFrame {
    FrameStamp stamp;
    cv::Mat flow;
    Timing::Clock::time_point completed;
};

template<class T>
class BoundedQueue {
public:
    explicit BoundedQueue(size_t capacity) : capacity_(capacity) {
        if (!capacity)
            throw std::invalid_argument("Queue capacity must be positive");
    }

    bool push(T data, bool latest = false) {
        {
            std::unique_lock lock(mutex_);
            if (!latest)
                changed_.wait(lock, [&] { return closed_ || queue_.size() < capacity_; });
            if (closed_)
                return false;
            if (queue_.size() == capacity_) {
                queue_.pop_front();
                ++dropped_;
            }
            queue_.push_back(std::move(data));
        }
        changed_.notify_all();
        return true;
    }

    std::optional<T> pop() {
        std::unique_lock lock(mutex_);
        changed_.wait(lock, [&] { return closed_ || !queue_.empty(); });
        if (queue_.empty())
            return {};
        auto data = std::move(queue_.front());
        queue_.pop_front();
        lock.unlock();
        changed_.notify_all();
        return data;
    }

    void close(bool abort = false) {
        {
            std::lock_guard lock(mutex_);
            closed_ = true;
            if (abort)
                queue_.clear();
        }
        changed_.notify_all();
    }

    size_t dropped() const {
        std::lock_guard lock(mutex_);
        return dropped_;
    }

private:
    size_t capacity_;
    mutable std::mutex mutex_;
    std::condition_variable changed_;
    std::deque<T> queue_;
    bool closed_ = false;
    size_t dropped_ = 0;
};

class Stream {
public:
    using Source = std::function<void(Stream&)>;
    using Sink = std::function<bool(const FlowFrame&)>;

    Stream(Pipeline& pipeline, size_t capacity);
    // Each Stream owns one run and its queues.
    void run(const Source& source, const Sink& sink);
    bool submit(FrameStamp stamp, Edges edges, bool latest = false);
    bool wait_until(Timing::Clock::time_point deadline);
    bool stopped() const { return stopped_.load(); }
    size_t dropped() const { return edges_.dropped(); }
    void fail(std::exception_ptr error);

private:
    template<class T> struct Frame {
        FrameStamp stamp;
        T data;
    };

    void stop();

    Pipeline& pipeline_;
    BoundedQueue<Frame<Edges>> edges_;
    BoundedQueue<Frame<Pipeline::Planes>> filtered_, surfaces_;
    BoundedQueue<FlowFrame> output_;
    std::atomic<bool> stopped_{false};
    std::mutex state_mutex_;
    std::condition_variable state_changed_;
    std::exception_ptr error_;
};

} // namespace rt_of
