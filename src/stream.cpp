#include "stream.hpp"

#include <vector>

namespace rt_of {

Stream::Stream(Pipeline& pipeline, size_t capacity)
    : pipeline_(pipeline), edges_(capacity), filtered_(capacity),
      surfaces_(capacity), output_(capacity) {}

bool Stream::submit(FrameStamp stamp, Edges edges, bool latest) {
    return edges_.push({stamp, std::move(edges)}, latest);
}

bool Stream::wait_until(Timing::Clock::time_point deadline) {
    std::unique_lock lock(state_mutex_);
    return !state_changed_.wait_until(lock, deadline, [this] { return stopped(); });
}

void Stream::stop() {
    {
        std::lock_guard lock(state_mutex_);
        stopped_ = true;
    }
    state_changed_.notify_all();
    edges_.close(true);
    filtered_.close(true);
    surfaces_.close(true);
    output_.close(true);
}

void Stream::fail(std::exception_ptr error) {
    {
        std::lock_guard lock(state_mutex_);
        if (!error_)
            error_ = error;
    }
    stop();
}

void Stream::run(const Source& source, const Sink& sink) {
    std::vector<std::thread> workers;
    workers.reserve(4);
    auto launch = [&](auto work) {
        workers.emplace_back([this, work = std::move(work)] {
            try {
                work();
            } catch (...) {
                fail(std::current_exception());
            }
        });
    };
    try {
        launch([&] {
            source(*this);
            edges_.close();
        });
        launch([&] {
            while (auto frame = edges_.pop()) {
                const auto started = Timing::Clock::now();
                auto result = pipeline_.denoise(frame->data);
                frame->stamp.processing_ms += Timing::milliseconds(Timing::Clock::now() - started);
                if (!filtered_.push({frame->stamp, std::move(result)}))
                    break;
            }
            filtered_.close();
        });
        launch([&] {
            while (auto frame = filtered_.pop()) {
                const auto started = Timing::Clock::now();
                auto result = pipeline_.distance(frame->data);
                frame->stamp.processing_ms += Timing::milliseconds(Timing::Clock::now() - started);
                if (!surfaces_.push({frame->stamp, std::move(result)}))
                    break;
            }
            surfaces_.close();
        });
        launch([&] {
            std::optional<uint64_t> previous;
            while (auto frame = surfaces_.pop()) {
                if (frame->stamp.discontinuity ||
                    (previous && frame->stamp.sequence != *previous + 1))
                    pipeline_.reset();
                previous = frame->stamp.sequence;
                const auto started = Timing::Clock::now();
                auto result = pipeline_.flow(frame->data);
                const auto completed = Timing::Clock::now();
                frame->stamp.processing_ms += Timing::milliseconds(completed - started);
                if (!output_.push({frame->stamp, std::move(result), completed}))
                    break;
            }
            output_.close();
        });
        while (auto frame = output_.pop()) {
            if (!sink(*frame)) {
                stop();
                break;
            }
        }
    } catch (...) {
        fail(std::current_exception());
    }
    for (auto& worker : workers)
        worker.join();
    if (error_)
        std::rethrow_exception(error_);
}

} // namespace rt_of
