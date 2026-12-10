#include "stream.hpp"
#include "window.hpp"

namespace {
void require(bool condition) {
    if (!condition)
        throw std::runtime_error("Streaming invariant failed");
}
}

int main() {
    using namespace rt_of;
    const cv::Size size(80, 64);
    WindowAccumulator accumulator(size, 13);
    require(!accumulator.add(1, 2, 100));
    auto edges = accumulator.add(3, 4, 113);
    require(edges && edges->at<uint8_t>(2, 1) == 255 &&
            edges->at<uint8_t>(4, 3) == 255);
    require(!accumulator.add(1, 2, 114));
    accumulator.reset();
    require(!accumulator.add(1, 2, 10));

    BoundedQueue<int> queue(1);
    require(queue.push(1, true) && queue.push(2, true));
    queue.close();
    require(queue.dropped() == 1 && queue.pop() == 2 && !queue.pop());

    Pipeline pipeline(size.width, size.height);
    Stream stream(pipeline, 1);
    uint64_t sequence = 0;
    stream.run([&](Stream& source) {
        for (uint64_t i = 1; i <= 20; ++i) {
            Edges input = cv::Mat::zeros(size, CV_8U);
            input(cv::Rect(25, 16, 20, 20)).setTo(255);
            require(source.submit({i, i * 13, Timing::Clock::now(), 0, i == 11}, std::move(input)));
        }
    }, [&](const FlowFrame& frame) {
        require(frame.stamp.sequence == ++sequence && frame.stamp.timestamp_us == sequence * 13);
        require(frame.flow.type() == CV_32FC2 && frame.flow.size() == size);
        return true;
    });
    require(sequence == 20 && stream.dropped() == 0);

    Stream cancelled(pipeline, 1);
    cancelled.run([&](Stream& source) {
        for (uint64_t i = 1; i <= 100; ++i)
            if (!source.submit({i, i, Timing::Clock::now()}, cv::Mat::zeros(size, CV_8U)))
                return;
        throw std::runtime_error("Cancellation failed to unblock the producer");
    }, [](const FlowFrame&) { return false; });

    Stream errored(pipeline, 1);
    try {
        errored.run([](Stream&) { throw std::logic_error("source error"); },
                    [](const FlowFrame&) { return true; });
        throw std::runtime_error("Expected source error");
    } catch (const std::logic_error&) {
    }
}
