#include "options.hpp"
#include "report.hpp"
#include "window.hpp"

#include <metavision/sdk/base/events/event_cd.h>
#include <metavision/sdk/stream/camera.h>
#include <metavision/sdk/stream/cd.h>
#include <opencv2/highgui.hpp>

int main(int argc, char** argv) {
    try {
        const cv::CommandLineParser args(argc, argv, pipeline_keys +
            "{@window|15|Accumulation window in milliseconds}"
            "{duration|0.0|Maximum capture duration in seconds}");
        if (args.has("help")) {
            args.printMessage();
            return 0;
        }
        const int window_ms = args.get<int>(0);
        const int queue = args.get<int>("queue");
        const bool headless = args.get<bool>("headless");
        const auto duration = args.get<double>("duration");
        if (!args.check() || window_ms <= 0 || queue <= 0 || !std::isfinite(duration) || duration < 0)
            throw std::invalid_argument("Invalid capture options");

        auto camera = Metavision::Camera::from_first_available();
        const cv::Size size(camera.geometry().get_width(), camera.geometry().get_height());
        Pipeline pipeline(size.width, size.height, 2, 3);
        rt_of::Stream stream(pipeline, queue);
        rt_of::TimingReport report;
        const auto started = Timing::Clock::now();

        if (!headless)
            cv::namedWindow("EVK4 Optical Flow", cv::WINDOW_NORMAL);
        stream.run([&](rt_of::Stream& source) {
            rt_of::WindowAccumulator accumulator(size, uint64_t(window_ms) * 1000);
            int64_t previous = -1;
            uint64_t sequence = 0;
            bool discontinuity = false;
            auto capture = std::move(camera);
            capture.cd().add_callback([&](const Metavision::EventCD* begin, const Metavision::EventCD* end) {
                try {
                    for (auto ev = begin; ev != end && !source.stopped(); ++ev) {
                        if (ev->t < 0)
                            throw std::runtime_error("Negative camera timestamp");
                        if (ev->t < previous) {
                            discontinuity = true;
                            accumulator.reset();
                        }
                        previous = ev->t;
                        auto edges = accumulator.add(ev->x, ev->y, uint64_t(ev->t));
                        if (!edges)
                            continue;
                        const rt_of::FrameStamp stamp{++sequence, uint64_t(ev->t),
                                                      Timing::Clock::now(), 0, discontinuity};
                        if (!source.submit(stamp, std::move(*edges), true))
                            break;
                        discontinuity = false;
                    }
                } catch (...) {
                    source.fail(std::current_exception());
                }
            });
            if (!capture.start())
                throw std::runtime_error("Camera failed to start");
            const auto capture_start = Timing::Clock::now();
            while (capture.is_running() && !source.stopped() &&
                   (duration == 0 ||
                    std::chrono::duration<double>(Timing::Clock::now() - capture_start).count() < duration)) {
                source.wait_until(Timing::Clock::now() + std::chrono::milliseconds(10));
            }
            capture.stop();
        }, [&](const rt_of::FlowFrame& frame) {
            report.record(frame);
            if (headless)
                return true;
            if (!frame.flow.empty())
                cv::imshow("EVK4 Optical Flow", Pipeline::visualize(frame.flow));
            const int key = cv::waitKey(1);
            return key != 27 && key != 'q';
        });
        report.finish(started, stream.dropped());
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
