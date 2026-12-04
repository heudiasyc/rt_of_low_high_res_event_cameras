#include <chrono>
#include "pipeline.hpp"

#include <metavision/sdk/stream/camera.h>
#include <metavision/sdk/stream/cd.h>

#include <metavision/sdk/base/events/event_cd.h>

#include <iostream>
#include <mutex>
#include <cstdint>

int main(int argc, char** argv) {
    try {
        int window_ms = argc > 1 ? std::stoi(argv[1]) : 15;

        if (window_ms <= 0)
            throw std::runtime_error("Invalid accumulation window");

        auto camera = Metavision::Camera::from_first_available();

        int width = camera.geometry().get_width();
        int height = camera.geometry().get_height();

        std::cout << "Camera: " << width << "x" << height
                  << ", window: " << window_ms << " ms\n";

        Pipeline pipeline(width, height, 2, 3);

        cv::Mat edges = cv::Mat::zeros(height, width, CV_8UC1);
        cv::Mat pending;

        std::mutex mutex;
        int64_t start = -1;
        size_t frames = 0;
        using Clock = std::chrono::steady_clock;
        auto fps_start = Clock::now();
        double total_ms = 0.0;

        camera.cd().add_callback(
            [&](const Metavision::EventCD* begin,
                const Metavision::EventCD* end) {

                for (auto ev = begin; ev != end; ++ev) {
                    if (start < 0 || ev->t < start) {
                        start = ev->t;
                        edges.setTo(0);
                    }

                    if (ev->x < width && ev->y < height)
                        edges.ptr<uint8_t>(ev->y)[ev->x] = 255;

                    if (ev->t - start >= int64_t(window_ms) * 1000) {
                        {
                            std::lock_guard<std::mutex> lock(mutex);
                            pending = edges.clone();
                        }

                        edges.setTo(0);
                        start = -1;
                    }
                }
            });

        cv::namedWindow("EVK4 Optical Flow", cv::WINDOW_NORMAL);
        cv::namedWindow("EVK4 Events", cv::WINDOW_NORMAL);

        if (!camera.start())
            throw std::runtime_error("Camera failed to start");

        try {
            while (camera.is_running()) {
                cv::Mat frame;

                {
                    std::lock_guard<std::mutex> lock(mutex);
                    std::swap(frame, pending);
                }

                if (!frame.empty()) {
                    auto perf_start = Clock::now();
                    auto flow = pipeline.process(frame);
                    double elapsed_ms =
                        std::chrono::duration<double, std::milli>(
                            Clock::now() - perf_start).count();

                    cv::imshow("EVK4 Events", frame);

                    if (!flow.empty()) {
                        cv::imshow("EVK4 Optical Flow",
                                   Pipeline::visualize(flow));

                        total_ms += elapsed_ms;

                        if (++frames % 100 == 0) {
                            auto now = Clock::now();
                            double seconds =
                                std::chrono::duration<double>(
                                    now - fps_start).count();

                            std::cout
                                << "Frames: " << frames
                                << " | FPS: " << 100.0 / seconds
                                << " | Pipeline mean: "
                                << total_ms / 100.0 << " ms"
                                << std::endl;

                            fps_start = now;
                            total_ms = 0.0;
                        }
                    }
                }

                int key = cv::waitKey(1);
                if (key == 27 || key == 'q')
                    break;
            }
        } catch (...) {
            camera.stop();
            throw;
        }

        camera.stop();
        cv::destroyAllWindows();

    } catch (const std::exception& e) {
        std::cerr << e.what() << std::endl;
        return 1;
    }

    return 0;
}
