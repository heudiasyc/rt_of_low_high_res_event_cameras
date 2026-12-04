#include "pipeline.hpp"

#include <H5Cpp.h>
#include <algorithm>
#include <chrono>
#include <cstdint>
#include <iostream>
#include <thread>
#include <vector>

int main(int argc, char** argv) {
    if (argc < 2) {
        std::cerr << "Usage: rt_of_standalone events.h5 [window_ms]\n";
        return 1;
    }

    try {
        constexpr int width = 640;
        constexpr int height = 480;
        constexpr hsize_t chunk = 8000000;

        int window_ms = argc > 2 ? std::stoi(argv[2]) : 25;
        if (window_ms <= 0)
            throw std::runtime_error("Window must be positive");

        uint64_t window_us = uint64_t(window_ms) * 1000;

        H5::H5File file(argv[1], H5F_ACC_RDONLY);
        auto dx = file.openDataSet("/events/x");
        auto dy = file.openDataSet("/events/y");
        auto dt = file.openDataSet("/events/t");

        hsize_t total;
        dt.getSpace().getSimpleExtentDims(&total);

        std::vector<uint16_t> x(chunk), y(chunk);
        std::vector<uint64_t> t(chunk);

        Pipeline pipeline(width, height);
        cv::Mat edges = cv::Mat::zeros(height, width, CV_8UC1);

        uint64_t first = 0, start = 0;
        bool initialized = false, window_open = false;
        size_t frames = 0;

        using Clock = std::chrono::steady_clock;
        auto wall_start = Clock::now();
        auto fps_start = Clock::now();
        double pipeline_total_ms = 0.0;

        cv::namedWindow("Standalone Optical Flow", cv::WINDOW_NORMAL);

        for (hsize_t offset = 0; offset < total;) {
            hsize_t count = std::min(chunk, total - offset);
            H5::DataSpace memory(1, &count);

            auto read = [&](H5::DataSet& ds, void* buffer,
                            const H5::DataType& type) {
                auto space = ds.getSpace();
                space.selectHyperslab(H5S_SELECT_SET, &count, &offset);
                ds.read(buffer, type, memory, space);
            };

            read(dx, x.data(), H5::PredType::NATIVE_UINT16);
            read(dy, y.data(), H5::PredType::NATIVE_UINT16);
            read(dt, t.data(), H5::PredType::NATIVE_UINT64);

            for (hsize_t i = 0; i < count; ++i) {
                if (!initialized) {
                    first = t[i];
                    wall_start = Clock::now();
                    fps_start = wall_start;
                    initialized = true;
                }

                if (!window_open) {
                    start = t[i];
                    window_open = true;
                }

                if (x[i] < width && y[i] < height)
                    edges.ptr<uint8_t>(y[i])[x[i]] = 255;

                if (t[i] - start < window_us)
                    continue;

                auto due = wall_start +
                    std::chrono::microseconds(t[i] - first);

                std::this_thread::sleep_until(due);

                auto perf_start = Clock::now();
                auto flow = pipeline.process(edges);
                double elapsed_ms =
                    std::chrono::duration<double, std::milli>(
                        Clock::now() - perf_start).count();

                if (!flow.empty()) {
                    cv::imshow("Standalone Optical Flow",
                               Pipeline::visualize(flow));

                    pipeline_total_ms += elapsed_ms;

                    if (++frames % 100 == 0) {
                        auto now = Clock::now();
                        double seconds =
                            std::chrono::duration<double>(
                                now - fps_start).count();

                        std::cout << "Frames: " << frames
                                  << " | FPS: " << 100.0 / seconds
                                  << " | Pipeline mean: "
                                  << pipeline_total_ms / 100.0
                                  << " ms" << std::endl;

                        fps_start = now;
                        pipeline_total_ms = 0.0;
                    }
                }

                edges.setTo(0);
                window_open = false;

                int key = cv::waitKey(1);
                if (key == 27 || key == 'q')
                    return 0;
            }

            offset += count;
        }

        std::cout << "Finished. Frames: " << frames << std::endl;
        cv::waitKey(0);

    } catch (const H5::Exception& e) {
        std::cerr << e.getDetailMsg() << std::endl;
        return 1;
    } catch (const std::exception& e) {
        std::cerr << e.what() << std::endl;
        return 1;
    }

    return 0;
}
