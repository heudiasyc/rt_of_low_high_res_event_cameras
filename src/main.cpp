#include "options.hpp"
#include "report.hpp"
#include "window.hpp"
#include "rectification_h5.hpp"
#include <opencv2/highgui.hpp>
#include <opencv2/video/tracking.hpp>
#include <cmath>
#include <filesystem>

#include <H5Cpp.h>
#include <algorithm>
#include <chrono>
#include <cstdint>
#include <iostream>
#include <thread>
#include <vector>

int main(int argc, char** argv) {
    const cv::CommandLineParser args(argc, argv, pipeline_keys +
        "{@input||DSEC events.h5}"
        "{@window|25|Accumulation window in milliseconds}"
        "{width|640|Sensor width}"
        "{height|480|Sensor height}"
        "{denoise|-1|Minimum neighbours to retain an edge}"
        "{fill|-1|Minimum neighbours to fill a pixel}"
        "{calibration||Rectification HDF5 file}"
        "{rate|1.0|Replay speed, zero for unpaced replay}"
        "{duration|0.0|Maximum recording duration in seconds}"
        "{flow-dir||Write timestamped Middlebury .flo files into an existing directory}");
    if (args.has("help") || argc < 2) {
        args.printMessage();
        return argc < 2 ? 1 : 0;
    }

    try {
        const int width = args.get<int>("width");
        const int height = args.get<int>("height");
        const int queue = args.get<int>("queue");
        const int nd = args.get<int>("denoise");
        const int nf = args.get<int>("fill");
        constexpr hsize_t chunk = 1 << 20;
        const auto input = args.get<std::string>(0);
        const auto window_ms = args.get<int>(1);
        const auto rate = args.get<double>("rate");
        const auto duration = args.get<double>("duration");
        const auto calibration = args.get<std::string>("calibration");
        const auto headless = args.get<bool>("headless");
        const auto flow_dir = args.get<std::string>("flow-dir");
        if (!args.check() || input.empty() || window_ms <= 0 || width <= 0 || height <= 0 || queue <= 0 ||
            !std::isfinite(rate) || rate < 0 || !std::isfinite(duration) || duration < 0)
            throw std::invalid_argument("Invalid replay options");
        if (!flow_dir.empty() && !std::filesystem::is_directory(flow_dir))
            throw std::invalid_argument("Flow output directory must already exist");

        using Clock = Timing::Clock;
        Pipeline pipeline(width, height, nd, nf);
        rt_of::Stream stream(pipeline, queue);
        const auto started = Clock::now();
        rt_of::TimingReport report;
        if (!headless) cv::namedWindow("Standalone Optical Flow", cv::WINDOW_NORMAL);
        stream.run([&](rt_of::Stream& source) {
            uint64_t window_us = uint64_t(window_ms) * 1000;

            H5::H5File file(input, H5F_ACC_RDONLY);
            auto dx = file.openDataSet("/events/x");
            auto dy = file.openDataSet("/events/y");
            auto dt = file.openDataSet("/events/t");

            auto dp = file.openDataSet("/events/p");
            const cv::Mat rectification = calibration.empty() ? cv::Mat() :
                rt_of_ros2::load_rectification_h5(calibration, width, height);
            hsize_t total = 0;
            if (dt.getSpace().getSimpleExtentNdims() != 1)
                throw std::runtime_error("Expected a one-dimensional timestamp dataset");
            dt.getSpace().getSimpleExtentDims(&total);

            for (auto* dataset : {&dx, &dy, &dp}) {
                const auto space = dataset->getSpace();
                hsize_t size = 0;
                if (space.getSimpleExtentNdims() != 1 ||
                    space.getSimpleExtentDims(&size) != 1 || size != total)
                    throw std::runtime_error("Event dataset lengths differ");
            }

            std::vector<uint8_t> p(chunk);
            std::vector<uint16_t> x(chunk), y(chunk);
            std::vector<uint64_t> t(chunk);

            rt_of::WindowAccumulator accumulator({width, height}, window_us);
            uint64_t first = 0, previous = 0, sequence = 0;
            bool finished = false, initialized = false;
            auto wall_start = Clock::now();
            for (hsize_t offset = 0; offset < total && !finished && !source.stopped();) {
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

                read(dp, p.data(), H5::PredType::NATIVE_UINT8);

                for (hsize_t i = 0; i < count; ++i) {
                    if (i % 4096 == 0 && source.stopped())
                        return;
                    if (!initialized) {
                        first = t[i];
                        wall_start = Clock::now();
                        initialized = true;
                    }

                    if (t[i] < previous)
                        throw std::runtime_error("Unordered event timestamps");
                    previous = t[i];
                    if (duration > 0 && (t[i] - first) / 1e6 >= duration) {
                        finished = true;
                        break;
                    }
                    if (p[i] > 1)
                        throw std::runtime_error("Expected DSEC polarity 0 or 1");
                    if (x[i] >= width || y[i] >= height)
                        continue;

                    const cv::Point point = rectification.empty()
                        ? cv::Point(x[i], y[i])
                        : rectification.at<cv::Point>(y[i], x[i]);
                    auto edges = accumulator.add(point.x, point.y, t[i]);
                    if (!edges)
                        continue;

                    auto deadline = Clock::now();
                    if (rate > 0) {
                        const auto elapsed = std::chrono::duration<double>((t[i] - first) / (1e6 * rate));
                        const auto horizon = std::chrono::duration<double>(Clock::time_point::max() - wall_start);
                        if (elapsed >= horizon)
                            throw std::runtime_error("Replay deadline exceeds clock range");
                        deadline = wall_start + std::chrono::duration_cast<Clock::duration>(elapsed);
                        if (!source.wait_until(deadline))
                            return;
                    }
                    if (!source.submit({++sequence, t[i], deadline}, std::move(*edges)))
                        return;
                }
                offset += count;
            }
        }, [&](const rt_of::FlowFrame& frame) {
            report.record(frame);
            if (!frame.flow.empty()) {
                if (!flow_dir.empty()) {
                    const auto filename = std::filesystem::path(flow_dir) /
                        (std::to_string(frame.stamp.timestamp_us) + ".flo");
                    if (std::filesystem::exists(filename) ||
                        !cv::writeOpticalFlow(filename.string(), frame.flow))
                        throw std::runtime_error("Cannot write flow: " + filename.string());
                }
                if (!headless)
                    cv::imshow("Standalone Optical Flow", Pipeline::visualize(frame.flow));
            }
            const int key = headless ? -1 : cv::waitKey(1);
            return key != 27 && key != 'q';
        });
        report.finish(started, stream.dropped());
    } catch (const H5::Exception& e) {
        std::cerr << e.getDetailMsg() << std::endl;
        return 1;
    } catch (const std::exception& e) {
        std::cerr << e.what() << std::endl;
        return 1;
    }

    return 0;
}
