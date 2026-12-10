#pragma once

#include "pipeline.hpp"
#include <opencv2/core.hpp>
#include <flowfilter/gpu/flowfilter.h>
#include <cuda_runtime.h>
#include <memory>
#include <stdexcept>
#include <vector>

class OpticalFlow : public rt_of::FlowBackend {
public:
    OpticalFlow(int width, int height) : size_(width, height) { reset(); }

    void reset() override {
        filter_ = std::make_unique<flowfilter::gpu::PyramidalFlowFilter>(size_.height, size_.width, 3);
        filter_->setMaxFlow(15.0f);
        filter_->setGamma({500, 500, 500});
        filter_->setSmoothIterations({20, 20, 20});
    }

    cv::Mat compute(const cv::Mat& surface) override {
        cv::Mat input = surface;
        if (!input.isContinuous())
            input = input.clone();

        cv::Mat flow(input.size(), CV_32FC2, cv::Scalar(0, 0));

        flowfilter::image_t in{}, out{};
        wrap(input, in);
        wrap(flow, out);

        filter_->loadImage(in);
        filter_->compute();
        filter_->downloadFlow(out);

        return flow;
    }

private:
    cv::Size size_;
    std::unique_ptr<flowfilter::gpu::PyramidalFlowFilter> filter_;

    static void wrap(cv::Mat& m, flowfilter::image_t& i) {
        i.height = m.rows;
        i.width = m.cols;
        i.depth = m.channels();
        i.pitch = m.step;
        i.itemSize = m.elemSize1();
        i.data = m.ptr();
    }
};
