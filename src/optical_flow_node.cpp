#include "rt_of_low_high_res_event_cameras/performance_monitor.hpp"
#include <cuda_runtime.h>
#include <chrono>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <cv_bridge/cv_bridge.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <std_msgs/msg/header.hpp>
#include <flowfilter/gpu/flowfilter.h>
#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

static void wrap(cv::Mat &m, flowfilter::image_t &i) {
  i.height=m.rows; i.width=m.cols; i.depth=m.channels();
  i.pitch=m.step; i.itemSize=m.elemSize1(); i.data=m.ptr();
}

class GpuFlowNode : public rclcpp::Node {
public:
  GpuFlowNode() : Node("optical_flow_gpu_node") {
    levels_=declare_parameter<int>("pyramidal_flow_levels",3);
    max_flow_=declare_parameter<double>("max_flow",15.0);
    gammas_=declare_parameter<std::vector<double>>("gammas",{500.,500.,500.});
    iterations_=declare_parameter<std::vector<int64_t>>("smooth_iterations",{20,20,20});
    if(levels_<1 || levels_>10 || max_flow_<=0 ||
       static_cast<int>(gammas_.size())!=levels_ ||
       static_cast<int>(iterations_.size())!=levels_) {
      throw std::runtime_error("Invalid flow parameters or vector lengths");
    }
    
    enable_visualization_ =
      declare_parameter<bool>("enable_visualization", false);

    visualization_fps_ =
      declare_parameter<double>("visualization_fps", 30.0);

    visualization_scale_ =
      declare_parameter<double>("visualization_scale", 0.5);

    if (!std::isfinite(visualization_fps_) ||
        !std::isfinite(visualization_scale_) ||
        visualization_fps_ <= 0.0 ||
        visualization_scale_ <= 0.0 ||
        visualization_scale_ > 1.0) {
      throw std::runtime_error("Invalid visualization parameters");
    }

    if (enable_visualization_) {
      vis_pub_ = create_publisher<sensor_msgs::msg::Image>(
        "/optical_flow_visualization",
        rclcpp::QoS(1).best_effort());
    }

    auto qos=rclcpp::QoS(rclcpp::KeepLast(3)).reliable();

    pub_=create_publisher<sensor_msgs::msg::Image>("/optical_flow",qos);
    sub_=create_subscription<sensor_msgs::msg::Image>("/distance_surface",rclcpp::QoS(rclcpp::KeepLast(4)).reliable(),
      [this](sensor_msgs::msg::Image::ConstSharedPtr m){process(m);});
    RCLCPP_INFO(get_logger(),"GPU flow node ready, levels=%d",levels_);
  }
private:

  void publish_visualization(
      const cv::Mat &flow,
      const std_msgs::msg::Header &header)
  {
    if (!enable_visualization_ || !vis_pub_)
      return;

    if (vis_pub_->get_subscription_count() == 0 &&
        vis_pub_->get_intra_process_subscription_count() == 0)
      return;

    auto now = std::chrono::steady_clock::now();

    if (vis_started_ && now < next_vis_)
      return;

    auto period =
      std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(1.0 / visualization_fps_));

    if (!vis_started_ || now - next_vis_ > period)
      next_vis_ = now + period;
    else
      next_vis_ += period;

    vis_started_ = true;

    auto start = std::chrono::steady_clock::now();

    int width = std::max(
      1, static_cast<int>(flow.cols * visualization_scale_));

    int height = std::max(
      1, static_cast<int>(flow.rows * visualization_scale_));

    cv::resize(
      flow, vis_flow_, cv::Size(width, height),
      0, 0, cv::INTER_NEAREST);

    vis_hsv_.create(height, width, CV_8UC3);

    for (int y = 0; y < height; ++y) {

      const auto *src = vis_flow_.ptr<cv::Vec2f>(y);
      auto *dst = vis_hsv_.ptr<cv::Vec3b>(y);

      for (int x = 0; x < width; ++x) {

        float fx = src[x][0];
        float fy = src[x][1];

        if (!std::isfinite(fx) || !std::isfinite(fy) ||
            (fx == 0.0f && fy == 0.0f)) {
          dst[x] = cv::Vec3b(0, 255, 0);
          continue;
        }

        float magnitude = std::hypot(fx, fy);
        float angle = cv::fastAtan2(fy, fx);

        dst[x][0] = static_cast<uint8_t>(
          std::min(179.0f, angle * 0.5f));

        dst[x][1] = 255;

        dst[x][2] = static_cast<uint8_t>(
          std::min(255.0f, magnitude * 300.0f));
      }
    }

    cv::cvtColor(
      vis_hsv_, vis_bgr_, cv::COLOR_HSV2BGR);

    auto output =
      std::make_unique<sensor_msgs::msg::Image>();

    cv_bridge::CvImage(
      header, "bgr8", vis_bgr_).toImageMsg(*output);

    vis_pub_->publish(std::move(output));

    double ms =
      std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - start).count();

    ++vis_count_;
    vis_perf_.record(ms);
    vis_perf_.report(get_logger(), "VIS", vis_count_);
  }

  void process(sensor_msgs::msg::Image::ConstSharedPtr msg) {
    
   ++received_;
   auto callback_start = std::chrono::steady_clock::now();
    try {
      if(msg->encoding!="mono8") {
        RCLCPP_ERROR(get_logger(),"Expected mono8, got %s",msg->encoding.c_str()); return;
      }
      auto cv_ptr = cv_bridge::toCvShare(msg, "mono8");
    cv::Mat input = cv_ptr->image;
      if(input.empty()) return;
      if(!input.isContinuous()) input=input.clone();
      if(!filter_ || input.rows!=rows_ || input.cols!=cols_) {
        rows_=input.rows; cols_=input.cols;
        filter_=std::make_unique<flowfilter::gpu::PyramidalFlowFilter>(rows_,cols_,levels_);
        filter_->setMaxFlow(static_cast<float>(max_flow_));
        std::vector<float> gs; for(double x:gammas_) gs.push_back(static_cast<float>(x));
        std::vector<int> its; for(auto x:iterations_) its.push_back(static_cast<int>(x));
        filter_->setGamma(gs);
        filter_->setSmoothIterations(its);
        RCLCPP_INFO(get_logger(),"Initialized FlowFilter GPU %dx%d",cols_,rows_);
      }
      flow_.create(input.rows,input.cols,CV_32FC2);
     cv::Mat &flow = flow_;
      flowfilter::image_t in{}; flowfilter::image_t out{};
      wrap(input,in); wrap(flow,out);
      auto perf_start = std::chrono::steady_clock::now();

      filter_->loadImage(in);
      filter_->compute();
      filter_->downloadFlow(out);

      

      auto perf_end = std::chrono::steady_clock::now();
      double perf_ms =
        std::chrono::duration<double, std::milli>(
          perf_end - perf_start).count();

      RCLCPP_INFO(
        get_logger(),
        "PERF_FLOW frame=%zu time_ms=%.6f",
        count_ + 1, perf_ms);

      masked_.create(flow.size(),CV_32FC2);
     masked_.setTo(cv::Scalar(0,0));
     cv::Mat &masked = masked_;
      cv::compare(input, cv::Scalar(0), edge_mask_, cv::CMP_EQ);
     flow.copyTo(masked,edge_mask_);
      
    if (pub_->get_subscription_count() > 0 ||
        pub_->get_intra_process_subscription_count() > 0) {

      auto result =
        std::make_unique<sensor_msgs::msg::Image>();

      cv_bridge::CvImage(
        msg->header, "32FC2", masked).toImageMsg(*result);

      pub_->publish(std::move(result));
    }

    publish_visualization(masked, msg->header);

      ++count_;
    auto callback_end = std::chrono::steady_clock::now();

    static double sum_total_ms = 0.0;
    static double sum_gpu_ms = 0.0;
    static size_t samples = 0;

    double total_ms =
      std::chrono::duration<double, std::milli>(
        callback_end - callback_start).count();

    
     perf_.record(total_ms);
     perf_.report(get_logger(), "FLOW", received_);

     sum_total_ms += total_ms;
    sum_gpu_ms += perf_ms;
    ++samples;

    if(samples == 100) {
      RCLCPP_WARN(
        get_logger(),
        "PERF_AVG frame=%zu total_avg=%.3f gpu_avg=%.3f other_avg=%.3f",
        count_,
        sum_total_ms / samples,
        sum_gpu_ms / samples,
        (sum_total_ms - sum_gpu_ms) / samples);

      sum_total_ms = 0.0;
      sum_gpu_ms = 0.0;
      samples = 0;
    }


      RCLCPP_INFO(get_logger(),"Published GPU flow frame %zu, %dx%d",count_,cols_,rows_);
    } catch(const std::exception &e) {
      RCLCPP_ERROR(get_logger(),"GPU flow failed: %s",e.what());
    }
  }
  int levels_,rows_=0,cols_=0; double max_flow_;
  std::vector<double> gammas_; std::vector<int64_t> iterations_;
  
 size_t count_=0;
 uint64_t received_=0;
 PerformanceMonitor perf_;

 cv::Mat flow_, masked_, edge_mask_;

  bool enable_visualization_ = false;
  bool vis_started_ = false;

  double visualization_fps_ = 30.0;
  double visualization_scale_ = 0.5;

  uint64_t vis_count_ = 0;

  std::chrono::steady_clock::time_point next_vis_;

  cv::Mat vis_flow_, vis_hsv_, vis_bgr_;

  PerformanceMonitor vis_perf_;

  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr vis_pub_;

  std::unique_ptr<flowfilter::gpu::PyramidalFlowFilter> filter_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_;
};
int main(int argc,char **argv) {
  rclcpp::init(argc,argv);
  try {rclcpp::spin(std::make_shared<GpuFlowNode>());}
  catch(const std::exception &e) {
    RCLCPP_ERROR(rclcpp::get_logger("gpu_flow"),"Fatal: %s",e.what());
    rclcpp::shutdown(); return 1;
  }
  rclcpp::shutdown(); return 0;
}
