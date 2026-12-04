#include "../include/rt_of_ros2/performance_monitor.hpp"
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <event_camera_msgs/msg/event_packet.hpp>
#include <event_camera_codecs/decoder_factory.h>
#include <event_camera_codecs/event_processor.h>
#include <cv_bridge/cv_bridge.hpp>
#include <opencv2/core.hpp>

#include <cstdint>
#include <stdexcept>

class Evk4EdgesNode
    : public rclcpp::Node,
      public event_camera_codecs::EventProcessor
{
public:
    Evk4EdgesNode() : Node("evk4_edges_node")
    {
        int window = declare_parameter<int>(
            "accumulation_window_ms", 15);

        if (window <= 0)
            throw std::runtime_error("Invalid accumulation window");

        window_ns_ = uint64_t(window) * 1000000ULL;

        auto topic = declare_parameter<std::string>(
            "input_topic", "/event_camera/events");

        pub_ = create_publisher<sensor_msgs::msg::Image>(
            "/edge_image", rclcpp::QoS(2).reliable());

        sub_ = create_subscription<
            event_camera_msgs::msg::EventPacket>(
            topic,
            rclcpp::SensorDataQoS(),
            [this](
                event_camera_msgs::msg::EventPacket::ConstSharedPtr msg)
            {
                if (edges_.empty() ||
                    edges_.cols != int(msg->width) ||
                    edges_.rows != int(msg->height))
                {
                    edges_ = cv::Mat::zeros(
                        msg->height, msg->width, CV_8UC1);

                    active_ = false;

                    RCLCPP_INFO(
                        get_logger(),
                        "Camera: %ux%u, encoding: %s",
                        msg->width, msg->height,
                        msg->encoding.c_str());
                }

                
                ++packets_;
                header_ = msg->header;


                auto decoder = factory_.getInstance(*msg);

                if (!decoder)
                {
                    RCLCPP_ERROR(
                        get_logger(),
                        "Unsupported encoding: %s",
                        msg->encoding.c_str());
                    return;
                }

                // EVK4 EVT3: convert microseconds to nanoseconds.
                if (msg->encoding == "evt3")
                    decoder->setTimeMultiplier(1000);

                while (decoder->decode(*msg, this)) {}
            });

        RCLCPP_INFO(
            get_logger(),
            "EVK4 adapter ready: %s, window: %d ms",
            topic.c_str(), window);
    }

    void eventCD(
        uint64_t t,
        uint16_t x,
        uint16_t y,
        uint8_t) override
    {
        
        ++events_;
        if (!active_ || t < start_)
        {
            start_ = t;
            active_ = true;
            edges_.setTo(0);
        }

        if (x < edges_.cols && y < edges_.rows)
            edges_.ptr<uint8_t>(y)[x] = 255;

        if (t - start_ >= window_ns_)
        {
            
            auto begin = PerformanceMonitor::Clock::now();
            auto msg = cv_bridge::CvImage(
                header_, "mono8", edges_).toImageMsg();

            pub_->publish(*msg);

            edges_.setTo(0);
            
            active_ = false;

            perf_.record(
                std::chrono::duration<double, std::milli>(
                    PerformanceMonitor::Clock::now() - begin
                ).count());

            perf_.report(get_logger(), "EDGES", packets_);

            if (++frames_ % 100 == 0)
                RCLCPP_INFO(
                    get_logger(),
                    "Accumulated frames: %zu", frames_);
        }
    }

    bool eventExtTrigger(
        uint64_t, uint8_t, uint8_t) override
    {
        return true;
    }

    void finished() override {}

    void rawData(const char*, size_t) override {}

private:
    cv::Mat edges_;
    std_msgs::msg::Header header_;

    uint64_t start_ = 0;
    uint64_t window_ns_ = 15000000;
    bool active_ = false;
    
    size_t frames_ = 0;
    uint64_t packets_ = 0;
    uint64_t events_ = 0;
    PerformanceMonitor perf_;


    event_camera_codecs::DecoderFactory<
        event_camera_codecs::EventPacket,
        Evk4EdgesNode> factory_;

    rclcpp::Publisher<
        sensor_msgs::msg::Image>::SharedPtr pub_;

    rclcpp::Subscription<
        event_camera_msgs::msg::EventPacket>::SharedPtr sub_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<Evk4EdgesNode>());
    rclcpp::shutdown();
    return 0;
}
