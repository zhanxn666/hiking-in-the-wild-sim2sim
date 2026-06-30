// camera_sub.cpp — DDS depth camera subscriber
// Separated from State_RLBase.cpp to avoid GCC 11 internal compiler error
// triggered by heavy template instantiation alongside the framework headers.

#include <unitree/idl/ros2/PointCloud2_.hpp>
#include <unitree/idl/hg/IMUState_.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>

#include <cstring>
#include <functional>
#include <memory>
#include <vector>

// Forward-declare the articulation buffer interface
// (ArticulationData is defined in isaaclab/assets/articulation/articulation.h,
//  but we avoid including it here to keep this TU lightweight.)
struct DepthBufferSink {
    std::deque<std::vector<float>>* buffer = nullptr;
    size_t max_frames = 8;
    
    void push(const std::vector<float>& frame) {
        if (!buffer) return;
        buffer->push_back(frame);
        if (buffer->size() > max_frames) {
            buffer->pop_front();
        }
    }
};

// Global sink — initialized by init_camera_subs()
static DepthBufferSink g_sink;

// Global subscribers
static std::shared_ptr<unitree::robot::ChannelSubscriber<sensor_msgs::msg::dds_::PointCloud2_>> g_depth_sub;
static std::shared_ptr<unitree::robot::ChannelSubscriber<unitree_hg::msg::dds_::IMUState_>>    g_imu_sub;

void init_camera_subs(std::deque<std::vector<float>>* buffer, size_t max_frames)
{
    g_sink.buffer = buffer;
    g_sink.max_frames = max_frames;

    // Depth camera subscriber
    g_depth_sub = std::make_shared<unitree::robot::ChannelSubscriber<sensor_msgs::msg::dds_::PointCloud2_>>(
        "rt/camera/processed_depth_cloud");
    g_depth_sub->InitChannel(
        std::function<void(const void*)>([](const void* msg) {
            if (!g_sink.buffer) return;
            const auto& cloud = *static_cast<const sensor_msgs::msg::dds_::PointCloud2_*>(msg);
            size_t n_floats = static_cast<size_t>(cloud.width()) * cloud.height();
            if (n_floats == 0 || cloud.data().size() < n_floats * sizeof(float)) return;
            std::vector<float> frame(n_floats);
            std::memcpy(frame.data(), cloud.data().data(), n_floats * sizeof(float));
            g_sink.push(frame);
        }));

    // Secondary IMU subscriber (placeholder)
    g_imu_sub = std::make_shared<unitree::robot::ChannelSubscriber<unitree_hg::msg::dds_::IMUState_>>(
        "rt/secondary_imu");
    g_imu_sub->InitChannel(
        std::function<void(const void*)>([](const void* /*msg*/) {}));
}
