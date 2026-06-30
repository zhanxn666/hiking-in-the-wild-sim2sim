// Copyright (c) 2025, Unitree Robotics Co., Ltd.
// All rights reserved.

#pragma once

#include "isaaclab/envs/manager_based_rl_env.h"
#include "isaaclab/manager/observation_manager.h"

#include <cstring>
#include <vector>

namespace isaaclab
{
namespace mdp
{

// ── depth_image observation: reads the most recent depth frames from the buffer ──
// The buffer is filled asynchronously by CameraArticulation's DDS subscriber
// (receiving PointCloud2 messages from MuJoCo's DepthRenderThread via
//  rt/camera/processed_depth_cloud topic).
//
// Params (from deploy.yaml):
//   num_output_frames: number of temporal frames (channels) = 8
//   width:  frame width  = 32
//   height: frame height = 18
//
// Returns a flat vector: num_output_frames × width × height floats.
// Frames are ordered newest-first (channel 0 = most recent).
// When buffer has fewer frames, remaining channels are zero-padded.
REGISTER_OBSERVATION(depth_image)
{
    const int num_frames = params["num_output_frames"].as<int>();
    const int width      = params["width"].as<int>();
    const int height     = params["height"].as<int>();

    const size_t frame_size = static_cast<size_t>(width) * height;
    const size_t total_size = static_cast<size_t>(num_frames) * frame_size;

    auto& buffer = env->robot->data.depth_image_buffer;

    std::vector<float> obs(total_size, 0.0f);

    // Copy available frames from buffer (oldest→newest stored; newest = channel 0)
    size_t n_available = buffer.size();
    size_t frames_to_copy = std::min(n_available, static_cast<size_t>(num_frames));
    for (size_t c = 0; c < frames_to_copy; ++c) {
        // buffer index: buffer.size() - 1 - c  (walk backward from newest)
        const auto& frame = buffer[buffer.size() - 1 - c];
        size_t copy_len = std::min(frame.size(), frame_size);
        std::memcpy(obs.data() + c * frame_size, frame.data(), copy_len * sizeof(float));
    }

    return obs;
}

} // namespace mdp
} // namespace isaaclab
