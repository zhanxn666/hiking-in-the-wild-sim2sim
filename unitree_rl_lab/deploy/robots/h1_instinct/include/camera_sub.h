// camera_sub.h — Forward declaration for camera DDS subscriber
#pragma once
#include <deque>
#include <vector>
#include <cstddef>

/// Initialize the DDS depth camera subscriber.
/// Buffer receives depth frames (each frame = width*height floats).
/// Must be called once before the policy loop starts.
void init_camera_subs(std::deque<std::vector<float>>* buffer, size_t max_frames);
