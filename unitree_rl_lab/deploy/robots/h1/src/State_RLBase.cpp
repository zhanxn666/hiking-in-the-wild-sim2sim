#include "FSM/State_RLBase.h"
#include "unitree_articulation.h"
#include "isaaclab/envs/mdp/observations/observations.h"
#include "isaaclab/envs/mdp/actions/joint_actions.h"
#include "isaaclab/devices/keyboard/keyboard.h"
#include <unordered_map>
#include <fstream>
#include <chrono>
#include <ctime>
#include <sys/stat.h>

namespace isaaclab
{

// Keyboard velocity commands — set deploy.yaml observation name to "keyboard_velocity_commands" to use
REGISTER_OBSERVATION(keyboard_velocity_commands)
{
    std::string key = FSMState::keyboard->key();
    static auto cfg = env->cfg["commands"]["base_velocity"]["ranges"];

    static std::unordered_map<std::string, std::vector<float>> key_commands = {
        {"w", {1.0f, 0.0f, 0.0f}},
        {"s", {-1.0f, 0.0f, 0.0f}},
        {"a", {0.0f, 1.0f, 0.0f}},
        {"d", {0.0f, -1.0f, 0.0f}},
        {"q", {0.0f, 0.0f, 1.0f}},
        {"e", {0.0f, 0.0f, -1.0f}}
    };
    std::vector<float> cmd = {0.0f, 0.0f, 0.0f};
    if (key_commands.find(key) != key_commands.end())
    {
        cmd = key_commands[key];
    }
    return cmd;
}

REGISTER_OBSERVATION(generated_commands)
{
    std::vector<float> obs(3);
    auto & joystick = env->robot->data.joystick;

    const auto cfg = env->cfg["commands"]["base_velocity"]["ranges"];

    obs[0] = std::clamp(joystick->ly(), cfg["lin_vel_x"][0].as<float>(), cfg["lin_vel_x"][1].as<float>());
    obs[1] = std::clamp(-joystick->lx(), cfg["lin_vel_y"][0].as<float>(), cfg["lin_vel_y"][1].as<float>());
    obs[2] = std::clamp(-joystick->rx(), cfg["ang_vel_z"][0].as<float>(), cfg["ang_vel_z"][1].as<float>());

    return obs;
}

std::vector<int> linspace(int start, int stop, size_t num) {
    std::vector<int> result;
    if (num == 0) return result;
    if (num == 1) {
        result.push_back(start);
        return result;
    }

    result.reserve(num);

    double step = static_cast<double>(stop - start) / static_cast<double>(num - 1);
    for (size_t i = 0; i < num; ++i) {
        result.push_back(static_cast<int>(std::round(start + step * static_cast<double>(i))));
    }

    return result;
}

REGISTER_OBSERVATION(depth_image)
{
    auto & asset = env->robot;

    int history_skip_frames = params["history_skip_frames"].as<int>();
    int num_output_frames = params["num_output_frames"].as<int>();

    int downsample_factor = history_skip_frames;

    int distance_to_image_plane_noised = 37;

    int frames = int((distance_to_image_plane_noised - 1) / downsample_factor + 1);

    int real_downsample_factor = 3;

    int start_idx = -1 - real_downsample_factor * (frames - 1);
    std::vector<int> depth_obs_indices = linspace(start_idx, -1, frames);

    std::vector<float> depth_obs;

    if (asset->data.depth_image_buffer != nullptr) {
        try {
            std::vector<std::vector<float>> depth_image = asset->data.depth_image_buffer->buffer_index(depth_obs_indices);
            for (int i = 0; i < depth_image.size(); ++i) {
                for (int j = 0; j < depth_image[i].size(); ++j) {
                    depth_obs.push_back(depth_image[i][j]);
                }
            }
        } catch (const std::out_of_range &e) {
            printf("Error accessing depth image buffer: %s\n", e.what());
        }
    }

    // depth_obs should be of size num_output_frames * width * height, if not, pad with zeros
    int expected_size = 32 * 18 * 8;
    if (depth_obs.size() < expected_size || depth_obs.size() > expected_size) {
        static bool warned = false;
        if (!warned) {
            printf("[H1-DEPTH] WARNING: depth_obs size=%lu, expected=%d. Padding with zeros. Depth camera may not be running!\n",
                   depth_obs.size(), expected_size);
            warned = true;
        }
        depth_obs.resize(expected_size, 0.0f);
    }

    return depth_obs;
}

}

State_RLBase::State_RLBase(int state_mode, std::string state_string)
: FSMState(state_mode, state_string) 
{
    auto cfg = param::config["FSM"][state_string];
    auto policy_dir = param::parser_policy_dir(cfg["policy_dir"].as<std::string>());

    // H1: URDF & MuJoCo axes match → all signs = 1
    // Verified: flipping any joint sign causes immediate fall.
    std::vector<float> h1_joint_signs(19, 1.0f);

    env = std::make_unique<isaaclab::ManagerBasedRLEnv>(
        YAML::LoadFile(policy_dir / "params" / "deploy.yaml"),
        std::make_shared<unitree::CameraArticulation<LowState_t::SharedPtr, CameraData_t::SharedPtr, TorsoImu_t::SharedPtr>>(FSMState::lowstate, FSMState::cameradata, FSMState::torsoimu, h1_joint_signs)
    );

    env->alg = std::make_unique<isaaclab::OrtRunner>(policy_dir / "exported" / "actor.onnx");

    env->encoder = std::make_unique<isaaclab::EncoderRunner>(policy_dir / "exported" / "0-depth_encoder.onnx");
    env->encoder->width = 32;
    env->encoder->height = 18;
    env->encoder->history = 8;

    this->registered_checks.emplace_back(
        std::make_pair(
            [&]()->bool{ return isaaclab::mdp::bad_orientation(env.get(), 1.0); },
            FSMStringMap.right.at("Passive")
        )
    );
}

void State_RLBase::run()
{
    // H1: all signs = 1 (verified: flipping any causes immediate fall)
    std::vector<float> joint_signs(19, 1.0f);

    auto action = env->action_manager->processed_actions();
    for(int i(0); i < env->robot->data.joint_ids_map.size(); i++) {
        lowcmd->msg_.motor_cmd()[env->robot->data.joint_ids_map[i]].q() = action[i] * joint_signs[i];
    }

    // --- CSV logging: write every step to log file ---
    static std::ofstream logfile;
    static int debug_cnt = 0;
    if (!logfile.is_open()) {
        // ensure logs/ directory exists (under h1/, not build/)
        std::string logdir = "../logs";
        mkdir(logdir.c_str(), 0755);
        auto t = std::time(nullptr);
        char ts[64];
        std::strftime(ts, sizeof(ts), "%Y%m%d_%H%M%S", std::localtime(&t));
        std::string path = logdir + "/debug_" + std::string(ts) + ".csv";
        logfile.open(path);
        if (logfile.is_open()) {
            printf("[H1-LOG] Writing debug CSV to: %s\n", path.c_str());
        } else {
            printf("[H1-LOG] ERROR: could not open %s\n", path.c_str());
        }
        // CSV header
        logfile << "step,time,ly,lx,rx,"
                << "grav_x,grav_y,grav_z,"
                << "act_hip_pitch_L,act_hip_pitch_R,act_knee_L,act_knee_R,act_ankle_L,act_ankle_R,"
                << "act_yaw_L,act_yaw_R,act_torso,act_hip_roll_L,act_hip_roll_R,"
                << "act_shld_pitch_L,act_shld_pitch_R,act_shld_roll_L,act_shld_roll_R,"
                << "act_shld_yaw_L,act_shld_yaw_R,act_elbow_L,act_elbow_R,"
                << "jpos_knee_L,jpos_knee_R,jpos_ankle_L,jpos_ankle_R,jpos_hip_pitch_L,jpos_hip_pitch_R,"
                << "depth_buf_size\n";
    }
    if (logfile.is_open()) {
        auto &d = env->robot->data;
        auto now = std::chrono::steady_clock::now();
        static auto t0 = now;
        float elapsed = std::chrono::duration<float>(now - t0).count();
        logfile << debug_cnt << "," << elapsed << ","
                << d.joystick->ly() << "," << d.joystick->lx() << "," << d.joystick->rx() << ","
                << d.projected_gravity_b[0] << "," << d.projected_gravity_b[1] << "," << d.projected_gravity_b[2] << ","
                << action[7] << "," << action[8] << "," << action[11] << "," << action[12] << "," << action[15] << "," << action[16] << ","
                << action[0] << "," << action[1] << "," << action[2] << "," << action[3] << "," << action[4] << ","
                << action[5] << "," << action[6] << "," << action[9] << "," << action[10] << ","
                << action[13] << "," << action[14] << "," << action[17] << "," << action[18] << ","
                << d.joint_pos[11] << "," << d.joint_pos[12] << "," << d.joint_pos[15] << "," << d.joint_pos[16] << "," << d.joint_pos[7] << "," << d.joint_pos[8] << ","
                << (d.depth_image_buffer ? 1 : 0) << "\n";
        debug_cnt++;
    }
}