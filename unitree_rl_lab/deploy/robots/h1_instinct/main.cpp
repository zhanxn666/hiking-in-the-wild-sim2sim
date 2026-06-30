#include "FSM/CtrlFSM.h"
#include "FSM/State_Passive.h"
#include "FSM/State_FixStand.h"
#include "FSM/State_RLBase.h"
#include <atomic>

std::unique_ptr<LowCmd_t> FSMState::lowcmd = nullptr;
std::shared_ptr<LowState_t> FSMState::lowstate = nullptr;
std::shared_ptr<CameraData_t> FSMState::cameradata = nullptr;
std::shared_ptr<TorsoImu_t> FSMState::torsoimu = nullptr;
std::shared_ptr<Keyboard> FSMState::keyboard = std::make_shared<Keyboard>();

// Timer-based auto-transition helpers
static std::atomic<int> auto_phase{0};
static std::atomic<bool> auto_trigger{false};

void init_fsm_state()
{
    auto lowcmd_sub = std::make_shared<unitree::robot::go2::subscription::LowCmd>();
    usleep(0.2 * 1e6);
    if(!lowcmd_sub->isTimeout())
    {
        spdlog::critical("The other process is using the lowcmd channel, please close it first.");
        unitree::robot::go2::shutdown();
    }
    FSMState::lowcmd = std::make_unique<LowCmd_t>();
    FSMState::lowstate = std::make_shared<LowState_t>();
    FSMState::cameradata = std::make_shared<CameraData_t>();
    FSMState::torsoimu = std::make_shared<TorsoImu_t>();
    spdlog::info("Waiting for connection to robot...");
    FSMState::lowstate->wait_for_connection();
    spdlog::info("Connected to robot.");
}

int main(int argc, char** argv)
{
    auto vm = param::helper(argc, argv);

    std::cout << " --- Unitree Robotics --- \n";
    std::cout << "     H1 Controller \n";

    unitree::robot::ChannelFactory::Instance()->Init(0, vm["network"].as<std::string>());

    init_fsm_state();

    auto fsm = std::make_unique<CtrlFSM>(param::config["FSM"]);
    fsm->start();

    if (vm.count("random"))
    {
        // Inject timer-based transitions (bypass joystick).
        // states[0]=Passive, states[1]=FixStand, states[2]=Velocity
        // After 3s: Passive→FixStand. After 9s total: FixStand→Velocity.
        int passive_idx  = 0;
        int fixstand_idx = 1;
        int velocity_idx = 2;

        int fixstand_id = FSMStringMap.right.at("FixStand");
        int velocity_id = FSMStringMap.right.at("Velocity");

        // Add check to Passive → FixStand after 3s
        fsm->states[passive_idx]->registered_checks.insert(
            fsm->states[passive_idx]->registered_checks.begin(),
            std::make_pair(
                []()->bool {
                    static auto t0 = std::chrono::steady_clock::now();
                    return std::chrono::steady_clock::now() - t0 > std::chrono::seconds(3);
                },
                fixstand_id
            )
        );

        // Add check to FixStand → Velocity after 9s (6s after entering FixStand)
        fsm->states[fixstand_idx]->registered_checks.insert(
            fsm->states[fixstand_idx]->registered_checks.begin(),
            std::make_pair(
                []()->bool {
                    static auto t0 = std::chrono::steady_clock::now();
                    return std::chrono::steady_clock::now() - t0 > std::chrono::seconds(6);
                },
                velocity_id
            )
        );

        std::cout << "[AUTO] Random mode: auto-transitioning in 3s → FixStand, 6s → Velocity\n";
    }
    else
    {
        // ── Keyboard-based transitions (no joystick needed) ──
        // Press F → FixStand, V → Velocity/Policy
        int passive_idx  = 0;
        int fixstand_idx = 1;

        int fixstand_id = FSMStringMap.right.at("FixStand");
        int velocity_id = FSMStringMap.right.at("Velocity");

        // Passive: press 'f' → FixStand
        fsm->states[passive_idx]->registered_checks.insert(
            fsm->states[passive_idx]->registered_checks.begin(),
            std::make_pair(
                []()->bool { return FSMState::keyboard->key() == "f"; },
                fixstand_id
            )
        );

        // FixStand: press 'v' → Velocity
        fsm->states[fixstand_idx]->registered_checks.insert(
            fsm->states[fixstand_idx]->registered_checks.begin(),
            std::make_pair(
                []()->bool { return FSMState::keyboard->key() == "v"; },
                velocity_id
            )
        );

        std::cout << "[KEYBOARD] Press 'f' → FixStand, 'v' → Velocity/Policy\n";
        std::cout << "WASD/QE = velocity commands when policy is running\n";
    }

    while (true)
    {
        sleep(1);
    }
    
    return 0;
}

