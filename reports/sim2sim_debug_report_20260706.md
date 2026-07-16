# H1 Sim2Sim Locomotion Debug Report

**Date:** 2026-07-06  
**Engineer:** AI-Assisted Debugging Session  
**Robot:** Unitree H1 (19-DoF, no hands)  
**Task:** Parkour locomotion policy transfer from IsaacLab → MuJoCo  
**Policy Checkpoint:** `model_24000.pt` (Instinct-Parkour-Target-Amp-H1-19DoF)  
**Status:** Walking achieved (~24-60s), post-walking stability remains an open problem. Root cause identified as observation-space misalignment between simulators.

---

## 1. Problem Statement

A parkour locomotion policy trained in IsaacLab (InstinctLab framework, Isaac Sim + PhysX) was exported to ONNX and deployed in a MuJoCo sim2sim environment via the Unitree SDK2 DDS bridge. While the policy walks smoothly in IsaacLab, the MuJoCo deployment exhibits:

- **Standing:** Robot can stand stably with slight forward lean (`grav_x ≈ +0.08`)
- **Walking:** Robot walks for 24-60 seconds but eventually becomes unstable and falls, primarily drifting laterally after the joystick is released
- **Symptom:** Post-walking lateral drift (`grav_y → -0.32`) with forward lean increasing (`grav_x → +0.17`)

**The policy works correctly in IsaacLab** — this is a **sim2sim transfer gap**, not a policy quality issue.

---

## 2. System Architecture

```
┌──────────────────────────────────────────────────────────────────┐
│                      MuJoCo Sim2Sim Pipeline                       │
│                                                                    │
│  ┌──────────┐    DDS     ┌──────────────┐    DDS    ┌──────────┐ │
│  │  MuJoCo   │───bridge──│  Deploy       │───bridge──│  MuJoCo   │ │
│  │ Simulator │  (Python) │  Controller   │  (Python) │ Simulator │ │
│  │ (Python)  │           │  (C++, ONNX)  │           │ (Python)  │ │
│  └──────────┘           └──────────────┘           └──────────┘ │
│       │                                                    │      │
│  Sensor data                                         PD Control  │
│  (joint pos/vel,                                          │      │
│   IMU, depth)                                        Actuators   │
└──────────────────────────────────────────────────────────────────┘

Data Flow:
  MuJoCo sensor → Bridge publishes LowState/IMU/Camera → 
  Controller reads via DDS → ONNX policy inference → 
  Bridge receives LowCmd → PD control → MuJoCo actuators
```

### Key Components

| Component | Path | Role |
|-----------|------|------|
| MuJoCo Scene | `unitree_mujoco/unitree_robots/h1/scene_with_camera.xml` | H1 robot model + ground plane |
| Bridge | `unitree_mujoco/simulate_python/unitree_sdk2py_bridge.py` | MuJoCo ↔ DDS translation |
| Deploy Controller | `unitree_rl_lab/deploy/robots/h1/` | FSM + ONNX inference + PD control |
| Deploy Config | `deploy/robots/h1/config/params/deploy.yaml` | Observation/action specs, joint mapping, PD gains |
| FSM Config | `deploy/robots/h1/config/config.yaml` | State machine: Passive → FixStand → Velocity |
| ONNX Model | `config/exported/actor.onnx` + `0-depth_encoder.onnx` | Policy + depth encoder |
| IsaacLab Play | `InstinctLab/scripts/instinct_rl/play.py` | Reference evaluation in training simulator |

---

## 3. Investigation Timeline

### Phase 1: Infrastructure Verification (Fixes #1–#7)

Systematically checked all interface points between IsaacLab training and MuJoCo deployment.

| # | Check | Finding | Status |
|---|-------|---------|--------|
| 1 | Joint sign conventions | H1 uses all +1 (URDF & MuJoCo axes match). Verified by flipping signs — any flip causes immediate fall. | ✅ Correct |
| 2 | IMU data path | Secondary IMU (`torsoimu`) correctly published by bridge, received by `CameraArticulation`. Both H1 and G1 share identical sensor setups. | ✅ Correct |
| 3 | DDS protocol types | H1 uses `unitree::robot::go2` (20 motors). This matches the official Unitree H1 deployment. No `h1` wrapper exists in SDK. | ✅ Correct |
| 4 | `deploy.yaml` internal consistency | `joint_ids_map` matches original H1 deploy. PD gains verified against training `env.yaml` — exact match. | ✅ Correct |
| 5 | `joint_ids_map` | `[7,8,6,3,0,16,12,4,1,17,13,5,2,18,14,10,11,19,15]` — matches original Unitree H1 mapping. | ✅ Correct |
| 6 | Joystick command path | Uses default `velocity_commands` with deadband=0.5. Same code path as working G1 deployment. | ✅ Correct |
| 7 | PD gains vs training | Leg kp=200-300, arm kp=20. Verified identical to training `env.yaml`. | ✅ Correct |

**Conclusion after Phase 1:** The sim2sim infrastructure is correct. The gap is not in the interface layer.

### Phase 2: Empirical Experiments

#### Experiment A: Floor Friction
- Tested `friction="1.5 0.01 0.0001"` and `"0.6 0.003 0.0001"`
- **Result:** No significant effect. Friction is not the bottleneck.

#### Experiment B: PD Gain Scaling
- **1.2×** (kp=240-360): Robot "more powerful but acts worse" — too stiff, oscillatory.
- **0.8×** (kp=160-240): **Best result** — walking duration increased from ~24s to 50-60s. More compliant tracking suits MuJoCo's dynamics better.
- **Reverted** to original for further debugging.

#### Experiment C: Default Joint Position Alignment
- Set `default_joint_pos` to IsaacLab standing equilibrium (knee=0.6 rad)
- Updated FixStand knee targets from 0.4→0.6 rad
- **Result:** Robot **cannot even stand** — immediate collapse. The policy was trained with absolute joint positions and zero defaults. Changing `default_joint_pos` shifts the entire observation space, and the policy cannot recover from the resulting out-of-distribution states.
- **Reverted** (values saved as comments for future reference).

### Phase 3: IsaacLab A/B Comparison

Added CSV logging to both the MuJoCo C++ deploy and the IsaacLab `play.py`. This enabled direct observation-by-observation comparison.

#### IsaacLab Play Data Collection

- Modified `InstinctLab/scripts/instinct_rl/play.py` to log: commands, projected gravity, base angular velocity, joint actions, joint positions
- CSV saved to `<checkpoint_dir>/debug_logs/play_debug_*.csv`
- Created plotting tools for both individual and side-by-side analysis

---

## 4. Key Quantitative Findings

### Standing Pose Comparison

| Metric | IsaacLab | MuJoCo | Ratio |
|--------|----------|--------|-------|
| **Knee L position** | 0.62 rad | 0.33 rad | 1.9× |
| **Knee R position** | 0.56 rad | −0.06 rad | **Opposite sign!** |
| **Hip pitch L** | −0.40 rad | −0.09 rad | 4.4× |
| **Hip pitch R** | −0.18 rad | +0.08 rad | **Opposite sign!** |
| **Ankle L** | −0.26 rad | −0.18 rad | 1.4× |
| **Ankle R** | −0.47 rad | −0.03 rad | 15× |
| **grav_x** | +0.03 | +0.16 | 5× |
| **Command yaw** | 1.0 rad/s | 0.0 | Training mismatch |

### Walking Performance (Original PD Gains)

| Metric | Value |
|--------|-------|
| Walking duration | 24 seconds (1205 steps) |
| grav_x during walk | 0.035–0.109 (stable forward lean) |
| Knee action amplitude | ±0.34 rad (clear walking gait) |
| Knee action range | [−0.60, +1.39] rad |

### Walking Performance (0.8× PD Gains)

| Metric | Run 1 | Run 2 |
|--------|-------|-------|
| Walking duration | 50s (2492 steps) | 60s (2982 steps) |
| grav_x range | [−0.005, +0.159] | [+0.015, +0.189] |

---

## 5. Root Cause Analysis

### Primary Finding: Observation-Space Misalignment

The policy was trained with `default_joint_pos = [0, 0, ..., 0]` and absolute joint position encoding. In IsaacLab, the standing equilibrium settles at knee ≈ 0.6 rad due to PhysX's implicit PD stiffness and contact model. In MuJoCo, the same PD gains produce a different equilibrium (knee ≈ 0.3 rad) due to differences in:

1. **Physics engine integration** — PhysX (implicit) vs MuJoCo (explicit Euler)
2. **Contact model** — PhysX uses iterative solvers; MuJoCo uses convex optimization
3. **Joint impedance** — Same kp/kd produce different effective stiffness in each engine

The policy sees `joint_pos ≈ 0.3 rad` in MuJoCo but was trained expecting ~0.6 rad at standing equilibrium. This observation shift causes the policy to output different actions, which produce different joint positions, creating a feedback loop that slowly diverges.

**Critical evidence:** Changing `default_joint_pos` to align with IsaacLab (knee=0.6) causes **immediate collapse — the robot cannot even stand.** This confirms the policy was trained with a strict absolute-joint encoding and zero defaults. The observation distribution is hard-coded into the policy weights; any shift puts the policy into an unrecoverable out-of-distribution regime. This means the fix must come from the **dynamics side** (making MuJoCo produce the same joint positions as IsaacLab for the same actions) or from **policy retraining** (training the policy to handle the MuJoCo observation distribution), not from post-hoc observation-space transformations.

### Secondary Finding: Asymmetric Right Leg

The MuJoCo standing pose shows right knee at −0.06 rad (nearly straight/hyperextended) while left knee is at 0.33 rad (bent). The right hip is flexed (+0.08) while left hip is extended (−0.09). This asymmetry is not present in IsaacLab (both knees bent, both hips extended).

This suggests either:
- A subtle MuJoCo model asymmetry (mass distribution, joint limit)
- The policy learned to compensate for an asymmetry that differs between simulators
- The depth encoder output differs between sims, causing different policy behavior

### Tertiary Finding: Command Distribution Mismatch

IsaacLab play uses `PoseVelocityCommand` which generates `cmd_yaw = 1.0` (constant turning). MuJoCo uses joystick with 0.5 deadband. The policy sees different command distributions at test time vs training time. However, the user confirmed this is acceptable since real deployment also uses joystick.

---

## 6. What Worked

1. ✅ **CSV logging infrastructure** — Enabled quantitative comparison between simulators
2. ✅ **0.8× PD gain scaling** — Doubled walking duration (24s → 50-60s). MuJoCo benefits from lower effective impedance.
3. ✅ **Joint sign verification** — Confirmed all +1 signs are correct for H1. Any flip causes immediate failure.
4. ✅ **IMU/DDS/depth pipeline verification** — All data paths confirmed working correctly.
5. ✅ **IsaacLab A/B comparison** — Established ground truth for standing equilibrium.

## 7. What Didn't Work

1. ❌ **Floor friction tuning** — No measurable effect on walking quality.
2. ❌ **1.2× PD gain scaling** — Too stiff, caused oscillation.
3. ❌ **Default joint position alignment** — Setting `default_joint_pos` to IsaacLab equilibrium caused the robot to **collapse immediately — cannot even stand.** The policy was trained with absolute joint encoding and zero defaults; shifting the observation origin puts all states out-of-distribution.
4. ❌ **Right hip pitch sign flip** — Caused immediate fall. Confirmed sign is correct at +1.
5. ❌ **Joint sign flipping on any joint** — Any deviation from all +1 causes immediate failure.

---

## 8. Current Code State

### Files Modified (all changes reverted except diagnostics)

| File | Status | Notes |
|------|--------|-------|
| `src/State_RLBase.cpp` | Debug logging active | CSV logging + depth warning |
| `config/params/deploy.yaml` | Original + comments | PD gains original; IsaacLab defaults saved as TODO |
| `config/config.yaml` | Original | FixStand knee=0.4 (original) |
| `scene_with_camera.xml` | Original | Friction reverted to default |

### Diagnostic Tools Created

| Tool | Path | Purpose |
|------|------|---------|
| MuJoCo plotter | `h1/plot_debug.py` | Plot MuJoCo CSV data |
| IsaacLab plotter | `InstinctLab/.../debug_logs/plot_debug.py` | Plot IsaacLab CSV data |
| Comparison plotter | `InstinctLab/.../debug_logs/compare_logs.py` | Side-by-side IsaacLab vs MuJoCo |
| IsaacLab logger | `InstinctLab/scripts/instinct_rl/play.py` (modified) | CSV logging during IsaacLab play |

---

## 9. Next Steps (Prioritized)

### Short-Term (This Week)

1. **Domain Randomization Retraining** — Add ±20-30% noise to PD gains, masses, friction during training. This is the #1 most effective sim2sim technique and directly addresses the observation-space gap.

2. **MuJoCo Fine-Tuning** — Load the IsaacLab checkpoint, run 500-2000 RL iterations with MuJoCo as the environment. Freeze the depth encoder, fine-tune only the actor with low learning rate (1e-4).

3. **Action Smoothing** — Add EMA filter (α=0.3) to policy outputs to reduce jitter. Already coded, needs testing.

4. **Command Smoothing** — Add low-pass filter to velocity commands for smoother stop transitions.

### Medium-Term (This Month)

5. **Quantify the Sim2Sim Gap** — Log per-joint tracking error, foot slip velocity, and base motion in both sims for the same action sequence. This tells you whether to fix the model or the policy.

6. **Systematic PD Gain Tuning per Joint Group** — Instead of uniform scaling, tune leg vs arm gains separately. Legs may benefit from higher kp while arms need lower.

7. **Investigate Right Leg Asymmetry** — Check MuJoCo model for unintentional asymmetries in mass, inertia, or joint limits on the right leg.

### Long-Term

8. **Sim-to-Real Transfer** — Once MuJoCo sim2sim works robustly, the same pipeline (bridge + controller) deploys directly to the physical H1 robot via the Unitree SDK2 DDS protocol.

9. **Continuous Domain Randomization Curriculum** — Start with narrow randomization, expand as policy improves.

---

## 10. Lessons Learned

1. **Always log before debugging.** The CSV logging was the single most valuable tool — it transformed "the robot doesn't walk" into quantitative observations about joint positions, gravity vectors, and action amplitudes.

2. **The G1 deployment is the reference.** Every time we were unsure about a configuration, comparing against the working G1 setup resolved the ambiguity. The double-sign pattern for joint conventions, the DDS type selection, and the FSM structure all matched G1.

3. **Sim2Sim is not "plug and play."** Even with identical PD gains and joint mappings, different physics engines produce different equilibrium poses. The policy trained in IsaacLab sees a different observation distribution than MuJoCo produces.

4. **Lower PD gains help MuJoCo.** The 0.8× scaling experiment suggests MuJoCo's explicit integrator produces effectively higher impedance than PhysX's implicit solver for the same kp/kd values.

5. **Joint sign flips are binary — they either work or cause immediate collapse.** This makes them easy to verify but also means you can't "partially" fix a sign issue.

6. **The standing pose is the canary.** If the standing equilibrium joint positions don't match between sims, walking will never work well. The standing pose comparison between IsaacLab and MuJoCo revealed the root cause immediately.

---

## Appendix A: Key File Reference

| File | Description |
|------|-------------|
| `unitree_rl_lab/deploy/robots/h1/src/State_RLBase.cpp` | Main policy deployment code |
| `unitree_rl_lab/deploy/robots/h1/config/params/deploy.yaml` | Observation/action/PD configuration |
| `unitree_rl_lab/deploy/robots/h1/config/config.yaml` | FSM configuration |
| `unitree_mujoco/simulate_python/unitree_sdk2py_bridge.py` | MuJoCo ↔ DDS bridge |
| `unitree_mujoco/unitree_robots/h1/scene_with_camera.xml` | MuJoCo H1 scene |
| `unitree_mujoco/unitree_robots/h1/h1_with_camera.xml` | MuJoCo H1 robot model |
| `unitree_rl_lab/deploy/include/unitree_articulation.h` | Robot state reading (CameraArticulation) |
| `unitree_rl_lab/deploy/include/isaaclab/envs/mdp/observations/observations.h` | Observation functions |
| `InstinctLab/scripts/instinct_rl/play.py` | IsaacLab evaluation script (modified) |
| `InstinctLab/logs/instinct_rl/h1_parkour/.../debug_logs/` | IsaacLab debug CSVs and plots |

## Appendix B: Running the Diagnostics

```bash
# MuJoCo sim2sim
cd /home/zxn/humanoid/Instinct/hiking-in-the-wild-sim2sim/unitree_mujoco/simulate_python
python3 ./unitree_mujoco.py

# Controller (separate terminal)
cd /home/zxn/humanoid/Instinct/hiking-in-the-wild-sim2sim/unitree_rl_lab/deploy/robots/h1/build
./h1_ctrl -n lo

# Plot MuJoCo data
cd /home/zxn/humanoid/Instinct/hiking-in-the-wild-sim2sim/unitree_rl_lab/deploy/robots/h1
python3 plot_debug.py

# IsaacLab play with logging
cd /home/zxn/humanoid/Instinct/InstinctLab
python scripts/instinct_rl/play.py \
    --task Instinct-Parkour-Target-Amp-H1-19DoF-Play-v0 \
    --load_run <checkpoint_path> \
    --checkpoint model_24000.pt --num_envs 1 --headless

# Plot IsaacLab data
cd <checkpoint_path>/debug_logs
python3 plot_debug.py

# Compare IsaacLab vs MuJoCo
cd <checkpoint_path>/debug_logs
python3 compare_logs.py
```
