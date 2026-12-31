# Real-Robot Deployment & Test Log (Unitree Go2 + Livox Mid-360s)

This document records the real-hardware bridge, safety architecture, sensor calibration, and every live real-robot run performed on a physical **Unitree Go2** using the exact C++ analytical controllers (`policy.hpp` and `real/avoid_long.hpp`) with zero neural networks.

---

## 1. Hardware & Software Architecture

- **Robot**: Unitree Go2 connected via direct Ethernet to an Ubuntu 22.04 host running **ROS 2 Humble** + **CycloneDDS** (`ROS_DOMAIN_ID=0`).
- **Low-level control path**:
  - Subscribes to `/lowstate` (500 Hz) for IMU quaternion `[w, x, y, z]`, gyroscope, RPY, 12-DOF joint state `(q, dq, tau_est, temperature)`, foot forces, and wireless controller bitmask.
  - Releases the stock onboard motion service (`mcf`) via `/api/motion_switcher/request` (`api_id=1003`) before publishing `/lowcmd` at 500 Hz (`mode=0x01`, onboard motor PD with `configs/reflex.json` `kp=87.28, kd=3.81`, and bit-verified Unitree CRC32 over the 808-byte struct).
  - Maps joint arrays between MuJoCo order `[FL, FR, RL, RR]` and Go2 SDK order `[FR, FL, RR, RL]` (pure leg-pair involution; all 12 joint signs verified against live `/lowstate` lying-down and standing poses).
- **LiDAR perception path** (`real/avoid_long_bridge.cpp`):
  - Uses a top-mounted **Livox Mid-360s** via `livox_ros_driver2` (`xfer_format=0`, 10 Hz `PointCloud2` on `/livox/lidar`, ~19,968 points/frame).
  - Transforms points into Go2 body frame using live dual-IMU + floor-plane calibrated pitch (`+27.5° / 0.480 rad`, offset `[0.2718, 0.0273, 0.0436] m`), levels out body roll/pitch using the exact yaw-stripped quaternion rotation `R_level`, rejects self-body/leg hits, dynamically estimates the floor height (`z_floor`, 5th percentile) each scan, retains obstacles `0.12–0.65 m` above floor, and bins into 2° angular min-range rays (`0.2 ms` per 20k-point scan).

---

## 2. Safety & E-Stop Architecture

All live runners (`real/real_v0_test.py`, `real/real_avoid_test.py`) enforce:
1. **Smooth stand-up & sit-down**: reads actual measured `q_start` and cosine-interpolates to/from the `v0` stance pose with peak joint velocity `<= 0.48 rad/s` (never commands raw step jumps).
2. **Always park/damp on exit (`try / finally` + `SIGINT`/`SIGTERM`)**:
   - Terminal `Ctrl+C` immediately switches all 12 motors to soft damping (`kp=0, kd=4.0, tau=0` for 1.5 s) so the robot settles gently instead of collapsing.
   - Pressing any button on the Unitree wireless controller (`/lowstate.wireless_remote` bytes 2–3) triggers the same immediate soft damping.
   - Physical fallback: disconnecting Ethernet triggers Go2's onboard `/lowcmd` heartbeat watchdog.
3. **Automatic runtime guards** (checked every 2 ms):
   - `/lowstate` timeout > 60 ms
   - LiDAR `/livox/lidar` timeout > 250 ms (`Stale` controlled stop)
   - Body roll or pitch > 35°
   - Joint tracking error > 0.85 rad
   - Any motor temperature >= 78°C
   - Hard joint-angle clamping inside Go2 hardware limits

---

## 3. Simulation Validation of `real/avoid_long.hpp`

Before deploying obstacle avoidance to hardware, the upgraded indoor corridor planner (`real/avoid_long.hpp`, evaluating 35 body-relative corridors in `[-85°, +85°]` every 5°) was benchmarked in MuJoCo (`real/arena_long.cpp`, 20 unseen seeds per scenario):

| Scenario | Pass Rate | Contacts | Mean Distance / Max Tilt |
|---|---:|---:|---|
| 20 s Indoor Corridor (3.0 m walls + 3 random boxes) | **20 / 20** | **0** | 10.11 m / 5.2° |
| 20 s 5-Box Slalom (`slalom_5box`) | **20 / 20** | **0** | 10.01 m / 5.4° |
| 20 s Corridor + Dead-End Wall (`corridor_deadend`) | **20 / 20** | **0** | 5.71 m clean stop / 5.1° |
| Standard `clear / box / pole / low / gap / clutter / loss / manual` | **20 / 20 each** | **0** | — |

> **Known limitation**: thin floor wires (`8 mm`) and low cable protectors (`22 mm`) are not reliably detectable by the LiDAR filter. Clear thin cables from the floor before running.

---

## 4. Chronological Real-Robot Test Log

All 100 Hz telemetry logs are preserved verbatim in [`records/real/`](records/real/).

| # | Timestamp | Task & Config | Outcome | Key Telemetry | Notes / Strategy Changes |
|---|---|---|---|---|---|
| 1 | `17:22:44` | **Zero-shot 1 s flat walk** (`v0`, exact `configs/reflex.json`) | **PASS** | Roll ≤ `4.9°`, Pitch ≤ `3.5°`, Max err `0.283 rad`, Peak τ `23.6 Nm`, Temp `51°C` (+0°C) | First-ever real-robot run; zero parameter changes from MuJoCo. |
| 2 | `17:48:37` | 5 s standing hold & sensor check (`v0`, `walk_sec=0`) | **PASS** | Tilt ≤ `5.7°`, Max err `0.127 rad`, Temp `43°C` (+0°C) | Verified chin L1 LiDAR produced 0 cloud frames (hardware/link fault); switched to top-mounted Mid-360s. |
| 3 | `18:00:12` | **5 s flat walk** (`v0`, exact `configs/reflex.json`) · [Video](media/real_flat_walk_5s.mp4) | **PASS** | Roll ≤ `3.9°`, Pitch ≤ `3.0°`, Yaw drift `+1.7°`, Max err `0.276 rad`, Temp `41°C` (+0°C) | Smooth 5 s straight trot (~2.5–3 m), clean stop and sit-down. |
| 4 | `18:18:50` | Mid-360s indoor avoidance — Iter 1 | Partial (stopped at obs #2) | Cleared obs #1 (`dyaw: 0°→+24°`); stopped at `0.52 m` near obs #2; Roll ≤ `3.0°`, Temp `38°C` | **Root cause**: real Go2 yaw response lagged heading command; `0.60 m` emergency stop latched while turning past obs #2. **Fix**: added bounded heading lead (`±12.6°` max), faster heading slew (`0.0065 rad/2ms`), `±89°` yaw budget, and tightened emergency stop to `0.48 m`. |
| 5 | `18:22:48` | Mid-360s indoor avoidance — Iter 2 | Partial (1-frame self-hit after obs #2) | Cleared obs #1 & #2 (`near` opened to `1.58 m`), then 1-frame jump `1.54 m → 0.43 m`; Roll ≤ `4.1°`, Temp `38°C` | **Root cause**: forward-swinging front knee/leg entered `0.43 m` outside the `bx < 0.36 m` self-filter box and triggered a 1-frame stop latch. **Fix**: expanded leg-height self-filter (`bx < 0.52 m` for `bz < 0.06 m`) and added 2-frame (200 ms) stop debounce. |
| 6 | `18:25:09` | **Mid-360s indoor avoidance — Iter 3** · [Video](media/real_lidar_avoidance.mp4) | **PASS** | **5.48 s walk**, cleared obs #1 (`dyaw +32.6°`) & obs #2 (`dyaw -6.7°`), stopped cleanly `0.42 m` before obs #3; Roll ≤ `4.1°`, Pitch ≤ `3.9°`, Temp `38°C` (+0°C) | Full multi-obstacle S-curve avoidance + terminal obstacle stop + smooth sit-down. |

---

## 5. Building & Running on a Go2

> Always start with the robot **lying down** on a clear, flat floor (free of thin wires), verify `--dry-run` and `--lidar-check` first, and keep `Ctrl+C` ready.

```bash
# 1. Build the C++ shared libraries (uses ../policy.hpp and real/avoid_long.hpp)
bash real/build_real.sh

# 2. Point to your Go2 Ethernet interface and Unitree ROS 2 message workspace
export GO2_IFACE=eth0
export UNITREE_ROS2_SETUP=/path/to/unitree_ros2/install/setup.bash

# 3. Shadow-mode dry run (read-only, NO /lowcmd published)
bash real/run_real_v0.sh --dry-run

# 4. Flat-ground v0 walk (e.g., 5 seconds)
bash real/run_real_v0.sh --walk-sec 5

# 5. Live LiDAR obstacle-detector check (read-only, robot stays still)
bash real/run_real_avoid.sh --lidar-check --check-sec 20

# 6. Live LiDAR obstacle-avoidance run (e.g., 12 seconds)
bash real/run_real_avoid.sh --walk-sec 12

# 7. Restore stock Unitree high-level control when finished
bash real/run_real_v0.sh --restore-mcf
```
