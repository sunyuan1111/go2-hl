# Real-Robot Deployment & Test Log (Unitree Go2 + Livox Mid-360s)

**Zero-shot flat gait.** The first live walking command lasted 1 s. The later 5 s video uses the same parameters. The indoor planner was revised after two hardware trials. [Telemetry, source comparison and evidence limits](docs/TRANSFER.md) · [Simulation-only checks](docs/REPRODUCE.md)

---

## 1. Hardware & Software Architecture

- **Robot**: Unitree Go2 connected via direct Ethernet to an Ubuntu 22.04 host running **ROS 2 Humble** + **CycloneDDS** (`ROS_DOMAIN_ID=0`).
- **Low-level control path**:
  - Subscribes to `/lowstate` (500 Hz) for IMU quaternion `[w, x, y, z]`, gyroscope, RPY, 12-DOF joint state `(q, dq, tau_est, temperature)`, foot forces, and wireless controller bitmask.
  - If the initial response identifies an active mode, requests release of the onboard motion service (`mcf`) via `/api/motion_switcher/request` (`api_id=1003`) before publishing `/lowcmd` at 500 Hz (`mode=0x01`, onboard motor PD with `configs/reflex.json` `kp=87.28, kd=3.81`, and bit-verified Unitree CRC32 over the 808-byte struct).
  - Maps joint arrays between MuJoCo order `[FL, FR, RL, RR]` and Go2 SDK order `[FR, FL, RR, RL]` (pure leg-pair involution; all 12 joint signs verified against live `/lowstate` lying-down and standing poses).
- **LiDAR perception path** (`real/avoid_long_bridge.cpp`):
  - Uses a top-mounted **Livox Mid-360s** via `livox_ros_driver2` (`xfer_format=0`, 10 Hz `PointCloud2` on `/livox/lidar`, ~19,968 points/frame).
  - Transforms points into Go2 body frame using live dual-IMU + floor-plane calibrated pitch (`+27.5° / 0.480 rad`, offset `[0.2718, 0.0273, 0.0436] m`), levels out body roll/pitch using the exact yaw-stripped quaternion rotation `R_level`, rejects self-body/leg hits, dynamically estimates the floor height (`z_floor`, 5th percentile) each scan, retains obstacles `0.12–0.65 m` above floor, and bins into 2° angular min-range rays (`0.2 ms` per 20k-point scan).

---

## 2. Runtime checks and limits

The archived runners interpolate stand and sit targets. Stand duration depends on measured starting joints. They check for state age over 60 ms, changed nonzero wireless button bits, excessive roll or pitch (default 35°), motor temperature (default 78°C), and walking target error over 0.85 rad. The avoidance planner also checks for missing scans after 250 ms. These are software checks on a nominal 2 ms loop.

The live loop attempts damping on exit for 1.5 s with zero stiffness and damping gain 4.0. A stop request, process exit, dropped connection or missing sensor return does not guarantee a safe physical stop. No independent emergency-stop validation is included. Treat these scripts as experimental hardware code.

## 3. AvoidLong simulation results

The [v1.0.0 notes](https://github.com/sunyuan1111/go2-hl/blob/v1.0.0/REAL_ROBOT.md) reported 20/20 on each indoor scene. The historical generator and individual rows were unavailable. The [new reproducible batch](docs/REPRODUCE.md#new-avoidlong-regression-suite) uses fresh layouts and seeds. The final planner passed 20/20 three-box corridors, 12/20 five-box slaloms and 20/20 dead ends. Eight slaloms stopped early. The [full archive](records/long.json) also includes eight shorter scene families.

The simplified ray model does not establish hardware detection of wires or low objects. See [original wire results](AVOID.md).

## 4. Chronological Real-Robot Test Log

The table summarizes the original operator observations. Labels describe demonstrations. All six 100 Hz [logs](records/real/) and [recomputed metrics](records/real/audit.json) are available. Peak angles below are rounded. All reported obstacle ranges refer to the planner at trigger time.

| # | Timestamp | Task & Config | Outcome | Key Telemetry | Notes / Strategy Changes |
|---|---|---|---|---|---|
| 1 | `17:22:44` | **Zero-shot 1 s flat walk** (`v0`, exact `configs/reflex.json`) | **PASS** | Roll ≈ `4.9°`, Pitch ≈ `3.5°`, Max err `0.283 rad`, Peak τ `23.6 Nm`, Temp `51°C` (+0°C) | First live walking attempt. Zero gait parameter changes from MuJoCo. |
| 2 | `17:48:37` | 5 s standing hold & sensor check (`v0`, `walk_sec=0`) | **PASS** | Tilt ≈ `5.7°`, Max err `0.127 rad`, Temp `43°C` (+0°C) | Verified chin L1 LiDAR produced 0 cloud frames (cause unresolved). Switched to top-mounted Mid-360s. |
| 3 | `18:00:12` | **5 s flat walk** (`v0`, exact `configs/reflex.json`) · [Video](media/real_flat_walk_5s.mp4) | **PASS** | Roll ≈ `3.9°`, Pitch ≈ `3.0°`, Yaw drift `+1.7°`, Max err `0.276 rad`, Temp `41°C` (+0°C) | Smooth 5 s straight trot (visual estimate 2.5–3 m), clean stop and sit-down. |
| 4 | `18:18:50` | Mid-360s indoor avoidance — Iter 1 | Partial (stopped at obs #2) | Cleared obs #1 (`dyaw: 0°→+24°`); triggered a stop with `nearest=0.52 m` near obs #2; Roll ≈ `3.0°`, Temp `38°C` | **Working hypothesis** — real Go2 yaw response lagged heading command. `0.60 m` emergency stop latched while turning past obs #2. **Change** — added bounded heading lead (`±12.6°` max), faster heading slew (`0.0065 rad/2ms`), `±89°` yaw budget, and tightened emergency stop to `0.48 m`. |
| 5 | `18:22:48` | Mid-360s indoor avoidance — Iter 2 | Partial (suspected 1-frame self-hit after obs #2) | Cleared obs #1 & #2 (`near` opened to `1.58 m`), then single logged jump `1.54 m → 0.43 m`; Roll ≈ `4.1°`, Temp `38°C` | **Working hypothesis** — forward-swinging front knee/leg entered `0.43 m` outside the `bx < 0.36 m` self-filter box and triggered a 1-frame stop latch. **Change** — expanded leg-height self-filter (`bx < 0.52 m` for `bz < 0.06 m`) and added 2-frame (200 ms) stop debounce. |
| 6 | `18:25:09` | **Mid-360s indoor avoidance — Iter 3** · [Video](media/real_lidar_avoidance.mp4) | **Demo completed** | **5.48 s walk**, cleared obs #1 (`dyaw +32.6°`) & obs #2 (`dyaw -6.7°`), latched `Blocked` with `nearest=0.424 m` near obs #3; Roll ≈ `4.1°`, Pitch ≈ `3.9°`, Temp `38°C` (+0°C) | Full multi-obstacle S-curve avoidance + terminal obstacle stop + smooth sit-down. |

---

## 5. Building & Running on a Go2

**Live mode can command motion immediately after startup.** The hardware wrappers default to live operation. They are not part of the offline reproduction commands. Review the runner, mounting-specific calibration, device settings and site procedures before any deployment. The [example Livox configuration](real/mid360s_config.example.json) requires local configuration.

The historical host used the ROS 2 Humble system Python with `rclpy`, `sensor_msgs`, `unitree_go`, `unitree_api`, CycloneDDS and NumPy. Avoidance also requires a running Livox driver publishing the configured PointCloud2 topic. Exact driver and firmware revisions were not recorded.

### Build and read-only diagnostics

```bash
bash real/build_real.sh
export GO2_IFACE=eth0
export UNITREE_ROS2_SETUP=/path/to/unitree_ros2/install/setup.bash
bash real/run_real_v0.sh --dry-run
bash real/run_real_avoid.sh --lidar-check --check-sec 20
```

### Live command reference

These are separate examples of state-changing actions. The examples document the interface. The historical command lines were not captured.

| Action | Command |
|---|---|
| Flat walking | `bash real/run_real_v0.sh --walk-sec 5` |
| LiDAR avoidance | `bash real/run_real_avoid.sh --walk-sec 12` |
| Request restoration of the stock motion service | `bash real/run_real_v0.sh --restore-mcf` |
