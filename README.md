# Go2 Analytic Locomotion & LiDAR Obstacle Avoidance (No Neural Networks)

A pure-code, zero-neural-network locomotion and real-time 3D LiDAR obstacle avoidance stack for the **Unitree Go2**, developed iteratively with LLM-assisted control design and verified both in **MuJoCo** and on **real Go2 hardware** at 500 Hz.

- **Zero neural networks / zero RL weights**: analytical trot foot trajectories, closed-form leg IK, IMU roll/yaw feedback, joint PD, and a 2D corridor-scoring LiDAR planner (`policy.hpp`, `avoid.hpp`, `real/avoid_long.hpp`).
- **Real-robot verified (zero-shot sim-to-real)**: first-try 1 s zero-shot walk, 5 s straight flat walk (max roll `3.9°`, yaw drift `+1.7°`), and multi-obstacle indoor S-curve LiDAR avoidance with Livox Mid-360s (clearing two staggered obstacles and cleanly braking `0.42 m` before the third, max roll `4.1°`).
- **Reproducible records**: all simulation benchmarks, search traces, and 100 Hz real-robot flight logs are archived in `records/`.

---

## Real-Robot Demos

| 5s Zero-Shot Flat Walk (`v0`) | Indoor Multi-Obstacle LiDAR Avoidance (`AvoidLong` + Mid-360s) |
| :---: | :---: |
| [![5s Flat Walk](media/real_flat_walk_5s.png)](media/real_flat_walk_5s.mp4) | [![LiDAR Avoidance](media/real_lidar_avoidance.png)](media/real_lidar_avoidance.mp4) |
| [Download / Watch MP4](media/real_flat_walk_5s.mp4) · Roll ≤ `3.9°`, Pitch ≤ `3.0°`, Yaw drift `+1.7°` | [Download / Watch MP4](media/real_lidar_avoidance.mp4) · S-curve past 2 boxes + clean stop at `0.42 m`, Roll ≤ `4.1°` |

Full real-robot deployment notes, safety architecture, hardware calibration, and chronological iteration logs: **[REAL_ROBOT.md](REAL_ROBOT.md)** · raw 100 Hz telemetry in [`records/real/`](records/real/).

---

## Project Overview

- **Round 1 — Flat-ground gait & lateral push recovery** (below): 500 Hz analytical trot + lateral roll/lean reflex; `200/200` on normal and strong lateral pushes, `181/200` on out-of-distribution pushes (`185–260 N`).
- **Round 2 — Terrain & control-structure search** ([TERRAIN.md](TERRAIN.md)): 16 composable rules evaluated over 540 held-out terrain trials; improves pass rate from `301/540` (`v0`) to `512/540` (`v5`, including `59/60` climbing 3 steps and `54/60` descending 3 steps).
- **Round 3 — Start/stop & LiDAR obstacle avoidance** ([AVOID.md](AVOID.md)): 12-scenario simulation suite (`480` paired trials) plus upgraded indoor corridor planner (`real/avoid_long.hpp`) achieving `20/20` (0 contacts) on 20 s indoor 3-box corridors, 5-box slaloms, and dead-end corridors.
- **Round 4 — Real Unitree Go2 deployment** ([REAL_ROBOT.md](REAL_ROBOT.md)): ROS 2 Humble + CycloneDDS low-level bridge (`/lowstate` → C++ policy → `/lowcmd` with bit-verified Unitree CRC32) and live 10 Hz Livox Mid-360s point-cloud pipeline (`0.2 ms` per 19,968-point frame).

---

## Round 1 · Flat-Ground Push Recovery (MuJoCo)

Pure CPU · MuJoCo 3.10.0 · 500 Hz physics and control.

The initial analytical trot (`cdc9a29`) with diagonal phase pairing, closed-form leg IK, IMU heading/roll feedback, and joint PD walked `0.763 m`. After 12 generations of flat-ground parameter search (`2e5e818`), it walked `2.651 m`, but failed `0/8` against 160 N lateral pushes across 8 gait phases.

Adding a roll/roll-rate lateral-lean reflex (`29ba6d7`) and running paired evolutionary search across 12,840 evaluations (`35ce709`) yielded the frozen flat-ground controller `configs/reflex.json`:

| Version | Flat Distance | Normal Disturbances | Strong Lateral Push | Fixed 160 N × 8 Phases |
|---|---:|---:|---:|---:|
| Flat search | 2.651 m | 200/200 | 99/200 | 0/8 |
| Normal disturbance search | 2.687 m | 200/200 | 151/200 | 8/8 |
| Final params (reflex ablated) | 2.757 m | 200/200 | 198/200 | 8/8 |
| **Final (`configs/reflex.json`)** | **2.730 m** | **200/200** | **200/200** | **8/8** |

Out-of-range lateral push tests (`185–260 N`, seed `207614`) passed `181/200`. Extended 30 s flat-ground and push rollouts (`records/flat30/`) passed `240/240` across `v0` and `v5`.

### Evaluation Criteria
- 7.5 s rollout at 500 Hz (1 s stand settle, 5.5 s walk with 0.25 s ramps, 1 s stop settle).
- Pass requires: forward distance ≥ 2.0 m, max lateral drift ≤ 0.45 m, |yaw| ≤ 30°, peak tilt ≤ 35°, min height ≥ 0.17 m, end height ≥ 0.21 m, final-second displacement ≤ 0.18 m, end speed < 0.1 m/s.
- Search traces and reports are archived in `records/*.jsonl`, `records/report.json`, and `records/limits.json`.

---

## Simulation Reproduction

Requires Linux x86-64 (or macOS with matching MuJoCo build), Python 3.11+, and `g++` (C++17).

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt

bash run.sh check          # Verify C++ build, model, and frozen flat policy
bash run.sh terrain-check  # Verify terrain policy and archived outcomes
python avoid_check.py      # Verify obstacle-avoidance replays and stop timing
bash run.sh replay         # Generate 3D web replay assets into out/
bash run.sh serve          # Launch local 3D viewer on http://127.0.0.1:8765/
```

Open:
- `http://127.0.0.1:8765/` — Flat-ground & push recovery 3D viewer
- `http://127.0.0.1:8765/?terrain` — 540-scenario terrain comparison viewer
- `http://127.0.0.1:8765/?avoid` — Interactive obstacle-avoidance viewer

To re-run full batch evaluations (outputs go to `out/`, without overwriting `records/`):

```bash
bash run.sh eval
bash run.sh terrain-eval
python avoid.py 48025 40 out/avoid-repeat.json
```

---

## Repository Structure

| Path | Description |
|---|---|
| `policy.hpp`, `configs/reflex.json` | Core 49-line analytical trot gait, IK, IMU feedback, and frozen `v0` parameters |
| `terrain_policy.hpp`, `reflexes.hpp`, `selected.hpp` | Terrain-adaptive control rules (`v5`) |
| `avoid.hpp`, `arena.cpp`, `avoid.py` | Frozen Round-3 LiDAR avoidance benchmark |
| `real/` | Real Unitree Go2 ROS 2 bridge, CRC32 packer, `avoid_long.hpp`, and Mid-360s runner |
| `records/` | Frozen simulation benchmarks (`records/terrain/`, `records/avoid/`, `records/flat30/`) and real-robot flight logs (`records/real/`) |
| `media/` | Real-robot demonstration videos and thumbnails |
| `web/`, `serve.py` | Local Three.js 3D replay viewer (simulation only; no hardware routes) |
| `model/` | MuJoCo Go2 MJCF model and meshes |

---

## Attribution & Licenses

- Project code: [MIT License](LICENSE).
- Go2 MuJoCo model (`model/go2.xml`, `model/scene_flat.xml`, `model/assets/`): adapted from [iit-DLSLab/sim2real-robot-identification](https://github.com/iit-DLSLab/sim2real-robot-identification); upstream commit hash and license are preserved in `model/source-commit` and `model/LICENSE`.
- Web 3D viewer uses Three.js r169 and OrbitControls; license preserved in `web/three.LICENSE`.
- No proprietary vendor gait code or neural network weights are included.
