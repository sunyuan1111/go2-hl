# Go2 — Zero-shot walking with an analytical gait

A Unitree Go2 walked on the first recorded hardware attempt using the same 15 gait parameters as in MuJoCo. The first command lasted **1 second**. The **5-second video** below shows a later walk with the same gait. The controller uses no neural networks. A language model helped develop it offline.

[Interactive 3D MuJoCo WASM lab](https://sunyuan1111.github.io/go2-hl/) · [How the agent changed the code](docs/ITERATIONS.md) · [18 development commits](docs/HISTORY.md) · [Reproduce on CPU](docs/REPRODUCE.md) · [Sim-to-real evidence](docs/TRANSFER.md)

| Zero-shot gait · 5 s demonstration | Livox Mid-360s · third avoidance trial |
|---|---|
| [![Play flat walk](media/real_flat_walk_5s.png)](media/real_flat_walk_5s.mp4) | [![Play LiDAR trial](media/real_lidar_avoidance.png)](media/real_lidar_avoidance.mp4) |
| [Video](media/real_flat_walk_5s.mp4) · [500 walking samples](records/real/real_v0_live_20261231_180012.jsonl) | [Video](media/real_lidar_avoidance.mp4) · [549 walking samples](records/real/real_avoid_live_20261231_182509.jsonl) |
| Peak absolute roll 3.925°, pitch 3.019°, yaw change +1.65°. | The Go2 passed two obstacles and stopped. The planner was revised twice using hardware feedback. |

**Scope.** Zero-shot applies to the flat gait. The recorded walk is a demonstration. The terrain results below are simulation-only. The avoidance log reports a body-frame range of 0.424 m when stopping was triggered. Final physical clearance was not measured.

## What changed

- **Flat gait.** Analytical diagonal trot, closed-form leg IK, IMU feedback and joint PD. After failures under lateral pushes, the agent added a decaying recovery response. The final controller passed 200/200 strong simulated pushes. Disabling the reflex with the other parameters unchanged yielded 198/200.
- **[Terrain](TERRAIN.md).** With gait parameters fixed, a search over 16 code rules raised the paired pass count from 301/540 to 512/540. Stair ascent improved from 0/60 to 59/60. The selected terrain controller costs more mechanical work per metre.
- **[Obstacle avoidance](AVOID.md).** The original 480 paired cases include failures on thin wires. The final 35-direction planner passed [211/220 new simulation trials](docs/REPRODUCE.md#new-avoidlong-regression-suite), including 12/20 five-box slaloms. None registered obstacle contact.
- **[Hardware](REAL_ROBOT.md).** The runner maps IMU and joint measurements from `/lowstate` to joint targets and PD gains on `/lowcmd`. The gait uses [policy.hpp](policy.hpp) and [configs/reflex.json](configs/reflex.json). The [telemetry audit](records/real/audit.json) covers all six archived live runs.

## Round 1 · Flat-Ground Push Recovery (MuJoCo)

Pure CPU · MuJoCo 3.10.0 · 500 Hz physics and control.

The initial analytical trot (`cdc9a29`) with diagonal phase pairing, closed-form leg IK, IMU heading/roll feedback, and joint PD walked `0.763 m`. After 12 generations of flat-ground parameter search (`2e5e818`), it walked `2.651 m`, but passed `0/8` against 160 N lateral pushes across 8 gait phases.

The three parameter searches totalled 12,840 evaluations. The last search included the new roll/roll-rate reflex (`29ba6d7`). The frozen result (`35ce709`) is stored in `configs/reflex.json`. Original IDs are mapped to [public commits](docs/HISTORY.md).

| Version | Flat Distance | Normal Disturbances | Strong Lateral Push | Fixed 160 N × 8 Phases |
|---|---:|---:|---:|---:|
| Flat search | 2.651 m | 200/200 | 99/200 | 0/8 |
| Normal disturbance search | 2.687 m | 200/200 | 151/200 | 8/8 |
| Final params (reflex ablated) | 2.757 m | 200/200 | 198/200 | 8/8 |
| **Final (`configs/reflex.json`)** | **2.730 m** | **200/200** | **200/200** | **8/8** |

Out-of-range lateral push tests (`185–260 N`, seed `207614`) passed `181/200`. Extended 30 s flat-ground and push rollouts (`records/flat30/`) passed `240/240` across `v0` and `v5`.

### Evaluation Criteria
- 7.5 s rollout at 500 Hz (1 s stand settle, 5.5 s walk with 0.25 s ramps, 1 s stop settle).
- Pass requires: forward distance ≥ 2.0 m, max lateral drift ≤ 0.45 m, |yaw| ≤ 30°, peak tilt ≤ 35°, min height ≥ 0.17 m, end height ≥ 0.21 m, absolute final-second change in x ≤ 0.18 m, absolute end velocity along x < 0.1 m/s.
- Search traces and reports are archived in `records/*.jsonl`, `records/report.json`, and `records/limits.json`.

---

## Simulation Reproduction

Use Linux x86-64, Python 3.11 and g++ with C++17. Run from the repository root in a full Git clone. [Setup, seeds and expected results](docs/REPRODUCE.md) are included. No ROS or robot is needed.

```bash
python3.11 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt

bash reproduce.sh quick    # Test committed HEAD in a disposable local clone
bash reproduce.sh full     # Also rerun searches, long courses and benchmark suites
```

For the optional 3D viewer, run the following in the same environment.

```bash
bash run.sh check          # Verify C++ build, model, and frozen flat policy
bash run.sh terrain-check  # Verify terrain policy and archived outcomes
python avoid_check.py      # Verify obstacle-avoidance replays and stop timing
bash run.sh replay         # Generate 3D web replay assets into out/
bash run.sh serve          # Launch local 3D viewer on http://127.0.0.1:8765/
```

Viewer pages
- `http://127.0.0.1:8765/` — Flat-ground & push recovery 3D viewer
- `http://127.0.0.1:8765/?terrain` — 540-scenario terrain comparison viewer
- `http://127.0.0.1:8765/?avoid` — Interactive obstacle-avoidance viewer

Run individual evaluations to keep outputs in `out/`.

```bash
bash run.sh eval
bash run.sh terrain-eval
python avoid.py 48025 40 out/avoid-repeat.json
bash run.sh long-eval --check
bash run.sh bridge-check
python audit_logs.py --check
```

---

## Repository Structure

| Path | Description |
|---|---|
| `policy.hpp`, `configs/reflex.json` | Core analytical trot gait, IK, IMU feedback, and frozen `v0` parameters |
| `terrain_policy.hpp`, `reflexes.hpp`, `selected.hpp` | Terrain-adaptive control rules (`v5`) |
| `avoid.hpp`, `arena.cpp`, `avoid.py` | Frozen Round-3 LiDAR avoidance benchmark |
| `real/` | Real Unitree Go2 ROS 2 bridge, CRC32 packer, `avoid_long.hpp`, and Mid-360s runner |
| `records/` | Frozen simulation benchmarks (`records/terrain/`, `records/avoid/`, `records/flat30/`) and real-robot flight logs (`records/real/`) |
| `media/` | Real-robot demonstration videos and thumbnails |
| `web/`, `serve.py` | Local Three.js 3D replay viewer (simulation only; no hardware routes) |
| `model/` | MuJoCo Go2 MJCF model and meshes |

---

## Attribution & Licenses

- This project contributes the analytical gait, recovery rules, structure search, closed-loop planners, evaluation tooling and ROS 2 bridge under the [MIT License](LICENSE).
- Go2 MuJoCo model (`model/go2.xml`, `model/scene_flat.xml`, `model/assets/`): adapted from [iit-DLSLab/sim2real-robot-identification](https://github.com/iit-DLSLab/sim2real-robot-identification); upstream commit hash and license are preserved in `model/source-commit` and `model/LICENSE`.
- Web 3D viewer uses Three.js r169 and OrbitControls; license preserved in `web/three.LICENSE`.
- No proprietary vendor gait code or neural network weights are included.
