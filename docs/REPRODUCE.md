# Reproduce the experiments

Run in a full Git clone on Linux x86-64. The reference machine ran Ubuntu 22.04.5 LTS, Python 3.11.15, g++ 11.4.0, MuJoCo 3.10.0 and NumPy 1.26.0. You need Git, Bash, g++, Python with venv, and standard Linux utilities. The build scripts link Linux shared libraries. All checks use CPU simulation or read archived files. They require no GPU, robot, ROS, API key or LLM.

```bash
git clone https://github.com/sunyuan1111/go2-hl.git
cd go2-hl
python3.11 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
bash reproduce.sh quick
bash reproduce.sh full
```

Both modes test the current **committed HEAD** in a temporary local clone and remove that clone on exit. The printed revision identifies what ran. They ignore uncommitted edits. Use the individual commands below from the project root to keep the results in `out/`. Run individual experiments in a fresh copy. Several search logs use exclusive creation.

| Check | What it verifies |
|---|---|
| `quick` | SHA-256 manifest, six telemetry files, flat recovery, terrain model and sample replays, original avoidance and stop checks, v0 bridge simulation, viewer export |
| `full` | Quick checks plus the 220-case AvoidLong suite, flat and out-of-distribution evaluations, 4 × 540 terrain rollouts, 480 pairs of avoidance runs, terrain rule search, three flat searches, and 240 extended rollouts |

The full check compares the numerical flat and terrain archives after dropping only the old revision fields. It checks all three winning parameter files and the selected terrain header. It compares the original avoidance and extended rollout files byte for byte. AvoidLong uses `rtol=1e-6` and `atol=1e-7` for metrics plus exact case and verdict equality. Different compiler, math or simulation builds may produce differences. A passing regression check means the stored outcomes were reproduced, including task failures.

## Individual experiments

```bash
bash run.sh check
bash run.sh eval
bash run.sh terrain-eval
python avoid.py 48025 40 out/avoid-repeat.json
bash run.sh bridge-check
bash run.sh long-eval --check
python audit_logs.py --check
```

The [search procedure](ITERATIONS.md) can be rerun with `bash run.sh search` after `bash run.sh check` and with `bash run.sh terrain-search`. Flat, robust and reflex seeds are 123, 424 and 587. Their 768, 5,016 and 7,056 candidate-environment evaluations sum to 12,840. The terrain search uses seed 121. [Terrain splits and labels](../TERRAIN.md) · [Original avoidance definitions](../AVOID.md)

For the initial flat evaluation the ten outputs are forward displacement, maximum lateral deviation, peak tilt, maximum absolute yaw, minimum base height, integrated absolute joint work, absolute final-second change in x, integrated forward-speed error, terminal base height and terminal forward velocity. Units are metres, degrees, joules and seconds as applicable. The terrain runner appends minimum foot x and elapsed time. See [sim.cpp](../sim.cpp) and [research.py](../research.py).

## New AvoidLong regression suite

[Driver](../long_eval.py) · [All 220 cases](../records/long.json) · [Planner](../real/avoid_long.hpp) · [Simulator](../real/arena_long.cpp)

The original indoor batch generator, seed list and trial rows were unavailable. This is a **new** evaluation of the published final planner, defined in commit `658fc7b`. It does not reproduce the exact layouts reported in v1.0.0. The test was run without changing the planner. Each scene family reuses seeds 813701 through 813720. Every row stores geometry, actuator delay in ticks, ray dropout, friction, stop and dropout times, the nine output fields and the verdict. Timing uses simulation seconds from reset.

| Scene | Passed | Trials with contact | Mean final x (m) | Maximum tilt (°) |
|---|---:|---:|---:|---:|
| 3 boxes in corridor | 20/20 | 0 | 10.679 | 5.22 |
| 5 staggered boxes | 12/20 | 0 | 7.791 | 5.48 |
| Dead end | 20/20 | 0 | 6.455 | 4.34 |
| Clear | 20/20 | 0 | 4.803 | 4.34 |
| Box | 20/20 | 0 | 4.605 | 5.36 |
| Pole | 20/20 | 0 | 4.736 | 5.85 |
| Low | 20/20 | 0 | 4.623 | 5.29 |
| Gap | 20/20 | 0 | 4.803 | 4.34 |
| Clutter | 19/20 | 0 | 4.589 | 5.46 |
| Sensor loss | 20/20 | 0 | 1.807 | 4.32 |
| Manual stop injection | 20/20 | 0 | 1.942 | 4.32 |

**211 of 220 passed.** Eight slalom attempts stopped early with `Blocked`. Clutter seed 813704 reached the time limit without contact but exceeded the lateral limit at 1.704 m. Sensor loss and injected stop test stopping behavior. Do not interpret the total as a navigation success probability.

Each long scene has a 3 m clear width. Gait starts at 1 s, the deadline is 21 s and one extra second allows settling. The simulator samples range at 10 Hz and runs control at 500 Hz. It uses synthetic rays and ideal attitude rather than the Livox sensor pipeline. All scenes require no group-4 contact, tilt ≤35°, terminal horizontal speed ≤0.1 m/s and displacement after the stop latch ≤0.22 m.

For three and five boxes the episode must end in `Done` and finish at least 0.34 m beyond the last box's far edge. For a dead end the planner must latch `Blocked` with final x in [5, 6.55) m. The other eight cases use [the original criteria](../avoid.py) with a 10 s deadline. The simulated sensor does not establish performance against people, moving objects, wires or unmodeled obstacles.
