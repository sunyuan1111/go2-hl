# Zero-shot transfer on a Unitree Go2

[5 s video](../media/real_flat_walk_5s.mp4) · [Avoidance video](../media/real_lidar_avoidance.mp4) · [All six logs](../records/real/) · [Chronology](../REAL_ROBOT.md) · [Checksums](../records/real/SHA256SUMS)

## What transferred

**Zero-shot refers to the flat v0 gait.** The first recorded live walking attempt completed a 1 s command with the simulation parameters. That is one observed first attempt (1/1). A subsequent 5 s walk used the same gait. The 5 s video shows this later run. The record contains no video for the first 1 s trial. These are demonstrations with different durations. A repeated-trial reliability estimate is outside this report.

| Component | Hardware-driven changes | Evidence |
|---|---:|---|
| Analytical gait and 15 v0 parameters | 0 reported | [Policy](../policy.hpp), [parameters](../configs/reflex.json), [first walk](../records/real/real_v0_live_20261231_172244.jsonl), [5 s walk](../records/real/real_v0_live_20261231_180012.jsonl) |
| Robot interface and sensing | Adapted | Joint reordering, ROS 2 PD messages, stand/sit transitions, yaw initialization, top LiDAR extrinsics and floor estimation |
| Indoor avoidance | 2 feedback rounds | [18:18:50](../records/real/real_avoid_live_20261231_181850.jsonl), [18:22:48](../records/real/real_avoid_live_20261231_182248.jsonl), [18:25:09](../records/real/real_avoid_live_20261231_182509.jsonl) |

Avoidance walking spans were 3.58, 3.90 and 5.48 s. Trial starts span 6 min 19 s. This interval excludes earlier development and calibration. The first stop prompted heading lead, slew and stop threshold changes. A return that jumped from 1.543 to 0.433 m prompted a wider leg filter and two-scan debounce. A knee return was suspected. Raw point clouds are unavailable to verify its origin. All three runs latched `Blocked`. Passing two obstacles in the last video is a qualitative observation.

The last run first logged `Blocked` at t = 11.1584 s with `nearest = 0.424` m and `drive = 0.986`. [AvoidLong](../real/avoid_long.hpp) measures minimum forward x in a leveled body-frame corridor with |y| < 0.36 m. The narrower emergency corridor uses |y| < 0.24 m. Once latched, `scan` returns before refreshing the distance. The robot was still decelerating. **The final clearance between the robot and the obstacle was not measured.**

## What is shared

Both MuJoCo and the [hardware bridge](../real/v0_bridge.cpp) call `Policy::step`. The real [flat runner](../real/real_v0_test.py) uses the IMU quaternion and gyro, explicit drive, zero heading offset and joint PD. Its startup reads current joints, interpolates a stand, settles, resets yaw, executes the requested walk, holds, then interpolates back. The wireless button check requests a stop. It does not set gait direction or speed. The [avoidance bridge](../real/avoid_long_bridge.cpp) feeds the [same planner as the long simulator](../real/arena_long.cpp) with filtered Livox hits. The original `avoid.hpp` benchmark and v5 terrain policy are separate simulation experiments.

[Offline bridge check](../bridge_sim.py) loads the v0 shared library from a separate output directory. It reads the runner's syntax to check the two 0.25 s ramps and policy time, then uses the same leg permutation and command limits. It never imports ROS or the live runner. The reference run started in MuJoCo's standing keyframe, held for 0.5 s, walked, then held for 0.5 s. It excludes physical stand-up, sit-down, asynchronous communications and motor transients.

| WALK command | Simulated forward travel | Simulated peak tilt | Logged hardware peak absolute roll / pitch |
|---|---:|---:|---:|
| 1 s | 0.328 m | 3.20° | 4.88° / 3.50° |
| 5 s | 2.458 m | 3.04° | 3.925° / 3.019° |

Peak tilt and the separate Euler maxima are different quantities. The logs do not measure world displacement. The historical 7.5 s flat benchmark uses a 5.5 s walking envelope, so use `bash run.sh bridge-check` for the two hardware durations.

## Post-run checks

On the recorded Ubuntu host, both final C++ bridge sources, `avoid_long.hpp` and `arena_long.cpp` matched the deployment copies byte for byte. The published Python runners changed only the default repository path. The six JSONL files matched the stored live logs. Rebuilding the two shared objects from published sources on the same host matched the saved binaries byte for byte.

| Artifact | SHA-256 on the reference build |
|---|---|
| `libv0_policy.so` | `08357c0205aa3a0ca937134e18e8d3cd5bb0d4be73d9a6c350893c7c07b3433a` |
| `libavoid_long.so` | `66f73035d46f588e89c273b47180b88e20af6de08d309bf8a8cd4f5e3cfe1435` |

To verify the released artifacts and inspect the commands, run from an isolated clone with the [Linux environment](REPRODUCE.md).

```bash
sha256sum -c records/real/SHA256SUMS
python audit_logs.py --check
bash run.sh bridge-check
bash real/build_real.sh
sha256sum out/libv0_policy.so out/libavoid_long.so
```

Build hashes can differ with toolchain versions. The commands above only read data, compile libraries and simulate. Keep builds separate from any deployment directory.

### Does the telemetry match the gait?

[Audit script](../audit_logs.py) · [Per-run measurements](../records/real/audit.json)

For each commanded thigh and knee angle, invert the planar IK using `x = −0.426 cos(knee/2) sin(thigh + knee/2)`. In each diagonal pair the two legs share a phase and have opposite steering terms. Averaging cancels steering. Compare this mean to the public gait's trim, reach, duty, logged drive and phase. The fit searches only the transition time between the last settle sample and first walking sample. The same time search is used for a 2.3 Hz frequency control, holding all other parameters fixed.

For the five walking logs, the 3.1 Hz trajectory gives **0.0145–0.0448 mm RMS** error in the diagonal mean. The 2.3 Hz control gives 59.2–61.8 mm. This tests the structure of the logged joint targets. It says nothing about physical foot-position accuracy. The standing check has no walking samples.

### Evidence limits

The two published videos were edited after the trials. Identifying markings on the robot body were painted out frame by frame and the video was re-encoded to H.264. The fill can also smudge nearby parts of the body and front leg. Frame count, playback speed and audio are unchanged. The media hashes in `SHA256SUMS` refer to these edited files.

The first public snapshot [d1d32cc](https://github.com/sunyuan1111/go2-hl/commit/d1d32cc56c7d934b0a4ac9a13ed1be150aea4ec7) was published after the trials. Hashes above are retrospective. The logs do not embed the running binary hash, exact invocation, service state, remote inputs, synchronized video ID, raw gyro stream or point clouds. They cannot establish a unique link between the filmed run and the executable. The two earlier avoidance implementations were not preserved. A future recording can bind these by capturing a common run ID, commit, dirty status, executable and configuration hashes, start command, stock service state, inputs and continuous video before motion.
