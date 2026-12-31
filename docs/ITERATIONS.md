# How the Go2 controller changed

[18 code revisions](HISTORY.md) · [Simulation methods](REPRODUCE.md) · [Hardware evidence](TRANSFER.md)

The simulation work used OpenAI Codex Desktop. The project session identifies the model as **GPT-6.3 Astra** (`gpt-6.3-astra`), listed in the [public Codex model documentation](https://developers.openai.com/codex/models/). The session recorded client version `0.180.0-alpha.5.1`. This attribution covers the flat, terrain and original simulated avoidance work. The hardware development artifacts do not identify the model used for those later edits.

The human selected the robot, task and constraints. Codex proposed and edited control code after inspecting failures. Python programs evaluated parameters and combinations of rules under fixed budgets. All deployed commands come from numerical code. No language model, NN policy, learned weights or vendor walking service is needed to run the simulations. Replaying the search uses the committed implementations and seeds. Repeating a prompt can produce different code.

## 1. Flat walking and recovery

**Task, paraphrased** — Get a Go2 walking with analytical code, inject disturbances, then use failed trials to improve recovery.

The [initial gait](https://github.com/sunyuan1111/go2-hl/commit/e4f63d2807358dc5d269703bfc4d6309ed103a42) covered 0.763 m. The [first search winner](https://github.com/sunyuan1111/go2-hl/commit/f01c5cd3ae9f1b788fc985da689e604265cbf2bc) covered 2.651 m on level ground but passed none of eight 160 N pushes applied at different phases. Merely scoring forward progress hid a balance problem.

[Code change](https://github.com/sunyuan1111/go2-hl/commit/8709d5bf59b6f5526a79fa10fe579a5dd517c69f) — Predict lean from roll and roll rate. Keep a decaying alert after an impulse so the next supporting pair can react. Shift the unloaded leg farther in the direction of the fall. Search the new gains along with the gait parameters. [Freeze](https://github.com/sunyuan1111/go2-hl/commit/f7e3fdc9609a3b37a577ccc36aac8c293f47e8f1) before the held-out evaluation.

**Result** — The flat winner, robust search and final reflex passed 99, 151 and 200 of 200 strong pushes respectively. With the final gait parameters retained and the three reflex terms zeroed, 198 passed. The paired ablation isolates a two-trial gain on this suite. The full 101-trial gain includes retuning and changes to the training distribution. [Raw trials](../records/report.json) · [candidate traces](../records/reflex.jsonl)

## 2. Slopes and steps

**Task, paraphrased** — Change the algorithm structure instead of tuning the same parameters. Test slopes, stairs and mixed terrain.

On all 12 development staircases the original controller failed. In one 5 cm step case the front foot center stalled at x ≈ 0.538 m and z ≈ 0.022 m against a riser at x = 0.56 m. A stable body could still mean no progress. [Baseline](../records/terrain/d0.json)

[First revision](https://github.com/sunyuan1111/go2-hl/commit/420b5933f26fb9d25fb4f10d5eb53fbde3bbc118) — Pitch-based placement worked on both development slopes but left stair ascent at 0/12. A longer swing clearance window and bounded target lead raised stair passes to 3/12 and 4/12. Flat passes fell to 8/12 and 7/12. [Development trials](../records/terrain/d123.json)

[Structural search](https://github.com/sunyuan1111/go2-hl/commit/c87b853a0f903c3c9636825a01dacf3a51c4412a) — Keep the 15 flat parameters fixed. Make 16 branches switchable, including leg-specific rules and obstruction memory. Rank 9 generations of 24 rule masks on 16 development cases, then rerank 8 finalists on all 60 development cases. [Search trace](../records/terrain/round1.jsonl) · [freeze](https://github.com/sunyuan1111/go2-hl/commit/f036cc0861683d167e70388853215e3697acbb5f)

**Result** — Mask 10353 selected six rules. On the same 540 evaluation cases, v0 passed 301, v1 passed 311, v4 passed 329 and v5 passed 512. Changing only the lift profile between v4 and v5 raised stair ascent from 5/60 to 59/60. Flat absolute mechanical work also increased from 118.5 to 293.7 J/m compared with v0. The hardware demos use v0. [Results and caveats](../TERRAIN.md)

## 3. Range sensing and stopping

**Task, paraphrased** — Add start, stop and obstacle handling using simulated range returns.

The [first simulated scanner](https://github.com/sunyuan1111/go2-hl/commit/eb97361395fdf422b91674d59104ac28c9d9f590) missed the 22 mm cable protector in 10/10 development trials. [More downward rays](https://github.com/sunyuan1111/go2-hl/commit/f32a714bfe2233d6b2c2a94537896bef618202e8) exposed noisy floor returns and false stops. The [next change](https://github.com/sunyuan1111/go2-hl/commit/8bbd4980ecddcf9de39cfea1c3fcbf74f004317e) used a slope-dependent floor rejection threshold and scored two passing corridors. The frozen steering policy passed 35/40 cable-protector trials, 11/40 staggered pairs and **0/40** thin-wire trials. [Three development archives and paired evaluation](../records/avoid/)

The subsequent [AvoidLong](../real/avoid_long.hpp) planner scores 35 corridors. The [hardware chronology](../REAL_ROBOT.md#4-chronological-real-robot-test-log) records two feedback-driven revisions. Only the final planner source survived in the deployment directory. We retained all three telemetry files and have not recreated missing source versions from descriptions.

## Repeating the investigation

Use the public IDs in the [revision map](HISTORY.md) for checkout. Inspect changes with `git diff f01c5cd 8709d5b -- policy.hpp research.py` or `git diff 420b593 f036cc0 -- terrain_policy.hpp reflexes.hpp discover.py selected.hpp`. Run benchmarks from the current main revision, which includes the complete model and records.

A reusable agent task for a new experiment follows. This is a reconstruction of the task, not a verbatim chat export.

> Use only the development split. Report a failure with a seed and an observable symptom. Propose a code-level change that can use only the existing sensor inputs. Keep the original version available. Run paired cases and report regressions as well as gains. Freeze the candidate before evaluating on a new split. Do not read held-out outcomes to tune the policy or send any device commands.
