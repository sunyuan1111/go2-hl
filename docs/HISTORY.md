# Simulation development history

The second parent of the history import contains the 18 development snapshots in order. Original revision IDs in the reports refer to the first column. Click a public commit for its code diff. For a local comparison, run `git diff <public-before> <public-after> -- policy.hpp terrain_policy.hpp reflexes.hpp` in a full clone.

The import preserves source dates, controller code, evaluation code, models and experiment records. Author contact details, local deployment settings, private network references and an operator handoff were omitted or sanitized. This changes Git IDs. The public release and tag remain intact. The hardware experiments were made outside this history. Its last commit does not identify a hardware executable.

| Original | Public | Change |
|---|---|---|
| `cdc9a29` | [`e4f63d2`](https://github.com/sunyuan1111/go2-hl/commit/e4f63d2807358dc5d269703bfc4d6309ed103a42) | Start from Go2 system identification model and diagonal IK trot with joint PD |
| `2e5e818` | [`f01c5cd`](https://github.com/sunyuan1111/go2-hl/commit/f01c5cd3ae9f1b788fc985da689e604265cbf2bc) | Freeze flat-ground search winner before disturbance tests |
| `29ba6d7` | [`8709d5b`](https://github.com/sunyuan1111/go2-hl/commit/8709d5bf59b6f5526a79fa10fe579a5dd517c69f) | Add IMU-driven lateral recovery and temporary widening after 160 N falls |
| `35ce709` | [`f7e3fdc`](https://github.com/sunyuan1111/go2-hl/commit/f7e3fdc9609a3b37a577ccc36aac8c293f47e8f1) | Freeze controller parameters and evaluation criteria before held-out benchmark |
| `9b1c959` | [`afc5774`](https://github.com/sunyuan1111/go2-hl/commit/afc57744bd99a99809c00c1c31e2a630356436dc) | Archive full search history and add LAN replay, custom trials and extrapolation benchmark |
| `0b99446` | [`f0ecaff`](https://github.com/sunyuan1111/go2-hl/commit/f0ecaff9a566a55b40def944c86d3dcb370f34b8) | Freeze blind terrain protocol and measure the original flat controller |
| `1da6c40` | [`420b593`](https://github.com/sunyuan1111/go2-hl/commit/420b5933f26fb9d25fb4f10d5eb53fbde3bbc118) | Compare pitch capture, separated swing clearance and bounded actuator lead |
| `22f6309` | [`c87b853`](https://github.com/sunyuan1111/go2-hl/commit/c87b853a0f903c3c9636825a01dacf3a51c4412a) | Search discrete sensor and trajectory rules with delayed toe obstruction state |
| `3ac653e` | [`f036cc0`](https://github.com/sunyuan1111/go2-hl/commit/f036cc0861683d167e70388853215e3697acbb5f) | Freeze development winner and matched old-lift ablation for blind tests |
| `49e7dce` | [`83001b4`](https://github.com/sunyuan1111/go2-hl/commit/83001b4a33cf38ec99b6b7106f034ea35b71e0c8) | Archive matched outcomes and expose bounded course reruns in LAN viewer |
| `58ad771` | [`74c815e`](https://github.com/sunyuan1111/go2-hl/commit/74c815e0598d36e738c462398e3d0a82560f1ca9) | Document paired trials and verify reproducible model, rules and replays |
| `233a072` | [`eb97361`](https://github.com/sunyuan1111/go2-hl/commit/eb97361395fdf422b91674d59104ac28c9d9f590) | Trial commanded gait with simulated range returns, stop latch and gap steering |
| `35825fb` | [`f32a714`](https://github.com/sunyuan1111/go2-hl/commit/f32a714bfe2233d6b2c2a94537896bef618202e8) | Filter ground from simulated beams and increase coverage below the horizon |
| `fefbd13` | [`8bbd498`](https://github.com/sunyuan1111/go2-hl/commit/8bbd4980ecddcf9de39cfea1c3fcbf74f004317e) | Suppress steep-beam floor outliers and compare two projected passing corridors |
| `960e9b9` | [`aaaced7`](https://github.com/sunyuan1111/go2-hl/commit/aaaced7844c8bd18edad1938cedb1e07b660827a) | Freeze avoidance criteria including rear clearance and a thin-wire stress case |
| `8243dc4` | [`d0097df`](https://github.com/sunyuan1111/go2-hl/commit/d0097df5d4f0e9a1697ba69468edb3e24a1878c1) | Expose simulated start, controlled stop and obstacle replay with no device routes |
| `49b311e` | [`dc7b853`](https://github.com/sunyuan1111/go2-hl/commit/dc7b8538d0451ea6b4ad6a087a6a0c39a84c08e4) | Check command stops and document sensor limitations and collision cases |
| `09afcc4` | [`5706fa8`](https://github.com/sunyuan1111/go2-hl/commit/5706fa89863aa71306b233068f10f0ab0bf1056c) | Preserve 30-second simulation records (private handoff omitted) |
