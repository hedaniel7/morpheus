# Wake-Sleep Learning Log

Active multimodal grasp learning on the Aero Hand Open (7 tendon servos, zero
touch sensors) in Rust + MuJoCo 4.1, inspired by
[Generaloid](https://github.com/iambodha/Hacklab-Robotics-Hackathon-2) and
*Language Models Need Sleep* (arXiv:2606.03979).

## How the loop works

```
Real scanned object (unknown mass, friction, fine shape)
  │
  ├─► 1. LOOK        Single-view depth camera -> DepthEstimate (center, radius, height)
  │                  Memory lookup in profiles/learned_profiles.json by (radius, height)
  │
  ├─► 2. WAKE        Execute bounded SkillParams (5 knobs, hard safety clamps)
  │                  Observe ONLY RGB snapshots + servo currents/positions + depth lift
  │
  ├─► 3. DIAGNOSE    Multimodal agent (Gemini) inspects rendered 3-panel strip + telemetry
  │                  Writes explicit physical hypothesis (never reads hidden mass/friction)
  │
  ├─► 4. SLEEP       Run offline rollouts in a coarse blue cylinder Dream World built ONLY
  │                  from DepthEstimate (never the real scanned mesh)
  │
  └─► 5. CONSOLIDATE Retry Wake with dream-verified params -> save versioned shape profile
                     (upserts by name, never overwrites profiles for other shapes)
```

## Control interface (bounded action space)

Every attempt uses the exact same `run_attempt()` function in
`simulation/src/wake_sleep.rs` on both real scanned objects and coarse dream
cylinders, parameterized by 5 hard-clamped knobs:

| Parameter | Hard safety bounds | Baseline | Physical meaning |
|---|---|---|---|
| `current_limit` | `350 ..= 950` | `400` | Servo current cap during grasp & lift |
| `height_frac` | `0.15 ..= 0.85` | `0.55` | Target grasp height as fraction of depth height |
| `radial_offset_m` | `-0.025 ..= +0.025` | `0.000` | Palm seating closer (`+`) or farther (`-`) |
| `thumb_delay_s` | `0.00 ..= 0.50` | `0.15` | Delay of thumb closure after the 4 fingers |
| `palm_tilt_deg` | `-5 ..= 75` | `0` | Roll of palm downward toward table (side -> angled) |
| `wrist_pitch_deg` | `0 ..= 85` | `0` | Pitch of fingertips downward around `+Y` (side -> top-down rim pinch) |

## Summary of results (real 3D-scanned objects)

All perception, terminal output during `wake_sleep attempt`, sensory logs
(`profiles/episodes.jsonl`), and verdicts (`sensory_success()`) use **only**
the depth camera and servo readings. Offline evaluation metrics (`true_lift`,
`true_tilt`) are written strictly to a separate `profiles/eval.jsonl` and
reported in `[eval]` columns below for post-hoc verification only.

| ID | Real scanned object | Depth fit `(R, H)` | Wake 1 (baseline `400`) | Learned profile | Final Wake (`depth_lift` / `[eval]`) |
|---|---|---|---|---|---|
| **A** | `MugWhiteYellow` (heavy wet mug) | `55.7 mm, 104.0 mm` | **FAIL** (`1.7 cm`, slipped) | `heavy_mug` (`lim 850, h 0.48, rad +12mm, thumb 0.30s`) | **PASS** (`13.6 cm` / `[eval] 13.0 cm`, 0 slip) |
| **B** | `CoffeeJar` (tall sculpted jar) | `42.9 mm, 183.5 mm` | **PASS** (`11.2 cm`, 0 slip) | `tall_jar` (`lim 400, h 0.55, rad 0mm, thumb 0.15s`) | **PASS 1-shot** (`11.2 cm` / `[eval] 11.8 cm`) |
| **C** | `Cup` (short tapered bowl) | `42.5 mm, 71.6 mm` | **FAIL** (`0.1 cm`, slipped) | `short_cup` (`lim 800, h 0.45, rad +4mm, thumb 0.00s, tilt 15°`) | **PASS** (`14.8 cm` / `[eval] 14.2 cm`) |
| **D** | `Ramekin` (ultra-short 43 mm bowl) | `38.3 mm, 43.5 mm` | **FAIL** (`0.0 cm`, missed rim) | `low_ramekin` (`lim 800, h 0.15, rad +20mm, thumb 0.05s, pitch 55°`) | **PASS** (`19.3 cm` / `[eval] 22.1 cm`) |
| **E** | `MugPorcelain` (**held-out unseen**) | `46.9 mm, 114.1 mm` | **FAIL** (`0.1 cm`, slipped) | matched `heavy_mug` (`d = 0.44`) | **ZERO-SHOT PASS** (`11.7 cm` / `[eval] 12.4 cm`, 0 slip) |

## Per-object Wake-Sleep episodes

### Object A — Heavy Slippery Mug (`MugWhiteYellow`)
- **Look:** Depth fit `R = 55.7 mm, H = 104.0 mm` (`493 pts`), no memory match.
- **Wake 1 (baseline `limit=400`):** All 4 fingers made even contact
  (`closed_before = [0.32, 0.34, 0.35, 0.29]`, currents saturated at `-400`,
  estimated cable tension `29.6 N`), then slipped during lift
  (`closed_after = [0.73, 0.67, 0.50, 0.62]`, `depth_lift = 1.7 cm`).
- **Multimodal diagnosis:** Geometry was good, so failure was insufficient
  holding force under load. Visual inspection of `a_look.png` also revealed why
  depth overestimated radius (`55.7 mm`): the protruding yellow handle widened
  the single-view bounding box, while the actual graspable mug body is `~44 mm`.
- **Offline Sleep (4 coarse blue cylinder dreams at `r = 44 mm`):**
  1. `lim=400` (`1.10 kg, μ=0.22`) -> `FAIL (0.1 cm)` — reproduces Wake 1 slip.
  2. `lim=650, rad=+4mm` (`1.10 kg, μ=0.22`) -> `FAIL (0.1 cm)` — still slips.
  3. `lim=850, h=0.48, rad=+12mm, thumb=0.30s` (`0.85 kg, μ=0.28`) -> lifts `10.3 cm`.
  4. `lim=850, h=0.48, rad=+12mm, thumb=0.30s` (`0.70 kg, μ=0.30`) -> **DREAM OK (`11.7 cm`, `slipped=false`)**.
- **Wake 2:** **HELD** on first retry (`depth_lift = 13.6 cm`, `[eval] 13.0 cm`,
  `closed` drift `< 0.01` across all 4 fingers). Saved as `heavy_mug`.

### Object B — Tall Sculpted Coffee Jar (`CoffeeJar`)
- **Look:** Depth fit `R = 42.9 mm, H = 183.5 mm` (`981 pts`), no memory match
  (far from `heavy_mug` in height).
- **Wake 1 (baseline `limit=400`):** **HELD on Attempt 1** (`depth_lift = 11.2 cm`,
  `[eval] 11.8 cm`, `slipped = false`, `29.6 N`). Visual inspection showed the
  jar's sculpted hourglass waist provides geometric form-closure under the
  flared lid.
- **Consolidation:** Zero dreaming wasted and no over-squeezing — saved directly
  as gentle `tall_jar` (`limit = 400`).

### Object C — Short Tapered Cup (`Cup`)
- **Look:** Depth fit `R = 42.5 mm, H = 71.6 mm` (`277 pts`), no memory match.
- **Wake 1 (baseline `limit=400, tilt=0°`):** **FAILED** (`depth_lift = 0.1 cm`).
  Visual inspection + telemetry (`closed_before[0] = 0.59` vs `0.34..0.37`)
  showed the index finger curling over the top rim into empty air while the
  short tapered cup slid straight out of the lower fingers.
- **Offline Sleep (coarse `r = 42.5 mm, h = 71.6 mm` blue cylinder):**
  - Side grasps (`tilt = 0°`) failed even at `limit = 800..900`.
  - Rolling the palm downward (`tilt = 30..45°`) succeeded cleanly in Dream
    (`12.1–12.4 cm`, upright `4.4–5.6°` tilt).
- **Sim-to-real taper gap & Wake refinement:**
  - Wake 2 (`tilt = 65°, rad = +15 mm`) lifted `2.4 cm` before the real cup's
    conical lower taper popped out sideways.
  - Visual inspection showed delayed thumb closure let the high-force fingers
    tip the light cup over. Switching to simultaneous thumb closure
    (`thumb = 0.00 s`) + moderate `15°` downward tilt + `limit = 800, h = 0.45, rad = +4 mm`
    trapped the cup symmetrically and lifted **`14.8 cm`** (`[eval] 14.2 cm`,
    `slipped = false`). Saved as `short_cup`.

### Object D — 43 mm Ramekin (`Ramekin`) — Solved via `+Y` Wrist Pitch
- **Look:** Depth fit `R = 38.3 mm, H = 43.5 mm` (`174 pts`), no memory match.
- **Wake 1 (baseline `pitch = 0°`):** **FAILED** (`0.0 cm`). The rigid wrist
  mount blocks low side access, and roll-only (`-X`) cannot oppose a 43 mm rim.
  *(Sensory lesson: fingers collided with the thumb in empty air so slip alone
  looked quiet; the depth camera caught the `0.0 cm` miss.)*
- **Upgrade & Wake 2 (`wrist_pitch_deg = 55°`, pre-flexed C-jaw thumb):**
  Adding `+Y` wrist pitch (`quat_y(55°)` with a high `+16 cm` top-down hover
  arc and pre-flexed thumb C-jaw) lets the fingers drop cleanly into the hollow
  rim and hook it against the palm/thumb -> **HELD** (`depth_lift = 19.3 cm`,
  `[eval] 22.1 cm`). Saved as `low_ramekin`.

### Non-forgetting & Zero-Shot Transfer (`verify-all`)
After saving all 4 profiles into `profiles/learned_profiles.json` (serialized
via `serde_json`, with sensory-only history in `profiles/episodes.jsonl` and
separate offline ground truth in `profiles/eval.jsonl`), running `verify-all`
from scratch:

- **A (`MugWhiteYellow`):** matched `heavy_mug (d = 0.00)` -> **PASS** (`+13.0 cm`) — no forgetting.
- **B (`CoffeeJar`):** matched `tall_jar (d = 0.00)` -> **PASS** (`+11.8 cm`) — no forgetting.
- **C (`Cup`):** matched `short_cup (d = 0.00)` -> **PASS** (`+14.2 cm`) — no forgetting.
- **D (`Ramekin`):** matched `low_ramekin (d = 0.00)` -> **PASS** (`+22.1 cm`) — no forgetting.
- **E (`MugPorcelain`, never seen during learning):** failed baseline (`0.0 cm`),
  automatically matched `heavy_mug (d = 0.44)` purely from depth shape ->
  **ZERO-SHOT PASS on Attempt 1** (`+12.4 cm`, `12.3°` tilt, 0 slip).

## Overnight v2 Extensions (Reflex, Generalization, Obstacles & Clutter)

1. **Live 3.4 cm Test-Heft Slip Reflex (`simulation/src/wake_sleep.rs`, `tests/wake_sleep.rs`):**
   - Pure encoder-only slip sensing misses straight-walled vertical cylinders sliding downward (constant radius -> zero encoder closure change until the rim clears the index finger).
   - Adding a gentle `+3.4 cm` test-heft + depth lift & encoder check (zero ground truth) catches a heavy slippery unseen `MugPorcelain` (`0.60 kg, μ = 0.22`) live on Attempt 1 (`400 -> 850`, `+10.6 cm` held) while remaining gentle (`400`, 0 triggers) on a grippy `CoffeeJar`.
2. **30-Episode Randomized Generalization Benchmark (`BENCHMARK.md`, `examples/benchmark.rs`):**
   - Deterministic seed `202612120135` across `±35 mm` XY shift, `0–360°` random yaw, and random mass/friction (90 total episodes across A–D + unseen E): Baseline `20%` (`6/30`) -> Wake-Sleep Memory `53% strict` (`16/30`) / `63% lift > 8 cm` (`19/30`), with `Cup 6/6 (100%)`, `MugWhiteYellow 5/6 (83%)`, and `CoffeeJar` lifted from `50%` to `83%` by the Test-Heft Reflex at average limit `570`.
   - Honestly documents failure boundaries: `Ramekin 0/6` under `±35 mm` pose shift (6 mm rim window < single-view depth parallax) and mug handles facing the palm (`yaw 127°–188°`).
3. **Real Wire Dish Rack Extraction (`DishRack037`, `examples/rack_wake_sleep.rs`, `tests/dish_rack.rs`):**
   - Wake 1 (naive flat-table approach) snags on the 98 mm wire perimeter rail and knocks the drying mug over (`48.5°`, `+2.9 cm`).
   - Wake 2 (`RackMugPlan::over_rail_arc`, `+18 cm` approach arc) clears all 160 wire collision geoms and the neighboring upright ceramic plate, lifts `+15.4 cm`, and sets the mug upright (`0.2°` tilt) on the front wooden counter.
4. **Continuous 3-Object Cluttered Counter Tidying (`depth::segment_objects`, `examples/tidy_counter.rs`, `tests/kitchen.rs`):**
   - In one uninterrupted MuJoCo simulation with zero ground truth, a single depth frame segments 3 cluttered scanned objects (`CoffeeJar`, `MugWhiteYellow`, `Cup`) via 3D connected components, matches all 3 learned profiles (`tall_jar`, `heavy_mug`, `short_cup`), and clears **3/3 upright onto the porcelain serving tray** (`1.2°`, `1.2°`, `15.8°`).

## Reproducing & watching the demos

```sh
# Watch Demo Video v2 (1280x960 showcase: Ramekin, Slip Reflex, Benchmark, DishRack037, 3/3 Tidying)
mpv .demos/wake_sleep_v2_demo.mp4

# Re-run the full non-forgetting + zero-shot check, benchmark, dish rack, and clutter tidying
cargo run --release --example wake_sleep -- verify-all
cargo run --release --example benchmark
cargo run --release --example rack_wake_sleep
cargo run --release --example tidy_counter

# Run the entire automated test suite + strict clippy
cargo clippy --workspace --all-targets --release -- -D warnings
cargo test --workspace --release
```
