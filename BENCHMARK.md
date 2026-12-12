# Generalization Benchmark (30 Randomized Episodes)

Stress-testing our learned Wake-Sleep profiles and Test-Heft Slip Reflex under
**randomized pose, 360° object yaw, and unknown mass/friction** — strictly from
single-view depth perception (zero ground-truth pose in control).

Reproduce exact numbers (deterministic `xorshift64` seed `202612120135`):
```sh
cargo run --release --example benchmark
```

## Experimental setup

- **5 real 3D-scanned household objects** (`6` randomized trials each = `30` worlds,
  `90` MuJoCo episodes across 3 strategies):
  - `A`: `MugWhiteYellow` (`0.35–1.15 kg`, `μ = 0.24–0.75`)
  - `B`: `CoffeeJar` (`0.30–0.95 kg`, `μ = 0.25–0.75`)
  - `C`: `Cup` (`0.15–0.38 kg`, `μ = 0.30–0.75`)
  - `D`: `Ramekin` (`0.14–0.28 kg`, `μ = 0.35–0.75`)
  - `E`: `MugPorcelain` (**held-out unseen during training**, `0.35–0.85 kg`, `μ = 0.28–0.75`)
- **Pose randomization:** `dx ∈ [-35, +35] mm`, `dy ∈ [-35, +35] mm`, `yaw ∈ [0°, 360°)`
  (mug handles and oval jar faces point in all directions).
- **Strict pass criterion:** `true_lift > 6.0 cm` **and** `!slipped` (no finger-slip drift).

## Results summary

| Object | Gentle Baseline (`lim 400`) | Wake-Sleep Memory (`learned_profiles.json`) | Memory + Test-Heft Reflex (starts `420` on side grasps) |
|---|---|---|---|
| **A** `MugWhiteYellow` | `3/6 (50%)` | **`5/6 (83%)`** *(6/6 lifted > 8 cm)* | `3/6 (50%, avg lim 795)` |
| **B** `CoffeeJar` | `3/6 (50%)` | `3/6 (50%)` *(trained at `lim 400`)* | **`5/6 (83%, avg lim 570)`** |
| **C** `Cup` | `0/6 (0%)` | **`6/6 (100%)`** | **`6/6 (100%, avg lim 800)`** |
| **D** `Ramekin` | `0/6 (0%)` | `0/6 (0%)` *(fragile ±5 mm rim tolerance)* | `0/6 (0%, avg lim 800)` |
| **E** `MugPorcelain` *(unseen)* | `0/6 (0%)` | `2/6 (33%)` *(4/6 lifted > 9.5 cm)* | `2/6 (33%, avg lim 870)` |
| **TOTAL (strict)** | **`6/30 (20%)`** | **`16/30 (53%)`** | **`16/30 (53%, avg lim 767)`** |
| **TOTAL (lift > 8 cm)** | `6/30 (20%)` | **`19/30 (63%)`** | **`19/30 (63%)`** |

## Key findings & honest failure analysis

1. **Learned geometry generalizes strongly on compliant grasps (`Cup`: `0% -> 100%`, `MugWhiteYellow`: `50% -> 83%`):**
   - `short_cup` (`15°` downward palm tilt + simultaneous thumb) succeeded on **every
     single randomized XY pose (±35 mm) and 360° yaw** (`13.2–14.1 cm` lifts).
   - `heavy_mug` lifted all `6/6` randomized `MugWhiteYellow` trials (`8.1–14.5 cm`),
     with only one `188°` handle-facing-fingers trial settling slightly during lift.

2. **Test-Heft Reflex shines when learned force is optimistic (`CoffeeJar`: `50% -> 83%` at low average force):**
   - Because `tall_jar` was consolidated on a `yaw = 0°` jar at gentle `limit = 400`,
     open-loop `tall_jar` failed on rotated wide-face jars (`87°`, `303°`).
   - Adding the Test-Heft Reflex kept gentle `420` whenever the jar held (`3/6` trials)
     and boosted live only when a rotated jar slipped, jumping success from `50%` to
     **`83%`** at an average peak limit of only `570` (instead of blindly squeezing at `850`).
   - Conversely, on already-heavy `MugWhiteYellow` (`1.06 kg, μ = 0.33`), starting gentle
     at `420` occasionally lets the mug tip during the 3.4 cm test-heft before recovery —
     meaning **learned high-force profiles (`heavy_mug = 850`) should keep their learned
     force prior**, while **gentle profiles (`tall_jar = 400`) benefit most from the reflex**.

3. **Two clear engineering bottlenecks revealed by randomization:**
   - **43 mm `Ramekin` rim-hook sensitivity (`0/6` under ±35 mm random pose):**
     While `low_ramekin` lifts `+22.1 cm` cleanly at nominal center, hooking a 6 mm thin
     ceramic rim with a single-view depth estimate (`~5–10 mm` XY parallax error on 174
     depth pixels) is too tight for `±35 mm` random shifts. Reliable low-dish grasping
     needs either a 2-camera depth fusion or visual servoing during descent.
   - **Mug handle yaw (`127°–188°`) on unseen `MugPorcelain`:**
     When the protruding handle faces the fingers or camera, single-view depth shifts
     `est.center` by `~12 mm` and fingers settle off the narrow handle (`10.3–11.5 cm`
     lifts flagged by strict slip check). A second depth view or handle-aware yaw alignment
     would close this gap.
