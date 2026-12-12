# Operator Learnings (Live Blind LLM Experiments on reBot B601-RS + Aero Hand)

*Entries below are written strictly by the blind robot operator from camera images,
RGB-D depth projections, and servo feedback (zero ground truth).*


## Experiment 1A: Yellow Mug
- **Localization:** Averaged 4 opposite rim pixels with `pixel_to_table` to get mug center `(0.440, -0.020)`, rim `z ≈ 0.105 m`, diameter `~9.4 cm` (handle on `+x` at `x ≈ 0.523`).
- **Key geometry lesson (Attempts 1–2 failed):** At `yaw=0, pitch=15`, the palm faces `+y` with its inner surface around `y_cmd - 0.01 m` (thumb tip at `y_cmd + 0.094, z_cmd + 0.056`, pinky tip at `z_cmd - 0.047`). Descending vertically at `x = 0.44` landed the palm on the rim, and sliding forward in `+x` at `y = -0.030..-0.035` drove the inner palm into the mug's `-y` wall (`y = -0.067`) and tipped it.
- **What worked (Attempt 3):** `thumb_across`, descend behind the mug at `(0.35, -0.065, 0.068, pitch=15)` so the inner palm clears the `-y` wall by `~8 mm` and the open thumb clears above the rim, slide horizontally in `+x` to `(0.435, -0.065, 0.060)`, `close_hand --limit 850` (4/4 fingers stopped at 1743–2121 counts), lift to `z = 0.200`, and carry +10 cm to `y = 0.035` cleanly.


## Experiment 1B: Heavy/Slippery Mug
- **Localization:** Fitted 5 rim pixels via `pixel_to_table` to center `(0.460, 0.028)`, rim `z ≈ 0.105 m`, diameter `~9.4 cm` (`y` span `-0.019..+0.075`).
- **Diagnosis (Attempts 1–2 failed):** At `roll=0, pitch=15`, the open thumb sits above the rim (`z ≈ 0.123`) while `close_hand` closes the 4 fingers first in `+y`; on this slippery mug, closing the fingers with no `+y` backstop pushed/tipped the mug away (`--limit 500` caught 1/4 fingers and tipped it; `--limit 900` slid the mug `+3.1 cm` in `+y` so 0/4 fingers caught).
- **What worked (Attempt 3):** Tilted `--roll -45 --pitch 25` to rotate the open thumb down behind the `+y` wall as a pre-close backstop (`y ≈ +0.083, z < 0.105`), descended from above to `(0.450, -0.020, 0.090)`, closed with `--limit 950` (3/4 fingers at 2334–2694 + thumb tendon at 2860, all at 950 current), and lifted to `z = 0.270` (~30 mm gravity sag under heavy payload; rim held steady at `z = 0.239 m`, `13.4 cm` off the table).


## Experiment 2: 43 mm Ceramic Ramekin
- **Localization:** Fitted 7 rim pixels via `pixel_to_table` to center `(0.430, 0.008)`, rim `z ≈ 0.043 m`, diameter `~8.2 cm` (`x` span `0.389..0.471`, `y` span `-0.033..+0.049`).
- **Diagnosis (Attempt 1 failed):** Overhead `pitch=55, roll=-90` at `(0.442, -0.008, 0.075)` leveled all 4 fingertips (`z = 0.018`) and thumb (`z = 0.033`), but curling raised the fingers by `+4.1 cm` to `z = 0.059` — above the 43 mm rim — so `0/4` fingers caught and the closing thumb tipped the ramekin sideways.
- **What worked (Attempt 2):** Reduced pitch slightly to `pitch=45, roll=-80` (keeps all 4 open fingertips within `10 mm` in `z`, shrinks curl rise to `~2.6 cm`, and drops the open thumb lower as a table-level `-x` backstop), descended from `(0.418, -0.020, 0.120)` toward `z = 0.048` (thumb lightly contacted table at `z ≈ 0.070`), `close_hand --limit 850` (`3/4` fingers stopped at `1016–1327` counts + thumb clamped), lifted cleanly to `z = 0.200` (ramekin at `z ≈ 0.170–0.173 m`, `~15 cm` off table), and carried `+8 cm` sideways to `y = 0.060` (`ramekin z ≈ 0.177 m`, held steady).
