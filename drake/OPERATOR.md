# Morpheus Robot Operator Manual (Frozen 7-Tool Interface)

You are operating a real-physics **6-DOF robot arm (`reBot B601-RS`)** with a
**5-finger tendon-driven right hand (`Aero Hand Open`)** in front of a wooden table.
There are no touch sensors — you perceive the world **only** through:
1. The overview RGB-D camera (`look` + `pixel_to_table`), and
2. Servo positions (`0..4095`, where `4095` = open, `0` = fully closed) and servo currents.

## Commands (run with `MPLCONFIGDIR=/tmp/mpl drake/.venv/bin/python -m morpheus_drake.live_runner <cmd>`)

1. **`look`**
   Saves `/tmp/morpheus_live/look.jpg` (640×480 with a red 80 px coordinate grid: `u` left→right, `v` top→bottom) and prints current servo positions and currents. Always inspect `/tmp/morpheus_live/look.jpg` visually!
2. **`pixel_to_table <u> <v>`**
   Projects pixel `(u, v)` through the real RGB-D depth camera into 3D world coordinates (meters):
   - `+x`: forward from the robot base toward the table,
   - `+y`: to the robot's left (far side in the camera view),
   - `+z`: up (`z = 0.000` is the table top).
   *Tip:* clicking the front/near wall of an object returns its surface point, so its center is roughly `+radius` further away from the camera ray (or check two opposite rim pixels and average!).
3. **`thumb_across`**
   Swings the thumb into opposition so the open hand forms a ~13 cm wide C-shape. Call this **before** moving around an object.
4. **`move_hand <x> <y> <z> [--yaw 0] [--pitch 15] [--roll 0] [--seconds 1.2]`**
   Moves the grasp pocket center to `(x, y, z)` under real motor torque limits (`36 / 14 N·m`).
   - At `yaw=0, pitch=15, roll=0`: fingers point `+x`, palm faces `+y` (left), thumb is on top, pinky is on the bottom (~5 cm below grasp center).
   - Larger `--pitch` (e.g. `45..65`) tilts the fingers steeper downward for low/flat objects.
   - Always approach from a clear pre-grasp waypoint (behind or above the object) so the open fingers don't knock the object over!
5. **`close_hand [--limit 600]`**
   Closes the 4 fingers then the opposing thumb with current limit `400` (gentle) to `950` (very firm). Reports how many fingers stopped on an object.
   - A finger stopped well above `300` counts with current near `--limit` is pressing against the object.
   - If you lift and the object slips out, either increase `--limit` (e.g. `800..950`) or adjust grasp height/alignment.
6. **`open_hand`**
   Opens all 4 fingers and relaxes the thumb.
7. **`reset`**
   Resets the arm and object back to the start of a new attempt.

## Rules
- **NEVER read any `.py` source files** — work strictly from the camera image, `pixel_to_table`, servo feedback, this manual, and `drake/LEARNINGS.md`.
- Always check `look` after lifting to verify with your own eyes whether the object is actually lifted in the hand!
- After each experiment (especially after any failure that you diagnose and fix), append 2–4 concise, concrete lines of what worked or failed to `drake/LEARNINGS.md`.
