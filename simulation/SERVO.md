# Servo model specification

This is the output of plan step 1.1. It records what the servo model has to
reproduce: the commands the firmware accepts, the readings it reports, and the
properties of the Feetech HLS3606M servo behind them. Values we could not
verify are listed at the end.

Sources:

- Firmware and SDK: [aero-hand-open] at commit `7bb2f23` (2026-09-15),
  `firmware/main/firmware.ino`, `firmware/main/Homing.cpp` and
  `sdk/src/aero_open_sdk/`.
- Servo: see [Servo properties](#servo-properties).

[aero-hand-open]: https://github.com/Chestnut-Robotics/aero-hand-open

## Channels

The firmware addresses seven channels. Channel index equals servo bus ID.

| Channel | Drives | Transmission |
|---|---|---|
| 0 | Thumb CMC abduction | joint directly, 1:1 |
| 1 | Thumb CMC flexion | tendon on a 9 mm spool |
| 2 | Thumb tendon (MCP and IP) | tendon on a 9 mm spool |
| 3 | Index | tendon on a 9 mm spool |
| 4 | Middle | tendon on a 9 mm spool |
| 5 | Ring | tendon on a 9 mm spool |
| 6 | Pinky | tendon on a 9 mm spool |

The upstream MuJoCo model orders its actuators differently: index, middle,
ring, pinky, thumb abduction, thumb flexion tendon, thumb tendon.

## Position units

The servo reports position in counts, 4096 per revolution (0.0879° per count).
One count on a 9 mm spool is 13.8 µm of tendon.

Each channel has two calibrated endpoints in counts, `extend` (open) and
`grasp` (closed). The host never sees counts. It sends and receives a 16-bit
value where 0 is `extend` and 65535 is `grasp`:

    counts = extend + u16 * (grasp - extend) / 65535      clamped to 0..4095
    u16    = (counts - extend) * 65535 / (grasp - extend) clamped to 0..65535

Endpoints for the right hand before homing adjusts them, and the travel the
SDK assumes for each channel:

| Channel | extend | grasp | Span (counts) | SDK actuation range |
|---|---|---|---|---|
| 0 | 2048 | 910 | 1138 | 0° to 100° |
| 1 | 3231 | 2048 | 1183 | 0° to 104.1° |
| 2 | 1115 | 4095 | 2980 | −15.3° to 247.2° |
| 3 to 6 | 3278 | 0 | 3278 | 0° to 288.2° |

The left hand mirrors these. Homing shifts the endpoints of channels 0 and 1
by 10° (113 counts). `TRIM` moves `extend` for one channel and persists it.

A finger therefore closes over 288° of spool rotation, which is 45.3 mm of
tendon. The upstream MuJoCo model's finger tendon range is 51.9 mm
(0.058520 m to 0.110387 m), so the two do not agree exactly. See
[Unknowns](#unknowns).

## Commands

All frames are 16 bytes in both directions: opcode, a zero byte, then seven
little-endian 16-bit words. The link is USB serial at 921600 baud.

| Opcode | Name | Payload | Effect |
|---|---|---|---|
| `0x11` | `CTRL_POS` | 7 × position, 0..65535 | Position mode, see below. No reply. |
| `0x12` | `CTRL_TOR` | 7 × torque, 0..1000 | Torque mode, see below. No reply. |
| `0x31` | `SET_SPE` | channel, speed 0..32766 | Stores the speed used by later `CTRL_POS`. Replies with channel and speed. |
| `0x32` | `SET_TOR` | channel, torque 0..1023 | Stores the torque limit used by later `CTRL_POS`. Replies with channel and torque. |
| `0x22` | `GET_POS` | none | 7 × position, 0..65535 |
| `0x23` | `GET_VEL` | none | 7 × velocity, signed |
| `0x24` | `GET_CURR` | none | 7 × current, signed |
| `0x25` | `GET_TEMP` | none | 7 × temperature in °C |
| `0x01` | `HOMING` | none | Runs homing, replies when done |
| `0x02` | `SET_ID` | new ID, current limit | Assembly only |
| `0x03` | `TRIM` | channel, degrees | Moves `extend`, persists it |
| `0x04` | `CALIBRATE_MID` | channel | Sets the current position as 2048 |

The servo model needs the first eight. The last four belong to the firmware
simulation and only matter to the servo model through the commands they send
to the servo.

Differences between the firmware README and the code, where we follow the
code:

- `GET_POS` returns the 0..65535 mapped value, not raw counts.
- `SET_TOR` accepts up to 1023. The SDK refuses values above 1000.
- The SDK defines `GET_ALL` (`0x21`). The firmware does not implement it.

### Position mode (`CTRL_POS`)

For each channel the firmware converts the position to counts and writes four
values to the servo in one bus transaction:

| Value | Source | Default |
|---|---|---|
| Goal position | the command | |
| Speed limit | `SET_SPE` | 32766 (the maximum) |
| Acceleration | fixed, no command changes it | 0 |
| Torque limit | `SET_TOR`, reduced when hot | 700 |

If the hand was in torque mode, the firmware first switches all seven servos
back to position mode.

The speed and torque limit are sent with every `CTRL_POS`, so a change made
with `SET_SPE` or `SET_TOR` takes effect at the next position command, not
immediately.

### Torque mode (`CTRL_TOR`)

For each channel the firmware clamps the value to 5..1000, applies the hot
limit, gives it the sign that closes the hand, and writes it to the servo as a
torque target. It switches the servos to torque mode on the first such
command. Torque mode can only close the hand.

While in torque mode the firmware checks every 20 ms whether each servo is
between its `extend` and `grasp` counts. When a servo leaves that range, its
torque target is replaced by 200 in the same direction. When it comes back,
the commanded target is restored.

### Thermal limit

The firmware treats a servo as hot when its last reported temperature is 70 °C
or more. A hot servo has its torque limit (position mode) or torque target
(torque mode) capped at 500.

The cap is applied only when a command arrives. A servo that becomes hot while
holding a position keeps its old limit until the next `CTRL_POS`.

The firmware README also mentions that a servo above 80 °C "may temporarily
ignore commands". That is the servo's own protection, not firmware behaviour.

### Homing

The servo model has to support what homing does to a servo, because the
simulated firmware will run it:

- Drive toward a mechanical stop at speed 2400 with torque limit 950 until
  the magnitude of the reported current reaches 950, or 10 s pass.
- Declare the position at contact to be the middle (2048), which changes the
  servo's stored offset.
- Move to `extend` with torque limit 1023.

The current threshold and the torque limit are the same number here. This
suggests both are in the same unit. See [Servo properties](#servo-properties).

## Readings

A firmware task reads all seven servos every 10 ms and caches the result. The
`GET_*` commands return the cache, so a reading is up to 10 ms old. When a
command is using the servo bus at that moment, the cycle is skipped and the
reading is up to 20 ms old.

| Reading | Servo register | Format on the bus | Reported to the host as |
|---|---|---|---|
| Position | 56, 2 bytes | counts | 0..65535 between `extend` and `grasp` |
| Velocity | 58, 2 bytes | sign and 15-bit magnitude | signed 16-bit, same magnitude |
| Temperature | 63, 1 byte | °C | °C |
| Current | 69, 2 bytes | sign and 15-bit magnitude | signed 16-bit, same magnitude |

The SDK converts velocity to rpm with 0.732 rpm per unit and current to mA
with 6.5 mA per unit.

## Servo properties

No official Feetech datasheet or register table for the HLS3606M was found.
Each value below says where it comes from:

- **Library:** Feetech's Arduino library for HLS servos, `HLSCL.h` and
  `HLSCL.cpp` in [FTServo_Arduino], read directly. Reliable for register
  addresses and for what each call writes. It states no units.
- **Wiki:** a third-party description of the HLS register table on the
  [AIFitLab wiki]. It covers the HLS series and names no model.
- **SDK:** the upstream Python SDK, written for this hand.
- **Listing:** a seller's page for the HLS3606M, linked from the upstream bill
  of materials.
- **Paper:** the upstream authors' [paper] on the hand. Read through a
  summarising tool, not checked against the PDF.
- **HL-3606:** retailer pages for the "HL-3606", which appears to be the same
  servo. Seen only as search result snippets.

[FTServo_Arduino]: https://github.com/ftservo/FTServo_Arduino/tree/main/src
[AIFitLab wiki]: https://wiki.aifitlab.com/feetech-servo-motor-docs/feetech-hls-servo-memory-table-analysis
[paper]: https://arxiv.org/html/2608.28578

### Registers the firmware uses

| Address | Name in the library | Unit | Source of the unit |
|---|---|---|---|
| 28 | (protection current) | 6.5 mA | Wiki |
| 33 | Mode | 0 position, 1 speed, 2 current | Library |
| 41 | Acceleration | 8.7°/s², 0 means no limit | Wiki |
| 42 | Goal position | counts, bit 15 is the sign | Library |
| 44 | Goal torque | 6.5 mA, bit 15 is the sign | Wiki |
| 46 | Goal speed | 0.732 rpm (50 counts/s) | Wiki, SDK |
| 56 | Present position | counts | Library |
| 58 | Present speed | 0.732 rpm (50 counts/s) | Wiki, SDK |
| 63 | Present temperature | °C | Wiki, SDK |
| 69 | Present current | 6.5 mA | Wiki, SDK |

Two facts from the library shape the model:

- **The torque limit is a current limit.** The position write puts its
  "torque" argument into register 44, the same register that torque mode
  uses as its target. The firmware's torque limit, its torque command and its
  current reading are therefore all the same quantity in the same unit. This
  matches homing, which sets the limit to 950 and waits for the reading to
  reach 950.
- **The default speed limit is no limit.** 32766 units would be 24,000 rpm.
  With the defaults, a position command moves the servo as fast as the motor
  allows, and the acceleration of 0 does not limit it either.

So in position mode the servo runs a position loop whose output current is
capped at the torque limit, and in torque mode it regulates current to the
target. Torque at the spool follows from current. The servo model should use
current as its internal quantity and derive torque from it, not the reverse.

### Motor and gearbox

| Property | Value | Source |
|---|---|---|
| Stall torque | 6 kg·cm (0.59 N·m) at 6 V | Listing, Paper |
| No-load speed | 0.09 s per 60° (111 rpm) at 6 V | Listing |
| Gear ratio | 205:1 | Paper |
| Rotor inertia | 3.71e-8 kg·m², 1.56e-3 kg·m² at the output | Paper |
| Motor | coreless | Listing |
| Encoder | magnetic, 4096 counts per revolution | Paper, firmware |
| Stall current | 1.3 A at 6 V | HL-3606 |
| No-load current | 150 mA at 6 V | HL-3606 |
| Rated point | 1.5 kg·cm at 350 mA | HL-3606 |
| Torque constant | 4.5 kg·cm/A (0.44 N·m/A at the output) | HL-3606 |
| Supply | 6 V | upstream docs |

Derived for the hand:

- Stall tension on a 9 mm spool: 0.59 N·m / 9 mm = 65 N. The paper says about
  66 N.
- No-load tendon speed: 111 rpm on a 9 mm spool is 105 mm/s. A finger's
  45 mm of travel takes at least 0.43 s.

### Figures to validate against

Published for the real hand (step 1.6):

| Figure | Value | Source |
|---|---|---|
| Fingertip force | about 12 N (the project page says 10 N) | upstream docs, Paper |
| Open and close | about 1.2 full cycles per second | upstream docs, Paper |
| Step response, 10% to 90% | fingers 120 ms, thumb 80 to 100 ms | Paper |
| Supply current, all seven servos | at most 8 A to 10 A | upstream docs |

## Unknowns

Values the model needs that we could not find, or where the sources disagree.
Until we have current traces from the real hand, the model uses the guess in
the last column and keeps it as a parameter.

| Unknown | Why it matters | Working guess |
|---|---|---|
| Scale of the current reading | The Wiki and SDK say 6.5 mA per unit. Then the default limit of 700 is 4.6 A and the homing threshold of 950 is 6.2 A, far above the 1.3 A stall current, and seven servos would exceed the 8 A supply. Either the unit is smaller, the reading is not supply current (the Wiki calls it "phase current"), or the stall figure is for a different servo. | Keep raw units internally. Assume the servo stalls at a reading near 1000, so that 950 is reachable in homing as the firmware expects. Convert to mA only for display. |
| Torque per unit of current | Follows from the row above. | Linear, 0.59 N·m at the stall reading. |
| Current at no load and friction | The rated point (350 mA at 1.5 kg·cm) does not lie on the line through stall, so current is not simply proportional to torque. Gearbox friction at 205:1 is large and probably direction dependent. | Constant friction torque, fitted to the no-load and stall points. This puts the rated point at 1.0 kg·cm instead of 1.5. |
| Backdrivability | Decides whether a finger holds its grip when current drops, and what the reading shows when the object pushes back. | Not backdrivable below a friction threshold. |
| Position loop gains | Decide the step response and how current rises on contact. | Tuned so the simulated finger meets the 120 ms step response. |
| Meaning of speed 0 and acceleration 0 | The Wiki says acceleration 0 is the maximum. Speed 0 is not documented. | Both mean no limit. |
| Whether the reading is filtered | A filter would delay and smooth contact detection. | No filter, sampled every 10 ms as the firmware does. |
| Thermal behaviour | No thermal resistance or capacity is published. The servo's own limit is 70 °C by default (Wiki), the same as the firmware's cutoff, so the two may interact. | First-order model, heating with current squared. Lowest priority. |
| Servo overcurrent protection | Register 28 is set to 1023 by the firmware. The Wiki describes a protection time of 2 s by default. Whether it trips in a sustained grasp is unknown. | Not modelled. |
| Supply voltage sag | Speed and stall torque scale with voltage, and seven servos stalling together load the supply. | Fixed 6 V. |
| Finger tendon travel | 45.3 mm from the firmware's endpoints, 51.9 mm in the upstream MuJoCo model. | Use the firmware's endpoints. Check in step 1.5 where the simulated finger ends up. |
| HL-3606 is the HLS3606M | The electrical figures come from the HL-3606 pages. | Assume they are the same servo. |
| Torsional and rolling contact friction | `right_hand.xml` enables `condim="6"` with guessed `0.02` torsional and `0.002` rolling friction so grasps do not behave like point contacts. Overestimating rolling friction can make simulated grasps easier than on the real hand. | `0.02` torsional, `0.002` rolling; tune against real grasp stability. |

Everything in this table belongs on the calibration list of step 1.7.
