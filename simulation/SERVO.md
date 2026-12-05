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

_Pending: datasheet and register table research._

## Unknowns

_Pending._
