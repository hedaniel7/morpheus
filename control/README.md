# control

The software that drives the hand. "Control" in the general sense: deciding
what to send and making sense of what comes back, which includes estimation,
not only control theory.

The hand has no touch sensors. This crate senses contact and grip force only
through what the firmware reports: servo position and current.

## Reading order

1. `src/signals.rs`, the core: when current means contact, and how current
   becomes cable tension.
2. `src/skill.rs`: picking up an object with those signals. `PickParams` holds
   every choice the skill makes; `Attempt` logs every reading.
3. `src/lib.rs`: the `Hand` trait, which the simulation implements today
   (`simulation/src/sim_hand.rs`) and the real hand's firmware link later.

Run it against the simulation:

```sh
cargo run --release --example proprioceptive_pick
cargo test --release -p morpheus-simulation --test control
```

## What it senses

- **Contact:** an empty finger already draws current while closing, to
  accelerate and against springs and friction. `Baseline` records that curve
  once in free air. Current more than 150 units above it means contact.
- **Cable tension:** current times the servo's torque constant, divided by the
  spool radius. Gearbox friction can act either way once the finger stands
  still, so the result is a range: about 52 ± 9 N at the default limit of 700.
  The constants come from the datasheet and have to be calibrated on the real
  hand.

## Known limits

- In the simulation, an empty finger does not open again after closing: the
  model's joint friction is stronger than its return spring at the knuckle.
  The calibration therefore runs in its own simulation.
- The wrist and object positions stand in for an arm and a camera.
