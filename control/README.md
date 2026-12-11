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
cargo run --release --example proprioceptive_pick -- --view   # with a window
cargo test --release -p morpheus-simulation --test control
```

## What it senses

- **Contact:** `Baseline` records once in free air what an empty finger does
  while closing. Contact is either *pressing* (current more than 150 units
  above the empty finger's at that position) or *blocked* (the finger stands
  still well short of where it stopped in free air). The second also works
  at low current limits, where the current cannot rise any further.
- **Cable tension:** current times the servo's torque constant, divided by the
  spool radius. Gearbox friction can act either way once the finger stands
  still, so the result is a range: about 52 ± 9 N at the default limit of 700.
  The constants come from the datasheet and have to be calibrated on the real
  hand.
- **Slip:** a held object stops the fingers. If a finger keeps closing while
  the wrist lifts, the object is sliding out. `pick_firmer_until_held` then
  tries again with a higher current limit, deciding from the servos alone:

  ```sh
  cargo run --release --example firmer_grip            # 2.5 kg mug
  cargo run --release --example firmer_grip -- 1.8 0.8   # mass in kg, friction
  ```

## Known limits

- In the simulation, an empty finger does not open again after closing: the
  model's joint friction is stronger than its return spring at the knuckle.
  The calibration therefore runs in its own simulation.
- The wrist and object positions stand in for an arm and a camera.
- If the hand knocks the object over, fingers pressing on it or on the table
  still read as contact, and nothing slips. The servos alone cannot tell this
  from a hold; the camera can. `cargo run --release --example camera_error`
  maps where that happens: when the seen position is more than 5 mm too far
  from the wrist.
