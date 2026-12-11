# Morpheus

The goal of Morpheus is to write software that controls a robot made of an arm
(likely the Seeed reBot Arm B601-RS or the AgileX PiPER) and the [Aero Hand
Open](https://github.com/Chestnut-Robotics/aero-hand-open) to perform dexterous
manipulation of everyday objects, including but not limited to:

- Taking mugs and plates out of a dish rack
- Sorting cutlery into a drawer organizer
- Stacking cups
- Folding clothing (long term)

The hand has no touch sensors. The software senses contact and grip force
through the motor position and current that the hand reports.

The code is written against a simulation of the assembled robot, implemented in
this repository in MuJoCo. The simulation exposes the same interface as the real
hardware, so the same code runs on both.

# Why

I have a robot hand, the Aero Hand Open. In my view it's one of the best
open-source hands in its price range, maybe the best. I bought it as a kit
instead of assembled. That cost me a lot of time and a few headaches, but I
wanted to build it myself and understand it from the ground up. My friend
Patrick has since built many of the fingers with me.

A robot arm will follow, also open source. A hand and an arm at home: that's my
dream as a roboticist. I studied robotics and AI because I wanted to do exactly
this.

At the German Aerospace Center I saw impressive robots up close, and I also saw
how slow they can feel in a demo. Today a 3D-printed, open-source setup can get
surprisingly close to lab hardware. Many grasping videos with six-figure views
use simple parallel grippers. This hand can do more than that.

With 3D printing, open source and AI coming together, I think two people with a
few hours on the weekend can build something that makes people say "wow".

We start in simulation, because that's where you iterate fastest. My master's
thesis was about grasping in simulation, so that's where I come from. I'm
curious where this adventure takes us.

## Overview

Idea: we have an [Aero Hand
Open](https://github.com/Chestnut-Robotics/aero-hand-open). In the first step,
we want to write code to implement grasping and dextrous manipulation of items.

The aero hand isn't fully constructed yet. Our plan is to write a simulation of
the aero hand and use it to test our grasping algorithms. The simulation should
come with the ability to render the hand and the materials that it is grasping
in real-time in a 3D environment.

We want to write most of the code in Rust, where possible.

## Architecture

The aero hand open consists of seven servo motors (Feetech HLS3606M servos). It
has an ESP32-S3 microcontroller with a
[firmware](https://docs.tetheria.ai/docs/firmware/) that controls the servos and
provides a protocol over which the servos can be controlled, and current data
can be read. This is important for the grasping algorithms, because it gives us
feedback on the stiffness of the materials that the hand is grasping.

We start by implementing the same protocol as the upstream firmware. Owning our
own firmware means we can extend or change the protocol when necessary, for
example to stream data out instead of polling for it.

Rough sketch of the architecture:

```
simulation/ (code related to the simulation)
firmware/   (ported firmware for the aero hand open, written in Rust with embassy)
control/    (host-side control and estimation layer in Rust — grasping skills,
            force/contact estimation and decision logic, not only classical
            control theory; talks to the simulation or the hand over USB)
```

The idea is that the control code speaks the protocol of the firmware, and the
simulation implements the same protocol to simulate the aero hand open. That way,
the control code can be run against either the real aero hand open or the
simulation, and the same code can be used for both.

## Simulation

The simulation uses [MuJoCo](https://mujoco.org/) 4.1 with [the official MuJoCo
model of the hand][aero-open-sim], including its tendons.

The simulation should model servo current under load faithfully. The grasping
algorithms use current as feedback, so they only carry over from the
simulation to the real hand if the simulated current behaves like the real one.

For v1, `control/` talks to the simulation directly through a Rust `Hand` trait
with the firmware's units and semantics; a virtual serial port or TCP link will
bridge to the real firmware later.

To build it, MuJoCo 4.1.0 has to be set up once per checkout:

```sh
scripts/setup-mujoco.sh    # then: cargo test, cargo run --example pick_demo
scripts/setup-objects.sh   # optional real 3D-scanned objects + wire dish rack:
                           # cargo run --release --example dish_rack_demo
                           # cargo run --release --example kitchen_demo -- --object mug
```

On Linux the script downloads the official release. On macOS it uses the
installed app: run `brew install --cask mujoco` and open MuJoCo.app once first,
so that macOS lets other programs load its library.


[aero-open-sim]: https://github.com/Chestnut-Robotics/aero-open-sim
