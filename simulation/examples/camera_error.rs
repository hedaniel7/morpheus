//! How far off may the camera be? Shifts the seen object position and
//! picks the mug from each spot.
//!
//! ```sh
//! cargo run --release --example camera_error                 # the whole map, ~1 min
//! cargo run --release --example camera_error -- --view 10 -5 # one cell, in a window
//! ```

use morpheus_control::signals::ForceModel;
use morpheus_control::skill::{self, PickParams};
use morpheus_control::{CHANNELS, Hand};
use morpheus_simulation::scene::{PickObject, pick_hand_with};
use morpheus_simulation::sim_hand::SimHand;

/// A hand whose camera sees the object shifted by `error`.
struct MisplacedCamera {
    hand: SimHand,
    error: [f64; 3],
}

impl Hand for MisplacedCamera {
    fn set_positions(&mut self, goals: [u16; CHANNELS], current_limit: u16) {
        self.hand.set_positions(goals, current_limit);
    }
    fn positions(&self) -> [u16; CHANNELS] {
        self.hand.positions()
    }
    fn currents(&self) -> [i16; CHANNELS] {
        self.hand.currents()
    }
    fn move_wrist(&mut self, position: [f64; 3]) {
        self.hand.move_wrist(position);
    }
    fn wrist_position(&self) -> [f64; 3] {
        self.hand.wrist_position()
    }
    fn object_position(&self) -> [f64; 3] {
        let p = self.hand.object_position();
        std::array::from_fn(|i| p[i] + self.error[i])
    }
    fn tick(&mut self) {
        self.hand.tick();
    }
}

fn main() {
    let params = PickParams::default();
    let force = ForceModel::default();
    let mug = PickObject::mug();
    let baseline = skill::calibrate(
        &mut SimHand::new(pick_hand_with(mug)),
        params.current_limit,
        [-0.1, 0.0, 0.0],
    );

    // `--view dx dy`: play one cell in a window, errors in mm.
    let args: Vec<String> = std::env::args().collect();
    if let Some(i) = args.iter().position(|a| a == "--view") {
        let mm = |k: usize| {
            args[i + k]
                .parse::<f64>()
                .expect("--view needs dx dy in mm")
                / 1000.0
        };
        let mut hand = MisplacedCamera {
            hand: SimHand::new(pick_hand_with(mug)).with_viewer(),
            error: [mm(1), mm(2), 0.0],
        };
        let attempt = skill::pick(&mut hand, &params, &baseline, &force);
        println!(
            "lifted {:.1} cm, slip sensed: {}, missed: {}",
            attempt.lifted * 100.0,
            attempt.slipped,
            attempt.missed()
        );
        while hand.hand.viewer_open() {
            hand.tick();
        }
        return;
    }

    let steps = [-0.015, -0.01, -0.005, 0.0, 0.005, 0.01, 0.015];
    println!(
        "camera error in x (rows) and y (columns), mm; cell: lifted cm, S = slip sensed, M = missed"
    );
    print!("       ");
    for dy in steps {
        print!("{:>7.0}", dy * 1000.0);
    }
    println!();
    for dx in steps {
        print!("{:>7.0}", dx * 1000.0);
        for dy in steps {
            let mut hand = MisplacedCamera {
                hand: SimHand::new(pick_hand_with(mug)),
                error: [dx, dy, 0.0],
            };
            let attempt = skill::pick(&mut hand, &params, &baseline, &force);
            let mark = match (attempt.missed(), attempt.slipped) {
                (true, _) => "M",
                (_, true) => "S",
                _ => " ",
            };
            print!("{:>6.1}{mark}", attempt.lifted * 100.0);
        }
        println!();
    }
}
