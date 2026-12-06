//! Compares proprioceptive servo signatures across table pick regimes.
//!
//! Runs clean lifts, pose-offset lifts, low-current slip vs. firm recovery,
//! and too-heavy drop, then prints a side-by-side table of finger positions,
//! currents, lift height and placement tilt.
//!
//! ```sh
//! cargo run --release --example signatures
//! cargo run --release --example signatures -- --csv /tmp/signatures.csv
//! ```

use std::fs;

use morpheus_simulation::scene::{PICK_DURATION, PickObject, PickSequence, pick_hand_at};

struct Row {
    name: &'static str,
    limit: u16,
    lifted_cm: f64,
    carried_y_cm: f64,
    tilt_deg: f64,
    carry_pos: [i32; 4],
    carry_cur: [i16; 4],
}

fn eval_table(name: &'static str, object: PickObject, offset: [f64; 2], limit: u16) -> Row {
    let mut hand = pick_hand_at(object, offset);
    let seq = PickSequence::from_hand(&hand);
    let dt = hand.timestep();
    let start = hand.object_position().unwrap();

    let mut lifted = start;
    let mut carried = start;
    let mut carry_pos = [0; 4];
    let mut carry_cur = [0; 4];

    for step in 0..(PICK_DURATION / dt).round() as usize {
        seq.step(&mut hand, step, limit);
        if step == (3.0 / dt).round() as usize {
            lifted = hand.object_position().unwrap();
        } else if step == (4.0 / dt).round() as usize {
            carried = hand.object_position().unwrap();
            carry_pos = [3, 4, 5, 6].map(|c| hand.readings(c).position);
            carry_cur = [3, 4, 5, 6].map(|c| hand.readings(c).current);
        }
    }

    Row {
        name,
        limit,
        lifted_cm: (lifted[2] - start[2]) * 100.0,
        carried_y_cm: (carried[1] - start[1]) * 100.0,
        tilt_deg: hand.object_tilt_deg().unwrap(),
        carry_pos,
        carry_cur,
    }
}

fn main() {
    let mut csv_path: Option<String> = None;
    let mut args = std::env::args().skip(1);
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--csv" => csv_path = Some(args.next().expect("--csv needs a path")),
            other => panic!("unknown argument: {other}\nusage: signatures [--csv path.csv]"),
        }
    }

    let heavy_slip = PickObject::Mug {
        mass: 1.8,
        friction: 0.20,
    };
    let too_heavy = PickObject::Mug {
        mass: 3.0,
        friction: 0.8,
    };

    let rows = [
        eval_table("table_mug_clean", PickObject::mug(), [0.0, 0.0], 700),
        eval_table("table_mug_offset", PickObject::mug(), [0.006, 0.005], 700),
        eval_table("table_slip_low500", heavy_slip, [0.0, 0.0], 500),
        eval_table("table_slip_firm900", heavy_slip, [0.0, 0.0], 900),
        eval_table("table_too_heavy_3kg", too_heavy, [0.0, 0.0], 700),
    ];

    println!(
        "{:<20} {:>5} {:>7} {:>7} {:>6}  {:<26} {:<24}",
        "scenario", "limit", "lift_cm", "dy_cm", "tilt", "carry_pos [I M R P]", "carry_cur [I M R P]"
    );
    println!("{}", "-".repeat(102));
    for r in &rows {
        println!(
            "{:<20} {:>5} {:>7.1} {:>7.1} {:>5.1}°  [{:>4} {:>4} {:>4} {:>4}]       [{:>4} {:>4} {:>4} {:>4}]",
            r.name,
            r.limit,
            r.lifted_cm,
            r.carried_y_cm,
            r.tilt_deg,
            r.carry_pos[0],
            r.carry_pos[1],
            r.carry_pos[2],
            r.carry_pos[3],
            r.carry_cur[0],
            r.carry_cur[1],
            r.carry_cur[2],
            r.carry_cur[3],
        );
    }

    if let Some(path) = csv_path {
        let mut out = String::from(
            "scenario,limit,lift_cm,dy_cm,tilt_deg,pos_i,pos_m,pos_r,pos_p,cur_i,cur_m,cur_r,cur_p\n",
        );
        for r in &rows {
            out.push_str(&format!(
                "{},{},{:.2},{:.2},{:.2},{},{},{},{},{},{},{},{}\n",
                r.name,
                r.limit,
                r.lifted_cm,
                r.carried_y_cm,
                r.tilt_deg,
                r.carry_pos[0],
                r.carry_pos[1],
                r.carry_pos[2],
                r.carry_pos[3],
                r.carry_cur[0],
                r.carry_cur[1],
                r.carry_cur[2],
                r.carry_cur[3],
            ));
        }
        fs::write(&path, out).expect("could not write CSV");
        println!("\nWrote {path}");
    }
}
