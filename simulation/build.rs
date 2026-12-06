//! Lets the tests and examples find the MuJoCo library at run time.
//!
//! mujoco-rs links MuJoCo dynamically from `MUJOCO_DYNAMIC_LINK_DIR` (set in
//! `.cargo/config.toml`). This adds the same directory as the rpath of every
//! binary in this package, so they run without `LD_LIBRARY_PATH` or
//! `DYLD_LIBRARY_PATH`.

use std::path::Path;

fn main() {
    println!("cargo::rerun-if-env-changed=MUJOCO_DYNAMIC_LINK_DIR");
    let Ok(dir) = std::env::var("MUJOCO_DYNAMIC_LINK_DIR") else {
        return;
    };
    if !Path::new(&dir).is_dir() {
        panic!("{dir} does not exist: run scripts/setup-mujoco.sh first");
    }
    println!("cargo::rustc-link-arg=-Wl,-rpath,{dir}");
}
