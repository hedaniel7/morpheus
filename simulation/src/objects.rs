//! Real 3D-scanned household objects from Google Scanned Objects
//! (`kevinzakka/mujoco_scanned_objects`), loaded into a kitchen counter scene
//! (`scene_kitchen.xml`) alongside a porcelain serving tray.
//!
//! Run `scripts/setup-objects.sh` once per checkout to populate `.objects/`.

use std::path::{Path, PathBuf};

use mujoco_rs::prelude::*;

use crate::Hand;
use crate::scene::{closing, opening};

/// Path to the kitchen counter scene MJCF.
pub const KITCHEN_SCENE: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/model/scene_kitchen.xml");

/// Total duration of [`KitchenSequence`], in s.
pub const KITCHEN_DURATION: f64 = 7.4;

/// Curated everyday objects from Google Scanned Objects (CC-BY 4.0).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ScannedObject {
    /// White/yellow ceramic mug (102 mm body, 105 mm tall).
    MugWhiteYellow,
    /// White beaded porcelain coffee mug (97 mm body, 115 mm tall).
    MugPorcelain,
    /// Instant coffee jar (79 × 97 mm, 186 mm tall).
    CoffeeJar,
    /// Modern Ecoforms cup (100 mm diameter, 72 mm tall).
    Cup,
    /// Glazed porcelain ramekin / small bowl (89 mm diameter, 43 mm tall).
    Ramekin,
}

impl ScannedObject {
    /// Directory name inside `.objects/`.
    pub fn model_dir(self) -> &'static str {
        match self {
            Self::MugWhiteYellow => "Room_Essentials_Mug_White_Yellow",
            Self::MugPorcelain => "Threshold_Porcelain_Coffee_Mug_All_Over_Bead_White",
            Self::CoffeeJar => {
                "Nescafe_Tasters_Choice_Instant_Coffee_Decaf_House_Blend_Light_7_oz"
            }
            Self::Cup => "Ecoforms_Cup_B4_SAN",
            Self::Ramekin => "BIA_Porcelain_Ramekin_With_Glazed_Rim_35_45_oz_cup",
        }
    }

    /// Default realistic mass, in kg.
    pub fn default_mass(self) -> f64 {
        match self {
            Self::MugWhiteYellow => 0.28,
            Self::MugPorcelain => 0.30,
            Self::CoffeeJar => 0.32,
            Self::Cup => 0.14,
            Self::Ramekin => 0.16,
        }
    }

    /// Approximate outer body radius facing the palm (`-y`), in m, used to
    /// scale the grasp approach cleanly to each real object's width.
    pub fn body_radius(self) -> f64 {
        match self {
            Self::MugWhiteYellow => 0.048,
            Self::MugPorcelain => 0.047,
            Self::CoffeeJar => 0.040,
            Self::Cup => 0.048,
            Self::Ramekin => 0.044,
        }
    }

    /// Height of the object, in m.
    pub fn height(self) -> f64 {
        match self {
            Self::MugWhiteYellow => 0.105,
            Self::MugPorcelain => 0.115,
            Self::CoffeeJar => 0.186,
            Self::Cup => 0.072,
            Self::Ramekin => 0.043,
        }
    }

    /// Default yaw rotation around +z (rad) so mug handles point clear of the
    /// palm and wrapping fingertips.
    pub fn default_yaw(self) -> f64 {
        match self {
            Self::MugWhiteYellow => std::f64::consts::FRAC_PI_2,
            Self::MugPorcelain => -std::f64::consts::FRAC_PI_2,
            Self::CoffeeJar | Self::Cup | Self::Ramekin => 0.0,
        }
    }

    /// Parses a short CLI name (`mug`, `porcelain`, `coffee`, `cup`, `ramekin`).
    pub fn parse(name: &str) -> Option<Self> {
        match name {
            "mug" | "white-mug" => Some(Self::MugWhiteYellow),
            "porcelain" | "porcelain-mug" => Some(Self::MugPorcelain),
            "coffee" | "jar" | "coffee-jar" => Some(Self::CoffeeJar),
            "cup" => Some(Self::Cup),
            "ramekin" | "bowl" => Some(Self::Ramekin),
            _ => None,
        }
    }
}

/// Configuration for the real-scanned-object kitchen scene.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct KitchenConfig {
    pub object: ScannedObject,
    /// Total mass of the object, in kg.
    pub mass: f64,
    /// Sliding friction coefficient of the object surface.
    pub friction: f64,
    /// Initial `(x, y)` shift of the object on the counter, in m.
    pub offset_xy: [f64; 2],
    /// Place the scanned porcelain serving tray at `y = +0.20 m` as the target.
    pub with_tray: bool,
}

impl KitchenConfig {
    pub fn for_object(object: ScannedObject) -> Self {
        Self {
            object,
            mass: object.default_mass(),
            friction: 0.85,
            offset_xy: [0.0, 0.0],
            with_tray: true,
        }
    }
}

impl Default for KitchenConfig {
    fn default() -> Self {
        Self::for_object(ScannedObject::CoffeeJar)
    }
}

/// Returns the `.objects/` directory at the workspace root.
pub fn objects_dir() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .expect("simulation crate has workspace parent")
        .join(".objects")
}

/// Whether `scripts/setup-objects.sh` has populated `.objects/`.
pub fn objects_available() -> bool {
    objects_dir()
        .join(ScannedObject::CoffeeJar.model_dir())
        .join("model.obj")
        .is_file()
}

struct ScannedBody<'a> {
    prefix: &'a str,
    body_name: &'a str,
    model_dir: &'a Path,
    pos: [f64; 3],
    yaw: f64,
    free_joint: bool,
    total_mass: Option<f64>,
    friction: f64,
}

fn add_scanned_body(spec: &mut MjSpec, item: &ScannedBody<'_>) {
    assert!(
        item.model_dir.join("model.obj").is_file(),
        "{} missing: run scripts/setup-objects.sh first",
        item.model_dir.display()
    );

    let tex_name = format!("{}_tex", item.prefix);
    let mat_name = format!("{}_mat", item.prefix);
    let vis_mesh = format!("{}_vis", item.prefix);

    let tex = spec.add_texture();
    tex.set_name(&tex_name).unwrap();
    tex.set_type(MjtTexture::mjTEXTURE_2D);
    tex.set_file(item.model_dir.join("texture.png").to_str().unwrap());

    let mat = spec.add_material();
    mat.set_name(&mat_name).unwrap();
    mat.set_texture(MjtTextureRoleBase::mjTEXROLE_RGB, &tex_name);
    mat.set_specular(0.4);
    mat.set_shininess(0.4);

    let vm = spec.add_mesh();
    vm.set_name(&vis_mesh).unwrap();
    vm.set_file(item.model_dir.join("model.obj").to_str().unwrap());

    let mut col_files: Vec<PathBuf> = std::fs::read_dir(item.model_dir)
        .expect("could not read scanned object directory")
        .filter_map(|e| e.ok().map(|e| e.path()))
        .filter(|p| {
            p.file_name()
                .and_then(|s| s.to_str())
                .is_some_and(|n| n.starts_with("model_collision_") && n.ends_with(".obj"))
        })
        .collect();
    col_files.sort();
    assert!(
        !col_files.is_empty(),
        "no collision meshes in {}",
        item.model_dir.display()
    );

    let mut col_names = Vec::with_capacity(col_files.len());
    for (i, path) in col_files.iter().enumerate() {
        let name = format!("{}_col_{i}", item.prefix);
        let m = spec.add_mesh();
        m.set_name(&name).unwrap();
        m.set_file(path.to_str().unwrap());
        col_names.push(name);
    }

    let world = spec.world_body_mut();
    let body = world.add_body();
    body.set_name(item.body_name).unwrap();
    *body.pos_mut() = item.pos;
    *body.quat_mut() = [(item.yaw * 0.5).cos(), 0.0, 0.0, (item.yaw * 0.5).sin()];
    if item.free_joint {
        let j = body.add_free_joint();
        j.set_name(item.body_name).unwrap();
    }

    let vg = body.add_geom();
    vg.set_type(MjtGeomBase::mjGEOM_MESH);
    vg.set_meshname(&vis_mesh);
    vg.set_material(&mat_name);
    vg.set_contype(0);
    vg.set_conaffinity(0);
    vg.set_group(2);

    let part_mass = item.total_mass.map(|m| m / col_names.len() as f64);
    for col in &col_names {
        let cg = body.add_geom();
        cg.set_type(MjtGeomBase::mjGEOM_MESH);
        cg.set_meshname(col);
        cg.set_group(3);
        cg.set_condim(6);
        *cg.friction_mut() = [item.friction, 0.02, 0.002];
        if let Some(m) = part_mass {
            cg.set_mass(m);
        }
    }
}

/// Builds the kitchen counter scene with a real 3D-scanned object (and
/// optional porcelain serving tray).
pub fn kitchen_hand(config: KitchenConfig) -> Hand {
    let mut spec = MjSpec::from_xml(KITCHEN_SCENE).expect("could not load the kitchen scene");
    let target = spec
        .body("wrist_target")
        .expect("the scene has no wrist_target");
    let start_pos = *target.pos();
    let start_quat = *target.quat();
    let mount = spec
        .body_mut("tetheria_mount")
        .expect("the scene has no tetheria_mount");
    mount.add_free_joint();
    *mount.pos_mut() = start_pos;
    *mount.quat_mut() = start_quat;

    let root = objects_dir();
    add_scanned_body(
        &mut spec,
        &ScannedBody {
            prefix: "obj",
            body_name: "object",
            model_dir: &root.join(config.object.model_dir()),
            pos: [0.15 + config.offset_xy[0], config.offset_xy[1], 0.001],
            yaw: config.object.default_yaw(),
            free_joint: true,
            total_mass: Some(config.mass),
            friction: config.friction,
        },
    );

    if config.with_tray {
        add_scanned_body(
            &mut spec,
            &ScannedBody {
                prefix: "tray",
                body_name: "serving_tray",
                model_dir: &root.join("Threshold_Tray_Rectangle_Porcelain"),
                pos: [0.15, 0.20, 0.0],
                yaw: std::f64::consts::FRAC_PI_2,
                free_joint: false,
                total_mass: None,
                friction: 0.85,
            },
        );
    }

    Hand::from_model(spec.compile().expect("could not compile the kitchen scene"))
}

/// Scripted approach, grasp, lift, carry onto the porcelain tray, place and
/// release for [`kitchen_hand`].
#[derive(Debug, Clone, Copy)]
pub struct KitchenSequence {
    start: [f64; 3],
    quat: [f64; 4],
    grasp: [f64; 3],
    carry_y: f64,
    place_z: f64,
}

impl KitchenSequence {
    const LIFT_Z: f64 = 0.220;
    const RETRACT_Z: f64 = 0.260;

    /// Computes wrist waypoints tailored to `config.object`'s real scanned size.
    pub fn from_hand(hand: &Hand, config: KitchenConfig) -> Self {
        let r = config.object.body_radius();
        // Keep the palm cleanly behind the real scanned object (-y) and centered
        // along x, matching the Aero Hand's palm center (~87 mm ahead of wrist).
        let grasp_x = 0.050;
        let grasp_y = -(r + 0.026);
        let grasp_z = (0.5 * config.object.height() + 0.015).clamp(0.056, 0.105);
        // Tray floor sits ~14 mm above the counter.
        let tray_floor = if config.with_tray { 0.014 } else { 0.0 };
        let carry_y = grasp_y + 0.20;
        Self {
            start: hand.data().mocap_pos()[0],
            quat: hand.data().mocap_quat()[0],
            grasp: [grasp_x, grasp_y, grasp_z],
            carry_y,
            place_z: grasp_z + tray_floor,
        }
    }

    /// Wrist target position at time `t`, in s.
    pub fn wrist_pos(&self, t: f64) -> [f64; 3] {
        let lift = [self.grasp[0], self.grasp[1], Self::LIFT_Z];
        let carry = [self.grasp[0], self.carry_y, Self::LIFT_Z];
        let place = [self.grasp[0], self.carry_y, self.place_z];
        let retract = [self.grasp[0], self.carry_y, Self::RETRACT_Z];

        if t < 0.8 {
            smooth_lerp(self.start, self.grasp, t / 0.8)
        } else if t < 2.0 {
            self.grasp
        } else if t < 3.1 {
            smooth_lerp(self.grasp, lift, (t - 2.0) / 1.1)
        } else if t < 4.3 {
            smooth_lerp(lift, carry, (t - 3.1) / 1.2)
        } else if t < 5.5 {
            smooth_lerp(carry, place, (t - 4.3) / 1.2)
        } else if t < 6.4 {
            place
        } else {
            smooth_lerp(place, retract, (t - 6.4) / 1.0)
        }
    }

    /// Drives the wrist and servos for `step` and advances `hand` by one step.
    pub fn step(&self, hand: &mut Hand, step: usize, current_limit: u16) {
        let dt = hand.timestep();
        hand.set_wrist(self.wrist_pos(step as f64 * dt), self.quat);

        if step == 0 {
            hand.command(0, closing(0, current_limit));
        } else if step == (0.8 / dt).round() as usize {
            hand.command(1, closing(1, current_limit));
            hand.command(2, closing(2, current_limit));
            for c in 3..7 {
                hand.command(c, closing(c, current_limit));
            }
        } else if step == (5.5 / dt).round() as usize {
            for c in [1, 2, 3, 4, 5, 6] {
                hand.command(c, opening(c, current_limit));
            }
        }
        hand.step();
    }
}

fn smooth_lerp(a: [f64; 3], b: [f64; 3], t: f64) -> [f64; 3] {
    let t = t.clamp(0.0, 1.0);
    let s = t * t * (3.0 - 2.0 * t);
    std::array::from_fn(|i| a[i] + (b[i] - a[i]) * s)
}
