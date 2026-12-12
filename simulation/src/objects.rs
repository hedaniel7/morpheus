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

/// Path to the dish-rack kitchen counter scene MJCF.
pub const DISH_RACK_SCENE: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/model/scene_dish_rack.xml");

/// Total duration of [`KitchenSequence`], in s.
pub const KITCHEN_DURATION: f64 = 7.4;

/// Total duration of [`DishRackSequence`], in s.
pub const DISH_RACK_DURATION: f64 = 8.8;

/// Total duration of [`RackMugSequence`], in s.
pub const RACK_MUG_DURATION: f64 = 7.2;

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
    /// Optional custom yaw rotation around `+z` in rad (`None` uses `object.default_yaw()`).
    pub yaw_rad: Option<f64>,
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
            yaw_rad: None,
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

/// Whether `DishRack037` and the scanned ceramic plate are present in `.objects/`.
pub fn dish_rack_available() -> bool {
    let dir = objects_dir();
    dir.join("DishRack037/model.xml").is_file()
        && dir.join(PLATE_MODEL_DIR).join("model.obj").is_file()
}

fn quat_x(rad: f64) -> [f64; 4] {
    [(rad * 0.5).cos(), (rad * 0.5).sin(), 0.0, 0.0]
}

fn quat_y(rad: f64) -> [f64; 4] {
    [(rad * 0.5).cos(), 0.0, (rad * 0.5).sin(), 0.0]
}

fn quat_z(rad: f64) -> [f64; 4] {
    [(rad * 0.5).cos(), 0.0, 0.0, (rad * 0.5).sin()]
}

struct ScannedBody<'a> {
    prefix: &'a str,
    body_name: &'a str,
    model_dir: &'a Path,
    pos: [f64; 3],
    quat: [f64; 4],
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
    *body.quat_mut() = item.quat;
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
        if item.free_joint {
            // Let the object's own sliding friction govern contact instead of
            // MuJoCo taking the max with the hand's default 0.8 friction.
            cg.set_priority(1);
        }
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
            quat: quat_z(config.yaw_rad.unwrap_or_else(|| config.object.default_yaw())),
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
                quat: quat_z(std::f64::consts::FRAC_PI_2),
                free_joint: false,
                total_mass: None,
                friction: 0.85,
            },
        );
    }

    Hand::from_model(spec.compile().expect("could not compile the kitchen scene"))
}

/// One free-body scanned item on the cluttered multi-object kitchen counter.
#[derive(Debug, Clone, Copy)]
pub struct ClutterItem {
    /// Which real 3D-scanned object to place.
    pub object: ScannedObject,
    /// Counter `(x, y)` position in meters.
    pub xy: [f64; 2],
    /// Mass in kg.
    pub mass: f64,
    /// Sliding friction coefficient.
    pub friction: f64,
}

/// Default 3-object cluttered kitchen counter: CoffeeJar, MugWhiteYellow, and Cup
/// arranged with clean depth sightlines beside the porcelain serving tray.
pub fn default_clutter() -> [ClutterItem; 3] {
    [
        ClutterItem {
            object: ScannedObject::CoffeeJar,
            xy: [0.06, -0.04],
            mass: 0.35,
            friction: 0.85,
        },
        ClutterItem {
            object: ScannedObject::MugWhiteYellow,
            xy: [0.24, -0.06],
            mass: 0.45,
            friction: 0.45,
        },
        ClutterItem {
            object: ScannedObject::Cup,
            xy: [0.16, 0.06],
            mass: 0.25,
            friction: 0.55,
        },
    ]
}

/// Builds a cluttered kitchen counter scene with multiple real 3D-scanned free-body
/// objects (`object_0`, `object_1`, ...) and the porcelain serving tray at `[0.18, 0.25, 0.0]`.
pub fn cluttered_kitchen_hand(items: &[ClutterItem]) -> Hand {
    let mut spec = MjSpec::from_xml(KITCHEN_SCENE).expect("could not load the kitchen scene");
    let start_pos = [-0.08, -0.12, 0.26];
    let target = spec
        .body_mut("wrist_target")
        .expect("the scene has no wrist_target");
    *target.pos_mut() = start_pos;
    let start_quat = *target.quat();
    let mount = spec
        .body_mut("tetheria_mount")
        .expect("the scene has no tetheria_mount");
    mount.add_free_joint();
    *mount.pos_mut() = start_pos;
    *mount.quat_mut() = start_quat;

    let root = objects_dir();
    for (i, item) in items.iter().enumerate() {
        let prefix = format!("obj{i}");
        let body_name = format!("object_{i}");
        add_scanned_body(
            &mut spec,
            &ScannedBody {
                prefix: &prefix,
                body_name: &body_name,
                model_dir: &root.join(item.object.model_dir()),
                pos: [item.xy[0], item.xy[1], 0.001],
                quat: quat_z(item.object.default_yaw()),
                free_joint: true,
                total_mass: Some(item.mass),
                friction: item.friction,
            },
        );
    }

    add_scanned_body(
        &mut spec,
        &ScannedBody {
            prefix: "tray",
            body_name: "serving_tray",
            model_dir: &root.join("Threshold_Tray_Rectangle_Porcelain"),
            pos: [0.18, 0.25, 0.0],
            quat: quat_z(std::f64::consts::FRAC_PI_2),
            free_joint: false,
            total_mass: None,
            friction: 0.85,
        },
    );

    Hand::from_model(
        spec.compile()
            .expect("could not compile the cluttered kitchen scene"),
    )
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

fn smooth_scalar(a: f64, b: f64, t: f64) -> f64 {
    let t = t.clamp(0.0, 1.0);
    let s = t * t * (3.0 - 2.0 * t);
    a + (b - a) * s
}

fn cubic_bezier(p0: [f64; 3], p1: [f64; 3], p2: [f64; 3], p3: [f64; 3], t: f64) -> [f64; 3] {
    let t = t.clamp(0.0, 1.0);
    // Smoothstep timing so velocity starts and ends gently at 0.
    let u = t * t * (3.0 - 2.0 * t);
    let m = 1.0 - u;
    let (w0, w1, w2, w3) = (m * m * m, 3.0 * m * m * u, 3.0 * m * u * u, u * u * u);
    std::array::from_fn(|i| w0 * p0[i] + w1 * p1[i] + w2 * p2[i] + w3 * p3[i])
}

/// Real 3D-scanned turquoise ceramic salad plate (222 mm diameter, 28.4 mm deep).
const PLATE_MODEL_DIR: &str = "Room_Essentials_Salad_Plate_Turquoise";
const PLATE_RADIUS: f64 = 0.111;
const PLATE_DEPTH: f64 = 0.0284;

/// Configuration for the real RoboCasa wire dish-rack scene.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DishRackConfig {
    /// Total mass of the plate, in kg.
    pub mass: f64,
    /// Sliding friction coefficient of the plate surface.
    pub friction: f64,
    /// Place a drying ceramic mug upside-down on the front grid of the rack.
    pub with_mug: bool,
}

impl Default for DishRackConfig {
    fn default() -> Self {
        Self {
            mass: 0.24,
            friction: 0.90,
            with_mug: true,
        }
    }
}

fn xml_attr<'a>(line: &'a str, key: &str) -> Option<&'a str> {
    let needle = format!("{key}=\"");
    let rest = line.split_once(&needle)?.1;
    Some(rest.split_once('"')?.0)
}

fn parse_nums<const N: usize>(s: &str) -> Option<[f64; N]> {
    let mut vals = s.split_whitespace().map(|p| p.parse::<f64>().ok());
    let mut out = [0.0; N];
    for slot in &mut out {
        *slot = vals.next()??;
    }
    Some(out)
}

/// Loads the real RoboCasa Lightwheel `DishRack037` visual mesh and its exact
/// per-wire box collision geometry from `model.xml` (skipping the coarse CoACD
/// fallback hulls that would bridge across the plate slots).
fn add_dish_rack(spec: &mut MjSpec, model_dir: &Path, pos: [f64; 3]) {
    let xml_path = model_dir.join("model.xml");
    assert!(
        xml_path.is_file(),
        "{} missing: run scripts/setup-objects.sh first",
        xml_path.display()
    );

    let tex = spec.add_texture();
    tex.set_name("dish_rack_tex").unwrap();
    tex.set_type(MjtTexture::mjTEXTURE_2D);
    tex.set_file(
        model_dir
            .join("visual/T_DishRack037_BC001.png")
            .to_str()
            .unwrap(),
    );

    let mat = spec.add_material();
    mat.set_name("dish_rack_mat").unwrap();
    mat.set_texture(MjtTextureRoleBase::mjTEXROLE_RGB, "dish_rack_tex");
    mat.set_specular(0.5);
    mat.set_shininess(0.5);

    let vm = spec.add_mesh();
    vm.set_name("dish_rack_vis").unwrap();
    vm.set_file(model_dir.join("visual/DishRack037.obj").to_str().unwrap());

    let world = spec.world_body_mut();
    let body = world.add_body();
    body.set_name("dish_rack").unwrap();
    *body.pos_mut() = pos;

    let vg = body.add_geom();
    vg.set_type(MjtGeomBase::mjGEOM_MESH);
    vg.set_meshname("dish_rack_vis");
    vg.set_material("dish_rack_mat");
    vg.set_contype(0);
    vg.set_conaffinity(0);
    vg.set_group(2);

    let xml = std::fs::read_to_string(&xml_path).expect("could not read DishRack037/model.xml");
    let mut box_count = 0usize;
    for line in xml.lines() {
        if !line.contains("type=\"box\"") {
            continue;
        }
        let Some(p) = xml_attr(line, "pos").and_then(parse_nums::<3>) else {
            continue;
        };
        let Some(s) = xml_attr(line, "size").and_then(parse_nums::<3>) else {
            continue;
        };
        let q = xml_attr(line, "quat")
            .and_then(parse_nums::<4>)
            .unwrap_or([1.0, 0.0, 0.0, 0.0]);
        let g = body.add_geom();
        g.set_type(MjtGeomBase::mjGEOM_BOX);
        *g.pos_mut() = p;
        *g.size_mut() = s;
        *g.quat_mut() = q;
        g.set_group(3);
        g.set_condim(6);
        *g.friction_mut() = [0.5, 0.01, 0.001];
        box_count += 1;
    }
    assert!(box_count > 100, "unexpected DishRack037/model.xml format");
}

/// Center `(x, y, z)` of the upright plate standing in `DishRack037`'s center slot.
fn plate_slot_pose() -> [f64; 3] {
    // Bottom grid wires sit at z = 0.040 m; back horizontal rail at y = 0.150, z = 0.082.
    let z_c = 0.041 + PLATE_RADIUS;
    let dz = z_c - 0.082;
    let y_c = 0.146 - (PLATE_RADIUS * PLATE_RADIUS - dz * dz).max(0.0).sqrt();
    // Center slot spans x in [-0.0173, +0.0194] (midpoint +0.001).
    let x_base = 0.001 - 0.5 * PLATE_DEPTH;
    [x_base, y_c, z_c]
}

/// Builds the kitchen counter scene with the real RoboCasa wire dish rack
/// (`DishRack037`), one upright real 3D-scanned ceramic plate in its center
/// slot, and an optional drying ceramic mug on the front deck.
pub fn dish_rack_hand(config: DishRackConfig) -> Hand {
    let mut spec = MjSpec::from_xml(DISH_RACK_SCENE).expect("could not load the dish-rack scene");
    let [_, y_c, z_c] = plate_slot_pose();
    let start_pos = [-0.015, y_c - 0.015, z_c + PLATE_RADIUS + 0.200];
    let target = spec
        .body_mut("wrist_target")
        .expect("the scene has no wrist_target");
    *target.pos_mut() = start_pos;
    let start_quat = *target.quat();
    let mount = spec
        .body_mut("tetheria_mount")
        .expect("the scene has no tetheria_mount");
    mount.add_free_joint();
    *mount.pos_mut() = start_pos;
    *mount.quat_mut() = start_quat;

    let root = objects_dir();
    add_dish_rack(&mut spec, &root.join("DishRack037"), [0.0, 0.0, 0.0]);

    add_scanned_body(
        &mut spec,
        &ScannedBody {
            prefix: "plate",
            body_name: "object",
            model_dir: &root.join(PLATE_MODEL_DIR),
            pos: plate_slot_pose(),
            quat: quat_y(std::f64::consts::FRAC_PI_2),
            free_joint: true,
            total_mass: Some(config.mass),
            friction: config.friction,
        },
    );

    if config.with_mug {
        // Real ceramic mug resting upside-down on the front drying deck (z_grid = 0.040).
        add_scanned_body(
            &mut spec,
            &ScannedBody {
                prefix: "mug",
                body_name: "drying_mug",
                model_dir: &root.join(ScannedObject::MugWhiteYellow.model_dir()),
                pos: [-0.095, -0.055, 0.040 + ScannedObject::MugWhiteYellow.height()],
                quat: quat_x(std::f64::consts::PI),
                free_joint: false,
                total_mass: None,
                friction: 0.7,
            },
        );
    }

    Hand::from_model(
        spec.compile()
            .expect("could not compile the dish-rack scene"),
    )
}

/// Builds the real wire dish-rack scene (`DishRack037`) with a free-body real
/// 3D-scanned ceramic mug resting upright on the front drying deck (`z = 0.041`),
/// surrounded by the 98 mm wire side rails and an upright salad plate behind it.
pub fn dish_rack_mug_hand(mass: f64, friction: f64) -> Hand {
    let mut spec = MjSpec::from_xml(DISH_RACK_SCENE).expect("could not load the dish-rack scene");
    // Side-grasp starting pose outside the front-left of the wire rack.
    let start_pos = [-0.28, -0.18, 0.145];
    let start_quat = [0.696_364, -0.696_364, -0.122_788, 0.122_788];
    let target = spec
        .body_mut("wrist_target")
        .expect("the scene has no wrist_target");
    *target.pos_mut() = start_pos;
    *target.quat_mut() = start_quat;
    let mount = spec
        .body_mut("tetheria_mount")
        .expect("the scene has no tetheria_mount");
    mount.add_free_joint();
    *mount.pos_mut() = start_pos;
    *mount.quat_mut() = start_quat;

    let root = objects_dir();
    add_dish_rack(&mut spec, &root.join("DishRack037"), [0.0, 0.0, 0.0]);

    // Upright ceramic plate in the back slot acts as a real neighbor obstacle.
    add_scanned_body(
        &mut spec,
        &ScannedBody {
            prefix: "plate",
            body_name: "neighbor_plate",
            model_dir: &root.join(PLATE_MODEL_DIR),
            pos: plate_slot_pose(),
            quat: quat_y(std::f64::consts::FRAC_PI_2),
            free_joint: false,
            total_mass: None,
            friction: 0.7,
        },
    );

    // Free-body real scanned ceramic mug sitting upright on the front wire deck (z = 0.041).
    add_scanned_body(
        &mut spec,
        &ScannedBody {
            prefix: "mug",
            body_name: "object",
            model_dir: &root.join(ScannedObject::MugWhiteYellow.model_dir()),
            pos: [-0.095, -0.055, 0.041],
            quat: quat_z(ScannedObject::MugWhiteYellow.default_yaw()),
            free_joint: true,
            total_mass: Some(mass),
            friction,
        },
    );

    Hand::from_model(
        spec.compile()
            .expect("could not compile the dish-rack mug scene"),
    )
}

/// Scripted pick-and-place of an upright plate from `DishRack037` onto the
/// wooden counter beside it: approach top rim from above, pinch between thumb
/// and 4 fingers, lift clear of the wire slots, glide in a smooth arc onto the
/// counter while pitching the plate level, release, and slide out.
#[derive(Debug, Clone, Copy)]
pub struct DishRackSequence {
    start: [f64; 3],
    grasp: [f64; 3],
    lift: [f64; 3],
    arc_ctrl1: [f64; 3],
    arc_ctrl2: [f64; 3],
    place: [f64; 3],
    slide_out: [f64; 3],
    retract: [f64; 3],
}

impl DishRackSequence {
    /// Pitch angle (rad around +Y) at grasp: fingers straight down (`-z`),
    /// palm facing `+x` (back of plate), thumb opposing on `+x` (front rim).
    const GRASP_PITCH: f64 = 70.0_f64.to_radians();
    /// Pitch angle (rad around +Y) at place: holds the plate level right-side
    /// up on the curled fingers so it sets down flat on the wooden counter.
    const PLACE_PITCH: f64 = 4.0_f64.to_radians();
    /// Gentle downward pitch while sliding the fingers cleanly out from
    /// underneath the resting plate without kicking its rim upward.
    const RELEASE_PITCH: f64 = 10.0_f64.to_radians();

    /// Computes wrist waypoints for picking the plate out of `DishRack037`.
    pub fn from_hand(hand: &Hand) -> Self {
        let [_, y_c, z_c] = plate_slot_pose();
        let top_z = z_c + PLATE_RADIUS;

        // At GRASP_PITCH, lowering z_m to top_z + 0.062 brings the thumb pad
        // ~3.5 cm down onto the concave inner rim, directly opposing the index
        // and middle finger pads on the back face.
        let grasp = [-0.015, y_c - 0.015, top_z + 0.062];
        // Lift straight out of the wire slot (~11 cm clears the 98 mm rack).
        let lift_z = top_z + 0.175;
        let lift = [grasp[0], grasp[1], lift_z];

        // Clear counter space right next to DishRack037 (rack ends at x = +0.198).
        // Smooth cubic-Bezier carry-and-place arc from lift to place.
        let place = [0.235, 0.015, 0.072];
        let arc_ctrl1 = [0.060, y_c - 0.010, lift_z + 0.035];
        let arc_ctrl2 = [0.225, 0.015, lift_z - 0.080];
        // Slide fingers horizontally out from beneath the resting plate, then lift.
        let slide_out = [0.095, 0.015, 0.076];
        let retract = [0.095, 0.015, 0.240];

        Self {
            start: hand.data().mocap_pos()[0],
            grasp,
            lift,
            arc_ctrl1,
            arc_ctrl2,
            place,
            slide_out,
            retract,
        }
    }

    /// Wrist `(position, quaternion)` at time `t`, in s.
    pub fn wrist_pose(&self, t: f64) -> ([f64; 3], [f64; 4]) {
        let (pos, pitch) = if t < 0.85 {
            (smooth_lerp(self.start, self.grasp, t / 0.85), Self::GRASP_PITCH)
        } else if t < 1.75 {
            (self.grasp, Self::GRASP_PITCH)
        } else if t < 2.75 {
            (
                smooth_lerp(self.grasp, self.lift, (t - 1.75) / 1.0),
                Self::GRASP_PITCH,
            )
        } else if t < 5.85 {
            let u = (t - 2.75) / 3.1;
            (
                cubic_bezier(self.lift, self.arc_ctrl1, self.arc_ctrl2, self.place, u),
                smooth_scalar(Self::GRASP_PITCH, Self::PLACE_PITCH, u),
            )
        } else if t < 6.45 {
            (self.place, Self::PLACE_PITCH)
        } else if t < 7.35 {
            let u = (t - 6.45) / 0.9;
            (
                smooth_lerp(self.place, self.slide_out, u),
                smooth_scalar(Self::PLACE_PITCH, Self::RELEASE_PITCH, u),
            )
        } else {
            (
                smooth_lerp(self.slide_out, self.retract, (t - 7.35) / 1.0),
                Self::RELEASE_PITCH,
            )
        };
        (pos, quat_y(pitch))
    }

    /// Drives the wrist and servos for `step` and advances `hand` by one step.
    pub fn step(&self, hand: &mut Hand, step: usize, current_limit: u16) {
        let dt = hand.timestep();
        let (pos, quat) = self.wrist_pose(step as f64 * dt);
        hand.set_wrist(pos, quat);

        if step == 0 {
            // Abduct thumb into opposition and pre-flex it slightly so thumb
            // and fingers form an open C-jaw straddling the plate rim.
            hand.command(0, closing(0, current_limit));
            hand.command(
                1,
                morpheus_servo::Command::Position {
                    goal: 2700,
                    speed: 0,
                    acceleration: 0,
                    current_limit,
                },
            );
        } else if step == (0.80 / dt).round() as usize {
            // Bring thumb onto the front face first as a backstop.
            hand.command(1, closing(1, current_limit));
            hand.command(2, closing(2, current_limit));
        } else if step == (0.90 / dt).round() as usize {
            for c in 3..7 {
                hand.command(c, closing(c, current_limit));
            }
        } else if step == (5.85 / dt).round() as usize {
            for c in 0..7 {
                hand.command(c, opening(c, current_limit));
            }
        }
        hand.step();
    }
}

/// Parameters for extracting a drying mug out of the wire dish rack (`DishRack037`).
#[derive(Debug, Clone, Copy)]
pub struct RackMugPlan {
    /// Height above the grasp target to arc over the 98 mm wire rail on approach (m).
    pub approach_arc_z: f64,
    /// Vertical grasp offset relative to mug mid-height (m).
    pub grasp_z_offset: f64,
    /// Servo current limit.
    pub current_limit: u16,
    /// Straight-up lift clearance before carrying out over the front wire rail (m).
    pub lift_clearance_m: f64,
}

impl RackMugPlan {
    /// Naive flat-table strategy: approaches horizontally and snags on the 98 mm wire rail.
    pub fn naive_table() -> Self {
        Self {
            approach_arc_z: 0.0,
            grasp_z_offset: 0.0,
            current_limit: 700,
            lift_clearance_m: 0.14,
        }
    }

    /// Obstacle-aware strategy: arcs +18 cm over the wire rail, clears the rail during
    /// grasp, lifts straight out, and sets the mug upright on the front wooden counter.
    pub fn over_rail_arc() -> Self {
        Self {
            approach_arc_z: 0.18,
            grasp_z_offset: 0.008,
            current_limit: 900,
            lift_clearance_m: 0.18,
        }
    }
}

/// Trajectory + finger commands for [`dish_rack_mug_hand`] driven by [`RackMugPlan`].
#[derive(Debug, Clone, Copy)]
pub struct RackMugSequence {
    plan: RackMugPlan,
    start: [f64; 3],
    quat: [f64; 4],
    over: [f64; 3],
    grasp: [f64; 3],
    lift: [f64; 3],
    carry: [f64; 3],
    place: [f64; 3],
    retract: [f64; 3],
}

impl RackMugSequence {
    /// Computes wrist waypoints for the mug resting on `DishRack037`'s front drying deck.
    pub fn from_hand(hand: &Hand, plan: RackMugPlan) -> Self {
        // Mug sits on the wire drying deck at (-0.095, -0.055, z_base = 0.041, h = 0.105).
        let mug_center = [-0.095, -0.055, 0.041 + 0.052];
        let grasp = [
            mug_center[0] - 0.100,
            mug_center[1] - 0.068,
            mug_center[2] + 0.015 + plan.grasp_z_offset,
        ];
        let over = [grasp[0], grasp[1], grasp[2] + plan.approach_arc_z];
        let lift = [grasp[0], grasp[1], grasp[2] + plan.lift_clearance_m];
        // Carry forward over the front wire rail (y = -0.156) onto the wooden counter,
        // staying well clear of the upright turquoise plate in the back slot (y = +0.063).
        let carry = [grasp[0] + 0.05, -0.31, lift[2]];
        // Counter sits 41 mm below the wire deck; stop slightly above raw offset for soft touchdown.
        let place = [grasp[0] + 0.05, -0.31, grasp[2] - 0.022];
        let retract = [place[0] - 0.06, place[1] - 0.05, place[2] + 0.14];
        Self {
            plan,
            start: hand.data().mocap_pos()[0],
            quat: [0.696_364, -0.696_364, -0.122_788, 0.122_788],
            over,
            grasp,
            lift,
            carry,
            place,
            retract,
        }
    }

    /// Wrist target position at time `t`, in s.
    pub fn wrist_pos(&self, t: f64) -> [f64; 3] {
        let has_arc = self.plan.approach_arc_z > 0.01;
        if t < 0.8 {
            let goal = if has_arc { self.over } else { self.grasp };
            smooth_lerp(self.start, goal, t / 0.8)
        } else if t < 1.4 {
            if has_arc {
                smooth_lerp(self.over, self.grasp, (t - 0.8) / 0.6)
            } else {
                self.grasp
            }
        } else if t < 2.4 {
            self.grasp
        } else if t < 3.4 {
            smooth_lerp(self.grasp, self.lift, (t - 2.4) / 1.0)
        } else if t < 4.7 {
            smooth_lerp(self.lift, self.carry, (t - 3.4) / 1.3)
        } else if t < 5.7 {
            smooth_lerp(self.carry, self.place, (t - 4.7) / 1.0)
        } else if t < 6.2 {
            self.place
        } else {
            smooth_lerp(self.place, self.retract, (t - 6.2) / 1.0)
        }
    }

    /// Drives the wrist and servos for `step` and advances `hand` by one step.
    pub fn step(&self, hand: &mut Hand, step: usize) {
        let dt = hand.timestep();
        hand.set_wrist(self.wrist_pos(step as f64 * dt), self.quat);
        let lim = self.plan.current_limit;
        if step == 0 {
            hand.command(0, closing(0, lim));
            for c in 1..7 {
                hand.command(c, opening(c, lim));
            }
        } else if step == (1.4 / dt).round() as usize {
            for c in 3..7 {
                hand.command(c, closing(c, lim));
            }
        } else if step == (1.6 / dt).round() as usize {
            hand.command(1, closing(1, lim));
            hand.command(2, closing(2, lim));
        } else if step == (5.8 / dt).round() as usize {
            for c in 1..7 {
                hand.command(c, opening(c, lim));
            }
        }
        hand.step();
    }
}
