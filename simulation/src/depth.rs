//! Depth camera perception and coarse dream-world construction.
//!
//! Main flow:
//! `Hand + camera name -> render depth image -> 3D point cloud -> DepthEstimate`
//! `DepthEstimate + (mass, friction) -> dream_world (coarse cylinder, no scanned mesh)`
//!
//! Nothing here reads ground-truth object positions from MuJoCo.

use mujoco_rs::prelude::*;
use mujoco_rs::renderer::MjRenderer;

use crate::Hand;
use crate::objects::KITCHEN_SCENE;

/// Resolution of the simulated depth camera (fast to render, plenty for a coarse fit).
const WIDTH: u32 = 160;
const HEIGHT: u32 = 120;

/// Only points inside this box above the counter belong to the target object
/// (excludes the table surface below 10 mm and the serving tray at y > 0.11).
const WORKSPACE_X: [f64; 2] = [0.02, 0.30];
const WORKSPACE_Y: [f64; 2] = [-0.14, 0.11];
const WORKSPACE_Z: [f64; 2] = [0.010, 0.45];

/// Wider counter workspace used for multi-object clutter segmentation
/// (still cleanly excludes the serving tray placed at y >= 0.165).
const CLUTTER_X: [f64; 2] = [-0.04, 0.36];
const CLUTTER_Y: [f64; 2] = [-0.18, 0.13];

/// Two depth points closer than this in XY belong to the same object cluster.
const CLUSTER_RADIUS: f64 = 0.032;
/// Minimum depth points for a valid clustered object.
const MIN_CLUSTER_POINTS: usize = 40;

/// Exclusion radii around robot links (standard self-filtering from joint
/// encoders — never uses object ground truth). The wrist mount block is wider
/// than the finger links so it gets a slightly larger sphere.
const HAND_CLEARANCE: f64 = 0.055;
const MOUNT_CLEARANCE: f64 = 0.110;

/// Coarse object estimate derived purely from a single depth image.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DepthEstimate {
    /// Estimated object center `(x, y, z)` in world meters.
    pub center: [f64; 3],
    /// Estimated outer radius in meters.
    pub radius: f64,
    /// Estimated height above the table (`z = 0`), in meters.
    pub height: f64,
    /// Number of visible object depth points used for the fit.
    pub points: usize,
}

/// Renders one depth frame from `camera_name` and unprojects all visible object
/// points inside the workspace into 3D world coordinates.
pub fn object_point_cloud(hand: &mut Hand, camera_name: &str) -> Vec<[f64; 3]> {
    point_cloud_in_box(hand, camera_name, WORKSPACE_X, WORKSPACE_Y)
}

fn point_cloud_in_box(
    hand: &mut Hand,
    camera_name: &str,
    x_bounds: [f64; 2],
    y_bounds: [f64; 2],
) -> Vec<[f64; 3]> {
    let model = hand.data().model();
    let cam_id = model
        .name_to_id(MjtObjBase::mjOBJ_CAMERA, camera_name)
        .unwrap_or_else(|| panic!("scene has no camera named '{camera_name}'"));

    let mut renderer = MjRenderer::builder()
        .width(WIDTH)
        .height(HEIGHT)
        .num_visual_internal_geom(800)
        .rgb(false)
        .depth(true)
        .camera(MjvCamera::new_fixed(cam_id))
        .build(model)
        .expect("could not initialize offscreen depth renderer");

    renderer.sync_data(hand.data_mut()).unwrap();
    renderer.render().unwrap();

    // Read camera pose and projection parameters directly from MuJoCo.
    let data = hand.data();
    let model = data.model();
    let cam_pos = data.cam_xpos()[cam_id];
    let cam_mat = data.cam_xmat()[cam_id]; // 3x3 row-major: cols are +right, +up, -forward
    let hand_links = hand_link_positions(data);
    let fovy_rad = model.cam_fovy()[cam_id].to_radians();
    let fy = 0.5 * f64::from(HEIGHT) / (0.5 * fovy_rad).tan();
    let fx = fy;
    let cx = 0.5 * f64::from(WIDTH);
    let cy = 0.5 * f64::from(HEIGHT);

    // `mujoco-rs` already converts the OpenGL depth buffer into metric distance
    // in meters along the camera's forward (-z) viewing axis.
    let depth_buf = renderer.depth_flat().expect("depth buffer missing");
    let mut points = Vec::new();

    for row in 0..HEIGHT as usize {
        for col in 0..WIDTH as usize {
            let dist = f64::from(depth_buf[row * WIDTH as usize + col]);
            // Skip background / sky pixels far beyond the kitchen counter.
            if dist <= 0.0 || dist > 2.5 {
                continue;
            }

            // Pixel -> camera frame (+x right, +y up, -z forward).
            let x_cam = (col as f64 + 0.5 - cx) * dist / fx;
            let y_cam = (cy - (row as f64 + 0.5)) * dist / fy;
            let z_cam = -dist;

            // Camera frame -> world frame via cam_xmat.
            let world = [
                cam_pos[0] + cam_mat[0] * x_cam + cam_mat[1] * y_cam + cam_mat[2] * z_cam,
                cam_pos[1] + cam_mat[3] * x_cam + cam_mat[4] * y_cam + cam_mat[5] * z_cam,
                cam_pos[2] + cam_mat[6] * x_cam + cam_mat[7] * y_cam + cam_mat[8] * z_cam,
            ];

            if in_box(world, x_bounds, y_bounds) && !near_hand(world, &hand_links) {
                points.push(world);
            }
        }
    }
    points
}

/// Estimates an object's coarse cylinder `(center, radius, height)` purely from
/// a single depth camera view. Returns `None` if fewer than 20 points are seen.
pub fn estimate_object(hand: &mut Hand, camera_name: &str) -> Option<DepthEstimate> {
    let cam_id = hand
        .data()
        .model()
        .name_to_id(MjtObjBase::mjOBJ_CAMERA, camera_name)
        .unwrap_or_else(|| panic!("scene has no camera named '{camera_name}'"));
    let cam_pos = hand.data().cam_xpos()[cam_id];
    let points = object_point_cloud(hand, camera_name);
    fit_cylinder(&points, cam_pos)
}

/// Segments multiple distinct objects on the cluttered counter purely from one
/// depth frame (XY connected-components clustering -> [`fit_cylinder`] per cluster).
///
/// Returned estimates are sorted nearest-to-wrist first (`center[0] + center[1]`),
/// so picking in order avoids sweeping the wrist through unpicked neighbors.
pub fn segment_objects(hand: &mut Hand, camera_name: &str) -> Vec<DepthEstimate> {
    let cam_id = hand
        .data()
        .model()
        .name_to_id(MjtObjBase::mjOBJ_CAMERA, camera_name)
        .unwrap_or_else(|| panic!("scene has no camera named '{camera_name}'"));
    let cam_pos = hand.data().cam_xpos()[cam_id];
    let points = point_cloud_in_box(hand, camera_name, CLUTTER_X, CLUTTER_Y);

    let r2 = CLUSTER_RADIUS * CLUSTER_RADIUS;
    let mut visited = vec![false; points.len()];
    let mut estimates = Vec::new();
    let mut queue = Vec::new();
    let mut cluster = Vec::new();

    for seed in 0..points.len() {
        if visited[seed] {
            continue;
        }
        visited[seed] = true;
        queue.clear();
        cluster.clear();
        queue.push(seed);
        let mut head = 0;
        while head < queue.len() {
            let i = queue[head];
            head += 1;
            let p = points[i];
            cluster.push(p);
            for (j, &q) in points.iter().enumerate() {
                if !visited[j] {
                    let dx = p[0] - q[0];
                    let dy = p[1] - q[1];
                    if dx * dx + dy * dy <= r2 {
                        visited[j] = true;
                        queue.push(j);
                    }
                }
            }
        }
        if cluster.len() >= MIN_CLUSTER_POINTS
            && let Some(est) = fit_cylinder(&cluster, cam_pos)
        {
            estimates.push(est);
        }
    }

    estimates.sort_by(|a, b| (a.center[0] + a.center[1]).total_cmp(&(b.center[0] + b.center[1])));
    estimates
}

/// Fits a vertical upright cylinder resting on the table (`z = 0`) to a partial
/// single-view 3D point cloud.
///
/// A single camera only sees the front half of a cylinder, so we measure the
/// unoccluded width perpendicular to the viewing ray (`diameter = 2 * radius`),
/// find the closest visible front surface along the ray, and place the center
/// one radius behind that front surface.
pub fn fit_cylinder(points: &[[f64; 3]], cam_pos: [f64; 3]) -> Option<DepthEstimate> {
    if points.len() < 20 {
        return None;
    }

    let n = points.len() as f64;
    let mean_x = points.iter().map(|p| p[0]).sum::<f64>() / n;
    let mean_y = points.iter().map(|p| p[1]).sum::<f64>() / n;

    // Horizontal unit vector from camera toward the visible point cluster,
    // plus its perpendicular (across the camera view).
    let dx = mean_x - cam_pos[0];
    let dy = mean_y - cam_pos[1];
    let norm = (dx * dx + dy * dy).sqrt().max(1e-6);
    let dir = [dx / norm, dy / norm];
    let perp = [-dir[1], dir[0]];

    let mut along_vals = Vec::with_capacity(points.len());
    let mut perp_vals = Vec::with_capacity(points.len());
    let mut z_vals = Vec::with_capacity(points.len());
    for p in points {
        let rx = p[0] - cam_pos[0];
        let ry = p[1] - cam_pos[1];
        along_vals.push(rx * dir[0] + ry * dir[1]);
        perp_vals.push(rx * perp[0] + ry * perp[1]);
        z_vals.push(p[2]);
    }

    // Use 2nd / 98th percentiles so stray depth-boundary pixels never skew the fit.
    let min_along = percentile(&mut along_vals, 0.02);
    let min_perp = percentile(&mut perp_vals, 0.02);
    let max_perp = percentile(&mut perp_vals, 0.98);
    let height = percentile(&mut z_vals, 0.98);

    let radius = 0.5 * (max_perp - min_perp);
    let mid_perp = 0.5 * (min_perp + max_perp);
    let center_along = min_along + radius;
    let center = [
        cam_pos[0] + center_along * dir[0] + mid_perp * perp[0],
        cam_pos[1] + center_along * dir[1] + mid_perp * perp[1],
        0.5 * height,
    ];

    Some(DepthEstimate {
        center,
        radius,
        height,
        points: points.len(),
    })
}

/// Builds a fast, honest "dream world": same kitchen counter and hand, but the
/// object is ONLY the coarse cylinder from [`DepthEstimate`] (never the real
/// scanned mesh), with hypothesized `mass` (kg) and sliding `friction`.
pub fn dream_world(estimate: DepthEstimate, mass: f64, friction: f64) -> Hand {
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

    let half_h = 0.5 * estimate.height;
    let world = spec.world_body_mut();
    let body = world.add_body();
    body.set_name("object").unwrap();
    *body.pos_mut() = [estimate.center[0], estimate.center[1], half_h + 0.001];
    let joint = body.add_free_joint();
    joint.set_name("object").unwrap();

    let geom = body.add_geom();
    geom.set_name("object").unwrap();
    geom.set_type(MjtGeomBase::mjGEOM_CYLINDER);
    *geom.size_mut() = [estimate.radius, half_h, 0.0];
    geom.set_mass(mass);
    geom.set_condim(6);
    // Priority 1 ensures the hypothesized object friction actually overrides
    // the hand's default 0.8 friction in MuJoCo contact pairs.
    geom.set_priority(1);
    *geom.friction_mut() = [friction, 0.02, 0.002];
    *geom.rgba_mut() = [0.25, 0.62, 0.86, 0.85];

    Hand::from_model(
        spec.compile()
            .expect("could not compile the dream-world scene"),
    )
}

fn percentile(vals: &mut [f64], q: f64) -> f64 {
    vals.sort_by(f64::total_cmp);
    let idx = ((vals.len() - 1) as f64 * q).round() as usize;
    vals[idx]
}

fn in_box(p: [f64; 3], x_bounds: [f64; 2], y_bounds: [f64; 2]) -> bool {
    (x_bounds[0]..=x_bounds[1]).contains(&p[0])
        && (y_bounds[0]..=y_bounds[1]).contains(&p[1])
        && (WORKSPACE_Z[0]..=WORKSPACE_Z[1]).contains(&p[2])
}

/// Positions and clearance radii of the robot's own hand links (known from joint encoders).
fn hand_link_positions(data: &MjData<Box<MjModel>>) -> Vec<([f64; 3], f64)> {
    let model = data.model();
    let nbody = model.ffi().nbody as usize;
    let mut links = Vec::new();
    for id in 1..nbody {
        let Some(name) = model.id_to_name(MjtObjBase::mjOBJ_BODY, id) else {
            continue;
        };
        if name == "tetheria_mount" {
            links.push((data.xpos()[id], MOUNT_CLEARANCE));
        } else if name == "palm" || name.starts_with("right_") {
            links.push((data.xpos()[id], HAND_CLEARANCE));
        }
    }
    links
}

fn near_hand(p: [f64; 3], links: &[([f64; 3], f64)]) -> bool {
    links.iter().any(|&(l, r)| {
        let (dx, dy, dz) = (p[0] - l[0], p[1] - l[1], p[2] - l[2]);
        dx * dx + dy * dy + dz * dz < r * r
    })
}
