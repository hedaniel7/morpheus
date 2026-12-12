"""Load Seeed's reBot B601-RS 6-DOF arm URDF into Drake with torque-limited motors.

Drake's URDF parser needs `.obj` (not `.STL`) for collision meshes and does not
create actuators unless `<transmission>` tags are present. This module:
1. Strips the stock 2-jaw gripper so `link6` is a clean flange for the Aero Hand.
2. Converts the 7 arm link STLs once to `.obj` into a local cache via `trimesh`.
3. Keeps `joint2`/`joint3` lower limits at `0.0 rad` (at `-0.2 rad`, link2 hits link4).
4. Adds all 6 RoboStride joint actuators (`36 / 14 N·m`) directly in Drake.
"""

from __future__ import annotations

import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import trimesh
from pydrake.all import (
    CoulombFriction,
    FixedOffsetFrame,
    Frame,
    ModelInstanceIndex,
    MultibodyPlant,
    Parser,
    RigidTransform,
    RotationMatrix,
    SpatialInertia,
    Sphere,
    UnitInertia,
)

ARM_JOINTS = ("joint1", "joint2", "joint3", "joint4", "joint5", "joint6")
EFFORT_LIMITS_NM = np.array([36.0, 36.0, 36.0, 14.0, 14.0, 14.0], dtype=float)
# Shared link6 -> Aero Hand mount pose (matched with `arm-mujoco` python/morpheus/scene.py).
HAND_MOUNT_POS = np.array([-0.019, -0.002, 0.031], dtype=float)
HAND_MOUNT_ROT = RotationMatrix.MakeYRotation(-np.pi / 2.0)

_GRIPPER_LINKS = {"gripper_end", "gripper_left", "gripper_right"}
_GRIPPER_JOINTS = {"j_gripper_end", "gripper_joint1", "gripper_joint2"}


def repo_root() -> Path:
    """Returns the morpheus repository root (parent of `drake/`)."""
    return Path(__file__).resolve().parents[2]


def default_rebot_rs_dir() -> Path:
    """Default location of Seeed's RS assets (`.rebot/Rebot_Arm_description/RS`)."""
    return repo_root() / ".rebot" / "Rebot_Arm_description" / "RS"


def default_cache_dir() -> Path:
    """Gitignored cache for converted `.obj` meshes and the stripped 6-DOF URDF."""
    return Path(__file__).resolve().parents[1] / ".obj_cache"


def export_obj_with_normals(src_mesh: Path, obj_path: Path) -> None:
    """Converts an STL/OBJ mesh to OBJ with explicit vertex normals in pure NumPy (fast)."""
    if obj_path.exists() and obj_path.stat().st_mtime >= src_mesh.stat().st_mtime:
        return
    obj_path.parent.mkdir(parents=True, exist_ok=True)
    mesh = trimesh.load(src_mesh, force="mesh")
    verts = np.asarray(mesh.vertices, dtype=np.float64)
    faces = np.asarray(mesh.faces, dtype=np.int64)
    # Fast vectorized vertex normals (avoids slow trimesh fallback when scipy is absent).
    v0, v1, v2 = verts[faces[:, 0]], verts[faces[:, 1]], verts[faces[:, 2]]
    fn = np.cross(v1 - v0, v2 - v0)
    vn = np.zeros_like(verts)
    for k in range(3):
        np.add.at(vn, faces[:, k], fn)
    norms = np.linalg.norm(vn, axis=1, keepdims=True)
    vn = np.divide(vn, np.maximum(norms, 1e-12))

    lines = [f"v {x:.6g} {y:.6g} {z:.6g}\n" for x, y, z in verts]
    lines.extend(f"vn {x:.6g} {y:.6g} {z:.6g}\n" for x, y, z in vn)
    f1 = faces + 1
    lines.extend(f"f {a}//{a} {b}//{b} {c}//{c}\n" for a, b, c in f1)
    obj_path.write_text("".join(lines), encoding="utf-8")


def prepare_rebot_urdf(
    rebot_rs_dir: Path | None = None,
    cache_dir: Path | None = None,
) -> Path:
    """Creates (or reuses) a Drake-compatible 6-DOF reBot B601-RS URDF with `.obj` meshes."""
    rs_dir = Path(rebot_rs_dir) if rebot_rs_dir else default_rebot_rs_dir()
    cache = Path(cache_dir) if cache_dir else default_cache_dir()
    urdf_src = rs_dir / "urdf" / "ReBot_Arm_RS.urdf"
    if not urdf_src.is_file():
        raise FileNotFoundError(f"reBot RS URDF not found at {urdf_src}")

    tree = ET.parse(urdf_src)
    root = tree.getroot()

    # 1. Strip the stock 2-jaw gripper so link6 ends as a clean mounting flange.
    for elem in list(root):
        if elem.tag == "link" and elem.attrib.get("name") in _GRIPPER_LINKS:
            root.remove(elem)
        elif elem.tag == "joint" and elem.attrib.get("name") in _GRIPPER_JOINTS:
            root.remove(elem)

    # 2. Keep URDF joint2/joint3 lower limits at 0.0 rad (at -0.2 rad link2 hits link4)
    #    and add mild viscous damping matching rs_arm.xml (0.5 N·m·s/rad; 2.0 on J6).
    for joint in root.findall("joint"):
        name = joint.attrib.get("name")
        if name in ARM_JOINTS and joint.find("dynamics") is None:
            damp = "2.0" if name == "joint6" else "0.5"
            ET.SubElement(joint, "dynamics", damping=damp, friction="0.0")

    # 3. Convert every referenced STL mesh once into `cache/meshes/.../*.obj`.
    urdf_dir = urdf_src.parent
    out_urdf = cache / "rebot_b601_rs_6dof.urdf"
    cache.mkdir(parents=True, exist_ok=True)
    for mesh_el in root.findall(".//mesh"):
        rel = mesh_el.attrib.get("filename", "")
        if not rel.lower().endswith(".stl"):
            continue
        stl_path = (urdf_dir / rel).resolve()
        subpath = stl_path.relative_to(rs_dir / "meshes")
        obj_path = (cache / "meshes" / subpath).with_suffix(".obj")
        export_obj_with_normals(stl_path, obj_path)
        mesh_el.set("filename", str(obj_path))

    tree.write(out_urdf, encoding="utf-8", xml_declaration=True)
    return out_urdf


def add_rebot_arm(
    plant: MultibodyPlant,
    rebot_rs_dir: Path | None = None,
    cache_dir: Path | None = None,
    base_pose: RigidTransform | None = None,
    payload_kg: float = 0.0,
) -> tuple[ModelInstanceIndex, Frame]:
    """Adds the 6-DOF reBot B601-RS arm + 6 torque-limited actuators to `plant`.

    If `payload_kg > 0`, attaches a compact rigid payload (e.g. 0.389 kg Aero Hand
    stand-in) 6 cm ahead of the `link6` flange for realistic gravity/torque tests.
    Returns `(arm_model_instance, flange_frame)`.
    """
    urdf_path = prepare_rebot_urdf(rebot_rs_dir, cache_dir)
    parser = Parser(plant)
    (arm_model,) = parser.AddModels(str(urdf_path))

    pose = base_pose if base_pose is not None else RigidTransform()
    plant.WeldFrames(
        plant.world_frame(),
        plant.GetFrameByName("base_link", arm_model),
        pose,
    )

    # Drake requires explicit actuators when URDF omits <transmission> tags.
    for joint_name, effort in zip(ARM_JOINTS, EFFORT_LIMITS_NM):
        joint = plant.GetJointByName(joint_name, arm_model)
        plant.AddJointActuator(f"{joint_name}_motor", joint, effort_limit=float(effort))

    flange_frame = plant.AddFrame(
        FixedOffsetFrame(
            "ee_flange",
            plant.GetFrameByName("link6", arm_model),
            RigidTransform(HAND_MOUNT_ROT, HAND_MOUNT_POS),
        )
    )

    if payload_kg > 0.0:
        inertia = SpatialInertia(
            mass=payload_kg,
            p_PScm_E=np.zeros(3),
            G_SP_E=UnitInertia.SolidSphere(0.045),
        )
        hand_body = plant.AddRigidBody("aero_hand_payload", arm_model, inertia)
        plant.WeldFrames(
            flange_frame,
            hand_body.body_frame(),
            RigidTransform([0.05, 0.0, 0.0]),
        )
        if plant.geometry_source_is_registered():
            plant.RegisterVisualGeometry(
                hand_body,
                RigidTransform(),
                Sphere(0.032),
                "aero_hand_payload_vis",
                np.array([0.18, 0.56, 0.88, 0.9]),
            )
            plant.RegisterCollisionGeometry(
                hand_body,
                RigidTransform(),
                Sphere(0.032),
                "aero_hand_payload_col",
                CoulombFriction(0.8, 0.6),
            )

    return arm_model, flange_frame


def compare_urdf_and_mjcf(rebot_rs_dir: Path | None = None) -> dict:
    """Cross-checks link masses, joint limits, and torque limits across URDF and MJCF."""
    rs_dir = Path(rebot_rs_dir) if rebot_rs_dir else default_rebot_rs_dir()
    urdf_root = ET.parse(rs_dir / "urdf" / "ReBot_Arm_RS.urdf").getroot()
    mjcf_root = ET.parse(rs_dir / "mjcf" / "rs_arm.xml").getroot()

    urdf_masses = {
        link.attrib["name"]: float(link.find("inertial/mass").attrib["value"])
        for link in urdf_root.findall("link")
        if link.attrib["name"] not in _GRIPPER_LINKS
    }
    mjcf_masses = {
        body.attrib["name"]: float(body.find("inertial").attrib["mass"])
        for body in mjcf_root.findall(".//body")
        if body.attrib["name"] in urdf_masses
    }

    urdf_limits = {}
    for j in urdf_root.findall("joint"):
        name = j.attrib["name"]
        if name in ARM_JOINTS:
            lim = j.find("limit")
            urdf_limits[name] = (
                float(lim.attrib["lower"]),
                float(lim.attrib["upper"]),
                float(lim.attrib["effort"]),
            )

    mjcf_efforts = {}
    for mot in mjcf_root.findall(".//actuator/motor"):
        jname = mot.attrib["joint"]
        if jname in ARM_JOINTS:
            lo, hi = (float(x) for x in mot.attrib["ctrlrange"].split())
            mjcf_efforts[jname] = max(abs(lo), abs(hi))

    mjcf_limits = {}
    for j in mjcf_root.findall(".//body/joint"):
        name = j.attrib.get("name")
        if name in ARM_JOINTS:
            lo, hi = (float(x) for x in j.attrib["range"].split())
            mjcf_limits[name] = (lo, hi, mjcf_efforts[name])

    return {
        "urdf_masses": urdf_masses,
        "mjcf_masses": mjcf_masses,
        "urdf_limits": urdf_limits,
        "mjcf_limits": mjcf_limits,
    }
