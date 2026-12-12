"""Mount the 5-finger Aero Hand Open on `reBot B601-RS` in Drake with tendon-torque control.

Drake ignores MuJoCo `<tendon>` tags, so we replace the cables with physical
joint torques `tau = r * T` (lever arms measured from MuJoCo at half closure),
return springs on PIP, `pip == dip` coupling, and an active opposing thumb.
"""

from __future__ import annotations

import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
from pydrake.all import (
    AddRigidHydroelasticProperties,
    BasicVector,
    Frame,
    LeafSystem,
    ModelInstanceIndex,
    MultibodyPlant,
    Parser,
    ProximityProperties,
    RigidTransform,
    RoleAssign,
    SceneGraph,
)

from .rebot_arm import default_cache_dir, export_obj_with_normals, repo_root

FINGERS = ("index", "middle", "ring", "pinky")
# Measured in MuJoCo at half closure (m/rad for MCP, PIP, DIP).
FINGER_LEVER_M = (0.0143, 0.0076, 0.0083)
PIP_RETURN_SPRING_NM = -0.10
# Kept mild so explicit applied_generalized_force stays well inside dt=2 ms stability
# (joint damping in right_hand.xml is integrated implicitly by Drake's SAP solver).
PIP_DIP_COUPLING = 0.08

THUMB_JOINTS = (
    "right_thumb_cmc_abd",
    "right_thumb_cmc_flex",
    "right_thumb_mcp",
    "right_thumb_ip",
)
SPOOL_JOINTS = (
    "index_spool",
    "middle_spool",
    "ring_spool",
    "pinky_spool",
    "thumb_flex_spool",
    "thumb_tendon_spool",
)
# Feetech SCS0009 stall torque (0.59 N·m).
THUMB_MAX_TORQUE_NM = 0.59


def prepare_aero_hand_xml(cache_dir: Path | None = None) -> Path:
    """Prepares a Drake-loadable `right_hand.xml` with `.obj` meshes (with normals)."""
    cache = (Path(cache_dir) if cache_dir else default_cache_dir()) / "aero_hand"
    model_dir = repo_root() / "simulation" / "model"
    assets_dir = model_dir / "assets"
    meshes_dir = cache / "meshes"
    meshes_dir.mkdir(parents=True, exist_ok=True)

    for stl in sorted(assets_dir.glob("*.STL")):
        export_obj_with_normals(stl, meshes_dir / f"{stl.stem}.obj")

    tree = ET.parse(model_dir / "right_hand.xml")
    root = tree.getroot()

    compiler = root.find("compiler")
    if compiler is not None:
        compiler.set("meshdir", f"{meshes_dir}/")

    for mesh in root.findall(".//mesh"):
        f = mesh.attrib.get("file", "")
        if f.endswith(".STL"):
            mesh.set("file", f[:-4] + ".obj")

    # Strip MuJoCo-only elements/attributes that Drake ignores so loading is warning-free.
    for tag in ("option", "tendon", "actuator", "sensor", "equality"):
        for elem in list(root.findall(tag)):
            root.remove(elem)
    for parent in root.iter():
        for child in list(parent):
            if child.tag in ("light", "site"):
                parent.remove(child)
        parent.attrib.pop("condim", None)
        parent.attrib.pop("frictionloss", None)
        if "friction" in parent.attrib:
            parent.set("friction", parent.attrib["friction"].split()[0])

    # Add <freejoint/> to tetheria_mount so Drake does NOT weld it to world;
    # add_aero_hand_to_flange() then welds it cleanly to link6's flange_frame.
    mount = root.find(".//body[@name='tetheria_mount']")
    if mount is None:
        raise RuntimeError("tetheria_mount body not found in right_hand.xml")
    if mount.find("freejoint") is None:
        ET.SubElement(mount, "freejoint", name="aero_hand_root")

    out_xml = cache / "right_hand.xml"
    tree.write(out_xml, encoding="utf-8", xml_declaration=True)
    return out_xml


def add_aero_hand_to_flange(
    plant: MultibodyPlant,
    flange_frame: Frame,
    cache_dir: Path | None = None,
) -> tuple[ModelInstanceIndex, Frame]:
    """Loads the 5-finger Aero Hand Open and welds `tetheria_mount` to `flange_frame`.

    Returns `(hand_model_instance, palm_frame)`.
    """
    hand_xml = prepare_aero_hand_xml(cache_dir)
    parser = Parser(plant)
    (hand_model,) = parser.AddModels(str(hand_xml))
    plant.WeldFrames(
        flange_frame,
        plant.GetFrameByName("tetheria_mount", hand_model),
        RigidTransform(),
    )
    palm_frame = plant.GetFrameByName("palm", hand_model)
    return hand_model, palm_frame


def lock_hand_spools(plant: MultibodyPlant, hand_model: ModelInstanceIndex, plant_ctx) -> None:
    """Locks the 6 unused cable-spool slide joints in `plant_ctx`."""
    for name in SPOOL_JOINTS:
        plant.GetJointByName(name, hand_model).Lock(plant_ctx)


def enable_rigid_hydroelastic_on_hand(
    plant: MultibodyPlant, sg: SceneGraph, hand_model: ModelInstanceIndex
) -> None:
    """Marks only the Aero Hand's compact box geoms as rigid hydroelastic (avoids slow
    hydroelastic meshing of the 7 high-poly arm STL links during `plant.Finalize()`)."""
    inspector = sg.model_inspector()
    source_id = plant.get_source_id()
    for body_idx in plant.GetBodyIndices(hand_model):
        body = plant.get_body(body_idx)
        for geom_id in plant.GetCollisionGeometriesForBody(body):
            old_props = inspector.GetProximityProperties(geom_id)
            props = ProximityProperties(old_props) if old_props is not None else ProximityProperties()
            AddRigidHydroelasticProperties(props)
            sg.AssignRole(source_id, geom_id, props, RoleAssign.kReplace)


class AeroHandTendonController(LeafSystem):
    """Applies tendon torques `tau = r * T` to all 4 fingers + active opposing thumb.

    Input ports:
    - `plant_state`: full MultibodyPlant state `[q, v]`.
    - `hand_cmd`: 3-vector `[finger_tension_N, thumb_abd_rad, thumb_tension_N]`.
      When `finger_tension_N == 0`, return springs + light opening PD keep the
      fingers cleanly open; positive tension wraps all 4 fingers around the object.
    """

    def __init__(self, plant: MultibodyPlant, hand_model: ModelInstanceIndex):
        super().__init__()
        self._nq = plant.num_positions()
        self._nv = plant.num_velocities()
        self._fingers = [
            [plant.GetJointByName(f"right_{f}_{j}", hand_model) for j in ("mcp_flex", "pip", "dip")]
            for f in FINGERS
        ]
        self._thumb = [plant.GetJointByName(name, hand_model) for name in THUMB_JOINTS]

        self._state_in = self.DeclareVectorInputPort("plant_state", plant.num_multibody_states())
        self._cmd_in = self.DeclareVectorInputPort("hand_cmd", 3)
        self.DeclareVectorOutputPort("tau_gen", self._nv, self._calc_tau)

    def _calc_tau(self, context, output: BasicVector) -> None:
        x = self._state_in.Eval(context)
        finger_t, thumb_abd_goal, thumb_t = self._cmd_in.Eval(context)
        finger_t = float(np.clip(finger_t, 0.0, 65.0))
        thumb_abd_goal = float(np.clip(thumb_abd_goal, 0.0, 1.70))
        thumb_t = float(np.clip(thumb_t, 0.0, 55.0))

        tau = np.zeros(self._nv)

        # 1. Four underactuated fingers: tendon pull + PIP return spring + mild PIP/DIP coupling.
        #    Velocity damping is handled implicitly by right_hand.xml's joint damping in SAP.
        for mcp, pip, dip in self._fingers:
            q_mcp = x[mcp.position_start()]
            q_pip = x[pip.position_start()]
            q_dip = x[dip.position_start()]

            coupling = PIP_DIP_COUPLING * (q_pip - q_dip)
            open_mcp = -0.18 * q_mcp if finger_t < 1.0 else 0.0
            tau[mcp.velocity_start()] += FINGER_LEVER_M[0] * finger_t + open_mcp
            tau[pip.velocity_start()] += FINGER_LEVER_M[1] * finger_t + PIP_RETURN_SPRING_NM - coupling
            tau[dip.velocity_start()] += FINGER_LEVER_M[2] * finger_t + coupling

        # 2. Active thumb: smooth abduction servo + flexion/MCP/IP tendon closure.
        abd, flex, t_mcp, t_ip = self._thumb
        q_abd = x[abd.position_start()]
        tau_abd = np.clip(0.45 * (thumb_abd_goal - q_abd), -THUMB_MAX_TORQUE_NM, THUMB_MAX_TORQUE_NM)
        tau[abd.velocity_start()] += tau_abd

        q_flex = x[flex.position_start()]
        q_tmcp = x[t_mcp.position_start()]
        q_tip = x[t_ip.position_start()]

        if thumb_t < 1.0:
            tau[flex.velocity_start()] += np.clip(-0.18 * q_flex, -0.3, 0.3)
            tau[t_mcp.velocity_start()] += np.clip(-0.18 * q_tmcp, -0.3, 0.3)
            tau[t_ip.velocity_start()] += np.clip(-0.18 * q_tip, -0.3, 0.3)
        else:
            tau[flex.velocity_start()] += np.clip(0.011 * thumb_t, -THUMB_MAX_TORQUE_NM, THUMB_MAX_TORQUE_NM)
            tau[t_mcp.velocity_start()] += np.clip(0.009 * thumb_t, -THUMB_MAX_TORQUE_NM, THUMB_MAX_TORQUE_NM)
            tau[t_ip.velocity_start()] += np.clip(0.008 * thumb_t, -THUMB_MAX_TORQUE_NM, THUMB_MAX_TORQUE_NM)

        output.SetFromVector(tau)
