"""Aero Hand closes four fingers on a soft ball in Drake.

Drake drops MuJoCo's tendons, so each finger's cable is replaced by joint
torques tau = r * T: constant lever arms r (measured in MuJoCo at half
closure) times a constant cable tension T. The return spring becomes a
constant opening torque on the PIP joint, and the pip == dip coupling a
stiff spring between the two joints. Thumb and spools are locked.

    python drake/grasp_ball.py        # then open the Meshcat URL it prints
"""

import re
import sys
from pathlib import Path

import numpy as np
import trimesh
from pydrake.geometry import (AddCompliantHydroelasticProperties, AddContactMaterial,
                              ProximityProperties, SceneGraphConfig, Sphere, StartMeshcat)
from pydrake.math import RigidTransform
from pydrake.multibody.parsing import Parser
from pydrake.multibody.plant import (AddMultibodyPlant, CoulombFriction,
                                     MultibodyPlantConfig)
from pydrake.multibody.tree import SpatialInertia, UnitInertia
from pydrake.systems.analysis import Simulator
from pydrake.systems.framework import DiagramBuilder, LeafSystem
from pydrake.visualization import AddDefaultVisualization

MODEL = Path(__file__).resolve().parent.parent / "simulation/model"
CACHE = Path(__file__).resolve().parent / ".cache"

FINGERS = ["index", "middle", "ring", "pinky"]
LEVER = [0.0143, 0.0076, 0.0083]  # m/rad for mcp, pip, dip (MuJoCo, half closed)
PIP_SPRING = -0.18                # N·m, return spring, opens the PIP joint
COUPLING = 2.0                    # N·m/rad, keeps dip close to pip
COUPLING_DAMPING = 0.02           # N·m·s/rad, so the coupling does not oscillate
TENSION = 45.0                    # N, roughly current limit 700

BALL_RADIUS = 0.03
BALL_MODULUS = 1e5                # Pa, soft foam
GRAVITY = [-3.355, 0.0, -9.219]   # into the palm, as in scene_grasp.xml
PALM_NORMAL = np.array([0.341934, 0.0, 0.939724])
PALM_CENTRE = np.array([0.0868, 0.01, -0.0363])


def hand_with_obj_meshes():
    """Drake's MuJoCo parser reads only .obj meshes. Converts the STL files once."""
    CACHE.mkdir(exist_ok=True)
    for stl in (MODEL / "assets").glob("*.STL"):
        obj = CACHE / (stl.stem + ".obj")
        if not obj.exists():
            trimesh.load(stl).export(obj)
    xml = (MODEL / "right_hand.xml").read_text()
    xml = xml.replace('meshdir="assets/"', f'meshdir="{CACHE}/"')
    xml = re.sub(r'\.STL"', '.obj"', xml)
    path = CACHE / "right_hand.xml"
    path.write_text(xml)
    return path


class Tendons(LeafSystem):
    """Joint torques that stand in for the cables, springs and coupling."""

    def __init__(self, plant):
        super().__init__()
        self.nq = plant.num_positions()
        self.nv = plant.num_velocities()
        self.joints = [[plant.GetJointByName(f"right_{f}_{j}")
                        for j in ("mcp_flex", "pip", "dip")] for f in FINGERS]
        self.state = self.DeclareVectorInputPort("state", plant.num_multibody_states())
        self.DeclareVectorOutputPort("tau", self.nv, self.calc)

    def calc(self, context, output):
        x = self.state.Eval(context)
        tension = TENSION * min(context.get_time() / 0.3, 1.0)  # ramp up over 0.3 s
        tau = np.zeros(self.nv)
        for mcp, pip, dip in self.joints:
            # The state is [positions, velocities].
            error = x[pip.position_start()] - x[dip.position_start()]
            rate = (x[self.nq + pip.velocity_start()] - x[self.nq + dip.velocity_start()])
            coupling = COUPLING * error + COUPLING_DAMPING * rate
            tau[mcp.velocity_start()] += LEVER[0] * tension
            tau[pip.velocity_start()] += LEVER[1] * tension + PIP_SPRING - coupling
            tau[dip.velocity_start()] += LEVER[2] * tension + coupling
        output.SetFromVector(tau)


def main():
    builder = DiagramBuilder()
    plant, scene_graph = AddMultibodyPlant(
        MultibodyPlantConfig(time_step=0.001, contact_model="hydroelastic_with_fallback"),
        builder)
    # Every hand geometry is rigid for hydroelastic contact; only the ball is soft.
    config = SceneGraphConfig()
    config.default_proximity_properties.compliance_type = "rigid"
    scene_graph.set_config(config)

    Parser(plant).AddModels(str(hand_with_obj_meshes()))

    ball = plant.AddRigidBody("ball", plant.AddModelInstance("ball"), SpatialInertia(
        0.05, np.zeros(3), UnitInertia.SolidSphere(BALL_RADIUS)))
    soft = ProximityProperties()
    AddCompliantHydroelasticProperties(BALL_RADIUS / 5, BALL_MODULUS, soft)
    AddContactMaterial(dissipation=5.0, friction=CoulombFriction(1.0, 1.0), properties=soft)
    plant.RegisterCollisionGeometry(ball, RigidTransform(), Sphere(BALL_RADIUS), "ball", soft)
    plant.RegisterVisualGeometry(ball, RigidTransform(), Sphere(BALL_RADIUS), "ball",
                                 [0.9, 0.5, 0.1, 1.0])

    plant.mutable_gravity_field().set_gravity_vector(GRAVITY)
    plant.Finalize()

    tendons = builder.AddSystem(Tendons(plant))
    builder.Connect(plant.get_state_output_port(), tendons.get_input_port())
    builder.Connect(tendons.get_output_port(), plant.get_applied_generalized_force_input_port())

    meshcat = StartMeshcat()
    AddDefaultVisualization(builder, meshcat)
    diagram = builder.Build()

    simulator = Simulator(diagram)
    context = plant.GetMyMutableContextFromRoot(simulator.get_mutable_context())
    for joint in ("right_thumb_cmc_abd", "right_thumb_cmc_flex", "right_thumb_mcp",
                  "right_thumb_ip", "index_spool", "middle_spool", "ring_spool",
                  "pinky_spool", "thumb_flex_spool", "thumb_tendon_spool"):
        plant.GetJointByName(joint).Lock(context)
    # Ball 3 mm above the palm, 20 mm toward the fingers (Object::ball() in scene.rs).
    along = np.array([PALM_NORMAL[2], 0.0, -PALM_NORMAL[0]])
    start = PALM_CENTRE + 0.02 * along + (BALL_RADIUS + 0.003) * PALM_NORMAL
    plant.SetFreeBodyPose(context, ball, RigidTransform(start))

    meshcat.StartRecording()
    for t in [0.5, 1.0, 2.0, 3.0, 4.0, 5.0]:
        simulator.AdvanceTo(t)
        angles = [np.degrees(plant.GetJointByName(f"right_{f}_mcp_flex").get_angle(context))
                  for f in FINGERS]
        moved = np.linalg.norm(plant.EvalBodyPoseInWorld(context, ball).translation() - start)
        print(f"t {t:.1f} s  mcp angles {np.round(angles)} deg  ball moved {moved * 1e3:.1f} mm")
    meshcat.StopRecording()
    meshcat.PublishRecording()

    results = plant.get_contact_results_output_port().Eval(context)
    for i in range(results.num_hydroelastic_contacts()):
        info = results.hydroelastic_contact_info(i)
        surface = info.contact_surface()
        names = [scene_graph.model_inspector().GetName(g)
                 for g in (surface.id_M(), surface.id_N())]
        force = np.linalg.norm(info.F_Ac_W().translational())
        print(f"  contact {names[0]} / {names[1]}: {force:.1f} N, area {surface.total_area() * 1e6:.0f} mm²")

    if "--no-wait" not in sys.argv:
        input(f"Replay in Meshcat: {meshcat.web_url()}  (Enter to quit) ")


if __name__ == "__main__":
    main()
