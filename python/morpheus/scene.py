"""Builds the MuJoCo world: reBot B601-RS arm with the Aero Hand Open, a table and a mug."""

from pathlib import Path

import mujoco

ROOT = Path(__file__).resolve().parents[2]
ARM_XML = ROOT / ".rebot/Rebot_Arm_description/RS/mjcf/rs_arm.xml"
HAND_XML = ROOT / "simulation/model/right_hand.xml"

# Where the hand sits on the arm's last link (link6 frame). link6's face is
# 9 mm out along its z axis. The hand's fingers point along its mount's +x, so
# we turn the mount -90° about y to point them along link6's z. The offsets put
# the back plate of the hand's mount flat and centred on that face (measured
# from the meshes); the real adapter plate is still to be designed.
FLANGE_POS = [-0.019, -0.002, 0.031]
FLANGE_QUAT = [0.7071068, 0.0, -0.7071068, 0.0]

POWER_GRASP = [0.15, 0.015, -0.01]

TABLE_TOP = 0.0
MUG_POS = [0.45, 0.0, 0.05]  # centre of a 10 cm tall mug on the table
MUG_RADIUS = 0.04
MUG_MASS = 0.3

# Objects to grasp. The body is always called "mug", whichever it is.
# Scanned ones come from scripts/setup-objects.sh: (folder, mass kg, friction).
OBJECTS_DIR = ROOT / ".objects"
SCANNED = {
    "mug": ("Room_Essentials_Mug_White_Yellow", 0.35, 0.7),
    "ramekin": ("BIA_Porcelain_Ramekin_With_Glazed_Rim_35_45_oz_cup", 0.18, 0.55),
}
OBJECTS = ["cylinder", *SCANNED]


def build(obj: str = "cylinder") -> mujoco.MjModel:
    if not ARM_XML.is_file():
        raise FileNotFoundError(f"{ARM_XML} missing: run scripts/setup-rebot.sh")

    arm = mujoco.MjSpec.from_file(str(ARM_XML))
    _remove_gripper(arm)

    # The hand needs the 1 ms implicit step its tendons were tuned for.
    arm.option.timestep = 0.001
    arm.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST

    hand = mujoco.MjSpec.from_file(str(HAND_XML))
    link6 = arm.body("link6")
    flange = link6.add_frame(pos=FLANGE_POS, quat=FLANGE_QUAT)
    mount = hand.body("tetheria_mount")
    # Where the centre of a ~8 cm mug sits in a power grasp: in front of the
    # palm (+z of the mount), over the finger roots (+x). Measured from where
    # the open and closed fingertips are.
    mount.add_site(name="power_grasp", pos=POWER_GRASP, group=4)
    flange.attach_body(mount, "hand/", "")

    _add_world(arm, obj)
    return arm.compile()


def _remove_gripper(arm: mujoco.MjSpec) -> None:
    """Deletes the stock gripper with its motor, couplings and contact rule."""
    for actuator in list(arm.actuators):
        if actuator.target == "joint7":
            arm.delete(actuator)
    for equality in list(arm.equalities):
        arm.delete(equality)
    for exclude in list(arm.excludes):
        arm.delete(exclude)
    arm.delete(arm.body("gripper_end"))
    # The base is fixed to the world, so MuJoCo's parent-child filter does not
    # apply to it; its collision mesh overlaps link1's by ~10 mm at rest.
    arm.add_exclude(bodyname1="base_link", bodyname2="link1")
    # The MJCF lets joints 2 and 3 go to -0.2 rad, but there link2 hits link4.
    # The URDF's 0.0 is the real stop.
    for joint in ("joint2", "joint3"):
        arm.joint(joint).range[0] = 0.0


def _add_world(spec: mujoco.MjSpec, obj: str) -> None:
    world = spec.worldbody
    spec.add_texture(name="grid", type=mujoco.mjtTexture.mjTEXTURE_2D,
                     builtin=mujoco.mjtBuiltin.mjBUILTIN_CHECKER,
                     rgb1=[0.85, 0.8, 0.75], rgb2=[0.75, 0.7, 0.65], width=300, height=300)
    spec.add_material(name="table", textures=["", "grid"], texrepeat=[8, 8])
    world.add_light(pos=[0.3, -0.3, 1.5], dir=[0, 0.2, -1], castshadow=True)
    world.add_geom(name="table", type=mujoco.mjtGeom.mjGEOM_BOX,
                   pos=[0.3, 0.0, TABLE_TOP - 0.02], size=[0.6, 0.6, 0.02], material="table")

    if obj == "cylinder":
        mug = world.add_body(name="mug", pos=MUG_POS)
        mug.add_freejoint(name="mug")
        mug.add_geom(name="mug", type=mujoco.mjtGeom.mjGEOM_CYLINDER,
                     size=[MUG_RADIUS, 0.05], mass=MUG_MASS, rgba=[0.9, 0.85, 0.3, 1],
                     friction=[0.5, 0.02, 0.002], priority=1, condim=6)
    else:
        _add_scanned(world, *SCANNED[obj])

    world.add_camera(name="overview", pos=[0.9, -0.7, 0.7], xyaxes=[0.62, 0.78, 0, -0.35, 0.28, 0.89])


def _add_scanned(world: mujoco.MjsBody, folder: str, mass: float, friction: float) -> None:
    """A 3D-scanned object standing on the table at the mug's x, y. Its origin is its bottom."""
    xml = OBJECTS_DIR / folder / "model.xml"
    if not xml.is_file():
        raise FileNotFoundError(f"{xml} missing: run scripts/setup-objects.sh")
    child = mujoco.MjSpec.from_file(str(xml))
    body = child.body("model")
    hulls = [g for g in body.geoms if g.group == 3]
    for geom in body.geoms:
        if geom.group == 3:  # convex hulls: what touches
            geom.priority, geom.condim = 1, 6
            geom.friction = [friction, 0.02, 0.002]
        else:  # the textured surface: what the camera sees, weightless
            geom.group, geom.density = 0, 0
    # Scale the density so the hulls weigh `mass` in total.
    volume = child.compile().body_mass[1] / 1000
    for geom in hulls:
        geom.density = mass / volume
    frame = world.add_frame(pos=[MUG_POS[0], MUG_POS[1], TABLE_TOP + 0.002])
    attached = frame.attach_body(body, "obj/", "")
    attached.name = "mug"
    attached.add_freejoint(name="mug")
