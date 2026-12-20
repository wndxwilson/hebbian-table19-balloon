"""The SO-101 model RUA uses, with its soft gripper and wrist camera."""
from pathlib import Path

import mujoco

ROOT = Path(__file__).resolve().parent.parent


def arm_spec():
    found = sorted((ROOT / "third_party/rua/.cache/so101-mujoco-model").glob(
        "*/setup/assets/robot/so101/robot-soft-gripper-camera.xml"))
    if not found:
        raise SystemExit("Arm model missing. Run: pixi run build-rua")
    return mujoco.MjSpec.from_file(str(found[0]))


def arm_model(boxes=()):
    """The arm alone, or with fixed boxes around it, each (name, centre, half sizes), to check for bumps."""
    spec = arm_spec()
    for name, pos, size in boxes:
        spec.worldbody.add_geom(name=name, type=mujoco.mjtGeom.mjGEOM_BOX, pos=pos, size=size)
    return spec.compile()


def pose_points(degrees):
    """Read-only MuJoCo link centres for a recorded five-joint pose, in metres."""
    import numpy as np
    if (not isinstance(degrees, list) or len(degrees) != 5 or
            any(type(x) not in (int, float) or not np.isfinite(x) or abs(x) > 360 for x in degrees)):
        raise ValueError("Preview needs five joint angles.")
    model = arm_model()
    data = mujoco.MjData(model)
    for name, angle in zip(("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"), degrees):
        data.qpos[model.joint(name).qposadr[0]] = np.radians(angle)
    mujoco.mj_kinematics(model, data)
    names = ("base_link", "shoulder_link", "upper_arm_link", "lower_arm_link",
             "wrist_link", "gripper_link", "gripper_frame_link")
    return [data.xpos[model.body(name).id].tolist() for name in names]
