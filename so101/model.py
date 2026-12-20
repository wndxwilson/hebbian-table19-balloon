"""The SO-101 model RUA uses, with its soft gripper and wrist camera."""
from pathlib import Path

import mujoco

ROOT = Path(__file__).resolve().parent.parent


def arm_model(boxes=()):
    """The arm alone, or with fixed boxes around it, each (name, centre, half sizes), to check for bumps."""
    found = sorted((ROOT / "third_party/rua/.cache/so101-mujoco-model").glob(
        "*/setup/assets/robot/so101/robot-soft-gripper-camera.xml"))
    if not found:
        raise SystemExit("Arm model missing. Run: pixi run build-rua")
    spec = mujoco.MjSpec.from_file(str(found[0]))
    for name, pos, size in boxes:
        spec.worldbody.add_geom(name=name, type=mujoco.mjtGeom.mjGEOM_BOX, pos=pos, size=size)
    return spec.compile()
