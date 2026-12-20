"""One table for both runs. Only the simulator stages the gripper fault."""
import mujoco
import numpy as np

from so101 import camera
from so101.robot import ARMS

from . import layout as L
from .preview import Preview as CameraPreview


def world_camera(spec):
    eye, target, up, *lens = spec
    if L.ACTIVE_ARM == 2:
        up = (-up[0], -up[1], up[2])
    return (L.to_world(eye), L.to_world(target), up, *lens)


CAMERAS = {name: world_camera(spec) for name, spec in L.CAMERAS.items()}
CAMERA_PAIRS = {"planning": ("overhead", f"{ARMS[L.ARM_COUNT][L.ACTIVE_ARM - 1]}_wrist")}


def make_preview(model):
    return CameraPreview(model, CAMERA_PAIRS["planning"][1])


def film_camera(arms):
    return "side"


def nums(a):
    return " ".join(f"{x:.6g}" for x in np.ravel(a))


def environment(arms=("arm",)):
    half, g, t = L.SIZE / 2, L.GOAL_SIZE / 2, .002
    edges = "".join(f'<geom type="box" contype="0" conaffinity="0" rgba=".05 .55 .30 1" pos="{nums(L.to_world(p))}" size="{nums(s)}"/>'
                    for p, s in [((L.GOAL[0] + i * g, L.GOAL[1], 0), (t, g + t, .0006)) for i in (-1, 1)]
                    + [((L.GOAL[0], L.GOAL[1] + i * g, 0), (g + t, t, .0006)) for i in (-1, 1)])
    turn = L.facing(*L.BLOCK) / 2
    cams = "".join(
        f'<camera name="{n}" pos="{nums(c[0])}" xyaxes="{nums(camera.axes(c)[0])} {nums(camera.axes(c)[1])}" fovy="{c[3]}"/>'
        for n, c in CAMERAS.items())
    return f"""<mujoco model="wall">
  <visual><global offwidth="1920" offheight="1080"/><quality shadowsize="4096"/>
    <headlight ambient=".38 .38 .40" diffuse=".28 .28 .28" specular="0 0 0"/></visual>
  <asset><texture type="skybox" builtin="gradient" rgb1=".16 .19 .25" rgb2=".04 .05 .07" width="256" height="1536"/></asset>
  <worldbody>
    <light pos="-.2 -.9 1.5" dir=".35 .6 -1" diffuse=".65 .63 .6"/>
    <light pos="1.1 .4 1.4" dir="-.5 -.3 -1" diffuse=".2 .22 .28" castshadow="false"/>
    <geom name="table" type="box" size="{nums(L.TABLE_HALF)}" pos="{nums(L.TABLE_CENTRE)}" rgba=".80 .79 .76 1" friction=".6 .005 .0001"/>
    <geom type="plane" size="5 5 .1" pos="0 0 -.5" rgba=".11 .12 .15 1"/>
    <geom name="wall" type="box" pos="{nums(L.to_world((*L.WALL, L.WALL_HEIGHT / 2)))}" rgba=".04 .04 .05 1"
          size="{L.WALL_LENGTH / 2} {L.WALL_THICK / 2} {L.WALL_HEIGHT / 2}"/>
    {edges}{cams}
    <body name="block" pos="{nums(L.to_world((*L.BLOCK, half)))}" quat="{nums([np.cos(turn), 0, 0, np.sin(turn)])}"><freejoint name="block"/>
      <geom name="block" type="box" size="{half} {half} {half}" mass="{L.MASS}" condim="4" friction=".8 .003 .0005" rgba=".85 .12 .10 1"/>
    </body>
  </worldbody>
</mujoco>"""


class Scene:
    """Set up the arm and report the block position and wall contact for scoring."""
    def __init__(self, model, data, arms):
        # Set the simulator's initial pose and matching servo targets before RUA connects.
        for arm in arms:
            for joint, angle in L.START_JOINTS.items():
                name = f"{arm}_{joint}"
                low, high = model.joint(name).range
                if not low <= angle <= high:
                    raise ValueError(f"{L.CONFIG}: {joint} outside the joint limits")
                data.joint(name).qpos[0] = angle
                data.actuator(name).ctrl[0] = angle
        self.arms = arms
        mujoco.mj_forward(model, data)
        self.model, self.data = model, data
        self.body, self.wall = model.body("block").id, model.geom("wall").id
        self.bumps = 0.0        # seconds that something has touched the wall

    def step(self, dt):
        d = self.data
        if any(self.wall in (d.contact[i].geom1, d.contact[i].geom2) and d.contact[i].dist < 0 for i in range(d.ncon)):
            self.bumps += dt

    def control(self, cmd):
        if cmd["do"] == "jam":
            motor = L.FAULT_MOTOR
            name = f"{self.arms[L.FAULT_ARM - 1]}_{motor}"
            angle = L.CLOSED if motor == "gripper" else L.START_JOINTS[motor]
            self.model.actuator(name).forcerange[:] = 0
            self.model.joint(name).range[:] = angle
            self.data.joint(name).qpos[0] = angle
            self.data.joint(name).qvel[0] = 0
            self.data.actuator(name).ctrl[0] = angle
        position = L.to_world(self.data.xpos[self.body])
        return {"time": self.data.time, "wall": self.bumps,
                "block": [round(float(x), 4) for x in position]}
