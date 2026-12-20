"""The simulated table: one block, a wall, a goal, and a way to break a motor. sim/run.py loads this by the demo's name."""
import mujoco
import numpy as np

from so101 import camera

from . import layout as L

CAMERAS = L.CAMERAS


def film_camera(arms):
    return "side"


def nums(a):
    return " ".join(f"{x:.6g}" for x in np.ravel(a))


def environment(arms=("arm",)):
    half, g, t = L.SIZE / 2, L.GOAL_SIZE / 2, .002
    edges = "".join(f'<geom type="box" contype="0" conaffinity="0" rgba=".05 .55 .30 1" pos="{nums(p)}" size="{nums(s)}"/>'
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
    <geom name="table" type="box" size=".60 .46 .02" pos=".30 0 -.02" rgba=".57 .59 .63 1" friction=".6 .005 .0001"/>
    <geom type="plane" size="5 5 .1" pos="0 0 -.5" rgba=".11 .12 .15 1"/>
    <geom name="wall" type="box" pos="{L.WALL_X} 0 {L.WALL_HEIGHT / 2}" rgba=".04 .04 .05 1"
          size="{L.WALL_LENGTH / 2} {L.WALL_THICK / 2} {L.WALL_HEIGHT / 2}"/>
    {edges}{cams}
    <body name="block" pos="{nums([*L.BLOCK, half])}" quat="{nums([np.cos(turn), 0, 0, np.sin(turn)])}"><freejoint name="block"/>
      <geom name="block" type="box" size="{half} {half} {half}" mass="{L.MASS}" condim="4" friction=".8 .003 .0005" rgba="1 .82 .025 1"/>
    </body>
  </worldbody>
</mujoco>"""


class Scene:
    """The block while the simulator runs. `control` answers sim/link.py: where things really are, and staged trouble.
    The demo is never told that a motor broke."""
    def __init__(self, model, data, arms):
        # The stock yellow arm otherwise appears in the same colour mask as the block.
        shells = (model.geom_type == mujoco.mjtGeom.mjGEOM_MESH) & (model.geom_rgba[:, 0] > .9)
        model.geom_rgba[shells, :3] = (1, .34, .065)
        # Set the simulator's initial pose and matching servo targets before RUA connects.
        for joint, angle in L.START_JOINTS.items():
            name = f"{arms[0]}_{joint}"
            data.joint(name).qpos[0] = angle
            data.actuator(name).ctrl[0] = angle
        mujoco.mj_forward(model, data)
        self.model, self.data = model, data
        self.body, self.wall = model.body("block").id, model.geom("wall").id
        self.joints = [model.joint(f"{arms[0]}_{name}").qposadr[0] for name in L.VIEWER_JOINTS]
        self.bumps = 0.0        # seconds that something has touched the wall

    def viewer_frame(self):
        """Measured radians and block transform for the spectator, in the same timestep."""
        d = self.data
        return dict(t=round(d.time, 5), joints=d.qpos[self.joints].round(6).tolist(),
                    position=d.xpos[self.body].round(6).tolist(), quat=d.xquat[self.body].round(6).tolist())

    def step(self, dt):
        d = self.data
        if any(self.wall in (d.contact[i].geom1, d.contact[i].geom2) and d.contact[i].dist < 0 for i in range(d.ncon)):
            self.bumps += dt

    def control(self, cmd):
        if cmd["do"] == "break":        # the motor has no force any more and its joint swings freely
            name = next(n for n in (self.model.actuator(i).name for i in range(self.model.nu)) if n.endswith(cmd.get("motor", "gripper")))
            self.model.actuator(name).forcerange[:] = 0
            self.model.dof_frictionloss[self.model.joint(name).dofadr[0]] = .002
        turn = self.data.xmat[self.body]
        return {"time": self.data.time, "wall": self.bumps,
                "block": [*self.data.xpos[self.body].round(4).tolist(), round(float(np.arctan2(turn[3], turn[0])), 4)]}
