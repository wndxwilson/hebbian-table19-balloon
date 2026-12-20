"""The simulated table with 18 blocks. sim/run.py loads this by the demo's name."""
import numpy as np

from so101 import camera

from . import layout as L

CAMERAS = L.CAMERAS


def film_camera(arms):
    return "hero" if len(arms) == 1 else "pair"


def nums(a):
    return " ".join(f"{x:.6g}" for x in np.ravel(a))


def environment(arms=("arm",)):
    half = L.SIZE / 2
    blocks = "".join(f"""
    <body name="{name}" pos="{nums(at[:3])}" quat="{nums([np.cos(at[3] / 2), 0, 0, np.sin(at[3] / 2)])}"><freejoint name="{name}"/>
      <geom type="box" size="{half} {half} {half}" mass="{L.MASS}" condim="4" friction=".8 .003 .0005"
            rgba="{L.COLOURS[name.rstrip('0123456789')]} 1"/>
    </body>""" for name, at in zip(L.NAMES, L.starts(arms)))
    cams = "".join(
        f'<camera name="{n}" pos="{nums(c[0])}" xyaxes="{nums(camera.axes(c)[0])} {nums(camera.axes(c)[1])}" fovy="{c[3]}"/>'
        for n, c in CAMERAS.items())
    return f"""<mujoco model="blocks">
  <visual><global offwidth="1920" offheight="1080"/><quality shadowsize="4096"/>
    <headlight ambient=".38 .38 .40" diffuse=".28 .28 .28" specular="0 0 0"/></visual>
  <asset><texture type="skybox" builtin="gradient" rgb1=".16 .19 .25" rgb2=".04 .05 .07" width="256" height="1536"/></asset>
  <worldbody>
    <light pos="-.2 -.9 1.5" dir=".35 .6 -1" diffuse=".65 .63 .6"/>
    <light pos="1.1 .4 1.4" dir="-.5 -.3 -1" diffuse=".2 .22 .28" castshadow="false"/>
    <geom name="table" type="box" size=".60 .46 .02" pos=".30 0 -.02" rgba=".80 .79 .76 1" friction=".6 .005 .0001"/>
    <geom type="plane" size="5 5 .1" pos="0 0 -.5" rgba=".11 .12 .15 1"/>
    {cams}{blocks}
  </worldbody>
</mujoco>"""


class Scene:
    """The blocks while the simulator runs. `control` answers sim/link.py."""
    def __init__(self, model, data, arms):
        self.data, self.start = data, data.qpos.copy()
        self.blocks = {n: model.body(n).id for n in L.NAMES}
        self.joints = [(int(model.joint(n).qposadr[0]), int(model.joint(n).dofadr[0])) for n in L.NAMES]

    def step(self, dt):
        pass

    def control(self, cmd):
        if cmd["do"] == "reset":
            for q, v in self.joints:
                self.data.qpos[q:q + 7] = self.start[q:q + 7]
                self.data.qvel[v:v + 6] = 0
        return {"time": self.data.time, "blocks": {n: self.where(b) for n, b in self.blocks.items()}}

    def where(self, body):
        """x, y, z and heading"""
        turn = self.data.xmat[body]
        return [*self.data.xpos[body].round(4).tolist(), round(float(np.arctan2(turn[3], turn[0])), 4)]
