"""The simulated table: cups, cameras and the judge's finger. sim/run.py loads this by the demo's name.

It needs four things from a demo: CAMERAS, film_camera(arms), environment(arms) and Scene.
"""
import numpy as np

from so101 import camera

from . import layout as L

CAMERAS = L.CAMERAS


def film_camera(arms):
    return "hero" if len(arms) == 1 else "pair"


def ring(r, z, n):
    t = np.linspace(0, 2 * np.pi, n, endpoint=False)
    return np.column_stack([r * np.cos(t), r * np.sin(t), np.full(n, z)])


def shell(n=32, t=0.0012):
    """A hollow cup, for looks only: a knocked-over cup shows its open mouth."""
    R, r, H = L.RIM_D / 2, L.BASE_D / 2, L.CUP_H
    v = np.vstack([ring(R, 0, n), ring(r, H, n), ring(R - t, 0, n), ring(r - t, H - t, n),
                   [[0, 0, H], [0, 0, H - t]]])
    f = []
    for i in range(n):
        j = (i + 1) % n
        f += [[i, j, n + j], [i, n + j, n + i], [2*n + i, 3*n + j, 2*n + j], [2*n + i, 3*n + i, 3*n + j],
              [i, 2*n + j, j], [i, 2*n + i, 2*n + j], [n + i, n + j, 4*n], [3*n + j, 3*n + i, 4*n + 1]]
    return v, np.array(f)


def nums(a):
    return " ".join(f"{x:.6g}" for x in np.ravel(a))


def environment(arms=("arm",)):
    hull = np.vstack([ring(L.RIM_D / 2, 0, 24), ring(L.BASE_D / 2, L.CUP_H, 24)])
    v, f = shell()
    I = L.CUP_MASS
    cups = "".join(f"""
    <body name="cup{i}" pos="{x} {y} 0.001"><freejoint name="cup{i}"/>
      <inertial pos="0 0 .045" mass="{I}" diaginertia="{I*1.1e-3} {I*1.1e-3} {I*.85e-3}"/>
      <geom type="mesh" mesh="cup_hull" group="3" condim="4" friction=".8 .003 .0005"/>
      <geom type="mesh" mesh="cup_shell" class="look" rgba=".86 .13 .12 1"/>
      <geom type="cylinder" size="{L.STICKER_R} .0003" pos="0 0 {L.CUP_H + .0004}" class="look" rgba=".05 .25 .95 1"/>
    </body>""" for i, (x, y) in enumerate(L.supply(arms)))
    cams = "".join(
        f'<camera name="{n}" pos="{nums(c[0])}" xyaxes="{nums(camera.axes(c)[0])} {nums(camera.axes(c)[1])}" fovy="{c[3]}"/>'
        for n, c in L.CAMERAS.items())
    return f"""<mujoco model="cups">
  <visual><global offwidth="1920" offheight="1080"/><quality shadowsize="4096"/>
    <headlight ambient=".38 .38 .40" diffuse=".28 .28 .28" specular="0 0 0"/></visual>
  <default><default class="look"><geom group="2" contype="0" conaffinity="0" mass="0"/></default></default>
  <asset>
    <texture type="skybox" builtin="gradient" rgb1=".16 .19 .25" rgb2=".04 .05 .07" width="256" height="1536"/>
    <mesh name="cup_hull" vertex="{nums(hull)}"/>
    <mesh name="cup_shell" vertex="{nums(v)}" face="{nums(f)}" inertia="shell"/>
  </asset>
  <worldbody>
    <light pos="-.2 -.9 1.5" dir=".35 .6 -1" diffuse=".65 .63 .6"/>
    <light pos="1.1 .4 1.4" dir="-.5 -.3 -1" diffuse=".2 .22 .28" castshadow="false"/>
    <geom name="table" type="box" size=".60 .46 .02" pos=".30 0 -.02" rgba=".80 .79 .76 1" friction=".6 .005 .0001"/>
    <geom type="plane" size="5 5 .1" pos="0 0 -.5" rgba=".11 .12 .15 1"/>
    {cams}{cups}
    <body name="judge" mocap="true" pos="0 -1.5 .5">
      <geom type="capsule" fromto="0 0 0 0 -.16 .03" size=".010" rgba=".93 .72 .58 1"/></body>
  </worldbody>
</mujoco>"""


class Judge:
    """Flicks a chosen point with a finger: waits beside it, then swipes through."""
    def __init__(self):
        self.t, self.path = 0.0, None

    def flick(self, target, direction):
        d = np.array([*direction, 0.0]) / np.linalg.norm(direction)
        self.path = (np.array(target) - .13 * d, np.array(target) + .10 * d)
        self.t = 0.0

    def step(self, dt):
        if self.path is None:
            return None
        self.t += dt
        a, b = self.path
        away = a + [0, -.5, .35]
        t = self.t
        if t < .7:
            p = away + (a - away) * t / .7
        elif t < 1.0:
            p = a + (b - a) * (t - .7) / .3
        elif t < 1.8:
            p = b + (away - b) * (t - 1.0) / .8
        else:
            p, self.path = np.array([0, -1.5, .5]), None
        return p


class Scene:
    """The cups while the simulator runs. `control` answers sim/link.py."""
    def __init__(self, model, data, arms):
        self.data, self.start, self.judge = data, data.qpos.copy(), Judge()
        names = [f"cup{i}" for i in range(len(L.supply(arms)))]
        self.cups = [model.body(n).id for n in names]
        self.joints = [int(model.joint(n).qposadr[0]) for n in names]
        self.speeds = [int(model.joint(n).dofadr[0]) for n in names]

    def step(self, dt):
        finger = self.judge.step(dt)
        if finger is not None:
            self.data.mocap_pos[0] = finger

    def truth(self):
        return [{"pos": self.data.xpos[b].round(4).tolist(), "up": round(float(self.data.xmat[b][8]), 3),
                 "lean": np.degrees(self.data.xmat[b][[2, 5]]).round(1).tolist()} for b in self.cups]

    def control(self, cmd):
        if cmd["do"] == "flick":
            self.judge.flick(cmd["target"], cmd.get("direction", [0, 1]))
        elif cmd["do"] == "tidy":       # a person lifts away cups lying in the pyramid's area and hands them back standing
            spots = [np.array([*p, 0]) for p in cmd["spots"]]
            for b, q, v in zip(self.cups, self.joints, self.speeds):
                x, y, z = self.data.xpos[b]
                if self.data.xmat[b][8] < .9 and spots:
                    self.data.qpos[q:q + 7] = [*spots.pop(0), 1, 0, 0, 0]
                    self.data.qvel[v:v + 6] = 0
        elif cmd["do"] == "reset":
            rng = np.random.default_rng(cmd.get("seed", 0))
            for q, v in zip(self.joints, self.speeds):
                self.data.qpos[q:q + 7] = self.start[q:q + 7]
                self.data.qpos[q:q + 2] += rng.uniform(-1, 1, 2) * cmd.get("jitter", 0)
                self.data.qvel[v:v + 6] = 0
            if "lying" in cmd:      # one fallen cup: which, x, y, heading of its base
                i, x, y, heading = cmd["lying"]
                a, b = np.pi / 2 + .137, heading
                q = self.joints[i]
                self.data.qpos[q:q + 3] = [x - .04 * np.cos(b), y - .04 * np.sin(b), .0345]
                self.data.qpos[q + 3:q + 7] = [np.cos(b / 2) * np.cos(a / 2), -np.sin(b / 2) * np.sin(a / 2),
                                          np.cos(b / 2) * np.sin(a / 2), np.sin(b / 2) * np.cos(a / 2)]
            # start with a part-built pyramid, so one step can be tested alone
            for i, xyz in cmd.get("built", []):
                q = self.joints[i]
                self.data.qpos[q:q + 3] = xyz
                self.data.qpos[q + 3:q + 7] = [1, 0, 0, 0]
        return {"cups": self.truth(), "time": self.data.time, "judge": self.judge.path is not None}
