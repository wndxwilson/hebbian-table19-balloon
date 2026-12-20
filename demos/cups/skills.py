"""Cup skills: what the arm can do. Each one states what must hold before and after it runs."""
import asyncio

import numpy as np

from so101.ik import ROLL0, ArmIK
from so101.robot import MotionFailed

from . import layout as L

OPEN = 0.80             # jaw angle that straddles a standing cup. The jaws are slow, so no wider than needed
LET_GO = 0.72           # enough to lift the jaws off a cup just placed
SIDE = 0.007            # gap left beside the fixed finger while entering or leaving
HELD = (0.35, 0.70)     # jaw angle range that means a cup is between the fingers
PITCHES = np.radians([60, 55, 50, 45, 40, 35, 30])
LYING_R = 0.0295        # cup radius at the middle, where a fallen cup is gripped


class Skills:
    def __init__(self, robot, model, speed=2.2):
        self.robot, self.ik, self.speed = robot, ArmIK(model), speed
        self.held_pitch = None      # set while a cup is in the jaws
        self.known = {}             # poses worked out before: a crowded table asks for the same ones again and again
        self.tuck = self.solve([L.PAN_X + .15, 0, .24], np.radians(30))

    # -- geometry ------------------------------------------------------------------------
    def solve(self, p, pitch, gap=0.0, roll=0.0, radius=L.GRASP_R):
        return self.ik.solve(np.array(p, float), pitch, roll, radius + gap)

    def column(self, xyz, pitch, lifts=(.10, .085, .07, .055, .04, .03)):
        """Joints for gripping a cup whose rim centre is xyz, and for hovering as high as reach allows."""
        if pitch is None:
            return None
        key = (*np.round(np.asarray(xyz, float) * 2000).astype(int).tolist(), round(float(pitch), 4), lifts)   # to 0.5 mm
        if key not in self.known:
            if len(self.known) > 5000:
                self.known.clear()
            self.known[key] = self._column(np.round(np.asarray(xyz, float), 4), pitch, lifts)
        return self.known[key]

    def _column(self, xyz, pitch, lifts):
        p = np.array(xyz, float) + [0, 0, L.GRASP_H]
        down = self.solve(p, pitch, SIDE)
        grip = self.solve(p, pitch)
        if down is None or grip is None:
            return None
        for lift in lifts:
            up = self.solve(p + [0, 0, lift], pitch, SIDE)
            mid = self.solve(p + [0, 0, lift / 2], pitch, SIDE)
            if up is not None and mid is not None:
                return dict(up=up, mid=mid, down=down, grip=grip, lift=lift, clear=self.clear(xyz, pitch))
        return None

    def clear(self, xyz, pitch):
        """A pose over a pyramid slot high enough to swing sideways past the other cups. Leaning the hand
        back buys the extra height, and a cup doesn't mind being tilted in the air. [] away from the pyramid."""
        if abs(xyz[1]) > .05:
            return []
        p = np.array(xyz, float)
        for rim in (max(p[2] + .10, .185), max(p[2] + .085, .175), p[2] + .07):
            for lean in np.radians([0, 10, 20, 30, 40]):
                q = self.solve([p[0], p[1], rim + L.GRASP_H], pitch - lean, SIDE)
                if q is not None:
                    return [q]
        return []

    def plan(self, source, target):
        """Steepest pitch that works at both ends, because a held cup cannot change pitch.

        Steep keeps the hand off neighbouring cups; a good hover height comes first.
        """
        low = None
        for pitch in PITCHES:
            a, b = self.column(source, pitch), self.column(target, pitch)
            if a and b and a["lift"] >= .085:
                if b["lift"] >= .055:
                    return pitch, a, b
                low = low or (pitch, a, b)
        return low

    def around(self, goal):
        """Poses to pass when going from one side of the table to the other: pull the hand in, turn, reach out
        again. Straight across would go through the pyramid."""
        here = self.robot.q
        if here[0] * goal[0] > 0 or min(abs(here[0]), abs(goal[0])) < np.radians(35):
            return []
        return [self.tucked(here[0]), self.tucked(goal[0])]

    def tucked(self, pan):
        """Hand pulled in close and held higher than two layers of cups."""
        return np.array([pan, *self.tuck[1:]])

    # -- skills --------------------------------------------------------------------------
    async def home(self):
        await self.robot.move(self.tucked(self.robot.q[0]), speed=self.speed, purpose="tuck in")

    async def rise(self):
        """After any interruption: straight up, clear of every cup, before going anywhere else."""
        if self.held_pitch is None and await self.robot.opening() > .1:
            await self.open_jaws()      # let go first: the jaws may be closed on a cup that isn't lifted yet
        # fully closed jaws hold nothing, and in the folded rest pose there is no room to open them
        q = await self.robot.joints()
        p, _ = self.ik.fk(q, L.GRASP_R)
        for height in (.235, .20, .17):
            for lean in np.radians([0, 10, 20, 30, 40, 50]):
                if p[2] >= height:
                    return
                up = self.solve([p[0], p[1], height], q[1] + q[2] + q[3] - lean, 0, q[4] - ROLL0)
                if up is not None:
                    return await self.robot.move(up, speed=self.speed * .5, purpose="rise clear")

    async def open_jaws(self):
        """RUA holds jaws that met resistance and ignores a repeat of the same target, so vary it."""
        for wanted in (OPEN, OPEN + .05, OPEN - .05):
            if await self.robot.opening() > OPEN - .06:
                return
            await self.robot.gripper(wanted)
            if await self.robot.opening() < OPEN - .06:
                await self.robot.stop()     # makes RUA forget that the jaws met something
        if await self.robot.opening() < OPEN - .15:
            raise MotionFailed("the jaws will not open")

    async def hover(self, col):
        """Before: jaws empty. After: open jaws above the cup."""
        path = [*col["clear"], col["up"]]
        await self.robot.move(*self.around(path[0]), *path, speed=self.speed, purpose="hover over cup", jaws=OPEN)
        await self.open_jaws()

    async def grab(self, col, pitch):
        """Before: hovering. After: cup in the jaws and in the air, or False.

        Start this only when the cup can be taken away at once. Waiting around a cup lets the arm sag onto
        it, and a cup held in the air slides out of the gentle grip within seconds."""
        r = self.robot
        await r.move(col["mid"], col["down"], speed=self.speed * .7, purpose="reach down")
        sag = np.clip(col["down"] - await r.joints(), -.04, .04)     # the arm droops a few mm: push back by that much
        await r.move(col["grip"] + sag, speed=.8, purpose="touch cup", protected=True)
        await r.gripper(0.35)
        if not HELD[0] < await r.opening() < HELD[1]:
            await r.gripper(OPEN)
            await r.move(col["up"], speed=self.speed, purpose="back off")
            return False
        self.held_pitch = pitch
        await r.move(col["up"], *col["clear"], speed=self.speed * .7, purpose="lift cup", protected=True)
        return await self.holding()

    def aim(self, xyz):
        """Where to send the hand so the cup, which the jaws squeeze outward a little, ends up at xyz."""
        a = np.arctan2(xyz[1], xyz[0] - L.PAN_X)
        slip = L.SLIP_STACKED if xyz[2] > 0 else L.SLIP
        return np.array(xyz, float) - [slip * np.cos(a), slip * np.sin(a), 0]

    async def holding(self):
        held = HELD[0] < await self.robot.opening() < HELD[1]
        if not held:
            self.held_pitch = None
        return held

    def landing(self, xyz, pitch):
        """The joint poses for putting a cup held at this pitch down at xyz. Takes a moment to work out."""
        return self.column(self.aim(xyz), pitch) or self.column(xyz, pitch)

    async def put(self, xyz, on_down=lambda: None, col=None):
        """Before: holding a cup. After: cup standing with its rim centre at xyz, jaws open and clear."""
        r = self.robot
        col = col or await asyncio.to_thread(self.landing, xyz, self.held_pitch)
        over = col["clear"] or [col["up"]]
        await r.move(*self.around(over[0]), *over, speed=self.speed, purpose="carry cup")
        await r.move(*([] if col["clear"] else [col["up"]]), col["mid"], col["grip"],
                     speed=self.speed * .6, purpose="lower cup")
        on_down()
        await r.settle(col["grip"])
        await self.release(col)

    async def release(self, col):
        r = self.robot
        self.held_pitch = None
        await r.gripper(LET_GO)
        await r.move(col["down"], speed=.8, purpose="let go", protected=True)
        await r.move(col["mid"], *(col["clear"] or [col["up"]]), speed=self.speed, purpose="back away", protected=True)

    def lying_path(self, low, pitch, roll):
        """High enough to pass over standing cups, above the fallen cup, beside it, touching it."""
        up, down, grip = (self.solve(p, pitch, gap, roll, LYING_R)
                          for p, gap in ((low + [0, 0, .06], SIDE), (low, SIDE), (low, 0)))
        if up is None or down is None or grip is None:
            return None
        for lean in np.radians([0, 15, 30, 45]):
            high = self.solve([low[0], low[1], .19], pitch - lean, SIDE, roll, LYING_R)
            if high is not None:
                return [high, up, down, grip]
        return [up, up, down, grip]

    def stand_plan(self, x, y, heading, spots):
        """Grip a fallen cup from above, then swing the wrist level so it stands mouth-down on a spot.

        The hand's camera side becomes "up" once the wrist is level, so it must face the cup's base.
        Any lean of the hand at the grip is cancelled by the same pitch at the other end.
        """
        axis = np.array([np.cos(heading), np.sin(heading), 0])
        low = np.array([x, y, LYING_R - .003])
        lo, hi = self.ik.lo[4] - ROLL0, self.ik.hi[4] - ROLL0
        for pitch in np.radians([90, 84, 96, 78, 72, 66]):
            roll = (lo + hi) / 2
            for _ in range(4):
                q = self.solve(low, pitch, 0, roll, LYING_R)
                if q is None or roll > hi:
                    break
                _, R = self.ik.fk(q, LYING_R)
                # turning the wrist turns the hand's camera side about the jaw direction
                roll += np.arctan2(np.cross(R[:, 1], axis) @ R[:, 2], R[:, 1] @ axis)
                roll = lo + (roll - lo) % (2 * np.pi)
            else:
                path = self.lying_path(low, pitch, roll)
                if not path:
                    continue
                _, R = self.ik.fk(path[-1], LYING_R)
                lean = np.arctan2(R[:, 2] @ axis, R[:, 1] @ axis)
                for spot in spots:
                    target = self.stand_target(spot, lean)
                    if target:
                        return path, target
        return None

    def remove_plan(self, x, y, heading, spots):
        """Grip a fallen cup either way round, only to carry it out of the way."""
        low = np.array([x, y, LYING_R - .003])
        lo, hi = self.ik.lo[4] - ROLL0, self.ik.hi[4] - ROLL0
        for pitch in np.radians([90, 80, 70, 60, 50, 40, 30, 20]):
            # a flat hand needs more room above the table, and can hold the cup above its middle
            low[2] = LYING_R + (-.003 if pitch > 1.2 else .004 if pitch > .8 else .009)
            # jaws close across the cup: the hand's side axis must lie across its length
            for flip in (0, np.pi):
                roll = 0.0
                for _ in range(4):
                    q = self.solve(low, pitch, 0, roll, LYING_R)
                    if q is None:
                        break
                    _, R = self.ik.fk(q, LYING_R)
                    axis = np.array([np.cos(heading + flip), np.sin(heading + flip), 0])
                    roll += np.arctan2(np.cross(R[:, 1], axis) @ R[:, 2], R[:, 1] @ axis)
                    roll = (roll + np.pi) % (2 * np.pi) - np.pi
                    if not lo < roll < hi:
                        q = None
                        break
                if q is None:
                    continue
                path = self.lying_path(low, pitch, roll)
                if not path:
                    continue
                for spot in spots:
                    for p2 in (pitch, *np.radians([70, 60, 50, 40, 30])):
                        drop = self.solve([*spot, LYING_R + .02], p2, 0, roll, LYING_R)
                        above = self.solve([*spot, LYING_R + .09], p2, 0, roll, LYING_R)
                        if drop is not None and above is not None:
                            return path, dict(grip=drop, above=above)
        return None

    async def remove(self, plan):
        """Before: jaws empty, cup on its side. After: the cup lies away from the pyramid."""
        path, target = plan
        if not await self.pick_lying(path):
            return False
        r = self.robot
        await r.move(target["above"], target["grip"], speed=self.speed * .7, purpose="clear away cup")
        await r.gripper(OPEN)
        await r.move(target["above"], speed=self.speed * .7, purpose="back away", protected=True)
        return True

    def stand_target(self, spot, pitch):
        if not np.radians(-4) <= pitch <= np.radians(30):
            return None
        p = np.array([*spot, L.CUP_H / 2 + .002])
        q = [self.solve(p + [0, 0, h], pitch, 0, 0, LYING_R) for h in (0, .05, .09)]
        down = self.solve(p, pitch, SIDE, 0, LYING_R)
        if down is None or any(x is None for x in q):
            return None
        return dict(grip=q[0], mid=q[1], up=q[2], down=down, clear=[])

    async def stand(self, plan):
        """Before: jaws empty, cup on its side. After: the cup stands mouth-down on the spot."""
        r = self.robot
        path, target = plan
        if not await self.pick_lying(path):
            return False
        self.held_pitch = 0.0
        await r.move(target["up"], speed=self.speed, purpose="turn cup upright")
        if not await self.holding():
            return False
        await r.move(target["mid"], target["grip"], speed=self.speed * .4, purpose="stand cup")
        await self.release(target)
        return True

    async def pick_lying(self, path):
        """Before: jaws empty. After: the fallen cup is in the jaws and lifted, or False."""
        r = self.robot
        high, up, low, grip = path
        await self.open_jaws()
        await r.move(high, up, speed=self.speed, purpose="hover over fallen cup")
        await r.move(low, speed=self.speed * .6, purpose="reach down")
        await r.move(grip, speed=.4, purpose="touch cup", protected=True)
        await r.gripper(0.35)
        if not HELD[0] < await r.opening() < HELD[1]:
            await r.gripper(OPEN)
            await r.move(up, high, speed=self.speed, purpose="back off")
            return False
        await r.move(up, high, speed=self.speed * .6, purpose="lift cup", protected=True)
        return HELD[0] < await r.opening() < HELD[1]
