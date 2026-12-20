"""One arm's loop: fetch a cup, wait for a turn at the pyramid, place it, get out of the way, recover."""
import asyncio
import time

import numpy as np

from so101.robot import Interrupted, MotionFailed

from . import layout as L

ORDER = ["1F", "1C", "1N", "2F", "2N", "3C"]        # one arm: far to near, so it never reaches over its own work
PREFER = {                                          # two arms: each builds its own side, middle first
    "left": ["1C", "1N", "2N", "3C", "1F", "2F"],
    "right": ["1F", "2F", "3C", "1C", "1N", "2N"],
}
OUT = np.radians(46)        # a hand turned further than this from straight ahead is clear of the pyramid
FIRST_SIDE = {"left": -1, "right": 1}   # two arms fetch on opposite sides, so their paths never cross
HOLD = 4.0                  # seconds a cup stays put in the gentle grip; held longer, it is set down and picked again
PARK = np.radians(62)       # where it goes after placing: over its own supply


def near(a, b, d):
    return np.hypot(a[0] - b[0], a[1] - b[1]) < d


def at_pyramid(p):
    return abs(p[1]) < .17 and abs(p[0] - L.PYRAMID_X) < .17


class Worker:
    def __init__(self, site, robot, skills):
        self.site, self.robot, self.skills, self.name = site, robot, skills, robot.name
        self.claim = None           # the slot this arm is fetching or holding a cup for
        self.holding = False        # has a cup, or waits right above one
        self.held_source = None
        self.held_since = 0.0
        self.poised = None          # (pick-up pose, pitch) while waiting above a standing cup
        self.busy_at = None         # where the hand is working, so cups hidden under it aren't forgotten
        self.unreachable = []       # fallen cups this arm could not pick up where they lie
        self.handled = []           # recent tries at the same fallen cup
        self.avoid, self.tries = [], {}
        self.retired = False
        self.failures = 0           # in a row
        self.checking = None
        self.room = {}              # (slot, pitch) -> does a cup held at this pitch fit there
        self.doing = "idle"
        self.has_cups = True

    def log(self, text):
        self.site.log(text if len(self.site.workers) == 1 else f"{self.name}: {text}")

    def say(self, doing):
        if doing != self.doing:
            self.doing = doing
            self.site.publish()

    def mine(self, p):
        return L.to_arm(self.name, p)

    def cannot_reach(self, cup):
        return any(near(cup, c, .02) for c in self.unreachable)

    # -- taking turns ---------------------------------------------------------------------
    async def take_turn(self):
        """Wait until nobody else is at the pyramid. Only leave() gives the turn back."""
        while self.site.turn not in (None, self):
            await self.pause()
        self.site.turn = self

    async def pause(self):
        if self.robot.interrupt.is_set():
            raise Interrupted(self.robot.reason)
        await asyncio.sleep(.03)

    async def leave(self, slot=None):
        """Swing the hand out over the supply. As soon as the pyramid is in view, look, then hand over the turn."""
        site = self.site
        q = np.array(await self.robot.joints())
        side = np.array(self.robot.q)
        side[0] = -PARK * self.better_side()        # the base joint counts clockwise
        swing = asyncio.create_task(self.robot.move(
            *self.skills.around(side), side, speed=self.skills.speed, purpose="make room"))
        try:
            while (abs(q[0]) < OUT or q[0] * side[0] < 0) and not swing.done():
                await asyncio.sleep(.03)
                q = await self.robot.joints()
            if abs(q[0]) >= OUT and q[0] * side[0] > 0:    # otherwise it was interrupted: keep the turn until recovery has moved the hand out
                self.busy_at = None
                for _ in range(3):      # a cup that seems missing gets a second and third look
                    img, gone = await site.look(clear=True)
                    if not gone and (slot is None or slot in site.scene.filled):
                        break
                    await asyncio.sleep(.15)
                site.knocked(gone)
                site.turn, site.turn_ending = None, False
                if slot:
                    self.claim = None
                    site.checks.add(slot)
                    self.checking = asyncio.create_task(site.check(slot, img, self))
        finally:
            await asyncio.wait({swing})
        await swing

    def side_of(self, cup):
        return 1 if self.mine(cup)[1] > 0 else -1

    def wrong_side(self, cup):
        """The other arm fetches on that side."""
        return len(self.site.active) > 1 and cup[1] * FIRST_SIDE[self.name] < 0

    def better_side(self):
        """The side with the next cup to fetch. With two arms, each keeps to its own."""
        if len(self.site.active) > 1:
            return 1 if FIRST_SIDE[self.name] * np.cos(L.BASES[self.name][2]) > 0 else -1
        cups = [c for c in self.site.scene.loose if not at_pyramid(c) and self.mine(c)[0] < .25]
        here = -np.sign(self.robot.q[0]) or 1
        cups.sort(key=lambda c: self.side_of(c) != here)
        return self.side_of(cups[0]) if cups else here

    # -- the loop -------------------------------------------------------------------------
    async def run(self):
        self.failures = 0
        # folded at rest with closed jaws there is nothing to back out of
        hand, _ = self.skills.ik.fk(await self.robot.joints(), L.GRASP_R)
        recover = "start" if await self.robot.opening() < .1 and hand[0] < .17 else "home"
        while True:
            try:
                if self.site.stopped:
                    self.say("stopped")
                    await asyncio.sleep(.1)
                    continue
                self.robot.clear_interrupts()
                if recover:
                    await self.recover(recover)
                    recover = None
                result = await self.step()
                self.failures += result is False
                if result is True:
                    self.site.progress, self.site.waiting_for_person = time.monotonic(), False
            except Interrupted as why:
                recover = recover or "rise"
                self.log(f"interrupted: {why}")
            except MotionFailed as error:
                recover = "home"
                self.failures += 1
                self.log(f"motion refused: {str(error)[:90]}")
                if not await self.revive():
                    self.failures = 99
            if self.failures >= 6:
                return await self.retire("no longer responds" if self.failures >= 99 else "failed too often")

    async def revive(self):
        """After a fault, switch the arm back on if it lets us."""
        for _ in range(2):
            try:
                if await self.robot.ready():
                    return True
                await self.robot.enable()
            except Exception:
                await asyncio.sleep(.5)
        return False

    async def retire(self, why):
        self.retired, self.claim, self.holding = True, None, False
        self.say("out of action")
        others = [w.name for w in self.site.active]
        self.log(f"{why}; {' and '.join(others)} will finish alone" if others else why)
        if why == "failed too often":       # it still moves: let it clear out by itself
            try:
                self.robot.clear_interrupts()
                await self.skills.rise()
                side = np.array(self.robot.q)
                side[0] = -PARK * self.better_side()
                await self.robot.move(*self.skills.around(side), side, speed=self.skills.speed, purpose="make room")
            except (MotionFailed, Interrupted):
                pass
        if not others:
            return
        # An arm without power folds up or falls, maybe only after a while. Nobody builds next to it until it is out
        # of the way.
        while True:
            blocked = await self.in_the_way()
            if blocked and self.site.turn is None:
                self.site.turn = self
                self.site.ask(f"please turn the {self.name} arm aside, away from the pyramid")
            elif not blocked and self.site.turn is self:
                self.site.turn = None
                self.site.waiting_for_person = False
                self.site.progress = time.monotonic()
                self.site.log("thank you, carrying on")
            await asyncio.sleep(.3)

    async def in_the_way(self):
        try:
            hand, _ = self.skills.ik.fk(await self.robot.joints(), L.GRASP_R)
        except Exception:
            return False        # can't tell: carry on, the camera still checks every cup
        return at_pyramid(L.to_world(self.name, hand))

    async def recover(self, how):
        self.say("recovering")
        self.poised = None
        if how != "start":
            await self.skills.rise()
        self.holding = await self.skills.holding() if self.skills.held_pitch is not None else False
        if not self.holding:
            self.claim = None
        if self.site.turn is self:
            await self.leave()
        if how != "rise" and not self.holding:
            self.busy_at = None
            await self.skills.home()

    def choose(self):
        """The slot to fetch for: this arm's side first, and never a cup whose support nobody is bringing."""
        site, taken = self.site, self.site.claims(but=self)
        for slot in PREFER.get(self.name, ORDER) if len(site.active) > 1 else ORDER:
            while slot in site.goal and slot not in site.scene.filled and slot not in taken:
                missing = [s for s in L.SUPPORTS.get(slot, ()) if s not in site.scene.filled and s not in taken]
                if not missing:
                    return slot
                slot = missing[0]
        return None

    async def step(self):
        site = self.site
        if self.holding and not self.poised and not await self.skills.holding():
            self.holding, self.claim = False, None
            self.log("dropped the cup")
        if self.holding:
            return await self.deliver()

        _, gone = await site.look()
        site.knocked(gone)
        if site.too_messy():
            site.ask("please take the fallen cups away")
            site.mess = True
            self.say("waiting for a person")
            await self.pause()
            await asyncio.sleep(.2)
            return None
        if site.mess:
            site.mess = site.waiting_for_person = False
            site.progress = time.monotonic()
            site.log("thank you, carrying on")
        if site.surplus() or site.blocking():
            if site.turn is None:
                site.turn = self
                return await self.tidy()
        elif site.goal <= site.scene.filled:
            self.claim = None
            return await self.finish()
        slot = self.claim = self.choose()
        if slot is None:
            self.say("waiting")
            await self.pause()
            await asyncio.sleep(.1)
            return None
        for source in self.sources():
            plan = await asyncio.to_thread(self.skills.plan, (*self.mine(source), 0), self.mine(L.SLOTS[slot]))
            if plan:
                self.has_cups = True
                return await self.fetch(source, slot, plan)
        self.claim = None
        if self.avoid:
            self.avoid.clear()
            return False
        for cup in [f for f in site.scene.fallen if not at_pyramid(f) and not self.cannot_reach(f)]:
            await self.take_turn()      # no standing cup left: stand up one lying elsewhere
            if (done := await self.clear_fallen(cup)) is not None:
                await self.leave()
                return done
            site.turn = None
        self.has_cups = False
        if not any(w.has_cups or w.holding for w in site.active):
            site.ask("please give me a standing cup")
        self.say("no cups in reach")
        await self.pause()
        await asyncio.sleep(.3)
        return None

    def sources(self):
        """Standing cups, best first: one that stands crooked on a slot we need, then the nearest with a clear path."""
        here, site = self.robot.q[0], self.site
        cups = [c for c in site.scene.loose if not any(near(c, a, .02) for a in self.avoid)]
        cups = [c for c in cups if not any(w.holding is False and w is not self and w.busy_at is not None
                                           and near(c, w.busy_at, .03) for w in site.active)]
        cups = [c for c in cups if not any(near(c, f, .08) for f in site.scene.fallen)]
        crooked = lambda c: any(near(c, L.SLOTS[s], .075) for s in site.goal - site.scene.filled if L.SLOTS[s][2] == 0)

        def reached_over(c):
            """Another cup stands between the arm and this one."""
            d = np.array(self.mine(c)) - [L.PAN_X, 0]
            r = np.linalg.norm(d)
            for other in site.scene.loose:
                o = np.array(self.mine(other)) - [L.PAN_X, 0]
                along = o @ d / r
                if 0 < along < r - .03 and abs(d[0] * o[1] - d[1] * o[0]) / r < .075:
                    return True
            return False

        def turn(c):
            x, y = self.mine(c)
            return abs(-np.arctan2(y, x - L.PAN_X) - here)
        return sorted(cups, key=lambda c: (not crooked(c), self.wrong_side(c), reached_over(c), turn(c)))

    async def fetch(self, source, slot, plan):
        pitch, col, _ = plan
        shared = self.mine(source)[0] > .22 or self.wrong_side(source)      # where the other arm may be
        if shared:
            await self.take_turn()
        self.say(f"fetching a cup for {slot}")
        self.busy_at = self.held_source = source
        await self.skills.hover(col)
        if shared:
            got = await self.skills.grab(col, pitch)
        else:
            got, self.poised = True, (col, pitch)
        if got:
            self.holding, self.held_since = True, time.monotonic()
            self.site.scene.loose = [c for c in self.site.scene.loose if not near(c, source, .03)]
        if shared:
            await self.leave()
        return await self.deliver() if got else self.missed()

    def missed(self):
        source, self.claim = self.held_source, None
        self.tries[source] = self.tries.get(source, 0) + 1
        self.site.stats["retries"] += 1
        self.log("missed the cup")
        if self.tries[source] >= 2:
            self.avoid.append(source)
        return False

    def fits(self, slot):
        pitch = self.poised[1] if self.poised else self.skills.held_pitch
        key = slot, pitch
        if key not in self.room:
            self.room[key] = self.skills.column(self.mine(L.SLOTS[slot]), pitch) is not None
        return self.room[key]

    def use_for(self, soon=False):
        """The slot this held cup can go to now (or soon), None to keep waiting, or False if nobody will make room for it."""
        site, others = self.site, [w for w in self.site.active if w is not self]
        helper = any(not w.holding for w in others)
        if site.surplus():
            return None if helper else False
        blocking = site.blocking()
        if blocking:
            return None if not site.too_messy() and \
                any(not w.holding and not w.cannot_reach(f) for w in others for f in blocking) else False
        if self.claim and site.ready(self.claim, soon):
            return self.claim if self.fits(self.claim) else False
        taken = site.claims(but=self)
        for slot in ORDER:
            if site.ready(slot, soon) and slot not in site.checks and self.fits(slot):
                if slot not in taken:
                    return slot
        # waiting only makes sense while someone else is bringing what is missing underneath
        need, stack = set(), [self.claim] if self.claim in site.goal else []
        while stack:
            for s in L.SUPPORTS.get(stack.pop(), ()):
                if s not in site.scene.filled:
                    need.add(s)
                    stack.append(s)
        if not need or self.claim in site.scene.filled:
            return None if site.checks else False
        return None if all(s in taken or s in site.checks for s in need) else False

    async def deliver(self):
        """Holding a cup: wait for a turn, look once more, and place it where it is needed now."""
        site = self.site
        landing = None      # the placing poses, worked out while the cup is being picked up
        while True:
            slot = self.use_for(soon=self.poised is not None)
            if slot is False or not self.poised and time.monotonic() - self.held_since > HOLD:
                return await self.put_back()
            if slot and self.poised and (site.turn in (None, self) or site.turn_ending):
                site.turn = site.turn or self       # claim a free turn before picking up, so two arms never both do
                (col, pitch), self.poised = self.poised, None
                self.claim = slot
                self.say(f"picking up a cup for {slot}")
                landing = self.prepare(slot, pitch)
                if not await self.skills.grab(col, pitch):
                    if site.turn is self:
                        site.turn = None
                    self.holding = False
                    return self.missed()
                self.held_since = time.monotonic()
                site.scene.loose = [c for c in site.scene.loose if not near(c, self.held_source, .03)]
                continue
            if slot is None or site.turn not in (None, self):
                self.say("waiting for a turn" if slot else "waiting for the other arm")
                await self.pause()
                if site.turn is None and time.monotonic() - site.seen_at > .4:
                    _, gone = await site.look()
                    site.knocked(gone)
                continue
            site.turn = self
            self.claim = slot
            if time.monotonic() - site.seen_at > .4:
                _, gone = await site.look(clear=True)
                site.knocked(gone)
                if self.use_for() != slot:
                    site.turn = None
                    continue
            break
        self.say(f"placing {slot}")
        self.busy_at = None

        def cup_down():
            site.turn_ending = True
        target = site.target(slot)
        col = None
        if landing:
            planned, poses = landing
            if planned[2] == target[2] and near(planned, target, .002):
                col = await poses
        await self.skills.put(self.mine(target), cup_down, col)
        self.holding = False
        await self.leave(slot)
        return None         # the check decides whether this counts

    def prepare(self, slot, pitch):
        target = self.site.target(slot)
        return target, asyncio.create_task(asyncio.to_thread(self.skills.landing, self.mine(target), pitch))

    async def put_back(self):
        """Stand the held cup on a free supply spot of this arm."""
        site = self.site
        self.log("putting this cup down for now")
        self.say("putting a cup back")
        self.claim = None
        if self.poised:         # never picked up
            self.poised, self.holding = None, False
            return None
        others = [c for c in site.scene.loose if not near(c, self.held_source, .03)] + [f[:2] for f in site.scene.fallen]
        for spot in self.free_spots(others):
            if await asyncio.to_thread(self.skills.column, (*spot, 0), self.skills.held_pitch):
                world = L.to_world(self.name, spot)
                if spot[0] > .22 or self.wrong_side(world):
                    await self.take_turn()
                self.busy_at = self.held_source = world
                await self.skills.put((*spot, 0))
                self.holding = False
                if site.turn is self:
                    await self.leave()
                return None
        site.ask("please take this cup from me")
        await asyncio.sleep(.3)
        return None

    def free_spots(self, others):
        """Where a cup can stand in this arm's supply: where it came from, the usual spots, then anywhere between."""
        sides = [self.better_side(), -self.better_side()] if len(self.site.active) > 1 else [1, -1]
        ring = [(L.PAN_X + r * np.cos(a), side * r * np.sin(a)) for side in sides for r in (.30, .24)
                for a in np.radians(range(60, 111, 5))]
        spots = [s[:2] for s in L.RING] + ring
        if self.held_source:
            spots = [self.mine(self.held_source)] + spots
        spots = [s for s in spots if abs(s[1]) > .15 and
                 not any(near(L.to_world(self.name, s), c, .08) for c in others)]
        return sorted(spots, key=lambda s: self.wrong_side(L.to_world(self.name, s)))

    async def tidy(self):
        """This arm has the turn and empty jaws: take down a cup the goal doesn't want, or clear a fallen one."""
        site, done = self.site, None
        _, gone = await site.look(clear=True)
        site.knocked(gone)
        slot = site.surplus()
        if slot:
            spots = self.free_spots(site.scene.loose + [f[:2] for f in site.scene.fallen]) or L.STAND
            plan = await asyncio.to_thread(self.skills.plan, self.mine(L.SLOTS[slot]), (*spots[0][:2], 0))
            if plan:
                self.log(f"{slot} is not in the goal: taking it down")
                self.say(f"taking down {slot}")
                site.verified.discard(slot)
                pitch, col, _ = plan
                await self.skills.hover(col)
                if await self.skills.grab(col, pitch):
                    self.holding, self.held_source = True, L.SLOTS[slot][:2]
                    await self.leave()
                    return True
                done = False
        else:
            self.say("clearing a fallen cup")
            for cup in site.blocking():
                done = await self.clear_fallen(cup)
                if done is not None:
                    break
        if done is None:
            site.turn = None        # never moved
            await asyncio.sleep(.2)
        else:
            await self.leave()
        return done

    async def clear_fallen(self, cup):
        """None if this arm can't do it, so another cup, plan or arm can be tried."""
        site = self.site
        # reaching for a cup lying close to the pyramid would bring down more: leave that to a person
        touching = any(near(cup, L.SLOTS[s], .14) for s in site.scene.filled if L.SLOTS[s][2] == 0)
        self.handled = [c for c in self.handled if near(c, cup, .02)] + [cup[:2]]
        if touching or len(self.handled) > 1:
            self.unreachable.append(cup[:2])
        if self.cannot_reach(cup):
            return None
        others = site.scene.loose + [f[:2] for f in site.scene.fallen if f != cup]
        free = lambda spots: [s for s in spots if not any(near(L.to_world(self.name, s), c, .085) for c in others)]
        x, y = self.mine(cup[:2])
        heading = cup[2] - L.BASES[self.name][2]
        plan = await asyncio.to_thread(self.skills.stand_plan, x, y, heading, free(L.STAND))
        if plan:
            self.log("standing a fallen cup back up")
            done = await self.skills.stand(plan)
            site.stats["stood"] += bool(done)
            return bool(done)
        plan = await asyncio.to_thread(self.skills.remove_plan, x, y, heading, free(L.ASIDE))
        if plan:
            self.log("moving a fallen cup aside")
            done = await self.skills.remove(plan)
            site.stats["removed"] += bool(done)
            return bool(done)
        self.unreachable.append(cup[:2])
        return None

    async def finish(self):
        """Every slot looks full: make sure each cup has passed its own check, then say so."""
        site = self.site
        if site.turn is not None or site.checks or any(w.holding for w in site.active):
            self.say("waiting")
            await self.pause()
            return None
        for slot in ORDER:
            if slot in site.goal - site.verified:
                img, _ = await site.look()
                if slot not in site.scene.filled or not await site.check(slot, img):
                    return False
        if site.goal <= site.verified and not site.surplus():
            s = site.stats
            site.log(f"DONE: {len(site.goal)} cups, {s['retries']} retries, {s['knocks']} knock-offs recovered")
            site.finished = True
        return True
