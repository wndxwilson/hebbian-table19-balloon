"""The small harness: decides the next skill, checks every result, and recovers. Runs one arm or two.

Harness is the shared part: the goal, what the camera sees, and whose turn it is at the pyramid.
Worker (worker.py) is one arm's loop.

Rules it enforces:
  1. Only cup skills are used, never raw joint moves chosen by a model.
  2. A cup counts as placed only after the checker says so.
  3. Only one arm at a time may be at the pyramid. It keeps its turn until its hand is out again.
  4. Two failed tries with the same cup, then another cup; six failures in a row, then the arm gives up.
     If the other arm still works, it carries on alone.
  5. A new goal interrupts the arms mid-motion, except during the second they grip or let go.
  6. Stop halts them at any moment, gripping or not.
"""
import asyncio
import json
import time

import numpy as np

from . import checker, eyes
from . import layout as L
from .skills import Skills
from .worker import ORDER, Worker, at_pyramid, near


class Harness:
    def __init__(self, rua, model, status_path=None, speed=2.2):
        self.rua, self.status_path = rua, status_path
        self.workers = [Worker(self, r, Skills(r, model(), speed=speed)) for r in rua.robots]
        self.goal = set(L.GOALS["3-2-1"])
        self.scene, self.seen_at = eyes.Scene(), 0.0
        self.verified = set()       # slots the checker has confirmed
        self.turn = None            # the worker allowed at the pyramid
        self.turn_ending = False    # its cup is down: letting go and on its way out
        self.checks = set()         # checks still running
        self.check_seconds = 0.0    # how long the last one took
        self.waiting_for_person = False
        self.blocked_since = None   # when a fallen cup first lay in the pyramid area
        self.mess = False           # waiting for a person to clear fallen cups
        self.stopped = False
        self.finished = None
        self.progress = time.monotonic()
        self.lines, self.start = [], time.monotonic()
        self.stats = dict(placed=0, retries=0, knocks=0, stood=0, removed=0, rejected=0)

    @property
    def active(self):
        return [w for w in self.workers if not w.retired]

    # -- telling people what is going on --------------------------------------------------
    def log(self, text):
        if self.lines and self.lines[-1].endswith("  " + text):
            return      # say it once
        self.lines.append(f"{time.monotonic() - self.start:5.1f}s  {text}")
        print(self.lines[-1], flush=True)
        self.publish()

    def publish(self):
        if self.status_path:
            done = len(self.verified & self.goal)
            state = "stopped" if self.stopped else f"{done}/{len(self.goal)} cups verified"
            body = dict(headline=f"{state}   {time.monotonic() - self.start:.0f}s", log=self.lines[-12:],
                        arms={w.name: w.doing for w in self.workers},
                        verified=sorted(self.verified), goal=sorted(self.goal), stats=self.stats)
            temporary = self.status_path.with_suffix(".tmp")
            temporary.write_text(json.dumps(body))
            temporary.replace(self.status_path)

    # -- outside requests -----------------------------------------------------------------
    def set_goal(self, name):
        self.goal = set(L.GOALS[name])
        self.stopped = False
        self.progress = time.monotonic()
        self.log(f"new goal: {name}")
        for w in self.active:
            w.robot.request_interrupt("new goal")

    def stop(self):
        self.stopped = True
        for w in self.workers:
            w.robot.request_interrupt("stop", now=True)
        self.log("STOP")

    def resume(self):
        self.stopped = False
        self.progress = time.monotonic()
        self.log("resume")

    # -- seeing ---------------------------------------------------------------------------
    async def look(self, clear=None):
        """Update the scene. While a hand is at the pyramid, only the supply side is believed."""
        if clear is None:
            clear = self.turn is None
        img = await self.rua.image("overhead")
        taken_at = time.monotonic()
        new, old = await asyncio.to_thread(eyes.look, img), self.scene
        if not clear:
            new.filled, new.at = old.filled, old.at
            new.loose = [c for c in new.loose if not at_pyramid(c)] + [c for c in old.loose if at_pyramid(c)]
            new.fallen = [f for f in new.fallen if not at_pyramid(f)] + [f for f in old.fallen if at_pyramid(f)]
        for w in self.active:       # cups hidden under a hand are still there
            if w.busy_at is not None:
                new.loose += [c for c in old.loose if near(c, w.busy_at, .11)
                              and not any(near(c, o, .03) for o in new.loose)]
            if w.holding:
                new.loose = [c for c in new.loose if not near(c, w.held_source, .03)]
        self.scene = new
        if clear:
            self.seen_at = taken_at
            gone = self.verified - new.filled
            return img, gone
        return img, set()

    async def watch(self):
        """Whenever the pyramid is in plain view: a verified cup missing from three looks was knocked off."""
        missing = 0
        while True:
            await asyncio.sleep(.12)
            if self.turn is not None or not self.verified or self.stopped:
                missing = 0
                continue
            _, gone = await self.look()
            missing = missing + 1 if gone and self.turn is None else 0
            if missing >= 3:
                self.knocked(gone)

    def knocked(self, gone):
        gone = gone & self.verified
        if gone:
            self.stats["knocks"] += 1
            self.verified -= gone
            self.progress = time.monotonic()
            self.log(f"cup knocked from {', '.join(sorted(gone))}: re-planning")

    # -- deciding -------------------------------------------------------------------------
    def claims(self, but=None):
        return {w.claim: w for w in self.active if w.claim and w is not but}

    def ready(self, slot, soon=False):
        """Can a cup go here now? Or, with `soon`, once the arm at the pyramid is out and its cup has passed."""
        coming = set()
        if soon and self.check_seconds < .8:    # with slower checks the picked-up cup would slip while waiting
            coming = self.checks | ({self.turn.claim} if self.turn and self.turn_ending else set())
        return slot in self.goal and slot not in self.scene.filled | coming and \
            all(s in coming or s in self.scene.filled and s not in self.checks for s in L.SUPPORTS.get(slot, ()))

    def surplus(self):
        """A cup the goal doesn't want, with nothing standing on it."""
        for slot in reversed(ORDER):
            if slot in self.scene.filled - self.goal and \
                    not any(slot in L.SUPPORTS[u] for u in L.SUPPORTS if u in self.scene.filled):
                return slot
        return None

    def blocking(self):
        """Fallen cups in the pyramid area. Nothing is placed until they are gone."""
        return [f for f in self.scene.fallen if abs(f[1]) < .13 and abs(f[0] - L.PYRAMID_X) < .17]

    def too_messy(self):
        """More than the arms can sort out without bringing down the rest."""
        fallen = self.blocking()
        if not fallen:
            self.blocked_since = None
            return False
        self.blocked_since = self.blocked_since or time.monotonic()
        return len(fallen) > 1 or time.monotonic() - self.blocked_since > 12 or any(all(w.cannot_reach(f) for w in self.active) for f in fallen)

    def target(self, slot):
        """An upper cup goes midway between where its two supports really stand."""
        x, y, z = L.SLOTS[slot]
        under = [self.scene.at[s] for s in L.SUPPORTS.get(slot, ()) if s in self.scene.at]
        if len(under) == 2:
            x, y = np.mean(under, axis=0)
        return float(x), float(y), z

    def ask(self, text):
        if not self.waiting_for_person:
            self.waiting_for_person, self.progress = True, time.monotonic()
        self.log(text)

    # -- doing ----------------------------------------------------------------------------
    async def build(self):
        """Work until the goal stands and is verified. Returns True, or False if a person is needed."""
        self.finished = None
        self.progress = time.monotonic()
        for w in self.workers:      # a retired arm gets another chance with each new build
            w.retired = False
        tasks = [asyncio.create_task(self.watch())] + [asyncio.create_task(w.run()) for w in self.workers]
        try:
            while self.finished is None:
                for t in tasks:
                    if t.done() and not t.cancelled() and t.exception():
                        raise t.exception()
                if not self.active:
                    self.log("I need help: no arm can carry on")
                    return False
                if self.stopped:
                    self.progress = time.monotonic()
                if time.monotonic() - self.progress > (45 if self.waiting_for_person else 60):
                    self.log("I need help: nothing I can do from here")
                    return False
                await asyncio.sleep(.05)
            return self.finished
        finally:
            for t in tasks:
                t.cancel()
            await asyncio.gather(*tasks, return_exceptions=True)

    async def check(self, slot, img, worker=None):
        """Runs while the arm already fetches its next cup. Failures count against the arm that placed it."""
        self.checks.add(slot)
        began = time.monotonic()
        try:
            if await checker.placed(img, slot, self.scene.filled, self.log):
                self.verified.add(slot)
                self.stats["placed"] += 1
                self.progress = time.monotonic()
                self.waiting_for_person = False
                self.log(f"{slot} verified")
                if worker:
                    worker.failures = 0
                return True
            self.stats["rejected"] += 1
            self.log(f"{slot} failed its check")
            if worker:
                worker.failures += 1
            return False
        finally:
            self.check_seconds = time.monotonic() - began
            self.checks.discard(slot)
