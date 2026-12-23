"""Who to demolish, and where to meet them: DemoDash V2's hunter, used here for one opponent picked by the brain.

A demolition needs supersonic speed (2200 uu/s) and nose-first contact. So the hunter works out where each
opponent will be, finds the first moment a dash can be there too, and dashes straight through that point.

Distances and angles are measured on the surface the hunter is on, with the rest of the arena unfolded around
it like a cardboard box, so a victim on a wall is just a victim a bit further away.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from math import atan2, cos, exp, hypot, pi, sin

from .pilot import Dash, sharpest, wrap
from .planner import State
from .surface import BACK, GOAL_HALF, SIDE, surface_of

FAST = 2250.0          # uu/s of a running chain
SUPERSONIC = 2200.0
STEP = 1 / 30          # seconds between looks into the future
LOOK_AHEAD = 120       # steps, so 4 s
TURN_FADE = 0.6        # seconds over which a victim's turn is expected to die out
REACH = 190.0          # a car higher than this above the ground cannot be rammed by a dashing car
STICK = 0.35           # seconds another victim must be better by before switching
HEAD_ON = 0.25         # seconds a head-on meeting is worth
FINAL = 1.5            # seconds before contact from which boost may be used to be supersonic
RUN_UP = 2600.0        # uu of road in which a chain gets supersonic from any speed
COMMIT = 0.8           # seconds before contact from which a charge is not called off any more
RAM = 4.0              # planner weight of nose-first speed at the victim
LEAD = 0.5             # radians the victim may be off the nose: past 0.79 a hit is only a bump
CLIMB = 1.0            # seconds by which a victim on a wall is less attractive from the floor
USE_STICKS = 1         # predict from the victim's sticks as well
HOLD = 0.35            # seconds a victim is expected to hold its sticks
CHASING = 0.6          # radians: a car heading this close to the ball is going for it
TRACK = 1.0            # seconds before contact from which the wheels follow the victim's every move
LOOPS = 1              # gather speed by dashing a loop rather than by going to a big pad
RECOVER = 0.0          # in a loop, boost back up to this speed
LOOP_IN, LOOP_OUT = 1200.0, 2000.0    # uu to the points a loop may go round
STAGE = 1500.0          # y of the waiting loop while everybody is demolished
ENOUGH = 30.0          # with this much boost no pads are fetched while waiting
EMPTY = 15.0           # boost below which a big pad is worth a detour ...
DETOUR = 0.6           # ... of this many seconds
ROAD = 1.5             # uu of chain dashing it takes per uu/s of missing speed
NOSE = 130.0           # car centres are this far apart when a nose touches: only a hit with the nose demolishes
THROUGH = 900.0        # keep going this far past the victim


@dataclass
class Car:
    pos: tuple
    vel: tuple
    spin: float            # turning rate about the vertical, rad/s
    index: int
    respawn: float = -1.0  # seconds until back, or -1 while alive
    sticks: tuple = (0.0, 1.0, 0.0)     # steer, throttle, boost


@dataclass
class World:
    me: State
    side: int                                   # +1 when the opponents' goal is at +y
    foes: list[Car] = field(default_factory=list)
    pads: list = field(default_factory=list)    # big pads: (x, y, seconds until ready)
    ball: tuple | None = None                   # only to guess where the opponents are going

    def __post_init__(self):
        self.ground = surface_of(self.me)
        self.flat_me = self.ground.view(self.me)      # the hunter as if its surface were the floor

    def flat(self, p) -> tuple[float, float]:
        return self.ground.flat(p)


def on_wall(p) -> bool:
    return p[2] > 130 and (SIDE - abs(p[0]) < 130 or (BACK - abs(p[1]) < 130 and not (abs(p[0]) < GOAL_HALF and p[2] < 600)))


def over_goal(p) -> bool:
    """On the end wall above a goal: there is no curve to drive up to it."""
    return p[2] > 130 and abs(p[0]) < 1100 and abs(p[1]) > BACK - 130


def travel(me: State, p, short: float = 0.0) -> float:
    """Seconds for a dash to `short` uu before a point. Both on the same flat surface."""
    dx, dy = p[0] - me.pos[0], p[1] - me.pos[1]
    d = hypot(dx, dy)
    v = hypot(me.vel[0], me.vel[1])
    head = atan2(me.vel[1], me.vel[0]) if v > 500 else atan2(me.fwd[1], me.fwd[0])
    turn = abs(wrap(atan2(dy, dx) - head))
    slow = max(0.0, (FAST - v) / FAST)
    return max(0.0, d - short) / max(FAST, v) + 0.55 * slow * min(1.0, d / 1500) + 0.35 * turn * min(1.0, d / 600)


def future(c: Car, ball=None) -> list[tuple]:
    """(seconds, position, heading, speed) of a car from what its driver is doing now: the sticks are held for a moment,
    then the turn fades out, or bends towards the ball if the car was heading there. Walls stop it, gravity pulls."""
    x, y, z = c.pos
    v, head, spin, vz = hypot(c.vel[0], c.vel[1]), atan2(c.vel[1], c.vel[0]), c.spin, c.vel[2]
    steer, throttle, boost = c.sticks
    out = []
    if on_wall(c.pos):                                       # climbing or riding along: straight on, up to the ceiling curve
        for i in range(LOOK_AHEAD):
            out.append((i * STEP, (x, y, z), head, hypot(v, vz)))
            x, y = max(-SIDE, min(SIDE, x + c.vel[0] * STEP)), max(-BACK, min(BACK, y + c.vel[1] * STEP))
            z = max(17.0, min(1750.0, z + vz * STEP))
        return out
    flying = z > 60
    chasing = ball is not None and abs(wrap(atan2(ball[1] - y, ball[0] - x) - head)) < CHASING
    for i in range(LOOK_AHEAD):
        t = i * STEP
        out.append((t, (x, y, z), head, v))
        if z < 60:
            tight = v * sharpest(v)                          # rad/s at full lock
            if USE_STICKS and t < HOLD:
                spin += (steer * tight - spin) * min(1.0, STEP / 0.1)
            else:
                spin *= exp(-STEP / TURN_FADE)
                if chasing:
                    off = wrap(atan2(ball[1] - y, ball[0] - x) - head)
                    if hypot(ball[0] - x, ball[1] - y) > 300 and abs(off) < 2.0:
                        spin += (max(-tight, min(tight, 3.0 * off)) - spin) * min(1.0, STEP / 0.2)
            head += max(-4.0, min(4.0, spin)) * STEP
            if USE_STICKS and t < 4 * HOLD:
                if boost and v < 2300:
                    v += 1000 * STEP
                elif throttle > 0.5 and v < 1400:
                    v += 700 * (1 - v / 1500) * STEP
                elif throttle < -0.5 and v > 0:
                    v = max(0.0, v - 3500 * STEP)
        if flying:
            vz -= 650 * STEP
            z = max(17.0, z + vz * STEP)
            flying = z > 17
        nx, ny = x + v * cos(head) * STEP, y + v * sin(head) * STEP
        if abs(nx) > SIDE - 120 or (abs(ny) > BACK - 120 and abs(nx) > 800) or abs(ny) > BACK + 700:
            v *= 0.5                                         # about to hit a wall: they will brake or turn
        x, y = max(-SIDE + 100, min(SIDE - 100, nx)), max(-BACK - 600, min(BACK + 600, ny))
    return out


def will_be_fast(me: State, p, wall: bool = False) -> bool:
    """Can a charge at this point arrive supersonic? Not if the turn is too tight or the road too short."""
    dx, dy = p[0] - me.pos[0], p[1] - me.pos[1]
    d = max(hypot(dx, dy), 1.0)
    v = hypot(me.vel[0], me.vel[1])
    head = atan2(me.vel[1], me.vel[0]) if v > 500 else atan2(me.fwd[1], me.fwd[0])
    off = abs(wrap(atan2(dy, dx) - head))
    if d < RUN_UP and 2 * sin(min(off, pi / 2)) / d > 1.1 * sharpest(v):
        return False
    if v > SUPERSONIC - 80 or d > (300 + ROAD * (SUPERSONIC - v) if LOOPS and off < 0.5 else RUN_UP):
        return True
    if wall and off < 0.6 and d > 600:                           # two walldashes do it
        return True
    boosting = (SUPERSONIC ** 2 - v ** 2) / 1900                 # uu needed at boost acceleration
    return off < 0.3 and d > boosting + 150 and me.boost > (SUPERSONIC - v) / 950 * 33.3


class Hunter:
    def __init__(self):
        self.victim: int | None = None
        self.eta = 9.0
        self.pad: tuple | None = None           # the big pad of the current run-up
        self.spot: tuple | None = None          # where the current loop goes
        self.last = ""                          # what it is doing, for the log and tests

    def decide(self, w: World) -> Dash:
        me, best = w.flat_me, None
        self.paths = {c.index: future(c, w.ball) for c in w.foes if c.respawn <= 0}
        for c in w.foes:
            if c.respawn > 0:
                continue
            found = self.meet(w, c)
            if found is None:
                continue
            t, p, head, v = found
            ahead = me.vel[0] * (p[0] - me.pos[0]) + me.vel[1] * (p[1] - me.pos[1]) > 0
            committed = c.index == self.victim and t < COMMIT and ahead and hypot(me.vel[0], me.vel[1]) > SUPERSONIC - 200
            if not committed and not will_be_fast(me, p, w.ground.name != "floor"):
                continue
            mine = atan2(p[1] - me.pos[1], p[0] - me.pos[0])
            cost = t + HEAD_ON * cos(head - mine) * min(1.0, v / 1500) - (STICK if c.index == self.victim else 0.0)
            if on_wall(c.pos) and w.ground.name == "floor":
                cost += CLIMB
            if best is None or cost < best[0]:
                best = cost, t, p, c.index, on_wall(c.pos), w.flat(c.pos)
        if best is None:
            return self.lurk(w)
        _, t, p, self.victim, climbing, there = best
        p = self.nose_first(me, p, there)
        self.eta, self.last = t, "hunt"
        v = hypot(me.vel[0], me.vel[1])
        dx, dy = p[0] - me.pos[0], p[1] - me.pos[1]
        d = max(hypot(dx, dy), 1.0)
        ux, uy = dx / d, dy / d
        lined_up = v > 1 and (me.fwd[0] * ux + me.fwd[1] * uy) > 0.9
        beyond = [(p[0] + ux * k, p[1] + uy * k) for k in (THROUGH, 2 * THROUGH)]
        if w.ground.name == "floor" and not climbing:
            beyond = [self.inside(*b) for b in beyond]
        track = w.ground.name == "floor" and not climbing and t < TRACK and lined_up and v > SUPERSONIC - 150
        return Dash([p, *beyond], 60.0, ram=RAM, boost=v < SUPERSONIC + 50 and (climbing or (t < FINAL and lined_up)), track=track)

    @staticmethod
    def nose_first(me: State, p, there):
        """Aim at the meeting point, but never so far ahead of the victim that the two cars would meet side by side."""
        x, y = there[0] - me.pos[0], there[1] - me.pos[1]
        line = atan2(y, x)
        lead = wrap(atan2(p[1] - me.pos[1], p[0] - me.pos[0]) - line)
        if abs(lead) <= LEAD:
            return p
        a, d = line + (LEAD if lead > 0 else -LEAD), max(hypot(x, y), 300.0)
        return me.pos[0] + d * cos(a), me.pos[1] + d * sin(a)

    def meet(self, w: World, c: Car):
        """The first moment a dash and the car's path come together, on the hunter's surface."""
        before = None
        for t, p, head, v in self.paths[c.index]:
            if (p[2] < REACH or on_wall(p)) and not (w.ground.name == "floor" and over_goal(p)):
                q = w.flat(p)
                spare = t - travel(w.flat_me, q, NOSE)
                if spare >= 0:
                    if before is not None:                   # in between two looks
                        t0, q0, spare0 = before
                        k = spare0 / (spare0 - spare)
                        t, q = t0 + k * (t - t0), (q0[0] + k * (q[0] - q0[0]), q0[1] + k * (q[1] - q0[1]))
                    return t, q, head, v
                before = t, q, spare
            else:
                before = None
        return None

    def lurk(self, w: World) -> Dash:
        """Nobody to charge at: gather speed over a big pad, or be near a respawn when it happens."""
        self.victim = None
        if any(c.respawn <= 0 for c in w.foes):
            return self.run_up(w)
        me = w.flat_me
        back = min((c.respawn for c in w.foes), default=9.0)

        def far(x, y):
            return travel(me, w.flat((x, y, 17.0)))
        # a charge at a respawn spot, timed to arrive just after the victim does
        for x in (-2500.0, 2500.0):
            q = w.flat((x, w.side * 4608.0, 17.0))
            if back + 0.1 < travel(me, q) < back + 0.9 and will_be_fast(me, q):
                self.last = "ambush"
                return Dash([q, (0.0, w.side * 3000.0, 17.0), (0.0, 0.0, 17.0)], 250.0)
        if LOOPS and me.boost >= ENOUGH:
            # dash round in the middle so as to come at the goal, at speed, about when they are back
            self.last = "circle"
            x = 1500.0 if me.pos[0] + 0.4 * me.vel[0] < 0 else -1500.0       # cross over, then turn in
            out = w.side * STAGE
            if back > 1.2 or me.pos[1] * w.side > STAGE + 600:
                return Dash([w.flat((x, out, 17.0)), w.flat((-x, out, 17.0)), w.flat((0.0, w.side * 3500.0, 17.0))], 300.0)
            return Dash([w.flat((x * 0.5, w.side * 3800.0, 17.0))] * 3, 250.0)
        self.last = "pads"
        pads = sorted((far(x, y) + 0.6 * max(0.0, wait - far(x, y)) + (0.0 if hypot(x - me.pos[0], y - me.pos[1]) > 600 else 2.0), (x, y, 17.0))
                      for x, y, wait in w.pads)
        if not pads:
            return Dash([(0.0, 0.0, 17.0)] * 3, 250.0)
        return Dash([pads[0][1], pads[min(1, len(pads) - 1)][1], (0.0, 0.0, 17.0)], 175.0)

    def run_up(self, w: World) -> Dash:
        """Someone is out there but a charge now would be slow: pass over a big pad far enough away to come back fast."""
        me, best = w.flat_me, None
        if LOOPS and (loop := self.loop(w)) is not None:
            return loop
        for x, y, wait in w.pads:
            q = w.flat((x, y, 17.0))
            if hypot(q[0] - me.pos[0], q[1] - me.pos[1]) < 600:
                continue
            t = travel(me, q)
            cost = t + max(0.0, wait - t) * (0.5 if me.boost < 60 else 0.1) - (0.5 if (x, y) == self.pad else 0.0)
            if best is None or cost < best[0]:
                best = cost, x, y
        self.last = "run-up"
        _, x, y = best or (0, 0.0, 0.0)
        self.pad = (x, y)
        foe = min((c for c in w.foes if c.respawn <= 0), key=lambda c: hypot(c.pos[0] - x, c.pos[1] - y))
        return Dash([(x, y, 17.0), foe.pos, foe.pos], 175.0)

    def loop(self, w: World) -> Dash | None:
        """The quickest way round to a fast charge: a point to dash to first, such that the victim is far enough ahead from there."""
        me = w.flat_me
        if w.ground.name != "floor":
            return None
        spots = [(me.pos[0] + r * cos(a * pi / 6), me.pos[1] + r * sin(a * pi / 6), 0.0) for a in range(12) for r in (LOOP_IN, LOOP_OUT)]
        spots = [(x, y, c) for x, y, c in spots if abs(x) < SIDE - 400 and abs(y) < BACK - 400]
        if me.boost < EMPTY:
            spots += [(x, y, -DETOUR) for x, y, wait in w.pads if wait < travel(me, (x, y))]
        best = None
        for x, y, extra in spots:
            dx, dy = x - me.pos[0], y - me.pos[1]
            n = max(hypot(dx, dy), 1.0)
            go = travel(me, (x, y))
            gain = min(SUPERSONIC, hypot(me.vel[0], me.vel[1]) + n / ROAD)
            for path in self.paths.values():
                t = go + 0.8
                for _ in range(2):                     # where the victim is when we come back from there
                    p = path[min(len(path) - 1, int(t / STEP))][1]
                    ex, ey = p[0] - x, p[1] - y
                    d = max(hypot(ex, ey), 1.0)
                    turn = abs(wrap(atan2(ey, ex) - atan2(dy, dx)))
                    t = go + d / FAST + 0.35 * turn
                road = 300 + ROAD * (SUPERSONIC - gain) + 900 * turn       # what the turn and the rest of the speed take
                cost = t + extra + max(0.0, road - d) / 800 - (0.3 if self.spot and hypot(x - self.spot[0], y - self.spot[1]) < 500 else 0.0)
                if best is None or cost < best[0]:
                    best = cost, (x, y), p
        if best is None:
            return None
        self.last, self.spot = "loop", best[1]
        x, y = best[1][0] - me.pos[0], best[1][1] - me.pos[1]
        ahead = (me.fwd[0] * x + me.fwd[1] * y) > 0.9 * hypot(x, y)
        slow = ahead and me.boost > EMPTY and hypot(me.vel[0], me.vel[1]) < RECOVER
        return Dash([best[1], best[2][:2], best[2][:2]], 300.0, boost=slow)

    @staticmethod
    def inside(x, y):
        return max(-SIDE + 300, min(SIDE - 300, x)), max(-BACK + 300, min(BACK - 300, y))
