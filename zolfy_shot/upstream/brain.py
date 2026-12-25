"""What to do: a deliberately simple player. All its speed comes from `pilot`.

* The team-mate who can reach the ball first attacks it: along the ground, or with an aerial.
* The attacker passes instead when a team-mate would have the clearly better chance and the lane is open.
* The second supports behind the ball, the last one guards the far post. Both fetch big boosts when low.
* A shot is a touch from the side of the ball that faces away from the goal. From the wrong side, the
  ball is pushed away from our own goal instead.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from math import atan2, cos, dist as dist3, hypot, pi, sin, sqrt

from . import hunter
from .pilot import Aerial, Dash, Hit, Reverse, Strike, Wait, plan_aerial, sharpest, sub, unit, wrap
from .planner import Aim, State
from .surface import BACK, SIDE, surface_of

CONTACT = 150.0        # car centre to ball centre when they touch
SHOT_RADIUS = 30.0     # how far off the line through the ball a shot may be
PASSING = False  # Volt contact mode: do not pass away from the ball
LANE = 350.0           # an opponent this close to the ball's path cuts a pass out
RUN_AT = 1.2           # seconds before the touch at which the receiver sets off
PASS_SPEED = 2000.0    # of the ball, on average
PASS_LEAST = 900.0     # what the pass must be worth (1300 for arriving there, plus its speed)
PASS_EDGE = 1.1        # how much better the team-mate's chance must be than ours
PASS_FROM = 0.0        # passes are for their half
BLOCKED = 0.4          # what a chance is worth with an opponent in the way
KEEP_PASS = 0.15       # radians in favour of the spot chosen last time
GOAL_AIM = 450.0       # aim inside the posts (893), less the ball and some error
LOW = 165.0            # a ball below this can be hit with the wheels down
CRUISE = 2150.0
SHORT_OF_BOOST = 35.0
AERIAL_TOP = 1500.0
SAVES = False  # Volt contact mode: always attack the predicted ball contact
SAVE_TOP = 250.0       # a ball above this is met later, or in the air
KICK = True            # plan the kickoff touch as well
SPEEDFLIP = 1          # kick off with a speedflip, and no boost after it
KICK_BURN = 1          # kickoff: boost all the way after the speedflip too (0: V3, boost only in the flip)
FIFTY = 1              # kickoff: flip into the ball when the opponent is there first or not this much later (DashSave V3)
FIFTY_EDGE = 0.1
KICK_SIDE = -4000.0      # where to send it: this far to the side of their goal's middle (past the opponent)
FLY_LEAST = 280.0      # in attack, no aerial for a ball that would be met lower than this
KICK_WITHIN = 0.6      # dash until this many seconds before the kickoff touch
WITHIN = 9.0           # the same in attack
KICK_HURRY = 1500.0    # there, being first counts for more, but a solid hit for most
FLY = True             # aerials by the touch planner
FLY_OVER = 300.0       # look for aerials when the ball gets this high
FLIGHT_LOOKAHEAD = 3.0 # RocketSim's expanded aerial-touch search horizon
GOAL_HALF = 620.0      # a shot this far from the middle of the goal still counts as on target (the post is at 893)
DEMO = 1               # with three or more: in attack, the second car charges at the defender closest to the ball
DEMO_FROM = 0.0        # the ball must be this far into their half
POWER = 4500.0         # ball speed beyond which a shot gets no better
BACK_FROM = 500.0      # further from the ball than this, aim for a point behind it ...
BACK_SLOPE = 0.45      # ... this much of the rest of the way behind, at most BEHIND
POWER_FROM = 0.0       # within this distance of the ball and lined up for a shot, boost into it while dashing (0: never)
POWER_LINE = 0.8       # lined up: cosine between the way to the ball and the way of the shot
POWER_KEEP = 30.0      # ... but leave this much boost
CALM = 1.0             # seconds an opponent must be later than us for there to be time: then
HURRY_CALM = 300.0     # ... waiting costs this much
CONTROL = 5000.0        # with time and this far or further from their goal, a controlled touch ahead of us (0: never)
CONTROL_SPEED = 1300.0 # uu/s of the ball after it
HURRY = 700.0          # uu/s of ball speed that a second of waiting is worth
LEAP = 150.0           # the price of jumping at the ball
GOOD_SHOT = 2800.0     # a shot worth this is taken rather than passing
GUARDED_SHOT = 3400.0  # the same with an opponent in front of the goal
LEAST = 400.0          # what a touch must be worth (see shot.rs: 1300 for being on target, plus its speed, less the wait)
LEAST_HOME = -300.0    # the same in our own half, where any touch away from our goal will do
FOE_EDGE = 0.3         # an opponent this much earlier (seconds) gets the touch
UNJAM = 1              # two of us wedged together: one backs off
SHARE_PADS = 1         # leave a boost pad to a team-mate who is closer to it and needs it too
SAVE_KEEP = 10.0       # racing back for a save, burn boost down to this; 0: all of it
HOME_KEEP = 10.0       # the same for getting back behind the ball
WIDE_SAVE = 2          # saves: also try the handbrake, reversing and turning round first (2; 0: do not)
WIDE_BALL = 2          # the same for every other touch
SAVE2 = 0              # saves as DashSave V3 (bits): 1 touch before the ball is in (SAVE_LATE), 2 spot kept in front of the line, 4 on time not early, 8 a high ball is waited for where it crosses the line, 32 the time left counts to the whole ball over the line; any: last-resort jump
SAVE_LATE = 0.04       # seconds before the ball is over the line at which a touch is too late
IN_FRONT = 170.0       # the spot stays this far in front of the goal line
SAVE_EARLY = 0.15      # this many seconds early: be there on time, not sooner
SAVE_OPTIONS = 1.0     # times as many touches tried for a save
SHADOW = 0             # one-on-one and between the ball and our goal: an opponent who gets there first is met from further back
SHADOW_EDGE = 0.4      # ... when this much earlier (seconds) than us,
SHADOW_DEPTH = 0.5     # at this share of the way from our goal to the ball,
SHADOW_FROM = 1500.0   # with the ball no further than this into their half
SHADOW_MAX = 3000.0    # but at most this far out from the goal
RUN_UP_FOE = 0.5       # no run-up when an opponent can be at the ball within this many seconds after it comes down
HOME_SIDE = 0.25       # how far towards the ball's side home is
POSSESS = 0            # an opponent this near the ball (3D, ball below 400, moving with it) has it: he is on it now (0: off)
COMMIT = 0.0           # attacking and this many seconds from the touch: see it through, no switch to home or shadow (0: off)
SHADOW_GAP = 0.0       # shadow this far from the opponent's touch point towards our goal instead of SHADOW_DEPTH (0: use the depth)
SHADOW_FOE = 0         # shadow the point where the opponent meets the ball, not ours
SHADOW_IN = 0.0        # no shadowing once the ball is this near our goal's middle: challenge (0: off)
SHADOW_WALL = 0        # also shadow a ball on the wall that the opponent gets first
HOME_AHEAD = 300.0     # one-on-one: this far ahead of the ball, we get home instead
BEHIND = 1100.0        # from far away, aim for a point up to this far behind the ball
RUN_UP = 0.0           # Volt contact mode: do not leave the ball for a run-up
FETCH = 60.0           # with less boost than this, the run-up goes by way of a big pad if there is time
STICK = 0.4            # seconds in favour of going on with the attack rather than home
OFF_LINE = 0.9         # radians the shot may differ from the car's own line to the ball, far away
NEAR_LINE = 0.35       # the same close to the ball, where reaching it comes first
PAIR = 2               # the next three are for teams of up to this many; with three cars, tests with them went worse
HOLD = 0.2             # seconds in favour of the team-mate who was going for the ball already
CHEAT = 1800.0         # kickoff: the second car is this far behind the ball at the first touch, and moving (0: it goes for boost)
TAKER = 2000.0         # uu/s, the average of the one who takes the kickoff


ATTACKS = ("ball", "pass", "wall ball", "run up")


@dataclass
class Car:
    pos: tuple
    vel: tuple
    fwd: tuple
    boost: float
    index: int
    alive: bool = True
    spin: float = 0.0                          # turning rate about the vertical
    sticks: tuple = (0.0, 1.0, 0.0)            # steer, throttle, boost


@dataclass
class World:
    me: State
    index: int
    side: int                                  # +1 when we attack towards +y
    mates: list[Car] = field(default_factory=list)      # without me
    foes: list[Car] = field(default_factory=list)
    ball: list = field(default_factory=list)   # (seconds from now, position, velocity), in order of time
    pads: list = field(default_factory=list)   # big pads: (x, y, seconds until ready)
    kickoff: bool = False
    ball_now: tuple | None = None              # position, velocity and spin


def travel(car, p, dashes: bool = True) -> float:
    """Seconds for a car to get to a point on the floor or a wall; fitted to timed runs in the simulator."""
    dx, dy, dz = p[0] - car.pos[0], p[1] - car.pos[1], max(0.0, p[2] - car.pos[2] - 100)
    d = hypot(dx, dy) + dz
    v = hypot(car.vel[0], car.vel[1])
    head = atan2(car.vel[1], car.vel[0]) if v > 500 else atan2(car.fwd[1], car.fwd[0])
    turn = abs(wrap(atan2(dy, dx) - head))
    start = max(0.0, 1.1 * (1 - v / 2200) if dashes else 0.6 * (1 - v / 1700))      # getting up to speed
    t = d / 2200 + start * min(1.0, d / 1300) + 0.2 * turn
    if dashes and d < 2000:                                                           # on the wheels, see pilot.Hit
        t = d / max(1300.0, v) + 0.35 * max(0.0, 1 - v / 1300) + 0.3 * turn
    if d < 3000 and 2 * sin(min(turn, pi / 2)) / max(d, 1.0) > 1.1 * sharpest(v):     # inside the turning circle
        t += v / 1000 * min(1.0, turn)
    if car.pos[2] > 120:                                                              # still has to come down
        t += 0.5 * sqrt(2 * (car.pos[2] - 17) / 650)
    return t


def shot(p, me_pos, side) -> tuple:
    """The direction the ball should be hit in, as seen from where the car comes from."""
    come = unit((p[0] - me_pos[0], p[1] - me_pos[1], 0.0))
    # the part of the goal mouth that needs the least turning: where the car's own line through the ball ends
    deep = abs(side * BACK - p[1])
    x = p[0] + come[0] / (come[1] * side) * deep if come[1] * side > 0.15 else p[0]
    goal = (max(-GOAL_AIM, min(GOAL_AIM, x)), side * (BACK + 150), min(500.0, p[2]))
    want = unit(sub(goal, p))
    if come[0] * want[0] + come[1] * want[1] < -0.1:                  # wrong side: just get it away from our goal
        away = unit((p[0], p[1] + side * BACK, 0.0))
        want = unit((come[0] + away[0], come[1] + away[1], 0.0))
    return want


def within(want, p, me_pos) -> tuple:
    """The shot direction, turned towards the car's own line to the ball when there is no room left to go round."""
    x, y = p[0] - me_pos[0], p[1] - me_pos[1]
    come = atan2(y, x)
    room = NEAR_LINE + (OFF_LINE - NEAR_LINE) * max(0.0, min(1.0, (hypot(x, y) - 400) / 1600))
    a = come + max(-room, min(room, wrap(atan2(want[1], want[0]) - come)))
    return cos(a), sin(a), want[2]


def opening(p, side) -> float:
    """How wide the goal looks from p, in radians."""
    dy = max(1.0, side * (BACK) - p[1] if side > 0 else p[1] + BACK)
    return atan2(893 - p[0], dy) + atan2(893 + p[0], dy)


def lane_clear(a, b, foes) -> bool:
    """No opponent can simply stand in the way of a ball going from a to b."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    n = max(hypot(dx, dy), 1.0)
    for f in foes:
        if not f.alive:
            continue
        x, y = f.pos[0] + 0.4 * f.vel[0] - a[0], f.pos[1] + 0.4 * f.vel[1] - a[1]
        along = (x * dx + y * dy) / n
        if 0 < along < n and abs(x * dy - y * dx) / n < LANE:
            return False
    return True


class Brain:
    def __init__(self, dashes: bool = True):
        self.dashes = dashes                   # how this car moves, for its travel times
        self.kick = KICK
        self.kick_x = 0.0
        self.pad = None
        self.to = None                         # where the pass being planned goes
        self.hunter = hunter.Hunter()
        self.first = None                      # who went for the ball last time
        self.jam = 0                           # decisions in a row wedged against a team-mate; below 0: backing off
        self.last = ""                         # what it is doing, for the log and tests

    def decide(self, w: World):
        if not w.ball:
            return Wait((0, 0, 17), (0, 0, 17))
        me = Car(tuple(w.me.pos), tuple(w.me.vel), tuple(w.me.fwd), w.me.boost, w.index)
        if UNJAM and self.wedged(me, w):
            self.last = "unjam"
            return Reverse(0.5 if w.index % 2 else -0.5)
        if w.kickoff:
            team = sorted([me] + [m for m in w.mates if m.alive], key=lambda c: (round(hypot(c.pos[0], c.pos[1]), -2), c.index))
            self.first = team[min(1, len(team) - 1)].index        # the one behind the taker goes for what comes out
        else:
            hold = HOLD if len(w.mates) < PAIR else 0.0
            team = sorted([me] + [m for m in w.mates if m.alive], key=lambda c: self.claim(c, w) - (hold if c.index == self.first else 0.0))
            self.first = team[0].index
        rank = next(i for i, c in enumerate(team) if c.index == w.index)
        if rank == 0:
            return self.attack(me, w, alone=len(team) == 1)
        if w.kickoff and rank == 1 and CHEAT and len(team) <= PAIR:
            return self.cheat(me, w, team[0])
        return self.support(me, w, rank, len(team), team[0])

    def wedged(self, me: Car, w: World) -> bool:
        """True while this car should back off from a team-mate it is stuck against."""
        if self.jam < 0:
            self.jam += 1
            return True
        near = [m for m in w.mates if m.alive and hypot(m.pos[0] - me.pos[0], m.pos[1] - me.pos[1]) < 230 and abs(m.pos[2] - me.pos[2]) < 60 and hypot(m.vel[0], m.vel[1]) < 250]
        if w.kickoff or not near or hypot(me.vel[0], me.vel[1]) > 250 or me.pos[2] > 60:
            self.jam = 0
        else:
            self.jam += 1
            if self.jam > 10 and all(w.index > m.index for m in near):        # a third of a second: the others stay
                self.jam = -15
        return self.jam < 0

    def claim(self, c: Car, w: World) -> float:
        """Seconds until this car could be on the ball, with a handicap for being ahead of it."""
        t = self.reach(c, w)[0]
        p = w.ball[0][1]
        return t + (0.8 if (c.pos[1] - p[1]) * w.side > 200 else 0.0)

    def reach(self, c: Car, w: World, dashes: bool | None = None):
        """The first moment a car can meet the low (or wall-hugging) ball."""
        dashes = self.dashes if dashes is None else dashes
        for t, p, v in w.ball:
            walled = p[2] > LOW and (SIDE - abs(p[0]) < 200 or BACK - abs(p[1]) < 200)
            if (p[2] < LOW or walled) and travel(c, p, dashes) <= t + 0.05:
                return t, p, walled
        t, p, _ = w.ball[-1]
        return t + travel(c, p, dashes), p, False

    # ---- the attacker ----
    def attack(self, me: Car, w: World, alone: bool):
        if w.kickoff:
            self.last = "kickoff"
            if hypot(me.vel[0], me.vel[1]) < 200:            # from the spots just off the middle, past the opponent
                self.kick_x = KICK_SIDE * (1 if me.pos[0] > 0 else -1) if 100 < abs(me.pos[0]) < 500 else 0.0
            p = w.ball[0][1]
            return Dash([p, (p[0], p[1] + w.side * 800, 93), (p[0], p[1] + w.side * 1600, 93)], 60, boost=bool(KICK_BURN) or not SPEEDFLIP, flip=w.side * SPEEDFLIP, fifty=self.fifty(me, w),
                        strike=Strike(w.ball_now, Aim(self.kick_x, w.side * BACK, 620.0, 480.0, 2600.0, KICK_HURRY, 0.0, 1 - SPEEDFLIP, 0), -1e5 if KICK_HURRY > 1000 else LEAST_HOME, within=KICK_WITHIN if SPEEDFLIP else 9.0) if self.kick and w.ball_now else None)
        goes_in = next((t for t, p, _ in w.ball if p[1] * w.side < -BACK), None) if SAVES else None
        if goes_in is not None:
            return self.save(me, w, goes_in)
        t, p, walled = self.reach(me, w)
        fly = None if FLY else self.aerial(me, w, t)
        if fly is not None:
            self.last = "aerial"
            return fly
        # in a one-on-one, an opponent who is much closer gets the touch and we get home
        commit = COMMIT and self.last in ATTACKS and t < COMMIT
        if alone and w.foes and not commit and ((me.pos[1] - p[1]) * w.side > HOME_AHEAD):
            foe = self.foe_time(w)[0]
            if foe < t - FOE_EDGE - (STICK if self.last in ATTACKS else 0.0):
                self.last = "home"
                return Dash([(p[0] * HOME_SIDE, -w.side * (BACK - 500), 17), p, p], 250, keep=HOME_KEEP)
        if SHADOW and alone and w.foes and not commit and (not walled or SHADOW_WALL) and (not SHADOW_IN or hypot(p[0], p[1] + w.side * BACK) > SHADOW_IN) and (me.pos[1] - p[1]) * w.side <= HOME_AHEAD and (w.side * p[1] < SHADOW_FROM):
            foe, fp = self.foe_time(w)
            if foe < t - SHADOW_EDGE - (STICK if self.last in ATTACKS else 0.0) + (STICK if self.last == "shadow" else 0.0):
                return self.shadow(me, w, fp if SHADOW_FOE else p)
        self.last = "wall ball" if walled else "ball"
        # Keep Zolfy's native surface-relative Dash route for a wall ball,
        # but attach the same RocketSim Strike used on the floor. Pilot first
        # chain-dashes to the wall; once attached, its touch search can compare
        # direct wall contact and a wall-jump aerial against waiting.
        want = shot(p, me.pos, w.side)
        if PASSING and (to := self.pass_to(me, w, t, p, want)) is not None:
            self.last = "pass"                   # perhaps: a good shot still comes first
        want = within(want, p, me.pos)
        touch = (p[0] - want[0] * (CONTACT - 60), p[1] - want[1] * (CONTACT - 60))
        # far away, aim to arrive from behind the ball
        d = hypot(p[0] - me.pos[0], p[1] - me.pos[1])
        back = min(BEHIND, max(0.0, d - BACK_FROM) * BACK_SLOPE)
        x, y = touch[0] - want[0] * back, touch[1] - want[1] * back
        x, y = max(-SIDE + 250, min(SIDE - 250, x)), max(-BACK + 250, min(BACK - 250, y))
        after = [(p[0] + want[0] * k, p[1] + want[1] * k, 17) for k in (600, 1400)]
        points = [(x, y, 17), *after]
        # if the ball was out of reach above us until then, be there on time; otherwise as soon as possible
        before = [q for s, q, _ in w.ball if s < t - 0.01]
        wait = bool(before) and before[-1][2] >= LOW
        strike = other = None
        foe = 9.0
        if w.ball_now is not None:
            if self.last == "pass":
                other = Strike(w.ball_now, Aim(to[0], to[1], 200.0, 0.0, PASS_SPEED, 400.0, 200.0, 0, 0), PASS_LEAST, within=WITHIN)
            foe = min((self.reach(f, w, False)[0] for f in w.foes if f.alive), default=9.0) if HURRY_CALM != HURRY or CONTROL else 0.0
            calm = foe > t + CALM
            hurry = HURRY_CALM if calm else HURRY
            if CONTROL and calm and other is None and hypot(p[0], w.side * BACK - p[1]) > CONTROL:
                # nobody near and too far out to shoot: keep the ball close and take it along
                go = unit((-0.5 * p[0], w.side * BACK - p[1], 0.0))
                other = Strike(w.ball_now, Aim(p[0] + 4000 * go[0], p[1] + 4000 * go[1], 500.0, 0.0, CONTROL_SPEED, 500.0, 300.0, 0, 0), PASS_LEAST, within=WITHIN)
            # Do not gate aerial simulation only on the eventual ground-reach
            # point: that point may be low even though a faster high-ball
            # contact exists before it. Let RocketSim compare those options.
            flight_now = bool(w.ball and w.ball[0][1][2] > FLY_OVER)
            flight_before_ground = any(
                FLY_OVER < point[2]
                and 0.20 <= seconds <= min(FLIGHT_LOOKAHEAD, t - 0.05)
                for seconds, point, _ in w.ball
            )
            flight_search = FLY and (
                walled or p[2] > FLY_OVER or flight_now or flight_before_ground
            )
            aim = Aim(0.0, w.side * BACK, GOAL_HALF, 480.0, POWER, hurry, LEAP, 1 + WIDE_BALL, int(flight_search))
            strike = Strike(w.ball_now, aim, LEAST if p[1] * w.side > 0 else LEAST_HOME, other,
                            within=WITHIN, heights=[(s, q[2]) for s, q, _ in w.ball] if FLY_LEAST else None, floor=FLY_LEAST, good=GOOD_SHOT if lane_clear(p, (0.0, w.side * BACK), w.foes) else GUARDED_SHOT)
        if walled:
            return Dash([p, p, p], 80, eager=True, strike=strike)
        if RUN_UP and not w.mates and wait and (not RUN_UP_FOE or foe > t + RUN_UP_FOE) and (spare := t - travel(me, (*touch, 17), self.dashes)) > RUN_UP:
            self.last = "run up"
            return Dash([self.run_up(me, w, t, touch, want, spare), (*touch, 17), after[0]], 250, strike=strike, eager=True)
        keep = 90.0
        if d < POWER_FROM and other is None and ((p[0] - me.pos[0]) * want[0] + (p[1] - me.pos[1]) * want[1]) > POWER_LINE * d:
            keep = POWER_KEEP
        return Hit((x, y, 17) if back > 100 else (*touch, 17), (*touch, 17), t if wait else None, points, strike=strike, eager=True, keep=keep)

    def fifty(self, me: Car, w: World):
        """Kickoff: None when we are at the ball first, else the seconds until it is on us."""
        p = w.ball_now
        if not FIFTY or p is None:
            return None
        gap, speed = hypot(p[0] - me.pos[0], p[1] - me.pos[1]) - 190, hypot(me.vel[0], me.vel[1])
        foe = min((max(0.0, hypot(f.pos[0] - p[0], f.pos[1] - p[1]) - 190) / max(hypot(*f.vel[:2]), 500.0) for f in w.foes if f.alive), default=9.0)
        mine = max(0.0, gap) / max(speed, 500.0)
        if mine < foe - FIFTY_EDGE or foe > 1.0:
            return None
        return min(mine, foe + max(0.0, gap - foe * speed) / (3000.0 + speed))

    def foe_time(self, w: World):
        """Seconds until the first opponent is on the ball, and where."""
        best = (9.0, w.ball[0][1])
        b = w.ball_now
        for f in w.foes:
            if not f.alive:
                continue
            if POSSESS and b is not None and b[2] < 400 and dist3(f.pos, b[:3]) < POSSESS and hypot(f.vel[0] - b[3], f.vel[1] - b[4]) < 700:
                return 0.0, b[:3]
            t, p, _ = self.reach(f, w, False)
            if t < best[0]:
                best = (t, p)
        return best

    def shadow(self, me: Car, w: World, p):
        """The opponent has the ball: on the line from it to the middle of our goal, facing it, ready for what comes."""
        self.last = "shadow"
        line = -w.side * BACK
        far = max(hypot(p[0], p[1] - line), 1.0)
        out = (max(0.0, far - SHADOW_GAP) if SHADOW_GAP else min(SHADOW_MAX, SHADOW_DEPTH * far)) / far
        spot = (p[0] * out, line + (p[1] - line) * out, 17)
        if abs(spot[1] - line) < 300:
            spot = (spot[0], line + w.side * 300, 17)
        b = w.ball[0][1]
        if hypot(spot[0] - me.pos[0], spot[1] - me.pos[1]) < 500:
            return Wait(spot, (b[0], b[1], 17))
        return Dash([spot, (b[0], b[1], 17), (b[0], b[1], 17)], 300)

    def run_up(self, me: Car, w: World, t: float, touch, want, spare: float):
        """Where to dash to while the ball is still up: a big pad on the way, or room behind the ball to come back from at speed."""
        if me.boost < FETCH:
            best = None
            for x, y, ready in w.pads:
                go = travel(me, (x, y, 17), self.dashes)
                dx, dy = x - me.pos[0], y - me.pos[1]
                n = max(hypot(dx, dy), 1.0)
                there = Car((x, y, 17), (1700 * dx / n, 1700 * dy / n, 0), (dx / n, dy / n, 0), 100, me.index)
                total = go + travel(there, (*touch, 17), self.dashes)
                if ready < go and total < t + 0.1 and (best is None or total < best[0]):
                    best = total, (x, y, 17)
            if best:
                return best[1]
        back = max(500.0, min(2200.0, 900.0 * spare))
        x, y = touch[0] - want[0] * back, touch[1] - want[1] * back
        return max(-SIDE + 300, min(SIDE - 300, x)), max(-BACK + 300, min(BACK - 300, y)), 17

    def save(self, me: Car, w: World, left: float):
        """The ball is on its way into our goal: meet it where the chance is best, with any touch that helps."""
        self.last = "save"
        if SAVE2 & 32:                       # the goal only counts once the whole ball is over the line
            left = next((s for s, q, _ in w.ball if q[1] * w.side < -BACK - 90), left)
        cross = next((q for s, q, _ in w.ball if s >= left), w.ball[0][1]) if SAVE2 & 8 else w.ball[0][1]
        there = [(t, p) for t, p, _ in w.ball if t < left and p[2] < SAVE_TOP] or [(left, (cross[0], -w.side * (BACK - 100), 93))]
        t, p = min(there, key=lambda b: max(0.0, travel(me, (*b[1][:2], 17), self.dashes) - b[0]) + 0.1 * b[0])
        aim = Aim(0.0, w.side * BACK, 4000.0, 2000.0, 2000.0, 500.0, 0.0, 1 + WIDE_SAVE, int(FLY and any(q[2] > 200 for s, q, _ in w.ball if s < left)))
        if SAVE2:
            over = next((s for s, q, _ in w.ball if q[1] * w.side < -BACK - 85), left + 0.1)
            strike = Strike(w.ball_now, aim, -1e5, more=SAVE_OPTIONS, before=over - SAVE_LATE if SAVE2 & 1 else 9.0, path=[(s, q) for s, q, _ in w.ball if s < over]) if w.ball_now else None
            y = p[1] - w.side * 60
            spot = (p[0], y if not SAVE2 & 2 or y * w.side > IN_FRONT - BACK else w.side * (IN_FRONT - BACK), 17)
            early = SAVE2 & 4 and t - travel(me, spot, self.dashes) > SAVE_EARLY
            return Hit(spot, spot, t if early else None, [spot, p, p], strike=strike, keep=SAVE_KEEP)
        strike = Strike(w.ball_now, aim, -1e5, more=SAVE_OPTIONS) if w.ball_now else None
        spot = (p[0], p[1] - w.side * 60, 17)
        return Hit(spot, spot, None, [spot, p, p], strike=strike, keep=SAVE_KEEP)

    def pass_to(self, me: Car, w: World, t: float, p, want):
        """A spot in front of their goal that a team-mate reaches just as the ball does, if that beats our own shot."""
        goal = (0.0, w.side * BACK)
        if p[1] * w.side < PASS_FROM:
            return None
        mine = opening(p, w.side) * (1.0 if lane_clear(p, goal, w.foes) else BLOCKED)
        best = None
        for m in w.mates:
            if not m.alive or (m.pos[1] - w.side * (BACK - 900)) * w.side > 0:
                continue
            for x in (-1300.0, -450.0, 450.0, 1300.0):
                for out in (1400.0, 2200.0, 3000.0):
                    q = (x, w.side * (BACK - out), 17)
                    d = hypot(q[0] - p[0], q[1] - p[1])
                    if not 1000 < d < 4500:
                        continue
                    ball, mate = t + d / PASS_SPEED, travel(m, q, self.dashes)
                    if not -0.3 < ball - mate < 1.3 or not lane_clear(p, q, w.foes):
                        continue
                    chance = opening(q, w.side) * (1.0 if lane_clear(q, goal, w.foes) else BLOCKED) + (KEEP_PASS if self.to == q else 0.0)
                    if chance > PASS_EDGE * mine and (best is None or chance > best[0]):
                        best = chance, q
        self.to = best[1] if best else None
        return self.to

    def aerial(self, me: Car, w: World, ground_time: float):
        s = w.me
        if surface_of(s).name != "floor" or s.pos[2] > 60 or s.up[2] < 0.85:
            return None
        for t, p, v in w.ball:
            if t < 0.25 or p[2] < LOW or p[2] > AERIAL_TOP:
                continue
            if t > 2.2 or t > ground_time - 0.25:
                return None
            want = shot(p, me.pos, w.side)
            if want[0] * (p[0] - me.pos[0]) + want[1] * (p[1] - me.pos[1]) < 0:
                continue                         # would hit it the wrong way
            point = tuple(a - b * CONTACT * 0.85 for a, b in zip(p, unit((want[0], want[1], want[2] - 0.15))))
            if abs(wrap(atan2(point[1] - s.pos[1], point[0] - s.pos[0]) - atan2(s.fwd[1], s.fwd[0]))) > 0.6:
                continue
            found = plan_aerial(s, point, t)
            if found and found[1] <= min(s.boost - 3, 75):
                return found[0]
        return None

    def follow(self, flight: Aerial, w: World, left: float) -> Aerial:
        """The same aerial with the ball's latest path. `left`: seconds to the meeting."""
        t, p, v = min(w.ball, key=lambda b: abs(b[0] - left))
        want = shot(p, w.me.pos, w.side)
        point = tuple(a - b * CONTACT * 0.85 for a, b in zip(p, unit((want[0], want[1], want[2] - 0.15))))
        return Aerial(point, left, flight.hold, flight.double)

    # ---- everyone else ----
    def cheat(self, me: Car, w: World, taker: Car):
        """Kickoff: come up behind the taker, to be first on the ball that comes out."""
        self.last = "cheat"
        p = w.ball[0][1]
        spot = (p[0] + 0.1 * me.pos[0], p[1] - w.side * CHEAT, 17)
        left = hypot(taker.pos[0] - p[0], taker.pos[1] - p[1]) / TAKER
        return Hit(spot, spot, max(0.1, left), [spot, p, p])

    def support(self, me: Car, w: World, rank: int, size: int, first: Car | None = None):
        t, p, v = min(w.ball, key=lambda b: abs(b[0] - 0.6))
        home = -w.side * BACK
        if rank == 1 and PASSING and p[1] * w.side > 800:
            # their half: be in the middle, a run away from the goal, for a pass or a rebound
            spot = (-0.2 * p[0], w.side * max(0.0, min(2000.0, p[1] * w.side - 2000)), 17)
        elif rank == 1 and size > 2:
            spot = (p[0] * 0.5, p[1] - w.side * 2200, 17)
        else:
            way = -1 if p[0] > 1 else 1 if p[0] < -1 else (1 if me.pos[0] >= 0 else -1)   # ball in the middle: stay on his own side
            spot = (600 * way, 0.75 * home + 0.15 * p[1], 17)
            if p[1] * w.side > 0 and size > 1:                                  # ball in their half: the last man moves up
                spot = (p[0] * 0.3, p[1] * 0.3 - w.side * 1800, 17)
        y = max(-BACK + 450, min(BACK - 450, spot[1]))
        spot = (spot[0], y, 17)
        if DEMO and rank == 1 and size > 2 and p[1] * w.side > DEMO_FROM and (charge := self.charge(w)) is not None:
            self.last = "demo"
            return charge
        if me.boost < SHORT_OF_BOOST and (pad := self.refill(me, w, spot)) is not None:
            self.last = "boost"
            return Dash([(*pad, 17), spot, p], 175)
        self.last = f"support {rank}"
        if rank == 1 and PASSING and p[1] * w.side > 800 and first is not None and self.reach(first, w)[0] < RUN_AT:
            self.last = "run"                                      # the ball is about to be played: go and meet it
            x = max(-900.0, min(900.0, me.pos[0] * 0.6))
            return Dash([(x, w.side * (BACK - 900), 17), p, p], 300)
        if hypot(spot[0] - me.pos[0], spot[1] - me.pos[1]) < 700:
            return Wait(spot, p)
        return Dash([spot, p, p], 400)

    def charge(self, w: World):
        """At the defender closest to the ball, to clear the way for the shot."""
        b = w.ball[0][1]
        found = [f for f in w.foes if f.alive and (f.pos[1] - b[1]) * w.side > -300]
        if not found:
            return None
        f = min(found, key=lambda f: hypot(f.pos[0] - b[0], f.pos[1] - b[1]) - (400 if f.index == self.hunter.victim else 0))
        order = self.hunter.decide(hunter.World(w.me, w.side, [hunter.Car(f.pos, f.vel, f.spin, f.index, -1.0, f.sticks)], w.pads, b[:2]))
        return order if self.hunter.last in ("hunt", "loop") else None

    def refill(self, me: Car, w: World, spot):
        best = None
        for x, y, wait in w.pads:
            t = travel(me, (x, y, 17), self.dashes)
            if wait > t + 0.2 or (y - w.ball[0][1][1]) * w.side > 800:  # not ready, or far past the ball
                continue
            if SHARE_PADS and any(m.alive and m.boost < SHORT_OF_BOOST and travel(m, (x, y, 17), self.dashes) < t - 0.1 for m in w.mates):
                continue
            cost = t + 0.5 * hypot(x - spot[0], y - spot[1]) / CRUISE - (0.4 if (x, y) == self.pad else 0.0) + (1e-4 if x * me.pos[0] < 0 else 0.0)   # a tie: the pad on his side
            if best is None or cost < best[0]:
                best = cost, (x, y)
        self.pad = best[1] if best else None
        return self.pad
