"""Movement: chain dashes on floor and walls, simple aerials, and waiting in place.

`Pilot` keeps a queue of controls, one per tick. Once per block it is told what to do (an order) and adds
the next block, worked out from where the car will be when the queue runs out.
"""
from __future__ import annotations

from dataclasses import dataclass
from math import atan2, cos, hypot, pi, sin, sqrt

from .planner import Aim, BLOCK, KEEP_BOOST, Ctl, Planner, State
from . import speedflip as flips
from .surface import BACK, FLOOR, SIDE, dot, surface_of

HOP = 2               # jump value for the one jump that is meant to leave the ground
FORCE = 3             # jump value that skips the safety check (aerial take-off)
HOP_DODGE = 8         # tick of the opener's dodge: earlier, the wheels still count as grounded
WALL_ANGLE = 0.8      # radians from straight ahead towards the wall
SAFE_AIR = 2          # ticks off the ground before a jump press is sure to be a dodge; as in the planner
SLIDE_AT = 1.0        # radians off target from which a corner is taken with the handbrake
AIR_Z = 45.0          # with no wheel down, level the car above this height; below it the planner lands it
MAX_LEAN = 0.6        # radians the nose may be turned away from the direction of travel while in the air
ASTRAY = 0.5          # nose along travel (cosine) below which the car is going sideways and has to be turned
LATE = 1              # the opener dodges just before the wheels touch again (DashSave V3); 0: 8 ticks after the hop
LATE_AT = 0.07        # seconds before the landing
NOSE_UP = 0.25        # radians, while hanging in the hop
TIPPED = 0.6          # on two wheels and this upright (a wheelie): drive on, it settles
WHEELIE = 1           # 0: as in V3; 1: broad (wheels >= 2); 2: strict (exactly 2 wheels and the nose up)
GRACE = 0.08          # a save under way may come this much later than `before`: the forecast jitters
LEAP_NEAR = 125.0          # saves: no planned touch, but a plain jump now gets the car's centre this near the ball's: do it
LEAP_WAY = 1          # that jump keeps the throttle the way the car rolls
FIFTY_AT = 0.2        # the 50 of a kickoff: jump this many seconds before the ball is there,
FIFTY_DODGE = 12      # and flip this many ticks later
HOP_SPEED = 900.0     # drive up to this before the opener
HOP_ROOM = 2600.0     # an opener needs this much road
STRIKE_FROM = 2400.0  # a touch is looked for within this distance of the ball
AIR_STRIKE = True
STRIKE_TOP = 450.0    # and below this height
FLY_FROM = 3600.0     # the same when it may fly
STRIKE_OPTIONS = 110  # grounded touches tried per block
KEEP_OPTIONS = 40     # the same once one has been found
AERIAL_TOUCH_MICROS = 24_000
AERIAL_TOUCH_OPTIONS = 320
SETTLE = 700.0        # this far from the ball, plus SETTLE_TIME at the current speed, the chain ends and the wheels take over
SETTLE_TIME = 0.5
# in attack: dash for longer and start new chains sooner
EAGER_SETTLE = 350.0
EAGER_SETTLE_TIME = 0.3
EAGER_HOP_SPEED = 500.0
EAGER_HOP_ROOM = 1300.0
CHECK = 1             # leave out dodges that would tip the car over
HIT_BOOST = 1100.0    # on the wheels, boost only up to this speed
CORNER = 1.1          # room to spare in corners
SLOWEST = 250.0       # no corner is taken slower than this
STEER = 3.5
U_TURN = 900.0        # a point well off to the side or behind is turned to at least as tightly as if it were this near
BRAKE = 120.0         # this much too fast: brake rather than coast
GRAVITY = 650.0
DIVE = 0.9            # seconds of falling from which it pays to boost towards the ground
BOOST_ACC = 1058.0    # boost plus air throttle
BOOST_USE = 33.3      # per second


LANDING = dict(dash=-800.0, flat=-1500.0, rock=0.0, hop=0.0, ready=0.0, nose=600.0, turn=0.2, radius=60.0)


# ---- orders ----
@dataclass
class Strike:
    """What to do with the ball once it is within reach."""
    ball: tuple           # position, velocity and spin now
    aim: Aim
    least: float = 0.0    # a touch worth less than this is not taken
    other: Strike | None = None   # a pass, for when no touch here is worth `good`
    good: float = 0.0
    heights: list | None = None   # (seconds from now, height) of the ball: no aerials below brain.FLY_LEAST
    floor: float = 0.0
    within: float = 9.0           # seconds before the touch from which the wheels take over; until then, dash
    more: float = 1.0             # times as many touches tried
    before: float = 9.0           # seconds from now at which it is too late: the ball is in our goal
    path: list | None = None      # (seconds from now, position) of the ball, for a last-resort jump (saves)


@dataclass
class Dash:
    """Chain-dash through three points (x, y, z), the first with `radius` to spare."""
    points: list
    radius: float = 175.0
    boost: bool = False   # burn boost as well (kickoffs)
    ram: float = 0.0      # how much nose-first speed matters on reaching the first point (demolitions)
    keep: float = KEEP_BOOST      # burn boost only down to this
    track: bool = False   # the last stretch of a charge: stay on the wheels and follow the victim
    strike: Strike | None = None
    eager: bool = False   # attacking: see EAGER_ above
    flip: int = 0         # kickoff: start with a speedflip; +1 when we attack towards +y, -1 the other way
    fifty: float | None = None    # kickoff: the opponent is there first or as soon; seconds until the ball is on us


@dataclass
class Aerial:
    """Meet `point` in the air `time` seconds from now."""
    point: tuple
    time: float
    hold: int             # ticks the first jump is held
    double: bool


@dataclass
class Wait:
    """Stay around `spot`, facing `look`."""
    spot: tuple
    look: tuple


@dataclass
class Reverse:
    """Back away (wedged against a team-mate), steering by `turn`."""
    turn: float = 0.5
    spot: tuple = (0.0, 0.0, 17.0)


@dataclass
class Hit:
    """Steer on to `spot`, then `touch` (car centre); chain-dash through `points` while still far away."""
    spot: tuple
    touch: tuple
    time: float | None    # seconds until the ball is there, if we have to wait for it
    points: list
    radius: float = 200.0
    strike: Strike | None = None
    eager: bool = False
    keep: float = KEEP_BOOST      # burn boost only down to this on the way


# ---- helpers ----
def wrap(a: float) -> float:
    return (a + pi) % (2 * pi) - pi


def clip(v: float) -> float:
    return max(-1.0, min(1.0, v))


def sub(a, b):
    return tuple(x - y for x, y in zip(a, b))


def cross(a, b):
    return a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]


def unit(a):
    n = max(sqrt(dot(a, a)), 1e-6)
    return tuple(v / n for v in a)


TURNS = ((0, .0069), (500, .00398), (1000, .00235), (1500, .001375), (1750, .0011), (2300, .00088))


def sharpest(v: float) -> float:
    """Tightest curvature (1/uu) four gripping wheels manage at speed v."""
    for (a, ka), (b, kb) in zip(TURNS, TURNS[1:]):
        if v <= b:
            return ka + (kb - ka) * (max(v, 0.0) - a) / (b - a)
    return TURNS[-1][1]


def bearing(car: State, point) -> tuple[float, float]:
    """Angle (right positive) and distance to a ground point, in the car's own plane."""
    d = (point[0] - car.pos[0], point[1] - car.pos[1], 17.0 - car.pos[2])
    f, r = dot(d, car.fwd), dot(d, car.right)
    return atan2(r, f), hypot(f, r)


def repeat(c: Ctl) -> list[Ctl]:
    return [Ctl.from_buffer_copy(c) for _ in range(BLOCK)]


def guard(c: Ctl, car: State, lag: int = 0) -> Ctl:
    """Last check before a control goes out: a dodge must not turn into a jump, nor a jump into a dodge.

    `lag`: ticks until the control takes effect, on top of the usual one."""
    if (c.jump == 1 and max(car.air_ticks, 0) + lag < SAFE_AIR) or (c.jump == HOP and not car.on_ground):
        c = Ctl.from_buffer_copy(c)
        c.jump = 0
    return c


# ---- moves ----
def opener(angle: float, boost: bool = False) -> list[Ctl]:
    """From four flat wheels: a one-tick hop, then a dodge with the pitch cancelled so it lands flat."""
    out = []
    for k in range(BLOCK * 4):
        c = Ctl(throttle=1.0, boost=int(boost and k < HOP_DODGE))
        if k == 0:
            c.jump = HOP
        elif k == HOP_DODGE:
            c.pitch, c.yaw, c.jump = -cos(angle), sin(angle), 1
        elif k > HOP_DODGE:
            c.pitch = 1.0
        out.append(c)
    return out


def wall_dash(car: State, normal) -> list[Ctl] | None:
    """Hop off the wall and dodge straight back into it. Dodges push horizontally, so one aimed half forward and
    half at the wall lands all four wheels three ticks later, refunded and about 400 uu/s faster."""
    flat = hypot(car.fwd[0], car.fwd[1])
    if flat < 0.5:                             # climbing or diving: sideways is no longer "into the wall"
        return None
    fx, fy = car.fwd[0] / flat, car.fwd[1] / flat
    x, y = fx * cos(WALL_ANGLE) - normal[0] * sin(WALL_ANGLE), fy * cos(WALL_ANGLE) - normal[1] * sin(WALL_ANGLE)
    angle = atan2(y * fx - x * fy, x * fx + y * fy)
    out = [Ctl(throttle=1.0) for _ in range(BLOCK * 3)]
    out[0].jump = HOP
    c = out[HOP_DODGE]
    c.pitch, c.yaw, c.jump = -cos(angle), sin(angle), 1
    return out


def drive(car: State, point, boost: bool = False) -> list[Ctl]:
    """Plain driving, for corners and for points too close to chain to."""
    off, d = bearing(car, point)
    v = dot(car.vel, car.fwd)
    need = 2 * abs(sin(off)) / max(d, 1.0) if abs(off) < pi / 2 else 2 / max(d, 1.0)
    can = sharpest(v)
    c = Ctl(throttle=1.0, steer=clip(3.5 * off))
    if abs(off) > SLIDE_AT and v > 500:
        c.handbrake = 1
    elif need > can and v > 350:
        c.throttle = -1.0 if need > 1.6 * can else 0.0
    c.boost = int(car.boost > KEEP_BOOST or (boost and abs(off) < 0.3 and v < 2250 and c.throttle > 0))
    return repeat(c)


def steer_to(car: State, spot, way: float, left: float | None) -> list[Ctl]:
    """Four wheels on the ground: on to `spot`, never faster than the corner allows. With `left`, be there (`way` uu
    further on) in that many seconds and not before."""
    off, d = bearing(car, spot)
    v, a = dot(car.vel, car.fwd), abs(off)
    want = 2300.0 if left is None else way / max(left, 0.05)
    need = CORNER * 2 * sin(min(a, pi / 2)) / max(min(d, U_TURN) if a > 1.2 else d, 1.0)
    while want > SLOWEST and sharpest(want) < need:
        want -= 50
    c = Ctl(throttle=1.0, steer=clip(STEER * off))
    if v > want + BRAKE:
        c.throttle = -1.0
    elif v > want + 15:
        c.throttle = 0.0
    c.boost = int((car.boost > KEEP_BOOST and want > 2000 and a < 0.3) or (a < 0.3 and v < min(HIT_BOOST, want - 100)))
    return repeat(c)


def turn_to(have, want) -> list[float]:
    """The rotation (axis times angle) that takes one set of axes to the other."""
    half = [0.5 * sum(cross(h, w)[i] for h, w in zip(have, want)) for i in range(3)]     # axis times the sine
    c = max(-1.0, min(1.0, (sum(dot(h, w) for h, w in zip(have, want)) - 1) / 2))
    size = sqrt(dot(half, half))
    if c > -0.95:
        return [v * (atan2(size, c) / size if size > 1e-4 else 1.0) for v in half]
    # nearly upside down the sine says little: the axis is the direction that the turn leaves alone
    rows = [[sum(w[i] * h[j] for h, w in zip(have, want)) + (i == j) for j in range(3)] for i in range(3)]
    axis = unit(max(rows, key=lambda q: dot(q, q)))
    if dot(axis, half) < 0:
        axis = tuple(-v for v in axis)
    return [pi * v for v in axis]


def attitude(car: State, nose, up) -> Ctl:
    """Air control that turns the car to point `nose` forward with `up` roughly above it."""
    f = unit(nose)
    r = unit(cross(up, f))
    err = turn_to((car.fwd, car.right, car.up), (f, r, cross(f, r)))

    def stick(axis, kp, kd):
        return clip(kp * dot(err, axis) - kd * dot(car.ang, axis))
    return Ctl(throttle=1.0, pitch=-stick(car.right, 5.0, 0.8), yaw=stick(car.up, 5.0, 0.8), roll=-stick(car.fwd, 4.0, 0.35))


def falling_time(car: State) -> float:
    vz = car.vel[2]
    return (vz + sqrt(max(0.0, vz * vz + 2 * GRAVITY * max(0.0, car.pos[2] - 17)))) / GRAVITY


def level(car: State, point) -> list[Ctl]:
    """In the air: land on the wheels, nose towards a ground point."""
    x, y = point[0] - car.pos[0], point[1] - car.pos[1]
    if DIVE and falling_time(car) > DIVE and car.boost > 10:      # a long fall: boost down first
        n = max(hypot(x, y), 1.0)
        nose = unit((x / n, y / n, -1.6))
        c = attitude(car, nose, (0.0, 0.0, 1.0))
        c.boost = int(dot(car.fwd, nose) > 0.75)
        return repeat(c)
    a = atan2(y, x)
    if hypot(car.vel[0], car.vel[1]) > 600:    # landing sideways costs more than turning after the landing
        going = atan2(car.vel[1], car.vel[0])
        a = going + max(-MAX_LEAN, min(MAX_LEAN, wrap(a - going)))
    c = attitude(car, (cos(a), sin(a), 0.0), (0.0, 0.0, 1.0))
    c.boost = int(car.boost > KEEP_BOOST)
    return repeat(c)


# ---- aerial arithmetic ----
def drift(car: State, t: float, hold: float = 0.0, double: bool = False, jump: bool = False):
    """Where the car is after t seconds without boosting, with the jumps still to come."""
    p = [a + b * t for a, b in zip(car.pos, car.vel)]
    p[2] -= 0.5 * GRAVITY * t * t
    if jump:
        h = min(hold, t)
        lift = 292.0 * t + 1458.0 * (h * t - h * h / 2)
        if double:
            lift += 292.0 * max(0.0, t - hold - 0.03)
        p = [a + lift * u for a, u in zip(p, car.up)]
    return p


def boost_needed(gap: float, t: float, turning: float = 0.42, spare: float = 0.85) -> float | None:
    """Boost it takes to make up `gap` uu in t seconds, or None if it cannot be done.

    `turning`: seconds before the boost points the right way (the jump, then pitching up)."""
    t -= turning
    if gap < 60:
        return 0.0
    if t <= 0 or gap > spare * 0.5 * BOOST_ACC * t * t:
        return None
    burn = t - sqrt(max(0.0, t * t - 2 * gap / BOOST_ACC))
    return burn * BOOST_USE


def plan_aerial(car: State, point, t: float) -> tuple[Aerial, float] | None:
    """The cheapest take-off that reaches `point` at time t, and the boost it needs."""
    best = None
    for hold, double in ((4, False), (12, False), (24, False), (24, True)):
        gap = sub(point, drift(car, t, hold / 120, double, jump=True))
        need = boost_needed(sqrt(dot(gap, gap)), t)
        if need is None or (gap[2] < -150 and need > 0):          # boosting downwards is hopeless
            continue
        if best is None or need < best[1]:
            best = Aerial(tuple(point), t, hold, double), need
    return best


class Pilot:
    def __init__(self, planner: Planner, evals: int = 1_000_000, micros: int = 0, dashes: bool = True):
        self.planner, self.evals, self.micros = planner, evals, micros
        self.dashes = dashes                  # False: the same orders with ordinary driving, to compare
        self.reset()

    def reset(self):
        self.queue: list[Ctl] = [Ctl(throttle=1.0) for _ in range(BLOCK)]
        self.settled = 0
        self.opening = 0                      # blocks since the hop of a late opener
        self.eager = False
        self.script: list[Ctl] = []           # what is left of a speedflip
        self.meeting: list[Ctl] = []          # what is left of a flip into the ball
        self.jumping: list[Ctl] = []          # what is left of a last-resort jump
        self.tried = 0
        self.striking = 0                     # the last block was part of a planned touch: 1, or 2 for a pass
        self.turning = False                  # in a hop to point the nose forwards again
        self.flight: Aerial | None = None     # an aerial in progress
        self.clock = 0                        # ticks since its take-off

    def think(self, now: State, order) -> None:
        """Adds one block (or a short scripted move) after whatever is still queued."""
        if len(self.queue) >= BLOCK * 2:
            return
        if self.flight is None and isinstance(order, Aerial):
            self.flight, self.clock = order, 0
        if self.flight is not None:
            if isinstance(order, Aerial):     # same ball, fresher numbers
                self.flight.point, self.flight.time = order.point, order.time
            s = self.after(now)
            if self.fly(s, self.flight.time - len(self.queue) / 120):
                return
            self.flight = None
        if isinstance(order, Aerial):
            order = Dash([order.point] * 3)
        if self.speedflip(now, getattr(order, "flip", 0)) or self.flip_into(now, order):
            self.striking = 0
            return
        self.eager = getattr(order, "eager", False)
        strike = getattr(order, "strike", None)
        if strike is not None:
            going, self.striking = self.striking, 0
            choices = [(1, strike, strike.least)]
            if strike.other is not None:                 # a good shot, else the pass, else any useful touch
                choices = [(1, strike, strike.good), (2, strike.other, strike.other.least)] + choices
            for kind, s, least in choices:
                if self.strike(now, s, least, going == kind):
                    self.striking = kind
                    self.jumping = []
                    return
            if strike.path and self.leap(now, strike):
                return
            self.jumping = []
        else:
            self.striking = 0
            self.jumping = []
        if isinstance(order, Hit):
            self.hit(now, order)
        elif isinstance(order, Reverse):
            s = self.after(now)
            self.queue += repeat(Ctl(throttle=-1.0, steer=order.turn)) if s.wheels >= 2 else level(s, (0, 0, 17))
        elif isinstance(order, Wait):
            self.wait(self.after(now), order)
        else:
            self.dash(now, order)

    def leap(self, now: State, order: Strike) -> bool:
        """The block of last resort (DashSave V3): no touch was found, so jump straight up at a ball that comes past above."""
        if not self.jumping:
            s = self.after(now)
            if not LEAP_NEAR or s.wheels < 4 or not s.on_ground or s.up[2] < 0.95 or any(c.jump for c in self.queue[-2:]):
                return False
            at, best = len(self.queue) / 120, None
            for hold, double in ((1, False), (12, False), (24, False), (24, True)):
                for t, p in order.path:
                    if t - at < 0.1 or t > order.before:
                        continue
                    gap = sub(p, drift(s, t - at, hold / 120, double, jump=True))
                    near = sqrt(dot(gap, gap))
                    if near < LEAP_NEAR and (best is None or near < best[0]):
                        best = near, hold, double, t - at
            if best is None:
                return False
            _, hold, double, t = best
            way = (-1.0 if dot(s.vel, s.fwd) < 0 else 1.0) if LEAP_WAY else 1.0
            self.jumping = [Ctl(throttle=way, jump=3 if k < hold or (double and k == hold + 3) else 0) for k in range(BLOCK * max(8, int(t * 30) + 2))]
        self.queue += self.jumping[:BLOCK]
        self.jumping = self.jumping[BLOCK:]
        return True

    def flip_into(self, now: State, order) -> bool:
        """The 50 of a kickoff (DashSave V3): up, and flip into the ball as it comes. Flat on the wheels the car is a ramp."""
        if not self.meeting:
            t = getattr(order, "fifty", None)
            if t is None:
                return False
            s = self.after(now)
            t -= len(self.queue) / 120
            off = bearing(s, order.points[0])[0]
            if s.wheels >= 3 and s.on_ground and s.up[2] > 0.95 and abs(off) < 0.6 and t < FIFTY_AT and not any(c.jump for c in self.queue[-2:]):
                dodge = FIFTY_DODGE
                self.meeting = [Ctl(throttle=1.0, boost=1, jump=HOP if k == 0 else 3 if k < dodge - 3 else 0) for k in range(dodge)]
            elif s.wheels == 0 and s.air_ticks >= SAFE_AIR and not s.flipped and s.up[2] > 0.8 and t < FIFTY_DODGE / 120:
                pass
            else:
                return False
            self.meeting += [Ctl(throttle=1.0, pitch=-cos(off), yaw=sin(off), jump=int(k == 0)) for k in range(6)] + [Ctl(throttle=1.0) for _ in range(6)]
            self.meeting += [Ctl(throttle=1.0) for _ in range(-len(self.meeting) % BLOCK)]
        self.queue += self.meeting[:BLOCK]
        self.meeting = self.meeting[BLOCK:]
        return True

    def speedflip(self, now: State, side: int) -> bool:
        """The next block of the kickoff flip. Every block the rest is played through in the simulator; if it would no
        longer land well, the planner takes over."""
        if not side:
            self.script = []
            return False
        if not self.script:
            s = self.after(now)
            if hypot(s.vel[0], s.vel[1]) > 300 or not s.on_ground:
                return False
            flip = flips.speedflip(s.pos, side)
            # a few ticks may have gone by already: take the version that lands best
            found = [x for x in (self.flip_end(now, flip[k:]) for k in (0, 2, 4, 6, 8)) if x] if flip else []
            if not found:
                return False
            self.script = max(found, key=lambda x: x[0])[1]
        elif not self.flip_end(now, self.script):
            self.script = []
            return False
        self.queue += self.script[:BLOCK]
        self.script = self.script[BLOCK:]
        return True

    def flip_end(self, now: State, script: list[Ctl]):
        """How well a flip lands, and its controls up to the landing; None when it lands badly or not at all."""
        dodge = next((i for i, c in enumerate(script) if c.jump == 1), -20)
        for n in range(max(1, (dodge + 20) // BLOCK), len(script) // BLOCK + 1):
            s = self.planner.rehearse(now, self.queue + script[:n * BLOCK])
            if s.wheels >= 3:
                along = dot(s.vel, s.fwd) / max(sqrt(dot(s.vel, s.vel)), 1.0)
                if s.up[2] < 0.97 or along < 0.95:
                    return None
                return s.up[2] + along - 0.02 * sqrt(dot(s.ang, s.ang)), script[:n * BLOCK]
        return None

    def turn_round(self, s: State, point, ground) -> bool:
        """Sideways or backwards at speed: hop and turn in the air, where it costs no speed. True if a block was added."""
        speed = sqrt(dot(s.vel, s.vel))
        along = dot(s.vel, s.fwd) / max(speed, 1.0)
        if self.turning:
            if s.wheels == 0 and along < 0.95:
                self.queue += level(s, point)
                return True
            self.turning = s.wheels > 0 and s.vel[2] > 100        # the hop may not have left the ground yet
        room = min(SIDE - abs(s.pos[0] + 0.6 * s.vel[0]), BACK - abs(s.pos[1] + 0.6 * s.vel[1]))    # do not fly into a wall
        # sliding round to a point behind us is meant
        away = s.vel[0] * (point[0] - s.pos[0]) + s.vel[1] * (point[1] - s.pos[1]) < 0
        if ground is not FLOOR or speed < 900 or along > ASTRAY or s.pos[2] > AIR_Z or room < 0 or away:
            return False
        turn = level(s, point)
        if s.on_ground and s.air_ticks <= -SAFE_AIR and s.up[2] > 0.8 and not any(c.jump for c in self.queue[-2:]):
            turn[0].jump = HOP
            self.turning = True
        self.queue += turn
        self.settled = 0
        return True

    def lands_well(self, now: State, script, point, ground) -> bool:
        """Plays a scripted move in the simulator until the car is down again: no scraped nose, no sideways landing."""
        moves = self.queue + script
        for _ in range(8):
            s = ground.view(self.planner.rehearse(now, moves))
            if s.wheels >= 2:
                return s.up[2] > 0.8 and dot(s.vel, s.fwd) > 0.8 * sqrt(dot(s.vel, s.vel))
            moves = moves + level(s, point)
        return False

    def hit(self, now: State, order: Hit):
        """Cover the distance by chain dashing, then settle on the wheels and steer on to the ball."""
        s = self.after(now)
        d = hypot(order.spot[0] - s.pos[0], order.spot[1] - s.pos[1])
        near, ahead = (EAGER_SETTLE, EAGER_SETTLE_TIME) if self.eager else (SETTLE, SETTLE_TIME)
        if surface_of(s) is not FLOOR or d > near + ahead * hypot(s.vel[0], s.vel[1]):
            self.dash(now, Dash(order.points, order.radius, keep=order.keep))
        elif (s.wheels >= 3 and s.up[2] > 0.9 or WHEELIE and (s.wheels >= 2 if WHEELIE == 1 else s.wheels == 2 and s.fwd[2] > 0.3) and s.up[2] > TIPPED and s.pos[2] < 60) and not s.flipping:
            self.settled += 1
            way = d + hypot(order.touch[0] - order.spot[0], order.touch[1] - order.spot[1])
            self.queue += steer_to(s, order.spot, way, None if order.time is None else order.time - len(self.queue) / 120)
        elif s.wheels == 0 and (s.pos[2] > AIR_Z or s.up[2] < 0.3):
            self.queue += level(s, order.spot)
        else:
            self.land(now, order.spot)

    def land(self, now: State, spot):
        """Down on four wheels, nose towards `spot`: the planner again, but paid to stay flat and not to dodge."""
        w = self.planner.weights
        kept = {k: getattr(w, k) for k in LANDING}
        for k, v in LANDING.items():
            setattr(w, k, v)
        block, self.tried = self.planner.plan(now, (Ctl * len(self.queue))(*self.queue), [spot[:2]] * 3, self.micros, self.evals, FLOOR.frame)
        for k, v in kept.items():
            setattr(w, k, v)
        self.settled = 0
        self.queue += list(block)

    def strike(self, now: State, order: Strike, least: float, going: bool) -> bool:
        """The last second before a touch: tries touches in the simulator and adds a block of the best one."""
        b = order.ball
        surface_now = surface_of(now)
        wall_now = surface_now is not FLOOR
        distance = sqrt(sum((b[i] - now.pos[i]) ** 2 for i in range(3))) if wall_now else hypot(b[0] - now.pos[0], b[1] - now.pos[1])
        if not going and (distance > (FLY_FROM if order.aim.fly else STRIKE_FROM) or (b[2] > STRIKE_TOP and not order.aim.fly)):
            return False
        if not going:
            s = self.after(now)
            surface = surface_of(s)
            on_wall = surface is not FLOOR
            if on_wall:
                # A wall aerial is valid only from the same driveable wall as
                # the predicted ball contact. Do not launch across corners or
                # from a different wall.
                wall_ball = (
                    surface.name == "left" and abs(b[0] + SIDE) < 300
                    or surface.name == "right" and abs(b[0] - SIDE) < 300
                    or surface.name == "front" and abs(b[1] + BACK) < 300
                    or surface.name == "back" and abs(b[1] - BACK) < 300
                )
                if not wall_ball or dot(s.up, surface.axes[2]) < 0.3 or s.wheels < 2:
                    return False
            elif (s.up[2] < 0.3 or s.pos[2] > 200) if AIR_STRIKE else (s.wheels < 3 or s.up[2] < 0.9 or s.flipping):
                return False
        touch_options = max(
            30,
            int((KEEP_OPTIONS if going else STRIKE_OPTIONS) * order.more)
            // self.planner.threads,
        )
        touch_micros = self.micros
        if order.aim.fly:
            # Flight mode compares fast aerial profiles against the same
            # ground-selected contact point, so it gets a larger search slice.
            touch_micros = max(touch_micros, AERIAL_TOUCH_MICROS)
            touch_options = max(touch_options, AERIAL_TOUCH_OPTIONS)
        t = self.planner.touch(
            now, b, self.queue, order.aim, going, touch_micros, touch_options
        )
        if t.time is not None and t.flight and order.heights and order.floor > 0:
            at = t.time + len(self.queue) / 120
            if min(order.heights, key=lambda h: abs(h[0] - at))[1] < order.floor:      # too low to fly for: the same on the ground
                aim = Aim.from_buffer_copy(order.aim)
                aim.fly = 0
                t = self.planner.touch(now, b, self.queue, aim, False, self.micros, max(30, STRIKE_OPTIONS // self.planner.threads))
        if t.time is None or t.score < least or (not going and not t.flight and t.time > order.within):
            return False
        if t.time + len(self.queue) / 120 > order.before + (GRACE if going else 0.0):
            return False
        self.settled = 0
        self.queue += list(t.block)
        return True

    def after(self, now: State) -> State:
        """The car once the queue has been played."""
        return self.planner.rehearse(now, self.queue)

    # ---- on the ground and walls ----
    def dash(self, now: State, order: Dash):
        ground = surface_of(now)
        points = [ground.flat(p) if len(p) == 3 else p for p in order.points]
        if self.dashes:
            w = self.planner.weights
            w.radius = order.radius
            w.keep = 0.0 if order.boost else order.keep
            w.ram = order.ram
            w.hop = float(ground is FLOOR)            # a hop off a wall is a fall
            block, self.tried = self.planner.plan(now, (Ctl * len(self.queue))(*self.queue), points, self.micros, self.evals, ground.frame)
            s = ground.view(self.planner.predicted)
        else:
            block, s = [], ground.view(self.after(now))
        off, d = bearing(s, points[0])
        if order.track and s.wheels >= 3 and s.up[2] > 0.95 and not s.flipping:
            self.settled = 0
            c = Ctl(throttle=1.0, steer=clip(5.0 * off))
            c.boost = int(s.boost > 0 and abs(off) < 0.5 and dot(s.vel, s.fwd) < 2280)
            self.queue += repeat(c)
            return
        if self.dashes and ground is not FLOOR and s.wheels >= 3 and s.up[2] > 0.96 and s.pos[2] < 24 and abs(off) < 0.35 and d > 500:
            if dot(s.vel, s.fwd) < 2200 and (script := wall_dash(self.planner.predicted, ground.axes[2])) and self.lands_well(now, script, points[0], ground):
                self.queue += script
                self.settled = 0
                return
        if self.opening and self.open_up(s, points[0], ground):
            return
        flat = s.wheels == 4 and abs(dot(s.ang, s.fwd)) < 0.8
        self.settled = self.settled + 1 if flat else 0
        if s.wheels == 0 and (s.pos[2] > AIR_Z or s.up[2] < 0.3):
            self.queue += level(s, points[0])
        elif not self.dashes:
            self.queue += drive(s, points[0], boost=True)
        elif self.turn_round(s, points[0], ground):
            pass
        elif self.settled >= 2:
            room, speed = (EAGER_HOP_ROOM, EAGER_HOP_SPEED) if self.eager else (HOP_ROOM, HOP_SPEED)
            still = abs(dot(s.ang, s.up)) < 0.8                   # a hop while turning lands on a corner and spins
            if (ground is FLOOR and still and s.up[2] > 0.985 and abs(off) < 0.3 and d > room and dot(s.vel, s.fwd) > speed
                    and not any(c.jump for c in self.queue[-2:])):
                if LATE:
                    self.queue += [Ctl(throttle=1.0, boost=int(order.boost), jump=HOP if k == 0 else 0) for k in range(BLOCK)]
                    self.opening = 1
                else:
                    self.queue += opener(off, order.boost)
                self.settled = 0
            else:
                self.queue += drive(s, points[0], order.boost) if order.boost or ground is not FLOOR else steer_to(s, points[0], d, None)
        elif CHECK and ground is FLOOR and any(c.jump for c in block) and self.topples(now, list(block), points[0]):
            for c in block:                                       # this dodge would end on the side or the roof
                c.jump = 0
            self.queue += list(block)
        else:
            self.queue += list(block)

    def open_up(self, s: State, point, ground) -> bool:
        """The rest of a late opener: hang level with the nose a little up, then dodge at the point as the wheels come down."""
        self.opening += 1
        if ground is not FLOOR or self.opening > 32 or s.up[2] < 0.8 or (s.wheels > 0 and self.opening > 4):
            self.opening = 0                                      # bumped, or over
            return False
        a = atan2(point[1] - s.pos[1], point[0] - s.pos[0])
        if hypot(s.vel[0], s.vel[1]) > 600:
            going = atan2(s.vel[1], s.vel[0])
            a = going + max(-MAX_LEAN, min(MAX_LEAN, wrap(a - going)))
        out = repeat(attitude(s, (cos(a), sin(a), NOSE_UP), (0.0, 0.0, 1.0)))
        k = int((falling_time(s) - LATE_AT) * 120)                # ticks until the dodge
        if k < BLOCK and s.wheels == 0:
            off = clip(bearing(s, point)[0])
            c = out[max(0, k)]
            c.pitch, c.yaw, c.roll, c.jump = -cos(off), sin(off), 0.0, 1
            for c in out[max(0, k) + 1:]:
                c.pitch, c.yaw, c.roll = 1.0, 0.0, 0.0
            self.opening = 0
        self.queue += out
        return True

    def topples(self, now: State, block, point) -> bool:
        """Plays a dodge in the simulator until the car is down again: does it go over?"""
        s = self.planner.rehearse(now, self.queue + block)
        for _ in range(12):
            if s.up[2] < 0.5:
                return True
            if s.wheels >= 3 and s.up[2] > 0.9:
                return False
            s = self.planner.rehearse(s, level(s, point) if s.wheels == 0 else repeat(Ctl(throttle=1.0)))
        return s.up[2] < 0.8

    def wait(self, s: State, order: Wait):
        ground = surface_of(s)
        s = ground.view(s)
        spot, look = ground.flat(order.spot), ground.flat(order.look)
        if s.wheels == 0:
            self.queue += level(s, look)
            return
        off, d = bearing(s, look)
        v = dot(s.vel, s.fwd)
        if abs(off) > 0.5 and abs(v) < 500:            # turn on the spot by creeping round
            c = Ctl(throttle=0.6, steer=clip(3 * off))
        else:
            c = Ctl(throttle=-1.0 if v > 250 else 1.0 if v < -250 else 0.0, steer=clip(3 * off))
        self.queue += repeat(c)

    # ---- in the air ----
    def fly(self, s: State, left: float) -> bool:
        """Adds a block of the aerial; False when it is over or has gone wrong."""
        f, k = self.flight, self.clock
        if k == 0 and not (s.on_ground and s.up[2] > 0.9):
            return False
        if left < -0.1 or (k > 40 and s.wheels >= 2):
            return False
        second = f.hold + 3 if f.double else -1
        jump_left = k <= max(second, f.hold)
        gap = sub(f.point, drift(s, max(left, 0.0), max(0, f.hold - k) / 120, f.double and k < second, jump=k == 0))
        size = sqrt(dot(gap, gap))
        if not jump_left and size > 250 and boost_needed(size, left, 0.0, 1.1) is None:
            return False
        to_ball = sub(f.point, s.pos)
        nose = unit(gap) if size > 90 else unit(to_ball)
        if jump_left:                                  # do not tip over while the wheels are still near the ground
            nose = unit((nose[0], nose[1], max(nose[2], 0.2)))
        c = attitude(s, nose, (0.0, 0.0, 1.0) if abs(nose[2]) < 0.95 else tuple(-v for v in s.fwd))
        burn = size > 90 and dot(s.fwd, nose) > 0.8 and size > 0.5 * BOOST_ACC * max(left, 0.05) * (BLOCK / 120)
        for i in range(BLOCK):
            t, b = k + i, Ctl.from_buffer_copy(c)
            b.boost = int((burn and t > 4) or s.boost > KEEP_BOOST)
            if t < f.hold:
                b.jump = FORCE
                if t < 3:
                    b.pitch = b.yaw = b.roll = 0.0
            elif t == second:
                b.jump, b.pitch, b.yaw, b.roll = FORCE, 0.0, 0.0, 0.0
            self.queue.append(b)
        self.clock += BLOCK
        return True
