"""Volt bridge for the archived Zolfy DashStriker attacker.

The shot/approach algorithms live in zolfy_shot.upstream (copied from the
pinned upstream commit). This file only maps VirxERLU's agent data into the
original Zolfy interfaces and runs the original four-tick worker/queue loop.
"""
from __future__ import annotations

from collections import deque
from concurrent.futures import ThreadPoolExecutor, TimeoutError
from math import cos, hypot, sin
from pathlib import Path

try:
    from rlbot import flat
except ImportError:
    flat = None

from zolfy_shot.upstream.brain import Brain, Car, World
from zolfy_shot.upstream.pilot import Dash, Hit, Pilot, Strike, guard
from zolfy_shot.upstream.planner import BLOCK, F2, F3, Aim as ZolfyAim, Ctl, Planner, State

THREADS = 1
MICROS = 14_000
OPTIONS = 130
BIG_PAD_SECONDS = 10.0
LOOK_EVERY = 5
DODGE_WINDOW = 1.25
YOUNG = 1

ROOT = Path(__file__).resolve().parents[1]
UPSTREAM = ROOT / "zolfy_shot" / "upstream"
DASH_LIBRARY = UPSTREAM / "dashes.bin"


def _vec(v):
    if hasattr(v, "x"):
        return (float(v.x), float(v.y), float(v.z))
    return (float(v[0]), float(v[1]), float(v[2]))


def zolfy_navigation_order(owner, agent):
    """Map Volt's destination to Zolfy's native Hit/Dash order and eager mode.

    Preserve Zolfy's original eager policy: low boost or a solo car uses eager
    Pilot settling; defensive shadow returns are eager in every team size.
    This selects planner mode only -- it does not gate whether navigation runs.
    """
    hit = owner in {"ground_shot", "jump_shot", "short_shot"}
    low_boost = float(agent.me.boost) < 12.0
    solo = not bool(agent.friends)
    defensive_return = owner == "shadow"
    return {
        "kind": "hit" if hit else "dash",
        "radius": 175.0 if owner == "goto_boost" else 400.0,
        "eager": hit or low_boost or solo or defensive_return,
    }

def _key(c):
    return tuple(round(float(v), 2) for v in
                 (c.throttle, c.steer, c.pitch, c.yaw, c.roll)) + (
                     bool(c.jump), bool(c.boost), bool(c.handbrake))


def _basic_state(agent, packet):
    """Build the minimal state Brain.reach reads from Zolfy's RLBot v5 packet."""
    me = packet.players[agent.index]
    p, r = me.physics, me.physics.rotation
    s = State()
    s.pos = F3(*_vec(p.location))
    s.vel = F3(*_vec(p.velocity))
    s.fwd = F3(cos(r.pitch) * cos(r.yaw), cos(r.pitch) * sin(r.yaw), sin(r.pitch))
    s.boost = float(me.boost)
    return s


def _build_world(agent, now: State, packet) -> World:
    """Port of DashStriker.bot.look, using the captured RLBot v5 GamePacket."""
    w = World(
        now,
        agent.index,
        1 if agent.team == 0 else -1,
        kickoff=packet.match_info.match_phase == flat.MatchPhase.Kickoff,
    )

    for i, player in enumerate(packet.players):
        if i == agent.index:
            continue
        p, r = player.physics, player.physics.rotation
        car = Car(
            _vec(p.location),
            _vec(p.velocity),
            (cos(r.yaw) * cos(r.pitch), sin(r.yaw) * cos(r.pitch), sin(r.pitch)),
            float(player.boost),
            i,
            player.demolished_timeout < 0,
            float(p.angular_velocity.z),
            (float(player.last_input.steer), float(player.last_input.throttle),
             float(bool(player.last_input.boost and player.boost > 0))),
        )
        (w.mates if player.team == agent.team else w.foes).append(car)

    t0 = float(packet.match_info.seconds_elapsed)
    prediction = getattr(agent, "ball_prediction_struct", None)
    if prediction is not None:
        for b in prediction.slices[::LOOK_EVERY]:
            if b.game_seconds >= t0:
                w.ball.append((
                    float(b.game_seconds - t0),
                    _vec(b.physics.location),
                    _vec(b.physics.velocity),
                ))

    if packet.balls:
        b = packet.balls[0].physics
        w.ball_now = (
            *_vec(b.location),
            *_vec(b.velocity),
            *_vec(b.angular_velocity),
        )
        if not w.ball:
            w.ball.append((0.0, _vec(b.location), _vec(b.velocity)))

    # This is the original Zolfy pad-ready calculation, using the current
    # packet's active flag and respawn timer rather than a guessed cooldown.
    for i, pad in enumerate(agent.boosts):
        if not pad.large:
            continue
        state = packet.boost_pads[i]
        ready = 0.0 if state.is_active else max(0.0, BIG_PAD_SECONDS - state.timer)
        w.pads.append((float(pad.location.x), float(pad.location.y), float(ready)))

    return w

def _brain(agent) -> Brain:
    brain = getattr(agent, "_zolfy_brain", None)
    if brain is None:
        brain = Brain()
        agent._zolfy_brain = brain
    return brain


def find_zolfy_shot(agent, cap_=6, shot_type="SHOT_FOUND"):
    """Create a Volt routine candidate using Zolfy's own reach calculation."""
    if getattr(agent, "_zolfy_disabled", False):
        return None
    emergency = getattr(agent, "defensive_emergency", None)
    if callable(emergency) and emergency():
        return None
    packet = getattr(agent, "_zolfy_packet", None)
    # Zolfy's archived Bot/Pilot consumes the RLBot v5 flat GamePacket. Do
    # not fabricate its jump/dodge state from VirxERLU's reduced car wrapper.
    if (
        flat is None
        or packet is None
        or not hasattr(packet, "players")
        or not hasattr(packet, "match_info")
        or not hasattr(packet, "balls")
        or not hasattr(packet, "boost_pads")
        or agent.index >= len(packet.players)
    ):
        if not getattr(agent, "_zolfy_packet_warned", False):
            packet_fields = (
                sorted(name for name in ("players", "match_info", "balls", "boost_pads")
                       if hasattr(packet, name))
                if packet is not None else []
            )
            print(
                f"[ZOLFY] expected RLBot v5 GamePacket fields "
                f"(players/match_info/balls/boost_pads); got "
                f"{type(packet).__name__}, fields={packet_fields}. Using Volt finder.",
                flush=True,
            )
            agent._zolfy_packet_warned = True
        return None
    if not DASH_LIBRARY.is_file():
        if not getattr(agent, "_zolfy_seed_warned", False):
            print(
                "[ZOLFY] missing upstream dashes.bin; run "
                "zolfy_shot\\fetch_dashes.ps1. Using Volt finder until installed.",
                flush=True,
            )
            agent._zolfy_seed_warned = True
        return None

    prediction = getattr(agent, "ball_prediction_struct", None)
    if prediction is None or not prediction.slices:
        return None

    try:
        world = _build_world(agent, _basic_state(agent, packet), packet)
        if world.kickoff or not world.ball or world.ball_now is None:
            return None

        brain = _brain(agent)
        me = Car(tuple(world.me.pos), tuple(world.me.vel), tuple(world.me.fwd),
                 world.me.boost, world.index)
        intercept, point, walled = brain.reach(me, world)
        if walled or intercept <= 0.0 or intercept > cap_:
            return None

        return zolfy_attack(
            float(packet.match_info.seconds_elapsed) + intercept,
            shot_type=shot_type,
        )
    except Exception as exc:
        if not getattr(agent, "_zolfy_adapter_warned", False):
            print(f"[ZOLFY] packet/state adapter failed; using Volt finder: {exc}", flush=True)
            agent._zolfy_adapter_warned = True
        return None


class _ZolfyRunner:
    """Volt-hosted equivalent of DashStriker.bot's queued worker loop."""

    def __init__(self, agent):
        if not DASH_LIBRARY.is_file():
            raise FileNotFoundError(
                "Zolfy's original dashes.bin is required. Run "
                "zolfy_shot\\fetch_dashes.ps1 before using the Zolfy attacker."
            )
        planner = Planner(THREADS, folder=UPSTREAM, known=True)
        self.pilot = Pilot(planner, evals=OPTIONS, micros=MICROS, dashes=True)
        self.brain = _brain(agent)
        self.contacts = Planner(1, folder=UPSTREAM, known=False)
        print("[ZOLFY] archived DashStriker planner initialized", flush=True)
        self.state_is_clear = False
        self.worker = ThreadPoolExecutor(1)
        self.frame = -1
        self.lag = 0
        self.votes = [0.0] * 4
        self.late = 0
        self.options = 0
        self.ticks = 0
        self.aim = (0.0, 0.0)
        self._paused = False
        self._was_navigation_dodging = False
        self.restart()

    def restart(self):
        self.queue = [Ctl(throttle=1.0) for _ in range(BLOCK)]
        self.sent = deque(maxlen=8)
        self.plan = None
        self.owed = 0
        self.air_ticks = 0
        self.slide = 0.0
        self.jump_ticks = 0
        self.was_dodging = False
        self._was_navigation_dodging = False
        self.since_dodge = 999
        self.dodge_dir = (1.0, 0.0)

    def grounded(self, me, s):
        if me.air_state == flat.AirState.OnGround:
            if 5 < self.since_dodge < 60:
                self.state_is_clear = True
            return True
        if self.state_is_clear or me.air_state != flat.AirState.Dodging or me.has_dodged:
            return False
        return self.contacts.grounded(s)

    def read(self, me, ticks):
        p, r, s = me.physics, me.physics.rotation, State()
        cp, sp = cos(r.pitch), sin(r.pitch)
        cy, sy = cos(r.yaw), sin(r.yaw)
        cr, sr = cos(r.roll), sin(r.roll)
        s.pos = F3(*_vec(p.location))
        s.vel = F3(*_vec(p.velocity))
        s.ang = F3(*_vec(p.angular_velocity))
        s.fwd = F3(cp * cy, cp * sy, sp)
        s.right = F3(cy * sp * sr - cr * sy, sy * sp * sr + cr * cy, -cp * sr)
        s.up = F3(-cr * cy * sp - sr * sy, -cr * sy * sp + sr * cy, cp * cr)
        s.boost = float(me.boost)
        s.jumping = int(me.air_state == flat.AirState.Jumping)
        s.flipping = int(me.air_state == flat.AirState.Dodging)
        s.jumped = int(me.has_jumped)
        s.double_jumped = int(me.has_double_jumped)
        s.flipped = int(me.has_dodged)
        s.flip_time = (me.dodge_elapsed + YOUNG / 120 if me.has_dodged else 0.0) if YOUNG else me.dodge_elapsed
        if me.has_jumped and not s.jumping:
            s.since_jump = (
                min(DODGE_WINDOW, max(0.0, DODGE_WINDOW - me.dodge_timeout))
                if me.dodge_timeout >= 0 else DODGE_WINDOW + 0.1
            )
        s.on_ground = int(self.grounded(me, s))

        self.air_ticks = min(self.air_ticks, 0) - ticks if s.on_ground else max(self.air_ticks, 0) + ticks
        s.air_ticks = self.air_ticks
        s.held = self.sent[-1 - self.lag].jump if len(self.sent) > self.lag else 0
        self.jump_ticks = self.jump_ticks + ticks if s.jumping else 30 if s.jumped else 0
        s.jump_ticks = self.jump_ticks

        used = self.sent[-1 - self.lag].handbrake if len(self.sent) > self.lag else 0
        self.slide = max(0.0, min(1.0, self.slide + ticks / 120 * (5.0 if used else -2.0)))
        s.handbrake = self.slide

        if s.flipping and not self.was_dodging:
            press = next((c for c in reversed(self.sent) if c.jump), None)
            if press is not None and (n := hypot(press.pitch, press.yaw + press.roll)) > 0.01:
                self.dodge_dir = (-press.pitch / n, (press.yaw + press.roll) / n)
        self.was_dodging = bool(s.flipping)
        s.flip_dir = F2(*getattr(self, "dodge_dir", (1.0, 0.0)))
        return s

    def measure_lag(self, me):
        if len(self.sent) < 5:
            return
        recent = [_key(c) for c in list(self.sent)[-5:]]
        if len(set(recent)) < 3:
            return
        used = _key(me.last_input)
        for lag in range(4):
            self.votes[lag] = 0.99 * self.votes[lag] + (recent[-1 - lag] == used)
        best = max(range(4), key=lambda i: self.votes[i])
        if best != self.lag and self.votes[best] > 1.5 * self.votes[self.lag] + 5:
            print(f"[ZOLFY] controller latency is {best} ticks", flush=True)
            self.lag = best

    def make_plan(
        self, world, pending, navigation_target=None,
        navigation_eager=False, navigation_kind="dash", navigation_radius=400.0,
        jump_aim=None,
    ):
        pilot = self.pilot
        pilot.queue = pending
        n = len(pending)
        if navigation_target is not None:
            # This is the same order type used by Zolfy's Brain for support,
            # boost-pad routes and repositioning. Pilot.dash() invokes the
            # archived native Planner; it chooses the actual hop/dodge/drive
            # sequence. Do not replace it with a hand-written dash controller.
            target = _vec(navigation_target)
            if navigation_kind == "hit":
                # Match DashStriker.bot.make_plan(): use the actual Zolfy
                # Brain.attack() order, not a synthetic Hit whose spot/touch/
                # waypoints all collapse onto Volt's navigation target.
                # Brain.attack supplies Zolfy's native approach geometry and
                # eager Hit; Pilot.think -> Pilot.hit -> Pilot.dash then runs
                # the original chain-dash movement path.
                me = Car(
                    tuple(world.me.pos), tuple(world.me.vel), tuple(world.me.fwd),
                    world.me.boost, world.index,
                )
                order = self.brain.attack(me, world, alone=False)
            else:
                # Non-attack navigation remains the native Zolfy Dash order.
                order = Dash(
                    [target, target, target],
                    radius=float(navigation_radius),
                    eager=bool(navigation_eager),
                )
        elif jump_aim is not None:
            if world.ball_now is None:
                raise RuntimeError("jump-shot search needs the live ball state")
            me = Car(
                tuple(world.me.pos), tuple(world.me.vel), tuple(world.me.fwd),
                world.me.boost, world.index,
            )
            # Keep Zolfy's real Brain.attack() order and approach geometry.
            # The jump search changes only the strike aim/deadline; Pilot.think()
            # still sends the native Hit through Hit -> Dash while it is outside
            # Zolfy's own eager-settle threshold.
            order = self.brain.attack(me, world, alone=False)
            strike = getattr(order, "strike", None)
            if strike is not None:
                strike.aim = ZolfyAim(*jump_aim[:9])
                strike.before = min(float(strike.before), float(jump_aim[9]))
        elif pilot.flight is not None:
            pilot.flight.time -= BLOCK / 120
            order = self.brain.follow(pilot.flight, world, pilot.flight.time)
        else:
            me = Car(tuple(world.me.pos), tuple(world.me.vel), tuple(world.me.fwd),
                    world.me.boost, world.index)
            # Volt has already elected the attacker. Do not run Zolfy's team
            # ranking or its solo-opponent retreat decision.
            order = self.brain.attack(me, world, alone=False)
        at = getattr(order, "points", None) or [
            getattr(order, "point", None) or order.spot
        ]
        self.aim = at[0][:2]
        if navigation_target is None and order.__class__.__name__ == "Dash" and getattr(order, "strike", None) is None:
            raise RuntimeError("Zolfy attack selected its wall-ball Dash; Volt wall-shot handling must own this case")
        pilot.think(world.me, order)
        new_controls = pilot.queue[n:]
        if navigation_target is not None and any(c.jump in (1, 2) for c in new_controls):
            print(
                f"[ZOLFY NAV PLAN] options={pilot.tried} "
                f"hop={sum(c.jump == 2 for c in new_controls)} "
                f"dodge={sum(c.jump == 1 for c in new_controls)} "
                f"target=({target[0]:.0f},{target[1]:.0f})",
                flush=True,
            )
        return new_controls

    def collect(self, wait=0.0):
        if self.plan is None:
            return
        try:
            new = self.plan.result(timeout=wait)
        except TimeoutError:
            return
        self.plan = None
        self.options = self.pilot.tried
        if self.pilot.micros:
            self.pilot.micros = int(
                max(MICROS * 0.4, self.pilot.micros * 0.8)
                if self.owed else min(MICROS, self.pilot.micros * 1.01 + 1)
            )
        self.queue += new[self.owed:]
        self.owed = 0

    def navigation_move_pending(self):
        """Whether a Zolfy dash/landing sequence is already committed to controls."""
        return bool(
            self.plan is not None
            or self.pilot.opening
            or self.pilot.turning
            or self._was_navigation_dodging
            or any(control.jump for control in self.queue[:BLOCK * 2])
        )

    def navigation_controls_queued(self):
        """True when an already-planned jump/dodge block can be drained without replanning."""
        return bool(
            self.plan is None
            and not self.pilot.opening
            and not self.pilot.turning
            and (
                self._was_navigation_dodging
                or any(control.jump for control in self.queue[:BLOCK * 2])
            )
        )

    def step_navigation(
        self, agent, target, eager=False, kind="dash", radius=400.0,
        continue_only=False,
    ):
        """Use Zolfy's original Dash/Hit order and queued Pilot/Planner loop."""
        return self.step(
            agent,
            navigation_target=_vec(target),
            navigation_eager=bool(eager),
            navigation_kind=kind,
            navigation_radius=radius,
            continue_only=continue_only,
        )

    def reset_for_jump_shot(self, agent):
        """Start a dedicated jump-shot search without inheriting an old attack queue."""
        if self.plan is not None:
            self.plan.result()
            self.plan = None
        self.restart()
        self.pilot.reset()
        self.state_is_clear = False
        packet = getattr(agent, "_zolfy_packet", None)
        if packet is not None:
            self.frame = packet.match_info.frame_num
        self._paused = False

    def pause(self, agent):
        """Discard this navigation queue when Volt changes to a protected routine."""
        if self._paused:
            return
        if self.plan is not None:
            try:
                self.plan.result()
            except Exception:
                pass
        self.restart()
        self.pilot.reset()
        self.state_is_clear = False
        packet = getattr(agent, "_zolfy_packet", None)
        if packet is not None:
            self.frame = packet.match_info.frame_num
        self._paused = True

    def step(
        self, agent, navigation_target=None, navigation_eager=False,
        navigation_kind="dash", navigation_radius=400.0, jump_aim=None,
        continue_only=False,
    ):
        self._paused = False
        packet = getattr(agent, "_zolfy_packet", None)
        if (
            flat is None
            or packet is None
            or not hasattr(packet, "players")
            or not hasattr(packet, "match_info")
            or not hasattr(packet, "balls")
            or not hasattr(packet, "boost_pads")
            or agent.index >= len(packet.players)
        ):
            raise RuntimeError("Zolfy attacker requires the RLBot v5 flat GamePacket")
        me = packet.players[agent.index]
        frame = packet.match_info.frame_num
        phase = packet.match_info.match_phase
        playing = (
            phase in (flat.MatchPhase.Active, flat.MatchPhase.Kickoff)
            and me.demolished_timeout < 0
        )
        ticks = frame - self.frame
        self.frame = frame

        # Match the archived DashStriker loop: tolerate packet/frame gaps up
        # to 30 ticks, consume skipped controls, and keep the dash combo alive.
        # Volt's explicit pause() handles controller handoffs.
        if not playing or ticks < 0 or ticks > 30:
            if self.plan is not None:
                self.plan.result()
            self.restart()
            self.pilot.reset()
            self.state_is_clear = False
            self.dodge_dir = (1.0, 0.0)
            return self.output(Ctl())

        if ticks == 0:
            return self.output(self.sent[-1]) if self.sent else self.output(Ctl())

        self.collect()
        if self.sent:
            skipped = self.queue[1:ticks]
            del self.queue[:ticks]
            self.sent.extend([self.sent[-1]] * (ticks - 1))
            press = next((c for c in skipped if c.jump), None)
            if press is not None and self.queue and not any(c.jump for c in self.queue[:2]):
                self.queue[0] = press
            self.measure_lag(me)

        self.since_dodge += ticks
        self.ticks += 1
        now = self.read(me, ticks)

        if not self.queue and self.plan is not None:
            self.collect(0.003)
        if self.plan is None and len(self.queue) <= BLOCK and not continue_only:
            pending = list(self.sent)[len(self.sent) - self.lag:] if self.lag else []
            world = _build_world(agent, now, packet)
            self.plan = self.worker.submit(
                self.make_plan,
                world,
                pending + self.queue,
                navigation_target,
                navigation_eager,
                navigation_kind,
                navigation_radius,
                jump_aim,
            )

        if self.queue:
            c = guard(self.queue[0], now, self.lag)
        else:
            self.late += 1
            self.owed += 1
            c = Ctl.from_buffer_copy(self.sent[-1]) if self.sent else Ctl(throttle=1.0)
            c.jump = 0

        self.sent.append(c)
        if navigation_target is not None and c.jump in (1, 2):
            print(
                f"[ZOLFY NAV INPUT] frame={frame} jump={c.jump} "
                f"boost={me.boost:.0f}",
                flush=True,
            )
        if navigation_target is not None and now.flipping and not getattr(self, "_was_navigation_dodging", False):
            print(
                f"[ZOLFY NAV CONFIRMED] frame={frame} air_state=Dodging "
                f"boost={me.boost:.0f}",
                flush=True,
            )
        self._was_navigation_dodging = bool(now.flipping)
        if c.jump == 1:
            self.since_dodge = 0
        return self.output(c)

    def close(self):
        if self.plan is not None:
            try:
                self.plan.result()
            except Exception:
                pass
        self.worker.shutdown(wait=True, cancel_futures=True)

    @staticmethod
    def output(c):
        return {
            "throttle": float(c.throttle),
            "steer": float(c.steer),
            "pitch": float(c.pitch),
            "yaw": float(c.yaw),
            "roll": float(c.roll),
            "jump": bool(c.jump),
            "boost": bool(c.boost),
            "handbrake": bool(c.handbrake),
        }


class zolfy_attack:
    """Shot-routine facade; planning and controls come from archived Zolfy."""
    def __init__(self, intercept_time, shot_type="SHOT_FOUND"):
        self.intercept_time = float(intercept_time)
        self.targets = None
        self.shot_type = shot_type
        self.fallback_factory = None

    def update(self, shot):
        self.intercept_time = shot.intercept_time
        self.targets = shot.targets
        self.shot_type = shot.shot_type
        self.fallback_factory = shot.fallback_factory

    def run(self, agent):
        try:
            runner = getattr(agent, "_zolfy_runner", None)
            if runner is None:
                runner = _ZolfyRunner(agent)
                agent._zolfy_runner = runner
            controls = runner.step(agent)
            for name, value in controls.items():
                setattr(agent.controller, name, value)
        except Exception as exc:
            print(f"[ZOLFY] planner failed; reverting this shot to Volt: {exc}", flush=True)
            agent._zolfy_disabled = True
            fallback = self.fallback_factory() if self.fallback_factory else None
            agent.pop()
            if fallback is not None:
                agent.push(fallback)


def _attach_fallback(candidate, factory):
    candidate.fallback_factory = factory
    return candidate

def _jump_search_runner(agent):
    """Use the same Pilot that owns Volt's Zolfy navigation queue.

    Creating a second runner or resetting the Pilot here discards an in-flight
    chain-dash opener/dodge and starts the jump search with a fresh drive queue.
    """
    runner = getattr(agent, "_zolfy_navigation_runner", None)
    if runner is None:
        runner = getattr(agent, "_zolfy_runner", None)
    if runner is None:
        runner = _ZolfyRunner(agent)
        packet = getattr(agent, "_zolfy_packet", None)
        if packet is not None:
            runner.frame = packet.match_info.frame_num - 1
    agent._zolfy_navigation_runner = runner
    return runner


class jump_shot:
    """Volt-selected jump intercept executed by Zolfy's physics-searching Pilot."""
    def __init__(self, intercept_time, targets=None, fallback_factory=None):
        self.intercept_time = float(intercept_time)
        self.targets = targets
        self.fallback_factory = fallback_factory
        self.started = False
        self.jumping = False
        self.finished = False
        self.last_log = -999.0

    def update(self, shot):
        self.intercept_time = float(shot.intercept_time)
        self.targets = getattr(shot, "targets", self.targets)

    def _aim(self, agent):
        if self.targets is not None:
            left, right = self.targets
            left = _vec(left)
            right = _vec(right)
            target_x = (left[0] + right[0]) * 0.5
            target_y = (left[1] + right[1]) * 0.5
            half = min(620.0, max(250.0, abs(right[0] - left[0]) * 0.5 - 80.0))
        else:
            goal = agent.foe_goal.location
            target_x, target_y, half = float(goal.x), float(goal.y), 500.0
        # fly=2 is the planner's explicit ground-jump mode: it searches jump
        # timing/hold/dodge and attitude, but never generates an aerial flight.
        return (
            target_x, target_y, half, 480.0, 4500.0, 700.0, 100.0, 1, 2,
            max(0.1, self.intercept_time - agent.time),
        )

    def run(self, agent):
        if self.finished:
            return
        if not agent.shooting:
            agent.shooting = True
        if self.intercept_time - agent.time < -0.65:
            self.finished = True
            agent.pop()
            agent.shooting = False
            agent.shot_weight = -1
            agent.shot_time = -1
            return
        try:
            runner = _jump_search_runner(agent)
            if not self.started:
                self.started = True
                print(
                    f"[ZOLFY JUMP SEARCH] start T={self.intercept_time - agent.time:.3f} "
                    f"target={self._aim(agent)[:3]}",
                    flush=True,
                )
            self.jumping = self.jumping or bool(agent.me.airborne)
            controls = runner.step(agent, jump_aim=self._aim(agent))
            for name, value in controls.items():
                setattr(agent.controller, name, value)
            # Tell Bot.get_output not to pause/reset this shared Pilot after
            # the routine has produced its controls for the current packet.
            agent._zolfy_jump_search_active = True
            if agent.time - self.last_log >= 0.5:
                self.last_log = agent.time
                print(
                    f"[ZOLFY JUMP SEARCH] T={self.intercept_time - agent.time:.3f} "
                    f"airborne={agent.me.airborne} boost={agent.me.boost:.0f} "
                    f"tried={runner.options}",
                    flush=True,
                )
        except Exception as exc:
            agent._zolfy_jump_search_active = False
            print(f"[ZOLFY JUMP SEARCH] failed; reverting to Volt jump shot: {exc}", flush=True)
            self.finished = True
            agent.pop()
            if self.fallback_factory is not None:
                agent.push(self.fallback_factory())
            elif agent.me.airborne:
                from util.routines import recovery
                agent.push(recovery())

def find_zolfy_jump_shot(agent, candidate):
    """Wrap Volt's reachable single-jump intercept in Zolfy's contact search."""
    if candidate.__class__.__name__ != "jump_shot":
        return candidate
    return jump_shot(
        candidate.intercept_time,
        getattr(candidate, "targets", None),
        fallback_factory=lambda: candidate,
    )
