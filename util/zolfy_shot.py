"""Volt adapter for Zolfy's RocketSim touch search.

The native crate contains Zolfy's shot.rs search and only the simulator scaffolding
it needs. It does not import Volt's old planner or Zolfy's chain-dash planner.
"""
from __future__ import annotations

import ctypes as ct
import math
import os
from pathlib import Path

BLOCK = 4
STRIKE_FROM = 2400.0
FLY_FROM = 3600.0
STRIKE_OPTIONS = 110
KEEP_OPTIONS = 40
MICROS = 14_000
GOAL_HALF = 620.0
GOAL_TOP = 480.0
POWER = 4500.0
HURRY = 700.0
LEAP = 150.0

_F3 = ct.c_float * 3
_F2 = ct.c_float * 2


class _Ctl(ct.Structure):
    _fields_ = [(n, ct.c_float) for n in ("throttle", "steer", "pitch", "yaw", "roll")] + [
        (n, ct.c_int) for n in ("jump", "boost", "handbrake")
    ]


class _State(ct.Structure):
    _fields_ = [(n, _F3) for n in ("pos", "vel", "fwd", "right", "up", "ang")] + [
        ("boost", ct.c_float), ("flip_time", ct.c_float), ("flip_dir", _F2),
        ("since_jump", ct.c_float), ("handbrake", ct.c_float),
    ] + [(n, ct.c_int) for n in (
        "on_ground", "jumping", "jumped", "double_jumped", "flipped",
        "flipping", "wheels", "air_ticks", "held", "jump_ticks",
    )]


class _Aim(ct.Structure):
    _fields_ = [(n, ct.c_float) for n in ("x", "y", "half", "top", "speed", "hurry", "leap")] + [
        ("boost", ct.c_int), ("fly", ct.c_int)
    ]


class _Touch:
    __slots__ = ("block", "score", "vel", "miss", "flight", "time")

    def __init__(self, block, info):
        self.block = block
        self.score = float(info[0])
        self.vel = tuple(float(info[i]) for i in range(2, 5))
        self.miss = float(info[5])
        self.flight = info[6] > 0
        self.time = float(info[1]) if info[1] >= 0 else None


class _NativePlanner:
    def __init__(self, root: Path, seed: int):
        dll_name = "zolfy_shot.dll" if os.name == "nt" else "libzolfy_shot.so"
        dll = root / "zolfy_shot" / "target" / "release" / dll_name
        if not dll.is_file():
            raise FileNotFoundError(
                f"{dll} is missing; build with cargo build --release --manifest-path zolfy_shot/Cargo.toml"
            )
        meshes = root / "collision_meshes"
        if not (meshes / "soccar" / "mesh_0.cmf").is_file():
            raise FileNotFoundError(f"RocketSim collision meshes not found at {meshes / 'soccar'}")

        self.lib = ct.CDLL(str(dll))
        self.lib.cd_new.restype = ct.c_void_p
        self.lib.cd_new.argtypes = [ct.c_char_p, ct.c_int, ct.c_uint64]
        self.lib.cd_free.restype = None
        self.lib.cd_free.argtypes = [ct.c_void_p]
        self.lib.cd_reset_touch.restype = None
        self.lib.cd_reset_touch.argtypes = [ct.c_void_p]
        self.lib.cd_touch.restype = ct.c_int
        self.lib.cd_touch.argtypes = [
            ct.c_void_p, ct.POINTER(_State), ct.POINTER(ct.c_float),
            ct.POINTER(_Ctl), ct.c_int, ct.POINTER(_Aim), ct.c_int,
            ct.c_int64, ct.c_int, ct.POINTER(_Ctl), ct.POINTER(_State),
            ct.POINTER(ct.c_float),
        ]
        self.handle = self.lib.cd_new(str(meshes).encode("utf-8"), 1, seed)
        if not self.handle:
            raise RuntimeError("Zolfy RocketSim planner could not initialise")
        self.predicted = _State()
        # A non-null pointer is required by Rust even when n_queued is zero.
        self.empty_queue = (_Ctl * 1)()

    def reset(self):
        self.lib.cd_reset_touch(self.handle)

    def close(self):
        if self.handle:
            self.lib.cd_free(self.handle)
            self.handle = None

    def touch(self, state, ball, aim, keep, evals):
        block = (_Ctl * BLOCK)()
        info = (ct.c_float * 7)()
        self.lib.cd_touch(
            self.handle, ct.byref(state), (ct.c_float * 9)(*ball),
            self.empty_queue, 0, ct.byref(aim), int(keep), MICROS, evals,
            block, ct.byref(self.predicted), info,
        )
        return _Touch(block, info)


def _xyz(value):
    if value is None:
        return (0.0, 0.0, 0.0)
    if hasattr(value, "x"):
        return (float(value.x), float(value.y), float(value.z))
    if len(value) == 2:
        return (float(value[0]), float(value[1]), 0.0)
    return (float(value[0]), float(value[1]), float(value[2]))


def _read(obj, names, default=None):
    for name in names:
        try:
            value = getattr(obj, name)
            if callable(value):
                value = value()
            if value is not None:
                return value
        except (AttributeError, TypeError, ValueError):
            pass
    return default


def _cross(a, b):
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def _vector_attr(obj, names, fallback):
    value = _read(obj, names)
    return _xyz(value) if value is not None else fallback


class _ZolfyShotController:
    """Keep Volt's approach routine, then hand the final touch to Zolfy's search."""

    def __init__(self, base_run, targets):
        self.base_run = base_run
        self.targets = targets
        self.native = None
        self.native_error_logged = False
        self.active = False
        self.keep = False
        self.block = []
        self.block_index = 0
        self.expected_contact = None
        self.previous_ball_velocity = None
        self.pre_touch_velocity = None
        self.last_game_time = None
        self.was_airborne = False
        self.air_ticks = -3
        self.jump_started = None
        self.flip_started = None
        self.jump_ticks = 0
        self.has_jumped = False
        self.has_double_jumped = False
        self.has_flipped = False
        self.flip_dir = (0.0, 0.0)
        self.last_jump = False
        self.contact_label = None
        self.contact_point = None
        self.contact_normal = None
        self.contact_approach_target = None

    def _planner(self, agent):
        if self.native is not None:
            return self.native
        shared = getattr(agent, "_zolfy_shot_native", None)
        if shared is not None:
            self.native = shared
            return shared
        root = Path(__file__).resolve().parents[1]
        try:
            self.native = _NativePlanner(root, int(getattr(agent, "index", 0)) + 1)
            try:
                agent._zolfy_shot_native = self.native
            except Exception:
                pass
        except Exception as exc:
            if not self.native_error_logged:
                print(f"[ZOLFY SHOT] native planner unavailable: {exc}", flush=True)
                self.native_error_logged = True
            return None
        return self.native

    def _state(self, agent):
        me = agent.me
        raw = None
        try:
            raw = me.get_raw(agent)
        except Exception:
            pass

        now = float(agent.time)
        if self.last_game_time is not None and now < self.last_game_time:
            self.air_ticks = -3
            self.was_airborne = False
            self.jump_started = self.flip_started = None
            self.jump_ticks = 0
            self.has_jumped = self.has_double_jumped = self.has_flipped = False
            self.flip_dir = (0.0, 0.0)
            self.last_jump = False
            self.keep = False
            self.block = []
            self.expected_contact = None
            if self.native is not None:
                self.native.reset()
        steps = 1 if self.last_game_time is None else max(
            1, min(8, round((now - self.last_game_time) * 120))
        )
        self.last_game_time = now

        airborne = bool(me.airborne)
        if airborne:
            self.air_ticks = max(0, self.air_ticks) + steps
            if not self.was_airborne and self.jump_started is None:
                self.jump_started = now
        else:
            self.air_ticks = max(-3, min(0, self.air_ticks) - steps)
            self.jump_started = None
            self.flip_started = None
            self.jump_ticks = 0
            self.has_jumped = self.has_double_jumped = self.has_flipped = False
            self.flip_dir = (0.0, 0.0)
        self.was_airborne = airborne

        position = _xyz(me.location)
        velocity = _xyz(me.velocity)
        forward = _vector_attr(me, ("forward",), (1.0, 0.0, 0.0))
        up = _vector_attr(me, ("up",), (0.0, 0.0, 1.0))
        right = _vector_attr(me, ("right",), _cross(up, forward))
        angular = _vector_attr(me, ("angular_velocity",), (0.0, 0.0, 0.0))

        jumped = bool(_read(raw, ("has_jumped", "jumped"), self.has_jumped or airborne))
        double_jumped = bool(_read(raw, ("has_double_jumped", "double_jumped"), self.has_double_jumped))
        flipped = bool(_read(raw, ("has_flipped", "flipped"), self.has_flipped))
        flipping_default = self.flip_started is not None and now - self.flip_started < 0.65
        flipping = bool(_read(raw, ("is_flipping", "flipping"), flipping_default))
        flip_time = float(_read(
            raw, ("flip_time",),
            max(0.0, now - self.flip_started) if self.flip_started is not None else 0.0
        ))
        since_jump = float(_read(
            raw, ("air_time_since_jump", "since_jump"),
            max(0.0, now - self.jump_started) if self.jump_started is not None else 99.0
        ))
        flip_torque = _vector_attr(raw, ("flip_rel_torque", "flip_torque"), (-self.flip_dir[1], self.flip_dir[0], 0.0))
        handbrake = float(_read(raw, ("handbrake_val", "handbrake"), 0.0))
        jumping = bool(_read(raw, ("is_jumping", "jumping"), self.last_jump and not airborne))
        # RocketSim reconstructs wheel contacts from the collision mesh and on_ground flag.
        wheels = 0 if airborne else 4
        on_ground = bool(_read(raw, ("is_on_ground", "on_ground"), not airborne))

        return _State(
            pos=_F3(*position), vel=_F3(*velocity), fwd=_F3(*forward),
            right=_F3(*right), up=_F3(*up), ang=_F3(*angular),
            boost=float(me.boost), flip_time=flip_time,
            flip_dir=_F2(flip_torque[1], -flip_torque[0]),
            since_jump=since_jump, handbrake=handbrake,
            on_ground=int(on_ground), jumping=int(jumping), jumped=int(jumped),
            double_jumped=int(double_jumped), flipped=int(flipped), flipping=int(flipping),
            wheels=wheels, air_ticks=self.air_ticks, held=int(self.last_jump),
            jump_ticks=self.jump_ticks,
        ), position, velocity, up

    def _record_control(self, agent, control):
        jump = bool(control.jump)
        if jump and not self.last_jump:
            if not agent.me.airborne and not self.has_jumped:
                self.has_jumped = True
                self.jump_started = float(agent.time)
                self.jump_ticks = 1
            elif self.has_jumped:
                self.has_double_jumped = True
                self.has_flipped = True
                self.flip_started = float(agent.time)
                self.flip_dir = (float(control.yaw), -float(control.pitch))
        elif jump and self.has_jumped:
            self.jump_ticks += 1
        self.last_jump = jump

    def _aim(self, agent, fly):
        if self.targets and len(self.targets) >= 2:
            a, b = _xyz(self.targets[0]), _xyz(self.targets[1])
            x, y = (a[0] + b[0]) * 0.5, (a[1] + b[1]) * 0.5
        else:
            goal = agent.foe_goal.location
            x, y = float(goal.x), float(goal.y)
        return _Aim(x, y, GOAL_HALF, GOAL_TOP, POWER, HURRY, LEAP, 3, int(fly))

    def _ball(self, agent):
        p = _xyz(agent.ball.location)
        v = _xyz(agent.ball.velocity)
        spin = _vector_attr(agent.ball, ("angular_velocity", "spin"), (0.0, 0.0, 0.0))
        return (*p, *v, *spin), p, v

    def _apply(self, agent, control):
        c = agent.controller
        c.throttle = float(control.throttle)
        c.steer = float(control.steer)
        c.pitch = float(control.pitch)
        c.yaw = float(control.yaw)
        c.roll = float(control.roll)
        c.jump = bool(control.jump)
        c.boost = bool(control.boost)
        c.handbrake = bool(control.handbrake)
        self._record_control(agent, control)

    def run(self, agent):
        state, car_pos, _car_vel, car_up = self._state(agent)
        ball, ball_pos, ball_vel = self._ball(agent)

        if self.expected_contact is not None and float(agent.time) > self.expected_contact + 0.10:
            touched = math.dist(ball_vel, self.pre_touch_velocity or ball_vel) > 250.0
            self.block = []
            self.expected_contact = None
            self.pre_touch_velocity = None
            if touched:
                agent.pop()
                return
            self.active = False
            self.keep = False

        fly = ball_pos[2] > 300.0
        if not fly:
            prediction = getattr(agent, "ball_prediction_struct", None)
            slices = getattr(prediction, "slices", ()) if prediction is not None else ()
            for sl in slices:
                if sl.game_seconds > agent.time + 2.0:
                    break
                if sl.physics.location.z > 300.0:
                    fly = True
                    break

        if not self.active:
            distance = math.dist(car_pos, ball_pos)
            limit = FLY_FROM if fly else STRIKE_FROM
            if agent.me.airborne or car_pos[2] > 200.0 or car_up[2] < 0.3 or distance > limit:
                self.base_run(agent)
                self.previous_ball_velocity = ball_vel
                return
            if self._planner(agent) is None:
                self.base_run(agent)
                self.previous_ball_velocity = ball_vel
                return
            self.active = True

        if not self.block:
            planner = self._planner(agent)
            if planner is None:
                self.active = False
                self.base_run(agent)
                self.previous_ball_velocity = ball_vel
                return
            aim = self._aim(agent, fly)
            touch = planner.touch(
                state, ball, aim, self.keep,
                STRIKE_OPTIONS if not self.keep else KEEP_OPTIONS,
            )

            # Zolfy's FLY_LEAST rule: if the selected flight would meet a
            # predicted ball below 280 uu, repeat the search without flight.
            if touch.time is not None and touch.flight and fly:
                prediction = getattr(agent, "ball_prediction_struct", None)
                slices = getattr(prediction, "slices", ()) if prediction is not None else ()
                target_time = float(agent.time) + touch.time
                nearest = min(
                    slices,
                    key=lambda sl: abs(sl.game_seconds - target_time),
                    default=None,
                )
                if nearest is not None:
                    contact_height = float(nearest.physics.location.z)
                else:
                    contact_height = ball_pos[2] + ball_vel[2] * touch.time - 325.0 * touch.time * touch.time
                if contact_height < 280.0:
                    touch = planner.touch(
                        state, ball, self._aim(agent, False), False,
                        STRIKE_OPTIONS,
                    )

            team_side = 1 if agent.team == 0 else -1
            least = 400.0 if ball_pos[1] * team_side > 0 else -300.0
            if touch.time is None or touch.score < least:
                self.active = False
                self.keep = False
                self.base_run(agent)
                self.previous_ball_velocity = ball_vel
                return
            self.keep = True
            self.block = list(touch.block)
            self.block_index = 0
            self.expected_contact = float(agent.time) + touch.time
            self.pre_touch_velocity = ball_vel

        control = self.block[self.block_index]
        self.block_index += 1
        if self.block_index >= BLOCK:
            self.block = []
            self.block_index = 0
        self._apply(agent, control)
        self.previous_ball_velocity = ball_vel


def install_zolfy_shot(routine, targets):
    """Patch the selected Volt routine in place, preserving its class and stack identity."""
    if getattr(routine, "_zolfy_shot_installed", False):
        return routine
    controller = _ZolfyShotController(routine.run, targets)

    def run_with_zolfy(agent):
        controller.run(agent)

    routine.run = run_with_zolfy
    routine._zolfy_shot_controller = controller
    routine._zolfy_shot_installed = True
    return routine
