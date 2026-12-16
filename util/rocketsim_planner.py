"""Bounded RocketSim rollout planner for Volt.

This module deliberately does not call Volt's legacy find_shot/find_any_shot
functions. It owns a reusable Soccar arena and evaluates complete simulated
approaches, contact modes, and post-contact ball trajectories.
"""
from __future__ import annotations

import math
import os
from pathlib import Path


BALL_RADIUS = 92.75
TICK_RATE = 120
ROLLOUT_SECONDS = 2.35
ROLLOUT_STRIDE = 1
REPLAN_INTERVAL = 0.20


def _clamp(value, low, high):
    return max(low, min(high, value))


def _xyz(value):
    return float(value.x), float(value.y), float(value.z)


def _distance(a, b):
    return math.sqrt(
        (a[0] - b[0]) ** 2
        + (a[1] - b[1]) ** 2
        + (a[2] - b[2]) ** 2
    )


def _sub(a, b):
    return a[0] - b[0], a[1] - b[1], a[2] - b[2]


def _add(a, b):
    return a[0] + b[0], a[1] + b[1], a[2] + b[2]


def _mul(a, scalar):
    return a[0] * scalar, a[1] * scalar, a[2] * scalar


def _dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _flat_normal(value):
    length = math.hypot(value[0], value[1])
    if length < 1e-6:
        return 0.0, 0.0, 0.0
    return value[0] / length, value[1] / length, 0.0


class RocketSimPlanner:
    """Search a small, bounded set of RocketSim control rollouts per replan."""

    def __init__(self):
        self.rs = None
        self.arena = None
        self.sim_cars = {}
        self.player_configs = {}
        self.roster_signature = None
        self.initialized_mesh_path = None
        self.last_plan_time = -999.0
        self.cached_plan = None
        self.last_error = None
        self._last_error_log = -999.0

    def _load(self, agent):
        try:
            import RocketSim as rs

            # Keep live teammates in the arena as moving bodies, but omit
            # opponents entirely so attacker selection has no enemy-distance
            # or enemy-collision gate.
            players = [agent.me, *agent.friends]
            roster_signature = (
                int(agent.me.index),
                tuple(sorted(int(player.index) for player in agent.friends)),
            )
            if self.arena is not None and roster_signature == self.roster_signature:
                return True
            if self.arena is not None:
                try:
                    self.arena.stop()
                except Exception:
                    pass
                self.arena = None
                self.sim_cars = {}
                self.player_configs = {}

            mesh_dir = Path(__file__).resolve().parent.parent / "collision_meshes"
            configured = os.environ.get("RS_COLLISION_MESHES")
            if configured:
                mesh_dir = Path(configured).expanduser().resolve()
            if not mesh_dir.is_dir():
                raise FileNotFoundError(
                    f"RocketSim collision meshes not found: {mesh_dir}"
                )

            if self.initialized_mesh_path != str(mesh_dir):
                rs.init(str(mesh_dir))
                self.initialized_mesh_path = str(mesh_dir)
            arena = rs.Arena(rs.GameMode.SOCCAR, tick_rate=float(TICK_RATE))
            # Start from the arena's game-mode defaults, then mirror the
            # live match mutators without discarding unrelated defaults.
            mutators = arena.get_mutator_config()
            mutators.gravity = rs.Vec(0.0, 0.0, float(agent.gravity.z))
            mutators.boost_accel_ground = float(agent.boost_accel)
            mutators.boost_accel_air = float(agent.boost_accel)
            if agent.boost_amount == "unlimited":
                mutators.boost_used_per_second = 0.0
            arena.set_mutator_config(mutators)

            # The elected attacker deliberately ignores opponent distance;
            # keep opponents out of the search arena as well.
            configs = {}
            sim_cars = {}

            for player in players:
                team = rs.Team.BLUE if int(agent.team) == 0 else rs.Team.ORANGE

                hitbox = player.hitbox
                config = rs.CarConfig(
                    template=rs.CarConfig.OCTANE,
                    hitbox_size=rs.Vec(
                        float(hitbox.length),
                        float(hitbox.width),
                        float(hitbox.height),
                    ),
                    hitbox_pos_offset=rs.Vec(*_xyz(hitbox.offset)),
                )
                sim_car = arena.add_car(team, config=config)
                configs[player.index] = (player, sim_car, config)
                sim_cars[player.index] = sim_car

            self.rs = rs
            self.arena = arena
            self.sim_cars = sim_cars
            self.player_configs = configs
            self.roster_signature = roster_signature
            return True

        except Exception as exc:
            self.last_error = f"{type(exc).__name__}: {exc}"
            if agent.time - self._last_error_log >= 2.0:
                self._last_error_log = agent.time
                print(f"[ROCKETSIM] unavailable: {self.last_error}", flush=True)
            return False

    def _car_state(self, player):
        rs = self.rs
        state = rs.CarState()
        state.pos = rs.Vec(*_xyz(player.location))
        state.vel = rs.Vec(*_xyz(player.velocity))
        state.ang_vel = rs.Vec(*_xyz(player.angular_velocity))
        state.rot_mat = rs.RotMat(
            rs.Vec(*_xyz(player.forward)),
            rs.Vec(*_xyz(player.right)),
            rs.Vec(*_xyz(player.up)),
        )
        state.boost = float(player.boost)

        # These are RocketSim state fields; set only fields exposed by the
        # installed binding version so minor API differences fail safely.
        wall_contact = (
            abs(player.up.x) > 0.35 and abs(player.location.x) > 3400
        ) or (
            abs(player.up.y) > 0.35 and abs(player.location.y) > 4700
        )
        world_contact = not bool(player.airborne) or wall_contact
        optional = {
            "is_on_ground": not bool(player.airborne),
            "has_contact": world_contact,
            "contact_normal": rs.Vec(*_xyz(player.up)),
            "has_jumped": bool(getattr(player, "has_jumped", False)),
            "has_double_jumped": bool(getattr(player, "has_double_jumped", False)),
            "has_flipped": bool(getattr(player, "has_dodged", False)),
        }
        for name, value in optional.items():
            if hasattr(state, name):
                try:
                    setattr(state, name, value)
                except (AttributeError, TypeError):
                    # Bindings can expose read-only derived state fields.
                    pass
        return state

    def _reset(self, agent):
        for index, (player, sim_car, _config) in self.player_configs.items():
            state = self._car_state(player)
            if agent.boost_amount == "unlimited":
                state.boost = 100.0
            elif agent.boost_amount == "no boost":
                state.boost = 0.0
            sim_car.set_state(state)
            sim_car.set_controls(self.rs.CarControls())

        ball_state = self.rs.BallState()
        ball_state.pos = self.rs.Vec(*_xyz(agent.ball.location))
        ball_state.vel = self.rs.Vec(*_xyz(agent.ball.velocity))
        self.arena.ball.set_state(ball_state)

    def _goal_data(self, agent):
        goal = _xyz(agent.foe_goal.location)
        left = _xyz(agent.foe_goal.left_post)
        right = _xyz(agent.foe_goal.right_post)
        return goal, min(left[0], right[0]), max(left[0], right[0])

    def _contact_target(self, agent, ball_pos, mode, approach_side):
        goal, _left, _right = self._goal_data(agent)
        direction = _flat_normal(_sub(goal, ball_pos))
        if direction == (0.0, 0.0, 0.0):
            direction = (0.0, -1.0 if int(agent.team) == 0 else 1.0, 0.0)

        lateral = (-direction[1], direction[0], 0.0)
        standoff = max(145.0, float(agent.me.hitbox.length) * 0.5 + BALL_RADIUS + 28.0)
        side_offset = _mul(lateral, approach_side * 95.0)

        if mode == "wall":
            if abs(ball_pos[0]) > 3650.0:
                wall_side = 1.0 if ball_pos[0] >= 0 else -1.0
                target = (
                    wall_side * (4096.0 - 45.0),
                    ball_pos[1] - direction[1] * standoff + side_offset[1],
                    max(17.0, ball_pos[2] - 65.0),
                )
            else:
                wall_side = 1.0 if ball_pos[1] >= 0 else -1.0
                target = (
                    ball_pos[0] - direction[0] * standoff + side_offset[0],
                    wall_side * (5120.0 - 45.0),
                    max(17.0, ball_pos[2] - 65.0),
                )
        else:
            target = _add(ball_pos, _mul(direction, -standoff))
            target = _add(target, side_offset)
            if mode in ("aerial", "double_jump"):
                target = (target[0], target[1], max(17.0, ball_pos[2] - 105.0))
            else:
                target = (target[0], target[1], 17.0)

        return target, direction

    def _controls(self, sim_car, target, ball_pos, mode, tick, state):
        rs = self.rs
        car_state = sim_car.get_state()
        car_pos = _xyz(car_state.pos)
        car_vel = _xyz(car_state.vel)
        forward = _xyz(sim_car.get_forward_dir())
        to_target = _sub(target, car_pos)
        flat_target = _flat_normal(to_target)
        flat_forward = _flat_normal(forward)

        if mode == "wall":
            up = _xyz(sim_car.get_up_dir())
            attached_wall = abs(up[0]) > 0.35 or abs(up[1]) > 0.35
            if attached_wall:
                up = _mul(up, 1.0 / max(1e-6, math.sqrt(_dot(up, up))))
                target_tangent = _sub(to_target, _mul(up, _dot(to_target, up)))
                forward_tangent = _sub(forward, _mul(up, _dot(forward, up)))
                target_length = math.sqrt(_dot(target_tangent, target_tangent))
                forward_length = math.sqrt(_dot(forward_tangent, forward_tangent))
                if target_length > 1e-6 and forward_length > 1e-6:
                    target_tangent = _mul(target_tangent, 1.0 / target_length)
                    forward_tangent = _mul(forward_tangent, 1.0 / forward_length)
                    cross_vector = (
                        forward_tangent[1] * target_tangent[2] - forward_tangent[2] * target_tangent[1],
                        forward_tangent[2] * target_tangent[0] - forward_tangent[0] * target_tangent[2],
                        forward_tangent[0] * target_tangent[1] - forward_tangent[1] * target_tangent[0],
                    )
                    cross = _dot(up, cross_vector)
                    dot = _clamp(_dot(forward_tangent, target_tangent), -1.0, 1.0)
                    yaw_error = math.atan2(cross, dot)
                else:
                    yaw_error = 0.0
            else:
                cross = flat_forward[0] * flat_target[1] - flat_forward[1] * flat_target[0]
                dot = _clamp(_dot(flat_forward, flat_target), -1.0, 1.0)
                yaw_error = math.atan2(cross, dot)
        else:
            cross = flat_forward[0] * flat_target[1] - flat_forward[1] * flat_target[0]
            dot = _clamp(_dot(flat_forward, flat_target), -1.0, 1.0)
            yaw_error = math.atan2(cross, dot)
        distance = _distance(car_pos, target)
        speed = math.sqrt(_dot(car_vel, car_vel))

        controls = rs.CarControls()
        controls.steer = _clamp(yaw_error * 2.15, -1.0, 1.0)
        controls.throttle = -1.0 if abs(yaw_error) > 2.25 and speed < 700 else 1.0
        controls.handbrake = abs(yaw_error) > 1.25 and speed > 650
        controls.boost = (
            controls.throttle > 0
            and abs(yaw_error) < 0.48
            and speed < 2250
            and float(car_state.boost) > 1
        )

        height_delta = ball_pos[2] - car_pos[2]
        jump_start = state["jump_start"]
        if mode in ("jump", "double_jump", "aerial") and jump_start is None:
            trigger_distance = 420.0 if mode != "jump" else 360.0
            if distance < trigger_distance and height_delta > 85.0:
                state["jump_start"] = tick
                jump_start = tick

        if mode == "wall" and jump_start is None:
            up = _xyz(sim_car.get_up_dir())
            attached_to_wall = abs(up[0]) > 0.35 or abs(up[1]) > 0.35
            if attached_to_wall and distance < 300 and height_delta > 100:
                state["jump_start"] = tick
                jump_start = tick

        if jump_start is not None:
            elapsed = tick - jump_start
            if elapsed < 24:
                controls.jump = True
            elif mode in ("double_jump", "aerial", "wall") and 27 <= elapsed < 30:
                controls.jump = True

            if mode == "jump" and state["dodge_start"] is None:
                if elapsed >= 27 and distance < 215 and abs(yaw_error) < 0.65:
                    state["dodge_start"] = tick

            dodge_start = state["dodge_start"]
            if dodge_start is not None and tick - dodge_start < 3:
                controls.jump = True
                controls.pitch = -1.0

            if mode in ("double_jump", "aerial", "wall") and elapsed >= 30:
                elevation = math.atan2(to_target[2], max(1.0, math.hypot(to_target[0], to_target[1])))
                controls.pitch = _clamp(elevation * 1.8, -1.0, 1.0)
                controls.yaw = _clamp(yaw_error * 1.8, -1.0, 1.0)
                controls.boost = float(car_state.boost) > 1 and abs(yaw_error) < 0.8

        return controls

    def _score_contact(self, agent, ball_state, contact_time, mode):
        ball_pos = _xyz(ball_state.pos)
        ball_vel = _xyz(ball_state.vel)
        goal, left_x, right_x = self._goal_data(agent)
        goal_dir = _flat_normal(_sub(goal, ball_pos))
        toward_goal = _dot(ball_vel, goal_dir)

        if toward_goal <= 100:
            return -1e9

        goal_y = goal[1]
        if abs(ball_vel[1]) < 1e-5:
            return -1e9
        travel_time = (goal_y - ball_pos[1]) / ball_vel[1]
        on_target = False
        goal_error = 5000.0
        if 0.0 < travel_time < 6.0:
            gravity = float(agent.gravity.z)
            x_at_goal = ball_pos[0] + ball_vel[0] * travel_time
            z_at_goal = (
                ball_pos[2]
                + ball_vel[2] * travel_time
                + 0.5 * gravity * travel_time * travel_time
            )
            goal_error = math.hypot(
                max(left_x - x_at_goal, 0.0, x_at_goal - right_x),
                max(92.75 - z_at_goal, 0.0, z_at_goal - 642.0),
            )
            on_target = (
                left_x + 35.0 <= x_at_goal <= right_x - 35.0
                and 110.0 <= z_at_goal <= 620.0
            )

        complexity_penalty = {
            "ground": 0.0,
            "jump": 4.0,
            "double_jump": 9.0,
            "aerial": 13.0,
            "wall": 7.0,
        }[mode]
        boost_penalty = max(0.0, 20.0 - float(agent.me.boost)) * 0.7 if mode in ("double_jump", "aerial") else 0.0
        score = toward_goal * 0.035 - contact_time * 18.0
        score -= complexity_penalty + boost_penalty
        score += 160.0 if on_target else max(-180.0, 100.0 - goal_error * 0.035)
        return score

    def _rollout(self, agent, mode, approach_side):
        self._reset(agent)
        own = self.sim_cars[agent.me.index]
        state = {"jump_start": None, "dodge_start": None}
        touched = False
        contact_tick = None
        contact_ball_state = None
        previous_ball_velocity = _xyz(self.arena.ball.get_state().vel)
        max_ticks = int(ROLLOUT_SECONDS * TICK_RATE)

        for tick in range(0, max_ticks, ROLLOUT_STRIDE):
            ball_state = self.arena.ball.get_state()
            ball_pos = _xyz(ball_state.pos)
            target, _direction = self._contact_target(
                agent, ball_pos, mode, approach_side
            )

            for index, sim_car in self.sim_cars.items():
                if index == agent.me.index:
                    sim_car.set_controls(
                        self._controls(own, target, ball_pos, mode, tick, state)
                    )
                else:
                    sim_car.set_controls(self.rs.CarControls())

            self.arena.step(ROLLOUT_STRIDE)
            current_ball = self.arena.ball.get_state()
            current_velocity = _xyz(current_ball.vel)
            own_pos = _xyz(own.get_state().pos)
            current_ball_pos = _xyz(current_ball.pos)
            velocity_change = _distance(current_velocity, previous_ball_velocity)
            separation = _distance(current_ball_pos, own_pos)

            if not touched and separation < 255.0 and velocity_change > 45.0:
                touched = True
                contact_tick = tick + ROLLOUT_STRIDE
                contact_ball_state = current_ball
                break

            previous_ball_velocity = current_velocity

        if not touched:
            return None

        # Let the simulated ball travel after contact without further steering.
        for sim_car in self.sim_cars.values():
            sim_car.set_controls(self.rs.CarControls())
        self.arena.step(int(0.45 * TICK_RATE))

        contact_time = contact_tick / TICK_RATE
        score = self._score_contact(
            agent,
            self.arena.ball.get_state(),
            contact_time,
            mode,
        )
        if score <= -1e8:
            return None

        contact_pos = _xyz(contact_ball_state.pos)

        return {
            "mode": mode,
            "approach_side": approach_side,
            "intercept_time": float(agent.time) + contact_time,
            "contact_time": contact_time,
            "contact_position": contact_pos,
            "score": score,
        }

    def find_plan(self, agent):
        """Return the highest-scoring simulated contact plan, or None."""
        if not self._load(agent):
            return None

        if agent.time - self.last_plan_time < REPLAN_INTERVAL:
            if self.cached_plan is None:
                return None
            cached = dict(self.cached_plan)
            cached["intercept_time"] = agent.time + cached["contact_time"]
            return cached

        self.last_plan_time = agent.time
        try:
            ball = _xyz(agent.ball.location)
            goal_y = float(agent.foe_goal.location.y)
            near_wall = (
                abs(ball[0]) > 3650.0
                or (
                    abs(ball[1]) > 4700.0
                    and ball[1] * goal_y > 0
                    and not (abs(ball[0]) < 900.0 and ball[2] < 700.0)
                )
            )

            modes = ["ground", "jump", "double_jump", "aerial"]
            if near_wall:
                modes.append("wall")

            candidates = []
            for mode in modes:
                if mode == "ground" and ball[2] > 260.0:
                    continue
                if mode == "jump" and ball[2] > 620.0:
                    continue
                if mode == "double_jump" and (ball[2] < 180.0 or ball[2] > 1150.0):
                    continue
                if mode == "aerial" and (ball[2] < 260.0 or agent.me.boost < 8):
                    continue
                # Keep low balls that are genuinely climbing/settled on
                # a wall eligible; reject only floor-height wall candidates.
                if mode == "wall" and ball[2] < 105.0:
                    continue

                # Compare centre and both lateral approaches for every
                # floor-contact family; wall contact stays surface-normal based.
                sides = (0,) if mode == "wall" else (0, -1, 1)
                for approach_side in sides:
                    candidate = self._rollout(agent, mode, approach_side)
                    if candidate is not None:
                        candidates.append(candidate)

            self.cached_plan = (
                max(candidates, key=lambda item: item["score"])
                if candidates
                else None
            )
            if self.cached_plan is not None:
                chosen = self.cached_plan
                print(
                    f"[ROCKETSIM PLAN] mode={chosen['mode']} "
                    f"side={chosen['approach_side']} "
                    f"contact={chosen['contact_time']:.2f}s "
                    f"score={chosen['score']:.1f}",
                    flush=True,
                )
                result = dict(chosen)
                result["intercept_time"] = agent.time + result["contact_time"]
                return result
            return None

        except Exception as exc:
            self.last_error = f"{type(exc).__name__}: {exc}"
            if agent.time - self._last_error_log >= 2.0:
                self._last_error_log = agent.time
                print(f"[ROCKETSIM] rollout failed: {self.last_error}", flush=True)
            self.cached_plan = None
            return None
