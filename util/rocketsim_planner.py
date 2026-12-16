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


def _sign(value):
    return -1 if value < 0 else 1 if value > 0 else 0


def _steer_pd(angle, rate):
    # Exact Volt utils.steerPD curve.
    return _clamp(((35.0 * (angle + rate)) ** 3) / 10.0, -1.0, 1.0)


def _curvature(speed):
    speed = abs(speed)
    if 0 <= speed < 500:
        return 0.0069 - 5.84e-6 * speed
    if 500 <= speed < 1000:
        return 0.00561 - 3.26e-6 * speed
    if 1000 <= speed < 1500:
        return 0.0043 - 1.95e-6 * speed
    if 1500 <= speed < 1750:
        return 0.003025 - 1.1e-7 * speed
    if 1750 <= speed < 2500:
        return 0.0018 - 0.4e-7 * speed
    return 0.0


def _throttle_acceleration(speed):
    speed = abs(speed)
    if speed >= 1410:
        return 0.0
    if speed < 1400:
        return (-36.0 / 35.0) * speed + 1600.0
    return -16.0 * (speed - 1400.0) + 160.0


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
        self.last_refine_time = -999.0
        self.cached_plan = None
        self.cached_candidate = None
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
        forward = _xyz(player.forward)
        right = _xyz(player.right)
        up = _xyz(player.up)
        # Volt stores car angular velocity in local coordinates; RocketSim's
        # rigid-body CarState expects world coordinates.
        local_angular_velocity = _xyz(player.angular_velocity)
        world_angular_velocity = _add(
            _add(
                _mul(forward, local_angular_velocity[0]),
                _mul(right, local_angular_velocity[1]),
            ),
            _mul(up, local_angular_velocity[2]),
        )
        state.ang_vel = rs.Vec(*world_angular_velocity)
        state.rot_mat = rs.RotMat(
            rs.Vec(*forward),
            rs.Vec(*right),
            rs.Vec(*up),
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
        contact_normal = (
            _xyz(player.up) if wall_contact else (0.0, 0.0, 1.0)
        )
        optional = {
            # RocketSim 2.2.x CarState field names.
            "is_on_ground": not bool(player.airborne) and not wall_contact,
            "wheels_with_contact": (world_contact,) * 4,
            "has_world_contact": world_contact,
            "world_contact_normal": rs.Vec(*contact_normal),
            "has_jumped": bool(getattr(player, "has_jumped", False)),
            "has_double_jumped": bool(getattr(player, "has_double_jumped", False)),
            "has_flipped": bool(getattr(player, "has_dodged", False)),
            "is_supersonic": bool(getattr(player, "supersonic", False)),
            "is_demoed": bool(getattr(player, "demolished", False)),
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
        ball_angular_velocity = getattr(agent.ball, "angular_velocity", None)
        if ball_angular_velocity is not None:
            ball_state.ang_vel = self.rs.Vec(*_xyz(ball_angular_velocity))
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
            direction = (0.0, 1.0 if int(agent.team) == 0 else -1.0, 0.0)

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

    def _controls(
        self, agent, sim_car, target, ball_pos, shot_direction, mode, tick, state
    ):
        rs = self.rs
        car_state = sim_car.get_state()
        car_pos = _xyz(car_state.pos)
        car_vel = _xyz(car_state.vel)
        angular_velocity = _xyz(car_state.ang_vel)
        forward = _xyz(sim_car.get_forward_dir())
        right = _xyz(sim_car.get_right_dir())
        up = _xyz(sim_car.get_up_dir())
        to_target = _sub(target, car_pos)

        # Port Volt's defaultPD coordinate transform and cubic PD curves
        # into the rollout so candidate approaches use the same controller.
        local_target = (
            _dot(to_target, forward),
            _dot(to_target, right),
            _dot(to_target, up),
        )
        local_angular_velocity = (
            _dot(angular_velocity, forward),
            _dot(angular_velocity, right),
            _dot(angular_velocity, up),
        )

        attached_wall = (
            abs(up[0]) > 0.35 and abs(car_pos[0]) > 3400.0
        ) or (
            abs(up[1]) > 0.35 and abs(car_pos[1]) > 4700.0
        )
        surface_up = up if mode == "wall" and attached_wall else (0.0, 0.0, 1.0)
        local_up = (
            _dot(surface_up, forward),
            _dot(surface_up, right),
            _dot(surface_up, up),
        )

        target_angles = (
            math.atan2(local_target[2], local_target[0]),
            math.atan2(local_target[1], local_target[0]),
            math.atan2(local_up[1], local_up[2]),
        )
        yaw_error = target_angles[1]

        controls = rs.CarControls()
        # Volt car_object.angular_velocity is already local. defaultPD
        # applies one further local() transform for steer, while pitch/yaw/
        # roll use the stored local components directly.
        steer_rate = -_dot(local_angular_velocity, up) * 0.01
        controls.steer = _steer_pd(yaw_error, steer_rate)
        controls.pitch = _steer_pd(
            target_angles[0], local_angular_velocity[1] / 4.0
        )
        controls.yaw = _steer_pd(
            yaw_error, -local_angular_velocity[2] / 4.0
        )
        controls.roll = _steer_pd(
            target_angles[2], local_angular_velocity[0] / 4.0
        )

        distance = _distance(car_pos, target)
        speed = math.sqrt(_dot(car_vel, car_vel))
        car_speed = _dot(car_vel, forward)

        on_ground = bool(getattr(car_state, "is_on_ground", False))
        drive_surface_contact = on_ground or (
            mode == "wall" and attached_wall
        )

        if drive_surface_contact:
            # Volt's defaultThrottle target-speed / turn-radius logic.
            target_speed = _clamp(
                distance / max(
                    0.06,
                    ROLLOUT_SECONDS - tick / TICK_RATE
                ),
                500.0,
                2300.0,
            )
            angle_to_target = abs(yaw_error)
            if target_speed < 0:
                angle_to_target = math.pi - angle_to_target

            if target_speed > 0 and local_target[0] > 0:
                target_distance_sq = (
                    local_target[0] ** 2 + local_target[1] ** 2
                )
                if target_distance_sq > 350.0 ** 2:
                    required_curvature = (
                        2.0 * abs(local_target[1]) / target_distance_sq
                    )
                    if required_curvature > 0.00015:
                        turn_speed_limit = 0.0
                        for candidate_speed in range(0, 2301, 25):
                            if _curvature(candidate_speed) >= required_curvature:
                                turn_speed_limit = float(candidate_speed)
                            else:
                                break
                        target_speed = min(
                            target_speed, max(450.0, turn_speed_limit)
                        )

            turn_curvature = _curvature(abs(car_speed))
            turn_radius = (
                1.0 / turn_curvature if turn_curvature > 0 else 0.0
            )
            angular_speed = math.sqrt(_dot(angular_velocity, angular_velocity))
            if abs(local_target[1]) < turn_radius:
                inside_turn = (
                    math.hypot(
                        local_target[0],
                        local_target[1] + _sign(controls.steer) * turn_radius,
                    ) < turn_radius
                )
            else:
                inside_turn = abs(local_target[0]) < turn_radius

            controls.handbrake = (
                speed > 250.0
                and speed < 1000.0
                and inside_turn
                and angular_speed >= min(speed / 500.0, 2.0)
            )

            if controls.handbrake:
                if angle_to_target > 2.8:
                    target_speed = min(abs(target_speed), 950.0) * _sign(target_speed)
                    controls.steer = float(_sign(controls.steer))
                    controls.handbrake = False
                else:
                    controls.steer = controls.yaw

            speed_error = target_speed - car_speed
            throttle_accel = _throttle_acceleration(car_speed)
            if (
                throttle_accel != 0
                and (target_speed < 1410.0 or speed_error < -throttle_accel / 10.0)
            ):
                controls.throttle = _clamp(
                    speed_error / throttle_accel, -1.0, 1.0
                )
            else:
                controls.throttle = float(
                    _sign(speed_error if abs(speed_error) > 117.0 else target_speed)
                )

            if not controls.handbrake:
                available_distance = math.hypot(
                    local_target[0], local_target[1]
                )
                boostless_speed = max(0.0, car_speed)
                boostless_distance = 0.0
                if target_speed > 0 and available_distance > 0:
                    for _ in range(360):
                        acceleration = _throttle_acceleration(boostless_speed)
                        if boostless_speed >= target_speed - 50.0 or acceleration <= 0:
                            break
                        boostless_speed = min(
                            target_speed,
                            boostless_speed + acceleration / TICK_RATE,
                        )
                        boostless_distance += boostless_speed / TICK_RATE
                        if boostless_distance >= available_distance:
                            break

                controls.boost = (
                    target_speed > 0
                    and angle_to_target < 0.45
                    and speed_error > float(agent.boost_accel) / 20.0
                    and boostless_speed < target_speed - 50.0
                    and float(car_state.boost) > 1.0
                )
        else:
            controls.throttle = 0.0
            controls.boost = (
                float(car_state.boost) > 1.0
                and local_target[0] > 0.0
                and abs(yaw_error) < 0.8
            )

        height_delta = ball_pos[2] - car_pos[2]
        jump_start = state["jump_start"]
        if mode in ("jump", "double_jump", "aerial") and jump_start is None:
            trigger_distance = 420.0 if mode != "jump" else 360.0
            if distance < trigger_distance and height_delta > 85.0:
                state["jump_start"] = tick
                state["shot_direction"] = shot_direction
                jump_start = tick

        if mode == "wall" and jump_start is None:
            # On a side/back wall, world-Z difference is not a useful launch
            # test: the car and ball can be level while the contact is valid.
            if attached_wall and distance < 300.0:
                state["jump_start"] = tick
                state["shot_direction"] = shot_direction
                jump_start = tick

        if jump_start is not None:
            elapsed = tick - jump_start
            if elapsed < 24:
                controls.jump = True
            elif mode in ("double_jump", "aerial", "wall") and 27 <= elapsed < 30:
                controls.jump = True

            if mode == "jump" and state["dodge_start"] is None:
                aim = state["shot_direction"] or shot_direction
                local_shot = (
                    _dot(aim, forward),
                    _dot(aim, right),
                    _dot(aim, up),
                )
                shot_yaw_error = math.atan2(
                    local_shot[1], local_shot[0]
                )
                if (
                    elapsed >= 27
                    and distance < 205.0
                    and local_shot[0] > 0.0
                    and math.cos(shot_yaw_error) > 0.985
                ):
                    state["dodge_start"] = tick

            dodge_start = state["dodge_start"]
            if dodge_start is not None and tick - dodge_start < 3:
                controls.jump = True
                controls.pitch = -1.0

            if (
                elapsed >= 30
                and state["shot_direction"] is not None
                and (dodge_start is None or tick - dodge_start >= 3)
            ):
                # Match Volt defaultPD's airborne aim at the selected shot
                # vector, including its world-axis angular-rate derivatives.
                aim = state["shot_direction"]
                local_aim = (
                    _dot(aim, forward),
                    _dot(aim, right),
                    _dot(aim, up),
                )
                aim_up = (
                    _dot((0.0, 0.0, 1.0), forward),
                    _dot((0.0, 0.0, 1.0), right),
                    _dot((0.0, 0.0, 1.0), up),
                )
                aim_angles = (
                    math.atan2(local_aim[2], local_aim[0]),
                    math.atan2(local_aim[1], local_aim[0]),
                    math.atan2(aim_up[1], aim_up[2]),
                )
                controls.steer = _steer_pd(
                    aim_angles[1], -_dot(local_angular_velocity, up) * 0.01
                )
                controls.pitch = _steer_pd(
                    aim_angles[0], local_angular_velocity[1] / 4.0
                )
                controls.yaw = _steer_pd(
                    aim_angles[1], -local_angular_velocity[2] / 4.0
                )
                controls.roll = _steer_pd(
                    aim_angles[2], local_angular_velocity[0] / 4.0
                )
                controls.boost = (
                    float(car_state.boost) > 1.0
                    and abs(aim_angles[1]) < 0.65
                )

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
        state = {
            "jump_start": None,
            "dodge_start": None,
            "shot_direction": None,
        }
        touched = False
        contact_tick = None
        contact_ball_state = None
        contact_direction = None
        previous_ball_velocity = _xyz(self.arena.ball.get_state().vel)
        max_ticks = int(ROLLOUT_SECONDS * TICK_RATE)

        for tick in range(0, max_ticks, ROLLOUT_STRIDE):
            ball_state = self.arena.ball.get_state()
            ball_pos = _xyz(ball_state.pos)
            target, direction = self._contact_target(
                agent, ball_pos, mode, approach_side
            )

            for index, sim_car in self.sim_cars.items():
                if index == agent.me.index:
                    sim_car.set_controls(
                        self._controls(
                            agent, own, target, ball_pos, direction,
                            mode, tick, state
                        )
                    )
                else:
                    sim_car.set_controls(self.rs.CarControls())

            self.arena.step(ROLLOUT_STRIDE)
            current_ball = self.arena.ball.get_state()
            current_velocity = _xyz(current_ball.vel)
            own_state = own.get_state()
            own_pos = _xyz(own_state.pos)
            current_ball_pos = _xyz(current_ball.pos)
            velocity_change = _distance(current_velocity, previous_ball_velocity)
            separation = _distance(current_ball_pos, own_pos)

            # Prefer RocketSim's own per-car collision record so a teammate
            # touching the ball cannot be mistaken for our selected car.
            hit_info = getattr(own_state, "ball_hit_info", None)
            if hit_info is not None and hasattr(hit_info, "is_valid"):
                own_touch = bool(hit_info.is_valid)
            else:
                # Compatibility fallback for bindings without BallHitInfo.
                own_touch = separation < 255.0 and velocity_change > 45.0

            if not touched and own_touch:
                touched = True
                contact_tick = tick + ROLLOUT_STRIDE
                contact_ball_state = current_ball
                contact_direction = direction
                break

            previous_ball_velocity = current_velocity

        if not touched:
            return None
        if mode != "ground" and state["jump_start"] is None:
            # Do not label an ordinary drive-through touch as a jump/aerial
            # candidate if the rollout never actually executed its launch.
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
            "launch_time": (
                float(agent.time) + state["jump_start"] / TICK_RATE
                if state["jump_start"] is not None else None
            ),
            "dodge_time": (
                float(agent.time) + state["dodge_start"] / TICK_RATE
                if state["dodge_start"] is not None else None
            ),
            "contact_position": contact_pos,
            "shot_direction": (
                state["shot_direction"]
                if state["shot_direction"] is not None
                else contact_direction
            ),
            "score": score,
        }

    def _rollout_candidate(self, agent, candidate):
        """Simulate one candidate already accepted by Volt's shot parser."""
        mode = {
            0: "ground",
            1: "jump",
            2: "double_jump",
            3: "aerial",
        }[int(candidate["shot_type"])]

        candidate_time = float(candidate["time_remaining"])
        if candidate_time <= 0.0 or candidate_time > 3.0:
            return None

        self._reset(agent)
        own = self.sim_cars[agent.me.index]
        state = {
            "jump_start": None,
            "dodge_start": None,
            "shot_direction": None,
        }
        candidate_ball = tuple(candidate["ball_location"])
        target, direction = self._contact_target(
            agent, candidate_ball, mode, 0
        )

        touched = False
        contact_tick = None
        position_error = float("inf")
        time_error = float("inf")
        previous_ball_velocity = _xyz(self.arena.ball.get_state().vel)
        max_ticks = int(min(3.25, candidate_time + 0.28) * TICK_RATE)

        for tick in range(0, max_ticks, ROLLOUT_STRIDE):
            ball_state = self.arena.ball.get_state()
            ball_pos = _xyz(ball_state.pos)

            for index, sim_car in self.sim_cars.items():
                if index == agent.me.index:
                    sim_car.set_controls(
                        self._controls(
                            agent, own, target, ball_pos, direction,
                            mode, tick, state
                        )
                    )
                else:
                    sim_car.set_controls(self.rs.CarControls())

            self.arena.step(ROLLOUT_STRIDE)
            current_ball = self.arena.ball.get_state()
            current_velocity = _xyz(current_ball.vel)
            own_state = own.get_state()
            own_pos = _xyz(own_state.pos)
            current_ball_pos = _xyz(current_ball.pos)
            velocity_change = _distance(current_velocity, previous_ball_velocity)
            separation = _distance(current_ball_pos, own_pos)

            hit_info = getattr(own_state, "ball_hit_info", None)
            if hit_info is not None and hasattr(hit_info, "is_valid"):
                own_touch = bool(hit_info.is_valid)
            else:
                own_touch = separation < 255.0 and velocity_change > 45.0

            if own_touch:
                contact_elapsed = (tick + ROLLOUT_STRIDE) / TICK_RATE
                position_error = _distance(current_ball_pos, candidate_ball)
                time_error = abs(contact_elapsed - candidate_time)

                # Require the simulated touch to match the parser's
                # predicted contact window and location.
                if time_error > 0.28 or position_error > 350.0:
                    return None

                touched = True
                contact_tick = tick + ROLLOUT_STRIDE
                break

            previous_ball_velocity = current_velocity

        if not touched:
            return None
        if mode != "ground" and state["jump_start"] is None:
            return None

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

        score -= time_error * 55.0
        score -= position_error * 0.08

        return {
            "mode": mode,
            "contact_time": contact_time,
            "score": score,
            "position_error": position_error,
            "time_error": time_error,
        }

    def refine_candidates(self, agent, candidates):
        """Return the index of the best RocketSim-validated Volt candidate.

        Candidate generation, shot-type eligibility, teamplay filtering and
        execution routines remain owned by tools.find_shot().
        """
        if not candidates or not self._load(agent):
            return None

        if agent.time < self.last_refine_time:
            self.last_refine_time = -999.0
            self.cached_candidate = None

        # Reuse the last verified choice briefly instead of simulating on
        # every RLBot packet. A failed search is throttled as well.
        if agent.time - self.last_refine_time < REPLAN_INTERVAL:
            cached = self.cached_candidate
            if cached is None:
                return None
            for index, candidate in enumerate(candidates):
                if (
                    int(candidate["shot_type"]) == cached["shot_type"]
                    and abs(
                        float(candidate["intercept_time"])
                        - cached["intercept_time"]
                    ) <= 0.24
                    and _distance(
                        tuple(candidate["ball_location"]),
                        cached["ball_location"]
                    ) <= 350.0
                ):
                    return index
            return None

        self.last_refine_time = agent.time
        self.cached_candidate = None
        best_index = None
        best_score = -1e9

        # tools.find_shot supplies only its first three valid parser hits.
        # One centred approach per candidate keeps the simulation bounded.
        for index, candidate in enumerate(candidates[:3]):
            try:
                result = self._rollout_candidate(agent, candidate)
            except Exception as exc:
                self.last_error = f"{type(exc).__name__}: {exc}"
                if agent.time - self._last_error_log >= 2.0:
                    self._last_error_log = agent.time
                    print(
                        f"[ROCKETSIM REFINE] candidate failed: "
                        f"{self.last_error}",
                        flush=True
                    )
                continue

            if result is None:
                continue

            if result["score"] > best_score:
                best_score = result["score"]
                best_index = index
                self.cached_candidate = {
                    "shot_type": int(candidate["shot_type"]),
                    "intercept_time": float(candidate["intercept_time"]),
                    "ball_location": tuple(candidate["ball_location"]),
                }

        if best_index is not None:
            chosen = candidates[best_index]
            print(
                f"[ROCKETSIM REFINE] validated type={chosen['shot_type']} "
                f"contact={chosen['time_remaining']:.2f}s "
                f"score={best_score:.1f}",
                flush=True
            )

        return best_index

    def find_plan(self, agent):
        """Return the highest-scoring simulated contact plan, or None."""
        if not self._load(agent):
            return None

        # Game time can rewind on a match/map reset while this bot process
        # remains alive. Never carry an old match's absolute intercept forward.
        if agent.time < self.last_plan_time:
            self.last_plan_time = -999.0
            self.cached_plan = None

        if agent.time - self.last_plan_time < REPLAN_INTERVAL:
            if self.cached_plan is None:
                return None
            # Keep the original absolute contact timestamp while reusing
            # the cached rollout. Re-basing it on every packet would freeze
            # the live routine's time-to-contact until the next full search.
            return dict(self.cached_plan)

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
