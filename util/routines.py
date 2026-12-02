import virxrlcu
from util.agent import VirxERLU
from util.utils import (Vector, almost_equals, cap, cap_in_field, defaultDrive, defaultPD, defaultThrottle,
                        lerp, math, peek_generator, side, sign,
                        dodge_impulse)
import random

dt = 1/120
max_speed = 2300
throttle_accel = 66 + (2/3)
brake_accel = Vector(x=-3500)
boost_per_second = 33 + (1/3)
min_boost_time = 1/30
jump_max_duration = 0.2
jump_speed = 291 + (2/3)
jump_acc = 1458 + (1/3)


class wave_dash:
    def __init__(self, target=None):
        self.step = -1
        # 0 = forward, 1 = right, 2 = backwards, 3 = left
        self.direction = 0
        self.start_time = -1
        self.target = target

    def run(self, agent: VirxERLU):
        if self.start_time == -1:
            self.start_time = agent.time
        T = agent.time - self.start_time

        self.step += 1

        if self.target is not None:
            self.direction = 0 if abs(self.target.x) > abs(self.target.y) else 1

            if (self.direction == 0 and self.target.x < 0) or (self.direction == 1 and self.target.y < 0):
                self.direction += 2

        forward_target = agent.me.velocity.flatten().normalize() * 100

        target_switch = {
            0: forward_target + Vector(z=50),
            1: forward_target,
            2: forward_target - Vector(z=50),
            3: forward_target
        }

        target_up = {
            0: Vector(z=1),
            1: Vector(y=-50, z=1),
            2: Vector(z=1),
            3: Vector(y=50, z=1)
        }

        defaultPD(agent, agent.me.local(target_switch[self.direction]), up=agent.me.local(target_up[self.direction]))
        if self.direction == 0:
            agent.controller.throttle = 1
        elif self.direction == 2:
            agent.controller.throttle = -1
        else:
            agent.controller.handbrake = True

        if self.step < 1:
            agent.controller.jump = True
        elif self.step < 4:
            pass
        elif not agent.me.airborne:
            agent.pop()
        elif T > 2:
            agent.pop()
            agent.push(recovery(self.target))
        elif agent.me.location.z + (agent.me.velocity.z * 0.2) < 5:
            agent.controller.jump = True
            agent.controller.yaw = 0
            if self.direction in {0, 2}:
                agent.controller.roll = 0
                agent.controller.pitch = -1 if self.direction is 0 else 1
            else:
                agent.controller.roll = -1 if self.direction is 1 else 1
                agent.controller.pitch = 0

class wall_approach:
    WALL_X = 3850
    MIN_BALL_HEIGHT = 250
    WALL_BALL_X = 2850

    def __init__(self, intercept_time, targets=None):
        self.intercept_time = intercept_time
        self.targets = targets
        self.ball_location = None
        self.ready_for_aerial = False
        self.start_time = -1
        self.last_debug_time = -1

    def update(self, shot):
        self.intercept_time = shot.intercept_time
        self.targets = shot.targets

    def on_side_wall(self, agent):
        car = agent.me

        return (
            abs(car.location.x) > 3500
            and abs(car.up.x) > 0.65
            and car.up.x * car.location.x < 0
        )

    def run(self, agent: VirxERLU, manual=False):
        if self.start_time < 0:
            self.start_time = agent.time
            print("[WALL APPROACH] START", flush=True)

        if not agent.shooting:
            agent.shooting = True

        T = self.intercept_time - agent.time

        prediction = agent.ball_prediction_struct
        if prediction is None or not prediction.slices:
            print("[WALL APPROACH] No ball prediction", flush=True)
            agent.pop()
            agent.shooting = False
            return

        # Clamp the index to the available prediction slices.
        # Keep the project's existing 120 Hz indexing convention for now.
        slice_n = max(
            0,
            min(
                len(prediction.slices) - 1,
                round(max(0, T) * 120)
            )
        )

        ball_slice = prediction.slices[slice_n]
        physics = ball_slice.physics

        self.ball_location = Vector(
            physics.location.x,
            physics.location.y,
            physics.location.z
        )

        ball = self.ball_location
        car = agent.me

        distance = car.location.dist(ball)
        on_wall = self.on_side_wall(agent)

        agent.sphere(ball, 92.75)

        # Don't waste time climbing if the ball is no longer a
        # useful wall target.
        if T <= 0.12:
            print(
                f"[WALL APPROACH] Intercept expired T={T:.2f}",
                flush=True
            )
            agent.pop()
            agent.shooting = False
            return

        # Project the target onto the side-wall plane. The ball's
        # predicted Y/Z coordinates guide movement along the wall.
        wall_side = 1 if ball.x >= 0 else -1

        wall_target = Vector(
            wall_side * self.WALL_X,
            ball.y,
            max(100, ball.z)
        )

        if not on_wall:
            # First drive toward the side wall, aiming toward the
            # ball's predicted Y position rather than its current spot.
            approach_target = Vector(
                wall_side * self.WALL_X,
                ball.y,
                car.location.z
            )
        else:
            # Once on the wall, steer toward the predicted contact.
            approach_target = wall_target

        local_target = car.local_location(approach_target)

        # Estimate a reasonable approach speed.
        time_left = max(0.15, min(T, 4.0))
        speed_required = min(2200, distance / time_left)

        defaultDrive(agent, speed_required, local_target)

        agent.controller.boost = (
            car.boost > 0
            and speed_required > 1300
            and distance > 1000
        )

        # The main.py logic will use this signal to try an aerial.
        # Don't jump blindly: first reach the wall and get close enough
        # that an aerial intercept might be possible.
        self.ready_for_aerial = (
            on_wall
            and ball.z > self.MIN_BALL_HEIGHT
            and abs(ball.x) > self.WALL_BALL_X
            and distance < 1500
            and 0.15 < T < 1.5
        )

        if agent.time - self.last_debug_time > 0.25:
            print(
                f"[WALL APPROACH] "
                f"wall={on_wall} "
                f"ball=({ball.x:.0f},{ball.y:.0f},{ball.z:.0f}) "
                f"distance={distance:.0f} "
                f"T={T:.2f} "
                f"aerial_ready={self.ready_for_aerial}",
                flush=True
            )
            self.last_debug_time = agent.time
    def __init__(self, intercept_time, targets=None):
        self.intercept_time = intercept_time
        self.targets = targets
        self.ball_location = None

    def update(self, shot):
        self.intercept_time = shot.intercept_time
        self.targets = shot.targets

    def run(self, agent: VirxERLU):
        if not agent.shooting:
            agent.shooting = True

        T = self.intercept_time - agent.time
        slice_n = max(0, round(T * 120) - 1)
        
        ball = agent.ball_prediction_struct.slices[slice_n].physics.location
        self.ball_location = Vector(ball.x, ball.y, ball.z)
        
        agent.sphere(self.ball_location, 92.75)

        # Drive up the wall towards the ball intercept if we're still on the floor/transitioning
        # Or orient along the wall surface toward the contact point
        local_ball = agent.me.local_location(self.ball_location)
        distance_remaining = agent.me.location.dist(self.ball_location)
        speed_required = distance_remaining / cap(T, 0.001, 10)

        # Basic steering and speed control towards the wall target
        velocity = defaultDrive(agent, speed_required, local_ball)[1]

        # If we are close enough and aligned, transition into a hit or follow-through
        if T <= 0.1 or distance_remaining < 150:
            agent.pop()
            agent.shooting = False
            agent.push(ball_recovery())
        elif agent.me.airborne and T > 1.5:
            agent.pop()
            agent.push(recovery())

class wall_dash:
    JUMP_TIME = 0.07
    RELEASE_TIME = 0.05
    DODGE_TIME = 0.08

    # Maximum time allowed to regain wall contact after a dash.
    LAND_TIMEOUT = 0.40

    # Prevent repeated jumps immediately after landing.
    LAND_SETTLE_TIME = 0.05

    MAX_TIME = 2.5

    def __init__(self, target):
        self.target = target.copy()
        self.start_time = -1
        self.phase_start = -1

        # 0 = jump, 1 = release, 2 = dodge, 3 = wait for landing
        self.phase = 0

        self.last_wall_contact = -1
        self.dash_count = 0
        self.lost_wall_time = -1

    def on_side_wall(self, agent):
        car = agent.me

        return (
            not car.airborne
            and abs(car.location.x) > 3500
            and abs(car.up.z) < 0.45
        )

    def stop(self, agent, reason, manual=False):
        print(
            f"[WALL DASH] STOP reason={reason} "
            f"dashes={self.dash_count}",
            flush=True
        )

        if not manual:
            agent.pop()

    def run(self, agent: VirxERLU, manual=False):
        if self.start_time < 0:
            self.start_time = agent.time
            self.phase_start = agent.time

            print(
                f"[WALL DASH] START "
                f"target={self.target} "
                f"speed={agent.me.velocity.magnitude():.0f}",
                flush=True
            )

        elapsed = agent.time - self.start_time
        phase_time = agent.time - self.phase_start

        if elapsed > self.MAX_TIME:
            self.stop(agent, "time limit", manual)
            return

        distance = agent.me.location.flat_dist(self.target)

        if distance < 1200:
            self.stop(agent, "target reached", manual)
            return

        # Keep steering toward the destination while dashing.
        local_target = agent.me.local_location(self.target)
        defaultPD(agent, local_target)

        agent.controller.throttle = 1

        # Boost only when there is enough distance to benefit.
        agent.controller.boost = (
            agent.me.boost > 0
            and distance > 1800
        )

        wall_contact = self.on_side_wall(agent)

        if wall_contact:
            self.last_wall_contact = agent.time

        # Phase 0: initiate a short jump, but only while
        # physically in contact with the side wall.
        if self.phase == 0:
            if not wall_contact:
                if (
                    self.last_wall_contact < 0
                    or agent.time - self.last_wall_contact > 0.15
                ):
                    self.stop(agent, "no wall contact before jump", manual)
                return

            agent.controller.jump = True

            if phase_time >= self.JUMP_TIME:
                self.phase = 1
                self.phase_start = agent.time

                print(
                    f"[WALL DASH] JUMP #{self.dash_count + 1}",
                    flush=True
                )

            return

        # Phase 1: release jump. This is essential before
        # pressing jump again for the dodge.
        if self.phase == 1:
            agent.controller.jump = False

            if phase_time >= self.RELEASE_TIME:
                self.phase = 2
                self.phase_start = agent.time

            return

        # Phase 2: dodge forward, with a small directional
        # adjustment toward the target.
        if self.phase == 2:
            agent.controller.jump = True
            agent.controller.pitch = -1

            if abs(local_target.y) > 100:
                agent.controller.yaw = (
                    0.6 if local_target.y > 0 else -0.6
                )
            else:
                agent.controller.yaw = 0

            if phase_time >= self.DODGE_TIME:
                self.phase = 3
                self.phase_start = agent.time
                self.lost_wall_time = agent.time
                self.dash_count += 1

                print(
                    f"[WALL DASH] DODGE COMPLETE "
                    f"#{self.dash_count}",
                    flush=True
                )

            return

        # Phase 3: do NOT jump again until wall contact returns.
        agent.controller.jump = False
        agent.controller.pitch = 0
        agent.controller.yaw = 0

        if wall_contact:
            if phase_time >= self.LAND_SETTLE_TIME:
                self.phase = 0
                self.phase_start = agent.time

                print(
                    f"[WALL DASH] RECONTACT "
                    f"#{self.dash_count} "
                    f"speed={agent.me.velocity.magnitude():.0f}",
                    flush=True
                )

            return

        # If the car fails to return to the wall, abort instead
        # of repeatedly jumping while airborne.
        if (
            self.lost_wall_time >= 0
            and agent.time - self.lost_wall_time > self.LAND_TIMEOUT
        ):
            self.stop(agent, "failed to regain wall contact", manual)
            return

class Aerial:
    def __init__(self, intercept_time, targets=None, fast_aerial=True):
        self.intercept_time = intercept_time
        self.fast_aerial = fast_aerial
        self.targets = targets
        self.shot_vector = None
        self.target = None
        self.ball = None

        self.jump_type_fast = None
        self.jumping = False
        self.dodging = False
        self.ceiling = False
        self.jump_time = -1
        self.double_jump_time = None
        self.counter = 0
        self.double_jump_complete = False
        self.first_jump_impulse_applied = False
        self.fast_pitchback_logged = False
        self.side_wall_route = False
        self.side_wall_launched = False
        self.wall_shot_active = False
        self.wall_shot_normal = None
        self.aerial_committed = False
        self.immediate_launch = None
        self.aerial_launch_debug_time = -1.0

    def update(self, shot):
        self.intercept_time = shot.intercept_time
        self.fast_aerial = shot.fast_aerial
        self.targets = shot.targets

    @staticmethod
    def _party_cannon_shot_power_modifier(speed):
        speed = cap(speed, 0, 4600)
        if speed <= 500:
            return 0.65
        if speed <= max_speed:
            blend = (speed - 500) / 1800
            return 0.65 + (0.55 - 0.65) * blend
        blend = (speed - max_speed) / 2300
        return 0.55 + (0.3 - 0.55) * blend

    def _party_cannon_shot_direction(
        self, agent, ball, ball_velocity, time_remaining,
        car_final_velocity=None, shot_target_override=None
    ):
        # Port of Party Cannon's SetTargetLocation shot prediction.
        shot_target = (
            shot_target_override
            if shot_target_override is not None
            else _relative_goal_aim_point(agent, self.targets)
        )
        safe_time = max(time_remaining, dt)
        if car_final_velocity is None:
            car_final_velocity = (
                (ball - agent.me.location) / safe_time
            ).cap(0, max_speed)

        velocity_for_power = (
            car_final_velocity * 6 + ball_velocity
        ) / 7
        direction_to_score = (
            shot_target - ball
        ).flatten().normalize()
        velocity_difference = (
            car_final_velocity - ball_velocity
        ).magnitude()

        score_speed = (
            velocity_difference
            * self._party_cannon_shot_power_modifier(velocity_difference)
            + velocity_for_power.dot(direction_to_score)
        )
        time_to_score = (
            ball.flatten().dist(shot_target.flatten())
            / cap(score_speed, 500, 6000)
        )

        predicted_after_hit_velocity = (
            car_final_velocity + ball_velocity * 2
        ) / 3
        predicted_ball_location = (
            ball
            + predicted_after_hit_velocity * time_to_score
            + agent.gravity * (0.5 * time_to_score * time_to_score)
        )
        shot_direction = (
            shot_target - predicted_ball_location
        ).normalize()

        if shot_direction.magnitude() < 0.001:
            return direction_to_score
        return shot_direction

    def _backboard_safe_goal_target(self, agent, ball):
        """
        Choose a post-safe target for a side-backboard rebound.

        The target stays inside the real goal-mouth width after reserving
        room for the ball radius and an additional collision margin. When
        the ball is off-centre, bias the target across the goal, away from
        the nearer post, rather than aiming directly through that post lane.
        """
        if self.targets is not None and len(self.targets) >= 2:
            post_a = (
                self.targets[0]
                if isinstance(self.targets[0], Vector)
                else Vector(*self.targets[0])
            )
            post_b = (
                self.targets[1]
                if isinstance(self.targets[1], Vector)
                else Vector(*self.targets[1])
            )
        else:
            post_a, post_b = agent.foe_goal_shot
            post_a = (
                post_a if isinstance(post_a, Vector) else Vector(*post_a)
            )
            post_b = (
                post_b if isinstance(post_b, Vector) else Vector(*post_b)
            )

        centre = (post_a + post_b) * 0.5
        centre.z = 300.0

        left_x = min(post_a.x, post_b.x)
        right_x = max(post_a.x, post_b.x)
        half_width = (right_x - left_x) * 0.5

        # Reserve the ball radius plus room for post collision and prediction
        # error. The target itself must remain inside this safe corridor.
        post_clearance = 92.75 + 85.0
        safe_half_width = max(0.0, half_width - post_clearance)
        if safe_half_width <= 1.0:
            return centre

        lateral_from_centre = ball.x - centre.x
        side_fraction = cap(
            abs(lateral_from_centre) / max(half_width, 1.0),
            0.0,
            1.0
        )

        # Cross-goal bias increases smoothly with how far the rebound is
        # toward a side. It is capped so the target never approaches the
        # opposite post's reserved clearance zone.
        maximum_bias = min(220.0, safe_half_width * 0.30)
        bias = maximum_bias * side_fraction
        if lateral_from_centre > 0:
            centre.x -= bias
        elif lateral_from_centre < 0:
            centre.x += bias

        centre.x = cap(
            centre.x,
            (left_x + post_clearance),
            (right_x - post_clearance)
        )
        return centre

    def _party_cannon_hitbox_target(self, agent, ball, shot_direction):
        # Party Cannon's 155-unit standoff is approximately ball radius +
        # half the Octane hitbox length. Use Volt's actual hitbox dimensions.
        hitbox = agent.me.hitbox
        half_length = float(getattr(hitbox, "length", 118.01)) * 0.5
        ball_radius = 92.75

        # RLBot exposes the hitbox offset separately on some packet wrappers.
        # If Volt's wrapper provides it, convert its local offset to world space.
        local_offset = getattr(agent.me, "hitbox_offset", None)
        if local_offset is None:
            local_offset = getattr(hitbox, "offset", None)

        world_offset = Vector()
        if local_offset is not None:
            offset_x = float(getattr(local_offset, "x", 0.0))
            offset_y = float(getattr(local_offset, "y", 0.0))
            offset_z = float(getattr(local_offset, "z", 0.0))
            world_offset = (
                agent.me.forward * offset_x
                + agent.me.up.cross(agent.me.forward) * offset_y
                + agent.me.up * offset_z
            )

        return (
            ball
            - shot_direction * (ball_radius + half_length)
            - world_offset
        )

    def _party_cannon_boost_estimate(
        self, agent, target, time_remaining, final_position, final_velocity
    ):
        # Port of Party Cannon's GetBoostEstimate, using Volt's already
        # calculated jump prediction and VirxERLU acceleration constants.
        if time_remaining <= dt:
            return 0.0

        offset = target - final_position
        distance = offset.magnitude()
        if distance <= 1:
            return 0.0

        direction = offset / distance
        angle = math.acos(cap(direction.dot(agent.me.forward), -1, 1))
        angle = max(0.0001, angle)
        turn_time = 0.6 * (2 * math.sqrt(angle / 9))
        turn_time = min(turn_time, max(0.0, time_remaining - dt))
        tau1 = turn_time * cap(1 - 0.4 / angle, 0, 1)

        usable_time = max(dt, time_remaining - tau1)
        required_acceleration = 2 * distance / (usable_time * usable_time)
        total_acceleration = agent.boost_accel + throttle_accel
        ratio = required_acceleration / max(1.0, total_acceleration)

        if abs(ratio) >= 0.9:
            return None

        tau2 = time_remaining - (
            (time_remaining - tau1)
            * math.sqrt(1 - cap(ratio, 0, 1))
        )
        boost_time = max(0.0, tau2 - tau1)
        boost_estimate = boost_time * boost_per_second
        velocity_estimate = (
            final_velocity + direction * total_acceleration * boost_time
        )

        if (
            velocity_estimate.magnitude() >= max_speed * 0.9
            or boost_estimate >= max(0.0, float(agent.me.boost)) * 0.9
        ):
            return None

        return boost_estimate

    @staticmethod
    def _party_cannon_turn_radius(speed):
        speed = cap(abs(float(speed)), 0.01, max_speed)
        if speed <= 500:
            return 145.0 + 106.0 * speed / 500.0
        if speed <= 1000:
            return 251.0 + 174.0 * (speed - 500.0) / 500.0
        if speed <= 1500:
            return 425.0 + 302.0 * (speed - 1000.0) / 500.0
        if speed <= 1750:
            return 727.0 + 182.0 * (speed - 1500.0) / 250.0
        return 909.0 + 227.0 * (speed - 1750.0) / 550.0

    @staticmethod
    def _party_cannon_speed_after_turn(speed, angle, modifier=1.0):
        factor = (
            math.exp(max(0.0, angle) * 0.49 * modifier)
            * max(0.0, angle) * 0.49 * modifier
        )
        if speed > 1234:
            factor *= 0.2
        return cap((1234.0 * factor + speed) / (factor + 1.0), 0.0, max_speed)

    @staticmethod
    def _party_cannon_speed_from_turn_radius(radius):
        radius = cap(radius, 145.0, 1136.0)
        if radius <= 251:
            return 500.0 * (radius - 145.0) / 106.0
        if radius <= 425:
            return 500.0 + 500.0 * (radius - 251.0) / 174.0
        if radius <= 727:
            return 1000.0 + 500.0 * (radius - 425.0) / 302.0
        if radius <= 909:
            return 1500.0 + 250.0 * (radius - 727.0) / 182.0
        return 1750.0 + 550.0 * (radius - 909.0) / 227.0

    def _party_cannon_ground_turn(self, car, target):
        """Party Cannon Drive turn estimate adapted to Volt's ground vectors."""
        target_flat = target.flatten()
        car_flat = car.location.flatten()
        to_target = target_flat - car_flat
        distance = to_target.magnitude()
        forward = car.forward.flatten().normalize()
        if forward.magnitude() < 0.001:
            forward = to_target.normalize()
        right = car.up.cross(forward).flatten().normalize()
        direction = to_target.normalize()
        angle = math.acos(cap(forward.dot(direction), -1.0, 1.0))
        current_speed = car.velocity.dot(forward)
        turn_speed = self._party_cannon_speed_after_turn(
            current_speed, angle, 0.5
        )
        radius = self._party_cannon_turn_radius(turn_speed)
        side_sign = 1.0 if right.dot(to_target) >= 0 else -1.0
        turn_side = right * side_sign
        centre = car_flat + turn_side * radius
        centre_distance = (target_flat - centre).magnitude()
        if centre_distance < radius:
            radius = max(145.0, centre_distance * 0.5)
            centre = car_flat + turn_side * radius
            centre_distance = (target_flat - centre).magnitude()

        tangent_angle = math.acos(cap(
            radius / max(centre_distance, radius, 1.0), 0.0, 1.0
        ))
        turn_angle = cap(angle - tangent_angle, 0.0, math.pi)
        turn_speed = max(
            400.0, self._party_cannon_speed_from_turn_radius(radius)
        )
        turn_time = radius * turn_angle / turn_speed
        turn_distance = (
            radius * turn_angle
            + math.sqrt(max(centre_distance * centre_distance - radius * radius, 0.0))
        )
        end_position = (
            car.location
            + forward * (radius * math.sin(turn_angle))
            + turn_side * (radius * (1.0 - math.cos(turn_angle)))
        )
        end_velocity = direction * self._party_cannon_speed_after_turn(
            current_speed, angle, 0.5
        )
        return {
            "time": turn_time,
            "distance": turn_distance,
            "position": end_position,
            "velocity": end_velocity,
            "forward": direction,
        }

    def _party_cannon_jump_prediction(
        self, agent, time_remaining, double_jump,
        start_position=None, start_velocity=None
    ):
        """Predict Volt's actual jump impulses, gravity and 120 Hz timing."""
        car = agent.me
        T = max(0.0, float(time_remaining))
        position = car.location if start_position is None else start_position
        velocity = car.velocity if start_velocity is None else start_velocity

        if car.airborne:
            return (
                position + velocity * T + agent.gravity * (0.5 * T * T),
                velocity + agent.gravity * T
            )

        up = car.up.normalize()
        held = min(jump_max_duration, T)
        sticky = min(0.05, T)
        jump_displacement = (
            jump_speed * T
            + jump_acc * held * (T - 0.5 * held)
            - 325.0 * sticky * (T - 0.5 * sticky)
        )
        predicted_position = (
            position + velocity * T
            + agent.gravity * (0.5 * T * T)
            + up * jump_displacement
        )
        predicted_velocity = (
            velocity + agent.gravity * T
            + up * (jump_speed + jump_acc * held - 325.0 * sticky)
        )

        # The double-jump impulse is delayed until after the 0.2s hold and
        # three release frames, exactly as the controller sequence requires.
        second_jump_delay = jump_max_duration + 3 * dt
        if double_jump and T > second_jump_delay:
            predicted_position += up * jump_speed * (T - second_jump_delay)
            predicted_velocity += up * jump_speed
        return predicted_position, predicted_velocity

    def _party_cannon_aerial_candidate(
        self, agent, target, time_remaining, double_jump, turn_first=False
    ):
        """Return a feasible single/double aerial estimate, or None."""
        car = agent.me
        T = max(0.0, float(time_remaining))
        if T <= dt:
            return None
        start_position = car.location.copy()
        start_velocity = car.velocity.copy()
        start_forward = car.forward.copy()
        turn_time = 0.0
        turn_distance = 0.0

        if turn_first and not car.airborne:
            turn = self._party_cannon_ground_turn(
                car, Vector(target.x, target.y, 0)
            )
            turn_time = turn["time"]
            turn_distance = turn["distance"]
            if turn_time >= T - dt:
                return None
            start_position = turn["position"]
            start_velocity = turn["velocity"]
            start_forward = turn["forward"]
            T -= turn_time

        final_position, final_velocity = self._party_cannon_jump_prediction(
            agent, T, double_jump,
            start_position=start_position,
            start_velocity=start_velocity
        )
        offset = target - final_position
        distance = offset.magnitude()
        required_acceleration = 0.0
        ratio = 0.0
        boost_estimate = 0.0
        velocity_estimate = final_velocity

        if distance > 1.0:
            direction = offset / distance
            angle = max(0.0001, math.acos(cap(
                direction.dot(start_forward.normalize()), -1.0, 1.0
            )))
            aerial_turn_time = 1.2 * math.sqrt(angle / 9.0)
            tau1 = min(
                T - dt,
                aerial_turn_time * cap(1.0 - 0.4 / angle, 0.0, 1.0)
            )
            usable_time = max(dt, T - tau1)
            required_acceleration = 2.0 * distance / (usable_time * usable_time)
            total_acceleration = agent.boost_accel + throttle_accel
            ratio = required_acceleration / max(1.0, total_acceleration)
            if ratio >= 0.9:
                return None

            tau2 = T - (
                (T - tau1)
                * math.sqrt(1.0 - cap(ratio, 0.0, 1.0))
            )
            boost_time = max(0.0, tau2 - tau1)
            boost_estimate = boost_time * boost_per_second
            velocity_estimate = (
                final_velocity + direction * total_acceleration * boost_time
            )

        if velocity_estimate.magnitude() >= max_speed * 0.9:
            return None

        unlimited = agent.boost_amount == "unlimited"
        available_boost = max(0.0, float(car.boost))
        if not unlimited and (
            available_boost <= 0.0
            or boost_estimate >= available_boost * 0.9
        ):
            return None

        return {
            "double_jump": bool(double_jump),
            "boost": boost_estimate,
            "required_acceleration": required_acceleration,
            "final_velocity": velocity_estimate,
            "ratio": ratio,
            "turn_time": turn_time,
            "turn_distance": turn_distance,
            "remaining_time": T,
        }

    def _party_cannon_best_aerial_candidate(
        self, agent, target, time_remaining, turn_first=False
    ):
        single = self._party_cannon_aerial_candidate(
            agent, target, time_remaining, False, turn_first=turn_first
        )
        double = self._party_cannon_aerial_candidate(
            agent, target, time_remaining, True, turn_first=turn_first
        )
        candidates = [
            candidate for candidate in (single, double)
            if candidate is not None
        ]
        if not candidates:
            return None

        # Match Party Cannon: use the jump mode with the lower boost cost.
        best = min(
            candidates,
            key=lambda item: (item["boost"], item["double_jump"])
        )
        best["single_boost_estimate"] = (
            None if single is None else single["boost"]
        )
        best["double_boost_estimate"] = (
            None if double is None else double["boost"]
        )
        return best

    def _commit_aerial_launch(self, agent, candidate):
        self.aerial_committed = True
        self.jump_type_fast = candidate["double_jump"]
        self.double_jump_time = None
        self.counter = 0
        self.double_jump_complete = False
        self.first_jump_impulse_applied = False
        self.fast_pitchback_logged = False
        self.jump_time = agent.time

        if not agent.me.airborne:
            self.jumping = True
            agent.controller.jump = True
        else:
            self.jumping = False
            self.jump_time = -1.0

        agent.shooting = True
        print(
            f"[AERIAL COMMIT] jump={'DOUBLE' if self.jump_type_fast else 'SINGLE'} "
            f"boost_est={candidate['boost']:.1f} "
            f"single_boost={candidate['single_boost_estimate']} "
            f"double_boost={candidate['double_boost_estimate']} "
            f"required_accel={candidate['required_acceleration']:.0f} "
            f"turn_time={candidate['turn_time']:.2f} "
            f"turn_distance={candidate['turn_distance']:.0f} "
            f"final_speed={candidate['final_velocity'].magnitude():.0f} "
            f"T={candidate['remaining_time']:.2f}",
            flush=True
        )

    def _prepare_aerial_launch(self, agent, time_remaining):
        """Validate contact height/boost before committing to the aerial."""
        if self.aerial_committed:
            return True

        if self.target is None or self.target.z <= 300.0:
            target_z = 0.0 if self.target is None else self.target.z
            print(
                f"[AERIAL REJECT] contact target too low z={target_z:.0f} "
                f"(requires >300)",
                flush=True
            )
            agent.pop()
            agent.shooting = False
            return False

        car = agent.me
        if car.airborne:
            candidate = self._party_cannon_best_aerial_candidate(
                agent, self.target, time_remaining, turn_first=False
            )
            if candidate is None:
                print(
                    f"[AERIAL REJECT] airborne contact unreachable "
                    f"boost={car.boost:.1f} T={time_remaining:.2f}",
                    flush=True
                )
                agent.pop()
                agent.shooting = False
                return False
            self._commit_aerial_launch(agent, candidate)
            return True

        if self.immediate_launch is None:
            velocity_flat = car.velocity.flatten()
            target_direction = (self.target - car.location).flatten().normalize()
            velocity_speed = velocity_flat.magnitude()
            velocity_angle = 0.0
            if velocity_speed > 1.0 and target_direction.magnitude() > 0.001:
                velocity_angle = math.acos(cap(
                    velocity_flat.normalize().dot(target_direction), -1.0, 1.0
                ))
            self.immediate_launch = (
                velocity_angle < 0.6 or velocity_speed < 500.0
            )

        if self.immediate_launch:
            candidate = self._party_cannon_best_aerial_candidate(
                agent, self.target, time_remaining, turn_first=False
            )
            if candidate is None:
                print(
                    f"[AERIAL REJECT] immediate launch lacks reachability "
                    f"boost={car.boost:.1f} T={time_remaining:.2f}",
                    flush=True
                )
                agent.pop()
                agent.shooting = False
                return False
            self._commit_aerial_launch(agent, candidate)
            return True

        turn_candidate = self._party_cannon_best_aerial_candidate(
            agent, self.target, time_remaining, turn_first=True
        )
        if turn_candidate is None:
            print(
                f"[AERIAL REJECT] cannot reach after ground turn "
                f"boost={car.boost:.1f} T={time_remaining:.2f}",
                flush=True
            )
            agent.pop()
            agent.shooting = False
            return False

        drive_target = self.target.flatten()
        local_target = car.local_location(drive_target)
        drive_time = max(
            dt, time_remaining - turn_candidate["turn_time"] - 0.20
        )
        distance = car.location.flatten().dist(drive_target)
        required_speed = cap(distance / drive_time, 500.0, max_speed)
        defaultDrive(agent, required_speed, local_target)

        if abs(agent.controller.steer) < 0.2:
            aligned_candidate = self._party_cannon_best_aerial_candidate(
                agent, self.target, time_remaining, turn_first=False
            )
            if aligned_candidate is not None:
                self._commit_aerial_launch(agent, aligned_candidate)
                return True

        if agent.time - self.aerial_launch_debug_time >= 0.4:
            self.aerial_launch_debug_time = agent.time
            print(
                f"[AERIAL TURN SETUP] steer={agent.controller.steer:.2f} "
                f"turn_time={turn_candidate['turn_time']:.2f} "
                f"turn_distance={turn_candidate['turn_distance']:.0f} "
                f"boost_est={turn_candidate['boost']:.1f} "
                f"T={time_remaining:.2f}",
                flush=True
            )
        return False

    def _select_wall_aerial_jump(self, agent, time_remaining):
        """
        Compare single- and double-jump wall launches against the same
        predicted hitbox contact target. Prefer the single jump unless the
        second impulse meaningfully improves the predicted contact.
        """
        T = max(0.0, float(time_remaining))
        if not self.fast_aerial or T <= 0:
            return False, 0.0, 0.0

        car = agent.me
        base_position = (
            car.location
            + car.velocity * T
            + agent.gravity * (0.5 * T * T)
        )

        # The first wall jump launches along the car's current up axis.
        # Model the held first-jump acceleration exactly as Aerial.run does.
        launch_up = car.up.normalize()
        hold_time = min(T, jump_max_duration)
        first_jump_displacement = (
            launch_up * (
                jump_speed * T
                + jump_acc * hold_time
                * (T - 0.5 * hold_time)
            )
        )
        single_position = base_position + first_jump_displacement

        # Fast aerials release jump for three frames before the second
        # impulse. If contact arrives before that pulse, it cannot help.
        second_jump_delay = jump_max_duration + 3 * dt
        second_jump_time = max(0.0, T - second_jump_delay)
        double_position = (
            single_position
            + launch_up * jump_speed * second_jump_time
        )

        single_error = single_position.dist(self.target)
        double_error = double_position.dist(self.target)

        # Avoid spending the second jump for a negligible prediction gain.
        # A 100-unit margin prevents packet-level prediction noise from
        # repeatedly switching the decision around the threshold.
        use_double = (
            second_jump_time > 0
            and double_error + 100.0 < single_error
        )
        return use_double, single_error, double_error

    def _run_side_wall_takeoff(self, agent, time_remaining):
        """
        Internally route an aerial up a side wall before launching.

        The car may begin on the floor or already be attached to the matching
        side wall. Back walls are never considered. Returns True while this
        method owns the controller; returns False once the aerial can proceed.
        """
        car = agent.me
        ball = self.ball

        # A side-wall aerial only makes sense when the predicted contact is
        # genuinely close to one of the two side walls and above the floor.
        wall_side = 1 if ball.x >= 0 else -1
        wall_gap = 4096.0 - abs(ball.x) - 92.75
        if not (-5 <= wall_gap <= 700) or ball.z < 300:
            self.side_wall_route = False
            return False

        attached_wall = None
        if (
            abs(car.location.x) > 3500
            and abs(car.up.x) > 0.65
            and car.up.x * car.location.x < 0
        ):
            attached_wall = 1 if car.location.x >= 0 else -1

        # A free-flight car or a car attached to the opposite side wall
        # should keep using the ordinary aerial controller.
        if car.airborne and attached_wall is None:
            return False
        if attached_wall is not None and attached_wall != wall_side:
            return False

        # A late intercept is better handled by the normal aerial than by
        # trying to climb a wall that cannot be reached in time.
        if time_remaining <= 0.35 and not self.jumping:
            return False

        goal_direction = (
            _relative_goal_aim_point(agent, self.targets) - ball
        ).flatten().normalize()
        if goal_direction.magnitude() < 0.01:
            goal_direction = Vector(0, -side(agent.team), 0)

        # Keep the car just inside the wall, with its nose lane aligned to
        # the hitbox contact target already calculated by Aerial.
        wall_x = wall_side * 3850.0
        lane_y = self.target.y if self.target is not None else ball.y
        climb_z = max(180.0, min(ball.z - 185.0, 1900.0))
        if attached_wall is not None:
            drive_target = Vector(wall_x, lane_y, climb_z)
            phase = "CLIMB"
        else:
            # From the floor, first reach the wall at the ball's lane.
            drive_target = Vector(wall_x, ball.y, max(100.0, car.location.z))
            phase = "TO WALL"

        local_target = car.local_location(drive_target)
        distance = car.location.dist(drive_target)
        time_for_drive = max(0.18, time_remaining - 0.20)
        speed_required = cap(distance / time_for_drive, 900, 2300)

        # Turn-aware speed: preserve speed on a clean line, but don't boost
        # blindly while the nose is pointed across the field.
        local_angle = abs(math.atan2(local_target.y, local_target.x))
        turn_cap = (
            900 if local_angle > 1.75 else
            1200 if local_angle > 1.30 else
            1650 if local_angle > 0.80 else
            2300
        )
        speed_required = min(speed_required, turn_cap)
        speed = car.velocity.magnitude()

        if attached_wall is None:
            # defaultDrive performs VirxERLU's speed-aware throttle control;
            # unlike a fixed throttle=1, it can ease off before overspeeding.
            defaultDrive(agent, speed_required, local_target)
            boost_angle = local_angle
        else:
            wall_up = Vector(-wall_side, 0, 0)
            target_angles = defaultPD(
                agent, local_target, up=car.local(wall_up)
            )
            defaultThrottle(
                agent, speed_required, target_angles, local_target
            )
            boost_angle = abs(target_angles[1])

        agent.controller.boost = (
            car.boost > 0
            and distance > 550
            and speed < speed_required - 100
            and boost_angle < 0.65
            and not agent.controller.handbrake
        )

        if (
            not hasattr(self, "side_wall_debug_time")
            or agent.time - self.side_wall_debug_time >= 0.35
        ):
            self.side_wall_debug_time = agent.time
            print(
                f"[AERIAL SIDE WALL] {phase} side={wall_side:+d} "
                f"gap={wall_gap:.0f} distance={distance:.0f} "
                f"T={time_remaining:.2f} speed={speed:.0f}/"
                f"{speed_required:.0f} boost={car.boost:.0f}",
                flush=True
            )

        if attached_wall is None:
            return True

        # Start the aerial only once the car has climbed into the ball's
        # height/lane. If the intercept becomes urgent, launch from the
        # closest reachable point rather than continuing to drive past it.
        height_error = abs(car.location.z - climb_z)
        lane_error = abs(car.location.y - lane_y)
        launch_ready = (
            (height_error < 190 and lane_error < 420)
            or (distance < 330)
            or (time_remaining < 0.55 and distance < 650)
        )
        if not launch_ready:
            return True

        wall_candidate = self._party_cannon_best_aerial_candidate(
            agent, self.target, time_remaining, turn_first=False
        )
        if wall_candidate is None or self.target.z <= 300.0:
            print(
                f"[AERIAL SIDE WALL] REJECT boost/contact feasibility "
                f"boost={car.boost:.1f} target_z={self.target.z:.0f} "
                f"T={time_remaining:.2f}",
                flush=True
            )
            self.side_wall_route = False
            return False

        self.side_wall_route = False
        self.side_wall_launched = True
        self.aerial_committed = True
        self.jump_type_fast = wall_candidate["double_jump"]
        self.jumping = True
        self.jump_time = agent.time
        self.double_jump_time = None
        self.counter = 0
        self.double_jump_complete = False
        self.first_jump_impulse_applied = False
        self.fast_pitchback_logged = False
        agent.controller.jump = True
        agent.shooting = True
        print(
            f"[AERIAL SIDE WALL] LAUNCH side={wall_side:+d} "
            f"jump={'DOUBLE' if self.jump_type_fast else 'SINGLE'} "
            f"boost_est={wall_candidate['boost']:.1f} "
            f"required_accel={wall_candidate['required_acceleration']:.0f} "
            f"height_error={height_error:.0f} lane_error={lane_error:.0f} "
            f"T={time_remaining:.2f}",
            flush=True
        )
        return False

    def run(self, agent: VirxERLU):
        # The agent remains interruptible while approaching/turning. The
        # launch commit below sets shooting=True and locks the aerial in.
        T = self.intercept_time - agent.time
        xf = agent.me.location + agent.me.velocity * T + 0.5 * agent.gravity * T * T
        vf = agent.me.velocity + agent.gravity * T

        prediction = agent.ball_prediction_struct
        slices = prediction.slices
        # Select the slice by its absolute game timestamp. The old ceil(T*120)
        # index could drift from the intercept after prediction updates, and
        # the previous 0.1s guard froze the ball at a stale position.
        slice_n = min(
            range(len(slices)),
            key=lambda i: abs(
                slices[i].game_seconds - self.intercept_time
            )
        )
        agent.dbg_2d(f"Shot slice #: {slice_n}")

        aerial_physics = slices[slice_n].physics
        ball = aerial_physics.location
        self.ball = Vector(ball.x, ball.y, ball.z)

        # Final safety gate for direct callers and future selection paths.
        # Fast aerials require both live and predicted ball height above 350.
        if self.fast_aerial and (
            self.ball.z <= 350 or agent.ball.location.z <= 350
        ):
            self.fast_aerial = False
            print(
                f"[AERIAL] Fast mode disabled: ball height "
                f"live={agent.ball.location.z:.0f} "
                f"contact={self.ball.z:.0f} (requires >350)",
                flush=True
            )

        self.ceiling = (
            agent.me.location.z > 2044 - agent.me.hitbox.height * 2
            and not agent.me.jumped
        )

        # Use the predicted ball velocity and Party Cannon's post-hit
        # trajectory model to choose the outgoing shot direction.
        aerial_ball_velocity = Vector(
            aerial_physics.velocity.x,
            aerial_physics.velocity.y,
            aerial_physics.velocity.z
        )
        self.shot_vector = self._party_cannon_shot_direction(
            agent, self.ball, aerial_ball_velocity, T
        )

        # When the ball is close to our net, prioritise a safe outward clear
        # over the normal attacking goal direction.
        own_goal_center = Vector(
            0, -agent.foe_goal.location.y, 300
        )
        own_goal_distance = self.ball.flatten().dist(
            own_goal_center.flatten()
        )
        defensive_clear = own_goal_distance < 2600
        if defensive_clear:
            clear_direction = (
                self.ball - own_goal_center
            ).flatten().normalize()
            if clear_direction.magnitude() > 0.001:
                self.shot_vector = clear_direction
                if (
                    not hasattr(self, "last_defensive_clear_debug")
                    or agent.time - self.last_defensive_clear_debug >= 0.5
                ):
                    self.last_defensive_clear_debug = agent.time
                    print(
                        f"[AERIAL DEFENSIVE CLEAR] own_goal_distance="
                        f"{own_goal_distance:.0f} "
                        f"direction=({clear_direction.x:.2f},"
                        f"{clear_direction.y:.2f})",
                        flush=True
                    )

        
        # Detect a useful backboard rebound for an already-airborne car.
        left_post, right_post = agent.foe_goal_shot

        goal_center = Vector(
            (left_post.x + right_post.x) / 2,
            (left_post.y + right_post.y) / 2,
            300
        )

        # Read the predicted ball velocity at this aerial's intercept.
        prediction = agent.ball_prediction_struct
        backboard_mode = False
        goal_direction = (goal_center - self.ball).normalize()

        if (
            agent.me.airborne
            and prediction is not None
            and 0 <= slice_n < len(prediction.slices)
        ):
            physics = prediction.slices[slice_n].physics
            ball_velocity = Vector(
                physics.velocity.x,
                physics.velocity.y,
                physics.velocity.z
            )

            # Positive means moving towards goal; negative means away.
            towards_goal = ball_velocity.dot(goal_direction)

            near_backboard = (
                abs(self.ball.y - goal_center.y) < 1100
                and self.ball.z > 450
                and abs(self.ball.x) < 3500
            )

            # Only take over for an actual rebound opportunity.
            # Avoid activating for a ball simply travelling into the wall.
            backboard_mode = (
                near_backboard
                and towards_goal < -150
                and 0.15 < T < 2.0
            )

        if backboard_mode:
            safe_goal_target = self._backboard_safe_goal_target(
                agent, self.ball
            )
            self.shot_vector = self._party_cannon_shot_direction(
                agent,
                self.ball,
                aerial_ball_velocity,
                T,
                shot_target_override=safe_goal_target
            )
            if (
                not hasattr(self, "last_backboard_aim_debug")
                or agent.time - self.last_backboard_aim_debug >= 0.5
            ):
                self.last_backboard_aim_debug = agent.time
                print(
                    f"[AERIAL BACKBOARD AIM] ball_x={self.ball.x:.0f} "
                    f"safe_goal_x={safe_goal_target.x:.0f} "
                    f"goal_y={safe_goal_target.y:.0f} "
                    f"shot=({self.shot_vector.x:.3f},"
                    f"{self.shot_vector.y:.3f},"
                    f"{self.shot_vector.z:.3f})",
                    flush=True
                )

        if backboard_mode and (
            not hasattr(self, "last_backboard_debug")
            or agent.time - self.last_backboard_debug >= 0.5
        ):
            self.last_backboard_debug = agent.time
            print(
                f"[AERIAL BACKBOARD] Party Cannon trajectory | "
                f"ball=({self.ball.x:.0f}, {self.ball.y:.0f}, "
                f"{self.ball.z:.0f}) | car_z={agent.me.location.z:.0f} | "
                f"shot_dir=({self.shot_vector.x:.2f}, "
                f"{self.shot_vector.y:.2f}, {self.shot_vector.z:.2f})",
                flush=True
            )

        # Apply Party Cannon's AerialShot wall correction using the
        # same approach distance as the actual hitbox-aware contact target.
        hitbox_half_length = float(
            getattr(agent.me.hitbox, "length", 118.01)
        ) * 0.5
        self.shot_vector, wall_normal, wall_clearance = (
            WallShot.adjust_aerial(
                self.ball,
                self.shot_vector,
                approach_distance=92.75 + hitbox_half_length
            )
        )
        self.wall_shot_active = wall_normal is not None
        self.wall_shot_normal = wall_normal

        # Place the car reference point so the front of its hitbox reaches
        # the corrected contact point at the predicted intercept.
        self.target = self._party_cannon_hitbox_target(
            agent, self.ball, self.shot_vector
        )


        agent.sphere(self.ball, 92.75)

        if self.ceiling:
            self.target -= Vector(z=92)

        # Side-wall setup is part of Aerial itself. It can drive up from the
        # floor or continue climbing when already attached to that side wall.
        if not self.jumping and not self.aerial_committed:
            if self._run_side_wall_takeoff(agent, T):
                return

        # Grounded aerials must pass the launch feasibility check before
        # pressing jump. Already-airborne cars use their live ballistic state.
        if not self.jumping and not self.aerial_committed:
            if not self._prepare_aerial_launch(agent, T):
                return

        # Keep predicting the jump after the input sequence finishes. The
        # car's live velocity already contains completed jump impulses, so
        # only add impulses that will still happen before this intercept.
        if self.jumping or self.jump_time >= 0 or not agent.me.airborne:
            agent.dbg_2d("Jumping")

            if self.jump_time < 0:
                self.jump_type_fast = self.fast_aerial
                self.jumping = True
                self.jump_time = agent.time
                self.double_jump_time = None
                self.counter = 0
                self.double_jump_complete = False
                self.first_jump_impulse_applied = False
                self.fast_pitchback_logged = False

            jump_elapsed = agent.time - self.jump_time

            # Remaining acceleration from holding the first jump.
            tau = max(0.0, jump_max_duration - jump_elapsed)

            # The first-jump impulse is already in the live velocity after
            # the launch frame, so add it only on the frame it is applied.
            if not self.first_jump_impulse_applied:
                vf += agent.me.up * jump_speed
                xf += agent.me.up * jump_speed * T
                self.first_jump_impulse_applied = True

            vf += agent.me.up * jump_acc * tau
            xf += agent.me.up * jump_acc * tau * (T - 0.5 * tau)

            if self.jump_type_fast:
                # The second jump is a three-frame hold, preceded by three
                # explicit release frames. Only the live packet can confirm
                # that Rocket League has consumed the second jump.
                if bool(getattr(agent.me, "doublejumped", False)):
                    self.double_jump_complete = True

                second_jump_already_applied = (
                    self.double_jump_complete
                )
                if not second_jump_already_applied:
                    # Predict the second impulse from the first frame of the
                    # second-jump hold, and retain it until packet confirmation.
                    if self.double_jump_time is not None:
                        second_jump_delay = max(
                            0.0, self.double_jump_time - agent.time
                        )
                    elif jump_elapsed <= jump_max_duration:
                        second_jump_delay = tau + 3 * dt
                    else:
                        second_jump_delay = (
                            max(0, 3 - self.counter) * dt
                        )

                    if T >= second_jump_delay:
                        vf += agent.me.up * jump_speed
                        xf += agent.me.up * jump_speed * (
                            T - second_jump_delay
                        )

                if jump_elapsed <= jump_max_duration:
                    agent.controller.jump = True
                elif self.counter < 3:
                    # Party Cannon explicitly releases jump for three frames
                    # so the game can register a distinct second jump.
                    self.counter += 1
                    agent.controller.jump = False
                elif self.counter < 6:
                    # Hold the second jump for three frames, not a single pulse.
                    self.counter += 1
                    agent.controller.jump = True
                    self.dodging = True
                    if self.counter == 4 and self.double_jump_time is None:
                        self.double_jump_time = agent.time
                else:
                    self.dodging = False
                    self.jumping = False
            elif jump_elapsed <= jump_max_duration:
                agent.controller.jump = True
            else:
                self.jumping = False

        fast_pitchback = False
        if (
            self.jump_type_fast
            and self.jumping
            and 0.02 <= jump_elapsed <= 0.16
            and T > 0.30
            and self.target.z - xf.z > 80
            and agent.me.boost > 0
            and not backboard_mode
            and not self.ceiling
            and virxrlcu.find_landing_plane(
                tuple(agent.me.location),
                tuple(agent.me.velocity),
                agent.gravity.z
            ) != 4
        ):
            # Pitching the nose back briefly turns part of the forward boost
            # into upward acceleration. Include that acceleration in the
            # predicted intercept position so the contact target remains ETA-
            # aware instead of steering toward an unboosted ballistic guess.
            fast_pitchback = True
            pitchback_remaining = min(
                T,
                0.16 - jump_elapsed,
                max(0.0, float(agent.me.boost)) / boost_per_second
            )
            pitchback_angle = 0.35
            pitchback_direction = (
                agent.me.forward * math.cos(pitchback_angle)
                + agent.me.up * math.sin(pitchback_angle)
            ).normalize()
            if pitchback_remaining > 0:
                pitchback_acceleration = (
                    pitchback_direction * agent.boost_accel
                )
                vf += pitchback_acceleration * pitchback_remaining
                xf += pitchback_acceleration * (
                    pitchback_remaining
                    * (T - 0.5 * pitchback_remaining)
                )

        if self.ceiling:
            agent.dbg_2d(f"Ceiling shot")

        delta_x = self.target - xf
        direction = delta_x.normalize()

        agent.line(agent.me.location, agent.me.location + (direction * 250), agent.renderer.black)
        c_vf = vf + agent.me.location
        agent.line(c_vf - Vector(z=100), c_vf + Vector(z=100), agent.renderer.blue)
        agent.line(xf - Vector(z=100), xf + Vector(z=100), agent.renderer.red)
        agent.line(self.target - Vector(z=100), self.target + Vector(z=100), agent.renderer.green)

        
        if not self.dodging:
            # Party Cannon aims at the predicted car-centre contact position.
            # Preserve the special underside/ceiling recovery orientations,
            # otherwise use the full 3D offset and ball-relative up vector.
            aim_vector = (
                delta_x
                if delta_x.magnitude() > 50
                else self.shot_vector
            )
            local_aim = agent.me.local(aim_vector)

            if backboard_mode:
                ball_below_car = (
                    self.ball.z < agent.me.location.z - 80
                )
                defaultPD(
                    agent,
                    local_aim,
                    upside_down=ball_below_car
                )
            elif virxrlcu.find_landing_plane(
                tuple(agent.me.location),
                tuple(agent.me.velocity),
                agent.gravity.z
            ) == 4:
                defaultPD(agent, local_aim, upside_down=True)
            else:
                if self.jumping:
                    # During the jump sequence, keep the car's roof oriented
                    # to world-up while the nose tracks the contact offset.
                    local_up = agent.me.local(Vector(z=1))
                else:
                    # Once launched, roll relative to the ball just as
                    # Party Cannon's AimAt(Location + offset, Direction(ball)).
                    ball_direction = (
                        self.ball - agent.me.location
                    ).normalize()
                    local_up = agent.me.local(ball_direction)
                defaultPD(agent, local_aim, up=local_up)
                if fast_pitchback:
                    # Positive pitch is Volt's nose-up / tilt-back input.
                    # defaultPD still supplies the lateral yaw and roll
                    # corrections needed to stay on the predicted contact line.
                    agent.controller.pitch = 1
                    if not self.fast_pitchback_logged:
                        self.fast_pitchback_logged = True
                        print(
                            f"[AERIAL FAST PITCHBACK] T={T:.2f} "
                            f"vertical_error={delta_x.z:.0f} "
                            f"boost={agent.me.boost:.0f}",
                            flush=True
                        )

        if self.dodging:
            # A neutral second-jump pulse avoids turning the fast aerial into
            # an unintended directional dodge, matching Party Cannon's
            # neutral directional controls during its double-jump pulse.
            agent.controller.steer = 0
            agent.controller.pitch = 0
            agent.controller.yaw = 0
            agent.controller.roll = 0

        # Check the remaining flight against Party Cannon's boost budget.
        # The position/velocity supplied here are Volt's existing predicted
        # values, including the current jump model above.
        if (
            T > 0.25
            and agent.boost_amount != "unlimited"
            and not self.dodging
        ):
            party_cannon_boost_estimate = self._party_cannon_boost_estimate(
                agent, self.target, T, xf, vf
            )
            if party_cannon_boost_estimate is None and not self.fast_aerial:
                # A rejected boost estimate is not proof that the shot is
                # finished or that the car should recover. Keep the aerial
                # tracking its hitbox contact target; the forward-projection
                # controller below independently decides whether boost is
                # actually needed on this frame.
                if not getattr(self, "_boost_reject_logged", False):
                    self._boost_reject_logged = True
                    print(
                        f"[AERIAL BOOST BUDGET] estimate rejected; "
                        f"continuing contact tracking boost={agent.me.boost:.1f} "
                        f"T={T:.2f} distance={delta_x.magnitude():.0f}",
                        flush=True
                    )

        # Party Cannon's forward-projection boost controller. Boost only
        # when the nose is aligned with the full 3D contact offset and the
        # required forward acceleration is high enough to justify it.
        if fast_pitchback and agent.me.boost > 0:
            agent.controller.boost = True
            agent.controller.throttle = 1
        elif T > 0 and delta_x.magnitude() > 1:
            party_cannon_forward_need = (
                delta_x.dot(agent.me.forward) / T
            )
            contact_direction = delta_x.normalize()
            party_cannon_forward_angle = math.acos(cap(
                agent.me.forward.dot(contact_direction),
                -1,
                1
            ))
            agent.controller.boost = (
                party_cannon_forward_need
                >= (agent.boost_accel + throttle_accel)
                * max(dt, 13.0 / 120.0)
                and party_cannon_forward_angle < 0.4
                and agent.me.boost > 0
            )
            agent.controller.throttle = cap(
                party_cannon_forward_need
                / (throttle_accel * max(dt, 1.0 / 120.0)),
                -1,
                1
            )
        else:
            agent.controller.boost = False
            agent.controller.throttle = 0


        # Kamael's contact search and Molten's oriented-hitbox test both
        # distinguish a reachable touch from merely reaching the intercept time.
        contact_ready = False
        if 0.0 <= T <= 0.15:
            predicted_forward, predicted_right, predicted_up = (
                _predict_car_orientation(
                    agent,
                    T,
                    (
                        agent.controller.roll,
                        agent.controller.pitch,
                        agent.controller.yaw
                    )
                )
            )
            contact_gap = _predicted_hitbox_ball_gap(
                agent,
                xf,
                self.ball,
                predicted_forward,
                predicted_right,
                predicted_up
            )
            contact_ready = contact_gap <= 117.75

        if T <= -0.4 or (not self.jumping and T > 1.5 and not virxrlcu.aerial_shot_is_viable(T, agent.boost_accel, tuple(agent.gravity), agent.me.get_raw(agent), tuple(self.target))):
            agent.pop()
            agent.shooting = False
            agent.push(ball_recovery())
        elif contact_ready and ((self.ceiling and self.target.dist(agent.me.location) < 92 + agent.me.hitbox.length and not agent.me.doublejumped and agent.me.location.z < agent.ball.location.z + 92 and self.target.y * side(agent.team) > -4240) or (not self.ceiling and not agent.me.doublejumped and T < 0.1)):
            agent.dbg_2d("Flipping")
            local_target = agent.me.local_location(self.target).flatten().normalize()
            agent.controller.pitch = -local_target.x
            agent.controller.yaw = local_target.y
            agent.controller.jump = True

class half_flip:
    """
    Performs a proper backwards dodge followed by a dodge cancel.

    Unlike flip(..., cancel=True), this always starts with a true
    backwards dodge rather than using an arbitrary target vector.
    """
    def __init__(self):
        self.time = -1
        self.counter = 0

    def run(self, agent: VirxERLU):
        if self.time == -1:
            self.time = agent.time

        elapsed = agent.time - self.time

        # Initial jump
        if elapsed < 0.075:
            agent.controller.jump = True
            agent.controller.pitch = 1
            return

        # Release jump briefly so the dodge becomes available
        if self.counter < 3:
            agent.controller.jump = False
            self.counter += 1
            return

        # Backflip, then cancel it
        if elapsed < 0.20:
            agent.controller.jump = True
            agent.controller.pitch = 1
            return

        if elapsed < 0.40:
            agent.controller.jump = True
            agent.controller.pitch = -1
            return

        # Let recovery take over
        agent.pop()
        agent.push(recovery())
        return True


class kickoff_cheat:
    def __init__(self):
        self.start_time = None

    def run(self, agent: VirxERLU):
        if self.start_time is None:
            self.start_time = agent.time

        # End the cheat if kickoff has moved on or timed out.
        ball_from_centre = agent.ball.location.flat_dist(
            Vector(x=0, y=0, z=0)
        )
        ball_speed = agent.ball.velocity.magnitude()

        side = 1 if agent.team == 0 else -1

        # Support position behind the kickoff.
        target = Vector(
            x=0,
            y=-side * 1800,
            z=0
        )

        local_target = agent.me.local_location(target)
        distance = agent.me.location.flat_dist(target)

        # Never boost during the cheat.
        agent.controller.boost = False

        # Once within the threshold, release control to normal logic.
        if distance <= 250:
            agent.controller.throttle = 0
            agent.controller.steer = 0
            agent.controller.boost = False

            print(
                f"[KICKOFF CHEAT] Support position reached "
                f"(distance={distance:.0f}); returning to normal logic",
                flush=True
            )
            agent.kickoff_done = True
            agent.kickoff_routine_started = False

            agent.pop()
            return

        # Drive toward the support position without boosting or flipping.
        agent.controller.boost = False
        defaultDrive(
            agent,
            min(1400, distance),
            local_target
        )

        # Enforce no boost after defaultDrive sets controls.
        agent.controller.boost = False


class flip:
    def __init__(self, vector, cancel=False):
        vector = vector.flatten().normalize()
        self.pitch = -vector.x
        self.yaw = vector.y
        self.cancel = cancel
        self.time = -1
        self.counter = 0
    def run(self, agent: VirxERLU, manual=False):
        if self.time == -1:
            elapsed = 0
            self.time = agent.time
        else:
            elapsed = agent.time - self.time

        if elapsed < 0.075:
            agent.controller.jump = True

        elif elapsed >= 0.075 and self.counter < 3:
            agent.controller.jump = False
            self.counter += 1

        elif elapsed < 0.4 or (not self.cancel and elapsed < 0.9):
            # The dodge begins here. Record it only once.
            if not getattr(self, "flip_started", False):
                agent.last_flip_time = agent.time
                self.flip_started = True

            agent.controller.jump = True
            agent.controller.pitch = self.pitch
            agent.controller.yaw = self.yaw

        else:
            if not manual:
                agent.pop()

            time_since_flip = agent.time - getattr(
                agent, "last_flip_time", -999.0
            )

            if time_since_flip >= 0.5:
                agent.push(recovery())

            return True


class brake:
    @staticmethod
    def run(agent: VirxERLU, manual=False):
        # current forward velocity
        speed = agent.me.local_velocity().x
        if abs(speed) > 100:
            # apply our throttle in the opposite direction
            agent.controller.throttle = -cap(speed / throttle_accel, -1, 1)
        elif not manual:
            agent.pop()


class goto:
    # Drives towards a designated (stationary) target
    # Optional vector controls where the car should be pointing upon reaching the target
    def __init__(self, target, vector=None, brake=False):
        self.target = target
        self.vector = vector
        self.brake = brake

        self.f_brake = False
        self.rule1_timer = -1
        # Wall-dash state
        self.wall_dash_active = False
        self.wall_dash_tick = 0
        self.wall_dash_lost_contact_time = -1
    def on_side_wall(self, agent):
        car = agent.me

        # The car must be close to a side wall.
        near_wall = abs(car.location.x) > 3750

        # On a side wall, the car's up direction points mostly
        # horizontally and toward the middle of the arena.
        wall_orientation = (
            abs(car.up.x) > 0.65
            and car.up.x * car.location.x < 0
        )

        return near_wall and wall_orientation
    def run(self, agent: VirxERLU, manual=False):
        car_to_target = self.target - agent.me.location
        distance_remaining = car_to_target.flatten().magnitude()

        agent.dbg_2d(f"Distance to target: {round(distance_remaining)}")
        agent.line(self.target - Vector(z=500), self.target + Vector(z=500), (255, 0, 255))

        if self.brake and (self.f_brake or distance_remaining * 0.95 < (agent.me.local_velocity().x ** 2 * -1) / (2 * brake_accel.x)):
            self.f_brake = True
            brake.run(agent, manual=manual)
            return

        if not self.brake and not manual and distance_remaining < 640:
            agent.pop()
            return

        final_target = self.target.copy().flatten()

        if self.vector is not None:
            # See comments for adjustment in jump_shot for explanation
            side_of_vector = sign(self.vector.cross(Vector(z=1)).dot(car_to_target))
            car_to_target_perp = car_to_target.cross(Vector(z=side_of_vector)).normalize()
            adjustment = car_to_target.angle2D(self.vector) * distance_remaining / 3.14
            final_target += car_to_target_perp * adjustment

        final_target = cap_in_field(agent, final_target)  # Some adjustment to the final target to ensure it's inside the field and we don't try to drive through any goalposts to reach it
        local_target = agent.me.local_location(final_target)
        angle_to_target = abs(Vector(x=1).angle2D(local_target))
        angle_to_target = abs(Vector(x=1).angle2D(local_target))
        agent.dbg_2d(f"Angle to target: {round(angle_to_target, 1)}")
        # Wall dash only when already driving on a side wall.
        
        # Start wall-dashing only when we're stably on a side wall,
        # moving reasonably quickly, and have a useful route ahead.
        on_side_wall = (
            not agent.me.airborne
            and abs(agent.me.location.x) > 3500
            and abs(agent.me.up.z) < 0.45
        )

        wall_speed = agent.me.velocity.flatten().magnitude()

        if (
            on_side_wall
            and distance_remaining > 1800
            and angle_to_target < 0.65
            and wall_speed > 400
        ):
            print(
                f"[WALL DASH] ELIGIBLE "
                f"distance={distance_remaining:.0f} "
                f"angle={angle_to_target:.2f} "
                f"speed={wall_speed:.0f}",
                flush=True
            )

            return


        # Never deliberately reverse toward a positioning target.
        # If the target is behind us, turn around and then drive toward it.
        direction = 1

        velocity = defaultDrive(agent, 2300, local_target)[1]
        if distance_remaining < 1280: agent.controller.boost = False
        if velocity == 0: velocity = 1
        # Try a chain wall dash before considering ordinary ground flips.

        # this is to break rule 1's with TM8'S ONLY
        # 251 is the distance between center of the 2 longest cars in the game, with a bit extra
        if len(agent.friends) > 0 and agent.me.local_velocity().x < 50 and agent.controller.throttle == 1 and min(agent.me.location.flat_dist(car.location) for car in agent.friends) < 251:
            if self.rule1_timer == -1:
                self.rule1_timer = agent.time
            elif agent.time - self.rule1_timer > 1.5:
                agent.push(flip(Vector(y=250)))
                return
        elif self.rule1_timer != -1:
            self.rule1_timer = -1

        if agent.me.airborne:
            agent.push(recovery(self.target))
        elif agent.boost_amount != 'unlimited' and agent.me.boost < 60 and angle_to_target < 0.03 and velocity > 500 and distance_remaining / (velocity + dodge_impulse(agent)) > 1.25:
            agent.push(flip(agent.me.local_location(self.target)))
        elif (
            not agent.me.airborne
            and angle_to_target > 2.5
            and agent.me.local_velocity().x < -300
            and distance_remaining > 600
        ):
            agent.push(half_flip())


class shadow:
    def __init__(self):
        self.goto = goto(Vector(), brake=True)

    def run(self, agent: VirxERLU):
        ball_loc = self.get_ball_loc(agent, True)
        target = self.get_target(agent, ball_loc)

        self_to_target = agent.me.location.flat_dist(target)

        if self_to_target < 100 * (agent.me.velocity.magnitude() / 500) and ball_loc.y < -640 and agent.me.velocity.magnitude() < 50 and abs(Vector(x=1).angle2D(agent.me.local_location(agent.ball.location))) > 1:
            agent.pop()
            if len(agent.friends) > 1:
                agent.push(face_target(ball=True))
        else:
            self.goto.target = target
            self.goto.vector = ball_loc * Vector(y=side(agent.team)) if target.y * side(agent.team) < 1280 else None
            self.goto.run(agent)

    def is_viable(self, agent):
        ball_loc = self.get_ball_loc(agent)
        target = self.get_target(agent, ball_loc)
        self_to_target = agent.me.location.flat_dist(target)

        return self_to_target > 320

    def get_ball_loc(self, agent, render=False):
        ball_slice = agent.ball_prediction_struct.slices[min(round(agent.future_ball_location_slice * 1.1), 6)].physics.location
        ball_loc = Vector(ball_slice.x, ball_slice.y)
        if render: agent.sphere(ball_loc + Vector(z=93), 92.75, color=agent.renderer.black)
        ball_loc.y *= side(agent.team)

        if ball_loc.y < -2560 or (ball_loc.y < agent.ball.location.y * side(agent.team)):
            ball_loc = Vector(agent.ball.location.x, agent.ball.location.y * side(agent.team) + 640)

        return ball_loc
    

    def get_target(self, agent: VirxERLU, ball_loc=None):
        if ball_loc is None:
            ball_loc = self.get_ball_loc(agent)

        distance = 2560

        target = Vector(y=(ball_loc.y + distance) * side(agent.team))
        if target.y * side(agent.team) > -1280:
            # use linear algebra to find the proper x coord for us to stop a shot going to the net
            # y = mx + b <- yes, finally! 7th grade math is paying off xD
            p1 = agent.friend_goal.location.flatten()
            p2 = ball_loc * Vector(x=1, y=side(agent.team))
            try:
                m = (p2.y - p1.y) / (p2.x - p1.x)
                b = p1.y - (m * p1.x)
                # x = (y - b) / m
                target.x = (target.y - b) / m
            except ZeroDivisionError:
                target.x = 0
        else:
            target.x = (abs(ball_loc.x) + 320) * sign(ball_loc.x)

        return Vector(target.x, target.y)
    
class support:
    """
    Active second-man positioning.

    Stays close enough to challenge a loose ball, shifts centrally
    when the first man is deep in the opponent's half, and stays
    goal-side when the ball threatens our own half.
    """

    def __init__(self):
        self.goto = goto(Vector(), brake=False)

    def get_target(self, agent):
        side_value = side(agent.team)
        ball = agent.ball.location
        ball_x = ball.x
        ball_y = ball.y * side_value

        # Use a central support lane when first man is deep in attack.
        if ball_y < -2500:
            target_x = ball_x * 0.20
            target_y = ball_y + 1000

        # In the middle third, stay close and offset from the ball.
        elif ball_y < 640:
            target_x = ball_x * 0.35
            target_y = ball_y + 850

        # In our half, support from the goal side rather than
        # pushing forward and leaving the net exposed.
        else:
            target_x = ball_x * 0.50
            target_y = min(5000, ball_y + 650)

        target_y = max(-4800, min(5000, target_y))
        target_x = max(-2800, min(2800, target_x))

        return Vector(target_x, target_y * side_value)
    
    def get_support_pad(self, agent, support_target):
        if agent.me.boost >= 30:
            return None

        candidates = [
            boost for boost in agent.boosts
            if boost.active
            and not boost.large
            and boost.location.flat_dist(agent.me.location) < 850
            and boost.location.flat_dist(support_target) < 650
        ]

        if not candidates:
            return None

        return min(
            candidates,
            key=lambda boost: boost.location.flat_dist(agent.me.location)
        )


    
    def run(self, agent: VirxERLU):
        target = self.get_target(agent)

        # Pick up a nearby small pad only if it doesn't take us
        # far away from our useful support position.
        pad = self.get_support_pad(agent, target)

        if pad is not None:
            target = pad.location

        self.goto.target = target
        self.goto.vector = agent.ball.location
        self.goto.brake = False
        self.goto.run(agent, manual=True)


    def is_viable(self, agent):
        return agent.me.location.flat_dist(self.get_target(agent)) > 250


class defense:
    def __init__(self):
        self.goto = goto(Vector(), brake=True)

    def run(self, agent: VirxERLU):
        ball = self.get_ball_loc(agent, render=True)

        # If the ball gets too close to our goal, abandon the post.
        # Let the normal logic deal with the immediate threat.
        if agent.friend_goal.location.flat_dist(agent.ball.location) < 1000:
            agent.pop()
            return

        target = self.get_target(agent, ball=ball)

        self_to_target = agent.me.location.flat_dist(target)

        if self_to_target < 250:
            agent.pop()

            if agent.me.local_velocity().x > throttle_accel:
                agent.push(brake())
            return

        self.goto.target = target

        # Face the ball while moving to the defensive position.
        self.goto.vector = agent.ball.location

        self.goto.run(agent)

    def is_viable(self, agent):
        return agent.me.location.flat_dist(self.get_target(agent)) > 320

    def get_ball_loc(self, agent: VirxERLU, render=False):
        ball_slice = agent.ball_prediction_struct.slices[
            agent.future_ball_location_slice
        ].physics.location

        ball = Vector(
            ball_slice.x,
            cap(ball_slice.y, -5120, 5120)
        )

        if render:
            agent.sphere(
                ball + Vector(z=93),
                92.75,
                color=agent.renderer.black
            )

        ball.y *= side(agent.team)

        if ball.y < agent.ball.location.y * side(agent.team):
            ball = Vector(
                agent.ball.location.x,
                agent.ball.location.y * side(agent.team) + 640
            )

        return ball

    def get_target(self, agent, ball=None):
        if ball is None:
            ball = self.get_ball_loc(agent)

        left_post = agent.friend_goal.left_post
        right_post = agent.friend_goal.right_post

        # Work in our team's coordinate system.
        ball_x = ball.x

        # Pick whichever post is further from the ball.
        if ball_x >= 0:
            target = left_post
        else:
            target = right_post

        target = target.copy()

        # Move slightly forward from the goal line so the car
        # sits right beside the post instead of inside the wall.
        target.y -= 100 * side(agent.team)

        # Move slightly inward from the post.
        target.x -= sign(target.x) * 70

        return target.flatten()
class retreat:
    def __init__(self):
        self.goto = goto(Vector(), brake=True)

    def run(self, agent: VirxERLU):
        ball = self.get_ball_loc(agent, render=True)
        target = self.get_target(agent, ball=ball)

        self_to_target = agent.me.location.flat_dist(target)

        if self_to_target < 250:
            agent.pop()

            if agent.me.local_velocity().x > throttle_accel:
                agent.push(brake())
            return

        self.goto.target = target
        self.goto.run(agent)

    def is_viable(self, agent):
        return agent.me.location.flat_dist(self.get_target(agent)) > 320

    def get_ball_loc(self, agent: VirxERLU, render=False):
        ball_slice = agent.ball_prediction_struct.slices[agent.future_ball_location_slice].physics.location
        ball = Vector(ball_slice.x, cap(ball_slice.y, -5120, 5120))
        if render: agent.sphere(ball + Vector(z=93), 92.75, color=agent.renderer.black)
        ball.y *= side(agent.team)

        if ball.y < agent.ball.location.y * side(agent.team):
            ball = Vector(agent.ball.location.x, agent.ball.location.y * side(agent.team) + 640)

        return ball

    def get_target(self, agent: VirxERLU, ball=None):
        target = None
        if ball is None:
            ball = self.get_ball_loc(agent)

        team_to_ball = [car.location.flat_dist(ball) for car in agent.friends if car.location.y * side(agent.team) >= ball.y - 50 and abs(car.location.x) < abs(ball.x)]
        self_to_ball = agent.me.location.flat_dist(ball)
        team_to_ball.append(self_to_ball)
        team_to_ball.sort()

        if agent.me.location.y * side(agent.team) >= ball.y - 50 and abs(agent.me.location.x) < abs(ball.x):
            if len(agent.friends) == 0 or abs(ball.x) < 900 or team_to_ball[-1] is self_to_ball:
                target = agent.friend_goal.location
            elif team_to_ball[0] is self_to_ball:
                target = agent.friend_goal.right_post if ball.x * side(agent.team) > 0 else agent.friend_goal.left_post

        if target is None:
            if len(agent.friends) <= 1:
                target = agent.friend_goal.location
            else:
                target = agent.friend_goal.left_post if ball.x * side(agent.team) > 0 else agent.friend_goal.right_post

        target = target.copy()
        target.y += 250 * side(agent.team) if len(agent.friends) == 0 or abs(ball.x) < 900 or team_to_ball[-1] is self_to_ball else -245 * side(agent.team)

        return target.flatten()


class face_target:
    def __init__(self, target=None, ball=False):
        self.target = target
        self.ball = ball
        self.start_loc = None
        self.counter = 0

    @staticmethod
    def get_ball_target(agent):
        ball = agent.ball_prediction_struct.slices[agent.min_intercept_slice].physics.location
        return Vector(ball.x, cap(ball.y, -5120, 5120))

    def run(self, agent: VirxERLU):
        if self.ball:
            target = self.get_ball_target(agent) - agent.me.location.flatten()
        else:
            target = agent.me.velocity.flatten() if self.target is None else (self.target - agent.me.location).flatten()

        if agent.gravity.z < -550 and agent.gravity.z > -750:
            if self.counter == 0 and abs(Vector(x=1).angle(target)) <= 0.05:
                agent.pop()
                return

            if self.counter == 0 and agent.me.airborne:
                self.counter = 3

            if self.counter < 3:
                self.counter += 1

            target = agent.me.local(target)
            if self.counter < 3:
                agent.controller.jump = True
            elif agent.me.airborne and abs(Vector(x=1).angle(target)) > 0.05:
                defaultPD(agent, target)
            else:
                agent.pop()
        else:
            target = agent.me.local(target)
            angle_to_target = abs(Vector(x=1).angle2D(target))
            if angle_to_target > 0.1:
                if self.start_loc is None:
                    self.start_loc = agent.me.location

                direction = 1

                agent.controller.steer = cap(target.y / 100, -1, 1) * direction
                agent.controller.throttle = direction
                agent.controller.handbrake = True
            else:
                agent.pop()
                if self.start_loc is not None:
                    agent.push(goto(self.start_loc, target, True))


class goto_boost:
    # very similar to goto() but designed for grabbing boost
    def __init__(self, boost):
        self.boost = boost
        self.goto = goto(self.boost.location)

    def run(self, agent: VirxERLU):
        if not self.boost.active:
            agent.pop()
            return

        self.goto.vector = agent.ball.location if not self.boost.large and self.boost.location.flat_dist(agent.me.location) > 640 else None
        self.goto.run(agent, manual=True)


class jump_shot:
    # Hits a target point at a target time towards a target direction
    def __init__(self, intercept_time, targets=None):
        self.ball_location = None
        self.shot_vector = None
        self.offset_target = None
        self.intercept_time = intercept_time
        self.targets = targets
        self.goal_aim_point = None
        # Flags for what part of the routine we are in
        self.jumping = False
        self.dodging = False
        self.counter = 0
        self.jump_time = -1
        self.needed_jump_time = -1
        self._orientation_logged = False
        self.quick_shot = False
        self.side_mode = False
        self.last_side_debug_time = -1
        self.patience = shot_patience()
        self.wall_shot_active = False
        self.wall_shot_normal = None

    def update(self, shot):
        self.intercept_time = shot.intercept_time
        self.targets = shot.targets
    def needs_half_flip(self, agent):
        if self.targets is None:
            return False

        if self.intercept_time <= agent.time:
            return False

        ball_slice = _safe_prediction_slice(
            agent, self.intercept_time - agent.time
        )
        if ball_slice is None:
            return False

        ball = ball_slice.physics.location
        ball_location = Vector(ball.x, ball.y, ball.z)

        direction = (ball_location - agent.me.location).normalize()

        if self.goal_aim_point is None:
            self.goal_aim_point = _relative_goal_aim_point(agent, self.targets)
        shot_vector = (
            self.goal_aim_point - ball_location
        ).flatten().normalize()

        offset_target = ball_location - shot_vector * agent.best_shot_value

        local_target = agent.me.local_location(offset_target)

        return local_target.x < 0


    def run(self, agent: VirxERLU):
        print(
            f"[JUMP SHOT RUN] id={id(self)} "
            f"T={self.intercept_time - agent.time:.3f} "
            f"jumping={self.jumping} counter={self.counter} "
            f"boost={agent.me.boost:.0f}",
            flush=True
        )
        if not agent.shooting:
            agent.shooting = True

        self.intercept_time = self.patience.adjust(
            agent, self.intercept_time, self.targets
        )
        T = self.intercept_time - agent.time
        # Capping T above 0 to prevent division problems
        time_remaining = cap(T, 0.000001, 6)

        if not self.jumping or self.ball_location is None:
            prediction = getattr(agent, "ball_prediction_struct", None)
            slices = getattr(prediction, "slices", None) if prediction is not None else None

            if not slices:
                agent.pop()
                agent.shooting = False
                agent.shot_weight = -1
                agent.shot_time = -1
                if agent.me.airborne:
                    agent.push(recovery())
                return

            slice_n = round(T * 120) - 1
            slice_n = max(0, min(slice_n, len(slices) - 1))

            agent.dbg_2d(f"Shot slice #: {slice_n}")

            ball = slices[slice_n].physics.location
            self.ball_location = Vector(ball.x, ball.y, ball.z)

            self.needed_jump_time = virxrlcu.get_jump_time(
                ball.z - agent.me.location.z,
                agent.me.velocity.z,
                agent.gravity.z
            )

        # Always aim the contact toward the opponent's goal.
        # Never use car-to-ball direction as the shot direction:
        # that can put the approach point on the wrong side of the ball.
        if self.goal_aim_point is None:
            self.goal_aim_point = _relative_goal_aim_point(agent, self.targets)
        target_center = self.goal_aim_point

        self.shot_vector = (
            target_center - self.ball_location
        ).flatten().normalize()

        # Apply Party Cannon's wall-shot contact-angle correction before
        # building the approach target, so all existing contact choices use
        # the corrected shot direction.
        self.wall_shot_active = False
        self.wall_shot_normal = None
        self.shot_vector, wall_normal, wall_clearance = WallShot.adjust_jump(
            self.ball_location, self.shot_vector
        )
        if wall_normal is not None:
            self.wall_shot_active = True
            self.wall_shot_normal = wall_normal
            print(
                f"[WALL JUMP SHOT] clearance={wall_clearance:.1f} "
                f"normal=({wall_normal.x:.0f},{wall_normal.y:.0f},"
                f"{wall_normal.z:.0f})",
                flush=True
            )

        # Approach from behind the ball relative to the opponent's goal.
        self.offset_target = (
            self.ball_location
            - self.shot_vector * agent.best_shot_value
        )
        contact_label = getattr(self, "contact_label", None)
        refreshed_contact = _contact_approach_from_label(
            self.ball_location,
            self.shot_vector,
            contact_label,
            agent.best_shot_value
        )
        if refreshed_contact is not None:
            self.offset_target = refreshed_contact
            self.contact_point = (
                self.ball_location
                + (refreshed_contact - self.ball_location).normalize() * 92.75
            )
            self.contact_approach_target = refreshed_contact.copy()
            print(
                f"[JUMP CONTACT REFRESH] {contact_label} "
                f"point={self.contact_point} approach={self.offset_target}",
                flush=True
            )

        if self.side_mode:
            # Rebuild the lateral setup from the latest predicted intercept
            # every frame. The car approaches from the side opposite the goal.
            left_of_shot = Vector(
                -self.shot_vector.y,
                self.shot_vector.x,
                0
            ).normalize()
            intercept_length = agent.me.location.flat_dist(
                self.ball_location
            )
            if self.side_lateral_distance is None:
                self.side_lateral_distance = intercept_length * 0.5
            lateral_distance = self.side_lateral_distance
            side_sign = 1 if self.approach_side == "right" else -1
            self.offset_target = (
                self.ball_location
                - left_of_shot * lateral_distance * side_sign
            )
            self.contact_point = (
                self.ball_location
                - left_of_shot * 92.75 * side_sign
            )
            self.contact_approach_target = self.offset_target.copy()
            if (
                self.last_side_debug_time < 0
                or agent.time - self.last_side_debug_time >= 0.35
            ):
                self.last_side_debug_time = agent.time
                print(
                    f"[SIDE SHOT SETUP] intercept_distance={intercept_length:.0f} "
                    f"lateral_distance={lateral_distance:.0f} "
                    f"ball=({self.ball_location.x:.0f},{self.ball_location.y:.0f}) "
                    f"setup=({self.offset_target.x:.0f},{self.offset_target.y:.0f})",
                    flush=True
                )

        if self.wall_shot_active and not self.side_mode:
            # Party Cannon adds a small tangential offset and compensates
            # the wall target for gravity during the required jump time.
            normal = self.wall_shot_normal
            tangent = self.shot_vector - normal * self.shot_vector.dot(normal)
            if tangent.magnitude() > 0.001:
                self.offset_target -= tangent.normalize() * 25

            if abs(normal.z) < 0.95:
                self.offset_target = Vector(
                    self.offset_target.x,
                    self.offset_target.y,
                    self.ball_location.z + cap(
                        self.offset_target.z - self.ball_location.z,
                        -120,
                        120
                    )
                )
                self.offset_target -= agent.gravity * (
                    0.5 * self.needed_jump_time ** 2
                )
            self.contact_approach_target = self.offset_target.copy()

        print(
            f"[JUMP SHOT AIM FIX] "
            f"ball=({self.ball_location.x:.0f},{self.ball_location.y:.0f}) "
            f"target=({target_center.x:.0f},{target_center.y:.0f}) "
            f"shot_dir=({self.shot_vector.x:.2f},{self.shot_vector.y:.2f}) "
            f"offset=({self.offset_target.x:.0f},{self.offset_target.y:.0f})",
            flush=True
        )
        agent.sphere(self.ball_location, 92.75)

        car_to_ball = self.ball_location - agent.me.location
        final_target = self.offset_target.copy().flatten()
        Tj = T - self.needed_jump_time * 1.15
        agent.dbg_2d(f"Needed jump time: {round(self.needed_jump_time, 2)}")

        if Tj > 0 and self.targets is not None and not self.side_mode:
            # Normal jump shots may use the generic flank route. A side shot
            # must preserve its deliberately selected lateral setup point.
            final_target = _shot_approach_target(
                agent, self.ball_location, final_target, self.shot_vector, Tj
            )

        distance_remaining = final_target.flat_dist(agent.me.location)

        # Some adjustment to the final target to ensure it's inside the field and we don't try to drive through any goalposts or walls to reach it (again)
        final_target = cap_in_field(agent, final_target)
        local_final_target = agent.me.local_location(final_target)

        # whether we should go forwards or backwards
        angle_to_target = abs(Vector(x=1).angle2D(local_final_target))
        direction = 1

        # drawing debug lines to show the dodge point and final target (which differs due to the adjustment)
        agent.line(agent.me.location, self.offset_target, agent.renderer.white)
        agent.line(self.offset_target-Vector(z=100), self.offset_target+Vector(z=100), agent.renderer.green)
        agent.line(final_target-Vector(z=100), final_target+Vector(z=100), agent.renderer.purple)

        vf = agent.me.velocity + agent.gravity * T

        distance_remaining = agent.me.local_location(self.offset_target).x if agent.me.airborne else distance_remaining
        distance_remaining -= agent.me.hitbox.length / 3
        speed_required = distance_remaining / time_remaining
        agent.dbg_2d(f"Speed required: {round(speed_required, 2)}")

        ball_speed_toward_shot = agent.ball.velocity.dot(self.shot_vector)

        if (
            speed_required < 1900
            and agent.me.boost > 50
            and T > 2
            and distance_remaining > 2560
            and ball_speed_toward_shot > 1000    
        ):
            agent.dbg_2d(
                f"Building speed | Ball speed toward shot: {round(ball_speed_toward_shot)}"
            )
            speed_required *= 0.75

        if not self.jumping:
            agent.dbg_2d(f"jump time: {self.needed_jump_time}")
            print(
                f"[SHOT APPROACH] "
                f"boost={agent.me.boost:.0f} "
                f"T={T:.2f} "
                f"ball_speed={agent.ball.velocity.flatten().magnitude():.0f} "
                f"ball_x={agent.me.local_location(agent.ball.location).x:.0f} "
                f"jumping={self.jumping} "
                f"counter={self.counter} "
                f"jump_time={self.needed_jump_time:.2f}",
                flush=True
            )

            # Normal driving still uses the predicted ball timing so we don't arrive
            # too early. However, once we're committed to a forward power dodge,
            # don't aggressively brake in the final few frames before the dodge.
            #
            # The goal is to arrive at the ball at the correct time, while preserving
            # enough forward momentum for the dodge to actually go through the ball.

            current_forward_speed = agent.me.local_velocity().x

            power_dodge_window = (
                T < 0.35
                and T > 0.1
                and agent.me.local_location(agent.ball.location).x > 0
                and current_forward_speed > 700
            )

            drive_speed = speed_required * direction

            if power_dodge_window and direction == 1:
                # Still slow down if we're substantially too fast, but don't allow
                # defaultDrive to turn the final approach into a hard brake.
                minimum_final_speed = min(current_forward_speed, 1200)
                drive_speed = max(drive_speed, minimum_final_speed)

            velocity = defaultDrive(agent, drive_speed, local_final_target)[1]

            if velocity == 0:
                velocity = 1

            local_offset_target = agent.me.local_location(self.offset_target.flatten())
            local_vf = agent.me.local(vf.flatten())
            time = distance_remaining / (velocity + dodge_impulse(agent))


            if (
                (
                    self.side_mode
                    and distance_remaining < 180
                    and T <= self.needed_jump_time * 1.08
                )
                or (
                    (
                        abs(velocity) < 100
                        and distance_remaining < agent.me.hitbox.length / 2
                    )
                    or (
                        abs(local_offset_target.y) < 92
                        and direction * local_vf.x >= direction * (
                            local_offset_target.x - agent.me.hitbox.length / 3
                        )
                        and direction * local_offset_target.x > 0
                    )
                ) and T <= self.needed_jump_time * 1.08
            ):
                self.quick_shot = T <= 0.45
                self.jumping = True
                print(
                    f"[JUMP SHOT TYPE] quick={self.quick_shot} T={T:.3f}",
                    flush=True
                )
            elif T <= self.needed_jump_time or (
                Tj > 0
                and distance_remaining > 50
                and not virxrlcu.jump_shot_is_viable(
                    T,
                    agent.boost_accel,
                    tuple(agent.gravity),
                    agent.me.get_raw(agent),
                    self.offset_target.z,
                    tuple((final_target - agent.me.location).normalize()),
                    distance_remaining
                )
            ):
                time_expired = T <= self.needed_jump_time

                print(
                    f"[JUMP SHOT ABORT] phase=approach "
                    f"reason={'time_expired' if time_expired else 'not_viable'} "
                    f"id={id(self)} "
                    f"T={T:.3f} Tj={Tj:.3f} "
                    f"distance={distance_remaining:.1f} "
                    f"needed_jump={self.needed_jump_time:.3f} "
                    f"boost={agent.me.boost:.0f}",
                    flush=True
                )

                agent.pop()
                agent.shooting = False
                agent.shot_weight = -1
                agent.shot_time = -1

                if agent.me.airborne:
                    agent.push(recovery())
            elif agent.boost_amount != 'unlimited' and agent.me.boost < 48 and angle_to_target < 0.03 and velocity > 600 and time >= self.needed_jump_time * 1.15 + 1.5:
                if agent.gravity.z < -450 and time < 5:
                    agent.push(wave_dash(agent.me.local_location(self.offset_target)))
                else:
                    agent.push(flip(agent.me.local_location(self.offset_target)))
            elif (
                agent.boost_amount != 'unlimited'
                and direction == -1
                and distance_remaining > 2560
                and velocity < 200
                and time >= self.needed_jump_time * 1.15 + 2
                and agent.me.local_location(agent.ball.location).x < -250
            ):
                agent.push(flip(agent.me.local_location(self.offset_target), True))
        else:
            if self.jump_time == -1:
                self.jump_time = agent.time

            jump_elapsed = agent.time - self.jump_time
            tau = max(0.0, jump_max_duration - jump_elapsed)

            xf = agent.me.location + agent.me.velocity * T + 0.5 * agent.gravity * T * T

            if jump_elapsed == 0:
                vf += agent.me.up * jump_speed
                xf += agent.me.up * jump_speed * T

            hf = vf.z
            vf += agent.me.up * jump_acc * tau
            xf += agent.me.up * jump_acc * tau * (T - 0.5 * tau)

            delta_x = self.offset_target - xf
            d_direction = delta_x.normalize()

            # ORIENT THE NOSE DURING THE EXISTING JUMP WINDOW.
            # First steer toward the ball's horizontal position, then use S
            # (positive pitch) to raise the nose when the ball is airborne
            # and above the car. This adds no waiting phase and leaves the
            # existing counter-3 dodge trigger intact.
            if self.counter < 3 and not self.dodging:
                local_ball = agent.me.local_location(self.ball_location)
                defaultPD(agent, local_ball.flatten())

                ball_is_airborne = self.ball_location.z > 130
                ball_is_above_car = self.ball_location.z > agent.me.location.z + 65
                hold_s = (
                    ball_is_airborne
                    and ball_is_above_car
                    and not self.quick_shot
                )

                if hold_s:
                    agent.controller.pitch = 1

                if not self._orientation_logged:
                    print(
                        f"[JUMP SHOT ORIENT] T={T:.3f} "
                        f"ball_z={self.ball_location.z:.0f} "
                        f"car_z={agent.me.location.z:.0f} "
                        f"hold_S={hold_s} counter={self.counter}",
                        flush=True
                    )
                    self._orientation_logged = True

            if direction == 1 and abs(agent.me.forward.dot(d_direction)) > 0.5 and self.counter < 3:
                delta_v = delta_x.dot(agent.me.forward) / T
                if agent.me.boost > 0 and delta_v >= agent.boost_accel * min_boost_time:
                    agent.controller.boost = True
                    delta_v -= agent.boost_accel * min_boost_time

                if abs(delta_v) > throttle_accel * min_boost_time:
                    agent.controller.throttle = cap(delta_v / (throttle_accel * min_boost_time), -1, 1)

            
            # Advance through the jump sequence without getting stuck
            # indefinitely at counter == 3.

            if T <= -0.8 or (not agent.me.airborne and self.counter >= 3):
                print(
                    f"[JUMP SHOT ABORT] phase=jump "
                    f"reason={'intercept_expired' if T <= -0.8 else 'landed_before_dodge'} "
                    f"id={id(self)} "
                    f"T={T:.3f} airborne={agent.me.airborne} "
                    f"counter={self.counter} "
                    f"jump_elapsed={jump_elapsed:.3f} "
                    f"boost={agent.me.boost:.0f}",
                    flush=True
                )

                agent.pop()
                agent.shooting = False
                agent.shot_weight = -1
                agent.shot_time = -1
                agent.push(recovery())
                return

            if self.counter == 3:
                local_target = agent.me.local_location(
                    self.offset_target
                ).flatten()

                # Only dodge if the target is still in front and close enough
                # for the dodge to have a realistic chance of making contact.
                close_enough = (
                    agent.me.location.dist(self.offset_target)
                    < (92.75 + agent.me.hitbox.length) * 1.02
                )

                if close_enough and (local_target.x > 0 or self.side_mode):
                    # Aim the dodge at the predicted ball contact itself,
                    # not at the approach point behind the ball. The selected
                    # centre/left/right contact has already shaped that approach.
                    # This also gives quick shots a directional flip without
                    # adding the S-tilt they do not have time to perform.
                    local_ball_for_dodge = agent.me.local_location(
                        self.ball_location
                    ).flatten()

                    if local_ball_for_dodge.magnitude() > 1:
                        dodge_direction = local_ball_for_dodge.normalize()
                    else:
                        dodge_direction = Vector(x=1)

                    agent.controller.pitch = -dodge_direction.x
                    agent.controller.yaw = dodge_direction.y
                    agent.controller.jump = True

                    agent.last_flip_time = agent.time
                    self.dodging = True
                    self.counter = 4

                elif local_target.x <= 0 or (
                    agent.me.location.dist(self.offset_target)
                    > (92.75 + agent.me.hitbox.length) * 1.02 + 150
                    and T < 0.12
                ):
                    print(
                        f"[JUMP SHOT NO DODGE] id={id(self)} "
                        f"local_target_x={local_target.x:.1f} "
                        f"distance={agent.me.location.dist(self.offset_target):.1f} "
                        f"T={T:.3f} counter={self.counter}",
                        flush=True
                    )
                    # Do not keep waiting for a dodge opportunity that has passed.
                    self.counter = 5

            elif self.counter == 4:
                # The dodge has started. Let the existing recovery/timeout
                # logic take over instead of repeatedly initiating a new dodge.
                self.dodging = True

            elif self.counter == 5:
                print(
                    f"[JUMP SHOT ABORT] phase=jump "
                    f"reason=no_dodge_window id={id(self)} "
                    f"T={T:.3f} counter={self.counter}",
                    flush=True
                )
                # No useful dodge opportunity remained.
                agent.pop()
                agent.shooting = False
                agent.shot_weight = -1
                agent.shot_time = -1
                agent.push(ball_recovery())
                return

            # Hold jump long enough to reliably leave the ground.
            # The old hf <= offset_target.z check compared vertical
            # velocity against world height and could release jump too early.
            minimum_jump_hold = 0.06

            if (
                jump_elapsed <= jump_max_duration
                and (
                    jump_elapsed <= minimum_jump_hold
                    or hf <= self.offset_target.z
                )
            ):
                agent.controller.jump = True
            elif self.counter < 3:
                self.counter += 1

        l_vf = vf + agent.me.location
        agent.line(l_vf-Vector(z=100), l_vf+Vector(z=100), agent.renderer.red)


class ground_shot:
    # Hits a target point at a target time towards a target direction
    def __init__(self, intercept_time, targets=None):
        self.ball_location = None
        self.shot_vector = None
        self.offset_target = None
        self.intercept_time = intercept_time
        self.targets = targets

    def update(self, shot):
        self.intercept_time = shot.intercept_time
        self.targets = shot.targets
    def needs_half_flip(self, agent):
        if self.targets is None:
            return False

        if self.intercept_time <= agent.time:
            return False

        slice_n = round((self.intercept_time - agent.time) * 120) - 1

        if slice_n < 0:
            slice_n = 0

        ball = agent.ball_prediction_struct.slices[slice_n].physics.location
        ball_location = Vector(ball.x, ball.y, ball.z)

        direction = (ball_location - agent.me.location).normalize()

        shot_vector = direction.clamp2D(
            (self.targets[0] - ball_location).normalize(),
            (self.targets[1] - ball_location).normalize()
        )

        offset_target = ball_location - shot_vector * agent.best_shot_value

        local_target = agent.me.local_location(offset_target)

        return local_target.x < 0

    def run(self, agent: VirxERLU):
        if not agent.shooting:
            agent.shooting = True

        T = self.intercept_time - agent.time
        # Capping T above 0 to prevent division problems
        time_remaining = cap(T, 0.000001, 6)

        if T > 0.1 or self.ball_location is None:
            slice_n = round(T * 120) - 1
            agent.dbg_2d(f"Shot slice #: {slice_n}")

            ball = agent.ball_prediction_struct.slices[slice_n].physics.location
            self.ball_location = Vector(ball.x, ball.y, ball.z)

        direction = (self.ball_location - agent.me.location).normalize()
        self.shot_vector = direction if self.targets is None else direction.clamp2D((self.targets[0] - self.ball_location).normalize(), (self.targets[1] - self.ball_location).normalize())
        self.offset_target = self.ball_location - (self.shot_vector * agent.best_shot_value)
        agent.sphere(self.ball_location, 92.75)

        l_ball = agent.me.local(agent.ball.location)
        car_to_ball = agent.ball.location - agent.me.location
        if abs(l_ball.y) < 92.75 + agent.me.hitbox.width / 2 and abs(l_ball.z) < 92.75 + agent.me.hitbox.height / 2:
            final_target = agent.ball.location - (self.shot_vector * agent.best_shot_value)
            distance_remaining = final_target.flat_dist(agent.me.location) - agent.me.hitbox.length / 3
            speed_required = 2300
            agent.dbg_2d(f"Max speed")
        else:
            # Some adjustment to the final target to ensure it's inside the field and we don't try to drive through any goalposts or walls to reach it
            final_target = self.offset_target.copy().flatten()

            if self.targets is not None:
                # whether we are to the left or right of the shot vector
                side_of_shot = sign(self.shot_vector.cross(Vector(z=1)).dot(car_to_ball))
                car_to_offset_target = final_target - agent.me.location
                car_to_offset_perp = car_to_offset_target.cross(Vector(z=side_of_shot))  # perpendicular

                # The adjustment causes the car to circle around the dodge point in an effort to line up with the shot vector
                # The adjustment slowly decreases to 0 as the bot nears the time to jump
                adjustment = car_to_offset_target.angle2D(self.shot_vector) * T * 500  # size of adjustment
                # we don't adjust the final target if we are already jumping
                final_target += car_to_offset_perp.normalize() * adjustment

            distance_remaining = final_target.flat_dist(agent.me.location) - agent.me.hitbox.length / 3
            speed_required = distance_remaining / time_remaining
            agent.dbg_2d(f"Speed required: {speed_required}")

            ball_speed_toward_shot = agent.ball.velocity.dot(self.shot_vector)

            if (
                speed_required < 1900
                and agent.me.boost > 50
                and T > 2
                and distance_remaining > 2560
                and ball_speed_toward_shot > 1000    
            ):
                agent.dbg_2d(
                    f"Building speed | Ball speed toward shot: {round(ball_speed_toward_shot)}"
                )
                speed_required *= 0.75

        # Some adjustment to the final target to ensure it's inside the field and we don't try to drive through any goalposts or walls to reach it (again)
        final_target = cap_in_field(agent, final_target)
        local_final_target = agent.me.local_location(final_target)

        # the angle to the final target, in radians
        angle_to_target = abs(Vector(x=1).angle2D(local_final_target))
        local_ball = agent.me.local_location(agent.ball.location)

        # Only half-flip for genuine repositioning.
        # Never half-flip when the ball is already in front of the car
        # and we're close enough to be making a shot.
        if (
            angle_to_target >= 1.6
            and agent.me.local_velocity().x <= 1000
            and local_ball.x < -250
            and agent.me.location.flat_dist(agent.ball.location) > 700
        ):
            agent.push(half_flip())
            return

        direction = 1

        # drawing debug lines to show the dodge point and final target (which differs due to the adjustment)
        agent.line(agent.me.location, self.offset_target, agent.renderer.white)
        agent.line(self.offset_target-Vector(z=100), self.offset_target+Vector(z=100), agent.renderer.green)
        agent.line(final_target-Vector(z=100), final_target+Vector(z=100), agent.renderer.purple)

        velocity = defaultDrive(agent, speed_required * direction, local_final_target)[1]
        if velocity == 0: velocity = 1

        local_offset_target = agent.me.local_location(self.offset_target.flatten())
        time = distance_remaining / (velocity + dodge_impulse(agent))

        vf = agent.me.velocity + agent.gravity * T
        local_vf = agent.me.local(vf.flatten())

        if T < 0.35 and T > 0.1 and min(abs(velocity) + dodge_impulse(agent), 2300) <= (abs(speed_required) if agent.me.boost > 12 else 1900) and ((abs(velocity) < 100 and distance_remaining < agent.me.hitbox.length / 2) or (abs(local_offset_target.y) < 92 and direction * local_vf.x >= direction * (local_offset_target.x - agent.me.hitbox.length / 3) and direction * local_offset_target.x > 0)):
            agent.push(flip(agent.me.local_location(self.offset_target), cancel=angle_to_target > 2))
        elif agent.me.airborne:
            agent.push(recovery(final_target if T > 0.5 else None))
        elif T <= 0 or (T > 0.35 and distance_remaining > 50 and not virxrlcu.ground_shot_is_viable(T, agent.boost_accel, agent.me.get_raw(agent), self.offset_target.z, tuple((final_target - agent.me.location).normalize()), distance_remaining)):
            # If we're out of time or not fast enough, we pop
            agent.pop()
            agent.shooting = False
            agent.shot_weight = -1
            agent.shot_time = -1
            if agent.me.airborne:
                agent.push(recovery())
        elif agent.boost_amount != 'unlimited' and agent.me.boost < 48 and angle_to_target < 0.03 and velocity > 500 and T > 1 and time >= 1.5:
            speed_gain_routine = wave_dash if agent.gravity.z < -450 and time < 3 and time > 1 else flip
            agent.push(speed_gain_routine(agent.me.local_location(self.offset_target)))
class emergency_clear:
    """
    Emergency defensive clear.

    The goal is not to make a precise shot.
    The goal is to get the ball away from our goal as quickly as possible.
    """

    def __init__(self):
        self.start_time = -1
        self.target = None

    def run(self, agent: VirxERLU):
        if self.start_time == -1:
            self.start_time = agent.time

        # ---------------------------------------------------------
        # Pick a safe direction to clear the ball.
        # Clear toward the nearest side of the field.
        # ---------------------------------------------------------
        ball = agent.ball.location

        if self.target is None:
            # Choose the side with less distance to travel.
            if ball.x >= 0:
                self.target = Vector(x=-3500, y=ball.y)
            else:
                self.target = Vector(x=3500, y=ball.y)

        # Keep the target inside the field.
        self.target = cap_in_field(agent, self.target)

        # ---------------------------------------------------------
        # We want to hit the ball from behind it, relative to
        # the direction we want the ball to travel.
        # ---------------------------------------------------------
        clear_direction = (self.target - ball).flatten().normalize()

        hit_target = ball - clear_direction * agent.best_shot_value

        local_target = agent.me.local_location(hit_target)
        local_ball = agent.me.local_location(ball)

        distance = agent.me.location.flat_dist(hit_target)
        angle_to_target = abs(Vector(x=1).angle2D(local_target))

        agent.dbg_2d(
            f"Emergency clear: {round(distance)} | angle {round(angle_to_target, 2)}"
        )

        # Debug:
        agent.line(
            ball,
            self.target,
            agent.renderer.red
        )

        agent.line(
            ball,
            hit_target,
            agent.renderer.green
        )

        # ---------------------------------------------------------
        # If we're airborne, recover toward the ball.
        # ---------------------------------------------------------
        if agent.me.airborne:
            agent.push(recovery(hit_target))
            return

        # ---------------------------------------------------------
        # Get to the ball aggressively.
        # ---------------------------------------------------------
        velocity = defaultDrive(agent, 2300, local_target)[1]

        if velocity == 0:
            velocity = 1

        # Face the ball / hit position.
        defaultPD(agent, local_target)

        # ---------------------------------------------------------
        # If we're lined up, BOOST HARD.
        #
        # This deliberately does NOT use the normal speed-building
        # logic from ground_shot.
        # ---------------------------------------------------------
        if (
            abs(angle_to_target) < 0.35
            and distance > 500
            and agent.me.boost > 0
        ):
            agent.controller.boost = True

        agent.controller.throttle = 1
        # ---------------------------------------------------------
        # Once we're close enough, dodge THROUGH the ball.
        # ---------------------------------------------------------
        if (
            distance < 700
            and abs(local_ball.y) < 180
            and local_ball.x > 0
        ):
            agent.push(flip(agent.me.local(clear_direction), cancel=False))
            return

        # ---------------------------------------------------------
        # Emergency timeout.
        #
        # Don't let the routine get stuck forever if the ball moved.
        # ---------------------------------------------------------
        if agent.time - self.start_time > 2.0:
            agent.pop()

class power_clear:
    """
    Phase 1: Approach a rolling ball while grounded.
    Phase 2: Detect contact and look for an aerial follow-up.

    Does not flip or jump during the initial approach.
    """

    def __init__(self):
        self.start_time = -1
        self.phase = 1
        self.initial_ball_velocity = None
        self.initial_ball_z = 0
        self.contact_time = -1
        self.debug_approach_printed = False

    def run(self, agent: VirxERLU):
        ball = agent.ball
        car = agent.me

        if self.start_time == -1:
            self.start_time = agent.time
            self.initial_ball_velocity = Vector(
                x=ball.velocity.x,
                y=ball.velocity.y,
                z=ball.velocity.z
            )
            self.initial_ball_z = ball.location.z

        ball_location = ball.location
        ball_velocity = ball.velocity
        local_ball = car.local_location(ball_location)
        distance = car.location.flat_dist(ball_location)

        # =====================================================
        # PHASE 1: Ground approach. No jump, no flip.
        # =====================================================

        if self.phase == 1:
            if not self.debug_approach_printed:
                print("[POWER CLEAR] APPROACHING BALL", flush=True)
                self.debug_approach_printed = True

            # Don't keep trying if the car has left the ground.
            if car.airborne:
                agent.pop()
                return

            # Detect a likely touch using proximity and a change
            # in ball height or velocity.
            velocity_change = (
                ball_velocity - self.initial_ball_velocity
            ).magnitude()

            if distance < 500:
                print(
                    f"[POWER CLEAR] NEAR BALL | "
                    f"distance={distance:.1f} | "
                    f"ball_z={ball_location.z:.1f} | "
                    f"ball_vz={ball_velocity.z:.1f}",
                    flush=True
                )

            likely_contact = (
                distance < 300
                and (
                    ball_location.z > self.initial_ball_z + 25
                    or ball_velocity.z > 120
                    or velocity_change > 300
                )
            )

            if likely_contact:
                print("[POWER CLEAR] TOUCH DETECTED - SWITCHING TO PHASE 2", flush=True)
                self.phase = 2
                self.contact_time = agent.time
                return

            # If the ball has already lifted away from us,
            # stop chasing it with the ground-pop routine.
            if ball_location.z > 260 and distance > 350:
                agent.pop()
                return

            # Don't chase indefinitely if the approach fails.
            if agent.time - self.start_time > 1.3:
                agent.pop()
                return

            angle = abs(Vector(x=1).angle2D(local_ball))

            # Controlled speed for the initial pop.
            defaultDrive(agent, 1300, local_ball)
            defaultPD(agent, local_ball)
            agent.controller.throttle = 1

            # Boost only while well aligned and still far enough
            # away to avoid wasting it at the contact point.
            if (
                angle < 0.18
                and distance > 500
                and car.boost > 0
                and car.velocity.magnitude() < 1250
            ):
                agent.controller.boost = True

            return

        # =====================================================
        # PHASE 2: The ball appears to have been touched.
        # Wait for it to lift enough for an aerial shot.
        # =====================================================


        if self.phase == 2:
            elapsed = agent.time - self.contact_time

            print(
                f"[POWER CLEAR] PHASE 2 | "
                f"z={ball_location.z:.1f} | "
                f"vz={ball_velocity.z:.1f} | "
                f"elapsed={elapsed:.2f}s",
                flush=True
            )

            # Start looking sooner after the pop.
            if ball_location.z > 170 or ball_velocity.z > 100:
                from util import tools

                print("[POWER CLEAR] TRYING TO FIND AERIAL", flush=True)

                aerial = tools.find_aerial(
                    agent,
                    agent.foe_goal_shot
                )

                print(
                    f"[POWER CLEAR] AERIAL RESULT: "
                    f"{'FOUND' if aerial is not None else 'NONE'}",
                    flush=True
                )

                if aerial is not None:
                    print("[POWER CLEAR] SWITCHING TO AERIAL", flush=True)
                    agent.pop()
                    agent.push(aerial)
                    return

            # Allow more time for the ball to rise.
            if elapsed > 1.25:
                print("[POWER CLEAR] TIMED OUT - NO AERIAL FOUND", flush=True)
                agent.pop()
                return




class kickoff_dodge:

    def __init__(self, direction):
        self.direction = direction
        self.timer = -1

    def run(self, agent: VirxERLU):

        if self.timer == -1:
            self.timer = agent.time

        elapsed = agent.time - self.timer

        # First jump
        if elapsed < 0.05:
            agent.controller.jump = True

        # Very short jump release
        elif elapsed < 0.083:
            agent.controller.jump = False

        # SECOND JUMP / DODGE
        elif elapsed < 0.15:
            agent.controller.jump = True
            agent.controller.pitch = -self.direction.x
            agent.controller.yaw = self.direction.y

        else:
            agent.pop()
            return True

class speed_flip:
    FIRST_JUMP_DURATION = 0.1
    BETWEEN_JUMPS_DELAY = 0.1
    SECOND_JUMP_DURATION = 0.05
    TIMEOUT = 2.0

    def __init__(self, right_handed=True, use_boost=True):
        self.direction = 1 if right_handed else -1
        self.use_boost = use_boost
        self.timer = 0.0
        self.start_time = -1

    def run(self, agent: VirxERLU):

        if self.start_time == -1:
            self.start_time = agent.time

        self.timer = agent.time - self.start_time

        agent.controller.throttle = 1

        speed = agent.me.velocity.magnitude()

        agent.controller.boost = (
            self.use_boost and speed < 2290
        )

        # First jump
        if self.timer < self.FIRST_JUMP_DURATION:
            agent.controller.jump = True
            agent.controller.pitch = 1

        # Release jump
        elif self.timer < (
            self.FIRST_JUMP_DURATION +
            self.BETWEEN_JUMPS_DELAY
        ):
            agent.controller.jump = False
            agent.controller.pitch = 1

        # Second jump / diagonal dodge
        elif self.timer < (
            self.FIRST_JUMP_DURATION +
            self.BETWEEN_JUMPS_DELAY +
            self.SECOND_JUMP_DURATION
        ):
            agent.controller.jump = True
            agent.controller.pitch = -1
            agent.controller.roll = -0.3 * self.direction

        # Dodge cancel
        else:
            agent.controller.jump = False
            agent.controller.pitch = 1
            agent.controller.roll = -1 * self.direction
            agent.controller.yaw = -1 * self.direction

        # Let the kickoff routine underneath resume.
        if (
            self.timer > self.TIMEOUT
            or (
                not agent.me.airborne
                and self.timer > 0.5
            )
        ):
            agent.pop()
            return True
class speedflip_kickoff:

    def __init__(self):
        self.phase = 0
        self.speedflip_started = False
        self.phase3_start_time = -1
        self.phase3_start_ball = None
        self.phase3_start_velocity = None
        

    def run(self, agent: VirxERLU):

        # =========================================================
        # PHASE 0
        # Accelerate toward the ball until 800 speed.
        # =========================================================
        if self.phase == 0:
            local_ball = agent.me.local_location(agent.ball.location)

            defaultPD(agent, local_ball)

            agent.controller.throttle = 1
            agent.controller.boost = True

            # Prevent a held jump input from carrying into kickoff.
            agent.controller.jump = False

            speed = agent.me.velocity.magnitude()

            if speed > 800:
                right_handed = local_ball.y < 0

                # Change phase BEFORE pushing the speedflip.
                # This prevents this phase from pushing it again.
                self.phase = 1

                agent.push(
                    speed_flip(
                        right_handed=right_handed,
                        use_boost=True
                    )
                )

            return


        # =========================================================
        # PHASE 1
        #
        # speed_flip is currently on top of the stack.
        #
        # When it finishes, it pops itself and this routine
        # resumes here.
        # =========================================================

        if self.phase == 1:

            # We only get here once speed_flip has popped.
            if not agent.me.airborne:

                self.phase = 2

            return

        # =========================================================
        # PHASE 2
        # Drive toward the ball.
        # =========================================================

        if self.phase == 2:

            local_ball = agent.me.local_location(agent.ball.location)

            defaultPD(agent, local_ball)

            agent.controller.throttle = 1

            speed = agent.me.velocity.magnitude()

            if speed < 2290:
                agent.controller.boost = True

            distance = agent.me.location.flat_dist(
                agent.ball.location
            )

            # Get close enough to perform the actual hit.
            if distance < 1000:

                self.phase = 3
            
                
                local_ball = agent.me.local_location(agent.ball.location)

                defaultPD(agent, local_ball)

                agent.controller.throttle = 1
                agent.controller.boost = True

                speed = agent.me.velocity.magnitude()
                return

    
            return

        
        # =========================================================
        # PHASE 3
        # Speedflip is finished. Drive into the ball until contact.
        # =========================================================

        if self.phase == 3:
            ball = agent.ball.location
            ball_velocity = agent.ball.velocity

            # Record the ball's state when Phase 3 begins.
            if self.phase3_start_time == -1:
                self.phase3_start_time = agent.time
                self.phase3_start_ball = Vector(
                    x=ball.x, y=ball.y, z=ball.z
                )
                self.phase3_start_velocity = Vector(
                    x=ball_velocity.x,
                    y=ball_velocity.y,
                    z=ball_velocity.z
                )

            local_ball = agent.me.local_location(ball)
            distance = agent.me.location.flat_dist(ball)

            # Keep driving towards the ball.
            defaultPD(agent, local_ball)
            agent.controller.throttle = 1

            angle = abs(Vector(x=1).angle2D(local_ball))
            if angle < 0.35 and agent.me.boost > 0:
                agent.controller.boost = True

            # Detect a likely hit by comparing the ball's current state
            # against its state when Phase 3 began.
            ball_displacement = (
                ball - self.phase3_start_ball
            ).magnitude()

            velocity_change = (
                ball_velocity - self.phase3_start_velocity
            ).magnitude()

            likely_contact = (
                (ball_displacement > 100 and velocity_change > 250)
                or velocity_change > 500
            )

            if likely_contact:
                agent.kickoff_done = True
                agent.kickoff_routine_started = False
                agent.pop()
                return

            # Safety timeout in case the bot misses the ball.
            if agent.time - self.phase3_start_time > 2.0:
                agent.kickoff_done = True
                agent.kickoff_routine_started = False
                agent.pop()
                return

            return


class generic_kickoff:
    def __init__(self):
        self.start_time = -1
        self.flip = False

    def run(self, agent: VirxERLU):
        if self.start_time == -1:
            self.start_time = agent.time

        if self.flip or agent.time - self.start_time > 3:
            agent.kickoff_done = True
            agent.kickoff_routine_started = False
            agent.pop()
            return

        target = agent.ball.location + Vector(y=(200 if agent.gravity.z < -600 and agent.gravity.z > -700 else 50)*side(agent.team))
        local_target = agent.me.local_location(target)

        defaultPD(agent, local_target)
        agent.controller.throttle = 1
        agent.controller.boost = True

        distance = local_target.magnitude()

        if distance < 550:
            self.flip = True
            agent.push(flip(agent.me.local_location(agent.foe_goal.location)))


class recovery:
    # Point towards our velocity vector and land upright, unless we aren't moving very fast
    # A vector can be provided to control where the car points when it lands
    def __init__(self, target=None):
        self.target = target

    def run(self, agent: VirxERLU):
        target = agent.me.velocity.normalize() if self.target is None else (self.target - agent.me.location).normalize()

        landing_plane = virxrlcu.find_landing_plane(tuple(agent.me.location), tuple(agent.me.velocity), agent.gravity.z)

        d_switch = [
            "side wall",
            "side wall",
            "back wall",
            "back wall",
            "ceiling",
            "floor"
        ]

        agent.dbg_2d(f"Recovering towards the {d_switch[landing_plane]}")

        t_switch = [
            Vector(y=target.y, z=-1),
            Vector(y=target.y, z=-1),
            Vector(x=target.x, z=-1),
            Vector(x=target.x, z=-1),
            Vector(x=target.x, y=target.y),
            Vector(x=target.x, y=target.y)
        ]

        r_switch = [
            Vector(x=-1),
            Vector(x=1),
            Vector(y=-1),
            Vector(y=1),
            Vector(z=-1),
            Vector(z=1)
        ]

        defaultPD(agent, agent.me.local(t_switch[landing_plane]), up=agent.me.local(r_switch[landing_plane]))
        agent.controller.throttle = 1
        if not agent.me.airborne:
            agent.pop()


class ball_recovery:
    def __init__(self):
        self.recovery = recovery()

    def run(self, agent: VirxERLU):
        self.recovery.target = agent.ball.location
        self.recovery.target.y = cap(self.recovery.target.y, -5100, 5100)
        self.recovery.run(agent)

def _safe_prediction_slice(agent, time_remaining, round_up=False):
    """Return a bounded prediction slice, or None when prediction is absent."""
    prediction = getattr(agent, "ball_prediction_struct", None)
    slices = getattr(prediction, "slices", None) if prediction is not None else None
    if not slices:
        return None

    time_remaining = max(0.0, float(time_remaining))
    if round_up:
        index = math.ceil(time_remaining * 120) - 1
    else:
        index = round(time_remaining * 120) - 1

    index = max(0, min(index, len(slices) - 1))
    return slices[index]


def _relative_goal_aim_point(agent, targets=None):
    """
    Aim near the goal centre, with small offsets based on Volt's position.

    Ground shots target slightly above centre; aerial shots target slightly
    below centre. Volt aims slightly away from its own side of the goal.
    When the ball is still in our half, keep the target at top-centre.
    """
    if targets is not None and len(targets) >= 2:
        post_a = targets[0] if isinstance(targets[0], Vector) else Vector(*targets[0])
        post_b = targets[1] if isinstance(targets[1], Vector) else Vector(*targets[1])
    else:
        post_a, post_b = agent.foe_goal_shot
        post_a = post_a if isinstance(post_a, Vector) else Vector(*post_a)
        post_b = post_b if isinstance(post_b, Vector) else Vector(*post_b)

    goal_center = (post_a + post_b) * 0.5
    goal_center.z = 300

    # While the ball is in our half, favour a higher central target.
    if agent.ball.location.y * side(agent.team) <= 0:
        goal_center.z = 470
        return goal_center

    car_location = agent.me.location

    if not agent.me.airborne:
        goal_center.z += 10
    else:
        goal_center.z -= 90

    return goal_center

class WallShot:
    """
    Party Cannon-style wall contact geometry shared by jump shots and aerials.
    The arena wall planes are used only to identify nearby vertical surfaces;
    normal floor and ceiling contacts keep their existing handling.
    """

    @staticmethod
    def nearest_wall(point):
        candidates = [
            (abs(4096 - point.x), "x", 4096.0, Vector(-1, 0, 0)),
            (abs(-4096 - point.x), "x", -4096.0, Vector(1, 0, 0)),
            (abs(5120 - point.y), "y", 5120.0, Vector(0, -1, 0)),
            (abs(-5120 - point.y), "y", -5120.0, Vector(0, 1, 0)),
        ]
        return min(candidates, key=lambda item: item[0])

    @staticmethod
    def surface_point(point, axis, plane):
        if axis == "x":
            return Vector(plane, point.y, point.z)
        return Vector(point.x, plane, point.z)

    @classmethod
    def adjust_jump(cls, ball_location, shot_direction):
        """
        Party Cannon JumpShot rule: if the 165-unit approach point would be
        less than 40 units from a wall, flatten the shot against that wall.
        """
        distance, axis, plane, normal = cls.nearest_wall(ball_location)
        target = ball_location - shot_direction * 165
        target_surface = cls.surface_point(target, axis, plane)
        target_height = (target - target_surface).dot(normal)

        if target_height >= 40:
            return shot_direction, None, target_height

        ball_surface = cls.surface_point(ball_location, axis, plane)
        ball_height = (ball_location - ball_surface).dot(normal)
        tangent = shot_direction - normal * shot_direction.dot(normal)

        if tangent.magnitude() < 0.001:
            return shot_direction, None, target_height

        angle = math.asin(cap((ball_height - 40) / 165, -1, 1))
        adjusted = (
            tangent.normalize() * math.cos(angle)
            + normal * math.sin(angle)
        ).normalize()

        return adjusted, normal, target_height

    @classmethod
    def adjust_aerial(cls, ball_location, shot_direction, approach_distance=155):
        """
        Party Cannon AerialShot wall correction using the supplied
        car-centre-to-ball-surface approach distance.
        """
        target = ball_location - shot_direction * approach_distance
        distance, axis, plane, normal = cls.nearest_wall(target)
        target_surface = cls.surface_point(target, axis, plane)
        target_height = (target - target_surface).dot(normal)

        if target_height >= 50:
            return shot_direction, None, target_height

        tangent = shot_direction - normal * shot_direction.dot(normal)
        if tangent.magnitude() < 0.001:
            return shot_direction, None, target_height

        angle = math.asin(
            cap((target_height - 50) / max(approach_distance, 1), -1, 1)
        )
        adjusted = (
            tangent.normalize() * math.cos(angle)
            + normal * math.sin(angle)
        ).normalize()

        return adjusted, normal, target_height
def _contact_approach_from_label(ball_location, shot_vector, label, distance):
    """Rebuild a selected contact approach around the latest ball prediction."""
    shot_direction = shot_vector.copy().flatten().normalize()
    if shot_direction.magnitude() < 0.001:
        return None

    lateral = Vector(-shot_direction.y, shot_direction.x, 0).normalize()
    normals = {
        "centre": -shot_direction,
        "left": (-shot_direction + lateral * 0.55).normalize(),
        "right": (-shot_direction - lateral * 0.55).normalize(),
        "high": (-shot_direction + Vector(0, 0, 0.30)).normalize(),
        "low": (-shot_direction - Vector(0, 0, 0.30)).normalize(),
    }
    normal = normals.get(label)
    if normal is None:
        return None

    return ball_location + normal * max(120, distance)

def _shot_approach_target(agent, ball_location, offset_target, shot_vector, time_left):
    """
    Smoothly choose a direct or flank approach to the planned contact point.

    The final contact point remains offset_target. When the car is poorly
    aligned with the intended shot direction and there is time to reposition,
    steer toward a temporary point to one side of the contact point. The
    lateral offset shrinks to zero as the intercept approaches.
    """
    final_target = offset_target.copy().flatten()

    if time_left <= 0.25:
        return final_target

    shot_direction = shot_vector.copy().flatten()
    if shot_direction.magnitude() < 1:
        return final_target
    shot_direction = shot_direction.normalize()

    car_to_ball = (ball_location - agent.me.location).flatten()
    if car_to_ball.magnitude() < 1:
        return final_target
    car_to_ball = car_to_ball.normalize()

    # A high alignment means we're already coming from behind the ball.
    alignment = cap(car_to_ball.dot(shot_direction), -1, 1)
    if alignment >= 0.88:
        return final_target

    lateral = shot_direction.cross(Vector(z=1)).flatten()
    if lateral.magnitude() < 1:
        return final_target
    lateral = lateral.normalize()

    # Stay on the side the car is already on, rather than crossing through
    # the ball or abruptly switching sides while the shot is active.
    car_side = sign((agent.me.location - ball_location).dot(lateral))
    if car_side == 0:
        car_side = 1

    time_blend = cap((time_left - 0.25) / 0.9, 0, 1)
    alignment_blend = cap((0.88 - alignment) / 1.35, 0, 1)
    radius = 700 * time_blend * alignment_blend

    if radius < 80:
        return final_target

    return final_target + lateral * (car_side * radius)



class wall_approach:
    """
    King/RedUtils wall-shot geometry with Volt's unfolded wall-drive route.

    The routine refreshes King's surface-relative contact and jump plan,
    drives to the corresponding unfolded floor/wall point, then hands the
    validated plan to Volt's jump-shot or aerial controller.
    """

    def __init__(
        self, intercept_time, targets=None, selected_mode="single",
        ball_location=None
    ):
        self.intercept_time = intercept_time
        self.targets = targets
        self.selected_mode = selected_mode
        self.ball_location = ball_location
        self.start_time = -1.0
        self.last_debug_time = -1.0
        self.handed_off = False
        self.wall_plan = None
        self.wall_plan_update_time = -1.0

    def update(self, shot):
        self.intercept_time = shot.intercept_time
        self.targets = getattr(shot, "targets", self.targets)
        self.selected_mode = getattr(
            shot, "selected_mode", self.selected_mode
        )
        self.ball_location = getattr(
            shot, "ball_location", self.ball_location
        )

    @staticmethod
    def _jump_time_wall(height, double_jump=0):
        height = max(0.0, float(height))
        single_time = (height + 7.0) / 538.9887109375
        if single_time >= 24 / 120:
            if single_time >= 25 / 120 and double_jump:
                if double_jump == 1:
                    return (height + 407.0 / 6.0) / 830.9887109375, 3
                return (height + 667.0 / 6.0) / 1038.9887109375, 2
            return single_time, 1
        a, b, c = 717.3359375, 272.7626953125, 17.671875
        root = (height - c) / a + b * b / (4 * a * a)
        if root < 0:
            return 0.0, 1
        return -b / (2 * a) + math.sqrt(root), 1

    @staticmethod
    def _wall_surface(ball, team):
        radius = 92.75
        candidates = [
            ("x", 1 if ball.x >= 0 else -1, 4096.0 - abs(ball.x) - radius),
            ("y", 1 if ball.y >= 0 else -1, 5120.0 - abs(ball.y) - radius),
        ]
        candidates.sort(key=lambda item: item[2])
        for axis, wall_side, gap in candidates:
            if gap < -8.0 or gap > 1800.0:
                continue
            if axis == "y":
                if abs(ball.x) < 900 and ball.z < 700:
                    continue
                if wall_side == side(team):
                    continue
            return axis, wall_side, max(0.0, gap)
        return None

    @staticmethod
    def _ball_from_ground(pos):
        if 4096.0 - abs(pos.x) < 5120.0 - abs(pos.y):
            return Vector(
                (1 if pos.x >= 0 else -1) * (4096.0 + pos.z),
                pos.y, 0
            )
        return Vector(
            pos.x,
            (1 if pos.y >= 0 else -1) * (5120.0 + pos.z),
            0
        )

    @staticmethod
    def _ball_x_to_y(origin, pos):
        if 4096.0 - abs(pos.x) < 5120.0 - abs(pos.y):
            return Vector(
                (1 if pos.x >= 0 else -1) * 4096.0, pos.y, pos.z
            )
        origin_x = 1 if origin.x >= 0 else -1
        return Vector(
            origin_x * 4096.0,
            (1 if pos.y >= 0 else -1) * (
                5120.0 + abs(pos.x - origin_x * 4096.0)
            ),
            pos.z
        )

    @staticmethod
    def _ball_y_to_x(origin, pos):
        if 4096.0 - abs(pos.x) < 5120.0 - abs(pos.y):
            origin_y = 1 if origin.y >= 0 else -1
            return Vector(
                (1 if pos.x >= 0 else -1) * (
                    4096.0 + abs(pos.y - origin_y * 5120.0)
                ),
                origin_y * 5120.0,
                pos.z
            )
        return Vector(
            pos.x, (1 if pos.y >= 0 else -1) * 5120.0, pos.z
        )

    def run(self, agent: VirxERLU, manual=False):
        if self.start_time < 0:
            self.start_time = agent.time
            print("[NOOB WALL SHOT] START", flush=True)

        agent.shooting = True
        T = self.intercept_time - agent.time
        prediction = agent.ball_prediction_struct
        slices = getattr(prediction, "slices", None) if prediction is not None else None
        if not slices or T <= 0.12 or T > 5.2:
            agent.pop()
            agent.shooting = False
            print("[NOOB WALL SHOT] Abort: prediction/intercept expired", flush=True)
            return

        index = max(0, min(len(slices) - 1, math.ceil(T * 120) - 1))
        physics = slices[index].physics
        ball = Vector(
            physics.location.x, physics.location.y, physics.location.z
        )
        ball_velocity = Vector(
            physics.velocity.x, physics.velocity.y, physics.velocity.z
        )
        car = agent.me
        surface = self._wall_surface(ball, agent.team)
        if surface is None:
            agent.pop()
            agent.shooting = False
            print("[NOOB WALL SHOT] Abort: ball left wall-shot surface", flush=True)
            return

        axis, wall_side, wall_gap = surface
        wall_velocity = (
            ball_velocity.x if axis == "x" else ball_velocity.y
        ) * wall_side
        wall_jump_time, _ = self._jump_time_wall(
            min(4096.0 - abs(ball.x), 5120.0 - abs(ball.y)), 0
        )
        stable_wall_ball = (
            wall_jump_time <= 1.45
            and abs(wall_velocity) < 150.0
            and 400.0 <= ball.z <= 1900.0
        )
        rolling_up_wall_ball = (
            ball.z + ball_velocity.z ** 2 / 1300.0 <= 129.0
            and wall_velocity >= 720.0
        )
        if not (stable_wall_ball or rolling_up_wall_ball):
            agent.pop()
            agent.shooting = False
            print("[NOOB WALL SHOT] Abort: Noob wall-shot condition ended", flush=True)
            return

        goal = agent.foe_goal.location
        target_height = (
            470.0 if ball.y * side(agent.team) <= 0 else 300.0
        )
        shot_target = Vector(goal.x, goal.y, target_height)
        if (
            self.wall_plan is None
            or self.wall_plan_update_time < 0
            or (
                agent.time - self.wall_plan_update_time >= 0.2
                and T > self.wall_plan["jump_time"] + 0.2
            )
        ):
            self.wall_plan = WallShot.king_wall_plan(
                agent, ball, ball_velocity, T, shot_target,
                double_jump=self.selected_mode == "double"
            )
            self.wall_plan_update_time = agent.time
        wall_plan = self.wall_plan
        if wall_plan is None:
            agent.pop()
            agent.shooting = False
            print("[KING WALL SHOT] Abort: no valid wall surface plan", flush=True)
            return
        expected_normal = (
            Vector(-wall_side, 0, 0)
            if axis == "x" else Vector(0, -wall_side, 0)
        )
        if wall_plan["surface_normal"].dot(expected_normal) < 0.75:
            agent.pop()
            agent.shooting = False
            print(
                f"[KING WALL SHOT] Abort: surface mismatch {wall_plan['surface_name']}",
                flush=True
            )
            return
        shot_direction = wall_plan["shot_direction"]
        target_og_pos = wall_plan["target_location"]
        jump_time = wall_plan["jump_time"]

        # Noob Black unfolds the floor-to-wall and wall-to-corner geometry
        # before measuring distance. This is the key part of its wall-shot
        # reachability model; do not replace it with straight 3D distance.
        if car.location.z <= 50:
            target_pos = self._ball_from_ground(target_og_pos)
            car_pos = car.location.flatten()
            route_mode = "ground"
        elif 4096.0 - abs(car.location.x) < 5120.0 - abs(car.location.y):
            target_pos = self._ball_x_to_y(car.location, target_og_pos)
            car_pos = Vector(
                (1 if car.location.x >= 0 else -1) * 4096.0,
                car.location.y, car.location.z
            )
            route_mode = "x-wall"
        else:
            target_pos = self._ball_y_to_x(car.location, target_og_pos)
            car_pos = Vector(
                car.location.x,
                (1 if car.location.y >= 0 else -1) * 5120.0,
                car.location.z
            )
            route_mode = "y-wall"

        distance = target_pos.dist(car_pos)
        local_target = car.local_location(target_pos)
        speed_required = cap(distance / max(T - jump_time, 0.12), 500, 2200)
        local_angle = abs(math.atan2(local_target.y, local_target.x))

        attached = (
            abs(car.location.x) > 3720
            and abs(car.up.x) > 0.34
            and car.up.x * car.location.x < 0
        )
        attached_y = (
            abs(car.location.y) > 4740
            and abs(car.up.y) > 0.34
            and car.up.y * car.location.y < 0
            and (1 if car.location.y >= 0 else -1) != side(agent.team)
        )
        on_wall = (
            axis == "x"
            and attached
            and (1 if car.location.x >= 0 else -1) == wall_side
        ) or (
            axis == "y"
            and attached_y
            and (1 if car.location.y >= 0 else -1) == wall_side
        )

        if on_wall:
            surface_up = (
                Vector(-wall_side, 0, 0)
                if axis == "x" else Vector(0, -wall_side, 0)
            )
            angles = defaultPD(
                agent, local_target, up=car.local(surface_up)
            )
            defaultThrottle(agent, speed_required, angles, local_target)
            yaw_error = abs(angles[1])
        else:
            defaultDrive(agent, speed_required, local_target)
            yaw_error = local_angle

        needs_boost = (
            car.boost > 0
            and distance > 300
            and speed_required > car.velocity.magnitude() + 100
            and yaw_error < 0.85
            and not agent.controller.handbrake
        )
        agent.controller.boost = bool(needs_boost)
        if needs_boost:
            agent.controller.throttle = 1

        # Once the car has reached the wall contact route, let Volt's
        # existing contact controller execute the actual hit.
        if on_wall and distance < 320 and T < 1.65 and not self.handed_off:
            self.handed_off = True
            agent.pop()
            if self.selected_mode == "aerial":
                next_routine = Aerial(
                    self.intercept_time, self.targets, fast_aerial=True
                )
            elif self.selected_mode == "double":
                next_routine = Aerial(
                    self.intercept_time, self.targets, fast_aerial=True
                )
            else:
                next_routine = jump_shot(
                    self.intercept_time, self.targets
                )
                next_routine.wall_plan_enabled = True
                next_routine.wall_plan_mode = self.selected_mode
                next_routine.wall_plan_target = shot_target
                next_routine.approach_stage = 1
                next_routine.approach_initialized = True
            agent.push(next_routine)
            print(
                f"[NOOB WALL SHOT] Handoff mode={self.selected_mode} "
                f"surface={axis}{wall_side:+d} distance={distance:.0f} "
                f"T={T:.2f}",
                flush=True
            )
            return

        if car.airborne:
            # Track the ball from the car's nose while the wall shot is
            # being completed; the final shot routine takes over at contact.
            defaultPD(
                agent,
                car.local(ball - car.location),
                up=car.local(Vector(z=1))
            )

        if agent.time - self.last_debug_time >= 0.4:
            self.last_debug_time = agent.time
            print(
                f"[NOOB WALL SHOT] route={route_mode} "
                f"surface={axis}{wall_side:+d} gap={wall_gap:.0f} "
                f"mode={self.selected_mode} distance={distance:.0f} "
                f"T={T:.2f} jump={jump_time:.2f} "
                f"boost={car.boost:.0f} steer={agent.controller.steer:.2f}",
                flush=True
            )


class short_shot:
    # This routine drives towards the ball and attempts to hit it towards a given target
    # It does not require ball prediction and kinda guesses at where the ball will be on its own
    def __init__(self, target):
        self.target = target
        self.start_time = None

    def run(self, agent: VirxERLU):
        if not agent.shooting or agent.shot_weight != -1:
            agent.shooting = True
            agent.shot_weight = -1

        if self.start_time is None:
            self.start_time = agent.time

        car_to_ball, distance = (agent.ball.location - agent.me.location).normalize(True)
        ball_to_target = (self.target - agent.ball.location).normalize()

        relative_velocity = car_to_ball.dot(agent.me.velocity-agent.ball.velocity)
        eta = cap(distance / cap(relative_velocity, 400, 2150), 0, 1.5) if relative_velocity != 0 else 1.5

        # If we are approaching the ball from the wrong side the car will try to only hit the very edge of the ball
        left_vector = car_to_ball.cross(Vector(z=1))
        right_vector = car_to_ball.cross(Vector(z=-1))
        target_vector = -ball_to_target.clamp2D(left_vector, right_vector)
        final_target = agent.ball.location + (target_vector*(distance/2))
        angle_to_target = abs(Vector(x=1).angle2D(agent.me.local_location(final_target)))
        distance_remaining = agent.me.location.dist(final_target) - agent.me.hitbox.length / 3

        # Some adjustment to the final target to ensure we don't try to drive through any goalposts to reach it
        final_target = cap_in_field(agent, final_target)
        local_final_target = agent.me.local_location(final_target)

        agent.line(final_target-Vector(z=100), final_target + Vector(z=100), (255, 255, 255))
        direction = 1
        angles, velocity = defaultDrive(agent, 1410 * direction, local_final_target)

        if velocity == 0: velocity = 1

        if abs(angles[1]) < 0.05 and (eta < 0.45 or distance < 150):
            agent.pop()
            agent.shooting = False
            agent.shot_weight = -1
            agent.shot_time = -1
            agent.push(flip(agent.me.local(car_to_ball)))
        elif agent.boost_amount != 'unlimited' and agent.me.location.z < 50 and agent.me.boost < 48 and angle_to_target < 0.03 and velocity > 500 and T > 1 and time >= T + 1.5:
            speed_gain_routine = wave_dash if agent.gravity.z < -450 and time < 3 and time > 1 else flip
            agent.push(speed_gain_routine(agent.me.local_location(self.target)))
        elif agent.boost_amount != 'unlimited' and agent.me.location.z < 50 and direction == -1 and velocity < 200 and time >= T + 1.5:
            agent.push(flip(agent.me.local_location(self.target), True))
class shot_patience:
    """
    Grid-inspired shot timing adjustment.

    If the selected contact is a poor backboard/goal alignment while the ball
    is travelling toward the middle, or the ball is high and already falling,
    move the contact time to the first later prediction slice with a better
    contact window. Apply once per routine so the target cannot drift forever.
    """

    def __init__(self):
        self.applied = False

    def adjust(self, agent, intercept_time, targets=None):
        if self.applied:
            return intercept_time

        prediction = getattr(agent, "ball_prediction_struct", None)
        slices = getattr(prediction, "slices", None) if prediction is not None else None
        if not slices:
            return intercept_time

        current_time = max(0.0, intercept_time - agent.time)
        start = max(0, min(round(current_time * 120) - 1, len(slices) - 1))
        if start >= len(slices) - 1:
            return intercept_time

        current = slices[start]
        current_pos = current.physics.location
        current_vel = current.physics.velocity

        goal_y = agent.foe_goal.location.y
        x = current_pos.x
        alignment_wait = (
            abs(x) < 3000
            and abs(x) - 890 + 92.75 * math.sqrt(2)
                > abs(current_pos.y - goal_y)
            and current_vel.x * sign(x) < 0
        )
        falling_wait = current_pos.z > 180 and current_vel.z < -80

        if not alignment_wait and not falling_wait:
            return intercept_time

        speed = agent.me.velocity.flatten().magnitude()
        estimated_speed = max(1000.0, min(2300.0, speed + 650.0))
        max_index = min(len(slices) - 1, 600)

        for i in range(start + 1, max_index + 1):
            future = slices[i]
            pos = future.physics.location
            vel = future.physics.velocity
            future_time = (i + 1) / 120
            if future_time <= current_time + 0.15:
                continue

            # Do not select a later contact the car cannot plausibly reach.
            distance = agent.me.location.flat_dist(Vector(pos.x, pos.y, pos.z))
            if distance / estimated_speed > future_time + 0.15:
                continue

            aligned = (
                alignment_wait
                and abs(pos.x) - 890 + 92.75 * math.sqrt(2)
                    <= abs(pos.y - goal_y)
            )
            fallen = falling_wait and pos.z <= 180 and vel.z <= 80

            if aligned or fallen:
                self.applied = True
                reason = "goal_alignment" if aligned else "falling_ball"
                new_time = agent.time + future_time
                print(
                    f"[SHOT PATIENCE] reason={reason} "
                    f"old_T={current_time:.2f} new_T={future_time:.2f} "
                    f"ball=({pos.x:.0f},{pos.y:.0f},{pos.z:.0f})",
                    flush=True
                )
                return new_time

        return intercept_time

class wall_shot:
    def __init__(self, aerial):
        self.aerial = aerial
        self.start_time = None
        self.last_debug_time = -1

    def run(self, agent: VirxERLU):
        if self.start_time is None:
            self.start_time = agent.time

        car = agent.me
        T = self.aerial.intercept_time - agent.time
        prediction = agent.ball_prediction_struct

        # Fail safely if the interception is no longer usable.
        if (
            prediction is None
            or not prediction.slices
            or T <= 0.2
            or T > 6
            or agent.time - self.start_time > 2.5
        ):
            agent.pop()
            agent.shooting = False
            print("[WALL SHOT] Aborted; returning to normal shot selection",
                  flush=True)
            return

        # Match the prediction indexing used by the existing Aerial routine.
        slice_n = math.ceil(T * 120) - 1

        if slice_n < 0 or slice_n >= len(prediction.slices):
            agent.pop()
            agent.shooting = False
            print("[WALL SHOT] Invalid prediction slice", flush=True)
            return

        predicted = prediction.slices[slice_n].physics.location
        ball = Vector(predicted.x, predicted.y, predicted.z)

        # Only continue while the ball still qualifies as a wall shot.
        if abs(ball.x) < 2800 or ball.z < 250 or abs(ball.y) > 5000:
            agent.pop()
            agent.shooting = False
            print("[WALL SHOT] Ball no longer qualifies", flush=True)
            return

        distance = car.location.dist(ball)
        wall_side = 1 if ball.x >= 0 else -1

        # A car is on the side wall when its roof orientation points
        # approximately toward the field centre.
        on_wall = (
            abs(car.location.x) > 3450
            and abs(car.up.x) > 0.65
            and car.up.x * car.location.x < 0
        )

        # Approach the wall first. Once there, move along it toward
        # the predicted ball position.
        if not on_wall:
            world_target = Vector(
                wall_side * 3850,
                ball.y,
                car.location.z
            )
        else:
            world_target = Vector(
                wall_side * 3850,
                ball.y,
                max(100, ball.z)
            )

        local_target = car.local_location(world_target)

        # Avoid demanding an impossible speed when little time remains.
        time_left = max(0.35, min(T, 3.0))
        speed_required = min(
            2200,
            max(900, distance / time_left)
        )

        defaultDrive(agent, speed_required, local_target)
        # Let defaultDrive steer and throttle. Boost only when it can
        # meaningfully help the approach.
        agent.controller.boost = (
            car.boost > 0
            and distance > 300
            and speed_required > 1200
        )

        # Hand off only when we're on the wall and close enough that
        # the existing aerial can take over.
        if on_wall and distance < 200 and T < 1.5:
            agent.pop()
            agent.push(self.aerial)
            print(
                f"[WALL SHOT] Aerial handoff | "
                f"distance={distance:.0f} T={T:.2f}",
                flush=True
            )
            return

        # Throttle debug output so the console remains readable.
        if agent.time - self.last_debug_time >= 0.5:
            self.last_debug_time = agent.time
            print(
                f"[WALL SHOT] approaching | "
                f"on_wall={on_wall} distance={distance:.0f} "
                f"ball_z={ball.z:.0f} T={T:.2f}",
                flush=True
            )

class boost_down:
    def __init__(self):
        self.face = ball_recovery()

    def run(self, agent: VirxERLU):
        if agent.me.boost == 0:
            agent.pop()
            agent.push(self.face)

        target = agent.me.local(agent.me.forward.flatten()*100 - Vector(z=100))
        defaultPD(agent, target)
        if not agent.me.airborne:
            agent.pop()
        elif abs(Vector(x=1).angle(target)) < 0.5:
            agent.controller.boost = True
