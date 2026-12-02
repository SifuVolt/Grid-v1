from util.routines import Aerial, ground_shot, jump_shot, virxrlcu
from util.utils import Vector, math, side, cap


def find_ground_shot(agent, target, cap_=6):
    return find_shot(agent, target, cap_, can_aerial=False, can_double_jump=False, can_jump=False)


def find_any_ground_shot(agent, cap_=6):
    return find_any_shot(agent, cap_, can_aerial=False, can_double_jump=False, can_jump=False)


def find_jump_shot(agent, target, cap_=6):
    return find_shot(agent, target, cap_, can_aerial=False, can_double_jump=False, can_ground=False)


def find_any_jump_shot(agent, cap_=6):
    return find_any_shot(agent, cap_, can_aerial=False, can_double_jump=False, can_ground=False)


def find_double_jump(agent, target, cap_=6):
    return find_shot(agent, target, cap_, can_aerial=False, can_jump=False, can_ground=False)


def find_any_double_jump(agent, cap_=6):
    return find_any_shot(agent, cap_, can_aerial=False, can_jump=False, can_ground=False)


def find_aerial(agent, target, cap_=6):
    return find_shot(agent, target, cap_, can_double_jump=False, can_jump=False, can_ground=False)


def find_any_aerial(agent, cap_=6):
    return find_any_shot(agent, cap_, can_double_jump=False, can_jump=False, can_ground=False)

def useful_non_aerial_shot(agent, ball_location, ball_velocity, shot, intercept_time):
    # Aerials are handled separately.
    if shot['shot_type'] in (2, 3):
        return True

    ball_pos = Vector(*ball_location)
    ball_vel = Vector(
        ball_velocity.x,
        ball_velocity.y,
        ball_velocity.z
    )

    time_remaining = intercept_time - agent.time

    if time_remaining <= 0:
        return False

    # How far is the ball expected to travel before contact?
    ball_travel = ball_vel.flatten().magnitude() * time_remaining

    # Find the closest opponent.
    if len(agent.foes) == 0:
        return True

    closest_foe = min(
        agent.foes,
        key=lambda foe: foe.location.flat_dist(ball_pos)
    )

    enemy_distance = closest_foe.location.flat_dist(ball_pos)

    # Rough enemy arrival estimate.
    enemy_speed = max(
        1200,
        closest_foe.velocity.flatten().magnitude()
    )

    enemy_time = enemy_distance / enemy_speed

    # Don't accept a shot where the opponent is likely to arrive first.
    if enemy_time + 0.35 < time_remaining:
        return False

    return True

def find_shot(agent, target, cap_=6, can_aerial=True, can_double_jump=True, can_jump=True, can_ground=True):
    if not can_aerial and not can_double_jump and not can_jump and not can_ground:
        agent.print("WARNING: All shots were disabled when find_shot was ran")
        return

    # Takes a tuple of (left,right) target pairs and finds routines that could hit the ball between those target pairs
    # Only meant for routines that require a defined intercept time/place in the future

    # Assemble data in a form that can be passed to C
    targets = (
        tuple(target[0]),
        tuple(target[1])
    )

    me = agent.me.get_raw(agent)

    game_info = (
        agent.boost_accel,
        agent.best_shot_value
    )

    gravity = tuple(agent.gravity)

    max_aerial_height = 1200 if len(agent.friends) == 0 and len(agent.foes) == 1 else math.inf
    min_aerial_height = 551 if max_aerial_height > 1200 and agent.me.location.z >= 2044 - agent.me.hitbox.height * 1.1 else (150 if agent.boost_amount == 'unlimited' or agent.me.airborne else 450)

    is_on_ground = not agent.me.airborne
    can_ground = is_on_ground and can_ground
    can_jump = is_on_ground and can_jump
    can_double_jump = is_on_ground and can_double_jump

    if not can_ground and not can_jump and not can_double_jump and not can_aerial:
        return

    # Here we get the slices that need to be searched - by defining a cap, we can reduce the number of slices and improve search times
    slices = get_slices(agent, cap_)

    if slices is None:
        return

    # Loop through the slices
    for ball_slice in slices:
        # Gather some data about the slice
        intercept_time = ball_slice.game_seconds
        time_remaining = intercept_time - agent.time - (1 / 120)

        if time_remaining <= 0:
            return

        ball_location = (ball_slice.physics.location.x, ball_slice.physics.location.y, ball_slice.physics.location.z)

        if abs(ball_location[1]) > 5212.75:
            return  # abandon search if ball is scored at/after this point

        ball_info = (ball_location, (ball_slice.physics.velocity.x, ball_slice.physics.velocity.y, ball_slice.physics.velocity.z))

        # Check if we can make a shot at this slice

        # This operation is very expensive, so we use C to improve run time
        shot = virxrlcu.parse_slice_for_shot_with_target(can_ground, can_jump, can_double_jump, can_aerial and (min_aerial_height < ball_location[2] < max_aerial_height), time_remaining, *game_info, gravity, ball_info, me, targets)

        if shot['found'] == 1:

            if not useful_non_aerial_shot(
                agent,
                ball_location,
                ball_slice.physics.velocity,
                shot,
                intercept_time
            ):
                continue

            if shot['shot_type'] in (2, 3):
                return Aerial(
                    intercept_time,
                    (
                        Vector(*shot['targets'][0]),
                        Vector(*shot['targets'][1])
                    ),
                    fast_aerial=(
                        True if shot['shot_type'] == 2 else shot['fast']
                    )
                )

            shot_switch = [
                ground_shot,
                jump_shot
            ]

            return shot_switch[shot['shot_type']](
                intercept_time,
                (
                    Vector(*shot['targets'][0]),
                    Vector(*shot['targets'][1])
                )
            )


def find_any_shot(agent, cap_=6, can_aerial=True, can_double_jump=True, can_jump=True, can_ground=True):
    if not can_aerial and not can_double_jump and not can_jump and not can_ground:
        agent.print("WARNING: All shots were disabled when find_any_shot was ran")
        return

    # Only meant for routines that require a defined intercept time/place in the future

    # Assemble data in a form that can be passed to C
    me = agent.me.get_raw(agent)

    game_info = (
        agent.boost_accel,
        agent.best_shot_value
    )

    gravity = tuple(agent.gravity)

    max_aerial_height = 1200 if len(agent.friends) == 0 and len(agent.foes) == 1 else math.inf
    min_aerial_height = 551 if max_aerial_height > 1200 and agent.me.location.z >= 2044 - agent.me.hitbox.height * 1.1 else (150 if agent.boost_amount == 'unlimited' or agent.me.airborne else 450)

    is_on_ground = not agent.me.airborne
    can_ground = is_on_ground and can_ground
    can_jump = is_on_ground and can_jump
    can_double_jump = is_on_ground and can_double_jump

    if not can_ground and not can_jump and not can_double_jump and not can_aerial:
        return

    # Here we get the slices that need to be searched - by defining a cap, we can reduce the number of slices and improve search times
    slices = get_slices(agent, cap_)

    if slices is None:
        return

    # Loop through the slices
    for ball_slice in slices:
        # Gather some data about the slice
        intercept_time = ball_slice.game_seconds
        time_remaining = intercept_time - agent.time - (1 / 120)

        if time_remaining <= 0:
            return

        ball_location = (ball_slice.physics.location.x, ball_slice.physics.location.y, ball_slice.physics.location.z)

        if abs(ball_location[1]) > 5212.75:
            return  # abandon search if ball is scored at/after this point

        ball_info = (ball_location, (ball_slice.physics.velocity.x, ball_slice.physics.velocity.y, ball_slice.physics.velocity.z))

        # Check if we can make a shot at this slice
        # This operation is very expensive, so we use C to improve run time
        shot = virxrlcu.parse_slice_for_shot(can_ground, can_jump, can_double_jump, can_aerial and (min_aerial_height < ball_location[2] < max_aerial_height), time_remaining, *game_info, gravity, ball_info, me)

        if shot['found'] == 1:
            if shot['shot_type'] in (2, 3):
                return Aerial(
                    intercept_time,
                    fast_aerial=(
                        True if shot['shot_type'] == 2 else shot['fast']
                    )
                )

            shot_switch = [
                ground_shot,
                jump_shot
            ]
            return shot_switch[shot['shot_type']](intercept_time)


def get_slices(agent, cap_):
    # Get the struct
    struct = agent.ball_prediction_struct

    # Make sure it isn't empty
    if struct is None:
        return

    start_slice = 12
    end_slices = None

    # If we're shooting, crop the struct
    if agent.shooting and agent.stack[0].__class__.__name__ != "short_shot":
        # Get the time remaining
        time_remaining = agent.stack[0].intercept_time - agent.time
        if time_remaining < 0.5 and time_remaining >= 0:
            return
            
        # if the shot is done but it's working on it's 'follow through', then ignore this stuff
        if time_remaining > 0:
            # Convert the time remaining into number of slices, and take off the minimum gain accepted from the time
            min_gain = 0.05
            end_slice = round(min(time_remaining - min_gain, cap_) * 120)

    if end_slices is None:
        # Cap the slices
        end_slice = round(cap_ * 120)

    # We can't end a slice index that's lower than the start index
    if end_slice <= start_slice:
        return

    # for every second worth of slices that we have to search, skip 1 more slice (for performance reasons) - min 1 and max 3
    skip = cap(end_slice - start_slice / 120, 1, 3)
    return struct.slices[start_slice:end_slice:skip]

def find_wall_shot_candidate(agent, target, cap_=4):
    """
    Find an aerial intercept that could justify approaching from a
    straight section of the side wall.

    Returns the existing Aerial shot if the predicted contact is a
    plausible wall-shot candidate; otherwise returns None.
    This function does not start movement or alter the routine stack.
    """
    if agent.me.airborne:
        return None

    aerial = find_aerial(agent, target, cap_)

    if aerial is None:
        return None

    time_remaining = aerial.intercept_time - agent.time

    # Don't select an intercept that is too close or too far away.
    if not 0.65 <= time_remaining <= cap_:
        return None

    prediction = agent.ball_prediction_struct

    if prediction is None or not prediction.slices:
        return None

    # Find the prediction slice nearest the aerial's intercept time.
    intercept_slice = min(
        prediction.slices,
        key=lambda s: abs(s.game_seconds - aerial.intercept_time)
    )

    ball = intercept_slice.physics.location

    # Require an elevated ball near a straight side wall, not the
    # corners, where a wall approach needs different geometry.
    if ball.z < 300:
        return None

    if abs(ball.x) < 3400:
        return None

    if abs(ball.y) > 4200:
        return None

    # Avoid attempting a wall route if the car is very far from the
    # ball and has little time to reach the wall.
    car_to_ball = agent.me.location.flat_dist(
        Vector(ball.x, ball.y, ball.z)
    )

    if car_to_ball > 3000 and time_remaining < 1.5:
        return None

    return aerial


def find_wall_shot(agent, target, cap_=6):
    print(
        f"[WALL SHOT] Finder | "
        f"ball=({agent.ball.location.x:.0f}, "
        f"{agent.ball.location.y:.0f}, "
        f"{agent.ball.location.z:.0f})",
        flush=True
    )

    prediction = agent.ball_prediction_struct

    if prediction is None or not prediction.slices:
        return None

    if agent.me.airborne:
        return None

    aerial = find_aerial(agent, target, cap_)

    if aerial is None:
        return None

    time_remaining = aerial.intercept_time - agent.time

    # A wall redirect needs time to build speed, but should not
    # select an intercept so distant that the approach becomes weak.
    if not 0.65 <= time_remaining <= cap_:
        print(
            f"[WALL SHOT] Reject: bad timing | T={time_remaining:.2f}",
            flush=True
        )
        return None

    # Require the fast-aerial variant.
    if not getattr(aerial, "fast_aerial", False):
        print("[WALL SHOT] Reject: aerial is not fast", flush=True)
        return None

    intercept_slice = min(
        prediction.slices,
        key=lambda s: abs(s.game_seconds - aerial.intercept_time)
    )

    ball = intercept_slice.physics.location
    ball_pos = Vector(ball.x, ball.y, ball.z)

    # Keep this to elevated balls near a straight side wall.
    if ball.z < 300 or abs(ball.x) < 3000 or abs(ball.y) > 4200:
        return None

    car = agent.me
    distance = car.location.dist(ball_pos)
    flat_distance = car.location.flat_dist(ball_pos)
    car_speed = car.velocity.magnitude()
    wall_side = 1 if ball.x >= 0 else -1
    moving_toward_side_wall = ball_velocity.x * wall_side > 100

    # Reject intercepts that require unrealistic average travel speed.
    required_speed = distance / max(time_remaining, 0.01)
    if abs(ball.x) < 3700 and not moving_toward_side_wall:
        print(
            "[WALL SHOT] Reject: ball is not approaching side wall",
            flush=True
        )
        return None

    if required_speed > 1900:
        print(
            f"[WALL SHOT] Reject: too far for time | "
            f"distance={distance:.0f} T={time_remaining:.2f} "
            f"required_avg={required_speed:.0f}",
            flush=True
        )
        return None

    # Don't select a distant, slow approach with too little time
    # to accelerate before aerial contact.
    if car_speed < 700 and flat_distance > 1800 and time_remaining < 1.8:
        print(
            f"[WALL SHOT] Reject: low approach speed | "
            f"speed={car_speed:.0f} distance={flat_distance:.0f}",
            flush=True
        )
        return None

    print(
        f"[WALL SHOT] Candidate accepted | "
        f"distance={distance:.0f} speed={car_speed:.0f} "
        f"T={time_remaining:.2f}",
        flush=True
    )

    return aerial




      