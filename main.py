from util import routines, tools, utils
from util.agent import Vector, VirxERLU

import json
import math



class Bot(VirxERLU):
    # If the bot encounters an error, VirxERLU will do it's best to keep the bot from crashing.
    # VirxERLU uses a stack system for it's routines. A stack is a first-in, last-out system of routines.
    # VirxERLU on VirxEC Showcase -> https://virxerlu.virxcase.dev/
    # Questions? Want to be notified about VirxERLU updates? Join my Discord -> https://discord.gg/5ARzYRD2Na
    # Wiki -> https://github.com/VirxEC/VirxERLU/wiki
    def init(self):
        # NOTE This method is ran only once, and it's when the bot starts up

        # This is a shot between the opponent's goal posts
        # NOTE When creating these, it must be a tuple of (left_target, right_target)
        left_epost = self.foe_goal.left_post
        right_epost = self.foe_goal.right_post

        goal_width_direction = (
            right_epost - left_epost
        ).normalize()

        self.foe_goal_shot = (
            left_epost + goal_width_direction * 39,
            right_epost - goal_width_direction * 39
        )
        
        left_post = self.friend_goal.left_post
        right_post = self.friend_goal.right_post

        goal_width_direction = (
            right_post - left_post
        ).normalize()

        anti_target = (
            right_post + goal_width_direction * 100,
            left_post - goal_width_direction * 100
        )
        
        # Teamplay communication state.
        self.teammate_comms = {}
        self.last_comms_signature = None
        self.last_comms_send_time = -999.0
        self.teamplay_shot = None
        self.teamplay_score = 0.0
        self.teamplay_contact_time = 10.0
        self.teamplay_status = "NO_SHOT"
        self.kickoff_routine_started = False

        # NOTE If you want to shoot the ball anywhere BUT between to targets, then make a tuple like (right_target, left_target) - I call this an anti-target
    def should_take_kickoff(self):
        # 1v1: always take the kickoff
        if len(self.friends) == 0:
            return True

        teammate = min(
            self.friends,
            key=lambda car: car.location.dist(self.ball.location)
        )

        my_distance = self.me.location.dist(self.ball.location)
        teammate_distance = teammate.location.dist(self.ball.location)

        # If one player is clearly closer, the closer player takes it.
        if my_distance + 300 < teammate_distance:
            return True

        if teammate_distance + 300 < my_distance:
            return False

        # If the positions are roughly equal, use left-goes.
        # From our team's perspective, left is x * side(team) < 0.
        return self.me.location.x * utils.side(self.team) < 0
        
    def should_defensive_aerial(self):
        side = utils.side(self.team)
        ball = self.ball.location
        car = self.me

        # Ball must be high and in our half.
        ball_depth = ball.y * side
        if ball.z < 350 or ball_depth < 0:
            return False

        # Ball must be travelling towards our own goal.
        if self.ball.velocity.y * side < 250:
            return False

        # Car must be facing generally towards our own goal.
        toward_own_goal = (
            self.friend_goal.location - car.location
        ).flatten().normalize()

        car_forward = car.forward.flatten().normalize()

        if car_forward.dot(toward_own_goal) < 0.35:
            return False

        # Avoid attempting an aerial when the ball is too far away.
        if car.location.dist(ball) > 3000:
            return False

        return True

    def should_prioritize_ball(self, ignore_teammate=False):
        my_distance = self.me.location.dist(self.ball.location)

        # Never double-commit when a teammate is clearly closer.
        if self.friends and not ignore_teammate:
            teammate_distance = min(
                friend.location.dist(self.ball.location)
                for friend in self.friends
            )

            if teammate_distance + 300 < my_distance:
                return False

        # A genuine defensive emergency overrides normal challenge logic.
        if self.defensive_emergency():
            return True

        local_ball = self.me.local_location(self.ball.location)
        local_velocity = self.me.local_velocity()

        # How far off-centre the ball is from our forward direction.
        angle_to_ball = abs(Vector(x=1).angle2D(local_ball))

        if self.foes:
            enemy_distance = min(
                foe.location.dist(self.ball.location)
                for foe in self.foes
            )
        else:
            enemy_distance = float("inf")

        # An immediate, reachable contact can be worth challenging
        # even when our overall position isn't ideal.
        if (
            my_distance < 550
            and local_ball.x > -100
        ):
            return True

        # Don't chase a ball behind us from a long distance.
        if local_ball.x < 0 and my_distance > 650:
            return False

        # Don't spend boost driving in a huge arc towards a poor approach.
        if angle_to_ball > 1.15 and my_distance > 800:
            return False

        # If the ball is on our side and moving towards our own goal,
        # require a reasonably direct approach unless contact is imminent.
        ball_on_our_side = (
            self.ball.location.y * utils.side(self.team) > 640
        )
        ball_toward_our_goal = (
            self.ball.velocity.y * utils.side(self.team) > 400
        )

        if (
            ball_on_our_side
            and ball_toward_our_goal
            and my_distance > 500
            and (local_ball.x < 0 or angle_to_ball > 0.75)
        ):
            return False

        # If we're clearly closer than the opponent, challenge when
        # the approach is sensible rather than chasing at any angle.
        if my_distance + 300 < enemy_distance:
            return angle_to_ball < 1.15 or my_distance < 800

        # If the opponent is closer, only challenge when we can make
        # a quick, reasonably straight interception.
        return (
            my_distance < 700
            and local_ball.x > 0
            and angle_to_ball < 0.65
        )


    def ball_rolling_toward_me(self):
        ball = self.ball
        car = self.me

        # Ball should be near the ground.
        if ball.location.z > 120:
            return False

        # Direction from the ball towards our car.
        ball_to_car = (car.location - ball.location).flatten().normalize()

        # Ball velocity must point generally towards our car.
        ball_velocity = ball.velocity.flatten()

        if ball_velocity.magnitude() < 250:
            return False

        return ball_velocity.normalize().dot(ball_to_car) > 0.65


    
    def defensive_emergency(self):
        side = utils.side(self.team)
        ball = self.ball.location
        velocity = self.ball.velocity

        # Positive depth means the ball is in our half.
        ball_depth = ball.y * side

        # The ball is moving toward our own goal.
        moving_toward_goal = velocity.y * side > 250

        # Don't depend on where the car is facing, whether the ball
        # is in front of it, or how far away the opponent is.
        low_ball_threat = (
            ball_depth > 1200
            and ball.z < 350
            and moving_toward_goal
        )

        return low_ball_threat
    
    def find_teamplay_opportunity(self):
        """Find the best current shot without automatically yielding to a closer teammate."""
        shot = None
        shot_type = "NO_SHOT"

        side = utils.side(self.team)

        if (
            self.ball.location.y * side < 640
            and self.should_prioritize_ball(ignore_teammate=True)
        ):
            shot = tools.find_shot(self, self.foe_goal_shot)

            if shot is not None:
                shot_type = "SHOT_FOUND"

        if (
            shot is None
            and self.ball.location.y * side
            < self.me.location.y * side
        ):
            shot = tools.find_any_shot(self)

            if shot is not None:
                shot_type = "ANY_SHOT_FOUND"

        if shot is None:
            return None, 0.0, 10.0, "NO_SHOT"

        contact_time = max(
            0.0,
            min(10.0, shot.intercept_time - self.time)
        )

        distance = self.me.location.dist(self.ball.location)
        local_ball = self.me.local_location(self.ball.location)
        angle = abs(Vector(x=1).angle2D(local_ball))

        # Goal-directed shots start with a higher score than general touches.
        score = 78.0 if shot_type == "SHOT_FOUND" else 64.0

        # Prefer opportunities that can be reached quickly and directly.
        score -= min(contact_time, 4.0) * 7.0
        score -= min(angle, 3.14) * 7.0
        score -= min(distance / 3000.0, 1.0) * 10.0

        if self.me.boost < 25:
            score -= 4.0

        # Don't penalise a genuine defensive emergency.
        if self.defensive_emergency():
            score += 15.0

        score = max(0.0, min(100.0, score))

        return shot, score, contact_time, shot_type

    def should_commit_to_shot(self, my_score, my_contact_time):
        """Yield only when a teammate has a meaningfully better opportunity."""
        if not self.friends:
            return True

        # Don't let normal teamplay logic override an urgent own-goal threat.
        if self.defensive_emergency():
            return True

        side = utils.side(self.team)
        ball_is_our_side = self.ball.location.y * side > 640

        for friend in self.friends:
            message = self.get_teammate_comm(friend.index, max_age=0.5)

            if message is None:
                continue

            status = message["status"]
            teammate_score = message["score"]
            teammate_time = message["contact_time"]

            # A teammate handling a defensive emergency should be allowed
            # to take responsibility when the ball is in our half.
            if status == "DEFEND" and ball_is_our_side:
                return False

            if status not in {"SHOT_FOUND", "ANY_SHOT_FOUND"}:
                continue

            # A clearly better score plus a reasonably similar arrival time.
            teammate_has_better_shot = (
                teammate_score >= my_score + 8.0
                and teammate_time <= my_contact_time + 0.80
            )

            # If the teammate can arrive substantially earlier and has
            # a comparable opportunity, let them take the first challenge.
            teammate_arrives_first = (
                teammate_time + 0.45 < my_contact_time
                and teammate_score >= my_score - 8.0
            )

            if teammate_has_better_shot or teammate_arrives_first:
                return False

        return True

    def update_teamplay(self):
        """Refresh the local opportunity and broadcast it to teammates."""
        if self.defensive_emergency():
            self.teamplay_shot = None
            self.teamplay_score = 100.0
            self.teamplay_contact_time = 0.0
            self.teamplay_status = "DEFEND"
            self.send_teamplay_comm("DEFEND", 100.0, 0.0)
            return

        # Recalculate on the same cadence as the existing shot selection.
        if self.is_clear() or self.odd_tick == 0:
            (
                self.teamplay_shot,
                self.teamplay_score,
                self.teamplay_contact_time,
                self.teamplay_status,
            ) = self.find_teamplay_opportunity()

        status = self.teamplay_status
        score = self.teamplay_score
        contact_time = self.teamplay_contact_time

        if status == "NO_SHOT" and self.me.boost < 18:
            status = "LOW_BOOST"

        self.send_teamplay_comm(status, score, contact_time)

    def run_logic(self):
        # NOTE This method is ran every tick

        # If the kickoff isn't done
        
       
       
        # Kickoff logic: assign the role once and don't restart
        # the kickoff routine if its stack temporarily becomes empty.
        if not self.kickoff_done:
            if self.kickoff_routine_started:
                return

            if self.should_take_kickoff():
                if self.is_clear():
                    self.kickoff_routine_started = True
                    self.push(routines.speedflip_kickoff())
                return

            cars = [self.me] + list(self.friends)

            kickoff_taker = min(
                cars,
                key=lambda car: car.location.dist(self.ball.location)
            )

            non_takers = [
                car for car in cars
                if car is not kickoff_taker
            ]

            cheater = min(
                non_takers,
                key=lambda car: car.location.dist(
                    kickoff_taker.location
                )
            )

            if len(self.friends) == 1 or cheater is self.me:
                self.kickoff_routine_started = True
                self.push(routines.kickoff_cheat())
            else:
                # This bot is assigned to collect boost.
                self.kickoff_done = True

                boosts = [
                    boost for boost in self.boosts
                    if boost.active and boost.large
                ]

                if boosts and self.is_clear():
                    closest_boost = min(
                        boosts,
                        key=lambda boost: boost.location.dist(
                            self.me.location
                        )
                    )
                    self.push(routines.goto_boost(closest_boost))

            return


        # Share and compare shot opportunities with teammates.
        self.update_teamplay()

        current_name = (
            self.stack[0].__class__.__name__
            if not self.is_clear()
            else None
        )
        current_name = (
            self.stack[0].__class__.__name__
            if not self.is_clear()
            else None
        )

        if self.should_defensive_aerial():
            if current_name == "Aerial":
                return

            # Don't interrupt an active flip or recovery.
            protected = {
                "flip",
                "half_flip",
                "recovery",
                "wave_dash",
                "speed_flip",
                "speedflip_kickoff"
            }

            if current_name not in protected:
                anti_target = (
                    self.friend_goal.right_post,
                    self.friend_goal.left_post
                )
                aerial = tools.find_aerial(self, anti_target)

                if aerial is not None:
                    self.clear()
                    self.push(aerial)
                    return

        

        # If the stack is clear and we're in the air
        if self.is_clear() and self.me.airborne:
            time_since_flip = self.time - getattr(
                self, "last_flip_time", -999.0
            )

            if time_since_flip >= 0.5:
                # Recover - This routine supports floor, wall, and ceiling recoveries, as well as recovering towards a target
                self.push(routines.recovery())

            # we've made our decision and we don't want to run anything else
            return
                # Defensive emergency:
        # Don't leave for boost or wait for a perfect shot when an opponent
        # is threatening the ball in front of our own goal.
        # Defensive emergency.
        
        # Defensive emergency: prioritise an actual interception.
        if self.is_clear() and self.defensive_emergency():
            ball = self.ball.location
            ball_depth = ball.y * utils.side(self.team)
            distance_to_ball = self.me.location.flat_dist(ball)

            # If the ball is close to our goal, or we can reach it
            # quickly, commit to the emergency clear.
            if ball_depth > 2500 or distance_to_ball < 1100:
                self.push(routines.emergency_clear())
            else:
                shadow_routine = routines.shadow()

                if shadow_routine.is_viable(self):
                    self.push(shadow_routine)
                else:
                    self.push(routines.emergency_clear())

            return
        
        

        # TODO this bot will go for boost no matter what - this is AWFUL, especially in a 1v1!
        if len(self.friends) == 1 and not self.defensive_emergency():
            if self.me.boost < 23 and not self.should_prioritize_ball() and not self.defensive_emergency():
                # If the stack is clear
                if self.is_clear():
                    # Get a list of all of the large, active boosts
                    boosts = tuple(boost for boost in self.boosts if boost.active and boost.large)

                    # if there's at least one large and active boost
                    if len(boosts) > 0:
                        # Get the closest boost
                        closest_boost = min(boosts, key=lambda boost: boost.location.dist(self.me.location))
                        # Goto the nearest boost
                        self.push(routines.goto_boost(closest_boost))

                # we've made our decision and we don't want to run anything else
                if not self.is_clear():
                    return
        elif len(self.friends) > 1 and not self.defensive_emergency():
            if self.me.boost < 30 and not self.should_prioritize_ball():
                # If the stack is clear
                if self.is_clear():
                    # Get a list of all of the large, active boosts
                    boosts = tuple(boost for boost in self.boosts if boost.active and boost.large)

                    # if there's at least one large and active boost
                    if len(boosts) > 0:
                        # Get the closest boost
                        closest_boost = min(boosts, key=lambda boost: boost.location.dist(self.me.location))
                        # Goto the nearest boost
                        self.push(routines.goto_boost(closest_boost))

                # we've made our decision and we don't want to run anything else
                if not self.is_clear():
                    return
        else:
            if self.me.boost < 18 and not self.should_prioritize_ball() and not self.defensive_emergency():
                # If the stack is clear
                if self.is_clear():
                    # Get a list of all of the large, active boosts
                    boosts = tuple(boost for boost in self.boosts if boost.active and boost.large)

                    # if there's at least one large and active boost
                    if len(boosts) > 0:
                        # Get the closest boost
                        closest_boost = min(boosts, key=lambda boost: boost.location.dist(self.me.location))
                        # Goto the nearest boost
                        self.push(routines.goto_boost(closest_boost))

                # we've made our decision and we don't want to run anything else
                if not self.is_clear():
                    return
        
        # Give an incoming rolling ball priority over boost collection
        # and ordinary shot selection.
        if self.ball_rolling_toward_me():

            current_name = (
                self.stack[-1].__class__.__name__
                if not self.is_clear()
                else None
            )

            # Don't interrupt an action that must finish first.
            protected = {
                "flip",
                "half_flip",
                "recovery",
                "wave_dash",
                "speed_flip",
                "speedflip_kickoff",
                "Aerial",
            }

            # Keep the existing power clear running.
            if current_name == "power_clear":
                return

            # Let protected routines finish.
            if current_name in protected:
                return

            # Interrupt boost collection, shadowing, or a normal shot.
            self.clear()
            self.push(routines.power_clear())
            return

    
        # Wall-shot attempt: only start from a clear stack so we don't
        # interrupt kickoff, recovery, defence, or an existing shot.
        print(
            f"[WALL DEBUG] CHECK | "
            f"clear={self.is_clear()} | "
            f"airborne={self.me.airborne} | "
            f"stack={[r.__class__.__name__ for r in self.stack]} | "
            f"ball=({self.ball.location.x:.0f}, "
            f"{self.ball.location.y:.0f}, "
            f"{self.ball.location.z:.0f})",
            flush=True
        )


        # if the stack is clear, then run the following - otherwise, if the stack isn't empty, then look for a shot every 4th tick while the other routine is running
        
        if self.is_clear() or self.odd_tick == 0:
            shot = self.teamplay_shot

            if shot is not None:
                should_commit = self.should_commit_to_shot(
                    self.teamplay_score,
                    self.teamplay_contact_time
                )

                if not should_commit:
                    # Only interrupt an ordinary shot routine.
                    # Never cancel a flip, aerial, or recovery here.
                    current_name = (
                        self.stack[0].__class__.__name__
                        if not self.is_clear()
                        else None
                    )

                    ordinary_shots = {
                        "double_jump",
                        "jump_shot",
                        "ground_shot",
                        "Aerial"
                    }

                    if current_name in ordinary_shots:
                        self.clear()

                    # Yield to the teammate's better opportunity.
                    # Continue to the existing fallback behaviour.
                else:
                    if (
                        hasattr(shot, "needs_half_flip")
                        and shot.needs_half_flip(self)
                        and not self.me.airborne
                    ):
                        self.push(routines.half_flip())
                        return

                    if self.is_clear():
                        self.push(shot)
                    else:
                        current_shot_name = (
                            self.stack[0].__class__.__name__
                        )
                        new_shot_name = shot.__class__.__name__

                        if new_shot_name == current_shot_name:
                            self.stack[0].update(shot)
                        else:
                            self.clear()
                            self.push(shot)

                    return


            # TODO we might miss the net, even when using a target - make a pair of targets that are small than the goal so we have a better chance of scoring!
            # If the ball is on the enemy's side of the field, or slightly on our side
            
            if (
                self.ball.location.y * utils.side(self.team) < 640
                and self.should_prioritize_ball()
            ):

                shot = tools.find_shot(self, self.foe_goal_shot)



            # TODO Using an anti-target here could be cool - do to this, pass in a target tuple that's (right_target, left_target) (instead of (left, right)) into tools.find_shot (NOT tools.find_any_shot)
            # TODO When possible, we might want to take a little bit more time to shot the ball anywhere in the opponent's end - this target should probably be REALLY LONG AND HIGH!
            # If we're behind the ball and we couldn't find a shot on target
            if shot is None and self.ball.location.y * utils.side(self.team) < self.me.location.y * utils.side(self.team):
                # Find a shot, but without a target - double_jump, jump_shot, and ground_shot are automatically disabled if we're airborne
                shot = tools.find_any_shot(self)

            # If we found a shot
            if shot is not None:

                if (
                    hasattr(shot, "needs_half_flip")
                    and shot.needs_half_flip(self)
                    and not self.me.airborne
                ):
                    self.push(routines.half_flip())
                    return

                if self.is_clear():
                    self.push(shot)
                else:
                    current_shot_name = self.stack[0].__class__.__name__
                    new_shot_name = shot.__class__.__name__

                    if new_shot_name == current_shot_name:
                        self.stack[0].update(shot)
                    else:
                        self.clear()
                        self.push(shot)

                return

        # TODO this setup is far from ideal - a custom shadow/retreat routine is probably best for the bot...
        # Make sure to put custom routines in a separate file from VirxERLU routines, so you can easily update VirxERLU to newer versions.
        # If the stack is still clear
        if self.is_clear():
            # If the ball is in our half, defend from the far post.
            if self.ball.location.y * utils.side(self.team) > 640:

                ball = self.ball.location

                # Determine which post defense() would use.
                if ball.x >= 0:
                    defensive_post = self.friend_goal.left_post
                else:
                    defensive_post = self.friend_goal.right_post

                # Check if a teammate is already covering that post.
                teammate_at_post = any(
                    friend.location.flat_dist(defensive_post) < 700
                    for friend in self.friends
                )

                if teammate_at_post:
                    # Teammate is already covering the post,
                    # so we retreat instead.
                    retreat_routine = routines.retreat()

                    if retreat_routine.is_viable(self):
                        self.push(retreat_routine)
                        return

               
                # Queue the shot first, underneath the defence routine.
                shot = tools.find_any_shot(self)

                if shot is not None:
                    self.push(shot)

                # The defence routine runs first.
                self.push(routines.defense())
                return


            # If the ball isn't in our half, shadow it.
            
            # In 2v2, actively support the teammate instead of
            # sitting in a distant shadow position.
            else:
                # Preserve the existing 1v1 behaviour.
                shadow_routine = routines.shadow()

                if shadow_routine.is_viable(self):
                    self.push(shadow_routine)

            return


        # If we get here, then we are doing our kickoff, nor can we shoot, nor can we retreat or shadow - so let's just wait!

    def demolished(self):
        # NOTE This method is ran every tick that your bot it demolished

        # If the stack isn't clear
        if not self.is_clear():
            # Clear the stack
            self.clear()

    
    def handle_match_comm(
            self,
            index: int,
            team: int,
            content: bytes,
            display: str | None,
            team_only: bool
        ):
            print(
                f"[COMM CALLBACK] from={index}, team={team}, "
                f"team_only={team_only}, bytes={len(content)}",
                flush=True
            )
        
            if team != self.team or index == self.index:
                return

            if not team_only:
                return

            if not any(friend.index == index for friend in self.friends):
                return

            try:
                message = json.loads(content.decode("utf-8"))

                if message.get("protocol") != "volt_teamplay_v1":
                    return

                status = message.get("status")

                if status not in {
                    "SHOT_FOUND",
                    "ANY_SHOT_FOUND",
                    "LOW_BOOST",
                    "NO_SHOT",
                    "DEFEND"
                }:
                    return

                score = float(message.get("score", 0))
                contact_time = float(message.get("contact_time", 99))

                if not math.isfinite(score) or not 0 <= score <= 100:
                    return

                if not math.isfinite(contact_time) or not 0 <= contact_time <= 10:
                    return

                self.teammate_comms[index] = {
                    "status": status,
                    "score": score,
                    "contact_time": contact_time,
                    "received_at": self.time
                }
                self.print(
                    f"TEAMPLAY RECEIVED from {index}: "
                    f"{status}, score={score:.1f}, time={contact_time:.2f}"
                )

            except (ValueError, TypeError, UnicodeDecodeError, AttributeError):
                return

    def send_teamplay_comm(
            self,
            status: str,
            score: float = 0,
            contact_time: float = 10
        ):
            message = {
                "protocol": "volt_teamplay_v1",
                "status": status,
                "score": round(max(0, min(100, score)), 1),
                "contact_time": round(max(0, min(10, contact_time)), 2)
            }

            signature = (
                message["status"],
                message["score"],
                message["contact_time"]
            )

            # Refresh unchanged messages periodically so they don't expire.
            if (
                signature == self.last_comms_signature
                and self.time - self.last_comms_send_time < 0.25
            ):
                return

            # Limit message frequency.
            if self.time - self.last_comms_send_time < 0.1:
                return

            try:
                self.send_match_comm(
                    json.dumps(message).encode("utf-8"),
                    team_only=True
                )
                print(f"TEAMPLAY SENT: {message}", flush=True)

                self.last_comms_signature = signature
                self.last_comms_send_time = self.time

            except (AttributeError, RuntimeError) as e:
                self.print(f"TEAMPLAY SEND FAILED: {e}")
                return

    def get_teammate_comm(self, index: int, max_age: float = 0.5):
        message = self.teammate_comms.get(index)

        if message is None:
            return None

        if self.time - message["received_at"] > max_age:
            return None

        return message


    def handle_quick_chat(self, index, team, quick_chat):
        # NOTE This is for handling any incoming quick chats

        # See https://github.com/RLBot/RLBot/blob/master/src/main/flatbuffers/rlbot.fbs#L376 for a list of all quick chats
        if self.team is team:
            self.print(quick_chat)
if __name__ == "__main__":
    Bot().run()