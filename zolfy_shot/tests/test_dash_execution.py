from pathlib import Path
from types import SimpleNamespace
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))

from util.zolfy_attack import _ZolfyRunner
from zolfy_shot.upstream.pilot import Dash, Pilot
from zolfy_shot.upstream.planner import F2, F3, Planner, State


def test_pilot_hit_uses_the_original_zolfy_dash_handoff():
    pilot = object.__new__(Pilot)
    pilot.eager = True
    state = State()
    state.pos = F3(0.0, 0.0, 17.0)
    state.vel = F3(1100.0, 0.0, 0.0)
    state.fwd = F3(1.0, 0.0, 0.0)
    state.right = F3(0.0, 1.0, 0.0)
    state.up = F3(0.0, 0.0, 1.0)
    state.on_ground = 1
    state.wheels = 4
    state.air_ticks = -30
    state.flip_dir = F2(1.0, 0.0)
    pilot.after = lambda now: state
    captured = []
    pilot.dash = lambda now, order: captured.append(order)

    order = SimpleNamespace(
        spot=(3500.0, 0.0, 17.0),
        points=[(3500.0, 0.0, 17.0)] * 3,
        radius=200.0,
        keep=30.0,
        touch=(3500.0, 0.0, 17.0),
        time=None,
    )
    pilot.hit(None, order)
    assert len(captured) == 1
    assert captured[0].points == order.points
    assert captured[0].radius == order.radius
    # The Pilot retains self.eager from the Hit order, exactly as upstream;
    # it does not add a non-source eager field to the synthetic Dash order.
    assert pilot.eager is True
    assert captured[0].eager is False


def test_navigation_uses_zolfy_attacker_contact_order_even_during_kickoff():
    runner = object.__new__(_ZolfyRunner)
    me = SimpleNamespace(
        pos=(0.0, -2000.0, 17.0),
        vel=(0.0, 0.0, 0.0),
        fwd=(0.0, 1.0, 0.0),
        boost=0.0,
    )
    world = SimpleNamespace(me=me, index=0, kickoff=True)
    chosen = Dash(
        [(420.0, 850.0, 17.0), (900.0, 1200.0, 17.0), (1400.0, 1600.0, 17.0)],
        radius=80.0,
        eager=True,
    )
    calls = []
    pilot = SimpleNamespace(queue=[object()], flight=None, tried=0)

    def attack(actual_me, actual_world, alone):
        calls.append((actual_me, actual_world, alone))
        return chosen

    def think(now, order):
        assert now is world.me
        calls.append(order)
        pilot.queue.append(SimpleNamespace(jump=0))

    pilot.think = think
    runner.pilot = pilot
    runner.brain = SimpleNamespace(attack=attack)
    runner.aim = (0.0, 0.0)

    result = runner.make_plan(
        world,
        list(pilot.queue),
        navigation_mode=True,
    )

    assert world.kickoff is False
    assert calls[0][1:] == (world, False)
    assert calls[1] is chosen
    assert runner.aim == (420.0, 850.0)
    assert len(result) == 1


def test_runner_read_handles_the_live_dodge_transition():
    import util.zolfy_attack as zolfy_module

    class AirState:
        OnGround = 0
        Jumping = 1
        Dodging = 2

    zolfy_module.flat = SimpleNamespace(AirState=AirState)
    runner = object.__new__(_ZolfyRunner)
    runner.since_dodge = 10
    runner.state_is_clear = False
    runner.contacts = SimpleNamespace(grounded=lambda state: False)
    runner.air_ticks = 0
    runner.jump_ticks = 0
    runner.sent = [SimpleNamespace(
        throttle=1.0, steer=0.0, pitch=-1.0, yaw=0.0, roll=0.0,
        jump=1, boost=False, handbrake=False,
    )]
    runner.lag = 0
    runner.slide = 0.0
    runner.was_dodging = False
    runner.dodge_dir = (1.0, 0.0)

    physics = SimpleNamespace(
        location=SimpleNamespace(x=0.0, y=0.0, z=17.0),
        velocity=SimpleNamespace(x=1100.0, y=0.0, z=0.0),
        angular_velocity=SimpleNamespace(x=0.0, y=0.0, z=0.0),
        rotation=SimpleNamespace(pitch=0.0, yaw=0.0, roll=0.0),
    )
    me = SimpleNamespace(
        physics=physics,
        boost=0,
        air_state=AirState.Dodging,
        has_jumped=False,
        has_double_jumped=False,
        has_dodged=False,
        dodge_elapsed=0.0,
        dodge_timeout=-1.0,
    )

    state = runner.read(me, 1)
    assert state.flipping == 1
    assert runner.dodge_dir == (1.0, 0.0)


def test_long_ground_routes_are_handed_to_zolfy_before_legacy_returns():
    utils_source = (ROOT / "utils from util of volt").read_text()
    routines_source = (ROOT / "routines of volt").read_text()
    assert "def capture_zolfy_navigation_target(agent, target, radius=None):" in utils_source
    assert "agent._zolfy_navigation_owner_id = id(agent.stack[-1])" in utils_source
    agent_source = (ROOT / "instructions for chatgpt on volt").read_text()
    assert "id(current) == owner_id" in agent_source
    assert "owner_id != previous_owner_id" in agent_source
    assert "runner.frame = packet.match_info.frame_num - 1" in agent_source
    assert "car.forward * local_target.x" in utils_source
    assert "car.right * local_target.y" in utils_source
    assert "capture_zolfy_navigation_target(agent, final_target)" in routines_source
    assert "radius=175.0 if best_pad is not None else 400.0" in routines_source
    assert "if not boost.large:" in routines_source
    attack_source = (ROOT / "util/zolfy_attack.py").read_text()
    assert "self.brain.attack(me, world, alone=False)" in attack_source
    assert "self.brain.decide(world)" not in attack_source
    main_source = (ROOT / "instructions for chatgpt on volt").read_text()
    assert 'current_name == "grid_defense"' in main_source
    brain_source = (ROOT / "zolfy_shot/upstream/brain.py").read_text()
    assert "int(FLY and p[2] > FLY_OVER)" in brain_source
    shot_source = (ROOT / "zolfy_shot/src/shot.rs").read_text()
    assert "if a.fly == 0 { best.jump = NEVER; best.meet = 0; }" in shot_source
    assert "if a.fly == 0 { s.jump = NEVER; s.meet = 0; }" in shot_source
    pilot_source = (ROOT / "zolfy_shot/upstream/pilot.py").read_text()
    assert "w.hop = float(ground is FLOOR)" in pilot_source
    assert 'runner = getattr(self, "_zolfy_runner", None)' in agent_source
    assert "_zolfy_navigation_runner" not in agent_source
    assert 'current_name != "zolfy_attack"' in agent_source
    assert "self._zolfy_runner = runner" in agent_source


def test_support_routine_has_no_small_pad_detour():
    source = (ROOT / "routines of volt").read_text()
    assert "get_support_pad" not in source
    assert "boost for boost in agent.boosts" not in source or "and not boost.large" not in source
    agent_source = (ROOT / "instructions for chatgpt on volt").read_text()
    assert "if not boost.active or not boost.large:" in agent_source


def test_runner_finishes_committed_dash_controls_before_volt_handoff():
    runner = object.__new__(_ZolfyRunner)
    runner.plan = None
    runner.pilot = SimpleNamespace(opening=0, turning=False)
    runner._was_navigation_dodging = False
    runner.queue = [SimpleNamespace(jump=1)]
    assert runner.navigation_move_pending()
    assert runner.navigation_controls_queued()

    runner.queue = [SimpleNamespace(jump=0)]
    runner._was_navigation_dodging = True
    assert runner.navigation_move_pending()
    assert runner.navigation_controls_queued()

    runner._was_navigation_dodging = False
    runner.pilot.opening = 1
    assert runner.navigation_move_pending()
    assert not runner.navigation_controls_queued()

    runner.pilot.opening = 0
    runner.pilot.turning = True
    assert runner.navigation_move_pending()
    assert not runner.navigation_controls_queued()

    runner.pilot.turning = False
    assert not runner.navigation_move_pending()
    assert not runner.navigation_controls_queued()


def test_archived_pilot_emits_real_chain_dash_from_dash_order():
    folder = Path("zolfy_shot/upstream")
    planner = Planner(1, folder=folder, known=True)
    pilot = Pilot(planner, evals=130, micros=14_000, dashes=True)

    state = State()
    state.pos = F3(0.0, 0.0, 17.0)
    state.vel = F3(1100.0, 0.0, 0.0)
    state.fwd = F3(1.0, 0.0, 0.0)
    state.right = F3(0.0, 1.0, 0.0)
    state.up = F3(0.0, 0.0, 1.0)
    state.boost = 0.0
    state.on_ground = 1
    state.wheels = 4
    state.air_ticks = -30
    state.flip_dir = F2(1.0, 0.0)

    target = (3500.0, 0.0, 17.0)
    order = Dash([target, target, target], radius=175.0, eager=True)
    found_hop = False
    found_dodge = False

    for _ in range(90):
        pilot.queue = []
        pilot.think(state, order)
        block = list(pilot.queue)
        assert len(block) == 4, "Zolfy Pilot did not append a four-tick block"
        found_hop |= any(control.jump == 2 for control in block)
        found_dodge |= any(control.jump == 1 for control in block)
        if found_dodge:
            break
        state = planner.rehearse(state, block)

    planner.lib.cd_free(planner.handle)
    assert found_hop, "the archived Pilot did not execute its chain opener"
    assert found_dodge, (
        "the archived Zolfy Dash/Pilot/Planner did not emit an actual dodge "
        "for a long, aligned, zero-boost ground route"
    )


if __name__ == "__main__":
    test_pilot_hit_uses_the_original_zolfy_dash_handoff()
    test_navigation_uses_zolfy_attacker_contact_order_even_during_kickoff()
    test_runner_read_handles_the_live_dodge_transition()
    test_long_ground_routes_are_handed_to_zolfy_before_legacy_returns()
    test_support_routine_has_no_small_pad_detour()
    test_runner_finishes_committed_dash_controls_before_volt_handoff()
    test_archived_pilot_emits_real_chain_dash_from_dash_order()
    print("Zolfy native Dash/Pilot chain-dash tests passed")
