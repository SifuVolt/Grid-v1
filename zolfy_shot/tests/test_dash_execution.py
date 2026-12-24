from pathlib import Path
from types import SimpleNamespace
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))

from util.zolfy_attack import _ZolfyRunner, _jump_search_runner, zolfy_navigation_order


def agent(boost=60.0, friends=()):
    return SimpleNamespace(me=SimpleNamespace(boost=boost), friends=list(friends))
from zolfy_shot.upstream.pilot import Dash, Hit, Pilot, Strike
from zolfy_shot.upstream.planner import Aim, F2, F3, Planner, State


def test_attack_approaches_use_zolfy_eager_hit_order():
    for owner in ("ground_shot", "jump_shot", "short_shot"):
        order = zolfy_navigation_order(owner, agent())
        assert order == {"kind": "hit", "radius": 400.0, "eager": True}, (owner, order)


def test_support_and_reposition_keep_zolfy_eager_policy():
    for owner in ("goto", "grid_defense", "cover_followup_wait"):
        order = zolfy_navigation_order(owner, agent(60.0, [object()]))
        assert order == {"kind": "dash", "radius": 400.0, "eager": False}, (owner, order)

    # Zolfy's original Pilot uses eager settling in 1v1 or below 12 boost.
    assert zolfy_navigation_order("goto", agent(60.0, []))["eager"]
    assert zolfy_navigation_order("goto", agent(11.0, [object()]))["eager"]
    # Shadow return routes were explicitly eager at every team size.
    assert zolfy_navigation_order("shadow", agent(60.0, [object()]))["eager"]


def test_boost_pad_route_uses_zolfy_refill_dash_order():
    order = zolfy_navigation_order("goto_boost", agent(60.0, [object()]))
    assert order == {"kind": "dash", "radius": 175.0, "eager": False}, order


def test_shot_navigation_uses_zolfy_brain_attack_order():
    native_order = Hit(
        (1200.0, 300.0, 17.0),
        (900.0, 300.0, 17.0),
        None,
        [(1200.0, 300.0, 17.0), (1800.0, 300.0, 17.0), (2600.0, 300.0, 17.0)],
        eager=True,
    )

    class CapturingPilot:
        def __init__(self):
            self.queue = []
            self.received_order = None

        def think(self, now, order):
            self.received_order = order

    class CapturingBrain:
        def __init__(self):
            self.args = None

        def attack(self, me, world, alone):
            self.args = (me, world, alone)
            return native_order

    runner = _ZolfyRunner.__new__(_ZolfyRunner)
    runner.pilot = CapturingPilot()
    runner.brain = CapturingBrain()
    world = SimpleNamespace(
        me=SimpleNamespace(
            pos=(0.0, 0.0, 17.0),
            vel=(1100.0, 0.0, 0.0),
            fwd=(1.0, 0.0, 0.0),
            boost=40.0,
        ),
        index=0,
    )

    controls = runner.make_plan(
        world, [], navigation_target=(3000.0, 0.0, 17.0),
        navigation_eager=True, navigation_kind="hit",
    )

    assert runner.brain.args[1] is world
    assert runner.brain.args[2] is False  # Volt already selected the attacker.
    assert runner.pilot.received_order is native_order
    assert runner.pilot.received_order.spot == (1200.0, 300.0, 17.0)
    assert runner.pilot.received_order.points[1] == (1800.0, 300.0, 17.0)
    assert controls == []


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
    order = Dash([target, target, target], radius=175.0, eager=False)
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


def test_native_jump_search_emits_search_controlled_jump():
    planner = Planner(1, folder=Path("zolfy_shot/upstream"), known=True)
    try:
        state = State()
        state.pos = F3(0.0, 0.0, 17.0)
        state.vel = F3(1100.0, 0.0, 0.0)
        state.fwd = F3(1.0, 0.0, 0.0)
        state.right = F3(0.0, 1.0, 0.0)
        state.up = F3(0.0, 0.0, 1.0)
        state.boost = 35.0
        state.on_ground = 1
        state.wheels = 4
        state.air_ticks = -30
        state.flip_dir = F2(1.0, 0.0)

        ball = (700.0, 0.0, 92.75, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
        # fly=2 selects the ground-jump search: no aerial candidates, but
        # jump timing, hold, dodge and the full attitude controller are searched.
        aim = Aim(5120.0, 0.0, 500.0, 480.0, 4500.0, 700.0, 100.0, 1, 2)
        found_jump = False
        for tick in range(40):
            touch = planner.touch(state, ball, [], aim, tick > 0, 14_000, 60)
            if any(control.jump for control in touch.block):
                found_jump = True
                break
            state = planner.rehearse(state, touch.block)
        assert found_jump, "the forced jump-search mode never emitted a jump control"
    finally:
        planner.lib.cd_free(planner.handle)



def test_jump_search_reuses_the_navigation_runner_without_resetting_it():
    navigation_runner = SimpleNamespace()
    agent = SimpleNamespace(
        _zolfy_navigation_runner=navigation_runner,
        _zolfy_runner=SimpleNamespace(),
    )
    assert _jump_search_runner(agent) is navigation_runner
    assert agent._zolfy_navigation_runner is navigation_runner


def test_jump_search_preserves_zolfy_brain_attack_geometry():
    native_strike = Strike(
        (2200.0, 300.0, 92.75, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
        Aim(0.0, 5120.0, 620.0, 480.0, 4500.0, 700.0, 100.0, 1, 0),
        least=500.0,
        before=4.0,
    )
    native_order = Hit(
        (1500.0, 200.0, 17.0),
        (1800.0, 250.0, 17.0),
        None,
        [(1500.0, 200.0, 17.0), (2400.0, 500.0, 17.0), (3200.0, 800.0, 17.0)],
        strike=native_strike,
        eager=True,
    )

    class PilotStub:
        def __init__(self):
            self.queue = []
            self.received_order = None

        def think(self, now, order):
            self.received_order = order

    runner = _ZolfyRunner.__new__(_ZolfyRunner)
    runner.pilot = PilotStub()
    runner.brain = SimpleNamespace(attack=lambda me, world, alone: native_order)
    runner.aim = (0.0, 0.0)
    world = SimpleNamespace(
        me=SimpleNamespace(
            pos=(0.0, 0.0, 17.0),
            vel=(1100.0, 0.0, 0.0),
            fwd=(1.0, 0.0, 0.0),
            boost=25.0,
        ),
        index=0,
        ball_now=(2200.0, 300.0, 92.75, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
    )
    jump_aim = (5120.0, 0.0, 500.0, 480.0, 4500.0, 700.0, 100.0, 1, 2, 1.5)

    runner.make_plan(world, [], jump_aim=jump_aim)

    assert runner.pilot.received_order is native_order
    assert native_order.spot == (1500.0, 200.0, 17.0)
    assert native_order.points == [
        (1500.0, 200.0, 17.0),
        (2400.0, 500.0, 17.0),
        (3200.0, 800.0, 17.0),
    ]
    assert native_order.eager
    assert native_strike.aim.fly == 2
    assert native_strike.aim.x == 5120.0
    assert native_strike.before == 1.5


def test_jump_search_hit_order_executes_native_chain_dash_before_touch_search():
    planner = Planner(1, folder=Path("zolfy_shot/upstream"), known=True)
    try:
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
        strike = Strike(
            (4000.0, 0.0, 92.75, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
            Aim(5120.0, 0.0, 500.0, 480.0, 4500.0, 700.0, 100.0, 1, 2),
            least=350.0,
            before=8.0,
        )
        order = Hit(target, target, None, [target, target, target], strike=strike, eager=True)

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

        assert found_hop, "jump-search Hit did not enter Zolfy's native Dash opener"
        assert found_dodge, "jump-search Hit did not execute Zolfy's native chain dodge"
    finally:
        planner.lib.cd_free(planner.handle)


def test_jump_search_waits_for_native_hit_dash_before_touch_search():
    state = State()
    state.pos = F3(0.0, 0.0, 17.0)
    state.vel = F3(1000.0, 0.0, 0.0)
    state.up = F3(0.0, 0.0, 1.0)

    aim = Aim(5120.0, 0.0, 500.0, 480.0, 4500.0, 700.0, 100.0, 1, 2)
    strike = Strike(
        (2200.0, 0.0, 92.75, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
        aim, least=350.0, within=9.0, before=1.0,
    )

    # The native eager Hit threshold is 350 + 0.3 * 1000 = 650 units.
    # While farther away, Pilot.think must call Hit -> Dash, not Strike.
    pilot = Pilot.__new__(Pilot)
    pilot.queue = []
    pilot.flight = None
    pilot.striking = 0
    pilot.jumping = []
    pilot.speedflip = lambda *args: False
    pilot.flip_into = lambda *args: False
    pilot.after = lambda now: state
    strike_calls, hit_calls = [], []
    pilot.strike = lambda *args: strike_calls.append(args) or True
    pilot.hit = lambda *args: hit_calls.append(args)

    far_order = Hit(
        (2000.0, 0.0, 17.0), (2200.0, 0.0, 17.0), None,
        [(2000.0, 0.0, 17.0)] * 3, strike=strike, eager=True,
    )
    Pilot.think(pilot, state, far_order)
    assert not strike_calls, "jump search pre-empted the native Hit -> Dash approach"
    assert hit_calls, "the native Hit -> Dash approach was not called"

    # Once Hit itself would settle and steer the final stretch, the jump
    # search is allowed to take over.
    pilot.queue = []
    pilot.striking = 0
    pilot.jumping = []
    strike_calls.clear()
    hit_calls.clear()
    near_order = Hit(
        (600.0, 0.0, 17.0), (2200.0, 0.0, 17.0), None,
        [(600.0, 0.0, 17.0)] * 3, strike=strike, eager=True,
    )
    Pilot.think(pilot, state, near_order)
    assert strike_calls, "jump search did not take over after native Hit settled"
    assert not hit_calls, "Hit continued after the jump search took over"


def test_jump_only_search_uses_ground_strike_range_not_aerial_range():
    state = State()
    state.pos = F3(0.0, 0.0, 17.0)
    state.vel = F3(1100.0, 0.0, 0.0)
    state.up = F3(0.0, 0.0, 1.0)
    ball = (3000.0, 0.0, 92.75, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)

    def attempted(fly):
        calls = []
        pilot = Pilot.__new__(Pilot)
        pilot.queue = []
        pilot.micros = 0
        pilot.after = lambda now: state
        pilot.planner = SimpleNamespace(
            threads=1,
            touch=lambda *args: calls.append(True) or SimpleNamespace(
                time=None, flight=False, score=0.0, block=[],
            ),
        )
        strike = Strike(ball, Aim(5120.0, 0.0, 500.0, 480.0, 4500.0, 700.0, 100.0, 1, fly))
        assert not pilot.strike(state, strike, 0.0, False)
        return bool(calls)

    assert not attempted(2), "fly=2 jump-only search incorrectly used FLY_FROM=3600"
    assert attempted(1), "fly=1 aerial search should retain FLY_FROM=3600"


if __name__ == "__main__":
    test_attack_approaches_use_zolfy_eager_hit_order()
    test_support_and_reposition_keep_zolfy_eager_policy()
    test_boost_pad_route_uses_zolfy_refill_dash_order()
    test_shot_navigation_uses_zolfy_brain_attack_order()
    test_archived_pilot_emits_real_chain_dash_from_dash_order()
    test_native_jump_search_emits_search_controlled_jump()
    test_jump_search_reuses_the_navigation_runner_without_resetting_it()
    test_jump_search_preserves_zolfy_brain_attack_geometry()
    test_jump_search_hit_order_executes_native_chain_dash_before_touch_search()
    test_jump_search_waits_for_native_hit_dash_before_touch_search()
    test_jump_only_search_uses_ground_strike_range_not_aerial_range()
    print("Zolfy native Dash/Pilot and jump-search tests passed")
