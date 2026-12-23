from pathlib import Path
from types import SimpleNamespace
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))

from util.zolfy_attack import zolfy_navigation_order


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


def test_hit_with_rejected_strike_reaches_native_chain_dash():
    planner = Planner(1, folder=Path("zolfy_shot/upstream"), known=True)
    try:
        pilot = Pilot(planner, evals=130, micros=14_000, dashes=True)
        # Force the same rejection outcome that Pilot.strike() produces when
        # no acceptable touch is available; do not bypass Pilot.think/Hit.
        pilot.strike = lambda *args: False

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
            (3500.0, 0.0, 92.75, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
            Aim(0.0, 5120.0, 450.0, 480.0, 4500.0, 700.0, 100.0, 1, 2),
            least=400.0, within=9.0, before=9.0,
        )
        order = Hit(
            target, target, None, [target, target, target],
            strike=strike, eager=True,
        )
        found_hop = False
        found_dodge = False
        for _ in range(90):
            pilot.queue = []
            pilot.think(state, order)
            block = list(pilot.queue)
            assert len(block) == 4, "Hit fallback did not append a native four-tick block"
            found_hop |= any(control.jump == 2 for control in block)
            found_dodge |= any(control.jump == 1 for control in block)
            if found_dodge:
                break
            state = planner.rehearse(state, block)

        assert found_hop, "rejected Strike did not fall through to Zolfy's chain opener"
        assert found_dodge, "rejected Strike did not reach Zolfy's native chain dodge"
    finally:
        planner.lib.cd_free(planner.handle)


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



def test_pilot_keeps_zolfy_native_strike_then_dash_order():
    state = State()
    state.pos = F3(0.0, 0.0, 17.0)
    state.vel = F3(1000.0, 0.0, 0.0)
    state.up = F3(0.0, 0.0, 1.0)
    strike = Strike(
        (2200.0, 0.0, 92.75, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
        Aim(5120.0, 0.0, 500.0, 480.0, 4500.0, 700.0, 100.0, 1, 2),
        least=400.0, within=9.0, before=9.0,
    )
    pilot = Pilot.__new__(Pilot)
    pilot.queue = []
    pilot.flight = None
    pilot.striking = 0
    pilot.jumping = []
    pilot.speedflip = lambda *args: False
    pilot.flip_into = lambda *args: False
    pilot.after = lambda now: state
    calls = []
    pilot.strike = lambda *args: calls.append("strike") or False
    pilot.hit = lambda *args: calls.append("hit")
    order = Hit(
        (1800.0, 0.0, 17.0), (2110.0, 0.0, 17.0), None,
        [(1800.0, 0.0, 17.0), (2800.0, 0.0, 17.0), (3600.0, 0.0, 17.0)],
        strike=strike, eager=True,
    )
    Pilot.think(pilot, state, order)
    assert calls == ["strike", "hit"], (
        "Pilot must try the touch search first, then fall through to its "
        "native Hit -> Dash path when the search rejects the touch"
    )


def test_jump_search_reuses_zolfy_attack_hit_and_native_strike_limits():
    from util.zolfy_attack import _ZolfyRunner

    native_aim = Aim(0.0, 5120.0, 450.0, 480.0, 4500.0, 700.0, 100.0, 1, 0)
    native_strike = Strike(
        (0.0, 0.0, 92.75, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
        native_aim, least=400.0, within=9.0, before=9.0,
    )
    native_hit = Hit(
        (300.0, -900.0, 17.0), (0.0, -90.0, 17.0), None,
        [(300.0, -900.0, 17.0), (0.0, 600.0, 17.0), (0.0, 1400.0, 17.0)],
        strike=native_strike, eager=True, keep=90.0,
    )
    seen = []
    pilot = SimpleNamespace(
        queue=[],
        think=lambda state, order: seen.append(order),
    )
    runner = _ZolfyRunner.__new__(_ZolfyRunner)
    runner.pilot = pilot
    runner.brain = SimpleNamespace(attack=lambda me, world, alone: native_hit)
    world = SimpleNamespace(
        ball_now=(0.0, 0.0, 92.75, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
        me=SimpleNamespace(
            pos=(0.0, -1000.0, 17.0), vel=(0.0, 0.0, 0.0),
            fwd=(0.0, 1.0, 0.0), boost=40.0,
        ),
        index=0,
    )
    jump_aim = (0.0, 5120.0, 500.0, 480.0, 4500.0, 700.0, 100.0, 1, 2, 1.2)
    result = runner.make_plan(world, [], jump_aim=jump_aim)

    assert result == []
    assert seen == [native_hit]
    assert native_hit.spot == (300.0, -900.0, 17.0)
    assert native_hit.touch == (0.0, -90.0, 17.0)
    assert native_hit.points[0] == (300.0, -900.0, 17.0)
    assert native_hit.eager is True and native_hit.keep == 90.0
    assert native_strike.least == 400.0
    assert native_strike.within == 9.0 and native_strike.before == 9.0
    assert native_strike.aim.fly == 2
    assert native_strike.aim.x == 0.0 and native_strike.aim.y == 5120.0


def test_nonzero_fly_modes_keep_zolfy_flight_strike_range():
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

    assert attempted(1), "fly=1 must use Zolfy's FLY_FROM=3600"
    assert attempted(2), "nonzero jump-search mode must retain Zolfy's nonzero-fly range"


if __name__ == "__main__":
    test_attack_approaches_use_zolfy_eager_hit_order()
    test_support_and_reposition_keep_zolfy_eager_policy()
    test_boost_pad_route_uses_zolfy_refill_dash_order()
    test_archived_pilot_emits_real_chain_dash_from_dash_order()
    test_hit_with_rejected_strike_reaches_native_chain_dash()
    test_native_jump_search_emits_search_controlled_jump()
    test_pilot_keeps_zolfy_native_strike_then_dash_order()
    test_jump_search_reuses_zolfy_attack_hit_and_native_strike_limits()
    test_nonzero_fly_modes_keep_zolfy_flight_strike_range()
    print("Zolfy native Dash/Pilot and jump-search tests passed")
