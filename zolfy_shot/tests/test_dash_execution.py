from pathlib import Path
from types import SimpleNamespace
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))

from util.zolfy_attack import zolfy_navigation_order


def agent(boost=60.0, friends=()):
    return SimpleNamespace(me=SimpleNamespace(boost=boost), friends=list(friends))
from zolfy_shot.upstream.pilot import Dash, Pilot
from zolfy_shot.upstream.planner import Aim, F2, F3, Planner, State


def test_attack_approaches_use_zolfy_eager_hit_order():
    for owner in ("ground_shot", "jump_shot", "short_shot"):
        order = zolfy_navigation_order(owner, agent())
        assert order == {"kind": "hit", "radius": 400.0, "eager": True}, (owner, order)


def test_every_ground_navigation_uses_zolfy_eager_dash_thresholds():
    # Eager is no longer a 1v1/low-boost/defensive exception. It is the
    # default Pilot threshold for every Volt ground-navigation destination.
    for owner in ("goto", "grid_defense", "cover_followup_wait", "shadow"):
        for boost, friends in ((60.0, [object()]), (60.0, []), (11.0, [object()])):
            order = zolfy_navigation_order(owner, agent(boost, friends))
            assert order == {"kind": "dash", "radius": 400.0, "eager": True}, (owner, boost, friends, order)


def test_boost_pad_route_uses_zolfy_refill_dash_order():
    order = zolfy_navigation_order("goto_boost", agent(60.0, [object()]))
    assert order == {"kind": "dash", "radius": 175.0, "eager": True}, order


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


if __name__ == "__main__":
    test_attack_approaches_use_zolfy_eager_hit_order()
    test_every_ground_navigation_uses_zolfy_eager_dash_thresholds()
    test_boost_pad_route_uses_zolfy_refill_dash_order()
    test_archived_pilot_emits_real_chain_dash_from_dash_order()
    test_native_jump_search_emits_search_controlled_jump()
    print("Zolfy native Dash/Pilot and jump-search tests passed")
