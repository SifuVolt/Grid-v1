//! A whole match (cars, ball, pads, goals) for testing bots without the game.
use super::*;

pub struct Match { arena: Arena, ball_only: Arena, air: Vec<i32>, seed: u64 }

/// `mode` per match: cars 0..blue are blue, the rest orange. Call cd_new first; it loads the meshes.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn cd_match_new(blue: i32, orange: i32, seed: u64) -> *mut Match {
    let mut arena = Arena::new(GameMode::Soccar);
    for i in 0..blue + orange { arena.add_car(if i < blue { Team::Blue } else { Team::Orange }, CarBodyConfig::OCTANE); }
    arena.reset_to_random_kickoff(Some(seed));
    Box::into_raw(Box::new(Match { arena, ball_only: Arena::new(GameMode::Soccar), air: vec![0; (blue + orange) as usize], seed }))
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn cd_match_kickoff(m: *mut Match) {
    let m = unsafe { &mut *m };
    m.seed += 1;
    m.arena.reset_to_random_kickoff(Some(m.seed));
    m.air.fill(0);
}

/// Places the ball: position and velocity.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn cd_match_ball(m: *mut Match, b: *const f32) {
    let (m, b) = unsafe { (&mut *m, std::slice::from_raw_parts(b, 6)) };
    let mut s = *m.arena.get_ball_state();
    s.phys.pos = Vec3A::new(b[0], b[1], b[2]); s.phys.vel = Vec3A::new(b[3], b[4], b[5]); s.phys.ang_vel = Vec3A::ZERO;
    m.arena.set_ball_state(s);
}

/// Places one car, at rest on its wheels or moving, upright and facing `yaw`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn cd_match_car(m: *mut Match, i: i32, s: *const State) {
    let (m, s) = unsafe { (&mut *m, &*s) };
    let i = i as usize;
    let phys = PhysState { pos: v3(s.pos), vel: v3(s.vel), ang_vel: v3(s.ang), rot_mat: Mat3A::from_cols(v3(s.fwd), v3(s.right), v3(s.up)) };
    m.arena.place_car(i, CarCore::grounded(phys, s.boost));
    m.arena.reset_car_transient_contacts(i);
    m.arena.refresh_car_contacts(i);
    m.arena.refresh_car_sticky_gate(i);
    m.air[i] = 0;
}

/// One tick. `ctl`: one per car, or null to only read. `cars`: one per car. `demo`: seconds until respawn per car.
/// `ball`: position, velocity, spin. `pads`: seconds until ready. Returns 1 or 2 when blue or orange scored;
/// `touch` is the last car to hit the ball this tick, or -1.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn cd_match_step(m: *mut Match, ctl: *const Ctl, cars: *mut State, demo: *mut f32, ball: *mut f32, pads: *mut f32, touch: *mut i32) -> i32 {
    let m = unsafe { &mut *m };
    let n = m.air.len();
    let mut hit = -1;
    if !ctl.is_null() {
        for i in 0..n { m.arena.set_car_controls(i, unsafe { (*ctl.add(i)).controls() }); }
        for e in m.arena.step_tick() { if let ArenaEvent::CarHitBall(h) = e { hit = h.car_idx as i32; } }
    }
    for i in 0..n {
        let q = *m.arena.get_car_state(i);
        if !ctl.is_null() { m.air[i] = next_air(&q, m.air[i]); }
        unsafe { *cars.add(i) = export(&q, m.air[i]); *demo.add(i) = if q.is_demoed { q.demo_respawn_timer.max(0.01) } else { -1.0 }; }
    }
    let b = m.arena.get_ball_state().phys;
    let out = unsafe { std::slice::from_raw_parts_mut(ball, 9) };
    out[..3].copy_from_slice(&a3(b.pos)); out[3..6].copy_from_slice(&a3(b.vel)); out[6..].copy_from_slice(&a3(b.ang_vel));
    for i in 0..m.arena.num_boost_pads() { unsafe { *pads.add(i) = m.arena.get_boost_pad_state(i).cooldown; } }
    unsafe { *touch = hit; }
    if m.arena.is_ball_scored() { if b.pos.y > 0.0 { 1 } else { 2 } } else { 0 }
}

/// Pad layout: x, y, big(1/0) per pad. Returns how many there are.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn cd_match_pads(m: *mut Match, out: *mut f32) -> i32 {
    let m = unsafe { &*m };
    let n = m.arena.num_boost_pads();
    for i in 0..n { let c = m.arena.get_boost_pad_config(i); unsafe { *out.add(3 * i) = c.pos.x; *out.add(3 * i + 1) = c.pos.y; *out.add(3 * i + 2) = c.is_big as i32 as f32; } }
    n as i32
}

/// The ball on its own from here: position and velocity every `every` ticks, `n` times.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn cd_match_predict(m: *mut Match, every: i32, n: i32, out: *mut f32) {
    let m = unsafe { &mut *m };
    let s = *m.arena.get_ball_state();
    m.ball_only.set_ball_state(s);
    for i in 0..n as usize {
        for _ in 0..every { m.ball_only.step_tick(); }
        let b = m.ball_only.get_ball_state().phys;
        let o = unsafe { std::slice::from_raw_parts_mut(out.add(6 * i), 6) };
        o[..3].copy_from_slice(&a3(b.pos)); o[3..].copy_from_slice(&a3(b.vel));
    }
}
