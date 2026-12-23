//! Isolated Zolfy shot-search engine for Volt.
//! Only the touch planner is included; the chain-dash movement planner is intentionally absent.
use rocketsim::*;
use std::ffi::{CStr, c_char};
use std::time::{Duration, Instant};
mod shot;
const BLOCK: usize = 4;
const SAFE_AIR: i32 = 2;
const MAX_SPEED: f32 = 2300.0;

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct Ctl {
    pub throttle: f32, pub steer: f32, pub pitch: f32, pub yaw: f32, pub roll: f32,
    pub jump: i32, pub boost: i32, pub handbrake: i32,
}
impl Ctl {
    fn controls(&self) -> CarControls {
        CarControls { throttle: self.throttle, steer: self.steer, pitch: self.pitch, yaw: self.yaw, roll: self.roll, jump: self.jump != 0, boost: self.boost != 0, handbrake: self.handbrake != 0 }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct State {
    pub pos: [f32; 3], pub vel: [f32; 3], pub fwd: [f32; 3], pub right: [f32; 3], pub up: [f32; 3], pub ang: [f32; 3],
    pub boost: f32, pub flip_time: f32, pub flip_dir: [f32; 2], pub since_jump: f32, pub handbrake: f32,
    pub on_ground: i32, pub jumping: i32, pub jumped: i32, pub double_jumped: i32, pub flipped: i32, pub flipping: i32,
    pub wheels: i32, pub air_ticks: i32, pub held: i32, pub jump_ticks: i32,
}

struct Rng(u64);
impl Rng {
    fn next(&mut self) -> u64 { self.0 ^= self.0 << 13; self.0 ^= self.0 >> 7; self.0 ^= self.0 << 17; self.0 }
    fn f(&mut self) -> f32 { (self.next() >> 40) as f32 / 16_777_216.0 }
    fn k(&mut self, n: usize) -> usize { (self.next() >> 11) as usize % n }
    fn stick(&mut self) -> f32 { if self.f() < 0.8 { self.k(3) as f32 - 1.0 } else { self.f() * 2.0 - 1.0 } }
}

struct Worker { arena: Arena, car: usize, rng: Rng }
unsafe impl Send for Worker {}
pub struct Planner { workers: Vec<Worker>, since: f32, air: i32, touch: Option<shot::Touch> }

fn v3(a: [f32; 3]) -> Vec3A { Vec3A::new(a[0], a[1], a[2]) }
fn a3(v: Vec3A) -> [f32; 3] { [v.x, v.y, v.z] }
fn limited(v: Vec3A) -> Vec3A { let l = v.length(); if l > MAX_SPEED { v * (MAX_SPEED / l) } else { v } }
fn limited_spin(v: Vec3A) -> Vec3A { let l = v.length(); if l > 5.5 { v * (5.5 / l) } else { v } }
fn next_air(q: &CarState, air: i32) -> i32 { if q.is_on_ground() { air.min(0) - 1 } else { air.max(0) + 1 } }
fn may_dodge(q: &CarState, air: i32) -> bool { air >= SAFE_AIR && !q.is_on_ground() && !q.has_flipped && !q.has_double_jumped && (!q.has_jumped || q.air_time_since_jump < 1.2) }

impl Worker {
    fn restore(&mut self, s: CarState) { self.arena.seed_car_state(self.car, s); self.arena.refresh_car_sticky_gate(self.car); }
    fn state(&self) -> CarState { *self.arena.get_car_state(self.car) }
    fn park_ball(&mut self) {
        let mut b = *self.arena.get_ball_state();
        b.phys.pos = Vec3A::new(0.0, 0.0, 1850.0);
        self.arena.set_ball_state(b); self.arena.sleep_ball(); self.arena.clear_persistent_manifolds();
    }
}

impl Planner {
    fn play(&mut self, now: &State, queued: &[Ctl]) -> CarState {
        let mut from = self.load(now);
        for q in queued {
            let mut c = q.controls();
            match q.jump { 1 => c.jump = self.air >= SAFE_AIR, 2 => c.jump = from.is_on_ground(), _ => {} }
            let k = &mut self.workers[0];
            k.arena.set_car_controls(k.car, c); k.arena.step_tick();
            let was = from.is_flipping; from = k.state();
            self.since = if from.is_flipping && !was { 0.0 } else { self.since + 1.0 / 120.0 };
            self.air = next_air(&from, self.air);
        }
        from
    }

    fn load(&mut self, s: &State) -> CarState {
        self.air = s.air_ticks;
        let mut k = CarCore::DEFAULT;
        k.phys.pos = v3(s.pos); k.phys.vel = v3(s.vel); k.phys.ang_vel = v3(s.ang);
        k.phys.rot_mat = Mat3A::from_cols(v3(s.fwd), v3(s.right), v3(s.up));
        k.boost = s.boost; k.has_jumped = s.jumped != 0; k.has_double_jumped = s.double_jumped != 0;
        k.has_flipped = s.flipped != 0; k.is_flipping = s.flipping != 0; k.flip_time = s.flip_time;
        k.is_jumping = s.jumping != 0; k.air_time_since_jump = s.since_jump;
        k.controls.jump = s.held != 0; k.jump_ticks = s.jump_ticks.max(0) as u32;
        if s.flipped != 0 { k.flip_rel_torque = Vec3A::new(-s.flip_dir[1], s.flip_dir[0], 0.0); }
        let w = &mut self.workers[0];
        let dt = 1.0 / 120.0; let phys = k.phys;
        k.phys.pos -= phys.vel * dt;
        let back = |v: Vec3A| v - phys.ang_vel.cross(v) * dt;
        let x = back(phys.rot_mat.x_axis).normalize();
        let z = x.cross(back(phys.rot_mat.y_axis)).normalize();
        k.phys.rot_mat = Mat3A::from_cols(x, z.cross(x), z);
        w.arena.place_car(w.car, k); w.arena.reset_car_transient_contacts(w.car);
        w.arena.refresh_car_contacts(w.car); w.arena.refresh_car_sticky_gate(w.car);
        w.arena.edit_car_state(w.car, |c| {
            c.phys = phys; c.handbrake_val = s.handbrake;
            let ground = s.on_ground > 0;
            if s.on_ground >= 0 && c.is_on_ground() != ground {
                let mut down = c.wheels_with_contact().map(|w| w.is_some());
                if ground { down = [true; 4]; }
                let (nose, side) = (phys.rot_mat.x_axis.z, phys.rot_mat.y_axis.z);
                let high = |i: usize| if i < 2 { nose } else { -nose } + if i % 2 == 1 { side } else { -side };
                while !ground && down.iter().filter(|d| **d).count() > 2 {
                    let top = (0..4).filter(|i| down[*i]).max_by(|a, b| high(*a).total_cmp(&high(*b))).unwrap();
                    down[top] = false;
                }
                c.set_contact_flags(ground, down);
            }
        });
        w.state()
    }
}

fn export(q: &CarState, air_ticks: i32) -> State {
    let (m, v) = (q.phys.rot_mat, limited(q.phys.vel)); let w = limited_spin(q.phys.ang_vel);
    State {
        pos: a3(q.phys.pos), vel: a3(v), fwd: a3(m.x_axis), right: a3(m.y_axis), up: a3(m.z_axis), ang: a3(w),
        boost: q.boost, flip_time: q.flip_time, flip_dir: [q.flip_rel_torque.y, -q.flip_rel_torque.x],
        since_jump: q.air_time_since_jump, handbrake: q.handbrake_val, on_ground: q.is_on_ground() as i32,
        jumping: q.is_jumping as i32, jumped: q.has_jumped as i32, double_jumped: q.has_double_jumped as i32,
        flipped: q.has_flipped as i32, flipping: q.is_flipping as i32,
        wheels: q.wheels_with_contact().iter().filter(|w| w.is_some()).count() as i32,
        air_ticks, held: q.prev_controls().jump as i32, jump_ticks: q.jump_ticks as i32,
    }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn cd_new(meshes: *const c_char, threads: i32, seed: u64) -> *mut Planner {
    if meshes.is_null() { return std::ptr::null_mut(); }
    let Ok(path) = unsafe { CStr::from_ptr(meshes) }.to_str() else { return std::ptr::null_mut() };
    if let Err(e) = init(path, true) { eprintln!("zolfy_shot: cannot load collision meshes from {path}: {e}"); return std::ptr::null_mut(); }
    let workers = (0..threads.max(1)).map(|i| {
        let mut arena = Arena::new(GameMode::Soccar);
        let car = arena.add_car(Team::Blue, CarBodyConfig::OCTANE);
        let mut b = *arena.get_ball_state(); b.phys.pos = Vec3A::new(0.0, 0.0, 1850.0);
        arena.set_ball_state(b); arena.sleep_ball();
        let mut rules = *arena.mutator_config(); rules.boost_pads_enabled = false; arena.set_mutator_config(rules);
        Worker { arena, car, rng: Rng((seed + 1) * 7919 + 104_729 * (i as u64 + 1)) }
    }).collect();
    Box::into_raw(Box::new(Planner { workers, since: 99.0, air: 0, touch: None }))
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn cd_free(p: *mut Planner) { if !p.is_null() { drop(unsafe { Box::from_raw(p) }); } }
#[unsafe(no_mangle)]
pub unsafe extern "C" fn cd_reset_touch(p: *mut Planner) { if !p.is_null() { unsafe { (*p).touch = None; } } }
