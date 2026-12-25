//! The last second before a touch: tries ways of steering, braking, jumping and dodging into the ball with the
//! ball in the simulation, and keeps the one that sends it best towards a target.
use super::*;

/// Longest time looked ahead, in ticks.
const REACH: i32 = 132;
/// The same with `WIDE`: when every way to get there counts.
const FAR: i32 = 200;
/// Bit of `Aim::boost`: also try the handbrake and reversing, look further ahead, and allow for turning round first.
const WIDE: i32 = 2;
/// The same for a flight.
const FLIGHT: i32 = 360;
const BALL_R: f32 = 91.25;
/// `jump` when there is none. A jump that has already started has a negative tick.
const NEVER: i32 = 9999;

/// One way to go for the ball: hold a steer for a while, then home in on a point beside it at a chosen speed,
/// and perhaps jump or dodge into it.
#[derive(Clone, Copy)]
pub struct Touch { hold: i32, steer: f32, side: f32, speed: f32, jump: i32, up: i32, flip: i32,
    double_hold: i32, dodge: bool, angle: f32,
    /// a flight: be at the ball on this tick, `lift` above or below the line of the shot (0: no flight)
    meet: i32, lift: f32,
    /// The surface normal at take-off; retained across four-tick replans.
    normal: Vec3A,
    /// handbrake for this many ticks; a speed below zero is driving backwards
    slide: i32 }

#[repr(C)]
#[derive(Clone, Copy)]
pub struct Aim {
    pub x: f32, pub y: f32,
    /// half the width of the target, and how high the ball may be there (0: a point to pass to, any height)
    pub half: f32, pub top: f32,
    /// faster than this is no better
    pub speed: f32,
    /// uu/s that a second of waiting is worth, and the price of leaving the ground
    pub hurry: f32, pub leap: f32,
    pub boost: i32,
    /// may it fly
    pub fly: i32,
}

#[derive(Clone, Copy)]
struct Result { score: f32, at: i32, vel: Vec3A, miss: f32 }

fn random_touch(r: &mut Rng) -> Touch {
    let jump = if r.f() < 0.45 { r.k(80) as i32 } else { NEVER };
    Touch { hold: if r.f() < 0.5 { 0 } else { r.k(50) as i32 }, steer: r.stick(), side: (r.f() * 2.0 - 1.0) * 130.0, speed: 500.0 + r.f() * 1800.0,
        jump, up: if r.f() < 0.6 { 3 } else { 3 + r.k(21) as i32 }, flip: if r.f() < 0.75 { 2 + r.k(14) as i32 } else { -1 },
        double_hold: 0, dodge: false, angle: (r.f() * 2.0 - 1.0) * 1.8, meet: 0, lift: 0.0, normal: Vec3A::Z, slide: 0 }
}

fn wide_touch(r: &mut Rng) -> Touch {
    let mut s = random_touch(r);
    let x = r.f();
    if x < 0.2 { s.slide = 6 + r.k(60) as i32; s.hold = 0; }
    else if x < 0.35 { s.speed = -400.0 - r.f() * 1200.0; s.hold = 0; s.angle += std::f32::consts::PI; }
    s
}

/// Flight samples keep the selected ground-shot contact geometry (side and lift).
/// They vary take-off timing, first-jump hold, fast double-jump timing/hold, and
/// single-jump directional dodges. RocketSim then judges the actual contact.
fn flight_candidate(base: &Touch, r: &mut Rng, profile: usize) -> Touch {
    let (up, flip, double_hold, dodge) = match profile % 20 {
        // Classic fast aerials: hold the first jump, release briefly, tap the
        // second jump, and keep boosting/orienting through the flight.
        0 => (24, 2, 1, false),
        1 => (24, 1, 1, false),
        2 => (18, 2, 1, false),
        3 => (12, 2, 1, false),
        4 => (8, 2, 1, false),
        5 => (6, 2, 1, false),
        6 => (4, 2, 1, false),
        7 => (3, 1, 1, false),
        // Also test slightly longer second-jump holds.
        8 => (3, 1, 3, false),
        9 => (6, 2, 3, false),
        // One-jump aerials without a second press.
        10 => (4, -1, 0, false),
        11 => (8, -1, 0, false),
        12 => (12, -1, 0, false),
        13 => (24, -1, 0, false),
        // One first jump followed by a directional dodge/flip.
        14 => (4, 12, 1, true),
        15 => (6, 20, 1, true),
        16 => (8, 32, 1, true),
        17 => (4, 6, 3, false),
        18 => (8, 8, 3, false),
        _ => (12, 3, 3, false),
    };
    let jump = if profile % 20 < 10 {
        [0, 0, 1, 2, 4, 6][r.k(6)] as i32
    } else {
        [0, 2, 4, 6, 9, 12, 16, 20][r.k(8)] as i32
    };
    let first_end = jump + up + flip.max(0) + double_hold;
    let min_meet = (first_end + 18).max(25).min(FLIGHT - 1);
    let span = (FLIGHT - min_meet).max(1) as usize;
    let near_span = span.min(100);
    let extra = (if r.f() < 0.7 { r.k(near_span + 1) } else { r.k(span + 1) }) as i32;
    Touch {
        hold: 0, steer: 0.0, side: base.side, speed: 2300.0,
        jump, up, flip, double_hold, dodge,
        angle: if dodge { (r.f() * 2.0 - 1.0) * 1.25 } else { 0.0 },
        meet: min_meet + extra, lift: base.lift, normal: base.normal, slide: 0,
    }
}

fn changed(mut s: Touch, r: &mut Rng, wide: bool) -> Touch {
    if wide && s.meet == 0 && r.f() < 0.15 { s.slide = if s.slide > 0 && r.f() < 0.3 { 0 } else { (s.slide + ((r.f() + r.f() - 1.0) * 30.0) as i32).clamp(0, 90) }; return s; }
    if s.meet > 0 {
        // Keep the ground-selected contact point fixed while refining flight timing.
        for _ in 0..1 + r.k(2) {
            let g = r.f() + r.f() - 1.0;
            match r.k(7) {
                0 | 1 => s.meet = (s.meet + (g * 24.0) as i32).max(1),
                2 => if s.jump >= 0 { s.jump = (s.jump + (g * 8.0) as i32).clamp(0, 30) },
                3 => s.up = (s.up + (g * 6.0) as i32).clamp(3, 24),
                4 => {
                    s.flip = if s.flip < 0 { 1 + r.k(30) as i32 } else if r.f() < 0.5 { -1 } else { (s.flip + (g * 8.0) as i32).clamp(1, 60) };
                    if s.flip < 0 { s.double_hold = 0; s.dodge = false; }
                    else if r.f() < 0.5 { s.double_hold = 1; s.dodge = true; }
                    else { s.double_hold = 3; s.dodge = false; }
                }
                5 => {
                    s.double_hold = [1, 2, 3, 4, 6][r.k(5)];
                    if s.double_hold == 1 && r.f() < 0.5 { s.dodge = true; }
                    else { s.dodge = false; }
                }
                _ => if s.dodge { s.angle = (s.angle + g * 0.5).clamp(-1.25, 1.25); } else if r.f() < 0.2 {
                    s.dodge = true; s.double_hold = 1; s.flip = 1 + r.k(45) as i32;
                    s.angle = (r.f() * 2.0 - 1.0) * 1.25;
                },
            }
        }
        if s.flip < 0 { s.double_hold = 0; s.dodge = false; }
        let min_meet = (s.jump + s.up + s.flip.max(0) + s.double_hold + 18).max(25);
        s.meet = s.meet.max(min_meet).min(FLIGHT - 1);
        return s;
    }
    for _ in 0..1 + r.k(2) {
        let g = r.f() + r.f() - 1.0;
        match r.k(9) {
            0 => s.hold = (s.hold + (g * 16.0) as i32).max(0),
            1 => s.steer = (s.steer + g * 0.8).clamp(-1.0, 1.0),
            2 | 3 => s.side = (s.side + g * 60.0).clamp(-150.0, 150.0),
            4 => s.speed = if s.speed < 0.0 { (s.speed + g * 600.0).clamp(-1700.0, -300.0) } else { (s.speed + g * 600.0).clamp(300.0, 2300.0) },
            5 => if s.jump == NEVER {
                let n = random_touch(r);
                (s.jump, s.up, s.flip, s.double_hold, s.dodge, s.angle) =
                    (r.k(60) as i32, n.up, n.flip, n.double_hold, n.dodge, n.angle);
            } else if s.jump >= 0 { s.jump = (s.jump + (g * 12.0) as i32).max(0) },
            6 => { s.up = (s.up + (g * 8.0) as i32).clamp(3, 24); s.flip = if s.flip < 0 { 2 + r.k(14) as i32 } else { (s.flip + (g * 8.0) as i32).max(2) }; }
            7 => s.angle = if s.speed < 0.0 { s.angle + g * 1.2 } else { (s.angle + g * 1.2).clamp(-3.1, 3.1) },
            _ => if s.jump >= 0 && r.f() < 0.5 { s.jump = NEVER; s.double_hold = 0; s.dodge = false; } else { s.flip = -1; s.double_hold = 0; s.dodge = false; },
        }
    }
    s
}

fn next_flight_candidate(base: &Touch, r: &mut Rng, profile: &mut usize) -> Touch {
    let selected = *profile;
    *profile += 1;
    flight_candidate(base, r, selected)
}

/// How good it is that the ball leaves `p` with velocity `v`: about the useful uu/s, and by how much it misses.
fn worth(p: Vec3A, v: Vec3A, a: &Aim) -> (f32, f32) {
    let (dx, dy) = (a.x - p.x, a.y - p.y);
    let d = dx.hypot(dy).max(1.0);
    let along = (v.x * dx + v.y * dy) / d;
    if along < 50.0 { return (along - 600.0, 9999.0); }
    let miss = if a.top > 0.0 {
        let t = dy / v.y;
        if !(0.0..8.0).contains(&t) { 5000.0 } else {
            let x = p.x + v.x * t;
            let mut z = p.z + v.z * t - 325.0 * t * t;
            if z < BALL_R { z = BALL_R; }
            (x - a.x).abs() - a.half + (z - a.top).max(0.0) * 1.5
        }
    } else { (v.x * dy - v.y * dx).abs() / v.x.hypot(v.y).max(1.0) - a.half }.max(0.0);
    let on = 1.0 / (1.0 + (miss / 350.0).powi(2));
    let speed = if a.top > 0.0 { along.min(a.speed) } else { a.speed - (along - a.speed).abs() };
    (1300.0 * on + speed * (0.25 + 0.75 * on), miss)
}

struct Driver { t: i32, grounded: bool, dodged: bool, normal: Vec3A }

/// Sticks that turn the car to point `nose` forward, roof up.
fn attitude(q: &CarState, nose: Vec3A) -> [f32; 3] {
    let m = q.phys.rot_mat;
    let up = if nose.z.abs() < 0.95 { Vec3A::Z } else { -m.x_axis };
    let r = up.cross(nose).normalize_or_zero();
    let u = nose.cross(r);
    let mut e = 0.5 * (m.x_axis.cross(nose) + m.y_axis.cross(r) + m.z_axis.cross(u));
    if m.z_axis.dot(u) < -0.9 && m.x_axis.dot(nose) > 0.0 { e += 0.8 * m.x_axis; }
    let stick = |axis: Vec3A, kp: f32, kd: f32| (kp * e.dot(axis) - kd * q.phys.ang_vel.dot(axis)).clamp(-1.0, 1.0);
    [-stick(m.y_axis, 5.0, 0.8), stick(m.z_axis, 5.0, 0.8), -stick(m.x_axis, 4.0, 0.35)]
}

/// Where the car centre should be when it meets the ball at `b`.
fn contact(s: &Touch, b: Vec3A, a: &Aim, normal: Vec3A) -> Vec3A {
    let mut d = Vec3A::new(a.x - b.x, a.y - b.y, if a.top > 0.0 { (a.top * 0.6 - b.z).min(0.0) * 0.5 } else { 0.0 });
    // Wall approaches must place the car centre on the same surface plane:
    // use the shot direction projected into the surface, not a floor-only
    // XY offset that can put the target through the wall.
    d -= normal * d.dot(normal);
    d = d.normalize_or_zero();
    let side = normal.cross(d).normalize_or_zero();
    b - d * 125.0 + side * s.side + normal * (s.lift - 15.0)
}

/// Can boosting close the gap that is left after the jumps? Saves simulating hopeless flights.
fn reachable(s: &Touch, q: &CarState, path: &[Vec3A], a: &Aim) -> bool {
    let Some(b) = path.get(s.meet as usize) else { return false };
    if s.jump < 0 { return true; }
    let (t, air) = (s.meet as f32 / 120.0, (s.meet - s.jump) as f32 / 120.0);
    if air < 0.15 { return false; }
    let h = s.up as f32 / 120.0;
    let second_at = h + s.flip.max(0) as f32 / 120.0;
    let second_air = (air - second_at).max(0.0);
    let second_hold = (s.double_hold as f32 / 120.0).min(second_air);
    let second_lift = if s.flip >= 0 && !s.dodge {
        292.0 * second_air + 1458.0 * (second_hold * second_air - second_hold * second_hold / 2.0)
    } else { 0.0 };
    let jump_lift = 292.0 * air + 1458.0 * (h * air - h * h / 2.0) + second_lift;
    // Jump impulse follows the car's take-off normal (which may be a wall),
    // while gravity always remains world-down.
    let normal = s.normal;
    let gap = contact(s, *b, a, normal) - q.phys.pos - q.phys.vel * t
        - normal * jump_lift + Vec3A::Z * (325.0 * air * air);

    // This is only a cheap rejection bound before the full RocketSim rollout.
    // Credit realistic boost displacement after a short orientation allowance,
    // and account for boost likely spent on the ground before take-off. Keep it
    // deliberately optimistic: the simulated rollout is the final reach test.
    let takeoff = s.jump.max(0) as f32 / 120.0;
    let boost_seconds = (q.boost / 33.3 - takeoff * 0.75)
        .max(0.0)
        .min((air - 0.18).max(0.0));
    let boost_reach = 0.5 * 1058.0 * boost_seconds * boost_seconds;
    let ground_runup = 350.0 * takeoff * takeoff;
    gap.length() < boost_reach + ground_runup + 160.0 && gap.z > -350.0
}

impl Driver {
    fn controls(&mut self, s: &Touch, q: &CarState, b: &PhysState, a: &Aim, path: &[Vec3A]) -> CarControls {
        if s.meet > 0 && self.t >= s.jump {
            let k = self.t - s.jump;
            if k == 0 {
                self.grounded = q.is_on_ground();
                self.normal = s.normal;
            }
            let left = (s.meet - self.t).max(1) as f32 / 120.0;
            let goal = contact(s, path[(s.meet as usize).min(path.len() - 1)], a, self.normal);
            let mut rest = goal - q.phys.pos - q.phys.vel * left + Vec3A::Z * 325.0 * left * left;
            let holding = (s.up - k).max(0) as f32 / 120.0;
            let second = s.flip >= 0 && k < s.up + s.flip;
            rest -= self.normal * (1458.0 * holding * (left - holding / 2.0).max(0.0) + if second { 292.0 * left } else { 0.0 });
            let size = rest.length();
            let mut nose = if size > 70.0 { rest / size } else { (b.pos - q.phys.pos).normalize_or_zero() };
            if k <= s.up + s.flip.max(0) {
                let normal_part = nose.dot(self.normal);
                if normal_part < 0.2 { nose = (nose + self.normal * (0.2 - normal_part)).normalize(); }
            }
            let [pitch, yaw, roll] = attitude(q, nose);
            let mut c = CarControls { throttle: 1.0, steer: 0.0, pitch, yaw, roll, jump: false, handbrake: false,
                boost: k > 3 && q.boost > 0.0 && size > 70.0 && q.phys.rot_mat.x_axis.dot(nose) > 0.8 && size > 17.0 * left * 1.0 };
            if self.grounded {
                if k < s.up { c.jump = true; if k < 3 { c.pitch = 0.0; c.yaw = 0.0; c.roll = 0.0; } }
                let second = s.up + s.flip;
                if s.flip >= 0 && k >= second && k < second + s.double_hold {
                    c.jump = true;
                    if s.dodge {
                        c.pitch = -s.angle.cos();
                        c.yaw = s.angle.sin();
                        c.roll = 0.0;
                    } else {
                        c.pitch = 0.0;
                        c.yaw = 0.0;
                        c.roll = 0.0;
                    }
                }
            }
            self.t += 1;
            return c;
        }
        let (f, r) = (q.phys.rot_mat.x_axis, q.phys.rot_mat.y_axis);
        let v = q.phys.vel.dot(f);
        let gap = b.pos - q.phys.pos;
        let togo = (gap.length() / (v - b.vel.dot(f)).max(400.0)).min(1.2);
        let to = gap + b.vel * togo;
        let flat = to.x.hypot(to.y).max(1.0);
        // a point beside the ball, at right angles to the way there
        let to = Vec3A::new(to.x + to.y / flat * s.side, to.y - to.x / flat * s.side, 0.0);
        let off = to.dot(r).atan2(to.dot(f));
        let boost = a.boost & 1 != 0 && q.boost > 0.0 && v < s.speed - 60.0 && s.speed > 1400.0 && self.t >= s.hold;
        let mut c = CarControls { throttle: ((s.speed - v) / 60.0).clamp(-1.0, 1.0), steer: if self.t < s.hold { s.steer } else { (3.0 * off).clamp(-1.0, 1.0) },
            pitch: 0.0, yaw: 0.0, roll: 0.0, jump: false, boost, handbrake: self.t < s.slide };
        if s.speed < 0.0 && self.t >= s.hold {        // tail first
            let back = (-to.dot(r)).atan2(-to.dot(f));
            c.steer = (3.0 * back).clamp(-1.0, 1.0) * if v > 0.0 { 1.0 } else { -1.0 };
            c.boost = false;
        }
        // still coming down from a dash: land on the wheels, nose within reach of the way the car is going
        if !q.is_on_ground() && self.t < s.jump && !self.dodged {
            let v = Vec3A::new(q.phys.vel.x, q.phys.vel.y, 0.0);
            let mut nose = Vec3A::new(to.x, to.y, 0.0).normalize_or_zero();
            if v.length() > 600.0 && nose.dot(v.normalize()) < 0.8 { nose = (nose + v.normalize() * 1.5).normalize_or_zero(); }
            [c.pitch, c.yaw, c.roll] = attitude(q, nose);
        }
        if self.t >= s.jump {
            let k = self.t - s.jump;
            if k == 0 {
                self.grounded = q.is_on_ground();
                // between two dashes the dodge is there already
                if !self.grounded && may_dodge(q, SAFE_AIR) { c.jump = true; c.pitch = -s.angle.cos(); c.yaw = s.angle.sin(); c.roll = 0.0; self.dodged = true; }
            }
            if self.grounded {
                if k < s.up { c.jump = true; c.boost = false; }
                if s.flip >= 0 && k == s.up + s.flip { c.jump = true; c.pitch = -s.angle.cos(); c.yaw = s.angle.sin(); }
            }
        }
        self.t += 1;
        c
    }
}

impl Worker {
    fn touch(&mut self, from: CarState, ball: BallState, s: &Touch, a: &Aim, path: &[Vec3A]) -> Result {
        self.restore(from);
        self.arena.set_ball_state(ball);
        self.arena.clear_persistent_manifolds();
        let mut d = Driver { t: 0, grounded: true, dodged: false, normal: s.normal };
        let (mut near, mut near_at, mut aside) = (f32::MAX, 0, 0.0);
        let wide = a.boost & WIDE != 0;
        for k in 0..if s.meet > 0 { (s.meet + 12).min(FLIGHT) } else if wide { FAR } else { REACH } {
            let (q, b) = (self.state(), self.arena.get_ball_state().phys);
            self.arena.set_car_controls(self.car, d.controls(s, &q, &b, a, path));
            let hit = self.arena.step_tick().iter().any(|e| matches!(e, ArenaEvent::CarHitBall(_)));
            if hit {
                // the push can last a few ticks
                for _ in 0..4 {
                    let (q, b) = (self.state(), self.arena.get_ball_state().phys);
                    self.arena.set_car_controls(self.car, d.controls(s, &q, &b, a, path));
                    self.arena.step_tick();
                }
                let b = self.arena.get_ball_state().phys;
                let (good, miss) = worth(b.pos, b.vel, a);
                return Result { score: good - a.hurry * k as f32 / 120.0
                    - if s.jump <= k { if s.meet > 0 { a.leap * 0.2 } else { a.leap } } else { 0.0 }
                    - if s.meet > 0 { 2.0 * (from.boost - self.state().boost).max(0.0) } else { 0.0 }, at: k, vel: b.vel, miss };
            }
            if wide && self.arena.get_ball_state().phys.pos.y.abs() > 5120.0 + BALL_R { break; }      // a goal
            let gap = self.arena.get_ball_state().phys.pos - self.state().phys.pos;
            let l = gap.length();
            if l < near { near = l; near_at = k; aside = (gap.x * (a.y - b.pos.y) - gap.y * (a.x - b.pos.x)).abs() / (a.x - b.pos.x).hypot(a.y - b.pos.y).max(1.0); }
            else if k > near_at + if s.meet > 0 { 60 } else if wide && near > 260.0 { 70 } else { 8 } { break; }
        }
        Result { score: -2500.0 - near - 0.5 * aside, at: -1, vel: Vec3A::ZERO, miss: 9999.0 }
    }

    fn find_touch(&mut self, from: CarState, ball: BallState, warm: Option<Touch>, a: &Aim, path: &[Vec3A], evals: usize, until: Option<Instant>, fresh: f32) -> (Result, Touch, usize) {
        let mut best = warm.unwrap_or(Touch {
            hold: 0, steer: 0.0, side: 0.0, speed: 1400.0, jump: NEVER,
            up: 3, flip: 6, double_hold: 0, dodge: false, angle: 0.0,
            meet: 0, lift: 0.0, normal: from.phys.rot_mat.z_axis, slide: 0,
        });
        // In Volt's contact mode, fly also gates jump-based shot touches.
        // Pilot.dash() uses a separate planner path, so native chain-dash hops
        // remain available when this flag is off.
        if a.fly == 0 {
            best.jump = NEVER;
            best.meet = 0;
            best.double_hold = 0;
            best.dodge = false;
        }
        if from.is_on_ground() { best.normal = from.phys.rot_mat.z_axis; }
        let wide = a.boost & WIDE != 0;
        let mut top = self.touch(from, ball, &best, a, path);
        // Short, low-boost aerials are still worth simulating; RocketSim decides
        // whether they can actually reach the fixed contact geometry.
        let fly = a.fly != 0 && from.boost > 1.0;
        let launch_flight = fly && from.is_on_ground();
        let warm_flight = best.meet > 0;
        let mut flight_anchor = best;
        // Spend the first third establishing the best ordinary touch geometry.
        // Then hold its side/lift offsets fixed while the remaining budget
        // searches aerial take-offs against that same contact geometry.
        let flight_start_after = (evals / 3).max(8).min(evals.max(1));
        let mut flight_started = warm_flight || !launch_flight;
        let mut flight_profile = 0usize;
        let mut n = 1;
        while n < evals && until.is_none_or(|t| Instant::now() < t) {
            if launch_flight && !flight_started && n >= flight_start_after {
                flight_anchor = best;
                flight_started = true;
            }

            let mut s = if warm_flight {
                // Continue the already-selected flight from its current state;
                // do not invent a second take-off after the car is airborne.
                changed(best, &mut self.rng, wide)
            } else if launch_flight && flight_started {
                // New aerials share the best ground-shot side/lift contact.
                // Mutate a winning aerial occasionally, otherwise cycle through
                // every explicit fast-aerial and one-jump-flip profile.
                if best.meet > 0 && n % 4 == 0 {
                    changed(best, &mut self.rng, wide)
                } else {
                    next_flight_candidate(&flight_anchor, &mut self.rng, &mut flight_profile)
                }
            } else if self.rng.f() < fresh {
                if wide { wide_touch(&mut self.rng) } else { random_touch(&mut self.rng) }
            } else {
                changed(best, &mut self.rng, wide)
            };
            // Never let a warm-start or mutated candidate sneak a jump-shot
            // below the selected ball-contact height threshold.
            if a.fly == 0 {
                s.jump = NEVER;
                s.meet = 0;
                s.double_hold = 0;
                s.dodge = false;
            }
            if s.meet > 0 {
                let mut retries = 0;
                while !reachable(&s, &from, path, a) && retries < 12 {
                    s = next_flight_candidate(&flight_anchor, &mut self.rng, &mut flight_profile);
                    retries += 1;
                }
                if !reachable(&s, &from, path, a) {
                    n += 1;
                    continue;
                }
            }
            let r = self.touch(from, ball, &s, a, path);
            if r.score > top.score { top = r; best = s; }
            n += 1;
        }
        (top, best, n)
    }

    pub fn park_ball(&mut self) {
        let mut b = *self.arena.get_ball_state();
        b.phys.pos = Vec3A::new(0.0, 0.0, 1850.0);
        self.arena.set_ball_state(b);
        self.arena.sleep_ball();
        self.arena.clear_persistent_manifolds();
    }
}

/// Plans the next block on the way to a touch. `ball`: position, velocity, spin now. `keep`: the last call planned the
/// same touch one block earlier. `info`: score, seconds to the touch from the end of the queue (-1: none found), the ball's velocity after it, and
/// by how much it misses the target. Returns how many options were tried.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn cd_touch(p: *mut Planner, now: *const State, ball: *const f32, queued: *const Ctl, n_queued: i32, aim: *const Aim, keep: i32, micros: i64, evals: i32, out: *mut Ctl, predicted: *mut State, info: *mut f32) -> i32 {
    let t0 = Instant::now();
    let (p, a) = unsafe { (&mut *p, *aim) };
    let b = unsafe { std::slice::from_raw_parts(ball, 9) };
    let mut s = *p.workers[0].arena.get_ball_state();
    s.phys.pos = Vec3A::new(b[0], b[1], b[2]); s.phys.vel = Vec3A::new(b[3], b[4], b[5]); s.phys.ang_vel = Vec3A::new(b[6], b[7], b[8]);
    s.wake();
    p.workers[0].arena.set_ball_state(s);
    p.workers[0].arena.clear_persistent_manifolds();
    let from = p.play(unsafe { &*now }, unsafe { std::slice::from_raw_parts(queued, n_queued as usize) });
    let s = *p.workers[0].arena.get_ball_state();
    unsafe { *predicted = export(&from, p.air); }
    // the ball's way if nobody touches it
    let path: Vec<Vec3A> = if a.fly == 0 { vec![s.phys.pos] } else {
        let w = &mut p.workers[0];
        w.arena.place_car(w.car, CarCore::grounded(PhysState { pos: Vec3A::new(0.0, if s.phys.pos.y > 0.0 { -5000.0 } else { 5000.0 }, 17.0), ..from.phys }, 0.0));
        w.arena.set_ball_state(s);
        (0..=FLIGHT).map(|_| { let b = w.arena.get_ball_state().phys.pos; w.arena.step_tick(); b }).collect()
    };
    let mut warm = if keep != 0 { p.touch } else { None };
    let until = (micros > 0).then(|| t0 + Duration::from_micros(micros as u64));
    let (mut top, mut total) = (Result { score: f32::MIN, at: -1, vel: Vec3A::ZERO, miss: 9999.0 }, 0);
    for round in 0..2 {
        let stop = until.map(|u| if round == 1 { u } else { t0 + (u - t0) / 2 });
        let fresh = if round == 1 { 0.05 } else if warm.is_some() { 0.3 } else { 0.7 };
        let results: Vec<_> = if let [k] = &mut p.workers[..] {
            vec![k.find_touch(from, s, warm, &a, &path, evals as usize / 2, stop, fresh)]
        } else { std::thread::scope(|x| {
            let hs: Vec<_> = p.workers.iter_mut().map(|k| { let (a, path) = (&a, &path[..]); x.spawn(move || k.find_touch(from, s, warm, a, path, evals as usize / 2, stop, fresh)) }).collect();
            hs.into_iter().map(|h| h.join().unwrap()).collect()
        }) };
        let mut best = None;
        for (r, t, n) in results { total += n; if r.score > top.score || round == 0 && best.is_none() { top = r; best = Some(t); } }
        if best.is_some() { warm = best; }
    }
    let best = warm.unwrap();
    let k = &mut p.workers[0];
    k.restore(from); k.arena.set_ball_state(s); k.arena.clear_persistent_manifolds();
    let mut d = Driver { t: 0, grounded: true, dodged: false, normal: best.normal };
    for i in 0..BLOCK {
        let (q, b) = (k.state(), k.arena.get_ball_state().phys);
        let c = d.controls(&best, &q, &b, &a, &path);
        unsafe { *out.add(i) = Ctl { throttle: c.throttle, steer: c.steer, pitch: c.pitch, yaw: c.yaw, roll: c.roll, jump: if c.jump { 3 } else { 0 }, boost: c.boost as i32, handbrake: c.handbrake as i32 }; }
        k.arena.set_car_controls(k.car, c);
        k.arena.step_tick();
    }
    for k in p.workers.iter_mut() { k.park_ball(); }
    let n = BLOCK as i32;
    p.touch = Some(Touch { hold: (best.hold - n).max(0), slide: (best.slide - n).max(0), jump: if best.jump == NEVER { NEVER } else { best.jump - n }, meet: if best.meet > 0 { (best.meet - n).max(1) } else { 0 }, ..best });
    let o = unsafe { std::slice::from_raw_parts_mut(info, 7) };
    o.copy_from_slice(&[top.score, if top.at < 0 { -1.0 } else { (top.at + 1) as f32 / 120.0 }, top.vel.x, top.vel.y, top.vel.z, top.miss, best.meet as f32]);
    total as i32
}

#[cfg(test)]
mod aerial_search_tests {
    use super::*;

    fn base_touch() -> Touch {
        Touch {
            hold: 0, steer: 0.0, side: 42.0, speed: 1400.0,
            jump: NEVER, up: 3, flip: -1, double_hold: 0, dodge: false,
            angle: 0.0, meet: 0, lift: 0.0, normal: Vec3A::Z, slide: 0,
        }
    }

    #[test]
    fn wall_contact_geometry_stays_on_the_wall_plane() {
        let mut touch = base_touch();
        touch.side = 0.0;
        touch.lift = 15.0;
        let aim = Aim {
            x: 0.0, y: 5120.0, half: 300.0, top: 0.0,
            speed: 2000.0, hurry: 0.0, leap: 0.0, boost: 0, fly: 1,
        };
        let ball = Vec3A::new(4000.0, 100.0, 600.0);
        let wall_contact = contact(&touch, ball, &aim, Vec3A::X);
        let floor_contact = contact(&touch, ball, &aim, Vec3A::Z);
        assert!((wall_contact.x - ball.x).abs() < 0.001);
        assert!((floor_contact.z - ball.z).abs() < 0.001);
    }

    #[test]
    fn flight_profiles_include_fast_aerial_and_single_jump_flip() {
        let mut base = base_touch();
        // A wall take-off normal must survive candidate generation and the
        // subsequent four-tick RocketSim replans.
        base.normal = Vec3A::X;
        let mut rng = Rng(0x1234_5678_9abc_def1);
        let mut profile = 0usize;
        let samples: Vec<_> = (0..20)
            .map(|_| next_flight_candidate(&base, &mut rng, &mut profile))
            .collect();
        assert_eq!(profile, 20);

        let fast = samples[0];
        assert_eq!((fast.up, fast.flip, fast.double_hold, fast.dodge), (24, 2, 1, false));

        let single = samples[10];
        assert_eq!((single.up, single.flip, single.double_hold, single.dodge), (4, -1, 0, false));

        let flipping = samples[14];
        assert_eq!((flipping.up, flipping.flip, flipping.double_hold, flipping.dodge), (4, 12, 1, true));

        for candidate in &samples {
            assert_eq!(candidate.side, base.side);
            assert_eq!(candidate.lift, base.lift);
            assert_eq!(candidate.normal, Vec3A::X);
            assert!(candidate.meet > candidate.jump + candidate.up + candidate.flip.max(0) + candidate.double_hold);
        }
    }
}
