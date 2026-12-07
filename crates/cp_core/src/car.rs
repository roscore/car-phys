//! Planar 3-DoF body (x, y, yaw) + four spinning wheels, fixed step. Car frame: x forward, y left.
use crate::setup::*;
use crate::track::{Ground, Track, ARENA};
use crate::tyre::Tyre;

pub const G: f64 = 9.81;
pub const DT: f64 = 1.0 / 240.0;
pub const WHEEL_R: f64 = 0.31;
const WHEEL_I: f64 = 1.1;
/// Slip denominators never go below this speed (low-speed damping, stable at standstill).
const V_LO: f64 = 3.0;
/// Automatic gearbox: 5 forward ratios (reverse uses 1st), final drive sized per car so top gear
/// hits the redline a little above the drag-limited top speed (capped at V_TOP_MAX).
pub const GEARS: [f64; 5] = [3.6, 2.3, 1.65, 1.25, 1.0];
pub const IDLE_RPM: f64 = 900.0;
pub const PEAK_RPM: f64 = 6500.0;
pub const REDLINE: f64 = 7500.0;
/// Upshift / downshift thresholds on the road-speed rpm (not wheel rpm, so wheelspin in a
/// drift holds the gear instead of shifting up).
const UP_RPM: f64 = 6900.0;
const DOWN_RPM: f64 = 4000.0;
const SHIFT_GAP: f64 = 0.3;
/// Clutch slip: engine never lugs below this rpm while driving away.
const CLUTCH_RPM: f64 = 2500.0;
const DRIVELINE_EFF: f64 = 0.9;
const V_TOP_MAX: f64 = 60.0;
const V_REVERSE: f64 = 12.0;
const CDA: f64 = 0.65;
const RHO_AIR: f64 = 1.2;
pub const HALF_LEN: f64 = 2.1;
pub const HALF_WID: f64 = 0.9;

/// Driver inputs: throttle/brake/handbrake 0..1, steer −1 (right)..1 (left).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Input {
    pub throttle: f64,
    pub brake: f64,
    pub steer: f64,
    pub handbrake: f64,
}

impl Input {
    pub fn sanitized(&self) -> Input {
        let c = |v: f64, lo: f64| if v.is_finite() { v.clamp(lo, 1.0) } else { 0.0 };
        Input { throttle: c(self.throttle, 0.0), brake: c(self.brake, 0.0), steer: c(self.steer, -1.0), handbrake: c(self.handbrake, 0.0) }
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Wheel {
    /// Spin rate (rad/s) and accumulated spin angle (rad, for drawing).
    pub omega: f64,
    pub phase: f64,
    pub load: f64,
    /// Slip angle (rad, sign of lateral slip velocity) and slip ratio.
    pub alpha: f64,
    pub kappa: f64,
    /// Normalised combined slip: ≈1 at the grip peak, >1 sliding.
    pub slip: f64,
    /// Sliding speed of the contact patch (m/s).
    pub slip_speed: f64,
    /// Tyre force in the car frame (N).
    pub f: [f64; 2],
    pub ground_mu: f64,
}

#[derive(Clone, Copy, Debug)]
pub struct Car {
    pub x: f64,
    pub y: f64,
    pub yaw: f64,
    pub vx: f64,
    pub vy: f64,
    pub r: f64,
    /// Actual road-wheel steer angle (rad), rate limited.
    pub steer: f64,
    steer_f: f64,
    /// Filtered body accelerations (m/s², car frame) used for load transfer.
    pub ax: f64,
    pub ay: f64,
    /// FL, FR, RL, RR.
    pub w: [Wheel; 4],
    pub braking: bool,
    pub reversing: bool,
    pub wall: bool,
    pub ground: Ground,
    /// Visual body roll (rad, + = leaning left) and pitch (rad, + = nose down).
    pub roll: f64,
    pub pitch: f64,
    /// Gear index 0..5 (shown as 1..5) and engine rpm from the driven wheels.
    pub gear: usize,
    pub rpm: f64,
    shift_t: f64,
}

const RPM: f64 = 60.0 / std::f64::consts::TAU;

/// Engine torque (N·m) at `rpm` for peak power `power` (W): rising to a flat plateau, peak power
/// at PEAK_RPM, about 10 % less power at the redline.
pub fn engine_torque(power: f64, rpm: f64) -> f64 {
    let t0 = power / (PEAK_RPM / RPM);
    if rpm <= PEAK_RPM {
        t0 * (0.7 + 0.3 * (rpm / 4000.0).min(1.0))
    } else {
        t0 * PEAK_RPM / rpm * (1.0 - 0.1 * ((rpm - PEAK_RPM) / (REDLINE - PEAK_RPM)).min(1.5))
    }
}

/// Final drive for a car: top gear at the redline ≈ 1.08 × the drag-limited top speed.
pub fn final_drive(power: f64) -> f64 {
    let v_drag = (2.0 * power.max(0.0) / (RHO_AIR * CDA)).cbrt();
    let v_top = (1.08 * v_drag).clamp(30.0, V_TOP_MAX);
    REDLINE / RPM / (v_top / WHEEL_R) / GEARS[4]
}

/// Geometry derived from a setup.
pub struct Geom {
    pub a: f64,
    pub b: f64,
    pub t: f64,
    pub pos: [[f64; 2]; 4],
}

pub fn geom(s: &Setup) -> Geom {
    let l = s.0[WHEELBASE];
    let a = l * (1.0 - s.0[WEIGHT_FRONT] / 100.0);
    let b = l - a;
    let t = s.0[TRACK_W];
    Geom { a, b, t, pos: [[a, t / 2.0], [a, -t / 2.0], [-b, t / 2.0], [-b, -t / 2.0]] }
}

/// Static + transferred wheel loads (FL, FR, RL, RR), clamped ≥ 0 and summing to m·g.
pub fn wheel_loads(s: &Setup, ax: f64, ay: f64) -> [f64; 4] {
    let m = s.0[MASS];
    let g = geom(s);
    let l = g.a + g.b;
    let h = s.0[CG_H];
    let (sf, sr) = (m * G * g.b / l / 2.0, m * G * g.a / l / 2.0);
    let dlong = m * ax * h / l / 2.0;
    let dlat = m * ay * h / g.t;
    let kf = s.roll_front();
    let (df, dr) = (dlat * kf, dlat * (1.0 - kf));
    let mut z = [sf - dlong - df, sf - dlong + df, sr + dlong - dr, sr + dlong + dr].map(|v| if v.is_finite() { v.max(0.0) } else { 0.0 });
    let sum: f64 = z.iter().sum();
    if sum > 1e-9 {
        z = z.map(|v| v * m * G / sum);
    } else {
        z = [m * G / 4.0; 4];
    }
    z
}

impl Car {
    pub fn new(p: [f64; 2], yaw: f64) -> Car {
        Car {
            x: p[0],
            y: p[1],
            yaw,
            vx: 0.0,
            vy: 0.0,
            r: 0.0,
            steer: 0.0,
            steer_f: 0.0,
            ax: 0.0,
            ay: 0.0,
            w: [Wheel::default(); 4],
            braking: false,
            reversing: false,
            wall: false,
            ground: Ground::Track,
            roll: 0.0,
            pitch: 0.0,
            gear: 0,
            rpm: IDLE_RPM,
            shift_t: 0.0,
        }
    }

    pub fn speed(&self) -> f64 {
        self.vx.hypot(self.vy)
    }

    /// Body slip angle β (rad): angle between heading and velocity. Slow reversing counts as straight.
    pub fn beta(&self) -> f64 {
        if self.speed() < 1.0 {
            0.0
        } else if self.vx < 0.0 && self.reversing {
            (-self.vy).atan2(-self.vx)
        } else {
            self.vy.atan2(self.vx)
        }
    }

    /// World position of wheel `i` (contact point).
    pub fn wheel_world(&self, s: &Setup, i: usize) -> [f64; 2] {
        let p = geom(s).pos[i];
        let (sn, cs) = self.yaw.sin_cos();
        [self.x + cs * p[0] - sn * p[1], self.y + sn * p[0] + cs * p[1]]
    }

    fn finite(&self) -> bool {
        [self.x, self.y, self.yaw, self.vx, self.vy, self.r, self.steer, self.ax, self.ay, self.rpm, self.shift_t].iter().all(|v| v.is_finite())
            && self.w.iter().all(|w| w.omega.is_finite() && w.phase.is_finite())
    }

    /// One fixed step. `hint` is the track sample index near the car (updated).
    pub fn step(&mut self, setup: &Setup, inp: &Input, track: &Track, hint: &mut Option<usize>) {
        let good = *self;
        self.step_inner(&setup.sanitized(), &inp.sanitized(), track, hint);
        if !self.finite() {
            // Never let a NaN escape: restore the last good state at rest.
            *self = Car { vx: 0.0, vy: 0.0, r: 0.0, ax: 0.0, ay: 0.0, w: [Wheel::default(); 4], gear: 0, rpm: IDLE_RPM, shift_t: 0.0, ..good };
        }
    }

    fn step_inner(&mut self, s: &Setup, inp: &Input, track: &Track, hint: &mut Option<usize>) {
        let dt = DT;
        let m = s.0[MASS];
        let gm = geom(s);
        let iz = m * gm.a * gm.b * 1.05 + 50.0;
        let tyre = Tyre::of_kind(s.choice(TYRE));
        let mu = s.0[MU] * surface_mu(s.choice(SURFACE));
        let speed = self.speed();

        // Steering: smoothed, speed-reduced and rate-limited.
        let max_steer = s.0[MAX_STEER].to_radians();
        // Speed-sensitive ratio (keyboard full lock stays usable at speed), but counter-steer may
        // always reach the body slip angle + 8° so slides stay catchable.
        let mut lim = max_steer / (1.0 + speed / 10.0);
        if inp.steer * self.beta() > 0.0 {
            lim = lim.max(self.beta().abs() + 8f64.to_radians()).min(max_steer);
        }
        let target = inp.steer * lim;
        self.steer_f += (target - self.steer_f) * (1.0 - (-dt / 0.04f64).exp());
        let rate = 2.2 * max_steer * dt;
        self.steer += (self.steer_f - self.steer).clamp(-rate, rate);

        // Reverse: brake while (almost) stopped and no throttle drives backwards.
        if inp.brake > 0.05 && inp.throttle < 0.05 && self.vx < 1.0 {
            self.reversing = true;
        } else if inp.throttle > 0.05 || inp.brake < 0.05 && self.vx > 0.5 {
            self.reversing = false;
        }
        let power = s.0[POWER] * 1000.0;
        let front = s.drive_front();
        let driven = |i: usize| if i < 2 { front } else { 1.0 - front };
        let mut wsum = 0.0;
        let mut wn = 0.0;
        for (i, w) in self.w.iter().enumerate() {
            if driven(i) > 0.0 {
                wsum += w.omega * driven(i);
                wn += driven(i);
            }
        }
        let wv = wsum / wn.max(1e-9) * WHEEL_R;
        let (throttle, brake) = if self.reversing { (-0.35 * inp.brake, 0.0) } else { (inp.throttle, inp.brake) };

        // Automatic gearbox: pick the gear from road speed with hysteresis and a minimum gap.
        let fd = final_drive(power);
        let ratio = |g: usize| GEARS[g] * fd;
        let road_rpm = |g: usize| speed / WHEEL_R * ratio(g) * RPM;
        self.shift_t = (self.shift_t - dt).max(0.0);
        if self.reversing {
            self.gear = 0;
        } else if self.shift_t <= 0.0 {
            if self.gear + 1 < GEARS.len() && road_rpm(self.gear) > UP_RPM {
                self.gear += 1;
                self.shift_t = SHIFT_GAP;
            } else if self.gear > 0 && road_rpm(self.gear) < DOWN_RPM {
                self.gear -= 1;
                self.shift_t = SHIFT_GAP;
            }
        }
        self.gear = self.gear.min(GEARS.len() - 1);
        let g_ratio = ratio(self.gear);
        let wheel_rpm = wv.abs() / WHEEL_R * g_ratio * RPM;
        self.rpm = wheel_rpm.clamp(IDLE_RPM, REDLINE + 200.0);
        let mut t_drive = throttle * engine_torque(power, wheel_rpm.max(CLUTCH_RPM)) * g_ratio * DRIVELINE_EFF;
        // Rev limiter (soft, over 150 rpm) forward; plain speed cap in reverse.
        if !self.reversing {
            t_drive *= ((REDLINE + 150.0 - wheel_rpm) / 150.0).clamp(0.0, 1.0);
        } else if wv < -V_REVERSE {
            t_drive = 0.0;
        }
        self.braking = brake > 0.05;
        let t_brake = 1.3 * m * G * WHEEL_R * brake;
        let bias = s.0[BRAKE_F] / 100.0;

        // Loads from filtered accelerations of the previous step.
        let loads = wheel_loads(s, self.ax, self.ay);
        let mut fsum = [0.0, 0.0];
        let mut mz = 0.0;
        let mut ieff = [WHEEL_I; 4];
        let mut omega = [0.0; 4];
        let (sn, cs) = self.yaw.sin_cos();
        let mut rolling = 0.0;
        let mut on = 0;
        for i in 0..4 {
            let p = gm.pos[i];
            let wp = [self.x + cs * p[0] - sn * p[1], self.y + sn * p[0] + cs * p[1]];
            let pr = track.project(wp, *hint);
            let ground = track.ground(wp, &pr);
            rolling += ground.rolling() / 4.0;
            on += ground.on_track() as usize;
            let w = &mut self.w[i];
            w.load = loads[i];
            w.ground_mu = ground.mu();
            let d = if i < 2 { self.steer } else { 0.0 };
            let (sd, cd) = d.sin_cos();
            let (vx, vy) = (self.vx - self.r * p[1], self.vy + self.r * p[0]);
            let (vxw, vyw) = (cd * vx + sd * vy, -sd * vx + cd * vy);
            let den = vxw.abs().max(V_LO);
            let kappa = (w.omega * WHEEL_R - vxw) / den;
            let tan_a = vyw / den;
            let wmu = mu * w.ground_mu;
            let (fx, fy, rho) = tyre.force(kappa, tan_a, w.load, wmu);
            // Local slope dFx/dκ for the implicit (backward Euler) wheel update.
            let k = ((tyre.force(kappa + 1e-3, tan_a, w.load, wmu).0 - fx) / 1e-3).max(0.0);
            ieff[i] = WHEEL_I + dt * WHEEL_R * WHEEL_R * k / den;
            w.kappa = kappa;
            w.alpha = vyw.atan2(vxw.abs().max(0.5));
            w.slip = rho;
            w.slip_speed = (w.omega * WHEEL_R - vxw).hypot(vyw);
            let (cx, cy) = (fx * cd - fy * sd, fx * sd + fy * cd);
            w.f = [cx, cy];
            fsum[0] += cx;
            fsum[1] += cy;
            mz += p[0] * cy - p[1] * cx;
            let td = t_drive * driven(i) / 2.0;
            omega[i] = w.omega + dt * (td - fx * WHEEL_R) / ieff[i];
        }
        self.ground = if on >= 2 { Ground::Track } else { Ground::Grass };

        // Differentials: a clutch moves torque between the wheels of a driven axle, up to its capacity.
        let lsd = s.choice(LSD);
        let lock = s.0[LSD_LOCK] / 100.0;
        for (axle, (l, r)) in [(0, 1), (2, 3)].into_iter().enumerate() {
            let share = if axle == 0 { front } else { 1.0 - front };
            if share <= 0.0 {
                continue;
            }
            let ta = t_drive * share;
            let cap = match lsd {
                OPEN => 0.0,
                ONE_WAY => if ta > 0.0 { lock * ta } else { 0.0 },
                TWO_WAY => lock * (ta.abs() + 300.0),
                _ => f64::INFINITY,
            };
            let need = (omega[l] - omega[r]) / (dt * (1.0 / ieff[l] + 1.0 / ieff[r]));
            let tc = need.clamp(-cap, cap);
            omega[l] -= tc * dt / ieff[l];
            omega[r] += tc * dt / ieff[r];
        }

        // Brakes (bias) and handbrake (rear) can stop a wheel but never reverse it.
        for i in 0..4 {
            let mut tb = t_brake * if i < 2 { bias } else { 1.0 - bias } / 2.0;
            if i >= 2 {
                tb += 4000.0 * inp.handbrake;
            }
            let dw = tb * dt / ieff[i];
            omega[i] = if omega[i].abs() <= dw { 0.0 } else { omega[i] - dw * omega[i].signum() };
            self.w[i].omega = omega[i];
            self.w[i].phase = (self.w[i].phase + omega[i] * dt).rem_euclid(std::f64::consts::TAU);
        }

        // Aero drag and rolling resistance along the velocity.
        if speed > 1e-6 {
            let f = 0.5 * RHO_AIR * CDA * speed * speed + rolling * m * G * (speed / 0.3).tanh();
            fsum[0] -= f * self.vx / speed;
            fsum[1] -= f * self.vy / speed;
        }

        let (axm, aym) = (fsum[0] / m, fsum[1] / m);
        self.vx += dt * (axm + self.r * self.vy);
        self.vy += dt * (aym - self.r * self.vx);
        self.r += dt * mz / iz;
        let k = 1.0 - (-dt / 0.04f64).exp();
        self.ax += (axm - self.ax) * k;
        self.ay += (aym - self.ay) * k;
        let (sn, cs) = self.yaw.sin_cos();
        self.x += dt * (cs * self.vx - sn * self.vy);
        self.y += dt * (sn * self.vx + cs * self.vy);
        self.yaw = (self.yaw + dt * self.r + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU) - std::f64::consts::PI;

        // Visual roll/pitch from load transfer and suspension stiffness.
        let roll_k = (s.0[SPRING_F] + s.0[SPRING_R] + s.0[ARB_F] + s.0[ARB_R]) * 1000.0 * gm.t * gm.t / 2.0;
        let roll = -m * self.ay * s.0[CG_H] / roll_k.max(1.0);
        let pitch_k = (s.0[SPRING_F] + s.0[SPRING_R]) * 1000.0 * (gm.a + gm.b).powi(2) / 2.0;
        let pitch = -m * self.ax * s.0[CG_H] / pitch_k.max(1.0);
        self.roll = roll.clamp(-0.12, 0.12);
        self.pitch = pitch.clamp(-0.08, 0.08);

        *hint = Some(track.project([self.x, self.y], *hint).idx);
        self.walls();
    }

    /// Soft barriers: push the body back inside the arena and bounce with speed loss.
    fn walls(&mut self) {
        self.wall = false;
        let (sn, cs) = self.yaw.sin_cos();
        for (cx, cy) in [(HALF_LEN, HALF_WID), (HALF_LEN, -HALF_WID), (-HALF_LEN, HALF_WID), (-HALF_LEN, -HALF_WID)] {
            let p = [self.x + cs * cx - sn * cy, self.y + sn * cx + cs * cy];
            for (axis, lim, dir) in [(0, ARENA[0], 1.0), (0, ARENA[1], -1.0), (1, ARENA[2], 1.0), (1, ARENA[3], -1.0)] {
                let pen = (lim - p[axis]) * dir;
                if pen <= 0.0 {
                    continue;
                }
                self.wall = true;
                if axis == 0 { self.x += pen * dir } else { self.y += pen * dir }
                // World velocity, reflect the normal part (restitution 0.3), scrub the tangential part.
                let mut v = [cs * self.vx - sn * self.vy, sn * self.vx + cs * self.vy];
                if v[axis] * dir < 0.0 {
                    v[axis] *= -0.3;
                    v[1 - axis] *= 0.8;
                    self.r *= 0.6;
                }
                self.vx = cs * v[0] + sn * v[1];
                self.vy = -sn * v[0] + cs * v[1];
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn static_loads_sum_and_transfer_direction() {
        let s = Setup::default();
        let m = s.0[MASS];
        let z = wheel_loads(&s, 0.0, 0.0);
        assert!((z.iter().sum::<f64>() - m * G).abs() < 1e-6);
        assert!(z[0] > z[2], "front-heavy 52%");
        // Braking (ax < 0): front gains.
        let b = wheel_loads(&s, -8.0, 0.0);
        assert!(b[0] > z[0] && b[2] < z[2]);
        assert!((b.iter().sum::<f64>() - m * G).abs() < 1e-6);
        // Turning left (ay > 0): right wheels gain.
        let c = wheel_loads(&s, 0.0, 8.0);
        assert!(c[1] > c[0] && c[3] > c[2]);
        // Stiffer front roll → more of the transfer at the front.
        let mut stiff = s;
        stiff.0[ARB_F] = 150.0;
        let c2 = wheel_loads(&stiff, 0.0, 8.0);
        assert!(c2[1] - c2[0] > c[1] - c[0]);
        // Huge accel never goes negative.
        assert!(wheel_loads(&s, 0.0, 1e6).iter().all(|v| *v >= 0.0));
    }
}
