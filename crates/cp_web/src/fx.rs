//! Visual effects state shared by the 3D and 2D views: skid-mark ring buffer and smoke particles.
use crate::gl::{self, Geo};
use crate::math::V;
use crate::scene::gl_pos;
use cp_core::Sim;

/// Skid segments kept on the ground (oldest overwritten).
pub const SKID_CAP: usize = 3000;
const SMOKE_CAP: usize = 260;
const SKID_W: f32 = 0.2;

#[derive(Clone, Copy)]
pub struct Puff {
    pub p: V,
    pub v: V,
    pub age: f32,
    pub life: f32,
}

#[derive(Default)]
pub struct Fx {
    /// Segments as world-plane endpoints (x, y core coordinates).
    pub skids: Vec<[[f64; 2]; 2]>,
    head: usize,
    last: [Option<[f64; 2]>; 4],
    /// Bumped whenever skids change, so the GPU copy refreshes only then.
    pub skid_ver: u64,
    pub smoke: Vec<Puff>,
    seed: u32,
}

impl Fx {
    fn rand(&mut self) -> f32 {
        self.seed = self.seed.wrapping_mul(1664525).wrapping_add(1013904223);
        (self.seed >> 8) as f32 / (1u32 << 24) as f32
    }

    /// Advance effects by `dt` after the sim moved.
    pub fn update(&mut self, sim: &Sim, dt: f32) {
        let c = &sim.car;
        for i in 0..4 {
            let w = &c.w[i];
            let p = c.wheel_world(&sim.setup, i);
            let sliding = c.speed() > 2.0 && (w.slip > 1.1 && w.slip_speed > 2.5 || w.omega == 0.0 && c.speed() > 3.0);
            if !sliding {
                self.last[i] = None;
                continue;
            }
            match self.last[i] {
                Some(l) if (p[0] - l[0]).hypot(p[1] - l[1]) > 0.35 => {
                    if self.skids.len() < SKID_CAP {
                        self.skids.push([l, p]);
                    } else {
                        self.skids[self.head] = [l, p];
                        self.head = (self.head + 1) % SKID_CAP;
                    }
                    self.skid_ver += 1;
                    self.last[i] = Some(p);
                }
                Some(_) => {}
                None => self.last[i] = Some(p),
            }
            // Smoke when the contact patch slides fast.
            if w.slip_speed > 6.0 && w.slip > 1.3 && self.rand() < (w.slip_speed as f32 / 25.0).min(0.6) {
                let (jx, jz) = (self.rand() - 0.5, self.rand() - 0.5);
                let puff = Puff { p: gl_pos(p[0], p[1], 0.3), v: [jx * 1.5, 0.8 + self.rand(), jz * 1.5], age: 0.0, life: 1.4 + self.rand() };
                if self.smoke.len() < SMOKE_CAP {
                    self.smoke.push(puff);
                } else {
                    let k = (self.rand() * SMOKE_CAP as f32) as usize % SMOKE_CAP;
                    self.smoke[k] = puff;
                }
            }
        }
        for s in &mut self.smoke {
            s.age += dt;
            for k in 0..3 {
                s.p[k] += s.v[k] * dt;
                s.v[k] *= 1.0 - 0.8 * dt;
            }
        }
        self.smoke.retain(|s| s.age < s.life);
    }

    pub fn skid_geo(&self) -> Geo {
        let mut pos = Vec::with_capacity(self.skids.len() * 18);
        for [a, b] in &self.skids {
            let (dx, dy) = ((b[0] - a[0]) as f32, (b[1] - a[1]) as f32);
            let l = dx.hypot(dy).max(1e-4);
            let (nx, ny) = (-dy / l * SKID_W / 2.0, dx / l * SKID_W / 2.0);
            let q = |p: [f64; 2], s: f32| gl_pos(p[0] + (nx * s) as f64, p[1] + (ny * s) as f64, 0.075);
            let (p0, p1, p2, p3) = (q(*a, 1.0), q(*a, -1.0), q(*b, -1.0), q(*b, 1.0));
            for v in [p0, p1, p2, p0, p2, p3] {
                pos.extend(v);
            }
        }
        Geo { pos, ..Geo::default() }
    }

    pub fn smoke_geo(&self) -> Geo {
        // Soft round puffs: a low-poly sphere expanded to plain triangles per particle.
        let unit = gl::sphere(5);
        let mut g = Geo::default();
        for s in &self.smoke {
            let k = s.age / s.life;
            let shade = 0.75 + 0.25 * k;
            let r = 0.35 + 1.6 * k;
            for &i in &unit.idx {
                let i = i as usize * 3;
                for a in 0..3 {
                    g.pos.push(s.p[a] + unit.pos[i + a] * r);
                    g.nrm.push(unit.nrm[i + a]);
                    g.col.push(shade);
                }
            }
        }
        g
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use cp_core::{Input, Setup};

    #[test]
    fn skids_ring_buffer_caps_and_handbrake_leaves_marks() {
        let mut sim = Sim::new(Setup::default());
        let mut fx = Fx::default();
        sim.drive(Input { throttle: 0.8, ..Input::default() }, 4.0);
        for _ in 0..120 {
            sim.drive(Input { steer: 1.0, handbrake: 1.0, ..Input::default() }, 1.0 / 60.0);
            fx.update(&sim, 1.0 / 60.0);
        }
        assert!(!fx.skids.is_empty(), "handbrake slide leaves skid marks");
        assert_eq!(fx.skid_geo().pos.len(), fx.skids.len() * 18);
        fx.skids = vec![[[0.0; 2]; 2]; SKID_CAP];
        fx.head = SKID_CAP - 1;
        fx.last = [Some([0.0, 0.0]); 4];
        fx.update(&sim, 1.0 / 60.0);
        assert!(fx.skids.len() <= SKID_CAP);
    }
}
