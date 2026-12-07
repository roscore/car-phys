//! 3D scene on top of gl.rs: procedural car, circuit, skid marks, smoke, ghost, arrows, cameras.
//! Core world (x, y) maps to GL (x, 0, −y); yaw ψ gives forward (cos ψ, 0, −sin ψ).
use crate::fx::Fx;
use crate::gl::{self, Geo, Mesh, Paint, Renderer, Theme};
use crate::math::{self, M4, V};
use cp_core::car::{geom, WHEEL_R};
use cp_core::track::{self, HALF_WIDTH, KERB};
use cp_core::{Sim, Track, PRESETS};

pub const DAY: Theme = Theme {
    sky_top: [0.30, 0.50, 0.82],
    horizon: [0.78, 0.84, 0.90],
    checker: [[0.25, 0.39, 0.20], [0.27, 0.42, 0.22]],
    grid: [0.30, 0.45, 0.25],
    amb_sky: [0.52, 0.56, 0.64],
    amb_ground: [0.26, 0.27, 0.22],
    shadow: 0.40,
};

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Cam {
    Chase,
    Top,
    Orbit,
    InCar,
}

pub fn gl_pos(x: f64, y: f64, h: f32) -> V {
    [x as f32, h, -y as f32]
}

/// Car body frame: forward, up, right at the car pose.
pub fn car_frame(x: f64, y: f64, yaw: f64) -> M4 {
    let (s, c) = (yaw as f32).sin_cos();
    math::basis([c, 0.0, -s], [0.0, 1.0, 0.0], [s, 0.0, c], [1.0; 3], gl_pos(x, y, 0.0))
}

/// Box from 8 corners: bottom 4 then top 4, each in order (−x−z, +x−z, +x+z, −x+z).
fn hexa(c: [V; 8]) -> Geo {
    let mut g = Geo::default();
    for f in [[0, 3, 2, 1], [4, 5, 6, 7], [0, 1, 5, 4], [1, 2, 6, 5], [2, 3, 7, 6], [3, 0, 4, 7]] {
        g.append(gl::fan(&f.map(|i| c[i])));
    }
    g
}

/// Axis-aligned box from min/max corners.
fn boxy(lo: V, hi: V) -> Geo {
    let p = |x: f32, y: f32, z: f32| [x, y, z];
    hexa([
        p(lo[0], lo[1], lo[2]),
        p(hi[0], lo[1], lo[2]),
        p(hi[0], lo[1], hi[2]),
        p(lo[0], lo[1], hi[2]),
        p(lo[0], hi[1], lo[2]),
        p(hi[0], hi[1], lo[2]),
        p(hi[0], hi[1], hi[2]),
        p(lo[0], hi[1], hi[2]),
    ])
}

/// Ribbon between two offsets from the centreline, as non-indexed triangles with per-vertex colour.
fn ribbon(t: &Track, d0: f64, d1: f64, h: f32, col: impl Fn(usize) -> V) -> Geo {
    let n = t.pts.len();
    let mut g = Geo::default();
    let at = |i: usize, d: f64| {
        let p = t.pts[i % n];
        let tg = t.tangent(i % n);
        gl_pos(p[0] - tg[1] * d, p[1] + tg[0] * d, h)
    };
    for i in 0..n {
        let (a, b, c, d) = (at(i, d0), at(i, d1), at(i + 1, d1), at(i + 1, d0));
        let cl = col(i);
        for p in [a, c, b, a, d, c] {
            g.pos.extend(p);
            g.nrm.extend([0.0, 1.0, 0.0]);
            g.col.extend(cl);
        }
    }
    g
}

/// Band across the track at distance `s` (start/finish or sector line).
fn line_across(t: &Track, s: f64, width: f64, h: f32, checker: bool) -> Geo {
    let (p, yaw) = t.at(s);
    let (f, l) = ([yaw.cos(), yaw.sin()], [-yaw.sin(), yaw.cos()]);
    let mut g = Geo::default();
    let cells = if checker { 14 } else { 1 };
    let rows = if checker { 2 } else { 1 };
    let cw = 2.0 * HALF_WIDTH / cells as f64;
    let rw = width / rows as f64;
    for i in 0..cells {
        for r in 0..rows {
            let c: V = if !checker { [1.0, 0.85, 0.2] } else if (i + r) % 2 == 0 { [0.95; 3] } else { [0.08; 3] };
            let q = |a: f64, b: f64| {
                let d = -HALF_WIDTH + cw * a;
                let e = -width / 2.0 + rw * b;
                gl_pos(p[0] + l[0] * d + f[0] * e, p[1] + l[1] * d + f[1] * e, h)
            };
            let (i, r) = (i as f64, r as f64);
            let (a, b, c2, d) = (q(i, r), q(i + 1.0, r), q(i + 1.0, r + 1.0), q(i, r + 1.0));
            for v in [a, c2, b, a, d, c2] {
                g.pos.extend(v);
                g.nrm.extend([0.0, 1.0, 0.0]);
                g.col.extend(c);
            }
        }
    }
    g
}

fn flat_rect(x0: f64, x1: f64, y0: f64, y1: f64, h: f32) -> Geo {
    gl::fan(&[gl_pos(x0, y0, h), gl_pos(x1, y0, h), gl_pos(x1, y1, h), gl_pos(x0, y1, h)])
}

pub struct CarMeshes {
    hull: Mesh,
    glass: Mesh,
    roof: Mesh,
    arches: Mesh,
    tyre: Mesh,
    rim: Mesh,
    cube: Mesh,
}

/// Body colour per preset (kei, hatch, sports, drift, rally).
const BODY_COLOURS: [[f32; 3]; 5] = [[0.45, 0.80, 0.68], [0.18, 0.42, 0.85], [0.85, 0.10, 0.08], [0.98, 0.58, 0.08], [0.93, 0.93, 0.95]];
const DRIFT_LOOK: usize = 3;

/// Car meshes in the reference frame (wheelbase 2.55, track 1.55, centred on the wheelbase
/// midpoint): x forward, y up, z right. `draw_car` stretches them to the real geometry.
impl CarMeshes {
    fn new(r: &Renderer) -> Option<CarMeshes> {
        // Lower hull: (x, bottom y, bottom half-width, shoulder y, shoulder hw, top y, top hw).
        let hull_secs: [[f32; 7]; 7] = [
            [-2.12, 0.30, 0.62, 0.55, 0.68, 0.78, 0.58],
            [-1.95, 0.22, 0.68, 0.55, 0.73, 0.82, 0.64],
            [-0.90, 0.20, 0.70, 0.53, 0.74, 0.80, 0.66],
            [0.60, 0.20, 0.70, 0.50, 0.74, 0.75, 0.66],
            [1.45, 0.21, 0.68, 0.46, 0.72, 0.66, 0.62],
            [1.95, 0.24, 0.62, 0.42, 0.66, 0.55, 0.54],
            [2.12, 0.28, 0.54, 0.40, 0.58, 0.48, 0.46],
        ];
        let hull_rings: Vec<Vec<V>> = hull_secs
            .iter()
            .map(|&[x, yb, zb, ys, zs, yt, zt]| vec![[x, yb, zb], [x, ys, zs], [x, yt, zt], [x, yt, -zt], [x, ys, -zs], [x, yb, -zb]])
            .collect();
        // Greenhouse: sloped rear window, roof, raked windscreen (x, belt y, belt hw, top y, top hw).
        let cab = |secs: &[[f32; 5]]| -> Vec<Vec<V>> { secs.iter().map(|&[x, yb, zb, yt, zt]| vec![[x, yb, zb], [x, yt, zt], [x, yt, -zt], [x, yb, -zb]]).collect() };
        let glass = cab(&[[-1.55, 0.79, 0.62, 0.83, 0.60], [-0.82, 0.79, 0.66, 1.20, 0.54], [0.05, 0.77, 0.67, 1.20, 0.54], [0.85, 0.73, 0.66, 0.77, 0.64]]);
        let roof = cab(&[[-0.86, 1.17, 0.56, 1.245, 0.52], [0.08, 1.17, 0.56, 1.245, 0.52]]);
        // Flared wheel arches: a half-ring over each wheel, wider on the outside.
        let mut arches = Geo::default();
        for (wx, side) in [(1.275f32, 1.0f32), (1.275, -1.0), (-1.275, 1.0), (-1.275, -1.0)] {
            let (zi, zo) = (side * 0.55, side * 0.92);
            let rings: Vec<Vec<V>> = (0..=10)
                .map(|k| {
                    let a = k as f32 / 10.0 * std::f32::consts::PI;
                    let p = |rad: f32, z: f32| [wx + rad * a.cos(), WHEEL_R as f32 + rad * a.sin(), z];
                    vec![p(0.37, zi), p(0.44, zi), p(0.44, zo), p(0.37, zo)]
                })
                .collect();
            arches.append(gl::loft(&rings));
        }
        // Tyre with alternating tread bands (vertex colours) so spin reads from behind.
        let mut tyre = gl::cylinder(24);
        tyre.col = (0..tyre.pos.len() / 3)
            .flat_map(|v| {
                let (seg, k) = (v / 10, v % 10);
                let c = if k >= 4 { 0.09 } else if seg / 4 % 2 == 0 { 0.05 } else { 0.16 };
                [c; 3]
            })
            .collect();
        Some(CarMeshes {
            hull: r.mesh(&gl::loft(&hull_rings))?,
            glass: r.mesh(&gl::loft(&glass))?,
            roof: r.mesh(&gl::loft(&roof))?,
            arches: r.mesh(&arches)?,
            tyre: r.mesh(&tyre)?,
            rim: r.mesh(&gl::cylinder(24))?,
            cube: r.mesh(&gl::cube())?,
        })
    }
}

pub struct Scene {
    track: Mesh,
    kerbs: Mesh,
    lines: Mesh,
    pad: Mesh,
    pad_marks: Mesh,
    walls: Mesh,
    cone: Mesh,
    cones: Vec<[f64; 2]>,
    car: CarMeshes,
    skids: Mesh,
    smoke: Mesh,
    arrows: Mesh,
    pub cam: Cam,
    pub orbit: math::OrbitCam,
    heading: f32,
    last_car: V,
    skid_ver: u64,
    look: usize,
}

fn dyn_geo(lines: bool, attrs: bool) -> Geo {
    let one = |on: bool| if on { vec![0.0; 3] } else { vec![] };
    Geo { pos: vec![0.0; 3], nrm: one(attrs), col: one(attrs), idx: vec![], lines }
}

pub fn default_orbit(t: V) -> math::Orbit {
    math::Orbit { target: t, yaw: 0.8, pitch: 0.45, dist: 14.0 }
}

impl Scene {
    pub fn new(r: &mut Renderer, t: &Track) -> Option<Scene> {
        r.theme = DAY;
        r.cell = 8.0;
        r.fog = [180.0, 520.0];
        r.shadow_lift = 0.09;
        r.light = math::norm([0.35, 0.9, 0.25]);
        let asphalt = [0.36, 0.37, 0.39];
        let track = ribbon(t, -HALF_WIDTH, HALF_WIDTH, 0.03, |_| asphalt);
        let mut kerbs = ribbon(t, HALF_WIDTH, HALF_WIDTH + KERB, 0.05, |i| if i % 2 == 0 { [0.85, 0.12, 0.1] } else { [0.95; 3] });
        kerbs.append(ribbon(t, -HALF_WIDTH - KERB, -HALF_WIDTH, 0.05, |i| if i % 2 == 0 { [0.85, 0.12, 0.1] } else { [0.95; 3] }));
        let mut lines = line_across(t, 0.0, 2.0, 0.06, true);
        lines.append(line_across(t, t.length / 3.0, 0.5, 0.06, false));
        lines.append(line_across(t, 2.0 * t.length / 3.0, 0.5, 0.06, false));
        let p = track::PAD;
        let pad = flat_rect(p[0], p[1], p[2], p[3], 0.02);
        let ring = |c: [f64; 2], r0: f32, r1: f32| {
            let mut g = gl::ring(r0, r1, 72);
            for v in g.pos.chunks_mut(3) {
                v[0] += c[0] as f32;
                v[1] = 0.06;
                v[2] -= c[1] as f32;
            }
            g
        };
        let (sc, sr) = track::SKIDPAD;
        let mut pad_marks = ring(sc, sr as f32 - 0.15, sr as f32 + 0.15);
        let (f0, f1, fr) = track::FIGURE8;
        pad_marks.append(ring(f0, fr as f32 - 0.15, fr as f32 + 0.15));
        pad_marks.append(ring(f1, fr as f32 - 0.15, fr as f32 + 0.15));
        // Soft barriers: low blocks along the arena edge.
        let a = track::ARENA;
        let mut walls = Geo::default();
        for (x0, x1, y0, y1) in [
            (a[0] - 1.0, a[1] + 1.0, a[2] - 1.0, a[2]),
            (a[0] - 1.0, a[1] + 1.0, a[3], a[3] + 1.0),
            (a[0] - 1.0, a[0], a[2], a[3]),
            (a[1], a[1] + 1.0, a[2], a[3]),
        ] {
            walls.append(boxy([x0 as f32, 0.0, -y1 as f32], [x1 as f32, 0.9, -y0 as f32]));
        }
        let cone = gl::frustum([0.0, 0.7, 0.0], &[[-0.2, 0.0, -0.2], [0.2, 0.0, -0.2], [0.2, 0.0, 0.2], [-0.2, 0.0, 0.2]]);

        let car = CarMeshes::new(r)?;
        let start = t.start().0;
        let c = gl_pos(start[0], start[1], 0.0);
        Some(Scene {
            track: r.mesh(&track)?,
            kerbs: r.mesh(&kerbs)?,
            lines: r.mesh(&lines)?,
            pad: r.mesh(&pad)?,
            pad_marks: r.mesh(&pad_marks)?,
            walls: r.mesh(&walls)?,
            cone: r.mesh(&cone)?,
            cones: t.cones(),
            car,
            skids: r.mesh(&dyn_geo(false, false))?,
            smoke: r.mesh(&dyn_geo(false, true))?,
            arrows: r.mesh(&dyn_geo(true, false))?,
            cam: Cam::Chase,
            orbit: math::OrbitCam::new(default_orbit(c)),
            heading: t.start().1 as f32,
            last_car: c,
            skid_ver: u64::MAX,
            look: 2,
        })
    }

    /// Draw one car. `ghost` = translucent single colour. `slip_col` colours tyres by slip.
    #[allow(clippy::too_many_arguments)]
    fn draw_car(&self, r: &Renderer, sim: &Sim, pose: (f64, f64, f64), alpha: f32, ghost: bool, slip_col: bool, shadow: bool) {
        let c = &sim.car;
        let s = &sim.setup;
        let g = geom(s);
        let m = &self.car;
        let base = car_frame(pose.0, pose.1, pose.2);
        let (roll, pitch) = if ghost { (0.0, 0.0) } else { (c.roll as f32, c.pitch as f32) };
        let body = math::mul(&base, &math::mul(&math::translate([0.0, 0.04, 0.0]), &math::mul(&math::rot(0, -roll), &math::rot(2, -pitch))));
        let col = BODY_COLOURS[self.look];
        let p = |col: [f32; 3]| if ghost { Paint::lit([0.55, 0.75, 1.0, alpha]) } else { Paint::lit([col[0], col[1], col[2], 1.0]) };
        let sx = (g.a + g.b) as f32 / 2.55;
        let sz = g.t as f32 / 1.55;
        let stretch = math::mul(&body, &math::basis([sx, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, sz], [1.0; 3], [((g.a - g.b) / 2.0) as f32, 0.0, 0.0]));
        let part = |scale: V, at: V| math::mul(&stretch, &math::basis([1., 0., 0.], [0., 1., 0.], [0., 0., 1.], scale, at));
        r.draw(&m.hull, &stretch, p(col));
        r.draw(&m.roof, &stretch, p(col));
        r.draw(&m.glass, &stretch, if ghost { p(col) } else { Paint::lit([0.10, 0.14, 0.19, 1.0]) });
        if !ghost {
            r.draw(&m.arches, &stretch, p([col[0] * 0.8, col[1] * 0.8, col[2] * 0.8]));
            // Grille strip, lamps: brake lights glow while braking, headlights always on.
            r.draw(&m.cube, &part([0.03, 0.08, 0.5], [2.12, 0.33, 0.0]), Paint::lit([0.05, 0.05, 0.06, 1.0]));
            for z in [-0.42f32, 0.42] {
                let mut bp = Paint::lit([0.55, 0.04, 0.04, 1.0]);
                if c.braking || sim.input.handbrake > 0.1 {
                    bp = Paint::flat([1.0, 0.12, 0.08, 1.0]);
                    bp.glow = 0.12;
                }
                r.draw(&m.cube, &part([0.04, 0.09, 0.3], [-2.13, 0.64, z]), bp);
                r.draw(&m.cube, &part([0.06, 0.07, 0.2], [2.12, 0.43, z]), Paint::flat([1.0, 0.97, 0.86, 1.0]));
            }
            if self.look == DRIFT_LOOK {
                let dark = Paint::lit([0.08, 0.08, 0.09, 1.0]);
                r.draw(&m.cube, &part([0.3, 0.035, 1.4], [-1.95, 1.04, 0.0]), dark);
                for z in [-0.45f32, 0.45] {
                    r.draw(&m.cube, &part([0.08, 0.24, 0.04], [-1.92, 0.92, z]), dark);
                }
                for z in [-0.7f32, 0.7] {
                    r.draw(&m.cube, &part([0.34, 0.14, 0.025], [-1.96, 1.03, z]), p(col));
                }
            }
        }
        if shadow {
            r.shadow(&m.hull, &stretch);
            r.shadow(&m.glass, &stretch);
        }
        for i in 0..4 {
            let w = &c.w[i];
            let wp = g.pos[i];
            let steer = if i < 2 { c.steer as f32 } else { 0.0 };
            let side = if wp[1] > 0.0 { -1.0 } else { 1.0 };
            let hub = math::mul(
                &base,
                &math::mul(&math::translate([wp[0] as f32, WHEEL_R as f32, (-wp[1]) as f32]), &math::mul(&math::rot(1, steer), &math::rot(2, -(w.phase as f32)))),
            );
            // Cylinder along y turned onto the axle (z), `off` outward from the wheel centre.
            let axle = |len: f32, dia: f32, off: f32| math::mul(&hub, &math::mul(&math::translate([0.0, 0.0, off * side]), &math::mul(&math::rot(0, std::f32::consts::FRAC_PI_2), &math::basis([1., 0., 0.], [0., 1., 0.], [0., 0., 1.], [dia, len, dia], [0.0; 3]))));
            let tyre_paint = if ghost {
                p([0.0; 3])
            } else if slip_col {
                let k = ((w.slip - 0.6) / 0.8).clamp(0.0, 1.0) as f32;
                Paint::lit([(0.15 + 0.85 * k) * 6.0, (0.8 * (1.0 - k) + 0.1) * 6.0, 0.9, 1.0])
            } else {
                Paint::lit([1.0; 4])
            };
            let tm = axle(0.22, 2.0 * WHEEL_R as f32, 0.0);
            r.draw(&m.tyre, &tm, tyre_paint);
            if !ghost {
                // Silver rim lip, dark wheel face, six silver spokes and a centre cap.
                let silver = Paint::lit([0.80, 0.82, 0.86, 1.0]);
                r.draw(&m.rim, &axle(0.2, 0.44, 0.015), silver);
                r.draw(&m.rim, &axle(0.01, 0.38, 0.116), Paint::lit([0.16, 0.17, 0.19, 1.0]));
                for k in 0..3 {
                    let a = k as f32 * std::f32::consts::PI / 3.0;
                    let sm = math::mul(&hub, &math::mul(&math::rot(2, a), &math::basis([1., 0., 0.], [0., 1., 0.], [0., 0., 1.], [0.37, 0.05, 0.025], [0.0, 0.0, 0.122 * side])));
                    r.draw(&m.cube, &sm, silver);
                }
                r.draw(&m.rim, &axle(0.03, 0.08, 0.125), silver);
            }
            if shadow {
                r.shadow(&m.tyre, &tm);
            }
        }
    }

    /// Update the camera and return (view, proj, eye).
    pub fn camera(&mut self, sim: &Sim, aspect: f32, dt: f32) -> (M4, M4, V) {
        let c = &sim.car;
        let pos = gl_pos(c.x, c.y, 0.0);
        let mut d = c.yaw as f32 - self.heading;
        d -= (d / std::f32::consts::TAU).round() * std::f32::consts::TAU;
        self.heading += d * (1.0 - (-dt * 4.0).exp());
        let delta = math::sub(pos, self.last_car);
        self.last_car = pos;
        self.orbit.goal.target = math::add(self.orbit.goal.target, delta);
        self.orbit.cur.target = math::add(self.orbit.cur.target, delta);
        self.orbit.step(dt);
        let fwd = [self.heading.cos(), 0.0, -self.heading.sin()];
        let (eye, at, up, fov) = match self.cam {
            Cam::Chase => {
                let (e, a) = math::chase(pos, fwd, 7.0, 2.6);
                (e, a, [0.0, 1.0, 0.0], 0.95)
            }
            Cam::Top => (math::add(pos, [0.0, 70.0, 0.0]), pos, [0.0, 0.0, -1.0], 0.9),
            Cam::Orbit => (self.orbit.cur.eye(), self.orbit.cur.target, [0.0, 1.0, 0.0], 0.9),
            Cam::InCar => {
                let m = car_frame(c.x, c.y, c.yaw);
                let e = math::transform(&m, [-0.45, 1.12, -0.33]);
                let a = math::transform(&m, [10.0, 0.9, -0.33]);
                (e, a, [0.0, 1.0, 0.0], 1.15)
            }
        };
        (math::look_at(eye, at, up), math::perspective(fov, aspect, 0.25, 900.0), eye)
    }

    pub fn draw(&mut self, r: &Renderer, sim: &Sim, fx: &Fx, view: (M4, M4, V), viewport: [i32; 4], opts: (bool, bool)) {
        let (slip_col, arrows) = opts;
        let (vm, pm, eye) = view;
        r.begin(&vm, &pm, eye, viewport);
        let id = math::IDENTITY;
        r.draw(&self.track, &id, Paint { pattern: 1e6, ..Paint::lit([1.0; 4]) });
        r.draw(&self.pad, &id, Paint { pattern: 1e6, ..Paint::lit([0.34, 0.35, 0.37, 1.0]) });
        r.draw(&self.kerbs, &id, Paint::lit([1.0; 4]));
        r.draw(&self.lines, &id, Paint::flat([1.0; 4]));
        r.draw(&self.pad_marks, &id, Paint::flat([0.95, 0.95, 0.95, 1.0]));
        r.draw(&self.walls, &id, Paint::lit([0.2, 0.35, 0.75, 1.0]));
        for p in &self.cones {
            let m = math::translate(gl_pos(p[0], p[1], 0.0));
            r.draw(&self.cone, &m, Paint::lit([1.0, 0.45, 0.05, 1.0]));
        }
        // Body look follows the last matching preset (custom tweaks keep it).
        if let Some(i) = PRESETS.iter().position(|p| p.setup == sim.setup) {
            self.look = i;
        }
        if self.cam != Cam::InCar {
            self.draw_car(r, sim, (sim.car.x, sim.car.y, sim.car.yaw), 1.0, false, slip_col, true);
        }
        if fx.skid_ver != self.skid_ver {
            self.skid_ver = fx.skid_ver;
            r.update(&mut self.skids, &fx.skid_geo());
        }
        r.draw(&self.skids, &id, Paint::flat([0.05, 0.05, 0.05, 0.55]));
        if let Some(g) = sim.ghost() {
            self.draw_car(r, sim, g, 0.35, true, false, false);
        }
        r.update(&mut self.smoke, &fx.smoke_geo());
        r.draw(&self.smoke, &id, Paint::lit([0.92, 0.92, 0.94, 0.33]));
        if arrows {
            r.update(&mut self.arrows, &arrow_geo(sim));
            r.draw(&self.arrows, &id, Paint::flat([1.0, 1.0, 1.0, 1.0]));
        }
    }
}

/// Velocity arrow (from the car centre) and per-wheel tyre-force arrows, as line segments.
fn arrow_geo(sim: &Sim) -> Geo {
    let c = &sim.car;
    let m = car_frame(c.x, c.y, c.yaw);
    let mut pts: Vec<V> = vec![];
    let mut arrow = |from: V, to: V| {
        pts.extend([from, to]);
        let d = math::sub(to, from);
        let len = math::dot(d, d).sqrt();
        if len > 0.2 {
            let u = math::scale(d, 1.0 / len);
            let side = math::scale(math::norm(math::cross(u, [0.0, 1.0, 0.0])), 0.25);
            let back = math::sub(to, math::scale(u, 0.4));
            pts.extend([to, math::add(back, side), to, math::sub(back, side)]);
        }
    };
    let h = 1.5;
    // Velocity in the car frame: forward x, right z = −y.
    arrow(math::transform(&m, [0.0, h, 0.0]), math::transform(&m, [c.vx as f32 * 0.25, h, -c.vy as f32 * 0.25]));
    let g = geom(&sim.setup);
    for (i, w) in c.w.iter().enumerate() {
        let p = g.pos[i];
        let base = [p[0] as f32, 0.4, -p[1] as f32];
        let tip = [base[0] + w.f[0] as f32 / 2500.0, 0.4, base[2] - w.f[1] as f32 / 2500.0];
        arrow(math::transform(&m, base), math::transform(&m, tip));
    }
    gl::lines(&pts)
}
