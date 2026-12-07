//! Closed procedural circuit (Catmull-Rom centreline), skidpad/figure-8 pad and arena walls.
//! World plane: x east, y north, yaw counter-clockwise from +x.

pub const HALF_WIDTH: f64 = 6.5;
pub const KERB: f64 = 1.2;
/// Arena walls (soft barriers): x_min, x_max, y_min, y_max.
pub const ARENA: [f64; 4] = [-160.0, 165.0, -145.0, 125.0];
/// Flat asphalt pad holding the skidpad and figure-8: x_min, x_max, y_min, y_max.
pub const PAD: [f64; 4] = [-95.0, 95.0, -130.0, -80.0];
/// Skidpad circle: centre and radius.
pub const SKIDPAD: ([f64; 2], f64) = ([-55.0, -105.0], 18.0);
/// Figure-8: two circle centres and radius.
pub const FIGURE8: ([f64; 2], [f64; 2], f64) = ([20.0, -105.0], [56.0, -105.0], 16.0);

const CONTROL: [[f64; 2]; 13] = [
    [-60.0, -60.0],
    [40.0, -62.0],
    [100.0, -50.0],
    [122.0, -15.0],
    [100.0, 15.0],
    [60.0, 20.0],
    [35.0, 45.0],
    [60.0, 78.0],
    [20.0, 98.0],
    [-50.0, 92.0],
    [-95.0, 60.0],
    [-112.0, 10.0],
    [-102.0, -38.0],
];

/// What is under a point.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Ground {
    Track,
    Kerb,
    Pad,
    Grass,
}

impl Ground {
    pub fn mu(self) -> f64 {
        match self {
            Ground::Track | Ground::Pad => 1.0,
            Ground::Kerb => 0.92,
            Ground::Grass => 0.55,
        }
    }
    pub fn rolling(self) -> f64 {
        if self == Ground::Grass { 0.08 } else { 0.015 }
    }
    pub fn on_track(self) -> bool {
        self != Ground::Grass
    }
}

pub struct Track {
    /// Centreline samples (≈2 m apart) and cumulative distance.
    pub pts: Vec<[f64; 2]>,
    pub s: Vec<f64>,
    pub length: f64,
}

/// Nearest point on the centreline.
#[derive(Clone, Copy, Debug)]
pub struct Proj {
    pub idx: usize,
    /// Distance along the centreline (0..length).
    pub s: f64,
    /// Signed lateral offset, left of travel positive.
    pub d: f64,
}

fn catmull(p0: [f64; 2], p1: [f64; 2], p2: [f64; 2], p3: [f64; 2], t: f64) -> [f64; 2] {
    let f = |a: f64, b: f64, c: f64, d: f64| {
        0.5 * (2.0 * b + (c - a) * t + (2.0 * a - 5.0 * b + 4.0 * c - d) * t * t + (3.0 * b - a - 3.0 * c + d) * t * t * t)
    };
    [f(p0[0], p1[0], p2[0], p3[0]), f(p0[1], p1[1], p2[1], p3[1])]
}

impl Default for Track {
    fn default() -> Self {
        Track::new()
    }
}

impl Track {
    pub fn new() -> Track {
        let n = CONTROL.len();
        let mut dense = vec![];
        for i in 0..n {
            let c = |k: usize| CONTROL[(i + k + n - 1) % n];
            for j in 0..40 {
                dense.push(catmull(c(0), c(1), c(2), c(3), j as f64 / 40.0));
            }
        }
        // Resample at ~2 m spacing.
        let mut cum = vec![0.0];
        for i in 1..=dense.len() {
            let (a, b) = (dense[i - 1], dense[i % dense.len()]);
            cum.push(cum[i - 1] + (b[0] - a[0]).hypot(b[1] - a[1]));
        }
        let total = cum[dense.len()];
        let m = (total / 2.0).round() as usize;
        let (mut pts, mut s) = (vec![], vec![]);
        let mut k = 0;
        for i in 0..m {
            let target = total * i as f64 / m as f64;
            while cum[k + 1] < target {
                k += 1;
            }
            let t = (target - cum[k]) / (cum[k + 1] - cum[k]).max(1e-9);
            let (a, b) = (dense[k], dense[(k + 1) % dense.len()]);
            pts.push([a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t]);
            s.push(target);
        }
        Track { pts, s, length: total }
    }

    /// Unit tangent at sample `i`.
    pub fn tangent(&self, i: usize) -> [f64; 2] {
        let n = self.pts.len();
        let (a, b) = (self.pts[(i + n - 1) % n], self.pts[(i + 1) % n]);
        let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
        let l = dx.hypot(dy).max(1e-9);
        [dx / l, dy / l]
    }

    /// Position and heading at distance `s` along the centreline.
    pub fn at(&self, s: f64) -> ([f64; 2], f64) {
        let s = s.rem_euclid(self.length);
        let n = self.pts.len();
        let i = self.s.partition_point(|v| *v <= s).saturating_sub(1);
        let (a, b) = (self.pts[i], self.pts[(i + 1) % n]);
        let seg = if i + 1 < n { self.s[i + 1] } else { self.length } - self.s[i];
        let k = (s - self.s[i]) / seg.max(1e-9);
        let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
        ([a[0] + dx * k, a[1] + dy * k], dy.atan2(dx))
    }

    /// Nearest centreline point; searches ±30 samples around `hint`, or everything without one.
    pub fn project(&self, p: [f64; 2], hint: Option<usize>) -> Proj {
        let n = self.pts.len();
        let d2 = |i: usize| (self.pts[i][0] - p[0]).powi(2) + (self.pts[i][1] - p[1]).powi(2);
        let global = || (0..n).min_by(|a, b| d2(*a).total_cmp(&d2(*b))).unwrap_or(0);
        let best = match hint.filter(|h| *h < n) {
            Some(h) => {
                let local = (0..61).map(|k| (h + n + k - 30) % n).min_by(|a, b| d2(*a).total_cmp(&d2(*b))).unwrap_or(0);
                // Far from the hinted section (cut across the infield, teleport): search everything.
                if d2(local) > 15.0 * 15.0 { global() } else { local }
            }
            None => global(),
        };
        let t = self.tangent(best);
        let (dx, dy) = (p[0] - self.pts[best][0], p[1] - self.pts[best][1]);
        let along = dx * t[0] + dy * t[1];
        Proj { idx: best, s: (self.s[best] + along).rem_euclid(self.length), d: t[0] * dy - t[1] * dx }
    }

    pub fn ground(&self, p: [f64; 2], proj: &Proj) -> Ground {
        let ad = proj.d.abs();
        if ad <= HALF_WIDTH {
            Ground::Track
        } else if ad <= HALF_WIDTH + KERB {
            Ground::Kerb
        } else if p[0] >= PAD[0] && p[0] <= PAD[1] && p[1] >= PAD[2] && p[1] <= PAD[3] {
            Ground::Pad
        } else {
            Ground::Grass
        }
    }

    /// Start pose: 20 m before the start/finish line, facing along the track.
    pub fn start(&self) -> ([f64; 2], f64) {
        self.at(self.length - 20.0)
    }

    /// Traffic cones (decoration): around the skidpad, figure-8 and at the start line.
    pub fn cones(&self) -> Vec<[f64; 2]> {
        let mut v = vec![];
        let ring = |v: &mut Vec<[f64; 2]>, c: [f64; 2], r: f64, n: usize| {
            for i in 0..n {
                let a = i as f64 / n as f64 * std::f64::consts::TAU;
                v.push([c[0] + r * a.cos(), c[1] + r * a.sin()]);
            }
        };
        ring(&mut v, SKIDPAD.0, 4.0, 8);
        ring(&mut v, FIGURE8.0, 3.0, 6);
        ring(&mut v, FIGURE8.1, 3.0, 6);
        let (p, h) = self.at(0.0);
        for side in [-1.0, 1.0] {
            let o = HALF_WIDTH + KERB + 1.0;
            v.push([p[0] - h.sin() * o * side, p[1] + h.cos() * o * side]);
        }
        v
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn track_is_closed_sane_and_inside_arena() {
        let t = Track::new();
        assert!(t.length > 600.0 && t.length < 1500.0, "{}", t.length);
        let n = t.pts.len();
        let w = HALF_WIDTH + KERB;
        for i in 0..n {
            let p = t.pts[i];
            assert!(p[0] - w > ARENA[0] + 5.0 && p[0] + w < ARENA[1] - 5.0 && p[1] - w > ARENA[2] + 5.0 && p[1] + w < ARENA[3] - 5.0);
            assert!(!(p[0] + w > PAD[0] && p[0] - w < PAD[1] && p[1] + w > PAD[2] && p[1] - w < PAD[3]), "track over pad");
            // No self-overlap: samples far apart along the loop are far apart in space.
            for j in i + 25..n {
                if n - j + i < 25 {
                    continue;
                }
                let q = t.pts[j];
                assert!((p[0] - q[0]).hypot(p[1] - q[1]) > 2.0 * w + 2.0, "overlap {i} {j}");
            }
        }
        let (p, h) = t.at(10.0);
        let pr = t.project([p[0] - h.sin() * 3.0, p[1] + h.cos() * 3.0], None);
        assert!((pr.s - 10.0).abs() < 1.5 && (pr.d - 3.0).abs() < 0.3, "{pr:?}");
        assert_eq!(t.ground(p, &t.project(p, None)), Ground::Track);
        // A stale hint from the far side of the circuit still finds the right section.
        let far = t.project(p, Some(t.pts.len() / 2));
        assert!(far.d.abs() < 0.5 && (far.s - 10.0).abs() < 1.5, "{far:?}");
        let pad = [0.0, -100.0];
        assert_eq!(t.ground(pad, &t.project(pad, None)), Ground::Pad);
    }
}
