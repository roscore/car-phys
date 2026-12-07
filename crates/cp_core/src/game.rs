//! Drift score, verdict, lap/sector timing, telemetry, ghost paths and A/B stats.

/// Drift score: grows while |β| > 10° above 20 km/h (× angle × speed); resets on a spin or after
/// more than 1 s off-track / against a wall.
#[derive(Clone, Copy, Debug, Default)]
pub struct DriftScore {
    pub score: f64,
    pub bad_time: f64,
    pub drifting: bool,
}

pub const DRIFT_MIN_BETA_DEG: f64 = 10.0;
pub const DRIFT_MIN_KMH: f64 = 20.0;

impl DriftScore {
    pub fn update(&mut self, dt: f64, beta_deg: f64, kmh: f64, bad: bool, spin: bool) {
        self.bad_time = if bad { self.bad_time + dt } else { 0.0 };
        if spin || self.bad_time > 1.0 {
            self.score = 0.0;
            self.drifting = false;
            return;
        }
        self.drifting = beta_deg.abs() > DRIFT_MIN_BETA_DEG && kmh > DRIFT_MIN_KMH;
        if self.drifting {
            self.score += dt * beta_deg.abs() * kmh / 10.0;
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Verdict {
    Grip,
    Drift,
    Spin,
    Understeer,
    Oversteer,
}

impl Verdict {
    pub fn key(self) -> &'static str {
        match self {
            Verdict::Grip => "grip",
            Verdict::Drift => "drift",
            Verdict::Spin => "spin",
            Verdict::Understeer => "understeer",
            Verdict::Oversteer => "oversteer",
        }
    }
}

/// Classify handling from body slip β, front/rear slip angles (all degrees), yaw rate (rad/s),
/// speed (m/s), road-wheel steer (rad) and wheelbase (m).
pub fn classify(beta: f64, af: f64, ar: f64, r: f64, v: f64, steer: f64, wheelbase: f64) -> Verdict {
    if v < 3.0 {
        return Verdict::Grip;
    }
    if beta.abs() > 60.0 || (r.abs() > 2.2 && beta.abs() > 35.0) {
        return Verdict::Spin;
    }
    if beta.abs() > 12.0 {
        return Verdict::Drift;
    }
    // Neutral-steer yaw rate for this steer angle; the actual rate shows under/oversteer too.
    let r_kin = v * steer / wheelbase.max(1.0);
    let ratio = if r_kin.abs() > 0.05 { r / r_kin } else { 1.0 };
    let (af, ar) = (af.abs(), ar.abs());
    if af - ar > 3.0 && af > 5.0 || ratio < 0.6 && af > 4.0 {
        return Verdict::Understeer;
    }
    if ar - af > 2.5 && ar > 4.0 || ratio > 1.5 && ar > 3.0 {
        return Verdict::Oversteer;
    }
    Verdict::Grip
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Lap {
    pub time: f64,
    pub sectors: [f64; 3],
}

/// Start/finish line at s = 0, sector lines at 1/3 and 2/3 of the length. A lap counts only if
/// both sector lines were crossed in order.
#[derive(Clone, Debug, Default)]
pub struct LapTimer {
    /// Time the current lap started (None until the first start-line crossing).
    pub start: Option<f64>,
    /// Next line expected: 1, 2 = sectors, 0 = finish.
    pub next: usize,
    pub splits: [f64; 3],
    pub last: Option<Lap>,
    pub best: Option<Lap>,
    pub count: usize,
}

impl LapTimer {
    /// Feed progress from `s0` to `s1` at time `t`; returns a completed lap.
    pub fn update(&mut self, t: f64, s0: f64, s1: f64, length: f64) -> Option<Lap> {
        let mut ds = s1 - s0;
        if ds > length / 2.0 {
            ds -= length;
        } else if ds < -length / 2.0 {
            ds += length;
        }
        if ds <= 0.0 || ds > 30.0 {
            return None;
        }
        let crossed = |line: f64| {
            let a = (line - s0).rem_euclid(length);
            a > 0.0 && a <= ds
        };
        let mut done = None;
        for line in 0..3 {
            if !crossed(line as f64 * length / 3.0) {
                continue;
            }
            match (line, self.start) {
                (0, Some(st)) if self.next == 0 => {
                    let time = t - st;
                    self.splits[2] = time - self.splits[0] - self.splits[1];
                    let lap = Lap { time, sectors: self.splits };
                    self.last = Some(lap);
                    if self.best.is_none_or(|b| time < b.time) {
                        self.best = Some(lap);
                    }
                    self.count += 1;
                    done = Some(lap);
                    self.start = Some(t);
                    self.next = 1;
                }
                (0, _) => {
                    self.start = Some(t);
                    self.next = 1;
                }
                (1, Some(st)) if self.next == 1 => {
                    self.splits[0] = t - st;
                    self.next = 2;
                }
                (2, Some(st)) if self.next == 2 => {
                    self.splits[1] = t - st - self.splits[0];
                    self.next = 0;
                }
                _ => {}
            }
        }
        done
    }

    pub fn current(&self, t: f64) -> Option<f64> {
        self.start.map(|s| t - s)
    }

    /// Forget the lap in progress (reset / teleport).
    pub fn abort(&mut self) {
        self.start = None;
        self.next = 1;
    }
}

/// One telemetry / ghost sample.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Sample {
    /// Lap time (s) for lap buffers, sim time for the rolling buffer.
    pub t: f64,
    pub x: f64,
    pub y: f64,
    pub yaw: f64,
    pub kmh: f64,
    pub beta: f64,
    pub r: f64,
    pub af: f64,
    pub ar: f64,
    pub gx: f64,
    pub gy: f64,
    pub throttle: f64,
    pub brake: f64,
    pub steer: f64,
}

/// Interpolated pose (x, y, yaw) at lap time `t` along a recorded lap; None outside it.
pub fn ghost_at(path: &[Sample], t: f64) -> Option<(f64, f64, f64)> {
    let first = path.first()?;
    let last = path.last()?;
    if t < first.t || t > last.t {
        return None;
    }
    let i = path.partition_point(|s| s.t <= t).clamp(1, path.len().max(2) - 1);
    if path.len() == 1 {
        return Some((first.x, first.y, first.yaw));
    }
    let (a, b) = (&path[i - 1], &path[i]);
    let k = if b.t > a.t { (t - a.t) / (b.t - a.t) } else { 0.0 };
    let mut dy = b.yaw - a.yaw;
    dy -= (dy / std::f64::consts::TAU).round() * std::f64::consts::TAU;
    Some((a.x + (b.x - a.x) * k, a.y + (b.y - a.y) * k, a.yaw + dy * k))
}

pub const CSV_HEADER: &str = "t_s,x_m,y_m,yaw_deg,speed_kmh,beta_deg,yaw_rate_dps,alpha_front_deg,alpha_rear_deg,long_g,lat_g,throttle,brake,steer";

pub fn csv(path: &[Sample]) -> String {
    let mut out = String::from(CSV_HEADER);
    out.push('\n');
    for s in path {
        out.push_str(&format!(
            "{:.3},{:.2},{:.2},{:.1},{:.1},{:.2},{:.2},{:.2},{:.2},{:.3},{:.3},{:.2},{:.2},{:.2}\n",
            s.t,
            s.x,
            s.y,
            s.yaw.to_degrees(),
            s.kmh,
            s.beta,
            s.r.to_degrees(),
            s.af,
            s.ar,
            s.gx,
            s.gy,
            s.throttle,
            s.brake,
            s.steer
        ));
    }
    out
}

/// Session stats for one setup (current, or pinned A).
#[derive(Clone, Debug, Default)]
pub struct Stats {
    pub best: Option<Lap>,
    pub max_beta: f64,
    pub max_score: f64,
    pub top_kmh: f64,
    pub max_lat_g: f64,
    /// Samples of the best lap (ghost).
    pub best_path: Vec<Sample>,
}

/// One comparison row: values for A and current, and whether larger is better.
pub struct Row {
    pub key: &'static str,
    pub ko: &'static str,
    pub en: &'static str,
    pub a: Option<f64>,
    pub b: Option<f64>,
    pub higher_better: bool,
    pub unit: &'static str,
}

impl Row {
    /// +1 current better, −1 worse, 0 same/unknown.
    pub fn delta_sign(&self) -> i32 {
        match (self.a, self.b) {
            (Some(a), Some(b)) if (a - b).abs() > 1e-9 => {
                if (b > a) == self.higher_better { 1 } else { -1 }
            }
            _ => 0,
        }
    }
}

pub fn compare(a: &Stats, b: &Stats) -> Vec<Row> {
    let lap = |s: &Stats| s.best.map(|l| l.time);
    let sec = |s: &Stats, i: usize| s.best.map(|l| l.sectors[i]);
    let some = |v: f64| Some(v);
    let row = |key, ko, en, a, b, higher_better, unit| Row { key, ko, en, a, b, higher_better, unit };
    vec![
        row("best", "베스트 랩", "Best lap", lap(a), lap(b), false, "s"),
        row("s1", "섹터 1", "Sector 1", sec(a, 0), sec(b, 0), false, "s"),
        row("s2", "섹터 2", "Sector 2", sec(a, 1), sec(b, 1), false, "s"),
        row("s3", "섹터 3", "Sector 3", sec(a, 2), sec(b, 2), false, "s"),
        row("beta", "최대 드리프트 각", "Max drift angle", some(a.max_beta), some(b.max_beta), true, "°"),
        row("score", "최고 드리프트 점수", "Max drift score", some(a.max_score), some(b.max_score), true, ""),
        row("top", "최고 속도", "Top speed", some(a.top_kmh), some(b.top_kmh), true, "km/h"),
        row("latg", "최대 횡가속도", "Max lateral g", some(a.max_lat_g), some(b.max_lat_g), true, "g"),
    ]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn drift_score_thresholds() {
        let mut d = DriftScore::default();
        d.update(1.0, 9.0, 80.0, false, false);
        assert_eq!(d.score, 0.0, "angle too small");
        d.update(1.0, 30.0, 15.0, false, false);
        assert_eq!(d.score, 0.0, "too slow");
        d.update(1.0, -30.0, 60.0, false, false);
        assert!((d.score - 180.0).abs() < 1e-9 && d.drifting);
        let s = d.score;
        // Bigger angle and speed score faster.
        d.update(1.0, 40.0, 80.0, false, false);
        assert!(d.score - s > 180.0);
        // Off-track for under 1 s keeps it, over 1 s resets.
        d.update(0.6, 30.0, 60.0, true, false);
        assert!(d.score > 0.0);
        d.update(0.6, 30.0, 60.0, true, false);
        assert_eq!(d.score, 0.0);
        d.update(1.0, 30.0, 60.0, false, false);
        d.update(0.01, 30.0, 60.0, false, true);
        assert_eq!(d.score, 0.0, "spin resets");
    }

    #[test]
    fn verdict_boundaries() {
        use Verdict::*;
        assert_eq!(classify(50.0, 30.0, 30.0, 3.0, 2.0, 0.0, 2.5), Grip, "too slow to judge");
        assert_eq!(classify(65.0, 5.0, 40.0, 1.0, 15.0, 0.0, 2.5), Spin);
        assert_eq!(classify(40.0, 5.0, 40.0, 2.5, 15.0, 0.0, 2.5), Spin);
        assert_eq!(classify(25.0, 5.0, 25.0, 1.0, 15.0, -0.2, 2.5), Drift);
        assert_eq!(classify(11.0, 2.0, 9.0, 0.6, 15.0, 0.1, 2.5), Oversteer);
        assert_eq!(classify(2.0, 8.0, 3.0, 0.5, 15.0, 0.1, 2.5), Understeer);
        // Yaw rate far below the kinematic rate with the front past grip → understeer.
        assert_eq!(classify(1.0, 4.5, 3.0, 0.2, 20.0, 0.15, 2.5), Understeer);
        assert_eq!(classify(1.0, 2.0, 1.5, 0.6, 15.0, 0.1, 2.5), Grip);
    }

    #[test]
    fn lap_and_sector_crossing() {
        let len = 900.0;
        let mut lt = LapTimer::default();
        let mut t = 0.0;
        let mut s: f64 = 880.0;
        let mut laps = vec![];
        // Two laps at 30 m/s, stepping 1/60 s.
        while t < 2.0 * len / 30.0 + 2.0 {
            let s1 = (s + 0.5).rem_euclid(len);
            t += 1.0 / 60.0;
            if let Some(l) = lt.update(t, s, s1, len) {
                laps.push(l);
            }
            s = s1;
        }
        assert_eq!(laps.len(), 2, "first crossing only starts timing");
        let l = laps[1];
        assert!((l.time - 30.0).abs() < 0.05, "{l:?}");
        for sec in l.sectors {
            assert!((sec - 10.0).abs() < 0.05, "{l:?}");
        }
        assert_eq!(lt.best, Some(l));
        // Driving backwards over the line does not count; skipping sectors (teleport) neither.
        let mut lt = LapTimer::default();
        lt.update(0.0, 899.0, 1.0, len);
        assert!(lt.update(1.0, 1.0, 899.0, len).is_none());
        lt.update(2.0, 899.0, 1.0, len);
        lt.update(3.0, 898.0, 2.0, len);
        assert!(lt.update(4.0, 899.5, 0.5, len).is_none(), "no sectors in between");
    }

    #[test]
    fn ghost_sampling_interpolates_and_wraps_yaw() {
        let p: Vec<Sample> = (0..5)
            .map(|i| Sample { t: i as f64, x: i as f64 * 10.0, yaw: if i < 3 { 3.1 } else { -3.1 }, ..Sample::default() })
            .collect();
        assert!(ghost_at(&p, -0.1).is_none() && ghost_at(&p, 4.1).is_none());
        assert!(ghost_at(&[], 1.0).is_none());
        let (x, _, _) = ghost_at(&p, 1.5).unwrap();
        assert!((x - 15.0).abs() < 1e-9);
        let (_, _, yaw) = ghost_at(&p, 2.5).unwrap();
        assert!(yaw.abs() > 3.1, "short way round the ±π seam: {yaw}");
        assert_eq!(ghost_at(&p, 4.0).unwrap().0, 40.0);
        let c = csv(&p);
        assert_eq!(c.lines().count(), 6);
        assert!(c.starts_with(CSV_HEADER));
    }

    #[test]
    fn compare_rows_signs() {
        let a = Stats { best: Some(Lap { time: 60.0, sectors: [20.0; 3] }), top_kmh: 150.0, ..Stats::default() };
        let b = Stats { best: Some(Lap { time: 59.0, sectors: [21.0, 19.0, 19.0] }), top_kmh: 140.0, ..Stats::default() };
        let rows = compare(&a, &b);
        let sign = |k: &str| rows.iter().find(|r| r.key == k).unwrap().delta_sign();
        assert_eq!(sign("best"), 1);
        assert_eq!(sign("s1"), -1);
        assert_eq!(sign("top"), -1);
        assert_eq!(sign("beta"), 0);
    }
}
