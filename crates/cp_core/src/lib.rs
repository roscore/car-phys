//! car-phys core: simplified vehicle dynamics (four-wheel planar model + simplified Pacejka tyres),
//! track, drift scoring, handling verdict, lap timing, telemetry and ghost replay. No web deps.
pub mod car;
pub mod game;
pub mod setup;
pub mod track;
pub mod tyre;

pub use car::{Car, Input, DT, G};
pub use game::*;
pub use setup::{Setup, PARAMS, PRESETS};
pub use track::Track;

use std::collections::VecDeque;

/// Telemetry sample rate (Hz) and rolling window (s).
pub const SAMPLE_HZ: f64 = 30.0;
pub const WINDOW_S: f64 = 10.0;
/// Longest headless drive the probe accepts (s).
pub const MAX_DRIVE_S: f64 = 120.0;

pub struct Sim {
    pub setup: Setup,
    pub track: Track,
    pub car: Car,
    hint: Option<usize>,
    pub t: f64,
    acc: f64,
    pub input: Input,
    pub progress: f64,
    pub lap: LapTimer,
    pub drift: DriftScore,
    pub stats: Stats,
    pub pinned: Option<(Setup, Stats)>,
    lap_buf: Vec<Sample>,
    pub last_lap: Vec<Sample>,
    pub tele: VecDeque<Sample>,
    next_sample: f64,
    /// Filtered front / rear slip angles (deg) for the verdict.
    pub af: f64,
    pub ar: f64,
    pub verdict: Verdict,
    cand: Verdict,
    cand_time: f64,
}

impl Sim {
    pub fn new(setup: Setup) -> Sim {
        let track = Track::new();
        let (p, yaw) = track.start();
        let mut s = Sim {
            setup: setup.sanitized(),
            car: Car::new(p, yaw),
            track,
            hint: None,
            t: 0.0,
            acc: 0.0,
            input: Input::default(),
            progress: 0.0,
            lap: LapTimer::default(),
            drift: DriftScore::default(),
            stats: Stats::default(),
            pinned: None,
            lap_buf: vec![],
            last_lap: vec![],
            tele: VecDeque::new(),
            next_sample: 0.0,
            af: 0.0,
            ar: 0.0,
            verdict: Verdict::Grip,
            cand: Verdict::Grip,
            cand_time: 0.0,
        };
        s.reset();
        s
    }

    /// Car back to the start line, lap in progress dropped.
    pub fn reset(&mut self) {
        let (p, yaw) = self.track.start();
        self.car = Car::new(p, yaw);
        self.hint = Some(self.track.project(p, None).idx);
        self.progress = self.track.project(p, self.hint).s;
        self.lap.abort();
        self.lap_buf.clear();
        self.drift = DriftScore::default();
    }

    /// New setup: current stats and laps start over so A/B comparisons stay fair.
    pub fn set_setup(&mut self, s: Setup) {
        let s = s.sanitized();
        if s == self.setup {
            return;
        }
        self.setup = s;
        self.stats = Stats::default();
        self.lap = LapTimer::default();
        self.lap_buf.clear();
        self.drift.score = 0.0;
    }

    pub fn pin(&mut self) {
        self.pinned = Some((self.setup, self.stats.clone()));
    }

    /// Advance real time `dt` with a fixed-step accumulator. Returns steps taken.
    pub fn advance(&mut self, dt: f64, inp: Input) -> usize {
        let dt = if dt.is_finite() { dt.clamp(0.0, 0.1) } else { 0.0 };
        self.acc += dt;
        let mut n = 0;
        while self.acc >= DT {
            self.step(inp);
            self.acc -= DT;
            n += 1;
        }
        n
    }

    /// Drive headlessly at the fixed step for `seconds` (capped at MAX_DRIVE_S).
    pub fn drive(&mut self, inp: Input, seconds: f64) {
        let secs = if seconds.is_finite() { seconds.clamp(0.0, MAX_DRIVE_S) } else { 0.0 };
        for _ in 0..(secs / DT).round() as usize {
            self.step(inp);
        }
    }

    pub fn kmh(&self) -> f64 {
        self.car.speed() * 3.6
    }

    pub fn beta_deg(&self) -> f64 {
        self.car.beta().to_degrees()
    }

    pub fn step(&mut self, inp: Input) {
        self.input = inp.sanitized();
        self.car.step(&self.setup, &self.input, &self.track, &mut self.hint);
        self.t += DT;
        let c = &self.car;
        let k = 1.0 - (-DT / 0.15f64).exp();
        let deg = |a: f64, b: f64| (0.5 * (a + b)).to_degrees();
        self.af += (deg(c.w[0].alpha, c.w[1].alpha) - self.af) * k;
        self.ar += (deg(c.w[2].alpha, c.w[3].alpha) - self.ar) * k;
        let beta = self.beta_deg();
        let kmh = self.kmh();
        let raw = classify(beta, self.af, self.ar, c.r, c.speed(), c.steer, self.setup.0[setup::WHEELBASE]);
        if raw == self.cand {
            self.cand_time += DT;
        } else {
            self.cand = raw;
            self.cand_time = 0.0;
        }
        if self.cand_time > 0.25 || raw == Verdict::Spin {
            self.verdict = raw;
        }
        let bad = c.wall || !c.ground.on_track();
        self.drift.update(DT, beta, kmh, bad, raw == Verdict::Spin);

        let st = &mut self.stats;
        if self.drift.drifting {
            st.max_beta = st.max_beta.max(beta.abs());
        }
        st.max_score = st.max_score.max(self.drift.score);
        st.top_kmh = st.top_kmh.max(kmh);
        if c.speed() > 3.0 {
            st.max_lat_g = st.max_lat_g.max(c.ay.abs() / G);
        }

        let s1 = self.track.project([c.x, c.y], self.hint).s;
        let started = self.lap.start;
        let done = self.lap.update(self.t, self.progress, s1, self.track.length);
        self.progress = s1;
        if done.is_none() && self.lap.start != started {
            // Lap restarted without completing: keep lap-time samples monotonic.
            self.lap_buf.clear();
        }
        if let Some(lap) = done {
            self.last_lap = std::mem::take(&mut self.lap_buf);
            if st.best.is_none_or(|b| lap.time < b.time) {
                st.best = Some(lap);
                st.best_path = self.last_lap.clone();
            }
        }

        if self.t >= self.next_sample {
            self.next_sample = self.t + 1.0 / SAMPLE_HZ;
            let mut smp = Sample {
                t: self.t,
                x: c.x,
                y: c.y,
                yaw: c.yaw,
                kmh,
                beta,
                r: c.r,
                af: self.af,
                ar: self.ar,
                gx: c.ax / G,
                gy: c.ay / G,
                throttle: self.input.throttle,
                brake: self.input.brake,
                steer: self.input.steer,
            };
            self.tele.push_back(smp);
            while self.tele.len() > (WINDOW_S * SAMPLE_HZ) as usize {
                self.tele.pop_front();
            }
            if let Some(lt) = self.lap.current(self.t) {
                smp.t = lt;
                self.lap_buf.push(smp);
            }
        }
    }

    /// Ghost pose of pinned setup A's best lap at the current lap time.
    pub fn ghost(&self) -> Option<(f64, f64, f64)> {
        let (_, a) = self.pinned.as_ref()?;
        ghost_at(&a.best_path, self.lap.current(self.t)?)
    }

    pub fn state_json(&self) -> String {
        let o = |v: Option<f64>| v.map_or("null".to_string(), |x| format!("{x:.3}"));
        let c = &self.car;
        format!(
            "{{\"speed\":{:.2},\"beta\":{:.2},\"speed_kmh\":{:.2},\"beta_deg\":{:.2},\"yaw_rate\":{:.3},\"verdict\":\"{}\",\"score\":{:.1},\"vx\":{:.2},\"gear\":{},\"rpm\":{:.0},\"x\":{:.2},\"y\":{:.2},\"yaw_deg\":{:.1},\"on_track\":{},\"finite\":{},\"lap\":{{\"current\":{},\"last\":{},\"best\":{},\"count\":{}}}}}",
            self.kmh(),
            self.beta_deg(),
            self.kmh(),
            self.beta_deg(),
            c.r,
            self.verdict.key(),
            self.drift.score,
            c.vx,
            if c.reversing { 0 } else { c.gear + 1 },
            c.rpm,
            c.x,
            c.y,
            c.yaw.to_degrees(),
            c.ground.on_track(),
            [c.x, c.y, c.vx, c.vy, c.r].iter().all(|v| v.is_finite()),
            o(self.lap.current(self.t)),
            o(self.lap.last.map(|l| l.time)),
            o(self.lap.best.map(|l| l.time)),
            self.lap.count
        )
    }
}

/// Plain reason and one setup fix for a verdict: (reason ko, reason en, fix ko, fix en).
pub fn advice(v: Verdict, s: &Setup) -> [&'static str; 4] {
    use setup::*;
    let locked = s.choice(LSD) != OPEN && s.0[LSD_LOCK] > 50.0;
    match v {
        Verdict::Grip => [
            "네 바퀴 모두 접지 한계 안에 있어요",
            "All four tyres are within their grip limit",
            "더 미끄러지려면 사이드브레이크를 쓰거나 뒤 안티롤바를 단단하게 해 보세요",
            "To slide more, use the handbrake or stiffen the rear anti-roll bar",
        ],
        Verdict::Drift => [
            "뒷바퀴가 미끄러지며 각도를 유지하고 있어요",
            "The rear tyres are sliding and holding the angle",
            if locked {
                "각도가 너무 커지면 출력을 낮추거나 뒤 타이어 μ를 높여 보세요"
            } else {
                "각도 유지가 어렵다면 LSD 잠김을 높여 보세요"
            },
            if locked {
                "If the angle runs away, lower power or raise rear tyre μ"
            } else {
                "If the angle is hard to hold, raise LSD lock"
            },
        ],
        Verdict::Spin => [
            "차체가 진행 방향에서 크게 돌아갔어요",
            "The body has rotated far away from the direction of travel",
            "출력을 낮추거나 뒤 스프링·안티롤바를 부드럽게 해 보세요",
            "Lower power or soften the rear spring / anti-roll bar",
        ],
        Verdict::Understeer => [
            "앞바퀴가 먼저 미끄러져요",
            "The front tyres slide first",
            if locked {
                "LSD 잠김을 낮추거나 앞 안티롤바를 부드럽게 해 보세요"
            } else {
                "앞 스프링·안티롤바를 부드럽게 하거나 브레이크 배분을 뒤로 옮겨 보세요"
            },
            if locked {
                "Lower LSD lock or soften the front anti-roll bar"
            } else {
                "Soften the front spring / anti-roll bar or move brake bias rearwards"
            },
        ],
        Verdict::Oversteer => [
            "뒷바퀴가 먼저 미끄러져요",
            "The rear tyres slide first",
            "뒤 안티롤바를 부드럽게 하거나 LSD 잠김을 낮춰 보세요",
            "Soften the rear anti-roll bar or lower LSD lock",
        ],
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use setup::*;

    /// Run on the open pad, pinned in place (the model is translation invariant there), and
    /// return the largest |β| seen (deg).
    fn run(sim: &mut Sim, inp: Input, secs: f64) -> f64 {
        let mut max_b: f64 = 0.0;
        for _ in 0..(secs / DT) as usize {
            sim.car.x = 0.0;
            sim.car.y = -105.0;
            sim.step(inp);
            max_b = max_b.max(sim.beta_deg().abs());
        }
        max_b
    }

    fn on_pad(preset: usize, kmh: f64) -> Sim {
        let mut sim = Sim::new(PRESETS[preset].setup);
        sim.car = Car::new([0.0, -105.0], 0.0);
        sim.car.vx = kmh / 3.6;
        for w in &mut sim.car.w {
            w.omega = sim.car.vx / car::WHEEL_R;
        }
        sim
    }

    #[test]
    fn standstill_stays_put() {
        let mut sim = Sim::new(Setup::default());
        let (x, y) = (sim.car.x, sim.car.y);
        sim.drive(Input::default(), 5.0);
        assert!(sim.car.speed() < 1e-6 && (sim.car.x - x).abs() < 1e-6 && (sim.car.y - y).abs() < 1e-6);
        assert_eq!(sim.verdict, Verdict::Grip);
    }

    #[test]
    fn straight_line_top_speed_and_straight() {
        let mut sim = on_pad(2, 0.0);
        run(&mut sim, Input { throttle: 1.0, ..Input::default() }, 45.0);
        let kmh = sim.kmh();
        assert!(kmh > 180.0 && kmh < 320.0, "top speed {kmh}");
        assert!(sim.car.yaw.abs() < 1e-3 && sim.car.vy.abs() < 1e-3, "drifted off straight");
        // Braking from there stops the car.
        // Braking from there stops the car (holding brake afterwards would start reversing).
        let mut min_kmh = f64::MAX;
        for _ in 0..(15.0 / DT) as usize {
            run(&mut sim, Input { brake: 1.0, ..Input::default() }, DT);
            min_kmh = min_kmh.min(sim.kmh());
        }
        assert!(min_kmh < 1.0, "{min_kmh}");
    }

    #[test]
    fn steering_left_turns_left() {
        let mut sim = on_pad(2, 40.0);
        run(&mut sim, Input { throttle: 0.2, steer: 0.3, ..Input::default() }, 1.0);
        assert!(sim.car.r > 0.1 && sim.car.yaw > 0.05, "{}", sim.car.r);
    }

    #[test]
    fn ff_understeers_fr_locked_oversteers() {
        let mut ff = on_pad(1, 60.0);
        run(&mut ff, Input { throttle: 0.7, steer: 0.45, ..Input::default() }, 6.0);
        assert!(ff.af.abs() > ff.ar.abs() + 1.0, "FF front {} rear {}", ff.af, ff.ar);
        let mut fr = on_pad(3, 60.0);
        let b = run(&mut fr, Input { throttle: 0.7, steer: 0.45, ..Input::default() }, 6.0);
        assert!(fr.ar.abs() > fr.af.abs() || b > 20.0, "FR front {} rear {} beta {b}", fr.af, fr.ar);
    }

    #[test]
    fn handbrake_turn_slides() {
        let mut sim = on_pad(2, 60.0);
        let b = run(&mut sim, Input { steer: 0.6, handbrake: 1.0, ..Input::default() }, 1.2);
        assert!(b > 20.0, "max beta {b}");
    }

    /// Drift machine on the pad: accelerate to ~45 km/h, handbrake kick to the left, then a simple
    /// driver: counter-steer on β error with yaw damping, throttle mostly flat out (lifting a bit
    /// when the angle grows). Returns (|β| samples, km/h samples) for the last 6 s of a 7 s slide.
    fn scripted_drift(full_throttle: bool) -> (Vec<f64>, Vec<f64>) {
        let mut sim = on_pad(3, 0.0);
        let (target, mut kick, mut t) = (25.0, None, 0.0);
        let (mut betas, mut speeds) = (vec![], vec![]);
        while t < 20.0 {
            let (b, r) = (sim.beta_deg(), sim.car.r);
            let inp = match kick {
                None if sim.kmh() < 45.0 => Input { throttle: 1.0, ..Input::default() },
                None => {
                    kick = Some(t);
                    continue;
                }
                Some(k) if t - k < 0.3 => Input { steer: 1.0, handbrake: 1.0, ..Input::default() },
                Some(k) if t - k > 7.3 => break,
                Some(k) => {
                    if t - k > 1.3 {
                        betas.push(b.abs());
                        speeds.push(sim.kmh());
                    }
                    let throttle = if full_throttle { 1.0 } else { (1.0 - 0.04 * (-b - target)).clamp(0.2, 1.0) };
                    Input { steer: (0.06 * (b + target) - 1.0 * (r - 0.6)).clamp(-1.0, 1.0), throttle, ..Input::default() }
                }
            };
            run(&mut sim, inp, DT);
            t += DT;
        }
        assert!(sim.drift.score > 300.0, "score {}", sim.drift.score);
        (betas, speeds)
    }

    #[test]
    fn drift_machine_holds_a_power_over_drift() {
        for full in [false, true] {
            let (b, v) = scripted_drift(full);
            let n = b.len() as f64;
            assert!(n * DT > 5.9, "slide too short: {n}");
            let mean_b = b.iter().sum::<f64>() / n;
            let mean_v = v.iter().sum::<f64>() / n;
            assert!(b.iter().all(|b| *b > 15.0 && *b < 70.0), "full {full}: |β| left 15–70° (min {:.1})", b.iter().cloned().fold(f64::MAX, f64::min));
            assert!(mean_v > 35.0, "full {full}: mean speed {mean_v:.1} km/h");
            assert!(mean_b > 20.0 && mean_b < 45.0, "full {full}: mean |β| {mean_b:.1}");
        }
    }

    #[test]
    fn gearbox_shifts_and_rev_limits() {
        let mut sim = on_pad(2, 0.0);
        let mut gears = vec![];
        for _ in 0..(20.0 / DT) as usize {
            run(&mut sim, Input { throttle: 1.0, ..Input::default() }, DT);
            if gears.last() != Some(&sim.car.gear) {
                gears.push(sim.car.gear);
            }
            assert!(sim.car.rpm <= car::REDLINE + 200.0);
        }
        assert_eq!(gears, vec![0, 1, 2, 3, 4], "upshifts in order, no hunting");
        // Engine torque curve: peak power at PEAK_RPM equals the rated power.
        let p = 200e3;
        let w = car::PEAK_RPM / 60.0 * std::f64::consts::TAU;
        assert!((car::engine_torque(p, car::PEAK_RPM) * w - p).abs() < 1.0);
        assert!(car::engine_torque(p, car::REDLINE) * car::REDLINE < car::engine_torque(p, car::PEAK_RPM) * car::PEAK_RPM);
    }

    #[test]
    fn pulls_away_after_a_handbrake_spin() {
        // Reported "stall": drive:0.8,-0.3,0,0,3 after a handbrake turn read ~2 km/h. The turn had
        // spun the car ~180° and left it rolling backwards; the throttle first cancels that, so
        // speed passes ~0 near 3 s. It must keep going forwards afterwards, not stay stuck.
        let mut sim = Sim::new(Setup::default());
        sim.drive(Input { throttle: 1.0, ..Input::default() }, 4.0);
        sim.drive(Input { steer: -1.0, handbrake: 1.0, ..Input::default() }, 1.0);
        let mut min_vx = f64::MAX;
        for _ in 0..(3.0 / DT).round() as usize {
            sim.step(Input { throttle: 0.8, steer: -0.3, ..Input::default() });
            min_vx = min_vx.min(sim.car.vx);
        }
        assert!(min_vx < -3.0, "spun round and rolled backwards: min vx {min_vx}");
        assert!(sim.car.vx > -0.5, "throttle has cancelled the backwards slide: vx {}", sim.car.vx);
        sim.drive(Input { throttle: 0.8, steer: -0.3, ..Input::default() }, 2.0);
        assert!(sim.car.vx > 5.0, "pulling away forwards: {:.1} km/h", sim.kmh());
        // Nearly stopped after a handbrake turn, straight throttle pulls away briskly in 1st.
        for p in [2, 3] {
            let mut sim = Sim::new(PRESETS[p].setup);
            sim.drive(Input { throttle: 1.0, ..Input::default() }, 2.0);
            sim.drive(Input { steer: 1.0, handbrake: 1.0, ..Input::default() }, 3.0);
            assert!(sim.kmh() < 8.0, "preset {p}: {:.1}", sim.kmh());
            sim.drive(Input { throttle: 0.8, ..Input::default() }, 3.0);
            assert!(sim.kmh() > 25.0 && sim.car.gear == 0, "preset {p}: {:.1} km/h gear {}", sim.kmh(), sim.car.gear + 1);
        }
    }

    #[test]
    fn lap_restart_keeps_samples_monotonic() {
        let mut sim = Sim::new(Setup::default());
        sim.drive(Input { throttle: 0.4, ..Input::default() }, 6.0);
        assert!(sim.lap.start.is_some() && !sim.lap_buf.is_empty());
        // Teleport back before the line and cross it again without the sectors: lap restarts.
        let (p, yaw) = sim.track.start();
        (sim.car.x, sim.car.y, sim.car.yaw) = (p[0], p[1], yaw);
        sim.progress = sim.track.project(p, None).s;
        sim.drive(Input { throttle: 0.4, ..Input::default() }, 6.0);
        assert!(sim.lap_buf.windows(2).all(|w| w[0].t < w[1].t), "non-monotonic lap samples");
        assert!(sim.lap_buf.first().is_some_and(|s| s.t < 0.1));
    }

    #[test]
    fn extreme_inputs_stay_finite() {
        for raw in [
            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            [9.0, 1e9, 1e9, 1e12, 1e3, 1e3, 1e3, 1e3, 1e3, 9.0, 1e9, 1e9, 1e9, 1e9, 9.0, 1e9, 1e9, 1e9, 9.0],
            [f64::NAN; NP],
        ] {
            let mut sim = Sim::new(Setup::default());
            sim.setup = Setup(raw);
            sim.setup.0[MU] = 0.0;
            for inp in [
                Input { throttle: 1.0, steer: 1.0, ..Input::default() },
                Input { brake: 1.0, handbrake: 1.0, steer: -1.0, ..Input::default() },
                Input { throttle: f64::NAN, steer: f64::INFINITY, brake: -5.0, handbrake: 7.0 },
            ] {
                sim.drive(inp, 3.0);
                sim.advance(f64::NAN, inp);
                sim.advance(1e9, inp);
            }
            assert!(sim.state_json().contains("\"finite\":true"), "{}", sim.state_json());
        }
        // Full power into the wall: no tunnelling through the soft barrier.
        let mut sim = on_pad(3, 250.0);
        sim.car.yaw = -std::f64::consts::FRAC_PI_2;
        sim.drive(Input { throttle: 1.0, ..Input::default() }, 4.0);
        assert!(sim.car.y > track::ARENA[2] && sim.car.speed().is_finite());
    }

    #[test]
    fn sim_records_and_reports() {
        let mut sim = Sim::new(Setup::default());
        sim.drive(Input { throttle: 0.5, ..Input::default() }, 12.0);
        assert!(sim.lap.start.is_some(), "crossed the start line");
        assert_eq!(sim.tele.len(), (WINDOW_S * SAMPLE_HZ) as usize);
        let j = sim.state_json();
        for k in ["\"speed\"", "\"beta\"", "\"gear\"", "\"rpm\"", "speed_kmh", "beta_deg", "verdict", "score", "lap", "best"] {
            assert!(j.contains(k), "{j}");
        }
        let n = sim.advance(1.0 / 60.0, Input::default()) + sim.advance(1.0 / 60.0, Input::default());
        assert!((7..=8).contains(&n), "{n}");
        sim.pin();
        assert!(sim.ghost().is_none(), "no lap recorded for A yet");
        for v in [Verdict::Grip, Verdict::Drift, Verdict::Spin, Verdict::Understeer, Verdict::Oversteer] {
            assert!(advice(v, &sim.setup).iter().all(|s| !s.is_empty()));
        }
    }
}
