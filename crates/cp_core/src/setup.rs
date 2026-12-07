//! Car setup as a flat parameter array, described by one table used for sanitising and the UI.

/// One tunable parameter. `options` non-empty = a choice (value is the option index).
pub struct Param {
    pub key: &'static str,
    pub ko: &'static str,
    pub en: &'static str,
    pub min: f64,
    pub max: f64,
    pub step: f64,
    pub unit: &'static str,
    pub options: &'static [(&'static str, &'static str)],
}

const fn num(key: &'static str, ko: &'static str, en: &'static str, min: f64, max: f64, step: f64, unit: &'static str) -> Param {
    Param { key, ko, en, min, max, step, unit, options: &[] }
}
const fn pick(key: &'static str, ko: &'static str, en: &'static str, options: &'static [(&'static str, &'static str)]) -> Param {
    Param { key, ko, en, min: 0.0, max: (options.len() - 1) as f64, step: 1.0, unit: "", options }
}

pub const DRIVE: usize = 0;
pub const AWD_FRONT: usize = 1;
pub const POWER: usize = 2;
pub const MASS: usize = 3;
pub const WEIGHT_FRONT: usize = 4;
pub const CG_H: usize = 5;
pub const WHEELBASE: usize = 6;
pub const TRACK_W: usize = 7;
pub const MU: usize = 8;
pub const TYRE: usize = 9;
pub const SPRING_F: usize = 10;
pub const SPRING_R: usize = 11;
pub const ARB_F: usize = 12;
pub const ARB_R: usize = 13;
pub const LSD: usize = 14;
pub const LSD_LOCK: usize = 15;
pub const BRAKE_F: usize = 16;
pub const MAX_STEER: usize = 17;
pub const SURFACE: usize = 18;
pub const NP: usize = 19;

pub const FF: usize = 0;
pub const FR: usize = 1;
pub const AWD: usize = 2;
pub const OPEN: usize = 0;
pub const ONE_WAY: usize = 1;
pub const TWO_WAY: usize = 2;
pub const LOCKED: usize = 3;

pub static PARAMS: [Param; NP] = [
    pick("drive", "구동 방식", "Drivetrain", &[("FF", "FF"), ("FR", "FR"), ("AWD", "AWD")]),
    num("awd_front", "AWD 앞 토크 배분", "AWD front torque", 10.0, 90.0, 1.0, "%"),
    num("power", "출력", "Power", 20.0, 600.0, 5.0, "kW"),
    num("mass", "차량 무게", "Mass", 500.0, 2500.0, 10.0, "kg"),
    num("weight_front", "앞 무게 배분", "Front weight", 35.0, 70.0, 1.0, "%"),
    num("cg_h", "무게중심 높이", "CG height", 0.30, 0.90, 0.01, "m"),
    num("wheelbase", "휠베이스", "Wheelbase", 2.0, 3.2, 0.01, "m"),
    num("track_w", "윤거", "Track width", 1.2, 1.9, 0.01, "m"),
    num("mu", "타이어 그립 μ", "Tyre grip μ", 0.0, 1.6, 0.01, ""),
    pick("tyre", "타이어 종류", "Tyre type", &[("스트리트", "Street"), ("스포츠", "Sport"), ("세미슬릭", "Semi-slick"), ("드리프트용 하드", "Drift hard")]),
    num("spring_f", "앞 스프링", "Front spring", 10.0, 200.0, 1.0, "N/mm"),
    num("spring_r", "뒤 스프링", "Rear spring", 10.0, 200.0, 1.0, "N/mm"),
    num("arb_f", "앞 안티롤바", "Front anti-roll bar", 0.0, 150.0, 1.0, "N/mm"),
    num("arb_r", "뒤 안티롤바", "Rear anti-roll bar", 0.0, 150.0, 1.0, "N/mm"),
    pick("lsd", "LSD 종류", "LSD type", &[("오픈", "Open"), ("1-way", "1-way"), ("2-way", "2-way"), ("완전 잠김", "Locked")]),
    num("lsd_lock", "LSD 잠김", "LSD lock", 0.0, 100.0, 1.0, "%"),
    num("brake_f", "브레이크 앞 배분", "Brake bias front", 40.0, 80.0, 1.0, "%"),
    num("max_steer", "최대 조향각", "Max steering angle", 20.0, 65.0, 1.0, "°"),
    pick("surface", "노면", "Surface", &[("마른 아스팔트", "Asphalt"), ("젖은 아스팔트", "Wet asphalt"), ("자갈", "Gravel"), ("눈", "Snow")]),
];

/// Surface μ multiplier for the `SURFACE` choice.
pub fn surface_mu(i: usize) -> f64 {
    [1.0, 0.72, 0.6, 0.32][i.min(3)]
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Setup(pub [f64; NP]);

pub struct Preset {
    pub ko: &'static str,
    pub en: &'static str,
    pub setup: Setup,
}

//                          drive awd  kW   kg    wf  cg   L     t    μ    tyre sf  sr  af  ar  lsd lock bias steer surf
pub static PRESETS: [Preset; 5] = [
    Preset { ko: "경차 FF", en: "Kei car FF", setup: Setup([0.0, 50.0, 47.0, 850.0, 62.0, 0.55, 2.40, 1.30, 0.95, 0.0, 25.0, 22.0, 15.0, 5.0, 0.0, 0.0, 68.0, 38.0, 0.0]) },
    Preset { ko: "해치백 FF", en: "Hatchback FF", setup: Setup([0.0, 50.0, 110.0, 1200.0, 61.0, 0.52, 2.60, 1.50, 1.0, 1.0, 35.0, 30.0, 25.0, 10.0, 1.0, 30.0, 65.0, 36.0, 0.0]) },
    Preset { ko: "후륜 스포츠 FR", en: "Sports FR", setup: Setup([1.0, 50.0, 190.0, 1300.0, 52.0, 0.48, 2.55, 1.55, 1.0, 1.0, 45.0, 40.0, 25.0, 20.0, 1.0, 40.0, 62.0, 36.0, 0.0]) },
    Preset { ko: "드리프트 머신 FR", en: "Drift machine FR", setup: Setup([1.0, 50.0, 280.0, 1250.0, 53.0, 0.47, 2.55, 1.55, 0.95, 3.0, 60.0, 45.0, 30.0, 12.0, 3.0, 100.0, 58.0, 55.0, 0.0]) },
    Preset { ko: "사륜 랠리 AWD", en: "Rally AWD", setup: Setup([2.0, 40.0, 220.0, 1350.0, 57.0, 0.55, 2.55, 1.55, 1.0, 1.0, 30.0, 30.0, 15.0, 15.0, 2.0, 50.0, 60.0, 38.0, 0.0]) },
];

impl Default for Setup {
    fn default() -> Self {
        PRESETS[2].setup
    }
}

impl Setup {
    /// Clamp every value into its table range (choices rounded); non-finite → preset default.
    pub fn sanitized(&self) -> Setup {
        let def = PRESETS[2].setup;
        Setup(std::array::from_fn(|i| {
            let p = &PARAMS[i];
            let v = if self.0[i].is_finite() { self.0[i] } else { def.0[i] };
            let v = v.clamp(p.min, p.max);
            if p.options.is_empty() { v } else { v.round() }
        }))
    }
    pub fn get(&self, key: &str) -> Option<f64> {
        PARAMS.iter().position(|p| p.key == key).map(|i| self.0[i])
    }
    pub fn set(&mut self, key: &str, v: f64) -> bool {
        match PARAMS.iter().position(|p| p.key == key) {
            Some(i) => {
                self.0[i] = v;
                *self = self.sanitized();
                true
            }
            None => false,
        }
    }
    pub fn choice(&self, i: usize) -> usize {
        self.0[i].round().max(0.0) as usize
    }
    /// Front share of roll stiffness (springs + anti-roll bars).
    pub fn roll_front(&self) -> f64 {
        let f = self.0[SPRING_F] + self.0[ARB_F];
        let r = self.0[SPRING_R] + self.0[ARB_R];
        if f + r > 1e-9 { f / (f + r) } else { 0.5 }
    }
    /// Front share of drive torque.
    pub fn drive_front(&self) -> f64 {
        match self.choice(DRIVE) {
            FF => 1.0,
            FR => 0.0,
            _ => self.0[AWD_FRONT] / 100.0,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn presets_are_in_range_and_set_clamps() {
        for p in &PRESETS {
            assert_eq!(p.setup.sanitized(), p.setup, "{}", p.en);
        }
        let mut s = Setup::default();
        assert!(s.set("mass", 1e9));
        assert_eq!(s.get("mass"), Some(2500.0));
        assert!(s.set("lsd", 2.6));
        assert_eq!(s.choice(LSD), LOCKED);
        assert!(!s.set("nope", 1.0));
        let mut bad = Setup::default();
        bad.0[POWER] = f64::NAN;
        assert!(bad.sanitized().0.iter().all(|v| v.is_finite()));
    }
}
