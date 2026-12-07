//! Simplified Pacejka "magic formula" tyre with normalised combined slip (friction ellipse).

/// One magic-formula curve: F = D·sin(C·atan(Bx − E(Bx − atan Bx))).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Mf {
    pub b: f64,
    pub c: f64,
    pub e: f64,
}

impl Mf {
    pub fn f(&self, x: f64, d: f64) -> f64 {
        let bx = self.b * x;
        d * (self.c * (bx - self.e * (bx - bx.atan())).atan()).sin()
    }
    /// Slip value of the force peak (bisection on the monotonic inner term).
    pub fn peak_x(&self) -> f64 {
        let goal = (std::f64::consts::FRAC_PI_2 / self.c).tan();
        let inner = |x: f64| {
            let bx = self.b * x;
            bx - self.e * (bx - bx.atan())
        };
        let (mut lo, mut hi) = (0.0, 5.0);
        for _ in 0..60 {
            let m = 0.5 * (lo + hi);
            if inner(m) < goal { lo = m } else { hi = m }
        }
        0.5 * (lo + hi)
    }
}

/// Tyre compound: lateral (vs tan slip angle) and longitudinal (vs slip ratio) curves, base μ.
#[derive(Clone, Copy, Debug)]
pub struct Tyre {
    pub lat: Mf,
    pub lon: Mf,
    pub mu: f64,
    pub alpha_pk: f64,
    pub kappa_pk: f64,
}

/// Nominal wheel load for load sensitivity (N).
pub const FZ0: f64 = 3500.0;
/// Peak μ drops by this fraction per unit of (Fz/FZ0 − 1).
pub const LOAD_SENS: f64 = 0.12;

impl Tyre {
    /// 0 street, 1 sport, 2 semi-slick, 3 drift (hard compound: low μ, wide gentle peak).
    pub fn of_kind(kind: usize) -> Tyre {
        let (b, c, e, mu) = match kind {
            0 => (12.0, 1.40, 0.0, 0.92),
            1 => (14.0, 1.45, 0.0, 1.00),
            2 => (16.0, 1.50, 0.1, 1.12),
            _ => (11.0, 1.3, -0.2, 0.85),
        };
        let lat = Mf { b, c, e };
        let lon = Mf { b: b * 1.25, c: 1.35, e: 0.0 };
        Tyre { lat, lon, mu, alpha_pk: lat.peak_x(), kappa_pk: lon.peak_x() }
    }

    /// Peak force for a wheel load and surface μ, with load sensitivity.
    pub fn d(&self, fz: f64, mu: f64) -> f64 {
        let fz = fz.max(0.0);
        let sens = (1.0 - LOAD_SENS * (fz / FZ0 - 1.0)).clamp(0.6, 1.15);
        (self.mu * mu).max(0.0) * fz * sens
    }

    /// Combined force (Fx, Fy) in the wheel frame for slip ratio `kappa` and lateral slip
    /// `tan_a` = v_y / |v_x| (Fy opposes it). Normalised combined slip keeps the result inside
    /// the friction ellipse (Fx/Dx)² + (Fy/Dy)² ≤ 1 with Dx = D, Dy = 0.95·D.
    /// Also returns the normalised slip ρ (≈1 at the peak, >1 sliding).
    pub fn force(&self, kappa: f64, tan_a: f64, fz: f64, mu: f64) -> (f64, f64, f64) {
        let sx = kappa / self.kappa_pk;
        let sy = tan_a / self.alpha_pk;
        let rho = sx.hypot(sy);
        if !(rho > 1e-9) {
            return (0.0, 0.0, 0.0);
        }
        let d = self.d(fz, mu);
        let fx = sx / rho * self.lon.f(rho * self.kappa_pk, d);
        let fy = -sy / rho * self.lat.f(rho * self.alpha_pk, 0.95 * d);
        (fx, fy, rho)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn magic_formula_shape() {
        for k in 0..4 {
            let t = Tyre::of_kind(k);
            let mf = t.lat;
            assert_eq!(mf.f(0.0, 1000.0), 0.0);
            // Odd symmetry.
            for x in [0.02, 0.1, 0.3] {
                assert!((mf.f(x, 1000.0) + mf.f(-x, 1000.0)).abs() < 1e-9);
            }
            // Peak reaches D, lies in a plausible slip-angle range, and the curve falls after it.
            let p = t.alpha_pk;
            assert!(p > 2f64.to_radians() && p < 15f64.to_radians(), "kind {k} peak {}", p.to_degrees());
            assert!((mf.f(p, 1000.0) - 1000.0).abs() < 1e-6);
            assert!(mf.f(p * 0.5, 1000.0) < 1000.0 && mf.f(p * 3.0, 1000.0) < 1000.0);
            assert!(t.kappa_pk > 0.03 && t.kappa_pk < 0.2);
        }
    }

    #[test]
    fn friction_ellipse_bound() {
        let t = Tyre::of_kind(1);
        let d = t.d(4000.0, 1.0);
        for i in -20..=20 {
            for j in -20..=20 {
                let (fx, fy, _) = t.force(i as f64 * 0.05, j as f64 * 0.05, 4000.0, 1.0);
                let r = (fx / d).powi(2) + (fy / (0.95 * d)).powi(2);
                assert!(r <= 1.0 + 1e-9, "{i} {j} {r}");
            }
        }
        // Pure slip matches the single curve; lateral force opposes lateral slip.
        let (fx, fy, _) = t.force(0.05, 0.0, 4000.0, 1.0);
        assert!((fx - t.lon.f(0.05, d)).abs() < 1e-6 && fy == 0.0);
        assert!(t.force(0.0, 0.05, 4000.0, 1.0).1 < 0.0);
        // Load sensitivity: doubling load less than doubles peak force.
        assert!(t.d(8000.0, 1.0) < 2.0 * t.d(4000.0, 1.0));
        assert_eq!(t.force(0.1, 0.1, 4000.0, 0.0).0, 0.0);
    }
}
