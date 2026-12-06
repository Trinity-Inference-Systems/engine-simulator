//! Coolant and oil liquid properties: the aqueous ethylene glycol correlations of the
//! design document and the ASTM D341 Walther viscosity–temperature line.

use libm::{exp, log10, pow};

/// Errors of the liquid property constructors.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum LiquidError {
    /// A glycol mass fraction outside the rows the coolant correlations interpolate
    /// between (40 to 60 % by mass, A14).
    UnsupportedGlycolFraction(f64),
    /// Kinematic viscosity must be positive and finite (m^2/s), and above the Walther
    /// transform's validity (about 0.15 cSt, where `Z > 1`).
    InvalidViscosity(f64),
    /// Temperature must be positive and finite (K).
    InvalidTemperature(f64),
    /// The two-point fit needs distinct temperatures (K).
    IdenticalTemperatures(f64),
}

impl core::fmt::Display for LiquidError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::UnsupportedGlycolFraction(v) => write!(
                f,
                "coolant correlations cover {COOLANT_GLYCOL_MASS_PERCENT_MIN} to \
                 {COOLANT_GLYCOL_MASS_PERCENT_MAX} % glycol by mass (A14), got {v} %"
            ),
            Self::InvalidViscosity(v) => {
                write!(
                    f,
                    "kinematic viscosity must be positive, finite and above the Walther \
                          transform validity, got {v} m^2/s"
                )
            }
            Self::InvalidTemperature(v) => {
                write!(f, "temperature must be positive and finite, got {v} K")
            }
            Self::IdenticalTemperatures(v) => {
                write!(
                    f,
                    "the two fit points need distinct temperatures, both {v} K"
                )
            }
        }
    }
}

impl std::error::Error for LiquidError {}

/// Joules per calorie–gram–kelvin: the factor converting Figure 8's cal/(g K) to
/// J/(kg K). Pure water gives 1.0038 cal/(g K) at 0 °C, i.e. 4202.7 J/(kg K), which
/// tests the conversion [src:meglobal-2024-ethylene-glycol-product-guide p.20].
pub const JOULES_PER_CALORIE_GRAM_KELVIN: f64 = 4186.8;

/// Glycol mass fraction of the reference coolant premix, percent: the 50 % premix whose
/// correlation coefficients the design document prints (A14).
pub const COOLANT_GLYCOL_MASS_PERCENT: f64 = 50.0;

/// Smallest and largest supported glycol mass fraction, percent: the printed rows of
/// Figure 8 on either side of the 50 % row. Between rows the specific-heat coefficients
/// are interpolated linearly in the mass fraction (a 50/50 mixture by volume is 52.7 % by
/// mass).
const COOLANT_GLYCOL_MASS_PERCENT_MIN: f64 = 40.0;
/// See [`COOLANT_GLYCOL_MASS_PERCENT_MIN`].
const COOLANT_GLYCOL_MASS_PERCENT_MAX: f64 = 60.0;

/// Specific heat coefficients of the 50 % premix, (L1): `cp = 4186.8 (A + B ϑ + C ϑ²)`,
/// ϑ in °C [src:meglobal-2024-ethylene-glycol-product-guide p.20 Figure 8].
const CP_A: f64 = 0.81485;
const CP_B: f64 = 7.3219e-4;
const CP_C: f64 = 0.0;

/// The same coefficients of the 40 % and of the 60 % row of Figure 8
/// [src:meglobal-2024-ethylene-glycol-product-guide p.20 Figure 8].
const CP_40: [f64; 3] = [0.85858, 6.2639e-4, 0.0];
const CP_60: [f64; 3] = [0.76768, 8.3293e-4, 0.0];

/// The specific-heat coefficients `[A, B, C]` at glycol mass fraction `x` (percent)
/// between the 40 % and the 60 % row; exactly the 50 % row at 50 %.
fn cp_coefficients(x: f64) -> [f64; 3] {
    let mid = [CP_A, CP_B, CP_C];
    let (w, other) = if x >= COOLANT_GLYCOL_MASS_PERCENT {
        (
            (x - COOLANT_GLYCOL_MASS_PERCENT)
                / (COOLANT_GLYCOL_MASS_PERCENT_MAX - COOLANT_GLYCOL_MASS_PERCENT),
            CP_60,
        )
    } else {
        (
            (COOLANT_GLYCOL_MASS_PERCENT - x)
                / (COOLANT_GLYCOL_MASS_PERCENT - COOLANT_GLYCOL_MASS_PERCENT_MIN),
            CP_40,
        )
    };
    core::array::from_fn(|i| mid[i] + w * (other[i] - mid[i]))
}

/// Specific-gravity coefficients of the aqueous ethylene glycol solutions of (L2),
/// `SG(T/60 °F) = A + B x + C x²` with `x` the glycol weight percent, one row per
/// temperature in °F [src:meglobal-2024-ethylene-glycol-product-guide p.29 Figure 17].
/// The coefficients are interpolated linearly in temperature between the printed rows
/// and the nearest row is taken outside them; the printed 200 °F row at 50 % is the
/// 1016 kg/m^3 anchor the design document's worked numbers use.
const SG_COEFFICIENTS: [(f64, f64, f64, f64); 9] = [
    (-50.0, 0.95801, 3.4535e-3, -1.5015e-5),
    (0.0, 0.98147, 2.4980e-3, -9.1168e-6),
    (50.0, 0.99873, 1.6424e-3, -4.0019e-6),
    (100.0, 0.99284, 1.4017e-3, -2.9868e-6),
    (150.0, 0.98017, 1.2599e-3, -2.3334e-6),
    (200.0, 0.96344, 1.1610e-3, -1.8084e-6),
    (250.0, 0.94445, 9.6829e-4, 0.0),
    (300.0, 0.91974, 9.7284e-4, 0.0),
    (350.0, 0.89171, 9.9650e-4, 0.0),
];

/// The water density the Figure 17 specific gravities are referred to, water at
/// 60 °F (kg/m^3) [src:meglobal-2024-ethylene-glycol-product-guide p.29 Figure 17].
const WATER_60F_KG_PER_M3: f64 = 999.0;

/// One table row's width in kelvin (50 °F), the integration knot spacing of the
/// energy state.
const SG_ROW_WIDTH_K: f64 = 50.0 * 5.0 / 9.0;

/// Aqueous ethylene glycol coolant of mass fraction `x_EG` (percent), (L1)–(L2).
///
/// The coolant is a lumped liquid: its energy state is `C_c T_c` with
/// `C_c = ρ cp V`, or its enthalpy when exact conservation over warm-up is tested
/// ([`Coolant::energy_j_per_m3`] and [`Coolant::temperature_from_energy`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Coolant {
    glycol_mass_percent: f64,
    /// Specific-heat coefficients `[A, B, C]` of (L1) at this mass fraction.
    cp: [f64; 3],
    /// Energies (J/m^3) at the nine table rows, the segment bounds of
    /// [`Coolant::temperature_from_energy`]; constant for a fixed glycol fraction, so
    /// they are computed once at construction instead of on every inversion.
    energy_bounds_j_per_m3: [f64; 9],
}

/// The °C of table row `i` of [`SG_COEFFICIENTS`], the energy-state integration knots.
fn row_c(i: usize) -> f64 {
    (SG_COEFFICIENTS[i].0 - 32.0) * 5.0 / 9.0
}

/// The (A, B, C) of (L2) at `theta_f` (°F): linearly interpolated between the table
/// rows, the nearest row outside them.
fn sg_coefficients(theta_f: f64) -> (f64, f64, f64) {
    let t = theta_f.clamp(SG_COEFFICIENTS[0].0, SG_COEFFICIENTS[8].0);
    let mut seg = 0;
    while seg < 8 && t > SG_COEFFICIENTS[seg + 1].0 {
        seg += 1;
    }
    let (t0, a0, b0, c0) = SG_COEFFICIENTS[seg];
    let (t1, a1, b1, c1) = SG_COEFFICIENTS[seg + 1];
    let f = (t - t0) / (t1 - t0);
    (a0 + f * (a1 - a0), b0 + f * (b1 - b0), c0 + f * (c1 - c0))
}

/// The coefficients of the segment integrand `ρ(ϑ0 + v) cp(ϑ0 + v)` =
/// J (p0 + p1 v + p2 v² + p3 v³), with ρ the linear pair (r0, r1) around ϑ0 (°C) and
/// `cp` the specific-heat coefficients `[A, B, C]`.
fn segment_poly(cp: &[f64; 3], r0: f64, r1: f64, theta0_c: f64) -> [f64; 4] {
    let [cp_a, cp_b, cp_c] = *cp;
    let a0 = cp_a + theta0_c * cp_b + theta0_c * theta0_c * cp_c;
    let a1 = cp_b + 2.0 * cp_c * theta0_c;
    [r0 * a0, r0 * a1 + r1 * a0, r0 * cp_c + r1 * a1, r1 * cp_c]
}

/// The antiderivative of the segment integrand at `u` (J/m^3).
fn seg_f(p: &[f64; 4], u: f64) -> f64 {
    JOULES_PER_CALORIE_GRAM_KELVIN
        * (p[0] * u + p[1] * u * u / 2.0 + p[2] * u * u * u / 3.0 + p[3] * u.powi(4) / 4.0)
}

/// The slope of the segment integrand at `u` (J/m^3 per v): `ρ cp` at ϑ0 + u.
fn seg_slope(p: &[f64; 4], u: f64) -> f64 {
    JOULES_PER_CALORIE_GRAM_KELVIN * (p[0] + u * (p[1] + u * (p[2] + u * p[3])))
}

/// The offset in `[0, width]` (K) at which the segment antiderivative reaches
/// `target` (J/m^3): safeguarded Newton inside the bracket, the antiderivative
/// strictly increasing with zero at the segment start.
fn solve_offset(p: &[f64; 4], target: f64, width: f64) -> f64 {
    let mut lo = 0.0;
    let mut hi = width;
    let mut u = (target / (JOULES_PER_CALORIE_GRAM_KELVIN * p[0])).clamp(0.0, width);
    for _ in 0..48 {
        if hi - lo <= 1.0e-12 {
            break;
        }
        if seg_f(p, u) > target {
            hi = u;
        } else {
            lo = u;
        }
        let next = u - (seg_f(p, u) - target) / seg_slope(p, u);
        u = if next > lo && next < hi {
            next
        } else {
            0.5 * (lo + hi)
        };
    }
    u
}

impl Coolant {
    /// Coolant of glycol mass fraction `glycol_mass_percent` (%).
    ///
    /// # Errors
    ///
    /// [`LiquidError::UnsupportedGlycolFraction`] unless the fraction lies between the
    /// 40 % row and the 60 % row of the printed correlation coefficients
    /// (A14); between the rows the specific-heat coefficients are interpolated.
    pub fn new(glycol_mass_percent: f64) -> Result<Self, LiquidError> {
        if !(glycol_mass_percent.is_finite()
            && (COOLANT_GLYCOL_MASS_PERCENT_MIN..=COOLANT_GLYCOL_MASS_PERCENT_MAX)
                .contains(&glycol_mass_percent))
        {
            return Err(LiquidError::UnsupportedGlycolFraction(glycol_mass_percent));
        }
        let mut coolant = Self {
            glycol_mass_percent,
            cp: cp_coefficients(glycol_mass_percent),
            energy_bounds_j_per_m3: [0.0; 9],
        };
        coolant.energy_bounds_j_per_m3 =
            core::array::from_fn(|i| coolant.energy_j_per_m3(row_c(i) + 273.15));
        Ok(coolant)
    }

    /// The glycol mass fraction (%).
    #[must_use]
    pub fn glycol_mass_percent(&self) -> f64 {
        self.glycol_mass_percent
    }

    /// Specific heat `cp` (J/(kg K)) at `t_k` (K), (L1):
    /// `4186.8 (A + B ϑ + C ϑ²)`, ϑ in °C. At 90 °C and 50 % this is 3688 J/(kg K),
    /// at 95 °C 3703 J/(kg K), the values the document's worked numbers use.
    #[must_use]
    pub fn cp_j_per_kg_k(&self, t_k: f64) -> f64 {
        let theta = t_k - 273.15;
        let [a, b, c] = self.cp;
        JOULES_PER_CALORIE_GRAM_KELVIN * (a + theta * (b + theta * c))
    }

    /// Density `ρ` (kg/m^3) at `t_k` (K), (L2): `999.0 kg/m^3 · (A + B x + C x²)`
    /// with the Figure 17 coefficients interpolated in temperature. At 90 °C and
    /// 50 % this is 1018.4 kg/m^3 and `ρ cp` = 3.755 MJ/(m^3 K); the printed 200 °F
    /// row (93.3 °C) gives the 1016 kg/m^3 anchor. Temperatures outside the table
    /// (−50 … 350 °F) take the nearest row.
    #[must_use]
    pub fn rho_kg_per_m3(&self, t_k: f64) -> f64 {
        let (a, b, c) = sg_coefficients((t_k - 273.15) * 9.0 / 5.0 + 32.0);
        let x = self.glycol_mass_percent;
        WATER_60F_KG_PER_M3 * (a + x * (b + c * x))
    }

    /// Coolant energy per cubic metre above the reference temperature
    /// [`T_REF_K`](esim_thermo::T_REF_K) (J/m^3): the exact enthalpy
    /// `∫ ρ(ϑ) cp(ϑ) dϑ` from 25 °C to `t_k`, whose derivative with respect to
    /// temperature is `ρ cp` at that temperature, the storage term of a node whose
    /// `ρ cp` varies. The integral is closed-form on every table segment, where `ρ`
    /// is linear and `cp` quadratic; outside the table the density of the nearest
    /// row continues it.
    #[must_use]
    pub fn energy_j_per_m3(&self, t_k: f64) -> f64 {
        let theta = t_k - 273.15;
        let theta_ref: f64 = 25.0;
        let (a, b) = if theta >= theta_ref {
            (theta_ref, theta)
        } else {
            (theta, theta_ref)
        };
        let mut e = 0.0;
        for seg in 0..SG_COEFFICIENTS.len() - 1 {
            let lo = row_c(seg);
            let start = a.max(lo);
            let end = b.min(row_c(seg + 1));
            if end > start {
                let d =
                    self.segment_integral(seg, end - lo) - self.segment_integral(seg, start - lo);
                e += if theta >= theta_ref { d } else { -d };
            }
        }
        let first_c = row_c(0);
        let last_c = row_c(8);
        if theta > last_c {
            e += self.tail_integral(self.rho_kg_per_m3(last_c + 273.15), last_c, theta);
        } else if theta < first_c {
            // tail_integral integrates from first_c to theta < first_c, so it is already negative.
            e += self.tail_integral(self.rho_kg_per_m3(first_c + 273.15), first_c, theta);
        }
        e
    }

    /// Temperature (K) with coolant energy `e_j_per_m3` (J/m^3) per cubic metre, the
    /// inverse of [`Coolant::energy_j_per_m3`]. The energy is strictly increasing in
    /// temperature, so the table segment holding it is found by walking the segment
    /// energies and the local polynomial solved inside the segment by a safeguarded Newton
    /// iteration; energies at or below the first row return the first row's temperature,
    /// while energies above the last row continue at the last row's density and solve up
    /// to `last_c + 200 K` (clamping at `last_c + 200 K` beyond that).
    #[must_use]
    pub fn temperature_from_energy(&self, e_j_per_m3: f64) -> f64 {
        let first_c = row_c(0);
        let last_c = row_c(8);
        let bounds = &self.energy_bounds_j_per_m3;
        if e_j_per_m3 <= bounds[0] {
            return first_c + 273.15;
        }
        if e_j_per_m3 >= bounds[8] {
            // Above the table the density stays at the last row.
            let p = segment_poly(&self.cp, self.rho_kg_per_m3(last_c + 273.15), 0.0, last_c);
            return last_c + solve_offset(&p, e_j_per_m3 - bounds[8], 200.0) + 273.15;
        }
        let mut seg = 0;
        while seg < 8 && e_j_per_m3 > bounds[seg + 1] {
            seg += 1;
        }
        let p = self.segment_poly(seg);
        row_c(seg) + solve_offset(&p, e_j_per_m3 - bounds[seg], SG_ROW_WIDTH_K) + 273.15
    }

    /// The integrand coefficients of table segment `seg`, (L2)'s `ρ` linear and
    /// (L1)'s `cp` quadratic in the local coordinate (J/m^3 per v).
    fn segment_poly(&self, seg: usize) -> [f64; 4] {
        let lo = row_c(seg);
        let r0 = self.rho_kg_per_m3(lo + 273.15);
        let r1 = (self.rho_kg_per_m3(lo + SG_ROW_WIDTH_K + 273.15) - r0) / SG_ROW_WIDTH_K;
        segment_poly(&self.cp, r0, r1, lo)
    }

    /// The segment integral of (L1)·(L2) from `row_c(seg)` over `[0, u]` (J/m^3).
    fn segment_integral(&self, seg: usize, u: f64) -> f64 {
        seg_f(&self.segment_poly(seg), u)
    }

    /// The energy above the table at constant density `r0` (kg/m^3) from `theta0_c`
    /// (°C) to `theta` (°C) (J/m^3), the continuation outside −50 … 350 °F.
    fn tail_integral(&self, r0: f64, theta0_c: f64, theta: f64) -> f64 {
        seg_f(&segment_poly(&self.cp, r0, 0.0, theta0_c), theta - theta0_c)
    }
}

/// ASTM D341 viscosity–temperature line, (V1)–(V3):
///
/// ```text
/// log10 log10 Z = A - B log10 T                          T in K                  (V1)
/// Z = nu + 0.7 + exp(-1.47 - 1.84 nu - 0.51 nu^2)        nu in cSt (mm^2/s)     (V2)
/// nu = (Z - 0.7) - exp(-0.7487 - 3.295 (Z - 0.7) + 0.6119 (Z - 0.7)^2
///                       - 0.3193 (Z - 0.7)^3)                                    (V3)
/// ```
///
/// The API works in m^2/s and converts to cSt internally. The exponential corrections
/// in (V2) and (V3) are below 1e-3 cSt for ν above 2 cSt; they are kept so that the
/// fit stays valid for very hot or heavily diluted oil.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Walther {
    /// Intercept `A` of (V1) (dimensionless).
    pub a: f64,
    /// Slope `B` of (V1) (dimensionless).
    pub b: f64,
}

impl Walther {
    /// Fit from two measured points `(nu1_m2_per_s, t1_k)` and `(nu2_m2_per_s,
    /// t2_k)` (m^2/s, K): `Z_i` from (V2), then
    ///
    /// ```text
    /// B = [log10 log10 Z1 - log10 log10 Z2] / [log10 T2 - log10 T1]
    /// A = log10 log10 Z1 + B log10 T1
    /// ```
    ///
    /// For Plus-50 II 15W-40 (128 cSt at 40 °C, 15.6 cSt at 100 °C) this gives
    /// A = 8.21247, B = 3.16068 [src:deere-plus-50-ii-product-specification-sheet
    /// p.1].
    ///
    /// # Errors
    ///
    /// [`LiquidError::InvalidViscosity`] for a non-positive or non-finite viscosity,
    /// or one outside the Walther transform's validity;
    /// [`LiquidError::InvalidTemperature`] for a non-positive or non-finite
    /// temperature; [`LiquidError::IdenticalTemperatures`] when `t1_k == t2_k`.
    pub fn from_two_points(
        nu1_m2_per_s: f64,
        t1_k: f64,
        nu2_m2_per_s: f64,
        t2_k: f64,
    ) -> Result<Self, LiquidError> {
        let z1 = walther_z_from_m2(nu1_m2_per_s)?;
        let z2 = walther_z_from_m2(nu2_m2_per_s)?;
        if !(t1_k.is_finite() && t1_k > 0.0) {
            return Err(LiquidError::InvalidTemperature(t1_k));
        }
        if !(t2_k.is_finite() && t2_k > 0.0) {
            return Err(LiquidError::InvalidTemperature(t2_k));
        }
        if t1_k == t2_k {
            return Err(LiquidError::IdenticalTemperatures(t1_k));
        }
        let l1 = log10(log10(z1));
        let l2 = log10(log10(z2));
        if !(l1.is_finite() && l2.is_finite()) {
            return Err(LiquidError::InvalidViscosity(
                nu1_m2_per_s.max(nu2_m2_per_s),
            ));
        }
        let b = (l1 - l2) / (log10(t2_k) - log10(t1_k));
        let a = l1 + b * log10(t1_k);
        if !(a.is_finite() && b.is_finite()) {
            return Err(LiquidError::InvalidViscosity(
                nu1_m2_per_s.max(nu2_m2_per_s),
            ));
        }
        Ok(Self { a, b })
    }

    /// Same slope `B`, intercept moved so that the curve passes through
    /// `nu_100_m2_per_s` (m^2/s) at 373.15 K, (D3):
    ///
    /// ```text
    /// A(nu_100) = log10 log10 Z(nu_100) + B log10(373.15)
    /// ```
    ///
    /// Oil analysis reports viscosity at 100 °C; soot thickens and fuel dilution thins
    /// the oil, and both act through `nu_100`.
    ///
    /// # Errors
    ///
    /// As [`Walther::from_two_points`] for the viscosity.
    pub fn with_nu_100(&self, nu_100_m2_per_s: f64) -> Result<Self, LiquidError> {
        let z = walther_z_from_m2(nu_100_m2_per_s)?;
        let l = log10(log10(z));
        if !l.is_finite() {
            return Err(LiquidError::InvalidViscosity(nu_100_m2_per_s));
        }
        Ok(Self {
            a: l + self.b * log10(373.15),
            b: self.b,
        })
    }

    /// Kinematic viscosity (m^2/s) at `t_k` (K), from (V1) and (V3).
    #[must_use]
    pub fn nu_m2_per_s(&self, t_k: f64) -> f64 {
        let u = self.a - self.b * log10(t_k);
        let z = pow(10.0, pow(10.0, u));
        walther_nu_to_m2(z)
    }
}

/// `Z` from (V2) at a kinematic viscosity in m^2/s.
fn walther_z_from_m2(nu_m2_per_s: f64) -> Result<f64, LiquidError> {
    if !(nu_m2_per_s.is_finite() && nu_m2_per_s > 0.0) {
        return Err(LiquidError::InvalidViscosity(nu_m2_per_s));
    }
    let nu_cst = nu_m2_per_s * 1.0e6;
    let z = nu_cst + 0.7 + exp(-1.47 - 1.84 * nu_cst - 0.51 * nu_cst * nu_cst);
    if !(z.is_finite() && z > 1.0) {
        return Err(LiquidError::InvalidViscosity(nu_m2_per_s));
    }
    Ok(z)
}

/// Kinematic viscosity in m^2/s from `Z`, inverting (V3).
fn walther_nu_to_m2(z: f64) -> f64 {
    let y = z - 0.7;
    let nu_cst = y - exp(-0.7487 - 3.295 * y + 0.6119 * y * y - 0.3193 * y * y * y);
    nu_cst * 1.0e-6
}
