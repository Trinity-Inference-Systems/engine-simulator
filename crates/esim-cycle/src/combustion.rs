//! Heat release and ignition delay (crank-angle design, Section 4).
//!
//! The burned fuel fraction is a double Wiebe function of the angle `φ` after the start
//! of combustion, a premixed and a mixing-controlled part with shapes and the premixed
//! duration of Miyamoto as restated in [src:larsen-2015-dtu-machinery-systems-large-ships p.65]:
//!
//! ```text
//! x_b(φ) = β W(φ; m_p, Δθ_p) + (1 − β) W(φ; m_d, Δθ_d)
//! W(φ; m, Δθ) = 1 − exp(−a (φ/Δθ)^(m+1)),   a = −ln(0.001)
//! ```
//!
//! so each part is 99.9 % burned at the end of its duration. The start of combustion is
//! the start of injection plus the Hardenberg–Hase ignition delay
//! [src:perrone-2021-energies-biodiesel-micro-cogeneration p.1]:
//!
//! ```text
//! ID (deg) = (0.36 + 0.22 S_p) exp[E_A (1/(R T) − 1/17190) (21.2/(p − 12.4))^0.63]
//! E_A = 618840 / (CN + 25)   (J/mol),   p in bar at top dead centre, T in K
//! ```

use libm::{exp, pow};

use esim_thermo::R_UNIVERSAL_J_PER_MOL_K;

/// Wiebe efficiency factor `a = −ln(0.001)`: 99.9 % burned at the end of the duration.
pub const WIEBE_A: f64 = 6.907_755_278_982_137;

/// One Wiebe function.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Wiebe {
    /// Shape factor `m` (dimensionless).
    pub m: f64,
    /// Duration `Δθ` (rad).
    pub dur_rad: f64,
}

impl Wiebe {
    /// Burned fraction at `phi` (rad after the start of combustion); 0 before it.
    #[must_use]
    pub fn x(&self, phi: f64) -> f64 {
        if phi <= 0.0 {
            return 0.0;
        }
        1.0 - exp(-WIEBE_A * pow(phi / self.dur_rad, self.m + 1.0))
    }

    /// Burn rate `dx/dφ` (1/rad); 0 before the start.
    #[must_use]
    pub fn rate(&self, phi: f64) -> f64 {
        if phi <= 0.0 {
            return 0.0;
        }
        let y = phi / self.dur_rad;
        let ym = pow(y, self.m);
        WIEBE_A * (self.m + 1.0) / self.dur_rad * ym * exp(-WIEBE_A * ym * y)
    }
}

/// The double Wiebe heat release.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HeatRelease {
    /// Premixed fraction `β` (dimensionless).
    pub beta: f64,
    /// Premixed part.
    pub premixed: Wiebe,
    /// Mixing-controlled part.
    pub diffusion: Wiebe,
}

impl HeatRelease {
    /// Burned fraction at `phi` (rad after the start of combustion).
    #[must_use]
    pub fn x(&self, phi: f64) -> f64 {
        self.beta * self.premixed.x(phi) + (1.0 - self.beta) * self.diffusion.x(phi)
    }

    /// Burn rate `dx_b/dφ` (1/rad).
    #[must_use]
    pub fn rate(&self, phi: f64) -> f64 {
        self.beta * self.premixed.rate(phi) + (1.0 - self.beta) * self.diffusion.rate(phi)
    }
}

/// Minimum compression pressure (Pa) for diesel autoignition in the Hardenberg–Hase
/// correlation (1 bar above the 12.4 bar correlation singularity).
pub const AUTOIGNITION_P_MIN_PA: f64 = 13.4e5;

/// Minimum compression temperature (K) for diesel autoignition.
pub const AUTOIGNITION_T_MIN_K: f64 = 500.0;

/// Hardenberg–Hase ignition delay (crank degrees) at mean piston speed `sp_m_per_s`
/// (m/s), top-dead-centre temperature `t_k` (K) and pressure `p_pa` (Pa), for a fuel of
/// cetane number `cetane`. Returns `None` (no autoignition / misfire) below
/// [`AUTOIGNITION_P_MIN_PA`] or [`AUTOIGNITION_T_MIN_K`].
#[must_use]
pub fn try_ignition_delay_deg(sp_m_per_s: f64, t_k: f64, p_pa: f64, cetane: f64) -> Option<f64> {
    if !(p_pa.is_finite()
        && t_k.is_finite()
        && p_pa >= AUTOIGNITION_P_MIN_PA
        && t_k >= AUTOIGNITION_T_MIN_K)
    {
        return None;
    }
    let e_a = 618_840.0 / (cetane + 25.0);
    let p_bar = p_pa / 1.0e5;
    Some(
        (0.36 + 0.22 * sp_m_per_s)
            * exp(e_a
                * (1.0 / (R_UNIVERSAL_J_PER_MOL_K * t_k) - 1.0 / 17_190.0)
                * pow(21.2 / (p_bar - 12.4), 0.63)),
    )
}
