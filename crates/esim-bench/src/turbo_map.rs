//! Check of a parameter set's turbocharger maps against the chart points they were fitted
//! to (engine 2: the maker's catalogue map of the Garrett GT4294, stored points in
//! `<variant>.turbo-map.params.toml`, written by the parameter build).
//!
//! The plant's own compressor and turbine components are evaluated at the map's reference
//! inlet state with the kernel's gas properties, so the errors are those of the simulator,
//! not of the fitting code:
//!
//! - speed lines: first-order orthogonal distance of every stored point to the model's
//!   speed line in the plane `(W/W_max, (Π − 1)/(Π_max − 1))`: with `a` the error in
//!   pressure ratio at the point's flow and `b` the error in flow at the point's pressure
//!   ratio, `a b / sqrt(a² + b²)`;
//! - efficiency: the component's isentropic efficiency at every stored contour point (the
//!   shaft speed found so that its speed line passes through the point) less the contour's
//!   value;
//! - turbine: the relative error of the reduced flow `W sqrt(T3)/p3` at every stored point
//!   of the flow curve.

use std::path::Path;

use esim_engine::ParameterSet;
use esim_engine::description::{LeafValue, turbo_components};
use esim_plant::turbo::Causality;

use crate::error::BenchError;
use crate::model::{EngineModel, gas_point};

/// Root-mean-square and largest magnitude of a set of errors, with its size.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ErrorStat {
    /// Number of points.
    pub n: usize,
    /// Root-mean-square error.
    pub rms: f64,
    /// Largest magnitude.
    pub max: f64,
}

impl ErrorStat {
    fn of(errors: &[f64]) -> Self {
        let n = errors.len();
        let sum: f64 = errors.iter().map(|e| e * e).sum();
        Self {
            n,
            rms: if n == 0 { 0.0 } else { (sum / n as f64).sqrt() },
            max: errors.iter().fold(0.0, |a, e| a.max(e.abs())),
        }
    }
}

/// The fit errors of the compressor and turbine of a parameter set against the stored
/// chart points.
#[derive(Clone, Debug, PartialEq)]
pub struct MapFit {
    /// Speed-line distance over all points (fraction of the map's span).
    pub speed_lines: ErrorStat,
    /// The same per speed line: corrected speed (rad/s) and its errors.
    pub per_speed_line: Vec<(f64, ErrorStat)>,
    /// Isentropic efficiency error over all contour points (absolute).
    pub efficiency: ErrorStat,
    /// The same per contour: efficiency value and its errors.
    pub per_contour: Vec<(f64, ErrorStat)>,
    /// Relative reduced-flow error of the turbine curve.
    pub turbine: ErrorStat,
}

fn table(set: &ParameterSet, key: &str) -> Result<Vec<Vec<f64>>, BenchError> {
    match &set.leaf("gt4294_points", key)?.value {
        LeafValue::Table(rows) => Ok(rows.clone()),
        _ => Err(BenchError::Derivation(format!(
            "gt4294_points.{key} is not a table"
        ))),
    }
}

/// The stored chart points of `variant` in `dir` (`<variant>.turbo-map.params.toml`).
///
/// # Errors
///
/// [`BenchError::Io`] or [`BenchError::Description`].
pub fn load_points(dir: &Path, variant: &str) -> Result<ParameterSet, BenchError> {
    let path = dir.join(format!("{variant}.turbo-map.params.toml"));
    let text = std::fs::read_to_string(&path)
        .map_err(|e| BenchError::Io(format!("{}: {e}", path.display())))?;
    Ok(ParameterSet::from_toml(&text)?)
}

/// Evaluates the compressor and turbine of `model` (calibrated, so that the derived
/// leaves exist) at every stored point of `points`.
///
/// # Errors
///
/// [`BenchError::Description`] for a missing leaf, [`BenchError::Derivation`] when a
/// component rejects a state.
pub fn map_fit(model: &EngineModel, points: &ParameterSet) -> Result<MapFit, BenchError> {
    let (comp, turb) = turbo_components(&model.params, "comp", "turb")?;
    let gas = &model.gas;
    let err = |e: esim_plant::turbo::TurboError| BenchError::Derivation(e.to_string());
    let p_ref = model.s("comp", "p_ref_pa")?;
    let t_ref = model.s("comp", "t_ref_k")?;
    let w_max = model.s("comp", "w_corr_max_kg_per_s")?;
    let pi_max = model.s("comp", "pi_max")?;
    let omega_max = model.s("comp", "omega_corr_max_rad_per_s")?;
    let inlet = gas_point(gas, p_ref, t_ref, 0.0);
    let outlet = |pi: f64| gas_point(gas, pi * p_ref, t_ref, 0.0);
    let mut forward = comp.clone();
    forward.causality = Causality::Forward;

    // Speed lines.
    let mut all = Vec::new();
    let mut per_speed_line: Vec<(f64, Vec<f64>)> = Vec::new();
    for row in table(points, "speed_line_points")? {
        let (omega, w, pi) = (row[0], row[1], row[2]);
        let out = outlet(pi);
        let back = comp.evaluate(gas, &inlet, &out, omega, w).map_err(err)?;
        let fwd = forward
            .evaluate(gas, &inlet, &out, omega, 0.0)
            .map_err(err)?;
        let w_fwd = fwd.stream.mdot_kg_per_s;
        // Find the true zero-slope peak `(w_zs, pi_zs)` of this speed line by querying
        // `forward` above `pi_max` (which clamps to `w_zs`), then evaluating `comp` there.
        let hi_out = outlet(10.0 * pi_max);
        let w_zs = forward
            .evaluate(gas, &inlet, &hi_out, omega, 0.0)
            .map_err(err)?
            .stream
            .mdot_kg_per_s;
        let pi_zs = comp
            .evaluate(gas, &inlet, &out, omega, w_zs)
            .map_err(err)?
            .point
            .pi;
        let d = if pi >= pi_zs {
            // Pressure ratio lies at or above the zero-slope peak: `forward` clamps to
            // `w_zs` rather than finding a point at `pi`, so use the Euclidean distance
            // to the speed-line peak `(w_zs, pi_zs)` in the normalized plane.
            let a = (pi_zs - pi) / (pi_max - 1.0);
            let b = (w_zs - w) / w_max;
            -a.hypot(b)
        } else {
            let a = (back.point.pi - pi) / (pi_max - 1.0);
            let b = (w_fwd - w) / w_max;
            let h = a.hypot(b);
            if h == 0.0 { 0.0 } else { a * b / h }
        };
        all.push(d);
        match per_speed_line.last_mut() {
            Some((o, v)) if *o == omega => v.push(d),
            _ => per_speed_line.push((omega, vec![d])),
        }
    }
    let speed_lines = ErrorStat::of(&all);

    // Efficiency contours: the shaft speed whose speed line passes through the point by
    // bisection on the pressure build-up at the point's flow, which rises with speed.
    let mut all = Vec::new();
    let mut per_contour: Vec<(f64, Vec<f64>)> = Vec::new();
    for row in table(points, "efficiency_points")? {
        let (w, pi, eta) = (row[0], row[1], row[2]);
        let out = outlet(pi);
        let (mut lo, mut hi) = (0.05 * omega_max, 1.3 * omega_max);
        for _ in 0..60 {
            let mid = 0.5 * (lo + hi);
            let p = comp.evaluate(gas, &inlet, &out, mid, w).map_err(err)?;
            if p.point.pi < pi {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        let at = comp
            .evaluate(gas, &inlet, &out, 0.5 * (lo + hi), w)
            .map_err(err)?;
        let e = at.eta_is - eta;
        all.push(e);
        match per_contour.iter_mut().find(|(c, _)| *c == eta) {
            Some((_, v)) => v.push(e),
            None => per_contour.push((eta, vec![e])),
        }
    }
    let efficiency = ErrorStat::of(&all);

    // Turbine flow curve: the reduced flow at an exhaust-like inlet state; the fitted law
    // has no speed term, so the shaft speed is immaterial.
    let (p3, t3) = (2.0e5, 900.0);
    let upstream = gas_point(gas, p3, t3, 0.0);
    let mut all = Vec::new();
    for row in table(points, "turbine_points")? {
        let (pi_t, psi) = (row[0], row[1]);
        let down = gas_point(gas, pi_t * p3, t3, 0.0);
        let out = turb
            .evaluate(gas, &upstream, &down, 0.8 * omega_max, 0.0)
            .map_err(err)?;
        all.push(out.stream.mdot_kg_per_s * t3.sqrt() / p3 / psi - 1.0);
    }
    Ok(MapFit {
        speed_lines,
        per_speed_line: per_speed_line
            .into_iter()
            .map(|(o, v)| (o, ErrorStat::of(&v)))
            .collect(),
        efficiency,
        per_contour: per_contour
            .into_iter()
            .map(|(c, v)| (c, ErrorStat::of(&v)))
            .collect(),
        turbine: ErrorStat::of(&all),
    })
}

/// Where a compressor operating point lies in the fitted map: normalized corrected flow
/// and speed, and the component's isentropic efficiency there.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MapPosition {
    /// Corrected flow (kg/s) at the map reference.
    pub w_corr_kg_per_s: f64,
    /// Pressure ratio.
    pub pi: f64,
    /// Corrected speed over the map's highest speed line.
    pub n: f64,
}

/// The map position of a solved steady point: compressor inlet `(p, T)`, outlet pressure,
/// air flow and shaft speed.
///
/// # Errors
///
/// [`BenchError::Description`] for a missing `comp` leaf.
pub fn position(model: &EngineModel, p: &crate::point::Point) -> Result<MapPosition, BenchError> {
    let p_ref = model.s("comp", "p_ref_pa")?;
    let t_ref = model.s("comp", "t_ref_k")?;
    let omega_max = model.s("comp", "omega_corr_max_rad_per_s")?;
    let theta = p.t_ci_k / t_ref;
    Ok(MapPosition {
        w_corr_kg_per_s: p.w_air_kg_per_s * theta.sqrt() / (p.p_ci_pa / p_ref),
        pi: p.p_co_pa / p.p_ci_pa,
        n: p.omega_tc_rad_per_s / theta.sqrt() / omega_max,
    })
}
