//! Small PyO3 extension module (`esim_py`) exposing four high-leverage entry points into
//! the Rust simulator without subprocess overhead or Markdown scraping:
//!
//! - [`run_scenario`]: runs a full composed scenario TOML in-process with the GIL released.
//! - [`SimSession`]: holds an in-memory engine bench for zero-disk-I/O interactive or RL
//!   stepping across Engines 1, 2, and 3.
//! - [`steady_point`]: solves one mean-value steady operating point across Engines 1–3.
//! - [`validate_variant`]: runs the in-process validation table for any supported variant.

#![forbid(unsafe_code)]

use std::f64::consts::PI;
use std::path::PathBuf;
use std::sync::Mutex;

use esim_bench::bench::{Bench, BenchConfig, ControlHook, DynoMode, Sample, Setpoints, TickTruth};
use esim_bench::calibrate::rated_guess;
use esim_bench::controller::controller_params;
use esim_bench::dt466;
use esim_bench::it4;
use esim_bench::model::{EngineFamily, EngineModel, Overlay, variant_dir};
use esim_bench::point::{Point, PointSpec, solve_continued};
use esim_bench::ratings::{Kind as RatingKind, validate_ratings};
use esim_bench::validate::{Measure, Role, validate as validate_deere};
use esim_ecu::control::{Controller, Demand, Limit};
use esim_engine::{CrankMode, PlantHook, Simulation};
use esim_plant::{AftertreatmentState, ThermalWear};
use esim_run::it4::{It4ActuatorOverrides, It4ControlState, It4Params, It4StepInputs};
use esim_run::{RunError, RunOptions, Scenario};
use pyo3::exceptions::{PyRuntimeError, PyValueError};
use pyo3::prelude::*;
use pyo3::types::{PyDict, PyList};

fn to_py_err(e: impl std::fmt::Display) -> PyErr {
    PyRuntimeError::new_err(e.to_string())
}

fn run_err_to_py(e: RunError) -> PyErr {
    match e {
        RunError::Spec(_) => PyValueError::new_err(e.to_string()),
        other => PyRuntimeError::new_err(other.to_string()),
    }
}

fn rpm_to_rad(n_rpm: f64) -> f64 {
    n_rpm * PI / 30.0
}

fn rad_to_rpm(omega: f64) -> f64 {
    omega * 30.0 / PI
}

fn role_str(r: Role) -> &'static str {
    match r {
        Role::Calibration => "calibration",
        Role::HeldOut => "held_out",
        Role::Reported => "reported",
    }
}

fn point_to_dict<'py>(py: Python<'py>, p: &Point) -> PyResult<Bound<'py, PyDict>> {
    let d = PyDict::new(py);
    d.set_item("speed_rpm", rad_to_rpm(p.spec.omega_rad_per_s))?;
    d.set_item("fuel_mg", p.spec.q_fuel_kg * 1e6)?;
    d.set_item("torque_n_m", p.torque_n_m)?;
    d.set_item("power_w", p.power_w)?;
    d.set_item("bsfc_g_per_kwh", p.bsfc_kg_per_j * 3.6e9)?;
    d.set_item("p_im_pa", p.p_im_pa)?;
    d.set_item("t_im_k", p.t_im_k)?;
    d.set_item("t_cac_out_k", p.t_cac_out_k)?;
    d.set_item("p_em_pa", p.p_em_pa)?;
    d.set_item("t_em_k", p.t_em_k)?;
    d.set_item("t_to_k", p.t_to_k)?;
    d.set_item("w_air_kg_per_s", p.w_air_kg_per_s)?;
    d.set_item("mdot_fuel_kg_per_s", p.mdot_fuel_kg_per_s)?;
    d.set_item("phi", p.phi)?;
    d.set_item("p_max_pa", p.p_max_pa)?;
    d.set_item("omega_tc_rad_per_s", p.omega_tc_rad_per_s)?;
    d.set_item("t_coolant_k", p.t_coolant_k)?;
    d.set_item("t_oil_k", p.t_oil_k)?;
    Ok(d)
}

fn sample_to_dict<'py>(
    py: Python<'py>,
    s: &Sample,
    violation: Option<String>,
) -> PyResult<Bound<'py, PyDict>> {
    let d = PyDict::new(py);
    d.set_item("t_s", s.t_s)?;
    d.set_item("rpm", rad_to_rpm(s.omega))?;
    d.set_item("omega_rad_per_s", s.omega)?;
    d.set_item("torque_brake_n_m", s.torque_brake)?;
    d.set_item("torque_load_n_m", s.torque_load)?;
    d.set_item("q_fuel_kg", s.q_fuel)?;
    d.set_item("p_im_pa", s.p_im)?;
    d.set_item("p_em_pa", s.p_em)?;
    d.set_item("omega_tc_rad_per_s", s.omega_tc)?;
    d.set_item("t_to_k", s.t_to)?;
    d.set_item("phi", s.phi)?;
    d.set_item("t_coolant_k", s.t_coolant)?;
    d.set_item("t_oil_k", s.t_oil)?;
    d.set_item("t_metal_k", s.t_metal)?;
    d.set_item("violation", violation)?;
    Ok(d)
}

/// Runs a composed scenario TOML in-process, writing logs to `out_dir` and returning
/// `{"ticks": int, "violation": str | None, "files": {filename: sha256}, "lateness": dict | None}`.
#[pyfunction]
#[pyo3(signature = (toml_text, out_dir, live=false, iface=None, realtime=false, replay=None, j1708_pty=false))]
#[allow(clippy::too_many_arguments)]
fn run_scenario<'py>(
    py: Python<'py>,
    toml_text: &str,
    out_dir: &str,
    live: bool,
    iface: Option<String>,
    realtime: bool,
    replay: Option<String>,
    j1708_pty: bool,
) -> PyResult<Bound<'py, PyDict>> {
    let mut scenario =
        Scenario::parse(toml_text).map_err(|e| PyValueError::new_err(e.to_string()))?;
    if realtime {
        scenario.run.mode = esim_run::scenario::Mode::Realtime;
    }
    let opts = RunOptions {
        out: PathBuf::from(out_dir),
        iface,
        replay: replay.map(PathBuf::from),
        live,
        j1708_pty,
    };
    let report = py
        .allow_threads(|| esim_run::run_scenario(toml_text, &scenario, &opts))
        .map_err(run_err_to_py)?;
    let d = PyDict::new(py);
    d.set_item("ticks", report.ticks)?;
    d.set_item("violation", report.violation)?;
    let files = PyDict::new(py);
    for (p, h) in report.files {
        let key = p.file_name().map_or_else(
            || p.display().to_string(),
            |n| n.to_string_lossy().into_owned(),
        );
        files.set_item(key, h)?;
    }
    d.set_item("files", files)?;
    if let Some((tick_lat, write_lat)) = report.lateness {
        let lat_to_dict = |l: esim_run::Lateness| -> PyResult<Bound<'py, PyDict>> {
            let ld = PyDict::new(py);
            ld.set_item("n", l.n)?;
            ld.set_item("p50_ns", l.p50_ns)?;
            ld.set_item("p99_ns", l.p99_ns)?;
            ld.set_item("max_ns", l.max_ns)?;
            ld.set_item("over_1ms", l.over_1ms)?;
            Ok(ld)
        };
        let lat = PyDict::new(py);
        lat.set_item("tick", lat_to_dict(tick_lat)?)?;
        lat.set_item("write", lat_to_dict(write_lat)?)?;
        d.set_item("lateness", lat)?;
    } else {
        d.set_item("lateness", py.None())?;
    }
    Ok(d)
}

/// Solves a single mean-value steady operating point `(speed_rpm, fuel_mg)` for `variant`.
#[pyfunction]
fn steady_point<'py>(
    py: Python<'py>,
    variant: &str,
    speed_rpm: f64,
    fuel_mg: f64,
) -> PyResult<Bound<'py, PyDict>> {
    if !(speed_rpm.is_finite() && fuel_mg.is_finite() && speed_rpm > 0.0 && fuel_mg >= 0.0) {
        return Err(PyValueError::new_err(
            "speed_rpm must be finite > 0 and fuel_mg must be finite >= 0",
        ));
    }
    let vid = variant.to_string();
    let pt = py
        .allow_threads(move || -> Result<Point, String> {
            let family = EngineFamily::parse_variant(&vid).map_err(|e| e.to_string())?;
            let dir = variant_dir(&vid).map_err(|e| e.to_string())?;
            let model = EngineModel::load(&dir, &vid).map_err(|e| e.to_string())?;
            let cond = model.conditions().map_err(|e| e.to_string())?;
            let omega = rpm_to_rad(speed_rpm);
            let q_fuel_kg = fuel_mg * 1e-6;
            match family {
                EngineFamily::NavistarDt466 => {
                    let mut plant = model
                        .plant(CrankMode::Speed, &cond)
                        .map_err(|e| e.to_string())?;
                    let rs = dt466::ratings(&model).map_err(|e| e.to_string())?;
                    let r0 = rs.first().ok_or_else(|| "no DT 466 ratings".to_string())?;
                    let gp = dt466::bench::governor_params(&model, r0, 1e-3)
                        .map_err(|e| e.to_string())?;
                    let gov = Controller::new(gp, 0.0);
                    let q_fl = gov.rated_full_load_fuel(omega);
                    let ctx = dt466::point::Context::of(&model).map_err(|e| e.to_string())?;
                    let mp = dt466::maps(&model).map_err(|e| e.to_string())?;
                    let p_em = |q: f64| cond.p_amb_pa + mp.targets(omega, q, q_fl).ebp_gauge_pa;
                    let p_icp = |q: f64| mp.targets(omega, q, q_fl).icp_pa;
                    let valve = |q: f64| mp.targets(omega, q, q_fl).x_egr;
                    let targets = dt466::point::Targets {
                        torque_n_m: 0.0,
                        fuel_kg: Some(q_fuel_kg),
                        p_em: &p_em,
                        p_icp: &p_icp,
                        x_egr: &valve,
                    };
                    let g_rated = dt466::calibrate::cold_guess_for(&model, r0, dt466::Which::Rated)
                        .map_err(|e| e.to_string())?;
                    let solved = dt466::point::solve_vgt_loop(
                        &mut plant,
                        &ctx,
                        omega,
                        &targets,
                        q_fuel_kg,
                        0.5,
                        Some(&g_rated),
                    )
                    .and_then(|s| {
                        dt466::point::solve_with_dp_check(
                            &mut plant,
                            &ctx,
                            omega,
                            &targets,
                            mp.egr_dp_band_pa,
                            s,
                        )
                    })
                    .map_err(|e| e.to_string())?;
                    Ok(solved.point.base)
                }
                EngineFamily::DeereIt4 => {
                    let mut plant = it4::plant(&model).map_err(|e| e.to_string())?;
                    let spec = PointSpec {
                        omega_rad_per_s: omega,
                        q_fuel_kg,
                        fan_on_crank: true,
                    };
                    let u_egr =
                        if let Some(t) = it4::EgrTargets::of(&model).map_err(|e| e.to_string())? {
                            let cp = controller_params(&model, 1e-3).map_err(|e| e.to_string())?;
                            let q_fl = Controller::new(cp, 0.0)
                                .rated_full_load_fuel(omega)
                                .max(1e-12);
                            it4::nominal_egr_command(&t, omega, (q_fuel_kg / q_fl).clamp(0.0, 1.0))
                        } else {
                            0.0
                        };
                    let (ip, _) = it4::solve(&model, &mut plant, &spec, [u_egr, 0.0], None, None)
                        .map_err(|e| e.to_string())?;
                    Ok(ip.point)
                }
                EngineFamily::DeereT3 | EngineFamily::DdcS60 => {
                    let mut plant = model
                        .plant(CrankMode::Speed, &cond)
                        .map_err(|e| e.to_string())?;
                    let mut ov = Overlay::default();
                    let sn = model.s("comp", "s_n").map_err(|e| e.to_string())?;
                    ov.set("comp", "s_n", sn, "derived", "");
                    let g0 = rated_guess(&model, &ov).map_err(|e| e.to_string())?;
                    let spec = PointSpec {
                        omega_rad_per_s: omega,
                        q_fuel_kg,
                        fan_on_crank: true,
                    };
                    let (p, _) = solve_continued(&mut plant, &spec, Some(&g0), None)
                        .map_err(|e| e.to_string())?;
                    Ok(p)
                }
            }
        })
        .map_err(PyRuntimeError::new_err)?;
    point_to_dict(py, &pt)
}

/// Runs the in-process validation suite for any engine variant and returns
/// `{"variant": str, "passed": bool, "rows": list[dict]}`.
#[pyfunction]
fn validate_variant<'py>(py: Python<'py>, variant: &str) -> PyResult<Bound<'py, PyDict>> {
    let vid = variant.to_string();
    let (passed, rows_data) = py
        .allow_threads(move || -> Result<(bool, Vec<ValRow>), String> {
            let family = EngineFamily::parse_variant(&vid).map_err(|e| e.to_string())?;
            let dir = variant_dir(&vid).map_err(|e| e.to_string())?;
            let model = EngineModel::load(&dir, &vid).map_err(|e| e.to_string())?;
            let mut out = Vec::new();
            let mut all_pass = true;
            match family {
                EngineFamily::DeereT3 => {
                    let v = validate_deere(&model).map_err(|e| e.to_string())?;
                    for r in v.rows {
                        let ok = r.passes();
                        all_pass &= ok;
                        out.push(ValRow {
                            label: r.quantity.clone(),
                            role: role_str(r.role).to_string(),
                            published: r.published,
                            model: r.model,
                            deviation: r.deviation(),
                            measure: match r.measure {
                                Measure::Relative => "relative".to_string(),
                                Measure::Absolute => r.unit.to_string(),
                            },
                            thresholded: r.threshold.is_some(),
                            passed: ok,
                        });
                    }
                }
                EngineFamily::DeereIt4 => {
                    let rows = it4::validate(&model).map_err(|e| e.to_string())?;
                    let th = &it4::THRESHOLDS;
                    for r in rows {
                        let role = if r.rating.calibration {
                            "calibration"
                        } else {
                            "held_out"
                        };
                        let p = &r.model.point;
                        for (check, published, model_v, dev, measure, ok) in [
                            (
                                "boost",
                                r.rating.p_im_pa,
                                p.p_im_pa,
                                r.boost_dev(),
                                "relative",
                                r.boost_dev().abs() <= th.boost,
                            ),
                            (
                                "air flow",
                                r.rating.w_air_kg_per_s,
                                p.w_air_kg_per_s,
                                r.air_dev(),
                                "relative",
                                r.air_dev().abs() <= th.air,
                            ),
                            (
                                "torque",
                                r.rating.torque_n_m,
                                p.torque_n_m,
                                r.torque_dev(),
                                "relative",
                                r.torque_dev().abs() <= th.torque,
                            ),
                            (
                                "T exh",
                                r.rating.t_exh_k,
                                p.t_to_k,
                                r.t_exh_dev_k(),
                                "K",
                                r.t_exh_dev_k().abs() <= th.t_exh_k,
                            ),
                            (
                                "Q rej",
                                r.rating.q_rej_w,
                                p.q_rej_w,
                                r.q_rej_dev(),
                                "relative",
                                r.q_rej_dev().abs() <= th.q_rej,
                            ),
                        ] {
                            if !r.rating.calibration {
                                all_pass &= ok;
                            }
                            out.push(ValRow {
                                label: format!("curve {} {check}", r.rating.curve),
                                role: role.to_string(),
                                published,
                                model: model_v,
                                deviation: dev,
                                measure: measure.to_string(),
                                thresholded: true,
                                passed: ok,
                            });
                        }
                    }
                }
                EngineFamily::DdcS60 => {
                    let rows = validate_ratings(&model).map_err(|e| e.to_string())?;
                    for r in rows {
                        let tq_ok = r.torque_dev().abs() <= esim_bench::ratings::TORQUE_THRESHOLD;
                        let bsfc_ok = r.bsfc_dev().abs() <= esim_bench::ratings::BSFC_THRESHOLD;
                        if r.role != Role::Reported {
                            all_pass &= tq_ok && bsfc_ok;
                        }
                        let kind = match r.kind {
                            RatingKind::PeakPower => "rated",
                            RatingKind::PeakTorque => "peak",
                        };
                        out.push(ValRow {
                            label: format!("code {} ({kind}) torque", r.code),
                            role: role_str(r.role).to_string(),
                            published: r.torque_pub_n_m,
                            model: r.torque_model_n_m,
                            deviation: r.torque_dev(),
                            measure: "relative".to_string(),
                            thresholded: true,
                            passed: tq_ok,
                        });
                        out.push(ValRow {
                            label: format!("code {} ({kind}) BSFC", r.code),
                            role: role_str(r.role).to_string(),
                            published: r.bsfc_pub_kg_per_j * 3.6e9,
                            model: r.bsfc_model_kg_per_j * 3.6e9,
                            deviation: r.bsfc_dev(),
                            measure: "relative".to_string(),
                            thresholded: true,
                            passed: bsfc_ok,
                        });
                    }
                }
                EngineFamily::NavistarDt466 => {
                    // The three checks of the variant's validation per point: boost, and the
                    // torque and brake specific fuel consumption at the published fuel.
                    let v = dt466::validate::validate(&model).map_err(|e| e.to_string())?;
                    for r in v.rows {
                        let w = r.which.index();
                        let role = if r.rating.calibration {
                            "calibration"
                        } else {
                            "held_out"
                        };
                        let point = format!("{} {:?}", r.rating.code, r.which);
                        let base = &r.point.point.base;
                        for (check, published, model, deviation, ok) in [
                            (
                                "boost",
                                r.rating.p_im[w],
                                base.p_im_pa,
                                r.boost_dev(),
                                r.boost_pass(),
                            ),
                            (
                                "torque at published fuel",
                                r.rating.torque[w],
                                base.torque_n_m,
                                r.torque_dev(),
                                r.torque_pass(),
                            ),
                            (
                                "BSFC",
                                r.bsfc_published() * 3.6e9,
                                base.bsfc_kg_per_j * 3.6e9,
                                r.bsfc_dev(),
                                r.bsfc_pass(),
                            ),
                        ] {
                            all_pass &= ok;
                            out.push(ValRow {
                                label: format!("{point} {check}"),
                                role: role.to_string(),
                                published,
                                model,
                                deviation,
                                measure: "relative".to_string(),
                                thresholded: true,
                                passed: ok,
                            });
                        }
                    }
                }
            }
            Ok((all_pass, out))
        })
        .map_err(PyRuntimeError::new_err)?;

    let d = PyDict::new(py);
    d.set_item("variant", variant)?;
    d.set_item("passed", passed)?;
    let list = PyList::empty(py);
    for r in rows_data {
        let rd = PyDict::new(py);
        rd.set_item("label", r.label)?;
        rd.set_item("role", r.role)?;
        rd.set_item("published", r.published)?;
        rd.set_item("model", r.model)?;
        rd.set_item("deviation", r.deviation)?;
        rd.set_item("measure", r.measure)?;
        rd.set_item("thresholded", r.thresholded)?;
        rd.set_item("passed", r.passed)?;
        list.append(rd)?;
    }
    d.set_item("rows", list)?;
    Ok(d)
}

struct ValRow {
    label: String,
    role: String,
    published: f64,
    model: f64,
    deviation: f64,
    measure: String,
    thresholded: bool,
    passed: bool,
}

/// Live IT4 actuation + coupled DOC/DPF aftertreatment hook for interactive `SimSession`
/// runs on `deere-4045-it4-below-130kw`, delegating directly to `esim_run::it4::It4ControlState`
/// so interactive Python sessions run the exact same controller as `esim-run`.
struct It4SessionHook {
    inner: esim_bench::bench::IdealMeasurement,
    params: It4Params,
    ctrl: It4ControlState,
    overrides: It4ActuatorOverrides,
    dpf_area_hook: Option<PlantHook>,
    i_p_im: usize,
    i_p_em: usize,
    i_mdot_fuel: usize,
    i_phi: usize,
    last_omega: f64,
    last_q_cmd: f64,
    last_coolant_k: f64,
    last_p_im_pa: f64,
    last_p_em_pa: f64,
    last_mdot_fuel: f64,
    last_phi: f64,
}

impl It4SessionHook {
    #[allow(clippy::too_many_arguments)]
    fn build(
        model: &EngineModel,
        dir: &std::path::Path,
        bench: &mut Bench,
        omega0: f64,
        q0: f64,
        u_egr0: f64,
        t_to0: f64,
        cold: bool,
    ) -> Result<Self, String> {
        let params = It4Params::load(model, dir).map_err(|e| e.to_string())?;
        let cond = model.conditions().map_err(|e| e.to_string())?;
        let t_at0 = if cold { cond.t_amb_k } else { t_to0.max(300.0) };
        bench
            .sim_mut()
            .attach_aftertreatment(
                params.aftertreatment_params(),
                AftertreatmentState::clean_at(t_at0),
            )
            .map_err(|e| e.to_string())?;
        let names = &bench.sim().air().signal_table().names;
        let idx = |n: &str| {
            names
                .iter()
                .position(|s| s == n)
                .ok_or_else(|| format!("IT4 plant missing signal {n}"))
        };
        let i_p_im = idx("im.p_pa")?;
        let i_p_em = idx("em.p_pa")?;
        let i_mdot_fuel = idx("cyl.mdot_fuel_kg_per_s")?;
        let i_phi = idx("cyl.phi")?;
        let sigs = bench.sim().signals();
        let last_p_im_pa = sigs[i_p_im];
        let last_p_em_pa = sigs[i_p_em];
        let last_mdot_fuel = sigs[i_mdot_fuel].max(0.0);
        let last_phi = sigs[i_phi].clamp(0.0, 1.0);
        let last_coolant_k = bench
            .sim()
            .thermal_state()
            .map_or(if cold { cond.t_amb_k } else { 355.0 }, |th| th.t_coolant_k);
        let dpf_area_hook = bench.sim().air().plant_hook("dpf", "area_factor");
        let inner = bench.ideal_measurement();
        Ok(Self {
            inner,
            params,
            ctrl: It4ControlState::new(u_egr0),
            overrides: It4ActuatorOverrides::default(),
            dpf_area_hook,
            i_p_im,
            i_p_em,
            i_mdot_fuel,
            i_phi,
            last_omega: omega0,
            last_q_cmd: q0,
            last_coolant_k,
            last_p_im_pa,
            last_p_em_pa,
            last_mdot_fuel,
            last_phi,
        })
    }
}

impl ControlHook for It4SessionHook {
    fn command(
        &mut self,
        t: &TickTruth<'_>,
        sp: &Setpoints,
    ) -> Result<(f64, Limit), esim_bench::BenchError> {
        let s = t.signals;
        self.last_omega = t.omega;
        self.last_p_im_pa = s[self.i_p_im];
        self.last_p_em_pa = s[self.i_p_em];
        self.last_mdot_fuel = s[self.i_mdot_fuel].max(0.0);
        self.last_phi = s[self.i_phi].clamp(0.0, 1.0);
        if let Some(th) = t.thermal {
            self.last_coolant_k = th.t_coolant_k;
        }
        let res = self.inner.command(t, sp)?;
        self.last_q_cmd = res.0;
        Ok(res)
    }

    fn after_inputs(
        &mut self,
        _k: u64,
        sim: &mut Simulation,
    ) -> Result<(), esim_bench::BenchError> {
        let inputs = It4StepInputs {
            omega: self.last_omega,
            q_cmd: self.last_q_cmd,
            q_full_load: self.inner.ctrl.rated_full_load_fuel(self.last_omega),
            coolant_k: self.last_coolant_k,
            p_im_pa: self.last_p_im_pa,
            p_em_pa: self.last_p_em_pa,
            mdot_fuel: self.last_mdot_fuel,
            phi: self.last_phi,
        };
        sim.set_thermal_wear(&ThermalWear {
            k_pump: self.overrides.k_pump,
            ..ThermalWear::default()
        });
        self.ctrl
            .apply_step(
                &self.params,
                &inputs,
                &self.overrides,
                self.dpf_area_hook,
                sim,
            )
            .map_err(|e| esim_bench::BenchError::Derivation(e.to_string()))?;
        Ok(())
    }
}

enum SessionHook {
    None,
    Dt466(Box<dt466::bench::Dt466Hook>),
    It4(Box<It4SessionHook>),
}

struct SessionInner {
    bench: Box<Bench>,
    hook: SessionHook,
    dt_s: f64,
}

/// An in-memory test-bench simulation session supporting zero-disk-I/O interactive
/// stepping across Engines 1 (T3 & IT4), 2, and 3, releasing the Python GIL during steps.
#[pyclass]
struct SimSession {
    inner: Mutex<SessionInner>,
}

#[pymethods]
impl SimSession {
    #[new]
    #[pyo3(signature = (variant, speed_rpm, fuel_fraction, cold=false, duration_s=10.0))]
    fn new(
        py: Python<'_>,
        variant: &str,
        speed_rpm: f64,
        fuel_fraction: f64,
        cold: bool,
        duration_s: f64,
    ) -> PyResult<Self> {
        if !(speed_rpm.is_finite()
            && fuel_fraction.is_finite()
            && duration_s.is_finite()
            && speed_rpm > 0.0
            && (0.0..=1.2).contains(&fuel_fraction)
            && duration_s > 0.0)
        {
            return Err(PyValueError::new_err(
                "finite speed_rpm > 0, 0 <= fuel_fraction <= 1.2, and duration_s > 0 required",
            ));
        }
        let vid = variant.to_string();
        let inner = py
            .allow_threads(move || -> Result<SessionInner, String> {
                let family = EngineFamily::parse_variant(&vid).map_err(|e| e.to_string())?;
                let dir = variant_dir(&vid).map_err(|e| e.to_string())?;
                let model = EngineModel::load(&dir, &vid).map_err(|e| e.to_string())?;
                let omega = rpm_to_rad(speed_rpm);
                if family == EngineFamily::NavistarDt466 {
                    let rs = dt466::ratings(&model).map_err(|e| e.to_string())?;
                    let r = rs.first().ok_or_else(|| "no DT 466 ratings".to_string())?;
                    let t = ((omega - r.omega[1]) / (r.omega[0] - r.omega[1])).clamp(0.0, 1.0);
                    let tq_fl = r.torque[1] + t * (r.torque[0] - r.torque[1]);
                    let mut dt = dt466::bench::bench_at_level(
                        &model,
                        0,
                        omega,
                        fuel_fraction * tq_fl,
                        cold,
                        duration_s,
                        false,
                    )
                    .map_err(|e| e.to_string())?;
                    dt.bench.set_sample_every(1);
                    let dt_s = dt.bench.sim().settings().tick_s;
                    return Ok(SessionInner {
                        bench: Box::new(dt.bench),
                        hook: SessionHook::Dt466(Box::new(dt.hook)),
                        dt_s,
                    });
                }
                if family == EngineFamily::DeereIt4 {
                    let ctrl_p = controller_params(&model, 1.0e-3).map_err(|e| e.to_string())?;
                    let q0 = fuel_fraction * Controller::new(ctrl_p, 0.0).full_load_fuel(omega);
                    let u_egr = if cold {
                        0.0
                    } else if let Some(t) =
                        it4::EgrTargets::of(&model).map_err(|e| e.to_string())?
                    {
                        it4::nominal_egr_command(&t, omega, fuel_fraction)
                    } else {
                        0.0
                    };
                    let (mut bench, _, t_to0) =
                        it4::bench_at_level(&model, omega, q0, u_egr, 0.0, cold, duration_s, false)
                            .map_err(|e| e.to_string())?;
                    bench.set_sample_every(1);
                    let dt_s = bench.sim().settings().tick_s;
                    let it4_hook = It4SessionHook::build(
                        &model, &dir, &mut bench, omega, q0, u_egr, t_to0, cold,
                    )?;
                    return Ok(SessionInner {
                        bench: Box::new(bench),
                        hook: SessionHook::It4(Box::new(it4_hook)),
                        dt_s,
                    });
                }
                let mut cfg = BenchConfig::from_model(&model).map_err(|e| e.to_string())?;
                cfg.sample_every = 1;
                let mut plant = model
                    .plant(CrankMode::Speed, &cfg.conditions)
                    .map_err(|e| e.to_string())?;
                let dt_s = plant.settings.tick_s;
                let ctrl_p = controller_params(&model, dt_s).map_err(|e| e.to_string())?;
                let q0 = fuel_fraction * Controller::new(ctrl_p, 0.0).full_load_fuel(omega);
                let mut ov = Overlay::default();
                let sn = model.s("comp", "s_n").map_err(|e| e.to_string())?;
                ov.set("comp", "s_n", sn, "derived", "");
                let g0 = rated_guess(&model, &ov).map_err(|e| e.to_string())?;
                let spec = PointSpec {
                    omega_rad_per_s: omega,
                    q_fuel_kg: q0,
                    fan_on_crank: cfg.fan_on_crank,
                };
                let (pt, mut guess) = solve_continued(&mut plant, &spec, Some(&g0), None)
                    .map_err(|e| e.to_string())?;
                if cold {
                    guess.thermal = Some([cfg.conditions.t_amb_k; 5]);
                }
                let run_ticks = ((duration_s / dt_s).round() as u64).max(1);
                let bench = Bench::new(&model, cfg, &guess, omega, q0, pt.torque_n_m, run_ticks)
                    .map_err(|e| e.to_string())?;
                Ok(SessionInner {
                    bench: Box::new(bench),
                    hook: SessionHook::None,
                    dt_s,
                })
            })
            .map_err(PyRuntimeError::new_err)?;
        Ok(Self {
            inner: Mutex::new(inner),
        })
    }

    /// Advances the session by `steps` ticks (1 ms each) under the given dyno and demand
    /// setpoints with the Python GIL released, returning the latest sample dictionary.
    #[pyo3(signature = (dyno_mode, setpoint, demand_mode, demand_value, steps=1))]
    fn step<'py>(
        &self,
        py: Python<'py>,
        dyno_mode: &str,
        setpoint: f64,
        demand_mode: &str,
        demand_value: f64,
        steps: usize,
    ) -> PyResult<Bound<'py, PyDict>> {
        if steps == 0 {
            return Err(PyValueError::new_err("steps must be >= 1"));
        }
        if !(setpoint.is_finite() && demand_value.is_finite()) {
            return Err(PyValueError::new_err(
                "setpoint and demand_value must be finite",
            ));
        }
        let dyno = match dyno_mode {
            "speed" => {
                if setpoint < 0.0 {
                    return Err(PyValueError::new_err("speed setpoint must be non-negative"));
                }
                DynoMode::Speed(rpm_to_rad(setpoint))
            }
            "torque" => DynoMode::Torque(setpoint),
            x => {
                return Err(PyValueError::new_err(format!(
                    "dyno_mode must be 'speed' or 'torque', got {x:?}"
                )));
            }
        };
        let demand = match demand_mode {
            "pedal" => Demand::Pedal(demand_value.clamp(0.0, 1.0)),
            "speed" => {
                if demand_value < 0.0 {
                    return Err(PyValueError::new_err(
                        "speed demand_value must be non-negative",
                    ));
                }
                Demand::Speed(rpm_to_rad(demand_value))
            }
            x => {
                return Err(PyValueError::new_err(format!(
                    "demand_mode must be 'pedal' or 'speed', got {x:?}"
                )));
            }
        };
        let (sample, violation) = py
            .allow_threads(|| -> Result<(Sample, Option<String>), String> {
                let mut guard = self
                    .inner
                    .lock()
                    .map_err(|_| "session lock poisoned".to_string())?;
                let inner = &mut *guard;
                let dur = steps as f64 * inner.dt_s;
                let sched = move |_: f64| Setpoints { dyno, demand };
                let summary = match &mut inner.hook {
                    SessionHook::Dt466(hook) => inner
                        .bench
                        .run_with(&sched, dur, hook.as_mut())
                        .map_err(|e| e.to_string())?,
                    SessionHook::It4(hook) => inner
                        .bench
                        .run_with(&sched, dur, hook.as_mut())
                        .map_err(|e| e.to_string())?,
                    SessionHook::None => inner.bench.run(&sched, dur).map_err(|e| e.to_string())?,
                };
                let sample = summary
                    .samples
                    .last()
                    .copied()
                    .ok_or_else(|| "no sample produced".to_string())?;
                let violation = summary.violation.map(|v| format!("{v:?}"));
                Ok((sample, violation))
            })
            .map_err(PyRuntimeError::new_err)?;
        sample_to_dict(py, &sample, violation)
    }

    /// Sets IT4 actuator/aftertreatment/cooling overrides (`egr_stuck`, `exh_thr_stuck`,
    /// `doc_dosing_off`, `k_pump`, `dpf_area_base`) on an interactive Deere IT4 session,
    /// matching the overrides supported by `esim-run`.
    #[pyo3(signature = (egr_stuck=None, exh_thr_stuck=None, doc_dosing_off=false, k_pump=1.0, dpf_area_base=1.0))]
    fn set_it4_overrides(
        &self,
        egr_stuck: Option<f64>,
        exh_thr_stuck: Option<f64>,
        doc_dosing_off: bool,
        k_pump: f64,
        dpf_area_base: f64,
    ) -> PyResult<()> {
        if let Some(v) = egr_stuck
            && !(v.is_finite() && (0.0..=1.0).contains(&v))
        {
            return Err(PyValueError::new_err("egr_stuck must be in [0, 1]"));
        }
        if let Some(v) = exh_thr_stuck
            && !(v.is_finite() && (0.0..=1.0).contains(&v))
        {
            return Err(PyValueError::new_err("exh_thr_stuck must be in [0, 1]"));
        }
        if !(k_pump.is_finite()
            && k_pump >= 0.0
            && dpf_area_base.is_finite()
            && dpf_area_base > 0.0)
        {
            return Err(PyValueError::new_err(
                "k_pump must be >= 0 and dpf_area_base must be > 0",
            ));
        }
        let mut guard = self
            .inner
            .lock()
            .map_err(|_| to_py_err("session lock poisoned"))?;
        match &mut guard.hook {
            SessionHook::It4(hook) => {
                hook.overrides = It4ActuatorOverrides {
                    egr_stuck,
                    exh_thr_stuck,
                    doc_dosing_off,
                    k_pump,
                    dpf_area_base,
                };
                Ok(())
            }
            _ => Err(PyValueError::new_err(
                "set_it4_overrides is only valid for deere-4045-it4-below-130kw sessions",
            )),
        }
    }

    /// Returns the full current tick-boundary plant signal map keyed by signal name.
    fn signals<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let guard = self
            .inner
            .lock()
            .map_err(|_| to_py_err("session lock poisoned"))?;
        let names = &guard.bench.sim().air().signal_table().names;
        let vals = guard.bench.sim().signals();
        let d = PyDict::new(py);
        for (name, &v) in names.iter().zip(vals.iter()) {
            d.set_item(name, v)?;
        }
        Ok(d)
    }
}

#[pymodule]
fn _esim_py(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_function(wrap_pyfunction!(run_scenario, m)?)?;
    m.add_function(wrap_pyfunction!(steady_point, m)?)?;
    m.add_function(wrap_pyfunction!(validate_variant, m)?)?;
    m.add_class::<SimSession>()?;
    Ok(())
}
