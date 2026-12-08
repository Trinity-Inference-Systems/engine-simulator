//! Engine 1's sensor bank, controller and J1939 node from its description: the parameter
//! set's `sensor` and `ecu` groups, the channel table (`<variant>.io.toml`), the message
//! set (`<variant>.j1939.toml` with `data/datalink/j1939-layouts.toml`) and the controller
//! calibration derived from the nominal plant (`<variant>.ecu-calibration.toml`, Q33).

use std::f64::consts::PI;
use std::path::Path;

use esim_bench::EngineModel;
use esim_bench::controller::controller_params;
use esim_bench::derive::full_load;
use esim_ecu::{
    Defaults, Derates, DiagCal, EcuSpec, EstimatorCal, InputCal, InputKind, PUBLISHED, Protection,
    RailCal, SpeedCal, StateCal,
};
use esim_j1939::MessageSet;
use esim_sensor::{
    Adc, AuxSpec, ChannelSpec, Circuit, SensorSpec, SupplySpec, ThermistorTable, Tolerance,
    Transfer, WheelSpec,
};
use serde::Deserialize;

use crate::error::RunError;

/// One channel of the channel table.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct IoChannel {
    /// Channel id.
    pub id: String,
    /// Quantity.
    pub quantity: String,
    /// SPN.
    pub spn: u32,
    /// ECU pin, empty when not printed.
    pub pin: String,
    /// Truth location.
    pub location: String,
    /// Element class.
    pub element: String,
    /// Transfer class.
    pub transfer: String,
    /// Circuit class.
    pub circuit: String,
    /// Regulator (1-based), 0 for none.
    pub supply: usize,
    /// Filter class.
    pub filter: String,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct IoFile {
    channel: Vec<IoChannel>,
}

/// The controller calibration derived from the nominal plant (Q31, Q33).
#[derive(Clone, Debug, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct EcuCalibration {
    /// Speeds of the friction estimate (rad/s).
    pub friction_omega_rad_per_s: Vec<f64>,
    /// Friction torque estimate, motored with accessories at the Q31 oil temperature (N m).
    pub friction_torque_n_m: Vec<f64>,
    /// Speeds of the MAP model (rad/s).
    pub map_omega_rad_per_s: Vec<f64>,
    /// Fuel fractions of full load of the MAP model.
    pub map_fuel_fraction: Vec<f64>,
    /// MAP model (Pa), one row per speed.
    pub map_pa: Vec<Vec<f64>>,
}

fn variant_of(model: &EngineModel) -> String {
    model
        .params
        .meta
        .get("variant")
        .cloned()
        .unwrap_or_default()
}

/// Alarm levels `(SPN, FMI, STOP)` and listed codes `(SPN, FMI)` of an engine.
type DtcFacts = (Vec<(u32, u8, bool)>, Vec<(u32, u8)>);

/// Alarm levels `(SPN, FMI, STOP)` from the facts `ecu.dtc.alarm_level` (condition
/// `DTC <spn>.<fmi>`) and the codes of `ecu.dtc_list`, of `variant`.
fn dtc_facts(path: &Path, variant: String) -> Result<DtcFacts, RunError> {
    let doc: toml::Table = toml::from_str(&read(path)?)
        .map_err(|e| RunError::Spec(format!("{}: {e}", path.display())))?;
    let code = |s: &str| -> Option<(u32, u8)> {
        let (a, b) = s.trim().trim_start_matches("DTC ").split_once('.')?;
        Some((a.parse().ok()?, b.parse().ok()?))
    };
    let (mut alarms, mut listed) = (Vec::new(), Vec::new());
    for f in doc
        .get("fact")
        .and_then(|f| f.as_array())
        .into_iter()
        .flatten()
    {
        if f.get("variant").and_then(|v| v.as_str()) != Some(variant.as_str()) {
            continue;
        }
        match f.get("key").and_then(|k| k.as_str()) {
            Some("ecu.dtc.alarm_level") => {
                let c = f.get("condition").and_then(|c| c.as_str()).and_then(code);
                let v = f.get("value").and_then(|v| v.as_str()).unwrap_or("");
                if let Some((spn, fmi)) = c {
                    alarms.push((spn, fmi, v.eq_ignore_ascii_case("stop")));
                }
            }
            Some("ecu.dtc_list") => {
                for row in f
                    .get("value")
                    .and_then(|v| v.as_array())
                    .into_iter()
                    .flatten()
                {
                    if let Some(c) = row
                        .as_array()
                        .and_then(|r| r.first())
                        .and_then(|c| c.as_str())
                        .and_then(code)
                    {
                        listed.push(c);
                    }
                }
            }
            _ => {}
        }
    }
    Ok((alarms, listed))
}

/// Everything a composed run of Engine 1 needs, built once.
pub struct EngineIo {
    /// Sensor bank description (seed and tolerance set per run).
    pub sensors: SensorSpec,
    /// Controller description.
    pub ecu: EcuSpec,
    /// Message set.
    pub set: MessageSet,
    /// Channel table.
    pub channels: Vec<IoChannel>,
    /// Codes of the DTC list that are not simulated: (SPN, FMI, STOP), STOP being the
    /// alarm level recorded in the facts and `false` when no level is recorded.
    pub extra_dtcs: Vec<(u32, u8, bool)>,
    /// Default scenario values: fuel supply temperature (K), ECU temperature (K), battery
    /// (V).
    pub scenario_defaults: (f64, f64, f64),
}

fn read(path: &Path) -> Result<String, RunError> {
    std::fs::read_to_string(path).map_err(|e| RunError::Io(format!("{}: {e}", path.display())))
}

/// The model directory's file `<variant>.<suffix>`.
#[must_use]
pub fn model_file(dir: &Path, variant: &str, suffix: &str) -> std::path::PathBuf {
    dir.join(format!("{variant}.{suffix}"))
}

/// Appends the normally closed fault edges of `<variant>.fault-edges.toml` to `model`
/// (faults design, Section 3.1): its `[[restriction]]` tables join the topology and its
/// `[groups.*]` the parameter set. A model without the file is left as it is.
///
/// # Errors
///
/// [`RunError::Io`] for an unreadable file, [`RunError::Spec`] for a malformed one or a
/// group the parameter set already has.
pub fn add_fault_edges(model: &mut EngineModel, dir: &Path) -> Result<(), RunError> {
    let path = model_file(dir, &model.variant, "fault-edges.toml");
    if !path.exists() {
        return Ok(());
    }
    let text = std::fs::read_to_string(&path)?;
    let doc: toml::Table =
        toml::from_str(&text).map_err(|e| RunError::Spec(format!("{}: {e}", path.display())))?;
    let mut edges = toml::Table::new();
    let mut groups = toml::Table::new();
    for (k, v) in doc {
        match k.as_str() {
            "restriction" => {
                edges.insert(k, v);
            }
            "groups" => {
                groups.insert(k, v);
            }
            other => {
                return Err(RunError::Spec(format!(
                    "{}: unknown table {other}",
                    path.display()
                )));
            }
        }
    }
    let ser = |t: &toml::Table| {
        toml::to_string(t).map_err(|e| RunError::Spec(format!("{}: {e}", path.display())))
    };
    model.topology.push('\n');
    model.topology.push_str(&ser(&edges)?);
    model
        .params
        .merge_overlay(&ser(&groups)?)
        .map_err(|e| RunError::Spec(format!("{}: {e}", path.display())))?;
    Ok(())
}

impl EngineIo {
    /// Builds Engine 1's I/O from `model` and the files in its model directory `dir` (the
    /// repository root is `dir/../../../..`) at the controller tick `tick_s` (s).
    ///
    /// # Errors
    ///
    /// [`RunError`] for missing files, parameters or inconsistent tables.
    pub fn build(
        model: &EngineModel,
        dir: &Path,
        variant: &str,
        tick_s: f64,
    ) -> Result<Self, RunError> {
        let root = dir.join("../../../..");
        let io: IoFile = toml::from_str(&read(&model_file(dir, variant, "io.toml"))?)
            .map_err(|e| RunError::Spec(e.to_string()))?;
        let cal: EcuCalibration =
            toml::from_str(&read(&model_file(dir, variant, "ecu-calibration.toml"))?)
                .map_err(|e| RunError::Spec(format!("ecu calibration: {e}")))?;
        let layouts = read(&root.join("data/datalink/j1939-layouts.toml"))?;
        let set_text = read(&model_file(dir, variant, "j1939.toml"))?;
        let tick_ns = libm::round(tick_s * 1e9) as u64;
        let set = MessageSet::parse(&layouts, &set_text, &PUBLISHED, tick_ns)
            .map_err(|e| RunError::Spec(e.to_string()))?;
        let s = |k: &str| model.s("sensor", k).map_err(RunError::from);
        let e = |k: &str| model.s("ecu", k).map_err(RunError::from);
        let sv = |k: &str| model.v("sensor", k).map_err(RunError::from);
        let ev = |k: &str| model.v("ecu", k).map_err(RunError::from);
        let table = |name: &str| -> Result<ThermistorTable, RunError> {
            let t = sv(&format!("{name}_t_k"))?;
            let r = sv(&format!("{name}_r_ohm"))?;
            let pts: Vec<(f64, f64)> = t.into_iter().zip(r).collect();
            ThermistorTable::new(&pts).map_err(|e| RunError::Spec(e.to_string()))
        };
        let (ect, mat) = (table("ect_table")?, table("mat_table")?);
        // The fuel temperature sensor on the pump has its own table (Q1); every thermistor
        // input has the same pull-up (Q3).
        let fuel = table("fuel_table")?;
        let r_pull_up = s("r_pull_up_ohm")?;
        let v_sup = s("supply_volt")?;
        let v_ref = s("v_ref_volt")?;
        let (lo, span) = (s("ratiometric_lo")?, s("ratiometric_span")?);
        let vec_n = |k: &str, v: Vec<f64>, n: usize| -> Result<Vec<f64>, RunError> {
            if v.len() < n {
                return Err(RunError::Spec(format!(
                    "parameter {k}: expected at least {n} elements, got {}",
                    v.len()
                )));
            }
            Ok(v)
        };
        let range = |n: &str| -> Result<(f64, f64), RunError> {
            let key = format!("{n}_range_pa");
            let v = vec_n(&key, sv(&key)?, 2)?;
            Ok((v[0], v[1]))
        };
        let q34 = vec_n(
            "supply_of_rail_map_oil_thr",
            sv("supply_of_rail_map_oil_thr")?,
            4,
        )?;
        let tau = |class: &str| -> Result<f64, RunError> {
            Ok(match class {
                "liquid" => s("tau_liquid_s")?,
                "air" => s("tau_air_s")?,
                "ecu" => s("tau_ecu_s")?,
                "pressure" => s("tau_pressure_s")?,
                "none" => 0.0,
                x => return Err(RunError::Spec(format!("element class {x:?}"))),
            })
        };
        let filter = |class: &str| -> Result<f64, RunError> {
            Ok(match class {
                "temperature" => e("filter_temperature_s")?,
                "pressure" => e("filter_pressure_s")?,
                "throttle" => e("filter_throttle_s")?,
                "none" => 0.0,
                x => return Err(RunError::Spec(format!("filter class {x:?}"))),
            })
        };
        let monitor = |n: usize, chans: &[IoChannel]| -> Result<usize, RunError> {
            chans
                .iter()
                .position(|c| c.id == format!("sup{n}"))
                .ok_or_else(|| RunError::Spec(format!("no monitor sup{n}")))
        };
        let tol_p = s("tolerance_pressure_fs")?;
        let tol_t = vec_n("tolerance_thermistor_k", sv("tolerance_thermistor_k")?, 2)?;
        let mut channels = Vec::new();
        let mut inputs = Vec::new();
        for c in &io.channel {
            // The supply assignment must agree with Q34.
            let q34_supply = match c.id.as_str() {
                "rail_p" => Some(q34[0]),
                "map" => Some(q34[1]),
                "oil_p" => Some(q34[2]),
                "thr" => Some(q34[3]),
                _ => None,
            };
            if let Some(n) = q34_supply
                && (n as usize) != c.supply
            {
                return Err(RunError::Spec(format!(
                    "{}: supply {} in the channel table, {n} in Q34",
                    c.id, c.supply
                )));
            }
            let (transfer, kind, tolerance) = match c.transfer.as_str() {
                t @ ("ect_table" | "mat_table" | "fuel_table") => {
                    let tb = match t {
                        "ect_table" => ect.clone(),
                        "mat_table" => mat.clone(),
                        _ => fuel.clone(),
                    };
                    (
                        Transfer::Thermistor(tb.clone()),
                        InputKind::Thermistor {
                            table: tb,
                            r_pull_up,
                        },
                        Tolerance::Thermistor {
                            at_25: tol_t[0],
                            at_100: tol_t[1],
                        },
                    )
                }
                t @ ("map" | "oil" | "rail" | "bap") => {
                    let (p_min, p_max) = range(t)?;
                    // The rail pressure sensor has its own line (Q5).
                    let (lo, span) = if t == "rail" {
                        (s("rail_ratiometric_lo")?, s("rail_ratiometric_span")?)
                    } else {
                        (lo, span)
                    };
                    let mon = if c.circuit == "internal" {
                        None
                    } else {
                        Some(monitor(c.supply, &io.channel)?)
                    };
                    (
                        Transfer::Ratiometric {
                            p_min,
                            p_max,
                            lo,
                            span,
                        },
                        InputKind::Ratiometric {
                            p_min,
                            p_max,
                            lo,
                            span,
                            monitor: mon,
                        },
                        Tolerance::Uniform(tol_p * (p_max - p_min)),
                    )
                }
                "throttle" => {
                    let (tl, ts) = (s("throttle_lo")?, s("throttle_span")?);
                    (
                        Transfer::Potentiometer { lo: tl, span: ts },
                        InputKind::Potentiometer {
                            lo: tl,
                            span: ts,
                            monitor: monitor(c.supply, &io.channel)?,
                        },
                        Tolerance::None,
                    )
                }
                "wif" => (
                    Transfer::Level {
                        dry_v: s("wif_dry_volt")?,
                        wet_v: s("wif_wet_volt")?,
                    },
                    InputKind::Level,
                    Tolerance::None,
                ),
                "supply_monitor" | "battery_monitor" => {
                    let ratio = if c.transfer == "supply_monitor" {
                        s("monitor_supply_ratio")?
                    } else {
                        s("monitor_battery_ratio")?
                    };
                    (
                        Transfer::Divider { ratio },
                        InputKind::Divider { ratio },
                        Tolerance::None,
                    )
                }
                x => return Err(RunError::Spec(format!("transfer class {x:?}"))),
            };
            let circuit = match c.circuit.as_str() {
                "thermistor" => Circuit {
                    r_pull_up: Some(r_pull_up),
                    r_pull_down: None,
                    r_series: s("r_series_ohm")?,
                    r_source: 0.0,
                    supply: None,
                    internal: false,
                },
                "voltage" => Circuit {
                    r_pull_up: None,
                    r_pull_down: Some(s("r_pull_down_ohm")?),
                    r_series: s("r_series_ohm")?,
                    r_source: s("r_source_ohm")?,
                    supply: (c.supply > 0).then(|| c.supply - 1),
                    internal: false,
                },
                // A voltage input pulled to the reference instead of to ground (the rail
                // pressure input, Q7): an open signal wire reads high.
                "voltage_pull_up" => Circuit {
                    r_pull_up: Some(s("rail_r_pull_up_ohm")?),
                    r_pull_down: None,
                    r_series: s("r_series_ohm")?,
                    r_source: s("r_source_ohm")?,
                    supply: (c.supply > 0).then(|| c.supply - 1),
                    internal: false,
                },
                "internal" => Circuit {
                    r_pull_up: None,
                    r_pull_down: None,
                    r_series: 0.0,
                    r_source: 0.0,
                    supply: None,
                    internal: true,
                },
                x => return Err(RunError::Spec(format!("circuit class {x:?}"))),
            };
            // An internal thermistor (ECU temperature) still sits behind its pull-up.
            let circuit = if c.circuit == "thermistor" && c.pin.is_empty() {
                Circuit {
                    r_series: 0.0,
                    ..circuit
                }
            } else {
                circuit
            };
            channels.push(ChannelSpec {
                id: c.id.clone(),
                location: c.location.clone(),
                tau_s: tau(&c.element)?,
                transfer,
                circuit,
                noise_v: s("noise_volt")?,
                tolerance,
            });
            inputs.push(InputCal {
                id: c.id.clone(),
                spn: c.spn,
                kind,
                tau_filter_s: filter(&c.filter)?,
            });
        }
        let positions = s("crank_positions")? as usize;
        let missing = s("crank_missing")? as usize;
        let notches = s("pump_notches")? as usize;
        let sensors = SensorSpec {
            tick_s,
            adc: Adc {
                bits: s("adc_bits")? as u8,
                v_ref,
                clamp_v: s("clamp_volt")?,
            },
            channels,
            supplies: vec![
                SupplySpec {
                    v_nominal: v_sup,
                    r_out: s("supply_r_out_ohm")?,
                    i_limit: s("supply_i_limit_amp")?,
                };
                3
            ],
            r_supply_wire: s("r_supply_wire_ohm")?,
            r_short: s("r_short_ohm")?,
            crank: WheelSpec::crank(positions, missing),
            pump: WheelSpec::pump(notches),
            phase_period_rad: 4.0 * PI,
            aux: AuxSpec {
                oil_visc_points: [
                    (
                        model.s("crank", "nu_a_m2_per_s")?,
                        model.s("crank", "t_a_k")?,
                    ),
                    (
                        model.s("crank", "nu_b_m2_per_s")?,
                        model.s("crank", "t_b_k")?,
                    ),
                ],
                oil_p_ref_pa: s("oil_p_ref_pa")?,
                oil_n_ref_rad_per_s: model.s("rated", "omega_rad_per_s")?,
                oil_t_ref_k: s("oil_t_ref_k")?,
                oil_p_cap_pa: s("oil_p_cap_pa")?,
                rail_tau_s: s("rail_tau_s")?,
            },
            tolerance_on: false,
            seed: 0,
        };
        let control = controller_params(model, tick_s)?;
        let pair = |k: &str| -> Result<(f64, f64), RunError> {
            let v = vec_n(k, ev(k)?, 2)?;
            Ok((v[0], v[1]))
        };
        let tbl = |k: &str| -> Result<Vec<(f64, f64)>, RunError> {
            Ok(ev(&format!("{k}_omega_rad_per_s"))?
                .into_iter()
                .zip(ev(&format!("{k}_p_pa"))?)
                .collect())
        };
        let ck = vec_n("coolant_k", ev("coolant_k")?, 3)?;
        let mk = vec_n("mat_k", ev("mat_k")?, 3)?;
        let fk = vec_n("fuel_k", ev("fuel_k")?, 2)?;
        let ek = vec_n("ecu_k", ev("ecu_k")?, 2)?;
        let os = vec_n("overspeed_rad_per_s", ev("overspeed_rad_per_s")?, 2)?;
        let protection = match e("protection")? as i64 {
            0 => Protection::None,
            2 => Protection::DerateShutdown,
            _ => Protection::Derate,
        };
        let diag = DiagCal {
            thermistor_v: pair("thermistor_limits_volt")?,
            ratiometric_v: pair("ratiometric_limits_volt")?,
            rail_v: pair("rail_limits_volt")?,
            throttle_frac: pair("throttle_limits")?,
            supply_v: pair("supply_limits_volt")?,
            coolant_k: [ck[0], ck[1], ck[2]],
            mat_k: [mk[0], mk[1], mk[2]],
            fuel_k: [fk[0], fk[1]],
            ecu_k: [ek[0], ek[1]],
            oil_tables: [tbl("oil_moderately_low")?, tbl("oil_extremely_low")?],
            oil_stopped_pa: e("oil_stopped_pa")?,
            bap_range_pa: pair("bap_range_pa")?,
            bap_map_pa: e("bap_map_stopped_pa")?,
            stopped_check_s: e("stopped_check_s")?,
            map_model: (
                e("map_model_diff_pa")?,
                e("map_model_time_s")?,
                e("map_model_steady_per_s")?,
            ),
            rail_mismatch: (e("rail_mismatch_pa")?, e("mature_s")?),
            wif: (e("wif_threshold_volt")?, e("wif_debounce_s")?),
            battery_low: (e("battery_low_volt")?, e("battery_low_s")?),
            overspeed: (os[0], os[1]),
            pump_ref_tol_rad: e("pump_ref_tol_rad")?,
            mature_s: e("mature_s")?,
            heal_s: e("heal_s")?,
            hysteresis: (
                e("hysteresis_k")?,
                e("hysteresis_pa")?,
                e("hysteresis_speed")?,
            ),
            run_enable_s: e("run_enable_s")?,
            defaults: Defaults {
                coolant_k: e("default_coolant_k")?,
                mat_k: e("default_mat_k")?,
                fuel_k: e("default_fuel_k")?,
                bap_pa: e("default_bap_pa")?,
                rail_pa: e("default_rail_pa")?,
            },
            derates: Derates {
                coolant: (e("derate_coolant_16")?, e("derate_coolant_00")?),
                mat: (e("derate_mat_16")?, e("derate_mat_00")?),
                fuel: e("derate_fuel_00")?,
                oil: (e("derate_oil_18")?, e("derate_oil_01")?),
                rail: e("derate_rail")?,
                wif: e("derate_wif")?,
                crank: e("derate_crank")?,
            },
            derate_rate_per_s: e("derate_rate_per_s")?,
            speed_limit_rad_per_s: e("speed_limit_rad_per_s")?,
            shutdown_lead_s: e("shutdown_lead_s")?,
            protection,
        };
        let t_full_load: Vec<(f64, f64)> = {
            let mut v: Vec<(f64, f64)> = full_load(model)?
                .iter()
                .map(|&(w, t, _, _)| (w, t))
                .collect();
            v.push((
                model.s("controller", "low_omega_rad_per_s")?,
                model.s("controller", "low_torque_n_m")?,
            ));
            v.sort_by(|a, b| a.0.total_cmp(&b.0));
            v
        };
        let rs = vec_n(
            "rail_set_speeds_rad_per_s",
            ev("rail_set_speeds_rad_per_s")?,
            2,
        )?;
        if positions <= missing {
            return Err(RunError::Spec(format!(
                "crank_positions ({positions}) must exceed crank_missing ({missing})"
            )));
        }
        if notches == 0 {
            return Err(RunError::Spec("pump_notches must be > 0".into()));
        }
        let ecu = EcuSpec {
            tick_s,
            adc: (v_ref, s("adc_bits")? as u8),
            v_supply_nominal: v_sup,
            inputs,
            speed: SpeedCal {
                crank_positions: positions,
                crank_teeth: positions - missing,
                pump_edges: notches + 1,
                // The extra notch sits half a notch spacing after the reference, at half
                // crank speed: one notch spacing of crank angle (Q14).
                pump_extra_crank_rad: 2.0 * PI / notches as f64,
                firing_order: firing_order(model)?,
            },
            state: StateCal {
                cranking_rad_per_s: e("cranking_rad_per_s")?,
                stopped_rad_per_s: e("stopped_rad_per_s")?,
                running_rad_per_s: e("running_rad_per_s")?,
            },
            diag,
            control,
            est: EstimatorCal {
                t_full_load,
                t_friction: cal
                    .friction_omega_rad_per_s
                    .iter()
                    .copied()
                    .zip(cal.friction_torque_n_m.iter().copied())
                    .collect(),
                t_ref_n_m: e("t_ref_n_m")?,
                map_model: (
                    cal.map_omega_rad_per_s.clone(),
                    cal.map_fuel_fraction.clone(),
                    cal.map_pa.clone(),
                ),
                rho_fuel_kg_per_m3: e("rho_fuel_kg_per_m3")?,
                rho_fuel_t_ref_k: e("rho_fuel_t_ref_k")?,
                rho_fuel_beta_per_k: e("rho_fuel_beta_per_k")?,
            },
            rail: RailCal {
                p_lo_pa: e("rail_set_lo_pa")?,
                p_hi_pa: e("rail_set_hi_pa")?,
                n_lo_rad_per_s: rs[0],
                n_hi_rad_per_s: rs[1],
            },
            totals_start: (0.0, 0.0),
            t_run_start_s: Some(e("run_enable_s")?),
            alarm_levels: Vec::new(),
        };
        let (mut alarms, mut listed) =
            dtc_facts(&dir.join("../facts/ecu.toml"), variant_of(model))?;
        if alarms.is_empty() && listed.is_empty() {
            let (base_alarms, base_listed) = dtc_facts(
                &dir.join("../facts/ecu.toml"),
                esim_bench::model::DEERE.to_string(),
            )?;
            alarms = base_alarms;
            listed = base_listed;
        }
        let mut ecu = ecu;
        ecu.alarm_levels = alarms;
        // 102.02 prints no alarm level: Warning assumed (Q27).
        if !ecu.alarm_levels.iter().any(|a| a.0 == 102 && a.1 == 2) {
            ecu.alarm_levels.push((102, 2, false));
        }
        // Listed codes the simulator does not set (Section 5.3): carried for M5
        // injection at the alarm level recorded in the facts, Warning when no level
        // is recorded.
        let extra_dtcs: Vec<(u32, u8, bool)> = listed
            .into_iter()
            .map(|(spn, fmi)| {
                let stop = ecu
                    .alarm_levels
                    .iter()
                    .any(|a| a.0 == spn && a.1 == fmi && a.2);
                (spn, fmi, stop)
            })
            .collect();
        let cond = model.conditions()?;
        Ok(Self {
            sensors,
            ecu,
            set,
            channels: io.channel,
            extra_dtcs,
            scenario_defaults: (cond.t_fuel_k, cond.t_amb_k, s("battery_volt")?),
        })
    }
}

/// The firing order of the four cylinders (cylinder numbers) from the crank-angle
/// level's firing top dead centres (`ca.tdc_deg`, by cylinder number).
///
/// # Errors
///
/// [`RunError`] for a missing leaf or an engine that is not a four-cylinder engine at
/// equal firing intervals.
fn firing_order(model: &EngineModel) -> Result<[u8; 4], RunError> {
    let tdc = model.v("ca", "tdc_deg")?;
    let mut order = [0u8; 4];
    if tdc.len() != 4 {
        return Err(RunError::Spec(format!(
            "{} cylinders, the segment measurement needs four",
            tdc.len()
        )));
    }
    for (c, &a) in tdc.iter().enumerate() {
        let slot = (a / 180.0).round() as usize;
        if slot >= 4 || (a - 180.0 * slot as f64).abs() > 1e-9 || order[slot] != 0 {
            return Err(RunError::Spec(format!("firing top dead centre {a} deg")));
        }
        order[slot] = (c + 1) as u8;
    }
    Ok(order)
}
