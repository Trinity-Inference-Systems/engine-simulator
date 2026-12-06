//! Control volumes, streams, heat exchangers, thermal network and friction of the
//! mean-value plant.
//!
//! The plant holds the true physical state of the engine. At the mean-value level its
//! volumes are described by conservative states: total mass, burned-gas mass and
//! internal energy, from which pressure, temperature and burned-gas fraction follow
//! ([`ControlVolume`]). Components exchange gas through streams that carry the
//! properties of the side they come from ([`Stream`], [`restriction_stream`]), and the
//! rates of change of a volume are assembled from those streams plus heat transfer
//! ([`VolumeRate`]). With the `h = u + R T` energy pairing of `esim-thermo`, mass,
//! burned-gas mass and energy are conserved to rounding error by any integrator.
//!
//! ```
//! use esim_plant::{ControlVolume, restriction_stream};
//! use esim_flow::Orifice;
//! use esim_thermo::{DryAir, Fuel, WorkingGas};
//!
//! let gas = WorkingGas::new(DryAir::standard().mixture(), &Fuel::new(1.8, 0.0).unwrap())
//!     .unwrap();
//! let cv = ControlVolume::new(1.0e-3).unwrap();
//! let s = cv.state(&gas, 2.0e5, 400.0, 0.2).unwrap();
//! let pt = cv.point(&gas, &s, 400.0).unwrap();
//! assert!((pt.p_pa - 2.0e5).abs() / 2.0e5 < 1e-12);
//!
//! // Gas leaves the volume through an orifice into a lower-pressure reservoir.
//! let orifice = Orifice::new(1.0e-5, 0.85).unwrap();
//! let reservoir = cv.point(&gas, &cv.state(&gas, 1.0e5, 300.0, 0.0).unwrap(), 300.0).unwrap();
//! let stream = restriction_stream(&orifice, &pt, &reservoir);
//! assert!(stream.mdot_kg_per_s > 0.0);
//! ```
//!
//! Alongside the volumes, the plant holds the thermal side of the engine
//! ([`HeatExchanger`] cores for the charge air cooler, EGR cooler, oil cooler and
//! radiator; [`WallNode`] and [`segment_stream`] for exhaust-side heat loss; the
//! [`ThermalNetwork`] of metal, coolant, oil, thermostat, radiator and fan; and
//! [`Friction`] with the Chen–Flynn mean effective pressure, the ASTM D341 oil
//! viscosity line and the accessory and motoring laws). Degrading states — fouling,
//! deposits, wear, pump and thermostat drift — enter as plain parameters that the
//! degradation layer writes between segments. The [`CylinderBank`] is the mean-value
//! cylinder edge of the air path and [`Crankshaft`] with the [`Load`] models the crank
//! side of the plant.

mod aftertreatment;
mod crank;
mod cylinder;
mod error;
mod friction;
mod heat_exchanger;
mod icp;
mod liquids;
mod thermal;
pub mod turbo;
mod volume;
mod wall;

pub use aftertreatment::{
    AftertreatmentEnergy, AftertreatmentInputs, AftertreatmentOutputs, AftertreatmentParams,
    AftertreatmentState, DocParams, DpfParams, NH3_PER_DEF_KG, ScrParams, Y_O2_AIR,
    dpf_area_factor, eval as eval_aftertreatment, step_rk4 as step_aftertreatment,
};
pub use crank::{
    CrankTorques, Crankshaft, GRAVITY_M_PER_S2, Load, LoadInputs, OMEGA_EPS_RAD_PER_S, VehicleLoad,
};
pub use cylinder::{
    CombustionEfficiency, CylinderBank, CylinderError, CylinderInputs, CylinderOutput,
    CylinderParams, CylinderWear, ExhaustClosure, FuelData, Geometry, IndicatedEfficiency,
    PeakPressure, Pumping, VolumetricEfficiency, WALL_FLOW_EPS, WallHeat, charge_heating_eta_t,
    residual_eta_p, wall_flow_factor,
};

pub use error::PlantError;
pub use friction::{
    ChenFlynn, Fan, Friction, FrictionError, FrictionWear, LiuPolynomial, MotoringPoint,
    ViscosityCorrection, WaterPump, brake_torque_nm, omega_rad_per_s, power_from_mep_w,
};
pub use heat_exchanger::{
    Arrangement, CooledStream, DesignPoint, EGR_DEPOSIT_CONDUCTIVITY_W_PER_M_K, FILM_FLOW_EPS,
    FilmConductance, Fouling, HeatExchanger, HeatExchangerError, Inlet, Side, cool_stream,
    effective_area_from_dp, effectiveness, egr_deposit_flow_area_m2, egr_deposit_fouling_r_k_per_w,
    gas_capacity_rate_w_per_k, ntu_for_effectiveness,
};
pub use icp::{IcpError, IcpFlows, IcpParams, delivered_fuel_kg};
pub use liquids::{
    COOLANT_GLYCOL_MASS_PERCENT, Coolant, JOULES_PER_CALORIE_GRAM_KELVIN, LiquidError, Walther,
};
pub use thermal::{
    HeatFlows, LedgerPowers, ThermalError, ThermalInputs, ThermalNetwork, ThermalNetworkParams,
    ThermalState, ThermalWear, Thermostat,
};
pub use turbo::{
    Causality, CharPoint, Compressor, CompressorMap, CompressorOutput, CompressorRegion,
    CompressorScale, CompressorTableData, CubicEfficiency, EllipseCompressor, EllipseParams,
    IsentropicModel, MapReference, NozzleTurbine, OMEGA_ETA_RAD_PER_S_K05,
    OMEGA_FLOW_RAD_PER_S_K05, QuadraticEfficiency, Shaft, ShaftRate, SpeedFunctions,
    TableCompressor, TableTurbine, TableTurbineData, Turbine, TurbineEfficiency, TurbineMap,
    TurbineOutput, TurbineScale, TurboError, VgtArea, Wastegate, omega_corr_from, omega_from_corr,
    w_corr_from_w, w_from_w_corr,
};
pub use volume::{ControlVolume, GasPoint, Stream, VolumeRate, VolumeState, restriction_stream};
pub use wall::{STEFAN_BOLTZMANN_W_PER_M2_K4, WallNode, segment_stream};
