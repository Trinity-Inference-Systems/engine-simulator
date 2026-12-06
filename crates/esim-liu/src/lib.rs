//! Rust port of LiU Diesel 2, the open mean-value model of a Scania 13 L diesel engine.
//!
//! LiU Diesel 2 is Copyright 2018 Kristoffer Ekberg, Viktor Leek and Lars Eriksson; its
//! compressor model is LiU_CPgui, Copyright 2017 Xavier Llamas. Both are free software under
//! the GNU Lesser General Public License, version 3 or later, and so is this port. Sources:
//! the model release (record `liu-diesel2-software-2018`) and its paper (record
//! `liu-ekberg-2018-sne-open-mvem-hd-diesel`).
//! # Model
//!
//! [`evaluate`] is the four-state mean-value model in one call: it maps a
//! state `[p_c, p_im, p_em, w_tc]`, control inputs and engine speed to state
//! derivatives, thirteen constraints and the full signal set, matching the
//! original Matlab `liuDiesel2.m` to within floating-point tolerance.
//! [`LiuDiesel2`] wraps the same evaluation as an [`esim_solve::OdeSystem`]
//! for time-domain simulation.
//!
//! ```
//! use esim_liu::{evaluate, Inputs, Params};
//!
//! let p = Params::from_json(include_str!("../tests/fixtures/ice_param.json")).unwrap();
//! let u = Inputs { u_f_mg_per_cycle: 100.0, u_thr: 0.5, u_wg: 0.2 };
//! let out = evaluate(&[1.6e5, 1.55e5, 1.8e5, 6000.0], &u, 1200.0, &p);
//! assert!(out.dx.iter().all(|d| d.is_finite()));
//! ```

mod compressor;
mod cylinder;
mod misc;
mod model;
mod params;
mod throttle;
mod turbine;

pub use crate::model::{Inputs, LiuDiesel2, Output, Signals, evaluate};
pub use crate::params::{Comp, Constr, Params, Throttle, Turb, Wastegate};
