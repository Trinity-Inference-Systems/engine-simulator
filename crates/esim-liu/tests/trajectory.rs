//! Acceptance test 2: the 10 s trajectory of `trajectory.csv`.
//!
//! The fixture records every 10th step of a fixed-step RK4 run with
//! `h = 1e-3 s` over 10 s, inputs piecewise constant and evaluated at the
//! start of each step. Reproduce it with [`esim_solve::Rk4`] and the same
//! input schedule; every recorded state must agree within relative 1e-8.

use esim_liu::{Inputs, LiuDiesel2, Params};
use esim_solve::Rk4;

const STEP: f64 = 1.0e-3;
const STEPS: usize = 10_000;
const STRIDE: usize = 10;
const REL_TOL: f64 = 1.0e-8;

/// The input schedule of the fixture driver: piecewise constant, each piece
/// starting at the given time.
fn inputs_at(t: f64) -> Inputs {
    let mut u_f = 100.0;
    if t >= 2.0 {
        u_f = 180.0;
    }
    let mut u_thr = 1.0;
    if t >= 7.0 {
        u_thr = 0.6;
    }
    let mut u_wg = 0.3;
    if t >= 5.0 {
        u_wg = 0.1;
    }
    Inputs {
        u_f_mg_per_cycle: u_f,
        u_thr,
        u_wg,
    }
}

fn speed_at(t: f64) -> f64 {
    if t >= 8.0 { 1500.0 } else { 1200.0 }
}

#[test]
fn trajectory_matches_octave() {
    let params = Params::from_json(include_str!("fixtures/ice_param.json")).unwrap();

    let mut lines = include_str!("fixtures/trajectory.csv").lines();
    let header: Vec<&str> = lines.next().expect("header line").split(',').collect();
    assert_eq!(
        header,
        [
            "t", "p_c", "p_im", "p_em", "w_tc", "u_f", "u_thr", "u_wg", "N_ice"
        ],
        "unexpected trajectory.csv header"
    );
    let rows: Vec<[f64; 9]> = lines
        .map(|line| {
            line.split(',')
                .map(|v| {
                    v.parse::<f64>()
                        .unwrap_or_else(|e| panic!("bad value {v:?}: {e}"))
                })
                .collect::<Vec<f64>>()
                .try_into()
                .unwrap()
        })
        .collect();
    assert_eq!(rows.len(), (STEPS / STRIDE) + 1, "expected 1001 rows");

    let mut sys = LiuDiesel2 {
        params,
        inputs: inputs_at(0.0),
        n_ice_rpm: speed_at(0.0),
    };
    let mut rk = Rk4::new(4);
    let mut y = [1.6e5, 1.55e5, 1.8e5, 6000.0];

    for k in 0..=STEPS {
        // Octave computes t = k * h; the same product in IEEE arithmetic.
        let t = k as f64 * STEP;
        sys.inputs = inputs_at(t);
        sys.n_ice_rpm = speed_at(t);

        if k % STRIDE == 0 {
            let row = rows[k / STRIDE];
            assert!(
                (row[0] - t).abs() <= 1.0e-12,
                "row {} time: recorded {}, computed {t:?}",
                k / STRIDE,
                row[0]
            );
            // The recorded inputs and speed must be the schedule's.
            assert!((row[5] - sys.inputs.u_f_mg_per_cycle).abs() <= 1.0e-12);
            assert!((row[6] - sys.inputs.u_thr).abs() <= 1.0e-12);
            assert!((row[7] - sys.inputs.u_wg).abs() <= 1.0e-12);
            assert!((row[8] - sys.n_ice_rpm).abs() <= 1.0e-12);
            for j in 0..4 {
                let (got, expected) = (y[j], row[1 + j]);
                assert!(
                    (got - expected).abs() <= REL_TOL * expected.abs(),
                    "state {j} at t = {t:?}: got {got:?}, octave {expected:?}"
                );
            }
        }

        if k == STEPS {
            break;
        }
        rk.step(&mut sys, t, &mut y, STEP);
    }
}
