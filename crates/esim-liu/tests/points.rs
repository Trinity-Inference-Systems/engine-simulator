//! Acceptance test 1: the 1386 operating points of `points.csv`.
//!
//! Every derivative, constraint and signal of the Octave evaluation of the
//! original `liuDiesel2.m` must be reproduced within relative 1e-9, plus an
//! absolute floor of 1e-12 times the column's largest magnitude for values
//! near zero.

use esim_liu::{Inputs, Params, Signals, evaluate};

const REL_TOL: f64 = 1.0e-9;
const ABS_FLOOR: f64 = 1.0e-12;

const EXPECTED_HEADER: [&str; 67] = [
    "p_c",
    "p_im",
    "p_em",
    "w_tc",
    "u_f",
    "u_thr",
    "u_wg",
    "N_ice",
    "dp_c",
    "dp_im",
    "dp_em",
    "dw_tc",
    "c1",
    "c2",
    "c3",
    "c4",
    "c5",
    "c6",
    "c7",
    "c8",
    "c9",
    "c10",
    "c11",
    "c12",
    "c13",
    "s_p_c",
    "s_W_thr",
    "s_u_thr",
    "s_Pi_thr",
    "s_p_im",
    "s_W_cyl",
    "s_N_ice",
    "s_M_ice",
    "s_P_ice",
    "s_u_f",
    "s_W_f",
    "s_Lambda",
    "s_phi",
    "s_M_fric",
    "s_M_pump",
    "s_M_ig",
    "s_BMEP",
    "s_IMEP",
    "s_PMEP",
    "s_FMEP",
    "s_gamma_cyl",
    "s_eta_otto",
    "s_eta_inj",
    "s_eta_ig",
    "s_p_em",
    "s_T_em",
    "s_T_e",
    "s_w_t",
    "s_N_t",
    "s_eta_tm",
    "s_W_wg",
    "s_u_wg",
    "s_W_t",
    "s_T_turb",
    "s_T_exhaust",
    "s_P_turb_eta_tm",
    "s_W_delta",
    "s_Pi_c",
    "s_W_c",
    "s_eta_c",
    "s_T_c",
    "s_P_c",
];

/// Map a `s_<name>` column header to the corresponding [`Signals`] field.
fn signal_value(s: &Signals, column: &str) -> f64 {
    match column {
        "s_p_c" => s.p_c,
        "s_W_thr" => s.w_thr,
        "s_u_thr" => s.u_thr,
        "s_Pi_thr" => s.pi_thr,
        "s_p_im" => s.p_im,
        "s_W_cyl" => s.w_cyl,
        "s_N_ice" => s.n_ice,
        "s_M_ice" => s.m_ice,
        "s_P_ice" => s.p_ice,
        "s_u_f" => s.u_f,
        "s_W_f" => s.w_f,
        "s_Lambda" => s.lambda,
        "s_phi" => s.phi,
        "s_M_fric" => s.m_fric,
        "s_M_pump" => s.m_pump,
        "s_M_ig" => s.m_ig,
        "s_BMEP" => s.bmep,
        "s_IMEP" => s.imep,
        "s_PMEP" => s.pmep,
        "s_FMEP" => s.fmep,
        "s_gamma_cyl" => s.gamma_cyl,
        "s_eta_otto" => s.eta_otto,
        "s_eta_inj" => s.eta_inj,
        "s_eta_ig" => s.eta_ig,
        "s_p_em" => s.p_em,
        "s_T_em" => s.t_em,
        "s_T_e" => s.t_e,
        "s_w_t" => s.w_tc,
        "s_N_t" => s.n_t,
        "s_eta_tm" => s.eta_tm,
        "s_W_wg" => s.w_wg,
        "s_u_wg" => s.u_wg,
        "s_W_t" => s.w_t,
        "s_T_turb" => s.t_turb,
        "s_T_exhaust" => s.t_exhaust,
        "s_P_turb_eta_tm" => s.p_turb_eta_tm,
        "s_W_delta" => s.w_delta,
        "s_Pi_c" => s.pi_c,
        "s_W_c" => s.w_c,
        "s_eta_c" => s.eta_c,
        "s_T_c" => s.t_c,
        "s_P_c" => s.pwr_c,
        other => panic!("unknown signal column {other:?}"),
    }
}

#[test]
fn points_match_octave() {
    let params = Params::from_json(include_str!("fixtures/ice_param.json")).unwrap();

    let mut lines = include_str!("fixtures/points.csv").lines();
    let header: Vec<&str> = lines.next().expect("header line").split(',').collect();
    assert_eq!(header, EXPECTED_HEADER, "unexpected points.csv header");

    let rows: Vec<Vec<f64>> = lines
        .map(|line| {
            line.split(',')
                .map(|v| {
                    v.parse::<f64>()
                        .unwrap_or_else(|e| panic!("bad value {v:?}: {e}"))
                })
                .collect()
        })
        .collect();
    assert_eq!(rows.len(), 1386, "expected 1386 operating points");

    // Per-column largest magnitude, for the absolute tolerance floor.
    let mut col_max = vec![0.0f64; header.len()];
    for row in &rows {
        assert_eq!(row.len(), header.len());
        for (j, &v) in row.iter().enumerate() {
            col_max[j] = col_max[j].max(v.abs());
        }
    }

    for (i, row) in rows.iter().enumerate() {
        let u = Inputs {
            u_f_mg_per_cycle: row[4],
            u_thr: row[5],
            u_wg: row[6],
        };
        let out = evaluate(&[row[0], row[1], row[2], row[3]], &u, row[7], &params);

        let check = |name: &str, j: usize, got: f64, expected: f64| {
            assert!(
                got.is_finite(),
                "row {i} column {name}: got {got}, not finite"
            );
            let tol = REL_TOL * expected.abs() + ABS_FLOOR * col_max[j];
            assert!(
                (got - expected).abs() <= tol,
                "row {i} column {name}: got {got:?}, octave {expected:?}, tol {tol:?}"
            );
        };

        for j in 0..4 {
            check(header[8 + j], 8 + j, out.dx[j], row[8 + j]);
        }
        for j in 0..13 {
            check(header[12 + j], 12 + j, out.constraints[j], row[12 + j]);
        }
        for j in 0..42 {
            let name = header[25 + j];
            check(name, 25 + j, signal_value(&out.signals, name), row[25 + j]);
        }
    }
}
