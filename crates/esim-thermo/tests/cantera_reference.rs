//! Agreement with Cantera, the independent reference implementation.
//!
//! The fixtures in `tests/fixtures/` are written by `uv run esim-ref thermo` from the same
//! stored data file as `src/nasa7_data.rs`: species properties evaluated by Cantera, and
//! air and combustion-product compositions from an atom balance implemented separately in
//! Python, with their properties evaluated by Cantera.

use esim_thermo::{DryAir, Fuel, Mixture, N_SPECIES, Species, Stoichiometry, T_REF_K, humid_air};

/// Rows of a fixture as (header, values) pairs, keyed by column name.
fn read_fixture(name: &str) -> Vec<Vec<(String, String)>> {
    let path = format!("{}/tests/fixtures/{name}", env!("CARGO_MANIFEST_DIR"));
    let text = std::fs::read_to_string(&path).unwrap_or_else(|e| panic!("{path}: {e}"));
    let mut lines = text.lines();
    let header: Vec<String> = lines
        .next()
        .unwrap()
        .split(',')
        .map(str::to_owned)
        .collect();
    lines
        .filter(|line| !line.is_empty())
        .map(|line| {
            header
                .iter()
                .cloned()
                .zip(line.split(',').map(str::to_owned))
                .collect()
        })
        .collect()
}

fn field<'a>(row: &'a [(String, String)], name: &str) -> &'a str {
    &row.iter()
        .find(|(k, _)| k == name)
        .unwrap_or_else(|| panic!("no column {name}"))
        .1
}

fn number(row: &[(String, String)], name: &str) -> f64 {
    field(row, name)
        .parse()
        .unwrap_or_else(|e| panic!("{name}: {e}"))
}

fn species(name: &str) -> Species {
    *Species::ALL
        .iter()
        .find(|s| s.name().eq_ignore_ascii_case(name))
        .unwrap_or_else(|| panic!("unknown species {name}"))
}

fn assert_close(what: &str, got: f64, want: f64, rel: f64) {
    let err = (got - want).abs() / want.abs().max(1.0);
    assert!(
        err <= rel,
        "{what}: got {got}, want {want}, relative error {err:e}"
    );
}

#[test]
fn species_polynomials_match_cantera() {
    let rows = read_fixture("species.csv");
    assert!(rows.len() >= 5 * 30);
    for row in &rows {
        let s = species(field(row, "species"));
        let t = number(row, "t_k");
        let poly = s.polynomials();
        let what = |q: &str| format!("{} {q} at {t} K", s.name());
        assert_close(
            &what("cp/R"),
            poly.cp_over_r(t),
            number(row, "cp_over_r"),
            1e-13,
        );
        assert_close(
            &what("h/RT"),
            poly.h_over_rt(t),
            number(row, "h_over_rt"),
            1e-12,
        );
        assert_close(
            &what("s/R"),
            poly.s_over_r(t),
            number(row, "s_over_r"),
            1e-13,
        );
        assert_close(
            &what("molar mass"),
            s.molar_mass_kg_per_mol(),
            number(row, "molar_mass_kg_per_mol"),
            1e-14,
        );
    }
}

/// Builds the mixture of a composition-fixture case through the public API.
fn case_mixture(row: &[(String, String)]) -> (Mixture, Option<f64>) {
    let air = humid_air(&DryAir::standard(), number(row, "humidity_ratio")).unwrap();
    let h_per_c = number(row, "h_per_c");
    if h_per_c == 0.0 {
        return (air, None);
    }
    let stoichiometry = Stoichiometry::new(&air, &Fuel::new(h_per_c, 0.0).unwrap()).unwrap();
    (stoichiometry.products, Some(stoichiometry.afr))
}

#[test]
fn compositions_match_independent_atom_balance() {
    let rows = read_fixture("compositions.csv");
    assert_eq!(rows.len(), 4);
    for row in &rows {
        let case = field(row, "case");
        let (mixture, afr) = case_mixture(row);
        let y = mixture.mass_fractions();
        for (i, s) in Species::ALL.iter().enumerate().take(N_SPECIES) {
            let want = number(row, &format!("y_{}", s.name().to_uppercase()));
            assert!(
                (y[i] - want).abs() < 1e-14,
                "{case} y_{}: {} vs {want}",
                s.name(),
                y[i]
            );
        }
        if let Some(afr) = afr {
            assert_close(&format!("{case} afr"), afr, number(row, "afr"), 1e-14);
        }
    }
}

#[test]
fn mixture_properties_match_cantera() {
    let cases: Vec<_> = read_fixture("compositions.csv")
        .iter()
        .map(|row| (field(row, "case").to_owned(), case_mixture(row).0))
        .collect();
    let rows = read_fixture("mixtures.csv");
    assert!(rows.len() >= 4 * 30);
    for row in &rows {
        let case = field(row, "case");
        let mixture = &cases.iter().find(|(name, _)| name == case).unwrap().1;
        let t = number(row, "t_k");
        let what = |q: &str| format!("{case} {q} at {t} K");
        assert_close(
            &what("cp"),
            mixture.cp_j_per_kg_k(t),
            number(row, "cp_j_per_kg_k"),
            1e-13,
        );
        assert_close(
            &what("gamma"),
            mixture.gamma(t),
            number(row, "gamma"),
            1e-13,
        );
        // Cantera's sensible enthalpy is zero at T_REF; ours is R T_REF there. Both sides
        // subtract absolute enthalpies of up to 1e7 J/kg, so each carries a cancellation
        // error of a few 1e-9 J/kg on top of the relative agreement.
        let h = mixture.h_j_per_kg(t) - mixture.r_j_per_kg_k() * T_REF_K;
        let h_want = number(row, "h_sensible_j_per_kg");
        assert!(
            (h - h_want).abs() <= 1e-12 * h_want.abs() + 1e-8,
            "{}: got {h}, want {h_want}",
            what("h_sensible")
        );
        assert_close(
            &what("s at 1 bar"),
            mixture.s_j_per_kg_k(t, 1.0e5),
            number(row, "s_j_per_kg_k_1bar"),
            1e-12,
        );
    }
}
