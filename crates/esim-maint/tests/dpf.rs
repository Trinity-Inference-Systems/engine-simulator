//! The IT4 variant's DOC/DPF on its plant: the clean drop held out at both filter sizes,
//! and the ash life at the manufacturer's duty against its 3000 h minimum.

use esim_maint::dpf;
use esim_wear::dpf::{CleanPolicy, simulate_fleet};

/// The filter wall fitted on curve C and the size 3 diameter fitted on curve B give the
/// published clean drops of the other curves within 3 %, except the restricted rating L.
#[test]
fn clean_drops_hold_at_held_out_curves_of_both_sizes() {
    let m = esim_bench::it4::model().expect("model");
    let (_, _, rows) = dpf::clean_check(&m).expect("clean check");
    for r in rows.iter().filter(|r| !r.fitted && r.curve != 'L') {
        let dev = r.model_pa / r.published_pa - 1.0;
        assert!(dev.abs() < 0.03, "curve {}: {:+.1} %", r.curve, 100.0 * dev);
    }
}

/// Under the manufacturer's rated duty with the largest permitted oil ash, the first filter
/// found full is checked against the 3000 h the manufacturer states as the minimum ash
/// service interval. Since the assumption audit the substrate is 8 in long (I11: a 12 in
/// substrate does not fit between the sensor planes of the maker's drawing), two thirds of
/// the former volume, and the worst unit's filter is full at about 2700 h: the check fails
/// and the audit report says so (with the 12 in substrate it was about 4250 h).
#[test]
fn ash_life_at_the_oem_duty_against_the_3000_h_minimum() {
    let m = esim_bench::it4::model().expect("model");
    let (p, _, _) = dpf::clean_check(&m).expect("filter");
    let dir = esim_bench::model::deere_dir();
    let wear = esim_maint::wear_params(&dir, esim_bench::model::DEERE).expect("wear");
    let modes = dpf::duty_modes(&m, wear.duty("oem").expect("oem")).expect("modes");
    let f = simulate_fleet(&p, &modes, CleanPolicy::Never, 40, 6000.0 * 3600.0, 2026);
    let hours = f.min_full_s / 3600.0;
    assert!(
        f.min_full_s < p.service.oem_interval_s && (2400.0..3000.0).contains(&hours),
        "first full {hours} h"
    );
}
