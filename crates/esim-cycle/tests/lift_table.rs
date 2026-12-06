//! The tabulated valve lift shape (crank-angle design, Section 3): construction checks, the
//! analytic `sin²` law unchanged, and a table sampling the `sin²` curve reproducing it
//! within the interpolation error.

use std::f64::consts::PI;

use esim_cycle::{LIFT_SHAPE_MAX_POINTS, LiftLaw, LiftShape, Valve, ValveSpec};

/// An intake valve opening at 350 and closing at 580 deg after firing top dead centre.
fn spec(lift: LiftLaw) -> ValveSpec {
    ValveSpec {
        d_m: 0.0466,
        l_max_m: 0.00842,
        cd: 0.5,
        open_deg: 350.0,
        close_deg: 580.0,
        lift,
    }
}

/// `n` samples of `sin²(π x)` at `x = k/(n − 1)`, with the ends exactly zero and the peak
/// exactly one (odd `n` puts a sample on the peak).
fn sin2_samples(n: usize) -> Vec<f64> {
    (0..n)
        .map(|k| {
            if k == 0 || k == n - 1 {
                0.0
            } else if 2 * k == n - 1 {
                1.0
            } else {
                let s = (PI * k as f64 / (n - 1) as f64).sin();
                s * s
            }
        })
        .collect()
}

/// The analytic law gives `L_max sin²(π φ / Δ)` bit for bit, as before the table option.
#[test]
fn analytic_law_is_unchanged() {
    let v = Valve::new(&spec(LiftLaw::Sin2)).unwrap();
    // Opening and duration as the valve forms them.
    let open = esim_cycle::wrap_cycle(350.0_f64.to_radians());
    let dur = esim_cycle::wrap_cycle(580.0_f64.to_radians() - open);
    for k in 0..=1000 {
        let theta = open + dur * f64::from(k) / 1000.0;
        let phi = esim_cycle::wrap_cycle(theta - v.open_rad());
        let expected = if phi < dur {
            let s = libm::sin(PI * phi / dur);
            0.00842 * s * s
        } else {
            0.0
        };
        assert_eq!(v.lift_m(theta).to_bits(), expected.to_bits(), "k {k}");
    }
}

/// A table sampling `sin²` at 33 and at 129 points reproduces the analytic lift to within
/// the interpolation error, which falls at least with the square of the spacing; the
/// lift is zero outside the open duration and at the events.
#[test]
fn table_sampling_sin2_reproduces_it() {
    let analytic = Valve::new(&spec(LiftLaw::Sin2)).unwrap();
    let (open, dur) = (350.0_f64.to_radians(), 230.0_f64.to_radians());
    let worst = |n: usize| {
        let shape = LiftShape::new(&sin2_samples(n)).unwrap();
        let v = Valve::new(&spec(LiftLaw::Table(shape))).unwrap();
        assert_eq!(v.lift_m(open), 0.0);
        assert_eq!(v.lift_m(open - 0.01), 0.0);
        assert_eq!(v.lift_m(open + dur + 0.01), 0.0);
        (0..=4000)
            .map(|k| {
                let theta = open + dur * f64::from(k) / 4000.0;
                (v.lift_m(theta) - analytic.lift_m(theta)).abs() / 0.00842
            })
            .fold(0.0, f64::max)
    };
    let (coarse, fine) = (worst(33), worst(LIFT_SHAPE_MAX_POINTS));
    assert!(coarse < 2.0e-3, "33 points: {coarse}");
    assert!(fine < 1.0e-4, "129 points: {fine}");
    // Spacing ratio 4: at least the second power.
    assert!(fine < coarse / 12.0, "{coarse} -> {fine}");
}

/// The interpolant of monotone samples is monotone and never negative, also for a shape
/// with a flat top and steep flanks.
#[test]
fn interpolant_is_monotone_and_non_negative() {
    let s = [0.0, 0.02, 0.4, 1.0, 1.0, 1.0, 0.4, 0.02, 0.0];
    let shape = LiftShape::new(&s).unwrap();
    let mut prev = 0.0;
    for k in 0..=400 {
        let x = f64::from(k) / 800.0;
        let y = shape.at(x);
        assert!(
            y >= prev && (0.0..=1.0).contains(&y),
            "x {x}: {y} after {prev}"
        );
        prev = y;
    }
    for k in 400..=800 {
        let x = f64::from(k) / 800.0;
        let y = shape.at(x);
        assert!(y <= prev + 1e-15 && y >= 0.0, "x {x}: {y} after {prev}");
        prev = y;
    }
}

/// Tables that cannot be a lift shape are refused: too few points, open at an event, a
/// peak other than one, a sample outside [0, 1].
#[test]
fn invalid_tables_are_refused() {
    assert!(LiftShape::new(&[0.0, 1.0]).is_err());
    assert!(LiftShape::new(&[0.1, 1.0, 0.0]).is_err());
    assert!(LiftShape::new(&[0.0, 0.9, 0.0]).is_err());
    assert!(LiftShape::new(&[0.0, 1.0, 1.2, 0.0]).is_err());
    assert!(LiftShape::new(&vec![0.0; LIFT_SHAPE_MAX_POINTS + 1]).is_err());
}
