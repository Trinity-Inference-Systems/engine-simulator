//! Physics tests of the control-volume module: the round trip between thermodynamic
//! and conservative states, the exact open-system energy balance of filling and
//! blowdown, isentropic expansion of the gas that stays in a blowing-down vessel,
//! closed-system conservation and equalisation, heating, and input validation.

use esim_flow::Orifice;
use esim_plant::{
    ControlVolume, GasPoint, PlantError, Stream, VolumeRate, VolumeState, restriction_stream,
};
use esim_solve::{OdeSystem, Rk4};
use esim_thermo::{DryAir, Fuel, ThermoError, WorkingGas};

/// Standard dry air burning diesel C H_1.8 O_0: the working gas of every test.
fn working_gas() -> WorkingGas {
    let air = DryAir::standard().mixture();
    let fuel = Fuel::new(1.8, 0.0).unwrap();
    WorkingGas::new(air, &fuel).unwrap()
}

/// A constant gas point at (p, T, f), built directly from the gas properties; used for
/// reservoirs that do not change.
fn constant_point(gas: &WorkingGas, p_pa: f64, t_k: f64, f: f64) -> GasPoint {
    let r_j_per_kg_k = gas.r_j_per_kg_k(f);
    GasPoint {
        p_pa,
        t_k,
        f,
        r_j_per_kg_k,
        cp_j_per_kg_k: gas.cp_j_per_kg_k(t_k, f),
        gamma: gas.gamma(t_k, f),
        h_j_per_kg: gas.h_j_per_kg(t_k, f),
        rho_kg_per_m3: p_pa / (r_j_per_kg_k * t_k),
    }
}

/// One control volume exchanging gas with a constant reservoir through an orifice;
/// the state is `y = [m, m_b, U]`.
struct ReservoirSystem<'a> {
    gas: &'a WorkingGas,
    cv: ControlVolume,
    orifice: &'a Orifice,
    reservoir: GasPoint,
    t_guess_k: f64,
}

impl OdeSystem for ReservoirSystem<'_> {
    fn dim(&self) -> usize {
        3
    }

    fn rhs(&mut self, _t: f64, y: &[f64], dydt: &mut [f64]) {
        let s = VolumeState {
            m_kg: y[0],
            m_b_kg: y[1],
            u_j: y[2],
        };
        let pt = self.cv.point(self.gas, &s, self.t_guess_k).unwrap();
        let stream = restriction_stream(self.orifice, &pt, &self.reservoir);
        let mut rate = VolumeRate::default();
        rate.add_outflow(&stream);
        dydt[0] = rate.m_kg_per_s;
        dydt[1] = rate.m_b_kg_per_s;
        dydt[2] = rate.u_w;
    }
}

/// Integrates the system with RK4 until the vessel pressure reaches `p_stop`, checking
/// the exact balance `U - U0 = h0 (m - m0)` at every step. Returns the final
/// conservative state, its gas point, and the worst relative balance error.
fn integrate_against_reservoir(
    sys: &mut ReservoirSystem<'_>,
    cv: &ControlVolume,
    s0: VolumeState,
    dt: f64,
    p_stop: f64,
) -> (VolumeState, GasPoint, f64) {
    let h0 = sys.reservoir.h_j_per_kg;
    let t_guess_k = sys.t_guess_k;
    let mut rk = Rk4::new(3);
    let mut y = [s0.m_kg, s0.m_b_kg, s0.u_j];
    let mut t = 0.0;
    let mut worst: f64 = 0.0;
    while t < 5.0 {
        rk.step(sys, t, &mut y, dt);
        t += dt;
        let du = y[2] - s0.u_j;
        worst = worst.max((du - h0 * (y[0] - s0.m_kg)).abs() / du.abs());
        let s = VolumeState {
            m_kg: y[0],
            m_b_kg: y[1],
            u_j: y[2],
        };
        let pt = cv.point(sys.gas, &s, t_guess_k).unwrap();
        if pt.p_pa >= p_stop {
            return (s, pt, worst);
        }
    }
    panic!("pressure did not reach {p_stop} Pa");
}

/// Round trip `state` then `point`: pressure, temperature and burned-gas fraction come
/// back from the conservative state `(m, m_b, U)` because `m = p V / (R T)` and
/// `U = m u(T, f)` invert exactly through the ideal-gas relations and the Newton solve
/// of `u(T, f) = U / m`; checked over 250 K to 2500 K and f in {0, 0.3, 1}.
#[test]
fn state_point_round_trip() {
    let gas = working_gas();
    let cv = ControlVolume::new(2.5e-3).unwrap();
    let p_pa = 3.0e5;
    let mut worst_p: f64 = 0.0;
    let mut worst_t: f64 = 0.0;
    let mut worst_f: f64 = 0.0;
    let mut t_k = 250.0;
    while t_k <= 2500.0 {
        for &f in &[0.0, 0.3, 1.0] {
            let s = cv.state(&gas, p_pa, t_k, f).unwrap();
            let pt = cv.point(&gas, &s, t_k).unwrap();
            worst_p = worst_p.max((pt.p_pa - p_pa).abs() / p_pa);
            worst_t = worst_t.max((pt.t_k - t_k).abs() / t_k);
            worst_f = worst_f.max(if f > 0.0 {
                (pt.f - f).abs() / f
            } else {
                pt.f.abs()
            });
        }
        t_k *= 1.3;
    }
    assert!(worst_p < 1.0e-12, "worst pressure error {worst_p}");
    assert!(worst_t < 1.0e-12, "worst temperature error {worst_t}");
    assert!(worst_f < 1.0e-12, "worst fraction error {worst_f}");
}

/// Adiabatic filling of a volume from a constant reservoir through an orifice. The
/// stream enthalpy `h0` is constant, so `dU/dt = h0 dm/dt` at every RK4 stage and the
/// balance `U - U0 = h0 (m - m0)` holds at every step to rounding error, independent of
/// the integrator. The final temperature follows from `u(T) = (U0 + h0 (m - m0)) / m`;
/// with the initial mass 1e-6 of the final mass the fill approaches the evacuated
/// vessel result `u(Tf) = h0`, about 419 K for air from a 300 K reservoir.
#[test]
fn filling_from_a_reservoir() {
    let gas = working_gas();
    let cv = ControlVolume::new(1.0e-3).unwrap();
    let orifice = Orifice::new(1.0e-4, 0.85).unwrap();
    let reservoir = constant_point(&gas, 2.0e5, 300.0, 0.0);
    let h0 = reservoir.h_j_per_kg;
    let p_stop = 0.999 * reservoir.p_pa;
    let dt = 1.0e-5;
    let mut sys = ReservoirSystem {
        gas: &gas,
        cv,
        orifice: &orifice,
        reservoir,
        t_guess_k: 300.0,
    };

    // Fill from 1 L at 1e3 Pa, 300 K, f = 0.
    let s0 = cv.state(&gas, 1.0e3, 300.0, 0.0).unwrap();
    let (s_end, pt_end, worst_balance) = integrate_against_reservoir(&mut sys, &cv, s0, dt, p_stop);
    assert!(
        worst_balance < 1.0e-12,
        "energy balance error {worst_balance}"
    );
    assert!(pt_end.t_k > 300.0, "T = {} K", pt_end.t_k);
    let t_from_u = gas
        .temperature_from_u(
            (s0.u_j + h0 * (s_end.m_kg - s0.m_kg)) / s_end.m_kg,
            0.0,
            300.0,
        )
        .unwrap();
    assert!(
        (pt_end.t_k - t_from_u).abs() / t_from_u < 1.0e-10,
        "T = {} K vs {} K",
        pt_end.t_k,
        t_from_u
    );

    // Nearly evacuated start: initial mass 1e-6 of the final mass at 300 K.
    let m0 = 1.0e-6 * s_end.m_kg;
    let s0_b = VolumeState {
        m_kg: m0,
        m_b_kg: 0.0,
        u_j: m0 * gas.u_j_per_kg(300.0, 0.0),
    };
    let (_, pt_b, _) = integrate_against_reservoir(&mut sys, &cv, s0_b, dt, p_stop);
    let t_evac = gas.temperature_from_u(h0, 0.0, 300.0).unwrap();
    assert!(
        (pt_b.t_k - t_evac).abs() < 0.5,
        "T = {} K vs evacuated-vessel {} K",
        pt_b.t_k,
        t_evac
    );
}

/// Adiabatic blowdown of a hot vessel into a constant cold reservoir: the outflow
/// through the orifice is isentropic and no heat crosses the boundary, so the gas that
/// stays expands isentropically and the mixture entropy `s(T, p)` at fixed burned-gas
/// fraction keeps its initial value; with RK4 and a small step the drift stays below
/// `1e-6 cp` until the pressure has fallen to 0.99 of its initial value.
#[test]
fn adiabatic_blowdown_is_isentropic() {
    let gas = working_gas();
    let cv = ControlVolume::new(1.0e-3).unwrap();
    let orifice = Orifice::new(1.0e-4, 0.85).unwrap();
    let reservoir = constant_point(&gas, 1.0e5, 300.0, 0.0);
    let s0 = cv.state(&gas, 5.0e5, 600.0, 0.0).unwrap();
    let pt0 = cv.point(&gas, &s0, 600.0).unwrap();
    let mixture = gas.mixture(0.0).unwrap();
    let s_init = mixture.s_j_per_kg_k(pt0.t_k, pt0.p_pa);
    let cp = gas.cp_j_per_kg_k(pt0.t_k, 0.0);
    let p_stop = 0.99 * pt0.p_pa;

    let mut sys = ReservoirSystem {
        gas: &gas,
        cv,
        orifice: &orifice,
        reservoir,
        t_guess_k: 600.0,
    };
    let mut rk = Rk4::new(3);
    let mut y = [s0.m_kg, s0.m_b_kg, s0.u_j];
    let dt = 1.0e-5;
    let mut t = 0.0;
    let mut worst: f64 = 0.0;
    let mut reached = false;
    while t < 2.0 {
        rk.step(&mut sys, t, &mut y, dt);
        t += dt;
        let s = VolumeState {
            m_kg: y[0],
            m_b_kg: y[1],
            u_j: y[2],
        };
        let pt = cv.point(&gas, &s, 600.0).unwrap();
        worst = worst.max((mixture.s_j_per_kg_k(pt.t_k, pt.p_pa) - s_init).abs());
        if pt.p_pa <= p_stop {
            reached = true;
            break;
        }
    }
    assert!(reached, "pressure did not fall to {p_stop} Pa");
    assert!(
        worst < 1.0e-6 * cp,
        "entropy drift {worst} J/(kg K) vs bound {}",
        1.0e-6 * cp
    );
}

/// Two adiabatic volumes joined by an orifice form a closed system. Both sides see the
/// same stream with opposite signs, so at every RK4 stage the mass, burned-gas mass and
/// energy updates cancel exactly and the totals stay constant to machine precision;
/// the orifice then drives the pressures to equality.
#[test]
fn closed_pair_conserves_and_equalizes() {
    let gas = working_gas();
    let cv1 = ControlVolume::new(1.0e-3).unwrap();
    let cv2 = ControlVolume::new(2.0e-3).unwrap();
    let orifice = Orifice::new(1.0e-4, 0.85).unwrap();
    let s1 = cv1.state(&gas, 3.0e5, 400.0, 0.5).unwrap();
    let s2 = cv2.state(&gas, 1.0e5, 300.0, 0.0).unwrap();
    let m_tot = s1.m_kg + s2.m_kg;
    let mb_tot = s1.m_b_kg + s2.m_b_kg;
    let u_tot = s1.u_j + s2.u_j;

    struct PairSystem<'a> {
        gas: &'a WorkingGas,
        cv1: ControlVolume,
        cv2: ControlVolume,
        orifice: &'a Orifice,
    }
    impl OdeSystem for PairSystem<'_> {
        fn dim(&self) -> usize {
            6
        }

        fn rhs(&mut self, _t: f64, y: &[f64], dydt: &mut [f64]) {
            let st1 = VolumeState {
                m_kg: y[0],
                m_b_kg: y[1],
                u_j: y[2],
            };
            let st2 = VolumeState {
                m_kg: y[3],
                m_b_kg: y[4],
                u_j: y[5],
            };
            let p1 = self.cv1.point(self.gas, &st1, 400.0).unwrap();
            let p2 = self.cv2.point(self.gas, &st2, 300.0).unwrap();
            let stream = restriction_stream(self.orifice, &p1, &p2);
            let mut r1 = VolumeRate::default();
            let mut r2 = VolumeRate::default();
            r1.add_outflow(&stream);
            r2.add_inflow(&stream);
            dydt[0] = r1.m_kg_per_s;
            dydt[1] = r1.m_b_kg_per_s;
            dydt[2] = r1.u_w;
            dydt[3] = r2.m_kg_per_s;
            dydt[4] = r2.m_b_kg_per_s;
            dydt[5] = r2.u_w;
        }
    }

    let mut sys = PairSystem {
        gas: &gas,
        cv1,
        cv2,
        orifice: &orifice,
    };
    let mut rk = Rk4::new(6);
    let mut y = [s1.m_kg, s1.m_b_kg, s1.u_j, s2.m_kg, s2.m_b_kg, s2.u_j];
    let dt = 2.0e-5;
    let mut t = 0.0;
    let mut worst_m: f64 = 0.0;
    let mut worst_mb: f64 = 0.0;
    let mut worst_u: f64 = 0.0;
    let mut equalized = false;
    let mut p1 = constant_point(&gas, 3.0e5, 400.0, 0.5);
    let mut p2 = constant_point(&gas, 1.0e5, 300.0, 0.0);
    while t < 5.0 {
        rk.step(&mut sys, t, &mut y, dt);
        t += dt;
        worst_m = worst_m.max(((y[0] + y[3]) - m_tot).abs() / m_tot);
        worst_mb = worst_mb.max(((y[1] + y[4]) - mb_tot).abs() / mb_tot);
        worst_u = worst_u.max(((y[2] + y[5]) - u_tot).abs() / u_tot.abs());
        let st1 = VolumeState {
            m_kg: y[0],
            m_b_kg: y[1],
            u_j: y[2],
        };
        let st2 = VolumeState {
            m_kg: y[3],
            m_b_kg: y[4],
            u_j: y[5],
        };
        p1 = cv1.point(&gas, &st1, 400.0).unwrap();
        p2 = cv2.point(&gas, &st2, 300.0).unwrap();
        if (p1.p_pa - p2.p_pa).abs() <= 1.0e-6 * p1.p_pa.max(p2.p_pa) {
            equalized = true;
            break;
        }
    }
    assert!(equalized, "pressures did not equalize");
    assert!(worst_m < 1.0e-12, "mass drift {worst_m}");
    assert!(worst_mb < 1.0e-12, "burned-gas mass drift {worst_mb}");
    assert!(worst_u < 1.0e-12, "energy drift {worst_u}");

    // The stream carries the upstream side's properties, matching Stream::from_point.
    let stream = restriction_stream(&orifice, &p1, &p2);
    let carry = if stream.mdot_kg_per_s >= 0.0 {
        &p1
    } else {
        &p2
    };
    assert_eq!(stream, Stream::from_point(stream.mdot_kg_per_s, carry));
}

/// Constant heat input to a closed volume: no mass crosses the boundary, so m and m_b
/// do not change and `dU/dt = Q` holds exactly; after 1 s at 100 W the internal energy
/// has grown by 100 J, and the temperature is the one solving `u(T) = U / m`.
#[test]
fn heating_a_closed_volume() {
    let gas = working_gas();
    let cv = ControlVolume::new(1.0e-3).unwrap();
    let s0 = cv.state(&gas, 2.0e5, 400.0, 0.2).unwrap();

    struct Heat;
    impl OdeSystem for Heat {
        fn dim(&self) -> usize {
            3
        }

        fn rhs(&mut self, _t: f64, _y: &[f64], dydt: &mut [f64]) {
            let mut rate = VolumeRate::default();
            rate.add_heat(100.0);
            dydt[0] = rate.m_kg_per_s;
            dydt[1] = rate.m_b_kg_per_s;
            dydt[2] = rate.u_w;
        }
    }

    let mut rk = Rk4::new(3);
    let mut y = [s0.m_kg, s0.m_b_kg, s0.u_j];
    for _ in 0..100 {
        rk.step(&mut Heat, 0.0, &mut y, 0.01);
    }
    assert_eq!(y[0], s0.m_kg);
    assert_eq!(y[1], s0.m_b_kg);
    let du = y[2] - s0.u_j;
    assert!((du - 100.0).abs() / 100.0 < 1.0e-12, "dU = {du} J");
    let s = VolumeState {
        m_kg: y[0],
        m_b_kg: y[1],
        u_j: y[2],
    };
    let pt = cv.point(&gas, &s, 400.0).unwrap();
    let t_from_u = gas
        .temperature_from_u((s0.u_j + 100.0) / s0.m_kg, 0.2, 400.0)
        .unwrap();
    assert!(
        (pt.t_k - t_from_u).abs() / t_from_u < 1.0e-12,
        "T = {} K vs {} K",
        pt.t_k,
        t_from_u
    );
}

/// Input validation: non-positive or non-finite volume, pressure, temperature and mass
/// and burned-gas fractions outside [0, 1] beyond the 1e-12 tolerance are rejected with
/// the matching variant; fractions inside the tolerance are clamped to the nearest
/// bound; a failed temperature inversion surfaces as the wrapped ThermoError.
#[test]
fn invalid_inputs_are_rejected() {
    let gas = working_gas();
    assert!(matches!(
        ControlVolume::new(0.0),
        Err(PlantError::InvalidVolume(0.0))
    ));
    assert!(matches!(
        ControlVolume::new(-1.0),
        Err(PlantError::InvalidVolume(-1.0))
    ));
    assert!(matches!(
        ControlVolume::new(f64::NAN),
        Err(PlantError::InvalidVolume(v)) if v.is_nan()
    ));
    assert!(matches!(
        ControlVolume::new(f64::INFINITY),
        Err(PlantError::InvalidVolume(_))
    ));

    let cv = ControlVolume::new(1.0e-3).unwrap();
    assert!(matches!(
        cv.state(&gas, 0.0, 300.0, 0.0),
        Err(PlantError::InvalidPressure(0.0))
    ));
    assert!(matches!(
        cv.state(&gas, -5.0, 300.0, 0.0),
        Err(PlantError::InvalidPressure(_))
    ));
    assert!(matches!(
        cv.state(&gas, f64::NAN, 300.0, 0.0),
        Err(PlantError::InvalidPressure(_))
    ));
    assert!(matches!(
        cv.state(&gas, 1.0e5, 0.0, 0.0),
        Err(PlantError::InvalidTemperature(0.0))
    ));
    assert!(matches!(
        cv.state(&gas, 1.0e5, -300.0, 0.0),
        Err(PlantError::InvalidTemperature(_))
    ));
    assert!(matches!(
        cv.state(&gas, 1.0e5, 300.0, -0.5),
        Err(PlantError::InvalidBurnedFraction(-0.5))
    ));
    assert!(matches!(
        cv.state(&gas, 1.0e5, 300.0, 1.5),
        Err(PlantError::InvalidBurnedFraction(1.5))
    ));

    // Fractions within the 1e-12 tolerance are clamped, not rejected.
    let s = cv.state(&gas, 1.0e5, 300.0, 1.0 + 1.0e-13).unwrap();
    assert_eq!(s.m_b_kg, s.m_kg);
    let s = cv.state(&gas, 1.0e5, 300.0, -1.0e-13).unwrap();
    assert_eq!(s.m_b_kg, 0.0);

    assert!(matches!(
        cv.point(
            &gas,
            &VolumeState {
                m_kg: 0.0,
                m_b_kg: 0.0,
                u_j: 0.0
            },
            300.0
        ),
        Err(PlantError::InvalidMass(0.0))
    ));
    assert!(matches!(
        cv.point(
            &gas,
            &VolumeState {
                m_kg: -1.0,
                m_b_kg: 0.0,
                u_j: 0.0
            },
            300.0
        ),
        Err(PlantError::InvalidMass(-1.0))
    ));
    assert!(matches!(
        cv.point(
            &gas,
            &VolumeState {
                m_kg: f64::NAN,
                m_b_kg: 0.0,
                u_j: 0.0
            },
            300.0
        ),
        Err(PlantError::InvalidMass(_))
    ));
    assert!(matches!(
        cv.point(
            &gas,
            &VolumeState {
                m_kg: 1.0,
                m_b_kg: f64::NAN,
                u_j: 0.0
            },
            300.0
        ),
        Err(PlantError::InvalidMass(_))
    ));
    assert!(matches!(
        cv.point(
            &gas,
            &VolumeState {
                m_kg: 1.0,
                m_b_kg: -0.5,
                u_j: 0.0
            },
            300.0
        ),
        Err(PlantError::InvalidBurnedFraction(-0.5))
    ));
    assert!(matches!(
        cv.point(
            &gas,
            &VolumeState {
                m_kg: 1.0,
                m_b_kg: 1.5,
                u_j: 0.0
            },
            300.0
        ),
        Err(PlantError::InvalidBurnedFraction(1.5))
    ));

    // m_b / m within the tolerance clamps in point too.
    let pt = cv
        .point(
            &gas,
            &VolumeState {
                m_kg: 1.0,
                m_b_kg: 1.0 + 1.0e-13,
                u_j: gas.u_j_per_kg(400.0, 1.0),
            },
            400.0,
        )
        .unwrap();
    assert_eq!(pt.f, 1.0);

    // An internal energy no supported temperature can hold wraps the ThermoError.
    let err = cv
        .point(
            &gas,
            &VolumeState {
                m_kg: 1.0,
                m_b_kg: 0.0,
                u_j: 1.0e9,
            },
            300.0,
        )
        .unwrap_err();
    assert!(matches!(
        err,
        PlantError::Thermo(ThermoError::TargetOutOfRange { .. })
    ));

    // Display and std::error::Error.
    let e = PlantError::InvalidVolume(-2.0);
    assert!(e.to_string().contains("-2"));
    fn is_error<E: std::error::Error>(_: &E) {}
    is_error(&e);
}
