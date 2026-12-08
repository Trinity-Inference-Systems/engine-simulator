# Crank-angle level

Design of the crank-angle level of the plant ([ADR 0002](../adr/0002-fidelity-levels.md),
[architecture](../architecture.md), "Plant, crank-angle level"): single-zone cylinders resolved
in crank angle on one crankshaft, crank and cam tooth timing from it, per-cylinder faults, and
the mean-value cylinder maps generated from it so that both levels share one calibration. Code:
crate `esim-cycle`; bench coupling `crates/esim-bench/src/ca.rs` and `bench.rs`; kernel coupling
`esim_engine::CylinderTick`. Assumptions are numbered C1–C11 and live with their ranges in
`data/engines/deere-4045/model/assumptions.toml`.

## 1. Scope

The cylinder bank and the crankshaft of the mean-value plant are replaced, in a crank-angle run,
by the crank-angle engine. Manifolds, turbocharger, coolers, thermal network, sensors,
controller and datalink are unchanged. No gas dynamics in the manifolds (ADR 0002): manifold
states are held over the controller tick.

## 2. Cylinder

State per cylinder: charge mass `m`, burned mass `m_b`, internal energy `U` in the energy
reference of `esim-thermo` (`u = 0` at `T_REF`, `h = u + R T`), and thirteen running integrals of
the boundary flows. With valve flows `ṁ_iv`, `ṁ_ev` positive into the cylinder at their upstream
properties, blow-by `ṁ_bb` out, and fuel burned at `ṁ_f`:

```
dm/dt   = ṁ_iv + ṁ_ev − ṁ_bb + ṁ_f
dm_b/dt = ṁ_iv f_iv + ṁ_ev f_ev − ṁ_bb f + ṁ_f (1 + afr_s η_c)
dU/dt   = ṁ_iv h_iv + ṁ_ev h_ev − ṁ_bb h + ṁ_f e_f − Q̇_w − p dV/dt
e_f     = η_c LHV + c_f (T_f − T_REF) + e_mol(η_c)
```

`e_f` and the burned-gas creation are the mean-value cylinder's (E1)–(E3)
([cylinder design](cylinder-and-crankshaft.md)), `η_c` its (C1)–(C2) at the trapped `λ` latched at
intake valve closing: both levels share the energy reference and the combustion books. Because
state and integrals advance with the same Runge–Kutta stages, every balance closes to rounding.

Kinematics: slider-crank with the facts' bore, stroke and rod length; wall area the head and
crown as flat discs plus the wetted liner, crown factor 1 (C5, 1.0–1.3).

## 3. Valves

Events after firing top dead centre: IVO 350, IVC 580, EVO 140, EVC 370 deg, inside the typical
ranges IVO −15–0 deg atdc, IVC 30–50 deg abdc, EVO 30–50 deg bbdc, EVC 0–15 deg atdc
[src:mit-ocw-2-61-2017-lec8-intake-exhaust-processes p.1] (C1); the 4045HF285 camshaft is not
identified. Lift `L_max sin²(π φ/Δ)` with the peak lifts and head diameters of the base engine
manual [src:deere-ctm104-base-engine-2014 p.544]; effective area `C_d π d L / √(1 + (4L/d)²)` (C2),
compressible flow through it with the regularized flow function of `esim-flow`. Exhaust `C_d`
0.6 (K12); intake `C_d` calibrated (Section 10).

## 4. Combustion

Start of injection 2.5 deg btdc (C8; range 5 deg btdc to 2 deg atdc for the Deere since the
assumption audit, 9 deg btdc to top dead centre for the Series 60, 9 deg btdc to 2 deg atdc for
the DT 466; 0–5 deg btdc in a calibrated heavy-duty model
[src:tadros-2025-chen-flynn-friction-marine-df p.13]); start of combustion after the
Hardenberg–Hase delay [src:perrone-2021-energies-biodiesel-micro-cogeneration p.1] at the
state compressed from intake valve closing with `n_c` (K11), cetane number 44 (Series 60: 47
since the audit) [src:chevron-diesel-fuels-technical-review-2007 p.47] (C9). Double Wiebe,
premixed shape 3 over 7 deg and mixing-controlled shape 0.9
[src:larsen-2015-dtu-machinery-systems-large-ships p.65] (C6), premixed fraction 0.1 (C7,
0.06–0.15 since the audit, 0.05–0.3 before); the premixed part is the fuel prepared during the
delay [src:mit-ocw-2-61-2017-lec15-diesel-combustion p.1]. The mixing-controlled duration is a
quadratic in speed, calibrated. Fuel burns until the next intake valve closing.

## 5. Wall heat

Woschni with its published constants [src:libicepost-woschni-heat-transfer-model p.1]: `h = 3.26
(p/kPa)^0.8 T^−0.53 B^−0.2 w^0.8`, `w = C2 S_p + C3 V_s T_r/(p_r V_r) (p − p_mot)`, `C2` 6.18 in gas
exchange and 2.28 closed, `C3` 3.24e-3 m/(s K) closed, reference at intake valve closing, motored
exponent 1.32, scale 1 (C3, sensitivity 0.8–1.2; Woschni tends to under-predict
[src:larsen-2015-dtu-machinery-systems-large-ships p.64]). `C2` follows the larger valve lift over
its first 0.5 mm and the combustion term takes a smooth positive part of width 1 kPa (C4), so the
right-hand side stays continuous. Wall temperature: the metal node (K14).

## 6. Crankshaft and firing order

Firing top dead centres from the firing order fact 1-3-4-2: cylinders 1, 3, 4, 2 at 0, 180, 360,
540 deg. The crank carries `J(θ) = J_0 + J_load + Σ m_r (ds_i/dθ)²` with reciprocating mass
`m_r` per cylinder (C10; Deere 2.687 kg, read from the maker's mass-elastic data since the
assumption audit, 1.6 kg assumed before; DT 466 3.2 kg, N20); `J_0` makes the cycle mean equal
the mean-value inertia (K15; Deere 1.04 kg m² from the same data).
`J(θ) dω/dt = Σ (p_i − p_cc) A_p ds_i/dθ − Tq_f − Tq_acc − Tq_load − ½ J′(θ) ω²`; friction is the
friction model's FMEP at the peak pressure of the last completed cycles, as a cycle-constant
torque; accessory and load torques those of the mean-value crank. `½ J ω²` closes with the
integrated works.

## 7. Coupling and numerics

1. **Stepping.** Time steps tick-aligned: each 1 ms tick splits into `ceil(ω Δt / 0.5 deg)` equal
   RK4 substeps (C11). Events (intake valve closing, cycle end) are found between substeps.
2. **Kernel.** Before each tick the crank-angle engine integrates with the manifold states of
   `t_k` held and returns the tick's integrals; the kernel books them as held streams on the
   cylinder edge (`CylinderTick`): intake and exhaust flows on their nodes, blow-by plus the
   cylinders' storage change out of the air path, fuel, piston work and wall heat on the ledger,
   friction, accessory and load work from the crank-angle crank. The kernel's crank is
   speed-imposed at the tick's mean speed. The air path takes 8 substeps per tick at this level,
   because its flows change from tick to tick at firing frequency.
3. **Tooth edges.** The sensor bank keeps its interface: it receives the crank angle and speed of
   `t_k` from the crank-angle engine and solves the cubic Hermite between ticks.
4. **Crank segments (7.3).** The controller's input processing measures, per firing top dead
   centre, the speed change over the following 176 deg from the tooth edges (start and end
   intervals of three and three or four tooth spacings), referenced to the cycle by the pump
   wheel's extra notch, and logs it relative to the mean speed, less the mean of the four
   (`seg.cyl<n>_dev`). This is a measurement for diagnosis, not a documented Level 16 function.
5. **Per-cylinder faults (7.4).** Scenario hooks `cyl<n>.fuel_factor` (misfire 0, injector drift)
   and `cyl<n>.leak_area` (m², compression loss to the crankcase), at `[run] level =
   "crank_angle"`.

## 8. Mean-value maps generated from the crank-angle level

In each iteration of the engine-1 calibration (`esim-calibrate`), after the steady points, the
crank-angle cycle runs at each calibration point's manifold and thermal state, and these
mean-value parameters are generated from it (class `derived` in the overlay):

| Map | Generated from |
|---|---|
| `c_v0, c_v1, c_v2` (A3) | quadratic through the crank-angle η_n at the four calibration speeds (2200, 1800, 1500, 1200 rpm; five, 1000 rpm included, before the assumption audit) (replaces K6) |
| `c_p0, c_i, c_e` (P1) | least squares on crank-angle PMEP at the calibration points and motored at 2200 rpm, `c_e/c_i` the squared ratio of effective valve areas |
| `x_cv` (P2) | least squares on crank-angle peak pressure |
| `(hA)_ref`, exponent, `θ_g` (W1)–(W2) | shape (`wall_exponent ∈ [0.5, 0.8]` bounded by the turbulent convective ceiling K13, `θ_g ∈ [0.3, 1.0]`) and level `(hA)_ref` by relative least squares on crank-angle wall heat at the calibration points and synthetic rated-speed part-load states (`0.85, 0.70, 0.55` of rated fuel; grid 0.005) |

The controller's smoke-limit air estimate uses the same `η_n(n)` polynomial.

## 9. Verification cases

Tests in `crates/esim-cycle/tests/verification.rs`:

| Case | Expected |
|---|---|
| Closed, adiabatic, constant γ, motored | `p V^γ` constant to 1e-10; peak `p_0 r_c^γ`; returns to start |
| Same, working gas | entropy constant to 1e-7 J/(kg K); top temperature equals `esim-thermo`'s isentropic |
| Exact identity, constant γ | `p V^γ = p_0 V_0^γ + (γ−1) ∫ V^(γ−1) dQ` to 1e-8 for a Wiebe release |
| Otto limit | expansion work gain over motored → `Q (1 − r_c^(1−γ))`, error ∝ duration² (order 1.8–2.2), below 2e-5 at 1 deg |
| Fired steady cycle | mass within 1e-8 of the intake mass, energy within 1e-7 of throughput (periodicity tolerance included) |
| Motored cycle | `H_in − H_out = Q_w + W` within 1e-7 of `H_in` |
| Convergence | errors below 1e-4 at the finest step pair; order above 1.9 |
| Engine ticks | mass within 1e-13 and energy within 1e-12 of throughput per tick; kinetic energy within 1e-7 of crank work |
| Speed fluctuation | order-2 and 4 harmonics equal `T_k/(J ω k)` within 3 and 5 %; half orders below 5 % of order 2; misfire of cylinder 3 raises order 0.5 fivefold and alone decelerates its segment |

## 10. Calibration and agreement

Fitted at the crank-angle level, on the targets the mean-value level uses: intake `C_d` to the
rated air flow at the target charge density; mixing-controlled duration quadratic to the
published torque at 2200, 1800, 1500 and 1200 rpm with the shared friction model. Agreement bands, set at half the validation threshold of the quantity each feeds: air ±2.5 %;
gross IMEP ±1.5 %; PMEP ±0.2 bar; exhaust enthalpy flow ±2 % and temperature ±20 K; wall heat
±5 %; FMEP ±0.1 bar (test `crates/esim-bench/tests/m6_crank_angle.rs`). Bounding the generated
wall-heat exponent to the turbulent convective ceiling `0.8` (K13) and fitting `(W1)–(W2)` by
relative least squares across the four calibration speeds (`2200–1200 rpm`) plus synthetic
rated-speed part-load states (`0.85, 0.70, 0.55` of rated fuel, zero held-out OEM data) restores
full agreement across all eight full-load speeds including held-out `1000 rpm`: worst exhaust
enthalpy `+1.56 %` (`−1.14 %` at 1000 rpm), exhaust temperature `−13.3 K`, and wall heat
`+4.95 %` ([M6 report](../reports/m6-crank-angle.md)).
