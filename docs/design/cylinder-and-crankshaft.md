# Cylinder and crankshaft

Design of the mean-value cylinder bank and the crankshaft of the plant
([architecture](../architecture.md), "Plant, mean-value level"): air charge, fuel and
combustion, indicated work, pumping, peak pressure, the exhaust state from the cylinder energy
balance, brake torque, crankshaft dynamics and load models. It also fixes how Engine 1 (Deere
4045HF285) is calibrated from its published data without making validation circular, how LiU
Diesel 2's cylinder submodels map onto this design for milestone M2, and the tests with their
expected values. Code follows from this document alone.

Each parameter carries one provenance class from
[architecture.md](../architecture.md#parameters-and-provenance): **fact**, **derived**,
**calibrated** or **assumed**. Assumptions are numbered K1, K2, … and collected in
[Assumptions](#assumptions) with the range of their sensitivity study. Friction, the thermal
network and the heat ledger are those of [thermal and friction](thermal-and-friction.md); the
turbocharger is that of [turbomachinery](turbomachinery.md); the cylinder is an edge of the
[plant assembly](plant-assembly.md) (its Section 4.3).

Notation: `n` engine speed (rpm), `ω = π n / 30` (rad/s), `z` number of cylinders, `V_d` total
displacement (m³), `r_c` compression ratio, `ṁ` mass flow (kg/s), `p` pressure (Pa), `T`
temperature (K), `f` burned-gas mass fraction, `h` specific enthalpy (J/kg) and `u` specific
internal energy in the `esim-thermo` reference (`u = 0` at `T_REF_K = 298.15 K` for every
composition, `h = u + R T`, no formation enthalpies). Subscripts: `im` intake manifold, `em`
exhaust manifold, `e` cylinder outlet (exhaust stream), `f` fuel, `a` air. Pressures are
absolute.

## Contents

1. [Scope and coupling](#scope-and-coupling)
2. [Fuel, stoichiometry and the energy reference](#fuel-stoichiometry-and-the-energy-reference)
3. [Air charge and burned-fraction bookkeeping](#air-charge-and-burned-fraction-bookkeeping)
4. [Fuel, combustion and indicated work](#fuel-combustion-and-indicated-work)
5. [Pumping and peak pressure](#pumping-and-peak-pressure)
6. [Exhaust state from the energy balance](#exhaust-state-from-the-energy-balance)
7. [Brake torque and crankshaft](#brake-torque-and-crankshaft)
8. [Load models](#load-models)
9. [Numerical treatment](#numerical-treatment)
10. [Calibration of Engine 1](#calibration-of-engine-1)
11. [LiU Diesel 2 mapping (M2)](#liu-diesel-2-mapping-m2)
12. [Degradation hooks](#degradation-hooks)
13. [Test plan](#test-plan)
14. [Rust API sketch](#rust-api-sketch)
15. [Parameter build for the three engines](#parameter-build-for-the-three-engines)
16. [Assumptions](#assumptions)
17. [Open risks](#open-risks)

## Scope and coupling

```mermaid
flowchart LR
  IM[Intake manifold volume] -->|stream ṁ_cyl, h_im, f_im| CYL[Cylinder bank]
  ECU[Controller: fuel per cycle, injection timing] -->|held over tick| CYL
  CYL -->|stream ṁ_e, h_e, f_e| EM[Exhaust manifold volume]
  CYL -->|net indicated torque| CR[Crankshaft ω]
  FR[Friction FMEP] --> CR
  ACC[Accessories] --> CR
  LD[Load model] --> CR
  CYL -->|p_max| FR
  CYL -->|Q_wall| L[(Heat ledger)]
  L --> TH[Thermal network: metal, oil]
  TH -.->|T_m held over tick| CYL
  TH -.->|T_o held over tick| FR
```

The cylinder bank is an algebraic edge between the intake and exhaust manifold volumes: it
holds no state at the mean-value level and is evaluated inside every right-hand-side call of
the air path. It returns the intake stream, the exhaust stream, the net indicated torque, the
pumping and peak pressures for friction, and the energy terms for the ledger. The crankshaft
speed `ω` is a state of the air-path vector (`mode = "free"` in the assembly) or an input
(`mode = "speed"`).

The exhaust state is not correlated: it is the enthalpy that the cylinder's energy balance
leaves after indicated work and wall heat ([Exhaust state](#exhaust-state-from-the-energy-balance)).
Exhaust temperature is therefore a prediction, and the balance closes to rounding by
construction.

Out of scope: crank-angle resolved pressure, torque pulsation and tooth timing (crank-angle
cylinder design; that level is verified against this one on cycle averages); emissions
(soot, NOx) beyond the smoke margin; the fuel rail; the controller's fuel, timing and smoke
limiter logic (controller design, which uses the smoke limit defined here); the exhaust
manifold heat loss (a wall node on the manifold volume, [thermal and friction](thermal-and-friction.md)).

## Fuel, stoichiometry and the energy reference

### Fuel

| Quantity | Value | Class |
|---|---|---|
| Composition | C H_1.8 (`Fuel::new(1.8, 0.0)`), the value the `esim-thermo` tests use; petroleum diesel is about C H_1.75 [src:mit-ocw-2-61-2017-lec4-combustion-thermochemistry p.1] | assumed (K1) |
| Lower heating value `LHV` | 42.64 MJ/kg, typical diesel at 0.850 g/cm³ and 15 °C [src:chevron-diesel-fuels-technical-review-2007 p.41]; the Deere test fuel has specific gravity 0.853 [src:deere-4045hf285-performance-curve-86kw-2006 p.2] | assumed (K2) |
| Liquid specific heat `c_f` | 2000 J/(kg K) | assumed (K3) |
| Density for volume commands `ρ_f(T_f)` | `ρ_ref [1 − β_f (T_f − 288.71 K)]`, `ρ_ref` = `fuel.specific_gravity` (at 15.5 °C) × 999.0 kg/m³, `β_f` = 8.3e-4 K⁻¹ [src:chevron-diesel-fuels-technical-review-2007 p.40] | fact, literature `β_f` (K4; 8.0e-4 before the assumption audit) |

The [thermal design](thermal-and-friction.md) uses the same sourced 42.64 MJ/kg as its A22, so
the parameter build has one value for both designs.

From `esim-thermo` with standard dry air (`DryAir::standard()`) and C H_1.8 (derived, exact
to the printed digits):

```
afr_s = 14.502161          stoichiometric air-fuel mass ratio  (Stoichiometry::new)
R_a   = 287.034302 J/(kg K)   fresh air      WorkingGas::r_j_per_kg_k(0)
R_p   = 285.975828 J/(kg K)   stoichiometric products        r_j_per_kg_k(1)
```

### LHV in the project's energy reference

The lower heating value is defined at constant pressure: reactants at `T_REF` in, products of
complete combustion at `T_REF` out with water as vapour, heat `LHV` per kilogram of fuel
removed. In the `esim-thermo` reference every gas has `h(T_REF) = R T_REF`, not zero, and the
liquid fuel enters with sensible enthalpy `c_f (T_f − T_REF)`, zero at `T_REF`. Writing the
LHV experiment in the model's books, with `ṁ_in` gas entering at burned fraction `f_in` and
`ṁ_e = ṁ_in + ṁ_f` leaving at `f_e`, the chemical source the cylinder must add to the gas is

```
Q_chem = η_c ṁ_f LHV + T_REF (ṁ_e R(f_e) − ṁ_in R(f_in))                          (E1)
```

so that the products of the reference experiment leave at exactly `T_REF`. `R(f)` is linear
in `f` (`WorkingGas::r_j_per_kg_k`), and with the burned-fraction balance (B3) below the
second term depends only on the fuel burned:

```
T_REF (ṁ_e R(f_e) − ṁ_in R(f_in)) = ṁ_f e_mol(η_c)
e_mol(η_c) = T_REF [ (1 + afr_s η_c) R_p − afr_s η_c R_a ]       (J per kg fuel)   (E2)
```

`e_mol` is the mole-change term: `R_u T_REF` times the moles of gas created per kilogram of
fuel, which for C H_y O_z burning completely is `(y/4 + z/2)` per mole of carbon, the
difference between the constant-volume and constant-pressure heating values. It does not
depend on EGR or excess air. For C H_1.8 and `η_c = 1`:

```
e_mol(1) = 80 687.04 J/kg = 0.18923 % of LHV
         = (0.45 mol/mol C) / (0.0138254 kg/mol C) × 8.314462618 × 298.15     (check, 1e-12)
```

Leaving it out would cool the exhaust by 2.30 K at the Deere rated point and by 2.09 K in the
adiabatic test case V2; small, but an energy error that the closure tests would not see,
because they test the model against itself. Test V2 checks (E1)–(E2) against absolute NASA
enthalpies, which include formation enthalpies.

Fuel energy terms, all per second:

```
P_fuel     = ṁ_f [ η_c LHV + c_f (T_f − T_REF) + e_mol(η_c) ]   energy entering the gas    (E3)
P_unburned = (1 − η_c) ṁ_f LHV                                   chemical energy leaving unreleased (E4)
```

`P_fuel` is the assembly's `fuel_e` ledger term. `P_fuel + P_unburned` minus the `e_mol` term
is the fuel's lower heating power plus its sensible enthalpy, the quantity in efficiency and
BSFC reports.

## Air charge and burned-fraction bookkeeping

### Volumetric efficiency

Speed-density with the intake manifold state, as in LiU Diesel 2
[src:liu-ekberg-2018-sne-open-mvem-hd-diesel p.4 Eq. 13] and Wahlström–Eriksson
[src:wahlstrom-eriksson-2011-vgt-egr-mvem p.7 Eq. 11]:

```
ṁ_cyl = η_vol ρ_im V_d n / 120,        ρ_im = p_im / (R(f_im) T_im)                  (A1)
η_vol = η_n(n) · η_p(Π_e) · η_T(T_im)                                               (A2)
η_n   = c_v0 + c_v1 n̂ + c_v2 n̂²,        n̂ = n / 1000 rpm                             (A3)
η_p   = (r_c − Π_e^(1/γ_im)) / (r_c − 1),  Π_e = p_em / p_im,  γ_im = γ(T_im, f_im)    (A4)
η_T   = T_im / (T_im + ΔT_ch)                                                       (A5)
```

- `η_n` carries the dynamic effects, which depend on speed: ram and tuning at high speed,
  back flow at low speed, choking [src:mit-ocw-2-61-2017-lec8-intake-exhaust-processes p.5-6].
  The quadratic is the LiU structure's speed dependence without its `√p_im` term, whose
  density dependence (A4) and (A5) now carry physically.
- `η_p` is the residual-gas effect: the residual left in the clearance volume at exhaust
  pressure re-expands isentropically to intake pressure before fresh charge enters, so it
  occupies `V_c Π_e^(1/γ)` of the `V_c + V_d/z` available at intake valve closing. Residual gas
  depends on compression ratio, exhaust temperature and exhaust-to-intake pressure ratio
  [src:mit-ocw-2-61-2017-lec8-intake-exhaust-processes p.2]; (A4) is the same idealization as
  the residual fraction of [src:wahlstrom-eriksson-2011-vgt-egr-mvem p.8 Eq. 22]. `η_p = 1` at
  `Π_e = 1`, 0.99912 at the Deere rated point, 0.9640 at `Π_e = 2`.
- `η_T` is charge heating by the walls: the trapped charge is `ΔT_ch` above the manifold
  [src:mit-ocw-2-61-2017-lec8-intake-exhaust-processes p.6], `ΔT_ch` = 15 K (K5).

`η_vol` multiplies the manifold density, so the intake density enters through `p_im`, `T_im`
and the composition `f_im` (EGR lowers `R` slightly).

### Residual gas and trapped state

Per cylinder and cycle, fresh charge `m_a = 120 ṁ_cyl / (n z)` and fuel `q_f`. The residual is
the burned gas left in the clearance volume `V_c = V_d / (z (r_c − 1))` at exhaust pressure and
cylinder-out temperature:

```
m_r  = p_em V_c / (R(f_e) T_e),     x_r = m_r / (m_r + m_a)                          (A6)
T_1  = (1 − x_r)(T_im + ΔT_ch) + x_r T_e                                             (A7)
f_1  = (m_a f_im + m_r f_e) / (m_a + m_r)                                           (A8)
λ_1  = [m_a (1 − f_im) + m_r (1 − f_e)] / (afr_s q_f)                               (A9)
```

(A7) is the mixing rule of [src:wahlstrom-eriksson-2011-vgt-egr-mvem p.8 Eq. 21]. At cycle
mean the residual is an internal recirculation with zero net flow: what a cycle traps it
releases next cycle, so it does not appear in the streams. `x_r`, `T_1`, `f_1`, `λ_1` are
reported and used only for the peak pressure (P2) and the smoke margin. They use `T_e` of the
same evaluation, computed before them ([Numerical treatment](#numerical-treatment)), so there
is no iteration.

### Burned-fraction bookkeeping

The intake stream carries `f_im`, which includes external EGR. Burned gas holds no O2, so the
fresh-air share of the charge is `1 − f_im` and

```
λ = ṁ_cyl (1 − f_im) / (afr_s ṁ_f),      φ = 1/λ                                     (B1)
ṁ_e = ṁ_cyl + ṁ_f                                                                   (B2)
ṁ_e f_e = ṁ_cyl f_im + ṁ_f (1 + afr_s η_c)                                          (B3)
fresh air leaving = ṁ_cyl (1 − f_im) − afr_s η_c ṁ_f ≥ 0                              (B4)
```

`λ` is the oxygen-based air-fuel equivalence ratio, the `λ_O` of
[src:wahlstrom-eriksson-2011-vgt-egr-mvem p.7 Eq. 15]. Burning `η_c ṁ_f` consumes
`afr_s η_c ṁ_f` of fresh air and creates `(1 + afr_s) η_c ṁ_f` of stoichiometric products. The
unburned fuel `(1 − η_c) ṁ_f` is booked as burned-gas mass (K18): the working gas has two
components, and counting it as fresh air would hand oxygen to the next cycle through EGR that
does not exist. Its chemical energy leaves in (E4).

(B4) holds because `η_c ≤ λ` by construction (C2), so `f_e ≤ 1` for every input. Burned-gas
creation for the ledger is `ṁ_b,created = ṁ_f (1 + afr_s η_c)`.

Worked, Deere rated point (inputs in [Exhaust state](#rated-worked-example)): `λ` = 1.986246,
`f_e` = 0.520109, `ṁ_e` = 0.165583 kg/s.

## Fuel, combustion and indicated work

### Fuel per cycle

The controller's fuel command is mass per cylinder per cycle `q_cmd` (kg; mg/stroke in
documents). Commands given as volume `V_cmd` (mm³/stroke, as in the Series 60 and DT 466
documents) convert with `q_cmd = ρ_f(T_f) V_cmd`. The delivered quantity and the bank's fuel
flow:

```
q_f = k_inj q_cmd + Δq_inj,          ṁ_f = z n q_f / 120                             (F1)
```

`k_inj` (1 when new) and `Δq_inj` (0) are degradation hooks. The command is held over the tick
and reaches the plant one tick after the controller computes it ([architecture](../architecture.md),
"Numerics"). An optional first-order injection lag `dq_f/dt = (k_inj q_cmd − q_f)/τ_inj`,
`τ_inj = 60 / (n z)` (half a firing interval, K16), represents the wait for the next
injection event; it is off by default, as in the assembly's state count, and exists for
governor studies at idle.

### Combustion efficiency against λ

```
L(λ)  = 1 − 2 a_c / (1 + exp((λ − 1)/b_c))                                           (C1)
η_c   = L / (1 + (L φ)^p)^(1/p)          (= L(∞) = 1 when ṁ_f = 0; = 0 when λ = 0)    (C2)
```

- For rich mixtures the energy released at a fixed amount of air is bounded by the oxygen
  available [src:mit-ocw-2-61-2017-lec4-combustion-thermochemistry p.4]: `η_c ≤ λ`. (C2) is a
  smooth p-norm minimum of `L` and `λ`, always below both, positive, and exact in both
  limits.
- On the lean side diesel combustion is mixing-limited
  [src:mit-ocw-2-61-2017-lec15-diesel-combustion p.2]; `L` falls as `λ` approaches 1, where
  soot, CO and unburned fuel rise. `a_c` = 0.05, `b_c` = 0.12, `p` = 20 (K7).

| λ | 0.5 | 0.8 | 1.0 | 1.1 | 1.2 | 1.3 | 1.5 | 2.0 | 3.0 |
|---|---|---|---|---|---|---|---|---|---|
| `L` | 0.901527 | 0.915887 | 0.950000 | 0.969706 | 0.984113 | 0.992414 | 0.998473 | 0.999976 | 1.000000 |
| `η_c` | 0.500000 | 0.797417 | 0.935558 | 0.965966 | 0.983191 | 0.992191 | 0.998459 | 0.999976 | 1.000000 |

Lean of `λ` = 1.5 the loss is below 0.16 % and invisible in any published quantity; it exists
so that over-fuelling, a stuck injector or an air-path fault produce the right sign of
torque, exhaust energy and burned-fraction response.

### Smoke-limited λ

The smoke limit `λ_smoke` is the lowest `λ` the controller allows at full fuel. It is a
plant parameter because the plant reports the margin `λ − λ_smoke` and the controller's
smoke limiter reads it from the same parameter set: `q_max = ṁ_air,est (1 − f_est) /
(afr_s λ_smoke) · 120/(n z)` with the controller's own air estimate. `λ_smoke` = 1.3: the LiU
Diesel 2 smoke constraint `λ_min` [src:liu-diesel2-software-2018], and full-load air-fuel ratio
about 19 [src:mit-ocw-2-61-2017-lec15-diesel-combustion p.2], `λ` ≈ 1.31 (K8). The Deere rated
point runs at `λ` = 1.986, margin 0.686, consistent with its smoke below Bosch 1
[src:deere-4045hf285-performance-curve-86kw-2006 p.2].

### Gross indicated efficiency

The LiU structure [src:liu-ekberg-2018-sne-open-mvem-hd-diesel p.4 Eq. 17–18], with the
combustion efficiency taken out and a timing factor added:

```
P_ig    = η_ig · η_c ṁ_f LHV                                                         (I1)
η_ig    = η_otto(γ_cyl) · η_cal(n, q_f) · η_soi(Δθ)                                   (I2)
γ_cyl   = c_γ0 + c_γ1 φ + c_γ2 φ²,     η_otto = 1 − r_c^(1 − γ_cyl)                    (I3)
η_cal   = c_0 + c_n1 n̂ + c_n2 n̂² + c_q2(n̂) (q̂ − c_q1(n̂))²,  q̂ = q_f / 100 mg          (I4)
c_q1    = c_10 + c_11 n̂,     c_q2 = c_20 + c_21 n̂ + c_22 n̂²
η_soi   = 1 / (1 + k_θ Δθ²),   Δθ = θ_soi − θ_soi,cal(n, q_f)                          (I5)
IMEP_g  = 120 P_ig / (V_d n)
```

- `η_otto(γ_cyl(φ))` gives the efficiency gain of lean operation; at `φ` = 0.2 it is 8.5 %
  above `φ` = 0.5 with the LiU coefficients and `r_c` = 19 (0.55503 against 0.51144).
- `η_cal` is a speed polynomial plus LiU's speed-dependent quadratic in fuel. With LiU's
  parameters `c_n1 = c_n2 = 0`; for Engine 1, which publishes only full-load points where
  fuel and speed vary together, `c_q2 ≡ 0` and the speed polynomial is fitted
  ([Calibration](#calibration-of-engine-1)).
- `η_soi` is the loss from injection timing away from the calibrated map
  `θ_soi,cal(n, q_f)`, the same table the controller model uses, so nominal operation has
  `Δθ = 0`. `k_θ` = 1.0e-3 deg⁻² (K10): 5° off costs 2.4 %. Work not done at retarded timing
  stays in the gas, so retard raises exhaust temperature through (X1) without a separate
  term. Rail pressure and pilot quantity have no effect at this level (K19).

`η_ig` is defined per energy released, so `P_ig / (ṁ_f LHV) = η_c η_ig`.

## Pumping and peak pressure

### Pumping mean effective pressure

```
PMEP = c_p0 + c_p1 (p_em − p_im) + c_m² (c_i ρ_im + c_e ρ_em),   c_m = 2 S n / 60    (P1)
c_i  = (π²/12) (A_p / (C_d Ā_iv))²,   c_e = (π²/12) (A_p / (C_d Ā_ev))²
Ā_v  = π d_v κ_L L_v,max
```

`c_p0 + c_p1 (p_em − p_im)` is LiU's form [src:liu-ekberg-2018-sne-open-mvem-hd-diesel p.4
Eq. 19]; with `c_p0 = 0`, `c_p1 = 1` it is the ideal gas-exchange loop. The last term is the
quasi-steady valve loss: `Δp = ½ ρ u² (A_p/(C_d Ā_v))²` with the piston speed of a sinusoidal
stroke, `u = (π/2) c_m sin θ`, weighted by the piston velocity as in `∫ Δp dV`, gives the mean
`(π²/12) ρ c_m² (A_p/(C_d Ā_v))²`. `Ā_v` is a mean curtain area (both valves have `L/d` below
0.3, curtain-limited), `κ_L` = 0.6 the mean lift fraction over the stroke and `C_d` = 0.6
(K12). Since M6 the Deere's `c_p0`, `c_i` and `c_e` are generated from the crank-angle level
([crank-angle design](crank-angle.md), Section 8); the derivation below is the M3 starting point, and K12
keeps only the exhaust valve's `C_d` for the crank-angle level.

Deere: `d_iv` = 46.6 mm, `L_iv,max` = 8.42 mm, `d_ev` = 42.5 mm, `L_ev,max` = 11.66 mm (centres
of the new-part ranges [src:deere-ctm104-base-engine-2014 p.544]
[src:deere-ctm104-base-engine-2014 p.545]), `A_p` = 8.82473e-3 m²: `c_i` = 325.253, `c_e` =
203.912 (derived from facts with K12). At rated, `PMEP` = 0.9159 bar (0.052 bar of it from
`p_em − p_im`); motored at 2200 rpm with the stand-in states of the rated example, 0.6203 bar.

### Peak pressure

Friction needs `p_max` ([thermal and friction](thermal-and-friction.md), "Friction mean effective
pressure"). A polytropic compression and the constant-volume part of a limited-pressure
(Seiliger) cycle [src:wahlstrom-eriksson-2011-vgt-egr-mvem p.8 Eq. 19]:

```
p_mot = p_im r_c^(n_c)                     (motored peak; p at intake valve closing = p_im, K20)
T_2   = T_1 r_c^(n_c − 1)
q_c   = η_c q_f LHV / (m_a + m_r + q_f)
p_max = p_mot [1 + x_cv q_c / (c_v(T_2, f_1) T_2)]                                    (P2)
```

`n_c` = 1.35 (the thermal design's motored placeholder, same value), `x_cv` = 0.15, the
fraction of heat released at constant volume (K11; since M6 the Deere's `x_cv` is generated
from the crank-angle level's peak pressure, [crank-angle design](crank-angle.md), Section 8, and K11 keeps `n_c`). Deere rated: `x_r` = 0.026318, `T_1` =
362.261 K, `T_2` = 1015.279 K, `c_v` = 860.004 J/(kg K), `q_c` = 1 394 180 J/kg, `p_mot` =
125.03 bar, `p_max` = 154.976 bar. Unfueled, `p_max = p_mot`: 51.120 bar at `p_im` = 96 kPa.

The published compression pressure, 2825–2965 kPa gauge while cranking at 150–200 rpm
[src:deere-ctm104-base-engine-2014 p.455], implies an effective exponent near 1.16 at cranking
speed with blow-by and heat loss; it is not used for `n_c` at running speed and is a check for
the crank-angle model.

## Exhaust state from the energy balance

### The balance

The cylinder as an open system from intake port to exhaust port, cycle-averaged: gas enters
with `h_im`, fuel enters, net indicated work leaves to the crank (gross work minus the pumping
work the piston does on the gas), heat leaves to the walls:

```
P_i,net = P_ig − P_pump,        P_pump = PMEP V_d n / 120                             (X0)
ṁ_e h_e = ṁ_cyl h_im + P_fuel − P_i,net − Q_wall                                       (X1)
T_e     = WorkingGas::temperature_from_h(h_e, f_e)
```

(X1) is the assembly's interface equation (plant assembly, Section 4.3) with `P_ind = P_i,net`,
and it closes the cylinder's books exactly:

```
ṁ_cyl h_im + ṁ_f [LHV + c_f (T_f − T_REF)] + ṁ_f e_mol
      = ṁ_e h_e + P_i,net + Q_wall + P_unburned                                       (X2)
```

The friction work is not in (X1): it is dissipated in the bearings, rings and oil and enters the
thermal network directly. `Q_wall` here is the heat crossing the combustion chamber and
exhaust-port walls; the thermal design's `LedgerPowers::q_wall_w` receives it unchanged. Its
doc comment describes `Q_wall` as the residual `ṁ_f LHV + Σ ṁ_in h_in − Σ ṁ_out h_out − P_ind`;
that is (X2) with `P_ind = P_i,net`, without the `e_mol` and sensible-fuel terms, and with
`P_unburned = 0`, so the two agree once the residual is read as (X2).

### Wall heat

```
Q_wall  = (hA)_ref (ṁ_e / ṁ_e,ref)^0.8 (T_g,eff − T_m)                                 (W1)
T_g,eff = T_im + θ_g ΔT_ad,      ΔT_ad = η_c ṁ_f LHV / (ṁ_e c_p(1000 K, f_e))          (W2)
```

- Turbulent in-cylinder convection follows `Nu = a Re^0.8`, so the heat transfer rate scales
  as `ρ^0.8 N^0.8` and the heat lost per unit of fuel energy as `BMEP^−0.2 N^−0.2`
  [src:mit-ocw-2-61-2017-lec18-engine-heat-transfer p.7]
  [src:mit-ocw-2-61-2017-lec18-engine-heat-transfer p.10]. `ṁ_e` is proportional to trapped
  density times speed, so `(ṁ_e/ṁ_e,ref)^0.8` is that scaling, and per unit of fuel at fixed
  `φ` (W1) falls as `ṁ_e^−0.2`.
- `T_g,eff` is an effective gas temperature rising with the energy released per unit charge;
  `θ_g` = 0.7 (K13 at M3; since M6 the Deere's `θ_g`, flow exponent and `(hA)_ref` are generated
  from the crank-angle level's Woschni wall heat, [crank-angle design](crank-angle.md), Section 8) weights the
  adiabatic temperature rise. The check in
  [LiU Diesel 2 mapping](#implied-wall-heat-and-the-shape-of-w1) fits (W1) to the wall heat
  implied by LiU's fitted exhaust model at one point and predicts the other three within +1 to
  +9 %.
- `T_m` is the metal node of the thermal network, held over the tick (K14). Cold metal raises
  `Q_wall` and lowers the exhaust temperature during warm-up.
- Unfueled, `T_g,eff = T_im`: walls hotter than the intake air heat the motored charge. This is
  a limitation of (W2) at zero load (open risk R7).

`(hA)_ref` is the one calibrated level, and `ṁ_e,ref` is the reference flow at which it is
fitted (Engine 1: rated, 0.165583 kg/s).

### Comparison of exhaust-temperature models

| Model | Form | Needs | At the Deere rated point |
|---|---|---|---|
| Energy balance with wall heat (this design) | (X1), (W1) | `LHV`, indicated work, one wall-heat level | `T_e` = 884.32 K with `(hA)_ref` from heat rejection; turbine outlet 757.70 K (484.5 °C) |
| Simplified ideal cycle, LiU Diesel 2 | `T_e = η_sc Π_e^(1−1/γ_a) r_c^(1−γ_a) (q_in/c_pa + T_im r_c^(γ_a−1))` [src:liu-ekberg-2018-sne-open-mvem-hd-diesel p.4 Eq. 21] | `η_sc` fitted to measured exhaust temperature | 772.49 K at `η_sc` = 1; 827.57 K with LiU's 1.0713; matching (X1) needs `η_sc` = 1.1448 |
| Seiliger cycle with residual (Skogtjärn), LiU Diesel with EGR | [src:wahlstrom-eriksson-2011-vgt-egr-mvem p.7-8 Eq. 17–24], fixed-point iteration | `η_sc`, `x_cv` and a pipe heat-transfer coefficient fitted to measured `T_em` | not computable without the three fitted constants |
| Turbine-outlet correlation (Torino) | `T_exh = 1.6205 T_EVO^0.7501 n^0.1207` [src:finesso-2025-heat-release-from-testbed-data §4] | `T_EVO` from a crank-angle model; constants of one 3 L engine | needs the crank-angle level |
| Constant heat-loss fraction | (X1) with `Q_wall = x_w ṁ_f LHV` | `x_w` | equal to the first row at the fitted point; no load or speed scaling |

Choice: the energy balance (X1) with (W1).

1. It is the only form that keeps exhaust enthalpy, indicated work and wall heat consistent:
   every joule of fuel is accounted for to rounding, which the plant-level energy invariant
   needs and the ideal-cycle forms cannot give (their `T_e` implies some wall heat, which may
   even come out negative).
2. It needs no exhaust temperature to calibrate. The ideal-cycle forms need `η_sc` fitted to a
   measured exhaust temperature; Engine 1 publishes one, at rated, so fitting it would leave
   nothing to validate.
3. It uses the `esim-thermo` properties the turbine and manifolds use; the LiU forms use
   constant `c_p` and `γ`, which disagree with the variable-property gas downstream.
4. Its dependence on speed and load comes from a heat-transfer scaling with a stated source,
   not a fitted polynomial.

The LiU ideal cycle remains available as an exhaust closure for M2 ([LiU mapping](#liu-diesel-2-mapping-m2)),
with the wall heat as the residual of (X2).

### Rated worked example

Deere 4045HF285, 86 kW at 2200 rpm. Inputs: facts
[src:deere-4045hf285-performance-curve-86kw-2006 p.2] and stand-ins for plant outputs that
the calibration replaces with the assembled plant's values (K21):

| Input | Value | Source |
|---|---|---|
| `ṁ_a` | 0.160027 kg/s | 8.3 m³/min at 25 °C and 99 kPa (thermal design A1), `R_a` above |
| `ṁ_f`, `q_f` | 5.55556e-3 kg/s, 75.7576 mg | 20 kg/h |
| `P_b` | 86.0 kW | fact |
| `p_im`, `T_im` | 234.8 kPa, 333.15 K | 135.8 kPa gauge + 99 kPa; charge air cooler outlet maximum 60 °C (stand-in for the cooler model) |
| `p_em` | 240.0 kPa | stand-in for the turbine model |
| `T_f` | 313.15 K | test fuel temperature 40 °C |
| `T_m` | 398.15 K | thermal design A29 (metal 35 K above 90 °C coolant) |
| Heat rejection, `P_wp`, `Q_surf` | 46.4 kW, 0.69 kW, 4.46 kW | fact; thermal design A31, (N5) |
| Motoring stand-ins at 2200 rpm | `p_im` 96 kPa, `T_im` 298.15 K, `p_em` 106.5 kPa, `T_em` 330 K | 99 kPa less 3 kPa intake restriction; plus 7.5 kPa back pressure |

Chain (derived; all digits are test expectations of [Test plan](#test-plan)):

```
λ = 1.986246   η_c = 0.99997300   f_e = 0.520109   ṁ_e = 0.165583 kg/s
η_c ṁ_f LHV = 236 882.49 W   ṁ_f e_mol = 448.262 W   ṁ_f c_f (T_f − T_REF) = 166.667 W
friction (thermal design F5 with this design's PMEP_mot and p_max,mot):
  PMEP_mot = 0.620335 bar   p_max,mot = 51.1197 bar   FMEP_mot,pub = 0.877457 bar   a0 = −0.530084 bar
fired:  p_max = 154.976 bar   FMEP = 1.483980 bar   P_fric = 12 196.49 W
        PMEP = 0.915923 bar   P_pump = 7 527.75 W
        P_i,net = P_b + P_fric = 98 196.49 W   P_ig = 105 724.24 W   IMEP_g = 12.8638 bar   η_ig = 0.446315
wall:   Q_wall = 46 400 − 12 196.49 − 690 + 4 460 = 37 973.51 W            (thermal N6 solved for Q_wall)
exhaust: h_e = 728 652.76 J/kg   T_e = 884.323 K (611.17 °C)
wall-heat level: c_p(1000 K, f_e) = 1203.734   ΔT_ad = 1188.469 K   T_g,eff = 1165.078 K
        (hA)_ref = 37 973.51 / (1165.078 − 398.15) = 49.5138 W/K
manifold wall (thermal W1–W3, (hA)_g 21.1 W/K, outside 9.3 W/K): T_w = 691.91 K, Q_gw = 3661.95 W, T_em = 865.461 K
turbine: P_t = P_c = ṁ_a [h(425.55 K) − h(298.15 K)] = 20 605.30 W  →  T_4 = 757.699 K = 484.55 °C
published exhaust temperature 463 °C: prediction +21.5 K, inside the ±40 K threshold
exhaust volume flow at 463 °C and 106.5 kPa: 19.67 m³/min, published 20 m³/min
```

Fired friction is 12.4 % of brake plus friction power, inside the 7–15 % band the thermal design
cites; the thermal design's 17.67 kW placeholder fell outside it because `PMEP_mot` had not yet
been subtracted. `dT_e/dQ_wall` = −1/(ṁ_e c_p) = −5.14 K/kW at this point.

The exhaust temperature at rated does not depend on the friction split: with `Q_wall` from
(N6), `ṁ_e h_e = ṁ_a h_im + P_fuel − P_b − Q_rej + P_wp − Q_surf`. Its validation therefore
tests the fuel energy and air flow, the energy reference, the surface-loss and water-pump
assumptions, the manifold heat loss and the turbine work, which is what an exhaust temperature
can test when heat rejection has calibrated the wall heat ([Calibration](#calibration-of-engine-1)).

## Brake torque and crankshaft

### Torques

The assembly's crank equation `J dω/dt = Tq_ind − Tq_f − Tq_acc − Tq_load` (plant assembly,
Section 4.1) with

```
s(ω)    = tanh(ω / ω_ε)                                                              (M1)
Tq_ind  = V_d / (4π) · [IMEP_g − PMEP s(ω)]          net indicated torque
Tq_f    = V_d / (4π) · FMEP s(ω)                     FMEP from the friction design (F3)
Tq_acc  = Σ P_acc ω / (ω² + ω_ε²)
Tq_b    = Tq_ind − Tq_f − Tq_acc                     brake torque (thermal design F1)
P_i,net = Tq_ind ω,    P_pump = V_d PMEP s(ω) ω / (4π)
```

`ω_ε` = 2 rad/s (K17). Above 20 rad/s (190 rpm) `s = 1` to 4e-9 and the forms equal the
thermal design's (F1); near standstill friction, pumping and accessory torques fall to zero
smoothly instead of driving the crank backwards, and `P_acc/ω` stays finite. `P_pump` in (X0)
uses the same `s(ω)`, so (X2) closes at every speed. `IMEP_g` is zero without fuel.

The friction design's constant `a0` comes out negative (−0.530 bar) once the cylinder's
`PMEP_mot` is subtracted, and the transferred Chen–Flynn slopes then give a negative motored
FMEP below about 390 rpm, inside the cranking range (open risk R9).

### Crankshaft dynamics

```
J_tot dω/dt = Tq_b − Tq_load,     J_tot = J_e + J_load                                (M2)
```

One state, `ω`, in the air-path vector. The kinetic energy `½ J_tot ω²` closes with the ledger
powers `w_ind`, `w_fric`, `w_acc`, `w_load` (test M2).

### Inertia

The Deere publishes its mass-elastic data: the six inertias of the crank train (the effective
inertia of the reciprocating parts included), the flywheel options and the crankshaft pulley
options [src:deere-ag26-mass-elastic-spreadsheet-2019 p.1] [src:deere-ag26-mass-elastic-data-2019 p.2].
Engine 1's `J_e` is their sum for the stated flywheel and pulley configuration, 1.04 kg m² (K15,
now read from the facts); the listed options span 0.64 to 1.44 kg m², the range of the
sensitivity study. The reciprocating mass per cylinder is the printed 2.687 kg (piston, rings,
pin, retainers and the small end of the rod; C10, now a fact). Corrected after the assumption
audit: until then `J_e` was 1.29 kg m², taken from a comparable Perkins generator engine's
flywheel plus an assumed 0.15 kg m², with a reciprocating mass of about 1.6 kg. The Series 60
keeps its own assumptions (K15 3.0 kg m², range 2.0–4.5; C10 3.5 kg, range 2.5–4.5); the DT
466's inertia (N19, 0.9 to 2.6 kg m²) and reciprocating mass (N20, 3.2 kg) are estimated from
the Deere data. The flywheel option of a given installation
and the driven machine's inertia `J_load` come from the scenario.

## Load models

`Tq_load` and `J_load` per scenario. Held over the tick unless stated.

| Model | Torque at the crank | Parameters | Use |
|---|---|---|---|
| Speed imposed | none; `ω(t)` prescribed, brake torque reported | `n(t)` | assembly `mode = "speed"`; LiU Diesel 2, steady test points |
| Dynamometer, speed controlled | `u = K_p (ω − ω_set) + K_i ξ`, `Tq_load = sat(u)`, `dξ/dt = (ω − ω_set) + (sat(u) − u)/(K_i τ_aw)` | `K_p`, `K_i`, `τ_aw`, torque limits, `J_dyn` | test-bench sweeps, validation runs |
| Dynamometer, torque controlled | `Tq_load = Tq_set(t) s(ω)` with (M1): prescribed, falling to zero at rest instead of driving the crank backwards | table | load steps, governor tests |
| Propeller or fan law | `Tq_load = k_i ω^(i−1)` for `ω ≥ 0`, `k_i = Tq_ref / ω_ref^(i−1)` | `i` = 3 [src:man-es-5510-0004-basic-principles-ship-propulsion-2023 p.53], reference point, `J_load` | marine auxiliary and pump drives; the engine's own cooling fan is an accessory in the thermal design |
| Constant electrical power | `Tq_load = P_el ω / (η_gen (ω² + ω_ε²))` | `P_el(t)`, `η_gen`, `J_gen` | generator sets under isochronous governing |
| Vehicle road load (placeholder) | `Tq_load = r_w F_road / (i_g i_a η_d^±1)`, `F_road = m g (C_rr cos α + sin α) + ½ ρ_amb C_d A v²`, `v = ω r_w / (i_g i_a)`, `J_load = (m r_w² + J_w) / (i_g i_a)²` | mass, `C_rr`, `C_d A`, wheel radius, ratios, grade | rigid driveline, clutch closed; the vehicle design replaces it |

`sat(u) = Tq_max tanh(u / Tq_max)` for a four-quadrant machine; an absorbing dynamometer uses
`Tq_max (1 + tanh((2u − Tq_max)/Tq_max))/2`, which stays in `[0, Tq_max]`. `η_d^±1`: divide in
traction, multiply in overrun (the placeholder uses the sign of `F_road`). The propeller law
follows from resistance proportional to the square of ship speed, power to its cube
[src:man-es-5510-0004-basic-principles-ship-propulsion-2023 p.27]; `i` above 3 covers wave
making.

## Numerical treatment

- **Evaluation order** within one call, no iteration: (A1)–(A5) → (F1) → (B1)–(B3), (C1)–(C2)
  → (I1)–(I5) → (P1) → (X0) → (W1)–(W2) → (X1) and `T_e` → (A6)–(A9) → (P2). `p_max` feeds
  friction only, and friction heat bypasses the gas, so nothing loops back.
- **Temperature inversion.** `temperature_from_h` is a Newton iteration; its starting guess is
  the cylinder's `T_e` cached at the tick start, never the previous evaluation's result,
  so the right-hand side is a pure function of `(t, y)` (plant assembly, Section 4.2).
- **Smoothness.** Every expression is C¹ or better in the states for `n > 0`: logistic and
  p-norm forms in (C1)–(C2), `tanh` in (M1), powers of positive bases. `Π_e^(1/γ)` takes a
  positive argument. In (W1) the flow factor `(ṁ/ṁ_ref)^a` is evaluated as
  `r (r² + r_ε²)^((a−1)/2)` with `r = ṁ/ṁ_ref` and `r_ε = 1e-3`: equal to `r^a` within 1e-5
  down to idle, linear in the flow below `r_ε`. With `a < 1` the bare power makes the specific
  wall heat `Q_wall/ṁ`, and with it the exhaust temperature of (X1), grow without bound as a
  coasting engine comes to rest; the linear tail keeps it bounded and the factor smooth.
- **Domain.** `n ≤ 0` or `ṁ_cyl = 0`: zero streams, `IMEP_g = 0`, `p_max = p_im`, `PMEP` from
  (P1) at the held states, and `Q_wall = P_pump` of (X0): the crank's pumping work, which no
  stream carries, leaves as wall heat so that (X2) closes. An integrator stage of a coasting
  engine reaches `n < 0` (`n s(ω) > 0`, so `P_pump ≥ 0`); at standstill both are zero.
  Fuel with `n ≤ 0` is rejected as a controller error. `f_im ∉ [0, 1]`, non-finite inputs,
  non-positive `p`, `T`: `CylinderError`.
- **Stiffness.** The cylinder adds no state. The crank time constant at rated under the
  propeller law is `J/(2 k ω)` = 0.54 s, at idle under a dynamometer the closed loop sets it;
  neither is stiff at the controller tick, and `ω` integrates with the air path (`Sdirk` or
  `Rk4`). The optional injection lag (`τ_inj` ≥ 6.8 ms at 2200 rpm) is non-stiff for ticks up
  to 10 ms with substeps.
- **Ledger.** The cylinder writes `fuel_m` (`ṁ_f`), `fuel_e` (`P_fuel`), `mb_created`, `w_ind`
  (`P_i,net`) and `q_wall` through the assembly's sink; `P_unburned` is a signal. With these
  the assembly's mass, burned-gas and energy invariants close to rounding.
- **Determinism.** No random numbers; fixed evaluation order; `libm` for `exp`, `pow`, `tanh`.

## Calibration of Engine 1

Engine 1 publishes a full-load table at eight speeds and one rated energy balance
([validation](../validation.md), Deere 4045HF285). Calibration and validation use disjoint
data: alternate speeds of the table, and at rated each published quantity is either fitted or
held out, never both.

### Inputs, not fitted

Fuel per cycle at every point is set from the published BSFC and power (`ṁ_f = BSFC × Tq ω`),
because the full-load fuel quantity is the controller's calibration, not a plant parameter.
Test conditions (25 °C, 99 kPa, 3 kPa intake restriction, 7.5 kPa exhaust back pressure, 40 °C
fuel) are boundary conditions [src:deere-4045hf285-performance-curve-86kw-2006 p.1]
[src:deere-4045hf285-performance-curve-86kw-2006 p.2].

| n (rpm) | Torque (N·m) | BSFC (g/kWh) | `ṁ_f` (kg/h) | `q_f` (mg) | BMEP (kPa) | `η_b` | Set |
|---|---|---|---|---|---|---|---|
| 2200 | 373 | 234 | 20.108 | 76.17 | 1045.6 | 0.3608 | calibration |
| 2000 | 429 | 233 | 20.935 | 87.23 | 1202.5 | 0.3624 | held out |
| 1800 | 453 | 229 | 19.554 | 90.53 | 1269.8 | 0.3687 | calibration |
| 1600 | 481 | 229 | 18.456 | 96.12 | 1348.3 | 0.3687 | held out |
| 1500 | 481 | 223 | 16.849 | 93.60 | 1348.3 | 0.3786 | calibration |
| 1400 | 480 | 225 | 15.834 | 94.25 | 1345.5 | 0.3752 | held out |
| 1200 | 480 | 221 | 13.330 | 92.57 | 1345.5 | 0.3820 | calibration |
| 1000 | 480 | 219 | 11.008 | 91.73 | 1345.5 | 0.3855 | held out |

Torque and BSFC from `rating.full_load_curve` [src:deere-4045hf285-performance-curve-86kw-2006 p.2];
`η_b` with `LHV` = 42.64 MJ/kg. BSFC is printed in whole g/kWh, ±0.2 % in fuel.

### Fitted

| Parameter | Fitted to | Data | Points |
|---|---|---|---|
| `c_v0` (with `c_v1 = c_v2 = 0`, K6; since M6 `c_v0, c_v1, c_v2` are generated from the crank-angle level, whose intake `C_d` is fitted to this air flow) | engine air flow | `air.intake_flow` 8.3 m³/min, reference 25 °C and 99 kPa (thermal A1) | rated |
| `c_0, c_n1, c_n2` of (I4), `c_q2 ≡ 0` | brake torque | `rating.full_load_curve` | 2200, 1800, 1500, 1200 rpm |
| `a0` of the friction design | motoring power | 4045TF285 `rating.friction_power` 13 kW [src:deere-4045tf285-performance-curve-2016 p.3] | 2200 rpm, sibling |
| `(hA)_ref` of (W1) | heat rejection through (N6) until M6; since M6 generated from the crank-angle level's Woschni wall heat, and heat rejection is held out | `cooling.heat_rejection` 46.4 kW | rated |
| Turbocharger scale factors (turbo design, Section 10) | boost, air flow, compressor outlet temperature | `air.intake_manifold_pressure`, `air.intake_flow`, `air.compressor_outlet_temp` | rated |

Everything else is fact, derived or assumed: geometry, `afr_s`, `LHV`, the valve-loss
coefficients, `ΔT_ch`, `θ_g`, `n_c`, `x_cv`, `γ_cyl(φ)` (LiU coefficients, K9), `η_c`, `k_θ`.

### Procedure

Python, recorded with the parameter-set hash. Steady states of the assembled plant at a point
are found by integrating to `‖dy/dt‖` below 1e-9 relative with the fuel input fixed and speed
imposed.

1. `c_v0` at rated: `η_vol = ṁ_a / (ρ_im V_d n/120)` with the plant's `p_im`, `T_im`, `p_em`.
   With the worked inputs `η_vol` = 0.792980, `η_p` = 0.999123 (`γ_im` = 1.398639), `η_T` =
   0.956915, so `c_v0` = 0.829411.
2. `a0` from the 4045TF285 motoring point by the thermal design's (F5), with this design's
   `PMEP_mot` (P1) and `p_max,mot` (P2) evaluated at the plant's motoring state at 2200 rpm.
3. `η_cal` coefficients: at each calibration point, `IMEP_g = BMEP + FMEP + PMEP` from the
   published torque, the friction model with the plant's `p_max` and `T_o` = 100 °C, and (P1)
   with the plant's manifold states; then `η_cal = IMEP_g V_d n / (120 η_otto η_c ṁ_f LHV)`.
   Least squares for three coefficients on four points.
4. `(hA)_ref` at rated from `Q_wall = Q_rej − P_fric − P_wp + Q_surf` and (W1) with the plant's
   `T_m`.
5. Turbocharger factors with the cylinder's `T_e` (turbo design, Section 10).
6. Steps 1–5 change the plant's manifold states; repeat until every parameter changes by less
   than 1e-6 relative. The worked example is the first pass with stand-in states.

As built (M3, `crates/esim-bench/src/calibrate.rs`, in Rust until the Python boundary exists):
steady states come from the kernel's Newton steady solver rather than integration. Step 1 is
applied at the target charge density (`c_v0 ← c_v0 · (W_t/W) · (p_im,t/p_im)`), so that the
volumetric level does not chase the boost error; step 5 fits `s_W,t` of the free-floating
turbine to the rated boost and `s_η` to the compressor outlet temperature through the
isentropic efficiency the published temperature implies at the model's pressure ratio; step 3
fits `η_cal` on four points (2200, 1800, 1500, 1200 rpm). A steady solve that fails after a
parameter update is retried from the neighbouring point by continuation in speed and fuel, and
if that fails the update is halved. Since the assumption audit `s_W,t` = 0.579 and `s_η` =
1.351 ([audit report](../reports/audit-deere-4045.md), Section 4). `η_cal` must stay inside
(0, 1]: it scales the fuel-air Otto efficiency of the same compression ratio, which no real cycle
exceeds.

Corrected after the assumption audit: the M3 calibration modelled a wastegate (E14) whose
opening pressure (141.7 kPa) was fitted to the boost, fitted `s_W,t` = 0.344 to a smoke
constraint at 1000 rpm (E16: the published full-load fuel equals the controller's smoke-limited
fuel) and fitted `η_cal` on five points, 1000 rpm included; it converged in 20 iterations with
`c_v0` = 0.8423, `η_cal` coefficients (1.0681, −0.3431, 0.1136), `a0` = −0.853 bar and
`(hA)_ref` = 51.31 W/K ([M3 report](../reports/m3-deere-4045hf285.md)). The rating has no
wastegate, so E16 is now a check: the smoke-limited fuel at 1000 rpm is 6.9 % below the
published fuel, reported. The wastegated procedure is kept for the named alternative E17.

### Held out

| Quantity | Threshold ([validation](../validation.md)) | Depends on | Not fitted to it because |
|---|---|---|---|
| Torque and BSFC at 2000, 1600, 1400 and 1000 rpm | ±3 %, ±4 % | `η_cal` polynomial (interpolation; extrapolation at 1000 rpm), friction, PMEP, air path | `η_cal` used the other four speeds |
| Exhaust temperature at rated, 463 °C (turbocharger outlet [src:deere-4045hf285-performance-curve-86kw-2006 p.2]) | ±40 K | fuel energy, air flow, `Q_wall` level, surface loss, manifold wall, turbine work | no parameter uses it |
| Friction power at rated, 22 kW (4045HF285, without the fan by the maker's definition) | none in validation.md; ±10 % in the thermal design | `a0` from the sibling, compared at the measurement's oil temperature A41 like the `a0` fit | thermal design; fails since the assumption audit (−40.9 %) |
| Exhaust volume flow, 20 m³/min | none; reported | `ṁ_e`, `T_e`, back pressure | consistency of flow and temperature together |
| Boost band 122–150 kPa for the calibration [src:deere-ctm104-base-engine-2014 p.616] | inside the band | turbo and `η_vol` | the band brackets the fitted 135.8 kPa, a weak check |
| Air-fuel ratio 28:1 | reported | `ṁ_a / ṁ_f` | the sheet's volumetric air flow gives 28.8:1; the 2.8 % gap is the thermal design's R1 |

Not validated, stated plainly:

- **Air flow at rated** is the only air-flow datum and calibrates `c_v0`. The validation table
  lists it as checkable; with one point it can be a calibration or a check, not both. The sibling
  cannot take its place (R1).
- **Heat rejection at rated** calibrated `(hA)_ref` until M6 (since then it is held out, R2), so it was not held out as
  [validation.md](../validation.md) and the thermal design state. The alternative, fitting
  `(hA)_ref` to the exhaust temperature, would hold heat rejection out instead; the two cannot
  both be held out while the wall-heat level comes from this engine's data (R2).
- Part load: no data for this engine. `η_cal`'s fuel dependence, `θ_g`, `η_c` and the wall-heat
  scaling are unvalidated on Engine 1.

### Why the sibling 4045TF285 is not used for air flow or wall heat

- Air flow: the TF285 sheet gives 7.3 m³/min at 100 kPa boost without charge air cooling
  [src:deere-4045tf285-performance-curve-2016 p.3]. With its intake at the compressor outlet
  (about 388.6 K for an assumed compressor efficiency of 0.72), its volumetric efficiency is
  0.96 against the HF285's 0.79 on the same head. A 20 % gap that charge heating cannot explain
  (`√T` scaling gives 8 %) rules out transferring `c_v0`.
- Wall heat: the TF285's 54 kW heat rejection [src:deere-4045tf285-performance-curve-2016 p.2]
  belongs to a marine auxiliary build with a water-cooled exhaust manifold
  ([thermal and friction](thermal-and-friction.md), "Wall node on a control volume"), so it
  contains exhaust heat that (W1) does not model.

## LiU Diesel 2 mapping (M2)

### Submodels

LiU Diesel 2 has engine speed as an external input and four states
[src:liu-ekberg-2018-sne-open-mvem-hd-diesel p.2]. Its cylinder submodels
[src:liu-ekberg-2018-sne-open-mvem-hd-diesel p.4], parameters from `ice_param.mat`
[src:liu-diesel2-software-2018]:

| LiU submodel | LiU equation | This design, M2 parameter set | Difference |
|---|---|---|---|
| Cylinder air flow | Eq. 13, constant `η_vol` = 0.900156, `R_a` = 287 | (A1) with `c_v0 = η_vol`, `c_v1 = c_v2 = 0`, `η_p ≡ 1`, `ΔT_ch = 0` | `R_a` from `esim-thermo` (287.0343): flow −1.195e-4 relative |
| Fuel flow | Eq. 14, `u_f` mg/cycle | (F1), `k_inj = 1`, no lag | none |
| Equivalence ratio | Eq. 15, `AF_s` = 14.7 | (B1) with fuel C H_1.938484182653, for which `esim-thermo` gives `afr_s` = 14.700000000001 | none beyond the flow difference |
| Indicated efficiency | Eq. 17–18, `c_γ`, `c_cal` | (I2)–(I4): `c_γ` as LiU; `c_0 = c_cal,0`, `c_n1 = c_n2 = 0`, `c_q1, c_q2` from `c_cal,1, c_cal,2`; `η_soi ≡ 1` | none |
| Combustion efficiency | none | `CombustionEfficiency::Complete`, `η_c ≡ 1` | none |
| Pumping | Eq. 19, `c_PMEP` | (P1), `c_p0, c_p1` as LiU, `c_i = c_e = 0` | none |
| Friction | Eq. 20, polynomial in fuel and speed | friction model variant `LiuPolynomial` in the friction module (thermal design owns it), `Friction::liu` on the crank | none: the crank passes `q_f` and `n` |
| Cylinder-out temperature | Eq. 21, `η_sc` = 1.0713, `γ_a` = 1.401, `c_pa` = 1011, `q_HV` = 42.9 MJ/kg | exhaust closure `LiuIdealCycle`: `T_e` from Eq. 21, `h_e = h(T_e, f_e)` from `esim-thermo`, `Q_wall` the residual of (X2) | exhaust enthalpy from variable properties; LiU's own manifold model uses constant `c_pe` |
| Manifold heat loss | Eq. 22, `c_em,h` | exhaust manifold component (plant assembly), not the cylinder | — |
| Engine speed | input | load model "speed imposed" | none |
| Smoke constraint | `λ_min` = 1.3 | `λ_smoke` = 1.3, margin output | none |

`LHV` = 42.9 MJ/kg, `T_f = T_REF` (no fuel sensible enthalpy), `e_mol` from the M2 fuel
(86 026 J/kg). The M2 set is a parameter set, not code: no LiU source is copied into
`esim-plant`.

### Comparison points

The turbomachinery design's points, LiU states `[p_c, p_im, p_em, ω_tc]` given, `u_thr = 1`,
`u_wg = 0`, `T_im` = 304 K. LiU values from `esim_liu::evaluate` with `Params::from_json` of the
fixture `crates/esim-liu/tests/fixtures/ice_param.json`; this design's values with the M2
parameter set.

| Point | n (rpm) | `u_f` (mg) | `p_im` (Pa) | `p_em` (Pa) |
|---|---|---|---|---|
| D | 800 | 40 | 128000 | 135000 |
| A | 1200 | 100 | 175000 | 190000 |
| B | 1500 | 150 | 245000 | 270000 |
| C | 1800 | 200 | 345000 | 380000 |

| Point | `W_cyl` LiU (kg/s) | `W_cyl` here | `φ` here | `η_ig` LiU | `η_ig` here | `M_ig` LiU (N·m) | `M_ig` here | `M_pump` (both) | `T_e` LiU (K) | `T_e` here |
|---|---|---|---|---|---|---|---|---|---|---|
| D | 0.1131957425 | 0.1131822152 | 0.2078065000 | 0.4842003700 | 0.4841969971 | 396.71971826 | 396.716955 | 26.955769 | 538.20651755 | 538.230975 |
| A | 0.2321397063 | 0.2321119648 | 0.3799890285 | 0.4918695370 | 0.4918633435 | 1007.50823542 | 1007.495549 | 42.561431 | 711.70937372 | 711.753445 |
| B | 0.4062444861 | 0.4061959383 | 0.4071311020 | 0.4999299082 | 0.4999231881 | 1536.02773196 | 1536.007085 | 62.068509 | 741.16063903 | 741.207891 |
| C | 0.6864702744 | 0.6863882387 | 0.3854961159 | 0.5035335061 | 0.5035270783 | 2062.79964918 | 2062.773317 | 81.575587 | 720.01077276 | 720.055635 |

Expected agreement: `W_cyl` −1.195e-4 relative at every point (the gas constant); `η_ig` and
`M_ig` within 1.4e-5 relative (`φ` follows the flow); `M_pump` identical; `T_e` within +0.05 K
(Eq. 21's `q_in` follows the flow). These differences are the property differences and nothing
else: with `R_a` forced to 287 the two agree to 1e-12 relative.

### Implied wall heat and the shape of (W1)

With LiU's `T_e` and this design's properties, the residual of (X2) is the wall heat LiU's
fitted exhaust model implies:

| Point | `f_e` | `Q_wall` (W) | share of fuel energy |
|---|---|---|---|
| D | 0.218849 | 9816.2 | 0.1430 |
| A | 0.395612 | 32452.1 | 0.1261 |
| B | 0.423109 | 55118.7 | 0.1142 |
| C | 0.401199 | 85343.5 | 0.1105 |

All positive and falling with load, as the scaling of
[src:mit-ocw-2-61-2017-lec18-engine-heat-transfer p.10] says. Fitting `(hA)_ref` of (W1) at C
with `θ_g` = 0.7 and the wall at 380 K reproduces D, A and B to +1.1 %, +8.8 % and +7.9 %; with
`θ_g` 0.3 point D falls to −21 %. This is the evidence for K13, and it rests on LiU's exhaust
model fitted to Scania measurements with 5.2 K mean error
[src:liu-ekberg-2018-sne-open-mvem-hd-diesel p.5 Table 2].

## Degradation hooks

Plain parameters written by the degradation layer between segments; new-engine values in
brackets.

| Hook | Enters | Stress statistics the plant records |
|---|---|---|
| `k_inj` injector flow factor [1], `Δq_inj` [0] | (F1) | injected quantity histogram, rail pressure, fuel temperature |
| `k_η,inj` spray quality factor on `η_cal` [1] | (I2) | as above |
| `Δθ_soi` timing offset [0] | (I5) | — |
| `a_c,wear` combustion degradation added to `a_c` [0] | (C1) | time at `λ < λ_smoke + 0.2` |
| `k_vol` breathing factor on `η_n` [1] (valve deposits, air path restrictions not modelled elsewhere) | (A3) | hours |
| `x_bb` blow-by fraction of trapped charge [0] | a third stream `ṁ_bb = x_bb ṁ_cyl` at `(h_e, f_e)` to the crankcase boundary, `ṁ_e` reduced by it | `p_max` and load histograms |
| `k_wall` deposit factor on `(hA)_ref` [1] | (W1) | time at temperature |

Blow-by is new-engine zero because the published limit (at most 100 L/min
[src:deere-4045hf285-performance-curve-86kw-2006 p.2]) is a wear limit, not a nominal value.

## Test plan

Tests live in `crates/esim-plant/tests/cylinder.rs` and `crates/esim-plant/tests/crank.rs`
(module tests for private functions), each with a doc comment stating the physics it checks,
each running in well under a second. Unless stated: Deere parameters, fuel C H_1.8, standard dry
air, the rated worked inputs. Relative tolerance 1e-9 on printed expected values unless stated
(the printed digits are rounded; compare to the digits shown).

### Verification: energy reference

- **V1 Mole-change term.** `e_mol(1)` = 80 687.17 J/kg; equal to `(y/4)/M_fuel · R_u T_REF`
  within 1e-12 relative; independent of `f_in` (evaluate the source with `f_in` = 0 and 0.3,
  equal to 1e-14 relative).
- **V2 Absolute enthalpies.** Adiabatic, no work, `λ` = 2, air at 300 K, fuel at `T_REF`,
  `η_c = 1`, `LHV` = 42.64 MJ/kg. (a) This design: `T_e` from (X1). (b) Independent: fuel
  absolute enthalpy at `T_REF` from `LHV` and the NASA polynomials' absolute enthalpies
  (`Nasa7::h_over_rt`, which include formation enthalpy) of products and air; solve the
  absolute-enthalpy balance for the product temperature. Both give `T_e` = 1514.296568 K,
  `|a − b|` < 1e-6 K; without the `e_mol` term (a) gives 1512.207144 K.

### Verification: closure

- **V3 Energy closure.** (X2) residual below 1e-12 × `ṁ_f LHV` at the rated inputs and at 200
  random points (seeded) over `n` 600–2400 rpm, `q_f` 0–120 mg, `p_im` 90–300 kPa, `Π_e`
  0.8–2.5, `f_im` 0–0.4, `T_m` 250–420 K. At rated: `h_e` = 728 652.76 J/kg, `T_e` = 884.323 K
  when `Q_wall` is set to 37 973.51 W; with `(hA)_ref` = 49.5138 W/K and `T_m` = 398.15 K,
  (W1) returns 37 973.5 W.
- **V4 Mass closure.** `ṁ_e − ṁ_cyl − ṁ_f` = 0 within 1e-15 relative at the same points.
- **V5 Burned-gas closure.** `ṁ_e f_e − ṁ_cyl f_im − ṁ_f (1 + afr_s η_c)` within 1e-15
  relative; `f_e ∈ [0, 1]` and fresh air leaving (B4) ≥ 0 for `λ` ∈ [1e-3, 50], `f_im` ∈ [0, 1].
- **V6 Assembled cylinder edge.** A plant of two volumes (intake at fixed boundary, exhaust to a
  fixed boundary through an orifice) with the cylinder between them, speed imposed, integrated
  for 2 s: mass, burned gas and energy including the ledger (`fuel_m`, `fuel_e`, `mb_created`,
  `w_ind`, `q_wall`) close within 1e-10 relative of the throughput.

### Verification: submodels and limits

- **V7 Combustion efficiency.** The table of (C2) to 6 digits; `η_c ≤ min(L, λ)` everywhere;
  `η_c` = 0 at `λ` = 0; `η_c` → 1 as `ṁ_f` → 0.
- **V8 Zero fuel.** `ṁ_f` = 0: `f_e = f_im`, `e_mol` term 0, `IMEP_g` = 0, `T_g,eff = T_im`.
  With additionally `PMEP = 0` (`c_p0 = c_p1 = c_i = c_e = 0`) and `(hA)_ref = 0`: `h_e = h_im`
  bit-for-bit.
- **V9 Rich and no air.** `λ` = 0.5: `η_c` = 0.500000, fresh air leaving 0 within 1e-6 of
  `ṁ_cyl`. `f_im` = 1 (no fresh air) with fuel: `η_c` = 0, `P_fuel` = `ṁ_f [c_f (T_f − T_REF) +
  T_REF R_p]`, `f_e` = 1.
- **V10 Volumetric efficiency.** Rated inputs: `η_vol` = 0.792980 with `c_v0` = 0.829411,
  `η_p` = 0.999123, `η_T` = 0.956915. `Π_e = 1` gives `η_p = 1` exactly; `Π_e = 2`, `γ` = 1.4
  gives 0.964407 for `r_c` = 19 (`(19 − 2^(1/1.4))/18`).
- **V11 Pumping and peak pressure.** Rated: `PMEP` = 0.915923 bar with `ρ_em` = 0.967974 kg/m³;
  motored stand-in state: 0.620335 bar. `p_max` = 154.976 bar (`x_r` = 0.026318, `T_1` =
  362.261 K); unfueled `p_max = p_im r_c^1.35` (51.1197 bar at 96 kPa).
- **V12 Timing.** `Δθ` = 5°: `η_soi` = 0.975610, and `T_e` rises; with `Q_wall` fixed, `ṁ_e Δh_e`
  equals `−ΔP_i,net` within 1e-12 relative.
- **V13 Smoothness.** Central differences of `ṁ_e h_e`, `f_e` and `Tq_ind` in `p_im`, `p_em`,
  `T_im`, `q_f` and `ω`, step 1e-6 relative, agree with forward differences to 1e-4 across
  `λ` = 1, `Π_e` = 1 and `ω` = `ω_ε`.
- **V14 Errors.** Negative or non-finite pressure, temperature, `q_f`, `f_im ∉ [0,1]`, fuel with
  `n ≤ 0`: `CylinderError`; `n = 0` without fuel: zero streams.

### Verification: crankshaft and loads

`J` = 1.29 kg m² unless stated.

- **M1 Spin-down.** Constant `Tq_f` = 50 N·m, no other torque, `ω0` = 100 rad/s: `ω(1 s)` =
  61.240310 rad/s (linear; `s(ω) = 1` to 1e-26 there); the crank stops near 2.58 s and does not
  reverse: `ω ≥ −1e-9` after 5 s.
- **M2 Kinetic energy.** Any run: `½ J (ω1² − ω0²)` equals the integrated `w_ind − w_fric −
  w_acc − w_load` within 1e-10 relative (same integrator stages).
- **M3 Propeller law.** `k` = 373 / 230.38346² = 0.00702759 N·m s², constant `Tq_b` = 200 N·m,
  from rest: `ω(t) = ω* tanh(t/τ_p)`, `ω*` = 168.698755 rad/s, `τ_p = J/(k ω*)` = 1.088107 s,
  `ω(1 s)` = 122.380307 rad/s; RK4 at 1 ms within 1e-8 relative.
- **M4 Dynamometer.** `K_p` = 20 N·m s/rad, `K_i` = 100 N·m/rad, no saturation: closed-loop poles
  −7.751938 ± 4.174546 i s⁻¹; a 100 N·m step in `Tq_b` at `ω_set` settles to `|ω − ω_set|` <
  1e-6 rad/s within 3 s and `Tq_load` → `Tq_b`.
- **M5 Constant power.** `P_el` = 50 kW, `η_gen` = 0.95: steady `Tq_load ω` = 52 631.58 W above
  50 rad/s within `ω_ε²/ω²` relative.
- **M6 Injection lag** (when enabled). Step in `q_cmd` at 800 rpm, `z` = 4: 63.2 % of the step
  after `τ_inj` = 18.75 ms.

### M2 comparison (LiU Diesel 2)

- **R1 Cylinder signals.** At D, A, B, C the table in
  [Comparison points](#comparison-points): this design's values within 1e-9 relative of the
  printed digits; against LiU, `W_cyl` −1.19504e-4 ± 1e-9, `η_ig` and `M_ig` within 1.5e-5,
  `M_pump` within 1e-12, `T_e` within 0.05 K. With `R_a` overridden to 287 (test-only build
  option): all within 1e-12 of LiU.
- **R2 Implied wall heat.** `Q_wall` residuals of the table in
  [Implied wall heat](#implied-wall-heat-and-the-shape-of-w1) within 0.5 W; all positive.
- **R3 Torque with LiU friction.** With the friction module's `LiuPolynomial` variant, `M_ice`
  at D, A, B, C equals `esim_liu`'s 306.99601718, 863.35058753, 1340.89682905, 1815.41038231
  N·m within 2e-5 relative.

### Validation (Engine 1, after calibration)

Thresholds from [validation.md](../validation.md); the comparison report lists each with the
parameter-set hash and the production tolerance where printed (±5 % gross power):

- Torque and BSFC at 2000, 1600, 1400 and 1000 rpm: ±3 % and ±4 %.
- Exhaust temperature at rated, turbocharger outlet: ±40 K (first pass +21.5 K; M3 +33.5 K;
  after the assumption audit +35.4 K).
- Friction power at rated, 4045HF285, 22 kW without the fan: ±10 % (thermal design; M3 +9.9 %
  with a 9.49 kW fan counted in; initial audit −40.9 % when calibrated on the 4045TF285 sheet;
  post-audit −5.63 % at A41 / +1.79 % at motored oil temp after calibrating `crank.a0_pa` on
  the 4045HF285's own 1800 rpm 13 kW friction point, passing).
- Exhaust volume flow at rated: reported (first pass −1.6 %; M3 +2.9 %; after the audit +3.1 %).
- Consistency, not validation: air flow, boost and compressor outlet temperature at rated
  reproduce their fitted values within the steady-state tolerance; heat rejection is held out
  since M6 (+0.28 % after the audit).

The test is `crates/esim-bench/tests/m3_deere.rs`; the cylinder bank also exposes the
diagnostic signals `cyl.imep_g_pa`, `cyl.pmep_pa`, `cyl.phi`, `cyl.q_wall_w`, `cyl.eta_vol` and
`cyl.mdot_fuel_kg_per_s` that the comparison reads.

## Rust API sketch

New modules in `crates/esim-plant`: `cylinder.rs` (bank model, parameters, errors), `crank.rs`
(crankshaft rate, torques), `load.rs` (load models). No allocation in evaluation; enum
dispatch; `libm` for transcendentals.

```rust
use esim_thermo::{ThermoError, WorkingGas};
use crate::volume::{GasPoint, Stream};

/// Bank geometry (facts or derived).
pub struct Geometry {
    pub bore_m: f64, pub stroke_m: f64, pub rod_m: f64, pub n_cyl: u32, pub r_c: f64,
}
impl Geometry {
    pub fn v_d_m3(&self) -> f64;            // total displacement
    pub fn v_c_cyl_m3(&self) -> f64;        // clearance volume per cylinder
    pub fn piston_area_m2(&self) -> f64;
    pub fn mean_piston_speed(&self, n_rpm: f64) -> f64;
}

/// Liquid fuel; the gaseous stoichiometry lives in the WorkingGas.
pub struct FuelData {
    pub lhv_j_per_kg: f64, pub cp_liquid_j_per_kg_k: f64,
    pub rho_ref_kg_per_m3: f64, pub t_rho_ref_k: f64, pub beta_per_k: f64,
}

pub struct VolumetricEfficiency {
    pub c_v: [f64; 3],                      // (A3), n̂ in 1000 rpm
    pub residual_correction: bool,          // (A4) on/off
    pub dt_charge_k: f64,                   // (A5); 0 disables
}

pub enum CombustionEfficiency {
    Complete,
    Smoke { a_c: f64, b_c: f64, p: f64 },   // (C1)-(C2)
}

pub struct IndicatedEfficiency {
    pub c_gamma: [f64; 3],                  // (I3)
    pub c_n: [f64; 3],                      // c_0, c_n1, c_n2 of (I4)
    pub c_q1: [f64; 2], pub c_q2: [f64; 3], // LiU fuel quadratic; zeros disable
    pub k_theta_per_deg2: f64,              // (I5)
}

pub struct Pumping { pub c_p0_pa: f64, pub c_p1: f64, pub c_i: f64, pub c_e: f64 }   // (P1)
pub struct PeakPressure { pub n_c: f64, pub x_cv: f64 }                             // (P2)

pub struct WallHeat {
    pub ha_ref_w_per_k: f64, pub mdot_ref_kg_per_s: f64,
    pub exponent: f64,                      // 0.8
    pub theta_g: f64,
}

pub enum ExhaustClosure {
    /// (X1) with (W1): exhaust enthalpy predicted, wall heat modelled.
    EnergyBalance(WallHeat),
    /// LiU Diesel 2 Eq. 21; wall heat is the residual of (X2).
    LiuIdealCycle { eta_sc: f64, gamma_a: f64, cp_a_j_per_kg_k: f64 },
}

pub struct CylinderParams {
    pub geometry: Geometry, pub fuel: FuelData,
    pub vol: VolumetricEfficiency, pub comb: CombustionEfficiency,
    pub ind: IndicatedEfficiency, pub pump: Pumping, pub peak: PeakPressure,
    pub exhaust: ExhaustClosure, pub lambda_smoke: f64,
    pub injection_lag: bool,
}

/// Degradation hooks; Default is the new engine.
#[derive(Clone, Copy, Default)]
pub struct CylinderWear {
    pub k_inj: f64, pub dq_inj_kg: f64, pub k_eta_inj: f64, pub dtheta_soi_deg: f64,
    pub a_c_wear: f64, pub k_vol: f64, pub x_blowby: f64, pub k_wall: f64,
}

/// Inputs of one evaluation; everything but the two points is held over the tick.
pub struct CylinderInputs<'a> {
    pub im: &'a GasPoint, pub em: &'a GasPoint,
    pub n_rpm: f64,
    pub q_fuel_kg: f64,                     // per cylinder and cycle, after the optional lag
    pub dtheta_soi_deg: f64,                // command minus calibrated map
    pub t_metal_k: f64, pub t_fuel_k: f64,
    pub t_e_guess_k: f64,                   // cached at the tick start
    pub wear: &'a CylinderWear,
}

pub struct CylinderOutput {
    pub intake: Stream,                     // im -> cylinder, carries im's h and f
    pub exhaust: Stream,                    // cylinder -> em, (ṁ_e, h_e, f_e)
    pub blowby: Stream,                     // cylinder -> crankcase boundary; zero when new
    pub mdot_fuel_kg_per_s: f64,
    pub mdot_b_created_kg_per_s: f64,
    pub p_fuel_w: f64,                      // (E3), ledger fuel_e
    pub p_unburned_w: f64,                  // (E4), signal
    pub imep_g_pa: f64, pub pmep_pa: f64, pub p_max_pa: f64,
    pub q_wall_w: f64,
    pub lambda: f64, pub eta_c: f64, pub eta_ig: f64, pub eta_vol: f64,
    pub t_e_k: f64, pub x_r: f64, pub t_ivc_k: f64, pub lambda_trapped: f64,
    pub smoke_margin: f64,                  // λ − λ_smoke
}

pub enum CylinderError {
    InvalidParameter { name: &'static str, value: f64 },
    InvalidInput { name: &'static str, value: f64 },
    FuelWithoutSpeed,
    Thermo(ThermoError),
}

pub struct CylinderBank { /* params, gas, derived constants: c_i, c_e, e_mol(1), ... */ }
impl CylinderBank {
    pub fn new(params: CylinderParams, gas: WorkingGas) -> Result<Self, CylinderError>;
    pub fn evaluate(&self, x: &CylinderInputs) -> Result<CylinderOutput, CylinderError>;
    /// Optional injection lag: d q_f / dt.
    pub fn fuel_rate(&self, q_cmd_kg: f64, q_f_kg: f64, n_rpm: f64, wear: &CylinderWear) -> f64;
    /// Mole-change term e_mol(η_c) (J per kg fuel), (E2).
    pub fn e_mol_j_per_kg(&self, eta_c: f64) -> f64;
}

impl CylinderOutput {
    /// Net indicated torque Tq_ind (N m) at crank speed ω, (M1).
    pub fn indicated_torque_n_m(&self, v_d_m3: f64, omega: f64, omega_eps: f64) -> f64;
    /// P_i,net = Tq_ind ω (W), the ledger term w_ind.
    pub fn p_ind_net_w(&self, v_d_m3: f64, omega: f64, omega_eps: f64) -> f64;
}

// crank.rs
pub struct Crankshaft { pub j_kg_m2: f64, pub omega_eps_rad_per_s: f64 }
pub struct CrankTorques { pub ind: f64, pub fric: f64, pub acc: f64, pub load: f64 }
impl Crankshaft {
    /// Friction torque from FMEP with the smooth sign (M1).
    pub fn friction_torque_n_m(&self, v_d_m3: f64, fmep_pa: f64, omega: f64) -> f64;
    pub fn accessory_torque_n_m(&self, p_acc_w: f64, omega: f64) -> f64;
    /// dω/dt of (M2) and the four ledger powers.
    pub fn rate(&self, omega: f64, tq: &CrankTorques, j_load_kg_m2: f64) -> (f64, [f64; 4]);
}

// load.rs
pub enum Load {
    SpeedImposed,
    DynoSpeed { k_p: f64, k_i: f64, tau_aw_s: f64, tq_max_n_m: f64, absorbing: bool, j_kg_m2: f64 },
    DynoTorque { j_kg_m2: f64 },
    PowerLaw { exponent: f64, tq_ref_n_m: f64, omega_ref: f64, j_kg_m2: f64 },
    ConstantPower { eta_gen: f64, j_kg_m2: f64 },
    Vehicle(VehicleLoad),
}
pub struct LoadInputs { pub omega_set: f64, pub tq_cmd_n_m: f64, pub p_el_w: f64, pub grade_rad: f64 }
impl Load {
    /// Load torque and, for DynoSpeed, the integrator rate dξ/dt.
    pub fn torque(&self, omega: f64, xi: f64, u: &LoadInputs, rho_amb: f64) -> (f64, f64);
    pub fn inertia_kg_m2(&self) -> f64;
}
```

## Parameter build for the three engines

| Item | Deere 4045HF285 | Series 60 12.7 L | DT 466 EPA04 |
|---|---|---|---|
| Fuel command unit | mass per stroke (L16 internal, assumed) | mm³/stroke as printed in the CARB order, through `ρ_f` | mm³/stroke, through `ρ_f` |
| `f_im` | 0 (no EGR [src:deere-ctm502-level16-hpcr-2015 p.136]) | 0 | EGR: burned fraction from the EGR loop |
| `η_vol` level | rated air flow | no 12.7 L air flow published: `c_v0` from the sibling 14 L generator set's air flow and manifold pressure at 1800 rpm (sibling data, scaling only) | no air flow published: `c_v0` = 0.90 from LiU Diesel 2, assumed; boost at two points per rating checks it with the turbo model |
| `η_cal` | full-load table, alternate points | two points per rating; alternate rating codes held out | torque at two points per rating; alternate ratings held out |
| `(hA)_ref` | rated heat rejection | sibling 14 L energy balance scaled by (W1) (sibling data, scaling only) | no heat data: `(hA)_ref` per displacement from Engine 1, assumed |
| Valve geometry for (P1) | facts | service manual, when extracted | service manual, when extracted |
| Inertia | K15 read from the printed mass-elastic data (1.04 kg m²) | assumed, 3.0 kg m² (K15) | estimated from the Deere mass-elastic data (N19) |

The Series 60 and DT 466 rows are the planned sources; their calibrations follow this design's
procedure with the data in [validation.md](../validation.md).

## Assumptions

Each is labelled where used; "Sensitivity" is the range of its one-at-a-time study.

| # | Assumption | Value | Sensitivity |
|---|---|---|---|
| K1 | Fuel composition | C H_1.8 | 1.80–1.93 |
| K2 | Fuel lower heating value | 42.64 MJ/kg (Series 60: 42.87 MJ/kg since the assumption audit) | 42.4–43.0 |
| K3 | Liquid fuel specific heat | 2000 J/(kg K) | 1800–2200 |
| K4 | Fuel thermal expansion | 8.3e-4 K⁻¹ | 7–9e-4 |
| K5 | Charge heating at intake | 15 K | 5–25 K |
| K6 | Volumetric efficiency independent of speed for Engine 1 (one air-flow point); superseded at M6: `c_v` generated from the crank-angle level | `c_v1 = c_v2 = 0` | ±5 % at 1000 rpm, linear in speed |
| K7 | Combustion efficiency lean-side form | `a_c` 0.05, `b_c` 0.12, `p` 20 | `a_c` 0.02–0.1, `b_c` 0.08–0.2 |
| K8 | Smoke-limited `λ` | 1.3 | 1.2–1.5 |
| K9 | `γ_cyl(φ)` coefficients transfer from LiU Diesel 2 | LiU `c_γ` | `c_γ1` ±50 % |
| K10 | Timing sensitivity | 1.0e-3 deg⁻² | 0.5–2e-3 |
| K11 | Peak pressure: polytropic exponent, constant-volume fraction; since M6 `n_c` only, `x_cv` generated from the crank-angle level | 1.35, 0.15 | 1.30–1.38, 0.05–0.3 |
| K12 | Valve flow: mean lift fraction, discharge coefficient; since M6 the exhaust valve's `C_d` of the crank-angle level (Deere 0.42–0.78; Series 60 and DT 466 0.58–0.72 since the assumption audit) | 0.6, 0.6 | product ±30 % |
| K13 | Wall-heat scaling exponent and gas-temperature weight; superseded at M6: generated from the crank-angle level | 0.8, 0.7 | 0.7–0.8, 0.5–0.9 |
| K14 | Wall temperature is the metal node | `T_m` | `T_m` + 50 K |
| K15 | Engine inertia (Deere: a fact since the assumption audit, 1.04 kg m², options 0.64–1.44) | Deere 1.29 kg m² before the audit; Series 60 3.0 kg m² | Deere 0.9–1.8 before the audit; Series 60 2.0–4.5 |
| K16 | Injection lag, when enabled | `60/(n z)` | 0.5–2 × |
| K17 | Standstill regularization speed | 2 rad/s | 0.5–5 rad/s |
| K18 | Unburned fuel booked as burned-gas mass | — | as fresh air |
| K19 | No rail-pressure or pilot effect on `η_ig` | — | — |
| K20 | Pressure at intake valve closing equals manifold pressure | — | ±5 % |
| K21 | Worked-example stand-ins: `T_im` 333.15 K, `p_em` 240 kPa, motoring manifold states | — | replaced by plant values |

## Open risks

- **R1. Air flow is calibration only.** One published air flow fixes `c_v0`; the sibling's
  volumetric efficiency differs by 20 % on the same head, so neither transfer nor validation of
  air flow is possible for Engine 1. Off-rated air flow rests on K6 and the turbocharger model,
  checked only through torque at the held-out speeds. Since M6 the speed dependence comes from
  the crank-angle level's valve flows instead of K6; the level is still fixed by one point.
- **R2. Heat rejection becomes a calibration target.** [validation.md](../validation.md) and the
  thermal design say heat rejection is predicted; this design fits the wall-heat level to it so
  that the exhaust temperature stays held out, as required for the exhaust model. Both can be
  held out once the crank-angle model computes wall heat with Woschni's published constants
  [src:csu-woschni-heat-transfer-notes] at the calibration points and supplies `(hA)_ref`; until
  then one of the two is fitted. The validation table and the thermal design's text need to
  reflect the choice. **Resolved at M6:** `(hA)_ref` comes from the crank-angle level with
  Woschni's published constants; heat rejection is held out (46.60 kW against 46.4 kW,
  [M6 report](../reports/m6-crank-angle.md)).
- **R3. What the rated exhaust temperature tests.** With `Q_wall` from heat rejection, the
  rated prediction is a whole-engine energy balance; it does not test the friction split or
  `η_ig`, only fuel energy, air flow, the energy reference, surface and manifold losses and
  turbine work. The `±40 K` check is meaningful but narrow.
- **R4. Part load is unvalidated** for all three engines (no data). `θ_g`, `η_cal`'s fuel
  dependence and `η_c` carry the part-load behaviour on assumptions and the LiU-implied shape
  only.
- **R5. Valve-loss estimate.** (P1)'s flow term is quasi-steady with assumed `κ_L` and `C_d`;
  it sets `PMEP_mot`, which shifts the friction constant `a0` and the fitted `η_cal`, but not the
  rated energy split (R3).
- **R6. Exhaust manifold pressure at rated** is not published; the turbine model's `p_em`
  enters `η_p`, `PMEP` and the turbine outlet temperature.
- **R7. Motored wall heat.** (W2) gives `T_g,eff = T_im` without fuel, so a hot engine heats
  its motored charge on average; real motored engines lose heat near top dead centre. Affects
  motored exhaust temperature and overrun cooling of the exhaust line only.
- **R8. Location of the published exhaust temperature.** The sheet does not print it; the
  facts read it as turbocharger outlet. At the manifold it would compare with `T_em` = 865.5 K
  (592.3 °C), 129 K above the published value, which would fail.
- **R9. Negative friction at cranking speed.** With `PMEP_mot` = 0.620 bar from (P1), the
  friction design's `a0` = −0.530 bar and its motored FMEP turns negative below about 390 rpm.
  The friction design needs a low-speed floor or a cranking model; the cylinder side is not
  affected.
- **R10. Inertia from a comparable engine.** The Perkins flywheel is a generator-set flywheel;
  industrial Deere flywheels of other SAE sizes differ. Governor transients and speed-sensor
  fault signatures scale with `J`.
