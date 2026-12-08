# Thermal and friction models

Design of the mean-value plant's heat exchangers (charge air cooler, EGR cooler, radiator), wall
and pipe heat losses on the exhaust side, the engine thermal network (metal, coolant, oil,
thermostat, radiator and fan), and engine friction with accessory and motoring losses. It is
written so that the code and its tests can be built from it without further research.

Each parameter carries one provenance class from [architecture.md](../architecture.md#parameters-and-provenance):
**fact**, **derived**, **calibrated** or **assumed**. Assumptions are numbered (A1, A2, …) and
collected in [Assumptions](#assumptions) with the sensitivity study each one needs. Worked
numbers for Engine 1 (Deere 4045HF285, 86 kW at 2200 rpm) are given throughout; they are the
expected values of the tests in [Test plan](#test-plan).

## Contents

1. [Scope and coupling](#scope-and-coupling)
2. [Properties and the energy reference](#properties-and-the-energy-reference)
3. [Heat exchanger core](#heat-exchanger-core)
4. [Charge air cooler](#charge-air-cooler)
5. [EGR cooler](#egr-cooler)
6. [Exhaust wall and aftertreatment heat transfer](#exhaust-wall-and-aftertreatment-heat-transfer)
7. [Engine thermal network](#engine-thermal-network)
8. [Friction, motoring and accessories](#friction-motoring-and-accessories)
9. [Time constants and integration](#time-constants-and-integration)
10. [Degradation hooks](#degradation-hooks)
11. [Test plan](#test-plan)
12. [Rust API sketch](#rust-api-sketch)
13. [Parameter build for the three engines](#parameter-build-for-the-three-engines)
14. [Assumptions](#assumptions)
15. [Open risks](#open-risks)

## Scope and coupling

```mermaid
flowchart LR
  subgraph Fast[Air path and crankshaft, controller tick]
    C[Compressor outlet volume] -->|stream| CAC[Charge air cooler]
    CAC -->|stream, h reduced| IM[Intake manifold volume]
    EM[Exhaust manifold volume] -->|stream| EGRC[EGR cooler]
    EGRC -->|stream| EGRV[EGR valve]
    CYL[Cylinders] -->|wall heat residual| L[(Heat ledger)]
    FR[Friction, accessories] -->|friction work| L
    EGRC -->|heat to coolant| L
    EM -->|heat to wall| L
    CAC -->|heat to cooling air| L
  end
  subgraph Slow[Thermal network, same tick]
    M[Metal T_m] <--> CL[Coolant T_c]
    O[Oil T_o] <--> CL
    O <--> M
    CL --> TH[Thermostat] --> RAD[Radiator]
    FAN[Fan] --> RAD
    W[Exhaust wall T_w] --> AMB[Ambient]
    M --> AMB
  end
  L --> M
  L --> O
  L --> CL
  L --> W
  CL -.->|T_c held over step| EGRC
  O -.->|T_o: viscosity| FR
  W -.->|T_w held over step| EM
  FAN -.->|cooling air flow| CAC
```

The coolers are algebraic components on the stiff air path: they modify the enthalpy of a
stream passing between two control volumes and hold no state. The thermal network holds every
temperature state with a time constant of seconds or longer. Heat crosses from one side to the
other only through the heat ledger ([Time constants and integration](#time-constants-and-integration)),
which makes the transfer exact to rounding.

Out of scope: the in-cylinder energy balance and peak pressure (cylinder design; this document
consumes the wall-heat residual and `p_max` it provides), turbocharger maps, catalyst chemistry
and soot loading (aftertreatment design; this document provides only the substrate heat transfer),
and controller logic for fan clutches and electric thermostats (controller design; this document
takes their commands as inputs).

## Properties and the energy reference

### Gas

Gas states and streams use `esim-thermo`: internal energy is zero at `T_REF_K` = 298.15 K for
every composition, `h = u + R T`, and formation enthalpies are excluded, so a control volume
obeys `d(m u)/dt = Σ ṁ h + Q` exactly. A stream carries `(ṁ, h, f)`; a point carries
`(p, T, f, R, cp, γ, h, ρ)` ([`esim-plant` volume module](../../crates/esim-plant/src/volume.rs)).

All gas-side heat flows in this document are computed from enthalpy differences, never from a
single `cp`:

```
Q_max,gas = |ṁ| · [h(T_in, f) − h(T_other, f)]                       (G1)
c̄p        = [h(T_in, f) − h(T_other, f)] / (T_in − T_other)          (G2)
            = cp(T_in, f)                     when |T_in − T_other| < 1e-6 K
C_gas     = |ṁ| · c̄p                                                  (G3)
h_out     = h_in − Q / |ṁ|                                            (G4)
```

`T_other` is the temperature the gas could at most reach, the inlet temperature of the other
fluid. With the secant `c̄p` of (G2), `ε = 1` removes exactly `Q_max,gas`, and the gas leaves at
`T_other`. The outlet stream keeps `ṁ` and `f`; its temperature is never needed by the cooler
because the downstream volume receives `h_out` directly. Composition does not change in a cooler
(water condensation in the EGR cooler is excluded, A12).

Transport properties are needed only for the exhaust-side heat transfer coefficients. They are
power laws fitted to the air table of [src:lienhard-2024-a-heat-transfer-textbook-6e p.769
Table A.6] over 300–1000 K, and used for burned gas too (A13):

```
μ(T) = 1.854e-5 Pa s · (T / 300 K)^0.716     max deviation 1.5 % from the table
k(T) = 0.0264 W/(m K) · (T / 300 K)^0.790    max deviation 1.2 %
Pr   = 0.71
```

### Coolant

Coolant is aqueous ethylene glycol of mass fraction `x_EG`. The engines' coolant is a 50 % by
volume premix, 52.7 % glycol by mass through the glycol maker's table (A14; corrected after the
assumption audit, which found 50 % to be the volume fraction, not the mass fraction). The
property model accepts 40 to 60 % by mass and interpolates between the printed rows. From the
MEGlobal correlations [src:meglobal-2024-ethylene-glycol-product-guide p.20 Figure 8, p.29 Figure 17]:

```
cp  = 4186.8 J/(kg K) · (A + B ϑ + C ϑ²),  ϑ in °C, A, B, C for x_EG     (L1)
      x_EG = 50 %:  A = 0.81485, B = 7.3219e-4, C = 0
ρ   = 999.0 kg/m³ · (a + b x + c x²),       x = x_EG in percent,         (L2)
      coefficients a, b, c per temperature (°F) in Figure 17, linear interpolation in temperature
```

Figure 8 is in cal/(g K) (pure water gives 1.0038 at 0 °C); the factor 4186.8 converts it, and
the conversion is tested. Figure 17 is specific gravity referred to water at 60 °F (999.0 kg/m³);
its coefficients are implemented as printed, linearly interpolated in temperature between rows
and the nearest row outside them. At 90 °C and 50 %: `cp` = 3688 J/(kg K), `ρ` = 1018.4 kg/m³
(interpolated 194 °F), `ρ cp` = 3.755 MJ/(m³ K). The printed 200 °F row (93.3 °C) gives
1015.95 kg/m³, the 1016 kg/m³ anchor the worked numbers of this document were sized with; the
installation sizings below convert rated coolant flows at that anchor value.

The coolant is a lumped liquid: its energy state is `C_c T_c` with `C_c = ρ cp V` evaluated at
the node temperature. Because `ρ cp` varies by 2 % between 20 and 100 °C, the node uses enthalpy
as its state when exact conservation over warm-up is tested: `∫ ρ(ϑ) cp(ϑ) dϑ` from 25 °C,
closed-form per table segment, whose temperature derivative is `ρ cp` at that temperature (see
[Engine thermal network](#engine-thermal-network)).

### Oil

Kinematic viscosity follows ASTM D341 [src:astm-d341-viscosity-temperature-equations], in the
form restated by [src:technicaltoolboxes-astm-d341-knowledge-base Eq. 1–3]:

```
log10 log10 Z = A − B log10 T                         T in K                     (V1)
Z = ν + 0.7 + exp(−1.47 − 1.84 ν − 0.51 ν²)            ν in cSt (mm²/s)            (V2)
ν = (Z − 0.7) − exp(−0.7487 − 3.295 (Z − 0.7) + 0.6119 (Z − 0.7)² − 0.3193 (Z − 0.7)³)   (V3)
```

`A` and `B` follow from two measured points `(ν1, T1)`, `(ν2, T2)` with `Zi` from (V2):

```
B = [log10 log10 Z1 − log10 log10 Z2] / [log10 T2 − log10 T1]
A = log10 log10 Z1 + B log10 T1
```

For Plus-50 II 15W-40, the oil the Deere manual recommends, `ν` = 128 cSt at 40 °C and 15.6 cSt
at 100 °C [src:deere-plus-50-ii-product-specification-sheet p.1] (fact), giving **A = 8.21247,
B = 3.16068** (derived). Predicted values, used as test expectations:

| T (°C) | −20 | 0 | 20 | 40 | 60 | 80 | 90 | 100 | 110 | 120 |
|---|---|---|---|---|---|---|---|---|---|---|
| ν (cSt) | 13 552 | 1774.6 | 396.40 | 128.00 | 53.582 | 27.016 | 20.235 | 15.600 | 12.331 | 9.961 |

The exponential corrections in (V2) and (V3) are below 1e-3 cSt for ν above 2 cSt, so they matter
only for very hot or heavily diluted oil; they are kept so that the fit stays valid there. The
API works in m²/s and converts to cSt internally.

Oil density and heat capacity: 850 kg/m³ and 2000 J/(kg K) (A15). Friction uses the kinematic
viscosity ratio; dynamic viscosity would differ by the density ratio, under 5 % between 40 and
120 °C, raised to the viscosity exponent (A16).

## Heat exchanger core

One core model serves the charge air cooler, the EGR cooler, the oil cooler and the radiator.

### Effectiveness

With capacity rates `C_h`, `C_c`, `C_min = min(C_h, C_c)`, `C_max = max(C_h, C_c)`,
`R = C_min/C_max`, `NTU = UA / C_min`, the heat flow from hot to cold is
[src:lienhard-2024-a-heat-transfer-textbook-6e p.135 eqns. 3.16–3.18]:

```
Q = ε(NTU, R) · C_min · (T_h,in − T_c,in)                                         (H1)
```

For a gas stream, `C_min (T_h,in − T_c,in)` is evaluated through (G1)–(G3) so that it equals
`Q_max,gas` exactly when the gas is the minimum-capacity side.

Closed forms [src:lienhard-2024-a-heat-transfer-textbook-6e p.136 eqns. 3.20–3.21, p.139 Table 3.1]:

```
Parallel flow:        ε = [1 − exp(−(1 + R) NTU)] / (1 + R)                          (E1)
Counterflow:          ε = [1 − exp(−(1 − R) NTU)] / [1 − R exp(−(1 − R) NTU)]          (E2)
                      ε = NTU / (1 + NTU)                         for |1 − R| < 1e-9    (E2')
Crossflow, C_max mixed, C_min unmixed:
                      ε = (1/R) · {1 − exp[−R (1 − exp(−NTU))]}                       (E3)
Crossflow, C_min mixed, C_max unmixed:
                      ε = 1 − exp{−[1 − exp(−NTU R)] / R}                             (E4)
Any arrangement, R = 0 (other side isothermal):
                      ε = 1 − exp(−NTU)                                                (E0)
```

(E1)–(E4) tend to (E0) as `R → 0`; the code switches to (E0) for `R < 1e-9` to avoid the
0/0 in (E3) and (E4).

The crossflow forms for "neither stream mixed" in Table 3.1 are approximations split at
`R = 0.3` and `NTU = 1` and are discontinuous there, which would break Newton iterations of the
implicit air-path integrator. They are not used. A crossflow exchanger names its physically mixed
side (radiator: coolant; charge air cooler: none, modelled as cooling air mixed, A3), and the
code picks (E3) or (E4) according to whether that side is currently `C_max` or `C_min`. The two
forms agree at `R = 1`, so the switch is continuous; the error of (E3) against the
both-unmixed form of Table 3.1 is 0.7 % at the Deere charge air cooler's rated point (`NTU` =
1.234, `R` = 0.067: 0.6924 against 0.6991).

### Conductance against flow

The overall conductance combines the two film conductances in series with the fouling
resistances, which are degradation states [src:lienhard-2024-a-heat-transfer-textbook-6e p.97 eqn. 2.36]:

```
1/UA = 1/(hA)_h + 1/(hA)_c + R_f,h + R_f,c          (K/W)                          (U1)
(hA)_i = (hA)_i,ref · (|ṁ_i| / ṁ_i,ref)^n_i                                         (U2)
```

The wall conduction resistance of thin cores is folded into the film terms. Exponents:

| Side | `n_i` | Basis |
|---|---|---|
| Turbulent tube flow: charge air, EGR gas, coolant | 0.8 | `Nu ∝ Re^0.8` of the Colburn and Dittus–Boelter equations [src:lienhard-2024-a-heat-transfer-textbook-6e p.382 eqns. 7.39a–c]; `Re ∝ ṁ` at fixed geometry |
| Fin-side cooling air (charge air cooler, radiator) | 0.8 | A4 |
| Laminar channels (aftertreatment substrate) | 0 | fully developed laminar `Nu` is constant [src:lienhard-2024-a-heat-transfer-textbook-6e p.401 Table 7.4] |

Property variation of `μ`, `k` and `Pr` with temperature in the turbulent films is neglected (A5).

The reference film conductances come from one design point. With the design `UA_ref` (from the
design effectiveness by inverting (E1)–(E4) numerically, a monotone 1-D root find) and the
fraction `β_h` of the clean resistance on the hot side (A6):

```
(hA)_h,ref = UA_ref / β_h,      (hA)_c,ref = UA_ref / (1 − β_h)                     (U3)
```

`β_h` matters only off-design: it sets how strongly `UA` follows each side's flow.

### Zero, small and reversed flow

- `ṁ_h = 0` or `ṁ_c = 0` exactly: `Q = 0`. As `ṁ → 0`, `NTU ∝ ṁ^(−0.2) → ∞`, `ε → 1` and
  `Q = ε C_min ΔT → 0` continuously, so no regularisation is needed.
- Reversed gas flow (`ṁ < 0` from `restriction_stream`): the stream that passes the cooler is the
  one leaving the downstream volume; the cooler acts on it with the same equations and `|ṁ|`.
- `T_h,in < T_c,in` (cold-start EGR, cold charge air): (H1) gives negative `Q`, heat flows to the
  gas. No sign assumption is made anywhere.

### Pressure drop

The gas-side pressure drop is an `esim_flow::Orifice` on the same connection, so the cooler adds
no new flow law. Its mass flow is linear in area, so the effective area for a pressure drop
`Δp_ref` at mass flow `ṁ_ref` is exact in one evaluation:

```
A_eff = ṁ_ref / ṁ_orifice(A = 1 m², C_d = 1; p_up = p_down + Δp_ref, p_down, T_up, f)   (P1)
```

Fouling narrows the flow passages (EGR cooler, see [Degradation hooks](#degradation-hooks)).

## Charge air cooler

### Model

Air-to-air crossflow core between the compressor outlet volume and the intake manifold volume.
Pipes on either side are lumped into those volumes. Per tick:

```
ṁ   = Orifice(A_eff,cac).mass_flow(p_co, p_im)          signed, from restriction_stream
C_h = |ṁ| c̄p                       (G2), T_other = T_air,cool,in
C_c = ṁ_cool,air · cp_air(T_amb)
UA  = (U1) with ṁ_h = |ṁ|, ṁ_c = ṁ_cool,air
Q   = ε_E3(UA / C_min, R) · C_min · (T_co − T_air,cool,in)
h_im,in = h_co − Q / |ṁ|
```

`T_air,cool,in` is ambient plus any upstream heating of the cooling air (a condenser, or none).
The cooling-air mass flow comes from the fan and ram air ([Radiator and fan](#radiator-and-fan))
and is held over the tick. `Q` leaves through the cooling air: it is booked to the ledger as
heat added to the cooling air, which raises the radiator's air inlet temperature when the
charge air cooler sits in front of the radiator (A7).

The core's own heat capacity is neglected, so the cooler has no state (A8, open risk R5).

### Parameters for an engine with data sheets

| Parameter | Method | Deere 4045HF285 | Class |
|---|---|---|---|
| Rated charge-air flow `ṁ_ref` | `air.intake_flow` at the sheet's standard conditions | 8.3 m³/min [src:deere-4045hf285-performance-curve-86kw-2006 p.2] at 25 °C, 99 kPa (A1): 0.16003 kg/s | fact, derived |
| CAC inlet temperature | `air.compressor_outlet_temp` | 152.4 °C at 25 °C ambient [src:deere-4045hf285-performance-curve-86kw-2006 p.2] | fact |
| Heat rejected | `cooling.cac_heat_rejection` | 14.3 kW [src:deere-4045hf285-performance-curve-86kw-2006 p.2] | fact |
| Design outlet temperature | from `h(T_out) = h(T_in) − Q/ṁ` | 64.19 °C | derived |
| Design effectiveness | `(T_in − T_out)/(T_in − T_amb)` | 0.6924 | derived |
| Cooling-air capacity rate `C_c,ref` | cooling-air temperature rise 25 K across the stack at the design point (A2) | (46.4 + 14.3) kW / 25 K = 2428 W/K | assumed |
| `UA_ref` | invert (E3) at `R` = 162.1/2428 = 0.0668 | `NTU` = 1.2341, `UA_ref` = 200.08 W/K | calibrated |
| `β_h` | A6 | 0.5 | assumed |
| `Δp_ref` | `air.cac.pressure_drop.max` at rated flow (A9) | 13 kPa [src:deere-4045hf285-performance-curve-86kw-2006 p.2] | fact, assumed use |
| `A_eff,cac` | (P1) with `p_down` = intake manifold pressure at rated | from `air.intake_manifold_pressure` (pressure reference from the fact) | derived |

Consistency check, reported with the build: the derived outlet temperature 64.2 °C exceeds the
sheet's "Max CAC Out Temp @ 77°F (25°C) Amb." of 60 °C [src:deere-4045hf285-performance-curve-86kw-2006 p.2]
by 4.2 K. With the air flow taken from the stated air–fuel ratio instead (28:1 × 20 kg/h fuel =
0.1556 kg/s) the outlet temperature is 61.6 °C. The gap is the uncertainty of the volumetric
air-flow reference condition (open risk R1); the build uses the air-flow fact and records the
alternative.

Off-design, with the cooling air unchanged, the model gives (test expectations, constant capacity
rates):

| Charge flow / rated | `UA` (W/K) | `NTU` | `ε` | `Q` (kW) at rated temperatures |
|---|---|---|---|---|
| 1.00 | 200.08 | 1.2341 | 0.69240 | 14.30 |
| 0.50 | 145.98 | 1.8009 | 0.82333 | 8.50 |
| 0.25 | 99.26 | 2.4490 | 0.90669 | 4.68 |

## EGR cooler

### Model

Gas-to-coolant exchanger between the exhaust manifold volume and the EGR valve (Navistar DT466
EPA04, Deere Interim Tier 4). The engine coolant node is the cold side, at `T_c` held over the
tick; the coolant flow through the cooler is a fixed fraction `φ_egr` of pump flow (A10).
Counterflow (E2) is used (A11); since `C_coolant ≫ C_gas` (R below 0.05) the arrangement changes
`ε` by under 1 %.

```
C_h = |ṁ_egr| c̄p,      T_other = T_c
C_c = φ_egr ṁ_pump cp_c(T_c)
UA  = (U1), gas side n = 0.8, coolant side n = 0.8
Q   = ε_E2 · C_min · (T_em − T_c)        → ledger: heat to coolant node
h_out = h_em − Q / |ṁ_egr|
```

The gas side holds most of the resistance (`β_h` = 0.9, A6): gas film coefficients are an order
of magnitude below liquid ones.

### Parameters

| Parameter | Method | Class |
|---|---|---|
| Design effectiveness | from `air.egr.cooler_outlet_temp`, the exhaust manifold temperature and coolant temperature at one published point: `ε = (T_g,in − T_g,out)/(T_g,in − T_c)`, the definition used by [src:styles-2010-deer-egr-cooler-fouling-factors p.11] | derived when the fact exists |
| Design effectiveness without a fact | 0.85, sensitivity 0.70–0.95 (A17) | assumed |
| `ṁ_ref` | rated EGR flow from `air.egr.rate` and the rated air flow, or from the air-path calibration | derived or calibrated |
| `UA_ref` | invert (E2) | calibrated |
| Gas-side `Δp_ref`, `A_eff` | the EGR valve and cooler are one restriction in series; the cooler's share is folded into the valve's discharge coefficient unless a cooler pressure drop is published | calibrated |

Condensation of water from the EGR gas below its dew point is excluded (A12); with the coolant
above 80 °C in normal operation the gas stays above the dew point, but not during cold starts
(open risk R7).

## Exhaust wall and aftertreatment heat transfer

Heat loss on the exhaust side lowers turbine inlet temperature and delays aftertreatment
light-off, so it is modelled where a temperature is consumed: the exhaust manifold (turbine
inlet), the turbine outlet pipe and each aftertreatment brick.

### Wall node on a control volume

The exhaust manifold, including the pipe to the turbine and the turbine housing (A18), is a
control volume with one lumped wall node:

```
Q_gw  = (hA)_g · (T_gas − T_w),     (hA)_g = (hA)_g,ref (|ṁ_ex| / ṁ_ex,ref)^0.8      (W1)
C_w dT_w/dt = Q_gw − Q_wa                                                           (W2)
Q_wa  = (hA)_o (T_w − T_amb) + ε_r σ A_o (T_w⁴ − T_amb⁴)                            (W3)
```

`Q_gw` enters the volume's `VolumeRate::add_heat` as `−Q_gw` and the ledger as heat to the wall.
`T_gas` is the volume's temperature, consistent with a well-mixed volume. A water-cooled manifold
(Deere 4045TF285 marine variant) replaces `T_amb` in (W3) by `T_c` and books `Q_wa` to the coolant.

At steady state with `T_w` fixed, a well-mixed volume gives `T_out − T_w = (T_in − T_w)/(1 + NTU)`
with `NTU = (hA)_g / (ṁ c̄p)`, where the LiU model [src:liu-ekberg-2018-sne-open-mvem-hd-diesel p.4 Eq. 22]
has `exp(−NTU)` with the wall at ambient. The two agree to first order in `NTU`; at `NTU` = 0.1
the temperature drops are 0.09091 and 0.09516 of the inlet excess (a test case).

Parameters:

| Parameter | Method | Class |
|---|---|---|
| `(hA)_g,ref` | Gnielinski with Filonenko friction factor [src:lienhard-2024-a-heat-transfer-textbook-6e p.383 eqns. 7.41–7.42] on the runner diameter `D` and inner area, at rated flow and the transport properties above | derived from geometry (assumed when geometry is not published) |
| `C_w` | casting mass × 420 J/(kg K) (cast iron [src:lienhard-2024-a-heat-transfer-textbook-6e p.753 Table A.1]) | assumed mass (A19) |
| `ε_r` | 0.6, oxidized cast iron 0.57–0.66 [src:lienhard-2024-a-heat-transfer-textbook-6e p.560 Table 10.1], extrapolated above 260 °C | assumed (A20) |
| `(hA)_o`, `A_o` | outer area from geometry; natural convection 5 W/(m² K) (A21) | assumed |
| `σ` | 5.670374e-8 W/(m² K⁴) [src:lienhard-2024-a-heat-transfer-textbook-6e p.44] | fact |

Worked estimate for the Deere 4045 (runner diameter 50 mm, 0.6 m, 12 kg, outer area 0.15 m²,
all A19): at rated (`ṁ` = 0.166 kg/s, 750 K, `μ` = 3.57e-5 Pa s, `k` = 0.0544 W/(m K))
`Re` = 1.18e5, `f` = 0.0174, `Nu` = 205, `h` = 224 W/(m² K), `(hA)_g` = 21.1 W/K;
`C_w` = 5.0 kJ/K. Outside, convection 5 W/(m² K) plus radiation linearised at 750 K
(`4 ε_r σ T³` = 57 W/(m² K)) give 9.3 W/K. The rated energy balance below bounds the result.

### Flow-through segments and aftertreatment bricks

A pipe segment not modelled as a volume, and each aftertreatment brick, acts on the stream like
a heat exchanger whose other side is an isothermal solid (E0):

```
Q = [1 − exp(−NTU)] · |ṁ| c̄p (T_in − T_s),    NTU = hA / (|ṁ| c̄p)                  (W4)
C_s dT_s/dt = Q − Q_s,amb
```

For a substrate, `hA = Nu k(T_gas) / D_h · S_v V_brick` with `Nu` = 2.976 for square channels at
fixed wall temperature [src:lienhard-2024-a-heat-transfer-textbook-6e p.401 Table 7.4], `D_h` the
channel width and `S_v` the geometric surface area per volume from the cell density and wall
thickness (aftertreatment facts, assumed when absent). `Q_s,amb` uses (W3) through the can and
insulation. The aftertreatment design adds reaction heat to `C_s dT_s/dt`.

### Rated energy balance (Deere 4045HF285)

All values at rated speed and power [src:deere-4045hf285-performance-curve-86kw-2006 p.2]:
fuel 20 kg/h, brake 86 kW, coolant 46.4 kW, charge air cooler 14.3 kW, exhaust 463 °C, air
0.16003 kg/s at 25 °C. With a lower heating value of 42.64 MJ/kg (A22; `fuel.lower_heating_value`
replaces it when a fact exists), burned fraction `f` = 0.5203 (`λ` = 1.985) and exhaust enthalpy
from the project's reference (the mole-change term of combustion at the reference temperature,
about 0.08 MJ/kg of fuel, is left out of this table):

```
fuel power                       236.89 kW
brake                             86.00
coolant                           46.40
charge air cooler                 14.30
exhaust out − air in (enthalpy)   78.64
residual                          11.55 kW  (4.9 % of fuel)
```

The residual is the heat lost from the engine surface, the exhaust manifold, the turbine housing
and the exhaust pipe up to the measurement point. The model must close its own balance to
rounding (verification) and its predicted `Q_surface + Q_wa` at rated is compared with this
residual (validation, [Test plan](#test-plan)).

## Engine thermal network

### Nodes

| Node | State | Capacity | Deere 4045HF285 value |
|---|---|---|---|
| Metal (block, head, liners, pistons) | `T_m` | `C_m = φ_m m_dry c_ci` | `m_dry` = 491 kg [src:deere-4045hf285-performance-curve-86kw-2006 p.2], `φ_m` = 0.75 (A23), 420 J/(kg K): 154.7 kJ/K |
| Coolant (engine jacket, radiator, hoses) | `T_c` | `ρ cp (V_eng + V_ext)` | `V_eng` = 8.5 L [src:deere-omrg37407-powertech-e-operators-manual-2018 p.146], `V_ext` = 8.5 L (A24): 63.7 kJ/K at 90 °C |
| Oil (sump and galleries) | `T_o` | `ρ_o c_o V_o` | `V_o` = 13.0 L (oil pan option 1903) [src:deere-omrg37407-powertech-e-operators-manual-2018 p.149]: 22.1 kJ/K |
| Thermostat wax | `T_wax` | first-order lag `τ_wax` | 10 s (A25) |
| Exhaust manifold wall | `T_w` | (W2) | 5.0 kJ/K |
| Aftertreatment substrates | `T_s,i` | per brick | aftertreatment design |

The radiator core and hoses are lumped into the coolant node; the coolant is one well-mixed node
(A26). Splitting it into engine and radiator nodes would add a transit time constant of about
`V_rad ρ cp / (ṁ cp)` ≈ 1.5 s, which the macro step resolves easily, but no published data could
calibrate the split.

### Equations

```
C_m dT_m/dt = (1 − x_pc) Q_wall + (1 − x_fo) P_fric − G_mc (T_m − T_c) − G_mo (T_m − T_o) − Q_surf   (N1)
C_c dT_c/dt = G_mc (T_m − T_c) + G_oc (T_o − T_c) + Q_egr + P_wp + Q_wa,wet − Q_rad              (N2)
C_o dT_o/dt = x_pc Q_wall + x_fo P_fric + G_mo (T_m − T_o) − G_oc (T_o − T_c)                    (N3)
τ_wax dT_wax/dt = T_c − T_wax                                                                   (N4)
Q_surf = G_sa (T_m − T_amb) + ε_r σ A_eng (T_m⁴ − T_amb⁴)                                       (N5)
```

Heat sources, all booked through the ledger:

- `Q_wall` (W): the cylinder's energy residual, `ṁ_f LHV + Σ ṁ_in h_in − Σ ṁ_out h_out − P_ind`,
  provided by the cylinder model per cycle-averaged tick. Taking it as the residual makes the
  whole-engine energy balance exact and leaves heat rejection as a prediction to be validated, not
  a calibrated quantity. `x_pc` is the fraction reaching the oil through the pistons (piston
  cooling jets and ring pack), 0.10 (A27).
- `P_fric` (W): `FMEP · V_d n / (2 · 60)` from [Friction](#friction-motoring-and-accessories), a
  fraction `x_fo` = 0.5 (A28) to the oil (bearings, valve train), the rest to the metal (rings, skirts).
- `P_wp` (W): water pump shaft power, dissipated in the coolant.
- `Q_egr` (W): EGR cooler duty; `Q_wa,wet`: wet-manifold duty, when present.

`Q_rad` is the radiator duty below. On the Deere 4045 the oil cooler is coolant-cooled (oil cooler
drain plug in the cooling-system procedure [src:deere-omrg37407-powertech-e-operators-manual-2018 p.112]),
so all oil heat reaches the coolant and the published heat rejection includes it.

### Heat rejection as the validation quantity

At steady state, (N1)–(N3) summed give

```
Q_rad = Q_wall + P_fric + P_bearing + P_wp + Q_egr + Q_wa,wet − Q_surf              (N6)
```

`P_bearing` is the turbocharger bearing friction, which the shaft balance deposits in the oil
(turbomachinery design, Section 7): 1.4 kW at the Deere's rated point with the scaled viscous
coefficient (E2), 3 % of the heat rejection, so the identity includes it (as built in M3).

(N6) is the engine heat rejection to coolant, compared with `cooling.heat_rejection` (46.4 kW
for the Deere [src:deere-4045hf285-performance-curve-86kw-2006 p.2]) at ±10 %
([validation.md](../validation.md)). At the mean-value level the cylinder design fits its
wall-heat level `Q_wall` to this value, so (N6) is a calibration target there and exhaust
temperature is the held-out quantity ([cylinder design](cylinder-and-crankshaft.md)); `P_fric`
comes from the friction calibration and `Q_surf` from (N5) with assumed coefficients. The splits
`x_pc`, `x_fo` and the conductances only move heat between nodes and do not change (N6).
Heat rejection becomes a held-out quantity once the crank-angle level supplies `Q_wall`.

### Conductances

Fixed by assumed design temperature differences at rated, steady state (A29): metal above coolant
by 35 K, oil above coolant by 15 K, metal–oil exchange small (`G_mo` = 50 W/K, A30). The Deere
worked values take coolant at 90 °C, metal at 125 °C, ambient 25 °C, `P_fric` = 17.67 kW from
the friction model, `P_wp` = 0.69 kW, and `Q_wall` from (N6) solved for the published heat
rejection. The full build uses the cylinder model's `Q_wall` instead; the conductances then
change in proportion.

```
G_sa   = 5 W/(m² K) × A_eng = 20.6 W/K,  A_eng = envelope area 2(LW + LH + WH) = 4.11 m²
         (dimensions 860 × 612 × 1039 mm [src:deere-4045hf285-performance-curve-86kw-2006 p.2]),
         ε_r = 0.6 (A21, A20)
Q_surf = 20.6 × 100 + 0.6 σ 4.11 (398.15⁴ − 298.15⁴) = 4.46 kW,  linearised 55.9 W/K
Q_wall = 46.4 − 17.67 − 0.69 + 4.46 = 32.50 kW
Q_oil  = x_pc Q_wall + x_fo P_fric = 3.25 + 8.83 = 12.09 kW   → G_oc = Q_oil / 15 K = 806 W/K
Q_m→c  = (1 − x_pc) Q_wall + (1 − x_fo) P_fric − Q_surf = 33.62 kW   → G_mc = Q_m→c / 35 K = 961 W/K
```

These conductances are derived from assumptions and set only the transient (warm-up) behaviour;
they are the first parameters to recalibrate if warm-up data for any registry engine is found.

### Coolant pump

`ṁ_pump = k_pump · ṁ_pump,ref · (n / n_ref)`, with `ṁ_pump,ref` from `cooling.coolant_flow`
(207 L/min at 2200 rpm [src:deere-4045hf285-performance-curve-86kw-2006 p.2]) and `k_pump` a
degradation state (1 when new). Shaft power by the affinity cube law, `P_wp = P_wp,ref (n/n_ref)³`,
with `P_wp,ref = Δp_ref V̇_ref / η_wp`, `Δp_ref` = 100 kPa, `η_wp` = 0.5 (A31): 0.69 kW.

### Thermostat

A wax element senses `T_wax` (N4). Its lift `y ∈ [0, 1]` follows the heating branch from start-to-open
`T_open` to fully open `T_full` and returns along a branch shifted down by the hysteresis width
`w`. The memory is a play operator with state `ξ`:

```
ξ ← min(max(ξ, T_wax), T_wax + w)                 (committed once per accepted step)
y = clamp((ξ − T_open) / (T_full − T_open), 0, 1)
ṁ_rad = ṁ_pump [x_leak + (1 − x_leak) y],  ṁ_bypass = ṁ_pump − ṁ_rad
```

While `T_wax` rises, `ξ = T_wax`: opening starts at `T_open`. While it falls, `ξ = T_wax + w`: the
valve closes at `T_open − w`. After a reversal, `y` holds until `T_wax` has moved by `w`. Inside an
integration step the right-hand side evaluates the clamp with the stage's `T_wax` and the committed
`ξ`, so the right-hand side is continuous; `ξ` is updated only after the step is accepted.

| Parameter | Deere 4045HF285 | Class |
|---|---|---|
| `T_open` | 82 °C [src:deere-4045hf285-performance-curve-86kw-2006 p.2]; test range for the 82 °C rating 80–84 °C [src:deere-omrg37407-powertech-e-operators-manual-2018 p.114] | fact |
| `T_full` | 95 °C [src:deere-4045hf285-performance-curve-86kw-2006 p.2] (the manual's test table gives 94 °C nominal) | fact |
| `w` | 2 K, half the 4 K initial-opening tolerance band; sensitivity 0–4 K (A32) | assumed |
| `x_leak` | 0.02 (A33) | assumed |
| `τ_wax` | 10 s, sensitivity 5–30 s (A25) | assumed |

Faults (stuck open, stuck closed) override `y`. An electrically heated or map-controlled thermostat
adds a heating term to (N4) driven by a controller command.

### Radiator and fan

Crossflow, coolant mixed (`C_max` on the coolant side at all normal flows), air unmixed:

```
C_c = ṁ_rad cp_c(T_c),   C_a = ṁ_air cp_air(T_air,in)
T_air,in = T_amb + Q_cac / C_a                (charge air cooler in front, A7)
UA  = (U1), coolant n = 0.8, air n = 0.8 (A4), fouling R_f,rad,air + R_f,rad,c
Q_rad = ε_E3/E4(UA/C_min, R) · C_min · (T_c − T_air,in)
ṁ_air = ρ_amb [V̇_fan,ref s_fan (n_fan / n_fan,ref) + c_ram v_vehicle]
```

The top-tank temperature is `T_c` (single node). The fan's volume flow scales with speed, and its
power with the cube of speed [src:doe-2003-improving-fan-system-performance-sourcebook p.8]; the
density factor is the standard fan-law extension (A34):

```
P_fan = P_fan,ref (n_fan / n_fan,ref)³ (ρ_amb / ρ_ref) s_fan³
```

`s_fan ∈ [0, 1]` is the drive state: 1 for a direct drive (Deere industrial and generator
engines), a clutch command from the controller for on/off fan drives (trucks), or a viscous-clutch
law `s_fan = clamp((T_air,behind − T_v1)/(T_v2 − T_v1), s_min, 1)` with its own parameters when
documented.

Sizing from data sheets, a limit-sized installation (A35): the radiator just meets the
installation's minimum air-to-boil requirement. For the Deere: at ambient 47 °C (minimum
air-to-boil temperature [src:deere-4045hf285-performance-curve-86kw-2006 p.2]) the top tank
reaches 110 °C (maximum top tank temperature, same page) with the thermostat fully open, rated
heat rejection 46.4 kW, coolant flow 207 L/min:

```
C_c   = 207/60000 m³/s × 1016 kg/m³ × 3703 J/(kg K) = 12.99 kW/K   (at 95 °C)
C_a   = 2428 W/K   (A2, same cooling air as the charge air cooler)
T_air,in = 47 + 14.3 kW / 2428 W/K = 52.89 °C
ε C_min = 46.4 kW / (110 − 52.89) K = 812.5 W/K,   ε = 0.33462,  R = 0.18689
NTU (E3) = 0.42395,  UA_ref = 1029.3 W/K
```

Fan: the 86 kW industrial rating has the 22 in suction fan RE532346, which takes 2.0 kW at
2200 rpm at the drive ratio 0.92 (fan to engine speed); the neighbouring ratios 0.83 and 1.00
take 1.5 and 2.5 kW [src:deere-acc04-engine-fan-performance-2017 p.4] (A36, now read from the
fact). The fan speed is the drive ratio times engine speed. `V̇_fan,ref` follows from `C_a`
(2.41 kg/s of air) at the fan's reference speed, which honours the drive ratio. Corrected after
the assumption audit: until then the fan was the generator-drive fan, 5.2 kW at 1800 rpm
[src:deere-4045hf285-genset-spec-sheet-2016 p.1] on a direct drive, 9.49 kW at 2200 rpm.

## Friction, motoring and accessories

### Brake torque

For a four-stroke engine with displacement `V_d` and speed `n` (rpm):

```
T_brake = V_d / (4π) · (IMEP_g − PMEP − FMEP) − Σ T_acc                            (F1)
P = MEP · V_d · n / 120                                                            (F2)
```

`IMEP_g` and `PMEP` come from the cylinder model. Accessory torques `T_acc = P_acc / ω`.

### Friction mean effective pressure

Chen–Flynn form [src:chen-flynn-1965-sae-650733], as restated by
[src:tadros-2025-chen-flynn-friction-marine-df Eq. 4], with an oil-viscosity factor and wear
hooks:

```
FMEP = k_wear · (a0 + a_p p_max + a_c c_m + a_cc c_m²) · (ν(T_o) / ν_ref)^n_v + ΔFMEP_wear   (F3)
c_m  = 2 S n / 60                                                                  (F4)
ν_ref = ν(T_o,ref)
```

`p_max` is the cycle peak cylinder pressure from the cylinder model (the motored value when
unfueled). The slope coefficients use the Chen–Flynn heavy-duty diesel correlation restated as
`FMEP [bar] = 0.137 + P_m/200 + 0.162 c_m` [src:larsen-2015-dtu-machinery-systems-large-ships p.76]
[src:tadros-2025-chen-flynn-friction-marine-df p.4] (A37), replacing the earlier 3 L light-duty
Torino negative-curvature polynomial [src:finesso-2025-heat-release-from-testbed-data Eq. 16]
whose flat speed slope missed the two-speed 4045HF285 motoring curve:

```
a_p  = 0.005                                     (Pa/Pa)
a_c  = 16 200                                    (Pa per m/s)
a_cc = 0                                         (Pa per (m/s)²)
a0   = calibrated (below)
```

### Viscosity correction

Total friction falls with oil viscosity because the hydrodynamic contacts dominate; valve-train
friction rises as the oil thins [src:burke-2011-bath-phd-thermal-lubrication-control p.46–47].
The factor `(ν/ν_ref)^n_v` represents the net effect. Two measurements reviewed there bound `n_v`
when combined with the Plus-50 II viscosity curve (derived; the oils in those tests differ, A38):

| Measurement | Temperature change | `ν` ratio (15W-40) | FMEP drop | Implied `n_v` |
|---|---|---|---|---|
| Run-out test, 2000 rpm | oil 50 → 80 °C | 2.983 | 44 % | 0.53 |
| Motored teardown | sump 25 → 77 °C | 9.785 | 26 % | 0.13 |

`n_v` = 0.3 (A39), sensitivity 0.13–0.53. Factor relative to 100 °C oil:

| T_o (°C) | −20 | 0 | 20 | 40 | 60 | 80 | 90 | 100 | 110 | 120 |
|---|---|---|---|---|---|---|---|---|---|---|
| `(ν/ν_100)^0.3` | 7.615 | 4.138 | 2.639 | 1.880 | 1.448 | 1.179 | 1.081 | 1.000 | 0.932 | 0.874 |

### Calibration of `a0` from published friction power

Deere's 4045HF285 performance curves print "friction power at rated speed" across multiple speeds
of the same base engine: 13 kW (17 hp) at 1800 rpm
[src:deere-4045hf285-performance-curve-1800rpm-2007 p.2] and 22 kW (30 hp) at 2200 rpm
[src:deere-4045hf285-performance-curve-86kw-2006 p.2] (also 22 kW at 2400 rpm
[src:deere-4045hf285-performance-curve-93kw-2006 p.2]). The maker defines the line as the power
to motor the engine "without anything connected to the engine including fan"
[src:deere-engine-performance-curves-intro-2015 p.24]: hot, unfueled, with pumping and the
engine's own water pump, without the fan (A40; the definition is a fact, the test method stays
assumed). Then

```
P_mot = (FMEP_mot + PMEP_mot) V_d n / 120 + Σ P_acc,test                           (F5)
a0 = FMEP_mot,pub − (a_p p_max,mot + a_c c_m + a_cc c_m²)       at T_o = T_o,ref
FMEP_mot,pub = 120 (P_mot,pub − Σ P_acc,test) / (V_d n) − PMEP_mot
```

`p_max,mot` and `PMEP_mot` come from the cylinder model run unfueled at ambient intake pressure.
`T_o,ref` = 100 °C (A41).

Calibrating `a0` on the 4045HF285's own 1800 rpm curve (`13 kW`) with the Chen–Flynn slopes of
A37 gives `a0 = −46.97 kPa`. Predicting the held-out 2200 rpm curve (`22 kW`) without the fan
gives `20.76 kW` (`−5.65 %`, passing `±10 %`) at A41 oil temperature (`100 °C`) and `22.38 kW`
(`+1.72 %`) at the plant's motored steady oil temperature (`82.7 °C`). Before this two-speed
resolution, the model calibrated `a0` on the sibling 4045TF285 sheet's `13 kW` at 2200 rpm
[src:deere-4045tf285-performance-curve-2016 p.3] (a 2016 sheet that prints the 1800 rpm number
at 2200 rpm), which forced the held-out 2200 rpm check to fail at `−40.9 %`.

Fired friction at rated (`2200 rpm`, `p_max = 134.6 bar`) is `13.22 kW` (`13.3 %` of brake plus
friction power), inside the 7–15 % heavy-duty diesel band
[src:krishnan-2014-chalmers-friction-strip-test].

### Low-speed floor and the LiU polynomial variant

The calibrated `a0` comes out negative once the cylinder model's motored `p_max` and `PMEP` are
subtracted (−0.530 bar on the Deere 4045HF285), so the motored polynomial (F3) goes negative
below about 390 rpm, inside the cranking range. An optional smooth floor keeps friction
dissipative there:

```
fmep = smax(fmep_raw, fmep_min)                                    (F7)
smax(x, m) = (x + m + sqrt((x − m)² + eps²)) / 2
```

`fmep_min` and the smoothing width `eps` (both Pa) are set by the model builder; `eps` = 0 is
the exact max. (F7) is continuous in value and slope in `x`. Without the floor the model is the
bare (F3).

The M2 reproduction of LiU Diesel 2 replaces (F3) by LiU's own polynomial in the fuel injected
per cycle `q_f` and the speed `n` [src:liu-ekberg-2018-sne-open-mvem-hd-diesel p.4 Eq. 20]:

```
FMEP = c_f0 + c_f1 n + c_f2 q_f + c_f3 q_f n                       (F6)
```

LiU publishes the coefficients with `q_f` in mg per cycle and `n` in rpm; the friction module
holds the fuel coefficients per kilogram so the form stays in SI. The M2 parameter set of the
cylinder design supplies the values and the torque bookkeeping (its R3); the friction module
owns the form only.

### Motoring and cranking

Motoring torque, the dynamometer test and an engine dragged by the vehicle in overrun, is (F1)
with `IMEP_g` = 0 and the cylinder model's unfueled `p_max` and `PMEP`. Cranking at low oil
temperature multiplies FMEP by the viscosity factor (7.6 at −20 °C). The starter rolling currents
on the data sheets (920 A at 0 °C, 1300 A at −30 °C, 12 V [src:deere-4045tf285-performance-curve-2016 p.2])
are a future cold-friction check once a starter model exists (open risk R3).

### Accessories

| Accessory | Power | Parameters | Heat goes to |
|---|---|---|---|
| Fan | `P_fan` above | fact, A36 | cooling air (leaves) |
| Water pump | `P_wp` above | A31 | coolant (N2) |
| High-pressure fuel pump | `p_rail V̇_hp / η_hp`, from the fuel system model | fuel system design | fuel return (leaves) |
| Alternator | `P_el / η_alt`, `P_el` from the scenario | `η_alt` = 0.6 (A42) | outside the engine |
| Air compressor, A/C compressor, hydraulic pumps | torque input from the scenario or vehicle model | — | outside |

The oil pump is part of FMEP.

## Time constants and integration

### Time constants

Estimated from the Deere parameters above (assumed values flagged in the tables):

| Process | Time constant | Source of the estimate |
|---|---|---|
| Coolers (CAC, EGR) gas residence | below 0.1 s | algebraic in this design |
| Coolant transit through a split radiator node (not modelled) | ≈ 1.5 s | `V_rad / V̇` |
| Thermostat wax | 10 s | A25 |
| Thermal network, thermostat closed (eigenvalues of (N1)–(N3) linearised, coolant node 63.7 kJ/K) | 17.9 s, 58.3 s, 4337 s | `C`, `G` above |
| Thermal network, thermostat open | 16.2 s, 46.4 s, 368 s | plus radiator `ε C_min` = 812 W/K |
| Exhaust manifold wall | ≈ 160 s | `C_w / ((hA)_g + (hA)_o + radiation)` = 5.0 kJ/K / 30.4 W/K |
| Aftertreatment substrate | 30–300 s | brick mass, `hA` |
| Fouling, oil ageing, wear | 10–20 000 h | degradation layer |

The slowest closed-thermostat mode (4337 s) is the loss to ambient through `Q_surf`; warm-up
itself is driven by the heat input and takes minutes.

### Consequences for the integrators

- **No thermal state is stiff at the controller tick.** The fastest thermal time constant is
  about 10 s, the tick 1–10 ms. The thermal network integrates with explicit `Rk4` at the
  controller tick (`h/τ` ≤ 1e-3, far inside RK4's real-axis stability limit `|h λ|` ≤ 2.78).
  The cost is negligible (about ten states, four right-hand sides per tick), so no separate slow
  clock is needed for it.
- **The coolers sit inside the stiff air path.** They add no states, but their equations enter
  the right-hand side that the L-stable `Sdirk` integrator differentiates and iterates with
  Newton. Every expression is therefore continuous and piecewise smooth in the air-path states:
  smooth effectiveness forms only, secant `c̄p` with its limit, no branch on flow direction other
  than the sign already handled by `restriction_stream`. The C0 switch between (E3) and (E4) at
  `C_h = C_c` lies outside the operating range of every cooler in this design.
- **Thermal temperatures are held over a tick on the air-path side** (`T_c`, `T_w`, `T_s`,
  `T_o`, cooling-air flow), a zero-order hold whose error is of order `h/τ` ≈ 1e-3 per tick.
- **Heat ledger.** Every heat flow crossing from the fast to the slow side is integrated as an
  extra air-path state `E_k` with `dE_k/dt = Q_k`, by the same integrator and the same stage
  weights as the gas energies. Both Runge–Kutta families preserve linear invariants, so the energy
  removed from the gas over a tick equals `ΔE_k` to rounding. The thermal step then applies
  `ΔE_k / Δt` as a constant source, and the ledger is reset to zero at the tick boundary, so no
  energy is lost between ticks and rounding does not accumulate over long runs
  ([plant assembly](plant-assembly.md)). The same ledger carries `Q_wall` and friction work
  from the crankshaft and cylinder side.
- **Hybrid states.** The thermostat play state `ξ` and any fan-clutch on/off state with
  hysteresis update after each accepted step. A step that crosses a kink of `clamp` loses RK4's
  local order once; the convergence study ([Test plan](#test-plan)) excludes kink crossings from
  the order fit or places none in its interval.

## Degradation hooks

Each hook is a plain parameter of the plant that the degradation layer writes between segments.
Defaults are the new-engine values. The plant records the stress statistics listed so the
degradation layer can integrate the hooks on its slow clock.

| Hook | Unit | New | Enters | Stress statistics the plant records |
|---|---|---|---|---|
| `R_f,cac,h` charge-side fouling (oil carry-over) | K/W | 0 | (U1) | hours; blow-by oil carry-over proxy (crankcase vent routing) |
| `R_f,cac,c` cooling-air-side fouling (dust, debris) | K/W | 0 | (U1) | hours; ambient dust class from the scenario |
| `δ_egr` EGR cooler deposit thickness | m | 0 | (D1), (D2) | histograms of EGR gas inlet temperature, gas velocity, coolant temperature, engine-out soot and HC proxies |
| `R_f,rad,air`, `R_f,rad,c` radiator air-side debris and coolant-side scale | K/W | 0 | (U1) | hours; coolant condition from the coolant ageing state |
| `ν_100` oil viscosity at 100 °C | m²/s | 15.6e-6 (fact) | (D3) | oil temperature histogram; fuel dilution and soot proxies; hours since change |
| `k_wear`, `ΔFMEP_wear` friction increase | –, Pa | 1, 0 | (F3) | load–speed histogram, peak pressure histogram, cold-start count |
| `k_pump` coolant pump flow factor | – | 1 | pump flow | hours, cavitation proxy (pump inlet temperature near boiling) |
| `ΔT_open` thermostat calibration shift | K | 0 | `T_open`, `T_full` | thermostat cycles |
| `s_slip` fan drive slip | – | 0 | `n_fan (1 − s_slip)` | hours with fan engaged |

EGR cooler deposit, a porous soot layer of conductivity 0.041 W/(m K)
[src:lance-2009-sae-2009-01-1461-egr-deposit-thermal-properties p.1]:

```
R_f,egr,h = δ_egr / (k_dep A_g),   k_dep = 0.041 W/(m K),  A_g gas-side area        (D1)
A_eff,egr = A_eff,egr,0 (1 − 2 δ_egr / D_h)²      tube flow area                    (D2)
```

`A_g` and `D_h` come from cooler geometry when published, otherwise `A_g` follows from
`(hA)_g,ref` with an assumed film coefficient and `D_h` is assumed (A43). The degradation layer's
law for `δ_egr` is its own design; the data constrain it: deposition is dominated by
thermophoresis, grows with inlet temperature, soot and gas velocity, the surrogate-tube
effectiveness losses averaged a few to about ten percent per factor level in short exposures,
and deposits were observed to stabilise in long exposures, with the mechanism not verified
[src:styles-2010-deer-egr-cooler-fouling-factors p.12, p.18]. An asymptotic deposition–removal
law fits these observations.

Oil viscosity change keeps the Walther slope `B` and moves the intercept so that the curve passes
through the current `ν_100` (oil analysis reports viscosity at 100 °C):

```
A(ν_100) = log10 log10 Z(ν_100) + B log10(373.15)                                   (D3)
```

Soot thickens and fuel dilution thins the oil; both act through `ν_100`, and through (F3) and the
oil-pressure model (lube design) the change reaches friction and sensors.

`k_wear` multiplies FMEP; `ΔFMEP_wear` adds a constant for boundary friction from worn surfaces.
Ring and liner wear also raises blow-by (cylinder design); bearing clearance lowers oil pressure
(lube design). The friction hooks carry only the mechanical loss.

## Test plan

Tolerances: "rounding" means relative error at most 1e-12 unless stated. Tests target behaviour a
user would notice going wrong.

### Verification: heat exchanger core

1. **Effectiveness closed forms.** Against hand values computed from (E0)–(E4):

   | Form | `NTU` | `R` | `ε` |
   |---|---|---|---|
   | Parallel (E1), Example 3.5 | 1.5 | 0.5 | 0.596401 (book: 0.596, `Q` = 655.6 kW, exits 84.44 °C and 72.78 °C [src:lienhard-2024-a-heat-transfer-textbook-6e p.136 Example 3.5]) |
   | Counterflow (E2) | 1 | 0.5 | 0.564733 |
   | Counterflow (E2) | 2 | 0.5 | 0.774600 |
   | Counterflow (E2'), balanced | 3 | 1 | 0.750000 |
   | Crossflow `C_max` mixed (E3) | 1 | 0.5 | 0.541969 |
   | Crossflow `C_min` mixed (E4) | 1 | 0.5 | 0.544764 |
   | (E3) and (E4) at `R` = 1 | 1 | 1 | 0.468536 both |
   | Any form, `R` → 0 (1e-12) | 1 | 0 | 0.632121 = 1 − e⁻¹ |

   Tolerance 1e-6 absolute.
2. **Limits and monotonicity.** For every form: `ε(0, R) = 0`; `ε` strictly increasing in `NTU`
   and non-increasing in `R`; `ε < 1`; `ε → 1/(1+R)` for parallel flow and `→ 1` for counterflow
   as `NTU → ∞`; continuity of (E2) across `|1 − R|` = 1e-9 (relative jump below 1e-8).
3. **NTU inversion round trip.** `NTU(ε(NTU, R), R)` recovers `NTU` to 1e-10 for `NTU` in
   [0.01, 10], `R` in {0, 0.1, 0.5, 0.9, 1}, each form.
4. **Gas enthalpy form.** A gas stream at 425.55 K, `f` = 0, against cooling air at 298.15 K with
   `ε` = 1: outlet enthalpy equals `h(298.15 K)` to rounding, whatever `cp(T)` does in between.
   With `ε` = 0.5: `Q = 0.5 |ṁ| [h(425.55) − h(298.15)]` exactly.
5. **Energy conservation across a cooler.** Compressor outlet volume → cooler → intake manifold
   volume, adiabatic otherwise, integrated with `Sdirk` and with `Rk4`: `U_total(t) + E_ledger(t)
   − U_total(0)` equals the enthalpy brought in minus taken out, to rounding, at every step.
6. **Zero and reversed flow.** `Q = 0` at `ṁ = 0`; `Q(ṁ)` continuous through `ṁ = 0` (|Q| below
   1e-6 W at |ṁ| = 1e-12 kg/s); reversing the pressure difference swaps the stream's origin and
   keeps `Q` finite and with the sign of `T_h,in − T_c,in`.
7. **Fouling.** Adding `R_f` = 1/UA_clean halves `UA`; `R_f` = 0 reproduces the clean value
   bit-for-bit.
8. **Charge air cooler, Deere rated point.** With the calibrated parameters: `Q` = 14.30 kW ±0.01,
   outlet 64.19 °C ±0.01 K; at 0.5 and 0.25 of rated charge flow, `ε` = 0.82333 and 0.90669
   (±1e-5, constant capacity rates).
9. **Pressure drop.** (P1) reproduces `Δp_ref` at `ṁ_ref` to 1e-9 relative through the orifice
   model.

### Verification: exhaust side

10. **Well-mixed volume against the LiU form.** Steady state with `T_w` fixed: `(T_out − T_w)/(T_in − T_w)`
    = 1/(1 + NTU) to 1e-9; at `NTU` = 0.1, 0.909091 against `exp(−0.1)` = 0.904837.
11. **Flow-through segment.** (W4) with `T_s` fixed: outlet `h` gives exactly
    `T_out = T_s + (T_in − T_s) e^(−NTU)` for constant `cp`.
12. **Wall energy.** Manifold volume plus wall node, closed outer surface (`(hA)_o` = 0, `ε_r` = 0):
    `U_gas + C_w T_w` changes only by the stream enthalpies, to rounding.

### Verification: thermal network

13. **Energy conservation.** Network with all sources from the ledger and the radiator and surface
    losses active, `Rk4` at 10 ms for 3600 s, constant capacities: `Σ C_i T_i(t) − Σ C_i T_i(0)`
    equals `∫(sources − Q_rad − Q_surf − Q_wa) dt` accumulated by the same integrator, to rounding.
    With temperature-dependent coolant `ρ cp`, the coolant state is its enthalpy and the same check
    holds. The cumulative residual is bounded by 1e-10 of the stored-energy scale and, per step,
    by a few ulp of the energy the states and the ledger carry: the per-step floor is the
    representation of the temperature states (`C_i ulp(T_i)`), not the accumulated ledger's own
    ulp, which is far smaller in the first steps.
14. **Two-node relaxation.** `C_1 = C_2` = 10 kJ/K joined by `G` = 100 W/K, no sources:
    `T_1 − T_2 = ΔT_0 exp(−t/50 s)` to 1e-9 relative at `t` = 50, 200 s.
15. **Single-node warm-up.** `C` = 50 kJ/K, `P` = 10 kW, loss `G` = 500 W/K to 298.15 K:
    `T(t) = 298.15 + 20 (1 − exp(−t/100 s))`, to 1e-9 at `t` = 100 s.
16. **Convergence order.** Test 15 integrated to 200 s starting from a 20 s step, halved three
    times: observed order 4.0 ± 0.1 for `Rk4`.
17. **Thermostat hysteresis.** `T_open` = 82 °C, `T_full` = 95 °C, `w` = 2 K, `x_leak` = 0, driven
    directly by `T_wax`:
    - Heating 70 → 100 °C: `y` = 0 up to 82 °C, 6/13 = 0.461538 at 88 °C, 1 from 95 °C.
    - Cooling 100 → 70 °C: `y` = 1 down to 93 °C, 0.615385 at 88 °C, 0 from 80 °C.
    - Reversal at 90 °C (`y` = 0.615385): `y` stays 0.615385 while `T_wax` falls to 88 °C, then
      follows the cooling branch; reversing again at 86 °C (`y` = 0.461538), `y` stays until
      `T_wax` reaches 88 °C, then follows the heating branch.
    - No chatter: after heating to 88.5 °C, a ±0.5 K sinusoid around 88 °C leaves `y` constant.
    - Closed loop: coolant node with 30 kW constant input, the Deere radiator and fan at 25 °C
      ambient, wax lag 10 s. The run reports the amplitude of any limit cycle; acceptance: the
      coolant temperature stays within [`T_open` − `w`, `T_full`] after the first opening.
18. **Heat rejection identity.** Steady state of the network equals (N6) to 1e-9 relative for any
    `x_pc`, `x_fo`, `G_*`.

### Verification: oil and friction

19. **Walther fit.** The fit reproduces 128 and 15.6 cSt at 40 and 100 °C to 1e-12 relative;
    the table in [Oil](#oil) to 1e-4 relative.
20. **Viscosity hook.** Setting `ν_100` = 15.6e-6 m²/s via (D3) reproduces the fresh curve to
    1e-12; raising it by 10 % raises `ν` at 100 °C by exactly 10 % and keeps the slope `B`.
21. **Friction calibration round trip.** Calibrating `a0` on 13 kW at 2200 rpm reproduces 13 kW to
    1e-9 at `T_o = T_o,ref`; FMEP rises monotonically with `p_max` and falls with `T_o`; factor 1.880
    at 40 °C against 100 °C oil (`n_v` = 0.3).
22. **Torque bookkeeping.** For a speed and load sweep, `P_ind − P_pump − P_fric − ΣP_acc =
    T_brake ω` to rounding.

### Verification: coolant properties and friction variants

23. **Coolant density table (L2).** The implemented Figure 17 coefficients reproduce the
    printed rows at 0, 100, 200 and 350 °F (1082.4944, 1054.4025, 1015.9521, 940.5935 kg/m³)
    and the interpolated 90 °C and 95 °C values (1018.3931, 1014.5072 kg/m³) to 1e-6 relative;
    the 200 °F row rounds to the 1016 kg/m³ anchor within 0.05 %.
24. **Coolant energy state.** `energy_j_per_m3` is zero at 25 °C, strictly increasing,
    continuous across a table row, its derivative is `ρ cp` to 1e-9 relative, and
    `temperature_from_energy` returns the temperature to 1e-9 K over 20..120 °C.
25. **Low-speed friction floor (F7).** With the floor set: at the crossing of the raw model
    with `fmep_min` the value is `fmep_min + eps/2` and the slope is continuous across it; the
    floor holds at zero speed; far above the floor the result is the bare (F3); without the
    floor the behaviour is unchanged.
26. **LiU polynomial friction (F6).** At the four M2 comparison points the variant’s FMEP and
    friction torque equal `esim_liu`’s signals to 1e-12 relative, and so does `Friction::liu`
    of it at any peak pressure and oil temperature; its wear hooks act as for Chen–Flynn.

### Validation (Engine 1, Deere 4045HF285, rated point)

Acceptance thresholds from [validation.md](../validation.md); the full-engine runs use the
calibrated air path and cylinder model.

| Quantity | Published | Expected model | Threshold |
|---|---|---|---|
| Heat rejection to coolant (N6) | 46.4 kW | calibration target (M3: 46.4 kW by fit) | ±10 % |
| Charge air cooler heat | 14.3 kW | 14.3 kW by calibration; reports the outlet temperature against the 60 °C limit | calibration check |
| Friction power, 4045HF285 held out | 22 kW (without fan) | 20.76 kW (−5.65 %) at A41 oil temperature 100 °C, **pass**; 22.38 kW (+1.72 %) at the plant's motored steady oil temperature 82.7 °C, reported ([report](../reports/audit-deere-4045.md), Section 15) | ±10 % |
| Friction share of brake plus friction power | 7–15 % for large truck diesels [src:krishnan-2014-chalmers-friction-strip-test] | 13.3 % | reported |
| Energy residual `Q_surf + Q_wa` | 13.26 kW (published energy balance) | 11.92 kW (−1.33 kW), **pass** under fan-blast block convection (A45) | ±12 kW |
| Top tank at 47 °C ambient, rated, fan direct | 110 °C max | 110 °C by sizing | sizing check |
| Coolant regulated temperature at 25 °C ambient, rated | normal range 82–95 °C [src:deere-omrg37407-powertech-e-operators-manual-2018 p.83] | inside the range | pass/fail |

Sensitivity: every assumption A1–A43 is varied over its stated range one at a time, and the
change of each validation quantity is reported with the run.

## Rust API sketch

New modules in `crates/esim-plant`, alongside `volume`. No allocation in any method called from a
right-hand side; all transcendentals through `libm`; errors as `PlantError` variants for invalid
parameters at construction.

```rust
// heat_exchanger.rs

/// Flow arrangement of a two-stream exchanger.
pub enum Arrangement {
    ParallelFlow,
    Counterflow,
    /// Crossflow with the named physical side mixed; (E3) or (E4) chosen by which side is C_min.
    Crossflow { mixed: Side },
}
pub enum Side { Hot, Cold }

/// Effectiveness from NTU and capacity ratio, (E0)-(E4).
pub fn effectiveness(arrangement: &Arrangement, ntu: f64, c_ratio: f64, c_min_side: Side) -> f64;
/// Inverse of `effectiveness` in NTU (bracketed root find), for the parameter build.
pub fn ntu_for_effectiveness(arrangement: &Arrangement, eps: f64, c_ratio: f64, c_min_side: Side)
    -> Result<f64, PlantError>;

/// Film conductance of one side against its mass flow, (U2).
pub struct FilmConductance { pub ha_ref_w_per_k: f64, pub mdot_ref_kg_per_s: f64, pub exponent: f64 }
impl FilmConductance { pub fn ha_w_per_k(&self, mdot_kg_per_s: f64) -> f64; }

/// Fouling resistances written by the degradation layer (K/W).
#[derive(Clone, Copy, Default)]
pub struct Fouling { pub r_hot_k_per_w: f64, pub r_cold_k_per_w: f64 }

pub struct HeatExchanger { arrangement: Arrangement, hot: FilmConductance, cold: FilmConductance }
impl HeatExchanger {
    /// Builds from a design point: effectiveness, flows, capacity rates and the hot-side share
    /// of the clean resistance (U3).
    pub fn from_design(arrangement: Arrangement, design: &DesignPoint, beta_hot: f64,
                       exponents: (f64, f64)) -> Result<Self, PlantError>;
    /// UA (W/K), (U1).
    pub fn ua_w_per_k(&self, mdot_hot: f64, mdot_cold: f64, fouling: &Fouling) -> f64;
    /// Heat flow hot -> cold (W) for given capacity rates and inlet temperatures, (H1).
    pub fn duty_w(&self, hot: &Inlet, cold: &Inlet, fouling: &Fouling) -> f64;
}
/// Inlet of one side: mass flow, capacity rate and temperature.
pub struct Inlet { pub mdot_kg_per_s: f64, pub c_w_per_k: f64, pub t_k: f64 }

/// Capacity rate of a gas stream against a target temperature with the secant cp, (G2)-(G3).
pub fn gas_capacity_rate_w_per_k(gas: &WorkingGas, mdot_kg_per_s: f64, t_in_k: f64,
                                 t_other_k: f64, f: f64) -> f64;

/// A gas stream after a cooler: same mdot and f, enthalpy reduced by the duty, (G4).
pub struct CooledStream { pub stream: Stream, pub q_w: f64 }
/// Applies an exchanger to the stream leaving `upstream` with signed `mdot`; the other side
/// is `cold`. `q_w` > 0 is heat leaving the gas.
pub fn cool_stream(hx: &HeatExchanger, gas: &WorkingGas, upstream: &GasPoint, mdot_kg_per_s: f64,
                   cold: &Inlet, fouling: &Fouling) -> CooledStream;
```

```rust
// wall.rs

/// Lumped wall of an exhaust volume or pipe, (W1)-(W3).
pub struct WallNode { pub c_j_per_k: f64, pub gas_side: FilmConductance,
                      pub ha_out_w_per_k: f64, pub emissivity: f64, pub area_out_m2: f64 }
impl WallNode {
    /// Gas-to-wall heat (W) for a well-mixed volume at `t_gas_k`.
    pub fn q_gas_to_wall_w(&self, mdot_kg_per_s: f64, t_gas_k: f64, t_wall_k: f64) -> f64;
    /// Wall-to-surroundings heat (W).
    pub fn q_wall_to_ambient_w(&self, t_wall_k: f64, t_amb_k: f64) -> f64;
}
/// Flow-through segment against an isothermal solid, (W4).
pub fn segment_stream(gas: &WorkingGas, upstream: &GasPoint, mdot_kg_per_s: f64,
                      ha_w_per_k: f64, t_solid_k: f64) -> CooledStream;
```

```rust
// liquids.rs

pub struct Coolant { glycol_mass_percent: f64 }
impl Coolant {
    pub fn new(glycol_mass_percent: f64) -> Result<Self, PlantError>;
    pub fn cp_j_per_kg_k(&self, t_k: f64) -> f64;    // (L1)
    pub fn rho_kg_per_m3(&self, t_k: f64) -> f64;    // (L2)
}

/// ASTM D341 viscosity-temperature line, (V1)-(V3).
pub struct Walther { a: f64, b: f64 }
impl Walther {
    pub fn from_two_points(nu1_m2_per_s: f64, t1_k: f64, nu2_m2_per_s: f64, t2_k: f64)
        -> Result<Self, PlantError>;
    /// Same slope, through `nu_100_m2_per_s` at 373.15 K, (D3).
    pub fn with_nu_100(&self, nu_100_m2_per_s: f64) -> Result<Self, PlantError>;
    pub fn nu_m2_per_s(&self, t_k: f64) -> f64;
}
```

```rust
// friction.rs

pub struct ChenFlynn { pub a0_pa: f64, pub a_p: f64, pub a_c_pa_s_per_m: f64,
                       pub a_cc_pa_s2_per_m2: f64, pub stroke_m: f64 }
pub struct ViscosityCorrection { pub oil: Walther, pub t_ref_k: f64, pub exponent: f64 }
/// Written by the degradation layer.
#[derive(Clone, Copy)]
pub struct FrictionWear { pub k_wear: f64, pub d_fmep_pa: f64 }
pub struct Friction { form: Form, floor_pa: f64, eps_pa: f64 }
/// Chen–Flynn with its viscosity correction (F3), or the LiU polynomial (F6).
enum Form { ChenFlynn { model: ChenFlynn, viscosity: ViscosityCorrection, nu_ref_m2_per_s: f64 },
            Liu(LiuPolynomial) }
impl Friction {
    pub fn new(model: ChenFlynn, viscosity: ViscosityCorrection) -> Self;
    /// The LiU Diesel 2 form (F6), for the M2 reproduction.
    pub fn liu(polynomial: LiuPolynomial) -> Self;
    /// FMEP (Pa), (F3) or (F6) by form, or (F7) with a floor set. Chen–Flynn reads
    /// `p_max` and `T_oil`, the LiU form `q_f` and `n`.
    pub fn fmep_pa(&self, n_rpm: f64, p_max_pa: f64, q_f_kg: f64, t_oil_k: f64,
                   wear: &FrictionWear) -> f64;
    /// Sets the smooth low-speed floor (F7); without it the model is the bare (F3).
    pub fn with_low_speed_floor(self, fmep_min_pa: f64, eps_pa: f64)
        -> Result<Self, PlantError>;
    /// Solves a0 from a published motoring power, (F5); Chen–Flynn only.
    pub fn calibrate_a0(&mut self, published: &MotoringPoint) -> Result<(), PlantError>;
}
/// LiU Diesel 2 polynomial friction, (F6); the M2 parameter set supplies the coefficients.
pub struct LiuPolynomial { pub c_f0_pa: f64, pub c_f1_pa_per_rpm: f64,
                           pub c_f2_pa_per_kg: f64, pub c_f3_pa_per_kg_rpm: f64 }
impl LiuPolynomial {
    pub fn fmep_pa(&self, q_f_kg: f64, n_rpm: f64) -> f64;
}
pub struct MotoringPoint { pub n_rpm: f64, pub p_motoring_w: f64, pub p_accessories_w: f64,
                           pub pmep_pa: f64, pub p_max_pa: f64, pub v_d_m3: f64 }

pub struct Accessories { pub fan: Fan, pub water_pump: WaterPump, pub eta_alternator: f64 }
pub struct Fan { pub p_ref_w: f64, pub n_ref_rpm: f64, pub vdot_ref_m3_per_s: f64,
                 pub rho_ref_kg_per_m3: f64, pub drive_ratio: f64 }
impl Fan {
    pub fn power_w(&self, n_engine_rpm: f64, s_fan: f64, rho_amb: f64) -> f64;
    pub fn air_mass_flow_kg_per_s(&self, n_engine_rpm: f64, s_fan: f64, rho_amb: f64,
                                  ram_m3_per_s: f64) -> f64;
}
```

```rust
// thermal.rs

/// Indices of the thermal state vector (K), integrated by `Rk4` at the controller tick.
pub struct ThermalState { pub t_metal_k: f64, pub t_coolant_k: f64, pub t_oil_k: f64,
                          pub t_wax_k: f64, pub t_exhaust_wall_k: f64 }
/// Average powers over the tick from the heat ledger (W).
pub struct LedgerPowers { pub q_wall_w: f64, pub p_friction_w: f64, pub p_water_pump_w: f64,
                          pub q_egr_w: f64, pub q_gas_to_wall_w: f64, pub q_cac_to_air_w: f64 }
/// Inputs held over the tick.
pub struct ThermalInputs { pub n_rpm: f64, pub t_amb_k: f64, pub rho_amb_kg_per_m3: f64,
                           pub s_fan: f64, pub ram_air_m3_per_s: f64, pub ledger: LedgerPowers }
/// Degradation hooks owned by the thermal network.
pub struct ThermalWear { pub radiator: Fouling, pub k_pump: f64, pub d_t_open_k: f64,
                         pub fan_slip: f64 }
pub struct Thermostat { pub t_open_k: f64, pub t_full_k: f64, pub hysteresis_k: f64,
                        pub leak_fraction: f64, pub tau_wax_s: f64 }
impl Thermostat {
    pub fn lift(&self, t_wax_k: f64, xi_k: f64) -> f64;
    /// Commit of the play state after an accepted step.
    pub fn update_play(&self, t_wax_k: f64, xi_k: f64) -> f64;
}
pub struct ThermalNetwork { /* capacities, conductances, splits, radiator, pump, thermostat,
                               wall node, coolant, inputs, wear, committed play state */ }
impl ThermalNetwork {
    pub fn set_inputs(&mut self, inputs: &ThermalInputs);
    pub fn commit_step(&mut self, y: &[f64]);   // play state, fan clutch state
    /// Steady-state heat rejection to coolant (W), (N6).
    pub fn heat_rejection_w(&self, y: &[f64]) -> f64;
}
impl esim_solve::OdeSystem for ThermalNetwork { /* (N1)-(N5), (W2) */ }
```

The air-path system appends one ledger state per crossing heat flow and exposes
`LedgerPowers` as `(E_k(t + Δt) − E_k(t)) / Δt` after each tick.

## Parameter build for the three engines

Keys follow [fact-keys.md](../fact-keys.md). Keys this design needs that the catalog lacks are
marked *new*; they follow the catalog's pattern and must be added there.

| Parameter | Fact key | Deere 4045HF285 | Series 60 12.7 L | DT 466 EPA04 |
|---|---|---|---|---|
| Heat rejection (validation) | `cooling.heat_rejection` | 46.4 kW | the 14 L generator-set sheet lists coolant, charge-air and radiated heat (sibling) [src:ddc-6063hv35-series-60-14l-genset-performance-data-2007] | deep dive |
| CAC duty | `cooling.cac_heat_rejection` | 14.3 kW | 14 L sibling | deep dive, else assumed `ε` |
| CAC inlet temperature | `air.compressor_outlet_temp` | 152.4 °C | 14 L sibling | air-path calibration |
| CAC pressure drop | `air.cac.pressure_drop.max` | 13 kPa | application manual | assumed |
| EGR cooler outlet | `air.egr.cooler_outlet_temp` | n/a (IT4 variant: deep dive) | n/a | deep dive, else A17 |
| Coolant flow, capacity | `cooling.coolant_flow`, `cooling.coolant_capacity` | 207 L/min, 8.5 L | manuals | manuals |
| Thermostat | `cooling.thermostat.start_open`, `.full_open` | 82, 95 °C | manuals | manuals |
| Top tank, air-to-boil | `cooling.coolant_temp.max`, `cooling.air_to_boil.min` | 110, 47 °C | application manual | assumed |
| Oil capacity | `lube.oil_capacity` | 13.0 L (pan 1903) | manuals | facts present |
| Oil viscosity | `lube.oil_viscosity` (two temperatures) | Plus-50 II 15W-40 | 7SE270 grade, typical 15W-40 data | grade from manual |
| Friction power | `rating.friction_power` | 22 kW (without fan); 4045TF285 13 kW | not found: Chen–Flynn with the transferred slopes and `a0` from the Deere value scaled by `V_d` (A44) | as Series 60 |
| Fan power | `cooling.fan.power` | 2.0 kW at 2200 rpm, drive ratio 0.92 (industrial suction fan) | vehicle, assumed | vehicle, assumed |
| Dry weight | `general.dry_weight` | 491 kg | manual | manual |

## Assumptions

Each is labelled where used. "Sensitivity" is the range of the one-at-a-time study.

| # | Assumption | Value | Sensitivity |
|---|---|---|---|
| A1 | Volumetric air flow on the data sheet is at the sheet's standard inlet conditions (Deere: a fact since the assumption audit, from the maker's definition of the curves [src:deere-engine-performance-curves-intro-2015 p.9]) | 25 °C, 99 kPa | alternative from air–fuel ratio, −2.8 % flow |
| A2 | Cooling-air temperature rise across the cooling stack at the design point | 25 K | 15–35 K |
| A3 | Charge air cooler treated as crossflow with the cooling air mixed | (E3) | both-unmixed approximation, ≤ 1 % in `ε` |
| A4 | Fin-side air film conductance exponent | 0.8 | 0.5–0.8 |
| A5 | Film property variation with temperature neglected | — | `k`, `μ` power laws in (U2) |
| A6 | Hot-side share of clean resistance | CAC 0.5, EGR cooler 0.9, radiator (air side) 0.85, oil cooler 0.5 | ±0.2 |
| A7 | Charge air cooler in series in front of the radiator, full face | — | parallel stack |
| A8 | Cooler cores have no heat capacity | — | open risk R5 |
| A9 | Rated CAC pressure drop equals the published maximum | 13 kPa | 0–13 kPa (the published figure is a maximum) |
| A10 | EGR cooler coolant flow fraction of pump flow | 0.1 | 0.05–0.2 |
| A11 | EGR cooler arrangement | counterflow | parallel flow |
| A12 | No condensation in the EGR cooler or charge air cooler | — | open risk R7 |
| A13 | Burned-gas transport properties equal to air's | — | ±10 % in `k` |
| A14 | Coolant glycol by mass (50 % by volume premix) | 52.7 % | 40–60 % |
| A15 | Oil density and specific heat | 850 kg/m³, 2000 J/(kg K) | ±10 % |
| A16 | Friction scales with kinematic, not dynamic, viscosity | — | density ratio |
| A17 | EGR cooler design effectiveness without a fact | 0.85 | 0.70–0.95 |
| A18 | Turbine housing and pipe to turbine lumped into the manifold wall | — | separate housing node |
| A19 | Exhaust manifold runner diameter, gas path length and outer area when unpublished; the Deere manifold mass is a fact since the assumption audit | 50 mm, 0.6 m, 0.15 m² | ±50 % |
| A20 | Emittance of hot cast iron and steel | 0.6 | 0.57–0.85 |
| A21 | Natural convection coefficient on engine and manifold surfaces | 5 W/(m² K) | 3–10 |
| A22 | Diesel lower heating value when no fact | 42.64 MJ/kg [src:chevron-diesel-fuels-technical-review-2007] | 42.5–43.2 |
| A23 | Fraction of dry mass that is thermally active metal | 0.75 | 0.5–0.9 |
| A24 | External coolant volume (radiator, hoses) | equal to engine volume | 0.5–2 × |
| A25 | Thermostat wax time constant | 10 s | 5–60 s |
| A26 | One well-mixed coolant node | — | two nodes |
| A27 | Fraction of cylinder wall heat to oil | 0.10 | 0.05–0.2 |
| A28 | Fraction of friction heat to oil | 0.5 | 0.2–0.5 |
| A29 | Design temperature differences at rated: metal–coolant, oil–coolant | 35 K, 15 K | ±50 % |
| A30 | Metal–oil conductance | 50 W/K | 0–200 W/K |
| A31 | Water pump pressure rise and efficiency at rated | 100 kPa, 0.5 | 50–200 kPa, 0.4–0.7 |
| A32 | Thermostat hysteresis width | 2 K | 0–4 K |
| A33 | Thermostat leak flow fraction | 0.02 | 0–0.05 |
| A34 | Fan power scales with air density | — | none |
| A35 | Radiator sized exactly to the installation's minimum air-to-boil requirement at the maximum top tank temperature | — | 10 % oversize |
| A36 | Fan power of the Deere industrial rating (fact since the audit) | 2.0 kW at 2200 rpm, ratio 0.92 | 1.5–2.5 kW (ratios 0.83–1.00) |
| A37 | Chen–Flynn heavy-duty diesel slopes (`a_p = 0.005`, `a_c = 16 200 Pa s/m`, `a_cc = 0`) [src:larsen-2015-dtu-machinery-systems-large-ships p.76] | `[0.005, 16200, 0]` | — |
| A38 | The two friction–temperature measurements apply through the Plus-50 II viscosity curve | — | — |
| A39 | Viscosity exponent | 0.3 | 0.24–0.5 |
| A40 | Published friction power is hot motoring power including pumping and the water pump, without the fan (definition a fact since the audit; test method assumed) | — | — |
| A41 | Oil temperature of the published friction measurement | 100 °C | 90–110 °C |
| A42 | Alternator efficiency | 0.6 | 0.5–0.7 |
| A43 | EGR cooler hydraulic diameter when unpublished | 6 mm | 4–10 mm |
| A44 | Balancer-free inline-6 Chen–Flynn constant `a0` on `navistar-dt466` fitted to measured Scania 12.7 L DC13 rubbing FMEP (`1.08–1.73 bar` at `1200–2100 rpm`) under A37 slopes [src:liu-ekberg-2018-sne-open-mvem-hd-diesel p.3] | −57 kPa | ±30 % |
| A45 | Turbulent flat-plate forced convection (`Nu_L = 0.037 Pr^0.6 Re_L^0.8`, 350 K air) on the engine block envelope driven by the RE532346 suction fan airflow (`180 m³/min`) [src:lienhard-2024-a-heat-transfer-textbook-6e p.348] [src:deere-acc04-engine-fan-performance-2017 p.4] | `h = 17.89 W/(m² K)` | — |

## Open risks

- **R1. Volumetric air-flow reference.** The Deere air flow (m³/min) has no stated reference
  condition; the charge air cooler outlet derived from it (64.2 °C) exceeds the sheet's 60 °C
  limit, while the air–fuel ratio gives 61.6 °C. A 3 % flow uncertainty propagates into the
  charge air cooler calibration and the radiator sizing.
- **R2. Meaning of "friction power" on 4045HFC92 (IT4).** Resolved on `4045HF285` (Tier 3) by
  calibrating `a0` on the engine's own 1800 rpm curve (`13 kW`) with the Chen–Flynn slopes of
  A37, which predicts the held-out 2200 rpm curve (`22 kW`) at `20.76 kW` (`−5.65 %`, pass).
  On `4045HFC92` (IT4), Deere prints `33 kW` at 2200 rpm and `40 kW` at 2400 rpm, which
  exceeds the 12-curve Willans-line zero-load loss (`11.3 kW` at 2200 rpm) and is incompatible
  with rubbing friction; IT4 therefore borrows `4045HF285`'s `22 kW` at 2200 rpm (I1).
- **R3. Cold friction.** The power-law viscosity factor is calibrated from warm-up data between
  25 and 80 °C; at −20 °C it extrapolates to 7.6 × the hot FMEP. Starter current data exists on
  the data sheets but needs a starter model to become a friction check.
- **R4. Friction slopes from literature.** The speed and pressure coefficients use the
  Chen–Flynn heavy-duty diesel correlation (A37); only `a0` is fitted. On Deere 4045HF285 the
  speed slope is verified between 1800 and 2200 rpm; part-load friction of all three engines
  remains unvalidated.
- **R5. No cooler core heat capacity.** A 5–10 kg aluminium charge air cooler core has a time
  constant of order 20 s, so intake manifold temperature after a load step is predicted too fast.
  Steady data cannot calibrate it; sensor-level transients of intake manifold temperature are
  affected.
- **R6. Thermal network transients are uncalibrated.** Capacities, conductances and heat splits
  rest on assumptions A23–A30. Steady heat rejection does not depend on them (N6), but warm-up
  time, oil temperature during warm-up and therefore cold friction do. The single coolant node
  (A26) also warms the radiator volume with the engine while the thermostat is closed, which
  slows predicted warm-up. No warm-up data for a registry engine has been found.
- **R7. Condensation.** Cold coolant during warm-up drives EGR gas below its dew point; latent
  heat and acid condensate are not modelled, and condensate is a fouling driver.
- **R8. Radiator and fan belong to the application.** Industrial and truck engines ship without
  their radiators; the limit-sized radiator is a modelling choice, not the installed hardware, so
  overheating faults depend on A2, A35 and A36.
- **R9. EGR cooler parameters for the DT 466.** Unless the deep dive finds an EGR cooler outlet
  temperature, effectiveness, deposit growth and their effect on intake temperature rest on A17
  and A43.
- **R10. Turbine housing heat loss and turbine maps.** Maps measured on hot-gas stands include
  some housing heat loss; lumping the housing into the manifold wall can count it twice. The
  turbocharger design must state which temperature its efficiency map refers to.
