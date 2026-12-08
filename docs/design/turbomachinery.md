# Turbomachinery: compressor, turbine and turbocharger shaft

Design of the compressor, turbine, wastegate, VGT and turbocharger shaft components of the
mean-value plant ([architecture](../architecture.md), "Plant, mean-value level"). It fixes the
model representation, the equations, the parameter sets and their sources, the scaling of a
map to another engine, the tests with expected values, and the Rust interface. Code follows
from this document alone; every equation names its source.

Notation: subscript 1 is compressor inlet, 2 compressor outlet, 3 turbine inlet, 4 turbine
outlet. `W` is mass flow (kg/s), `p` pressure (Pa), `T` temperature (K), `f` burned-gas mass
fraction, `ω` shaft speed (rad/s), `h` specific enthalpy (J/kg) in the `esim-thermo`
reference (internal energy zero at `T_REF_K = 298.15 K`, `h = u + R T`). Pressures and
temperatures are the static values of the adjacent control volumes; mean-value volumes carry
no velocity, so static and total values are taken as equal (assumption A0).

## 1. Decisions

| Item | Decision |
|---|---|
| Compressor representation | Parametric Ellipse model with enthalpy-based (Euler) work model [src:llamas-eriksson-2018-lith-isy-r-3102-cpgui p.8-15] [src:leufven-2013-liu-diss-1516-centrifugal-compressors p.59-61], extended to surge, reverse flow and beyond choke. A beta-line table map is a second implementation behind the same interface, for digitized maps; it reuses the parametric extension formulas outside its table. The parametric model is the default for every engine. |
| Compressor causality | Two modes on one parameter set: forward (flow from pressure ratio, quasi-static, the LiU Diesel 2 form) and backward (pressure build-up from a compressor mass-flow state, Moore-Greitzer) [src:llamas-eriksson-2018-lith-isy-r-3102-cpgui p.12-15]. Backward is required for surge and reverse flow. |
| Turbine representation | Nozzle-type flow with speed-dependent coefficients [src:liu-ekberg-2018-sne-open-mvem-hd-diesel p.5-6] and VGT area factor [src:wahlstrom-eriksson-2011-vgt-egr-mvem p.14-15], regularized at zero pressure drop; efficiency as a function of blade speed ratio in two forms: the LiU quadratic (reference reproduction) and a cubic through zero (default for new parameter sets, needed for start from rest). A table turbine map is the second implementation. |
| Work and temperature | Compressor carries specific work, turbine carries efficiency. Isentropic states from equal entropy with `esim-thermo` mixtures; outlet enthalpy `h_out = h_in ± Δh`. A constant-property option reproduces LiU Diesel 2 exactly. |
| Energy coupling to volumes | The flow stream carries the upstream enthalpy; shaft power enters (compressor) or leaves (turbine) the receiving volume as a power term. Energy is conserved to rounding without dividing by the flow. |
| Shaft | `J dω/dt = Tq_t − Tq_c − Tq_f`, torques computed in forms that stay finite at `ω = 0`; viscous bearing friction scaled by oil viscosity. |
| Heat transfer inside the turbocharger | Not modelled; components are adiabatic. Map efficiencies keep whatever heat transfer the gas stand had. Section 9. |
| Maps of the three engines | Series 60: the maker's catalogue map of the Garrett GT4294 731376-1, fitted with the models of this document, with ranged transfer factors to the fitted unit. Deere and DT 466, for which no map exists: LiU Diesel 2 compressor and turbine maps scaled by flow, pressure-ratio and efficiency factors to each engine's rated point, with geometric similarity for speed and inertia. Section 10. |

## 2. Inputs the engines have

Published manufacturer turbocharger maps were not found for any of the three engines. What
exists:

| Engine | Turbocharger | Map data found | Plan |
|---|---|---|---|
| `scania-dc13` (reference) | Wastegated turbine, fixed-geometry compressor | Full parameter sets of the compressor model (fitted by LiU CPgui to a measured map, dataset C, 73 points) and of the turbine model (fitted to dataset D, 38 points) ship in `ice_param.mat` [src:liu-diesel2-software-2018] [src:liu-ekberg-2018-sne-open-mvem-hd-diesel p.2, p.6]. The measured maps are not released. Port with parameter JSON: `crates/esim-liu`. | Reference parameter set; source of the scaled maps below |
| `deere-4045` | Garrett T300-08, A/R 0.96, part 471049-5004S, fixed geometry [src:turbomaster-garrett-471049-5004s] (cross-reference from the Deere part number is an aftermarket claim [src:turbochargersdirect-garrett-471049-5004s]); no wastegate: the EPA archive and the maker's images of the certified parts show a fixed turbocharger (E14, a fact derived from these records) [src:epa-nonroad-ci-certification-archive-1996-2011-deere-4045hf285 p.1] [src:deere-shop-turbocharger-product-images p.1] | None; the distributor page has no map [src:turbomaster-garrett-471049-5004s] | Scaled LiU maps, Section 10; free-floating turbine. The wastegated configuration is kept as the named alternative E17 for the sensitivity study |
| `ddc-s60` | Detroit Diesel 23522188 [src:army-tm-9-2320-302-24p-m915a3-repair-parts p.91], a Garrett GT4294JNS 702015 or GTA4294 714788 (same rotating assembly as the catalogue GT4294 731376-1, wastegated turbine housing 451911-27) or a BorgWarner K31 [src:ddc-6se483-series-60-service-manual-2004 p.1453] [src:turbomaster-garrett-714788-5001s p.1] | The maker's catalogue map of the GT4294 731376-1 [src:garrett-gt4294-731376-1-catalog-sheet-2005 p.1] | Catalogue map fitted, Section 10.1; wastegate as orifice, its port and the rotor inertia scaled from LiU (S1, E14) |
| `navistar-dt466` | BorgWarner S300V variable-geometry turbocharger (S300V110, S300V111, S300V118, S300V129 by OE part number) [src:borgwarner-s300v-bv63-navistar-dt-epa04-epa07-cross-reference-2017] | None. The nearest published S300-frame sheet (fixed-geometry S300SX-E) gives compressor wheel diameters of 83.47–91.44 mm and turbine wheel diameters of 76.20–79.76 mm, not data for the S300V [src:borgwarner-airwerks-s300sx-e-super-core-sheet] | Scaled LiU maps with the Wahlström VGT area factor; VGT parameter values to be taken from the LiU Diesel (EGR/VGT) package [src:liu-tcdi-egr-vgt-software-2011] |

Aftermarket compressor maps, where they exist, are published as plotted images: speed lines
of pressure ratio against corrected flow with efficiency islands, a surge line on the left and
a choke line on the right, which for Garrett maps is where efficiency falls below 58 %
[src:garrett-turbo-tech-103-compressor-mapping p.4]. Digitizing such an image gives a few
points per speed line between surge and choke and nothing below the lowest speed line,
nothing left of surge, and nothing below pressure ratio 1. Gas-stand maps in general cover
only the region between surge line and choke [src:leufven-2013-liu-diss-1516-centrifugal-compressors p.34],
and turbine maps have a limited flow range because the loading compressor limits it
[src:leufven-2013-liu-diss-1516-centrifugal-compressors p.34].

### Why the parametric model is the default

1. The only parameterized turbomachinery data for any registry engine are the LiU parameter
   sets, and they are parameters of exactly these parametric models.
2. Transients need regions no map contains: idle and spin-up from rest, pressure ratio below
   1 (compressor as restriction), surge with reverse flow, and overspeed. A table must be
   extended into these regions by a model anyway; the Ellipse model covers them by
   construction, has been fitted to large map databases and extrapolated to low speed
   [src:llamas-eriksson-2018-lith-isy-r-3102-cpgui p.1]
   [src:leufven-eriksson-2011-ifac-surge-choke-compressor p.2].
3. Its value and slope are analytic and continuous inside each region, which implicit
   integrators need.
4. Scaling and degradation act on a handful of factors instead of a grid.

Its cost is the fit residual: for the Scania map the compressor model reproduces dataset A
with mean relative errors of 0.13 % in flow and 1.34 % in efficiency (Table 5)
[src:liu-ekberg-2018-sne-open-mvem-hd-diesel p.7]. When a digitized map is better
represented point by point, the table implementation (Section 5) is used.

A design study made for this document shows why a table is not a good default near choke:
sampling the LiU Ellipse model on 12 speed lines × 21 beta nodes (beta along the superellipse
angle) and interpolating as in Section 5 reproduces pressure ratio within 0.36 % for β ≤ 0.9,
but errors reach 27 % in the last beta cell of the highest speed line, where the speed line
is nearly vertical; 23 × 41 nodes give 5.4·10⁻⁵ for β ≤ 0.9 and still 16 % in the last cell.

## 3. Corrected and reduced quantities

### 3.1 Compressor

Maps use corrected flow and speed with reference conditions supplied with the map
[src:llamas-eriksson-2018-lith-isy-r-3102-cpgui p.3]
[src:leufven-2013-liu-diss-1516-centrifugal-compressors p.31-32]:

```text
ρR = R1 / R_map                       gas-constant ratio (-)
θ1 = (T1 / T_ref) · ρR                temperature ratio with gas correction (-)
δ1 = p1 / p_ref                       pressure ratio to reference (-)
W̄  = W · sqrt(θ1) / δ1               corrected flow (kg/s)
Ω̄  = ω / sqrt(θ1)                    corrected speed (rad/s)
n  = Ω̄ / Ω̄_max                       normalized corrected speed (-)
Π  = p2 / p1                          pressure ratio (-)
```

`ρR` extends the standard correction to a gas whose specific gas constant differs from the
map gas; it follows from making the flow and blade Mach numbers equal (assumption A1: equal
isentropic exponent; the γ dependence is neglected). For dry air it is 1 by setting `R_map`
to the dry-air value from `esim-thermo` (287.03 J/(kg K)); humid air gives values slightly
above 1, low-pressure EGR slightly below. Specific enthalpy differences scale with `R T`, so
the actual specific work is `θ1` times the corrected work. LiU Diesel 2 uses
`T_ref = 293 K`, `p_ref = 101300 Pa`, `Ω̄_max = 122992.56 rpm` (12 879.8 rad/s),
`W̄_max = 0.63127 kg/s`, `Π_max = 4.87869`, and no gas correction (`ρR = 1`)
[src:liu-diesel2-software-2018].

### 3.2 Turbine

Turbine data use the turbine flow parameter and speed parameter without reference states
[src:leufven-2013-liu-diss-1516-centrifugal-compressors p.33]
[src:soler-2020-upv-thesis-radial-turbochargers-unsteady p.66]:

```text
π_t  = p4 / p3                         expansion ratio, outlet over inlet (-), ≤ 1 in forward flow
Ψ    = W · sqrt(T3 · ρR) / p3          reduced flow (kg K^0.5 / (s Pa))
Ω_t  = ω / sqrt(T3 · ρR)               reduced speed (rad / (s K^0.5))
ρR   = R3 / R_map,t
```

The orientation `p4/p3` follows LiU Diesel 2 and Wahlström; Leufvén uses the inverse
[src:leufven-2013-liu-diss-1516-centrifugal-compressors p.33]. LiU Diesel 2 states flow in
kg/s·K^0.5/kPa and speed in rpm/K^0.5 divided by 1000 (flow) or 10 000 (efficiency)
[src:liu-ekberg-2018-sne-open-mvem-hd-diesel p.6]; the parameter build converts: LiU
`W_t,corr = 1000 · Ψ`, LiU `N_tc,corr,I = Ω_t · (30/π) / 1000`. Wahlström's flow law already
contains `sqrt(R_e)` [src:wahlstrom-eriksson-2011-vgt-egr-mvem p.14], which is `ρR` with
`R_map,t = 1 J/(kg K)` folded into the area. For LiU reproduction `ρR = 1`.

Exhaust gas constants change little with composition: 287.03 J/(kg K) for dry air and 285.98
for stoichiometric products of CH1.8 in `esim-thermo`, so `sqrt(ρR)` stays within 0.2 % of 1.

## 4. Compressor, parametric model

### 4.1 Speed functions

LiU CPgui base functions of `n` [src:llamas-eriksson-2018-lith-isy-r-3102-cpgui p.9], with
the zero-flow pressure ratio of the surge region [src:llamas-eriksson-2018-lith-isy-r-3102-cpgui p.10]:

```text
W̄_Ch(n)  = W̄_max · (C_Wch1 + C_Wch2 · atan(C_Wch3 · n − C_Wch4))     choke-line flow
Π_Ch(n)  = Π_max · (C_Πch1 + C_Πch2 · n^C_Πch3)                      choke-line pressure ratio
W̄_ZS(n)  = W̄_max · C_Wzs1 · n^C_Wzs2                                 zero-slope-line flow
Π_ZS(n)  = 1 + (Π_max − 1) · C_Πzs1 · n^C_Πzs2                       zero-slope-line pressure ratio
CUR(n)   = C_cur1 + C_cur2 · n^C_cur3                                 ellipse exponent
Π_c0(n)  = Π_ZS(n) − Γ · (Π_ZS(n) − 1)                                pressure ratio at zero flow
```

`W̄_ZS(0) = 0` and `Π_ZS(0) = 1`, so the zero-speed line passes through zero flow at unit
pressure ratio, as the zero-speed line must [src:gasturb-smooth-c9-compressor-maps p.38]
[src:leufven-eriksson-2011-ifac-surge-choke-compressor p.4]. `Γ` is the surge property
`(Π_max − Π_min)/(Π_max − 1)` of a deep-surge cycle
[src:leufven-eriksson-2011-ifac-surge-choke-compressor p.3]; CPgui fixes `Γ = 1/2`
[src:llamas-eriksson-2018-lith-isy-r-3102-cpgui p.10], Leufvén measured about 50 % on a surge
rig and suggests 35 % without surge data [src:leufven-eriksson-2011-ifac-surge-choke-compressor p.4-5].
Default `Γ = 0.5`, provenance class assumed, with a sensitivity study in the surge test.

The speed functions are evaluated at `n_c = min(max(n, 0), n_valid)`, where `n_valid` is the
largest `n ≤ 1.2` for which `W̄_Ch > W̄_ZS` and `Π_ZS > Π_Ch` hold on a 1000-point scan made at
construction. A model whose functions violate either inequality anywhere in `[0, 1]` is
rejected. `n > 1` is extrapolation (overspeed); the output carries the region flag
`AboveMapSpeed` when `n > 1`.

### 4.2 Pressure build-up for a given flow (backward)

Four regions in `W̄` at fixed `n` [src:llamas-eriksson-2018-lith-isy-r-3102-cpgui p.8-11, p.15]
[src:leufven-2013-liu-diss-1516-centrifugal-compressors p.59-61]:

```text
Reverse flow, W̄ < 0  (compressor as a poor turbine):
    u  = −W̄ / (K0 · W̄_max)
    Π̂  = (Π_c0 − 1) + (1 − u²)^(−1/Kt)                       for u ≤ u_cap
    Π̂  = Π̂(u_cap) + Π̂'(u_cap) · (W̄ − W̄_cap)                 for u > u_cap  (linear, C¹)

Unstable branch, 0 ≤ W̄ < W̄_ZS:
    s  = W̄ / W̄_ZS
    Π̂  = Π_c0 + (Π_ZS − Π_c0) · (3 s² − 2 s³)

Ellipse, W̄_ZS ≤ W̄ ≤ W̄_sw:
    x  = (W̄ − W̄_ZS) / (W̄_Ch − W̄_ZS)
    Π̂  = Π_Ch + (Π_ZS − Π_Ch) · (1 − x^CUR)^(1/CUR)

Beyond choke, W̄ > W̄_sw:
    Π̂  = Π_sw · exp(−σ · (W̄ − W̄_sw)),   σ = −Π̂'(W̄_sw) / Π_sw
```

with `W̄_sw = W̄_ZS + x_sw (W̄_Ch − W̄_ZS)`, `Π_sw = Π̂(W̄_sw)` from the ellipse,
`Π̂'(W̄_sw) = −(Π_ZS − Π_Ch) x_sw^(CUR−1) (1 − x_sw^CUR)^(1/CUR − 1) / (W̄_Ch − W̄_ZS)`.

- The ellipse is CPgui eq. (9) solved for pressure ratio. CPgui's printed eq. (15) has `W̄_Ch`
  where `W̄_ZS` belongs in the numerator; eq. (9) is the consistent form.
- The unstable-branch cubic has zero slope at zero flow and at the zero-slope line
  [src:leufven-2013-liu-diss-1516-centrifugal-compressors p.60]
  [src:leufven-eriksson-2011-ifac-surge-choke-compressor p.3]. CPgui's optional reshaping
  of this cubic by a parameter `C_s` [src:llamas-eriksson-2018-lith-isy-r-3102-cpgui p.10]
  is not implemented (`C_s = 1`); LiU Diesel 2 has no `C_s`.
- Reverse flow is CPgui eq. (19) with the rule-of-thumb defaults `Kt = 2`, `K0 = 0.3`
  [src:llamas-eriksson-2018-lith-isy-r-3102-cpgui p.10-11]. Its vertical asymptote at
  `W̄ = −K0 W̄_max` is cut at `u_cap = 0.95` and continued linearly, so the model returns a
  finite value for any flow an integrator proposes (design choice).
- The region beyond choke follows Leufvén's description of a fourth region that decays
  asymptotically to zero pressure ratio [src:leufven-2013-liu-diss-1516-centrifugal-compressors p.60].
  The exponential form and the switch point `x_sw = 0.99` are this design's choices; they
  replace the vertical tangent of the ellipse at `x = 1` by a finite slope. CPgui leaves this
  region undefined in backward mode [src:llamas-eriksson-2018-lith-isy-r-3102-cpgui p.15].

Continuity: value and first derivative in `W̄` are continuous at `W̄ = 0` (both sides have
zero slope), at `W̄_ZS` (both zero slope), at `W̄_sw` (by construction of `σ`) and at
`W̄_cap`. The second derivative jumps at each boundary. `Π̂` is continuous in `n`; its
derivative in `n` is continuous except where `n_c` saturates.

At `n = 0` the unstable branch is empty, `Π_c0 = 1`, and the ellipse runs from `(0, 1)` with a
horizontal tangent to `(W̄_Ch(0), Π_Ch(0))`, below 1 for all positive flow; reverse flow needs
`Π̂ > 1`. This is the shape a zero-speed line must have: through zero flow at unit pressure
ratio with a horizontal tangent, below 1 elsewhere for positive flow
[src:gasturb-smooth-c9-compressor-maps p.38].

### 4.3 Flow for a given pressure ratio (forward)

The exact inverse of 4.2 on the stable side, plus CPgui's linear branch above the
zero-slope line [src:llamas-eriksson-2018-lith-isy-r-3102-cpgui p.13]:

```text
Π > Π_ZS:              W̄ = W̄_ZS − (Π − Π_ZS) / α,   α = 0.15 · Π_max / W̄_max
Π_sw ≤ Π ≤ Π_ZS:       W̄ = W̄_ZS + (W̄_Ch − W̄_ZS) · (1 − y^CUR)^(1/CUR),  y = (Π − Π_Ch)/(Π_ZS − Π_Ch)
Π < Π_sw:              W̄ = W̄_sw + ln(Π_sw / Π) / σ
```

The middle line is LiU Diesel 2's flow equation [src:llamas-eriksson-2018-lith-isy-r-3102-cpgui p.9];
for `Π ≥ Π_sw` it reproduces the LiU code exactly. The linear branch above `Π_ZS` "has no
physical meaning" and exists only so that the function is defined; the simulation must only
pass through it during fast transients [src:llamas-eriksson-2018-lith-isy-r-3102-cpgui p.14],
and the output flags it as `SurgeLinear`. At `Π_ZS` the forward flow is continuous but its
slope `dW̄/dΠ` is unbounded from the ellipse side (the speed line is flat there); this is
inherent to forward causality. At `Π_sw` value and slope are continuous.

Forward mode cannot represent surge cycles: it is a quasi-static model with an invented
branch above the zero-slope line. Backward mode can.

### 4.4 Compressor mass-flow state (backward mode)

Moore-Greitzer duct momentum [src:leufven-eriksson-2011-ifac-surge-choke-compressor p.3]
[src:leufven-2013-liu-diss-1516-centrifugal-compressors p.50-51]:

```text
dW/dt = (A_d / L_d) · (Π̂(W̄, n) · p1 − p2)
```

with duct area `A_d = π d_c²/4` and length `L_d`. Steady state is `p2 = Π̂ p1`, identical to
forward mode on the stable branch, independent of `A_d/L_d`. Leufvén's example uses
`d_c = 0.04 m`, `L_d = 1 m`, so that 0.8 kPa drives 1 kg/s² of flow acceleration
[src:leufven-eriksson-2011-ifac-surge-choke-compressor p.4]. Default for engines without
duct data: `d_c` = impeller diameter `D2`, `L_d = 1 m` (assumed).

Stiffness: linearized, the state relaxes at rate
`λ = (A_d/L_d) · p1 · |∂Π̂/∂W̄| · sqrt(θ1)/δ1`. For the LiU compressor at `ω = 10 000 rad/s`,
`Π = 2.5` the slope is `∂Π̂/∂W̄ = −8.1 (kg/s)⁻¹`; with `D2 = 0.094 m`, `L_d = 1 m` this gives
`λ ≈ 5.8·10³ s⁻¹` (time constant 0.17 ms), and the slope grows to about −22 at `W̄ = 0.58 kg/s`
and further towards choke. Backward mode therefore needs the L-stable implicit integrator
(`esim_solve::Sdirk`) or substeps well below 0.3 ms with RK4.

The plant gains one state per compressor in backward mode, listed in the architecture's state
list ([architecture](../architecture.md), "Plant, mean-value level").

### 4.5 Work, power and torque

Enthalpy-based work model [src:llamas-eriksson-2018-lith-isy-r-3102-cpgui p.11]: the Euler
work input is linear in flow at fixed speed, plus a disc-friction and recirculation loss
term; in corrected quantities (J/kg, at `T_ref`):

```text
b(n) = Δh_max · (C_b1 n² + C_b2 n³)
a(n) = (Δh_max / W̄_max) · C_a1 n / (1 + C_a2 n²)^C_a3
e(W̄, n) = b(n) − a(n) · W̄                          corrected Euler work (J/kg)
c_L = C_loss · ρ_ref · D2³ / 2                      loss coefficient (kg)
Δh̄ = (1 + c_L Ω̄ / W̄) · e                          corrected actual work (J/kg)
```

CPgui writes the loss factor as `C_loss ρ01 D2³ π N̄ / (60 W̄)` with `N̄` in rpm
[src:llamas-eriksson-2018-lith-isy-r-3102-cpgui p.11]; `π N̄/60 = Ω̄/2`. LiU Diesel 2 uses a
constant `ρ_ref = 1.18902 kg/m³` (`rho1`) instead of the inlet density, which keeps `Δh̄` a
function of corrected quantities only; this design does the same. LiU's code stores `a` with
the opposite sign and adds `a W̄`; the product is identical.

Physical power and torque, written so that nothing divides by the flow or the speed:

```text
P_c  = θ1 · e · (W + c_L · Ω̄ · δ1 / sqrt(θ1))                       (W)
Tq_c = P_c / ω = sqrt(θ1) · W · (e / Ω̄) + c_L · δ1 · e                (N m)
e / Ω̄ = [Δh_max (C_b1 n + C_b2 n²) − (Δh_max/W̄_max) C_a1 W̄ / (1 + C_a2 n²)^C_a3] / Ω̄_max
```

Both stay finite at `ω = 0`, where `P_c = 0` and the torque is the stall torque. For LiU
Diesel 2 (`ρR = 1`) `P_c = W · θ1 · Δh̄`, which equals the LiU expression
`c_p W (T_out − T_in)` with `T_out = T_in + T_in (Π^k − 1)/η_c` and
`η_c = c_p T_ref (Π^k − 1)/Δh̄` to rounding.

The model is defined for reverse flow too: `e` grows for `W̄ < 0` because `a > 0`, and `P_c`
turns negative (the compressor drives the shaft, a turbine action) once the reverse flow
exceeds `c_L Ω̄ δ1 / sqrt(θ1)`. Leufvén describes the compressor as acting as a turbine
during the reverse-flow periods of surge [src:leufven-2013-liu-diss-1516-centrifugal-compressors p.61];
CPgui does not validate work in reverse flow. The size of the reverse-flow work is therefore
uncertain (open risk R5).

### 4.6 Outlet state and efficiency

Steady-flow outlet enthalpy for `W > 0`: `h2 = h1 + P_c / W`. With variable properties, the
isentropic outlet state has the inlet's entropy at `p2`:

```text
T2s from  s0(T2s) = s0(T1) + R ln(Π)        (Mixture::temperature_after_isentropic(T1, Π))
Δh_is = h(T2s, f1) − h(T1, f1)
η_c   = Δh_is · W / P_c                     reported for W > 0 and Π > 1, else 0 with region flag
T2    = temperature_from_h(h1 + P_c / W, f1)
```

For a representation that supplies an efficiency instead of a work (table maps converted from
`η`, Section 5), the same relation is used in the other direction, `h2 = h1 + Δh_is / η`.
Carrying work rather than efficiency avoids the singularity at `Π = 1`, where efficiency jumps
from +∞ to −∞ while the work stays finite [src:gasturb-smooth-c9-compressor-maps p.38].

Constant-property option (for LiU reproduction): `Δh_is = c_p T1 (Π^k − 1)`, `k = (γ − 1)/γ`,
`T2 = T1 + P_c / (W c_p)`, with LiU's `c_p = 1008.80 J/(kg K)`, `γ = 1.397694`.

Gas-property variation matters for compressor efficiency at the level of percent: variation
in γ was found to give about 2.5 % overestimation and 5 % underestimation of `η_c` over the
temperature range studied [src:leufven-2013-liu-diss-1516-centrifugal-compressors p.30]. Over
the LiU points of test C4 the variable-property efficiency differs from LiU's by less than
3·10⁻⁴ and the outlet temperature by at most 1.05 K.

### 4.7 Energy coupling to the volumes

The compressor connects the inlet volume (or ambient boundary) `a` to the outlet volume `b`.
With `Stream::from_point(W, a_point)` for `W ≥ 0` and `Stream::from_point(W, b_point)` for
`W < 0` (the stream carries the properties of the side it comes from):

```text
rate_a.add_outflow(&stream)
rate_b.add_inflow(&stream)
rate_b.add_heat(s · P_c)
rate_a.add_heat((1 − s) · P_c)
s = 0.5 · (1 + W / sqrt(W² + W_ε²)),   W_ε = 10⁻⁴ · W̄_max · δ1 / sqrt(θ1)
```

The shaft power goes into the volume that receives the flow; near zero flow it is shared
smoothly. Whatever `s` is, the total energy added is exactly `P_c`, and in steady forward flow
volume `b` receives `W h1 + P_c = W h2`. Nothing divides by `W`. `add_heat` is the volume
module's generic power input; it is used here for shaft work.

### 4.8 Zero and near-zero through-flow with the rotor turning

When the engine stops while the turbocharger still turns, nothing flows through the
compressor: in backward mode its flow state swings about zero between the compressor and the
closed intake and decays. The model's behaviour there:

- **Pressure.** At `W̄ = 0` the pressure build-up is the speed line's zero-flow pressure ratio
  `Π_c0` of Section 4.1, the quantity Leufvén and Eriksson single out as the one that matters
  most at zero mass flow [src:leufven-eriksson-2011-ifac-surge-choke-compressor p.7]; the
  unstable branch of Section 4.2 joins it to the zero-slope line.
- **Power and torque.** At `W̄ = 0` the Euler term vanishes and what remains is the loss term
  of Section 4.5, which CPgui describes as compressor wheel friction and recirculation at low
  flows [src:llamas-eriksson-2018-lith-isy-r-3102-cpgui p.11]: `P_c = θ1 · e · c_L · Ω̄ · δ1 /
  sqrt(θ1)` and `Tq_c = c_L · δ1 · e`, finite, positive, and in physical quantities
  proportional to `ρ1 ω³` as disc friction is (`e ∝ n²`, `c_L ∝ D2³`). It brakes the rotor.
- **Where the power goes.** The power heats the gas on both sides through the sharing `s` of
  Section 4.7 (half each at zero flow), the way recirculating gas absorbs work and returns
  to the inlet at low flow [src:leufven-2013-liu-diss-1516-centrifugal-compressors p.38].
- **Outlet temperature of the delivered gas.** The steady-flow relation of Section 4.6,
  `h2 = h1 + P_c / W`, charges the loss power, which does not vanish with the flow, to the
  through-flow alone; its specific work `c_L Ω̄ e / W̄` grows without bound as `W̄ → 0⁺` and the
  temperature inversion fails. Below the zero-slope line, `0 < W̄ < W̄_ZS`, the delivered gas
  therefore carries the loss per unit flow of the zero-slope line:

  ```text
  h2 = h1 + θ1 · e(W̄, n) · (1 + c_L Ω̄ / W̄_ZS(n))           0 < W̄ < W̄_ZS
  h2 = h1 + P_c / W                                          W̄ ≥ W̄_ZS (Section 4.6)
  ```

  and the rest of the loss heats the recirculating gas, which the sharing of Section 4.7
  already books to the two volumes. The two lines agree at `W̄_ZS` and `h2` stays finite as
  `W̄ → 0⁺`; for `W ≤ 0` the outlet temperature stays the inlet temperature (Section 4.6). The
  outlet temperature and the efficiency are diagnostics: neither feeds back into the volumes.
  What changes is that a solver's trial state at a small positive flow, which the failed
  temperature inversion used to reject, is now accepted. For a scaled map `W̄_ZS` is the
  scaled machine's, `s_W · W̄_ZS(n / s_N)`; a table map carries its work directly
  (Section 5) and needs no such limit.

Test C9 checks these properties on the LiU compressor; the engine stop of the Deere 4045
(composed run EC6, turbocharger at about 1000 rad/s when the crankshaft stops) runs to its end
with the delivered gas within 7 K of the inlet.

## 5. Compressor, table map

Used when a digitized map is to be reproduced point by point. Data: speed lines `N̄_i`,
`i = 0..I`, with `N̄_0 = 0` mandatory, and beta nodes `β_j ∈ [0, 1]`, `j = 0..J`, `β = 0` on the
zero-slope line, `β = 1` on the choke line. Each node holds `W̄_ij`, `Π_ij` and the corrected
actual work `Δh̄_ij` (J/kg at `T_ref`). Beta lines are the standard way to read a compressor
map: speed lines are vertical at high speed and horizontal at low speed, so neither flow nor
pressure ratio alone locates a point, while beta lines cross each speed line once
[src:gasturb-smooth-c9-compressor-maps p.36] [src:nasa-tm-2007-214690-npss-cycle-analysis p.43].

Construction (offline, Python, recorded as a calibration procedure):

1. Fit the parametric model of Section 4 to the digitized points (CPgui's total-least-squares
   method [src:llamas-eriksson-2018-lith-isy-r-3102-cpgui p.15-16]).
2. Map efficiencies to work: `Δh̄ = Δh_is,var(T_ref, Π) / η_map`, with `Δh_is,var` from equal
   entropy for dry air at `T_ref` (the isentropic rise over efficiency of 4.6, evaluated at
   the reference inlet).
3. Place beta nodes along each measured speed line by normalized arc length in the plane
   `(W̄/W̄_max, Π/Π_max)` between the line's zero-slope and choke points, interpolating the
   measured points with monotone cubic interpolation along the line.
4. Generate the `N̄ = 0` line and any line below the lowest measured speed from the fitted
   parametric model, with `Δh̄ = 0` on `N̄ = 0`. This turns low-speed extrapolation into
   interpolation towards the zero-speed line, the method recommended for map extension
   [src:gasturb-smooth-c9-compressor-maps p.40].

Interpolation at `(N̄, β)`:

1. In `β`, on each of the four speed lines around `N̄`: monotone piecewise-cubic Hermite
   (Fritsch-Carlson slopes: zero where adjacent secants differ in sign, otherwise the
   weighted harmonic mean `(w1 + w2)/(w1/d_{k−1} + w2/d_k)`, `w1 = 2h_k + h_{k−1}`,
   `w2 = h_k + 2h_{k−1}`; one-sided three-point end slopes limited to the secant's sign and to
   three times its size).
2. In `N̄`, across those four values: cubic Hermite with fixed-weight slopes
   `m_i = (h_i d_{i−1} + h_{i−1} d_i)/(h_{i−1} + h_i)` (exact for quadratics), one-sided secants
   at the first and last line.

Properties: nodes are reproduced exactly; value and first derivative are continuous in `β`
everywhere and in `N̄` everywhere; along each speed line the interpolant is monotone where the
data are. Interpolation in `N̄` is a fixed-weight linear combination with some negative
weights, so monotonicity in `β` between speed lines is not guaranteed. Construction therefore
checks strict monotonicity of `W̄` (increasing) and `Π` (decreasing) in `β` on a grid refined
8 × 8 inside every cell and rejects the table otherwise.

Backward evaluation: solve `W̄(N̄, β) = W̄` for `β ∈ [0, 1]` by Newton's method with a bracket
and bisection fallback (tolerance 10⁻¹³ in `β`, at most 60 iterations), then `Π̂ = Π(N̄, β*)`.
Forward evaluation: solve `Π(N̄, β) = Π` the same way. Outside `[W̄(N̄,0), W̄(N̄,1)]` (or
outside `[Π(N̄,1), Π(N̄,0)]`) the formulas of 4.2 and 4.3 apply with the edge values
`W̄_ZS = W̄(N̄,0)`, `Π_ZS = Π(N̄,0)`, `W̄_sw = W̄(N̄,1)`, `Π_sw = Π(N̄,1)`,
`Π̂'(W̄_sw) = (∂Π/∂β)/(∂W̄/∂β)` at `β = 1`, and `Π_c0`, `K0`, `Kt`, `Γ` as parameters of the
table. Work outside the table is continued linearly in `W̄` from the nearer edge with the
edge's slope `(∂Δh̄/∂β)/(∂W̄/∂β)`, the same linear-in-flow structure as the Euler model.
Torque at small speed uses `Δh̄/Ω̄`, which is finite because `Δh̄ = 0` on `N̄ = 0`; below
`10⁻⁶ N̄_1` it is replaced by the Hermite slope at `N̄ = 0`.

## 6. Turbine

### 6.1 Flow

Nozzle-type law with speed-dependent coefficients [src:liu-ekberg-2018-sne-open-mvem-hd-diesel p.5-6],
generalizing the square-root law `W̄_t = c1 sqrt(1 − Π_t^(−c2))`
[src:leufven-2013-liu-diss-1516-centrifugal-compressors p.44, p.47] and Wahlström's VGT law
[src:wahlstrom-eriksson-2011-vgt-egr-mvem p.14-15]:

```text
Ñ   = Ω_t / Ω_flow                       (LiU: Ω_flow = 1000 rpm/K^0.5 = 104.72 rad/(s K^0.5))
Ψ0  = c00 + c02 Ñ²
k1  = c10 + c11 Ñ
k2  = c20 + c21 Ñ + c22 Ñ²
Ψ   = Ψ0 · f_vgt(u_vgt) · F(π_t)
F   = (1 − π_t^k1)^k2                     for π_t ≤ π_lin
F   = A x + B x³,  x = 1 − π_t            for π_lin < π_t ≤ 1
W   = Ψ · p3 / sqrt(T3 · ρR)
```

The cubic replaces the infinite slope of `(1 − π^k1)^k2` at `π = 1` (LiU's `k2` is 0.86–0.91)
by a finite one, exactly as `esim_flow::Orifice::regularized_flow_function` does for the
orifice: `A = (3 F_l − x_l F'_l)/(2 x_l)`, `B = (x_l F'_l − F_l)/(2 x_l³)`, `x_l = 1 − π_lin`,
`F'_l = dF/dx` at `x_l` `= k2 (1 − π_lin^k1)^(k2−1) k1 π_lin^(k1−1)`. Default `π_lin = 0.99`;
every LiU reference point has `π_t < 0.75`, where the law is unchanged.

Reverse pressure difference (`p4 > p3`): the same law with the roles of the two sides
swapped (inlet state taken from the outlet volume), negative flow, and no shaft work. This
region exists only in transients; no data back it.

Fixed geometry: `f_vgt = 1`. VGT, Wahlström's effective-area function of the actuator
position `ũ` (`0..1`, after the first-order actuator lag the plant models separately)
[src:wahlstrom-eriksson-2011-vgt-egr-mvem p.15]:

```text
f_vgt(ũ) = c_f2 + c_f1 · sqrt(max(0, 1 − ((ũ − c_vgt2)/c_vgt1)²))
```

Its value is continuous; its slope jumps where the root argument reaches zero. Wahlström's
flow law corresponds to `k1 = K_t`, `k2 = 1/2`, `Ψ0 = A_vgt,max / sqrt(R_e)`. A turbine flow
law fitted per VGT position with interpolation between positions is the usual alternative,
and the variation between positions is not linear [src:leufven-2013-liu-diss-1516-centrifugal-compressors p.44]
[src:soler-2020-upv-thesis-radial-turbochargers-unsteady p.58].

### 6.2 Isentropic expansion and blade speed ratio

```text
T4s from  s0(T4s) = s0(T3) + R ln(π_t)     (Mixture::temperature_after_isentropic(T3, π_t))
Δh_is = h(T3, f3) − h(T4s, f3)              variable properties
Δh_is = c_pe T3 (1 − π_t^((γe − 1)/γe))      constant-property option, LiU: c_pe = 1332, γe = 1.2734
c_s   = sqrt(2 Δh_is)                        isentropic spouting velocity
BSR   = r_t · ω / c_s                        LiU: r_t = 0.0435 m
```

[src:liu-ekberg-2018-sne-open-mvem-hd-diesel p.6] [src:wahlstrom-eriksson-2011-vgt-egr-mvem p.13].

### 6.3 Efficiency

Turbine efficiency collapses roughly onto a function of blade speed ratio; physically it is
zero at `BSR = 0` and at a `BSR` of about 1.1–1.3, beyond which the turbine acts as a
compressor, with a maximum at `BSR` 0.6–0.7 [src:leufven-2013-liu-diss-1516-centrifugal-compressors p.45].
Two forms with speed-dependent coefficients, `Ñ₂ = Ω_t / Ω_eta` (LiU:
`Ω_eta = 10 000 rpm/K^0.5`):

**Form Q, quadratic** (LiU Diesel 2, Wahlström)
[src:liu-ekberg-2018-sne-open-mvem-hd-diesel p.6] [src:wahlstrom-eriksson-2011-vgt-egr-mvem p.13]:

```text
η_t = η_max(Ñ₂) − k_η(Ñ₂) · (BSR − BSR_opt(Ñ₂))²
LiU:       η_max = c_η0 + c_η1 Ñ₂ + c_η2 Ñ₂²,  k_η = −(c_max0 + c_max1 Ñ₂),  BSR_opt = c_BSR0 + c_BSR1 Ñ₂ + c_BSR2 Ñ₂²
Wahlström: η_max, BSR_opt constant,  k_η = c_m1 · max(0, ω − c_m2)^c_m3
```

The LiU paper prints `η_max` as affine in `Ñ₂` (eq. 32e); the released code and parameter
file have the quadratic term `c_η2` [src:liu-diesel2-software-2018]. The code is the
reference. Form Q does not vanish at `BSR = 0`: for the LiU parameters at `Ñ₂ = 0.3` it gives
about −2.2, so the turbine would brake a shaft at rest and the turbocharger could not spin up
from standstill. Form Q is kept for reproduction of LiU and Wahlström; its torque is evaluated
as `P_t / max(ω, ω_floor)` with `ω_floor = 0.01 Ω̄_max`.

**Form Z, cubic through zero** (default for new parameter sets):

```text
r   = BSR / BSR_opt(Ñ₂, ũ)
g(r) = A r + B r² + C r³,   C = (r0 − 2)/(r0 − 1)²,  B = −1 − 2C,  A = 2 + C
η_t = η_max(Ñ₂, ũ) · g(r)
```

`g(0) = 0`, `g(1) = 1`, `g'(1) = 0`, `g(r0) = 0`, where `r0 = BSR_0/BSR_opt` places the upper
zero `BSR_0`. Beyond `r0` the turbine absorbs work, and `g` continues as the quadratic
`g'(r0) (r − r0) + ½ g''(r0) (r − r0)²`, which matches the cubic to the second derivative and
equals it for `r0 = 2` (`C = 0`). The specific work `η_t Δh_is = η_max g(r) U²/(2 BSR_opt² r²)`
(`U = r_t ω`) then stays bounded, of the order of `U²`, as the pressure drop vanishes at a
spinning rotor (`r → ∞`); the cubic with `C < 0` grows as `r` there and sends the outlet
enthalpy past the gas tables when exhaust pulsation at the crank-angle level takes the
turbine pressure ratio to 1. This is Leufvén's guideline of a cubic through the three points
[src:leufven-2013-liu-diss-1516-centrifugal-compressors p.45]; `r0 = 2` gives exactly the
parabola `η = C1 (2 BSR/C2 − (BSR/C2)²)` used in the literature
[src:leufven-2013-liu-diss-1516-centrifugal-compressors p.45, p.47]. `r0` must lie in
`(1.5, 2]`: at `r0 = 1.5` the slope `A` at the origin reaches zero (no stall torque), and below
it `g` turns negative near the origin. `η_max` and `BSR_opt` are quadratic polynomials in `Ñ₂`
and, for a VGT, in `ũ` (the efficiency peak position depends on vane position
[src:leufven-2013-liu-diss-1516-centrifugal-compressors p.45]).

Fitting Form Z to the LiU form Q (calibration step): for each `Ñ₂` on a grid, match
`η_max` and `BSR_opt` exactly and choose `r0` by least squares over the BSR range where the
LiU model is used (`BSR` from 0.7 to 0.95 at the points of test T3), clamped to `[1.55, 2]`.
The lower bound is structural, not a fit choice: `A = 2 + C` is the slope at the origin, and
`A ≤ 0` for `r0 ≤ 1.5`. For the Deere (grid `Ñ₂` from 0.8 to 1.2 times the base point E1) the
unclamped optimum is `r0` = 1.39, because LiU's quadratic falls off faster than any cubic of
this family that stays positive below `BSR_opt`; the clamp gives `r0` = 1.55 and the parameter
file's derivation records both values. The consequence is a turbine efficiency above LiU's
away from `BSR_opt`; the scale factor `s_W,t` fitted at rated absorbs it at that point only.

### 6.4 Power, torque, outlet state

```text
P_t  = W · η_t · Δh_is                     forward flow; 0 for reverse flow
Tq_t = P_t / ω
Form Z: Tq_t = W · η_max · Δh_is · (A + B r + C r²) · r_t / (BSR_opt · c_s)     finite at ω = 0
h4   = h3 − η_t · Δh_is                     steady forward flow
```

Energy coupling: `Stream::from_point(W, inlet_point)` (or the outlet point for reverse flow)
leaves the inlet volume and enters the outlet volume; `rate_outlet.add_heat(−P_t)`. In steady
forward flow the outlet receives `W h3 − P_t = W h4`. `P_t → 0` as `W → 0`.

Efficiency definitions differ between data sources. LiU Diesel 2 and Wahlström model the
product of turbine and mechanical efficiency, obtained from the compressor power,
`η_tm = W_c c_pa (T_c − T_amb) / P_t,s` [src:wahlstrom-eriksson-2011-vgt-egr-mvem p.13]
[src:liu-ekberg-2018-sne-open-mvem-hd-diesel p.5]; manufacturer turbine maps commonly use the
same compressor-power definition, which includes shaft friction
[src:leufven-2013-liu-diss-1516-centrifugal-compressors p.34, p.47]. With such efficiencies
the shaft friction model must be zero, or friction is counted twice.

### 6.5 Wastegate

A compressible restriction between the turbine inlet and outlet volumes,
`esim_flow::Orifice::new(A_wg,max · ũ_wg, C_d)` with `restriction_stream`, skipped when
`ũ_wg = 0` (`Orifice::new` rejects zero area). LiU Diesel 2 uses the same structure with
`A_wg,max = 9.4248·10⁻⁴ m²`, `C_d = 1` [src:liu-ekberg-2018-sne-open-mvem-hd-diesel p.6]
[src:liu-diesel2-software-2018], but with the Ohata flow function instead of the isentropic
one; its `C_d` is fitted with that function, which is `1/√2` of the isentropic function near
`Π = 1` and 0.79 of it choked. `esim_flow::FlowLaw::Ohata` provides it, and the M2
reproduction uses it for the wastegate and the throttle; with the isentropic law and LiU's
`C_d` the wastegate passes 27–41 % more flow. The wastegate acts on the turbine only through
the pressures and flows of the shared volumes; the turbine map is unchanged.

The wastegate position comes from the controller through an actuator, or, for a pneumatic
wastegate, from a regulator on the restriction (plant assembly design, topology): the
diaphragm's force balance opens the bypass linearly with the sensed pressure difference above
an opening pressure, `ũ_wg = clamp((p_sense − p_ref − p_crack)/p_span, 0, 1)` with its stops rounded over ±5 % of
the travel, and the actuator's own lag neglected.

### 6.6 Turbine table map

Turbine maps need no beta coordinate: pressure ratio and speed determine flow and efficiency
[src:nasa-tm-2007-214690-npss-cycle-analysis p.43]. Grid `(Ω_t,i, π_t,j)` with `Ψ_ij`, `η_ij`;
interpolation as in Section 5 with `π_t` in place of `β` (monotone cubic in `π_t`, fixed-weight
Hermite in `Ω_t`). Outside the measured `π_t` range, flow continues with the law of 6.1 fitted
to the two outermost points of the speed line (choked side: constant `Ψ` is not used because
the radial turbine does not choke completely [src:leufven-2013-liu-diss-1516-centrifugal-compressors p.43]);
efficiency outside the measured `BSR` range uses Form Z fitted per speed line. VGT tables are
a set of such maps at discrete positions with linear interpolation in `ũ`
[src:soler-2020-upv-thesis-radial-turbochargers-unsteady p.58]. Turbine maps are often
adiabatized and extrapolated with an equivalent-nozzle model before use
[src:soler-2020-upv-thesis-radial-turbochargers-unsteady p.55]; the parametric model of 6.1–6.3
fills that role here.

## 7. Turbocharger shaft

```text
J dω/dt = Tq_t − Tq_c − Tq_f
Tq_f    = c_v · (μ_oil / μ_ref) · ω
P_f     = Tq_f · ω                              to the oil (thermal model)
```

Newton's second law for the shaft with turbine, compressor and friction torques
[src:leufven-eriksson-2011-ifac-surge-choke-compressor p.3]; LiU Diesel 2 writes it in power
form `dω/dt = (P_t η_m − P_c)/(ω J)` [src:liu-ekberg-2018-sne-open-mvem-hd-diesel p.5], which
divides by `ω` and is replaced here by the torque form. LiU: `J = 3.5·10⁻⁴ kg m²`, `c_v = 0`
(friction inside `η_tm` and the compressor loss term) [src:liu-diesel2-software-2018].

Bearing friction: viscous journal-bearing friction from Petroff's equation is proportional to
oil viscosity and speed; a linear model `Tq_f = k_f ω` with `k_f = 3.23·10⁻⁶ kg m²/s` is
reported for a GT1749MV turbocharger [src:leufven-2013-liu-diss-1516-centrifugal-compressors p.46].
Thrust-bearing losses are the largest contributor and friction depends also on oil pressure
and axial load [src:leufven-2013-liu-diss-1516-centrifugal-compressors p.30]; manufacturer
affine models in speed showed up to 70 % error [src:leufven-2013-liu-diss-1516-centrifugal-compressors p.46].
The viscous model is chosen for its single parameter and its link to the oil model; axial-load
and oil-pressure terms are not modelled (open risk R7). `μ_oil/μ_ref` comes from the thermal
and lubrication model, 1 when absent. `c_v` for a new engine scales with `D³` from the
GT1749MV value (assumed), with a sensitivity study.

Standstill: the speed state may not go negative. When `ω ≤ 0` and the net torque is
negative, `dω/dt = 0`. Component models evaluate speed functions at `max(ω, 0)`.

Turbocharger speed is the sensor-chain quantity for turbo speed sensors (Deere Level 14
documents one [src:deere-ctm320-level14-hpcr-2015]).

## 8. Low speed, surge, choke: validity

| Region | Compressor | Turbine | Validity stated |
|---|---|---|---|
| Within measured speed lines, between surge and choke | Ellipse and work model | Flow law, efficiency | Fit accuracy of the source map (LiU: Section 2) |
| Below the lowest measured speed line | Same functions continued to `n = 0` | Same | Extrapolation. CPgui reports physically plausible low-speed extrapolation of flow and efficiency [src:llamas-eriksson-2018-lith-isy-r-3102-cpgui p.1]; no accuracy is claimed. The LiU map's lowest measured speed is not published (open risk R3). |
| Similarity at low speed | Euler work `e = b − aW̄` with `b ∝ n²`, `a ∝ n`: at fixed flow coefficient `W̄/n` the work scales as `n²`, the incompressible similarity law [src:gasturb-smooth-c9-compressor-maps p.39, p.52], up to the `C_b2 n³` term. LiU `W̄_ZS ∝ n^2.0` and `Π_ZS − 1 ∝ n^2.31`: the zero-slope line does not follow `W̄ ∝ n`. | `Ψ0`, `k1`, `k2` polynomial in `Ñ`, bounded at 0 | Similarity holds asymptotically for work; the flow line positions follow the fit |
| `n = 0` | Restriction: `Π̂ ≤ 1` for forward flow, horizontal tangent at zero flow, no work | Form Z: stall torque finite and positive; Form Q: invalid | Physically consistent shape [src:gasturb-smooth-c9-compressor-maps p.38] |
| `Π < 1`, positive flow (restriction) | Ellipse down to `Π_Ch`, exponential beyond | n/a | Ellipse region validated on restriction data [src:leufven-eriksson-2011-ifac-surge-choke-compressor p.6]; exponential region is a design choice |
| Left of zero-slope line, reverse flow | Backward mode only: cubic and turbine-like branch | Reverse: zero work restriction | Surge cycle shape is not sensitive to the unstable-branch shape [src:leufven-2013-liu-diss-1516-centrifugal-compressors p.51]; `Γ`, `K0`, `Kt` are assumed |
| `n > 1` | Speed functions extrapolated to `n_valid` | Polynomials extrapolated | Flagged `AboveMapSpeed`; overspeed studies only |

Surge in forward mode is not modelled: the linear branch above `Π_ZS` keeps the solution
defined and flags `SurgeLinear`. The surge line itself is a system property and is not a model
input [src:leufven-2013-liu-diss-1516-centrifugal-compressors p.61].

## 9. Heat transfer

Not modelled inside the compressor or turbine. What this means:

- Gas-stand maps are usually not adiabatic [src:leufven-2013-liu-diss-1516-centrifugal-compressors p.34].
  Heat from the turbine side lowers the measured compressor efficiency, most at low speed and
  near surge, while pressure ratio and flow are unaffected
  [src:leufven-2013-liu-diss-1516-centrifugal-compressors p.29]
  [src:marelli-2020-sae-2020-01-1010-turbocharger-heat-transfer p.4, p.10]. Turbine efficiencies
  derived from compressor power inherit the effect and can be unphysical at low speed
  [src:leufven-2013-liu-diss-1516-centrifugal-compressors p.29].
- The model uses map efficiencies as they are, so the apparent efficiency (heat included) of
  the source gas stand is applied at all inlet temperatures. On the engine, turbine inlet
  temperature differs from the gas stand, so compressor outlet temperature at low speed is
  uncertain by the size of the heat effect, which can be up to 20 % of compressor adiabatic
  power [src:leufven-2013-liu-diss-1516-centrifugal-compressors p.29].
- A map can be corrected towards adiabatic offline with CPgui's one-parameter Euler-work
  method (speed lines collapse in the Euler work coefficient against outlet flow coefficient;
  valid for maps measured at constant turbine inlet temperature)
  [src:llamas-eriksson-2018-lith-isy-r-3102-cpgui p.5-6]. The LiU parameter set was fitted by
  CPgui; whether the correction was applied is not stated.
- Turbine housing heat loss is part of the exhaust manifold or turbine-inlet volume heat
  transfer (thermal model), not of the turbine. LiU Diesel 2 models it as an exhaust manifold
  temperature drop [src:liu-ekberg-2018-sne-open-mvem-hd-diesel p.4].

## 10. Scaling a map to another engine

Scale factors in the style of NASA's map scaling: one factor for corrected flow, one for
pressure ratio minus one, one for efficiency; pressure ratio minus one because no work is done
at `Π = 1` [src:nasa-tm-2007-214690-npss-cycle-analysis p.41-43]. A scaled compressor
evaluates the base model at transformed arguments:

```text
W̄_b = W̄ / s_W,     n_b = n (Ω̄_max scaled by s_N),
Π   = 1 + s_Π (Π_b − 1)              for Π_b ≥ 1
Π   = Π_b^s_Π                        for Π_b < 1     (C¹ at Π_b = 1, stays positive)
Δh̄  = Δh̄_b · r(Π_b) / s_η
r(Π_b) = (Π^k − 1)/(Π_b^k − 1),  r(1) = s_Π,  k = 0.2857 (series for |Π_b − 1| < 10⁻⁶)
```

`r` converts the base work so that the efficiency becomes `s_η η_b` at the scaled pressure
ratio. The turbine scales `Ψ` by `s_W,t`, `(1/π_t − 1)` by `s_Π,t` (NASA's turbine
pressure-ratio factor [src:nasa-tm-2007-214690-npss-cycle-analysis p.43]) and `η` by `s_η,t`,
and evaluates its speed-dependent functions (`Ñ₂` and the efficiency polynomials) at the base
speed `Ω_t / s_N,t`. On a common shaft S1 gives `s_N,t = s_N`; without the turbine speed factor
a scaled compressor at its base corrected speed would drive the turbine at a speed parameter
`s_N` times the base one, far off the LiU efficiency polynomials.
NASA leaves the validity of any factor to the user
[src:nasa-tm-2007-214690-npss-cycle-analysis p.43]. Assumptions behind the factors:

| Label | Assumption | Consequence |
|---|---|---|
| S1 | Geometric similarity: the target wheels are the base wheels scaled by `s_D` | `s_W = s_D²` at equal Mach numbers; `s_N = 1/s_D` (equal tip speed at equal corrected speed); `J ∝ s_D⁵`; turbine radius `r_t ∝ s_D`, so BSR is unchanged |
| S2 | Equal Mach number similarity: same pressure ratio at the same tip speed | `s_Π = 1` unless the rated point demands otherwise |
| S3 | Reynolds-number effects neglected | Smaller machines are less efficient; `s_η` set from data when available, otherwise 1 with a sensitivity study of ±3 points |
| S4 | Same specific speed (design flow coefficient) | Efficiency islands keep their relative position |
| S5 | Compressor and turbine of the target are matched like the base | Turbine scale set by the shaft balance at the rated point |

Procedure per engine (calibration, Python, recorded):

1. Base point: the LiU Diesel 2 steady state at rated conditions, giving `(W̄_b, Π_b, n_b, η_b)`
   for the compressor and `(Ψ_b, π_t,b, η_t,b)` for the turbine.
2. Target compressor point from facts at rated: air flow, compressor inlet and outlet
   pressure (from boost and charge-air-cooler loss), compressor outlet temperature if
   published. `s_W = W̄_target/W̄_b`, `s_Π = (Π_target − 1)/(Π_b − 1)`,
   `s_η = η_target/η_b` (η from the published outlet temperature, else 1).
3. Speed: if turbocharger speed at rated is published, `s_N` from it; otherwise S1,
   `s_N = 1/sqrt(s_W)`. Inertia `J = J_b · s_W^(5/2)` (S1). Where a wheel diameter is
   published, `s_D = D2,target/D2,base` (LiU `D2 = 0.094 m`) checks S1: `s_W` should be close to
   `s_D²`. For the S300 frame the sheet's compressor wheels give `s_D` = 0.89–0.97
   [src:borgwarner-airwerks-s300sx-e-super-core-sheet], so `s_D² ≈ 0.8–0.95`, while the
   DT 466 has 0.6 times the Scania displacement; the gap is a measure of how far S1 holds.
4. Turbine: with the cylinder model's exhaust temperature `T3`, solve the rated-point shaft
   balance `W_t η_t Δh_is(π_t) = P_c + P_f` for `π_t`, then `s_W,t = Ψ_target/Ψ_b(π_t)`.
   `s_Π,t` and `s_η,t` stay 1 unless exhaust manifold pressure or turbine outlet temperature is
   published at rated, in which case they are fitted to it.
5. Check: the scaled plant at rated reproduces the facts used, and the full-load curve stays
   within the scaled map's speed range.

The Deere 4045HF285 rated point has published air flow, intake manifold pressure and
compressor discharge temperature ([selection](../engines/selection.md)), so `s_W`, `s_Π`,
`s_η` are all fixed by facts; the DT 466 has fewer published values and depends more on
S1–S5. The scaled maps are used for these two engines only; the Series 60 has the maker's map
(Section 10.1). The Scania base engine is 2.8 times the displacement of the Deere, so the
compressor flow factor is about 0.3: far from 1, which is when S1–S4 matter most (open risk
R1).

As implemented for the Deere ([audit report](../reports/audit-deere-4045.md), Sections 2 and
4): `s_W` = 0.292, `s_Π` = 0.804, `s_N = s_N,t` = 1.849 (S1), `J` and `r_t` by S1. Step 2's
`s_η` is fitted by the calibration loop to the published compressor outlet temperature
(1.351). The turbine has no wastegate (E14), so step 4 applies as written with the published
boost as its target: `s_W,t` = 0.579 is fitted to the rated boost. The controller's smoke
limit at 1000 rpm (E16) is checked against the published fuel and reported (6.9 % below it).
`s_Π,t` and `s_η,t` stay 1.

Corrected after the assumption audit: until then the turbine was wastegated (section 6.5, a
pneumatic regulator sensing compressor outlet pressure against ambient, bypass area LiU's times
`s_W`), the wastegate opening pressure was fitted to the published boost, and `s_W,t` = 0.344
was fitted to the smoke constraint E16. That procedure is kept, unchanged, for the named
alternative E17 (`deere-4045-hf285-t3.alt-wastegated`) of the sensitivity study.

### 10.1 Series 60: the maker's map

The Series 60 compressor and turbine are the maker's catalogue map of the Garrett GT4294
731376-1 [src:garrett-gt4294-731376-1-catalog-sheet-2005 p.1] (points stored in
`data/reference/garrett-gt4294-731376-1-catalog-sheet-2005/maps.toml`), fitted with the models of
this document by `esim_params.engines.ddc_s60_turbo` in the parameter build
([audit report](../reports/audit-ddc-s60.md), Section 4):

- Reference conditions are the map's own: compressor flow at 302.6 K and 96.18 kPa, turbine
  flow at 519 °R (288.3 K) and 14.7 psi (101.3 kPa)
  [src:garrett-performance-products-catalog-2002 p.42] [src:garrett-performance-products-catalog-2002 p.41];
  the compressor reference temperature is used for the speed lines too.
- Compressor flow: the Ellipse speed-line model, least squares on the orthogonal distance of the
  219 speed-line points (rms 0.0065 of the map's span). Compressor work: least squares on the
  isentropic efficiency of the 531 points of the efficiency contours (rms 0.011).
- Turbine: the nozzle flow law without speed terms on the 41 points of the 1.28 A/R curve (rms
  0.0098 relative); peak efficiency the printed 74 %, its shape against blade speed ratio LiU's
  (E9).
- Wheels unscaled (compressor 94 mm, turbine 82 mm). Rotor inertia and wastegate port are not
  printed and stay scaled from LiU (S1, E14).

The fitted unit differs from the catalogue unit in compressor cover and turbine housing, so the
map is carried over by ranged transfer factors, each run at both ends in the sensitivity study:
compressor flow D16 (0.97–1.03), compressor pressure ratio D17 (0.98–1.02), compressor
efficiency D10 (0.96–1.02), turbine flow D18 (0.95–1.06), turbine efficiency S3 (0.93–1.0).
None is fitted. Corrected after the assumption audit: until then the Series 60 used the scaled
LiU maps, with `s_η` and `s_W,t` fitted to a design compressor outlet temperature and boost taken
from the 14 L sibling.

## 11. Test plan

Each test lives in `crates/esim-plant/tests/turbo.rs` (or a module test where it checks a
private function), has a doc comment stating the physics it checks, and runs in well under a
second. LiU reference values come from `esim_liu::evaluate` with `Params::from_json` of the
fixture `crates/esim-liu/tests/fixtures/ice_param.json`, `u_thr = 1`, `u_wg = 0`; the four
states below. Compressor inlet is LiU ambient, `p1 = 100320 Pa`, `T1 = 298 K`; turbine outlet
`p4 = 100320 Pa`.

| Point | `N_ice` (rpm) | `u_f` (mg/cycle) | `ω` (rad/s) | `p2` (Pa) | `p_im` (Pa) | `p3` (Pa) |
|---|---|---|---|---|---|---|
| D | 800 | 40 | 6000 | 130416 (Π = 1.3) | 128000 | 135000 |
| A | 1200 | 100 | 8000 | 180576 (Π = 1.8) | 175000 | 190000 |
| B | 1500 | 150 | 10000 | 250800 (Π = 2.5) | 245000 | 270000 |
| C | 1800 | 200 | 12000 | 351120 (Π = 3.5) | 345000 | 380000 |

LiU outputs at these states (port output, Octave-equivalent to 10⁻⁹):

| Point | `W_c` (kg/s) | `P_c` (W) | `T_c` (K) | `η_c` | `T_em` (K) | `W_t` (kg/s) | `η_tm` | `P_t η_m` (W) | `T_t` (K) |
|---|---|---|---|---|---|---|---|---|---|
| D | 0.3371982187298001 | 13032.41121177765 | 336.3119288669259 | 0.6028859829147675 | 489.4794893207848 | 0.1969292645707842 | 0.8393357416378695 | 6655.395260270806 | 464.1072166975082 |
| A | 0.4233462147877939 | 31623.62264252556 | 372.0475089081117 | 0.7326315239448234 | 668.8781899460785 | 0.3167513105501973 | 0.8061553829425577 | 29151.16788658398 | 599.7853071475846 |
| B | 0.5203577185660963 | 63218.17332309196 | 418.4299362773963 | 0.7370474653628356 | 714.3778129140596 | 0.4594441414855590 | 0.7163494446561268 | 59971.21518722847 | 616.3823641535889 |
| C | 0.5937766118685313 | 110784.0913103561 | 482.9476541637792 | 0.6900388050740150 | 704.7042827357259 | 0.6383164618536867 | 0.6114850354449460 | 91116.11027296579 | 597.5388056081800 |

### Compressor

- **C1 Corrected quantities.** `W̄`, `Ω̄` and back give the input to 10⁻¹⁵ relative; at
  `T1 = T_ref`, `p1 = p_ref`, `ρR = 1` they equal `W`, `ω`.
- **C2 LiU flow, forward.** LiU parameters, forward mode, points D–C: `W` equals `W_c` above
  to 10⁻¹² relative.
- **C3 LiU flow, backward.** `Π̂(W̄(W_c), n) = p2/p1` to 10⁻¹² relative at D–C, and
  `forward(backward(W̄)) = W̄` to 10⁻¹² on 200 flows between `W̄_ZS` and `W̄_sw` at
  `n` ∈ {0.1, 0.4, 0.77, 1.0}.
- **C4 LiU power and temperature.** `P_c` equals LiU to 10⁻¹² relative. Constant-property
  option: `T2` and `η_c` equal LiU to 10⁻¹². Variable properties (dry standard air,
  `esim-thermo`), within 0.01 K and 2·10⁻⁵:

  | Point | `T2` (K) | `η_c` |
  |---|---|---|
  | D | 336.4448 | 0.60298 |
  | A | 372.1535 | 0.73284 |
  | B | 418.2626 | 0.73727 |
  | C | 481.9000 | 0.69016 |

- **C5 Region values.** LiU parameters, `ω = 10 000 rad/s`, `T1 = 298 K` (`n = 0.7698714580438377`),
  `Γ = 0.5`, `K0 = 0.3`, `Kt = 2`, `x_sw = 0.99`; corrected flows (kg/s), to 10⁻¹² relative:

  | `W̄` | Region | `Π̂` |
  |---|---|---|
  | −0.0189381 | reverse | 2.0935936940249826 |
  | 0 | unstable | 2.0885558787657703 (`= Π_c0`) |
  | 0.10289263341951767 (`W̄_ZS/2`) | unstable | 2.6328338181486552 |
  | 0.20578526683903534 (`W̄_ZS`) | ellipse | 3.1771117575315406 (`= Π_ZS`) |
  | 0.5299052773012501 (point B) | ellipse | 2.5 |
  | 0.5967582605106976 (`W̄_sw`) | ellipse | 1.2572055854785957 |
  | 0.6007074826689972 (`W̄_Ch`) | beyond choke | 1.0119128501721375 |
  | 0.6107074826689972 | beyond choke | 0.5840568457574957 |

  At `n = 0`: `W̄_Ch = 0.34318787393362166`, `Π_Ch = 0.25`, and `Π̂` = 1, 0.9719287119004678,
  0.8714163597462616, 0.6316832449033789 at `W̄` = 0, 0.1, 0.2, 0.3.
- **C6 Continuity.** At each region boundary of 4.2 for `n` ∈ {0.05, 0.3, 0.77, 1.0, 1.1}:
  left and right values agree to 10⁻¹² relative; one-sided difference quotients with step
  10⁻⁷ `W̄_max` agree to 10⁻⁴ relative of the larger (C¹). Forward mode: value continuous at
  `Π_ZS` and `Π_sw`; slope continuous at `Π_sw`; the test asserts that `|dW̄/dΠ|` grows without
  bound as `Π → Π_ZS⁻` (documented, not a defect).
- **C7 Monotonicity.** On a 200 × 200 grid in `(W̄, n)`, `n ∈ [0, 1]`: `Π̂` strictly decreasing
  in `W̄` for `W̄ > W̄_ZS`, strictly increasing on `(0, W̄_ZS)`, strictly decreasing for `W̄ < 0`
  (rising pressure with growing reverse flow); forward `W̄(Π)` non-increasing in `Π`; in the
  ellipse region `Π̂` non-decreasing in `n` at fixed `W̄` for the LiU parameters (holds on a
  200 × 200 grid in the design study).
- **C8 Low speed and similarity.** `P_c(ω = 0) = 0` and `Tq_c(ω = 0)` finite; torque from the
  divided form equals `P_c/ω` to 10⁻¹² relative for `ω ≥ 100 rad/s`. At fixed flow coefficient
  `W̄/n = 0.5 W̄_max`, `e/n²` tends to a constant as `n → 0`: its relative change between
  `n = 0.02` and `n = 0.01` is below 0.2 % (the `C_b2 n³` term gives about 0.13 %).
- **C9 Table exactness.** Table built from the LiU parametric model at 12 speed lines
  (`n = 0, 0.1, …, 1.1`) × 21 beta nodes (superellipse angle `β π/2`): evaluation at every
  node returns `W̄`, `Π`, `Δh̄` to 10⁻¹⁴ relative; backward and forward solves at node values
  return the node's `β` to 10⁻¹²; between nodes, `Π` agrees with the parametric model within
  0.5 % for `β ≤ 0.9` (design study: 0.36 %); the test reports the worst error in the last beta
  cell (design study: 27 %).
- **C10 Table continuity.** Across every cell boundary in `β` and in `N̄`, value continuous to
  10⁻¹² and slope continuous to 10⁻⁶ relative.
- **C11 Table monotonicity rejection.** A table with one `W̄` node swapped is rejected with
  `TurboError::NotMonotone`.

### Turbine

- **T1 LiU flow.** Form Q, `ρR = 1`, `π_lin = 0.99`: `W_t` equals the table above at D–C to
  10⁻¹² relative (inputs `ω`, `p3`, `T3 = T_em`, `p4 = 100320 Pa`).
- **T2 LiU efficiency and power, constant properties.** `η_t` equals `η_tm`, `P_t` equals
  `P_t η_m` and `T4` equals `T_t` to 10⁻¹² relative.
- **T3 Variable properties.** Form Q with LiU coefficients, `ρR = 1`, gas: dry standard air
  burning `Fuel::new(1.8, 0.0)`, `f3 = 0.4`; isentropic state from equal entropy. Expected
  within 10⁻⁶ relative (`η`, `P_t`) and 0.01 K:

  | Point | `Δh_is` (J/kg) | `BSR` | `η_t` | `P_t` (W) | `T4s` (K) | `T4` (K) |
  |---|---|---|---|---|---|---|
  | D | 40021.8867 | 0.92252200 | 0.83755248 | 6601.15370 | 451.59371 | 457.76740 |
  | A | 112743.546 | 0.73285558 | 0.81076956 | 28953.9315 | 565.46204 | 585.21930 |
  | B | 178689.626 | 0.72765344 | 0.72782535 | 59752.9337 | 551.08411 | 596.13977 |
  | C | 227077.121 | 0.77458452 | 0.63339177 | 91808.2781 | 495.67646 | 573.45024 |

  Turbine power differs from LiU's constant-property value by −0.8 % to +0.8 % and outlet
  temperature by 6 to 24 K; this is the size of the gas-property effect on the reference
  model (open risk R2).
- **T4 Form Z.** `g(0) = 0`, `g(1) = 1`, `g'(1) = 0`, `g(r0) = 0` to 10⁻¹⁴ for
  `r0` ∈ {1.55, 1.8, 2.0}; for `r0 = 1.8`: `A = 1.6875`, `B = −0.375`, `C = −0.3125`.
  Stall torque at `ω = 0` is positive and equals the limit of `P_t/ω` as `ω → 0` (relative
  difference below 10⁻⁶ at `ω = 10⁻³ rad/s`). Form Q at `ω = 0` with LiU parameters gives
  negative `η_t` (asserted, documents the limitation).
- **T5 Regularization.** `F` and `dF/dπ` continuous at `π_lin` (10⁻¹² and 10⁻⁶ relative);
  `W = 0` exactly at `p3 = p4`; `W(p3, p4) = −W(p4, p3)` with states swapped; `P_t = 0` for
  reverse flow; `W` strictly decreasing in `π_t` on `(0, 1]`.
- **T6 VGT.** `f_vgt(c_vgt2) = c_f2 + c_f1`; `f_vgt = c_f2` when `|ũ − c_vgt2| ≥ c_vgt1`; flow
  proportional to `f_vgt` at fixed pressures.

### Shaft and system

- **S1 Spin-down.** Only viscous friction, `Tq_t = Tq_c = 0`: `ω(t) = ω0 exp(−c_v t/J)`; RK4
  with `h = 10⁻⁴ s` over 1 s matches within 10⁻⁹ relative.
- **S2 Standstill.** Starting at `ω = 0` with zero turbine flow and positive compressor
  stall torque, `ω` stays exactly 0.
- **S3 Steady energy balance across compressor, turbine and shaft.** Rig: ambient boundary
  (100 kPa, 298 K, `f = 0`) → compressor (LiU, forward mode) → 5 L volume → orifice
  (`A = 10⁻³ m²`, `C_d = 0.8`) → ambient; hot boundary (250 kPa, 900 K, `f = 0.4`) → turbine
  (Form Q, LiU) → ambient boundary at 100 kPa; shaft with LiU `J`, `c_v = 2·10⁻⁶ N m s`.
  From `ω0 = 8000 rad/s`, RK4 `h = 10⁻⁴ s`, run until `|dω/dt| · J · ω < 10⁻⁹ · P_t`. Then
  `W_t (h3 − h4) = W_c (h2 − h1) + P_f` to 10⁻⁸ relative, with `h2` the volume enthalpy and
  `h4` from 6.4; compressor flow equals orifice flow to 10⁻⁹ relative; the volume's enthalpy
  satisfies `W_c (h2 − h1) = P_c` to 10⁻⁸ relative.
- **S4 Per-step conservation.** Two volumes joined by the compressor, adiabatic otherwise,
  backward mode, `Sdirk`: at every step the sum of the volumes' internal energies changes by
  exactly the integrated `P_c` (accumulated as an extra ODE state) to 10⁻¹² relative, and total
  mass is constant to 10⁻¹² (the stream and power terms of 4.7 cancel exactly whatever `s` is).
- **S5 Surge.** S3 rig in backward mode with `Sdirk`, duct of the 4.4 default (`d_c = D2`,
  `L_d = 1 m`); between steps at `t = 1 s` the orifice area changes from 10⁻³ to 10⁻⁵ m² while
  the turbine inlet boundary stays. Expected: `W_c < 0` during part of each deep-surge cycle
  (at least three cycles), regions `Reverse` and `Unstable` both visited at accepted states,
  all outputs finite, volume mass conservation as in S4. Reported (not asserted): cycle time and
  the surge property `Γ` measured from the pressure trace, for `Γ` ∈ {0.35, 0.5}. Measured at
  `h` = 0.1 ms against a 5 µs reference: 35.4 ms and `Γ` 0.403 (model 0.35), 45.0 ms and `Γ`
  0.535 (model 0.5). With the turbine inlet held fixed the shaft overspeeds to `n` ≈ 1.36 and
  deep surge ends near 1.45 s, so the rig is a test of the surge branch and the integrator, not
  of a realistic engine transient. The step that enters the steep reverse branch makes
  simplified Newton diverge at `h` = 0.5 ms; `Sdirk`'s step halving resolves it.
- **S6 Scaling.** All factors 1 reproduce the unscaled model bitwise. With factors from a
  target point, the scaled model reproduces `(W̄_target, Π_target, η_target)` at the mapped
  base point to 10⁻¹². `Π(Π_b)` and its slope are continuous at `Π_b = 1` and `Π > 0` for all
  `Π_b > 0`.
- **S7 Errors.** Non-positive or non-finite pressures, temperatures, area, inertia or
  reference values, `r0` outside `(1.5, 2]`, `n_valid` below 1, and a table without an
  `N̄ = 0` line return the matching `TurboError` variant; no input panics.

## 12. Rust interface

New modules in `crates/esim-plant`: `turbo/mod.rs` (shared types, errors),
`turbo/compressor.rs`, `turbo/compressor_table.rs`, `turbo/turbine.rs`, `turbo/shaft.rs`,
`turbo/scale.rs`. No allocation in evaluation; tables allocate at construction only. All
transcendentals through `libm` (`atan`, `pow`, `exp`, `log`); `f64::sqrt` is exact. Static
dispatch through enums, no trait objects.

```rust
use esim_thermo::{ThermoError, WorkingGas};
use crate::volume::{GasPoint, Stream, VolumeRate};

/// Reference state of a map's corrected quantities.
pub struct MapReference {
    /// Reference pressure (Pa).
    pub p_ref_pa: f64,
    /// Reference temperature (K).
    pub t_ref_k: f64,
    /// Specific gas constant of the map gas (J/(kg K)); `None` disables the gas correction.
    pub r_map_j_per_kg_k: Option<f64>,
}

/// How isentropic enthalpy differences are computed.
pub enum IsentropicModel {
    /// Equal entropy with the `esim-thermo` mixture at the stream's burned fraction.
    VariableProperties,
    /// Ideal gas with constant properties (reproduction of LiU Diesel 2).
    ConstantProperties { cp_j_per_kg_k: f64, gamma: f64 },
}

/// Where a compressor operating point lies.
pub enum CompressorRegion { Reverse, Unstable, Ellipse, BeyondChoke, SurgeLinear, AboveMapSpeed }

/// Compressor characteristic in corrected quantities (Sections 4 and 5).
pub enum CompressorMap {
    Ellipse(EllipseCompressor),
    Table(TableCompressor),
}

pub struct EllipseCompressor { /* speed-function coefficients, W̄_max, Π_max, Ω̄_max (rad/s),
                                   Γ, K0, Kt, x_sw, u_cap, work coefficients, ρ_ref, D2 */ }
impl EllipseCompressor {
    /// Validates coefficients and computes n_valid.
    pub fn new(params: &EllipseParams) -> Result<Self, TurboError>;
}

/// Corrected characteristic evaluated at one point.
pub struct CharPoint {
    /// Pressure build-up Π̂ (-) in backward mode, or the given Π in forward mode.
    pub pi: f64,
    /// Corrected flow W̄ (kg/s).
    pub w_corr_kg_per_s: f64,
    /// Slope ∂Π̂/∂W̄ (s/kg), for Jacobians.
    pub dpi_dw_s_per_kg: f64,
    /// Corrected Euler work e (J/kg) and e/Ω̄ (J s/(kg rad)).
    pub e_j_per_kg: f64,
    pub e_per_speed: f64,
    pub region: CompressorRegion,
}

impl CompressorMap {
    pub fn backward(&self, w_corr_kg_per_s: f64, n_corr_rad_per_s: f64) -> CharPoint;
    pub fn forward(&self, pi: f64, n_corr_rad_per_s: f64) -> CharPoint;
}

pub enum Causality {
    /// Flow from pressure ratio (quasi-static).
    Forward,
    /// Flow is a state; duct area (m^2) and length (m) of the Moore-Greitzer momentum balance.
    Backward { duct_area_m2: f64, duct_length_m: f64 },
}

pub struct Compressor {
    pub map: CompressorMap,
    pub reference: MapReference,
    pub scale: CompressorScale,
    pub causality: Causality,
    pub isentropic: IsentropicModel,
}

pub struct CompressorOutput {
    /// Stream from inlet side to outlet side; negative flow carries the outlet point's h, f.
    pub stream: Stream,
    /// Shaft power absorbed (W).
    pub power_w: f64,
    /// Share of `power_w` entering the outlet-side volume (-); the rest enters the inlet side.
    pub outlet_power_share: f64,
    /// Torque on the shaft (N m), positive braking.
    pub torque_n_m: f64,
    /// Rate of the compressor mass-flow state (kg/s^2); zero in forward mode.
    pub dmdot_dt_kg_per_s2: f64,
    /// Steady-flow outlet temperature (K) and isentropic efficiency (-), diagnostics.
    pub t_out_k: f64,
    pub eta_is: f64,
    pub point: CharPoint,
}

impl Compressor {
    /// `mdot_state_kg_per_s` is the flow state in backward mode and ignored in forward mode.
    pub fn evaluate(&self, gas: &WorkingGas, inlet: &GasPoint, outlet: &GasPoint,
                    omega_rad_per_s: f64, mdot_state_kg_per_s: f64)
                    -> Result<CompressorOutput, TurboError>;
}

impl CompressorOutput {
    /// Adds stream and shaft power to the rates of the two volumes (Section 4.7).
    pub fn apply(&self, inlet: &mut VolumeRate, outlet: &mut VolumeRate);
}

pub enum TurbineEfficiency {
    /// LiU Diesel 2 / Wahlström quadratic in BSR.
    Quadratic(QuadraticEfficiency),
    /// Cubic through zero (Section 6.3).
    ZeroEndCubic(CubicEfficiency),
}

pub enum TurbineMap { Nozzle(NozzleTurbine), Table(TableTurbine) }

pub struct Turbine {
    pub map: TurbineMap,
    pub efficiency: TurbineEfficiency,
    pub vgt: Option<VgtArea>,
    pub r_map_j_per_kg_k: Option<f64>,
    /// Blade tip radius (m).
    pub r_t_m: f64,
    pub scale: TurbineScale,
    pub isentropic: IsentropicModel,
}

pub struct TurbineOutput {
    pub stream: Stream,
    /// Shaft power delivered (W), zero for reverse flow.
    pub power_w: f64,
    /// Torque on the shaft (N m), positive driving.
    pub torque_n_m: f64,
    pub eta: f64,
    pub bsr: f64,
    pub t_out_k: f64,
}

impl Turbine {
    /// `u_vgt` is the VGT position after actuator dynamics (-), ignored without a VGT.
    pub fn evaluate(&self, gas: &WorkingGas, inlet: &GasPoint, outlet: &GasPoint,
                    omega_rad_per_s: f64, u_vgt: f64) -> Result<TurbineOutput, TurboError>;
}

impl TurbineOutput {
    pub fn apply(&self, inlet: &mut VolumeRate, outlet: &mut VolumeRate);
}

pub struct Shaft {
    /// Polar moment of inertia (kg m^2).
    pub inertia_kg_m2: f64,
    /// Viscous friction coefficient at reference oil viscosity (N m s).
    pub c_visc_n_m_s: f64,
}

impl Shaft {
    /// Shaft acceleration (rad/s^2) and friction power to the oil (W).
    pub fn rate(&self, omega_rad_per_s: f64, tq_turbine_n_m: f64, tq_compressor_n_m: f64,
                oil_viscosity_ratio: f64) -> ShaftRate;
}

pub enum TurboError {
    /// A parameter is outside its valid range; the name and the value.
    InvalidParameter { name: &'static str, value: f64 },
    /// A table is not strictly monotone in beta.
    NotMonotone { speed_line: usize },
    /// A table lacks the zero-speed line.
    MissingZeroSpeedLine,
    /// A gas state is non-physical (non-positive pressure or temperature, non-finite value).
    InvalidState { name: &'static str, value: f64 },
    /// Temperature inversion failed.
    Thermo(ThermoError),
}
```

`TurboError` implements `Display` and `std::error::Error`; every public item carries rustdoc
with units in parentheses. Parameter structs (`EllipseParams`, `NozzleTurbine`, …) are plain
data built by the parameter build from facts or calibration outputs, each value carrying its
provenance class.

Plant use per right-hand-side evaluation: compute the `GasPoint`s of the volumes, call
`Compressor::evaluate` and `Turbine::evaluate`, `apply` both outputs to the volume rates, add
the wastegate `restriction_stream`, call `Shaft::rate` with the two torques, and in backward
mode append `dmdot_dt_kg_per_s2` to the state derivative.

## 13. Parameter sets

| Set | Compressor | Turbine | Shaft | Provenance |
|---|---|---|---|---|
| `scania-dc13-liu-diesel2` | `EllipseParams` from `param.comp` (14 coefficients, `W̄_max`, `Π_max`, `Ω̄_max`, `Δh_max`, `C_loss`, `ρ_ref`, `D2`, `T_ref`, `p_ref`); `Γ`, `K0`, `Kt` CPgui defaults | Nozzle with `c00..c22`, Form Q with `c_η0..2`, `c_max0..1`, `c_BSR0..2`, `r_t`; constant-property `c_pe`, `γe` for reproduction | `J = 3.5·10⁻⁴ kg m²`, `c_v = 0` | fact (from the released parameter file [src:liu-diesel2-software-2018]); `Γ`, `K0`, `Kt` assumed |
| Deere, DT 466 | Scaled LiU set | Scaled LiU set; Form Z fitted to the scaled Form Q; DT 466 adds the Wahlström VGT factor | Scaled `J`; `c_v` scaled from the GT1749MV value | calibrated (scale factors from rated-point facts), assumed (S1–S5); the LiU values themselves stay in `data/reference/liu-diesel2/` (R8) |
| Series 60 | `EllipseParams` fitted to the GT4294 catalogue map | Nozzle law fitted to the catalogue turbine curve; Form Z with LiU's shape and the printed 74 % peak | Scaled `J` (S1) | fitted to the maker's map (fact); transfer factors D10, D16–D18, S3 ranged (literature) |

## 14. Open risks

- **R1 Scaling distance.** The Deere and the DT 466 are 0.35 and 0.6 times the Scania
  displacement, and their turbochargers are of other makes. Map shape (surge margin, choke flow
  ratio, efficiency island position) is carried over unchanged. No public map of either
  turbocharger has been found to check it. For the Deere the compressor efficiency factor 1.35
  is the visible symptom. The Series 60 no longer scales (Section 10.1); its risk is the
  transfer from the catalogue unit to the fitted one.
- **R2 Gas properties of the LiU turbine.** LiU's constant `c_pe = 1332 J/(kg K)` fitted the
  shaft balance; with `esim-thermo` properties turbine power changes by up to ±0.8 % and outlet
  temperature by up to 24 K at the reference points. The LiU steady states will not balance
  exactly with variable properties; `η_max` may need a refit (calibration), and turbine outlet
  temperature, which feeds aftertreatment, carries this uncertainty.
- **R3 Low-speed extrapolation.** The lowest measured speed line of the Scania compressor map
  and the turbine map's range are not published; idle and spin-up run on extrapolated
  functions. Turbine form Q cannot spin the shaft from rest; form Z's upper zero `r0` is a
  fitted shape parameter with no data below the measured BSR range.
- **R4 Stiffness of backward mode.** The compressor flow state relaxes in about 0.2 ms at
  normal operation and faster towards choke. Backward mode needs `Sdirk` and a convergence
  study; forward mode cannot show surge.
- **R5 Surge and reverse-flow parameters.** `Γ`, `K0`, `Kt`, duct area and length are
  assumed; the sign and size of compressor work in reverse flow is not validated by any source
  read.
- **R6 Heat transfer.** Diabatic map efficiencies are used as adiabatic; compressor outlet
  temperature at low speed and turbine efficiency at low speed are biased by an unknown amount
  (up to 20 % of compressor power reported in the literature).
- **R7 Bearing friction.** One viscous coefficient, scaled from a passenger-car turbocharger;
  thrust and oil-pressure effects missing. Matters for spin-down, cold start and the bearing
  wear degradation path.
- **R8 Licence of parameter values (closed).** The LiU parameter values come from an LGPL
  package [src:liu-diesel2-software-2018]. Decision (M3): the LiU coefficients the engines use
  are kept out of every engine's parameter set, in `data/reference/liu-diesel2/`, a file that
  carries the attribution and the LGPL-3.0-or-later notice of the source package. An engine's
  parameter set names it under `meta.references`, and the loader merges it as an overlay that
  may only add leaves. The scaled values derived from it (scale factors, Form Z's `r0`) are
  the project's own results and live in the engine's files.
- **R9 VGT parameters.** Wahlström's VGT coefficients are in the LiU Diesel (EGR/VGT) package,
  which was not opened for this design; the DT 466 VGT has no published characteristic.
- **R10 Added state.** Backward mode adds a compressor flow state per compressor; the
  architecture's state list now names it.
