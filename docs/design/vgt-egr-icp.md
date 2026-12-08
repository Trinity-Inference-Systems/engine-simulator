# VGT, cooled EGR and injection control pressure

Design of the components the Navistar DT 466 EPA04 adds to the mean-value plant and the
controller: variable-geometry turbine (VGT) position, the cooled high-pressure EGR loop,
the oxidation catalyst restriction, and the hydraulic injection control pressure (ICP)
system. Engine data and assumptions: `docs/engines/navistar-dt466-epa04.md`,
`data/engines/navistar-dt466/model/assumptions.toml` (ids `N1` to `N44`; each entry
carries its label and search record since the audit of the assumptions,
`docs/reports/audit-navistar-dt466.md`).

## 1. Topology

Volumes: compressor inlet `ci`, compressor outlet `co`, intake manifold `im`, exhaust
manifold `em` (with a wall), turbine outlet `to`, catalyst outlet `dco`. Edges: air filter
`amb → ci`, compressor `ci → co`, charge-air cooler `co → im` (cooling air), cylinders
`im → em`, EGR `em → im` (valve with actuator `egr_valve`, cooler `egr_hx` on coolant),
VGT `em → to` (actuator `vgt`), catalyst `to → dco`, exhaust `dco → amb`. Actuators are
first-order states (`[[actuator]]`, plant assembly section 2) declared in command order:
`vgt`, then `egr_valve`.

## 2. Variable-geometry turbine

### 2.1 Flow

The turbine flow is the nozzle law of turbomachinery design 6.1 times Wahlström's
effective-area function of the vane position `x` (1 open, 0 closed)
[src:wahlstrom-eriksson-2011-vgt-egr-mvem]:

```text
f_vgt(x) = c_f2 + c_f1 sqrt(max(0, 1 − ((x − c_vgt2)/c_vgt1)^2))
```

The coefficients come from the LiU package [src:liu-tcdi-egr-vgt-software-2011]: its
signal runs 20 to 100 % (N10), so `c_vgt1` and `c_vgt2` are rescaled to `x ∈ [0, 1]`.
LiU's offset `c_f2` is negative; `VgtArea` accepts a negative offset only when `f_vgt`
stays positive at both ends of the travel. The LGPL values stay in
`data/reference/liu-tcdi-egr-vgt/liu-tcdi-egr-vgt.params.toml`; the variant parameter
sets refer to them.

### 2.2 Efficiency

The turbine efficiency of turbomachinery design 6.3 is multiplied by a vane factor

```text
η_vgt(x) = 1 − k (1 − x)^2,   0 ≤ k < 1
```

lowest with the vanes closed. `k` is the leaf `vgt_eta_loss` of the turbine group,
calibrated in `[0, N34]` (section 6).
Without a VGT the factor is absent, so fixed-geometry engines are unchanged bit for bit.

### 2.3 Scaling

The LiU compressor and turbine maps are scaled to the DT 466 as in turbomachinery design
10. The compressor flow factor puts the base rating's rated point at `1/k_m` of the LiU
base point's corrected flow (`k_m = 1.25`, N33), so the rated and peak-torque points lie
on either side of the scaled map's efficiency peak. The turbine flow factor puts the base
rating's rated vane position at N30.

## 3. EGR loop

The EGR valve is a restriction from `em` to `im` whose area is the actuator position times
the full area (linear law through zero), with the effective area derived from the LiU
valve area times the displacement ratio and the factor N9, sized so that the valve keeps
authority over the range of N32 at the calibration points. The cooler is a counterflow
exchanger on the coolant circuit: the gas runs from the rear of the cooler to the front,
the coolant from the front to the rear
[src:navistar-eges-265-2-dt466-dt570-ht570-service-manual p.98]
[src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.45]. Its core is 11.5 in
long on the ratings up to 225 bhp and 17.0 in from 245 bhp
[src:navistar-eges-265-2-dt466-dt570-ht570-service-manual p.99]. The design effectiveness
A17 belongs to the 11.5 in core at the rated EGR flow of the variant's base rating; the
17.0 in core has 17.0/11.5 times its number of transfer units at the same flows (same core
section assumed), and the counterflow formula gives its effectiveness. The coolant flow is
A10. While the coolant temperature is held (steady points) its cold side is held too. The EGR mass fraction is `W_egr / (W_egr + W_air)`.
EGR flows forward only while `p_em > p_im`; the plant allows reverse flow (a restriction is
symmetric) and the bench reports it.

With the vanes holding a back pressure, the steady EGR fraction is not monotonic in the
valve opening: recirculated gas raises the exhaust temperature, the vanes open to hold the
back pressure, the boost rises toward it, and past a fold no steady state holds the back
pressure; beyond it the open valve also has a branch of reversed flow. The fraction solve
(`dt466::point::solve_egr_fraction`) therefore brackets the opening on the branch where the
fraction rises with it, treats reversed flow and failed solves as too far open, and the
calibration reaches the full-load fraction by continuation from the closed valve in steps
of at most 0.05.

## 4. Injection control pressure

Lube oil is the hydraulic medium: a gear-driven pump fills the oil rail, the injection
pressure regulator (IPR) spills to the sump, a relief valve caps the pressure, and each
injection draws the intensifier's oil volume, `r` times the fuel volume it injects. One
state, the rail gauge pressure `p` (parameters in the `icp` group):

```text
dp/dt  = β / V · (Q_pump − Q_ipr − Q_relief − Q_inj)
Q_pump = D · n_pump · max(0, 1 − p / p_0)
Q_ipr  = C_d · A_ipr (1 − u) · F(p),   F(p) = sqrt(2/ρ) · p / sqrt(p + p_lin)
Q_rel  = C_d · A_rel · clamp((p − p_rel)/Δp_rel, 0, 1) · F(p)
Q_inj  = r · ṁ_f / ρ_f
P_drive = D · n_pump · p / η_m
```

`u` is the IPR duty. `IcpParams::step` integrates with backward Euler (the residual is
monotonic in `p`, one bracketed safeguarded-Newton root, no allocation); it damps the
rail's stiff mode at any tick length. `steady_duty` gives the duty that holds a pressure
at a steady point, and the drive power is charged to the crank as an accessory load. The
injector driver computes each pulse width from the measured ICP, so the delivered fuel
scales with `sqrt(p_true / p_meas)`; no fuel is injected while the true pressure times `r`
is below the nozzle opening pressure, and the ECM inhibits injection while measured ICP is
below the printed cranking minimum of 5 MPa
[src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.601] (the value is a fact;
reading it as the enabling threshold is the model's).

## 5. Controller

`esim_ecu::egr_vgt::AirPathControl` holds three full-load target lines in fuel at the two
map speeds (peak torque, rated), linear in speed between and held outside. Each line is
evaluated inside the fuel range of the calibration ratings it was fitted on and held at
its end values outside that range (N17): the published fuels of two calibration ratings
can lie less than 1 mg apart, and a line through such points cannot be extrapolated.

- EBP target (gauge): least squares over the calibration ratings' published EBP (N17);
- ICP target: same over published ICP, blended to the no-load line through the published
  low and high idle values by the load fraction raised to `part_load_exponent` (N16);
- EGR valve position: per speed, the least-squares line in fuel of the calibration
  positions that give the full-load EGR fraction (N32).

Loops: VGT position `x = 1 − e/B − I` on the back-pressure error, IPR duty `d = e/B + I`
on the ICP error, both proportional-integral with conditional integration at the
actuator limits. The EGR valve follows its target open loop.

The EGR drive module closes the position loop on the valve and detects an EGR actuator
fault itself; the ECM sets DTC 365 when the module reports one
[src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.419]. In the model the
module (`esim_navistar::can2`) flags a valve that stays further than a travel fraction
from the position it drives to for a time (N41: 0.1 and 5 s, neither printed) and sends
the flag with the valve position on CAN 2.

## 6. Calibration structure

Named before fitting (see `crates/esim-bench/src/dt466/calibrate.rs`). The table was
changed after the audit of the assumptions, which found the published fuel rates: until
then the fuel was solved from the published torque, and torque was no check.

| Quantity | Class | Fitted to |
|---|---|---|
| fuel per point | input | published fuel rate of the certification table, every rating [src:epa-hd-highway-engine-certification-archive-1996-2011 p.1] |
| burn-duration scale (N25), one per variant | calibrated | torque at the published fuel of the calibration ratings: mean relative error zero, inside the range of N25 |
| VGT position per point | calibrated | EBP target line |
| IPR duty per point | calibrated | ICP target line |
| EGR valve per calibration point | calibrated | the full-load EGR fraction N32 (with the vane for the EBP) |
| `comp.s_eta`, `turb.vgt_eta_loss` | calibrated | mean published boost of the calibration ratings at rated and at peak torque (damped chord step per iteration) |
| EGR valve lines | calibrated | least squares in fuel of the calibration positions, per speed |
| `turb.s_w_t` | derived | base rating's rated vane position at N30 |
| torque of held-out ratings at the published fuel, both points | held out | published torque, threshold ±3 %; brake specific fuel consumption ±4 % |
| boost of held-out ratings, both points | held out | published boost, threshold ±5 % |
| EBP, ICP of held-out ratings | held out | maps fitted on calibration ratings |

## 7. Transient bench

`esim_bench::dt466::bench` runs the engine on the shared bench (plant assembly section 8)
with the governor and `AirPathControl` in the loop on ideal measurements. After the plant
step of tick `k` the governor gives the fuel command from crank speed, boost and intake
temperature, and the air-path controller the vane and valve commands and the IPR duty from
crank speed, that command, the full-load fuel and the measured back pressure and ICP.
Before the step of tick `k + 1` the actuators take the commands, the EGR cooler its coolant
flow, the rail takes one backward-Euler step with the IPR duty and the injectors' oil draw,
its drive power is charged to the crank, and the injectors deliver the command at the rail
pressure (section 4). Duty cycles: governor load steps at rated speed on the torque
dynamometer, and full pedal with the speed dynamometer ramping from rated speed to the
peak-torque speed.
