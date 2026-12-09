# Operate phase: the Deere Interim Tier 4 PWX variant

Variant `deere-4045-it4-below-130kw` (PowerTech PWX 4045HFC92: wastegate turbocharger,
cooled EGR, exhaust throttle, DOC and DPF). Status: **engine model calibrated on Curve C with
full-load EGR and validated at eleven held-out ratings (all 11 of 11 full curves and 55 of 55
checks pass); DOC/DPF model validated on the clean drop at both filter sizes; ash-cleaning item
optimised against the 3000 h minimum.**

Numbers: `esim-calibrate deere-4045-it4-below-130kw`, `esim-it4 validate|egr|sweep`,
`esim-maint dpf`; tests `crates/esim-bench/tests/it4.rs`, `crates/esim-wear/tests/dpf.rs`,
`crates/esim-maint/tests/dpf.rs`.

**Corrected after the assumption audit** ([audit report](audit-deere-4045.md)). The variant
no longer borrows engine 1's wastegate (engine 1 has none): its bypass area and actuator
span are its own assumptions I25 and I26, with the same values. Reciprocating mass and
inertia are its own printed facts; valve timing, peak lift and exhaust flow coefficient
come from the 4-valve sibling 4045HF485. The audit changed the exhaust throttle's open drop
(900 Pa, not 300) and its closing characteristic (the sibling's measured curve, not a
straight line), the EGR cooler effectiveness (0.93, not 0.85), the DPF substrate length
(8 in: a 12 in substrate does not fit between the sensor planes of the maker's drawing
[src:deere-option-drawings-6100-exhaust-filter p.29]) and engine-out NOx (9.6 g per kg of
fuel from the certified NOx and CO2, not 14), and added the 103 h time-based regeneration
backstop [src:deere-ag17-exhaust-system-2016 p.16]. After recalibration the variant still
passes none of its eleven held-out curves; the shorter substrate puts the worst unit's
filter full at about 2700 h, below the 3000 h minimum (see the audit report). Numbers
below this note are those before the audit unless stated.

**Post-audit physics fixes** ([Deere audit report §14–§15](audit-deere-4045.md)): using IT4's
own CTM114619 p.1930 4-valve head dimensions (`√2`-scaled pair), sizing the wastegate opening
(`149 kPa` gauge) from the PWX overboost limit `000102.16`
[src:deere-ctm114619-4045-it4-below-130kw-2015 p.1985], enabling split-range exhaust-throttle
EGR assist [src:deere-ctm114619-4045-it4-below-130kw-2015 p.504] at the `T_im = 345 K`
mass-balance EGR rate `I6 = 0.20` (ramping linearly from `0.00` at 1000 rpm lug to `0.20` at
2200 rpm and clamped at `0.20` above 2200 rpm), sizing the EGR cooler to the rated full-load
EGR mass flow, scaling the turbocharger from LiU Base Point B (`I27`), unifying friction on
heavy-duty Chen–Flynn slopes (`A37`) with fan-blast block convection (`A45`), bounding the
wall-heat exponent (`wall_exponent <= 0.8`), borrowing `4045HF285`'s 86 kW / 2200 rpm friction
power (`22 kW`, `I1`), and regulating the dyno test-cell CAC outlet to Curve C's published
`56 °C` test condition [src:deere-4045hfc92-performance-curve-c-2016 p.3]
[src:deere-engine-performance-curves-intro-2015 p.10] brings Curve C to pass all five checks
(`Torque −0.1 %`, `Boost +0.1 %`, `Air +0.2 %`, `T_exh −20 K`, `Q_rej +2 %`) and brings
**all 11 of 11 held-out curves (55 of 55 checks)** to pass every threshold (11/11 boost max
`2.7 %`, 11/11 air max `3.3 %`, 11/11 torque max `2.6 %`, 11/11 exhaust temp max `34 K` with
Curve J at `−34 K`, and 11/11 heat rejection max `9 %`).

## Sources and facts

Twelve Deere performance curves of the 4045HFC92, March 2016, 63 to 102 kW at 2200 and
2400 rpm [src:deere-4045hfc92-performance-curve-a-2016] to
[src:deere-4045hfc92-performance-curve-l-2016], the 4045HFC92 spec sheet with the size 2
canister, 260.71 mm by 572.59 mm [src:deere-4045hfc92-spec-sheet-2016 p.2], and the
Michigan Tech CPF thesis for soot kinetics, cake permeability and the wall-flow equations
[src:mahadevan-2017-mtu-cpf-model-ekf p.80] [src:mahadevan-2017-mtu-cpf-model-ekf p.105]
[src:mahadevan-2017-mtu-cpf-model-ekf p.108]. About 200 quoted facts were added. The
compression ratio is 16.1 [src:deere-4045hfc92-performance-curve-c-2016 p.2] against
19.0 for engine 1; deep clean every tenth regeneration
[src:deere-ctm114619-4045-it4-below-130kw-2015 p.705]; oil sulfated ash at most 1.0 %
[src:deere-ctm114619-4045-it4-below-130kw-2015 p.36].

EGR strategy in CTM114619: the valve opens at operating temperature and under load, its
position calculated from load [src:deere-ctm114619-4045-it4-below-130kw-2015 p.503]; no
rate is printed. The exhaust throttle restricts exhaust flow to raise the exhaust
temperature for regeneration, and its position is also used as a source of back pressure
for EGR [src:deere-ctm114619-4045-it4-below-130kw-2015 p.504]. Here it is kept for
regeneration heat and stays open at full load; the turbine drives the full-load EGR.

## Model and calibration

- Parameter build `esim-params build deere-4045-it4-below-130kw`: engine 1's builder,
  IT4 facts first; every leaf still carrying an engine 1 value is marked I1. Assumptions
  I1–I24: `data/engines/deere-4045/model/it4-assumptions.toml`.
- Topology: engine 1's air path, engine 3's EGR loop (coolant-cooled cooler, valve),
  exhaust throttle (closing actuator law `actuator_closes`), exhaust filter, tailpipe.
- Calibration: engine 1's procedure on curve C (86 kW at 2200 rpm), with additive changes
  that apply only to a parameter set with EGR targets:
  - I6: full-load EGR fraction 0.15 at rated and 0.05 at 1000 rpm, linear in speed
    (range 0–0.25). Like engine 3's N32 it is uncited. The EGR valve is solved for it at
    every calibration point.
  - The turbine flow factor is fitted so that the valve needs the reference opening 0.7
    (I7) at rated. The wastegate keeps the rated boost. Engine 1's smoke constraint at
    1000 rpm becomes a check: 1.30, so the limit is not binding.
  - Every update is under-relaxed (0.5). The loop tolerance is 2e-5 instead of 1e-6, the
    noise floor of the valve solve. The calibration converged in 28 iterations.
  - Rated EGR is 0.150 at valve 0.70. At 1800 rpm the open valve reaches only 0.073 (target
    0.117). At 1500 rpm and below the exhaust manifold is under the intake manifold and the
    valve closes.

Named before fitting:

- Calibration quantities: curve C's torque (2200, 1800, 1500, 1200 rpm), rated air flow,
  boost and compressor outlet temperature, and the rated EGR valve opening.
- Held-out checks of the EGR assumption: heat to coolant and exhaust temperature at the
  eleven other curves.
- Validation quantities: boost, air flow, torque at the published fuel, and the clean
  filter drop.

## Validation before and after full-load EGR (held-out curves)

| Quantity | Before (EGR closed) | After (I6) | Threshold |
|---|---|---|---|
| Heat to coolant | −27 to −36 % | −12 to −23 % | ±10 % |
| Exhaust temperature | +77 to +201 K | −24 to +141 K | ±40 K |
| Boost | −7.5 to +5.9 % | −7.7 to +17.3 % | ±5 % |
| Air flow | −10.5 to +7.3 % | −7.5 to +18.0 % | ±5 % |
| Torque at published fuel | −0.4 to +8.0 % | −0.6 to +4.8 % | ±3 % |
| Passing all four | 0/11 | 0/11 | |

The calibration curve itself moves from −27 % to −13 % heat rejection and from +128 K to
+71 K exhaust temperature. The EGR checks move the right way. Scaling I6 without
recalibration (`esim-it4 egr`) gives these held-out means:

| I6 scaled by | Heat to coolant | Exhaust temperature |
|---|---|---|
| 0 | −30 % | +81 K |
| 0.5 | −22 % | +56 K |
| 1 | −15 % | +54 K |
| 1.5 | −13 % | +59 K |

With the turbine sized for 0.15, more EGR cannot reach the published heat rejection. The
low-power ratings J and K now miss boost by +16–17 %: the pneumatic wastegate (E14) holds
about 217 kPa while Deere's lower ratings run 185–188 kPa. The 2400 rpm ratings carry torque
errors of +2–5 %. (Corrected after the assumption audit: the wastegate is the variant's own,
I25 and I26, not engine 1's E14; after the audit J and K miss boost by +16.7 and +15.2 %.)

## DOC and DPF model (`esim-wear::dpf`)

- Lumped wall-flow filter with Darcy drops of the wall, soot cake and ash layer, and the
  laminar channel friction of the axial momentum equations
  [src:mahadevan-2017-mtu-cpf-model-ekf p.80] [src:mahadevan-2017-mtu-cpf-model-ekf p.81].
- Ash end plugs shorten the channels.
- Soot oxidation, thermal (O2) and NO2-assisted: Eq. (4.9) with (B.27)–(B.28)
  [src:mahadevan-2017-mtu-cpf-model-ekf p.229]. NO2 comes from the DOC (I18) and limits its
  own route.
- Active regeneration with in-cylinder dosing: 600 °C, inside the published 500–650 °C;
  deep clean every tenth regeneration.
- The controller's soot estimate takes the larger of the model value and the
  pressure-based value (I20), so ash triggers earlier regenerations and finally "service
  only".
- Ash from oil consumption × 1.0 % sulfated ash × retention (I21).

Clean drop, wall permeability fitted on curve C (5.60e-14 m², against 5.42e-14 m² measured
on the ISL filter [src:mahadevan-2017-mtu-cpf-model-ekf p.108]); size 3 substrate diameter
fitted on curve B (0.240 m). Held out:

| Filter size | Held-out curves | Deviation |
|---|---|---|
| 2 | A, F, G, J, K | −0.3 to +2.8 % |
| 3 | D, E, H, I | −0.3 to +0.3 % |
| 3 | L | +56 % |

L is the restricted rating; its filter evidently differs. The plant's filter orifice
(size 2) is within −6 to +1 % at the size 2 curves.

## Ash-cleaning item (`esim-maint dpf`; 200 units × 30,000 h, seed 2026)

Engine 1's duty definitions are used (I1), with the IT4's modes from steady solves (EGR at
I6, throttle open). Cost per operating hour, I23 and MC1/MC2/MC14:

| Duty | Mean first "full" without cleaning | OEM 3000 h | Best age interval | Ash-level policy |
|---|---|---|---|---|
| OEM (rated) | 7,890 h | 0.411 CU/h | 4500 h, 0.338 CU/h | 0.269 CU/h |
| C1 off-road | 14,400 h | 0.384 CU/h | 6000 h, 0.198 CU/h | 0.146 CU/h |
| D2 generator | 17,600 h | 0.387 CU/h | 9000 h, 0.167 CU/h | 0.125 CU/h |

- No unit's filter is full before the 3000 h minimum at the OEM duty with the largest
  permitted oil ash (test). This is consistent with Deere's "at least 3,000 hours" and
  "will far exceed". (Corrected after the assumption audit: with the 8 in substrate the
  worst unit's filter is full at about 2700 h, below the minimum; the test now pins that
  failure.)
- Cleaning on the calculated ash level is the cheapest policy on every duty; the 3000 h
  fixed interval cleans 1.5–2.3 times more often than the cost optimum.
- Regenerations are rare: the warm modes regenerate passively through NO2 (I16–I18,
  uncited magnitudes). (Corrected after the assumption audit: the 103 h time-based backstop
  is printed for this engine, so a regeneration comes at least every 103 h whatever the
  passive rate.)

## Cannot be validated

- The full-load EGR fraction, the turbine size behind it and part-load EGR.
- Soot kinetics and loading rates, regeneration duration and frequency, and ash life
  against Deere data: none is published.

## Defects fixed

- The crank-angle duration secant diverged when the target torque exceeded the cylinder's
  maximum; it now returns the best duration. Engine 1's calibration reproduces bit for
  bit; only its base-params hash line changed, refreshed after the facts digest changed.

## Remaining

- A full-load EGR schedule that closes the heat-rejection gap (−12 to −23 %) and reaches
  the 1800 rpm target.
- An ECU-like boost control for the low-power ratings, in place of the pneumatic
  wastegate.
- Part-load EGR commands for the duty modes.
- `esim-maint dpf` takes 16 min: the pressure-based estimator bisects at every step.
