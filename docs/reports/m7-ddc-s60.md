# M7: Engine 2, the Detroit Diesel Series 60 12.7 L DDEC IV

Engine 2 is the 12.7 L, six-cylinder Series 60 with electronic unit injectors, a wastegated
turbocharger (Detroit Diesel 23522188: Garrett GT4294JNS or GTA4294, or BorgWarner K31; the
first version of this report said Garrett TMF, corrected after the assumption audit) and an
air-to-air charge air cooler, DDEC IV controller (registry
variant `ddc-s60-12.7-ddec4`, reference rating the M915A3's 430 hp at 2100 rpm and
1,450 lb-ft at 1200 rpm) [src:army-tm-9-2320-302-34-m915a3 p.40]. This report builds it with
engine 1's machinery, calibrates it on points named before fitting, compares every published
rating point with the thresholds of [validation](../validation.md), and adds the controller
parts new to the project: unit injectors, DDEC IV diagnostics with flash codes and PID 194,
and the J1587 link ([DDEC IV design](../design/ddec-iv-eui-j1587.md)).

**Corrected after the assumption audit.** The audit ([report](audit-ddc-s60.md)) replaced the
scaled turbocharger map by the maker's map of the same rotating assembly, labelled every
assumption and moved five to facts. Statements below that the audit showed to be wrong are
corrected in place and marked; the numbers are those of the audited model. The main change of
result: every held-out point still passes, but the fitted efficiency factor `η_cal` is now above
its bound 1 (1.01-1.05), and the verdict below says so.

Numbers below are printed by `cargo run --release -p esim-bench --bin esim-report -- ratings`
and checked by `crates/esim-bench/tests/m7_ddc_s60.rs`. Parameter-set hash with the
calibration overlay: printed in the first line of `esim-report ratings` (it changes with every
parameter build).

## Setup

- Parameters: `uv run esim-params build ddc-s60-12.7-ddec4` (`tools/params`,
  `esim_params.engines.ddc_s60`) writes the parameter set from the facts and the labelled
  assumptions in `data/engines/ddc-s60/model/assumptions.toml` (engine 1's generic K, A, C, S,
  E ids, Series 60 ids D1–D15 and controller ids DQ1–DQ16). US customary units convert in
  `esim_params.units`, tested in `tools/params/tests/test_units.py`.
- Topology `ddc-s60-12.7-ddec4.plant.toml`: engine 1's (wastegate sensing compressor outlet,
  E14), six cylinders.
- New facts: engine mass 2850 lb, exhaust manifold 60 lb, cylinder head 421 lb
  [src:army-tm-9-2320-302-34-m915a3 p.108] [src:army-tm-9-2320-302-34-m915a3 p.127]
  [src:army-tm-9-2320-302-34-m915a3 p.142]; flash-code timing and lamp rules
  [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.289]
  [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.201]
  [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.204].
- Sibling data (14.0 L generator set 6063HV35, labelled, scaling only) enters the rated
  design point alone: its volumetric efficiency sets the design air flow (D9) and its fraction
  of fuel energy to coolant the radiator sizing (D11). A test confines sibling facts to those
  two leaves. (Corrected after the assumption audit: the sibling's compressor efficiency no
  longer sets the design compressor outlet temperature; the maker's map of the fitted
  compressor wheel does, D10.)
- Turbocharger (since the assumption audit): the maker's catalogue map of the Garrett GT4294
  731376-1 [src:garrett-gt4294-731376-1-catalog-sheet-2005 p.1], fitted with the simulator's
  compressor and turbine models at the map's own reference conditions, with ranged transfer
  factors (D10, D16-D18, S3); method and fit error in the [audit report](audit-ddc-s60.md),
  Section 4.
- Wastegate: a fact, not a fit. The Garrett 12.7 L actuator is calibrated to 1.016 mm travel
  at 210.29–217.19 kPa [src:ddc-6se483-series-60-service-manual-2004 p.1400]; the centre is
  the opening pressure (D8). With the maker's map the wastegate stays shut at full load and the
  boost is below that setting (corrected after the assumption audit; it was the rated design
  boost and a calibration target). Friction (D6): no Series 60
  motoring or friction power is published, and no data constrains the Chen-Flynn slopes, which
  stay engine 1's Torino values (A37). The constant `a0` is −75 kPa, which puts fired friction
  at the reference rated point at 7.6 % of brake plus friction power (7.1 % before the
  assumption audit), the lower end of the
  7–15 % band of large truck diesels [src:krishnan-2014-chalmers-friction-strip-test]. The
  first version took engine 1's calibrated −107.3 kPa, which gave 5.0 % here, below the band.
  The band's middle is out of reach: with the published BSFC the efficiency factor would pass
  its bound 1.

## Calibration and hold-out (named before fitting)

The CARB summary gives fuel at peak power and peak torque for 28 rating codes
[src:carb-eo-a-290-82-ddc-series-60-12-7l-2000 p.3] [src:carb-eo-a-290-82-ddc-series-60-12-7l-2000 p.4].
Roles (`ratings` group, fixed by the build):

- Calibration: the reference rating's two points (code 1167, 2100 and 1200 rpm) and code
  1164 at 1800 rpm: three speeds for the efficiency factor's quadratic. Rows of other codes
  that are the same point (same speed, torque and fuel) are marked calibration too.
- Held out: every other standard-power point (codes 1164–1191), 25 rows.
- Reported only, premium codes 1152–1161: a sibling variant `ddc-s60-12.7-ddec4-premium`.
  This split was made after the first validation showed the premium 500 hp point outside its
  threshold, on the service manual's rule that premium engines have forged-steel domes and
  closed-end rods and standard engines cast-iron pistons with open-end rods
  [src:ddc-6se483-series-60-service-manual-2004 p.380], and on the reading that the M915A3
  engine has the cast-iron piston. Corrected after the assumption audit: the M915A3 engine has
  the floating-pin piston with closed-end rods [src:army-tm-9-2320-302-34-m915a3 p.376], so the
  piston and rod basis of the split does not hold. This report also said that no source gives
  other injectors or turbochargers for the premium codes; the EPA certification data do
  (injector 5236952 and six turbochargers outside the standard-power list)
  [src:epa-hd-highway-certification-archive-ddc-series-60-12-7l-1998-2003 p.1], and the codes
  stay reported on that basis. Against the standard variant the 500 hp point is now +2.82 %,
  inside the threshold.
- Reported only: the four low-power codes 1132–1136. The data alone shows they are another
  injection calibration: at 2100 rpm they publish 7–11 % less power than the standard codes
  for the same fuel (BSFC 223–233 against 206–208 g/kWh), so no single engine calibration can
  meet both groups.

Fitted (`esim-calibrate ddc-s60-12.7-ddec4`, 14 iterations to 5.7e-7): `η_cal` c_0, c_n1,
c_n2 on the three torques; the intake discharge coefficient on the design air flow; the
mixing-controlled burn duration (crank-angle level). Before the assumption audit `s_η` was
fitted on the sibling-based design compressor outlet temperature and the turbine flow factor
`s_W,t` on the design boost; with the maker's map both are ranged assumptions (D10, D18) and
boost and compressor outlet temperature are predictions. Generated from the
crank-angle level as for engine 1: volumetric efficiency, pumping, peak pressure, wall heat.

Changes to the calibration made after first attempts, on calibration points only:

- (Before the assumption audit.) The turbine is fitted to the rated design boost, not to the smoke constraint (E16). With the
  wastegate opening fixed by the fact, the 1200 rpm point sits well inside the smoke limit
  (smoke-limited fuel 1.33 times the published fuel), so the constraint is an inequality; fitting
  it as an equality drove the turbine large and the loop apart.
- The rated design boost is the actuator setting (D9 share 0); half the actuator span gave a
  design point the crank-angle level could not reach at 1800 rpm.
- The loop takes the update with an optional under-relaxation (`Profile::relax`, 1 for both
  engines now). Engine 1's calibration is unchanged (its overlay test passes).

## Validation

Every held-out point passes (numbers of the audited model; before the audit: torque −1.17 to
+1.58 %, BSFC −1.55 to +1.18 %, premium 500 hp point +3.66 %).

| Group | Role | Rows | Torque (±3 %) | BSFC (±4 %) | Result |
|---|---|---|---|---|---|
| Standard power (variant hardware) | held out | 25 | −0.85 to +1.90 % | −1.87 to +0.86 % | all pass |
| Calibration (11 rows, 3 distinct points) | calibration | 11 | within 1e-4 | within 1e-4 | consistency |
| Premium sibling | reported | 12 | +0.92 to +2.82 % | −2.74 to −0.91 % | all inside |
| Low power | reported | 8 | over +4 % | below −4 % | other calibration |

Plant state at the calibration points (gross, fan off the crank):

| Point | rpm | p_im kPa | p_em kPa | x_wg | AFR | φ | η_cal | η_vol | T_to K | P_fric/(P_b+P_fric) | q_smoke/q |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 1167 peak power | 2100 | 261.8 | 295.0 | 0.00 | 29.3 | 0.49 | 1.013 | 0.82 | 718 | 0.076 | 1.64 |
| 1164 peak power | 1800 | 246.3 | 255.1 | 0.00 | 27.4 | 0.53 | 1.035 | 0.87 | 716 | 0.059 | 1.53 |
| 1167 peak torque | 1200 | 171.5 | 155.4 | 0.00 | 18.1 | 0.80 | 1.049 | 0.93 | 874 | 0.032 | 1.00 |

The published BSFC (190–207 g/kWh, 44.5 % brake efficiency at peak torque) puts `η_cal` at
1.01–1.05, above its bound 1. Before the assumption audit it was 0.97–0.99, inside the bound; the
audit's turbocharger map (lower boost, exhaust above intake manifold pressure) exposed it
([audit report](audit-ddc-s60.md), Section 6).

Duty cycles (test): governor load steps at 1800 rpm and a full-pedal speed ramp
2100 → 1200 rpm run without an invariant violation.

## Sensitivity

One assumption at a time, recalibrated and validated (`esim-report ratings-sensitivity`). Since
the assumption audit the study runs both ends of every range the audit set or changed on a
quantity that enters the rating points, and the transfer ranges of the turbocharger map; the
full table is in the [audit report](audit-ddc-s60.md), Section 8. No variation that calibrates
makes a held-out row fail (worst held-out torque +1.73 to +2.27 %); every one leaves `η_cal`
above 1 (1.024 to 1.094). Before the audit the study had seven rows and `η_cal` passed 1 only at
`a0` −60 kPa (1.003); the corrected statement is that friction above about 7.5 % needed `η_cal`
above 1 then, and that with the maker's turbocharger map no friction in the D6 range brings it
below 1.

## Controller I/O, J1587 and faults

Results of `crates/esim-run/tests/s60.rs` (moved from `esim-ddec` with the composed runs, see
[ops: engine 2 I/O](ops-s60-io.md)) and `crates/esim-j1587/tests/j1587.rs`:

- An open coolant sensor sets PID 110 FMI 3 (flash 14) after 2 s; a slow injector (response
  2.8 ms) sets SID 3 FMI 0 (flash 61). PID 194 carries both with counts once a second
  (`80 C2 06 6E A3 01 03 B0 01 F2`), the healed injector code once more as inactive; a PID 195
  clear request is answered by PID 196 and removes the count.
- With the Diagnostic Request Switch held at idle the SEL flashes code 14 (1, pause, 4) while
  the CEL stays dark.
- Coolant protection (sensor reading 15 K high): PID 110 FMI 0 (flash 44), SEL on, full-load
  fuel ramps to 40 % over 30 s.
- J1587 rates as printed (engine speed 10/s, fuel rate 5/s); J1939 EEC1 every 20 ms, no DM1.
- A client on the pseudo-terminal gets PID 247 answered during a real-time run.
- Scenarios: `data/scenarios/ddc-s60/`, run with `esim-run` (originally `esim-ddec-run`).

## Defects fixed

- Datalink reference: the captured J1587 frame's engine speed `C0 11` is 1136 rpm, not the
  source's 772.25 rpm (which matches neither byte order).
- Calibration texts and fitted set were engine 1 specific; now a profile per parameter set.
- Bench binaries took engine 1 only; `esim-calibrate` and `esim-report` take a variant.

## Open issues

- Corrected after the assumption audit: the fitted efficiency factor `η_cal` is above its bound 1
  (1.01-1.05) with the maker's turbocharger map; see the [audit report](audit-ddc-s60.md),
  Section 6. A published boost or air flow of a 12.7 L rating, or the curve of the fitted
  wastegated turbine housing, would test the air path that exposes it.
- Premium codes: reported only, on the certified injector and turbocharger numbers (the piston
  and rod basis of the first version does not hold); against the standard variant the 500 hp
  point is +2.82 %, inside the threshold.
- Friction sits at 7.6 % of brake plus friction power; no Series 60 friction data exists to
  settle it.
- Design air flow ×0.9 does not calibrate (cooler effectiveness at its NTU limit).
- Air path has no published target on the 12.7 L: boost and compressor outlet temperature are
  predictions of the maker's map, the turbine curve and the wastegate setting.

## Verdict on the M7 exit check (engine 2)

Met for the thresholds, failed for the physical bound, since the assumption audit. All 25
held-out standard-power points pass: torque −0.85 to +1.90 % (±3 %), BSFC −1.87 to +0.86 % (±4 %);
no held-out row fails under any variation that calibrates. The fitted efficiency factor is above
its bound 1 at every calibration speed (1.01-1.05), which the first version, with fitted
turbocharger factors, did not show; the bench test pins this failure. Premium (other certified
injector and turbochargers) and low-power (other calibration) codes are reported, not held to
this variant. The controller parts (unit injectors, DDEC IV codes, flash codes, PID 194, J1587
on a pseudo-terminal, J1939 without DM1) work end to end in closed loop.
