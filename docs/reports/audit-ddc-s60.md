# Assumption audit applied: Detroit Diesel Series 60 12.7 L DDEC IV

Variant `ddc-s60-12.7-ddec4`. The audit ledgers (`data/audit/s60.toml`, the Series 60 entries
of `data/audit/degradation.toml`, `data/audit/literature.toml` for deferred entries) fixed, for
each of the 120 assumption entries of `data/engines/ddc-s60/model/assumptions.toml`, a label, a
value and a range before any model run. This report applies them and shows what moved.

Sections 1 and 2 were written before the first calibration with the new parameter set.

## 1. Calibration targets and held-out quantities before the audit

State of the model at the audit commit; outputs saved before any change (validation,
sensitivity, wear and maintenance checks, fault matrix).

| Quantity | Points | Role before | Fitted parameter |
|---|---|---|---|
| Brake torque (published fuel) | code 1167 at 2100 and 1200 rpm, code 1164 at 1800 rpm; 11 table rows are these 3 points | calibration | efficiency factor `η_cal` (c_0, c_n1, c_n2) and the mixing-controlled burn duration |
| Design air flow (D9, 14 L sibling's volumetric efficiency) | rated | calibration | intake valve discharge coefficient |
| Design compressor outlet temperature (D10, 14 L sibling's compressor efficiency) | rated | calibration | compressor efficiency scale `s_η` |
| Design boost (D8, D9: the wastegate actuator setting) | rated | calibration | turbine flow scale `s_W,t` |
| Smoke limit at 1200 rpm (E16) | code 1167 peak torque | inequality, checked | none |
| Torque (±3 %) and BSFC (±4 %) | the other 25 standard-power rows of the CARB summary (codes 1164–1191) | held out | none |
| Torque and BSFC | 12 premium rows (codes 1152–1161) | reported only | none |
| Torque and BSFC | 8 low-power rows (codes 1132–1136) | reported only | none |

Not published for any 12.7 L rating and so neither target nor held out: air flow, boost,
compressor outlet temperature, exhaust temperature, heat rejection, friction. The friction
constant (D6) and the wastegate opening pressure (D8) were leaves of the parameter set, not
fitted. Volumetric efficiency, pumping, peak pressure and wall heat of the mean-value cylinder
were generated from the crank-angle level.

## 2. Split decided for the audited parameter set, and why

The audit replaces the turbocharger scaled from the LiU Diesel 2 map by the maker's catalogue
map of the Garrett GT4294 (731376-1), fitted with the simulator's compressor and turbine
models. The two air-path calibration parameters existed to stand in for that map:

- `s_η` (compressor efficiency scale) moved the scaled map's efficiency to the 14 L sibling's.
  The map now gives the efficiency; the factor becomes the ranged assumption D10 (1.0,
  0.96–1.02) and is not fitted.
- `s_W,t` (turbine flow scale) sized the scaled turbine to the design boost. The maker's flow
  curve now gives the flow; the factor becomes the ranged assumption D18 (1.0, 0.95–1.06) and
  is not fitted.

Split used from here on, fixed before the first fit:

| Quantity | Points | Role after | Fitted parameter |
|---|---|---|---|
| Brake torque (published fuel) | the same 3 points (11 rows) | calibration | `η_cal` quadratic and burn duration, unchanged |
| Design air flow at the design charge density (D9) | rated | calibration | intake valve discharge coefficient, unchanged |
| Compressor outlet temperature | rated | prediction, reported; no published value | none |
| Boost, turbocharger speed, position in the compressor map | the 3 calibration points | prediction, reported; no published value | none |
| Smoke limit at 1200 rpm (E16) | code 1167 peak torque | inequality, checked | none |
| Torque (±3 %) and BSFC (±4 %) | the same 25 standard-power rows | held out | none |
| Premium and low-power rows | 12 and 8 rows | reported only (Section 7 re-examines the premium split) | none |

Reasons. The three torque points stay because the efficiency factor is a quadratic in speed and
needs three speeds; no row moves between calibration and hold-out. The design air flow stays a
target because the intake discharge coefficient has no source and the target is taken at the
plant's own boost (air flow in proportion to manifold pressure), so it fixes the volumetric
efficiency and does not chase the boost. Boost and compressor outlet temperature stop being
targets because nothing is published for them on a 12.7 L rating: fitting them was fitting the
model to its own design assumptions. They become predictions of the map, the turbine curve and
the wastegate setting, with nothing to compare against, and are reported as such. The
thresholds of `docs/validation.md` are unchanged.

## 3. What was applied

All 99 items of `data/audit/s60.toml`, the 21 Series 60 items of `data/audit/degradation.toml`
(SDG1-SDG17, SMC1-SMC4) and the literature items behind every `defer = true` were applied as
written. Of the `[[extra]]` tables naming a Series 60 assumption, SDG1 (the manufacturer's
typical oil band) and SDG8 (floating-pin piston, 30 degree valve face against the 31 degree
insert) change entries and are in them; SDG12 (a 14 L part-load map) and the degradation
table on valve geometry and duty (seat angle, the NREL fleet's rating and fuel economy) add
citations only: they are sibling data, usable for checks, not acceptance targets. Every
remaining entry of `data/engines/ddc-s60/model/assumptions.toml` keeps its id and carries
`kind` and `searched` (the ledger's search record cut to documents and queries) and a rewritten
`basis` with `[source-id p.N]` citations.

Ledger kind `fact`, entry deleted, value read from the fact by the parameter build with the
conversion in code: A14 (coolant 50 % by volume, 52.7 % by mass through the glycol maker's
table), D4 (rod length), DQ9 (36 pulses per revolution), E7 (gross rating without the fan), E8
(oil fill). Two degradation entries mix a fact with other values (SDG8 seat angle and width, SMC2
work times): the printed part is now read from facts, and the remainder keeps the id with the
label of what is left (SDG8 assumed: lash band, Lewis exponents, rate ratio; SMC2 setting: parts
costs and the three durations the chart does not list). SMC2's ledger decision says the entry
"should be split"; it was split this way.

Two choices of labelling made while applying, both within the ledger's text: D16-D18 are new
ids for the transfer factors of the turbocharger map, which the ledger puts in `transfer.toml`
and wants run at both ends (D10 and S3 carry the other two); and the values of the literature
item `scaling_base_point` ("the entry should go" for the Series 60) were not applied by deleting
E1, because the rotor inertia and the wastegate port, which the ledger keeps scaled, still need a
base point. E1 stays as the reference of those two quantities (label from the Series 60 item:
literature).

Turbocharger and calibration texts are in Sections 4 and 5. Not applied: nothing.

### Changed values

| Id | Quantity | Before (value; range) | After (value; range) | Label | Source |
|---|---|---|---|---|---|
| K1 | fuel_h_per_c | 1.8; [1.75, 1.9] | 1.8; [1.8, 1.93] | literature | epa-40cfr-1065-655-2010 p.7, mit-ocw-2-61-2017-lec15-diesel-combustion p.4 |
| K2 | lhv_j_per_kg | 4.264e+07; [4.24e+07, 4.3e+07] | 4.287e+07; [4.24e+07, 4.3e+07] | literature | ddc-6se483-series-60-service-manual-2004 p.1324, chevron-diesel-fuels-technical-review-2007 p.41, chevron-diesel-fuels-technical-review-2007 p.47 |
| K4 | beta_per_k | 0.0008; [0.0007, 0.0009] | 0.00083; [0.0007, 0.0009] | literature | chevron-diesel-fuels-technical-review-2007 p.40 |
| K12 | valve_flow | 0.6; [0.42, 0.78] | 0.6; [0.58, 0.72] | literature | wang-2013-kth-exhaust-port-flow-losses p.73, wang-2013-kth-exhaust-port-flow-losses p.74 |
| C7 | premixed_fraction | 0.1; [0.05, 0.3] | 0.1; [0.06, 0.15] | literature | nuszkowski-2008-wvu-fuel-additives-diesel-emissions p.113 |
| C9 | cetane | 44; [40, 55] | 47; [43, 49] | literature | ddc-6se483-series-60-service-manual-2004 p.1324, ddc-7se270-lubricating-oil-fuel-filters-2007 p.26, ddc-6se483-series-60-service-manual-2004 p.1322 |
| A13 | exhaust_transport_properties | [3.57e-05, 0.0544]; — | [3.58e-05, 0.0545]; — | literature | lienhard-2024-a-heat-transfer-textbook-6e p.769, lienhard-2024-a-heat-transfer-textbook-6e p.748 |
| A14 | glycol_mass_percent | 50; [40, 60] | 52.7 (50 % by volume), read from fact `cooling.coolant_glycol_concentration` | fact | ddc-7se298-coolant-requirements-2007 p.13; meglobal-2024-ethylene-glycol-product-guide p.12 |
| A20 | emissivity | 0.6; [0.4, 0.8] | 0.6; [0.57, 0.85] | literature | lienhard-2024-a-heat-transfer-textbook-6e p.560 |
| A25 | tau_wax_s | 10; [5, 30] | 10; [5, 60] | assumed | btt-solutions-wax-thermostat-response-time-2026 p.1 |
| A28 | x_fo | 0.5; [0.3, 0.8] | 0.5; [0.2, 0.5] | literature | zammit-2012-nottingham-phd-thermal-state-friction p.40, zammit-2012-nottingham-phd-thermal-state-friction p.127, zammit-2012-nottingham-phd-thermal-state-friction p.128 |
| A39 | viscosity_exponent | 0.3; [0.13, 0.53] | 0.3; [0.24, 0.5] | literature | addison-2015-nottingham-phd-thermal-management-friction p.25, addison-2015-nottingham-phd-thermal-management-friction p.52, addison-2015-nottingham-phd-thermal-management-friction p.57 |
| S3 | turbine_secondary_factors | [1, 1]; — | [1, 1]; [0.93, 1] | literature | garrett-gt4294-731376-1-catalog-sheet-2005 p.1, garrett-performance-products-catalog-2002 p.32, garrett-performance-products-catalog-2002 p.41 |
| E7 | gross_rating_fan_off_crank | 1; — | fan off the crank (unchanged), read from fact `rating.basic_engine.excluded_accessories` | fact | ddc-6se483-series-60-service-manual-2004 p.1688 |
| C1 | valve_timing_deg | [350, 580, 140, 370]; [30, 50] | [350, 580, 140, 370]; [25, 60] | estimated | mit-ocw-2-61-2017-lec8-intake-exhaust-processes p.1, binesh-2008-waset-3d-modeling-hd-diesel-cat-3401 p.2, purdue-ramesh-2018-vva-dissertation p.42, guan-2019-brunel-miller-cycle-egr-hd-diesel p.8, ddc-6se483-series-60-service-manual-2004 p.572 |
| C8 | soi_deg | -2.5; [-5, 0] | -2.5; [-9, 0] | estimated | mit-ocw-2-61-2017-lec16-diesel-injection-ignition p.1, binesh-2008-waset-3d-modeling-hd-diesel-cat-3401 p.2, tadros-2025-chen-flynn-friction-marine-df p.12, guan-2019-brunel-miller-cycle-egr-hd-diesel p.16, purdue-ramesh-2018-vva-dissertation p.106, ddc-6se497-ddec-iii-iv-single-ecm-troubleshooting-guide-2000 p.27 |
| E8 | oil_fill | 1; — | 36 L (unchanged), read from fact `lube.oil_capacity` | fact | ddc-6se483-series-60-service-manual-2004 p.1680 |
| D2 | test_restrictions | 1; [0.5, 1] | 1; [0, 1] | assumed | ddc-6se483-series-60-service-manual-2004 p.1681 |
| D4 | rod_m | 0.258; [0.245, 0.27] | 0.2693 m, read from fact `geometry.connecting_rod_length.min/.max` | fact | ddc-6se483-series-60-service-manual-2004 p.460 |
| D5 | valve_geometry | [0.042, 0.04, 0.0135, 0.013]; [0.9, 1.1] | [0.044, 0.0395, 0.0135, 0.013]; [0.9, 1.1] | literature | usseal-v01567-series-60-intake-valve p.1, usseal-v01566-series-60-exhaust-valve p.1 |
| D7 | oil_viscosity_m2_per_s | [0.000128, 1.56e-05]; — | [0.000105, 1.44e-05]; — | literature | ddc-7se270-lubricating-oil-fuel-filters-2007 p.16 |
| D10 | compressor_efficiency_transfer | 1; — | 1; [0.96, 1.02] | literature | garrett-gt4294-731376-1-catalog-sheet-2005 p.1, garrett-turbo-tech-103-compressor-mapping p.4, ddc-6063hv35-series-60-14l-genset-performance-data-2007 p.2 |
| D13 | high_idle_rad_per_s | 235.619; [225.147, 251.327] | 233.001; [219.911, 235.619] | literature | ddc-7sa742-ddec-iv-application-installation-manual-2002 p.652, ddc-7sa742-ddec-iv-application-installation-manual-2002 p.479 |
| D14 | envelope_m | [1.45, 0.95, 1.25]; [0.8, 1.2] | [1.455, 1, 1.28]; [0.8, 1.2] | literature | mtu-ddc-series-60-industrial-spec-sheets-2005 p.6 |
| DQ9 | speed_wheels | [36, 0]; — | 36, read from fact `sensor.crank_position.pulses_per_revolution` | fact | ddc-6se497-ddec-iii-iv-single-ecm-troubleshooting-guide-2000 p.30 |
| DQ16 | overspeed_fraction | 1.1; — | 1.0382; [1.0382, 1.1236] | literature | ddc-7sa742-ddec-iv-application-installation-manual-2002 p.688 |
| SDG1 | oil_new_properties | [880, 0.0105, 1.56e-05, 0.000118]; — | [879.5, 0.0105, 1.56e-05, 0.000128]; — | literature | deere-plus-50-ii-product-specification-sheet p.1, chevron-deere-plus-50-ii-15w-40-sds-2017 p.4, shell-rotella-t-triple-protection-15w-40-cj4-tds-2015 p.2, ddc-7se270-lubricating-oil-fuel-filters-2007 p.12 |
| SDG2 | oil_ageing_targets | [0.001, 0.008, 3, 0.005, 180000, 15, 0.012]; — | [0.0004, 0.008, 3, 0.005, 180000, 15, 0.012]; — | estimated | nrel-br-540-31363-ralphs-ec-diesel-truck-fleet-2003 p.19, nrel-br-540-31363-ralphs-ec-diesel-truck-fleet-2003 p.37, froelund-swri-oil-consumption-diesel-emissions-nrel-workshop p.4 |
| SDG3 | oil_viscosity_model | [0.08, 360000, 1e-06, 5]; — | [0.08, 360000, 1.28e-06, 5]; — | estimated | taylor-2021-lubricants-fuel-lubricant-interactions p.2, ddc-6se483-series-60-service-manual-2004 p.1336, api-1509-24th-edition-eolcs p.195, api-1509-24th-edition-eolcs p.213 |
| SDG8 | valve_seat_model | [5e-05, 0.0022, 30, 1, 10, 1.5]; — | [5e-05, 1, 10, 1.5]; — | assumed | ddc-6se483-series-60-service-manual-2004 p.167, ddc-6se483-series-60-service-manual-2004 p.771, lewis-2004-valve-recession-predictive-model p.13 |
| SDG10 | highway_mean_speed_m_per_s | 22.2222; [16.67, 26.82] | 22.2222; [8.94, 26.82] | estimated | ddc-6se483-series-60-service-manual-2004 p.1333 |
| SMC2 | routine_service_costs | [[280, 3600], [160, 1800], [0, 5400], [320, 7200], [45, 10800]]; — | [[280], [160], [0, 5400], [320, 7200], [45, 10800]]; — | setting | army-tm-9-2320-302-20-m915a3-unit-maintenance-2001 p.1841, army-tm-9-2320-302-20-m915a3-unit-maintenance-2001 p.1842 |
| D16 (new) | compressor_flow_transfer | — (fitted s_eta, s_W,t stood in) | 1; [0.97, 1.03] | literature | garrett-gt4294-731376-1-catalog-sheet-2005 p.1, turbomaster-garrett-714788-5001s p.1, turbomaster-garrett-731376-5001s p.1, garrett-performance-products-catalog-2002 p.42 |
| D17 (new) | compressor_pressure_ratio_transfer | — (fitted s_eta, s_W,t stood in) | 1; [0.98, 1.02] | literature | garrett-gt4294-731376-1-catalog-sheet-2005 p.1, turbomaster-garrett-714788-5001s p.1 |
| D18 (new) | turbine_flow_transfer | — (fitted s_eta, s_W,t stood in) | 1; [0.95, 1.06] | literature | garrett-gt4294-731376-1-catalog-sheet-2005 p.1, garrett-performance-products-catalog-2002 p.41, army-tm-9-2320-302-24p-m915a3-repair-parts p.91, turbochargersdirect-garrett-714788-5001s p.1 |

Entries whose value and range did not change are not listed; each has a new `kind`, `basis`
and `searched`.

### Labels before and after

| Label | Before | After |
|---|---|---|
| assumed (unlabelled) | 120 | 36 |
| literature | — | 32 |
| estimated | — | 27 |
| setting | — | 23 |
| removed: value now from a fact | — | 5 (A14, D4, DQ9, E7, E8) |
| total entries | 120 | 118 (3 new: D16, D17, D18) |

## 4. Turbocharger: the maker's map, fitted

The scaled LiU Diesel 2 map is gone for this engine. Compressor and turbine are the maker's
catalogue map of the Garrett GT4294 731376-1 [src:garrett-gt4294-731376-1-catalog-sheet-2005 p.1]
(points stored in `data/reference/garrett-gt4294-731376-1-catalog-sheet-2005/maps.toml`), fitted
with the simulator's own models by `esim_params.engines.ddc_s60_turbo` during the parameter
build:

- Reference conditions: the map's own, from the maker's 2002 catalogue: compressor flow at
  545 °R (302.6 K) and 13.95 psi (96.18 kPa), turbine flow at 519 °R and 14.7 psi
  [src:garrett-performance-products-catalog-2002 p.42] [src:garrett-performance-products-catalog-2002 p.41];
  the compressor reference temperature is used for the speed lines too (no speed formula is
  printed). Reading the map at sea-level standard would understate flow by 7.9 %.
- Compressor flow: the Ellipse speed-line model (13 coefficients) by Levenberg-Marquardt least
  squares on the first-order orthogonal distance of all 219 speed-line points to the model's
  speed line in the plane (W/W_max, (Π − 1)/(Π_max − 1)), the model's branch left of its
  zero-slope point included. The chart's speed lines end far above the choke-line pressure
  ratio, which they do not determine: its factors are kept non-negative and its exponent is
  fixed at 1.
- Compressor work: Euler work less the flow term plus the loss term (4 coefficients) by least
  squares on the isentropic efficiency at all 531 points of the efficiency contours (65-78 %,
  identified by nesting), the speed of each point from the fitted speed lines.
- Turbine: the nozzle flow law without speed terms (3 coefficients) by least squares on the
  relative flow at the 41 points of the 1.28 A/R curve, the housing A/R one seller gives for
  the fitted housing 451911-27. Peak efficiency the printed 74 % at every speed; the shape
  against blade speed ratio stays LiU's (E9).
- Wheels: compressor exducer 94 mm (duct diameter), turbine wheel 82 mm (tip radius), map speeds
  unscaled. Rotor inertia and wastegate port are not printed and stay scaled from LiU by the
  corrected design flow (S1, E14), as the ledger keeps them.

Fit error, evaluated with the plant's own compressor and turbine components at the map's
reference state (`esim-report turbo-map`; test `turbocharger_maps_reproduce_the_stored_chart_points`):

| Curve | Points | rms | Largest |
|---|---|---|---|
| speed lines, orthogonal distance (fraction of the map's span) | 219 | 0.0065 | 0.0175 |
| efficiency contours 72-78 % (absolute) | 332 | 0.009-0.011 per contour | 0.034 |
| efficiency contours 65-70 % (absolute) | 199 | 0.011-0.015 per contour | 0.042 |
| all efficiency contours | 531 | 0.0109 | 0.0421 |
| turbine flow, relative | 41 | 0.0098 | 0.0287 |

What the ledger established, also written into the parameter set (`meta.turbocharger_map`) and
into the entries S1, E1, D10, D16-D18 and S3: the M915A3's turbocharger is Detroit Diesel
23522188 [src:army-tm-9-2320-302-24p-m915a3-repair-parts p.91], a number filled by Garrett and by
BorgWarner; the Garrett unit was the GT4294JNS 702015 until April 2000 and the GTA4294 714788
after [src:ddc-6se483-series-60-service-manual-2004 p.1453]; 714788 has the same rotating
assembly as the catalogue unit, CHRA 712402 and both wheel part numbers
[src:turbomaster-garrett-714788-5001s p.1] [src:turbomaster-garrett-731376-5001s p.1]. It differs
in the compressor cover (447844, A/R and shroud not printed, against the catalogue's 0.60 A/R
ported shroud) and in the turbine housing, which is wastegated (451911-27) where the catalogue
housings are free-float. Two other units are possible on an engine of this rating: the
GT4294JNS 702015, for which the map holds by family only, and a BorgWarner K31, for which no map
was found. The transfer ranges are ranged entries (D16 flow 0.97-1.03, D17 pressure ratio
0.98-1.02, D10 efficiency 0.96-1.02, D18 turbine flow 0.95-1.06, S3 turbine efficiency 0.93-1.0)
and the sensitivity study runs both ends of each. Rotor inertia keeps its ledger label (S1:
scaled).

Where the engine runs in the map (calibrated model):

| Point | Corrected flow lb/min | Pressure ratio | Speed / highest line | η_c | η_t | Wastegate |
|---|---|---|---|---|---|---|
| 1167 at 2100 rpm | 70.5 | 2.79 | 0.87 | 0.763 | 0.618 | shut |
| 1164 at 1800 rpm | 60.6 | 2.59 | 0.80 | 0.800 | 0.620 | shut |
| 1167 at 1200 rpm | 30.3 | 1.76 | 0.58 | 0.761 | 0.612 | shut |

The ledger asked (D9) whether the sibling-based design point lies in the high-efficiency island.
It does not: 0.62 kg/s at pressure ratio 3.26 lies at the choke end, just above the highest
printed speed line, where the fitted map gives 65 % efficiency. The engine with the maker's map
does not go there: the wastegate stays shut and the compressor delivers 270 kPa at rated, not the
313 kPa of the actuator setting.

## 5. Calibration with the split of Section 2

`esim-calibrate ddc-s60-12.7-ddec4`: 14 iterations to 5.7e-7. Fitted: `η_cal` (c_0, c_n1, c_n2)
on the three torques, the mixing-controlled burn duration, and the intake discharge coefficient
on the design air flow at the plant's charge density. No longer fitted: `s_η` and `s_W,t`
(leaves D10 and D18 at 1). Generated from the crank-angle level as before: volumetric
efficiency, pumping, peak pressure, wall heat.

| | Before | After |
|---|---|---|
| Intake manifold pressure at 2100 / 1800 / 1200 rpm, kPa | 302.6 / 302.5 / 231.4 | 261.8 / 246.3 / 171.5 |
| Exhaust over intake manifold pressure at 2100 rpm | 0.91 | 1.13 |
| Air-fuel ratio at 2100 / 1200 rpm | 33.9 / 24.4 | 29.3 / 18.1 |
| Smoke-limited over published fuel at 1200 rpm (E16) | 1.34 | 1.004 |
| Efficiency factor `η_cal` at 2100 / 1800 / 1200 rpm | 0.976 / 0.992 / 0.968 | 1.013 / 1.035 / 1.049 |
| Friction share at rated | 0.071 | 0.076 |
| Heat to coolant at rated, kW (reported) | 129.6 | 136.9 |

The design compressor outlet temperature (D10) and boost (D9) are now predictions with nothing
to compare against. The wall-heat map generated from the crank-angle level fits its
gas-temperature weight at the lower end of its grid (θ_g 0.3, (hA)_ref 499 W/K, against 0.99 and
122 W/K before), because the three calibration points now span equivalence ratios 0.49 to 0.80.
With that map the bench's steady start at low idle, where the thermostat shuts, was out of the
solver's reach from a guess with the thermostat open, and the first rated solve of the
calibration from the design-boost guess. A steady solve that fails every existing path now
tries the same guess pulled towards the ambient, in the air path and then in the thermal
nodes (`esim_bench::point::solve_continued_or_relaxed`). A numerical fallback, not a change
of model. It was first enabled for this engine only; since the join of the audits it applies
to every engine, and always as the last resort of its caller: callers with a fallback of their
own (the calibration's step halving, the wear model's raising of an unreachable part-load
target) try it only where they would otherwise give up, because a failed solve steers those
fallbacks and an earlier retry changed a converged Deere calibration. The bench start and the
rating validation, which have no fallback of their own, use it directly. With this ordering
the calibration of this engine is unchanged (overlay byte-identical) and the Deere, Interim
Tier 4 and DT 466 calibrations converge as before.

## 6. Validation before and after

Thresholds unchanged (`docs/validation.md`: torque ±3 %, BSFC ±4 %). Torque and fuel are the
CARB summary's; the EPA certification rows recorded in the audit (`rating.full_load_points`
[src:epa-hd-highway-certification-archive-ddc-series-60-12-7l-1998-2003 p.1]) agree with them in
every figure for every code both list, and the parameter build now stops if they ever disagree.

| Group | Rows | Torque before | Torque after | BSFC before | BSFC after | Pass before | Pass after |
|---|---|---|---|---|---|---|---|
| Standard power, held out | 25 | −1.17 to +1.58 % | −0.85 to +1.90 % | −1.55 to +1.18 % | −1.87 to +0.86 % | 25 | 25 |
| Calibration | 11 | within 1e-4 | within 1e-4 | within 1e-4 | within 1e-4 | 11 | 11 |
| Premium, reported | 12 | +0.99 to +3.65 % | +0.92 to +2.82 % | −3.53 to −0.98 % | −2.74 to −0.91 % | 9 | 12 |
| Low power, reported | 8 | +4.00 to +12.47 % | +4.24 to +12.73 % | −11.09 to −3.85 % | −11.29 to −4.07 % | 0 | 0 |

Every row (`esim-report ratings`):

| Code | Group | Point | rpm | Role | Torque dev. before | after | BSFC dev. before | after | Result before | after |
|---|---|---|---|---|---|---|---|---|---|---|
| 1132 | low | peak power | 2100 | reported | +11.92 % | +12.27 % | -10.65 % | -10.93 % | fail | fail |
| 1132 | low | peak torque | 1200 | reported | +5.19 % | +5.97 % | -4.94 % | -5.64 % | fail | fail |
| 1133 | low | peak power | 2100 | reported | +7.53 % | +7.83 % | -7.00 % | -7.26 % | fail | fail |
| 1133 | low | peak torque | 1200 | reported | +5.42 % | +6.19 % | -5.14 % | -5.83 % | fail | fail |
| 1135 | low | peak power | 2100 | reported | +8.31 % | +8.69 % | -7.67 % | -8.00 % | fail | fail |
| 1135 | low | peak torque | 1200 | reported | +4.00 % | +4.24 % | -3.85 % | -4.07 % | fail | fail |
| 1136 | low | peak power | 2100 | reported | +12.47 % | +12.73 % | -11.09 % | -11.29 % | fail | fail |
| 1136 | low | peak torque | 1200 | reported | +5.81 % | +5.92 % | -5.49 % | -5.59 % | fail | fail |
| 1152 | premium | peak power | 2100 | reported | +3.65 % | +2.82 % | -3.53 % | -2.74 % | fail | pass |
| 1152 | premium | peak torque | 1200 | reported | +0.99 % | +0.92 % | -0.98 % | -0.91 % | pass | pass |
| 1157 | premium | peak power | 2100 | reported | +3.65 % | +2.82 % | -3.53 % | -2.74 % | fail | pass |
| 1157 | premium | peak torque | 1200 | reported | +2.83 % | +1.87 % | -2.75 % | -1.84 % | pass | pass |
| 1158 | premium | peak power | 2100 | reported | +2.03 % | +1.50 % | -1.99 % | -1.47 % | pass | pass |
| 1158 | premium | peak torque | 1200 | reported | +2.83 % | +1.87 % | -2.75 % | -1.84 % | pass | pass |
| 1159 | premium | peak power | 2100 | reported | +1.24 % | +1.17 % | -1.22 % | -1.16 % | pass | pass |
| 1159 | premium | peak torque | 1200 | reported | +2.83 % | +1.87 % | -2.75 % | -1.84 % | pass | pass |
| 1160 | premium | peak power | 2100 | reported | +2.03 % | +1.50 % | -1.99 % | -1.47 % | pass | pass |
| 1160 | premium | peak torque | 1200 | reported | +2.72 % | +2.11 % | -2.65 % | -2.07 % | pass | pass |
| 1161 | premium | peak power | 2100 | reported | +3.65 % | +2.82 % | -3.53 % | -2.74 % | fail | pass |
| 1161 | premium | peak torque | 1200 | reported | +2.72 % | +2.11 % | -2.65 % | -2.07 % | pass | pass |
| 1164 | standard | peak power | 1800 | calibration | +0.00 % | -0.00 % | -0.00 % | +0.00 % | pass | pass |
| 1164 | standard | peak torque | 1200 | calibration | -0.00 % | +0.00 % | +0.00 % | -0.00 % | pass | pass |
| 1165 | standard | peak power | 1800 | held out | -0.28 % | -0.22 % | +0.28 % | +0.22 % | pass | pass |
| 1165 | standard | peak torque | 1200 | calibration | -0.00 % | +0.00 % | +0.00 % | -0.00 % | pass | pass |
| 1166 | standard | peak power | 1800 | held out | -0.70 % | -0.56 % | +0.70 % | +0.57 % | pass | pass |
| 1166 | standard | peak torque | 1200 | calibration | -0.00 % | +0.00 % | +0.00 % | -0.00 % | pass | pass |
| 1167 | standard | peak power | 2100 | calibration | +0.00 % | -0.00 % | -0.00 % | +0.00 % | pass | pass |
| 1167 | standard | peak torque | 1200 | calibration | -0.00 % | +0.00 % | +0.00 % | -0.00 % | pass | pass |
| 1168 | standard | peak power | 2100 | held out | -0.68 % | -0.47 % | +0.68 % | +0.47 % | pass | pass |
| 1168 | standard | peak torque | 1200 | calibration | -0.00 % | +0.00 % | +0.00 % | -0.00 % | pass | pass |
| 1169 | standard | peak power | 2100 | held out | -1.17 % | -0.85 % | +1.18 % | +0.86 % | pass | pass |
| 1169 | standard | peak torque | 1200 | calibration | -0.00 % | +0.00 % | +0.00 % | -0.00 % | pass | pass |
| 1170 | standard | peak power | 1800 | held out | -0.81 % | -0.65 % | +0.82 % | +0.65 % | pass | pass |
| 1170 | standard | peak torque | 1200 | calibration | -0.00 % | +0.00 % | +0.00 % | -0.00 % | pass | pass |
| 1171 | standard | peak power | 1800 | held out | -0.28 % | -0.22 % | +0.28 % | +0.22 % | pass | pass |
| 1171 | standard | peak torque | 1200 | held out | +0.41 % | -0.05 % | -0.41 % | +0.05 % | pass | pass |
| 1172 | standard | peak power | 1800 | held out | -0.81 % | -0.65 % | +0.82 % | +0.65 % | pass | pass |
| 1172 | standard | peak torque | 1200 | held out | +0.41 % | -0.05 % | -0.41 % | +0.05 % | pass | pass |
| 1173 | standard | peak power | 1800 | calibration | +0.00 % | -0.00 % | -0.00 % | +0.00 % | pass | pass |
| 1173 | standard | peak torque | 1200 | held out | +0.41 % | -0.05 % | -0.41 % | +0.05 % | pass | pass |
| 1174 | standard | peak power | 1800 | held out | -0.70 % | -0.56 % | +0.70 % | +0.57 % | pass | pass |
| 1174 | standard | peak torque | 1200 | held out | +0.41 % | -0.05 % | -0.41 % | +0.05 % | pass | pass |
| 1175 | standard | peak power | 2100 | held out | +0.66 % | +0.62 % | -0.65 % | -0.62 % | pass | pass |
| 1175 | standard | peak torque | 1200 | held out | +0.41 % | -0.05 % | -0.41 % | +0.05 % | pass | pass |
| 1176 | standard | peak power | 2100 | held out | -0.68 % | -0.47 % | +0.68 % | +0.47 % | pass | pass |
| 1176 | standard | peak torque | 1200 | held out | +0.41 % | -0.05 % | -0.41 % | +0.05 % | pass | pass |
| 1177 | standard | peak power | 2100 | held out | -1.17 % | -0.85 % | +1.18 % | +0.86 % | pass | pass |
| 1177 | standard | peak torque | 1200 | held out | +0.41 % | -0.05 % | -0.41 % | +0.05 % | pass | pass |
| 1178 | standard | peak power | 2100 | held out | +0.80 % | +0.32 % | -0.79 % | -0.31 % | pass | pass |
| 1178 | standard | peak torque | 1200 | held out | +0.41 % | -0.05 % | -0.41 % | +0.05 % | pass | pass |
| 1179 | standard | peak power | 1800 | held out | +0.36 % | +0.31 % | -0.36 % | -0.31 % | pass | pass |
| 1179 | standard | peak torque | 1200 | held out | +0.41 % | -0.05 % | -0.41 % | +0.05 % | pass | pass |
| 1190 | standard | peak power | 2100 | held out | +1.58 % | +1.90 % | -1.55 % | -1.87 % | pass | pass |
| 1190 | standard | peak torque | 1200 | calibration | -0.00 % | +0.00 % | +0.00 % | -0.00 % | pass | pass |
| 1191 | standard | peak power | 2100 | held out | +1.58 % | +1.90 % | -1.55 % | -1.87 % | pass | pass |
| 1191 | standard | peak torque | 1200 | held out | +0.41 % | -0.05 % | -0.41 % | +0.05 % | pass | pass |

### What now fails

No held-out row fails. One check that the M7 report counted as met now fails: the efficiency
factor `η_cal` is above its physical bound 1 at every calibration speed (1.013 at 2100, 1.035 at
1800, 1.049 at 1200 rpm; it was 0.97-0.99). The bench test that pinned "η_cal inside (0, 1]" now
pins the failure, following the Interim Tier 4 variant's pattern
(`fitted_efficiency_exceeds_its_bound_and_peak_torque_is_just_below_the_smoke_limit` in
`crates/esim-bench/tests/m7_ddc_s60.rs`).

Which replaced assumption exposed it: the turbocharger (E1, S1, S3, D10, now the maker's map with
D16-D18). Before the audit two calibrated factors (`s_η` 1.10 on the scaled LiU map, `s_W,t`
1.47) made the air path deliver the design boost of the wastegate setting (D8, D9) with the
exhaust manifold below the intake manifold pressure; that design point rested on the 14 L
sibling's volumetric efficiency and compressor efficiency. With the maker's map of the same
rotating assembly and its own turbine curve nothing is fitted to that point: the wastegate stays
shut, boost is 14 % lower at rated and 26 % lower at peak torque, the exhaust manifold pressure
exceeds the intake's (pumping work rises), and the air-fuel ratio falls (18.1 at 1200 rpm, 0.4 %
inside the smoke limit). The published BSFC then needs more indicated work than the model's
ideal-cycle bound allows. Every end of every transfer range keeps `η_cal` above 1 (Section 8), so
the result does not hang on one judgement of the transfer. Not repaired: the sibling design
point, the old fitted factors and the friction constant stay as the ledger left them. A
correction of structure would need a document (a published boost or air flow for a 12.7 L
rating, or the fitted wastegated housing's curve); none is in the stored sources.

## 7. Premium sibling: the split re-examined

The split put the premium codes 1152-1161 in a sibling variant because the service manual gives
premium engines forged-steel domes and closed-end rods and non-premium engines cast-iron pistons
with open-end rods [src:ddc-6se483-series-60-service-manual-2004 p.380], and the variant text said
the M915A3 engine has the cast-iron cross-head piston. The audit showed that it does not: its
piston pin floats in skirt, dome and rod eye, held by two retaining rings
[src:army-tm-9-2320-302-34-m915a3 p.376], the closed-end rod build, in cylinder kit 23524596
[src:army-tm-9-2320-302-24p-m915a3-repair-parts p.41]. **The piston and rod basis of the split
does not hold**: the standard-power reference engine has the rod build the manual assigns to
premium engines. The variant descriptions (`data/engines/registry.toml`), the engine page, the
fact condition of the piston pin wear limit and the M7 report are corrected.

Another documented difference remains: the 2000 EPA certification lists injector 5236952 and six
turbochargers for the premium codes, none of which is in the standard-power group's list
(injector 5236977 or 5237045, eight turbochargers among them 23522188)
[src:epa-hd-highway-certification-archive-ddc-series-60-12-7l-1998-2003 p.1]. The premium codes
stay reported only, on that basis; the M7 report had said that no source gives other injectors or
turbochargers for them, which was wrong.

The 500 hp rating against the standard variant, as asked: codes 1152, 1157 and 1161 at 500 hp and
2100 rpm give torque +2.82 % and BSFC −2.74 % against the published values, inside the thresholds
(before the audit +3.65 %, outside). All 12 premium rows pass against the standard variant
(worst +2.82 %).

## 8. Re-runs

### Sensitivity of the rating validation

One variation at a time, recalibrated and validated (`esim-report ratings-sensitivity`): both ends
of every range the audit set or changed on a quantity that enters the rating points, and the
transfer ranges of the turbocharger map. Before the audit the study had seven rows (nominal, D3
16.5, D6 two ends, D9 ×0.9, C8 two ends).

| Id | Variation | Worst held-out torque, standard | Held-out rows failing | η_cal max | Friction share at rated |
|---|---|---|---|---|---|
| nominal | as calibrated | +1.90 % | 0 | **1.050** | 0.076 |
| D3 | compression ratio 16.5 | +1.84 % | 0 | **1.027** | 0.078 |
| D6 | friction constant a0 -107.3 kPa | +2.27 % | 0 | **1.024** | 0.053 |
| D6 | friction constant a0 -60 kPa | +1.73 % | 0 | **1.060** | 0.085 |
| D9 | design air flow x0.9 | no steady state: the published cooler heat cannot leave this air flow (see below) | | | | |
| D16 | compressor flow factor 0.97 | +1.94 % | 0 | **1.049** | 0.076 |
| D16 | compressor flow factor 1.03 | +1.87 % | 0 | **1.052** | 0.076 |
| D17 | compressor pressure-ratio factor 0.98 | +1.90 % | 0 | **1.048** | 0.076 |
| D17 | compressor pressure-ratio factor 1.02 | +1.91 % | 0 | **1.052** | 0.076 |
| D10 | compressor efficiency factor 0.96 | +1.94 % | 0 | **1.073** | 0.075 |
| D10 | compressor efficiency factor 1.02 | +1.89 % | 0 | **1.043** | 0.076 |
| D18 | turbine flow factor 0.95 | +1.86 % | 0 | **1.044** | 0.077 |
| D18 | turbine flow factor 1.06 | +1.92 % | 0 | **1.072** | 0.075 |
| S3 | turbine efficiency factor 0.93 (69 % peak) | +1.96 % | 0 | **1.094** | 0.074 |
| E14 | wastegate area factor 0.5 | +1.90 % | 0 | **1.050** | 0.076 |
| E14 | wastegate area factor 2.0 | +1.90 % | 0 | **1.050** | 0.076 |
| E15 | wastegate actuator span 10 kPa | +1.90 % | 0 | **1.050** | 0.076 |
| E15 | wastegate actuator span 40 kPa | +1.90 % | 0 | **1.050** | 0.076 |
| D2 | no test intake restriction or back pressure (elements absent) | +1.81 % | 0 | **1.038** | 0.078 |
| C8 | start of injection 9 deg before TDC | +1.91 % | 0 | **1.060** | 0.077 |
| C8 | start of injection at TDC | +1.90 % | 0 | **1.048** | 0.076 |
| C7 | premixed fraction 0.06 | +1.90 % | 0 | **1.049** | 0.076 |
| C7 | premixed fraction 0.15 | +1.90 % | 0 | **1.051** | 0.076 |
| C9 | cetane number 43 | +1.90 % | 0 | **1.050** | 0.076 |
| C9 | cetane number 49 | +1.90 % | 0 | **1.050** | 0.076 |
| K12 | exhaust valve discharge coefficient 0.58 | +1.87 % | 0 | **1.051** | 0.076 |
| K12 | exhaust valve discharge coefficient 0.72 | +2.03 % | 0 | **1.044** | 0.075 |
| C1 | intake closing and exhaust opening 25 deg from BDC | +1.85 % | 0 | **1.048** | 0.076 |
| C1 | intake closing and exhaust opening 60 deg from BDC | +1.92 % | 0 | **1.071** | 0.075 |
| K2 | lower heating value 42.4 MJ/kg | +1.91 % | 0 | **1.069** | 0.076 |
| K2 | lower heating value 43.0 MJ/kg | +1.90 % | 0 | **1.045** | 0.076 |
| A39 | friction viscosity exponent 0.24 | +1.92 % | 0 | **1.050** | 0.076 |
| A39 | friction viscosity exponent 0.5 | +1.84 % | 0 | **1.049** | 0.074 |
| D7 | oil viscosity 95 and 12.5 cSt | +1.90 % | 0 | **1.050** | 0.076 |
| D7 | oil viscosity 115 and 16.3 cSt | +1.90 % | 0 | **1.050** | 0.076 |

Bold: above the efficiency factor's bound 1 — every variation. No variation that calibrates
makes a held-out row fail; worst held-out torque +1.73 to +2.27 %. The largest `η_cal` comes from
the turbine efficiency at the maker's 69 % (S3: 1.094) and the late valve events (C1: 1.071);
the smallest from the engine-1 friction constant (D6: 1.024).

- **D2 lower end** now runs. A zero test restriction means the element is absent, not an
  orifice of infinite area: the derivation removes the air filter and the compressor inlet
  volume (the compressor draws from the ambient) and the exhaust restriction and the
  turbine outlet volume (turbine and wastegate discharge to the ambient), and takes the
  turbine-stage outlet state from the two streams' enthalpy and burned mass. Without the
  test restrictions `η_cal` falls to 1.038 (nominal 1.050), still above 1.
- **D9 ×0.9 has no steady state**, as before the audit. The cooler's design point takes the
  published cooler heat, 106.4 kW, out of the rated air flow leaving the compressor at
  483.6 K. With 0.9 of the design air flow (0.562 kg/s) all the heat that air can lose down
  to the 298.1 K ambient is 105.7 kW, so the cooler would have to cool it to 297.0 K, below
  ambient (effectiveness 1.006; nominal 0.905, ×0.95 0.953). No cooler can, at any size;
  the input combination violates the second law, and no solver change can calibrate it.
- The changes of this join to the solvers (the relaxed last resort for every engine, the
  compressor at zero through-flow, the bounded crank-angle secant) leave every other row of
  this table byte-identical.

### Wear and maintenance

The wear calibration was re-run (`esim-maint calibrate`): liner life at the OEM duty 4416 h (4221 h
before), acid fit to the printed intervals unchanged (256, 302, 128, 151 h). The OEM interval
recovery is unchanged (all fit and held-out rows as before). The fleet optimisation moves: on
duty C1 the OEM schedule costs 7.555 ± 0.102 CU/h (7.616 ± 0.111) and the optimal oil interval is
500 h (375 h); on duty D2 6.621 ± 0.086 CU/h (6.434 ± 0.100); these two costs were 7.544 and
6.618 CU/h until the tighter torque tolerance of the part-load modes after the audit (M8 report,
Defects found and fixed), which changes no optimum. The drivers are the oil
consumption the audit cut to 0.04 % of fuel (SDG2), the 128 cSt fresh oil (SDG1) and the printed
work times of oil change and air cleaner (SMC2). Multi-rate check against brute force, largest
relative error of a state change with full-fidelity segments and one cycle per step: with the
audit 4.14 % over 1000 h (3.41 % before), on bearing wear, beyond the design's 2 %, and 1.88 %
over 40 h (1.60 % before). The C1 cost breakdown now shows a negative
fuel penalty (−0.245 CU/h): with the maker's map the fouled engine's fuel per torque level falls
slightly against the clean one at some levels; it is reported, not corrected.

**Changed after the audit.** The 4.14 % was a defect of the multi-rate scheme, corrected
after the audit without touching the tolerance (M8 report, Multi-rate check): the slow step
now resolves the oil states that relax within it by sub-steps, and the two Heun stages run
on two benches that keep the bench time, and so the oil warm-up, of brute force. Largest
error at one cycle per step 4.14 → 0.15 % over 1000 h (bearing −4.14 → 0.00 %, liner −1.25 →
−0.06 %) and 1.88 → 0.19 % over 40 h; at six cycles per step 14.55 → 5.22 %.
`crates/esim-maint/tests/m8.rs` now asserts the 2 % for this engine too. Calibration, OEM
interval recovery, optimisation and sensitivity are unchanged by the correction, to the
printed digit.

### Fault matrix

`esim-harness matrix --variant ddc-s60-12.7-ddec4` (104 runs): every single fault is still
detected at some point and no run failed. Before the audit two pairs were not isolable at any
point (turbine against compressor efficiency; boost-sensor gain against its series resistance);
after it none is: at 1200 rpm full load the turbine fault also moves the intake temperature, and at
low idle, where the boost now sits below the barometer (95 kPa), the boost-sensor gain fault sets
PID 102 FMI 4. Other changed cells are sign or threshold changes of the same faults (charge air
leak, stuck thermostat, injector 5 fast at full load).

### Controller, J1587 and J1939

`cargo test -p esim-ddec -p esim-j1587 -p esim-j1939` and `cargo test -p esim-run --test s60`
pass. The timing wheel is now the fact (36 pulses per revolution), its value unchanged. New
tests: the overspeed code (PID 190 FMI 0, flash 85) sets above 2310 rpm and not at 2290 rpm
(it was 110 % of a 2250 rpm no-load speed, 2475 rpm), and at full pedal without load the engine
settles below the 2225 rpm no-load speed (2250 rpm before). The low-idle test failed after the
recalibration until the steady-start fallback of Section 5 was added.

## 9. Entries still `assumed`, and what would settle them

| Group | Entries | What would settle it |
|---|---|---|
| Air path and installation geometry | P1 volumes, A19 manifold geometry, A6 heat-exchanger resistance split, A36 fan power, E15 actuator span | Detroit Diesel installation drawings (dealer network); the M915A3 operator's and cooling-package manuals (TM 9-2320-302-10 not stored); or measurement of manifold, cooler cores, fan power and the actuator 23523120 stroke against pressure |
| Test conditions | D2 test restrictions | SAE J1995 (buy) |
| Cylinder and fuel | K3 fuel specific heat, K5 charge heating, K10 timing sensitivity, C2 lift profile, C5 crown factor, C10 reciprocating mass, K15 engine inertia | the two paywalled journal articles on diesel specific heat (Fuel 216, 2018; Biomass and Bioenergy 96, 2017); a timing sweep on the engine; measurement of camshaft E23524912 lobes, piston 23524597 bowl, and the masses of piston, pin and rod 23523195; Detroit Diesel torsional data sheet (dealer network) or the flywheel's inertia |
| Friction and full load | D6 friction constant, E12 fuel below 1200 rpm, E16 smoke premise | a motoring test or the J1939 friction-torque broadcast of a running engine; the Detroit Diesel performance curve of the rating (dealer network); a smoke measurement at peak torque |
| Thermal | A23 metal fraction, A25 thermostat time constant, A29 metal and oil offsets, A30 metal-oil conductance, A32 hysteresis, A33 leak | a measured warm-up curve; the thermostat maker's lift curve (parts 23503825, 23503827, 23503828); metal and oil temperatures measured at rated |
| Sensors and controller | DQ1 thermistor curve, DQ2 pressure sensors, DQ3 maturation, DQ7 flash timing, DQ8 unit injector, DQ13 converter, DQ15 element lags and noise | the sensors' and injector's maker data sheets (part numbers recorded; maker not named in any document found) or bench measurement of sensors 23518092, 23511176 and the boost sensor, injector 5237045 and ECM 23519307 |
| Datalink | DQ11 PID 194 period, DQ12 EEC1 rate and source address | SAE J1587 and SAE J1939-71 (buy) |
| Degradation | SDG4 air cleaner element, SDG5 fouling, SDG7 bearing wear, SDG8 lash band, Lewis exponents and exhaust ratio, SDG16 unit spread | the air cleaner maker's element data (request); the paywalled papers named in the ledger (ASME J. Dyn. Sys. 131, 2009; SAE 2019-26-0340; Lubrication Science 2020; Tribology International 2025; Wear 271, 2011; Engineering Failure Analysis 2024) |

## 10. Earlier statements the audit showed wrong, corrected

Corrected in place, each with a note that the correction followed this audit:

- [M7 report](m7-ddc-s60.md): the turbocharger is a "Garrett TMF" (it is 23522188, a Garrett
  GT4294JNS or GTA4294 or a BorgWarner K31); "the M915A3 engine has the cast-iron piston" (it has
  the floating-pin piston with closed-end rods); "no source found gives other injectors,
  turbocharger or camshaft for the premium codes" (the EPA certification data do); the rated
  design boost is the actuator setting and is reached (with the maker's map the wastegate stays
  shut below it); the sibling's compressor efficiency sets the compressor outlet temperature;
  `η_cal` is inside its bound; the validation and sensitivity numbers.
- [Engine page](../engines/ddc-s60.md): standard engines and the M915A3 have the cast-iron
  cross-head piston; no compressor or turbine map is published; rod length and TRS tooth count
  not found; the high-idle and fuel heating value assumptions.
- `data/engines/registry.toml`: the variant and premium descriptions (pistons and rods).
- Fact `limit.piston_pin.diameter.min`: its condition said "cast iron cross-head piston".
- [DDEC IV design](../design/ddec-iv-eui-j1587.md): DQ9 (36 teeth assumed), the overspeed limit
  (110 % of the no-load speed) and the 2250 rpm no-load speed.
- [Ops: engine 2 I/O](ops-s60-io.md): the not-isolable pairs, which the audited model separates.

Corrected after this slice, in the synchronisation pass of the shared documents:
`docs/validation.md` (Series 60 roles), which gave the premium split's basis as
forged-steel pistons and closed-end rods, and the shared design documents, which described
the Series 60 turbocharger as scaled.

## 11. Post-audit physics fixes (`E9` turbine BSR and `D3` compression ratio)

Two composition defects introduced when pairing the Garrett GT4294 map onto the Series 60
parameter set were corrected after the audit:

1. **Radial-turbine efficiency parabola (`E9`).** Replacing the scaled LiU compressor and
   turbine maps with the Garrett GT4294 map had left LiU Diesel 2's optimum blade-speed ratio
   polynomial (`0.82–0.87`) and Form Z upper zero (`r0 = 1.55`) attached to the Garrett
   turbine, collapsing turbine efficiency at low blade-speed ratio. `E9` now uses the
   standard radial-turbine literature values `BSR_opt = 1/√2 ≈ 0.707` and `r0 = 2.0`
   [src:winkler-2008-kth-lic-transient-simulations-hd-diesel-turbine p.20]
   [src:leufven-2013-liu-diss-1516-centrifugal-compressors p.45]
   [src:leufven-2013-liu-diss-1516-centrifugal-compressors p.47].
2. **M915A3 compression ratio (`D3`).** The audit's own parts trail (`23524596 -> R23532554 =
   23532562`) established `16.5:1` for the M915A3 floating-pin cylinder kit
   [src:army-tm-9-2320-302-24p-m915a3-repair-parts p.45]
   [src:ddc-6se483-series-60-service-manual-2004 p.374]; `D3` is now set to `16.5` (range
   `15.0–16.5`).

3. **Unified heavy-duty Chen–Flynn friction slopes (`A37`, `D6`).** Replacing the 3 L Torino
   negative-curvature slopes with the heavy-duty diesel Chen–Flynn correlation (`a_p = 0.005`,
   `a_c = 16 200 Pa s/m`, `a_cc = 0` [src:larsen-2015-dtu-machinery-systems-large-ships p.76])
   with `D6 = −130 kPa` (range `−160` to `−100 kPa`) keeps rated friction share at `7.8 %`
   (`27.11 kW` at 2100 rpm).

After recalibration (including the bounded `wall_exponent <= 0.8` relative least-squares
wall-heat fit across full-load and part-load states):

- `η_cal` moves strictly inside its physical bound `(0, 1]` at every calibration speed:
  `0.983` (2100 rpm), `0.990` (1800 rpm), `0.948` (1200 rpm) (was `1.013–1.049`).
- Predicted boost is `286.3 / 282.1 / 220.5 kPa` abs (`p_max = 151.2 / 150.0 / 125.1 bar`),
  and the 1200 rpm smoke-limit margin rises from `1.015` to `1.282`.
- All **25 of 25** held-out standard-power ratings pass (torque `−1.21 %` to `+1.53 %`,
  BSFC `−1.51 %` to `+1.22 %`).
