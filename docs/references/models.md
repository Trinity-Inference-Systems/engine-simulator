# Published diesel engine models

Survey of model families usable for the engine plant, with what each publishes (equations, parameter values, validation data) and which engine it describes. Registry ids are given where a model concerns a registry engine. Every source has a record under `sources/records/`.

Legend: **Params** = numeric parameter values published (yes / names only / no). **Data** = measured validation data published (yes / plots only / no).

## 1. Mean-value air-path models (manifolds, turbocharger, EGR, VGT, wastegate, intercooler)

### 1.1 LiU Diesel 2: Scania 13 L, wastegate and throttle (`scania-dc13`)

- **Covers:** four states (pressure after compressor, intake manifold pressure, exhaust manifold pressure, turbo speed) and inputs fuel per cycle, throttle and wastegate, with engine speed as an external input [src:liu-ekberg-2018-sne-open-mvem-hd-diesel p.2-3]. Isothermal filling and emptying control volumes, a compressible-restriction throttle, volumetric-efficiency cylinder flow, torque split into IMEP, PMEP and FMEP (FMEP is a polynomial in fuel and speed), an exhaust temperature model built on the ideal cycle plus a manifold heat-loss term, a square-root turbine flow model with speed-dependent coefficients, a turbine efficiency model based on blade speed ratio, and the LiU CPgui compressor model [src:liu-ekberg-2018-sne-open-mvem-hd-diesel p.3-6].
- **Engine:** "13 liter CI inline 6 cylinder Scania engine" [src:liu-ekberg-2018-sne-open-mvem-hd-diesel p.1]. The poster gives 12.7 L [src:liu-diesel2-poster-2018], and the code header gives "2450 Nm, 450 bhp" [src:liu-diesel2-software-2018]. The DC13 generation and rating code are not named. EGR is not modelled.
- **Params:** names and fit errors are in the paper (Tables 2-7). The numeric values ship in `ice_param.mat` inside the LGPL package [src:liu-diesel2-software-2018].
- **Validation:** fitted to six datasets: A, 235 stationary points with 24 signals; B, GT-Power simulation; C, a compressor map; D, a turbine map; E, 69,598 dynamic samples; F, throttle area. Errors for the complete model: p_im 1.89 % and torque 1.81 % mean relative error, plus a dynamic validation plot [src:liu-ekberg-2018-sne-open-mvem-hd-diesel p.2, p.5, p.7]. **Data:** plots only; the measurements are not released.
- **Use:** the closest open, parameterised model of a registry engine. Its outputs include constraint signals (torque limit by speed band, smoke limiter λ_min, minimum turbine efficiency) [src:liu-diesel2-software-2018].

### 1.2 LiU Diesel: heavy-duty diesel with EGR and VGT (Wahlström & Eriksson 2011)

- **Covers:** a mean-value model with VGT and EGR, parameterised by optimisation to capture non-minimum-phase behaviour, overshoot and sign reversal in VGT steps [src:liu-tcdi-egr-vgt-software-2011]. An earlier three-state version (p_im, p_em, n_t) with PID control of λ, EGR fraction and turbo speed was run on the ETC [src:wahlstrom-2005-ifac-pid-egr-vgt].
- **Engine:** six-cylinder heavy-duty diesel. The package does not name the maker. The 2005 paper has a co-author from Scania CV AB [src:wahlstrom-2005-ifac-pid-egr-vgt]. The engine model is not confirmed, so the record is not tied to `scania-dc13`.
- **Params:** yes. `parameterData.mat` holds the complete set and runs in Simulink, LGPL v3 [src:liu-tcdi-egr-vgt-software-2011].
- **Validation:** described in the journal paper, which could not be opened (DiVA blocked, publisher paywalled) [src:wahlstrom-eriksson-2011-vgt-egr-mvem]. **Data:** no.
- **Use:** template for the EGR/VGT air path of EGR-equipped registry engines (X15, B6.7, PSD 6.7, Duramax), with parameters re-fitted to each.

### 1.3 Component-model methodology (Eriksson 2007)

- Reviews compressor flow, compressor efficiency and turbine flow models and adds new ones; applied to DI engines with VGT and EGR. Open access, but only the abstract could be read (PDF HTTP 403) [src:eriksson-2007-ogst-turbocharged-si-di]. The LiU-ICE model uses the same structure [src:liu-ice-diagnostic-competition-2027].

### 1.4 Other LiU open models

- **LiU-D-El:** two validated models of a turbocharged diesel-electric powertrain, with parameter files [src:liu-d-el-software-2014].
- **TruckBenchmarkModel:** a heavy truck with an EGR/VGT diesel. **Modelica-MVEMLib:** a Modelica MVEM library. **psPack:** cylinder thermodynamics. **Fault Diagnosis Toolbox:** Python and Matlab [src:liu-vehsys-software-index]. None of these individual pages was opened.

### 1.5 Marine two-stroke mean-value and zero-dimensional models (`manbw-2stroke`)

| Model | Engine | Type | Params | Data | Source |
|---|---|---|---|---|---|
| Llamas & Eriksson 2016 | MAN 4T50ME-X test engine, 7080 kW at 123 rpm, EGR and cylinder bypass | 13-state MVEM with O2/CO2/H2O/SO2 fractions in the receivers | names; compressor model 15+4 parameters | plots; 30 + 24 stationary points | [src:llamas-eriksson-2016-marine-two-stroke-egr-mvem p.1-2] |
| Guan, Theotokatos & Chen 2015 | MAN B&W 7K98MC, three turbochargers | modular 0D crank-angle model (one-zone closed cycle, two-zone scavenging) | engine parameters in Table 1 | shop-trial comparison | [src:guan-theotokatos-2015-two-stroke-0d-tc-cutout] |
| Ghaemi 2021 | MAN B&W 8S65ME-C8 | seven-state mean-value model parameterised from the public project guide only | yes (procedure) | project-guide points | [src:ghaemi-2021-marine-diesel-model-public-data] |
| Sui et al. 2022 | benchmark tanker engine; references point to S35ME-B9 (ME-B) | mean-value first-principle parametric model with two-zone scavenging, coupled to a propulsion model | names | plots | [src:sui-2022-mvfpp-two-stroke-propulsion] |

Ghaemi's method uses only project-guide data, and MAN's CEAS tool produces derated capacities, heat rates and exhaust flows [src:everllence-list-of-capacities-ceas]. Together they give a reproducible two-stroke parameter path that needs no proprietary test data.

## 2. Turbocharger map handling

- **LiU CPgui:** fits a control-oriented compressor model to any SAE-format map and extrapolates outside the measured area, including a Moore-Greitzer surge block. LGPL [src:liu-cpgui-compressor-toolbox]. The Scania 13 L model uses it [src:liu-ekberg-2018-sne-open-mvem-hd-diesel p.6].
- **Super-ellipse speed lines** (Leufvén & Eriksson 2014) extrapolate flow below the slowest measured speed line and below a pressure ratio of 1. **Euler-equation efficiency** (Martin et al. 2009): the enthalpy rise is linear in mass flow at fixed speed, which gives 4 parameters. Both are restated with equations in [src:llamas-eriksson-2016-marine-two-stroke-egr-mvem p.2]. The original papers were not opened.
- **Turbine:** square-root flow law with speed-dependent coefficients, and efficiency quadratic in blade speed ratio with a speed-dependent optimum [src:liu-ekberg-2018-sne-open-mvem-hd-diesel p.5-6].
- **1D wave-action code:** OpenWAM includes compressor, turbine stator/rotor and wastegate boundary conditions [src:openwam-cmt-upv-github].

## 3. Crank-angle and zero-dimensional combustion (Wiebe, heat release)

- **Single and double Wiebe:** the review by Ghojel 2010 is paywalled and was not opened [src:ghojel-2010-wiebe-review]. Lebedevas et al. 2023 give a single-phase Wiebe (m, φ_z) with Woschni's part-load corrections on an **Audi/VW 1Z 1.9 TDI** (66 kW at 4000 rpm, EGR disabled) and identify m and φ_z from exhaust temperature within 3-4 % of indicator-diagram values [src:lebedevas-2023-wiebe-identification-1z-tdi]. This is the only open combustion-parameter source found for `vw-tdi19`. The same paper reviews double-Wiebe accuracy on other engines (errors 0.06-4.15 %) [src:lebedevas-2023-wiebe-identification-1z-tdi §1].
- **Modified multi-Wiebe:** each stage is parameterised by its centre point θ50 and form factor m and calibrated by backward-stepwise recursion against measured heat release on a single-cylinder diesel, 15-100 % load [src:zhu-2022-modified-multi-wiebe].
- **Accumulated-fuel-mass heat release (Politecnico di Torino):** a low-throughput model that predicts heat release, cylinder pressure, PMEP, FMEP and exhaust manifold temperature from injection data. It publishes numeric correlations for one 3 L engine: FMEP = -0.2679 + 6.177·10⁻⁴ n - 5.164·10⁻⁸ n² + 0.00584 PFP [bar], and T_exh = 1.6205 T_EVO^0.7501 n^0.1207. The authors state that only the leading coefficient is engine-dependent; checked against an 11 L engine. Cylinder pressure is reconstructed to 1-2.5 bar RMSE from BMEP and T_exh only [src:finesso-2025-heat-release-from-testbed-data §3.1, §4].
- **Three-phase (premix/diffusion/tail) burn function** as implemented in WAVE [src:tadros-2025-chen-flynn-friction-marine-df §3.2].
- **Fault-injection 0D model:** the 3500-DEFault dataset was generated by a 0D thermodynamic and torsional model of a six-cylinder diesel at 2500 rpm [src:pestana-2020-3500-default-dataset]. Model equations were not found in the dataset page.

## 4. In-cylinder heat transfer (Woschni, Hohenberg)

- **Woschni 1967:** original SAE 670931, paywalled, not opened [src:woschni-1967-sae-670931]. Open restatement: Nu = 0.035 Re^0.8, characteristic velocity 6.18·U_piston for gas exchange and 2.28·U_piston for compression, plus a combustion term in (p - p_motored) scaled by the reference state [src:csu-woschni-heat-transfer-notes]. Used in WAVE models [src:tadros-2025-chen-flynn-friction-marine-df Eq. 7] and for Wiebe part-load scaling [src:lebedevas-2023-wiebe-identification-1z-tdi].
- **Hohenberg 1979 (SAE 790825):** not found in an open source. Searched SAE, MDPI and Frontiers listings; no document was opened.
- **Lumped alternative:** the Torino model represents wall heat as one calibrated quantity per cycle, Q_ht,glob [src:finesso-2025-heat-release-from-testbed-data §3.1]. This is sufficient for a mean-value plant when only exhaust temperature and BMEP are validated.

## 5. Friction (Chen-Flynn and others)

- **Chen-Flynn form:** FMEP = A + B·p_max + C·c_m + Q·c_m², averaged over cylinders [src:tadros-2025-chen-flynn-friction-marine-df Eq. 4]. Tadros fits the coefficients by simulation for a MAN D2862 marine V12, so there is no measured friction. The original SAE 650733 was not opened (not found open).
- **Engine-specific fitted form with numbers:** the Torino 3 L correlation above [src:finesso-2025-heat-release-from-testbed-data Eq. 16].
- **Mean-value FMEP polynomial in fuel and speed:** Scania 13 L, values in the code [src:liu-ekberg-2018-sne-open-mvem-hd-diesel Eq. 20] [src:liu-diesel2-software-2018].
- **Component-level friction:** GT-Suite cranktrain model (rings, skirts, bearings, mixed lubrication, oil thermal model) validated against strip tests of a Volvo MD13 Euro 4. Gives the friction breakdown and its dependence on oil temperature [src:krishnan-2014-chalmers-friction-strip-test]. Relevant to wear and oil-degradation effects.

## 6. Exhaust temperature and energy balance

- **Exhaust gas temperature:** ideal-cycle model with a non-ideality factor η_sc, plus an exponential manifold heat-loss model (Eriksson 2002), fitted to 5.2 K mean error [src:liu-ekberg-2018-sne-open-mvem-hd-diesel Eq. 21-22, Table 2].
- **Mixing of turbine and wastegate flows** after the turbine [src:liu-diesel2-software-2018].
- **Cooling and heat rejection (marine):** CEAS gives cooler heat and exhaust amounts for any SMCR [src:everllence-list-of-capacities-ceas].

## 7. Aftertreatment thermal, pressure-drop and conversion models

- **2D SCR-on-DPF model (SCR-F) with 1D DOC and SCR:** predicts 2D temperature, PM and NH3 storage, filtration efficiency, pressure drop, and NO/NO2/NH3 outlet concentrations. Includes an Extended Kalman filter estimator built on pressure-drop, thermocouple and NOx-sensor inputs. Calibrated on a **2013 Cummins ISB** test-cell engine (`cummins-b67`) [src:chundru-2019-mtu-scrf-2d-model]. Open dissertation. Parameter tables were not checked in this pass.
- **Multi-zone catalysed DPF (CPF) model + Kalman estimator for ECU use:** 2007 Cummins ISL 8.9 L; calibrated on 18 runs with passive and active regeneration and ULSD/B10/B20; maximum temperature RMS error 5 °C [src:mahadevan-2017-mtu-cpf-model-ekf]. The ISL is not a registry engine, but the structure transfers to any DOC + DPF line.
- **1D DOC (CO, HC, NO kinetics) + DPF pressure drop in GT-SUITE:** Volvo Penta D13, PLM and NRTC cycles. Notes that an unknown initial soot load limits pressure-drop accuracy [src:almqvist-2017-chalmers-doc-dpf-1d].
- OpenWAM has a concentric-pipe DPF element [src:openwam-cmt-upv-github].

## 8. Emissions trend models (NOx)

- **Engine-out NOx observers** (fraction estimator, delayed Kalman filter, unknown-input observers, extended state) fuse a semi-physical or radial-basis NOx model with the slow NOx sensor on Volvo truck engines [src:eriksson-hessleryd-2018-chalmers-nox-observer]. This bears directly on separating sensor faults from engine faults.
- O2 and burned-gas fractions as model states (a prerequisite for NOx trends under EGR) in the marine MVEM [src:llamas-eriksson-2016-marine-two-stroke-egr-mvem p.2].
- Physics-based NOx models (Asprion et al. 2013; Ericson et al. 2006): not found open (Elsevier and SAE paywalls; only listings seen).

## 9. Diagnosis-oriented models

- **LiU-ICE:** an air-path model with 94 equations and 14 differential constraints, without parameters, in the Fault Diagnosis Toolbox. Measured data cover multiplicative sensor faults and an intake leak [src:jung-2024-liu-ice-benchmark] [src:liu-ice-diagnostic-competition-2027]. The engine is spark-ignited (throttle, wastegate, stoichiometric control), so it is a methods benchmark, not a diesel plant.

## 10. Open simulation code

| Code | Scope | Licence | Source |
|---|---|---|---|
| LiU Diesel 2 (Matlab) | MVEM, Scania 13 L, constraints for optimal control | LGPL v3+ | [src:liu-diesel2-software-2018] |
| LiU Diesel (Simulink) | MVEM with EGR and VGT | LGPL v3 | [src:liu-tcdi-egr-vgt-software-2011] |
| LiU CPgui | compressor map fitting and extrapolation | LGPL | [src:liu-cpgui-compressor-toolbox] |
| LiU-D-El | diesel-electric powertrain MVEM | LGPL | [src:liu-d-el-software-2014] |
| OpenWAM (C++) | 1D gas dynamics: pipes, valves, turbo, DPF, controllers | not stated on the page read | [src:openwam-cmt-upv-github] |
| VECTO (C#) | EU HD vehicle simulator; engine handled as a fuel map | EUPL 1.2 | [src:vecto-source-github-mirror] |
| EPA GEM | US HD vehicle compliance simulator | public (US Gov) | [src:epa-gem-hd-vehicle-model-page] |

## Shortlist: models to reproduce first

1. **LiU Diesel 2** (Scania 13 L MVEM) [src:liu-ekberg-2018-sne-open-mvem-hd-diesel] [src:liu-diesel2-software-2018]. It is the only open model of a registry engine that ships a complete parameter file under an open licence, has published error figures, and is differentiable with explicit physical constraints. Reproducing its steady-state errors (Table 7) verifies the plant integrator and thermodynamic conventions in one step.
2. **LiU Diesel EGR/VGT** [src:liu-tcdi-egr-vgt-software-2011]. It adds the EGR loop and VGT that most registry on-highway engines need. The parameter file is complete, and the documented VGT step responses (non-minimum phase, sign reversal) serve as a regression test for the air path.
3. **Compressor and turbine map handling** from LiU CPgui and the Leufvén/Martin formulations [src:liu-cpgui-compressor-toolbox] [src:llamas-eriksson-2016-marine-two-stroke-egr-mvem]. Every engine needs extrapolation below the mapped speed lines (idle, low load, cut-out). Without it the simulator cannot cover low-load and start transients.
4. **Accumulated-fuel-mass heat release with Chen-Flynn FMEP and the T_exh correlation** [src:finesso-2025-heat-release-from-testbed-data]. It gives crank-angle pressure for in-cylinder fault signatures (misfire, injector drift, compression loss) from routine testbed data. Its numeric FMEP and T_exh correlations are a starting point, and it is calibrated from BMEP and T_exh, which registry-engine data sheets often provide.
5. **2D SCR-F / DOC / SCR model of the Cummins 2013 ISB** [src:chundru-2019-mtu-scrf-2d-model]. It is the only open aftertreatment model calibrated on a registry engine, includes an EKF on the sensors a real ECU uses, and is needed for DPF loading, regeneration and maintenance-window studies.
6. **Marine two-stroke MVEM** (Llamas & Eriksson, with the Ghaemi project-guide parameterisation) [src:llamas-eriksson-2016-marine-two-stroke-egr-mvem] [src:ghaemi-2021-marine-diesel-model-public-data]. Needed only if `manbw-2stroke` is selected.

## Gaps

- No open, parameterised model with released measurement data was found for any registry engine. LiU Diesel 2 releases parameters but not data.
- Hohenberg, the original Chen-Flynn paper, the Wiebe review, and NOx physics models (Asprion, Ericson) are paywalled or were not found open.
- The Wahlström & Eriksson 2011 full text and its engine identity could not be verified.
