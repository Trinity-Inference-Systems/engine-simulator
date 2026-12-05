# Wear, degradation, reliability and maintenance optimisation

Survey for the wear and degradation layer and the maintenance optimiser. For each mechanism the survey lists published models (equation, parameters with values and units, validity range, the engine class they were fitted on), the signatures the simulator must reproduce in sensors and oil analysis, and published rates under different duty cycles. Section 2 tabulates OEM used-oil limits, section 3 the reliability data, section 4 the maintenance-optimisation methods, and section 5 gives the recommended model per mechanism and what is missing.

Every source has a record under `sources/records/`. Values are given in the units the source prints; `[src:<id> p.N]` uses the file page index. A value that applies to one registry variant is marked with its variant id. Nothing here is a fact file entry; engine-specific values still have to be extracted into `data/engines/<engine>/facts/` with quotes.

Registry relevance at a glance:

| Mechanism | `deere-4045-hf285-t3` | `deere-4045-it4-below-130kw` | `ddc-s60-12.7-ddec4` | `navistar-dt466-epa04` |
|---|---|---|---|---|
| EGR cooler fouling | no EGR | yes | no EGR | yes |
| DPF soot and ash | no DPF | yes | no DPF | no DPF |
| Injector deposits | HP3 common rail | common rail | unit injectors | oil-actuated (HEUI) injectors |
| Oil shear by fuel system | no | no | no | yes: oil-actuated injection [src:navistar-ik1200776-understanding-used-oil-analysis-2014 p.4] |

## 1. Mechanisms

### 1.1 Oil degradation

**Fuel dilution and viscosity.**
- *Mixing model:* the logarithmic (Arrhenius) blending rule ln η_mix = x₁ ln η₁ + x₂ ln η₂, with x the fractions of oil and fuel [src:taylor-2021-lubricants-fuel-lubricant-interactions p.4, Eq. 1]. It needs only the viscosities of new oil and fuel. Taylor's review reports dilution of up to 10 % in short-trip driving [src:taylor-2021-lubricants-fuel-lubricant-interactions p.3]; those data are from passenger cars.
- *Used-oil correction:* Chybowski et al. fit polynomials in fuel mass fraction C (0-20 % m/m) to fresh-oil properties and shift them by a constant for used oil. For flash point the constant is K₁ = −16 °C [src:chybowski-2024-energies-fuel-dilution-oil-model p.8, Eq. 8]. The oil is a marine engine oil; the coefficients are oil-specific.
- *Signatures:* falling kinematic viscosity at 100 °C, a rising sump level (Deere: "A rising oil level may indicate fuel dilution" [src:deere-omrg37407-powertech-e-operators-manual-2018 p.31]), and a lower flash point. Navistar makes viscosity, not measured fuel dilution, the primary indicator because the dilution test is inaccurate [src:navistar-ik1200776-understanding-used-oil-analysis-2014 p.2]. In engines with oil-actuated injectors (the DT466 family) viscosity also falls by shear, independent of fuel dilution [src:navistar-ik1200776-understanding-used-oil-analysis-2014 p.4]. The DT466 oil model therefore needs a shear-loss term besides dilution.

**Soot loading.**
- *Data:* Agocs et al. generated sooted oil on an engine dynamometer with no fresh-oil top-up. The final oil held about 7.8 m% soot, in line with up to 7.5 m% reported for heavy-duty extended drains [src:agocs-2024-lubricants-soot-oil-condition p.9]. Tribometer wear rose with soot content, although ZDDP levels stayed high. Soot is removed from the oil only at drains, so a mass balance (soot into the oil via blow-by, minus losses through oil consumption) driven by the plant's engine-out soot is the natural model. No open paper with a fitted blow-by-to-oil soot transfer coefficient was found.
- *Signatures:* soot by TGA or FTIR (OEM limits are in §2), viscosity rise, and valve-train wear.

**TBN depletion, oxidation, nitration.**
- No open quantitative model was found. Two 1988 *Tribology International* papers on TBN depletion modelling exist but are paywalled; only their listings were seen. Jardine's diesel-engine PHM paper is also paywalled [src:jardine-1989-qrei-phm-diesel-engine-failure-data].
- *Field data:* urban buses (Volvo B7L among them) show TBN, viscosity, soot and wear metals sampled every 10,000-20,000 km of oil life [src:raposo-2019-actuators-urban-bus-oil-condition-prediction p.7]. Deere publishes FTIR oxidation, nitration and sulfation bands (abs/cm) and a table of expected engine-oil viscosity versus hours, in which viscosity is lowest at 125 h [src:deere-cf-wear-metals-contaminants-reference-guidelines-2012].
- *Fuel sulfur:* Caterpillar requires new-oil TBN of at least 20 times the fuel sulfur level for 1990-and-older precombustion-chamber engines [src:cat-sebu6250-32-machine-fluids-recommendations-2023 p.74]. This is the only published scaling between fuel sulfur and TBN found. The Navistar limits assume new oil of TBN 10 or higher [src:navistar-ik1200776-understanding-used-oil-analysis-2014 p.2].

### 1.2 Ring and liner wear, blow-by and oil consumption

- **Wear law:** liner wear is linear after run-in, with constant intensity w = (W₂ − W₁)/t. Life is t_lim = (W_lim − W₁)/w + t₀ [src:koszalka-2011-ein-prc-durability-prediction p.3-4, Eqs. 1-2]. The wear limit W_lim is the wear at which a labyrinth ring-pack gas-flow model (volumes between the rings joined by gap and side-clearance orifices, isentropic choked and subcritical flow, ring axial dynamics) predicts that blow-by reaches its limit [src:koszalka-2011-ein-prc-durability-prediction p.2-3].
- **Parameters (6.8 L six-cylinder truck diesel, 110 kW at 2800 rpm, wet cast-iron liners, 110 mm bore, 120 mm stroke, five trucks of 12 t GVW, about 10,000 km per month, CE/SF 15W-40 oil)** [src:koszalka-2011-ein-prc-durability-prediction p.4]:
  - Liner wear intensity at the top-ring TDC position (20 mm from the head face): 6.1 and 7.0 µm per 10,000 km (parallel and perpendicular to the crank axis) over 0-50,000 km, falling to 1.1 and 1.6 µm per 10,000 km after run-in [src:koszalka-2007-kones-cylinder-liner-wear-profile p.3]. Top-of-liner wear is about twice the mid-stroke wear.
  - Blow-by against mileage x in km, linear regressions after 40,000 km: idle 25.3341 + 5.8403·10⁻⁵ x dm³/min [src:koszalka-2010-kones-combustion-chamber-tightness p.4]; full load at 2200 rpm 27.0343 + 9.6303·10⁻⁵ x dm³/min [src:koszalka-2010-kones-combustion-chamber-tightness p.5]. From 40,000 to 440,000 km peak compression pressure fell 13 % and full-load blow-by rose 125 % [src:koszalka-2010-kones-combustion-chamber-tightness p.1].
  - Simulated blow-by rose 22 % from 50,000 to 150,000 km, matching measurement. A limit of 2.5 times the run-in blow-by, taken from retired engines, gives a life of over 620,000 km; engines of this type actually reached 500,000-800,000 km [src:koszalka-2011-ein-prc-durability-prediction p.4-5].
- **Dust acceleration:** abrasive wear is caused mostly by grains of 5-20 µm [src:dziubak-2022-energies-inlet-dust-engine-wear p.1]. Wear grows exponentially with dust concentration: at 20-30 mg/m³ it is about 1000 times that at 1-2 mg/m³ [src:dziubak-2022-energies-inlet-dust-engine-wear p.19]. One cited engine lasted 7000 h at 0.2 mg/m³ and about 2000 h at three times the aspirated dust mass [src:dziubak-2022-energies-inlet-dust-engine-wear p.20]. This gives a duty-cycle multiplier on w through air-filter efficiency and ambient dust (§1.11).
- **Signatures:** crankcase blow-by flow; peak compression pressure and leak-down [src:koszalka-2010-kones-combustion-chamber-tightness p.1]; Fe (liners), Cr (rings) and Al (pistons) in oil [src:deere-cf-wear-metals-contaminants-reference-guidelines-2012]; oil consumption. Detroit's Series 60 guideline (Figure 11) grades consumption as normal at 700-1500 miles per quart, slightly high at 500-700, high at 300-500, and service recommended below 300 [src:ddc-svc-man-0039-series-60-on-highway-operators-guide-2006 p.68].

### 1.3 Bearing wear

- No open crank-bearing wear model with fitted parameters was found. The component friction model of Krishnan (GT-Suite: journal bearings with mixed lubrication and an oil thermal model) gives the film and friction state [src:krishnan-2014-chalmers-friction-strip-test]. An Archard law V = kPx/h (form and k values as in §1.4) would then carry it to wear volume, but k for engine bearing alloys is not published in the sources found.
- **Signatures:** Pb, Sn and Cu together in the oil indicate bearing wear. Cu alone indicates oil-cooler leaching. Pb above 10 ppm in engines indicates some bearing wear, and low TBN or high sulfation correlates with high Pb [src:deere-cf-wear-metals-contaminants-reference-guidelines-2012]. The OEM Cu and Pb limits are in §2. New-engine copper from brazed oil coolers reaches 250-400 ppm in MaxxForce 11/13/15 [src:navistar-ik1200776-understanding-used-oil-analysis-2014 p.1] and 500 ppm in DD13/15/16 [src:ddc-svc-bro-0001-lubricating-oil-fuel-filters-2021 p.17] without damage, so a Cu-only rise early in life must not be treated as bearing wear.
- Rolling-element bearings (turbochargers with ball bearings, accessories): the NSWC-11 chapter 7 L10-based failure-rate model [src:nswc-11-handbook-reliability-prediction-mechanical-equipment-2011].

### 1.4 Valve recession and lash change

- **Model (Lewis, Dwyer-Joyce, Slatter, Brooks 2004):**
  - Sliding wear follows Archard, V = kP_c x/h [src:lewis-2004-valve-recession-predictive-model p.7, Eq. 1]. The seat load is P_c = p_p π R_v² / ((1+μ) sin θ_v), and the mean load is taken as P_c/2 [src:lewis-2004-valve-recession-predictive-model p.7-8, Eq. 2]. Slip δ is proportional to P_c, and the sliding distance is δN.
  - Impact wear follows W = K N eⁿ with impact energy e = mv²/2, where v is the closing velocity at the current clearance [src:lewis-2004-valve-recession-predictive-model p.8, Eq. 3].
  - Total wear is V = (kP̄Nδ/h + K N eⁿ)(A_i/A)^j [src:lewis-2004-valve-recession-predictive-model p.9, Eq. 4]. It is converted to recession r through the seat geometry (Eq. 5), and the clearance is updated as c = c_i − r at each step [src:lewis-2004-valve-recession-predictive-model p.10].
- **Parameters (Ford 1.8 L diesel inlet valve)** [src:lewis-2004-valve-recession-predictive-model p.13, Table 1]:

  | Input | Cast seat | Sintered seat |
  |---|---|---|
  | k | 5×10⁻⁵ | 5×10⁻⁵ |
  | K | 5.3×10⁻¹⁴ | 3.5×10⁻¹⁴ |
  | n | 1 | 0.3 |
  | j | 10 | 6 |

  Common inputs for both seats: w_i 2 mm, R_i 16.85 mm, A_i 211.7 mm², R_v 18 mm, θ_v 45°, μ 0.1, seat hardness 490 Hv, p_p 13 MPa, P̄ 8053 N, δ 5.24 µm, closing velocity 288 mm/s.
- **Validity:** bench rigs and engine tests up to about 140 h, with recession up to about 0.3 mm. Impact accounted for about 70 % of the wear [src:lewis-2004-valve-recession-predictive-model p.12]. The model has not been checked against heavy-duty valves; for the registry engines K, n and j would have to be re-identified.
- **Lash signature:** recession closes the valve clearance (c = c_i − r). The observable is a lash reading below specification at adjustment. Late in the trend it causes leakage, a compression loss and a rising exhaust temperature. OEM check intervals: Deere 4045 PowerTech E every 2000 h or 24 months [src:deere-omrg37407-powertech-e-operators-manual-2018 p.91]. Series 60: an initial valve lash and injector-height adjustment at 60,000 miles or 24 months, then only as required [src:ddc-svc-man-0039-series-60-on-highway-operators-guide-2006 p.84].

### 1.5 Injector deposits and nozzle wear

- **Data:** the CEC F-098 (DW10B) test uses a Peugeot DW10B Euro 4 common-rail engine, fouling-sensitised injectors, zinc as a fuel pro-foulant and a high-load cycle; fouling is measured as power loss [src:mcgilvery-imperial-diesel-injector-nozzle-deposits p.2]. Both tests examined lost at least 5 % power during the test cycle; one was a 32 h dirty-up [src:mcgilvery-imperial-diesel-injector-nozzle-deposits p.4]. Deposits are thicker at the nozzle-hole outlet.
- **Model:** a deposit-driven reduction of the nozzle flow coefficient (fuel delivered per energising time) is the simplest form consistent with the data: full-load torque falls, and the ECU's per-cylinder balance or fuel-quantity corrections rise. No open kinetic model of deposit growth with parameters was found. Nozzle erosion and wear (flow increase) was not found in any open source.
- The registry engines use other injector types: HP3 common rail (Deere Tier 3), unit injectors (Series 60) and oil-actuated injectors (DT466). The DW10B rates are light-duty, Zn-accelerated test rates, not field rates.

### 1.6 Turbocharger fouling and efficiency loss

- **Model:** fouling is represented as a scaling of the compressor or turbine efficiency map. Karamolegkou scaled the efficiency curves to 99.5-97.5 % of their original values (0.5-2.5 % drops) and ran a marine four-stroke model at 50, 75 and 100 % load [src:karamolegkou-2020-ntua-turbocharger-fouling-marine-diesel p.40].
- **Magnitudes (literature compiled there):**
  - Turbine efficiency recovered by cleaning: 1.6 % (nozzle ring), 0.8 % (blades) and 0.4 % (flow duct), about 2.8 % in total; 3 % in severe cases [src:karamolegkou-2020-ntua-turbocharger-fouling-marine-diesel p.29].
  - Compressor: 2.7 % in severe cases [src:karamolegkou-2020-ntua-turbocharger-fouling-marine-diesel p.30].
  - Under normal fouling a compressor needs about 12000 h to lose 10 % of its delivery pressure [src:karamolegkou-2020-ntua-turbocharger-fouling-marine-diesel p.28].

  These come from heavy-fuel marine practice. No on-highway or ULSD rate was found; compressor coking from crankcase-vent oil is described only in paywalled SAE papers.
- **Signatures:** lower boost at a given fuel and speed, higher exhaust manifold and turbine-inlet temperature, a shift in turbo speed, and on VGT engines (DT466 EPA04) a VGT position offset from the closed-loop boost controller.

### 1.7 Charge air cooler and EGR cooler fouling

- **EGR cooler model (Abarham, Hoard et al.):**
  - 1D tube model with bulk-gas mass, momentum and energy and a particle mass equation; deposition by Brownian diffusion plus thermophoresis (Talbot velocity V_th = −K_th (ν/T)∇T) [src:abarham-2011-deer-egr-cooler-thermophoretic-deposition p.5-7].
  - Deposit conductivity k = (1−φ)^1.5 k_solid + φ^0.25 k_fluid, with graphite solid, trapped EGR gas and porosity φ = 98 % [src:abarham-2011-deer-egr-cooler-thermophoretic-deposition p.8]. Model results are compared over a 3 h exposure [src:abarham-2011-deer-egr-cooler-thermophoretic-deposition p.14].
  - Field magnitude: 20-30 % loss of heat transfer and about twice the pressure drop; a cooler fouled in a 200 h engine test is shown [src:abarham-2011-deer-egr-cooler-thermophoretic-deposition p.4].
- **Operating-condition effects (ORNL):** in 20 coolers fouled in a five-factor design, inlet gas temperature dominated deposit thickness near the inlet, while flow rate and HC concentration dominated near the outlet. Mud-cracking and spallation limit growth [src:lance-2018-ijhmt-egr-cooler-fouling-operating-conditions]. Together with the stabilisation reported in the literature, this supports an asymptotic (saturating) fouling resistance in the plant rather than linear growth.
- **Signatures:** rising EGR-cooler outlet and intake manifold temperature at the same EGR rate, a larger EGR-valve opening for the same EGR flow, and higher NOx. Applies to `navistar-dt466-epa04` and `deere-4045-it4-below-130kw`.
- **Charge air cooler:** no open fouling model or rate was found (the ASME paper on CAC health assessment is paywalled). A related oil-analysis artefact: brazing flux from new charge air coolers puts K up to 300 ppm and Al up to 150 ppm into the oil during the first drains of DD engines; a simulated oil-analysis layer must not read this as a coolant leak [src:ddc-svc-bro-0001-lubricating-oil-fuel-filters-2021 p.17].

### 1.8 DPF soot loading, regeneration and ash

- **Pressure-drop model:** 1D wall-flow DPF (CMT-UPV): inlet and outlet channel conservation equations, wall flow through porous wall and particulate layer, and permeability k = f(ε)·d_c²·SCF with a Stokes-Cunningham slip correction [src:bermudez-2017-applsci-dpf-pm-distribution-pressure-drop p.3-4]. Clean-wall data for two filters: porosity 0.41, mean pore diameter 12.1 and 18.55 µm, permeability 2.49 and 5.85 ×10⁻¹³ m², 200 and 180 cpsi, wall thickness 0.31 and 0.46 mm [src:bermudez-2017-applsci-dpf-pm-distribution-pressure-drop p.5]. The data are from a 2.0 L Euro 4 passenger-car engine.
- **Regeneration and EKF models calibrated on Cummins ISL and ISB engines:** see [src:mahadevan-2017-mtu-cpf-model-ekf] and [src:chundru-2019-mtu-scrf-2d-model], surveyed in [models.md](models.md) §7. Neither file is stored, and their kinetic parameter tables were not extracted in this pass.
- **Ash:** ash is lubricant-additive residue. Precursors under 100 nm agglomerate to 1-10 µm in the filter, and ash distribution (wall cake versus end plug) depends on whether regeneration is passive (NO₂) or active (O₂). The MIT ash-loading rig simulates over 180K miles, with test ash levels of 0 and 30+ g/L [src:sappok-deer-dpf-ash-formation-regeneration p.8].
- **Model structure:** ash load = ∫ oil consumption × sulfated-ash fraction × capture efficiency. The oil-consumption term can come from the blow-by and consumption model in §1.2. The sulfated-ash fraction is bounded by the oil specification, for example 1.0 mass % for Cummins CES 20081 [src:cummins-3810340-engine-oil-analysis-recommendations-2009 p.2].
- **Cleaning intervals:** retrofit DPFs typically need ash cleaning every 6 to 12 months [src:epa-420-f-10-027-dpf-operation-maintenance p.2]. Cummins EPA 2017 B6.7 lists a DPF clean at 200K mi / 6500 h [src:cummins-5676397-epa21-md-maintenance-intervals] (record notes; file not stored).
- **Signatures:** DPF differential pressure against exhaust volume flow (soot raises its slope, ash raises its floor), regeneration frequency, and post-regeneration ΔP creeping up with ash. Applies to `deere-4045-it4-below-130kw` only.

### 1.9 Coolant degradation

- **Inhibitor depletion:** conventional (SLC) coolant loses nitrite and needs SCA top-ups; nitrite is the indicator of inhibitor concentration [src:ddc-svc-bro-0002-coolant-requirements-2020 p.10]. ELC inhibitors deplete "at a much slower rate" [src:ddc-svc-bro-0002-coolant-requirements-2020 p.7]. No published depletion rate constant was found, so the model can only be a first-order depletion between OEM test points. It would be calibrated so that coolant replaced at the OEM interval is still within range.
- **OEM ranges and intervals:**
  - Detroit requires a freeze point between −31 °C and −42 °C [src:ddc-svc-bro-0002-coolant-requirements-2020 p.7]. ELC tests for Series 40/50/60 fall every 100,000, 70,000 or 50,000 miles (or 1 year) for long haul, short haul and severe service [src:ddc-svc-bro-0002-coolant-requirements-2020 p.8]. ELC drain is at 600,000 miles or 4 years [src:ddc-svc-bro-0002-coolant-requirements-2020 p.10].
  - Deere Cool-Gard: nitrite 500-1500 ppm and pH 8.0-10.5. Cool-Gard II (nitrite-free): nitrite 10-20 ppm and pH 7.0-8.5 [src:deere-cf-wear-metals-contaminants-reference-guidelines-2012].
  - Deere 4045 PowerTech E: flush and refill every 2000 h or 24 months, extended to 3000 h or 36 months with Cool-Gard, or 5000 h or 60 months with annual testing and SCA replenishment [src:deere-omrg37407-powertech-e-operators-manual-2018 p.91].
- **Signatures:** nitrite or OAT strip level, freeze point, pH, and corrosion metals in coolant. In oil: Na and K (with B), the OEM coolant-leak markers in §2.

### 1.10 Air filter loading

- **Engine effect (turbocharged CI engine, 2800 rpm, full load):** raising the filter pressure drop from 2.3 to 12 kPa lowered the filling factor by 25.7 % and power by 7.16 % and raised specific fuel consumption by 8.49 %. Per kPa that is −2.65 % filling, −0.739 % power and +0.876 % bsfc [src:dziubak-2022-energies-air-filter-pressure-drop p.8-9]. Literature range for CI engines: 0.4-0.6 % power loss and 0.3-0.5 % bsfc rise per kPa. The permissible pressure-drop rise for a 3 % power loss is 4-7 kPa for truck engines [src:dziubak-2022-energies-air-filter-pressure-drop p.1].
- **Loading model:** for a two-stage (cyclone plus paper) filter, pressure drop against mileage was forecast best by a simple linear model [src:dziubak-2021-separations-two-stage-air-filter p.1]. Vehicle filter papers hold 220-250 g/m² of dust [src:dziubak-2021-separations-two-stage-air-filter p.7]. Pressure drop can then be driven by dust mass, ingested air volume × ambient concentration × efficiency.
- **Duty-cycle input, ambient dust:** 0.0004-0.1 g/m³ on highways [src:dziubak-2022-energies-inlet-dust-engine-wear p.4]; usually not above 2.5 g/m³ at the intake inlet even off-road [src:dziubak-2022-energies-inlet-dust-engine-wear p.5].
- **OEM trigger:** Deere replaces the primary element when the restriction indicator shows 625 mm (25 in) H₂O [src:deere-omrg37407-powertech-e-operators-manual-2018 p.91]. This is a condition-based interval the simulator can reproduce directly.
- **Signatures:** intake restriction (ΔP across the filter), lower MAF and boost at a given speed and fuel, and higher exhaust temperature. Si and Al rise in the oil only when the filter or its ducting leaks (§1.2).

## 2. OEM used-oil analysis limits

The OEMs give single-sample limits that call for an oil change or an investigation, not for teardown. Cummins says general wear-metal condemnation limits "are not possible" [src:cummins-3810340-engine-oil-analysis-recommendations-2009 p.18]. Navistar omits wear-metal limits [src:navistar-ik1200776-understanding-used-oil-analysis-2014 p.2]. Caterpillar's published fluids guide refers to "condemnation limits" without giving numbers; the S·O·S limits stay in the dealer program [src:cat-sebu6250-32-machine-fluids-recommendations-2023 p.112].

### 2.1 Detroit Diesel Series 60

| Characteristic (method) | Series 60 limit, 2004 manual Table 5-7 [src:ddc-6se483-series-60-service-manual-2004 p.1336] | Series 40/50/60 limit, 2021 Table 12 [src:ddc-svc-bro-0001-lubricating-oil-fuel-filters-2021 p.16] |
|---|---|---|
| Viscosity at 40 °C, max increase / decrease (D445) | 40.0 % / 15.0 % | — |
| Viscosity at 100 °C, min / max (D445) | — | 12.5 / 21.9 cSt (15W-40); 9.3 / 12.5 cSt (10W-30, 5W-30) |
| Soot, max | 1.5 mass % (E1131 or LEM) | 4.5 % (E1131), with approved oils |
| Pentane insolubles, max (D893) | 1.0 mass % | — |
| TBN, min | 1.0 (D4739) / 2.0 (D2896) | — |
| Water, max | 0.30 vol % (D1744) | 3,000 ppm (E203) |
| Fuel, max | 2.5 vol % (D3524) | 2.5 % (D7953) |
| Antifreeze / glycol | Neg. (D2982) | Negative (D7922) |
| Fe, max (D5185) | 150 ppm | 200 ppm |
| Cu, max (D5185) | 30 ppm | 30 ppm |
| Al, Si, Pb, max | — | 30 ppm each |
| Na, K, max (coolant leak) | — | 100 ppm, 150 ppm |

- The 2004 table applies to the 2004-era Series 60 that matches `ddc-s60-12.7-ddec4`. The 2021 table is the current Detroit publication; it covers Series 40/50/60 and differs in several limits (Fe, soot). Both say the limits depend on engine, application and oil.
- In 2021 the DD5-DD16 column differs from Series 60: fuel 7 %, Al, Si and Cu 50 ppm, Pb 10 ppm [src:ddc-svc-bro-0001-lubricating-oil-fuel-filters-2021 p.16].

### 2.2 Navistar (IK1200776, 2014)

Columns: Si, Na, K max (ppm, D5185); kinematic viscosity at 100 °C min / max (cSt, D445); water max (%, D1744); soot max (%, FTIR or TGA); TBN min (mgKOH/g, D4739) [src:navistar-ik1200776-understanding-used-oil-analysis-2014 p.2-4].

| Oil grade | Engine group | Level | Si | Na | K | Visc min | Visc max | H₂O | Soot | TBN |
|---|---|---|---|---|---|---|---|---|---|---|
| 10W-30, 5W-30 | All others, pre-2007 | abnormal | 20 | 40 | 50 | 10 | 14 | 0.2 | 4 | 3.5 |
| 10W-30, 5W-30 | All others, pre-2007 | critical | 30 | 100 | 150 | 9 | 15 | 0.5 | 5 | 3 |
| 10W-30, 5W-30 | MaxxForce 5, DT, 9, 10 | abnormal | 20 | 40 | 50 | 10 | 14 | 0.2 | 4 | 3.5 |
| 10W-30, 5W-30 | MaxxForce 5, DT, 9, 10 | critical | 30 | 100 | 150 | 9 | 15 | 0.5 | 5 | 3 |
| 15W-40, 5W-40 | All others, pre-2007 | abnormal | 20 | 40 | 50 | 12 | 16.5 | 0.2 | 4 | 3.5 |
| 15W-40, 5W-40 | All others, pre-2007 | critical | 30 | 100 | 150 | 11 | 17.5 | 0.5 | 5 | 3 |
| 15W-40, 5W-40 | MaxxForce 5, DT, 9, 10 | abnormal | 20 | 40 | 50 | 11 | 17 | 0.2 | 4 | 3.5 |
| 15W-40, 5W-40 | MaxxForce 5, DT, 9, 10 | critical | 30 | 100 | 150 | 10 | 18 | 0.5 | 5 | 3 |

- The "All others, pre-2007" rows cover `navistar-dt466-epa04` (2004-2006). The minimum viscosities carry footnote g: oil-actuated fuel systems shear the oil.
- Rows for the MaxxForce 7 and MaxxForce 11/13/15 are in the source. MaxxForce 11/13/15 allow 3 % soot at the abnormal level.

### 2.3 Cummins (Service Bulletin 3810340, 2009)

Table 3, "Oil Contamination Guidelines" [src:cummins-3810340-engine-oil-analysis-recommendations-2009 p.16]:

| Property (method) | Guideline |
|---|---|
| Viscosity change at 100 °C (D445) | ±1 SAE viscosity grade or 2.5 cSt from new oil |
| Fuel dilution | 5 percent |
| TBN (D4739) | 2.5 minimum, or half the new-oil value, or equal to TAN |
| Water (D95) | 0.5 percent maximum |
| Si, Na, B, K | increase over new oil of 15, 20, 25 and 20 ppm |
| Soot, CES 20078 / 20081 oils | 3.0 % (midrange B and C engines), 7.5 % (all other engines) |
| Soot, CES 20076 oils | 3.0 %, 6.3 % |
| Soot, CES 20075 oils | 1.5 %, 1.5 % |

### 2.4 John Deere (Construction and Forestry reference guidelines, July 2012)

Ranges at 250 h for "Small Deere Engines" [src:deere-cf-wear-metals-contaminants-reference-guidelines-2012]. The 4045 class is not named in the document, so whether a given model falls under "small" or "medium and large" has to be confirmed before use. The rendered text prints the headings "Normal, Abnormal, Critical" and "Lower Limits, Upper Limits" over four values per row. The reading below (Abnormal split into a lower and an upper band) is the layout that makes the Critical column a single "above" value. It must be confirmed on a page image before any fact is taken from it.

| Element | Normal | Abnormal, lower | Abnormal, upper | Critical |
|---|---|---|---|---|
| Fe (ppm) | 0-19 | 20-49 | 50-249 | above 250 |
| Cu (ppm) | 0-6 | 7-12 | 13-31 | above 32 |
| Pb (ppm) | 0-15 | 16-25 | 26-40 | above 40 |
| Al (ppm) | 0-9 | 10-19 | 20-69 | above 70 |
| Cr (ppm) | 0-5 | 6-10 | 11-15 | above 15 |
| Si after break-in (ppm) | 0-40 | 41-80 | 81-119 | above 120 |
| Fuel | below 1 % | 1-1.5 % | 1.6-2 % | above 2 % |
| Water | below 0.1 % | 0.1-0.2 % | 0.21-0.99 % | above 1.00 % |
| Soot | below 1.5 % | 1.5-2.9 % | 3-4.9 % | above 5 % |
| TBN with 15 ppm fuel (N / A / C only) | above 3 | below 3 | — | below 2 |

- The "Medium and Large Engines" (500 h) table has wider bands: Fe for Deere engines 0-15, 16-50, 51-179, above 180. Fuel has a separate row for the 13.5 L Tier 3 and the 13.5 L and 9.0 L iT4 engines. Viscosity must not fall more than 1.0 cSt below the expected value at the sample hour.
- Deere also states an allowable fuel limit of below 3 % of volume "unless otherwise noted by OEM".
- The record is not stored: the mirrors render the text with JavaScript, so the values were read from the rendered page and cannot be quote-verified. Any fact taken from it must be `verification = "none"`, confidence C or D.

### 2.5 Caterpillar

The SEBU6250-32 fluids guide requires S·O·S oil analysis for extended drains, high-sulfur fuel and biodiesel above B20 [src:cat-sebu6250-32-machine-fluids-recommendations-2023 p.112] but prints no numeric limits. No other open Cat document with limits was found.

### 2.6 OEM service intervals to compare against

| Item | Interval | Source |
|---|---|---|
| Deere 4045 PowerTech E Tier 3, oil and filter, Plus-50 oil, fuel S below 1000 ppm | 375 or 500 h by oil pan size (0.10-0.14 L/kW); "other oils" 250 h; at most 12 months; halve with biodiesel above B20 | [src:deere-omrg37407-powertech-e-operators-manual-2018 p.37] |
| Deere 4045 PowerTech E, standard service chart | oil and filter 500 h / 12 months; fuel filters 500 h; valve clearance and thermostats 2000 h / 24 months; air cleaner as required (625 mm H₂O) | [src:deere-omrg37407-powertech-e-operators-manual-2018 p.91] |
| Series 60 (pre-2007), oil drain | highway truck and motor coach 15,000 mi (22,500 mi with EGR and approved oils); city transit and stop-and-go 6,000 mi; fire and rescue 6,000 mi, 300 h or 1 year | [src:ddc-svc-bro-0001-lubricating-oil-fuel-filters-2021 p.19] [src:ddc-svc-man-0039-series-60-on-highway-operators-guide-2006 p.68] |
| Series 60, coolant (ELC) | test every 100,000, 70,000 or 50,000 mi / 1 yr by service class; drain 600,000 mi / 4 yr | [src:ddc-svc-bro-0002-coolant-requirements-2020 p.8, p.10] |
| Series 60, valve lash and injector height | initial at 60,000 mi / 24 months, then as required | [src:ddc-svc-man-0039-series-60-on-highway-operators-guide-2006 p.84] |
| DT466 EPA04 | not found in a stored document (the MaxxForce DT maintenance manual record has no stored file) | — |

Detroit defines its service classes by annual mileage and fuel economy: long haul is more than 60,000 mi per year at more than 6 mpg, short haul 30,000-60,000 mi at 5.1-5.9 mpg, and severe under 30,000 mi or under 5 mpg [src:ddc-svc-bro-0002-coolant-requirements-2020 p.8]. These classes are a ready-made duty-cycle axis for simulated rates.

## 3. Reliability data

| Source | Population | Model and parameters | Use |
|---|---|---|---|
| INL/EXT-21-65055 (NUREG/CR-6928 update) | US nuclear-plant emergency diesel generators, 2006-2020 | Fails to run, late term: 155 failures, gamma distribution, mean 1.18E-03 per h (5th percentile 3.90E-04, median 1.08E-03, 95th 2.31E-03). Fails to start: mean 2.22E-03 per demand. Fails to load and run, early: mean 3.31E-03 per h [src:inl-ext-21-65055-industry-average-component-performance-2020 p.33] | constant-rate random failures of a standby diesel; lower bound for non-wear failures |
| NSWC-11 handbook | US Navy mechanical parts | λ = λ_base × ∏ C_i; for example dynamic seal 22.8 and belt 40 failures per 10⁶ h before corrections [src:nswc-11-handbook-reliability-prediction-mechanical-equipment-2011 p.62, p.429] | priors for seals, belts, springs, pumps, filters, sensors |
| Koszałka 2011 | 6.8 L truck diesel | ring-pack-limited life over 620,000 km predicted; 500,000-800,000 km observed [src:koszalka-2011-ein-prc-durability-prediction p.5] | target overhaul life for the wear-out model |
| Bhardwaj et al. 2019 | Indian Railways diesel locomotive engine shed | two-parameter Weibull, β = 2.388926, η = 1973.121039 h, MTTF 1756.07 h [src:bhardwaj-2019-ijass-diesel-locomotive-engine-weibull p.4] | low weight: small sample in a statistics journal, failure mode not separated |
| Jardine et al. 1989 | Canadian Pacific Rail locomotive engines | overhaul about every four years; PHM on oil-analysis covariates [src:jardine-1989-qrei-phm-diesel-engine-failure-data] | paywalled; parameters not seen |
| B-life statements | Navistar and Cummins | B10 definition only, no figure for a registry engine [src:ttnews-2016-engine-b-life-rating] | none numeric |
| SCANIA Component X | Scania truck fleet | time-to-event labels for one anonymised component [src:kharazian-2025-scania-component-x-paper] | hazard and censoring structure, scaled values |

No published Weibull shape and scale parameters for individual components (turbocharger, injector, water pump, EGR cooler, bearings) of a registry engine or a close sibling were found in open literature. This is the largest data gap for the optimiser.

## 4. Maintenance optimisation methods

| Method | Decision rule and cost model | Inputs | Fits which mechanism | Source |
|---|---|---|---|---|
| Age replacement | minimise C_A(t₀) = (c + k·F(t₀)) / ∫₀^t₀ (1 − F(t)) dt; c = preventive cost, k = extra cost of a failure | lifetime distribution F, cost ratio | wear-out parts with no usable condition signal | [src:rausand-ntnu-ch9-optimization-of-replacement-intervals p.6-7] |
| Block replacement | minimise (c + k·W(t₀))/t₀, W = expected failures in (0, t₀) | renewal function W | fixed-calendar tasks: filters, coolant, belts | [src:rausand-ntnu-ch9-optimization-of-replacement-intervals p.15, p.17] |
| Weibull optimum | t₀ = h·MTTF with h a function of the shape α, tabulated in Example 9.10 | Weibull α, η, cost ratio | quick check of OEM fixed intervals | [src:rausand-ntnu-ch9-optimization-of-replacement-intervals p.19] |
| Condition-based, P-F interval | inspect at intervals shorter than the P-F interval; replace on a potential-failure indication | degradation signal and its P-F interval | oil drain, air filter restriction, DPF ΔP | [src:rausand-ntnu-ch9-optimization-of-replacement-intervals p.1] |
| Proportional hazards CBM | Weibull PHM h(t, Z) with oil-analysis covariates; replace when the hazard crosses an optimal threshold; the cost ratio sets the threshold (using CR = 3 when the true ratio is 5 cost about 6 % more) | failure and suspension histories with covariates | engine overhaul from oil analysis (Fe, Si, ...) | [src:wiseman-2001-jqme-haul-truck-wheel-motor-phm p.1] [src:jardine-1989-qrei-phm-diesel-engine-failure-data] |
| Trend forecasting | exponential smoothing of each oil parameter to predict when it will cross its laboratory limit | sample series, limits | oil drain timing | [src:raposo-2019-actuators-urban-bus-oil-condition-prediction p.3, p.8] |

**Comparison.**
- *Age and block replacement* need only F and two costs, and are the right baseline for comparing simulated optimal intervals with OEM fixed intervals. They ignore the degradation state the simulator knows.
- *P-F and threshold CBM* use the simulated signal directly. They reduce to choosing an inspection interval and a threshold, which the simulator can optimise by Monte Carlo over duty cycles.
- *PHM* is the established bridge from oil-analysis covariates to hazard and has the only diesel-engine application found (Jardine 1989). It needs failure histories, which the simulator can generate, and it is sensitive to the cost ratio.
- *Exponential-smoothing forecasts* need no failure model. They time oil changes, not overhauls.

For the comparison with OEM intervals:
1. Run the wear and oil models over a set of duty cycles, for example Detroit's long-haul, short-haul and severe classes.
2. Record when each mechanism reaches its OEM limit (§2) or its functional limit (blow-by 2.5 times run-in, filter ΔP at 625 mm H₂O, DPF cleaning ΔP).
3. Fit F per mechanism from the simulated lives.
4. Compute the age-replacement and CBM optima and set them against the OEM intervals in §2.6.

## 5. Recommended model per mechanism and gaps

| Mechanism | Recommended model | Parameter status | Main gap |
|---|---|---|---|
| Fuel dilution | dilution mass balance plus logarithmic viscosity mixing [src:taylor-2021-lubricants-fuel-lubricant-interactions p.4]; extra shear-loss term for DT466 [src:navistar-ik1200776-understanding-used-oil-analysis-2014 p.4] | mixing rule exact; dilution source rate not published | dilution rate versus post-injection and regeneration for registry engines |
| Soot in oil | soot mass balance from engine-out soot and blow-by, checked against 7.5-7.8 m% heavy-duty extended-drain levels [src:agocs-2024-lubricants-soot-oil-condition p.9] | transfer coefficient to be calibrated | open soot-to-viscosity law with parameters |
| TBN, oxidation | TBN depletion proportional to acid input (fuel sulfur × fuel burned × blow-by fraction) and an oxidation index growing with oil temperature; limits from §2 | no published constants | open TBN depletion and oxidation kinetics |
| Ring and liner wear, blow-by | linear post-run-in wear with a run-in transient, labyrinth ring-pack blow-by model, life at 2.5 times run-in blow-by [src:koszalka-2011-ein-prc-durability-prediction p.3-5]; dust multiplier [src:dziubak-2022-energies-inlet-dust-engine-wear p.19] | complete for a 6.8 L truck engine | wear rates for the registry engines (only class-similar data) |
| Bearing wear | Archard law driven by the film state of a mixed-lubrication bearing model [src:krishnan-2014-chalmers-friction-strip-test]; Pb/Sn/Cu signature | none | bearing wear coefficients and field rates |
| Valve recession and lash | Lewis sliding plus impact model with clearance feedback [src:lewis-2004-valve-recession-predictive-model p.7-13] | complete for a Ford 1.8 L inlet valve | heavy-duty valve and seat constants; exhaust valves |
| Injector deposits | first-order loss of nozzle flow coefficient tuned to ≥5 % power loss in DW10B conditions [src:mcgilvery-imperial-diesel-injector-nozzle-deposits p.4] | magnitude only | field deposit rates on unit, HEUI and HP3 injectors; nozzle wear |
| Turbocharger fouling | multiplicative efficiency-map scaling with saturation at 2.5-3 % [src:karamolegkou-2020-ntua-turbocharger-fouling-marine-diesel p.29-30, p.40] | marine magnitudes | on-highway fouling rates |
| EGR cooler fouling | thermophoretic deposition with porous-deposit conductivity [src:abarham-2011-deer-egr-cooler-thermophoretic-deposition p.5-8], asymptotic to 20-30 % effectiveness loss | structure and deposit properties | fitted time constant for a registry cooler |
| CAC fouling | effectiveness scaling (same form as EGR) | none | any open data |
| DPF soot and ash | 1D wall-flow ΔP model [src:bermudez-2017-applsci-dpf-pm-distribution-pressure-drop p.3-5] with ash mass balance from oil consumption and sulfated ash | wall properties for passenger-car DPFs | registry DPF geometry, ash packing density |
| Coolant | first-order inhibitor depletion between OEM test points, limits from Detroit and Deere | none | depletion rates |
| Air filter | dust-mass ΔP model, linear in mileage at constant dust [src:dziubak-2021-separations-two-stage-air-filter p.1], engine effect per kPa [src:dziubak-2022-energies-air-filter-pressure-drop p.8-9] | engine effect quantified on one CI engine | filter capacity curves for registry engines' filters |

**Searched and not found open.**
- Sappok's 2009 MIT ash thesis was not downloaded (94 MB scan).
- The 1-D EGR-fouling paper on OSTI (958936) returned 404.
- Cranfield's turbocharger-fault framework (HTTP 403).
- SAE papers on injector deposit power loss (2017-01-0803) and turbocharger compressor coking (2013-01-2500, 2017-01-0887).
- The ASME charge-air-cooler health paper.
- The 1988 TBN-depletion papers.
- Cat S·O·S numeric limits.
- Navistar DT466 maintenance intervals in a stored file.
- Component-level Weibull parameters for heavy-duty diesel engines.
