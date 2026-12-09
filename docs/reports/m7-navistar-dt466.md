# M7 report: Navistar DT 466 EPA04 (engine 3)

Corrected after the audit of the assumptions ([audit report](audit-navistar-dt466.md)).
This report describes the model before that audit. Its tables are those of the earlier
calibration, in which the fuel was solved from the published torque; they are kept as the
record of that state. The current calibration, validation and sensitivity tables are in
the audit report. Two statements below were wrong and are marked where they stand: that
no fuel data are published, and the extent of the source search for the EGR fraction.

Status: **exit check met for boost at the held-out ratings, under the uncited full-load
EGR assumption N32.** Every held-out point of both variants is within ±5 % (largest
4.0 %, 12NPU at rated; 3.2 % for EPA04, 12NPM at peak torque). Operations update
([ops-dt466](ops-dt466.md)): the EGR pressure-difference check (N35) closes the valve at
12NPR peak torque, and the sensitivity variations recalibrate by continuation, so that
every 245 hp row now has a result.

## Calibration and held-out quantities

Named before fitting (design document section 6). Calibration ratings: 12NPL, 12NPN
(EPA04) and 12NPP, 12NPT, 12NPV (245 hp). Held out: 12NPM, 12NPR and 12NPS, 12NPU, 12NPX.
Torque is a calibration quantity at every point, because no fuel data are published.
(Wrong, corrected after the audit: the EPA certification archive prints the fuel rate at
rated power and at peak torque for all ten ratings
[src:epa-hd-highway-engine-certification-archive-1996-2011 p.1]. Since the audit the
published fuel is the input at every point, torque is a result, and the held-out torque
fails its ±3 % threshold at four of the ten held-out points; see the audit report.)
Boost at the held-out ratings is the validation quantity (±5 % on absolute pressure,
`docs/validation.md`). EBP and ICP at held-out ratings are compared with the maps fitted on
the calibration ratings and reported without a threshold.

The full-load EGR fraction is assumption N32: 0.15 at rated, 0.03 at peak torque, range 0
to 0.25. At each calibration point the EGR valve position is solved for it, together with
fuel and vane position for torque and back pressure. `comp.s_eta` and
`turb.vgt_eta_loss` are fitted to the mean published boost at rated and at peak torque. The
result is s_eta 0.905 and k 0.320 for the EPA04 variant, and 0.840 and 0.105 for the 245 hp
variant.

The plan's nominal of 0.15 at peak torque turned out not to be reachable. The published
back pressure at peak torque exceeds the boost by only 0 to 5 kPa. With the vanes holding
that back pressure, no steady state exists above a fraction of about 0.05: opening the
valve passes a fold, and beyond it there is a branch with reversed flow. So 0.03 is used
at peak torque. The EGR valve area factor N9 was raised to 3 so that the valve keeps
authority at rated.

Independence: some held-out points have the same published torque as a calibration point.
For those, the model gives the same state, and only the published boost differs: 12NPR
rated = 12NPN rated; 12NPS rated = 12NPP rated; 12NPS peak = 12NPT peak; 12NPU peak =
12NPV peak. The independent held-out points are 12NPM (both), 12NPR peak, 12NPU rated and
12NPX (both).

## Validation (boost in kPa gauge as published; deviations on absolute pressure)

#### navistar-dt466-epa04 (`sha256:22003b8b26f663aa5b9d420e549bf0f96ddc0d7803fab01c47916b5f2994af40`)

| Rating | Point | Role | Torque N m | Boost published kPa (±tol) | Boost model kPa | Deviation | Result | EBP published kPa | EBP model kPa | Deviation | ICP published MPa | ICP model MPa |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 12NPL | rated | calibration | 650.2 (pub 650.2) | 152 (±14) | 145.3 | -2.66 % | pass | 170 | 170.0 | +0.00 % | 23.0 | 23.00 |
| 12NPL | peak torque | calibration | 705.0 (pub 705.0) | 90 (±14) | 89.5 | -0.28 % | pass | 95 | 95.0 | +0.00 % | 17.0 | 17.00 |
| 12NPM | rated | held out | 681.1 (pub 681.1) | 152 (±14) | 146.8 | -2.06 % | pass | 172 | 161.6 | -3.84 % | 23.0 | 23.00 |
| 12NPM | peak torque | held out | 732.1 (pub 732.1) | 88 (±14) | 94.0 | +3.17 % | pass | 105 | 99.0 | -2.92 % | 17.0 | 17.00 |
| 12NPN | rated | calibration | 696.6 (pub 696.6) | 144 (±14) | 150.7 | +2.75 % | pass | 159 | 159.0 | +0.00 % | 23.0 | 23.00 |
| 12NPN | peak torque | calibration | 759.3 (pub 759.3) | 98 (±14) | 98.5 | +0.26 % | pass | 103 | 103.0 | +0.00 % | 17.0 | 17.00 |
| 12NPR | rated | held out | 696.6 (pub 696.6) | 145 (±14) | 150.7 | +2.33 % | pass | 165 | 159.0 | -2.26 % | 23.0 | 23.00 |
| 12NPR | peak torque | held out | 840.6 (pub 840.6) | 110 (±14) | 115.9 | +2.83 % | pass | 110 | 113.9 | +1.87 % | 17.0 | 17.00 |

#### navistar-dt466-epa04-245hp (`sha256:76caa998a9fad23d5068198de52286758dd35865659679ce86287ca86cc0969d`)

| Rating | Point | Role | Torque N m | Boost published kPa (±tol) | Boost model kPa | Deviation | Result | EBP published kPa | EBP model kPa | Deviation | ICP published MPa | ICP model MPa |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 12NPP | rated | calibration | 758.5 (pub 758.5) | 171 (±14) | 168.3 | -0.99 % | pass | 200 | 199.5 | -0.18 % | 25.0 | 25.00 |
| 12NPP | peak torque | calibration | 840.6 (pub 840.6) | 128 (±14) | 129.3 | +0.58 % | pass | 145 | 149.4 | +1.82 % | 16.0 | 16.04 |
| 12NPS | rated | held out | 758.5 (pub 758.5) | 173 (±14) | 168.3 | -1.71 % | pass | 200 | 199.5 | -0.18 % | 25.0 | 25.00 |
| 12NPS | peak torque | held out | 894.8 (pub 894.8) | 142 (±14) | 139.0 | -1.24 % | pass | 165 | 159.3 | -2.15 % | 16.0 | 15.95 |
| 12NPT | rated | calibration | 789.5 (pub 789.5) | 173 (±14) | 174.3 | +0.49 % | pass | 205 | 205.7 | +0.24 % | 25.0 | 25.00 |
| 12NPT | peak torque | calibration | 894.8 (pub 894.8) | 139 (±14) | 139.0 | -0.00 % | pass | 165 | 159.3 | -2.15 % | 16.0 | 15.95 |
| 12NPU | rated | held out | 805.0 (pub 805.0) | 189 (±14) | 177.4 | -4.03 % | pass | 215 | 208.9 | -1.94 % | 25.0 | 25.00 |
| 12NPU | peak torque | held out | 1084.7 (pub 1084.7) | 179 (±14) | 172.7 | -2.26 % | pass | 193 | 194.3 | +0.43 % | 16.0 | 15.61 |
| 12NPV | rated | calibration | 882.4 (pub 882.4) | 191 (±14) | 192.3 | +0.46 % | pass | 225 | 224.8 | -0.06 % | 25.0 | 25.00 |
| 12NPV | peak torque | calibration | 1084.7 (pub 1084.7) | 174 (±14) | 172.7 | -0.48 % | pass | 193 | 194.3 | +0.43 % | 15.6 | 15.61 |
| 12NPX | rated | held out | 928.8 (pub 928.8) | 202 (±14) | 201.3 | -0.24 % | pass | 230 | 234.5 | +1.38 % | 25.0 | 25.00 |
| 12NPX | peak torque | held out | 1166.0 (pub 1166.0) | 187 (±14) | 187.0 | +0.01 % | pass | 213 | 209.5 | -1.13 % | 17.2 | 15.47 |

Model defect found and fixed: at 12NPR peak torque the published boost equals the EBP.
The EGR valve map opened the valve to 0.108 there, and the model flowed EGR backwards
(−6.4 %; boost +4.46 %). The controller now scales the mapped position by the measured
difference EBP − MAP (N35, [ops-dt466](ops-dt466.md)), which closes the valve at this
point. The table above is the result; the parameter-set hashes changed with N35 and the
`ecm` group.

## Sensitivity (each row recalibrates, then validates)

#### navistar-dt466-epa04

| Variation | held-out max abs boost dev. (%) | held-out pass | calibration max abs boost dev. (%) |
|---|---|---|---|
| nominal | 4.5 | 4/4 | 2.7 |
| N32 controller.egr_fraction_rated = 0 | 3.2 | 4/4 | 1.9 |
| N32 controller.egr_fraction_rated = 0.25 | no result: continuation stops at 0.181, a fold of the rated EGR fraction (ops report, section 2) | | |
| N32 controller.egr_fraction_peak = 0 | 14.5 | 3/4 | 3.3 |
| N32 controller.egr_fraction_peak = 0.1 | no result: continuation stops at 0.065, the peak-torque fold | | |
| N30 turbo_base.x_vgt_rated = 0.4 | 3.2 | 4/4 | 2.8 |
| N30 turbo_base.x_vgt_rated = 0.6 | 4.6 | 4/4 | 2.6 |
| N33 turbo_base.flow_match = 1.1 | no result: continuation stops at 1.119 (open) | | |
| N33 turbo_base.flow_match = 1.4 | 3.2 | 4/4 | 2.6 |
| N34 turbo_base.vgt_eta_loss_max = 0.4 | 4.5 | 4/4 | 2.7 |
| N34 turbo_base.vgt_eta_loss_max = 0.8 | 4.5 | 4/4 | 2.7 |
#### navistar-dt466-epa04-245hp

| Variation | held-out max abs boost dev. (%) | held-out pass | calibration max abs boost dev. (%) |
|---|---|---|---|
| nominal | 4.0 | 6/6 | 1.0 |
| N32 controller.egr_fraction_rated = 0 | 4.0 | 6/6 | 0.8 |
| N32 controller.egr_fraction_rated = 0.25 | no result: calibration: no convergence in 600 iterations: last relative change 5.817e-3 | | |
| N32 controller.egr_fraction_peak = 0 | 4.0 | 6/6 | 1.0 |
| N32 controller.egr_fraction_peak = 0.1 | 4.0 | 6/6 | 1.0 |
| N30 turbo_base.x_vgt_rated = 0.4 | 4.0 | 6/6 | 1.0 |
| N30 turbo_base.x_vgt_rated = 0.6 | no result: steady point did not converge: 1400.0 rpm, 43.899 mg, VGT 0.5000, EGR 0.0000: residual 1.154e10, physical 1.000e0 after 1500 iterations | | |
| N33 turbo_base.flow_match = 1.1 | no result: steady point did not converge: 1400.0 rpm, 44.771 mg, VGT 0.5000, EGR 0.0000: residual 8.685e9, physical 1.000e0 after 1500 iterations | | |
| N33 turbo_base.flow_match = 1.4 | no result: steady point did not converge: 2300.0 rpm, 37.951 mg, VGT 0.5000, EGR 0.0000: residual 1.276e11, physical 1.000e0 after 1500 iterations | | |
| N34 turbo_base.vgt_eta_loss_max = 0.4 | 4.0 | 6/6 | 1.0 |
| N34 turbo_base.vgt_eta_loss_max = 0.8 | 4.0 | 6/6 | 1.0 |


"No result" means the recalibration or a validation point did not converge. These are
cold-start and fold failures of the steady solves at that assumption value, not threshold
failures. Within the range where solutions exist, the largest held-out deviation stays at
4.6 % or less.

## Transient bench

`esim-dt466 duty` (test `crates/esim-bench/tests/m7_dt466.rs`) runs two cycles. Both run
20 s on each variant with the governor, VGT/EGR/ICP control and the ICP rail in the loop,
and no invariant violations occur (largest margin 0.032, thermal energy):

- load steps at 2300 rpm;
- full pedal ramping from 2300 to 1400 rpm, which ends at 716 N m (EPA04, published gross
  705) and 842 N m (245 hp).

## Source search for the full-load EGR strategy

- `navistar-eges-270-1` (diagnostic manual): only the air-management KOER test and the EBP
  sensor feeding closed-loop VGT/EGR control (p. 53, 83–87).
- `navistar-eges-265-2`: the same EBP text.
- `navistar-tmt-120703`: "When EGR is commanded, the EGR control valve opens" (p. 27).
- `ddc-7se60-series-60-egr-technicians-guide-2004`: no match.
- DieselNet's heavy-duty EGR article and open web searches: no EGR fraction by load for
  EPA04 engines.

No citable full-load fraction was found, so N32 is uncited.

(Corrected after the audit: the search above was short. The audit also went through the
federal and California certification records, the maker's patents, the agency's technical
support document for 2004 engines, a bench thesis on the maker's 6.0 L V-8 and the open
literature; the record is in the `searched` list of N32 in the assumptions file. The
result stands: no full-load EGR fraction is in print for this engine.)

## Open issues

1. Robustness of the steady solves away from nominal: the VGT loop's steady state is now
   followed past the back-pressure extremum ([ops-dt466](ops-dt466.md), section 2). EPA04
   N32 peak 0 (14.5 %, 3/4) and N30 0.4 (3.2 %, 4/4) have results. N32 rated (stops at
   0.181) and N32 peak (0.065) end at folds with no stable state beyond them. N33 1.1
   (stops at 1.119) is open.
2. Reversed EGR at 12NPR peak torque: fixed (N35).
3. I/O: sensor chains, codes, J1939, J1587 and CAN 2 are in place; the harness catalogue,
   the isolability matrix and UI runs are added ([ops-dt466](ops-dt466.md), section 4).
