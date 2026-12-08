# Plant assembly: from components to a running engine model

Design of how the mean-value components of `esim-plant` become one engine model that runs on
the architecture's single clock ([architecture](../architecture.md), "Numerics"): the engine
description, the state vector, the right-hand side, causality, the multi-rate integration,
the controller coupling, invariant monitoring, outputs, the Python boundary, steady operating
points and the tests. Component equations are fixed in their own documents
([turbomachinery](turbomachinery.md), [thermal and friction](thermal-and-friction.md)); the
cylinder model has its own design. This document only connects them, and code follows from it
without further research.

Notation: `Δt` controller base tick (s), `k` tick index, `t_k = k Δt`, `N_f` air-path substeps
per tick, `h_f = Δt / N_f`, `y_f` fast (air-path and mechanical) state vector, `y_s` thermal
state vector, `u_k` controller commands computed at tick `k`, `ε = 2^-52` the f64 unit
roundoff. Volume states are `(m, m_b, U)` in the `esim-thermo` energy reference (internal energy
zero at `T_REF_K = 298.15 K`, `h = u + R T`). Units are SI throughout.

## 1. Decisions

| Item | Decision |
|---|---|
| Engine description | Two TOML files per variant: a hand-written topology (`plant.toml`) naming components, ports and parameter groups, and a generated parameter set (`params.toml`) in SI with provenance per value, built from facts in Python ([ADR 0003](../adr/0003-language-and-stack.md)). |
| Graph | Bipartite: state-holding nodes (control volumes, boundaries) and algebraic edges (restrictions with optional cooler, compressors, turbines, cylinder banks). Two edges are never connected without a node between them; the build rejects such a topology. |
| State vector | Two contiguous `f64` vectors: `y_f` (volumes, compressor flow states, shafts, crank, actuators, rail pressure, ledger) and `y_s` (thermal network). Fixed layout computed once at build, ordered by component kind and then by declaration order; every entry has a name and unit for the logs. |
| Right-hand side | Four fixed stages (unpack volumes, edges, mechanical, actuators and ledger) over index tables; enum dispatch; all buffers owned by the compiled plant; no allocation, no hashing, no trait objects. Pure in `(t, y)` within a tick. |
| Causality | Every edge computes flows from its two nodes' states; nothing loops. Compressors in forward mode are algebraic edges, in backward mode they own a flow state. Coolers are algebraic modifiers of the stream on a restriction edge. The only iterations left are the per-volume temperature inversion and the implicit integrator's Newton iteration. |
| Air path and mechanics | `Sdirk` (`Three`) by default with `N_f` fixed per engine by convergence study C1; `Rk4` with a stability-bounded `N_f` as the independent cross-check. Fixed steps only; adaptive `DormandPrince` serves as reference in verification. |
| Thermal network | One `Rk4` step of length `Δt` per tick after the air path, fed by the heat ledger ([thermal and friction](thermal-and-friction.md), "Time constants and integration"). |
| Ledger | Passive tail of `y_f`: integrated with the same stages, never fed back, re-based to zero at each tick boundary after it is read. Boundary mass, burned-gas mass and energy ledgers make the air-path invariants checkable to rounding. |
| Controller | Macro step = tick; commands computed at tick `k` act on `[t_{k+1}, t_{k+2})`; actuators are first-order plant states; sensors read plant truth at tick boundaries only. |
| Invariants | Checked every tick: per-tick linear balances to a rounding bound, cumulative balances with compensated sums, nonlinear (kinetic, thermal) balances to an integration-error bound, ranges and finiteness. A violation stops the run and writes a report. |
| Outputs | Parquet logs (truth, measured, events) at integer multiples of the tick with run identity in file metadata [src:apache-parquet-file-format]; bit-identical reruns. |
| Python | PyO3 extension module `esim` [src:pyo3-user-guide-0-23]: build a plant, evaluate its right-hand side and signals, run scenarios, solve steady states in batches. Unit conversion lives only in the Python parameter build and is tested there; the kernel checks unit strings against identifier suffixes. |
| Steady states | Pseudo-transient continuation on the assembled right-hand side [src:kelley-keyes-1998-pseudo-transient-continuation], with time marching as the verification cross-check. |

## 2. Engine description

### 2.1 Files

| File | Written by | In git | Content |
|---|---|---|---|
| `data/engines/<engine>/model/<variant>.plant.toml` | hand | yes | Topology: nodes, edges, shafts, actuators, sensor locations, integrator settings; every numeric parameter by group name, none inline |
| `tools/params/src/esim_params/engines/<engine>.py` (module `esim_params.engines.<engine>`) | hand | yes | Parameter build: reads facts and assumptions, converts units, writes the parameter set (`uv run esim-params build <variant>`) |
| `data/engines/<engine>/model/assumptions.toml` | hand | yes | Labelled assumptions with value, stated range and basis; the build refers to them by id |
| `data/engines/<engine>/model/<variant>.params.toml` | generated | yes | Parameter set: SI values with unit, provenance class, fact keys and derivation per value |
| `data/engines/<engine>/model/<variant>.calibration.toml` | generated (`esim-calibrate`) | yes | Calibration overlay: the leaves that need the kernel's equations (class `derived`) and the fitted ones (class `calibrated`), with the `[calibration]` record and the hash of the parameter set it was fitted on |
| `data/reference/<model>/<model>.params.toml` | generated | yes | Third-party parameter values under their own licence (R8 of the turbomachinery design), named by a parameter set's `meta.references` |

The parameter set is reproducible from the facts and the build code; its hash identifies it in
every output (Section 9.4). As built (M3), the PyO3 boundary of Section 10 does not exist yet,
so the derivations that need kernel equations and the calibration run in Rust
(`crates/esim-bench`: `derive.rs`, `calibrate.rs`) and write the calibration overlay; the
loader merges the reference file and the overlay into the parameter set, and both merges may
only add leaves (a leaf present twice is an error). Generated files are committed so that a
run is reproducible without the build: `tools/params` tests fail when the committed parameter
set differs from a fresh build, and `crates/esim-bench/tests/m3_deere.rs` fails when the
committed overlay differs from a fresh calibration.

### 2.2 Topology schema

Each table has an `id` (lowercase, `[a-z][a-z0-9_]*`, unique within the file). Ports name
node ids. `params` names a group in the parameter set; the group's `type` must match the
component kind.

| Table | Kind | Ports | Notes |
|---|---|---|---|
| `[[boundary]]` | `ambient` or `prescribed` | none | `ambient` takes `p`, `T`, humidity from the scenario at tick boundaries; `prescribed` takes a scenario signal (test rigs) |
| `[[volume]]` | control volume | none | `params` gives `v_m3`; optional `wall = "<group>"` attaches a `WallNode` whose temperature lives in `y_s` |
| `[[restriction]]` | orifice edge | `from`, `to` | `params` gives `area_m2`, `cd`, `pi_lin`; optional `actuator = "<id>"` scales the area by the actuator position through a named area law; optional `[restriction.cooler]` with `params` (exchanger group) and `cold` (`"coolant"`, `"cooling_air"`, `"ambient"`); optional `[restriction.regulator]` with `params` (group of type `regulator`: `p_crack_pa`, `p_span_pa`), `sense` and `reference` (node ids): a pneumatic actuator's quasi-static force balance scales the area by `clamp((p_sense − p_reference − p_crack) / p_span, 0, 1)` with both stops rounded over ±5 % of the travel (C¹, for the solvers), published as signal `<id>.x` (wastegate on boost) |
| `[[compressor]]` | compressor edge | `from`, `to`, `shaft` | `causality = "forward"` or `"backward"` ([turbomachinery](turbomachinery.md), Section 4) |
| `[[turbine]]` | turbine edge | `from`, `to`, `shaft` | optional `vgt = "<actuator id>"` |
| `[[cylinders]]` | cylinder-bank edge | `intake`, `exhaust`, `crank` | interface in Section 4.3; equations in the cylinder design |
| `[[shaft]]` | turbocharger shaft | none | `params` gives inertia and bearing friction |
| `[crank]` | crankshaft | none | `mode = "free"` (load torque from the load model) or `"speed"` (speed prescribed by the load model); `params` gives inertia, friction, accessories |
| `[[actuator]]` | first-order actuator | none | `params` (group of type `actuator`) gives `tau_s`, `x_min`, `x_max`; actuators take the controller's commands in declaration order; referenced by a restriction (`actuator`, linear area law through zero) or a turbine (`vgt`) |
| `[thermal]` | thermal network | none | `params` names the network group; `coolers` and `walls` link automatically through ids |
| `[[sensor_location]]` | signal tap | `signal` | Names a truth signal (Section 3.3) that a sensor reads; the sensor chain is configured elsewhere |
| `[integration]` | settings | none | `tick_s`, `air_path = "sdirk3" \| "sdirk2" \| "rk4"`, `substeps`, `newton_tol`, `newton_max_iter`, optional `newton_reuse` (Section 6.2; default 0, off), `truth_every_ticks`, `measured_every_ticks` |

Deere 4045HF285 (Engine 1), fixed-geometry turbocharger without wastegate (a fact since the
assumption audit, from the EPA certification record of the rating
[src:epa-nonroad-ci-certification-archive-1996-2011-deere-4045hf285 p.1]; see
[deere-4045](../engines/deere-4045.md); the wastegated configuration is the named alternative
E17 in `deere-4045-hf285-t3.alt-wastegated.plant.toml`), air-to-air charge air cooler, no EGR:

```toml
[model]
variant = "deere-4045-hf285-t3"
gas = "diesel_air"                       # WorkingGas group: dry air + fuel H/C

[[boundary]]
id = "amb"
kind = "ambient"

[[volume]]
id = "ci"            # compressor inlet, after the air filter
params = "vol_ci"
[[volume]]
id = "co"            # compressor outlet, before the CAC
params = "vol_co"
[[volume]]
id = "im"
params = "vol_im"
[[volume]]
id = "em"
params = "vol_em"
wall = "wall_em"
[[volume]]
id = "to"            # turbine outlet, before the exhaust system restriction
params = "vol_to"

[[restriction]]
id = "air_filter"
from = "amb"
to = "ci"
params = "air_filter"

[[compressor]]
id = "comp"
from = "ci"
to = "co"
shaft = "tc"
causality = "backward"
params = "comp"

[[restriction]]
id = "cac"
from = "co"
to = "im"
params = "cac_dp"
[restriction.cooler]
params = "cac_hx"
cold = "cooling_air"

[[cylinders]]
id = "cyl"
intake = "im"
exhaust = "em"
crank = "crank"
params = "cyl"

[[turbine]]
id = "turb"
from = "em"
to = "to"
shaft = "tc"
params = "turb"

[[restriction]]
id = "exhaust"
from = "to"
to = "amb"
params = "exhaust"

[[shaft]]
id = "tc"
params = "tc_shaft"

[crank]
mode = "free"
params = "crank"

[thermal]
params = "thermal"

[[sensor_location]]
id = "imt"
signal = "cac.t_out_k"        # the sensor sees air leaving the cooler, not the manifold mean

[integration]
tick_s = 0.001
air_path = "sdirk3"
substeps = 1
newton_tol = 1e-10
newton_max_iter = 8
newton_reuse = 0.01
truth_every_ticks = 10
measured_every_ticks = 10
```

LiU Diesel 2 (M2) uses the same schema: volumes `c`, `cac`, `im`, `em` (`c` and `cac` share
LiU's `V_c`); compressor `forward` from the ambient boundary to `c`; LiU's ideal intercooler as
a cooler restriction `c → cac` with an ambient cold side at `T_cac`, so the throttle sees the
cooled gas as in LiU; throttle restriction `cac → im` with actuator `thr`, the Ohata flow law and
a second cooler at `T_im`, LiU's manifold temperature; cylinders `im → em`; `em` walled at the
ambient temperature with LiU's manifold heat loss; turbine and wastegate restriction
(actuator `wg`, Ohata flow law) in parallel from `em` to the ambient boundary; crank
`mode = "speed"` with the LiU friction polynomial. Its parameter set is built from the LiU
parameter file [src:liu-diesel2-software-2018] by the reference tooling, never by copying
LGPL code into the kernel; the comparison is `docs/reports/m2-liu-diesel2.md`.

### 2.3 Parameter set schema

```toml
[meta]
variant = "deere-4045-hf285-t3"
facts_digest = "sha256:…"        # over the fact files read, sorted by path
builder = "esim_params 0.1.0"

[groups.air_filter]
type = "orifice"
[groups.air_filter.area_m2]
value = 1.95e-3
unit = "m2"
class = "derived"
facts = ["rating.test_intake_restriction", "air.intake_flow", "rating.test_barometer", "rating.test_air_temp"]
derivation = "Orifice::mass_flow_kg_per_s inverted for area at the rated flow and test restriction, cd = 1"
[groups.air_filter.cd]
value = 1.0
unit = "1"
class = "assumed"
note = "area and cd enter only as their product"
```

Every leaf is `{ value, unit, class, facts | derivation | calibration | note }`; `class` is one
of the architecture's provenance classes (`fact`, `derived`, `calibrated`, `literature`,
`estimated`, `assumed`, `setting`). `literature` means the value itself is printed in a cited
source, for a similar engine, part or fluid, not for this engine; `estimated` means no printed
value, a cited or derived range bounds it, and the sensitivity study tests both ends;
`setting` means not a property of the engine or its parts: a numerical setting, a property of
the simulated test rig, or a scenario or cost input; `assumed` now means no source was found,
and the entry lists where we looked. Arrays (maps, tables) are `value = [...]` with `unit` per
column. The kernel reads only `value` and `unit`; the rest travels into run metadata
(Section 9.4).

The worked air-filter entry above: rated flow 8.3 m³/min at the test conditions 99 kPa and 25 °C
[src:deere-4045hf285-performance-curve-86kw-2006 p.2] gives `ρ = p/(R T)` ≈ 1.157 kg/m³ for dry
air and `W` ≈ 0.160 kg/s; with the 3 kPa test intake restriction (fact
`rating.test_intake_restriction`) the compressible orifice law gives `C_d A` ≈ 1.95·10⁻³ m²
(incompressible: 1.92·10⁻³ m²). The build obtains it by calling the kernel's orifice function
through the Python boundary and inverting it by bisection, so the derivation uses exactly the
equation the plant evaluates.

### 2.4 Build and validation

`PlantSpec::from_toml(topology, params) → Plant` runs once, may allocate, and rejects with a
`BuildError` naming the table id and field:

1. Every id unique; every port names an existing node; every `params` group exists with the
   matching `type`; every parameter's `unit` equals the unit implied by its identifier suffix
   (`_m3` → `m3`, `_pa` → `Pa`, `_k` → `K`, `_s` → `s`, `_rad_per_s` → `rad/s`, no suffix →
   `1`); unknown keys are errors.
2. **No edge–edge connection.** Edges attach only to nodes, so this holds by construction of the
   schema; the check that remains is that no node is a volume of zero or negative size.
3. Every volume has at least one edge; every boundary has at least one edge; the graph is
   connected.
4. Every compressor and turbine names an existing shaft; every shaft has at least one turbine
   or is driven only by a compressor test rig (then flagged).
5. At most one `[crank]`; a `[[cylinders]]` table requires it.
6. Every actuator is referenced by exactly one component.
7. Every `cold = "coolant"` cooler needs `[thermal]`. A wall without `[thermal]` is held at
   the held wall temperature `t_wall_k` (a fixed-temperature sink, as LiU Diesel 2’s exhaust
   manifold heat loss to ambient).

The build then computes the state layout (Section 3), the edge and node index tables, the
ledger slots (Section 6.4), the signal table (Section 3.3), and the Jacobian structure
(`passive_tail`, Section 6.2). Construction order equals declaration order everywhere, so the
summation order of every rate is fixed by the file.

## 3. State vector

### 3.1 Layout of `y_f`

Blocks in this order; inside a block, components in declaration order:

| Block | Per component | Unit | Initialization |
|---|---|---|---|
| Volumes | `m`, `m_b`, `U` | kg, kg, J | `ControlVolume::state(p, T, f)` from the scenario's initial condition |
| Compressor flow (backward mode only) | `W_c` | kg/s | steady forward-mode flow at the initial point |
| Turbocharger shafts | `ω` | rad/s | scenario |
| Crankshaft (`mode = "free"`) | `ω_e` | rad/s | scenario |
| Crank phase | `θ` | rad, in `[0, 4π)` | scenario; rewrapped at each tick boundary with the cycle count kept as an integer |
| Actuators | `x` | 1 | equal to the initial command |
| Rail pressure (common rail engines) | `p_rail` | Pa | rail design |
| Dynamic states of the cylinder model, if any | per cylinder design | | |
| **Passive tail: ledger** | `E_j`, `M_j` | J, kg | 0 at every tick boundary |

Thermal states `y_s` follow [thermal and friction](thermal-and-friction.md) (`ThermalState`)
with the network's own loss ledgers (radiator, surfaces, wall to ambient) appended as passive
states.

Deere 4045HF285, `mode = "free"`: 5 volumes × 3 + `W_c` + `ω_tc` + `ω_e` + `θ` = 19 dynamic
states, no actuators (fuel quantity acts without lag; the HPCR rail is not modelled at the mean
value level), and 19 ledger states (Section 6.4), 38 in total.

### 3.2 Names

Each entry carries `"<component id>.<quantity>_<unit suffix>"`, for example `im.m_kg`,
`im.u_j`, `tc.omega_rad_per_s`, `ledger.q_cac_j`. The truth log uses these names as column
names.

### 3.3 Signals

Algebraic outputs of one right-hand-side evaluation are stored in a flat `signals: Vec<f64>`
with a name table built at build time: per volume `p_pa`, `t_k`, `f`; per edge `mdot_kg_per_s`
and the edge's outputs (cooler `t_out_k` and `q_w`, compressor `eta_is`, `t_out_k`, region code,
turbine `eta`, `bsr`, cylinder `tq_ind_n_m`, `p_max_pa`, `t_exh_k`); per shaft torques and
powers; per actuator its position `x`, so a sensor can tap it. Sensors and the truth log
address signals by index, resolved from names at build.

## 4. Right-hand side

### 4.1 Evaluation stages

`AirPath` implements `esim_solve::OdeSystem`. One evaluation of `rhs(t, y, dydt)`:

1. **Unpack nodes.** For each volume `i`: `points[i] = ControlVolume::point(gas, state_i,
   t_guess[i])`. Boundary points are fixed for the tick (`points[n_vol + b]`). `rates[i] =
   VolumeRate::default()`.
2. **Edges**, in declaration order. Each reads `points` of its two nodes, shaft speed,
   actuator position and held inputs, writes its `Stream` and powers into `rates` through the
   ledger sink (Section 6.4), and its outputs into `signals`. Edges do not read each other's
   outputs, so the order affects only floating-point summation order, which is fixed.
3. **Mechanical.** Turbocharger shafts sum the torques of their compressors and turbines
   (`Shaft::rate`). The crankshaft sums indicated torque (cylinders), friction
   (`Friction::fmep_pa` with `p_max` from stage 2, `q_f` and `T_oil` held), accessories and the held
   load torque: `J_e dω_e/dt = Tq_ind − Tq_f − Tq_acc − Tq_load`. `dθ/dt = ω_e`.
4. **Actuators and ledger.** `dx/dt = (clamp(c, x_min, x_max) − x)/τ_a`; ledger rows are
   copied from the sink accumulators. Pack `dydt` from `rates` through the layout.

The only data flow between stages is forward (1 → 2 → 3 → 4).

### 4.2 Purity, allocation, cost

- **Purity.** `OdeSystem` requires the same `(t, y)` to give the same `dydt`. The temperature
  inversion is a Newton iteration whose last bits depend on its initial guess; `t_guess[i]` is
  therefore the volume temperature at the start of the tick (cached at the tick boundary),
  never the last evaluation's result. Held inputs (commands, boundary points, thermal
  temperatures, load torque) are written into the plant before the tick and not touched
  during it. `t` is the offset from the tick start, so prescribed ramps stay accurate over long
  runs.
- **No allocation.** `points`, `rates`, `signals`, the ledger sink and every component's scratch
  are sized at build; `rhs` takes `&mut self` and writes into them. Enum dispatch (`Edge`,
  `CompressorMap`, `TurbineMap`) only.
- **Cost.** Per evaluation: one temperature inversion per volume (5 for Deere), the edge models
  (one compressor, one turbine, three restrictions with one cooler, one cylinder bank), two
  shafts, about 50 additions into rates and ledger. Integrator cost is counted in evaluations:
  `Sdirk` Three with dense forward-difference Jacobian costs `1 + n_dyn + 3 · iters` per step,
  that is 19 + 1 + 6 = 26 for Deere at two Newton iterations once the ledger is excluded from
  the Jacobian (Section 6.2), against 1 + 38 + 6 = 45 without; `Rk4` costs 4 per substep.

### 4.3 Cylinder-bank edge interface

The assembly needs from the cylinder model, per evaluation, given `points[im]`, `points[em]`,
`ω_e`, `θ` (unused at the mean-value level), fuel command and held `T_metal`: the intake
stream (`im → cyl`), the exhaust stream (`cyl → em`) with its enthalpy and burned fraction,
indicated torque, `p_max`, and the energy terms `P_fuel` (fuel energy entering, J/s in the
`esim-thermo` reference), `P_ind = Tq_ind ω_e` and `Q_wall`, with the exhaust enthalpy defined
by

```text
W_exh h_exh = W_air h_im + P_fuel − P_ind − Q_wall,   W_exh = W_air + W_fuel
```

so the cylinder's own energy balance closes to rounding. Fuel mass `W_fuel` and burned-gas
creation `W_b,created` (burned-gas mass leaving minus burned-gas mass entering) are reported
for the ledger.

### 4.4 Component costs

Nanoseconds per call: one right-hand-side evaluation of each component function at a fixed
operating point, release profile (`cargo bench -p esim-plant`). Turbomachinery uses the
variable-property isentropic model; the thermal network runs in the coolant-enthalpy state.
Before and after the component-cost optimisations; every result is bit-identical across the
change (`crates/esim-plant/tests/golden.rs`).

| Function | Before (ns) | After (ns) |
|---|---:|---:|
| `ControlVolume::point` | 84.5 | 85.7 |
| `restriction_stream` | 96.0 | 96.3 |
| Compressor, forward (Ellipse) | 900.3 | 688.1 |
| Compressor, backward (Ellipse) | 893.0 | 692.6 |
| Compressor, backward (table) | 1045.3 | 768.0 |
| Nozzle turbine | 399.0 | 395.7 |
| `cool_stream` | 94.4 | 94.8 |
| Thermal network `rhs` | 2639.5 | 258.8 |
| Friction `fmep_pa` | 206.7 | 142.3 |
| `WorkingGas::cp` | 2.9 | 2.9 |
| `WorkingGas::h` | 6.5 | 6.6 |
| `WorkingGas::u` | 7.7 | 7.7 |
| `WorkingGas::gamma` | 3.8 | 4.0 |
| `WorkingGas::temperature_from_u` | 71.9 | 72.4 |

What the optimisations removed: the coolant segment energies are cached at construction and
the coolant temperature is inverted once per thermal right-hand side; the compressor
isentropic state and the Euler-work denominator are evaluated once per evaluation, and the
table map's edge surfaces once per quantity; the oil reference viscosity is cached at
construction; `ControlVolume::point` derives `gamma` from the `cp` it already computed. The
remaining cost of `restriction_stream`, `cool_stream` and the `WorkingGas` properties is
per-call physics — the orifice and film laws and the NASA polynomial evaluations — with no
repeated work left to remove.

## 5. Algebraic loops and causality

### 5.1 Why no loop arises

Nodes hold states and edges hold relations. An edge's flow is a function of its two nodes'
points, the shaft speed and actuator positions, all of which are states or held inputs. An
algebraic loop would need an edge whose output is another edge's input within the same
evaluation; the schema has no such port, and the only intra-edge chain (restriction flow →
cooler duty → outlet enthalpy) is sequential inside one edge.

| Element | Causality in this assembly |
|---|---|
| Restriction | `W = f(p_a, T_a, p_b, T_b)`, regularized near zero `Δp` (`esim-flow`) |
| Charge air cooler, EGR cooler | Restriction flow first, then `cool_stream` reduces the stream's enthalpy by the duty from the upstream point and the held cold-side inlet ([thermal and friction](thermal-and-friction.md)); no state, no iteration |
| Compressor, forward | `W = f(Π = p2/p1, ω)` (Ellipse model inverted analytically, [turbomachinery](turbomachinery.md) 4.3) |
| Compressor, backward | `W` is a state; the edge returns `dW/dt = (A_d/L_d)(Π̂ p1 − p2)` and the stream with `W` |
| Turbine, wastegate | Flow from the two node pressures, torque from `ω`; wastegate and turbine are parallel edges |
| Cylinders | `W_air` from volumetric efficiency at `p_im`, `T_im`, `ω_e`; exhaust state from the balance in 4.3 |
| Friction | Reads `p_max` from the cylinder edge (stage 3 after stage 2) |
| Thermal coupling | Air path reads held thermal temperatures; thermal network reads the ledger |

### 5.2 Series elements

Two pressure-drop elements in series without a volume between them (air filter directly into
the compressor; cooler pressure drop directly into a throttle) would form a loop: the shared
interface pressure must satisfy `W_1(p_a, p_x) = W_2(p_x, p_b)`. The design inserts a node
instead. The cost is a small volume, which makes the system stiffer: for the Deere compressor
inlet, with the rated test restriction 3 kPa at 0.160 kg/s, `∂W/∂p ≈ W/(2Δp) ≈ 2.7·10⁻⁵
kg/(s Pa)`, and a 3 L volume at 298 K (`γ R T / V ≈ 4.0·10⁷ Pa/kg`) gives an eigenvalue near
−1.1·10³ s⁻¹ (assumed volume; time constant 0.9 ms). An L-stable integrator absorbs it at no
extra evaluations; `Rk4` needs `h_f ≤ 2.5 ms`, which a 1 ms tick satisfies.

Where a model genuinely needs an algebraic interface (a future table compressor whose map
cannot be inverted for flow in forward mode, or a lumped pipe whose volume is to be omitted for
validation against a reference that has none), the edge solves a scalar equation with
safeguarded Newton (bracket plus bisection fallback, fixed iteration cap, tolerance `10⁻¹²`
relative, initial bracket from the two node pressures). The iteration count is a signal so the
cost shows in the logs. No such edge is needed for M2 or M3.

### 5.3 Forward versus backward compressor

| | Forward | Backward |
|---|---|---|
| State | none | `W_c` |
| Stiffness | through the outlet volume only | `λ ≈ (A_d/L_d) p1 |∂Π̂/∂W̄| √θ1/δ1`, 5.8·10³ s⁻¹ at the LiU example point ([turbomachinery](turbomachinery.md) 4.4) |
| Surge, reverse flow | not represented | represented |
| Use | LiU Diesel 2 reproduction (M2), steady-state calibration sweeps | Engine runs (M3 onward), surge scenarios |

Both modes give the same steady state on the stable branch; test A6 checks it on the assembled
plant.

## 6. Multi-rate integration

### 6.1 Tick sequence

At `t_k`, with `y_f(t_k)`, `y_s(t_k)` and the commands `u_{k−1}` latched:

1. **Tick-boundary evaluation.** Hold the thermal temperatures of step 5 first, then cache
   `t_guess` from the volume temperatures and evaluate `rhs` once at `(0, y_f(t_k))` to fill
   `signals(t_k)`. Holding first makes `signals(t_k)` the value of the function the
   integrator calls over the tick; with the hold after the evaluation, every
   temperature-dependent signal at `t_k` came from the previous tick's held temperatures. A
   component that rejects `y_f(t_k)` here stops the run with a `range` violation naming it.
2. **Sample.** Sensor chains sample `signals(t_k)` at their locations (Section 7).
3. **Invariants** for the tick just finished (Section 8), then **log** if `k` is a sampling
   tick (Section 9).
4. **Controller.** Tasks due at `k` run on the sampled inputs and produce `u_k`, which is stored
   and not applied yet.
5. **Hold inputs for `[t_k, t_{k+1})`:** commands `u_{k−1}`, boundary points from the scenario
   at `t_k`, load torque or prescribed speed from the load model at `t_k`, thermal temperatures
   `T_c, T_o, T_w, T_metal`, cooling-air flow and fan state from `y_s(t_k)`, degradation
   parameters of the current segment, faults active at `t_k`.
6. **Air path.** `N_f` steps of `h_f` with the configured integrator over `y_f`.
7. **Ledger read.** `LedgerPowers = E_j(t_{k+1}) / Δt` (the ledger started the tick at 0).
8. **Thermal.** One `Rk4` step of `Δt` on `y_s` with `LedgerPowers` and the inputs held at
   `t_k`; then `ThermalNetwork::commit_step` (thermostat play, fan clutch).
9. **Commit.** Rewrap `θ`; add the ledger to the invariant monitor's compensated totals; set
   the ledger entries of `y_f` to 0; `k ← k + 1`, `t_k = k · Δt` computed from the integer.

Step 6 uses thermal values from `t_k` and step 8 uses the air path's ledger of the same tick:
a first-order (Lie) splitting whose error is a zero-order hold of order `Δt/τ` on the thermal
side ([thermal and friction](thermal-and-friction.md), "Consequences for the integrators"); no
energy is lost because only the ledger carries heat across.

Commands, boundary points and loads change only at tick boundaries, and the integrator restarts
at each boundary, so these discontinuities do not reduce the integrators' order.

### 6.2 Air path integrator

`Sdirk` Three (L-stable, stiffly accurate, order 3; Alexander, as documented in
`esim-solve`) with simplified Newton and a forward-difference Jacobian
[src:hairer-wanner-1996-solving-odes-ii-stiff]. The air path declares its ledger as the
system's passive tail (implemented in M9):

```rust
pub trait OdeSystem {
    fn dim(&self) -> usize;
    fn rhs(&mut self, t: f64, y: &[f64], dydt: &mut [f64]);
    /// Number of trailing states that no derivative depends on (quadrature states).
    /// Their Jacobian columns are zero and are not formed by finite differences; the Newton
    /// system is block lower-triangular and their rows are solved by substitution.
    fn passive_tail(&self) -> usize { 0 }
}
```

The ledger never feeds back, so excluding its columns is exact, not an approximation; it saves
19 evaluations per Jacobian for Deere, and the result is bit-identical to forming the zero
columns. The Newton matrix is then `[[M_aa, 0], [M_ta, I]]`; `Sdirk` factors only the active
block and obtains the ledger rows of each update by substitution. That is the same update in
exact arithmetic, but not bit for bit: partial pivoting over the whole matrix could take a pivot
from a ledger row.

**Jacobian reuse.** With `newton_reuse = θ > 0` the Jacobian of a step whose last Newton update
contracted by at most `θ` (ratio of the last two update norms) is kept for the next step, and
the next step's stage increments start from the previous step's converged increments. Simplified
Newton converges to the same stage solution with any iteration matrix that keeps it contracting
[src:hairer-wanner-1996-solving-odes-ii-stiff], Section IV.8; the Jacobian sets only the rate, so the solution moves only
within the Newton tolerance `newton_tol`. A step on a kept Jacobian that fails in any way
(budget spent, stalled update, non-finite stage) is repeated from its start on a fresh Jacobian
and then follows the recovery below unchanged, so reuse adds no halving and no failure. The
linear-invariant argument below holds for a kept Jacobian as for a fresh one (`cᵀ J = 0` at
every state), so the balances still close to rounding. The engines use `θ = 0.01`: at the
mean-value level about one step in 170 forms a Jacobian, at the crank-angle level (eight
substeps per tick) about one in 23, and Newton takes on average 4.8 instead of 4.4 iterations
per step. A violation report carries what the integrator carried into the tick (the kept
Jacobian and stage increments), so `replay_tick` still reproduces a violation bit for bit.

**Evaluations that repeat.** A Jacobian column perturbs one state; every volume point and edge
output that does not read it comes out bit for bit as at the base point. The air path keeps the
last point of each volume keyed by the bits of its `(m, m_b, U, T_guess)`, and the last output
of each restriction, cooler, compressor, turbine and mean-value cylinder bank keyed by the bits
of its node points and the states it reads; a key that matches returns the stored value and the
bookings into rates, ledger and signals run as before, so the result is bit-identical. What else
an edge reads (parameters, held inputs, fault hooks, guesses) changes only through the air
path's mutators, which clear the stored outputs.

**Linear invariants under simplified Newton.** If `cᵀ f(y) = 0` for all `y` (a conservation
law), the forward-difference Jacobian satisfies `cᵀ J = 0` to rounding. A Newton update solves
`(I − h γ J) ΔK = r` with `cᵀ r = −cᵀ K` (since `cᵀ F = 0`), so `cᵀ ΔK = cᵀ r` and `cᵀ (K + ΔK)
= 0` after every iteration, converged or not. Runge–Kutta methods preserve linear invariants
[src:hairer-lubich-wanner-2006-geometric-numerical-integration], and this extends it to the
inexact Newton solution. Mass, burned-gas mass and energy balances including the ledger
therefore close to rounding whatever the Newton tolerance; test A2 checks this.

**Newton failure.** `Sdirk::step` handles a failed Newton attempt itself: it replaces the step
with two half-steps, each with a Jacobian formed at its own start, recursing only on the half
that fails, up to `max_halvings` levels (default 10); `StepStats` reports the subdivisions and
the smallest substep, and each tick with subdivisions is an event-log entry. A component that
rejects a Newton iterate (for example a burned fraction pushed outside its tolerance) makes the
right-hand side return NaN derivatives, which counts as a failed attempt; the same rejection at
the start of a step is a real error. A `NewtonDidNotConverge` that survives all halvings is an
invariant violation of kind `solver`. Every decision depends only on computed values, so it is
deterministic.

**Explicit alternative.** `Rk4` with `N_f ≥ ceil(1.5 · Δt · ρ / 2.78)`, where `ρ` is the
Gershgorin bound `max_i Σ_j |J_ij|` of the dynamic block of the Jacobian at the build's
reference operating point (rated steady state) and 2.78 RK4's real-axis stability limit. It is
the independent cross-check in C1 and the faster choice for forward-mode configurations without
small volumes.

**Estimated stiffness, Deere, rated point** (assumed volumes 3 L `ci`, 5 L `co`, 8 L `im`, 4 L
`em`, 10 L `to`): compressor flow state 5.8·10³ s⁻¹ (LiU slope, scaled by the map scaling of
[turbomachinery](turbomachinery.md) Section 10); `ci` 1.1·10³ s⁻¹ (5.2); `co` through the CAC
pressure drop (13 kPa at 0.18 kg/s, fact `air.cac.pressure_drop.max`) about 1.8·10² s⁻¹; `to`
through the 7.5 kPa exhaust back pressure (fact `rating.test_exhaust_backpressure`) at 700 K
about 3·10² s⁻¹. `Rk4` at `Δt = 1 ms` therefore needs `N_f ≥ 4` with the backward compressor
and `N_f ≥ 1` without; `Sdirk` needs `N_f = 1` for stability and C1 decides accuracy.

### 6.3 Crankshaft and actuators

The crankshaft and actuator states are part of `y_f` and share its integrator. Their time
constants (crank speed under load: hundreds of ms; actuators: tens of ms) are non-stiff at a
1 ms tick, so putting them on the implicit integrator costs one Jacobian column each and buys a
single code path. In `mode = "speed"` the crank speed is an input, not a state.

### 6.4 Ledger

Every term written into a volume's `VolumeRate` that is not a stream between two plant volumes
goes through a ledger slot, so the assembled balances are complete by construction:

| Slot | Rate | Source |
|---|---|---|
| `m_bnd[j]`, `mb_bnd[j]`, `h_bnd[j]` | `W`, `W f`, `W h` of each boundary edge, positive into the plant | restrictions, compressors, turbines at boundaries |
| `fuel_m`, `fuel_e` | `W_fuel`, `P_fuel` | cylinders |
| `mb_created` | `W_b,created` | cylinders |
| `w_ind` | `P_ind` | cylinders → crank |
| `q_wall` | `Q_wall` | cylinders → thermal metal and oil split |
| `w_c[i]`, `w_t[i]` | `P_c`, `P_t` per machine | compressor, turbine → shaft |
| `q_cooler[i]` | duty of each cooler | → coolant or cooling air |
| `q_gas_wall[i]` | gas-to-wall heat per walled volume | → wall node |
| `w_fric`, `w_acc`, `w_load` | crank friction, accessory and load power | crank |
| `w_fric_tc[i]` | shaft bearing friction | → oil |

Deere: two boundary edges (air filter and exhaust restriction; the turbine discharges into
`to`, not a boundary) × 3 = 6, plus `fuel_m`, `fuel_e`, `mb_created`, `w_ind`, `q_wall`, `w_c`,
`w_t`, `q_cac`, `q_gas_wall_em`, `w_fric`, `w_acc`, `w_load`, `w_fric_tc` = 19 slots. The
heat-carrying subset is what `LedgerPowers` of the thermal network reads.

The sink: `fn stream(&mut self, slot: Option<Slot>, from: Node, to: Node, s: &Stream)` adds to
both nodes' rates (or the one volume plus the boundary slot) and `fn power(&mut self, slot,
vol, p)` adds to one volume and its slot with opposite sign. Components never touch `rates`
directly.

Re-basing to zero at each tick boundary (step 9) makes `E_j(t_{k+1}) − E_j(t_k) = E_j(t_{k+1})`
exactly and keeps the stored magnitudes at one tick's worth: 50 kW over 1 ms is 50 J, rounding
`≈ 7·10⁻¹⁵ J`, whereas an unreset ledger after 1000 h at 50 kW holds `1.8·10¹¹ J` with a
rounding step of `3·10⁻⁵ J`, a relative error `6·10⁻⁷` per tick read. Cumulative totals live in
the invariant monitor as Neumaier-compensated sums.

### 6.5 Convergence studies

Each integrator choice is accepted on a study recorded with the parameter set and build id.
Errors are measured against a reference run, never against a coarser run.

| Study | Configuration | Varied | Reference | Measured | Expected | Acceptance |
|---|---|---|---|---|---|---|
| C1 air path | Deere, crank `speed` at 2200 rpm, thermal frozen, fuel step from 50 % to 100 % of rated at `t = 0.1 s` | `N_f ∈ {1, 2, 4, 8, 16, 32}` at `Δt = 1 ms`, for `sdirk3`, `sdirk2`, `rk4` | `DormandPrince`, `rtol = 10⁻¹²`, same tick structure | `p_im`, `ω_tc`, `T_em` at `t = 1.0 s` | slopes ≈ 3, 2, 4 where `h_f λ_max ≪ 1`; lower (order reduction of SDIRK on stiff components [src:hairer-wanner-1996-solving-odes-ii-stiff]) at `h_f λ_max ≳ 1`, reported | the default `N_f` gives relative error ≤ 10⁻⁴ in all three; the two integrator families agree to 10⁻⁴ |
| C2 tick | Deere, crank `free` with dynamometer load at rated torque, warm-up from 298 K for 600 s | `Δt ∈ {0.25, 0.5, 1, 2, 5, 10} ms`, `h_f` fixed at 1 ms where `Δt ≥ 1 ms` | `Δt = 0.125 ms` | `T_c`, `T_o`, `T_metal` at 600 s, `ω_e` over time | order 1 (splitting); error ≈ `Δt · |dT/dt|` ≈ 2·10⁻³ K at 10 ms for `dT/dt ≈ 0.2 K/s` | ≤ 0.05 K at the chosen tick |
| C3 controller rate | as C2 with the controller in the loop | `Δt ∈ {1, 2, 5, 10} ms` | none (modelling choice, not error) | governor response, overshoot | — | reported, not asserted: the delay is part of the modelled controller |
| C4 thermal step | thermal network alone with constant ledger powers | `h ∈ {Δt, 10 Δt, 100 Δt}` | `Rk4` at `Δt/10` | `T_c` at 600 s | order 4 away from thermostat kinks | ≤ 10⁻⁶ K at `h = Δt` |
| C5 steady | Section 11 | Newton tolerance | time-marched steady state | all states | agreement | 10⁻⁶ relative |

Kinks (thermostat play, compressor region switches, choked/unchoked transitions) lower the
observed order locally; each study places its measurement interval where none occurs or
reports the number of kink crossings with the result.

## 7. Controller coupling

- **Macro step.** The controller base tick is `Δt`; tasks at slower rates run on ticks `k`
  divisible by `rate_s / Δt` (required integer at build), in fixed priority order within a tick.
- **One-tick delay.** `u_k`, computed from samples at `t_k`, is applied during `[t_{k+1},
  t_{k+2})`; the plant over `[t_k, t_{k+1})` uses `u_{k−1}`. `u_{−1}` is the scenario's initial
  command set. The architecture's statement that controller outputs reach the plant one tick
  later is this rule; it removes any loop between controller and plant.
- **Actuators.** Positions are plant states with `dx/dt = (clamp(u) − x)/τ_a`. Saturation acts on
  the command; rate limits, where documented, are a smooth `tanh` bound on `dx/dt` with the
  documented rate. Fuel quantity and injection timing act without lag at the mean-value level.
  Stuck actuators are faults that replace `u` by the stuck position.
- **Sensors.** Sensor chains run at tick boundaries only, on `signals(t_k)` from the
  tick-boundary evaluation: the plant value at the mounting location (a signal named in
  `[[sensor_location]]`), then the element dynamics as an exact discrete update over `Δt` with
  the input held, transfer function, wiring, input circuit and ADC. Their states are not in
  `y_f`. Intra-tick events (crank teeth) come from the crank-angle level or from interpolating
  `θ` between tick boundaries with cubic Hermite interpolation of `(θ, ω_e)` at both ends; that
  belongs to the sensor design.
- **Randomness.** Noise and random faults draw from a counter-based generator keyed by
  `(seed, stream id, tick index)` [src:salmon-2011-sc11-random123-counter-based-prng], where the
  stream id is a stable hash of the consumer's id from the topology or sensor configuration.
  No draw depends on call order.

## 8. Invariant monitoring

### 8.1 Checks

At step 3 of each tick, for the tick just completed (`y⁰ = y_f(t_k)`, `y¹ = y_f(t_{k+1})`,
ledger values `L_j` before re-basing):

| Check | Residual | Bound | Cost per tick |
|---|---|---|---|
| M: gas mass | `r = Σ_v (m¹ − m⁰) − Σ_j M_bnd,j − M_fuel` | `|r| ≤ 8 ε (N_f + 1) n_terms · s`, `s = Σ_v (m⁰ + m¹) + Σ |ledger terms|` | ≈ 3 (n_vol + n_bnd) flops |
| B: burned-gas mass | `Σ_v (m_b¹ − m_b⁰) − Σ_j Mb_bnd,j − Mb_created` | same form | same |
| E: gas energy | `Σ_v (U¹ − U⁰) − Σ_j H_bnd,j − E_fuel + W_ind + Q_wall + Σ Q_cooler + Σ Q_gas_wall − Σ W_c + Σ W_t` | same form with `s` over `|U|` and `|E_j|` | ≈ 3 (n_vol + n_ledger) flops |
| K: turbo shaft | `½ J (ω¹² − ω⁰²) − (W_t − W_c − W_fric,tc)` | `10⁻⁶ · (|W_t| + |W_c| + |W_fric,tc|) + J |Δω_k| |Δω_k − Δω_(k−1)| + 10⁻⁹ J` (integration error: the methods conserve `½ J ω²` only to their local error `≈ C J h³ ω̇ ω̈`, `C < 1`, which the second term estimates from this and the previous tick's speed change `Δω`; it vanishes in steady running and stays orders below a missing work term; margin confirmed in C1) | 10 flops |
| C: crankshaft | `½ J_e (ω_e¹² − ω_e⁰²) − (W_ind − W_fric − W_acc − W_load)` | same form | 10 flops |
| T: thermal | `Σ_n (E_n(T¹) − E_n(T⁰)) − Σ ledger in + Σ losses` with node energies from `C T` (metal, wall) and `Coolant::energy_j_per_m3` | `10⁻⁹ · Σ |terms|` (RK4 error at `h/τ ≈ 10⁻⁴`) | ≈ 30 flops |
| Cumulative M, B, E | the same residuals summed with Neumaier compensation since `t = 0` | `10⁻¹⁰ · Σ_k s_k` (drift detector) | 4 flops each |
| Range | per volume `p ∈ [10³, 10⁷] Pa`, `T ∈ [T_MIN_K, T_MAX_K]`, `f ∈ [0, 1]`; shafts `ω ∈ [−0.01 ω_max, 1.5 ω_max]`; crank `ω_e ∈ [−1, 1.5 ω_high_idle]`; thermal `T ∈ [200, 600] K` for metal, coolant, oil and thermostat wax, exhaust manifold wall `T ∈ [200, 1200] K` (it faces exhaust gas and runs near 690 K at the Deere's rated point); actuators `[x_min − 10⁻⁹, x_max + 10⁻⁹]`; bounds overridable per component in the topology | as listed | read from `signals(t_k)`, already computed: ≈ 2 compares per entry |
| Finite | every entry of `y_f`, `y_s`, `signals` | `is_finite` | n compares |
| Solver | Newton failure after retries (6.2) | — | flag |

Order: finiteness first (a non-finite state would otherwise surface as a balance
residual), then M, B, E, each checked per tick before its residual enters the cumulative
total, then K, C, T and the ranges. Checking the cumulative total first would report a
missing ledger term as a `cumulative_*` drift, without its `terms`, because one tick's
residual already exceeds the far smaller drift bound. A tick that ends non-finite after a
component rejected a stage state is reported as `non_finite` naming that component, the
first one that rejected in the tick: the NaN derivatives of a rejection reach every
state, so the first non-finite entry of `y_f` would name an innocent volume.

`n_terms` is the number of addends in the residual and `s` the sum of their magnitudes, so the
bound is a forward rounding-error bound with a factor 8 margin: for Deere at `N_f = 1` and 25
terms it is `8 · 2.2·10⁻¹⁶ · 2 · 25 ≈ 9·10⁻¹⁴` relative. A missing ledger slot or a sign error
in any stream produces a residual of the size of the term itself, eight or more orders above
the bound.

All checks together cost about 300 flops per tick, below the cost of one right-hand-side
evaluation, against 26 evaluations per tick for `Sdirk` at `N_f = 1`: under 1 % of the run.

**Audit mode** (tests and debugging only, `--audit`): after every `rhs` call, `Σ_v rates +
ledger` is checked to cancel to rounding, which pins a violation to the evaluation and component
that produced it. Cost: one extra pass over rates per evaluation, about 5 %.

Non-finite values inside the integrator already return `SolveError::NonFinite` from `esim-solve`;
the assembly converts it into a violation of kind `non_finite` with the stage that produced it.

### 8.2 Violation report

A violation stops the run after writing `violation.json` next to the logs and flushing the logs:

| Field | Content |
|---|---|
| `kind` | `mass`, `burned_mass`, `energy`, `shaft_energy`, `crank_energy`, `thermal_energy`, `cumulative_*`, `range`, `non_finite`, `solver` |
| `tick`, `t_s`, `substep`, `newton_iteration` | where it happened (`substep` and iteration for integrator-reported errors) |
| `component`, `quantity` | topology id and state or signal name, when the check is local |
| `value`, `bound`, `scale` | residual or value, its bound, the scale `s` |
| `terms` | for balances: every addend with its ledger slot name |
| `y_f_start`, `y_f_end`, `y_s_start`, `y_s_end` | full state vectors with names |
| `held_inputs` | commands `u_{k−1}`, boundary points, load, thermal temperatures held over the tick |
| `signals_start` | `signals(t_k)` |
| `t_guess_start` | the volume and cylinder-out temperature guesses the tick started from |
| `thermal_start` | the thermal network at `t_k`: its held inputs, wear and committed thermostat play state |
| `history` | path of a Parquet file with the last 1000 ticks of states and signals, kept in a ring buffer allocated at start |
| `run` | scenario hash, seed, build id, parameter-set hash, integrator settings |

The report reproduces the failing tick on its own: `esim.replay_tick(report)` (Section 10)
restores `y_f_start`, `y_s_start`, the held inputs, the temperature guesses and the thermal
network, clears the cumulative totals, and runs that one tick in audit mode. The guesses and
the play state are part of the report because the temperature inversion's last bits depend
on its starting guess (4.2) and the thermostat lift on the committed play state; without
them the replay is close but not bitwise.

## 9. Outputs

### 9.1 Logs

| Log | Rows | Columns | Rate |
|---|---|---|---|
| Truth | one per sampling tick | `tick` (u64), `t_s` (f64), every entry of `y_f` and `y_s` by name, every signal, held inputs, ledger powers of the tick | every `truth_every_ticks`; default 10 (100 Hz at 1 ms) |
| Measured | one per sampling tick | ADC counts (integer), processed engineering values, commands, fault code states (u8), lamp states | every `measured_every_ticks` |
| Events | one per event | `tick`, `t_s`, `kind`, `source` id, payload as UTF-8 JSON | as they happen |
| Bus capture | candump text | per the datalink design | per frame |

Sampling is decimation at tick boundaries, never interpolation, so each logged value is a value
the plant or controller actually had. Ledger columns hold the tick's average powers, so energy
budgets can be summed from the log exactly when the truth rate equals the tick rate; at lower
rates the truth log also carries the cumulative compensated totals from the monitor.

### 9.2 File format

Apache Parquet: column chunks in row groups with file metadata written after the data, which
allows single-pass writing [src:apache-parquet-file-format]. Settings: row groups of 65 536
rows, float columns as `DOUBLE` with plain encoding plus `ZSTD` level 3, integers `INT64`/`INT32`,
no dictionary for floats, no statistics that depend on write timing, fixed `created_by` string
(`esim <build id>`). Key-value metadata on every file:

| Key | Value |
|---|---|
| `esim.scenario_hash`, `esim.seed`, `esim.build_id`, `esim.params_hash` | run identity (architecture, "Outputs") |
| `esim.tick_s`, `esim.rate_ticks`, `esim.integrator` | timing and numerics |
| `esim.units` | JSON object column name → unit |
| `esim.provenance` | JSON object parameter name → class and facts (truth log only) |
| `esim.layout` | JSON array of state names in `y_f`, `y_s` order |

Writing happens on a dedicated writer thread fed through a bounded channel of preallocated row
batches; the simulation thread never waits for I/O unless the channel is full, and the data's
order is fixed by the tick index.

### 9.3 Determinism

- Single-threaded simulation per run; parallelism only across runs (fleets, batch steady
  states), each with its own plant and generator key.
- Fixed evaluation and summation order (declaration order); no `HashMap` iteration anywhere on
  a numeric path; `BTreeMap` or vectors at build.
- `libm` for transcendentals (as in `esim-flow` and the component designs), `f64::sqrt`
  (correctly rounded), no fast-math, no explicit fused multiply–add, no target-specific
  intrinsics in numeric code.
- Time from the integer tick counter; no accumulated `t += Δt`.
- Random numbers counter-based (Section 7).
- Parquet files written with fixed settings and metadata, so identical runs give identical file
  bytes.

### 9.4 Hashes

`params_hash` is SHA-256 over a canonical serialization of the parsed parameter set (keys
sorted, floats as shortest round-trip decimal, provenance included); `scenario_hash` the same
for the scenario; `build_id` the crate version and the source revision embedded at compile time.

## 10. Python boundary

Crate `crates/esim-py` (`cdylib`, PyO3, built with maturin), Python module `esim`
[src:pyo3-user-guide-0-23]. Arrays cross as NumPy `float64` arrays. Long calls release the
interpreter lock. Kernel errors map to exceptions: `esim.BuildError`, `esim.ParameterError`,
`esim.SolveError`, `esim.InvariantViolation` (carries the report as a dict).

```python
import esim

params = esim.ParameterSet.from_toml(path)          # checks unit strings against suffixes
plant = esim.Plant(topology_path, params)
plant.layout                                         # list of (name, unit, block)
plant.signal_names                                   # list of (name, unit)
plant.rhs(t, y_f, held)        -> np.ndarray         # one evaluation, for calibration and tests
plant.signals(t, y_f, held)    -> np.ndarray
plant.initial_state(init)      -> (y_f, y_s)         # from p, T, f, speeds

sim = esim.Simulation(plant, scenario_path, seed=7, out_dir=path, audit=False)
sim.step(n_ticks)                                    # returns the new tick index
sim.run()                      -> esim.RunSummary    # hashes, paths, retries, wall-time-free stats
sim.state                      -> (y_f, y_s)
esim.replay_tick(report_dict)  -> esim.TickTrace     # every rhs call of the failing tick

op = esim.OperatingPoint(speed_rad_per_s=230.38, fuel_kg_per_cycle=..., ambient=..., commands={...})
esim.steady_state(plant, op, guess=None)       -> esim.SteadyResult
esim.steady_states(plant, ops, threads=8)      -> list[esim.SteadyResult]   # order of ops kept

# Kernel equations for the parameter build, so derivations use the plant's own formulas
esim.flow.orifice_mass_flow(area_m2, cd, p_up_pa, t_up_k, p_down_pa, gas)
esim.thermo.WorkingGas(...).h_j_per_kg(t_k, f)
esim.plant.HeatExchanger.from_design(...); esim.plant.Friction.calibrate_a0(...)
```

`SteadyResult` holds `y`, `signals`, residual norm, iterations and a converged flag.
`steady_states` runs points in parallel and returns results in input order; each point is
independent, so the results do not depend on `threads`.

Consumers:

| Consumer | Uses |
|---|---|
| Parameter build (`tools/params`, package `esim_params`) | kernel equations to invert design points; writes `params.toml` (until the boundary exists, the kernel-equation derivations run in `crates/esim-bench`, Section 2.1) |
| Calibration | `steady_states` over the full-load table points with candidate parameter sets built in memory (`ParameterSet.from_dict`), objective in Python; as built, `esim-calibrate` in `crates/esim-bench` (fixed-point loop over the steady points, Rust) |
| Validation | `steady_states` at the validation points of [validation](../validation.md), compared with facts; reports carry `params_hash` and the fact keys; as built, `esim_bench::validate` and `esim-report` |
| Scoring harness | `Simulation.run`, then reads the Parquet logs (truth and measured) with any Parquet reader; never reads kernel memory |

### 10.1 Units

Facts keep their source units; conversion happens in `esim_params.units`, in one table from
source unit to SI with factor and offset, and pressure conversion that requires `pressure_ref`:
a `gauge` value needs an explicit barometric reference argument (a fact key or a scenario value),
`differential` values convert without offset, and a missing `pressure_ref` on a pressure is an
error. Every conversion is tested with values from the fact files:

| Fact | Source value | SI value |
|---|---|---|
| `geometry.bore` | 106 mm | 0.106 m |
| `geometry.displacement` | 4.5 L | 4.5·10⁻³ m³ |
| `rating.rated_speed` | 2200 rpm | 230.383 461 rad/s |
| `air.intake_flow` | 8.3 m³/min | 0.138 333 m³/s |
| `air.exhaust_temp` | 463 °C | 736.15 K |
| `cooling.heat_rejection` | 46.4 kW | 46 400 W |
| `air.intake_manifold_pressure` | 135.8 kPa gauge, with `rating.test_barometer` 99 kPa | 234 800 Pa absolute |
| fuel 20 kg/h (energy balance) | 20 kg/h | 5.555 56·10⁻³ kg/s |

The kernel never converts units. It rejects a parameter whose `unit` does not match its
identifier suffix, so a value converted twice or not at all fails at load, and a test feeds it
deliberately wrong units (`area_m2` with `unit = "mm2"`) to check the rejection.

## 11. Steady operating points

A steady operating point is a state with `f(y) = 0` for given inputs: crank speed prescribed
(dynamometer speed mode) or load torque given, fuel and actuator positions given (open loop; the
calibration chooses them), ambient given. The unknowns are the dynamic states of `y_f` without
ledger, crank phase or actuator states (actuators sit at their commands), and the thermal
states. The thermal network receives the instantaneous ledger rates `Q_j(y_f)` instead of tick
averages, which is the same at steady state. The thermostat play state is an input
(`opening` branch for points approached by warm-up, the default).

Method: pseudo-transient continuation [src:kelley-keyes-1998-pseudo-transient-continuation]

```text
(I / δ_n − J(y_n)) Δy = F(y_n),     y_{n+1} = y_n + Δy
δ_{n+1} = δ_n · ‖F(y_n)‖_w / ‖F(y_{n+1})‖_w, at least doubled when the residual falls
                                             (switched evolution relaxation), δ_0 = 10⁻³ s
‖F‖_w = max_i |F_i| τ_i / (atol_i + rtol |y_i|)
```

with `J` by forward differences (the same routine as `Sdirk`), factored by
`esim_solve::LuFactors`, `rtol = 10⁻¹⁰`, `atol` per state kind (mass 10⁻¹² kg, energy 10⁻⁶ J,
speed 10⁻⁶ rad/s, flow state 10⁻¹² kg/s, temperature 10⁻⁹ K, the coolant energy of the
coolant-enthalpy state 10⁻⁶ J) and `τ_i` a state-kind time scale (1 ms for air path and
shafts, 1 s for thermal states) that puts the rows on one footing. For small `δ` this is
implicit Euler time marching, for large `δ` Newton's method; the SER rule moves from one to
the other as the residual falls. The pure SER ratio grows `δ` only as fast as the residual
falls, which in the implicit-Euler phase is a few percent per iteration; the minimum doubling
reaches the Newton regime from `δ_0` within the iteration budget (A6: 16 iterations). A
rising residual shrinks `δ` by the SER ratio and keeps the step, because the transient of an
engine with thermal states raises the residual for many iterations before it falls; shrinking
by a fixed factor there collapses `δ` to zero. A step that produces a non-finite or
out-of-range state, or one a component rejects, is rejected and `δ` divided by 4.

Air path and thermal network are one system: every residual evaluation holds the thermal
temperatures of its own iterate (metal, oil and exhaust wall for the cylinders, friction and
walls; the coolant temperature as the cold-side inlet of `cold = "coolant"` coolers) before
it evaluates the air path, and feeds the air path's instantaneous ledger rates to the network.
Evaluating the air path at caller-held temperatures would solve a different system, whose
solution is not steady once the tick loop holds the solved temperatures.

Converged when both hold: the Newton update `|Δy_i| ≤ atol_i + rtol |y_i|` for all `i`, and
the physical residuals are small: per volume `|dm/dt| ≤ 10⁻⁹ Σ|W|` and `|dU/dt| ≤ 10⁻⁹ Σ|W h|`
over its edges, per shaft `|J ω dω/dt| ≤ 10⁻⁹ (|P_t| + |P_c|)`, for a free crank the same over
its indicated, friction, accessory and load powers, per thermal node `|C dT/dt| ≤ 10⁻⁹ Σ|Q|`
(the wax node has no capacity: `|T_c − T_wax| ≤ 10⁻⁹ (|T_c| + |T_wax|)`). The last update is
applied to the result.

Initial guess: from the previous point of a sweep (continuation in speed and fuel), or from a
cold guess (all volumes at ambient `p`, `T`; exhaust at ambient pressure and 600 K; `ω_tc` at
20 % of `ω_max`; thermal at the thermostat opening temperature). A forward-compressor plant is
solved first and its solution seeds the backward-mode solve (`W_c` from the forward flow).

Time marching is the cross-check (C5, A6): run the full assembled plant with the same held
inputs until the convergence criterion above holds; with closed thermostat the slowest thermal
mode is 4337 s ([thermal and friction](thermal-and-friction.md), "Time constants"), so a
marched steady state costs millions of ticks and is used only in tests.

## 12. Test plan

Expected values come from analysis or independent computation, never from a previous run of
the same code.

### 12.1 First end-to-end case: two volumes and an orifice (A1–A3)

Rig: volume A, 2 L, at 300 kPa, 300 K, `f = 0`; volume B, 1 L, at 100 kPa, 300 K, `f = 0.3`;
restriction A–B with `A = 10⁻⁵ m²`, `C_d = 0.8`; adiabatic rigid volumes; `esim-thermo`
`WorkingGas` with variable properties; no boundaries, no ledger beyond its own audit; tick 1 ms.

- **A1 Conservation every step.** For `sdirk3`, `sdirk2` and `rk4`, `N_f ∈ {1, 4}`, 200 ticks:
  after every tick `|Σm − Σm₀| ≤ 10⁻¹⁵ · Σm₀ · k`, the same for `Σm_b` and `ΣU` (scale `Σ|U|`),
  where `k` is the tick count; the invariant monitor reports no violation.
- **A2 Linear invariants under inexact Newton.** As A1 with `sdirk3`, `newton_tol = 10⁻³` and
  `newton_max_iter = 1`: the balances still close to the same bound (Section 6.2), while the
  state differs from the tight-tolerance run by far more than rounding.
- **A3 Final equilibrium.** Run to 1 s. The gas left in A expands isentropically (an adiabatic
  well-mixed volume that only discharges keeps its specific entropy), so the expected final
  state solves: `s_A(T_A, p_f) = s_A(300 K, 300 kPa)`, `m_A = p_f V_A / (R T_A)`, `m_B = m₀ − m_A`,
  `U_B = U₀ − m_A u_A(T_A)`, `p_f = m_B R_B T_B / V_B` with `T_B` from `u_B`, solved by bisection
  in `p_f` with `esim-thermo` (B's composition from its burned-gas mass balance). Expected with
  constant `γ = 1.4`, `R = 287 J/(kg K)` and `f = 0` for orientation: `p_f = 233.333 kPa`,
  `T_A = 279.21 K`, `T_B = 352.48 K`, `m_A = 5.8235 g`, `m_B = 2.3065 g`. Assert the kernel
  final state against the `esim-thermo` solution to 10⁻⁶ relative in `p` and `T`.
- **A4 Convergence order.** Over `t ∈ [0, 0.05] s`, where the orifice stays choked (pressure
  ratio rises from 0.333 to about 0.468 with the constant-property estimate, below the critical
  0.528), the drift of A's specific entropy is pure integration error. By setting the tick to
  `h_f` and `N_f = 1`: observed order (least-squares slope) of the entropy drift and of
  `p_A(0.05 s)` against `DormandPrince` with `rtol = 10⁻¹³`: `sdirk3` 3 ± 0.2 and `sdirk2`
  2 ± 0.2 with `h_f ∈ {5, 2.5, 1.25, 0.625, 0.3125} ms`, `rk4` 4 ± 0.2 with `h_f ∈ {25, 12.5,
  6.25, 3.125} ms`. The steps must divide 0.05 s: 4 ms does not (12.5 ticks). On this smooth,
  non-stiff interval `rk4`'s error in `p_A` is 4·10⁻⁸ Pa at 3.125 ms, 1.3·10⁻⁹ Pa at
  1.25 ms and at rounding (≈ 10⁻¹⁰ Pa, 4·10⁻¹⁶ relative) below 1 ms, so the sub-millisecond
  steps measure rounding, not order. Orientation values (constant properties): `p_A(0.05 s) ≈
  283.65 kPa`, `p_B ≈ 132.69 kPa`; initial flow 5.60 g/s.
- **A5 Stiffness and the violation path.** As A1 with B shrunk to 1 cm³. `sdirk3` at `N_f = 1`
  runs 1 s without violation and reaches A3's analogue; `rk4` at `N_f = 1` stops with a violation
  report of kind `non_finite` or `range` naming volume `b`, before `t = 0.1 s`. The report
  contains every field of 8.2, and `replay_tick` on it reproduces the same violation bitwise.

### 12.2 Steady states (A6–A7)

- **A6 Flow-through rig.** Boundary 200 kPa, 300 K → restriction (`10⁻⁵ m²`, `C_d = 0.8`) →
  1 L volume → identical restriction → boundary 100 kPa. Steady: equal flows and equal enthalpy,
  so `T_v = 300 K` to 10⁻¹²; `p_v` from bisection on the kernel's orifice function, ≈ 162.55 kPa
  and `W` ≈ 2.98 g/s with constant `γ = 1.4`. The steady solver converges in ≤ 20 iterations
  from the cold guess; time marching until the physical residuals are below 10⁻¹¹ agrees to
  10⁻⁹ relative in `p_v` and `T_v`. Marching only to the solver's 10⁻⁹ leaves a state error of
  the residual bound times `2 W τ / m` (≈ 1 for this rig): 1.07·10⁻⁹ measured, the tolerance
  itself. `U` is not compared relatively: it is measured from the energy reference at
  298.15 K, so near 300 K it is close to zero and its relative difference is no measure.
- **A7 Engine points.** LiU Diesel 2 configuration (M2) at the published steady points:
  `steady_state` and time marching agree to 10⁻⁶ relative in all states; forward and backward
  compressor modes give the same steady state to 10⁻⁸ relative on the stable branch. Deere at
  rated (2200 rpm, crank in speed mode, rated fuel 20 kg/h): converges from the cold guess and
  by continuation along the full-load table speeds 2200 → 1000 rpm.

### 12.3 Assembled plant (A8–A11)

- **A8 Whole-engine conservation.** Deere, crank `free`, scripted fuel and load steps for 30 s
  with thermal network active and audit mode on: no invariant violation; gas balances M, B, E
  within the rounding bound every tick; K, C and T within their bounds; the cumulative residuals
  below `10⁻¹²` of throughput at the end.
- **A9 Ledger completeness.** Remove one ledger registration (test-only plant hook that drops the
  cooler's slot): the energy check fails on the first tick with residual equal to the cooler duty
  over the tick within 10⁻⁹ relative, and the report's `terms` lists the slots present.
- **A10 Energy closure at steady state.** Deere rated steady point: `P_fuel = P_brake + Q_coolant
  + Q_cac + Q_exhaust_wall + Q_surfaces + H_exhaust − H_intake` to 10⁻⁹ relative of `P_fuel`,
  using the steady solver's ledger rates. The individual terms are compared with the rated energy
  balance (heat to coolant 46.4 kW, CAC heat 14.3 kW, friction 22 kW without the fan
  [src:deere-4045hf285-performance-curve-86kw-2006 p.2]) in validation, not here.
- **A11 Controller delay.** Plant with one actuator (`τ_a = 20 ms`) and a controller that sets
  `u_k = 1` at `k = 100`: the actuator state is exactly its initial value through `t_101` and
  follows `1 − exp(−(t − t_101)/τ_a)` afterward within the integrator's error (`rk4`, `N_f =
  1`, `Δt = 1 ms`); a sensor on the actuator position reads the plant value at `t_k` exactly.
  The error is not 10⁻⁹: `rk4` multiplies `1 − x` by `R(z) = 1 + z + z²/2 + z³/6 + z⁴/24` per
  step with `z = −Δt/τ_a = −0.05`, which differs from `e^z` by `|z|⁵/120 = 2.6·10⁻⁹`, so after
  `n` steps the error is `n |z|⁵ e^{−n|z|} / 120`, at most 1.9·10⁻⁸ at `n = 20`. The test
  asserts 2·10⁻⁸ against the exponential and 10⁻¹⁴ against the exact discrete solution
  `1 − R(z)^n`, which pins the delay to the tick.

### 12.4 Determinism (A12–A14)

- **A12 Rerun.** The same Deere 60 s scenario run twice in one process and once in a fresh
  process: Parquet files identical byte for byte (SHA-256).
- **A13 Threads.** A fleet of 16 runs with different seeds executed with 1 and with 8 worker
  threads: per-run files identical; `steady_states` over 20 points with `threads = 1` and `8`:
  bitwise equal results in input order.
- **A14 Generator keying.** A sensor with noise gives identical samples whether or not an
  unrelated noisy sensor is added to the configuration.

### 12.5 Build and boundary (A15–A17)

- **A15 Topology errors.** Unknown port, duplicate id, missing group, type mismatch, unit
  mismatch, actuator unreferenced, cooler with `cold = "coolant"` and no thermal network: each
  returns its `BuildError` naming the table id and field; no panic.
- **A16 Unit conversion.** The table of 10.1 as pytest cases in `esim_params`; a gauge pressure
  without a barometric reference raises.
- **A17 No allocation.** `rhs` and a full tick run under a counting global allocator in a Rust
  test: zero allocations after the first tick (log batches are preallocated; the writer thread
  is excluded). The in-memory truth log is sized from the run length at start and refuses a
  row past it with an error instead of growing.

## 13. Rust API sketch

New module `assembly` in `crates/esim-plant` (graph, layout, right-hand side); new crate
`crates/esim-sim` (configuration parsing with `serde` and `toml`, tick loop, invariant monitor,
logs with the `parquet` crate); new crate `crates/esim-py`. No allocation in any method called per
evaluation or per tick after start.

```rust
// esim-plant/src/assembly/mod.rs

/// Node of the flow graph: a control volume or a boundary.
#[derive(Clone, Copy)]
pub enum Node { Volume(u16), Boundary(u16) }

/// Algebraic edge between two nodes.
pub enum Edge {
    Restriction { orifice: Orifice, from: Node, to: Node, actuator: Option<u16>,
                  cooler: Option<CoolerLink>, slots: EdgeSlots },
    Compressor { c: Compressor, from: Node, to: Node, shaft: u16, flow_state: Option<u32>,
                 slots: EdgeSlots },
    Turbine { t: Turbine, from: Node, to: Node, shaft: u16, vgt: Option<u16>, slots: EdgeSlots },
    Cylinders { c: CylinderBank, intake: Node, exhaust: Node, slots: EdgeSlots },
}

pub struct CoolerLink { pub hx: HeatExchanger, pub cold: ColdSide, pub fouling: Fouling,
                        pub slot: u32 }
pub enum ColdSide { Coolant, CoolingAir, Ambient }

/// Offsets of each block in `y_f`; built once.
pub struct Layout {
    pub volumes: u32, pub n_volumes: u16,
    pub compressor_flows: u32, pub shafts: u32, pub crank: Option<u32>, pub phase: Option<u32>,
    pub actuators: u32, pub ledger: u32, pub n_ledger: u32, pub dim: u32,
    pub names: Vec<(String, &'static str)>,
}

/// Inputs held constant over one tick.
pub struct HeldInputs {
    pub commands: Vec<f64>,                 // sized at build; values written per tick
    pub boundaries: Vec<GasPoint>,
    pub load: Load,                          // torque (N m) or prescribed speed (rad/s)
    pub thermal: ThermalHold,                // T_c, T_o, T_w, T_metal (K), cooling-air flow (kg/s)
}

pub struct AirPath {
    gas: WorkingGas,
    volumes: Vec<ControlVolume>,
    edges: Vec<Edge>,
    shafts: Vec<Shaft>,
    crank: Option<Crank>,
    actuators: Vec<Actuator>,
    layout: Layout,
    held: HeldInputs,
    // scratch, sized at build
    t_guess: Vec<f64>,
    points: Vec<GasPoint>,
    rates: Vec<VolumeRate>,
    sink: LedgerSink,
    signals: Vec<f64>,
}

impl esim_solve::OdeSystem for AirPath {
    fn dim(&self) -> usize { self.layout.dim as usize }
    fn rhs(&mut self, t: f64, y: &[f64], dydt: &mut [f64]) { /* stages 1-4 of Section 4.1 */ }
    fn passive_tail(&self) -> usize { self.layout.n_ledger as usize }
}

impl AirPath {
    /// Tick-boundary evaluation: caches temperature guesses and fills `signals`.
    pub fn evaluate_boundary(&mut self, y: &[f64]) -> Result<(), PlantError>;
    pub fn signals(&self) -> &[f64];
    pub fn held_mut(&mut self) -> &mut HeldInputs;
    pub fn ledger_powers(&self, y_end: &[f64], dt_s: f64) -> LedgerPowers;
    /// Ledger slot rates of the last evaluation, for the steady solver.
    pub fn slot_rates(&self) -> &[f64];
}
```

```rust
// esim-sim

pub struct PlantSpec { /* parsed topology + parameter set, validated */ }
impl PlantSpec {
    pub fn from_toml(topology: &str, params: &str) -> Result<Self, BuildError>;
    pub fn build(&self) -> Result<Plant, BuildError>;
    pub fn params_hash(&self) -> [u8; 32];
}

pub struct Plant { pub air: AirPath, pub thermal: Option<ThermalNetwork>, pub settings: Settings }

pub enum AirPathIntegrator { Sdirk(Sdirk), Rk4(Rk4) }

pub struct Simulation {
    plant: Plant,
    y_f: Vec<f64>, y_s: Vec<f64>,
    integrator: AirPathIntegrator, thermal_rk4: Rk4,
    controller: Box<dyn Controller>,     // one call per tick, outside the RHS
    sensors: SensorBank, scenario: Scenario, rng_key: u64,
    monitor: InvariantMonitor, logs: LogWriters, tick: u64,
}

impl Simulation {
    pub fn new(plant: Plant, scenario: Scenario, seed: u64, out: LogConfig) -> Result<Self, SimError>;
    /// One tick, Section 6.1.
    pub fn step(&mut self) -> Result<(), SimError>;
    pub fn run(&mut self) -> Result<RunSummary, SimError>;
}

pub struct InvariantMonitor { /* bounds, Neumaier totals, ring buffer */ }
impl InvariantMonitor {
    pub fn check_tick(&mut self, ctx: &TickContext) -> Result<(), Box<ViolationReport>>;
}

#[derive(serde::Serialize)]
pub struct ViolationReport { /* fields of Section 8.2 */ }

pub enum SimError {
    Build(BuildError), Invariant(Box<ViolationReport>), Io(std::io::Error),
}

pub struct OperatingPoint { pub load: Load, pub commands: Vec<f64>, pub ambient: GasPoint,
                            pub thermostat_branch: Branch }
pub struct SteadyResult { pub y: Vec<f64>, pub signals: Vec<f64>, pub residual: f64,
                          pub iterations: u32, pub converged: bool }
pub fn steady_state(plant: &mut Plant, op: &OperatingPoint, guess: Option<&[f64]>)
    -> Result<SteadyResult, SimError>;
```

The controller is a trait object because it is called once per tick, outside the right-hand
side, where dynamic dispatch costs nothing measurable; everything inside the right-hand side is
static.

## 14. Assumptions

| Id | Assumption | Where used | Check |
|---|---|---|---|
| P1 | Deere volumes 3 L `ci`, 5 L `co`, 8 L `im`, 4 L `em`, 10 L `to`; no document gives them | stiffness estimates (6.2), initial parameter set | sensitivity of the validation quantities to ×0.5 and ×2 of each volume, reported with the validation |
| P2 | Lie splitting of air path and thermal network at the tick is accurate enough | 6.1 | C2 |
| P3 | Crank and actuators share the air-path integrator | 6.3 | C1 with crank free |
| P4 | Ledger re-based every tick | 6.4 | A8 cumulative residuals |
| P5 | Range bounds of 8.1 are physical limits, not operating limits | 8.1 | revisited per engine; overridable per component |
| P6 | Steady points use the opening branch of the thermostat | 11 | warm-up runs ending at the point, A7 |

## 15. Open risks

- **Jacobian cost with many volumes.** Dense forward differences scale as `n²` per step. At
  Engine 3 (EGR, VGT, aftertreatment volumes) `n_dyn` reaches about 35; if C1 then shows `Rk4`
  substepping cheaper at equal accuracy, the default switches per engine, recorded with the
  study. Jacobian reuse across substeps is the next option and needs no interface change.
- **Order reduction in the stiff components** may make `sdirk3` effectively first or second
  order for `p` in small volumes; the acceptance in C1 is on error, not order.
- **Tick-boundary command steps** excite the stiff modes each tick; the L-stable method damps
  them, but `rk4` at the stability limit may show small oscillations in logged `p`; C1 compares
  both.
- **Parquet writer determinism** depends on the writer library keeping byte-stable output across
  versions; the library version is part of `build_id`, and A12 catches changes.
