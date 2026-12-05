# ADR 0002: Fidelity levels

Status: accepted, 2026-12-05

## Context

The three uses need different resolution. Maintenance studies need thousands of simulated
hours per engine across fleets. Fault discrimination needs air-path, thermal and controller
dynamics. Software testing needs realistic datalink traffic, and for crank-based signals, tooth
timing at sub-millisecond resolution. Per-cylinder faults such as misfire or a drifting
injector exist only in a model that resolves cylinders.

One-dimensional gas dynamics and combustion CFD need runner geometry, port shapes and spray
data that manufacturers do not publish, so their extra detail would rest on assumptions. For
the three selected engines the documents give no valve timing angles, manifold volumes,
nozzle geometry or injection rate shape ([Deere 4045](../engines/deere-4045.md),
[Series 60](../engines/ddc-s60.md), [DT 466](../engines/navistar-dt466.md)). They do give the
crank target wheels the crank-angle level must reproduce: 45 teeth with a 3-tooth gap on the
Deere Level 16 [src:deere-ctm502-level16-hpcr-2015 p.168] and 60-2 on the DT 466
[src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.355]; the Series 60 tooth count
was not found.

## Decision

Two levels:

1. **Mean-value level (default).** Cycle-averaged plant with control volumes, restrictions,
   turbomachinery maps, cylinder maps, thermal model and crankshaft dynamics.
2. **Crank-angle level.** Single-zone cylinders resolved in crank angle, used for crankshaft
   speed fluctuation and crank and cam signals, for per-cylinder faults, and to generate the
   cylinder maps of the mean-value level.

No 1D gas dynamics and no CFD.

## Consequences

- Both levels share one calibration, and their agreement on cycle-averaged quantities is a
  verification check.
- Scenarios that need crank signals or per-cylinder faults run the crank-angle level, at a
  lower speed.
- Pressure-wave effects in manifolds, such as tuning and cylinder-to-cylinder imbalance from
  wave action, are outside the model.
