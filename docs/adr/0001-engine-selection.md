# ADR 0001: Engine selection

Status: accepted, 2026-12-05

## Context

The simulator models three diesel engines. Without access to the engines, every model parameter and every validation target must come from published documents, so the choice of engine decides how much of the model can rest on evidence rather than assumption. The three uses add requirements of their own: maintenance studies need OEM intervals, fluids and wear limits; fault discrimination needs sensor transfer functions, ECU I/O and fault-code trigger conditions; software testing needs documented datalink message sets.

Thirteen engine families were scanned and scored against eight weighted criteria. [The selection page](../engines/selection.md) holds the scores, the portfolio requirements and the gaps.

## Decision

| Engine | Registry id | Baseline variant | Milestone |
|---|---|---|---|
| John Deere PowerTech E 4045HF285, Tier 3 | `deere-4045` | `deere-4045-hf285-t3` | M3 (engine 1) |
| Detroit Diesel Series 60 12.7 L, DDEC IV | `ddc-s60` | `ddc-s60-12.7-ddec4` | M7 |
| Navistar DT 466, EPA04 | `navistar-dt466` | `navistar-dt466-epa04` | M7 |

The Deere Interim Tier 4 variant `deere-4045-it4-below-130kw` (cooled EGR, exhaust throttle, DOC and DPF) carries aftertreatment for the maintenance studies. The Scania 13 L engine of the LiU Diesel 2 model is a reference for the M2 reproduction only. The other nine candidates are rejected.

Engine 1 is the Deere engine, although it scores third, because one published curve closes its energy balance at rated power: fuel, air and exhaust flows, coolant and charge-air heat rejection, and friction power. The plant model can be validated there before EGR, a variable turbine or a second datalink adds unknowns.

## Consequences

- Facts are pinned to these variants. Data from siblings (other ratings, model years, controller generations) may inform a model only when labelled as sibling data.
- The set covers three fuel systems (common rail, unit injectors, electro-hydraulic injection), both a fixed and a variable-geometry air path, and J1939 and J1587 datalinks, including a private CAN link between the DT 466 ECM and its injector driver module.
- No OBD-II passenger-car engine is included. The Volkswagen 1.9 TDI is the replacement if that becomes a requirement.
- Known gaps (sensor transfer functions for the Deere Tier 3 and Series 60, part-load data for all three, OEM life statements) are the targets of the deep dives. A gap that remains open is filled by an assumption that is labelled as such and tested for sensitivity.
