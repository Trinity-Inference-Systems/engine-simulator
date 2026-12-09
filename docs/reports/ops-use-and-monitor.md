# Operations: use and monitor

Operate phase after M10: one gate script, long runs of engine 1 with drift tracking, and
open-source J1939 clients against the live bus ([live bus](../live-bus.md)). No result of
engines 1, 2 or 3 changed; no defect on the simulator's side was found.

## Gate script

`scripts/check` runs the project gate in order (formatting, clippy, Rust tests in release,
Rust documentation, ruff lint and format, basedpyright, `srcdb validate --strict`,
`srcdb verify`, `srcdb cite-check docs`, pytest with the live-bus tests) and ends with a
summary of each step's result and time; every step runs after a failure, the exit status is
1 when any failed. `scripts/check --quick` runs only the Rust library tests and pytest
without the `vcan` and `browser` markers (about 2 minutes). Documented in the README.

## Long runs

`esim-soak` (`crates/esim-bench/src/bin/esim-soak.rs`) runs engine 1 on the bench from a cold
start (every thermal node at ambient, 1200 rpm, 30 % fuel) through a 120 s duty period
repeated: governor load steps at 1800 rpm (0/45/90/25/0 % of 453 N m), the full-load speed
ramp 2200 → 1000 rpm, pedal steps at 1500 rpm, then low idle with 40 N m (assumption: light
accessory load, range 0–60 N m). The invariant monitor checks every tick; one CSV line per
period records the worst margins, the compensated cumulative residuals with their rounding
scales, the clock and the end-of-period state.

| | Mean-value | Crank-angle |
|---|---:|---:|
| Simulated time | 8 h (240 periods) | 2 h (60 periods) |
| Wall time | 1908 s | 5708 s |
| Violations | none | none |
| Worst margin: mass / burned / energy | 1.50e-3 / 1.74e-3 / 1.08e-3 | 1.44e-3 / 2.10e-3 / 1.95e-3 |
| Worst margin: cumulative / shaft / thermal | 1.55e-7 / 7.86e-2 / 4.88e-2 | 5.31e-7 / 1.93e-3 / 4.92e-2 |
| Crankshaft kinetic-energy residual, worst per tick | — | 3.46e-5 of the crank work |
| Cumulative mass residual / scale | 9.2e-15 kg / 1.9e6 kg | 6.9e-15 kg / 4.8e5 kg |
| Cumulative burned-mass residual / scale | -8.0e-16 kg / 1.5e5 kg | -8.7e-17 kg / 3.9e4 kg |
| Cumulative energy residual / scale | 3.9e-8 J / 1.6e11 J | 3.9e-9 J / 4.0e10 J |
| Clock: tick time minus summed periods | 0 | 0 |

Drift: the cumulative margin was set in the first period and never grew. The per-tick margins
creep up in small steps as new rounding extremes occur (mass 1.32e-3 → 1.50e-3 by 1 h of eight
in the mean-value run, energy 9.7e-4 → 1.08e-3 at 2 h; burned mass 1.60e-3 → 2.10e-3 over 2 h
at the crank-angle level), three orders of magnitude below a violation; the mean-value run had
no step in its last 6 h. The cumulative residuals grow roughly linearly with the rounding
scale, at 2e-19 (energy) to 5e-21 (mass) of it, far below the drift bound. The warm-up ends
after about 40 minutes: from period 19 on the mean-value end-of-period state (coolant
356.811 K, oil 359.497 K, metal 365.838 K, turbo speed 3707.8 rad/s) repeats to the printed
digits, a closed limit cycle. At
the crank-angle level the temperatures settle the same way (357.38, 360.31, 367.46 K) and the
crank speed at the end of the period varies by ±0.35 rad/s with the firing phase of the
sampled tick, not as a trend.

## Clients on the live bus

A real-time `m4-roundtrip` (120 s, coolant open circuit at 40–60 s, oil pressure offset at
80–95 s) with all clients below at once; the run ended without a violation.

| Tool | What it showed | Against truth and layouts |
|---|---|---|
| candump 2023.03 | 11 428 frames | the simulator's frames equal those in `bus.log`, in order |
| independent decoder of `data/datalink/j1939-layouts.toml` | 32 702 parameter values of 11 142 single-frame groups | raw value and payload match the records in `datalink_*.parquet` in every frame; decoded values within half a resolution step of the value before quantisation |
| | EEC1 engine speed | measured minus truth crank speed: median 0, −15 to +27 rpm in transients (sensor and controller processing) |
| cansniffer | changing bytes of EEC1, DM1 BAM packets, ET1, IC1 | — |
| kernel J1939 stack (`j1939cat`) at F9 | HOURS answer; DM2 by RTS/CTS, 10 bytes: 110.3 and 100.18, each occurrence 1, amber lamp | the kernel sent CTS and end-of-message acknowledgement; the session completed |
| python-can-j1939 2.0.12 at F8 | its own address claim; HOURS `72600000F1490200` (1234.5 h, 150.001e6 r); DM2 as single frames; NACK for PGN 65259; EC1 (28 bytes) and DM1 (10 bytes: 100.18, 1569.31) reassembled from BAM | all equal to the records |
| Wireshark/tshark 4.6.4 | priority, PGN, source and destination of every frame; no expert warnings | — |
| `esim-busclient --file bus.log` | DM1 and DM2 lists over the run | same codes and times as above |

Address claiming, with a second real-time run: `j1939acd` with a higher NAME asked for
claims, got ours and claimed 0x80. A claim of address 0 with a higher NAME made the
simulator repeat its claim; one with a lower NAME (all zero) made it send cannot-claim from
FE and fall silent; afterwards it ignored a request to address 0 and answered a global request
for the address claim with cannot-claim (J1939-81 behaviour).

Tool limits, not simulator defects: Wireshark's J1939 dissector decodes neither parameters nor
transport sessions and must be selected with `-d can.subdissector,j1939`; live `tshark -i` needs
capture rights for `dumpcap` (candump logs are read directly instead); `j1939spy` of
can-utils 2023.03 rejected `-P` (`bind(-P): No such device`) and printed nothing without it.
`pretty_j1939` was not tried: it needs the licensed J1939 digital annex.

## Open issues

- The NACK carries `FF` in byte 5 and goes to the requester, as the cited DDEC IV manual
  specifies (design 7.5); later J1939-21 revisions put the requester's address in byte 5. The
  clients tried accept both. Unchanged, since it would alter the validated conformance results.
- The live run's tick-start lateness: p99 28 µs, maximum 12.1 ms, 442 of 120 000 ticks over
  1 ms; frame writes p99 0.3 µs, maximum 6.6 ms. Results do not depend on it.
