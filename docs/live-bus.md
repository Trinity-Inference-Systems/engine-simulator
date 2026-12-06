# Live bus

How to run the simulator against client software on a virtual CAN interface (design:
[sensors, controller I/O and datalink](design/sensors-ecu-datalink.md), Section 9).

## Set up a virtual CAN interface

`vcan` is a virtual local CAN interface of the Linux kernel; it is created and removed with
`ip(8)` [src:kernel-docs-networking-can]. Creating it needs network administration rights;
the simulator only opens an existing interface.

```
sudo modprobe vcan
sudo ip link add dev vcan0 type vcan
sudo ip link set up vcan0
```

For the kernel J1939 checks (test RT2) load the J1939 protocol module as well:

```
sudo modprobe can-j1939
```

Remove the interface with `sudo ip link delete vcan0`.

## Run the simulator in real time

```
cargo build --release -p esim-run
target/release/esim-run --scenario data/scenarios/deere-4045/m4-roundtrip.toml \
    --out runs/live --iface vcan0 --realtime
```

The run paces each tick to wall time, writes every frame of the engine at its simulated end
time, journals every received frame in `rx.log` with its delivery tick, and reports the
lateness of tick starts and frame writes in `summary.json`. The capture `bus.log` uses the
logical interface name `esim0` in every mode. An as-fast-as-possible run given the journal
reproduces the real-time run byte for byte:

```
target/release/esim-run --scenario data/scenarios/deere-4045/m4-roundtrip.toml \
    --out runs/replay --replay runs/live/rx.log
```

### Timing on a shared machine

The pacer sleeps until shortly before each deadline and spins for the rest, so ordinary
background load does not delay tick starts or frame writes (design, Section 9.2). Where the
account may use real-time scheduling (`ulimit -r` above 0, or `CAP_SYS_NICE`), starting the run
under the FIFO policy keeps it ahead of every normal process:

```
chrt --fifo 10 target/release/esim-run --scenario data/scenarios/deere-4045/m4-roundtrip.toml \
    --out runs/live --iface vcan0 --realtime
```

Results do not depend on either; only the lateness in `summary.json` does.

### From the interface

`uv run esim-ui`, then New run with the pace "Real time on vcan0" (the interface named by
`ESIM_VCAN`, default `vcan0`), starts the same command with `--live`, which also writes
`live.jsonl` for the interface's charts ([interface design](design/ui.md), Section 3).

## Connect a client

The sample client (standard library only) claims address F9, requests DM2 at start and
engine hours every 10 s, and prints one JSON line per decoded parameter change and per
DTC-list change:

```
uv run esim-busclient --iface vcan0 --duration 120
uv run esim-busclient --file runs/live/bus.log
uv run esim-busclient --file runs/live/bus.log --bug bam_len
```

`--bug` selects one of the seeded client bugs (`stale`, `scaling`, `offset`, `dm1_clear`,
`bam_len`, `bam_seq`, `address`, `error_value`).

## Live tests

The live conformance tests carry the pytest marker `vcan` and run only when `ESIM_VCAN`
names an existing interface:

```
ESIM_VCAN=vcan0 uv run pytest -q tools/conformance/tests/test_live.py
```

They need the interface to be otherwise quiet: no other node may send on it during the run.

## Open-source client tools

Checked against a real-time run ([operations report](reports/ops-use-and-monitor.md)):

```
candump -L vcan0 > capture.log              # every frame, in the format of bus.log
cansniffer -c vcan0                          # changing bytes per identifier
j1939cat -r vcan0:0xf9 > rx.bin              # kernel J1939 stack at F9: RTS/CTS answers
j1939cat -i req.bin vcan0:0xf9 :0x00,0x0ea00 # request (req.bin: the PGN, 3 bytes LSB first)
tshark -r capture.log -d can.subdissector,j1939 -O j1939
```

The kernel stack needs `modprobe can-j1939`. Wireshark reads candump logs directly; its J1939
dissector decodes identifiers (priority, PGN, source and destination) but neither parameters
nor transport sessions, and it runs only when selected with `-d can.subdissector,j1939`. Live
capture with `tshark -i` needs capture rights for `dumpcap`.
