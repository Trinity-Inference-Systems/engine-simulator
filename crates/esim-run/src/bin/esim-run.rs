//! `esim-run --scenario <file> --out <dir> [--iface vcan0] [--realtime] [--replay rx.log]
//! [--live] [--j1708-pty]`: a composed run writing `truth.parquet`, `measured.parquet`,
//! `events.parquet`, `datalink_pg.parquet`, `datalink_spn.parquet`, `bus.log`, `rx.log`
//! and `summary.json`; with `--live`, also `live.jsonl`, written while the run computes.
//! Engine 2 (Series 60 DDEC IV) also writes `j1708.log`; with `--j1708-pty` its J1708 link
//! is on a pseudo-terminal whose device is printed (`j1708 <path>`), paced in real time.

use std::path::PathBuf;

use esim_run::{RunOptions, Scenario, run_scenario};

fn usage() -> ! {
    eprintln!(
        "usage: esim-run --scenario <file> --out <dir> [--iface <can>] [--realtime] [--replay <rx.log>] [--live] [--j1708-pty]"
    );
    std::process::exit(2)
}

fn main() {
    let mut args = std::env::args().skip(1);
    let (mut scenario, mut opts, mut realtime) = (None, RunOptions::default(), false);
    while let Some(a) = args.next() {
        match a.as_str() {
            "--scenario" => scenario = Some(PathBuf::from(args.next().unwrap_or_else(|| usage()))),
            "--out" => opts.out = PathBuf::from(args.next().unwrap_or_else(|| usage())),
            "--iface" => opts.iface = Some(args.next().unwrap_or_else(|| usage())),
            "--realtime" => realtime = true,
            "--replay" => opts.replay = Some(PathBuf::from(args.next().unwrap_or_else(|| usage()))),
            "--live" => opts.live = true,
            "--j1708-pty" => opts.j1708_pty = true,
            _ => usage(),
        }
    }
    let Some(path) = scenario else { usage() };
    if opts.out.as_os_str().is_empty() {
        usage();
    }
    let text = match std::fs::read_to_string(&path) {
        Ok(t) => t,
        Err(e) => {
            eprintln!("esim-run: {}: {e}", path.display());
            std::process::exit(1);
        }
    };
    let result = Scenario::parse(&text).and_then(|mut s| {
        if realtime {
            s.run.mode = esim_run::scenario::Mode::Realtime;
        }
        run_scenario(&text, &s, &opts)
    });
    match result {
        Ok(r) => {
            println!("ticks {}", r.ticks);
            if let Some(v) = r.violation {
                println!("invariant violation: {v}");
                std::process::exit(3);
            }
            if let Some((t, w)) = r.lateness {
                println!(
                    "lateness tick start p50 {} us p99 {} us max {} us; frame write p50 {} us p99 {} us max {} us",
                    t.p50_ns / 1000,
                    t.p99_ns / 1000,
                    t.max_ns / 1000,
                    w.p50_ns / 1000,
                    w.p99_ns / 1000,
                    w.max_ns / 1000
                );
            }
        }
        Err(e) => {
            eprintln!("esim-run: {e}");
            std::process::exit(1);
        }
    }
}
