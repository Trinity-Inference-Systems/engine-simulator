// Engine simulator interface: hash routes, one view per screen, data from /api/.
import { TimeChart } from "./chart.js";

const main = document.getElementById("main");
const trace = document.getElementById("trace");
const railContext = document.getElementById("rail-context");
const shell = document.querySelector(".shell");
let timers = [];
let charts = [];
let navSeq = 0;
let traceSeq = 0;

// ---------- helpers ----------

function h(tag, attrs = {}, ...kids) {
  const el = document.createElement(tag);
  for (const [k, v] of Object.entries(attrs || {})) {
    if (v === null || v === undefined || v === false) continue;
    if (k === "class") el.className = v;
    else if (k.startsWith("on")) el.addEventListener(k.slice(2), v);
    else el.setAttribute(k, v === true ? "" : v);
  }
  return add(el, ...kids);
}

function isInteractiveClick(e) {
  return Boolean(e.target?.closest?.("a, button, details, summary, input, select, textarea"));
}

function parseNumInput(val) {
  const trimmed = String(val ?? "").trim();
  return trimmed === "" ? NaN : Number(trimmed);
}

function add(el, ...kids) {
  for (const k of kids.flat(Infinity)) {
    if (k === null || k === undefined || k === false) continue;
    el.append(k instanceof Node ? k : document.createTextNode(String(k)));
  }
  return el;
}
function fill(el, ...kids) { el.replaceChildren(); return add(el, ...kids); }

async function api(path, opts = {}) {
  const init = { ...opts };
  if (opts.body !== undefined) {
    init.method = opts.method || "POST";
    init.headers = { "content-type": "application/json" };
    init.body = JSON.stringify(opts.body);
  }
  const r = await fetch(path, init);
  const text = await r.text();
  let data = null;
  try { data = text ? JSON.parse(text) : null; } catch { data = null; }
  if (!r.ok) throw new Error((data && (data.error || data.detail)) || text || `${r.status} ${r.statusText}`);
  return data;
}

function every(ms, fn, seq = navSeq) {
  if (seq !== navSeq) return null;
  const id = setInterval(() => {
    if (seq !== navSeq) { clearInterval(id); return; }
    fn();
  }, ms);
  timers.push(id);
  return id;
}
function stopTimers(seq = navSeq) {
  if (seq !== navSeq) return;
  timers.forEach(clearInterval);
  timers = [];
}
function destroyCharts() {
  charts.forEach((c) => c.destroy());
  charts = [];
}

const CLASS_LIST = ["fact", "derived", "calibrated", "literature", "estimated", "assumed", "setting"];
const CLASS_LABEL = { fact: "fact", derived: "derived", calibrated: "calibrated", literature: "from literature", estimated: "estimated", assumed: "assumed", setting: "setting" };
const CLASS_DESC = {
  fact: "Directly quoted from a verified OEM manual or test report.",
  derived: "Computed deterministically from verified source facts.",
  calibrated: "Fitted on designated calibration points against published curves.",
  literature: "Published textbook or peer-reviewed correlation.",
  estimated: "Engineering estimate bounded by sensitivity checks.",
  assumed: "Documented unverified assumption tracked in assumptions.toml.",
  setting: "Scenario, ECU, or test-bench configuration setting.",
};

function clearRailContext() {
  if (!railContext) return;
  railContext.hidden = true;
  fill(railContext);
}

function setRailProvenance({ title, counts, activeSet, highlightKey, onClick, onHover, onReset, showReset, hint, footerLink }) {
  if (!railContext) return;
  railContext.hidden = false;
  fill(railContext,
    h("div", { class: "rail-context-head" },
      h("strong", {}, title),
      showReset ? h("button", { type: "button", class: "rail-reset", onclick: onReset }, "Reset") : null),
    hint ? h("p", { class: "rail-context-hint" }, hint) : null,
    h("div", { class: "rail-filter-list", role: "group", "aria-label": title },
      CLASS_LIST.map((cls) => {
        const pressed = activeSet ? activeSet.has(cls) : highlightKey === cls;
        const isHl = highlightKey === cls;
        return h("button", {
          type: "button",
          class: `rail-filter${isHl ? " rf-active" : ""}`,
          "aria-pressed": activeSet ? String(pressed) : (highlightKey ? String(isHl) : "true"),
          title: CLASS_DESC[cls],
          onclick: () => onClick(cls),
          onmouseenter: onHover ? () => onHover(cls) : null,
          onmouseleave: onHover ? () => onHover(null) : null,
        },
        h("span", { class: "rf-label" }, pv(cls), CLASS_LABEL[cls]),
        counts && counts[cls] !== undefined ? h("span", { class: "rf-count" }, String(counts[cls])) : null);
      })),
    footerLink ? h("a", { class: "rail-deep-link", href: footerLink.href }, footerLink.label) : null);
}

function truncateText(s, max = 140) {
  if (!s) return "";
  const clean = String(s).replace(/\s+/g, " ").trim();
  return clean.length > max ? `${clean.slice(0, max - 1)}…` : clean;
}

function basisCell(p) {
  const meta = [];
  if (p.range && Array.isArray(p.range) && p.range.length >= 2) {
    meta.push(`range ${num(p.range[0])}–${num(p.range[1])}`);
  }
  if (p.searched_count) {
    meta.push(`${p.searched_count} source${p.searched_count > 1 ? "s" : ""} searched`);
  }
  if (p.verification) {
    meta.push(`verified: ${p.verification}`);
  }
  if (p.sources?.length) {
    const s0 = p.sources[0];
    meta.push(`${s0.source}${s0.page ? ` p.${s0.page}` : ""}`);
  }
  return h("td", { class: "basis-cell" },
    p.how ? h("div", { class: "basis-how" }, truncateText(p.how, 150)) : null,
    p.why && p.why !== p.how ? h("div", { class: "basis-why" }, truncateText(p.why, 130)) : null,
    meta.length ? h("div", { class: "basis-meta" }, meta.map((m) => h("span", {}, m))) : null,
    !p.how && !p.why && !meta.length ? h("span", { class: "muted" }, "—") : null);
}
function pv(cls) {
  return h("i", { class: `pv pv-${cls}`, role: "img", "aria-label": CLASS_LABEL[cls] || cls });
}
function clsTag(cls) { return h("span", { class: `cls cls-${cls}` }, pv(cls), CLASS_LABEL[cls] || cls); }
function simulated() { return h("i", { class: "pv pv-simulated", role: "img", "aria-label": "simulated" }); }

function pill(state, text) { return h("span", { class: `pill pill-${state}` }, text ?? state); }

function num(v, sig = 6) {
  if (v === null || v === undefined) return "—";
  if (typeof v === "boolean") return v ? "true" : "false";
  if (typeof v === "string") return v;
  if (Array.isArray(v)) {
    const s = v.map((x) => num(x, 4)).join(", ");
    return `[${s.length > 64 ? s.slice(0, 61) + "…" : s}]`;
  }
  if (v === 0) return "0";
  const a = Math.abs(v);
  if (a >= 1e6 || a < 1e-3) return v.toExponential(Math.max(0, sig - 3)).replace("e+", "e");
  return String(Number(v.toPrecision(sig)));
}

function prettyCell(c) {
  if (/^-?\d\.\d+e-?\d+$/.test(c)) return num(Number(c), 4);
  return c;
}

const CITE = /\[src:([a-z0-9.\-]+)(?: p\.(\d+)(?:-\d+)?)?\]/g;
function withCites(text) {
  const out = [];
  let last = 0;
  for (const m of text.matchAll(CITE)) {
    out.push(text.slice(last, m.index));
    out.push(h("a", { href: `#/source/${encodeURIComponent(m[1])}/${m[2] || 1}` }, `${m[1]}${m[2] ? ` p.${m[2]}` : ""}`));
    last = m.index + m[0].length;
  }
  out.push(text.slice(last));
  return out;
}

function head(title, crumbs, lede, extra) {
  return h("header", { class: "page-head" },
    h("div", {},
      crumbs ? h("div", { class: "crumbs" }, crumbs) : null,
      h("h1", {}, title),
      lede ? h("p", { class: "lede" }, lede) : null),
    extra || null);
}

function errorBox(e) { return h("div", { class: "notice error", role: "alert" }, String(e.message || e)); }

function setNav(name) {
  document.querySelectorAll("[data-nav]").forEach((a) => {
    if (a.dataset.nav === name) a.setAttribute("aria-current", "page"); else a.removeAttribute("aria-current");
  });
}

function table(columns, rows, opts = {}) {
  const t = h("table", { class: opts.class || null },
    h("thead", {}, h("tr", {}, columns.map((c) => h("th", { scope: "col", class: c.num ? "num" : null }, c.label)))),
    h("tbody", {}, rows));
  return h("div", { class: "tablewrap" }, t);
}

let enginesCache = null;
async function engines(fresh = false) {
  if (fresh || !enginesCache) enginesCache = await api("/api/engines");
  return enginesCache;
}
async function variantStatus(id) {
  for (const e of await engines()) for (const v of e.variants) if (v.id === id) return v;
  return null;
}

function validationPill(v) {
  if (!v) return pill("none", "no validation report");
  const s = v.status;
  const held = v.by_role["held out"] || {};
  const checks = v.checks || {
    pass: held.pass || 0,
    fail: held.fail || 0,
    total: (held.pass || 0) + (held.fail || 0),
  };
  const n = checks.total || 0;
  // Held-out rows without a threshold are compared and printed but are not checks.
  const open = Object.entries(held).filter(([r]) => r !== "pass" && r !== "fail").reduce((a, [, k]) => a + k, 0);
  const extra = open ? h("span", { class: "small muted" }, ` +${open} held out without threshold`) : null;
  const rep = v.by_role["reported"] || {};
  const repFail = rep.fail || 0;
  const repTotal = (rep.pass || 0) + repFail;
  const repNote = repFail ? h("span", { class: "small muted" }, ` +${repFail}/${repTotal} reported outside band`) : null;
  if (s === "validated") return h("span", { class: "val-head" }, pill("validated", `validated · ${checks.pass}/${n} held-out pass`), extra, repNote);
  if (s === "partial") return h("span", { class: "val-head" }, pill("partial", `partial · ${checks.pass}/${n} held-out pass`), extra, repNote);
  if (s === "failing") return h("span", { class: "val-head" }, pill("failing", `failing · ${checks.fail}/${n} held-out fail`), extra, repNote);
  if (s === "calibrated") return pill("calibrated", "calibration points only");
  return pill("reported", "reported only, not a target");
}

function validationBrief(v) {
  const parts = [validationPill(v)];
  const bd = v.metric_breakdown || [];
  if (bd.length && (v.status === "partial" || v.status === "failing")) {
    const items = [];
    bd.forEach((m, i) => {
      if (i > 0) items.push(h("span", { class: "vm-sep", "aria-hidden": "true" }, " · "));
      const shortName = m.name.replace(/\s*\([^)]*\)/, "");
      items.push(h("span", { class: m.pass === m.total ? "vm-ok" : "vm-warn" }, `${shortName} ${m.pass}/${m.total}`));
    });
    parts.push(h("div", { class: "val-metrics" }, items));
  }
  if (v.brief) parts.push(h("div", { class: "val-brief" }, v.brief));
  return h("div", { class: "val-summary" }, parts);
}

function classBar(c, highlightCls = null, variantId = null) {
  const total = Object.values(c).reduce((a, b) => a + b, 0) || 1;
  const hrefFor = (k) => (variantId
    ? `#/provenance/${encodeURIComponent(k)}?variant=${encodeURIComponent(variantId)}`
    : null);
  return h("div", {},
    h("div", { class: `classbar${highlightCls ? " has-highlight" : ""}`, role: "img", "aria-label": Object.entries(c).map(([k, n]) => `${n} ${CLASS_LABEL[k] || k}`).join(", ") },
      Object.entries(c).map(([k, n]) => {
        const href = hrefFor(k);
        const label = CLASS_LABEL[k] || k;
        const attrs = {
          class: `b-${k}${highlightCls === k ? " hl" : ""}`,
          "data-cls": k,
          style: `width:${(100 * n) / total}%`,
          title: href ? `Inspect ${n} ${label} parameters for ${variantId}` : null,
        };
        return href ? h("a", { ...attrs, href, "aria-label": `${n} ${label} parameters for ${variantId}` }) : h("span", attrs);
      })),
    h("div", { class: `classcounts${highlightCls ? " has-highlight" : ""}` },
      Object.entries(c).map(([k, n]) => {
        const href = hrefFor(k);
        const label = CLASS_LABEL[k] || k;
        const attrs = {
          class: highlightCls === k ? "hl" : null,
          "data-cls": k,
          title: href ? `Inspect ${n} ${label} parameters for ${variantId}` : null,
        };
        return href
          ? h("a", { ...attrs, href }, pv(k), `${n} ${label}`)
          : h("span", attrs, pv(k), `${n} ${label}`);
      })));
}

// ---------- Overview (interactive architecture map and reference guide) ----------

async function viewOverview(seq = navSeq) {
  setNav("overview");
  clearRailContext();
  closeTrace();
  main.dataset.variant = "";

  const [engineList, verif] = await Promise.all([engines(true), api("/api/verification")]);
  if (seq !== navSeq) return;
  const selected = engineList.filter((e) => e.status === "selected");
  const totalCounts = Object.fromEntries(CLASS_LIST.map((c) => [c, 0]));
  let totalParams = 0;
  for (const e of selected) {
    for (const v of e.variants) {
      if (!v.classes) continue;
      for (const [k, n] of Object.entries(v.classes)) {
        totalCounts[k] = (totalCounts[k] || 0) + n;
        totalParams += n;
      }
    }
  }
  const corpus = verif.corpus;
  const rust = verif.rust;
  const mutantCount = verif.mutants ?? 0;
  const fuzzCount = verif.fuzz_replay_tests ?? 0;

  const nodes = [
    {
      id: "sources", label: "Sources", sub: "sources/ · srcdb", x: 12, y: 20, w: 134,
      title: "Source corpus",
      desc: `The corpus holds ${corpus.facts.toLocaleString()} quoted facts across ${corpus.cited_records ?? corpus.records} cited OEM manuals, curve sheets, and EPA/CARB filings (${corpus.records} source records catalogued), plus ${corpus.citations.toLocaleString()} Markdown citations checked by srcdb. Values not published in those documents are logged separately as assumptions.`,
      crates: ["tools/srcdb", "sources/records/", "data/engines/*/facts/"],
      actions: [
        { label: "Inspect quoted facts", href: "#/provenance/fact", primary: true },
        { label: "Browse engines", href: "#/engines" },
      ],
    },
    {
      id: "params", label: "Parameters", sub: "tools/params/", x: 174, y: 20, w: 134,
      title: "Parameter sets and calibration overlays",
      desc: `Generators convert source facts to SI and attach a provenance class to each of the ${totalParams.toLocaleString()} leaves (${totalCounts.fact} facts, ${totalCounts.derived} derived, ${totalCounts.calibrated} calibrated, ${totalCounts.assumed} assumed). Calibration overlays replace fitted coefficients at load time without modifying the base files.`,
      crates: ["tools/params", "data/engines/*/model/"],
      actions: [
        { label: "Inspect assumed parameters", href: "#/provenance/assumed", primary: true },
        { label: "Inspect derived parameters", href: "#/provenance/derived" },
      ],
    },
    {
      id: "plant", label: "Engine plant", sub: "esim-engine", x: 336, y: 20, w: 134,
      title: "Thermodynamic and air-path plant",
      desc: "Coupled gas dynamics, turbocharger maps, cooled EGR, DOC/DPF backpressure, and oil and coolant thermal loops. Runs at the cycle-averaged mean-value level or with cylinder-resolved crank-angle dynamics.",
      crates: ["esim-thermo", "esim-flow", "esim-cycle", "esim-engine", "esim-plant"],
      actions: [
        { label: "Inspect engines and validation", href: "#/engines", primary: true },
        { label: "Run a crank-angle misfire", href: "#/run?preset=deere-crank-misfire" },
      ],
    },
    {
      id: "sensors", label: "Sensors", sub: "esim-sensor", x: 498, y: 20, w: 134,
      title: "Sensor chains and fault hooks",
      desc: "Models thermistor and pressure transducer dynamics, ADC quantization, deterministic seeded noise, and open-circuit, short, bias, drift, and gain faults between plant truth and controller inputs.",
      crates: ["esim-sensor", "esim-rng"],
      actions: [
        { label: "Run an open ECT fault", href: "#/run?preset=deere-ect-dm1", primary: true },
        { label: "Configure a custom run", href: "#/run" },
      ],
    },
    {
      id: "ecu", label: "ECU", sub: "esim-ecu", x: 660, y: 20, w: 134,
      title: "Controllers, protection, and DTCs",
      desc: "All-speed and pedal governors, air-path VGT and EGR loops, coolant and oil protection derates, and debounced fault maturation, healing, and occurrence counting across Deere Level 16, Detroit DDEC IV, and Navistar ECMs.",
      crates: ["esim-ecu", "esim-ddec", "esim-navistar"],
      actions: [
        { label: "Run Series 60 coolant derate", href: "#/run?preset=s60-coolant-derate", primary: true },
        { label: "Run DT 466 CAN 2 loss", href: "#/run?preset=dt466-can2-loss" },
      ],
    },
    {
      id: "datalinks", label: "Datalinks", sub: "j1939 · j1587 · obd2", x: 822, y: 20, w: 152,
      title: "Bit-level vehicle bus traffic and Python bridge",
      desc: "Encodes and paces SAE J1939 (including BAM and RTS/CTS transport, DM1, DM2, DM3, DM11), SAE J1708/J1587, Navistar CAN 2 module links, and 11-bit and 29-bit OBD-II frames. Captures logs in fast mode, transmits live on SocketCAN, and exposes the runner in-process to Python via esim-py (PyO3).",
      crates: ["esim-j1939", "esim-j1587", "esim-obd2", "esim-bus", "esim-run", "esim-py"],
      actions: [
        { label: "Open runs and bus captures", href: "#/runs", primary: true },
        { label: "Start a new run", href: "#/run" },
      ],
    },
    {
      id: "maint", label: "Wear and maintenance", sub: "esim-wear · esim-maint", x: 256, y: 130, w: 194,
      title: "Multi-thousand-hour wear and service intervals",
      desc: "Calibrated to OEM service intervals and cross-checked against used-oil viscosity and fleet oil-consumption data over 30,000-hour duties. Fleet schedules are policy sensitivity comparisons under assumed cost ratios, not field-teardown B10/B50 life predictions.",
      crates: ["esim-wear", "esim-maint"],
      actions: [
        { label: "Open Maintenance", href: "#/maintenance", primary: true },
      ],
    },
    {
      id: "faults", label: "Fault isolation", sub: "esim-harness", x: 498, y: 130, w: 194,
      title: "Isolability campaigns",
      desc: "Pairs each catalogued fault run with a fault-free twin using the same random seed, records which measured signals, DTCs, and crank segments diverge past noise, and checks whether any two faults can be told apart.",
      crates: ["tools/harness", "tools/conformance"],
      actions: [
        { label: "Open Faults and campaigns", href: "#/faults", primary: true },
      ],
    },
    {
      id: "verify", label: "Verification", sub: "Replay · Proptest · TLC", x: 740, y: 130, w: 216,
      title: "Determinism, proptest, TLC replay, and static checks",
      desc: `Checks ${rust.crate_count} workspace Rust ${rust.edition} crates (unsafe_code = "${rust.unsafe_code}") with architecture boundaries, byte-identical SHA-256 replay, ${fuzzCount} seeded multi-fault fuzz/replay suites, ${rust.proptest_crates.length} Rust proptest suites, single-DTC TLA+ TLC graph replay against compiled Rust Ecu, standalone Python Z3 specification checks, and ${mutantCount} semantic mutants on demand.`,
      crates: ["verification/", "docs/formal/", "scripts/check"],
      actions: [
        { label: "Open Verification", href: "#/verification", primary: true },
      ],
    },
  ];

  const ns = "http://www.w3.org/2000/svg";
  const sv = (tag, attrs = {}, text) => {
    const el = document.createElementNS(ns, tag);
    for (const [k, v] of Object.entries(attrs)) el.setAttribute(k, String(v));
    if (text !== undefined) el.textContent = text;
    return el;
  };

  const svg = sv("svg", {
    viewBox: "0 0 986 214",
    class: "arch-svg",
    role: "group",
    "aria-label": "Simulator architecture schematic",
  });
  const defs = sv("defs");
  const marker = sv("marker", {
    id: "arr", viewBox: "0 0 8 8", refX: "7", refY: "4",
    markerWidth: "6", markerHeight: "6", orient: "auto",
  });
  marker.append(sv("path", { d: "M0,1 L7,4 L0,7 z", fill: "var(--ink-3)" }));
  defs.append(marker);
  svg.append(defs);

  // Main left-to-right signal chain wires
  for (const [x1, x2] of [[146, 174], [308, 336], [470, 498], [632, 660], [794, 822]]) {
    svg.append(sv("line", { x1, y1: 52, x2, y2: 52, class: "arch-wire", "marker-end": "url(#arr)" }));
  }
  // Branch wires to wear/maintenance, fault isolation, and verification
  svg.append(sv("path", { d: "M403,84 L403,108 L353,108 L353,130", class: "arch-wire-branch", "marker-end": "url(#arr)" }));
  svg.append(sv("path", { d: "M565,84 L565,130", class: "arch-wire-branch", "marker-end": "url(#arr)" }));
  svg.append(sv("path", { d: "M727,84 L727,108 L630,108 L630,130", class: "arch-wire-branch", "marker-end": "url(#arr)" }));
  svg.append(sv("path", { d: "M727,108 L848,108 L848,130", class: "arch-wire-branch", "marker-end": "url(#arr)" }));
  svg.append(sv("path", { d: "M898,84 L898,108 L848,108", class: "arch-wire-branch" }));

  let activeId = "plant";
  const detailSlot = h("div", { class: "arch-detail", "aria-live": "polite" });
  const nodeEls = new Map();

  const selectNode = (nid) => {
    activeId = nid;
    for (const [id, g] of nodeEls.entries()) {
      const on = id === nid;
      g.classList.toggle("active", on);
      g.setAttribute("aria-pressed", String(on));
    }
    const n = nodes.find((x) => x.id === nid);
    if (!n) return;
    fill(detailSlot,
      h("div", {},
        h("h3", {}, n.title),
        h("p", {}, n.desc),
        h("div", { class: "arch-detail-meta" },
          h("span", {}, "Modules:"),
          ...n.crates.map((c) => h("code", {}, c)))),
      h("div", { class: "arch-detail-actions" },
        ...n.actions.map((a) => h("a", { class: `button small${a.primary ? " primary" : ""}`, href: a.href }, a.label))));
  };

  for (const n of nodes) {
    const g = sv("g", {
      class: "arch-node",
      tabindex: "0",
      role: "button",
      "data-node": n.id,
      "aria-pressed": "false",
    });
    g.append(
      sv("rect", { x: n.x, y: n.y, width: n.w, height: 64, rx: 2 }),
      sv("text", { x: n.x + 12, y: n.y + 27, class: "an-title" }, n.label),
      sv("text", { x: n.x + 12, y: n.y + 47, class: "an-sub" }, n.sub),
    );
    g.addEventListener("click", () => selectNode(n.id));
    g.addEventListener("keydown", (e) => {
      if (e.key === "Enter" || e.key === " ") { e.preventDefault(); selectNode(n.id); }
    });
    nodeEls.set(n.id, g);
    svg.append(g);
  }

  const engineRows = selected.filter((e) => e.card).flatMap((e) => {
    const primary = e.variants.find((v) => v.id === e.card.primary_variant) || e.variants[0];
    const it4 = e.id === "deere-4045" ? e.variants.find((v) => v.id === "deere-4045-it4-below-130kw" && v.model) : null;
    const modelled = e.variants.filter((v) => v.model);
    const makeRow = (name, sub, arch, datalinks, variant, preset) => h("tr", {},
      h("td", {},
        h("a", { href: `#/variant/${encodeURIComponent(variant.id)}` }, h("b", {}, name)),
        h("div", { class: "small muted" }, sub)),
      h("td", { class: "small" }, arch),
      h("td", { class: "small" }, datalinks),
      h("td", {}, variant?.validation ? validationPill(variant.validation) : h("span", { class: "muted" }, "—")),
      h("td", {}, h("div", { class: "demo-actions" },
        h("a", { class: "button small", href: `#/variant/${encodeURIComponent(variant.id)}` }, "Inspect"),
        h("a", { class: "button small", href: `#/run?preset=${encodeURIComponent(preset)}` }, "Run demo"))));
    if (it4) {
      return [
        makeRow(
          "John Deere PowerTech 4045HF285 (Tier 3)",
          `${e.card.displacement} · 86 kW`,
          "Common-Rail · Fixed turbo + CAC",
          e.card.datalinks,
          primary,
          e.card.demo_preset,
        ),
        makeRow(
          "John Deere PowerTech 4045HFC92 (Interim Tier 4)",
          `${e.card.displacement} · 63 to 102 kW (Curves A to L)`,
          "Common-Rail · Wastegated + Cooled EGR + Exhaust throttle + Coupled DOC/DPF",
          e.card.datalinks,
          it4,
          "deere-it4-egr-dpf",
        ),
      ];
    }
    return [
      makeRow(
        e.name,
        `${e.card.displacement} · ${modelled.length} modelled variant${modelled.length === 1 ? "" : "s"}`,
        e.card.architecture,
        e.card.datalinks,
        primary,
        e.card.demo_preset,
      ),
    ];
  });

  const allVariants = selected.flatMap((e) => e.variants || []);
  const valFrac = (vid) => {
    const c = allVariants.find((v) => v.id === vid)?.validation?.checks;
    return c && c.total ? `${c.pass}/${c.total}` : "—";
  };
  const dtSum = (metricPrefix) => {
    let pass = 0; let total = 0;
    for (const vid of ["navistar-dt466-epa04", "navistar-dt466-epa04-245hp"]) {
      const mb = allVariants.find((v) => v.id === vid)?.validation?.metric_breakdown || [];
      for (const m of mb) {
        if (m.name.startsWith(metricPrefix)) { pass += m.pass; total += m.total; }
      }
    }
    return total ? `${pass}/${total}` : "—";
  };
  const reportedFail = (vid) => {
    const r = allVariants.find((v) => v.id === vid)?.validation?.by_role?.reported || {};
    const total = (r.pass || 0) + (r.fail || 0);
    return total ? `${r.fail || 0}/${total}` : "—";
  };
  const liveVerdictSummary = `Live validation verdicts (computed directly from the compiled report binaries): Deere 4045 Tier 3 (${valFrac("deere-4045-hf285-t3")} clean held-out checks; 4 non-calibration crank-angle speeds plus 4 calibration speeds), Deere 4045 Interim Tier 4 (${valFrac("deere-4045-it4-below-130kw")} checks across 10 distinct operating points from a Curve C fit; 6 non-2400 rpm curves uninspected during I6 selection), and Series 60 standard-power ratings (${valFrac("ddc-s60-12.7-ddec4")} rows across 10 distinct points at the 3 calibration speeds, with low-power codes reported separately where ${reportedFail("ddc-s60-12.7-ddec4")} low-power rows fail, and premium codes in their own report where ${reportedFail("ddc-s60-12.7-ddec4-premium")} rows fail). DT 466 passes ${dtSum("Boost")} boost checks (with EBP forced to the calibration-fitted line and assumed EGR N32) and ${dtSum("Torque")} torque checks (a per-speed linear T/q baseline beats the model on torque; see docs/validation.md).`;

  const provenanceRows = CLASS_LIST.map((cls) => h("tr", {
    class: "clickable",
    onclick: (e) => { if (isInteractiveClick(e)) return; location.hash = `#/provenance/${encodeURIComponent(cls)}`; },
  },
  h("td", { class: "nowrap" }, h("a", { href: `#/provenance/${encodeURIComponent(cls)}` }, clsTag(cls))),
  h("td", { class: "num" }, String(totalCounts[cls] || 0)),
  h("td", { class: "desc" }, CLASS_DESC[cls])));

  const cliRows = [
    ["uv run esim-ui", "Build release binaries and launch this local web interface on port 8765."],
    ["ESIM_VCAN=vcan0 uv run esim-ui", "Enable real-time SocketCAN frame transmission on vcan0 from New run."],
    ["cargo run --release -p esim-run -- --scenario <file> --out <dir>", "Run a scenario TOML directly and write Parquet logs, events, and bus captures."],
    ["uv run srcdb verify", "Check every fact quote against its stored PDF or text source."],
    ["./scripts/check --quick", "Run formatting, Clippy, cargo-deny, cargo-machete, proptest, replay, fuzz replay, type checks, and TLC/Z3 checks."],
  ];

  fill(main,
    head("Engine simulator", null,
      "Coupled diesel engine simulator for the John Deere 4045 (Tier 3 and Interim Tier 4), Detroit Diesel Series 60, and Navistar DT 466."),
    h("section", { class: "arch-wrap", "aria-label": "System architecture" },
      h("div", { class: "arch-svg-box" }, svg),
      detailSlot),
    h("h2", {}, "Modelled engines"),
    table(
      [{ label: "Engine" }, { label: "Fuel and air" }, { label: "Datalinks" }, { label: "Primary validation" }, { label: "" }],
      engineRows),
    h("section", { class: "guide-body", "aria-labelledby": "guide-h" },
      h("h2", { id: "guide-h" }, "Reference guide"),
      h("h3", {}, "Provenance classes"),
      h("div", { class: "guide-prose" },
        h("p", {}, "Parameters are tagged with one of seven source classes in each variant's TOML file. Select a class to inspect the underlying formulas, quotes, or assumptions.")),
      table([{ label: "Class" }, { label: "Count", num: true }, { label: "Rule" }], provenanceRows),
      h("h3", {}, "Validation roles and verdicts"),
      h("div", { class: "guide-prose" },
        h("p", {}, "Validation tables separate calibration rows (used to fit coefficients), held-out rows (checked against published ratings without refitting), and reported rows (printed for reference without an acceptance bar)."),
        h("p", {}, liveVerdictSummary)),
      h("h3", {}, "Fidelity levels and fault isolation"),
      h("div", { class: "guide-prose" },
        h("p", {}, "Mean-value runs average cylinder cycles and execute quickly for multi-minute fault, thermal, and datalink scenarios. Crank-angle runs resolve each cylinder and crankshaft inertia so single-cylinder misfires and compression leaks appear in crank segment timing. Fault campaigns pair each faulted run with a fault-free twin using the same random seed so sensor faults can be separated from engine faults.")),
      h("h3", {}, "Command line and live bus"),
      table(
        [{ label: "Command" }, { label: "Purpose" }],
        cliRows.map(([cmd, purpose]) => h("tr", {}, h("td", {}, cmd), h("td", { class: "desc" }, purpose))),
        { class: "cmd-table" })),
  );
  selectNode(activeId);
}

// ---------- Engines ----------

async function viewEngines(seq = navSeq) {
  setNav("engines");
  closeTrace();
  const list = await engines(true);
  if (seq !== navSeq) return;
  const selected = list.filter((e) => e.status === "selected");
  const others = list.filter((e) => e.status !== "selected");

  // Total parameter counts per provenance class across all modelled variants.
  const totalCounts = Object.fromEntries(CLASS_LIST.map((c) => [c, 0]));
  for (const e of selected) {
    for (const v of e.variants) {
      if (!v.classes) continue;
      for (const [k, n] of Object.entries(v.classes)) totalCounts[k] = (totalCounts[k] || 0) + n;
    }
  }
  let hovered = null;
  const applyHover = (cls) => {
    hovered = cls;
    main.querySelectorAll(".classbar, .classcounts").forEach((el) => {
      el.classList.toggle("has-highlight", Boolean(hovered));
      el.querySelectorAll("[data-cls]").forEach((s) => s.classList.toggle("hl", s.dataset.cls === hovered));
    });
  };
  setRailProvenance({
    title: "Parameter sources",
    counts: totalCounts,
    hint: "Click a class to inspect its parameters.",
    onHover: applyHover,
    onClick: (cls) => { location.hash = `#/provenance/${encodeURIComponent(cls)}`; },
  });

  fill(main,
    head("Engines", null, null,
      h("a", { class: "button small", href: "#/provenance/fact" }, "All parameters")),
    ...selected.map((e) => h("section", { class: "engine", "aria-labelledby": `e-${e.id}` },
      h("div", { class: "engine-head" },
        h("div", {},
          h("h2", { id: `e-${e.id}` }, e.name),
          e.card ? h("div", { class: "engine-specs" },
            h("b", {}, e.card.displacement), " · ", e.card.architecture, " · ", e.card.datalinks) : h("span", { class: "muted small" }, e.id)),
        e.card ? h("div", { class: "row" },
          h("a", { class: "button small", href: `#/run?preset=${encodeURIComponent(e.card.demo_preset)}` }, "Run demo")) : null),
      table(
        [{ label: "Variant" }, { label: "Description" }, { label: "Parameter set" }, { label: "Validation" }, { label: "" }],
        e.variants.map((v) => h("tr", {},
          h("td", {}, h("a", { href: `#/variant/${encodeURIComponent(v.id)}` }, v.id)),
          h("td", { class: "desc" }, v.description),
          h("td", {}, v.classes ? classBar(v.classes, null, v.id) : h("span", { class: "muted" }, v.validation ? "uses the base variant's set" : "documented only, not modelled")),
          h("td", {}, v.validation ? validationBrief(v.validation) : h("span", { class: "muted" }, "—")),
          h("td", { class: "nowrap" }, v.runnable ? h("a", { class: "button small", href: `#/run/${encodeURIComponent(v.id)}` }, "Run") : null))),
        { class: "engines-table" }))),
    h("h2", {}, "Reference and rejected engines"),
    h("p", { class: "muted" }, "Rejected and reference engines were not simulated. Thirteen engine families were compared, mainly on how much of their documentation is public, and the rejected ones scored below the three above. The reference engine is a Scania with a published simulation model, which was rebuilt from this simulator's parts to check them."),
    table([{ label: "Engine" }, { label: "Status" }, { label: "Variants" }],
      others.map((e) => h("tr", {}, h("td", {}, e.name), h("td", {}, e.status), h("td", { class: "desc" }, e.variants.map((v) => v.id).join(", ") || "—")))),
  );
}

// ---------- Variant: validation and parameters ----------

let paramFilter = { classes: new Set(CLASS_LIST), q: "" };

async function viewVariant(id, group, name, seq = navSeq) {
  setNav("engines");
  if (main.dataset.variant !== id) {
    const v = await api(`/api/variants/${encodeURIComponent(id)}`);
    if (seq !== navSeq) return;
    paramFilter = { classes: new Set(CLASS_LIST), q: "" };
    main.dataset.variant = id;
    fill(main,
      head(v.id, [h("a", { href: "#/engines" }, "Engines"), ` / ${v.engine_name}`], v.description,
        v.runnable ? h("a", { class: "button", href: `#/run/${encodeURIComponent(v.id)}` }, "Run a scenario") : null),
      validationSection(v),
      paramsSection(v),
    );
  }
  if (seq !== navSeq) return;
  if (group && name) await openTrace(id, group, name, null, seq); else closeTrace();
}

function validationColMeta(columns) {
  return columns.map((c) => {
    const pub = /\bpub(?:\.|lish|\b)/i.test(c);
    const mod = /\bmodel\b/i.test(c);
    const isResult = /^result\b|^pass$/i.test(c.trim());
    const numCol = !isResult && /dev|torque|bsfc|boost|ebp|icp|rpm|kpa|published|model|threshold|phi|p_im|p_em|air|t exh|t co|heat|filter|speed|q mg|x_|egr|lambda|t_|omega|eta_|p_max|ipr|p_hpop|q_|p_fric|p_bear|w_wg|q_smoke/i.test(c)
      && !/role|result|pass|quantity|point|group|code|rating|curve/i.test(c);
    const glyphs = [];
    if (pub) glyphs.push(pv("fact"));
    if (mod) glyphs.push(simulated());
    return { label: glyphs.length ? [...glyphs, " ", c] : [c], num: numCol, isResult };
  });
}

function validationCell(cell, meta, status) {
  const s = cell ?? "";
  if (meta.isResult) {
    const low = s.trim().toLowerCase();
    return h("td", {}, low === "pass" || low === "fail" ? pill(low, s) : h("span", { class: "muted", title: "no threshold: reported only" }, "no threshold"));
  }
  const cls = [meta.num ? "num" : "", status === "fail" ? "cell-fail" : ""].filter(Boolean).join(" ") || null;
  const title = status === "fail" ? "Exceeds acceptance threshold" : null;
  return h("td", { class: cls, title }, prettyCell(s));
}

function validationSection(v) {
  const sec = h("section", { "aria-labelledby": "val-h" }, h("h2", { id: "val-h" }, "Validation"));
  const val = v.validation;
  if (!val) {
    add(sec, h("p", { class: "muted" }, v.model
      ? "No validation report is configured for this variant."
      : "No validation report: this variant has no parameter set of its own, so nothing it would print could be compared."));
    return sec;
  }
  const breakdown = val.summary.metric_breakdown || [];
  add(sec,
    h("div", { class: "row" }, validationPill(val.summary),
      h("span", { class: "small muted" }, "From ", h("code", {}, val.command),
        val.params_hash ? [" · parameter set ", h("code", {}, val.params_hash.slice(0, 19) + "…")] : null)),
    breakdown.length ? h("div", { class: "metric-strip", "aria-label": "Held-out pass count by metric" },
      breakdown.map((m) => h("div", { class: `metric-cell ${m.pass === m.total ? "ok" : "warn"}` },
        h("span", { class: "mc-name" }, m.name),
        h("span", { class: "mc-val" }, `${m.pass}/${m.total}`)))) : null,
    val.audit_note ? h("p", { class: "notice audit-note" }, h("strong", {}, "Validation context. "), val.audit_note) : null,
    val.sources.length ? h("p", { class: "small", style: "margin-top:12px" }, pv("fact"), " Published values come from ",
      val.sources.map((s, i) => [i ? ", " : "", h("a", { class: "nowrap", href: `#/source/${encodeURIComponent(s.source)}/${s.page}` }, `${s.source} p.${s.page}`)]),
      ". ", simulated(), " Model values are computed by the simulator with the parameter set named above.") : null,
    val.note ? h("p", { class: "notice" }, val.note) : null,
  );
  const cols = validationColMeta(val.columns);
  const cellRows = val.cells || val.rows.map((r) => val.columns.map((c) => r[c] ?? ""));
  const statuses = val.cell_status || [];
  add(sec, table(cols, cellRows.map((cells, rIdx) => h("tr", {}, cells.map((cell, i) => validationCell(cell, cols[i], statuses[rIdx]?.[i])))), { class: "validation" }),
    h("p", { class: "small muted", style: "margin-top:8px" }, "Values as the binary prints them, in SI where no unit is named: torque N·m, BSFC kg/J, pressure Pa, temperature K, air flow kg/s, exhaust flow m³/s, power W."));
  for (const d of val.detail || []) {
    const dCols = validationColMeta(d.columns);
    const dStatuses = d.cell_status || [];
    add(sec, h("details", { style: "margin-top:12px" }, h("summary", {}, d.heading || "Operating detail at the validation points"),
      table(dCols, d.rows.map((r, rIdx) => h("tr", {}, r.map((c, i) => validationCell(c, dCols[i], dStatuses[rIdx]?.[i] || ""))))),
      d.notes.length ? h("p", { class: "small muted" }, d.notes.join(" ")) : null));
  }
  return sec;
}

function paramsSection(v) {
  const exploreLink = v.model
    ? h("a", { class: "button small", href: `#/provenance/fact?variant=${encodeURIComponent(v.id)}` }, "Open in Parameters")
    : null;
  const sec = h("section", { "aria-labelledby": "par-h" },
    h("div", { class: "section-head" },
      h("h2", { id: "par-h" }, "Parameters"),
      exploreLink));
  if (!v.model) {
    clearRailContext();
    add(sec, h("p", { class: "muted" }, "This variant has no parameter set."));
    return sec;
  }
  add(sec, h("p", { class: "muted" }, `${v.params.length} parameters in SI, as the kernel loads them (the calibration overlay replaces what it fits). Select one to see the fact, derivation or assumption behind it and the page it comes from.`));
  const tbody = h("tbody");
  const count = h("span", { class: "small muted", "aria-live": "polite" });
  const chipBtns = new Map();
  const syncFilters = () => {
    for (const [cls, btn] of chipBtns.entries()) {
      btn.setAttribute("aria-pressed", String(paramFilter.classes.has(cls)));
    }
    const allOn = paramFilter.classes.size === CLASS_LIST.length;
    const focusCls = paramFilter.classes.size === 1 ? [...paramFilter.classes][0] : "assumed";
    if (exploreLink) {
      const targetCls = paramFilter.classes.size === 1 ? [...paramFilter.classes][0] : "fact";
      exploreLink.setAttribute("href", `#/provenance/${encodeURIComponent(targetCls)}?variant=${encodeURIComponent(v.id)}`);
    }
    setRailProvenance({
      title: "Filter parameters",
      counts: v.classes,
      activeSet: paramFilter.classes,
      showReset: !allOn,
      hint: allOn ? "Toggle classes to filter the table." : `${paramFilter.classes.size} of ${CLASS_LIST.length} classes shown.`,
      footerLink: {
        href: `#/provenance/${encodeURIComponent(focusCls)}?variant=${encodeURIComponent(v.id)}`,
        label: `Inspect ${CLASS_LABEL[focusCls]} parameters`,
      },
      onClick: (cls) => {
        if (paramFilter.classes.has(cls)) paramFilter.classes.delete(cls);
        else paramFilter.classes.add(cls);
        render();
      },
      onReset: () => {
        paramFilter.classes = new Set(CLASS_LIST);
        render();
      },
    });
  };
  const render = () => {
    const q = paramFilter.q.toLowerCase();
    const rows = v.params.filter((p) => {
      if (!paramFilter.classes.has(p.class)) return false;
      if (!q) return true;
      return `${p.group}.${p.name} ${p.how || ""} ${p.why || ""} ${(p.assumptions || []).join(" ")}`.toLowerCase().includes(q);
    });
    count.textContent = `${rows.length} shown`;
    fill(tbody, ...rows.map((p) => {
      const href = `#/variant/${encodeURIComponent(v.id)}/param/${encodeURIComponent(p.group)}/${encodeURIComponent(p.name)}`;
      return h("tr", { class: "clickable", "data-param": `${p.group}.${p.name}`, onclick: (e) => { if (isInteractiveClick(e)) return; location.hash = href; } },
        h("td", {}, p.group),
        h("td", {}, h("a", { href }, p.name)),
        h("td", { class: "num" }, num(p.value)),
        h("td", {}, p.unit),
        h("td", {}, clsTag(p.class), p.facts ? h("span", { class: "small muted" }, ` · ${p.facts} fact${p.facts > 1 ? "s" : ""}`) : null,
          p.assumptions.length ? h("span", { class: "small muted" }, ` · ${p.assumptions.join(", ")}`) : null),
        basisCell(p));
    }));
    syncFilters();
  };
  const chips = CLASS_LIST.map((c) => {
    const btn = h("button", {
      type: "button", class: "chip", "aria-pressed": String(paramFilter.classes.has(c)),
      title: CLASS_DESC[c],
      onclick: () => {
        if (paramFilter.classes.has(c)) paramFilter.classes.delete(c); else paramFilter.classes.add(c);
        render();
      },
    }, pv(c), `${CLASS_LABEL[c] || c} ${v.classes[c]}`);
    chipBtns.set(c, btn);
    return btn;
  });
  add(sec,
    h("div", { class: "row", style: "margin-bottom:12px" },
      h("div", { class: "chips", role: "group", "aria-label": "Provenance classes shown" }, chips),
      h("label", { class: "inline" }, "Search", h("input", { type: "search", value: paramFilter.q, placeholder: "name, formula, or basis", oninput: (e) => { paramFilter.q = e.target.value; render(); } })),
      count),
    h("div", { class: "tablewrap", style: "max-height:70vh;overflow-y:auto" },
      h("table", { class: "params" },
        h("thead", {}, h("tr", {}, ["Group", "Parameter", "Value (SI)", "Unit", "Provenance", "Source / basis"].map((c, i) => h("th", { scope: "col", class: i === 2 ? "num" : null }, c)))),
        tbody)));
  render();
  return sec;
}

// ---------- Trace panel ----------

let traceCloseHref = null;

function closeTrace() {
  traceCloseHref = null;
  trace.hidden = true;
  shell.classList.remove("with-trace");
  document.querySelectorAll("tr.selected").forEach((r) => r.classList.remove("selected"));
}

async function openTrace(variant, group, name, onCloseHref = null, seq = navSeq) {
  const myTrace = ++traceSeq;
  const t = await api(`/api/params/${encodeURIComponent(variant)}/${encodeURIComponent(group)}/${encodeURIComponent(name)}`);
  if (myTrace !== traceSeq || seq !== navSeq) return;
  traceCloseHref = onCloseHref || `#/variant/${encodeURIComponent(variant)}`;
  document.querySelectorAll("tr.selected").forEach((r) => r.classList.remove("selected"));
  document.querySelector(`tr[data-param="${CSS.escape(`${variant}:${group}.${name}`)}"]`)?.classList.add("selected");
  document.querySelector(`tr[data-param="${CSS.escape(`${group}.${name}`)}"]`)?.classList.add("selected");
  const basis = [];
  if (t.derivation) basis.push(h("p", {}, h("b", {}, "Derivation. "), withCites(t.derivation)));
  if (t.calibration) basis.push(h("p", {}, h("b", {}, "Calibration. "), withCites(t.calibration)));
  if (t.note) basis.push(h("p", { class: "muted" }, withCites(t.note)));
  const facts = t.facts.map((f) => h("li", {},
    h("div", { class: "cls cls-fact" }, pv("fact"), h("b", {}, f.key)),
    f.fact ? [
      h("dl", { class: "kv", style: "margin-top:8px" },
        h("dt", {}, "Value in source"), h("dd", {}, `${num(f.fact.value)} ${f.fact.unit || ""}`),
        h("dt", {}, "Where"), h("dd", {}, f.fact.locator || "—"),
        h("dt", {}, "Confidence"), h("dd", {}, f.fact.confidence || "—"),
        h("dt", {}, "Verification"), h("dd", {}, f.fact.verification || "—"),
        f.fact.variant !== variant ? [h("dt", {}, "Variant"), h("dd", {}, f.fact.variant, " (sibling)")] : null),
      f.fact.quote ? h("blockquote", {}, f.fact.quote) : null,
    ] : h("p", { class: "notice error" }, "The cited fact is not in the fact files."),
    h("p", { class: "small" }, f.page === null ? `${f.record.title || f.source}, no page recorded` : h("a", { href: `#/source/${encodeURIComponent(f.source)}/${f.page}` }, `Open ${f.record.title || f.source}, page ${f.page}`),
      f.record.stored ? null : h("span", { class: "muted" }, " (document not stored locally; record only)"))));
  const assumed = t.assumptions.map((a) => {
    const kind = a.assumption && a.assumption.kind ? a.assumption.kind : "assumed";
    return h("li", {},
      h("div", { class: `cls cls-${kind}` }, pv(kind), CLASS_LABEL[kind] || kind, h("b", {}, a.id), a.assumption ? ` ${a.assumption.name}` : ""),
      a.assumption ? [
        h("p", { style: "margin-top:6px" }, a.assumption.statement),
        h("dl", { class: "kv" },
          h("dt", {}, "Value"), h("dd", {}, `${num(a.assumption.value)} ${a.assumption.unit || ""}`),
          a.assumption.range ? [h("dt", {}, "Sensitivity range"), h("dd", {}, `${num(a.assumption.range[0])} – ${num(a.assumption.range[1])}`)] : null,
          h("dt", {}, "Basis"), h("dd", {}, withCites(String(a.assumption.basis || "—")))),
        a.assumption.searched && a.assumption.searched.length
          ? [h("p", { class: "small", style: "margin:10px 0 4px" }, h("b", {}, "Where we looked")),
            h("ul", { class: "small", style: "margin:0;padding-left:18px;display:grid;gap:4px" }, a.assumption.searched.map((s) => h("li", {}, s)))]
          : null,
      ] : h("p", { class: "muted" }, "Defined in the design documents, not in this engine's assumptions file."));
  });
  fill(trace,
    h("header", {},
      h("div", {}, h("div", { class: "small muted" }, `${t.variant} · ${t.group}`), h("h2", { id: "trace-h" }, t.name)),
      onCloseHref === "close"
        ? h("button", { type: "button", class: "small", "aria-label": "Close provenance", onclick: closeTrace }, "Close")
        : h("a", { class: "button small", href: traceCloseHref, "aria-label": "Close provenance" }, "Close")),
    h("div", { class: "value" }, num(t.value), " ", h("span", { class: "muted", style: "font-size:1rem;font-weight:400" }, t.unit)),
    clsTag(t.class),
    ...basis,
    facts.length ? [h("h3", {}, `Facts (${facts.length})`), h("ul", { class: "trail" }, facts)] : null,
    assumed.length ? [h("h3", {}, `Assumptions (${assumed.length})`), h("ul", { class: "trail" }, assumed)] : null,
    !facts.length && !assumed.length && !basis.length ? h("p", { class: "muted" }, "No basis recorded.") : null,
  );
  trace.setAttribute("aria-labelledby", "trace-h");
  trace.hidden = false;
  shell.classList.add("with-trace");
}

// ---------- Source page ----------

async function viewSource(id, page, seq = navSeq) {
  setNav("engines");
  clearRailContext();
  const p = await api(`/api/sources/${encodeURIComponent(id)}/pages/${page}`);
  if (seq !== navSeq) return;
  const r = p.record;
  const quotes = p.facts.map((f) => f.quote).filter(Boolean);
  const text = h("div", { class: "page-text", tabindex: "0", "aria-label": "Page text" });
  if (p.text !== null) {
    const raw = p.text;
    const rx = (t) => t.replace(/[.*+?^${}()|[\]\\]/g, "\\$&");
    const spans = [];
    for (const q of quotes) {
      const words = q.trim().split(/\s+/).filter(Boolean).map(rx);
      if (!words.length) continue;
      const re = new RegExp(words.join("\\s+"));
      const m = re.exec(raw);
      if (m) {
        spans.push([m.index, m.index + m[0].length]);
        continue;
      }
      for (const line of q.split("\n").map((l) => l.trim()).filter((l) => l.length >= 6)) {
        const lr = new RegExp(line.split(/\s+/).map(rx).join("\\s+"));
        const lm = lr.exec(raw);
        if (lm) spans.push([lm.index, lm.index + lm[0].length]);
      }
    }
    spans.sort((a, b) => a[0] - b[0] || a[1] - b[1]);
    const merged = [];
    for (const [s, e] of spans) {
      if (!merged.length || s > merged[merged.length - 1][1]) merged.push([s, e]);
      else merged[merged.length - 1][1] = Math.max(merged[merged.length - 1][1], e);
    }
    let pos = 0;
    for (const [s, e] of merged) {
      if (s > pos) text.appendChild(document.createTextNode(raw.slice(pos, s)));
      text.appendChild(h("mark", {}, raw.slice(s, e)));
      pos = e;
    }
    if (pos < raw.length) text.appendChild(document.createTextNode(raw.slice(pos)));
  }
  const nav = h("div", { class: "row" },
    page > 1 ? h("a", { class: "button", href: `#/source/${encodeURIComponent(id)}/${page - 1}` }, "Previous page") : null,
    r.pages && page < r.pages ? h("a", { class: "button", href: `#/source/${encodeURIComponent(id)}/${page + 1}` }, "Next page") : null);
  main.dataset.variant = "";
  closeTrace();
  const safeUrl = r.url && /^https?:\/\//i.test(r.url) ? r.url : null;
  fill(main,
    head(r.title || id, [h("a", { href: "#/engines" }, "Engines"), " / source ", h("code", {}, id)],
      [r.publisher, r.published].filter(Boolean).join(", "), nav),
    h("dl", { class: "kv", style: "margin-top:16px" },
      h("dt", {}, "Page"), h("dd", {}, `${page}${r.pages ? ` of ${r.pages}` : ""} (index in the file, not the printed folio)`),
      h("dt", {}, "Record"), h("dd", {}, h("code", {}, r.file)),
      safeUrl ? [h("dt", {}, "Published at"), h("dd", {}, h("a", { href: safeUrl, rel: "noreferrer", target: "_blank" }, safeUrl))]
        : r.url ? [h("dt", {}, "Published at"), h("dd", {}, r.url)] : null,
      r.notes ? [h("dt", {}, "Notes"), h("dd", {}, r.notes)] : null),
    p.facts.length ? [h("h2", {}, `Facts quoted from this page (${p.facts.length})`),
      table([{ label: "Key" }, { label: "Variant" }, { label: "Value", num: true }, { label: "Unit" }, { label: "Quote" }, { label: "Verification" }],
        p.facts.map((f) => h("tr", {}, h("td", {}, pv("fact"), " ", f.key), h("td", {}, f.variant), h("td", { class: "num" }, num(f.value)), h("td", {}, f.unit),
          h("td", { class: "desc small mono" }, f.quote || "—"), h("td", {}, f.verification))))]
      : h("p", { class: "muted", style: "margin-top:16px" }, "No fact quotes this page."),
    h("h2", {}, "The page"),
    p.text === null
      ? h("p", { class: "notice" }, "The document is not stored locally, so its pages cannot be shown. The record names where it was published.")
      : h("div", { class: "grid2" },
        r.ext === "pdf" ? h("figure", { style: "margin:0" }, h("img", { class: "page-img", src: `/api/sources/${encodeURIComponent(id)}/pages/${page}/image`, alt: `Page ${page} of ${r.title || id}` }),
          h("figcaption", { class: "small muted" }, "The page as printed.")) : null,
        h("figure", { style: "margin:0" }, text, h("figcaption", { class: "small muted" }, "Extracted text in physical layout; quoted passages marked."))),
  );
}

// ---------- New run ----------

let setup = null;
const ENGINE1 = "deere-4045-hf285-t3";

function pointScenario(p, cat) {
  const doc = {
    description: `Steady ${p.label}`,
    variant: cat.variant,
    run: { seed: cat.seed, duration_s: 30.0, ...cat.run },
    start: { speed_rpm: p.speed_rpm, fuel_fraction: p.fuel_fraction },
    schedule: { governor: p.governor, lever: [[0.0, p.lever]], dyno: p.dyno, dyno_setpoint: [[0.0, p.dyno_setpoint]] },
  };
  if (Object.keys(cat.ecu).length) doc.ecu = { ...cat.ecu };
  return doc;
}

function pointsText(pts) { return pts.map(([t, v]) => `${t}, ${v}`).join("\n"); }
function parsePoints(text, what) {
  const pts = text.split("\n").map((l) => l.trim()).filter(Boolean).map((l) => l.split(/[,\s]+/).map(Number));
  if (!pts.length || pts.some((p) => p.length !== 2 || p.some((x) => !Number.isFinite(x)))) throw new Error(`${what}: one "time, value" pair per line`);
  return pts;
}

function variantGroupLabel(vid) {
  if (vid === "deere-4045-it4-below-130kw") return "John Deere 4045 IT4";
  if ((vid || "").startsWith("deere-4045")) return "John Deere 4045 T3";
  if ((vid || "").startsWith("ddc-s60")) return "Detroit Diesel Series 60";
  if ((vid || "").startsWith("navistar-dt466")) return "Navistar DT 466";
  return "Other scenarios";
}

function applyPresetOverrides(doc, overrides) {
  if (!overrides) return;
  if (overrides.duration_s !== undefined) doc.run.duration_s = overrides.duration_s;
  if (overrides.level !== undefined) doc.run.level = overrides.level;
  if (overrides.faults !== undefined) doc.fault = structuredClone(overrides.faults);
}

async function viewRunSetup(preselectVariant, query, seq = navSeq) {
  setNav("run");
  clearRailContext();
  closeTrace();
  main.dataset.variant = "";
  setup = setup || (await api("/api/scenarios"));
  if (seq !== navSeq) return;
  const cats = setup.catalogues;
  const presets = setup.presets || [];
  const fileBases = setup.scenarios.map((s) => ({
    key: `file:${s.name}`, group: `${variantGroupLabel(s.variant)} · Scenarios`,
    label: `${s.name}: ${s.description}`, doc: s.scenario, note: s.comment,
  }));
  const pointBases = Object.values(cats).flatMap((c) => c.points.map((p) => ({
    key: c.variant === ENGINE1 ? `point:${p.id}` : `point:${c.variant}:${p.id}`,
    group: `${variantGroupLabel(c.variant)} · Steady points`,
    label: `Steady point, ${c.variant}: ${p.label}`, doc: pointScenario(p, c),
    note: "A steady operating point of the engine's isolability matrix, no faults; add faults below.",
  })));
  const bases = [...fileBases, ...pointBases];
  const groups = new Map();
  for (const b of bases) {
    if (!groups.has(b.group)) groups.set(b.group, []);
    groups.get(b.group).push(b);
  }
  // The catalogue of the chosen scenario's engine (none for a variant without one).
  let cat = null;
  const form = h("form", { class: "stack", novalidate: true });
  const status = h("div", { "aria-live": "polite" });
  let doc = null;
  let leverText = "";
  let dynoText = "";
  let pace = "afap";
  const sel = h("select", { id: "base" },
    ...[...groups.entries()].map(([gLabel, items]) => h("optgroup", { label: gLabel },
      items.map((b) => h("option", { value: b.key }, b.label)))));
  const note = h("p", { class: "small muted" });
  const body = h("div", { class: "stack" });

  const fault_row = (f, i) => {
    const c = cat?.faults.find((x) => x.id === f.id);
    const hasValue = c
      ? c.range !== null || c.matrix !== null || "value" in (c.fields || {}) || "value" in f
      : "value" in f;
    return h("tr", {},
      h("td", {}, h("b", {}, f.id || "(scripted)"), h("div", { class: "small muted" }, `${f.layer} · ${f.target} · ${f.hook}`)),
      h("td", {}, hasValue ? h("input", { type: "number", step: "any", value: f.value ?? "", "aria-label": `Magnitude of ${f.id || f.hook}`, onchange: (e) => { f.value = parseNumInput(e.target.value); } }) : h("span", { class: "muted" }, "—"),
        c && c.range ? h("div", { class: "hint" }, `range ${num(c.range[0])} – ${num(c.range[1])}, sound ${num(c.sound)}`) : null),
      h("td", {}, h("input", { type: "number", step: "any", value: f.t_on_s, "aria-label": "On at (s)", onchange: (e) => { f.t_on_s = parseNumInput(e.target.value); } })),
      h("td", {}, h("input", { type: "number", step: "any", value: f.t_off_s ?? "", placeholder: "end of run", "aria-label": "Off at (s)", onchange: (e) => { if (e.target.value.trim() === "") delete f.t_off_s; else f.t_off_s = parseNumInput(e.target.value); } })),
      h("td", {}, h("button", { type: "button", class: "link", onclick: () => { doc.fault.splice(i, 1); draw(); } }, "Remove")));
  };

  const draw = () => {
    const r = doc.run, s = doc.start, sc = doc.schedule;
    doc.fault = doc.fault || [];
    const levelRadio = (val, label, hint) => h("label", { class: "inline" },
      h("input", { type: "radio", name: "level", value: val, checked: (r.level || "mean_value") === val, onchange: () => { if (val === "mean_value") delete r.level; else r.level = val; } }),
      h("span", {}, label, h("span", { class: "hint" }, ` ${hint}`)));
    const layers = cat ? [...new Set(cat.faults.map((f) => f.layer))] : [];
    const addSel = h("select", { "aria-label": "Fault to add" },
      layers.map((layer) => h("optgroup", { label: layer },
        cat.faults.filter((f) => f.layer === layer).map((f) => h("option", { value: f.id }, `${f.id}${f.level === "crank_angle" ? " (crank-angle)" : ""}`)))));
    const dynoModes = [
      ["torque", "Torque-controlled (N·m)"],
      ["speed", "Speed-controlled (rpm)"],
    ];
    if (sc.dyno === "vehicle" || sc.vehicle) dynoModes.push(["vehicle", "Vehicle road load (grade rad)"]);
    if (sc.dyno === "genset" || sc.genset) dynoModes.push(["genset", "Genset electrical load (W)"]);
    const preserved = [];
    if (doc.bus_input?.length) preserved.push(`${doc.bus_input.length} J1939 request${doc.bus_input.length === 1 ? "" : "s"}`);
    if (doc.j1587_input?.length) preserved.push(`${doc.j1587_input.length} J1587 input${doc.j1587_input.length === 1 ? "" : "s"}`);
    if (sc.diag_request?.length) preserved.push(`${sc.diag_request.length} diagnostic-switch interval${sc.diag_request.length === 1 ? "" : "s"}`);
    if (doc.obd2) preserved.push("OBD-II settings");
    if (sc.vehicle) preserved.push("vehicle road-load parameters");
    if (sc.genset) preserved.push("genset parameters");
    fill(body,
      h("fieldset", {}, h("legend", {}, "Plant level and length"),
        h("div", { class: "row" },
          levelRadio("mean_value", "Mean-value", "cycle-averaged cylinders"),
          levelRadio("crank_angle", "Crank-angle", "resolved cylinders and crankshaft; computes about eight times slower")),
        h("div", { class: "row" },
          h("label", {}, "Duration (s)", h("input", { type: "number", min: "1", step: "any", value: r.duration_s, id: "duration", onchange: (e) => { r.duration_s = parseNumInput(e.target.value); } })),
          h("label", {}, "Seed", h("input", { type: "number", min: "0", step: "1", value: r.seed, onchange: (e) => { r.seed = parseNumInput(e.target.value); } })),
          h("label", {}, "Start speed (rpm)", h("input", { type: "number", step: "any", value: s.speed_rpm, onchange: (e) => { s.speed_rpm = parseNumInput(e.target.value); } })),
          h("label", {}, "Start fuel (fraction of full load)", h("input", { type: "number", step: "any", min: "0", max: "1", value: s.fuel_fraction, onchange: (e) => { s.fuel_fraction = parseNumInput(e.target.value); } })))),
      h("fieldset", {}, h("legend", {}, "Schedule"),
        h("div", { class: "row" },
          h("label", {}, "Governor", h("select", { onchange: (e) => { sc.governor = e.target.value; } },
            [["all_speed", "All-speed (lever sets speed)"], ["pedal", "Pedal (lever sets torque demand)"]].map(([v, l]) => h("option", { value: v, selected: sc.governor === v }, l)))),
          h("label", {}, "Dynamometer", h("select", { onchange: (e) => { sc.dyno = e.target.value; } },
            dynoModes.map(([v, l]) => h("option", { value: v, selected: sc.dyno === v }, l))))),
        h("div", { class: "grid2" },
          h("label", {}, "Lever, 0 to 1: time (s), position per line", h("textarea", { id: "lever", rows: "5", oninput: (e) => { leverText = e.target.value; } }, leverText)),
          h("label", {}, "Dynamometer set point: time (s), value per line", h("textarea", { id: "dyno", rows: "5", oninput: (e) => { dynoText = e.target.value; } }, dynoText)))),
      h("fieldset", {}, h("legend", {}, "Faults"),
        h("p", { class: "small muted" }, cat
          ? `Catalogued faults of ${cat.variant}, at any layer. Magnitudes are in the hook's unit; the catalogue's range and sound value are shown. A step at the on time; off is optional.`
          : `${doc.variant} has no fault catalogue: the scenario file's own faults only.`),
        doc.fault.length
          ? table([{ label: "Fault" }, { label: "Magnitude" }, { label: "On (s)" }, { label: "Off (s)" }, { label: "" }], doc.fault.map(fault_row))
          : h("p", { class: "empty" }, "No faults: a fault-free run."),
        cat ? h("div", { class: "row" }, addSel, h("button", { type: "button", onclick: () => {
          const c = cat.faults.find((x) => x.id === addSel.value);
          const defaultOn = r.duration_s <= 5.0 ? Math.max(0.5, Number((r.duration_s * 0.25).toFixed(2))) : 5.0;
          const t = { id: c.id, layer: c.layer, target: c.target, hook: c.hook, ...c.fields, t_on_s: defaultOn };
          if (c.matrix !== null) t.value = c.matrix;
          if (c.level === "crank_angle") r.level = "crank_angle";
          doc.fault.push(t);
          draw();
        } }, "Add fault")) : null),
      h("fieldset", {}, h("legend", {}, "Pace and bus"),
        h("label", { class: "inline" }, h("input", { type: "radio", name: "pace", value: "afap", checked: pace === "afap", onchange: () => { pace = "afap"; } }), "As fast as possible; frames go to the capture only"),
        h("label", { class: "inline" }, h("input", { type: "radio", name: "pace", value: "realtime", checked: pace === "realtime", disabled: !setup.iface_up, onchange: () => { pace = "realtime"; } }),
          `Real time on ${setup.iface}, so client software can listen`, setup.iface_up ? null : h("span", { class: "hint" }, ` (interface ${setup.iface} is not up; see docs/live-bus.md)`)),
        preserved.length ? h("p", { class: "small muted" }, `Preserved from the scenario file: ${preserved.join(", ")}.`) : null),
    );
  };

  const loadDoc = (nextDoc, descNote) => {
    doc = structuredClone(nextDoc);
    cat = cats[doc.variant] || null;
    leverText = pointsText(doc.schedule.lever);
    dynoText = pointsText(doc.schedule.dyno_setpoint);
    note.textContent = descNote || "";
    draw();
  };

  const choose = () => {
    const b = bases.find((x) => x.key === sel.value);
    if (!b) return;
    loadDoc(b.doc, b.note);
  };
  const applyPreset = async (preset, runImmediately = false) => {
    const b = bases.find((x) => x.key === preset.base_key);
    if (!b) return;
    sel.value = b.key;
    const next = structuredClone(b.doc);
    applyPresetOverrides(next, preset.overrides);
    next.description = preset.title;
    loadDoc(next, preset.summary);
    if (runImmediately) {
      const payload = structuredClone(doc);
      if (!payload.fault?.length) delete payload.fault;
      const r = await api("/api/runs", { body: { scenario: payload, name: preset.id, realtime: false } });
      if (seq !== navSeq) return;
      location.hash = `#/runs/${encodeURIComponent(r.id)}`;
    } else {
      form.scrollIntoView({ behavior: "smooth", block: "start" });
    }
  };
  sel.addEventListener("change", choose);

  const presetId = query?.get("preset");
  const cloneId = query?.get("clone");
  const forVariant = preselectVariant && bases.find((b) => b.doc.variant === preselectVariant);
  if (forVariant) sel.value = forVariant.key;
  else if (bases.some((b) => b.key === "file:m4-roundtrip")) sel.value = "file:m4-roundtrip";

  add(form,
    h("fieldset", {}, h("legend", {}, "Start from"),
      h("label", { for: "base" }, "Scenario file or operating point"), sel, note),
    body,
    h("div", { class: "row" }, h("button", { class: "primary", type: "submit" }, "Start run"), status));
  form.addEventListener("submit", async (e) => {
    e.preventDefault();
    fill(status);
    try {
      doc.schedule.lever = parsePoints(form.querySelector("#lever").value, "Lever");
      doc.schedule.dyno_setpoint = parsePoints(form.querySelector("#dyno").value, "Dynamometer");
      if (!Number.isFinite(doc.run.duration_s) || doc.run.duration_s <= 0) throw new Error("Duration must be a positive number");
      if (doc.run.seed !== undefined && (!Number.isInteger(doc.run.seed) || doc.run.seed < 0)) throw new Error("Seed must be a non-negative integer");
      if (!Number.isFinite(doc.start.speed_rpm) || doc.start.speed_rpm <= 0) throw new Error("Start speed must be a positive number");
      if (!Number.isFinite(doc.start.fuel_fraction) || doc.start.fuel_fraction < 0 || doc.start.fuel_fraction > 1) throw new Error("Start fuel fraction must be between 0 and 1");
      for (const f of doc.fault || []) {
        const fname = f.id || f.hook || "fault";
        if ("value" in f && !Number.isFinite(f.value)) throw new Error(`${fname}: magnitude must be a finite number`);
        if (!Number.isFinite(f.t_on_s) || f.t_on_s < 0) throw new Error(`${fname}: on time must be a non-negative number`);
        if ("t_off_s" in f && (!Number.isFinite(f.t_off_s) || f.t_off_s < f.t_on_s)) throw new Error(`${fname}: off time must be a number >= on time`);
      }
      const payload = structuredClone(doc);
      if (!payload.fault?.length) delete payload.fault;
      const realtime = form.querySelector('input[name="pace"]:checked').value === "realtime";
      const r = await api("/api/runs", { body: { scenario: payload, name: sel.selectedOptions[0].textContent.split(":")[0], realtime } });
      if (seq !== navSeq) return;
      location.hash = `#/runs/${encodeURIComponent(r.id)}`;
    } catch (err) {
      fill(status, errorBox(err));
    }
  });
  const presetList = presets.length ? h("section", { class: "demo-list", "aria-labelledby": "presets-h" },
    h("h2", { id: "presets-h", style: "margin-top:20px" }, "Quick-start demos"),
    table(
      [{ label: "Engine" }, { label: "Scenario" }, { label: "" }],
      presets.map((p) => h("tr", { "data-preset": p.id },
        h("td", { class: "nowrap small muted" }, p.engine),
        h("td", {}, h("div", { class: "demo-title" }, p.title), h("div", { class: "demo-desc" }, p.summary)),
        h("td", {}, h("div", { class: "demo-actions" },
          h("button", { type: "button", class: "small", onclick: () => { applyPreset(p, false); } }, "Load"),
          h("button", { type: "button", class: "primary small", onclick: () => { applyPreset(p, true).catch((err) => fill(status, errorBox(err))); } }, "Run now"))))))) : null;

  fill(main,
    head("New run", null, null),
    presetList,
    h("div", { style: "margin-top:24px" }, form));

  if (cloneId) {
    const prev = await api(`/api/runs/${encodeURIComponent(cloneId)}`);
    if (seq !== navSeq) return;
    if (prev.scenario && prev.scenario.schedule) {
      const cloneKey = `__clone__:${cloneId}`;
      const cloneLabel = `Cloned from ${cloneId} (${prev.variant}): ${prev.name || prev.description || "scenario"}`;
      const cloneNote = `Cloned from run ${cloneId} (${prev.name || prev.variant}). Tweak parameters or faults and start a new run.`;
      bases.unshift({ key: cloneKey, group: "Cloned run", label: cloneLabel, doc: prev.scenario, note: cloneNote });
      const opt = h("option", { value: cloneKey }, cloneLabel);
      sel.prepend(opt);
      sel.value = cloneKey;
      loadDoc(prev.scenario, cloneNote);
    } else choose();
  } else if (presetId) {
    const preset = presets.find((p) => p.id === presetId);
    if (preset) await applyPreset(preset, false);
    else choose();
  } else {
    choose();
  }
}

// ---------- Runs ----------

async function viewRuns(seq = navSeq) {
  setNav("runs");
  clearRailContext();
  closeTrace();
  main.dataset.variant = "";
  const list = await api("/api/runs");
  if (seq !== navSeq) return;
  fill(main,
    head("Runs", null, null,
      h("a", { class: "button", href: "#/run" }, "New run")),
    h("div", { style: "margin-top:24px" },
      list.length ? table([{ label: "Run" }, { label: "Scenario" }, { label: "Level" }, { label: "Duration", num: true }, { label: "Seed", num: true }, { label: "State" }],
        list.map((r) => h("tr", { class: "clickable", onclick: (e) => { if (isInteractiveClick(e)) return; location.hash = `#/runs/${encodeURIComponent(r.id)}`; } },
          h("td", {}, h("a", { href: `#/runs/${encodeURIComponent(r.id)}` }, r.id)), h("td", {}, r.name || r.description),
          h("td", {}, r.level === "crank_angle" ? "crank-angle" : "mean-value"), h("td", { class: "num" }, `${r.duration_s} s`),
          h("td", { class: "num" }, r.seed), h("td", {}, pill(r.state)))))
        : h("div", { class: "panel empty" }, "No runs yet. ", h("a", { href: "#/run" }, "Start one"), ".")));
}

const CAN2_MODULES = { idm: "injector drive module", egr_module: "EGR drive module" };
function j1587Code(p) { return `${p.pid !== undefined ? `PID ${p.pid}` : `SID ${p.sid}`} FMI ${p.fmi}`; }
function j1587Block(b) { return b.pid === 0 && b.data.length === 2 ? `requests PID ${parseInt(b.data, 16)}` : `PID ${b.pid}${b.data ? ` data ${b.data}` : ""}`; }
function eventText(e) {
  const p = e.payload || {};
  const module = CAN2_MODULES[e.source] || e.source;
  switch (e.kind) {
    case "fault_on": {
      const desc = [p.layer, p.target || e.source, p.hook].filter(Boolean).join(" ");
      const val = p.value !== null && p.value !== undefined ? ` = ${num(p.value)}` : "";
      return [`Fault on: ${p.id || e.source}`, `${desc}${val}`];
    }
    case "fault_off": return [`Fault off: ${p.id || e.source}`, ""];
    case "dpf_regen": return ["DPF regeneration", p.active ? "active regeneration started" : "active regeneration ended"];
    case "dtc_pending": return [`DTC pending ${e.source}`, p.spn !== undefined ? `SPN ${p.spn} FMI ${p.fmi}`
      : p.dtc !== undefined ? `DTC ${p.dtc}: ${j1587Code(p)}` : j1587Code(p)];
    case "dtc_active": return [`DTC active ${e.source}`, p.spn !== undefined ? `SPN ${p.spn} FMI ${p.fmi}, occurrences ${p.oc}`
      : p.dtc !== undefined ? `DTC ${p.dtc}: ${j1587Code(p)}, occurrences ${p.count}` : `${j1587Code(p)}, flash code ${p.flash}, occurrences ${p.count}`];
    case "dtc_healed": return [`DTC healed ${e.source}`, ""];
    case "dtc_cleared": return [`DTC cleared ${e.source}`, ""];
    case "lamp": return ["Lamps", p.sel !== undefined ? `stop engine ${p.sel}, check engine ${p.cel}`
      : p.amber !== undefined ? `amber ENGINE ${p.amber}, red ENGINE ${p.red}` : `amber warning ${p.awl}, red stop ${p.rsl}`];
    case "derate": return ["Derate", p.fl_factor !== undefined ? `full-load factor ${num(p.fl_factor)}` : `target ${num(p.target)}`];
    case "shutdown_warning": return ["Shutdown warning", "engine protection shutdown pending"];
    case "shutdown": return ["Engine shutdown", "engine protection stopped fuel delivery"];
    case "engine_state": return ["Engine state", p.state !== undefined ? `state ${p.state}` : ""];
    case "request_rx": return ["Request received", `PGN ${p.pgn} from ${p.from !== undefined ? Number(p.from).toString(16).toUpperCase() : "?"}`];
    case "nack_tx": return ["NACK sent", `PGN ${p.pgn}`];
    case "address_claim": return ["Address claimed", `source address ${p.sa}`];
    case "cannot_claim": return ["Address claim lost", `SA ${p.sa ?? "?"}${p.competitor_name ? ` (competitor ${p.competitor_name})` : ""}`];
    case "tp_abort": return ["TP.CM abort", `PGN ${p.pgn ?? "?"}${p.peer !== undefined ? ` peer ${Number(p.peer).toString(16).toUpperCase()}` : ""}${p.reason !== undefined ? ` reason ${p.reason}` : ""}`];
    case "tp_dt_dropped": return ["TP.DT packet dropped", `PGN ${p.pgn ?? "?"} seq ${p.seq ?? "?"}${p.packet !== undefined ? ` packet ${p.packet}` : ""}`];
    case "rx_frame_ignored": return ["Frame ignored", p.id ? `CAN ID ${p.id}` : ""];
    case "j1587_rx": return [`J1587 from MID ${p.mid}`, (p.params || []).map(j1587Block).join(", ")];
    case "can2_lost": return [`CAN 2: ${module} lost`, "the ECM hears no message from it"];
    case "can2_restored": return [`CAN 2: ${module} heard again`, ""];
    case "can2_safe_state": return [`CAN 2: ${module} ${p.on ? "enters" : "leaves"} its safe state`, p.on ? (e.source === "idm" ? "no injection" : "valve closed") : ""];
    default: return [e.kind.replaceAll("_", " "), JSON.stringify(p)];
  }
}
function eventClass(k) {
  if (k.startsWith("fault") || k === "shutdown") return "ev-fault";
  if (k.startsWith("dtc") || k === "lamp" || k === "derate" || k === "dpf_regen" || k === "shutdown_warning" || k.startsWith("can2")) return "ev-dtc";
  return "ev-bus";
}

function faultBands(events) {
  const open = new Map(), bands = [];
  for (const e of events) {
    const key = e.payload?.id || e.source;
    if (e.kind === "fault_on") open.set(key, e.t);
    if (e.kind === "fault_off" && open.has(key)) { bands.push({ t0: open.get(key), t1: e.t, label: key }); open.delete(key); }
  }
  for (const [k, t0] of open) bands.push({ t0, t1: null, label: k });
  return bands;
}

async function viewRun(id, seq = navSeq) {
  setNav("runs");
  clearRailContext();
  closeTrace();
  main.dataset.variant = "";
  const s = await api(`/api/runs/${encodeURIComponent(id)}`);
  if (seq !== navSeq) return;
  const vs = await variantStatus(s.variant);
  if (seq !== navSeq) return;
  const state = h("span", { id: "run-state" }, pill(s.state));
  const stopBtn = h("button", {
    type: "button", class: "danger small", hidden: s.state !== "running",
    onclick: async () => {
      stopBtn.disabled = true;
      try { await api(`/api/runs/${encodeURIComponent(id)}/stop`, { method: "POST" }); }
      catch (err) { fill(errorSlot, errorBox(err)); stopBtn.disabled = false; }
    },
  }, "Stop run");
  const cloneLink = h("a", { class: "button small", href: `#/run?clone=${encodeURIComponent(id)}` }, "Clone & edit");
  const headerExtra = h("div", { class: "toolbar" }, state, stopBtn, cloneLink);
  const identity = h("div", { class: "identity" },
    h("span", {}, "Variant ", h("a", { href: `#/variant/${encodeURIComponent(s.variant)}` }, h("b", {}, s.variant)), " ", vs ? validationPill(vs.validation) : null),
    h("span", {}, "Level ", h("b", {}, s.level === "crank_angle" ? "crank-angle" : "mean-value")),
    h("span", {}, "Seed ", h("b", {}, s.seed)),
    h("span", {}, "Simulated ", h("b", {}, `${s.duration_s} s`)),
    s.iface ? h("span", {}, "Real time on ", h("b", {}, s.iface)) : h("span", {}, "As fast as possible"));
  const idFinal = h("div", { class: "identity" });
  const downloads = h("div", { class: "download-strip" });
  const renderDownloads = (files) => {
    if (!files?.length) { fill(downloads); return; }
    fill(downloads,
      h("span", { class: "muted" }, "Artifacts:"),
      ...files.map((f) => h("a", {
        href: `/api/runs/${encodeURIComponent(id)}/download/${encodeURIComponent(f.name)}`,
        download: `${id}-${f.name}`,
      }, f.name)));
  };
  renderDownloads(s.files);

  const xMax = s.duration_s;
  const live = { truth: {}, measured: {}, events: [], frames: [], counts: {}, j1708Frames: [], j1708Counts: {} };
  const grid = h("div", { class: "grid2" });
  destroyCharts();
  const syncHover = (t) => { for (const ch of charts) ch.setHover(t); };
  let pinnedT = null;
  const pinSlot = h("span", { class: "small muted" });
  const setPin = (t, label = "") => {
    pinnedT = pinnedT === t ? null : t;
    for (const ch of charts) ch.setPin(pinnedT);
    if (pinnedT !== null) {
      fill(pinSlot, h("span", {}, h("i", { class: "k-pin" }), `Pinned ${pinnedT.toFixed(2)} s (${label}) `),
        h("button", { type: "button", class: "link small", onclick: () => setPin(pinnedT) }, "Clear"));
    } else {
      fill(pinSlot);
    }
    renderEvents();
  };

  const chans = s.channels || (setup || (await api("/api/scenarios"))).channels;
  if (seq !== navSeq) return;
  const chartFor = new Map();
  for (const c of chans) {
    const fig = h("figure", { class: "chart", "data-channel": c.id },
      h("figcaption", {}, h("span", {}, h("b", {}, c.label), h("span", { class: "muted" }, ` (${c.unit})`)), h("span", { class: "readout" })),
      h("canvas", { role: "img", "aria-label": `${c.label} against time: ${c.truth ? "plant value at the sensor" : ""}${c.truth && c.measured ? " and " : ""}${c.measured ? "controller's processed value" : ""}` }));
    const series = [];
    if (c.truth) series.push({ key: "truth", label: "truth", short: "truth", color: "--truth", width: 1.75 });
    if (c.measured) series.push({ key: "measured", label: "measured", short: "meas.", color: "--measured", width: 1.25, step: true });
    const ch = new TimeChart(fig, { series, xMax, onHover: syncHover });
    chartFor.set(c.id, ch);
    charts.push(ch);
    grid.append(fig);
  }
  // Crank-segment deviation (`seg.cyl*_dev`) is emitted by Deere Level 16 in crank-angle mode
  // (not by Series 60 DDEC IV or DT 466); mount the chart lazily only when segment series arrive.
  const segColors = [
    "oklch(47% 0.13 252)", "oklch(58% 0.13 72)", "oklch(50% 0.17 342)",
    "oklch(50% 0.09 190)", "oklch(52% 0.15 135)", "oklch(55% 0.16 25)",
  ];
  let segChart = null;
  let segKeys = [];
  const ensureSegChart = (keys) => {
    if (segChart || !keys.length) return;
    segKeys = keys;
    const segFig = h("figure", { class: "chart", "data-channel": "crank_segments" },
      h("figcaption", {}, h("span", {}, h("b", {}, "Crank segment deviation per cylinder"), h("span", { class: "muted" }, " (controller, 1)")), h("span", { class: "readout" })),
      h("canvas", { role: "img", "aria-label": "Per-cylinder crank segment deviation against time" }));
    segChart = new TimeChart(segFig, {
      series: segKeys.map((k, i) => {
        const n = k.slice("seg.cyl".length, -"_dev".length);
        return { key: k, label: `cyl ${n}`, short: `c${n}`, color: segColors[i % segColors.length], width: 1.25 };
      }),
      xMax, onHover: syncHover,
    });
    segChart.setBands(faultBands(live.events));
    segChart.setPin(pinnedT);
    charts.push(segChart);
    grid.append(segFig);
  };
  const evList = h("ul");
  const counts = h("tbody", { id: "group-counts" });
  const frames = h("tbody");
  let busFilter = "";
  let busPaused = false;
  let j1708Filter = "";
  let j1708PidFilter = null;
  const busFilterInput = h("input", {
    type: "search", placeholder: "Filter PGN, acronym, ID, or SPN", "aria-label": "Filter J1939 frames",
    oninput: (e) => { busFilter = e.target.value.trim().toLowerCase(); renderBus(); },
  });
  const pauseBtn = h("button", {
    type: "button", class: "small", "aria-pressed": "false",
    onclick: () => {
      busPaused = !busPaused;
      pauseBtn.setAttribute("aria-pressed", String(busPaused));
      pauseBtn.textContent = busPaused ? "Resume traffic" : "Pause traffic";
      if (!busPaused) renderBus();
    },
  }, "Pause traffic");
  const busMatchCount = h("span", { class: "small muted" });

  const j1708Section = h("section", { "aria-labelledby": "j1708-h", hidden: true });
  const j1708Counts = h("tbody", { id: "j1708-counts" });
  const j1708Frames = h("tbody");
  const j1708FilterInput = h("input", {
    type: "search", placeholder: "Filter PID, MID, or decoded text", "aria-label": "Filter J1708 messages",
    oninput: (e) => { j1708PidFilter = null; j1708Filter = e.target.value.trim().toLowerCase(); renderBus(); },
  });
  fill(j1708Section,
    h("h2", { id: "j1708-h" }, "J1708 / J1587 traffic"),
    h("div", { class: "filter-row" }, j1708FilterInput,
      h("span", { class: "small muted" }, "Click any PID row to filter messages.")),
    h("div", { class: "grid2" },
      h("div", { class: "tablewrap", style: "max-height:320px;overflow-y:auto" },
        h("table", {}, h("thead", {}, h("tr", {}, h("th", {}, "PID"), h("th", { class: "num" }, "Messages"))), j1708Counts)),
      h("div", { class: "tablewrap frames", style: "max-height:320px;overflow-y:auto" },
        h("table", {}, h("thead", {}, h("tr", {}, ["Time (s)", "MID", "Data", "Decoded"].map((c) => h("th", {}, c)))), j1708Frames))));
  const errorSlot = h("div");

  const renderEvents = () => {
    // Consecutive repeats of one identical event (same kind, source, and payload)
    // are folded into one line with their count and span; distinct transitions are kept.
    const folded = [];
    for (const e of live.events) {
      const last = folded[folded.length - 1];
      const payloadKey = JSON.stringify(e.payload || {});
      if (last && last.e.kind === e.kind && last.e.source === e.source && last.payloadKey === payloadKey && e.kind !== "fault_on" && e.kind !== "fault_off") {
        last.n += 1;
        last.t1 = e.t;
      } else {
        folded.push({ e, payloadKey, n: 1, t1: e.t });
      }
    }
    fill(evList, ...folded.map(({ e, n, t1 }) => {
      const [k, d] = eventText(e);
      const isPinned = pinnedT !== null && Math.abs(pinnedT - e.t) < 1e-6;
      return h("li", {
        class: `ev-clickable${isPinned ? " ev-pinned" : ""}`,
        title: "Click to pin this timestamp on all charts",
        onclick: () => setPin(e.t, k),
      },
      h("span", { class: "num" }, `${e.t.toFixed(2)} s`),
      h("span", {}, h("span", { class: `ev-kind ${eventClass(e.kind)}` }, k),
        n > 1 ? h("span", { class: "muted" }, ` ×${n} until ${t1.toFixed(2)} s`) : null, d ? h("div", { class: "muted" }, d) : null));
    }));
    const bands = faultBands(live.events);
    charts.forEach((c) => c.setBands(bands));
  };
  const renderBus = () => {
    fill(counts, ...Object.entries(live.counts).sort((a, b) => b[1] - a[1]).map(([g, n]) =>
      h("tr", {
        class: `clickable${busFilter === g.toLowerCase() ? " selected" : ""}`,
        title: "Click to filter traffic by this group",
        onclick: () => {
          busFilter = busFilter === g.toLowerCase() ? "" : g.toLowerCase();
          busFilterInput.value = busFilter;
          renderBus();
        },
      }, h("td", {}, g), h("td", { class: "num" }, n))));
    if (!busPaused) {
      const matched = live.frames.filter((f) => {
        if (!busFilter) return true;
        if (String(f.acronym || "").toLowerCase().includes(busFilter)) return true;
        if (String(f.id || "").toLowerCase().includes(busFilter)) return true;
        if (String(f.pgn || "").includes(busFilter)) return true;
        return (f.values || []).some((v) => String(v.name || "").toLowerCase().includes(busFilter) || String(v.spn || "").includes(busFilter));
      });
      busMatchCount.textContent = busFilter ? `${matched.length} matching frames shown` : `showing newest ${Math.min(40, matched.length)} of ${live.frames.length} captured tail frames`;
      fill(frames, ...matched.slice(-40).reverse().map((f) => h("tr", {},
        h("td", { class: "num" }, f.t.toFixed(3)), h("td", { class: "mono" }, f.id), h("td", {}, f.acronym),
        h("td", { class: "mono" }, f.data),
        h("td", { class: "values" }, f.values.slice(0, 4).map((v, i) => h("span", { title: `SPN ${v.spn}, layout from ${v.source} p.${v.page}` }, i ? " · " : "", `${v.name} ${v.value === null ? "n/a" : num(v.value, 5)} ${v.value === null ? "" : v.unit}`))))));
    }
    const jEntries = Object.entries(live.j1708Counts);
    if (jEntries.length || live.j1708Frames.length) {
      j1708Section.hidden = false;
      fill(j1708Counts, ...jEntries.sort((a, b) => b[1] - a[1]).map(([p, n]) => {
        const pidMatch = /^PID\s+(\d+)\b/.exec(p);
        const token = pidMatch ? pidMatch[1] : p.toLowerCase();
        const isSel = j1708PidFilter === token;
        return h("tr", {
          class: `clickable${isSel ? " selected" : ""}`,
          onclick: () => {
            if (j1708PidFilter === token) {
              j1708PidFilter = null;
              j1708Filter = "";
              j1708FilterInput.value = "";
            } else {
              j1708PidFilter = token;
              j1708Filter = "";
              j1708FilterInput.value = pidMatch ? `PID ${token}` : token;
            }
            renderBus();
          },
        }, h("td", {}, p), h("td", { class: "num" }, n));
      }));
      if (!busPaused) {
        const jMatched = live.j1708Frames.filter((m) => {
          if (j1708PidFilter !== null) {
            if (j1708PidFilter === "bad_checksum") return Boolean(m.error);
            return (m.pids || []).some((pid) => String(pid) === j1708PidFilter);
          }
          if (!j1708Filter) return true;
          if (String(m.mid) === j1708Filter || `mid ${m.mid}` === j1708Filter) return true;
          if ((m.pids || []).some((pid) => String(pid) === j1708Filter || `pid ${pid}` === j1708Filter)) return true;
          if (m.error && String(m.error).toLowerCase().includes(j1708Filter)) return true;
          return (m.values || []).some((v) => String(v.name || "").toLowerCase().includes(j1708Filter) || String(v.value || "").toLowerCase().includes(j1708Filter));
        });
        fill(j1708Frames, ...jMatched.slice(-40).reverse().map((m) => h("tr", {},
          h("td", { class: "num" }, m.t.toFixed(3)), h("td", { class: "mono" }, String(m.mid)),
          h("td", { class: "mono" }, m.data),
          h("td", { class: "values" }, m.error
            ? h("span", { class: "ev-fault" }, m.error)
            : (m.values || []).slice(0, 4).map((v, i) =>
              h("span", {}, i ? " · " : "", `${v.name} ${typeof v.value === "number" ? num(v.value, 5) : v.value}${v.unit ? ` ${v.unit}` : ""}`))))));
      }
    }
  };
  const apply = (truth, measured, replace) => {
    for (const c of chans) {
      const ch = chartFor.get(c.id);
      if (truth[c.id]) (replace ? ch.set : ch.append).call(ch, "truth", truth.t, truth[c.id]);
      if (measured[c.id]) (replace ? ch.set : ch.append).call(ch, "measured", measured.t, measured[c.id]);
    }
    if (s.level === "crank_angle") {
      const keys = Object.keys(measured)
        .filter((k) => /^seg\.cyl\d+_dev$/.test(k) && Array.isArray(measured[k]) && measured[k].some((v) => v !== null))
        .sort((a, b) => Number(a.slice("seg.cyl".length, -"_dev".length)) - Number(b.slice("seg.cyl".length, -"_dev".length)));
      if (keys.length) ensureSegChart(keys);
      if (segChart) {
        for (const k of segKeys) {
          if (Array.isArray(measured[k]) && measured[k].length) {
            (replace ? segChart.set : segChart.append).call(segChart, k, measured.t, measured[k]);
          }
        }
      }
    }
  };

  let offsets = { live: 0, bus: 0, j1708: 0 };
  let finishing = false;
  let inFlight = false;
  let pollFailed = false;
  const finish = async (st) => {
    if (finishing) return;
    finishing = true;
    stopTimers(seq);
    stopBtn.hidden = true;
    busPaused = false;
    pauseBtn.setAttribute("aria-pressed", "false");
    pauseBtn.textContent = "Pause traffic";
    fill(state, pill(st));
    const full = await api(`/api/runs/${encodeURIComponent(id)}`);
    if (seq !== navSeq) return;
    renderDownloads(full.files);
    if (st === "failed") {
      fill(errorSlot, errorBox(`The simulator stopped with an error: ${full.error || "no message"}`));
      return;
    }
    const r = await api(`/api/runs/${encodeURIComponent(id)}/result`);
    if (seq !== navSeq) return;
    apply(r.truth, r.measured, true);
    live.events = r.events;
    live.counts = r.frame_counts;
    live.frames = r.frames || [];
    live.j1708Counts = r.j1708_counts || {};
    live.j1708Frames = r.j1708_frames || [];
    renderEvents();
    renderBus();
    const id_ = r.identity;
    fill(idFinal,
      h("span", {}, "Scenario hash ", h("code", {}, (id_["esim.scenario_hash"] || "").slice(0, 16))),
      h("span", {}, "Parameter set ", h("code", {}, (id_["esim.params_hash"] || "").slice(0, 23))),
      h("span", {}, "Build ", h("code", {}, id_["esim.build_id"] || "")),
      h("span", {}, "Ticks ", h("b", {}, full.summary?.ticks ?? "")));
    if (st === "stopped") fill(errorSlot, errorBox(`The invariant monitor stopped the run: ${full.summary.violation}`));
  };
  const poll = async () => {
    if (finishing || pollFailed || inFlight || seq !== navSeq) return;
    inFlight = true;
    try {
      const d = await api(`/api/runs/${encodeURIComponent(id)}/live?live=${offsets.live}&bus=${offsets.bus}&j1708=${offsets.j1708}`);
      if (seq !== navSeq) return;
      offsets = d.offsets;
      apply(d.truth, d.measured, false);
      if (d.events.length) { live.events.push(...d.events); renderEvents(); }
      for (const [g, n] of Object.entries(d.frame_counts)) live.counts[g] = (live.counts[g] || 0) + n;
      live.frames.push(...d.frames);
      live.frames = live.frames.slice(-200);
      for (const [p, n] of Object.entries(d.j1708_counts || {})) live.j1708Counts[p] = (live.j1708Counts[p] || 0) + n;
      if ((d.j1708_frames || []).length) { live.j1708Frames.push(...d.j1708_frames); live.j1708Frames = live.j1708Frames.slice(-200); }
      renderBus();
      if (d.state !== "running") await finish(d.state);
    } catch (e) {
      if (seq !== navSeq) return;
      pollFailed = true;
      stopTimers(seq);
      fill(errorSlot, errorBox(e));
    } finally {
      inFlight = false;
    }
  };

  const copyBtn = h("button", {
    type: "button", class: "small",
    onclick: async () => {
      try {
        await navigator.clipboard.writeText(s.scenario_text);
        copyBtn.textContent = "Copied";
        setTimeout(() => { copyBtn.textContent = "Copy TOML"; }, 1400);
      } catch {
        copyBtn.textContent = "Copy unavailable";
      }
    },
  }, "Copy TOML");

  fill(main,
    head(`Run ${id}`, [h("a", { href: "#/runs" }, "Runs"), ` / ${s.name || ""}`], s.description, headerExtra),
    identity, idFinal, downloads, errorSlot,
    h("div", { class: "series-key" },
      h("span", {}, h("i", { class: "k-truth" }), "Truth: the plant at the sensor's location"),
      h("span", {}, h("i", { class: "k-measured" }), "Measured: the controller's processed value"),
      h("span", {}, h("i", { class: "k-band" }), "Injected fault active"),
      h("span", { class: "muted" }, "Hover any chart to sync crosshair · click an event to pin"),
      pinSlot),
    grid,
    h("div", { class: "grid2", style: "margin-top:16px" },
      h("section", { class: "panel", "aria-labelledby": "ev-h" }, h("h3", { id: "ev-h" }, "Events"), h("div", { class: "events" }, evList)),
      h("section", { class: "panel", "aria-labelledby": "pg-h" }, h("h3", { id: "pg-h" }, "J1939 frames per group"),
        h("p", { class: "small muted", style: "margin-bottom:8px" }, "Click a group row to filter the J1939 traffic table below."),
        h("div", { class: "tablewrap", style: "max-height:420px;overflow-y:auto" }, h("table", {}, h("thead", {}, h("tr", {}, h("th", {}, "Group"), h("th", { class: "num" }, "Frames"))), counts)))),
    h("section", { "aria-labelledby": "fr-h" }, h("h2", { id: "fr-h" }, "J1939 traffic"),
      h("div", { class: "filter-row" }, busFilterInput, pauseBtn, busMatchCount),
      h("p", { class: "small muted" }, "Newest frames of the capture, decoded with the layouts in data/datalink/j1939-layouts.toml; hover a value for the page that prints its layout."),
      h("div", { class: "tablewrap frames" }, h("table", {}, h("thead", {}, h("tr", {}, ["Time (s)", "Identifier", "Group", "Data", "Decoded"].map((c) => h("th", {}, c)))), frames))),
    j1708Section,
    h("details", { style: "margin-top:24px" }, h("summary", {}, "Scenario file"),
      h("div", { class: "row", style: "margin:8px 0" }, copyBtn),
      h("pre", { class: "page-text" }, s.scenario_text)),
  );
  if (s.state === "running") {
    await poll();
    if (!finishing && !pollFailed && seq === navSeq) every(300, poll, seq);
  } else {
    await finish(s.state);
  }
}

// ---------- Faults and campaigns ----------

async function viewFaults(seq = navSeq) {
  setNav("faults");
  clearRailContext();
  closeTrace();
  main.dataset.variant = "";
  const [initialCat, camps] = await Promise.all([api("/api/catalogue"), api("/api/campaigns")]);
  if (seq !== navSeq) return;
  let cat = initialCat;
  const variantSel = h("select", { id: "campaign-variant", "aria-label": "Engine variant" },
    ...(cat.variants || [cat.variant]).map((v) => h("option", { value: v, selected: v === cat.variant }, v)));
  const formSlot = h("div");
  const catSlot = h("div");

  const renderFor = (c) => {
    cat = c;
    const layers = [...new Set(cat.faults.map((f) => f.layer))];
    const pointBoxes = cat.points.map((p) => h("label", { class: "inline" }, h("input", { type: "checkbox", name: "point", value: p.id, checked: true }), p.label));
    const all = (on) => (e) => { e.currentTarget.closest("fieldset").querySelectorAll('input[type="checkbox"]').forEach((x) => { x.checked = on; }); update(); };
    const faultBoxes = layers.map((l) => h("fieldset", { "data-layer": l }, h("legend", {}, `${l} (${cat.faults.filter((f) => f.layer === l).length})`),
      h("div", { class: "row" }, h("button", { type: "button", class: "link", onclick: all(true) }, "All"), h("button", { type: "button", class: "link", onclick: all(false) }, `No ${l} faults`)),
      h("div", { class: "chips" }, cat.faults.filter((f) => f.layer === l).map((f) => h("label", { class: "inline small" }, h("input", { type: "checkbox", name: "fault", value: f.id, checked: true }), f.id)))));
    const estimate = h("span", { class: "small muted", "aria-live": "polite" });
    const maxWorkers = Math.max(1, cat.max_workers || 1);
    const defaultWorkers = Math.min(maxWorkers, navigator.hardwareConcurrency || 4);
    const workers = h("input", { type: "number", min: "1", max: String(maxWorkers), step: "1", value: defaultWorkers, id: "workers" });
    const status = h("div");
    const form = h("form", { class: "stack" },
      h("fieldset", {}, h("legend", {}, "Operating points"), h("div", { class: "stack" }, pointBoxes)),
      ...faultBoxes,
      h("div", { class: "row" }, h("label", {}, "Parallel runs", workers), h("button", { class: "primary", type: "submit" }, "Run campaign"), estimate),
      status);
    const update = () => {
      const ps = form.querySelectorAll('input[name="point"]:checked').length;
      const fs = [...form.querySelectorAll('input[name="fault"]:checked')].map((x) => x.value);
      const ca = fs.some((f) => cat.faults.find((x) => x.id === f)?.level === "crank_angle");
      const combos = cat.combinations.filter((cb) => cb.faults.every((f) => fs.includes(f))).length;
      estimate.textContent = `${ps * (fs.length + combos + 1 + (ca ? 1 : 0))} runs of ${cat.duration_s} s simulated; unchanged runs are reused`;
    };
    form.addEventListener("change", update);
    form.addEventListener("submit", async (e) => {
      e.preventDefault();
      const points = [...form.querySelectorAll('input[name="point"]:checked')].map((x) => x.value);
      const faults = [...form.querySelectorAll('input[name="fault"]:checked')].map((x) => x.value);
      if (!points.length || !faults.length) { fill(status, errorBox("Choose at least one point and one fault.")); return; }
      const nWorkers = parseNumInput(workers.value);
      if (!Number.isInteger(nWorkers) || nWorkers < 1 || nWorkers > maxWorkers) {
        fill(status, errorBox(`Parallel runs must be an integer between 1 and ${maxWorkers}.`));
        return;
      }
      try {
        const r = await api("/api/campaigns", { body: { variant: cat.variant, points, faults, workers: nWorkers } });
        if (seq !== navSeq) return;
        location.hash = `#/campaign/${encodeURIComponent(r.id)}`;
      } catch (err) { fill(status, errorBox(err)); }
    });
    update();
    const fullCa = cat.faults.some((f) => f.level === "crank_angle");
    const fullRuns = cat.points.length * (cat.faults.length + cat.combinations.length + 1 + (fullCa ? 1 : 0));
    fill(formSlot,
      h("p", { class: "muted" }, `Each run holds its point for ${cat.duration_s} s, the fault on at ${cat.onset_s} s, signatures over ${cat.window_s[0]}–${cat.window_s[1]} s (${fullRuns} runs for the full ${cat.variant} catalogue; up to ${maxWorkers} parallel runs).`),
      form);
    fill(catSlot,
      h("h2", {}, `Catalogue (${cat.faults.length} faults)`),
      table([{ label: "Fault" }, { label: "Layer" }, { label: "Target and hook" }, { label: "Matrix magnitude", num: true }, { label: "Range", num: true }, { label: "Basis" }],
        layers.flatMap((l) => [h("tr", { class: "group-row" }, h("td", { colspan: "6" }, l)),
          ...cat.faults.filter((f) => f.layer === l).map((f) => h("tr", {},
            h("td", {}, h("b", {}, f.id), f.level === "crank_angle" ? h("div", { class: "hint" }, "crank-angle level") : null),
            h("td", {}, f.layer), h("td", {}, `${f.target} · ${f.hook}`),
            h("td", { class: "num" }, f.matrix === null ? "—" : num(f.matrix)),
            h("td", { class: "num" }, f.range ? `${num(f.range[0])} – ${num(f.range[1])}` : "—"),
            h("td", { class: "desc small" }, withCites(f.basis))))])));
  };
  let catReq = 0;
  variantSel.addEventListener("change", async () => {
    const req = ++catReq;
    try {
      const nextCat = await api(`/api/catalogue?variant=${encodeURIComponent(variantSel.value)}`);
      if (req !== catReq || seq !== navSeq) return;
      renderFor(nextCat);
    } catch (err) {
      if (req !== catReq || seq !== navSeq) return;
      fill(formSlot, errorBox(err));
    }
  });
  renderFor(cat);

  fill(main,
    head("Faults", null, "Telling a failing sensor from a failing engine: each catalogued fault is stepped on at its matrix magnitude and compared with a fault-free twin of the same seed. The isolability matrix shows which signals respond, at which operating point."),
    h("h2", {}, "Campaigns"),
    camps.length ? table([{ label: "Campaign" }, { label: "Variant" }, { label: "Points" }, { label: "Faults", num: true }, { label: "Runs", num: true }, { label: "State" }],
      camps.map((c) => h("tr", { class: "clickable", onclick: (e) => { if (isInteractiveClick(e)) return; location.hash = `#/campaign/${encodeURIComponent(c.id)}`; } },
        h("td", {}, h("a", { href: `#/campaign/${encodeURIComponent(c.id)}` }, c.id)), h("td", {}, c.variant || initialCat.variant), h("td", {}, c.points.join(", ")), h("td", { class: "num" }, c.faults.length),
        h("td", { class: "num" }, c.runs), h("td", {}, pill(c.progress.state, c.progress.state === "running" ? `${c.progress.done}/${c.progress.total}` : c.progress.state)))))
      : h("p", { class: "muted" }, "No campaigns yet."),
    h("h2", {}, "New campaign"),
    h("div", { class: "row" }, h("label", {}, "Engine variant", variantSel)),
    formSlot,
    catSlot,
  );
}

function cellClass(v, col) {
  if (v === "." || v === undefined) return "cell none";
  if (["DTC", "Bus rate", "Bus vs ECU", "Crank"].includes(col)) return "cell text";
  return v === "+" ? "cell up" : v === "-" ? "cell down" : "cell mixed";
}
function cellText(v) { return v === "-" ? "−" : v === undefined ? "." : v; }

async function viewCampaign(id, seq = navSeq) {
  setNav("faults");
  clearRailContext();
  closeTrace();
  main.dataset.variant = "";
  const body = h("div");
  const state = h("span");
  fill(main, head(`Campaign ${id}`, [h("a", { href: "#/faults" }, "Faults"), " / isolability matrix"], null, state), body);
  let cat = null;
  let shownMatrix = false;
  let done = false;
  let inFlight = false;
  const render = async (c) => {
    if (seq !== navSeq) return;
    const pr = c.progress;
    fill(state, pill(pr.state, pr.state === "running" ? `running ${pr.done}/${pr.total}` : pr.state));
    if (pr.state === "running") {
      fill(body, h("p", { class: "lede" }, `${pr.done} of ${pr.total} runs done`),
        h("div", { class: "progress", role: "progressbar", "aria-valuemin": "0", "aria-valuemax": String(pr.total), "aria-valuenow": String(pr.done) }, h("span", { style: `width:${(100 * pr.done) / Math.max(1, pr.total)}%` })));
      return;
    }
    done = true;
    stopTimers(seq);
    if (pr.state === "failed") { fill(body, errorBox(`The campaign failed: ${pr.error}`)); return; }
    if (shownMatrix) return;
    shownMatrix = true;
    if (!cat) {
      const vq = c.variant ? `?variant=${encodeURIComponent(c.variant)}` : "";
      cat = await api(`/api/catalogue${vq}`);
      if (seq !== navSeq) return;
    }
    renderMatrix(body, c.matrix, cat, id, seq);
  };
  const poll = async () => {
    if (done || inFlight || seq !== navSeq) return;
    inFlight = true;
    try {
      const data = await api(`/api/campaigns/${encodeURIComponent(id)}`);
      if (seq !== navSeq) return;
      await render(data);
    } catch (e) {
      if (seq !== navSeq) return;
      done = true;
      stopTimers(seq);
      fill(body, errorBox(e));
    } finally {
      inFlight = false;
    }
  };
  await poll();
  if (!done && seq === navSeq) every(1000, poll, seq);
}

function renderMatrix(body, m, cat, cid, seq = navSeq) {
  const sig = new Map(m.signatures.map((s) => [`${s.point}|${s.row}`, s]));
  const layerOf = Object.fromEntries(cat.faults.map((f) => [f.id, f.layer]));
  const pointLabel = Object.fromEntries(cat.points.map((p) => [p.id, p.label]));
  let point = m.points[0];
  const picked = [];
  const tabs = h("div", { class: "tabs", role: "tablist", "aria-label": "Operating point" });
  const grid = h("div");
  const pair = h("div", { class: "panel", "aria-live": "polite" });

  const renderPair = async () => {
    if (picked.length < 2) {
      fill(pair, h("h3", {}, "Tell two faults apart"), h("p", { class: "muted" }, picked.length ? `Picked ${picked[0]}; pick a second row.` : "Pick two rows of the matrix, for example a sensor fault and the engine fault it could be mistaken for."));
      return;
    }
    const [a, b] = picked;
    let r;
    try { r = await api(`/api/campaigns/${encodeURIComponent(cid)}/pair?a=${encodeURIComponent(a)}&b=${encodeURIComponent(b)}`); }
    catch (e) { if (seq === navSeq) fill(pair, errorBox(e)); return; }
    if (seq !== navSeq || picked[0] !== a || picked[1] !== b) return;
    const n = r.isolable_at.length;
    fill(pair, h("h3", {}, `${a} against ${b}`),
      n ? h("p", {}, pill("pass", `isolable at ${n} of ${r.points.length} point${r.points.length > 1 ? "s" : ""}`)) : h("p", {}, pill("fail", "not isolable at any point")),
      h("ul", { class: "pair-points" }, r.points.map((p) => h("li", { "data-point": p }, h("b", {}, pointLabel[p] || p), ": ",
        r.isolable_at.includes(p) ? `separated by ${r.separating[p].join(", ")}` : r.separating[p].length ? "differ only where a run stopped or neither fault is detected" : "same signature"))),
      h("button", { type: "button", class: "link", onclick: () => { picked.length = 0; draw(); } }, "Clear"));
  };
  const draw = () => {
    fill(tabs, ...m.points.map((p) => h("button", { role: "tab", "aria-selected": String(p === point), onclick: () => { point = p; draw(); } }, pointLabel[p] || p)));
    const rows = [];
    let lastLayer = null;
    for (const r of m.rows) {
      const layer = layerOf[r] || "combination";
      if (layer !== lastLayer) { rows.push(h("tr", { class: "group-row" }, h("td", { colspan: String(m.columns.length + 2) }, layer))); lastLayer = layer; }
      const s = sig.get(`${point}|${r}`);
      rows.push(h("tr", { class: `clickable${picked.includes(r) ? " selected" : ""}`, "data-row": r, onclick: () => {
        const i = picked.indexOf(r);
        if (i >= 0) picked.splice(i, 1); else { picked.push(r); if (picked.length > 2) picked.shift(); }
        draw();
      } },
        h("th", { scope: "row", style: "font-weight:500" }, r),
        s.stopped ? h("td", { class: "stopped", colspan: String(m.columns.length) }, "run stopped by the invariant monitor")
          : m.columns.map((c) => { const v = s.entries[c]; return h("td", { class: cellClass(v, c), title: s.detection_s[c] !== undefined ? `${c}: detected ${s.detection_s[c].toFixed(1)} s after onset` : c }, cellText(v)); }),
        h("td", { class: "small muted" }, s.residual.join(" ") || ".")));
    }
    fill(grid, h("div", { class: "tablewrap" }, h("table", { class: "matrix" },
      h("thead", {}, h("tr", {}, h("th", { scope: "col" }, "Fault"), m.columns.map((c) => h("th", { scope: "col", class: "col" }, c)), h("th", { scope: "col" }, "Truth residual"))),
      h("tbody", {}, rows))));
    renderPair();
  };
  const undetected = m.undetected;
  fill(body, 
    h("p", { class: "lede" }, `${m.rows.length} rows at ${m.points.length} point${m.points.length > 1 ? "s" : ""}. A cell is the sign of the faulted run's departure from its twin beyond noise: + higher, − lower, ~ intermittent, . no response; DTC, bus and crank columns name what changed. All values are simulated with the ${cat.variant} parameter set.`),
    h("div", { class: "row small" },
      undetected.length ? h("span", {}, h("b", {}, "Not detected at any point: "), undetected.join(", ")) : h("span", {}, "Every fault is detected at some point."),
      h("span", {}, h("b", {}, "Pairs no point isolates: "), String(m.not_isolable.length)),
      m.failed_runs.length ? h("span", { class: "ev-fault" }, `${m.failed_runs.length} runs stopped`) : null),
    h("div", { style: "margin-top:16px" }, tabs, grid),
    h("div", { style: "margin-top:16px" }, pair),
  );
  draw();
}

// ---------- Maintenance ----------

function intervalPlot(items) {
  // items: [{label, oem, opt, lo, hi, unit}] on a log axis in hours
  const W = 760, rowH = 26, L = 220, R = 70, T = 18;
  const H = T + items.length * rowH + 24;
  const ns = "http://www.w3.org/2000/svg";
  const s = (tag, a, txt) => { const e = document.createElementNS(ns, tag); for (const [k, v] of Object.entries(a)) e.setAttribute(k, v); if (txt !== undefined) e.textContent = txt; return e; };
  const svg = s("svg", { viewBox: `0 0 ${W} ${H}`, class: "ivplot", role: "img", "aria-label": "Intervals: manufacturer against optimum, with the plateau of near-optimal intervals" });
  const vals = items.flatMap((i) => [i.oem, i.opt, i.lo, i.hi]).filter((v) => Number.isFinite(v) && v > 0 && v < 1e8);
  if (!vals.length) return svg;
  const lo = 10 ** Math.floor(Math.log10(Math.min(...vals)));
  let hi = 10 ** Math.ceil(Math.log10(Math.max(...vals)));
  if (hi <= lo) hi = lo * 10;
  const X = (v) => L + ((Math.log10(v) - Math.log10(lo)) / (Math.log10(hi) - Math.log10(lo))) * (W - L - R);
  for (let d = lo; d <= hi; d *= 10) {
    svg.append(s("line", { x1: X(d), x2: X(d), y1: T - 6, y2: H - 20, stroke: "oklch(90% 0.01 225)" }));
    svg.append(s("text", { x: X(d), y: H - 6, "text-anchor": "middle" }, `${d >= 1000 ? `${d / 1000}k` : d} h`));
  }
  items.forEach((it, i) => {
    const y = T + i * rowH + rowH / 2;
    svg.append(s("text", { x: L - 10, y: y + 4, "text-anchor": "end", class: "lbl" }, it.label));
    if (Number.isFinite(it.lo) && Number.isFinite(it.hi) && it.lo > 0 && it.lo < 1e8 && it.lo <= hi) {
      const a = X(Math.max(it.lo, lo)), b = X(Math.min(it.hi, hi));
      if (b >= a) {
        svg.append(s("rect", { x: a, y: y - 5, width: Math.max(2, b - a), height: 10, rx: 3, fill: "oklch(88% 0.05 150)" }));
      }
    }
    if (Number.isFinite(it.oem) && it.oem > 0 && it.oem < 1e8) {
      svg.append(s("rect", { x: X(Math.min(Math.max(it.oem, lo), hi)) - 1.5, y: y - 9, width: 3, height: 18, fill: "oklch(25% 0.04 258)" }));
    }
    if (Number.isFinite(it.opt) && it.opt > 0 && it.opt < 1e8) {
      svg.append(s("circle", { cx: X(Math.min(Math.max(it.opt, lo), hi)), cy: y, r: 5, fill: "oklch(48% 0.12 150)", stroke: "white", "stroke-width": 1.5 }));
    }
    if (it.never) svg.append(s("text", { x: W - R + 8, y: y + 4 }, "never"));
  });
  return svg;
}

function hours(cell) {
  if (!cell || cell === "—" || cell === "never") return NaN;
  const m = /([0-9.]+)\s*h/.exec(cell);
  return m ? Number(m[1]) : NaN;
}

async function viewMaintenance(initialVariant, seq = navSeq) {
  setNav("maintenance");
  clearRailContext();
  closeTrace();
  main.dataset.variant = "";
  let variant = initialVariant || ENGINE1;
  const variantSlot = h("div", { class: "row", style: "margin-top:20px" });
  const content = h("div");
  fill(main,
    head("Maintenance", null, "Wear and fluid ageing calibrated to manufacturer service intervals and cross-checked against published oil-viscosity and fleet oil-consumption data. Overhaul and cost-optimal intervals are policy sensitivity comparisons under assumed cost ratios, not field-teardown B10/B50 life predictions."),
    variantSlot,
    content,
  );

  const loadVariant = async (vid) => {
    stopTimers(seq);
    variant = vid;
    const q = `?variant=${encodeURIComponent(vid)}`;
    const [oem, st] = await Promise.all([api(`/api/maintenance/oem${q}`), api(`/api/maintenance/optimise${q}`)]);
    if (variant !== vid || seq !== navSeq) return;
    if (!variantSlot.childNodes.length && oem.variants) {
      const sel = h("select", { id: "maint-variant", "aria-label": "Engine variant" },
        ...oem.variants.map((v) => h("option", { value: v.id, selected: v.id === vid }, `${v.label} (${v.id})`)));
      sel.addEventListener("change", () => {
        const nextHash = `#/maintenance/${encodeURIComponent(sel.value)}`;
        history.replaceState(null, "", nextHash);
        document.body.dataset.ready = nextHash;
        loadVariant(sel.value).catch((e) => { if (seq === navSeq) fill(content, errorBox(e)); });
      });
      fill(variantSlot, h("label", {}, "Engine variant", sel));
    }
    const optSlot = h("div");
    const srcLinks = (oem.sources || []).map((s, i) => [i ? ", " : "", h("a", { class: "nowrap", href: `#/source/${encodeURIComponent(s.source)}/${s.page}` }, s.label || `${s.source} p.${s.page}`)]);
    fill(content,
      h("h2", {}, "Oil interval against the manufacturer's"),
      h("p", { class: "muted" }, oem.oil_note || "", " Fit rows calibrated the acid input; held-out rows test it.",
        srcLinks.length ? [" Printed intervals: ", ...srcLinks, "."] : null),
      h("div", { class: "row small", style: "margin-bottom:8px" }, h("span", {}, pv("fact"), " printed (h)"), h("span", {}, simulated(), " recovered and time to limit (h), from ", h("code", {}, oem.command))),
      table(oem.columns.map((c) => ({ label: [/printed/.test(c) ? pv("fact") : /recovered|limit|optimum/.test(c) ? simulated() : null, " ", c], num: /\(h\)/.test(c) })),
        oem.rows.map((r) => {
          const rec = parseNumInput(r["recovered (h)"]);
          const pr = parseNumInput(r["printed (h)"]);
          return h("tr", {}, oem.columns.map((c) => h("td", { class: /\(h\)/.test(c) ? "num" : null },
            c === "role" ? (r[c] === "fit" ? "fit (calibration)" : r[c]) : r[c],
            c === "recovered (h)" && Number.isFinite(rec) && Number.isFinite(pr) && pr > 0 ? h("span", { class: "small muted" }, ` (${rec === pr ? "equal" : `${rec > pr ? "+" : ""}${Math.round((100 * (rec - pr)) / pr)} %`})`) : null)));
        })),
      h("h2", {}, "Fleet optimisation per item"),
      h("p", { class: "muted" }, "200 units per duty over 30 000 h each: the optimal interval or condition threshold for each item and policy, the plateau of intervals within the cost noise, and the cost change against the manufacturer's schedule."),
      optSlot,
    );
    let pollInFlight = false;
    const pollOpt = () => every(1500, async () => {
      if (pollInFlight || variant !== vid || seq !== navSeq) return;
      pollInFlight = true;
      try {
        const next = await api(`/api/maintenance/optimise${q}`);
        if (variant !== vid || seq !== navSeq) return;
        if (next.state !== "running") { stopTimers(seq); show(next); }
      } catch (e) {
        if (variant !== vid || seq !== navSeq) return;
        stopTimers(seq);
        fill(optSlot, errorBox(e));
      } finally {
        pollInFlight = false;
      }
    }, seq);
    const show = (cur) => {
      if (cur.state === "finished") {
        const res = cur.result;
        fill(optSlot,
          h("p", { class: "small" }, h("b", {}, "Assumptions: "), res.assumptions, " From ", h("code", {}, res.command), "."),
          ...res.duties.map((d) => {
            const items = d.rows.filter((r) => /\bh\b/.test(r.optimum || "") || r.optimum === "never" || /age/.test(r["item, policy"] || "")).map((r) => {
              const [a, b] = (r.plateau || "").split("–").map(Number);
              return { label: r["item, policy"], oem: hours(r.OEM), opt: r.optimum === "never" ? NaN : hours(r.optimum), lo: a, hi: b, never: r.optimum === "never" };
            });
            return h("section", { "aria-label": `Duty ${d.duty}` },
              h("h3", {}, `Duty ${d.duty.toUpperCase()}: manufacturer's schedule ${d.oem_cost} ± ${d.oem_cost_sd} cost units per hour`),
              h("div", { class: "series-key" }, h("span", {}, h("i", { style: "border:0;width:3px;height:14px;background:oklch(25% 0.04 258)" }), "manufacturer's interval"),
                h("span", {}, h("i", { style: "border:0;width:10px;height:10px;border-radius:50%;background:oklch(48% 0.12 150)" }), "optimum"),
                h("span", {}, h("i", { style: "border:0;height:10px;background:oklch(88% 0.05 150)" }), "plateau within the cost noise")),
              h("div", { class: "panel", style: "max-width:880px" }, intervalPlot(items)),
              h("div", { style: "margin-top:12px" }, table(d.columns.map((c) => ({ label: c, num: !/item/.test(c) })), d.rows.map((r) => h("tr", {}, d.columns.map((c) => {
                const v = String(r[c] ?? "");
                const isSaving = c.startsWith("change") && v.startsWith("-");
                const cls = [/item/.test(c) ? null : "num", isSaving ? "cost-saving" : null].filter(Boolean).join(" ") || null;
                let text = v.replace(/(\d+\.\d*?)0+(?=\D|$)/g, "$1").replace(/\.(?=\D|$)/g, "").replace(/\b1000000000\b/g, "never");
                if (c === "OEM" || c === "optimum" || c === "plateau") text = text.replace(/\s+1$/, "");
                return h("td", { class: cls }, text);
              }))))),
              d.notes.length ? h("p", { class: "small muted", style: "margin-top:8px" }, d.notes.join(" ")) : null);
          }));
      } else if (cur.state === "running") {
        fill(optSlot, h("div", { class: "panel" }, h("p", {}, pill("running", "optimising"), " Running ", h("code", {}, vid === ENGINE1 ? "esim-maint optimise" : `esim-maint optimise --variant ${vid}`), " across available CPU threads; takes roughly a minute.")));
      } else {
        fill(optSlot,
          cur.state === "failed" ? errorBox(`The optimisation failed: ${cur.error}`) : null,
          h("div", { class: "panel" }, h("p", {}, "No current result for this binary and wear data."),
            h("button", { class: "primary", onclick: async () => {
              try {
                const next = await api(`/api/maintenance/optimise${q}`, { body: {} });
                if (variant !== vid || seq !== navSeq) return;
                show(next);
                if (next.state === "running") pollOpt();
              } catch (e) {
                if (variant === vid && seq === navSeq) fill(optSlot, errorBox(e));
              }
            } }, "Run fleet optimisation")));
      }
    };
    show(st);
    if (st.state === "running") pollOpt();
  };

  await loadVariant(variant);
}

// ---------- Verification ----------

async function viewVerification(seq = navSeq) {
  setNav("verification");
  clearRailContext();
  closeTrace();
  main.dataset.variant = "";
  const data = await api("/api/verification");
  if (seq !== navSeq) return;
  const actionSlot = h("span");
  const liveSlot = h("div");

  const renderRun = (st) => {
    const btn = h("button", {
      type: "button", class: "button small", disabled: st.state === "running",
      onclick: async () => {
        try {
          const next = await api("/api/verification/run", { method: "POST" });
          if (seq !== navSeq) return;
          renderRun(next);
          if (next.state === "running") startPoll();
        } catch (err) {
          if (seq === navSeq) fill(liveSlot, errorBox(err));
        }
      },
    }, st.state === "running" ? "Running checks…" : st.state === "finished" ? "Re-run checks" : "Run checks");

    fill(actionSlot, btn);

    if (st.state === "idle" && !st.error && !(st.stages && st.stages.length)) {
      fill(liveSlot);
      return;
    }

    const badge = st.state === "running"
      ? h("span", {}, pill("running", "running"))
      : h("span", {},
        pill(st.state === "finished" ? "pass" : "fail",
          st.state === "finished" ? `${st.passed} passed in ${st.elapsed_s} s` : `${st.failed} failed, ${st.passed} passed (${st.elapsed_s} s)`));

    const stageRows = (st.stages || []).map((stg) => h("div", { class: "proof-stage" },
      h("div", { class: "row", style: "justify-content:space-between;align-items:center" },
        h("div", {}, pill(stg.ok ? "pass" : "fail", stg.ok ? "pass" : "fail"), " ", h("b", {}, stg.name)),
        h("span", { class: "small muted" }, h("code", {}, stg.command), ` · ${stg.elapsed_s} s`)),
      stg.items?.length ? h("ul", { class: "proof-items" }, stg.items.map((it) => h("li", {},
        pill(it.status === "passed" ? "pass" : "fail", it.status), h("span", {}, it.name)))) : null,
      stg.tail ? h("pre", { class: "page-text", style: "margin-top:8px;max-height:220px" }, stg.tail) : null));

    fill(liveSlot,
      h("section", { class: "live-proofs", "aria-labelledby": "live-proofs-h" },
        h("div", { class: "live-proofs-head" },
          h("div", { class: "row" }, h("h3", { id: "live-proofs-h" }, "Check run"), badge)),
        st.error ? h("div", { style: "padding:12px 16px" }, errorBox(st.error)) : null,
        ...stageRows));
  };

  let pollInFlight = false;
  const startPoll = () => {
    stopTimers(seq);
    every(800, async () => {
      if (pollInFlight || seq !== navSeq) return;
      pollInFlight = true;
      try {
        const next = await api("/api/verification/run");
        if (seq !== navSeq) return;
        renderRun(next);
        if (next.state !== "running") stopTimers(seq);
      } catch (err) {
        if (seq !== navSeq) return;
        stopTimers(seq);
        fill(liveSlot, errorBox(err));
      } finally {
        pollInFlight = false;
      }
    }, seq);
  };

  fill(main,
    head("Verification", null,
      "Deterministic replay, property and mutation suites, single-DTC TLC graph replay, Python Z3 specification checks, and runtime invariants enforced by scripts/check.",
      actionSlot),
    liveSlot,
    table(
      [{ label: "#" }, { label: "Layer" }, { label: "Checks and proofs" }, { label: "Artifacts" }],
      data.layers.map((l) => h("tr", { class: "layer-row" },
        h("td", { class: "layer-idx" }, String(l.number)),
        h("td", { class: "layer-name" }, l.name, h("div", { class: "small muted", style: "font-weight:400;white-space:normal;margin-top:2px" }, l.tagline)),
        h("td", {}, h("ul", {}, l.metrics.map((m) => h("li", {}, m)))),
        h("td", {}, h("div", { class: "layer-files" }, l.artifacts.map((a) => h("code", {}, a)))))),
      { class: "layer-ledger" }),
    h("h2", {}, "Selected defects caught by verification"),
    h("div", { class: "findings-list" }, data.case_studies.map((cs) => h("article", { class: "finding-item case-study" },
      h("h3", {}, cs.title),
      h("p", {}, cs.summary),
      h("div", { class: "finding-foot" }, h("code", {}, cs.file), h("span", {}, cs.layer))))),
    data.tla_spec ? h("details", { style: "margin-top:24px" },
      h("summary", {}, "TLA+ formal specification (docs/formal/EcuFaultMachine.tla)"),
      h("pre", { class: "page-text", style: "margin-top:8px" }, data.tla_spec)) : null,
  );
  renderRun(data.run);
  if (data.run?.state === "running") startPoll();
}

// ---------- Parameters by source class ----------

async function viewProvenance(cls, query, seq = navSeq) {
  setNav("parameters");
  closeTrace();
  main.dataset.variant = "";
  const scopedVariant = query?.get("variant") || "";
  const url = scopedVariant
    ? `/api/provenance/${encodeURIComponent(cls)}?variant=${encodeURIComponent(scopedVariant)}`
    : `/api/provenance/${encodeURIComponent(cls)}`;
  const data = await api(url);
  if (seq !== navSeq) return;
  const meta = data.meta;

  setRailProvenance({
    title: scopedVariant ? "Variant sources" : "Parameter sources",
    counts: scopedVariant ? (data.variant_counts || data.all_counts) : data.all_counts,
    highlightKey: cls,
    hint: scopedVariant
      ? `Counts scoped to ${scopedVariant}.`
      : "Select a source class to filter across engines.",
    onClick: (nextCls) => {
      const q = scopedVariant ? `?variant=${encodeURIComponent(scopedVariant)}` : "";
      location.hash = `#/provenance/${encodeURIComponent(nextCls)}${q}`;
    },
  });

  let activeGroup = "";
  let searchQ = "";
  let tab = "params"; // "params" | "assumptions"
  const hasAssumptions = data.assumptions.length > 0;
  const contentSlot = h("div");
  const matchCount = h("span", { class: "small muted", "aria-live": "polite" });

  const renderContent = () => {
    const q = searchQ.toLowerCase();
    if (tab === "assumptions" && hasAssumptions) {
      const list = data.assumptions.filter((a) => {
        if (!q) return true;
        return `${a.id} ${a.variant} ${a.name} ${a.statement} ${a.basis} ${(a.searched || []).join(" ")} ${(a.params || []).join(" ")}`
          .toLowerCase()
          .includes(q);
      });
      matchCount.textContent = `${list.length} unique assumption${list.length === 1 ? "" : "s"}`;
      const tbl = table(
        [{ label: "Assumption" }, { label: "Statement" }, { label: "Value & range" }, { label: "Basis & search log" }, { label: "Uses", num: true }],
        list.map((a) => {
          const firstParam = a.params?.[0] || "";
          const [fg, fn] = firstParam.split(".");
          const hasVal = a.value !== null && a.value !== undefined;
          const hasRange = Boolean(a.range);
          return h("tr", {
            class: fg && fn ? "clickable" : null,
            onclick: fg && fn ? (e) => { if (isInteractiveClick(e)) return; openTrace(a.variant, fg, fn, "close", seq); } : null,
          },
          h("td", { class: "nowrap" },
            h("div", { class: "mono" }, h("b", {}, a.id), a.name ? h("span", { class: "small muted" }, ` · ${a.name}`) : null),
            h("div", { class: "small", style: "margin-top:2px" }, h("a", { href: `#/variant/${encodeURIComponent(a.variant)}` }, a.variant))),
          h("td", { class: "stmt-cell" }, a.statement || "—"),
          h("td", { class: "val-cell" },
            hasVal ? h("div", {}, `${num(a.value)} ${a.unit || ""}`.trim()) : null,
            hasRange ? h("div", { class: "muted" }, `[${num(a.range[0])} – ${num(a.range[1])}]`) : null,
            !hasVal && !hasRange ? h("span", { class: "muted" }, "—") : null),
          h("td", { class: "basis-cell" },
            a.basis ? h("div", { class: "basis-how" }, withCites(a.basis)) : null,
            a.searched?.length ? h("details", { style: "margin-top:4px" },
              h("summary", { class: "small muted" }, `Where we searched (${a.searched.length})`),
              h("ul", { class: "searched-list" }, a.searched.map((s) => h("li", {}, s)))) : null),
          h("td", { class: "num" }, String(a.param_count)));
        }),
        { class: "params" });
      tbl.classList.add("prov-tablewrap");
      fill(contentSlot, tbl);
      return;
    }

    const filtered = data.items.filter((it) => {
      if (activeGroup && it.group !== activeGroup) return false;
      if (!q) return true;
      return `${it.variant} ${it.group}.${it.name} ${it.how || ""} ${it.why || ""} ${(it.assumptions || []).join(" ")} ${(it.sources || []).map((s) => `${s.key} ${s.source}`).join(" ")}`
        .toLowerCase()
        .includes(q);
    });
    matchCount.textContent = `${filtered.length} of ${data.total} shown`;
    const ptbl = table(
      [{ label: "Variant" }, { label: "Parameter" }, { label: "Value (SI)", num: true }, { label: "Unit" }, { label: "Source / basis" }],
      filtered.map((it) => h("tr", {
        class: "clickable",
        "data-param": `${it.variant}:${it.group}.${it.name}`,
        onclick: (e) => { if (isInteractiveClick(e)) return; openTrace(it.variant, it.group, it.name, "close", seq); },
      },
      h("td", { class: "nowrap small" }, h("a", { href: `#/variant/${encodeURIComponent(it.variant)}` }, it.variant)),
      h("td", { class: "mono nowrap" }, h("span", { class: "muted" }, `${it.group}.`), h("b", {}, it.name)),
      h("td", { class: "num" }, num(it.value)),
      h("td", { class: "nowrap" }, it.unit || "—"),
      basisCell(it))),
      { class: "params" });
    ptbl.classList.add("prov-tablewrap");
    fill(contentSlot, ptbl);
  };

  const groupSel = h("select", {
    "aria-label": "Filter by subsystem group",
    onchange: (e) => { activeGroup = e.target.value; renderContent(); },
  },
  h("option", { value: "" }, `All subsystems (${data.by_group.length})`),
  ...data.by_group.map((g) => h("option", { value: g.group }, `${g.group} (${g.count})`)));

  const searchInput = h("input", {
    type: "search",
    placeholder: "Search parameter, formula, quote, or basis",
    "aria-label": "Search parameters by name, formula, quote, or basis",
    oninput: (e) => { searchQ = e.target.value.trim(); renderContent(); },
  });

  const viewTabs = hasAssumptions ? h("div", { class: "tabs", role: "tablist", "aria-label": "Parameter view", style: "margin-top:16px" },
    h("button", {
      type: "button", role: "tab", "aria-selected": "true",
      onclick: (e) => {
        tab = "params";
        e.currentTarget.parentElement.querySelectorAll("button").forEach((b) => b.setAttribute("aria-selected", String(b === e.currentTarget)));
        groupSel.disabled = false;
        renderContent();
      },
    }, `Parameters (${data.total})`),
    h("button", {
      type: "button", role: "tab", "aria-selected": "false",
      onclick: (e) => {
        tab = "assumptions";
        e.currentTarget.parentElement.querySelectorAll("button").forEach((b) => b.setAttribute("aria-selected", String(b === e.currentTarget)));
        groupSel.disabled = true;
        renderContent();
      },
    }, `Assumptions (${data.assumptions.length})`)) : null;

  const variantTabs = h("div", { class: "tabs", role: "tablist", "aria-label": "Scope by engine variant", style: "margin-top:20px" },
    h("button", {
      type: "button", role: "tab", "aria-selected": String(!scopedVariant),
      onclick: () => { location.hash = `#/provenance/${encodeURIComponent(cls)}`; },
    }, `All variants (${data.all_counts[cls] || 0})`),
    ...data.by_variant.map((bv) => h("button", {
      type: "button", role: "tab", "aria-selected": String(scopedVariant === bv.variant),
      onclick: () => { location.hash = `#/provenance/${encodeURIComponent(cls)}?variant=${encodeURIComponent(bv.variant)}`; },
    }, `${bv.variant} (${bv.count})`)));

  const crumbs = scopedVariant
    ? [h("a", { href: "#/provenance/fact" }, "Parameters"), " / ", h("a", { href: `#/variant/${encodeURIComponent(scopedVariant)}` }, scopedVariant), ` / ${meta.label}`]
    : ["Parameters", ` / ${meta.label}`];

  fill(main,
    head(
      h("span", { style: "display:inline-flex;align-items:center;gap:10px" }, pv(cls), `${meta.label} parameters`),
      crumbs,
      meta.summary || null,
      scopedVariant
        ? h("a", { class: "button small", href: `#/variant/${encodeURIComponent(scopedVariant)}` }, "Back to variant")
        : h("a", { class: "button small", href: "#/engines" }, "All engines")),
    variantTabs,
    viewTabs,
    h("div", { class: "filter-row" }, groupSel, searchInput, matchCount),
    contentSlot,
  );
  renderContent();
}

// ---------- Router ----------

window.addEventListener("keydown", (e) => {
  if (e.key === "Escape" && !trace.hidden) {
    if (traceCloseHref === "close") closeTrace();
    else if (traceCloseHref) location.hash = traceCloseHref;
    else if (main.dataset.variant) location.hash = `#/variant/${encodeURIComponent(main.dataset.variant)}`;
  }
});

async function route() {
  const seq = ++navSeq;
  stopTimers(seq);
  destroyCharts();
  const [rawPath, rawQuery = ""] = location.hash.replace(/^#\/?/, "").split("?");
  let parts;
  try {
    parts = rawPath.split("/").map(decodeURIComponent);
  } catch {
    parts = rawPath.split("/");
  }
  const query = new URLSearchParams(rawQuery);
  try {
    if (!parts[0]) await viewOverview(seq);
    else if (parts[0] === "engines") await viewEngines(seq);
    else if (parts[0] === "variant") await viewVariant(parts[1], parts[2] === "param" ? parts[3] : null, parts[2] === "param" ? parts[4] : null, seq);
    else if (parts[0] === "provenance" && parts[1]) await viewProvenance(parts[1], query, seq);
    else if (parts[0] === "source") await viewSource(parts[1], Number(parts[2] || 1), seq);
    else if (parts[0] === "run") await viewRunSetup(parts[1] || null, query, seq);
    else if (parts[0] === "runs" && parts[1]) await viewRun(parts[1], seq);
    else if (parts[0] === "runs") await viewRuns(seq);
    else if (parts[0] === "faults") await viewFaults(seq);
    else if (parts[0] === "campaign") await viewCampaign(parts[1], seq);
    else if (parts[0] === "maintenance") await viewMaintenance(parts[1] || null, seq);
    else if (parts[0] === "verification") await viewVerification(seq);
    else {
      clearRailContext();
      closeTrace();
      fill(main, head("Not found", null, "No screen has this address."), h("a", { href: "#/" }, "Overview"));
    }
    if (seq !== navSeq) return;
    if (parts[0] !== "variant") main.dataset.variant = "";
  } catch (e) {
    if (seq !== navSeq) return;
    stopTimers(seq);
    destroyCharts();
    clearRailContext();
    closeTrace();
    main.dataset.variant = "";
    fill(main, head("Something went wrong", null, null), errorBox(e));
  }
  if (seq === navSeq) document.body.dataset.ready = location.hash;
}

window.addEventListener("hashchange", route);
route();
