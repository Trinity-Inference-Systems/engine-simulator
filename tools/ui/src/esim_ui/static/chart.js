// Time-series chart on a canvas: the plant's truth against the controller's measured value,
// fault intervals as bands, synced crosshair readout, and pinned event timestamp marker.

const css = (name) => getComputedStyle(document.documentElement).getPropertyValue(name).trim();

function niceStep(span, target) {
  const raw = span / Math.max(1, target);
  const mag = 10 ** Math.floor(Math.log10(raw));
  const n = raw / mag;
  return (n < 1.5 ? 1 : n < 3 ? 2 : n < 7 ? 5 : 10) * mag;
}

function fmt(v, step) {
  if (v === null || v === undefined || !Number.isFinite(v)) return "—";
  const d = step >= 1 ? 0 : Math.min(4, Math.ceil(-Math.log10(step)));
  return v.toFixed(d);
}

export class TimeChart {
  // series: [{key, label, color, width, dash, step}], onHover?: (t | null) => void
  constructor(figure, { series, xMax, onHover }) {
    this.figure = figure;
    this.canvas = figure.querySelector("canvas");
    this.readout = figure.querySelector(".readout");
    this.series = series;
    this.data = Object.fromEntries(series.map((s) => [s.key, { t: [], v: [] }]));
    this.bands = [];
    this.xMax = xMax || 1;
    this.hover = null;
    this.pin = null;
    this.onHover = onHover || null;
    this.pending = false;
    this.rafId = null;
    this.destroyed = false;
    this.canvas.addEventListener("mousemove", (e) => this.onMove(e));
    this.canvas.addEventListener("mouseleave", () => {
      if (this.onHover) this.onHover(null);
      else this.setHover(null);
    });
    this.resize = new ResizeObserver(() => this.request());
    this.resize.observe(this.canvas);
  }

  destroy() {
    this.destroyed = true;
    if (this.rafId !== null) {
      cancelAnimationFrame(this.rafId);
      this.rafId = null;
    }
    this.resize.disconnect();
  }

  set(key, t, v) { this.data[key] = { t: t.slice(), v: v.slice() }; this.request(); }

  append(key, t, v) {
    const d = this.data[key];
    for (let i = 0; i < t.length; i++) { d.t.push(t[i]); d.v.push(v[i]); }
    this.request();
  }

  setBands(bands) { this.bands = bands; this.request(); }

  setHover(t) {
    if (this.hover === t) return;
    this.hover = t;
    this.request();
  }

  setPin(t) {
    this.pin = t;
    this.request();
  }

  request() {
    if (this.pending || this.destroyed) return;
    this.pending = true;
    this.rafId = requestAnimationFrame(() => {
      this.rafId = null;
      this.pending = false;
      if (!this.destroyed) this.draw();
    });
  }

  range() {
    let lo = Infinity, hi = -Infinity;
    for (const s of this.series) {
      for (const v of this.data[s.key].v) {
        if (v === null || !Number.isFinite(v)) continue;
        if (v < lo) lo = v;
        if (v > hi) hi = v;
      }
    }
    if (!Number.isFinite(lo)) return [0, 1];
    if (hi - lo < 1e-9 * Math.max(1, Math.abs(hi))) { const p = Math.max(1, Math.abs(hi) * 0.05); return [lo - p, hi + p]; }
    const pad = (hi - lo) * 0.08;
    return [lo - pad, hi + pad];
  }

  geometry() {
    const r = this.canvas.getBoundingClientRect();
    return { w: r.width, h: r.height, l: 52, r: 22, t: 8, b: 22 };
  }

  draw() {
    if (this.destroyed) return;
    const g = this.geometry();
    if (g.w <= g.l + g.r || g.h <= g.t + g.b) return;
    const dpr = window.devicePixelRatio || 1;
    this.canvas.width = Math.round(g.w * dpr);
    this.canvas.height = Math.round(g.h * dpr);
    const c = this.canvas.getContext("2d");
    c.setTransform(dpr, 0, 0, dpr, 0, 0);
    c.clearRect(0, 0, g.w, g.h);
    const [y0, y1] = this.range();
    this.y = [y0, y1];
    const pw = g.w - g.l - g.r, ph = g.h - g.t - g.b;
    const X = (t) => g.l + (t / this.xMax) * pw;
    const Y = (v) => g.t + (1 - (v - y0) / (y1 - y0)) * ph;
    this.X = X;
    // Bands
    c.fillStyle = css("--band");
    for (const b of this.bands) {
      const a = X(Math.max(0, b.t0)), e = X(Math.min(this.xMax, b.t1 ?? this.xMax));
      if (e > a) c.fillRect(a, g.t, e - a, ph);
    }
    // Grid
    c.strokeStyle = css("--rule-soft");
    c.fillStyle = css("--ink-2");
    c.lineWidth = 1;
    c.font = `11px ${css("--sans")}`;
    const ys = niceStep(y1 - y0, 4);
    this.ystep = ys;
    c.textAlign = "right"; c.textBaseline = "middle";
    for (let v = Math.ceil(y0 / ys) * ys; v <= y1; v += ys) {
      const y = Math.round(Y(v)) + 0.5;
      c.beginPath(); c.moveTo(g.l, y); c.lineTo(g.w - g.r, y); c.stroke();
      c.fillText(fmt(v, ys), g.l - 6, y);
    }
    const xs = niceStep(this.xMax, 8);
    c.textAlign = "center"; c.textBaseline = "top";
    for (let t = 0; t <= this.xMax + 1e-9; t += xs) {
      const x = Math.round(X(t)) + 0.5;
      c.beginPath(); c.moveTo(x, g.t); c.lineTo(x, g.t + ph); c.stroke();
      c.fillText(`${fmt(t, xs)} s`, x, g.t + ph + 5);
    }
    c.strokeStyle = css("--rule");
    c.strokeRect(g.l + 0.5, g.t + 0.5, pw, ph);
    // Series
    c.save();
    c.beginPath(); c.rect(g.l, g.t, pw, ph); c.clip();
    for (const s of this.series) {
      const d = this.data[s.key];
      c.strokeStyle = s.color.startsWith("--") ? css(s.color) : s.color;
      c.lineWidth = s.width || 1.5;
      c.setLineDash(s.dash || []);
      c.lineJoin = "round";
      c.beginPath();
      let pen = false, py = 0;
      for (let i = 0; i < d.t.length; i++) {
        const v = d.v[i];
        if (v === null || !Number.isFinite(v)) { pen = false; continue; }
        const x = X(d.t[i]), y = Y(v);
        if (!pen) { c.moveTo(x, y); pen = true; }
        else if (s.step) { c.lineTo(x, py); c.lineTo(x, y); }
        else c.lineTo(x, y);
        py = y;
      }
      c.stroke();
    }
    c.restore();
    // Pinned event marker
    if (this.pin !== null && this.pin >= 0 && this.pin <= this.xMax) {
      const x = X(this.pin);
      c.strokeStyle = css("--fact");
      c.lineWidth = 1.5;
      c.setLineDash([]);
      c.beginPath(); c.moveTo(x, g.t); c.lineTo(x, g.t + ph); c.stroke();
      // Small diamond anchor at top
      c.fillStyle = css("--fact");
      c.beginPath();
      c.moveTo(x, g.t - 1); c.lineTo(x + 4, g.t + 3); c.lineTo(x, g.t + 7); c.lineTo(x - 4, g.t + 3);
      c.closePath(); c.fill();
    }
    // Synced hover crosshair
    if (this.hover !== null) {
      const x = X(this.hover);
      c.strokeStyle = css("--ink-3"); c.lineWidth = 1; c.setLineDash([3, 3]);
      c.beginPath(); c.moveTo(x, g.t); c.lineTo(x, g.t + ph); c.stroke();
      c.setLineDash([]);
    }
    this.updateReadout();
  }

  valueAt(key, t) {
    const d = this.data[key];
    if (!d || !d.t.length) return null;
    let lo = 0, hi = d.t.length - 1;
    while (lo < hi) { const m = (lo + hi) >> 1; if (d.t[m] < t) lo = m + 1; else hi = m; }
    const isStep = Boolean(this.series.find((s) => s.key === key)?.step);
    if (isStep) {
      return d.t[lo] > t && lo > 0 ? d.v[lo - 1] : d.v[lo];
    }
    if (lo > 0 && Math.abs(t - d.t[lo - 1]) < Math.abs(d.t[lo] - t)) {
      return d.v[lo - 1];
    }
    return d.v[lo];
  }

  updateReadout() {
    if (!this.readout) return;
    const t = this.hover ?? this.pin ?? this.lastT();
    if (t === null) { this.readout.textContent = ""; return; }
    const step = (this.ystep || 1) / 100;
    const parts = this.series.map((s) => `${s.short || s.label} ${fmt(this.valueAt(s.key, t), step)}`);
    this.readout.textContent = `t ${t.toFixed(1)} s · ${parts.join(" · ")}`;
  }

  lastT() {
    let t = null;
    for (const s of this.series) { const d = this.data[s.key].t; if (d.length) t = Math.max(t ?? -Infinity, d[d.length - 1]); }
    return t;
  }

  onMove(e) {
    if (!this.X || this.destroyed) return;
    const g = this.geometry();
    const pw = g.w - g.l - g.r;
    if (pw <= 0) return;
    const r = this.canvas.getBoundingClientRect();
    const x = e.clientX - r.left;
    const t = ((x - g.l) / pw) * this.xMax;
    const next = t < 0 || t > this.xMax ? null : t;
    if (this.onHover) this.onHover(next);
    else this.setHover(next);
  }
}
