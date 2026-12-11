// plot.js — graficador minimo en canvas (sin dependencias, funciona sin internet).
// const p = new Plot(canvas); p.set({series: [{name, x: [...], y: [...], color, axis: 'L'|'R', dash, dots}],
//   xlabel, ylabel, ylabelR}); p.draw();
"use strict";

class Plot {
  constructor(canvas) {
    this.c = canvas;
    this.cfg = { series: [] };
    new ResizeObserver(() => this.draw()).observe(canvas);
  }

  set(cfg) {
    this.cfg = cfg;
    this.draw();
  }

  static range(vals, pad = 0.06) {
    let lo = Infinity, hi = -Infinity;
    for (const v of vals) {
      if (Number.isFinite(v)) { if (v < lo) lo = v; if (v > hi) hi = v; }
    }
    if (!Number.isFinite(lo)) return [0, 1];
    if (hi - lo < 1e-9) { lo -= 1; hi += 1; }
    const d = (hi - lo) * pad;
    return [lo - d, hi + d];
  }

  static ticks(lo, hi, n = 5) {
    const raw = (hi - lo) / n;
    const mag = Math.pow(10, Math.floor(Math.log10(raw)));
    const step = [1, 2, 2.5, 5, 10].map(k => k * mag).find(s => s >= raw) || raw;
    const out = [];
    for (let v = Math.ceil(lo / step) * step; v <= hi + 1e-9; v += step) out.push(+v.toFixed(10));
    return out;
  }

  draw() {
    const c = this.c, dpr = window.devicePixelRatio || 1;
    const W = c.clientWidth, H = c.clientHeight;
    if (!W || !H) return;
    c.width = W * dpr; c.height = H * dpr;
    const g = c.getContext("2d");
    g.setTransform(dpr, 0, 0, dpr, 0, 0);
    g.clearRect(0, 0, W, H);
    const S = this.cfg.series || [];
    const hasR = S.some(s => s.axis === "R");
    const m = { l: 52, r: hasR ? 48 : 14, t: 22, b: 30 };
    const pw = W - m.l - m.r, ph = H - m.t - m.b;
    if (pw < 20 || ph < 20) return;

    const xs = [], yl = [], yr = [];
    for (const s of S) {
      for (const v of s.x) xs.push(v);
      for (const v of s.y) (s.axis === "R" ? yr : yl).push(v);
    }
    const [x0, x1] = this.cfg.xrange || Plot.range(xs, 0);
    const [l0, l1] = this.cfg.yrange || Plot.range(yl);
    const [r0, r1] = Plot.range(yr.length ? yr : [-1, 1]);
    const X = v => m.l + (v - x0) / (x1 - x0 || 1) * pw;
    const YL = v => m.t + ph - (v - l0) / (l1 - l0) * ph;
    const YR = v => m.t + ph - (v - r0) / (r1 - r0) * ph;

    g.font = "11px ui-monospace, SFMono-Regular, Menlo, Consolas, monospace";
    g.strokeStyle = "rgba(255,255,255,0.08)";
    g.fillStyle = "#8c99ad";
    g.lineWidth = 1;
    g.textAlign = "center";
    for (const t of Plot.ticks(x0, x1, 6)) {
      const x = X(t);
      g.beginPath(); g.moveTo(x, m.t); g.lineTo(x, m.t + ph); g.stroke();
      g.fillText(+t.toPrecision(4), x, H - 12);
    }
    g.textAlign = "right";
    for (const t of Plot.ticks(l0, l1, 5)) {
      const y = YL(t);
      g.beginPath(); g.moveTo(m.l, y); g.lineTo(m.l + pw, y); g.stroke();
      g.fillText(+t.toPrecision(4), m.l - 6, y + 4);
    }
    if (hasR) {
      g.textAlign = "left";
      for (const t of Plot.ticks(r0, r1, 5)) g.fillText(+t.toPrecision(3), m.l + pw + 6, YR(t) + 4);
    }
    g.strokeStyle = "rgba(255,255,255,0.18)";
    g.strokeRect(m.l, m.t, pw, ph);
    g.textAlign = "left";
    if (this.cfg.ylabel) g.fillText(this.cfg.ylabel, m.l, 13);
    if (this.cfg.ylabelR && hasR) { g.textAlign = "right"; g.fillText(this.cfg.ylabelR, W - 4, 13); }
    if (this.cfg.xlabel) { g.textAlign = "right"; g.fillText(this.cfg.xlabel, m.l + pw, H - 1); }

    g.save();
    g.beginPath(); g.rect(m.l, m.t, pw, ph); g.clip();
    for (const s of S) {
      const Y = s.axis === "R" ? YR : YL;
      g.strokeStyle = g.fillStyle = s.color || "#4cc3ff";
      g.lineWidth = s.width || 1.6;
      g.setLineDash(s.dash || []);
      if (s.dots) {
        for (let i = 0; i < s.x.length; i++) { g.beginPath(); g.arc(X(s.x[i]), Y(s.y[i]), 3.5, 0, 7); g.fill(); }
      } else {
        g.beginPath();
        let pen = false;
        for (let i = 0; i < s.x.length; i++) {
          const y = s.y[i];
          if (!Number.isFinite(y)) { pen = false; continue; }
          if (pen) g.lineTo(X(s.x[i]), Y(y)); else { g.moveTo(X(s.x[i]), Y(y)); pen = true; }
        }
        g.stroke();
      }
      if (s.marks) {
        g.setLineDash([2, 3]); g.lineWidth = 1;
        for (const mx of s.marks) { g.beginPath(); g.moveTo(X(mx), m.t); g.lineTo(X(mx), m.t + ph); g.stroke(); }
      }
    }
    g.restore();
    g.setLineDash([]);

    // Leyenda
    let lx = m.l + 8;
    g.textAlign = "left";
    for (const s of S) {
      if (!s.name) continue;
      g.fillStyle = s.color || "#4cc3ff";
      g.fillRect(lx, m.t + 7, 12, 3);
      g.fillStyle = "#cfd8e6";
      g.fillText(s.name, lx + 16, m.t + 12);
      lx += 22 + g.measureText(s.name).width;
    }
  }
}
