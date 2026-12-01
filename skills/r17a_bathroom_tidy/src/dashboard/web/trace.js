/**
 * 关节轨迹图：把最近 N 秒的关节角画成折线。
 * 三个代表性关节（J1 底座 / J4 肘 / J7 腕），其余只存不画，保持图面干净。
 */
const COLORS = {
  0: '#0071e3',   // J1
  3: '#c8870a',   // J4
  6: '#8e6fd8',   // J7
};

export class JointTrace {
  constructor(canvas, { windowS = 30, joints = [0, 3, 6] } = {}) {
    this.canvas = canvas;
    this.ctx = canvas.getContext('2d');
    this.windowS = windowS;
    this.pick = joints;
    // 每帧存 {t, q[]}
    this.samples = [];
    this.maxSamples = 900;
    this._resize();
    addEventListener('resize', () => this._resize());
  }

  _resize() {
    const dpr = Math.min(devicePixelRatio || 1, 2);
    const w = this.canvas.clientWidth;
    const h = this.canvas.clientHeight;
    if (!w || !h) return;
    this.canvas.width = Math.round(w * dpr);
    this.canvas.height = Math.round(h * dpr);
    this.w = w; this.h = h; this.dpr = dpr;
    this.draw();
  }

  /** 追加一帧（秒级时间戳 + 7 个关节角）。 */
  push(t, q) {
    if (!q || !q.length) return;
    this.samples.push({ t, q: q.slice() });
    if (this.samples.length > this.maxSamples) this.samples.shift();
  }

  draw() {
    const { ctx, w, h, dpr } = this;
    if (!w || !h) return;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, w, h);

    const now = this.samples.length ? this.samples[this.samples.length - 1].t : 0;
    const t0 = now - this.windowS;
    const pts = this.samples.filter((s) => s.t >= t0);

    // 背景网格
    ctx.strokeStyle = 'rgba(128,128,140,.18)';
    ctx.lineWidth = 1;
    for (let i = 0; i <= 4; i++) {
      const y = (h * i) / 4;
      ctx.beginPath(); ctx.moveTo(0, y + .5); ctx.lineTo(w, y + .5); ctx.stroke();
    }

    if (pts.length < 2) {
      ctx.fillStyle = 'rgba(128,128,140,.85)';
      ctx.font = '12px -apple-system, system-ui, sans-serif';
      ctx.textAlign = 'center';
      ctx.fillText('采集中…', w / 2, h / 2);
      return;
    }

    // y 轴范围：所有被画关节的整体范围，留 10% 余量
    let lo = Infinity, hi = -Infinity;
    for (const s of pts) {
      for (const j of this.pick) {
        const v = s.q[j];
        if (v == null) continue;
        if (v < lo) lo = v;
        if (v > hi) hi = v;
      }
    }
    if (!isFinite(lo)) return;
    if (hi - lo < 0.05) { const c = (hi + lo) / 2; lo = c - 0.025; hi = c + 0.025; }
    const pad = (hi - lo) * 0.12;
    lo -= pad; hi += pad;

    const X = (t) => ((t - t0) / this.windowS) * w;
    const Y = (v) => h - ((v - lo) / (hi - lo)) * h;

    for (const j of this.pick) {
      ctx.beginPath();
      ctx.strokeStyle = COLORS[j] || '#888';
      ctx.lineWidth = 2;
      ctx.lineJoin = 'round';
      let started = false;
      for (const s of pts) {
        const v = s.q[j];
        if (v == null) continue;
        const x = X(s.t), y = Y(v);
        if (!started) { ctx.moveTo(x, y); started = true; }
        else ctx.lineTo(x, y);
      }
      ctx.stroke();
    }

    // 时间轴标注
    ctx.fillStyle = 'rgba(128,128,140,.9)';
    ctx.font = '11px -apple-system, system-ui, sans-serif';
    ctx.textAlign = 'left';
    ctx.fillText(`-${this.windowS}s`, 6, h - 6);
    ctx.textAlign = 'right';
    ctx.fillText('now', w - 6, h - 6);
  }
}
