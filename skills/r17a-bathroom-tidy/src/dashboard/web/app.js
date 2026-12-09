/**
 * 看板前端：三画面（第三视角 / 腕部 / URDF+关节轨迹）+ agent 思考链路。
 * 数据：/api/meta（一次）、/api/state、/api/agent（SSE 流）
 * ?lang=en：英文版（i18n.js，显示时换，数据不动）
 */
import { trJson, untrJson } from './i18n.js';
import { ArmView } from './arm-view.js';
import { JointTrace } from './trace.js';
import { plainText } from './plain.js';

const $ = (id) => document.getElementById(id);

const STAGES = ['explore', 'inspect', 'reason', 'execute', 'verify'];
const STAGE_ZH = { explore: '探索', inspect: '查看', reason: '推理', execute: '执行', verify: '确认' };
const KIND_ZH = { think: '思考', act: '动作', observe: '观察', done: '完成', error: '错误', info: '信息', stage: '阶段' };

const S = { mode: null, meta: null, arm: null, trace: null, lastStage: null, count: 0, replay: null, liveEvents: [] };
const camState = { scene: false, wrist: false };

// ---------------------------------------------------------------------------
// 演示模式（?demo=1）：对外演示 / 录视频。界面收干净，思考链路换成对外能看懂的说法（不带内部评分、坐标、版本号）。
const DEMO = new URLSearchParams(location.search).has('demo');
document.body.classList.toggle('demo', DEMO);
// 演示画面的提亮程度：?gamma=第三视角,腕部（越小越亮，1 = 不提亮；默认 0.60,0.66）
if (DEMO) (new URLSearchParams(location.search).get('gamma') || '').split(',').forEach((v, k) => {
  if (+v > 0) for (const f of document.querySelectorAll(`#dm-lift-${['scene', 'wrist'][k]} [type=gamma]`)) f.setAttribute('exponent', v);
});
// ---------------------------------------------------------------------------
setInterval(() => {
  $('clock').textContent = new Date().toLocaleTimeString('zh-CN', { hour12: false });
}, 1000);

// ---------------------------------------------------------------------------
function pollCam(name, img, ph, badge, hud) {
  let miss = 0;
  const tick = async () => {
    if (S.replay) { setTimeout(tick, 500); return; }      // 回放时画面由回放条驱动
    // 直接用 URL：服务端带 no-store，每帧都是新的。
    // 之前用 blob: + revokeObjectURL，1920x1080 的帧在 130 ms 节拍下
    // 加载还没完成就被 revoke，浏览器渲染成裂图。
    const url = `/frames/${name}.jpg?t=${Date.now()}`;
    const probe = new Image();
    probe.onload = () => {
      img.src = url;
      img.hidden = false; ph.hidden = true; hud.hidden = false;
      badge.textContent = 'LIVE';
      badge.className = 'badge live';
      miss = 0;
      camState[name] = true;
    };
    probe.onerror = () => {
      if (++miss > 2) {
        img.hidden = true; hud.hidden = true;
        camState[name] = false;
        ph.hidden = false;
        badge.textContent = '未接入';
        badge.className = 'badge';
      }
    };
    probe.src = url;

    const el = $('k-cam-' + name);
    if (el) {
      el.textContent = camState[name] ? '在线' : '离线';
      el.className = camState[name] ? 'ok' : '';
    }
    setTimeout(tick, camState[name] || miss < 3 ? 250 : 3000);      // 没接的相机 3 秒探一次
  };
  tick();
}

// ---------------------------------------------------------------------------
function buildJointTable() {
  $('jt-body').innerHTML = Array.from({ length: 7 }, (_, i) => `
    <tr>
      <td class="jn">J${i + 1}</td>
      <td class="bar"><span class="bar"><i style="width:0%"></i></span></td>
      <td class="q">—</td>
      <td class="deg">—</td>
    </tr>`).join('');
}

function updateJointTable(joints, ranges) {
  const rows = $('jt-body').querySelectorAll('tr');
  let maxErr = 0;
  joints.forEach((j, i) => {
    const row = rows[i];
    if (!row) return;
    row.querySelector('.q').textContent = j.q.toFixed(3);
    row.querySelector('.deg').textContent = (j.q * 180 / Math.PI).toFixed(0) + '°';
    const [lo, hi] = ranges?.[i] ?? [-3.2, 3.2];
    const pct = Math.max(0, Math.min(100, ((j.q - lo) / ((hi - lo) || 1)) * 100));
    const bar = row.querySelector('.bar i');
    bar.style.width = pct + '%';
    // err 可能是数字 0 或字符串 "0x0"
    const errVal = typeof j.err === 'string' ? parseInt(j.err, 16) : (j.err || 0);
    bar.classList.toggle('err', errVal !== 0);
    if (errVal > maxErr) maxErr = errVal;
  });

  const badge = $('urdf-badge');
  if (maxErr) {
    badge.textContent = '电机故障'; badge.title = `错误码 0x${maxErr.toString(16)}`;
    badge.className = 'badge err';
  } else {
    badge.textContent = '正常';
    badge.className = 'badge live';
  }
  const ke = $('k-err');
  ke.textContent = maxErr ? '有' : '无'; ke.title = maxErr ? `错误码 0x${maxErr.toString(16)}` : '';
  ke.className = maxErr ? 'bad' : 'ok';
}

// ---------------------------------------------------------------------------
// 推理步骤：扫描 → 定位 → 规划 → 执行 → 复看。由最新事件的 stage 驱动（任何入口跑的任务都会发），
// LangGraph 在跑时副标题再显示它的节点。
const PIPE = [['explore', '扫描'], ['inspect', '定位'], ['reason', '规划'], ['execute', '执行'], ['verify', '复看']];
const NODE_ZH = { prepare: '准备', choose: '选下一件', act: '执行子任务', review: '复盘', finish: '收尾' };
function renderStage() {
  const idx = PIPE.findIndex(([k]) => k === S.stage);
  // 回放时按回放里的时刻算（以前用现在的时钟，回放里永远是「空闲」）
  const now = S.replay ? S.replay.t0 + (S.replay.rows[Math.max(0, S.replay.i)]?.t || 0) : Date.now() / 1000;
  const fresh = S.stageT && now - S.stageT < 90;
  $('wf-graph').innerHTML = PIPE.map(([k, zh], i) =>
    `<span class="wn ${fresh && i === idx ? 'active' : fresh && i < idx ? 'seen' : ''}">${zh}</span>` +
    (i < PIPE.length - 1 ? `<i class="we ${fresh && idx > i ? 'on' : ''}"></i>` : '')).join('');
  const g = S.graph, running = !!(g && !g.done && g.active);
  const conf = S.lastConf != null ? `<span class="cf ${S.lastConf >= .75 ? 'hi' : S.lastConf >= .45 ? 'mid' : 'lo'}">把握 ${Math.round(S.lastConf * 100)}%</span>` : '';
  $('wf-now').innerHTML = (fresh ? `${PIPE[idx]?.[1] || '—'}中` : '空闲') + conf +
    (running ? `<span class="wf-loop">${NODE_ZH[g.active] || '进行中'}${g.item ? ' · ' + esc(S.world?.memory?.[g.item]?.zh || g.item) : ''}</span>` : '');
  $('ag-engine').textContent = DEMO ? '自主运行中' : S.replay ? '回放中' : running ? `运行中${g.reason === 'llm' ? ' · 自主判断' : ''}` : (fresh ? '运行中' : '待命');
  $('wf-cap-sub').textContent = '';
  $('ag-orb').classList.toggle('run', running || fresh);
  $('btn-run').hidden = running || !!S.replay; $('btn-stop').hidden = !running || !!S.replay;
}
function renderFlow(g) { S.graph = g; renderStage(); }
setInterval(renderStage, 2000);
const esc = (t) => String(t ?? '').replace(/[&<>"]/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' }[c]));

async function pollGraph() {
  try {
    const g = await fetch('/api/graph').then((r) => r.json());
    if (!S.replay) renderFlow(g && g.nodes ? g : null);
  } catch { /* 下一轮 */ }
  setTimeout(pollGraph, 800);
}

// 思考链路：一条一行，颜色区分；同样开头的连续事件（比如反复「看图认物品」）合并计数
function appendEvent(ev) {
  if (DEMO) {
    const t = plainText(ev);
    if (t == null) { if (ev.stage && PIPE.some(([k]) => k === ev.stage)) { S.stage = ev.stage; S.stageT = ev.t; renderStage(); } return; }
    ev = { ...ev, text: t, detail: undefined };
  }
  const log = $('agent-log');
  log.querySelector('.empty-log')?.remove();
  const kind = (ev.kind || 'info').toLowerCase();
  const text = ev.text || '';
  const time = ev.t ? new Date(ev.t * 1000).toLocaleTimeString('zh-CN', { hour12: false }) : '';
  const key = kind + '|' + text.slice(0, 8);
  const lastEl = log.lastElementChild;
  if (lastEl && lastEl.dataset.key === key) {
    const n = (+lastEl.dataset.n || 1) + 1;
    lastEl.dataset.n = n;
    lastEl.querySelector('.ev-t').textContent = text;
    lastEl.querySelector('.ev-m').innerHTML = `<b>${KIND_ZH[kind] || kind}</b>${time}<span class="rep">×${n}</span>`;
  } else {
    const div = document.createElement('div');
    div.className = `ev ${kind}`;
    div.dataset.key = key;
    div.innerHTML = `<i class="dt"></i><div class="ev-b"><div class="ev-t"></div><div class="ev-m"><b>${KIND_ZH[kind] || kind}</b>${time}</div></div>`;
    div.querySelector('.ev-t').textContent = text;
    if (ev.detail && Object.keys(ev.detail).length) {
      const d = document.createElement('details');
      const sm = document.createElement('summary');
      sm.textContent = '依据';
      d.appendChild(sm);
      for (const [k, v] of Object.entries(ev.detail)) {
        const row = document.createElement('div');
        row.textContent = `${k}：${typeof v === 'string' ? v : JSON.stringify(v)}`;
        d.appendChild(row);
      }
      div.querySelector('.ev-b').appendChild(d);
    }
    log.appendChild(div);
    while (log.children.length > 160) log.firstElementChild.remove();
  }
  if (text && kind !== 'info') $('now-do').textContent = text;
  // 简化页：只留「在做什么 / 这一步 / 怎么做 / 预计成功率 / 上一件结果」
  if (kind === 'act' && ev.stage === 'execute' && !text.startsWith('计划')) $('sp-how').textContent = text.replace(/^.*?[：:]/, '').slice(0, 90);
  if (kind === 'think' && text.includes('预计成功')) {
    const pr = ev.detail?.confidence;
    if (pr != null) {
      $('sp-pred').textContent = `${Math.round(pr * 100)}%`;
      $('sp-bar').style.width = `${Math.round(pr * 100)}%`;
      $('sp-bar').style.background = pr >= .6 ? 'var(--s-ready)' : pr >= .35 ? '#ff9f0a' : 'var(--s-error)';
    }
  }
  if (kind === 'done' || kind === 'error') { $('sp-last').textContent = text.slice(0, 70); $('sp-last').style.color = kind === 'done' ? 'var(--s-ready)' : 'var(--s-error)'; }
  if (ev.stage) $('sp-step').textContent = ({ explore: '扫描台面，找东西在哪', inspect: '定位：量准位置', reason: '规划：想好整条动作', execute: '执行：抓起来放过去', verify: '复看：检查做成没有' })[ev.stage] || ev.stage;
  const cf = ev.detail?.confidence;
  if (cf != null) {
    S.lastConf = cf;
    const m = (lastEl && lastEl.dataset.key === key ? lastEl : log.lastElementChild).querySelector('.ev-m');
    if (!m.querySelector('.cf')) m.insertAdjacentHTML('beforeend', `<span class="cf ${cf >= .75 ? 'hi' : cf >= .45 ? 'mid' : 'lo'}">把握 ${Math.round(cf * 100)}%</span>`);
  }
  if (ev.stage && PIPE.some(([k]) => k === ev.stage)) { S.stage = ev.stage; S.stageT = ev.t || Date.now() / 1000; renderStage(); }
  log.scrollTop = log.scrollHeight;
  $('k-count').textContent = ++S.count;
}

// ---------------------------------------------------------------------------
// 世界模型：记忆地图（俯视 2D）、三维场景里的物品、物品表、计划
const STATUS_ZH = { held: '夹着', placed: '刚放下', ok: '在位', moved: '挪了', lying: '躺着', inverted: '倒扣', out_of_cup: '在杯外', unknown: '不确定', missing: '没看到' };
const STATUS_CLS = { held: 'warn', placed: 'warn', ok: 'ok', moved: 'warn', lying: 'bad', inverted: 'bad', out_of_cup: 'warn', unknown: 'idle', missing: 'idle' };
const PLAN_ZH = { todo: '待做', doing: '进行中', done: '完成', failed: '没成', blocked: '等前面的' };
const PLAN_CLS = { todo: 'idle', doing: 'run', done: 'ok', failed: 'bad', blocked: 'idle' };

// ---------------------------------------------------------------------------
// 手里拿着什么：夹爪被命令合上、却停在没合到底的地方不动了 = 夹住了东西（空夹会一直合到 5.40）；
// 是哪件看计划里「进行中」的那一步。松手那一刻记下夹爪中心的位置：世界模型复看更新这件之前，
// 地图上就画在放下的地方（以前要等复看完 30 多秒才跳过去，拿在手里时也一直画在台面原处，和机械臂对不上）。
const GRIP_CLOSED = 5.40;
const gripClosing = (g) => !!(g && g.on && g.target != null && g.q - g.target > 0.3 && g.q > GRIP_CLOSED + 0.4);    // 命令是合上，还没合到底
class HoldTracker {
  constructor() { this.held = null; this.drops = {}; this.world = null; this.grip = false; this.q0 = null; this.last = this.snap(); }
  /** 夹住了没有：合爪命令下，手指已经合进来一截（> 0.8）又停住 = 夹住；之后一直算夹着，直到命令松开。
   *  不锁住的话，夹软管时手指还在慢慢陷进去，状态会来回跳（episode 71 里跳了 90 次）。 */
  gripping(g) {
    if (!gripClosing(g)) { this.grip = false; this.q0 = null; return false; }
    if (this.q0 == null) this.q0 = g.q;
    if (!this.grip && this.q0 - g.q > 0.8 && Math.abs(g.dq || 0) < 0.5) this.grip = true;
    return this.grip;
  }
  snap() { return { held: this.held, drops: { ...this.drops } }; }
  /** world / real 有哪个给哪个；tcpOf(real) 返回夹爪中心 [x, y, z]。返回当前快照（没变时是同一个对象）。 */
  feed(world, real, tcpOf) {
    let changed = false;
    if (world) {
      this.world = world;
      for (const [n, d] of Object.entries(this.drops)) {
        if (world.observed?.[n]?.why !== d.why0) { delete this.drops[n]; changed = true; }    // 复看过了：以世界模型为准
      }
    }
    if (real) {
      const doing = (this.world?.plan || []).find((p) => p.status === 'doing')?.item;
      const hold = this.gripping(real.gripper) && doing ? doing : null;
      if (hold !== this.held) {
        if (this.held) {
          const p = tcpOf?.(real);
          if (p) this.drops[this.held] = { xy: [p[0], p[1]], why0: this.world?.observed?.[this.held]?.why };
        }
        if (hold) delete this.drops[hold];
        this.held = hold; changed = true;
      }
    }
    if (changed) this.last = this.snap();
    return this.last;
  }
}
S.tracker = new HoldTracker();
S.hold = S.tracker.last;

/** 把「夹着 / 刚放下」叠到世界模型上（只影响画面，不改原数据）。 */
function withHold(w, h) {
  if (!w?.observed || !h || (!h.held && !Object.keys(h.drops).length)) return w;
  const obs = { ...w.observed }, status = { ...(w.status || {}) };
  for (const [n, d] of Object.entries(h.drops)) {
    if (!obs[n]) continue;
    const cup = Object.entries(obs).find(([c, o]) => c.startsWith('cup') && o.xy && Math.hypot(o.xy[0] - d.xy[0], o.xy[1] - d.xy[1]) < 0.045)?.[0];
    obs[n] = { ...obs[n], xy: d.xy, pose: 'standing', conf: 0.6, inside: cup, why: '刚放下，等复看确认' };   // 复看判成后由位置记忆给 80%
    status[n] = { status: 'placed', dist: null };
  }
  const p = h.held && obs[h.held] && S.arm?.tcp();
  if (p) {
    obs[h.held] = { ...obs[h.held], xy: [p[0], p[1]], pose: 'standing', conf: 1, inside: undefined, held: true, zh: obs[h.held].zh + ' · 夹着' };
    status[h.held] = { status: 'held', dist: null };
  }
  return { ...w, observed: obs, status };
}

/** 画记忆地图 + 三维场景里的物品。三维只在世界模型或「夹着 / 放下」变了时重建，夹着的东西跟着关节动。 */
function paintWorld() {
  const w = S.world;
  if (!w?.memory) return;
  const h = S.hold, dw = withHold(w, h);
  const key = `${w.t}#${h?.held}#${Object.entries(h?.drops || {}).map(([n, d]) => n + d.xy).join()}`;
  if (key !== S.paintKey) { S.paintKey = key; S.arm?.setWorld(dw); }
  drawMap(dw);
}
let lastHeldPaint = 0;
const armTcp = () => S.arm?.tcp();

function drawMap(w) {
  const cv = $('map-canvas');
  const dpr = Math.min(devicePixelRatio || 1, 2);
  const W = cv.clientWidth, H = cv.clientHeight;
  if (W < 90 || H < 110) return;                 // 布局还没排好（卡片很小）时不画，否则半径算出来是负的
  if (cv.width !== W * dpr || cv.height !== H * dpr) { cv.width = W * dpr; cv.height = H * dpr; }
  const g = cv.getContext('2d');
  g.setTransform(dpr, 0, 0, dpr, 0, 0);
  const css = getComputedStyle(document.documentElement);
  const dark = matchMedia('(prefers-color-scheme: dark)').matches;
  const dim = css.getPropertyValue('--muted').trim(), fg = css.getPropertyValue('--fg').trim();
  g.clearRect(0, 0, W, H);
  const font = (px, wt = 500) => `${wt} ${px}px -apple-system, "PingFang SC", "Noto Sans CJK SC", sans-serif`;
  const rgba = (hex, a) => { const n = parseInt(hex.slice(1), 16); return `rgba(${n >> 16},${(n >> 8) & 255},${n & 255},${a})`; };

  // 上 = 远离底座（-x），右 = +y；底座在下边中间。只画机械臂够得着的那一片，占满卡片
  const sc = Math.min((W - 24) / 0.86, (H - 74) / 0.47);       // 铺满卡片：上面只让出浮动标题那一截，图例压在左下角
  const ox = W / 2, oy = H - 22;
  const P = (x, y) => [ox + y * sc, oy + x * sc];

  // 台面
  g.fillStyle = dark ? 'rgba(255,255,255,.06)' : 'rgba(0,0,0,.05)';
  g.beginPath(); g.rect(0, 0, W, H); g.fill();                  // 台面底色铺满整张卡

  // 好抓的范围：一条柔和的带
  const z = w.zones || {};
  if (z.work) {
    g.beginPath(); g.fillStyle = 'rgba(52,199,89,.14)';
    g.arc(ox, oy, z.work[1] * sc, Math.PI, 2 * Math.PI); g.arc(ox, oy, z.work[0] * sc, 2 * Math.PI, Math.PI, true); g.fill();
  }
  const arc = (r, col, dash) => { g.beginPath(); g.setLineDash(dash); g.strokeStyle = col; g.lineWidth = 1; g.arc(ox, oy, r * sc, Math.PI, 2 * Math.PI); g.stroke(); g.setLineDash([]); };
  if (z.reach) arc(z.reach, rgba('#6e6e73', .8), [3, 5]);
  if (z.near) arc(z.near, 'rgba(255,69,58,.75)', [3, 4]);
  g.font = font(11.5, 550); g.textBaseline = 'middle'; g.textAlign = 'left';
  if (z.work) { g.fillStyle = 'rgba(40,167,69,.85)'; g.fillText('好抓', ox + z.work[0] * sc + 5, oy - 8); }
  if (z.reach) { g.fillStyle = dim; g.fillText('最远', ox + z.reach * sc + 4, oy - 8); }

  // 腕部相机现在看到的范围（实时跟踪开着的时候）
  if (S.live?.on) { g.fillStyle = 'rgba(10,132,255,.05)'; g.beginPath(); g.moveTo(ox, oy); g.arc(ox, oy, 0.46 * sc, Math.PI * 1.2, Math.PI * 1.8); g.closePath(); g.fill(); }

  // 底座
  g.fillStyle = dark ? '#4a4a50' : '#a1a1a8'; g.beginPath(); g.arc(ox, oy, 0.05 * sc, 0, 7); g.fill();
  g.fillStyle = '#fff'; g.font = font(11.5, 700); g.textAlign = 'center'; g.fillText('机械臂', ox, oy);

  // 原位：半透明的落位圈
  for (const [name, m] of Object.entries(w.memory || {})) {
    if (m.inside) continue;
    const [px, py] = P(m.xy[0], m.xy[1]);
    const r = Math.max(7, (m.w / 2) * sc) + 3;
    g.beginPath(); g.fillStyle = rgba(m.color, .16); g.arc(px, py, r, 0, 7); g.fill();
    g.beginPath(); g.setLineDash([4, 3]); g.strokeStyle = rgba(m.color, .95); g.lineWidth = 1.8; g.arc(px, py, r, 0, 7); g.stroke(); g.setLineDash([]);
  }

  // 现在（位置记忆）：透明度 = 可信度；不确定的再加一圈光晕
  const obs = Object.entries(w.observed || {}).filter(([, o]) => o.xy);
  const labels = [];
  for (const [name, o] of obs) {
    if (o.inside && w.observed[o.inside]) continue;                // 杯里的画在杯子上
    const st = w.status?.[name]?.status || 'unknown';
    const conf = o.conf ?? 0.8, a = 0.55 + 0.45 * conf;           // 颜色压深：最没把握的也有一半以上不透明
    const [px, py] = P(o.xy[0], o.xy[1]);
    const tgt = w.memory?.[name]?.xy;
    if (tgt && st !== 'ok' && !w.memory[name].inside) {            // 去向
      const [tx, ty] = P(tgt[0], tgt[1]);
      if (Math.hypot(tx - px, ty - py) > 14) {
        g.beginPath(); g.setLineDash([2, 4]); g.strokeStyle = rgba(o.color, .55); g.lineWidth = 1.2; g.moveTo(px, py); g.lineTo(tx, ty); g.stroke(); g.setLineDash([]);
      }
    }
    if (conf < 0.75) { const hr = (o.w / 2) * sc + 6 + 30 * (1 - conf); const gr = g.createRadialGradient(px, py, 2, px, py, hr); gr.addColorStop(0, rgba(o.color, .22)); gr.addColorStop(1, rgba(o.color, 0)); g.fillStyle = gr; g.beginPath(); g.arc(px, py, hr, 0, 7); g.fill(); }
    g.save(); g.translate(px, py);
    g.shadowColor = 'rgba(0,0,0,.18)'; g.shadowBlur = 8; g.shadowOffsetY = 2;
    let half;
    if (o.pose === 'lying') {
      const ang = o.head_dir ? Math.atan2(o.head_dir[1], o.head_dir[0]) : (o.yaw || 0);
      g.rotate(Math.PI / 2 - ang);
      const L = o.h * sc, Wd = Math.max(5, o.w * sc);
      g.fillStyle = rgba(name === 'handwash' || name === 'cleanser' || name === 'toothpaste' ? '#b8c0cc' : o.color, a);
      g.beginPath(); g.roundRect(-L / 2, -Wd / 2, L, Wd, Math.min(8, Wd / 2)); g.fill();
      g.shadowColor = 'transparent';
      g.fillStyle = rgba(o.color, a); g.beginPath(); g.roundRect(-L * 0.18, -Wd / 2, L * 0.42, Wd, 3); g.fill();     // 色带
      if (o.head_dir) { g.fillStyle = rgba(o.color, a); g.beginPath(); g.roundRect(L / 2 - Math.max(5, L * 0.1), -Wd * 0.32, Math.max(5, L * 0.1), Wd * 0.64, 2); g.fill(); }
      half = Wd / 2;
    } else if (o.pose === 'unknown') {
      g.shadowColor = 'transparent';
      g.setLineDash([3, 3]); g.strokeStyle = rgba(o.color, .7); g.lineWidth = 1.5; g.beginPath(); g.arc(0, 0, 9, 0, 7); g.stroke(); g.setLineDash([]);
      g.fillStyle = rgba(o.color, .9); g.font = font(11, 700); g.textAlign = 'center'; g.fillText('?', 0, 1);
      half = 9;
    } else {
      const r = Math.max(7, (o.w / 2) * sc);
      g.fillStyle = rgba(o.color, a * (name.startsWith('cup') ? .55 : .95)); g.beginPath(); g.arc(0, 0, r, 0, 7); g.fill();
      g.shadowColor = 'transparent';
      if (name.startsWith('cup')) {
        g.strokeStyle = rgba(o.color, a); g.lineWidth = 2; g.beginPath(); g.arc(0, 0, r, 0, 7); g.stroke();
        const inside = obs.filter(([, x]) => x.inside === name);    // 杯里的东西：小圆点
        inside.forEach(([, x], i) => { const t = (i - (inside.length - 1) / 2) * 0.9; g.fillStyle = x.color; g.strokeStyle = '#fff'; g.lineWidth = 1.5; g.beginPath(); g.arc(Math.sin(t) * r * 0.5, -Math.cos(t) * r * 0.25, Math.max(3.5, r * 0.28), 0, 7); g.fill(); g.stroke(); });
      }
      half = r;
    }
    g.restore();
    const inside = obs.filter(([, x]) => x.inside === name).map(([, x]) => x.zh);
    labels.push({ px, py: py + half + 12, text: o.zh + (inside.length ? ` · ${inside.join('、')}` : ''), conf, st, color: o.color });
  }
  // 标签：名字 + 可信度；互相压住就往下错开
  labels.sort((p1, p2) => p1.py - p2.py);
  const placed = [];
  for (const l of labels) {
    g.font = font(12.5, 600);
    const pct = `${Math.round(l.conf * 100)}%`;
    const tw = g.measureText(l.text).width, pw = g.measureText(pct).width, w2 = tw + pw + 22;
    let y = l.py;
    while (placed.some((q) => Math.abs(q.x - l.px) < (q.w + w2) / 2 + 2 && Math.abs(q.y - y) < 21)) y += 21;
    placed.push({ x: l.px, y, w: w2 });
    g.fillStyle = dark ? 'rgba(44,44,46,.92)' : 'rgba(255,255,255,.96)';
    g.beginPath(); g.roundRect(l.px - w2 / 2, y - 10, w2, 20, 10); g.fill();
    g.textAlign = 'left'; g.fillStyle = fg; g.fillText(l.text, l.px - w2 / 2 + 8, y + .5);
    g.fillStyle = l.conf >= 0.75 ? '#28a745' : l.conf >= 0.45 ? '#c8870a' : '#d93025'; g.font = font(12, 700);
    g.fillText(pct, l.px - w2 / 2 + 14 + tw, y + .5);
  }
  // 图例：一行带图标的小条（放在左上角的磨砂底上）
  const LG = [['home', '原位'], ['now', '现在的位置'], ['dim', '把握低（越淡越没把握）'], ['go', '要挪去的方向'], ['pct', '记忆可信度']];
  g.font = font(11.5, 550);
  const widths = LG.map(([, t]) => 22 + g.measureText(t).width + 14), total = widths.reduce((a, b) => a + b, 0) + 8;
  if (total < W - 16) {
    g.fillStyle = dark ? 'rgba(44,44,46,.85)' : 'rgba(255,255,255,.92)';
    g.beginPath(); g.roundRect(8, H - 34, total, 26, 13); g.fill();
    let x = 16;
    LG.forEach(([k, t], i) => {
      const cy = H - 21, cx = x + 7;
      if (k === 'home') { g.setLineDash([3, 3]); g.strokeStyle = fg; g.globalAlpha = .7; g.lineWidth = 1.3; g.beginPath(); g.arc(cx, cy, 6, 0, 7); g.stroke(); g.setLineDash([]); g.globalAlpha = 1; }
      if (k === 'now') { g.fillStyle = '#0a84ff'; g.beginPath(); g.arc(cx, cy, 6, 0, 7); g.fill(); }
      if (k === 'dim') { g.fillStyle = 'rgba(10,132,255,.3)'; g.beginPath(); g.arc(cx, cy, 6, 0, 7); g.fill(); }
      if (k === 'go') { g.setLineDash([2, 3]); g.strokeStyle = fg; g.globalAlpha = .7; g.lineWidth = 1.4; g.beginPath(); g.moveTo(cx - 7, cy); g.lineTo(cx + 7, cy); g.stroke(); g.setLineDash([]); g.globalAlpha = 1; }
      if (k === 'pct') { g.font = font(11, 700); g.textAlign = 'center'; g.fillStyle = '#28a745'; g.fillText('%', cx, cy + .5); g.font = font(11.5, 550); }
      g.textAlign = 'left'; g.fillStyle = fg; g.fillText(t, x + 20, cy + .5);
      x += widths[i];
    });
  }
}

const ITEM_SHORT = { toothpaste: '牙膏', brush_black: '黑牙刷', brush_cream: '米牙刷', handwash: '洗手液', cleanser: '洗面奶' };
const PLAN_ICON = { done: '✓', failed: '!', doing: '', todo: '', blocked: '' };
function renderWorld(w) {
  if (!w || !w.memory) return;
  const plan = w.plan || [];
  const cur = plan.find((p) => p.status === 'doing');
  const done = plan.filter((p) => p.status === 'done').length;
  if (cur) {
    const zh = w.memory[cur.item]?.zh || cur.item;
    const dest = cur.action.includes('杯') ? (cur.item === 'brush_cream' ? '绿杯' : '粉杯') : '原位，立起来';
    $('hero-lab').textContent = `第 ${cur.step} / ${plan.length} 件`;
    $('now-goal').textContent = `${zh} → ${dest}`;
    $('sp-what').textContent = `第 ${cur.step} / ${plan.length} 件 · ${zh} → ${dest}`;
  } else {
    $('hero-lab').textContent = plan.length ? `已完成 ${done} / ${plan.length}` : '当前目标';
    $('now-goal').textContent = w.goal || (plan.length ? (done === plan.length ? '全部完成' : '等待') : '等待任务');
    $('sp-what').textContent = $('now-goal').textContent;
  }
  const names = plan.length ? plan.map((p) => p.item) : Object.keys(ITEM_SHORT);
  $('items').innerHTML = names.map((n) => {
    const p = plan.find((x) => x.item === n), m = w.memory[n] || {};
    const st = p?.status || (w.status?.[n]?.status === 'ok' ? 'done' : 'todo');
    const label = { done: '完成', failed: '没成', doing: '进行中', todo: '待做', blocked: '待做' }[st] || st;
    return `<div class="it ${st}"><span class="ic" style="background:${m.color || '#999'}">${PLAN_ICON[st] || ''}</span>
      <span class="nm">${ITEM_SHORT[n] || m.zh || n}</span><span class="st">${label}</span></div>`;
  }).join('');
}

async function pollWorld() {
  if (S.replay) { setTimeout(pollWorld, 1500); return; }
  try {
    const w = await fetch('/api/world').then((r) => r.json());
    if (w && w.memory) {
      S.world = w;
      S.hold = S.tracker.feed(w, null);
      if (w.t !== S.worldT) { S.worldT = w.t; renderWorld(w); }
      $('map-ph').hidden = true;
      paintWorld();
    }
  } catch { /* 下一轮再试 */ }
  setTimeout(pollWorld, 500);
}
addEventListener('resize', () => paintWorld());

// ---------------------------------------------------------------------------
function subscribe(url, onData) {
  const es = new EventSource(url);
  es.onmessage = (m) => { try { onData(JSON.parse(m.data)); } catch { /* 丢坏帧 */ } };
  es.onerror = () => {
    $('status-pill').className = 'status-pill bad';
    $('status-pill').innerHTML = '<i class="dot"></i><span>断开</span>';
  };
  return es;
}

// ---------------------------------------------------------------------------
// 录制 / 示教 / 回放
const post = (url) => fetch(url, { method: 'POST' }).then((r) => r.json()).catch(() => ({}));

function resetLog() {
  $('agent-log').innerHTML = '';
  S.count = 0;
  $('k-count').textContent = 0;
  $('now-do').textContent = '—';
  for (const id of ['sp-how', 'sp-last', 'sp-pred']) if ($(id)) { $(id).textContent = '—'; $(id).style.color = ''; }
  if ($('sp-bar')) $('sp-bar').style.width = '0%';
  S.stage = null; S.stageT = null; S.lastConf = null;
}

function showWorld(w) {
  S.world = w; renderWorld(w); $('map-ph').hidden = true; paintWorld();
}

/** 回放：把第 i 行之前（含）的信息摆到页面上。seek = 跳转（要重建思考链路），否则是顺序往前走一行。 */
function showRow(i, seek) {
  const R = S.replay, rows = R.rows;
  i = Math.max(0, Math.min(rows.length - 1, i));
  const from = seek ? 0 : R.i + 1;
  if (seek) resetLog();
  let world = null;
  for (let k = from; k <= i; k++) {
    for (const ev of rows[k].agent || []) appendEvent(ev);
    if (rows[k].world) world = rows[k].world;
  }
  if (seek && !world) for (let k = i; k >= 0 && !world; k--) world = rows[k].world;
  if (world) showWorld(world);
  for (const cam of ['wrist', 'scene']) {
    let n = null;
    for (let k = i; k >= 0 && n == null; k--) if (rows[k][cam] != null) n = rows[k][cam];
    const img = $(cam + '-img');
    if (n != null && R.shown[cam] !== n) {
      R.shown[cam] = n;
      img.src = `/api/rec/${R.id}/frame/${cam}/${n}.jpg`;
      img.hidden = false; $(cam + '-ph').hidden = true;
      $(cam + '-badge').textContent = '回放'; $(cam + '-badge').className = 'badge';
    }
  }
  S.hold = rows[i]._hold || S.hold;
  R.traceT = rows[i].t;
  if (seek && S.trace) S.trace.samples = [];
  if (rows[i].real) S.onState({ mode: 'real', real: rows[i].real });
  paintWorld();
  R.i = i;
  $('rp-seek').value = i;
  $('rp-time').textContent = `${rows[i].t.toFixed(1)} / ${rows[rows.length - 1].t.toFixed(1)} s`;
  showEta();
  renderStage();                          // 「当前步骤」按回放时刻刷新（定时器是按现在的时钟走的，倍速高了跟不上）
}

// 预估：原片长 ÷ 倍速 = 整条播完要多久；括号里是从当前位置还剩多久
const fmtS = (s) => s >= 60 ? `${Math.floor(s / 60)} 分 ${Math.round(s % 60)} 秒` : `${Math.round(s)} 秒`;
function showEta() {
  const R = S.replay;
  if (!R) return;
  const sp = parseFloat($('rp-speed').value), end = R.rows[R.rows.length - 1].t, t = R.rows[Math.max(0, R.i)].t;
  $('rp-eta').textContent = `${sp}× 播完约 ${fmtS(end / sp)}（剩 ${fmtS((end - t) / sp)}）`;
}

function playLoop() {
  const R = S.replay;
  if (!R || !R.playing) return;
  if (R.i >= R.rows.length - 1) { R.playing = false; $('rp-play').textContent = '▶'; return; }
  // 按墙钟推进：倍速高时一帧跳过多行，16×、64× 也是真倍速（以前每行至少等 5 ms，倍速一高就跟不上）
  const sp = parseFloat($('rp-speed').value), now = performance.now();
  if (R.clock?.sp !== sp) R.clock = { sp, wall: now, t: R.rows[R.i].t };
  const target = R.clock.t + (now - R.clock.wall) / 1000 * sp;
  let j = R.i + 1;
  while (j < R.rows.length - 1 && R.rows[j + 1].t <= target) j++;
  if (R.rows[j].t <= target) showRow(j, false);
  R.timer = setTimeout(playLoop, 40);
}

async function enterReplay(rec) {
  $('rec-list').hidden = true;
  const rows = await fetch(`/api/rec/${rec.id}/data`).then((r) => r.json());
  if (!rows.length) { alert('这条记录是空的'); return; }
  { // 先把整条过一遍：每一行手里夹着什么、哪些刚放下（只在夹爪开合的那一行算一次正解，拿关节角摆一下模型）
    const tr = new HoldTracker();
    const tcpOf = (real) => { if (!real.joints?.length) return null; S.arm.setJoints(real.joints.map((j) => j.q)); return S.arm.tcp(); };
    for (const r of rows) r._hold = tr.feed(r.world, r.real, tcpOf);
  }
  S.replay = { id: rec.id, t0: rec.start, rows, i: -1, playing: false, shown: {} };
  { const b = $('map-badge'); b.textContent = '回放'; b.className = 'badge'; }        // 实时跟踪的状态和回放无关
  $('replay-bar').hidden = false;
  { const b = $('rp-exp'); delete b.dataset.url; b.className = ''; b.textContent = '导出视频'; }
  if (localStorage.getItem('rpMini') && !$('replay-bar').classList.contains('mini')) $('rp-mini').click();
  $('rp-name').textContent = `${rec.name} · ${new Date(rec.start * 1000).toLocaleString('zh-CN', { hour12: false })}`;
  $('rp-seek').max = rows.length - 1;
  const mk = $('rp-marks');
  mk.innerHTML = '';
  for (const [t, text] of rec.marks || []) {
    const b = document.createElement('button');
    b.textContent = `${t.toFixed(0)}s ${text}`;
    b.onclick = () => { showRow(rows.findIndex((r) => r.t >= t), true); S.replay.clock = null; };
    mk.appendChild(b);
  }
  $('status-pill').className = 'status-pill';
  showRow(0, true);
}

function exitReplay() {
  if (S.replay?.timer) clearTimeout(S.replay.timer);
  S.replay = null;
  $('replay-bar').hidden = true;
  resetLog();
  for (const ev of S.liveEvents) appendEvent(ev);
  S.worldT = null;                       // 让实时的世界模型重新画一遍
  S.hold = S.tracker.last; S.paintKey = null;
}

if (DEMO) {
  const mmss = (x) => `${String(Math.floor(x / 60)).padStart(2, '0')}:${String(Math.floor(x % 60)).padStart(2, '0')}`;
  window.demo = {
    ready: false,
    /** 打开一条录制（名字里含 key）。返回行数。 */
    async open(key) {
      const d = await fetch('/api/rec').then((r) => r.json());
      const rec = d.list.find((r) => r.id.includes(key) || r.name.includes(key));
      if (!rec) return 0;
      await enterReplay(rec);
      S.arm.controls.enableDamping = false;                  // 逐帧渲染：镜头不要带惯性
      return S.replay.rows.length;
    },
    /** 摆到第 i 行，画面都加载、渲染完再返回。speed = 这一帧的播放倍速（显示在右上角）。 */
    async step(i, speed) {
      const R = S.replay;
      showRow(i, i < R.i);
      const t = R.rows[R.i].t, end = R.rows[R.rows.length - 1].t;
      const sp = $('dm-speed');
      sp.textContent = speed >= 8 ? `▶▶ ${Math.round(speed)}×` : `▶ ${speed.toFixed(speed < 4 ? 1 : 0)}×`;
      sp.classList.toggle('slow', speed < 8);
      $('dm-time').textContent = `${mmss(t)} / ${mmss(end)}`;
      $('dm-prog').style.width = `${(t / end * 100).toFixed(2)}%`;
      await Promise.all(['wrist', 'scene'].map(async (c) => {
        const im = $(c + '-img');
        if (!im.complete) await new Promise((ok) => { im.onload = im.onerror = ok; });
        await im.decode?.().catch(() => {});
      }));
      await new Promise((ok) => requestAnimationFrame(() => requestAnimationFrame(ok)));
    },
    /** 片头 / 片尾的整屏卡片：html 为空 = 收起；alpha 0..1。 */
    async card(html, alpha = 1) {
      const c = $('dm-card');
      if (html != null && c.dataset.html !== html) {
        c.dataset.html = html; c.innerHTML = html;
        await Promise.all([...c.querySelectorAll('img')].map((im) => im.decode().catch(() => {})));
      }
      c.style.display = alpha > 0 ? 'flex' : 'none';
      c.style.opacity = alpha;
      await new Promise((ok) => requestAnimationFrame(() => requestAnimationFrame(ok)));
    },
    /** 三维视图的镜头（base_link 下看的点 + 相对偏移，米）。 */
    cam(target, offset) {
      const A = S.arm, T = (v) => A.world.localToWorld(new A.camera.position.constructor(...v));
      const c = T(target), o = T([target[0] + offset[0], target[1] + offset[1], target[2] + offset[2]]);
      A.controls.target.copy(c); A.camera.position.copy(o); A.controls.update();
    },
  };
}

async function refreshTools() {
  const d = await fetch('/api/rec').then((r) => r.json()).catch(() => null);
  if (!d) return;
  S.recInfo = d;
  const rb = $('btn-rec');
  rb.classList.toggle('on', d.status.active);
  { // 在录几路相机写在按钮上；哪路没进帧（相机掉了 / 没接）就点名
    const st = d.status, cams = Object.keys(st.frames || {}), bad = st.stalled || [];
    const zh = { scene: '全景', wrist: '腕部', top: '俯视' };
    rb.textContent = st.active ? `■ 停止录制 ${Math.round(st.seconds || 0)}s · ${cams.length - bad.length}/${cams.length} 路` + (bad.length ? ` ⚠ ${bad.map((c) => zh[c] || c).join('、')}没画面` : '') : '● 录制';
    rb.style.color = st.active && bad.length ? 'var(--s-error)' : '';
  }
  const t = d.teach, tb = $('btn-teach');
  tb.classList.toggle('on', t.active); tb.classList.toggle('teach', t.active);
  tb.textContent = t.busy ? '…' : (t.active ? '示教中' : '示教');
  $('teach-bar').hidden = !(t.active || t.busy || S.teachOpen);
  $('teach-msg').textContent = t.busy || t.msg || (t.arm ? '机械臂已上电' : '机械臂断力中');
}

// ---- 录制的编辑（名字 / 结果 / 备注）----
function openEpisode(r) {
  S.ep = r;
  $('ep-name').value = r.name || ''; $('ep-note').value = r.note || ''; $('ep-result').value = r.result || '';
  $('ep-modal').hidden = false; $('rec-list').hidden = true;
}

// ---- 工作流：看 + 改 ----
async function openWorkflow() {
  const d = await fetch('/api/workflow').then((r) => r.json());
  const wf = d.workflow, st = d.stats || {};
  S.wf = wf;
  $('wf-ver').textContent = `v${wf.version}` + (wf.edited ? ` · ${wf.edited.t} 改` : '');
  $('wf-doc').textContent = wf.doc || '';
  $('wf-text').value = JSON.stringify(trJson(wf), null, 1);
  $('wf-msg').textContent = ''; $('wf-msg').className = 'wf-msg';
  const order = wf.order.filter((n) => wf.items[n]?.enabled !== false);
  $('wf-flow').innerHTML = ['看一圈', ...order.map((n) => wf.items[n].zh), '收回断力'].map((t, i, a) =>
    `<span class="node ${i > 0 && i < a.length - 1 ? 'loop' : ''}">${t}</span>` + (i < a.length - 1 ? '<span class="arrow">→</span>' : '')).join('')
    + `<span class="arrow">｜每件：规划 → 执行 → 复看，失败重试 ${wf.settings.retries} 次；电机 ≥ ${wf.settings.rest_temp_c}°C 歇 ${wf.settings.rest_seconds}s</span>`;
  const box = $('wf-items');
  box.innerHTML = '';
  wf.order.forEach((n, i) => {
    const it = wf.items[n], s = st[n];
    const div = document.createElement('div');
    div.className = 'wf-item';
    const rate = s ? `${s.ok} / ${s.n}` : '还没跑过';
    div.innerHTML = `<h4>${i + 1}. ${it.zh}<span class="chip ${s && s.ok / s.n >= 0.6 ? 'ok' : s ? 'bad' : 'idle'}">累计 ${rate}</span>${it.enabled === false ? '<span class="chip idle">已停用</span>' : ''}</h4>
      <div class="sk"></div><div class="kv"></div><div class="why"></div>`;
    div.querySelector('.sk').textContent = it.skill.split('+').map((k) => `${k}：${wf.skills?.[k] || ''}`).join('　');
    div.querySelector('.kv').textContent = Object.entries(it).filter(([k]) => !['zh', 'skill', 'enabled', 'note'].includes(k)).map(([k, v]) => `${k}=${JSON.stringify(v)}`).join('  ');
    div.querySelector('.why').textContent = (s?.last_why ? '最近一次没成：' + s.last_why : '') + (it.note ? '　备注：' + it.note : '');
    box.appendChild(div);
  });
  $('wf-modal').hidden = false;
}

function initTools() {
  $('btn-wf').onclick = openWorkflow;
  $('wf-close').onclick = () => { $('wf-modal').hidden = true; };
  $('wf-save').onclick = async () => {
    const msg = $('wf-msg');
    let body;
    try { body = JSON.stringify(untrJson(JSON.parse($('wf-text').value), S.wf)); } catch (e) { msg.className = 'wf-msg bad'; msg.textContent = 'JSON 写错了：' + e.message; return; }
    const r = await fetch('/api/workflow', { method: 'POST', body }).then((x) => x.json());
    if (r.ok) { await openWorkflow(); $('wf-msg').className = 'wf-msg ok'; $('wf-msg').textContent = `已保存为 v${r.version}，下一轮整理生效`; }
    else { msg.className = 'wf-msg bad'; msg.textContent = '没保存：' + (r.errors || []).join('；'); }
  };
  $('ep-close').onclick = () => { $('ep-modal').hidden = true; };
  $('ep-save').onclick = async () => {
    await fetch('/api/rec/edit', { method: 'POST', body: JSON.stringify({ id: S.ep.id, name: $('ep-name').value, note: $('ep-note').value, result: $('ep-result').value }) });
    $('ep-modal').hidden = true; refreshTools();
  };
  $('btn-rec').onclick = async () => {
    if (S.recInfo?.status.active) await post('/api/rec/stop');
    else {
      const name = prompt('这一轮的说明（可以留空，会自动编号成 episode N）', '');
      if (name === null) return;
      await post('/api/rec/start?name=' + encodeURIComponent(name));
    }
    refreshTools();
  };
  $('btn-teach').onclick = async () => {
    if (S.recInfo?.teach.active || S.recInfo?.teach.busy) { S.teachOpen = true; return refreshTools(); }
    if (!confirm('开始示教：机械臂会上电并停在当前位置，之后可以用手推着走、松手就停。\n手先别放在机械臂下面。继续？')) return;
    S.teachOpen = true;
    if (!S.recInfo?.status.active && confirm('同时开始录制？')) {
      const name = prompt('给这次示教起个名字', '') || '示教';
      await post('/api/rec/start?name=' + encodeURIComponent(name));
    }
    await post('/api/teach/start');
    refreshTools();
  };
  document.querySelectorAll('#teach-bar button[data-k]').forEach((b) => {
    b.onclick = async () => { await post('/api/teach/key?k=' + b.dataset.k); refreshTools(); };
  });
  $('teach-home').onclick = async () => {
    if (!confirm('机械臂会自己收回折叠位然后断力。手离开工作区了吗？')) return;
    S.teachOpen = false;
    await post('/api/teach/home'); refreshTools();
  };
  $('btn-list').onclick = () => {
    const box = $('rec-list');
    box.hidden = !box.hidden;
    if (box.hidden) return;
    box.innerHTML = '';
    const list = S.recInfo?.list || [];
    if (!list.length) box.innerHTML = '<div class="none">还没有录制。点「● 录制」开始。</div>';
    const bad = list.filter((r) => r.result === '失败' && r.id !== S.recInfo?.status?.id);
    const short = list.filter((r) => (r.seconds || 0) < 20 && r.id !== S.recInfo?.status?.id);
    if (bad.length || short.length) {
      const bk = document.createElement('div');
      bk.className = 'bulk';
      bk.innerHTML = `<span>批量清理</span>${bad.length ? `<button data-k="bad">删掉 ${bad.length} 条「失败」</button>` : ''}${short.length ? `<button data-k="short">删掉 ${short.length} 条不到 20 秒的</button>` : ''}`;
      bk.onclick = async (e) => {
        const k = e.target.dataset?.k;
        if (!k) return;
        e.stopPropagation();
        const ids = (k === 'bad' ? bad : short).map((r) => r.id);
        if (!confirm(`删除 ${ids.length} 条录制？画面和数据都会删掉，不能恢复。`)) return;
        for (const id of ids) await post('/api/rec/delete?id=' + encodeURIComponent(id));
        await refreshTools();
        box.hidden = true; $('btn-list').click();
      };
      box.appendChild(bk);
    }
    for (const r of list) {
      const it = document.createElement('div');
      it.className = 'it';
      const b = document.createElement('b');
      b.textContent = (r.teach ? '[示教] ' : '') + r.name;
      if (r.result) { const c = document.createElement('span'); c.className = 'chip ' + ({ 成功: 'ok', 失败: 'bad' }[r.result] || 'warn'); c.textContent = r.result; c.style.marginLeft = '8px'; b.appendChild(c); }
      if (r.note) { const n = document.createElement('span'); n.className = 'nt'; n.textContent = r.note.slice(0, 90); b.appendChild(n); }
      const sm = document.createElement('small');
      sm.textContent = `${new Date(r.start * 1000).toLocaleString('zh-CN', { hour12: false, month: 'numeric', day: 'numeric', hour: '2-digit', minute: '2-digit' })} · ${Math.round(r.seconds || 0)}s`;
      const ed = document.createElement('button');
      ed.className = 'ed'; ed.textContent = '✎'; ed.title = '改名 / 加备注';
      ed.onclick = (e) => { e.stopPropagation(); openEpisode(r); };
      const del = document.createElement('button');
      del.className = 'del'; del.textContent = '🗑'; del.title = '删除这条（再点一次确认）';
      del.onclick = async (e) => {                         // 点一下变红「确认删除」，3 秒内再点一下才删
        e.stopPropagation();
        if (!it.classList.contains('confirm')) {
          it.classList.add('confirm'); del.textContent = '确认删除';
          setTimeout(() => { it.classList.remove('confirm'); del.textContent = '🗑'; }, 3000);
          return;
        }
        const res = await post('/api/rec/delete?id=' + encodeURIComponent(r.id));
        if (res?.ok) { if (S.replay?.id === r.id) exitReplay(); it.remove(); await refreshTools(); }
        else { del.textContent = res?.error || '删不掉'; }
      };
      it.append(b, sm, ed, del);
      it.onclick = () => enterReplay(r);
      box.appendChild(it);
    }
  };
  $('rp-play').onclick = () => {
    const R = S.replay;
    if (!R) return;
    R.playing = !R.playing;
    $('rp-play').textContent = R.playing ? '❚❚' : '▶';
    if (R.playing) { if (R.i >= R.rows.length - 1) showRow(0, true); R.clock = null; playLoop(); } else clearTimeout(R.timer);
  };
  $('rp-seek').oninput = (e) => { if (S.replay) { showRow(parseInt(e.target.value, 10), true); S.replay.clock = null; } };
  $('rp-speed').onchange = () => { localStorage.setItem('rpSpeed', $('rp-speed').value); if (S.replay) S.replay.clock = null; showEta(); };
  if ([...$('rp-speed').options].some((o) => o.value === localStorage.getItem('rpSpeed'))) $('rp-speed').value = localStorage.getItem('rpSpeed');
  $('rp-exit').onclick = exitReplay;
  $('rp-exp').onclick = async () => {                  // 剪视频：后台导出，按钮上显示进度，做完变成下载
    const b = $('rp-exp');
    if (!S.replay) return;
    if (b.dataset.url) { location.href = b.dataset.url; return; }
    const [sp, idle] = $('rp-exp-speed').value.split('/');
    const r = await post(`/api/rec/export?id=${encodeURIComponent(S.replay.id)}&speed=${sp}&idle=${idle}`);
    if (!r.ok) { b.textContent = r.error || '导出失败'; return; }
    const id = S.replay.id;
    b.classList.add('busy'); b.textContent = '导出中 0%';
    await new Promise((ok) => setTimeout(ok, 800));
    const tick = async () => {
      const st = await fetch(`/api/rec/${encodeURIComponent(id)}/export`).then((x) => x.json()).catch(() => ({}));
      if (st.state === 'done') {
        b.classList.remove('busy'); b.classList.add('done');
        b.textContent = `下载 mp4（${st.mb} MB）`; b.dataset.url = `/api/rec/${encodeURIComponent(id)}/video/${st.file}`;
        return;
      }
      if (st.state === 'error') { b.classList.remove('busy'); b.textContent = '导出失败'; return; }
      b.textContent = `导出中 ${Math.round((st.progress || 0) * 100)}%`;
      setTimeout(tick, 1000);
    };
    tick();
  };
  $('rp-exp-speed').onchange = () => { const b = $('rp-exp'); delete b.dataset.url; b.className = ''; b.textContent = '导出视频'; };
  $('rp-mini').onclick = () => {                        // 收起 / 展开回放进度栏
    const bar = $('replay-bar'), mini = !bar.classList.contains('mini');
    bar.classList.toggle('mini', mini);
    $('rp-mini').textContent = mini ? '展开 ▾' : '收起 ▴';
    localStorage.setItem('rpMini', mini ? '1' : '');
    requestAnimationFrame(() => dispatchEvent(new Event('resize')));
  };
  addEventListener('keydown', (e) => {                      // 示教时手在机械臂上：空格 / k 直接当按键用
    if (!S.recInfo?.teach.active || e.target.tagName === 'INPUT') return;
    const k = e.key === ' ' ? 'space' : e.key;
    if (['space', '1', '2', '3', 'k'].includes(k)) { e.preventDefault(); post('/api/teach/key?k=' + k).then(refreshTools); }
  });
  refreshTools();
  setInterval(refreshTools, 1000);
}

// ---------------------------------------------------------------------------
async function init() {
  const meta = await fetch('/api/meta').then((r) => r.json());
  S.meta = meta;
  S.mode = meta.mode;

  document.querySelectorAll('.seg button').forEach((b) =>
    b.classList.toggle('active', b.dataset.mode === meta.mode));

  $('k-mode').textContent = { real: '真机', sim: '仿真', twin: '数字孪生' }[meta.mode] || meta.mode;
  $('k-port').textContent = meta.serial_port || '—';

  buildJointTable();

  const order = meta.urdf.joint_order;
  const ranges = order.map((n) => {
    const j = Object.values(meta.urdf.joints).find((x) => x.name === n);
    return j ? [j.lower, j.upper] : [-3.2, 3.2];
  });

  S.arm = new ArmView($('arm-canvas'), meta.layout || {});
  await S.arm.build(meta.urdf);
  // 控制端没开（断力停放）时没有关节数据：先摆成折叠位，别让模型停在 URDF 零位上误导人
  S.arm.setJoints([0, 0.05, 0, 0.05, 0, -0.61, 0]);
  S.trace = new JointTrace($('trace-canvas'), { windowS: 30 });
  pollGraph();

  if (DEMO) window.demo.ready = true;
  pollCam('scene', $('scene-img'), $('scene-ph'), $('scene-badge'), $('scene-hud'));
  pollCam('wrist', $('wrist-img'), $('wrist-ph'), $('wrist-badge'), $('wrist-hud'));

  S.onState = (st) => {
    $('status-pill').className = 'status-pill ok';
    $('status-pill').innerHTML = '<i class="dot"></i><span>在线</span>';

    const src = st.mode === 'sim' ? st.sim : st.real;
    const joints = src?.joints || [];
    if (joints.length) {
      const qs = joints.map((j) => j.q);
      S.arm.setJoints(qs);
      if (src.gripper?.q != null) S.arm.setGripper(Math.max(0, (src.gripper.q - 5.40) / (15.80 - 5.40)) * 0.08);   // 电机读数 5.40 合 .. 15.80 开
      if (!S.replay) {
        const h = S.tracker.feed(null, src, armTcp);
        if (h !== S.hold) { S.hold = h; paintWorld(); }
        else if (h.held && performance.now() - lastHeldPaint > 160) { lastHeldPaint = performance.now(); paintWorld(); }
      }
      updateJointTable(joints, ranges);
      if (S.trace) {
        S.trace.push(S.replay ? S.replay.t0 + S.replay.traceT : performance.now() / 1000, qs);      // 回放时按录制里的时刻画，倍速再高曲线也不变形
        S.trace.draw();
      }
    } else {
      $('urdf-badge').textContent = src?.error ? '断力停放 / 离线' : '—';
      $('urdf-badge').className = 'badge';
    }
    if (st.mode === 'twin' && st.delta?.length) {
      const maxd = Math.max(...st.delta.map(Math.abs));
      $('urdf-badge').textContent = `偏差 ${(maxd * 180 / Math.PI).toFixed(1)}°`;
    }
  };
  subscribe('/api/state', (st) => { if (!S.replay) S.onState(st); });

  subscribe('/api/agent', (ev) => { S.liveEvents.push(ev); if (!S.replay) appendEvent(ev); });
  initTools();

  $('view-top').addEventListener('click', () => S.arm.view('top'));
  $('view-iso').addEventListener('click', () => S.arm.view('iso'));
  pollWorld();
}

document.querySelectorAll('.seg button').forEach((b) => {
  b.addEventListener('click', () => {
    const m = b.dataset.mode;
    if (m === S.mode) return;
    alert(`切换到「${m}」需要重启服务：\n\npython -m dashboard.server --mode ${m}`);
  });
});

init().catch((e) => {
  console.error(e);
  $('status-pill').className = 'status-pill bad';
  $('status-pill').innerHTML = '<i class="dot"></i><span>初始化失败</span>';
});

// —— 复看拿不准时的人工确认（r1task/real/judge.py 往 state/ask.json 挂问题）——
let askId = null;
async function pollAsk() {
  let q = {};
  try { q = await (await fetch('/api/ask')).json(); } catch (e) { /* 服务重启中 */ }
  const box = $('ask');
  if (!q.id) { box.hidden = true; askId = null; return; }
  askId = q.id;
  box.hidden = false;
  $('ask-text').textContent = q.question;
  $('ask-left').textContent = `${Math.max(0, Math.round(q.t + q.timeout_s - Date.now() / 1000))} 秒后自动按几何判定`;
  const l = (q.detail || {}).llm || {}, g = (q.detail || {}).geo || {};
  $('ask-detail').textContent = l.verdict ? `拿不准（把握 ${Math.round((l.confidence || 0) * 100)}%）：${l.seen || ''}` : (g.why || '');
}
async function sendAsk(ans) {
  if (!askId) return;
  await fetch(`/api/ask?id=${encodeURIComponent(askId)}&answer=${ans}`, { method: 'POST' });
  $('ask').hidden = true;
}
$('ask-ok').onclick = () => sendAsk('ok');
$('ask-fail').onclick = () => sendAsk('fail');
setInterval(pollAsk, 1000);

// —— 开始 / 停 / 一句话微调 ——
$('btn-run').onclick = async () => {
  if (!confirm('开始整理？机械臂会动起来。')) return;
  const r = await fetch('/api/agent/run', { method: 'POST' }).then((x) => x.json());
  if (!r.ok) alert(r.error || '没启动');
};
$('btn-stop').onclick = async () => { await fetch('/api/agent/stop', { method: 'POST' }); $('btn-stop').textContent = '做完这件就停 ✓'; };
$('btn-tune').onclick = () => { $('tune-modal').hidden = false; $('tune-text').focus(); };
$('tune-close').onclick = () => { $('tune-modal').hidden = true; };
$('tune-go').onclick = async () => {
  const text = $('tune-text').value.trim();
  if (!text) return;
  const out = $('tune-out');
  out.innerHTML = '<div class="ex">正在想……</div>';
  $('tune-apply').hidden = true;
  $('tune-go').disabled = true;
  const r = await fetch('/api/agent/tune', { method: 'POST', body: JSON.stringify({ instruction: text, backend: $('tune-backend').value }) })
    .then((x) => x.json()).catch((e) => ({ errors: [String(e)] }));
  $('tune-go').disabled = false;
  if (!r.diff) { out.innerHTML = `<div class="bad">${esc((r.errors || ['没拿到结果']).join('；'))}</div>`; return; }
  out.innerHTML = `<div class="ex">${esc(r.explain)}</div><code>${esc(r.diff.join('\n') || '（没有改动）')}</code>` +
    (r.errors?.length ? `<div class="bad">校验没过：${esc(r.errors.join('；'))}</div>` : `<div style="color:var(--muted);font-size:12px;margin-top:6px">${r.backend} · ${r.secs} s</div>`);
  $('tune-apply').hidden = !!r.errors?.length || !r.diff.length;
};
$('tune-apply').onclick = async () => {
  const r = await fetch('/api/agent/tune', { method: 'POST', body: JSON.stringify({ apply: true }) }).then((x) => x.json());
  $('tune-out').insertAdjacentHTML('beforeend', r.ok ? `<div class="ex" style="color:var(--s-ready);margin-top:10px">已采用，工作流 v${r.version}，下一轮生效</div>`
    : `<div class="bad">${esc((r.errors || []).join('；'))}</div>`);
  $('tune-apply').hidden = true;
};

// —— 自动录制开关（工作流 settings.auto_record）——
async function autoRec(on) {
  const r = await fetch('/api/rec/auto' + (on == null ? '' : `?on=${on ? 1 : 0}`), { method: 'POST' }).then((x) => x.json()).catch(() => null);
  if (!r) return;
  const b = $('btn-autorec');
  b.dataset.on = r.on ? 1 : 0;
  b.textContent = `自动录制 ${r.on ? '开' : '关'}`;
  b.style.opacity = r.on ? 1 : .55;
}
$('btn-autorec').onclick = () => autoRec($('btn-autorec').dataset.on !== '1');
autoRec();

// —— 实时跟踪状态（r1task.real.live）：记忆地图角标 ——
async function pollLive() {
  try {
    const l = await fetch('/api/live').then((r) => r.json());
    const stale = !l.t || Date.now() / 1000 - l.t > 3;
    S.live = stale ? null : l;
    if (!S.replay) {
      const b = $('map-badge');
      const upd = S.world?.t ? new Date(S.world.t * 1000).toLocaleTimeString('zh-CN', { hour12: false }) : '—';
      b.textContent = stale ? `跟踪未运行 · ${upd}` : l.on ? `实时跟踪 ${l.hz} Hz · ${upd}` : `跟踪暂停：${l.why} · ${upd}`;
      b.className = !stale && l.on ? 'badge live' : 'badge';
    }
  } catch { /* 下一轮 */ }
  setTimeout(pollLive, 1000);
}
pollLive();

// —— 思考链路：简化 / 详细 ——
function setTab(detail) {
  document.querySelector('.agent-card').classList.toggle('detail', detail);
  $('tab-simple').classList.toggle('on', !detail); $('tab-detail').classList.toggle('on', detail);
  localStorage.setItem('agentTab', detail ? 'detail' : 'simple');
  if (detail) { const l = $('agent-log'); l.scrollTop = l.scrollHeight; }
}
$('tab-simple').onclick = () => setTab(false);
$('tab-detail').onclick = () => setTab(true);
setTab(localStorage.getItem('agentTab') === 'detail');

// —— 相机画面亮度 / 对比度：实验台太暗又改不了灯光，就在显示端提亮（CSS filter，不改 frames/ 里的原始帧）——
const LUM0 = { b: 100, c: 100, s: 100 };
const LUM_DEF = { scene: { b: 140, c: 100, s: 100 }, wrist: { b: 125, c: 100, s: 100 } };      // 默认：全景 140%、腕部 125%（台面偏暗，11-26 定）
function applyLum(cam, v) {
  $(cam + '-img').style.filter = `brightness(${v.b}%) contrast(${v.c}%) saturate(${v.s}%)`;
  const pop = $(cam + '-lum');
  for (const r of pop.querySelectorAll('input')) { r.value = v[r.dataset.k]; r.nextElementSibling.textContent = v[r.dataset.k] + '%'; }
  document.querySelector(`.lum-btn[data-cam="${cam}"]`).classList.toggle('on', v.b !== 100 || v.c !== 100 || v.s !== 100);
  localStorage.setItem('lum2-' + cam, JSON.stringify(v));      // lum2：11-26 换了默认值（140 / 125），旧键里存的 100 不再沿用
}
// 自动：按当前帧的平均亮度把画面拉到中灰（约 118/255）
function autoLum(cam) {
  const im = $(cam + '-img');
  if (!im.naturalWidth) return null;
  const c = document.createElement('canvas'); c.width = 64; c.height = Math.max(1, Math.round(64 * im.naturalHeight / im.naturalWidth));
  const g = c.getContext('2d'); g.drawImage(im, 0, 0, c.width, c.height);
  const d = g.getImageData(0, 0, c.width, c.height).data;
  let sum = 0; for (let i = 0; i < d.length; i += 4) sum += 0.299 * d[i] + 0.587 * d[i + 1] + 0.114 * d[i + 2];
  const mean = sum / (d.length / 4);
  return Math.max(50, Math.min(300, Math.round(118 / Math.max(mean, 1) * 100 / 5) * 5));
}
for (const cam of ['scene', 'wrist']) {
  const pop = $(cam + '-lum'), btn = document.querySelector(`.lum-btn[data-cam="${cam}"]`);
  let v = { ...LUM_DEF[cam] };
  try { v = { ...LUM_DEF[cam], ...JSON.parse(localStorage.getItem('lum2-' + cam) || '{}') }; } catch { /* 坏值就用默认 */ }
  applyLum(cam, v);
  btn.onclick = (e) => { e.stopPropagation(); pop.hidden = !pop.hidden; };
  pop.onclick = (e) => e.stopPropagation();
  addEventListener('click', () => { pop.hidden = true; });
  pop.oninput = (e) => { if (e.target.dataset.k) { v[e.target.dataset.k] = +e.target.value; applyLum(cam, v); } };
  pop.querySelector('[data-act="reset"]').onclick = () => { v = { ...LUM_DEF[cam] }; applyLum(cam, v); };
  pop.querySelector('[data-act="auto"]').onclick = () => { const b = autoLum(cam); if (b) { v.b = b; applyLum(cam, v); } };
}

// —— 两路相机的格子按画面比例定（第三视角 16:9、腕部 4:3），不留黑边；右边两格（记忆地图 / URDF）用剩下的宽度 ——
let fitKey = '';
function fitVisual() {
  // 版面：上一行 第三视角（大）| 腕部相机，两张画面等高、按各自比例定宽，正好铺满这一行；下一行 记忆地图 | URDF
  const v = document.querySelector('.visual');
  if (!v) return;
  if (matchMedia('(max-width: 1020px)').matches) { v.style.gridTemplateColumns = v.style.gridTemplateRows = ''; return; }
  const ratio = (id, d) => { const im = $(id); return im && im.naturalWidth ? im.naturalWidth / im.naturalHeight : d; };
  const r1 = ratio('scene-img', 16 / 9), r2 = ratio('wrist-img', 4 / 3);
  const pad = (id) => { const c = $(id), b = c.querySelector('.vid'); return [c.offsetWidth - b.offsetWidth, c.offsetHeight - b.offsetHeight]; };
  const [cw1, ch1] = pad('card-scene'), [cw2] = pad('card-wrist');
  const gap = parseFloat(getComputedStyle(v).columnGap) || 0, W = v.clientWidth, H = v.clientHeight;
  // 两路画面都完整显示（不裁、不留黑边）：等高、各按自己的比例定宽，加起来正好铺满这一行 —— 这一行能多宽，画面就多大
  let h = (W - gap - cw1 - cw2) / (r1 + r2);
  h = Math.max(200, Math.min(h, (H - gap) * 0.64 - ch1));
  $('wrist-img').style.objectFit = 'contain';
  const cols = `${Math.round(h * r1 + cw1)}px minmax(0, 1fr)`, rows = `${Math.round(h + ch1)}px minmax(0, 1fr)`;
  if (cols + rows === fitKey) return;
  fitKey = cols + rows;
  v.style.gridTemplateColumns = cols;
  v.style.gridTemplateRows = rows;
  requestAnimationFrame(() => dispatchEvent(new Event('resize')));
}
addEventListener('resize', fitVisual);
for (const id of ['scene-img', 'wrist-img']) $(id).addEventListener('load', fitVisual);
fitVisual();

// —— 任务模块下拉：场景包列表来自 /api/packs（r1task/packs/ 下每个包一个任务）——
(async () => {
  const menu = $('task-menu'), btn = $('task-btn');
  const d = await fetch('/api/packs').then((x) => x.json()).catch(() => ({ packs: [], current: 'bathroom' }));
  const short = (t) => t.replace(/（.*?）/g, '');
  const cur = d.packs.find((p) => p.name === d.current);
  if (cur) $('task-name').textContent = short(cur.title);
  menu.innerHTML = '<div class="cap">任务模块</div>' + d.packs.map((p) =>
    `<div class="ti" data-name="${p.name}"><span class="ck">${p.name === d.current ? '✓' : ''}</span><b>${short(p.title)}</b><small>${p.file}</small></div>`).join('')
    + '<div class="hint">切换要整理的场景，每个场景有自己的物品和摆放要求。</div>';
  btn.onclick = (e) => { e.stopPropagation(); menu.hidden = !menu.hidden; };
  addEventListener('click', () => { menu.hidden = true; });
  menu.onclick = (e) => {
    const it = e.target.closest('.ti');
    if (it && it.dataset.name !== d.current) location.search = `?task=${it.dataset.name}`;
  };
})();
