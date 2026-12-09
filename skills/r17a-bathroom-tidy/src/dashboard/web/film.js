/**
 * 拍摄模式（/film）：对外视频的版式。
 *   实时：直接开这个页面 —— 各路相机、任务面板、日志都是现在的；顶上的控制条选画面、调亮度、录制、导出成片。
 *   渲染：scripts/demo_video.mjs 开 /film?render=1&views=scene,wrist，用 window.demo 逐帧摆一条录制、截图合成 mp4。
 * 画面可选 1~3 路（scene 全景 / wrist 腕部 / top 俯视），排在最前的是左边的大画面。
 * ?lang=en：英文版（面板、日志都换成英文，说法见 plain_en.js）。
 */
import { plainText } from './plain.js';
import { toEnglish, ITEM_EN, ACTION_EN } from './plain_en.js';

const $ = (id) => document.getElementById(id);
const Q = new URLSearchParams(location.search);
const RENDER = Q.has('render');
const EN = Q.get('lang') === 'en';
const CAMS = ['scene', 'wrist', 'top'];
const post = (url) => fetch(url, { method: 'POST' }).then((r) => r.json()).catch(() => ({}));

const CFG = { views: ['scene', 'wrist'], bright: { scene: 140, wrist: 125, top: 125 }, tone: {}, sat: 1, align: {}, target: 45, on: false, title: '', crop: {} };
// tone[路] = 伽马（<1 提亮中间调、白的不会过曝；1 = 不动）。亮度是线性乘，白台面一乘就爆，素材本来就亮时用伽马、亮度留 100（11-30 ep78）
// 裁切：crop[路] = [x0, y0, x1, y1]（占整幅画面的比例）。俯视默认只要台面那一块（11-26 操作者截图定的：1280×720 里 x 568–1272、y 53–656）
const CROP_DEF = { top: [0.444, 0.074, 0.994, 0.911] };
// 画面放不下时裁哪边：align[路] = 横向保留位置（0 = 左边全留、只裁右边；50 = 两边各裁一半；100 = 只裁左边）。
// 全景的机械臂底座在最左边，居中裁会把它切掉（11-30 操作者指出），所以只裁右边的墙
const ALIGN_DEF = { scene: 0 };
const M = { world: null, goal: '', stage: null, events: [], speed: '×1' };

// ---------------------------------------------------------------------------
// 版面
const BOX = {   // [left, top, width, height]
  main: [12, 12, 1090, 758], side: [1118, 12, 790, 444],
  // 三路：右上两格并排，俯视占宽的那格（455×390，宽高比 1.17 = 裁出来的台面那块，放大后不再被裁），腕部窄格只裁两边；
  // 任务面板在下面，日志仍然通栏
  pairL: [1118, 12, 323, 390], pairR: [1453, 12, 455, 390], pairL2: [1118, 12, 389, 390], pairR2: [1519, 12, 389, 390], taskPair: [1118, 414, 790, 356],
  taskMid: [1118, 472, 790, 298], taskTall: [1118, 12, 790, 758], logFull: [12, 782, 1896, 286],
};
const place = (el, b) => { el.hidden = false; Object.assign(el.style, { left: b[0] + 'px', top: b[1] + 'px', width: b[2] + 'px', height: b[3] + 'px' }); };
function layout() {
  const v = CFG.views.filter((c) => CAMS.includes(c)).slice(0, 3);
  for (const c of CAMS) { $('v-' + c).hidden = true; $('v-' + c).classList.remove('small'); }
  let order = v, slots = ['main', 'side'];
  if (v.length >= 3) {
    // 俯视不是大画面时放右边宽格；否则两格一样宽
    const rest = v.slice(1), wide = rest.includes('top') ? 'top' : null;
    order = wide ? [v[0], ...rest.filter((c) => c !== wide), wide] : v;
    slots = wide ? ['main', 'pairL', 'pairR'] : ['main', 'pairL2', 'pairR2'];
  }
  order.forEach((c, k) => { place($('v-' + c), BOX[slots[k]]); $('v-' + c).classList.toggle('small', k > 0); });
  const task = $('task'), log = $('log');
  place(task, BOX[v.length >= 3 ? 'taskPair' : v.length === 2 ? 'taskMid' : 'taskTall']);
  task.classList.toggle('tall', v.length < 2);
  task.classList.toggle('mid', v.length >= 3);
  place(log, BOX.logFull);
  for (const c of CAMS) {
    const im = $('v-' + c).querySelector('img'), k = CFG.crop[c];
    const g = +CFG.tone[c] || 1;
    if (g !== 1) toneFilter(c, g);
    im.style.filter = `${g !== 1 ? `url(#tone-${c}) ` : ''}brightness(${CFG.bright[c] ?? 100}%)${CFG.sat !== 1 ? ` saturate(${CFG.sat})` : ''}`;
    im.style.objectPosition = CFG.align[c] != null ? `${CFG.align[c]}% 50%` : '';
    // 先裁出这一块，再按格子铺满（cover）：object-view-box 把这块当成整幅画面
    im.style.objectViewBox = k ? `inset(${(k[1] * 100).toFixed(2)}% ${((1 - k[2]) * 100).toFixed(2)}% ${((1 - k[3]) * 100).toFixed(2)}% ${(k[0] * 100).toFixed(2)}%)` : '';
  }
}
/** 一路画面的伽马曲线（SVG 滤镜，CSS 里用 url(#tone-路) 引用）。 */
function toneFilter(c, g) {
  let svg = $('tone-svg');
  if (!svg) {
    svg = document.createElementNS('http://www.w3.org/2000/svg', 'svg');
    svg.id = 'tone-svg'; svg.setAttribute('width', 0); svg.setAttribute('height', 0); svg.style.position = 'absolute';
    document.body.append(svg);
  }
  const f = ['R', 'G', 'B'].map((k) => `<feFunc${k} type="gamma" amplitude="1" offset="0" exponent="${g}"/>`).join('');
  svg.querySelector(`#tone-${c}`)?.remove();
  svg.insertAdjacentHTML('beforeend', `<filter id="tone-${c}" color-interpolation-filters="sRGB"><feComponentTransfer>${f}</feComponentTransfer></filter>`);
}
function fit() {
  const st = $('stage');
  if (RENDER) { st.style.transform = ''; return; }
  const k = Math.min(innerWidth / 1920, innerHeight / 1080);
  st.style.transform = `translate(${(innerWidth - 1920 * k) / 2}px, ${(innerHeight - 1080 * k) / 2}px) scale(${k})`;
}
addEventListener('resize', fit);

// ---------------------------------------------------------------------------
// 任务面板 + 日志
const STEP_OF = { explore: 'see', inspect: 'see', reason: 'plan', execute: 'act', verify: 'check' };
const STEP_ZH = EN ? { see: 'Perceive', plan: 'Plan', act: 'Execute', check: 'Verify' } : { see: '识别', plan: '规划', act: '执行', check: '确认' };
const STEP_AT = { see: 0.2, plan: 0.45, act: 0.75, check: 0.92 };
const TAG = EN ? { think: 'Think', act: 'Act', observe: 'Observe', done: 'Done', error: 'Error', info: 'Info', stage: 'Stage' }
  : { think: '思考', act: '动作', observe: '观察', done: '完成', error: '异常', info: '提示', stage: '阶段' };
const esc = (t) => String(t ?? '').replace(/[&<>"]/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' }[c]));
/** 深色底上看得清的物品颜色：太暗的（黑牙刷）提成浅灰。 */
function tint(hex) {
  const n = parseInt((hex || '#999999').slice(1), 16), r = n >> 16, g = (n >> 8) & 255, b = n & 255;
  return 0.299 * r + 0.587 * g + 0.114 * b < 90 ? '#c9ced6' : hex;
}

function renderTask() {
  const w = M.world || {}, plan = w.plan || [], mem = w.memory || {};
  const name = (k) => (EN ? ITEM_EN[k] : mem[k]?.zh) || k;
  if (w.goal && !/^整理结束|完成$|没成$/.test(w.goal)) M.goal = w.goal;
  $('t-goal').textContent = CFG.title || (EN ? 'Tidy the bathroom counter' : M.goal || '整理洗漱台');
  const done = plan.filter((p) => p.status === 'done').length, doing = plan.find((p) => p.status === 'doing');
  const step = STEP_OF[M.stage] || null;
  const item = $('t-item');
  if (doing) {
    item.textContent = name(doing.item); item.style.color = tint(mem[doing.item]?.color);
    $('t-doing').textContent = EN ? `Now: ${step ? STEP_ZH[step] + ' · ' : ''}${ACTION_EN[doing.action] || ''}` : `正在：${step ? STEP_ZH[step] + ' · ' : ''}${doing.action || ''}`;
  } else {
    // 每件都有结果了（成 / 没成）= 这一轮结束；有没成的就照实写几件没完成，不能显示成「准备中」
    const failed = plan.filter((p) => p.status === 'failed').length, all = plan.length && done === plan.length, over = plan.length && done + failed === plan.length;
    item.textContent = EN ? (all ? 'All done' : over ? 'Finished' : plan.length ? 'Preparing' : 'Standby') : all ? '全部完成' : over ? '整理结束' : plan.length ? '准备中' : '待命';
    item.style.color = all ? 'var(--green)' : over ? 'var(--fg)' : 'var(--dim)';
    $('t-doing').textContent = !plan.length ? '' : EN ? (all ? 'Every item is back in place' : over ? `${failed} not completed` : 'Now: finding the items on the counter')
      : all ? '每件东西都回到了原位' : over ? `${failed} 件没有完成` : '正在：识别台面上的物品';
  }
  $('t-count').textContent = plan.length ? (EN ? `Done ${done} / ${plan.length}` : `已完成 ${done} / ${plan.length}`) : '';
  const ended = plan.length > 0 && plan.every((p) => p.status === 'done' || p.status === 'failed');
  for (const s of $('steps').children) s.classList.toggle('on', s.dataset.s === step && plan.length > 0 && !ended);
  $('items').innerHTML = plan.map((p) => {
    const st = p.status === 'done' ? 'done' : p.status === 'doing' ? 'doing' : p.status === 'failed' ? 'failed' : 'todo';
    const frac = st === 'done' || st === 'failed' ? 1 : st === 'doing' ? (STEP_AT[step] ?? 0.1) : 0;
    const txt = EN ? (st === 'done' ? 'In place' : st === 'doing' ? `${step ? STEP_ZH[step] : 'In progress'}` : st === 'failed' ? 'Not done' : 'Pending')
      : st === 'done' ? '已归位' : st === 'doing' ? `进行中${step ? ' · ' + STEP_ZH[step] : ''}` : st === 'failed' ? '未完成' : '待处理';
    return `<div class="row ${st}"><i class="dot" style="background:${tint(mem[p.item]?.color)}"></i><span class="nm">${esc(name(p.item))}</span>`
      + `<div class="bar"><i style="width:${Math.round(frac * 100)}%"></i></div><span class="st">${txt}</span></div>`;
  }).join('');
}

function renderLog() {
  $('rows').innerHTML = M.events.slice(-7).map((e) =>
    `<div class="r"><time>${new Date(e.t * 1000).toLocaleTimeString(EN ? 'en-GB' : 'zh-CN', { hour12: false })}</time><i>▶</i><span>${EN ? `[${TAG[e.kind] || 'Log'}] ` : `【${TAG[e.kind] || '记录'}】`}${esc(e.text)}</span></div>`).join('');
}

/** 收一条事件（原始的）。返回这条有没有改动画面。 */
function feed(ev) {
  let changed = false;
  if (ev.stage && STEP_OF[ev.stage] && ev.stage !== M.stage) { M.stage = ev.stage; changed = true; }
  let text = plainText(ev);
  if (EN && text) text = toEnglish(text);
  if (text == null || !text.trim()) return changed;
  const last = M.events[M.events.length - 1];
  if (last && last.text === text) return changed;
  M.events.push({ t: ev.t || Date.now() / 1000, kind: (ev.kind || 'info').toLowerCase(), text });
  if (M.events.length > 60) M.events.splice(0, M.events.length - 60);
  return true;
}
const renderAll = () => { renderTask(); renderLog(); $('speed').textContent = M.speed; };

// ---------------------------------------------------------------------------
// 渲染接口（scripts/demo_video.mjs 用）
const R = { id: null, start: 0, rows: null, i: -1, last: {}, shown: {} };
window.demo = {
  ready: false,
  /** 打开一条录制。views 里这条录制没有画面的那几路自动去掉。返回行数。 */
  async open(key) {
    const d = await fetch('/api/rec').then((r) => r.json());
    const rec = d.list.find((r) => r.id.includes(key) || r.name.includes(key));
    if (!rec) return 0;
    R.rows = await fetch(`/api/rec/${encodeURIComponent(rec.id)}/data`).then((r) => r.json());
    R.id = rec.id; R.start = rec.start || 0; R.i = -1; R.last = {}; R.shown = {};
    const has = (c) => R.rows.some((r) => r[c] != null);
    CFG.views = CFG.views.filter(has);
    if (!CFG.views.length) CFG.views = CAMS.filter(has).slice(0, 2);
    layout();
    for (const c of CAMS) $('v-' + c).querySelector('.off').hidden = true;
    return R.rows.length;
  },
  views: () => CFG.views,
  /** 摆到第 i 行；label = 右下角的倍速字。画面都解码、排版完再返回。 */
  async step(i, label) {
    if (i < R.i) { R.i = -1; R.last = {}; M.world = null; M.stage = null; M.events = []; M.goal = ''; }
    for (let k = R.i + 1; k <= i; k++) {
      const r = R.rows[k];
      for (const ev of r.agent || []) feed(ev);
      // 开录时世界模型里可能还留着上一轮的结果（全部完成）：这一轮自己发布之前不用它，不然片子一开头就显示「全部完成」
      const stale = r.world && r.world.t < R.start && !(r.world.plan || []).some((p) => p.status === 'todo' || p.status === 'doing');
      if (r.world && !stale) M.world = r.world;
      for (const c of CAMS) if (r[c] != null) R.last[c] = r[c];
    }
    R.i = i;
    if (label != null) M.speed = label;
    renderAll();
    await Promise.all(CFG.views.map(async (c) => {
      const im = $('v-' + c).querySelector('img'), n = R.last[c];
      if (n == null) return;
      if (R.shown[c] !== n) { R.shown[c] = n; im.src = `/api/rec/${encodeURIComponent(R.id)}/frame/${c}/${n}.jpg`; }
      if (!im.complete) await new Promise((ok) => { im.onload = im.onerror = ok; });
      await im.decode?.().catch(() => {});
    }));
    await new Promise((ok) => requestAnimationFrame(() => requestAnimationFrame(ok)));
  },
  async card() { /* 这个版式没有片头片尾 */ },
};

// ---------------------------------------------------------------------------
// 实时
const ZH = { scene: '全景', wrist: '腕部', top: '俯视' };
const camOk = { scene: false, wrist: false, top: false };          // 各路相机现在有没有画面（不管这一路有没有显示）
async function pollCams() {
  try { Object.assign(camOk, (await fetch('/api/film').then((r) => r.json())).cams || {}); } catch { /* 下一轮 */ }
  setTimeout(pollCams, 1500);
}
function liveCam(c) {
  const box = $('v-' + c), im = box.querySelector('img'), off = box.querySelector('.off');
  let miss = 0;
  const tick = () => {
    if (box.hidden) { setTimeout(tick, 600); return; }
    const url = `/frames/${c}.jpg?t=${Date.now()}`, probe = new Image();
    probe.onload = () => { im.src = url; off.hidden = true; miss = 0; setTimeout(tick, 110); };
    probe.onerror = () => { if (++miss > 3) off.hidden = false; setTimeout(tick, miss > 3 ? 1500 : 200); };
    probe.src = url;
  };
  tick();
}
async function liveWorld() {
  try { const w = await fetch('/api/world').then((r) => r.json()); if (w && w.plan) { M.world = w; renderTask(); } } catch { /* 下一轮 */ }
  setTimeout(liveWorld, 500);
}

const saveCfg = () => post(`/api/film?views=${CFG.views.join(',')}&target=${CFG.target}&bright=${CAMS.map((c) => `${c}:${CFG.bright[c]}`).join(',')}`);
function controls() {
  const ctl = $('ctl');
  ctl.hidden = false;
  let idle; const wake = () => { ctl.classList.remove('idle'); clearTimeout(idle); idle = setTimeout(() => ctl.classList.add('idle'), 5000); };
  addEventListener('mousemove', wake); wake();
  for (const cb of ctl.querySelectorAll('[data-view]')) {
    cb.checked = CFG.views.includes(cb.dataset.view);
    cb.onchange = () => {
      const v = CAMS.filter((c) => ctl.querySelector(`[data-view="${c}"]`).checked);
      if (!v.length) { cb.checked = true; return; }
      CFG.views = v; layout(); saveCfg();
    };
  }
  for (const nb of ctl.querySelectorAll('[data-bright]')) {
    nb.value = CFG.bright[nb.dataset.bright];
    nb.onchange = () => { CFG.bright[nb.dataset.bright] = Math.max(50, Math.min(300, +nb.value || 100)); layout(); saveCfg(); };
  }
  $('c-swap').onclick = async () => { await post('/api/cams/swap'); $('c-msg').textContent = '两路画面对调中，约 3 秒…'; setTimeout(() => { $('c-msg').textContent = ''; }, 4000); };
  const hifi = $('c-hifi'), paintHifi = () => { hifi.classList.toggle('on', CFG.on); hifi.textContent = CFG.on ? '高帧率录制 开' : '高帧率录制 关'; };
  paintHifi();
  hifi.onclick = async () => { CFG.on = !!(await post(`/api/film?on=${CFG.on ? 0 : 1}`)).on; paintHifi(); };
  $('c-target').value = CFG.target;
  $('c-target').onchange = () => { CFG.target = Math.max(15, Math.min(180, +$('c-target').value || 45)); saveCfg(); };

  let listKey = '', exporting = null;
  const poll = async () => {
    const d = await fetch('/api/rec').then((r) => r.json()).catch(() => null);
    if (d) {
      const rec = $('c-rec'), on = d.status.active;
      rec.classList.toggle('rec', on);
      rec.textContent = on ? `■ 停止 ${Math.round(d.status.seconds || 0)}s` : '● 录制';
      rec.onclick = async () => {
        if (on) { await post('/api/rec/stop'); poll(); return; }
        // 三路都要录全：有相机没画面就先问一句，别录完才发现少一路
        const off = CAMS.filter((c) => !camOk[c]);
        if (off.length && !confirm(`${off.map((c) => ZH[c]).join('、')}相机现在没有画面，这条录制里会缺这${off.length > 1 ? '几' : '一'}路。\n\n先去检查相机（点「取消」），还是照样开始录（点「确定」）？`)) return;
        await post('/api/rec/start?name=' + encodeURIComponent('拍摄')); poll();
      };
      // 每路相机的状态：没录时 = 现在有没有画面；录制时 = 这一路录了多少帧，停了进帧的标红
      const fr = d.status.frames || {}, bad = on ? (d.status.stalled || []) : CAMS.filter((c) => !camOk[c]);
      $('c-cams').innerHTML = CAMS.map((c) => `<i class="${bad.includes(c) ? 'bad' : ''}">${ZH[c]} ${bad.includes(c) ? '✗' : '✓'}${on ? ' ' + (fr[c] ?? 0) : ''}</i>`).join('');
      $('ctl').classList.toggle('alarm', on && bad.length > 0);
      const key = d.list.map((r) => r.id + (r.seconds || '')).join();
      if (key !== listKey) {
        listKey = key;
        const sel = $('c-list'), cur = sel.value;
        sel.innerHTML = d.list.slice(0, 40).map((r) => `<option value="${esc(r.id)}">${esc(r.name)} · ${new Date(r.start * 1000).toLocaleString('zh-CN', { hour12: false, month: 'numeric', day: 'numeric', hour: '2-digit', minute: '2-digit' })} · ${Math.round(r.seconds || 0)}s${(r.fps || 5) > 5 ? ' · 高帧率' : ''}</option>`).join('');
        if (cur && [...sel.options].some((o) => o.value === cur)) sel.value = cur;
      }
    }
    if (exporting) {
      const st = await fetch(`/api/rec/${encodeURIComponent(exporting)}/film`).then((r) => r.json()).catch(() => ({}));
      if (st.state === 'done') {
        $('c-msg').textContent = `成片 ${st.seconds} 秒 · ${st.mb} MB`;
        const a = $('c-dl'); a.hidden = false; a.href = `/api/rec/${encodeURIComponent(exporting)}/video/${encodeURIComponent(st.file)}`; a.textContent = '下载 mp4';
        exporting = null;
      } else if (st.state === 'error') { $('c-msg').textContent = '导出失败：' + (st.error || ''); exporting = null; }
      else $('c-msg').textContent = `导出中 ${Math.round((st.progress || 0) * 100)}%`;
    }
    setTimeout(poll, 1500);
  };
  poll();
  $('c-export').onclick = async () => {
    const id = $('c-list').value;
    if (!id) return;
    $('c-dl').hidden = true;
    const r = await post(`/api/film/export?id=${encodeURIComponent(id)}&views=${CFG.views.join(',')}&target=${CFG.target}`);
    if (r.ok) { exporting = id; $('c-msg').textContent = '导出中 0%'; } else $('c-msg').textContent = r.error || '导出失败';
  };
}

/** 英文版：页面上写死的那些字换成英文。 */
function english() {
  document.documentElement.lang = 'en';
  document.body.classList.add('en');
  const CAM = { scene: 'Overview camera', wrist: 'Wrist camera', top: 'Overhead camera' };
  for (const c of CAMS) { $('v-' + c).querySelector('.chip').textContent = CAM[c]; $('v-' + c).querySelector('.off').textContent = CAM[c] + ' · no image'; }
  for (const s of $('steps').children) s.textContent = STEP_ZH[s.dataset.s];
  document.querySelector('#task .ttl small').textContent = 'Task';
  document.querySelector('#log .head b').textContent = 'AGENT / TASK PROGRESS';
  document.querySelector('#log .head span').textContent = 'Action log';
}

// ---------------------------------------------------------------------------
(async () => {
  try { Object.assign(CFG, await fetch('/api/film').then((r) => r.json())); } catch { /* 用默认 */ }
  CFG.bright = { scene: 140, wrist: 125, top: 125, ...(CFG.bright || {}) };
  CFG.crop = { ...CROP_DEF, ...(CFG.crop || {}) };
  // ?crop=top:0.44,0.07,0.99,0.91 改裁切；?crop=top:off 不裁
  for (const kv of (Q.get('crop') || '').split(';')) {
    const [c, v] = kv.split(':');
    if (!CAMS.includes(c)) continue;
    const k = (v || '').split(',').map(Number);
    if (v === 'off') delete CFG.crop[c]; else if (k.length === 4 && k.every((x) => x >= 0 && x <= 1) && k[2] > k[0] && k[3] > k[1]) CFG.crop[c] = k;
  }
  const qv = (Q.get('views') || '').split(',').filter((c) => CAMS.includes(c));
  if (qv.length) CFG.views = qv;
  for (const kv of (Q.get('bright') || '').split(',')) { const [c, v] = kv.split(':'); if (CAMS.includes(c) && +v > 0) CFG.bright[c] = +v; }
  CFG.tone = { ...(CFG.tone || {}) };
  CFG.align = { ...ALIGN_DEF, ...(CFG.align || {}) };
  for (const kv of (Q.get('align') || '').split(',')) { const [c, v] = kv.split(':'); if (CAMS.includes(c) && v !== '' && +v >= 0 && +v <= 100) CFG.align[c] = +v; }
  for (const kv of (Q.get('tone') || '').split(',')) { const [c, v] = kv.split(':'); if (CAMS.includes(c) && +v > 0) CFG.tone[c] = +v; }
  if (+Q.get('sat') > 0) CFG.sat = +Q.get('sat');
  if (Q.get('title')) CFG.title = Q.get('title');
  if (EN) english();
  layout(); fit(); renderAll();
  if (RENDER) { window.demo.ready = true; return; }
  for (const c of CAMS) liveCam(c);
  pollCams();
  liveWorld();
  const es = new EventSource('/api/agent');
  es.onmessage = (m) => { try { if (feed(JSON.parse(m.data))) { renderLog(); renderTask(); } } catch { /* 丢坏帧 */ } };
  controls();
})();
