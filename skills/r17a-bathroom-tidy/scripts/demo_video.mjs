// 把一条录制渲染成对外的视频：无头浏览器逐帧摆画面、截图，ffmpeg 合成 1920×1080 的 mp4。
//
//   node scripts/demo_video.mjs <录制名关键字> <输出.mp4> [选项]
//
//   --style film   拍摄版式（/film：深色底，全景大画面 + 腕部 / 俯视 + 任务面板 + 日志）。停顿剪掉，动作连起来播，
//                  右下角白色小字标倍速，没有片头片尾和其他字幕。看板「🎬 拍摄」里的「导出成片」走的就是这个。
//   --style demo   看板版式（/?demo=1：四格看板 + 片头片尾；默认）。停顿不剪，只是快进。
//   --views scene,wrist,top   film：放哪几路画面（1~3 路，第一路是左边的大画面）。录制里没有的那路自动去掉。
//   --bright scene:140,wrist:125   film：各路画面的亮度（%）
//   --tone scene:0.72,wrist:1   film：各路的伽马（<1 提亮中间调、白的不过曝）。素材本来就亮时用它代替 --bright（亮度是线性乘，白台面会爆）
//   --sat 1.08     film：饱和度
//   --align scene:0   film：画面放不下时横向保留哪边（0 = 只裁右边，全景默认；50 = 居中裁）
//   --speeds grip:1,hold:1.3,approach:1.6,move:2.6,still:3.5   各类动作之间的倍速比例（会再整体乘一个系数凑 --target）。
//                  拉开比例 = 想 / 等 / 空走更快、合爪松手这些细节更慢
//   --crop top:0.444,0.074,0.994,0.911   film：先裁出这一块再放大（占整幅的比例 x0,y0,x1,y1；多路用 ; 隔开，top:off = 不裁）。俯视默认就裁台面
//   --title 文字   film：任务面板上的标题（默认用任务自己的目标）
//   --lang en      film：英文版（面板、日志都是英文）
//   --target 45    成片总长（秒）：各段倍速一起调到正好这么长。film 默认 45；demo 不给就用基准倍速（约 105 秒）
//   --gamma 0.60,0.66   demo：两路相机画面的提亮程度（第三视角,腕部；越小越亮）
//   --plan         只打印时间表（各段多少秒、剪掉多少），不渲染
//   --shots 120,540   只在这几个时刻（录制里的秒）各截一张图，检查版面用；输出路径当目录
//   --jobs N       分 N 路并行渲染再无损拼起来（默认 4）
//   --json 文件    把进度写进这个文件（{state, progress} → {state: "done", file, seconds, mb}），网页轮询用
//   --port 8080    看板服务的端口     --fps 30
//
// 需要：看板服务在跑、google-chrome、ffmpeg。渲染要脱离会话跑（setsid nohup … &），不然会话一断就被杀。
import { spawn } from 'node:child_process';
import fs from 'node:fs';
import path from 'node:path';

const args = process.argv.slice(2);
const opt = (k, d) => { const i = args.indexOf('--' + k); return i < 0 ? d : (args[i + 1]?.startsWith('--') || args[i + 1] == null ? true : args[i + 1]); };
const [key, out] = args;
const PORT = +opt('port', 8080), FPS = +opt('fps', 30), BASE = `http://127.0.0.1:${PORT}`;
const FILM = opt('style', 'demo') === 'film';
const JSON_OUT = opt('json', null);
const report = (o) => { if (JSON_OUT && typeof JSON_OUT === 'string') fs.writeFileSync(JSON_OUT, JSON.stringify(o)); };
const fail = (msg) => { console.error(msg); report({ state: 'error', error: String(msg).slice(0, 200) }); process.exit(1); };
if (!key || !out) fail('用法：node scripts/demo_video.mjs <录制名关键字> <输出.mp4> [--style film] [--views scene,wrist] [--target 45] [--plan]');

// ---------------------------------------------------------------------------
// 时间表
// 先把每一行归类：grip 合爪 / 放下松手那几秒，hold 夹着东西，approach 动手前靠近，move 其余手臂在动，still 停着（看、想、等）。
// 各类的倍速 = 基准 × 系数^权重；--target 就是解这个系数。快慢之间按「离慢段越远越快」平滑过渡，不会突然跳速。
//   demo：停着的不剪，30× 快进；压缩时看和想压得最狠、合爪 / 松手压得最少。
//   film：停着超过 1 秒的直接剪掉（手臂和夹爪都没动，画面接得上）；剩下的动作段比例固定，抓放稍慢。
const SPEED = FILM ? { grip: 1, hold: 1.25, approach: 1.5, move: 1.8, still: 1.8 } : { grip: 3, hold: 4, approach: 7, move: 12, still: 30 };
for (const kv of String(opt('speeds', '') || '').split(',')) { const [k, v] = kv.split(':'); if (k in SPEED && +v > 0) SPEED[k] = +v; }
const WEIGHT = FILM ? { grip: 1, hold: 1, approach: 1, move: 1, still: 1 } : { grip: 0.7, hold: 0.9, approach: 1.0, move: 1.2, still: 1.4 };
const ZH = { grip: '合爪 / 松手', hold: '夹着', approach: '靠近', move: '移动', still: FILM ? '短停顿' : '看和想' };
const TAU = FILM ? 0.8 : 2.2;          // 过渡的快慢：离慢段每远 TAU 秒（基准倍速下），倍速最多涨 e 倍
const CUT_S = 1.0, KEEP_S = 0.35;      // film：停着超过 CUT_S 秒就剪，动作前后各留 KEEP_S 秒
const TARGET = +opt('target', FILM ? 45 : 0);
const sp = (k, mul) => SPEED[k] * mul ** WEIGHT[k];
// 片头片尾（秒 / 帧）：film 没有；demo 限时的短片用短一点的
const CARD = FILM ? null : TARGET && TARGET <= 70 ? { intro: 1.6, fadeOut: 12, pause: 0.5, fadeIn: 15, outro: 3.4 } : { intro: 2.4, fadeOut: 15, pause: 1.0, fadeIn: 18, outro: 4.5 };
const CARD_S = CARD ? CARD.intro + CARD.pause + CARD.outro + (CARD.fadeOut + CARD.fadeIn) / FPS : 0;

async function load() {
  const list = (await (await fetch(`${BASE}/api/rec`)).json()).list;
  const rec = list.find((r) => r.id.includes(key) || r.name.includes(key));
  if (!rec) throw new Error(`没有名字含「${key}」的录制`);
  const rows = await (await fetch(`${BASE}/api/rec/${encodeURIComponent(rec.id)}/data`)).json();
  const n = rows.length, T = rows.map((r) => r.t);
  const per = (s) => Math.max(1, Math.round(s * (n - 1) / T[n - 1]));          // s 秒是多少行（录制 10 Hz 或 15 Hz）
  const q = rows.map((r) => (r.real?.joints || []).map((j) => j.q)), gq = rows.map((r) => r.real?.gripper?.q);
  const back = per(0.5);
  const moving = T.map((_, i) => {
    const a = q[Math.max(0, i - back)], b = q[i], dt = Math.max(0.05, T[i] - T[Math.max(0, i - back)]);
    const arm = b.length && a.length ? Math.max(...b.map((v, k) => Math.abs(v - a[k]))) / dt > 0.02 : false;
    const g0 = gq[Math.max(0, i - back)], g1 = gq[i];
    return arm || (FILM && g0 != null && g1 != null && Math.abs(g1 - g0) / dt > 0.25);         // 夹爪在开合也算在动
  });
  // 夹爪命令：目标掉到合拢 = 开始抓；回到张开 = 松手
  const closes = [], opens = [];
  let shut = false;
  rows.forEach((r, i) => {
    const g = r.real?.gripper;
    if (!g?.on || g.target == null) return;
    const s = g.target < 10;
    if (s !== shut) { (s ? closes : opens).push(T[i]); shut = s; }
  });
  // 动手的那条事件（「X → 杯：夹…」「X：顶抓…」）= 开始靠近
  const starts = rows.flatMap((r) => (r.agent || []).filter((e) => e.kind === 'act' && e.stage === 'execute' && !e.text.startsWith('下一件')).map(() => r.t));
  const kind = T.map((t, i) => {
    for (let k = 0; k < closes.length; k++) {
      const c = closes[k], o = opens[k] ?? T[n - 1];
      if (t >= c && t <= c + 9) return 'grip';                        // 合爪
      if (t >= o - 5 && t <= o + 7) return 'grip';                    // 放下、松手
      if (t > c && t < o) return 'hold';
      const s = starts.filter((x) => x < c).pop();
      if (s != null && t >= Math.max(s, c - 35) && t < c) return moving[i] ? 'approach' : 'move';
    }
    return moving[i] ? 'move' : 'still';
  });
  // film：剪掉停顿。先把「在动」前后各扩 KEEP_S 秒，剩下连续停着超过 CUT_S 秒的整段去掉
  const keep = T.map(() => true);
  if (FILM) {
    const pad = per(KEEP_S), near = moving.map(() => false);
    moving.forEach((m, i) => { if (m) for (let k = Math.max(0, i - pad); k <= Math.min(n - 1, i + pad); k++) near[k] = true; });
    for (let i = 0; i < n;) {
      if (near[i]) { i++; continue; }
      let j = i; while (j < n && !near[j]) j++;
      if (T[Math.min(j, n - 1)] - T[i] >= CUT_S) for (let k = i; k < j; k++) keep[k] = false;
      i = j;
    }
    if (!keep.some(Boolean)) keep.fill(true);                       // 整条都没动（没接机械臂的测试录制）：不剪
    keep[n - 1] = true;                                             // 最后一行留着：成片停在收尾的画面上
  }
  return { rec, rows, T, kind, keep, closes, opens, per };
}

/** 各类倍速 × 系数之后的逐帧时间表。剪掉的行不占时间：在「留下的行连起来」的时间轴上每帧走 speed / FPS 秒。 */
function build(D, mul) {
  const idx = D.T.map((_, i) => i).filter((i) => D.keep[i]), n = idx.length;
  const vt = [0];                                                     // 留下的行连起来的时间轴
  for (let k = 1; k < n; k++) vt.push(vt[k - 1] + (idx[k] === idx[k - 1] + 1 ? D.T[idx[k]] - D.T[idx[k - 1]] : 0.05));
  const tau = TAU * mul, L = idx.map((i) => Math.log(sp(D.kind[i], mul)));
  for (let k = 1; k < n; k++) L[k] = Math.min(L[k], L[k - 1] + (vt[k] - vt[k - 1]) / tau);
  for (let k = n - 2; k >= 0; k--) L[k] = Math.min(L[k], L[k + 1] + (vt[k + 1] - vt[k]) / tau);
  const frames = [];
  let t = 0, k = 0;
  while (t < vt[n - 1]) {
    while (k < n - 1 && vt[k + 1] <= t) k++;
    const v = Math.exp(L[k]);
    frames.push({ i: idx[k], speed: v, kind: D.kind[idx[k]] });
    t += v / FPS;
  }
  frames.push({ i: idx[n - 1], speed: Math.exp(L[n - 1]), kind: D.kind[idx[n - 1]] });
  return frames;
}

let D;
try { D = await load(); } catch (e) { fail(e.message); }
let MUL = 1;
if (TARGET) {                          // 二分找系数：正片 + 片头片尾 = TARGET
  let lo = 0.2, hi = 200;
  for (let k = 0; k < 50; k++) { MUL = (lo + hi) / 2; if (build(D, MUL).length / FPS + CARD_S > TARGET) lo = MUL; else hi = MUL; }
}
const S = { ...D, frames: build(D, MUL) };
const TOTAL_S = S.frames.length / FPS + CARD_S;
const CUTS = S.keep.some((k) => !k);
{
  const sec = {}, dur = S.T.at(-1), kept = S.keep.filter(Boolean).length / S.keep.length * dur;
  for (const f of S.frames) sec[f.kind] = (sec[f.kind] || 0) + 1 / FPS;
  console.log(`录制 ${S.rec.name}：${dur.toFixed(0)} s` + (CUTS ? `，剪掉停顿 ${(dur - kept).toFixed(0)} s，留下动作 ${kept.toFixed(0)} s` : '')
    + ` → 成片 ${TOTAL_S.toFixed(1)} s` + (CARD ? `（正片 ${(S.frames.length / FPS).toFixed(1)} + 片头片尾 ${CARD_S.toFixed(1)}）` : '') + `；抓 ${S.closes.length} 次`);
  for (const k of Object.keys(SPEED)) if (sec[k]) console.log(`  ${sp(k, MUL).toFixed(1).padStart(5)}× ${ZH[k].padEnd(8)} ${sec[k].toFixed(1)} s`);
}
if (opt('plan', false)) process.exit(0);
/** 画面上的倍速字。film：右下角白色小字。 */
const label = (f) => (FILM ? JSON.stringify(`×${f.speed < 9.5 ? f.speed.toFixed(1).replace(/\.0$/, '') : Math.round(f.speed)}`) : f.speed.toFixed(2));

// ---------------------------------------------------------------------------
// 并行：自己起 N 个子进程各渲染一段（--part k/N），最后无损拼接
const JOBS = +opt('jobs', 4), PART = opt('part', null);
const PASS = ['style', 'views', 'bright', 'tone', 'sat', 'align', 'speeds', 'crop', 'title', 'lang', 'gamma', 'target', 'fps', 'port'].flatMap((k) => (opt(k, null) != null && opt(k, null) !== true ? ['--' + k, String(opt(k))] : []));
if (!PART && !opt('shots', null) && JOBS > 1) {
  report({ state: 'run', progress: 0 });
  const parts = Array.from({ length: JOBS }, (_, k) => `${out}.part${k + 1}.mp4`);
  const watch = setInterval(() => {
    const p = parts.map((f) => { try { return +fs.readFileSync(f + '.prog', 'utf8') || 0; } catch { return 0; } });
    report({ state: 'run', progress: +(p.reduce((a, b) => a + b, 0) / JOBS * 0.98).toFixed(3) });
  }, 1500);
  const codes = await Promise.all(parts.map((f, k) => new Promise((ok) => {
    spawn(process.execPath, [process.argv[1], key, f, ...PASS, '--part', `${k + 1}/${JOBS}`], { stdio: ['ignore', 'inherit', 'inherit'] }).on('close', ok);
  })));
  clearInterval(watch);
  if (codes.some((c) => c !== 0)) fail(`有分段渲染失败：${codes}`);
  const listFile = `${out}.parts.txt`;
  fs.writeFileSync(listFile, parts.map((f) => `file '${fs.realpathSync(f)}'`).join('\n'));
  await new Promise((ok) => spawn('ffmpeg', ['-y', '-hide_banner', '-loglevel', 'error', '-f', 'concat', '-safe', '0', '-i', listFile, '-c', 'copy', '-movflags', '+faststart', out], { stdio: 'inherit' }).on('close', ok));
  for (const f of [...parts, listFile]) fs.unlinkSync(f);
  for (const f of parts) fs.rmSync(f + '.prog', { force: true });
  const mb = +(fs.statSync(out).size / 1e6).toFixed(1);
  console.log(`完成：${out}（${TOTAL_S.toFixed(1)} s，${mb} MB）`);
  report({ state: 'done', file: path.basename(out), seconds: +TOTAL_S.toFixed(1), mb });
  process.exit(0);
}
const [PK, PN] = PART ? String(PART).split('/').map(Number) : [1, 1];
const F0 = Math.floor(S.frames.length * (PK - 1) / PN), F1 = Math.floor(S.frames.length * PK / PN);

// ---------------------------------------------------------------------------
// 无头浏览器
// 调试端口让 Chrome 自己挑空闲的（写在 DevToolsActivePort 里）：以前按分段号固定端口，两条片子同时渲染时会连到对方的浏览器上（11-26）
const PROFILE = `/tmp/demo_video_profile_${process.pid}`;
const chrome = spawn('google-chrome', ['--headless=new', '--no-sandbox', '--remote-debugging-port=0', '--window-size=1920,1080', '--hide-scrollbars',
  '--enable-unsafe-swiftshader', `--user-data-dir=${PROFILE}`, 'about:blank'], { stdio: 'ignore' });
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
const bye = (code) => { chrome.kill(); try { fs.rmSync(PROFILE, { recursive: true, force: true }); } catch { /* Chrome 还在写，留着也无妨 */ } process.exit(code); };
let DBG = 0;
for (let k = 0; k < 100 && !DBG; k++) { await sleep(150); try { DBG = +fs.readFileSync(`${PROFILE}/DevToolsActivePort`, 'utf8').split('\n')[0]; } catch { /* 还没起来 */ } }
if (!DBG) { console.error('Chrome 没起来'); bye(1); }
await sleep(300);
const tabs = await (await fetch(`http://127.0.0.1:${DBG}/json`)).json();
const ws = new WebSocket(tabs.find((t) => t.type === 'page').webSocketDebuggerUrl);
await new Promise((r) => { ws.onopen = r; });
let id = 0; const pend = {};
ws.onmessage = (m) => { const d = JSON.parse(m.data); if (d.id && pend[d.id]) { pend[d.id](d); delete pend[d.id]; }
  if (d.method === 'Runtime.exceptionThrown') console.error('页面报错：', JSON.stringify(d.params.exceptionDetails).slice(0, 400)); };
const send = (method, params = {}) => new Promise((r) => { const k = ++id; pend[k] = r; ws.send(JSON.stringify({ id: k, method, params })); });
const ev = async (expr) => { const r = await send('Runtime.evaluate', { expression: expr, awaitPromise: true, returnByValue: true });
  if (r.result?.exceptionDetails) throw new Error(JSON.stringify(r.result.exceptionDetails).slice(0, 400)); return r.result?.result?.value; };
const shot = async () => Buffer.from((await send('Page.captureScreenshot', { format: 'jpeg', quality: 95 })).result.data, 'base64');
await send('Runtime.enable'); await send('Page.enable');
await send('Emulation.setDeviceMetricsOverride', { width: 1920, height: 1080, deviceScaleFactor: 1, mobile: false });
const qs = (o) => Object.entries(o).filter(([, v]) => v != null && v !== true).map(([k, v]) => `&${k}=${encodeURIComponent(v)}`).join('');
await send('Page.navigate', { url: FILM ? `${BASE}/film?render=1${qs({ views: opt('views', null), bright: opt('bright', null), tone: opt('tone', null), sat: opt('sat', null), align: opt('align', null), crop: opt('crop', null), title: opt('title', null), lang: opt('lang', null) })}`
  : `${BASE}/?demo=1${qs({ gamma: opt('gamma', null) })}` });
for (let k = 0; k < 60 && !(await ev('!!window.demo?.ready')); k++) await sleep(500);
if (!(await ev(`demo.open(${JSON.stringify(S.rec.id)})`))) { console.error('页面里打不开这条录制'); bye(1); }
if (FILM) { if (PK === 1) console.log('  画面：', (await ev('demo.views()')).join(' + ')); } else await ev(`demo.cam([-0.17, 0, 0.13], [0.66, -0.60, 0.52])`);
await sleep(1500);

const frameUrl = (cam, n) => `/api/rec/${encodeURIComponent(S.rec.id)}/frame/${cam}/${n}.jpg`;
const lastCam = (cam, upto) => { for (let i = upto; i >= 0; i--) if (S.rows[i][cam] != null) return S.rows[i][cam]; return 0; };
const dur = S.T.at(-1), done = (S.rows.findLast((r) => r.world)?.world.plan || []).filter((p) => p.status === 'done').length;
const total = (S.rows.findLast((r) => r.world)?.world.plan || []).length;
const INTRO = `<img class="dm-logo" src="./unitree_logo.svg"><h1>洗漱台自主整理</h1><p>单臂机器人 · 只靠手腕上的一个相机 · 自己看、自己想、自己动手</p><p class="small">真机实拍 · 变速播放</p>`;
const OUTRO = `<h1>${done} / ${total} 件，全部归位</h1>
  <div class="ba"><figure><img src="${frameUrl('scene', lastCam('scene', S.per(3)))}"><figcaption>整理前</figcaption></figure>
  <figure><img src="${frameUrl('scene', lastCam('scene', S.rows.length - 1))}"><figcaption>整理后</figcaption></figure></div>
  <div class="stats"><div><b>${Math.floor(dur / 60)} 分 ${Math.round(dur % 60)} 秒</b><span>实际用时</span></div><div><b>${S.closes.length} 次</b><span>抓取</span></div><div><b>${done} / ${total}</b><span>完成</span></div></div>
  <p class="small">真机实拍 · 本片为变速播放</p>`;

const shots = opt('shots', null);
if (shots) {
  fs.mkdirSync(out, { recursive: true });
  if (CARD) { await ev(`demo.card(${JSON.stringify(INTRO)}, 1)`); fs.writeFileSync(`${out}/intro.jpg`, await shot()); await ev(`demo.card(null, 0)`); }
  for (const t of String(shots).split(',').map(Number)) {
    const i = S.T.findIndex((x) => x >= t);
    await ev(`demo.step(${i}, ${label(S.frames.find((f) => f.i >= i) || S.frames.at(-1))})`);
    await sleep(300);
    fs.writeFileSync(`${out}/t${t}.jpg`, await shot());
  }
  if (CARD) { await ev(`demo.card(${JSON.stringify(OUTRO)}, 1)`); await sleep(500); fs.writeFileSync(`${out}/outro.jpg`, await shot()); }
  console.log('截图在', out);
  bye(0);
}

// ---------------------------------------------------------------------------
// 渲染：（片头 →）正片（→ 片尾），逐帧截图送进 ffmpeg
const ff = spawn('ffmpeg', ['-y', '-hide_banner', '-loglevel', 'error', '-f', 'image2pipe', '-framerate', String(FPS), '-c:v', 'mjpeg', '-i', '-',
  '-c:v', 'libx264', '-preset', 'slow', '-crf', '17', '-pix_fmt', 'yuv420p', '-g', String(FPS * 2), '-movflags', '+faststart', out], { stdio: ['pipe', 'inherit', 'inherit'] });
const put = async (buf) => { if (!ff.stdin.write(buf)) await new Promise((r) => ff.stdin.once('drain', r)); };
const ease = (x) => x * x * (3 - 2 * x);
let nOut = 0;
const emit = async (times = 1) => { const b = await shot(); for (let k = 0; k < times; k++) { await put(b); nOut++; } };
const prog = (x) => { if (PART) fs.writeFileSync(out + '.prog', String(x)); else report({ state: 'run', progress: +(x * 0.98).toFixed(3) }); };

if (PK === 1 && CARD) {
  await ev(`demo.step(0, ${label(S.frames[0])})`);
  await ev(`demo.card(${JSON.stringify(INTRO)}, 1)`);
  await emit(Math.round(FPS * CARD.intro));
  for (let k = 1; k <= CARD.fadeOut; k++) { await ev(`demo.card(null, ${1 - ease(k / CARD.fadeOut)})`); await emit(); }
} else if (PK > 1 && !FILM) {
  // demo 从中间开始的分段：先把前 30 s 不截图地走一遍，轨迹图和连续渲染时一样（film 的面板只看当前状态，不用）
  const i0 = S.frames[F0].i;
  for (let i = Math.max(0, i0 - S.per(30)); i < i0; i += 2) await ev(`demo.step(${i}, ${label(S.frames[F0])})`);
}
const t0 = Date.now();
for (let k = F0; k < F1; k++) {
  const f = S.frames[k];
  await ev(`demo.step(${f.i}, ${label(f)})`);
  await emit();
  if ((k - F0) % 30 === 0) prog((k - F0) / (F1 - F0));
  if ((k - F0) % 150 === 0) console.log(`  [${PK}/${PN}] ${k - F0} / ${F1 - F0} 帧 · 录制里 ${S.T[f.i].toFixed(0)} s · 已用 ${((Date.now() - t0) / 1000).toFixed(0)} s`);
}
if (PK === PN && CARD) {
  await emit(Math.round(FPS * CARD.pause));
  for (let k = 1; k <= CARD.fadeIn; k++) { await ev(`demo.card(${JSON.stringify(OUTRO)}, ${ease(k / CARD.fadeIn)})`); await emit(); }
  await emit(Math.round(FPS * CARD.outro));
}
ff.stdin.end();
await new Promise((r) => ff.on('close', r));
prog(1);
const mb = +(fs.statSync(out).size / 1e6).toFixed(1);
console.log(`完成：${out}（${(nOut / FPS).toFixed(1)} s，${mb} MB）`);
if (!PART) report({ state: 'done', file: path.basename(out), seconds: +(nOut / FPS).toFixed(1), mb });
bye(0);
