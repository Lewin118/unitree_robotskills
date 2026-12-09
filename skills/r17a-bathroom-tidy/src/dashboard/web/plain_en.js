/** 拍摄模式的英文版（/film?lang=en）：把 plain.js 的中文说法翻成英文。
 *  按句式翻；复看结论里模型自己写的那句只认 SEEN 里有的，没有就只留「✓ 成了」。认不出的整条不显示，英文片里不能漏中文。 */

export const ITEM_EN = {
  handwash: 'Hand wash', cup_green: 'Green cup', cup_pink: 'Pink cup', brush_black: 'Black toothbrush',
  brush_cream: 'Cream toothbrush', toothpaste: 'Toothpaste', cleanser: 'Facial cleanser',
};
const NAME = { 洗手液: 'Hand wash', 绿杯: 'Green cup', 粉杯: 'Pink cup', 黑牙刷: 'Black toothbrush', 米色牙刷: 'Cream toothbrush', 牙膏: 'Toothpaste', 洗面奶: 'Facial cleanser' };
export const ACTION_EN = { 放进杯子: 'put into cup', 竖到原位: 'stand upright in place' };

/** 动作链里的每一步（「→」隔开）。 */
const STEP = {
  顶抓靠朝外端: 'top grasp near the outer end', 提起: 'lift', 转竖: 'turn upright', 平移到原位上方: 'move above its place',
  竖直对准: 'line up vertically', 直着放到台面: 'lower straight onto the counter', 竖直放到台面: 'set upright on the counter',
  松手: 'release', 水平后撤: 'back off horizontally',
};

/** 复看结论里模型写的那句（ep78）。 */
const SEEN = {
  '牙膏盖子朝下插在粉杯里，上端露出杯口，粉杯口朝上立着': 'the toothpaste is in the pink cup cap down, top above the rim; the cup stands upright',
  '黑牙刷刷头朝上插在粉杯里，与牙膏一起斜靠在杯内，粉杯口朝上立着': 'the black toothbrush is in the pink cup head up, leaning with the toothpaste; the cup stands upright',
  '米色牙刷竖着插在绿杯里，刷头朝上，绿杯口朝上立在台面上': 'the cream toothbrush stands in the green cup head up; the cup stands upright on the counter',
  '洗面奶在洗手液旁、紫色包装袋前，盖子朝下立在台面上': 'the facial cleanser stands cap down next to the hand wash, in front of the purple pouch',
  '洗手液（蓝色泵头白瓶）在台面中部竖直立着，泵头朝上，旁边是紫色包装袋和洗面奶': 'the hand wash stands upright mid-counter, pump up, next to the purple pouch and the facial cleanser',
};

const n = (zh) => NAME[zh] || null;
const lo = (zh) => n(zh) && n(zh).toLowerCase();

/** 句式：[正则, (匹配) => 英文 | null]。顺序有关，先具体后笼统。 */
const RULES = [
  [/^整理顺序：(.+)$/, (m) => { const a = m[1].split(' → ').map(n); return a.every(Boolean) ? 'Order: ' + a.join(' → ') : null; }],
  [/^扫描台面：抬高、张开夹爪，腕部相机左中右各看一眼$/, () => 'Scan the counter: raise the arm, open the gripper, look left, centre and right with the wrist camera'],
  [/^用腕部相机看一眼，确认每件东西的位置和姿态$/, () => 'Look with the wrist camera to confirm where each item is and how it lies'],
  [/^扫描结果：(.+)$/, (m) => {
    const a = m[1].split('，').map((s) => { const k = s.match(/^(.+?)(躺着|立着)$/); return k && n(k[1]) ? `${lo(k[1])} ${k[2] === '躺着' ? 'lying down' : 'standing'}` : null; });
    return a.every(Boolean) ? 'Scan result: ' + a.join(', ') : null;
  }],
  [/^下一件：(.+)$/, (m) => n(m[1]) && 'Next: ' + lo(m[1])],
  [/^(.+?)的位置量准了（多次观察一致）$/, (m) => n(m[1]) && `${n(m[1])} located (consistent over several looks)`],
  [/^(.+?) → (.+?)：动作规划好了$/, (m) => n(m[1]) && n(m[2]) && `${n(m[1])} → ${lo(m[2])}: motion planned`],
  [/^(.+?) → (.+?)：夹朝外的一端，提起转竖，竖直放入$/, (m) => n(m[1]) && n(m[2]) && `${n(m[1])} → ${lo(m[2])}: grip the outer end, lift, turn upright, lower straight in`],
  [/^(.+?)：一头已经在(.+?)里$/, (m) => n(m[1]) && n(m[2]) && `${n(m[1])}: one end is already in the ${lo(m[2])}`],
  [/^复看确认 · (.+?)：✓ 成了(?: —— (.*))?$/, (m) => n(m[1]) && `Check · ${n(m[1])}: ✓ done` + (SEEN[m[2]] ? ' — ' + SEEN[m[2]] : '')],
  [/^复看 · (.+?)：✗ 没成/, (m) => n(m[1]) && `Check · ${n(m[1])}: ✗ not yet`],
  [/^(.+?)这次没放好，重新看一眼再试一次$/, (m) => n(m[1]) && `${n(m[1])}: not placed well this time, look again and retry`],
  [/^(.+?)：再核对一次，确认是立着的$/, (m) => n(m[1]) && `${n(m[1])}: double-check that it is standing`],
  [/^(.+?)：这个角度看不全，再核对一次$/, (m) => n(m[1]) && `${n(m[1])}: not fully visible from here, check again`],
  [/^(.+?)：完成$/, (m) => n(m[1]) && `${n(m[1])}: done`],
  [/^(.+?)：动手前对着它再看一眼（之前只看到半截）$/, (m) => n(m[1]) && `${n(m[1])}: take a closer look before grasping (only part of it was seen)`],
  [/^(.+?)：照原落点放，松手时张开的手指离(.+?)不到安全距离 → 落点沿这一排让开 ([\d.]+) cm$/,
    (m) => n(m[1]) && n(m[2]) && `${n(m[1])}: at the original spot the open fingers would come too close to the ${lo(m[2])} → shift the spot ${m[3]} cm along the row`],
  [/^(.+?)：换一个手臂姿态，竖直对准落脚点后直着往下放（全程已做碰撞检查）$/,
    (m) => n(m[1]) && `${n(m[1])}: switch arm posture, line up vertically over the spot and lower straight down (whole path collision-checked)`],
  [/^(.+?)：((?:[^→]+ → )+[^→]+)$/, (m) => {
    const a = m[2].split(' → ').map((s) => STEP[s]);
    return n(m[1]) && a.every(Boolean) ? `${n(m[1])}: ${a.join(' → ')}` : null;
  }],
  [/^(.+?)立在原位了$/, (m) => n(m[1]) && `${n(m[1])} is standing in its place`],
];

/** plain.js 的中文说法 → 英文；认不出 = null（不显示）。 */
export function toEnglish(zh) {
  for (const [re, f] of RULES) {
    const m = zh.match(re);
    if (m) return f(m) || null;
  }
  return null;
}
