/** 看板英文版（任意页面加 ?lang=en）：页面上的中文在显示时换成英文，代码和数据里还是中文。
 *  DOM 文字（含 title / placeholder）用 MutationObserver 换；画布上的字（记忆地图、3D 标签、关节轨迹）在 fillText / measureText 里换。
 *  换法：整句查表 → 按句式换（RULES）→ 思考链路的对外说法（plain_en.js）→ 换不了就照原样（verify 时 window.__untranslated 里能看到）。 */
import { toEnglish } from './plain_en.js';

export const EN = new URLSearchParams(location.search).get('lang') === 'en';
const CJK = /[　-〿一-鿿＀-￯]/;

const ITEM = { 牙膏: 'Toothpaste', 黑牙刷: 'Black toothbrush', 米色牙刷: 'Cream toothbrush', 米牙刷: 'Cream brush', 洗面奶: 'Facial cleanser', 洗手液: 'Hand wash', 粉杯: 'Pink cup', 绿杯: 'Green cup' };
const I = '(牙膏|黑牙刷|米色牙刷|米牙刷|洗面奶|洗手液|粉杯|绿杯)';
const it = (zh) => ITEM[zh] || zh;
const lo = (zh) => it(zh).toLowerCase();
const POSE = { 躺: 'lying', 立: 'standing', 躺着: 'lying', 立着: 'standing', 在杯里: 'in the cup' };
const STATUS = { 躺着: 'lying', 立着: 'standing', 挪了: 'moved', 刚放下: 'just placed', 夹着: 'held', 在位: 'in place', 不确定: 'unsure', 在杯里: 'in the cup', 原位: 'in place', 倒了: 'fallen' };
const FACE = { 朝左: 'facing left', 朝右: 'facing right', 朝机械臂: 'facing the arm', 朝外: 'facing out' };
/** 动作链里的一步。 */
const STEP = { 顶抓靠朝外端: 'top grasp near the outer end', 提起: 'lift', 转竖: 'turn upright', 竖直对准: 'line up vertically', 直着放到台面: 'lower straight onto the counter',
  竖直放到台面: 'set upright on the counter', 松手: 'release', 慢慢松手: 'release slowly', 水平后撤: 'back off horizontally', 绕落脚点转正: 'right it around the foot point' };
const step = (x) => STEP[x] || (x.match(/^平移到 \(([-\d.]+), ([-\d.]+)\) 上方$/) ? x.replace(/^平移到 (.+) 上方$/, 'move above $1') : null)
  || (x.match(/^慢放触台（还斜 (\d+)°）$/) ? x.replace(/^慢放触台（还斜 (\d+)°）$/, 'lower slowly to touch (still $1° tilted)') : null);
/** 模型复看时写的那句（ep78 详细模式）。 */
const JUDGE = {
  '牙膏盖子朝下插在粉杯里，上端露出杯口，粉杯口朝上立着；图中牙膏下半截被粉杯杯壁挡住，几何证据也显示其一端落在杯口圈内（0.3 半径），粉杯无倒伏迹象':
    'the toothpaste is in the pink cup cap down, top above the rim, the cup standing; its lower half is hidden by the cup wall, the geometry also puts one end inside the rim (0.3 radius), no sign of the cup falling',
  '黑牙刷刷头朝上插在粉杯里，与牙膏一起斜靠在杯内，粉杯口朝上立着；图中黑牙刷柄下端伸入粉杯杯口内，几何证据也显示其一端落在杯口中心附近':
    'the black toothbrush is in the pink cup head up, leaning with the toothpaste, the cup standing; the lower end of the handle reaches inside the rim, and the geometry puts one end near the rim centre',
  '米色牙刷竖着插在绿杯里，刷头朝上，绿杯口朝上立在台面上；图中牙刷下端明显在绿杯口内，几何证据也显示一头落在杯口中心附近，绿杯直立；⚠ 无；粉杯（牙膏+黑牙刷）仍立着':
    'the cream toothbrush stands in the green cup head up, the cup standing on the counter; its lower end is clearly inside the rim, the geometry puts one end near the rim centre, the cup is upright; ⚠ none; the pink cup (toothpaste + black toothbrush) still stands',
  '洗面奶在洗手液旁、紫色包装袋前，盖子朝下立在台面上，视角1中可见其立起的管身和朝上展开的扁平尾端。；视角1里洗面奶呈短而竖的轮廓、尾部封口在上方，与躺着时整条长标签平铺的样子不同，且几何检测也判为成了。':
    'the facial cleanser stands cap down next to the hand wash, in front of the purple pouch; the upright tube and the flat tail on top are visible; a short upright outline with the seal on top, unlike the long flat label when lying, and the geometry check also says done.',
  '洗手液（蓝色泵头白瓶）在台面中部竖直立着，泵头朝上，旁边是紫色包装袋和洗面奶。；俯视斜拍图中能清楚看到泵头在上、瓶身标签正面朝向相机，呈立姿特征，与几何检测结论一致。':
    'the hand wash (white bottle, blue pump) stands upright mid-counter, pump up, next to the purple pouch and the facial cleanser; from above the pump is on top and the label faces the camera, a standing pose, consistent with the geometry check.',
};

/** 整句。 */
const WORDS = {
  ...ITEM, ...FACE,
  // 顶栏
  洗漱台整理: 'Bathroom counter tidy', 'R1-7a 单臂 · Dex1 · 腕部相机': 'R1-7a arm · Dex1 · wrist camera', 在线: 'Online', 离线: 'Offline',
  '● 录制': '● Record', '自动录制 开': 'Auto record on', '自动录制 关': 'Auto record off', 示教: 'Teach', '回放 ▾': 'Replay ▾', 流程: 'Workflow', 架构: 'Architecture',
  '🎬 拍摄': '🎬 Film', 真机: 'Real', 仿真: 'Sim', 数字孪生: 'Digital twin',
  // 画面
  第三视角: 'Scene camera', 全景: 'overview', 腕部相机: 'Wrist camera', 手部视角: 'hand view', 未接入: 'Not connected', 回放: 'Replay', 实时: 'live',
  等待第三视角相机: 'Waiting for the scene camera', 等待腕部相机: 'Waiting for the wrist camera', 记忆地图: 'Memory map', 俯视: 'top', 机械臂姿态: 'Arm pose',
  斜视: 'Oblique', 关节角: 'Joints', '关节轨迹 · 30 s': 'Joint trace · 30 s', '采集中…': 'Collecting…', '拖拽旋转 · 滚轮缩放': 'Drag to rotate · scroll to zoom',
  '断力停放 / 离线': 'Parked, power off / offline', 正常: 'OK', 好抓: 'easy grasp', 最远: 'max reach', 机械臂: 'Arm', 夹点: 'grasp point',
  原位: 'Home', 现在的位置: 'Current position', '把握低（越淡越没把握）': 'Low confidence (paler = less sure)', 要挪去的方向: 'Direction to move', 记忆可信度: 'Memory confidence',
  // 整理助手
  整理助手: 'Assistant', 待命: 'Standby', 开始整理: 'Start tidying', 微调: 'Tune', 回放中: 'Replaying', 当前步骤: 'Current step',
  扫描: 'Scan', 定位: 'Locate', 规划: 'Plan', 执行: 'Execute', 复看: 'Check', 扫描中: 'Scanning', 定位中: 'Locating', 执行中: 'Executing', 复看中: 'Checking', 空闲: 'Idle',
  完成: 'Done', 待做: 'To do', 进行中: 'In progress', 没成: 'Failed', 思考链路: 'Thinking chain', 简化: 'Simple', 详细: 'Detailed',
  在做: 'Doing', 这一步: 'This step', 怎么做: 'How', 预计成功率: 'Predicted success', 上一件: 'Previous', 下一件: 'Next', 依据: 'Evidence',
  观察: 'Observe', 思考: 'Think', 动作: 'Act', 错误: 'Error', 串口: 'Serial', 故障: 'Faults', 无: 'none', 相机: 'Cameras', 模式: 'Mode',
  '复看：检查做成没有': 'Check: did it work', '执行：抓起来放过去': 'Execute: pick up and place', '定位：量准位置': 'Locate: measure the position', '扫描台面，找东西在哪': 'Scan the counter, find the items',
  整理洗漱台: 'Tidy the bathroom counter', 放进杯子: 'Put into cup', 竖到原位: 'Stand upright in place',
  // 回放
  导出视频: 'Export video', '收起 ▴': 'Collapse ▴', 退出回放: 'Exit replay', '剪辑 2× · 停顿 6×': 'Cut 2× · pauses 6×', '录制 / 回放 / 备注': 'Recordings / replay / notes',
  'episode N，可改名加备注': 'episode N, rename or add a note', 批量清理: 'Bulk clean-up', 成功: 'Success', 部分成功: 'Partly done', 失败: 'Failed',
  '★ 成功示范：完整 5/5，回放已核对（地图 / 机械臂': '★ Reference run: full 5/5, replay checked (map / arm',
  'episode 1 真机迭代 牙刷牙膏 洗衣液': 'episode 1 real-robot iteration: toothbrush, toothpaste, detergent', 'episode 2 牙膏重新放 第一轮碰倒了杯子': 'episode 2 toothpaste again, round 1 knocked over the cup',
  'episode 3  牙膏重新尝试': 'episode 3 toothpaste retry', 'episode 4 第二牙刷还原学习': 'episode 4 second toothbrush, learning to restore', 'episode 5 全流程复现': 'episode 5 full run reproduced',
  '录制开始了，但俯视相机没有画面，这条录制会缺这一路': 'Recording started, but the top camera has no image; this recording will miss that view',
  // 流程编辑
  流程编辑: 'Workflow editor', 保存: 'Save', 关闭: 'Close', 物品: 'Items', 技能: 'Skills', 工作流: 'Workflow', 成功率: 'Success rate', '成功 / 尝试': 'Success / tries',
  '完整定义（高级：可直接改，保存前会自动检查，旧版本会自动保留）': 'Full definition (advanced: edit directly; checked before saving; old versions are kept)',
  最近一次失败原因: 'Last failure reason', '来自 state/tidy/log.jsonl，每次尝试一行。几何复看时期的记录偏低（误判多）。': 'From state/tidy/log.jsonl, one line per attempt. Records from the geometry-check period are low (many misjudgements).',
  '夹朝外的一端 → 提起 → 空中转竖 → 移到杯口上方 → 竖直往下送到近杯底 → 松手 → 水平退开': 'grip the outer end → lift → turn upright in the air → move above the cup → lower straight down near the bottom → release → back off horizontally',
  '顶抓靠朝外端 → 提起 → 转到尽量竖直（plows 从小到大试）→ 慢放触台 → 慢松手 → 退开': 'top grasp near the outer end → lift → turn as upright as possible (plows tried small to large) → lower slowly to touch → release slowly → back off',
  '斜抓上部 → 提起 → 平移到原位 → 触台 → 松开 → 后撤': 'angled grasp on the upper part → lift → move to its place → touch down → release → retreat',
  '竖直放置：斜夹着下探到触台 → 放松夹力，夹点沿弧绕落脚点往回走，把物品在指间转正（修残差，多转 3°）→ 慢松手 → 退开': 'place upright: lower at an angle to touch → loosen the grip, swing the grasp point back along an arc around the foot point so the item rights itself in the fingers (3° extra) → release slowly → back off',
  '够不到好的抓取角度时：夹住够得着的一段，提起平移到近处放下，重新看': 'when no good grasp angle is reachable: grip a reachable part, lift, set it down closer, look again',
  '该朝上的那头朝着机械臂时：夹中段提起，绕竖直轴转（一次约 90°），放下重新看': 'when the end that should be up faces the arm: grip the middle, lift, rotate about the vertical (about 90° at a time), set down, look again',
  '空杯子挪回原位：捏靠里的杯壁（一指在杯里）→ 提 3 cm → 平移 → 放下': 'move an empty cup back: pinch the inner wall (one finger inside) → lift 3 cm → move → set down',
  '躺着的直接竖到原位：抓 → 提 → 空中转竖 → 越过杯子平移到原位上方 → place_upright': 'stand a lying item straight in its place: grasp → lift → turn upright in the air → move over the cups to above its place → place_upright',
  '每一轮：look（看）→ 对 order 里的每件：plan（整条路规划）→ act（执行 skill）→ verify（复看）→ 失败则重试。改这里的参数不用改代码，保存后下一轮生效。 settings.verify：llm = 每步做完把两路画面发给多模态模型判成没成，把握低于 judge_conf 就在看板上问人（等 judge_ask 秒，0 = 不问）；geometry = 只用几何检测。 settings.identify：llm = 三件白色物品由模型在标了号的第三视角图上认（颜色规则兜底）；colour = 只用颜色规则。':
    'Each run: look → for each item in order: plan (whole path) → act (run the skill) → verify (check) → retry on failure. Changing parameters here needs no code change; they apply from the next run. settings.verify: llm = after each step the two views go to a multimodal model to judge success; below judge_conf the dashboard asks a person (waits judge_ask s, 0 = never asks); geometry = geometry checks only. settings.identify: llm = the model tells the three white items apart on a numbered scene image (colour rules as fallback); colour = colour rules only.',
  '洗漱台整理 · 阶段二': 'Bathroom counter tidy · stage 2',
  'hang = 物品在指间垂下来的程度（1 = 竖直挂着）。11-24：按夹死算放过了头；夹点恢复离尾端 3 cm': 'hang = how far the item hangs in the fingers (1 = straight down). 11-24: treating it as rigidly held overshot; grasp point back to 3 cm from the end',
  '方案 1（11-24）：夹柄的尾端（离端头 2 cm），转竖后夹力放到 0.22 让它垂下来，再按垂挂放入。未验证：可能夹不稳掉下来': 'Plan 1 (11-24): grip the end of the handle (2 cm from the tip), loosen to 0.22 after turning upright so it hangs, then place as hanging. Unverified: it may slip out',
  '刷头朝外躺时，离端头 2~3 cm 夹到的是刷毛，一提就滑掉（11-24）。夹点退到 7.5 cm（过了细颈的刷柄上），仍在重心上方，放松夹力后能垂': 'With the head lying outwards, 2–3 cm from the end grips the bristles and slips on lifting (11-24). Grasp point moved to 7.5 cm (on the handle past the neck), still above the centre of mass, so it hangs when loosened',
  'hang 1：侧面录像（11-24）看到洗手液夹在泵头下面时在指间垂成竖直；按「斜 28°」算落点偏外 6 cm，放到了纸盒边上倒了｜落点样本（目标 → 腕部量到）：09:42 (-0.282,-0.158)→(-0.317,-0.178) 偏 4.0 cm；10:02 (-0.283,-0.157)→(-0.301,-0.176) 偏 2.6 cm。两次都偏向 −x −y（朝纸盒、离绿杯远）约 2~3.5 cm，像是系统偏差，再有一两次样本就加补偿':
    'hang 1: side video (11-24) shows the hand wash hangs straight in the fingers when gripped below the pump; computing it as "28° tilted" put the spot 6 cm too far out, next to the tissue box, and it fell | Placement samples (target → wrist measured): 09:42 (-0.282,-0.158)→(-0.317,-0.178) off 4.0 cm; 10:02 (-0.283,-0.157)→(-0.301,-0.176) off 2.6 cm. Both off towards −x −y (towards the box, away from the green cup) by about 2–3.5 cm; looks systematic, add compensation after one or two more samples',
  '11-25 14:10 验证：夹力放到 0.2 + 轻晃，洗面奶在指间也不转（腕部图前后一样）→ 只能按夹死算。物品倾角 = 放下时夹爪俯角 + (90 − 抓取俯角)，尽量用抓取俯角 80、夹最靠端头处；触台后夹力 0.12 沿弧转正。':
    '11-25 14:10 check: at grip 0.2 plus a light shake the facial cleanser does not turn in the fingers (wrist images unchanged) → treat it as rigidly held. Item tilt = gripper pitch at placing + (90 − pitch at grasping); grasp at pitch 80 as close to the end as possible; after touching down, grip 0.12 and right it along an arc.',
  '11-26 四轮回放（松手时夹点 vs 落脚点）：洗手液正常下放时下端在夹点前 1.0 cm；洗面奶前 1.9 cm、偏左 1.3 cm': '11-26 four replays (grasp point vs foot point at release): the hand wash bottom lands 1.0 cm ahead of the grasp point; the facial cleanser 1.9 cm ahead and 1.3 cm left',
  // 流程里的人话（skill 说明）
  '俯拍能直接看到粉杯内部是空的，牙膏不在杯口圈内，且几何检测也报抓空。（无）': 'The top-down view shows the pink cup is empty, the toothpaste is outside the rim, and the geometry check also reports a missed grasp. (none)',
  '图中洗面奶明显是水平躺着的，没有竖立，与几何检测「提起时掉了」一致（无）': 'The facial cleanser is clearly lying flat, not standing, consistent with the geometry check "dropped while lifting" (none)',
  '粉杯里看不到黑牙刷，黑牙刷整支在杯口圈外，与几何检测「抓空」的结论一致。（无）': 'No black toothbrush in the pink cup; it is entirely outside the rim, consistent with the geometry check "missed grasp". (none)',
  '绿杯杯口内看不到任何牙刷，几何检测也报抓空，判断米色牙刷没进杯（粉杯和绿杯都立着，未见明显碰倒；只有单张俯拍图，其他物品看不全）': 'No toothbrush inside the green cup and the geometry check reports a missed grasp, so the cream toothbrush did not go in (both cups standing, nothing knocked over; only one top-down image, other items not fully visible)',
  '异常：没到位：误差 [-0.002 -0.051  0.002  0.049  0.     0.003  0.007]，修正量 [-0.56  3.   -0': 'Error: did not reach the target: error [-0.002 -0.051  0.002  0.049  0.     0.003  0.007], correction [-0.56  3.   -0',
  // 每件的尝试记录（流程编辑「物品」）
  '洗手液立回原位：成。垂挂模型 + 避开纸盒（落点往回收 2.3 cm）。连锁检查对杯里的牙膏误报，已修。': 'Hand wash back upright: done. Hanging model + avoid the tissue box (spot pulled back 2.3 cm). The knock-on check misfired on the toothpaste in the cup; fixed.',
  '洗面奶立回原位：第一次成。斜着触台后把夹力放到 0.12，沿弧转正再松手。站住了但朝纸盒方向略斜，贴着纸盒。': 'Facial cleanser back upright: first success. Touch down at an angle, loosen to 0.12, right it along an arc, then release. It stood but leant slightly towards the tissue box, touching it.',
  '洗面奶立回原位：规划不出来：洗面奶盖子朝外躺着。这台臂只能把朝外的那头立成朝上，盖子朝外时立起来会是倒的；调头动作还没学会。请摆成盖子朝机械臂（封尾朝外）（plan）': 'Facial cleanser back upright: no plan: it lies cap outwards. This arm can only stand the outer end up, so cap-out it would end upside down; turning it around is not learned yet. Lay it cap towards the arm (crimped end out) (plan)',
  '洗面奶立回原位：视角2里它和17cm高的洗手液相比几乎没有高度，视角1里也只看到扁平的管身和封口，没有竖直站立的样子，和几何检测“没立住”的结论一致。（无）（topple）': 'Facial cleanser back upright: next to the 17 cm hand wash it has almost no height, and only the flat tube and seal are visible; not standing, consistent with the geometry check "did not stay up". (none) (topple)',
  '洗面奶立回原位：在视角3（现在）里能看到洗面奶整条软管平躺，盖子一端朝右下，并没有竖起来；视角1里它也只是从原位置挪走了，看不到它立着。（无）（place）': 'Facial cleanser back upright: the whole tube lies flat, cap end to the lower right, not stood up; it was only moved from its old spot. (none) (place)',
  '牙膏进杯：视角1和3都能看到粉杯内部是空的，牙膏只是从台面被挪到了纸箱上，仍然躺着，没有进杯。（无（粉杯仍立着、位置基本未变，其余物品与之前一致））（place）': 'Toothpaste into cup: the pink cup is empty; the toothpaste was only moved onto the box and still lies there, not in the cup. (none (pink cup still standing, almost unmoved, other items unchanged)) (place)',
  '牙膏进粉杯：成。夹爪停在杯心正上方竖直下放（垂挂模型）。': 'Toothpaste into pink cup: done. Gripper stops right above the cup centre and lowers straight down (hanging model).',
  '牙膏进粉杯：成。模型复看判对（75%）；连锁检查误报已修。': 'Toothpaste into pink cup: done. The model check judged it right (75%); knock-on check misfire fixed.',
  '牙膏进粉杯：成（人确认）。模型复看误判成没成（把握 60%）：牙膏斜靠在杯里，被看成杯子歪了。': 'Toothpaste into pink cup: done (confirmed by a person). The model check misjudged it as failed (60%): the toothpaste leant in the cup and was read as a tilted cup.',
  '牙膏进粉杯：成（人确认）。模型复看误判没成（80%）。这次预计成功率只有 9%（牙膏只拍到半截，定位 0.26）。': 'Toothpaste into pink cup: done (confirmed by a person). The model check misjudged it as failed (80%). Predicted success was only 9% (only half the toothpaste was seen, locate 0.26).',
  '牙膏进粉杯：成（垂挂模型连续第 3 次）。连锁检查对画面角上的绿杯误报，已修。': 'Toothpaste into pink cup: done (hanging model, 3rd in a row). The knock-on check misfired on the green cup in the corner; fixed.',
  '黑牙刷进粉杯（杯里已有牙膏）：成。夹端头、放松夹力让它垂、杯口上方竖直下放。': 'Black toothbrush into pink cup (toothpaste already in it): done. Grip the end, loosen so it hangs, lower straight down above the rim.',
  '米色牙刷进杯：三个视角里绿杯都是空的，米色牙刷躺在杯外台面上，没有进杯，与几何检测「提起时掉了」一致。（无）（drop）': 'Cream toothbrush into cup: the green cup is empty in all three views; the cream toothbrush lies on the counter outside it, consistent with the geometry check "dropped while lifting". (none) (drop)',
  '黑牙刷进杯：放进杯子的整条路规划不出来（多半是它离底座太近或横着）（plan）': 'Black toothbrush into cup: no path into the cup (probably too close to the base or lying crosswise) (plan)',
  '黑牙刷进杯：没看到：粉杯定位把握不够（30%），没有动手（perceive）': 'Black toothbrush into cup: not seen: pink cup located with too little confidence (30%), did not act (perceive)',
  '黑牙刷进杯：粉杯没立着 / 没看到（setup）': 'Black toothbrush into cup: pink cup not standing / not seen (setup)',
  '黑牙刷进杯：动作前后黑牙刷都躺在粉杯前方的台面上，粉杯里只有牙膏，没有牙刷插入。（视角3里有人手正握着粉杯，视角1中牙膏几乎横着露在杯口外，粉杯和牙膏的姿态可能被人手移动过，不确定': 'Black toothbrush into cup: before and after, the black toothbrush lies in front of the pink cup; only the toothpaste is in the cup. (A hand holds the pink cup in one view; the toothpaste sticks out almost sideways; a person may have moved them, unsure',
  '黑牙刷进杯：视角3中牙膏整支平躺在台面上、已经从杯里出来，粉杯杯身侧躺，说明杯子被碰倒了，黑牙刷没有竖直插在立着的杯里。（粉杯被碰倒（原来口朝上立着）；原本插在粉杯里的牙膏掉出来，': 'Black toothbrush into cup: the toothpaste lies flat on the counter, out of the cup, and the pink cup lies on its side: the cup was knocked over, the toothbrush is not upright in a standing cup. (pink cup knocked over (was standing); the toothpaste fell out,',
  '黑牙刷进杯：黑牙刷整支平放在纸箱上，下端不在任何杯子内，不符合「竖着插在粉杯里」。（粉杯带着牙膏被从纸箱前方挪到了画面右下方，看起来仍口朝上立着，牙膏还在杯里；其他物品未见明显变化': 'Black toothbrush into cup: the black toothbrush lies flat on the box, its lower end in no cup; not "standing in the pink cup". (The pink cup with the toothpaste was pushed to the lower right, still upright with the toothpaste in it; other items unchanged',
  '牙膏进杯：这一步前俯拍能看到粉杯的杯口内壁，现在同样角度只能看到杯身侧面，说明杯子大概率被碰倒了，牙膏也不是竖着插在立着的杯里；这和几何检测的结论一致。（粉杯疑似被碰倒，并从纸箱旁': 'Toothpaste into cup: before this step the inside of the pink cup was visible from above, now only its side: the cup was probably knocked over, and the toothpaste is not upright in a standing cup; consistent with the geometry check. (pink cup probably knocked over and moved from beside the box',
  '洗面奶立回原位：视角3清楚显示洗面奶整条侧面贴着台面横躺，没有竖立；只是从原来的位置被挪到了粉杯旁边，几何检测结论一致（无明显变化；绿杯、粉杯、牙刷、牙膏和洗手液都还立着，位置与之': 'Facial cleanser back upright: it clearly lies on its side, not standing; it was only moved next to the pink cup; consistent with the geometry check (no other change; green cup, pink cup, toothbrushes, toothpaste and hand wash all still standing, positions as',
  '洗面奶立回原位：人判没成（模型：腕部视角1、2中洗面奶的正面标签整面朝上、可完整读出，形状与平躺软管一致；即使算立着，也是盖子朝上的倒立状态，不符合「盖子朝下站立」的要求，与几何检': 'Facial cleanser back upright: a person judged it failed (model: its front label faces up and is fully readable, the shape of a tube lying flat; even if standing it would be cap up, upside down, not "standing cap down"; consistent with the geometry',
  '洗面奶立回原位：人判没成（模型：视角3中翻盖端在上方、扁平封口端贴台面，不符合“盖子朝下站立”；若其实是躺着也同样不算成，所以判失败。）（place）': 'Facial cleanser back upright: a person judged it failed (model: flip cap on top, flat seal on the counter, not "standing cap down"; lying would not count either, so failed.) (place)',
  '牙膏进杯：粉杯不在原位：请往远离机械臂方向挪 1 cm、往画面下方挪 3 cm（setup）': 'Toothpaste into cup: pink cup not in place: move it 1 cm away from the arm and 3 cm down in the image (setup)',
  '牙膏进杯：异常：Object of type bool is not JSON serializable（other）': 'Toothpaste into cup: error: Object of type bool is not JSON serializable (other)',
  // 回放列表里各轮的结论（截断的）
  '牙刷呈水平姿态、刷头悬在杯外，更像是横搭在杯沿上，而不是下端在杯内竖插，不符合「进了杯': 'the toothbrush is horizontal with its head outside the cup, resting across the rim rather than standing in it; not "in the cup',
  '人判没成（模型：只有一张腕部俯拍图，洗面奶被夹爪遮挡且位于画面边缘；中间软管的侧面文': 'a person judged it failed (model: only one top-down wrist image; the cleanser is hidden by the gripper at the edge; the tube side text',
  '前后对比洗手液位置未变，说明这一步没有把它挪回原排位置，与几何检测“没成': 'the hand wash did not move between before and after, so it was not brought back to its row; consistent with the geometry check "failed',
  '前后图对比无任何变化，说明机械臂没有实际移动洗手液，与几何检测「没走通」的结论一致': 'no change between before and after: the arm did not actually move the hand wash, consistent with the geometry check "did not get through"',
  '规划不出来：下探 / 提起的直线走不通；去夹时手会碰到杯子 / 立着的东': 'no plan: the straight lower / lift path is blocked; the hand would hit a cup / standing ite',
  '画面中能看到洗面奶整条管身平贴台面，没有竖直站立': 'the whole cleanser tube lies flat on the counter, not standing',
  '放进杯子的整条路规划不出来（多半是它离底座太近或': 'no path into the cup (probably too close to the base or',
  '异常：没到位：误差 [-0.001 -0.052  0.00': 'error: did not reach the target: error [-0.001 -0.052  0.00',
  '异常：The truth value of an array with more than one': 'error: The truth value of an array with more than one',
  '图中洗面奶明显是水平躺着的，没有竖立，与几何检测「提起时掉了': 'the facial cleanser is clearly lying flat, not standing, consistent with the geometry check "dropped while lifting',
  提起时掉了: 'dropped while lifting', '路上掉了（夹口合到 0）': 'dropped on the way (jaw closed to 0)', 没看到: 'not seen',
  // 架构页
  'R1-7a 洗漱台整理 · 架构与流程': 'R1-7a bathroom counter tidy · architecture and flow', '← 回看板': '← Dashboard', '看板 :8099': 'Dashboard :8099',
  '一、分层架构': '1. Layers', '二、一轮整理的流程': '2. One tidying run', '三、「竖直放置」怎么算': '3. How "place upright" works', '四、每件物品的累计成功率': '4. Success rate per item so far',
  '从上到下：人 → 工作流（数据）→ 判断 → 技能 → 运动 / 感知 → 硬件。每一层只和相邻层说话。': 'Top to bottom: person → workflow (data) → judgement → skills → motion / perception → hardware. Each layer only talks to its neighbours.',
  人: 'Person', 人参与: 'Person in the loop', 模型参与: 'Model in the loop', 判断: 'Judgement', '运动 / 感知': 'Motion / perception', 硬件: 'Hardware', 兜底: 'Fallback',
  '顺序、每件的参数、开关': 'order, per-item parameters, switches', 看图复看: 'Image check', 拿不准时确认: 'Confirm when unsure', 看板上问人: 'ask on the dashboard', 没人答就用几何判定: 'no answer → geometry check',
  多模态模型: 'Multimodal model', '动手前后两张图 → 成 / 没成 / 拿不准': 'before / after images → done / failed / unsure', 几何兜底: 'Geometry fallback',
  '橙色确认条：成了 / 没成': 'orange confirm bar: done / failed', 执行技能: 'Run skill', 整条路规划: 'Whole-path planning', '逆解、直线路径、整条路一次规划完': 'IK, straight-line paths, the whole path planned at once',
  规划器: 'Planner', '腕部相机 / 第三视角相机': 'wrist camera / scene camera', 腕部相机感知: 'Wrist camera perception', 第三视角感知: 'Scene camera perception', 腕部相机自己找: 'wrist camera finds it itself',
  第三视角看不到时自己找: 'searches itself when the scene camera cannot see', '第三视角看不到 / 认得不对': 'scene camera cannot see / misidentifies', '模型没结果时用颜色 / 尺寸规则': 'colour / size rules when the model has no answer',
  '在标了号的图上认三件白色物品和姿态': 'identify the three white items and their pose on a numbered image', '认物品 / 头尾': 'identify items / ends', 认物品: 'Identify items', 认头尾: 'Tell head from tail',
  'SAM3 分割 → 投到台面': 'SAM3 segmentation → projected to the table', 触台探测: 'Touch detection', 关节力矩判断接触: 'contact from joint torque', 物品倾角测量: 'Item tilt measurement',
  松手前量物品本身斜多少: 'measure the item tilt before releasing', 相机标定: 'Camera calibration', '夹爪指尖当靶点，不用棋盘格': 'gripper fingertips as the target, no checkerboard',
  单一串口进程: 'Single serial process', '唯一碰串口的进程；重力前馈 + 位置控制': 'the only process on the serial port; gravity feed-forward + position control', '7 关节 + 夹爪（总线上 7 号电机）': '7 joints + gripper (motor 7 on the bus)',
  过热保护: 'Overheat protection', 电机到阈值就断力歇: 'cut power and rest when a motor hits the limit', '帧原地写，带校验': 'frames written in place, with checks', '▼ 读配置 · ▲ 写事件': '▼ reads config · ▲ writes events',
  看一圈: 'look around', '看（第三视角）': 'look (scene camera)', 两只杯子归位: 'put both cups back', 杯子先归位: 'Cups first', 空杯子摆回记忆位置: 'empty cups back to their remembered spots',
  '逐件：看 → 规划 → 做 → 复看': 'Per item: look → plan → act → check', '每一件内部：': 'inside each item:', 重看重试: 'look again and retry', '重新看、重新规划': 'look and plan again',
  '失败重看重试；看不到 / 规划不出的排到最后': 'on failure look again and retry; not seen / no plan → moved to the end', '仍不行：排到最后再试一次': 'still failing: one more try at the end',
  一件做完接下一件手臂不回初始位: 'next item right after the last, arm does not go home', '一件做完接下一件，手臂不回初始位': 'next item right after the last, arm does not go home', 收回断力: 'fold and cut power', 手臂让开再看: 'move the arm aside and look again',
  复看拿不准: 'check unsure', 规划不出来: 'no plan', '拉近 / 平移到杯子正前方 / 调头': 'pull closer / move in front of the cup / turn around',
  '竖直说的是物品，不是夹爪。': 'Upright refers to the item, not the gripper.', 物品离竖直的角度: 'item angle from vertical', '洗面奶盖子朝哪边（竖直 = 盖子朝下）': 'which way the cleanser cap points (upright = cap down)',
  '= 放下时夹爪俯角 +（90° − 抓取时夹爪俯角）。抓的时候夹爪只做得到 70~85°，贴近台面时夹爪最多放平到 20° 左右。': '= gripper pitch when placing + (90° − gripper pitch when grasping). When grasping the gripper only reaches 70–85°; near the table it can tilt down to about 20°.',
  '在杯口上方（高处）让夹爪略微上翘抵消抓取偏差，物品接近竖直进杯口；往下送时允许慢慢斜。': 'Above the cup (high up) tilt the gripper slightly up to cancel the grasp offset so the item enters the rim nearly vertical; it may lean slowly while lowering.',
  '斜着触台 → 放松夹力 → 夹点沿弧绕落脚点往回走，物品在指间转正（多转 3° 抵消回弹）→ 第三视角量物品本身的倾角，超过 5° 再补 → 慢松手。': 'touch down at an angle → loosen the grip → swing the grasp point back along an arc around the foot point so the item rights itself (3° extra against spring-back) → measure the item tilt with the scene camera, correct if over 5° → release slowly.',
  物品的形态: 'item form', 立在台面上: 'standing on the counter', '洗手液：泵头朝上。洗面奶：盖子朝下。头朝着机械臂躺的要先调头。': 'Hand wash: pump up. Facial cleanser: cap down. Items lying head towards the arm must be turned first.',
  '顺序和参数来自 config/workflow.json（看板「流程」里可改）。复看 = 模型看图，把握低于 0.7 问人，失败重试 1 次。': 'Order and parameters come from config/workflow.json (editable in the dashboard\'s Workflow). Check = the model looks at the images; below 0.7 confidence it asks a person; one retry on failure.',
  还没跑过: 'not run yet', 已停用: 'disabled',
  '+y 右': '+y right', '-x 前': '-x front', 一句话微调工作流: 'Fine-tune the workflow in one sentence', 亮度: 'Brightness', 对比度: 'Contrast', 任务模块: 'Task module', 信息: 'Info',
  做完这件就停: 'Stop after this item', 切换任务模块: 'Switch task module', '切换要整理的场景，每个场景有自己的物品和摆放要求。': 'Switch the scene to tidy; each scene has its own items and placement rules.',
  '删除这条（再点一次确认）': 'Delete this one (click again to confirm)', 原速: 'Real time', 名字: 'Name', 备注: 'Note', 备用: 'Spare', 复原: 'Reset', '夹力 轻': 'Grip light',
  '夹爪 合 / 开': 'Gripper close / open', 当前目标: 'Current target', 录制: 'Record', '想怎么改……': 'What should change…', 成了: 'Done', 打关键点: 'Set keypoint',
  扫描一次台面后显示: 'Shown after one scan of the counter', '拍摄模式：对外视频的版式，实时预览、录制、导出成片': 'Film mode: layout for public videos, live preview, recording, export',
  按当前倍速从当前位置播完还要多久: 'Time to the end at the current speed', '按当前倍速，从当前位置播完还要多久': 'Time to the end at the current speed', 收回并断力: 'Fold and cut power',
  '收起进度栏（画面更大）': 'Hide the progress bar (bigger views)', '改名 / 加备注': 'Rename / add a note', 未标: 'Unlabelled', '机械臂在动时的倍速 / 停着时的倍速': 'Speed while the arm moves / while it is still',
  机械臂断力中: 'Arm powered off', '机械臂通电空闲超过 3 分钟：自动收回断力（防过热）': 'Arm powered and idle for over 3 minutes: fold and cut power automatically (prevents overheating)',
  标准: 'Standard', '每一步在想什么、看到什么': 'What each step thinks and sees', 每次开始整理自动开一条录制: 'Start a recording automatically for every run', 生成改动: 'Generate change',
  '画面亮度 / 对比度（只改显示）': 'Brightness / contrast (display only)', 等待任务: 'Waiting for a task', 等待任务开始: 'Waiting for the task to start', '结束示教（锁在原地）': 'End teaching (hold in place)',
  结果: 'Result', 轻: 'light', 中: 'medium', 重: 'firm', 饱和度: 'Saturation', 编辑录制: 'Edit recording', 自动: 'Auto', 规划中: 'Planning', 连接中: 'Connecting', 采用: 'Apply',
  '规划：想好整条动作': 'Plan: work out the whole motion', 还没有记忆地图: 'No memory map yet', 需要你确认: 'Needs your confirmation',
  '这一轮摆了什么、哪里出了问题、想让下一轮怎么改……': 'What was laid out this run, what went wrong, what to change next time…',
  '说你想怎么改，助手给出最小改动，校验通过后由你决定是否采用。例：「洗面奶先不做」「动作再快一点」「失败时自己判断怎么办」': 'Say what you want changed; the assistant proposes the smallest change, and once it passes the checks you decide whether to apply it. E.g. "skip the facial cleanser for now", "move a bit faster", "decide yourself what to do on failure"',
  '俯拍可直接看到粉杯内部空着，没有任何软管一头伸进杯口，牙膏仍在杯外台面上，与几何检测「抓空」一致。（无）': 'From above the pink cup is empty, no tube end in the rim, the toothpaste still on the counter outside, consistent with the geometry check "missed grasp". (none)',
  '粉杯杯口内没有任何牙刷伸入，黑牙刷仍躺在杯外台面上，与几何检测给出的抓空结论一致。（无）': 'No toothbrush inside the pink cup rim; the black toothbrush still lies outside on the counter, consistent with the geometry check "missed grasp". (none)',
  左: 'left', 左: 'left', 右: 'right', 'R1-7a · 架构与流程': 'R1-7a · architecture and flow', 'R1-7a · 洗漱台整理': 'R1-7a · bathroom counter tidy',
  'base_link：x 朝后（物品在 -x），y 朝右，z 朝上，米': 'base_link: x points back (items at -x), y right, z up, metres', 记下的原始摆放: 'recorded original layout',
  '从左到右：洗手液 → 洗面奶 → 粉杯 → 绿杯（11-25 用户交换了绿杯和洗面奶）': 'Left to right: hand wash → facial cleanser → pink cup → green cup (11-25 the user swapped the green cup and the cleanser)',
  腕部相机看到: 'seen by the wrist camera', 机械臂放的位置: 'where the arm put it', '实时跟踪：原处看不到它了': 'live tracking: no longer seen at its old spot',
  '牙膏没成（俯拍可直接看到粉杯内部空着，没有任何软管一头伸进杯口，牙膏仍在杯外台面上，与几何检测「抓空」': 'toothpaste failed (from above the pink cup is empty, no tube end in the rim, the toothpaste still on the counter outside, consistent with the geometry check "missed grasp"',
};

/** 句式：[正则, 换法]；换法里用 tr() 递归换子句。 */
const RULES = [
  [/^(\d+)× 播完约 (\d+) 秒（剩 (\d+) 秒）$/, (m) => `${m[1]}× ends in about ${m[2]} s (${m[3]} s left)`],
  [/^episode (\d+) 整理(_续录)?$/, (m) => `episode ${m[1]} tidy${m[2] ? ' (continued)' : ''}`],
  [/^(episode \d+ 整理) · (.+)$/, (m) => `${tr(m[1])} · ${m[2]}`],
  [/^(\d+)\. (.+)$/, (m) => `${m[1]}. ${tr(m[2])}`],
  [/^confidence：(.*)$/, (m) => `confidence: ${m[1]}`],
  [/^把握 (\d+)%$/, (m) => `confidence ${m[1]}%`],
  [/^已完成 (\d+) \/ (\d+)$/, (m) => `Done ${m[1]} / ${m[2]}`],
  [/^累计 (\d+) \/ (\d+)$/, (m) => `${m[1]} / ${m[2]} so far`],
  [/^累计 还没跑过$/, () => 'not run yet'],
  [/^备注：(.*)$/s, (m) => `Note: ${tr(m[1])}`],
  [/^删掉 (\d+) 条「失败」$/, (m) => `Delete ${m[1]} "failed"`],
  [/^第 (\d+) \/ (\d+) 件$/, (m) => `Item ${m[1]} / ${m[2]}`],
  [/^第 (\d+) \/ (\d+) 件 · (.+)$/, (m) => `Item ${m[1]} / ${m[2]} · ${tr(m[3])}`],
  [/^整理结束：(\d+) \/ (\d+) 件完成$/, (m) => `Finished: ${m[1]} / ${m[2]} done`],
  [/^自动录制 · run (\w+) · (\d+) \/ (\d+) 件完成$/, (m) => `Auto recording · run ${m[1]} · ${m[2]} / ${m[3]} done`],
  [/^跟踪未运行 · (.+)$/, (m) => `Tracking not running · ${m[1]}`],
  [/^(?:工作流 )?v(\d+) · (.+) 改$/, (m) => `${m[0].startsWith('工作流') ? 'Workflow ' : ''}v${m[1]} · edited ${m[2]}`],
  [/^(物品定位|杯子融合|规划)：([\d.]+)$/, (m) => `${{ 物品定位: 'item location', 杯子融合: 'cup fusion', 规划: 'plan' }[m[1]]}: ${m[2]}`],
  [new RegExp(`^${I} → ${I}$`), (m) => `${it(m[1])} → ${lo(m[2])}`],
  [new RegExp(`^${I} → 原位，立起来$`), (m) => `${it(m[1])} → back in place, upright`],
  [new RegExp(`^${I} · ([\\w+]+)$`), (m) => `${it(m[1])} · ${m[2]}`],
  [new RegExp(`^${I}：(成|完成)$`), (m) => `${it(m[1])}: done`],
  [new RegExp(`^${I}：没成 —— (.+)$`), (m) => `${it(m[1])}: failed — ${tr(m[2])}`],
  [new RegExp(`^${I}（按工作流顺序）$`), (m) => `${it(m[1])} (workflow order)`],
  [new RegExp(`^下一件：${I}（按工作流顺序）$`), (m) => `Next: ${lo(m[1])} (workflow order)`],
  [new RegExp(`^${I}定位：\\(([-\\d.]+), ([-\\d.]+)\\)，近看 (\\d+) 眼；各路相差 ([\\d.]+) cm，比远看挪了 ([\\d.]+) cm$`),
    (m) => `${it(m[1])} located: (${m[2]}, ${m[3]}), ${m[4]} close looks; views agree within ${m[5]} cm, ${m[6]} cm from the far look`],
  [new RegExp(`^${I}进${I}：预计成功 (\\d+)%（${I}最近 (\\d+) 次成了 (\\d+) 次；评分 物品定位 ([\\d.]+) · 杯子融合 ([\\d.]+) · 规划 ([\\d.]+)）$`),
    (m) => `${it(m[1])} into ${lo(m[2])}: predicted success ${m[3]}% (${m[6]} of the last ${m[5]} worked; scores: item location ${m[7]} · cup fusion ${m[8]} · plan ${m[9]})`],
  [/^(?:(.+?) → (.+?)：)?夹朝外的一端，提起转竖，竖直放入（物品离竖直 (\d+)° → 送到底时 (\d+)°，进杯口 (\d+) cm 松手）$/,
    (m) => `${m[1] ? `${it(m[1])} → ${lo(m[2])}: ` : ''}grip the outer end, lift, turn upright, lower straight in (item ${m[3]}° from vertical → ${m[4]}° at the bottom, release ${m[5]} cm into the cup)`],
  [/^位置记忆更新：(.+)$/, (m) => 'Position memory updated: ' + m[1].split('，').map((s) => s.replace(new RegExp(`^${I} (躺|立) (\\d+)%$`), (_, a, b, c) => `${lo(a)} ${POSE[b]} ${c}%`)).join(', ')],
  [/^大模型看图（视角 (\d+)，([\d.]+) s）：(.+)$/, (m) => `Model looks at the image (view ${m[1]}, ${m[2]} s): ` + m[3].split('，').map((s) => s.replace(new RegExp(`^${I} (躺|立|在杯里)$`), (_, a, b) => `${lo(a)} ${POSE[b]}`)).join(', ')],
  [/^开头扫一圈定位：(.+)。之后逐件做，不再每件重扫$/, (m) => 'Initial scan: ' + m[1].split('，').map((s) => s.replace(new RegExp(`^${I}(躺着|立着)$`), (_, a, b) => `${lo(a)} ${POSE[b]}`)).join(', ') + '. Then item by item, no rescan per item'],
  [/^工作流 v(\d+)：(.+)；选件方式 按顺序$/, (m) => `Workflow v${m[1]}: ${m[2].split(' → ').map(it).join(' → ')}; pick order: in sequence`],
  [new RegExp(`^${I}：看图说是立着，离原位 (\\d+) cm（立着的只会在原位） → 按躺着算$`), (m) => `${it(m[1])}: the image says standing, but ${m[2]} cm from its place (standing items are only ever in place) → treat as lying`],
  [/^夹爪回零：张到头定零位（偏移 ([-+\d.]+) rad）$/, (m) => `Gripper homing: open fully to set zero (offset ${m[1]} rad)`],
  [/^异常：没到位：(.+)$/, (m) => `Error: did not reach the target: ${m[1].replace('误差', 'error').replace('，修正量', ', correction')}`],
  [/^最近一次没成：(.*?)　备注：(.*)$/s, (m) => `Last failure: ${tr(m[1])}   Note: ${tr(m[2])}`],
  [new RegExp(`^${I}(进杯|立回原位)：(成|没立住|杯子倒了 \\/ 被挪动了|没看到${I}|竖起来的整条路规划不出来|${I}不是躺着的)(（[^）]*）)?(（\\w+）)?$`), (m) => {
    const what = { 进杯: 'into cup', 立回原位: 'back upright' }[m[2]];
    const r = { 成: 'done', 没立住: 'did not stay up', '杯子倒了 / 被挪动了': 'cup knocked over / moved', 竖起来的整条路规划不出来: 'no path to stand it up' }[m[3]]
      || (m[3].startsWith('没看到') ? `${lo(m[4])} not seen` : `${lo(m[5])} is not lying`);
    return `${it(m[1])} ${what}: ${r}${m[6] && m[6] !== '（）' ? ' (' + tr(m[6].slice(1, -1)) + ')' : ''}${m[7] ? ' ' + m[7].replace('（', '(').replace('）', ')') : ''}`;
  }],
  [new RegExp(`^${I}(进杯|立回原位)：(.+)$`), (m) => `${it(m[1])} ${{ 进杯: 'into cup', 立回原位: 'back upright' }[m[2]]}: ${tr(m[3])}`],
  [/^(standing|setup|topple|place|plan|drop|perceive|other)$/, (m) => m[1]],
  [/\n/, (m) => m.input.split('\n').map((x) => tr(x)).join('\n')],
  [/^(.+?) · (\d\d:\d\d:\d\d)$/, (m) => `${tr(m[1])} · ${m[2]}`],
  [/^(\d\d:\d\d) 记下的原始摆放$/, (m) => `${m[1]} recorded original layout`],
  [/^剪辑 (\d+)× · 停顿 (\d+)×$/, (m) => `Cut ${m[1]}× · pauses ${m[2]}×`],
  [/^匀速 (\d+)×$/, (m) => `Constant ${m[1]}×`],
  [/^工作流中断：关节反馈已 ([\d.]+) s 没更新：控制端停了？$/, (m) => `Workflow stopped: no joint feedback for ${m[1]} s: has the controller stopped?`],
  [/^扫描台面：抬高、张开夹爪，腕部相机左中右各看一眼（重点：(.+)）$/, (m) => `Scan the counter: raise the arm, open the gripper, look left, centre and right with the wrist camera (focus: ${lo(m[1])})`],
  [new RegExp(`^${I} · (躺着|立着|挪了|刚放下|夹着|在位|不确定|在杯里|原位|倒了)( \\d+%)?$`), (m) => `${it(m[1])} · ${STATUS[m[2]]}${m[3] || ''}`],
  [new RegExp(`^${I} · ((?:${I}、)*${I})$`), (m) => `${it(m[1])} · ${m[2].split('、').map(lo).join(', ')}`],
  [new RegExp(`^${I} 和 ${I}：中心相距 ([\\d.]+) cm，边到边 ([\\d.]+) cm$`), (m) => `${it(m[1])} and ${lo(m[2])}: ${m[3]} cm centre to centre, ${m[4]} cm edge to edge`],
  [new RegExp(`^${I}里：(.+)$`), (m) => `In the ${lo(m[1])}: ` + m[2].split('、').map((x) => x.replace(new RegExp(`^${I}（(.+)）$`), (_, a, b) => `${lo(a)} (${FACE[b] || b})`)).join(', ')],
  [/^离纸盒正面：(.+)$/, (m) => 'From the tissue box front: ' + m[1].split('，').map((x) => x.replace(new RegExp(`^${I} ([\\d.]+) cm$`), (_, a, b) => `${lo(a)} ${b} cm`)).join(', ')],
  [/^四件排成一排（x ≈ ([-\d.]+)），最不齐的偏 ([\d.]+) cm$/, (m) => `The four stand in a row (x ≈ ${m[1]}), worst offset ${m[2]} cm`],
  [/^融合定位（近看 (\d+) 眼(?: \+ 之前 (\d+) 次（一致）)?）$/, (m) => `fused location (${m[1]} close looks${m[2] ? ` + ${m[2]} earlier (consistent)` : ''})`],
  [/^实时跟踪（色块 \+ 轮廓 ([\d.]+)）$/, (m) => `live tracking (colour blob + outline ${m[1]})`],
  [/^腕部相机近看（大模型指杯口，([\d.]+) s）$/, (m) => `wrist camera close look (model points at the rim, ${m[1]} s)`],
  [new RegExp(`^${I}定位：\\(([-\\d.]+), ([-\\d.]+)\\)，近看 (\\d+) 眼(?: \\+ 之前 (\\d+) 次（一致）)?；各路相差 ([\\d.]+) cm，比远看挪了 ([\\d.]+) cm$`),
    (m) => `${it(m[1])} located: (${m[2]}, ${m[3]}), ${m[4]} close looks${m[5] ? ` + ${m[5]} earlier (consistent)` : ''}; views agree within ${m[6]} cm, ${m[7]} cm from the far look`],
  [new RegExp(`^${I}进${I}：预计成功 (\\d+)%（${I}最近 (\\d+) 次成了 (\\d+) 次(?:，这次评分比平时(高|低) → ×([\\d.]+))?；评分 物品定位 ([\\d.]+) · 杯子融合 ([\\d.]+) · 规划 ([\\d.]+)）$`),
    (m) => `${it(m[1])} into ${lo(m[2])}: predicted success ${m[3]}% (${m[6]} of the last ${m[5]} worked${m[7] ? `; scores ${m[7] === '高' ? 'above' : 'below'} usual → ×${m[8]}` : ''}; scores: item location ${m[9]} · cup fusion ${m[10]} · plan ${m[11]})`],
  [new RegExp(`^${I}：它有一头落在${I}的杯口圈里（离杯口中心 ([\\d.]+) 个杯口半径） → 几何上在杯里$`), (m) => `${it(m[1])}: one end is inside the ${lo(m[2])} rim (${m[3]} rim radii from the centre) → geometrically in the cup`],
  [new RegExp(`^${I}：两个视角里它的上端投到台面上差 ([\\d.]+) cm（躺着的东西差不到 2.5 cm，立着的超过 4.5 cm）→ 是立着的$`), (m) => `${it(m[1])}: its top projects ${m[2]} cm apart in the two views (lying items under 2.5 cm, standing over 4.5 cm) → standing`],
  [new RegExp(`^${I}：看图说是立着，两个视角投到台面上的远端对得上（差 ([\\d.]+) cm） → 按躺着算$`), (m) => `${it(m[1])}: the image says standing, but the far ends match in both views (${m[2]} cm apart) → treat as lying`],
  [new RegExp(`^${I}：竖直放的路被旁边立着的东西挡住了，退回斜着触台再转正$`), (m) => `${it(m[1])}: the vertical path is blocked by a standing item nearby; fall back to touching down at an angle and righting it`],
  [new RegExp(`^${I}：换成肘朝侧面的臂型，物品离竖直 ([\\d.]+)°，竖直对准落脚点后直着往下放（整条路已过碰撞检查：台面、两侧墙、杯子和立着的东西）$`),
    (m) => `${it(m[1])}: switch to the elbow-out arm posture, item ${m[2]}° from vertical, line up over the foot point and lower straight down (whole path collision-checked: counter, both walls, cups and standing items)`],
  [new RegExp(`^${I}没成（(.+)）→ 重看再试（规则）$`), (m) => `${it(m[1])} failed (${tr(m[2])}) → look again and retry (rule)`],
  [new RegExp(`^看图判断 · ${I}：(✓ 成了|✗ 没成)（把握 (\\d+)%，([\\d.]+) s）—— (.+)$`), (m) => {
    const j = JUDGE[m[5]];
    return j && `Image check · ${it(m[1])}: ${m[2].startsWith('✓') ? '✓ done' : '✗ failed'} (confidence ${m[3]}%, ${m[4]} s) — ${j}`;
  }],
  [/^((?:[^→：]+→)+[^→：]+)$/, (m) => { const a = m[1].split(/\s*→\s*/).map(step); return a.every(Boolean) ? (a[0][0].toUpperCase() + a[0].slice(1) + (a.length > 1 ? ' → ' + a.slice(1).join(' → ') : '')) : null; }],
  [new RegExp(`^${I}：((?:[^→]+→)+[^→]+)$`), (m) => { const a = m[2].split(/\s*→\s*/).map(step); return a.every(Boolean) ? `${it(m[1])}: ${a.join(' → ')}` : null; }],
  [/^｜每件：规划 → 执行 → 复看，失败重试 (\d+) 次；电机 ≥ (\d+)°C 歇 (\d+)s$/, (m) => ` | per item: plan → execute → check, ${m[1]} ${m[1] === '1' ? 'retry' : 'retries'} on failure; motors ≥ ${m[2]}°C rest ${m[3]} s`],
  [/^JSON 写错了：(.*)$/s, (m) => `Invalid JSON: ${m[1]}`],
  [/^已保存为 v(\d+)，下一轮整理生效$/, (m) => `Saved as v${m[1]}; applies from the next run`],
  [/^没保存：(.*)$/s, (m) => `Not saved: ${m[1]}`],
  [/^([\w+]+)：(.+)$/, (m) => `${m[1]}: ${tr(m[2])}`],
  [/　/, (m) => m.input.split('　').map((x) => tr(x)).join('   ')],
];

const cache = new Map();
const missed = new Set();
/** 一句中文 → 英文；换不了照原样返回。 */
export function tr(s) {
  if (!EN || s == null || !CJK.test(s)) return s;
  if (cache.has(s)) return cache.get(s);
  const lead = s.match(/^\s*/)[0], tail = s.match(/\s*$/)[0], core = s.trim();
  let out = WORDS[core];
  if (out == null) for (const [re, f] of RULES) { const m = core.match(re); if (m) { out = f(m); break; } }
  if (out == null) out = toEnglish(core);
  if (out == null) { missed.add(core); out = core; }
  out = lead + out + tail;
  cache.set(s, out);
  return out;
}

const SKIP = new Set(['SCRIPT', 'STYLE', 'TEXTAREA']);
function walk(root) {
  const w = document.createTreeWalker(root, NodeFilter.SHOW_TEXT, { acceptNode: (n) => (SKIP.has(n.parentNode?.nodeName) ? NodeFilter.FILTER_REJECT : NodeFilter.FILTER_ACCEPT) });
  for (let n; (n = w.nextNode());) text(n);
  if (root.querySelectorAll) for (const e of [root, ...root.querySelectorAll('[title],[placeholder],[alt]')]) attrs(e);
}
/** 整理助手里那排物品格子窄，用短名（可折行）。 */
const CHIP = { 牙膏: 'Tooth paste', 黑牙刷: 'Black brush', 米色牙刷: 'Cream brush', 米牙刷: 'Cream brush', 洗面奶: 'Cleanser', 洗手液: 'Hand wash', 进行中: 'Doing' };
// 只在真的换了时才写回：写回会再触发一次 MutationObserver，原样写回就成了死循环
function text(n) {
  if (!CJK.test(n.nodeValue)) return;
  const t = (n.parentElement?.closest?.('.it') && CHIP[n.nodeValue.trim()]) || tr(n.nodeValue);
  if (t !== n.nodeValue) n.nodeValue = t;
}
function attrs(e) {
  for (const a of ['title', 'placeholder', 'alt']) { const v = e.getAttribute?.(a); if (v && CJK.test(v)) { const t = tr(v); if (t !== v) e.setAttribute(a, t); } }
}

if (EN && typeof document !== 'undefined') {
  window.__untranslated = missed;
  document.documentElement.lang = 'en';
  // 画布
  const P = CanvasRenderingContext2D.prototype, fill = P.fillText, measure = P.measureText, stroke = P.strokeText;
  P.fillText = function (t, ...a) { return fill.call(this, tr(String(t)), ...a); };
  P.strokeText = function (t, ...a) { return stroke.call(this, tr(String(t)), ...a); };
  P.measureText = function (t) { return measure.call(this, tr(String(t))); };
  const start = () => {
    if (CJK.test(document.title)) document.title = tr(document.title);
    walk(document.body);
    new MutationObserver((ms) => {
      for (const m of ms) {
        if (m.type === 'characterData') text(m.target);
        else if (m.type === 'attributes') attrs(m.target);
        else for (const n of m.addedNodes) { if (n.nodeType === 3) text(n); else if (n.nodeType === 1) walk(n); }
      }
    }).observe(document.body, { subtree: true, childList: true, characterData: true, attributes: true, attributeFilter: ['title', 'placeholder', 'alt'] });
  };
  if (document.body) start(); else addEventListener('DOMContentLoaded', start);
}

/** 流程编辑器：英文版显示时把 JSON 里的中文字段换成英文；保存时没改过的字段换回原来的中文。 */
export function trJson(v) {
  if (!EN) return v;
  if (typeof v === 'string') return tr(v);
  if (Array.isArray(v)) return v.map(trJson);
  if (v && typeof v === 'object') return Object.fromEntries(Object.entries(v).map(([k, x]) => [k, trJson(x)]));
  return v;
}
export function untrJson(edited, orig) {
  if (!EN) return edited;
  if (typeof edited === 'string') return typeof orig === 'string' && edited === tr(orig) ? orig : edited;
  if (Array.isArray(edited)) return edited.map((x, i) => untrJson(x, Array.isArray(orig) ? orig[i] : undefined));
  if (edited && typeof edited === 'object') return Object.fromEntries(Object.entries(edited).map(([k, x]) => [k, untrJson(x, orig && typeof orig === 'object' ? orig[k] : undefined)]));
  return edited;
}
