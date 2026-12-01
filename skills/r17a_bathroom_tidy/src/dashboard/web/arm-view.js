/**
 * URDF 渲染：按真实安装关系搭场景。
 *
 * 真实布置（config/base.yaml 的 layout）：
 *   地面 y=0
 *   台面 y=top_z (0.80 m)
 *   机械臂 base_link 装在台面立柱上，y=arm_base_z (0.826 m)
 *   墙面在 x = wall_face_x (-0.62)，物品那排在 x≈-0.40~-0.48
 *
 * 关节角按 joint_order 顺序给（rad）。
 */
import * as THREE from 'three';
const INFO_H = { toothpaste: 0.20, cleanser: 0.14, handwash: 0.17, brush_black: 0.185, brush_cream: 0.185 };
import { STLLoader } from 'three/addons/loaders/STLLoader.js';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';

// URDF 的 rpy 是固定轴 X→Y→Z，three.js 内禀等效顺序是 'ZYX'。
// 写成 'XYZ' 会让 J1/J7/Dex1 的安装角度全部错位。
const rpyToQuat = (r, p, y) =>
  new THREE.Quaternion().setFromEuler(new THREE.Euler(r, p, y, 'ZYX'));

export class ArmView {
  constructor(canvas, layout = {}) {
    this.canvas = canvas;
    this.layout = {
      ...layout,
      top_z: layout.top_z ?? 0.80,
      arm_base_z: layout.arm_base_z ?? 0.826,
      wall_face_x: layout.wall_face_x ?? -0.62,
    };
    this.real = !!layout.real;

    this.renderer = new THREE.WebGLRenderer({ canvas, antialias: true, alpha: false });
    this.renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
    this.renderer.shadowMap.enabled = true;
    this.renderer.shadowMap.type = THREE.PCFSoftShadowMap;

    this.scene = new THREE.Scene();
    // 浅色主题下用柔和的摄影棚底色（和磨砂卡片一个调子），深色主题保持原来的深底
    this.dark = matchMedia('(prefers-color-scheme: dark)').matches;
    const bg = this.dark ? 0x05070a : 0xe9edf4;
    this.scene.background = new THREE.Color(bg);
    this.scene.fog = new THREE.Fog(bg, 2.6, 5.0);

    this.camera = new THREE.PerspectiveCamera(38, 1, 0.01, 30);
    this.controls = new OrbitControls(this.camera, canvas);
    this.controls.enableDamping = true;
    this.controls.dampingFactor = 0.08;
    this.controls.minDistance = 0.3;
    this.controls.maxDistance = 3;
    this.controls.maxPolarAngle = Math.PI * 0.52;

    // 必须在 _environment() 之前初始化：_addProps 会往里 push
    this.root = null;
    this.joints = {};
    this.order = [];
    this.props = [];
    this.loader = new STLLoader();
    this._meshes = new Map();

    this._lights();
    this._environment();

    this._resize();
    addEventListener('resize', () => this._resize());
    this._tick();
  }

  _lights() {
    this.scene.add(this.dark ? new THREE.HemisphereLight(0xbcd4ff, 0x121a26, 1.15) : new THREE.HemisphereLight(0xffffff, 0xc9d3e2, 1.25));

    const key = new THREE.DirectionalLight(0xffffff, 2.1);
    key.position.set(1.4, 2.6, 1.8);
    key.castShadow = true;
    key.shadow.mapSize.set(2048, 2048);
    const d = 0.9;
    Object.assign(key.shadow.camera, { left: -d, right: d, top: d, bottom: -d, near: 0.1, far: 6 });
    key.shadow.bias = -0.0008;
    this.scene.add(key);

    const fill = new THREE.DirectionalLight(0x6ea8ff, 0.85);
    fill.position.set(-1.8, 1.2, -1.4);
    this.scene.add(fill);

    const rim = new THREE.DirectionalLight(0xa78bfa, 0.5);
    rim.position.set(0.4, 0.6, -2.2);
    this.scene.add(rim);
  }

  _environment() {
    const { top_z, wall_face_x } = this.layout;
    // 台面范围直接来自仿真的 vanity_r1_layout.py
    const frontX = this.layout.front_x ?? 0.112;
    const endY = this.layout.end_y ?? -0.42;
    const farY = this.layout.far_y ?? 0.80;
    const tableW = frontX - wall_face_x;       // 沿 x，约 0.73 m
    const tableD = farY - endY;                // 沿 y(z)，约 1.22 m
    const cx = (wall_face_x + frontX) / 2;
    const cz = (endY + farY) / 2;

    // 地面
    const floor = new THREE.Mesh(
      new THREE.PlaneGeometry(6, 6),
      new THREE.MeshStandardMaterial({ color: this.dark ? 0x0a0e14 : 0xe3e8f0, roughness: 0.95, metalness: 0.0 }),
    );
    floor.rotation.x = -Math.PI / 2;
    floor.receiveShadow = true;
    this.scene.add(floor);

    const grid = this.dark ? new THREE.GridHelper(3, 30, 0x1b2634, 0x121a24) : new THREE.GridHelper(3, 30, 0xcfd6e2, 0xd9dfe9);
    grid.position.y = 0.001;
    this.scene.add(grid);

    if (this.real) {
      // 真机：只有一张台面（高度是指尖轻触量的），底座在台面中间偏前。墙、窗台、台盆都是仿真里的东西，不画。
      const t = new THREE.Mesh(
        new THREE.BoxGeometry(0.86, 0.04, 1.04),
        new THREE.MeshStandardMaterial({ color: this.dark ? 0xe4e7eb : 0xfbfcfe, roughness: 0.55, metalness: 0.02 }),
      );
      t.position.set(-0.22, top_z - 0.02, 0);
      t.receiveShadow = true;
      this.scene.add(t);
      const e = new THREE.LineSegments(
        new THREE.EdgesGeometry(t.geometry),
        new THREE.LineBasicMaterial({ color: this.dark ? 0x7d8794 : 0xaab4c4, transparent: true, opacity: 0.6 }),
      );
      e.position.copy(t.position);
      this.scene.add(e);
      return;
    }

    // 白色石材台面
    const table = new THREE.Mesh(
      new THREE.BoxGeometry(tableW, 0.04, tableD),
      new THREE.MeshStandardMaterial({ color: 0xd8dde3, roughness: 0.62, metalness: 0.04 }),
    );
    table.position.set(cx, top_z - 0.02, cz);
    table.castShadow = table.receiveShadow = true;
    this.scene.add(table);

    const edge = new THREE.LineSegments(
      new THREE.EdgesGeometry(table.geometry),
      new THREE.LineBasicMaterial({ color: 0x7d8794, transparent: true, opacity: 0.5 }),
    );
    edge.position.copy(table.position);
    this.scene.add(edge);

    // 后墙（x = wall_face_x）
    const wall = new THREE.Mesh(
      new THREE.PlaneGeometry(tableD + 0.6, 1.1),
      new THREE.MeshStandardMaterial({ color: 0xe9ecf0, roughness: 0.88 }),
    );
    wall.position.set(wall_face_x, top_z + 0.35, cz);
    wall.rotation.y = Math.PI / 2;
    wall.receiveShadow = true;
    this.scene.add(wall);

    const sill = new THREE.Mesh(
      new THREE.BoxGeometry(0.10, 0.05, tableD),
      new THREE.MeshStandardMaterial({ color: 0x1e1f22, roughness: 0.55, metalness: 0.15 }),
    );
    sill.position.set(wall_face_x + 0.05, top_z + 0.025, cz);
    sill.castShadow = sill.receiveShadow = true;
    this.scene.add(sill);

    // 不放底座板和道具：URDF 里 base_link 本身就是机械臂的安装底座，
    // 台面保持干净，只显示机械臂本体。
  }

  /** 道具层：真机模式下不画任何虚拟物品，保持画面和实际台面一致。 */
  _addProps() {
    // 台盆只画一圈盆沿，作为位置参考
    const tz = this.layout.top_z;
    const basin = this.layout.basin_xy;
    const basinSize = this.layout.basin_size;
    if (!basin || !basinSize) return;

    const rim = new THREE.Mesh(
      new THREE.BoxGeometry(basinSize[0], 0.012, basinSize[1]),
      new THREE.MeshStandardMaterial({ color: 0xf2f4f7, roughness: 0.35, metalness: 0.02 }),
    );
    rim.position.set(basin[0], tz + 0.007, basin[1]);
    this.scene.add(rim);
  }

  _resize() {
    const { clientWidth: w, clientHeight: h } = this.canvas.parentElement
      ? { clientWidth: this.canvas.clientWidth, clientHeight: this.canvas.clientHeight }
      : { clientWidth: 0, clientHeight: 0 };
    if (!w || !h) return;
    this.renderer.setSize(w, h, false);
    this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
  }

  _tick = () => {
    this.controls.update();
    this.renderer.render(this.scene, this.camera);
    requestAnimationFrame(this._tick);
  };

  _material() {
    return new THREE.MeshStandardMaterial({
      color: 0xaeb9c9, metalness: 0.42, roughness: 0.44,
    });
  }

  _loadMesh(name) {
    if (this._meshes.has(name)) return this._meshes.get(name);
    const p = new Promise((resolve) => {
      this.loader.load(`/mesh/${name}`, (geo) => { geo.computeVertexNormals(); resolve(geo); },
        undefined, () => resolve(null));
    });
    this._meshes.set(name, p);
    return p;
  }

  /** 按 URDF 建树：joint 一个 Group（绕 axis 转），子 link 的 mesh 挂在下面。 */
  async build(urdf) {
    if (this.root) this.scene.remove(this.root);
    this.root = new THREE.Group();
    // 整个臂抬到台面底板上。URDF 的 base_link 网格底面正好在 -0.026，
    // arm_base_z(0.826) + (-0.026) = top_z(0.800)，与台面严格共面 →
    // 会 z-fighting 出现穿模条纹。抬 1.5 mm 让它稳稳坐在底板之上。
    this.root.position.y = this.layout.arm_base_z + 0.0015;
    // base_link（z 朝上，物品在 -x 一侧，+y 是腕部相机画面的右边）→ three.js（Y 朝上）：
    // 只绕 x 转 -90°，即 (x, y, z)_base → (x, z, -y)_three。base 的 -x 落在世界 -X，和腕部相机看出去的方向一致。
    // 以前这里还多绕了竖直轴 -90°（当时以为 URDF 零位时臂沿 -y 伸出），整条臂在画面里横了过来；
    // 2026-11-20 对着真机核对后去掉。符号仍可用 URL 参数覆盖：?rx=-90&ry=0
    const qs = new URLSearchParams(location.search);
    const rxDeg = parseFloat(qs.get('rx') ?? '-90');
    const ryDeg = parseFloat(qs.get('ry') ?? '0');
    const mount = new THREE.Quaternion()
      .setFromAxisAngle(new THREE.Vector3(0, 1, 0), ryDeg * Math.PI / 180)
      .multiply(
        new THREE.Quaternion().setFromAxisAngle(
          new THREE.Vector3(1, 0, 0), rxDeg * Math.PI / 180),
      );
    this.root.quaternion.copy(mount);
    this.mountAngles = { rx: rxDeg, ry: ryDeg };
    this.scene.add(this.root);

    // 世界模型画在这个组里：和 base_link 同一个坐标系（z 朝上、单位米），物品的坐标直接用
    if (this.world) this.scene.remove(this.world);
    this.world = new THREE.Group();
    this.world.position.y = this.layout.arm_base_z;
    this.world.quaternion.copy(mount);
    this.scene.add(this.world);
    if (this._lastWorld) this.setWorld(this._lastWorld);

    this.joints = {};
    this.links = {};                                  // link 名 → 它的坐标系节点（tcp 用来算夹爪中心）
    this.order = urdf.joint_order;

    const { links, joints } = urdf;
    const childSet = new Set(Object.values(joints).map((j) => j.child));
    const rootLink = Object.keys(links).find((n) => !childSet.has(n)) || 'base_link';

    const mat = this._material();

    const buildLink = async (linkName, parentNode) => {
      const link = links[linkName];
      this.links[linkName] = parentNode;
      if (!link) return;
      if (link.mesh) {
        const geo = await this._loadMesh(link.mesh);
        if (geo) {
          const mesh = new THREE.Mesh(geo, mat);
          mesh.position.fromArray(link.origin);
          mesh.quaternion.copy(rpyToQuat(...link.rpy));
          mesh.castShadow = true;
          mesh.receiveShadow = true;
          parentNode.add(mesh);
        }
      }
      for (const j of Object.values(joints)) {
        if (j.parent !== linkName) continue;
        const jn = new THREE.Group();
        jn.position.fromArray(j.xyz);
        jn.quaternion.copy(rpyToQuat(...j.rpy));
        parentNode.add(jn);

        const rot = new THREE.Group();
        jn.add(rot);
        if (j.type === 'revolute' || j.type === 'continuous' || j.type === 'prismatic') {
          this.joints[j.name] = {
            node: rot,
            axis: new THREE.Vector3().fromArray(j.axis).normalize(),
            type: j.type, lower: j.lower, upper: j.upper,
          };
        }
        const holder = new THREE.Group();
        rot.add(holder);
        await buildLink(j.child, holder);
      }
    };

    await buildLink(rootLink, this.root);
    this.fit();
  }

  /** 夹爪开口（米，0 合 .. 0.08 开）：两根手指各走一半。 */
  setGripper(gap) {
    if (gap == null) return;
    const q = Math.max(0, Math.min(0.041, gap / 2 + 0.001));
    for (const n of ['dex1_finger_joint_1', 'dex1_finger_joint_2']) {
      const j = this.joints[n];
      if (j) j.node.position.copy(j.axis.clone().multiplyScalar(q));
    }
  }

  setJoints(q) {
    if (!q) return;
    this.order.forEach((name, i) => {
      const j = this.joints[name];
      if (!j || q[i] == null) return;
      if (j.type === 'prismatic') j.node.position.copy(j.axis.clone().multiplyScalar(q[i]));
      else j.node.quaternion.setFromAxisAngle(j.axis, q[i]);
    });
    this._placeHeld();
  }

  /** 夹爪中心（tcp）在 base_link 下的位置 [x, y, z]（米）；模型还没建好时返回 null。 */
  tcp() {
    const n = this.links?.tcp;
    if (!n || !this.world) return null;
    this.scene.updateMatrixWorld(true);
    const v = this.world.worldToLocal(n.getWorldPosition(new THREE.Vector3()));
    return [v.x, v.y, v.z];
  }

  /** 夹着的东西跟着夹爪走：竖着挂在指间，上端露出指尖约 1/4。 */
  _placeHeld() {
    const h = this._heldNode, p = h && this.tcp();
    if (p) h.node.position.set(p[0], p[1], p[2] - h.h * 0.75);
  }

  // -------------------------------------------------------------------------
  // 世界模型：记得的摆放（线框）、现在看到的（实体）、从现在到目标的箭头、计划的步骤号
  // -------------------------------------------------------------------------

  _label(text, color = '#1d1d1f', bg = 'rgba(255,255,255,.92)', dot = null) {
    // 高分辨率画（44 px 字）再缩小贴上去：拉近看也不糊。dot = 前面的状态色点（绿 在位 / 橙 待整理 / 红 有问题）
    const pad = 16, fs = 44, dr = dot ? 11 : 0, dgap = dot ? 14 : 0;
    const c = document.createElement('canvas');
    const g = c.getContext('2d');
    const f = `650 ${fs}px -apple-system, "PingFang SC", "Noto Sans CJK SC", "Microsoft YaHei", sans-serif`;
    g.font = f;
    c.width = Math.ceil(g.measureText(text).width) + pad * 2 + dr * 2 + dgap;
    c.height = fs + pad * 2;
    g.font = f;
    g.shadowColor = 'rgba(0,0,0,.22)'; g.shadowBlur = 8; g.shadowOffsetY = 2;
    g.fillStyle = bg;
    g.beginPath();
    g.roundRect(4, 4, c.width - 8, c.height - 10, (c.height - 10) / 2);
    g.fill();
    g.shadowColor = 'transparent';
    if (dot) { g.fillStyle = dot; g.beginPath(); g.arc(pad + dr + 2, c.height / 2 - 1, dr, 0, 7); g.fill(); }
    g.fillStyle = color;
    g.textBaseline = 'middle';
    g.fillText(text, pad + dr * 2 + dgap, c.height / 2);
    const tex = new THREE.CanvasTexture(c);
    tex.colorSpace = THREE.SRGBColorSpace;
    const sp = new THREE.Sprite(new THREE.SpriteMaterial({ map: tex, depthTest: false, transparent: true }));
    const k = 0.00068 * 30 / 44;
    sp.scale.set(c.width * k, c.height * k, 1);
    sp.renderOrder = 10;
    return sp;
  }

  _ring(r, z, color, opacity = 0.6, w = 0.002) {
    const m = new THREE.Mesh(
      new THREE.RingGeometry(r - w, r + w, 96, 1, Math.PI * 0.5, Math.PI),     // 只画前半圈（-x 一侧）
      new THREE.MeshBasicMaterial({ color, transparent: true, opacity, side: THREE.DoubleSide }),
    );
    m.position.z = z;
    return m;
  }

  setWorld(w) {
    this._lastWorld = w;
    if (!this.world || !w || !w.memory) return;
    const G = this.world;
    this._heldNode = null;
    while (G.children.length) {
      const o = G.children.pop();
      o.traverse?.((n) => { n.geometry?.dispose?.(); n.material?.map?.dispose?.(); n.material?.dispose?.(); });
    }
    const tz = (w.table_z ?? -0.022) + 0.0015;
    const STATUS_ZH = { placed: '刚放下', ok: '在位', moved: '挪了', lying: '躺着', inverted: '倒扣', out_of_cup: '在杯外', unknown: '不确定', missing: '没看到' };

    // 可达区域：底座跟前（够不着低处）、舒服的工作带、最远
    const z = w.zones || {};
    if (z.near) G.add(this._ring(z.near, tz, 0xd93025, 0.45));
    if (z.work) { G.add(this._ring(z.work[0], tz, 0x28a745, 0.5)); G.add(this._ring(z.work[1], tz, 0x28a745, 0.5)); }
    if (z.reach) G.add(this._ring(z.reach, tz, 0x86868b, 0.45));

    // 坐标轴（画在台面上，底座前面）：x 红、y 绿
    for (const [dir, col, name] of [[[-1, 0, 0], 0xd93025, '-x 前'], [[0, 1, 0], 0x28a745, '+y 右']]) {
      const a = new THREE.ArrowHelper(new THREE.Vector3(...dir), new THREE.Vector3(0, 0, tz + 0.002), 0.12, col, 0.02, 0.012);
      G.add(a);
      const l = this._label(name, '#fff', col === 0xd93025 ? 'rgba(217,48,37,.9)' : 'rgba(40,167,69,.9)');
      l.position.set(dir[0] * 0.14, dir[1] * 0.14, tz + 0.02);
      l.scale.multiplyScalar(0.6);
      G.add(l);
    }

    for (const ob of w.obstacles || []) {
      const b = new THREE.Mesh(
        new THREE.BoxGeometry(...ob.size),
        new THREE.MeshStandardMaterial({ color: 0xb58a5a, roughness: 0.9, transparent: true, opacity: 0.55 }),
      );
      b.position.set(...ob.center);
      b.rotation.z = ob.yaw || 0;
      G.add(b);
      const l = this._label(ob.name, '#5a4226');
      l.position.set(ob.center[0], ob.center[1], ob.center[2] + ob.size[2] / 2 + 0.03);
      l.scale.multiplyScalar(0.7);
      G.add(l);
    }

    const upright = (r, h, color, opts = {}) => {
      // three 的圆柱轴是 Y：绕 x 转 90° 立到 base 的 z 上
      const m = new THREE.Mesh(
        new THREE.CylinderGeometry(opts.rTop ?? r, opts.rBottom ?? r, h, 28, 1, !!opts.open),
        new THREE.MeshStandardMaterial({ color, roughness: 0.55, metalness: 0.05, ...opts.mat }),
      );
      m.rotation.x = Math.PI / 2;
      return m;
    };

    // 记得的摆放：线框 + 台面上的虚线圈
    for (const [name, m] of Object.entries(w.memory)) {
      if (m.inside) continue;                                   // 杯子里的东西跟着杯子，不单画
      const r = (m.w || 0.05) / 2, h = m.h || 0.1;
      const pad = new THREE.Mesh(new THREE.CircleGeometry(r + 0.003, 48),
        new THREE.MeshBasicMaterial({ color: m.color, transparent: true, opacity: 0.13, depthWrite: false }));
      pad.position.set(m.xy[0], m.xy[1], tz + 0.0004);
      G.add(pad);
      const foot = new THREE.Mesh(new THREE.RingGeometry(r + 0.003, r + 0.006, 48),
        new THREE.MeshBasicMaterial({ color: m.color, transparent: true, opacity: 0.9, side: THREE.DoubleSide }));
      foot.position.set(m.xy[0], m.xy[1], tz + 0.0005);
      G.add(foot);
    }

    // 现在看到的（位置记忆）：形状按实物简化，透明度 = 这条记忆的可信度
    const stepOf = {};
    let labelN = 0;
    for (const p of w.plan || []) stepOf[p.item] = p;
    const std = (color, opacity, extra = {}) => new THREE.MeshStandardMaterial({ color, roughness: 0.5, metalness: 0.02,
      transparent: opacity < 0.99, opacity, ...extra });
    const cyl = (rTop, rBot, h, mat, open = false) => { const m = new THREE.Mesh(new THREE.CylinderGeometry(rTop, rBot, h, 32, 1, open), mat); m.rotation.x = Math.PI / 2; return m; };
    const WHITE = 0xf4f5f7;
    // 立着的各件：原点在台面，+z 朝上
    const model = (name, o, col, op) => {
      const g = new THREE.Group();
      const add = (m, z) => { m.position.z = z; g.add(m); return m; };
      if (name.startsWith('cup')) {
        add(cyl(o.w / 2, o.w / 2 * 0.7, o.h, std(col, op * 0.82, { side: THREE.DoubleSide }), true), o.h / 2);
        add(cyl(o.w / 2 * 0.7, o.w / 2 * 0.7, 0.003, std(col, op)), 0.002);
        if (name === 'cup_pink') {                                // 把手
          const h = new THREE.Mesh(new THREE.TorusGeometry(o.h * 0.26, 0.006, 10, 24, Math.PI), std(col, op));
          h.rotation.set(Math.PI / 2, 0, -Math.PI / 2); h.position.set(o.w / 2 * 0.86, 0, o.h * 0.5); g.add(h);
        }
      } else if (name === 'handwash') {
        add(cyl(o.w / 2 * 0.8, o.w / 2, o.h * 0.68, std(WHITE, op)), o.h * 0.34);
        add(cyl(0.012, 0.016, o.h * 0.12, std(col, op)), o.h * 0.74);
        const head = new THREE.Mesh(new THREE.BoxGeometry(0.05, 0.018, 0.012), std(col, op)); head.position.set(-0.012, 0, o.h * 0.86); g.add(head);
        add(cyl(o.w / 2 * 0.82, o.w / 2 * 0.82, o.h * 0.2, std(col, op * 0.9)), o.h * 0.3);          // 商标带
      } else if (name === 'cleanser' || name === 'toothpaste') {  // 软管：盖子在下、封尾压扁在上
        const body = new THREE.Mesh(new THREE.CylinderGeometry(o.w / 2 * 0.25, o.w / 2 * 0.62, o.h * 0.82, 24), std(WHITE, op));
        body.rotation.x = Math.PI / 2; body.scale.y = 1; body.position.z = o.h * 0.56; body.scale.set(1, 1, 0.45 + 0.55); g.add(body);
        add(cyl(o.w / 2 * 0.55, o.w / 2 * 0.55, o.h * 0.15, std(name === 'cleanser' ? WHITE : col, op)), o.h * 0.075);
        const band = new THREE.Mesh(new THREE.CylinderGeometry(o.w / 2 * 0.4, o.w / 2 * 0.56, o.h * 0.3, 24), std(col, op));
        band.rotation.x = Math.PI / 2; band.position.z = o.h * 0.5; g.add(band);
      } else {                                                   // 牙刷：细杆 + 刷头
        add(cyl(0.004, 0.005, o.h * 0.8, std(col, op)), o.h * 0.4);
        const head = new THREE.Mesh(new THREE.BoxGeometry(0.012, 0.008, o.h * 0.2), std(col, op)); head.position.z = o.h * 0.9; g.add(head);
      }
      return g;
    };
    for (const [name, o] of Object.entries(w.observed || {})) {
      if (!o.xy) continue;
      if (o.held) {                                              // 正夹在手里：挂在夹爪上，不画在台面
        const node = model(name, o, new THREE.Color(o.color), 1);
        node.traverse?.((n) => { if (n.isMesh) n.castShadow = true; });
        G.add(node);
        this._heldNode = { node, h: o.h || 0.1 };
        continue;
      }
      const st = w.status?.[name]?.status || 'unknown';
      const col = new THREE.Color(o.color);
      const isCup = name.startsWith('cup');
      const op = Math.max(0.28, Math.min(1, 0.3 + 0.7 * (o.conf ?? 0.8)));
      let node, top;
      if (o.inside && w.observed?.[o.inside]?.xy) {                // 插在杯子里：斜靠在杯里，露出上半截
        const c = w.observed[o.inside];
        node = model(name, o, col, op);
        const k = { toothpaste: [0.012, 0.1], brush_black: [-0.012, -0.5], brush_cream: [0.0, 0.5] }[name] || [0, 0];
        node.position.set(c.xy[0] + k[0], c.xy[1] + k[0] * 0.5, tz + 0.004);
        node.rotation.set(0.14 * Math.sin(k[1] * 5), 0.16 * Math.cos(k[1] * 5), 0);
        top = tz + o.h;
      } else if (o.pose === 'standing' || o.pose === 'inverted') {
        node = model(name, o, col, op);
        node.position.set(o.xy[0], o.xy[1], tz);
        if (o.pose === 'inverted') { node.rotation.x = Math.PI; node.position.z = tz + o.h; }
        top = tz + o.h;
      } else if (o.pose === 'lying') {
        const yaw = o.head_dir ? Math.atan2(o.head_dir[1], o.head_dir[0]) : (o.yaw || 0);
        const t = isCup ? o.w : (o.t || 0.03);
        const holder = new THREE.Group();
        const body = model(name, { ...o, h: INFO_H[name] || o.h }, col, op);
        body.rotation.y = Math.PI / 2;                           // 放倒：+z（朝上端）转到 +x
        body.position.x = -(INFO_H[name] || o.h) / 2;
        holder.add(body);
        holder.rotation.z = yaw;
        holder.position.set(o.xy[0], o.xy[1], tz + t / 2);
        node = holder;
        top = tz + t;
      } else {                                                   // 不确定在哪：一团半透明的雾
        node = new THREE.Mesh(new THREE.SphereGeometry(0.028, 20, 14), std(col, 0.22));
        node.position.set(o.xy[0], o.xy[1], tz + 0.028);
        top = tz + 0.05;
      }
      if ((o.conf ?? 1) < 0.99 && o.pose !== 'unknown' && !o.inside) {  // 不确定度：台面上的光晕，越没把握越大
        const r = 0.012 + 0.05 * (1 - (o.conf ?? 0.8));
        const halo = new THREE.Mesh(new THREE.CircleGeometry(r + (isCup ? o.w / 2 : 0.02), 40),
          new THREE.MeshBasicMaterial({ color: col, transparent: true, opacity: 0.16, depthWrite: false }));
        halo.position.set(o.xy[0], o.xy[1], tz + 0.0008);
        G.add(halo);
      }
      node.traverse?.((n) => { if (n.isMesh) n.castShadow = true; });
      G.add(node);

      const step = stepOf[name];
      if (o.inside) continue;                                    // 杯里的不单挂标签
      // 白底深字 + 状态色点：比整块彩色底的小字清楚；相邻的标签一高一低错开
      const l = this._label(`${o.zh} · ${STATUS_ZH[st] || st}${o.conf != null ? ' ' + Math.round(o.conf * 100) + '%' : ''}`,
        this.dark ? '#f5f5f7' : '#1d1d1f', this.dark ? 'rgba(44,44,46,.92)' : 'rgba(255,255,255,.95)',
        st === 'ok' ? '#28a745' : (st === 'lying' || st === 'inverted' || st === 'missing') ? '#ff3b30' : '#ff9f0a');
      l.position.set(o.xy[0], o.xy[1], top + 0.035 + 0.04 * ((labelN = (labelN || 0) + 1) % 2));
      l.scale.multiplyScalar(0.85);
      G.add(l);

      // 现在 → 该去的地方
      const tgt = step?.to || w.memory[name]?.xy;
      if (tgt && st !== 'ok' && Math.hypot(tgt[0] - o.xy[0], tgt[1] - o.xy[1]) > 0.02) {
        const pts = [new THREE.Vector3(o.xy[0], o.xy[1], tz + 0.003), new THREE.Vector3(tgt[0], tgt[1], tz + 0.003)];
        const line = new THREE.Line(new THREE.BufferGeometry().setFromPoints(pts),
          new THREE.LineDashedMaterial({ color: col, dashSize: 0.012, gapSize: 0.008 }));
        line.computeLineDistances();
        G.add(line);
        const d = pts[1].clone().sub(pts[0]);
        const head = new THREE.ArrowHelper(d.clone().normalize(), pts[1].clone().sub(d.clone().setLength(0.03)), 0.03, col, 0.02, 0.012);
        G.add(head);
      }
    }

    this._placeHeld();

    if (w.focus?.xyz) {
      const f = new THREE.Mesh(new THREE.SphereGeometry(0.008, 16, 12), new THREE.MeshBasicMaterial({ color: 0xff3b30 }));
      f.position.set(...w.focus.xyz);
      G.add(f);
      const l = this._label(w.focus.note || '夹点', '#fff', 'rgba(255,59,48,.92)');
      l.position.set(w.focus.xyz[0], w.focus.xyz[1], w.focus.xyz[2] + 0.03);
      l.scale.multiplyScalar(0.6);
      G.add(l);
    }
  }

  /** 俯视 / 斜视切换。 */
  view(kind) {
    const c = new THREE.Vector3(-0.2, this.layout.top_z + 0.05, 0);
    this.controls.target.copy(c);
    // 画面窄的时候站远一点，整张台面都要进画面
    const far = this.camera.aspect < 0.7 ? 1.75 : this.camera.aspect < 1 ? 1.5 : 1.15;     // 整张台面连同四周留白都在画面里
    if (kind === 'top') this.camera.position.set(c.x + 0.001, c.y + 1.25 * far, c.z);
    else this.camera.position.set(c.x + 0.70 * far, c.y + 0.66 * far, c.z + 0.60 * far);
    this.controls.update();
  }

  /** 视角对准台面上的机械臂。相机略高一点俯视，避免贴近台面导致穿模感。 */
  fit() {
    if (!this.root) return;
    if (this.real) { this.camera.near = 0.02; this.camera.updateProjectionMatrix(); return this.view('iso'); }
    this.root.updateMatrixWorld(true);
    const box = new THREE.Box3().setFromObject(this.root);
    if (box.isEmpty()) return;
    const size = box.getSize(new THREE.Vector3());
    const center = box.getCenter(new THREE.Vector3());
    const r = Math.max(size.x, size.y, size.z);

    this.controls.target.set(center.x, this.layout.top_z + r * 0.45, center.z);
    this.camera.position.set(
      center.x + r * 1.35,
      this.layout.top_z + r * 1.35,
      center.z + r * 1.35,
    );
    this.camera.near = Math.max(0.01, r * 0.03);
    this.camera.updateProjectionMatrix();
    this.controls.update();
  }
}
