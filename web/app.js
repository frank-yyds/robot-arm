import * as THREE from 'three';
import { OrbitControls } from './vendor/OrbitControls.js';
import { TransformControls } from './vendor/TransformControls.js';
import { nonBlockingConfirm, nbAlert, nbPrompt, spaceMeansStop, isTypingTarget } from './dialog.js';

// 每次改网页都同时改这里和 web/version.json；刷新后右上角应显示这个版本
const WEB_VERSION = '2026-12-19.67';
const webverEl = document.getElementById('pill-webver');
if (webverEl) webverEl.textContent = `网页 v${WEB_VERSION}`;

// ---------------------------------------------------------------------------
// 场景（B 系：z 向上，单位 mm）
// ---------------------------------------------------------------------------
const canvas = document.getElementById('view');
const renderer = new THREE.WebGLRenderer({ canvas, antialias: true });
renderer.setPixelRatio(Math.min(devicePixelRatio, 2));

const scene = new THREE.Scene();
scene.background = new THREE.Color(0x0a0f15);
scene.fog = new THREE.Fog(0x0a0f15, 2600, 5200);

const camera = new THREE.PerspectiveCamera(45, 1, 1, 20000);
camera.up.set(0, 0, 1);
camera.position.set(-720, -900, 900);

const controls = new OrbitControls(camera, canvas);
controls.target.set(170, 0, 260);
controls.enableDamping = true;
controls.dampingFactor = 0.08;
controls.maxPolarAngle = Math.PI * 0.495;
controls.minDistance = 120;
controls.maxDistance = 4200;

scene.add(new THREE.AmbientLight(0x9fb4c8, 0.85));
const d1 = new THREE.DirectionalLight(0xffffff, 1.5);
d1.position.set(600, -500, 1100);
scene.add(d1);
const d2 = new THREE.DirectionalLight(0x88aaff, 0.5);
d2.position.set(-700, 600, 500);
scene.add(d2);

// 网格
function makeGrid() {
  const pos = [], col = [];
  const cMinor = new THREE.Color(0x1b2836);
  const cMajor = new THREE.Color(0x2c4761);
  const x0 = -200, x1 = 600, y0 = -400, y1 = 400, step = 50;
  for (let x = x0; x <= x1; x += step) {
    pos.push(x, y0, 0, x, y1, 0);
    const c = (x % 200 === 0) ? cMajor : cMinor;
    col.push(c.r, c.g, c.b, c.r, c.g, c.b);
  }
  for (let y = y0; y <= y1; y += step) {
    pos.push(x0, y, 0, x1, y, 0);
    const c = (y % 200 === 0) ? cMajor : cMinor;
    col.push(c.r, c.g, c.b, c.r, c.g, c.b);
  }
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3));
  g.setAttribute('color', new THREE.Float32BufferAttribute(col, 3));
  return new THREE.LineSegments(g, new THREE.LineBasicMaterial({ vertexColors: true }));
}
scene.add(makeGrid());

// 桌面（点击用，不可见）
const plane = new THREE.Mesh(
  new THREE.PlaneGeometry(800, 800),
  new THREE.MeshBasicMaterial({ transparent: true, opacity: 0, depthWrite: false, colorWrite: false })
);
plane.position.set(200, 0, 0);
scene.add(plane);

// B 系坐标轴
const axes = new THREE.Group();
axes.add(new THREE.ArrowHelper(new THREE.Vector3(1, 0, 0), new THREE.Vector3(0, 0, 0), 170, 0xff6b6b, 34, 16));
axes.add(new THREE.ArrowHelper(new THREE.Vector3(0, 1, 0), new THREE.Vector3(0, 0, 0), 170, 0x6bffb0, 34, 16));
axes.add(new THREE.ArrowHelper(new THREE.Vector3(0, 0, 1), new THREE.Vector3(0, 0, 0), 170, 0x6bb6ff, 34, 16));
scene.add(axes);

// ---------------------------------------------------------------------------
// 臂的简化几何
// ---------------------------------------------------------------------------
const UP = new THREE.Vector3(0, 1, 0);

class ArmView {
  constructor(color, opacity) {
    this.group = new THREE.Group();
    this.mat = new THREE.MeshStandardMaterial({
      color, metalness: 0.25, roughness: 0.55,
      transparent: opacity < 1, opacity, depthWrite: opacity >= 1,
    });
    this.sphereMat = this.mat;
    this.caps = [];
    this.base = new THREE.Mesh(new THREE.BoxGeometry(1, 1, 1), this.mat);
    this.group.add(this.base);
    // 30.4 第 5 条：底座按实物画成两段（方块 + 转台柱）
    this.baseParts = [];
    this.basePartsKey = '';
    this.probe = new THREE.Mesh(new THREE.CylinderGeometry(1, 1, 1, 18), this.mat);
    this.group.add(this.probe);
    this.tip = new THREE.Mesh(new THREE.SphereGeometry(1, 12, 10), this.mat);
    this.group.add(this.tip);
    this.axisLine = new THREE.Line(
      new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3()]),
      new THREE.LineBasicMaterial({ color, transparent: opacity < 1, opacity: Math.min(1, opacity + .5) })
    );
    this.group.add(this.axisLine);
    scene.add(this.group);
  }
  setBodies(caps, base, parts) {
    while (this.caps.length < caps.length) {
      const m = new THREE.Mesh(new THREE.CylinderGeometry(1, 1, 1, 14), this.mat);
      const s = new THREE.Mesh(new THREE.SphereGeometry(1, 12, 10), this.sphereMat);
      this.group.add(m); this.group.add(s);
      this.caps.push({ m, s });
    }
    this.caps.forEach((c, i) => {
      if (i >= caps.length) { c.m.visible = c.s.visible = false; return; }
      const b = caps[i];
      const p0 = new THREE.Vector3(...b.p0), p1 = new THREE.Vector3(...b.p1);
      const dir = p1.clone().sub(p0);
      const len = Math.max(0.01, dir.length());
      const mid = p0.clone().add(p1).multiplyScalar(0.5);
      c.m.visible = c.s.visible = true;
      c.m.position.copy(mid);
      c.m.quaternion.setFromUnitVectors(UP, dir.clone().normalize());
      c.m.scale.set(b.r, len, b.r);
      c.s.position.copy(mid);
      c.s.scale.set(b.r, b.r, b.r);
    });
    if (parts && parts.length) {
      // 两段底座：box / cylinder
      this.base.visible = false;
      const key = JSON.stringify(parts);
      if (key !== this.basePartsKey) {
        this.basePartsKey = key;
        this.baseParts.forEach((m) => { this.group.remove(m); m.geometry.dispose(); });
        this.baseParts = parts.map((p) => {
          const geo = (p.shape === 'cylinder')
            ? new THREE.CylinderGeometry(1, 1, 1, 24)
            : new THREE.BoxGeometry(1, 1, 1);
          const m = new THREE.Mesh(geo, this.mat);
          this.group.add(m);
          return m;
        });
      }
      parts.forEach((p, i) => {
        const m = this.baseParts[i];
        if (!m) return;
        m.position.set(...p.center);
        if (p.shape === 'cylinder') m.scale.set(p.radius, p.length, p.radius);
        else m.scale.set(...p.size);
      });
    } else if (base) {
      this.base.visible = true;
      this.base.position.set(...base.center);
      this.base.scale.set(...base.size);
    }
  }
  setProbe(p) {
    if (!p) { this.probe.visible = this.tip.visible = false; return; }
    this.probe.visible = this.tip.visible = true;
    const p0 = new THREE.Vector3(...p.p0), p1 = new THREE.Vector3(...p.p1);
    const dir = p1.clone().sub(p0);
    const len = Math.max(0.01, dir.length());
    const mid = p0.clone().add(p1).multiplyScalar(0.5);
    this.probe.position.copy(mid);
    this.probe.quaternion.setFromUnitVectors(UP, dir.clone().normalize());
    const gkey = `${p.r0.toFixed(2)}|${p.r1.toFixed(2)}|${len.toFixed(1)}`;
    if (this._probeGKey !== gkey) {
      this.probe.geometry.dispose();
      this.probe.geometry = new THREE.CylinderGeometry(Math.max(p.r1, 0.2), Math.max(p.r0, 0.2), len, 18);
      this._probeGKey = gkey;
    }
    const tipR = p.r1 < 2 ? 0.9 : 2.0;
    this.tip.position.copy(p1);
    this.tip.scale.set(tipR, tipR, tipR);
    this.axisLine.geometry.dispose();
    this.axisLine.geometry = new THREE.BufferGeometry().setFromPoints([p0, p1]);
  }
  setScene(s) {
    if (!s) { this.group.visible = false; return; }
    this.group.visible = true;
    this.setBodies(s.capsules, s.base, s.base_parts);
    this.setProbe(s.probe);
  }
}

const actual = new ArmView(0x8fb3d1, 1.0);
const preview = new ArmView(0xffb14e, 0.34);
const calibGhost = new ArmView(0x7fe3ff, 0.25);
calibGhost.group.visible = false;
const markerActual = new THREE.Line(
  new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3()]),
  new THREE.LineBasicMaterial({ color: 0xff4d6d }));
const markerZero = new THREE.Line(
  new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3()]),
  new THREE.LineBasicMaterial({ color: 0xffd166 }));
markerActual.visible = markerZero.visible = false;
scene.add(markerActual); scene.add(markerZero);

function setMarkerLine(line, pts) {
  if (!line) return;
  if (!pts || pts.length < 2) { line.visible = false; return; }
  line.visible = true;
  line.geometry.dispose();
  line.geometry = new THREE.BufferGeometry().setFromPoints(
    pts.map((p) => new THREE.Vector3(Number(p[0]), Number(p[1]), Number(p[2]))));
}

// ---------------------------------------------------------------------------
// 18.1 搁架占位（PC 已用 build123d 建模；这里只按外形包络画）
// ---------------------------------------------------------------------------
const parkGroup = new THREE.Group();
scene.add(parkGroup);
let _parkKey = '';
const SHELF_MAT = new THREE.MeshStandardMaterial({ color: 0x6f7d8c, metalness: 0.1, roughness: 0.85 });
const GROOVE_MAT = new THREE.MeshStandardMaterial({ color: 0x2b333d, metalness: 0.0, roughness: 1.0 });
const TUBE_MAT = new THREE.MeshStandardMaterial({ color: 0x9aa7b4, metalness: 0.5, roughness: 0.4 });

function buildPark(shelf) {
  if (!shelf || !shelf.center) { parkGroup.visible = false; _parkKey = ''; return; }
  const key = JSON.stringify(shelf);
  if (key === _parkKey) return;
  _parkKey = key;
  parkGroup.visible = true;
  while (parkGroup.children.length) parkGroup.remove(parkGroup.children[0]);
  // 45.3 第 1 条：v5 是 U 形等截面件（bxf × byf × height），按截面画；
  // 旧臂 v3 是 V 槽，照原来的包络画。
  if (shelf.bxf && shelf.byf) {
    buildParkV5(shelf);
    return;
  }
  const bx = shelf.base_x / 2, by = shelf.base_y / 2;
  const tx = shelf.top_x / 2, ty = shelf.top_y / 2;
  const H = shelf.height, tip = shelf.groove_tip_z;
  const gw = Math.min((shelf.groove_width || 36) / 2, by);
  const B = [[-bx, -by, 0], [bx, -by, 0], [bx, by, 0], [-bx, by, 0]];
  const Tm = [[-tx, -ty, H], [tx, -ty, H], [tx, ty, H], [-tx, ty, H]];
  const v = [];
  const quad = (a, b, c, d) => v.push(...a, ...b, ...c, ...a, ...c, ...d);
  for (let i = 0; i < 4; i++) {
    const j = (i + 1) % 4;
    quad(B[i], B[j], Tm[j], Tm[i]);
  }
  // 顶面（V 槽两侧的窄条）
  quad([-tx, -ty, H], [tx, -ty, H], [tx, -gw, H], [-tx, -gw, H]);
  quad([-tx, gw, H], [tx, gw, H], [tx, ty, H], [-tx, ty, H]);
  const gBody = new THREE.BufferGeometry();
  gBody.setAttribute('position', new THREE.Float32BufferAttribute(v, 3));
  gBody.computeVertexNormals();
  const body = new THREE.Mesh(gBody, SHELF_MAT);
  body.material.side = THREE.DoubleSide;
  parkGroup.add(body);
  // V 槽两面（深色）
  const vg = [];
  const q2 = (a, b, c, d) => vg.push(...a, ...b, ...c, ...a, ...c, ...d);
  q2([-tx, -gw, H], [tx, -gw, H], [tx, 0, tip], [-tx, 0, tip]);
  q2([-tx, gw, H], [tx, gw, H], [tx, 0, tip], [-tx, 0, tip]);
  const gG = new THREE.BufferGeometry();
  gG.setAttribute('position', new THREE.Float32BufferAttribute(vg, 3));
  gG.computeVertexNormals();
  const groove = new THREE.Mesh(gG, GROOVE_MAT);
  groove.material.side = THREE.DoubleSide;
  parkGroup.add(groove);
  // 铝管占位（停机时前臂 Ø35，轴线 136.6；只在停机姿态显示）
  const tube = new THREE.Mesh(new THREE.CylinderGeometry(17.5, 17.5, 100, 18), TUBE_MAT);
  tube.rotation.z = Math.PI / 2;
  tube.position.set(0, 0, shelf.tube_axis_z || (tip + 27.6));
  tube.visible = false;
  parkGroup.add(tube);
  parkGroup.userData = { shelf, tube };
  parkGroup.position.set(shelf.center[0], shelf.center[1], 0);
  parkGroup.rotation.z = (shelf.rotate_deg || 0) * Math.PI / 180;
}

// 45.3 第 1 条：搁架 v5（U 形托 + A 字架）。网页只是占位：截面尺寸和
// 打印件/搁架_v5/park_rest_v5.py 一致（B 系 = 本地 +胶厚）。等截面件沿 y 拉 40。
// 从下往上：底板（x ±45，高 6）→ 两条 6 mm 斜腿收到 x ±36.93（z 136.8）→
// 竖直外壳到顶 168.8；里面：U 托（平底 16 在 138.8、R18 圆角圆心 (±8, 156.8)、
// 导入斜面 30° 高 12、口宽 65.86）。两侧开窗。底面中线有 3 mm 宽 1.5 深对线槽。
function buildParkV5(shelf) {
  const W = shelf.bxf, D = shelf.byf, H = shelf.height;
  const xBase = W / 2;                                  // 45
  const xHead = (shelf.head_b_x || 73.856) / 2;         // 36.928
  const zBase = shelf.base_t_z != null ? shelf.base_t_z : 6.0;   // 底板顶（含胶）
  const zWin = shelf.window_top_z != null ? shelf.window_top_z : 130.8;
  const zSh = shelf.skirt_top_z != null ? shelf.skirt_top_z : 136.8;
  const zB = shelf.u_floor_z != null ? shelf.u_floor_z : 138.8;
  const rC = shelf.u_corner_r || 18;
  const gFlat = (shelf.flat_b_x || 16) / 2;             // 8
  const xWall = gFlat + rC;                             // 26
  const zO = shelf.u_corner_c_z != null ? shelf.u_corner_c_z : 156.8;
  const xMouth = (shelf.mouth_x || 65.86) / 2;          // 32.93
  const xLeg = shelf.leg_bottom_b_x != null ? shelf.leg_bottom_b_x / 2 : 44.76;
  const yF = -D / 2, yB = D / 2;
  const s = [];
  const tri = (a, b, c) => s.push(...a, ...b, ...c);
  const quad = (a, b, c, d) => { tri(a, b, c); tri(a, c, d); };
  // 外轮廓（x–z）：底板 → 斜腿 → 竖直外壳 → 顶
  const prof = [[-xBase, 0], [xBase, 0], [xLeg, zBase], [-xHead, zSh], [-xHead, H],
                [xHead, H], [xHead, zSh], [xLeg, zBase]];
  // 底面 + 顶面
  quad([-xBase, yF, 0], [xBase, yF, 0], [xBase, yB, 0], [-xBase, yB, 0]);
  quad([-xHead, yF, H], [xHead, yF, H], [xHead, yB, H], [-xHead, yB, H]);
  // 两个端面：外轮廓扇形三角化（中空部分用深色 U 腔盖住）
  for (const y of [yF, yB]) {
    const cx = 0, cz = H * 0.55;
    for (let i = 0; i < prof.length; i++) {
      const a = prof[i], b = prof[(i + 1) % prof.length];
      tri([cx, y, cz], [a[0], y, a[1]], [b[0], y, b[1]]);
    }
  }
  // 斜腿外面 + 两侧竖直外壁
  const outer = [[-xBase, 0], [-xLeg, zBase], [-xHead, zSh], [-xHead, H]];
  for (let i = 0; i + 1 < outer.length; i++) {
    const a = outer[i], b = outer[i + 1];
    quad([a[0], yF, a[1]], [b[0], yF, b[1]], [b[0], yB, b[1]], [a[0], yB, a[1]]);
  }
  for (const sx of [-1, 1]) {
    quad([sx * xHead, yF, zSh], [sx * xHead, yB, zSh],
         [sx * xHead, yB, H], [sx * xHead, yF, H]);
  }
  // 侧面开窗（深色）：两个端面上各一片“窗口”的深色面片，代表省料的洞。
  // ShapeGeometry 在局部 XY 平面里，绕 +X 转 +90° 以后：局部 X→世界 X、
  // 局部 Y→世界 Z，正好落在 x–z 平面上（y 由 position.y 定）。
  const winMat = new THREE.MeshStandardMaterial({ color: 0x333b44, metalness: 0.0, roughness: 1.0 });
  // 窗口：两侧各留 12 mm 壁、底留 10 mm、顶到窗顶 130.8
  for (const sy of [yF, yB]) {
    const w = new THREE.Shape();
    const xLeft = xHead - 12, xRight = xHead - 12;
    const zw0 = zBase + 10, zw1 = zWin;
    w.moveTo(-xLeft, zw0); w.lineTo(xRight, zw0);
    w.lineTo(xRight, zw1); w.lineTo(-xLeft, zw1); w.closePath();
    const g = new THREE.ShapeGeometry(w);
    const m = new THREE.Mesh(g, winMat);
    m.rotation.x = Math.PI / 2;                          // 局部 XY → 世界 XZ
    m.position.y = sy + Math.sign(sy) * 0.2;             // 贴在端面外 0.2（z-fighting 用）
    parkGroup.add(m);
  }
  // U 腔（平底 + R18 圆角 + 导入斜面），画成深色，两个端面各一片
  const a30 = Math.PI / 6;
  const cav = [];
  for (let i = 0; i <= 12; i++) {                       // 右圆角：切线点 (26,156.8) → 平底 (8,138.8)
    const a = -Math.PI / 2 * i / 12;
    cav.push([gFlat + rC * Math.cos(a), zO + rC * Math.sin(a)]);
  }
  cav.push([-gFlat, zB]);                               // 平底
  for (let i = 1; i <= 12; i++) {                       // 左圆角：平底 (-8,138.8) → 切线点 (-26,156.8)
    const a = -Math.PI / 2 - Math.PI / 2 * i / 12;
    cav.push([gFlat + rC * Math.cos(a), zO + rC * Math.sin(a)]);
  }
  cav.push([-xWall, zO], [-xMouth, H], [xMouth, H], [xWall, zO]);
  const cu = [];
  for (const y of [yF, yB]) {
    const cx = 0, cz = zO;
    for (let i = 0; i < cav.length - 1; i++) {
      const a = cav[i], b = cav[i + 1];
      cu.push(cx, y, cz, a[0], y, a[1], b[0], y, b[1]);
    }
  }
  const gOut = new THREE.BufferGeometry();
  gOut.setAttribute('position', new THREE.Float32BufferAttribute(s, 3));
  gOut.computeVertexNormals();
  const body = new THREE.Mesh(gOut, SHELF_MAT);
  body.material.side = THREE.DoubleSide;
  parkGroup.add(body);
  const gU = new THREE.BufferGeometry();
  gU.setAttribute('position', new THREE.Float32BufferAttribute(cu, 3));
  gU.computeVertexNormals();
  const uMesh = new THREE.Mesh(gU, GROOVE_MAT);
  uMesh.material.side = THREE.DoubleSide;
  parkGroup.add(uMesh);
  // 底面中线的对线小槽（3 mm 宽、1.5 深；沿 y 一条，装的时候对 x = 0 那条线）
  const gr = [];
  const gq = (a, b, c, d) => gr.push(...a, ...b, ...c, ...a, ...c, ...d);
  gq([-1.5, yF, 0], [1.5, yF, 0], [1.5, yB, 0], [-1.5, yB, 0]);
  const gGroove = new THREE.BufferGeometry();
  gGroove.setAttribute('position', new THREE.Float32BufferAttribute(gr, 3));
  gGroove.computeVertexNormals();
  const grooveMesh = new THREE.Mesh(gGroove, GROOVE_MAT);
  grooveMesh.material.side = THREE.DoubleSide;
  grooveMesh.position.z = 0.05;
  parkGroup.add(grooveMesh);
  // 铝管占位（停机时前臂 Ø35，轴线在落座管轴高 156.3；只在停机姿态显示）。
  // CylinderGeometry 的轴本来就沿 y = 沿管方向，不用转。
  // 长度取搁架沿管长度（40）多一点，免得占位管子伸出搁架两头太多
  const tube = new THREE.Mesh(new THREE.CylinderGeometry(17.5, 17.5, D + 20, 18), TUBE_MAT);
  tube.position.set(0, 0, shelf.seat_axis_z != null ? shelf.seat_axis_z : zB + rC);
  tube.visible = false;
  parkGroup.add(tube);
  parkGroup.userData = { shelf, tube };
  parkGroup.position.set(shelf.center[0], shelf.center[1], 0);
  parkGroup.rotation.z = (shelf.rotate_deg || 0) * Math.PI / 180;
}

function setParkTube(visible) {
  const u = parkGroup.userData || {};
  if (u.tube) u.tube.visible = !!visible;
}

// 目标标记
const targetGroup = new THREE.Group();
const ring = new THREE.Mesh(
  new THREE.RingGeometry(9, 13, 32),
  new THREE.MeshBasicMaterial({ color: 0xffb14e, side: THREE.DoubleSide, transparent: true, opacity: 0.9 })
);
ring.position.z = 0.5;
const lineMat = new THREE.LineDashedMaterial({ color: 0xffb14e, dashSize: 8, gapSize: 6, transparent: true, opacity: 0.7 });
const vline = new THREE.Line(new THREE.BufferGeometry(), lineMat);
const dot = new THREE.Mesh(new THREE.SphereGeometry(3, 12, 10),
  new THREE.MeshBasicMaterial({ color: 0xffb14e }));
targetGroup.add(ring, dot, vline);
targetGroup.visible = false;
scene.add(targetGroup);

// 20.8：停机实际下降路径（后端给的 TCP 点，橙色虚线）
const descentMat = new THREE.LineDashedMaterial({
  color: 0xffb14e, dashSize: 10, gapSize: 6, transparent: true, opacity: 0.85,
});
const descentLine = new THREE.Line(new THREE.BufferGeometry(), descentMat);
descentLine.visible = false;
scene.add(descentLine);
let _descentKey = '';
function setDescentPath(points) {
  if (!points || points.length < 2) {
    descentLine.visible = false; _descentKey = ''; return;
  }
  const key = JSON.stringify(points);
  if (key === _descentKey) { descentLine.visible = true; return; }
  _descentKey = key;
  const g = new THREE.BufferGeometry().setFromPoints(
    points.map((p) => new THREE.Vector3(p[0], p[1], p[2])));
  descentLine.geometry.dispose();
  descentLine.geometry = g;
  descentLine.computeLineDistances();
  descentLine.visible = true;
}

let _markerKey = '';
function setTargetMarker(t) {
  if (!t) { targetGroup.visible = false; _markerKey = ''; return; }
  targetGroup.visible = true;
  const key = `${t[0].toFixed(1)}|${t[1].toFixed(1)}|${t[2].toFixed(1)}`;
  if (key === _markerKey) return;
  _markerKey = key;
  ring.position.set(t[0], t[1], 0.6);
  dot.position.set(t[0], t[1], t[2]);
  const g = new THREE.BufferGeometry().setFromPoints([
    new THREE.Vector3(t[0], t[1], 0), new THREE.Vector3(t[0], t[1], t[2])
  ]);
  vline.geometry.dispose(); vline.geometry = g; vline.computeLineDistances();
}

// ---------------------------------------------------------------------------
// 3D 拖动抓手（TransformControls）
// ---------------------------------------------------------------------------
const gizmoProxy = new THREE.Object3D();
gizmoProxy.position.set(0, 234, 576.2);
scene.add(gizmoProxy);
const gizmo = new TransformControls(camera, renderer.domElement);
gizmo.setMode('translate');
gizmo.setSize(1.35);
gizmo.space = 'world';
gizmo.translationSnap = 1;      // 1 mm 一格；按住 Shift 可微调（three 默认行为）
gizmo.attach(gizmoProxy);
gizmo.visible = false;
gizmo.enabled = false;
scene.add(gizmo);

let gizmoOn = false;
let gizmoDragging = false;
let gizmoHasTarget = false;
let gizmoTimer = null;
let gizmoLastDrag = 0;
let reachTimer = null;
let reachBusy = false;
let reachSeq = 0;
let lastReach = null;      // 最近一个精确 IK 可达的点
const SAFE_GIZMO = [300.0, 0.0, 200.0];

function clampGizmoTarget() {
  if (!document.getElementById('gizmo-limit').checked) return false;
  const p = gizmoProxy.position;
  let x = p.x, y = p.y, z = p.z, changed = false;
  const zMin = 22.0, zMax = 320.0;
  if (z < zMin) { z = zMin; changed = true; }
  if (z > zMax) { z = zMax; changed = true; }
  // 底座禁区：z<200 时 r>=95
  let r = Math.hypot(x, y);
  if (z < 200 && r < 95) {
    if (r < 1e-6) { x = 95; y = 0; } else { x *= 95 / r; y *= 95 / r; }
    changed = true;
  }
  // 肩点球：手腕（TCP+90z）到 (0,116.5,120.5) 不超过 448
  const sx = 0, sy = 116.5, sz = 120.5, dMax = 448;
  let dx = x - sx, dy = y - sy, dz = (z + 90) - sz;
  const d = Math.hypot(dx, dy, dz);
  if (d > dMax) {
    const k = dMax / d;
    x = sx + dx * k; y = sy + dy * k; z = sz + dz * k - 90;
    changed = true;
  }
  // 夹完再保证 z 和底座禁区
  if (z < zMin) { z = zMin; changed = true; }
  if (z > zMax) { z = zMax; changed = true; }
  r = Math.hypot(x, y);
  if (z < 200 && r < 95) {
    if (r < 1e-6) { x = 95; y = 0; } else { x *= 95 / r; y *= 95 / r; }
    changed = true;
  }
  if (changed) p.set(x, y, z);
  return changed;
}
const hudEl = document.getElementById('gizmo-hud');

function updateGizmoHud() {
  if (!hudEl) return;
  if (!gizmoOn) { hudEl.classList.add('hidden'); return; }
  hudEl.classList.remove('hidden');
  document.getElementById('gh-x').textContent = gizmoProxy.position.x.toFixed(1);
  document.getElementById('gh-y').textContent = gizmoProxy.position.y.toFixed(1);
  document.getElementById('gh-z').textContent = gizmoProxy.position.z.toFixed(1);
}
function setHudStatus(text, cls) {
  const el = document.getElementById('gh-status');
  if (el) { el.textContent = text; el.className = cls || ''; }
}
function scheduleReachCheck() {
  updateGizmoHud();
  if (!gizmoOn) return;
  setHudStatus('检查中…', 'check');
  clearTimeout(reachTimer);
  const seq = ++reachSeq;
  reachTimer = setTimeout(() => checkReach(seq), 180);
}
async function checkReach(seq) {
  if (!gizmoOn || seq !== reachSeq || reachBusy) return;
  reachBusy = true;
  const target = gizmoTargetArray();
  try {
    const r = await apiPost('/api/reach_tcp', {
      target,
      free_yaw: document.getElementById('gizmo-free-yaw').checked,
    });
    if (seq !== reachSeq || !gizmoOn) return;
    if (r.reachable) {
      lastReach = [target[0], target[1], target[2]];
      setHudStatus(`可达 ✓  残差 ${r.pos_err_mm} mm / 轴 ${r.axis_err_deg}°`, 'ok');
    } else {
      const why = r.reason || `残差 ${r.pos_err_mm} mm / 轴 ${r.axis_err_deg}°`;
      setHudStatus('不可达 ✗  ' + why, 'bad');
    }
  } catch (e) {
    if (seq === reachSeq) setHudStatus('检查失败：' + e.message, 'bad');
  } finally {
    reachBusy = false;
    if (seq !== reachSeq && gizmoOn) scheduleReachCheck();
  }
}

function gizmoTargetArray() {
  return [gizmoProxy.position.x, gizmoProxy.position.y, gizmoProxy.position.z];
}

function setGizmoFromTcp(useSafe = false) {
  let t = null;
  if (!useSafe && STATE && STATE.preview && STATE.preview.target) {
    t = STATE.preview.target;
  } else if (!useSafe && STATE && STATE.tcp) {
    t = STATE.tcp;
  } else {
    t = SAFE_GIZMO;
  }
  gizmoProxy.position.set(t[0], t[1], t[2]);
  clampGizmoTarget();
  lastReach = null;
  // 固定住抓手：否则下一次状态推送会把它拉回实际 TCP
  gizmoHasTarget = true;
}

async function gizmoSend(preview, allowSnap = true) {
  if (!gizmoOn || !TOKEN) return;
  const target = gizmoTargetArray();
  const free = document.getElementById('gizmo-free-yaw').checked;
  setHudStatus('规划中…', 'check');
  try {
    const r = await apiPost('/api/move_tcp', {
      target,
      axis: [0, 0, -1],
      yaw: Number(document.getElementById('yaw').value),
      free_yaw: free,
      preview,
    });
    if (r.preview) {
      setTargetMarker(r.preview.target || target);
      if (STATE) STATE.preview = r.preview;
    }
    setHudStatus('可达 · 已预演', 'ok');
    if (!preview) log(`3D 目标 (${target.map((v) => v.toFixed(1)).join(', ')}) 已下发`, 'g');
  } catch (e) {
    if (allowSnap && document.getElementById('gizmo-limit').checked && lastReach) {
      gizmoProxy.position.set(lastReach[0], lastReach[1], lastReach[2]);
      updateGizmoHud();
      log(`目标不可达，已退回上一个可达点 (${lastReach.map((v) => v.toFixed(1)).join(', ')})`, 'w');
      return gizmoSend(preview, false);
    }
    setHudStatus('不可达 · ' + e.message, 'bad');
    log('3D 目标不可达：' + e.message
        + `；目标 (${target.map((v) => v.toFixed(1)).join(', ')})。`
        + '可达大致：z 20…480、水平 ≤455、z<200 时 r≥90（底座区），'
        + '往可达区拖或调 z。', 'b');
  }
}

function scheduleGizmoPreview() {
  gizmoHasTarget = true;
  clearTimeout(gizmoTimer);
  gizmoTimer = setTimeout(() => { if (!gizmoDragging) gizmoSend(true); }, 300);
}

gizmo.addEventListener('dragging-changed', (e) => {
  gizmoDragging = e.value;
  if (e.value) gizmoLastDrag = performance.now();
  controls.enabled = !e.value;
  if (!e.value) {
    setTimeout(() => { gizmoDragging = false; }, 120);
    // 松手：预演模式只画；直接执行模式立即走
    const preview = EXEC_MODE !== 'direct';
    gizmoSend(preview).then(() => {
      if (!preview) log('3D 拖动 → 直接执行', 'g');
      else log('3D 拖动 → 预演；点“执行”下发', 'g');
    });
  }
});

gizmo.addEventListener('objectChange', () => {
  if (!gizmoOn) return;
  if (clampGizmoTarget()) setHudStatus('已夹到可达边界', 'check');
  scheduleReachCheck();
  scheduleGizmoPreview();
});

const gizmoModeEl = document.getElementById('gizmo-mode');
gizmoModeEl.addEventListener('change', () => {
  gizmoOn = gizmoModeEl.checked;
  gizmo.visible = gizmoOn;
  gizmo.enabled = gizmoOn;
  if (gizmoOn) {
    gizmo.attach(gizmoProxy);
    setGizmoFromTcp(true);
    scheduleReachCheck();
    log('3D 拖动已开：拖红/绿/蓝箭头改 x/y/z（1 mm 一格）', 'g');
  } else {
    gizmo.detach();
    updateGizmoHud();
    log('3D 拖动已关', '');
  }
});
document.getElementById('gizmo-reset').addEventListener('click', () => {
  setGizmoFromTcp(false);
  scheduleReachCheck();
  log('抓手已回到当前 TCP（若当前姿态不适合工具向下，会显示不可达）', '');
});
for (const id of ['gizmo-free-yaw', 'gizmo-limit']) {
  document.getElementById(id).addEventListener('change', () => {
    lastReach = null;
    if (gizmoOn) { clampGizmoTarget(); scheduleReachCheck(); }
  });
}
document.getElementById('gizmo-safe').addEventListener('click', () => {
  setGizmoFromTcp(true);
  scheduleReachCheck();
  log('抓手已放到安全点 (300, 0, 200)', 'g');
});

// ---------------------------------------------------------------------------
// 交互 / 客户端
// ---------------------------------------------------------------------------
const raycaster = new THREE.Raycaster();
const pointer = new THREE.Vector2();
let down = null;

// 控制权 / 配置
let CONFIG = null;
let CONFIG_VERSION = '';
let TOKEN = sessionStorage.getItem('arm-token') || '';
let RECOVER_TOKEN = '';   // 心跳失败后保留旧 token，先尝试原 token 立即拿回
let EXEC_MODE = 'preview';
let STATE = null;
let READONLY = true;
let VIEW_ONLY = false;    // 58.2 第 1 条：点了“只查看”——不心跳、不自动抢回控制权，只看
let CLIENT_ID = sessionStorage.getItem('arm-client-id') || '';
if (!CLIENT_ID) {
  CLIENT_ID = 'web-' + Math.random().toString(16).slice(2, 10);
  sessionStorage.setItem('arm-client-id', CLIENT_ID);
}
let sse = null;
let sseOk = false;
let pollTimer = null;
let acquireTimer = null;
let ACQUIRING = false;

async function getJSON(url) {
  const res = await fetch(url, { cache: 'no-store' });
  const j = await res.json().catch(() => ({}));
  if (!res.ok || j.ok === false) throw new Error(j.error || `HTTP ${res.status}`);
  return j;
}

// 39.3 第 1 条：命令（可能等几秒的那种）往返期间，执行器暂停“控制方心跳断了”的判定，
// 否则网页自己发一个等 5 s 的 POST 就会被当成心跳断、原地保持。
// 只对会动臂/要等的命令打暂停；心跳和状态轮询不打。
const HB_PAUSE_SKIP = new Set(['/api/heartbeat', '/api/acquire', '/api/release', '/api/yield',
  '/api/stop', '/api/hb_pause', '/api/touch', '/api/mark']);
function hbPauseId() {
  return 'hb-' + Math.random().toString(16).slice(2, 10) + '-' + Date.now().toString(36);
}
function hbPause(path, on, id) {
  // 52.1 第 6 条：按 id 开始/结束（执行器不再计数）；keepalive：即使页面正在忙也要发出去。
  // 没 token 时执行器会拒（409），但挂起的命令会自己带 token 补一次“开始”（ensurePauseToken）。
  const body = JSON.stringify({ on: !!on, id: id || '', url: path || '',
                                token: TOKEN || '' });
  fetch('/api/hb_pause', {
    method: 'POST', headers: { 'Content-Type': 'application/json' }, body, keepalive: true })
    .catch(() => {});
  return id;
}

// 52.1 第 6 条：/api/hb_pause 要控制方的 token。首次暂停时补发一次带 token 的“开始”
// （同一个 id，重复开始无害：执行器按 id 记，到时自动结束）。
function ensurePauseToken(id) {
  if (!TOKEN || PAUSE_TOKEN_SENT.has(id)) return;
  PAUSE_TOKEN_SENT.add(id);
  fetch('/api/hb_pause', {
    method: 'POST', headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({ on: true, id, token: TOKEN, url: 'token-retry' }),
    keepalive: true,
  }).catch(() => {});
}
const PAUSE_TOKEN_SENT = new Set();

async function postRaw(url, body) {
  const paused = !HB_PAUSE_SKIP.has(url);
  const pid = paused ? hbPauseId() : '';
  if (paused) hbPause(url, true, pid);
  try {
    const res = await fetch(url, {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(body || {}),
    });
    if (paused) ensurePauseToken(pid);      // 52.1 第 6 条：有 token 了再补一次“开始”
    const j = await res.json().catch(() => ({}));
    if (!res.ok || j.ok === false) throw new Error(j.error || `HTTP ${res.status}`);
    return j;
  } finally {
    if (paused) hbPause(url, false, pid);
  }
}

async function apiPost(url, body = {}) {
  if (!TOKEN) throw new Error('没有控制权（只读）');
  return postRaw(url, { ...body, token: TOKEN, config_version: CONFIG_VERSION });
}

// 正常关闭/刷新页面时主动释放，避免“不自动释放”后控制权永远占着。
// 崩溃/断网不会触发，这种情况按设计保留控制权，需重启执行器。
window.addEventListener('beforeunload', () => {
  const t = TOKEN || RECOVER_TOKEN;
  if (!t) return;
  try {
    navigator.sendBeacon('/api/release',
      new Blob([JSON.stringify({ token: t })], { type: 'application/json' }));
  } catch (_) { /* ignore */ }
});

// ---------------------------------------------------------------------------
// 初始化：配置版本 → 控制权 → SSE / 心跳
// ---------------------------------------------------------------------------
async function init() {
  try {
    CONFIG = await getJSON('/api/config');
    CONFIG_VERSION = CONFIG.config_version;
    // 直接读静态 version.json，避免执行器缓存导致的“服务器版本”误报
    try {
      const ver = await getJSON('/version.json');
      if (ver.version && ver.version !== WEB_VERSION) {
        if (webverEl) {
          webverEl.textContent = `网页 v${WEB_VERSION} → 最新 ${ver.version}，请刷新`;
          webverEl.classList.add('bad');
          webverEl.title = '浏览器里是旧版网页，按 Cmd+Shift+R 强制刷新';
        }
        log(`网页 ${WEB_VERSION} ≠ 服务器静态 ${ver.version}，请 Cmd+Shift+R`, 'b');
      }
    } catch (_) { /* 没有 version.json 就算了 */ }
    EXEC_MODE = CONFIG.exec_mode || 'preview';
    const sc = document.getElementById('speed-scale');
    if (sc && CONFIG.speed_scale != null) sc.value = String(CONFIG.speed_scale);
    if (CONFIG.park && CONFIG.park.shelf) buildPark(CONFIG.park.shelf);
    log(`执行器 config_version = ${CONFIG_VERSION}`, 'g');
  } catch (e) {
    log('读执行器配置失败：' + e.message, 'b');
    setTimeout(init, 2000);
    return;
  }
  await tryAcquire();
  startEvents();
  setInterval(heartbeat, 200);
  updateModeUI();
}

async function tryAcquire() {
  if (ACQUIRING) return;
  ACQUIRING = true;
  try {
    const r = await postRaw('/api/acquire', {
      client_id: CLIENT_ID, config_version: CONFIG_VERSION,
      ...((TOKEN || RECOVER_TOKEN) ? { token: TOKEN || RECOVER_TOKEN } : {}),
    });
    TOKEN = r.token;
    RECOVER_TOKEN = '';
    sessionStorage.setItem('arm-token', TOKEN);
    READONLY = false;
    VIEW_ONLY = false;
    EXEC_MODE = r.exec_mode || EXEC_MODE;
    if (acquireTimer) { clearInterval(acquireTimer); acquireTimer = null; }
    log('取得控制权', 'g');
    updateModeUI();
  } catch (e) {
    READONLY = true;
    log('只读：' + e.message, 'w');
    if (!acquireTimer) {
      acquireTimer = setInterval(async () => {
        if (!READONLY) return;
        try {
          const r = await postRaw('/api/acquire', {
            client_id: CLIENT_ID, config_version: CONFIG_VERSION,
            ...((TOKEN || RECOVER_TOKEN) ? { token: TOKEN || RECOVER_TOKEN } : {}),
          });
          TOKEN = r.token; RECOVER_TOKEN = ''; READONLY = false; VIEW_ONLY = false;
          sessionStorage.setItem('arm-token', TOKEN);
          clearInterval(acquireTimer); acquireTimer = null;
          log('拿到控制权', 'g');
          updateModeUI();
        } catch (_) { /* 继续等 */ }
      }, 2000);
    }
  } finally {
    // 关键：无论成功/失败都要复位，否则心跳失败后再也拿不回来
    ACQUIRING = false;
  }
}

function startEvents() {
  if (sse) sse.close();
  sse = new EventSource('/api/events?client_id=' + encodeURIComponent(CLIENT_ID));
  sse.onopen = () => { sseOk = true; log('状态推送已连接（SSE ≥10 Hz）', 'g'); };
  sse.onmessage = (ev) => {
    try { applyState(JSON.parse(ev.data)); } catch (e) { /* ignore */ }
  };
  sse.onerror = () => {
    sseOk = false;
    if (!pollTimer) {
      pollTimer = setInterval(pollState, 300);
    }
  };
}

async function pollState() {
  try {
    const s = await getJSON('/api/state?client_id=' + encodeURIComponent(CLIENT_ID));
    applyState(s);
  } catch (_) { /* ignore */ }
}

async function heartbeat() {
  if (!TOKEN || VIEW_ONLY) return;
  try {
    await postRaw('/api/heartbeat', { token: TOKEN });
  } catch (e) {
    // 不直接扔掉 token：先拿原 token 试一次 acquire。
    // 页面自己仍是 owner 时后端会原样返回同一个 token，瞬间恢复；
    // 执行器重启（owner=None）也会直接发新 token。
    RECOVER_TOKEN = TOKEN || RECOVER_TOKEN;
    TOKEN = '';
    READONLY = true;
    updateModeUI();
    log('心跳失败，正在尝试重新取得控制权：' + e.message, 'w');
    tryAcquire();
  }
}

function syncVersion(s) {
  if (s && s.config_version && s.config_version !== CONFIG_VERSION) {
    const old = CONFIG_VERSION;
    CONFIG_VERSION = s.config_version;
    log('配置版本已更新（校准时会改配置），重新拿控制权', 'w');
    if (TOKEN) {
      postRaw('/api/acquire', { client_id: CLIENT_ID, config_version: CONFIG_VERSION,
        ...((TOKEN || RECOVER_TOKEN) ? { token: TOKEN || RECOVER_TOKEN } : {}) })
        .then((r) => { TOKEN = r.token; sessionStorage.setItem('arm-token', TOKEN); })
        .catch((e) => log('重新拿控制权失败：' + e.message, 'w'));
    }
  }
}

let lastUiAt = 0;
let LAST_STATE = null;

function applyState(s) {
  LAST_STATE = s;
  syncVersion(s);
  STATE = s;
  if (s.calib59 && s.calib59.idle_reminder && !window.__m59IdleBeeped) {
    window.__m59IdleBeeped = true;
    beepCalib(660, 0.45);
    log('标定模式已 10 分钟没操作：没有自动动作、没有失能（只提醒）', 'w');
  } else if (!(s.calib59 && s.calib59.idle_reminder)) {
    window.__m59IdleBeeped = false;
  }
  if (CALIB_OPEN) updateCalib(s.calib, s.calib59,
    !!(s.calibration_gate && s.calibration_gate.metal));
  if (MEASURE_OPEN) updateMeasureUI(s);
  updateIdleBanner(s);
  updateTrace(s);
  const nowUi = performance.now();
  if (!gizmoDragging && nowUi - lastUiAt > 80) {
    lastUiAt = nowUi;
    updateUI(s);
  }
  // 拖 3D 抓手时机械臂不会动，跳过臂的几何更新，减少拖动时的 CPU 占用
  if (!gizmoDragging) {
    if (s.scene) actual.setScene(s.scene); else actual.group.visible = false;
    if (s.preview && s.preview.scene) {
      preview.setScene(s.preview.scene);
      setTargetMarker(s.preview.target || s.preview.tcp);
      setDescentPath(s.preview.park && s.preview.park.descent_path);
    } else {
      preview.group.visible = false;
      setDescentPath(null);
    }
    if (!s.preview) setTargetMarker(null);
    const c59 = s.calib59 || {};
    if (c59.active && c59.zero_scene) {
      calibGhost.setScene(c59.zero_scene); calibGhost.group.visible = true;
    } else {
      calibGhost.group.visible = false;
    }
    setMarkerLine(markerActual, c59.active && c59.markers ? c59.markers.actual : null);
    setMarkerLine(markerZero, c59.active && c59.markers ? c59.markers.zero : null);
  }
  if (!s.connected) {
    if (EXEC_MODE !== 'preview') { EXEC_MODE = 'preview'; updateModeUI(); }
  } else if (s.exec_mode && s.exec_mode !== EXEC_MODE) {
    EXEC_MODE = s.exec_mode;
    updateModeUI();
  }
  if (gizmoOn) {
    if (!gizmoDragging && !gizmoHasTarget && s.tcp) {
      gizmoProxy.position.set(s.tcp[0], s.tcp[1], s.tcp[2]);
    }
    gizmo.enabled = !(s.motion && s.motion.busy);
  }
  // 没有控制方或控制方心跳已老化：尝试拿回来
  const c = s.control || {};
  if (!TOKEN && !VIEW_ONLY && (c.owner === null ||
      (c.stale_s > 0 && c.age_s !== null && c.age_s > c.stale_s))) {
    const last = window.__lastAcquireTry || 0;
    if (!ACQUIRING && Date.now() - last > 2000) {
      window.__lastAcquireTry = Date.now();
      tryAcquire();
    }
  }
}

// ---------------------------------------------------------------------------
// 点击
// ---------------------------------------------------------------------------
canvas.addEventListener('pointerdown', (e) => { down = { x: e.clientX, y: e.clientY }; });
canvas.addEventListener('pointerup', (e) => {
  if (!down) return;
  const moved = Math.hypot(e.clientX - down.x, e.clientY - down.y);
  down = null;
  if (moved > 6 || e.button !== 0) return;
  const r = canvas.getBoundingClientRect();
  pointer.x = ((e.clientX - r.left) / r.width) * 2 - 1;
  pointer.y = -((e.clientY - r.top) / r.height) * 2 + 1;
  raycaster.setFromCamera(pointer, camera);
  const hit = raycaster.intersectObject(plane, false)[0];
  if (!hit) return;
  const { x, y } = hit.point;
  if (x < -200 || x > 600 || y < -400 || y > 400) return;
  clickAt(Math.round(x), Math.round(y));
});

async function clickAt(x, y) {
  if (gizmoOn) {
    if (performance.now() - gizmoLastDrag > 400) {
      log('3D 拖动模式下请拖抓手；关掉 3D 再点网格', 'w');
    }
    return;
  }
  const yaw = Number(document.getElementById('yaw').value);
  try {
    const r = await apiPost('/api/click', { x, y, z: 20, yaw });
    if (r.preview) {
      preview.setScene(r.preview.scene);
      setTargetMarker(r.preview.target);
    }
    if (r.started) log(`点击 (${x}, ${y}) → 直接执行`, 'g');
    else log(`点击 (${x}, ${y}) → 预演（${r.segments.length} 段）`, 'g');
  } catch (e) {
    if (String(e.message).includes('正在运动')) log('正在运动，点击已忽略', 'w');
    else log('点击失败：' + e.message, 'b');
  }
}

// ---------------------------------------------------------------------------
// UI
// ---------------------------------------------------------------------------
const $ = (id) => document.getElementById(id);
const logEl = $('log');

function log(text, cls = '') {
  const div = document.createElement('div');
  const t = new Date().toLocaleTimeString('zh-CN', { hour12: false });
  div.innerHTML = `<span class="t">${t}</span> `;
  const s = document.createElement('span');
  if (cls) s.className = cls;
  s.textContent = text;
  div.appendChild(s);
  logEl.prepend(div);
  while (logEl.childElementCount > 90) logEl.lastElementChild.remove();
}

// 52.2 第 10 条：不阻塞的确认框——页面上弹一条提示，等用户点“确定 / 取消”，
// 期间心跳照常发（用 confirm() 会让页面心跳停住，校准/长命令会被看门狗中止）。
// 用法：nonBlockingConfirm('文字', (ok) => { ... })
// 54.1 第 1 条：确认框/提示/输入抽到 web/dialog.js（能在 node 里单独测）

function kv(lines) {
  return lines.map(([k, v, cls]) =>
    `<div class="line"><span class="muted">${k}</span><span class="${cls || ''}">${v}</span></div>`).join('');
}

function fmt(v, n = 1) {
  return (v === null || v === undefined) ? '—' : Number(v).toFixed(n);
}

function nearLabel(near) {
  if (!near || !near.length) return ['离限位<10°', '无', 'ok'];
  return ['离限位<10°', near.map((x) => `${x.joint} ${x.margin_deg}°`).join(' '), 'warn'];
}

function isOwner(s) {
  return !!(s && s.control && s.control.owner === CLIENT_ID && TOKEN);
}

function updateModeUI() {
  $('mode-preview').classList.toggle('active', EXEC_MODE === 'preview');
  $('mode-direct').classList.toggle('active', EXEC_MODE === 'direct');
  $('mode-hint').textContent = EXEC_MODE === 'direct'
    ? '点完立即执行；自动检查一项不少，不过就写明原因。'
    : '预演：只算不发，点“执行”也只画预览。';
}

let lastPhase = '';
let holdWarnAt = null;

function renderSafeCheck(s) {
  const el = $('safe-check');
  if (!el) return;
  const sc = s.safe_check;
  if (!sc || sc.ok === null || sc.ok === undefined) {
    el.className = 'safe-check unknown';
    el.textContent = (sc && sc.text) || '安全限位：未连接';
    return;
  }
  const rows = sc.rows || [];
  const bad = rows.filter((r) => !r.ok);
  el.className = 'safe-check ' + (bad.length ? 'bad' : 'ok');
  const head = bad.length
    ? '安全限位不合格：禁止使能/运动，先断电手动移回'
    : '六关节安全限位正常';
  const t = rows.map((r) =>
    `<td class="${r.ok ? '' : 'bad'}">${r.joint} ${r.q.toFixed(2)}°<br>` +
    `<span style="opacity:.65">${r.lo}..${r.hi}</span></td>`).join('');
  el.innerHTML = `<b>${head}</b><table><tr>${t}</tr></table>`;
}

function updateTrace(s) {
  const t = (s && s.trace) || {};
  const bStart = document.getElementById('trace-start');
  const bStop = document.getElementById('trace-stop');
  const el = document.getElementById('trace-status');
  if (!bStart || !bStop || !el) return;
  const active = !!t.active;
  bStart.disabled = READONLY || !s.connected || !!s.mock || active;
  bStop.disabled = READONLY || !active;
  if (active) {
    el.textContent = `采样中：${t.samples || 0} 样本，实际 ${t.actual_hz || 0} Hz` +
      (t.path ? `，写 ${t.path}` : '') + (t.error ? `；${t.error}` : '');
    el.style.color = 'var(--ok)';
  } else if (t.path) {
    el.textContent = `上次：${t.samples || 0} 样本，实际 ${t.actual_hz || 0} Hz` +
      `，文件 ${t.path}` + (t.error ? `；${t.error}` : '');
    el.style.color = t.error ? 'var(--bad)' : 'var(--muted)';
  } else {
    el.textContent = '未运行。采样会额外占用 ECB/CAN，只在诊断时开。';
    el.style.color = '';
  }
}

function updateUI(s) {
  const owner = isOwner(s);
  $('conn-dot').className = 'dot' + (s.connected ? (s.startup_done ? ' on' : ' warn') : '');
  $('pill-mode').textContent = s.mode === 'mock' ? '模拟' : (s.mode === 'hw' ? '真机' : '未连接');
  $('pill-mode').classList.toggle('on', !!s.connected);
  const c = s.control || {};
  const pill = $('pill-control');
  if (owner) { pill.textContent = '控制权 你'; pill.className = 'pill on'; }
  else if (c.owner) { pill.textContent = `控制权 ${c.owner}`; pill.className = 'pill'; }
  else { pill.textContent = '控制权 无'; pill.className = 'pill'; }
  $('hdr-msg').textContent = (s.msg || '') +
    (s.config_stale ? ' · 配置已变，请重新连接' : '');
  $('foot-right').textContent = s.recorder ? `CSV: ${s.recorder}` : '';
  const tcpSel = $('tcp-preset');
  if (tcpSel && s.tcp_preset && tcpSel.value !== s.tcp_preset) tcpSel.value = s.tcp_preset;
  renderSafeCheck(s);
  const unsafe = !!(s.safe_check && s.safe_check.ok === false);

  const busy = s.motion && s.motion.busy;
  const dragActive = !!(s.drag && s.drag.active);
  const stale = !!s.config_stale;
  // 39.x / 54.2 第 3 条：只有**正常停机走完**（park_stop、没有真锁存）可以直接“使能”
  // 重走启动序列；紧急全部失能 / 扶持停机 / 通信中断失能 / 停机中途中止都置了真锁存，
  // 要拉空开断电 ≥10 s、重新上电、勾“已经断电重上电”才能启动。
  const latS = s.disabled_latch || {};
  // 55.2 第 4 条：只在 park_result == "parked"（正常停机走完）时才说“不用断电”；
  // 停机中途中止、disable_failed、失能那一段按了停、就地失能都要断电。
  // 58.1 第 7 条：state 里只有 s.park.park_result（原来读顶层同名字段，永远是 undefined，
  // 正常停机走完也叫用户拉空开）。
  const parkResult = String(((s.park || {}).park_result) || '');
  const parkedOnly = !!latS.park_stop && !latS.disabled_latch && parkResult === 'parked';
  const parkStopOnly = parkedOnly;
  const stopNotParked = !!latS.park_stop && !latS.disabled_latch && parkResult !== 'parked';
  $('btn-enable').disabled = !s.connected || !owner || s.startup_done || busy || dragActive || stale;
  const psNote = document.getElementById('parkstop-note');
  if (psNote) {
    if (parkStopOnly && !s.startup_done) {
      psNote.style.display = 'block';
      psNote.textContent = '刚才是正常停机（六颗按停机流程失能、回读都是失能）：'
        + '可以直接点“使能”重新走一遍启动序列（不用断电），或者点“离开搁架”后继续。';
    } else if (stopNotParked && !s.startup_done) {
      psNote.style.display = 'block';
      psNote.textContent = '上一次停机没有正常走完（中途中止 / 失能时出错 / 就地失能）：'
        + '扶住臂 → 点“全部失能” → 拉空开断电 ≥10 s → 上电 → 再启动。';
    } else {
      psNote.style.display = 'none';
    }
  }
  $('btn-reenable').disabled = !s.connected || !owner || busy || dragActive || unsafe || stale;
  $('btn-clear-errors').disabled = !s.connected || !owner || busy || dragActive;
  // 41.2 第 7 条：金属臂配置关掉了“停机回搁架”（auto_park_disabled），按钮灰掉、写明原因
  const parkOff = !!(s.park && s.park.auto_park_disabled);
  $('btn-park').disabled = parkOff || !s.connected || !owner || busy || dragActive || unsafe ||
    stale || s.end_effector !== 'flange';
  const pah = $('park-auto-hint');
  if (pah) {
    pah.style.display = parkOff ? 'block' : 'none';
    pah.textContent = parkOff
      ? ('这一套配置关掉了停机回搁架：' + (s.park.auto_park_disabled_reason || '新搁架没建好') +
         '。停机只能用“扶持停机”。')
      : '';
  }
  $('btn-park-teach').disabled = !s.connected || !owner || busy || dragActive || unsafe ||
    stale || !s.startup_done || s.end_effector !== 'flange';
  const pblk = (s.park && s.park.block) || null;
  const blkEl = $('park-block');
  const ackBtn = $('btn-park-ack');
  if (blkEl) {
    if (pblk) {
      const d = pblk.diffs ? Object.entries(pblk.diffs).map(([k, v]) => `${k} ${v}°`).join(' ') : '';
      blkEl.style.display = 'block';
      blkEl.textContent = `启停比对不过（和 parked_q 差 ${pblk.max_diff_deg}°：${d}）——已拒绝一切运动。看实物确认后点下面的按钮。`;
    } else {
      blkEl.style.display = 'none';
    }
  }
  if (ackBtn) {
    ackBtn.style.display = pblk ? 'block' : 'none';
    ackBtn.disabled = !owner;
  }
  $('btn-recover').disabled = !s.connected || !owner || busy || dragActive || unsafe || stale;
  $('btn-unpark').disabled = !s.connected || !owner || busy || dragActive || unsafe || stale;
  $('btn-support-park').disabled = !s.connected || !owner || busy || dragActive || unsafe || stale;
  updateLatchBanner(s);
  updateRecorderBanner(s);
  updateCfgNotice(s);
  updateShelfGuardNote(s);
  // 27.2 第 4 条：停机中途停在搁架上方时，就地失能落到搁架上
  const dropBtn = $('btn-park-drop');
  if (dropBtn) {
    const lat = !!(s.disabled_latch && s.disabled_latch.disabled_latch);
    const ph = ((s.park && s.park.step && s.park.step.phase) || '');
    const dropPhases = ['moving_pre', 'pre_3a_done', 'at_pre', 'descending',
      'contact_mismatch', 'catch_failed', 'at_park', 'aborted'];
    dropBtn.disabled = !s.connected || !owner || busy || dragActive || lat ||
      !s.startup_done || dropPhases.indexOf(ph) < 0;
    dropBtn.title = lat ? '已经失能过：请拉空开断电'
      : '只有在停机流程第 3–6 步停住/中止、q1 差 ≤1.5°、J4 轴高不高于上限（金属臂 = 名义接住高度 + 允差）时才可用；就地失能以后要拉空开断电';
  }
  // 紧急失能故意不检查 unsafe；只要连接/控制权/不在运动/不在拖动
  $('btn-disable-all').disabled = !s.connected || !owner || busy || dragActive;
  $('btn-ee').disabled = !owner || busy || dragActive;
  $('btn-connect').disabled = busy || dragActive;
  const wlBtn = $('btn-write-limits');
  if (wlBtn) {
    // 60.2 第 4 条：金属臂的写限位只在标定页第 7 步做；主页面这个旧按钮藏起来。
    const isMetal = !!(s.calibration_gate && s.calibration_gate.metal);
    wlBtn.style.display = isMetal ? 'none' : '';
    wlBtn.disabled = !s.connected || !owner || busy || dragActive || unsafe;
  }
  const canPreview = EXEC_MODE === 'preview';
  const offlineNote = document.getElementById('offline-note');
  if (offlineNote) offlineNote.style.display = s.connected ? 'none' : 'block';
  const roNote = document.getElementById('readonly-note');
  if (roNote) {
    const other = c.owner;
    roNote.style.display = (!owner && other) ? 'block' : 'none';
    if (other) {
      const age = c && c.age_s != null ? `，最后一次心跳 ${c.age_s}s 前` : '';
      roNote.textContent = VIEW_ONLY ? `只查看：控制权在 ${other}${age}。`
        + '这一页不控制、关掉也不停任何东西；要控制就点左侧“重新取得控制权”。'
        : `只读：控制权在 ${other}${age}。`
        + '关掉那个页面（会自动释放），或者点左侧“强制夺取控制权”直接拿过来。';
    }
  }
  // 控制权按钮：别人占着才可以点（点它本来也不会成功，提示用）；
  // 真的想抢就点下面的“强制夺取控制权”
  // 58.2 第 1 条：“只查看”交出控制权、不停任何东西；运动/停机/拖动/校准进行中是灰的。
  // 只查看中“重新取得控制权”可点（真正能不能拿到由执行器定：脚本还占着就拿不到）。
  {
    const vo = $('btn-viewonly');
    if (vo) {
      const inMotion = !!(s.busy || dragActive);
      vo.disabled = !owner || inMotion || READONLY;
      vo.title = inMotion ? '运动 / 停机进行中不能交出控制权' : '交出控制权，不停任何东西（脚本就能接着拿）';
    }
  }
  $('btn-acquire').disabled = !owner;
  if ($('btn-takeover')) {
    $('btn-takeover').disabled = false;
    $('btn-takeover').style.display = owner ? 'none' : 'block';
  }
  if ($('btn-ecb-takeover')) {
    $('btn-ecb-takeover').disabled = false;
  }
  if ($('btn-force')) {
    $('btn-force').disabled = false;
    const fs = s.force_continue || {};
    const n = Object.keys(fs).length;
    $('btn-force').textContent = n ? `强制继续（已放掉 ${n} 条，下一条动作用掉）` : '强制继续（我确认过环境安全）';
  }
  $('btn-exec').disabled = !s.has_plan || busy || !owner || unsafe || stale;
  $('btn-stop').disabled = !s.connected && !busy;
  if ($('btn-mark')) $('btn-mark').disabled = !s.connected;
  const ps = document.getElementById('plan-state');
  if (ps) {
    if (!owner) ps.textContent = '只读：另一个页面持有控制权，不能生成/执行计划。';
    else if (s.has_plan) ps.textContent = s.connected ? '计划已生成，可以执行（按当前模式）。' : '离线预演计划已生成，可以点“执行”看预演。';
    else ps.textContent = '还没有计划：拖到可达点或点网格。';
    ps.style.color = s.has_plan && owner ? '#6bffb0' : '#8a9bb0';
  }
  const ikb = document.getElementById('btn-ik-all');
  if (ikb) ikb.disabled = !owner || !s.preview || !(s.preview.target);
  $('btn-home').disabled = busy || !owner || unsafe || stale;
  $('btn-home-plan').disabled = !s.connected || !owner || busy || unsafe || !s.startup_done || stale;
  $('mode-preview').disabled = !owner;
  $('mode-direct').disabled = !owner || !s.connected;
  const ss = document.getElementById('speed-scale');
  if (ss) ss.disabled = !owner;
  document.querySelectorAll('#jog button').forEach((b) => { b.disabled = !owner || unsafe; });

  const tb = document.querySelector('#joints tbody');
  const nearSet = new Set((s.near_limit || []).map((x) => x.joint));
  tb.innerHTML = (s.joints || []).map((j) => {
    const age = (j.pos_age_s === null || j.pos_age_s === undefined) ? null : Number(j.pos_age_s);
    const mage = (j.mode_age_s === null || j.mode_age_s === undefined) ? null : Number(j.mode_age_s);
    const stale = (age !== null && age > 0.5) || (mage !== null && mage > 0.5);
    const cls = [j.error ? 'err' : '', j.pos_invalid ? 'invalid' : '',
                 stale ? 'stale' : '', nearSet.has(j.name) ? 'near' : ''].filter(Boolean).join(' ');
    let state = j.pos_invalid ? '读数异常'
      : (j.enabled === false ? '失能' : (j.enabled ? (j.error ? '报警' : '使能') : '—'));
    if (mage !== null && mage > 0.5) state += `·模式旧(${mage.toFixed(1)}s)`;
    const ageTxt = j.pos_invalid ? '异常'
      : (age === null ? '—' : (age > 0.5 ? `${age.toFixed(2)}s 前` : `${Math.round(age * 1000)}ms`));
    return `<tr class="${cls}"><td>${j.name}</td><td>${fmt(j.out_deg, 2)}</td>` +
      `<td>${fmt(j.target_deg, 2)}</td><td>${fmt(j.current_a, 2)}</td>` +
      `<td>${fmt(j.temp_c, 0)}</td><td>${state}</td>` +
      `<td class="age-cell">${ageTxt}</td></tr>`;
  }).join('');
  updateHoldFailure(s);

  if (s.preview) {
    const p = s.preview;
    const ik = p.ik || ((p.segments && p.segments[p.segments.length - 1]) || {}).ik || {};
    const q = p.q ? p.q.map((v) => v.toFixed(1)).join(' ') : '—';
    $('target-info').innerHTML = kv([
      ['目标', p.target ? `(${p.target[0]}, ${p.target[1]}, ${p.target[2]})` : '—'],
      ['TCP 预览', p.tcp ? `(${fmt(p.tcp[0])}, ${fmt(p.tcp[1])}, ${fmt(p.tcp[2])})` : '—'],
      ['q (°)', q],
      ['残差 mm', ik.pos_err_mm !== undefined ? fmt(ik.pos_err_mm, 3) : '—',
        (ik.pos_err_mm !== undefined && ik.pos_err_mm <= 0.2) ? 'ok' : 'bad'],
      ['轴误差 °', ik.axis_err_deg !== undefined ? fmt(ik.axis_err_deg, 3) : '—'],
      ['偏航 ψ', p.free_yaw ? '自由' : `${fmt(p.yaw, 0)}°`],
    ]);
    $('fence-info').innerHTML = kv([
      ['围栏', p.fence && p.fence.ok ? '通过' : '不通过', p.fence && p.fence.ok ? 'ok' : 'bad'],
      ['原因', (p.fence && p.fence.reasons && p.fence.reasons.length) ? p.fence.reasons.join('；') : '—'],
      ['运动件离地 mm', fmt(p.fence && p.fence.min_ground_mm, 1)],
      ['TCP 高度 mm', fmt(p.fence && p.fence.tcp_z_mm, 1)],
      ['最大水平 r mm', fmt(p.fence && p.fence.max_reach_mm, 1)],
      nearLabel(p.near_limit),
    ]);
  } else if (s.fence) {
    $('fence-info').innerHTML = kv([
      ['围栏（当前姿态）', s.fence.ok ? '通过' : '不通过', s.fence.ok ? 'ok' : 'bad'],
      ['运动件离地 mm', fmt(s.fence.min_ground_mm, 1)],
      ['TCP 高度 mm', fmt(s.fence.tcp_z_mm, 1)],
      nearLabel(s.near_limit),
    ]);
  }

  // 18.2 末端 / 载荷 / 容量
  const eeSel = $('ee');
  if (eeSel && s.end_effector && eeSel.value !== s.end_effector) eeSel.value = s.end_effector;
  const caps = s.capacities || {};
  const lused = s.limits_used || {};
  const capTxt = ['J2', 'J3', 'J4', 'J5']
    .map((k) => `${k} ${caps[k] === null || caps[k] === undefined ? '—' : caps[k].toFixed(2)}`)
    .join('  ');
  const srcTxt = ['J2', 'J3', 'J4', 'J5'].map((k) => {
    if (k === 'J3') return 'J3 固定6.50';
    const x = lused[k] || {};
    return `${k} ${x.a === null || x.a === undefined ? '—' : Number(x.a).toFixed(2) + 'A'} ${x.source || '—'}`;
  }).join('  ');
  if ($('ee-info')) $('ee-info').innerHTML = kv([
    ['末端', s.end_effector || '—'],
    ['载荷 kg', fmt(s.payload_kg, 2)],
    ['容量 N·m', capTxt],
    ['限流来源', srcTxt],
  ]);
  const hold = s.hold || {};
  if ($('torque-info')) $('torque-info').innerHTML = kv([
    ['保持力矩', hold.ratio === null || hold.ratio === undefined ? '—' : `${(hold.ratio * 100).toFixed(0)}%`,
      hold.ratio > 0.7 ? 'bad' : (hold.ratio > 0.5 ? 'warn' : 'ok')],
    ['>70% 已持续', hold.since_s === null || hold.since_s === undefined ? '—' : `${hold.since_s} s`],
    ['提醒', hold.warn || '—', hold.warn ? 'bad' : ''],
  ]);
  const park = s.park || {};
  const pstep = park.step || {};
  const pchk = park.check || {};
  if ($('park-info')) $('park-info').innerHTML = kv([
    ['停机阶段', pstep.phase || '—',
      ['catch_failed', 'aborted', 'error', 'disable_aborted'].includes(pstep.phase) ? 'bad' : ''],
    ['I₀ J2/J3', pstep.I0 ? `${fmt(pstep.I0.J2, 2)} / ${fmt(pstep.I0.J3, 2)} A` : '—'],
    ['I₁ J2/J3', pstep.I1 ? `${fmt(pstep.I1.J2, 2)} / ${fmt(pstep.I1.J3, 2)} A` : '—'],
    ['下降', pstep.z === null || pstep.z === undefined ? '—'
      : `z ${fmt(pstep.z, 1)} mm · 第 ${pstep.step || 0} 步`, pstep.phase === 'catch_failed' ? 'bad' : ''],
    ['当前 J2', pstep.I2 === null || pstep.I2 === undefined ? '—' : `${fmt(pstep.I2, 2)} A`],
    ['搁架 side', park.park_side],
    ['实际下降', (park.descent && park.descent.note) || '—'],
    ['教过 P', park.park_taught ? `是 · ${park.park_taught_at || ''}` : '否',
      park.park_taught ? 'ok' : ''],
    ['parked_q', pchk.has_parked ? (pchk.ok ? '一致（在搁架上）' : `差 ${pchk.max_diff_deg}°`)
      : '无', pchk.has_parked && pchk.ok === false ? 'bad' : ''],
  ]);
  setParkTube(pstep.phase === 'at_park' || pstep.phase === 'parked' ||
    pstep.phase === 'disabled_J2' || pstep.phase === 'disabled_J1');

  const m = s.motion || {};
  const phaseTxt = {
    idle: '空闲', preview: '预演中', preview_done: '预演完成', running: '运行',
    moving: '运动中', arrived: '到位', done: '完成', aborted: '已中止',
    stopping: '停止中', error: '错误',
  }[m.phase] || m.phase || '—';
  $('motion-hint').textContent = `状态：${phaseTxt}${m.label ? ' · ' + m.label : ''}` +
    (m.reason ? ` · ${m.reason}` : '') + (m.T ? ` · T=${m.T}s` : '') +
    '　（空格 = 停）';
  if (m.phase && m.phase !== lastPhase) {
    lastPhase = m.phase;
    if (['done', 'arrived', 'aborted', 'error'].includes(m.phase)) {
      log(`运动 ${phaseTxt}${m.reason ? '：' + m.reason : ''}`,
        m.phase === 'aborted' || m.phase === 'error' ? 'b' : 'g');
    }
  }
  // 16.4 第 7 条：保持超过 60 s 提醒
  if (m.phase === 'aborted' && m.finished) {
    const age = Date.now() / 1000 - Number(m.finished);
    if (age > 60 && holdWarnAt !== m.finished) {
      holdWarnAt = m.finished;
      log('保持已超过 60 s：请恢复运动或执行停机（18.3）', 'b');
    }
  } else {
    holdWarnAt = null;
  }
  updateSweep(s);
  updatePrograms(s);
}

// ---------------------------------------------------------------------------
// 22.2 / 22.4 面板
// ---------------------------------------------------------------------------
// 24 节 A3b：保持失效横幅 + 声音 + 只失能这一颗
let holdFailBeeped = null;
function beepHoldFailure() {
  try {
    const AC = window.AudioContext || window.webkitAudioContext;
    if (!AC) return;
    const ctx = new AC();
    const o = ctx.createOscillator();
    const g = ctx.createGain();
    o.type = 'square';
    o.frequency.value = 880;
    g.gain.value = 0.18;
    o.connect(g).connect(ctx.destination);
    o.start();
    o.stop(ctx.currentTime + 0.45);
    setTimeout(() => ctx.close && ctx.close(), 700);
  } catch (e) { /* 浏览器不给声音就算了 */ }
}

// 39.4 第 4 条：记录停了要报警（事件/状态写不进去、线程退出、事件 120 s 没新的）
function updateRecorderBanner(s) {
  const el = document.getElementById('recorder-block');
  if (!el) return;
  const h = s.recorder_health || null;
  if (!h || !h.stalled) { el.style.display = 'none'; return; }
  el.style.display = 'block';
  el.textContent = '记录已停：' + ((h.problems || []).join('；') || '记录线程没有在写')
    + '——这一场的记录可能不全，先按停、把现象记下来。';
}

// 39.2 第 3 条：配置被外部改动，提示一次（直到页面刷新或执行器重新连接）
function updateCfgNotice(s) {
  const el = document.getElementById('cfg-notice');
  if (!el) return;
  const n = s.cfg_external_notice || null;
  if (!n || !n.text) { el.style.display = 'none'; return; }
  el.style.display = 'block';
  el.textContent = n.text + `（${n.wall || ''}）`;
}

// 39.1 第 2 条：臂在搁架上方时，带 J1 的动作会先插“J2 单独抬到 30°”
function updateShelfGuardNote(s) {
  const el = document.getElementById('shelf-guard-note');
  if (!el) return;
  const g = s.shelf_guard || null;
  const pre = s.preview && s.preview.shelf_guard;
  if (g && g.over) {
    el.style.display = 'block';
    el.textContent = `臂在搁架上方（${(g.hit || []).join('、')}，q2=${g.q2}°）：`
      + '接下来任何要动 J1 的动作，都会先在前面插一段“J2 单独抬到 30°”。';
  } else if (pre && pre.inserted) {
    el.style.display = 'block';
    el.textContent = '这条预演先插了一段“J2 单独抬到 30°（臂在搁架上方）”，这一段走完才动 J1。';
  } else {
    el.style.display = 'none';
  }
}

function updateLatchBanner(s) {
  const lat = s.disabled_latch || null;
  const el = document.getElementById('latch-banner');
  const txt = document.getElementById('latch-text');
  if (!el || !txt) return;
  if (!lat || !lat.disabled_latch) {
    el.style.display = 'none';
    return;
  }
  el.style.display = 'flex';
  txt.textContent = '已失能：按 27.2 第 3 条，这一次上电里不再使能任何关节。'
    + '请拉空开断电、重新上电后再启动。'
    + (lat.reason ? `（失能原因：${lat.reason}）` : '');
}

function updateIdleBanner(s) {
  const el = document.getElementById('idle-banner');
  const txt = document.getElementById('idle-text');
  const btn = document.getElementById('btn-idle-continue');
  if (!el || !txt) return;
  const idle = s.idle || null;
  if (!idle || !idle.enabled || idle.remaining_s > 60) {
    el.style.display = 'none';
    return;
  }
  el.style.display = 'flex';
  if (idle.blocked) {
    txt.textContent = `空闲超时：${idle.blocked}，没有自动停机`;
    if (btn) btn.style.display = 'none';
    return;
  }
  // 55.2 第 10 条：金属臂空闲到点是“回零位保持”，不是“自动停机”，横幅照实写
  txt.textContent = idle.action === 'home'
    ? `空闲 ${Math.max(1, Math.round(idle.remaining_s))} 秒后回零位保持（25% 速度；金属臂，G2 之前不回搁架）`
    : `空闲 ${Math.max(1, Math.round(idle.remaining_s))} 秒后自动停机（50%→25%）`;
  if (btn) btn.style.display = '';
  if (!idle._warned) {
    idle._warned = true;
  }
}

function updateHoldFailure(s) {
  const hf = s.hold_failure;
  const el = document.getElementById('hold-fail-banner');
  const txt = document.getElementById('hold-fail-text');
  const btn = document.getElementById('btn-hold-disable');
  if (!el || !txt) return;
  if (!hf) {
    el.style.display = 'none';
    holdFailBeeped = null;
    return;
  }
  el.style.display = 'flex';
  txt.textContent = hf.msg || `保持失效：${hf.joint}`;
  if (holdFailBeeped !== hf.since) {
    holdFailBeeped = hf.since;
    beepHoldFailure();
    log(hf.msg || '保持失效', 'b');
  }
  if (btn) {
    const done = (hf.disabled || []).includes(hf.joint);
    btn.disabled = !!done;
    btn.textContent = done ? `${hf.joint} 已单颗失能` : `只失能这一颗（${hf.joint}，二次确认）`;
  }
}

function updateSweep(s) {
  const w = s.sweep || {};
  const owner = isOwner(s);
  const active = !!w.active;
  const el = document.getElementById('sweep-status');
  if (el) {
    let t = '未运行';
    if (active) t = `扫描中 · ${w.joint || ''} · ${w.phase || ''} · ${w.samples || 0} 样本`;
    else if (w.phase === 'done') t = `完成 · ${w.joint} · ${w.samples} 样本`;
    else if (w.phase === 'aborted') t = `中止 · ${w.reason || ''}`;
    if (w.warnings && w.warnings.length) t += ` · ${w.warnings.join('；')}`;
    if (w.fit) t += ` · Kt ${w.fit.kt_eff} / f ${w.fit.i_fric} / δ ${w.fit.zero_offset_deg}° / R² ${w.fit.r2}`;
    el.textContent = t;
    el.style.color = w.phase === 'aborted' ? '#ff8a8a' : (active ? '#ffd166' : '#8a9bb0');
  }
  const bp = $('btn-sweep-plan'), bs = $('btn-sweep-start'), bst = $('btn-sweep-stop');
  if (bp) bp.disabled = !s.connected || active || !owner;
  if (bs) bs.disabled = !s.connected || !s.startup_done || active || !owner || s.config_stale;
  if (bst) bst.disabled = !active;
}

function updatePrograms(s) {
  const p = s.programs || {};
  const owner = isOwner(s);
  const active = !!(p.replay && p.replay.active);
  const sel = document.getElementById('program-list');
  if (sel) {
    const cur = sel.value;
    const names = (p.names || []).map((x) => x.name);
    sel.innerHTML = names.length ? names.map((n) =>
      `<option value="${n}">${n}</option>`).join('') : '<option value="">（还没有程序）</option>';
    if (cur && names.includes(cur)) sel.value = cur;
  }
  const rec = (p.recorded || []).length;
  const el = document.getElementById('program-status');
  if (el) {
    let t = `本次已记 ${rec} 点`;
    if (p.loaded) t += ` · 已载入 ${p.loaded.name}（${p.loaded.points} 点）`;
    if (p.replay && p.replay.phase !== 'idle') t += ` · 回放 ${p.replay.phase} ${p.replay.name || ''} ${p.replay.loop || 0}/${p.replay.loops || 0} 第${p.replay.point || 0}点`;
    if (p.replay && p.replay.reason) t += ` · ${p.replay.reason}`;
    el.textContent = t;
    el.style.color = (p.replay && p.replay.phase === 'aborted') ? '#ff8a8a' : (active ? '#ffd166' : '#8a9bb0');
  }
  const ok = s.connected && s.startup_done && owner && !active;
  ['btn-prog-record', 'btn-prog-clear', 'btn-prog-save'].forEach((id) => {
    const b = $(id); if (b) b.disabled = !ok || (id === 'btn-prog-save' && !rec);
  });
  ['btn-prog-load', 'btn-prog-preview', 'btn-prog-replay'].forEach((id) => {
    const b = $(id); if (b) b.disabled = !ok;
  });
}

$('btn-sweep-plan')?.addEventListener('click', async () => {
  try {
    const joint = document.getElementById('sweep-joint').value;
    const r = await postRaw('/api/sweep/plan', { joint });
    const p = r.plan || {};
    const box = document.getElementById('sweep-plan');
    if (box) box.innerHTML = kv([
      ['结果', p.ok ? '两程都可规划' : '被拦（见下）', p.ok ? 'ok' : 'bad'],
      ['起点→终点', p.ok ? `${p.start}° → ${p.end}°` : '—'],
      ['段数', p.ok ? `去 ${p.checks.out_segments} / 回 ${p.checks.back_segments}` : '—'],
      ['路径点最大间隔°', p.ok ? (p.checks.path_checks || []).map((x) => x.max_step_deg).join(' / ') : '—'],
      ['最大力矩/容量', p.ok ? `${(p.checks.torque_max_ratio * 100).toFixed(1)}%` : '—'],
      ['原因', p.reason || (p.warnings || []).join('；') || '—', p.ok ? '' : 'bad'],
    ]);
    log(p.ok ? `22.2 ${joint} 路径预检通过` : `22.2 ${joint} 路径被拦：${p.reason}`,
      p.ok ? 'g' : 'b');
  } catch (e) { log('22.2 预检失败：' + e.message, 'b'); }
});

$('btn-sweep-start')?.addEventListener('click', async () => {
  const joint = document.getElementById('sweep-joint').value;
  if (!await nonBlockingConfirm(`开始 22.2 ${joint} 扫描？其余关节会先摆到规定姿态，再以 3°/s 往返。`)) return;
  try {
    await apiPost('/api/sweep/start', { joint, speed_deg_s: 3.0, save: true });
    log(`22.2 ${joint} 扫描开始`, 'g');
  } catch (e) { log('扫描启动失败：' + e.message, 'b'); }
});
$('btn-sweep-stop')?.addEventListener('click', async () => {
  try { await apiPost('/api/sweep/stop'); } catch (e) { log('停止失败：' + e.message, 'b'); }
});

$('btn-prog-record')?.addEventListener('click', async () => {
  try {
    const r = await apiPost('/api/program/record', {});
    log(`已记第 ${r.recorded.length} 点`, 'g');
  } catch (e) { log('记点失败：' + e.message, 'b'); }
});
$('btn-prog-clear')?.addEventListener('click', async () => {
  try { await apiPost('/api/program/clear'); log('本次点已清空', 'g'); }
  catch (e) { log('清空失败：' + e.message, 'b'); }
});
$('btn-prog-save')?.addEventListener('click', async () => {
  const name = document.getElementById('program-name').value.trim();
  if (!name) { log('先填程序名', 'w'); return; }
  try { const r = await apiPost('/api/program/save', { name }); log(`已存 ${r.name}（${r.points} 点）`, 'g'); }
  catch (e) { log('保存失败：' + e.message, 'b'); }
});
$('btn-prog-load')?.addEventListener('click', async () => {
  const name = document.getElementById('program-list').value;
  if (!name) return;
  try { const r = await apiPost('/api/program/load', { name }); log(`已载入 ${name}`, 'g'); if (r.warn) log(r.warn, 'w'); }
  catch (e) { log('载入被拒：' + e.message, 'b'); }
});
async function replayProgram(preview) {
  const name = document.getElementById('program-list').value;
  if (!name) { log('先选程序', 'w'); return; }
  const loops = Math.max(1, Number(document.getElementById('program-loops').value || 1));
  try {
    const r = await apiPost('/api/program/replay',
      { name, loops, preview, confirmed: true });
    log(preview ? `预演 ${r.steps.length} 点` : `回放开始 ${name} ×${loops}`, 'g');
  } catch (e) { log('回放失败：' + e.message, 'b'); }
}
$('btn-prog-preview')?.addEventListener('click', () => replayProgram(true));
$('btn-prog-replay')?.addEventListener('click', () => replayProgram(false));

// ---------------------------------------------------------------------------
// 按钮
// ---------------------------------------------------------------------------
$('btn-acquire').addEventListener('click', async () => {
  VIEW_ONLY = false;
  await tryAcquire();
  if (!READONLY) log('已取得控制权', 'g');
  else log('没拿到：控制权还在别人手里；要直接拿过来就点“强制夺取控制权”', 'w');
});

// 58.2 第 1 条：只查看——交出控制权，不停任何东西（执行器在忙的时候也会拒）
$('btn-viewonly').addEventListener('click', async () => {
  const t = TOKEN;
  if (!t) { VIEW_ONLY = true; READONLY = true; updateModeUI(); return; }
  VIEW_ONLY = true;            // 先立起来：下面那一下心跳不再发、也不会自动抢回
  try {
    await postRaw('/api/yield', { token: t });
    TOKEN = '';
    RECOVER_TOKEN = '';
    sessionStorage.removeItem('arm-token');
    READONLY = true;
    log('只查看：控制权已交出，没有停任何东西。要控制就点“重新取得控制权”', 'g');
  } catch (e) {
    VIEW_ONLY = false;
    log('只查看没做成：' + e.message, 'b');
  }
  updateModeUI();
});

// 强制夺取控制权：不验证 token，点两次确认后无条件拿到（臂在动时会拒绝）
$('btn-takeover').addEventListener('click', async () => {
  const st = STATE || {};
  const c = st.control || {};
  const other = c.owner || '（没有）';
  if (!await nonBlockingConfirm(`强制夺取控制权？\n\n现在控制权在：${other}\n`
    + '点了以后这个页面立刻拿到控制权，原来那个页面会变成“只读”。\n'
    + '臂正在运动/停机/校准时会拒绝（先按停）。')) return;
  try {
    const r = await postRaw('/api/takeover', {
      client_id: CLIENT_ID, config_version: CONFIG_VERSION, confirmed: true,
    });
    TOKEN = r.token;
    RECOVER_TOKEN = '';
    sessionStorage.setItem('arm-token', TOKEN);
    READONLY = false;
    EXEC_MODE = r.exec_mode || EXEC_MODE;
    if (acquireTimer) { clearInterval(acquireTimer); acquireTimer = null; }
    log(`已强制夺取控制权（原控制方：${r.old_owner || '无'}）`, 'g');
    updateModeUI();
  } catch (e) { log('夺取控制权失败：' + e.message, 'b'); nbAlert('夺取失败：' + e.message); }
});

// 强制继续：我看过环境、确认安全 → 一次性放掉这些“只能下电重来”的拦
$('btn-force').addEventListener('click', async () => {
  // 52.1 第 5 条：不接受 "all"——逐项勾选要放掉哪一条，说明文字必填，
  // 令牌 30 s 内、只对下一条动作有效；断开/重连/新中止都会清掉。
  const opts = (STATE && STATE.force_continue_options) || {
    park_check: '启停比对（和上次停机位置差太多）',
    park_block: '启停比对拦截',
    aborted_hold: '中止保持状态',
    hold_failure: '保持失效',
  };
  openForceContinue(opts);
});

async function openForceContinue(opts) {
  const box = document.createElement('div');
  box.id = 'force-continue';
  box.style.cssText = 'position:fixed;right:16px;bottom:16px;z-index:9999;max-width:460px;'
    + 'background:#0f1a24;border:1px solid #ffb347;border-radius:8px;padding:10px 12px;'
    + 'color:#cfe0f0;font-size:13px;box-shadow:0 4px 18px rgba(0,0,0,.45)';
  const rows = Object.entries(opts).map(([k, v]) =>
    `<label style="display:block;margin:3px 0"><input type="checkbox" data-k="${k}"> ${v}</label>`).join('');
  box.innerHTML = `<div><b>强制继续</b>：勾选这一次要放掉哪一条（只对下一条动作有效，30 s 内过期）。<br>
    <span class="muted">物理上做不到的事照样拦：已失能、报警没清、没使能、没标定完。</span></div>
    <div style="margin-top:6px">${rows}</div>
    <div style="margin-top:6px"><input id="force-note" size="40" placeholder="为什么可以继续（必填，会记进事件）"></div>
    <div style="margin-top:8px;display:flex;gap:8px;justify-content:flex-end">
      <button class="btn" id="force-cancel">取消</button>
      <button class="btn primary" id="force-ok">确认强制继续</button>
    </div>`;
  document.body.appendChild(box);
  box.querySelector('#force-cancel').addEventListener('click', () => box.remove());
  box.querySelector('#force-ok').addEventListener('click', async () => {
    const keys = Array.from(box.querySelectorAll('input[type=checkbox]'))
      .filter((x) => x.checked).map((x) => x.dataset.k);
    const note = (box.querySelector('#force-note').value || '').trim();
    if (!keys.length) { nbAlert('至少勾一条'); return; }
    if (!note) { nbAlert('说明文字必填（会记进事件）'); return; }
    box.remove();
    try {
      const r = await apiPost('/api/force_continue', { keys, note });
      log(r.msg || '已强制继续', 'w');
    } catch (e) { log('强制继续失败：' + e.message, 'b'); }
  });
}

// 接管 ECB 锁：死进程留下的残留锁直接清；活着的执行器占着要二次确认强制
$('btn-ecb-takeover').addEventListener('click', async () => {
  if (!TOKEN) { log('接管 ECB 要控制权 token：先点“取得控制权”再试', 'w'); return; }
  const c = (STATE && STATE.ecb_lock) || {};
  const h = c.holder || {};
  const held = !!c.held;
  let force = false;
  if (held) {
    if (!await nonBlockingConfirm(`ECB 锁被 PID ${h.pid}（${h.started || '?'}，${h.script || '?'}）占着。\n\n`
      + '如果那是一个还活着的执行器，强制接管会让两个进程同时连 ECB，可能打架。\n'
      + '确认那个进程已经停掉了再继续？')) return;
    force = true;
  }
  try {
    // 52.1 第 6 条：/api/ecb/takeover 也要控制方的 token
    const r = await apiPost('/api/ecb/takeover', { confirmed: true, force });
    log(r.msg || '已接管 ECB 锁', 'g');
  } catch (e) { log('接管 ECB 失败：' + e.message, 'b'); nbAlert('接管 ECB 失败：' + e.message); }
});

$('btn-connect').addEventListener('click', async () => {
  const mode = $('mode').value;
  try {
    $('btn-connect').disabled = true;
    log(`连接 ${mode} ...`);
    const r = await apiPost('/api/connect', { mode, ip: $('ip').value.trim() });
    if (r.report && r.report.mismatch && r.report.mismatch.length) {
      log('ID↔SN 不一致：' + r.report.mismatch.join('；'), 'b');
    } else {
      log(r.msg || '已连接', 'g');
    }
    $('connect-hint').textContent = r.msg || '';
  } catch (e) {
    log('连接失败：' + e.message, 'b');
  } finally {
    $('btn-connect').disabled = false;
  }
});

$('btn-clear-errors').addEventListener('click', async () => {
  if (!await nonBlockingConfirm('先确认六颗机械都没有被顶住/卡住、臂已支撑。\n会逐颗短暂零扭矩使能来读/清报警锁存，不出力、不运动。继续？')) return;
  try {
    const r = await apiPost('/api/clear_errors', {});
    (r.rows || []).forEach((x) => log(
      `${x.name}: ${x.before_text || '—'} → ${x.after_text || '读不到'} ${x.cleared ? '（已清）' : '（清失败）'}` +
      (x.pos_deg === null || x.pos_deg === undefined ? '' :
        `，位置 ${x.pos_deg}°${x.out_of_limit ? '（超出安全限位，先手动移回！）' : ''}`),
      x.after === '0x0000' || x.after === null ? 'g' : 'b'));
    log(r.msg || '清除完成', r.ok ? 'g' : 'b');
  } catch (e) { log('清除报警失败：' + e.message, 'b'); nbAlert('清除报警失败：' + e.message); }
});

async function enableArm() {
  if (!await nonBlockingConfirm('臂已支撑好、人站在直流空开旁？\n将 J6→J1 逐个零扭矩使能（电流模式 0 A），回读限流/限位/母线电压，做成链检查，然后切 S 曲线保持。')) return;
  try {
    // 先问“断电重上电了吗”，再发使能（原来在对象字面量里 await，容易先发出去）
    const lat = (LAST_STATE && LAST_STATE.disabled_latch) || {};
    const powerCycle = lat.disabled_latch
      ? await nonBlockingConfirm('已经拉空开断电、重新上电了吗？\n\n只有真的断电重上电过才能启动（27.2 第 3 条）。')
      : false;
    log('使能中（J6→J1）...');
    const r = await apiPost('/api/enable', {
      confirmed_supported: true,
      power_cycle_confirmed: !!powerCycle,
    });
    (r.report.zero_torque || []).forEach((z) => log(
      `零扭矩使能 ${z.name}: 模式 ${z.mode}，电流 ${z.current_a} A`, 'g'));
    (r.report.enabled || []).forEach((e) => log(
      `${e.name}: 限流 ${e.current_limit_a} A，限位 ${JSON.stringify(e.pos_limits_deg)}°，` +
      `母线 ${e.voltage_v} V，梯形 ${e.profile_deg_s}°/s，模式 ${e.mode}`, ''));
    if (r.report.chain) {
      const ch = r.report.chain;
      log('成链检查：最高 ' + ch.max_v + ' V，' +
        Object.entries(ch.voltages).map(([k, v]) => `${k} ${v}V`).join(' '),
        'g');
    }
    (r.report.warnings || []).forEach((w) => log(w, 'w'));
    if (r.report.elapsed_s) log(`启动耗时 ${r.report.elapsed_s} s`, 'g');
    log('启动完成：零扭矩读核 + 成链检查通过，已切 S 曲线保持', 'g');
  } catch (e) {
    log('使能失败：' + e.message, 'b');
    nbAlert('使能失败（执行器已按启动序列停下）：\n' + e.message);
  }
}
$('btn-enable').addEventListener('click', enableArm);
$('btn-reenable').addEventListener('click', enableArm);

$('btn-home-plan').addEventListener('click', async () => {
  try {
    const r = await apiPost('/api/home', { preview: true });
    const segs = r.segments || (r.preview && r.preview.segments) || [];
    const names = segs.map((x) => x.label).filter(Boolean);
    log(`回零计划已生成：${names.length ? names.join(' → ') : '(空)'}；` +
        '确认后切直接执行点“执行”。', 'w');
    return r;
  } catch (e) { log('生成回零计划失败：' + e.message, 'b'); nbAlert('生成回零计划失败：' + e.message); }
});

$('btn-exec').addEventListener('click', async () => {
  const preview = EXEC_MODE === 'preview';
  if (!preview && !await nonBlockingConfirm('执行当前预演计划？\n确认刚预演过、工作区清空、臂已支撑、手在直流空开旁？')) return;
  try {
    log(preview ? '执行按钮：预演（不发写命令）' : '执行！', preview ? '' : 'w');
    await apiPost('/api/execute', { preview });
  } catch (e) {
    log('执行失败：' + e.message, 'b');
  }
});

$('btn-stop').addEventListener('click', doStop);
$('btn-idle-continue')?.addEventListener('click', async () => {
  try {
    const r = await apiPost('/api/idle/continue', {});
    log(r.msg || '空闲计时已从头算', 'w');
  } catch (e) { log('继续保持失败：' + e.message, 'b'); }
});

async function doMark() {
  // 54.1 第 1 条：prompt 会卡页面心跳，换成不阻塞的框（取消 = 用默认值/留空）
  const kind = (await nbPrompt('标记原因（撞到/歪了/异响/抖动/其他）：', '其他')) || '其他';
  const text = (await nbPrompt('补一句说明（可以留空）：', '')) ?? '';
  try {
    const r = await apiPost('/api/mark', { kind: kind || '其他', text });
    log('已记标记：' + (r.mark || kind) + '（' + (r.phase || '—') + '.' + (r.step || '—') + '）', 'w');
  } catch (e) { log('记标记失败：' + e.message, 'b'); }
}
$('btn-mark').addEventListener('click', doMark);

function doStop() {
  m59CancelCountdown();
  const drag = STATE && STATE.drag && STATE.drag.active;
  const p = drag ? apiPost('/api/drag/stop', {}) : postRaw('/api/stop', { source: 'web' });
  p.then((r) => log(
    drag ? (r && r.warning ? r.warning : '已退出拖动，切回位置保持') : '已按停（原地保持）',
    r && r.warning ? 'b' : 'w'))
    .catch((e) => log('停失败：' + e.message, 'b'));
}

window.addEventListener('keydown', (e) => {
  // 29.3 快捷键：M = 标记（空格是停，不许占用）
  if (e.key && e.key.toLowerCase() === 'm' && !e.ctrlKey && !e.metaKey && !e.altKey) {
    const tag = document.activeElement && document.activeElement.tagName;
    if (!['INPUT', 'TEXTAREA', 'SELECT'].includes(tag)) {
      e.preventDefault();
      doMark();
      return;
    }
  }
  // 55.1 第 5 条：空格在任何焦点下都是“停”（输入框 / 下拉框里打字除外）。
  // 原来焦点在按钮上就直接 return：确认框一弹出来焦点就在“确定”上，用户想按停、
  // 一按空格就确认了设零 / 写限位；鼠标点过的按钮也会被空格再点一次。
  // 确认框开着时 = 停 + 这个框按“取消”。
  spaceMeansStop(e, doStop);
});
window.addEventListener('keyup', (e) => {
  // 按钮靠空格的 keyup 触发点击：keydown 上 preventDefault 以后这里也拦一道
  if (!e || e.code !== 'Space') return;
  // 56.2 第 1 条：和 keydown 用同一个判法——只有打字的输入框里不拦
  if (isTypingTarget(document.activeElement)) return;
  e.preventDefault();
});
// 55.1 第 2 条“没绷紧”的旧勾选已经随 47.3 面板一起删掉（59.1）。

$('btn-home').addEventListener('click', async () => {
  const preview = EXEC_MODE === 'preview';
  try {
    if (!preview) {
      const p = STATE && STATE.preview;
      const hasHome = !!(STATE && STATE.has_plan && p && (p.segments || [])
        .some((s) => s.label === '回零位'));
      if (!hasHome) {
        await apiPost('/api/home', { preview: true });
        log('已生成回零预演：先检查轨迹/围栏；60 秒内再点一次“回零位”才会执行。', 'w');
        return;
      }
      if (!await nonBlockingConfirm('确认这是刚预演过的回零轨迹？\n工作区清空、J3 没有顶住限位、臂已支撑、手在直流空开旁？')) return;
    }
    if (preview) {
      log('回零位（预演）：只画轨迹，电机不动。要执行请切“直接执行”，再点两次回零位。', 'w');
    } else {
      log('回零位（执行）', 'w');
    }
    await apiPost('/api/home', { preview });
  } catch (e) { log('回零失败：' + e.message, 'b'); }
});

// ---------------------------------------------------------------------------
// 18.2 末端 / 载荷
// ---------------------------------------------------------------------------
$('btn-ee').addEventListener('click', async () => {
  const ee = $('ee').value;
  const payload = Number($('payload').value) || 0;
  if (ee === 'gripper' && !await nonBlockingConfirm('确认夹爪 v2 已经装回、线走好、开合核对过？\n带爪之前 J2 必须已经是 6 A（16.3 第 2 条）。')) return;
  try {
    const r = await apiPost('/api/end_effector', { end_effector: ee, payload_kg: payload });
    log(`末端 → ${ee}，载荷 ${payload} kg；容量 ${JSON.stringify(r.capacities)}`, 'g');
    if (r.warn) log(r.warn, 'w');
  } catch (e) { log('改末端配置失败：' + e.message, 'b'); }
});

// ---------------------------------------------------------------------------
// 18.3 停机 / 从停机启动 / 扶持停机
// ---------------------------------------------------------------------------
function parkPrereq() {
  return {
    gripper_empty: $('pk-empty').checked,
    workspace_clear: $('pk-clear').checked,
    shelf_ready: $('pk-shelf').checked,
  };
}

$('btn-park').addEventListener('click', async () => {
  const prereq = parkPrereq();
  if (!prereq.workspace_clear || !prereq.shelf_ready) {
    nbAlert('停机前提没勾选：工作区已清空、搁架已放好（垫片调好）。');
    return;
  }
  try {
    log('停机：生成预演 ...', 'w');
    const p = await apiPost('/api/park', { preview: true, prereq });
    (p.segments || []).forEach((s) => log(`  ${s.label}  T=${s.T}s`));
    if (p.preview && p.preview.park && p.preview.park.note) log(p.preview.park.note, 'w');
    if (p.descent && p.descent.note) log('下降路径：' + p.descent.note, 'w');
    if (EXEC_MODE === 'preview') {
      log('停机预演完成，未动电机。要执行：先切“直接执行”，再点一次“停机（18.3）”。', 'g');
      return;
    }
    if (!await nonBlockingConfirm('停机预演已生成（见日志）。执行停机？\n\n抬高 → 收拢+折腕+转 J1 → 预停机点（读 I₀）\n→ 下降到 P（读 I₁）→ 搁架接住判定 → 按 J6→J1 失能。\n\n全程人不碰臂。')) return;
    await apiPost('/api/park', { preview: false, prereq });
    log('停机流程已启动', 'w');
  } catch (e) {
    log('停机失败：' + e.message, 'b');
    nbAlert('停机失败：' + e.message);
  }
});

$('btn-unpark').addEventListener('click', async () => {
  // 52.5 第 8 条：不固定发 confirmed: true。启停比对不过时执行器会拒绝，原文里
  // 要“看过实物、点确定”；用户看过实物、在这里确认了，才带 confirmed 重发一次。
  const go = async (confirmed) => {
    await apiPost('/api/park/unpark', { preview: false, confirmed });
    log(confirmed ? '离开搁架已开始（已确认）：J2 先单独抬到 30°，再到收拢点'
                  : '离开搁架已开始：J2 先单独抬到 30°，再到收拢点', 'w');
  };
  try {
    await go(false);
    return;
  } catch (e) {
    const txt = String(e.message || '');
    if (!/差|停机|挪过|确认|比对/.test(txt)) {
      log('离开搁架被拒：' + txt, 'b');
      return;
    }
    // 52.2 第 10 条 + 54.1 第 1 条：不阻塞的确认框，真的要等用户点“确定”才发请求
    const ok = await nonBlockingConfirm('离开搁架：' + txt + '\n看过实物、确认臂确实在搁架上？'
      + '（确定 = 已确认；取消 = 不动）');
    if (!ok) { log('离开搁架：没有确认，没动', 'w'); return; }
    try {
      await go(true);
    } catch (err) {
      log('离开搁架被拒：' + err.message, 'b');
    }
  }
});

$('btn-park-ack').addEventListener('click', async () => {
  if (!await nonBlockingConfirm('已经看过实物：停机后臂确实被动过/姿态不对，确认没问题、解除运动拦截？')) return;
  try {
    const r = await apiPost('/api/park/ack', {});
    log(r.msg || '已解除启停比对拦截', 'g');
  } catch (e) { log('解除失败：' + e.message, 'b'); }
});

$('btn-park-teach').addEventListener('click', async () => {
  if (!STATE || !STATE.startup_done) {
    nbAlert('还没使能：实际位置要先完成零扭矩启动才能读。');
    return;
  }
  const q = (STATE.joints || []).map((j) => j.out_deg);
  if (q.length !== 6 || q.some((v) => v === null || v === undefined)) {
    nbAlert('读不到完整六关节位置，不能记录。');
    return;
  }
  const txt = q.map((v, i) => `J${i + 1} ${Number(v).toFixed(2)}°`).join('  ');
  if (!await nonBlockingConfirm(`把当前六关节位置记录为搁架停机位置？\n\n${txt}\n\n只记录，不运动；会覆盖 config/park.json 的 poses.park。`)) return;
  try {
    const r = await apiPost('/api/park/teach', { confirmed: true });
    log('停机位置已记录：' + (r.q || []).map((v) => v.toFixed(1)).join(' / ') +
        `（J1 侧 ${r.park_side}）`, 'g');
  } catch (e) { log('记录停机位置失败：' + e.message, 'b'); nbAlert('记录失败：' + e.message); }
});

$('btn-recover').addEventListener('click', async () => {
  try {
    const r = await apiPost('/api/recover', {});
    log(r.msg || '已恢复', 'g');
  } catch (e) { log('恢复失败：' + e.message, 'b'); }
});

$('btn-disable-all').addEventListener('click', async () => {
  if (!await nonBlockingConfirm('紧急全部失能：六颗立即断使能，臂没有刹车，会掉下来。\n先扶住臂；失能以后要断电重上电才能再使能。确认？')) return;
  if (!await nonBlockingConfirm('再次确认：现在立即全部失能？\n能用“停机”或“扶持停机”时不要用这个。')) return;
  try {
    await apiPost('/api/disable_all', { confirmed: true, reason: 'web emergency' });
    log('紧急全部失能：已断使能（臂可能已掉下；必要时拉空开）', 'b');
  } catch (e) { log('紧急失能失败：' + e.message, 'b'); nbAlert('紧急失能失败：' + e.message); }
});

$('btn-park-drop').addEventListener('click', async () => {
  if (!await nonBlockingConfirm('就地失能、落到搁架上：六颗按 J6→J1 依次失能（间隔 0.5 s），'
    + '臂会自己滑进 V 槽。只用在停机中途停在搁架上方的时候。\n\n'
    + '确认前请看一眼臂周围没有人/线。继续？')) return;
  try {
    const r = await apiPost('/api/park/drop', { confirmed: true });
    log('就地失能：' + (r.msg || '已失能'), 'b');
  } catch (e) { log('就地失能失败：' + e.message, 'b'); }
});

$('btn-support-park').addEventListener('click', async () => {
  if (!await nonBlockingConfirm('扶持停机（备用）：六颗一起失能。\n必须：臂已在零位、人已用手扶住前臂。继续？')) return;
  if (!await nonBlockingConfirm('再确认一次：已扶住，现在全部失能？')) return;
  try {
    await apiPost('/api/park/support', { confirmed: true });
    log('扶持停机：已全部失能', 'w');
  } catch (e) { log('扶持停机失败：' + e.message, 'b'); }
});

// ---------------------------------------------------------------------------
// 18.4 Kt 标定
// ---------------------------------------------------------------------------
let KT_OPEN = false;
function openKt() {
  KT_OPEN = true;
  $('kt-modal').classList.remove('hidden');
  refreshKt();
}
function closeKt() {
  KT_OPEN = false;
  $('kt-modal').classList.add('hidden');
}
$('btn-kt').addEventListener('click', openKt);
$('kt-close').addEventListener('click', closeKt);

async function refreshKt() {
  try {
    const r = await getJSON('/api/kt/points');
    renderKtPoints(r);
  } catch (e) {
    $('kt-points').textContent = '读标定点失败：' + e.message;
  }
}

async function renderKtPoints(r) {
  const rows = (r.points || []).map((p, i) =>
    `<tr><td>${p.group}</td><td>${p.label}</td><td>${p.q.map((v) => Number(v).toFixed(0)).join(', ')}</td>` +
    `<td>${p.load_kg}</td><td>${p.joints.join(',')}</td>` +
    `<td><button class="btn kt-goto" data-i="${i}" style="padding:1px 6px">走到</button></td></tr>`).join('');
  $('kt-points').innerHTML =
    `<table style="width:100%;border-collapse:collapse;font-size:11px">` +
    `<thead><tr><th>组</th><th>点</th><th>q</th><th>挂重kg</th><th>拟合关节</th><th></th></tr></thead>` +
    `<tbody>${rows}</tbody></table>`;
  $('kt-points').querySelectorAll('.kt-goto').forEach((b) => {
    b.addEventListener('click', async () => {
      const p = r.points[Number(b.dataset.i)];
      if (!await nonBlockingConfirm(`走到 ${p.label}：q = ${p.q.join(', ')}？\n先预演确认围栏/力矩预检。`)) return;
      try {
        const pv = await apiPost('/api/kt/goto', { q: p.q, preview: true });
        log(`Kt ${p.label} 预演：${(pv.preview.segments || []).length} 段`, 'g');
        if (!await nonBlockingConfirm('预演完成。执行走到该姿态？')) return;
        await apiPost('/api/kt/goto', { q: p.q, preview: false });
        $('kt-load').value = p.load_kg;
        $('kt-joints').value = p.joints.join(',');
      } catch (e) { log('走到标定点失败：' + e.message, 'b'); }
    });
  });
  const rr = (r.rows || []).map((x) =>
    `<tr><td>${x.joint}</td><td>${x.label || ''}</td><td>${x.load_kg}</td>` +
    `<td>${Number(x.current).toFixed(3)}</td><td>${Number(x.tau).toFixed(3)}</td>` +
    `<td>${x.full_scale_a === null ? '—' : x.full_scale_a}</td></tr>`).join('');
  $('kt-rows').innerHTML = rr
    ? `<table style="width:100%;border-collapse:collapse"><thead><tr><th>关节</th><th>点</th>` +
      `<th>挂重</th><th>I A</th><th>τ N·m</th><th>满量程 A</th></tr></thead><tbody>${rr}</tbody></table>`
    : '<span class="muted">还没有采样</span>';
}
$('kt-refresh').addEventListener('click', refreshKt);
$('kt-reset').addEventListener('click', async () => {
  try { await apiPost('/api/kt/reset', {}); refreshKt(); }
  catch (e) { log(e.message, 'b'); }
});
$('kt-sample').addEventListener('click', async () => {
  const joints = $('kt-joints').value.split(',').map((x) => x.trim().toUpperCase()).filter(Boolean);
  const load = Number($('kt-load').value) || 0;
  if (!await nonBlockingConfirm(`对 ${joints.join(',')} 采样？挂重 ${load} kg，取 20 个样本。\n确认重物已挂稳、人不在 +x 方向。`)) return;
  try {
    const r = await apiPost('/api/kt/sample', { joints, load_kg: load, label: `挂${load}kg` });
    log(`Kt 采样：${r.rows.map((x) => `${x.joint} ${x.current} A / τ ${x.tau}`).join('；')}`, 'g');
    refreshKt();
  } catch (e) { log('Kt 采样失败：' + e.message, 'b'); }
});
$('kt-fit').addEventListener('click', async () => {
  try {
    const r = await apiPost('/api/kt/fit', { save: true });
    const lines = Object.entries(r.fit || {}).map(([k, v]) =>
      `${k}: Kt=${v.kt_eff === null ? '—' : v.kt_eff} b=${v.offset === null ? '—' : v.offset} ` +
      `R²=${v.r2 === null ? '—' : v.r2}（${v.n} 点）`);
    $('kt-fit-out').innerHTML = lines.map((x) => `<div>${x}</div>`).join('') +
      `<div class="muted">R²≥0.95：${(r.r2_ok || []).join(',') || '无'}；容量 ${JSON.stringify(r.capacities)}</div>`;
    log('Kt 拟合：' + lines.join('；'), 'g');
    refreshKt();
  } catch (e) { log('Kt 拟合失败：' + e.message, 'b'); }
});

$('btn-write-limits').addEventListener('click', async () => {
  if (!await nonBlockingConfirm('按 config/joints.json 把六颗的限位/限流/限速写进 EEPROM（不动零位）？\n写的时候如果某颗原来失能会短暂零扭矩使能；请先扶住/支撑好。')) return;
  try {
    const r = await apiPost('/api/limits/write', { confirmed: true });
    (r.rows || []).forEach((x) => log(
      `${x.name}: 限位 ${JSON.stringify(x.limits_readback)}°，限流 ${x.current_limit_a} A，速度 ${x.speed_limit_rpm} RPM ${x.ok ? 'OK' : 'FAIL'}`,
      x.ok ? 'g' : 'b'));
    log(r.msg || '写限位完成', r.ok ? 'g' : 'b');
  } catch (e) { log('写限位失败：' + e.message, 'b'); nbAlert('写限位失败：' + e.message); }
});

$('tcp-preset').addEventListener('change', async (e) => {
  const next = e.target.value;
  if (next !== 'flange') {
    const label = { probe: '临时针（实测前只能预演）', gripper_tip: '夹爪 tip 161.65',
                    gripper_center: '夹爪中心 139.15' }[next] || next;
    if (!await nonBlockingConfirm(`当前配置是空法兰（L=0）。\n确认已经实际装上 ${label}，并用卡尺核对过长度？\n没装就切过去，TCP 会差 90~181 mm。`)) {
      e.target.value = (STATE && STATE.tcp_preset) || 'flange';
      return;
    }
  }
  try {
    const r = await apiPost('/api/tcp', { preset: next });
    if (r && r.yaw !== undefined) {
      const y = $('yaw');
      y.value = String(r.yaw);
      $('yaw-val').textContent = `${r.yaw}°`;
    }
    lastReach = null;
    if (gizmoOn) { clampGizmoTarget(); scheduleReachCheck(); }
    log('TCP → ' + next + (r && r.yaw !== undefined ? `（ψ=${r.yaw}°）` : ''));
  } catch (err) { log(err.message, 'b'); }
});

const yawEl = $('yaw');
yawEl.addEventListener('input', () => { $('yaw-val').textContent = `${yawEl.value}°`; });
yawEl.addEventListener('change', async () => {
  try {
    await apiPost('/api/yaw', { yaw: Number(yawEl.value) });
    $('yaw-val').textContent = `${yawEl.value}°`;
    lastReach = null;
    if (gizmoOn) scheduleReachCheck();
  } catch (e) { log(e.message, 'b'); }
});

$('btn-ik-all')?.addEventListener('click', async () => {
  const p = STATE && STATE.preview;
  if (!p || !p.target) { log('先点网格或拖出一个目标', 'w'); return; }
  try {
    const r = await postRaw('/api/ik_all', {
      target: p.target, axis: [0, 0, -1],
      yaw: Number(document.getElementById('yaw').value),
      preset: STATE.tcp_preset, free_yaw: false,
    });
    const sols = r.solutions || [];
    if (!sols.length) { $('ik-solutions').innerHTML = '<span class="muted">没有通过筛选的解</span>'; return; }
    $('ik-solutions').innerHTML = sols.map((x, i) => {
      const b = x.branch || {};
      const q = (x.q_deg || []).map((v) => Number(v).toFixed(1)).join(' ');
      return `<div class="row" style="align-items:flex-start;gap:6px;margin:4px 0">` +
        `<button class="btn" data-ik="${i}" style="flex:0 0 auto">预演</button>` +
        `<div style="font-size:11px;line-height:1.5">` +
        `<b>${i === 0 ? '默认 ' : ''}肩 ${b.shoulder} / 肘 ${b.elbow} / 腕 ${b.wrist}</b>` +
        `，变化 ${x.max_change_deg}°，残差 ${x.pos_err_mm} mm<br>q = ${q}</div></div>`;
    }).join('');
    document.querySelectorAll('#ik-solutions [data-ik]').forEach((b) => {
      b.addEventListener('click', async () => {
        const x = sols[Number(b.dataset.ik)];
        try {
          await apiPost('/api/move_joints', { q: x.q_deg, preview: true });
          log(`解析解 ${b.dataset.ik}：已生成预演`, 'g');
        } catch (e) { log('预演失败：' + e.message, 'b'); }
      });
    });
    log(`解析解 ${sols.length} 组，默认第 1 组`, 'g');
  } catch (e) { log('解析解失败：' + e.message, 'b'); }
});

$('speed-scale')?.addEventListener('change', async () => {
  const scale = Number(document.getElementById('speed-scale').value);
  try {
    const r = await apiPost('/api/speed_scale', { scale });
    log(`全局速度倍率 → ${Math.round((r.speed_scale ?? scale) * 100)}%（之后规划生效）`, 'g');
  } catch (e) { log(e.message, 'b'); }
});

$('mode-preview').addEventListener('click', async () => {
  try { await apiPost('/api/exec_mode', { mode: 'preview' }); EXEC_MODE = 'preview'; updateModeUI(); }
  catch (e) { log(e.message, 'b'); }
});
$('mode-direct').addEventListener('click', async () => {
  if (!await nonBlockingConfirm('直接执行模式：点网格、拖 3D 松手、点“执行”或“回零位”都会立即动电机。\n确认已预演、工作区清空、臂已支撑、手在直流空开旁？')) return;
  try { await apiPost('/api/exec_mode', { mode: 'direct' }); EXEC_MODE = 'direct'; updateModeUI(); }
  catch (e) { log(e.message, 'b'); }
});

// 点动按钮
const JOG = [-5, -1, 1, 5];
const jogEl = $('jog');
['J1', 'J2', 'J3', 'J4', 'J5', 'J6'].forEach((j) => {
  const n = document.createElement('span');
  n.className = 'jn'; n.textContent = j; jogEl.appendChild(n);
  JOG.forEach((d) => {
    const b = document.createElement('button');
    b.className = 'btn';
    b.textContent = (d > 0 ? '+' : '') + d;
    b.addEventListener('click', async () => {
      // 直接执行模式下点动也直接动；预演模式下只有勾了“点动直接执行”才动
      const live = EXEC_MODE === 'direct' || document.getElementById('jog-live').checked;
      const preview = !live;
      if (live && !await nonBlockingConfirm(
        `实际点动 ${j} ${d > 0 ? '+' : ''}${d}°？\n臂已支撑、工作区清空、人在直流空开旁？`)) return;
      try {
        await apiPost('/api/jog', { joint: j, delta: d, preview });
        log(`点动 ${j} ${d > 0 ? '+' : ''}${d}°${preview ? '（预演）' : '（实际）'}`,
            preview ? '' : 'w');
      } catch (e) { log('点动失败：' + e.message, 'b'); }
    });
    jogEl.appendChild(b);
  });
});

// ---------------------------------------------------------------------------
// 校准向导（16.3）
// ---------------------------------------------------------------------------
let CALIB_OPEN = false;

function openCalib() {
  CALIB_OPEN = true;
  $('calib-modal').classList.remove('hidden');
  CALIB_SIG = '';
  updateCalib(STATE && STATE.calib, STATE && STATE.calib59,
    !!(STATE && STATE.calibration_gate && STATE.calibration_gate.metal));
}
function closeCalib() {
  CALIB_OPEN = false;
  m59CancelCountdown();
  $('calib-modal').classList.add('hidden');
}
$('trace-start').addEventListener('click', async () => {
  const hz = (CONFIG && CONFIG.trace_hz) || 100;
  const sec = (CONFIG && CONFIG.trace_seconds) || 10;
  try {
    const r = await apiPost('/api/trace/start', { hz, seconds: sec });
    log(`高频采样开始：${r.trace.actual_hz || hz} Hz，${sec}s，文件 ${r.trace.path}`, 'g');
  } catch (e) {
    log('高频采样启动失败：' + e.message, 'b');
  }
});
$('trace-stop').addEventListener('click', async () => {
  try {
    const r = await apiPost('/api/trace/stop', {});
    log(`高频采样停止：${r.trace.samples || 0} 样本，实际 ${r.trace.actual_hz || 0} Hz`, 'g');
  } catch (e) {
    log('高频采样停止失败：' + e.message, 'b');
  }
});
$('btn-calib').addEventListener('click', openCalib);
$('calib-close').addEventListener('click', closeCalib);

function calibStageText(c) {
  const map = {
    ready: '零扭矩中，等摆姿态', zeroed: '已设零，等点动',
    jogged: '已点动，等选方向', done: '完成', error: '出错', idle: '空闲',
  };
  if (!c) return '—';
  return map[c.stage] || c.stage;
}

const CALIB_ORDER = ['J6', 'J5', 'J4', 'J3', 'J2', 'J1'];
let CALIB_STATE = null;
let CALIB_PICK = '';
let CALIB_SIG = '';
let CALIB59_STATE = null;
let CALIB59_SIG = '';

function calibSignature(c) {
  if (!c) return 'null';
  return JSON.stringify({
    active: c.active, joint: c.joint, stage: c.stage, msg: c.msg,
    params: c.params, done: c.done, zeroed: c.zeroed,
    sign_checked: c.sign_checked, signs: c.signs, all_done: c.all_done,
    readonly: READONLY,
  });
}

function updateCalib(c, c59, metal) {
  const modal = document.getElementById('calib-modal');
  if (modal) modal.classList.toggle('m59', !!metal);
  if (metal) {
    CALIB59_STATE = c59 || null;
    const sig = calib59Signature(CALIB59_STATE);
    if (sig !== CALIB59_SIG) {
      CALIB59_SIG = sig;
      renderCalib59(CALIB59_STATE);
    } else {
      updateCalib59Live(CALIB59_STATE);
    }
    return;
  }
  CALIB_STATE = c;
  const sig = calibSignature(c);
  if (sig !== CALIB_SIG) {
    CALIB_SIG = sig;
    renderCalib(c);
  } else {
    updateCalibLive(c);
  }
}

function updateCalibLive(c) {
  if (!c) return;
  const set = (id, text) => { const el = document.getElementById(id); if (el) el.textContent = text; };
  const pos = (c.out_deg === null || c.out_deg === undefined) ? '—' : Number(c.out_deg).toFixed(2);
  set('calib-out', pos + '°');
  set('calib-turns', (c.pos_turns === null || c.pos_turns === undefined) ? '—' : Number(c.pos_turns).toFixed(4) + ' R');
  const batt = (c.battery_v === null || c.battery_v === undefined) ? '—' : Number(c.battery_v).toFixed(2);
  const err = c.error ? `0x${Number(c.error).toString(16).toUpperCase().padStart(4, '0')}` : '正常';
  set('calib-batt', `${batt} V · ${err}`);
  set('calib-mode', `${c.mode ?? '—'} · ${c.current_a ?? '—'} A`);
  set('calib-stage', calibStageText(c));
}

$('calib-body').addEventListener('change', (e) => {
  if (e.target && e.target.id === 'calib-pick') {
    CALIB_PICK = e.target.value;
    const btn = document.getElementById('calib-start-pick');
    const done = !!(CALIB_STATE && CALIB_STATE.done && CALIB_STATE.done[CALIB_PICK]);
    if (btn) btn.textContent = `${done ? '重做' : '开始'}选中的关节（零扭矩使能）`;
  }
  if (e.target && e.target.id === 'm59-power-cycle-9') {
    const btn = document.getElementById('m59-check-zero');
    const pr = (CALIB59_STATE && CALIB59_STATE.park_result) || {};
    if (btn) btn.disabled = READONLY || !e.target.checked || !pr.saved;
  }
});
$('calib-body').addEventListener('input', (e) => {
  const t = e.target;
  if (!t || !t.dataset) return;
  if (t.dataset.m59m !== undefined) M59_EDITS['m:' + t.dataset.m59m] = t.value;
  if (t.dataset.m59mc !== undefined) M59_EDITS['c:' + t.dataset.m59mc] = t.value;
  if (t.dataset.m59l !== undefined) M59_EDITS['l:' + t.dataset.m59l] = t.value;
});
$('calib-body').addEventListener('click', (e) => {
  if (e.target.closest && e.target.closest('#calib-start-pick')) {
    const sel = document.getElementById('calib-pick');
    if (sel) startCalib(sel.value);
    return;
  }
  const ac = e.target.closest && e.target.closest('.calib-act');
  if (ac) { calibAct(ac.dataset.act, ac.dataset.sign); return; }
  if (e.target.closest && e.target.closest('[data-m59-stop]')) {
    m59CancelCountdown();
    doStop();
    return;
  }
  const tid = e.target.closest && e.target.id;
  const jg = e.target.closest && e.target.closest('[data-m59-jog]');
  if (jg) {
    calib59Jog(jg.dataset.m59Jog,
               jg.dataset.delta === undefined ? null : Number(jg.dataset.delta),
               jg.dataset.target === undefined ? null : Number(jg.dataset.target));
    return;
  }
  const zr = e.target.closest && e.target.closest('[data-m59-zero]');
  if (zr) {
    calib59Zero(zr.dataset.m59Zero);
    return;
  }
  const sg = e.target.closest && e.target.closest('[data-m59-sign]');
  if (sg) { calib59ToggleSign(sg.dataset.m59Sign); return; }
  const ms = e.target.closest && e.target.closest('[data-m59-measure]');
  if (ms) {
    m59ClearJointEdits(ms.dataset.m59Measure);
    calib59Call('/api/calib/m59/measure', { joint: ms.dataset.m59Measure },
      `测 ${ms.dataset.m59Measure} 限位`);
    return;
  }
  if (tid === 'm59-start') { calib59Start(); return; }
  if (tid === 'm59-restart') { calib59Restart(); return; }
  if (tid === 'm59-redo0') { calib59Redo0(); return; }
  if (tid === 'm59-enable') { calib59Enable(); return; }
  if (tid === 'm59-signs-ok') { calib59Call('/api/calib/m59/signs_ok', {}, '方向都对了'); return; }
  if (tid === 'm59-results-save') { calib59SaveResults(true); return; }
  if (tid === 'm59-results-recalc') { calib59SaveResults(false); return; }
  if (tid === 'm59-disable-all') { calib59DisableAll(); return; }
  if (tid === 'm59-write-limits') { calib59WriteLimits(); return; }
  if (tid === 'm59-park-read') { calib59Call('/api/calib/m59/park_read', {}, '读搁架位置'); return; }
  if (tid === 'm59-park-force') { calib59ParkForce(); return; }
  if (tid === 'm59-reconnect') { calib59Reconnect(); return; }
  if (tid === 'm59-check-zero') {
    const pc = !!(document.getElementById('m59-power-cycle-9') || {}).checked;
    calib59Call('/api/calib/m59/check_zero', { power_cycle_confirmed: pc }, '断电核零点');
    return;
  }
  if (tid === 'm59-hold-clear') {
    calib59Call('/api/hold_failure/clear', {}, '继续保持');
    return;
  }
  if (e.target.closest && (e.target.closest('#calib-next') || e.target.closest('#calib-next2'))) {
    goNext();
  }
  if (e.target.closest && e.target.closest('#calib-reacquire')) {
    tryAcquire().then(() => updateCalib(STATE && STATE.calib, STATE && STATE.calib59,
      !!(STATE && STATE.calibration_gate && STATE.calibration_gate.metal)));
  }
});

function goNext() {
  const c = CALIB_STATE || {};
  const nextJ = CALIB_ORDER.find((n) => !(c.done && c.done[n]));
  if (nextJ) startCalib(nextJ);
  else closeCalib();
}

function renderCalib(c) {
  if (!c) { $('calib-body').innerHTML = '<p class="muted">还没有校准状态。</p>'; return; }
  const rows = CALIB_ORDER.map((n) => {
    let st = '未校准', cls = '';
    if (c.done && c.done[n]) { st = '完成'; cls = 'done'; }
    else if (c.joint === n && c.active) { st = calibStageText(c); cls = 'pending'; }
    else if (c.zeroed && c.zeroed[n]) { st = '已设零，待方向'; cls = 'pending'; }
    const active = c.joint === n && c.active;
    return `<div class="calib-joint-row">
      <div class="calib-joint-name">${n}</div>
      <div><div class="calib-status ${cls}">${st}</div>
        <div class="calib-status">sign=${c.signs ? c.signs[n] : '?'} ${c.sign_checked && c.sign_checked[n] ? '· 已核对' : ''}</div></div>
      <div>${active ? '<span class="calib-status pending">进行中</span>' : ''}</div>
    </div>`;
  }).join('');

  let activeBlock = '';
  if (c.active) {
    const pos = c.out_deg === null || c.out_deg === undefined ? '—' : c.out_deg.toFixed(2);
    const battery = c.battery_v === null || c.battery_v === undefined ? '—' : c.battery_v.toFixed(2);
    const err = c.error ? `0x${c.error.toString(16).toUpperCase().padStart(4, '0')}` : '正常';
    activeBlock = `
      <div class="calib-ref"><b>${c.joint}</b>：${c.reference}</div>
      <div class="calib-live">
        <div><span>输出端角度</span><b id="calib-out">${pos}°</b></div>
        <div><span>电机位置</span><b id="calib-turns">${c.pos_turns === null ? '—' : c.pos_turns.toFixed(4)} R</b></div>
        <div><span>电池 / 错误</span><b id="calib-batt" style="font-size:13px">${battery} V · ${err}</b></div>
        <div><span>模式 / 电流</span><b id="calib-mode" style="font-size:13px">${c.mode ?? '—'} · ${c.current_a ?? '—'} A</b></div>
        <div><span>阶段</span><b id="calib-stage" style="font-size:13px">${calibStageText(c)}</b></div>
      </div>
      ${c.params ? `<div class="calib-note">已写：限位 ${c.params.limits_deg[0]}…${c.params.limits_deg[1]}°，
        限流 ${c.params.current_limit_a ?? '出厂值不动'} A，速度限制 ${c.params.speed_limit_rpm} RPM，
        零位日期 ${c.params.zero_date}</div>` : ''}
      <div class="calib-note">正方向的物理表现：${c.expected}</div>
    `;
  }

  const pick = CALIB_PICK || CALIB_ORDER.find((n) => !(c.done && c.done[n])) || 'J6';
  const pickDone = !!(c.done && c.done[pick]);
  const pickOpts = CALIB_ORDER.map((n) =>
    `<option value="${n}"${n === pick ? ' selected' : ''}>${n}${c.done && c.done[n] ? '（已完成，可重做）' : ''}</option>`
  ).join('');
  const pickHtml = `<div class="calib-actions" style="margin-top:10px">
    <span class="muted" style="align-self:center">单独校准：</span>
    <select id="calib-pick" style="padding:5px 8px;border-radius:7px;background:#0b1219;color:#cfe0f0;border:1px solid #27384a">${pickOpts}</select>
    <button id="calib-start-pick" class="btn primary" ${READONLY ? 'disabled' : ''}>${pickDone ? '重做' : '开始'}选中的关节（零扭矩使能）</button>
  </div>`;
  let actions = '';
  // 52.1 第 2 条：金属臂下 16.3 的旧流程整个关掉——不显示“设为零位 / 点动 +5° / 方向符合”，
  // 一律走下面的 47.3 面板（零扭矩手拨，面板里没有会让电机出力的按钮）。
  const isMetal = !!(STATE && STATE.calibration_gate && STATE.calibration_gate.metal);
  if (c.active && !isMetal) {
    if (c.stage === 'ready') {
      actions = `<button class="btn primary calib-act" data-act="set_zero">已摆好参考姿态 → 设为零位</button>`;
    } else if (c.stage === 'zeroed') {
      actions = `<button class="btn primary calib-act" data-act="jog">点动 +5°（电机正方向）</button>`;
    } else if (c.stage === 'jogged') {
      actions = `
        <button class="btn primary calib-act" data-act="sign" data-sign="1">方向符合 → sign=+1</button>
        <button class="btn primary calib-act" data-act="sign" data-sign="-1">方向相反 → sign=−1</button>
        <button class="btn calib-act" data-act="return">退回零位（重新看）</button>`;
    } else if (c.stage === 'done') {
      actions = `<button class="btn primary" id="calib-next">按顺序继续下一颗（可选）</button>`;
    } else if (c.stage === 'error') {
      actions = `<button class="btn calib-act" data-act="abort">结束并失能</button>`;
    }
  }
  if (c.active) {
    actions += ` <button class="btn danger calib-act" data-act="abort">中止并失能</button>`;
  }

  $('calib-body').innerHTML = `
    <div class="calib-note" style="margin-top:0">
      默认顺序 J6 → J5 → J4 → J3 → J2 → J1，但<b>任意一颗都可以直接单独开始，不必按顺序</b>。
      每颗关节校准时其余关节全部失能，
      <b>臂必须已经支撑好</b>，人站在直流空开旁。设零流程：清 Homing → 设零 → 回读
      → 写限位/限流/限速 → 存 EEPROM → 全部回读比对。
    </div>
    ${isMetal ? `<div class="calib-note">金属臂：16.3 的旧流程（设为零位 / 点动 / 方向符合）
      整个关掉了（52.1 第 2 条）。只用下面 47.3 面板：零扭矩使能一颗、手拨记读数、设零、记两头、写限位。</div>` : ''}
    <div class="calib-note" style="${isMetal ? 'display:none' : ''}">
      方向简化说法：轴沿 y 的 J2、J3、J4、J6，上面那一头往前走（远离人、往 +x）= 正；
      轴竖直的 J1、J5，从上往下看逆时针 = 正；夹爪张开（h 变大）= 正。<br>
      不要拿机械限位块设零：J1–J5 的零位都在机械行程正中间。J2 机械限位 ±100°，
      所以 EEPROM 写 ±95°、软件 ±90°。
    </div>
    ${c.active ? activeBlock : ''}
    ${c.active ? `<div class="calib-actions">${actions}</div>` : ''}
    ${!c.active && c.joint && c.stage === 'done' ? `<div class="calib-actions"><button class="btn primary" id="calib-next2">按顺序继续下一颗（可选）</button></div>` : ''}
    ${pickHtml}
    <div class="calib-note" style="margin-top:12px">
      在顶部选择任意一颗后点按钮，就是校准会话的“零扭矩使能”：其余五颗先失能，
      这颗切电流模式 0 A${isMetal ? '（金属臂：之后只用 47.3 面板）' : '，之后才会出现“设为零位 / 点动 +5°”'}。已完成的关节会显示“重做”。臂必须先支撑好。
    </div>
    <div style="margin-top:10px">${rows}</div>
    ${READONLY ? '<div class="calib-note warn">当前是只读（没有控制权）。<button class="btn" id="calib-reacquire">重新拿控制权</button></div>' : ''}
    ${c.all_done ? '<div class="calib-note ok">六颗全部完成。关掉此面板，回到“连接”→ 连接真机 → 使能，开始 16.4 验收。</div>' : ''}
    ${c.msg ? `<div class="calib-note">${c.msg}</div>` : ''}
  `;

}

// ---------------------------------------------------------------------------
// ---------------------------------------------------------------------------
// 59 金属臂标定模式（标定页；替代 47.3 的旧工具）
// ---------------------------------------------------------------------------
const M59_JOINTS = ['J1', 'J2', 'J3', 'J4', 'J5', 'J6'];
let M59_LOCK_UNTIL = 0;
let M59_COUNTDOWN = false;
let M59_AUDIO = null;
let M59_ENABLING = false;
let M59_COUNT_TOKEN = 0;
let M59_EDITS = {};
let M59_BIG = { text: '', cls: '', detail: '' };

function m59Sleep(ms) { return new Promise((r) => setTimeout(r, ms)); }
function m59Audio() {
  try {
    const AC = window.AudioContext || window.webkitAudioContext;
    if (!AC) return null;
    if (!M59_AUDIO) M59_AUDIO = new AC();
    if (M59_AUDIO.state === 'suspended') M59_AUDIO.resume();
    return M59_AUDIO;
  } catch (_) { return null; }
}
function beepCalib(freq = 880, dur = 0.12, gain = 0.12) {
  try {
    const ctx = M59_AUDIO || m59Audio();
    if (!ctx) return;
    const o = ctx.createOscillator();
    const g = ctx.createGain();
    o.type = 'sine'; o.frequency.value = freq; g.gain.value = gain;
    o.connect(g).connect(ctx.destination);
    o.start(); o.stop(ctx.currentTime + dur);
  } catch (_) { /* 浏览器不给声音就算了 */ }
}
function m59SetBig(text, cls = '', detail = '') {
  M59_BIG = { text: text || '', cls: cls || '', detail: detail || '' };
  const el = document.getElementById('m59-big');
  if (el) {
    el.className = 'm59-big ' + (cls || '');
    el.innerHTML = (text ? `<b>${text}</b>` : '')
      + (detail ? `<div class="muted">${detail}</div>` : '');
  }
}
function m59CancelCountdown() {
  M59_COUNT_TOKEN += 1;
  if (M59_COUNTDOWN) {
    M59_COUNTDOWN = false;
    const btn = document.getElementById('m59-enable');
    if (btn) btn.textContent = '5 秒后使能';
  }
}

function calib59QText(n) {
  const j = ((STATE && STATE.joints) || []).find((x) => x.name === n);
  return (j && j.out_deg !== null && j.out_deg !== undefined)
    ? Number(j.out_deg).toFixed(2) + '°' : '—';
}

// 64.3 第 7 条：第 3、4 步表格"当前"那一格，报警码不是 0 时在读数后面用红字写"报警 0x____"（和日志一样四位）
function calib59QHtml(n) {
  const j = ((STATE && STATE.joints) || []).find((x) => x.name === n);
  const err = j ? Number(j.error) : 0;
  const alarm = (Number.isFinite(err) && err !== 0)
    ? ` <span style="color:#ff6b6b">报警 0x${err.toString(16).toUpperCase().padStart(4, '0')}</span>` : '';
  return calib59QText(n) + alarm;
}

function calib59Signature(c) {
  if (!c) return 'null';
  return JSON.stringify({
    active: c.active, enabled: c.enabled, step: c.step, msg: c.msg,
    moving: c.moving, moving_joint: c.moving_joint, busy: c.busy, action: c.action,
    j2_6a: c.j2_6a, signs: c.signs, signs_checked: c.signs_checked,
    signs_confirmed: c.signs_confirmed, zeroed: c.zeroed,
    direction_tested: c.direction_tested, direction_tests: c.direction_tests,
    step0_done: c.step0_done, write_limits_ok: c.write_limits_ok,
    park_saved_connect_seq: c.park_saved_connect_seq,
    measurements: c.measurements,
    limits: c.limits, results_warnings: c.results_warnings,
    park_result: c.park_result, park_warnings: c.park_warnings,
    zero_check: c.zero_check, done_at: c.done_at, idle_reminder: c.idle_reminder,
    hold_failure: !!(STATE && STATE.hold_failure),
    connected: !!(STATE && STATE.connected),
    enabling: M59_ENABLING,
    snap: Object.keys(c.snapshot_params || {}), readonly: READONLY,
  });
}

function updateCalib59Live(c) {
  if (!c) return;
  for (const n of M59_JOINTS) {
    const el = document.getElementById('m59-q-' + n);
    if (el) el.innerHTML = calib59QHtml(n);
  }
}

function m59Num(sel) {
  const el = document.querySelector(sel);
  if (!el) return null;
  const v = String(el.value == null ? '' : el.value).trim();
  if (v === '') return null;
  const x = Number(v);
  return Number.isFinite(x) ? x : null;
}

function m59ClearJointEdits(n) {
  for (const k of Object.keys(M59_EDITS)) {
    if (k.includes(':' + n + ':')) delete M59_EDITS[k];
  }
}

function m59Val(key, fallback) {
  return (Object.prototype.hasOwnProperty.call(M59_EDITS, key)
    ? M59_EDITS[key] : (fallback === undefined || fallback === null ? '' : fallback));
}

function renderCalib59(c) {
  const body = document.getElementById('calib-body');
  if (!body) return;
  const dis = READONLY ? 'disabled' : '';
  if (!c) {
    body.innerHTML = '<p class="muted">还没有标定状态。</p>';
    return;
  }
  if (!c.active) {
    const doneHtml = c.done_at
      ? `<div class="calib-note ok" style="margin-top:8px">
           <b>已标定 ${c.done_at}</b>。门槛已放开；要重新标定会清掉这次结果。
         </div>
         <button class="btn danger" id="m59-restart" ${dis}>重新标定（清掉标定结果，从第 0 步开始）</button>`
      : '';
    body.innerHTML = `
      <div class="calib-note">
        <b>59 金属臂标定。</b> 第 0 步先把臂躺在搁架上、六颗全部失能；程序零扭矩逐颗读参数，
        把 EEPROM 位置限位改成“当前读数 ±300°”，存快照，再失能。这一步不动臂。
      </div>
      <div class="calib-note" style="margin-top:8px">
        第 0 步先把 EEPROM 限位改成临时的 ±300°（不是最终限位）；后面用电机电流顶挡块测实际限位，
        最后一步再写回真正的三层限位。
      </div>
      ${doneHtml}
      <label style="display:block;margin:8px 0">
        <input type="checkbox" id="m59-j2-6a" ${c.j2_6a ? 'checked' : ''}>
        J2 限流换成 6 A（勾了才写；不勾就保持现在读到的值）
      </label>
      ${c.done_at ? '' : `<button class="btn primary" id="m59-start" ${dis}>开始标定（第 0 步）</button>`}
      ${c.msg ? `<div class="calib-note" style="margin-top:8px">${c.msg}</div>` : ''}
    `;
    return;
  }
  const busy = !!(c.moving || c.busy);
  const canMove = !!c.enabled && !busy && !READONLY;
  const disMove = canMove ? '' : 'disabled';
  const zeroed = c.zeroed || {};
  const tested = c.direction_tested || {};
  const tests = c.direction_tests || {};
  const signs = c.signs || {};
  const meas = c.measurements || {};
  const lims = c.limits || {};
  const warnings = c.results_warnings || [];

  const jointRows = M59_JOINTS.map((n) => {
    const sg = signs[n] === undefined ? '—' : (signs[n] === 1 ? '+1' : (signs[n] === -1 ? '−1' : String(signs[n])));
    const jog = (d, txt) => `<button class="btn tiny" data-m59-jog="${n}" data-delta="${d}" ${disMove}>${txt}</button>`;
    const afterZero = !!zeroed[n];
    const bigOk = (afterZero && canMove) ? '' : 'disabled';
    const dt = tests[n] || {};
    const tried = (dt.plus ? '+10✓ ' : '') + (dt.minus ? '−10✓' : '');
    return `<tr>
      <td><b>${n}</b></td>
      <td><span id="m59-q-${n}">${calib59QHtml(n)}</span></td>
      <td>${jog(-5, '−5')}${jog(-1, '−1')}${jog(1, '+1')}${jog(5, '+5')}
          <button class="btn tiny" data-m59-jog="${n}" data-delta="10" ${bigOk}>+10</button>
          <button class="btn tiny" data-m59-jog="${n}" data-delta="-10" ${bigOk}>−10</button>
          <button class="btn tiny" data-m59-jog="${n}" data-target="0" ${bigOk}>回 0</button></td>
      <td>${zeroed[n] ? '<span style="color:#8ecbff">已记零</span>' : '未记零'}
          <button class="btn tiny" data-m59-zero="${n}" ${canMove ? '' : 'disabled'}>记零</button></td>
      <td>sign=${sg} <button class="btn tiny" data-m59-sign="${n}" ${canMove ? '' : 'disabled'}>改 sign</button>
          ${tried || (tested[n] ? '· 已试' : '')}</td>
    </tr>`;
  }).join('');

  const measureButtons = ['J5', 'J4', 'J3', 'J2'].map((n) => {
    const e = meas[n] || {};
    const p = e.plus ? `+${Number(e.plus.angle).toFixed(2)}°/${e.plus.current ?? '—'}A` : '＋没记';
    const q = e.minus ? `−${Number(e.minus.angle).toFixed(2)}°/${e.minus.current ?? '—'}A` : '−没记';
    const nc = (e.no_contact || []).length ? ` <span style="color:#ffd166">（${(e.no_contact || []).join('/')} 没碰到）</span>` : '';
    return `<div class="m59-measure-row">
      <button class="btn" data-m59-measure="${n}" ${(!busy && c.signs_confirmed && c.enabled && !READONLY && zeroed[n]) ? '' : 'disabled'}>测 ${n} 限位</button>
      <span class="muted">${p} ${q}${nc}</span>
    </div>`;
  }).join('');

  const contactRows = ['J2', 'J3', 'J4', 'J5'].map((n) => {
    const e = meas[n] || {};
    const p = e.plus || {};
    const q = e.minus || {};
    return `<tr>
      <td>${n}</td>
      <td><input data-m59m="${n}:plus" size="7" value="${m59Val('m:' + n + ':plus', p.angle)}" style="width:72px"></td>
      <td><input data-m59mc="${n}:plus" size="6" value="${m59Val('c:' + n + ':plus', p.current)}" style="width:58px"></td>
      <td><input data-m59m="${n}:minus" size="7" value="${m59Val('m:' + n + ':minus', q.angle)}" style="width:72px"></td>
      <td><input data-m59mc="${n}:minus" size="6" value="${m59Val('c:' + n + ':minus', q.current)}" style="width:58px"></td>
      <td>${e.travel ?? '—'}</td>
      <td>${(e.no_contact || []).join(', ') || '—'}</td>
    </tr>`;
  }).join('');

  const limitRows = M59_JOINTS.map((n) => {
    const e = lims[n] || {};
    const cell = (key) => {
      const v = e[key] || ['', ''];
      return `<input data-m59l="${n}:${key}:0" size="6" value="${m59Val('l:' + n + ':' + key + ':0', v[0])}" style="width:62px">
              <input data-m59l="${n}:${key}:1" size="6" value="${m59Val('l:' + n + ':' + key + ':1', v[1])}" style="width:62px">`;
    };
    return `<tr><td><b>${n}</b></td><td>${cell('eeprom')}</td><td>${cell('soft')}</td><td>${cell('safe')}</td></tr>`;
  }).join('');

  const pr = c.park_result || null;
  const zero = c.zero_check || null;
  const warnHtml = warnings.length
    ? `<div class="calib-note warn" style="margin-top:6px">${warnings.map((w) => `· ${w.text || w}`).join('<br>')}</div>` : '';
  const parkWarn = (c.park_warnings || []).length
    ? `<div class="calib-note warn" style="margin-top:6px">搁架读数提示：<br>${c.park_warnings.map((w) => `· ${w}`).join('<br>')}</div>` : '';

  const dirsAll = M59_JOINTS.every((n) => zeroed[n]
    && (tests[n] || {}).plus && (tests[n] || {}).minus);
  const hf = STATE && STATE.hold_failure;
  body.innerHTML = `
    <div class="m59-stopbar">
      <button class="btn danger m59-stopbtn" data-m59-stop>停（原地保持）</button>
      ${hf ? '<button class="btn" id="m59-hold-clear">继续保持（读六颗，都可信才清）</button>' : ''}
      ${hf ? `<span class="m59-holdmsg">${hf.msg || '保持失效'}</span>` : ''}
    </div>
    ${!c.step0_done ? `<div class="calib-note warn" style="margin-top:6px">
      第 0 步没做完（快照不到六颗）。<button class="btn primary" id="m59-redo0" ${dis}>重做第 0 步</button>
      <button class="btn danger" id="m59-restart" ${dis}>重新标定（清掉结果）</button>
    </div>` : `<div style="margin-top:6px"><button class="btn danger" id="m59-restart" ${dis}>重新标定（清掉结果）</button></div>`}
    <div id="m59-big" class="m59-big ${M59_BIG.cls}">
      ${M59_BIG.text ? `<b>${M59_BIG.text}</b>` : ''}
      ${M59_BIG.detail ? `<div class="muted">${M59_BIG.detail}</div>` : ''}
    </div>
    <div class="calib-note" style="margin-top:0">
      <b>59 标定模式</b>：不自动回零/停机，不做搁架上方抬 J2、围栏/力矩/路径检查；
      报警码、保持失效、读数异常照常保护。按第 0 步 → 第 9 步做；按停是原地保持，不自动失能。
      <br>${c.msg || ''}
    </div>
    <div class="calib-note" style="margin-top:6px">
      第 1 步使能前，一只手把臂扶直，另一只手点“5 秒后使能”，倒计时后立刻去扶住手腕 J5/J6；
      六颗进保持后慢慢松手。使能后六颗都是"使能"、没有报警，就直接做第 3 步。
    </div>
    ${c.idle_reminder ? '<div class="calib-note warn">已经 10 分钟没操作：没有自动动作、没有失能，请扶好臂。</div>' : ''}

    <div class="m59-section">
      <b>第 0 步</b>：参数快照 + 临时 EEPROM 限位（${c.j2_6a ? 'J2 6 A 已勾选' : 'J2 6 A 未勾'})
      ${Object.keys(c.snapshot_params || {}).length ? '<span style="color:#8ecbff">· 已完成</span>' : ''}
    </div>
    <div class="m59-section">
      <b>第 1 步：立直、使能</b>
      <label style="margin-left:8px"><input type="checkbox" id="m59-power-cycle"> 已经断电重上电</label>
      <button class="btn primary" id="m59-enable" style="margin-left:8px" ${(!busy && !READONLY && !c.enabled && c.step0_done && !M59_ENABLING) ? '' : 'disabled'}>${c.enabled ? '已使能（灰）' : (M59_ENABLING ? '正在使能…' : (M59_COUNTDOWN ? '取消' : '5 秒后使能'))}</button>
      <span class="muted">${c.enabled ? '· 当前已使能保持' : (c.step0_done ? '· 当前未使能' : '· 先做完第 0 步')}</span>
    </div>
    <div class="m59-section">
      <span style="color:#888"><b style="color:#888;font-weight:normal">第 2 步（只有使能时报了 0x0200 才看）</b>
      如果第 1 步使能时有一颗报 0x0200：停下，把报警前 1 s 的位置/目标/模式报 PC；断电重上电，臂整个放搁架上再使能一次；
      还报就停下等 PC；不报就用 ±5° 点动把臂立起来。</span>
    </div>
    <div class="m59-section">
      <b>第 3、4 步：记零 / 看方向</b>
      <table class="m59-table"><thead><tr><th>关节</th><th>当前</th><th>点动（记零前 ±5°，记零后 ±30°；回 0 为 5°/s）</th><th>记零</th><th>sign</th></tr></thead>
      <tbody>${jointRows}</tbody></table>
      <button class="btn primary" id="m59-signs-ok" style="margin-top:6px"
        ${(busy || !c.enabled || c.signs_confirmed || READONLY || !dirsAll) ? 'disabled' : ''}>方向都对了</button>
      ${c.signs_confirmed ? '<span style="color:#8ecbff;margin-left:8px">· 已确认方向</span>' : ''}
      <div class="muted" style="margin-top:4px">每颗先看 +10° 和 −10° 与动画同向再回 0；对不上点“改 sign”，改完再试。</div>
    </div>
    <div class="m59-section">
      <b>第 5 步：测限位（J5 → J4 → J3 → J2）</b>
      <div class="muted">目标给到设计挡块 +10°，≤5°/s；碰到=连续 0.3 s 几乎不动（头 1 s 不判）。</div>
      ${measureButtons}
    </div>
    <div class="m59-section">
      <b>第 6 步：结果、三层限位（每个数都能手改）</b>
      ${warnHtml}
      <div class="muted">接触角（正/负）和电流：</div>
      <table class="m59-table"><thead><tr><th>关节</th><th>+角</th><th>+电流</th><th>−角</th><th>−电流</th><th>行程</th><th>没碰</th></tr></thead>
      <tbody>${contactRows}</tbody></table>
      <div class="muted" style="margin-top:4px">三层限位（EEPROM / 软件 / 运动中）：</div>
      <table class="m59-table"><thead><tr><th>关节</th><th>EEPROM</th><th>软件</th><th>运动中</th></tr></thead>
      <tbody>${limitRows}</tbody></table>
      <button class="btn" id="m59-results-recalc" style="margin-top:6px" ${READONLY ? 'disabled' : ''}>按接触角重算</button>
      <button class="btn primary" id="m59-results-save" style="margin-top:6px" ${READONLY ? 'disabled' : ''}>存结果</button>
    </div>
    <div class="m59-section">
      <b>第 7 步：放回搁架，写 EEPROM</b>
      <div class="muted">先扶住臂 → 点“全部失能”（下面的按钮）→ 把臂放回搁架（J1≈−90°，前臂管进 U 型，腕自然垂下）。</div>
      <button class="btn danger" id="m59-disable-all" style="margin-top:4px" ${READONLY ? 'disabled' : ''}>全部失能（先扶住臂）</button>
      <label style="display:block;margin-top:6px"><input type="checkbox" id="m59-on-shelf"> 臂在搁架上（放稳了）</label>
      <button class="btn primary" id="m59-write-limits" ${READONLY ? 'disabled' : ''} disabled>写限位</button>
      <span class="muted">${c.enabled ? '· 还使能着：先全部失能' : '· 已失能'}</span>
    </div>
    <div class="m59-section">
      <b>第 8 步：记搁架位置</b>
      <button class="btn" id="m59-park-read" ${(busy || c.enabled || READONLY || !c.write_limits_ok) ? 'disabled' : ''}>读搁架位置</button>
      ${parkWarn}
      ${pr ? `<div class="muted" style="margin-top:4px">q = [${(pr.q || []).map((v) => Number(v).toFixed(2)).join(', ')}]，h = ${pr.h ?? '—'} mm ${pr.saved ? '（已存）' : '（未存）'}</div>` : ''}
      ${(pr && !pr.saved && (c.park_warnings || []).length)
        ? `<button class="btn" id="m59-park-force" style="margin-top:4px" ${READONLY ? 'disabled' : ''}>就用这个（强制存）</button>` : ''}
      <div class="muted" style="margin-top:4px">h = 141.6 + 206.6·cos(q2)；q1、h 离名义值大时先看臂放好没有。</div>
    </div>
    <div class="m59-section">
      <b>第 9 步：断电重上电，核零点</b>
      <div class="muted" style="margin-top:4px">拉空开断电 ≥10 s、上电以后点“重新连接”；再勾下面这一项。</div>
      <button class="btn" id="m59-reconnect" ${(READONLY || c.enabled || busy || !(pr && pr.saved)) ? 'disabled' : ''}>重新连接（断电后）</button>
      <label style="margin-left:8px"><input type="checkbox" id="m59-power-cycle-9"> 已经拉空开断电 ≥10 s 再上电</label>
      <button class="btn primary" id="m59-check-zero" ${(busy || READONLY || !(pr && pr.saved)) ? 'disabled' : ''}>核零点</button>
      ${zero ? `<div class="muted" style="margin-top:4px">${zero.ok ? '过' : '不过'}：最大差 ${zero.max_diff_deg}°（≤2°）</div>` : ''}
      ${c.done_at ? `<div class="calib-note ok" style="margin-top:6px">已标定 ${c.done_at}；门禁已放开。接下来是 47.4（要等 58.1 核过、用户说可以）。</div>` : ''}
    </div>
    ${c.done_at ? '' : ''}
  `;
}

async function calib59Call(path, body, label) {
  if (READONLY) return null;
  try {
    const r = await apiPost(path, body || {});
    if (r && r.calib59) {
      STATE.calib59 = r.calib59;
      updateCalib(STATE.calib, r.calib59, true);
    }
    if (r && r.msg) log(r.msg, 'g');
    else if (label) log(label + '完成', 'g');
    if (r && r.ok === false) log((label || '标定') + '返回 false', 'b');
    if (r && r.warnings && r.warnings.length) log((label || '标定') + '提示：' + r.warnings.join('；'), 'w');
    return r;
  } catch (e) {
    log((label || '标定') + '失败：' + e.message, 'b');
    return null;
  }
}

async function calib59Start() {
  if (READONLY) return;
  const j2 = !!(document.getElementById('m59-j2-6a') || {}).checked;
  if (!await nonBlockingConfirm(
    '开始标定（第 0 步）？\n\n臂要躺在搁架上、六颗全部失能。程序会零扭矩逐颗使能、读参数、\n' +
    '把 EEPROM 限位改成当前读数 ±300°，存快照，再逐颗失能。\n' +
    (j2 ? 'J2 限流会写 6 A。' : 'J2 限流这次不改。') + '\n继续？')) return;
  M59_EDITS = {};
  M59_BIG = { text: '', cls: '', detail: '' };
  await calib59Call('/api/calib/m59/start', { j2_6a: j2 }, '开始标定');
}

async function calib59Restart() {
  if (READONLY) return;
  if (!await nonBlockingConfirm(
    '重新标定？\n\n会清掉这次标定结果（已标定日期、核零点、结果表、搁架读数、\n' +
    '零点/sign 记录），从第 0 步重新开始。确认吗？')) return;
  const j2 = !!(document.getElementById('m59-j2-6a') || {}).checked;
  M59_EDITS = {};
  M59_BIG = { text: '', cls: '', detail: '' };
  await calib59Call('/api/calib/m59/start', { j2_6a: j2, restart: true }, '重新标定');
}

async function calib59Redo0() {
  if (READONLY) return;
  if (!await nonBlockingConfirm(
    '重做第 0 步？\n\n会清掉没做完的快照，重新零扭矩逐颗读参数、\n' +
    '把 EEPROM 限位改成当前读数 ±300°。臂要还在搁架上、全部失能。')) return;
  const j2 = !!(document.getElementById('m59-j2-6a') || {}).checked;
  await calib59Call('/api/calib/m59/start', { j2_6a: j2, restart: true }, '重做第 0 步');
}

async function calib59Enable() {
  if (READONLY) return;
  if (M59_COUNTDOWN) { m59CancelCountdown(); return; }
  if (M59_ENABLING) return;
  const pc = !!(document.getElementById('m59-power-cycle') || {}).checked;
  const btn = document.getElementById('m59-enable');
  const token = ++M59_COUNT_TOKEN;
  let succeeded = false;
  M59_COUNTDOWN = true;
  m59Audio();
  try {
    for (let n = 5; n >= 1; n--) {
      if (token !== M59_COUNT_TOKEN) return;
      if (btn) btn.textContent = `取消（${n}）`;
      beepCalib(880, 0.1);
      await m59Sleep(1000);
    }
    if (token !== M59_COUNT_TOKEN) return;
    if (btn) { btn.textContent = '正在使能…'; btn.disabled = true; }
    M59_ENABLING = true;
    M59_BIG = { text: '正在使能，扶住手腕别松手', cls: '', detail: '六颗保持以前别松手' };
    m59SetBig(M59_BIG.text, '', M59_BIG.detail);
    const ticker = setInterval(() => { if (M59_ENABLING) beepCalib(660, 0.06, 0.06); }, 500);
    let r;
    try {
      r = await apiPost('/api/calib/m59/enable', {
        confirmed_supported: true, power_cycle_confirmed: pc,
      });
    } finally {
      clearInterval(ticker);
      M59_ENABLING = false;
    }
    if (r && r.ok && r.startup_done !== false) {
      M59_COUNTDOWN = false;
      succeeded = true;
      beepCalib(1040, 0.9, 0.2);
      m59SetBig('可以松手', 'ok', '六颗都进了保持');
      log(r.msg || '已使能', 'g');
    } else {
      throw new Error((r && r.msg) || '后端没有返回成功');
    }
  } catch (e) {
    // 61.1 第 6 条：失败三声低音间隔 0.3 s；不管中途点过什么都要响、要大字。
    M59_COUNTDOWN = false;
    for (let i = 0; i < 3; i++) {
      setTimeout(() => beepCalib(220, 0.16, 0.18), i * 300);
    }
    m59SetBig('没使能上，扶住别松手', 'bad', e.message || '使能失败');
    log('标定模式使能失败：' + (e.message || e), 'b');
    M59_BIG = { text: '没使能上，扶住别松手', cls: 'bad', detail: e.message || '使能失败' };
  } finally {
    M59_COUNTDOWN = false;
    M59_ENABLING = false;
    if (token === M59_COUNT_TOKEN || succeeded) {
      if (btn) {
        btn.textContent = succeeded ? '已使能' : '5 秒后使能';
        btn.disabled = succeeded;
      }
    }
  }
}

async function calib59Zero(joint) {
  if (READONLY) return;
  const e = ((CALIB59_STATE && CALIB59_STATE.measurements) || {})[joint] || {};
  const has = !!(e.plus || e.minus || (e.no_contact && e.no_contact.length));
  if (has && !await nonBlockingConfirm(
    `${joint} 已经测过两头。记零会清掉 ${joint} 测过的两头，确认会清掉再改？`)) return;
  const r = await calib59Call('/api/calib/m59/zero',
    { joint, clear_measured: has }, `记零 ${joint}`);
  if (r && r.ok) {
    m59ClearJointEdits(joint);
    M59_LOCK_UNTIL = Date.now() + 1200;
  }
}

async function calib59Jog(joint, delta, target) {
  if (READONLY) return;
  if (Date.now() < M59_LOCK_UNTIL) { log('改完配置 1 秒内先别动（防误判）', 'w'); return; }
  const body = { joint };
  if (target !== null && target !== undefined) body.target = target;
  else body.delta = Number(delta || 0);
  await calib59Call('/api/calib/m59/jog', body, `点动 ${joint}`);
}

async function calib59ToggleSign(joint) {
  if (READONLY) return;
  const s = CALIB59_STATE && CALIB59_STATE.signs ? CALIB59_STATE.signs[joint] : null;
  const want = (s === -1) ? 1 : -1;
  const e = ((CALIB59_STATE && CALIB59_STATE.measurements) || {})[joint] || {};
  const has = !!(e.plus || e.minus || (e.no_contact && e.no_contact.length));
  if (!await nonBlockingConfirm(`把 ${joint} 的 sign 改成 ${want > 0 ? '+1' : '−1'}？\n\n只改换算，不给电机写命令；offset 和三层限位一起翻。`)) return;
  if (has && !await nonBlockingConfirm(
    `${joint} 已经测过两头。改 sign 会清掉 ${joint} 测过的两头，确认会清掉再改？`)) return;
  const r = await calib59Call('/api/calib/m59/sign',
    { joint, sign: want, clear_measured: has }, `改 ${joint} sign`);
  if (r && r.ok) {
    m59ClearJointEdits(joint);
    M59_LOCK_UNTIL = Date.now() + 1200;
  }
}

async function calib59Reconnect() {
  if (READONLY) return;
  if (!await nonBlockingConfirm(
    '已经拉空开断电 ≥10 s、重新上电了吗？\n\n点确定会断开再重新连接总线；这一步不使能。')) return;
  try {
    const mode = (STATE && STATE.mode === 'mock') ? 'mock' : 'real';
    await apiPost('/api/connect', { mode });
    log('已重新连接（没有使能）', 'g');
  } catch (e) {
    log('重新连接失败：' + e.message, 'b');
  }
}

async function calib59DisableAll() {
  if (READONLY) return;
  if (!await nonBlockingConfirm('全部失能？\n\n先扶住臂再点；臂会倒。失能以后要断电重上电才能再使能。')) return;
  try {
    await apiPost('/api/disable_all', { confirmed: true, reason: '59 标定：用户全部失能' });
    log('已全部失能', 'g');
  } catch (e) { log('全部失能失败：' + e.message, 'b'); }
}

function calib59ReadResults() {
  const measurements = {};
  for (const n of ['J2', 'J3', 'J4', 'J5']) {
    const p = m59Num(`[data-m59m="${n}:plus"]`);
    const q = m59Num(`[data-m59m="${n}:minus"]`);
    const pc = m59Num(`[data-m59mc="${n}:plus"]`);
    const qc = m59Num(`[data-m59mc="${n}:minus"]`);
    if (p === null && q === null && pc === null && qc === null) continue;
    const e = {};
    if (p !== null) e.plus = { angle: p, ...(pc === null ? {} : { current: pc }) };
    if (q !== null) e.minus = { angle: q, ...(qc === null ? {} : { current: qc }) };
    measurements[n] = e;
  }
  const limits = {};
  let complete = true;
  for (const n of M59_JOINTS) {
    const row = {};
    let any = false;
    for (const k of ['eeprom', 'soft', 'safe']) {
      const lo = m59Num(`[data-m59l="${n}:${k}:0"]`);
      const hi = m59Num(`[data-m59l="${n}:${k}:1"]`);
      if (lo !== null || hi !== null) any = true;
      if (lo === null || hi === null) complete = false;
      else row[k] = [lo, hi];
    }
    if (any) limits[n] = row;
  }
  return { measurements, limits, complete };
}

async function calib59SaveResults(saveBoth) {
  if (READONLY) return;
  const { measurements, limits, complete } = calib59ReadResults();
  const body = { measurements };
  if (saveBoth && complete) body.limits = limits;
  const r = await calib59Call('/api/calib/m59/results', body,
    saveBoth ? (complete ? '存结果' : '存结果（三层限位不齐，只按接触角重算）') : '按接触角重算');
  if (r && r.ok) {
    M59_EDITS = {};
    CALIB59_SIG = '';
    updateCalib(STATE && STATE.calib, STATE && STATE.calib59, true);
  }
}

async function calib59WriteLimits() {
  if (READONLY) return;
  const checked = !!(document.getElementById('m59-on-shelf') || {}).checked;
  if (!checked) { log('先勾“臂在搁架上”再写限位', 'b'); return; }
  await calib59Call('/api/calib/m59/write_limits', { on_shelf: true }, '写 EEPROM 限位');
}

async function calib59ParkForce() {
  await calib59Call('/api/calib/m59/park_read', { force: true }, '强制存搁架位置');
}

// 59 第 7 步：没勾“臂在搁架上”时写限位按钮保持灰。
document.addEventListener('change', (e) => {
  if (e.target && e.target.id === 'm59-on-shelf') {
    const b = document.getElementById('m59-write-limits');
    if (b) b.disabled = READONLY || !e.target.checked;
  }
});

async function startCalib(joint) {
  if (READONLY) return;
  if (!await nonBlockingConfirm(`开始校准 ${joint}？\n\n会先让其余 5 个关节失能，再对 ${joint} 零扭矩使能（电流模式 0 A，输出端可用手转动）。\n臂必须已经支撑好，人站在直流空开旁。继续？`)) return;
  try {
    const r = await apiPost('/api/calib/prepare', { joint, confirmed_supported: true });
    STATE.calib = r.calib;
    updateCalib(r.calib);
    log(`${joint} 零扭矩使能，当前 ${r.calib.out_deg}°`, 'g');
  } catch (e) {
    log('校准准备失败：' + e.message, 'b');
    nbAlert('校准准备失败：' + e.message);
  }
}

async function calibAct(act, sign) {
  if (READONLY) return;
  try {
    let r = null;
    if (act === 'set_zero') {
      if (!await nonBlockingConfirm('确认已经把关节摆到参考姿态（看上方说明）？\n将清除 Homing 并把当前位置设为零，回读 |q|<0.05° 才保存。')) return;
      r = await apiPost('/api/calib/set_zero', { joint: STATE.calib.joint });
    } else if (act === 'jog') {
      r = await apiPost('/api/calib/jog', { joint: STATE.calib.joint, delta: 5 });
    } else if (act === 'sign') {
      const s = Number(sign);
      if (!await nonBlockingConfirm(`确认实际方向对应 sign=${s > 0 ? '+1' : '−1'}？\n写入配置后会把关节退回零位并失能。`)) return;
      r = await apiPost('/api/calib/confirm_sign', { joint: STATE.calib.joint, sign: s });
    } else if (act === 'return') {
      r = await apiPost('/api/calib/return', { joint: STATE.calib.joint });
    } else if (act === 'abort') {
      if (!await nonBlockingConfirm('中止校准并失能目标关节？')) return;
      r = await apiPost('/api/calib/abort', {});
    }
    if (r && r.calib) {
      STATE.calib = r.calib;
      updateCalib(r.calib);
      log(r.calib.msg || '校准步骤完成', 'g');
    }
  } catch (e) {
    log('校准失败：' + e.message, 'b');
    nbAlert('校准失败：' + e.message);
  }
}

// ---------------------------------------------------------------------------
// 手动拖动测量
// ---------------------------------------------------------------------------
let MEASURE_OPEN = false;

function openMeasure() {
  MEASURE_OPEN = true;
  $('measure-modal').classList.remove('hidden');
  updateMeasureUI(STATE || {});
}
function closeMeasure() {
  MEASURE_OPEN = false;
  $('measure-modal').classList.add('hidden');
}
$('btn-measure').addEventListener('click', openMeasure);
$('measure-close').addEventListener('click', closeMeasure);

function updateMeasureUI(s) {
  if (!MEASURE_OPEN) return;
  const tcp = s.tcp;
  const set = (id, text) => { const el = document.getElementById(id); if (el) el.textContent = text; };
  set('m-x', tcp ? Number(tcp[0]).toFixed(1) : '—');
  set('m-y', tcp ? Number(tcp[1]).toFixed(1) : '—');
  set('m-z', tcp ? Number(tcp[2]).toFixed(1) : '—');
  set('m-preset', s.tcp_preset || '—');
  const drag = !!(s.drag && s.drag.active);
  set('m-state', drag ? '零扭矩（可拖动）' : '位置保持');
  $('m-start').disabled = drag || !s.connected || READONLY;
  $('m-stop').disabled = !drag || READONLY;
  $('m-record').disabled = !s.connected || (s.motion && s.motion.busy);
  const rows = (s.measurements || []).slice().reverse().map((r, i) => {
    const t = r.tcp ? `(${r.tcp[0].toFixed(1)}, ${r.tcp[1].toFixed(1)}, ${r.tcp[2].toFixed(1)})` : '—';
    const a = r.actual ? `(${r.actual[0].toFixed(1)}, ${r.actual[1].toFixed(1)}, ${r.actual[2].toFixed(1)})` : '—';
    return `<tr><td>${(s.measurements.length - i)}</td><td>${r.time || ''}</td>` +
      `<td>${t}</td><td>${a}</td><td class="${r.err_mm > 5 ? 'bad' : (r.err_mm !== null ? 'ok' : '')}">` +
      `${r.err_mm === null || r.err_mm === undefined ? '—' : r.err_mm.toFixed(2)}</td></tr>`;
  }).join('');
  const tb = document.querySelector('#m-table tbody');
  if (tb) tb.innerHTML = rows || '<tr><td colspan="5" class="muted">还没有记录</td></tr>';
}

$('m-start').addEventListener('click', async () => {
  if (!await nonBlockingConfirm('所有关节将切到零扭矩（电流模式 0 A），臂会在重力下掉。\n确认已经用手扶住/支撑好末端，人站在直流空开旁？')) return;
  try {
    await apiPost('/api/drag/start', { confirmed: true });
    log('进入零扭矩拖动：扶住末端，拖到实际点', 'w');
    await pollState();
  } catch (e) { log('开始拖动失败：' + e.message, 'b'); nbAlert('开始拖动失败：' + e.message); }
});

$('m-stop').addEventListener('click', async () => {
  try {
    await apiPost('/api/drag/stop', {});
    log('已切回位置保持', 'g');
    await pollState();
  } catch (e) { log('锁定失败：' + e.message, 'b'); }
});

$('m-record').addEventListener('click', async () => {
  const ax = $('m-ax').value.trim(), ay = $('m-ay').value.trim(), az = $('m-az').value.trim();
  let actual = null;
  if (ax !== '' || ay !== '' || az !== '') {
    if (ax === '' || ay === '' || az === '') {
      nbAlert('实际点要么三个都填，要么都不填');
      return;
    }
    actual = [Number(ax), Number(ay), Number(az)];
    if (actual.some((v) => Number.isNaN(v))) { nbAlert('实际坐标不是数字'); return; }
  }
  try {
    const r = await apiPost('/api/measure/record', { actual });
    log(`记录点：TCP (${r.record.tcp.join(', ')}) mm` +
      (r.record.err_mm !== null ? `，偏差 ${r.record.err_mm} mm` : ''), 'g');
    $('m-ax').value = ''; $('m-ay').value = ''; $('m-az').value = '';
    if (STATE) STATE.measurements = r.measurements;
    updateMeasureUI(STATE || {});
  } catch (e) { log('记录失败：' + e.message, 'b'); nbAlert('记录失败：' + e.message); }
});

$('m-clear').addEventListener('click', async () => {
  if (!await nonBlockingConfirm('清空网页里的测量记录？（CSV 文件保留）')) return;
  try {
    await apiPost('/api/measure/clear', {});
    if (STATE) STATE.measurements = [];
    updateMeasureUI(STATE || {});
    log('测量记录已清空', 'w');
  } catch (e) { log('清空失败：' + e.message, 'b'); }
});

// ---------------------------------------------------------------------------
// 渲染
// ---------------------------------------------------------------------------
function resize() {
  const w = canvas.clientWidth, h = canvas.clientHeight;
  if (!w || !h) return;
  renderer.setSize(w, h, false);
  camera.aspect = w / h;
  camera.updateProjectionMatrix();
}
new ResizeObserver(resize).observe(canvas);
resize();

function animate() {
  requestAnimationFrame(animate);
  controls.update();
  renderer.render(scene, camera);
}
animate();

// ---------------------------------------------------------------------------
// 左栏分块收起 / 展开
// 每张卡片标题右侧一个箭头；点标题或箭头收起，再点展开。收起状态按卡片
// 记在 localStorage，刷新后保持；顶部按钮一键全部收起/展开。
// 收起只是隐藏控件，按钮状态和快捷键（空格停）不受影响。
// ---------------------------------------------------------------------------
const LEFT_COLLAPSE_KEY = 'gluon.left.collapsed.v1';

function leftCards() {
  return Array.from(document.querySelectorAll('#left > section.card'));
}

function setLeftCardCollapsed(card, collapsed, save = true) {
  const btn = card.querySelector('.card-toggle');
  const body = card.querySelector('.card-body');
  if (!btn || !body) return;
  card.classList.toggle('collapsed', collapsed);
  btn.setAttribute('aria-expanded', collapsed ? 'false' : 'true');
  body.setAttribute('aria-hidden', collapsed ? 'true' : 'false');
  // 收起的控件不能再用 Tab 选中（老浏览器忽略 inert 也没有副作用）
  body.inert = collapsed;
  if (save) saveLeftCollapse();
}

function saveLeftCollapse() {
  try {
    const keys = leftCards()
      .filter((c) => c.classList.contains('collapsed'))
      .map((c) => c.dataset.cardKey || '')
      .filter(Boolean);
    localStorage.setItem(LEFT_COLLAPSE_KEY, JSON.stringify(keys));
  } catch (_) { /* 无痕模式可能禁用 localStorage */ }
}

function updateLeftToggleAll() {
  const btn = $('btn-left-toggle-all');
  if (!btn) return;
  const anyOpen = leftCards().some((c) => !c.classList.contains('collapsed'));
  btn.textContent = anyOpen ? '全部收起' : '全部展开';
  btn.title = anyOpen ? '把左栏所有分块收起' : '展开左栏所有分块';
}

function initLeftCollapse() {
  let saved = [];
  try { saved = JSON.parse(localStorage.getItem(LEFT_COLLAPSE_KEY) || '[]'); } catch (_) { saved = []; }
  if (!Array.isArray(saved)) saved = [];
  const collapsed = new Set(saved);

  leftCards().forEach((card, i) => {
    if (card.classList.contains('card-collapsible')) return;
    const h3 = card.querySelector(':scope > h3');
    if (!h3) return;
    const title = h3.textContent.trim();
    // 用标题当键：以后增删/挪动卡片，已有收起状态不会串到别的块
    const key = title;
    card.dataset.cardKey = key;

    // 标题以下的内容整体包进 .card-body / .card-body-in，用于收起动画
    const body = document.createElement('div');
    body.className = 'card-body';
    body.id = `left-body-${i}`;
    const inner = document.createElement('div');
    inner.className = 'card-body-in';
    body.appendChild(inner);
    while (h3.nextSibling) inner.appendChild(h3.nextSibling);
    card.appendChild(body);

    h3.classList.add('card-head');
    h3.textContent = '';
    const btn = document.createElement('button');
    btn.type = 'button';
    btn.className = 'card-toggle';
    btn.setAttribute('aria-expanded', 'true');
    btn.setAttribute('aria-controls', body.id);
    btn.title = `收起或展开「${title}」`;
    const titleEl = document.createElement('span');
    titleEl.className = 'card-title';
    titleEl.textContent = title;
    const chev = document.createElement('span');
    chev.className = 'card-chev';
    chev.setAttribute('aria-hidden', 'true');
    btn.append(titleEl, chev);

    btn.addEventListener('click', () => {
      setLeftCardCollapsed(card, !card.classList.contains('collapsed'));
      updateLeftToggleAll();
    });
    h3.appendChild(btn);

    setLeftCardCollapsed(card, collapsed.has(key), false);
    card.classList.add('card-collapsible');
  });

  const allBtn = $('btn-left-toggle-all');
  if (allBtn && !allBtn.dataset.bound) {
    allBtn.dataset.bound = '1';
    allBtn.addEventListener('click', () => {
      const anyOpen = leftCards().some((c) => !c.classList.contains('collapsed'));
      leftCards().forEach((c) => setLeftCardCollapsed(c, anyOpen, false));
      saveLeftCollapse();
      updateLeftToggleAll();
      log(anyOpen ? '左栏分块已全部收起' : '左栏分块已全部展开', 'g');
    });
  }
  updateLeftToggleAll();
}

initLeftCollapse();

window.__arm = { gizmo, gizmoProxy, gizmoSend, setGizmoFromTcp, camera, renderer, controls, scene, setDrag(v) { gizmoDragging = !!v; }, get state() { return STATE; }, get mode() { return EXEC_MODE; }, get readonly() { return READONLY; } };

init();
setInterval(() => { if (!sseOk) pollState(); }, 500);
log('页面已加载。正在拿控制权…', 'g');

// ---------------------------------------------------------------------------
// 运行时页面快照（debug）：只保留最新一份，写到执行器 runs/web_state.json
// 记录所有按钮的亮/灰、可见性、文字，所有输入/下拉的当前值，以及所有带 id
// 的窗口显示文字。100 ms 一次；内容没变不发。页面只读时也发（不要求 token）。
// ---------------------------------------------------------------------------
function pageStateSummary(s) {
  if (!s) return null;
  return {
    connected: s.connected, startup_done: s.startup_done, msg: s.msg,
    exec_mode: s.exec_mode, tcp_preset: s.tcp_preset, yaw: s.yaw,
    has_plan: s.has_plan, control: s.control, safe_check: s.safe_check,
    motion: s.motion, drag: s.drag, hold: s.hold,
    park: s.park ? {
      park_side: s.park.park_side, park_taught: s.park.park_taught,
      park_taught_at: s.park.park_taught_at,
      step: s.park.step, block: s.park.block, check: s.park.check,
    } : null,
    near_limit: s.near_limit,
  };
}

function collectPageSnapshot() {
  const visible = (el) => {
    try {
      if (!(el.getClientRects && el.getClientRects().length)) return false;
      // 被收起的左栏分块用 visibility:hidden，getClientRects 仍有值
      const cs = getComputedStyle(el);
      return cs.visibility !== 'hidden' && cs.display !== 'none';
    } catch (_) { return false; }
  };
  const textOf = (el) => (el.textContent || '').replace(/\s+/g, ' ').trim().slice(0, 500);
  const buttons = Array.from(document.querySelectorAll('button')).map((el) => ({
    id: el.id || '', text: textOf(el), disabled: !!el.disabled,
    visible: visible(el), class: el.className || '',
  }));
  const fields = Array.from(document.querySelectorAll('input,select,textarea')).map((el) => {
    const o = {
      id: el.id || '', tag: el.tagName.toLowerCase(), type: el.type || '',
      value: el.value, disabled: !!el.disabled, visible: visible(el),
    };
    if (el.tagName === 'INPUT' && (el.type === 'checkbox' || el.type === 'radio')) {
      o.checked = !!el.checked;
    }
    if (el.tagName === 'SELECT') {
      o.selected_text = el.selectedOptions && el.selectedOptions[0]
        ? el.selectedOptions[0].textContent.trim() : '';
      o.options = Array.from(el.options).map((x) => ({ value: x.value, text: x.text }));
    }
    return o;
  });
  const displays = {};
  document.querySelectorAll('[id]').forEach((el) => {
    const t = textOf(el);
    if (t) displays[el.id] = t;
  });
  return {
    snapshot_ts: new Date().toISOString(),
    page_version: WEB_VERSION,
    document_title: document.title,
    url: location.href,
    client_id: CLIENT_ID,
    readonly: !!READONLY,
    exec_mode: EXEC_MODE,
    buttons,
    fields,
    displays,
    state: pageStateSummary(STATE),
  };
}

let lastPageSnapshot = '';
function pushPageSnapshot() {
  try {
    const snap = collectPageSnapshot();
    const raw = JSON.stringify(snap);
    if (raw === lastPageSnapshot) return;
    lastPageSnapshot = raw;
    fetch('/api/debug/page_state', {
      method: 'POST', headers: { 'Content-Type': 'application/json' },
      body: raw, cache: 'no-store',
    }).catch(() => {});
  } catch (_) { /* 快照绝不干扰主流程 */ }
}
setInterval(pushPageSnapshot, 100);


// 24 节 A3b：只失能报保持失效的那一颗（二次确认）
document.getElementById('btn-hold-disable')?.addEventListener('click', async () => {
  const hf = (STATE && STATE.hold_failure) || null;
  if (!hf) return;
  const j = hf.joint;
  const a = await nonBlockingConfirm(`只失能 ${j}？\n其余关节保持使能；${j} 失能以后这一段会掉，先扶住。`);
  if (!a) return;
  const b = await nonBlockingConfirm(`再确认一次：${j} 失能后不会再自动保持。\n如果扶不住，先拉直流空开。`);
  if (!b) return;
  try {
    const r = await apiPost('/api/hold_failure/disable_joint', { joint: j, confirmed: true });
    log(r.msg || `${j} 已单颗失能`, 'b');
  } catch (e) { log(`单颗失能失败：${e.message || e}`, 'b'); }
});
