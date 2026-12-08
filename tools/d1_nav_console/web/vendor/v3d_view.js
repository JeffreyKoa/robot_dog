/**
 * D1 控制台 3D 地图视图（three.js r160）
 * 数据源：/maps/{site}/preview.png（灰度三值：0=占据 127=未知 255=空闲）
 *        + map meta（resolution/origin）+ /pose（TF）+ 航点/出发点
 * 全部浏览器端渲染，无狗侧改动；占据栅格拉伸为墙体，支持旋转/缩放/平移。
 * 由 index.html 经 <script type="module"> 加载，挂载 window.D1V3D。
 */
import * as THREE from '/static/vendor/three.module.min.js';

const OCC_MAX_LUM = 64;    // < 视为占据（墙）
const FREE_MIN_LUM = 192;  // > 视为空闲（地面）
const WALL_H = 0.45;       // 墙体高（m）
const FLOOR_H = 0.02;      // 地板厚（m）

/* ---------- 手工几何构建（避免额外依赖 BufferGeometryUtils） ---------- */
class GeoBuilder {
  constructor() { this.pos = []; this.nor = []; this.idx = []; this.v = 0; }
  box(x0, y0, z0, sx, sy, sz) {
    const p = this.pos, n = this.nor;
    const x1 = x0 + sx, y1 = y0 + sy, z1 = z0 + sz;
    const faces = [
      [[x0,y0,z1],[x1,y0,z1],[x1,y1,z1],[x0,y1,z1],[0,0,1]],
      [[x1,y0,z0],[x0,y0,z0],[x0,y1,z0],[x1,y1,z0],[0,0,-1]],
      [[x1,y0,z1],[x1,y0,z0],[x1,y1,z0],[x1,y1,z1],[1,0,0]],
      [[x0,y0,z0],[x0,y0,z1],[x0,y1,z1],[x0,y1,z0],[-1,0,0]],
      [[x0,y1,z1],[x1,y1,z1],[x1,y1,z0],[x0,y1,z0],[0,1,0]],
    ];
    for (const f of faces) {
      const [a, b, c, d, nm] = f;
      for (const v of [a, b, c, d]) { p.push(...v); n.push(...nm); }
      this.idx.push(this.v, this.v + 1, this.v + 2, this.v, this.v + 2, this.v + 3);
      this.v += 4;
    }
  }
  build() {
    const g = new THREE.BufferGeometry();
    g.setAttribute('position', new THREE.Float32BufferAttribute(this.pos, 3));
    g.setAttribute('normal', new THREE.Float32BufferAttribute(this.nor, 3));
    g.setIndex(this.idx);
    return g;
  }
}

/* ---------- 状态 ---------- */
const S = {
  inited: false, active: false, raf: 0,
  container: null, renderer: null, scene: null, camera: null,
  mapGroup: null, markGroup: null, grid: null,
  mapImg: null, mapMeta: { resolution: 0.05, origin: [0, 0, 0] },
  robotPose: null, homePose: null, poses: [], trajectory: [],
  robotGrp: null, homeGrp: null, wpGrp: null, pathLine: null,
  mapDirty: true, mapKey: '',
  orbit: { theta: Math.PI, phi: 0.95, radius: 20, target: new THREE.Vector3() },
  bounds: { w: 10, h: 10, cx: 0, cy: 0 },
};

/* ---------- 坐标换算：地图米制 → three 场景（Y-up，ROS +Y → -Z） ---------- */
function worldToScene(x, y) { return new THREE.Vector3(x, 0, -y); }
function cellToWorld(px, py) {
  const res = S.mapMeta.resolution || 0.05;
  const o = S.mapMeta.origin || [0, 0, 0];
  const h = S.mapImg ? S.mapImg.height : 0;
  return { x: o[0] + (px + 0.5) * res, y: o[1] + (h - 1 - py + 0.5) * res };
}

/* ---------- 文本精灵（航点编号 / H） ---------- */
function makeTextSprite(text, color) {
  const c = document.createElement('canvas');
  c.width = 64; c.height = 64;
  const ctx = c.getContext('2d');
  ctx.font = 'bold 44px Consolas, monospace';
  ctx.textAlign = 'center'; ctx.textBaseline = 'middle';
  ctx.fillStyle = color;
  ctx.fillText(text, 32, 36);
  const tex = new THREE.CanvasTexture(c);
  const mat = new THREE.SpriteMaterial({ map: tex, transparent: true, depthWrite: false });
  const sp = new THREE.Sprite(mat);
  sp.scale.set(0.9, 0.9, 0.9);
  return sp;
}

/* ---------- 栅格 → 3D 几何（按行合并连续占据格） ---------- */
function buildMapGeometry() {
  if (!S.mapImg || !S.mapImg.complete || !S.mapImg.naturalWidth) return;
  const w = S.mapImg.width, h = S.mapImg.height;
  const off = document.createElement('canvas');
  off.width = w; off.height = h;
  const octx = off.getContext('2d', { willReadFrequently: true });
  octx.drawImage(S.mapImg, 0, 0);
  let data;
  try { data = octx.getImageData(0, 0, w, h).data; } catch (e) { return; }
  const lum = i => 0.299 * data[i] + 0.587 * data[i + 1] + 0.114 * data[i + 2];

  const walls = new GeoBuilder(), floor = new GeoBuilder();
  const res = S.mapMeta.resolution || 0.05;
  for (let py = 0; py < h; py++) {
    const row = py * w;
    let runStart = -1, runType = 0; // 1=occ 2=free
    const flush = (end) => {
      if (runStart < 0) return;
      const a = cellToWorld(runStart, py);
      const sx = (end - runStart) * res;
      if (runType === 1) walls.box(a.x - sx / 2, 0, -a.y - res / 2, sx, WALL_H, res);
      else floor.box(a.x - sx / 2, 0, -a.y - res / 2, sx, FLOOR_H, res);
      runStart = -1;
    };
    for (let px = 0; px < w; px++) {
      const l = lum((row + px) * 4);
      const t = l < OCC_MAX_LUM ? 1 : (l > FREE_MIN_LUM ? 2 : 0);
      if (t !== runType) {
        flush(px);
        if (t) { runStart = px; runType = t; }
      }
    }
    flush(w);
  }
  // 重建地图组
  if (S.mapGroup) { S.scene.remove(S.mapGroup); }
  S.mapGroup = new THREE.Group();
  if (walls.v) S.mapGroup.add(new THREE.Mesh(walls.build(), wallMat));
  if (floor.v) S.mapGroup.add(new THREE.Mesh(floor.build(), floorMat));
  S.scene.add(S.mapGroup);
  // 边界与网格
  const o = S.mapMeta.origin || [0, 0, 0];
  S.bounds = {
    w: w * res, h: h * res,
    cx: o[0] + (w * res) / 2, cy: o[1] + (h * res) / 2,
  };
  if (S.grid) S.scene.remove(S.grid);
  const size = Math.ceil(Math.max(S.bounds.w, S.bounds.h) * 1.6);
  S.grid = new THREE.GridHelper(size, Math.max(8, Math.round(size)), 0x34435F, 0x1B2740);
  S.grid.position.set(S.bounds.cx, -0.001, -S.bounds.cy);
  S.scene.add(S.grid);
  S.mapDirty = false;
  resetView();
}

/* ---------- 标记（机器狗 / 出发点 / 航点 / 路径） ---------- */
function rebuildMarkers() {
  if (!S.scene) return;
  if (S.markGroup) {
    S.markGroup.traverse(o => {
      if (o.geometry) o.geometry.dispose();
      if (o.material && o.material.dispose) o.material.dispose();
    });
    S.scene.remove(S.markGroup);
  }
  const g = new THREE.Group();
  // 机器狗：柱体 + 朝向锥（显示尺度放大，便于远距离辨认）
  const rob = new THREE.Group();
  const body = new THREE.Mesh(new THREE.CylinderGeometry(0.4, 0.4, 0.24, 20), robotMat);
  body.position.y = 0.14;
  const nose = new THREE.Mesh(new THREE.ConeGeometry(0.18, 0.44, 12), robotMat);
  nose.rotation.z = -Math.PI / 2;
  nose.position.set(0.62, 0.14, 0);
  rob.add(body, nose);
  if (S.robotPose && S.robotPose.ok) {
    rob.position.copy(worldToScene(S.robotPose.x, S.robotPose.y));
    rob.rotation.y = -(S.robotPose.yaw || 0);
    rob.visible = true;
  } else rob.visible = false;
  g.add(rob);
  S.robotGrp = rob;
  // 出发点：青色环 + H
  if (S.homePose) {
    const ring = new THREE.Mesh(new THREE.TorusGeometry(0.55, 0.09, 10, 28), homeMat);
    ring.rotation.x = Math.PI / 2;
    ring.position.y = 0.05;
    const hs = makeTextSprite('H', '#38BDF8');
    hs.position.set(0, 0.9, 0);
    const hg = new THREE.Group();
    hg.add(ring, hs);
    hg.position.copy(worldToScene(S.homePose.x, S.homePose.y));
    g.add(hg);
  }
  // 航点：红球 + 编号
  S.poses.forEach((p, i) => {
    const sph = new THREE.Mesh(new THREE.SphereGeometry(0.3, 14, 10), wpMat);
    const lbl = makeTextSprite(String(i + 1), '#60A5FA');
    lbl.position.set(0, 0.8, 0);
    const wg = new THREE.Group();
    wg.add(sph, lbl);
    wg.position.copy(worldToScene(p.x, p.y));
    g.add(wg);
  });
  // 巡航路径（闭环虚线）
  if (S.poses.length > 1) {
    const pts = S.poses.map(p => worldToScene(p.x, p.y).setY(0.06));
    if (S.poses.length > 2) pts.push(pts[0].clone());
    const geo = new THREE.BufferGeometry().setFromPoints(pts);
    const line = new THREE.Line(geo, pathMat);
    line.computeLineDistances();
    g.add(line);
  }
  // 真实走过的轨迹（实线荧光青）
  if (S.trajectory && S.trajectory.length > 1) {
    const tpts = S.trajectory.map(p => worldToScene(p[1], p[2]).setY(0.09));
    const tgeo = new THREE.BufferGeometry().setFromPoints(tpts);
    g.add(new THREE.Line(tgeo, trajMat));
  }
  S.markGroup = g;
  S.scene.add(g);
}

/* ---------- 轨道控制（自实现：左键旋转 / 滚轮缩放 / 右键或 Shift 平移 / 双击复位） ---------- */
const ptrs = new Map();
let pinchDist = 0;
function onPointerDown(e) {
  ptrs.set(e.pointerId, { x: e.clientX, y: e.clientY, btn: e.button, shift: e.shiftKey });
  if (ptrs.size === 2) {
    const [a, b] = [...ptrs.values()];
    pinchDist = Math.hypot(a.x - b.x, a.y - b.y);
  }
  e.target.setPointerCapture?.(e.pointerId);
}
function onPointerMove(e) {
  const prev = ptrs.get(e.pointerId);
  if (!prev) return;
  const dx = e.clientX - prev.x, dy = e.clientY - prev.y;
  if (ptrs.size === 1) {
    if (prev.btn === 2 || prev.shift) pan(dx, dy);
    else { S.orbit.theta -= dx * 0.0055; S.orbit.phi = clamp(S.orbit.phi - dy * 0.0055, 0.12, 1.52); }
  } else if (ptrs.size === 2) {
    const [a, b] = [...ptrs.values()];
    const d = Math.hypot(a.x - b.x, a.y - b.y);
    if (pinchDist > 0) S.orbit.radius = clamp(S.orbit.radius * (pinchDist / d), 1.5, 260);
    pinchDist = d;
    pan(dx * 0.5, dy * 0.5);
  }
  prev.x = e.clientX; prev.y = e.clientY;
  applyCamera();
}
function onPointerUp(e) { ptrs.delete(e.pointerId); pinchDist = 0; }
function onWheel(e) {
  e.preventDefault();
  S.orbit.radius = clamp(S.orbit.radius * (1 + e.deltaY * 0.0011), 1.5, 260);
  applyCamera();
}
function pan(dx, dy) {
  const o = S.orbit;
  const k = o.radius / 700;
  const sinT = Math.sin(o.theta), cosT = Math.cos(o.theta);
  // 相机右向（水平面内）与前向的水平分量
  o.target.x -= (cosT * dx - sinT * dy) * k;
  o.target.z -= (sinT * dx + cosT * dy) * k;
}
function applyCamera() {
  const o = S.orbit, c = S.camera;
  c.position.set(
    o.target.x + o.radius * Math.sin(o.phi) * Math.sin(o.theta),
    o.target.y + o.radius * Math.cos(o.phi),
    o.target.z + o.radius * Math.sin(o.phi) * Math.cos(o.theta)
  );
  c.lookAt(o.target);
}
function clamp(v, a, b) { return Math.min(b, Math.max(a, v)); }
function resetView() {
  const o = S.orbit;
  o.target.set(S.bounds.cx, 0, -S.bounds.cy);
  o.radius = clamp(Math.max(S.bounds.w, S.bounds.h) * 0.95 + 2, 4, 260);
  o.phi = 0.82; o.theta = 0;
  applyCamera();
}

/* ---------- 渲染循环 ---------- */
function loop() {
  if (!S.active) return;
  S.raf = requestAnimationFrame(loop);
  S.renderer.render(S.scene, S.camera);
}

/* ---------- 材质（模块级单例） ---------- */
const wallMat = new THREE.MeshLambertMaterial({ color: 0xC3D2EC });
const floorMat = new THREE.MeshLambertMaterial({ color: 0x2B3A57 });
const robotMat = new THREE.MeshLambertMaterial({ color: 0x22C55E });
const homeMat = new THREE.MeshLambertMaterial({ color: 0x38BDF8 });
const wpMat = new THREE.MeshLambertMaterial({ color: 0xF87171 });
const pathMat = new THREE.LineDashedMaterial({ color: 0x60A5FA, dashSize: 0.3, gapSize: 0.22, transparent: true, opacity: 0.75 });
const trajMat = new THREE.LineBasicMaterial({ color: 0x22D3EE, transparent: true, opacity: 0.95 });

/* ---------- 初始化 ---------- */
function init(container) {
  if (S.inited || !container) return;
  try {
    S.container = container;
    S.renderer = new THREE.WebGLRenderer({ antialias: true });
    S.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    container.appendChild(S.renderer.domElement);
    S.scene = new THREE.Scene();
    S.scene.background = new THREE.Color(0x0B1120);
    S.scene.add(new THREE.AmbientLight(0xffffff, 0.8));
    const dl = new THREE.DirectionalLight(0xffffff, 0.55);
    dl.position.set(8, 14, 6);
    S.scene.add(dl);
    S.camera = new THREE.PerspectiveCamera(55, 1, 0.1, 600);
    const dom = S.renderer.domElement;
    dom.addEventListener('pointerdown', onPointerDown);
    dom.addEventListener('pointermove', onPointerMove);
    dom.addEventListener('pointerup', onPointerUp);
    dom.addEventListener('pointercancel', onPointerUp);
    dom.addEventListener('wheel', onWheel, { passive: false });
    dom.addEventListener('contextmenu', e => e.preventDefault());
    dom.addEventListener('dblclick', resetView);
    new ResizeObserver(() => {
      const w = container.clientWidth, h = container.clientHeight;
      if (!w || !h) return;
      S.renderer.setSize(w, h);
      S.camera.aspect = w / h;
      S.camera.updateProjectionMatrix();
    }).observe(container);
    S.inited = true;
    window.D1V3D_READY = true;
  } catch (e) {
    console.error('D1V3D init failed:', e);
  }
}

/* ---------- 对外 API ---------- */
window.D1V3D = {
  init,
  markMapDirty() { S.mapDirty = true; if (S.active) buildMapGeometry(); },
  sync(data) {
    if (data.mapImg !== undefined) S.mapImg = data.mapImg;
    if (data.mapMeta) S.mapMeta = data.mapMeta;
    if (data.robotPose !== undefined) S.robotPose = data.robotPose;
    if (data.homePose !== undefined) S.homePose = data.homePose;
    if (data.poses !== undefined) S.poses = data.poses;
    if (data.trajectory !== undefined) S.trajectory = data.trajectory || [];
    if (!S.inited || !S.active) return;
    if (S.mapDirty) buildMapGeometry();
    rebuildMarkers();
  },
  setActive(on) {
    if (!S.inited) return;
    S.active = on;
    if (on) {
      if (S.mapDirty) buildMapGeometry();
      rebuildMarkers();
      applyCamera();
      cancelAnimationFrame(S.raf);
      S.raf = requestAnimationFrame(loop);
    } else {
      cancelAnimationFrame(S.raf);
    }
  },
  resetView,
};
