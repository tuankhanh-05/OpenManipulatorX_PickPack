import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { initStage5 } from './stage5.js';
import { buildFactory } from './factory.js';
import { initTeach } from './teach.js';

const $g = id => document.getElementById(id);
const JOINTS = ['joint1', 'joint2', 'joint3', 'joint4'];
const JOINT_LABELS = ['BASE ROTATION', 'SHOULDER', 'ELBOW', 'WRIST'];
// Limits and joint origins are read from the ROBOTIS OpenMANIPULATOR-X URDF.
const LIMITS = [[-Math.PI, Math.PI], [-1.5, 1.5], [-1.5, 1.4], [-1.7, 1.97]];
const DEG = 180 / Math.PI;
const RAD = Math.PI / 180;
const BASE_X = 0.012;
const BASE_Z = 0.0765; // joint-2 height above floor: 0.017 (joint 1 origin) + 0.0595 (URDF)
const PICK_PRODUCT = new THREE.Vector3(0.22, -0.17, 0.080);
const PICK_EE = new THREE.Vector3(0.241, -0.17, 0.080);
const BOX_CENTER = new THREE.Vector3(0.22, 0.17, 0.052);
const SENSOR_X = 0.22;
const BELT_SPEED = 0.10; // m/s
// Two identical workcells (robot + infeed conveyor + packing station), side by side along +X.
// Everything of a cell lives in its own THREE.Group, so every coordinate used by the kinematics,
// Stage 5 and Teach code is expressed in that robot's own base frame (the same numbers for A and B).
const ROBOT_DEFS = [
  { id: 'A', name: 'ROBOT A', color: '#51d5e7', ox: 0 },
  { id: 'B', name: 'ROBOT B', color: '#ffad62', ox: 1.2 }
];
const OVERVIEW_TARGET = new THREE.Vector3(0.72, 0.02, 0.10);
const robots = [];
let selected = null;
const glog = (msg, kind) => (selected || robots[0])?.log(msg, kind);

const scene = new THREE.Scene();
const BG_FACTORY = '#aab6c0', BG_DARK = '#0b1725';
scene.background = new THREE.Color(BG_FACTORY);
scene.fog = new THREE.Fog(BG_FACTORY, 5, 14);
const container = $g('robotViewport');
const camera = new THREE.PerspectiveCamera(42, 1, 0.04, 30);
camera.up.set(0, 0, 1);
camera.position.set(OVERVIEW_TARGET.x + 0.9, OVERVIEW_TARGET.y - 1.9, OVERVIEW_TARGET.z + 1.1);
const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: false });
renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFSoftShadowMap;
renderer.outputColorSpace = THREE.SRGBColorSpace;
renderer.toneMapping = THREE.ACESFilmicToneMapping;
renderer.toneMappingExposure = 1.18;
container.prepend(renderer.domElement);
renderer.domElement.addEventListener('webglcontextlost', e => { e.preventDefault(); glog('WebGL context lost; waiting for restore.', 'log-error'); }, false);
renderer.domElement.addEventListener('webglcontextrestored', () => glog('WebGL context restored.', 'log-ok'), false);
const controls = new OrbitControls(camera, renderer.domElement);
controls.target.copy(OVERVIEW_TARGET);
controls.enableDamping = true;
controls.dampingFactor = 0.075;
controls.minDistance = 0.55;
controls.maxDistance = 4.5;
controls.maxPolarAngle = Math.PI * 0.49;
const hemi = new THREE.HemisphereLight(0xeaf3ff, 0x6f7a84, 1.7);
scene.add(hemi);
const keyLight = new THREE.DirectionalLight(0xffffff, 3.1);
keyLight.position.set(OVERVIEW_TARGET.x + 1.2, -1.5, 2.4);
keyLight.target.position.set(OVERVIEW_TARGET.x, 0.05, 0);
scene.add(keyLight.target);
keyLight.castShadow = true;
keyLight.shadow.mapSize.set(2048, 2048);
Object.assign(keyLight.shadow.camera, { left: -2.3, right: 2.3, top: 1.7, bottom: -1.7, near: 0.5, far: 8 });
keyLight.shadow.camera.updateProjectionMatrix();
keyLight.shadow.bias = -0.0004;
scene.add(keyLight);
const fillLight = new THREE.DirectionalLight(0x55cce5, 1.35);
fillLight.position.set(-1.5, 1.2, 1.6);
scene.add(fillLight);
const rimLight = new THREE.PointLight(0x2b7cff, 1.0, 4.2);
rimLight.position.set(OVERVIEW_TARGET.x, 0.8, 0.9);
scene.add(rimLight);
// One platform under both cells (the factory hall is widened to match).
const floor = new THREE.Mesh(new THREE.PlaneGeometry(3.4, 2.0), new THREE.MeshStandardMaterial({ color: '#8795a1', roughness: 0.5, metalness: 0.35 }));
floor.position.set(0.8, 0.06, -0.012);
floor.receiveShadow = true;
scene.add(floor);
const factory = buildFactory(scene, renderer, { px: 0.8, pw: 3.4, fenceX0: -0.5, fenceX1: 2.2, signX: 0.8 });

const material = (color, metalness = 0.45, roughness = 0.34) => new THREE.MeshStandardMaterial({ color, metalness, roughness, side: THREE.DoubleSide });
const M = {
  dark: material('#202d3b', 0.72, 0.28), blue: material('#1686a7', 0.62, 0.25), cyan: material('#35bfd2', 0.52, 0.28),
  silver: material('#b7c5d1', 0.72, 0.25), rubber: material('#111922', 0.1, 0.7), orange: material('#ff9f55', 0.48, 0.3),
  green: material('#43c994', 0.38, 0.34), belt: material('#1d2935', 0.18, 0.75), box: material('#bd8749', 0.08, 0.8),
  boxInner: material('#684629', 0.04, 0.9), products: [material('#e6a34d', 0.25, 0.4), material('#55b9d1', 0.3, 0.35), material('#9b86d8', 0.3, 0.35)]
};
function mesh(geometry, mat, parent, pos = [0, 0, 0]) {
  const o = new THREE.Mesh(geometry, mat);
  o.position.set(...pos);
  if (geometry.type === 'CylinderGeometry') o.rotation.x = Math.PI / 2;
  o.castShadow = true;
  o.receiveShadow = true;
  parent.add(o);
  return o;
}
function addBox(parent, size, pos, mat) { return mesh(new THREE.BoxGeometry(...size), mat, parent, pos); }
function addCylinder(parent, radius, height, pos, mat) {
  return mesh(new THREE.CylinderGeometry(radius, radius, height, 36), mat, parent, pos);
}
function addBeam(parent, vector, width, depth, mat) {
  const length = Math.hypot(vector[0], vector[1], vector[2]);
  const g = new THREE.Group();
  g.position.set(0, 0, 0);
  g.quaternion.setFromUnitVectors(new THREE.Vector3(1, 0, 0), new THREE.Vector3(...vector).normalize());
  parent.add(g);
  addBox(g, [length, width, depth], [length / 2, 0, 0], mat);
  addCylinder(g, width * 0.58, width * 0.75, [0.012, 0, 0], M.dark);
  addCylinder(g, width * 0.58, width * 0.75, [length - 0.012, 0, 0], M.dark);
  return g;
}
// ---------------------------------------------------------------------------
// Industrial 4-DOF arm in a blue cast-housing style (base block, big shoulder and
// elbow motor housings, tapered arms, black cable hoses, grey tool flange).
// Joint origins/axes are exactly the URDF ones, so kinematics, IK and Pick & Pack are unchanged.
// ---------------------------------------------------------------------------
const R = {
  blue: material('#1c52d8', 0.12, 0.28), blueDark: material('#133a9f', 0.15, 0.34), blueLight: material('#3b73ee', 0.1, 0.3),
  cover: material('#aeb5bd', 0.55, 0.35), coverDark: material('#59616b', 0.5, 0.4), steel: material('#c9ced4', 0.75, 0.25),
  black: material('#14171c', 0.1, 0.55), hose: material('#1a1d22', 0.05, 0.45), rubber: material('#0f1114', 0.0, 0.8),
  white: material('#eef2f6', 0.1, 0.4)
};
function part(geometry, mat, parent, pos = [0, 0, 0], rot = null) {
  const o = new THREE.Mesh(geometry, mat);
  o.position.set(...pos);
  if (rot) o.rotation.set(...rot);
  o.castShadow = true; o.receiveShadow = true;
  parent.add(o);
  return o;
}
const box = (p, size, pos, mat) => part(new THREE.BoxGeometry(...size), mat, p, pos);
// Cylinder with its axis along 'x', 'y' or 'z' (THREE cylinders are y-axis by default).
function cyl(p, r, h, pos, mat, axis = 'z', seg = 40) {
  const rot = axis === 'z' ? [Math.PI / 2, 0, 0] : axis === 'x' ? [0, 0, Math.PI / 2] : null;
  return part(new THREE.CylinderGeometry(r, r, h, seg), mat, p, pos, rot);
}
// Beam from the group origin along `vector`; local x runs along the vector, local y stays world y.
function beamGroup(parent, vector) {
  const g = new THREE.Group();
  g.quaternion.setFromUnitVectors(new THREE.Vector3(1, 0, 0), new THREE.Vector3(...vector).normalize());
  parent.add(g);
  return g;
}
// Tapered, slightly oval arm segment along local +x from x0 to x1 (radius r0 -> r1).
function taper(parent, x0, x1, r0, r1, mat, sy = 1, sz = 1) {
  const m = part(new THREE.CylinderGeometry(r1, r0, x1 - x0, 40), mat, parent, [(x0 + x1) / 2, 0, 0], [0, 0, -Math.PI / 2]);
  m.geometry.scale(sy, 1, sz); // after the -90° roll about z: geometry x -> world y (width), geometry z -> world z (height)
  return m;
}
// Black cable hose through local points.
function hose(parent, pts, r = 0.0052) {
  const curve = new THREE.CatmullRomCurve3(pts.map(p => new THREE.Vector3(...p)));
  return part(new THREE.TubeGeometry(curve, 28, r, 10, false), R.hose, parent);
}
function clamp(parent, pos, r = 0.008) { return part(new THREE.TorusGeometry(r, 0.0025, 8, 16), R.black, parent, pos, [0, Math.PI / 2, 0]); }
function screws(p, n, rad, c, axis, mat = R.coverDark, r = 0.0016) {
  for (let k = 0; k < n; k++) {
    const a = k / n * Math.PI * 2, u = Math.cos(a) * rad, v = Math.sin(a) * rad;
    const pos = axis === 'y' ? [c[0] + u, c[1], c[2] + v] : [c[0] + u, c[1] + v, c[2]];
    cyl(p, r, 0.004, pos, mat, axis, 10);
  }
}
let labelTex = null;
function armLabel() {
  if (!labelTex) {
    const c = document.createElement('canvas'); c.width = 256; c.height = 64; const g = c.getContext('2d');
    g.fillStyle = 'rgba(0,0,0,0)'; g.clearRect(0, 0, 256, 64);
    g.fillStyle = '#ffffff'; g.font = '800 40px Manrope, Arial'; g.textAlign = 'center'; g.textBaseline = 'middle'; g.fillText('OMX-4', 128, 34);
    labelTex = new THREE.CanvasTexture(c); labelTex.colorSpace = THREE.SRGBColorSpace; labelTex.anisotropy = 4;
  }
  return new THREE.MeshBasicMaterial({ map: labelTex, transparent: true, depthWrite: false });
}
// Round motor housing whose rotation axis is the local y axis, with covers/caps on both sides.
function jointHousing(parent, pos, r, len, hump = true) {
  const g = new THREE.Group(); g.position.set(...pos); parent.add(g);
  cyl(g, r, len, [0, 0, 0], R.blue, 'y', 48);
  for (const s of [-1, 1]) {
    cyl(g, r * 0.82, 0.008, [0, s * (len / 2 + 0.002), 0], s < 0 ? R.cover : R.blueDark, 'y', 40);
    cyl(g, r * 0.32, 0.012, [0, s * (len / 2 + 0.007), 0], R.coverDark, 'y', 24);
    screws(g, 6, r * 0.6, [0, s * (len / 2 + 0.006), 0], 'y');
  }
  if (hump) { cyl(g, r * 0.62, len * 0.55, [-r * 0.55, len * 0.62, -r * 0.1], R.blueDark, 'y', 32); }
  return g;
}
function frameLabel(text, color, pos) {
  const c = document.createElement('canvas'); c.width = 64; c.height = 32; const g = c.getContext('2d');
  g.fillStyle = color; g.font = 'bold 22px Arial'; g.textAlign = 'center'; g.textBaseline = 'middle'; g.fillText(text, 32, 17);
  const sp = new THREE.Sprite(new THREE.SpriteMaterial({ map: new THREE.CanvasTexture(c), transparent: true, depthTest: false }));
  sp.position.set(...pos); sp.scale.set(0.034, 0.017, 1); sp.renderOrder = 11; return sp;
}

// Raised label sprite (used by the per-cell labels and the robot name tag).
function makeLabelSprite(text, pos, color = '#b9d9e9', border = 'rgba(87,196,220,.65)') {
  const canvas = document.createElement('canvas'); canvas.width = 512; canvas.height = 128;
  const ctx = canvas.getContext('2d');
  ctx.fillStyle = 'rgba(7,17,29,.86)'; ctx.strokeStyle = border; ctx.lineWidth = 4;
  ctx.beginPath(); ctx.roundRect(4, 4, 504, 120, 18); ctx.fill(); ctx.stroke();
  ctx.fillStyle = color; ctx.font = 'bold 34px Arial'; ctx.textAlign = 'center'; ctx.textBaseline = 'middle'; ctx.fillText(text, 256, 65);
  const tex = new THREE.CanvasTexture(canvas);
  const spr = new THREE.Sprite(new THREE.SpriteMaterial({ map: tex, transparent: true, depthWrite: false }));
  spr.position.set(...pos); spr.scale.set(0.23, 0.058, 1); return spr;
}


// ===========================================================================================
// One complete robot instance: state, 3D cell, control panels, Stage 5 analysis and Teach.
// Everything below was the single-robot application; it now lives in a closure, so every
// function keeps working on "its" robot and the two instances never share state.
// ===========================================================================================
function createRobot(cfg) {
const state = {
  robot: null, officialRobot: null, customRoot: null, modelStatus: 'PREVIEW',
  joints: [0, 0, 0, 0], jointObjects: [], ee: null, toolLink: null,
  previewFingers: [], gripperOpen: true, speed: 1, opacity: 1,
  trail: [], products: [], activeProduct: null, packed: 0, target: 5,
  capacity: 5, boxFill: 0, boxNo: 1, boxesCompleted: 0,
  conveyorOn: false, workcell: {}, fault: null, traj: null, queue: [], spawned: 0, exiting: [], entering: null, frameObjs: [], gPos: 0.02, gTarget: 0.02,
  auto: { running: false, paused: false, phase: 'IDLE', tween: null, wait: 0, after: null, stepMode: false, cycleStart: 0, orderStart: 0 }
};
let TEACH = null; // Teach & Playback module
let S5 = null; // Stage 5 analysis/safety module (initialised after the cell)

// ---- per-robot DOM (detached unless this robot is selected) ----
const mkPart = tplId => { const w = document.createElement('div'); w.style.display = 'contents'; w.append($g(tplId).content.cloneNode(true)); return w; };
const ui = { left: mkPart('tplLeft'), right: mkPart('tplRight'), bottom: mkPart('tplBottom'), dock: document.createElement('div') };
const _cache = new Map();
const $ = id => {
  let e = _cache.get(id);
  if (!e) {
    const q = '#' + id;
    e = ui.left.querySelector(q) || ui.right.querySelector(q) || ui.bottom.querySelector(q) || ui.dock.querySelector(q) || document.getElementById(id);
    if (e) _cache.set(id, e);
  }
  return e;
};
let isActive = false;

// ---- per-robot 3D cell ----
const cell = new THREE.Group(); cell.name = cfg.name + ' workcell'; cell.position.set(cfg.ox, 0, 0); scene.add(cell);
const wp = (o, v = new THREE.Vector3()) => o.getWorldPosition(v).sub(cell.position); // world -> this robot's base frame
const grid = new THREE.GridHelper(1.5, 30, '#5f7587', '#7d909f');
grid.rotation.x = Math.PI / 2; grid.position.set(0.18, 0.06, -0.009); cell.add(grid);
const axes = new THREE.AxesHelper(0.18); axes.position.set(0, 0, 0.002); cell.add(axes);
const trailGeometry = new THREE.BufferGeometry();
state.pathLine = new THREE.Line(new THREE.BufferGeometry(), new THREE.LineBasicMaterial({ color: 0x53d69a })); state.pathLine.visible = false; cell.add(state.pathLine);
const trailLine = new THREE.Line(trailGeometry, new THREE.LineBasicMaterial({ color: 0xffae66, transparent: true, opacity: 0.82 }));
cell.add(trailLine);
const labels = new THREE.Group(); cell.add(labels);
// Selection marker: ring around the robot base + name tag above it.
const selRing = new THREE.Mesh(new THREE.RingGeometry(0.098, 0.112, 64), new THREE.MeshBasicMaterial({ color: cfg.color, transparent: true, opacity: 0.95, side: THREE.DoubleSide, depthWrite: false }));
selRing.position.set(BASE_X, 0, 0.0075); selRing.visible = false; cell.add(selRing);
let tag = null;
function refreshTag() {
  if (tag) { cell.remove(tag); tag.material.map.dispose(); tag.material.dispose(); }
  tag = makeLabelSprite((isActive ? '▶ ' : '') + cfg.name, [0, 0.015, 0.34], isActive ? '#ffffff' : cfg.color, isActive ? cfg.color : 'rgba(87,196,220,.4)');
  tag.renderOrder = 12; cell.add(tag);
}

function log(message, kind = '') {
  const row = document.createElement('div');
  const time = document.createElement('time');
  const span = document.createElement('span');
  time.textContent = new Date().toLocaleTimeString('vi-VN', { hour12: false });
  span.textContent = message;
  if (kind) span.className = kind;
  row.append(time, span);
  $('logConsole').append(row);
  $('logConsole').scrollTop = $('logConsole').scrollHeight;
}
function buildRobotPreview() {
  const root = new THREE.Group();
  root.name = 'Industrial 4-DOF arm (URDF-dimension kinematics)';
  cell.add(root);

  // --- Base: floor plate + square blue base block ----------------------------
  box(root, [0.14, 0.14, 0.006], [BASE_X, 0, 0.003], R.coverDark);
  for (const sx of [-1, 1]) for (const sy of [-1, 1]) cyl(root, 0.006, 0.005, [BASE_X + sx * 0.058, sy * 0.058, 0.0085], R.steel, 'z', 6);
  box(root, [0.105, 0.105, 0.03], [BASE_X, 0, 0.021], R.blue);
  box(root, [0.108, 0.108, 0.006], [BASE_X, 0, 0.0375], R.blueDark);
  box(root, [0.04, 0.05, 0.02], [BASE_X - 0.06, 0, 0.02], R.black);       // cable connector box at the back
  cyl(root, 0.04, 0.006, [BASE_X, 0, 0.043], R.coverDark, 'z', 48);       // slewing ring

  // --- Joint 1 (S axis, yaw) ---------------------------------------------------
  const j1 = new THREE.Group(); j1.position.set(BASE_X, 0, 0.017); root.add(j1);
  cyl(j1, 0.036, 0.012, [0, 0, 0.032], R.blueDark, 'z', 48);
  box(j1, [0.07, 0.082, 0.05], [-0.006, 0, 0.056], R.blue);               // rotating column
  box(j1, [0.05, 0.088, 0.012], [-0.006, 0, 0.083], R.blueDark);

  // --- Joint 2 (L axis, shoulder) ------------------------------------------------
  const link2 = new THREE.Group(); link2.position.set(0, 0, 0.0595); j1.add(link2);
  hose(link2, [[-0.05, 0.03, -0.05], [-0.062, 0.05, -0.02], [-0.04, 0.058, 0.01], [-0.012, 0.05, 0.02]], 0.0048); // base -> shoulder loop
  clamp(link2, [-0.05, 0.03, -0.045], 0.007);
  const j2 = new THREE.Group(); link2.add(j2);
  jointHousing(j2, [0, 0, 0], 0.036, 0.074, true);
  // Lower arm: tapered blue casting from shoulder to elbow
  const up = [0.024, 0, 0.128], upB = beamGroup(j2, up), upL = Math.hypot(...up);
  taper(upB, 0.012, upL - 0.012, 0.031, 0.024, R.blue, 1.0, 0.82);
  box(upB, [upL * 0.55, 0.01, 0.008], [upL * 0.5, -0.0235, 0.0], R.blueLight);   // highlight rib
  box(upB, [0.03, 0.058, 0.012], [upL - 0.016, 0, 0.0], R.blueDark);
  hose(j2, [[-0.022, -0.04, 0.02], [-0.04, -0.062, 0.05], [-0.03, -0.066, 0.09], [0.0, -0.058, 0.118], [0.02, -0.04, 0.132]], 0.0052);
  clamp(j2, [-0.034, -0.063, 0.062]); clamp(j2, [-0.016, -0.064, 0.102]);

  // --- Joint 3 (U axis, elbow) ----------------------------------------------------
  const j3 = new THREE.Group(); j3.position.set(0.024, 0, 0.128); j2.add(j3);
  jointHousing(j3, [0, 0, 0], 0.031, 0.07, true);
  // Upper arm: thick tapered blue tube with label
  const lb = 0.124;
  taper(j3, 0.01, lb - 0.014, 0.029, 0.021, R.blue, 1.0, 0.86);
  box(j3, [0.05, 0.008, 0.009], [0.055, 0.0, 0.0245], R.blueLight);
  const lbl = part(new THREE.PlaneGeometry(0.058, 0.0145), armLabel(), j3, [0.056, -0.0258, 0.0], [Math.PI / 2, 0, 0]); lbl.castShadow = false;
  hose(j3, [[0.012, -0.034, 0.012], [0.04, -0.04, 0.03], [0.08, -0.034, 0.034], [0.118, -0.02, 0.026]], 0.0046);
  clamp(j3, [0.045, -0.04, 0.03], 0.007); clamp(j3, [0.09, -0.032, 0.033], 0.007);

  // --- Joint 4 (B axis, wrist pitch) + tool flange + gripper ----------------------------
  const j4 = new THREE.Group(); j4.position.set(0.124, 0, 0); j3.add(j4);
  jointHousing(j4, [0, 0, 0], 0.025, 0.056, false);
  const link5 = new THREE.Group(); j4.add(link5);
  cyl(link5, 0.02, 0.036, [0.028, 0, 0], R.blue, 'x', 40);                       // wrist barrel
  cyl(link5, 0.0225, 0.006, [0.049, 0, 0], R.cover, 'x', 40);                      // tool flange
  screws(link5, 6, 0.016, [0.0525, 0, 0], 'x');
  box(link5, [0.008, 0.064, 0.05], [0.057, 0, 0], R.coverDark);                    // gripper mount plate
  box(link5, [0.014, 0.052, 0.04], [0.063, 0, 0], R.blueDark);                     // gripper actuator housing
  box(link5, [0.02, 0.096, 0.026], [0.078, 0, 0], R.coverDark);                   // finger rail
  box(link5, [0.016, 0.1, 0.012], [0.07, 0, 0.019], R.cover);
  box(link5, [0.016, 0.1, 0.012], [0.07, 0, -0.019], R.cover);
  for (const s of [-1, 1]) box(link5, [0.022, 0.006, 0.034], [0.078, s * 0.05, 0], R.cover);
  // Two prismatic fingers at the URDF offsets (animated by applyGripper)
  const fingers = [];
  for (const sign of [-1, 1]) {
    const f = new THREE.Group();
    f.position.set(0.0817, sign * 0.041, 0);
    link5.add(f);
    box(f, [0.03, 0.006, 0.03], [0.004, sign * 0.0015, 0], R.steel);
    box(f, [0.05, 0.006, 0.022], [0.032, sign * 0.0015, 0], R.cover);
    box(f, [0.026, 0.006, 0.014], [0.064, sign * 0.0015, 0], R.steel);
    box(f, [0.04, 0.003, 0.018], [0.045, -sign * 0.003, 0], R.rubber);             // rubber grip pad
    box(f, [0.03, 0.007, 0.006], [0.025, sign * 0.0035, 0.012], R.coverDark);
    box(f, [0.03, 0.007, 0.006], [0.025, sign * 0.0035, -0.012], R.coverDark);
    fingers.push(f);
  }
  const ee = new THREE.Group(); ee.position.set(0.126, 0, 0); link5.add(ee);
  state.customRoot = root;
  state.robot = root;
  state.jointObjects = [j1, j2, j3, j4];
  state.toolLink = link5;
  state.ee = ee;
  state.previewFingers = fingers;
  state.modelStatus = 'PREVIEW';
  setGripper(true, false);
  return root;
}

function makeFrame(i, parent, pos, zAlongJointAxis) {
  const g = new THREE.Group(); g.position.copy(pos); if (zAlongJointAxis) g.rotation.x = -Math.PI / 2; // z -> local y (joint 2-4 axis)
  const ax = new THREE.AxesHelper(0.055); ax.material.depthTest = false; ax.renderOrder = 10; g.add(ax);
  const L = 0.07; g.add(frameLabel('x' + i, '#ff7b7b', [L, 0, 0]), frameLabel('y' + i, '#7be08b', [0, L, 0]), frameLabel('z' + i, '#7ab3ff', [0, 0, L]));
  parent.add(g); return g;
}
// Frames follow the DH figure: z(k) is the axis of joint k+1; frame 0 at base, frame 4 at the end effector.
function buildFrames() {
  for (const f of state.frameObjs) f.parent?.remove(f);
  const J = state.jointObjects; if (J.length < 4 || !state.ee) return;
  state.frameObjs = [
    makeFrame(0, cell, new THREE.Vector3(BASE_X, 0, 0.017), false),
    makeFrame(1, J[1].parent, J[1].position.clone(), true),
    makeFrame(2, J[2].parent, J[2].position.clone(), true),
    makeFrame(3, J[3].parent, J[3].position.clone(), true),
    makeFrame(4, state.ee, new THREE.Vector3(), false)
  ];
  const on = $('showFrames')?.checked !== false; state.frameObjs.forEach(f => f.visible = on);
}
function addLabel(text, pos, color = '#b9d9e9') { const s = makeLabelSprite(text, pos, color); labels.add(s); return s; }
function buildConveyor() {
  const g = new THREE.Group(); cell.add(g);
  const y = -0.17;
  addBox(g, [0.55, 0.15, 0.05], [0.015, y, 0.032], M.dark);
  addBox(g, [0.515, 0.116, 0.02], [0.015, y, 0.057], M.belt);
  const rollers = [];
  for (const x of [-0.245, 0.275]) {
    const r = mesh(new THREE.CylinderGeometry(0.018, 0.018, 0.12, 28), M.silver, g, [x, y, 0.058]);
    rollers.push(r);
  }
  for (const yy of [y - 0.066, y + 0.066]) addBox(g, [0.55, 0.012, 0.004], [0.015, yy, 0.066], M.blue);
  const segments = [];
  for (let x = -0.235; x < 0.27; x += 0.065) segments.push(addBox(g, [0.008, 0.114, 0.003], [x, y, 0.0685], M.silver));
  // Photoelectric sensor at the pick station.
  addBox(g, [0.012, 0.018, 0.19], [SENSOR_X, y - 0.092, 0.095], M.dark);
  addBox(g, [0.012, 0.1, 0.012], [SENSOR_X, y - 0.045, 0.19], M.silver);
  const sensor = mesh(new THREE.BoxGeometry(0.026, 0.022, 0.025), M.green, g, [SENSOR_X, y - 0.08, 0.172]);
  addLabel('INFEED CONVEYOR', [0.02, y - 0.02, 0.225]);
  addLabel('PHOTO SENSOR', [SENSOR_X, y - 0.13, 0.25], '#79e4b5');
  state.workcell.conveyor = g; state.workcell.sensor = sensor; state.workcell.beltY = y;
  state.workcell.beltSegments = segments; state.workcell.rollers = rollers;
}
function createTray() {
  const tray = new THREE.Group();
  const w = 0.17, d = 0.145, h = 0.072, t = 0.008;
  addBox(tray, [w, d, t], [0, 0, 0], M.box);
  addBox(tray, [w, t, 0.0035], [0, -d / 2, 0.0058], M.box);
  addBox(tray, [w, t, 0.0035], [0, d / 2, 0.0058], M.box);
  addBox(tray, [t, d, 0.0035], [-w / 2, 0, 0.0058], M.box);
  addBox(tray, [t, d, 0.0035], [w / 2, 0, 0.0058], M.box);
  addBox(tray, [w - 0.02, d - 0.02, 0.003], [0, 0, 0.009], M.boxInner);
  return tray;
}
function buildPackingStation() {
  const g = new THREE.Group(); cell.add(g);
  addBox(g, [0.25, 0.23, 0.035], [BOX_CENTER.x, BOX_CENTER.y, 0.018], M.dark);
  addBox(g, [0.23, 0.21, 0.012], [BOX_CENTER.x, BOX_CENTER.y, 0.041], M.blue);
  const tray = createTray(); tray.position.copy(BOX_CENTER); g.add(tray);
  state.workcell.station = g; state.workcell.tray = tray; state.workcell.trayTemplate = createTray();
  addLabel('PACKING BOX · A', [BOX_CENTER.x, BOX_CENTER.y + 0.15, 0.225]);
  // Output conveyor (carries finished boxes away along +X) and empty-box feeder (+Y side).
  addBox(g, [0.30, 0.16, 0.036], [0.495, BOX_CENTER.y, 0.018], M.dark);
  addBox(g, [0.30, 0.13, 0.01], [0.495, BOX_CENTER.y, 0.042], M.belt);
  state.workcell.outSlats = [0.37, 0.43, 0.49, 0.55, 0.61].map(x => addBox(g, [0.008, 0.13, 0.003], [x, BOX_CENTER.y, 0.0475], M.silver));
  addBox(g, [0.2, 0.14, 0.036], [BOX_CENTER.x, 0.35, 0.018], M.dark);
  addBox(g, [0.18, 0.12, 0.01], [BOX_CENTER.x, 0.35, 0.042], M.belt);
  addLabel('OUTPUT CONVEYOR', [0.5, BOX_CENTER.y, 0.15]);
  addLabel('EMPTY BOX FEED', [BOX_CENTER.x, 0.35, 0.15]);
}
function buildWorkcell() {
  buildConveyor(); buildPackingStation();
  refreshTag();
}

function makeProduct(x, y, z, index) {
  const group = new THREE.Group(); group.position.set(x, y, z);
  const color = M.products[index % M.products.length];
  addBox(group, [0.028, 0.028, 0.028], [0, 0, 0], color);
  addBox(group, [0.03, 0.03, 0.003], [0, 0, 0.0155], M.silver);
  group.userData = { index, packed: false, onBelt: false };
  cell.add(group); state.products.push(group); return group;
}
function removeProducts() {
  for (const p of state.products) p.parent?.remove(p);
  state.products = []; state.activeProduct = null; state.queue = []; state.spawned = 0;
}
function spawnProduct() {
  const p = makeProduct(-0.235, state.workcell.beltY, 0.081, state.spawned++);
  p.userData.onBelt = true; state.queue.push(p); return p;
}
function setConv(text) { if ($('conveyorState').textContent !== text) $('conveyorState').textContent = text; }
function tryPick() {
  const a = state.auto, lead = state.queue[0];
  if (!a.running || a.paused || !a.waitingPick || !lead || !lead.userData.atSensor) return;
  a.waitingPick = false; state.queue.shift(); state.activeProduct = lead; lead.userData.onBelt = false;
  if (state.workcell.sensor) state.workcell.sensor.material = M.green;
  beginPick();
}
function applyGripper(v) {
  if (state.officialRobot?.joints?.gripper_left_joint) state.officialRobot.joints.gripper_left_joint.setJointValue(v);
  if (state.officialRobot?.joints?.gripper_right_joint) state.officialRobot.joints.gripper_right_joint.setJointValue(v);
  if (state.previewFingers.length) { state.previewFingers[0].position.y = -(0.021 + v); state.previewFingers[1].position.y = 0.021 + v; }
}

function setGripper(open, writeLog = true) {
  state.gripperOpen = open;
  state.gTarget = open ? 0.02 : -0.0025; // closed width fits the 28 mm product
  applyGripper(state.gPos);
  $('gripperLabel').textContent = open ? 'OPEN' : 'CLOSED';
  $('gripperStatus').textContent = open ? 'OPEN' : 'CLOSED';
  $('gripDot').style.background = open ? 'var(--green)' : 'var(--orange)';
  $('gripOpen').classList.toggle('primary', open);
  $('gripClose').classList.toggle('primary', !open);
  if (writeLog) log(`Gripper ${open ? 'opened' : 'closed'}.`, 'log-ok');
}
function setJoint(index, degrees, clamp = true) {
  const min = LIMITS[index][0] * DEG, max = LIMITS[index][1] * DEG;
  if (!Number.isFinite(degrees)) return;
  if (clamp) degrees = THREE.MathUtils.clamp(degrees, min, max);
  state.joints[index] = degrees;
  const radians = degrees * RAD;
  if (state.officialRobot?.joints?.[JOINTS[index]]) state.officialRobot.joints[JOINTS[index]].setJointValue(radians);
  else if (state.jointObjects[index]) {
    if (index === 0) state.jointObjects[index].rotation.z = radians;
    else state.jointObjects[index].rotation.y = radians;
  }
  const slider = $('slider' + index), input = $('angle' + index);
  if (slider) slider.value = degrees;
  if (input) input.value = degrees.toFixed(1);
  const value = $('telval' + index), bar = $('telbar' + index);
  if (value) value.textContent = degrees.toFixed(1) + '°';
  if (bar) bar.style.width = ((degrees - min) / (max - min) * 100) + '%';
  updateTelemetry();
}
function buildJointControls() {
  const wrap = $('jointControls'), telemetry = $('jointTelemetry'); wrap.innerHTML = ''; telemetry.innerHTML = '';
  JOINTS.forEach((name, i) => {
    const min = LIMITS[i][0] * DEG, max = LIMITS[i][1] * DEG;
    const row = document.createElement('div'); row.className = 'joint-control';
    row.innerHTML = `<div class="joint-top"><div class="joint-name"><span class="joint-index">J${i + 1}</span>${JOINT_LABELS[i]}</div><input class="joint-angle" id="angle${i}" type="number" min="${min.toFixed(1)}" max="${max.toFixed(1)}" step="0.5" value="0"></div><input class="range" id="slider${i}" type="range" min="${min.toFixed(1)}" max="${max.toFixed(1)}" step="0.5" value="0">`;
    wrap.append(row);
    const t = document.createElement('div'); t.className = 'joint-tel-row';
    t.innerHTML = `<span>J${i + 1}</span><div class="mini-track"><i id="telbar${i}" style="width:50%"></i></div><b id="telval${i}">0.0°</b>`;
    telemetry.append(t);
    $('slider' + i).addEventListener('input', e => { stopAutomationForManual(); manualJoint(i, Number(e.target.value), false); });
    $('angle' + i).addEventListener('change', e => { stopAutomationForManual(); manualJoint(i, Number(e.target.value)); });
  });
  state.joints.forEach((v, i) => setJoint(i, v));
}
function manualJoint(i, deg, clamp) {
  if (S5 && Number.isFinite(deg)) {
    const q = state.joints.slice(); q[i] = THREE.MathUtils.clamp(deg, LIMITS[i][0] * DEG, LIMITS[i][1] * DEG);
    const c = S5.checkPose(q.map(v => v * RAD));
    if (c.min < -0.002) { log(`Blocked: J${i + 1} move would collide with ${c.who}.`, 'log-error'); setJoint(i, state.joints[i]); return; }
  }
  setJoint(i, deg, clamp);
}
let telT = 0;
function updateTelemetry() {
  if (!state.ee) return;
  const nowT = performance.now(); if (nowT - telT < 50) return; telT = nowT;
  state.robot?.updateMatrixWorld(true);
  const pos = new THREE.Vector3(); wp(state.ee, pos);
  const mm = pos.clone().multiplyScalar(1000);
  $('eeX').innerHTML = `${mm.x.toFixed(1)} <em>mm</em>`;
  $('eeY').innerHTML = `${mm.y.toFixed(1)} <em>mm</em>`;
  $('eeZ').innerHTML = `${mm.z.toFixed(1)} <em>mm</em>`;
  $('poseX').textContent = mm.x.toFixed(1); $('poseY').textContent = mm.y.toFixed(1); $('poseZ').textContent = mm.z.toFixed(1);
  const q = state.ee.getWorldQuaternion(new THREE.Quaternion());
  const e = new THREE.Euler().setFromQuaternion(q, 'ZYX');
  $('poseRoll').textContent = (e.x * DEG).toFixed(1);
  $('posePitch').textContent = (e.y * DEG).toFixed(1);
  $('poseYaw').textContent = (e.z * DEG).toFixed(1);
}
const _fkP = new THREE.Vector3();
function fkEnd() { wp(state.ee, _fkP); return _fkP; }

// Forward kinematics derived directly from the official URDF joint origins:
// joint2->joint3 [0.024,0,0.128], joint3->joint4 [0.124,0,0], joint4->EE [0.126,0,0].
function planarFK(q2, q3, q4) {
  const rotateY = (a, v) => [Math.cos(a) * v[0] + Math.sin(a) * v[1], -Math.sin(a) * v[0] + Math.cos(a) * v[1]];
  const a = rotateY(q2, [0.024, 0.128]);
  const b = rotateY(q2 + q3, [0.124, 0]);
  const c = rotateY(q2 + q3 + q4, [0.126, 0]);
  return [a[0] + b[0] + c[0], BASE_Z + a[1] + b[1] + c[1]];
}
function solve3(A, b) {
  const m = A.map((r, i) => [...r, b[i]]);
  for (let c = 0; c < 3; c++) {
    let pivot = c;
    for (let r = c + 1; r < 3; r++) if (Math.abs(m[r][c]) > Math.abs(m[pivot][c])) pivot = r;
    if (Math.abs(m[pivot][c]) < 1e-10) throw new Error('Cấu hình gần điểm kỳ dị, không thể giải IK ổn định.');
    [m[c], m[pivot]] = [m[pivot], m[c]];
    const d = m[c][c]; for (let j = c; j < 4; j++) m[c][j] /= d;
    for (let r = 0; r < 3; r++) if (r !== c) { const f = m[r][c]; for (let j = c; j < 4; j++) m[r][j] -= f * m[c][j]; }
  }
  return [m[0][3], m[1][3], m[2][3]];
}
function checkArmClearance(q) {
  const [q1, q2, q3, q4] = q;
  const rotateY = (a, v) => [Math.cos(a) * v[0] + Math.sin(a) * v[1], -Math.sin(a) * v[0] + Math.cos(a) * v[1]];
  const p3v = rotateY(q2, [0.024, 0.128]);
  const p4v = rotateY(q2 + q3, [0.124, 0]);
  const pev = rotateY(q2 + q3 + q4, [0.126, 0]);
  const z3 = BASE_Z + p3v[1];
  const z4 = z3 + p4v[1];
  const ze = z4 + pev[1];
  if (Math.min(z3, z4, ze) < 0.022) throw new Error('Safety interlock: quỹ đạo có nguy cơ đưa khâu robot va chạm mặt bàn.');
  const radial = Math.abs(BASE_X + p3v[0] + p4v[0] + pev[0]);
  if (radial > 0.39) throw new Error('Safety interlock: cánh tay vượt giới hạn vùng làm việc.');
}
function faultStop(msg) {
  TEACH?.abort('safety stop');
  state.traj = null;
  state.auto.tween = null; state.auto.running = false; state.auto.paused = false; state.auto.wait = 0; state.auto.after = null; state.conveyorOn = false;
  state.fault = msg; $('conveyorState').textContent = 'STOPPED'; $('robotState').textContent = 'SAFETY STOP'; $('stateDot').className = 'status-dot error';
  $('safetyStatus').textContent = 'FAULT'; $('safetyStatus').style.color = '#ff858b';
  log(`${msg} Motion stopped. Use RECOVER to clear the fault.`, 'log-error'); S5?.event('FAULT', msg); cfg.onFault?.(api, msg);
}
function commandPose(x, y, z, duration, onDone, opts) {
  try {
    const q = solveIK(x, y, z, opts);
    const pc = S5 ? S5.checkPath(state.joints.map(v => v * RAD), q) : { ok: true };
    if (!pc.ok) throw new Error(pc.reason);
    if (pc.warn) log('Singularity warning on planned path: ' + pc.warn, 'log-error');
    moveJoints(q, duration, onDone);
    $('safetyStatus').textContent = 'CLEAR'; $('safetyStatus').style.color = 'var(--green)';
    return true;
  } catch (err) { faultStop(err.message); return false; }
}
function recoverFault() {
  if (!state.fault && $('safetyStatus').textContent !== 'FAULT') { log('No fault to recover.'); return; }
  const c = state.activeProduct;
  if (c && state.toolLink && c.parent === state.toolLink) { c.parent.remove(c); state.products = state.products.filter(p => p !== c); state.activeProduct = null; S5?.reject(); log('Carried product discarded as reject.'); }
  state.fault = null; setGripper(true, false);
  $('safetyStatus').textContent = 'CLEAR'; $('safetyStatus').style.color = 'var(--green)'; $('robotState').textContent = 'RECOVERING'; $('stateDot').className = 'status-dot paused';
  moveJoints([0, 0, 0, 0], 1.0, () => { $('robotState').textContent = 'IDLE'; $('stateDot').className = 'status-dot green-dot'; log('Recovery complete. Press START for a new order.', 'log-ok'); S5?.event('INFO', 'Fault recovered'); });
}
const L1 = Math.hypot(0.024, 0.128), L2 = 0.124, L3 = 0.126, ALPHA = Math.atan2(0.128, 0.024);
// Analytic IK for X,Y,Z + tool pitch (pitch = q2+q3+q4, positive = tool pointing down, same as the RPY pitch shown).
function ikCandidates(x, y, z, pitch) {
  const dx = x - BASE_X, u = Math.hypot(dx, y), q1 = Math.atan2(y, dx);
  const wr = u - L3 * Math.cos(pitch), wz = z + L3 * Math.sin(pitch) - BASE_Z;
  const c = (wr * wr + wz * wz - L1 * L1 - L2 * L2) / (2 * L1 * L2);
  if (Math.abs(c) > 1) return null;
  return [-1, 1].map(sg => {
    const d = sg * Math.acos(c), tA = Math.atan2(wz, wr) - Math.atan2(L2 * Math.sin(d), L1 + L2 * Math.cos(d)), tB = tA + d, q2 = ALPHA - tA, q3 = -tB - q2;
    return { elbow: sg < 0 ? 'up' : 'down', q: [q1, q2, q3, pitch - q2 - q3] };
  });
}
function solveIK(x, y, z, opts = {}) {
  if (![x, y, z].every(Number.isFinite)) throw new Error('Tọa độ đích không hợp lệ.');
  if (z < 0.065) throw new Error('Tọa độ Z quá thấp, có nguy cơ va chạm mặt bàn.');
  if (Math.hypot(x - BASE_X, y) < 0.03) throw new Error('Đích gần trục đế (điểm kỳ dị vai).');
  const pitch = opts.pitch || 0, want = opts.elbow || 'auto', ref = opts.ref || state.joints.map(v => v * RAD);
  const cands = ikCandidates(x, y, z, pitch);
  if (!cands) throw new Error('Vị trí nằm ngoài vùng làm việc của robot.');
  const ok = cands.filter(c => c.q.every((v, i) => v >= LIMITS[i][0] - 0.005 && v <= LIMITS[i][1] + 0.005));
  if (!ok.length) throw new Error('Nghiệm vượt giới hạn khớp.');
  const pool = want === 'auto' ? ok : ok.filter(c => c.elbow === want);
  if (!pool.length) throw new Error(`Không có nghiệm elbow ${want.toUpperCase()} trong giới hạn khớp.`);
  const wrap = a => Math.atan2(Math.sin(a), Math.cos(a)), dist = c => c.q.reduce((s, v, i) => s + Math.abs(i === 0 ? wrap(v - ref[i]) : v - ref[i]), 0);
  pool.sort((p, q) => dist(p) - dist(q));
  checkArmClearance(pool[0].q); solveIK.elbow = pool[0].elbow; return pool[0].q;
}
function setRobotOpacity(value) {
  state.opacity = value;
  const root = state.officialRobot || state.customRoot;
  if (!root) return;
  root.traverse(o => {
    if (!o.isMesh || !o.material) return;
    for (const m of (Array.isArray(o.material) ? o.material : [o.material])) {
      m.transparent = value < 1; m.opacity = value; m.depthWrite = value >= 1;
    }
  });
}
function stopAutomationForManual() {
  TEACH?.onManual();
  state.auto.tween = null; state.traj = null; $('manualConveyor').textContent = 'START CONVEYOR';
  if (state.auto.running) {
    state.auto.running = false; state.auto.paused = false; state.auto.tween = null; state.auto.wait = 0; state.auto.after = null;
    state.conveyorOn = false; $('conveyorState').textContent = 'STOPPED'; $('robotState').textContent = 'MANUAL'; $('stateDot').className = 'status-dot';
    log('Automatic sequence interrupted by manual control.');
  }
}
function moveJoints(target, duration, onDone) {
  const from = state.joints.map(v => v * RAD);
  let T = Math.max(0.15, duration / state.speed);
  if (S5) { const r = S5.limitDuration(from, target, duration, state.speed); T = r.T; if (r.clamped) log('Speed limited to joint velocity/acceleration limits.'); }
  state.auto.tween = { from, to: target.slice(), duration: T, elapsed: 0, onDone };
}
function tweenUpdate(dt) {
  const tw = state.auto.tween;
  if (!tw || state.auto.paused) return;
  tw.elapsed += dt;
  const t = THREE.MathUtils.clamp(tw.elapsed / tw.duration, 0, 1);
  const s = t * t * t * (10 - 15 * t + 6 * t * t); // minimum-jerk profile
  for (let i = 0; i < 4; i++) setJoint(i, THREE.MathUtils.lerp(tw.from[i], tw.to[i], s) * DEG);
  if (t >= 1) { state.auto.tween = null; const done = tw.onDone; done?.(); }
}
function waitThen(seconds, callback) { state.auto.wait = seconds; state.auto.after = callback; }
function setPhase(phase) {
  state.auto.phase = phase; $('robotState').textContent = phase;
  $('stateDot').className = 'status-dot ' + (state.auto.paused ? 'paused' : state.auto.running ? 'running' : 'green-dot');
}
function targetEEForProduct(product, z = (product.userData?.pickWorld || product.position).z) {
  const worldPos = product.userData?.pickWorld || product.position;
  const dx = worldPos.x - BASE_X, dy = worldPos.y;
  const n = Math.hypot(dx, dy) || 1;
  return new THREE.Vector3(worldPos.x + 0.021 * dx / n, worldPos.y + 0.021 * dy / n, z);
}
function attachProduct(product) {
  if (!product || !state.toolLink) return;
  product.userData.pickWorld = product.position.clone();
  state.toolLink.attach(product);
  product.position.set(0.105, 0, 0);
  product.rotation.set(0, 0, 0);
  product.userData.onBelt = false;
}
function releaseProduct(product, slot) {
  if (!product) return;
  cell.attach(product); product.position.copy(slot); product.rotation.set(0, 0, 0);
  product.userData.packed = true;
  state.workcell.tray.attach(product);
}
function boxSlot(index) {
  const cols = 3, rows = Math.ceil(state.capacity / cols);
  const col = index % cols, row = Math.floor(index / cols);
  const x = (col - (Math.min(cols, state.capacity) - 1) / 2) * 0.039;
  const y = (row - (rows - 1) / 2) * 0.039;
  return new THREE.Vector3(BOX_CENTER.x + x, BOX_CENTER.y + y, BOX_CENTER.z + 0.018);
}
function updateStats() {
  $('packedCount').textContent = state.packed;
  $('remainingCount').textContent = Math.max(0, state.target - state.packed);
  $('boxFill').textContent = `${state.boxFill} / ${state.capacity}`;
  $('boxProgress').style.width = (state.boxFill / state.capacity * 100) + '%';
  $('boxesDone').textContent = state.boxesCompleted;
  $('targetCount').value = String(state.target); $('boxCapacity').value = String(state.capacity);
}
function resetOutputBoxes() {
  for (const b of state.exiting) cell.remove(b);
  state.exiting = []; state.entering = null;
  if (state.workcell.tray) state.workcell.station.remove(state.workcell.tray);
  const tray = state.workcell.trayTemplate.clone(true); tray.position.copy(BOX_CENTER); state.workcell.station.add(tray); state.workcell.tray = tray;
}
function replaceFullBox() {
  // Finished box leaves on the output conveyor; an empty box slides in from the feeder.
  const old = state.workcell.tray; cell.attach(old); state.exiting.push(old);
  const fresh = state.workcell.trayTemplate.clone(true); fresh.position.set(BOX_CENTER.x, 0.35, BOX_CENTER.z);
  state.workcell.station.add(fresh); state.workcell.tray = fresh; state.entering = fresh;
  log(`Box ${state.boxNo} full: output conveyor carrying it away. Empty box ${state.boxNo + 1} entering.`, 'log-ok'); S5?.event('BOX', `Box ${state.boxNo} completed`);
}
function beginPick() {
  if (!state.auto.running || state.auto.paused || !state.activeProduct) return;
  const p = state.activeProduct;
  const pick = targetEEForProduct(p);
  setPhase('MOVING TO PICK');
  commandPose(pick.x, pick.y, pick.z, 1.15, () => {
    if (!state.auto.running || state.auto.paused) return;
    setPhase('GRIPPING'); setGripper(false); attachProduct(p);
    waitThen(0.25, beginLift);
  });
}
function beginLift() {
  if (!state.auto.running || state.auto.paused || !state.activeProduct) return;
  const p = state.activeProduct; const pick = targetEEForProduct(p, PICK_EE.z + 0.065);
  setPhase('LIFTING');
  commandPose(pick.x, pick.y, pick.z, 0.65, beginTransfer);
}
function beginTransfer() {
  if (!state.auto.running || state.auto.paused) return;
  const slot = boxSlot(state.boxFill);
  const placeEE = targetEEForProduct({ position: new THREE.Vector3(slot.x, slot.y, slot.z) }, slot.z + 0.06);
  setPhase('MOVING TO BOX');
  commandPose(placeEE.x, placeEE.y, placeEE.z, 1.2, () => {
    if (!state.auto.running || state.auto.paused) return;
    setPhase('PLACING');
    const lower = targetEEForProduct({ position: new THREE.Vector3(slot.x, slot.y, slot.z) }, slot.z + 0.008);
    commandPose(lower.x, lower.y, lower.z, 0.55, () => {
      if (!state.auto.running || state.auto.paused) return;
      setGripper(true);
      const p = state.activeProduct; releaseProduct(p, slot);
      state.packed++; state.boxFill++; state.activeProduct = null;
      const elapsed = (performance.now() - state.auto.cycleStart) / 1000;
      updateStats(); log(`Product ${state.packed} placed in box ${state.boxNo}.`, 'log-ok'); S5?.event('PLACED', `Product ${state.packed} → box ${state.boxNo}`);
      setPhase('RETURNING');
      commandPose(PICK_EE.x, PICK_EE.y, PICK_EE.z + 0.065, 0.9, () => {
        if (!state.auto.running || state.auto.paused) return;
        if (S5) { const ct = S5.cycleEnd(); $('cycleTime').textContent = ct.toFixed(1) + 's'; S5.event('CYCLE', `Cycle ${state.packed} · ${ct.toFixed(1)} s`); }
        if (state.auto.stepMode) {
          state.auto.paused = true; state.conveyorOn = false; $('conveyorState').textContent = 'STOPPED';
          $('robotState').textContent = 'STEP COMPLETE'; $('stateDot').className = 'status-dot paused';
          log('One product cycle completed. Press STEP to process the next product.');
        } else {
          state.auto.cycleStart = performance.now(); nextCycle();
        }
      });
    });
  });
}
function nextCycle() {
  if (!state.auto.running || state.auto.paused) return;
  if (state.packed >= state.target) { finishAutomation(); return; }
  if (state.boxFill >= state.capacity) {
    replaceFullBox(); state.boxFill = 0; state.boxNo++; state.boxesCompleted++; updateStats();
    setPhase('BOX EXIT'); state.conveyorOn = false; waitThen(1.7, nextCycle); return;
  }
  S5?.cycleBegin(); state.conveyorOn = true; setConv('RUNNING'); setPhase('FEEDING PRODUCT');
  state.auto.waitingPick = true; tryPick();
}
function finishAutomation() {
  if (state.boxFill > 0) { replaceFullBox(); state.boxesCompleted++; state.boxFill = 0; updateStats(); }
  state.auto.running = false; state.auto.paused = false; state.auto.tween = null; state.auto.wait = 0; state.auto.after = null;
  state.conveyorOn = false; $('conveyorState').textContent = 'STOPPED'; setPhase('ORDER COMPLETE');
  $('stateDot').className = 'status-dot green-dot';
  log(`Order complete: ${state.packed} products packed in ${state.boxesCompleted} completed box(es).`, 'log-ok'); S5?.event('ORDER', `${state.packed} products, ${state.boxesCompleted} box(es)`);
}
function prepareOrder(stepMode = false) {
  TEACH?.abort('Pick & Pack started');
  $('manualConveyor').textContent = 'START CONVEYOR';
  state.target = Number($('targetCount').value); state.capacity = Number($('boxCapacity').value);
  state.packed = 0; state.boxFill = 0; state.boxNo = 1; state.boxesCompleted = 0;
  removeProducts(); resetOutputBoxes(); updateStats();
  state.auto.running = true; state.auto.paused = false; state.auto.stepMode = stepMode;
  state.auto.waitingPick = false; state.auto.wait = 0; state.auto.after = null; state.auto.cycleStart = performance.now(); state.auto.orderStart = performance.now();
  S5?.event('START', `Order ${state.target} items, ${state.capacity}/box${stepMode ? ' (step)' : ''}`);
  setPhase('HOMING'); log(`Pick & Pack ${stepMode ? 'step mode' : 'automatic mode'} started. Target ${state.target}, ${state.capacity} items per box.`, 'log-ok');
  moveJoints([0, 0, 0, 0], 0.8, nextCycle);
}
function startAutomation() {
  if (state.auto.running && !state.auto.paused) return;
  if (state.auto.running && state.auto.paused) {
    if (state.auto.stepMode && $('robotState').textContent === 'STEP COMPLETE') { state.auto.paused = false; state.auto.cycleStart = performance.now(); nextCycle(); }
    else { state.auto.paused = false; $('robotState').textContent = state.auto.phase; $('stateDot').className = 'status-dot running'; state.conveyorOn = true; $('conveyorState').textContent = 'RUNNING'; log('Automatic sequence resumed.'); }
    return;
  }
  prepareOrder(false);
}
function stepAutomation() {
  if (!state.auto.running) { prepareOrder(true); return; }
  if (state.auto.stepMode && state.auto.paused && $('robotState').textContent === 'STEP COMPLETE') {
    state.auto.paused = false; state.auto.cycleStart = performance.now(); $('stateDot').className = 'status-dot running'; nextCycle();
  } else if (state.auto.running && state.auto.paused) {
    state.auto.paused = false; $('stateDot').className = 'status-dot running'; if (state.auto.after && state.auto.wait <= 0) { const cb = state.auto.after; state.auto.after = null; cb(); }
  }
}
function pauseAutomation() {
  if (!state.auto.running) return;
  if (state.auto.stepMode && state.auto.paused && $('robotState').textContent === 'STEP COMPLETE') { log('Step is complete; press STEP CYCLE or START to continue.'); return; }
  state.auto.paused = !state.auto.paused;
  if (state.auto.paused) { state.conveyorOn = false; $('conveyorState').textContent = 'PAUSED'; $('robotState').textContent = 'PAUSED'; $('stateDot').className = 'status-dot paused'; log('Automatic sequence paused.'); }
  else { state.conveyorOn = true; $('conveyorState').textContent = 'RUNNING'; $('robotState').textContent = state.auto.phase; $('stateDot').className = 'status-dot running'; log('Automatic sequence resumed.'); }
}
function stopAutomation() {
  TEACH?.abort('automation stop');
  state.traj = null;
  if (state.auto.running) S5?.event('STOP', `Stopped at ${state.packed}/${state.target}`);
  state.auto.running = false; state.auto.paused = false; state.auto.tween = null; state.auto.wait = 0; state.auto.after = null;
  state.conveyorOn = false; $('manualConveyor').textContent = 'START CONVEYOR'; $('conveyorState').textContent = 'STOPPED'; $('robotState').textContent = 'STOPPED'; $('stateDot').className = 'status-dot';
  log('Automatic sequence stopped. Current robot pose retained.');
}
function resetWorkcell() {
  stopAutomation(); state.fault = null; removeProducts(); resetOutputBoxes();
  state.packed = 0; state.boxFill = 0; state.boxNo = 1; state.boxesCompleted = 0;
  setGripper(true, false); state.joints.forEach((_, i) => setJoint(i, 0));
  $('cycleTime').textContent = '0.0s'; updateStats(); $('robotState').textContent = 'IDLE'; $('stateDot').className = 'status-dot green-dot'; $('safetyStatus').textContent = 'CLEAR'; $('safetyStatus').style.color = 'var(--green)';
  log('Workcell reset to initial state.', 'log-ok');
}
function toggleManualConveyor() {
  if (state.auto.running) { log('Stop automatic mode before manual conveyor control.'); return; }
  state.conveyorOn = !state.conveyorOn;
  $('conveyorState').textContent = state.conveyorOn ? 'RUNNING · MANUAL' : 'STOPPED';
  $('manualConveyor').textContent = state.conveyorOn ? 'STOP CONVEYOR' : 'START CONVEYOR';
  log(`Manual conveyor ${state.conveyorOn ? 'started' : 'stopped'}.`);
}

// Official ROBOTIS URDF and STL assets. The status is only marked OFFICIAL after
// the five arm-link meshes and both gripper meshes have loaded (the EE marker alone is not enough).
async function tryOfficialModel() {
  if (!new URLSearchParams(location.search).has('official')) {
    // Keep the custom industrial-style robot. Add ?official=1 to the URL to load the ROBOTIS STL meshes instead.
    state.modelStatus = 'PREVIEW'; $('modelState').textContent = 'INDUSTRIAL STYLE · 4 DOF';
    $('systemStatus').textContent = 'WORKCELL READY · CUSTOM ROBOT MODEL';
    log('Custom industrial-style robot active (URDF joint dimensions). Add ?official=1 to the URL to load the ROBOTIS meshes.');
    return;
  }
  state.modelStatus = 'LOADING';
  $('modelState').textContent = 'CHECKING ROBOTIS URDF';
  log('Đang thử tải URDF/Mesh chính hãng; preview và workcell vẫn hoạt động trong lúc chờ.');
  const packageBase = 'https://raw.githubusercontent.com/ROBOTIS-GIT/open_manipulator/main/open_manipulator_description/';
  const urdfUrl = packageBase + 'urdf/open_manipulator_x/open_manipulator_x.urdf';
  try {
    // Load URDFLoader lazily. A CDN/import-map failure must not abort the
    // entire application before the local articulated preview/workcell starts.
    const urdfModule = await import('urdf-loader');
    const URDFLoader = urdfModule.default || urdfModule.URDFLoader;
    if (!URDFLoader) throw new Error('Không tìm thấy URDFLoader export trong module.');
    const loader = new URDFLoader();
    loader.packages = { open_manipulator_description: packageBase };
    if (loader.manager) loader.manager.onError = url => log('Asset load failed: ' + url);
    loader.load(urdfUrl, robot => {
      // URDFLoader returns the articulated tree before asynchronous STL requests necessarily finish.
      // Poll the visual tree instead of mistaking the tiny end-effector marker for the complete robot.
      let checks = 0;
      const waitForMeshes = () => {
        robot.updateMatrixWorld(true);
        const visualMeshes = [];
        robot.traverse(o => {
          if (o.isMesh && o.geometry?.attributes?.position?.count > 80) visualMeshes.push(o);
        });
        if (visualMeshes.length >= 7) { activateOfficial(robot, visualMeshes.length); return; }
        if (++checks < 48) { setTimeout(waitForMeshes, 250); return; }
        showPreviewNotice(`URDF đã tải nhưng chỉ nhận được ${visualMeshes.length} mesh STL hợp lệ sau khi chờ tải tài nguyên. Đang giữ preview; không báo nhầm là model chính hãng.`);
      };
      waitForMeshes();
    }, xhr => {
      if (xhr.total > 0) $('modelState').textContent = 'URDF ' + Math.round(xhr.loaded / xhr.total * 100) + '%';
    }, err => {
      console.warn('ROBOTIS URDF load failed:', err);
      showPreviewNotice('Không tải được URDF/Mesh từ ROBOTIS. Kiểm tra Internet hoặc truy cập GitHub; mô phỏng vẫn chạy bằng preview đúng bố trí khớp.');
    });
    setTimeout(() => {
      if (!state.officialRobot && state.modelStatus === 'LOADING') showPreviewNotice('Tải mô hình chính hãng quá thời gian chờ. Mô phỏng đang dùng preview; kiểm tra kết nối GitHub/CDN.');
    }, 18000);
  } catch (err) {
    console.error(err); showPreviewNotice('Không khởi tạo được URDF loader: ' + err.message);
  }
}
function activateOfficial(robot, meshCount) {
  if (state.officialRobot) return;
  const required = [...JOINTS, 'gripper_left_joint', 'gripper_right_joint'];
  const missing = required.filter(n => !robot.joints[n]);
  if (missing.length) { showPreviewNotice('URDF thiếu joint: ' + missing.join(', ') + '. Giữ mô hình preview.'); return; }
  const toolLink = robot.links.link5;
  const ee = robot.links.end_effector_link;
  if (!toolLink || !ee) { showPreviewNotice('URDF thiếu link5 hoặc end_effector_link. Giữ mô hình preview.'); return; }
  const carriedProduct = state.activeProduct && state.activeProduct.parent === state.toolLink ? state.activeProduct : null;
  if (carriedProduct) cell.attach(carriedProduct);
  robot.name = 'ROBOTIS OpenManipulator-X official URDF';
  robot.traverse(o => {
    if (o.isMesh) {
      o.castShadow = true; o.receiveShadow = true;
      if (o.material) {
        const mats = Array.isArray(o.material) ? o.material : [o.material];
        for (const m of mats) { if ('roughness' in m) m.roughness = 0.38; if ('metalness' in m) m.metalness = 0.28; }
      }
    }
  });
  cell.add(robot);
  state.joints.forEach((v, i) => robot.joints[JOINTS[i]].setJointValue(v * RAD));
  if (state.customRoot) cell.remove(state.customRoot);
  state.officialRobot = robot; state.robot = robot; state.jointObjects = JOINTS.map(n => robot.joints[n]);
  state.toolLink = toolLink; state.ee = ee; state.previewFingers = [];
  if (carriedProduct) { toolLink.attach(carriedProduct); carriedProduct.position.set(0.105, 0, 0); }
  buildFrames();
  state.modelStatus = 'OFFICIAL URDF + STL';
  setGripper(state.gripperOpen, false); setRobotOpacity(state.opacity);
  $('modelState').textContent = 'OFFICIAL URDF + STL'; $('modelState').style.color = 'var(--green)';
  $('systemStatus').textContent = 'OFFICIAL ROBOTIS MODEL LOADED'; $('onlinePill').textContent = 'OFFICIAL'; $('onlinePill').className = 'pill green';
  $('modelNotice').classList.add('hidden');
  log(`ROBOTIS official OpenMANIPULATOR-X loaded: ${meshCount} STL mesh objects.`, 'log-ok');
  updateTelemetry();
}
function showPreviewNotice(message) {
  // Technical detail goes to the log/console; the on-screen note is neutral and auto-hides.
  console.warn('Official ROBOTIS model unavailable:', message);
  state.modelStatus = 'PREVIEW'; $('modelState').textContent = 'PREVIEW · URDF DIMENSIONS'; $('modelState').style.color = 'var(--cyan)';
  $('systemStatus').textContent = 'WORKCELL READY · PREVIEW MODEL';
  $('modelNotice').textContent = 'Đang dùng mô hình dựng theo đúng kích thước và khớp URDF của OpenMANIPULATOR-X (không có mesh STL chính hãng). Động học, IK và mô phỏng không bị ảnh hưởng.';
  $('modelNotice').classList.remove('hidden'); clearTimeout(showPreviewNotice.t);
  showPreviewNotice.t = setTimeout(() => $('modelNotice').classList.add('hidden'), 8000);
  log('Official mesh not loaded (ROBOTIS now publishes xacro, not a plain .urdf). Using URDF-dimension preview.');
}
function currentPose() { // mm, mm, mm, tool pitch deg (= q2+q3+q4)
  const p = wp(state.ee).multiplyScalar(1000);
  return [p.x, p.y, p.z, state.joints[1] + state.joints[2] + state.joints[3]];
}
function fillLinear() { const p = currentPose(); ['x', 'y', 'z', 'p'].forEach((k, i) => $('linC' + k).value = p[i].toFixed(1)); }
function runLinear() {
  try {
    stopAutomationForManual(); fillLinear();
    const g = id => Number($(id).value), p0 = ['x', 'y', 'z', 'p'].map(k => g('linC' + k)), p1 = ['x', 'y', 'z', 'p'].map(k => g('linN' + k));
    if (!S5) throw new Error('Stage 5 module chưa sẵn sàng.');
    const ik = (x, y, z, pd, ref) => solveIK(x / 1000, y / 1000, z / 1000, { pitch: pd * RAD, ref: ref || state.joints.map(v => v * RAD), elbow: 'auto' });
    const plan = S5.plan(ik, p0, p1, g('linV'), g('linA'));
    state.traj = { q: plan.q, dt: plan.dt, el: 0 }; $('robotState').textContent = 'LINEAR MOVE';
    state.pathLine.geometry.setFromPoints([new THREE.Vector3(p0[0], p0[1], p0[2]).multiplyScalar(0.001), new THREE.Vector3(p1[0], p1[1], p1[2]).multiplyScalar(0.001)]); state.pathLine.visible = true;
    S5.showTrajectory(plan); log(`Linear move planned: ${plan.L.toFixed(0)} mm, ${plan.T.toFixed(2)} s, peak ${plan.vp.toFixed(0)} mm/s.`, 'log-ok');
  } catch (err) { state.traj = null; $('robotState').textContent = 'PLAN ERROR'; log('Linear planning failed: ' + err.message, 'log-error'); }
}
// ---------- Teach & Playback helpers (product handling + example program) ----------
function teachGrab() {
  if (state.activeProduct) { log('Gripper already holds a product.'); return false; }
  const ee = wp(state.ee);
  let best = null, bd = 0.045;
  for (const p of state.products) {
    if (p.userData.packed || p.parent !== cell) continue;
    const d = p.position.distanceTo(ee); if (d < bd) { bd = d; best = p; }
  }
  if (!best) { log('Gripper closed: no product within reach of the jaws.'); return false; }
  state.queue = state.queue.filter(p => p !== best);
  attachProduct(best); state.activeProduct = best; log('Product gripped.', 'log-ok'); return true;
}
function teachDrop() {
  const p = state.activeProduct; if (!p) return false;
  const w = wp(p); state.activeProduct = null;
  const inBox = Math.abs(w.x - BOX_CENTER.x) < 0.08 && Math.abs(w.y - BOX_CENTER.y) < 0.08 && w.z < BOX_CENTER.z + 0.12;
  if (inBox && state.boxFill < state.capacity) {
    const tmp = new THREE.Vector3(); let bi = -1, bd = 1e9;
    for (let i = 0; i < state.capacity; i++) {
      const sl = boxSlot(i);
      if (state.products.some(q => q !== p && q.userData.packed && wp(q, tmp).distanceTo(sl) < 0.02)) continue;
      const d = Math.hypot(sl.x - w.x, sl.y - w.y); if (d < bd) { bd = d; bi = i; }
    }
    if (bi >= 0) {
      releaseProduct(p, boxSlot(bi)); state.packed++; state.boxFill++; updateStats();
      log(`Product placed in box ${state.boxNo} (slot ${bi + 1}).`, 'log-ok'); S5?.event('PLACED', `Product ${state.packed} → box ${state.boxNo} (taught)`);
      if (state.boxFill >= state.capacity) { replaceFullBox(); state.boxFill = 0; state.boxNo++; state.boxesCompleted++; updateStats(); }
      return true;
    }
  }
  cell.attach(p); p.rotation.set(0, 0, 0);
  const onBelt = Math.abs(w.y - state.workcell.beltY) < 0.06 && w.x > -0.26 && w.x < 0.28;
  p.position.set(w.x, w.y, onBelt ? 0.081 : 0.002); p.userData.onBelt = false;
  log(onBelt ? 'Product released on the infeed conveyor.' : 'Product released outside the box.'); return true;
}
function teachSpawn() {
  const x = SENSOR_X, y = state.workcell.beltY;
  if (state.products.some(p => !p.userData.packed && p.parent === cell && Math.hypot(p.position.x - x, p.position.y - y) < 0.03)) { log('A product is already at the pick point.'); return false; }
  makeProduct(x, y, 0.081, state.spawned++); log('Product placed at the pick point.', 'log-ok'); return true;
}
function teachExample() {
  const pk = targetEEForProduct({ position: new THREE.Vector3(SENSOR_X, state.workcell.beltY, 0.081) });
  const slot = boxSlot(0), pl = targetEEForProduct({ position: slot.clone() }, slot.z + 0.06), pd = targetEEForProduct({ position: slot.clone() }, slot.z + 0.008);
  const defs = [['PICK_UP', pk.x, pk.y, PICK_EE.z + 0.065], ['PICK', pk.x, pk.y, pk.z], ['BOX_UP', pl.x, pl.y, pl.z], ['BOX_DN', pd.x, pd.y, pd.z]];
  let ref = [0, 0, 0, 0]; const points = [];
  for (const [name, x, y, z] of defs) {
    const q = solveIK(x, y, z, { pitch: 0, ref }); ref = q;
    points.push({ name, q: q.map(v => v * DEG), x: x * 1000, y: y * 1000, z: z * 1000, p: 0 });
  }
  const J = a => ({ cmd: 'MOVEJ', arg: a });
  return { points, steps: [{ cmd: 'GRIP', arg: 'open' }, { cmd: 'SPAWN' }, J('PICK_UP'), J('PICK'), { cmd: 'GRIP', arg: 'close' }, J('PICK_UP'), J('BOX_UP'), J('BOX_DN'), { cmd: 'GRIP', arg: 'open' }, J('BOX_UP'), { cmd: 'HOME' }] };
}
function bindUI() {
  ui.left.querySelectorAll('.tab').forEach(b => b.addEventListener('click', () => {
    ui.left.querySelectorAll('.tab').forEach(x => x.classList.toggle('active', x === b));
    $('jointTab').classList.toggle('hidden', b.dataset.tab !== 'joints'); $('cartesianTab').classList.toggle('hidden', b.dataset.tab !== 'cartesian'); $('linearTab').classList.toggle('hidden', b.dataset.tab !== 'linear'); $('teachTab').classList.toggle('hidden', b.dataset.tab !== 'teach'); if (b.dataset.tab === 'linear') fillLinear();
    $('controlMode').textContent = b.dataset.tab.toUpperCase();
  }));
  $('homeBtn').addEventListener('click', () => { stopAutomationForManual(); moveJoints([0, 0, 0, 0], 0.8, () => log('Home pose reached.', 'log-ok')); });
  $('zeroBtn').addEventListener('click', () => { stopAutomationForManual(); state.joints.forEach((_, i) => setJoint(i, 0)); });
  $('gripOpen').addEventListener('click', () => { stopAutomationForManual(); setGripper(true); });
  $('gripClose').addEventListener('click', () => { stopAutomationForManual(); setGripper(false); });
  $('opacity').addEventListener('input', e => { $('opacityValue').textContent = e.target.value + '%'; setRobotOpacity(Number(e.target.value) / 100); });
  $('speed').addEventListener('input', e => { state.speed = Number(e.target.value) / 10; $('speedValue').textContent = state.speed.toFixed(1) + '×'; });
  $('showAxes').addEventListener('change', e => axes.visible = e.target.checked);
  $('showFactory').addEventListener('change', e => setFactoryVisible(e.target.checked));
  $('showGrid').addEventListener('change', e => grid.visible = e.target.checked);
  $('showTrail').addEventListener('change', e => trailLine.visible = e.target.checked);
  $('showFrames').addEventListener('change', e => state.frameObjs.forEach(f => f.visible = e.target.checked));
  $('showLabels').addEventListener('change', e => labels.visible = e.target.checked);
  $('clearLog').addEventListener('click', () => $('logConsole').replaceChildren());
  $('gotoBtn').addEventListener('click', () => {
    try {
      stopAutomationForManual();
      const x = Number($('targetX').value) / 1000, y = Number($('targetY').value) / 1000, z = Number($('targetZ').value) / 1000;
      $('robotState').textContent = 'CARTESIAN MOVE';
      if (commandPose(x, y, z, 1.2, () => { $('robotState').textContent = 'MANUAL'; log(`Cartesian target reached: ${$('targetX').value}, ${$('targetY').value}, ${$('targetZ').value} mm.`, 'log-ok'); }, { pitch: Number($('targetPitch').value) * RAD, elbow: $('targetElbow').value })) log('Target accepted: IK, collision and limit checks passed.', 'log-ok');
    } catch (err) { $('robotState').textContent = 'IK ERROR'; $('stateDot').className = 'status-dot error'; log(err.message, 'log-error'); }
  });
  $('startAuto').addEventListener('click', startAutomation);
  $('stepAuto').addEventListener('click', stepAutomation);
  $('pauseAuto').addEventListener('click', pauseAutomation);
  $('stopAuto').addEventListener('click', stopAutomation);
  $('resetCell').addEventListener('click', resetWorkcell);
  $('recoverBtn').addEventListener('click', recoverFault);
  $('linFill').addEventListener('click', fillLinear); $('linBtn').addEventListener('click', runLinear);
  $('manualConveyor').addEventListener('click', toggleManualConveyor);
  $('targetCount').addEventListener('change', e => { if (!state.auto.running) { state.target = Number(e.target.value); updateStats(); } });
  $('boxCapacity').addEventListener('change', e => { if (!state.auto.running) { state.capacity = Number(e.target.value); updateStats(); } });
}

function frame(dt) {
  let moved = false, moved2 = false;
  if (state.auto.running && !state.auto.paused) {
    if (state.auto.wait > 0) {
      state.auto.wait -= dt;
      if (state.auto.wait <= 0) { state.auto.wait = 0; const cb = state.auto.after; state.auto.after = null; cb?.(); }
    }
    if (state.conveyorOn) {
      const v = dt * BELT_SPEED * state.speed;
      if (state.spawned < state.target && state.queue.length < 1) spawnProduct(); // one product at a time, no flooding
      state.queue.forEach((p, i) => {
        const maxX = i === 0 ? SENSOR_X : state.queue[i - 1].position.x - 0.07, nx = Math.min(p.position.x + v, maxX);
        if (nx > p.position.x + 1e-6) { p.position.x = nx; moved = true; }
        if (i === 0 && !p.userData.atSensor && p.position.x >= SENSOR_X - 1e-4) { p.userData.atSensor = true; p.position.x = SENSOR_X; state.workcell.sensor.material = M.orange; log('Photoelectric sensor detected a product.', 'log-ok'); }
      });
      setConv(state.queue[0]?.userData.atSensor ? 'SENSOR DETECTED' : 'RUNNING');
      tryPick();
    }
  }
  for (let i = state.exiting.length - 1; i >= 0; i--) { const b = state.exiting[i]; b.position.x += dt * 0.3; moved2 = true; if (b.position.x > 0.64) { cell.remove(b); state.exiting.splice(i, 1); log('Packed box shipped.', 'log-ok'); } }
  if (state.entering) { const e = state.entering; e.position.y = Math.max(BOX_CENTER.y, e.position.y - dt * 0.2); if (e.position.y <= BOX_CENTER.y) state.entering = null; }
  if (moved2) state.workcell.outSlats?.forEach(o => { o.position.x += dt * 0.3; if (o.position.x > 0.64) o.position.x = 0.345; });
  if (state.gPos !== state.gTarget) { const d = state.gTarget - state.gPos, st = dt * 0.1 * Math.max(state.speed, 0.5); state.gPos = Math.abs(d) <= st ? state.gTarget : state.gPos + Math.sign(d) * st; applyGripper(state.gPos); }
  if (state.conveyorOn && (!state.auto.running || moved)) {
    state.workcell.beltSegments?.forEach(o => { o.position.x += dt * BELT_SPEED * state.speed; if (o.position.x > 0.27) o.position.x = -0.235; });
    state.workcell.rollers?.forEach(o => { o.rotation.y += dt * 5 * state.speed; });
  }
  tweenUpdate(dt);
  if (state.traj) {
    const tr = state.traj; tr.el += dt * state.speed; const f = Math.min(tr.el / tr.dt, tr.q.length - 1), i0 = Math.floor(f), i1 = Math.min(i0 + 1, tr.q.length - 1), a = f - i0;
    for (let j = 0; j < 4; j++) setJoint(j, THREE.MathUtils.lerp(tr.q[i0][j], tr.q[i1][j], a) * DEG);
    if (f >= tr.q.length - 1) { state.traj = null; if (tr.onDone) tr.onDone(); else { $('robotState').textContent = 'MANUAL'; log('Linear motion complete.', 'log-ok'); } }
  }
  TEACH?.update(dt);
  try { S5?.update(dt); } catch (err) { if (!frame.s5err++) { console.error(err); log('Stage 5 monitor error: ' + err.message, 'log-error'); } }
  if (state.ee) {
    const p = fkEnd();
    if (state.trail.length === 0 || p.distanceTo(state.trail[state.trail.length - 1]) > 0.002) state.trail.push(p.clone());
    if (state.trail.length > 180) state.trail.shift();
    trailGeometry.setFromPoints(state.trail); updateTelemetry();
  }
}
frame.s5err = 0; let frameErrors = 0;
function tick(dt) {
  try { frame(dt); } catch (err) {
    if (frameErrors++ < 5) { console.error(err); log('Runtime error: ' + err.message, 'log-error'); }
    if (state.auto.running) faultStop('Runtime error: ' + err.message);
  }
}
function setSelected(on) {
  isActive = on; selRing.visible = on; refreshTag();
  ui.left.querySelector('#robotTag').textContent = cfg.name; ui.left.querySelector('#robotTag').style.color = cfg.color;
  if (on) { telT = 0; updateTelemetry(); TEACH?.refresh(); }
}
function status() {
  const text = $('robotState').textContent;
  const moving = !!(state.auto.tween || state.traj);
  const cls = state.fault || $('safetyStatus').textContent === 'FAULT' ? 'bad'
    : state.auto.running ? (state.auto.paused ? 'warn' : 'run')
    : text.startsWith('PROGRAM PAUSED') ? 'warn' : text.startsWith('PROGRAM ·') || moving ? 'run' : '';
  return { text, cls };
}

// ---- initial state ----
const api = { id: cfg.id, name: cfg.name, color: cfg.color, ox: cfg.ox, cell, ui, state, log, tick, setSelected, status, isActive: () => isActive, get S5() { return S5; }, get TEACH() { return TEACH; } };
buildRobotPreview(); buildWorkcell(); buildFrames(); buildJointControls(); bindUI();
$('modelState').textContent = 'CHECKING ROBOTIS URDF'; $('robotState').textContent = 'IDLE';
$('manualConveyor').textContent = 'START CONVEYOR'; updateStats();
log(`${cfg.name}: robot preview and packaging workcell initialized.`, 'log-ok');
log('Safety limits and URDF-based inverse kinematics ready.');
try { S5 = initStage5({ THREE, scene, cell, renderer, state, LIMITS, BASE_X, BASE_Z, $, log, solveIK, fault: faultStop, dockHost: ui.dock, isActive: () => isActive, idSuffix: cfg.id, histKey: 'omx_hist_' + cfg.id, eePos: () => wp(state.ee), frameMatrices: () => state.frameObjs.map(f => { f.updateWorldMatrix(true, false); const e = f.matrixWorld.elements.slice(); e[12] -= cell.position.x; e[13] -= cell.position.y; e[14] -= cell.position.z; return e; }) }); log('Stage 5 analysis, collision and monitoring modules ready.', 'log-ok'); }
catch (err) { console.error(err); log('Stage 5 init failed: ' + err.message, 'log-error'); }
try { TEACH = initTeach({ state, $, log, solveIK, moveJoints, setGripper, stopAutomationForManual, DEG, RAD, LIMITS, currentPose, S5: () => S5, grab: teachGrab, drop: teachDrop, spawn: teachSpawn, example: teachExample, isActive: () => isActive, keySuffix: '_' + cfg.id }); log('Teach & Playback ready (TEACH tab).'); }
catch (err) { console.error(err); log('Teach module init failed: ' + err.message, 'log-error'); }
tryOfficialModel();
return api;
}

// ---------------------------------------------------------------- shared UI: selection, views
const leftHost = $g('leftHost'), rightHost = $g('rightHost'), bottomHost = $g('bottomHost'), dockSlot = $g('dockSlot');
const switchEl = $g('robotSwitch');

function setFactoryVisible(on) {
  factory.setVisible(on); scene.background.set(on ? BG_FACTORY : BG_DARK); scene.fog.color.set(on ? BG_FACTORY : BG_DARK);
  scene.fog.near = on ? 5 : 2.8; scene.fog.far = on ? 14 : 7; hemi.color.set(on ? 0xeaf3ff : 0xd9efff); hemi.groundColor.set(on ? 0x6f7a84 : 0x263647);
  robots.forEach(r => { const c = r.ui.left.querySelector('#showFactory'); if (c) c.checked = on; });
}
function setView(view) {
  const base = view === 'all' || !selected ? OVERVIEW_TARGET : new THREE.Vector3(selected.ox + 0.10, 0.02, 0.13);
  const d = view === 'all' ? 2.35 : 1.12, target = base.clone();
  controls.target.copy(target);
  if (view === 'front') camera.position.set(target.x, target.y - d, target.z + 0.12);
  else if (view === 'side') camera.position.set(target.x + d, target.y, target.z + 0.12);
  else if (view === 'top') camera.position.set(target.x, target.y, target.z + d * 1.25);
  else if (view === 'all') camera.position.set(target.x + 0.9, target.y - 1.9, target.z + 1.1);
  else camera.position.set(target.x + 0.78, target.y - 1.02, target.z + 0.70);
  camera.up.set(0, 0, 1); camera.lookAt(target); controls.update();
  document.querySelectorAll('.view-chip').forEach(b => b.classList.toggle('active', b.dataset.view === view));
  setView.current = view;
}
setView.current = 'all';

function selectRobot(r, quiet) {
  if (!r || selected === r) return;
  selected = r;
  leftHost.replaceChildren(r.ui.left); rightHost.replaceChildren(r.ui.right); bottomHost.replaceChildren(r.ui.bottom); dockSlot.replaceChildren(r.ui.dock);
  robots.forEach(x => x.setSelected(x === r));
  buildSwitch();
  const vr = $g('viewRobot'); if (vr) { vr.textContent = r.name; vr.style.color = r.color; }
  if (!quiet) r.log(`${r.name} selected: all panels now control this robot.`, 'log-ok');
}
function buildSwitch() {
  switchEl.replaceChildren();
  robots.forEach(r => {
    const b = document.createElement('button'); b.className = 'rchip' + (r === selected ? ' active' : ''); b.dataset.robot = r.id; b.style.setProperty('--rc', r.color);
    b.innerHTML = '<i class="rdot"></i><b>' + r.name + '</b><small class="rstate">IDLE</small>';
    b.addEventListener('click', () => selectRobot(r));
    switchEl.append(b);
  });
}
function refreshSwitch() {
  switchEl.querySelectorAll('.rchip').forEach(b => {
    const r = robots.find(x => x.id === b.dataset.robot); if (!r) return;
    const s = r.status(), st = b.querySelector('.rstate'), txt = s.text.length > 22 ? s.text.slice(0, 21) + '…' : s.text;
    if (st.textContent !== txt) st.textContent = txt;
    const cls = 'rchip' + (r === selected ? ' active' : '') + (s.cls ? ' ' + s.cls : ''); if (b.className !== cls) b.className = cls;
  });
}

// Click a robot (or any part of its cell) in the 3D view to select it. Dragging still orbits the camera.
const raycaster = new THREE.Raycaster(), ndc = new THREE.Vector2();
let down = null;
renderer.domElement.addEventListener('pointerdown', e => { down = { x: e.clientX, y: e.clientY, t: performance.now() }; });
renderer.domElement.addEventListener('pointerup', e => {
  if (!down) return; const moved = Math.hypot(e.clientX - down.x, e.clientY - down.y), dtm = performance.now() - down.t; down = null;
  if (moved > 5 || dtm > 600) return;
  const rect = renderer.domElement.getBoundingClientRect();
  ndc.set(((e.clientX - rect.left) / rect.width) * 2 - 1, -((e.clientY - rect.top) / rect.height) * 2 + 1);
  raycaster.setFromCamera(ndc, camera);
  const visible = o => { for (let p = o; p; p = p.parent) if (!p.visible) return false; return true; };
  const hits = raycaster.intersectObjects(robots.map(r => r.cell), true).filter(h => h.object.isMesh && visible(h.object));
  if (!hits.length) return;
  for (let p = hits[0].object; p; p = p.parent) { const r = robots.find(x => x.cell === p); if (r) { selectRobot(r); return; } }
});
renderer.domElement.addEventListener('pointerleave', () => { down = null; });

function resize() {
  const w = container.clientWidth, h = container.clientHeight; if (!w || !h) return;
  camera.aspect = w / h; camera.updateProjectionMatrix(); renderer.setSize(w, h, false);
}
new ResizeObserver(resize).observe(container); resize();
$g('resetView').addEventListener('click', () => setView('all'));
$g('fullscreen').addEventListener('click', () => { if (!document.fullscreenElement) document.documentElement.requestFullscreen?.(); else document.exitFullscreen?.(); });
document.querySelectorAll('.view-chip').forEach(b => b.addEventListener('click', () => setView(b.dataset.view)));

const clock = new THREE.Clock();
let swT = 0;
function animate() {
  requestAnimationFrame(animate);
  const dt = Math.min(clock.getDelta(), 0.04);
  controls.update();
  for (const r of robots) r.tick(dt);
  swT += dt; if (swT > 0.25) { swT = 0; refreshSwitch(); }
  renderer.render(scene, camera);
}

// ---------------------------------------------------------------- start
const onFault = (r, msg) => { if (selected && selected !== r) selected.log(`[${r.name}] ${msg}`, 'log-error'); };
for (const d of ROBOT_DEFS) robots.push(createRobot({ ...d, onFault }));
selectRobot(robots[0], true);
setView('all');
$g('loadingOverlay').classList.add('hidden');
$g('systemStatus').textContent = '2 ROBOTS READY · CLICK A ROBOT TO SELECT';
robots[0].log('Two identical robots are ready. Click a robot in the 3D view (or use the ROBOT A / ROBOT B tabs) to select it; every panel then shows and controls that robot.', 'log-ok');
animate();
