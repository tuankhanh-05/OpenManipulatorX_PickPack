import * as THREE from 'three';

// Procedural factory environment for the Pick & Pack cell (no external assets).
// Z is up, robot A's base is at the origin; the platform defaults to 2.5 x 2.0 m around (0.18, 0.06) (opts.px / opts.pw widen it for two cells).
// Walls/ceiling are single-sided (visible from inside only) so orbiting never gets blocked.
export function buildFactory(scene, renderer, opts = {}) {
  const g = new THREE.Group(); g.name = 'Factory environment'; scene.add(g);
  const aniso = renderer?.capabilities?.getMaxAnisotropy?.() || 1;
  const X0 = -3.4, X1 = 3.6, Y0 = -3.4, Y1 = 3.4, H = 3.4, FZ = -0.016;
  const W = X1 - X0, D = Y1 - Y0, CX = (X0 + X1) / 2, CY = (Y0 + Y1) / 2;

  const canvasTex = (w, h, draw, rx = 1, ry = 1, srgb = true) => {
    const c = document.createElement('canvas'); c.width = w; c.height = h;
    draw(c.getContext('2d'), w, h);
    const t = new THREE.CanvasTexture(c);
    t.wrapS = t.wrapT = THREE.RepeatWrapping; t.repeat.set(rx, ry); t.anisotropy = aniso;
    if (srgb) t.colorSpace = THREE.SRGBColorSpace;
    return t;
  };
  const std = (color, rough = 0.7, metal = 0.1, extra = {}) => new THREE.MeshStandardMaterial({ color, roughness: rough, metalness: metal, ...extra });
  const add = (geo, mat, pos, parent = g, shadow = false) => {
    const m = new THREE.Mesh(geo, mat); m.position.set(...pos); m.castShadow = shadow; m.receiveShadow = true; parent.add(m); return m;
  };
  const box = (s, mat, pos, parent, shadow) => add(new THREE.BoxGeometry(...s), mat, pos, parent, shadow);
  const rand = (() => { let s = 7; return () => (s = (s * 16807) % 2147483647) / 2147483647; })();

  // ---------- Floor: polished concrete with expansion joints ----------
  const floorTex = canvasTex(512, 512, (c, w, h) => {
    c.fillStyle = '#8b949c'; c.fillRect(0, 0, w, h);
    for (let i = 0; i < 9000; i++) { const v = 120 + rand() * 50 | 0; c.fillStyle = `rgba(${v},${v + 4},${v + 8},.16)`; c.fillRect(rand() * w, rand() * h, 2, 2); }
    const grd = c.createRadialGradient(w / 2, h / 2, 40, w / 2, h / 2, w * .75);
    grd.addColorStop(0, 'rgba(255,255,255,.10)'); grd.addColorStop(1, 'rgba(0,0,0,.10)');
    c.fillStyle = grd; c.fillRect(0, 0, w, h);
    c.strokeStyle = 'rgba(40,48,56,.55)'; c.lineWidth = 3; c.strokeRect(0, 0, w, h);
  }, W / 2, D / 2);
  add(new THREE.PlaneGeometry(W, D), std('#ffffff', 0.55, 0.12, { map: floorTex }), [CX, CY, FZ]).receiveShadow = true;

  // ---------- Hazard stripes + safety markings ----------
  const hazard = (rx, ry) => canvasTex(128, 128, (c, w, h) => {
    c.fillStyle = '#17191c'; c.fillRect(0, 0, w, h); c.fillStyle = '#f2c230';
    for (let i = -2; i < 6; i++) { c.beginPath(); c.moveTo(i * 32, h); c.lineTo(i * 32 + 32, h); c.lineTo(i * 32 + 96, 0); c.lineTo(i * 32 + 64, 0); c.fill(); }
  }, rx, ry);
  const PX = opts.px ?? 0.18, PY = 0.06, PW = opts.pw ?? 2.5, PD = 2.0, e = 0.05;
  const edge = (w, d, x, y) => box([w, d, 0.004], std('#ffffff', 0.6, 0.1, { map: hazard(Math.max(w, d) / 0.1, 1) }), [x, y, -0.0105]);
  edge(PW, e, PX, PY - PD / 2 + e / 2); edge(PW, e, PX, PY + PD / 2 - e / 2);
  const edgeV = (x) => { const m = edge(e, PD - 2 * e, x, PY); m.material.map.repeat.set(1, (PD - 2 * e) / 0.1); };
  edgeV(PX - PW / 2 + e / 2); edgeV(PX + PW / 2 - e / 2);
  box([PW + 0.12, PD + 0.12, 0.003], std('#5a6670', 0.5, 0.4), [PX, PY, FZ + 0.0015]);           // platform plinth
  const yellow = std('#f2c230', 0.5, 0.1), green = std('#2fa86b', 0.6, 0.05, { emissive: '#0b3a22', emissiveIntensity: 0.3 });
  for (const [w, d, x, y] of [[PW + 0.8, 0.06, PX, PY - 1.35], [PW + 0.8, 0.06, PX, PY + 1.35], [0.06, 2.76, PX - (PW + 0.8) / 2, PY], [0.06, 2.76, PX + (PW + 0.8) / 2, PY]])
    box([w, d, 0.002], yellow, [x, y, FZ + 0.002]);
  box([5.6, 0.14, 0.002], green, [0.6, -2.3, FZ + 0.002]);                                      // pedestrian walkway
  for (let i = 0; i < 12; i++) box([0.1, 0.34, 0.002], green, [-2.1 + i * 0.52, -2.3, FZ + 0.0025]).rotation.z = 0.5;

  // ---------- Walls ----------
  const wallTex = (len) => canvasTex(256, 1024, (c, w, h) => {
    const band = h * (1.1 / H);
    const grd = c.createLinearGradient(0, 0, 0, h); grd.addColorStop(0, '#d9dfe4'); grd.addColorStop(1, '#eef1f4');
    c.fillStyle = grd; c.fillRect(0, 0, w, h - band);
    for (let x = 0; x < w; x += 32) { c.fillStyle = 'rgba(0,0,0,.05)'; c.fillRect(x, 0, 3, h); c.fillStyle = 'rgba(255,255,255,.35)'; c.fillRect(x + 3, 0, 2, h); }
    c.fillStyle = '#35566f'; c.fillRect(0, h - band, w, band);
    for (let x = 0; x < w; x += 32) { c.fillStyle = 'rgba(0,0,0,.18)'; c.fillRect(x, h - band, 3, band); }
    c.fillStyle = '#f2c230'; c.fillRect(0, h - band - 8, w, 8);
    c.fillStyle = 'rgba(0,0,0,.25)'; c.fillRect(0, h - 10, w, 10);
  }, len, 1);
  const wallMat = (len) => std('#ffffff', 0.85, 0.02, { map: wallTex(len) });
  const wall = (len, hgt, pos, rot, mat) => { const m = add(new THREE.PlaneGeometry(len, hgt), mat, pos); m.rotation.set(...rot); m.castShadow = false; return m; };
  wall(W, H, [CX, Y1, H / 2], [Math.PI / 2, Math.PI, 0], wallMat(W));          // back (+y), faces -y
  wall(W, H, [CX, Y0, H / 2], [Math.PI / 2, 0, 0], wallMat(W));                // front (-y), faces +y
  wall(D, H, [X0, CY, H / 2], [Math.PI / 2, 0, Math.PI / 2], wallMat(D));      // left (-x), faces +x
  wall(D, H, [X1, CY, H / 2], [Math.PI / 2, 0, -Math.PI / 2], wallMat(D));     // right (+x), faces -x

  // ---------- Ceiling, trusses, ducts ----------
  const ceil = add(new THREE.PlaneGeometry(W, D), std('#4a5159', 0.9, 0.2), [CX, CY, H]); ceil.rotation.x = Math.PI;
  const steel = std('#56636f', 0.5, 0.55);
  for (let y = -3; y <= 3.01; y += 1.5) box([W, 0.1, 0.22], steel, [CX, y, H - 0.11]);
  for (let x = -3; x <= 3.5; x += 2) box([0.08, D, 0.14], steel, [x, CY, H - 0.29]);
  const duct = add(new THREE.CylinderGeometry(0.22, 0.22, W, 24), std('#b7c0c8', 0.35, 0.7), [CX, -2.2, H - 0.55]); duct.rotation.z = Math.PI / 2;
  for (let x = -3; x <= 3.5; x += 1.5) { const r = add(new THREE.TorusGeometry(0.225, 0.015, 8, 24), std('#7d8892', 0.4, 0.6), [x, -2.2, H - 0.55]); r.rotation.y = Math.PI / 2; }

  // ---------- Windows (emissive daylight) ----------
  const winTex = canvasTex(512, 256, (c, w, h) => {
    const sky = c.createLinearGradient(0, 0, 0, h); sky.addColorStop(0, '#9fd2f5'); sky.addColorStop(1, '#eaf6ff');
    c.fillStyle = sky; c.fillRect(0, 0, w, h);
    c.fillStyle = '#243038'; for (let x = 0; x <= w; x += w / 4) c.fillRect(x - 4, 0, 8, h);
    c.fillRect(0, h / 2 - 3, w, 6); c.fillRect(0, 0, w, 8); c.fillRect(0, h - 8, w, 8);
  }, 1, 1);
  const winMat = new THREE.MeshBasicMaterial({ map: winTex, fog: false });
  const win = (len, pos, rot) => { const m = add(new THREE.PlaneGeometry(len, 0.95), winMat, pos); m.rotation.set(...rot); m.receiveShadow = false; };
  for (const x of [-2.1, 0.2, 2.5]) win(1.9, [x, Y1 - 0.01, 2.35], [Math.PI / 2, Math.PI, 0]);
  for (const y of [-1.8, 0.3, 2.3]) win(1.9, [X0 + 0.01, y, 2.35], [Math.PI / 2, 0, Math.PI / 2]);

  // ---------- Hanging LED lights ----------
  const lampBody = std('#2b3138', 0.5, 0.5), lampGlow = new THREE.MeshBasicMaterial({ color: '#fffbe8', fog: false });
  for (const x of [-2, 0.2, 2.4]) for (const y of [-2.2, -0.4, 1.4, 2.8]) {
    box([1.0, 0.2, 0.06], lampBody, [x, y, H - 0.75]);
    box([0.92, 0.14, 0.008], lampGlow, [x, y, H - 0.785]);
    for (const dx of [-0.4, 0.4]) box([0.012, 0.012, 0.5], steel, [x + dx, y, H - 0.5]);
  }

  // ---------- Columns with hazard guards ----------
  const colMat = std('#5d6d7b', 0.5, 0.5);
  for (const [x, y] of [[-3.25, -2], [-3.25, 0.2], [-3.25, 2.4], [3.45, -2], [3.45, 0.2], [3.45, 2.4], [-1.2, 3.25], [1.5, 3.25], [-1.2, -3.25], [1.5, -3.25]]) {
    box([0.3, 0.3, H], colMat, [x, y, H / 2]);
    box([0.34, 0.34, 0.6], std('#ffffff', 0.6, 0.1, { map: hazard(3, 3) }), [x, y, 0.3]);
  }

  // ---------- Storage racks along the back wall ----------
  const rackBlue = std('#2a5fc0', 0.45, 0.4), rackOrange = std('#e87a2e', 0.45, 0.4), carton = std('#b98a52', 0.85, 0.02), carton2 = std('#c9a064', 0.85, 0.02);
  const rack = (x0, n) => {
    const len = n * 1.2;
    for (let i = 0; i <= n; i++) for (const dy of [-0.3, 0.3]) box([0.06, 0.06, 2.6], rackBlue, [x0 + i * 1.2, Y1 - 0.5 + dy, 1.3]);
    for (const z of [0.5, 1.2, 1.9]) {
      for (const dy of [-0.3, 0.3]) box([len, 0.06, 0.1], rackOrange, [x0 + len / 2, Y1 - 0.5 + dy, z]);
      box([len, 0.6, 0.02], std('#9aa4ad', 0.5, 0.5), [x0 + len / 2, Y1 - 0.5, z + 0.05]);
      for (let i = 0; i < n * 2; i++) if (rand() > 0.2) {
        const bh = 0.22 + rand() * 0.2, bw = 0.4 + rand() * 0.12;
        box([bw, 0.44, bh], rand() > 0.5 ? carton : carton2, [x0 + 0.35 + i * 0.58, Y1 - 0.5, z + 0.06 + bh / 2]);
      }
    }
  };
  rack(-2.6, 3); rack(1.2, 2);

  // ---------- Pallets with cartons ----------
  const wood = std('#a9814e', 0.9, 0.0);
  const pallet = (x, y, rows, cols, layers) => {
    box([1.0, 0.9, 0.025], wood, [x, y, 0.14]);
    for (const dx of [-0.42, 0, 0.42]) box([0.1, 0.9, 0.1], wood, [x + dx, y, 0.075]);
    for (let l = 0; l < layers; l++) for (let r = 0; r < rows; r++) for (let c = 0; c < cols; c++)
      box([0.95 / cols - 0.01, 0.85 / rows - 0.01, 0.3], (l + r + c) % 2 ? carton : carton2, [x - 0.475 + (c + 0.5) * 0.95 / cols, y - 0.425 + (r + 0.5) * 0.85 / rows, 0.165 + 0.15 + l * 0.3]);
    box([1.0, 0.9, 0.003], std('#dfe6ea', 0.4, 0.0, { transparent: true, opacity: 0.16 }), [x, y, 0.16 + layers * 0.3]);
  };
  pallet(-2.4, 0.15, 2, 2, 4); pallet(2.5, -2.5, 2, 2, 3); pallet(-2.4, -1.6, 2, 3, 2);

  // ---------- Safety fence (two sides of the cell) ----------
  const meshTex = canvasTex(64, 64, (c, w, h) => { c.clearRect(0, 0, w, h); c.strokeStyle = 'rgba(70,80,90,.95)'; c.lineWidth = 3; c.beginPath(); c.moveTo(0, 0); c.lineTo(w, 0); c.moveTo(0, 0); c.lineTo(0, h); c.stroke(); }, 1, 1);
  const fenceMat = new THREE.MeshBasicMaterial({ map: meshTex, transparent: true, side: THREE.DoubleSide, depthWrite: false, alphaTest: 0.2 });
  const fence = (x1, y1, x2, y2) => {
    const len = Math.hypot(x2 - x1, y2 - y1), n = Math.round(len / 0.62), fh = 1.1;
    const tex = meshTex.clone(); tex.needsUpdate = true; tex.repeat.set(len / 0.05, fh / 0.05);
    const m = new THREE.Mesh(new THREE.PlaneGeometry(len, fh), fenceMat.clone()); m.material.map = tex;
    m.position.set((x1 + x2) / 2, (y1 + y2) / 2, fh / 2 + 0.02); m.rotation.set(Math.PI / 2, 0, Math.atan2(y2 - y1, x2 - x1)); g.add(m);
    for (let i = 0; i <= n; i++) {
      const t = i / n, px = x1 + (x2 - x1) * t, py = y1 + (y2 - y1) * t;
      box([0.045, 0.045, fh + 0.04], yellow, [px, py, (fh + 0.04) / 2], g, true);
    }
    box([len, 0.03, 0.03], yellow, [(x1 + x2) / 2, (y1 + y2) / 2, fh + 0.04]).rotation.z = Math.atan2(y2 - y1, x2 - x1);
  };
  const FX0 = opts.fenceX0 ?? PX - 1.2, FX1 = opts.fenceX1 ?? PX + 1.2;
  fence(FX0, PY + 0.97, FX1, PY + 0.97);
  fence(FX0, PY + 0.97, FX0, PY - 0.9);

  // ---------- Control cabinet + stack light ----------
  const cab = new THREE.Group(); cab.position.set(-0.78, 0.62, 0); g.add(cab);
  box([0.5, 0.32, 1.15], std('#d3d9de', 0.45, 0.35), [0, 0, 0.58], cab, true);
  box([0.44, 0.012, 1.05], std('#b9c1c8', 0.5, 0.3), [0, -0.166, 0.58], cab);
  box([0.2, 0.012, 0.14], new THREE.MeshBasicMaterial({ color: '#2fd7a5' }), [0.08, -0.175, 0.86], cab);
  for (let i = 0; i < 3; i++) box([0.03, 0.012, 0.03], new THREE.MeshBasicMaterial({ color: ['#ff5d5d', '#ffc247', '#4be08a'][i] }), [-0.12, -0.175, 0.9 - i * 0.05], cab);
  const stack = [['#e33b3b', 0.15], ['#f2a51d', 0.115], ['#2fcf7a', 0.08]];
  const post = new THREE.Mesh(new THREE.CylinderGeometry(0.012, 0.012, 0.14, 12), std('#2b3138', 0.5, 0.5)); post.rotation.x = Math.PI / 2; post.position.set(0.1, 0, 1.22); cab.add(post);
  for (const [col, z] of stack) {
    const m = new THREE.Mesh(new THREE.CylinderGeometry(0.03, 0.03, 0.045, 20), new THREE.MeshBasicMaterial({ color: col })); m.rotation.x = Math.PI / 2; m.position.set(0.1, 0, 1.15 + z); cab.add(m);
  }

  // ---------- Wall signs ----------
  const sign = (text, sub, w, h, bg, fg, pos, rot) => {
    const t = canvasTex(512, Math.round(512 * h / w), (c, cw, ch) => {
      c.fillStyle = bg; c.fillRect(0, 0, cw, ch); c.strokeStyle = fg; c.lineWidth = 8; c.strokeRect(10, 10, cw - 20, ch - 20);
      c.fillStyle = fg; c.textAlign = 'center'; c.textBaseline = 'middle'; c.font = `800 ${ch * 0.34}px Manrope, Arial`; c.fillText(text, cw / 2, ch * 0.42);
      c.font = `600 ${ch * 0.17}px Manrope, Arial`; c.fillText(sub, cw / 2, ch * 0.74);
    });
    const m = add(new THREE.PlaneGeometry(w, h), new THREE.MeshBasicMaterial({ map: t }), pos); m.rotation.set(...rot); m.receiveShadow = false;
  };
  sign('PICK & PACK CELL', 'OPENMANIPULATOR-X · AUTOMATED LINE 01', 1.6, 0.42, '#12324a', '#f2f7fb', [opts.signX ?? 0.4, Y1 - 0.012, 2.95], [Math.PI / 2, Math.PI, 0]);
  sign('SAFETY FIRST', 'KEEP OUT WHEN ROBOT IS RUNNING', 1.1, 0.34, '#1f8a55', '#ffffff', [-1.6, Y1 - 0.012, 1.65], [Math.PI / 2, Math.PI, 0]);
  sign('ZONE A', 'ROBOTICS WORKCELL', 0.9, 0.3, '#f2c230', '#17191c', [X0 + 0.012, -0.7, 1.7], [Math.PI / 2, 0, Math.PI / 2]);

  return {
    group: g,
    setVisible(on) { g.visible = on; }
  };
}
