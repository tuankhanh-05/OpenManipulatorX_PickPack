// Stage 5: motion analysis, workspace, Jacobian/singularity, monitoring, analytics, collision/limits.
const DEG = 180 / Math.PI;
export const TOL = 0.002; // collision model tolerance (m)
export const VEL_LIMIT = 2.2, ACC_LIMIT = 10; // rad/s, rad/s^2 (soft limits)
const rot = (a, x, z) => [Math.cos(a) * x + Math.sin(a) * z, -Math.sin(a) * x + Math.cos(a) * z];
// Planar chain from URDF offsets: returns joint positions (u radial from joint-1 axis, z)
export function chain(q, BASE_Z = 0.0595) {
  const a = rot(q[1], 0.024, 0.128), b = rot(q[1] + q[2], 0.124, 0), c = rot(q[1] + q[2] + q[3], 0.126, 0);
  const p2 = [0, BASE_Z], p3 = [a[0], BASE_Z + a[1]], p4 = [p3[0] + b[0], p3[1] + b[1]], pe = [p4[0] + c[0], p4[1] + c[1]];
  return { p2, p3, p4, pe };
}
function eigSym(A) { // Jacobi eigenvalues of small symmetric matrix
  const n = A.length, M = A.map(r => r.slice());
  for (let s = 0; s < 40; s++) {
    let p = 0, q = 1, mx = 0;
    for (let i = 0; i < n; i++) for (let j = i + 1; j < n; j++) if (Math.abs(M[i][j]) > mx) { mx = Math.abs(M[i][j]); p = i; q = j; }
    if (mx < 1e-14) break;
    const th = 0.5 * Math.atan2(2 * M[p][q], M[q][q] - M[p][p]), c = Math.cos(th), sn = Math.sin(th);
    for (let k = 0; k < n; k++) { const kp = M[k][p], kq = M[k][q]; M[k][p] = c * kp - sn * kq; M[k][q] = sn * kp + c * kq; }
    for (let k = 0; k < n; k++) { const pk = M[p][k], qk = M[q][k]; M[p][k] = c * pk - sn * qk; M[q][k] = sn * pk + c * qk; }
  }
  return M.map((r, i) => Math.max(0, r[i])).sort((x, y) => y - x);
}
export function jacobian(q, BASE_Z) { // geometric Jacobian 6x4 (rows: vx vy vz wx wy wz), base frame
  const { p2, p3, p4, pe } = chain(q, BASE_Z), c1 = Math.cos(q[0]), s1 = Math.sin(q[0]), u = pe[0];
  const J = [[-s1 * u, 0, 0, 0], [c1 * u, 0, 0, 0], [0, 0, 0, 0], [0, -s1, -s1, -s1], [0, c1, c1, c1], [1, 0, 0, 0]];
  [p2, p3, p4].forEach((p, k) => { const du = pe[1] - p[1], dz = -(pe[0] - p[0]); J[0][k + 1] = c1 * du; J[1][k + 1] = s1 * du; J[2][k + 1] = dz; });
  const Jv = J.slice(0, 3), JJt = Jv.map(r => Jv.map(r2 => r.reduce((s, v, k) => s + v * r2[k], 0)));
  const sv = eigSym(JJt).map(Math.sqrt);
  const JP = [[J[0][1] * c1 + J[1][1] * s1, J[0][2] * c1 + J[1][2] * s1, J[0][3] * c1 + J[1][3] * s1], [J[2][1], J[2][2], J[2][3]]];
  const pp = [[0, 0], [0, 0]]; for (let i = 0; i < 2; i++) for (let j = 0; j < 2; j++) pp[i][j] = JP[i].reduce((s, v, k) => s + v * JP[j][k], 0);
  const planar = Math.sqrt(Math.max(0, eigSym(pp)[1]));
  return { J, sv, w: sv[0] * sv[1] * sv[2], planar, u, cond: sv[2] > 1e-9 ? sv[0] / sv[2] : Infinity };
}
export function singularity(j) {
  if (j.u < 0.03) return { level: 2, text: 'SHOULDER SINGULARITY · end effector near base axis' };
  if (j.planar < 0.02) return { level: 2, text: 'ELBOW/WRIST SINGULARITY · arm stretched or folded' };
  if (j.u < 0.06 || j.planar < 0.045) return { level: 1, text: 'NEAR SINGULARITY · reduced mobility' };
  return { level: 0, text: 'NO SINGULARITY' };
}
export const L1 = Math.hypot(0.024, 0.128), L2 = 0.124, L3 = 0.126, ALPHA = Math.atan2(0.128, 0.024);
function solveN(M, b) { const n = b.length, m = M.map((r, i) => [...r, b[i]]); let det = 1;
  for (let c = 0; c < n; c++) { let p = c; for (let r = c + 1; r < n; r++) if (Math.abs(m[r][c]) > Math.abs(m[p][c])) p = r;
    if (Math.abs(m[p][c]) < 1e-12) return { det: 0, x: null }; if (p !== c) { [m[c], m[p]] = [m[p], m[c]]; det = -det; }
    det *= m[c][c]; for (let r = c + 1; r < n; r++) { const f = m[r][c] / m[c][c]; for (let k = c; k <= n; k++) m[r][k] -= f * m[c][k]; } }
  const x = Array(n).fill(0); for (let i = n - 1; i >= 0; i--) { x[i] = (m[i][n] - m.slice(i + 1).reduce((s, _, k) => s + m[i][i + 1 + k] * x[i + 1 + k], 0)) / m[i][i]; } return { det, x }; }
// 4x4 task Jacobian: rows x,y,z and tool-pitch rate (= q2'+q3'+q4')
export function jac4(q, BASE_Z) { const J = jacobian(q, BASE_Z).J; return [J[0], J[1], J[2], [0, 1, 1, 1]]; }
export function detJ4(M) { return solveN(M, [0, 0, 0, 0]).det; }
export function invVel(M, v) { return solveN(M, v); }
// Trapezoidal velocity profile along a straight line (units: mm, mm/s, mm/s^2), IK per sample, qdot = J^-1 v
export function planLinear(ik, p0, p1, vmax, amax, BASE_Z, dt = 1 / 30) {
  const d = [0, 1, 2, 3].map(i => p1[i] - p0[i]), Lpos = Math.hypot(d[0], d[1], d[2]), L = Lpos > 1e-6 ? Lpos : Math.abs(d[3]);
  if (!(L > 1e-6)) throw new Error('Điểm đầu và điểm cuối trùng nhau.');
  if (!(vmax > 0 && amax > 0)) throw new Error('vmax và amax phải > 0.');
  let vp = vmax, tc = vmax / amax; if (L < vmax * vmax / amax) { vp = Math.sqrt(L * amax); tc = vp / amax; }
  const T = L / vp + tc, K = Math.ceil(T / dt), out = { t: [], pos: [], vel: [], acc: [], q: [], qdot: [], L, T, vp, dt };
  let ref = null;
  for (let k = 0; k <= K; k++) {
    const t = Math.min(k * dt, T); let s, v, a;
    if (t < tc) { s = 0.5 * amax * t * t; v = amax * t; a = amax; } else if (t < T - tc) { s = 0.5 * amax * tc * tc + vp * (t - tc); v = vp; a = 0; } else { s = L - 0.5 * amax * (T - t) ** 2; v = amax * (T - t); a = -amax; }
    const f = s / L, p = p0.map((x, i) => x + f * d[i]), q = ik(p[0], p[1], p[2], p[3], ref); ref = q;
    const vf = v / L, M = jac4(q, BASE_Z), sol = invVel(M, [vf * d[0] / 1000, vf * d[1] / 1000, vf * d[2] / 1000, vf * d[3] * Math.PI / 180]);
    if (!sol.x || Math.abs(sol.det) < 1e-9) throw new Error('Quỹ đạo đi qua điểm kỳ dị (det J = 0).');
    out.t.push(t); out.pos.push(s); out.vel.push(v); out.acc.push(a); out.q.push(q); out.qdot.push(sol.x);
  }
  return out;
}
// ---- Collision model (AABB obstacles from workcell geometry; tool link may enter pick/pack zones) ----
const OB = [
  ['conveyor frame', 0.015, -0.17, 0.032, 0.55, 0.15, 0.05], ['belt', 0.015, -0.17, 0.057, 0.515, 0.116, 0.02, 1],
  ['sensor post', 0.22, -0.262, 0.095, 0.012, 0.018, 0.19], ['sensor bar', 0.22, -0.215, 0.19, 0.012, 0.1, 0.012],
  ['pack station', 0.22, 0.17, 0.0235, 0.25, 0.23, 0.047], ['packing tray', 0.22, 0.17, 0.056, 0.17, 0.145, 0.008, 1],
  ['output conveyor', 0.495, 0.17, 0.0235, 0.30, 0.16, 0.047], ['box feeder', 0.22, 0.35, 0.0235, 0.2, 0.14, 0.047], ['base column', 0.012, 0, 0.04, 0.074, 0.074, 0.08, 0, 1]
].map(o => ({ name: o[0], c: [o[1], o[2], o[3]], h: [o[4] / 2, o[5] / 2, o[6] / 2], toolOk: !!o[7], skipUpper: !!o[8] }));
function dBox(p, o) { let s = 0; for (let i = 0; i < 3; i++) { const d = Math.max(Math.abs(p[i] - o.c[i]) - o.h[i], 0); s += d * d; } return Math.sqrt(s); }
export function clearance(q, BASE_Z) {
  const { p2, p3, p4, pe } = chain(q, BASE_Z), c = Math.cos(q[0]), s = Math.sin(q[0]);
  const W = p => [0.012 + c * p[0], s * p[0], p[1]];
  const segs = [[W(p2), W(p3), 0.024, 'upper'], [W(p3), W(p4), 0.017, 'fore'], [W(p4), W(pe), 0.015, 'tool']];
  let min = 1e9, who = '';
  for (const [a, b, r, kind] of segs) for (let k = 0; k <= 8; k++) {
    const t = k / 8, p = [0, 1, 2].map(i => a[i] + (b[i] - a[i]) * t);
    let d = p[2] - r; if (d < min) { min = d; who = 'floor'; }
    for (const o of OB) { if ((kind === 'tool' && o.toolOk) || (kind === 'upper' && o.skipUpper)) continue; d = dBox(p, o) - r; if (d < min) { min = d; who = o.name; } }
  }
  return { min, who };
}
// ---- Workspace (sampled in the r–z plane, revolved about joint 1) ----
export function computeWorkspace(L, BASE_Z) {
  const cell = 0.005, N = 180, Z0 = -0.1, nz = 130, mask = new Uint8Array(N * nz);
  for (let a = L[1][0]; a <= L[1][1]; a += 0.04) for (let b = L[2][0]; b <= L[2][1]; b += 0.04) for (let c = L[3][0]; c <= L[3][1]; c += 0.04) {
    const h = chain([0, a, b, c], BASE_Z);
    if (Math.min(h.p3[1], h.p4[1], h.pe[1]) < 0.022) continue;
    const i = Math.round((Math.abs(h.pe[0])) / cell), k = Math.round((h.pe[1] - Z0) / cell);
    if (i < N && k >= 0 && k < nz) mask[k * N + i] = 1;
  }
  const rows = [];
  for (let k = 0; k < nz; k++) { let lo = -1, hi = -1; for (let i = 0; i < N; i++) if (mask[k * N + i]) { if (lo < 0) lo = i; hi = i; } rows.push(lo < 0 ? null : [lo * cell, hi * cell]); }
  const valid = rows.map((r, k) => r ? k : -1).filter(k => k >= 0);
  const zmax = Z0 + valid[valid.length - 1] * cell, zmin = Math.max(0, Z0 + valid[0] * cell);
  return { mask, rows, cell, N, nz, Z0, maxR: Math.max(...rows.filter(Boolean).map(r => r[1])), zmax, zmin };
}
export function inWorkspace(W, u, z) { const i = Math.round(Math.abs(u) / W.cell), k = Math.round((z - W.Z0) / W.cell); for (let di = -1; di <= 1; di++) for (let dk = -1; dk <= 1; dk++) { const ii = i + di, kk = k + dk; if (ii >= 0 && ii < W.N && kk >= 0 && kk < W.nz && W.mask[kk * W.N + ii]) return true; } return false; }

// ---------------------------------- UI / runtime ----------------------------------
export function initStage5(api) {
  const { THREE, scene, renderer, state, LIMITS, BASE_X, BASE_Z, $, log, solveIK, fault } = api;
  const LIM = LIMITS.map(l => [l[0], l[1]]);
  const dock = document.createElement('section'); dock.className = 'dock'; dock.id = 'dock' + (api.idSuffix || '');
  dock.innerHTML = `<div class="dock-tabs">${['MOTION', 'WORKSPACE', 'JACOBIAN', 'MONITOR', 'ANALYTICS', 'TRAJECTORY'].map((t, i) => `<button class="dtab" data-d="${i}">${t}</button>`).join('')}<span class="dock-fill"></span><span id="s5fps" class="mono">— FPS</span><select id="s5q" title="Quality"><option value="auto">AUTO</option><option value="high">HIGH</option><option value="low">LOW</option></select><button class="dtab" id="dockToggle">▾</button></div>
<div class="dock-body">
<div class="dpane" data-p="0"><div class="dbar"><button class="chip active" data-g="pos">POSITION °</button><button class="chip" data-g="vel">VELOCITY °/s</button><button class="chip" data-g="acc">ACCEL °/s²</button><button class="chip" data-g="ee">END EFFECTOR mm</button><button class="chip" id="mFreeze">FREEZE</button><button class="chip" id="mCsv">CSV</button><span id="mInfo" class="mono"></span></div><canvas id="mChart" height="190"></canvas></div>
<div class="dpane" data-p="1"><div class="split"><canvas id="wsCanvas" width="360" height="230"></canvas><div class="kv" id="wsInfo"></div><div class="kv"><label>Test target (mm) <input id="wtx" value="241"><input id="wty" value="-170"><input id="wtz" value="80"></label><button class="chip" id="wtBtn">CHECK REACH</button><button class="chip" id="wsShow">SHOW 3D ZONE</button><div id="wtOut" class="mono"></div></div></div></div>
<div class="dpane" data-p="2"><div class="split"><div class="kv"><b>JACOBIAN Jv / Jω (base frame, m/rad)</b><table id="jacTable"></table></div><div class="kv" id="jacInfo"></div><div class="kv" id="jacVel"></div><div class="kv" id="jacIn"><b>q̇ = J⁻¹ · v (inverse velocity)</b><label>vx<input id="jvx" value="10"> vy<input id="jvy" value="0"> vz<input id="jvz" value="0"> ṗ°/s<input id="jvp" value="0"></label><div id="jacInv" class="mono"></div></div><div class="kv" id="jacMats"></div></div></div>
<div class="dpane" data-p="5"><div class="dbar"><button class="chip active" data-tg="pos">q · POSITION</button><button class="chip" data-tg="vel">v · VELOCITY</button><button class="chip" data-tg="acc">a · ACCEL</button><span id="trInfo" class="mono">Plan a move in LINEAR tab (left panel).</span></div><div class="split"><canvas id="trChart" height="190"></canvas><canvas id="trJoint" height="190"></canvas></div></div>
<div class="dpane" data-p="3"><div class="split"><div class="kv" id="monJoints"></div><div class="kv" id="monCell"></div><div class="kv" id="monPack"></div></div></div>
<div class="dpane" data-p="4"><div class="split"><div class="kv" id="anKpi"></div><canvas id="anChart" width="300" height="170"></canvas><div class="kv"><div class="dbar"><button class="chip" id="anCsv">CSV</button><button class="chip" id="anClear">CLEAR HISTORY</button></div><div id="anHist" class="hist"></div></div></div></div>
</div><div id="singBanner" class="sing-banner hidden"></div>`;
  if (api.dockHost) api.dockHost.appendChild(dock); else document.querySelector('.bottom-bar').before(dock);
  const tabs = dock.querySelectorAll('.dtab[data-d]'), panes = dock.querySelectorAll('.dpane'); let cur = 0, open = false;
  const show = i => { cur = i; tabs.forEach((t, k) => t.classList.toggle('active', open && k === i)); panes.forEach((p, k) => p.style.display = k === i ? 'block' : 'none'); dock.classList.toggle('open', open); $('dockToggle').textContent = open ? '▾' : '▴'; if (i === 1) buildWorkspace(); if (i === 5) drawTraj(); };
  tabs.forEach((t, i) => t.onclick = () => { open = true; show(i); });
  $('dockToggle').onclick = () => { open = !open; $('dockToggle').textContent = open ? '▾' : '▴'; show(cur); };
  show(0); open = false; dock.classList.remove('open'); $('dockToggle').textContent = '▴';

  // history for charts
  const H = { t: [], q: [], v: [], a: [], e: [] }, MAXN = 600; let tAcc = 0, lastS = -1, prevQ = null, prevV = [0, 0, 0, 0], vF = [0, 0, 0, 0], aF = [0, 0, 0, 0], group = 'pos', frozen = false, eeLen = 0, prevE = null, eeSpeed = 0;
  dock.querySelectorAll('[data-g]').forEach(b => b.onclick = () => { group = b.dataset.g; dock.querySelectorAll('[data-g]').forEach(x => x.classList.toggle('active', x === b)); });
  $('mFreeze').onclick = e => { frozen = !frozen; e.target.classList.toggle('active', frozen); };
  const csv = (name, rows) => { try { const a = document.createElement('a'); a.href = URL.createObjectURL(new Blob([rows.join('\n')], { type: 'text/csv' })); a.download = name; a.click(); } catch (e) { log('CSV export failed: ' + e.message, 'log-error'); } };
  $('mCsv').onclick = () => csv('motion.csv', ['t,q1,q2,q3,q4,v1,v2,v3,v4,a1,a2,a3,a4,x,y,z', ...H.t.map((t, i) => [t.toFixed(3), ...H.q[i], ...H.v[i], ...H.a[i], ...H.e[i]].join(','))]);
  const COL = ['#51d5e7', '#ffad62', '#53d69a', '#c79bff'];
  function plot(cv, series, labels, unit, n = MAXN) {
    const w = cv.clientWidth || 600, h = cv.height; if (cv.width !== w) cv.width = w; const g = cv.getContext('2d'); g.clearRect(0, 0, w, h);
    let mn = 1e9, mx = -1e9; series.forEach(s => s.forEach(v => { mn = Math.min(mn, v); mx = Math.max(mx, v); })); if (!(mx > mn)) { mn -= 1; mx += 1; } const pad = (mx - mn) * 0.08; mn -= pad; mx += pad;
    g.strokeStyle = '#243a4f'; g.fillStyle = '#7f94a8'; g.font = '9px DM Mono,monospace'; for (let i = 0; i <= 4; i++) { const y = 6 + (h - 24) * i / 4; g.beginPath(); g.moveTo(44, y); g.lineTo(w - 4, y); g.stroke(); g.fillText((mx - (mx - mn) * i / 4).toFixed(Math.abs(mx) < 5 ? 2 : 0), 2, y + 3); }
    series.forEach((s, k) => { g.strokeStyle = COL[k % 4]; g.lineWidth = 1.5; g.beginPath(); s.forEach((v, i) => { const x = 44 + (w - 48) * i / Math.max(1, n - 1), y = 6 + (h - 24) * (1 - (v - mn) / (mx - mn)); i ? g.lineTo(x, y) : g.moveTo(x, y); }); g.stroke(); g.fillStyle = COL[k % 4]; g.fillText(labels[k], 50 + k * 62, h - 4); });
    g.fillStyle = '#7f94a8'; g.fillText(unit, w - 52, h - 4);
  }
  let TR = null, trSel = 'pos';
  dock.querySelectorAll('[data-tg]').forEach(b => b.onclick = () => { trSel = b.dataset.tg; dock.querySelectorAll('[data-tg]').forEach(x => x.classList.toggle('active', x === b)); drawTraj(); });
  function drawTraj() { if (!TR) return; const data = { pos: TR.pos, vel: TR.vel, acc: TR.acc }[trSel], un = { pos: 'mm', vel: 'mm/s', acc: 'mm/s²' }[trSel];
    plot($('trChart'), [data.map(v => +v.toFixed(3))], [trSel.toUpperCase()], un, data.length);
    plot($('trJoint'), [0, 1, 2, 3].map(j => TR.qdot.map(r => +r[j].toFixed(4))), ['θ̇1', 'θ̇2', 'θ̇3', 'θ̇4'], 'rad/s', TR.t.length);
    $('trInfo').textContent = `L ${TR.L.toFixed(1)} mm · T ${TR.T.toFixed(2)} s · v peak ${TR.vp.toFixed(1)} mm/s · ${TR.t.length} samples`; }
  function plan(ik, p0, p1, vmax, amax) {
    const run = (v, a) => planLinear(ik, p0, p1, v, a, BASE_Z); let r = run(vmax, amax);
    const peak = Math.max(...r.qdot.flat().map(Math.abs));
    if (peak > VEL_LIMIT * 0.9) { const f = VEL_LIMIT * 0.9 / peak; log(`Joint speed ${peak.toFixed(2)} rad/s exceeds limit; trajectory slowed ×${f.toFixed(2)}.`); r = run(vmax * f, amax * f * f); }
    for (const q of r.q) { const c = clearance(q, BASE_Z); if (c.min < -TOL) throw new Error(`Collision check: linear path hits ${c.who}.`); }
    if (r.q.some(q => singularity(jacobian(q, BASE_Z)).level === 2)) log('Warning: linear path passes near a singularity.', 'log-error');
    return r; }
  function showTrajectory(r) { TR = r; open = true; show(5); }
  // workspace
  let WS = null, wsMesh = null, wsOn = false;
  function buildWorkspace() { if (WS) return; WS = computeWorkspace(LIM, BASE_Z); const outer = [], inner = []; WS.rows.forEach((r, k) => { if (!r) return; const z = WS.Z0 + k * WS.cell; if (z < 0) return; outer.push(new THREE.Vector2(r[1], z)); if (r[0] > 0.012) inner.push(new THREE.Vector2(r[0], z)); });
    const m = (c, o) => new THREE.MeshBasicMaterial({ color: c, transparent: true, opacity: o, side: THREE.DoubleSide, depthWrite: false });
    const lathe = new THREE.Group(); lathe.rotation.x = Math.PI / 2; // lathe axis Y -> world Z
    lathe.add(new THREE.Mesh(new THREE.LatheGeometry(outer, 48), m(0x35bfd2, 0.1))); if (inner.length > 1) lathe.add(new THREE.Mesh(new THREE.LatheGeometry(inner, 32), m(0xff6b72, 0.22)));
    const ring = new THREE.Mesh(new THREE.RingGeometry(WS.maxR - 0.002, WS.maxR + 0.002, 96), new THREE.MeshBasicMaterial({ color: 0xff6b72, side: THREE.DoubleSide })); ring.position.z = 0.003;
    const holder = new THREE.Group(); holder.position.set(BASE_X, 0, 0); holder.add(lathe, ring); holder.visible = false; (api.cell || scene).add(holder); wsMesh = holder;
    $('wsInfo').innerHTML = `<b>REACH LIMITS (joint limits + floor clearance)</b><div>Max radial reach: <b>${(WS.maxR * 1000).toFixed(0)} mm</b></div><div>Height range: <b>${(WS.zmin * 1000).toFixed(0)} – ${(WS.zmax * 1000).toFixed(0)} mm</b></div><div>Inner dead zone (red): around base axis</div><div>Software safe zone: r 55–375 mm, Z ≥ 65 mm</div><div class="muted">Outside cyan envelope = unreachable.</div>`; }
  $('wsShow').onclick = e => { buildWorkspace(); wsOn = !wsOn; wsMesh.visible = wsOn; e.target.classList.toggle('active', wsOn); };
  $('wtBtn').onclick = () => { buildWorkspace(); const x = +$('wtx').value / 1000, y = +$('wty').value / 1000, z = +$('wtz').value / 1000, u = Math.hypot(x - BASE_X, y); let ik; try { solveIK(x, y, z); ik = 'IK horizontal tool: OK'; } catch (e) { ik = 'IK: ' + e.message; } $('wtOut').textContent = `${inWorkspace(WS, u, z) ? 'Kinematically reachable' : 'UNREACHABLE'} · ${ik}`; };
  function drawWs() { if (!WS) return; const cv = $('wsCanvas'), g = cv.getContext('2d'), s = 440, ox = 14, oy = cv.height - 14; g.clearRect(0, 0, cv.width, cv.height); g.fillStyle = '#35bfd233'; g.strokeStyle = '#35bfd2';
    WS.rows.forEach((r, k) => { if (!r) return; const z = WS.Z0 + k * WS.cell; if (z < 0) return; g.fillRect(ox + r[0] * s, oy - z * s - 2, (r[1] - r[0]) * s, 2.4); });
    g.strokeStyle = '#2b4258'; g.beginPath(); g.moveTo(ox, oy); g.lineTo(cv.width - 4, oy); g.moveTo(ox, oy); g.lineTo(ox, 6); g.stroke();
    const q = state.joints.map(v => v / DEG), h = chain(q, BASE_Z); g.strokeStyle = '#ffad62'; g.lineWidth = 2; g.beginPath(); [h.p2, h.p3, h.p4, h.pe].forEach((p, i) => { const x = ox + Math.abs(p[0]) * s, y = oy - p[1] * s; i ? g.lineTo(x, y) : g.moveTo(x, y); }); g.stroke(); g.lineWidth = 1;
    g.fillStyle = '#fff'; g.font = '9px DM Mono'; g.fillText('r–z section · orange = arm', 18, 12); }

  // runtime state for analytics
  let hist = []; try { hist = JSON.parse(localStorage.getItem(api.histKey || 'omx_hist') || '[]'); } catch (e) { hist = []; }
  const A = { cycles: [], rejects: 0, faults: 0, orderT: 0, throughput: 0 }; let cycT = 0, lastPhase = '', phaseT = 0, sensorCount = 0, prevSd = false, belt = 0, runT = 0, gripT = 9, lastGrip = state.gripperOpen, grips = 0, singLvl = 0, clr = { min: 1, who: '' }, lastWarn = 0;
  const save = () => { try { localStorage.setItem(api.histKey || 'omx_hist', JSON.stringify(hist.slice(-200))); } catch (e) { } };
  function event(type, msg) { const t = new Date().toLocaleTimeString('vi-VN', { hour12: false }); hist.push({ t, type, msg, d: new Date().toISOString() }); if (type === 'FAULT') A.faults++; if (type === 'START') { A.orderT = 0; A.cycles = []; } save(); }
  $('anCsv').onclick = () => csv('history.csv', ['time,type,message', ...hist.map(h => `${h.d},${h.type},"${h.msg}"`)]);
  $('anClear').onclick = () => { hist = []; A.cycles = []; A.faults = 0; save(); };
  const mm = v => (v * 1000).toFixed(1);
  const statusOf = (i, deg, vel) => { const [lo, hi] = [LIM[i][0] * DEG, LIM[i][1] * DEG], m = Math.min(deg - lo, hi - deg); return Math.abs(vel / DEG) > VEL_LIMIT * 0.98 ? ['VEL LIMIT', 'bad'] : m < 2 ? ['AT LIMIT', 'bad'] : m < 8 ? ['NEAR LIMIT', 'warn'] : ['OK', 'ok']; };
  const steps = ['FEEDING PRODUCT', 'SENSOR DETECTED', 'MOVING TO PICK', 'GRIPPING', 'LIFTING', 'MOVING TO BOX', 'PLACING', 'RETURNING'];
  const slow = { n: 0, t: 0, frames: 0, fpsT: 0, pr: renderer.getPixelRatio() }; let qMode = 'auto';
  $('s5q').onchange = e => { qMode = e.target.value; const hi = Math.min(devicePixelRatio || 1, 2); renderer.setPixelRatio(qMode === 'low' ? 1 : hi); renderer.shadowMap.enabled = qMode !== 'low'; scene.traverse(o => { if (o.material) o.material.needsUpdate = true; }); renderer.setSize(renderer.domElement.clientWidth, renderer.domElement.clientHeight, false); };
  let uiT = 0, prevJ = null;
  function update(dt) {
    tAcc += dt; slow.frames++; slow.fpsT += dt;
    if (slow.fpsT > 1.5) { const fps = slow.frames / slow.fpsT; $('s5fps').textContent = fps.toFixed(0) + ' FPS'; if (qMode === 'auto' && fps < 28 && renderer.getPixelRatio() > 1) { renderer.setPixelRatio(Math.max(1, renderer.getPixelRatio() - 0.5)); renderer.setSize(renderer.domElement.clientWidth, renderer.domElement.clientHeight, false); log('Auto quality: render resolution reduced for performance.'); } slow.frames = 0; slow.fpsT = 0; }
    const run = state.auto.running && !state.auto.paused;
    if (run) { cycT += dt; A.orderT += dt; if (state.auto.phase === lastPhase) phaseT += dt; else { lastPhase = state.auto.phase; phaseT = 0; } const lim = (state.auto.phase === 'FEEDING PRODUCT' ? 12 : 8) / Math.min(1, state.speed) + 3; if (phaseT > lim) { phaseT = 0; fault(`WATCHDOG: phase ${lastPhase} exceeded ${lim.toFixed(0)} s.`); } }
    if (state.conveyorOn) { belt += dt * 0.10 * state.speed; runT += dt; }
    if (state.gripperOpen !== lastGrip) { lastGrip = state.gripperOpen; gripT = 0; if (!lastGrip) grips++; } gripT += dt;
    const sd = $('conveyorState').textContent === 'SENSOR DETECTED'; if (sd && !prevSd) sensorCount++; prevSd = sd;
    // sample motion at ~30 Hz
    if (tAcc - lastS >= 0.033 && !frozen) {
      const q = state.joints.slice(), dts = lastS < 0 ? 0.033 : tAcc - lastS; lastS = tAcc;
      if (prevQ) for (let i = 0; i < 4; i++) { const v = (q[i] - prevQ[i]) / dts; vF[i] += (v - vF[i]) * 0.35; const a = (vF[i] - prevV[i]) / dts; aF[i] += (a - aF[i]) * 0.2; prevV[i] = vF[i]; }
      prevQ = q; const e = new THREE.Vector3(); if (state.ee) { if (api.eePos) e.copy(api.eePos()); else state.ee.getWorldPosition(e); }
      if (prevE) { const d = e.distanceTo(prevE); eeLen += d; eeSpeed += (d / dts - eeSpeed) * 0.3; } prevE = e.clone();
      H.t.push(tAcc); H.q.push(q.map(v => +v.toFixed(2))); H.v.push(vF.map(v => +v.toFixed(2))); H.a.push(aF.map(v => +v.toFixed(1))); H.e.push([mm(e.x), mm(e.y), mm(e.z)]); if (H.t.length > MAXN) for (const k in H) H[k].shift();
    }
    // singularity + collision (every frame, cheap)
    const qr = state.joints.map(v => v / DEG), J = jacobian(qr, BASE_Z), sg = singularity(J); clr = clearance(qr, BASE_Z);
    const ban = $('singBanner'); const msg = sg.level ? sg.text : clr.min < -TOL ? `COLLISION RISK · ${clr.who}` : '';
    ban.textContent = '⚠ ' + msg; ban.classList.toggle('hidden', !msg); ban.className = 'sing-banner' + (msg ? (sg.level === 2 || clr.min < -TOL ? ' bad' : ' warn') : ' hidden');
    if ((sg.level > singLvl || (clr.min < -TOL && tAcc - lastWarn > 4)) && tAcc - lastWarn > 1) { lastWarn = tAcc; log(clr.min < -TOL && !sg.level ? `Collision risk with ${clr.who}.` : sg.text, 'log-error'); if (sg.level === 2) event('WARN', sg.text); } singLvl = sg.level;
    uiT += dt; if (uiT < 0.1) return; uiT = 0;
    if (api.isActive && !api.isActive()) return; // robot not selected: its dock is detached, skip drawing
    // fine-grained UI refresh (10 Hz)
    if (open && cur === 0) { const n = H.t.length, idx = { pos: 'q', vel: 'v', acc: 'a', ee: 'e' }[group], lab = group === 'ee' ? ['X', 'Y', 'Z'] : ['J1', 'J2', 'J3', 'J4'], cnt = lab.length; plot($('mChart'), lab.map((_, k) => H[idx].map(r => r[k])), lab, { pos: 'deg', vel: '°/s', acc: '°/s²', ee: 'mm' }[group]); $('mInfo').textContent = `EE speed ${(eeSpeed * 1000).toFixed(0)} mm/s · path ${(eeLen * 1000).toFixed(0)} mm · ${n} samples`; }
    if (open && cur === 1) { drawWs(); }
    if (open && cur === 2) {
      const f = x => x.toFixed(3); $('jacTable').innerHTML = ['vx', 'vy', 'vz', 'ωx', 'ωy', 'ωz'].map((r, i) => `<tr><th>${r}</th>${J.J[i].map(v => `<td>${f(v)}</td>`).join('')}</tr>`).join('');
      const vv = [0, 1, 2].map(i => J.J[i].reduce((s, v, k) => s + v * vF[k] / DEG, 0)), spd = Math.hypot(...vv);
      $('jacInfo').innerHTML = `<b>SINGULARITY ANALYSIS</b><div class="${['ok', 'warn', 'bad'][sg.level]}">${sg.text}</div><div>σ (m/rad): ${J.sv.map(f).join(' / ')}</div><div>Manipulability w: ${J.w.toExponential(2)}</div><div>Condition no.: ${isFinite(J.cond) ? J.cond.toFixed(1) : '∞'}</div><div>Planar σmin: ${f(J.planar)} · radius u: ${(J.u * 1000).toFixed(0)} mm</div>`;
      { const M4 = jac4(qr, BASE_Z), d4 = detJ4(M4), f2 = L1 * L2 * Math.sin(-qr[2] - ALPHA);
        $('jacInfo').innerHTML += `<div><b>J4 (x,y,z,pitch)</b> det = ${d4.toExponential(2)}</div><div>= −u(${(J.u * 1000).toFixed(0)} mm) · L1L2·sinδ(${(f2 * 1e6).toFixed(0)} mm²)</div><div class="${Math.abs(d4) < 2e-4 ? 'bad' : 'ok'}">${Math.abs(d4) < 2e-4 ? 'det ≈ 0 → SINGULAR' : 'det ≠ 0'}</div>`;
        const iv = ['jvx', 'jvy', 'jvz', 'jvp'].map(id => +$(id).value || 0), sol = invVel(M4, [iv[0] / 1000, iv[1] / 1000, iv[2] / 1000, iv[3] * Math.PI / 180]);
        $('jacInv').textContent = sol.x ? 'q̇ = ' + sol.x.map(v => (v * DEG).toFixed(1)).join(' / ') + ' °/s' : 'J singular: no solution';
        const mats = api.frameMatrices && api.frameMatrices(); if (mats) { let t = 'DH ref: d1=77, a2=130 (θ0=10.6°), a3=124, a4=126 mm, α1=90°\n'; for (let k = 1; k <= 4; k++) { const e = mats[k]; t += `0T${k} =\n`; for (let r = 0; r < 3; r++) t += [0, 1, 2].map(c => e[c * 4 + r].toFixed(2).padStart(6)).join(' ') + ' |' + (e[12 + r] * 1000).toFixed(1).padStart(8) + '\n'; } $('jacMats').innerHTML = '<pre>' + t + '</pre>'; } }
      $('jacVel').innerHTML = `<b>END EFFECTOR VELOCITY = Jv·q̇</b><div>Vx ${(vv[0] * 1000).toFixed(0)} · Vy ${(vv[1] * 1000).toFixed(0)} · Vz ${(vv[2] * 1000).toFixed(0)} mm/s</div><div>|V| = ${(spd * 1000).toFixed(0)} mm/s (finite-diff ${(eeSpeed * 1000).toFixed(0)})</div><div class="muted">Arm is 4-DOF: ω is limited to pitch/yaw axes.</div>`;
    }
    if (open && cur === 3) {
      $('monJoints').innerHTML = '<b>JOINT STATUS</b>' + state.joints.map((d, i) => { const [s, c] = statusOf(i, d, vF[i]); return `<div class="mrow"><span>J${i + 1}</span><span>${d.toFixed(1)}° · ${vF[i].toFixed(0)}°/s · ${aF[i].toFixed(0)}°/s²</span><i class="${c}">${s}</i></div>`; }).join('') + `<div class="mrow"><span>Clearance</span><span>${clr.min > 0.5 ? '—' : (clr.min * 1000).toFixed(0) + ' mm · ' + clr.who}</span><i class="${clr.min < -TOL ? 'bad' : clr.min < 0.01 ? 'warn' : 'ok'}">${clr.min < -TOL ? 'COLLISION' : clr.min < 0.01 ? 'CLOSE' : 'OK'}</i></div>`;
      const gs = gripT < 0.4 ? (state.gripperOpen ? 'OPENING' : 'CLOSING') : state.gripperOpen ? 'OPEN' : 'CLOSED', holding = !!(state.toolLink && state.activeProduct && state.activeProduct.parent === state.toolLink);
      const q0 = state.queue && state.queue[0], bp = q0 ? mm(q0.position.x) + ' mm · queue ' + state.queue.length : '—';
      $('monCell').innerHTML = `<b>GRIPPER / CONVEYOR / SENSOR</b><div class="mrow"><span>Gripper</span><span>${gs} · holding ${holding ? 'YES' : 'NO'} · closes ${grips}</span></div><div class="mrow"><span>Conveyor</span><span>${$('conveyorState').textContent} · ${state.conveyorOn ? (100 * state.speed).toFixed(0) : 0} mm/s</span></div><div class="mrow"><span>Belt travel</span><span>${belt.toFixed(2)} m · run ${runT.toFixed(0)} s</span></div><div class="mrow"><span>Photo sensor</span><span>${$('conveyorState').textContent === 'SENSOR DETECTED' ? 'DETECTED' : 'CLEAR'} · count ${sensorCount}</span></div><div class="mrow"><span>Product on belt</span><span>${bp}</span></div><div class="mrow"><span>Safety</span><span>${$('safetyStatus').textContent}</span></div>`;
      const si = steps.indexOf(state.auto.phase), slots = Array.from({ length: state.capacity }, (_, k) => `<i class="slot${k < state.boxFill ? ' on' : ''}"></i>`).join('');
      $('monPack').innerHTML = `<b>PACKING (REAL TIME)</b><div class="steps">${steps.map((s, k) => `<i class="${k === si ? 'cur' : k < si ? 'done' : ''}">${s.split(' ')[0]}</i>`).join('')}</div><div>Box ${state.boxNo}: ${state.boxFill}/${state.capacity} <span class="slots">${slots}</span></div><div>Order ${state.packed}/${state.target} · ${state.auto.running ? (state.auto.paused ? 'PAUSED' : 'RUNNING') : 'IDLE'}</div>`;
    }
    if (open && cur === 4) {
      const n = A.cycles.length, avg = n ? A.cycles.reduce((s, v) => s + v, 0) / n : 0, rate = state.target ? state.packed / state.target * 100 : 0, tp = A.orderT > 1 ? state.packed / A.orderT * 60 : 0;
      $('anKpi').innerHTML = `<b>PRODUCTION ANALYTICS</b><div class="mrow"><span>Packed total</span><span>${state.packed} / ${state.target}</span></div><div class="mrow"><span>Completion</span><span>${rate.toFixed(0)} %</span></div><div class="mrow"><span>Avg cycle</span><span>${avg.toFixed(1)} s (min ${n ? Math.min(...A.cycles).toFixed(1) : '—'} / max ${n ? Math.max(...A.cycles).toFixed(1) : '—'})</span></div><div class="mrow"><span>Boxes done</span><span>${state.boxesCompleted}</span></div><div class="mrow"><span>Throughput</span><span>${tp.toFixed(1)} /min · order time ${A.orderT.toFixed(0)} s</span></div><div class="mrow"><span>Faults / rejects</span><span>${A.faults} / ${A.rejects}</span></div>`;
      plot($('anChart'), [A.cycles.slice(-30).map(v => +v.toFixed(2))], ['CYCLE s'], 's'); $('anHist').innerHTML = hist.slice(-40).reverse().map(h => `<div class="${h.type === 'FAULT' ? 'bad' : h.type === 'WARN' ? 'warn' : ''}"><time>${h.t}</time> <b>${h.type}</b> ${h.msg}</div>`).join('') || '<div class="muted">No history yet.</div>';
    }
  }
  // ---- motion safety helpers used by main.js ----
  function checkPath(fromQ, toQ) { let warn = '', minSv = 1e9; for (let k = 0; k <= 24; k++) { const t = k / 24, q = fromQ.map((v, i) => v + (toQ[i] - v) * t), c = clearance(q, BASE_Z); if (c.min < -TOL) return { ok: false, reason: `Collision check: path hits ${c.who} (${(-c.min * 1000).toFixed(0)} mm overlap).` }; const s = singularity(jacobian(q, BASE_Z)); if (s.level === 2) warn = s.text; minSv = Math.min(minSv, s.level); } return { ok: true, warn }; }
  function limitDuration(from, to, dur, speed) { const d = Math.max(...from.map((v, i) => Math.abs(to[i] - v))), tMin = Math.max(1.875 * d / VEL_LIMIT, Math.sqrt(5.7735 * d / ACC_LIMIT), 0.2), want = Math.max(0.2, Math.min(dur, d / 1.1)) / speed; return { T: Math.max(want, tMin), clamped: want < tMin }; }
  return { update, event, plan, showTrajectory, cycleBegin: () => { cycT = 0; }, cycleEnd: () => { A.cycles.push(cycT); return cycT; }, reject: () => { A.rejects++; }, checkPath, checkPose: q => clearance(q, BASE_Z), limitDuration };
}
