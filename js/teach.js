// Teach & Playback: jog the robot, save points, build a program (MOVEJ / MOVEL / GRIP / WAIT / HOME / SPAWN),
// pre-check it, then run it. Programs auto-save in the browser; no file import/export is needed.
export function initTeach(api) {
  const { state, $, log, solveIK, moveJoints, setGripper, DEG, RAD, LIMITS, currentPose } = api;
  const S5 = () => api.S5();
  const KEY_CUR = 'omx_teach_cur' + (api.keySuffix || ''), KEY_LIB = 'omx_teach_lib'; // current program is per robot; the library is shared
  const CMDS = ['MOVEJ', 'MOVEL', 'GRIP', 'WAIT', 'HOME', 'SPAWN'];
  let prog = { points: [], steps: [] }, hist = [], fut = [], sel = -1, jogT = null, internal = false;
  const errSteps = new Set();
  const run = { on: false, paused: false, idx: 0, loop: 0, loops: 1, stepMode: false, wait: 0, waitCb: null, pending: null, token: 0 };
  const esc = s => String(s).replace(/[&<>"]/g, c => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' }[c]));
  const num = v => Number.isFinite(+v) ? +v : 0;
  const clone = o => JSON.parse(JSON.stringify(o));
  const msg = (t, kind = '') => { const el = $('tStatus'); el.textContent = t; el.className = 'hint t-status ' + kind; };

  // ---------- data helpers ----------
  function sanitize(p) {
    if (!p || !Array.isArray(p.points) || !Array.isArray(p.steps)) throw new Error('Invalid program format.');
    const seen = new Set();
    const points = p.points.slice(0, 100).map((o, i) => {
      if (!o || !Array.isArray(o.q) || o.q.length !== 4) throw new Error('Point ' + (i + 1) + ' is invalid.');
      let name = String(o.name || 'P').replace(/[^\w-]/g, '').slice(0, 12) || 'P';
      while (seen.has(name)) name = name.slice(0, 9) + '_' + (i + 1);
      seen.add(name);
      return { name, q: o.q.map((v, k) => Math.min(LIMITS[k][1] * DEG, Math.max(LIMITS[k][0] * DEG, num(v)))), x: num(o.x), y: num(o.y), z: num(o.z), p: num(o.p) };
    });
    const steps = p.steps.slice(0, 300).map(o => {
      const cmd = String(o && o.cmd).toUpperCase();
      if (!CMDS.includes(cmd)) throw new Error('Unknown command: ' + cmd);
      let arg = o.arg;
      if (cmd === 'WAIT') arg = Math.min(60, Math.max(0, num(arg)));
      else if (cmd === 'GRIP') arg = arg === 'open' ? 'open' : 'close';
      else if (cmd === 'MOVEJ' || cmd === 'MOVEL') arg = String(arg || '');
      else arg = '';
      return { cmd, arg };
    });
    return { points, steps };
  }
  const find = name => prog.points.find(p => p.name === name);
  function persist() { try { localStorage.setItem(KEY_CUR, JSON.stringify(prog)); } catch (e) { /* storage unavailable */ } }
  function mutate(fn) {
    hist.push(JSON.stringify(prog)); if (hist.length > 60) hist.shift(); fut = [];
    fn(); errSteps.clear(); persist(); render();
  }
  function undo() { if (!hist.length) return; fut.push(JSON.stringify(prog)); prog = JSON.parse(hist.pop()); sel = -1; errSteps.clear(); persist(); render(); }
  function redo() { if (!fut.length) return; hist.push(JSON.stringify(prog)); prog = JSON.parse(fut.pop()); sel = -1; errSteps.clear(); persist(); render(); }
  const nextName = () => { let i = 1; while (find('P' + i)) i++; return 'P' + i; };
  const r1 = v => Math.round(v * 10) / 10;

  // ---------- rendering ----------
  function render() {
    $('tPoints').innerHTML = prog.points.length ? prog.points.map((p, i) =>
      `<div class="t-item" data-i="${i}"><b class="t-name" title="Double-click to rename">${esc(p.name)}</b><span class="t-xyz">${r1(p.x)} ${r1(p.y)} ${r1(p.z)} · ${r1(p.p)}°</span><button data-a="go" title="Move here (joint move)">GO</button><button data-a="upd" title="Overwrite with current pose">SET</button><button data-a="del" title="Delete point">✕</button></div>`).join('')
      : '<div class="t-empty">No points yet. Jog the robot, then press SAVE POINT.</div>';
    const activeIdx = run.on ? run.idx : -1;
    $('tSteps').innerHTML = prog.steps.length ? prog.steps.map((s, i) => {
      const a = s.cmd === 'WAIT' ? s.arg + ' s' : s.cmd === 'GRIP' ? String(s.arg).toUpperCase() : s.arg;
      return `<div class="t-item${i === activeIdx ? ' active' : ''}${i === sel ? ' sel' : ''}${errSteps.has(i) ? ' err' : ''}" data-i="${i}"><i>${i + 1}</i><span class="t-cmd">${s.cmd}</span><b>${esc(a)}</b><button data-a="up">▲</button><button data-a="dn">▼</button><button data-a="del">✕</button></div>`;
    }).join('') : '<div class="t-empty">No steps yet. Add commands below or press EXAMPLE.</div>';
    const act = $('tSteps').querySelector('.active'); if (act) act.scrollIntoView({ block: 'nearest' });
    renderArg(); renderLib();
    $('tUndo').disabled = !hist.length; $('tRedo').disabled = !fut.length;
    $('tRun').textContent = run.on && !run.paused ? '▶ RUNNING' : run.on ? '▶ RESUME' : '▶ RUN';
  }
  function renderArg() {
    const cmd = $('tCmd').value, sel_ = $('tArg'), numEl = $('tNum');
    const keep = sel_.value;
    if (cmd === 'MOVEJ' || cmd === 'MOVEL') sel_.innerHTML = prog.points.map(p => `<option>${esc(p.name)}</option>`).join('') || '<option value="">(no points)</option>';
    else if (cmd === 'GRIP') sel_.innerHTML = '<option value="close">CLOSE</option><option value="open">OPEN</option>';
    if ([...sel_.options].some(o => o.value === keep)) sel_.value = keep;
    else if (cmd === 'MOVEJ' || cmd === 'MOVEL') sel_.value = prog.points.length ? prog.points[prog.points.length - 1].name : '';
    sel_.classList.toggle('hidden', !(cmd === 'MOVEJ' || cmd === 'MOVEL' || cmd === 'GRIP'));
    numEl.classList.toggle('hidden', cmd !== 'WAIT');
  }
  const readLib = () => { try { return JSON.parse(localStorage.getItem(KEY_LIB) || '{}'); } catch (e) { return {}; } };
  const writeLib = lib => { try { localStorage.setItem(KEY_LIB, JSON.stringify(lib)); return true; } catch (e) { msg('Browser storage is unavailable here.', 'err'); return false; } };
  function renderLib(keepName) {
    const names = Object.keys(readLib()), el = $('tLib'), cur = keepName || el.value;
    el.innerHTML = names.length ? names.map(n => `<option>${esc(n)}</option>`).join('') : '<option value="">(library is empty)</option>';
    if (names.includes(cur)) el.value = cur;
  }

  // ---------- jogging ----------
  function jog(axis, dir, big) {
    const step = Number($('tStep').value) * (big ? 5 : 1) * dir;
    const tw = state.auto.tween, base = (tw && jogT) ? jogT.slice() : currentPose();
    const ref = tw ? tw.to.slice() : state.joints.map(v => v * RAD);
    api.stopAutomationForManual(); // also aborts a running program
    const t = base.slice(); t[axis] += step;
    try {
      const q = solveIK(t[0] / 1000, t[1] / 1000, t[2] / 1000, { pitch: t[3] * RAD, ref, elbow: 'auto' });
      const pc = S5() ? S5().checkPath(ref, q) : { ok: true };
      if (!pc.ok) throw new Error(pc.reason);
      jogT = t; moveJoints(q, 0.3, () => { jogT = null; });
      $('robotState').textContent = 'TEACH JOG';
    } catch (err) { msg('Jog blocked: ' + err.message, 'err'); }
  }

  // ---------- point actions ----------
  function savePoint() {
    const pose = currentPose(), name = nextName();
    mutate(() => {
      prog.points.push({ name, q: state.joints.map(v => Math.round(v * 1000) / 1000), x: r1(pose[0]), y: r1(pose[1]), z: r1(pose[2]), p: r1(pose[3]) });
      if ($('tAutoStep').checked) { const at = sel >= 0 ? sel + 1 : prog.steps.length; prog.steps.splice(at, 0, { cmd: 'MOVEJ', arg: name }); sel = at; }
    });
    msg(`Saved ${name} at ${r1(pose[0])}, ${r1(pose[1])}, ${r1(pose[2])} mm.` + ($('tAutoStep').checked ? ' MOVEJ step added.' : ''), 'ok');
  }
  function goPoint(pt) {
    api.stopAutomationForManual();
    const q = pt.q.map(v => v * RAD), pc = S5() ? S5().checkPath(state.joints.map(v => v * RAD), q) : { ok: true };
    if (!pc.ok) { msg(pc.reason, 'err'); return; }
    $('robotState').textContent = 'TEACH GO'; moveJoints(q, 3, () => { $('robotState').textContent = 'MANUAL'; });
  }

  // ---------- pre-check (dry run) ----------
  const ikFn = (x, y, z, pd, ref) => solveIK(x / 1000, y / 1000, z / 1000, { pitch: pd * RAD, ref: ref || state.joints.map(v => v * RAD), elbow: 'auto' });
  function check(quiet) {
    errSteps.clear();
    const errs = [], warns = [];
    let q = state.joints.map(v => v * RAD), pose = currentPose();
    const passes = Math.min(2, Math.max(1, Number($('tLoop').value) || 1));
    for (let pass = 0; pass < passes; pass++) prog.steps.forEach((s, i) => {
      try {
        if (s.cmd === 'MOVEJ' || s.cmd === 'MOVEL') {
          const pt = find(s.arg); if (!pt) throw new Error(`point "${s.arg}" does not exist`);
          const tq = pt.q.map(v => v * RAD);
          if (s.cmd === 'MOVEJ') {
            const pc = S5() ? S5().checkPath(q, tq) : { ok: true }; if (!pc.ok) throw new Error(pc.reason); if (pc.warn) warns.push(`Step ${i + 1}: ${pc.warn}`);
            q = tq;
          } else if (pose && S5()) {
            const p1 = [pt.x, pt.y, pt.z, pt.p], d = Math.hypot(p1[0] - pose[0], p1[1] - pose[1], p1[2] - pose[2]);
            if (d >= 0.5) { const plan = S5().plan((x, y, z, pd, ref) => ikFn(x, y, z, pd, ref || q), pose, p1, Number($('linV').value) || 60, Number($('linA').value) || 150); q = plan.q[plan.q.length - 1]; }
          } else { ikFn(pt.x, pt.y, pt.z, pt.p, q); q = tq; }
          pose = [pt.x, pt.y, pt.z, pt.p];
        } else if (s.cmd === 'HOME') {
          const pc = S5() ? S5().checkPath(q, [0, 0, 0, 0]) : { ok: true }; if (!pc.ok) throw new Error(pc.reason);
          q = [0, 0, 0, 0]; pose = null;
        }
      } catch (err) { errs.push(`Step ${i + 1} (${s.cmd} ${s.arg || ''}): ${err.message}`); errSteps.add(i); }
    });
    render();
    if (errs.length) { msg(errs[0] + (errs.length > 1 ? ` (+${errs.length - 1} more)` : ''), 'err'); errs.forEach(e => log('Teach check: ' + e, 'log-error')); return { ok: false }; }
    const w = warns.length ? ' Warning: ' + warns[0] : '';
    if (!quiet || warns.length) msg(`Check passed: ${prog.steps.length} step(s) reachable and collision-free.${w}`, warns.length ? '' : 'ok');
    if (!quiet) log(`Teach check passed (${prog.steps.length} steps).`, 'log-ok');
    return { ok: true };
  }

  // ---------- runner ----------
  const setState = (t, cls) => { $('robotState').textContent = t; $('stateDot').className = 'status-dot ' + cls; };
  function abort(reason) {
    if (!run.on) return;
    run.on = false; run.paused = false; run.pending = null; run.waitCb = null; run.wait = 0; run.token++;
    state.traj = null; state.auto.tween = null;
    setState('PROGRAM STOPPED', ''); msg('Program stopped: ' + reason + '.', ''); log('Teach program stopped: ' + reason + '.'); render();
  }
  function fail(i, text) {
    run.on = false; run.paused = false; run.pending = null; run.token++; errSteps.add(i);
    setState('PROGRAM ERROR', 'error'); msg(`Step ${i + 1}: ${text}`, 'err'); log(`Teach program error at step ${i + 1}: ${text}`, 'log-error'); render();
  }
  function finish() {
    run.on = false; setState('PROGRAM DONE', 'green-dot'); msg('Program finished.', 'ok'); log('Teach program finished.', 'log-ok'); render();
  }
  function waitFor(sec, cb) { run.wait = Math.max(0.01, sec); run.waitCb = cb; }
  function advance() {
    let n = run.idx + 1;
    if (n >= prog.steps.length) { run.loop++; if (run.loop >= run.loops) { finish(); return; } n = 0; log(`Teach loop ${run.loop + 1}/${run.loops}.`); }
    if (run.stepMode || run.paused) {
      run.paused = true; run.idx = n; run.pending = () => execute(n);
      setState('PROGRAM PAUSED', 'paused'); msg(`Paused before step ${n + 1}.`, ''); render();
    } else execute(n);
  }
  function execute(i) {
    const tok = run.token; run.idx = i; run.paused = false; run.pending = null;
    const s = prog.steps[i], done = () => { if (tok === run.token && run.on) advance(); };
    setState(`PROGRAM · STEP ${i + 1}/${prog.steps.length}`, 'running'); msg(`Running step ${i + 1}: ${s.cmd} ${s.arg === undefined ? '' : s.arg}`, ''); render();
    try {
      if (s.cmd === 'MOVEJ') {
        const pt = find(s.arg); if (!pt) throw new Error(`point "${s.arg}" does not exist`);
        const q = pt.q.map(v => v * RAD), pc = S5() ? S5().checkPath(state.joints.map(v => v * RAD), q) : { ok: true };
        if (!pc.ok) throw new Error(pc.reason);
        moveJoints(q, 3, done);
      } else if (s.cmd === 'MOVEL') {
        const pt = find(s.arg); if (!pt) throw new Error(`point "${s.arg}" does not exist`);
        if (!S5()) throw new Error('Stage 5 planner is not available.');
        const p0 = currentPose(), p1 = [pt.x, pt.y, pt.z, pt.p];
        if (Math.hypot(p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]) < 0.5) { waitFor(0.05, done); return; }
        const plan = S5().plan(ikFn, p0, p1, Number($('linV').value) || 60, Number($('linA').value) || 150);
        state.traj = { q: plan.q, dt: plan.dt, el: 0, onDone: done };
      } else if (s.cmd === 'GRIP') {
        if (s.arg === 'open') { api.drop(); setGripper(true, false); } else { setGripper(false, false); }
        waitFor(0.4 / Math.max(state.speed, 0.5), () => { if (tok !== run.token || !run.on) return; if (s.arg !== 'open') api.grab(); advance(); });
      } else if (s.cmd === 'WAIT') waitFor(Number(s.arg) || 0.01, done);
      else if (s.cmd === 'HOME') moveJoints([0, 0, 0, 0], 3, done);
      else if (s.cmd === 'SPAWN') { api.spawn(); waitFor(0.2, done); }
    } catch (err) { fail(i, err.message); }
  }
  function start(stepMode) {
    if (run.on) {
      if (run.paused) { run.stepMode = stepMode; const f = run.pending; run.pending = null; run.paused = false; render(); if (f) f(); }
      else if (!stepMode) msg('Program is already running.', '');
      return;
    }
    if (!prog.steps.length) { msg('Add at least one step first.', 'err'); return; }
    if (!check(true).ok) return;
    internal = true; try { api.stopAutomationForManual(); } finally { internal = false; }
    run.on = true; run.token++; run.loop = 0; run.loops = Math.min(99, Math.max(1, Number($('tLoop').value) || 1)); run.stepMode = stepMode; run.paused = false;
    log(`Teach program started (${prog.steps.length} steps × ${run.loops}).`, 'log-ok');
    execute(0);
  }
  function pauseToggle() {
    if (!run.on) return;
    if (run.paused) { run.stepMode = false; const f = run.pending; run.pending = null; run.paused = false; render(); if (f) f(); }
    else { run.paused = true; msg('Pause requested: the program stops after the current step.', ''); }
  }
  function update(dt) {
    if (run.on && run.wait > 0) { run.wait -= dt; if (run.wait <= 0) { run.wait = 0; const f = run.waitCb; run.waitCb = null; f && f(); } }
  }

  // ---------- library / clipboard ----------
  function saveLib() {
    const name = ($('tName').value.trim() || 'Program ' + (Object.keys(readLib()).length + 1)).slice(0, 30), lib = readLib();
    lib[name] = clone(prog); if (writeLib(lib)) { $('tName').value = name; renderLib(name); msg(`Saved "${name}" to the library.`, 'ok'); }
  }
  function openLib() {
    const name = $('tLib').value, lib = readLib(); if (!name || !lib[name]) { msg('Choose a saved program first.', 'err'); return; }
    try { const p = sanitize(lib[name]); mutate(() => { prog = p; sel = -1; }); $('tName').value = name; msg(`Opened "${name}".`, 'ok'); } catch (e) { msg(e.message, 'err'); }
  }
  function delLib() {
    const name = $('tLib').value, lib = readLib(); if (!name || !lib[name]) return;
    delete lib[name]; if (writeLib(lib)) { renderLib(); msg(`Deleted "${name}".`, ''); }
  }
  async function copyProg() {
    const text = JSON.stringify(prog);
    try { await navigator.clipboard.writeText(text); msg('Program copied to clipboard.', 'ok'); } catch (e) { window.prompt('Copy this program text:', text); }
  }
  async function pasteProg() {
    let text = '';
    try { text = await navigator.clipboard.readText(); } catch (e) { text = window.prompt('Paste the program text here:') || ''; }
    if (!text.trim()) return;
    try { const p = sanitize(JSON.parse(text)); mutate(() => { prog = p; sel = -1; }); msg(`Pasted ${p.points.length} point(s) and ${p.steps.length} step(s).`, 'ok'); }
    catch (e) { msg('Paste failed: ' + e.message, 'err'); }
  }
  function loadExample() {
    let ex = null; try { ex = api.example(); } catch (e) { msg('Example unavailable: ' + e.message, 'err'); return; }
    if (!ex) { msg('Example unavailable.', 'err'); return; }
    mutate(() => { prog = sanitize(ex); sel = -1; });
    msg('Example loaded: pick a product at the sensor and place it in the box. Press CHECK, then RUN.', 'ok');
  }

  // ---------- wiring ----------
  $('teachTab').querySelectorAll('[data-j]').forEach(b => b.addEventListener('click', () => { const [a, d] = b.dataset.j.split(','); jog(Number(a), Number(d), false); }));
  document.addEventListener('keydown', e => {
    if (api.isActive && !api.isActive()) return; // only the selected robot reacts to the keyboard
    const tab = $('teachTab'); if (!tab || tab.classList.contains('hidden')) return;
    if (/INPUT|SELECT|TEXTAREA/.test(document.activeElement && document.activeElement.tagName)) return;
    if (e.ctrlKey || e.metaKey) { if (e.key === 'z') { e.preventDefault(); undo(); } else if (e.key === 'y') { e.preventDefault(); redo(); } return; }
    const map = { ArrowRight: [0, 1], ArrowLeft: [0, -1], ArrowUp: [1, 1], ArrowDown: [1, -1], PageUp: [2, 1], PageDown: [2, -1] };
    if (map[e.key]) { e.preventDefault(); jog(map[e.key][0], map[e.key][1], e.shiftKey); }
  });
  $('tSave').addEventListener('click', savePoint);
  $('tPoints').addEventListener('click', e => {
    const b = e.target.closest('button'), row = e.target.closest('.t-item'); if (!b || !row) return;
    const i = Number(row.dataset.i), p = prog.points[i], a = b.dataset.a;
    if (a === 'go') goPoint(p);
    else if (a === 'upd') { const pose = currentPose(); mutate(() => { Object.assign(p, { q: state.joints.map(v => Math.round(v * 1000) / 1000), x: r1(pose[0]), y: r1(pose[1]), z: r1(pose[2]), p: r1(pose[3]) }); }); msg(`${p.name} updated to the current pose.`, 'ok'); }
    else if (a === 'del') { const used = prog.steps.filter(s => s.arg === p.name).length; mutate(() => { prog.points.splice(i, 1); prog.steps = prog.steps.filter(s => s.arg !== p.name); sel = -1; }); msg(`Deleted ${p.name}` + (used ? ` and ${used} step(s) using it.` : '.'), ''); }
  });
  $('tPoints').addEventListener('dblclick', e => {
    const row = e.target.closest('.t-item'); if (!row || !e.target.classList.contains('t-name')) return;
    const p = prog.points[Number(row.dataset.i)], nn = (window.prompt('Rename point:', p.name) || '').replace(/[^\w-]/g, '').slice(0, 12);
    if (!nn || nn === p.name || find(nn)) return;
    mutate(() => { prog.steps.forEach(s => { if ((s.cmd === 'MOVEJ' || s.cmd === 'MOVEL') && s.arg === p.name) s.arg = nn; }); p.name = nn; });
  });
  $('tSteps').addEventListener('click', e => {
    const row = e.target.closest('.t-item'); if (!row) return;
    const i = Number(row.dataset.i), b = e.target.closest('button');
    if (!b) { sel = sel === i ? -1 : i; render(); return; }
    if (run.on) { msg('Stop the program before editing steps.', 'err'); return; }
    const a = b.dataset.a;
    if (a === 'del') mutate(() => { prog.steps.splice(i, 1); sel = -1; });
    else if (a === 'up' && i > 0) mutate(() => { [prog.steps[i - 1], prog.steps[i]] = [prog.steps[i], prog.steps[i - 1]]; sel = i - 1; });
    else if (a === 'dn' && i < prog.steps.length - 1) mutate(() => { [prog.steps[i + 1], prog.steps[i]] = [prog.steps[i], prog.steps[i + 1]]; sel = i + 1; });
  });
  $('tCmd').addEventListener('change', renderArg);
  $('tAdd').addEventListener('click', () => {
    if (run.on) { msg('Stop the program before editing steps.', 'err'); return; }
    const cmd = $('tCmd').value; let arg = '';
    if (cmd === 'MOVEJ' || cmd === 'MOVEL') { arg = $('tArg').value; if (!arg) { msg('Save a point first.', 'err'); return; } }
    else if (cmd === 'GRIP') arg = $('tArg').value;
    else if (cmd === 'WAIT') arg = Math.min(60, Math.max(0, Number($('tNum').value) || 0));
    mutate(() => { const at = sel >= 0 ? sel + 1 : prog.steps.length; prog.steps.splice(at, 0, { cmd, arg }); sel = at; });
  });
  $('tRun').addEventListener('click', () => start(false));
  $('tStepBtn').addEventListener('click', () => start(true));
  $('tPause').addEventListener('click', pauseToggle);
  $('tStop').addEventListener('click', () => { if (run.on) abort('stopped by user'); else { state.traj = null; state.auto.tween = null; msg('Nothing is running.', ''); } });
  $('tCheck').addEventListener('click', () => check(false));
  $('tUndo').addEventListener('click', undo); $('tRedo').addEventListener('click', redo);
  $('tClear').addEventListener('click', () => { if (!prog.points.length && !prog.steps.length) return; mutate(() => { prog = { points: [], steps: [] }; sel = -1; }); msg('Program cleared (Undo restores it).', ''); });
  $('tExample').addEventListener('click', loadExample);
  $('tSpawn').addEventListener('click', () => api.spawn());
  $('tLibSave').addEventListener('click', saveLib); $('tLibOpen').addEventListener('click', openLib); $('tLibDel').addEventListener('click', delLib);
  $('tCopy').addEventListener('click', copyProg); $('tPaste').addEventListener('click', pasteProg);

  try { const saved = localStorage.getItem(KEY_CUR); if (saved) prog = sanitize(JSON.parse(saved)); } catch (e) { prog = { points: [], steps: [] }; }
  render();
  return { abort, update, refresh: render, onManual() { if (!internal && run.on) abort('manual control'); } };
}
