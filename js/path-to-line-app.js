// Visualizer for the shortest Dubins path onto a line.

(function () {
  const $ = (id) => document.getElementById(id);
  const HALF = 6, TAU = 2 * Math.PI;
  const canvas = $('canvas'), ctx = canvas.getContext('2d');
  const width = () => canvas.getBoundingClientRect().width;
  const k = () => width() / (2 * HALF);
  const toScreen = (p) => ({ x: width() / 2 + p.x * k(), y: width() / 2 - p.y * k() });
  const init = () => ({ start: { x: -3, y: -3, th: 2 }, goal: { x: 0, y: 2, th: 0.3 } });
  const isCC = () => !!($('clothoid-mode') && $('clothoid-mode').checked);
  let state = init(), sol = null, ccSol = null;

  function stroke(pts, color, lw) {
    ctx.strokeStyle = color; ctx.lineWidth = lw; ctx.beginPath();
    pts.forEach((q, i) => { const p = toScreen(q); if (i) ctx.lineTo(p.x, p.y); else ctx.moveTo(p.x, p.y); });
    ctx.stroke();
  }
  function arrow(cfg, color, text) {
    const p = toScreen(cfg), len = 0.45 * k();
    ctx.save(); ctx.translate(p.x, p.y); ctx.rotate(-cfg.th); ctx.fillStyle = color; ctx.beginPath();
    ctx.moveTo(len, 0); ctx.lineTo(-len * 0.6, len * 0.45); ctx.lineTo(-len * 0.3, 0); ctx.lineTo(-len * 0.6, -len * 0.45);
    ctx.fill(); ctx.restore();
    ctx.fillStyle = color; ctx.font = '600 15px serif'; ctx.fillText(text, p.x + 10, p.y - 10);
  }
  const handle = (c) => ({ x: c.x + 0.9 * Math.cos(c.th), y: c.y + 0.9 * Math.sin(c.th) });
  function dot(q) { const p = toScreen(q); ctx.fillStyle = '#999999'; ctx.beginPath(); ctx.arc(p.x, p.y, 6, 0, TAU); ctx.fill(); }

  function syncModeUi() {
    const cc = isCC();
    if ($('cc-controls')) $('cc-controls').hidden = !cc;
    if ($('cc-readout')) $('cc-readout').hidden = !cc;
    if ($('curv-chart-wrap')) $('curv-chart-wrap').hidden = !cc;
  }

  function formatSegs(segments) {
    if (!segments.length) return 'on line';
    return segments.map((g) => (Math.abs(g.c) > 1e-12 ? 'clothoid ' : Math.abs(g.k) > 1e-12 ? 'arc ' : 'line ') + g.len.toFixed(2)).join(', ');
  }

  function dubinsProfile(path, r) {
    const pts = [];
    let s = 0;
    path.word.split('').forEach((letter, i) => {
      const k = letter === 'L' ? 1 / r : letter === 'R' ? -1 / r : 0;
      pts.push({ s, k });
      s += path.tpq[i] * r;
      pts.push({ s, k });
    });
    return pts;
  }

  function ccProfile(path) {
    const pts = [{ s: 0, k: 0 }];
    let s = 0;
    for (const g of path.segments) {
      s += g.len;
      pts.push({ s, k: g.k + g.c * g.len });
    }
    return pts;
  }

  function renderCurvChart(r) {
    const chart = $('curv-chart');
    if (!chart || !isCC()) return;
    const w = chart.clientWidth, h = chart.clientHeight;
    if (!(w > 0 && h > 0)) return;
    const dpr = window.devicePixelRatio || 1;
    chart.width = Math.round(w * dpr);
    chart.height = Math.round(h * dpr);
    const cc = chart.getContext('2d');
    cc.setTransform(dpr, 0, 0, dpr, 0, 0);
    cc.clearRect(0, 0, w, h);

    const kmax = 1 / r, lim = 1.25 * kmax;
    const curves = [];
    const showDubins = !($('cc-show-dubins')) || $('cc-show-dubins').checked;
    if (showDubins && sol) curves.push({ pts: dubinsProfile(sol, r), color: '#555555', dash: [6, 5], lw: 1.5 });
    if (ccSol) curves.push({ pts: ccProfile(ccSol), color: '#a4450f', dash: [], lw: 2.5 });
    const S = Math.max(1e-6, ...curves.map((c) => c.pts[c.pts.length - 1].s));
    const leftPad = 50, rightPad = 12;
    const xOf = (s) => leftPad + (w - leftPad - rightPad) * s / S;
    const yOf = (kv) => h / 2 - 2 - (h / 2 - 22) * Math.max(-lim, Math.min(lim, kv)) / lim;

    cc.font = '12px serif';
    cc.fillStyle = '#1c1c1c';
    cc.lineWidth = 1;
    [
      [0, '0', '#cccccc', []],
      [kmax, kmax.toFixed(2), '#888888', [2, 3]],
      [-kmax, (-kmax).toFixed(2), '#888888', [2, 3]],
    ].forEach(([kv, label, col, dash]) => {
      cc.strokeStyle = col;
      cc.setLineDash(dash);
      cc.beginPath();
      cc.moveTo(xOf(0), yOf(kv));
      cc.lineTo(xOf(S), yOf(kv));
      cc.stroke();
      cc.fillText(label, 6, yOf(kv) + 4);
    });

    curves.forEach((c) => {
      cc.strokeStyle = c.color;
      cc.lineWidth = c.lw;
      cc.setLineDash(c.dash);
      cc.beginPath();
      c.pts.forEach((pt, i) => (i ? cc.lineTo(xOf(pt.s), yOf(pt.k)) : cc.moveTo(xOf(pt.s), yOf(pt.k))));
      cc.stroke();
    });
    cc.setLineDash([]);
    cc.fillStyle = '#1c1c1c';
    cc.fillText('curvature', 6, 14);
    const lbl = 'arc length (0 to ' + S.toFixed(2) + ')';
    cc.fillText(lbl, Math.max(leftPad, w - rightPad - cc.measureText(lbl).width), h - 5);
  }

  function render() {
    const r = parseFloat($('radius').value);
    ctx.setLineDash([]);
    ctx.clearRect(0, 0, width(), width());
    for (let g = -HALF; g <= HALF; g++) {
      stroke([{ x: g, y: -HALF }, { x: g, y: HALF }], g ? '#dddddd' : '#888888', 1);
      stroke([{ x: -HALF, y: g }, { x: HALF, y: g }], g ? '#dddddd' : '#888888', 1);
    }
    stroke([PathToLine.pose(state.goal, -20), PathToLine.pose(state.goal, 20)], '#2e6b30', 2);
    if (!isCC()) {
      if (sol) {
        stroke(DubinsCore.samplePath(state.start, sol.word, sol.tpq, r, 0.05), '#a4450f', 3);
        arrow(sol.end, '#a4450f', 'arrival');
      }
      arrow(state.goal, '#2e6b30', 'line');
      arrow(state.start, '#0b5394', 'start');
      dot(handle(state.start)); dot(handle(state.goal));
      $('word-out').textContent = sol ? sol.word : '--';
      $('len-out').textContent = sol ? sol.length.toFixed(3) : '--';
      return;
    }

    const showDubins = !($('cc-show-dubins')) || $('cc-show-dubins').checked;
    if (showDubins && sol) {
      ctx.save();
      ctx.setLineDash([6, 5]);
      stroke(DubinsCore.samplePath(state.start, sol.word, sol.tpq, r, 0.05), '#555555', 1.8);
      ctx.restore();
    }
    if (ccSol) {
      stroke(PathToLine.sampleClothoid(state.start, ccSol.segments, 0.04), '#a4450f', 3);
      arrow(ccSol.end, '#a4450f', 'arrival');
    }
    arrow(state.goal, '#2e6b30', 'line');
    arrow(state.start, '#0b5394', 'start');
    dot(handle(state.start)); dot(handle(state.goal));
    $('word-out').textContent = ccSol ? ccSol.word : '--';
    $('len-out').textContent = ccSol ? ccSol.length.toFixed(3) : '--';
    if ($('cc-segs')) $('cc-segs').textContent = ccSol ? formatSegs(ccSol.segments) : '';
    if ($('cc-dubins')) $('cc-dubins').textContent = sol ? sol.word + ', ' + sol.length.toFixed(3) : '--';
    if ($('cc-overhead')) {
      if (ccSol && sol) {
        const diff = Math.max(0, ccSol.length - sol.length);
        const pct = sol.length > 1e-9 ? (100 * diff / sol.length) : 0;
        $('cc-overhead').textContent = '+' + diff.toFixed(3) + ' (+' + pct.toFixed(1) + '%)';
      } else {
        $('cc-overhead').textContent = '--';
      }
    }
    if ($('cc-peak-k')) $('cc-peak-k').textContent = ccSol ? ccSol.peakK.toFixed(3) + ' / ' + (1 / r).toFixed(3) : '--';
    renderCurvChart(r);
  }

  function update() {
    syncModeUi();
    const r = parseFloat($('radius').value);
    $('radius-val').textContent = r.toFixed(2);
    sol = PathToLine.solve(state.start, state.goal, r);
    if (isCC()) {
      const smax = parseFloat($('smax').value);
      if ($('smax-val')) $('smax-val').textContent = smax.toFixed(2);
      ccSol = PathToLine.solveClothoid(state.start, state.goal, r, smax);
    } else {
      ccSol = null;
    }
    render();
  }
  function resize() {
    const dpr = window.devicePixelRatio || 1, w = width();
    canvas.width = canvas.height = w * dpr; ctx.setTransform(dpr, 0, 0, dpr, 0, 0); render();
  }

  let drag = null;
  const at = (e) => { const b = canvas.getBoundingClientRect(), t = e.touches ? e.touches[0] : e; return { x: (t.clientX - b.left - width() / 2) / k(), y: (width() / 2 - t.clientY + b.top) / k() }; };
  const near = (a, b) => Math.hypot(a.x - b.x, a.y - b.y) < 0.4;
  function down(e) {
    const p = at(e);
    drag = null;
    for (const which of ['start', 'goal']) {
      if (near(p, handle(state[which]))) drag = { which, turn: true };
      else if (!drag && near(p, state[which])) drag = { which, turn: false };
    }
    if (drag) e.preventDefault();
  }
  function move(e) {
    if (!drag) return;
    e.preventDefault();
    const p = at(e), c = state[drag.which];
    if (drag.turn) c.th = Math.atan2(p.y - c.y, p.x - c.x);
    else { c.x = Math.max(-HALF, Math.min(HALF, p.x)); c.y = Math.max(-HALF, Math.min(HALF, p.y)); }
    update();
  }
  canvas.addEventListener('mousedown', down);
  window.addEventListener('mousemove', move);
  window.addEventListener('mouseup', () => { drag = null; });
  canvas.addEventListener('touchstart', down, { passive: false });
  window.addEventListener('touchmove', move, { passive: false });
  window.addEventListener('touchend', () => { drag = null; });
  window.addEventListener('resize', resize);
  $('radius').addEventListener('input', update);
  if ($('clothoid-mode')) $('clothoid-mode').addEventListener('change', update);
  if ($('smax')) $('smax').addEventListener('input', update);
  if ($('cc-show-dubins')) $('cc-show-dubins').addEventListener('change', render);
  $('reset-btn').addEventListener('click', () => {
    $('radius').value = $('radius').defaultValue;
    if ($('smax')) $('smax').value = $('smax').defaultValue;
    if ($('cc-show-dubins')) $('cc-show-dubins').checked = true;
    state = init();
    update();
  });

  update(); resize();

  const clampH = (v) => Math.max(-HALF, Math.min(HALF, v));
  (window.__dubinsShareProviders = window.__dubinsShareProviders || []).push({
    get: () => ({
      start: [state.start.x, state.start.y, state.start.th],
      goal: [state.goal.x, state.goal.y, state.goal.th],
    }),
    set: (p) => {
      let changed = false;
      if (Array.isArray(p.start) && p.start.length === 3 && p.start.every(Number.isFinite)) {
        state.start.x = clampH(p.start[0]);
        state.start.y = clampH(p.start[1]);
        state.start.th = p.start[2];
        changed = true;
      }
      if (Array.isArray(p.goal) && p.goal.length === 3 && p.goal.every(Number.isFinite)) {
        state.goal.x = clampH(p.goal[0]);
        state.goal.y = clampH(p.goal[1]);
        state.goal.th = p.goal[2];
        changed = true;
      }
      if (changed) update();
    },
  });
  if (window.DubinsShare && window.DubinsShare.sync) window.DubinsShare.sync();

  (window.__dubinsA11yMarkers = window.__dubinsA11yMarkers || []).push({
    canvas,
    getMarkers: () => [
      {
        id: 'start', label: 'Start pose', step: 0.25, rotStep: Math.PI / 18,
        screen: () => toScreen(state.start),
        pos: () => state.start,
        canRotate: true,
        move: (dx, dy) => {
          state.start.x = clampH(state.start.x + dx);
          state.start.y = clampH(state.start.y + dy);
          update();
        },
        rotate: (dth) => { state.start.th += dth; update(); },
      },
      {
        id: 'goal', label: 'Target line pose', step: 0.25, rotStep: Math.PI / 18,
        screen: () => toScreen(state.goal),
        pos: () => state.goal,
        canRotate: true,
        move: (dx, dy) => {
          state.goal.x = clampH(state.goal.x + dx);
          state.goal.y = clampH(state.goal.y + dy);
          update();
        },
        rotate: (dth) => { state.goal.th += dth; update(); },
      },
    ],
  });
  if (window.DubinsA11y && window.DubinsA11y.flush) window.DubinsA11y.flush();
})();
