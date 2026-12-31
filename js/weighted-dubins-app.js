// Visualizer for the weighted Markov-Dubins problem.

(function () {
  const $ = (id) => document.getElementById(id);
  const HALF = 5, TAU = 2 * Math.PI;
  const canvas = $('canvas'), ctx = canvas.getContext('2d');
  const width = () => canvas.getBoundingClientRect().width;
  // View window (world center and half width), fitted to the drawn paths.
  let view = { cx: 0, cy: 0, half: HALF };
  const k = () => width() / (2 * view.half);
  const toScreen = (p) => ({ x: width() / 2 + (p.x - view.cx) * k(), y: width() / 2 - (p.y - view.cy) * k() });
  const init = () => ({ start: { x: -2, y: 0, th: Math.PI / 2 }, goal: { x: 2, y: 0, th: Math.PI / 2 } });
  const paperExample = () => ({ start: { x: 0, y: 0, th: 0 }, goal: { x: 0, y: 0, th: Math.PI } });
  const SLIDERS = ['rl', 'rr', 'mul', 'mur'];
  const val = (id) => parseFloat($(id).value);
  let drag = null, state = init(), sol = null, plain = null, plainCost = 0;

  function stroke(pts, color, lw, dash) {
    ctx.strokeStyle = color; ctx.lineWidth = lw; ctx.setLineDash(dash || []); ctx.beginPath();
    pts.forEach((q, i) => { const p = toScreen(q); if (i) ctx.lineTo(p.x, p.y); else ctx.moveTo(p.x, p.y); });
    ctx.stroke(); ctx.setLineDash([]);
  }
  // Points along a path, sampled segment by segment.
  function sample(p0, segs) {
    const pts = [p0];
    let p = p0;
    for (const [kind, v] of segs) {
      const n = kind === 'S' ? 1 : Math.ceil(v / 0.03);
      for (let i = 1; i <= n; i++) pts.push(WeightedDubins.advance(p, kind, v * i / n, val('rl'), val('rr')));
      p = pts[pts.length - 1];
    }
    return pts;
  }
  function arrow(cfg, color, text, dy) {
    const p = toScreen(cfg), len = Math.min(0.45 * k(), 20);
    ctx.save(); ctx.translate(p.x, p.y); ctx.rotate(-cfg.th); ctx.fillStyle = color; ctx.beginPath();
    ctx.moveTo(len, 0); ctx.lineTo(-len * 0.6, len * 0.45); ctx.lineTo(-len * 0.3, 0); ctx.lineTo(-len * 0.6, -len * 0.45);
    ctx.fill(); ctx.restore();
    const w = width();
    ctx.fillStyle = color; ctx.font = '600 15px serif';
    const tw = ctx.measureText(text).width;
    const tx = Math.max(6, Math.min(p.x + 16, w - tw - 6));
    let ty = p.y + (tx < p.x + 12 && dy > 0 ? Math.max(dy, 24) : dy);
    if (ty < 16) ty = Math.min(w - 6, p.y + 24);
    else if (ty > w - 6) ty = Math.max(16, p.y - 12);
    ctx.fillText(text, tx, ty);
  }
  const handle = (c) => ({ x: c.x + 0.9 * Math.cos(c.th), y: c.y + 0.9 * Math.sin(c.th) });
  function dot(q) { const p = toScreen(q); ctx.fillStyle = '#999999'; ctx.beginPath(); ctx.arc(p.x, p.y, 6, 0, TAU); ctx.fill(); }
  const describe = (segs) => segs.map(([kind, v]) =>
    kind + ' ' + (kind === 'S' ? v.toFixed(2) : '\\(' + (v * 180 / Math.PI).toFixed(1) + '^\\circ\\)')).join(', ');

  function render() {
    ctx.clearRect(0, 0, width(), width());
    const G = 2 * HALF;
    for (let g = -G; g <= G; g++) {
      stroke([{ x: g, y: -G }, { x: g, y: G }], g ? '#dddddd' : '#888888', 1);
      stroke([{ x: -G, y: g }, { x: G, y: g }], g ? '#dddddd' : '#888888', 1);
    }
    if (sol) stroke(sample(state.start, sol.segs), '#a4450f', 4.5);
    if (plain) stroke(sample(state.start, plain.segs), '#333333', 2, [7, 6]);
    arrow(state.goal, '#2e6b30', 'goal', 18);
    arrow(state.start, '#0b5394', 'start', -10);
    dot(handle(state.start)); dot(handle(state.goal));
    legend([['least cost', '#a4450f', 4.5, []], ['least length', '#333333', 2, [7, 6]]]);
    $('word-out').textContent = sol ? sol.word : '--';
    $('segs-out').textContent = sol ? describe(sol.segs) : '--';
    $('len-out').textContent = sol ? sol.length.toFixed(3) : '--';
    $('cost-out').textContent = sol ? sol.cost.toFixed(3) : '--';
    $('plain-out').textContent = plain ? plain.word + ', cost ' + plainCost.toFixed(3) : '--';
  }

  function legend(rows) {
    ctx.font = '14px serif'; ctx.fillStyle = 'rgba(250,248,242,0.9)';
    ctx.fillRect(8, 8, 128, 10 + 20 * rows.length);
    rows.forEach(([text, color, lw, dash], i) => {
      const y = 22 + 20 * i;
      ctx.strokeStyle = color; ctx.lineWidth = lw; ctx.setLineDash(dash);
      ctx.beginPath(); ctx.moveTo(16, y); ctx.lineTo(44, y); ctx.stroke(); ctx.setLineDash([]);
      ctx.fillStyle = '#1c1c1c'; ctx.fillText(text, 52, y + 5);
    });
  }
  // The view is held fixed while a marker is dragged.
  function fitView() {
    const pts = [state.start, state.goal, handle(state.start), handle(state.goal)];
    for (const s of [sol, plain]) if (s) pts.push(...sample(state.start, s.segs));
    const xs = pts.map((p) => p.x), ys = pts.map((p) => p.y);
    const lx = Math.min(...xs), hx = Math.max(...xs), ly = Math.min(...ys), hy = Math.max(...ys);
    view = { cx: (lx + hx) / 2, cy: (ly + hy) / 2, half: Math.max(1.6, 0.58 * Math.max(hx - lx, hy - ly) + 0.3) };
  }

  function update() {
    const [rl, rr, mul, mur] = SLIDERS.map(val);
    SLIDERS.forEach((id) => { $(id + '-val').textContent = val(id).toFixed(2); });
    sol = WeightedDubins.solve(state.start, state.goal, rl, rr, mul, mur);
    // Path of least length, then its cost under the current penalties.
    plain = WeightedDubins.solve(state.start, state.goal, rl, rr, 0, 0);
    plainCost = plain ? plain.segs.reduce((c, [kind, v]) =>
      c + v * (kind === 'L' ? rl + mul : kind === 'R' ? rr + mur : 1), 0) : 0;
    if (!drag) fitView();
    render();
  }
  function resize() {
    const dpr = window.devicePixelRatio || 1, w = width();
    canvas.width = canvas.height = w * dpr; ctx.setTransform(dpr, 0, 0, dpr, 0, 0); render();
  }

  const at = (e) => { const b = canvas.getBoundingClientRect(), t = e.touches ? e.touches[0] : e; return { x: view.cx + (t.clientX - b.left - width() / 2) / k(), y: view.cy + (width() / 2 - t.clientY + b.top) / k() }; };
  const near = (a, b) => Math.hypot(a.x - b.x, a.y - b.y) < 0.08 * view.half;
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
  const release = () => { if (drag) { drag = null; update(); } };
  window.addEventListener('mouseup', release);
  canvas.addEventListener('touchstart', down, { passive: false });
  window.addEventListener('touchmove', move, { passive: false });
  window.addEventListener('touchend', release);
  window.addEventListener('resize', resize);
  SLIDERS.forEach((id) => $(id).addEventListener('input', update));
  $('reset-btn').addEventListener('click', () => {
    SLIDERS.forEach((id) => { $(id).value = $(id).defaultValue; });
    state = init(); update();
  });
  $('paper-btn').addEventListener('click', () => {
    SLIDERS.forEach((id) => { $(id).value = 1; });
    state = paperExample(); update();
  });

  update(); resize();

  (window.__dubinsShareProviders = window.__dubinsShareProviders || []).push({
    get: () => ({
      start: [state.start.x, state.start.y, state.start.th],
      goal: [state.goal.x, state.goal.y, state.goal.th],
    }),
    set: (p) => {
      let changed = false;
      const clamp = (v) => Math.max(-HALF, Math.min(HALF, v));
      if (Array.isArray(p.start) && p.start.length === 3 && p.start.every(Number.isFinite)) {
        state.start = { x: clamp(p.start[0]), y: clamp(p.start[1]), th: p.start[2] };
        changed = true;
      }
      if (Array.isArray(p.goal) && p.goal.length === 3 && p.goal.every(Number.isFinite)) {
        state.goal = { x: clamp(p.goal[0]), y: clamp(p.goal[1]), th: p.goal[2] };
        changed = true;
      }
      if (changed) update();
    },
  });
  if (window.DubinsShare && window.DubinsShare.sync) window.DubinsShare.sync();

  (window.__dubinsA11yMarkers = window.__dubinsA11yMarkers || []).push({
    canvas,
    getMarkers: () => ['start', 'goal'].map((which) => ({
      id: which,
      label: which === 'start' ? 'Start pose' : 'Goal pose',
      step: 0.3,
      canRotate: true,
      screen: () => toScreen(state[which]),
      pos: () => ({ x: state[which].x, y: state[which].y, th: state[which].th }),
      move: (dx, dy) => {
        state[which].x = Math.max(-HALF, Math.min(HALF, state[which].x + dx));
        state[which].y = Math.max(-HALF, Math.min(HALF, state[which].y + dy));
        update();
      },
      rotate: (dth) => { state[which].th += dth; update(); },
    })),
  });
  if (window.DubinsA11y && window.DubinsA11y.flush) window.DubinsA11y.flush();
})();
