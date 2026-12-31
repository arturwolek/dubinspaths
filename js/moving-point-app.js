// Visualizer for the rendezvous with a point moving on a circle.

(function () {
  const $ = (id) => document.getElementById(id);
  const HALF = 6, TAU = 2 * Math.PI;
  const canvas = $('canvas'), ctx = canvas.getContext('2d');
  const width = () => canvas.getBoundingClientRect().width;
  const k = () => width() / (2 * HALF);
  const toScreen = (p) => ({ x: width() / 2 + p.x * k(), y: width() / 2 - p.y * k() });
  const init = () => ({ start: { x: -4, y: -2.5, th: 0.5 }, circle: { x: 1.5, y: 0.5 }, a0: 0 });
  let state, sol = null, path = [], clock = 0, last = null;

  function line(pts, color, lw) {
    ctx.strokeStyle = color; ctx.lineWidth = lw; ctx.lineCap = 'round'; ctx.beginPath();
    pts.forEach((q, i) => { const p = toScreen(q); if (i) ctx.lineTo(p.x, p.y); else ctx.moveTo(p.x, p.y); });
    ctx.stroke();
  }

  function mark(cfg, color, text) {
    const p = toScreen(cfg), len = 0.45 * k();
    ctx.save(); ctx.translate(p.x, p.y); ctx.rotate(-(cfg.th || 0)); ctx.fillStyle = color; ctx.beginPath();
    if (cfg.th === undefined) ctx.arc(0, 0, 7, 0, TAU);
    else { ctx.moveTo(len, 0); ctx.lineTo(-len * 0.6, len * 0.45); ctx.lineTo(-len * 0.3, 0); ctx.lineTo(-len * 0.6, -len * 0.45); }
    ctx.fill(); ctx.restore();
    if (text) { ctx.fillStyle = color; ctx.font = '600 15px serif'; ctx.fillText(text, p.x + 10, p.y - 10); }
  }

  const handle = () => ({ x: state.start.x + 0.9 * Math.cos(state.start.th), y: state.start.y + 0.9 * Math.sin(state.start.th) });
  const first = () => MovingPoint.pose(state, 0);

  function render() {
    ctx.clearRect(0, 0, width(), width());
    for (let g = -HALF; g <= HALF; g++) {
      line([{ x: g, y: -HALF }, { x: g, y: HALF }], g ? '#dddddd' : '#888888', 1);
      line([{ x: -HALF, y: g }, { x: HALF, y: g }], g ? '#dddddd' : '#888888', 1);
    }
    line(Array.from({ length: 121 }, (_, i) => ({ x: state.circle.x + state.rho * Math.cos(i * TAU / 120), y: state.circle.y + state.rho * Math.sin(i * TAU / 120) })), '#2e6b30', 2);
    mark(state.circle, '#2e6b30', 'center');
    mark(first(), '#2e6b30', 'point at t = 0');
    if (sol) {
      line(path, '#a4450f', 3);
      mark(sol.end, '#a4450f', 'rendezvous');
      const i = sol.t > 0 ? Math.min(path.length - 1, Math.floor(clock / sol.t * (path.length - 1))) : 0;
      const moving = MovingPoint.pose(state, Math.min(clock, sol.t));
      mark({ x: moving.x, y: moving.y }, '#2e6b30');
      const q = path[i];
      mark({ x: q.x, y: q.y, th: q.th !== undefined ? q.th : state.start.th }, '#0b5394');
    }
    mark(state.start, '#0b5394', 'start');
    mark(handle(), '#7a9cc0');
    $('word-out').textContent = sol ? sol.word : 'none found before \\(t = 80\\)';
    $('len-out').textContent = sol ? sol.t.toFixed(3) : '--';
    $('sep-out').textContent = MovingPoint.separated(state.start, state, state.r)
      ? 'holds (optimal path)' : 'does not hold (feasible path only)';
  }

  function update() {
    sol = MovingPoint.solve(state.start, state, state.r);
    path = sol ? DubinsCore.samplePath(state.start, sol.word, sol.tpq, state.r, 0.05) : [];
    clock = 0; render();
  }

  function frame(now) {
    if (sol && last !== null && $('animate').checked) {
      clock += Math.min(0.05, (now - last) / 1000) * 2;
      if (clock > sol.t + 1.5) clock = 0;
      render();
    }
    last = now; requestAnimationFrame(frame);
  }

  function readInputs() {
    document.querySelectorAll('input[data-key]').forEach((s) => { state[s.dataset.key] = parseFloat(s.value); $(s.id + '-val').textContent = parseFloat(s.value).toFixed(2); });
    state.dir = Number($('direction').value);
    state.a0 = parseFloat($('phase').value) * Math.PI / 180; if ($('phase-val')) $('phase-val').textContent = Math.round(parseFloat($('phase').value)) + ' deg';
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
    drag = near(p, handle()) ? 'turn' : near(p, state.start) ? 'start' : near(p, state.circle) ? 'circle' : null;
    if (drag) e.preventDefault();
  }
  function move(e) {
    if (!drag) return;
    e.preventDefault();
    const p = at(e), x = Math.max(-HALF, Math.min(HALF, p.x)), y = Math.max(-HALF, Math.min(HALF, p.y));
    if (drag === 'turn') state.start.th = Math.atan2(p.y - state.start.y, p.x - state.start.x);
    else Object.assign(state[drag], { x, y });
    update();
  }
  canvas.addEventListener('mousedown', down);
  window.addEventListener('mousemove', move);
  window.addEventListener('mouseup', () => { drag = null; });
  canvas.addEventListener('touchstart', down, { passive: false });
  window.addEventListener('touchmove', move, { passive: false });
  window.addEventListener('touchend', () => { drag = null; });
  window.addEventListener('resize', resize);
  document.querySelectorAll('.controls input[type=range], .controls select').forEach((c) => c.addEventListener('input', () => { readInputs(); update(); }));
  $('reset-btn').addEventListener('click', () => {
    document.querySelectorAll('input[type=range]').forEach((s) => { s.value = s.defaultValue; });
    $('direction').value = '1'; Object.assign(state, init()); readInputs(); update();
  });
  // Test scenario of Manyam et al. (2019), Fig. 7.
  $('paper-btn').addEventListener('click', () => {
    const set = { radius: 1, rho: 1, speed: 1.2, phase: 180 };
    Object.entries(set).forEach(([id, v]) => { $(id).value = v; });
    $('direction').value = '1';
    Object.assign(state, { start: { x: 0, y: 0, th: 0 }, circle: { x: -4, y: 3 } });
    readInputs(); update();
  });

  state = init(); readInputs(); update(); resize(); requestAnimationFrame(frame);

  const clampMP = (v) => Math.max(-HALF, Math.min(HALF, v));
  (window.__dubinsShareProviders = window.__dubinsShareProviders || []).push({
    get: () => ({
      start: [state.start.x, state.start.y, state.start.th],
      circ: [state.circle.x, state.circle.y],
    }),
    set: (p) => {
      let changed = false;
      if (Array.isArray(p.start) && p.start.length === 3 && p.start.every(Number.isFinite)) {
        state.start.x = clampMP(p.start[0]);
        state.start.y = clampMP(p.start[1]);
        state.start.th = p.start[2];
        changed = true;
      }
      if (typeof p.circ === 'string' && p.circ) {
        const c = p.circ.split(',').map(Number);
        if (c.length === 2 && c.every(Number.isFinite)) {
          state.circle.x = clampMP(c[0]);
          state.circle.y = clampMP(c[1]);
          changed = true;
        }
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
        screen: () => toScreen(state.start), pos: () => state.start, canRotate: true,
        move: (dx, dy) => {
          state.start.x = clampMP(state.start.x + dx);
          state.start.y = clampMP(state.start.y + dy);
          update();
        },
        rotate: (dth) => { state.start.th += dth; update(); },
      },
      {
        id: 'circle', label: 'Orbit center', step: 0.25,
        screen: () => toScreen(state.circle), pos: () => state.circle, canRotate: false,
        move: (dx, dy) => {
          state.circle.x = clampMP(state.circle.x + dx);
          state.circle.y = clampMP(state.circle.y + dy);
          update();
        },
      },
    ],
  });
  if (window.DubinsA11y && window.DubinsA11y.flush) window.DubinsA11y.flush();
})();
