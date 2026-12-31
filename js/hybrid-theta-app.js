// Visualizer for path planning with a limit on accumulated exposure.

(function () {
  const $ = (id) => document.getElementById(id);
  const HALF = 6, TAU = 2 * Math.PI;
  const canvas = $('canvas'), ctx = canvas.getContext('2d');
  const width = () => canvas.getBoundingClientRect().width;
  const k = () => width() / (2 * HALF);
  const toScreen = (p) => ({ x: width() / 2 + p.x * k(), y: width() / 2 - p.y * k() });
  const init = () => ({
    start: { x: -4.5, y: -0.5, th: 0 }, goal: { x: 4.5, y: 0.5, th: 0 },
    sources: [{ x: -1.5, y: 0, sigma: 0.9 }, { x: 1.5, y: 1.2, sigma: 0.8 }, { x: 1.8, y: -2, sigma: 0.7 }],
  });
  let state = init(), r = 1, budget = 1.5, result = null, shortest = null, drag = null;

  function line(pts, color, lw, dashed) {
    ctx.strokeStyle = color; ctx.lineWidth = lw; ctx.lineCap = 'round';
    ctx.setLineDash(dashed ? [6, 5] : []);
    ctx.beginPath();
    pts.forEach((q, i) => { const p = toScreen(q); if (i) ctx.lineTo(p.x, p.y); else ctx.moveTo(p.x, p.y); });
    ctx.stroke(); ctx.setLineDash([]);
  }

  function car(cfg, color, text) {
    const p = toScreen(cfg), len = 0.5 * k();
    ctx.save(); ctx.translate(p.x, p.y); ctx.rotate(-cfg.th); ctx.fillStyle = color; ctx.beginPath();
    ctx.moveTo(len, 0); ctx.lineTo(-len * 0.6, len * 0.45); ctx.lineTo(-len * 0.3, 0); ctx.lineTo(-len * 0.6, -len * 0.45);
    ctx.fill(); ctx.restore();
    ctx.fillStyle = color; ctx.font = '600 15px serif'; ctx.fillText(text, p.x + 10, p.y - 10);
  }

  const handle = (c) => ({ x: c.x + 0.9 * Math.cos(c.th), y: c.y + 0.9 * Math.sin(c.th) });
  function dot(p, color, radius) {
    const q = toScreen(p);
    ctx.fillStyle = color; ctx.beginPath(); ctx.arc(q.x, q.y, radius, 0, TAU); ctx.fill();
  }

  // Shading of the exposure rate from each source.
  function field() {
    for (const s of state.sources) {
      const p = toScreen(s), R = 3 * s.sigma * k(), g = ctx.createRadialGradient(p.x, p.y, 0, p.x, p.y, R);
      for (let i = 0; i <= 6; i++) g.addColorStop(i / 6, `rgba(116, 27, 71, ${(0.5 * Math.exp(-4.5 * (i / 6) ** 2)).toFixed(3)})`);
      ctx.fillStyle = g; ctx.beginPath(); ctx.arc(p.x, p.y, R, 0, TAU); ctx.fill();
      dot(s, '#741b47', 6);
    }
  }

  function render() {
    ctx.clearRect(0, 0, width(), width());
    for (let g = -HALF; g <= HALF; g++) {
      line([{ x: g, y: -HALF }, { x: g, y: HALF }], g ? '#dddddd' : '#888888', 1);
      line([{ x: -HALF, y: g }, { x: HALF, y: g }], g ? '#dddddd' : '#888888', 1);
    }
    field();
    if (shortest) line(DubinsCore.samplePath(state.start, shortest.word, shortest.tpq, r), '#555555', 1.8, true);
    if (result && result.found) {
      for (const s of result.segments) line(DubinsCore.samplePath(s.from, s.word, s.tpq, r), '#a4450f', 3);
    }
    car(state.start, '#0b5394', 'start'); car(state.goal, '#a4450f', 'goal');
    dot(handle(state.start), '#7a9cc0', 6); dot(handle(state.goal), '#c99a80', 6);
  }

  function update() {
    $('radius-val').textContent = r.toFixed(2);
    $('budget-val').textContent = budget.toFixed(2);
    shortest = HybridTheta.paths(state.start, state.goal, r)[0];
    const e = HybridTheta.exposure(state.start, shortest, r, state.sources, 0.02);
    result = HybridTheta.search(state.start, state.goal, r, state.sources, budget, $('select').value);
    $('len-out').textContent = result.found ? result.length.toFixed(3) + ' units' : 'no path found';
    $('exp-out').textContent = result.found ? result.exposure.toFixed(3) : '--';
    $('short-out').textContent = shortest.length.toFixed(3) + ' units';
    $('short-exp-out').textContent = e === Infinity ? 'leaves the square' : e.toFixed(3);
    $('count-out').textContent = result.expanded;
    render();
  }

  // The search runs after the pointer pauses, since it can take a moment.
  let timer = null;
  function schedule() {
    result = null; shortest = null; render();
    clearTimeout(timer);
    timer = setTimeout(update, 120);
  }

  function resize() {
    const dpr = window.devicePixelRatio || 1, w = width();
    canvas.width = canvas.height = w * dpr; ctx.setTransform(dpr, 0, 0, dpr, 0, 0); render();
  }

  const at = (e) => { const b = canvas.getBoundingClientRect(), t = e.touches ? e.touches[0] : e; return { x: (t.clientX - b.left - width() / 2) / k(), y: (width() / 2 - t.clientY + b.top) / k() }; };
  const near = (a, b) => Math.hypot(a.x - b.x, a.y - b.y) < 0.4;
  function down(e) {
    const p = at(e);
    for (const which of ['start', 'goal']) if (near(p, handle(state[which]))) drag = { item: state[which], turn: true };
    if (!drag) {
      const item = [state.start, state.goal, ...state.sources].find((q) => near(p, q));
      if (item) drag = { item };
    }
    if (drag) e.preventDefault();
  }
  function move(e) {
    if (!drag) return;
    e.preventDefault();
    const p = at(e), clamp = (z) => Math.max(-HALF, Math.min(HALF, z));
    if (drag.turn) drag.item.th = Math.atan2(p.y - drag.item.y, p.x - drag.item.x);
    else Object.assign(drag.item, { x: clamp(p.x), y: clamp(p.y) });
    schedule();
  }
  canvas.addEventListener('mousedown', down);
  window.addEventListener('mousemove', move);
  window.addEventListener('mouseup', () => { drag = null; });
  canvas.addEventListener('touchstart', down, { passive: false });
  window.addEventListener('touchmove', move, { passive: false });
  window.addEventListener('touchend', () => { drag = null; });
  window.addEventListener('resize', resize);

  function read() {
    r = parseFloat($('radius').value);
    budget = parseFloat($('budget').value);
  }
  ['radius', 'budget'].forEach((id) => $(id).addEventListener('input', () => { read(); $(id + '-val').textContent = parseFloat($(id).value).toFixed(2); schedule(); }));
  $('select').addEventListener('change', update);
  $('reset-btn').addEventListener('click', () => {
    ['radius', 'budget'].forEach((id) => { $(id).value = $(id).defaultValue; });
    $('select').value = 'label';
    state = init(); read(); update();
  });

  read(); resize(); update();

  const clampHT = (v) => Math.max(-HALF, Math.min(HALF, v));
  (window.__dubinsShareProviders = window.__dubinsShareProviders || []).push({
    get: () => ({
      start: [state.start.x, state.start.y, state.start.th],
      goal: [state.goal.x, state.goal.y, state.goal.th],
      src: state.sources.map((s) => [s.x, s.y, s.sigma]),
    }),
    set: (p) => {
      let changed = false;
      if (Array.isArray(p.start) && p.start.length === 3 && p.start.every(Number.isFinite)) {
        state.start.x = clampHT(p.start[0]);
        state.start.y = clampHT(p.start[1]);
        state.start.th = p.start[2];
        changed = true;
      }
      if (Array.isArray(p.goal) && p.goal.length === 3 && p.goal.every(Number.isFinite)) {
        state.goal.x = clampHT(p.goal[0]);
        state.goal.y = clampHT(p.goal[1]);
        state.goal.th = p.goal[2];
        changed = true;
      }
      if (typeof p.src === 'string' && p.src) {
        const parsed = [];
        for (const item of p.src.split(';')) {
          const a = item.split(',').map(Number);
          if (a.length === 3 && a.every(Number.isFinite)) {
            parsed.push({ x: clampHT(a[0]), y: clampHT(a[1]), sigma: Math.max(0.2, Math.min(3.0, a[2])) });
          }
        }
        if (parsed.length >= 1 && parsed.length <= 8) {
          state.sources = parsed;
          changed = true;
        }
      }
      if (changed) { clearTimeout(timer); update(); }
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
          state.start.x = clampHT(state.start.x + dx);
          state.start.y = clampHT(state.start.y + dy);
          clearTimeout(timer); update();
        },
        rotate: (dth) => { state.start.th += dth; clearTimeout(timer); update(); },
      },
      {
        id: 'goal', label: 'Goal pose', step: 0.25, rotStep: Math.PI / 18,
        screen: () => toScreen(state.goal), pos: () => state.goal, canRotate: true,
        move: (dx, dy) => {
          state.goal.x = clampHT(state.goal.x + dx);
          state.goal.y = clampHT(state.goal.y + dy);
          clearTimeout(timer); update();
        },
        rotate: (dth) => { state.goal.th += dth; clearTimeout(timer); update(); },
      },
      ...state.sources.slice(0, 6).map((s, i) => ({
        id: 'src-' + i, label: 'Exposure source ' + (i + 1), step: 0.25,
        screen: () => toScreen(state.sources[i]), pos: () => state.sources[i], canRotate: false,
        move: (dx, dy) => {
          if (!state.sources[i]) return;
          state.sources[i].x = clampHT(state.sources[i].x + dx);
          state.sources[i].y = clampHT(state.sources[i].y + dy);
          clearTimeout(timer); update();
        },
      })),
    ],
  });
  if (window.DubinsA11y && window.DubinsA11y.flush) window.DubinsA11y.flush();
})();
