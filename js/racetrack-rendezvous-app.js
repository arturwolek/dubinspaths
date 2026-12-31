// Visualizer for the rendezvous with a point moving on a racetrack.

(function () {
  const $ = (id) => document.getElementById(id);
  const TAU = 2 * Math.PI;
  let HALF = 7, mid = { x: 0, y: 0 };
  const canvas = $('canvas'), ctx = canvas.getContext('2d');
  const width = () => canvas.getBoundingClientRect().width;
  const k = () => width() / (2 * HALF);
  const toScreen = (p) => ({ x: width() / 2 + (p.x - mid.x) * k(), y: width() / 2 - (p.y - mid.y) * k() });
  const init = () => ({ start: { x: -4, y: -4.5, th: 0.5 }, center: { x: 1, y: 1.5 } });
  const home = () => { HALF = 7; mid = { x: 0, y: 0 }; };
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

  function render() {
    ctx.clearRect(0, 0, width(), width());
    for (let g = Math.ceil(mid.x - HALF); g <= mid.x + HALF; g++) line([{ x: g, y: mid.y - HALF }, { x: g, y: mid.y + HALF }], g ? '#dddddd' : '#888888', 1);
    for (let g = Math.ceil(mid.y - HALF); g <= mid.y + HALF; g++) line([{ x: mid.x - HALF, y: g }, { x: mid.x + HALF, y: g }], g ? '#dddddd' : '#888888', 1);
    const lap = Racetrack.lap(state);
    line(Array.from({ length: 241 }, (_, i) => Racetrack.pose(state, i * lap / 240)), '#2e6b30', 2);
    mark(state.center, '#2e6b30', 'center');
    mark(Racetrack.pointPose(state, 0), '#2e6b30', 'initial point');
    if (sol) {
      line(path, '#a4450f', 3);
      mark(sol.end, '#a4450f', 'rendezvous');
      const i = sol.t > 0 ? Math.min(path.length - 1, Math.floor(clock / sol.t * (path.length - 1))) : 0;
      const moving = Racetrack.pointPose(state, Math.min(clock, sol.t));
      mark({ x: moving.x, y: moving.y }, '#2e6b30');
      mark(path[i], '#0b5394');
    }
    mark(state.start, '#0b5394', 'start');
    mark(handle(), '#7a9cc0');
    $('word-out').textContent = sol ? sol.word : 'none found within the time limit';
    $('len-out').textContent = sol ? sol.t.toFixed(3) : '--';
    $('sep-out').textContent = Racetrack.separated(state.start, state, state.r) ? 'holds (optimal path)' : 'does not hold (feasible path only)';
  }

  function update() {
    sol = Racetrack.solve(state.start, state, state.r);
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
    document.querySelectorAll('input[type=range]').forEach((s) => {
      const value = parseFloat(s.value);
      if (s.dataset.key) state[s.dataset.key] = value;
      $(s.id + '-val').textContent = Number.isInteger(value) ? String(value) : value.toFixed(2);
    });
    state.dir = Number($('direction').value);
    state.rot = parseFloat($('rotation').value) * Math.PI / 180;
    state.s0 = parseFloat($('phase').value) / 100 * Racetrack.lap(state);
  }

  function resize() {
    const dpr = window.devicePixelRatio || 1, w = width();
    canvas.width = canvas.height = w * dpr; ctx.setTransform(dpr, 0, 0, dpr, 0, 0); render();
  }

  let drag = null;
  const at = (e) => { const b = canvas.getBoundingClientRect(), t = e.touches ? e.touches[0] : e; return { x: mid.x + (t.clientX - b.left - width() / 2) / k(), y: mid.y + (width() / 2 - t.clientY + b.top) / k() }; };
  const near = (a, b) => Math.hypot(a.x - b.x, a.y - b.y) < 0.4;
  function down(e) {
    const p = at(e);
    drag = near(p, handle()) ? 'turn' : near(p, state.start) ? 'start' : near(p, state.center) ? 'center' : null;
    if (drag) e.preventDefault();
  }
  function move(e) {
    if (!drag) return;
    e.preventDefault();
    const p = at(e), x = Math.max(mid.x - HALF, Math.min(mid.x + HALF, p.x)), y = Math.max(mid.y - HALF, Math.min(mid.y + HALF, p.y));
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
    $('direction').value = '1'; home(); Object.assign(state, init()); readInputs(); update();
  });
  // Case studies of Manyam and Casbeer (2020): endpoints A and B, track radius 2.5, turn radius 1,
  // start at the origin heading along x. The initial arc position of the target is read from the figures.
  function paper(A, B, v, s0, view) {
    const ell = Math.hypot(B[0] - A[0], B[1] - A[1]), rot = Math.atan2(B[1] - A[1], B[0] - A[0]);
    const vals = { radius: 1, straight: ell, rho: 2.5, speed: v, rotation: rot * 180 / Math.PI };
    Object.entries(vals).forEach(([id, x]) => { $(id).step = 'any'; $(id).max = Math.max(+$(id).max, x); $(id).min = Math.min(+$(id).min, x); $(id).value = x; });
    $('direction').value = '1';
    Object.assign(state, { start: { x: 0, y: 0, th: 0 }, center: { x: (A[0] + B[0]) / 2 - 2.5 * Math.sin(rot), y: (A[1] + B[1]) / 2 + 2.5 * Math.cos(rot) } });
    $('phase').step = 'any'; $('phase').value = 100 * s0 / (2 * ell + 5 * Math.PI);
    HALF = view[2]; mid = { x: view[0], y: view[1] };
    readInputs(); update();
  }
  $('paper1-btn').addEventListener('click', () => paper([3.5, 3.25], [9.5, 5.25], 1.4, 5, [5, 4.5, 9]));
  $('paper2-btn').addEventListener('click', () => paper([-2, -8], [-7, -6], 0.9, 23, [-4, -6, 9]));

  state = init(); readInputs(); update(); resize(); requestAnimationFrame(frame);

  const clampH = (v) => Math.max(-14, Math.min(14, v));
  (window.__dubinsShareProviders = window.__dubinsShareProviders || []).push({
    get: () => ({
      start: [state.start.x, state.start.y, state.start.th],
      ctr: [state.center.x, state.center.y],
    }),
    set: (p) => {
      let changed = false;
      if (Array.isArray(p.start) && p.start.length === 3 && p.start.every(Number.isFinite)) {
        state.start.x = clampH(p.start[0]);
        state.start.y = clampH(p.start[1]);
        state.start.th = p.start[2];
        changed = true;
      }
      if (typeof p.ctr === 'string' && p.ctr) {
        const nums = p.ctr.split(',').map(Number);
        if (nums.length === 2 && nums.every(Number.isFinite)) {
          state.center.x = clampH(nums[0]);
          state.center.y = clampH(nums[1]);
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
        id: 'center', label: 'Racetrack center', step: 0.25,
        screen: () => toScreen(state.center),
        pos: () => state.center,
        canRotate: false,
        move: (dx, dy) => {
          state.center.x = clampH(state.center.x + dx);
          state.center.y = clampH(state.center.y + dy);
          update();
        },
      },
    ],
  });
  if (window.DubinsA11y && window.DubinsA11y.flush) window.DubinsA11y.flush();
})();
