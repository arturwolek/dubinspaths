// Page interface for the tangent graph among circular obstacles.
(function () {
  const $ = (id) => document.getElementById(id);
  const canvas = $('canvas'), ctx = canvas.getContext('2d');
  const HALF = 6;

  const defaults = () => ({
    start: { x: -4.5, y: -3.5, th: 0 },
    goal: { x: 4.5, y: 3.5, th: 0 },
    obstacles: [[-1.8, -1.4], [1, 0.8], [2.4, -2.4], [-2.6, 2.4], [0, -4.4], [4.4, 0.4]].map(([x, y]) => ({ x, y })),
  });
  let scene = defaults(), selected = null, result = null;
  const MAX = 10;

  const radius = () => parseFloat($('radius').value);

  // The obstacles are disks of radius r that must not overlap. The obstacle
  // given as fixed stays where it is and the others are moved away from it.
  function separate(fixed) {
    const gap = 2 * radius() + 1e-3, list = scene.obstacles;
    for (let pass = 0; pass < 200; pass++) {
      let moved = false;
      for (let i = 0; i < list.length; i++) {
        for (let j = i + 1; j < list.length; j++) {
          const a = list[i], b = list[j], d = Math.hypot(b.x - a.x, b.y - a.y);
          if (d >= gap - 1e-9) continue;
          const ux = d > 1e-9 ? (b.x - a.x) / d : 1, uy = d > 1e-9 ? (b.y - a.y) / d : 0, m = gap - d;
          const wa = a === fixed ? 0 : b === fixed ? 1 : 0.5;
          a.x -= wa * m * ux; a.y -= wa * m * uy;
          b.x += (1 - wa) * m * ux; b.y += (1 - wa) * m * uy;
          moved = true;
        }
      }
      if (!moved) break;
    }
  }
  const usable = (p) => scene.obstacles.every((o) => Math.hypot(p.x - o.x, p.y - o.y) >= radius() - 1e-9);

  function replan() {
    result = TangentGraph.plan(scene.start, scene.goal, scene.obstacles, radius());
    draw();
  }

  // ---------- drawing ----------
  const scale = () => canvas.getBoundingClientRect().width / (2 * HALF);
  const toScreen = (x, y) => ({ x: (x + HALF) * scale(), y: (HALF - y) * scale() });
  const cssVar = (name) => getComputedStyle(document.documentElement).getPropertyValue(name).trim();

  function line(pts, color, width, alpha = 1) {
    ctx.strokeStyle = color; ctx.lineWidth = width; ctx.globalAlpha = alpha;
    ctx.lineJoin = 'round'; ctx.lineCap = 'round';
    ctx.beginPath();
    pts.forEach((p, i) => {
      const q = toScreen(p.x, p.y);
      if (i) ctx.lineTo(q.x, q.y); else ctx.moveTo(q.x, q.y);
    });
    ctx.stroke(); ctx.globalAlpha = 1;
  }

  function disc(x, y, rad, fill, alpha) {
    const q = toScreen(x, y);
    ctx.beginPath(); ctx.arc(q.x, q.y, rad * scale(), 0, 2 * Math.PI);
    ctx.fillStyle = fill; ctx.globalAlpha = alpha; ctx.fill(); ctx.globalAlpha = 1;
  }

  function drawCar(cfg, color, label) {
    const p = toScreen(cfg.x, cfg.y), len = 0.55 * scale();
    ctx.save(); ctx.translate(p.x, p.y); ctx.rotate(-cfg.th);
    ctx.fillStyle = color; ctx.beginPath();
    ctx.moveTo(len, 0); ctx.lineTo(-len * 0.6, len * 0.42); ctx.lineTo(-len * 0.3, 0); ctx.lineTo(-len * 0.6, -len * 0.42);
    ctx.closePath(); ctx.fill(); ctx.restore();
    const h = { x: p.x + 0.95 * scale() * Math.cos(cfg.th), y: p.y - 0.95 * scale() * Math.sin(cfg.th) };
    ctx.beginPath(); ctx.arc(h.x, h.y, 6, 0, 2 * Math.PI);
    ctx.fillStyle = color; ctx.globalAlpha = 0.55; ctx.fill(); ctx.globalAlpha = 1;
    ctx.fillStyle = cssVar('--ink'); ctx.font = '600 15px serif';
    ctx.fillText(label, p.x + 10, p.y - 10);
    cfg._screen = p; cfg._handle = h;
  }

  function draw() {
    const w = canvas.getBoundingClientRect().width;
    ctx.clearRect(0, 0, w, w);
    for (let g = -HALF; g <= HALF; g++) {
      const color = g === 0 ? cssVar('--ink-faint') : cssVar('--panel-border');
      line([{ x: g, y: -HALF }, { x: g, y: HALF }], color, 1);
      line([{ x: -HALF, y: g }, { x: HALF, y: g }], color, 1);
    }
    scene.obstacles.forEach((o) => disc(o.x, o.y, radius(), o === selected ? '#555555' : '#888888', 0.6));

    ctx.setLineDash([4, 4]); ctx.strokeStyle = cssVar('--ink-faint'); ctx.lineWidth = 1;
    [scene.start, scene.goal].forEach((cfg) => [1, -1].forEach((s) => {
      const r = radius(), q = toScreen(cfg.x - s * r * Math.sin(cfg.th), cfg.y + s * r * Math.cos(cfg.th));
      ctx.beginPath(); ctx.arc(q.x, q.y, r * scale(), 0, 2 * Math.PI); ctx.stroke();
    }));
    ctx.setLineDash([]);

    if ($('show-graph').checked) {
      result.edges.forEach((e) => line(TangentGraph.samplePath(e.segs, 0.15, radius()), cssVar('--accent2'), 1, 0.2));
    }
    const path = result.path;
    if (path) line(TangentGraph.samplePath(path.segs, 0.04, radius()), cssVar('--accent'), 3.5);
    drawCar(scene.start, cssVar('--accent2'), 'start');
    drawCar(scene.goal, cssVar('--accent'), 'goal');

    const blocked = !usable(scene.start) || !usable(scene.goal);
    $('word-out').textContent = path ? path.segs.map((g) => g.type).join(' ') : 'none';
    $('len-out').textContent = path ? path.len.toFixed(2) + ' length units' : (blocked ? 'start or goal is inside an obstacle' : 'no path');
    $('graph-out').textContent = result.nodes + ' nodes, ' + (result.pairs || 0) + ' paired free circles';
  }

  // ---------- dragging ----------
  let drag = null;
  function pointer(evt) {
    const rect = canvas.getBoundingClientRect(), t = evt.touches ? evt.touches[0] : evt;
    return { x: t.clientX - rect.left, y: t.clientY - rect.top };
  }
  const toWorld = (pt) => ({ x: pt.x / scale() - HALF, y: HALF - pt.y / scale() });
  const obstacleAt = (w) => [...scene.obstacles].reverse().find((o) => Math.hypot(w.x - o.x, w.y - o.y) <= radius());

  function select(o) {
    selected = o || null;
    $('remove-btn').disabled = !selected;
  }

  function onDown(evt) {
    const pt = pointer(evt), w = toWorld(pt);
    const near = (q, d) => Math.hypot(pt.x - q.x, pt.y - q.y) < d;
    for (const which of ['start', 'goal']) {
      if (near(scene[which]._handle, 12)) drag = { which, mode: 'rotate' };
      else if (near(scene[which]._screen, 0.6 * scale())) drag = { which, mode: 'move' };
      if (drag) break;
    }
    if (!drag) {
      const o = obstacleAt(w);
      select(o);
      if (o) drag = { mode: 'obstacle', o, dx: o.x - w.x, dy: o.y - w.y };
      draw();
    }
    if (drag) evt.preventDefault();
  }
  function onMove(evt) {
    if (!drag) return;
    evt.preventDefault();
    const w = toWorld(pointer(evt));
    const clamp = (v) => Math.max(-HALF, Math.min(HALF, v));
    if (drag.mode === 'obstacle') {
      drag.o.x = clamp(w.x + drag.dx); drag.o.y = clamp(w.y + drag.dy);
      separate(drag.o);
    } else {
      const cfg = scene[drag.which];
      if (drag.mode === 'move') { cfg.x = clamp(w.x); cfg.y = clamp(w.y); } else cfg.th = Math.atan2(w.y - cfg.y, w.x - cfg.x);
    }
    replan();
  }
  const onUp = () => { drag = null; };

  canvas.addEventListener('mousedown', onDown);
  window.addEventListener('mousemove', onMove);
  window.addEventListener('mouseup', onUp);
  canvas.addEventListener('touchstart', onDown, { passive: false });
  window.addEventListener('touchmove', onMove, { passive: false });
  window.addEventListener('touchend', onUp);

  // ---------- controls ----------
  function update() {
    $('radius-val').textContent = radius().toFixed(2);
    separate(null);
    $('add-btn').disabled = scene.obstacles.length >= MAX;
    replan();
  }
  $('radius').addEventListener('input', update);
  $('show-graph').addEventListener('change', draw);
  // A new obstacle is placed where it is farthest from the others.
  $('add-btn').addEventListener('click', () => {
    let best = null;
    for (let x = -5; x <= 5; x++) {
      for (let y = -5; y <= 5; y++) {
        const d = Math.min(...[...scene.obstacles, scene.start, scene.goal].map((p) => Math.hypot(p.x - x, p.y - y)));
        if (!best || d > best.d) best = { x, y, d };
      }
    }
    const o = { x: best.x, y: best.y };
    scene.obstacles.push(o); select(o); update();
  });
  $('remove-btn').addEventListener('click', () => {
    scene.obstacles = scene.obstacles.filter((o) => o !== selected);
    select(null); update();
  });
  $('reset-btn').addEventListener('click', () => {
    scene = defaults(); select(null);
    $('radius').value = $('radius').defaultValue;
    update();
  });

  function resize() {
    const w = canvas.getBoundingClientRect().width, dpr = window.devicePixelRatio || 1;
    canvas.width = w * dpr; canvas.height = w * dpr;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    if (result) draw();
  }
  window.addEventListener('resize', resize);
  resize(); update();

  (window.__dubinsShareProviders = window.__dubinsShareProviders || []).push({
    get: () => ({
      start: [scene.start.x, scene.start.y, scene.start.th],
      goal: [scene.goal.x, scene.goal.y, scene.goal.th],
      obs: scene.obstacles.length ? scene.obstacles.map((o) => [o.x, o.y]) : 'none',
    }),
    set: (p, params) => {
      let changed = false;
      const clamp = (v) => Math.max(-HALF, Math.min(HALF, v));
      if (Array.isArray(p.start) && p.start.length === 3 && p.start.every(Number.isFinite)) {
        scene.start = { x: clamp(p.start[0]), y: clamp(p.start[1]), th: p.start[2] };
        changed = true;
      }
      if (Array.isArray(p.goal) && p.goal.length === 3 && p.goal.every(Number.isFinite)) {
        scene.goal = { x: clamp(p.goal[0]), y: clamp(p.goal[1]), th: p.goal[2] };
        changed = true;
      }
      const rawObs = params ? params.get('obs') : null;
      if (rawObs === 'none') {
        scene.obstacles = [];
        select(null);
        changed = true;
      } else if (Array.isArray(p.obs) && p.obs.length) {
        scene.obstacles = p.obs.slice(0, MAX).map(([x, y]) => ({ x: clamp(x), y: clamp(y) }));
        select(null);
        changed = true;
      }
      if (changed) update();
    },
  });
  if (window.DubinsShare && window.DubinsShare.sync) window.DubinsShare.sync();

  (window.__dubinsA11yMarkers = window.__dubinsA11yMarkers || []).push({
    canvas,
    getMarkers: () => {
      const clamp = (v) => Math.max(-HALF, Math.min(HALF, v));
      const list = ['start', 'goal'].map((which) => ({
        id: which,
        label: which === 'start' ? 'Start pose' : 'Goal pose',
        step: 0.35,
        canRotate: true,
        screen: () => toScreen(scene[which].x, scene[which].y),
        pos: () => ({ x: scene[which].x, y: scene[which].y, th: scene[which].th }),
        move: (dx, dy) => {
          scene[which].x = clamp(scene[which].x + dx);
          scene[which].y = clamp(scene[which].y + dy);
          replan();
        },
        rotate: (dth) => { scene[which].th += dth; replan(); },
      }));
      scene.obstacles.slice(0, 10).forEach((o, idx) => {
        list.push({
          id: 'obs-' + idx,
          label: 'Obstacle ' + (idx + 1),
          step: 0.35,
          canRotate: false,
          screen: () => toScreen(o.x, o.y),
          pos: () => ({ x: o.x, y: o.y }),
          move: (dx, dy) => {
            o.x = clamp(o.x + dx);
            o.y = clamp(o.y + dy);
            separate(o);
            select(o);
            replan();
          },
        });
      });
      return list;
    },
  });
  if (window.DubinsA11y && window.DubinsA11y.flush) window.DubinsA11y.flush();
})();
