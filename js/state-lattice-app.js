// Page interface for A* on a state lattice with cubic polynomial curvature spirals.
(function () {
  const $ = (id) => document.getElementById(id);
  const canvas = $('canvas'), ctx = canvas.getContext('2d');
  const prim = $('prim-canvas');
  const HALF = 6;

  const defaults = () => ({
    start: { x: -4.5, y: -3.5, th: 0 },
    goal: { x: 4.5, y: 3.5, th: 0 },
    obstacles: [[-1.8, -1.4, 1.3], [1, 0.8, 1.5], [2.4, -2.4, 1.2], [-2.6, 2.4, 1.2], [0, -4.4, 1], [4.4, 0.4, 0.9]]
      .map(([x, y, rad]) => ({ x, y, rad })),
  });
  let scene = defaults(), selected = null, result = null, set = null, hlut = null, setKey = '', elapsed = 0, frame = 0;

  const params = () => ({
    r: parseFloat($('radius').value),
    h: parseFloat($('spacing').value),
    headings: parseInt($('headings').value, 10),
    clearance: parseFloat($('clearance').value),
    mode: $('motion-mode').value,
    heuristic: $('heuristic').value,
  });
  const world = () => ({ obstacles: scene.obstacles, clearance: params().clearance, half: HALF });

  // ---------- planning ----------
  function replan() {
    const p = params(), key = [p.r, p.h, p.headings, p.mode].join();
    if (key !== setKey) {
      set = StateLattice.primitives(p);
      hlut = StateLattice.buildHLUT(set, p);
      setKey = key;
      fillHeadings();
    }
    const t0 = performance.now();
    result = StateLattice.plan(scene.start, scene.goal, world(), set, p, hlut);
    elapsed = performance.now() - t0;
    draw();
    drawPrimitives();
  }
  // At most one search for each displayed frame while dragging.
  function schedule() {
    if (!frame) frame = requestAnimationFrame(() => { frame = 0; replan(); });
  }

  // ---------- drawing ----------
  const scale = () => canvas.getBoundingClientRect().width / (2 * HALF);
  const toScreen = (x, y) => ({ x: (x + HALF) * scale(), y: (HALF - y) * scale() });
  const cssVar = (name) => getComputedStyle(document.documentElement).getPropertyValue(name).trim();

  function line(pts, color, width, alpha = 1, c = ctx, map = toScreen, dashed = false) {
    c.strokeStyle = color; c.lineWidth = width; c.globalAlpha = alpha;
    c.lineJoin = 'round'; c.lineCap = 'round';
    c.setLineDash(dashed ? [6, 4] : []);
    c.beginPath();
    pts.forEach((p, i) => {
      const q = map(p.x, p.y);
      if (i) c.lineTo(q.x, q.y); else c.moveTo(q.x, q.y);
    });
    c.stroke(); c.setLineDash([]); c.globalAlpha = 1;
  }

  function dot(c, q, rad, fill, alpha = 1) {
    c.beginPath(); c.arc(q.x, q.y, rad, 0, 2 * Math.PI);
    c.fillStyle = fill; c.globalAlpha = alpha; c.fill(); c.globalAlpha = 1;
  }

  function drawCar(cfg, at, color, label) {
    const p = toScreen(at.x, at.y), len = 0.55 * scale();
    ctx.save(); ctx.translate(p.x, p.y); ctx.rotate(-at.th);
    ctx.fillStyle = color; ctx.beginPath();
    ctx.moveTo(len, 0); ctx.lineTo(-len * 0.6, len * 0.42); ctx.lineTo(-len * 0.3, 0); ctx.lineTo(-len * 0.6, -len * 0.42);
    ctx.closePath(); ctx.fill(); ctx.restore();
    const h = { x: p.x + 0.95 * scale() * Math.cos(at.th), y: p.y - 0.95 * scale() * Math.sin(at.th) };
    dot(ctx, h, 6, color, 0.55);
    ctx.fillStyle = cssVar('--ink'); ctx.font = '600 15px serif';
    ctx.fillText(label, p.x + 10, p.y - 10);
    cfg._screen = p; cfg._handle = h;
  }

  function draw() {
    const w = canvas.getBoundingClientRect().width, p = params(), s = scale();
    ctx.clearRect(0, 0, w, w);
    const n = Math.floor(HALF / p.h + 1e-9);
    for (let i = -n; i <= n; i++) {
      for (let j = -n; j <= n; j++) dot(ctx, toScreen(i * p.h, j * p.h), p.h < 0.4 ? 0.8 : 1.4, cssVar('--ink-faint'), 0.6);
    }
    scene.obstacles.forEach((o) => {
      const q = toScreen(o.x, o.y);
      if (p.clearance > 0) dot(ctx, q, (o.rad + p.clearance) * s, '#888888', 0.18);
      dot(ctx, q, o.rad * s, o === selected ? '#555555' : '#888888', 0.6);
    });
    if ($('show-tree').checked) {
      result.edges.forEach((pts) => line(pts, cssVar('--accent2'), 1, 0.3));
    }
    const sol = result.solution;
    if (sol) {
      for (let idx = 0; idx < sol.prims.length; idx++) {
        const pr = sol.prims[idx];
        const stPose = sol.states[idx];
        if (pr.tip) {
          const q = toScreen(stPose.x, stPose.y);
          ctx.strokeStyle = cssVar('--accent'); ctx.lineWidth = 2;
          ctx.beginPath(); ctx.arc(q.x, q.y, 7, 0, 2 * Math.PI); ctx.stroke();
        } else {
          const pts = StateLattice.placePts(pr, stPose);
          line(pts, cssVar('--accent'), 3.5, 1, ctx, toScreen, pr.rev);
        }
      }
      sol.states.forEach((q) => dot(ctx, toScreen(q.x, q.y), 3.5, cssVar('--ink')));
    }
    drawCar(scene.start, result.start, cssVar('--accent2'), 'start');
    drawCar(scene.goal, result.goal, cssVar('--accent'), 'goal');

    const blocked = !Obstacles.pointFree(result.start, world()) || !Obstacles.pointFree(result.goal, world());
    let summary = 'none';
    if (sol) {
      summary = sol.prims.length + ' primitives';
      if (sol.nRev > 0) summary += ' (' + sol.nRev + ' rev)';
      if (sol.nTip > 0) summary += ' (' + sol.nTip + ' tip)';
    }
    $('word-out').textContent = summary;
    $('len-out').textContent = sol
      ? (sol.nTip > 0
          ? sol.cost.toFixed(2) + ' cost (' + sol.length.toFixed(2) + ' length)'
          : sol.cost.toFixed(2) + ' length units')
      : (blocked ? 'start or goal is inside an obstacle' : 'no path in this lattice');
    $('seg-out').textContent = result.expansions + ' states expanded, ' + (elapsed / 1000).toFixed(3) + ' s'
      + (sol ? ', max |k| = ' + sol.maxK.toFixed(2) + ' (limit ' + (1 / p.r).toFixed(2) + ')' : '');
  }

  function fillHeadings() {
    const sel = $('prim-heading'), old = sel.value || '0', ths = StateLattice.headings(params().headings);
    sel.innerHTML = '';
    sel.add(new Option('all headings', 'all'));
    ths.forEach((t, k) => sel.add(new Option(((t * 180 / Math.PI + 360) % 360).toFixed(1) + '\u00b0', String(k))));
    sel.value = [...sel.options].some((o) => o.value === old) ? old : '0';
  }

  // The primitives that leave a lattice state at the origin.
  function drawPrimitives() {
    const w = prim.getBoundingClientRect().width, dpr = window.devicePixelRatio || 1, p = params();
    prim.width = w * dpr; prim.height = w * dpr;
    const c = prim.getContext('2d');
    c.setTransform(dpr, 0, 0, dpr, 0, 0);
    const v = $('prim-heading').value, ks = v === 'all' ? set.map((_, k) => k) : [parseInt(v, 10)];
    let ext = 2 * p.h;
    ks.forEach((k) => set[k].forEach((m) => m.pts.forEach((q) => {
      ext = Math.max(ext, Math.abs(q.x), Math.abs(q.y));
    })));
    ext += p.h;
    const map = (x, y) => ({ x: (x + ext) * w / (2 * ext), y: (ext - y) * w / (2 * ext) });
    const n = Math.floor(ext / p.h);
    for (let i = -n; i <= n; i++) {
      for (let j = -n; j <= n; j++) dot(c, map(i * p.h, j * p.h), 1.4, cssVar('--ink-faint'), 0.6);
    }
    ks.forEach((k) => set[k].forEach((m) => {
      if (m.tip) return;
      line(m.pts, m.rev ? '#741b47' : cssVar('--accent2'), 2, 0.8, c, map, m.rev);
      dot(c, map(m.di * p.h, m.dj * p.h), 3, cssVar('--ink'));
    }));
    dot(c, map(0, 0), 5, cssVar('--accent'));
  }

  // ---------- pointer input ----------
  let drag = null;
  function pointer(evt) {
    const rect = canvas.getBoundingClientRect(), t = evt.touches ? evt.touches[0] : evt;
    return { x: t.clientX - rect.left, y: t.clientY - rect.top };
  }
  const toWorld = (pt) => ({ x: pt.x / scale() - HALF, y: HALF - pt.y / scale() });
  const obstacleAt = (w) => [...scene.obstacles].reverse().find((o) => Math.hypot(w.x - o.x, w.y - o.y) <= o.rad);

  function select(o) {
    selected = o || null;
    if (selected) $('obs-radius').value = selected.rad;
    $('obs-radius').disabled = $('remove-btn').disabled = !selected;
    $('obs-radius-val').textContent = selected ? selected.rad.toFixed(2) : 'none selected';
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
      drag = o ? { mode: 'obstacle', o, dx: o.x - w.x, dy: o.y - w.y } : { mode: 'new', at: w, o: null };
      draw();
    }
    evt.preventDefault();
  }
  function onMove(evt) {
    if (!drag) return;
    evt.preventDefault();
    const w = toWorld(pointer(evt));
    const clamp = (v) => Math.max(-HALF, Math.min(HALF, v));
    if (drag.mode === 'new') {
      const rad = Math.min(2.5, Math.hypot(w.x - drag.at.x, w.y - drag.at.y));
      if (!drag.o) {
        if (rad < 0.3) return;
        drag.o = { x: drag.at.x, y: drag.at.y, rad };
        scene.obstacles.push(drag.o);
      }
      drag.o.rad = Math.max(0.3, rad); select(drag.o);
    } else if (drag.mode === 'obstacle') {
      drag.o.x = clamp(w.x + drag.dx); drag.o.y = clamp(w.y + drag.dy);
    } else {
      const cfg = scene[drag.which];
      if (drag.mode === 'move') { cfg.x = clamp(w.x); cfg.y = clamp(w.y); } else cfg.th = Math.atan2(w.y - cfg.y, w.x - cfg.x);
    }
    schedule();
  }
  const onUp = () => { drag = null; };

  canvas.addEventListener('mousedown', onDown);
  window.addEventListener('mousemove', onMove);
  window.addEventListener('mouseup', onUp);
  canvas.addEventListener('touchstart', onDown, { passive: false });
  window.addEventListener('touchmove', onMove, { passive: false });
  window.addEventListener('touchend', onUp);

  // ---------- controls ----------
  function labels() {
    const p = params();
    $('radius-val').textContent = p.r.toFixed(2);
    $('clearance-val').textContent = p.clearance.toFixed(2);
  }
  ['radius', 'spacing', 'headings', 'clearance', 'motion-mode', 'heuristic'].forEach((id) => {
    $(id).addEventListener('input', () => { labels(); schedule(); });
    $(id).addEventListener('change', () => { labels(); schedule(); });
  });
  $('show-tree').addEventListener('change', draw);
  $('prim-heading').addEventListener('change', drawPrimitives);
  $('obs-radius').addEventListener('input', () => {
    if (!selected) return;
    selected.rad = parseFloat($('obs-radius').value);
    $('obs-radius-val').textContent = selected.rad.toFixed(2);
    schedule();
  });
  $('add-btn').addEventListener('click', () => {
    const o = { x: 0, y: 0, rad: 0.8 };
    scene.obstacles.push(o); select(o); replan();
  });
  $('remove-btn').addEventListener('click', () => {
    scene.obstacles = scene.obstacles.filter((o) => o !== selected);
    select(null); replan();
  });
  $('clear-btn').addEventListener('click', () => { scene.obstacles = []; select(null); replan(); });
  $('reset-btn').addEventListener('click', () => {
    scene = defaults();
    $('radius').value = 1; $('spacing').value = '0.5'; $('headings').value = '8'; $('clearance').value = 0.1;
    $('motion-mode').value = 'forward'; $('heuristic').value = 'hlut';
    select(null); labels(); replan();
  });

  function resize() {
    const w = canvas.getBoundingClientRect().width, dpr = window.devicePixelRatio || 1;
    canvas.width = w * dpr; canvas.height = w * dpr;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    if (result) { draw(); drawPrimitives(); }
  }
  window.addEventListener('resize', resize);
  labels(); select(null); resize(); replan();

  (window.__dubinsShareProviders = window.__dubinsShareProviders || []).push({
    get: () => ({
      start: [scene.start.x, scene.start.y, scene.start.th],
      goal: [scene.goal.x, scene.goal.y, scene.goal.th],
      obs: scene.obstacles.length ? scene.obstacles.map((o) => [o.x, o.y, o.rad]) : 'none',
    }),
    set: (p, paramsObj) => {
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
      const rawObs = paramsObj ? paramsObj.get('obs') : null;
      if (rawObs === 'none') {
        scene.obstacles = [];
        select(null);
        changed = true;
      } else if (Array.isArray(p.obs) && p.obs.length) {
        scene.obstacles = p.obs.slice(0, 20).map(([x, y, rad]) => ({
          x: clamp(x),
          y: clamp(y),
          rad: Math.max(0.25, Math.min(2.5, rad)),
        }));
        select(null);
        changed = true;
      }
      if (changed) replan();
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
