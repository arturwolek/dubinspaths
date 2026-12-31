// Visualizer for the terminal range and field-of-view constraints.

(function () {
  const $ = (id) => document.getElementById(id);
  const HALF = 6, TAU = 2 * Math.PI;
  const canvas = $('canvas'), ctx = canvas.getContext('2d');
  const width = () => canvas.getBoundingClientRect().width;
  const k = () => width() / (2 * HALF);
  const toScreen = (p) => ({ x: width() / 2 + p.x * k(), y: width() / 2 - p.y * k() });
  // psi is the required viewing direction of each target (radians).
  const DEFAULT_TARGETS = [
    { x: 0.5, y: -3.0, psi: 0.4 },
    { x: 3.5, y: 0.5, psi: 1.4 },
    { x: 0.8, y: 3.5, psi: 2.8 },
    { x: -3.2, y: 2.2, psi: -2.2 },
    { x: -0.5, y: 0.2, psi: -0.6 }
  ];
  const init = () => ({
    start: { x: -4, y: -2, th: 0 },
    goal: { x: 2, y: 1 },
    targets: DEFAULT_TARGETS.map((t) => ({ x: t.x, y: t.y, psi: t.psi }))
  });
  let state, sol = null, path = [], obsArc = [], clock = 0, last = null, pending = false;

  const isMulti = () => !!($('multi-target-mode') && $('multi-target-mode').checked);
  const activeTargets = () => {
    const sel = $('target-count');
    const n = sel ? Math.max(3, Math.min(5, parseInt(sel.value, 10) || 4)) : 4;
    return state.targets.slice(0, n);
  };

  // Camera 1 follows the sliders; camera 2, if selected, points the other way.
  const sensors = () => {
    const first = { dmin: state.dmin, dmax: state.dmax, fov: state.fov, mount: state.mount };
    return $('second-sensor').checked ? [first, { ...first, mount: state.mount + Math.PI }] : [first];
  };
  const seen = (q, t) => sensors().some((c) => RangeFov.feasible(q, t, c)
    && Math.abs(Math.atan2(Math.sin(Math.atan2(t.y - q.y, t.x - q.x) - t.psi), Math.cos(Math.atan2(t.y - q.y, t.x - q.x) - t.psi))) < 0.03);
  const knob = (t) => ({ x: t.x - 0.8 * Math.cos(t.psi), y: t.y - 0.8 * Math.sin(t.psi) });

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
    if (text) {
      const w = width();
      ctx.fillStyle = color; ctx.font = '600 15px serif';
      const tw = ctx.measureText(text).width;
      const tx = Math.max(6, Math.min(p.x + 10, w - tw - 6));
      const offY = tx < p.x + 10 ? -13 : -10;
      const ty = p.y + offY < 16 ? Math.min(w - 6, p.y + 20) : Math.min(w - 6, p.y + offY);
      ctx.fillText(text, tx, ty);
    }
  }

  const handle = () => ({ x: state.start.x + 0.9 * Math.cos(state.start.th), y: state.start.y + 0.9 * Math.sin(state.start.th) });

  // Annular sector between the ranges dmin and dmax, from angle a0 to a1.
  function sector(c, a0, a1, color, stroke) {
    const p = toScreen(c);
    ctx.fillStyle = color; ctx.beginPath();
    ctx.arc(p.x, p.y, state.dmax * k(), -a0, -a1, true);
    ctx.arc(p.x, p.y, state.dmin * k(), -a1, -a0, false);
    ctx.fill();
    if (stroke) { ctx.closePath(); ctx.strokeStyle = stroke; ctx.lineWidth = 1; ctx.stroke(); }
  }

  function camera(q, fill, stroke, sensor) {
    const axis = q.th + state.mount + (sensor ? Math.PI : 0);
    sector(q, axis - state.fov / 2, axis + state.fov / 2, fill || 'rgba(164, 69, 15, 0.22)', stroke);
  }

  function poseAtArc(s) {
    if (!path.length) return state.start;
    if (s <= 0) return path[0];
    const lastPt = path[path.length - 1];
    if (s >= lastPt.s) return lastPt;
    let lo = 0, hi = path.length - 1;
    while (lo + 1 < hi) {
      const mid = (lo + hi) >> 1;
      if (path[mid].s <= s) lo = mid; else hi = mid;
    }
    const a = path[lo], b = path[hi], ds = b.s - a.s;
    const t = ds > 1e-12 ? (s - a.s) / ds : 0;
    const dth = Math.atan2(Math.sin(b.th - a.th), Math.cos(b.th - a.th));
    return { x: a.x + t * (b.x - a.x), y: a.y + t * (b.y - a.y), th: a.th + t * dth };
  }

  function targetMark(pt, idx, status) {
    const p = toScreen(pt);
    ctx.save();
    if (status === 'active') {
      ctx.beginPath(); ctx.arc(p.x, p.y, 15, 0, TAU);
      ctx.fillStyle = 'rgba(217, 119, 6, 0.28)'; ctx.fill();
      ctx.strokeStyle = '#d97706'; ctx.lineWidth = 2; ctx.stroke();
    } else if (status === 'seen') {
      ctx.beginPath(); ctx.arc(p.x, p.y, 13, 0, TAU);
      ctx.strokeStyle = '#2e6b30'; ctx.lineWidth = 2; ctx.stroke();
    }
    ctx.beginPath(); ctx.arc(p.x, p.y, 10, 0, TAU);
    ctx.fillStyle = status === 'active' ? '#d97706' : '#2e6b30';
    ctx.fill();
    ctx.fillStyle = '#ffffff';
    ctx.font = '700 13px sans-serif';
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillText(String(idx + 1), p.x, p.y + 0.5);
    ctx.restore();
  }

  function renderMulti() {
    const targets = activeTargets();
    const animOn = $('animate').checked && sol.length > 0;
    const sNow = animOn ? Math.min(clock, sol.length) : -1;
    const curPose = animOn ? poseAtArc(sNow) : null;

    targets.forEach((t) => {
      sector(t, 0, TAU, 'rgba(46, 107, 48, 0.08)');
      const p = toScreen(t);
      ctx.save();
      ctx.strokeStyle = 'rgba(46, 107, 48, 0.26)';
      ctx.lineWidth = 1;
      ctx.setLineDash([4, 4]);
      ctx.beginPath(); ctx.arc(p.x, p.y, state.dmax * k(), 0, TAU); ctx.stroke();
      if (state.dmin > 1e-6) {
        ctx.beginPath(); ctx.arc(p.x, p.y, state.dmin * k(), 0, TAU); ctx.stroke();
      }
      ctx.restore();
    });

    sol.legs.forEach((leg, i) => {
      camera(leg.end, 'rgba(164, 69, 15, 0.14)', 'rgba(164, 69, 15, 0.42)', leg.sensor);
      ctx.save();
      ctx.strokeStyle = 'rgba(164, 69, 15, 0.55)';
      ctx.lineWidth = 1.25;
      ctx.setLineDash([3, 3]);
      line([leg.end, targets[i]], 'rgba(164, 69, 15, 0.55)', 1.25);
      ctx.restore();
    });

    if (sol.length > 0 && path.length > 1) line(path, '#a4450f', 3);

    sol.legs.forEach((leg) => mark(leg.end, '#a4450f'));

    if (curPose) {
      sensors().forEach((_, j) => camera(curPose, 'rgba(11, 83, 148, 0.22)', 'rgba(11, 83, 148, 0.65)', j));
      targets.forEach((t) => {
        if (seen(curPose, t)) {
          ctx.save();
          ctx.setLineDash([5, 3]);
          line([curPose, t], '#d97706', 2);
          ctx.restore();
        }
      });
      mark(curPose, '#0b5394');
    }

    targets.forEach((t, i) => {
      let status = 'idle';
      if (curPose) {
        if (seen(curPose, t)) status = 'active';
        else if (sNow >= obsArc[i] - 1e-6) status = 'seen';
      }
      // Required viewing direction and its drag handle.
      line([knob(t), t], '#2e6b30', 2.5);
      const p = toScreen(knob(t));
      ctx.fillStyle = '#2e6b30'; ctx.beginPath(); ctx.arc(p.x, p.y, 5, 0, TAU); ctx.fill();
      targetMark(t, i, status);
    });

    mark(state.start, '#0b5394', 'start');
    mark(handle(), '#7a9cc0');

    const words = sol.legs.map((l) => l.word || '0');
    $('word-out').textContent = words.join(' - ');
    $('len-out').textContent = sol.length.toFixed(3);
    const multiOut = $('multi-out');
    if (multiOut) {
      multiOut.hidden = false;
      multiOut.innerHTML = sol.legs.map((l, i) => {
        const degNum = l.bearingOffset * 180 / Math.PI;
        const deg = (Math.abs(degNum) < 0.05 ? 0 : degNum).toFixed(1);
        const cam = $('second-sensor').checked ? 'camera ' + (l.sensor + 1) + ', ' : '';
        const w = l.word || 'none';
        return '<div>T' + (i + 1) + ': ' + w + ' (' + l.length.toFixed(2) + '), ' + cam + 'range ' + l.range.toFixed(2) + ', offset ' + deg + ' deg</div>';
      }).join('');
    }
  }

  function render() {
    ctx.clearRect(0, 0, width(), width());
    for (let g = -HALF; g <= HALF; g++) {
      line([{ x: g, y: -HALF }, { x: g, y: HALF }], g ? '#dddddd' : '#888888', 1);
      line([{ x: -HALF, y: g }, { x: HALF, y: g }], g ? '#dddddd' : '#888888', 1);
    }
    if (isMulti()) {
      renderMulti();
      return;
    }
    sector(state.goal, 0, TAU, 'rgba(46, 107, 48, 0.13)');
    mark(state.goal, '#2e6b30', 'point of interest');
    if (sol.length > 0) line(path, '#a4450f', 3);
    camera(sol.end);
    mark(sol.end, '#a4450f', 'end');
    if (sol.length > 0 && $('animate').checked) {
      const i = Math.min(path.length - 1, Math.floor(clock / sol.length * (path.length - 1)));
      camera(path[i]);
      mark(path[i], '#0b5394');
    }
    mark(state.start, '#0b5394', 'start');
    mark(handle(), '#7a9cc0');
    $('word-out').textContent = sol.word || 'none (start satisfies the constraints)';
    $('len-out').textContent = sol.length.toFixed(3);
    const multiOut = $('multi-out');
    if (multiOut) { multiOut.hidden = true; multiOut.innerHTML = ''; }
  }

  function update() {
    const multi = isMulti();
    const mc = $('multi-controls');
    if (mc) mc.hidden = !multi;
    if (multi) {
      const targets = activeTargets();
      const [nr, nh] = $('grid').value.split('x').map(Number);
      sol = RangeFov.solveSequence(state.start, targets, state.r, sensors(), nr, nh);
      path = [];
      obsArc = [];
      let acc = 0;
      sol.legs.forEach((leg) => {
        if (leg.length > 1e-12) {
          const pts = DubinsCore.samplePath(leg.start, leg.path, leg.tpq, state.r, 0.05);
          let segAcc = acc;
          pts.forEach((pt, idx) => {
            if (idx > 0) segAcc += Math.hypot(pt.x - pts[idx - 1].x, pt.y - pts[idx - 1].y);
            if (!path.length || idx > 0) path.push({ x: pt.x, y: pt.y, th: pt.th, s: segAcc });
          });
          acc += leg.length;
          if (path.length) path[path.length - 1].s = acc;
        } else if (!path.length) {
          path.push({ x: leg.start.x, y: leg.start.y, th: leg.start.th, s: acc });
        }
        obsArc.push(acc);
      });
    } else {
      sol = RangeFov.solve(state.start, state.goal, state.r, state);
      path = DubinsCore.samplePath(state.start, sol.path, sol.tpq, state.r, 0.05);
      obsArc = [];
    }
    clock = 0; render();
  }

  // At most one solve per animation frame while dragging.
  function request() {
    if (pending) return;
    pending = true;
    requestAnimationFrame(() => { pending = false; update(); });
  }

  function frame(now) {
    if (sol.length > 0 && last !== null && $('animate').checked) {
      clock += Math.min(0.05, (now - last) / 1000) * 2;
      if (clock > sol.length + 1.5) clock = 0;
      render();
    }
    last = now; requestAnimationFrame(frame);
  }

  function readInputs(changed) {
    // Keep the minimum range below the maximum range.
    if (parseFloat($('dmin').value) > parseFloat($('dmax').value)) {
      if (changed === 'dmax') $('dmin').value = $('dmax').value;
      else $('dmax').value = $('dmin').value;
    }
    document.querySelectorAll('input[data-key]').forEach((s) => {
      const key = s.dataset.key, value = parseFloat(s.value), degrees = key === 'fov' || key === 'mount';
      state[key] = degrees ? value * Math.PI / 180 : value;
      $(s.id + '-val').textContent = degrees ? String(value) : value.toFixed(2);
    });
  }

  function resize() {
    const dpr = window.devicePixelRatio || 1, w = width();
    canvas.width = canvas.height = w * dpr; ctx.setTransform(dpr, 0, 0, dpr, 0, 0); render();
  }

  let drag = null;
  const at = (e) => { const b = canvas.getBoundingClientRect(), t = e.touches ? e.touches[0] : e; return { x: (t.clientX - b.left - width() / 2) / k(), y: (width() / 2 - t.clientY + b.top) / k() }; };
  const near = (a, b, tol = 0.4) => Math.hypot(a.x - b.x, a.y - b.y) < tol;
  function down(e) {
    const p = at(e);
    if (near(p, handle())) drag = { kind: 'turn' };
    else if (near(p, state.start)) drag = { kind: 'start' };
    else if (isMulti()) {
      const targets = activeTargets();
      let best = -1, bestD = 0.45;
      let kind = 'target';
      targets.forEach((t, i) => {
        const d = Math.hypot(p.x - t.x, p.y - t.y), h = knob(t), dh = Math.hypot(p.x - h.x, p.y - h.y);
        if (d < bestD) { bestD = d; best = i; kind = 'target'; }
        if (dh < bestD) { bestD = dh; best = i; kind = 'aim'; }
      });
      drag = best >= 0 ? { kind, idx: best } : null;
    } else {
      drag = near(p, state.goal) ? { kind: 'goal' } : null;
    }
    if (drag) e.preventDefault();
  }
  function move(e) {
    if (!drag) return;
    e.preventDefault();
    const p = at(e), x = Math.max(-HALF, Math.min(HALF, p.x)), y = Math.max(-HALF, Math.min(HALF, p.y));
    if (drag.kind === 'turn') state.start.th = Math.atan2(p.y - state.start.y, p.x - state.start.x);
    else if (drag.kind === 'target') Object.assign(state.targets[drag.idx], { x, y });
    else if (drag.kind === 'aim') {
      const t = state.targets[drag.idx];
      t.psi = Math.atan2(t.y - p.y, t.x - p.x);
    }
    else Object.assign(state[drag.kind], { x, y });
    request();
  }
  canvas.addEventListener('mousedown', down);
  window.addEventListener('mousemove', move);
  window.addEventListener('mouseup', () => { drag = null; });
  canvas.addEventListener('touchstart', down, { passive: false });
  window.addEventListener('touchmove', move, { passive: false });
  window.addEventListener('touchend', () => { drag = null; });
  window.addEventListener('resize', resize);
  document.querySelectorAll('.controls input[type=range]').forEach((c) => c.addEventListener('input', () => { readInputs(c.id); request(); }));
  $('animate').addEventListener('change', render);
  if ($('multi-target-mode')) $('multi-target-mode').addEventListener('change', update);
  if ($('target-count')) $('target-count').addEventListener('change', update);
  $('grid').addEventListener('change', update);
  $('second-sensor').addEventListener('change', update);
  $('reset-btn').addEventListener('click', () => {
    document.querySelectorAll('input[type=range]').forEach((s) => { s.value = s.defaultValue; });
    if ($('target-count')) $('target-count').value = '4';
    $('grid').value = '5x9';
    $('second-sensor').checked = false;
    Object.assign(state, init()); readInputs(); update();
  });

  state = init(); readInputs(); update(); resize(); requestAnimationFrame(frame);

  const clampH = (v) => Math.max(-HALF, Math.min(HALF, v));
  (window.__dubinsShareProviders = window.__dubinsShareProviders || []).push({
    get: () => ({
      start: [state.start.x, state.start.y, state.start.th],
      poi: [state.goal.x, state.goal.y],
      tgts: state.targets.map((t) => [t.x, t.y, t.psi]),
    }),
    set: (p) => {
      let changed = false;
      if (Array.isArray(p.start) && p.start.length === 3 && p.start.every(Number.isFinite)) {
        state.start.x = clampH(p.start[0]);
        state.start.y = clampH(p.start[1]);
        state.start.th = p.start[2];
        changed = true;
      }
      if (typeof p.poi === 'string' && p.poi) {
        const nums = p.poi.split(',').map(Number);
        if (nums.length === 2 && nums.every(Number.isFinite)) {
          state.goal.x = clampH(nums[0]);
          state.goal.y = clampH(nums[1]);
          changed = true;
        }
      }
      if (typeof p.tgts === 'string' && p.tgts) {
        const parts = p.tgts.split(';');
        if (parts.length >= 1 && parts.length <= state.targets.length) {
          const parsed = [];
          let ok = true;
          for (let i = 0; i < parts.length; i++) {
            const nums = parts[i].split(',').map(Number);
            if ((nums.length !== 2 && nums.length !== 3) || !nums.every(Number.isFinite)) { ok = false; break; }
            parsed.push({ x: clampH(nums[0]), y: clampH(nums[1]), psi: nums.length === 3 ? nums[2] : state.targets[i].psi });
          }
          if (ok) {
            for (let i = 0; i < parsed.length; i++) state.targets[i] = parsed[i];
            changed = true;
          }
        }
      }
      if (changed) update();
    },
  });
  if (window.DubinsShare && window.DubinsShare.sync) window.DubinsShare.sync();

  (window.__dubinsA11yMarkers = window.__dubinsA11yMarkers || []).push({
    canvas,
    getMarkers: () => {
      const list = [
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
          id: 'goal', label: 'Point of interest', step: 0.25,
          screen: () => toScreen(state.goal),
          pos: () => state.goal,
          canRotate: false,
          move: (dx, dy) => {
            state.goal.x = clampH(state.goal.x + dx);
            state.goal.y = clampH(state.goal.y + dy);
            update();
          },
        },
      ];
      for (let i = 0; i < state.targets.length && list.length < 12; i++) {
        const idx = i;
        list.push({
          id: 'target-' + idx,
          label: 'Target ' + (idx + 1),
          step: 0.25,
          canRotate: true,
          rotStep: Math.PI / 18,
          rotate: (dth) => { state.targets[idx].psi += dth; update(); },
          screen: () => toScreen(state.targets[idx]),
          pos: () => state.targets[idx],
          move: (dx, dy) => {
            state.targets[idx].x = clampH(state.targets[idx].x + dx);
            state.targets[idx].y = clampH(state.targets[idx].y + dy);
            update();
          },
        });
      }
      return list;
    },
  });
  if (window.DubinsA11y && window.DubinsA11y.flush) window.DubinsA11y.flush();
})();
