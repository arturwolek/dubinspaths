// Interactive visualizer for planar curvature-constrained Steiner networks.

(function () {
  const $ = (id) => document.getElementById(id);
  const HALF = 6, TAU = 2 * Math.PI;
  const COLORS = ['#0b5394', '#38761d', '#741b47', '#7f6000', '#134f5c', '#674ea7', '#783f04', '#555555'];
  const canvas = $('canvas'), ctx = canvas.getContext('2d');
  const chart = $('chart'), cc = chart.getContext('2d');
  const width = () => canvas.getBoundingClientRect().width;
  const k = () => width() / (2 * HALF);
  const toScreen = (p) => ({ x: width() / 2 + p.x * k(), y: width() / 2 - p.y * k() });

  // Presets ordered alphabetically to match the <select> menu.
  const PRESETS = {
    equilateral: {
      r: 1.0,
      terminals: [
        { x: -3.6, y: -2.2, th: 2.25 },
        { x: 3.6, y: -2.2, th: 0.85 },
        { x: 0.0, y: 3.8, th: -0.35 },
      ],
    },
    even: {
      r: 1.0,
      terminals: [
        { x: -3.8, y: -2.4, th: -0.85 },
        { x: 3.6, y: -2.2, th: 1.35 },
        { x: 0.2, y: 3.8, th: -2.15 },
      ],
    },
    obtuse: {
      r: 1.0,
      terminals: [
        { x: -4.2, y: -1.8, th: 0.65 },
        { x: 0.0, y: -0.2, th: 1.57 },
        { x: 4.2, y: -1.8, th: 2.45 },
      ],
    },
    decline: {
      r: 1.0,
      terminals: [
        { x: -4.2, y: -2.8, th: 2.95, z: -1.0 },
        { x: 3.8, y: -2.6, th: 0.25, z: -2.0 },
        { x: -0.4, y: 3.8, th: -2.85, z: 1.5 },
      ],
    },
  };

  let state = { r: 1.0, terminals: [] };
  let result = null;
  let picked = 0;

  function clonePreset(key) {
    const p = PRESETS[key] || PRESETS.equilateral;
    return {
      r: p.r,
      terminals: p.terminals.map((t) => ({ x: t.x, y: t.y, th: t.th, z: t.z || 0 })),
    };
  }

  function strokePolyline(pts, color, lw, alpha, dash) {
    if (!pts || pts.length < 2) return;
    ctx.strokeStyle = color;
    ctx.lineWidth = lw;
    ctx.globalAlpha = alpha;
    ctx.lineCap = 'round';
    ctx.lineJoin = 'round';
    if (dash) ctx.setLineDash(dash);
    ctx.beginPath();
    pts.forEach((q, i) => {
      const p = toScreen(q);
      if (i) ctx.lineTo(p.x, p.y);
      else ctx.moveTo(p.x, p.y);
    });
    ctx.stroke();
    if (dash) ctx.setLineDash([]);
    ctx.globalAlpha = 1;
  }

  function strokeCircle(center, radius, color, lw, alpha, dash) {
    if (!(radius > 1e-4)) return;
    const p = toScreen(center);
    ctx.strokeStyle = color;
    ctx.lineWidth = lw;
    ctx.globalAlpha = alpha;
    if (dash) ctx.setLineDash(dash);
    ctx.beginPath();
    ctx.arc(p.x, p.y, radius * k(), 0, TAU);
    ctx.stroke();
    if (dash) ctx.setLineDash([]);
    ctx.globalAlpha = 1;
  }

  function drawGrid() {
    ctx.clearRect(0, 0, width(), width());
    for (let g = -HALF; g <= HALF; g++) {
      strokePolyline([{ x: g, y: -HALF }, { x: g, y: HALF }], g ? '#dddddd' : '#888888', 1, 1);
      strokePolyline([{ x: -HALF, y: g }, { x: HALF, y: g }], g ? '#dddddd' : '#888888', 1, 1);
    }
  }

  function drawLabel(p, text, color, dx = 10, dy = -10) {
    ctx.fillStyle = color;
    ctx.font = '600 14px serif';
    ctx.fillText(text, p.x + dx, p.y + dy);
  }

  function drawTerminal(cfg, text) {
    const p = toScreen(cfg);
    const len = 0.56 * k();
    const h = 0.95 * k();
    // Stem connecting terminal to heading handle.
    ctx.strokeStyle = '#1c1c1c';
    ctx.globalAlpha = 0.35;
    ctx.lineWidth = 1.4;
    ctx.beginPath();
    ctx.moveTo(p.x, p.y);
    ctx.lineTo(p.x + h * Math.cos(cfg.th), p.y - h * Math.sin(cfg.th));
    ctx.stroke();
    ctx.globalAlpha = 1;

    // Oriented arrowhead marker.
    ctx.save();
    ctx.translate(p.x, p.y);
    ctx.rotate(-cfg.th);
    ctx.fillStyle = '#1c1c1c';
    ctx.beginPath();
    ctx.moveTo(len, 0);
    ctx.lineTo(-len * 0.6, len * 0.42);
    ctx.lineTo(-len * 0.3, 0);
    ctx.lineTo(-len * 0.6, -len * 0.42);
    ctx.closePath();
    ctx.fill();
    ctx.restore();

    // Heading drag handle.
    ctx.fillStyle = '#1c1c1c';
    ctx.globalAlpha = 0.55;
    ctx.beginPath();
    ctx.arc(p.x + h * Math.cos(cfg.th), p.y - h * Math.sin(cfg.th), 5.5, 0, TAU);
    ctx.fill();
    ctx.globalAlpha = 1;

    drawLabel(p, text, '#1c1c1c', 11, -11);
  }

  function drawDot(pt, radius, fill, stroke, lw = 2) {
    const p = toScreen(pt);
    ctx.fillStyle = fill;
    ctx.beginPath();
    ctx.arc(p.x, p.y, radius, 0, TAU);
    ctx.fill();
    if (stroke) {
      ctx.strokeStyle = stroke;
      ctx.lineWidth = lw;
      ctx.stroke();
    }
  }

  function drawConstruction(sol) {
    if (!sol || sol.type !== 'steiner') return;
    // Active Dubins turning circles C1, C2, C3.
    sol.branches.forEach((b, i) => {
      strokeCircle(b.c, state.r, '#2b5d8a', 1.3, 0.45, [5, 4]);
      drawDot(b.c, 3, '#2b5d8a', null);
      drawLabel(toScreen(b.c), 'c' + (i + 1), '#2b5d8a', 6, -6);
    });
    // Auxiliary circle through c1, c2, m.
    if (sol.auxCircle && sol.auxCircle.R < 30) {
      strokeCircle({ x: sol.auxCircle.cx, y: sol.auxCircle.cy }, sol.auxCircle.R, '#134f5c', 1.2, 0.45, [3, 4]);
    }
    // Melzak point m and Melzak circle (radius 2r for even topology).
    if (sol.rm > 1e-4) {
      strokeCircle(sol.m, sol.rm, '#741b47', 1.4, 0.55, [4, 4]);
    }
    drawDot(sol.m, 3.8, '#741b47', null);
    drawLabel(toScreen(sol.m), 'm', '#741b47', 7, 13);

    // Simpson line from m' to t3.
    strokePolyline([sol.mPrime, sol.branches[2].t], '#741b47', 1.2, 0.55, [4, 3]);

    // Theorem 1 limacon locus for (c1, c2).
    const lim = DubinsSteiner.limaconCurve(
      sol.branches[0].c,
      sol.branches[1].c,
      sol.sigs[0],
      sol.sigs[1],
      state.r,
      sol.eta,
      sol.alphas
    );
    strokePolyline(lim.all, '#674ea7', 1.2, 0.35, [3, 4]);
    lim.feasible.forEach((arc) => strokePolyline(arc, '#674ea7', 2.0, 0.78));
  }

  function drawChart() {
    const w = chart.clientWidth, h = chart.clientHeight;
    if (!w || !h) return;
    const dpr = window.devicePixelRatio || 1;
    chart.width = w * dpr;
    chart.height = h * dpr;
    cc.setTransform(dpr, 0, 0, dpr, 0, 0);
    cc.clearRect(0, 0, w, h);

    const rMin = 0.05, rMax = 2.0, N = 80;
    const rs = [], steinerVals = [], spanVals = [];
    const euclidLen = result.euclidean.length;
    const sweepKey = state.terminals.map((p) => [p.x, p.y, p.th, p.z].map((v) => v.toFixed(3)).join(',')).join(';');
    if (!drawChart._cache || drawChart._cache.key !== sweepKey) {
      const cRs = [], cSt = [], cSp = [];
      for (let i = 0; i <= N; i++) {
        const rv = rMin + ((rMax - rMin) * i) / N;
        const res = DubinsSteiner.solveAll(state.terminals[0], state.terminals[1], state.terminals[2], rv);
        cRs.push(rv); cSt.push(res.best.length); cSp.push(res.spanning.length);
      }
      drawChart._cache = { key: sweepKey, rs: cRs, steinerVals: cSt, spanVals: cSp };
    }
    rs.push(...drawChart._cache.rs);
    steinerVals.push(...drawChart._cache.steinerVals);
    spanVals.push(...drawChart._cache.spanVals);

    const allVals = steinerVals.concat(spanVals, [euclidLen]).filter(Number.isFinite);
    const lo = Math.min(...allVals) * 0.96;
    const hi = Math.max(...allVals) * 1.03;
    const padL = 52, padR = 16, padT = 14, padB = 26;
    const xOf = (rv) => padL + ((w - padL - padR) * (rv - rMin)) / (rMax - rMin);
    const yOf = (v) => h - padB - ((h - padT - padB) * (v - lo)) / Math.max(1e-6, hi - lo);

    // Axes and labels (plain ASCII).
    cc.strokeStyle = '#c9c3b5';
    cc.lineWidth = 1;
    cc.beginPath();
    cc.moveTo(padL, padT);
    cc.lineTo(padL, h - padB);
    cc.lineTo(w - padR, h - padB);
    cc.stroke();

    cc.font = '12px serif';
    cc.fillStyle = '#1c1c1c';
    cc.fillText(hi.toFixed(1), 6, padT + 4);
    cc.fillText(lo.toFixed(1), 6, h - padB + 4);
    cc.fillText('0.05', xOf(rMin) - 8, h - 7);
    cc.fillText('2.0', xOf(rMax) - 18, h - 7);
    cc.fillText('turning radius r', w / 2 - 42, h - 7);

    // Euclidean Steiner reference line.
    cc.strokeStyle = '#7a8490';
    cc.lineWidth = 1.5;
    cc.setLineDash([4, 4]);
    cc.beginPath();
    cc.moveTo(padL, yOf(euclidLen));
    cc.lineTo(w - padR, yOf(euclidLen));
    cc.stroke();
    cc.setLineDash([]);

    // Dubins spanning tree curve.
    cc.strokeStyle = '#0b5394';
    cc.lineWidth = 1.6;
    cc.setLineDash([6, 4]);
    cc.beginPath();
    rs.forEach((rv, i) => {
      const x = xOf(rv), y = yOf(spanVals[i]);
      if (i === 0) cc.moveTo(x, y);
      else cc.lineTo(x, y);
    });
    cc.stroke();
    cc.setLineDash([]);

    // Shortest curvature-constrained network curve.
    cc.strokeStyle = '#a4450f';
    cc.lineWidth = 2.2;
    cc.beginPath();
    rs.forEach((rv, i) => {
      const x = xOf(rv), y = yOf(steinerVals[i]);
      if (i === 0 || Math.abs(steinerVals[i] - steinerVals[i - 1]) > 1.5) cc.moveTo(x, y);
      else cc.lineTo(x, y);
    });
    cc.stroke();

    // Current r marker.
    const sel = result.candidates[picked] || result.best;
    if (sel) {
      cc.fillStyle = '#a4450f';
      cc.beginPath();
      cc.arc(xOf(state.r), yOf(Math.min(hi, Math.max(lo, sel.length))), 4.5, 0, TAU);
      cc.fill();
    }

    // Legend box.
    const items = [
      { label: 'Curvature Steiner', color: '#a4450f', dash: null, lw: 2.2 },
      { label: 'Dubins spanning', color: '#0b5394', dash: [6, 4], lw: 1.6 },
      { label: 'Euclidean Steiner', color: '#7a8490', dash: [4, 4], lw: 1.5 },
    ];
    const boxW = 148, boxH = 10 + items.length * 16;
    const bx = padL + 10, by = padT + 4;
    cc.fillStyle = 'rgba(250, 248, 242, 0.9)';
    cc.fillRect(bx, by, boxW, boxH);
    cc.strokeStyle = '#c9c3b5';
    cc.lineWidth = 1;
    cc.strokeRect(bx, by, boxW, boxH);
    cc.font = '12px serif';
    items.forEach((it, idx) => {
      const ly = by + 13 + idx * 16;
      cc.strokeStyle = it.color;
      cc.lineWidth = it.lw;
      if (it.dash) cc.setLineDash(it.dash);
      cc.beginPath();
      cc.moveTo(bx + 8, ly - 3);
      cc.lineTo(bx + 28, ly - 3);
      cc.stroke();
      if (it.dash) cc.setLineDash([]);
      cc.fillStyle = '#1c1c1c';
      cc.fillText(it.label, bx + 34, ly + 1);
    });
  }

  function candLabel(s) {
    if (s.type === 'spanning') return 'MST (span)';
    return s.code + ' (' + s.topology + ')';
  }

  function buildCandList() {
    const box = $('cand-list');
    box.textContent = '';
    result.candidates.forEach((s, i) => {
      const b = document.createElement('button');
      b.type = 'button';
      b.className = 'btn secondary';
      b.style.cssText = 'display:flex;justify-content:space-between;align-items:center;gap:8px;width:100%;padding:2px 8px;font-family:var(--font-mono);font-size:0.75rem;white-space:nowrap;'
        + (i === picked ? 'border-color:#a4450f;color:#a4450f;' : '');
      const name = document.createElement('span');
      const mark = document.createElement('span');
      const cost = document.createElement('span');
      name.style.textAlign = 'left';
      cost.style.flex = 'none';
      mark.textContent = '\u25A0 ';
      mark.style.color = i === picked ? '#a4450f' : COLORS[i % COLORS.length];
      name.append(mark, candLabel(s));
      cost.textContent = s.length.toFixed(3);
      b.append(name, cost);
      b.addEventListener('click', () => {
        picked = i;
        buildCandList();
        render();
      });
      box.appendChild(b);
    });
  }

  function render() {
    drawGrid();
    if (!result) return;
    const sel = result.candidates[picked] || result.best;

    // 1. Optional Euclidean Steiner tree (dashed gray).
    if ($('show-euclid').checked) {
      result.euclidean.segments.forEach((seg) => {
        strokePolyline(seg, '#7a8490', 2.0, 0.78, [5, 5]);
      });
      drawDot(result.euclidean.sp, 4.5, '#7a8490', '#faf8f2', 1.5);
      drawLabel(toScreen(result.euclidean.sp), 'sE', '#555555', 8, 15);
    }

    // 2. Optional Dubins spanning tree (dashed blue).
    if ($('show-spanning').checked && sel.type !== 'spanning') {
      const spanLines = DubinsSteiner.sampleNetwork(result.spanning, state.terminals, state.r, 0.05);
      spanLines.forEach((pts) => strokePolyline(pts, '#0b5394', 2.1, 0.72, [7, 5]));
    }

    // 3. Optional other valid topologies.
    if ($('show-others').checked) {
      result.candidates.forEach((c, i) => {
        if (i === picked || c.type === 'spanning') return;
        const lines = DubinsSteiner.sampleNetwork(c, state.terminals, state.r, 0.08);
        lines.forEach((pts) => strokePolyline(pts, COLORS[i % COLORS.length], 1.3, 0.42, [7, 6]));
      });
    }

    // 4. Optional Melzak construction and Theorem 1 limacon.
    if ($('show-construction').checked && sel.type === 'steiner') {
      drawConstruction(sel);
    } else if (sel.type === 'steiner') {
      // Subtle turning-circle hints on active branches even when construction is off.
      sel.branches.forEach((b) => strokeCircle(b.c, state.r, '#2b5d8a', 1.0, 0.2, [4, 4]));
    }

    // 5. Selected curvature-constrained network (bold orange).
    const activeLines = DubinsSteiner.sampleNetwork(sel, state.terminals, state.r, 0.04);
    activeLines.forEach((pts) => strokePolyline(pts, '#a4450f', 3.2, 1, sel.length > result.candidates[0].length + 1e-6 ? [7, 6] : undefined));

    if (sel.type === 'steiner') {
      sel.branches.forEach((b) => drawDot(b.t, 3.6, '#ffffff', '#a4450f', 2));
      drawDot(sel.sp, 6.2, '#ffffff', '#a4450f', 2.6);
      drawLabel(toScreen(sel.sp), "s'", '#a4450f', 10, -10);
    }

    // 6. Directed terminals p1, p2, p3 on top.
    state.terminals.forEach((t, i) => drawTerminal(t, 'p' + (i + 1) + (result.flat ? '' : ' (z = ' + t.z.toFixed(1) + ')')));

    // 7. Plain-ASCII readouts and numerical curvature check.
    const curv = DubinsSteiner.verifyCurvature(activeLines, state.r);
    const euLen = result.euclidean.length;
    const spLen = result.spanning.length;
    const pctOverEu = euLen > 1e-9 ? ((sel.length - euLen) / euLen) * 100 : 0;
    const diffSpan = spLen - sel.length;
    const pctSaveSpan = spLen > 1e-9 ? (diffSpan / spLen) * 100 : 0;

    $('topo-out').textContent = candLabel(sel);
    $('len-out').textContent = sel.length.toFixed(3) + ' units';
    $('euclid-out').textContent = euLen.toFixed(3) + ' (' + (pctOverEu >= 0 ? '+' : '') + pctOverEu.toFixed(1) + '%)';
    if (Math.abs(diffSpan) < 1e-4) {
      $('span-out').textContent = spLen.toFixed(3) + ' (same)';
    } else if (diffSpan > 0) {
      $('span-out').textContent = spLen.toFixed(3) + ' (-' + pctSaveSpan.toFixed(1) + '%)';
    } else {
      $('span-out').textContent = spLen.toFixed(3) + ' (+' + (-pctSaveSpan).toFixed(1) + '%)';
    }
    if (sel.type === 'steiner') {
      const degs = sel.angles.map((a) => ((a * 180) / Math.PI).toFixed(0)).join(', ');
      $('angles-out').textContent = degs + ' deg';
      $('zs-out').textContent = sel.z.toFixed(3);
      $('grad-out').textContent = sel.gradients.map((g) => g.toFixed(3)).join(', ');
    } else {
      $('angles-out').textContent = 'n/a (spanning)';
      $('zs-out').textContent = 'n/a';
      $('grad-out').textContent = 'n/a';
    }
    $('curv-out').textContent = curv.maxKappa.toFixed(3) + ' <= ' + curv.bound.toFixed(3) + (curv.ok ? ' (ok)' : ' (check)');

    drawChart();
  }

  function update() {
    result = DubinsSteiner.solveAll(state.terminals[0], state.terminals[1], state.terminals[2], state.r);
    picked = 0;
    buildCandList();
    render();
  }

  function syncSliders() {
    [1, 2, 3].forEach((i) => {
      $('z' + i).value = state.terminals[i - 1].z;
      $('z' + i + '-val').textContent = state.terminals[i - 1].z.toFixed(1);
    });
    $('radius').value = state.r.toFixed(2);
    $('radius-val').textContent = state.r.toFixed(2);
  }

  function resize() {
    const dpr = window.devicePixelRatio || 1;
    const w = width();
    canvas.width = canvas.height = w * dpr;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    render();
  }

  // Pointer drag interaction for terminal positions and heading handles.
  let drag = null;
  function pointer(e) {
    const rect = canvas.getBoundingClientRect();
    const t = e.touches ? e.touches[0] : e;
    return { x: t.clientX - rect.left, y: t.clientY - rect.top };
  }

  function down(e) {
    const pt = pointer(e);
    for (const [mode, reach] of [['rotate', 14], ['move', 0.72 * k()]]) {
      for (let i = 0; i < state.terminals.length; i++) {
        const c = state.terminals[i];
        const p = toScreen(c);
        const h = mode === 'rotate' ? 0.95 * k() : 0;
        const hx = p.x + h * Math.cos(c.th);
        const hy = p.y - h * Math.sin(c.th);
        if (Math.hypot(pt.x - hx, pt.y - hy) < reach) {
          drag = { index: i, mode };
          e.preventDefault();
          return;
        }
      }
    }
  }

  function move(e) {
    if (!drag) return;
    e.preventDefault();
    const pt = pointer(e);
    const c = state.terminals[drag.index];
    const x = (pt.x - width() / 2) / k();
    const y = (width() / 2 - pt.y) / k();
    if (drag.mode === 'move') {
      c.x = Math.max(-HALF + 0.3, Math.min(HALF - 0.3, x));
      c.y = Math.max(-HALF + 0.3, Math.min(HALF - 0.3, y));
    } else {
      c.th = Math.atan2(y - c.y, x - c.x);
    }
    update();
  }

  canvas.addEventListener('mousedown', down);
  window.addEventListener('mousemove', move);
  window.addEventListener('mouseup', () => { drag = null; });
  canvas.addEventListener('touchstart', down, { passive: false });
  window.addEventListener('touchmove', move, { passive: false });
  window.addEventListener('touchend', () => { drag = null; });
  window.addEventListener('resize', resize);

  $('radius').addEventListener('input', () => {
    state.r = parseFloat($('radius').value);
    $('radius-val').textContent = state.r.toFixed(2);
    update();
  });

  [1, 2, 3].forEach((i) => {
    $('z' + i).addEventListener('input', () => {
      state.terminals[i - 1].z = parseFloat($('z' + i).value);
      $('z' + i + '-val').textContent = state.terminals[i - 1].z.toFixed(1);
      update();
    });
  });

  $('preset').addEventListener('change', () => {
    state = clonePreset($('preset').value);
    syncSliders();
    update();
  });

  ['show-euclid', 'show-spanning', 'show-construction', 'show-others'].forEach((id) => {
    $(id).addEventListener('change', render);
  });

  $('reset-btn').addEventListener('click', () => {
    $('preset').value = 'equilateral';
    state = clonePreset('equilateral');
    syncSliders();
    update();
  });

  // Expose debug handle for automated numerical verification.
  window.DubinsSteinerApp = {
    getState: () => state,
    getResult: () => result,
    setPreset: (key) => {
      $('preset').value = key;
      state = clonePreset(key);
      syncSliders();
      update();
    },
  };

  state = clonePreset($('preset').value);
  syncSliders();
  update();
  resize();

  (window.__dubinsShareProviders = window.__dubinsShareProviders || []).push({
    get: () => ({ terms: state.terminals.map((t) => [t.x, t.y, t.th, t.z]) }),
    set: (p, params) => {
      const raw = params ? params.get('terms') : p.terms;
      if (typeof raw !== 'string' || !raw) return;
      const clamp = (v) => Math.max(-HALF + 0.3, Math.min(HALF - 0.3, v));
      const rows = raw.split(';').map((s) => s.split(',').map(parseFloat))
        .filter((a) => (a.length === 3 || a.length === 4) && a.every(Number.isFinite));
      if (rows.length === 3) {
        state.terminals = rows.map(([x, y, th, z]) => ({ x: clamp(x), y: clamp(y), th, z: z || 0 }));
        syncSliders();
        update();
      }
    },
  });
  if (window.DubinsShare && window.DubinsShare.sync) window.DubinsShare.sync();

  (window.__dubinsA11yMarkers = window.__dubinsA11yMarkers || []).push({
    canvas,
    getMarkers: () => state.terminals.map((t, idx) => ({
      id: 'p' + (idx + 1),
      label: 'Terminal p' + (idx + 1),
      step: 0.35,
      canRotate: true,
      screen: () => toScreen(state.terminals[idx]),
      pos: () => ({ x: state.terminals[idx].x, y: state.terminals[idx].y, th: state.terminals[idx].th }),
      move: (dx, dy) => {
        const c = state.terminals[idx];
        c.x = Math.max(-HALF + 0.3, Math.min(HALF - 0.3, c.x + dx));
        c.y = Math.max(-HALF + 0.3, Math.min(HALF - 0.3, c.y + dy));
        update();
      },
      rotate: (dth) => { state.terminals[idx].th += dth; update(); },
    })),
  });
  if (window.DubinsA11y && window.DubinsA11y.flush) window.DubinsA11y.flush();
})();
