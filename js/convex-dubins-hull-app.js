// Interactive visualizer for shortest closed convex curves of bounded curvature.

(function () {
  'use strict';

  const $ = (id) => document.getElementById(id);
  const HALF = 6;
  const TAU = 2 * Math.PI;
  const canvas = $('canvas');
  const ctx = canvas.getContext('2d');
  const chart = $('chart');
  const cc = chart ? chart.getContext('2d') : null;

  const width = () => canvas.getBoundingClientRect().width;
  const scale = () => width() / (2 * HALF);
  const toScreen = (p) => ({
    x: width() / 2 + p.x * scale(),
    y: width() / 2 - p.y * scale(),
  });
  const toWorld = (sx, sy) => ({
    x: (sx - width() / 2) / scale(),
    y: (width() / 2 - sy) / scale(),
  });

  // Presets ordered alphabetically to match the <select> menu.
  const PRESETS = {
    acute: {
      r: 1.2,
      points: [
        { x: -3.2, y: -2.1 },
        { x: 3.4, y: -1.8 },
        { x: 0.1, y: 3.5 },
      ],
    },
    clustered: {
      r: 1.35,
      points: [
        { x: -3.4, y: -1.7 },
        { x: -2.8, y: -2.2 },
        { x: -3.7, y: -1.0 },
        { x: 2.35, y: -1.15 },
        { x: 3.6, y: -0.9 },
        { x: 2.8, y: -2.0 },
        { x: -0.4, y: 3.3 },
        { x: 0.5, y: 3.1 },
        { x: 0.1, y: 0.1 },
      ],
    },
    needle: {
      r: 1.3,
      points: [
        { x: -4.2, y: -0.35 },
        { x: 4.2, y: 0.35 },
        { x: 0.2, y: 0.75 },
        { x: -0.5, y: -0.55 },
      ],
    },
    pentagon: {
      r: 1.2,
      points: [0, 1, 2, 3, 4].map((i) => {
        const a = Math.PI / 2 + (i * TAU) / 5;
        return { x: 3.3 * Math.cos(a), y: 3.3 * Math.sin(a) };
      }),
    },
    star: {
      r: 1.3,
      points: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9].map((i) => {
        const rad = i % 2 === 0 ? 3.7 : 1.5;
        const a = Math.PI / 2 + (i * Math.PI) / 5;
        return { x: rad * Math.cos(a), y: rad * Math.sin(a) };
      }),
    },
  };

  let state = { r: 1.35, points: [] };
  let result = null;
  let hoveredIdx = -1;

  function clonePreset(key) {
    const p = PRESETS[key] || PRESETS.clustered;
    return {
      r: p.r,
      points: p.points.map((pt) => ({ x: pt.x, y: pt.y })),
    };
  }

  function strokePolyline(pts, color, lw, alpha, dash, closePath) {
    if (!pts || pts.length < 2) return;
    ctx.strokeStyle = color;
    ctx.lineWidth = lw;
    ctx.globalAlpha = alpha;
    ctx.lineCap = 'round';
    ctx.lineJoin = 'round';
    if (dash) ctx.setLineDash(dash);
    ctx.beginPath();
    for (let i = 0; i < pts.length; i++) {
      const p = toScreen(pts[i]);
      if (i === 0) ctx.moveTo(p.x, p.y);
      else ctx.lineTo(p.x, p.y);
    }
    if (closePath) ctx.closePath();
    ctx.stroke();
    if (dash) ctx.setLineDash([]);
    ctx.globalAlpha = 1;
  }

  function fillPolygon(pts, fillStyle) {
    if (!pts || pts.length < 3) return;
    ctx.fillStyle = fillStyle;
    ctx.beginPath();
    for (let i = 0; i < pts.length; i++) {
      const p = toScreen(pts[i]);
      if (i === 0) ctx.moveTo(p.x, p.y);
      else ctx.lineTo(p.x, p.y);
    }
    ctx.closePath();
    ctx.fill();
  }

  function strokeCircle(center, radius, color, lw, alpha, dash) {
    if (!(radius > 1e-4)) return;
    const p = toScreen(center);
    ctx.strokeStyle = color;
    ctx.lineWidth = lw;
    ctx.globalAlpha = alpha;
    if (dash) ctx.setLineDash(dash);
    ctx.beginPath();
    ctx.arc(p.x, p.y, radius * scale(), 0, TAU);
    ctx.stroke();
    if (dash) ctx.setLineDash([]);
    ctx.globalAlpha = 1;
  }

  function drawDot(pt, radius, fill, stroke, lw) {
    const p = toScreen(pt);
    ctx.fillStyle = fill;
    ctx.beginPath();
    ctx.arc(p.x, p.y, radius, 0, TAU);
    ctx.fill();
    if (stroke) {
      ctx.strokeStyle = stroke;
      ctx.lineWidth = lw || 1.8;
      ctx.stroke();
    }
  }

  function drawGrid() {
    ctx.clearRect(0, 0, width(), width());
    for (let g = -HALF; g <= HALF; g++) {
      strokePolyline([{ x: g, y: -HALF }, { x: g, y: HALF }], g ? '#dddddd' : '#999999', 1, 1);
      strokePolyline([{ x: -HALF, y: g }, { x: HALF, y: g }], g ? '#dddddd' : '#999999', 1, 1);
    }
  }

  function strokeOffsetCurve(curve, color, lw, alpha, dash) {
    if (!curve || !curve.elements || curve.elements.length === 0) return;
    const pts = ConvexDubinsHull.sampleCurve(curve, 0.04);
    strokePolyline(pts, color, lw, alpha, dash, false);
  }

  function drawChart() {
    if (!chart || !cc || !result || state.points.length === 0) return;
    const w = chart.clientWidth;
    const h = chart.clientHeight;
    if (!w || !h) return;
    const dpr = window.devicePixelRatio || 1;
    chart.width = w * dpr;
    chart.height = h * dpr;
    cc.setTransform(dpr, 0, 0, dpr, 0, 0);
    cc.clearRect(0, 0, w, h);

    const rMin = 0.1;
    const rMax = 5.0;
    const N = result.hull.length > 14 ? 24 : 72;
    const rs = [];
    const optVals = [];
    const minkVals = [];
    const circVals = [];
    const euLen = result.euclidLength;
    const rMec = result.mec.r;

    const sweepKey = state.points.map((p) => p.x.toFixed(3) + ',' + p.y.toFixed(3)).join(';');
    if (!drawChart._cache || drawChart._cache.key !== sweepKey) {
      const cRs = [], cOpt = [], cMink = [], cCirc = [];
      for (let i = 0; i <= N; i++) {
        const rv = rMin + ((rMax - rMin) * i) / N;
        const sol = ConvexDubinsHull.solve(state.points, rv);
        cRs.push(rv); cOpt.push(sol.optimalLength); cMink.push(sol.minkowskiLength); cCirc.push(TAU * rv);
      }
      drawChart._cache = { key: sweepKey, rs: cRs, optVals: cOpt, minkVals: cMink, circVals: cCirc };
    }
    rs.push(...drawChart._cache.rs);
    optVals.push(...drawChart._cache.optVals);
    minkVals.push(...drawChart._cache.minkVals);
    circVals.push(...drawChart._cache.circVals);

    const allVals = optVals.concat(minkVals, [euLen]);
    const lo = Math.max(0, Math.min(...allVals) * 0.92);
    const hi = Math.max(...allVals) * 1.04;
    const padL = 52, padR = 16, padT = 14, padB = 26;
    const xOf = (rv) => padL + ((w - padL - padR) * (rv - rMin)) / (rMax - rMin);
    const yOf = (v) => h - padB - ((h - padT - padB) * (v - lo)) / Math.max(1e-6, hi - lo);

    // Axes.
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
    cc.fillText('0.1', xOf(rMin) - 8, h - 7);
    cc.fillText('5.0', xOf(rMax) - 16, h - 7);
    cc.fillText('turning radius r', w / 2 - 42, h - 7);

    // Vertical marker at R_MEC if within chart range.
    if (rMec > rMin && rMec < rMax) {
      const xm = xOf(rMec);
      cc.strokeStyle = '#6b6b6b';
      cc.lineWidth = 1;
      cc.setLineDash([3, 3]);
      cc.beginPath();
      cc.moveTo(xm, padT);
      cc.lineTo(xm, h - padB);
      cc.stroke();
      cc.setLineDash([]);
      cc.fillStyle = '#444444';
      cc.fillText('R_MEC', Math.min(w - padR - 42, xm + 4), padT + 12);
    }

    // Euclidean hull perimeter reference line.
    cc.strokeStyle = '#7a8490';
    cc.lineWidth = 1.4;
    cc.setLineDash([4, 4]);
    cc.beginPath();
    cc.moveTo(padL, yOf(euLen));
    cc.lineTo(w - padR, yOf(euLen));
    cc.stroke();
    cc.setLineDash([]);

    // 2*pi*r lower bound.
    cc.strokeStyle = '#2e6b30';
    cc.lineWidth = 1.2;
    cc.setLineDash([2, 3]);
    cc.beginPath();
    for (let i = 0; i <= N; i++) {
      const x = xOf(rs[i]), y = yOf(Math.max(lo, circVals[i]));
      if (i === 0) cc.moveTo(x, y);
      else cc.lineTo(x, y);
    }
    cc.stroke();
    cc.setLineDash([]);

    // Minkowski r-offset perimeter.
    cc.strokeStyle = '#0b5394';
    cc.lineWidth = 1.6;
    cc.setLineDash([6, 4]);
    cc.beginPath();
    for (let i = 0; i <= N; i++) {
      const x = xOf(rs[i]), y = yOf(minkVals[i]);
      if (i === 0) cc.moveTo(x, y);
      else cc.lineTo(x, y);
    }
    cc.stroke();
    cc.setLineDash([]);

    // Optimal bounded-curvature tour length.
    cc.strokeStyle = '#a4450f';
    cc.lineWidth = 2.3;
    cc.beginPath();
    for (let i = 0; i <= N; i++) {
      const x = xOf(rs[i]), y = yOf(optVals[i]);
      if (i === 0) cc.moveTo(x, y);
      else cc.lineTo(x, y);
    }
    cc.stroke();

    // Current r dot.
    cc.fillStyle = '#a4450f';
    cc.beginPath();
    cc.arc(xOf(state.r), yOf(result.optimalLength), 4.5, 0, TAU);
    cc.fill();

    // Legend box (top-left).
    const items = [
      { label: 'Optimal tour', color: '#a4450f', dash: null, lw: 2.3 },
      { label: 'Minkowski r-offset', color: '#0b5394', dash: [6, 4], lw: 1.6 },
      { label: 'Euclidean hull', color: '#7a8490', dash: [4, 4], lw: 1.4 },
      { label: 'Circle 2*pi*r', color: '#2e6b30', dash: [2, 3], lw: 1.2 },
    ];
    const boxW = 148, boxH = 10 + items.length * 15;
    const bx = padL + 8, by = padT + 4;
    cc.fillStyle = 'rgba(250, 248, 242, 0.92)';
    cc.fillRect(bx, by, boxW, boxH);
    cc.strokeStyle = '#c9c3b5';
    cc.lineWidth = 1;
    cc.strokeRect(bx, by, boxW, boxH);
    cc.font = '11px serif';
    items.forEach((it, idx) => {
      const ly = by + 13 + idx * 15;
      cc.strokeStyle = it.color;
      cc.lineWidth = it.lw;
      if (it.dash) cc.setLineDash(it.dash);
      cc.beginPath();
      cc.moveTo(bx + 7, ly - 3);
      cc.lineTo(bx + 25, ly - 3);
      cc.stroke();
      if (it.dash) cc.setLineDash([]);
      cc.fillStyle = '#1c1c1c';
      cc.fillText(it.label, bx + 31, ly + 1);
    });
  }

  function render() {
    drawGrid();
    if (!result) return;

    const showEuclid = $('show-euclid').checked;
    const showMink = $('show-minkowski').checked;
    const showCenters = $('show-centers').checked;
    const showLabels = $('show-labels').checked;

    // 1. Light fill of optimal bounded-curvature region C*.
    const optPts = ConvexDubinsHull.sampleCurve(result.optimal, 0.04);
    if (optPts.length >= 3) {
      fillPolygon(optPts, 'rgba(164, 69, 15, 0.06)');
    }

    // 2. Optional Minkowski r-offset P + B_r (dashed blue).
    if (showMink && result.minkowski.elements.length > 0) {
      strokeOffsetCurve(result.minkowski, '#0b5394', 2.0, 0.72, [7, 5]);
    }

    // 3. Optional Euclidean convex hull P (dashed gray).
    if (showEuclid && result.hull.length >= 2) {
      if (result.hull.length >= 3) {
        fillPolygon(result.hull, 'rgba(122, 132, 144, 0.08)');
      }
      strokePolyline(result.hull, '#66707a', 1.8, 0.85, [5, 5], true);
    }

    // 4. Optional supporting turning-circle centers and inner core K*.
    if (showCenters && result.innerCenters.length > 0) {
      if (result.innerCenters.length >= 2) {
        strokePolyline(result.innerCenters, '#2e6b30', 1.3, 0.55, [3, 4], true);
      }
      for (let i = 0; i < result.innerCenters.length; i++) {
        const c = result.innerCenters[i];
        strokeCircle(c, state.r, '#2e6b30', 1.0, 0.26, [3, 4]);
        drawDot(c, 3.6, '#ffffff', '#2e6b30', 1.8);
      }
    }

    // 5. Optimal shortest bounded-curvature tour (solid bold orange).
    strokeOffsetCurve(result.optimal, '#a4450f', 3.2, 1.0, null);

    // Draw white-filled orange dots at arc-to-segment tangent transitions.
    if (result.optimal.segments.length > 0) {
      for (let i = 0; i < result.optimal.segments.length; i++) {
        const seg = result.optimal.segments[i];
        drawDot(seg.p0, 3.4, '#ffffff', '#a4450f', 1.8);
        drawDot(seg.p1, 3.4, '#ffffff', '#a4450f', 1.8);
      }
    }

    // 6. Input points S (highlight contact vertices in dark orange, interior points in dark gray).
    const activeSet = new Set();
    for (let i = 0; i < result.activeVertices.length; i++) {
      const av = result.activeVertices[i];
      for (let j = 0; j < state.points.length; j++) {
        if (Math.hypot(state.points[j].x - av.x, state.points[j].y - av.y) < 1e-6) {
          activeSet.add(j);
        }
      }
    }

    let meanX = 0, meanY = 0;
    for (let i = 0; i < state.points.length; i++) {
      meanX += state.points[i].x;
      meanY += state.points[i].y;
    }
    if (state.points.length > 0) {
      meanX /= state.points.length;
      meanY /= state.points.length;
    }

    for (let i = 0; i < state.points.length; i++) {
      const pt = state.points[i];
      const isAct = activeSet.has(i);
      const isHov = i === hoveredIdx;
      const rad = isHov ? 6.5 : 5.2;
      drawDot(pt, rad, isAct ? '#a4450f' : '#2b2b2b', '#faf8f2', 1.8);
      if (showLabels) {
        const sp = toScreen(pt);
        const vx = pt.x - meanX, vy = pt.y - meanY;
        const vd = Math.hypot(vx, vy);
        const ux = vd > 0.25 ? vx / vd : 0.7;
        const uy = vd > 0.25 ? vy / vd : 0.7;
        const lx = sp.x + ux * 14;
        const ly = sp.y - uy * 14;
        ctx.fillStyle = isAct ? '#7c3208' : '#333333';
        ctx.font = '600 13px serif';
        ctx.textAlign = ux < -0.3 ? 'right' : ux > 0.3 ? 'left' : 'center';
        ctx.textBaseline = uy > 0.3 ? 'bottom' : uy < -0.3 ? 'top' : 'middle';
        ctx.fillText('p' + (i + 1), lx, ly);
      }
    }
    ctx.textAlign = 'start';
    ctx.textBaseline = 'alphabetic';

    // 7. Plain-ASCII metrics readout.
    const saved = result.savedVsMinkowski;
    const pctSaved = result.minkowskiLength > 1e-9 ? (saved / result.minkowskiLength) * 100 : 0;
    const nArcs = result.optimal.arcs.filter((a) => a.sweep > 1e-4).length;
    const nSegs = result.optimal.segments.filter((g) => g.length > 1e-4).length;
    $('gap-out').textContent = result.dualityGap > 1e-12 ? result.dualityGap.toExponential(1) + ' units' : 'below 1e-12';

    $('regime-out').textContent = result.regime === 'mec' ? 'MEC circle' : 'Arc-tangent hull';
    $('len-out').textContent = result.optimalLength.toFixed(3) + ' units';
    $('euclid-out').textContent = result.euclidLength.toFixed(3) + ' units';
    $('mink-out').textContent = result.minkowskiLength.toFixed(3) + ' units';
    $('saved-out').textContent = saved.toFixed(3) + ' (-' + pctSaved.toFixed(1) + '%)';
    $('parts-out').textContent = nArcs + (nArcs === 1 ? ' arc, ' : ' arcs, ') + nSegs + (nSegs === 1 ? ' seg' : ' segs');
    $('mec-out').textContent = result.mec.r.toFixed(3) + ' units (' + state.points.length + ' pts)';

    drawChart();
  }

  function update() {
    result = ConvexDubinsHull.solve(state.points, state.r);
    render();
  }

  function syncSliders() {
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

  // Pointer interaction: drag points, click empty space to add, double-click or right-click to remove.
  let dragIdx = -1;
  let downPos = null;
  let moved = false;

  function pointer(e) {
    const rect = canvas.getBoundingClientRect();
    const t = e.touches ? e.touches[0] : e;
    return { x: t.clientX - rect.left, y: t.clientY - rect.top };
  }

  function hitPoint(sp, maxPx) {
    let best = -1, bestD = maxPx;
    for (let i = 0; i < state.points.length; i++) {
      const p = toScreen(state.points[i]);
      const d = Math.hypot(sp.x - p.x, sp.y - p.y);
      if (d < bestD) {
        bestD = d;
        best = i;
      }
    }
    return best;
  }

  function clampWorld(w) {
    return {
      x: Math.max(-HALF + 0.4, Math.min(HALF - 0.4, w.x)),
      y: Math.max(-HALF + 0.4, Math.min(HALF - 0.4, w.y)),
    };
  }

  function onDown(e) {
    if (e.button === 2) return; // right-click handled by contextmenu
    const sp = pointer(e);
    downPos = sp;
    moved = false;
    const idx = hitPoint(sp, 14);
    if (idx >= 0) {
      dragIdx = idx;
      e.preventDefault();
    }
  }

  function onMove(e) {
    const sp = pointer(e);
    if (dragIdx >= 0) {
      e.preventDefault();
      if (downPos && Math.hypot(sp.x - downPos.x, sp.y - downPos.y) > 4) moved = true;
      state.points[dragIdx] = clampWorld(toWorld(sp.x, sp.y));
      update();
      return;
    }
    if (!e.touches) {
      const h = hitPoint(sp, 14);
      if (h !== hoveredIdx) {
        hoveredIdx = h;
        canvas.style.cursor = h >= 0 ? 'grab' : 'crosshair';
        render();
      }
    }
  }

  function onUp(e) {
    if (dragIdx >= 0) {
      dragIdx = -1;
      downPos = null;
      return;
    }
    if (downPos && !moved && e.target === canvas && (!e.button || e.button === 0)) {
      const sp = pointer(e);
      if (Math.hypot(sp.x - downPos.x, sp.y - downPos.y) <= 5) {
        const hit = hitPoint(sp, 14);
        if (hit < 0 && state.points.length < 40) {
          state.points.push(clampWorld(toWorld(sp.x, sp.y)));
          update();
        }
      }
    }
    downPos = null;
  }

  canvas.addEventListener('mousedown', onDown);
  window.addEventListener('mousemove', onMove);
  window.addEventListener('mouseup', onUp);
  canvas.addEventListener('touchstart', onDown, { passive: false });
  window.addEventListener('touchmove', onMove, { passive: false });
  window.addEventListener('touchend', () => { dragIdx = -1; downPos = null; });

  canvas.addEventListener('dblclick', (e) => {
    const sp = pointer(e);
    const idx = hitPoint(sp, 16);
    if (idx >= 0 && state.points.length > 1) {
      state.points.splice(idx, 1);
      hoveredIdx = -1;
      update();
    }
  });

  canvas.addEventListener('contextmenu', (e) => {
    e.preventDefault();
    const sp = pointer(e);
    const idx = hitPoint(sp, 16);
    if (idx >= 0 && state.points.length > 1) {
      state.points.splice(idx, 1);
      hoveredIdx = -1;
      update();
    }
  });

  window.addEventListener('resize', resize);

  $('radius').addEventListener('input', () => {
    state.r = parseFloat($('radius').value);
    $('radius-val').textContent = state.r.toFixed(2);
    update();
  });

  $('preset').addEventListener('change', () => {
    state = clonePreset($('preset').value);
    syncSliders();
    update();
  });

  ['show-euclid', 'show-minkowski', 'show-centers', 'show-labels'].forEach((id) => {
    $(id).addEventListener('change', render);
  });

  $('remove-btn').addEventListener('click', () => {
    if (state.points.length > 1) {
      state.points.pop();
      hoveredIdx = -1;
      update();
    }
  });

  $('reset-btn').addEventListener('click', () => {
    state = clonePreset($('preset').value);
    syncSliders();
    update();
  });

  // Expose debug handle for automated verification.
  window.ConvexDubinsHullApp = {
    getState: () => state,
    getResult: () => result,
    setPreset: (key) => {
      $('preset').value = key;
      state = clonePreset(key);
      syncSliders();
      update();
    },
    setRadius: (r) => {
      state.r = r;
      syncSliders();
      update();
    },
  };

  state = clonePreset($('preset').value);
  syncSliders();
  update();
  resize();

  (window.__dubinsShareProviders = window.__dubinsShareProviders || []).push({
    get: () => ({ pts: state.points.map((pt) => [pt.x, pt.y]) }),
    set: (p, params) => {
      const raw = params ? params.get('pts') : p.pts;
      if (typeof raw === 'string' && raw) {
        const rows = raw.split(';').map((s) => s.split(',').map(parseFloat))
          .filter((a) => a.length === 2 && a.every(Number.isFinite));
        if (rows.length >= 1) {
          state.points = rows.slice(0, 40).map(([x, y]) => clampWorld({ x, y }));
          update();
        }
      }
    },
  });
  if (window.DubinsShare && window.DubinsShare.sync) window.DubinsShare.sync();

  (window.__dubinsA11yMarkers = window.__dubinsA11yMarkers || []).push({
    canvas,
    getMarkers: () => state.points.slice(0, 12).map((pt, idx) => ({
      id: 'pt-' + idx,
      label: 'Point ' + (idx + 1),
      step: 0.25,
      canRotate: false,
      screen: () => toScreen(pt),
      pos: () => ({ x: pt.x, y: pt.y }),
      move: (dx, dy) => {
        state.points[idx] = clampWorld({ x: pt.x + dx, y: pt.y + dy });
        update();
      },
    })),
  });
  if (window.DubinsA11y && window.DubinsA11y.flush) window.DubinsA11y.flush();
})();
