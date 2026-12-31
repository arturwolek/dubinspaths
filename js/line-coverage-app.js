// Interactive visualizer for capacitated line coverage with Dubins turning costs
// and smooth corner transitions (Agarwal and Akella 2024).

(function () {
  const $ = (id) => document.getElementById(id);
  const HALF = 6;
  const TAU = 2 * Math.PI;
  const COLORS = ['#a4450f', '#0b5394', '#38761d', '#7a3b8c', '#b45f06', '#134f5c', '#990000'];

  const canvas = $('canvas');
  const ctx = canvas.getContext('2d');
  const width = () => canvas.getBoundingClientRect().width;
  const scale = () => width() / (2 * HALF);
  const toScreen = (p) => ({ x: width() / 2 + p.x * scale(), y: width() / 2 - p.y * scale() });

  const PRESETS = LineCoverage.presets();
  let state = null;
  let result = null;
  let drag = null;
  let hover = null;

  function loadScene(key) {
    const src = PRESETS[key] || PRESETS.grid;
    state = {
      key,
      depot: { x: src.depot.x, y: src.depot.y, th: src.depot.th },
      nodes: src.nodes.map((n) => ({ x: n.x, y: n.y })),
      edges: src.edges.map((e) => [e[0], e[1]]),
    };
  }

  function depotHandle() {
    const len = 1.05;
    return {
      x: state.depot.x + len * Math.cos(state.depot.th),
      y: state.depot.y + len * Math.sin(state.depot.th),
    };
  }

  function drawLine(pts, color, lw, dash) {
    if (!pts || pts.length < 2) return;
    ctx.strokeStyle = color;
    ctx.lineWidth = lw;
    ctx.lineCap = 'round';
    ctx.lineJoin = 'round';
    ctx.setLineDash(dash || []);
    ctx.beginPath();
    for (let i = 0; i < pts.length; i++) {
      const p = toScreen(pts[i]);
      if (i === 0) ctx.moveTo(p.x, p.y);
      else ctx.lineTo(p.x, p.y);
    }
    ctx.stroke();
    ctx.setLineDash([]);
  }

  function drawArrow(x, y, th, color, size) {
    const p = toScreen({ x, y });
    const ang = -th;
    ctx.save();
    ctx.translate(p.x, p.y);
    ctx.rotate(ang);
    ctx.fillStyle = color;
    ctx.beginPath();
    ctx.moveTo(size, 0);
    ctx.lineTo(-size * 0.7, -size * 0.58);
    ctx.lineTo(-size * 0.7, size * 0.58);
    ctx.closePath();
    ctx.fill();
    ctx.restore();
  }

  function drawDot(q, fill, radius, stroke, sw) {
    const p = toScreen(q);
    ctx.beginPath();
    ctx.arc(p.x, p.y, radius, 0, TAU);
    if (fill) { ctx.fillStyle = fill; ctx.fill(); }
    if (stroke) { ctx.strokeStyle = stroke; ctx.lineWidth = sw || 1.5; ctx.stroke(); }
  }

  function drawDepot() {
    const h = depotHandle();
    drawLine([state.depot, h], '#888888', 1.4);
    drawDot(h, hover === 'turn' ? '#a4450f' : '#888888', 5, '#faf8f2', 1.2);
    const p = toScreen(state.depot);
    const s = 6.5;
    ctx.fillStyle = '#1c1c1c';
    ctx.strokeStyle = '#faf8f2';
    ctx.lineWidth = 2;
    ctx.fillRect(p.x - s, p.y - s, 2 * s, 2 * s);
    ctx.strokeRect(p.x - s, p.y - s, 2 * s, 2 * s);
  }

  function render() {
    const w = width();
    ctx.clearRect(0, 0, w, w);

    // Coordinate grid
    for (let g = -HALF; g <= HALF; g++) {
      drawLine([{ x: g, y: -HALF }, { x: g, y: HALF }], '#e2ded3', 1);
      drawLine([{ x: -HALF, y: g }, { x: HALF, y: g }], '#e2ded3', 1);
    }

    // Light underlay of required network edges (shows trimmed corners when smooth turns active)
    for (const [u, v] of state.edges) {
      drawLine([state.nodes[u], state.nodes[v]], '#cfc9bb', 2.0);
    }

    const showDeadhead = $('show-deadhead').checked;

    // Pass 1: deadheading Dubins transitions
    if (showDeadhead && result) {
      result.routes.forEach((rt, idx) => {
        const color = COLORS[idx % COLORS.length];
        for (const leg of rt.legs) {
          if (leg.type !== 'deadhead' || leg.length < 1e-6) continue;
          drawLine(leg.points, color, 1.5, [5, 4]);
          if (leg.length > 0.7 && leg.points.length >= 4) {
            const mid = leg.points[Math.floor(leg.points.length / 2)];
            drawArrow(mid.x, mid.y, mid.th, color, 5.2);
          }
        }
      });
    }

    // Pass 2: serviced straight segments and smooth corner arcs
    if (result) {
      result.routes.forEach((rt, idx) => {
        const color = COLORS[idx % COLORS.length];
        for (const leg of rt.legs) {
          if (leg.type === 'service') {
            drawLine(leg.points, color, 3.6);
            const a = leg.points[0], b = leg.points[1];
            const mx = 0.5 * (a.x + b.x);
            const my = 0.5 * (a.y + b.y);
            drawArrow(mx, my, a.th, '#faf8f2', 8.5);
            drawArrow(mx, my, a.th, color, 6.8);
          } else if (leg.type === 'smooth') {
            drawLine(leg.points, color, 3.0);
          }
        }
      });
    }

    // Pass 3: draggable network vertices
    state.nodes.forEach((node, idx) => {
      const isHot = (drag && drag.type === 'node' && drag.index === idx) ||
        (hover && hover.type === 'node' && hover.index === idx);
      drawDot(node, isHot ? '#f3dfd2' : '#faf8f2', isHot ? 6 : 4.5, isHot ? '#a4450f' : '#333333', 1.8);
    });

    // Pass 4: depot and heading handle
    drawDepot();

    // Update plain-ASCII readouts
    if (result) {
      const k = result.routeCount;
      const capStr = Number.isFinite(result.capacity)
        ? result.capacity.toFixed(2) + ' units'
        : 'unconstrained';
      $('cap-val').textContent = Number.isFinite(result.capacity)
        ? result.capacity.toFixed(1) + ' (' + Math.round(parseFloat($('cap-frac').value) * 100) + '%)'
        : 'unconstrained';
      $('routes-out').textContent = k + (k === 1 ? ' route' : ' routes') + ' (Q = ' + capStr + ')';
      $('service-out').textContent = (result.serviceLen + result.smoothLen).toFixed(2) + ' units' +
        (result.smoothCount > 0 ? ' (' + result.smoothCount + ' smooth)' : '');
      $('deadhead-out').textContent = result.deadheadLen.toFixed(2) + ' units';
      $('total-out').textContent = result.totalLen.toFixed(2) + ' units';
      if (result.optGapPct !== null) {
        $('gap-out').textContent = result.optGapPct < 1e-6
          ? '0.00% (exact opt ' + result.exactTotalLen.toFixed(2) + ')'
          : '+' + result.optGapPct.toFixed(2) + '% vs exact opt (' + result.exactTotalLen.toFixed(2) + ')';
      } else {
        $('gap-out').textContent = 'n/a';
      }

      const errStr = result.maxPoseErr < 1e-12 ? '< 1e-12' : result.maxPoseErr.toExponential(1);
      $('verify-out').textContent =
        'covered ' + result.coveredCount + '/' + result.edgeCount +
        ' edges (' + result.components + ' comp.), |u| <= ' + result.maxCurvature.toFixed(2) +
        ', closure err ' + errStr;

      $('table-out').innerHTML = result.routes.map((rt, i) =>
        '<div style="color:' + COLORS[i % COLORS.length] + '">' +
        'route ' + (i + 1) + ': ' + rt.order.length +
        (rt.order.length === 1 ? ' edge' : ' edges') +
        ', len ' + rt.totalLen.toFixed(2) +
        ' (dh ' + rt.deadheadLen.toFixed(2) + ')</div>'
      ).join('');
    }
  }

  function update() {
    const r = parseFloat($('radius').value);
    const capFrac = parseFloat($('cap-frac').value);
    const deltaMax = parseFloat($('delta-max').value);
    const algo = $('algo').value;
    $('radius-val').textContent = r.toFixed(2);
    $('delta-val').textContent = deltaMax.toFixed(2);
    result = LineCoverage.solve({
      nodes: state.nodes,
      edges: state.edges,
      depot: state.depot,
      r,
      capacityFraction: capFrac,
      deltaMax,
      algo,
    });
    render();
  }

  let pending = false;
  function schedule() {
    if (pending) return;
    pending = true;
    requestAnimationFrame(() => { pending = false; update(); });
  }

  function resize() {
    const dpr = window.devicePixelRatio || 1;
    const w = width();
    if (!w) return;
    canvas.width = Math.round(w * dpr);
    canvas.height = Math.round(w * dpr);
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    if (result) render();
  }

  function worldPos(e) {
    const box = canvas.getBoundingClientRect();
    const pt = e.touches ? e.touches[0] : e;
    const clamp = (v) => Math.max(-5.5, Math.min(5.5, v));
    return {
      x: clamp((pt.clientX - box.left - width() / 2) / scale()),
      y: clamp((width() / 2 - (pt.clientY - box.top)) / scale()),
    };
  }

  function pickTarget(q) {
    const reach = Math.max(15 / scale(), 0.36);
    const dHandle = Math.hypot(q.x - depotHandle().x, q.y - depotHandle().y);
    if (dHandle < reach) return { type: 'turn' };
    const dDepot = Math.hypot(q.x - state.depot.x, q.y - state.depot.y);
    if (dDepot < reach) return { type: 'depot' };
    let bestIdx = -1, bestDist = reach;
    for (let i = 0; i < state.nodes.length; i++) {
      const d = Math.hypot(q.x - state.nodes[i].x, q.y - state.nodes[i].y);
      if (d < bestDist) { bestDist = d; bestIdx = i; }
    }
    if (bestIdx >= 0) return { type: 'node', index: bestIdx };
    return null;
  }

  function minIncidentLength(idx, x, y) {
    let minLen = Infinity;
    for (const [u, v] of state.edges) {
      if (u === idx || v === idx) {
        const other = state.nodes[u === idx ? v : u];
        const d = Math.hypot(x - other.x, y - other.y);
        if (d < minLen) minLen = d;
      }
    }
    return minLen;
  }

  function onDown(e) {
    const q = worldPos(e);
    drag = pickTarget(q);
    if (drag) e.preventDefault();
  }

  function onMove(e) {
    const q = worldPos(e);
    if (!drag) {
      const h = pickTarget(q);
      const changed = JSON.stringify(h) !== JSON.stringify(hover);
      hover = h;
      canvas.style.cursor = h ? 'grab' : 'default';
      if (changed && result) render();
      return;
    }
    e.preventDefault();
    if (drag.type === 'depot') {
      state.depot.x = q.x;
      state.depot.y = q.y;
    } else if (drag.type === 'turn') {
      state.depot.th = Math.atan2(q.y - state.depot.y, q.x - state.depot.x);
    } else if (drag.type === 'node') {
      if (minIncidentLength(drag.index, q.x, q.y) >= 0.5) {
        state.nodes[drag.index].x = q.x;
        state.nodes[drag.index].y = q.y;
      }
    }
    schedule();
  }

  function onUp() {
    drag = null;
  }

  canvas.addEventListener('mousedown', onDown);
  window.addEventListener('mousemove', onMove);
  window.addEventListener('mouseup', onUp);
  canvas.addEventListener('touchstart', onDown, { passive: false });
  window.addEventListener('touchmove', onMove, { passive: false });
  window.addEventListener('touchend', onUp);
  window.addEventListener('resize', resize);

  $('scene').addEventListener('change', () => { loadScene($('scene').value); update(); });
  $('algo').addEventListener('change', update);
  $('cap-frac').addEventListener('input', schedule);
  $('radius').addEventListener('input', schedule);
  $('delta-max').addEventListener('input', schedule);
  $('show-deadhead').addEventListener('change', render);
  $('reset-btn').addEventListener('click', () => {
    $('scene').value = 'corridor';
    $('algo').value = 'exact';
    $('cap-frac').value = '0.6';
    $('radius').value = '0.6';
    $('delta-max').value = '0.35';
    $('show-deadhead').checked = true;
    loadScene('corridor');
    update();
  });

  loadScene($('scene').value);
  resize();
  update();

  const clampLC = (v) => Math.max(-5.5, Math.min(5.5, v));
  (window.__dubinsShareProviders = window.__dubinsShareProviders || []).push({
    get: () => ({
      depot: [state.depot.x, state.depot.y, state.depot.th],
      nodes: state.nodes.map((n) => [n.x, n.y]),
    }),
    set: (p) => {
      let changed = false;
      if (typeof p.depot === 'string' && p.depot) {
        const d = p.depot.split(',').map(Number);
        if (d.length === 3 && d.every(Number.isFinite)) {
          state.depot.x = clampLC(d[0]);
          state.depot.y = clampLC(d[1]);
          state.depot.th = d[2];
          changed = true;
        }
      }
      if (typeof p.nodes === 'string' && p.nodes) {
        const rows = p.nodes.split(';').map((item) => item.split(',').map(Number));
        if (rows.length === state.nodes.length && rows.every((a) => a.length === 2 && a.every(Number.isFinite))) {
          rows.forEach((xy, i) => {
            state.nodes[i].x = clampLC(xy[0]);
            state.nodes[i].y = clampLC(xy[1]);
          });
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
        id: 'depot', label: 'Depot pose', step: 0.25, rotStep: Math.PI / 18,
        screen: () => toScreen(state.depot), pos: () => state.depot, canRotate: true,
        move: (dx, dy) => {
          state.depot.x = clampLC(state.depot.x + dx);
          state.depot.y = clampLC(state.depot.y + dy);
          update();
        },
        rotate: (dth) => { state.depot.th += dth; update(); },
      },
      ...state.nodes.slice(0, 11).map((n, i) => ({
        id: 'node-' + i, label: 'Vertex ' + (i + 1), step: 0.25,
        screen: () => toScreen(state.nodes[i]), pos: () => state.nodes[i], canRotate: false,
        move: (dx, dy) => {
          if (!state.nodes[i]) return;
          const nx = clampLC(state.nodes[i].x + dx);
          const ny = clampLC(state.nodes[i].y + dy);
          if (minIncidentLength(i, nx, ny) >= 0.5) {
            state.nodes[i].x = nx;
            state.nodes[i].y = ny;
            update();
          }
        },
      })),
    ],
  });
  if (window.DubinsA11y && window.DubinsA11y.flush) window.DubinsA11y.flush();
})();
