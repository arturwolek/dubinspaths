// Visualizer for the minimum time for a Dubins car to leave a convex polygon.

(function () {
  const $ = id => document.getElementById(id);
  const HALF = 6, TAU = 2 * Math.PI;
  const COLORS = ['#0b5394', '#38761d', '#741b47', '#7f6000', '#134f5c', '#674ea7', '#783f04', '#555555'];
  const canvas = $('canvas'), ctx = canvas.getContext('2d');
  const chart = $('chart'), cc = chart.getContext('2d');
  const width = () => canvas.getBoundingClientRect().width;
  const k = () => width() / (2 * HALF);
  const toScreen = p => ({ x: width() / 2 + p.x * k(), y: width() / 2 - p.y * k() });
  const deg = a => '\\(' + (a * 180 / Math.PI).toFixed(1) + '^\\circ\\)';
  const TYPE = { straight: 'straight', turn: 'turn only', 'turn-straight': 'turn, then straight' };

  const points = list => list.map(([x, y]) => ({ x, y }));
  const SHAPES = {
    hexagon: points([[4.5, 0], [2.3, 3.9], [-2.3, 3.9], [-4.5, 0], [-2.3, -3.9], [2.3, -3.9]]),
    pentagon: points([[-3.5, -3.5], [3, -4], [4.8, 1], [0, 4.5], [-4.5, 1.2]]),
    rectangle: points([[-4.5, -2.5], [4.5, -2.5], [4.5, 2.5], [-4.5, 2.5]]),
    triangle: points([[-4.8, -3], [4.8, -3], [0, 4.8]]),
  };
  let poly, start, R, sols = [], picked = 0;
  let circleMode = false;
  let circle = { x: 0, y: 0, R: 3.5 };
  let radiusHandleAng = 0;

  function load() {
    poly = SHAPES[$('shape').value].map(p => ({ ...p }));
    start = { x: -0.8, y: -0.4, th: 2.4 };
  }

  function line(pts, color, lw, alpha, dash) {
    ctx.strokeStyle = color; ctx.lineWidth = lw; ctx.globalAlpha = alpha; ctx.lineCap = 'round';
    ctx.setLineDash(dash || []);
    ctx.beginPath();
    pts.forEach((q, i) => { const p = toScreen(q); if (i) ctx.lineTo(p.x, p.y); else ctx.moveTo(p.x, p.y); });
    ctx.stroke(); ctx.globalAlpha = 1; ctx.setLineDash([]);
  }

  function disc(point, color, radius) {
    const p = toScreen(point);
    ctx.fillStyle = color; ctx.beginPath(); ctx.arc(p.x, p.y, radius, 0, TAU); ctx.fill();
  }

  const path = s => {
    if (circleMode) {
      if (s.time === 0) return [{ x: start.x, y: start.y, th: start.th }];
      return DubinsCore.samplePath(start, s.dubinsWord, s.tpq, R, 0.05);
    }
    return DubinsCore.samplePath(start, s.word, s.tpq, R, 0.05);
  };

  const radiusHandle = () => ({
    x: circle.x + circle.R * Math.cos(radiusHandleAng),
    y: circle.y + circle.R * Math.sin(radiusHandleAng)
  });

  function render() {
    ctx.clearRect(0, 0, width(), width());
    for (let g = -HALF; g <= HALF; g++) {
      line([{ x: g, y: -HALF }, { x: g, y: HALF }], g ? '#dddddd' : '#888888', 1, 1);
      line([{ x: -HALF, y: g }, { x: HALF, y: g }], g ? '#dddddd' : '#888888', 1, 1);
    }
    if (!circleMode) {
      line([...poly, poly[0]], '#2e6b30', 2.5, 1);
      ctx.font = '600 15px serif';
      poly.forEach((a, i) => {
        const b = poly[(i + 1) % poly.length], e = PolygonExit.edge(poly, i, start);
        const m = toScreen({ x: (a.x + b.x) / 2 + 0.35 * Math.cos(e.normal), y: (a.y + b.y) / 2 + 0.35 * Math.sin(e.normal) });
        ctx.fillStyle = '#2e6b30'; ctx.fillText(i + 1, m.x - 4, m.y + 5);
        disc(a, '#2e6b30', 6);
      });
    } else {
      const cp = toScreen(circle);
      ctx.strokeStyle = '#2e6b30'; ctx.lineWidth = 2.5;
      ctx.beginPath(); ctx.arc(cp.x, cp.y, circle.R * k(), 0, TAU); ctx.stroke();
      // Circle center crosshair and draggable radius handle.
      ctx.strokeStyle = '#2e6b30'; ctx.lineWidth = 1.5;
      ctx.beginPath();
      ctx.moveTo(cp.x - 7, cp.y); ctx.lineTo(cp.x + 7, cp.y);
      ctx.moveTo(cp.x, cp.y - 7); ctx.lineTo(cp.x, cp.y + 7);
      ctx.stroke();
      disc(circle, '#2e6b30', 4);
      disc(radiusHandle(), '#2e6b30', 6);
    }
    // The two circles of minimum turn radius at the start.
    [1, -1].forEach(side => {
      const c = { x: start.x - side * R * Math.sin(start.th), y: start.y + side * R * Math.cos(start.th) };
      line(Array.from({ length: 73 }, (_, i) => ({ x: c.x + R * Math.cos(i * TAU / 72), y: c.y + R * Math.sin(i * TAU / 72) })),
        '#888888', 1, 0.8, [4, 4]);
    });
    const sel = sols[picked];
    if ($('show-all').checked) {
      sols.forEach((s, i) => {
        if (i === picked) return;
        const pts = path(s);
        line(pts, COLORS[i % COLORS.length], 1.4, 0.55, [7, 6]);
        disc(circleMode ? s.exit : pts[pts.length - 1], COLORS[i % COLORS.length], 3);
      });
    }
    if (circleMode && sel.radialExit && sel.time > 0) {
      const rx = (sel.exit.x - circle.x) / circle.R, ry = (sel.exit.y - circle.y) / circle.R;
      if (sel.switchPt) {
        line([circle, sel.switchPt], '#a4450f', 1.1, 0.45, [3, 4]);
      }
      line([sel.exit, { x: sel.exit.x + 0.4 * rx, y: sel.exit.y + 0.4 * ry }], '#a4450f', 1.4, 0.65, [3, 3]);
    }
    const pts = path(sel);
    line(pts, '#a4450f', 3, 1, sel !== sols[0] ? [7, 6] : undefined);
    if (circleMode && sel.switchPt) disc(sel.switchPt, '#a4450f', 3.5);
    disc(circleMode ? sel.exit : pts[pts.length - 1], '#a4450f', 6);

    const p = toScreen(start), len = 0.55 * k();
    ctx.save(); ctx.translate(p.x, p.y); ctx.rotate(-start.th);
    ctx.fillStyle = '#0b5394'; ctx.beginPath();
    ctx.moveTo(len, 0); ctx.lineTo(-len * 0.6, len * 0.42); ctx.lineTo(-len * 0.3, 0); ctx.lineTo(-len * 0.6, -len * 0.42);
    ctx.fill(); ctx.restore();
    ctx.globalAlpha = 0.55;
    disc({ x: start.x + 0.95 * Math.cos(start.th), y: start.y + 0.95 * Math.sin(start.th) }, '#0b5394', 6);
    ctx.globalAlpha = 1;
  }

  function plot() {
    const w = chart.clientWidth, h = chart.clientHeight, dpr = window.devicePixelRatio || 1;
    chart.width = w * dpr; chart.height = h * dpr;
    cc.setTransform(dpr, 0, 0, dpr, 0, 0);
    cc.clearRect(0, 0, w, h);
    const values = Array.from({ length: 361 }, (_, i) => {
      const th = i * TAU / 360;
      if (circleMode) return PolygonExit.bestCircle(PolygonExit.solveCircle({ ...start, th }, circle, circle.R, R)).time;
      return PolygonExit.best(PolygonExit.solve(poly, { ...start, th }, R)).time;
    });
    const lo = 0, hi = Math.max(...values, 1e-6);
    const x = a => 48 + (w - 58) * a / TAU, y = v => h - 22 - (h - 36) * (v - lo) / (hi - lo);
    cc.font = '12px serif'; cc.fillStyle = '#1c1c1c';
    cc.fillText(hi.toFixed(2), 6, y(hi) + 4); cc.fillText('0', 6, y(0) + 4);
    cc.fillText('0\u00B0', x(0), h - 6); cc.fillText('360\u00B0', x(TAU) - 26, h - 6);
    cc.fillText('start heading', w / 2 - 34, h - 6);
    cc.strokeStyle = '#0b5394'; cc.lineWidth = 1.5; cc.beginPath();
    values.forEach((v, i) => (i ? cc.lineTo(x(i * TAU / 360), y(v)) : cc.moveTo(x(0), y(v))));
    cc.stroke();
    const th = ((start.th % TAU) + TAU) % TAU;
    cc.fillStyle = '#a4450f'; cc.beginPath(); cc.arc(x(th), y(sols.reduce((m, s) => Math.min(m, s.time), Infinity)), 4, 0, TAU); cc.fill();
  }

  function syncModeUI() {
    $('shape-control').hidden = circleMode;
    $('circle-controls').hidden = !circleMode;
    $('exit-row').hidden = !circleMode;
    $('edge-label').textContent = circleMode ? 'word' : 'edge';
    $('cand-label').textContent = circleMode ? 'Candidate escape paths (select one)' : 'Time to each edge line (select one)';
    const showAllLabel = $('show-all').parentElement;
    if (showAllLabel && showAllLabel.lastChild && showAllLabel.lastChild.nodeType === 3) {
      showAllLabel.lastChild.textContent = circleMode ? ' Show all candidates' : ' Show the paths to the other edge lines';
    }
  }

  function show() {
    syncModeUI();
    const s = sols[picked];
    if (!circleMode) {
      $('edge-out').textContent = s.edge + 1;
      $('type-out').textContent = TYPE[s.type] + (s.type === 'straight' ? '' : s.dir === 'L' ? ' (left)' : ' (right)');
      $('len-out').textContent = s.time.toFixed(3);
      $('arc-out').textContent = deg(s.arc);
      $('straight-out').textContent = s.straight.toFixed(3);
      const box = $('cand-list'), min = PolygonExit.best(sols).time;
      box.textContent = '';
      sols.forEach((c, i) => {
        const b = document.createElement('button');
        b.type = 'button'; b.className = 'btn secondary';
        b.style.cssText = 'display:flex;justify-content:space-between;gap:8px;width:100%;padding:2px 8px;font-family:var(--font-mono);font-size:0.75rem;'
          + (i === picked ? 'border-color:#a4450f;color:#a4450f;' : '');
        const name = document.createElement('span'), cost = document.createElement('span');
        name.textContent = 'edge ' + (i + 1) + (c.time - min < 1e-9 ? ' (minimum)' : '');
        name.style.color = i === picked ? '#a4450f' : COLORS[i % COLORS.length];
        cost.textContent = c.time.toFixed(3);
        b.append(name, cost);
        // The path to another edge line can leave the polygon before reaching it.
        b.addEventListener('click', () => { picked = i; show(); render(); plot(); });
        box.appendChild(b);
      });
    } else {
      $('edge-out').textContent = s.type === 'outside' ? 'none' : s.word;
      $('type-out').textContent = s.type === 'outside'
        ? 'already outside'
        : TYPE[s.type] + (s.type === 'straight' ? '' : s.dir === 'L' ? ' (left)' : ' (right)');
      $('len-out').textContent = s.time.toFixed(3);
      $('arc-out').textContent = deg(s.arc);
      $('straight-out').textContent = s.straight.toFixed(3);
      $('exit-out').textContent = '(' + s.exit.x.toFixed(2) + ', ' + s.exit.y.toFixed(2) + ')';
      const box = $('cand-list'), min = sols[0].time;
      box.textContent = '';
      sols.forEach((c, i) => {
        const b = document.createElement('button');
        b.type = 'button'; b.className = 'btn secondary';
        b.style.cssText = 'display:flex;justify-content:space-between;gap:8px;width:100%;padding:2px 8px;font-family:var(--font-mono);font-size:0.75rem;'
          + (i === picked ? 'border-color:#a4450f;color:#a4450f;' : '');
        const name = document.createElement('span'), cost = document.createElement('span');
        name.textContent = (c.type === 'outside' ? 'outside' : c.word) + (c.time - min < 1e-9 ? ' (minimum)' : '');
        name.style.color = i === picked ? '#a4450f' : COLORS[i % COLORS.length];
        cost.textContent = c.time.toFixed(3);
        b.append(name, cost);
        b.addEventListener('click', () => { picked = i; show(); render(); plot(); });
        box.appendChild(b);
      });
    }
  }

  function update() {
    R = +$('radius').value;
    $('radius-val').textContent = R.toFixed(2);
    circleMode = $('circle-mode').checked;
    circle.R = +$('circle-radius').value;
    $('circle-radius-val').textContent = circle.R.toFixed(2);
    if (!circleMode) {
      sols = PolygonExit.solve(poly, start, R);
      picked = PolygonExit.best(sols).edge;
    } else {
      sols = PolygonExit.solveCircle(start, circle, circle.R, R);
      picked = 0;
    }
    show(); render(); plot();
  }

  function resize() {
    const dpr = window.devicePixelRatio || 1, w = width();
    canvas.width = canvas.height = w * dpr;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    render(); plot();
  }

  let drag = null;
  function pointer(e) {
    const rect = canvas.getBoundingClientRect(), p = toScreen({ x: 0, y: 0 });
    return { x: (e.clientX - rect.left - p.x) / k(), y: (p.y - e.clientY + rect.top) / k() };
  }
  const near = (a, b, pixels) => Math.hypot(a.x - b.x, a.y - b.y) * k() < pixels;
  canvas.addEventListener('pointerdown', e => {
    const q = pointer(e);
    const handle = { x: start.x + 0.95 * Math.cos(start.th), y: start.y + 0.95 * Math.sin(start.th) };
    if (near(q, handle, 14)) drag = 'heading';
    else if (near(q, start, 16)) drag = 'start';
    else if (circleMode) {
      if (near(q, radiusHandle(), 14)) drag = 'circle-radius';
      else if (near(q, circle, 14)) drag = 'circle-center';
      else return;
    } else {
      const vertex = poly.findIndex(v => near(q, v, 14));
      if (vertex >= 0) drag = vertex;
      else return;
    }
    canvas.setPointerCapture(e.pointerId);
    e.preventDefault();
  });
  canvas.addEventListener('pointermove', e => {
    if (drag === null) return;
    const q = pointer(e);
    q.x = Math.max(-HALF, Math.min(HALF, q.x));
    q.y = Math.max(-HALF, Math.min(HALF, q.y));
    if (drag === 'heading') start.th = Math.atan2(q.y - start.y, q.x - start.x);
    else if (drag === 'start') {
      if (circleMode || PolygonExit.inside(poly, q)) Object.assign(start, q);
    } else if (drag === 'circle-radius') {
      const rSlider = $('circle-radius');
      const rMin = +rSlider.min, rMax = +rSlider.max;
      const dist = Math.hypot(q.x - circle.x, q.y - circle.y);
      const nextR = Math.max(rMin, Math.min(rMax, dist));
      if (dist > 1e-6) radiusHandleAng = Math.atan2(q.y - circle.y, q.x - circle.x);
      circle.R = nextR;
      rSlider.value = nextR.toFixed(2);
    } else if (drag === 'circle-center') {
      circle.x = Math.max(-4.5, Math.min(4.5, q.x));
      circle.y = Math.max(-4.5, Math.min(4.5, q.y));
    } else {
      const trial = poly.map((v, i) => (i === drag ? q : v));
      if (PolygonExit.isConvex(trial) && PolygonExit.inside(trial, start)) poly = trial;
    }
    update();
  });
  ['pointerup', 'pointercancel'].forEach(t => canvas.addEventListener(t, () => { drag = null; }));
  window.addEventListener('resize', resize);
  $('radius').addEventListener('input', update);
  $('circle-radius').addEventListener('input', update);
  $('circle-mode').addEventListener('change', () => {
    if (!$('circle-mode').checked && !PolygonExit.inside(poly, start)) {
      const cx = poly.reduce((s, v) => s + v.x, 0) / poly.length;
      const cy = poly.reduce((s, v) => s + v.y, 0) / poly.length;
      start.x = cx; start.y = cy;
    }
    update();
  });
  $('show-all').addEventListener('change', render);
  $('shape').addEventListener('change', () => { load(); update(); });
  $('reset-btn').addEventListener('click', () => {
    $('radius').value = $('radius').defaultValue;
    $('shape').value = 'pentagon';
    $('circle-radius').value = $('circle-radius').defaultValue;
    circle = { x: 0, y: 0, R: +$('circle-radius').defaultValue };
    radiusHandleAng = 0;
    load(); update();
  });

  load();
  update();
  resize();

  const clampH = (v) => Math.max(-HALF, Math.min(HALF, v));
  const clampC = (v) => Math.max(-4.5, Math.min(4.5, v));
  (window.__dubinsShareProviders = window.__dubinsShareProviders || []).push({
    get: () => ({
      start: [start.x, start.y, start.th],
      poly: poly.map((v) => [v.x, v.y]),
      ctr: [circle.x, circle.y],
    }),
    set: (p) => {
      let changed = false;
      if (typeof p.poly === 'string' && p.poly) {
        const parts = p.poly.split(';');
        if (parts.length >= 3 && parts.length <= 12) {
          const trial = [];
          let ok = true;
          for (let i = 0; i < parts.length; i++) {
            const nums = parts[i].split(',').map(Number);
            if (nums.length !== 2 || !nums.every(Number.isFinite)) { ok = false; break; }
            trial.push({ x: clampH(nums[0]), y: clampH(nums[1]) });
          }
          if (ok && PolygonExit.isConvex(trial)) {
            poly = trial;
            changed = true;
          }
        }
      }
      if (typeof p.ctr === 'string' && p.ctr) {
        const nums = p.ctr.split(',').map(Number);
        if (nums.length === 2 && nums.every(Number.isFinite)) {
          circle.x = clampC(nums[0]);
          circle.y = clampC(nums[1]);
          changed = true;
        }
      }
      if (Array.isArray(p.start) && p.start.length === 3 && p.start.every(Number.isFinite)) {
        const cand = { x: clampH(p.start[0]), y: clampH(p.start[1]), th: p.start[2] };
        start.th = cand.th;
        if ($('circle-mode').checked || PolygonExit.inside(poly, cand)) {
          start.x = cand.x;
          start.y = cand.y;
        }
        changed = true;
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
          id: 'start', label: 'Start pose', step: 0.2, rotStep: Math.PI / 18,
          screen: () => toScreen(start),
          pos: () => start,
          canRotate: true,
          move: (dx, dy) => {
            const q = { x: clampH(start.x + dx), y: clampH(start.y + dy) };
            if (circleMode || PolygonExit.inside(poly, q)) {
              start.x = q.x;
              start.y = q.y;
              update();
            }
          },
          rotate: (dth) => { start.th += dth; update(); },
        },
        {
          id: 'circle', label: 'Circle center', step: 0.25,
          screen: () => toScreen(circle),
          pos: () => circle,
          canRotate: false,
          move: (dx, dy) => {
            circle.x = clampC(circle.x + dx);
            circle.y = clampC(circle.y + dy);
            update();
          },
        },
      ];
      for (let i = 0; i < poly.length && list.length < 12; i++) {
        const idx = i;
        list.push({
          id: 'v-' + idx,
          label: 'Polygon vertex ' + (idx + 1),
          step: 0.25,
          canRotate: false,
          screen: () => toScreen(poly[idx]),
          pos: () => poly[idx],
          move: (dx, dy) => {
            if (!poly[idx]) return;
            const q = { x: clampH(poly[idx].x + dx), y: clampH(poly[idx].y + dy) };
            const trial = poly.map((v, k) => (k === idx ? q : v));
            if (PolygonExit.isConvex(trial) && PolygonExit.inside(trial, start)) {
              poly = trial;
              update();
            }
          },
        });
      }
      return list;
    },
  });
  if (window.DubinsA11y && window.DubinsA11y.flush) window.DubinsA11y.flush();
})();
