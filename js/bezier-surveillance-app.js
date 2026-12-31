// Interactive view of the learning procedure for surveillance planning with Bezier curves
// (Faigl and Vana, IEEE RA-L 2018, doi:10.1109/LRA.2018.2789844). The solver is in
// bezier-surveillance.js; here it is run one learning epoch at a time.

(function () {
  'use strict';

  const $ = (id) => document.getElementById(id);
  const TAU = 2 * Math.PI;
  const HALF = 20;
  const MAX_TARGETS = 12;
  const canvas = $('canvas');
  const ctx = canvas.getContext('2d');
  const profCanvas = $('profile');
  const pCtx = profCanvas.getContext('2d');

  // the first location is the depot
  const INIT_TARGETS = () => [
    [-13, -11], [2, -13], [14, -5], [9, 9], [-1, 3], [-10, 13], [-15, 1],
  ].map(([x, y]) => ({ x, y }));

  let targets = INIT_TARGETS();
  let solver = null;
  let result = null;
  let dragIdx = null;
  let seed = 1;
  let run = 0;
  let pending = null;

  const width = () => canvas.getBoundingClientRect().width;
  const scale = () => width() / (2 * HALF);
  const toScreen = (p) => ({ x: width() * 0.5 + p.x * scale(), y: width() * 0.5 - p.y * scale() });
  const delta = () => parseFloat($('disk-r').value);
  const vmax = () => parseFloat($('vmax').value);
  const amax = () => parseFloat($('amax').value);

  function speedColor(v, vMax) {
    const f = Math.max(0, Math.min(1, v / Math.max(1e-6, vMax)));
    const r = Math.round(164 + (11 - 164) * f);
    const g = Math.round(69 + (83 - 69) * f);
    const b = Math.round(15 + (148 - 15) * f);
    return `rgb(${r},${g},${b})`;
  }

  function drawProfile() {
    const w = profCanvas.getBoundingClientRect().width;
    const h = profCanvas.getBoundingClientRect().height;
    pCtx.clearRect(0, 0, w, h);
    if (!result) return;
    const pts = result.profile.points;
    const vM = result.vMax, tTot = result.profile.time;
    const padL = 44, padR = 14, padT = 12, padB = 22;
    const pw = w - padL - padR, ph = h - padT - padB;

    pCtx.strokeStyle = '#c9c3b5';
    pCtx.lineWidth = 1;
    pCtx.strokeRect(padL, padT, pw, ph);

    pCtx.fillStyle = '#555';
    pCtx.font = '11px sans-serif';
    pCtx.fillText(vM.toFixed(1) + ' m/s', 2, padT + 10);
    pCtx.fillText('0 m/s', 8, padT + ph);
    pCtx.fillText('0 s', padL, h - 5);
    pCtx.fillText(tTot.toFixed(1) + ' s', padL + pw - 38, h - 5);

    if (tTot > 1e-9) {
      pCtx.lineWidth = 2;
      for (let i = 1; i < pts.length; i++) {
        const a = pts[i - 1], b = pts[i];
        pCtx.strokeStyle = speedColor(0.5 * (a.v + b.v), vM);
        pCtx.beginPath();
        pCtx.moveTo(padL + (a.t / tTot) * pw, padT + ph - (a.v / vM) * ph);
        pCtx.lineTo(padL + (b.t / tTot) * pw, padT + ph - (b.v / vM) * ph);
        pCtx.stroke();
      }
    }
  }

  function drawControls(segments) {
    ctx.strokeStyle = 'rgba(116, 27, 71, 0.55)';
    ctx.lineWidth = 1.2;
    segments.forEach((seg) => {
      const a = toScreen(seg.p0), b = toScreen(seg.p1);
      const c = toScreen(seg.p2), d = toScreen(seg.p3);
      ctx.beginPath(); ctx.moveTo(a.x, a.y); ctx.lineTo(b.x, b.y); ctx.stroke();
      ctx.beginPath(); ctx.moveTo(c.x, c.y); ctx.lineTo(d.x, d.y); ctx.stroke();
      ctx.fillStyle = '#741b47';
      ctx.beginPath(); ctx.arc(b.x, b.y, 3, 0, TAU); ctx.fill();
      ctx.beginPath(); ctx.arc(c.x, c.y, 3, 0, TAU); ctx.fill();
    });
  }

  function drawNeuron(p) {
    const sp = toScreen(p);
    ctx.fillStyle = '#faf8f2';
    ctx.strokeStyle = '#a4450f';
    ctx.lineWidth = 2;
    ctx.beginPath(); ctx.arc(sp.x, sp.y, 4, 0, TAU); ctx.fill(); ctx.stroke();
  }

  function render() {
    const w = width();
    ctx.clearRect(0, 0, w, w);
    const s = scale();
    const r = delta();

    // grid every 5 m
    for (let g = -HALF; g <= HALF; g += 5) {
      const p1 = toScreen({ x: g, y: -HALF }), p2 = toScreen({ x: g, y: HALF });
      ctx.strokeStyle = g === 0 ? '#a8a296' : '#e4dfd4';
      ctx.lineWidth = 1;
      ctx.beginPath(); ctx.moveTo(p1.x, p1.y); ctx.lineTo(p2.x, p2.y); ctx.stroke();
      const q1 = toScreen({ x: -HALF, y: g }), q2 = toScreen({ x: HALF, y: g });
      ctx.beginPath(); ctx.moveTo(q1.x, q1.y); ctx.lineTo(q2.x, q2.y); ctx.stroke();
    }

    targets.forEach((t, idx) => {
      const sp = toScreen(t);
      if (idx === 0) {
        ctx.fillStyle = '#7a1f1f';
        ctx.fillRect(sp.x - 5.5, sp.y - 5.5, 11, 11);
        ctx.font = '600 13px serif';
        ctx.fillText('depot', sp.x + 8, sp.y - 8);
        return;
      }
      if (r > 0.01) {
        ctx.fillStyle = 'rgba(11, 83, 148, 0.08)';
        ctx.strokeStyle = 'rgba(11, 83, 148, 0.45)';
        ctx.lineWidth = 1.4;
        ctx.beginPath(); ctx.arc(sp.x, sp.y, r * s, 0, TAU); ctx.fill(); ctx.stroke();
      }
      ctx.fillStyle = '#0b5394';
      ctx.beginPath(); ctx.arc(sp.x, sp.y, 4, 0, TAU); ctx.fill();
      ctx.font = '600 13px serif';
      ctx.fillText(String(idx), sp.x + 7, sp.y - 7);
    });

    if (result) {
      if ($('show-handles').checked) drawControls(result.segments);
      const pts = result.profile.points;
      ctx.lineCap = 'round';
      for (let i = 1; i < pts.length; i++) {
        const a = toScreen(pts[i - 1]), b = toScreen(pts[i]);
        ctx.strokeStyle = speedColor(0.5 * (pts[i - 1].v + pts[i].v), result.vMax);
        ctx.lineWidth = 3;
        ctx.beginPath(); ctx.moveTo(a.x, a.y); ctx.lineTo(b.x, b.y); ctx.stroke();
      }
      result.waypoints.forEach(drawNeuron);
    } else if (solver && dragIdx === null) {
      // the ring while it is learning
      const ring = solver.ring;
      const segs = ring.map((m, i) => BezierSurveillance.controlPoints(m, ring[(i + 1) % ring.length]));
      ctx.strokeStyle = '#777';
      ctx.lineWidth = 2;
      segs.forEach((g) => {
        const a = toScreen(g.p0), b = toScreen(g.p1), c = toScreen(g.p2), d = toScreen(g.p3);
        ctx.beginPath(); ctx.moveTo(a.x, a.y);
        ctx.bezierCurveTo(b.x, b.y, c.x, c.y, d.x, d.y); ctx.stroke();
      });
      if ($('show-handles').checked) drawControls(segs);
      ring.forEach(drawNeuron);
    }
    drawProfile();
  }

  function labels() {
    $('disk-r-val').textContent = delta().toFixed(2) + ' m';
    $('vmax-val').textContent = vmax().toFixed(1) + ' m/s';
    $('amax-val').textContent = '\\(' + amax().toFixed(1) + '\\,\\mathrm{m/s^2}\\)';
  }

  function readouts() {
    $('epoch-out').textContent = solver
      ? (solver.done
        ? (result.refined ? 'done (refined after 100 epochs)' : `done, best found in epoch ${result.epoch}`)
        : `${solver.epoch} of 100`)
      : '\u2013';
    $('time-out').textContent = result
      ? `${result.profile.time.toFixed(2)} s (${result.profile.length.toFixed(1)} m)` : '\u2013';
    $('spd-out').textContent = result ? `${result.profile.maxSpeed.toFixed(2)} m/s` : '\u2013';
    $('order-out').textContent = result
      ? orderFromDepot(result.waypoints).join(', ') : '\u2013';
  }

  function orderFromDepot(wps) {
    const d = wps.findIndex((p) => p.target === 0);
    return wps.slice(d + 1).concat(wps.slice(0, d)).map((p) => p.target);
  }

  function start() {
    const id = ++run;
    labels();
    result = null;
    solver = BezierSurveillance.createSolver({
      targets, delta: delta(), vMax: vmax(), aMax: amax(), seed,
    });
    const tick = () => {
      if (id !== run) return;
      solver.step();
      if (solver.done) result = solver.result();
      readouts();
      render();
      if (!solver.done) setTimeout(tick, 0);
    };
    render();
    readouts();
    setTimeout(tick, 0);
  }

  // restart shortly after the last change
  function restart() {
    run++;
    solver = null;
    result = null;
    labels();
    readouts();
    render();
    clearTimeout(pending);
    pending = setTimeout(start, 300);
  }

  function resize() {
    const dpr = window.devicePixelRatio || 1;
    const w = width();
    canvas.width = canvas.height = w * dpr;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    const pw = profCanvas.getBoundingClientRect().width;
    const ph = profCanvas.getBoundingClientRect().height;
    profCanvas.width = pw * dpr;
    profCanvas.height = ph * dpr;
    pCtx.setTransform(dpr, 0, 0, dpr, 0, 0);
    render();
  }

  const clampTarget = (v) => Math.max(-HALF * 0.88, Math.min(HALF * 0.88, v));

  function pointerWorld(e) {
    const rect = canvas.getBoundingClientRect();
    const pt = e.touches ? e.touches[0] : e;
    return {
      x: (pt.clientX - rect.left - width() * 0.5) / scale(),
      y: (width() * 0.5 - (pt.clientY - rect.top)) / scale(),
    };
  }

  function onDown(e) {
    const q = pointerWorld(e);
    const idx = targets.findIndex((t) => Math.hypot(t.x - q.x, t.y - q.y) * scale() < 20);
    if (idx >= 0) {
      dragIdx = idx;
      run++;
      clearTimeout(pending);
      e.preventDefault();
    }
  }
  function onMove(e) {
    if (dragIdx === null) return;
    e.preventDefault();
    const q = pointerWorld(e);
    targets[dragIdx] = { x: clampTarget(q.x), y: clampTarget(q.y) };
    result = null;
    solver = null;
    readouts();
    render();
  }
  function onUp() {
    if (dragIdx !== null) { dragIdx = null; restart(); }
  }

  canvas.addEventListener('mousedown', onDown);
  window.addEventListener('mousemove', onMove);
  window.addEventListener('mouseup', onUp);
  canvas.addEventListener('touchstart', onDown, { passive: false });
  window.addEventListener('touchmove', onMove, { passive: false });
  window.addEventListener('touchend', onUp);
  window.addEventListener('resize', resize);

  $('disk-r').addEventListener('input', restart);
  $('vmax').addEventListener('input', restart);
  $('amax').addEventListener('input', restart);
  $('show-handles').addEventListener('change', render);
  $('seed-btn').addEventListener('click', () => { seed++; restart(); });
  $('reset-btn').addEventListener('click', () => {
    targets = INIT_TARGETS();
    seed = 1;
    $('disk-r').value = '2';
    $('vmax').value = '5';
    $('amax').value = '2';
    restart();
  });

  resize();
  start();

  (window.__dubinsShareProviders = window.__dubinsShareProviders || []).push({
    get: () => ({ targets: targets.map((t) => [t.x, t.y]) }),
    set: (p, params) => {
      const raw = params ? params.get('targets') : p.targets;
      if (typeof raw === 'string' && raw) {
        const rows = raw.split(';').map((s) => s.split(',').map(parseFloat))
          .filter((a) => a.length === 2 && a.every(Number.isFinite));
        if (rows.length >= 3) {
          targets = rows.slice(0, MAX_TARGETS).map(([x, y]) => ({ x: clampTarget(x), y: clampTarget(y) }));
          restart();
        }
      }
    },
  });
  if (window.DubinsShare && window.DubinsShare.sync) window.DubinsShare.sync();

  (window.__dubinsA11yMarkers = window.__dubinsA11yMarkers || []).push({
    canvas,
    getMarkers: () => targets.slice(0, MAX_TARGETS).map((t, idx) => ({
      id: 'target-' + idx,
      label: idx ? 'Target ' + idx : 'Depot',
      step: 1,
      canRotate: false,
      screen: () => toScreen(targets[idx]),
      pos: () => ({ x: targets[idx].x, y: targets[idx].y }),
      move: (dx, dy) => {
        targets[idx] = { x: clampTarget(targets[idx].x + dx), y: clampTarget(targets[idx].y + dy) };
        restart();
      },
    })),
  });
  if (window.DubinsA11y && window.DubinsA11y.flush) window.DubinsA11y.flush();
})();
