// Visualizer for the rendezvous of several Dubins cars.

(function () {
  const $ = (id) => document.getElementById(id);
  const HALF = 8, TAU = 2 * Math.PI;
  const COLORS = ['#a4450f', '#0b5394', '#38761d', '#741b47', '#7f6000'];
  const canvas = $('canvas'), ctx = canvas.getContext('2d');
  const width = () => canvas.getBoundingClientRect().width;
  const k = () => width() / (2 * HALF);
  const toScreen = (p) => ({ x: width() / 2 + p.x * k(), y: width() / 2 - p.y * k() });

  const START = [
    { x: -7, y: -3.5, th: 0 }, { x: 6, y: -5, th: 2.4 }, { x: 1.2, y: 7.5, th: 3.4 },
    { x: -6, y: 5, th: -0.6 }, { x: 7.2, y: 2.8, th: 1.8 },
  ];
  let vehicles, dest, result = null, orbitResult = null, drag = null;

  const r = () => parseFloat($('radius').value);
  const count = () => parseInt($('count').value, 10);
  const isOrbitMode = () => !!($('orbit-mode') && $('orbit-mode').checked);
  const orbR = () => ($('orb-radius') ? parseFloat($('orb-radius').value) : 2.5);
  const orbDir = () => ($('orb-dir') ? parseInt($('orb-dir').value, 10) : 1);

  function line(pts, color, lw, dash) {
    ctx.strokeStyle = color; ctx.lineWidth = lw; ctx.lineCap = 'round';
    ctx.setLineDash(dash || []);
    ctx.beginPath();
    pts.forEach((q, i) => { const p = toScreen(q); if (i) ctx.lineTo(p.x, p.y); else ctx.moveTo(p.x, p.y); });
    ctx.stroke(); ctx.setLineDash([]);
  }
  function grid() {
    ctx.clearRect(0, 0, width(), width());
    for (let g = -HALF; g <= HALF; g++) {
      line([{ x: g, y: -HALF }, { x: g, y: HALF }], g ? '#dddddd' : '#888888', 1);
      line([{ x: -HALF, y: g }, { x: HALF, y: g }], g ? '#dddddd' : '#888888', 1);
    }
  }
  function arrow(c, color) {
    const p = toScreen(c), len = 0.028 * width();
    ctx.save(); ctx.translate(p.x, p.y); ctx.rotate(-c.th); ctx.fillStyle = color; ctx.beginPath();
    ctx.moveTo(len, 0); ctx.lineTo(-len * 0.6, len * 0.55); ctx.lineTo(-len * 0.3, 0); ctx.lineTo(-len * 0.6, -len * 0.55);
    ctx.fill(); ctx.restore();
  }
  const handle = (c) => ({ x: c.x + 1.1 * Math.cos(c.th), y: c.y + 1.1 * Math.sin(c.th) });
  function dot(q, color, radius) {
    const p = toScreen(q);
    ctx.fillStyle = color; ctx.beginPath(); ctx.arc(p.x, p.y, radius, 0, TAU); ctx.fill();
  }
  function vehicleLabel(v, i, color) {
    const p = toScreen(v), w = width(), txt = String(i + 1);
    ctx.fillStyle = color; ctx.font = '600 15px serif';
    const tw = ctx.measureText(txt).width;
    const tx = p.x + 8 + tw > w - 6 ? Math.max(6, p.x - tw - 10) : Math.max(6, p.x + 8);
    const ty = p.y - 8 < 16 ? Math.min(w - 6, p.y + 18) : Math.min(w - 6, p.y - 8);
    ctx.fillText(txt, tx, ty);
  }

  // Points of a path together with the arc length at each point.
  function sample(start, segs) {
    const out = [{ ...start, s: 0 }];
    let p = start, s = 0;
    for (const [kind, length, rho] of segs) {
      const n = Math.max(1, Math.ceil(length / 0.05));
      for (let i = 1; i <= n; i++) out.push({ ...CoopTiming.advance(p, [kind, length * i / n, rho]), s: s + length * i / n });
      p = out[out.length - 1]; s += length;
    }
    return out;
  }

  function renderOrbit() {
    grid();
    const res = orbitResult;
    if (!res || !res.feasible) {
      dot(dest, '#222222', 7);
      $('time-out').textContent = 'infeasible';
      $('phi-out').textContent = '--';
      $('table-out').textContent = 'Move vehicles farther from the orbit circle or decrease turning radius.';
      $('far-out').textContent = 'no';
      return;
    }
    const R = res.orbitRadius, dir = res.orbitDir;
    const tMax = res.time + Math.PI * R;
    const t = (parseFloat($('time').value) / 1000) * tMax;

    // Draw circular orbit and direction tick arrows
    const center = toScreen(dest);
    ctx.save();
    ctx.strokeStyle = '#333333';
    ctx.lineWidth = 1.8;
    ctx.setLineDash([7, 5]);
    ctx.beginPath();
    ctx.arc(center.x, center.y, R * k(), 0, TAU);
    ctx.stroke();
    ctx.setLineDash([]);
    ctx.restore();

    for (let a = 0; a < 4; a++) {
      const ang = (a * Math.PI) / 2 + 0.35;
      const p = { x: dest.x + R * Math.cos(ang), y: dest.y + R * Math.sin(ang), th: ang + dir * (Math.PI / 2) };
      arrow(p, '#777777');
    }

    vehicles.slice(0, count()).forEach((v, i) => {
      const color = COLORS[i];
      const pts = res.paths[i];
      const b = res.biarcs[i];
      const g = res.goals[i];

      // Radial phasing ray from ground point to orbit insertion point
      line([dest, g], color, 1.1, [3, 4]);
      // Two-arc shaped path
      line(pts, color, 2.7);
      // Hollow ring at intermediate join vertex v_i (single curvature discontinuity)
      const pv = toScreen(b.vi);
      ctx.save();
      ctx.fillStyle = '#faf8f2';
      ctx.strokeStyle = color;
      ctx.lineWidth = 2.2;
      ctx.beginPath();
      ctx.arc(pv.x, pv.y, 4.6, 0, TAU);
      ctx.fill();
      ctx.stroke();
      ctx.restore();

      // Orbit insertion point marker
      dot(g, color, 4.2);

      // Start vehicle pose and heading handle
      line([v, handle(v)], '#999999', 1);
      dot(handle(v), '#999999', 5);
      arrow(v, color);
      vehicleLabel(v, i, color);

      // Moving vehicle position at time t (along biarc for t <= T, then orbiting on R_orb)
      if (t > 0) {
        let now;
        if (t <= b.L) {
          now = pts.find((q) => q.s >= t - 1e-9) || pts[pts.length - 1];
        } else {
          const dtOrb = t - b.L;
          const beta0 = Math.atan2(pts[pts.length - 1].y - dest.y, pts[pts.length - 1].x - dest.x);
          const betaNow = beta0 + (dir * dtOrb) / R;
          now = { x: dest.x + R * Math.cos(betaNow), y: dest.y + R * Math.sin(betaNow), th: betaNow + dir * (Math.PI / 2) };
        }
        dot(now, color, 6.2);
      }
    });

    dot(dest, '#222222', 7);
    $('time-val').textContent = t.toFixed(2);
    $('time-out').textContent = res.time.toFixed(3) + ' units' + (res.pureTwoArc ? ' (two-arc SA)' : ' (orbit-coast)');
    $('phi-out').textContent = ((res.phi * 360) / TAU).toFixed(1) + '\u00b0 (\\(R_{\\text{orb}} = ' + R.toFixed(2) + '\\))';
    $('table-out').innerHTML = res.biarcs.map((b, i) => {
      const rsTxt = isFinite(b.rs) ? b.rs.toFixed(2) : '\\infty';
      const rfTxt = isFinite(b.rf) ? b.rf.toFixed(2) : '\\infty';
      return `<div style="color:${COLORS[i]}">vehicle ${i + 1}: phase ${((res.betas[i] * 360) / TAU).toFixed(1)}&deg;, ` +
        `\\(r = (${rsTxt}, ${rfTxt})\\), curv jump ${b.curvJump.toFixed(2)}</div>`;
    }).join('');
    const okR = res.minRadiusUsed >= r() - 1e-6;
    $('far-out').textContent = (okR ? 'yes' : 'no') + ' (min \\(r = ' + res.minRadiusUsed.toFixed(2) + '\\))';
  }

  function render() {
    if (isOrbitMode()) {
      renderOrbit();
      return;
    }
    grid();
    const t = parseFloat($('time').value) / 1000 * result.time;
    vehicles.slice(0, count()).forEach((v, i) => {
      const color = COLORS[i], segs = result.paths[i];
      let now = v;
      if (segs) {
        const pts = sample(v, segs);
        line(pts, color, 2.5);
        now = pts.find((q) => q.s >= t - 1e-9) || pts[pts.length - 1];
      }
      line([v, handle(v)], '#999999', 1);
      dot(handle(v), '#999999', 5);
      arrow(v, color);
      if (t > 0) dot(now, color, 6);
      vehicleLabel(v, i, color);
      const th = result.headings[i];
      line([{ x: dest.x - 0.9 * Math.cos(th), y: dest.y - 0.9 * Math.sin(th) }, dest], color, 1.5, [4, 3]);
    });
    dot(dest, '#222222', 7);
    $('time-val').textContent = t.toFixed(2);
    $('time-out').textContent = result.time.toFixed(3) + ' units';
    $('phi-out').textContent = (result.phi * 360 / TAU).toFixed(1) + '\u00b0';
    $('table-out').innerHTML = result.paths.map((segs, i) =>
      `<div style="color:${COLORS[i]}">vehicle ${i + 1}: heading ${(result.headings[i] * 360 / TAU).toFixed(1)}&deg;, ` +
      `shortest ${result.shortest[i].toFixed(2)}` + (segs ? '' : ' (no path constructed)') + '</div>').join('');
    $('far-out').textContent = result.far ? 'yes' : 'no';
  }

  function syncOrbitUI() {
    const om = isOrbitMode();
    if ($('orbit-controls')) $('orbit-controls').hidden = !om;
    if ($('canvas-hint')) $('canvas-hint').hidden = om;
    if ($('orbit-hint')) $('orbit-hint').hidden = !om;
    if ($('orb-radius-val')) $('orb-radius-val').textContent = Math.max(orbR(), r()).toFixed(2);
    if ($('time-label') && om) {
      $('time-label').textContent = 'orbit arrival \\(T\\):';
      $('phi-label').textContent = 'orbit phase \\(\\varphi\\):';
      $('far-label').textContent = 'all turn radii \\(\\ge r\\):';
    }
  }

  // While a marker is dragged, a coarser grid of rotations is used.
  function update() {
    syncOrbitUI();
    $('radius-val').textContent = r().toFixed(2);
    if (isOrbitMode()) {
      orbitResult = Rendezvous.solveOrbitPhasing(
        vehicles.slice(0, count()).map((v) => ({ ...v })),
        dest,
        r(),
        {
          orbitRadius: orbR(),
          orbitDir: orbDir(),
          mode: $('mode').value,
          step: (drag === null ? 3 : 9) * Math.PI / 180,
        }
      );
      render();
      return;
    }
    result = Rendezvous.solve(vehicles.slice(0, count()).map((v) => ({ ...v })), dest, r(),
      { mode: $('mode').value, step: (drag === null ? 1 : 4) * Math.PI / 180 });
    render();
  }
  let pending = false;
  function schedule() {
    if (pending) return;
    pending = true;
    requestAnimationFrame(() => { pending = false; update(); });
  }
  function resize() {
    const dpr = window.devicePixelRatio || 1, w = width();
    canvas.width = canvas.height = w * dpr;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    if (result || orbitResult) render();
  }

  function world(e) {
    const rect = canvas.getBoundingClientRect(), t = e.touches ? e.touches[0] : e;
    const clamp = (v) => Math.max(-HALF, Math.min(HALF, v));
    return { x: clamp((t.clientX - rect.left - width() / 2) / k()), y: clamp((width() / 2 - t.clientY + rect.top) / k()) };
  }
  function down(e) {
    const q = world(e), reach = Math.max(14 / k(), 0.4);
    const near = (p) => Math.hypot(q.x - p.x, q.y - p.y) < reach;
    let hit = near(dest) ? { dest: true } : null;
    for (let i = 0; i < count() && !hit; i++) {
      if (near(vehicles[i])) hit = { i };
      else if (near(handle(vehicles[i]))) hit = { i, turn: true };
    }
    if (hit) { drag = hit; e.preventDefault(); }
  }
  function move(e) {
    if (!drag) return;
    e.preventDefault();
    const q = world(e);
    if (drag.dest) dest = q;
    else if (drag.turn) vehicles[drag.i].th = Math.atan2(q.y - vehicles[drag.i].y, q.x - vehicles[drag.i].x);
    else Object.assign(vehicles[drag.i], q);
    schedule();
  }
  function up() { if (drag) { drag = null; schedule(); } }

  function reset() {
    vehicles = START.map((v) => ({ ...v }));
    dest = { x: 0, y: 0 };
  }

  canvas.addEventListener('mousedown', down);
  window.addEventListener('mousemove', move);
  window.addEventListener('mouseup', up);
  canvas.addEventListener('touchstart', down, { passive: false });
  window.addEventListener('touchmove', move, { passive: false });
  window.addEventListener('touchend', up);
  window.addEventListener('resize', resize);
  $('radius').addEventListener('input', schedule);
  $('count').addEventListener('change', update);
  $('mode').addEventListener('change', update);
  $('time').addEventListener('input', render);
  if ($('orb-radius')) $('orb-radius').addEventListener('input', schedule);
  if ($('orb-dir')) $('orb-dir').addEventListener('change', update);
  if ($('orbit-mode')) {
    let origLabels = null;
    $('orbit-mode').addEventListener('change', () => {
      if (!origLabels) {
        origLabels = {
          time: $('time-label') ? $('time-label').innerHTML : '',
          phi: $('phi-label') ? $('phi-label').innerHTML : '',
          far: $('far-label') ? $('far-label').innerHTML : '',
        };
      }
      if (!isOrbitMode()) {
        if ($('time-label')) $('time-label').innerHTML = origLabels.time;
        if ($('phi-label')) $('phi-label').innerHTML = origLabels.phi;
        if ($('far-label')) $('far-label').innerHTML = origLabels.far;
      }
      update();
    });
  }
  $('reset-btn').addEventListener('click', () => {
    $('radius').value = $('radius').defaultValue;
    $('count').value = '3';
    $('mode').value = 'best';
    $('time').value = '0';
    if ($('orb-radius')) $('orb-radius').value = $('orb-radius').defaultValue;
    if ($('orb-dir')) $('orb-dir').value = '1';
    reset(); update();
  });

  window.__multiRendezvousApp = {
    getResult: () => result,
    getOrbitResult: () => orbitResult,
    isOrbitMode,
  };

  reset(); resize(); update();

  const clampMR = (v) => Math.max(-HALF, Math.min(HALF, v));
  (window.__dubinsShareProviders = window.__dubinsShareProviders || []).push({
    get: () => ({
      veh: vehicles.map((v) => [v.x, v.y, v.th]),
      dest: [dest.x, dest.y],
    }),
    set: (p) => {
      let changed = false;
      if (typeof p.veh === 'string' && p.veh) {
        const rows = p.veh.split(';').map((item) => item.split(',').map(Number));
        rows.slice(0, vehicles.length).forEach((a, i) => {
          if (a.length === 3 && a.every(Number.isFinite)) {
            vehicles[i].x = clampMR(a[0]);
            vehicles[i].y = clampMR(a[1]);
            vehicles[i].th = a[2];
            changed = true;
          }
        });
      }
      if (typeof p.dest === 'string' && p.dest) {
        const d = p.dest.split(',').map(Number);
        if (d.length === 2 && d.every(Number.isFinite)) {
          dest = { x: clampMR(d[0]), y: clampMR(d[1]) };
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
        id: 'dest', label: 'Rendezvous point', step: 0.3, fineStep: 0.06,
        screen: () => toScreen(dest), pos: () => dest, canRotate: false,
        move: (dx, dy) => {
          dest = { x: clampMR(dest.x + dx), y: clampMR(dest.y + dy) };
          update();
        },
      },
      ...vehicles.slice(0, count()).map((v, i) => ({
        id: 'veh-' + i, label: 'Vehicle ' + (i + 1) + ' pose', step: 0.3, fineStep: 0.06, rotStep: Math.PI / 18,
        screen: () => toScreen(vehicles[i]), pos: () => vehicles[i], canRotate: true,
        move: (dx, dy) => {
          if (!vehicles[i]) return;
          vehicles[i].x = clampMR(vehicles[i].x + dx);
          vehicles[i].y = clampMR(vehicles[i].y + dy);
          update();
        },
        rotate: (dth) => {
          if (!vehicles[i]) return;
          vehicles[i].th += dth;
          update();
        },
      })),
    ],
  });
  if (window.DubinsA11y && window.DubinsA11y.flush) window.DubinsA11y.flush();
})();
