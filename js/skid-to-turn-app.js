// Interactive visualizer for skid-to-turn minimum-time paths in steady wind.
// Plain ASCII strings only in all UI readouts and canvas annotations.

(function () {
  const canvas = document.getElementById('canvas');
  const ctx = canvas.getContext('2d');
  const chart = document.getElementById('chart');
  const chartCtx = chart ? chart.getContext('2d') : null;

  const presetSel = document.getElementById('preset');
  const radiusSlider = document.getElementById('radius');
  const radiusVal = document.getElementById('radius-val');
  const betaSlider = document.getElementById('beta');
  const betaVal = document.getElementById('beta-val');
  const windSpeedSlider = document.getElementById('wind-speed');
  const windSpeedVal = document.getElementById('wind-speed-val');
  const windDirSlider = document.getElementById('wind-dir');
  const windDirVal = document.getElementById('wind-dir-val');

  const showBttEl = document.getElementById('show-btt');
  const showAirEl = document.getElementById('show-air');
  const showFieldEl = document.getElementById('show-field');
  const showCirclesEl = document.getElementById('show-circles');

  const wordOut = document.getElementById('word-out');
  const timeOut = document.getElementById('time-out');
  const segOut = document.getElementById('seg-out');
  const kinkOut = document.getElementById('kink-out');
  const rk4Out = document.getElementById('rk4-out');
  const resetBtn = document.getElementById('reset-btn');

  const WORLD_HALF = 6;
  const DEG = Math.PI / 180;
  const RAD2DEG = 180 / Math.PI;

  const state = {
    presetId: 'crosswind-sturn',
    start: { x: -3.2, y: -2.0, th: -0.6 },
    goal: { x: 2.6, y: 1.0, th: -0.9 },
    rho: 1.35,
    betaDeg: 16,
    windSpeed: 0.32,
    windDirDeg: -90,
  };

  function getWind() {
    const rad = state.windDirDeg * DEG;
    return {
      wx: state.windSpeed * Math.cos(rad),
      wy: state.windSpeed * Math.sin(rad),
    };
  }

  function applyPreset(id) {
    const p = SkidToTurn.PRESETS.find((item) => item.id === id) || SkidToTurn.PRESETS[1];
    state.presetId = p.id;
    state.start = { x: p.start.x, y: p.start.y, th: p.start.th };
    state.goal = { x: p.goal.x, y: p.goal.y, th: p.goal.th };
    state.rho = p.rho;
    state.betaDeg = p.betaDeg;
    state.windSpeed = p.windSpeed;
    state.windDirDeg = p.windDirDeg;
    syncInputs();
    draw();
  }

  function syncInputs() {
    if (presetSel) presetSel.value = state.presetId;
    radiusSlider.value = state.rho;
    radiusVal.textContent = state.rho.toFixed(2);
    betaSlider.value = state.betaDeg;
    betaVal.textContent = state.betaDeg.toFixed(1) + ' deg';
    windSpeedSlider.value = state.windSpeed;
    windSpeedVal.textContent = state.windSpeed.toFixed(2);
    windDirSlider.value = state.windDirDeg;
    windDirVal.textContent = Math.round(state.windDirDeg) + ' deg';
  }

  function cssVar(name) {
    return getComputedStyle(document.documentElement).getPropertyValue(name).trim();
  }

  function resizeCanvas() {
    const rect = canvas.getBoundingClientRect();
    if (!(rect.width > 0)) return;
    const dpr = window.devicePixelRatio || 1;
    canvas.width = Math.round(rect.width * dpr);
    canvas.height = Math.round(rect.width * dpr);
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    draw();
  }

  function worldToScreen(x, y) {
    const rect = canvas.getBoundingClientRect();
    const s = rect.width / (2 * WORLD_HALF);
    return { x: rect.width / 2 + x * s, y: rect.width / 2 - y * s };
  }

  function screenToWorld(px, py) {
    const rect = canvas.getBoundingClientRect();
    const s = rect.width / (2 * WORLD_HALF);
    return { x: (px - rect.width / 2) / s, y: -(py - rect.width / 2) / s };
  }

  function worldScale() {
    const rect = canvas.getBoundingClientRect();
    return rect.width / (2 * WORLD_HALF);
  }

  function drawGrid() {
    const rect = canvas.getBoundingClientRect();
    ctx.clearRect(0, 0, rect.width, rect.width);
    ctx.strokeStyle = cssVar('--panel-border') || 'rgba(0,0,0,0.08)';
    ctx.lineWidth = 1;
    for (let g = -WORLD_HALF; g <= WORLD_HALF; g++) {
      const a = worldToScreen(g, -WORLD_HALF);
      const b = worldToScreen(g, WORLD_HALF);
      ctx.beginPath(); ctx.moveTo(a.x, a.y); ctx.lineTo(b.x, b.y); ctx.stroke();
      const c = worldToScreen(-WORLD_HALF, g);
      const d = worldToScreen(WORLD_HALF, g);
      ctx.beginPath(); ctx.moveTo(c.x, c.y); ctx.lineTo(d.x, d.y); ctx.stroke();
    }
    ctx.strokeStyle = cssVar('--ink-faint') || '#777';
    ctx.lineWidth = 1.2;
    const o1 = worldToScreen(-WORLD_HALF, 0), o2 = worldToScreen(WORLD_HALF, 0);
    ctx.beginPath(); ctx.moveTo(o1.x, o1.y); ctx.lineTo(o2.x, o2.y); ctx.stroke();
    const o3 = worldToScreen(0, -WORLD_HALF), o4 = worldToScreen(0, WORLD_HALF);
    ctx.beginPath(); ctx.moveTo(o3.x, o3.y); ctx.lineTo(o4.x, o4.y); ctx.stroke();
  }

  function drawField(wx, wy) {
    const W = Math.hypot(wx, wy);
    if (!showFieldEl || !showFieldEl.checked || W < 1e-6) return;
    ctx.save();
    ctx.strokeStyle = cssVar('--accent2') || '#0b5394';
    ctx.globalAlpha = 0.28;
    ctx.lineWidth = 1.4;
    const k = worldScale();
    const L = (0.25 + 0.65 * W) * k;
    const ang = Math.atan2(-wy, wx);
    for (let x = -5.5; x <= 5.5; x += 1.0) {
      for (let y = -5.5; y <= 5.5; y += 1.0) {
        const p = worldToScreen(x, y);
        ctx.save();
        ctx.translate(p.x, p.y);
        ctx.rotate(ang);
        ctx.beginPath();
        ctx.moveTo(-L / 2, 0);
        ctx.lineTo(L / 2, 0);
        ctx.moveTo(L / 2 - 4.5, -3);
        ctx.lineTo(L / 2, 0);
        ctx.lineTo(L / 2 - 4.5, 3);
        ctx.stroke();
        ctx.restore();
      }
    }
    ctx.restore();
  }

  function drawTurningCircles(sol) {
    if (!showCirclesEl || !showCirclesEl.checked || !sol || !sol.centers) return;
    const scale = worldScale();
    const radPx = state.rho * scale;
    ctx.save();
    ctx.strokeStyle = 'rgba(43, 93, 138, 0.35)';
    ctx.lineWidth = 1.3;
    ctx.setLineDash([4, 4]);
    for (const c of sol.centers) {
      if (!c) continue;
      const p = worldToScreen(c.x, c.y);
      ctx.beginPath();
      ctx.arc(p.x, p.y, radPx, 0, Math.PI * 2);
      ctx.stroke();
      ctx.fillStyle = 'rgba(43, 93, 138, 0.55)';
      ctx.beginPath();
      ctx.arc(p.x, p.y, 2.5, 0, Math.PI * 2);
      ctx.fill();
    }
    ctx.restore();
  }

  function drawPolyline(pts, color, width, dash) {
    if (!pts || pts.length < 2) return;
    ctx.save();
    ctx.strokeStyle = color;
    ctx.lineWidth = width;
    ctx.lineJoin = 'round';
    ctx.lineCap = 'round';
    if (dash) ctx.setLineDash(dash);
    ctx.beginPath();
    const p0 = worldToScreen(pts[0].x, pts[0].y);
    ctx.moveTo(p0.x, p0.y);
    for (let i = 1; i < pts.length; i++) {
      const p = worldToScreen(pts[i].x, pts[i].y);
      ctx.lineTo(p.x, p.y);
    }
    ctx.stroke();
    ctx.restore();
  }

  function drawVirtualGoalLink(goal, vGoal) {
    const dist = Math.hypot(vGoal.x - goal.x, vGoal.y - goal.y);
    if (dist < 1e-4) return;
    const p1 = worldToScreen(goal.x, goal.y);
    const p2 = worldToScreen(vGoal.x, vGoal.y);
    ctx.save();
    ctx.strokeStyle = '#888888';
    ctx.lineWidth = 1.6;
    ctx.setLineDash([5, 5]);
    ctx.beginPath();
    ctx.moveTo(p1.x, p1.y);
    ctx.lineTo(p2.x, p2.y);
    ctx.stroke();
    ctx.setLineDash([]);

    // Open blue circle for virtual goal in air-mass frame.
    const accent2 = cssVar('--accent2') || '#0b5394';
    ctx.beginPath();
    ctx.arc(p2.x, p2.y, 6, 0, Math.PI * 2);
    ctx.fillStyle = cssVar('--bg') || '#faf8f2';
    ctx.fill();
    ctx.strokeStyle = accent2;
    ctx.lineWidth = 2.2;
    ctx.stroke();

    ctx.fillStyle = accent2;
    ctx.font = '600 13px var(--font-body), sans-serif';
    ctx.fillText('virtual goal', p2.x + 9, p2.y - 6);
    ctx.restore();
  }

  function drawSwitchDot(pt, color) {
    const p = worldToScreen(pt.x, pt.y);
    ctx.save();
    ctx.beginPath();
    ctx.arc(p.x, p.y, 4.2, 0, Math.PI * 2);
    ctx.fillStyle = cssVar('--bg') || '#faf8f2';
    ctx.fill();
    ctx.strokeStyle = color;
    ctx.lineWidth = 2.2;
    ctx.stroke();
    ctx.restore();
  }

  function drawCar(cfg, color, label) {
    const p = worldToScreen(cfg.x, cfg.y);
    const scale = worldScale();
    const len = 0.58 * scale;
    ctx.save();
    ctx.translate(p.x, p.y);
    ctx.rotate(-cfg.th);
    ctx.fillStyle = color;
    ctx.beginPath();
    ctx.moveTo(len, 0);
    ctx.lineTo(-len * 0.58, len * 0.4);
    ctx.lineTo(-len * 0.28, 0);
    ctx.lineTo(-len * 0.58, -len * 0.4);
    ctx.closePath();
    ctx.fill();
    ctx.restore();

    const handleDist = 0.92 * scale;
    const hx = p.x + handleDist * Math.cos(-cfg.th);
    const hy = p.y + handleDist * Math.sin(-cfg.th);
    ctx.save();
    ctx.beginPath();
    ctx.arc(hx, hy, 6, 0, Math.PI * 2);
    ctx.fillStyle = color;
    ctx.globalAlpha = 0.55;
    ctx.fill();
    ctx.restore();

    ctx.fillStyle = cssVar('--ink') || '#1c1c1c';
    ctx.font = '600 15px var(--font-body), sans-serif';
    ctx.fillText(label, p.x + 10, p.y - 10);

    cfg._screen = p;
    cfg._handle = { x: hx, y: hy };
  }

  function drawChart(pts, sol) {
    if (!chart || !chartCtx) return;
    const w = chart.clientWidth;
    const h = chart.clientHeight;
    if (!(w > 0 && h > 0)) return;
    const dpr = window.devicePixelRatio || 1;
    chart.width = Math.round(w * dpr);
    chart.height = Math.round(h * dpr);
    chartCtx.setTransform(dpr, 0, 0, dpr, 0, 0);
    chartCtx.clearRect(0, 0, w, h);

    const accent = cssVar('--accent') || '#a4450f';
    const accent2 = cssVar('--accent2') || '#0b5394';
    const ink = cssVar('--ink') || '#1c1c1c';
    const inkDim = cssVar('--ink-dim') || '#555';
    const border = cssVar('--panel-border') || '#d4cfc2';

    const padL = 52, padR = 14, padT = 20, padB = 22, midGap = 24;
    const plotW = Math.max(40, w - padL - padR);
    const topH = Math.round((h - padT - padB - midGap) * 0.54);
    const botY0 = padT + topH + midGap;
    const botH = Math.max(30, h - botY0 - padB);

    if (!sol || !pts || pts.length < 2) {
      chartCtx.fillStyle = inkDim;
      chartCtx.font = '12px ui-monospace, Menlo, Consolas, monospace';
      chartCtx.fillText('No feasible path for current parameters', padL, padT + 20);
      return;
    }

    const Tmax = Math.max(1e-3, sol.T);
    const xOf = (t) => padL + plotW * (t / Tmax);

    // Top panel: heading psi(t) vs air-relative course psi(t) + beta(t) in degrees.
    let minAng = Infinity, maxAng = -Infinity;
    for (const p of pts) {
      const a1 = p.psi * RAD2DEG;
      const a2 = p.courseAir * RAD2DEG;
      if (a1 < minAng) minAng = a1;
      if (a1 > maxAng) maxAng = a1;
      if (a2 < minAng) minAng = a2;
      if (a2 > maxAng) maxAng = a2;
    }
    const spanAng = Math.max(30, maxAng - minAng);
    const angLo = minAng - 0.12 * spanAng;
    const angHi = maxAng + 0.12 * spanAng;
    const yTop = (deg) => padT + topH * (1 - (deg - angLo) / (angHi - angLo));

    chartCtx.strokeStyle = border;
    chartCtx.lineWidth = 1;
    chartCtx.strokeRect(padL, padT, plotW, topH);

    // Zero-degree guide if in range.
    if (angLo < 0 && angHi > 0) {
      chartCtx.save();
      chartCtx.strokeStyle = '#c9c3b5';
      chartCtx.beginPath();
      chartCtx.moveTo(padL, yTop(0));
      chartCtx.lineTo(padL + plotW, yTop(0));
      chartCtx.stroke();
      chartCtx.restore();
    }

    // Air-relative course (orange, jumps at switches).
    chartCtx.strokeStyle = accent;
    chartCtx.lineWidth = 2.2;
    chartCtx.beginPath();
    pts.forEach((p, i) => {
      const px = xOf(p.t), py = yTop(p.courseAir * RAD2DEG);
      if (i === 0) chartCtx.moveTo(px, py);
      else chartCtx.lineTo(px, py);
    });
    chartCtx.stroke();

    // Fuselage heading psi(t) (blue, continuous).
    chartCtx.strokeStyle = accent2;
    chartCtx.lineWidth = 1.8;
    chartCtx.beginPath();
    pts.forEach((p, i) => {
      const px = xOf(p.t), py = yTop(p.psi * RAD2DEG);
      if (i === 0) chartCtx.moveTo(px, py);
      else chartCtx.lineTo(px, py);
    });
    chartCtx.stroke();

    chartCtx.font = '11px ui-monospace, Menlo, Consolas, monospace';
    chartCtx.fillStyle = inkDim;
    chartCtx.fillText(Math.round(angHi) + ' deg', 4, padT + 9);
    chartCtx.fillText(Math.round(angLo) + ' deg', 4, padT + topH);

    chartCtx.fillStyle = accent2;
    chartCtx.fillText('heading psi(t)', padL, padT - 6);
    chartCtx.fillStyle = accent;
    chartCtx.fillText('air course psi(t)+beta(t)', padL + 115, padT - 6);

    // Bottom panel: sideslip beta(t) in degrees vs +/- betaHat bounds.
    const limBeta = Math.max(5, state.betaDeg * 1.35);
    const yBot = (deg) => botY0 + botH * 0.5 - (botH * 0.45 * deg) / limBeta;

    chartCtx.strokeStyle = border;
    chartCtx.lineWidth = 1;
    chartCtx.strokeRect(padL, botY0, plotW, botH);

    // Dotted +/- betaHat and dashed 0 BTT reference.
    const guides = [
      [0, '0', '#888888', [5, 4]],
      [state.betaDeg, '+' + state.betaDeg.toFixed(0), '#999999', [2, 3]],
      [-state.betaDeg, '-' + state.betaDeg.toFixed(0), '#999999', [2, 3]],
    ];
    for (const [val, lbl, col, dash] of guides) {
      if (val !== 0 && state.betaDeg < 0.5) continue;
      chartCtx.save();
      chartCtx.strokeStyle = col;
      chartCtx.setLineDash(dash);
      chartCtx.beginPath();
      chartCtx.moveTo(padL, yBot(val));
      chartCtx.lineTo(padL + plotW, yBot(val));
      chartCtx.stroke();
      chartCtx.restore();
      chartCtx.fillStyle = inkDim;
      chartCtx.fillText(lbl, 6, yBot(val) + 4);
    }

    // Sideslip curve (orange).
    chartCtx.strokeStyle = accent;
    chartCtx.lineWidth = 2.2;
    chartCtx.beginPath();
    pts.forEach((p, i) => {
      const px = xOf(p.t), py = yBot(p.beta * RAD2DEG);
      if (i === 0) chartCtx.moveTo(px, py);
      else chartCtx.lineTo(px, py);
    });
    chartCtx.stroke();

    chartCtx.fillStyle = ink;
    chartCtx.fillText('sideslip beta(t) (deg)', padL, botY0 - 6);
    const tLabel = 'time t (0 to ' + Tmax.toFixed(2) + ')';
    const tw = chartCtx.measureText(tLabel).width;
    chartCtx.fillText(tLabel, Math.max(padL, w - padR - tw), h - 6);
  }

  function formatSegs(sol) {
    const names = sol.senses.map((s) => (s > 0 ? 'L' : s < 0 ? 'R' : 'S'));
    return names
      .map((ch, i) => {
        if (ch === 'S') return 'S:' + (sol.segs[i] * state.rho).toFixed(2);
        return ch + ':' + sol.segs[i].toFixed(2) + 'rad';
      })
      .join('  ');
  }

  function draw() {
    drawGrid();
    const { wx, wy } = getWind();
    drawField(wx, wy);

    const betaHat = state.betaDeg * DEG;
    const optsStt = { V: 1.0, rho: state.rho, betaHat, wx, wy };
    const optsBtt = { V: 1.0, rho: state.rho, betaHat: 0.0, wx, wy };

    const resStt = SkidToTurn.solve(state.start, state.goal, optsStt);
    const bestStt = resStt.best;
    const resBtt = SkidToTurn.solve(state.start, state.goal, optsBtt);
    const bestBtt = resBtt.best;

    const accent = cssVar('--accent') || '#a4450f';
    const accent2 = cssVar('--accent2') || '#0b5394';

    if (bestStt) {
      drawTurningCircles(bestStt);
    }

    if (showBttEl && showBttEl.checked && bestBtt) {
      const bttSamples = SkidToTurn.samplePath(state.start, bestBtt, optsBtt, 0.04);
      drawPolyline(bttSamples.ground, '#666666', 2.0, [6, 5]);
    }

    let sttSamples = null;
    if (bestStt) {
      sttSamples = SkidToTurn.samplePath(state.start, bestStt, optsStt, 0.04);
      if (showAirEl && showAirEl.checked && Math.hypot(wx, wy) > 1e-6) {
        drawPolyline(sttSamples.air, accent2, 2.2, [7, 5]);
        drawVirtualGoalLink(state.goal, bestStt.virtualGoal);
      }
      drawPolyline(sttSamples.ground, accent, 3.0, null);
      for (const sw of bestStt.switchGround) {
        drawSwitchDot(sw, accent);
      }

      wordOut.textContent = bestStt.displayWord;
      if (bestBtt && bestBtt.T > 1e-9) {
        const pct = ((bestStt.T - bestBtt.T) / bestBtt.T) * 100;
        const sign = pct >= 0 ? '+' : '';
        timeOut.textContent = bestStt.T.toFixed(2) + ' (BTT: ' + bestBtt.T.toFixed(2) + ', ' + sign + pct.toFixed(1) + '%)';
      } else {
        timeOut.textContent = bestStt.T.toFixed(2);
      }
      segOut.textContent = formatSegs(bestStt);
      if (bestStt.kinks.length > 0) {
        const maxKinkDeg = Math.max(...bestStt.kinks.map((k) => k.kinkRad * RAD2DEG));
        const swLabel = bestStt.kinks.length === 1 ? '1 switch' : bestStt.kinks.length + ' switches';
        kinkOut.textContent = swLabel + ', max kink ' + maxKinkDeg.toFixed(1) + ' deg';
      } else {
        kinkOut.textContent = '0 switches';
      }
      rk4Out.textContent =
        'pos ' + bestStt.rk4.posErr.toExponential(1) +
        ', hdg ' + bestStt.rk4.angErr.toExponential(1) +
        ', |u| <= ' + bestStt.rk4.maxU.toFixed(2);
    } else {
      wordOut.textContent = '--';
      timeOut.textContent = '--';
      segOut.textContent = '';
      kinkOut.textContent = '--';
      rk4Out.textContent = '--';
    }

    drawCar(state.start, accent2, 'start');
    drawCar(state.goal, accent, 'goal');
    drawChart(sttSamples ? sttSamples.ground : null, bestStt);

    // Expose last computed result for automated numerical verification.
    window.__sttLast = { state: { ...state, wx, wy }, stt: bestStt, btt: bestBtt };
  }

  // Pointer dragging for start/goal position and heading handles.
  let drag = null;
  function getPos(e) {
    const rect = canvas.getBoundingClientRect();
    const clientX = e.touches ? e.touches[0].clientX : e.clientX;
    const clientY = e.touches ? e.touches[0].clientY : e.clientY;
    return { x: clientX - rect.left, y: clientY - rect.top };
  }

  function onDown(e) {
    const p = getPos(e);
    for (const key of ['start', 'goal']) {
      const cfg = state[key];
      if (cfg._handle && Math.hypot(p.x - cfg._handle.x, p.y - cfg._handle.y) < 15) {
        drag = { key, mode: 'rotate' };
        e.preventDefault();
        return;
      }
      if (cfg._screen && Math.hypot(p.x - cfg._screen.x, p.y - cfg._screen.y) < 22) {
        drag = { key, mode: 'move' };
        e.preventDefault();
        return;
      }
    }
  }

  function onMove(e) {
    if (!drag) return;
    e.preventDefault();
    const p = getPos(e);
    const w = screenToWorld(p.x, p.y);
    const cfg = state[drag.key];
    if (drag.mode === 'move') {
      cfg.x = Math.max(-WORLD_HALF + 0.4, Math.min(WORLD_HALF - 0.4, w.x));
      cfg.y = Math.max(-WORLD_HALF + 0.4, Math.min(WORLD_HALF - 0.4, w.y));
    } else {
      cfg.th = Math.atan2(w.y - cfg.y, w.x - cfg.x);
    }
    draw();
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

  if (presetSel) {
    presetSel.addEventListener('change', () => applyPreset(presetSel.value));
  }
  radiusSlider.addEventListener('input', () => {
    state.rho = parseFloat(radiusSlider.value);
    radiusVal.textContent = state.rho.toFixed(2);
    draw();
  });
  betaSlider.addEventListener('input', () => {
    state.betaDeg = parseFloat(betaSlider.value);
    betaVal.textContent = state.betaDeg.toFixed(1) + ' deg';
    draw();
  });
  windSpeedSlider.addEventListener('input', () => {
    state.windSpeed = parseFloat(windSpeedSlider.value);
    windSpeedVal.textContent = state.windSpeed.toFixed(2);
    draw();
  });
  windDirSlider.addEventListener('input', () => {
    state.windDirDeg = parseFloat(windDirSlider.value);
    windDirVal.textContent = Math.round(state.windDirDeg) + ' deg';
    draw();
  });
  for (const el of [showBttEl, showAirEl, showFieldEl, showCirclesEl]) {
    if (el) el.addEventListener('change', draw);
  }
  resetBtn.addEventListener('click', () => applyPreset(state.presetId));

  window.addEventListener('resize', resizeCanvas);
  syncInputs();
  resizeCanvas();

  (window.__dubinsShareProviders = window.__dubinsShareProviders || []).push({
    get: () => ({
      start: [state.start.x, state.start.y, state.start.th],
      goal: [state.goal.x, state.goal.y, state.goal.th],
    }),
    set: (p) => {
      let changed = false;
      const clamp = (v) => Math.max(-WORLD_HALF + 0.4, Math.min(WORLD_HALF - 0.4, v));
      if (Array.isArray(p.start) && p.start.length === 3 && p.start.every(Number.isFinite)) {
        state.start = { x: clamp(p.start[0]), y: clamp(p.start[1]), th: p.start[2] };
        changed = true;
      }
      if (Array.isArray(p.goal) && p.goal.length === 3 && p.goal.every(Number.isFinite)) {
        state.goal = { x: clamp(p.goal[0]), y: clamp(p.goal[1]), th: p.goal[2] };
        changed = true;
      }
      if (changed) draw();
    },
  });
  if (window.DubinsShare && window.DubinsShare.sync) window.DubinsShare.sync();

  (window.__dubinsA11yMarkers = window.__dubinsA11yMarkers || []).push({
    canvas,
    getMarkers: () => ['start', 'goal'].map((which) => ({
      id: which,
      label: which === 'start' ? 'Start pose' : 'Goal pose',
      step: 0.3,
      canRotate: true,
      screen: () => worldToScreen(state[which].x, state[which].y),
      pos: () => ({ x: state[which].x, y: state[which].y, th: state[which].th }),
      move: (dx, dy) => {
        const cfg = state[which];
        cfg.x = Math.max(-WORLD_HALF + 0.4, Math.min(WORLD_HALF - 0.4, cfg.x + dx));
        cfg.y = Math.max(-WORLD_HALF + 0.4, Math.min(WORLD_HALF - 0.4, cfg.y + dy));
        draw();
      },
      rotate: (dth) => {
        state[which].th += dth;
        draw();
      },
    })),
  });
  if (window.DubinsA11y && window.DubinsA11y.flush) window.DubinsA11y.flush();
})();
