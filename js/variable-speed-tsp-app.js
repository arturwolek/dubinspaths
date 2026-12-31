// Interactive visualizer for the Variable-Speed Traveling Salesman Problem
// (K. Kucerova, P. Vana, and J. Faigl, IEEE/RSJ IROS 2021, doi:10.1109/IROS51168.2021.9636762).

(function () {
  'use strict';

  const $ = (id) => document.getElementById(id);
  const TAU = 2 * Math.PI;
  const HALF = 550;
  const canvas = $('canvas');
  const ctx = canvas.getContext('2d');
  const profCanvas = $('profile');
  const pCtx = profCanvas.getContext('2d');

  const PRESETS = {
    five: () => [
      { x: -380, y: -240 },
      { x: 260, y: -290 },
      { x: 410, y: 90 },
      { x: 70, y: 320 },
      { x: -340, y: 210 },
    ],
    eight: () => [
      { x: -420, y: -260 },
      { x: -240, y: -330 },
      { x: 180, y: -320 },
      { x: 390, y: -150 },
      { x: 340, y: 220 },
      { x: 90, y: 340 },
      { x: -160, y: 120 },
      { x: -380, y: 260 },
    ],
    dense: () => [
      { x: -300, y: -220 },
      { x: -90, y: -260 },
      { x: 150, y: -210 },
      { x: 310, y: -40 },
      { x: 240, y: 210 },
      { x: 20, y: 280 },
      { x: -210, y: 240 },
      { x: -330, y: 40 },
      { x: -40, y: -30 },
      { x: 110, y: 60 },
    ],
  };

  let targets = PRESETS.dense();
  let resVar = null;
  let resMin = null;
  let resConstMin = null;
  let resMax = null;
  let dragIdx = null;

  const isDark = () =>
    document.documentElement.classList.contains('dark') ||
    document.documentElement.dataset.theme === 'dark';

  const width = () => canvas.getBoundingClientRect().width;
  const scale = () => width() / (2 * HALF);
  const toScreen = (p) => ({ x: width() * 0.5 + p.x * scale(), y: width() * 0.5 - p.y * scale() });

  function speedColor(v, vMin, vMax) {
    const f = Math.max(0, Math.min(1, (v - vMin) / Math.max(1e-6, vMax - vMin)));
    if (isDark()) {
      const r = Math.round(240 + (90 - 240) * f);
      const g = Math.round(135 + (185 - 135) * f);
      const b = Math.round(55 + (255 - 55) * f);
      return 'rgb(' + r + ',' + g + ',' + b + ')';
    }
    // Orange (slow) through gold to blue (fast).
    const stops = f < 0.5 ? [[217, 72, 15], [190, 150, 20], 2 * f] : [[190, 150, 20], [11, 83, 148], 2 * f - 1];
    return 'rgb(' + stops[0].map((c, i) => Math.round(c + (stops[1][i] - c) * stops[2])).join(',') + ')';
  }

  function drawProfile() {
    const w = profCanvas.getBoundingClientRect().width;
    const h = profCanvas.getBoundingClientRect().height;
    pCtx.clearRect(0, 0, w, h);
    if (!resVar) return;
    const dark = isDark();
    const padL = 44;
    const padR = 14;
    const padT = 12;
    const padB = 22;
    const pw = w - padL - padR;
    const ph = h - padT - padB;
    const vMin = resVar.vMin;
    const vMax = resVar.vMax;
    const tTot = resVar.totalTime;

    pCtx.strokeStyle = dark ? '#444b57' : '#c9c3b5';
    pCtx.lineWidth = 1;
    pCtx.strokeRect(padL, padT, pw, ph);

    pCtx.fillStyle = dark ? '#c4cbd6' : '#555';
    pCtx.font = '11px sans-serif';
    pCtx.fillText(vMax.toFixed(0) + ' m/s', 2, padT + 10);
    pCtx.fillText(vMin.toFixed(0) + ' m/s', 2, padT + ph);
    pCtx.fillText('0 s', padL, h - 5);
    pCtx.fillText(tTot.toFixed(1) + ' s', padL + pw - 38, h - 5);

    let tOff = 0;
    const allPts = [];
    const targetTimes = [];
    resVar.legs.forEach((leg) => {
      targetTimes.push(tOff);
      const pts = VariableSpeedTSP.sampleLegWithSpeed(
        leg.p0,
        leg.path,
        leg.profile,
        resVar.aMax,
        resVar.dMax,
        16
      );
      pts.forEach((pt) => allPts.push({ t: tOff + pt.t, v: pt.v }));
      tOff += leg.time;
    });

    const tDen = tTot > 1e-9 ? tTot : 1;
    pCtx.strokeStyle = dark ? 'rgba(180,190,210,0.22)' : 'rgba(120,110,95,0.25)';
    pCtx.setLineDash([2, 3]);
    for (let i = 1; i < targetTimes.length; i++) {
      const tx = padL + (targetTimes[i] / tDen) * pw;
      pCtx.beginPath();
      pCtx.moveTo(tx, padT);
      pCtx.lineTo(tx, padT + ph);
      pCtx.stroke();
    }
    pCtx.setLineDash([]);

    pCtx.lineWidth = 2.4;
    for (let i = 1; i < allPts.length; i++) {
      const a = allPts[i - 1];
      const b = allPts[i];
      const x1 = padL + (a.t / tDen) * pw;
      const y1 = padT + ph - ((a.v - vMin) / Math.max(1e-6, vMax - vMin)) * ph;
      const x2 = padL + (b.t / tDen) * pw;
      const y2 = padT + ph - ((b.v - vMin) / Math.max(1e-6, vMax - vMin)) * ph;
      pCtx.strokeStyle = speedColor(0.5 * (a.v + b.v), vMin, vMax);
      pCtx.beginPath();
      pCtx.moveTo(x1, y1);
      pCtx.lineTo(x2, y2);
      pCtx.stroke();
    }
  }

  function render() {
    const w = width();
    ctx.clearRect(0, 0, w, w);
    const dark = isDark();

    for (let g = -500; g <= 500; g += 100) {
      const p1 = toScreen({ x: g, y: -HALF });
      const p2 = toScreen({ x: g, y: HALF });
      ctx.strokeStyle = g === 0 ? (dark ? '#4d5563' : '#a8a296') : (dark ? '#282d36' : '#e4dfd4');
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.moveTo(p1.x, p1.y);
      ctx.lineTo(p2.x, p2.y);
      ctx.stroke();
      const q1 = toScreen({ x: -HALF, y: g });
      const q2 = toScreen({ x: HALF, y: g });
      ctx.beginPath();
      ctx.moveTo(q1.x, q1.y);
      ctx.lineTo(q2.x, q2.y);
      ctx.stroke();
    }

    const baseChoice = $('baseline').value;
    const baseRes =
      baseChoice === 'fixed_min'
        ? resMin
        : baseChoice === 'const_min'
          ? resConstMin
          : baseChoice === 'fixed_max'
            ? resMax
            : null;
    if (baseRes) {
      ctx.strokeStyle = dark ? '#9aa3b2' : '#666666';
      ctx.lineWidth = 1.8;
      ctx.setLineDash([6, 5]);
      baseRes.legs.forEach((leg) => {
        const pts = VariableSpeedTSP.sampleLegWithSpeed(
          leg.p0,
          leg.path,
          leg.profile,
          baseRes.aMax,
          baseRes.dMax,
          16
        );
        ctx.beginPath();
        pts.forEach((pt, i) => {
          const sp = toScreen(pt);
          if (i) ctx.lineTo(sp.x, sp.y);
          else ctx.moveTo(sp.x, sp.y);
        });
        ctx.stroke();
      });
      ctx.setLineDash([]);
    }

    if (resVar) {
      resVar.legs.forEach((leg) => {
        const pts = VariableSpeedTSP.sampleLegWithSpeed(
          leg.p0,
          leg.path,
          leg.profile,
          resVar.aMax,
          resVar.dMax,
          18
        );
        ctx.lineCap = 'round';
        for (let i = 1; i < pts.length; i++) {
          const a = toScreen(pts[i - 1]);
          const b = toScreen(pts[i]);
          ctx.strokeStyle = speedColor(0.5 * (pts[i - 1].v + pts[i].v), resVar.vMin, resVar.vMax);
          ctx.lineWidth = 5;
          ctx.beginPath();
          ctx.moveTo(a.x, a.y);
          ctx.lineTo(b.x, b.y);
          ctx.stroke();
        }
      });
    }

    targets.forEach((pt, idx) => {
      const sp = toScreen(pt);
      ctx.fillStyle = dark ? '#eef1f6' : '#1c1c1c';
      ctx.strokeStyle = dark ? '#181c22' : '#faf8f2';
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.arc(sp.x, sp.y, 6, 0, TAU);
      ctx.fill();
      ctx.stroke();
      ctx.fillStyle = dark ? '#eef1f6' : '#1c1c1c';
      ctx.font = '600 14px serif';
      ctx.fillText(String(idx + 1), sp.x + 8, sp.y - 8);
    });

    // Color key for the speed along the tour.
    if (resVar) {
      const bx = 12, by = 12, bw = 130;
      ctx.fillStyle = dark ? 'rgba(24,28,34,0.9)' : 'rgba(250,248,242,0.92)';
      ctx.fillRect(bx - 4, by - 4, bw + 8, 44);
      ctx.fillStyle = dark ? '#eef1f6' : '#1c1c1c';
      ctx.font = '13px serif';
      ctx.fillText('speed along tour', bx, by + 9);
      for (let i = 0; i < bw; i++) {
        ctx.fillStyle = speedColor(resVar.vMin + (resVar.vMax - resVar.vMin) * i / (bw - 1), resVar.vMin, resVar.vMax);
        ctx.fillRect(bx + i, by + 15, 1.5, 7);
      }
      ctx.fillStyle = dark ? '#eef1f6' : '#1c1c1c';
      ctx.fillText(resVar.vMin.toFixed(0) + ' m/s', bx, by + 36);
      ctx.textAlign = 'right';
      ctx.fillText(resVar.vMax.toFixed(0) + ' m/s', bx + bw, by + 36);
      ctx.textAlign = 'left';
    }

    drawProfile();
  }

  function syncLabels() {
    const vMin = parseFloat($('vmin').value);
    const vMax = Math.max(vMin + 5, parseFloat($('vmax').value));
    const aMax = parseFloat($('amax').value);
    const phiDeg = parseFloat($('phimax').value);
    const nHeadings = parseInt($('k-samples').value, 10) || 8;
    const nSpeeds = parseInt($('l-samples').value, 10) || 5;
    $('vmin-val').textContent = vMin.toFixed(0) + ' m/s';
    $('vmax-val').textContent = vMax.toFixed(0) + ' m/s';
    $('amax-val').innerHTML = aMax.toFixed(1) + ' ' + (window.katex ? window.katex.renderToString('\\mathrm{m/s^2}') : 'm/s2');
    $('phimax-val').textContent = phiDeg.toFixed(0) + ' deg';
    return { vMin: vMin, vMax: vMax, aMax: aMax, phiDeg: phiDeg, nHeadings: nHeadings, nSpeeds: nSpeeds };
  }

  function solveAndRender() {
    const p = syncLabels();
    const nH = dragIdx !== null ? Math.min(6, p.nHeadings) : p.nHeadings;
    const nS = dragIdx !== null ? Math.min(3, p.nSpeeds) : p.nSpeeds;
    const vnsIters = dragIdx !== null ? 4 : 12;
    const common = {
      targets: targets,
      vMin: p.vMin,
      vMax: p.vMax,
      aMax: p.aMax,
      dMax: 1.5 * p.aMax,
      phiMaxDeg: p.phiDeg,
      nHeadings: nH,
      nSpeeds: nS,
      vnsIters: vnsIters,
      seed: 42,
    };
    resVar = VariableSpeedTSP.solveVsTsp(Object.assign({}, common, { mode: 'variable' }));
    resMin = VariableSpeedTSP.solveVsTsp(Object.assign({}, common, { mode: 'fixed_min' }));
    resConstMin = VariableSpeedTSP.solveVsTsp(Object.assign({}, common, { mode: 'const_min' }));
    resMax = VariableSpeedTSP.solveVsTsp(Object.assign({}, common, { mode: 'fixed_max' }));

    if (resVar) {
      $('var-out').textContent =
        resVar.totalTime.toFixed(2) + ' s (' + resVar.totalLength.toFixed(0) + ' m)';
      $('min-out').textContent =
        resMin.totalTime.toFixed(2) +
        ' s (const: ' +
        resConstMin.totalTime.toFixed(2) +
        ' s)';
      $('max-out').textContent =
        resMax.totalTime.toFixed(2) + ' s (' + resMax.totalLength.toFixed(0) + ' m)';
      const bestFixed = Math.min(resMin.totalTime, resMax.totalTime);
      const gain = bestFixed > 0 ? (100 * (bestFixed - resVar.totalTime)) / bestFixed : 0;
      $('gain-out').textContent =
        (gain >= 0 ? gain.toFixed(1) + '% faster' : (-gain).toFixed(1) + '% slower') +
        ' than best single-radius baseline';
      $('radii-out').textContent =
        resVar.rMin.toFixed(1) + ' m to ' + resVar.rMax.toFixed(1) + ' m';
      if ($('vns-out')) {
        const st = resVar.vnsStats;
        $('vns-out').textContent =
          st.rejected + ' rejected by windows, ' + st.exactEvals + ' exact DP';
      }
    }
    render();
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
    const idx = targets.findIndex((t) => Math.hypot(t.x - q.x, t.y - q.y) * scale() < 18);
    if (idx >= 0) {
      dragIdx = idx;
      e.preventDefault();
    }
  }

  function onMove(e) {
    if (dragIdx === null) return;
    e.preventDefault();
    const q = pointerWorld(e);
    const clamp = (v) => Math.max(-HALF * 0.9, Math.min(HALF * 0.9, v));
    targets[dragIdx] = { x: clamp(q.x), y: clamp(q.y) };
    solveAndRender();
  }

  function onUp() {
    if (dragIdx !== null) {
      dragIdx = null;
      solveAndRender();
    }
  }

  canvas.addEventListener('mousedown', onDown);
  window.addEventListener('mousemove', onMove);
  window.addEventListener('mouseup', onUp);
  canvas.addEventListener('touchstart', onDown, { passive: false });
  window.addEventListener('touchmove', onMove, { passive: false });
  window.addEventListener('touchend', onUp);
  window.addEventListener('resize', resize);
  window.addEventListener('themechange', render);

  $('vmin').addEventListener('input', syncLabels);
  $('vmax').addEventListener('input', syncLabels);
  $('amax').addEventListener('input', syncLabels);
  $('phimax').addEventListener('input', syncLabels);
  $('vmin').addEventListener('change', solveAndRender);
  $('vmax').addEventListener('change', solveAndRender);
  $('amax').addEventListener('change', solveAndRender);
  $('phimax').addEventListener('change', solveAndRender);
  $('k-samples').addEventListener('change', solveAndRender);
  $('l-samples').addEventListener('change', solveAndRender);
  $('baseline').addEventListener('change', render);
  $('preset').addEventListener('change', () => {
    const key = $('preset').value;
    if (PRESETS[key]) {
      targets = PRESETS[key]();
      solveAndRender();
    }
  });
  $('reset-btn').addEventListener('click', () => {
    $('preset').value = 'dense';
    targets = PRESETS.dense();
    $('vmin').value = '30';
    $('vmax').value = '67';
    $('amax').value = '2';
    $('phimax').value = '60';
    $('k-samples').value = '8';
    $('l-samples').value = '5';
    $('baseline').value = 'none';
    solveAndRender();
  });

  resize();
  solveAndRender();

  (window.__dubinsShareProviders = window.__dubinsShareProviders || []).push({
    get: () => ({ targets: targets.map((t) => [t.x, t.y]) }),
    set: (p, params) => {
      const raw = params ? params.get('targets') : p.targets;
      if (typeof raw !== 'string' || !raw) return;
      const clamp = (v) => Math.max(-HALF * 0.9, Math.min(HALF * 0.9, v));
      const pts = raw
        .split(';')
        .map((s) => s.split(',').map(parseFloat))
        .filter((a) => a.length === 2 && a.every(Number.isFinite))
        .map(([x, y]) => ({ x: clamp(x), y: clamp(y) }));
      if (pts.length >= 3) {
        targets = pts.slice(0, 12);
        solveAndRender();
      }
    },
  });
  if (window.DubinsShare && window.DubinsShare.sync) window.DubinsShare.sync();

  (window.__dubinsA11yMarkers = window.__dubinsA11yMarkers || []).push({
    canvas: canvas,
    getMarkers: () =>
      targets.slice(0, 12).map((t, idx) => ({
        id: 'target-' + idx,
        label: 'Target ' + (idx + 1),
        step: 25,
        fineStep: 5,
        canRotate: false,
        screen: () => toScreen(t),
        pos: () => ({ x: t.x, y: t.y }),
        move: (dx, dy) => {
          const clamp = (v) => Math.max(-HALF * 0.9, Math.min(HALF * 0.9, v));
          t.x = clamp(t.x + dx);
          t.y = clamp(t.y + dy);
          solveAndRender();
        },
      })),
  });
  if (window.DubinsA11y && window.DubinsA11y.flush) window.DubinsA11y.flush();
})();
