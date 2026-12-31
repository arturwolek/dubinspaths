// Interactive visualization for the Moving-Target Dubins TSP (IRG-TSP).
// Requires DubinsCore (dubins-core.js), CoopTiming (cooperative-timing.js),
// and MovingTargetTSP (moving-target-tsp.js).
(() => {
  const MT = MovingTargetTSP;
  const $ = (id) => document.getElementById(id);

  const canvas = $('canvas');
  const ctx = canvas.getContext('2d');
  const chart = $('chart');
  const cctx = chart.getContext('2d');

  const presetEl = $('preset');
  const modeEl = $('speed-mode');
  const radiusEl = $('radius');
  const ratioEl = $('speed-ratio');
  const iterEl = $('iterations');
  const timeEl = $('time-scrub');
  const winCheck = $('show-windows');
  const sampCheck = $('show-samples');
  const playBtn = $('play-btn');
  const seedBtn = $('seed-btn');
  const resetBtn = $('reset-btn');

  const HALF = MT.WORLD_HALF; // +/- 30 m
  const NOMINAL_RATIO = 0.30;
  const TARGET_COLORS = ['#1d6f7a', '#2e6b30', '#6e4c9a', '#8c5a14', '#9e354d', '#2b5b84'];

  let state = null;
  let solution = null;
  let polyline = [];
  let seed = 1;
  let currentTime = 0;
  let playing = false;
  let lastFrameMs = 0;
  let drag = null;
  let cssSize = 520;

  function loadPreset(key) {
    const p = MT.getPreset(key);
    state = {
      presetKey: key,
      depot: { ...p.depot },
      targets: p.targets.map((t) => ({ ...t })),
    };
    radiusEl.value = String(p.rMin);
    ratioEl.value = String(p.speedRatio);
    modeEl.value = p.speedMode || 'fixed';
    playing = false;
    playBtn.textContent = 'Play';
    currentTime = 0;
    updateControlLabels();
    replan();
  }

  function updateControlLabels() {
    $('radius-val').textContent = `${parseFloat(radiusEl.value).toFixed(1)} m`;
    $('speed-ratio-val').textContent = `${parseFloat(ratioEl.value).toFixed(2)}`;
    $('iterations-val').textContent = `${parseInt(iterEl.value, 10)}`;
    $('seed-val').textContent = `${seed}`;
    $('time-val').textContent = `${currentTime.toFixed(2)} s`;
  }

  function speedScale() {
    return parseFloat(ratioEl.value) / NOMINAL_RATIO;
  }

  let searchToken = 0;

  function options(extra) {
    return {
      vMax: MT.V_MAX,
      rMin: parseFloat(radiusEl.value),
      speedScale: speedScale(),
      speedMode: modeEl.value,
      iterations: parseInt(iterEl.value, 10),
      seed,
      ...extra,
    };
  }

  function show(result, status) {
    solution = result;
    if (solution.feasible) {
      polyline = MT.sampleSolutionPolyline(solution, 0.25);
      const tMax = Math.max(0.5, solution.tFinal);
      timeEl.max = tMax.toFixed(2);
      if (currentTime > tMax) currentTime = tMax;
      timeEl.value = currentTime.toFixed(2);
    } else {
      polyline = [];
      timeEl.max = '25';
      currentTime = 0;
      timeEl.value = '0';
    }
    $('search-out').textContent = status;
    updateControlLabels();
    updateReadouts();
    draw();
    drawChart();
  }

  // A short run gives a tour at once; the full search then continues in small time
  // slices and replaces the tour whenever it finds a shorter one.
  function replan(fastDrag = false) {
    const token = ++searchToken;
    const quick = options({ restarts: 1, iterations: Math.min(6, parseInt(iterEl.value, 10)) });
    show(MT.solve(state, quick), fastDrag ? 'preview' : 'run 1 of ' + MT.RESTARTS);
    if (fastDrag) return;
    const steps = MT.search(state, options());
    let shown = null;
    const slice = () => {
      if (token !== searchToken) return;
      const t0 = performance.now();
      let step = steps.next();
      while (!step.done && performance.now() - t0 < 40) step = steps.next();
      if (step.done) {
        show(step.value, 'finished, ' + MT.RESTARTS + ' runs');
        return;
      }
      const { run, runs, best } = step.value;
      const status = 'run ' + run + ' of ' + runs;
      if (best && best !== shown && (!solution.feasible || best.totalDist < solution.totalDist)) {
        shown = best;
        show(best, status);
      } else {
        $('search-out').textContent = status;
      }
      setTimeout(slice, 0);
    };
    setTimeout(slice, 30);
  }

  function updateReadouts() {
    if (!solution || !solution.feasible) {
      $('dist-out').textContent = 'infeasible';
      $('time-out').textContent = '-';
      $('order-out').textContent = solution ? solution.reason : '-';
      $('improve-out').textContent = '-';
      $('curv-out').textContent = '-';
      $('err-out').textContent = '-';
      return;
    }
    const m = solution.metrics;
    const pct = solution.initialCost > 1e-6
      ? ((solution.initialCost - solution.totalDist) / solution.initialCost) * 100
      : 0;
    const orderText = solution.visitOrder
      .map((v) => `${v.label}(${v.t.toFixed(1)}s)`)
      .join(' -> ');

    $('dist-out').textContent = `${solution.totalDist.toFixed(1)} m`;
    $('time-out').textContent = `${solution.tFinal.toFixed(2)} s`;
    $('order-out').textContent = orderText;
    $('improve-out').textContent = `${solution.initialCost.toFixed(1)} -> ${solution.totalDist.toFixed(1)} m (-${pct.toFixed(1)}%)`;
    const speedNote = modeEl.value === 'variable' ? ' [var]' : '';
    $('curv-out').textContent = `${m.maxCurvature.toFixed(3)} /m (viol ${m.maxCurvViolation.toExponential(1)})${speedNote}`;
    $('err-out').textContent = `${m.maxRendezvousErr.toFixed(4)} m (${m.allInWindows ? 'in windows' : 'window err'})`;
  }

  // ---- Coordinate transforms ----
  function resizeCanvas() {
    const dpr = window.devicePixelRatio || 1;
    const rect = canvas.getBoundingClientRect();
    const w = Math.max(280, Math.round(rect.width || 520));
    cssSize = w;
    canvas.width = Math.round(w * dpr);
    canvas.height = Math.round(w * dpr);
    canvas.style.height = `${w}px`;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);

    const crect = chart.getBoundingClientRect();
    const cw = Math.max(260, Math.round(crect.width || 600));
    const ch = Math.max(150, Math.round(crect.height || 170));
    chart.width = Math.round(cw * dpr);
    chart.height = Math.round(ch * dpr);
    cctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  }

  const PAD = 32;
  function w2c(x, y) {
    const inner = cssSize - 2 * PAD;
    return [
      PAD + ((x + HALF) / (2 * HALF)) * inner,
      PAD + ((HALF - y) / (2 * HALF)) * inner,
    ];
  }
  function c2w(px, py) {
    const inner = cssSize - 2 * PAD;
    return {
      x: ((px - PAD) / inner) * (2 * HALF) - HALF,
      y: HALF - ((py - PAD) / inner) * (2 * HALF),
    };
  }
  function scaleLen(L) {
    return (L / (2 * HALF)) * (cssSize - 2 * PAD);
  }

  function depotHandlePos() {
    const hLen = 4.2;
    return {
      x: state.depot.x + hLen * Math.cos(state.depot.th),
      y: state.depot.y + hLen * Math.sin(state.depot.th),
    };
  }

  function targetHandlePos(tar) {
    const st = MT.targetState(tar, 0, speedScale());
    const scale = 3.2; // seconds of displacement for visual arrow
    return { x: st.x + st.vx * scale, y: st.y + st.vy * scale };
  }

  // ---- Drawing helpers ----
  function drawArrowHead(x, y, ang, size, color) {
    ctx.save();
    ctx.translate(x, y);
    ctx.rotate(-ang); // canvas y is inverted
    ctx.fillStyle = color;
    ctx.beginPath();
    ctx.moveTo(size, 0);
    ctx.lineTo(-size * 0.75, size * 0.55);
    ctx.lineTo(-size * 0.4, 0);
    ctx.lineTo(-size * 0.75, -size * 0.55);
    ctx.closePath();
    ctx.fill();
    ctx.restore();
  }

  function drawStar(cx, cy, outerR, innerR, color, filled) {
    ctx.save();
    ctx.beginPath();
    for (let i = 0; i < 10; i++) {
      const r = i % 2 === 0 ? outerR : innerR;
      const a = -Math.PI / 2 + (i * Math.PI) / 5;
      const x = cx + r * Math.cos(a);
      const y = cy + r * Math.sin(a);
      if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
    }
    ctx.closePath();
    if (filled) {
      ctx.fillStyle = color;
      ctx.fill();
      ctx.strokeStyle = '#faf8f2';
      ctx.lineWidth = 1.4;
      ctx.stroke();
    } else {
      ctx.fillStyle = '#faf8f2';
      ctx.fill();
      ctx.strokeStyle = color;
      ctx.lineWidth = 1.8;
      ctx.stroke();
    }
    ctx.restore();
  }

  function draw() {
    if (!state) return;
    const W = cssSize;
    ctx.clearRect(0, 0, W, W);

    // Background paper
    ctx.fillStyle = '#faf8f2';
    ctx.fillRect(0, 0, W, W);

    // Subtle 10 m grid
    ctx.strokeStyle = '#e5e0d4';
    ctx.lineWidth = 1;
    for (let g = -HALF; g <= HALF; g += 10) {
      const [gx] = w2c(g, 0);
      const [, gy] = w2c(0, g);
      ctx.beginPath();
      ctx.moveTo(gx, PAD);
      ctx.lineTo(gx, W - PAD);
      ctx.stroke();
      ctx.beginPath();
      ctx.moveTo(PAD, gy);
      ctx.lineTo(W - PAD, gy);
      ctx.stroke();
    }

    // Workspace border
    ctx.strokeStyle = '#c9c3b5';
    ctx.lineWidth = 1.2;
    ctx.strokeRect(PAD, PAD, W - 2 * PAD, W - 2 * PAD);

    // Axis ticks
    ctx.fillStyle = '#6b6b6b';
    ctx.font = '11px ui-monospace, Menlo, Consolas, monospace';
    ctx.textAlign = 'center';
    for (let g = -HALF; g <= HALF; g += 10) {
      const [gx] = w2c(g, 0);
      ctx.fillText(`${g}`, gx, W - PAD + 14);
    }
    ctx.textAlign = 'right';
    ctx.textBaseline = 'middle';
    for (let g = -HALF; g <= HALF; g += 10) {
      const [, gy] = w2c(0, g);
      ctx.fillText(`${g}`, PAD - 6, gy);
    }
    ctx.textBaseline = 'alphabetic';

    const sScale = speedScale();
    const horizon = Math.max(solution && solution.feasible ? solution.tFinal : 24, ...state.targets.map((t) => t.tMax));

    // 2. Moving target tracks & time windows
    for (let i = 0; i < state.targets.length; i++) {
      const tar = state.targets[i];
      const col = TARGET_COLORS[i % TARGET_COLORS.length];

      // Full track (faint dashed)
      ctx.save();
      ctx.strokeStyle = col;
      ctx.globalAlpha = 0.28;
      ctx.lineWidth = 1.6;
      ctx.setLineDash([4, 4]);
      ctx.beginPath();
      const N = 64;
      for (let k = 0; k <= N; k++) {
        const t = (horizon * k) / N;
        const st = MT.targetState(tar, t, sScale);
        const [px, py] = w2c(st.x, st.y);
        if (k === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
      }
      ctx.stroke();
      ctx.restore();

      // Bold active time window [tMin, tMax]
      if (winCheck.checked) {
        ctx.save();
        ctx.strokeStyle = col;
        ctx.globalAlpha = 0.80;
        ctx.lineWidth = 3.2;
        ctx.lineCap = 'round';
        ctx.beginPath();
        const Nw = 48;
        for (let k = 0; k <= Nw; k++) {
          const t = tar.tMin + ((tar.tMax - tar.tMin) * k) / Nw;
          const st = MT.targetState(tar, t, sScale);
          const [px, py] = w2c(st.x, st.y);
          if (k === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
        }
        ctx.stroke();
        ctx.restore();
      }

      // Candidate space-time samples from last IRG iteration
      if (sampCheck.checked && solution && solution.samples && solution.samples[i]) {
        ctx.save();
        ctx.fillStyle = col;
        ctx.globalAlpha = 0.45;
        const sc = solution.samples[i];
        for (let k = 0; k < sc.length; k++) {
          const [sx, sy] = w2c(sc[k].pose.x, sc[k].pose.y);
          ctx.beginPath();
          ctx.arc(sx, sy, 2.4, 0, 2 * Math.PI);
          ctx.fill();
        }
        ctx.restore();
      }

      // Start (t=0) draggable marker & velocity handle
      const st0 = MT.targetState(tar, 0, sScale);
      const [x0, y0] = w2c(st0.x, st0.y);
      const vh = targetHandlePos(tar);
      const [hx, hy] = w2c(vh.x, vh.y);

      ctx.save();
      ctx.strokeStyle = col;
      ctx.lineWidth = 1.6;
      ctx.beginPath();
      ctx.moveTo(x0, y0);
      ctx.lineTo(hx, hy);
      ctx.stroke();

      // Small velocity handle dot
      ctx.fillStyle = '#faf8f2';
      ctx.strokeStyle = col;
      ctx.lineWidth = 1.6;
      ctx.beginPath();
      ctx.arc(hx, hy, 4.2, 0, 2 * Math.PI);
      ctx.fill();
      ctx.stroke();

      // Target start dot at t=0
      ctx.fillStyle = '#faf8f2';
      ctx.strokeStyle = col;
      ctx.lineWidth = 2.0;
      ctx.beginPath();
      ctx.arc(x0, y0, 4.8, 0, 2 * Math.PI);
      ctx.fill();
      ctx.stroke();

      // Target label near t=0
      ctx.font = '600 11px ui-monospace, Menlo, Consolas, monospace';
      ctx.fillStyle = col;
      ctx.strokeStyle = '#faf8f2';
      ctx.lineWidth = 3.5;
      ctx.textAlign = 'left';
      ctx.strokeText(tar.label, x0 + 7, y0 - 6);
      ctx.fillText(tar.label, x0 + 7, y0 - 6);
      ctx.restore();
    }

    // 3. Agent Dubins tour
    if (solution && solution.feasible && polyline.length > 1) {
      // Full planned curve (lighter future path)
      ctx.save();
      ctx.strokeStyle = '#a4450f';
      ctx.globalAlpha = currentTime > 0.01 ? 0.35 : 0.92;
      ctx.lineWidth = currentTime > 0.01 ? 2.2 : 2.8;
      ctx.lineJoin = 'round';
      ctx.lineCap = 'round';
      ctx.beginPath();
      for (let i = 0; i < polyline.length; i++) {
        const [px, py] = w2c(polyline[i].x, polyline[i].y);
        if (i === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
      }
      ctx.stroke();
      ctx.restore();

      // Traveled portion up to currentTime (bold orange)
      if (currentTime > 0.01) {
        ctx.save();
        ctx.strokeStyle = '#a4450f';
        ctx.lineWidth = 3.2;
        ctx.lineJoin = 'round';
        ctx.lineCap = 'round';
        ctx.beginPath();
        let started = false;
        for (let i = 0; i < polyline.length; i++) {
          if (polyline[i].t > currentTime) break;
          const [px, py] = w2c(polyline[i].x, polyline[i].y);
          if (!started) { ctx.moveTo(px, py); started = true; } else ctx.lineTo(px, py);
        }
        const curPose = MT.agentPoseAtTime(solution, currentTime);
        if (curPose) {
          const [ax, ay] = w2c(curPose.x, curPose.y);
          ctx.lineTo(ax, ay);
        }
        ctx.stroke();
        ctx.restore();
      }

      // Exact space-time interception markers with non-overlapping label placement
      const placedBoxes = [];
      const overlapsBox = (b) => placedBoxes.some((a) =>
        b.x1 < a.x2 && b.x2 > a.x1 && b.y1 < a.y2 && b.y2 > a.y1
      );
      for (let k = 0; k < solution.visitOrder.length; k++) {
        const v = solution.visitOrder[k];
        const col = TARGET_COLORS[v.targetIdx % TARGET_COLORS.length];
        const [ix, iy] = w2c(v.x, v.y);
        const reached = currentTime >= v.t - 0.08;

        ctx.save();
        ctx.beginPath();
        ctx.arc(ix, iy, reached ? 7.5 : 6.2, 0, 2 * Math.PI);
        ctx.fillStyle = reached ? '#a4450f' : '#faf8f2';
        ctx.fill();
        ctx.strokeStyle = reached ? '#faf8f2' : '#a4450f';
        ctx.lineWidth = 2.0;
        ctx.stroke();

        // Order number inside marker
        ctx.font = '600 10px ui-monospace, Menlo, Consolas, monospace';
        ctx.textAlign = 'center';
        ctx.textBaseline = 'middle';
        ctx.fillStyle = reached ? '#faf8f2' : '#a4450f';
        ctx.fillText(`${v.order}`, ix, iy + 0.5);

        // Interception time tag (choose first non-overlapping offset inside plot)
        ctx.textAlign = 'left';
        ctx.textBaseline = 'alphabetic';
        ctx.font = '11px ui-monospace, Menlo, Consolas, monospace';
        const tag = `${v.label} (t=${v.t.toFixed(1)}s)`;
        const tw = ctx.measureText(tag).width;
        const th = 13;
        const cands = [
          [ix + 9, iy - 7],
          [ix + 9, iy + 15],
          [ix - tw - 9, iy - 7],
          [ix - tw - 9, iy + 15],
          [ix - tw / 2, iy - 13],
          [ix - tw / 2, iy + 20],
          [ix + 10, iy - 21],
          [ix - tw - 10, iy + 27],
        ];
        let bestX = cands[0][0], bestY = cands[0][1];
        for (let ci = 0; ci < cands.length; ci++) {
          const cx = Math.max(PAD + 4, Math.min(W - PAD - tw - 4, cands[ci][0]));
          const cy = Math.max(PAD + th + 2, Math.min(W - PAD - 4, cands[ci][1]));
          const box = { x1: cx - 2, y1: cy - th, x2: cx + tw + 2, y2: cy + 3 };
          if (!overlapsBox(box)) {
            bestX = cx;
            bestY = cy;
            placedBoxes.push(box);
            break;
          }
          if (ci === cands.length - 1) {
            bestX = cx;
            bestY = cy;
            placedBoxes.push(box);
          }
        }
        ctx.strokeStyle = '#faf8f2';
        ctx.lineWidth = 3.5;
        ctx.strokeText(tag, bestX, bestY);
        ctx.fillStyle = col;
        ctx.fillText(tag, bestX, bestY);
        ctx.restore();
      }
    }

    // 4. Moving targets at currentTime
    for (let i = 0; i < state.targets.length; i++) {
      const tar = state.targets[i];
      const col = TARGET_COLORS[i % TARGET_COLORS.length];
      const st = MT.targetState(tar, currentTime, sScale);
      const [px, py] = w2c(st.x, st.y);
      const inWin = currentTime >= tar.tMin - 1e-3 && currentTime <= tar.tMax + 1e-3;

      // Pulse ring if currently intercepting
      if (solution && solution.feasible) {
        const hit = solution.visitOrder.find((v) => v.targetIdx === i);
        if (hit && Math.abs(currentTime - hit.t) < 0.35) {
          ctx.save();
          ctx.beginPath();
          ctx.arc(px, py, 12.5, 0, 2 * Math.PI);
          ctx.strokeStyle = '#a4450f';
          ctx.lineWidth = 2.2;
          ctx.stroke();
          ctx.restore();
        }
      }
      drawStar(px, py, 7.2, 3.4, col, inWin);
    }

    // 5. Depot pose and heading handle
    const [dx, dy] = w2c(state.depot.x, state.depot.y);
    const dh = depotHandlePos();
    const [dhx, dhy] = w2c(dh.x, dh.y);
    ctx.save();
    ctx.strokeStyle = '#0b5394';
    ctx.lineWidth = 2.0;
    ctx.beginPath();
    ctx.moveTo(dx, dy);
    ctx.lineTo(dhx, dhy);
    ctx.stroke();

    ctx.fillStyle = '#faf8f2';
    ctx.strokeStyle = '#0b5394';
    ctx.lineWidth = 1.8;
    ctx.beginPath();
    ctx.arc(dhx, dhy, 4.8, 0, 2 * Math.PI);
    ctx.fill();
    ctx.stroke();

    ctx.fillStyle = '#0b5394';
    ctx.strokeStyle = '#faf8f2';
    ctx.lineWidth = 2.0;
    ctx.beginPath();
    ctx.arc(dx, dy, 6.5, 0, 2 * Math.PI);
    ctx.fill();
    ctx.stroke();

    ctx.font = '600 11px ui-monospace, Menlo, Consolas, monospace';
    ctx.strokeStyle = '#faf8f2';
    ctx.lineWidth = 3.5;
    ctx.textAlign = 'left';
    ctx.strokeText('Depot', dx + 9, dy + 14);
    ctx.fillStyle = '#0b5394';
    ctx.fillText('Depot', dx + 9, dy + 14);
    ctx.restore();

    // 6. Agent vehicle icon at currentTime
    if (solution && solution.feasible) {
      const pose = MT.agentPoseAtTime(solution, currentTime);
      if (pose) {
        const [ax, ay] = w2c(pose.x, pose.y);
        drawArrowHead(ax, ay, pose.th, 11, '#a4450f');
        ctx.save();
        ctx.beginPath();
        ctx.arc(ax, ay, 2.5, 0, 2 * Math.PI);
        ctx.fillStyle = '#faf8f2';
        ctx.fill();
        ctx.restore();
      }
    }

    // Timestamp badge top-left inside canvas
    ctx.save();
    ctx.fillStyle = 'rgba(250, 248, 242, 0.9)';
    ctx.strokeStyle = '#c9c3b5';
    ctx.lineWidth = 1;
    const badge = `t = ${currentTime.toFixed(2)} s`;
    ctx.font = '600 12px ui-monospace, Menlo, Consolas, monospace';
    const bw = ctx.measureText(badge).width + 14;
    ctx.fillRect(PAD + 6, PAD + 6, bw, 22);
    ctx.strokeRect(PAD + 6, PAD + 6, bw, 22);
    ctx.fillStyle = '#1c1c1c';
    ctx.textAlign = 'left';
    ctx.fillText(badge, PAD + 13, PAD + 21);
    ctx.restore();
  }

  function drawChart() {
    const cw = chart.clientWidth || 600;
    const ch = chart.clientHeight || 170;
    cctx.clearRect(0, 0, cw, ch);
    cctx.fillStyle = '#faf8f2';
    cctx.fillRect(0, 0, cw, ch);

    if (!solution || !solution.feasible || !solution.history.length) {
      cctx.fillStyle = '#6b6b6b';
      cctx.font = '13px Times New Roman, Times, serif';
      cctx.textAlign = 'center';
      cctx.fillText('No feasible tour to plot.', cw / 2, ch / 2);
      return;
    }

    const hist = solution.history;
    const padL = 54, padR = 18, padT = 16, padB = 40;
    const pw = cw - padL - padR;
    const ph = ch - padT - padB;

    const maxIter = Math.max(1, hist[hist.length - 1].iter);
    const costs = hist.map((h) => h.cost);
    const minC = Math.min(...costs);
    const maxC = Math.max(...costs);
    const span = Math.max(4, (maxC - minC) * 1.25);
    const yLo = Math.max(0, minC - span * 0.15);
    const yHi = yLo + span;

    const xOf = (it) => padL + (it / maxIter) * pw;
    const yOf = (c) => padT + (1 - (c - yLo) / (yHi - yLo)) * ph;

    // Gridlines
    cctx.strokeStyle = '#e5e0d4';
    cctx.lineWidth = 1;
    for (let k = 0; k <= 3; k++) {
      const val = yLo + (k / 3) * (yHi - yLo);
      const y = yOf(val);
      cctx.beginPath();
      cctx.moveTo(padL, y);
      cctx.lineTo(cw - padR, y);
      cctx.stroke();
      cctx.fillStyle = '#6b6b6b';
      cctx.font = '11px ui-monospace, Menlo, Consolas, monospace';
      cctx.textAlign = 'right';
      cctx.textBaseline = 'middle';
      cctx.fillText(`${val.toFixed(0)}`, padL - 6, y);
    }

    // Axes
    cctx.strokeStyle = '#c9c3b5';
    cctx.beginPath();
    cctx.moveTo(padL, padT);
    cctx.lineTo(padL, padT + ph);
    cctx.lineTo(cw - padR, padT + ph);
    cctx.stroke();

    // X ticks
    cctx.textBaseline = 'alphabetic';
    cctx.textAlign = 'center';
    cctx.fillStyle = '#6b6b6b';
    const xTicks = Math.min(maxIter, 5);
    for (let k = 0; k <= xTicks; k++) {
      const it = Math.round((k / xTicks) * maxIter);
      cctx.fillText(`${it}`, xOf(it), padT + ph + 14);
    }
    cctx.fillText('IRG iteration (0 = DAG-DFS initial tour)', padL + pw / 2, ch - 6);

    // Y label
    cctx.save();
    cctx.translate(14, padT + ph / 2);
    cctx.rotate(-Math.PI / 2);
    cctx.textAlign = 'center';
    cctx.fillText('Tour dist (m)', 0, 0);
    cctx.restore();

    // Step-down convergence curve
    cctx.strokeStyle = '#0b5394';
    cctx.lineWidth = 2.2;
    cctx.beginPath();
    for (let i = 0; i < hist.length; i++) {
      const x = xOf(hist[i].iter);
      const y = yOf(hist[i].cost);
      if (i === 0) cctx.moveTo(x, y); else cctx.lineTo(x, y);
    }
    cctx.stroke();

    // Points
    for (let i = 0; i < hist.length; i++) {
      const x = xOf(hist[i].iter);
      const y = yOf(hist[i].cost);
      cctx.fillStyle = i === 0 ? '#a4450f' : '#0b5394';
      cctx.beginPath();
      cctx.arc(x, y, i === 0 || i === hist.length - 1 ? 3.5 : 2.2, 0, 2 * Math.PI);
      cctx.fill();
    }
  }

  // ---- Animation loop ----
  function tick(nowMs) {
    if (!playing) return;
    if (!solution || !solution.feasible) {
      playing = false;
      playBtn.textContent = 'Play';
      return;
    }
    const dt = Math.min(0.08, (nowMs - lastFrameMs) / 1000);
    lastFrameMs = nowMs;
    currentTime += dt * 2.5; // 2.5x playback speed for crisp viewing
    if (currentTime >= solution.tFinal) {
      currentTime = 0;
    }
    timeEl.value = currentTime.toFixed(2);
    $('time-val').textContent = `${currentTime.toFixed(2)} s`;
    draw();
    requestAnimationFrame(tick);
  }

  // ---- Pointer dragging ----
  function pointerCoords(ev) {
    const rect = canvas.getBoundingClientRect();
    return { px: ev.clientX - rect.left, py: ev.clientY - rect.top };
  }

  function findDragHit(px, py) {
    const hitR = 14;
    const distTo = (wx, wy) => {
      const [cx, cy] = w2c(wx, wy);
      return Math.hypot(px - cx, py - cy);
    };

    const dh = depotHandlePos();
    if (distTo(dh.x, dh.y) <= hitR) return { kind: 'depot-heading' };
    if (distTo(state.depot.x, state.depot.y) <= hitR) return { kind: 'depot' };

    const sScale = speedScale();
    for (let i = 0; i < state.targets.length; i++) {
      const vh = targetHandlePos(state.targets[i]);
      if (distTo(vh.x, vh.y) <= hitR) return { kind: 'target-vel', idx: i };
    }
    for (let i = 0; i < state.targets.length; i++) {
      const st0 = MT.targetState(state.targets[i], 0, sScale);
      if (distTo(st0.x, st0.y) <= hitR) return { kind: 'target-pos', idx: i };
    }
    return null;
  }

  const clampWorld = (v) => Math.max(-HALF + 1.5, Math.min(HALF - 1.5, v));

  canvas.addEventListener('pointerdown', (ev) => {
    const { px, py } = pointerCoords(ev);
    const hit = findDragHit(px, py);
    if (!hit) return;
    drag = hit;
    playing = false;
    playBtn.textContent = 'Play';
    canvas.setPointerCapture(ev.pointerId);
    ev.preventDefault();
  });

  canvas.addEventListener('pointermove', (ev) => {
    const { px, py } = pointerCoords(ev);
    if (!drag) {
      canvas.style.cursor = findDragHit(px, py) ? 'grab' : 'default';
      return;
    }
    canvas.style.cursor = 'grabbing';
    const w = c2w(px, py);
    const cx = clampWorld(w.x);
    const cy = clampWorld(w.y);

    if (drag.kind === 'depot') {
      state.depot.x = cx;
      state.depot.y = cy;
    } else if (drag.kind === 'depot-heading') {
      state.depot.th = Math.atan2(w.y - state.depot.y, w.x - state.depot.x);
    } else if (drag.kind === 'target-pos') {
      const tar = state.targets[drag.idx];
      if (tar.kind === 'orbit') {
        const st0 = MT.targetState(tar, 0, speedScale());
        tar.cx += cx - st0.x;
        tar.cy += cy - st0.y;
      } else {
        tar.x0 = cx;
        tar.y0 = cy;
      }
    } else if (drag.kind === 'target-vel') {
      const tar = state.targets[drag.idx];
      const sScale = Math.max(0.1, speedScale());
      const st0 = MT.targetState(tar, 0, sScale);
      const dvx = (w.x - st0.x) / 3.2;
      const dvy = (w.y - st0.y) / 3.2;
      const maxBaseSpeed = (0.55 * MT.V_MAX) / sScale;
      if (tar.kind === 'orbit') {
        // Project drag onto tangent to adjust angular velocity omega.
        const tx = -Math.sin(tar.a0), ty = Math.cos(tar.a0);
        const vt = Math.max(-maxBaseSpeed, Math.min(maxBaseSpeed, (dvx * tx + dvy * ty) / sScale));
        tar.omega = vt / Math.max(1.5, tar.R);
      } else {
        let bx = dvx / sScale, by = dvy / sScale;
        const spd = Math.hypot(bx, by);
        if (spd > maxBaseSpeed) {
          bx = (bx / spd) * maxBaseSpeed;
          by = (by / spd) * maxBaseSpeed;
        }
        tar.vx = bx;
        tar.vy = by;
      }
    }
    replan(true);
  });

  function endDrag() {
    if (!drag) return;
    drag = null;
    canvas.style.cursor = 'default';
    replan(false);
  }
  canvas.addEventListener('pointerup', endDrag);
  canvas.addEventListener('pointercancel', endDrag);

  // ---- Controls wiring ----
  presetEl.addEventListener('change', () => loadPreset(presetEl.value));
  modeEl.addEventListener('change', () => replan());
  radiusEl.addEventListener('input', () => { updateControlLabels(); replan(); });
  ratioEl.addEventListener('input', () => { updateControlLabels(); replan(); });
  iterEl.addEventListener('input', () => { updateControlLabels(); replan(); });
  winCheck.addEventListener('change', () => draw());
  sampCheck.addEventListener('change', () => draw());

  timeEl.addEventListener('input', () => {
    playing = false;
    playBtn.textContent = 'Play';
    currentTime = parseFloat(timeEl.value);
    $('time-val').textContent = `${currentTime.toFixed(2)} s`;
    draw();
  });

  playBtn.addEventListener('click', () => {
    if (!solution || !solution.feasible) return;
    playing = !playing;
    playBtn.textContent = playing ? 'Pause' : 'Play';
    if (playing) {
      if (currentTime >= solution.tFinal - 0.05) currentTime = 0;
      lastFrameMs = performance.now();
      requestAnimationFrame(tick);
    }
  });

  seedBtn.addEventListener('click', () => {
    seed += 1;
    updateControlLabels();
    replan();
  });

  resetBtn.addEventListener('click', () => {
    seed = 1;
    iterEl.value = '40';
    loadPreset(presetEl.value);
  });

  window.addEventListener('resize', () => {
    resizeCanvas();
    draw();
    drawChart();
  });

  // Expose state/solution for automated verification hooks.
  window.__MT_TSP_DEBUG__ = () => ({ state, solution });

  resizeCanvas();
  loadPreset(presetEl.value);

  (window.__dubinsShareProviders = window.__dubinsShareProviders || []).push({
    get: () => ({
      depot: [state.depot.x, state.depot.y, state.depot.th],
      tars: state.targets.map((t) => (
        t.kind === 'orbit' ? [t.cx, t.cy, t.omega] : [t.x0, t.y0, t.vx, t.vy]
      )),
      seed,
    }),
    set: (p) => {
      let changed = false;
      if (typeof p.depot === 'string' && p.depot) {
        const d = p.depot.split(',').map(Number);
        if (d.length === 3 && d.every(Number.isFinite)) {
          state.depot.x = clampWorld(d[0]);
          state.depot.y = clampWorld(d[1]);
          state.depot.th = d[2];
          changed = true;
        }
      }
      if (typeof p.tars === 'string' && p.tars) {
        const rows = p.tars.split(';').map((item) => item.split(',').map(Number));
        if (rows.length === state.targets.length) {
          rows.forEach((a, i) => {
            const tar = state.targets[i];
            if (!a.every(Number.isFinite)) return;
            if (tar.kind === 'orbit' && a.length === 3) {
              tar.cx = clampWorld(a[0]);
              tar.cy = clampWorld(a[1]);
              tar.omega = Math.max(-2, Math.min(2, a[2]));
              changed = true;
            } else if (tar.kind !== 'orbit' && a.length === 4) {
              tar.x0 = clampWorld(a[0]);
              tar.y0 = clampWorld(a[1]);
              tar.vx = Math.max(-20, Math.min(20, a[2]));
              tar.vy = Math.max(-20, Math.min(20, a[3]));
              changed = true;
            }
          });
        }
      }
      if (typeof p.seed === 'number' && p.seed >= 1) {
        seed = Math.floor(p.seed);
        changed = true;
      }
      if (changed) {
        updateControlLabels();
        replan(false);
      }
    },
  });
  if (window.DubinsShare && window.DubinsShare.sync) window.DubinsShare.sync();

  (window.__dubinsA11yMarkers = window.__dubinsA11yMarkers || []).push({
    canvas,
    getMarkers: () => {
      const list = [
        {
          id: 'depot', label: 'Depot pose', step: 1.5, fineStep: 0.3, rotStep: Math.PI / 18,
          screen: () => { const [x, y] = w2c(state.depot.x, state.depot.y); return { x, y }; },
          pos: () => state.depot, canRotate: true,
          move: (dx, dy) => {
            state.depot.x = clampWorld(state.depot.x + dx);
            state.depot.y = clampWorld(state.depot.y + dy);
            replan(false);
          },
          rotate: (dth) => { state.depot.th += dth; replan(false); },
        },
      ];
      state.targets.slice(0, 6).forEach((tar, i) => {
        list.push({
          id: 'target-' + i, label: 'Target ' + tar.label, step: 1.5, fineStep: 0.3,
          screen: () => {
            const st0 = MT.targetState(state.targets[i], 0, speedScale());
            const [x, y] = w2c(st0.x, st0.y);
            return { x, y };
          },
          pos: () => MT.targetState(state.targets[i], 0, speedScale()),
          canRotate: false,
          move: (dx, dy) => {
            const t = state.targets[i];
            if (!t) return;
            if (t.kind === 'orbit') {
              t.cx = clampWorld(t.cx + dx);
              t.cy = clampWorld(t.cy + dy);
            } else {
              t.x0 = clampWorld(t.x0 + dx);
              t.y0 = clampWorld(t.y0 + dy);
            }
            replan(false);
          },
        });
      });
      return list;
    },
  });
  if (window.DubinsA11y && window.DubinsA11y.flush) window.DubinsA11y.flush();
})();
