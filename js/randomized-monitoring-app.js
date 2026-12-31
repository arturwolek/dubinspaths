// Interactive visualizer for randomized continuous target monitoring with
// curvature-constrained agents and quintic Bezier transition paths.
// Based on Stephens, Manyam, Casbeer, Cichella, and Kunz (ICUAS 2019).

(function () {
  'use strict';

  const $ = (id) => document.getElementById(id);
  const TAU = 2 * Math.PI;
  const HALF = 20.0; // canvas spans [-20, 20] in both axes

  const canvas = $('canvas');
  const ctx = canvas.getContext('2d');
  const chart = $('chart');
  const cCtx = chart.getContext('2d');

  // Distinct colorblind-friendly palette matching site theme
  const AGENT_COLORS = ['#a4450f', '#0b5394', '#2e6b30'];
  const AGENT_FILLS = [
    'rgba(164, 69, 15, 0.14)',
    'rgba(11, 83, 148, 0.14)',
    'rgba(46, 107, 48, 0.14)',
  ];

  let target = { x: 0, y: 0 };
  let seed = 1;
  let plan = null;
  let simTime = 0;
  let playing = true;
  let lastFrameMs = null;
  let draggingTarget = false;
  let scrubbingChart = false;
  let dragStartTarget = null;

  const width = () => canvas.getBoundingClientRect().width;
  const scale = () => width() / (2 * HALF);
  const toScreen = (p) => {
    const w = width();
    const s = w / (2 * HALF);
    return { x: w * 0.5 + p.x * s, y: w * 0.5 - p.y * s };
  };
  const toWorld = (sx, sy) => {
    const w = width();
    const s = w / (2 * HALF);
    return { x: (sx - w * 0.5) / s, y: (w * 0.5 - sy) / s };
  };

  function getParams() {
    const scenario = $('scenario').value;
    const numAgents = parseInt($('agents').value, 10);
    const rMin = parseFloat($('rmin').value);
    const Ro = parseFloat($('ro').value);
    const minRm = (scenario === 'persistent' && numAgents === 2) ? 5.0 : 3.0;
    const Ri = Math.max(4.2, Math.min(parseFloat($('ri').value), +(Ro - minRm).toFixed(1)));
    const physRnCap = Math.floor((Math.sqrt(Ri * Ri + rMin * rMin) - rMin - 0.35) * 5) / 5;
    const Rn = Math.max(1.2, Math.min(parseFloat($('rn').value), Ri - 1.4, physRnCap));
    return { scenario, numAgents, rMin, Ro, Ri, Rn };
  }

  function syncSliderLabels(p) {
    $('rmin-val').textContent = p.rMin.toFixed(2);
    $('ro-val').textContent = p.Ro.toFixed(1);
    $('ri-val').textContent = p.Ri.toFixed(1);
    $('rn-val').textContent = p.Rn.toFixed(1);
    $('seed-val').textContent = String(seed);
  }

  function translatePlan(dx, dy) {
    if (!plan) return;
    plan.target = { x: plan.target.x + dx, y: plan.target.y + dy };
    for (let j = 0; j < plan.agents.length; j++) {
      const a = plan.agents[j];
      for (let r = 0; r < a.segments.length; r++) {
        const sg = a.segments[r];
        sg.start.x += dx; sg.start.y += dy;
        sg.end.x += dx; sg.end.y += dy;
      }
      for (let r = 0; r < a.curves.length; r++) {
        const c = a.curves[r];
        for (let k = 0; k < c.P.length; k++) { c.P[k].x += dx; c.P[k].y += dy; }
        for (let k = 0; k < c.samples.length; k++) { c.samples[k].x += dx; c.samples[k].y += dy; }
        for (let k = 0; k < c.hulls.length; k++) {
          const h = c.hulls[k];
          for (let m = 0; m < h.length; m++) { h[m].x += dx; h[m].y += dy; }
        }
        if (c.dubinsRef && c.dubinsRef.pts) {
          for (let k = 0; k < c.dubinsRef.pts.length; k++) {
            c.dubinsRef.pts[k].x += dx;
            c.dubinsRef.pts[k].y += dy;
          }
        }
      }
    }
  }

  function solvePlan() {
    const p = getParams();
    // Keep slider values consistent with ordering Rn < Ri < Ro
    if (parseFloat($('ri').value) !== p.Ri) $('ri').value = p.Ri.toFixed(1);
    if (parseFloat($('rn').value) !== p.Rn) $('rn').value = p.Rn.toFixed(1);
    syncSliderLabels(p);

    plan = RandomizedMonitoring.planMission({
      target: { x: target.x, y: target.y },
      Rn: p.Rn,
      Ri: p.Ri,
      Ro: p.Ro,
      rMin: p.rMin,
      numAgents: p.numAgents,
      scenario: p.scenario,
      seed: seed,
      sMin: 1.0,
      sMax: 4.5,
    });

    if (simTime > plan.totalDuration) simTime = 0;
    updateReadout();
    render();
  }

  function activeRoundForTime() {
    if (!plan || plan.scenario === 'initial') return 0;
    const perRound = plan.totalDuration / plan.numRounds;
    return Math.min(plan.numRounds - 1, Math.floor((simTime % plan.totalDuration) / perRound));
  }

  function updateReadout() {
    if (!plan) return;
    const st = plan.stats;
    const states = plan.agents.map((_, j) => RandomizedMonitoring.evalAgentAtTime(plan, j, simTime));
    const activeLabels = [];
    for (let j = 0; j < states.length; j++) {
      if (states[j].monitoring) activeLabels.push(plan.agents[j].label);
    }

    const covPct = (100 * st.coverageFraction).toFixed(1);
    if (plan.scenario === 'initial' && simTime < plan.tMonitorWindowStart) {
      $('active-out').textContent = 'approaching Co (relay ' + covPct + '%)';
    } else if (activeLabels.length > 0) {
      $('active-out').textContent = activeLabels.join(', ') + ' (' + covPct + '% covered)';
    } else {
      $('active-out').textContent = 'handoff gap (' + covPct + '% covered)';
    }

    const curvTag = st.allCurvFeasible ? 'ok' : 'exceeds limit';
    $('curv-out').textContent =
      st.maxKappa.toFixed(3) + ' <= ' + st.kappaMax.toFixed(2) + ' (' + curvTag + ')';

    const exclTag = st.allExclFeasible ? 'clear' : 'overlap';
    $('excl-out').textContent =
      'min ' + st.minDist.toFixed(2) + ' > ' + st.Rn.toFixed(1) + ' (' + exclTag + ')';

    const lenStr = st.lengths.map((L, i) => 'V' + (i + 1) + ' ' + L.toFixed(1)).join(', ');
    $('len-out').textContent = lenStr;

    $('agents-out').textContent =
      'n_min = ' + st.nMin + ' (d_max ~ ' + st.dMax.toFixed(1) + ', Rm = ' + plan.Rm.toFixed(1) + ')';
  }

  function drawArrowHead(x, y, th, size, color) {
    ctx.save();
    ctx.translate(x, y);
    ctx.rotate(-th); // canvas y is inverted relative to math y
    ctx.fillStyle = color;
    ctx.beginPath();
    ctx.moveTo(size, 0);
    ctx.lineTo(-size * 0.75, size * 0.58);
    ctx.lineTo(-size * 0.45, 0);
    ctx.lineTo(-size * 0.75, -size * 0.58);
    ctx.closePath();
    ctx.fill();
    ctx.restore();
  }

  function drawSensorFootprint(st, color, fill, isMonitoring) {
    // Forward-downward body-fixed sensor footprint projected ahead of agent
    // Covers radial interval [d_near, d_far] = [Ri, Ro] from agent's current range when heading inward
    const s = scale();
    const nearDist = 1.6;
    const farDist = Math.max(plan.Ro, 8.0);
    const halfAngle = 0.20;
    const sp = toScreen(st);
    const th = st.th;

    const p1 = toScreen({
      x: st.x + nearDist * Math.cos(th - halfAngle),
      y: st.y + nearDist * Math.sin(th - halfAngle),
    });
    const p2 = toScreen({
      x: st.x + farDist * Math.cos(th - halfAngle),
      y: st.y + farDist * Math.sin(th - halfAngle),
    });
    const p3 = toScreen({
      x: st.x + farDist * Math.cos(th + halfAngle),
      y: st.y + farDist * Math.sin(th + halfAngle),
    });
    const p4 = toScreen({
      x: st.x + nearDist * Math.cos(th + halfAngle),
      y: st.y + nearDist * Math.sin(th + halfAngle),
    });

    ctx.save();
    ctx.fillStyle = isMonitoring ? 'rgba(46, 107, 48, 0.18)' : fill;
    ctx.strokeStyle = isMonitoring ? '#2e6b30' : color;
    ctx.lineWidth = isMonitoring ? 1.5 : 0.9;
    ctx.beginPath();
    ctx.moveTo(p1.x, p1.y);
    ctx.lineTo(p2.x, p2.y);
    ctx.lineTo(p3.x, p3.y);
    ctx.lineTo(p4.x, p4.y);
    ctx.closePath();
    ctx.fill();
    ctx.stroke();

    // Faint boresight ray from agent toward footprint center
    ctx.setLineDash([3, 3]);
    ctx.beginPath();
    ctx.moveTo(sp.x, sp.y);
    ctx.lineTo(0.5 * (p2.x + p3.x), 0.5 * (p2.y + p3.y));
    ctx.stroke();
    ctx.restore();
  }

  function render() {
    const w = width();
    if (w <= 0) return;
    ctx.clearRect(0, 0, w, w);
    const s = scale();

    // Background grid (every 5 units)
    for (let g = -HALF; g <= HALF; g += 5) {
      const p1 = toScreen({ x: g, y: -HALF }), p2 = toScreen({ x: g, y: HALF });
      ctx.strokeStyle = g === 0 ? '#c4beb2' : '#e7e2d7';
      ctx.lineWidth = 1;
      ctx.beginPath(); ctx.moveTo(p1.x, p1.y); ctx.lineTo(p2.x, p2.y); ctx.stroke();
      const q1 = toScreen({ x: -HALF, y: g }), q2 = toScreen({ x: HALF, y: g });
      ctx.beginPath(); ctx.moveTo(q1.x, q1.y); ctx.lineTo(q2.x, q2.y); ctx.stroke();
    }

    if (!plan) return;

    const T = plan.target;
    const tScr = toScreen(T);

    // Outer monitoring circle Co and monitoring annulus [Ri, Ro]
    ctx.save();
    ctx.beginPath();
    ctx.arc(tScr.x, tScr.y, plan.Ro * s, 0, TAU);
    ctx.fillStyle = 'rgba(11, 83, 148, 0.06)';
    ctx.fill();
    ctx.strokeStyle = '#0b5394';
    ctx.lineWidth = 1.6;
    ctx.stroke();

    // Inner monitoring circle Ci (cuts out annulus)
    ctx.beginPath();
    ctx.arc(tScr.x, tScr.y, plan.Ri * s, 0, TAU);
    ctx.fillStyle = '#faf8f2';
    ctx.fill();
    ctx.strokeStyle = '#6d8fb0';
    ctx.lineWidth = 1.3;
    ctx.setLineDash([5, 4]);
    ctx.stroke();
    ctx.setLineDash([]);

    // Exclusion zone Cn (and 16-gon outer approximation)
    ctx.beginPath();
    ctx.arc(tScr.x, tScr.y, plan.Rn * s, 0, TAU);
    ctx.fillStyle = 'rgba(164, 69, 15, 0.14)';
    ctx.fill();
    ctx.strokeStyle = '#a4450f';
    ctx.lineWidth = 1.5;
    ctx.setLineDash([4, 3]);
    ctx.stroke();
    ctx.setLineDash([]);
    ctx.restore();

    // Subtle circle labels
    ctx.fillStyle = '#555555';
    ctx.font = '12px ui-monospace, Menlo, Consolas, monospace';
    ctx.fillText('Co', tScr.x + plan.Ro * s * 0.72 + 4, tScr.y - plan.Ro * s * 0.72 - 3);
    ctx.fillText('Ci', tScr.x + plan.Ri * s * 0.72 + 3, tScr.y - plan.Ri * s * 0.72 - 2);
    ctx.fillText('Cn', tScr.x + plan.Rn * s + 3, tScr.y + 4);

    const showHulls = $('show-hulls').checked;
    const showDubins = $('show-dubins').checked;
    const curRound = activeRoundForTime();

    // Pre-compute live agent states so each agent highlights its own active round curve/segment
    const liveStates = plan.agents.map((_, j) => RandomizedMonitoring.evalAgentAtTime(plan, j, simTime));

    // Draw inactive rounds lightly in persistent mode so user sees randomized diversity
    if (plan.scenario === 'persistent') {
      for (let j = 0; j < plan.agents.length; j++) {
        const a = plan.agents[j];
        const activeR = liveStates[j].round;
        for (let r = 0; r < a.curves.length; r++) {
          if (r === activeR) continue;
          const pts = a.curves[r].samples;
          ctx.save();
          ctx.strokeStyle = AGENT_COLORS[j];
          ctx.globalAlpha = 0.16;
          ctx.lineWidth = 1.3;
          ctx.beginPath();
          for (let i = 0; i < pts.length; i++) {
            const sp = toScreen(pts[i]);
            if (i) ctx.lineTo(sp.x, sp.y);
            else ctx.moveTo(sp.x, sp.y);
          }
          ctx.stroke();
          ctx.restore();
        }
      }
    }

    // Draw each agent's active curve, optional Dubins guess, optional de Casteljau hulls, and monitoring segment
    for (let j = 0; j < plan.agents.length; j++) {
      const a = plan.agents[j];
      const color = AGENT_COLORS[j];
      const activeR = liveStates[j].round;
      const curve = a.curves[activeR];
      const sg = a.segments[activeR];

      // Optional de Casteljau subdivided convex hulls (depth-3 8-piece hulls matching solver clearance check + control points)
      if (showHulls) {
        const hulls = curve.hulls || RandomizedMonitoring.subdivideQuintic(curve.P, 3).map(RandomizedMonitoring.convexHull);
        ctx.save();
        ctx.fillStyle = 'rgba(116, 27, 71, 0.08)';
        ctx.strokeStyle = 'rgba(116, 27, 71, 0.55)';
        ctx.lineWidth = 1.1;
        ctx.setLineDash([4, 3]);
        for (let hIdx = 0; hIdx < hulls.length; hIdx++) {
          const h = hulls[hIdx];
          if (h.length < 2) continue;
          ctx.beginPath();
          for (let m = 0; m < h.length; m++) {
            const sp = toScreen(h[m]);
            if (m) ctx.lineTo(sp.x, sp.y);
            else ctx.moveTo(sp.x, sp.y);
          }
          ctx.closePath();
          ctx.fill();
          ctx.stroke();
        }
        ctx.setLineDash([]);
        // Control points P0..P5
        ctx.fillStyle = '#741b47';
        for (let k = 0; k < curve.P.length; k++) {
          const sp = toScreen(curve.P[k]);
          ctx.beginPath();
          ctx.arc(sp.x, sp.y, 2.8, 0, TAU);
          ctx.fill();
        }
        ctx.restore();
      }

      // Optional Dubins initial guess
      if (showDubins && curve.dubinsRef && curve.dubinsRef.pts) {
        const dPts = curve.dubinsRef.pts;
        ctx.save();
        ctx.strokeStyle = color;
        ctx.globalAlpha = 0.45;
        ctx.lineWidth = 1.6;
        ctx.setLineDash([5, 5]);
        ctx.beginPath();
        for (let i = 0; i < dPts.length; i++) {
          const sp = toScreen(dPts[i]);
          if (i) ctx.lineTo(sp.x, sp.y);
          else ctx.moveTo(sp.x, sp.y);
        }
        ctx.stroke();
        ctx.restore();
      }

      // Quintic Bezier transition curve
      ctx.save();
      ctx.strokeStyle = color;
      ctx.lineWidth = 2.5;
      ctx.beginPath();
      for (let i = 0; i < curve.samples.length; i++) {
        const sp = toScreen(curve.samples[i]);
        if (i) ctx.lineTo(sp.x, sp.y);
        else ctx.moveTo(sp.x, sp.y);
      }
      ctx.stroke();
      ctx.restore();

      // Straight radial monitoring segment (Co -> Ci)
      const sScr = toScreen(sg.start);
      const fScr = toScreen(sg.end);
      ctx.save();
      ctx.strokeStyle = color;
      ctx.lineWidth = 4.2;
      ctx.lineCap = 'round';
      ctx.beginPath();
      ctx.moveTo(sScr.x, sScr.y);
      ctx.lineTo(fScr.x, fScr.y);
      ctx.stroke();
      ctx.restore();

      // Entry marker on Co
      ctx.fillStyle = '#faf8f2';
      ctx.strokeStyle = color;
      ctx.lineWidth = 2.0;
      ctx.beginPath();
      ctx.arc(sScr.x, sScr.y, 4.0, 0, TAU);
      ctx.fill();
      ctx.stroke();
    }

    // Draw live footprints + vehicles using pre-computed liveStates
    let anyMonitoring = false;
    for (let j = 0; j < plan.agents.length; j++) {
      const st = liveStates[j];
      if (st.monitoring) anyMonitoring = true;
      const color = AGENT_COLORS[j];
      const fill = AGENT_FILLS[j];

      if (st.monitoring) {
        drawSensorFootprint(st, color, fill, true);
      }
      const sp = toScreen(st);
      drawArrowHead(sp.x, sp.y, st.th, 9.5, color);

      // Agent label
      ctx.fillStyle = color;
      ctx.font = '600 12px ui-monospace, Menlo, Consolas, monospace';
      ctx.fillText(plan.agents[j].label, sp.x + 9, sp.y - 7);
    }

    // Draggable target center marker T (green halo when actively monitored)
    ctx.save();
    if (anyMonitoring) {
      ctx.beginPath();
      ctx.arc(tScr.x, tScr.y, 10.5, 0, TAU);
      ctx.fillStyle = 'rgba(46, 107, 48, 0.25)';
      ctx.fill();
    }
    ctx.beginPath();
    ctx.arc(tScr.x, tScr.y, 5.5, 0, TAU);
    ctx.fillStyle = anyMonitoring ? '#2e6b30' : '#1c1c1c';
    ctx.fill();
    ctx.strokeStyle = '#faf8f2';
    ctx.lineWidth = 1.6;
    ctx.stroke();
    ctx.fillStyle = '#1c1c1c';
    ctx.font = '600 12px ui-monospace, Menlo, Consolas, monospace';
    ctx.fillText('T', tScr.x - 15, tScr.y - 8);
    ctx.restore();

    drawChart(curRound);
  }

  function drawChart(curRound) {
    const w = chart.getBoundingClientRect().width;
    const h = chart.getBoundingClientRect().height;
    if (w <= 0 || h <= 0) return;
    cCtx.clearRect(0, 0, w, h);
    if (!plan) return;

    const padL = 44, padR = 14, padT = 14, padB = 42;
    const pw = w - padL - padR;
    const ph = h - padT - padB;
    const kMax = plan.kappaMax;
    const yLim = kMax * 1.18;

    // Frame for curvature plot kappa(zeta)
    cCtx.strokeStyle = '#c9c3b5';
    cCtx.lineWidth = 1;
    cCtx.strokeRect(padL, padT, pw, ph);

    const mapY = (k) => padT + ph * 0.5 - (k / yLim) * (ph * 0.5);

    // Zero line
    cCtx.strokeStyle = '#dcd6c8';
    cCtx.beginPath();
    cCtx.moveTo(padL, mapY(0));
    cCtx.lineTo(padL + pw, mapY(0));
    cCtx.stroke();

    // Curvature bounds +/- kappa_max
    cCtx.save();
    cCtx.strokeStyle = '#a4450f';
    cCtx.lineWidth = 1.1;
    cCtx.setLineDash([4, 4]);
    const yTop = mapY(kMax), yBot = mapY(-kMax);
    cCtx.beginPath();
    cCtx.moveTo(padL, yTop); cCtx.lineTo(padL + pw, yTop);
    cCtx.moveTo(padL, yBot); cCtx.lineTo(padL + pw, yBot);
    cCtx.stroke();
    cCtx.restore();

    // Curvature curves for active round
    for (let j = 0; j < plan.agents.length; j++) {
      const pts = plan.agents[j].curves[curRound].samples;
      cCtx.strokeStyle = AGENT_COLORS[j];
      cCtx.lineWidth = 2.0;
      cCtx.beginPath();
      for (let i = 0; i < pts.length; i++) {
        const x = padL + pts[i].zeta * pw;
        const y = mapY(Math.max(-yLim, Math.min(yLim, pts[i].kappa)));
        if (i) cCtx.lineTo(x, y);
        else cCtx.moveTo(x, y);
      }
      cCtx.stroke();
    }

    // Y-axis labels
    cCtx.fillStyle = '#555555';
    cCtx.font = '11px ui-monospace, Menlo, Consolas, monospace';
    cCtx.fillText('+' + kMax.toFixed(2), 3, yTop + 4);
    cCtx.fillText('0', 22, mapY(0) + 4);
    cCtx.fillText('-' + kMax.toFixed(2), 3, yBot + 4);

    // Lower coverage relay timeline strip (clickable/scrubbable over time t)
    const stripY = padT + ph + 12;
    const stripH = 16;
    cCtx.fillStyle = '#ebe7dc';
    cCtx.fillRect(padL, stripY, pw, stripH);

    const totT = plan.totalDuration;
    for (let j = 0; j < plan.agents.length; j++) {
      const segs = plan.agents[j].segments;
      cCtx.fillStyle = AGENT_COLORS[j];
      const rowH = stripH / plan.agents.length;
      const ry = stripY + j * rowH;
      for (let r = 0; r < segs.length; r++) {
        const sg = segs[r];
        const x1 = padL + (sg.tStart / totT) * pw;
        const x2 = padL + (Math.min(sg.tEnd, totT) / totT) * pw;
        cCtx.fillRect(x1, ry + 0.5, Math.max(1.5, x2 - x1), Math.max(2, rowH - 1));
        if (sg.tEnd > totT) {
          const wrapW = ((sg.tEnd - totT) / totT) * pw;
          cCtx.fillRect(padL, ry + 0.5, wrapW, Math.max(2, rowH - 1));
        }
      }
    }

    cCtx.strokeStyle = '#c9c3b5';
    cCtx.strokeRect(padL, stripY, pw, stripH);

    // Current time playhead on timeline strip
    const playX = padL + ((simTime % totT) / totT) * pw;
    cCtx.strokeStyle = '#1c1c1c';
    cCtx.lineWidth = 2;
    cCtx.beginPath();
    cCtx.moveTo(playX, stripY - 3);
    cCtx.lineTo(playX, stripY + stripH + 3);
    cCtx.stroke();

    cCtx.fillStyle = '#555555';
    cCtx.fillText('relay', 4, stripY + 12);
    cCtx.fillText('t = ' + simTime.toFixed(1) + ' s / ' + totT.toFixed(1) + ' s', padL, h - 2);
  }

  function resize() {
    const dpr = window.devicePixelRatio || 1;
    const w = width();
    if (w > 0) {
      canvas.width = canvas.height = Math.round(w * dpr);
      ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    }
    const cw = chart.getBoundingClientRect().width;
    const ch = chart.getBoundingClientRect().height;
    if (cw > 0 && ch > 0) {
      chart.width = Math.round(cw * dpr);
      chart.height = Math.round(ch * dpr);
      cCtx.setTransform(dpr, 0, 0, dpr, 0, 0);
    }
    render();
  }

  function pointerOnCanvas(e) {
    const rect = canvas.getBoundingClientRect();
    const pt = e.touches ? e.touches[0] : e;
    return toWorld(pt.clientX - rect.left, pt.clientY - rect.top);
  }

  function onDown(e) {
    const p = pointerOnCanvas(e);
    if (Math.hypot(p.x - target.x, p.y - target.y) <= Math.max(2.2, plan ? plan.Rn : 2.0)) {
      draggingTarget = true;
      dragStartTarget = { x: target.x, y: target.y };
      e.preventDefault();
    }
  }

  function onMove(e) {
    if (!draggingTarget) return;
    e.preventDefault();
    const p = pointerOnCanvas(e);
    const nx = Math.max(-5.5, Math.min(5.5, p.x));
    const ny = Math.max(-5.5, Math.min(5.5, p.y));
    const dx = nx - target.x;
    const dy = ny - target.y;
    target.x = nx;
    target.y = ny;
    if (plan && plan.scenario === 'persistent') {
      translatePlan(dx, dy);
      updateReadout();
      render();
    } else {
      solvePlan();
    }
  }

  function onUp() {
    if (!draggingTarget) return;
    draggingTarget = false;
    if (plan && plan.scenario === 'initial' && dragStartTarget) {
      solvePlan();
    }
  }

  function scrubChart(e) {
    if (!plan) return;
    const rect = chart.getBoundingClientRect();
    const pt = e.touches ? e.touches[0] : e;
    const padL = 44, padR = 14;
    const pw = rect.width - padL - padR;
    const frac = Math.max(0, Math.min(1, (pt.clientX - rect.left - padL) / Math.max(1, pw)));
    simTime = frac * plan.totalDuration;
    updateReadout();
    render();
  }

  function tick(now) {
    if (lastFrameMs === null) lastFrameMs = now;
    const dt = Math.min(0.08, (now - lastFrameMs) / 1000);
    lastFrameMs = now;
    if (playing && plan && !scrubbingChart) {
      simTime += dt * 1.8;
      if (simTime >= plan.totalDuration) {
        simTime = simTime % plan.totalDuration;
      }
      updateReadout();
      render();
    }
    requestAnimationFrame(tick);
  }

  // Event bindings
  canvas.addEventListener('mousedown', onDown);
  window.addEventListener('mousemove', onMove);
  window.addEventListener('mouseup', onUp);
  canvas.addEventListener('touchstart', onDown, { passive: false });
  window.addEventListener('touchmove', onMove, { passive: false });
  window.addEventListener('touchend', onUp);

  chart.addEventListener('mousedown', (e) => { scrubbingChart = true; scrubChart(e); });
  window.addEventListener('mousemove', (e) => { if (scrubbingChart) scrubChart(e); });
  window.addEventListener('mouseup', () => { scrubbingChart = false; });

  ['scenario', 'agents'].forEach((id) => $(id).addEventListener('change', () => {
    simTime = 0;
    solvePlan();
  }));
  ['rmin', 'ro', 'ri', 'rn'].forEach((id) => $(id).addEventListener('input', solvePlan));
  ['show-hulls', 'show-dubins'].forEach((id) => $(id).addEventListener('change', render));

  $('play-btn').addEventListener('click', () => {
    playing = !playing;
    $('play-btn').textContent = playing ? 'Pause' : 'Play';
  });

  $('seed-btn').addEventListener('click', () => {
    seed += 1;
    simTime = 0;
    solvePlan();
  });

  $('reset-btn').addEventListener('click', () => {
    target = { x: 0, y: 0 };
    seed = 1;
    simTime = 0;
    playing = true;
    $('play-btn').textContent = 'Pause';
    $('scenario').value = 'persistent';
    $('agents').value = '3';
    $('rmin').value = '0.6';
    $('ro').value = '10.0';
    $('ri').value = '5.0';
    $('rn').value = '2.0';
    $('show-hulls').checked = false;
    $('show-dubins').checked = false;
    solvePlan();
  });

  window.addEventListener('resize', resize);

  // Expose live state for automated verification
  window.__RM_STATE__ = () => ({ plan, simTime, seed, target });

  resize();
  solvePlan();
  requestAnimationFrame(tick);

  const clampT = (v) => Math.max(-5.5, Math.min(5.5, v));
  (window.__dubinsShareProviders = window.__dubinsShareProviders || []).push({
    get: () => ({ tgt: [target.x, target.y], seed: seed }),
    set: (p) => {
      let changed = false;
      if (typeof p.tgt === 'string' && p.tgt) {
        const nums = p.tgt.split(',').map(Number);
        if (nums.length === 2 && nums.every(Number.isFinite)) {
          target.x = clampT(nums[0]);
          target.y = clampT(nums[1]);
          changed = true;
        }
      }
      if (typeof p.seed === 'number' && Number.isFinite(p.seed) && p.seed >= 1) {
        seed = Math.floor(p.seed);
        changed = true;
      }
      if (changed) {
        simTime = 0;
        solvePlan();
      }
    },
  });
  if (window.DubinsShare && window.DubinsShare.sync) window.DubinsShare.sync();

  (window.__dubinsA11yMarkers = window.__dubinsA11yMarkers || []).push({
    canvas,
    getMarkers: () => [
      {
        id: 'target', label: 'Target position', step: 0.5, fineStep: 0.1,
        screen: () => toScreen(target),
        pos: () => target,
        canRotate: false,
        move: (dx, dy) => {
          const nx = clampT(target.x + dx), ny = clampT(target.y + dy);
          const ddx = nx - target.x, ddy = ny - target.y;
          target.x = nx;
          target.y = ny;
          if (plan && plan.scenario === 'persistent') {
            translatePlan(ddx, ddy);
            updateReadout();
            render();
          } else {
            solvePlan();
          }
        },
      },
    ],
  });
  if (window.DubinsA11y && window.DubinsA11y.flush) window.DubinsA11y.flush();
})();
