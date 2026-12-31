// Interactive visualizer for Peters, Surana, Taylor, Turpin, and Bullo (ASME JDSMC 2019),
// "Unmanned Aerial Vehicle Surveillance Under Visibility and Dwell-Time Constraints"
// (doi:10.1115/1.4042669): Algorithms 1-5, epsilon-constraint Pareto front, and Sec. 5.2 greedy baseline.

(function () {
  'use strict';

  var VDT = window.VisibilityDwellTours;
  if (!VDT) return;

  var $ = function (id) { return document.getElementById(id); };
  var canvas = $('canvas');
  var ctx = canvas.getContext('2d');
  var profCanvas = $('profile-canvas');
  var pCtx = profCanvas.getContext('2d');

  var TWO_PI = 2 * Math.PI;
  var WORLD_LIMIT = 11500;

  var COLORS = {
    bg: '#faf8f2',
    panel: '#f5f2ea',
    border: '#c9c3b5',
    grid: '#e6e1d6',
    gridAxis: '#cdc6b7',
    ink: '#1c1c1c',
    inkDim: '#474747',
    inkFaint: '#6b6b6b',
    initial: '#9c2c12',
    transit: '#245c8f',
    dwellFull: '#c9640c',
    dwellPivot: '#167a48',
    greedy: 'rgba(124, 68, 168, 0.62)',
    visFull: 'rgba(201, 100, 12, 0.11)',
    visAngle: 'rgba(22, 122, 72, 0.13)',
    visAny: 'rgba(36, 92, 143, 0.11)',
    visStrokeFull: 'rgba(201, 100, 12, 0.62)',
    visStrokeAngle: 'rgba(22, 122, 72, 0.68)',
    visStrokeAny: 'rgba(36, 92, 143, 0.62)',
    innerFill: 'rgba(155, 68, 52, 0.07)',
    innerStroke: 'rgba(155, 68, 52, 0.52)',
    targetFill: '#1f2933',
    targetText: '#faf8f2'
  };

  var p0 = VDT.PRESETS['peters-table1'];
  var state = {
    preset: 'peters-table1',
    targets: VDT.cloneTargets(p0.targets),
    v0: { x: p0.v0.x, y: p0.v0.y, th: p0.v0.th },
    r: p0.r,
    altitude: p0.altitude,
    speed: p0.speed,
    eps: p0.eps,
    deltaTDeg: 22.5,
    extraLoops: 0,
    compareGreedy: false,
    currentT: 0,
    playing: false
  };

  var res = null;
  var view = { minX: -12000, maxX: 12000, minY: -12000, maxY: 12000, scale: 1, ox: 0, oy: 0 };
  var dragItem = null;
  var hoverItem = null;
  var rafId = 0;
  var lastFrame = 0;

  function mainSize() {
    return canvas.clientWidth || 520;
  }

  function effectiveTargets() {
    return state.targets.map(function (t) {
      return {
        x: t.x,
        y: t.y,
        beh: t.beh,
        tau: Math.max(0, t.tau + state.extraLoops),
        phiT: t.phiT,
        deltaT: state.deltaTDeg * Math.PI / 180,
        phiA: t.phiA,
        deltaA: t.deltaA
      };
    });
  }

  function computeView() {
    var w = mainSize();
    var rMaxEst = state.altitude / Math.tan(Math.max(0.12, Math.PI / 4 - state.deltaTDeg * Math.PI / 180));
    var pad = Math.max(1600, rMaxEst + 800);
    var minX = state.v0.x - 1600, maxX = state.v0.x + 1600;
    var minY = state.v0.y - 1600, maxY = state.v0.y + 1600;
    for (var i = 0; i < state.targets.length; i++) {
      var p = state.targets[i];
      if (p.x - pad < minX) minX = p.x - pad;
      if (p.x + pad > maxX) maxX = p.x + pad;
      if (p.y - pad < minY) minY = p.y - pad;
      if (p.y + pad > maxY) maxY = p.y + pad;
    }
    var span = Math.max(14000, maxX - minX, maxY - minY);
    var cx = 0.5 * (minX + maxX);
    var cy = 0.5 * (minY + maxY);
    var half = 0.5 * span;
    view.minX = cx - half;
    view.maxX = cx + half;
    view.minY = cy - half;
    view.maxY = cy + half;
    view.scale = w / span;
    view.ox = -view.minX * view.scale;
    view.oy = view.maxY * view.scale;
  }

  function toScreen(pt) {
    return { x: view.ox + pt.x * view.scale, y: view.oy - pt.y * view.scale };
  }

  function toWorld(sx, sy) {
    return { x: (sx - view.ox) / view.scale, y: (view.oy - sy) / view.scale };
  }

  function resize() {
    var dpr = Math.min(window.devicePixelRatio || 1, 2);
    var w = mainSize();
    if (w > 0) {
      canvas.width = Math.round(w * dpr);
      canvas.height = Math.round(w * dpr);
      ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    }
    var pw = profCanvas.clientWidth || w;
    var ph = profCanvas.clientHeight || 192;
    if (pw > 0 && ph > 0) {
      profCanvas.width = Math.round(pw * dpr);
      profCanvas.height = Math.round(ph * dpr);
      pCtx.setTransform(dpr, 0, 0, dpr, 0, 0);
    }
    render();
  }

  function drawArrowHead(c, x, y, ang, size, color) {
    c.save();
    c.translate(x, y);
    c.rotate(-ang);
    c.fillStyle = color;
    c.beginPath();
    c.moveTo(size, 0);
    c.lineTo(-size * 0.72, -size * 0.56);
    c.lineTo(-size * 0.40, 0);
    c.lineTo(-size * 0.72, size * 0.56);
    c.closePath();
    c.fill();
    c.restore();
  }

  function drawAircraft(c, sx, sy, theta, color) {
    c.save();
    c.translate(sx, sy);
    c.rotate(-theta);
    c.fillStyle = 'rgba(250, 248, 242, 0.88)';
    c.beginPath();
    c.arc(0, 0, 11.5, 0, TWO_PI);
    c.fill();
    c.fillStyle = color;
    c.strokeStyle = '#faf8f2';
    c.lineWidth = 1.1;
    c.beginPath();
    c.moveTo(10, 0);
    c.lineTo(2.2, -2.4);
    c.lineTo(-1.4, -9.5);
    c.lineTo(-3.8, -9.5);
    c.lineTo(-2.2, -2.2);
    c.lineTo(-7.5, -1.5);
    c.lineTo(-9.5, -4.5);
    c.lineTo(-11, -4.5);
    c.lineTo(-9.5, 0);
    c.lineTo(-11, 4.5);
    c.lineTo(-9.5, 4.5);
    c.lineTo(-7.5, 1.5);
    c.lineTo(-2.2, 2.2);
    c.lineTo(-3.8, 9.5);
    c.lineTo(-1.4, 9.5);
    c.lineTo(2.2, 2.4);
    c.closePath();
    c.fill();
    c.stroke();
    c.restore();
  }

  function drawPolyline(c, samples, s0, s1, stroke, lw, dash) {
    if (s1 <= s0) return;
    c.save();
    c.strokeStyle = stroke;
    c.lineWidth = lw;
    c.lineCap = 'round';
    c.lineJoin = 'round';
    if (dash) c.setLineDash(dash);
    c.beginPath();
    var p = toScreen(samples[s0]);
    c.moveTo(p.x, p.y);
    for (var i = s0 + 1; i <= s1; i++) {
      p = toScreen(samples[i]);
      c.lineTo(p.x, p.y);
    }
    c.stroke();
    c.restore();
  }

  function drawVisibilityRegion(vis, isActive) {
    var sp = toScreen({ x: vis.cx, y: vis.cy });
    var rMinPx = vis.rMin * view.scale;
    var rMaxPx = vis.rMax * view.scale;
    var fillCol = vis.beh === 'FULL' ? COLORS.visFull : (vis.beh === 'ANGLE' ? COLORS.visAngle : COLORS.visAny);
    var strokeCol = vis.beh === 'FULL' ? COLORS.visStrokeFull : (vis.beh === 'ANGLE' ? COLORS.visStrokeAngle : COLORS.visStrokeAny);

    ctx.save();
    // Inner exclusion circle rMin
    ctx.fillStyle = COLORS.innerFill;
    ctx.beginPath();
    ctx.arc(sp.x, sp.y, rMinPx, 0, TWO_PI);
    ctx.fill();
    ctx.strokeStyle = COLORS.innerStroke;
    ctx.lineWidth = 1.0;
    ctx.setLineDash([4, 3]);
    ctx.beginPath();
    ctx.arc(sp.x, sp.y, rMinPx, 0, TWO_PI);
    ctx.stroke();
    ctx.setLineDash([]);

    if (vis.isSector) {
      // Canvas y is flipped, so world angle a maps to canvas angle -a (anticlockwise=true)
      var cA1 = -vis.aMin;
      var cA2 = -vis.aMax;
      ctx.fillStyle = fillCol;
      ctx.strokeStyle = strokeCol;
      ctx.lineWidth = isActive ? 2.1 : 1.4;
      ctx.beginPath();
      ctx.arc(sp.x, sp.y, rMaxPx, cA1, cA2, true);
      ctx.arc(sp.x, sp.y, rMinPx, cA2, cA1, false);
      ctx.closePath();
      ctx.fill();
      ctx.stroke();
    } else {
      ctx.fillStyle = fillCol;
      ctx.beginPath();
      ctx.arc(sp.x, sp.y, rMaxPx, 0, TWO_PI, false);
      ctx.arc(sp.x, sp.y, rMinPx, 0, TWO_PI, true);
      ctx.fill('evenodd');
      ctx.strokeStyle = strokeCol;
      ctx.lineWidth = isActive ? 2.1 : 1.35;
      ctx.beginPath();
      ctx.arc(sp.x, sp.y, rMaxPx, 0, TWO_PI);
      ctx.stroke();
    }
    ctx.restore();
  }

  function drawMainCanvas() {
    var w = mainSize();
    ctx.clearRect(0, 0, w, w);
    ctx.fillStyle = COLORS.bg;
    ctx.fillRect(0, 0, w, w);

    // 2500 m coordinate grid
    var step = 2500;
    var gx0 = Math.ceil(view.minX / step) * step;
    var gy0 = Math.ceil(view.minY / step) * step;
    var x, y, sc;
    ctx.lineWidth = 1;
    for (x = gx0; x <= view.maxX; x += step) {
      sc = toScreen({ x: x, y: 0 });
      ctx.strokeStyle = Math.abs(x) < 1e-6 ? COLORS.gridAxis : COLORS.grid;
      ctx.beginPath();
      ctx.moveTo(sc.x, 0);
      ctx.lineTo(sc.x, w);
      ctx.stroke();
    }
    for (y = gy0; y <= view.maxY; y += step) {
      sc = toScreen({ x: 0, y: y });
      ctx.strokeStyle = Math.abs(y) < 1e-6 ? COLORS.gridAxis : COLORS.grid;
      ctx.beginPath();
      ctx.moveTo(0, sc.y);
      ctx.lineTo(w, sc.y);
      ctx.stroke();
    }

    var curPose = (res && res.feasible && res.trajectory) ? VDT.sampleAtTime(res.trajectory, state.currentT) : null;
    var activeId = curPose ? curPose.targetId : 0;

    // 1. Visibility regions (Algorithm 1)
    if (res && res.regions) {
      for (var i = 0; i < res.regions.length; i++) {
        drawVisibilityRegion(res.regions[i], activeId === i + 1);
      }
    }

    // 2. Optional Sec. 5.2 Greedy baseline overlay
    if (state.compareGreedy && res && res.greedyTrajectory && res.greedyTrajectory.samples.length > 1) {
      drawPolyline(ctx, res.greedyTrajectory.samples, 0, res.greedyTrajectory.samples.length - 1, COLORS.greedy, 1.8, [5, 4]);
    }

    // 3. Primary Algorithm 5 route (initial maneuver, closed transit legs, dwell orbits)
    if (res && res.feasible && res.trajectory) {
      var traj = res.trajectory;
      var segs = traj.segments;
      var smps = traj.samples;
      for (var s = 0; s < segs.length; s++) {
        var seg = segs[s];
        if (seg.phase === 'initial') {
          drawPolyline(ctx, smps, seg.sampleStart, seg.sampleEnd, COLORS.initial, 2.5, [6, 4]);
          if (seg.sampleEnd > seg.sampleStart + 2) {
            var mi = (seg.sampleStart + seg.sampleEnd) >> 1;
            var mp = toScreen(smps[mi]);
            drawArrowHead(ctx, mp.x, mp.y, smps[mi].theta, 6.2, COLORS.initial);
          }
        } else if (seg.phase === 'transit') {
          drawPolyline(ctx, smps, seg.sampleStart, seg.sampleEnd, COLORS.transit, 2.4, null);
          if (seg.sampleEnd > seg.sampleStart + 2) {
            var mt = (seg.sampleStart + seg.sampleEnd) >> 1;
            var mpt = toScreen(smps[mt]);
            drawArrowHead(ctx, mpt.x, mpt.y, smps[mt].theta, 5.8, COLORS.transit);
          }
        }
      }
      for (var d = 0; d < segs.length; d++) {
        var dseg = segs[d];
        if (dseg.phase !== 'dwell') continue;
        var col = dseg.beh === 'FULL' ? COLORS.dwellFull : COLORS.dwellPivot;
        if (dseg.tau > 0) {
          drawPolyline(ctx, smps, dseg.sampleStart, dseg.sampleEnd, col, 3.0, null);
          // Mark pivot center for ANY / ANGLE off-center orbit
          if (dseg.beh !== 'FULL' && dseg.node && dseg.node.loopCenter) {
            var pc = toScreen(dseg.node.loopCenter);
            ctx.fillStyle = col;
            ctx.beginPath();
            ctx.arc(pc.x, pc.y, 2.8, 0, TWO_PI);
            ctx.fill();
          }
        }
        var pEntry = toScreen(dseg.node);
        ctx.fillStyle = '#faf8f2';
        ctx.strokeStyle = col;
        ctx.lineWidth = 2.0;
        ctx.beginPath();
        ctx.arc(pEntry.x, pEntry.y, 3.8, 0, TWO_PI);
        ctx.fill();
        ctx.stroke();
      }
    }

    // 4. Live camera LOS beam during active dwell
    if (curPose && activeId > 0) {
      var tc = state.targets[activeId - 1];
      if (tc) {
        var uSc = toScreen(curPose), tSc = toScreen(tc);
        var bCol = tc.beh === 'FULL' ? COLORS.dwellFull : COLORS.dwellPivot;
        ctx.save();
        ctx.strokeStyle = bCol;
        ctx.lineWidth = 1.6;
        ctx.setLineDash([4, 3]);
        ctx.beginPath();
        ctx.moveTo(uSc.x, uSc.y);
        ctx.lineTo(tSc.x, tSc.y);
        ctx.stroke();
        ctx.setLineDash([]);
        ctx.restore();
      }
    }

    // 5. Draggable initial pose v0 marker
    var s0 = toScreen(state.v0);
    var v0Hot = (hoverItem && hoverItem.kind === 'v0') || (dragItem && dragItem.kind === 'v0');
    ctx.save();
    ctx.fillStyle = v0Hot ? '#b33d1e' : COLORS.initial;
    ctx.strokeStyle = '#faf8f2';
    ctx.lineWidth = 1.8;
    ctx.beginPath();
    ctx.arc(s0.x, s0.y, v0Hot ? 8.5 : 7, 0, TWO_PI);
    ctx.fill();
    ctx.stroke();
    drawArrowHead(ctx, s0.x + 13 * Math.cos(state.v0.th), s0.y - 13 * Math.sin(state.v0.th), state.v0.th, 5.5, COLORS.initial);
    ctx.fillStyle = COLORS.initial;
    ctx.font = '600 10.5px ui-monospace, Menlo, monospace';
    ctx.fillText('v0', s0.x - 16, s0.y - 10);
    ctx.restore();

    // 6. Draggable target markers with behavior + loop tags
    var effT = effectiveTargets();
    for (var ti = 0; ti < effT.length; ti++) {
      var tg = effT[ti];
      var sp = toScreen(tg);
      var isHov = (hoverItem && hoverItem.kind === 'target' && hoverItem.idx === ti) ||
        (dragItem && dragItem.kind === 'target' && dragItem.idx === ti);
      ctx.save();
      ctx.fillStyle = isHov ? '#b33d1e' : COLORS.targetFill;
      ctx.strokeStyle = '#faf8f2';
      ctx.lineWidth = 2.0;
      ctx.beginPath();
      ctx.arc(sp.x, sp.y, isHov ? 11 : 9.5, 0, TWO_PI);
      ctx.fill();
      ctx.stroke();
      ctx.fillStyle = COLORS.targetText;
      ctx.font = '600 10.5px system-ui, sans-serif';
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillText(String(ti + 1), sp.x, sp.y + 0.5);

      ctx.fillStyle = COLORS.inkDim;
      ctx.font = '600 9.5px ui-monospace, Menlo, monospace';
      ctx.textAlign = 'center';
      ctx.textBaseline = 'top';
      ctx.fillText(tg.beh + ' (' + tg.tau + ')', sp.x, sp.y + 12);
      ctx.restore();
    }

    // 7. Live animated UAV icon
    if (curPose) {
      var uPt = toScreen(curPose);
      var acCol = curPose.phase === 'initial' ? COLORS.initial
        : (curPose.phase === 'dwell' ? COLORS.dwellFull : COLORS.transit);
      drawAircraft(ctx, uPt.x, uPt.y, curPose.theta, acCol);
    }

    // 8. Infeasibility overlay
    if (res && !res.feasible) {
      ctx.save();
      ctx.fillStyle = 'rgba(250, 248, 242, 0.94)';
      ctx.strokeStyle = '#9c2c12';
      ctx.lineWidth = 1.5;
      var bw = Math.min(w - 28, 390);
      var bx = 0.5 * (w - bw), by = 0.5 * w - 38;
      ctx.fillRect(bx, by, bw, 76);
      ctx.strokeRect(bx, by, bw, 76);
      ctx.fillStyle = '#9c2c12';
      ctx.font = '600 12.5px system-ui, sans-serif';
      ctx.textAlign = 'center';
      ctx.fillText('Problem 2 infeasible for current parameters', 0.5 * w, by + 26);
      ctx.fillStyle = COLORS.inkDim;
      ctx.font = '11px system-ui, sans-serif';
      ctx.fillText('Increase epsilon bound, reduce r, or widen tilt tolerance.', 0.5 * w, by + 50);
      ctx.restore();
    }

    // 9. Compact top-left legend
    drawLegend(w);
  }

  function drawLegend(w) {
    var items = [
      { label: 'Initial (v0 -> v1)', color: COLORS.initial, dash: [5, 3], lw: 2.3 },
      { label: 'Closed transit', color: COLORS.transit, dash: null, lw: 2.4 },
      { label: 'FULL orbit', color: COLORS.dwellFull, dash: null, lw: 3.0 },
      { label: 'ANY/ANGLE pivot', color: COLORS.dwellPivot, dash: null, lw: 3.0 }
    ];
    if (state.compareGreedy) items.push({ label: 'Sec. 5.2 Greedy', color: COLORS.greedy, dash: [4, 3], lw: 1.8 });
    var compact = w < 380;
    ctx.save();
    ctx.font = '500 ' + (compact ? 9.5 : 10.5) + 'px system-ui, sans-serif';
    var padX = 7, padY = 5, rowH = compact ? 14 : 16, maxTw = 0;
    for (var i = 0; i < items.length; i++) {
      var tw = ctx.measureText(items[i].label).width;
      if (tw > maxTw) maxTw = tw;
    }
    var boxW = padX * 2 + 20 + maxTw, boxH = padY * 2 + items.length * rowH;
    ctx.fillStyle = 'rgba(250, 248, 242, 0.90)';
    ctx.strokeStyle = COLORS.border;
    ctx.lineWidth = 1;
    ctx.fillRect(8, 8, boxW, boxH);
    ctx.strokeRect(8, 8, boxW, boxH);
    for (var k = 0; k < items.length; k++) {
      var it = items[k], ry = 8 + padY + k * rowH + 0.5 * rowH;
      ctx.strokeStyle = it.color;
      ctx.lineWidth = it.lw;
      ctx.setLineDash(it.dash || []);
      ctx.beginPath();
      ctx.moveTo(8 + padX, ry);
      ctx.lineTo(8 + padX + 14, ry);
      ctx.stroke();
      ctx.setLineDash([]);
      ctx.fillStyle = COLORS.ink;
      ctx.textAlign = 'left';
      ctx.textBaseline = 'middle';
      ctx.fillText(it.label, 8 + padX + 19, ry + 0.5);
    }
    ctx.restore();
  }

  // Companion canvas: Peters et al. (2019) Fig. 5 epsilon-constraint Pareto front
  // (Closed Trajectory Time vs Initial Maneuver Bound epsilon)
  function drawParetoCanvas() {
    var pw = profCanvas.clientWidth || mainSize();
    var ph = profCanvas.clientHeight || 192;
    pCtx.clearRect(0, 0, pw, ph);
    pCtx.fillStyle = COLORS.bg;
    pCtx.fillRect(0, 0, pw, ph);

    var pts = (res && res.pareto) ? res.pareto : [];
    var padL = 52, padR = 16, padT = 24, padB = 30;
    var gw = Math.max(80, pw - padL - padR);
    var gh = Math.max(60, ph - padT - padB);

    pCtx.fillStyle = COLORS.ink;
    pCtx.font = '600 11px system-ui, sans-serif';
    pCtx.textAlign = 'left';
    pCtx.textBaseline = 'top';
    pCtx.fillText('Pareto front: closed tour time vs. initial bound epsilon (Fig. 5)', padL, 6);

    if (!pts.length) {
      pCtx.fillStyle = COLORS.inkFaint;
      pCtx.font = '12px system-ui, sans-serif';
      pCtx.textAlign = 'center';
      pCtx.textBaseline = 'middle';
      pCtx.fillText('No feasible Pareto curve for current geometry.', 0.5 * pw, 0.5 * ph);
      return;
    }

    var eMin = pts[0].eps, eMax = pts[pts.length - 1].eps;
    if (eMax <= eMin + 1) eMax = eMin + 10;
    var cMin = Infinity, cMax = -Infinity;
    for (var i = 0; i < pts.length; i++) {
      if (pts[i].closedTime < cMin) cMin = pts[i].closedTime;
      if (pts[i].closedTime > cMax) cMax = pts[i].closedTime;
    }
    if (res && res.greedy && res.greedy.closedTime > cMax) {
      cMax = Math.min(res.greedy.closedTime * 1.05, cMax * 2.2);
    }
    var yLo = Math.max(0, cMin - 0.12 * Math.max(100, cMax - cMin));
    var yHi = cMax + 0.12 * Math.max(100, cMax - cMin);

    var xOf = function (e) { return padL + gw * ((e - eMin) / (eMax - eMin)); };
    var yOf = function (c) { return padT + gh * (1 - (c - yLo) / Math.max(1, yHi - yLo)); };

    pCtx.fillStyle = COLORS.panel;
    pCtx.fillRect(padL, padT, gw, gh);
    pCtx.strokeStyle = COLORS.border;
    pCtx.lineWidth = 1;
    pCtx.strokeRect(padL, padT, gw, gh);

    // Pareto curve
    pCtx.strokeStyle = COLORS.transit;
    pCtx.lineWidth = 2.2;
    pCtx.beginPath();
    for (i = 0; i < pts.length; i++) {
      var px = xOf(pts[i].eps), py = yOf(pts[i].closedTime);
      if (i === 0) pCtx.moveTo(px, py);
      else pCtx.lineTo(px, py);
    }
    pCtx.stroke();

    for (i = 0; i < pts.length; i++) {
      pCtx.fillStyle = '#faf8f2';
      pCtx.strokeStyle = COLORS.transit;
      pCtx.lineWidth = 1.4;
      pCtx.beginPath();
      pCtx.arc(xOf(pts[i].eps), yOf(pts[i].closedTime), 2.8, 0, TWO_PI);
      pCtx.fill();
      pCtx.stroke();
    }

    // Greedy reference horizontal line if enabled
    if (state.compareGreedy && res && res.greedy) {
      var gy = yOf(Math.min(yHi, res.greedy.closedTime));
      pCtx.save();
      pCtx.strokeStyle = COLORS.greedy;
      pCtx.lineWidth = 1.6;
      pCtx.setLineDash([5, 4]);
      pCtx.beginPath();
      pCtx.moveTo(padL, gy);
      pCtx.lineTo(padL + gw, gy);
      pCtx.stroke();
      pCtx.setLineDash([]);
      pCtx.fillStyle = COLORS.greedy;
      pCtx.font = '600 9.5px ui-monospace, Menlo, monospace';
      pCtx.textAlign = 'right';
      pCtx.fillText('Greedy: ' + res.greedy.closedTime.toFixed(0) + ' s', padL + gw - 4, Math.max(padT + 11, gy - 4));
      pCtx.restore();
    }

    // Current epsilon vertical indicator + active solution point
    var curX = xOf(Math.max(eMin, Math.min(eMax, state.eps)));
    pCtx.save();
    pCtx.strokeStyle = COLORS.initial;
    pCtx.lineWidth = 1.4;
    pCtx.setLineDash([4, 3]);
    pCtx.beginPath();
    pCtx.moveTo(curX, padT);
    pCtx.lineTo(curX, padT + gh);
    pCtx.stroke();
    pCtx.setLineDash([]);
    if (res && res.feasible && res.trajectory) {
      var curY = yOf(res.trajectory.closedTime);
      pCtx.fillStyle = COLORS.initial;
      pCtx.beginPath();
      pCtx.arc(curX, curY, 4.6, 0, TWO_PI);
      pCtx.fill();
    }
    pCtx.restore();

    // Axes labels
    pCtx.fillStyle = COLORS.inkFaint;
    pCtx.font = '10px ui-monospace, Menlo, monospace';
    pCtx.textAlign = 'right';
    pCtx.textBaseline = 'middle';
    pCtx.fillText(yHi.toFixed(0) + 's', padL - 5, padT + 4);
    pCtx.fillText((0.5 * (yLo + yHi)).toFixed(0) + 's', padL - 5, padT + 0.5 * gh);
    pCtx.fillText(yLo.toFixed(0) + 's', padL - 5, padT + gh);

    pCtx.textAlign = 'left';
    pCtx.textBaseline = 'top';
    pCtx.fillText(eMin.toFixed(0) + 's', padL, padT + gh + 5);
    pCtx.textAlign = 'center';
    pCtx.fillText('initial bound epsilon (s)', padL + 0.5 * gw, padT + gh + 14);
    pCtx.textAlign = 'right';
    pCtx.fillText(eMax.toFixed(0) + 's', padL + gw, padT + gh + 5);
  }

  function syncLabels() {
    $('turn-radius-val').textContent = state.r.toFixed(0) + ' m';
    $('eps-val').textContent = state.eps.toFixed(0) + ' s';
    $('delta-t-val').textContent = state.deltaTDeg.toFixed(1) + ' deg';
    $('extra-loops-val').textContent = (state.extraLoops >= 0 ? '+' : '') + String(state.extraLoops);
    $('time-val').textContent = state.currentT.toFixed(1) + ' s';
  }

  function updateReadout() {
    syncLabels();
    if (!res || !res.feasible || !res.trajectory) {
      $('closed-out').textContent = 'infeasible';
      $('init-out').textContent = res ? res.reason : '--';
      $('breakdown-out').textContent = '--';
      $('annulus-out').textContent = (res && res.regions && res.regions.length)
        ? (res.regions[0].rMin.toFixed(0) + ' to ' + res.regions[0].rMax.toFixed(0) + ' m')
        : '--';
      $('baseline-out').textContent = '--';
      $('check-out').textContent = 'infeasible';
      $('order-out').textContent = '--';
      $('veh-out').textContent = '--';
      $('solve-out').textContent = res ? (res.computeMs.toFixed(1) + ' ms') : '--';
      return;
    }

    var tr = res.trajectory;
    $('closed-out').textContent = tr.closedTime.toFixed(1) + ' s';
    $('init-out').textContent = tr.initTime.toFixed(1) + ' s <= ' + state.eps.toFixed(0) + ' s (min ' + res.minV0Time.toFixed(1) + ' s)';
    $('breakdown-out').textContent = 'dwell ' + tr.dwellTimeTotal.toFixed(1) + ' s + transit ' + tr.transitTimeTotal.toFixed(1) + ' s';
    $('annulus-out').textContent = res.regions[0].rMin.toFixed(0) + ' to ' + res.regions[0].rMax.toFixed(0) + ' m (a=' + state.altitude + ' m)';
    if (state.compareGreedy && res.greedy) {
      var diffG = res.greedy.closedTime - tr.closedTime;
      var pctG = res.greedy.closedTime > 1e-6 ? (100 * diffG / res.greedy.closedTime) : 0;
      $('baseline-out').textContent = 'Greedy ' + res.greedy.closedTime.toFixed(1) + ' s (GTSP saves ' + diffG.toFixed(1) + ' s / ' + pctG.toFixed(1) + '%)';
    } else {
      $('baseline-out').textContent = 'toggle Sec. 5.2 Greedy above';
    }
    $('check-out').textContent = (tr.allVisOk && tr.epsSatisfied)
      ? ('all VIS_j & epsilon satisfied, max |k|=' + (tr.maxAbsKappa * 1000).toFixed(2) + '/km')
      : 'constraint check warning';
    $('order-out').textContent = 'v0 -> ' + tr.order.map(function (i) { return 'T' + (i + 1); }).join(' -> ') + ' -> T' + (tr.order[0] + 1);

    var cur = VDT.sampleAtTime(tr, state.currentT);
    if (cur) {
      var pTxt = cur.targetId > 0 ? ('dwell @ T' + cur.targetId) : cur.phase;
      $('veh-out').textContent = 't = ' + cur.t.toFixed(1) + ' s, ' + pTxt;
    }
    $('solve-out').textContent = res.computeMs.toFixed(1) + ' ms';
  }

  function render() {
    computeView();
    drawMainCanvas();
    drawParetoCanvas();
    updateReadout();
  }

  function solveNow(fastDrag) {
    res = VDT.solve({
      targets: effectiveTargets(),
      v0: state.v0,
      r: state.r,
      altitude: state.altitude,
      speed: state.speed,
      eps: state.eps,
      deltaT: state.deltaTDeg * Math.PI / 180,
      includePareto: !fastDrag,
      includeGreedy: state.compareGreedy,
      fine: false
    });
    var maxT = (res && res.trajectory) ? res.trajectory.totalMissionTime : 1;
    var sl = $('time-slider');
    sl.max = Math.max(1, maxT).toFixed(1);
    if (state.currentT > maxT) state.currentT = 0;
    sl.value = state.currentT.toFixed(1);
    render();
  }

  function loadPreset(key) {
    var p = VDT.PRESETS[key];
    if (!p) return;
    stopAnim();
    state.preset = key;
    state.targets = VDT.cloneTargets(p.targets);
    state.v0 = { x: p.v0.x, y: p.v0.y, th: p.v0.th };
    state.r = p.r;
    state.altitude = p.altitude;
    state.speed = p.speed;
    state.eps = p.eps;
    state.deltaTDeg = p.deltaT * 180 / Math.PI;
    state.extraLoops = 0;
    state.currentT = 0;

    $('preset').value = key;
    $('turn-radius').value = String(state.r);
    $('eps').min = String(p.epsRange[0]);
    $('eps').max = String(p.epsRange[1]);
    $('eps').value = String(state.eps);
    $('delta-t').value = String(state.deltaTDeg);
    $('extra-loops').value = '0';
    solveNow(false);
  }

  function stepAnim(now) {
    if (!state.playing) return;
    if (!res || !res.feasible || !res.trajectory) { stopAnim(); return; }
    if (!lastFrame) lastFrame = now;
    var dt = Math.min(0.08, (now - lastFrame) / 1000);
    lastFrame = now;
    var T = Math.max(1, res.trajectory.totalMissionTime);
    state.currentT = (state.currentT + dt * (T / 14)) % T;
    $('time-slider').value = state.currentT.toFixed(1);
    render();
    rafId = requestAnimationFrame(stepAnim);
  }

  function stopAnim() {
    state.playing = false;
    if (rafId) cancelAnimationFrame(rafId);
    rafId = 0;
    $('play-btn').textContent = 'Play';
  }

  function pointerPos(el, e) {
    var rect = el.getBoundingClientRect();
    var src = (e.touches && e.touches.length) ? e.touches[0] : e;
    return { x: src.clientX - rect.left, y: src.clientY - rect.top };
  }

  function hitTest(sx, sy) {
    var s0 = toScreen(state.v0);
    if (Math.hypot(s0.x - sx, s0.y - sy) < 16) return { kind: 'v0' };
    var best = null, bestD = 18;
    for (var i = 0; i < state.targets.length; i++) {
      var sp = toScreen(state.targets[i]);
      var d = Math.hypot(sp.x - sx, sp.y - sy);
      if (d < bestD) { bestD = d; best = { kind: 'target', idx: i }; }
    }
    return best;
  }

  function onCanvasDown(e) {
    var sc = pointerPos(canvas, e);
    var h = hitTest(sc.x, sc.y);
    if (h) {
      e.preventDefault();
      dragItem = h;
      stopAnim();
      render();
    }
  }

  function onCanvasMove(e) {
    var sc = pointerPos(canvas, e);
    if (dragItem) {
      e.preventDefault();
      var w = toWorld(sc.x, sc.y);
      var wx = Math.max(-WORLD_LIMIT, Math.min(WORLD_LIMIT, Math.round(w.x / 50) * 50));
      var wy = Math.max(-WORLD_LIMIT, Math.min(WORLD_LIMIT, Math.round(w.y / 50) * 50));
      if (dragItem.kind === 'v0') {
        state.v0.x = wx;
        state.v0.y = wy;
      } else {
        state.targets[dragItem.idx].x = wx;
        state.targets[dragItem.idx].y = wy;
      }
      solveNow(true);
    } else {
      var h = hitTest(sc.x, sc.y);
      var changed = (h && !hoverItem) || (!h && hoverItem) ||
        (h && hoverItem && (h.kind !== hoverItem.kind || h.idx !== hoverItem.idx));
      if (changed) {
        hoverItem = h;
        canvas.style.cursor = h ? 'grab' : 'default';
        render();
      }
    }
  }

  function onCanvasUp() {
    if (dragItem) {
      dragItem = null;
      solveNow(false);
    }
  }

  canvas.addEventListener('mousedown', onCanvasDown);
  canvas.addEventListener('touchstart', onCanvasDown, { passive: false });
  canvas.addEventListener('mousemove', onCanvasMove);
  window.addEventListener('mousemove', function (e) { if (dragItem) onCanvasMove(e); });
  window.addEventListener('touchmove', function (e) { if (dragItem) onCanvasMove(e); }, { passive: false });
  window.addEventListener('mouseup', onCanvasUp);
  window.addEventListener('touchend', onCanvasUp);

  $('preset').addEventListener('change', function () { loadPreset($('preset').value); });
  $('turn-radius').addEventListener('input', function () { state.r = parseFloat($('turn-radius').value); syncLabels(); });
  $('turn-radius').addEventListener('change', function () { state.r = parseFloat($('turn-radius').value); solveNow(false); });
  $('eps').addEventListener('input', function () { state.eps = parseFloat($('eps').value); syncLabels(); });
  $('eps').addEventListener('change', function () { state.eps = parseFloat($('eps').value); solveNow(false); });
  $('delta-t').addEventListener('input', function () { state.deltaTDeg = parseFloat($('delta-t').value); syncLabels(); });
  $('delta-t').addEventListener('change', function () { state.deltaTDeg = parseFloat($('delta-t').value); solveNow(false); });
  $('extra-loops').addEventListener('input', function () { state.extraLoops = parseInt($('extra-loops').value, 10); syncLabels(); });
  $('extra-loops').addEventListener('change', function () { state.extraLoops = parseInt($('extra-loops').value, 10); solveNow(false); });
  $('compare-greedy').addEventListener('change', function () { state.compareGreedy = $('compare-greedy').checked; solveNow(false); });
  $('time-slider').addEventListener('input', function () { stopAnim(); state.currentT = parseFloat($('time-slider').value); render(); });
  $('play-btn').addEventListener('click', function () {
    if (state.playing) stopAnim();
    else { state.playing = true; lastFrame = 0; $('play-btn').textContent = 'Pause'; rafId = requestAnimationFrame(stepAnim); }
  });
  $('reset-btn').addEventListener('click', function () {
    state.compareGreedy = false;
    $('compare-greedy').checked = false;
    loadPreset(state.preset);
  });

  function buildCustomCsv() {
    if (!res || !res.feasible || !res.trajectory || !res.trajectory.samples.length) return null;
    var tr = res.trajectory;
    var lines = [];
    lines.push('# source: dubinspaths.com/visibility-dwell-tours.html');
    lines.push('# title: UAV surveillance under visibility and dwell-time constraints (Peters et al., 2019)');
    lines.push('# frame: planar ground-plane coordinates (x, y) in meters at altitude a and speed s; t is mission time in seconds; theta is heading in radians CCW from +x; kappa is signed curvature in 1/m (|kappa| <= 1/r); phase is initial, transit, or dwell; target_id is 1-indexed active target during dwell or 0 in transit');
    lines.push('# reference: J. R. Peters, A. Surana, G. S. Taylor, T. S. Turpin, and F. Bullo, ASME J. Dyn. Syst., Meas., Control, vol. 141, no. 6, 064501, 2019. doi:10.1115/1.4042669');
    lines.push('# parameters: preset=' + state.preset + ', r_m=' + state.r + ', altitude_m=' + state.altitude + ', speed_mps=' + state.speed + ', eps_s=' + state.eps + ', init_time_s=' + tr.initTime.toFixed(3) + ', closed_time_s=' + tr.closedTime.toFixed(3));
    lines.push('t,x,y,theta,kappa,phase,target_id');
    for (var i = 0; i < tr.samples.length; i++) {
      var s = tr.samples[i];
      lines.push([s.t.toFixed(3), s.x.toFixed(2), s.y.toFixed(2), s.theta.toFixed(6), s.kappa.toFixed(7), s.phase, String(s.targetId)].join(','));
    }
    return { csv: lines.join('\n') + '\n', filename: 'visibility-dwell-tours.csv', rows: tr.samples.length };
  }

  var csvBtn = $('export-csv-btn');
  if (csvBtn) {
    var csvTimer = 0;
    csvBtn.addEventListener('click', function () {
      var data = buildCustomCsv();
      if (!data) return;
      var blob = new Blob([data.csv], { type: 'text/csv;charset=utf-8' });
      var url = URL.createObjectURL(blob);
      var a = document.createElement('a');
      a.href = url; a.download = data.filename; a.style.display = 'none';
      document.body.appendChild(a); a.click(); document.body.removeChild(a);
      setTimeout(function () { URL.revokeObjectURL(url); }, 4000);
      if (csvTimer) clearTimeout(csvTimer);
      csvBtn.textContent = 'CSV downloaded';
      csvTimer = setTimeout(function () { csvBtn.textContent = 'Download CSV'; }, 2000);
    });
  }

  window.addEventListener('resize', resize);
  if (typeof ResizeObserver !== 'undefined') new ResizeObserver(resize).observe(canvas);

  window.VisibilityDwellToursApp = {
    getState: function () { return state; },
    getResult: function () { return res; },
    buildCsv: buildCustomCsv,
    loadPreset: loadPreset,
    solveNow: solveNow
  };

  resize();
  solveNow(false);
})();
