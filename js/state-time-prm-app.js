// Interactive visualizer for randomized kinodynamic motion planning in state x time
// space (Hsu, Kindel, Latombe, and Rock, IJRR 2002).

(function () {
  'use strict';

  var P = window.StateTimePRM;
  if (!P) return;

  var $ = function (id) { return document.getElementById(id); };
  var canvas = $('canvas');
  var ctx = canvas.getContext('2d');
  var profCanvas = $('profile-canvas');
  var pctx = profCanvas.getContext('2d');

  var TAU = 2 * Math.PI;
  var HALF_W = P.HALF_W;
  var HANDLE_LEN = 1.05;

  var state = {
    preset: 'crossing',
    start: { x: P.PRESETS.crossing.start.x, y: P.PRESETS.crossing.start.y, th: P.PRESETS.crossing.start.th },
    goal: { x: P.PRESETS.crossing.goal.x, y: P.PRESETS.crossing.goal.y, th: P.PRESETS.crossing.goal.th },
    r: 1.2,
    obsSpeed: 1.0,
    seed: 1,
    showTree: true,
    currentT: 0,
    playing: false
  };

  var sol = null;
  var drag = null;
  var rafId = 0;
  var lastFrame = 0;

  function themeColors() {
    var cs = getComputedStyle(document.documentElement);
    var get = function (name, fallback) {
      var v = cs.getPropertyValue(name);
      return (v && v.trim()) || fallback;
    };
    return {
      bg: get('--bg', '#f5f2ea'),
      panel: get('--panel', '#faf8f2'),
      border: get('--panel-border', '#c9c3b5'),
      ink: get('--ink', '#1c1c1c'),
      inkDim: get('--ink-dim', '#444444'),
      inkFaint: get('--ink-faint', '#6b6b6b'),
      accent: get('--accent', '#a4450f'),
      accent2: get('--accent2', '#0b5394'),
      ok: get('--ok', '#2e6b30')
    };
  }

  function mainSize() {
    return canvas.clientWidth || 520;
  }

  function toScreen(pt) {
    var w = mainSize();
    return {
      x: ((pt.x + HALF_W) / (2 * HALF_W)) * w,
      y: ((HALF_W - pt.y) / (2 * HALF_W)) * w
    };
  }

  function toWorld(sx, sy) {
    var w = mainSize();
    return {
      x: (sx / w) * (2 * HALF_W) - HALF_W,
      y: HALF_W - (sy / w) * (2 * HALF_W)
    };
  }

  function worldScale() {
    return mainSize() / (2 * HALF_W);
  }

  function clampPoseCoord(v) {
    var lim = HALF_W - P.ROBOT_RADIUS - 0.12;
    return v < -lim ? -lim : (v > lim ? lim : v);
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
    var ph = profCanvas.clientHeight || 136;
    if (pw > 0 && ph > 0) {
      profCanvas.width = Math.round(pw * dpr);
      profCanvas.height = Math.round(ph * dpr);
      pctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    }
    render();
  }

  function stopAnim() {
    state.playing = false;
    if (rafId) {
      cancelAnimationFrame(rafId);
      rafId = 0;
    }
    $('play-btn').textContent = 'Play';
  }

  function stepAnim(ts) {
    if (!state.playing) return;
    if (!lastFrame) lastFrame = ts;
    var dt = Math.min(0.05, (ts - lastFrame) / 1000);
    lastFrame = ts;
    var maxT = (sol && sol.solved && sol.sampled.arrivalTime > 0) ? sol.sampled.arrivalTime : 12.0;
    state.currentT += dt * 1.35;
    if (state.currentT >= maxT) {
      state.currentT = maxT;
      $('time-slider').value = state.currentT.toFixed(2);
      render();
      stopAnim();
      return;
    }
    $('time-slider').value = state.currentT.toFixed(2);
    render();
    rafId = requestAnimationFrame(stepAnim);
  }

  function togglePlay() {
    if (state.playing) {
      stopAnim();
      return;
    }
    var maxT = (sol && sol.solved && sol.sampled.arrivalTime > 0) ? sol.sampled.arrivalTime : 12.0;
    if (state.currentT >= maxT - 0.02) state.currentT = 0;
    state.playing = true;
    lastFrame = 0;
    $('play-btn').textContent = 'Pause';
    rafId = requestAnimationFrame(stepAnim);
  }

  function syncLabels() {
    $('radius-val').textContent = state.r.toFixed(1) + ' m';
    $('obs-speed-val').textContent = state.obsSpeed.toFixed(2) + 'x';
    $('time-val').textContent = state.currentT.toFixed(2) + ' s';
  }

  function updateReadout() {
    syncLabels();
    if (!sol) return;
    if (sol.solved) {
      var s = sol.sampled;
      $('status-out').textContent = 'arrival time: ' + s.arrivalTime.toFixed(2) + ' s';
      $('len-out').textContent = s.length.toFixed(2) + ' m';
      $('clr-out').textContent = s.minClearance.toFixed(2) + ' m';
      $('nodes-out').textContent = sol.milestones + ' / ' + sol.occupiedBins + ' bins';
      $('solve-out').textContent = sol.solveMs.toFixed(0) + ' ms (seed ' + sol.seed + ')';
    } else {
      $('status-out').textContent = 'no path found within budget';
      $('len-out').textContent = '-';
      $('clr-out').textContent = '-';
      $('nodes-out').textContent = sol.milestones + ' / ' + (sol.occupiedBins || 0) + ' bins';
      $('solve-out').textContent = sol.solveMs.toFixed(0) + ' ms (seed ' + sol.seed + ')';
    }
  }

  function solveNow() {
    stopAnim();
    var presetObj = P.PRESETS[state.preset] || P.PRESETS.crossing;
    sol = P.solve({
      preset: state.preset,
      start: state.start,
      goal: state.goal,
      obstacles: presetObj.obstacles,
      r: state.r,
      obsSpeed: state.obsSpeed,
      seed: state.seed
    });
    var maxT = (sol.solved && sol.sampled.arrivalTime > 0.1) ? sol.sampled.arrivalTime : 12.0;
    var slider = $('time-slider');
    slider.max = maxT.toFixed(2);
    if (state.currentT > maxT) state.currentT = 0;
    slider.value = state.currentT.toFixed(2);
    updateReadout();
    render();
    if (window.DubinsExport && window.DubinsExport.syncCsv) window.DubinsExport.syncCsv();
    if (window.DubinsA11y && window.DubinsA11y.sync) window.DubinsA11y.sync();
  }

  function loadPreset(key) {
    state.preset = key;
    var pr = P.PRESETS[key] || P.PRESETS.crossing;
    state.start = { x: pr.start.x, y: pr.start.y, th: pr.start.th };
    state.goal = { x: pr.goal.x, y: pr.goal.y, th: pr.goal.th };
    state.currentT = 0;
    $('preset').value = key;
    solveNow();
  }

  function drawArrow(c, x1, y1, x2, y2, color, width) {
    var dx = x2 - x1;
    var dy = y2 - y1;
    var len = Math.hypot(dx, dy);
    if (len < 3) return;
    var ux = dx / len;
    var uy = dy / len;
    var head = Math.min(8, len * 0.42);
    c.save();
    c.strokeStyle = color;
    c.fillStyle = color;
    c.lineWidth = width;
    c.beginPath();
    c.moveTo(x1, y1);
    c.lineTo(x2, y2);
    c.stroke();
    c.beginPath();
    c.moveTo(x2, y2);
    c.lineTo(x2 - head * ux + head * 0.48 * uy, y2 - head * uy - head * 0.48 * ux);
    c.lineTo(x2 - head * ux - head * 0.48 * uy, y2 - head * uy + head * 0.48 * ux);
    c.closePath();
    c.fill();
    c.restore();
  }

  function drawCar(pose, phi, colors, isGhost) {
    var sc = worldScale();
    var p = toScreen(pose);
    var rPx = P.ROBOT_RADIUS * sc;

    ctx.save();
    ctx.translate(p.x, p.y);
    ctx.rotate(-pose.th);

    if (!isGhost) {
      // Safety disk bounding circle
      ctx.beginPath();
      ctx.arc(0, 0, rPx, 0, TAU);
      ctx.strokeStyle = colors.accent;
      ctx.globalAlpha = 0.38;
      ctx.lineWidth = 1.2;
      ctx.setLineDash([4, 3]);
      ctx.stroke();
      ctx.setLineDash([]);
      ctx.globalAlpha = 1;
    }

    // Car body centered slightly ahead of rear axle, fitting inside R_robot = 0.40 m
    var rearX = -0.14 * sc;
    var frontX = 0.34 * sc;
    var halfW = 0.17 * sc;
    var bodyLen = frontX - rearX;

    ctx.fillStyle = isGhost ? colors.panel : colors.accent;
    ctx.strokeStyle = isGhost ? colors.accent : colors.ink;
    ctx.lineWidth = isGhost ? 1.8 : 1.6;
    if (isGhost) ctx.setLineDash([4, 2]);
    ctx.beginPath();
    ctx.rect(rearX, -halfW, bodyLen, 2 * halfW);
    ctx.fill();
    ctx.stroke();
    ctx.setLineDash([]);

    // Heading chevron
    ctx.fillStyle = isGhost ? colors.accent : colors.panel;
    ctx.beginPath();
    ctx.moveTo(frontX - 0.04 * sc, 0);
    ctx.lineTo(frontX - 0.18 * sc, -0.09 * sc);
    ctx.lineTo(frontX - 0.18 * sc, 0.09 * sc);
    ctx.closePath();
    ctx.fill();

    // Steered front wheels when active
    if (!isGhost) {
      var wx = 0.24 * sc;
      var wy = halfW + 0.02 * sc;
      var wheelLen = 0.11 * sc;
      ctx.strokeStyle = colors.ink;
      ctx.lineWidth = 2.2;
      for (var side = -1; side <= 1; side += 2) {
        ctx.save();
        ctx.translate(wx, side * wy);
        ctx.rotate(-phi);
        ctx.beginPath();
        ctx.moveTo(-wheelLen * 0.5, 0);
        ctx.lineTo(wheelLen * 0.5, 0);
        ctx.stroke();
        ctx.restore();
      }
    }

    ctx.restore();
  }

  function drawPoseHandle(pose, label, color, colors) {
    var p = toScreen(pose);
    var tip = toScreen({
      x: pose.x + HANDLE_LEN * Math.cos(pose.th),
      y: pose.y + HANDLE_LEN * Math.sin(pose.th)
    });
    ctx.save();
    ctx.strokeStyle = color;
    ctx.lineWidth = 1.8;
    ctx.beginPath();
    ctx.moveTo(p.x, p.y);
    ctx.lineTo(tip.x, tip.y);
    ctx.stroke();

    ctx.fillStyle = colors.panel;
    ctx.strokeStyle = color;
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.arc(p.x, p.y, 6, 0, TAU);
    ctx.fill();
    ctx.stroke();

    ctx.fillStyle = color;
    ctx.beginPath();
    ctx.arc(tip.x, tip.y, 4.5, 0, TAU);
    ctx.fill();

    ctx.font = '600 13px sans-serif';
    ctx.fillStyle = color;
    ctx.textAlign = 'center';
    ctx.fillText(label, p.x, p.y - 12);
    ctx.restore();
  }

  function drawSegmentArc(seg, color, width, dashed) {
    var n = Math.max(4, Math.ceil(seg.dt / 0.08));
    ctx.save();
    ctx.strokeStyle = color;
    ctx.lineWidth = width;
    if (dashed) ctx.setLineDash([6, 4]);
    ctx.beginPath();
    for (var k = 0; k <= n; k++) {
      var tau = (seg.dt * k) / n;
      var wp = P.propagatePose(seg.start, seg.v, seg.phi, tau, P.WHEELBASE);
      var sp = toScreen(wp);
      if (k === 0) ctx.moveTo(sp.x, sp.y);
      else ctx.lineTo(sp.x, sp.y);
    }
    ctx.stroke();
    ctx.setLineDash([]);
    ctx.restore();
  }

  function renderMain(colors) {
    var w = mainSize();
    var sc = worldScale();
    ctx.clearRect(0, 0, w, w);
    ctx.fillStyle = colors.bg;
    ctx.fillRect(0, 0, w, w);

    // Subtle 2 m workspace grid
    ctx.save();
    ctx.strokeStyle = colors.border;
    ctx.lineWidth = 0.8;
    ctx.globalAlpha = 0.45;
    for (var g = -4; g <= 4; g += 2) {
      var gx = toScreen({ x: g, y: 0 }).x;
      var gy = toScreen({ x: 0, y: g }).y;
      ctx.beginPath();
      ctx.moveTo(gx, 0);
      ctx.lineTo(gx, w);
      ctx.moveTo(0, gy);
      ctx.lineTo(w, gy);
      ctx.stroke();
    }
    ctx.restore();

    var presetObj = P.PRESETS[state.preset] || P.PRESETS.crossing;
    var obsList = presetObj.obstacles;
    var maxT = (sol && sol.solved && sol.sampled.arrivalTime > 0.1) ? sol.sampled.arrivalTime : 12.0;

    // 1. State-time tree overlay (optional)
    if (state.showTree && sol && sol.nodes && sol.nodes.length > 1) {
      ctx.save();
      ctx.strokeStyle = colors.accent2;
      ctx.globalAlpha = 0.22;
      ctx.lineWidth = 1.0;
      var stride = sol.nodes.length > 900 ? Math.ceil(sol.nodes.length / 900) : 1;
      for (var i = 1; i < sol.nodes.length; i += stride) {
        var nd = sol.nodes[i];
        var par = sol.nodes[nd.parent];
        if (!par) continue;
        var steps = Math.max(3, Math.ceil(nd.dt / 0.25));
        ctx.beginPath();
        for (var k = 0; k <= steps; k++) {
          var pt = P.propagatePose(par, nd.v, nd.phi, (nd.dt * k) / steps, P.WHEELBASE);
          var sp = toScreen(pt);
          if (k === 0) ctx.moveTo(sp.x, sp.y);
          else ctx.lineTo(sp.x, sp.y);
        }
        ctx.stroke();
      }
      ctx.fillStyle = colors.accent2;
      ctx.globalAlpha = 0.30;
      for (var j = 1; j < sol.nodes.length; j += stride * 2) {
        var mp = toScreen(sol.nodes[j]);
        ctx.beginPath();
        ctx.arc(mp.x, mp.y, 1.7, 0, TAU);
        ctx.fill();
      }
      ctx.restore();
    }

    // 2. Moving obstacle dashed trajectory paths over [0, maxT]
    for (var oi = 0; oi < obsList.length; oi++) {
      ctx.save();
      ctx.strokeStyle = colors.accent2;
      ctx.globalAlpha = 0.32;
      ctx.lineWidth = 1.4;
      ctx.setLineDash([5, 4]);
      ctx.beginPath();
      var nTrack = 48;
      for (var k = 0; k <= nTrack; k++) {
        var tk = (maxT * k) / nTrack;
        var ob = P.evalObstacle(obsList[oi], tk, state.obsSpeed);
        var sop = toScreen(ob);
        if (k === 0) ctx.moveTo(sop.x, sop.y);
        else ctx.lineTo(sop.x, sop.y);
      }
      ctx.stroke();
      ctx.setLineDash([]);
      ctx.restore();
    }

    // 3. Moving obstacles at currentT with velocity arrows
    var obsNow = P.evalObstacles(obsList, state.currentT, state.obsSpeed);
    for (var m = 0; m < obsNow.length; m++) {
      var o = obsNow[m];
      var cPt = toScreen(o);
      var rPx = o.r * sc;

      ctx.save();
      ctx.fillStyle = colors.accent2;
      ctx.globalAlpha = 0.22;
      ctx.beginPath();
      ctx.arc(cPt.x, cPt.y, rPx, 0, TAU);
      ctx.fill();

      ctx.globalAlpha = 0.9;
      ctx.strokeStyle = colors.accent2;
      ctx.lineWidth = 1.8;
      ctx.stroke();
      ctx.restore();

      // Instantaneous velocity arrow (1.1 s preview length)
      var spd = Math.hypot(o.vx, o.vy);
      if (spd > 0.03) {
        var vTip = toScreen({ x: o.x + o.vx * 1.1, y: o.y + o.vy * 1.1 });
        drawArrow(ctx, cPt.x, cPt.y, vTip.x, vTip.y, colors.accent2, 2.0);
      }
    }

    // 4. Planned trajectory (full path + bold elapsed path + waiting markers)
    if (sol && sol.solved && sol.segments.length) {
      for (var s = 0; s < sol.segments.length; s++) {
        var seg = sol.segments[s];
        if (Math.abs(seg.v) < 1e-6) {
          var wp = toScreen(seg.start);
          ctx.save();
          ctx.fillStyle = colors.ok;
          ctx.strokeStyle = colors.panel;
          ctx.lineWidth = 1.6;
          ctx.beginPath();
          ctx.arc(wp.x, wp.y, 5.5, 0, TAU);
          ctx.fill();
          ctx.stroke();
          ctx.restore();
        } else {
          var isRev = seg.v < 0;
          var segColor = isRev ? colors.accent2 : colors.accent;
          drawSegmentArc(seg, segColor, 2.2, isRev);
        }
      }

      // Highlight traversed portion up to currentT
      ctx.save();
      ctx.lineCap = 'round';
      for (var s2 = 0; s2 < sol.segments.length; s2++) {
        var seg2 = sol.segments[s2];
        if (seg2.start.t >= state.currentT) break;
        if (Math.abs(seg2.v) < 1e-6) continue;
        var dtPart = Math.min(seg2.dt, state.currentT - seg2.start.t);
        if (dtPart <= 1e-4) continue;
        var subSeg = {
          start: seg2.start,
          v: seg2.v,
          phi: seg2.phi,
          dt: dtPart
        };
        var rev2 = seg2.v < 0;
        drawSegmentArc(subSeg, rev2 ? colors.accent2 : colors.accent, 3.6, rev2);
      }
      ctx.restore();
    }

    // 5. Goal ghost car and draggable start/goal handles
    drawCar(state.goal, 0, colors, true);
    drawPoseHandle(state.start, 'start', colors.ink, colors);
    drawPoseHandle(state.goal, 'goal', colors.accent, colors);

    // 6. Active vehicle at currentT
    var veh = (sol && sol.solved)
      ? P.stateAtTime(sol.segments, state.start, state.currentT, P.WHEELBASE)
      : { x: state.start.x, y: state.start.y, th: state.start.th, v: 0, phi: 0 };
    drawCar(veh, veh.phi, colors, false);

    // Corner time indicator
    ctx.save();
    ctx.font = '600 13px ui-monospace, Menlo, Consolas, monospace';
    ctx.fillStyle = colors.inkDim;
    ctx.textAlign = 'left';
    ctx.fillText('t = ' + state.currentT.toFixed(2) + ' s', 10, 20);
    ctx.restore();
  }

  function renderProfile(colors) {
    var w = profCanvas.clientWidth || mainSize();
    var h = profCanvas.clientHeight || 136;
    pctx.clearRect(0, 0, w, h);
    pctx.fillStyle = colors.bg;
    pctx.fillRect(0, 0, w, h);

    var padL = 44;
    var padR = 14;
    var padT = 22;
    var padB = 26;
    var plotW = Math.max(40, w - padL - padR);
    var plotH = Math.max(30, h - padT - padB);

    // Title
    pctx.font = '600 12px sans-serif';
    pctx.fillStyle = colors.inkDim;
    pctx.textAlign = 'left';
    pctx.fillText('Obstacle clearance d(t) over time', padL, 14);

    if (!sol || !sol.solved || !sol.sampled || !sol.sampled.points.length) {
      pctx.font = '12px sans-serif';
      pctx.fillStyle = colors.inkFaint;
      pctx.textAlign = 'center';
      pctx.fillText('No trajectory available', padL + plotW * 0.5, padT + plotH * 0.55);
      return;
    }

    var pts = sol.sampled.points;
    var maxT = Math.max(0.1, sol.sampled.arrivalTime);
    var maxClr = 0.8;
    var minClr = Infinity;
    var minIdx = 0;
    for (var i = 0; i < pts.length; i++) {
      if (pts[i].clr > maxClr) maxClr = pts[i].clr;
      if (pts[i].clr < minClr) {
        minClr = pts[i].clr;
        minIdx = i;
      }
    }
    var yMax = Math.min(4.5, Math.ceil(maxClr * 2) / 2);
    var yMin = -0.15;

    var xOf = function (t) { return padL + (t / maxT) * plotW; };
    var yOf = function (c) {
      var clamped = Math.max(yMin, Math.min(yMax, c));
      return padT + (1 - (clamped - yMin) / (yMax - yMin)) * plotH;
    };

    // Plot frame
    pctx.strokeStyle = colors.border;
    pctx.lineWidth = 1;
    pctx.strokeRect(padL, padT, plotW, plotH);

    // Zero clearance line
    var y0 = yOf(0);
    pctx.save();
    pctx.strokeStyle = colors.accent;
    pctx.lineWidth = 1.2;
    pctx.setLineDash([4, 3]);
    pctx.beginPath();
    pctx.moveTo(padL, y0);
    pctx.lineTo(padL + plotW, y0);
    pctx.stroke();
    pctx.setLineDash([]);
    pctx.restore();

    // Shaded safe clearance area
    pctx.save();
    pctx.beginPath();
    pctx.moveTo(xOf(pts[0].t), y0);
    for (var j = 0; j < pts.length; j++) {
      pctx.lineTo(xOf(pts[j].t), yOf(pts[j].clr));
    }
    pctx.lineTo(xOf(pts[pts.length - 1].t), y0);
    pctx.closePath();
    pctx.fillStyle = colors.ok;
    pctx.globalAlpha = 0.16;
    pctx.fill();
    pctx.restore();

    // Clearance curve
    pctx.save();
    pctx.strokeStyle = colors.ok;
    pctx.lineWidth = 2.0;
    pctx.beginPath();
    for (var k = 0; k < pts.length; k++) {
      var px = xOf(pts[k].t);
      var py = yOf(pts[k].clr);
      if (k === 0) pctx.moveTo(px, py);
      else pctx.lineTo(px, py);
    }
    pctx.stroke();
    pctx.restore();

    // Minimum clearance marker
    var mp = pts[minIdx];
    var mx = xOf(mp.t);
    var my = yOf(mp.clr);
    pctx.save();
    pctx.fillStyle = colors.accent;
    pctx.beginPath();
    pctx.arc(mx, my, 3.6, 0, TAU);
    pctx.fill();
    pctx.restore();

    // Current time cursor
    var curX = xOf(Math.min(maxT, state.currentT));
    var curVeh = P.stateAtTime(sol.segments, state.start, state.currentT, P.WHEELBASE);
    var curClr = P.clearanceAt(curVeh.x, curVeh.y, state.currentT, sol.obstacles, state.obsSpeed, P.ROBOT_RADIUS);
    var curY = yOf(curClr);

    pctx.save();
    pctx.strokeStyle = colors.ink;
    pctx.lineWidth = 1.3;
    pctx.beginPath();
    pctx.moveTo(curX, padT);
    pctx.lineTo(curX, padT + plotH);
    pctx.stroke();

    pctx.fillStyle = colors.accent;
    pctx.strokeStyle = colors.panel;
    pctx.lineWidth = 1.6;
    pctx.beginPath();
    pctx.arc(curX, curY, 4.5, 0, TAU);
    pctx.fill();
    pctx.stroke();
    pctx.restore();

    // Axis ticks
    pctx.font = '11px ui-monospace, Menlo, Consolas, monospace';
    pctx.fillStyle = colors.inkFaint;
    pctx.textAlign = 'right';
    pctx.fillText('0', padL - 5, y0 + 4);
    pctx.fillText(yMax.toFixed(1) + 'm', padL - 5, padT + 8);

    pctx.textAlign = 'left';
    pctx.fillText('0 s', padL, h - 7);
    pctx.textAlign = 'right';
    pctx.fillText(maxT.toFixed(1) + ' s', padL + plotW, h - 7);
    pctx.textAlign = 'right';
    pctx.fillStyle = colors.inkDim;
    pctx.fillText('min ' + minClr.toFixed(2) + ' m', padL + plotW, 14);
  }

  function render() {
    var colors = themeColors();
    renderMain(colors);
    renderProfile(colors);
    syncLabels();
  }

  // Pointer dragging for start and goal poses + heading handles.
  function pointerCoords(ev, el) {
    var rect = el.getBoundingClientRect();
    return { x: ev.clientX - rect.left, y: ev.clientY - rect.top };
  }

  function hitTest(sx, sy) {
    var targets = [
      { key: 'start', pose: state.start },
      { key: 'goal', pose: state.goal }
    ];
    for (var i = 0; i < targets.length; i++) {
      var t = targets[i];
      var tip = toScreen({
        x: t.pose.x + HANDLE_LEN * Math.cos(t.pose.th),
        y: t.pose.y + HANDLE_LEN * Math.sin(t.pose.th)
      });
      if (Math.hypot(sx - tip.x, sy - tip.y) <= 15) {
        return { key: t.key, mode: 'heading' };
      }
      var p = toScreen(t.pose);
      if (Math.hypot(sx - p.x, sy - p.y) <= 18) {
        return { key: t.key, mode: 'pos' };
      }
    }
    return null;
  }

  canvas.addEventListener('pointerdown', function (ev) {
    var pt = pointerCoords(ev, canvas);
    var hit = hitTest(pt.x, pt.y);
    if (!hit) return;
    stopAnim();
    drag = hit;
    canvas.setPointerCapture(ev.pointerId);
    ev.preventDefault();
  });

  canvas.addEventListener('pointermove', function (ev) {
    if (!drag) return;
    var pt = pointerCoords(ev, canvas);
    var wp = toWorld(pt.x, pt.y);
    var target = drag.key === 'start' ? state.start : state.goal;
    if (drag.mode === 'pos') {
      target.x = clampPoseCoord(wp.x);
      target.y = clampPoseCoord(wp.y);
    } else {
      target.th = Math.atan2(wp.y - target.y, wp.x - target.x);
    }
    render();
  });

  function finishDrag(ev) {
    if (!drag) return;
    drag = null;
    if (ev && canvas.hasPointerCapture && canvas.hasPointerCapture(ev.pointerId)) {
      canvas.releasePointerCapture(ev.pointerId);
    }
    state.currentT = 0;
    solveNow();
  }

  canvas.addEventListener('pointerup', finishDrag);
  canvas.addEventListener('pointercancel', finishDrag);

  // Scrub time by clicking/dragging on the clearance profile canvas.
  var scrubbing = false;
  function scrubFromProfile(ev) {
    if (!sol || !sol.solved) return;
    var pt = pointerCoords(ev, profCanvas);
    var w = profCanvas.clientWidth || mainSize();
    var padL = 44;
    var padR = 14;
    var frac = (pt.x - padL) / Math.max(1, w - padL - padR);
    frac = Math.max(0, Math.min(1, frac));
    state.currentT = frac * sol.sampled.arrivalTime;
    $('time-slider').value = state.currentT.toFixed(2);
    render();
  }

  profCanvas.addEventListener('pointerdown', function (ev) {
    stopAnim();
    scrubbing = true;
    profCanvas.setPointerCapture(ev.pointerId);
    scrubFromProfile(ev);
  });
  profCanvas.addEventListener('pointermove', function (ev) {
    if (scrubbing) scrubFromProfile(ev);
  });
  profCanvas.addEventListener('pointerup', function (ev) {
    scrubbing = false;
    if (profCanvas.hasPointerCapture && profCanvas.hasPointerCapture(ev.pointerId)) {
      profCanvas.releasePointerCapture(ev.pointerId);
    }
  });

  // Control wiring
  $('preset').addEventListener('change', function () {
    loadPreset($('preset').value);
  });

  $('radius').addEventListener('input', function () {
    state.r = parseFloat($('radius').value);
    syncLabels();
  });
  $('radius').addEventListener('change', function () {
    state.r = parseFloat($('radius').value);
    solveNow();
  });

  $('obs-speed').addEventListener('input', function () {
    state.obsSpeed = parseFloat($('obs-speed').value);
    syncLabels();
  });
  $('obs-speed').addEventListener('change', function () {
    state.obsSpeed = parseFloat($('obs-speed').value);
    solveNow();
  });

  $('show-tree').addEventListener('change', function () {
    state.showTree = $('show-tree').checked;
    render();
  });

  $('time-slider').addEventListener('input', function () {
    stopAnim();
    state.currentT = parseFloat($('time-slider').value);
    render();
  });

  $('play-btn').addEventListener('click', togglePlay);

  $('resample-btn').addEventListener('click', function () {
    state.seed = (state.seed % 9999) + 1;
    state.currentT = 0;
    solveNow();
  });

  $('reset-btn').addEventListener('click', function () {
    state.r = 1.2;
    state.obsSpeed = 1.0;
    state.seed = 1;
    state.showTree = true;
    state.currentT = 0;
    $('radius').value = '1.2';
    $('obs-speed').value = '1';
    $('show-tree').checked = true;
    loadPreset(state.preset);
  });

  window.addEventListener('resize', resize);
  if (typeof ResizeObserver !== 'undefined') {
    new ResizeObserver(resize).observe(canvas);
  }

  // CSV export provider
  (window.__dubinsCsvProviders = window.__dubinsCsvProviders || []).push(function () {
    if (!sol || !sol.solved || !sol.sampled || !sol.sampled.points.length) return null;
    var pts = sol.sampled.points.map(function (pt) {
      return { x: pt.x, y: pt.y, th: pt.th, rev: pt.rev };
    });
    return {
      points: pts,
      params: {
        preset: state.preset,
        seed: state.seed,
        r: state.r.toFixed(3),
        wheelbase: P.WHEELBASE.toFixed(3),
        obsSpeed: state.obsSpeed.toFixed(2),
        arrivalTime: sol.sampled.arrivalTime.toFixed(4),
        length: sol.sampled.length.toFixed(4),
        minClearance: sol.sampled.minClearance.toFixed(4),
        milestones: sol.milestones
      }
    };
  });
  if (window.DubinsExport && window.DubinsExport.syncCsv) window.DubinsExport.syncCsv();

  // Shareable URL provider
  (window.__dubinsShareProviders = window.__dubinsShareProviders || []).push({
    get: function () {
      return {
        start: [state.start.x, state.start.y, state.start.th],
        goal: [state.goal.x, state.goal.y, state.goal.th],
        seed: state.seed
      };
    },
    set: function (p) {
      var changed = false;
      if (Array.isArray(p.start) && p.start.length === 3 && p.start.every(Number.isFinite)) {
        state.start.x = clampPoseCoord(p.start[0]);
        state.start.y = clampPoseCoord(p.start[1]);
        state.start.th = P.wrapAngle(p.start[2]);
        changed = true;
      }
      if (Array.isArray(p.goal) && p.goal.length === 3 && p.goal.every(Number.isFinite)) {
        state.goal.x = clampPoseCoord(p.goal[0]);
        state.goal.y = clampPoseCoord(p.goal[1]);
        state.goal.th = P.wrapAngle(p.goal[2]);
        changed = true;
      }
      var sd = parseInt(p.seed, 10);
      if (Number.isFinite(sd) && sd > 0) {
        state.seed = sd;
        changed = true;
      }
      if (changed) solveNow();
    }
  });
  if (window.DubinsShare && window.DubinsShare.sync) window.DubinsShare.sync();

  // Keyboard accessibility markers
  (window.__dubinsA11yMarkers = window.__dubinsA11yMarkers || []).push({
    canvas: canvas,
    getMarkers: function () {
      return [
        {
          id: 'start', label: 'Start pose', step: 0.35, fineStep: 0.1, rotStep: Math.PI / 18,
          screen: function () { return toScreen(state.start); },
          pos: function () { return state.start; },
          canRotate: function () { return true; },
          move: function (dx, dy) {
            state.start.x = clampPoseCoord(state.start.x + dx);
            state.start.y = clampPoseCoord(state.start.y + dy);
            state.currentT = 0;
            solveNow();
          },
          rotate: function (dth) {
            state.start.th = P.wrapAngle(state.start.th + dth);
            state.currentT = 0;
            solveNow();
          }
        },
        {
          id: 'goal', label: 'Goal pose', step: 0.35, fineStep: 0.1, rotStep: Math.PI / 18,
          screen: function () { return toScreen(state.goal); },
          pos: function () { return state.goal; },
          canRotate: function () { return true; },
          move: function (dx, dy) {
            state.goal.x = clampPoseCoord(state.goal.x + dx);
            state.goal.y = clampPoseCoord(state.goal.y + dy);
            state.currentT = 0;
            solveNow();
          },
          rotate: function (dth) {
            state.goal.th = P.wrapAngle(state.goal.th + dth);
            state.currentT = 0;
            solveNow();
          }
        }
      ];
    }
  });
  if (window.DubinsA11y && window.DubinsA11y.flush) window.DubinsA11y.flush();

  // Expose minimal inspection API for testing
  window.StateTimePRMApp = {
    getState: function () { return state; },
    getSolution: function () { return sol; },
    loadPreset: loadPreset,
    solveNow: solveNow
  };

  // Initialize
  resize();
  solveNow();
})();
