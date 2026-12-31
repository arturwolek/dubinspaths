// Interactive 3D visualizer for Time-optimal bang-bang synthesis on SO(3)
// (Boscain and Chitour, SIAM J. Control Optim., 2005).
// Pure ASCII JavaScript.

(function () {
  'use strict';

  var TO = window.SO3TimeOptimal;
  var $ = function (id) { return document.getElementById(id); };
  var TAU = 2.0 * Math.PI;
  var DEG2RAD = Math.PI / 180.0;

  var canvas = $('canvas');
  var ctx = canvas.getContext('2d');
  var chartU = $('chart-control');
  var uCtx = chartU.getContext('2d');
  var chartPhi = $('chart-phi');
  var phiCtx = chartPhi.getContext('2d');

  // Mode color palette (consistent across 3D sphere, control plot, and switching plot)
  var COL_PLUS = '#c85314';   // B+ (u = +M): orange
  var COL_MINUS = '#0e7c7b';  // B- (u = -M): teal
  var COL_SING = '#0b5394';   // S  (u = 0):  blue
  var COL_BASE3 = '#6b5e52';  // 3-arc baseline: warm slate dashed

  var yaw = -0.70;
  var pitch = 0.12;
  var dragCam = null;
  var scrubbing = null; // 'u' | 'phi' | null

  var activeSol = null;
  var R1 = null;

  var animT = 0.0;
  var playing = true;
  var holdTimer = 0.0;
  var lastFrameMs = null;

  function modeColor(modeStr) {
    if (modeStr === 'B+') return COL_PLUS;
    if (modeStr === 'B-') return COL_MINUS;
    return COL_SING;
  }

  function getParams() {
    return {
      preset: $('preset').value,
      M: parseFloat($('authority-m').value),
      beta: parseFloat($('goal-beta').value),
      lam: parseFloat($('goal-lam').value),
      psi: parseFloat($('goal-psi').value),
      showBase3: $('show-base3').checked,
      showFrame: $('show-frame').checked
    };
  }

  function syncLabels(p) {
    $('authority-m-val').textContent = p.M.toFixed(2);
    $('goal-beta-val').textContent = Math.round(p.beta) + ' deg';
    $('goal-lam-val').textContent = Math.round(p.lam) + ' deg';
    $('goal-psi-val').textContent = Math.round(p.psi) + ' deg';
  }

  function applyPreset(id) {
    var pr = TO.PRESETS[id];
    if (!pr) return;
    $('preset').value = id;
    $('authority-m').value = pr.M.toFixed(2);
    $('goal-beta').value = String(pr.beta);
    $('goal-lam').value = String(pr.lam);
    $('goal-psi').value = String(pr.psi);
    yaw = pr.cam.yaw;
    pitch = pr.cam.pitch;
    animT = 0.0;
    holdTimer = 0.0;
    replan();
  }

  function replan() {
    var p = getParams();
    syncLabels(p);
    R1 = TO.frameFromZYZ(p.lam, p.beta, p.psi);
    activeSol = TO.solve(R1, p.M);
    if (!activeSol || !activeSol.feasible || animT > activeSol.T) {
      animT = 0.0;
    }
    updateReadout(p);
    render();
  }

  function updateReadout(p) {
    if (!activeSol || !activeSol.feasible) {
      $('word-out').textContent = 'no converged extremal';
      $('len-out').textContent = '-';
      $('bound-out').textContent = '-';
      $('int-out').textContent = '-';
      $('base3-out').textContent = '-';
      $('err-out').textContent = '-';
      return;
    }
    var sol = activeSol;
    var b = sol.bounds;
    var swLabel = sol.nSwitches === 1 ? '1 switch' : (sol.nSwitches + ' switches');
    $('word-out').textContent = sol.word + ' (' + sol.nArcs + ' arcs, ' + swLabel + ')';
    $('len-out').textContent = sol.T.toFixed(4) + ' (tau = ' + sol.tauTotal.toFixed(3) + ', ' + sol.solveMs.toFixed(1) + ' ms)';

    var alphaDeg = (b.alpha * 180.0 / Math.PI).toFixed(1);
    if (b.inTheorem1) {
      $('bound-out').textContent = 'alpha = ' + alphaDeg + ' deg, r = ' + b.r.toFixed(3) +
        ' | Thm. 1: ' + b.NLower + ' <= N(alpha) <= ' + b.NUpper + ' switches';
    } else {
      $('bound-out').textContent = 'alpha = ' + alphaDeg + ' deg, r = ' + b.r.toFixed(3) +
        ' | max ' + b.NUpper + ' switches (' + b.maxArcs + ' arcs)';
    }

    if (sol.isSingular) {
      var singT = 0.0;
      for (var i = 0; i < sol.arcs.length; i++) {
        if (sol.arcs[i].mode === 0) singT = sol.arcs[i].t;
      }
      $('int-out').textContent = 'singular arc t_S = ' + singT.toFixed(4) + ' rad (u = 0)';
    } else if (sol.nArcs >= 3 && sol.TInt > 0.0) {
      $('int-out').textContent = 't_int = ' + sol.tInt.toFixed(4) + ' (tau_int = ' +
        sol.TInt.toFixed(3) + ' rad = ' + (sol.TInt / Math.PI).toFixed(2) + ' pi)';
    } else {
      $('int-out').textContent = 'no interior bang arc';
    }

    if (sol.baseline3Status === 'unreachable') {
      $('base3-out').textContent = 'unreachable by any 3-arc path at M = ' + p.M.toFixed(2);
    } else if (sol.baseline3Status === 'optimal') {
      $('base3-out').textContent = '3-arc extremal is optimal (' + sol.baseline3.word + ')';
    } else if (sol.baseline3) {
      var pct = ((sol.baseline3.T - sol.T) / Math.max(1e-9, sol.T) * 100.0).toFixed(1);
      var tag = sol.baseline3Status === 'non-extremal' ? 'non-extremal 3-arc ' : '3-arc extremal ';
      $('base3-out').textContent = tag + sol.baseline3.word + ': T = ' + sol.baseline3.T.toFixed(4) + ' (+' + pct + '% longer)';
    }

    $('err-out').textContent = '||dR|| = ' + sol.frameError.toExponential(1) +
      ', ||R^T R - I|| = ' + sol.maxOrthoErr.toExponential(1) +
      ', PMP: ' + (sol.pontryaginOk ? 'verified' : 'check');
  }

  function resizeCanvasEl(el, square) {
    var rect = el.getBoundingClientRect();
    var dpr = Math.min(window.devicePixelRatio || 1, 2);
    var cssW = Math.max(1, rect.width);
    var cssH = square ? cssW : Math.max(1, rect.height);
    var w = Math.max(1, Math.round(cssW * dpr));
    var h = Math.max(1, Math.round(cssH * dpr));
    if (el.width !== w || el.height !== h) {
      el.width = w;
      el.height = h;
    }
    return { w: cssW, h: cssH, dpr: dpr };
  }

  function project(p, size) {
    var cy = Math.cos(yaw), sy = Math.sin(yaw);
    var cp = Math.cos(pitch), sp = Math.sin(pitch);
    var depth = cy * p[0] + sy * p[1];
    var right = -sy * p[0] + cy * p[1];
    var up = cp * p[2] - sp * depth;
    var zView = cp * depth + sp * p[2];
    var radPx = 0.44 * size;
    return {
      x: 0.5 * size + radPx * right,
      y: 0.50 * size - radPx * up,
      z: zView,
      front: zView >= 0.0
    };
  }

  function drawSphereCurve(pts, size, color, width, dash, frontAlpha, backAlpha) {
    if (!pts || pts.length < 2) return;
    var q = new Array(pts.length);
    for (var i = 0; i < pts.length; i++) q[i] = project(pts[i], size);
    ctx.save();
    ctx.strokeStyle = color;
    ctx.lineWidth = width;
    ctx.lineCap = 'round';
    ctx.lineJoin = 'round';
    if (dash) ctx.setLineDash(dash);
    for (var pass = 0; pass < 2; pass++) {
      var isFront = pass === 1;
      ctx.globalAlpha = isFront ? (frontAlpha !== undefined ? frontAlpha : 1.0) : (backAlpha !== undefined ? backAlpha : 0.22);
      ctx.beginPath();
      var penDown = false;
      for (var j = 1; j < q.length; j++) {
        if ((q[j - 1].front || q[j].front) !== isFront) {
          penDown = false;
          continue;
        }
        if (!penDown) {
          ctx.moveTo(q[j - 1].x, q[j - 1].y);
          penDown = true;
        }
        ctx.lineTo(q[j].x, q[j].y);
      }
      ctx.stroke();
    }
    ctx.restore();
  }

  function drawGraticule(size) {
    var cx = 0.5 * size, cy = 0.50 * size, radPx = 0.44 * size;

    var grad = ctx.createRadialGradient(cx - 0.25 * radPx, cy - 0.28 * radPx, 0.08 * radPx, cx, cy, radPx);
    grad.addColorStop(0, '#fdfcf8');
    grad.addColorStop(0.75, '#f2eee4');
    grad.addColorStop(1, '#e5dfd1');
    ctx.fillStyle = grad;
    ctx.beginPath();
    ctx.arc(cx, cy, radPx, 0, TAU);
    ctx.fill();

    var pt = function (lat, lon) {
      return [Math.cos(lat) * Math.cos(lon), Math.cos(lat) * Math.sin(lon), Math.sin(lat)];
    };
    for (var lat = -60; lat <= 60; lat += 30) {
      var latPts = [];
      for (var i = 0; i <= 120; i++) latPts.push(pt(lat * DEG2RAD, (3 * i) * DEG2RAD));
      drawSphereCurve(latPts, size, lat === 0 ? '#bdb6a6' : '#d5cfc2', lat === 0 ? 1.3 : 0.9, null, 0.95, 0.22);
    }
    for (var lon = 0; lon < 360; lon += 30) {
      var lonPts = [];
      for (var j = 0; j <= 60; j++) lonPts.push(pt((3 * j - 90) * DEG2RAD, lon * DEG2RAD));
      drawSphereCurve(lonPts, size, lon === 0 ? '#bdb6a6' : '#d5cfc2', lon === 0 ? 1.2 : 0.9, null, 0.95, 0.22);
    }

    ctx.strokeStyle = '#7c7669';
    ctx.lineWidth = 1.4;
    ctx.beginPath();
    ctx.arc(cx, cy, radPx, 0, TAU);
    ctx.stroke();
  }

  function drawArrow2D(x0, y0, x1, y1, color, width, alpha, headLen) {
    var dx = x1 - x0, dy = y1 - y0;
    var len = Math.hypot(dx, dy);
    if (len < 2.0) return;
    var ux = dx / len, uy = dy / len;
    var hl = Math.min(headLen || 8.0, 0.55 * len);
    ctx.save();
    ctx.globalAlpha = alpha;
    ctx.strokeStyle = color;
    ctx.fillStyle = color;
    ctx.lineWidth = width;
    ctx.lineCap = 'round';
    ctx.beginPath();
    ctx.moveTo(x0, y0);
    ctx.lineTo(x1 - 0.55 * hl * ux, y1 - 0.55 * hl * uy);
    ctx.stroke();
    ctx.beginPath();
    ctx.moveTo(x1, y1);
    ctx.lineTo(x1 - hl * ux + 0.45 * hl * uy, y1 - hl * uy - 0.45 * hl * ux);
    ctx.lineTo(x1 - hl * ux - 0.45 * hl * uy, y1 - hl * uy + 0.45 * hl * ux);
    ctx.closePath();
    ctx.fill();
    ctx.restore();
  }

  function drawPoseMarker(R, size, color, tag) {
    // Frame columns: x = R*e3 (position on S^2), t = R*e1 (forward tangent)
    var x = [R[0][2], R[1][2], R[2][2]];
    var t = [R[0][0], R[1][0], R[2][0]];
    var arcPts = [];
    for (var i = 0; i <= 12; i++) {
      var d = 0.019 * i;
      var cd = Math.cos(d), sd = Math.sin(d);
      arcPts.push([cd * x[0] + sd * t[0], cd * x[1] + sd * t[1], cd * x[2] + sd * t[2]]);
    }
    drawSphereCurve(arcPts, size, color, 2.8, null, 1.0, 0.3);

    var pEnd = project(arcPts[arcPts.length - 1], size);
    var pPrev = project(arcPts[arcPts.length - 3], size);
    drawArrow2D(pPrev.x, pPrev.y, pEnd.x, pEnd.y, color, 2.4, pEnd.front ? 1.0 : 0.32, 8.5);

    var p0 = project(x, size);
    ctx.save();
    ctx.globalAlpha = p0.front ? 1.0 : 0.34;
    ctx.fillStyle = color;
    ctx.strokeStyle = '#faf8f2';
    ctx.lineWidth = 2.0;
    ctx.beginPath();
    ctx.arc(p0.x, p0.y, 7.5, 0, TAU);
    ctx.fill();
    ctx.stroke();
    ctx.fillStyle = '#ffffff';
    ctx.font = '600 10px ui-monospace, Menlo, Consolas, monospace';
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillText(tag, p0.x, p0.y + 0.5);
    ctx.restore();
  }

  function drawAttitudeTriad(st, size) {
    if (!st) return;
    var x = st.x, t = st.tVec, b = st.bVec;
    var p0 = project(x, size);
    var alpha = p0.front ? 0.96 : 0.32;
    var sc = 0.19;

    var pX = project([x[0] * (1.0 + sc), x[1] * (1.0 + sc), x[2] * (1.0 + sc)], size);
    var pT = project([x[0] + sc * t[0], x[1] + sc * t[1], x[2] + sc * t[2]], size);
    var pB = project([x[0] + sc * b[0], x[1] + sc * b[1], x[2] + sc * b[2]], size);

    drawArrow2D(p0.x, p0.y, pX.x, pX.y, '#444444', 2.0, alpha, 7.5);
    drawArrow2D(p0.x, p0.y, pB.x, pB.y, COL_SING, 2.2, alpha, 8.0);
    drawArrow2D(p0.x, p0.y, pT.x, pT.y, COL_PLUS, 2.6, alpha, 8.5);

    ctx.save();
    ctx.globalAlpha = alpha;
    ctx.fillStyle = '#1c1c1c';
    ctx.strokeStyle = '#faf8f2';
    ctx.lineWidth = 1.8;
    ctx.beginPath();
    ctx.arc(p0.x, p0.y, 4.5, 0, TAU);
    ctx.fill();
    ctx.stroke();

    ctx.font = '600 11px ui-monospace, Menlo, Consolas, monospace';
    ctx.fillStyle = '#444444';
    ctx.fillText('e3', pX.x + 5, pX.y - 3);
    ctx.fillStyle = COL_PLUS;
    ctx.fillText('e1', pT.x + 5, pT.y - 3);
    ctx.fillStyle = COL_SING;
    ctx.fillText('e2', pB.x + 5, pB.y - 3);
    ctx.restore();
  }

  function drawSwitchMarkers(switches, size) {
    if (!switches || !switches.length) return;
    for (var i = 0; i < switches.length; i++) {
      var sw = switches[i];
      var q = project(sw.x, size);
      ctx.save();
      ctx.globalAlpha = q.front ? 1.0 : 0.32;
      ctx.fillStyle = '#faf8f2';
      ctx.strokeStyle = '#1c1c1c';
      ctx.lineWidth = 2.2;
      ctx.beginPath();
      ctx.arc(q.x, q.y, 4.4, 0, TAU);
      ctx.fill();
      ctx.stroke();
      ctx.restore();
    }
  }

  function drawLegend(size, hasBase3Diff) {
    var y = size - 12;
    var items = [
      { label: 'B+ (+M)', color: COL_PLUS, dash: null },
      { label: 'B- (-M)', color: COL_MINUS, dash: null },
      { label: 'S (0)', color: COL_SING, dash: null }
    ];
    if (hasBase3Diff) {
      items.push({ label: '3-arc', color: COL_BASE3, dash: [5, 4] });
    }
    ctx.save();
    ctx.font = '11px ui-monospace, Menlo, Consolas, monospace';
    ctx.textAlign = 'left';
    ctx.textBaseline = 'middle';
    var x = 12;
    for (var i = 0; i < items.length; i++) {
      var it = items[i];
      ctx.strokeStyle = it.color;
      ctx.lineWidth = it.dash ? 2.0 : 3.2;
      ctx.setLineDash(it.dash || []);
      ctx.beginPath();
      ctx.moveTo(x, y);
      ctx.lineTo(x + 18, y);
      ctx.stroke();
      ctx.setLineDash([]);
      ctx.fillStyle = '#333333';
      ctx.fillText(it.label, x + 23, y + 0.5);
      x += 23 + ctx.measureText(it.label).width + 12;
    }
    ctx.restore();
  }

  // Number the arcs in the order flown, at the middle of each one.
  function drawArcNumbers(samps, proj) {
    var runs = [], start = 1;
    for (var j = 2; j <= samps.length; j++) {
      if (j === samps.length || samps[j].mode !== samps[start].mode) {
        if (j - start > 3) runs.push([start, j - 1, samps[start].mode]);
        start = j;
      }
    }
    ctx.save();
    ctx.font = '600 14px serif';
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    runs.forEach(function (run, n) {
      var q = proj[Math.floor((run[0] + run[1]) / 2)];
      ctx.globalAlpha = q.front ? 1.0 : 0.45;
      ctx.fillStyle = '#faf8f2';
      ctx.strokeStyle = modeColor(run[2]);
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.arc(q.x, q.y, 10, 0, TAU);
      ctx.fill();
      ctx.stroke();
      ctx.fillStyle = '#1c1c1c';
      ctx.fillText(String(n + 1), q.x, q.y + 0.5);
    });
    ctx.restore();
  }

  function renderMainCanvas() {
    var sz = resizeCanvasEl(canvas, true);
    var size = sz.w;
    var p = getParams();

    ctx.save();
    ctx.scale(sz.dpr, sz.dpr);
    ctx.fillStyle = '#faf8f2';
    ctx.fillRect(0, 0, size, size);

    drawGraticule(size);

    var showDiffBase3 = Boolean(
      p.showBase3 &&
      activeSol &&
      activeSol.baseline3 &&
      activeSol.baseline3Status !== 'optimal' &&
      activeSol.baseline3.samples &&
      activeSol.baseline3.samples.length > 1
    );
    if (showDiffBase3) {
      var b3Pts = activeSol.baseline3.samples.map(function (q) { return q.x; });
      drawSphereCurve(b3Pts, size, COL_BASE3, 2.1, [6, 5], 0.82, 0.2);
    }

    if (activeSol && activeSol.feasible && activeSol.samples.length > 1) {
      var samps = activeSol.samples;
      var proj = new Array(samps.length);
      for (var i = 0; i < samps.length; i++) proj[i] = project(samps[i].x, size);

      ctx.save();
      ctx.lineCap = 'round';
      ctx.lineJoin = 'round';
      for (var pass = 0; pass < 2; pass++) {
        var isFront = pass === 1;
        ctx.globalAlpha = isFront ? 1.0 : 0.24;
        ctx.lineWidth = isFront ? 3.8 : 2.3;
        for (var j = 1; j < samps.length; j++) {
          if ((proj[j - 1].front || proj[j].front) !== isFront) continue;
          ctx.strokeStyle = modeColor(samps[j].mode);
          ctx.beginPath();
          ctx.moveTo(proj[j - 1].x, proj[j - 1].y);
          ctx.lineTo(proj[j].x, proj[j].y);
          ctx.stroke();
        }
      }
      ctx.restore();

      drawSwitchMarkers(activeSol.switches, size);
      drawArcNumbers(samps, proj);
    }

    // Start frame R0 = I_3 (North Pole) and Goal frame R1
    drawPoseMarker([[1, 0, 0], [0, 1, 0], [0, 0, 1]], size, '#2e6b30', 'S');
    if (R1) drawPoseMarker(R1, size, '#a4450f', 'G');

    if (p.showFrame && activeSol && activeSol.feasible) {
      var stNow = TO.sampleAt(activeSol, animT);
      drawAttitudeTriad(stNow, size);
    } else if (activeSol && activeSol.feasible) {
      // Current position along the trace.
      var pNow = project(TO.sampleAt(activeSol, animT).x, size);
      ctx.save();
      ctx.globalAlpha = pNow.front ? 1.0 : 0.35;
      ctx.fillStyle = '#1c1c1c';
      ctx.strokeStyle = '#faf8f2';
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.arc(pNow.x, pNow.y, 6, 0, TAU);
      ctx.fill();
      ctx.stroke();
      ctx.restore();
    }

    drawLegend(size, showDiffBase3);
    ctx.restore();
  }

  function renderControlChart() {
    var sz = resizeCanvasEl(chartU, false);
    var w = sz.w, h = sz.h;
    var c = uCtx;
    c.save();
    c.scale(sz.dpr, sz.dpr);
    c.fillStyle = '#faf8f2';
    c.fillRect(0, 0, w, h);

    var padL = 48, padR = 14, padT = 24, padB = 30;
    var pw = Math.max(10, w - padL - padR);
    var ph = Math.max(10, h - padT - padB);

    c.fillStyle = '#444444';
    c.font = '600 12px ui-monospace, Menlo, Consolas, monospace';
    c.textAlign = 'left';
    c.fillText('Bang-bang control u(t) in {-M, 0, +M}', padL, 15);

    if (!activeSol || !activeSol.feasible || !activeSol.arcs.length || activeSol.T < 1e-8) {
      c.fillStyle = '#6b6b6b';
      c.font = '12px ui-monospace, Menlo, Consolas, monospace';
      c.fillText('Trivial trajectory (T = 0)', padL + 8, padT + 20);
      c.restore();
      return;
    }

    var T = activeSol.T;
    var M = activeSol.M;
    var yMax = M * 1.25;
    var sx = function (tv) { return padL + (tv / T) * pw; };
    var sy = function (uv) { return padT + 0.5 * ph - (uv / yMax) * (0.46 * ph); };
    var y0 = sy(0.0);

    c.strokeStyle = '#e2ddd0';
    c.lineWidth = 1.0;
    c.strokeRect(padL, padT, pw, ph);

    // Zero line and +-M reference lines
    c.strokeStyle = '#8b8578';
    c.beginPath();
    c.moveTo(padL, y0);
    c.lineTo(padL + pw, y0);
    c.stroke();

    c.save();
    c.strokeStyle = '#dcd6c7';
    c.setLineDash([3, 3]);
    c.beginPath();
    c.moveTo(padL, sy(M));
    c.lineTo(padL + pw, sy(M));
    c.moveTo(padL, sy(-M));
    c.lineTo(padL + pw, sy(-M));
    c.stroke();
    c.restore();

    // Vertical switch lines
    c.save();
    c.strokeStyle = '#b9b2a2';
    c.lineWidth = 1.0;
    c.setLineDash([4, 3]);
    for (var si = 0; si < activeSol.switches.length; si++) {
      var swx = sx(activeSol.switches[si].t);
      c.beginPath();
      c.moveTo(swx, padT);
      c.lineTo(swx, padT + ph);
      c.stroke();
    }
    c.restore();

    // Draw piecewise-constant control arcs
    var tAcc = 0.0;
    for (var ai = 0; ai < activeSol.arcs.length; ai++) {
      var arc = activeSol.arcs[ai];
      var xA = sx(tAcc);
      var xB = sx(tAcc + arc.t);
      var uVal = arc.mode * M;
      var yU = sy(uVal);
      var col = arc.mode === 1 ? COL_PLUS : (arc.mode === -1 ? COL_MINUS : COL_SING);

      if (arc.mode !== 0) {
        c.fillStyle = arc.mode === 1 ? 'rgba(200, 83, 20, 0.14)' : 'rgba(14, 124, 123, 0.14)';
        c.fillRect(xA, Math.min(y0, yU), Math.max(1, xB - xA), Math.abs(yU - y0));
      }

      c.strokeStyle = col;
      c.lineWidth = 3.0;
      c.beginPath();
      c.moveTo(xA, yU);
      c.lineTo(xB, yU);
      c.stroke();

      if (ai > 0) {
        var prevY = sy(activeSol.arcs[ai - 1].mode * M);
        c.strokeStyle = '#555555';
        c.lineWidth = 1.2;
        c.beginPath();
        c.moveTo(xA, prevY);
        c.lineTo(xA, yU);
        c.stroke();
      }
      tAcc += arc.t;
    }

    // Scrub cursor
    var tx = sx(Math.max(0.0, Math.min(T, animT)));
    c.strokeStyle = '#1c1c1c';
    c.lineWidth = 1.4;
    c.beginPath();
    c.moveTo(tx, padT);
    c.lineTo(tx, padT + ph);
    c.stroke();

    // Axis ticks
    c.fillStyle = '#555555';
    c.font = '11px ui-monospace, Menlo, Consolas, monospace';
    c.textAlign = 'right';
    c.textBaseline = 'middle';
    c.fillText('+' + M.toFixed(2), padL - 5, sy(M));
    c.fillText('0', padL - 5, y0);
    c.fillText('-' + M.toFixed(2), padL - 5, sy(-M));
    c.textBaseline = 'top';
    c.textAlign = 'left';
    c.fillText('0', padL, padT + ph + 6);
    c.textAlign = 'center';
    c.fillText('time t (drift units)', padL + 0.5 * pw, padT + ph + 6);
    c.textAlign = 'right';
    c.fillText(T.toFixed(2), padL + pw, padT + ph + 6);

    c.restore();
  }

  function renderPhiChart() {
    var sz = resizeCanvasEl(chartPhi, false);
    var w = sz.w, h = sz.h;
    var c = phiCtx;
    c.save();
    c.scale(sz.dpr, sz.dpr);
    c.fillStyle = '#faf8f2';
    c.fillRect(0, 0, w, h);

    var padL = 48, padR = 14, padT = 24, padB = 30;
    var pw = Math.max(10, w - padL - padR);
    var ph = Math.max(10, h - padT - padB);

    c.fillStyle = '#444444';
    c.font = '600 12px ui-monospace, Menlo, Consolas, monospace';
    c.textAlign = 'left';
    c.fillText('Pontryagin switching function phi_2(t)', padL, 15);

    if (!activeSol || !activeSol.feasible || activeSol.samples.length < 2 || activeSol.T < 1e-8) {
      c.fillStyle = '#6b6b6b';
      c.font = '12px ui-monospace, Menlo, Consolas, monospace';
      c.fillText('Trivial trajectory (T = 0)', padL + 8, padT + 20);
      c.restore();
      return;
    }

    var T = activeSol.T;
    var samps = activeSol.samples;
    var yMax = 0.25;
    for (var i = 0; i < samps.length; i++) {
      var ap = Math.abs(samps[i].phi);
      if (ap > yMax) yMax = ap;
    }
    yMax = yMax * 1.18;

    var sx = function (tv) { return padL + (tv / T) * pw; };
    var sy = function (pv) { return padT + 0.5 * ph - (pv / yMax) * (0.46 * ph); };
    var y0 = sy(0.0);

    c.strokeStyle = '#e2ddd0';
    c.lineWidth = 1.0;
    c.strokeRect(padL, padT, pw, ph);

    // Zero crossing axis
    c.strokeStyle = '#8b8578';
    c.lineWidth = 1.2;
    c.beginPath();
    c.moveTo(padL, y0);
    c.lineTo(padL + pw, y0);
    c.stroke();

    // Vertical switch lines
    c.save();
    c.strokeStyle = '#b9b2a2';
    c.lineWidth = 1.0;
    c.setLineDash([4, 3]);
    for (var si = 0; si < activeSol.switches.length; si++) {
      var swx = sx(activeSol.switches[si].t);
      c.beginPath();
      c.moveTo(swx, padT);
      c.lineTo(swx, padT + ph);
      c.stroke();
    }
    c.restore();

    // Shaded positive (orange) / negative (teal) lobes
    c.save();
    c.beginPath();
    c.rect(padL, padT, pw, ph);
    c.clip();
    for (var k = 1; k < samps.length; k++) {
      var xA = sx(samps[k - 1].t), xB = sx(samps[k].t);
      var yA = sy(samps[k - 1].phi), yB = sy(samps[k].phi);
      var mid = 0.5 * (samps[k - 1].phi + samps[k].phi);
      if (Math.abs(mid) > 1e-6) {
        c.fillStyle = mid > 0 ? 'rgba(200, 83, 20, 0.14)' : 'rgba(14, 124, 123, 0.14)';
        c.beginPath();
        c.moveTo(xA, y0);
        c.lineTo(xA, yA);
        c.lineTo(xB, yB);
        c.lineTo(xB, y0);
        c.closePath();
        c.fill();
      }
    }

    // Curve colored by active control mode
    c.lineWidth = 2.4;
    for (var j = 1; j < samps.length; j++) {
      c.strokeStyle = modeColor(samps[j].mode);
      c.beginPath();
      c.moveTo(sx(samps[j - 1].t), sy(samps[j - 1].phi));
      c.lineTo(sx(samps[j].t), sy(samps[j].phi));
      c.stroke();
    }

    // Highlight exact zero crossings at switch times
    for (var swi = 0; swi < activeSol.switches.length; swi++) {
      var cx = sx(activeSol.switches[swi].t);
      c.fillStyle = '#faf8f2';
      c.strokeStyle = '#1c1c1c';
      c.lineWidth = 2.0;
      c.beginPath();
      c.arc(cx, y0, 4.2, 0, TAU);
      c.fill();
      c.stroke();
    }
    c.restore();

    // Scrub cursor
    var tx = sx(Math.max(0.0, Math.min(T, animT)));
    c.strokeStyle = '#1c1c1c';
    c.lineWidth = 1.4;
    c.beginPath();
    c.moveTo(tx, padT);
    c.lineTo(tx, padT + ph);
    c.stroke();

    // Axis ticks
    c.fillStyle = '#555555';
    c.font = '11px ui-monospace, Menlo, Consolas, monospace';
    c.textAlign = 'right';
    c.textBaseline = 'middle';
    c.fillText('+' + yMax.toFixed(2), padL - 5, padT + 6);
    c.fillText('0', padL - 5, y0);
    c.fillText('-' + yMax.toFixed(2), padL - 5, padT + ph - 6);
    c.textBaseline = 'top';
    c.textAlign = 'left';
    c.fillText('0', padL, padT + ph + 6);
    c.textAlign = 'center';
    c.fillText('time t (drift units)', padL + 0.5 * pw, padT + ph + 6);
    c.textAlign = 'right';
    c.fillText(T.toFixed(2), padL + pw, padT + ph + 6);

    c.restore();
  }

  function render() {
    renderMainCanvas();
    renderControlChart();
    renderPhiChart();
  }

  function scrubChart(el, e) {
    if (!activeSol || !activeSol.feasible || activeSol.T < 1e-8) return;
    var pt = (e.touches && e.touches.length) ? e.touches[0] : e;
    var rect = el.getBoundingClientRect();
    var padL = 48, padR = 14;
    var pw = Math.max(1, rect.width - padL - padR);
    var frac = Math.max(0.0, Math.min(1.0, (pt.clientX - rect.left - padL) / pw));
    playing = false;
    $('play-btn').textContent = 'Play';
    animT = frac * activeSol.T;
    render();
  }

  // CSV export with # frame: header and t,x,y,z,u,phi_switch,arc_index,mode columns.
  function buildCsv() {
    if (!activeSol || !activeSol.feasible || !activeSol.samples.length) return null;
    var p = getParams();
    var frameDesc = 'unit sphere S^2 Cartesian coordinates (x, y, z) = R(t) e3 of the left-invariant SO(3) attitude trajectory dR/dt = R(f1 + u f2) starting at R(0) = I_3, with drift-unit time t, bang-bang/singular control u in {-M, 0, +M}, Casimir-normalized Pontryagin switching function phi_switch = phi_2(t), 0-based arc_index, and arc mode (B+, B-, S)';
    var lines = [];
    lines.push('# source: dubinspaths.com/so3-time-optimal.html');
    lines.push('# title: Time-optimal bang-bang synthesis on SO(3)');
    lines.push('# frame: ' + frameDesc);
    lines.push('# reference: U. Boscain and Y. Chitour, "Time-Optimal Synthesis for Left-Invariant Control Systems on SO(3)," SIAM Journal on Control and Optimization, vol. 44, no. 1, pp. 111-139, 2005. doi:10.1137/S0363012904441532');
    lines.push('# parameters: preset=' + p.preset + ', M=' + p.M.toFixed(3) +
      ', alpha_rad=' + activeSol.bounds.alpha.toFixed(6) +
      ', goal_beta_deg=' + p.beta + ', goal_lam_deg=' + p.lam + ', goal_psi_deg=' + p.psi +
      ', word="' + activeSol.word + '", T=' + activeSol.T.toFixed(6) +
      ', tau=' + activeSol.tauTotal.toFixed(6) + ', frame_error=' + activeSol.frameError.toExponential(2));
    lines.push('t,x,y,z,u,phi_switch,arc_index,mode');

    var arr = activeSol.samples;
    for (var i = 0; i < arr.length; i++) {
      var q = arr[i];
      lines.push([
        q.t.toFixed(6),
        q.x[0].toFixed(8),
        q.x[1].toFixed(8),
        q.x[2].toFixed(8),
        q.u.toFixed(6),
        q.phi.toFixed(6),
        String(q.arcIndex),
        q.mode
      ].join(','));
    }

    return {
      csv: lines.join('\n') + '\n',
      filename: 'so3-time-optimal.csv',
      rows: arr.length,
      frame: frameDesc
    };
  }

  function downloadCsv() {
    var data = buildCsv();
    if (!data) return false;
    var blob = new Blob([data.csv], { type: 'text/csv;charset=utf-8' });
    var url = URL.createObjectURL(blob);
    var a = document.createElement('a');
    a.href = url;
    a.download = data.filename;
    a.style.display = 'none';
    document.body.appendChild(a);
    a.click();
    document.body.removeChild(a);
    setTimeout(function () { URL.revokeObjectURL(url); }, 4000);
    return true;
  }

  function tick(now) {
    if (lastFrameMs === null) lastFrameMs = now;
    var dt = Math.min(0.08, (now - lastFrameMs) / 1000.0);
    lastFrameMs = now;

    if (playing && activeSol && activeSol.feasible && activeSol.T > 1e-8 && !dragCam && !scrubbing) {
      var speed = Math.max(0.5, activeSol.T / 5.0);
      if (holdTimer > 0.0) {
        holdTimer -= dt;
        if (holdTimer <= 0.0) {
          animT = 0.0;
          render();
        }
      } else {
        animT += speed * dt;
        if (animT >= activeSol.T) {
          animT = activeSol.T;
          holdTimer = 0.9;
        }
        render();
      }
    }
    requestAnimationFrame(tick);
  }

  // 3D sphere drag rotation
  canvas.addEventListener('pointerdown', function (e) {
    dragCam = { x: e.clientX, y: e.clientY };
    if (canvas.setPointerCapture) canvas.setPointerCapture(e.pointerId);
  });
  canvas.addEventListener('pointermove', function (e) {
    if (!dragCam) return;
    yaw -= (e.clientX - dragCam.x) * 0.0095;
    pitch = Math.max(-1.45, Math.min(1.45, pitch + (e.clientY - dragCam.y) * 0.0095));
    dragCam = { x: e.clientX, y: e.clientY };
    renderMainCanvas();
  });
  canvas.addEventListener('pointerup', function () { dragCam = null; });
  canvas.addEventListener('pointercancel', function () { dragCam = null; });

  // Companion chart scrubbing
  chartU.addEventListener('mousedown', function (e) { scrubbing = 'u'; scrubChart(chartU, e); });
  chartPhi.addEventListener('mousedown', function (e) { scrubbing = 'phi'; scrubChart(chartPhi, e); });
  window.addEventListener('mousemove', function (e) {
    if (scrubbing === 'u') scrubChart(chartU, e);
    else if (scrubbing === 'phi') scrubChart(chartPhi, e);
  });
  window.addEventListener('mouseup', function () { scrubbing = null; });
  chartU.addEventListener('touchstart', function (e) { scrubbing = 'u'; scrubChart(chartU, e); }, { passive: true });
  chartPhi.addEventListener('touchstart', function (e) { scrubbing = 'phi'; scrubChart(chartPhi, e); }, { passive: true });
  window.addEventListener('touchmove', function (e) {
    if (scrubbing === 'u') scrubChart(chartU, e);
    else if (scrubbing === 'phi') scrubChart(chartPhi, e);
  }, { passive: true });
  window.addEventListener('touchend', function () { scrubbing = null; });

  // Controls
  $('preset').addEventListener('change', function () {
    applyPreset($('preset').value);
  });

  var sliderIds = ['authority-m', 'goal-beta', 'goal-lam', 'goal-psi'];
  for (var si = 0; si < sliderIds.length; si++) {
    $(sliderIds[si]).addEventListener('input', replan);
  }
  $('show-base3').addEventListener('change', render);
  $('show-frame').addEventListener('change', render);

  $('play-btn').addEventListener('click', function () {
    playing = !playing;
    $('play-btn').textContent = playing ? 'Pause' : 'Play';
    if (playing && activeSol && activeSol.feasible && animT >= activeSol.T - 0.01) {
      animT = 0.0;
      holdTimer = 0.0;
    }
    lastFrameMs = null;
  });

  $('reset-btn').addEventListener('click', function () {
    $('show-base3').checked = true;
    $('show-frame').checked = false;
    playing = true;
    $('play-btn').textContent = 'Pause';
    applyPreset('high-auth-3arc');
  });

  var csvBtn = $('export-csv-btn');
  if (csvBtn) {
    var csvTimer = 0;
    csvBtn.addEventListener('click', function () {
      var ok = downloadCsv();
      if (csvTimer) clearTimeout(csvTimer);
      csvBtn.textContent = ok ? 'CSV downloaded' : 'No path to export';
      csvTimer = setTimeout(function () { csvBtn.textContent = 'Download CSV'; }, 2000);
    });
  }

  window.addEventListener('resize', render);

  // Hook DubinsExport CSV methods
  function hookExportCsv() {
    if (window.DubinsExport && !window.DubinsExport._so3toHooked) {
      window.DubinsExport._so3toHooked = true;
      window.DubinsExport.buildCsv = buildCsv;
      window.DubinsExport.downloadCsv = downloadCsv;
    }
  }
  window.addEventListener('load', function () { setTimeout(hookExportCsv, 80); });

  // Register camera with share & accessibility frameworks
  (window.__dubinsShareProviders = window.__dubinsShareProviders || []).push({
    get: function () { return { cam: [yaw, pitch] }; },
    set: function (s, params) {
      var raw = params ? params.get('cam') : s.cam;
      if (typeof raw === 'string' && raw) {
        var nums = raw.split(',').map(parseFloat);
        if (nums.length >= 2 && nums.every(Number.isFinite)) {
          yaw = nums[0];
          pitch = Math.max(-1.45, Math.min(1.45, nums[1]));
          renderMainCanvas();
        }
      }
    }
  });
  if (window.DubinsShare && window.DubinsShare.sync) window.DubinsShare.sync();

  (window.__dubinsA11yCameras = window.__dubinsA11yCameras || []).push({
    canvas: canvas,
    rotate: function (dAz, dEl) {
      yaw -= dAz;
      pitch = Math.max(-1.45, Math.min(1.45, pitch + dEl));
      renderMainCanvas();
    }
  });
  if (window.DubinsA11y && window.DubinsA11y.flush) window.DubinsA11y.flush();

  window.__SO3_TIME_OPTIMAL_STATE__ = function () {
    return {
      params: getParams(),
      solution: activeSol,
      animT: animT,
      cam: { yaw: yaw, pitch: pitch }
    };
  };
  window.SO3TimeOptimalApp = {
    buildCsv: buildCsv,
    downloadCsv: downloadCsv,
    replan: replan,
    applyPreset: applyPreset
  };

  applyPreset('high-auth-3arc');
  requestAnimationFrame(tick);
})();
