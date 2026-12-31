// Interactive 3D visualization and curvature/roll profile plots for
// open-loop 3D steerable needle motion planning (RCS / RCS*).
// Pure ASCII only.

(function () {
  'use strict';

  var $ = function (id) { return document.getElementById(id); };
  var css = function (name) {
    return getComputedStyle(document.documentElement).getPropertyValue(name).trim();
  };

  var DEFAULT_PRESET = 'weave';
  var DEFAULT_MODE = 'duty-rcs-star';
  var cam = { az: -0.45, el: 0.58, zoom: 1.0 };
  var state = null;
  var pending = false;

  var viewCanvas = $('canvas');
  var profCanvas = $('profile');

  var SLIDERS = [
    { id: 'rmin', digits: 0, unit: ' mm' },
    { id: 'tau', digits: 1, unit: ' mm' },
    { id: 'clear', digits: 1, unit: ' mm' },
    { id: 'gx', digits: 0, unit: ' mm' },
    { id: 'gy', digits: 0, unit: ' mm' },
    { id: 'gz', digits: 0, unit: ' mm' }
  ];

  function setupCanvas(canvas, aspect) {
    var rect = canvas.getBoundingClientRect();
    var w = Math.max(200, rect.width);
    var h = w * aspect;
    var dpr = window.devicePixelRatio || 1;
    canvas.width = Math.round(w * dpr);
    canvas.height = Math.round(h * dpr);
    var ctx = canvas.getContext('2d');
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, w, h);
    return { ctx: ctx, w: w, h: h };
  }

  function strokePolyline(ctx, pts, color, width, dash) {
    if (pts.length < 2) return;
    ctx.strokeStyle = color;
    ctx.lineWidth = width;
    ctx.setLineDash(dash || []);
    ctx.beginPath();
    ctx.moveTo(pts[0][0], pts[0][1]);
    for (var i = 1; i < pts.length; i++) ctx.lineTo(pts[i][0], pts[i][1]);
    ctx.stroke();
    ctx.setLineDash([]);
  }

  function drawArrow2D(ctx, base, tip, color, width) {
    var dx = tip[0] - base[0];
    var dy = tip[1] - base[1];
    var len = Math.hypot(dx, dy);
    if (len < 2) return;
    var ang = Math.atan2(dy, dx);
    var head = Math.min(9, len * 0.35);
    strokePolyline(ctx, [base, tip], color, width);
    strokePolyline(ctx, [
      [tip[0] - head * Math.cos(ang - 0.45), tip[1] - head * Math.sin(ang - 0.45)],
      tip,
      [tip[0] - head * Math.cos(ang + 0.45), tip[1] - head * Math.sin(ang + 0.45)]
    ], color, width);
  }

  function updateLabels() {
    for (var i = 0; i < SLIDERS.length; i++) {
      var s = SLIDERS[i];
      var el = $(s.id);
      var out = $(s.id + '-val');
      if (el && out) {
        out.textContent = parseFloat(el.value).toFixed(s.digits) + s.unit;
      }
    }
  }

  function applyPreset(key) {
    var p = SteerableNeedles.PRESETS[key];
    if (!p) return;
    $('rmin').value = String(p.rMin);
    $('tau').value = String(p.tau);
    $('clear').value = String(p.clearancePad);
    $('gx').value = String(p.goal[0]);
    $('gy').value = String(p.goal[1]);
    $('gz').value = String(p.goal[2]);
    cam = { az: p.cam.az, el: p.cam.el, zoom: p.cam.zoom };
    updateLabels();
  }

  function readParams() {
    updateLabels();
    var presetKey = $('preset').value;
    var preset = SteerableNeedles.PRESETS[presetKey] || SteerableNeedles.PRESETS[DEFAULT_PRESET];
    var mode = $('mode').value;
    var compareEl = $('show-compare');
    if (compareEl) {
      compareEl.disabled = (mode === 'fixed-kappa');
    }
    return {
      presetKey: presetKey,
      startPose: SteerableNeedles.makeStartPose([0, 0, 0], [1, 0, 0]),
      goal: [
        parseFloat($('gx').value),
        parseFloat($('gy').value),
        parseFloat($('gz').value)
      ],
      obstacles: preset.obstacles,
      rMin: parseFloat($('rmin').value),
      tau: parseFloat($('tau').value),
      clearancePad: parseFloat($('clear').value),
      maxLen: preset.maxLen,
      mode: mode,
      compareFixed: compareEl ? (compareEl.checked && mode !== 'fixed-kappa') : false,
      captureTree: $('show-tree').checked
    };
  }

  function modeLabel(mode) {
    if (mode === 'duty-rcs-star') return 'RCS* duty-cycled (min length)';
    if (mode === 'duty-clearance') return 'RCS* duty-cycled (clearance)';
    if (mode === 'duty-rcs') return 'RCS duty-cycled (first feasible)';
    return 'RCS* fixed curvature (k = k_max)';
  }

  function updateReadout(st) {
    var p = st.primary;
    var c = st.comparison;
    var lines = ['mode: ' + modeLabel(st.mode)];
    lines.push('r_min: ' + st.rMin.toFixed(0) + ' mm (k_max ' + (1 / st.rMin).toFixed(4) + ')');

    if (!p.ok) {
      lines.push('status: infeasible');
      lines.push('detail: ' + p.reason);
      lines.push('search: ' + p.expanded + ' nodes, ' + p.timeMs.toFixed(1) + ' ms');
    } else {
      lines.push('length L: ' + p.length.toFixed(2) + ' mm (' + p.segments.length + ' arcs)');
      lines.push('target err: ' + p.goalErr.toFixed(3) + ' / ' + st.tau.toFixed(1) + ' mm');
      var clTxt = Number.isFinite(p.minClearance) ? p.minClearance.toFixed(2) : 'inf';
      lines.push('clearance: ' + clTxt + ' (>= ' + st.clearancePad.toFixed(1) + ') mm');
      lines.push('max kappa: ' + p.maxCurvature.toFixed(4) + ' /mm');
      lines.push('ortho err: ' + p.maxOrthoErr.toExponential(1));
      lines.push('search: ' + p.expanded + ' nodes, ' + p.timeMs.toFixed(1) + ' ms');
    }

    if (c) {
      if (c.ok) {
        var diffTxt = '';
        if (p.ok) {
          var dl = c.length - p.length;
          diffTxt = ' (' + (dl >= 0 ? '+' : '') + dl.toFixed(2) + ')';
        }
        lines.push('fixed k_max: ' + c.length.toFixed(2) + ' mm' + diffTxt);
      } else {
        lines.push('fixed k_max: no valid path');
      }
    }
    $('readout').textContent = lines.join('\n');
  }

  function draw3D(st) {
    var setup = setupCanvas(viewCanvas, 0.8);
    var ctx = setup.ctx, w = setup.w, h = setup.h;
    if (!st) return;

    var showGround = $('show-ground').checked;
    var showTree = $('show-tree').checked;
    var showCompare = $('show-compare').checked && st.comparison && st.comparison.ok;

    // Collect bounding box points from start, goal, obstacles, and paths.
    var lo = [Infinity, Infinity, Infinity];
    var hi = [-Infinity, -Infinity, -Infinity];
    function includePt(p, pad) {
      var r = pad || 0;
      if (p[0] - r < lo[0]) lo[0] = p[0] - r;
      if (p[0] + r > hi[0]) hi[0] = p[0] + r;
      if (p[1] - r < lo[1]) lo[1] = p[1] - r;
      if (p[1] + r > hi[1]) hi[1] = p[1] + r;
      if (p[2] - r < lo[2]) lo[2] = p[2] - r;
      if (p[2] + r > hi[2]) hi[2] = p[2] + r;
    }

    includePt(st.startPose.p, 4);
    includePt(st.goal, Math.max(st.tau, 4));
    for (var oi = 0; oi < st.obstacles.length; oi++) {
      includePt(st.obstacles[oi].c, st.obstacles[oi].r + st.clearancePad);
    }
    if (st.primary.ok) {
      for (var i = 0; i < st.primary.samples.length; i++) includePt(st.primary.samples[i].p, 2);
    }
    if (showCompare) {
      for (var j = 0; j < st.comparison.samples.length; j++) includePt(st.comparison.samples[j].p, 2);
    }

    // Ensure comfortable non-degenerate bounds on all axes.
    for (var c = 0; c < 3; c++) {
      if (hi[c] - lo[c] < 24) {
        var m = 0.5 * (lo[c] + hi[c]);
        lo[c] = m - 12;
        hi[c] = m + 12;
      }
    }

    var mid = [0.5 * (lo[0] + hi[0]), 0.5 * (lo[1] + hi[1]), 0.5 * (lo[2] + hi[2])];
    var span = Math.max(Math.hypot(hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]), 20);
    var ca = Math.cos(cam.az), sa = Math.sin(cam.az);
    var ce = Math.cos(cam.el), se = Math.sin(cam.el);

    // Compute grid extents first so auto-fit keeps the grid + coordinate triad inside the viewport.
    var zFloor = lo[2];
    var raw = span / 6;
    var mag = Math.pow(10, Math.floor(Math.log10(raw)));
    var d = mag * (raw / mag < 2 ? 1 : raw / mag < 5 ? 2 : 5);
    var x0 = Math.floor((lo[0] - 0.1 * d) / d) * d;
    var x1 = Math.ceil((hi[0] + 0.1 * d) / d) * d;
    var y0 = Math.floor((lo[1] - 0.1 * d) / d) * d;
    var y1 = Math.ceil((hi[1] + 0.1 * d) / d) * d;

    var maxAbsX = 1e-4, maxAbsY = 1e-4;
    var corners = [
      [x0, y0, zFloor], [x1, y0, zFloor], [x0, y1, zFloor], [x1, y1, zFloor],
      [x0, y0, zFloor + d], [lo[0], lo[1], hi[2]], [hi[0], hi[1], hi[2]]
    ];
    for (var ci = 0; ci < corners.length; ci++) {
      var u0 = corners[ci][0] - mid[0];
      var v0 = corners[ci][1] - mid[1];
      var t0 = corners[ci][2] - mid[2];
      var xr0 = u0 * ca - v0 * sa;
      var yr0 = u0 * sa + v0 * ca;
      var yp0 = t0 * ce + yr0 * se;
      if (Math.abs(xr0) > maxAbsX) maxAbsX = Math.abs(xr0);
      if (Math.abs(yp0) > maxAbsY) maxAbsY = Math.abs(yp0);
    }
    var fitScale = Math.min((w * 0.43) / maxAbsX, (h * 0.41) / maxAbsY);
    var scale = cam.zoom * Math.min(fitScale, 0.88 * Math.min(w, h / 0.8) / span);

    function proj(x, y, z) {
      var u = x - mid[0], v = y - mid[1], t = z - mid[2];
      var xr = u * ca - v * sa;
      var yr = u * sa + v * ca;
      return [w * 0.5 + scale * xr, h * 0.53 - scale * (t * ce + yr * se)];
    }
    function depthOf(p) {
      var u = p[0] - mid[0], v = p[1] - mid[1], t = p[2] - mid[2];
      var yr = u * sa + v * ca;
      return yr * ce - t * se;
    }
    function pt(p) { return proj(p[0], p[1], p[2]); }

    var colBorder = css('--panel-border');
    var colFaint = css('--ink-faint');
    var colInk = css('--ink');
    var colAccent = css('--accent');
    var colBlue = css('--accent2');
    var colOk = css('--ok');

    // Ground grid at zFloor = lo[2].

    for (var gx = x0; gx <= x1 + 0.01 * d; gx += d) {
      strokePolyline(ctx, [proj(gx, y0, zFloor), proj(gx, y1, zFloor)], colBorder, 1);
    }
    for (var gy = y0; gy <= y1 + 0.01 * d; gy += d) {
      strokePolyline(ctx, [proj(x0, gy, zFloor), proj(x1, gy, zFloor)], colBorder, 1);
    }

    // Coordinate triad at grid corner.
    ctx.font = '13px serif';
    ctx.fillStyle = colFaint;
    var axes = [['x', [d, 0, 0]], ['y', [0, d, 0]], ['z', [0, 0, d]]];
    for (var ai = 0; ai < axes.length; ai++) {
      var a0 = proj(x0, y0, zFloor);
      var a1 = proj(x0 + axes[ai][1][0], y0 + axes[ai][1][1], zFloor + axes[ai][1][2]);
      strokePolyline(ctx, [a0, a1], colInk, 1.4);
      ctx.fillText(axes[ai][0], a1[0] + 4, a1[1] - 3);
    }
    ctx.fillText('grid ' + Number(d.toPrecision(2)) + ' mm', 10, h - 10);

    // Subtle ground shadows for obstacles.
    if (showGround) {
      for (var si = 0; si < st.obstacles.length; si++) {
        var obs = st.obstacles[si];
        var shCenter = proj(obs.c[0], obs.c[1], zFloor);
        var rx = obs.r * scale;
        var ry = Math.max(2, obs.r * scale * Math.abs(se));
        ctx.fillStyle = 'rgba(130, 50, 45, 0.10)';
        ctx.beginPath();
        ctx.ellipse(shCenter[0], shCenter[1], rx, ry, 0, 0, 2 * Math.PI);
        ctx.fill();
      }
    }

    // Optional RCS/RCS* search tree branches.
    if (showTree && st.primary.treeEdges && st.primary.treeEdges.length > 0) {
      ctx.strokeStyle = 'rgba(11, 83, 148, 0.24)';
      ctx.lineWidth = 1.0;
      ctx.beginPath();
      for (var ti = 0; ti < st.primary.treeEdges.length; ti++) {
        var e = st.primary.treeEdges[ti];
        var p0 = pt(e[0]), pm = pt(e[1]), p1 = pt(e[2]);
        ctx.moveTo(p0[0], p0[1]);
        ctx.lineTo(pm[0], pm[1]);
        ctx.lineTo(p1[0], p1[1]);
      }
      ctx.stroke();
    }

    // Ground projection and drop lines of primary needle path.
    if (showGround && st.primary.ok) {
      var gPts = st.primary.samples.map(function (s) {
        return proj(s.p[0], s.p[1], zFloor);
      });
      strokePolyline(ctx, gPts, colFaint, 1.2, [4, 3]);
      var stride = Math.max(1, Math.floor(st.primary.samples.length / 18));
      for (var di = 0; di < st.primary.samples.length; di += stride) {
        var sp = st.primary.samples[di].p;
        strokePolyline(ctx, [pt(sp), proj(sp[0], sp[1], zFloor)], colBorder, 0.9);
      }
    }

    // Draw semi-transparent 3D spherical obstacles sorted back-to-front.
    var sortedObs = st.obstacles.map(function (o) {
      return { o: o, z: depthOf(o.c) };
    }).sort(function (a, b) { return b.z - a.z; });

    for (var k = 0; k < sortedObs.length; k++) {
      var ob = sortedObs[k].o;
      var sc = pt(ob.c);
      var radPx = Math.max(4, ob.r * scale);
      var padPx = Math.max(radPx, (ob.r + st.clearancePad) * scale);

      // Clearance margin halo.
      if (st.clearancePad > 0.05) {
        ctx.strokeStyle = 'rgba(165, 55, 45, 0.35)';
        ctx.lineWidth = 1.0;
        ctx.setLineDash([3, 3]);
        ctx.beginPath();
        ctx.arc(sc[0], sc[1], padPx, 0, 2 * Math.PI);
        ctx.stroke();
        ctx.setLineDash([]);
      }

      // Shaded semi-transparent anatomical sphere.
      var grad = ctx.createRadialGradient(
        sc[0] - 0.3 * radPx, sc[1] - 0.3 * radPx, 0.1 * radPx,
        sc[0], sc[1], radPx
      );
      grad.addColorStop(0, 'rgba(218, 118, 102, 0.62)');
      grad.addColorStop(0.7, 'rgba(176, 62, 52, 0.44)');
      grad.addColorStop(1, 'rgba(128, 36, 30, 0.52)');
      ctx.fillStyle = grad;
      ctx.beginPath();
      ctx.arc(sc[0], sc[1], radPx, 0, 2 * Math.PI);
      ctx.fill();
      ctx.strokeStyle = 'rgba(128, 36, 30, 0.65)';
      ctx.lineWidth = 1.2;
      ctx.stroke();
    }

    // Optional fixed-curvature comparison path (dashed gray).
    if (showCompare) {
      var cmpPts = st.comparison.samples.map(function (s) { return pt(s.p); });
      strokePolyline(ctx, cmpPts, '#6c6860', 2.0, [6, 4]);
    }

    // Primary optimal needle path (bold orange).
    if (st.primary.ok) {
      var mainPts = st.primary.samples.map(function (s) { return pt(s.p); });
      strokePolyline(ctx, mainPts, colAccent, 3.0);

      // Mark primitive transition knots along the path.
      var curPose = st.startPose;
      ctx.fillStyle = '#faf8f2';
      ctx.strokeStyle = colAccent;
      ctx.lineWidth = 1.6;
      for (var si2 = 0; si2 < st.primary.primitives.length - 1; si2++) {
        curPose = SteerableNeedles.propagatePrimitive(curPose, st.primary.primitives[si2]);
        var kp = pt(curPose.p);
        ctx.beginPath();
        ctx.arc(kp[0], kp[1], 3.0, 0, 2 * Math.PI);
        ctx.fill();
        ctx.stroke();
      }
    }

    // Entry pose marker and initial tangent arrow.
    var sBase = pt(st.startPose.p);
    var arrowLen = 0.14 * span;
    var sTip = proj(
      st.startPose.p[0] + arrowLen * st.startPose.ez[0],
      st.startPose.p[1] + arrowLen * st.startPose.ez[1],
      st.startPose.p[2] + arrowLen * st.startPose.ez[2]
    );
    drawArrow2D(ctx, sBase, sTip, colBlue, 2.5);
    ctx.fillStyle = colBlue;
    ctx.beginPath();
    ctx.arc(sBase[0], sBase[1], 4.2, 0, 2 * Math.PI);
    ctx.fill();
    ctx.font = '13px serif';
    ctx.fillText('entry', sBase[0] - 8, sBase[1] + 17);

    // Target point and tolerance sphere.
    var gPt = pt(st.goal);
    var tauPx = Math.max(5.5, st.tau * scale);
    ctx.fillStyle = 'rgba(46, 107, 48, 0.22)';
    ctx.strokeStyle = colOk;
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    ctx.arc(gPt[0], gPt[1], tauPx, 0, 2 * Math.PI);
    ctx.fill();
    ctx.stroke();
    ctx.fillStyle = colOk;
    ctx.beginPath();
    ctx.arc(gPt[0], gPt[1], 3.4, 0, 2 * Math.PI);
    ctx.fill();
    ctx.fillText('target', gPt[0] + tauPx + 4, gPt[1] + 4);

    // Compact legend at top-left.
    ctx.font = '12px serif';
    var lx = 10, ly = 16;
    strokePolyline(ctx, [[lx, ly], [lx + 18, ly]], colAccent, 2.8);
    ctx.fillStyle = colInk;
    ctx.fillText('needle path', lx + 23, ly + 4);
    if (showCompare) {
      ly += 16;
      strokePolyline(ctx, [[lx, ly], [lx + 18, ly]], '#6c6860', 2.0, [5, 3]);
      ctx.fillStyle = colFaint;
      ctx.fillText('fixed k_max', lx + 23, ly + 4);
    }
    if (!st.primary.ok) {
      ctx.fillStyle = '#9b2b20';
      ctx.font = '600 13px serif';
      ctx.fillText('No feasible plan: ' + st.primary.reason, 10, ly + 22);
    }
  }

  function drawStepPanel(ctx, box, segments, yGetter, yMin, yMax, color, title, xLabel, refSegments, refGetter, ceilingVal) {
    var xMax = segments.length ? Math.max(segments[segments.length - 1].s1, 1e-6) : 1;
    if (refSegments && refSegments.length) {
      xMax = Math.max(xMax, refSegments[refSegments.length - 1].s1);
    }
    var X = function (x) { return box.x + box.w * (x / xMax); };
    var Y = function (y) { return box.y + box.h * (1 - (y - yMin) / (yMax - yMin)); };

    ctx.strokeStyle = css('--panel-border');
    ctx.lineWidth = 1;
    ctx.strokeRect(box.x, box.y, box.w, box.h);

    // Optional horizontal zero line or ceiling line.
    if (yMin < 0 && yMax > 0) {
      strokePolyline(ctx, [[box.x, Y(0)], [box.x + box.w, Y(0)]], css('--panel-border'), 1, [3, 3]);
    }
    if (ceilingVal !== null && ceilingVal !== undefined) {
      strokePolyline(ctx, [[box.x, Y(ceilingVal)], [box.x + box.w, Y(ceilingVal)]], '#9b2b20', 1.1, [4, 3]);
      ctx.fillStyle = '#9b2b20';
      ctx.font = '11px serif';
      ctx.textAlign = 'right';
      ctx.fillText('k_max', box.x + box.w - 4, Y(ceilingVal) - 3);
    }

    function drawPiecewise(segs, getter, col, width, dash) {
      if (!segs || !segs.length) return;
      var pts = [];
      for (var i = 0; i < segs.length; i++) {
        var val = getter(segs[i]);
        pts.push([X(segs[i].s0), Y(val)]);
        pts.push([X(segs[i].s1), Y(val)]);
      }
      strokePolyline(ctx, pts, col, width, dash);
    }

    if (refSegments && refGetter) {
      drawPiecewise(refSegments, refGetter, '#7f7b72', 1.5, [4, 3]);
    }
    drawPiecewise(segments, yGetter, color, 2.2, null);

    ctx.fillStyle = css('--ink-faint');
    ctx.font = box.w < 300 ? '11px serif' : '12.5px serif';
    ctx.textAlign = 'left';
    ctx.fillText(title, box.x + 2, box.y - 5);
    ctx.textAlign = 'right';
    ctx.fillText(yMax >= 1 ? yMax.toFixed(0) : yMax.toFixed(3), box.x - 5, Y(yMax) + 4);
    ctx.fillText(yMin >= 1 || yMin <= -1 ? yMin.toFixed(0) : yMin.toFixed(3), box.x - 5, Y(yMin) + 4);
    ctx.fillText(xLabel, box.x + box.w, box.y + box.h + 13);
    ctx.textAlign = 'left';
  }

  function drawProfile(st) {
    var setup = setupCanvas(profCanvas, 0.56);
    var ctx = setup.ctx, w = setup.w, h = setup.h;
    if (!st || !st.primary.ok) {
      ctx.fillStyle = css('--ink-faint');
      ctx.font = '13px serif';
      ctx.fillText('No feasible trajectory to plot.', 14, 28);
      return;
    }

    var xLeft = 48;
    var width = w - xLeft - 10;
    var height = h / 2 - 36;
    var segs = st.primary.segments;
    var cmpSegs = (st.comparison && st.comparison.ok && $('show-compare').checked) ? st.comparison.segments : null;
    var kMax = 1.0 / st.rMin;

    var kTitle = cmpSegs
      ? 'curvature kappa(s) [1/mm] (dashed: fixed k_max)'
      : 'curvature kappa(s) [1/mm]';

    drawStepPanel(
      ctx,
      { x: xLeft, y: 18, w: width, h: height },
      segs,
      function (sg) { return sg.kappa; },
      0,
      kMax * 1.32,
      css('--accent'),
      kTitle,
      'insertion arc length s (0 to ' + st.primary.length.toFixed(1) + ' mm)',
      cmpSegs,
      function (sg) { return sg.kappa; },
      kMax
    );

    drawStepPanel(
      ctx,
      { x: xLeft, y: h / 2 + 16, w: width, h: height },
      segs,
      function (sg) { return sg.cumTheta * 180 / Math.PI; },
      -185,
      185,
      css('--accent2'),
      'axial bevel roll angle theta(s) [deg]',
      'insertion arc length s (0 to ' + st.primary.length.toFixed(1) + ' mm)',
      cmpSegs,
      function (sg) { return sg.cumTheta * 180 / Math.PI; },
      null
    );
  }

  function solveAndDraw() {
    var params = readParams();
    state = SteerableNeedles.solve(params);
    updateReadout(state);
    draw3D(state);
    drawProfile(state);
  }

  function schedule() {
    if (pending) return;
    pending = true;
    requestAnimationFrame(function () {
      pending = false;
      solveAndDraw();
    });
  }

  // Event bindings.
  $('preset').addEventListener('change', function () {
    applyPreset($('preset').value);
    solveAndDraw();
  });
  $('mode').addEventListener('change', solveAndDraw);
  $('show-compare').addEventListener('change', solveAndDraw);
  $('show-tree').addEventListener('change', solveAndDraw);
  $('show-ground').addEventListener('change', function () {
    if (state) draw3D(state);
  });

  for (var i = 0; i < SLIDERS.length; i++) {
    var el = $(SLIDERS[i].id);
    if (el) el.addEventListener('input', schedule);
  }

  $('view-3d').addEventListener('click', function () {
    var p = SteerableNeedles.PRESETS[$('preset').value] || SteerableNeedles.PRESETS[DEFAULT_PRESET];
    cam = { az: p.cam.az, el: p.cam.el, zoom: p.cam.zoom };
    if (state) draw3D(state);
  });
  $('view-top').addEventListener('click', function () {
    cam.az = 0; cam.el = Math.PI / 2;
    if (state) draw3D(state);
  });
  $('view-side').addEventListener('click', function () {
    cam.az = 0; cam.el = 0;
    if (state) draw3D(state);
  });
  $('reset-btn').addEventListener('click', function () {
    $('preset').value = DEFAULT_PRESET;
    $('mode').value = DEFAULT_MODE;
    $('show-compare').checked = true;
    $('show-tree').checked = false;
    $('show-ground').checked = true;
    applyPreset(DEFAULT_PRESET);
    solveAndDraw();
  });

  // Pointer orbit and wheel zoom on 3D canvas.
  var dragLast = null;
  viewCanvas.addEventListener('pointerdown', function (e) {
    dragLast = [e.clientX, e.clientY];
    viewCanvas.setPointerCapture(e.pointerId);
  });
  viewCanvas.addEventListener('pointermove', function (e) {
    if (!dragLast) return;
    cam.az += (e.clientX - dragLast[0]) * 0.008;
    cam.el = Math.max(-0.25, Math.min(Math.PI / 2, cam.el + (e.clientY - dragLast[1]) * 0.008));
    dragLast = [e.clientX, e.clientY];
    if (state) draw3D(state);
  });
  viewCanvas.addEventListener('pointerup', function () { dragLast = null; });
  viewCanvas.addEventListener('pointercancel', function () { dragLast = null; });
  viewCanvas.addEventListener('wheel', function (e) {
    e.preventDefault();
    cam.zoom = Math.max(0.35, Math.min(3.5, cam.zoom * Math.exp(-e.deltaY * 0.001)));
    if (state) draw3D(state);
  }, { passive: false });

  window.addEventListener('resize', function () {
    if (state) {
      draw3D(state);
      drawProfile(state);
    }
  });

  // Expose state for verification.
  window.__steerableNeedleState = function () { return state; };

  applyPreset(DEFAULT_PRESET);
  solveAndDraw();

  (window.__dubinsShareProviders = window.__dubinsShareProviders || []).push({
    get: function () { return { cam: [cam.az, cam.el, cam.zoom] }; },
    set: function (p, params) {
      var raw = params ? params.get('cam') : p.cam;
      if (typeof raw !== 'string' || !raw) return;
      var a = raw.split(',').map(parseFloat);
      if (a.length >= 2 && a.every(Number.isFinite)) {
        cam.az = a[0];
        cam.el = Math.max(-0.25, Math.min(Math.PI / 2, a[1]));
        if (a.length >= 3) cam.zoom = Math.max(0.35, Math.min(3.5, a[2]));
        if (state) draw3D(state);
      }
    }
  });
  if (window.DubinsShare && window.DubinsShare.sync) window.DubinsShare.sync();

  (window.__dubinsA11yCameras = window.__dubinsA11yCameras || []).push({
    canvas: viewCanvas,
    rotate: function (dAz, dEl) {
      cam.az += dAz;
      cam.el = Math.max(-0.25, Math.min(Math.PI / 2, cam.el + dEl));
      if (state) draw3D(state);
    },
    zoom: function (factor) {
      cam.zoom = Math.max(0.35, Math.min(3.5, cam.zoom * factor));
      if (state) draw3D(state);
    }
  });
  if (window.DubinsA11y && window.DubinsA11y.flush) window.DubinsA11y.flush();
})();
