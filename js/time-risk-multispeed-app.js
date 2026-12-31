// Interactive visualizer for Time-Risk Optimal Multi-Speed Dubins Planning (T*-Lite).
// Based on J. P. Wilson, Z. Shen, S. Gupta, and T. A. Wettergren, Global Oceans 2020.
// Pure ASCII JavaScript.

(function () {
  'use strict';

  var TRM = window.TimeRiskMultispeed;
  var $ = function (id) { return document.getElementById(id); };
  var TAU = 2 * Math.PI;
  var RAD2DEG = 180 / Math.PI;

  var canvas = $('canvas');
  var ctx = canvas.getContext('2d');
  var chart = $('chart');
  var cCtx = chart.getContext('2d');

  // Offscreen risk heatmap canvas for smooth bilinear upscaling
  var heatCanvas = document.createElement('canvas');
  heatCanvas.width = TRM.GRID_N;
  heatCanvas.height = TRM.GRID_N;
  var heatCtx = heatCanvas.getContext('2d');

  // Speed tier colors (teal = slow tight turns, amber = medium, crimson = fast)
  var COLOR_LOW = '#0d8a72';
  var COLOR_MED = '#d97706';
  var COLOR_HIGH = '#c62828';
  var COLOR_MINTIME = '#0b5394';

  var currentPresetId = 'chicane';
  var startPose = { x: 2.8, y: 7.5, th: 0.0 };
  var goalPose = { x: 27.2, y: 22.5, th: 0.0 };
  var customPoses = false;

  var plan = null;
  var simTime = 0.0;
  var playing = true;
  var holdTimer = 0.0;
  var lastFrameMs = null;

  var dragMode = null; // 'start' | 'start-th' | 'goal' | 'goal-th'
  var scrubbingChart = false;
  var lastChartLayout = null;

  function speedColor(v) {
    if (v < 0.62) return COLOR_LOW;
    if (v < 0.87) return COLOR_MED;
    return COLOR_HIGH;
  }

  function speedLabel(v) {
    if (v < 0.62) return 'low';
    if (v < 0.87) return 'med';
    return 'high';
  }

  function isDarkMode() {
    var bg = getComputedStyle(document.documentElement).getPropertyValue('--bg').trim();
    var m = /^#([0-9a-f]{6})$/i.exec(bg);
    if (m) {
      var n = parseInt(m[1], 16);
      var lum = (0.299 * ((n >> 16) & 255) + 0.587 * ((n >> 8) & 255) + 0.114 * (n & 255)) / 255.0;
      return lum < 0.5;
    }
    return document.documentElement.getAttribute('data-theme') === 'dark';
  }

  function themeColors() {
    var cs = getComputedStyle(document.documentElement);
    var dark = isDarkMode();
    return {
      dark: dark,
      panel: (cs.getPropertyValue('--panel') || (dark ? '#1f1e1b' : '#faf8f2')).trim(),
      bg: (cs.getPropertyValue('--bg') || (dark ? '#171614' : '#f5f2ea')).trim(),
      ink: (cs.getPropertyValue('--ink') || (dark ? '#ece8df' : '#1c1c1c')).trim(),
      inkDim: (cs.getPropertyValue('--ink-dim') || (dark ? '#bfb9ac' : '#444444')).trim(),
      inkFaint: (cs.getPropertyValue('--ink-faint') || (dark ? '#948e82' : '#6b6b6b')).trim(),
      border: (cs.getPropertyValue('--panel-border') || (dark ? '#3d3a33' : '#c9c3b5')).trim(),
      grid: dark ? 'rgba(255,255,255,0.08)' : 'rgba(60,55,45,0.09)',
      obsFill: dark ? '#3a362e' : '#d5cebe',
      obsInner: dark ? '#49443a' : '#c6beab',
      obsStroke: dark ? '#8e8677' : '#524c42',
      clearanceStroke: dark ? 'rgba(180,172,158,0.45)' : 'rgba(82,76,66,0.42)',
      treeStroke: dark ? 'rgba(110,175,235,0.24)' : 'rgba(11,83,148,0.20)',
      minTimeStroke: dark ? '#6db3f2' : COLOR_MINTIME,
      legendBg: dark ? 'rgba(26,25,22,0.88)' : 'rgba(250,248,242,0.90)'
    };
  }

  function clonePose(p) {
    return { x: p.x, y: p.y, th: p.th };
  }

  function getParams() {
    return {
      preset: $('preset').value,
      alpha: parseFloat($('alpha').value),
      uMax: parseFloat($('umax').value),
      showMinTime: $('show-mintime').checked,
      showHeatmap: $('show-heatmap').checked,
      showTree: $('show-tree').checked
    };
  }

  function syncLabels(p) {
    var kVal = TRM.DEFAULTS.kScale * p.alpha;
    $('alpha-val').textContent = p.alpha.toFixed(2) + ' (k=' + kVal.toFixed(1) + ')';
    $('umax-val').textContent = p.uMax.toFixed(2) + ' rad/s';
  }

  function syncProgressUI() {
    var slider = $('progress');
    var totalT = (plan && plan.active) ? plan.active.totalTime : 0.0;
    if (totalT <= 0.0) {
      slider.value = '0';
      $('progress-val').textContent = '0.0 / 0.0 s';
      return;
    }
    var frac = Math.max(0.0, Math.min(1.0, simTime / totalT));
    slider.value = String(Math.round(frac * parseInt(slider.max, 10)));
    $('progress-val').textContent = simTime.toFixed(1) + ' / ' + totalT.toFixed(1) + ' s';
  }

  function rebuildHeatmap() {
    if (!plan || !plan.riskGrid) return;
    var rg = plan.riskGrid;
    var n = rg.n;
    var img = heatCtx.createImageData(n, n);
    var data = img.data;
    var dark = isDarkMode();

    for (var j = 0; j < n; j++) {
      var wy = n - 1 - j;
      for (var i = 0; i < n; i++) {
        var idx = wy * n + i;
        var pIdx = (j * n + i) * 4;
        var rv = rg.risk[idx];
        if (rv <= 0.0) {
          data[pIdx] = 0; data[pIdx + 1] = 0; data[pIdx + 2] = 0; data[pIdx + 3] = 0;
          continue;
        }
        // Map excess risk ln(t*/t_c) smoothly from soft amber to crimson
        var norm = Math.min(1.0, rv / 1.85);
        var r = Math.round(217 + norm * (198 - 217));
        var g = Math.round(138 - norm * 102);
        var b = Math.round(24 + norm * 16);
        var a = Math.round(Math.pow(norm, 0.85) * (dark ? 115 : 96));
        data[pIdx] = r;
        data[pIdx + 1] = g;
        data[pIdx + 2] = b;
        data[pIdx + 3] = a;
      }
    }
    heatCtx.putImageData(img, 0, 0);
  }

  function updateReadout(p) {
    if (!plan || !plan.active) {
      $('status-out').textContent = 'No collision-free path found';
      $('opt-out').textContent = '--';
      $('mintime-out').textContent = '--';
      $('risk-out').textContent = '--';
      $('speed-out').textContent = '--';
      $('live-out').textContent = '--';
      return;
    }

    var tr = plan.active;
    var mt = plan.minTime;
    var st = TRM.sampleAtTime(tr, simTime);
    var sp = tr.timeBySpeed;
    var tot = Math.max(1e-6, tr.totalTime);
    var pctLow = Math.round((sp[0] / tot) * 100);
    var pctMed = Math.round((sp[1] / tot) * 100);
    var pctHigh = Math.max(0, 100 - pctLow - pctMed);

    $('status-out').textContent = 'T*-Lite (' + plan.nodeCount + ' 4D nodes, ' + plan.computeMs + ' ms)';
    $('opt-out').textContent =
      tr.totalTime.toFixed(1) + ' s, ' + tr.totalLength.toFixed(1) + ' m (J = ' + tr.costJ.toFixed(1) + ')';

    var riskDelta = '';
    if (mt) {
      if (mt.integRisk > 1e-4) {
        var pctDiff = Math.round(((tr.integRisk - mt.integRisk) / mt.integRisk) * 100);
        if (pctDiff < 0) riskDelta = ' (' + pctDiff + '% vs min-T)';
        else if (pctDiff > 0) riskDelta = ' (+' + pctDiff + '% vs min-T)';
      }
      $('mintime-out').textContent =
        mt.totalTime.toFixed(1) + ' s, pk ' + mt.peakRisk.toFixed(2) + ', clr ' + mt.minClearance.toFixed(2) + ' m';
    } else {
      $('mintime-out').textContent = '--';
    }

    $('risk-out').textContent =
      'peak ' + tr.peakRisk.toFixed(2) + ', int. ' + tr.integRisk.toFixed(2) + riskDelta + ', min clr ' + tr.minClearance.toFixed(2) + ' m';
    $('speed-out').textContent =
      'mean ' + tr.meanSpeed.toFixed(2) + ' m/s (' + pctLow + '% low / ' + pctMed + '% med / ' + pctHigh + '% high)';

    if (st) {
      $('live-out').textContent =
        'v = ' + st.v.toFixed(2) + ' m/s (' + speedLabel(st.v) + '), R = ' + st.Rv.toFixed(2) +
        ' m, risk = ' + st.risk.toFixed(2) + ', clr = ' + st.dObs.toFixed(2) + ' m';
    } else {
      $('live-out').textContent = '--';
    }
  }

  function getTransform(w, h) {
    var padL = 34, padR = 14, padT = 28, padB = 28;
    var availW = Math.max(10, w - padL - padR);
    var availH = Math.max(10, h - padT - padB);
    var scale = Math.min(availW / TRM.WORLD_W, availH / TRM.WORLD_H);
    var plotW = TRM.WORLD_W * scale;
    var plotH = TRM.WORLD_H * scale;
    var ox = padL + 0.5 * (availW - plotW);
    var oy = padT + 0.5 * (availH - plotH);
    return {
      ox: ox,
      oy: oy,
      plotW: plotW,
      plotH: plotH,
      scale: scale,
      toScreen: function (x, y) {
        return {
          x: ox + x * scale,
          y: oy + (TRM.WORLD_H - y) * scale
        };
      },
      toWorld: function (sx, sy) {
        return {
          x: (sx - ox) / scale,
          y: TRM.WORLD_H - (sy - oy) / scale
        };
      }
    };
  }

  function handleOffsetPx(tr) {
    return Math.max(22, Math.min(34, 1.9 * tr.scale));
  }

  function headingHandleScreen(pose, tr) {
    var p = tr.toScreen(pose.x, pose.y);
    var len = handleOffsetPx(tr);
    return {
      x: p.x + len * Math.cos(pose.th),
      y: p.y - len * Math.sin(pose.th)
    };
  }

  function drawMainCanvas() {
    var dpr = window.devicePixelRatio || 1;
    var rect = canvas.getBoundingClientRect();
    var w = Math.max(200, Math.round(rect.width));
    var h = Math.max(200, Math.round(rect.height));
    if (canvas.width !== Math.round(w * dpr) || canvas.height !== Math.round(h * dpr)) {
      canvas.width = Math.round(w * dpr);
      canvas.height = Math.round(h * dpr);
    }
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);

    var tc = themeColors();
    var p = getParams();
    var tr = getTransform(w, h);

    // Background
    ctx.fillStyle = tc.panel;
    ctx.fillRect(0, 0, w, h);

    // Arena frame
    ctx.fillStyle = tc.bg;
    ctx.fillRect(tr.ox, tr.oy, tr.plotW, tr.plotH);

    // Risk-field heatmap
    if (p.showHeatmap && plan && plan.riskGrid) {
      ctx.save();
      ctx.beginPath();
      ctx.rect(tr.ox, tr.oy, tr.plotW, tr.plotH);
      ctx.clip();
      ctx.imageSmoothingEnabled = true;
      ctx.drawImage(heatCanvas, tr.ox, tr.oy, tr.plotW, tr.plotH);
      ctx.restore();
    }

    // Subtle 5 m coordinate grid
    ctx.strokeStyle = tc.grid;
    ctx.lineWidth = 1;
    ctx.beginPath();
    for (var gx = 5; gx < TRM.WORLD_W; gx += 5) {
      var sx = tr.ox + gx * tr.scale;
      ctx.moveTo(sx, tr.oy);
      ctx.lineTo(sx, tr.oy + tr.plotH);
    }
    for (var gy = 5; gy < TRM.WORLD_H; gy += 5) {
      var sy = tr.oy + (TRM.WORLD_H - gy) * tr.scale;
      ctx.moveTo(tr.ox, sy);
      ctx.lineTo(tr.ox + tr.plotW, sy);
    }
    ctx.stroke();

    // Axis ticks
    ctx.fillStyle = tc.inkFaint;
    ctx.font = '11px ui-monospace, Menlo, Consolas, monospace';
    ctx.textAlign = 'center';
    ctx.textBaseline = 'top';
    for (var tx = 0; tx <= TRM.WORLD_W; tx += 5) {
      ctx.fillText(String(tx), tr.ox + tx * tr.scale, tr.oy + tr.plotH + 5);
    }
    ctx.textAlign = 'right';
    ctx.textBaseline = 'middle';
    for (var ty = 0; ty <= TRM.WORLD_H; ty += 5) {
      ctx.fillText(String(ty), tr.ox - 6, tr.oy + (TRM.WORLD_H - ty) * tr.scale);
    }
    ctx.textAlign = 'right';
    ctx.textBaseline = 'top';
    ctx.fillText('x (m)', tr.ox + tr.plotW, tr.oy + tr.plotH + 16);

    // Optional 4D RRT* + GMDM search tree
    if (p.showTree && plan && plan.treeEdges && plan.treeEdges.length > 0) {
      ctx.save();
      ctx.beginPath();
      ctx.rect(tr.ox, tr.oy, tr.plotW, tr.plotH);
      ctx.clip();
      ctx.strokeStyle = tc.treeStroke;
      ctx.lineWidth = 1.0;
      for (var te = 0; te < plan.treeEdges.length; te++) {
        var item = plan.treeEdges[te];
        drawGMDMEdgeThin(item.from, item.edge, plan.uMax, tr);
      }
      ctx.restore();
    }

    // Obstacles
    if (plan && plan.obstacles) {
      for (var oi = 0; oi < plan.obstacles.length; oi++) {
        var ob = plan.obstacles[oi];
        var sc = tr.toScreen(ob.x, ob.y);
        var rPx = ob.r * tr.scale;
        var mPx = (ob.r + TRM.BODY_MARGIN) * tr.scale;

        // Safety hull clearance ring
        ctx.save();
        ctx.setLineDash([4, 3]);
        ctx.strokeStyle = tc.clearanceStroke;
        ctx.lineWidth = 1.0;
        ctx.beginPath();
        ctx.arc(sc.x, sc.y, mPx, 0, TAU);
        ctx.stroke();
        ctx.restore();

        // Obstacle disk
        ctx.fillStyle = tc.obsFill;
        ctx.strokeStyle = tc.obsStroke;
        ctx.lineWidth = 1.5;
        ctx.beginPath();
        ctx.arc(sc.x, sc.y, rPx, 0, TAU);
        ctx.fill();
        ctx.stroke();

        // Subtle inner bathymetry contour
        if (rPx > 10) {
          ctx.fillStyle = tc.obsInner;
          ctx.beginPath();
          ctx.arc(sc.x - rPx * 0.12, sc.y - rPx * 0.12, rPx * 0.55, 0, TAU);
          ctx.fill();
        }
      }
    }

    // Pure min-time (alpha = 0) baseline overlay
    if (p.showMinTime && plan && plan.minTime && plan.minTime.samples.length > 1) {
      ctx.save();
      ctx.setLineDash([7, 5]);
      ctx.strokeStyle = tc.minTimeStroke;
      ctx.lineWidth = 2.1;
      ctx.beginPath();
      var ms = plan.minTime.samples;
      for (var mi = 0; mi < ms.length; mi++) {
        var mp = tr.toScreen(ms[mi].x, ms[mi].y);
        if (mi === 0) ctx.moveTo(mp.x, mp.y);
        else ctx.lineTo(mp.x, mp.y);
      }
      ctx.stroke();
      ctx.restore();
    }

    // Active T*-Lite multi-speed trajectory (speed-colored!)
    if (plan && plan.active && plan.active.samples.length > 1) {
      var sm = plan.active.samples;
      ctx.save();
      ctx.lineCap = 'round';
      ctx.lineJoin = 'round';
      ctx.lineWidth = 3.6;

      var segStart = 0;
      while (segStart < sm.length - 1) {
        var segColor = speedColor(sm[segStart + 1].v);
        ctx.strokeStyle = segColor;
        ctx.beginPath();
        var pStart = tr.toScreen(sm[segStart].x, sm[segStart].y);
        ctx.moveTo(pStart.x, pStart.y);
        var segEnd = segStart + 1;
        while (segEnd < sm.length && speedColor(sm[segEnd].v) === segColor) {
          var pNext = tr.toScreen(sm[segEnd].x, sm[segEnd].y);
          ctx.lineTo(pNext.x, pNext.y);
          segEnd++;
        }
        ctx.stroke();
        segStart = segEnd - 1;
      }

      // Draw GMDM 4D waypoint transition knots
      var wps = plan.active.waypoints;
      for (var wi = 1; wi < wps.length - 1; wi++) {
        var wp = tr.toScreen(wps[wi].x, wps[wi].y);
        ctx.fillStyle = tc.panel;
        ctx.strokeStyle = speedColor(wps[wi].v);
        ctx.lineWidth = 1.8;
        ctx.beginPath();
        ctx.arc(wp.x, wp.y, 3.6, 0, TAU);
        ctx.fill();
        ctx.stroke();
      }
      ctx.restore();
    }

    // Animated vehicle with live turning circle & forward sensor ray
    if (plan && plan.active) {
      var st = TRM.sampleAtTime(plan.active, simTime);
      if (st) drawVehicle(st, tr, tc);
    }

    // Start and Goal draggable pose markers + heading handles
    drawPoseMarker(startPose, 'S', '#2e6b30', tr, tc);
    drawPoseMarker(goalPose, 'G', '#a4450f', tr, tc);

    // Arena border
    ctx.strokeStyle = tc.border;
    ctx.lineWidth = 1.2;
    ctx.strokeRect(tr.ox, tr.oy, tr.plotW, tr.plotH);

    // Compact speed legend pill at top-left
    drawLegend(tr, tc, p.showMinTime);
  }

  function drawGMDMEdgeThin(p0, edge, uMax, tr) {
    var x = p0.x, y = p0.y, th = p0.th;
    ctx.beginPath();
    var sp0 = tr.toScreen(x, y);
    ctx.moveTo(sp0.x, sp0.y);
    for (var s = 0; s < 3; s++) {
      var tau = edge.tau[s];
      if (tau <= 1e-8) continue;
      var v = edge.v[s];
      var d = edge.dirs[s];
      var len = v * tau;
      var steps = Math.max(1, Math.ceil(len / 0.8));
      var dt = tau / steps;
      for (var j = 0; j < steps; j++) {
        if (d === 0) {
          x += v * dt * Math.cos(th);
          y += v * dt * Math.sin(th);
        } else {
          var rSigned = d * v / uMax;
          var nextTh = th + d * uMax * dt;
          x += -rSigned * Math.sin(th) + rSigned * Math.sin(nextTh);
          y += rSigned * Math.cos(th) - rSigned * Math.cos(nextTh);
          th = nextTh;
        }
        var pt = tr.toScreen(x, y);
        ctx.lineTo(pt.x, pt.y);
      }
    }
    ctx.stroke();
  }

  function drawVehicle(st, tr, tc) {
    var pos = tr.toScreen(st.x, st.y);
    var col = speedColor(st.v);

    // Live instantaneous turning circle of radius R(v) when curving
    if (st.dir !== 0) {
      var rSigned = st.dir * st.Rv;
      var cx = st.x - rSigned * Math.sin(st.th);
      var cy = st.y + rSigned * Math.cos(st.th);
      var cs = tr.toScreen(cx, cy);
      var rPx = st.Rv * tr.scale;
      ctx.save();
      ctx.setLineDash([3, 3]);
      ctx.strokeStyle = col;
      ctx.globalAlpha = 0.48;
      ctx.lineWidth = 1.4;
      ctx.beginPath();
      ctx.arc(cs.x, cs.y, rPx, 0, TAU);
      ctx.stroke();
      ctx.fillStyle = col;
      ctx.beginPath();
      ctx.arc(cs.x, cs.y, 2.3, 0, TAU);
      ctx.fill();
      ctx.restore();
    }

    // Forward collision-time tangent ray when obstacle is within sensor horizon
    var rayDist = Math.min(st.dRay, st.v * plan.tStar);
    if (st.risk > 1.02 && rayDist < st.v * plan.tStar - 0.05) {
      var rx = st.x + rayDist * Math.cos(st.th);
      var ry = st.y + rayDist * Math.sin(st.th);
      var rs = tr.toScreen(rx, ry);
      ctx.save();
      ctx.setLineDash([3, 2]);
      ctx.strokeStyle = COLOR_HIGH;
      ctx.globalAlpha = 0.72;
      ctx.lineWidth = 1.4;
      ctx.beginPath();
      ctx.moveTo(pos.x, pos.y);
      ctx.lineTo(rs.x, rs.y);
      ctx.stroke();
      ctx.fillStyle = COLOR_HIGH;
      ctx.beginPath();
      ctx.arc(rs.x, rs.y, 3.0, 0, TAU);
      ctx.fill();
      ctx.restore();
    }

    // Streamlined vehicle triangle
    ctx.save();
    ctx.translate(pos.x, pos.y);
    ctx.rotate(-st.th);
    ctx.fillStyle = col;
    ctx.strokeStyle = tc.panel;
    ctx.lineWidth = 1.8;
    ctx.beginPath();
    ctx.moveTo(10.5, 0);
    ctx.lineTo(-7.5, -5.8);
    ctx.lineTo(-4.5, 0);
    ctx.lineTo(-7.5, 5.8);
    ctx.closePath();
    ctx.fill();
    ctx.stroke();
    ctx.restore();
  }

  function drawPoseMarker(pose, label, color, tr, tc) {
    var pt = tr.toScreen(pose.x, pose.y);
    var hd = headingHandleScreen(pose, tr);

    // Heading stem & draggable handle
    ctx.save();
    ctx.strokeStyle = color;
    ctx.lineWidth = 2.0;
    ctx.beginPath();
    ctx.moveTo(pt.x, pt.y);
    ctx.lineTo(hd.x, hd.y);
    ctx.stroke();

    ctx.fillStyle = tc.panel;
    ctx.strokeStyle = color;
    ctx.lineWidth = 2.0;
    ctx.beginPath();
    ctx.arc(hd.x, hd.y, 4.6, 0, TAU);
    ctx.fill();
    ctx.stroke();

    // Main pose circle
    ctx.fillStyle = color;
    ctx.strokeStyle = tc.panel;
    ctx.lineWidth = 2.0;
    ctx.beginPath();
    ctx.arc(pt.x, pt.y, 9.5, 0, TAU);
    ctx.fill();
    ctx.stroke();

    ctx.fillStyle = '#faf8f2';
    ctx.font = 'bold 11px Arial, Helvetica, sans-serif';
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillText(label, pt.x, pt.y + 0.5);
    ctx.restore();
  }

  function drawLegend(tr, tc, showMinTime) {
    var compact = tr.plotW < 340;
    ctx.save();
    ctx.font = (compact ? '9.5px' : '10.5px') + ' ui-monospace, Menlo, Consolas, monospace';
    ctx.textAlign = 'left';
    ctx.textBaseline = 'middle';
    var cy = Math.max(12, tr.oy * 0.5);
    var cx = tr.ox;

    var items = [
      { col: COLOR_LOW, txt: '0.50' },
      { col: COLOR_MED, txt: '0.75' },
      { col: COLOR_HIGH, txt: compact ? '1.0 m/s' : '1.00 m/s' }
    ];
    for (var i = 0; i < items.length; i++) {
      ctx.strokeStyle = items[i].col;
      ctx.lineWidth = 3.0;
      ctx.beginPath();
      ctx.moveTo(cx, cy);
      ctx.lineTo(cx + 11, cy);
      ctx.stroke();
      ctx.fillStyle = tc.ink;
      ctx.fillText(items[i].txt, cx + 14, cy);
      cx += (i === 2 ? (compact ? 64 : 74) : (compact ? 43 : 48));
    }

    if (showMinTime) {
      ctx.setLineDash([4, 3]);
      ctx.strokeStyle = tc.minTimeStroke;
      ctx.lineWidth = 2.0;
      ctx.beginPath();
      ctx.moveTo(cx + 2, cy);
      ctx.lineTo(cx + 16, cy);
      ctx.stroke();
      ctx.setLineDash([]);
      ctx.fillStyle = tc.inkDim;
      ctx.fillText('min-T', cx + 20, cy);
    }
    ctx.restore();
  }

  function drawChart() {
    var dpr = window.devicePixelRatio || 1;
    var rect = chart.getBoundingClientRect();
    var w = Math.max(240, Math.round(rect.width));
    var stacked = w < 540;
    var targetH = stacked ? 390 : 280;
    if (Math.abs(rect.height - targetH) > 2) {
      chart.style.height = targetH + 'px';
      rect = chart.getBoundingClientRect();
    }
    var h = Math.max(200, Math.round(rect.height));
    if (chart.width !== Math.round(w * dpr) || chart.height !== Math.round(h * dpr)) {
      chart.width = Math.round(w * dpr);
      chart.height = Math.round(h * dpr);
    }
    cCtx.setTransform(dpr, 0, 0, dpr, 0, 0);

    var tc = themeColors();
    cCtx.fillStyle = tc.panel;
    cCtx.fillRect(0, 0, w, h);

    if (!plan || !plan.active || plan.active.samples.length < 2) {
      cCtx.fillStyle = tc.inkFaint;
      cCtx.font = '12px Arial, Helvetica, sans-serif';
      cCtx.textAlign = 'center';
      cCtx.textBaseline = 'middle';
      cCtx.fillText('No active trajectory to plot', w * 0.5, h * 0.5);
      return;
    }

    var tr = plan.active;
    var sm = tr.samples;
    var totalT = Math.max(1e-6, tr.totalTime);

    var speedBox, riskBox, paretoBox;
    if (stacked) {
      var padL = 44, padR = 42;
      speedBox = { x: padL, y: 24, w: w - padL - padR, h: 86 };
      riskBox = { x: padL, y: 142, w: w - padL - padR, h: 94 };
      paretoBox = { x: padL + 4, y: 274, w: w - padL - 22, h: 88 };
    } else {
      var splitX = Math.round(w * 0.61);
      speedBox = { x: 46, y: 24, w: splitX - 88, h: 96 };
      riskBox = { x: 46, y: 152, w: splitX - 88, h: 100 };
      paretoBox = { x: splitX + 44, y: 34, w: w - splitX - 60, h: 214 };
    }

    lastChartLayout = {
      speedBox: speedBox,
      riskBox: riskBox,
      paretoBox: paretoBox,
      paretoPts: [],
      totalT: totalT
    };

    // 1. Speed profile v(t)
    drawSpeedPanel(speedBox, sm, totalT, tc);

    // 2. Instantaneous risk & obstacle clearance vs time
    drawRiskClearancePanel(riskBox, sm, totalT, tc);

    // 3. Time-vs-Risk Pareto tradeoff panel
    drawParetoPanel(paretoBox, tc);
  }

  function drawSpeedPanel(box, sm, totalT, tc) {
    cCtx.save();
    cCtx.fillStyle = tc.bg;
    cCtx.fillRect(box.x, box.y, box.w, box.h);
    cCtx.strokeStyle = tc.border;
    cCtx.lineWidth = 1;
    cCtx.strokeRect(box.x, box.y, box.w, box.h);

    cCtx.fillStyle = tc.ink;
    cCtx.font = 'bold 11px Arial, Helvetica, sans-serif';
    cCtx.textAlign = 'left';
    cCtx.textBaseline = 'bottom';
    cCtx.fillText('Speed profile v(t) [m/s]', box.x, box.y - 5);

    var vLo = 0.40, vHi = 1.12;
    function yOfV(v) {
      return box.y + box.h - ((v - vLo) / (vHi - vLo)) * box.h;
    }

    // Horizontal reference guides for v_low, v_med, v_high
    cCtx.font = '10px ui-monospace, Menlo, Consolas, monospace';
    cCtx.textAlign = 'right';
    cCtx.textBaseline = 'middle';
    var vTicks = [0.50, 0.75, 1.00];
    for (var ti = 0; ti < vTicks.length; ti++) {
      var yT = yOfV(vTicks[ti]);
      cCtx.strokeStyle = tc.grid;
      cCtx.beginPath();
      cCtx.moveTo(box.x, yT);
      cCtx.lineTo(box.x + box.w, yT);
      cCtx.stroke();
      cCtx.fillStyle = tc.inkFaint;
      cCtx.fillText(vTicks[ti].toFixed(2), box.x - 5, yT);
    }

    // Min-time (alpha = 0) actual stepped speed profile
    if (getParams().showMinTime && plan.minTime && plan.minTime.samples && plan.minTime.samples.length > 1) {
      var mtSm = plan.minTime.samples;
      cCtx.save();
      cCtx.setLineDash([5, 4]);
      cCtx.strokeStyle = tc.minTimeStroke;
      cCtx.lineWidth = 1.4;
      cCtx.beginPath();
      var prevY = yOfV(mtSm[0].v);
      cCtx.moveTo(box.x, prevY);
      for (var mi = 1; mi < mtSm.length; mi++) {
        var xm = box.x + Math.min(1.0, mtSm[mi].t / totalT) * box.w;
        var ym = yOfV(mtSm[mi].v);
        cCtx.lineTo(xm, prevY);
        if (Math.abs(ym - prevY) > 0.2) cCtx.lineTo(xm, ym);
        prevY = ym;
      }
      cCtx.stroke();
      cCtx.restore();
    }

    // Stepped multi-color speed profile
    cCtx.lineWidth = 2.6;
    for (var i = 1; i < sm.length; i++) {
      var x0 = box.x + (sm[i - 1].t / totalT) * box.w;
      var x1 = box.x + (sm[i].t / totalT) * box.w;
      var y1 = yOfV(sm[i].v);
      cCtx.strokeStyle = speedColor(sm[i].v);
      cCtx.beginPath();
      cCtx.moveTo(x0, y1);
      cCtx.lineTo(x1, y1);
      cCtx.stroke();
    }

    // Playhead cursor
    var cx = box.x + Math.max(0, Math.min(1, simTime / totalT)) * box.w;
    cCtx.strokeStyle = tc.ink;
    cCtx.lineWidth = 1.2;
    cCtx.beginPath();
    cCtx.moveTo(cx, box.y);
    cCtx.lineTo(cx, box.y + box.h);
    cCtx.stroke();
    cCtx.restore();
  }

  function drawRiskClearancePanel(box, sm, totalT, tc) {
    cCtx.save();
    cCtx.fillStyle = tc.bg;
    cCtx.fillRect(box.x, box.y, box.w, box.h);
    cCtx.strokeStyle = tc.border;
    cCtx.lineWidth = 1;
    cCtx.strokeRect(box.x, box.y, box.w, box.h);

    cCtx.fillStyle = tc.ink;
    cCtx.font = 'bold 11px Arial, Helvetica, sans-serif';
    cCtx.textAlign = 'left';
    cCtx.textBaseline = 'bottom';
    cCtx.fillText('Excess risk (crimson) & clearance d_obs (blue)', box.x, box.y - 5);

    var maxExRisk = 1.2;
    var maxClr = 4.5;
    for (var i = 0; i < sm.length; i++) {
      if (sm[i].excessRisk > maxExRisk) maxExRisk = sm[i].excessRisk * 1.12;
      if (sm[i].dObs > maxClr) maxClr = Math.min(8.0, sm[i].dObs * 1.05);
    }

    function yRisk(r) {
      return box.y + box.h - (Math.min(maxExRisk, r) / maxExRisk) * box.h;
    }
    function yClr(c) {
      return box.y + box.h - (Math.min(maxClr, Math.max(0, c)) / maxClr) * box.h;
    }

    // Left y-axis (excess risk) & Right y-axis (clearance m)
    cCtx.font = '10px ui-monospace, Menlo, Consolas, monospace';
    cCtx.textAlign = 'right';
    cCtx.textBaseline = 'middle';
    cCtx.fillStyle = COLOR_HIGH;
    cCtx.fillText(maxExRisk.toFixed(1), box.x - 5, box.y + 6);
    cCtx.fillText('0.0', box.x - 5, box.y + box.h - 4);

    cCtx.textAlign = 'left';
    cCtx.fillStyle = tc.minTimeStroke;
    cCtx.fillText(maxClr.toFixed(1) + 'm', box.x + box.w + 4, box.y + 6);
    cCtx.fillText('0m', box.x + box.w + 4, box.y + box.h - 4);

    // Filled excess risk area
    cCtx.fillStyle = tc.dark ? 'rgba(217,83,79,0.24)' : 'rgba(198,40,40,0.16)';
    cCtx.beginPath();
    cCtx.moveTo(box.x, box.y + box.h);
    for (var ri = 0; ri < sm.length; ri++) {
      cCtx.lineTo(box.x + (sm[ri].t / totalT) * box.w, yRisk(sm[ri].excessRisk));
    }
    cCtx.lineTo(box.x + box.w, box.y + box.h);
    cCtx.closePath();
    cCtx.fill();

    // Excess risk stroke
    cCtx.strokeStyle = COLOR_HIGH;
    cCtx.lineWidth = 1.9;
    cCtx.beginPath();
    for (var ri2 = 0; ri2 < sm.length; ri2++) {
      var rx = box.x + (sm[ri2].t / totalT) * box.w;
      var ry = yRisk(sm[ri2].excessRisk);
      if (ri2 === 0) cCtx.moveTo(rx, ry);
      else cCtx.lineTo(rx, ry);
    }
    cCtx.stroke();

    // Clearance curve d_obs(t)
    cCtx.strokeStyle = tc.minTimeStroke;
    cCtx.lineWidth = 1.9;
    cCtx.beginPath();
    for (var ci = 0; ci < sm.length; ci++) {
      var cx2 = box.x + (sm[ci].t / totalT) * box.w;
      var cy2 = yClr(sm[ci].dObs);
      if (ci === 0) cCtx.moveTo(cx2, cy2);
      else cCtx.lineTo(cx2, cy2);
    }
    cCtx.stroke();

    // Time axis ticks
    cCtx.fillStyle = tc.inkFaint;
    cCtx.textAlign = 'center';
    cCtx.textBaseline = 'top';
    var nTicks = 4;
    for (var k = 0; k <= nTicks; k++) {
      var tk = (k / nTicks) * totalT;
      var tx = box.x + (k / nTicks) * box.w;
      cCtx.fillText(tk.toFixed(0) + 's', tx, box.y + box.h + 4);
    }

    // Playhead cursor
    var px = box.x + Math.max(0, Math.min(1, simTime / totalT)) * box.w;
    cCtx.strokeStyle = tc.ink;
    cCtx.lineWidth = 1.2;
    cCtx.beginPath();
    cCtx.moveTo(px, box.y);
    cCtx.lineTo(px, box.y + box.h);
    cCtx.stroke();
    cCtx.restore();
  }

  function drawParetoPanel(box, tc) {
    cCtx.save();
    cCtx.fillStyle = tc.bg;
    cCtx.fillRect(box.x, box.y, box.w, box.h);
    cCtx.strokeStyle = tc.border;
    cCtx.lineWidth = 1;
    cCtx.strokeRect(box.x, box.y, box.w, box.h);

    cCtx.fillStyle = tc.ink;
    cCtx.font = 'bold 11px Arial, Helvetica, sans-serif';
    cCtx.textAlign = 'left';
    cCtx.textBaseline = 'bottom';
    cCtx.fillText('Time vs Risk Pareto (click dot)', box.x, box.y - 6);

    var pts = plan.pareto || [];
    var act = plan.active;
    if (pts.length === 0) {
      cCtx.restore();
      return;
    }

    var minT = act.totalTime, maxT = act.totalTime;
    var maxR = Math.max(1.0, act.integRisk);
    for (var i = 0; i < pts.length; i++) {
      if (pts[i].time < minT) minT = pts[i].time;
      if (pts[i].time > maxT) maxT = pts[i].time;
      if (pts[i].integRisk > maxR) maxR = pts[i].integRisk;
    }
    var spanT = Math.max(4.0, maxT - minT);
    var tLo = Math.max(0.0, minT - spanT * 0.14);
    var tHi = maxT + spanT * 0.16;
    var rHi = maxR * 1.15;

    function xOfT(t) { return box.x + ((t - tLo) / (tHi - tLo)) * box.w; }
    function yOfR(r) { return box.y + box.h - (r / rHi) * box.h; }

    // Grid lines
    cCtx.strokeStyle = tc.grid;
    cCtx.lineWidth = 1;
    for (var g = 1; g <= 3; g++) {
      var gy = box.y + (g / 4) * box.h;
      cCtx.beginPath();
      cCtx.moveTo(box.x, gy);
      cCtx.lineTo(box.x + box.w, gy);
      cCtx.stroke();
    }

    // Axis ticks
    cCtx.font = '10px ui-monospace, Menlo, Consolas, monospace';
    cCtx.fillStyle = tc.inkFaint;
    cCtx.textAlign = 'right';
    cCtx.textBaseline = 'middle';
    cCtx.fillText(rHi.toFixed(1), box.x - 5, box.y + 6);
    cCtx.fillText('0', box.x - 5, box.y + box.h - 4);
    cCtx.save();
    cCtx.translate(box.x - 26, box.y + box.h * 0.5);
    cCtx.rotate(-Math.PI * 0.5);
    cCtx.textAlign = 'center';
    cCtx.textBaseline = 'middle';
    cCtx.fillText('Int. risk', 0, 0);
    cCtx.restore();
    cCtx.textAlign = 'center';
    cCtx.textBaseline = 'top';
    cCtx.fillText(tLo.toFixed(0) + 's', box.x + 8, box.y + box.h + 4);
    cCtx.fillText('T (s)', box.x + box.w * 0.5, box.y + box.h + 4);
    cCtx.fillText(tHi.toFixed(0) + 's', box.x + box.w - 8, box.y + box.h + 4);

    // Connect Pareto points in alpha order
    cCtx.strokeStyle = '#a4450f';
    cCtx.lineWidth = 2.0;
    cCtx.beginPath();
    for (var pi = 0; pi < pts.length; pi++) {
      var sx = xOfT(pts[pi].time);
      var sy = yOfR(pts[pi].integRisk);
      if (pi === 0) cCtx.moveTo(sx, sy);
      else cCtx.lineTo(sx, sy);
      lastChartLayout.paretoPts.push({ alpha: pts[pi].alpha, sx: sx, sy: sy });
    }
    cCtx.stroke();

    // Draw Pareto dots
    for (var dj = 0; dj < pts.length; dj++) {
      var dp = pts[dj];
      var dx = xOfT(dp.time);
      var dy = yOfR(dp.integRisk);
      var dCol = dp.alpha <= 0.1 ? COLOR_HIGH : (dp.alpha >= 0.9 ? COLOR_LOW : COLOR_MED);
      cCtx.fillStyle = dCol;
      cCtx.strokeStyle = tc.panel;
      cCtx.lineWidth = 1.4;
      cCtx.beginPath();
      cCtx.arc(dx, dy, 4.2, 0, TAU);
      cCtx.fill();
      cCtx.stroke();

      if (dp.alpha === 0.0 || dp.alpha === 1.0) {
        cCtx.fillStyle = tc.inkDim;
        cCtx.font = '9.5px ui-monospace, Menlo, Consolas, monospace';
        cCtx.textAlign = dp.alpha === 0.0 ? 'left' : 'right';
        cCtx.textBaseline = 'bottom';
        var lx = dp.alpha === 0.0 ? dx + 6 : dx - 6;
        var ly = Math.max(box.y + 12, dy - 4);
        cCtx.fillText('a=' + dp.alpha.toFixed(0), lx, ly);
      }
    }

    // Highlight active alpha operating point
    var ax = xOfT(act.totalTime);
    var ay = yOfR(act.integRisk);
    cCtx.save();
    cCtx.setLineDash([3, 3]);
    cCtx.strokeStyle = tc.inkFaint;
    cCtx.lineWidth = 1.0;
    cCtx.beginPath();
    cCtx.moveTo(ax, box.y + box.h);
    cCtx.lineTo(ax, ay);
    cCtx.lineTo(box.x, ay);
    cCtx.stroke();
    cCtx.restore();

    cCtx.fillStyle = '#a4450f';
    cCtx.strokeStyle = tc.ink;
    cCtx.lineWidth = 2.0;
    cCtx.beginPath();
    cCtx.arc(ax, ay, 5.8, 0, TAU);
    cCtx.fill();
    cCtx.stroke();

    cCtx.restore();
  }

  function render() {
    drawMainCanvas();
    drawChart();
  }

  function replan(forceRebuild) {
    var p = getParams();
    syncLabels(p);
    var preset = TRM.PRESETS[p.preset] || TRM.PRESETS['chicane'];
    plan = TRM.plan({
      preset: p.preset,
      start: startPose,
      goal: goalPose,
      obstacles: preset.obstacles,
      alpha: p.alpha,
      uMax: p.uMax,
      tStar: TRM.DEFAULTS.tStar,
      forceRebuild: !!forceRebuild
    });
    startPose = clonePose(plan.start);
    goalPose = clonePose(plan.goal);
    if (plan.rebuilt) rebuildHeatmap();
    if (!plan.active || simTime > plan.active.totalTime) {
      simTime = 0.0;
    }
    syncProgressUI();
    updateReadout(p);
    render();
    if (window.DubinsShare && window.DubinsShare.sync) window.DubinsShare.sync();
  }

  function applyPreset(presetId, keepPoses) {
    var pr = TRM.PRESETS[presetId] || TRM.PRESETS['chicane'];
    currentPresetId = pr.id;
    $('preset').value = pr.id;
    if (!keepPoses) {
      startPose = clonePose(pr.start);
      goalPose = clonePose(pr.goal);
      customPoses = false;
      $('alpha').value = String(pr.alpha);
      $('umax').value = String(pr.uMax);
    }
    simTime = 0.0;
    holdTimer = 0.0;
    replan(true);
  }

  // Pointer interaction on main canvas: drag Start/Goal positions & heading handles
  function getPointerPos(e, el) {
    var rect = el.getBoundingClientRect();
    var clientX = e.touches ? e.touches[0].clientX : e.clientX;
    var clientY = e.touches ? e.touches[0].clientY : e.clientY;
    return { x: clientX - rect.left, y: clientY - rect.top, w: rect.width, h: rect.height };
  }

  function onCanvasDown(e) {
    var pt = getPointerPos(e, canvas);
    var tr = getTransform(pt.w, pt.h);
    var sScr = tr.toScreen(startPose.x, startPose.y);
    var gScr = tr.toScreen(goalPose.x, goalPose.y);
    var sHd = headingHandleScreen(startPose, tr);
    var gHd = headingHandleScreen(goalPose, tr);

    var hitR = 16;
    if (Math.hypot(pt.x - sHd.x, pt.y - sHd.y) <= hitR) dragMode = 'start-th';
    else if (Math.hypot(pt.x - gHd.x, pt.y - gHd.y) <= hitR) dragMode = 'goal-th';
    else if (Math.hypot(pt.x - sScr.x, pt.y - sScr.y) <= hitR) dragMode = 'start';
    else if (Math.hypot(pt.x - gScr.x, pt.y - gScr.y) <= hitR) dragMode = 'goal';
    else dragMode = null;

    if (dragMode && e.cancelable) e.preventDefault();
  }

  function onCanvasMove(e) {
    if (!dragMode) return;
    if (e.cancelable) e.preventDefault();
    var pt = getPointerPos(e, canvas);
    var tr = getTransform(pt.w, pt.h);
    var wp = tr.toWorld(pt.x, pt.y);
    var pr = TRM.PRESETS[currentPresetId] || TRM.PRESETS['chicane'];

    if (dragMode === 'start') {
      var safeS = TRM.clampPoseSafe({ x: wp.x, y: wp.y, th: startPose.th }, pr.obstacles);
      startPose.x = safeS.x;
      startPose.y = safeS.y;
    } else if (dragMode === 'goal') {
      var safeG = TRM.clampPoseSafe({ x: wp.x, y: wp.y, th: goalPose.th }, pr.obstacles);
      goalPose.x = safeG.x;
      goalPose.y = safeG.y;
    } else if (dragMode === 'start-th') {
      startPose.th = Math.atan2(wp.y - startPose.y, wp.x - startPose.x);
    } else if (dragMode === 'goal-th') {
      goalPose.th = Math.atan2(wp.y - goalPose.y, wp.x - goalPose.x);
    }
    customPoses = true;
    replan(false);
  }

  function onCanvasUp() {
    dragMode = null;
  }

  // Click or scrub on diagnostic chart (time scrub on left panels, alpha jump on Pareto)
  function handleChartPointer(e, isClick) {
    if (!lastChartLayout || !plan || !plan.active) return;
    var pt = getPointerPos(e, chart);
    var lay = lastChartLayout;

    // Check Pareto dot click first
    if (isClick && lay.paretoPts && lay.paretoPts.length > 0) {
      for (var i = 0; i < lay.paretoPts.length; i++) {
        var pp = lay.paretoPts[i];
        if (Math.hypot(pt.x - pp.sx, pt.y - pp.sy) <= 14) {
          $('alpha').value = String(pp.alpha);
          replan(false);
          return;
        }
      }
    }

    // Check time scrub inside speed or risk box
    var inSpeed = pt.x >= lay.speedBox.x && pt.x <= lay.speedBox.x + lay.speedBox.w &&
      pt.y >= lay.speedBox.y - 10 && pt.y <= lay.speedBox.y + lay.speedBox.h + 10;
    var inRisk = pt.x >= lay.riskBox.x && pt.x <= lay.riskBox.x + lay.riskBox.w &&
      pt.y >= lay.riskBox.y - 10 && pt.y <= lay.riskBox.y + lay.riskBox.h + 16;

    if (inSpeed || inRisk) {
      playing = false;
      $('play-btn').textContent = 'Play';
      var frac = Math.max(0.0, Math.min(1.0, (pt.x - lay.speedBox.x) / lay.speedBox.w));
      simTime = frac * lay.totalT;
      syncProgressUI();
      updateReadout(getParams());
      render();
    }
  }

  // CSV Export (# frame: header + t,x,y,theta,v,R_v,kappa,risk,obs_clr)
  function buildCsv() {
    if (!plan || !plan.active || !plan.active.samples.length) return '';
    var tr = plan.active;
    var lines = [
      '# frame: planar-2d-tstar-lite preset=' + plan.presetId +
      ' alpha=' + plan.alpha.toFixed(2) +
      ' k=' + plan.k.toFixed(2) +
      ' u_max=' + plan.uMax.toFixed(3) +
      ' t_star=' + plan.tStar.toFixed(2) +
      ' total_time=' + tr.totalTime.toFixed(4) +
      ' peak_risk=' + tr.peakRisk.toFixed(4) +
      ' min_clearance=' + tr.minClearance.toFixed(4),
      't,x,y,theta,v,R_v,kappa,risk,obs_clr'
    ];
    for (var i = 0; i < tr.samples.length; i++) {
      var s = tr.samples[i];
      lines.push([
        s.t.toFixed(4),
        s.x.toFixed(4),
        s.y.toFixed(4),
        s.th.toFixed(5),
        s.v.toFixed(4),
        s.Rv.toFixed(4),
        s.kappa.toFixed(5),
        s.risk.toFixed(5),
        s.dObs.toFixed(4)
      ].join(','));
    }
    return lines.join('\n') + '\n';
  }

  function downloadCsv() {
    var csv = buildCsv();
    if (!csv) return false;
    var blob = new Blob([csv], { type: 'text/csv;charset=utf-8' });
    var url = URL.createObjectURL(blob);
    var a = document.createElement('a');
    a.href = url;
    a.download = 'time-risk-multispeed-' + plan.presetId + '-a' + Math.round(plan.alpha * 100) + '.csv';
    document.body.appendChild(a);
    a.click();
    document.body.removeChild(a);
    setTimeout(function () { URL.revokeObjectURL(url); }, 1000);
    return true;
  }

  // Animation loop
  function tick(nowMs) {
    if (lastFrameMs === null) lastFrameMs = nowMs;
    var dt = Math.min(0.08, Math.max(0.0, (nowMs - lastFrameMs) / 1000.0));
    lastFrameMs = nowMs;

    if (playing && plan && plan.active && plan.active.totalTime > 0) {
      var totalT = plan.active.totalTime;
      if (holdTimer > 0) {
        holdTimer -= dt;
        if (holdTimer <= 0) {
          simTime = 0.0;
          syncProgressUI();
          updateReadout(getParams());
          render();
        }
      } else {
        // 4.5x time acceleration so a 45 s mission animates in ~10 s
        simTime += dt * 4.5;
        if (simTime >= totalT) {
          simTime = totalT;
          holdTimer = 0.9;
        }
        syncProgressUI();
        updateReadout(getParams());
        render();
      }
    }
    requestAnimationFrame(tick);
  }

  // Event bindings
  canvas.addEventListener('mousedown', onCanvasDown);
  window.addEventListener('mousemove', onCanvasMove);
  window.addEventListener('mouseup', onCanvasUp);
  canvas.addEventListener('touchstart', onCanvasDown, { passive: false });
  window.addEventListener('touchmove', onCanvasMove, { passive: false });
  window.addEventListener('touchend', onCanvasUp);

  chart.addEventListener('mousedown', function (e) { scrubbingChart = true; handleChartPointer(e, true); });
  window.addEventListener('mousemove', function (e) { if (scrubbingChart) handleChartPointer(e, false); });
  window.addEventListener('mouseup', function () { scrubbingChart = false; });
  chart.addEventListener('touchstart', function (e) { scrubbingChart = true; handleChartPointer(e, true); }, { passive: true });
  window.addEventListener('touchmove', function (e) { if (scrubbingChart) handleChartPointer(e, false); }, { passive: true });
  window.addEventListener('touchend', function () { scrubbingChart = false; });

  $('preset').addEventListener('change', function () {
    applyPreset($('preset').value, false);
  });

  $('alpha').addEventListener('input', function () {
    replan(false);
  });

  $('umax').addEventListener('input', function () {
    replan(false);
  });

  ['show-mintime', 'show-heatmap', 'show-tree'].forEach(function (id) {
    $(id).addEventListener('change', function () {
      updateReadout(getParams());
      render();
    });
  });

  $('progress').addEventListener('input', function () {
    if (!plan || !plan.active) return;
    playing = false;
    $('play-btn').textContent = 'Play';
    var slider = $('progress');
    simTime = (parseFloat(slider.value) / parseFloat(slider.max)) * plan.active.totalTime;
    syncProgressUI();
    updateReadout(getParams());
    render();
  });

  $('play-btn').addEventListener('click', function () {
    playing = !playing;
    $('play-btn').textContent = playing ? 'Pause' : 'Play';
    if (playing && plan && plan.active && simTime >= plan.active.totalTime - 0.1) {
      simTime = 0.0;
      holdTimer = 0.0;
    }
    lastFrameMs = null;
  });

  $('reset-btn').addEventListener('click', function () {
    $('preset').value = 'chicane';
    $('alpha').value = '0.50';
    $('umax').value = '0.50';
    $('show-mintime').checked = true;
    $('show-heatmap').checked = true;
    $('show-tree').checked = false;
    playing = true;
    $('play-btn').textContent = 'Pause';
    applyPreset('chicane', false);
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
  if (window.matchMedia) {
    var mq = window.matchMedia('(prefers-color-scheme: dark)');
    if (mq.addEventListener) {
      mq.addEventListener('change', function () { rebuildHeatmap(); render(); });
    }
  }

  // Hook site-level DubinsExport CSV builder
  function hookExportCsv() {
    if (window.DubinsExport && !window.DubinsExport._tstarHooked) {
      window.DubinsExport._tstarHooked = true;
      window.DubinsExport.buildCsv = buildCsv;
      window.DubinsExport.downloadCsv = downloadCsv;
    }
  }
  window.addEventListener('load', function () { setTimeout(hookExportCsv, 80); });

  // Register URL share provider for custom Start/Goal poses
  (window.__dubinsShareProviders = window.__dubinsShareProviders || []).push({
    get: function () {
      if (!customPoses) return {};
      return {
        start: [startPose.x, startPose.y, startPose.th],
        goal: [goalPose.x, goalPose.y, goalPose.th]
      };
    },
    set: function (s) {
      var changed = false;
      if (typeof s.start === 'string' && s.start) {
        var a = s.start.split(',').map(Number);
        if (a.length === 3 && a.every(Number.isFinite)) {
          startPose = { x: a[0], y: a[1], th: a[2] };
          customPoses = true;
          changed = true;
        }
      }
      if (typeof s.goal === 'string' && s.goal) {
        var b = s.goal.split(',').map(Number);
        if (b.length === 3 && b.every(Number.isFinite)) {
          goalPose = { x: b[0], y: b[1], th: b[2] };
          customPoses = true;
          changed = true;
        }
      }
      if (changed) replan(false);
    }
  });
  if (window.DubinsShare && window.DubinsShare.sync) window.DubinsShare.sync();

  // Keyboard accessibility markers for Start & Goal poses
  (window.__dubinsA11yMarkers = window.__dubinsA11yMarkers || []).push({
    canvas: canvas,
    getMarkers: function () {
      var rect = canvas.getBoundingClientRect();
      var tr = getTransform(rect.width, rect.height);
      return [
        {
          id: 'tstar-start',
          label: 'Start pose',
          step: 1.0,
          fineStep: 0.3,
          canRotate: true,
          screen: function () { return tr.toScreen(startPose.x, startPose.y); },
          pos: function () { return clonePose(startPose); },
          move: function (dx, dy) {
            var pr = TRM.PRESETS[currentPresetId] || TRM.PRESETS['chicane'];
            startPose = TRM.clampPoseSafe({ x: startPose.x + dx, y: startPose.y + dy, th: startPose.th }, pr.obstacles);
            customPoses = true;
            replan(false);
          },
          rotate: function (dth) {
            startPose.th = TRM.wrapAngle(startPose.th + dth);
            customPoses = true;
            replan(false);
          }
        },
        {
          id: 'tstar-goal',
          label: 'Goal pose',
          step: 1.0,
          fineStep: 0.3,
          canRotate: true,
          screen: function () { return tr.toScreen(goalPose.x, goalPose.y); },
          pos: function () { return clonePose(goalPose); },
          move: function (dx, dy) {
            var pr = TRM.PRESETS[currentPresetId] || TRM.PRESETS['chicane'];
            goalPose = TRM.clampPoseSafe({ x: goalPose.x + dx, y: goalPose.y + dy, th: goalPose.th }, pr.obstacles);
            customPoses = true;
            replan(false);
          },
          rotate: function (dth) {
            goalPose.th = TRM.wrapAngle(goalPose.th + dth);
            customPoses = true;
            replan(false);
          }
        }
      ];
    }
  });
  if (window.DubinsA11y && window.DubinsA11y.flush) window.DubinsA11y.flush();

  // Expose live state & API for verification
  window.__TSTAR_STATE__ = function () {
    return {
      params: getParams(),
      startPose: clonePose(startPose),
      goalPose: clonePose(goalPose),
      plan: plan,
      simTime: simTime
    };
  };
  window.TimeRiskMultispeedApp = {
    buildCsv: buildCsv,
    downloadCsv: downloadCsv,
    replan: replan,
    applyPreset: applyPreset
  };

  applyPreset('chicane', false);
  requestAnimationFrame(tick);
})();
