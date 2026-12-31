// Interactive visualizer for Dynamically-Constrained TSP with Neighborhoods (DC-TSPN)
// Based on D.-S. Jang, H.-J. Chae, and H.-L. Choi, ICCAS 2017, doi:10.23919/ICCAS.2017.8204468

(function () {
  'use strict';

  var DD = window.DynamicDTSPN;
  if (!DD) return;

  var $ = function (id) { return document.getElementById(id); };
  var canvas = $('canvas');
  var ctx = canvas.getContext('2d');
  var profCanvas = $('profile-canvas');
  var pCtx = profCanvas.getContext('2d');

  var TAU = 2 * Math.PI;
  var WORLD_LIMIT = 365;

  var state = {
    preset: 'tight-cluster',
    targets: DD.cloneTargets(DD.PRESETS['tight-cluster'].targets),
    diskRadius: DD.PRESETS['tight-cluster'].diskRadius,
    speedRatio: DD.PRESETS['tight-cluster'].speedRatio,
    aLatMax: DD.PRESETS['tight-cluster'].aLatMax,
    showBaseline: true,
    showSamples: false,
    currentT: 0,
    playing: false
  };

  var res = null;
  var view = { minX: -420, maxX: 420, minY: -420, maxY: 420, scale: 1, ox: 0, oy: 0 };
  var dragIdx = -1;
  var dragPlot = false;
  var rafId = 0;
  var lastFrame = 0;

  function themeColors() {
    var cs = getComputedStyle(document.documentElement);
    var get = function (name, fallback) {
      var v = cs.getPropertyValue(name);
      return (v && v.trim()) || fallback;
    };
    var bg = get('--bg', '#f5f2ea');
    var isDark = false;
    var m = /^#([0-9a-f]{6})$/i.exec(bg);
    if (m) {
      var rgb = parseInt(m[1], 16);
      var lum = ((rgb >> 16) & 255) * 0.299 + ((rgb >> 8) & 255) * 0.587 + (rgb & 255) * 0.114;
      isDark = lum < 128;
    }
    return {
      isDark: isDark,
      bg: bg,
      panel: get('--panel', '#faf8f2'),
      border: get('--panel-border', '#c9c3b5'),
      ink: get('--ink', '#1c1c1c'),
      inkDim: get('--ink-dim', '#444444'),
      inkFaint: get('--ink-faint', '#6b6b6b'),
      grid: isDark ? 'rgba(255, 255, 255, 0.08)' : '#e4dfd4',
      gridAxis: isDark ? 'rgba(255, 255, 255, 0.18)' : '#c7c1b3',
      diskFill: isDark ? 'rgba(120, 178, 232, 0.14)' : 'rgba(11, 83, 148, 0.09)',
      diskOverlapFill: isDark ? 'rgba(240, 180, 90, 0.17)' : 'rgba(186, 114, 24, 0.11)',
      diskStroke: isDark ? 'rgba(148, 198, 245, 0.58)' : 'rgba(11, 83, 148, 0.48)',
      baseline: isDark ? 'rgba(215, 215, 215, 0.48)' : 'rgba(85, 85, 85, 0.48)',
      sampleVec: isDark ? 'rgba(170, 195, 220, 0.42)' : 'rgba(43, 93, 138, 0.36)',
      latLine: isDark ? '#b88cff' : '#6c2b9e',
      latFill: isDark ? 'rgba(184, 140, 255, 0.18)' : 'rgba(108, 43, 158, 0.12)',
      cursor: isDark ? '#f2f0ea' : '#1c1c1c'
    };
  }

  // Color scale: cool blue -> crisp teal (slow cornering near v_min) -> warm amber -> red (fast cruise near v_max)
  function speedColor(v, vMin, vMax) {
    var span = Math.max(1e-6, vMax - vMin);
    var f = (v - vMin) / span;
    if (f < 0) f = 0;
    if (f > 1) f = 1;
    var stops = [
      [0.00, 11, 83, 168],
      [0.35, 22, 142, 150],
      [0.68, 218, 134, 22],
      [1.00, 186, 42, 18]
    ];
    var r = 186, g = 42, b = 18;
    for (var i = 1; i < stops.length; i++) {
      if (f <= stops[i][0]) {
        var a = stops[i - 1];
        var c = stops[i];
        var u = (f - a[0]) / Math.max(1e-6, c[0] - a[0]);
        r = Math.round(a[1] + (c[1] - a[1]) * u);
        g = Math.round(a[2] + (c[2] - a[2]) * u);
        b = Math.round(a[3] + (c[3] - a[3]) * u);
        break;
      }
    }
    return 'rgb(' + r + ',' + g + ',' + b + ')';
  }

  function mainSize() {
    return canvas.clientWidth || 520;
  }

  function computeView() {
    var w = mainSize();
    var minX = -380;
    var maxX = 380;
    var minY = -380;
    var maxY = 380;
    var pad = Math.max(55, state.diskRadius + 30);
    var i;
    for (i = 0; i < state.targets.length; i++) {
      var p = state.targets[i];
      if (p.x - pad < minX) minX = p.x - pad;
      if (p.x + pad > maxX) maxX = p.x + pad;
      if (p.y - pad < minY) minY = p.y - pad;
      if (p.y + pad > maxY) maxY = p.y + pad;
    }
    if (res && res.samples) {
      for (i = 0; i < res.samples.length; i += 3) {
        var sp = res.samples[i];
        if (sp.x - 30 < minX) minX = sp.x - 30;
        if (sp.x + 30 > maxX) maxX = sp.x + 30;
        if (sp.y - 30 < minY) minY = sp.y - 30;
        if (sp.y + 30 > maxY) maxY = sp.y + 30;
      }
    }
    if (state.showBaseline && res && res.baselineSamples) {
      for (i = 0; i < res.baselineSamples.length; i += 4) {
        var bp = res.baselineSamples[i];
        if (bp.x - 24 < minX) minX = bp.x - 24;
        if (bp.x + 24 > maxX) maxX = bp.x + 24;
        if (bp.y - 24 < minY) minY = bp.y - 24;
        if (bp.y + 24 > maxY) maxY = bp.y + 24;
      }
    }
    var span = Math.max(420, maxX - minX, maxY - minY);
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
    return {
      x: view.ox + pt.x * view.scale,
      y: view.oy - pt.y * view.scale
    };
  }

  function toWorld(sx, sy) {
    return {
      x: (sx - view.ox) / view.scale,
      y: (view.oy - sy) / view.scale
    };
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
    var ph = profCanvas.clientHeight || 168;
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
    c.lineTo(-size * 0.72, -size * 0.58);
    c.lineTo(-size * 0.42, 0);
    c.lineTo(-size * 0.72, size * 0.58);
    c.closePath();
    c.fill();
    c.restore();
  }

  function drawMainCanvas(tc) {
    var w = mainSize();
    ctx.clearRect(0, 0, w, w);
    ctx.fillStyle = tc.bg;
    ctx.fillRect(0, 0, w, w);

    // 100 m background grid
    var gStep = 100;
    var gx0 = Math.ceil(view.minX / gStep) * gStep;
    var gy0 = Math.ceil(view.minY / gStep) * gStep;
    ctx.lineWidth = 1;
    var gx, gy, p1, p2;
    for (gx = gx0; gx <= view.maxX; gx += gStep) {
      p1 = toScreen({ x: gx, y: view.minY });
      p2 = toScreen({ x: gx, y: view.maxY });
      ctx.strokeStyle = Math.abs(gx) < 1e-6 ? tc.gridAxis : tc.grid;
      ctx.beginPath();
      ctx.moveTo(p1.x, p1.y);
      ctx.lineTo(p2.x, p2.y);
      ctx.stroke();
    }
    for (gy = gy0; gy <= view.maxY; gy += gStep) {
      p1 = toScreen({ x: view.minX, y: gy });
      p2 = toScreen({ x: view.maxX, y: gy });
      ctx.strokeStyle = Math.abs(gy) < 1e-6 ? tc.gridAxis : tc.grid;
      ctx.beginPath();
      ctx.moveTo(p1.x, p1.y);
      ctx.lineTo(p2.x, p2.y);
      ctx.stroke();
    }

    // Target disks D_i
    var n = state.targets.length;
    var rPx = state.diskRadius * view.scale;
    var i, j;
    for (i = 0; i < n; i++) {
      var ti = state.targets[i];
      var overlaps = false;
      for (j = 0; j < n; j++) {
        if (i !== j && Math.hypot(ti.x - state.targets[j].x, ti.y - state.targets[j].y) < 2.0 * state.diskRadius) {
          overlaps = true;
          break;
        }
      }
      var sc = toScreen(ti);
      if (rPx > 1.5) {
        ctx.fillStyle = overlaps ? tc.diskOverlapFill : tc.diskFill;
        ctx.strokeStyle = tc.diskStroke;
        ctx.lineWidth = 1.5;
        ctx.setLineDash([5, 4]);
        ctx.beginPath();
        ctx.arc(sc.x, sc.y, rPx, 0, TAU);
        ctx.fill();
        ctx.stroke();
        ctx.setLineDash([]);
      }
    }

    // Optional Halton boundary entry-state samples (Jang et al., Fig. 1)
    if (state.showSamples && res && res.roadmapSamples) {
      var rSamples = res.roadmapSamples;
      ctx.strokeStyle = tc.sampleVec;
      ctx.fillStyle = tc.sampleVec;
      ctx.lineWidth = 1.1;
      for (i = 0; i < rSamples.length; i++) {
        var sn = rSamples[i];
        var sp0 = toScreen(sn);
        var vecLen = 9 + 11 * ((sn.v - res.vMin) / Math.max(1e-6, res.vMax - res.vMin));
        var sp1x = sp0.x + vecLen * Math.cos(sn.th);
        var sp1y = sp0.y - vecLen * Math.sin(sn.th);
        ctx.beginPath();
        ctx.moveTo(sp0.x, sp0.y);
        ctx.lineTo(sp1x, sp1y);
        ctx.stroke();
        ctx.beginPath();
        ctx.arc(sp0.x, sp0.y, 2.2, 0, TAU);
        ctx.fill();
      }
    }

    // Optional constant-speed DTSPN (v_max) comparison tour
    if (state.showBaseline && res && res.baselineSamples && res.baselineSamples.length > 1) {
      ctx.save();
      ctx.strokeStyle = tc.baseline;
      ctx.lineWidth = 2.0;
      ctx.setLineDash([7, 5]);
      ctx.beginPath();
      for (i = 0; i < res.baselineSamples.length; i++) {
        var bp = toScreen(res.baselineSamples[i]);
        if (i === 0) ctx.moveTo(bp.x, bp.y);
        else ctx.lineTo(bp.x, bp.y);
      }
      ctx.stroke();
      ctx.setLineDash([]);
      ctx.restore();
    }

    // Variable-speed DC-TSPN closed tour, color-coded by live speed v(t)
    if (res && res.samples && res.samples.length > 1) {
      ctx.lineCap = 'round';
      ctx.lineJoin = 'round';
      var smp = res.samples;
      for (i = 1; i < smp.length; i++) {
        var a = toScreen(smp[i - 1]);
        var b = toScreen(smp[i]);
        var vMid = 0.5 * (smp[i - 1].v + smp[i].v);
        ctx.strokeStyle = speedColor(vMid, res.vMin, res.vMax, tc.isDark);
        ctx.lineWidth = 3.6;
        ctx.beginPath();
        ctx.moveTo(a.x, a.y);
        ctx.lineTo(b.x, b.y);
        ctx.stroke();
      }
    }

    // Visit points p_i inside/on each target disk with heading arrows
    if (res && res.tour && res.tour.waypoints) {
      var wps = res.tour.waypoints;
      for (i = 0; i < wps.length; i++) {
        var wp = wps[i];
        var swp = toScreen(wp);
        var col = speedColor(wp.v, res.vMin, res.vMax, tc.isDark);
        ctx.fillStyle = tc.panel;
        ctx.strokeStyle = col;
        ctx.lineWidth = 2.2;
        ctx.beginPath();
        ctx.arc(swp.x, swp.y, 4.8, 0, TAU);
        ctx.fill();
        ctx.stroke();
        drawArrowHead(ctx, swp.x + 8.5 * Math.cos(wp.th), swp.y - 8.5 * Math.sin(wp.th), wp.th, 5.5, col);
      }
    }

    // Draggable numbered target centers
    for (i = 0; i < n; i++) {
      var ct = toScreen(state.targets[i]);
      ctx.fillStyle = dragIdx === i ? (tc.isDark ? '#ff944d' : '#a4450f') : tc.ink;
      ctx.strokeStyle = tc.panel;
      ctx.lineWidth = 2.0;
      ctx.beginPath();
      ctx.arc(ct.x, ct.y, 5.5, 0, TAU);
      ctx.fill();
      ctx.stroke();

      ctx.font = '600 13px "Times New Roman", Times, serif';
      ctx.fillStyle = tc.ink;
      ctx.fillText(String(i + 1), ct.x + 8, ct.y - 7);
    }

    // Live animated vehicle + instantaneous turning radius indicator
    if (res && res.samples && res.samples.length > 1) {
      var st = DD.stateAtTime(res.samples, state.currentT);
      if (st) {
        var sv = toScreen(st);
        var vCol = speedColor(st.v, res.vMin, res.vMax, tc.isDark);

        // Draw subtle instantaneous turning circle when actively turning
        if (Math.abs(st.kappa) > 1e-5) {
          var turnSgn = st.kappa > 0 ? 1 : -1;
          var rCur = 1.0 / Math.abs(st.kappa);
          var cWorld = {
            x: st.x - turnSgn * rCur * Math.sin(st.theta),
            y: st.y + turnSgn * rCur * Math.cos(st.theta)
          };
          var cScr = toScreen(cWorld);
          ctx.save();
          ctx.strokeStyle = tc.isDark ? 'rgba(184, 140, 255, 0.35)' : 'rgba(108, 43, 158, 0.28)';
          ctx.lineWidth = 1.3;
          ctx.setLineDash([4, 4]);
          ctx.beginPath();
          ctx.arc(cScr.x, cScr.y, rCur * view.scale, 0, TAU);
          ctx.stroke();
          ctx.setLineDash([]);
          ctx.restore();
        }

        // Fixed-wing UAV marker
        ctx.save();
        ctx.translate(sv.x, sv.y);
        ctx.rotate(-st.theta);
        ctx.fillStyle = vCol;
        ctx.strokeStyle = tc.panel;
        ctx.lineWidth = 1.8;
        ctx.beginPath();
        ctx.moveTo(11, 0);
        ctx.lineTo(-7, -7.5);
        ctx.lineTo(-4, 0);
        ctx.lineTo(-7, 7.5);
        ctx.closePath();
        ctx.fill();
        ctx.stroke();
        ctx.restore();
      }
    }

    // Speed color legend bar in top-left corner
    if (res) {
      var legX = 12;
      var legY = 12;
      var legW = Math.min(138, w * 0.34);
      var legH = 32;
      ctx.fillStyle = tc.isDark ? 'rgba(26, 28, 32, 0.86)' : 'rgba(250, 248, 242, 0.90)';
      ctx.strokeStyle = tc.border;
      ctx.lineWidth = 1;
      ctx.fillRect(legX, legY, legW, legH);
      ctx.strokeRect(legX, legY, legW, legH);

      var barX = legX + 8;
      var barY = legY + 7;
      var barW = legW - 16;
      var barH = 7;
      var grad = ctx.createLinearGradient(barX, 0, barX + barW, 0);
      grad.addColorStop(0.00, speedColor(res.vMin, res.vMin, res.vMax));
      grad.addColorStop(0.35, speedColor(res.vMin + 0.35 * (res.vMax - res.vMin), res.vMin, res.vMax));
      grad.addColorStop(0.68, speedColor(res.vMin + 0.68 * (res.vMax - res.vMin), res.vMin, res.vMax));
      grad.addColorStop(1.00, speedColor(res.vMax, res.vMin, res.vMax));
      ctx.fillStyle = grad;
      ctx.fillRect(barX, barY, barW, barH);

      ctx.fillStyle = tc.inkDim;
      ctx.font = '10px ui-monospace, Menlo, Consolas, monospace';
      ctx.textAlign = 'left';
      ctx.fillText(res.vMin.toFixed(0) + ' m/s', barX, legY + 26);
      ctx.textAlign = 'right';
      ctx.fillText(res.vMax.toFixed(0) + ' m/s', barX + barW, legY + 26);
      ctx.textAlign = 'left';
    }

    // Scale bar (100 m) in bottom-left corner
    var sbLen = 100 * view.scale;
    if (sbLen >= 25 && sbLen <= w * 0.45) {
      var sx = 14;
      var sy = w - 16;
      ctx.strokeStyle = tc.inkDim;
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.moveTo(sx, sy);
      ctx.lineTo(sx + sbLen, sy);
      ctx.moveTo(sx, sy - 4);
      ctx.lineTo(sx, sy + 4);
      ctx.moveTo(sx + sbLen, sy - 4);
      ctx.lineTo(sx + sbLen, sy + 4);
      ctx.stroke();
      ctx.fillStyle = tc.inkDim;
      ctx.font = '11px ui-monospace, Menlo, Consolas, monospace';
      ctx.fillText('100 m', sx + sbLen * 0.5 - 16, sy - 6);
    }
  }

  function drawProfileCanvas(tc) {
    var w = profCanvas.clientWidth || mainSize();
    var h = profCanvas.clientHeight || 168;
    pCtx.clearRect(0, 0, w, h);
    pCtx.fillStyle = tc.panel;
    pCtx.fillRect(0, 0, w, h);

    if (!res || !res.samples || res.samples.length < 2) return;

    var smp = res.samples;
    var tTot = Math.max(1e-6, res.tour.totalTime);
    var padL = 50;
    var padR = 14;
    var padT = 18;
    var midGap = 20;
    var padB = 22;
    var pw = Math.max(40, w - padL - padR);
    var topH = Math.floor((h - padT - padB - midGap) * 0.52);
    var botY = padT + topH + midGap;
    var botH = Math.max(28, h - botY - padB);

    // Top subplot: speed v(t) vs [v_min, v_max]
    pCtx.strokeStyle = tc.border;
    pCtx.lineWidth = 1;
    pCtx.strokeRect(padL, padT, pw, topH);

    var vLo = Math.max(0, res.vMin - 4);
    var vHi = res.vMax + 4;
    var yOfV = function (v) {
      return padT + topH - ((v - vLo) / Math.max(1e-6, vHi - vLo)) * topH;
    };

    // Dashed v_min and v_max bounds
    pCtx.save();
    pCtx.strokeStyle = tc.inkFaint;
    pCtx.setLineDash([4, 3]);
    pCtx.beginPath();
    pCtx.moveTo(padL, yOfV(res.vMax));
    pCtx.lineTo(padL + pw, yOfV(res.vMax));
    pCtx.moveTo(padL, yOfV(res.vMin));
    pCtx.lineTo(padL + pw, yOfV(res.vMin));
    pCtx.stroke();
    pCtx.setLineDash([]);
    pCtx.restore();

    // Target visit tick marks
    var i;
    if (res.visitTimes) {
      pCtx.strokeStyle = tc.isDark ? 'rgba(255,255,255,0.14)' : 'rgba(28,28,28,0.12)';
      pCtx.lineWidth = 1;
      for (i = 0; i < res.visitTimes.length; i++) {
        var tx = padL + (res.visitTimes[i].t / tTot) * pw;
        pCtx.beginPath();
        pCtx.moveTo(tx, padT);
        pCtx.lineTo(tx, padT + topH);
        pCtx.moveTo(tx, botY);
        pCtx.lineTo(tx, botY + botH);
        pCtx.stroke();
      }
    }

    // Speed curve colored by v(t)
    pCtx.lineWidth = 2.4;
    for (i = 1; i < smp.length; i++) {
      var x1 = padL + (smp[i - 1].t / tTot) * pw;
      var y1 = yOfV(smp[i - 1].v);
      var x2 = padL + (smp[i].t / tTot) * pw;
      var y2 = yOfV(smp[i].v);
      pCtx.strokeStyle = speedColor(0.5 * (smp[i - 1].v + smp[i].v), res.vMin, res.vMax, tc.isDark);
      pCtx.beginPath();
      pCtx.moveTo(x1, y1);
      pCtx.lineTo(x2, y2);
      pCtx.stroke();
    }

    // Bottom subplot: lateral acceleration |u_l(t)| vs a_{l,max}
    pCtx.strokeStyle = tc.border;
    pCtx.lineWidth = 1;
    pCtx.strokeRect(padL, botY, pw, botH);

    var aHi = res.aLatMax * 1.18;
    var yOfA = function (a) {
      return botY + botH - (a / Math.max(1e-6, aHi)) * botH;
    };

    // Dashed a_{l,max} limit
    pCtx.save();
    pCtx.strokeStyle = tc.inkFaint;
    pCtx.setLineDash([4, 3]);
    pCtx.beginPath();
    pCtx.moveTo(padL, yOfA(res.aLatMax));
    pCtx.lineTo(padL + pw, yOfA(res.aLatMax));
    pCtx.stroke();
    pCtx.setLineDash([]);
    pCtx.restore();

    // Shaded area + line for |a_lat(t)|
    pCtx.fillStyle = tc.latFill;
    pCtx.beginPath();
    pCtx.moveTo(padL, botY + botH);
    for (i = 0; i < smp.length; i++) {
      pCtx.lineTo(padL + (smp[i].t / tTot) * pw, yOfA(Math.abs(smp[i].aLat)));
    }
    pCtx.lineTo(padL + pw, botY + botH);
    pCtx.closePath();
    pCtx.fill();

    pCtx.strokeStyle = tc.latLine;
    pCtx.lineWidth = 1.9;
    pCtx.beginPath();
    for (i = 0; i < smp.length; i++) {
      var ax = padL + (smp[i].t / tTot) * pw;
      var ay = yOfA(Math.abs(smp[i].aLat));
      if (i === 0) pCtx.moveTo(ax, ay);
      else pCtx.lineTo(ax, ay);
    }
    pCtx.stroke();

    // Labels
    pCtx.fillStyle = tc.inkDim;
    pCtx.font = '10px ui-monospace, Menlo, Consolas, monospace';
    pCtx.textAlign = 'left';
    pCtx.fillText('Speed v(t) [m/s]', padL + 4, padT - 5);
    pCtx.fillText('Lat. accel |u_l(t)| [m/s^2]', padL + 4, botY - 5);

    pCtx.textAlign = 'right';
    pCtx.fillText(res.vMax.toFixed(0), padL - 5, yOfV(res.vMax) + 3);
    pCtx.fillText(res.vMin.toFixed(0), padL - 5, yOfV(res.vMin) + 3);
    pCtx.fillText(res.aLatMax.toFixed(0), padL - 5, yOfA(res.aLatMax) + 3);
    pCtx.fillText('0', padL - 5, botY + botH);

    pCtx.textAlign = 'left';
    pCtx.fillText('0 s', padL, h - 6);
    pCtx.textAlign = 'right';
    pCtx.fillText(tTot.toFixed(1) + ' s', padL + pw, h - 6);

    // Live playhead cursor + turning radius annotation
    var st = DD.stateAtTime(smp, state.currentT);
    if (st) {
      var cx = padL + (state.currentT / tTot) * pw;
      pCtx.strokeStyle = tc.cursor;
      pCtx.lineWidth = 1.4;
      pCtx.beginPath();
      pCtx.moveTo(cx, padT);
      pCtx.lineTo(cx, padT + topH);
      pCtx.moveTo(cx, botY);
      pCtx.lineTo(cx, botY + botH);
      pCtx.stroke();

      pCtx.fillStyle = speedColor(st.v, res.vMin, res.vMax, tc.isDark);
      pCtx.beginPath();
      pCtx.arc(cx, yOfV(st.v), 3.6, 0, TAU);
      pCtx.fill();

      pCtx.fillStyle = tc.latLine;
      pCtx.beginPath();
      pCtx.arc(cx, yOfA(Math.abs(st.aLat)), 3.4, 0, TAU);
      pCtx.fill();

      pCtx.fillStyle = tc.inkDim;
      pCtx.textAlign = 'right';
      pCtx.fillText('R(v) = ' + st.turnRadius.toFixed(1) + ' m', padL + pw - 2, padT - 5);
    }
    pCtx.textAlign = 'left';
  }

  function updateReadout() {
    if (!res) return;
    $('time-out').textContent = res.tour.totalTime.toFixed(2) + ' s (' + res.tour.totalLength.toFixed(0) + ' m)';
    $('const-out').textContent = res.baselineTour.totalTime.toFixed(2) + ' s (' + res.baselineTour.totalLength.toFixed(0) + ' m)';
    var savTxt = res.savingsPct >= 0.05
      ? res.savingsPct.toFixed(1) + '% faster'
      : '0.0% (at v_max)';
    if (res.refineGainPct >= 0.1) {
      savTxt += ' (refine: -' + res.refineGainPct.toFixed(1) + '%)';
    }
    $('savings-out').textContent = savTxt;
    $('radii-out').textContent = res.rMin.toFixed(1) + ' m to ' + res.rMax.toFixed(1) + ' m';
    $('roadmap-out').textContent = res.prunedPct.toFixed(0) + '% pruned, ' + res.necPairs + ' nec. overlaps';

    var orderStr = res.tour.waypoints.map(function (w) { return String(w.targetIdx + 1); }).join(' -> ');
    $('order-out').textContent = orderStr + ' -> ' + String(res.tour.waypoints[0].targetIdx + 1);

    var st = DD.stateAtTime(res.samples, state.currentT);
    if (st) {
      var tgtTxt = st.targetId > 0 ? ('D' + st.targetId) : 'transit';
      $('veh-out').textContent = 'v=' + st.v.toFixed(1) + ' m/s, |u_l|=' + Math.abs(st.aLat).toFixed(1) + ', R=' + st.turnRadius.toFixed(0) + ' m (' + tgtTxt + ')';
    }
    $('solve-out').textContent = res.computeMs.toFixed(1) + ' ms';
    $('time-val').textContent = state.currentT.toFixed(1) + ' / ' + res.tour.totalTime.toFixed(1) + ' s';
  }

  function render() {
    var tc = themeColors();
    computeView();
    drawMainCanvas(tc);
    drawProfileCanvas(tc);
    updateReadout();
  }

  function syncLabels() {
    var vMax = DD.DEFAULT_V_MAX;
    var vMin = vMax * state.speedRatio;
    $('disk-radius-val').textContent = state.diskRadius.toFixed(0) + ' m';
    $('speed-ratio-val').textContent = state.speedRatio.toFixed(2) + ' (' + vMin.toFixed(0) + '/' + vMax.toFixed(0) + ')';
    $('lat-accel-val').textContent = state.aLatMax.toFixed(1) + ' m/s2';
  }

  function solveNow(fastDrag) {
    syncLabels();
    res = DD.solve({
      targets: state.targets,
      diskRadius: state.diskRadius,
      speedRatio: state.speedRatio,
      aLatMax: state.aLatMax,
      fastDrag: Boolean(fastDrag)
    });
    if (res) {
      var slider = $('time-slider');
      slider.max = res.tour.totalTime.toFixed(2);
      if (state.currentT > res.tour.totalTime) {
        state.currentT = 0;
      }
      slider.value = state.currentT.toFixed(2);
    }
    render();
  }

  function stopAnim() {
    state.playing = false;
    if (rafId) {
      cancelAnimationFrame(rafId);
      rafId = 0;
    }
    var btn = $('play-btn');
    if (btn) btn.textContent = 'Play';
  }

  function tick(ts) {
    if (!state.playing || !res) return;
    if (!lastFrame) lastFrame = ts;
    var dt = Math.min(0.1, (ts - lastFrame) / 1000.0);
    lastFrame = ts;
    var tTot = Math.max(1e-6, res.tour.totalTime);
    // Play at 4x real time so a ~40s UAV mission completes smoothly in ~10s
    state.currentT = (state.currentT + dt * 4.0) % tTot;
    $('time-slider').value = state.currentT.toFixed(2);
    render();
    rafId = requestAnimationFrame(tick);
  }

  function togglePlay() {
    if (state.playing) {
      stopAnim();
    } else {
      state.playing = true;
      lastFrame = 0;
      $('play-btn').textContent = 'Pause';
      rafId = requestAnimationFrame(tick);
    }
  }

  function loadPreset(key) {
    var p = DD.PRESETS[key] || DD.PRESETS['tight-cluster'];
    state.preset = key in DD.PRESETS ? key : 'tight-cluster';
    state.targets = DD.cloneTargets(p.targets);
    state.diskRadius = p.diskRadius;
    state.speedRatio = p.speedRatio;
    state.aLatMax = p.aLatMax;
    state.currentT = 0;
    stopAnim();
    $('preset').value = state.preset;
    $('disk-radius').value = String(state.diskRadius);
    $('speed-ratio').value = String(state.speedRatio);
    $('lat-accel').value = String(state.aLatMax);
    solveNow(false);
  }

  // Pointer dragging for target disk centers on main canvas
  function pointerPos(el, e) {
    var rect = el.getBoundingClientRect();
    var pt = e.touches && e.touches.length ? e.touches[0] : e;
    return { x: pt.clientX - rect.left, y: pt.clientY - rect.top };
  }

  function onCanvasDown(e) {
    var sc = pointerPos(canvas, e);
    var best = -1;
    var bestD = 22;
    for (var i = 0; i < state.targets.length; i++) {
      var ts = toScreen(state.targets[i]);
      var d = Math.hypot(sc.x - ts.x, sc.y - ts.y);
      if (d < bestD) {
        bestD = d;
        best = i;
      }
    }
    if (best >= 0) {
      dragIdx = best;
      stopAnim();
      e.preventDefault();
    }
  }

  function onCanvasMove(e) {
    if (dragIdx < 0) return;
    e.preventDefault();
    var sc = pointerPos(canvas, e);
    var w = toWorld(sc.x, sc.y);
    state.targets[dragIdx] = {
      x: Math.max(-WORLD_LIMIT, Math.min(WORLD_LIMIT, Math.round(w.x))),
      y: Math.max(-WORLD_LIMIT, Math.min(WORLD_LIMIT, Math.round(w.y)))
    };
    solveNow(true);
  }

  function onCanvasUp() {
    if (dragIdx >= 0) {
      dragIdx = -1;
      solveNow(false);
    }
  }

  // Click/drag time scrubbing on companion profile canvas
  function scrubFromPlot(e) {
    if (!res) return;
    var sc = pointerPos(profCanvas, e);
    var pw = Math.max(40, (profCanvas.clientWidth || mainSize()) - 64);
    var frac = (sc.x - 50) / pw;
    if (frac < 0) frac = 0;
    if (frac > 1) frac = 1;
    state.currentT = frac * res.tour.totalTime;
    $('time-slider').value = state.currentT.toFixed(2);
    render();
  }

  profCanvas.addEventListener('mousedown', function (e) {
    dragPlot = true;
    stopAnim();
    scrubFromPlot(e);
  });
  profCanvas.addEventListener('touchstart', function (e) {
    dragPlot = true;
    stopAnim();
    scrubFromPlot(e);
    e.preventDefault();
  }, { passive: false });

  window.addEventListener('mousemove', function (e) {
    if (dragIdx >= 0) onCanvasMove(e);
    else if (dragPlot) scrubFromPlot(e);
  });
  window.addEventListener('touchmove', function (e) {
    if (dragIdx >= 0) onCanvasMove(e);
    else if (dragPlot) { scrubFromPlot(e); e.preventDefault(); }
  }, { passive: false });
  window.addEventListener('mouseup', function () {
    onCanvasUp();
    dragPlot = false;
  });
  window.addEventListener('touchend', function () {
    onCanvasUp();
    dragPlot = false;
  });

  canvas.addEventListener('mousedown', onCanvasDown);
  canvas.addEventListener('touchstart', onCanvasDown, { passive: false });

  // Control bindings
  $('preset').addEventListener('change', function () {
    loadPreset($('preset').value);
  });

  $('disk-radius').addEventListener('input', function () {
    state.diskRadius = parseFloat($('disk-radius').value);
    syncLabels();
  });
  $('disk-radius').addEventListener('change', function () {
    state.diskRadius = parseFloat($('disk-radius').value);
    solveNow(false);
  });

  $('speed-ratio').addEventListener('input', function () {
    state.speedRatio = parseFloat($('speed-ratio').value);
    syncLabels();
  });
  $('speed-ratio').addEventListener('change', function () {
    state.speedRatio = parseFloat($('speed-ratio').value);
    solveNow(false);
  });

  $('lat-accel').addEventListener('input', function () {
    state.aLatMax = parseFloat($('lat-accel').value);
    syncLabels();
  });
  $('lat-accel').addEventListener('change', function () {
    state.aLatMax = parseFloat($('lat-accel').value);
    solveNow(false);
  });

  $('show-baseline').addEventListener('change', function () {
    state.showBaseline = $('show-baseline').checked;
    render();
  });

  $('show-samples').addEventListener('change', function () {
    state.showSamples = $('show-samples').checked;
    render();
  });

  $('time-slider').addEventListener('input', function () {
    stopAnim();
    state.currentT = parseFloat($('time-slider').value);
    render();
  });

  $('play-btn').addEventListener('click', togglePlay);

  $('reset-btn').addEventListener('click', function () {
    state.showBaseline = true;
    state.showSamples = false;
    $('show-baseline').checked = true;
    $('show-samples').checked = false;
    loadPreset(state.preset);
  });

  // Custom CSV export with # frame: header and exact 9 columns:
  // t,x,y,theta,v,a_lon,a_lat,kappa,target_id
  function buildCustomCsv() {
    if (!res || !res.samples || !res.samples.length) return null;
    var lines = [];
    lines.push('# source: dubinspaths.com/dynamic-dtspn.html');
    lines.push('# title: Dynamically-constrained variable-speed Dubins TSP with neighborhoods (DC-TSPN)');
    lines.push('# frame: planar East-North coordinates (x, y) in meters; theta is heading in radians counterclockwise from +x; v is speed in m/s in [v_min, v_max]; a_lon is longitudinal acceleration in m/s^2; a_lat = v * dtheta/dt is signed lateral acceleration in m/s^2; kappa = a_lat / v^2 is signed path curvature in 1/m; target_id is 1-indexed target disk currently containing (x, y) or 0 in transit');
    lines.push('# reference: D.-S. Jang, H.-J. Chae, and H.-L. Choi, "Optimal control-based UAV path planning with dynamically-constrained TSP with neighborhoods," 2017 17th International Conference on Control, Automation and Systems (ICCAS), pp. 373-378, 2017. doi:10.23919/ICCAS.2017.8204468');
    lines.push('# parameters: preset=' + state.preset +
      ', targets=' + res.targets.length +
      ', disk_radius_m=' + res.diskRadius.toFixed(2) +
      ', v_min_mps=' + res.vMin.toFixed(2) +
      ', v_max_mps=' + res.vMax.toFixed(2) +
      ', a_lon_max_mps2=' + res.aLonMax.toFixed(2) +
      ', a_lat_max_mps2=' + res.aLatMax.toFixed(2) +
      ', total_time_s=' + res.tour.totalTime.toFixed(3) +
      ', const_vmax_time_s=' + res.baselineTour.totalTime.toFixed(3));
    lines.push('t,x,y,theta,v,a_lon,a_lat,kappa,target_id');
    for (var i = 0; i < res.samples.length; i++) {
      var s = res.samples[i];
      lines.push([
        s.t.toFixed(4),
        s.x.toFixed(4),
        s.y.toFixed(4),
        s.theta.toFixed(6),
        s.v.toFixed(4),
        s.aLon.toFixed(4),
        s.aLat.toFixed(4),
        s.kappa.toFixed(6),
        String(s.targetId)
      ].join(','));
    }
    return {
      csv: lines.join('\n') + '\n',
      filename: 'dynamic-dtspn-tour.csv',
      rows: res.samples.length
    };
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
      a.href = url;
      a.download = data.filename;
      a.style.display = 'none';
      document.body.appendChild(a);
      a.click();
      document.body.removeChild(a);
      setTimeout(function () { URL.revokeObjectURL(url); }, 4000);
      if (csvTimer) clearTimeout(csvTimer);
      csvBtn.textContent = 'CSV downloaded';
      csvTimer = setTimeout(function () { csvBtn.textContent = 'Download CSV'; }, 2000);
    });
  }

  // Register site CSV provider (export.js skips duplicate button since #export-csv-btn exists)
  (window.__dubinsCsvProviders = window.__dubinsCsvProviders || []).push(function () {
    if (!res || !res.samples || !res.samples.length) return null;
    return {
      points: res.samples.map(function (s) { return { x: s.x, y: s.y, th: s.theta }; }),
      frame: 'planar East-North coordinates (x, y) in meters; heading_rad is vehicle heading in radians',
      params: {
        preset: state.preset,
        diskRadius: res.diskRadius.toFixed(1),
        speedRatio: res.speedRatio.toFixed(2),
        aLatMax: res.aLatMax.toFixed(1),
        totalTime: res.tour.totalTime.toFixed(3)
      }
    };
  });

  // Shareable URL state provider (encodes dragged target centers)
  (window.__dubinsShareProviders = window.__dubinsShareProviders || []).push({
    get: function () {
      return {
        targets: state.targets.map(function (t) { return [Math.round(t.x), Math.round(t.y)]; })
      };
    },
    set: function (p, params) {
      var raw = params ? params.get('targets') : p.targets;
      if (typeof raw !== 'string' || !raw) return;
      var rows = raw.split(';');
      var pts = [];
      for (var i = 0; i < rows.length; i++) {
        var xy = rows[i].split(',').map(Number);
        if (xy.length === 2 && Number.isFinite(xy[0]) && Number.isFinite(xy[1])) {
          pts.push({
            x: Math.max(-WORLD_LIMIT, Math.min(WORLD_LIMIT, xy[0])),
            y: Math.max(-WORLD_LIMIT, Math.min(WORLD_LIMIT, xy[1]))
          });
        }
      }
      if (pts.length >= 3 && pts.length <= 10) {
        state.targets = pts;
        solveNow(false);
      }
    }
  });
  if (window.DubinsShare && window.DubinsShare.sync) window.DubinsShare.sync();

  // Keyboard accessibility markers for target centers
  (window.__dubinsA11yMarkers = window.__dubinsA11yMarkers || []).push({
    canvas: canvas,
    getMarkers: function () {
      return state.targets.map(function (pt, idx) {
        return {
          id: 'target-' + idx,
          label: 'Target disk ' + (idx + 1),
          step: 20,
          fineStep: 5,
          canRotate: false,
          screen: function () { return toScreen(state.targets[idx]); },
          pos: function () { return state.targets[idx]; },
          move: function (dx, dy) {
            state.targets[idx] = {
              x: Math.max(-WORLD_LIMIT, Math.min(WORLD_LIMIT, Math.round(state.targets[idx].x + dx))),
              y: Math.max(-WORLD_LIMIT, Math.min(WORLD_LIMIT, Math.round(state.targets[idx].y + dy)))
            };
            solveNow(false);
          }
        };
      });
    }
  });
  if (window.DubinsA11y && window.DubinsA11y.flush) window.DubinsA11y.flush();

  window.addEventListener('resize', resize);
  if (typeof ResizeObserver !== 'undefined') {
    new ResizeObserver(resize).observe(canvas);
  }
  if (typeof MutationObserver !== 'undefined') {
    new MutationObserver(function () { render(); }).observe(document.documentElement, {
      attributes: true,
      attributeFilter: ['data-theme', 'class']
    });
  }

  window.DynamicDTSPNApp = {
    getState: function () { return state; },
    getResult: function () { return res; },
    buildCsv: buildCustomCsv,
    loadPreset: loadPreset,
    solveNow: solveNow
  };

  resize();
  solveNow(false);
})();
