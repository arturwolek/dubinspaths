// Interactive visualizer for wind-aware non-convex polygon survey coverage
// with exact trochoidal turns and bottom-up DP cell recombination
// (Coombes, Fletcher, Chen, and Liu, Sensors 2018).

(function () {
  'use strict';

  var WC = window.WindCoverage;
  if (!WC) return;

  var $ = function (id) { return document.getElementById(id); };
  var canvas = $('canvas');
  var ctx = canvas.getContext('2d');
  var angleCanvas = $('angle-canvas');
  var actx = angleCanvas.getContext('2d');

  var TAU = 2 * Math.PI;
  var DEG2RAD = Math.PI / 180;
  var RAD2DEG = 180 / Math.PI;
  var WORLD_LIMIT = 275;

  var CELL_FILLS_LIGHT = [
    'rgba(11, 83, 148, 0.13)',
    'rgba(46, 107, 48, 0.14)',
    'rgba(164, 69, 15, 0.12)',
    'rgba(106, 61, 154, 0.13)',
    'rgba(181, 127, 20, 0.14)',
    'rgba(22, 128, 138, 0.13)'
  ];
  var CELL_FILLS_DARK = [
    'rgba(100, 175, 245, 0.16)',
    'rgba(110, 200, 120, 0.16)',
    'rgba(235, 138, 82, 0.15)',
    'rgba(182, 136, 232, 0.16)',
    'rgba(232, 190, 92, 0.16)',
    'rgba(86, 204, 212, 0.16)'
  ];

  var state = {
    preset: 'l-field',
    polygon: WC.clonePoly(WC.PRESETS['l-field'].polygon),
    va: WC.DEFAULT_VA,
    windRatio: WC.PRESETS['l-field'].defaultWindRatio,
    windDirDeg: WC.PRESETS['l-field'].defaultWindDirDeg,
    R: WC.PRESETS['l-field'].defaultR,
    swath: WC.PRESETS['l-field'].defaultSwath,
    angleMode: 'auto',
    manualAngleDeg: 90,
    allowExternal: true,
    showBaseline: false,
    showCells: true,
    currentT: 0,
    playing: false
  };

  var res = null;
  var activeSamples = [];
  var baselineSamples = [];
  var view = { minX: -270, maxX: 270, minY: -240, maxY: 240, scale: 1, ox: 0, oy: 0 };
  var dragVert = -1;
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
      accent: get('--accent', '#a4450f'),
      accent2: get('--accent2', '#0b5394'),
      ok: get('--ok', '#2e6b30'),
      retTrack: isDark ? '#58c4c8' : '#1b727a',
      transit: isDark ? '#d094ff' : '#6c2b9e',
      baseline: isDark ? 'rgba(210, 210, 210, 0.45)' : 'rgba(90, 90, 90, 0.42)',
      cellFills: isDark ? CELL_FILLS_DARK : CELL_FILLS_LIGHT
    };
  }

  function mainSize() {
    return canvas.clientWidth || 520;
  }

  function computeView() {
    var w = mainSize();
    var minX = -245, maxX = 245, minY = -210, maxY = 210;
    for (var i = 0; i < state.polygon.length; i++) {
      var p = state.polygon[i];
      if (p.x - 45 < minX) minX = p.x - 45;
      if (p.x + 45 > maxX) maxX = p.x + 45;
      if (p.y - 45 < minY) minY = p.y - 45;
      if (p.y + 45 > maxY) maxY = p.y + 45;
    }
    for (var k = 0; k < activeSamples.length; k += 2) {
      var sp = activeSamples[k];
      if (sp.x - 24 < minX) minX = sp.x - 24;
      if (sp.x + 24 > maxX) maxX = sp.x + 24;
      if (sp.y - 24 < minY) minY = sp.y - 24;
      if (sp.y + 24 > maxY) maxY = sp.y + 24;
    }
    var spanX = Math.max(200, maxX - minX);
    var spanY = Math.max(200, maxY - minY);
    var span = Math.max(spanX, spanY);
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
    var aw = angleCanvas.clientWidth || w;
    var ah = angleCanvas.clientHeight || 152;
    if (aw > 0 && ah > 0) {
      angleCanvas.width = Math.round(aw * dpr);
      angleCanvas.height = Math.round(ah * dpr);
      actx.setTransform(dpr, 0, 0, dpr, 0, 0);
    }
    computeView();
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
    var maxT = (res && res.activePlan && res.activePlan.totalTime > 0) ? res.activePlan.totalTime : 100;
    var simSpeed = Math.max(10, maxT / 18);
    state.currentT += dt * simSpeed;
    if (state.currentT >= maxT) {
      state.currentT = maxT;
      $('time-slider').value = state.currentT.toFixed(1);
      render();
      stopAnim();
      return;
    }
    $('time-slider').value = state.currentT.toFixed(1);
    render();
    rafId = requestAnimationFrame(stepAnim);
  }

  function togglePlay() {
    if (state.playing) {
      stopAnim();
      return;
    }
    var maxT = (res && res.activePlan && res.activePlan.totalTime > 0) ? res.activePlan.totalTime : 100;
    if (state.currentT >= maxT - 0.2) state.currentT = 0;
    state.playing = true;
    lastFrame = 0;
    $('play-btn').textContent = 'Pause';
    rafId = requestAnimationFrame(stepAnim);
  }

  function syncLabels() {
    $('wind-ratio-val').textContent = state.windRatio.toFixed(2);
    $('wind-dir-val').textContent = state.windDirDeg.toFixed(0) + ' deg';
    $('radius-val').textContent = state.R.toFixed(0) + ' m';
    $('swath-val').textContent = state.swath.toFixed(0) + ' m';
    $('manual-angle-val').textContent = state.manualAngleDeg.toFixed(0) + ' deg';
    $('time-val').textContent = state.currentT.toFixed(1) + ' s';
    var manWrap = $('manual-angle-wrap');
    if (manWrap) manWrap.style.opacity = state.angleMode === 'manual' ? '1' : '0.62';
  }

  function updateReadout() {
    syncLabels();
    if (!res || !res.activePlan) return;
    var ap = res.activePlan;
    var opt = res.optimalPlan;
    var base = res.baselinePlan;

    $('time-out').textContent = ap.totalTime.toFixed(1) + ' s';
    $('split-out').textContent = ap.sweepTime.toFixed(1) + ' s sweep / ' +
      ap.turnTime.toFixed(1) + ' s turns / ' + ap.transitTime.toFixed(1) + ' s transit';
    $('cells-out').textContent = ap.numCells + ' cell' + (ap.numCells === 1 ? '' : 's') +
      (ap.externalUsed > 0 ? ' (ext. bridge)' : '') + ', ' + ap.numTracks + ' tracks';

    var optStr = opt ? opt.thetaDeg.toFixed(0) + ' deg' : '-';
    var baseStr = base ? base.thetaDeg.toFixed(0) + ' deg' : '-';
    if (state.angleMode === 'manual') {
      $('angle-out').textContent = ap.thetaDeg.toFixed(0) + ' deg manual (opt ' + optStr + ', MSA ' + baseStr + ')';
    } else {
      $('angle-out').textContent = optStr + ' (MSA ' + baseStr + ', wind-perp ' + res.perpWindDeg.toFixed(0) + ' deg)';
    }

    if (base) {
      var sign = res.savingsSec >= 0 ? '-' : '+';
      $('savings-out').textContent = sign + Math.abs(res.savingsSec).toFixed(1) + ' s (' +
        (res.savingsPct >= 0 ? res.savingsPct.toFixed(1) + '% faster' : Math.abs(res.savingsPct).toFixed(1) + '% slower') +
        ' vs MSA ' + base.totalTime.toFixed(1) + ' s)';
    } else {
      $('savings-out').textContent = '-';
    }

    $('solve-out').textContent = res.solveMs.toFixed(1) + ' ms';
  }

  function solveNow() {
    var manual = state.angleMode === 'manual' ? state.manualAngleDeg : null;
    res = WC.solve({
      polygon: state.polygon,
      va: state.va,
      windRatio: state.windRatio,
      windDirDeg: state.windDirDeg,
      R: state.R,
      swath: state.swath,
      allowExternal: state.allowExternal,
      manualAngleDeg: manual
    });

    if (res && res.activePlan) {
      activeSamples = WC.sampleTrajectory(res.activePlan, res.va, res.R, res.wx, res.wy, 1.4, 0.22);
      if (state.angleMode === 'auto' && res.optimalPlan) {
        state.manualAngleDeg = Math.round(res.optimalPlan.thetaDeg);
        $('manual-angle').value = String(state.manualAngleDeg);
      }
    } else {
      activeSamples = [];
    }

    if (res && res.baselinePlan) {
      baselineSamples = WC.sampleTrajectory(res.baselinePlan, res.va, res.R, res.wx, res.wy, 2.0, 0.35);
    } else {
      baselineSamples = [];
    }

    var maxT = (res && res.activePlan && res.activePlan.totalTime > 0.1) ? res.activePlan.totalTime : 100;
    var slider = $('time-slider');
    slider.max = maxT.toFixed(1);
    if (state.currentT > maxT) state.currentT = 0;
    slider.value = state.currentT.toFixed(1);

    computeView();
    updateReadout();
    render();
    if (window.DubinsA11y && window.DubinsA11y.sync) window.DubinsA11y.sync();
  }

  function loadPreset(key) {
    var pr = WC.PRESETS[key] || WC.PRESETS['l-field'];
    state.preset = key;
    state.polygon = WC.clonePoly(pr.polygon);
    state.windRatio = pr.defaultWindRatio;
    state.windDirDeg = pr.defaultWindDirDeg;
    state.R = pr.defaultR;
    state.swath = pr.defaultSwath;
    state.angleMode = 'auto';
    state.currentT = 0;
    $('preset').value = key;
    $('wind-ratio').value = String(state.windRatio);
    $('wind-dir').value = String(state.windDirDeg);
    $('radius').value = String(state.R);
    $('swath').value = String(state.swath);
    $('angle-mode').value = 'auto';
    stopAnim();
    solveNow();
  }

  function drawArrow(c, x1, y1, x2, y2, color, width, headLen) {
    var dx = x2 - x1;
    var dy = y2 - y1;
    var len = Math.hypot(dx, dy);
    if (len < 2) return;
    var ux = dx / len;
    var uy = dy / len;
    var head = Math.min(headLen || 8, len * 0.45);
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

  function drawPolyPath(c, pts) {
    if (!pts || !pts.length) return;
    c.beginPath();
    for (var i = 0; i < pts.length; i++) {
      var sp = toScreen(pts[i]);
      if (i === 0) c.moveTo(sp.x, sp.y);
      else c.lineTo(sp.x, sp.y);
    }
    c.closePath();
  }

  function drawWindField(colors) {
    if (!res || res.windSpeed < 0.05) return;
    var w = mainSize();
    var stepPx = Math.max(72, Math.round(w / 6));
    var arrowLen = 12 + 24 * (state.windRatio / 0.75);
    var ux = Math.cos(res.windDir);
    var uy = -Math.sin(res.windDir); // screen y points down

    ctx.save();
    ctx.globalAlpha = colors.isDark ? 0.25 : 0.24;
    for (var sy = stepPx * 0.55; sy < w - 16; sy += stepPx) {
      for (var sx = stepPx * 0.55; sx < w - 16; sx += stepPx) {
        var x1 = sx - 0.5 * arrowLen * ux;
        var y1 = sy - 0.5 * arrowLen * uy;
        var x2 = sx + 0.5 * arrowLen * ux;
        var y2 = sy + 0.5 * arrowLen * uy;
        drawArrow(ctx, x1, y1, x2, y2, colors.accent2, 1.3, 5.5);
      }
    }
    ctx.restore();
  }

  function drawAircraft(veh, colors) {
    var sp = toScreen(veh);
    var bodyLen = 13;

    // Ground velocity vector (course) in blue
    var vgLen = 16 + 18 * (veh.vg / (state.va * 1.5));
    var gx = sp.x + vgLen * Math.cos(veh.course);
    var gy = sp.y - vgLen * Math.sin(veh.course);
    drawArrow(ctx, sp.x, sp.y, gx, gy, colors.accent2, 2.0, 6.5);

    // Air-relative heading vector (va) in orange
    var vaLen = 26;
    var hx = sp.x + vaLen * Math.cos(veh.heading);
    var hy = sp.y - vaLen * Math.sin(veh.heading);
    drawArrow(ctx, sp.x, sp.y, hx, hy, colors.accent, 2.0, 6.5);

    // Fixed-wing airplane silhouette aligned with air-relative heading
    ctx.save();
    ctx.translate(sp.x, sp.y);
    ctx.rotate(-veh.heading);

    ctx.fillStyle = colors.accent;
    ctx.strokeStyle = colors.panel;
    ctx.lineWidth = 1.4;
    ctx.beginPath();
    // Nose
    ctx.moveTo(bodyLen, 0);
    // Fuselage to right wing
    ctx.lineTo(3, 2.2);
    ctx.lineTo(-1, 12.5);
    ctx.lineTo(-4.5, 12.5);
    ctx.lineTo(-3, 2.2);
    // Tail
    ctx.lineTo(-9, 1.8);
    ctx.lineTo(-11.5, 5.5);
    ctx.lineTo(-13, 5.5);
    ctx.lineTo(-11.5, 0);
    ctx.lineTo(-13, -5.5);
    ctx.lineTo(-11.5, -5.5);
    ctx.lineTo(-9, -1.8);
    // Left wing
    ctx.lineTo(-3, -2.2);
    ctx.lineTo(-4.5, -12.5);
    ctx.lineTo(-1, -12.5);
    ctx.lineTo(3, -2.2);
    ctx.closePath();
    ctx.fill();
    ctx.stroke();
    ctx.restore();
  }

  function renderMain(colors) {
    var w = mainSize();
    ctx.clearRect(0, 0, w, w);
    ctx.fillStyle = colors.bg;
    ctx.fillRect(0, 0, w, w);

    // Subtle 100 m world grid
    ctx.save();
    ctx.strokeStyle = colors.border;
    ctx.lineWidth = 0.8;
    ctx.globalAlpha = 0.42;
    var gxStart = Math.ceil(view.minX / 100) * 100;
    for (var gx = gxStart; gx <= view.maxX; gx += 100) {
      var sx = toScreen({ x: gx, y: 0 }).x;
      ctx.beginPath();
      ctx.moveTo(sx, 0);
      ctx.lineTo(sx, w);
      ctx.stroke();
    }
    var gyStart = Math.ceil(view.minY / 100) * 100;
    for (var gy = gyStart; gy <= view.maxY; gy += 100) {
      var sy = toScreen({ x: 0, y: gy }).y;
      ctx.beginPath();
      ctx.moveTo(0, sy);
      ctx.lineTo(w, sy);
      ctx.stroke();
    }
    ctx.restore();

    // Background wind vector field
    drawWindField(colors);

    var plan = res ? res.activePlan : null;

    // 1. Decomposed convex sub-cells (tinted distinctly)
    if (state.showCells && plan && plan.cells.length) {
      for (var ci = 0; ci < plan.cells.length; ci++) {
        var cell = plan.cells[ci];
        ctx.save();
        drawPolyPath(ctx, cell.polyWorld);
        ctx.fillStyle = colors.cellFills[ci % colors.cellFills.length];
        ctx.fill();
        ctx.strokeStyle = colors.ok;
        ctx.lineWidth = 1.6;
        ctx.setLineDash([5, 4]);
        ctx.stroke();
        ctx.setLineDash([]);

        // Cell label at centroid
        var cx = 0, cy = 0;
        for (var vi = 0; vi < cell.polyWorld.length; vi++) {
          cx += cell.polyWorld[vi].x;
          cy += cell.polyWorld[vi].y;
        }
        cx /= cell.polyWorld.length;
        cy /= cell.polyWorld.length;
        var cp = toScreen({ x: cx, y: cy });
        ctx.font = '600 11px ui-monospace, Menlo, Consolas, monospace';
        ctx.fillStyle = colors.ok;
        ctx.textAlign = 'center';
        ctx.textBaseline = 'middle';
        ctx.globalAlpha = 0.85;
        ctx.fillText('C' + (ci + 1), cp.x, cp.y);
        ctx.restore();
      }
    }

    // 2. Convex hull outline (subtle dotted if external cells used)
    if (res && res.hull && state.allowExternal && plan && plan.externalUsed > 0) {
      ctx.save();
      drawPolyPath(ctx, res.hull);
      ctx.strokeStyle = colors.inkFaint;
      ctx.lineWidth = 1.1;
      ctx.setLineDash([3, 4]);
      ctx.stroke();
      ctx.setLineDash([]);
      ctx.restore();
    }

    // 3. Survey ROI polygon boundary
    ctx.save();
    drawPolyPath(ctx, state.polygon);
    if (!state.showCells) {
      ctx.fillStyle = colors.isDark ? 'rgba(255,255,255,0.05)' : 'rgba(201,195,181,0.22)';
      ctx.fill();
    }
    ctx.strokeStyle = colors.ink;
    ctx.lineWidth = 2.0;
    ctx.stroke();
    ctx.restore();

    // 4. Optional zero-wind MSA baseline trajectory overlay
    if (state.showBaseline && baselineSamples.length > 1) {
      ctx.save();
      ctx.strokeStyle = colors.baseline;
      ctx.lineWidth = 1.6;
      ctx.setLineDash([5, 4]);
      ctx.beginPath();
      for (var bi = 0; bi < baselineSamples.length; bi++) {
        var bp = toScreen(baselineSamples[bi]);
        if (bi === 0) ctx.moveTo(bp.x, bp.y);
        else ctx.lineTo(bp.x, bp.y);
      }
      ctx.stroke();
      ctx.setLineDash([]);
      ctx.restore();
    }

    // 5. Active mission sweep tracks and exact trochoidal turns
    if (plan && plan.segments.length) {
      for (var si = 0; si < plan.segments.length; si++) {
        var seg = plan.segments[si];
        if (seg.kind === 'sweep') {
          var pA = toScreen(seg.start);
          var pB = toScreen(seg.end);
          var segColor = seg.legType === 'sweep_out' ? colors.accent2 : colors.retTrack;
          ctx.save();
          ctx.strokeStyle = segColor;
          ctx.lineWidth = 2.3;
          ctx.beginPath();
          ctx.moveTo(pA.x, pA.y);
          ctx.lineTo(pB.x, pB.y);
          ctx.stroke();

          // Direction chevron at midpoint
          var mx = 0.5 * (pA.x + pB.x);
          var my = 0.5 * (pA.y + pB.y);
          var dx = pB.x - pA.x;
          var dy = pB.y - pA.y;
          var dLen = Math.hypot(dx, dy);
          if (dLen > 22) {
            var ux = dx / dLen;
            var uy = dy / dLen;
            var ch = 5.5;
            ctx.fillStyle = segColor;
            ctx.beginPath();
            ctx.moveTo(mx + ux * ch, my + uy * ch);
            ctx.lineTo(mx - ux * ch * 0.7 - uy * ch * 0.65, my - uy * ch * 0.7 + ux * ch * 0.65);
            ctx.lineTo(mx - ux * ch * 0.7 + uy * ch * 0.65, my - uy * ch * 0.7 - ux * ch * 0.65);
            ctx.closePath();
            ctx.fill();
          }
          ctx.restore();
        } else {
          var nSteps = Math.max(12, Math.ceil(seg.dt / 0.18));
          ctx.save();
          ctx.strokeStyle = seg.legType === 'transit' ? colors.transit : colors.accent;
          ctx.lineWidth = seg.legType === 'transit' ? 2.1 : 1.9;
          if (seg.legType === 'transit') ctx.setLineDash([6, 3]);
          ctx.beginPath();
          for (var k = 0; k <= nSteps; k++) {
            var tau = (seg.dt * k) / nSteps;
            var pt = WC.evalTrochoid(seg.turn, tau, res.va, res.R, res.wx, res.wy);
            var sp = toScreen(pt);
            if (k === 0) ctx.moveTo(sp.x, sp.y);
            else ctx.lineTo(sp.x, sp.y);
          }
          ctx.stroke();
          ctx.setLineDash([]);
          ctx.restore();
        }
      }

      // Start and finish markers
      var startPt = toScreen(WC.stateAtTime(plan, 0, res.va, res.R, res.wx, res.wy));
      var endPt = toScreen(WC.stateAtTime(plan, plan.totalTime, res.va, res.R, res.wx, res.wy));
      ctx.save();
      ctx.fillStyle = colors.ok;
      ctx.strokeStyle = colors.panel;
      ctx.lineWidth = 1.8;
      ctx.beginPath();
      ctx.arc(startPt.x, startPt.y, 5.2, 0, TAU);
      ctx.fill();
      ctx.stroke();

      ctx.fillStyle = colors.accent;
      ctx.beginPath();
      ctx.rect(endPt.x - 4.5, endPt.y - 4.5, 9, 9);
      ctx.fill();
      ctx.stroke();
      ctx.restore();
    }

    // 6. Draggable polygon vertices
    for (var vi2 = 0; vi2 < state.polygon.length; vi2++) {
      var vp = toScreen(state.polygon[vi2]);
      ctx.save();
      ctx.fillStyle = dragVert === vi2 ? colors.accent : colors.panel;
      ctx.strokeStyle = colors.ink;
      ctx.lineWidth = 1.8;
      ctx.beginPath();
      ctx.arc(vp.x, vp.y, 5.0, 0, TAU);
      ctx.fill();
      ctx.stroke();
      ctx.restore();
    }

    // 7. Animated fixed-wing aircraft showing crabbed heading vs ground velocity
    if (plan && res) {
      var veh = WC.stateAtTime(plan, state.currentT, res.va, res.R, res.wx, res.wy);
      if (veh) {
        drawAircraft(veh, colors);
        var crabDeg = veh.crab * RAD2DEG;
        var legLabel = veh.legType === 'sweep_out' ? 'sweep (out)'
          : veh.legType === 'sweep_ret' ? 'sweep (ret)'
          : veh.legType === 'transit' ? 'cell transit' : 'trochoid turn';
        $('veh-out').textContent = legLabel + ', vg = ' + veh.vg.toFixed(1) +
          ' m/s, crab = ' + (crabDeg >= 0 ? '+' : '') + crabDeg.toFixed(1) + ' deg';
      }
    }

    // 8. Corner legend badges (Wind + Scale bar)
    ctx.save();
    ctx.font = '600 12px ui-monospace, Menlo, Consolas, monospace';
    ctx.fillStyle = colors.inkDim;
    ctx.textAlign = 'left';
    ctx.fillText('t = ' + state.currentT.toFixed(1) + ' s', 10, 18);

    // Wind compass badge in top-right
    var bx = w - 26;
    var by = 26;
    ctx.fillStyle = colors.panel;
    ctx.strokeStyle = colors.border;
    ctx.lineWidth = 1.2;
    ctx.beginPath();
    ctx.arc(bx, by, 17, 0, TAU);
    ctx.fill();
    ctx.stroke();
    if (res && res.windSpeed > 0.05) {
      var wl = 11;
      var wux = Math.cos(res.windDir);
      var wuy = -Math.sin(res.windDir);
      drawArrow(ctx, bx - wl * 0.65 * wux, by - wl * 0.65 * wuy,
        bx + wl * 0.85 * wux, by + wl * 0.85 * wuy, colors.accent2, 2.0, 5.5);
    } else {
      ctx.fillStyle = colors.inkFaint;
      ctx.font = '600 9px sans-serif';
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillText('0', bx, by);
    }
    ctx.font = '600 11px ui-monospace, Menlo, Consolas, monospace';
    ctx.fillStyle = colors.inkDim;
    ctx.textAlign = 'right';
    ctx.textBaseline = 'alphabetic';
    ctx.fillText('wind ' + state.windRatio.toFixed(2) + ' Va', bx - 22, 22);
    ctx.fillStyle = colors.inkFaint;
    ctx.fillText(state.windDirDeg.toFixed(0) + ' deg', bx - 22, 35);

    // 100 m scale bar in bottom-left
    var barPx = 100 * view.scale;
    var barX = 12;
    var barY = w - 14;
    ctx.strokeStyle = colors.inkDim;
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(barX, barY);
    ctx.lineTo(barX + barPx, barY);
    ctx.moveTo(barX, barY - 4);
    ctx.lineTo(barX, barY + 4);
    ctx.moveTo(barX + barPx, barY - 4);
    ctx.lineTo(barX + barPx, barY + 4);
    ctx.stroke();
    ctx.font = '600 11px ui-monospace, Menlo, Consolas, monospace';
    ctx.fillStyle = colors.inkDim;
    ctx.textAlign = 'left';
    ctx.fillText('100 m', barX, barY - 7);
    ctx.restore();
  }

  function renderAnglePlot(colors) {
    var w = angleCanvas.clientWidth || mainSize();
    var h = angleCanvas.clientHeight || 152;
    actx.clearRect(0, 0, w, h);
    actx.fillStyle = colors.bg;
    actx.fillRect(0, 0, w, h);

    var padL = 48;
    var padR = 14;
    var padT = 24;
    var padB = 26;
    var plotW = Math.max(40, w - padL - padR);
    var plotH = Math.max(30, h - padT - padB);

    actx.font = '600 12px sans-serif';
    actx.fillStyle = colors.inkDim;
    actx.textAlign = 'left';
    actx.fillText('Mission flight time T(theta_s) vs. sweep angle (click to test)', padL, 15);

    if (!res || !res.angleCurve || !res.angleCurve.length) return;

    var curve = res.angleCurve;
    var minT = Infinity;
    var maxT = -Infinity;
    for (var i = 0; i < curve.length; i++) {
      if (curve[i].ftiwTime < minT) minT = curve[i].ftiwTime;
      if (curve[i].ftiwTime > maxT) maxT = curve[i].ftiwTime;
    }
    if (res.optimalPlan && res.optimalPlan.totalTime < minT) minT = res.optimalPlan.totalTime;
    if (res.baselinePlan && res.baselinePlan.totalTime > maxT) maxT = res.baselinePlan.totalTime;
    if (res.activePlan) {
      if (res.activePlan.totalTime < minT) minT = res.activePlan.totalTime;
      if (res.activePlan.totalTime > maxT) maxT = res.activePlan.totalTime;
    }
    var spanT = Math.max(20, maxT - minT);
    var yMin = Math.max(0, minT - 0.12 * spanT);
    var yMax = maxT + 0.14 * spanT;

    var xOf = function (deg) { return padL + (deg / 180) * plotW; };
    var yOf = function (t) { return padT + (1 - (t - yMin) / (yMax - yMin)) * plotH; };

    // Frame
    actx.strokeStyle = colors.border;
    actx.lineWidth = 1;
    actx.strokeRect(padL, padT, plotW, plotH);

    // Subtle 45 deg grid lines
    actx.save();
    actx.strokeStyle = colors.border;
    actx.globalAlpha = 0.5;
    for (var gd = 45; gd < 180; gd += 45) {
      var gx = xOf(gd);
      actx.beginPath();
      actx.moveTo(gx, padT);
      actx.lineTo(gx, padT + plotH);
      actx.stroke();
    }
    actx.restore();

    // Wind-perpendicular reference line (Theorem 1)
    if (res.windSpeed > 0.05) {
      var pxPerp = xOf(res.perpWindDeg);
      actx.save();
      actx.strokeStyle = colors.ok;
      actx.lineWidth = 1.4;
      actx.setLineDash([4, 3]);
      actx.beginPath();
      actx.moveTo(pxPerp, padT);
      actx.lineTo(pxPerp, padT + plotH);
      actx.stroke();
      actx.setLineDash([]);
      actx.font = '600 10px ui-monospace, Menlo, Consolas, monospace';
      actx.fillStyle = colors.ok;
      actx.textAlign = pxPerp > padL + plotW - 55 ? 'right' : 'left';
      actx.fillText('perp wind', pxPerp + (pxPerp > padL + plotW - 55 ? -4 : 4), padT + 11);
      actx.restore();
    }

    // Zero-wind MSA baseline marker line
    if (res.baselinePlan) {
      var bx = xOf(res.baselinePlan.thetaDeg);
      var by = yOf(res.baselinePlan.totalTime);
      actx.save();
      actx.strokeStyle = colors.inkFaint;
      actx.lineWidth = 1.2;
      actx.setLineDash([3, 3]);
      actx.beginPath();
      actx.moveTo(bx, padT);
      actx.lineTo(bx, padT + plotH);
      actx.stroke();
      actx.setLineDash([]);
      actx.fillStyle = colors.inkFaint;
      actx.beginPath();
      actx.arc(bx, by, 4.0, 0, TAU);
      actx.fill();
      actx.restore();
    }

    // FTIW curve (periodic across 0..180 deg)
    actx.save();
    actx.strokeStyle = colors.accent2;
    actx.lineWidth = 2.0;
    actx.beginPath();
    for (var j = 0; j < curve.length; j++) {
      var cx = xOf(curve[j].deg);
      var cy = yOf(curve[j].ftiwTime);
      if (j === 0) actx.moveTo(cx, cy);
      else actx.lineTo(cx, cy);
    }
    actx.lineTo(xOf(180), yOf(curve[0].ftiwTime));
    actx.stroke();
    actx.restore();

    // Optimal FTIW point
    if (res.optimalPlan) {
      var ox = xOf(res.optimalPlan.thetaDeg);
      var oy = yOf(res.optimalPlan.totalTime);
      actx.save();
      actx.fillStyle = colors.accent;
      actx.strokeStyle = colors.panel;
      actx.lineWidth = 1.8;
      actx.beginPath();
      actx.arc(ox, oy, 5.0, 0, TAU);
      actx.fill();
      actx.stroke();
      actx.restore();
    }

    // Manual override cursor if active
    if (state.angleMode === 'manual' && res.activePlan) {
      var mx = xOf(res.activePlan.thetaDeg);
      var my = yOf(res.activePlan.totalTime);
      actx.save();
      actx.strokeStyle = colors.ink;
      actx.lineWidth = 1.3;
      actx.beginPath();
      actx.moveTo(mx, padT);
      actx.lineTo(mx, padT + plotH);
      actx.stroke();
      actx.fillStyle = colors.accent2;
      actx.strokeStyle = colors.panel;
      actx.lineWidth = 1.6;
      actx.beginPath();
      actx.arc(mx, my, 4.5, 0, TAU);
      actx.fill();
      actx.stroke();
      actx.restore();
    }

    // Axis ticks
    actx.font = '11px ui-monospace, Menlo, Consolas, monospace';
    actx.fillStyle = colors.inkFaint;
    actx.textAlign = 'right';
    actx.fillText(Math.round(yMax) + 's', padL - 5, padT + 9);
    actx.fillText(Math.round(yMin) + 's', padL - 5, padT + plotH);
    actx.textAlign = 'center';
    actx.fillText('0 deg', xOf(0) + 12, h - 7);
    actx.fillText('90 deg', xOf(90), h - 7);
    actx.fillText('180 deg', xOf(180) - 18, h - 7);
  }

  function render() {
    var colors = themeColors();
    renderMain(colors);
    renderAnglePlot(colors);
    syncLabels();
  }

  function pointerCoords(ev, el) {
    var rect = el.getBoundingClientRect();
    return { x: ev.clientX - rect.left, y: ev.clientY - rect.top };
  }

  // Drag polygon vertices on main canvas
  canvas.addEventListener('pointerdown', function (ev) {
    var pt = pointerCoords(ev, canvas);
    var bestIdx = -1;
    var bestD = 16;
    for (var i = 0; i < state.polygon.length; i++) {
      var sp = toScreen(state.polygon[i]);
      var d = Math.hypot(pt.x - sp.x, pt.y - sp.y);
      if (d < bestD) {
        bestD = d;
        bestIdx = i;
      }
    }
    if (bestIdx < 0) return;
    stopAnim();
    dragVert = bestIdx;
    canvas.setPointerCapture(ev.pointerId);
    ev.preventDefault();
  });

  canvas.addEventListener('pointermove', function (ev) {
    if (dragVert < 0) return;
    var pt = pointerCoords(ev, canvas);
    var wp = toWorld(pt.x, pt.y);
    var nx = Math.max(-WORLD_LIMIT, Math.min(WORLD_LIMIT, Math.round(wp.x)));
    var ny = Math.max(-WORLD_LIMIT, Math.min(WORLD_LIMIT, Math.round(wp.y)));
    var cand = WC.clonePoly(state.polygon);
    cand[dragVert] = { x: nx, y: ny };
    if (WC.isSimplePolygon(cand)) {
      state.polygon = cand;
      if (!canvas._vertRaf) {
        canvas._vertRaf = true;
        requestAnimationFrame(function () { canvas._vertRaf = false; solveNow(); });
      }
    }
  });

  function endVertDrag(ev) {
    if (dragVert < 0) return;
    dragVert = -1;
    if (ev && canvas.hasPointerCapture && canvas.hasPointerCapture(ev.pointerId)) {
      canvas.releasePointerCapture(ev.pointerId);
    }
  }
  canvas.addEventListener('pointerup', endVertDrag);
  canvas.addEventListener('pointercancel', endVertDrag);

  // Interactive angle selection by clicking/dragging on the T(theta_s) plot
  function selectAngleFromPlot(ev) {
    var pt = pointerCoords(ev, angleCanvas);
    var w = angleCanvas.clientWidth || mainSize();
    var padL = 48;
    var padR = 14;
    var frac = (pt.x - padL) / Math.max(1, w - padL - padR);
    frac = Math.max(0, Math.min(0.994, frac));
    var deg = Math.round(frac * 180) % 180;
    state.angleMode = 'manual';
    state.manualAngleDeg = deg;
    $('angle-mode').value = 'manual';
    $('manual-angle').value = String(deg);
    solveNow();
  }

  angleCanvas.addEventListener('pointerdown', function (ev) {
    stopAnim();
    dragPlot = true;
    angleCanvas.setPointerCapture(ev.pointerId);
    selectAngleFromPlot(ev);
  });
  angleCanvas.addEventListener('pointermove', function (ev) {
    if (dragPlot) selectAngleFromPlot(ev);
  });
  angleCanvas.addEventListener('pointerup', function (ev) {
    dragPlot = false;
    if (angleCanvas.hasPointerCapture && angleCanvas.hasPointerCapture(ev.pointerId)) {
      angleCanvas.releasePointerCapture(ev.pointerId);
    }
  });

  // Control listeners
  $('preset').addEventListener('change', function () {
    loadPreset($('preset').value);
  });

  $('wind-ratio').addEventListener('input', function () {
    state.windRatio = parseFloat($('wind-ratio').value);
    solveNow();
  });

  $('wind-dir').addEventListener('input', function () {
    state.windDirDeg = parseFloat($('wind-dir').value);
    solveNow();
  });

  $('radius').addEventListener('input', function () {
    state.R = parseFloat($('radius').value);
    solveNow();
  });

  $('swath').addEventListener('input', function () {
    state.swath = parseFloat($('swath').value);
    solveNow();
  });

  $('angle-mode').addEventListener('change', function () {
    state.angleMode = $('angle-mode').value;
    solveNow();
  });

  $('manual-angle').addEventListener('input', function () {
    state.manualAngleDeg = parseFloat($('manual-angle').value);
    state.angleMode = 'manual';
    $('angle-mode').value = 'manual';
    solveNow();
  });

  $('allow-external').addEventListener('change', function () {
    state.allowExternal = $('allow-external').checked;
    solveNow();
  });

  $('show-baseline').addEventListener('change', function () {
    state.showBaseline = $('show-baseline').checked;
    render();
  });

  $('show-cells').addEventListener('change', function () {
    state.showCells = $('show-cells').checked;
    render();
  });

  $('time-slider').addEventListener('input', function () {
    stopAnim();
    state.currentT = parseFloat($('time-slider').value);
    render();
  });

  $('play-btn').addEventListener('click', togglePlay);

  $('reset-btn').addEventListener('click', function () {
    state.allowExternal = true;
    state.showBaseline = false;
    state.showCells = true;
    $('allow-external').checked = true;
    $('show-baseline').checked = false;
    $('show-cells').checked = true;
    loadPreset(state.preset);
  });

  // Custom CSV builder with exact # frame: header and required 7 columns:
  // t,x,y,heading,course,air_curvature,leg_type
  function buildCustomCsv() {
    if (!res || !res.activePlan || !activeSamples.length) return null;
    var ap = res.activePlan;
    var lines = [];
    lines.push('# source: dubinspaths.com/wind-coverage.html');
    lines.push('# title: Wind-aware polygon survey coverage with trochoidal turns');
    lines.push('# frame: planar East-North ground coordinates (x, y) in meters; heading is air-relative aircraft heading in radians (crabbed into wind); course is ground-track velocity direction in radians; air_curvature is signed air-relative curvature kappa_a in 1/m (|kappa_a| <= 1/R)');
    lines.push('# reference: M. Coombes, T. Fletcher, W.-H. Chen, and C. Liu, "Optimal Polygon Decomposition for UAV Survey Coverage Path Planning in Wind," Sensors, vol. 18, no. 7, 2132, 2018. doi:10.3390/s18072132');
    lines.push('# parameters: preset=' + state.preset +
      ', va_mps=' + res.va.toFixed(2) +
      ', wind_ratio=' + res.windRatio.toFixed(3) +
      ', wind_dir_deg=' + res.windDirDeg.toFixed(1) +
      ', turn_radius_m=' + res.R.toFixed(2) +
      ', swath_m=' + res.swath.toFixed(2) +
      ', sweep_angle_deg=' + ap.thetaDeg.toFixed(2) +
      ', total_time_s=' + ap.totalTime.toFixed(3) +
      ', cells=' + ap.numCells +
      ', tracks=' + ap.numTracks);
    lines.push('t,x,y,heading,course,air_curvature,leg_type');
    for (var i = 0; i < activeSamples.length; i++) {
      var s = activeSamples[i];
      lines.push([
        s.t.toFixed(4),
        s.x.toFixed(4),
        s.y.toFixed(4),
        s.heading.toFixed(6),
        s.course.toFixed(6),
        s.kappaA.toFixed(6),
        s.legType
      ].join(','));
    }
    return {
      csv: lines.join('\n') + '\n',
      filename: 'wind-coverage-path.csv',
      rows: activeSamples.length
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

  // Register site CSV provider as well (export.js skips duplicate button since #export-csv-btn exists)
  (window.__dubinsCsvProviders = window.__dubinsCsvProviders || []).push(function () {
    if (!res || !res.activePlan || !activeSamples.length) return null;
    return {
      points: activeSamples.map(function (s) { return { x: s.x, y: s.y, th: s.heading }; }),
      frame: 'planar East-North ground coordinates (x, y) in meters; heading_rad is air-relative heading',
      params: {
        preset: state.preset,
        windRatio: res.windRatio.toFixed(3),
        windDirDeg: res.windDirDeg.toFixed(1),
        R: res.R.toFixed(2),
        swath: res.swath.toFixed(2),
        totalTime: res.activePlan.totalTime.toFixed(3)
      }
    };
  });

  // Shareable URL state provider (supports dragged polygon vertices)
  (window.__dubinsShareProviders = window.__dubinsShareProviders || []).push({
    get: function () {
      return {
        poly: state.polygon.map(function (p) { return [Math.round(p.x), Math.round(p.y)]; })
      };
    },
    set: function (p) {
      if (typeof p.poly === 'string' && p.poly) {
        var rows = p.poly.split(';');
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
        if (pts.length >= 3 && WC.isSimplePolygon(pts)) {
          state.polygon = pts;
          solveNow();
        }
      }
    }
  });
  if (window.DubinsShare && window.DubinsShare.sync) window.DubinsShare.sync();

  // Keyboard accessibility markers for polygon vertices
  (window.__dubinsA11yMarkers = window.__dubinsA11yMarkers || []).push({
    canvas: canvas,
    getMarkers: function () {
      return state.polygon.map(function (pt, idx) {
        return {
          id: 'v' + idx,
          label: 'Polygon vertex ' + (idx + 1),
          step: 15,
          fineStep: 5,
          screen: function () { return toScreen(state.polygon[idx]); },
          pos: function () { return state.polygon[idx]; },
          canRotate: function () { return false; },
          move: function (dx, dy) {
            var cand = WC.clonePoly(state.polygon);
            cand[idx] = {
              x: Math.max(-WORLD_LIMIT, Math.min(WORLD_LIMIT, Math.round(cand[idx].x + dx))),
              y: Math.max(-WORLD_LIMIT, Math.min(WORLD_LIMIT, Math.round(cand[idx].y + dy)))
            };
            if (WC.isSimplePolygon(cand)) {
              state.polygon = cand;
              solveNow();
            }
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

  window.WindCoverageApp = {
    getState: function () { return state; },
    getResult: function () { return res; },
    buildCsv: buildCustomCsv,
    loadPreset: loadPreset,
    solveNow: solveNow
  };

  resize();
  solveNow();
})();
