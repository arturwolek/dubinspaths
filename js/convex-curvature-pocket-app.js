// Interactive visualizer for the unique maximum subset Q(P, R) with
// bounded convex curvature (Abrahamsen and Thorup, SoCG 2016).
// Pure ASCII.

(function () {
  'use strict';

  var CCP = window.ConvexCurvaturePocket;
  if (!CCP) return;

  var $ = function (id) { return document.getElementById(id); };
  var canvas = $('canvas');
  var ctx = canvas.getContext('2d');
  var chartCanvas = $('area-chart');
  var cctx = chartCanvas ? chartCanvas.getContext('2d') : null;

  var TAU = 2 * Math.PI;
  var WORLD_LIMIT = 5.5;
  var R_MIN = 0.15;
  var R_MAX = 2.60;

  var state = {
    preset: 'l-pocket',
    polygon: CCP.clonePoly(CCP.PRESETS['l-pocket'].polygon),
    R: CCP.PRESETS['l-pocket'].defaultR,
    showInner: true,
    showDisk: true,
    showSecondary: true,
    showPasses: false,
    progress: 0,
    playing: false
  };

  var res = null;
  var curveData = [];
  var diskTrack = null;
  var view = { minX: -5.6, maxX: 5.6, minY: -5.6, maxY: 5.6, scale: 1, ox: 0, oy: 0 };
  var dragVert = -1;
  var dragChart = false;
  var rafId = 0;
  var lastFrame = 0;
  var hatchPatternCache = { key: '', pat: null };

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
      pocketFill: isDark ? 'rgba(235, 228, 214, 0.08)' : 'rgba(215, 206, 186, 0.34)',
      wasteFill: isDark ? 'rgba(232, 128, 86, 0.26)' : 'rgba(214, 102, 48, 0.22)',
      wasteStroke: isDark ? 'rgba(244, 148, 98, 0.48)' : 'rgba(186, 78, 28, 0.40)',
      qFill: isDark ? 'rgba(64, 168, 188, 0.24)' : 'rgba(20, 124, 148, 0.20)',
      qSecFill: isDark ? 'rgba(154, 126, 224, 0.24)' : 'rgba(106, 72, 168, 0.18)',
      straightStroke: isDark ? '#69b4f2' : '#0b5394',
      filletStroke: isDark ? '#f2904d' : '#c84b11',
      secStroke: isDark ? '#b794f6' : '#6c3ba8',
      innerStroke: isDark ? '#6ad478' : '#266d32',
      passStroke: isDark ? 'rgba(106, 212, 120, 0.52)' : 'rgba(38, 109, 50, 0.45)',
      diskFill: isDark ? 'rgba(242, 144, 77, 0.17)' : 'rgba(200, 75, 17, 0.14)',
      diskStroke: isDark ? '#f5a566' : '#a4450f',
      reflexDot: isDark ? '#ffd166' : '#9c5a00',
      grid: isDark ? 'rgba(255,255,255,0.06)' : 'rgba(0,0,0,0.055)'
    };
  }

  function getHatchPattern(colors) {
    var key = colors.isDark ? 'd' : 'l';
    if (hatchPatternCache.key === key && hatchPatternCache.pat) return hatchPatternCache.pat;
    var pcan = document.createElement('canvas');
    pcan.width = 12;
    pcan.height = 12;
    var pctx = pcan.getContext('2d');
    pctx.fillStyle = colors.wasteFill;
    pctx.fillRect(0, 0, 12, 12);
    pctx.strokeStyle = colors.wasteStroke;
    pctx.lineWidth = 1.2;
    pctx.beginPath();
    pctx.moveTo(-2, 14);
    pctx.lineTo(14, -2);
    pctx.moveTo(-2, 2);
    pctx.lineTo(2, -2);
    pctx.moveTo(10, 14);
    pctx.lineTo(14, 10);
    pctx.stroke();
    hatchPatternCache.key = key;
    hatchPatternCache.pat = ctx.createPattern(pcan, 'repeat');
    return hatchPatternCache.pat;
  }

  function mainSize() {
    return canvas.clientWidth || 520;
  }

  function computeView() {
    var w = mainSize();
    var minX = -5.4, maxX = 5.4, minY = -5.4, maxY = 5.4;
    for (var i = 0; i < state.polygon.length; i++) {
      var p = state.polygon[i];
      if (p.x - 0.9 < minX) minX = p.x - 0.9;
      if (p.x + 0.9 > maxX) maxX = p.x + 0.9;
      if (p.y - 0.9 < minY) minY = p.y - 0.9;
      if (p.y + 0.9 > maxY) maxY = p.y + 0.9;
    }
    var span = Math.max(4, maxX - minX, maxY - minY);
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

  // Build rolling-disk motion track along primary inner component I_1(P, R):
  // - On each straight segment of dI_1: disk center glides along segment, contact rolls on dP.
  // - At each convex corner of dI_1: disk center pauses while contact sweeps the radius-R fillet arc.
  // - On each CW reflex arc of dI_1: disk center glides along reflex arc while contact stays at reflex vertex.
  function buildDiskTrack(innerComp, R) {
    if (!innerComp || !innerComp.arcs || innerComp.arcs.length === 0) return null;
    var arcs = innerComp.arcs;
    var m = arcs.length;
    var segs = [];
    var totalLen = 0;
    for (var i = 0; i < m; i++) {
      var A = arcs[i];
      var B = arcs[(i + 1) % m];
      if (A.type === 'seg') {
        segs.push({
          kind: 'roll',
          arc: A,
          len: A.len,
          s0: totalLen
        });
        totalLen += A.len;
      } else {
        // cw-arc around reflex vertex (A.cx, A.cy)
        segs.push({
          kind: 'reflex',
          arc: A,
          len: Math.max(0.15 * R, A.len),
          s0: totalLen
        });
        totalLen += Math.max(0.15 * R, A.len);
      }
      var turn = CCP.turnAngle(A, B);
      if (turn > 1e-4) {
        var tA = CCP.arcTangentAt(A, 1);
        var tB = CCP.arcTangentAt(B, 0);
        // Outward normal from disk center to contact point is right normal (ty, -tx)
        var aStart = Math.atan2(-tA.x, tA.y);
        var pivotLen = R * turn;
        segs.push({
          kind: 'fillet',
          cx: A.tx,
          cy: A.ty,
          a0: aStart,
          da: turn,
          len: pivotLen,
          s0: totalLen
        });
        totalLen += pivotLen;
      }
    }
    return { segs: segs, totalLen: totalLen, R: R };
  }

  function evalDiskTrack(track, uNorm) {
    if (!track || track.totalLen <= 1e-9) return null;
    var s = (((uNorm % 1) + 1) % 1) * track.totalLen;
    var segs = track.segs;
    for (var i = 0; i < segs.length; i++) {
      var sg = segs[i];
      if (s <= sg.s0 + sg.len + 1e-9 || i === segs.length - 1) {
        var t = Math.max(0, Math.min(1, (s - sg.s0) / Math.max(1e-9, sg.len)));
        if (sg.kind === 'roll') {
          var c = CCP.arcPointAt(sg.arc, t);
          var tg = CCP.arcTangentAt(sg.arc, t);
          // Right normal points from inner center outward to dP
          var rx = tg.y, ry = -tg.x;
          return {
            cx: c.x, cy: c.y,
            px: c.x + track.R * rx, py: c.y + track.R * ry,
            theta: Math.atan2(tg.y, tg.x),
            mode: 'straight'
          };
        }
        if (sg.kind === 'reflex') {
          var cr = CCP.arcPointAt(sg.arc, t);
          return {
            cx: cr.x, cy: cr.y,
            px: sg.arc.cx, py: sg.arc.cy,
            theta: Math.atan2(cr.y - sg.arc.cy, cr.x - sg.arc.cx) - Math.PI / 2,
            mode: 'reflex'
          };
        }
        // fillet pivot
        var ang = sg.a0 + t * sg.da;
        return {
          cx: sg.cx, cy: sg.cy,
          px: sg.cx + track.R * Math.cos(ang),
          py: sg.cy + track.R * Math.sin(ang),
          theta: ang + Math.PI / 2,
          mode: 'fillet_arc'
        };
      }
    }
    return null;
  }

  function computeAreaCurve() {
    curveData = [];
    var nPts = 36;
    for (var i = 0; i <= nPts; i++) {
      var r = R_MIN + (R_MAX - R_MIN) * (i / nPts);
      var sol = CCP.solve({ polygon: state.polygon, R: r, includePasses: false });
      curveData.push({
        R: r,
        qArea: sol.totalQArea,
        oArea: sol.doubleOffsetArea,
        qComps: sol.qComponents.length,
        iComps: sol.innerComponents.length
      });
    }
  }

  function solveNow(recomputeCurve) {
    res = CCP.solve({
      polygon: state.polygon,
      R: state.R,
      includePasses: state.showPasses
    });
    if (res.innerComponents.length > 0) {
      diskTrack = buildDiskTrack(res.innerComponents[0], res.R);
    } else {
      diskTrack = null;
    }
    if (recomputeCurve) computeAreaCurve();
    computeView();
    updateReadout();
    render();
    if (window.DubinsA11y && window.DubinsA11y.sync) window.DubinsA11y.sync();
  }

  function syncLabels() {
    $('radius-val').textContent = state.R.toFixed(2);
    $('progress-val').textContent = Math.round(state.progress * 100) + '%';
  }

  function updateReadout() {
    syncLabels();
    if (!res) return;
    var pct = 100 * res.coverageRatio;
    var wastePct = 100 - pct;
    if (res.qComponents.length === 0) {
      $('area-out').textContent = '0.00 / ' + res.polyArea.toFixed(2) + ' (0.0%, empty)';
    } else if (res.qComponents.length === 1) {
      $('area-out').textContent = res.totalQArea.toFixed(2) + ' / ' + res.polyArea.toFixed(2) + ' (' + pct.toFixed(1) + '%)';
    } else {
      $('area-out').textContent = res.totalQArea.toFixed(2) + ' (' + pct.toFixed(1) + '%, primary ' + res.primaryQArea.toFixed(2) + ')';
    }
    $('waste-out').textContent = res.wasteArea.toFixed(2) + ' (' + wastePct.toFixed(1) + '%)';
    $('perim-out').textContent = res.totalQPerim.toFixed(2) + ' (' + res.numFillet + ' arcs, ' + res.numStraight + ' segs, ' + res.numReflexCorners + ' reflex)';

    var compStr = 'Q: ' + res.qComponents.length + ', I(P,R): ' + res.innerComponents.length;
    if (res.doubleOffsetGap > 0.02) {
      compStr += ' (vs double-offset +' + res.doubleOffsetGap.toFixed(2) + ')';
    }
    $('comp-out').textContent = compStr;

    var invR = 1 / res.R;
    $('curv-out').textContent = (res.qComponents.length > 0 ? res.maxConvexKappa.toFixed(3) : '0.000') +
      ' <= 1/R = ' + invR.toFixed(3);
    $('solve-out').textContent = res.solveMs.toFixed(1) + ' ms (' + res.iterations + ' cuts)';
  }

  function traceCurviPath(c, arcs) {
    if (!arcs || arcs.length === 0) return;
    var p0 = CCP.arcPointAt(arcs[0], 0);
    var sp0 = toScreen(p0);
    c.moveTo(sp0.x, sp0.y);
    for (var i = 0; i < arcs.length; i++) {
      var A = arcs[i];
      if (A.type === 'seg') {
        var st = toScreen({ x: A.tx, y: A.ty });
        c.lineTo(st.x, st.y);
      } else if (A.type === 'arc') {
        var sc = toScreen({ x: A.cx, y: A.cy });
        // Screen y is flipped, so world CCW is screen anticlockwise = true
        c.arc(sc.x, sc.y, A.r * view.scale, -A.a0, -(A.a0 + A.da), true);
      } else {
        var sc2 = toScreen({ x: A.cx, y: A.cy });
        c.arc(sc2.x, sc2.y, A.r * view.scale, -A.a0, -(A.a0 - A.da), false);
      }
    }
    c.closePath();
  }

  function tracePolyPath(c, pts) {
    if (!pts || pts.length === 0) return;
    for (var i = 0; i < pts.length; i++) {
      var sp = toScreen(pts[i]);
      if (i === 0) c.moveTo(sp.x, sp.y);
      else c.lineTo(sp.x, sp.y);
    }
    c.closePath();
  }

  function drawGrid(colors) {
    var w = mainSize();
    ctx.save();
    ctx.strokeStyle = colors.grid;
    ctx.lineWidth = 1;
    var x0 = Math.ceil(view.minX);
    var x1 = Math.floor(view.maxX);
    for (var x = x0; x <= x1; x++) {
      var sx = view.ox + x * view.scale;
      ctx.beginPath();
      ctx.moveTo(sx, 0);
      ctx.lineTo(sx, w);
      ctx.stroke();
    }
    var y0 = Math.ceil(view.minY);
    var y1 = Math.floor(view.maxY);
    for (var y = y0; y <= y1; y++) {
      var sy = view.oy - y * view.scale;
      ctx.beginPath();
      ctx.moveTo(0, sy);
      ctx.lineTo(w, sy);
      ctx.stroke();
    }
    ctx.restore();
  }

  function renderMain(colors) {
    var w = mainSize();
    ctx.clearRect(0, 0, w, w);
    ctx.fillStyle = colors.bg;
    ctx.fillRect(0, 0, w, w);

    drawGrid(colors);
    if (!res) return;

    var visibleQ = state.showSecondary
      ? res.qComponents
      : (res.qComponents.length > 0 ? [res.qComponents[0]] : []);

    // 1. Full pocket P base fill
    ctx.save();
    ctx.beginPath();
    tracePolyPath(ctx, res.polygon);
    ctx.fillStyle = colors.pocketFill;
    ctx.fill();
    ctx.restore();

    // 2. Uncovered leftovers P \ Q with hatched coral/amber fill via even-odd rule
    ctx.save();
    ctx.beginPath();
    tracePolyPath(ctx, res.polygon);
    for (var qh = 0; qh < visibleQ.length; qh++) {
      traceCurviPath(ctx, visibleQ[qh].arcs);
    }
    ctx.fillStyle = getHatchPattern(colors);
    ctx.fill('evenodd');
    ctx.restore();

    // 3. Maximum bounded-curvature subset Q(P, R) fill
    for (var qi = 0; qi < visibleQ.length; qi++) {
      ctx.save();
      ctx.beginPath();
      traceCurviPath(ctx, visibleQ[qi].arcs);
      ctx.fillStyle = (qi === 0) ? colors.qFill : colors.qSecFill;
      ctx.fill();
      ctx.restore();
    }

    // 4. Optional contour-parallel clearing passes inside I(P, R)
    if (state.showPasses && res.clearingPasses && res.clearingPasses.length > 0) {
      ctx.save();
      ctx.strokeStyle = colors.passStroke;
      ctx.lineWidth = 1.25;
      ctx.setLineDash([2.5, 3.5]);
      for (var pi = 0; pi < res.clearingPasses.length; pi++) {
        var compsP = res.clearingPasses[pi].components;
        for (var pc = 0; pc < compsP.length; pc++) {
          ctx.beginPath();
          traceCurviPath(ctx, compsP[pc].arcs);
          ctx.stroke();
        }
      }
      ctx.restore();
    }

    // 5. Optional inner disk-center locus I(P, R)
    if (state.showInner && res.innerComponents.length > 0) {
      ctx.save();
      ctx.strokeStyle = colors.innerStroke;
      ctx.lineWidth = 1.8;
      ctx.setLineDash([6, 4]);
      var iLimit = state.showSecondary ? res.innerComponents.length : 1;
      for (var ii = 0; ii < iLimit; ii++) {
        ctx.beginPath();
        traceCurviPath(ctx, res.innerComponents[ii].arcs);
        ctx.stroke();
      }
      ctx.restore();
    }

    // 6. Outer pocket P boundary
    ctx.save();
    ctx.beginPath();
    tracePolyPath(ctx, res.polygon);
    ctx.strokeStyle = colors.inkDim;
    ctx.lineWidth = 1.6;
    ctx.lineJoin = 'round';
    ctx.stroke();
    ctx.restore();

    // 7. Exact boundary dQ: straight segments (blue) vs radius-R circular fillet arcs (orange)
    for (var bq = 0; bq < visibleQ.length; bq++) {
      var arcs = visibleQ[bq].arcs;
      var isPrimary = (bq === 0);
      for (var ai = 0; ai < arcs.length; ai++) {
        var A = arcs[ai];
        ctx.save();
        ctx.beginPath();
        if (A.type === 'seg') {
          var s0 = toScreen({ x: A.sx, y: A.sy });
          var s1 = toScreen({ x: A.tx, y: A.ty });
          ctx.moveTo(s0.x, s0.y);
          ctx.lineTo(s1.x, s1.y);
          ctx.strokeStyle = isPrimary ? colors.straightStroke : colors.secStroke;
          ctx.lineWidth = isPrimary ? 2.8 : 2.3;
        } else {
          var sc = toScreen({ x: A.cx, y: A.cy });
          ctx.arc(sc.x, sc.y, A.r * view.scale, -A.a0, -(A.a0 + A.da), true);
          ctx.strokeStyle = colors.filletStroke;
          ctx.lineWidth = isPrimary ? 3.2 : 2.6;
        }
        ctx.lineCap = 'round';
        ctx.stroke();
        ctx.restore();
      }

      // Highlight sharp reflex corners on dQ
      if (arcs.length > 1) {
        for (var ri = 0; ri < arcs.length; ri++) {
          var prevA = arcs[(ri - 1 + arcs.length) % arcs.length];
          var curA = arcs[ri];
          if (CCP.turnAngle(prevA, curA) < -1e-3) {
            var spR = toScreen({ x: curA.sx, y: curA.sy });
            ctx.save();
            ctx.fillStyle = colors.reflexDot;
            ctx.strokeStyle = colors.panel;
            ctx.lineWidth = 1.5;
            ctx.beginPath();
            ctx.arc(spR.x, spR.y, 4.4, 0, TAU);
            ctx.fill();
            ctx.stroke();
            ctx.restore();
          }
        }
      }
    }

    // 8. Optional rolling radius-R disk animation (center on dI_1, touching dP / dQ)
    if (state.showDisk && diskTrack) {
      var dk = evalDiskTrack(diskTrack, state.progress);
      if (dk) {
        var scC = toScreen({ x: dk.cx, y: dk.cy });
        var scP = toScreen({ x: dk.px, y: dk.py });
        var radPx = res.R * view.scale;

        ctx.save();
        ctx.fillStyle = colors.diskFill;
        ctx.strokeStyle = colors.diskStroke;
        ctx.lineWidth = 1.9;
        ctx.beginPath();
        ctx.arc(scC.x, scC.y, radPx, 0, TAU);
        ctx.fill();
        ctx.stroke();

        // Radius line from center c to contact point p
        ctx.setLineDash([4, 3]);
        ctx.beginPath();
        ctx.moveTo(scC.x, scC.y);
        ctx.lineTo(scP.x, scP.y);
        ctx.stroke();
        ctx.setLineDash([]);

        // Center dot c on dI(P, R)
        ctx.fillStyle = colors.innerStroke;
        ctx.strokeStyle = colors.panel;
        ctx.lineWidth = 1.6;
        ctx.beginPath();
        ctx.arc(scC.x, scC.y, 4.2, 0, TAU);
        ctx.fill();
        ctx.stroke();

        // Contact point dot p on dQ
        ctx.fillStyle = colors.filletStroke;
        ctx.strokeStyle = colors.panel;
        ctx.lineWidth = 1.6;
        ctx.beginPath();
        ctx.arc(scP.x, scP.y, 4.4, 0, TAU);
        ctx.fill();
        ctx.stroke();
        ctx.restore();
      }
    }

    // 9. Draggable polygon vertices
    for (var vi = 0; vi < res.polygon.length; vi++) {
      var sv = toScreen(res.polygon[vi]);
      ctx.save();
      ctx.fillStyle = (vi === dragVert) ? colors.accent : colors.panel;
      ctx.strokeStyle = colors.ink;
      ctx.lineWidth = 1.8;
      ctx.beginPath();
      ctx.arc(sv.x, sv.y, (vi === dragVert) ? 6.0 : 4.8, 0, TAU);
      ctx.fill();
      ctx.stroke();
      ctx.restore();
    }

    // 10. Compact canvas legend (top-left, responsive for narrow mobile widths)
    var compact = w < 380;
    var legX = 8, legY = 8;
    ctx.save();
    ctx.font = compact ? '9.5px ui-monospace, Menlo, Consolas, monospace' : '11px ui-monospace, Menlo, Consolas, monospace';
    ctx.fillStyle = colors.isDark ? 'rgba(24,24,24,0.86)' : 'rgba(250,248,242,0.90)';
    ctx.strokeStyle = colors.border;
    ctx.lineWidth = 1;
    var boxW = compact ? 158 : 196;
    var rowH = compact ? 14 : 17;
    var boxH = 10 + 4 * rowH;
    ctx.fillRect(legX, legY, boxW, boxH);
    ctx.strokeRect(legX, legY, boxW, boxH);

    function legRow(row, color, dashed, label) {
      var y = legY + (compact ? 13 : 15) + row * rowH;
      ctx.save();
      ctx.strokeStyle = color;
      ctx.lineWidth = compact ? 2.2 : 2.6;
      if (dashed) ctx.setLineDash([5, 3]);
      ctx.beginPath();
      ctx.moveTo(legX + 7, y - 3);
      ctx.lineTo(legX + (compact ? 22 : 27), y - 3);
      ctx.stroke();
      ctx.restore();
      ctx.fillStyle = colors.ink;
      ctx.textAlign = 'left';
      ctx.fillText(label, legX + (compact ? 27 : 33), y);
    }
    legRow(0, colors.filletStroke, false, 'radius-R fillet arcs');
    legRow(1, colors.straightStroke, false, 'straight on dP');
    legRow(2, colors.innerStroke, true, 'inner locus I(P,R)');
    // Waste swatch row
    var wy = legY + (compact ? 13 : 15) + 3 * rowH;
    var swW = compact ? 15 : 20;
    ctx.fillStyle = getHatchPattern(colors);
    ctx.fillRect(legX + 7, wy - 8, swW, 9);
    ctx.strokeStyle = colors.wasteStroke;
    ctx.lineWidth = 1;
    ctx.strokeRect(legX + 7, wy - 8, swW, 9);
    ctx.fillStyle = colors.ink;
    ctx.fillText('uncovered P \\ Q', legX + (compact ? 27 : 33), wy);
    ctx.restore();
  }

  function renderAreaChart(colors) {
    if (!chartCanvas || !cctx || curveData.length < 2) return;
    var w = chartCanvas.clientWidth || mainSize();
    var h = chartCanvas.clientHeight || 152;
    cctx.clearRect(0, 0, w, h);
    cctx.fillStyle = colors.panel;
    cctx.fillRect(0, 0, w, h);

    var padL = 48, padR = 14, padT = 22, padB = 26;
    var plotW = Math.max(40, w - padL - padR);
    var plotH = Math.max(30, h - padT - padB);
    var maxA = res ? Math.max(1, res.polyArea) : 50;

    function xOf(r) {
      return padL + ((r - R_MIN) / (R_MAX - R_MIN)) * plotW;
    }
    function yOf(a) {
      return padT + (1 - Math.max(0, Math.min(1, a / maxA))) * plotH;
    }

    // Subtle gridlines
    cctx.strokeStyle = colors.grid;
    cctx.lineWidth = 1;
    for (var gy = 0; gy <= 4; gy++) {
      var y = padT + (gy / 4) * plotH;
      cctx.beginPath();
      cctx.moveTo(padL, y);
      cctx.lineTo(padL + plotW, y);
      cctx.stroke();
    }

    // Plot title / legend
    cctx.font = w < 380 ? '10px ui-monospace, Menlo, Consolas, monospace' : '11px ui-monospace, Menlo, Consolas, monospace';
    cctx.fillStyle = colors.inkDim;
    cctx.textAlign = 'left';
    cctx.fillText(w < 380 ? 'A(Q) vs R (dashed: double-offset)' : 'Accessible area A(Q) vs radius R (dashed: double-offset)', padL, 14);

    // Double-offset curve A(O(P, R)) (dashed green)
    cctx.save();
    cctx.strokeStyle = colors.innerStroke;
    cctx.lineWidth = 1.6;
    cctx.setLineDash([5, 4]);
    cctx.beginPath();
    for (var i = 0; i < curveData.length; i++) {
      var x = xOf(curveData[i].R);
      var y2 = yOf(curveData[i].oArea);
      if (i === 0) cctx.moveTo(x, y2);
      else cctx.lineTo(x, y2);
    }
    cctx.stroke();
    cctx.restore();

    // Exact A(Q(P, R)) curve (solid blue/teal)
    cctx.save();
    cctx.strokeStyle = colors.straightStroke;
    cctx.lineWidth = 2.3;
    cctx.beginPath();
    for (var j = 0; j < curveData.length; j++) {
      var xj = xOf(curveData[j].R);
      var yj = yOf(curveData[j].qArea);
      if (j === 0) cctx.moveTo(xj, yj);
      else cctx.lineTo(xj, yj);
    }
    cctx.stroke();
    cctx.restore();

    // Current R vertical cursor and dot
    if (res) {
      var cx = xOf(state.R);
      var cy = yOf(res.totalQArea);
      cctx.save();
      cctx.strokeStyle = colors.filletStroke;
      cctx.lineWidth = 1.4;
      cctx.beginPath();
      cctx.moveTo(cx, padT);
      cctx.lineTo(cx, padT + plotH);
      cctx.stroke();

      cctx.fillStyle = colors.filletStroke;
      cctx.strokeStyle = colors.panel;
      cctx.lineWidth = 1.8;
      cctx.beginPath();
      cctx.arc(cx, cy, 4.6, 0, TAU);
      cctx.fill();
      cctx.stroke();
      cctx.restore();
    }

    // Axis ticks
    cctx.font = '11px ui-monospace, Menlo, Consolas, monospace';
    cctx.fillStyle = colors.inkFaint;
    cctx.textAlign = 'right';
    cctx.fillText('100%', padL - 5, padT + 9);
    cctx.fillText('50%', padL - 5, padT + 0.5 * plotH + 4);
    cctx.fillText('0%', padL - 5, padT + plotH);
    cctx.textAlign = 'center';
    cctx.fillText('R=' + R_MIN.toFixed(2), xOf(R_MIN) + 18, h - 7);
    cctx.fillText('R=' + ((R_MIN + R_MAX) * 0.5).toFixed(2), xOf(0.5 * (R_MIN + R_MAX)), h - 7);
    cctx.fillText('R=' + R_MAX.toFixed(2), xOf(R_MAX) - 18, h - 7);
  }

  function render() {
    var colors = themeColors();
    renderMain(colors);
    renderAreaChart(colors);
    syncLabels();
  }

  function resize() {
    var dpr = Math.min(window.devicePixelRatio || 1, 2);
    var w = mainSize();
    if (w > 0) {
      canvas.width = Math.round(w * dpr);
      canvas.height = Math.round(w * dpr);
      ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    }
    if (chartCanvas && cctx) {
      var cw = chartCanvas.clientWidth || w;
      var ch = chartCanvas.clientHeight || 152;
      if (cw > 0 && ch > 0) {
        chartCanvas.width = Math.round(cw * dpr);
        chartCanvas.height = Math.round(ch * dpr);
        cctx.setTransform(dpr, 0, 0, dpr, 0, 0);
      }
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
    state.progress = (state.progress + dt * 0.12) % 1;
    $('progress').value = state.progress.toFixed(3);
    render();
    rafId = requestAnimationFrame(stepAnim);
  }

  function togglePlay() {
    if (state.playing) {
      stopAnim();
      return;
    }
    state.showDisk = true;
    $('show-disk').checked = true;
    state.playing = true;
    lastFrame = 0;
    $('play-btn').textContent = 'Pause';
    rafId = requestAnimationFrame(stepAnim);
  }

  function loadPreset(key) {
    var pr = CCP.PRESETS[key] || CCP.PRESETS['l-pocket'];
    state.preset = key;
    state.polygon = CCP.clonePoly(pr.polygon);
    state.R = pr.defaultR;
    state.progress = 0;
    $('preset').value = key;
    $('radius').value = state.R.toFixed(2);
    $('progress').value = '0';
    stopAnim();
    solveNow(true);
  }

  function pointerCoords(ev, el) {
    var rect = el.getBoundingClientRect();
    return { x: ev.clientX - rect.left, y: ev.clientY - rect.top };
  }

  // Drag polygon vertices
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
    var nx = Math.max(-WORLD_LIMIT, Math.min(WORLD_LIMIT, Math.round(wp.x * 20) / 20));
    var ny = Math.max(-WORLD_LIMIT, Math.min(WORLD_LIMIT, Math.round(wp.y * 20) / 20));
    var cand = CCP.clonePoly(state.polygon);
    cand[dragVert] = { x: nx, y: ny };
    if (CCP.isSimplePolygon(cand)) {
      state.polygon = cand;
      solveNow(false);
    }
  });

  function endVertDrag(ev) {
    if (dragVert < 0) return;
    dragVert = -1;
    if (ev && canvas.hasPointerCapture && canvas.hasPointerCapture(ev.pointerId)) {
      canvas.releasePointerCapture(ev.pointerId);
    }
    solveNow(true);
  }
  canvas.addEventListener('pointerup', endVertDrag);
  canvas.addEventListener('pointercancel', endVertDrag);

  // Scrub R directly on area chart
  if (chartCanvas) {
    var selectRFromChart = function (ev) {
      var pt = pointerCoords(ev, chartCanvas);
      var w = chartCanvas.clientWidth || mainSize();
      var padL = 48, padR = 14;
      var frac = (pt.x - padL) / Math.max(1, w - padL - padR);
      frac = Math.max(0, Math.min(1, frac));
      var r = Math.round((R_MIN + frac * (R_MAX - R_MIN)) * 20) / 20;
      state.R = Math.max(R_MIN, Math.min(R_MAX, r));
      $('radius').value = state.R.toFixed(2);
      solveNow(false);
    };
    chartCanvas.addEventListener('pointerdown', function (ev) {
      stopAnim();
      dragChart = true;
      chartCanvas.setPointerCapture(ev.pointerId);
      selectRFromChart(ev);
    });
    chartCanvas.addEventListener('pointermove', function (ev) {
      if (dragChart) selectRFromChart(ev);
    });
    chartCanvas.addEventListener('pointerup', function (ev) {
      dragChart = false;
      if (chartCanvas.hasPointerCapture && chartCanvas.hasPointerCapture(ev.pointerId)) {
        chartCanvas.releasePointerCapture(ev.pointerId);
      }
    });
  }

  // Control listeners
  $('preset').addEventListener('change', function () {
    loadPreset($('preset').value);
  });

  $('radius').addEventListener('input', function () {
    state.R = parseFloat($('radius').value);
    solveNow(false);
  });

  $('show-inner').addEventListener('change', function () {
    state.showInner = $('show-inner').checked;
    render();
  });

  $('show-disk').addEventListener('change', function () {
    state.showDisk = $('show-disk').checked;
    render();
  });

  $('show-secondary').addEventListener('change', function () {
    state.showSecondary = $('show-secondary').checked;
    render();
  });

  $('show-passes').addEventListener('change', function () {
    state.showPasses = $('show-passes').checked;
    solveNow(false);
  });

  $('progress').addEventListener('input', function () {
    stopAnim();
    state.progress = parseFloat($('progress').value);
    render();
  });

  $('play-btn').addEventListener('click', togglePlay);

  $('reset-btn').addEventListener('click', function () {
    state.showInner = true;
    state.showDisk = true;
    state.showSecondary = true;
    state.showPasses = false;
    $('show-inner').checked = true;
    $('show-disk').checked = true;
    $('show-secondary').checked = true;
    $('show-passes').checked = false;
    loadPreset(state.preset);
  });

  // Custom CSV builder: # frame: header + s,x,y,theta,kappa,seg_type along dQ
  function buildCustomCsv() {
    if (!res || !res.qComponents || res.qComponents.length === 0) return null;
    var comps = state.showSecondary ? res.qComponents : [res.qComponents[0]];
    var lines = [];
    lines.push('# source: dubinspaths.com/convex-curvature-pocket.html');
    lines.push('# title: Maximum subset with bounded convex curvature');
    lines.push('# frame: planar Cartesian coordinates (x, y) in pocket length units; s is cumulative arc length along counterclockwise boundary dQ(P, R); theta is forward tangent angle in radians; kappa is signed boundary curvature in 1/unit (0 on straight segments, +1/R on convex radius-R fillet arcs)');
    lines.push('# reference: M. Abrahamsen and M. Thorup, "Finding the Maximum Subset with Bounded Convex Curvature," SoCG 2016, LIPIcs vol. 51, pp. 4:1-4:17, 2016. doi:10.4230/LIPIcs.SoCG.2016.4');
    lines.push('# parameters: preset=' + state.preset +
      ', R=' + res.R.toFixed(3) +
      ', area_P=' + res.polyArea.toFixed(4) +
      ', area_Q=' + res.totalQArea.toFixed(4) +
      ', coverage_ratio=' + res.coverageRatio.toFixed(5) +
      ', q_components=' + res.qComponents.length +
      ', inner_components=' + res.innerComponents.length);
    lines.push('s,x,y,theta,kappa,seg_type');

    var rows = 0;
    var sOffset = 0;
    for (var ci = 0; ci < comps.length; ci++) {
      var pts = CCP.sampleCurviLoop(comps[ci].arcs, 0.08, ci);
      for (var i = 0; i < pts.length; i++) {
        var p = pts[i];
        lines.push([
          (sOffset + p.s).toFixed(4),
          p.x.toFixed(5),
          p.y.toFixed(5),
          p.theta.toFixed(6),
          p.kappa.toFixed(6),
          p.segType
        ].join(','));
        rows++;
      }
      sOffset += comps[ci].perimeter;
    }
    return {
      csv: lines.join('\n') + '\n',
      filename: 'convex-curvature-pocket.csv',
      rows: rows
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

  // Register site CSV provider
  (window.__dubinsCsvProviders = window.__dubinsCsvProviders || []).push(function () {
    if (!res || !res.qComponents || res.qComponents.length === 0) return null;
    var pts = CCP.sampleCurviLoop(res.qComponents[0].arcs, 0.08, 0);
    return {
      points: pts.map(function (p) { return { x: p.x, y: p.y, th: p.theta }; }),
      frame: 'planar Cartesian pocket coordinates (x, y); tangent heading along CCW boundary dQ(P, R)',
      params: {
        preset: state.preset,
        R: res.R.toFixed(3),
        areaQ: res.totalQArea.toFixed(4),
        areaP: res.polyArea.toFixed(4)
      }
    };
  });

  // Shareable URL state provider
  (window.__dubinsShareProviders = window.__dubinsShareProviders || []).push({
    get: function () {
      return {
        poly: state.polygon.map(function (p) {
          return [Math.round(p.x * 100) / 100, Math.round(p.y * 100) / 100];
        })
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
        if (pts.length >= 3 && CCP.isSimplePolygon(pts)) {
          state.polygon = pts;
          solveNow(true);
        }
      }
    }
  });
  if (window.DubinsShare && window.DubinsShare.sync) window.DubinsShare.sync();

  // Keyboard accessibility markers for draggable polygon vertices
  (window.__dubinsA11yMarkers = window.__dubinsA11yMarkers || []).push({
    canvas: canvas,
    getMarkers: function () {
      return state.polygon.map(function (pt, idx) {
        return {
          id: 'v' + idx,
          label: 'Pocket vertex ' + (idx + 1),
          step: 0.25,
          fineStep: 0.05,
          screen: function () { return toScreen(state.polygon[idx]); },
          pos: function () { return state.polygon[idx]; },
          canRotate: function () { return false; },
          move: function (dx, dy) {
            var cand = CCP.clonePoly(state.polygon);
            cand[idx] = {
              x: Math.max(-WORLD_LIMIT, Math.min(WORLD_LIMIT, Math.round((cand[idx].x + dx) * 20) / 20)),
              y: Math.max(-WORLD_LIMIT, Math.min(WORLD_LIMIT, Math.round((cand[idx].y + dy) * 20) / 20))
            };
            if (CCP.isSimplePolygon(cand)) {
              state.polygon = cand;
              solveNow(true);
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

  window.ConvexCurvaturePocketApp = {
    getState: function () { return state; },
    getResult: function () { return res; },
    getDiskTrack: function () { return diskTrack; },
    buildCsv: buildCustomCsv,
    loadPreset: loadPreset,
    solveNow: solveNow
  };

  resize();
  solveNow(true);
})();
