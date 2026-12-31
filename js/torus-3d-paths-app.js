// Interactive 3D visualization, horn-torus mesh rendering, MAV animation,
// roll-angle L(phi0) and curvature kappa(s) diagnostic plots for
// Torus-based 3D curvature-constrained paths (Hurley, Lind, and Kehoe, 2013).
// Pure ASCII only.

(function () {
  'use strict';

  var T3 = window.Torus3DPaths;
  if (!T3) return;

  var $ = function (id) { return document.getElementById(id); };
  var viewCanvas = $('canvas');
  var profCanvas = $('profile');
  if (!viewCanvas || !profCanvas) return;

  var DEG = Math.PI / 180.0;
  var RAD = 180.0 / Math.PI;
  var TWO_PI = 2.0 * Math.PI;

  var state = {
    preset: 'steep_climb',
    p0: [0.0, 0.0, 0.0],
    yaw0: 0,
    pitch0: 0,
    gx: 2.2,
    gy: 2.4,
    gz: 3.6,
    gyaw: 195,
    gpitch: 35,
    R: 1.0,
    showTori: true,
    showObstacle: false,
    showAirplane: true,
    obstacle: { center: [1.5, 1.2, 1.9], radius: 0.9 },
    candidateIndex: 0,
    customPhiDeg: null,
    scrubPct: 45,
    playing: false
  };

  var cam = { az: -0.78, el: 0.42, zoom: 1.02 };
  var sol = null;
  var scrubFrac = 0.45;
  var rafId = 0;
  var lastTs = 0;

  function isDarkColor(s) {
    if (!s) return false;
    var t = s.trim();
    if (t.charAt(0) === '#' && (t.length === 7 || t.length === 4)) {
      var r, g, b;
      if (t.length === 7) {
        r = parseInt(t.slice(1, 3), 16);
        g = parseInt(t.slice(3, 5), 16);
        b = parseInt(t.slice(5, 7), 16);
      } else {
        r = parseInt(t.charAt(1) + t.charAt(1), 16);
        g = parseInt(t.charAt(2) + t.charAt(2), 16);
        b = parseInt(t.charAt(3) + t.charAt(3), 16);
      }
      return (0.299 * r + 0.587 * g + 0.114 * b) < 110;
    }
    var m = t.match(/rgba?\((\d+),\s*(\d+),\s*(\d+)/);
    if (m) return (0.299 * (+m[1]) + 0.587 * (+m[2]) + 0.114 * (+m[3])) < 110;
    return false;
  }

  function themeColors() {
    var cs = getComputedStyle(document.documentElement);
    var get = function (name, fb) {
      var v = cs.getPropertyValue(name);
      return (v && v.trim()) || fb;
    };
    var bg = get('--bg', '#f5f2ea');
    var dark = isDarkColor(bg);
    return {
      dark: dark,
      bg: bg,
      panel: get('--panel', '#faf8f2'),
      border: get('--panel-border', '#c9c3b5'),
      ink: get('--ink', '#1c1c1c'),
      inkDim: get('--ink-dim', '#444444'),
      inkFaint: get('--ink-faint', '#6b6b6b'),
      arc1: dark ? '#f08a46' : '#c04b10',
      straight: dark ? '#64aef0' : '#0b5394',
      arcMid: dark ? '#4cc2b8' : '#137a72',
      arc2: dark ? '#68cf70' : '#2e6b30',
      danger: dark ? '#ef7064' : '#b82e24',
      airplane: dark ? '#99a8c4' : '#586985',
      grid: dark ? 'rgba(255,255,255,0.08)' : 'rgba(28,28,28,0.09)',
      shadow: dark ? 'rgba(255,255,255,0.16)' : 'rgba(28,28,28,0.15)',
      drop: dark ? 'rgba(255,255,255,0.10)' : 'rgba(28,28,28,0.10)',
      blockedFill: dark ? 'rgba(239,112,100,0.16)' : 'rgba(184,46,36,0.10)',
      clearFill: dark ? 'rgba(104,207,112,0.09)' : 'rgba(46,107,48,0.07)'
    };
  }

  function setupCanvas(canvas, aspect) {
    var rect = canvas.getBoundingClientRect();
    var w = Math.max(180, rect.width || canvas.clientWidth || 320);
    var h = rect.height > 40 ? rect.height : Math.round(w * aspect);
    var dpr = Math.min(window.devicePixelRatio || 1, 2);
    canvas.width = Math.round(w * dpr);
    canvas.height = Math.round(h * dpr);
    var ctx = canvas.getContext('2d');
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    return { ctx: ctx, w: w, h: h };
  }

  function computeSceneBounds() {
    var minX = -1.2, maxX = 1.2;
    var minY = -1.2, maxY = 1.2;
    var minZ = -0.6, maxZ = 1.4;

    function addPt(p, pad) {
      var r = pad || 0.0;
      if (p[0] - r < minX) minX = p[0] - r;
      if (p[0] + r > maxX) maxX = p[0] + r;
      if (p[1] - r < minY) minY = p[1] - r;
      if (p[1] + r > maxY) maxY = p[1] + r;
      if (p[2] - r < minZ) minZ = p[2] - r;
      if (p[2] + r > maxZ) maxZ = p[2] + r;
    }

    if (sol) {
      var R = sol.R;
      var tPad = state.showTori ? 1.65 * R : 0.4 * R;
      addPt(sol.p0, tPad);
      addPt(sol.p1, tPad);
      var i;
      for (i = 0; i < sol.points.length; i += 3) {
        addPt([sol.points[i].x, sol.points[i].y, sol.points[i].z], 0.15);
      }
      if (state.showObstacle && sol.obstacle) {
        addPt(sol.obstacle.center, sol.obstacle.radius * 1.15);
      }
      if (state.showAirplane && sol.airplanePath && sol.airplanePath.points) {
        var apts = sol.airplanePath.points;
        for (i = 0; i < apts.length; i += 6) {
          addPt([apts[i].x, apts[i].y, apts[i].z], 0.1);
        }
      }
    }

    var cx = 0.5 * (minX + maxX);
    var cy = 0.5 * (minY + maxY);
    var cz = 0.5 * (minZ + maxZ);
    var span = Math.max(maxX - minX, maxY - minY, maxZ - minZ, 2.8);
    var zFloor = minZ >= -0.05 ? 0.0 : Math.floor(minZ);
    return {
      center: [cx, cy, cz],
      span: span,
      zFloor: zFloor,
      minX: minX, maxX: maxX,
      minY: minY, maxY: maxY,
      minZ: minZ, maxZ: maxZ
    };
  }

  function makeProjector(w, h, bounds) {
    var ca = Math.cos(cam.az);
    var sa = Math.sin(cam.az);
    var ce = Math.cos(cam.el);
    var se = Math.sin(cam.el);
    var scale = (Math.min(w, h) * 0.72 / bounds.span) * cam.zoom;
    var sx0 = w * 0.50;
    var sy0 = h * 0.52;
    var camDist = bounds.span * 3.6;
    var c = bounds.center;

    return function proj(p) {
      var x = p[0] - c[0];
      var y = p[1] - c[1];
      var z = p[2] - c[2];
      var rx = ca * x - sa * y;
      var ry = sa * x + ca * y;
      var depth = ce * ry - se * z;
      var sy3 = se * ry + ce * z;
      var persp = camDist / Math.max(bounds.span * 0.45, camDist - depth * 0.52);
      return {
        sx: sx0 + rx * scale * persp,
        sy: sy0 - sy3 * scale * persp,
        depth: depth,
        scale: scale * persp
      };
    };
  }

  function drawArrow3D(ctx, proj, origin, vec, len, color, width, label) {
    var tip = [
      origin[0] + vec[0] * len,
      origin[1] + vec[1] * len,
      origin[2] + vec[2] * len
    ];
    var a = proj(origin);
    var b = proj(tip);
    var dx = b.sx - a.sx;
    var dy = b.sy - a.sy;
    var pixLen = Math.hypot(dx, dy);

    ctx.save();
    ctx.strokeStyle = color;
    ctx.fillStyle = color;
    ctx.lineWidth = width;
    ctx.lineCap = 'round';
    ctx.beginPath();
    ctx.moveTo(a.sx, a.sy);
    ctx.lineTo(b.sx, b.sy);
    ctx.stroke();

    if (pixLen > 5) {
      var ang = Math.atan2(dy, dx);
      var hl = Math.min(11, Math.max(6, pixLen * 0.28));
      ctx.beginPath();
      ctx.moveTo(b.sx, b.sy);
      ctx.lineTo(b.sx - hl * Math.cos(ang - 0.42), b.sy - hl * Math.sin(ang - 0.42));
      ctx.lineTo(b.sx - hl * Math.cos(ang + 0.42), b.sy - hl * Math.sin(ang + 0.42));
      ctx.closePath();
      ctx.fill();
    }

    if (label) {
      ctx.font = '600 12px "Times New Roman", Times, serif';
      ctx.fillText(label, b.sx + 5, b.sy - 4);
    }
    ctx.restore();
  }

  function drawGroundGrid(ctx, proj, bounds, C) {
    var zf = bounds.zFloor;
    var step = bounds.span > 8.5 ? 2.0 : (bounds.span > 4.2 ? 1.0 : 0.5);
    var pad = step * 0.5;
    var x0 = Math.floor((bounds.minX - pad) / step) * step;
    var x1 = Math.ceil((bounds.maxX + pad) / step) * step;
    var y0 = Math.floor((bounds.minY - pad) / step) * step;
    var y1 = Math.ceil((bounds.maxY + pad) / step) * step;

    ctx.save();
    ctx.strokeStyle = C.grid;
    ctx.lineWidth = 1;
    var x, y;
    for (x = x0; x <= x1 + 1e-6; x += step) {
      var a = proj([x, y0, zf]);
      var b = proj([x, y1, zf]);
      ctx.beginPath();
      ctx.moveTo(a.sx, a.sy);
      ctx.lineTo(b.sx, b.sy);
      ctx.stroke();
    }
    for (y = y0; y <= y1 + 1e-6; y += step) {
      var c = proj([x0, y, zf]);
      var d = proj([x1, y, zf]);
      ctx.beginPath();
      ctx.moveTo(c.sx, c.sy);
      ctx.lineTo(d.sx, d.sy);
      ctx.stroke();
    }

    var axLen = step * 1.15;
    var po = proj([x0, y0, zf]);
    var axes = [
      { v: [x0 + axLen, y0, zf], name: 'x' },
      { v: [x0, y0 + axLen, zf], name: 'y' },
      { v: [x0, y0, zf + axLen], name: 'z' }
    ];
    ctx.strokeStyle = C.inkFaint;
    ctx.fillStyle = C.inkFaint;
    ctx.lineWidth = 1.25;
    ctx.font = '11px sans-serif';
    for (var i = 0; i < axes.length; i++) {
      var pe = proj(axes[i].v);
      ctx.beginPath();
      ctx.moveTo(po.sx, po.sy);
      ctx.lineTo(pe.sx, pe.sy);
      ctx.stroke();
      ctx.fillText(axes[i].name, pe.sx + 4, pe.sy - 2);
    }
    ctx.restore();
  }

  // Collect translucent shaded quads for a horn torus T(p, t, R)
  function collectHornTorusQuads(quads, p, t, R, rgb, alphaBase, proj) {
    var fr = T3.tangentFrame(t);
    var nPhi = 20;
    var nTh = 16;
    var light = [0.42, -0.55, 0.72];

    function ptAt(phi, th) {
      var cp = Math.cos(phi), sp = Math.sin(phi);
      var ct = Math.cos(th), st = Math.sin(th);
      var ex = cp * fr.u1[0] + sp * fr.u2[0];
      var ey = cp * fr.u1[1] + sp * fr.u2[1];
      var ez = cp * fr.u1[2] + sp * fr.u2[2];
      var q = [
        p[0] + R * ((1.0 - ct) * ex + st * fr.t[0]),
        p[1] + R * ((1.0 - ct) * ey + st * fr.t[1]),
        p[2] + R * ((1.0 - ct) * ez + st * fr.t[2])
      ];
      // Outward surface normal of horn torus = -cos(th)*e + sin(th)*t
      var n = [
        -ct * ex + st * fr.t[0],
        -ct * ey + st * fr.t[1],
        -ct * ez + st * fr.t[2]
      ];
      return { q: q, n: n, pr: proj(q) };
    }

    var grid = [];
    var i, j;
    for (i = 0; i <= nPhi; i++) {
      var row = [];
      var phi = (TWO_PI * i) / nPhi;
      for (j = 0; j <= nTh; j++) {
        var th = (TWO_PI * j) / nTh;
        row.push(ptAt(phi, th));
      }
      grid.push(row);
    }

    for (i = 0; i < nPhi; i++) {
      for (j = 0; j < nTh; j++) {
        var a = grid[i][j];
        var b = grid[i + 1][j];
        var c = grid[i + 1][j + 1];
        var d = grid[i][j + 1];
        var depth = 0.25 * (a.pr.depth + b.pr.depth + c.pr.depth + d.pr.depth);
        var nx = 0.25 * (a.n[0] + b.n[0] + c.n[0] + d.n[0]);
        var ny = 0.25 * (a.n[1] + b.n[1] + c.n[1] + d.n[1]);
        var nz = 0.25 * (a.n[2] + b.n[2] + c.n[2] + d.n[2]);
        var shade = 0.55 + 0.45 * Math.abs(nx * light[0] + ny * light[1] + nz * light[2]);
        quads.push({
          depth: depth,
          pts: [a.pr, b.pr, c.pr, d.pr],
          fill: 'rgba(' + rgb[0] + ',' + rgb[1] + ',' + rgb[2] + ',' + (alphaBase * shade).toFixed(3) + ')',
          stroke: 'rgba(' + rgb[0] + ',' + rgb[1] + ',' + rgb[2] + ',' + (alphaBase * 1.55).toFixed(3) + ')'
        });
      }
    }
  }

  // Collect translucent shaded quads for the spherical 3D obstacle
  function collectSphereQuads(quads, center, radius, rgb, proj) {
    var nLon = 18;
    var nLat = 10;
    var light = [0.42, -0.55, 0.72];
    var grid = [];
    var i, j;
    for (i = 0; i <= nLat; i++) {
      var lat = -0.5 * Math.PI + (Math.PI * i) / nLat;
      var cl = Math.cos(lat), sl = Math.sin(lat);
      var row = [];
      for (j = 0; j <= nLon; j++) {
        var lon = (TWO_PI * j) / nLon;
        var nx = cl * Math.cos(lon);
        var ny = cl * Math.sin(lon);
        var nz = sl;
        var q = [center[0] + radius * nx, center[1] + radius * ny, center[2] + radius * nz];
        row.push({ n: [nx, ny, nz], pr: proj(q) });
      }
      grid.push(row);
    }

    for (i = 0; i < nLat; i++) {
      for (j = 0; j < nLon; j++) {
        var a = grid[i][j];
        var b = grid[i][j + 1];
        var c = grid[i + 1][j + 1];
        var d = grid[i + 1][j];
        var depth = 0.25 * (a.pr.depth + b.pr.depth + c.pr.depth + d.pr.depth);
        var nx = 0.25 * (a.n[0] + b.n[0] + c.n[0] + d.n[0]);
        var ny = 0.25 * (a.n[1] + b.n[1] + c.n[1] + d.n[1]);
        var nz = 0.25 * (a.n[2] + b.n[2] + c.n[2] + d.n[2]);
        var ndl = Math.max(0.15, 0.45 + 0.55 * (nx * light[0] + ny * light[1] + nz * light[2]));
        quads.push({
          depth: depth,
          pts: [a.pr, b.pr, c.pr, d.pr],
          fill: 'rgba(' + rgb[0] + ',' + rgb[1] + ',' + rgb[2] + ',' + (0.28 * ndl + 0.10).toFixed(3) + ')',
          stroke: 'rgba(' + rgb[0] + ',' + rgb[1] + ',' + rgb[2] + ',0.32)'
        });
      }
    }
  }

  function drawMeridianCircle(ctx, proj, p, t, R, phi, color, lineWidth, dashed) {
    var fr = T3.tangentFrame(t);
    var e = [
      Math.cos(phi) * fr.u1[0] + Math.sin(phi) * fr.u2[0],
      Math.cos(phi) * fr.u1[1] + Math.sin(phi) * fr.u2[1],
      Math.cos(phi) * fr.u1[2] + Math.sin(phi) * fr.u2[2]
    ];
    var N = 48;
    ctx.save();
    ctx.strokeStyle = color;
    ctx.lineWidth = lineWidth;
    if (dashed) ctx.setLineDash([4, 3]);
    ctx.beginPath();
    for (var i = 0; i <= N; i++) {
      var th = (TWO_PI * i) / N;
      var ct = Math.cos(th), st = Math.sin(th);
      var q = proj([
        p[0] + R * ((1.0 - ct) * e[0] + st * fr.t[0]),
        p[1] + R * ((1.0 - ct) * e[1] + st * fr.t[1]),
        p[2] + R * ((1.0 - ct) * e[2] + st * fr.t[2])
      ]);
      if (i === 0) ctx.moveTo(q.sx, q.sy);
      else ctx.lineTo(q.sx, q.sy);
    }
    ctx.stroke();
    ctx.setLineDash([]);
    ctx.restore();
  }

  function drawMAVGlyph(ctx, proj, pt, bounds, C) {
    var pos = [pt.x, pt.y, pt.z];
    var fwd = [pt.tx, pt.ty, pt.tz];
    var up = pt.bankVec || [0, 0, 1];
    // Orthonormalize wing axis perpendicular to fwd and up
    var wVec = [
      fwd[1] * up[2] - fwd[2] * up[1],
      fwd[2] * up[0] - fwd[0] * up[2],
      fwd[0] * up[1] - fwd[1] * up[0]
    ];
    var wn = Math.hypot(wVec[0], wVec[1], wVec[2]);
    if (wn < 1e-6) {
      var fr = T3.tangentFrame(fwd);
      wVec = fr.u1;
    } else {
      wVec = [wVec[0] / wn, wVec[1] / wn, wVec[2] / wn];
    }

    var sz = Math.min(0.46, bounds.span * 0.075);
    var nose = [pos[0] + fwd[0] * sz * 1.35, pos[1] + fwd[1] * sz * 1.35, pos[2] + fwd[2] * sz * 1.35];
    var tail = [pos[0] - fwd[0] * sz * 0.65, pos[1] - fwd[1] * sz * 0.65, pos[2] - fwd[2] * sz * 0.65];
    var wL = [
      pos[0] - fwd[0] * sz * 0.45 + wVec[0] * sz * 1.05,
      pos[1] - fwd[1] * sz * 0.45 + wVec[1] * sz * 1.05,
      pos[2] - fwd[2] * sz * 0.45 + wVec[2] * sz * 1.05
    ];
    var wR = [
      pos[0] - fwd[0] * sz * 0.45 - wVec[0] * sz * 1.05,
      pos[1] - fwd[1] * sz * 0.45 - wVec[1] * sz * 1.05,
      pos[2] - fwd[2] * sz * 0.45 - wVec[2] * sz * 1.05
    ];

    var pn = proj(nose);
    var pt2 = proj(tail);
    var pl = proj(wL);
    var pr = proj(wR);

    ctx.save();
    ctx.fillStyle = C.arc1;
    ctx.strokeStyle = C.ink;
    ctx.lineWidth = 1.4;
    ctx.beginPath();
    ctx.moveTo(pn.sx, pn.sy);
    ctx.lineTo(pl.sx, pl.sy);
    ctx.lineTo(pt2.sx, pt2.sy);
    ctx.lineTo(pr.sx, pr.sy);
    ctx.closePath();
    ctx.fill();
    ctx.stroke();
    ctx.restore();
  }

  function segColor(segType, C) {
    if (segType === 'C1') return C.arc1;
    if (segType === 'S') return C.straight;
    if (segType === 'Cm') return C.arcMid;
    if (segType === 'C2') return C.arc2;
    return C.arc1;
  }

  function render3D() {
    var C = themeColors();
    var setup = setupCanvas(viewCanvas, 0.78);
    var ctx = setup.ctx, w = setup.w, h = setup.h;
    ctx.fillStyle = C.panel;
    ctx.fillRect(0, 0, w, h);

    if (!sol) return;
    var bounds = computeSceneBounds();
    var proj = makeProjector(w, h, bounds);

    drawGroundGrid(ctx, proj, bounds, C);

    var pts = sol.points;
    var i;

    // Ground projection shadow and sparse drop lines
    if (pts.length > 1) {
      ctx.save();
      ctx.strokeStyle = C.shadow;
      ctx.lineWidth = 1.1;
      ctx.setLineDash([4, 3]);
      ctx.beginPath();
      for (i = 0; i < pts.length; i++) {
        var pg = proj([pts[i].x, pts[i].y, bounds.zFloor]);
        if (i === 0) ctx.moveTo(pg.sx, pg.sy);
        else ctx.lineTo(pg.sx, pg.sy);
      }
      ctx.stroke();
      ctx.setLineDash([]);

      var stride = Math.max(1, Math.floor(pts.length / 14));
      ctx.strokeStyle = C.drop;
      ctx.lineWidth = 1;
      for (i = 0; i < pts.length; i += stride) {
        var p3 = proj([pts[i].x, pts[i].y, pts[i].z]);
        var p0 = proj([pts[i].x, pts[i].y, bounds.zFloor]);
        ctx.beginPath();
        ctx.moveTo(p3.sx, p3.sy);
        ctx.lineTo(p0.sx, p0.sy);
        ctx.stroke();
      }
      ctx.restore();
    }

    // Depth-sorted translucent horn tori + spherical obstacle
    var quads = [];
    if (state.showTori) {
      var rgb0 = C.dark ? [96, 168, 240] : [18, 92, 162];
      var rgb1 = C.dark ? [96, 204, 118] : [42, 118, 52];
      collectHornTorusQuads(quads, sol.p0, sol.t0, sol.R, rgb0, C.dark ? 0.12 : 0.085, proj);
      collectHornTorusQuads(quads, sol.p1, sol.t1, sol.R, rgb1, C.dark ? 0.12 : 0.085, proj);
    }
    if (state.showObstacle && sol.obstacle) {
      var rgbObs = C.dark ? [239, 112, 100] : [184, 46, 36];
      collectSphereQuads(quads, sol.obstacle.center, sol.obstacle.radius, rgbObs, proj);
    }
    if (quads.length) {
      quads.sort(function (a, b) { return a.depth - b.depth; });
      ctx.save();
      ctx.lineWidth = 0.6;
      for (i = 0; i < quads.length; i++) {
        var q = quads[i];
        ctx.fillStyle = q.fill;
        ctx.strokeStyle = q.stroke;
        ctx.beginPath();
        ctx.moveTo(q.pts[0].sx, q.pts[0].sy);
        ctx.lineTo(q.pts[1].sx, q.pts[1].sy);
        ctx.lineTo(q.pts[2].sx, q.pts[2].sy);
        ctx.lineTo(q.pts[3].sx, q.pts[3].sy);
        ctx.closePath();
        ctx.fill();
        ctx.stroke();
      }
      ctx.restore();
    }

    // Highlight active maneuver meridian circles on T0 and T1
    if (state.showTori && sol.activePath) {
      var ap = sol.activePath;
      drawMeridianCircle(ctx, proj, sol.p0, sol.t0, ap.R0 || sol.R, ap.phi0, C.arc1, 1.35, true);
      drawMeridianCircle(ctx, proj, sol.p1, sol.t1, ap.R1 || sol.R, ap.phi1, C.arc2, 1.35, true);
    }

    // Optional decoupled horizontal-turn Dubins airplane comparison path
    if (state.showAirplane && sol.airplanePath && sol.airplanePath.points.length > 1) {
      var apts = sol.airplanePath.points;
      ctx.save();
      ctx.strokeStyle = C.airplane;
      ctx.lineWidth = 2.0;
      ctx.setLineDash([7, 5]);
      ctx.beginPath();
      for (i = 0; i < apts.length; i++) {
        var pa = proj([apts[i].x, apts[i].y, apts[i].z]);
        if (i === 0) ctx.moveTo(pa.sx, pa.sy);
        else ctx.lineTo(pa.sx, pa.sy);
      }
      ctx.stroke();
      ctx.setLineDash([]);
      ctx.restore();
    }

    // Active 3D Torus Path (color-coded by segment)
    if (pts.length > 1) {
      ctx.save();
      ctx.lineCap = 'round';
      ctx.lineJoin = 'round';
      for (i = 1; i < pts.length; i++) {
        var a = proj([pts[i - 1].x, pts[i - 1].y, pts[i - 1].z]);
        var b = proj([pts[i].x, pts[i].y, pts[i].z]);
        ctx.strokeStyle = segColor(pts[i].segType, C);
        ctx.lineWidth = 3.8;
        ctx.beginPath();
        ctx.moveTo(a.sx, a.sy);
        ctx.lineTo(b.sx, b.sy);
        ctx.stroke();
      }
      ctx.restore();

      // Transition markers between segments
      if (sol.activePath && sol.activePath.segments) {
        var segs = sol.activePath.segments;
        ctx.save();
        for (i = 1; i < segs.length; i++) {
          if (segs[i].length < 1e-8 && segs[i - 1].length < 1e-8) continue;
          var jp = proj(segs[i].pStart);
          ctx.fillStyle = C.panel;
          ctx.strokeStyle = C.ink;
          ctx.lineWidth = 1.8;
          ctx.beginPath();
          ctx.arc(jp.sx, jp.sy, 4.0, 0, TWO_PI);
          ctx.fill();
          ctx.stroke();
        }
        ctx.restore();
      }
    }

    // Start & goal poses with tangent arrows
    var tanLen = Math.min(1.15, bounds.span * 0.22);
    var pStart = proj(sol.p0);
    var pGoal = proj(sol.p1);
    drawArrow3D(ctx, proj, sol.p0, sol.t0, tanLen, C.straight, 2.5, 't0');
    drawArrow3D(ctx, proj, sol.p1, sol.t1, tanLen, C.arc2, 2.5, 't1');

    ctx.save();
    ctx.fillStyle = C.straight;
    ctx.beginPath();
    ctx.arc(pStart.sx, pStart.sy, 4.8, 0, TWO_PI);
    ctx.fill();
    ctx.fillStyle = C.arc2;
    ctx.beginPath();
    ctx.arc(pGoal.sx, pGoal.sy, 4.8, 0, TWO_PI);
    ctx.fill();
    ctx.font = '600 12px "Times New Roman", Times, serif';
    ctx.fillStyle = C.ink;
    ctx.fillText('start', pStart.sx + 7, pStart.sy + 14);
    ctx.fillText('goal', pGoal.sx + 7, pGoal.sy + 14);
    ctx.restore();

    // Animated 3D MAV glyph at current scrub position
    if (pts.length > 0) {
      var idx = Math.max(0, Math.min(pts.length - 1, Math.round(scrubFrac * (pts.length - 1))));
      drawMAVGlyph(ctx, proj, pts[idx], bounds, C);
    }

    // Top-left status badge
    ctx.save();
    var badgeText = sol.activePath ? sol.activePath.label : 'No feasible path';
    var badgeColor = (sol.activePath && sol.activePath.blocked) ? C.danger : C.arc2;
    if (!sol.obstacle && sol.activePath) badgeColor = C.straight;
    ctx.font = '600 12px sans-serif';
    var tw = ctx.measureText(badgeText).width;
    ctx.fillStyle = C.dark ? 'rgba(20,20,20,0.74)' : 'rgba(250,248,242,0.88)';
    ctx.strokeStyle = badgeColor;
    ctx.lineWidth = 1.2;
    ctx.beginPath();
    ctx.rect(10, 10, Math.min(w - 20, tw + 18), 24);
    ctx.fill();
    ctx.stroke();
    ctx.fillStyle = badgeColor;
    ctx.fillText(badgeText, 19, 26);

    // Bottom-left compact color legend
    ctx.font = '11px sans-serif';
    ctx.fillStyle = C.inkFaint;
    var leg = 'orange: arc on T0  |  blue: tangent S  |  green: arc on T1';
    if (state.showAirplane) leg += '  |  dashed: Dubins airplane';
    if (10 + ctx.measureText(leg).width > w - 8) {
      ctx.font = '10px sans-serif';
      leg = 'T0: orange | S: blue | T1: green' + (state.showAirplane ? ' | dashed: airplane' : '');
    }
    ctx.fillText(leg, 10, h - 10);
    ctx.restore();
  }

  function renderProfile() {
    var C = themeColors();
    var setup = setupCanvas(profCanvas, 0.54);
    var ctx = setup.ctx, w = setup.w, h = setup.h;
    ctx.fillStyle = C.panel;
    ctx.fillRect(0, 0, w, h);
    if (!sol) return;

    var padL = 50, padR = 14, padT = 18, padB = 24, gap = 28;
    var plotW = Math.max(80, w - padL - padR);
    var panelH = Math.max(48, (h - padT - padB - gap) / 2);

    // --- Top panel: Path length L(phi0) vs start roll-plane angle phi0 in [0, 360) ---
    var y1 = padT;
    var prof = sol.rollProfile || [];
    var lMin = Infinity, lMax = 0.0;
    var i;
    for (i = 0; i < prof.length; i++) {
      if (prof[i].L !== null && isFinite(prof[i].L)) {
        if (prof[i].L < lMin) lMin = prof[i].L;
        if (prof[i].L > lMax) lMax = prof[i].L;
      }
    }
    if (sol.cscCandidates) {
      for (i = 0; i < sol.cscCandidates.length; i++) {
        var cl = sol.cscCandidates[i].length;
        if (cl < lMin) lMin = cl;
        if (cl > lMax) lMax = cl;
      }
    }
    if (sol.activePath) {
      if (sol.activePath.length < lMin) lMin = sol.activePath.length;
      if (sol.activePath.length > lMax) lMax = sol.activePath.length;
    }
    if (!isFinite(lMin) || lMax <= 0) { lMin = 0; lMax = 10; }
    var lLo = Math.max(0.0, lMin * 0.88);
    var lHi = Math.max(lLo + 1.0, Math.min(lMax * 1.08, lMin * 4.5 + 8.0));

    // Shade obstacle-blocked angular regions on L(phi0)
    if (sol.obstacle && prof.length > 1) {
      var bw = plotW / prof.length;
      ctx.save();
      for (i = 0; i < prof.length; i++) {
        var bx = padL + plotW * (prof[i].phiDeg / 360.0);
        ctx.fillStyle = prof[i].blocked ? C.blockedFill : C.clearFill;
        ctx.fillRect(bx, y1, bw + 0.8, panelH);
      }
      ctx.restore();
    }

    // Frame & labels for top panel
    ctx.save();
    ctx.strokeStyle = C.border;
    ctx.lineWidth = 1;
    ctx.strokeRect(padL, y1, plotW, panelH);
    ctx.fillStyle = C.ink;
    ctx.font = '600 11px sans-serif';
    var topTitle = 'Path length L(phi0) vs start roll angle phi0 (click to inspect roll)';
    if (padL + 4 + ctx.measureText(topTitle).width > w - 6) {
      topTitle = 'L(phi0) vs roll phi0 (click to inspect)';
    }
    var topTitleX = Math.max(6, Math.min(padL + 4, w - ctx.measureText(topTitle).width - 6));
    ctx.fillText(topTitle, topTitleX, y1 - 4);
    ctx.fillStyle = C.inkFaint;
    ctx.font = '10px sans-serif';
    ctx.textAlign = 'right';
    ctx.fillText(lHi.toFixed(1), padL - 5, y1 + 9);
    ctx.fillText(lLo.toFixed(1), padL - 5, y1 + panelH);
    ctx.textAlign = 'left';
    ctx.restore();

    // Draw L(phi0) curve
    if (prof.length > 1) {
      ctx.save();
      ctx.lineWidth = 2.0;
      for (i = 1; i < prof.length; i++) {
        if (prof[i - 1].L === null || prof[i].L === null) continue;
        var xa = padL + plotW * (prof[i - 1].phiDeg / 360.0);
        var xb = padL + plotW * (prof[i].phiDeg / 360.0);
        var la = Math.min(lHi, Math.max(lLo, prof[i - 1].L));
        var lb = Math.min(lHi, Math.max(lLo, prof[i].L));
        var ya = y1 + panelH * (1.0 - (la - lLo) / (lHi - lLo));
        var yb = y1 + panelH * (1.0 - (lb - lLo) / (lHi - lLo));
        var isBlk = prof[i - 1].blocked || prof[i].blocked;
        ctx.strokeStyle = isBlk ? C.danger : C.arc2;
        ctx.setLineDash(isBlk ? [4, 3] : []);
        ctx.beginPath();
        ctx.moveTo(xa, ya);
        ctx.lineTo(xb, yb);
        ctx.stroke();
      }
      ctx.setLineDash([]);
      ctx.restore();
    }

    // Plot discrete exact CSC roots as circles
    if (sol.cscCandidates) {
      ctx.save();
      for (i = 0; i < sol.cscCandidates.length; i++) {
        var cand = sol.cscCandidates[i];
        var cx = padL + plotW * ((cand.phi0 * RAD) / 360.0);
        var lc = Math.min(lHi, Math.max(lLo, cand.length));
        var cy = y1 + panelH * (1.0 - (lc - lLo) / (lHi - lLo));
        ctx.fillStyle = cand.blocked ? C.danger : C.panel;
        ctx.strokeStyle = cand.blocked ? C.danger : C.straight;
        ctx.lineWidth = 1.8;
        ctx.beginPath();
        ctx.arc(cx, cy, 4.0, 0, TWO_PI);
        ctx.fill();
        ctx.stroke();
      }
      ctx.restore();
    }

    // Highlight active path roll angle phi0*
    if (sol.activePath) {
      var actPhiDeg = sol.activePath.phi0 * RAD;
      var ax = padL + plotW * (actPhiDeg / 360.0);
      var al = Math.min(lHi, Math.max(lLo, sol.activePath.length));
      var ay = y1 + panelH * (1.0 - (al - lLo) / (lHi - lLo));
      ctx.save();
      ctx.strokeStyle = C.arc1;
      ctx.setLineDash([3, 2]);
      ctx.lineWidth = 1.2;
      ctx.beginPath();
      ctx.moveTo(ax, y1);
      ctx.lineTo(ax, y1 + panelH);
      ctx.stroke();
      ctx.setLineDash([]);
      ctx.fillStyle = C.arc1;
      ctx.strokeStyle = C.panel;
      ctx.lineWidth = 1.8;
      ctx.beginPath();
      ctx.arc(ax, ay, 5.4, 0, TWO_PI);
      ctx.fill();
      ctx.stroke();
      ctx.restore();
    }

    // Angle tick labels under top panel
    ctx.save();
    ctx.fillStyle = C.inkFaint;
    ctx.font = '10px sans-serif';
    var ticks = [0, 90, 180, 270, 360];
    for (i = 0; i < ticks.length; i++) {
      var tx = padL + plotW * (ticks[i] / 360.0);
      var lbl = ticks[i] + ' deg';
      var off = i === 0 ? 0 : (i === ticks.length - 1 ? -ctx.measureText(lbl).width : -0.5 * ctx.measureText(lbl).width);
      ctx.fillText(lbl, tx + off, y1 + panelH + 11);
    }
    ctx.restore();

    // --- Bottom panel: Curvature profile kappa(s) vs arc length s ---
    var y2 = y1 + panelH + gap;
    var pts = sol.points || [];
    var sTotal = pts.length ? Math.max(1e-6, pts[pts.length - 1].s) : 1.0;
    var kLim = 1.0 / sol.R;
    var kHi = Math.max(0.5, kLim * 1.25);

    ctx.save();
    ctx.strokeStyle = C.border;
    ctx.lineWidth = 1;
    ctx.strokeRect(padL, y2, plotW, panelH);
    ctx.fillStyle = C.ink;
    ctx.font = '600 11px sans-serif';
    var botTitle = 'Curvature profile kappa(s)  (dashed: bound 1/R = ' + kLim.toFixed(2) + ')';
    if (padL + 4 + ctx.measureText(botTitle).width > w - 6) {
      botTitle = 'Curvature kappa(s) (bound 1/R = ' + kLim.toFixed(2) + ')';
    }
    var botTitleX = Math.max(6, Math.min(padL + 4, w - ctx.measureText(botTitle).width - 6));
    ctx.fillText(botTitle, botTitleX, y2 - 4);
    ctx.fillStyle = C.inkFaint;
    ctx.font = '10px sans-serif';
    ctx.textAlign = 'right';
    ctx.fillText(kHi.toFixed(2), padL - 5, y2 + 9);
    ctx.fillText('0.00', padL - 5, y2 + panelH);
    ctx.textAlign = 'left';

    // Dashed horizontal bound kappa = 1/R
    var yLim = y2 + panelH * (1.0 - kLim / kHi);
    ctx.strokeStyle = C.inkFaint;
    ctx.setLineDash([5, 3]);
    ctx.beginPath();
    ctx.moveTo(padL, yLim);
    ctx.lineTo(padL + plotW, yLim);
    ctx.stroke();
    ctx.setLineDash([]);
    ctx.restore();

    // Color-coded curvature segments
    if (pts.length > 1) {
      ctx.save();
      ctx.lineWidth = 2.4;
      for (i = 1; i < pts.length; i++) {
        var xa2 = padL + plotW * (pts[i - 1].s / sTotal);
        var xb2 = padL + plotW * (pts[i].s / sTotal);
        var ya2 = y2 + panelH * (1.0 - Math.min(kHi, pts[i - 1].kappa) / kHi);
        var yb2 = y2 + panelH * (1.0 - Math.min(kHi, pts[i].kappa) / kHi);
        ctx.strokeStyle = segColor(pts[i].segType, C);
        ctx.beginPath();
        ctx.moveTo(xa2, ya2);
        ctx.lineTo(xb2, yb2);
        ctx.stroke();
      }
      ctx.restore();

      // Scrub cursor on bottom panel
      var idx = Math.max(0, Math.min(pts.length - 1, Math.round(scrubFrac * (pts.length - 1))));
      var scrubX = padL + plotW * (pts[idx].s / sTotal);
      ctx.save();
      ctx.strokeStyle = C.ink;
      ctx.globalAlpha = 0.6;
      ctx.lineWidth = 1.3;
      ctx.setLineDash([3, 2]);
      ctx.beginPath();
      ctx.moveTo(scrubX, y2);
      ctx.lineTo(scrubX, y2 + panelH);
      ctx.stroke();
      ctx.setLineDash([]);
      ctx.restore();
    }

    ctx.save();
    ctx.fillStyle = C.inkFaint;
    ctx.font = '10px sans-serif';
    var startLbl = 's = 0';
    ctx.fillText(startLbl, padL, h - 6);
    var endLbl = 's = ' + sTotal.toFixed(2);
    ctx.fillText(endLbl, padL + plotW - ctx.measureText(endLbl).width, h - 6);
    var availW = plotW - ctx.measureText(startLbl).width - ctx.measureText(endLbl).width - 14;
    var midLbl = 'arc length s (click or drag to scrub MAV)';
    if (ctx.measureText(midLbl).width > availW) midLbl = 'arc length s (drag to scrub)';
    if (ctx.measureText(midLbl).width > availW) midLbl = 'arc length s';
    if (ctx.measureText(midLbl).width <= availW) {
      ctx.fillText(midLbl, padL + 0.5 * (plotW - ctx.measureText(midLbl).width), h - 6);
    }
    ctx.restore();
  }

  function populateCandidates() {
    var sel = $('candidate');
    if (!sel || !sol) return;
    sel.innerHTML = '';
    var cands = sol.candidates || [];
    for (var i = 0; i < cands.length; i++) {
      var c = cands[i];
      var opt = document.createElement('option');
      opt.value = String(i);
      var tag = c.blocked ? ' [blocked]' : '';
      opt.textContent = c.label + ' (L = ' + c.length.toFixed(3) + ')' + tag;
      sel.appendChild(opt);
    }
    if (state.customPhiDeg !== null && sol.activePath) {
      var copt = document.createElement('option');
      copt.value = 'custom';
      copt.textContent = sol.activePath.label + ' (L = ' + sol.activePath.length.toFixed(3) + ')';
      sel.appendChild(copt);
      sel.value = 'custom';
    } else if (cands.length) {
      var idx = Math.max(0, Math.min(cands.length - 1, state.candidateIndex));
      sel.value = String(idx);
    }
  }

  function updateReadout() {
    var el = $('readout');
    if (!el || !sol || !sol.activePath) return;
    var ap = sol.activePath;
    var m = sol.metrics;
    var lines = [];
    lines.push('active: ' + ap.label + '  [' + ap.kind + ']');
    lines.push('length L: ' + ap.length.toFixed(4) + '  (CSC roots: ' + sol.cscCandidates.length + (sol.cccCandidate ? ', CCC found' : '') + ')');
    lines.push('roll angles: phi0 = ' + (ap.phi0 * RAD).toFixed(1) + ' deg,  phi1 = ' + (ap.phi1 * RAD).toFixed(1) + ' deg');
    if (sol.airplanePath) {
      var la = sol.airplanePath.length;
      var diffPct = 100.0 * (la - ap.length) / Math.max(1e-6, ap.length);
      lines.push('Dubins airplane: L = ' + la.toFixed(3) + ' (' + sol.airplanePath.helixTurns + ' helix, ' + (diffPct >= 0 ? '+' : '-') + Math.abs(diffPct).toFixed(1) + '% vs torus)');
    }
    if (sol.obstacle) {
      var clr = m.minObstacleClearance;
      lines.push('obstacle clearance: ' + clr.toFixed(3) + (clr > 0 ? ' (collision-free)' : ' (intersects sphere)'));
    }
    lines.push('max kappa: ' + m.maxArcKappa.toFixed(4) + ' <= 1/R = ' + m.kappaLimit.toFixed(4));
    lines.push('G1 join err: pos ' + m.maxJoinPosErr.toExponential(1) + ', tan ' + m.maxJoinTanErr.toExponential(1));
    lines.push('goal err: pos ' + m.goalPosErr.toExponential(1) + ', tan ' + m.goalTanErr.toExponential(1) + '  (' + sol.computeMs.toFixed(1) + ' ms)');
    el.textContent = lines.join('\n');
  }

  function updateLabels() {
    if ($('radius-val')) $('radius-val').textContent = state.R.toFixed(2);
    if ($('gx-val')) $('gx-val').textContent = state.gx.toFixed(2);
    if ($('gy-val')) $('gy-val').textContent = state.gy.toFixed(2);
    if ($('gz-val')) $('gz-val').textContent = state.gz.toFixed(2);
    if ($('gyaw-val')) $('gyaw-val').textContent = state.gyaw.toFixed(0) + ' deg';
    if ($('gpitch-val')) $('gpitch-val').textContent = state.gpitch.toFixed(0) + ' deg';
    if ($('scrub-val')) $('scrub-val').textContent = Math.round(scrubFrac * 100) + '%';
  }

  function renderAll() {
    render3D();
    renderProfile();
  }

  function solveNow(fast) {
    sol = T3.solve({
      p0: state.p0,
      yaw0: state.yaw0,
      pitch0: state.pitch0,
      gx: state.gx,
      gy: state.gy,
      gz: state.gz,
      gyaw: state.gyaw,
      gpitch: state.gpitch,
      R: state.R,
      showObstacle: state.showObstacle,
      obstacle: state.obstacle,
      candidateIndex: state.candidateIndex,
      customPhiDeg: state.customPhiDeg,
      fast: Boolean(fast)
    });
    populateCandidates();
    updateLabels();
    updateReadout();
    renderAll();
  }

  function loadPreset(key) {
    var pr = T3.PRESETS[key];
    if (!pr) return;
    stopPlay();
    state.preset = key;
    state.p0 = pr.p0.slice();
    state.yaw0 = pr.yaw0;
    state.pitch0 = pr.pitch0;
    state.gx = pr.gx;
    state.gy = pr.gy;
    state.gz = pr.gz;
    state.gyaw = pr.gyaw;
    state.gpitch = pr.gpitch;
    state.R = pr.R;
    state.showTori = pr.showTori;
    state.showObstacle = pr.showObstacle;
    state.showAirplane = pr.showAirplane;
    state.obstacle = { center: pr.obstacle.center.slice(), radius: pr.obstacle.radius };
    state.candidateIndex = 0;
    state.customPhiDeg = null;
    state.scrubPct = 45;
    scrubFrac = 0.45;

    if ($('preset')) $('preset').value = key;
    if ($('radius')) $('radius').value = String(pr.R);
    if ($('gx')) $('gx').value = String(pr.gx);
    if ($('gy')) $('gy').value = String(pr.gy);
    if ($('gz')) $('gz').value = String(pr.gz);
    if ($('gyaw')) $('gyaw').value = String(pr.gyaw);
    if ($('gpitch')) $('gpitch').value = String(pr.gpitch);
    if ($('scrub')) $('scrub').value = '45';
    if ($('show-tori')) $('show-tori').checked = pr.showTori;
    if ($('show-obstacle')) $('show-obstacle').checked = pr.showObstacle;
    if ($('show-airplane')) $('show-airplane').checked = pr.showAirplane;

    cam = { az: pr.cam.az, el: pr.cam.el, zoom: pr.cam.zoom };
    solveNow(false);
  }

  function resetAll() {
    loadPreset('steep_climb');
  }

  function stopPlay() {
    state.playing = false;
    if (rafId) {
      cancelAnimationFrame(rafId);
      rafId = 0;
    }
    if ($('play-btn')) $('play-btn').textContent = 'Play';
  }

  function startPlay() {
    if (state.playing) return;
    if (scrubFrac >= 0.995) scrubFrac = 0.0;
    state.playing = true;
    if ($('play-btn')) $('play-btn').textContent = 'Pause';
    lastTs = performance.now();

    function tick(ts) {
      if (!state.playing) return;
      var dt = Math.min(0.08, Math.max(0.0, (ts - lastTs) / 1000.0));
      lastTs = ts;
      scrubFrac += dt * 0.25;
      if (scrubFrac >= 1.0) {
        scrubFrac = 1.0;
        state.scrubPct = 100;
        if ($('scrub')) $('scrub').value = '100';
        updateLabels();
        renderAll();
        stopPlay();
        return;
      }
      state.scrubPct = Math.round(scrubFrac * 100);
      if ($('scrub')) $('scrub').value = String(state.scrubPct);
      updateLabels();
      renderAll();
      rafId = requestAnimationFrame(tick);
    }
    rafId = requestAnimationFrame(tick);
  }

  // Orbit & zoom pointer controls on 3D canvas
  var drag = null;
  viewCanvas.addEventListener('pointerdown', function (e) {
    drag = { x: e.clientX, y: e.clientY, az: cam.az, el: cam.el };
    if (viewCanvas.setPointerCapture) viewCanvas.setPointerCapture(e.pointerId);
  });
  viewCanvas.addEventListener('pointermove', function (e) {
    if (!drag) return;
    cam.az = drag.az + (e.clientX - drag.x) * 0.008;
    cam.el = Math.max(-1.45, Math.min(1.45, drag.el + (e.clientY - drag.y) * 0.008));
    render3D();
  });
  viewCanvas.addEventListener('pointerup', function () { drag = null; });
  viewCanvas.addEventListener('pointercancel', function () { drag = null; });
  viewCanvas.addEventListener('wheel', function (e) {
    e.preventDefault();
    var factor = e.deltaY > 0 ? 0.92 : 1.08;
    cam.zoom = Math.max(0.45, Math.min(2.6, cam.zoom * factor));
    render3D();
  }, { passive: false });

  // Interactive diagnostic chart: top half inspects roll angle phi0, bottom half scrubs arc length s
  var profMode = null;
  function handleProfilePointer(e, isDown) {
    var rect = profCanvas.getBoundingClientRect();
    var padL = 50, padR = 14;
    var fracX = Math.max(0, Math.min(1, (e.clientX - rect.left - padL) / Math.max(20, rect.width - padL - padR)));
    var relY = (e.clientY - rect.top) / Math.max(1, rect.height);
    if (isDown) {
      profMode = relY < 0.5 ? 'roll' : 'scrub';
    }
    if (profMode === 'scrub') {
      stopPlay();
      scrubFrac = fracX;
      state.scrubPct = Math.round(scrubFrac * 100);
      if ($('scrub')) $('scrub').value = String(state.scrubPct);
      updateLabels();
      renderAll();
    } else if (profMode === 'roll') {
      state.customPhiDeg = Math.round(fracX * 360);
      solveNow(true);
    }
  }
  profCanvas.addEventListener('pointerdown', function (e) {
    if (profCanvas.setPointerCapture) profCanvas.setPointerCapture(e.pointerId);
    handleProfilePointer(e, true);
  });
  profCanvas.addEventListener('pointermove', function (e) {
    if (!profMode) return;
    handleProfilePointer(e, false);
  });
  profCanvas.addEventListener('pointerup', function () {
    if (profMode === 'roll') solveNow(false);
    profMode = null;
  });
  profCanvas.addEventListener('pointercancel', function () { profMode = null; });

  // Bind UI controls
  if ($('view-3d')) $('view-3d').addEventListener('click', function () {
    var pr = T3.PRESETS[state.preset];
    cam = pr ? { az: pr.cam.az, el: pr.cam.el, zoom: pr.cam.zoom } : { az: -0.78, el: 0.42, zoom: 1.02 };
    render3D();
  });
  if ($('view-top')) $('view-top').addEventListener('click', function () {
    cam = { az: 0.0, el: 1.44, zoom: 1.02 };
    render3D();
  });
  if ($('view-side')) $('view-side').addEventListener('click', function () {
    cam = { az: 0.0, el: 0.02, zoom: 1.02 };
    render3D();
  });
  if ($('play-btn')) $('play-btn').addEventListener('click', function () {
    if (state.playing) stopPlay();
    else startPlay();
  });
  if ($('reset-btn')) $('reset-btn').addEventListener('click', resetAll);
  if ($('preset')) $('preset').addEventListener('change', function () {
    loadPreset(this.value);
  });
  if ($('candidate')) $('candidate').addEventListener('change', function () {
    if (this.value === 'custom') return;
    state.customPhiDeg = null;
    state.candidateIndex = parseInt(this.value, 10) || 0;
    solveNow(false);
  });

  function bindSlider(id, prop) {
    var el = $(id);
    if (!el) return;
    el.addEventListener('input', function () {
      state[prop] = parseFloat(this.value);
      state.candidateIndex = 0;
      state.customPhiDeg = null;
      // Keep obstacle centered along chord when obstacle toggle is active on non-obstacle presets
      if (state.preset !== 'obstacle_bypass') {
        state.obstacle.center = [0.5 * state.gx, 0.5 * state.gy, 0.5 * state.gz];
      }
      solveNow(true);
    });
    el.addEventListener('change', function () {
      state[prop] = parseFloat(this.value);
      state.candidateIndex = 0;
      state.customPhiDeg = null;
      solveNow(false);
    });
  }
  bindSlider('radius', 'R');
  bindSlider('gx', 'gx');
  bindSlider('gy', 'gy');
  bindSlider('gz', 'gz');
  bindSlider('gyaw', 'gyaw');
  bindSlider('gpitch', 'gpitch');

  if ($('scrub')) $('scrub').addEventListener('input', function () {
    stopPlay();
    state.scrubPct = parseFloat(this.value);
    scrubFrac = state.scrubPct / 100.0;
    updateLabels();
    renderAll();
  });
  if ($('show-tori')) $('show-tori').addEventListener('change', function () {
    state.showTori = this.checked;
    render3D();
  });
  if ($('show-obstacle')) $('show-obstacle').addEventListener('change', function () {
    state.showObstacle = this.checked;
    state.candidateIndex = 0;
    state.customPhiDeg = null;
    if (state.showObstacle && state.preset !== 'obstacle_bypass') {
      state.obstacle = {
        center: [0.5 * state.gx, 0.5 * state.gy, 0.5 * state.gz],
        radius: Math.max(0.65, Math.min(1.05, 0.24 * Math.hypot(state.gx, state.gy, state.gz)))
      };
    }
    solveNow(false);
  });
  if ($('show-airplane')) $('show-airplane').addEventListener('change', function () {
    state.showAirplane = this.checked;
    render3D();
  });

  // Rich CSV export (# frame: header + s,x,y,z,tx,ty,tz,kappa,seg_type)
  function buildRichCsv() {
    if (!sol || !sol.points || !sol.points.length) return null;
    var lines = [];
    lines.push('# source: dubinspaths.com/torus-3d-paths.html');
    lines.push('# title: Torus-based 3D curvature-constrained paths');
    lines.push('# frame: 3D world coordinates (x, y, z) from start pose (p0, t0) to goal pose (p1, t1); unit tangent (tx, ty, tz), spatial curvature kappa, and segment type seg_type (C1 on start horn torus T0, S common tangent line, Cm intermediate arc, C2 on goal horn torus T1)');
    lines.push('# reference: R. D. Hurley, R. Lind, and J. J. Kehoe, "A Torus Based Three Dimensional Motion Planning Model for Very Maneuverable Micro Air Vehicles," AIAA Guidance, Navigation, and Control (GNC) Conference, AIAA 2013-4938, 2013.');
    lines.push('# parameters: preset=' + state.preset + ', R=' + sol.R.toFixed(3) + ', goal=(' + sol.p1[0].toFixed(3) + ',' + sol.p1[1].toFixed(3) + ',' + sol.p1[2].toFixed(3) + '), yaw1=' + sol.yaw1.toFixed(1) + 'deg, pitch1=' + sol.pitch1.toFixed(1) + 'deg, path=' + sol.activePath.kind + ', length=' + sol.activePath.length.toFixed(6));
    lines.push('s,x,y,z,tx,ty,tz,kappa,seg_type');

    for (var i = 0; i < sol.points.length; i++) {
      var pt = sol.points[i];
      lines.push([
        pt.s.toFixed(6),
        pt.x.toFixed(6),
        pt.y.toFixed(6),
        pt.z.toFixed(6),
        pt.tx.toFixed(6),
        pt.ty.toFixed(6),
        pt.tz.toFixed(6),
        pt.kappa.toFixed(6),
        pt.segType
      ].join(','));
    }

    return {
      csv: lines.join('\n') + '\n',
      filename: 'torus-3d-path.csv',
      rows: sol.points.length
    };
  }

  var csvBtn = $('export-csv-btn');
  if (csvBtn) {
    var csvTimer = 0;
    csvBtn.addEventListener('click', function () {
      var data = buildRichCsv();
      if (csvTimer) clearTimeout(csvTimer);
      if (data) {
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
        csvBtn.textContent = 'CSV downloaded';
      } else {
        csvBtn.textContent = 'No path';
      }
      csvTimer = setTimeout(function () {
        csvBtn.textContent = 'Download CSV';
      }, 2000);
    });
  }

  // Register fallback provider with site-wide DubinsExport
  (window.__dubinsCsvProviders = window.__dubinsCsvProviders || []).push(function () {
    if (!sol || !sol.points || !sol.points.length) return null;
    return {
      frame: '3D world coordinates (x, y, z) on start and goal horn tori',
      points: sol.points.map(function (pt) {
        return { x: pt.x, y: pt.y, z: pt.z };
      }),
      params: {
        preset: state.preset,
        R: sol.R.toFixed(2),
        path: sol.activePath ? sol.activePath.kind : 'none'
      }
    };
  });
  if (window.DubinsExport && window.DubinsExport.syncCsv) window.DubinsExport.syncCsv();

  window.addEventListener('resize', renderAll);
  if (typeof ResizeObserver !== 'undefined') {
    new ResizeObserver(renderAll).observe(viewCanvas);
  }
  if (typeof MutationObserver !== 'undefined') {
    new MutationObserver(renderAll).observe(document.documentElement, {
      attributes: true,
      attributeFilter: ['data-theme', 'class']
    });
  }

  window.Torus3DPathsApp = {
    getState: function () { return state; },
    getSolution: function () { return sol; },
    loadPreset: loadPreset,
    solveNow: solveNow,
    buildRichCsv: buildRichCsv
  };

  loadPreset('steep_climb');
})();
