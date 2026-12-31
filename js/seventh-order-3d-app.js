// Interactive 3D visualization, curvature-colored 7th-order G3 spline,
// 3D curvature comb, Bezier control polygon, cubic Hermite comparison,
// animated Frenet-banked aircraft, and two-band curvature/pitch diagnostic
// chart for 3D paths with continuous bounded curvature and pitch.
// Pure ASCII only.

(function () {
  'use strict';

  var S7 = window.SeventhOrder3D;
  if (!S7) return;

  var $ = function (id) { return document.getElementById(id); };
  var viewCanvas = $('canvas');
  var profCanvas = $('profile');
  if (!viewCanvas || !profCanvas) return;

  var TWO_PI = 2.0 * Math.PI;

  var state = {
    preset: 'climbing_s',
    Rmin: 1.50,
    gmaxDeg: 22.0,
    gz: 2.8,
    gyaw: 35.0,
    gpitch: 8.0,
    showCubic: true,
    showComb: false,
    showBezier: false,
    showObstacle: false,
    waypoints: [],
    obstacle: { center: [3.5, 2.5, 1.4], radius: 1.25 },
    scrubPct: 45,
    playing: false
  };

  var cam = { az: -0.78, el: 0.42, zoom: 1.02 };
  var sol = null;
  var scrubFrac = 0.45;
  var rafId = 0;
  var lastTs = 0;

  function cloneWaypoints(wps) {
    var out = [];
    for (var i = 0; i < wps.length; i++) {
      out.push({
        p: [wps[i].p[0], wps[i].p[1], wps[i].p[2]],
        yaw: wps[i].yaw,
        pitch: wps[i].pitch
      });
    }
    return out;
  }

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
      accent: dark ? '#f08a46' : '#c04b10',
      cobalt: dark ? '#64aef0' : '#0b5394',
      teal: dark ? '#4cc2b8' : '#137a72',
      green: dark ? '#68cf70' : '#2e6b30',
      danger: dark ? '#ef7064' : '#b82e24',
      cubic: dark ? '#9aa8c4' : '#586985',
      bezier: dark ? 'rgba(100,174,240,0.55)' : 'rgba(11,83,148,0.45)',
      comb: dark ? 'rgba(240,138,70,0.68)' : 'rgba(192,75,16,0.58)',
      grid: dark ? 'rgba(255,255,255,0.08)' : 'rgba(28,28,28,0.09)',
      shadow: dark ? 'rgba(255,255,255,0.16)' : 'rgba(28,28,28,0.15)',
      drop: dark ? 'rgba(255,255,255,0.10)' : 'rgba(28,28,28,0.10)',
      safeBand: dark ? 'rgba(104,207,112,0.10)' : 'rgba(46,107,48,0.08)',
      warnBand: dark ? 'rgba(239,112,100,0.12)' : 'rgba(184,46,36,0.08)'
    };
  }

  // Smooth colormap from cobalt/teal (low kappa) -> amber -> deep orange (near kmax)
  function curvatureColor(ratio, dark) {
    var t = Math.max(0.0, Math.min(1.0, ratio));
    var r, g, b;
    if (dark) {
      if (t < 0.5) {
        var u = t * 2.0;
        r = Math.round(76 + u * (110 - 76));
        g = Math.round(182 + u * (205 - 182));
        b = Math.round(235 + u * (138 - 235));
      } else {
        var v = (t - 0.5) * 2.0;
        r = Math.round(110 + v * (244 - 110));
        g = Math.round(205 + v * (126 - 205));
        b = Math.round(138 + v * (66 - 138));
      }
    } else {
      if (t < 0.5) {
        var u2 = t * 2.0;
        r = Math.round(14 + u2 * (26 - 14));
        g = Math.round(92 + u2 * (142 - 92));
        b = Math.round(158 + u2 * (114 - 158));
      } else {
        var v2 = (t - 0.5) * 2.0;
        r = Math.round(26 + v2 * (198 - 26));
        g = Math.round(142 + v2 * (72 - 142));
        b = Math.round(114 + v2 * (16 - 114));
      }
    }
    return 'rgb(' + r + ',' + g + ',' + b + ')';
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
    var minX = -1.5, maxX = 2.0;
    var minY = -1.5, maxY = 2.0;
    var minZ = -0.5, maxZ = 2.0;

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
      var i;
      for (i = 0; i < sol.poses.length; i++) {
        addPt(sol.poses[i].p, 0.9);
      }
      for (i = 0; i < sol.points.length; i += 3) {
        var pt = sol.points[i];
        addPt([pt.x, pt.y, pt.z], 0.35);
      }
      if (state.showCubic && sol.cubic && sol.cubic.points) {
        for (i = 0; i < sol.cubic.points.length; i += 4) {
          var cp = sol.cubic.points[i];
          addPt([cp.x, cp.y, cp.z], 0.25);
        }
      }
      if (state.showObstacle && sol.obstacle) {
        addPt(sol.obstacle.center, sol.obstacle.radius * 1.15);
      }
    }

    var cx = 0.5 * (minX + maxX);
    var cy = 0.5 * (minY + maxY);
    var cz = 0.5 * (minZ + maxZ);
    var span = Math.max(maxX - minX, maxY - minY, maxZ - minZ, 4.0);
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
    var camDist = bounds.span * 3.8;
    var c = bounds.center;

    return function proj(p) {
      var x = p[0] - c[0];
      var y = p[1] - c[1];
      var z = p[2] - c[2];
      var rx = ca * x - sa * y;
      var ry = sa * x + ca * y;
      var depth = ce * ry - se * z;
      var sy3 = se * ry + ce * z;
      var persp = camDist / Math.max(bounds.span * 0.45, camDist - depth * 0.50);
      return {
        sx: sx0 + rx * scale * persp,
        sy: sy0 - sy3 * scale * persp,
        depth: depth,
        scale: scale * persp
      };
    };
  }

  function drawGroundGrid(ctx, proj, bounds, C) {
    var zf = bounds.zFloor;
    var step = bounds.span > 16.0 ? 4.0 : (bounds.span > 8.5 ? 2.0 : 1.0);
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

    var axLen = step * 1.1;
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

  function drawTangentCone(ctx, proj, origin, vec, len, color, label) {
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
    ctx.lineWidth = 2.4;
    ctx.lineCap = 'round';
    ctx.beginPath();
    ctx.moveTo(a.sx, a.sy);
    ctx.lineTo(b.sx, b.sy);
    ctx.stroke();

    if (pixLen > 5) {
      var ang = Math.atan2(dy, dx);
      var hl = Math.min(12, Math.max(7, pixLen * 0.30));
      ctx.beginPath();
      ctx.moveTo(b.sx, b.sy);
      ctx.lineTo(b.sx - hl * Math.cos(ang - 0.40), b.sy - hl * Math.sin(ang - 0.40));
      ctx.lineTo(b.sx - hl * Math.cos(ang + 0.40), b.sy - hl * Math.sin(ang + 0.40));
      ctx.closePath();
      ctx.fill();
    }

    ctx.beginPath();
    ctx.arc(a.sx, a.sy, 4.4, 0, TWO_PI);
    ctx.fill();

    if (label) {
      ctx.font = '600 11.5px "Times New Roman", Times, serif';
      ctx.fillText(label, a.sx + 7, a.sy - 6);
    }
    ctx.restore();
  }

  function drawSphereObstacle(ctx, proj, center, radius, C) {
    var rgb = C.dark ? [239, 112, 100] : [184, 46, 36];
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

    var quads = [];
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
          stroke: 'rgba(' + rgb[0] + ',' + rgb[1] + ',' + rgb[2] + ',0.30)'
        });
      }
    }
    quads.sort(function (a, b) { return a.depth - b.depth; });
    ctx.save();
    ctx.lineWidth = 0.6;
    for (i = 0; i < quads.length; i++) {
      var qd = quads[i];
      ctx.fillStyle = qd.fill;
      ctx.strokeStyle = qd.stroke;
      ctx.beginPath();
      ctx.moveTo(qd.pts[0].sx, qd.pts[0].sy);
      ctx.lineTo(qd.pts[1].sx, qd.pts[1].sy);
      ctx.lineTo(qd.pts[2].sx, qd.pts[2].sy);
      ctx.lineTo(qd.pts[3].sx, qd.pts[3].sy);
      ctx.closePath();
      ctx.fill();
      ctx.stroke();
    }
    ctx.restore();
  }

  // Draw animated fixed-wing aircraft aligned to Frenet/coordinated-turn bank frame
  function drawAircraft(ctx, proj, pt, bounds, C) {
    var pos = [pt.x, pt.y, pt.z];
    var fwd = [pt.tx, pt.ty, pt.tz];
    // Coordinated-turn lift/up vector blends vertical gravity with lateral centripetal acceleration
    var bankGain = 1.65;
    var upRaw = [
      pt.kx * bankGain,
      pt.ky * bankGain,
      1.0 + pt.kz * bankGain
    ];
    // Project out forward component so up is orthogonal to fwd
    var dotUF = upRaw[0] * fwd[0] + upRaw[1] * fwd[1] + upRaw[2] * fwd[2];
    var up = [upRaw[0] - dotUF * fwd[0], upRaw[1] - dotUF * fwd[1], upRaw[2] - dotUF * fwd[2]];
    var un = Math.hypot(up[0], up[1], up[2]);
    if (un < 1e-6) {
      up = [0.0, 0.0, 1.0];
    } else {
      up = [up[0] / un, up[1] / un, up[2] / un];
    }
    // Wing left vector = up x fwd
    var wing = [
      up[1] * fwd[2] - up[2] * fwd[1],
      up[2] * fwd[0] - up[0] * fwd[2],
      up[0] * fwd[1] - up[1] * fwd[0]
    ];
    var wn = Math.hypot(wing[0], wing[1], wing[2]);
    if (wn > 1e-6) wing = [wing[0] / wn, wing[1] / wn, wing[2] / wn];

    var sz = Math.min(0.85, bounds.span * 0.068);
    var nose = [pos[0] + fwd[0] * sz * 1.4, pos[1] + fwd[1] * sz * 1.4, pos[2] + fwd[2] * sz * 1.4];
    var tail = [pos[0] - fwd[0] * sz * 0.85, pos[1] - fwd[1] * sz * 0.85, pos[2] - fwd[2] * sz * 0.85];
    var finTop = [tail[0] + up[0] * sz * 0.48, tail[1] + up[1] * sz * 0.48, tail[2] + up[2] * sz * 0.48];
    var wL = [
      pos[0] - fwd[0] * sz * 0.25 + wing[0] * sz * 1.20,
      pos[1] - fwd[1] * sz * 0.25 + wing[1] * sz * 1.20,
      pos[2] - fwd[2] * sz * 0.25 + wing[2] * sz * 1.20
    ];
    var wR = [
      pos[0] - fwd[0] * sz * 0.25 - wing[0] * sz * 1.20,
      pos[1] - fwd[1] * sz * 0.25 - wing[1] * sz * 1.20,
      pos[2] - fwd[2] * sz * 0.25 - wing[2] * sz * 1.20
    ];

    var pn = proj(nose);
    var pt2 = proj(tail);
    var pf = proj(finTop);
    var pl = proj(wL);
    var pr = proj(wR);

    ctx.save();
    ctx.fillStyle = C.accent;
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

    // Vertical tail fin showing aircraft bank angle clearly
    ctx.beginPath();
    ctx.moveTo(pt2.sx, pt2.sy);
    ctx.lineTo(pf.sx, pf.sy);
    ctx.lineTo(0.5 * (pn.sx + pt2.sx), 0.5 * (pn.sy + pt2.sy));
    ctx.stroke();
    ctx.restore();
  }

  function pointAtFraction(frac) {
    if (!sol || !sol.points || !sol.points.length) return null;
    var pts = sol.points;
    var targetS = Math.max(0.0, Math.min(1.0, frac)) * sol.length;
    var lo = 0, hi = pts.length - 1;
    while (lo < hi - 1) {
      var mid = (lo + hi) >> 1;
      if (pts[mid].s < targetS) lo = mid;
      else hi = mid;
    }
    var a = pts[lo], b = pts[hi];
    var ds = b.s - a.s;
    var t = ds > 1e-9 ? (targetS - a.s) / ds : 0.0;
    var tx = a.tx + t * (b.tx - a.tx);
    var ty = a.ty + t * (b.ty - a.ty);
    var tz = a.tz + t * (b.tz - a.tz);
    var tn = Math.hypot(tx, ty, tz) || 1.0;
    return {
      s: targetS,
      x: a.x + t * (b.x - a.x),
      y: a.y + t * (b.y - a.y),
      z: a.z + t * (b.z - a.z),
      tx: tx / tn,
      ty: ty / tn,
      tz: tz / tn,
      kx: a.kx + t * (b.kx - a.kx),
      ky: a.ky + t * (b.ky - a.ky),
      kz: a.kz + t * (b.kz - a.kz),
      kappa: a.kappa + t * (b.kappa - a.kappa),
      pitchDeg: a.pitchDeg + t * (b.pitchDeg - a.pitchDeg),
      torsion: a.torsion + t * (b.torsion - a.torsion)
    };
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

    // Ground shadow and sparse drop lines
    if (pts.length > 1) {
      ctx.save();
      ctx.strokeStyle = C.shadow;
      ctx.lineWidth = 1.15;
      ctx.setLineDash([4, 3]);
      ctx.beginPath();
      for (i = 0; i < pts.length; i++) {
        var pg = proj([pts[i].x, pts[i].y, bounds.zFloor]);
        if (i === 0) ctx.moveTo(pg.sx, pg.sy);
        else ctx.lineTo(pg.sx, pg.sy);
      }
      ctx.stroke();
      ctx.setLineDash([]);

      var stride = Math.max(1, Math.floor(pts.length / 15));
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

    // Optional spherical obstacle
    if (state.showObstacle && sol.obstacle) {
      drawSphereObstacle(ctx, proj, sol.obstacle.center, sol.obstacle.radius, C);
    }

    // Optional 3D cubic Hermite comparison dashed curve
    if (state.showCubic && sol.cubic && sol.cubic.points && sol.cubic.points.length > 1) {
      ctx.save();
      ctx.strokeStyle = C.cubic;
      ctx.lineWidth = 2.0;
      ctx.setLineDash([6, 4]);
      ctx.beginPath();
      var cpts = sol.cubic.points;
      for (i = 0; i < cpts.length; i++) {
        var pc = proj([cpts[i].x, cpts[i].y, cpts[i].z]);
        if (i === 0) ctx.moveTo(pc.sx, pc.sy);
        else ctx.lineTo(pc.sx, pc.sy);
      }
      ctx.stroke();
      ctx.setLineDash([]);
      ctx.restore();
    }

    // Optional 7th-order Bezier control polygon
    if (state.showBezier && sol.segments) {
      ctx.save();
      ctx.strokeStyle = C.bezier;
      ctx.fillStyle = C.cobalt;
      ctx.lineWidth = 1.25;
      ctx.setLineDash([3, 3]);
      for (var si = 0; si < sol.segments.length; si++) {
        var bez = sol.segments[si].seg.bez;
        ctx.beginPath();
        for (var bi = 0; bi < bez.length; bi++) {
          var pb = proj(bez[bi]);
          if (bi === 0) ctx.moveTo(pb.sx, pb.sy);
          else ctx.lineTo(pb.sx, pb.sy);
        }
        ctx.stroke();
        ctx.setLineDash([]);
        for (bi = 1; bi < bez.length - 1; bi++) {
          var pb2 = proj(bez[bi]);
          ctx.beginPath();
          ctx.arc(pb2.sx, pb2.sy, 2.7, 0, TWO_PI);
          ctx.fill();
        }
        ctx.setLineDash([3, 3]);
      }
      ctx.setLineDash([]);
      ctx.restore();
    }

    // Optional 3D curvature comb along principal normal kvec
    if (state.showComb && pts.length > 2) {
      var combScale = bounds.span * 0.14 / Math.max(0.2, sol.kmax);
      var combStride = Math.max(2, Math.floor(pts.length / 44));
      var tips = [];
      ctx.save();
      ctx.strokeStyle = C.comb;
      ctx.lineWidth = 1.1;
      for (i = 0; i < pts.length; i += combStride) {
        var ptc = pts[i];
        var base = proj([ptc.x, ptc.y, ptc.z]);
        var tip3 = [
          ptc.x + ptc.kx * combScale,
          ptc.y + ptc.ky * combScale,
          ptc.z + ptc.kz * combScale
        ];
        var tip = proj(tip3);
        tips.push(tip);
        ctx.beginPath();
        ctx.moveTo(base.sx, base.sy);
        ctx.lineTo(tip.sx, tip.sy);
        ctx.stroke();
      }
      if (tips.length > 1) {
        ctx.lineWidth = 1.3;
        ctx.beginPath();
        for (i = 0; i < tips.length; i++) {
          if (i === 0) ctx.moveTo(tips[i].sx, tips[i].sy);
          else ctx.lineTo(tips[i].sx, tips[i].sy);
        }
        ctx.stroke();
      }
      ctx.restore();
    }

    // 7th-order G3 3D curve colored by spatial curvature kappa(s) / kmax
    if (pts.length > 1) {
      ctx.save();
      ctx.lineWidth = 3.6;
      ctx.lineCap = 'round';
      for (i = 0; i < pts.length - 1; i++) {
        var a = proj([pts[i].x, pts[i].y, pts[i].z]);
        var b = proj([pts[i + 1].x, pts[i + 1].y, pts[i + 1].z]);
        var kMid = 0.5 * (pts[i].kappa + pts[i + 1].kappa);
        ctx.strokeStyle = curvatureColor(kMid / Math.max(1e-6, sol.kmax), C.dark);
        ctx.beginPath();
        ctx.moveTo(a.sx, a.sy);
        ctx.lineTo(b.sx, b.sy);
        ctx.stroke();
      }
      ctx.restore();
    }

    // Auto-inserted G3 shaping waypoints (small open circles)
    if (sol.shapingWaypoints && sol.shapingWaypoints.length) {
      ctx.save();
      for (i = 0; i < sol.shapingWaypoints.length; i++) {
        var sw = proj(sol.shapingWaypoints[i].p);
        ctx.fillStyle = C.panel;
        ctx.strokeStyle = C.accent;
        ctx.lineWidth = 1.8;
        ctx.beginPath();
        ctx.arc(sw.sx, sw.sy, 4.0, 0, TWO_PI);
        ctx.fill();
        ctx.stroke();
      }
      ctx.restore();
    }

    // Prescribed start, intermediate, and goal 3D poses with tangent cones
    var arrowLen = Math.min(2.2, bounds.span * 0.14);
    for (i = 0; i < sol.poses.length; i++) {
      var pose = sol.poses[i];
      var col = i === 0 ? C.cobalt : (i === sol.poses.length - 1 ? C.green : C.teal);
      var lbl = i === 0 ? 'Start' : (i === sol.poses.length - 1 ? 'Goal' : ('W' + i));
      drawTangentCone(ctx, proj, pose.p, pose.t, arrowLen, col, lbl);
    }

    // Animated aircraft at scrubFrac
    var craft = pointAtFraction(scrubFrac);
    if (craft) {
      drawAircraft(ctx, proj, craft, bounds, C);
    }

    // Colorbar legend (top-left)
    var barX = 14, barY = 14, barW = 92, barH = 8;
    ctx.save();
    for (i = 0; i < barW; i++) {
      ctx.fillStyle = curvatureColor(i / (barW - 1), C.dark);
      ctx.fillRect(barX + i, barY, 1.5, barH);
    }
    ctx.strokeStyle = C.border;
    ctx.lineWidth = 0.8;
    ctx.strokeRect(barX, barY, barW, barH);
    ctx.fillStyle = C.inkDim;
    ctx.font = '10.5px sans-serif';
    ctx.fillText('0', barX, barY + barH + 11);
    ctx.textAlign = 'center';
    ctx.fillText('kappa', barX + barW * 0.5, barY + barH + 11);
    ctx.textAlign = 'right';
    ctx.fillText(sol.kmax.toFixed(2), barX + barW, barY + barH + 11);
    ctx.textAlign = 'left';

    if (state.showCubic) {
      ctx.strokeStyle = C.cubic;
      ctx.lineWidth = 1.8;
      ctx.setLineDash([5, 3]);
      ctx.beginPath();
      ctx.moveTo(barX, barY + barH + 23);
      ctx.lineTo(barX + 22, barY + barH + 23);
      ctx.stroke();
      ctx.setLineDash([]);
      ctx.fillStyle = C.inkFaint;
      ctx.fillText('Cubic Hermite', barX + 27, barY + barH + 26);
    }
    ctx.restore();
  }

  // Two-band diagnostic chart:
  // Top band: 3D spatial curvature kappa(s) vs kappa_max
  // Bottom band: Flight-path pitch angle gamma(s) vs [-gamma_max, +gamma_max]
  function renderProfile() {
    var C = themeColors();
    var setup = setupCanvas(profCanvas, 0.56);
    var ctx = setup.ctx, w = setup.w, h = setup.h;
    ctx.fillStyle = C.panel;
    ctx.fillRect(0, 0, w, h);

    if (!sol || !sol.points || sol.points.length < 2) return;

    var padL = 52;
    var padR = 16;
    var padTop = 20;
    var padBot = 24;
    var gap = 26;
    var plotW = Math.max(40, w - padL - padR);
    var bandH = Math.max(36, (h - padTop - padBot - gap) * 0.5);

    var y1Top = padTop;
    var y1Bot = y1Top + bandH;
    var y2Top = y1Bot + gap;
    var y2Bot = y2Top + bandH;

    var pts = sol.points;
    var L = Math.max(1e-6, sol.length);
    var kmax = sol.kmax;
    var kScaleMax = Math.max(kmax * 1.28, sol.maxKappa * 1.15);
    if (state.showCubic && sol.cubic) {
      kScaleMax = Math.max(kScaleMax, Math.min(kmax * 2.1, sol.cubic.maxKappa * 1.08));
    }

    var sx = function (sVal) { return padL + (sVal / L) * plotW; };
    var syK = function (kVal) {
      var clamped = Math.max(0.0, Math.min(kScaleMax, kVal));
      return y1Bot - (clamped / kScaleMax) * bandH;
    };

    // --- Band 1: Spatial Curvature kappa(s) ---
    ctx.save();
    // Shaded feasible region [0, kmax]
    var yKmax = syK(kmax);
    ctx.fillStyle = C.safeBand;
    ctx.fillRect(padL, yKmax, plotW, y1Bot - yKmax);
    ctx.fillStyle = C.warnBand;
    ctx.fillRect(padL, y1Top, plotW, yKmax - y1Top);

    // Frame
    ctx.strokeStyle = C.border;
    ctx.lineWidth = 1;
    ctx.strokeRect(padL, y1Top, plotW, bandH);

    // kmax bound line
    ctx.strokeStyle = C.danger;
    ctx.lineWidth = 1.25;
    ctx.setLineDash([5, 3]);
    ctx.beginPath();
    ctx.moveTo(padL, yKmax);
    ctx.lineTo(padL + plotW, yKmax);
    ctx.stroke();
    ctx.setLineDash([]);

    // Interior G3 join markers
    var j;
    if (sol.joinArcLengths && sol.joinArcLengths.length) {
      ctx.strokeStyle = C.border;
      ctx.lineWidth = 1;
      ctx.setLineDash([2, 3]);
      for (j = 0; j < sol.joinArcLengths.length; j++) {
        var jx = sx(sol.joinArcLengths[j]);
        ctx.beginPath();
        ctx.moveTo(jx, y1Top);
        ctx.lineTo(jx, y1Bot);
        ctx.stroke();
      }
      ctx.setLineDash([]);
    }

    // Cubic Hermite curvature profile (scaled in s / L_cub to same horizontal span for visual contrast)
    if (state.showCubic && sol.cubic && sol.cubic.points.length > 1) {
      var cpts = sol.cubic.points;
      var Lc = Math.max(1e-6, sol.cubic.length);
      ctx.strokeStyle = C.cubic;
      ctx.lineWidth = 1.6;
      ctx.setLineDash([5, 3]);
      ctx.beginPath();
      for (j = 0; j < cpts.length; j++) {
        var cx = padL + (cpts[j].s / Lc) * plotW;
        var cy = syK(cpts[j].kappa);
        if (j === 0) ctx.moveTo(cx, cy);
        else ctx.lineTo(cx, cy);
      }
      ctx.stroke();
      ctx.setLineDash([]);
    }

    // 7th-order G3 curvature profile
    ctx.strokeStyle = C.accent;
    ctx.lineWidth = 2.4;
    ctx.beginPath();
    for (j = 0; j < pts.length; j++) {
      var px = sx(pts[j].s);
      var py = syK(pts[j].kappa);
      if (j === 0) ctx.moveTo(px, py);
      else ctx.lineTo(px, py);
    }
    ctx.stroke();

    // Zero boundary curvature dots at s=0 and s=L
    ctx.fillStyle = C.cobalt;
    ctx.beginPath();
    ctx.arc(sx(0), syK(pts[0].kappa), 3.3, 0, TWO_PI);
    ctx.fill();
    ctx.fillStyle = C.green;
    ctx.beginPath();
    ctx.arc(sx(L), syK(pts[pts.length - 1].kappa), 3.3, 0, TWO_PI);
    ctx.fill();

    // Labels for Band 1
    ctx.fillStyle = C.ink;
    ctx.font = '600 11px sans-serif';
    ctx.fillText('Spatial curvature kappa(s)', padL, y1Top - 5);
    ctx.fillStyle = C.danger;
    ctx.font = '10px sans-serif';
    ctx.textAlign = 'right';
    ctx.fillText('kmax = ' + kmax.toFixed(2), padL + plotW - 4, Math.max(y1Top + 11, yKmax - 3));
    ctx.fillStyle = C.inkFaint;
    ctx.fillText(kScaleMax.toFixed(2), padL - 5, y1Top + 9);
    ctx.fillText(kmax.toFixed(2), padL - 5, yKmax + 3);
    ctx.fillText('0', padL - 5, y1Bot + 3);
    ctx.textAlign = 'left';

    // --- Band 2: Pitch angle gamma(s) ---
    var gmax = sol.gmaxDeg;
    var gRange = Math.max(gmax * 1.32, Math.abs(sol.maxPitchDeg) * 1.15, Math.abs(sol.minPitchDeg) * 1.15, 10.0);
    if (state.showCubic && sol.cubic) {
      var cPeakG = Math.max(Math.abs(sol.cubic.maxPitchDeg), Math.abs(sol.cubic.minPitchDeg));
      gRange = Math.max(gRange, Math.min(gmax * 1.9, cPeakG * 1.08));
    }
    var syG = function (gDeg) {
      var cl = Math.max(-gRange, Math.min(gRange, gDeg));
      return y2Bot - ((cl + gRange) / (2.0 * gRange)) * bandH;
    };

    var yGhi = syG(gmax);
    var yGlo = syG(-gmax);
    var yG0 = syG(0.0);

    ctx.fillStyle = C.safeBand;
    ctx.fillRect(padL, yGhi, plotW, yGlo - yGhi);
    ctx.fillStyle = C.warnBand;
    ctx.fillRect(padL, y2Top, plotW, yGhi - y2Top);
    ctx.fillRect(padL, yGlo, plotW, y2Bot - yGlo);

    ctx.strokeStyle = C.border;
    ctx.lineWidth = 1;
    ctx.strokeRect(padL, y2Top, plotW, bandH);

    // Zero pitch axis
    ctx.strokeStyle = C.grid;
    ctx.beginPath();
    ctx.moveTo(padL, yG0);
    ctx.lineTo(padL + plotW, yG0);
    ctx.stroke();

    // Pitch limits +/- gmax
    ctx.strokeStyle = C.danger;
    ctx.lineWidth = 1.25;
    ctx.setLineDash([5, 3]);
    ctx.beginPath();
    ctx.moveTo(padL, yGhi);
    ctx.lineTo(padL + plotW, yGhi);
    ctx.moveTo(padL, yGlo);
    ctx.lineTo(padL + plotW, yGlo);
    ctx.stroke();
    ctx.setLineDash([]);

    // Interior join markers in Band 2
    if (sol.joinArcLengths && sol.joinArcLengths.length) {
      ctx.strokeStyle = C.border;
      ctx.lineWidth = 1;
      ctx.setLineDash([2, 3]);
      for (j = 0; j < sol.joinArcLengths.length; j++) {
        var jx2 = sx(sol.joinArcLengths[j]);
        ctx.beginPath();
        ctx.moveTo(jx2, y2Top);
        ctx.lineTo(jx2, y2Bot);
        ctx.stroke();
      }
      ctx.setLineDash([]);
    }

    // Cubic Hermite pitch profile
    if (state.showCubic && sol.cubic && sol.cubic.points.length > 1) {
      var cpts2 = sol.cubic.points;
      var Lc2 = Math.max(1e-6, sol.cubic.length);
      ctx.strokeStyle = C.cubic;
      ctx.lineWidth = 1.6;
      ctx.setLineDash([5, 3]);
      ctx.beginPath();
      for (j = 0; j < cpts2.length; j++) {
        var cx2 = padL + (cpts2[j].s / Lc2) * plotW;
        var cy2 = syG(cpts2[j].pitchDeg);
        if (j === 0) ctx.moveTo(cx2, cy2);
        else ctx.lineTo(cx2, cy2);
      }
      ctx.stroke();
      ctx.setLineDash([]);
    }

    // 7th-order G3 pitch profile
    ctx.strokeStyle = C.cobalt;
    ctx.lineWidth = 2.4;
    ctx.beginPath();
    for (j = 0; j < pts.length; j++) {
      var px2 = sx(pts[j].s);
      var py2 = syG(pts[j].pitchDeg);
      if (j === 0) ctx.moveTo(px2, py2);
      else ctx.lineTo(px2, py2);
    }
    ctx.stroke();

    // Scrub cursor across both bands
    var craft = pointAtFraction(scrubFrac);
    if (craft) {
      var curX = sx(craft.s);
      ctx.strokeStyle = C.ink;
      ctx.lineWidth = 1.1;
      ctx.beginPath();
      ctx.moveTo(curX, y1Top);
      ctx.lineTo(curX, y1Bot);
      ctx.moveTo(curX, y2Top);
      ctx.lineTo(curX, y2Bot);
      ctx.stroke();

      ctx.fillStyle = C.accent;
      ctx.beginPath();
      ctx.arc(curX, syK(craft.kappa), 4.0, 0, TWO_PI);
      ctx.fill();

      ctx.fillStyle = C.cobalt;
      ctx.beginPath();
      ctx.arc(curX, syG(craft.pitchDeg), 4.0, 0, TWO_PI);
      ctx.fill();
    }

    // Labels for Band 2
    ctx.fillStyle = C.ink;
    ctx.font = '600 11px sans-serif';
    ctx.fillText('Flight-path pitch angle gamma(s) [deg]', padL, y2Top - 5);
    ctx.fillStyle = C.danger;
    ctx.font = '10px sans-serif';
    ctx.textAlign = 'right';
    ctx.fillText('+/-' + gmax.toFixed(0) + ' deg', padL + plotW - 4, Math.max(y2Top + 11, yGhi - 3));
    ctx.fillStyle = C.inkFaint;
    ctx.fillText('+' + gmax.toFixed(0), padL - 5, yGhi + 3);
    ctx.fillText('0', padL - 5, yG0 + 3);
    ctx.fillText('-' + gmax.toFixed(0), padL - 5, yGlo + 3);

    // X-axis labels
    ctx.textAlign = 'left';
    ctx.fillText('s = 0', padL, y2Bot + 14);
    ctx.textAlign = 'center';
    ctx.fillText('Arc length s (drag chart to scrub aircraft)', padL + plotW * 0.5, y2Bot + 14);
    ctx.textAlign = 'right';
    ctx.fillText('L = ' + L.toFixed(2), padL + plotW, y2Bot + 14);
    ctx.restore();
  }

  function updateReadout() {
    var el = $('readout');
    if (!el || !sol) return;
    var lines = [];
    var segCount = sol.segments.length;
    lines.push('7th-order G3 path: ' + segCount + (segCount === 1 ? ' segment' : ' segments (exact G3 joins)'));
    lines.push('Arc length L = ' + sol.length.toFixed(3) + '  |  Bending E = ' + sol.bendingEnergy.toFixed(3));
    lines.push('Peak curvature: ' + sol.maxKappa.toFixed(4) + ' / ' + sol.kmax.toFixed(4) + '  (k(0)=' + sol.kStart.toFixed(4) + ', k(L)=' + sol.kEnd.toFixed(4) + ')');
    lines.push('Pitch range: [' + sol.minPitchDeg.toFixed(1) + ', ' + sol.maxPitchDeg.toFixed(1) + '] deg  (limit +/-' + sol.gmaxDeg.toFixed(0) + ' deg)');
    if (sol.obstacle) {
      lines.push('Obstacle clearance: ' + sol.minObsClearance.toFixed(3) + (sol.minObsClearance >= 0 ? ' (collision-free)' : ' (contact)'));
    }
    if (state.showCubic && sol.cubic) {
      lines.push('Cubic Hermite: L=' + sol.cubic.length.toFixed(3) + ', max k=' + sol.cubic.maxKappa.toFixed(3) + ', pitch=[' + sol.cubic.minPitchDeg.toFixed(1) + ', ' + sol.cubic.maxPitchDeg.toFixed(1) + '] deg');
    }
    var craft = pointAtFraction(scrubFrac);
    if (craft) {
      lines.push('Aircraft at s=' + craft.s.toFixed(2) + ': k=' + craft.kappa.toFixed(3) + ', gamma=' + craft.pitchDeg.toFixed(1) + ' deg, tau=' + craft.torsion.toFixed(2));
    }
    var clipped = state.waypoints.some(function (w) { return Math.abs(w.pitch) > sol.gmaxDeg - 0.5; });
    if (clipped) lines.push('A start or goal pitch was clipped to +/-' + (sol.gmaxDeg - 0.5).toFixed(1) + ' deg');
    lines.push('Status: ' + (sol.feasible ? 'Feasible' : 'Limits not met') + '  |  Solve: ' + sol.solveMs.toFixed(1) + ' ms');
    el.textContent = lines.join('\n');
  }

  function updateLabels() {
    if ($('rmin-val')) $('rmin-val').textContent = state.Rmin.toFixed(2) + ' (k ' + (1.0 / state.Rmin).toFixed(2) + ')';
    if ($('gmax-val')) $('gmax-val').textContent = '+/-' + state.gmaxDeg.toFixed(0) + ' deg';
    if ($('gz-val')) $('gz-val').textContent = state.gz.toFixed(2);
    if ($('gyaw-val')) $('gyaw-val').textContent = state.gyaw.toFixed(0) + ' deg';
    if ($('gpitch-val')) $('gpitch-val').textContent = state.gpitch.toFixed(0) + ' deg';
    if ($('scrub-val')) $('scrub-val').textContent = Math.round(scrubFrac * 100) + '%';
  }

  function syncControlsFromState() {
    if ($('preset')) $('preset').value = state.preset;
    if ($('rmin')) $('rmin').value = String(state.Rmin);
    if ($('gmax')) $('gmax').value = String(state.gmaxDeg);
    if ($('gz')) $('gz').value = String(state.gz);
    if ($('gyaw')) $('gyaw').value = String(state.gyaw);
    if ($('gpitch')) $('gpitch').value = String(state.gpitch);
    if ($('scrub')) $('scrub').value = String(state.scrubPct);
    if ($('show-cubic')) $('show-cubic').checked = state.showCubic;
    if ($('show-comb')) $('show-comb').checked = state.showComb;
    if ($('show-bezier')) $('show-bezier').checked = state.showBezier;
    if ($('show-obstacle')) $('show-obstacle').checked = state.showObstacle;
    updateLabels();
  }

  function renderAll() {
    render3D();
    renderProfile();
    updateReadout();
  }

  function solveNow(fast) {
    // Apply current goal sliders to the last waypoint
    if (state.waypoints.length >= 2) {
      var last = state.waypoints[state.waypoints.length - 1];
      last.p[2] = state.gz;
      last.yaw = state.gyaw;
      last.pitch = state.gpitch;
    }
    sol = S7.solveTrajectory({
      waypoints: state.waypoints,
      Rmin: state.Rmin,
      gmaxDeg: state.gmaxDeg,
      showObstacle: state.showObstacle,
      obstacle: state.obstacle,
      fast: !!fast
    });
    updateLabels();
    renderAll();
  }

  function loadPreset(key) {
    var pr = S7.PRESETS[key] || S7.PRESETS.climbing_s;
    stopPlay();
    state.preset = key;
    state.Rmin = pr.Rmin;
    state.gmaxDeg = pr.gmaxDeg;
    state.waypoints = cloneWaypoints(pr.waypoints);
    var last = state.waypoints[state.waypoints.length - 1];
    state.gz = last.p[2];
    state.gyaw = last.yaw;
    state.gpitch = last.pitch;
    state.showObstacle = !!pr.showObstacle;
    state.showCubic = pr.showCubic !== false;
    state.showComb = !!pr.showComb;
    state.showBezier = !!pr.showBezier;
    state.obstacle = {
      center: [pr.obstacle.center[0], pr.obstacle.center[1], pr.obstacle.center[2]],
      radius: pr.obstacle.radius
    };
    state.scrubPct = 45;
    scrubFrac = 0.45;
    cam = { az: pr.cam.az, el: pr.cam.el, zoom: pr.cam.zoom };
    syncControlsFromState();
    solveNow(false);
  }

  function resetAll() {
    loadPreset(state.preset);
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
    state.playing = true;
    if ($('play-btn')) $('play-btn').textContent = 'Pause';
    lastTs = performance.now();
    function tick(ts) {
      if (!state.playing) return;
      var dt = Math.min(0.08, (ts - lastTs) * 0.001);
      lastTs = ts;
      scrubFrac += dt * 0.16;
      if (scrubFrac > 1.0) scrubFrac -= 1.0;
      state.scrubPct = Math.round(scrubFrac * 100);
      if ($('scrub')) $('scrub').value = String(state.scrubPct);
      updateLabels();
      renderAll();
      rafId = requestAnimationFrame(tick);
    }
    rafId = requestAnimationFrame(tick);
  }

  // Orbit and zoom controls on 3D canvas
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

  // Interactive scrub on diagnostic chart
  var profDrag = false;
  function handleProfPointer(e) {
    var rect = profCanvas.getBoundingClientRect();
    var padL = 52, padR = 16;
    var frac = Math.max(0.0, Math.min(1.0, (e.clientX - rect.left - padL) / Math.max(20, rect.width - padL - padR)));
    stopPlay();
    scrubFrac = frac;
    state.scrubPct = Math.round(scrubFrac * 100);
    if ($('scrub')) $('scrub').value = String(state.scrubPct);
    updateLabels();
    renderAll();
  }
  profCanvas.addEventListener('pointerdown', function (e) {
    profDrag = true;
    if (profCanvas.setPointerCapture) profCanvas.setPointerCapture(e.pointerId);
    handleProfPointer(e);
  });
  profCanvas.addEventListener('pointermove', function (e) {
    if (!profDrag) return;
    handleProfPointer(e);
  });
  profCanvas.addEventListener('pointerup', function () { profDrag = false; });
  profCanvas.addEventListener('pointercancel', function () { profDrag = false; });

  // Bind buttons and inputs
  if ($('view-3d')) $('view-3d').addEventListener('click', function () {
    var pr = S7.PRESETS[state.preset];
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

  function bindSlider(id, prop) {
    var el = $(id);
    if (!el) return;
    el.addEventListener('input', function () {
      state[prop] = parseFloat(this.value);
      solveNow(true);
    });
    el.addEventListener('change', function () {
      state[prop] = parseFloat(this.value);
      solveNow(false);
    });
  }
  bindSlider('rmin', 'Rmin');
  bindSlider('gmax', 'gmaxDeg');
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
  if ($('show-cubic')) $('show-cubic').addEventListener('change', function () {
    state.showCubic = this.checked;
    renderAll();
  });
  if ($('show-comb')) $('show-comb').addEventListener('change', function () {
    state.showComb = this.checked;
    render3D();
  });
  if ($('show-bezier')) $('show-bezier').addEventListener('change', function () {
    state.showBezier = this.checked;
    render3D();
  });
  if ($('show-obstacle')) $('show-obstacle').addEventListener('change', function () {
    state.showObstacle = this.checked;
    if (state.showObstacle && state.preset !== 'obstacle_bypass' && state.waypoints.length >= 2) {
      var p0 = state.waypoints[0].p;
      var p1 = state.waypoints[state.waypoints.length - 1].p;
      state.obstacle = {
        center: [0.5 * (p0[0] + p1[0]), 0.5 * (p0[1] + p1[1]), 0.5 * (p0[2] + p1[2])],
        radius: 1.35
      };
    }
    solveNow(false);
  });

  // Rich CSV export (# frame: header + s,x,y,z,tx,ty,tz,kappa,pitch_deg,torsion)
  function buildRichCsv() {
    if (!sol || !sol.points || !sol.points.length) return null;
    var lines = [];
    lines.push('# source: dubinspaths.com/seventh-order-3d.html');
    lines.push('# title: 3D paths with continuous bounded curvature and pitch via 7th-order curves');
    lines.push('# frame: 3D world coordinates (x, y, z) along a G3-continuous 7th-order parametric polynomial trajectory; arc length s, unit tangent (tx, ty, tz), spatial curvature kappa, flight-path pitch angle pitch_deg, and torsion');
    lines.push('# reference: A. Alves Neto, D. G. Macharet, and M. F. M. Campos, "3D path planning with continuous bounded curvature and pitch angle profiles using 7th order curves," IEEE/RSJ IROS, pp. 4923-4928, 2015.');
    lines.push('# parameters: preset=' + state.preset + ', Rmin=' + sol.Rmin.toFixed(3) + ', kmax=' + sol.kmax.toFixed(4) + ', gmax_deg=' + sol.gmaxDeg.toFixed(1) + ', segments=' + sol.segments.length + ', length=' + sol.length.toFixed(6));
    lines.push('s,x,y,z,tx,ty,tz,kappa,pitch_deg,torsion');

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
        pt.pitchDeg.toFixed(4),
        pt.torsion.toFixed(6)
      ].join(','));
    }
    return {
      csv: lines.join('\n') + '\n',
      filename: 'seventh-order-3d-path.csv',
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
      frame: '3D world coordinates (x, y, z) of G3-continuous 7th-order trajectory',
      points: sol.points.map(function (pt) {
        return { x: pt.x, y: pt.y, z: pt.z };
      }),
      params: {
        preset: state.preset,
        Rmin: sol.Rmin.toFixed(2),
        gmaxDeg: sol.gmaxDeg.toFixed(0)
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

  window.SeventhOrder3DApp = {
    getState: function () { return state; },
    getSolution: function () { return sol; },
    loadPreset: loadPreset,
    solveNow: solveNow,
    buildRichCsv: buildRichCsv
  };

  loadPreset('climbing_s');
})();
