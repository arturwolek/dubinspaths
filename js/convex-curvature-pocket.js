// Clean-room implementation of Abrahamsen and Thorup (SoCG 2016):
// "Finding the Maximum Subset with Bounded Convex Curvature",
// together with exact inward offset (disk-center locus) I(P, R)
// and contour-parallel clearing passes for polygonal pockets.
// Pure ASCII.

(function (global) {
  'use strict';

  var TAU = 2 * Math.PI;
  var EPS = 1e-9;
  var ANG_EPS = 1e-6;
  var MERGE_EPS = 1e-6;

  // ---------- Basic 2D geometry ----------

  function clamp(v, lo, hi) {
    return v < lo ? lo : (v > hi ? hi : v);
  }

  function normAngle(a) {
    var r = a % TAU;
    if (r < 0) r += TAU;
    if (r > TAU - 1e-9 || r < 1e-9) return 0;
    return r;
  }

  function ccwDelta(a0, a1) {
    var d = (a1 - a0) % TAU;
    if (d < 0) d += TAU;
    return d;
  }

  function hypot2(dx, dy) {
    return Math.sqrt(dx * dx + dy * dy);
  }

  function dist2(ax, ay, bx, by) {
    return hypot2(bx - ax, by - ay);
  }

  function clonePoly(pts) {
    var out = [];
    for (var i = 0; i < pts.length; i++) {
      out.push({ x: pts[i].x, y: pts[i].y });
    }
    return out;
  }

  function signedAreaPoly(pts) {
    var n = pts.length;
    if (n < 3) return 0;
    var a = 0;
    for (var i = 0; i < n; i++) {
      var p = pts[i];
      var q = pts[(i + 1) % n];
      a += p.x * q.y - q.x * p.y;
    }
    return 0.5 * a;
  }

  function perimeterPoly(pts) {
    var n = pts.length;
    var p = 0;
    for (var i = 0; i < n; i++) {
      var a = pts[i];
      var b = pts[(i + 1) % n];
      p += dist2(a.x, a.y, b.x, b.y);
    }
    return p;
  }

  function ensureCCW(pts) {
    var out = clonePoly(pts);
    if (signedAreaPoly(out) < 0) out.reverse();
    return out;
  }

  function segsProperlyIntersect(a, b, c, d) {
    var abx = b.x - a.x, aby = b.y - a.y;
    var cdx = d.x - c.x, cdy = d.y - c.y;
    var c1 = abx * (c.y - a.y) - aby * (c.x - a.x);
    var c2 = abx * (d.y - a.y) - aby * (d.x - a.x);
    var c3 = cdx * (a.y - c.y) - cdy * (a.x - c.x);
    var c4 = cdx * (b.y - c.y) - cdy * (b.x - c.x);
    if (((c1 > 1e-9 && c2 < -1e-9) || (c1 < -1e-9 && c2 > 1e-9)) &&
        ((c3 > 1e-9 && c4 < -1e-9) || (c3 < -1e-9 && c4 > 1e-9))) {
      return true;
    }
    // Check collinear overlap or endpoint touching
    function onSeg(p, q, r) {
      return Math.abs((q.x - p.x) * (r.y - p.y) - (q.y - p.y) * (r.x - p.x)) < 1e-7 &&
        r.x >= Math.min(p.x, q.x) - 1e-7 && r.x <= Math.max(p.x, q.x) + 1e-7 &&
        r.y >= Math.min(p.y, q.y) - 1e-7 && r.y <= Math.max(p.y, q.y) + 1e-7;
    }
    if (onSeg(a, b, c) || onSeg(a, b, d) || onSeg(c, d, a) || onSeg(c, d, b)) return true;
    return false;
  }

  function isSimplePolygon(pts) {
    var n = pts.length;
    if (n < 3) return false;
    if (Math.abs(signedAreaPoly(pts)) < 1e-4) return false;
    for (var i = 0; i < n; i++) {
      var a = pts[i];
      var b = pts[(i + 1) % n];
      if (dist2(a.x, a.y, b.x, b.y) < 0.05) return false;
    }
    for (var i2 = 0; i2 < n; i2++) {
      var p1 = pts[i2];
      var p2 = pts[(i2 + 1) % n];
      for (var j = i2 + 2; j < n; j++) {
        if (i2 === 0 && j === n - 1) continue;
        var q1 = pts[j];
        var q2 = pts[(j + 1) % n];
        if (segsProperlyIntersect(p1, p2, q1, q2)) return false;
      }
    }
    return true;
  }

  function pointInPolygon(px, py, pts) {
    var inside = false;
    var n = pts.length;
    for (var i = 0, j = n - 1; i < n; j = i++) {
      var xi = pts[i].x, yi = pts[i].y;
      var xj = pts[j].x, yj = pts[j].y;
      var intersect = ((yi > py) !== (yj > py)) &&
        (px < (xj - xi) * (py - yi) / (yj - yi) + xi);
      if (intersect) inside = !inside;
    }
    return inside;
  }

  function distPointToSeg(px, py, ax, ay, bx, by) {
    var dx = bx - ax, dy = by - ay;
    var l2 = dx * dx + dy * dy;
    if (l2 < 1e-18) return { d: dist2(px, py, ax, ay), x: ax, y: ay, t: 0 };
    var t = clamp(((px - ax) * dx + (py - ay) * dy) / l2, 0, 1);
    var cx = ax + t * dx, cy = ay + t * dy;
    return { d: dist2(px, py, cx, cy), x: cx, y: cy, t: t };
  }

  function distToPolygonBoundary(px, py, pts) {
    var best = Infinity;
    var bx = 0, by = 0;
    var n = pts.length;
    for (var i = 0; i < n; i++) {
      var a = pts[i];
      var b = pts[(i + 1) % n];
      var r = distPointToSeg(px, py, a.x, a.y, b.x, b.y);
      if (r.d < best) {
        best = r.d;
        bx = r.x;
        by = r.y;
      }
    }
    return { d: best, x: bx, y: by };
  }

  // ---------- Curvilinear Arc Primitives ----------

  var nextArcId = 1;

  function makeSeg(sx, sy, tx, ty) {
    var dx = tx - sx, dy = ty - sy;
    var len = hypot2(dx, dy);
    if (len < 1e-12) return null;
    var ux = dx / len, uy = dy / len;
    return {
      id: nextArcId++,
      type: 'seg',
      sx: sx, sy: sy,
      tx: tx, ty: ty,
      len: len,
      ux: ux, uy: uy,
      nx: -uy, ny: ux,
      isCut: false
    };
  }

  // Convex (CCW) circular arc of radius r
  function makeCcwArc(cx, cy, r, a0, da, isCut) {
    if (da <= 1e-10) return null;
    if (da > TAU) da = TAU;
    var a1 = a0 + da;
    return {
      id: nextArcId++,
      type: 'arc',
      cx: cx, cy: cy,
      r: r,
      a0: a0,
      da: da,
      sx: cx + r * Math.cos(a0),
      sy: cy + r * Math.sin(a0),
      tx: cx + r * Math.cos(a1),
      ty: cy + r * Math.sin(a1),
      len: r * da,
      isCut: !!isCut
    };
  }

  // Concave (CW) circular arc of radius r (used in inner offset I(P, R))
  function makeCwArc(cx, cy, r, a0, da) {
    if (da <= 1e-10) return null;
    if (da > TAU) da = TAU;
    var a1 = a0 - da;
    return {
      id: nextArcId++,
      type: 'cw-arc',
      cx: cx, cy: cy,
      r: r,
      a0: a0,
      da: da,
      sx: cx + r * Math.cos(a0),
      sy: cy + r * Math.sin(a0),
      tx: cx + r * Math.cos(a1),
      ty: cy + r * Math.sin(a1),
      len: r * da,
      isCut: false
    };
  }

  function arcStartTangent(A) {
    if (A.type === 'seg') return { x: A.ux, y: A.uy };
    if (A.type === 'arc') return { x: -Math.sin(A.a0), y: Math.cos(A.a0) };
    // cw-arc
    return { x: Math.sin(A.a0), y: -Math.cos(A.a0) };
  }

  function arcEndTangent(A) {
    if (A.type === 'seg') return { x: A.ux, y: A.uy };
    if (A.type === 'arc') {
      var a1 = A.a0 + A.da;
      return { x: -Math.sin(a1), y: Math.cos(a1) };
    }
    var a1c = A.a0 - A.da;
    return { x: Math.sin(a1c), y: -Math.cos(a1c) };
  }

  function arcPointAt(A, t) {
    if (A.type === 'seg') {
      return { x: A.sx + t * (A.tx - A.sx), y: A.sy + t * (A.ty - A.sy) };
    }
    if (A.type === 'arc') {
      var a = A.a0 + t * A.da;
      return { x: A.cx + A.r * Math.cos(a), y: A.cy + A.r * Math.sin(a) };
    }
    var ac = A.a0 - t * A.da;
    return { x: A.cx + A.r * Math.cos(ac), y: A.cy + A.r * Math.sin(ac) };
  }

  function arcTangentAt(A, t) {
    if (A.type === 'seg') return { x: A.ux, y: A.uy };
    if (A.type === 'arc') {
      var a = A.a0 + t * A.da;
      return { x: -Math.sin(a), y: Math.cos(a) };
    }
    var ac = A.a0 - t * A.da;
    return { x: Math.sin(ac), y: -Math.cos(ac) };
  }

  function arcSub(A, t0, t1) {
    if (t1 - t0 <= 1e-10) return null;
    if (A.type === 'seg') {
      var p0 = arcPointAt(A, t0);
      var p1 = arcPointAt(A, t1);
      return makeSeg(p0.x, p0.y, p1.x, p1.y);
    }
    if (A.type === 'arc') {
      return makeCcwArc(A.cx, A.cy, A.r, A.a0 + t0 * A.da, (t1 - t0) * A.da, A.isCut);
    }
    return makeCwArc(A.cx, A.cy, A.r, A.a0 - t0 * A.da, (t1 - t0) * A.da);
  }

  function arcParamOfPoint(A, px, py) {
    if (A.type === 'seg') {
      return clamp(((px - A.sx) * A.ux + (py - A.sy) * A.uy) / A.len, 0, 1);
    }
    var ang = Math.atan2(py - A.cy, px - A.cx);
    if (A.type === 'arc') {
      var d = ccwDelta(A.a0, ang);
      if (d > A.da) {
        if (d > TAU - 1e-5) return 0;
        if (d - A.da < 1e-5) return 1;
        return d < A.da + 0.5 * (TAU - A.da) ? 1 : 0;
      }
      return clamp(d / A.da, 0, 1);
    }
    // cw-arc
    var dc = ccwDelta(ang, A.a0);
    if (dc > A.da) {
      if (dc > TAU - 1e-5) return 0;
      if (dc - A.da < 1e-5) return 1;
      return dc < A.da + 0.5 * (TAU - A.da) ? 1 : 0;
    }
    return clamp(dc / A.da, 0, 1);
  }

  function distPointToArc(px, py, A) {
    if (A.type === 'seg') {
      return distPointToSeg(px, py, A.sx, A.sy, A.tx, A.ty).d;
    }
    var dx = px - A.cx, dy = py - A.cy;
    var distC = hypot2(dx, dy);
    if (distC > 1e-12) {
      var ang = Math.atan2(dy, dx);
      if (A.type === 'arc') {
        var d = ccwDelta(A.a0, ang);
        if (d <= A.da + 1e-9 || d >= TAU - 1e-9) {
          return Math.abs(distC - A.r);
        }
      } else {
        var dc = ccwDelta(ang, A.a0);
        if (dc <= A.da + 1e-9 || dc >= TAU - 1e-9) {
          return Math.abs(distC - A.r);
        }
      }
    }
    return Math.min(dist2(px, py, A.sx, A.sy), dist2(px, py, A.tx, A.ty));
  }

  function curviArea(arcs) {
    var area = 0;
    for (var i = 0; i < arcs.length; i++) {
      var A = arcs[i];
      if (A.type === 'seg') {
        area += 0.5 * (A.sx * A.ty - A.sy * A.tx);
      } else if (A.type === 'arc') {
        var a0 = A.a0;
        var a1 = A.a0 + A.da;
        area += 0.5 * (A.r * A.r * A.da +
          A.r * A.cx * (Math.sin(a1) - Math.sin(a0)) -
          A.r * A.cy * (Math.cos(a1) - Math.cos(a0)));
      } else {
        var b0 = A.a0;
        var b1 = A.a0 - A.da;
        area += 0.5 * (-A.r * A.r * A.da +
          A.r * A.cx * (Math.sin(b1) - Math.sin(b0)) -
          A.r * A.cy * (Math.cos(b1) - Math.cos(b0)));
      }
    }
    return area;
  }

  function curviPerimeter(arcs) {
    var p = 0;
    for (var i = 0; i < arcs.length; i++) p += arcs[i].len;
    return p;
  }

  function turnAngle(A0, A1) {
    var t0 = arcEndTangent(A0);
    var t1 = arcStartTangent(A1);
    var cr = t0.x * t1.y - t0.y * t1.x;
    var dt = t0.x * t1.x + t0.y * t1.y;
    return Math.atan2(cr, dt);
  }

  // Exact point-in-curvilinear-polygon test via horizontal ray winding
  function pointInCurviPoly(px, py, arcs) {
    // Avoid hitting exact vertex y or arc top/bottom extrema
    var y = py;
    var hit = true;
    var tries = 0;
    while (hit && tries < 8) {
      hit = false;
      for (var k = 0; k < arcs.length; k++) {
        var ak = arcs[k];
        if (Math.abs(ak.sy - y) < 1e-10 || Math.abs(ak.ty - y) < 1e-10) {
          hit = true;
          break;
        }
        if (ak.type !== 'seg') {
          if (Math.abs(ak.cy + ak.r - y) < 1e-10 || Math.abs(ak.cy - ak.r - y) < 1e-10) {
            hit = true;
            break;
          }
        }
      }
      if (hit) {
        y += 3.713e-9 * (tries + 1);
        tries++;
      }
    }

    var winding = 0;
    for (var i = 0; i < arcs.length; i++) {
      var A = arcs[i];
      if (A.type === 'seg') {
        if ((A.sy < y && A.ty > y) || (A.sy > y && A.ty < y)) {
          var xInt = A.sx + (y - A.sy) * (A.tx - A.sx) / (A.ty - A.sy);
          if (xInt > px) {
            winding += (A.ty > A.sy) ? 1 : -1;
          }
        }
      } else {
        var dy = y - A.cy;
        if (Math.abs(dy) >= A.r) continue;
        var dx = Math.sqrt(A.r * A.r - dy * dy);
        // Right crossing (+dx): CCW goes upward (+1), CW goes downward (-1)
        var angR = Math.atan2(dy, dx);
        var angL = Math.atan2(dy, -dx);
        if (A.type === 'arc') {
          if (ccwDelta(A.a0, angR) < A.da && A.cx + dx > px) winding += 1;
          if (ccwDelta(A.a0, angL) < A.da && A.cx - dx > px) winding -= 1;
        } else {
          if (ccwDelta(angR, A.a0) < A.da && A.cx + dx > px) winding -= 1;
          if (ccwDelta(angL, A.a0) < A.da && A.cx - dx > px) winding += 1;
        }
      }
    }
    return winding !== 0;
  }

  function distToCurviBoundary(px, py, arcs) {
    var best = Infinity;
    for (var i = 0; i < arcs.length; i++) {
      var d = distPointToArc(px, py, arcs[i]);
      if (d < best) best = d;
    }
    return best;
  }

  // ---------- Exact Intersections (Seg/Arc vs Seg/Arc) ----------

  function intersectSegSeg(A, B) {
    var rx = A.tx - A.sx, ry = A.ty - A.sy;
    var sx = B.tx - B.sx, sy = B.ty - B.sy;
    var denom = rx * sy - ry * sx;
    if (Math.abs(denom) < 1e-12) return [];
    var qpx = B.sx - A.sx, qpy = B.sy - A.sy;
    var t = (qpx * sy - qpy * sx) / denom;
    var u = (qpx * ry - qpy * rx) / denom;
    if (t >= -1e-7 && t <= 1 + 1e-7 && u >= -1e-7 && u <= 1 + 1e-7) {
      t = clamp(t, 0, 1);
      u = clamp(u, 0, 1);
      return [{ x: A.sx + t * rx, y: A.sy + t * ry, tA: t, tB: u }];
    }
    return [];
  }

  function angleOnArc(ang, arc) {
    if (arc.type === 'arc') {
      var d = ccwDelta(arc.a0, ang);
      if (d <= arc.da + 1e-7) return clamp(d / arc.da, 0, 1);
      if (d >= TAU - 1e-7) return 0;
      return -1;
    }
    // cw-arc
    var dc = ccwDelta(ang, arc.a0);
    if (dc <= arc.da + 1e-7) return clamp(dc / arc.da, 0, 1);
    if (dc >= TAU - 1e-7) return 0;
    return -1;
  }

  function intersectSegArc(seg, arc) {
    var fx = seg.sx - arc.cx, fy = seg.sy - arc.cy;
    var dx = seg.tx - seg.sx, dy = seg.ty - seg.sy;
    var a = dx * dx + dy * dy;
    var b = 2 * (fx * dx + fy * dy);
    var c = fx * fx + fy * fy - arc.r * arc.r;
    var disc = b * b - 4 * a * c;
    if (disc < -1e-7 * a) return [];
    var out = [];
    if (disc <= 0) {
      var t0 = -b / (2 * a);
      if (t0 >= -1e-7 && t0 <= 1 + 1e-7) {
        t0 = clamp(t0, 0, 1);
        var px0 = seg.sx + t0 * dx, py0 = seg.sy + t0 * dy;
        var u0 = angleOnArc(Math.atan2(py0 - arc.cy, px0 - arc.cx), arc);
        if (u0 >= 0) out.push({ x: px0, y: py0, tA: t0, tB: u0 });
      }
      return out;
    }
    var sq = Math.sqrt(disc);
    var ts = [(-b - sq) / (2 * a), (-b + sq) / (2 * a)];
    for (var i = 0; i < 2; i++) {
      var t = ts[i];
      if (t >= -1e-7 && t <= 1 + 1e-7) {
        t = clamp(t, 0, 1);
        var px = seg.sx + t * dx, py = seg.sy + t * dy;
        var u = angleOnArc(Math.atan2(py - arc.cy, px - arc.cx), arc);
        if (u >= 0) out.push({ x: px, y: py, tA: t, tB: u });
      }
    }
    return out;
  }

  function intersectArcArc(A, B) {
    var dx = B.cx - A.cx, dy = B.cy - A.cy;
    var d = hypot2(dx, dy);
    if (d < 1e-8) {
      // Concentric: if same radius, return overlapping endpoints
      if (Math.abs(A.r - B.r) > 1e-6) return [];
      var pts = [];
      var cands = [
        { x: A.sx, y: A.sy }, { x: A.tx, y: A.ty },
        { x: B.sx, y: B.sy }, { x: B.tx, y: B.ty }
      ];
      for (var k = 0; k < cands.length; k++) {
        var ang = Math.atan2(cands[k].y - A.cy, cands[k].x - A.cx);
        var tA = angleOnArc(ang, A);
        var tB = angleOnArc(ang, B);
        if (tA >= 0 && tB >= 0) {
          pts.push({ x: cands[k].x, y: cands[k].y, tA: tA, tB: tB });
        }
      }
      return pts;
    }
    if (d > A.r + B.r + 1e-7 || d < Math.abs(A.r - B.r) - 1e-7) return [];
    var a = (A.r * A.r - B.r * B.r + d * d) / (2 * d);
    var h2 = A.r * A.r - a * a;
    if (h2 < -1e-7) return [];
    var h = h2 > 0 ? Math.sqrt(h2) : 0;
    var mx = A.cx + a * dx / d;
    var my = A.cy + a * dy / d;
    var rx = -dy * (h / d);
    var ry = dx * (h / d);
    var raw = h < 1e-9 ? [{ x: mx, y: my }] : [
      { x: mx + rx, y: my + ry },
      { x: mx - rx, y: my - ry }
    ];
    var out = [];
    for (var i = 0; i < raw.length; i++) {
      var p = raw[i];
      var uA = angleOnArc(Math.atan2(p.y - A.cy, p.x - A.cx), A);
      var uB = angleOnArc(Math.atan2(p.y - B.cy, p.x - B.cx), B);
      if (uA >= 0 && uB >= 0) {
        out.push({ x: p.x, y: p.y, tA: uA, tB: uB });
      }
    }
    return out;
  }

  function intersectElems(A, B) {
    if (A.type === 'seg' && B.type === 'seg') return intersectSegSeg(A, B);
    if (A.type === 'seg' && B.type !== 'seg') return intersectSegArc(A, B);
    if (A.type !== 'seg' && B.type === 'seg') {
      var res = intersectSegArc(B, A);
      return res.map(function (p) { return { x: p.x, y: p.y, tA: p.tB, tB: p.tA }; });
    }
    return intersectArcArc(A, B);
  }

  // ---------- Abrahamsen & Thorup (2016) Bisector Curve xi(A0, A1, x0) ----------
  // Finds the first point x3 on xi where the clearance circle Cx3 has radius R,
  // together with projections pi0 on A0 and pi1 on A1.
  // Returns { cx, cy, pi0, pi1 } or null if s(A0) == t(A1) and radius R is never reached.

  function findX3Interval3(A0, A1, R) {
    var sx = A0.sx, sy = A0.sy;
    var tx = A1.tx, ty = A1.ty;
    var dx = tx - sx, dy = ty - sy;
    var chord = hypot2(dx, dy);
    if (chord < 1e-8) return null; // s(A0) == t(A1): remove entire component
    var h = 0.5 * chord;
    if (h > R + 1e-7) return null;
    var lift = Math.sqrt(Math.max(0, R * R - h * h));
    var mx = 0.5 * (sx + tx), my = 0.5 * (sy + ty);
    // Direction is +pi/2 rotation of (t(A1) - s(A0))
    var dirX = -dy / chord, dirY = dx / chord;
    return {
      cx: mx + lift * dirX,
      cy: my + lift * dirY,
      pi0: { x: sx, y: sy },
      pi1: { x: tx, y: ty }
    };
  }

  // Interval (2a): Cx passes through p = s(A0) and osculates A1, starting at x1
  function findX3Interval2a(A0, A1, x1, R) {
    var px = A0.sx, py = A0.sy;
    if (A1.type === 'seg') {
      var pu = (px - A1.sx) * A1.ux + (py - A1.sy) * A1.uy;
      var pn = (px - A1.sx) * A1.nx + (py - A1.sy) * A1.ny;
      var tau1 = (x1.x - A1.sx) * A1.ux + (x1.y - A1.sy) * A1.uy;
      if (pn <= 1e-11) {
        // Degenerate: p is on or right of line A1; circle of radius R at tau = pu
        if (pu >= tau1 - 1e-8 && pu <= A1.len + 1e-8) {
          var tc = clamp(pu, 0, A1.len);
          return {
            cx: A1.sx + tc * A1.ux + R * A1.nx,
            cy: A1.sy + tc * A1.uy + R * A1.ny,
            pi0: { x: px, y: py },
            pi1: { x: A1.sx + tc * A1.ux, y: A1.sy + tc * A1.uy }
          };
        }
        return findX3Interval3(A0, A1, R);
      }
      var rad2 = pn * (2 * R - pn);
      if (rad2 < -1e-7) {
        // Should not happen if r(x1) <= R; clamp defensively
        rad2 = 0;
      }
      var delta = Math.sqrt(Math.max(0, rad2));
      var tauStar = pu + delta;
      if (tauStar <= A1.len + 1e-8) {
        var ts = clamp(tauStar, 0, A1.len);
        return {
          cx: A1.sx + ts * A1.ux + R * A1.nx,
          cy: A1.sy + ts * A1.uy + R * A1.ny,
          pi0: { x: px, y: py },
          pi1: { x: A1.sx + ts * A1.ux, y: A1.sy + ts * A1.uy }
        };
      }
      return findX3Interval3(A0, A1, R);
    } else {
      // A1 is convex arc of radius R centered at (A1.cx, A1.cy)
      var w = dist2(px, py, A1.cx, A1.cy);
      if (w >= R - 1e-8) {
        return {
          cx: A1.cx, cy: A1.cy,
          pi0: { x: px, y: py },
          pi1: { x: A1.tx, y: A1.ty }
        };
      }
      // Radius stays strictly < R along all of A1, proceed to Interval (3)
      return findX3Interval3(A0, A1, R);
    }
  }

  // Interval (2b): Cx osculates A0 and passes through q = t(A1), starting at x1
  function findX3Interval2b(A0, A1, x1, R) {
    var qx = A1.tx, qy = A1.ty;
    if (A0.type === 'seg') {
      var qu = (qx - A0.sx) * A0.ux + (qy - A0.sy) * A0.uy;
      var qn = (qx - A0.sx) * A0.nx + (qy - A0.sy) * A0.ny;
      var tau0 = (x1.x - A0.sx) * A0.ux + (x1.y - A0.sy) * A0.uy;
      if (qn <= 1e-11) {
        if (qu <= tau0 + 1e-8 && qu >= -1e-8) {
          var tc = clamp(qu, 0, A0.len);
          return {
            cx: A0.sx + tc * A0.ux + R * A0.nx,
            cy: A0.sy + tc * A0.uy + R * A0.ny,
            pi0: { x: A0.sx + tc * A0.ux, y: A0.sy + tc * A0.uy },
            pi1: { x: qx, y: qy }
          };
        }
        return findX3Interval3(A0, A1, R);
      }
      var rad2 = qn * (2 * R - qn);
      if (rad2 < -1e-7) rad2 = 0;
      var delta = Math.sqrt(Math.max(0, rad2));
      var tauStar = qu - delta;
      if (tauStar >= -1e-8) {
        var ts = clamp(tauStar, 0, A0.len);
        return {
          cx: A0.sx + ts * A0.ux + R * A0.nx,
          cy: A0.sy + ts * A0.uy + R * A0.ny,
          pi0: { x: A0.sx + ts * A0.ux, y: A0.sy + ts * A0.uy },
          pi1: { x: qx, y: qy }
        };
      }
      return findX3Interval3(A0, A1, R);
    } else {
      var w = dist2(qx, qy, A0.cx, A0.cy);
      if (w >= R - 1e-8) {
        return {
          cx: A0.cx, cy: A0.cy,
          pi0: { x: A0.sx, y: A0.sy },
          pi1: { x: qx, y: qy }
        };
      }
      return findX3Interval3(A0, A1, R);
    }
  }

  // Interval (1): Cx osculates both A0 and A1, starting from x0 (radius r0 <= R)
  function findX3Interval1(A0, A1, x0, r0, R) {
    if (r0 >= R - 1e-8) {
      var pi0Immediate = (A0.type === 'seg')
        ? (function () {
          var t = clamp((x0.x - A0.sx) * A0.ux + (x0.y - A0.sy) * A0.uy, 0, A0.len);
          return { x: A0.sx + t * A0.ux, y: A0.sy + t * A0.uy };
        })()
        : { x: A0.sx, y: A0.sy };
      var pi1Immediate = (A1.type === 'seg')
        ? (function () {
          var t = clamp((x0.x - A1.sx) * A1.ux + (x0.y - A1.sy) * A1.uy, 0, A1.len);
          return { x: A1.sx + t * A1.ux, y: A1.sy + t * A1.uy };
        })()
        : { x: A1.tx, y: A1.ty };
      return { cx: x0.x, cy: x0.y, pi0: pi0Immediate, pi1: pi1Immediate };
    }

    // 1.SS: segment and segment
    if (A0.type === 'seg' && A1.type === 'seg') {
      var tau0 = (x0.x - A0.sx) * A0.ux + (x0.y - A0.sy) * A0.uy;
      var tau1 = (x0.x - A1.sx) * A1.ux + (x0.y - A1.sy) * A1.uy;
      var dx = A1.ux - A0.ux;
      var dy = A1.uy - A0.uy;
      var dLen = hypot2(dx, dy);
      if (dLen < 1e-10) {
        // Collinear same-direction segments: shouldn't occur for convex cut
        return findX3Interval3(A0, A1, R);
      }
      dx /= dLen;
      dy /= dLen;
      var du0 = dx * A0.ux + dy * A0.uy; // < 0
      var du1 = dx * A1.ux + dy * A1.uy; // > 0
      var dr = dx * A0.nx + dy * A0.ny;  // > 0 if convex turn, 0 if antiparallel, < 0 if reflex

      var lamS0 = du0 < -1e-12 ? (-tau0 / du0) : Infinity;
      var lamT1 = du1 > 1e-12 ? ((A1.len - tau1) / du1) : Infinity;
      if (lamS0 < 0) lamS0 = 0;
      if (lamT1 < 0) lamT1 = 0;
      var lamEnd = Math.min(lamS0, lamT1);

      if (dr > 1e-11) {
        var lamR = (R - r0) / dr;
        if (lamR >= -1e-9 && lamR <= lamEnd + 1e-9) {
          var lr = clamp(lamR, 0, lamEnd);
          var cx = x0.x + lr * dx;
          var cy = x0.y + lr * dy;
          var p0t = clamp(tau0 + lr * du0, 0, A0.len);
          var p1t = clamp(tau1 + lr * du1, 0, A1.len);
          return {
            cx: cx, cy: cy,
            pi0: { x: A0.sx + p0t * A0.ux, y: A0.sy + p0t * A0.uy },
            pi1: { x: A1.sx + p1t * A1.ux, y: A1.sy + p1t * A1.uy }
          };
        }
      }

      var x1 = { x: x0.x + lamEnd * dx, y: x0.y + lamEnd * dy };
      if (Math.abs(lamS0 - lamT1) < 1e-9) {
        return findX3Interval3(A0, A1, R);
      }
      if (lamS0 < lamT1) {
        return findX3Interval2a(A0, A1, x1, R);
      }
      return findX3Interval2b(A0, A1, x1, R);
    }

    // 1.AS: convex arc A0 (radius R) and segment A1
    if (A0.type === 'arc' && A1.type === 'seg') {
      var distN = (A0.cx - A1.sx) * A1.nx + (A0.cy - A1.sy) * A1.ny;
      if (distN >= R - 1e-8) {
        // Circle of A0 is tangent to line of A1 at x = O0
        var tauO = (A0.cx - A1.sx) * A1.ux + (A0.cy - A1.sy) * A1.uy;
        if (tauO >= -1e-8 && tauO <= A1.len + 1e-8) {
          var tc = clamp(tauO, 0, A1.len);
          return {
            cx: A0.cx, cy: A0.cy,
            pi0: { x: A0.sx, y: A0.sy },
            pi1: { x: A1.sx + tc * A1.ux, y: A1.sy + tc * A1.uy }
          };
        }
      }
      // Otherwise r < R throughout Interval (1). Check whether s(A0) or t(A1) is hit first.
      var ang0 = A0.a0;
      var ex0 = Math.cos(ang0), ey0 = Math.sin(ang0);
      var denom0 = 1 + ex0 * A1.nx + ey0 * A1.ny;
      var hitS0First = false;
      var x1s = null;
      if (denom0 > 1e-10) {
        var rS0 = (distN + R * (ex0 * A1.nx + ey0 * A1.ny)) / denom0;
        if (rS0 >= -1e-8 && rS0 <= R + 1e-8) {
          var xc = A0.cx + (R - rS0) * ex0;
          var yc = A0.cy + (R - rS0) * ey0;
          var tau1AtS0 = (xc - A1.sx) * A1.ux + (yc - A1.sy) * A1.uy;
          // Also check that the pole e_alpha = -n1 does not lie between ang0 and curAng
          var curAng = dist2(x0.x, x0.y, A0.cx, A0.cy) > 1e-9
            ? Math.atan2(x0.y - A0.cy, x0.x - A0.cx) : (A0.a0 + A0.da);
          var poleAng = Math.atan2(-A1.ny, -A1.nx);
          var spanCur = ccwDelta(A0.a0, curAng);
          var spanPole = ccwDelta(A0.a0, poleAng);
          var poleInBetween = spanPole > 1e-9 && spanPole < spanCur - 1e-9;
          if (!poleInBetween && tau1AtS0 >= -1e-7 && tau1AtS0 <= A1.len + 1e-7) {
            hitS0First = true;
            x1s = { x: xc, y: yc };
          }
        }
      }
      if (hitS0First) {
        return findX3Interval2a(A0, A1, x1s, R);
      }
      // Hit t(A1) first: solve ||t(A1) + r*n1 - O0|| = R - r
      var vx = A1.tx - A0.cx, vy = A1.ty - A0.cy;
      var denomT = 2 * (R + vx * A1.nx + vy * A1.ny);
      var rT1 = Math.abs(denomT) > 1e-12 ? (R * R - (vx * vx + vy * vy)) / denomT : 0;
      var x1t = { x: A1.tx + rT1 * A1.nx, y: A1.ty + rT1 * A1.ny };
      return findX3Interval2b(A0, A1, x1t, R);
    }

    // 1.SA: segment A0 and convex arc A1 (radius R)
    if (A0.type === 'seg' && A1.type === 'arc') {
      var distN0 = (A1.cx - A0.sx) * A0.nx + (A1.cy - A0.sy) * A0.ny;
      if (distN0 >= R - 1e-8) {
        var tauO0 = (A1.cx - A0.sx) * A0.ux + (A1.cy - A0.sy) * A0.uy;
        if (tauO0 >= -1e-8 && tauO0 <= A0.len + 1e-8) {
          var tc0 = clamp(tauO0, 0, A0.len);
          return {
            cx: A1.cx, cy: A1.cy,
            pi0: { x: A0.sx + tc0 * A0.ux, y: A0.sy + tc0 * A0.uy },
            pi1: { x: A1.tx, y: A1.ty }
          };
        }
      }
      var ang1 = A1.a0 + A1.da;
      var ex1 = Math.cos(ang1), ey1 = Math.sin(ang1);
      var denom1 = 1 + ex1 * A0.nx + ey1 * A0.ny;
      var hitT1First = false;
      var x1a = null;
      if (denom1 > 1e-10) {
        var rT1a = (distN0 + R * (ex1 * A0.nx + ey1 * A0.ny)) / denom1;
        if (rT1a >= -1e-8 && rT1a <= R + 1e-8) {
          var xc1 = A1.cx + (R - rT1a) * ex1;
          var yc1 = A1.cy + (R - rT1a) * ey1;
          var tau0AtT1 = (xc1 - A0.sx) * A0.ux + (yc1 - A0.sy) * A0.uy;
          var curAng1 = dist2(x0.x, x0.y, A1.cx, A1.cy) > 1e-9
            ? Math.atan2(x0.y - A1.cy, x0.x - A1.cx) : A1.a0;
          var poleAng1 = Math.atan2(-A0.ny, -A0.nx);
          var spanCur1 = ccwDelta(curAng1, ang1);
          var spanPole1 = ccwDelta(curAng1, poleAng1);
          var poleBetween1 = spanPole1 > 1e-9 && spanPole1 < spanCur1 - 1e-9;
          if (!poleBetween1 && tau0AtT1 >= -1e-7 && tau0AtT1 <= A0.len + 1e-7) {
            hitT1First = true;
            x1a = { x: xc1, y: yc1 };
          }
        }
      }
      if (hitT1First) {
        return findX3Interval2b(A0, A1, x1a, R);
      }
      // Hit s(A0) first
      var wx = A0.sx - A1.cx, wy = A0.sy - A1.cy;
      var denomS = 2 * (R + wx * A0.nx + wy * A0.ny);
      var rS0a = Math.abs(denomS) > 1e-12 ? (R * R - (wx * wx + wy * wy)) / denomS : 0;
      var x1s0 = { x: A0.sx + rS0a * A0.nx, y: A0.sy + rS0a * A0.ny };
      return findX3Interval2a(A0, A1, x1s0, R);
    }

    // 1.AA: both A0 and A1 are convex arcs of radius R
    var dOO = dist2(A0.cx, A0.cy, A1.cx, A1.cy);
    if (dOO < 1e-8) {
      return {
        cx: A0.cx, cy: A0.cy,
        pi0: { x: A0.sx, y: A0.sy },
        pi1: { x: A1.tx, y: A1.ty }
      };
    }
    // Perpendicular bisector of O0, O1; check whether ray O0->s(A0) or O1->t(A1) is hit first
    // On ray O0 + s*e_{a0}, ||O0 + s*e - O1|| = s => |O0-O1|^2 + 2s(O0-O1).e = 0
    var ox = A0.cx - A1.cx, oy = A0.cy - A1.cy;
    var o2 = ox * ox + oy * oy;
    var e0x = Math.cos(A0.a0), e0y = Math.sin(A0.a0);
    var dot0 = ox * e0x + oy * e0y;
    var s0 = dot0 < -1e-12 ? (-o2 / (2 * dot0)) : Infinity;
    var a1end = A1.a0 + A1.da;
    var e1x = Math.cos(a1end), e1y = Math.sin(a1end);
    var dot1 = (-ox) * e1x + (-oy) * e1y;
    var s1 = dot1 < -1e-12 ? (-o2 / (2 * dot1)) : Infinity;
    if (s0 >= 0 && s0 <= R && s0 <= s1) {
      var xHit0 = { x: A0.cx + s0 * e0x, y: A0.cy + s0 * e0y };
      return findX3Interval2a(A0, A1, xHit0, R);
    }
    var xHit1 = { x: A1.cx + clamp(s1, 0, R) * e1x, y: A1.cy + clamp(s1, 0, R) * e1y };
    return findX3Interval2b(A0, A1, xHit1, R);
  }

  // Case (c) helper: distance d_k(alpha) from b(alpha) on cut arc B along inward normal
  // to xi_0 = xi(A0, B, s(B)) or xi_1 = xi(B, A1, t(B)).
  function evalDistToXi(arc, isA0, B, alpha, R) {
    var ex = Math.cos(alpha), ey = Math.sin(alpha);
    if (arc.type === 'seg') {
      // Try Interval (1): osculating segment arc
      var denom = 1 + ex * arc.nx + ey * arc.ny;
      if (denom > 1e-11) {
        var r1 = ((B.cx - arc.sx) * arc.nx + (B.cy - arc.sy) * arc.ny + R * (ex * arc.nx + ey * arc.ny)) / denom;
        if (r1 >= -1e-9 && r1 <= R + 1e-9) {
          var xc = B.cx + (R - r1) * ex;
          var yc = B.cy + (R - r1) * ey;
          var tau = (xc - arc.sx) * arc.ux + (yc - arc.sy) * arc.uy;
          if (tau >= -1e-8 && tau <= arc.len + 1e-8) {
            return { r: clamp(r1, 0, R), mode: 'osc' };
          }
        }
      }
    } else {
      // arc is convex radius-R arc
      var wx = B.cx - arc.cx, wy = B.cy - arc.cy;
      var w2 = wx * wx + wy * wy;
      var dot = wx * ex + wy * ey;
      if (dot < -1e-11) {
        var s = -w2 / (2 * dot); // s = R - r1
        var r1a = R - s;
        if (r1a >= -1e-9 && r1a <= R + 1e-9) {
          var xa = B.cx + s * ex;
          var ya = B.cy + s * ey;
          var angA = Math.atan2(ya - arc.cy, xa - arc.cx);
          if (angleOnArc(angA, arc) >= 0) {
            return { r: clamp(r1a, 0, R), mode: 'osc' };
          }
        }
      }
    }
    // Interval (2): passing through fixed endpoint (s(A0) if isA0 else t(A1))
    var px = isA0 ? arc.sx : arc.tx;
    var py = isA0 ? arc.sy : arc.ty;
    var vx = B.cx - px, vy = B.cy - py;
    var v2 = vx * vx + vy * vy;
    var den = 2 * (R + vx * ex + vy * ey);
    if (Math.abs(den) < 1e-12) return { r: R, mode: 'end' };
    var r2 = R - (R * R - v2) / den;
    return { r: clamp(r2, 0, R), mode: 'end' };
  }

  function findCaseCX3(A0, B, A1, R) {
    var sAng = turnAngle(A0, B);
    var tAng = turnAngle(B, A1);
    var sTang = Math.abs(sAng) <= ANG_EPS;
    var tTang = Math.abs(tAng) <= ANG_EPS;

    var alphaStar, r0, mode0, mode1;
    if (sTang && !tTang) {
      alphaStar = B.a0;
      var res1 = evalDistToXi(A1, false, B, alphaStar, R);
      r0 = res1.r;
      mode0 = 'osc';
      mode1 = res1.mode;
    } else if (tTang && !sTang) {
      alphaStar = B.a0 + B.da;
      var res0 = evalDistToXi(A0, true, B, alphaStar, R);
      r0 = res0.r;
      mode0 = res0.mode;
      mode1 = 'osc';
    } else {
      // Both endpoints convex: bisect alpha in [B.a0, B.a0 + B.da]
      var lo = B.a0;
      var hi = B.a0 + B.da;
      for (var it = 0; it < 54; it++) {
        var mid = 0.5 * (lo + hi);
        var e0 = evalDistToXi(A0, true, B, mid, R);
        var e1 = evalDistToXi(A1, false, B, mid, R);
        if (e0.r < e1.r) lo = mid;
        else hi = mid;
      }
      alphaStar = 0.5 * (lo + hi);
      var f0 = evalDistToXi(A0, true, B, alphaStar, R);
      var f1 = evalDistToXi(A1, false, B, alphaStar, R);
      r0 = 0.5 * (f0.r + f1.r);
      mode0 = f0.mode;
      mode1 = f1.mode;
    }

    var x0 = {
      x: B.cx + (R - r0) * Math.cos(alphaStar),
      y: B.cy + (R - r0) * Math.sin(alphaStar)
    };

    if (mode0 === 'osc' && mode1 === 'osc') {
      return findX3Interval1(A0, A1, x0, r0, R);
    }
    if (mode0 === 'end' && mode1 === 'osc') {
      return findX3Interval2a(A0, A1, x0, R);
    }
    if (mode0 === 'osc' && mode1 === 'end') {
      return findX3Interval2b(A0, A1, x0, R);
    }
    return findX3Interval3(A0, A1, R);
  }

  // ---------- Planar Subdivision Cut: K <- K \ V ----------

  function uniqueSortedParams(arr) {
    arr.sort(function (a, b) { return a - b; });
    var out = [arr[0]];
    for (var i = 1; i < arr.length; i++) {
      if (arr[i] - out[out.length - 1] > 1e-8) {
        out.push(arr[i]);
      }
    }
    if (out[out.length - 1] < 1 - 1e-8) out.push(1);
    else out[out.length - 1] = 1;
    out[0] = 0;
    return out;
  }

  function halfEdgeLeavingKey(he) {
    // Tangent angle leaving start vertex and signed curvature (+1/R ccw, 0 seg, -1/R cw)
    var A = he.arc;
    var tx, ty, kappa;
    if (he.rev) {
      var et = arcEndTangent(A);
      tx = -et.x;
      ty = -et.y;
      kappa = A.type === 'seg' ? 0 : (A.type === 'arc' ? -1 / A.r : 1 / A.r);
    } else {
      var st = arcStartTangent(A);
      tx = st.x;
      ty = st.y;
      kappa = A.type === 'seg' ? 0 : (A.type === 'arc' ? 1 / A.r : -1 / A.r);
    }
    return { ang: normAngle(Math.atan2(ty, tx)), kappa: kappa };
  }

  function halfEdgeArrivingBackKey(he) {
    // Direction looking backward along he from its end vertex, and curvature of reverse traversal
    var A = he.arc;
    var tx, ty, kappa;
    if (he.rev) {
      var st = arcStartTangent(A);
      tx = st.x;
      ty = st.y;
      kappa = A.type === 'seg' ? 0 : (A.type === 'arc' ? 1 / A.r : -1 / A.r);
    } else {
      var et = arcEndTangent(A);
      tx = -et.x;
      ty = -et.y;
      kappa = A.type === 'seg' ? 0 : (A.type === 'arc' ? -1 / A.r : 1 / A.r);
    }
    return { ang: normAngle(Math.atan2(ty, tx)), kappa: kappa };
  }

  var angTol = 1e-5; // headings closer than this are ordered by curvature

  function cwKeyDist(fromKey, toKey) {
    var d = fromKey.ang - toKey.ang;
    while (d < -angTol) d += TAU;
    while (d >= TAU - angTol) d -= TAU;
    if (Math.abs(d) < angTol) {
      var dk = fromKey.kappa - toKey.kappa;
      if (dk > 1e-7) return dk * 1e-7;
      if (dk < -1e-7) return TAU + dk * 1e-7;
      return TAU;
    }
    return d - toKey.kappa * 1e-7;
  }

  function pickSharpestLeft(outList, backKey, heKey, skipId) {
    if (outList.length === 0) return -1;
    if (outList.length === 1) return outList[0];
    var bestId = -1;
    var bestD = Infinity;
    for (var i = 0; i < outList.length; i++) {
      var id = outList[i];
      if (id === skipId) continue;
      var d = cwKeyDist(backKey, heKey[id]);
      if (d < bestD) {
        bestD = d;
        bestId = id;
      }
    }
    return bestId !== -1 ? bestId : outList[0];
  }

  function normalizeArcLoop(arcs) {
    // Merge adjacent collinear segments or adjacent concentric cut arcs
    if (!arcs || arcs.length === 0) return [];
    var list = arcs.slice();
    var changed = true;
    while (changed && list.length >= 2) {
      changed = false;
      for (var i = 0; i < list.length; i++) {
        var j = (i + 1) % list.length;
        var A = list[i];
        var B = list[j];
        if (A.type === 'seg' && B.type === 'seg') {
          var cr = Math.abs(A.ux * B.uy - A.uy * B.ux);
          var dt = A.ux * B.ux + A.uy * B.uy;
          if (cr < 1e-6 && dt > 0.999999) {
            var mergedS = makeSeg(A.sx, A.sy, B.tx, B.ty);
            if (mergedS) {
              list[i] = mergedS;
              list.splice(j, 1);
              changed = true;
              break;
            }
          }
        } else if (A.type === 'arc' && B.type === 'arc' &&
            Math.abs(A.r - B.r) < 1e-7 &&
            dist2(A.cx, A.cy, B.cx, B.cy) < 1e-6 &&
            A.da + B.da <= TAU + 1e-6) {
          var mergedA = makeCcwArc(A.cx, A.cy, A.r, A.a0, Math.min(TAU, A.da + B.da), A.isCut || B.isCut);
          if (mergedA) {
            list[i] = mergedA;
            list.splice(j, 1);
            changed = true;
            break;
          }
        }
      }
    }
    return list;
  }

  function loopsClosed(comps) {
    return comps.every(function (c) {
      return c.arcs.every(function (A, i) {
        var p = arcPointAt(A, 1), q = arcPointAt(c.arcs[(i + 1) % c.arcs.length], 0);
        return dist2(p.x, p.y, q.x, q.y) < 1e-4;
      });
    });
  }

  // Replace the boundary from C's start to C's end by C itself. Used when C
  // nearly coincides with the piece it replaces and face tracing cannot separate them.
  function spliceCut(comp, C, idx0, idx1) {
    var arcs = comp.arcs, m = arcs.length;
    var cut = makeCcwArc(C.cx, C.cy, C.r, C.a0, C.da, true);
    var loop = [arcSub(arcs[idx0], 0, arcParamOfPoint(arcs[idx0], C.sx, C.sy)), cut,
                arcSub(arcs[idx1], arcParamOfPoint(arcs[idx1], C.tx, C.ty), 1)];
    for (var k = (idx1 + 1) % m; k !== idx0; k = (k + 1) % m) loop.push(arcs[k]);
    loop = normalizeArcLoop(loop.filter(function (a) { return a && a.len > 1e-8; }));
    return { components: [{ arcs: loop }], newCutArcIds: [cut.id] };
  }

  function performCut(comp, C, idx0, idx1, R, keepOverlap) {
    var arcs = comp.arcs;
    var m = arcs.length;

    // Determine tS on A0 and tT on A1
    var tS = arcParamOfPoint(arcs[idx0], C.sx, C.sy);
    var tT = arcParamOfPoint(arcs[idx1], C.tx, C.ty);
    if (tS < 1e-8) tS = 0;
    if (tS > 1 - 1e-8) tS = 1;
    if (tT < 1e-8) tT = 0;
    if (tT > 1 - 1e-8) tT = 1;

    // Collect split parameters for every boundary arc and for C
    var bParams = [];
    for (var i = 0; i < m; i++) bParams.push([0, 1]);
    var cParams = [0, 1];
    bParams[idx0].push(tS);
    bParams[idx1].push(tT);

    for (var k = 0; k < m; k++) {
      var hits = intersectElems(arcs[k], C);
      for (var h = 0; h < hits.length; h++) {
        bParams[k].push(hits[h].tA);
        cParams.push(hits[h].tB);
      }
    }

    // Determine which arc indices lie strictly between idx0 and idx1 in CCW order
    var strictlyBetween = {};
    var cur = (idx0 + 1) % m;
    while (cur !== idx1) {
      strictlyBetween[cur] = true;
      cur = (cur + 1) % m;
    }

    // Build elementary boundary sub-arcs with removedBoundary flag
    var bElems = [];
    for (var bi = 0; bi < m; bi++) {
      var ps = uniqueSortedParams(bParams[bi]);
      for (var s = 0; s < ps.length - 1; s++) {
        var sub = arcSub(arcs[bi], ps[s], ps[s + 1]);
        if (!sub || sub.len < 1e-8) continue;
        var midT = 0.5 * (ps[s] + ps[s + 1]);
        var rem = false;
        if (idx0 === idx1) {
          rem = (midT > tS && midT < tT);
        } else if (bi === idx0) {
          rem = (midT > tS);
        } else if (bi === idx1) {
          rem = (midT < tT);
        } else if (strictlyBetween[bi]) {
          rem = true;
        }
        bElems.push({ arc: sub, removedBoundary: rem });
      }
    }

    // Build elementary interior chords of C
    var cs = uniqueSortedParams(cParams);
    var chords = [];
    for (var ci = 0; ci < cs.length - 1; ci++) {
      var csub = arcSub(C, cs[ci], cs[ci + 1]);
      if (!csub || csub.len < 1e-8) continue;
      var midPt = arcPointAt(csub, 0.5);
      // A piece of C that lies along the boundary stays part of the boundary,
      // even if it falls in the range that the cut removes.
      if (keepOverlap && distToCurviBoundary(midPt.x, midPt.y, arcs) <= 1e-6) {
        var tg = arcTangentAt(csub, 0.5);
        for (var be0 = 0; be0 < bElems.length; be0++) {
          var piece = bElems[be0];
          var near = distPointToArc(midPt.x, midPt.y, piece.arc);
          if ((near.d !== undefined ? near.d : near) <= 1e-6) {
            var mt = arcTangentAt(piece.arc, arcParamOfPoint(piece.arc, midPt.x, midPt.y));
            if (mt.x * tg.x + mt.y * tg.y > 0.999) piece.removedBoundary = false;
          }
        }
      }
      // Keep only chords strictly inside K (not outside and not overlapping boundary)
      if (distToCurviBoundary(midPt.x, midPt.y, arcs) > 1e-6 &&
          pointInCurviPoly(midPt.x, midPt.y, arcs)) {
        chords.push(csub);
      }
    }

    // Special case: if C had NO interior chords (e.g., C lies completely outside K or coincides with boundary)
    if (chords.length === 0) {
      // Check if C itself encloses nothing or eliminates the whole component
      // If all boundary pieces are removed, return empty
      var anyKept = false;
      for (var q = 0; q < bElems.length; q++) {
        if (!bElems[q].removedBoundary) anyKept = true;
      }
      if (!anyKept) return { components: [], newCutArcIds: [] };
      // Otherwise cut is degenerate / outside: check if K can contain a radius-R disk
      if (curviArea(arcs) < Math.PI * R * R * 0.999) {
        return { components: [], newCutArcIds: [] };
      }
      return { components: [comp], newCutArcIds: [] };
    }

    // Vertex spatial hashing / merging
    var verts = [];
    function getVert(x, y) {
      for (var v = 0; v < verts.length; v++) {
        if (dist2(verts[v].x, verts[v].y, x, y) < MERGE_EPS) return v;
      }
      verts.push({ x: x, y: y, out: [] });
      return verts.length - 1;
    }

    var halfEdges = [];
    for (var e = 0; e < bElems.length; e++) {
      var be = bElems[e];
      var u = getVert(be.arc.sx, be.arc.sy);
      var v = getVert(be.arc.tx, be.arc.ty);
      if (u === v && be.arc.type === 'seg') continue;
      var he = {
        id: halfEdges.length,
        u: u, v: v,
        arc: be.arc,
        rev: false,
        onBoundary: true,
        removedBoundary: be.removedBoundary,
        twin: -1,
        face: -1
      };
      halfEdges.push(he);
      verts[u].out.push(he.id);
    }

    for (var ch = 0; ch < chords.length; ch++) {
      var ca = chords[ch];
      var u1 = getVert(ca.sx, ca.sy);
      var v1 = getVert(ca.tx, ca.ty);
      var idF = halfEdges.length;
      var idB = idF + 1;
      var heF = {
        id: idF,
        u: u1, v: v1,
        arc: ca,
        rev: false,
        onBoundary: false,
        removedBoundary: false,
        twin: idB,
        face: -1
      };
      var heB = {
        id: idB,
        u: v1, v: u1,
        arc: ca,
        rev: true,
        onBoundary: false,
        removedBoundary: false,
        twin: idF,
        face: -1
      };
      halfEdges.push(heF, heB);
      verts[u1].out.push(idF);
      verts[v1].out.push(idB);
    }

    // Compute leaving keys for all half-edges
    var heKey = new Array(halfEdges.length);
    for (var hi = 0; hi < halfEdges.length; hi++) {
      heKey[hi] = halfEdgeLeavingKey(halfEdges[hi]);
    }

    // Find next half-edge turning sharpest LEFT from incoming half-edge he
    function nextSharpestLeft(he) {
      var out = verts[he.v].out;
      if (out.length === 0) return -1;
      if (out.length === 1) return out[0];
      return pickSharpestLeft(out, halfEdgeArrivingBackKey(he), heKey, he.twin);
    }

    // Trace all bounded faces
    var faces = [];
    for (var fhe = 0; fhe < halfEdges.length; fhe++) {
      if (halfEdges[fhe].face !== -1) continue;
      var faceId = faces.length;
      var cycle = [];
      var curId = fhe;
      var isRemovedFace = false;
      var guard = 0;
      while (curId !== -1 && halfEdges[curId].face === -1 && guard < halfEdges.length + 5) {
        halfEdges[curId].face = faceId;
        cycle.push(curId);
        if (halfEdges[curId].removedBoundary) isRemovedFace = true;
        curId = nextSharpestLeft(halfEdges[curId]);
        guard++;
      }
      faces.push({ id: faceId, edges: cycle, removed: isRemovedFace });
    }

    // Collect surviving directed half-edges bounding kept faces
    var keepEdge = new Array(halfEdges.length);
    for (var ki = 0; ki < halfEdges.length; ki++) {
      var h = halfEdges[ki];
      var f = faces[h.face];
      if (!f || f.removed) {
        keepEdge[ki] = false;
        continue;
      }
      if (h.onBoundary) {
        keepEdge[ki] = true;
      } else {
        // Chord survives only if it separates a kept face (left) from a removed face (right)
        var tf = faces[halfEdges[h.twin].face];
        keepEdge[ki] = !!(tf && tf.removed);
      }
    }

    // Stitch surviving half-edges into simple CCW loops
    var survOut = [];
    for (var sv = 0; sv < verts.length; sv++) {
      survOut.push(verts[sv].out.filter(function (id) { return keepEdge[id]; }));
    }

    var used = new Array(halfEdges.length);
    var newComponents = [];
    var newCutArcIds = [];

    for (var si = 0; si < halfEdges.length; si++) {
      if (!keepEdge[si] || used[si]) continue;
      var loopArcs = [];
      var curH = si;
      var g2 = 0;
      while (curH !== -1 && !used[curH] && g2 < halfEdges.length + 5) {
        used[curH] = true;
        var hh = halfEdges[curH];
        var arcObj = hh.arc;
        if (!hh.onBoundary) {
          // Ensure cut arc is marked as a fresh cut arc with new id
          if (hh.rev) {
            // Cut arc should always be CCW (Lemma 4); skip malformed reverse
            arcObj = makeCwArc(arcObj.cx, arcObj.cy, arcObj.r, arcObj.a0 + arcObj.da, arcObj.da);
          } else {
            arcObj = makeCcwArc(arcObj.cx, arcObj.cy, arcObj.r, arcObj.a0, arcObj.da, true);
            if (arcObj) newCutArcIds.push(arcObj.id);
          }
        }
        if (arcObj) loopArcs.push(arcObj);

        // Pick next surviving half-edge at hh.v (sharpest left)
        var cand = survOut[hh.v];
        if (cand.length === 0) {
          curH = -1;
        } else if (cand.length === 1) {
          curH = cand[0];
        } else {
          curH = pickSharpestLeft(cand, halfEdgeArrivingBackKey(hh), heKey, hh.twin);
        }
        g2++;
      }

      var normLoop = normalizeArcLoop(loopArcs);
      if (normLoop.length >= 1) {
        var area = curviArea(normLoop);
        if (area > 1e-6 * R * R) {
          // Track IDs of cut arcs that survived normalization
          newComponents.push({ arcs: normLoop });
        }
      }
    }

    // Collect all cut arc IDs on newly created components that overlap C
    var cutIds = [];
    for (var nc = 0; nc < newComponents.length; nc++) {
      var na = newComponents[nc].arcs;
      for (var ni = 0; ni < na.length; ni++) {
        if (na[ni].isCut && dist2(na[ni].cx, na[ni].cy, C.cx, C.cy) < 1e-5) {
          cutIds.push(na[ni].id);
        }
      }
    }

    return { components: newComponents, newCutArcIds: cutIds };
  }

  // ---------- Algorithm 1: SubsetOfBoundedConvexCurvature(P, R) ----------

  function computeMaxBoundedCurvatureSubset(polyPts, R) {
    var ccw = ensureCCW(polyPts);
    var n = ccw.length;
    if (n < 3 || R <= 1e-6) return { components: [], iterations: 0 };

    // Build initial single component
    var initArcs = [];
    for (var i = 0; i < n; i++) {
      var a = ccw[i];
      var b = ccw[(i + 1) % n];
      var seg = makeSeg(a.x, a.y, b.x, b.y);
      if (seg) initArcs.push(seg);
    }
    var components = [{ arcs: initArcs }];

    // Initialize LIFO stack with all convex vertices of dP1
    var stack = [];
    for (var vi = 0; vi < initArcs.length; vi++) {
      var prev = initArcs[(vi - 1 + initArcs.length) % initArcs.length];
      var next = initArcs[vi];
      if (turnAngle(prev, next) > ANG_EPS) {
        stack.push({ kind: 'vertex', x: next.sx, y: next.sy });
      }
    }

    function findCutArc(arcId) {
      for (var c = 0; c < components.length; c++) {
        var arr = components[c].arcs;
        for (var j = 0; j < arr.length; j++) {
          if (arr[j].id === arcId) return { compIdx: c, arcIdx: j };
        }
      }
      return null;
    }

    function findConvexVertexAt(vx, vy) {
      for (var c = 0; c < components.length; c++) {
        var arr = components[c].arcs;
        var m = arr.length;
        for (var j = 0; j < m; j++) {
          var prev = arr[(j - 1 + m) % m];
          var cur = arr[j];
          if (dist2(cur.sx, cur.sy, vx, vy) < 1e-5 && turnAngle(prev, cur) > ANG_EPS) {
            return { compIdx: c, arcIdx: j };
          }
        }
      }
      return null;
    }

    // Violations whose cut left the area unchanged (turn at round-off level).
    // They are skipped so that the other violations are still reached.
    var stuck = {};
    function vertexKey(x, y) { return 'v' + x.toFixed(4) + ',' + y.toFixed(4); }

    function findAnyRemainingViolation() {
      // First check any non-perfect cut arc (preserves Lemma 11)
      for (var c = 0; c < components.length; c++) {
        var arr = components[c].arcs;
        var m = arr.length;
        for (var j = 0; j < m; j++) {
          if (!arr[j].isCut || stuck['a' + arr[j].id]) continue;
          if (m === 1) continue; // Full circle
          var prev = arr[(j - 1 + m) % m];
          var next = arr[(j + 1) % m];
          if (turnAngle(prev, arr[j]) > ANG_EPS || turnAngle(arr[j], next) > ANG_EPS) {
            return { kind: 'cutArc', id: arr[j].id };
          }
        }
      }
      // Then check any remaining convex vertex
      for (var c2 = 0; c2 < components.length; c2++) {
        var arr2 = components[c2].arcs;
        var m2 = arr2.length;
        if (m2 <= 1) continue;
        for (var j2 = 0; j2 < m2; j2++) {
          var p2 = arr2[(j2 - 1 + m2) % m2];
          if (turnAngle(p2, arr2[j2]) > ANG_EPS && !stuck[vertexKey(arr2[j2].sx, arr2[j2].sy)]) {
            return { kind: 'vertex', x: arr2[j2].sx, y: arr2[j2].sy };
          }
        }
      }
      return null;
    }

    var iterations = 0;
    var maxIterations = 24 * n + 80;

    while (iterations < maxIterations) {
      if (stack.length === 0) {
        var rem = findAnyRemainingViolation();
        if (!rem) break;
        stack.push(rem);
      }

      var item = stack.pop();
      var compIdx = -1;
      var idx0 = -1, idx1 = -1;
      var cutSpec = null;
      var removeWhole = false;

      if (item.kind === 'vertex') {
        var hitV = findConvexVertexAt(item.x, item.y);
        if (!hitV) continue;
        compIdx = hitV.compIdx;
        var arrV = components[compIdx].arcs;
        var mV = arrV.length;
        if (mV <= 2) {
          removeWhole = true;
        } else {
          idx0 = (hitV.arcIdx - 1 + mV) % mV;
          idx1 = hitV.arcIdx;
          var x0v = { x: arrV[idx1].sx, y: arrV[idx1].sy };
          cutSpec = findX3Interval1(arrV[idx0], arrV[idx1], x0v, 0, R);
          if (!cutSpec) removeWhole = true;
        }
      } else {
        // item.kind === 'cutArc'
        var hitB = findCutArc(item.id);
        if (!hitB) continue;
        compIdx = hitB.compIdx;
        var arrB = components[compIdx].arcs;
        var mB = arrB.length;
        if (mB === 1) continue; // Full circle of radius R is perfect
        var bIdx = hitB.arcIdx;
        var B = arrB[bIdx];
        var pIdx = (bIdx - 1 + mB) % mB;
        var nIdx = (bIdx + 1) % mB;
        var sAng = turnAngle(arrB[pIdx], B);
        var tAng = turnAngle(B, arrB[nIdx]);
        var sConvex = sAng > ANG_EPS;
        var tConvex = tAng > ANG_EPS;
        if (!sConvex && !tConvex) continue; // Perfect cut arc!

        if (mB <= 2) {
          removeWhole = true;
        } else if (sAng < -ANG_EPS) {
          // s(B) is concave -> Case (b) at t(B)
          idx0 = bIdx;
          idx1 = nIdx;
          cutSpec = findX3Interval1(B, arrB[nIdx], { x: B.tx, y: B.ty }, 0, R);
          if (!cutSpec) removeWhole = true;
        } else if (tAng < -ANG_EPS) {
          // t(B) is concave -> Case (b) at s(B)
          idx0 = pIdx;
          idx1 = bIdx;
          cutSpec = findX3Interval1(arrB[pIdx], B, { x: B.sx, y: B.sy }, 0, R);
          if (!cutSpec) removeWhole = true;
        } else {
          // Neither endpoint is concave -> Case (c)
          idx0 = pIdx;
          idx1 = nIdx;
          cutSpec = findCaseCX3(arrB[pIdx], B, arrB[nIdx], R);
          if (!cutSpec) removeWhole = true;
        }
      }

      iterations++;

      if (removeWhole) {
        components.splice(compIdx, 1);
        continue;
      }

      // Construct circular cut arc C = Cx3[pi0, pi1] (CCW, radius R)
      var a0 = Math.atan2(cutSpec.pi0.y - cutSpec.cy, cutSpec.pi0.x - cutSpec.cx);
      var a1 = Math.atan2(cutSpec.pi1.y - cutSpec.cy, cutSpec.pi1.x - cutSpec.cx);
      var da = ccwDelta(a0, a1);
      var itemKey = item.kind === 'vertex' ? vertexKey(item.x, item.y) : 'a' + item.id;
      if (da < 1e-8) {
        stuck[itemKey] = true;
        // Degenerate zero-angle cut: check if component is smaller than a disk of radius R
        if (curviArea(components[compIdx].arcs) < Math.PI * R * R * 0.999) {
          components.splice(compIdx, 1);
        }
        continue;
      }
      var C = makeCcwArc(cutSpec.cx, cutSpec.cy, R, a0, da, true);
      if (!C) continue;

      var cutRes = performCut(components[compIdx], C, idx0, idx1, R);
      // An open loop means C is tangent to or overlaps the boundary within round-off.
      // Repeat the cut with a wider heading tolerance, then keeping the shared piece.
      var tries = [[3e-3, false], [1e-5, true], [2e-2, false], [2e-2, true]];
      for (var tr = 0; tr < tries.length && !loopsClosed(cutRes.components); tr++) {
        angTol = tries[tr][0];
        var again = performCut(components[compIdx], C, idx0, idx1, R, tries[tr][1]);
        angTol = 1e-5;
        if (loopsClosed(again.components)) cutRes = again;
      }
      if (!loopsClosed(cutRes.components)) {
        cutRes = spliceCut(components[compIdx], C, idx0, idx1);
      }
      if (cutRes.components.length === 1 &&
          Math.abs(curviArea(cutRes.components[0].arcs) - curviArea(components[compIdx].arcs)) < 1e-9) {
        // The cut is shorter than the vertex merging distance, so tracing dropped
        // it: splice it in directly, and skip this violation if it comes back.
        if (idx0 !== idx1 && !stuck[itemKey]) cutRes = spliceCut(components[compIdx], C, idx0, idx1);
        stuck[itemKey] = true;
      }
      components.splice(compIdx, 1);
      for (var nc = 0; nc < cutRes.components.length; nc++) {
        components.push(cutRes.components[nc]);
      }
      for (var ni = 0; ni < cutRes.newCutArcIds.length; ni++) {
        stack.push({ kind: 'cutArc', id: cutRes.newCutArcIds[ni] });
      }
    }

    // Sort components by descending area
    var outComps = [];
    for (var ci = 0; ci < components.length; ci++) {
      var aVal = curviArea(components[ci].arcs);
      if (aVal <= 1e-5 * R * R) continue;
      outComps.push({
        arcs: components[ci].arcs,
        area: aVal,
        perimeter: curviPerimeter(components[ci].arcs)
      });
    }
    outComps.sort(function (x, y) { return y.area - x.area; });

    return {
      components: outComps,
      iterations: iterations
    };
  }

  // ---------- Exact Inward Offset I(P, R) = { c in P : dist(c, dP) >= R } ----------

  function computeInnerOffset(polyPts, R) {
    var ccw = ensureCCW(polyPts);
    var n = ccw.length;
    if (n < 3 || R <= 1e-7) return { components: [] };

    // Build candidate boundary elements:
    // 1) Inward shifted edges e_i + R * n_i (CCW orientation)
    // 2) Reflex-vertex radius-R arcs (CW orientation around reflex vertex v_i)
    var elems = [];
    var edges = [];
    for (var i = 0; i < n; i++) {
      var a = ccw[i];
      var b = ccw[(i + 1) % n];
      var s = makeSeg(a.x, a.y, b.x, b.y);
      if (!s) continue;
      edges.push(s);
    }
    var m = edges.length;
    for (var j = 0; j < m; j++) {
      var e = edges[j];
      var shifted = makeSeg(
        e.sx + R * e.nx, e.sy + R * e.ny,
        e.tx + R * e.nx, e.ty + R * e.ny
      );
      if (shifted) elems.push(shifted);

      // Check reflex vertex at e.sx, e.sy (between prev edge and e)
      var prev = edges[(j - 1 + m) % m];
      var ang = turnAngle(prev, e);
      if (ang < -ANG_EPS) {
        // Reflex vertex: normal rotates CW from prev.n to e.n
        var aStart = Math.atan2(prev.ny, prev.nx);
        var aEnd = Math.atan2(e.ny, e.nx);
        var cwSweep = ccwDelta(aEnd, aStart);
        if (cwSweep > 1e-8) {
          var rArc = makeCwArc(e.sx, e.sy, R, aStart, cwSweep);
          if (rArc) elems.push(rArc);
        }
      }
    }

    // Split all elements at all pairwise intersections
    var params = [];
    for (var ei = 0; ei < elems.length; ei++) params.push([0, 1]);
    for (var p = 0; p < elems.length; p++) {
      for (var q = p + 1; q < elems.length; q++) {
        var hits = intersectElems(elems[p], elems[q]);
        for (var h = 0; h < hits.length; h++) {
          params[p].push(hits[h].tA);
          params[q].push(hits[h].tB);
        }
      }
    }

    // Filter elementary sub-pieces whose midpoint is inside P and at dist >= R - tol from dP
    var kept = [];
    var tol = Math.max(1e-6, R * 1e-6);
    for (var ek = 0; ek < elems.length; ek++) {
      var ps = uniqueSortedParams(params[ek]);
      for (var sIdx = 0; sIdx < ps.length - 1; sIdx++) {
        var sub = arcSub(elems[ek], ps[sIdx], ps[sIdx + 1]);
        if (!sub || sub.len < 1e-7) continue;
        var mid = arcPointAt(sub, 0.5);
        if (!pointInPolygon(mid.x, mid.y, ccw)) continue;
        var dInfo = distToPolygonBoundary(mid.x, mid.y, ccw);
        if (dInfo.d >= R - tol) {
          kept.push(sub);
        }
      }
    }

    if (kept.length === 0) return { components: [] };

    // Chain directed surviving pieces into closed CCW loops
    var verts = [];
    function getV(x, y) {
      for (var vi = 0; vi < verts.length; vi++) {
        if (dist2(verts[vi].x, verts[vi].y, x, y) < 2e-5) return vi;
      }
      verts.push({ x: x, y: y, out: [] });
      return verts.length - 1;
    }

    var hes = [];
    for (var ki = 0; ki < kept.length; ki++) {
      var u = getV(kept[ki].sx, kept[ki].sy);
      var v = getV(kept[ki].tx, kept[ki].ty);
      if (u === v && kept[ki].type === 'seg') continue;
      var he = { id: hes.length, u: u, v: v, arc: kept[ki], rev: false };
      hes.push(he);
      verts[u].out.push(he.id);
    }

    var keys = hes.map(halfEdgeLeavingKey);

    var used = new Array(hes.length);
    var comps = [];
    for (var si = 0; si < hes.length; si++) {
      if (used[si]) continue;
      var loop = [];
      var cur = si;
      var guard = 0;
      while (cur !== -1 && !used[cur] && guard < hes.length + 5) {
        used[cur] = true;
        loop.push(hes[cur].arc);
        var outs = verts[hes[cur].v].out.filter(function (id) { return !used[id]; });
        if (outs.length === 0) {
          cur = -1;
        } else if (outs.length === 1) {
          cur = outs[0];
        } else {
          cur = pickSharpestLeft(outs, halfEdgeArrivingBackKey(hes[cur]), keys, -1);
        }
        guard++;
      }
      if (loop.length >= 1) {
        var area = curviArea(loop);
        if (area > 1e-6 * R * R) {
          comps.push({
            arcs: loop,
            area: area,
            perimeter: curviPerimeter(loop)
          });
        }
      }
    }

    comps.sort(function (a, b) { return b.area - a.area; });
    return { components: comps };
  }

  // ---------- Double-offset O(P, R) = union_{c in I(P, R)} D_R(c) area estimate ----------
  // Computes exact area of each component of I(P, R) (+) D_R via Steiner's formula when
  // single component, and grid-assisted check if multiple components' R-dilations overlap.

  function doubleOffsetComponentArea(innerComp, R) {
    // For a simple component I_k whose boundary has segments + CW radius-R arcs:
    // Every straight segment of I_k contributes R * len.
    // Every convex turn of angle phi > 0 contributes 0.5 * R^2 * phi.
    // Every CW radius-R arc of sweep da contributes -0.5 * R^2 * da (wait: outward offset
    // of a concave arc of radius R is a single point, so swept band area is 0.5 * R^2 * da!
    // Check: disk sector of radius R and angle da has area 0.5 * R^2 * da!).
    // Wait: let's verify! Take an L-shape with 1 reflex vertex (90 deg = pi/2):
    // Outward offset of the CW quarter-circle of radius R centered at v covers the
    // quarter-disk inside the L-corner of area (1/4) pi R^2 = 0.5 * R^2 * (pi/2)!
    // So the exact Steiner band area around a simple inner component I_k is:
    //   A(I_k) + sum_seg(R * L) + sum_convex_vertex(0.5 * R^2 * phi) + sum_cw_arc(0.5 * R^2 * da)!
    // Wait: what if I_k has a concave vertex (two shifted segments meeting at a reflex turn)?
    // No! Every reflex turn of P produces a CW radius-R arc on dI, NEVER a sharp concave vertex!
    // (Wait: two shifted edges from opposite walls CAN meet at a reflex vertex of dI? No:
    // I(P, R) is the intersection of half-planes and complements of disks of radius R, so
    // every vertex of dI is CONVEX!)
    var arcs = innerComp.arcs;
    var m = arcs.length;
    var band = 0;
    for (var i = 0; i < m; i++) {
      var A = arcs[i];
      var B = arcs[(i + 1) % m];
      if (A.type === 'seg') {
        band += R * A.len;
      } else if (A.type === 'cw-arc') {
        band += 0.5 * R * R * A.da;
      }
      var turn = turnAngle(A, B);
      if (turn > 0) {
        band += 0.5 * R * R * turn;
      }
    }
    return innerComp.area + band;
  }

  function distToCurviComp(px, py, comp) {
    if (pointInCurviPoly(px, py, comp.arcs)) return 0;
    return distToCurviBoundary(px, py, comp.arcs);
  }

  function computeDoubleOffsetArea(polyPts, R, innerComps, maxQArea) {
    if (!innerComps || innerComps.length === 0) return 0;
    if (innerComps.length === 1) {
      return Math.min(maxQArea, doubleOffsetComponentArea(innerComps[0], R));
    }
    // Check if any two components of I(P, R) are within distance 2R (so their R-dilations overlap)
    var sumA = 0;
    for (var i = 0; i < innerComps.length; i++) {
      sumA += doubleOffsetComponentArea(innerComps[i], R);
    }
    // Check overlap with a fast bounding-box + fine adaptive check in P
    var minX = Infinity, maxX = -Infinity, minY = Infinity, maxY = -Infinity;
    for (var v = 0; v < polyPts.length; v++) {
      if (polyPts[v].x < minX) minX = polyPts[v].x;
      if (polyPts[v].x > maxX) maxX = polyPts[v].x;
      if (polyPts[v].y < minY) minY = polyPts[v].y;
      if (polyPts[v].y > maxY) maxY = polyPts[v].y;
    }
    var nx = 90, ny = 90;
    var dx = (maxX - minX) / nx;
    var dy = (maxY - minY) / ny;
    var overlapCells = 0;
    for (var ix = 0; ix < nx; ix++) {
      var x = minX + (ix + 0.5) * dx;
      for (var iy = 0; iy < ny; iy++) {
        var y = minY + (iy + 0.5) * dy;
        var count = 0;
        for (var c = 0; c < innerComps.length; c++) {
          if (distToCurviComp(x, y, innerComps[c]) <= R) {
            count++;
          }
        }
        if (count >= 2) overlapCells += (count - 1);
      }
    }
    var est = sumA - overlapCells * dx * dy;
    return clamp(est, 0, maxQArea);
  }

  // ---------- Sampling & Verification Metrics ----------

  function sampleCurviLoop(arcs, ds, compIdx) {
    var pts = [];
    var sAcc = 0;
    for (var i = 0; i < arcs.length; i++) {
      var A = arcs[i];
      var steps = Math.max(2, Math.ceil(A.len / ds));
      var segType = A.type === 'seg' ? 'straight' : (A.type === 'arc' ? 'fillet_arc' : 'reflex_arc');
      var kappa = A.type === 'seg' ? 0 : (A.type === 'arc' ? (1 / A.r) : (-1 / A.r));
      for (var k = 0; k < steps; k++) {
        var t = k / steps;
        var p = arcPointAt(A, t);
        var tg = arcTangentAt(A, t);
        pts.push({
          s: sAcc + t * A.len,
          x: p.x,
          y: p.y,
          theta: Math.atan2(tg.y, tg.x),
          kappa: kappa,
          segType: segType,
          compIdx: compIdx || 0
        });
      }
      sAcc += A.len;
    }
    // Close loop with final point
    if (arcs.length > 0) {
      var last = arcs[arcs.length - 1];
      var lp = arcPointAt(last, 1);
      var lt = arcTangentAt(last, 1);
      var lType = last.type === 'seg' ? 'straight' : (last.type === 'arc' ? 'fillet_arc' : 'reflex_arc');
      var lKap = last.type === 'seg' ? 0 : (last.type === 'arc' ? (1 / last.r) : (-1 / last.r));
      pts.push({
        s: sAcc,
        x: lp.x,
        y: lp.y,
        theta: Math.atan2(lt.y, lt.x),
        kappa: lKap,
        segType: lType,
        compIdx: compIdx || 0
      });
    }
    return pts;
  }

  function evalLoopAtS(arcs, totalLen, sQuery) {
    if (!arcs || arcs.length === 0 || totalLen <= 1e-12) return null;
    var s = ((sQuery % totalLen) + totalLen) % totalLen;
    var acc = 0;
    for (var i = 0; i < arcs.length; i++) {
      var A = arcs[i];
      if (s <= acc + A.len + 1e-9 || i === arcs.length - 1) {
        var t = clamp((s - acc) / A.len, 0, 1);
        var p = arcPointAt(A, t);
        var tg = arcTangentAt(A, t);
        var kappa = A.type === 'seg' ? 0 : (A.type === 'arc' ? (1 / A.r) : (-1 / A.r));
        var segType = A.type === 'seg' ? 'straight' : (A.type === 'arc' ? 'fillet_arc' : 'reflex_arc');
        return {
          s: s,
          x: p.x,
          y: p.y,
          theta: Math.atan2(tg.y, tg.x),
          nx: -tg.y,
          ny: tg.x,
          kappa: kappa,
          segType: segType,
          arc: A
        };
      }
      acc += A.len;
    }
    return null;
  }

  // ---------- Full Solver Entry Point ----------

  function solve(options) {
    var t0 = (typeof performance !== 'undefined' && performance.now) ? performance.now() : Date.now();
    var poly = ensureCCW(options.polygon);
    var R = Math.max(0.05, Number(options.R) || 0.8);
    var includePasses = options.includePasses !== false;

    var polyArea = signedAreaPoly(poly);
    var polyPerim = perimeterPoly(poly);

    // 1. Exact maximum subset Q(P, R) with bounded convex curvature (Abrahamsen & Thorup 2016)
    var qRes = computeMaxBoundedCurvatureSubset(poly, R);
    var qComps = qRes.components;

    // 2. Exact inner disk-center locus I(P, R)
    var innerRes = computeInnerOffset(poly, R);
    var innerComps = innerRes.components;

    // 3. Optional contour-parallel clearing passes I(P, R + k * step)
    var clearingPasses = [];
    if (includePasses && innerComps.length > 0) {
      var step = 0.65 * R;
      for (var k = 1; k <= 8; k++) {
        var rPass = R + k * step;
        var pRes = computeInnerOffset(poly, rPass);
        if (!pRes.components || pRes.components.length === 0) break;
        clearingPasses.push({ radius: rPass, components: pRes.components });
      }
    }

    // 4. Aggregate metrics
    var totalQArea = 0;
    var totalQPerim = 0;
    var primaryQArea = qComps.length > 0 ? qComps[0].area : 0;
    var primaryQPerim = qComps.length > 0 ? qComps[0].perimeter : 0;
    var numStraight = 0;
    var numFillet = 0;
    var numReflexCorners = 0;
    var maxConvexKappa = 0;

    for (var ci = 0; ci < qComps.length; ci++) {
      var comp = qComps[ci];
      totalQArea += comp.area;
      totalQPerim += comp.perimeter;
      var arcs = comp.arcs;
      for (var ai = 0; ai < arcs.length; ai++) {
        var A = arcs[ai];
        var B = arcs[(ai + 1) % arcs.length];
        if (A.type === 'seg') {
          numStraight++;
        } else {
          numFillet++;
          if (1 / A.r > maxConvexKappa) maxConvexKappa = 1 / A.r;
        }
        if (arcs.length > 1) {
          var turn = turnAngle(A, B);
          if (turn < -1e-4) numReflexCorners++;
        }
      }
    }

    var wasteArea = Math.max(0, polyArea - totalQArea);
    var coverageRatio = polyArea > 1e-9 ? totalQArea / polyArea : 0;
    var doubleOffsetArea = computeDoubleOffsetArea(poly, R, innerComps, totalQArea);
    var doubleOffsetGap = Math.max(0, totalQArea - doubleOffsetArea);

    var t1 = (typeof performance !== 'undefined' && performance.now) ? performance.now() : Date.now();

    return {
      polygon: poly,
      R: R,
      polyArea: polyArea,
      polyPerim: polyPerim,
      qComponents: qComps,
      innerComponents: innerComps,
      clearingPasses: clearingPasses,
      totalQArea: totalQArea,
      totalQPerim: totalQPerim,
      primaryQArea: primaryQArea,
      primaryQPerim: primaryQPerim,
      wasteArea: wasteArea,
      coverageRatio: coverageRatio,
      doubleOffsetArea: doubleOffsetArea,
      doubleOffsetGap: doubleOffsetGap,
      numStraight: numStraight,
      numFillet: numFillet,
      numReflexCorners: numReflexCorners,
      maxConvexKappa: maxConvexKappa,
      iterations: qRes.iterations,
      solveMs: t1 - t0
    };
  }

  // ---------- Presets ----------

  var PRESETS = {
    'l-pocket': {
      name: 'Sharp-corner L-pocket',
      defaultR: 0.95,
      polygon: [
        { x: -4.4, y: -4.2 },
        { x: 4.4, y: -4.2 },
        { x: 4.4, y: -0.6 },
        { x: -0.4, y: -0.6 },
        { x: -0.4, y: 4.3 },
        { x: -4.4, y: 4.3 }
      ]
    },
    'dumbbell': {
      name: 'Narrow-neck dumbbell pocket',
      defaultR: 1.15,
      // Two wide chambers joined by a narrow V-shaped neck:
      // R < 0.35: both I(P,R) and Q(P,R) are connected (Q = double-offset).
      // 0.40 <= R <= 1.00: I(P,R) disconnects while exact Q(P,R) still bridges
      //   the neck (Abrahamsen & Thorup Fig. 5 gain over double-offset).
      // 1.05 <= R <= 1.80: exact Q(P,R) splits into 2 disconnected components!
      polygon: [
        { x: -4.8, y: -2.9 },
        { x: -1.1, y: -2.9 },
        { x: -1.1, y: -0.4 },
        { x:  0.0, y: -2.9 },
        { x:  1.1, y: -0.4 },
        { x:  1.1, y: -2.7 },
        { x:  4.8, y: -2.7 },
        { x:  4.8, y:  2.7 },
        { x:  1.1, y:  2.7 },
        { x:  1.1, y:  1.2 },
        { x:  0.0, y: -1.3 },
        { x: -1.1, y:  1.2 },
        { x: -1.1, y:  2.9 },
        { x: -4.8, y:  2.9 }
      ]
    },
    'star-die': {
      name: 'Star / multi-corner die cavity',
      defaultR: 0.90,
      polygon: (function () {
        var pts = [];
        var rOut = 4.75, rIn = 2.35;
        for (var i = 0; i < 10; i++) {
          var a = -Math.PI / 2 + i * Math.PI / 5;
          var rad = (i % 2 === 0) ? rOut : rIn;
          pts.push({
            x: Math.round(rad * Math.cos(a) * 100) / 100,
            y: Math.round(rad * Math.sin(a) * 100) / 100
          });
        }
        return pts;
      })()
    },
    'notched-mold': {
      name: 'Asymmetric notched mold pocket',
      defaultR: 0.95,
      polygon: [
        { x: -4.6, y: -3.8 },
        { x: 4.6, y: -3.8 },
        { x: 4.6, y: 1.2 },
        { x: 2.6, y: 3.9 },
        { x: 0.5, y: 3.9 },
        { x: 0.9, y: 1.0 },
        { x: -0.8, y: 0.3 },
        { x: -1.6, y: 4.1 },
        { x: -4.6, y: 3.2 }
      ]
    }
  };

  global.ConvexCurvaturePocket = {
    PRESETS: PRESETS,
    solve: solve,
    computeMaxBoundedCurvatureSubset: computeMaxBoundedCurvatureSubset,
    computeInnerOffset: computeInnerOffset,
    sampleCurviLoop: sampleCurviLoop,
    evalLoopAtS: evalLoopAtS,
    clonePoly: clonePoly,
    ensureCCW: ensureCCW,
    isSimplePolygon: isSimplePolygon,
    signedAreaPoly: signedAreaPoly,
    perimeterPoly: perimeterPoly,
    pointInPolygon: pointInPolygon,
    pointInCurviPoly: pointInCurviPoly,
    distToPolygonBoundary: distToPolygonBoundary,
    curviArea: curviArea,
    curviPerimeter: curviPerimeter,
    arcPointAt: arcPointAt,
    arcTangentAt: arcTangentAt,
    turnAngle: turnAngle
  };
})(typeof window !== 'undefined' ? window : globalThis);
