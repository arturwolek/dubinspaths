// Wind-aware non-convex polygon survey coverage with exact trochoidal turns
// and bottom-up dynamic programming cell recombination.
// Clean-room implementation based on:
// M. Coombes, T. Fletcher, W.-H. Chen, and C. Liu, "Optimal Polygon Decomposition
// for UAV Survey Coverage Path Planning in Wind," Sensors, vol. 18, no. 7, 2132, 2018.
// Exact BSB trochoids follow L. Techy and C. A. Woolsey, JGCD, 2009.

(function (global) {
  'use strict';

  var TAU = 2 * Math.PI;
  var DEG2RAD = Math.PI / 180;
  var RAD2DEG = 180 / Math.PI;
  var EPS = 1e-9;

  var DEFAULT_VA = 10.0; // m/s (Coombes et al., 2018, Sec. 6.1)

  var PRESETS = {
    'l-field': {
      name: 'L-shaped agricultural field',
      desc: 'Wide horizontal base with a northern wing; zero-wind MSA sweeps horizontally while an East wind favors vertical crosswind passes.',
      defaultWindRatio: 0.50,
      defaultWindDirDeg: 0,
      defaultR: 15,
      defaultSwath: 38,
      polygon: [
        { x: -210, y: -145 },
        { x: 210, y: -145 },
        { x: 210, y: -15 },
        { x: -45, y: -15 },
        { x: -45, y: 165 },
        { x: -210, y: 165 }
      ]
    },
    'notched-orchard': {
      name: 'Concave orchard with notch',
      desc: 'Broad survey parcel with a deep northern indentation where optional external cells can bridge short gaps.',
      defaultWindRatio: 0.50,
      defaultWindDirDeg: 0,
      defaultR: 15,
      defaultSwath: 38,
      polygon: [
        { x: -215, y: -135 },
        { x: 205, y: -145 },
        { x: 220, y: 115 },
        { x: 65, y: 145 },
        { x: 5, y: -15 },
        { x: -65, y: 140 },
        { x: -205, y: 115 }
      ]
    },
    'u-bay': {
      name: 'U-shaped coastal cove',
      desc: 'Two headlands framing a central bay; illustrates multi-cell decomposition and transit routing across a concave inlet.',
      defaultWindRatio: 0.50,
      defaultWindDirDeg: 0,
      defaultR: 15,
      defaultSwath: 38,
      polygon: [
        { x: -210, y: -150 },
        { x: 210, y: -150 },
        { x: 210, y: 155 },
        { x: 85, y: 155 },
        { x: 85, y: -25 },
        { x: -85, y: -25 },
        { x: -85, y: 155 },
        { x: -210, y: 155 }
      ]
    },
    'multi-reflex': {
      name: 'Multi-reflex survey field',
      desc: 'Irregular parcel with two opposite reflex vertices, similar to non-convex arable fields.',
      defaultWindRatio: 0.50,
      defaultWindDirDeg: 25,
      defaultR: 15,
      defaultSwath: 38,
      polygon: [
        { x: -215, y: -105 },
        { x: -20, y: -155 },
        { x: 30, y: -55 },
        { x: 215, y: -115 },
        { x: 200, y: 95 },
        { x: 45, y: 155 },
        { x: -20, y: 55 },
        { x: -195, y: 135 }
      ]
    }
  };

  function mod2pi(a) {
    var m = ((a % TAU) + TAU) % TAU;
    return TAU - m < 1e-12 ? 0 : m;
  }

  function wrapAngle(a) {
    var m = mod2pi(a + Math.PI) - Math.PI;
    return m;
  }

  function modPi(a) {
    var m = ((a % Math.PI) + Math.PI) % Math.PI;
    return Math.PI - m < 1e-12 ? 0 : m;
  }

  function clamp(v, lo, hi) {
    return v < lo ? lo : (v > hi ? hi : v);
  }

  function clonePoly(poly) {
    var out = [];
    for (var i = 0; i < poly.length; i++) {
      out.push({ x: poly[i].x, y: poly[i].y });
    }
    return out;
  }

  function signedArea(poly) {
    var n = poly.length;
    if (n < 3) return 0;
    var sum = 0;
    for (var i = 0; i < n; i++) {
      var a = poly[i];
      var b = poly[(i + 1) % n];
      sum += a.x * b.y - b.x * a.y;
    }
    return 0.5 * sum;
  }

  function ensureCCW(poly) {
    var copy = clonePoly(poly);
    if (signedArea(copy) < 0) copy.reverse();
    return copy;
  }

  function cross2(a, b, c) {
    return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
  }

  function segmentsIntersectProperOrTouch(a, b, c, d) {
    var c1 = cross2(a, b, c);
    var c2 = cross2(a, b, d);
    var c3 = cross2(c, d, a);
    var c4 = cross2(c, d, b);
    if (((c1 > 1e-8 && c2 < -1e-8) || (c1 < -1e-8 && c2 > 1e-8)) &&
        ((c3 > 1e-8 && c4 < -1e-8) || (c3 < -1e-8 && c4 > 1e-8))) {
      return true;
    }
    function onSeg(p, q, r) {
      return r.x >= Math.min(p.x, q.x) - 1e-7 && r.x <= Math.max(p.x, q.x) + 1e-7 &&
             r.y >= Math.min(p.y, q.y) - 1e-7 && r.y <= Math.max(p.y, q.y) + 1e-7;
    }
    if (Math.abs(c1) <= 1e-8 && onSeg(a, b, c)) return true;
    if (Math.abs(c2) <= 1e-8 && onSeg(a, b, d)) return true;
    if (Math.abs(c3) <= 1e-8 && onSeg(c, d, a)) return true;
    if (Math.abs(c4) <= 1e-8 && onSeg(c, d, b)) return true;
    return false;
  }

  function isSimplePolygon(poly) {
    var n = poly.length;
    if (n < 3) return false;
    if (Math.abs(signedArea(poly)) < 250) return false;
    for (var i = 0; i < n; i++) {
      var a = poly[i];
      var b = poly[(i + 1) % n];
      if (Math.hypot(b.x - a.x, b.y - a.y) < 8) return false;
      for (var j = i + 2; j < n; j++) {
        if (i === 0 && j === n - 1) continue;
        var c = poly[j];
        var d = poly[(j + 1) % n];
        if (segmentsIntersectProperOrTouch(a, b, c, d)) return false;
      }
    }
    return true;
  }

  function convexHull(poly) {
    var pts = clonePoly(poly).sort(function (a, b) {
      return a.x !== b.x ? a.x - b.x : a.y - b.y;
    });
    if (pts.length <= 2) return pts;
    var lower = [];
    for (var i = 0; i < pts.length; i++) {
      while (lower.length >= 2 && cross2(lower[lower.length - 2], lower[lower.length - 1], pts[i]) <= 1e-9) {
        lower.pop();
      }
      lower.push(pts[i]);
    }
    var upper = [];
    for (var j = pts.length - 1; j >= 0; j--) {
      while (upper.length >= 2 && cross2(upper[upper.length - 2], upper[upper.length - 1], pts[j]) <= 1e-9) {
        upper.pop();
      }
      upper.push(pts[j]);
    }
    upper.pop();
    lower.pop();
    return lower.concat(upper);
  }

  function rotatePoint(pt, cosA, sinA) {
    return {
      x: pt.x * cosA - pt.y * sinA,
      y: pt.x * sinA + pt.y * cosA
    };
  }

  function rotatePoly(poly, angle) {
    var c = Math.cos(angle);
    var s = Math.sin(angle);
    var out = [];
    for (var i = 0; i < poly.length; i++) {
      out.push(rotatePoint(poly[i], c, s));
    }
    return out;
  }

  function isConvexCCW(poly) {
    var n = poly.length;
    if (n < 3) return false;
    for (var i = 0; i < n; i++) {
      var a = poly[i];
      var b = poly[(i + 1) % n];
      var c = poly[(i + 2) % n];
      if (cross2(a, b, c) < -1e-5) return false;
    }
    return signedArea(poly) > 1e-4;
  }

  function simplifyPolygon(pts) {
    var dedup = [];
    for (var i = 0; i < pts.length; i++) {
      var cur = pts[i];
      if (!dedup.length || Math.hypot(cur.x - dedup[dedup.length - 1].x, cur.y - dedup[dedup.length - 1].y) > 1e-5) {
        dedup.push(cur);
      }
    }
    if (dedup.length > 1 && Math.hypot(dedup[0].x - dedup[dedup.length - 1].x, dedup[0].y - dedup[dedup.length - 1].y) <= 1e-5) {
      dedup.pop();
    }
    var clean = [];
    var n = dedup.length;
    if (n < 3) return dedup;
    for (var j = 0; j < n; j++) {
      var prev = dedup[(j - 1 + n) % n];
      var p = dedup[j];
      var next = dedup[(j + 1) % n];
      var d1 = Math.hypot(p.x - prev.x, p.y - prev.y);
      var d2 = Math.hypot(next.x - p.x, next.y - p.y);
      if (d1 < 1e-6 || d2 < 1e-6) continue;
      var cr = Math.abs(cross2(prev, p, next)) / (d1 * d2);
      if (cr > 1e-6) clean.push(p);
    }
    return clean;
  }

  // Wind triangle along straight ground track with desired course angle `course`.
  // Ground velocity: vg * (cos course, sin course) = va * (cos heading, sin heading) + (wx, wy).
  function crabAndGroundSpeed(course, va, wx, wy) {
    var w = Math.hypot(wx, wy);
    var psiW = w > 1e-12 ? Math.atan2(wy, wx) : 0;
    var sinBeta = (w / va) * Math.sin(psiW - course);
    sinBeta = clamp(sinBeta, -0.999999, 0.999999);
    var beta = Math.asin(sinBeta);
    var heading = wrapAngle(course - beta);
    var vg = va * Math.cos(beta) + w * Math.cos(psiW - course);
    return {
      course: wrapAngle(course),
      crab: beta,
      heading: heading,
      vg: vg
    };
  }

  // Exact air-relative Dubins candidate lengths for LSR and RSL (Shkel & Lumelsky 2001).
  function dubinsOppositeWord(word, p0, p1Air, R) {
    var dx = p1Air.x - p0.x;
    var dy = p1Air.y - p0.y;
    var D = Math.hypot(dx, dy) / R;
    var theta = Math.atan2(dy, dx);
    var alpha = mod2pi(p0.psi - theta);
    var beta = mod2pi(p1Air.psi - theta);
    var sa = Math.sin(alpha), ca = Math.cos(alpha);
    var sb = Math.sin(beta), cb = Math.cos(beta);
    var cab = Math.cos(alpha - beta);
    if (word === 'LSR') {
      var pSq = -2 + D * D + 2 * cab + 2 * D * (sa + sb);
      if (pSq < -1e-12) return null;
      var p = Math.sqrt(Math.max(0, pSq));
      var tmp2 = Math.atan2(-ca - cb, D + sa + sb) - Math.atan2(-2, p);
      var t = mod2pi(-alpha + tmp2);
      var q = mod2pi(-mod2pi(beta) + tmp2);
      return { t: t, p: p, q: q, L: (t + p + q) * R };
    }
    var pSq2 = D * D - 2 + 2 * cab - 2 * D * (sa + sb);
    if (pSq2 < -1e-12) return null;
    var p2 = Math.sqrt(Math.max(0, pSq2));
    var tmp2b = Math.atan2(ca + cb, D - sa - sb) - Math.atan2(2, p2);
    var t2 = mod2pi(alpha - tmp2b);
    var q2 = mod2pi(beta - tmp2b);
    return { t: t2, p: p2, q: q2, L: (t2 + p2 + q2) * R };
  }

  // Forward-propagate an exact BSB trochoid to verify endpoint accuracy or sample states.
  function evalTrochoid(turn, tau, va, R, wx, wy) {
    var t = clamp(tau, 0, turn.T);
    var omega = va / R;
    var x = turn.p0.x;
    var y = turn.p0.y;
    var psi = turn.p0.psi;
    var kappaA = 0;

    if (t <= turn.t1 + 1e-12) {
      var dt1 = Math.min(t, turn.t1);
      var d1 = turn.d1;
      var psi1 = psi + d1 * omega * dt1;
      x += d1 * R * (Math.sin(psi1) - Math.sin(psi)) + wx * dt1;
      y += d1 * R * (-Math.cos(psi1) + Math.cos(psi)) + wy * dt1;
      psi = psi1;
      kappaA = turn.t1 > 1e-12 ? d1 / R : 0;
    } else if (t <= turn.t1 + turn.tS + 1e-12) {
      var d1a = turn.d1;
      var psi1a = psi + d1a * omega * turn.t1;
      x += d1a * R * (Math.sin(psi1a) - Math.sin(psi)) + wx * turn.t1;
      y += d1a * R * (-Math.cos(psi1a) + Math.cos(psi)) + wy * turn.t1;
      var dtS = Math.min(t - turn.t1, turn.tS);
      x += (va * Math.cos(psi1a) + wx) * dtS;
      y += (va * Math.sin(psi1a) + wy) * dtS;
      psi = psi1a;
      kappaA = 0;
    } else {
      var d1b = turn.d1;
      var psi1b = psi + d1b * omega * turn.t1;
      x += d1b * R * (Math.sin(psi1b) - Math.sin(psi)) + wx * turn.t1;
      y += d1b * R * (-Math.cos(psi1b) + Math.cos(psi)) + wy * turn.t1;
      x += (va * Math.cos(psi1b) + wx) * turn.tS;
      y += (va * Math.sin(psi1b) + wy) * turn.tS;
      var dt2 = Math.min(t - turn.t1 - turn.tS, turn.t2);
      var d2 = turn.d2;
      var psi2 = psi1b + d2 * omega * dt2;
      x += d2 * R * (Math.sin(psi2) - Math.sin(psi1b)) + wx * dt2;
      y += d2 * R * (-Math.cos(psi2) + Math.cos(psi1b)) + wy * dt2;
      psi = psi2;
      kappaA = turn.t2 > 1e-12 ? d2 / R : 0;
    }

    var vgx = va * Math.cos(psi) + wx;
    var vgy = va * Math.sin(psi) + wy;
    return {
      x: x,
      y: y,
      heading: wrapAngle(psi),
      course: Math.atan2(vgy, vgx),
      kappaA: kappaA,
      vg: Math.hypot(vgx, vgy)
    };
  }

  function verifyTrochoid(cand, va, R, wx, wy) {
    var end = evalTrochoid(cand, cand.T, va, R, wx, wy);
    var posErr = Math.hypot(end.x - cand.p1.x, end.y - cand.p1.y);
    var headingErr = Math.abs(wrapAngle(end.heading - cand.p1.psi));
    cand.posErr = posErr;
    cand.headingErr = headingErr;
    return posErr < 1e-5 && headingErr < 1e-5;
  }

  // Exact analytical closed-form solver for same-side trochoids (LSL and RSR).
  // Uses exact quadratic for the straight-segment duration tS in the air-relative frame.
  function solveSameSideTrochoid(p0, p1, d, va, R, wx, wy) {
    var omega = va / R;
    var word = d > 0 ? 'LSL' : 'RSR';
    var w2 = wx * wx + wy * wy;
    var denom = va * va - w2;
    if (denom <= 1e-12) return null;

    var c1x = p0.x - d * R * Math.sin(p0.psi);
    var c1y = p0.y + d * R * Math.cos(p0.psi);
    var c2x = p1.x - d * R * Math.sin(p1.psi);
    var c2y = p1.y + d * R * Math.cos(p1.psi);

    var dPsi0 = mod2pi(d * (p1.psi - p0.psi));
    var best = null;

    for (var k = 0; k <= 1; k++) {
      var dPsi = dPsi0 + k * TAU;
      var tTurn = dPsi / omega;
      var u0x = c2x - c1x - wx * tTurn;
      var u0y = c2y - c1y - wy * tTurn;
      var u0Sq = u0x * u0x + u0y * u0y;
      var uDotW = u0x * wx + u0y * wy;
      var disc = uDotW * uDotW + denom * u0Sq;
      var tS = (-uDotW + Math.sqrt(Math.max(0, disc))) / denom;
      if (tS < 0) tS = 0;

      var phi1, phi2, psiM;
      if (tS < 1e-11 && u0Sq < 1e-14) {
        psiM = p0.psi;
        phi1 = dPsi;
        phi2 = 0;
      } else {
        var airX = u0x - wx * tS;
        var airY = u0y - wy * tS;
        psiM = Math.atan2(airY, airX);
        phi1 = mod2pi(d * (psiM - p0.psi));
        phi2 = mod2pi(d * (p1.psi - psiM));
        if (Math.abs((phi1 + phi2) - dPsi) > 1e-6) {
          // Handle exact 2*pi boundary when k=1 and phi1+phi2 wrapped to 0
          if (k === 1 && Math.abs((phi1 + phi2) - dPsi0) < 1e-6) {
            phi1 += TAU;
          } else {
            continue;
          }
        }
      }

      var cand = {
        word: word,
        d1: d,
        d2: d,
        t1: phi1 / omega,
        tS: tS,
        t2: phi2 / omega,
        T: (phi1 + phi2) / omega + tS,
        p0: { x: p0.x, y: p0.y, psi: p0.psi },
        p1: { x: p1.x, y: p1.y, psi: p1.psi }
      };
      if (verifyTrochoid(cand, va, R, wx, wy)) {
        if (!best || cand.T < best.T) best = cand;
      }
    }
    return best;
  }

  // Exact moving-target 1D root finder for opposite-side trochoids (LSR and RSL).
  function solveOppositeTrochoid(p0, p1, word, va, R, wx, wy, tUpper, fast) {
    var d1 = word === 'LSR' ? 1 : -1;
    var d2 = -d1;
    var w = Math.hypot(wx, wy);
    var dist = Math.hypot(p1.x - p0.x, p1.y - p0.y);
    var tMin = Math.max(0, dist / (va + w) - 1e-6);
    var tMax = tUpper;
    if (!(tMax > tMin + 1e-7)) return null;

    var omega = va / R;
    var evalF = function (T) {
      var p1Air = { x: p1.x - wx * T, y: p1.y - wy * T, psi: p1.psi };
      var res = dubinsOppositeWord(word, p0, p1Air, R);
      if (!res) return null;
      return { f: res.L - va * T, res: res };
    };

    var N = fast ? 8 : 16;
    var maxIt = fast ? 24 : 42;
    var dt = (tMax - tMin) / N;
    var prevT = tMin;
    var prevVal = evalF(prevT);
    var best = null;

    for (var i = 1; i <= N; i++) {
      var curT = tMin + i * dt;
      var curVal = evalF(curT);
      if (prevVal && curVal) {
        var jump = Math.abs(curVal.res.L - prevVal.res.L);
        if (jump < Math.PI * R && ((prevVal.f <= 0 && curVal.f >= 0) || (prevVal.f >= 0 && curVal.f <= 0))) {
          var a = prevT, fa = prevVal.f;
          var b = curT, fb = curVal.f;
          var ok = true;
          for (var it = 0; it < maxIt; it++) {
            var mid = 0.5 * (a + b);
            var mv = evalF(mid);
            if (!mv) { ok = false; break; }
            if (Math.abs(mv.f) < 1e-11 || (b - a) < 1e-11) {
              a = b = mid;
              break;
            }
            if ((fa <= 0 && mv.f <= 0) || (fa >= 0 && mv.f >= 0)) {
              a = mid; fa = mv.f;
            } else {
              b = mid; fb = mv.f;
            }
          }
          if (ok) {
            var tStar = 0.5 * (a + b);
            var fin = evalF(tStar);
            if (fin && Math.abs(fin.f) < 1e-5) {
              var cand = {
                word: word,
                d1: d1,
                d2: d2,
                t1: fin.res.t / omega,
                tS: (fin.res.p * R) / va,
                t2: fin.res.q / omega,
                T: tStar,
                p0: { x: p0.x, y: p0.y, psi: p0.psi },
                p1: { x: p1.x, y: p1.y, psi: p1.psi }
              };
              if (verifyTrochoid(cand, va, R, wx, wy)) {
                if (!best || cand.T < best.T) best = cand;
              }
            }
          }
        }
      }
      prevT = curT;
      prevVal = curVal;
    }
    return best;
  }

  // Shortest exact BSB trochoid across LSL, RSR (analytical) and LSR, RSL (root-finding).
  function solveTrochoidBSB(p0, p1, va, R, wx, wy, checkOpposite) {
    var best = solveSameSideTrochoid(p0, p1, 1, va, R, wx, wy);
    var rsr = solveSameSideTrochoid(p0, p1, -1, va, R, wx, wy);
    if (rsr && (!best || rsr.T < best.T)) best = rsr;

    if (checkOpposite !== false && best) {
      var fast = (checkOpposite === 'fast');
      var lsr = solveOppositeTrochoid(p0, p1, 'LSR', va, R, wx, wy, best.T, fast);
      if (lsr && lsr.T < best.T) best = lsr;
      var rsl = solveOppositeTrochoid(p0, p1, 'RSL', va, R, wx, wy, best.T, fast);
      if (rsl && rsl.T < best.T) best = rsl;
    }
    return best;
  }

  // Intersect a horizontal line y = y0 with a simple polygon, returning sorted pairs [xL, xR].
  function horizontalIntervals(poly, y0) {
    var n = poly.length;
    var xs = [];
    for (var i = 0; i < n; i++) {
      var a = poly[i];
      var b = poly[(i + 1) % n];
      if ((a.y <= y0 && b.y > y0) || (b.y <= y0 && a.y > y0)) {
        var t = (y0 - a.y) / (b.y - a.y);
        xs.push(a.x + t * (b.x - a.x));
      }
    }
    xs.sort(function (u, v) { return u - v; });
    var pairs = [];
    for (var k = 0; k + 1 < xs.length; k += 2) {
      if (xs[k + 1] - xs[k] > 1e-6) {
        pairs.push([xs[k], xs[k + 1]]);
      }
    }
    return pairs;
  }

  // Find edges of polygon spanning slab [y0, y1] and return sorted trapezoids.
  function slabTrapezoids(poly, y0, y1) {
    var yMid = 0.5 * (y0 + y1);
    var n = poly.length;
    var hits = [];
    for (var i = 0; i < n; i++) {
      var a = poly[i];
      var b = poly[(i + 1) % n];
      if ((a.y <= yMid && b.y > yMid) || (b.y <= yMid && a.y > yMid)) {
        var dy = b.y - a.y;
        var xBot = a.x + ((y0 - a.y) / dy) * (b.x - a.x);
        var xTop = a.x + ((y1 - a.y) / dy) * (b.x - a.x);
        var xMid = 0.5 * (xBot + xTop);
        hits.push({ xMid: xMid, xBot: xBot, xTop: xTop });
      }
    }
    hits.sort(function (p, q) { return p.xMid - q.xMid; });
    var traps = [];
    for (var k = 0; k + 1 < hits.length; k += 2) {
      var L = hits[k];
      var R = hits[k + 1];
      if ((R.xBot - L.xBot) + (R.xTop - L.xTop) > 1e-4) {
        traps.push({
          xBotL: L.xBot,
          xBotR: R.xBot,
          xTopL: L.xTop,
          xTopR: R.xTop
        });
      }
    }
    return traps;
  }

  // Trapezoidal decomposition of polygon P and optional external cells (ConvHull(P) \ P)
  // in the sweep frame rotated by -thetaS (so sweep tracks are horizontal lines y = const).
  function decomposeInSweepFrame(polyCCW, thetaS) {
    var Pr = rotatePoly(polyCCW, -thetaS);
    var hull = convexHull(Pr);

    var ysRaw = [];
    for (var i = 0; i < Pr.length; i++) ysRaw.push(Pr[i].y);
    ysRaw.sort(function (a, b) { return a - b; });
    var ys = [];
    for (var j = 0; j < ysRaw.length; j++) {
      if (!ys.length || ysRaw[j] - ys[ys.length - 1] > 1e-4) ys.push(ysRaw[j]);
    }

    var slabs = [];
    var intCount = 0;
    var extCount = 0;

    for (var s = 0; s + 1 < ys.length; s++) {
      var y0 = ys[s];
      var y1 = ys[s + 1];
      if (y1 - y0 < 1e-3) continue;

      var hullTraps = slabTrapezoids(hull, y0, y1);
      if (!hullTraps.length) continue;
      var hT = hullTraps[0];
      var intTraps = slabTrapezoids(Pr, y0, y1);
      if (!intTraps.length) continue;

      var rowCells = [];
      var curBotL = hT.xBotL;
      var curTopL = hT.xTopL;

      for (var m = 0; m < intTraps.length; m++) {
        var it = intTraps[m];
        // Optional external gap before this internal trapezoid
        if ((it.xBotL - curBotL) + (it.xTopL - curTopL) > 1e-3) {
          rowCells.push({
            id: -1,
            isExternal: true,
            extIndex: extCount++,
            slab: slabs.length,
            y0: y0,
            y1: y1,
            xBotL: curBotL,
            xBotR: it.xBotL,
            xTopL: curTopL,
            xTopR: it.xTopL
          });
        }
        rowCells.push({
          id: intCount++,
          isExternal: false,
          extIndex: -1,
          slab: slabs.length,
          y0: y0,
          y1: y1,
          xBotL: it.xBotL,
          xBotR: it.xBotR,
          xTopL: it.xTopL,
          xTopR: it.xTopR
        });
        curBotL = it.xBotR;
        curTopL = it.xTopR;
      }

      // Optional external gap after last internal trapezoid
      if ((hT.xBotR - curBotL) + (hT.xTopR - curTopL) > 1e-3) {
        rowCells.push({
          id: -1,
          isExternal: true,
          extIndex: extCount++,
          slab: slabs.length,
          y0: y0,
          y1: y1,
          xBotL: curBotL,
          xBotR: hT.xBotR,
          xTopL: curTopL,
          xTopR: hT.xTopR
        });
      }

      slabs.push({
        y0: y0,
        y1: y1,
        cells: rowCells
      });
    }

    return {
      Pr: Pr,
      hull: hull,
      slabs: slabs,
      intCount: intCount,
      extCount: extCount
    };
  }

  // Build exact CCW boundary polygon in sweep frame from a contiguous chain of slab spans.
  function buildSuperCellPoly(spans) {
    var rightPts = [];
    var leftPts = [];
    for (var i = 0; i < spans.length; i++) {
      var sp = spans[i];
      rightPts.push({ x: sp.xBotR, y: sp.y0 });
      rightPts.push({ x: sp.xTopR, y: sp.y1 });
    }
    for (var j = spans.length - 1; j >= 0; j--) {
      var sp2 = spans[j];
      leftPts.push({ x: sp2.xTopL, y: sp2.y1 });
      leftPts.push({ x: sp2.xBotL, y: sp2.y0 });
    }
    return simplifyPolygon(rightPts.concat(leftPts));
  }

  // Bottom-up enumeration of all valid convex super-cells (Coombes et al., Sec. 4).
  // When allowExternal is false, only internal atomic trapezoids are allowed (MSA baseline).
  function enumerateConvexSuperCells(decomp, allowExternal) {
    var slabs = decomp.slabs;
    var nSlabs = slabs.length;

    // Precompute contiguous horizontal spans in each slab.
    var slabSpans = [];
    for (var s = 0; s < nSlabs; s++) {
      var cells = slabs[s].cells;
      var spans = [];
      for (var i = 0; i < cells.length; i++) {
        if (!allowExternal && cells[i].isExternal) continue;
        var intMask = 0;
        var extCount = 0;
        for (var j = i; j < cells.length; j++) {
          if (!allowExternal && cells[j].isExternal) break;
          if (cells[j].isExternal) extCount++;
          else intMask |= (1 << cells[j].id);
          spans.push({
            slab: s,
            y0: slabs[s].y0,
            y1: slabs[s].y1,
            xBotL: cells[i].xBotL,
            xBotR: cells[j].xBotR,
            xTopL: cells[i].xTopL,
            xTopR: cells[j].xTopR,
            intMask: intMask,
            extCount: extCount
          });
        }
      }
      slabSpans.push(spans);
    }

    var superCells = [];

    function extend(chain, intMask, extCount) {
      var poly = buildSuperCellPoly(chain);
      if (!isConvexCCW(poly)) return;

      if (intMask !== 0) {
        var first = chain[0];
        var last = chain[chain.length - 1];
        superCells.push({
          intMask: intMask,
          extCount: extCount,
          yMin: first.y0,
          yMax: last.y1,
          altitude: last.y1 - first.y0,
          polySweep: poly,
          area: signedArea(poly)
        });
      }

      var nextSlab = chain[chain.length - 1].slab + 1;
      if (nextSlab >= nSlabs) return;
      var prev = chain[chain.length - 1];
      var nextList = slabSpans[nextSlab];
      for (var k = 0; k < nextList.length; k++) {
        var cand = nextList[k];
        if (Math.abs(cand.xBotL - prev.xTopL) <= 1e-2 && Math.abs(cand.xBotR - prev.xTopR) <= 1e-2) {
          chain.push(cand);
          extend(chain, intMask | cand.intMask, extCount + cand.extCount);
          chain.pop();
        }
      }
    }

    for (var s0 = 0; s0 < nSlabs; s0++) {
      var list0 = slabSpans[s0];
      for (var a = 0; a < list0.length; a++) {
        extend([list0[a]], list0[a].intMask, list0[a].extCount);
      }
    }

    return superCells;
  }

  // Evaluate all 4 corner traversals of a single convex super-cell at sweep angle thetaS.
  function evaluateCellSweep(cell, thetaS, swath, va, R, wx, wy, checkOpposite) {
    var H = cell.yMax - cell.yMin;
    var nTracks = Math.max(1, Math.ceil(H / swath - 1e-9));
    var spacing = H / nTracks;

    var cosT = Math.cos(thetaS);
    var sinT = Math.sin(thetaS);
    var outKin = crabAndGroundSpeed(thetaS, va, wx, wy);
    var retKin = crabAndGroundSpeed(thetaS + Math.PI, va, wx, wy);

    var rawTracks = [];
    for (var i = 0; i < nTracks; i++) {
      var yVal = cell.yMin + (i + 0.5) * spacing;
      var ivs = horizontalIntervals(cell.polySweep, yVal);
      if (!ivs.length) continue;
      var uL = ivs[0][0];
      var uR = ivs[ivs.length - 1][1];
      var pL = rotatePoint({ x: uL, y: yVal }, cosT, sinT);
      var pR = rotatePoint({ x: uR, y: yVal }, cosT, sinT);
      var len = Math.max(0, uR - uL);
      rawTracks.push({ pL: pL, pR: pR, len: len, ySweep: yVal });
    }
    if (!rawTracks.length) {
      var yc = 0.5 * (cell.yMin + cell.yMax);
      var xc = 0;
      for (var vi = 0; vi < cell.polySweep.length; vi++) xc += cell.polySweep[vi].x;
      xc /= cell.polySweep.length;
      var pc = rotatePoint({ x: xc, y: yc }, cosT, sinT);
      rawTracks.push({ pL: pc, pR: pc, len: 0, ySweep: yc });
    }

    var corners = [];
    var minCornerTime = Infinity;

    for (var cIdx = 0; cIdx < 4; cIdx++) {
      var startTop = (cIdx >= 2);
      var firstRev = (cIdx % 2 === 1);
      var ordered = [];
      var tSweep = 0;
      var tTurn = 0;
      var turns = [];

      for (var k = 0; k < rawTracks.length; k++) {
        var tr = rawTracks[startTop ? (rawTracks.length - 1 - k) : k];
        var isRev = firstRev ? (k % 2 === 0) : (k % 2 === 1);
        var kin = isRev ? retKin : outKin;
        var pStart = isRev ? tr.pR : tr.pL;
        var pEnd = isRev ? tr.pL : tr.pR;
        var dtLeg = tr.len / kin.vg;
        tSweep += dtLeg;
        ordered.push({
          start: pStart,
          end: pEnd,
          len: tr.len,
          dt: dtLeg,
          course: kin.course,
          heading: kin.heading,
          crab: kin.crab,
          vg: kin.vg,
          legType: isRev ? 'sweep_ret' : 'sweep_out'
        });
      }

      for (var m = 0; m + 1 < ordered.length; m++) {
        var aSeg = ordered[m];
        var bSeg = ordered[m + 1];
        var q0 = { x: aSeg.end.x, y: aSeg.end.y, psi: aSeg.heading };
        var q1 = { x: bSeg.start.x, y: bSeg.start.y, psi: bSeg.heading };
        var turn = solveTrochoidBSB(q0, q1, va, R, wx, wy, checkOpposite);
        turns.push(turn);
        tTurn += turn ? turn.T : 1e6;
      }

      var firstSeg = ordered[0];
      var lastSeg = ordered[ordered.length - 1];
      var tTotal = tSweep + tTurn;
      if (tTotal < minCornerTime) minCornerTime = tTotal;

      corners.push({
        cornerIdx: cIdx,
        tSweep: tSweep,
        tTurn: tTurn,
        tTotal: tTotal,
        tracks: ordered,
        turns: turns,
        entryPose: { x: firstSeg.start.x, y: firstSeg.start.y, psi: firstSeg.heading },
        exitPose: { x: lastSeg.end.x, y: lastSeg.end.y, psi: lastSeg.heading }
      });
    }

    var polyWorld = rotatePoly(cell.polySweep, thetaS);
    return {
      intMask: cell.intMask,
      extCount: cell.extCount,
      altitude: cell.altitude,
      area: cell.area,
      nTracks: rawTracks.length,
      polySweep: cell.polySweep,
      polyWorld: polyWorld,
      corners: corners,
      minTime: minCornerTime
    };
  }

  // Exact bottom-up bitmask DP over internal atomic cells to find the minimum-cost
  // convex partition (Coombes et al., Sec. 4, Eq. 20-21).
  function dpRecombine(intCount, superCells, cellCostFn, splitPenalty) {
    if (intCount <= 0) return { cost: Infinity, cells: [] };

    // Index super-cells by lowest internal cell bit they contain for zero-duplicate lookup.
    var byFirstBit = [];
    for (var b = 0; b < intCount; b++) byFirstBit.push([]);
    for (var i = 0; i < superCells.length; i++) {
      var sc = superCells[i];
      var cost = cellCostFn(sc);
      if (!Number.isFinite(cost)) continue;
      for (var bit = 0; bit < intCount; bit++) {
        if (sc.intMask & (1 << bit)) {
          byFirstBit[bit].push({ sc: sc, cost: cost });
        }
      }
    }

    // Fallback to greedy if user drags polygon into > 14 internal trapezoids.
    if (intCount > 14) {
      var remaining = (1 << intCount) - 1;
      var chosen = [];
      var sumCost = 0;
      while (remaining !== 0) {
        var low = 0;
        while (((remaining >> low) & 1) === 0) low++;
        var bestEntry = null;
        var bestScore = Infinity;
        var listG = byFirstBit[low];
        for (var gi = 0; gi < listG.length; gi++) {
          var ent = listG[gi];
          if ((ent.sc.intMask & ~remaining) !== 0) continue;
          var bitsCovered = 0;
          var tmp = ent.sc.intMask;
          while (tmp) { bitsCovered += tmp & 1; tmp >>= 1; }
          var score = ent.cost / Math.max(1, bitsCovered);
          if (score < bestScore) {
            bestScore = score;
            bestEntry = ent;
          }
        }
        if (!bestEntry) return { cost: Infinity, cells: [] };
        chosen.push(bestEntry.sc);
        sumCost += bestEntry.cost + (chosen.length > 1 ? splitPenalty : 0);
        remaining ^= bestEntry.sc.intMask;
      }
      return { cost: sumCost, cells: chosen };
    }

    var fullMask = (1 << intCount) - 1;
    var memoCost = new Float64Array(fullMask + 1);
    var memoChoice = new Array(fullMask + 1);
    for (var m = 0; m <= fullMask; m++) memoCost[m] = -1;
    memoCost[0] = 0;

    function solveMask(mask) {
      if (mask === 0) return 0;
      if (memoCost[mask] >= 0) return memoCost[mask];

      // Pick lowest uncovered internal cell bit.
      var low = 0;
      while (((mask >> low) & 1) === 0) low++;

      var bestCost = Infinity;
      var bestCell = null;
      var cands = byFirstBit[low];
      for (var k = 0; k < cands.length; k++) {
        var entry = cands[k];
        var cm = entry.sc.intMask;
        if ((cm & ~mask) !== 0) continue;
        var nextMask = mask ^ cm;
        var sub = solveMask(nextMask);
        if (!Number.isFinite(sub)) continue;
        var total = entry.cost + sub + (nextMask !== 0 ? splitPenalty : 0);
        if (total < bestCost - 1e-9) {
          bestCost = total;
          bestCell = entry.sc;
        }
      }

      memoCost[mask] = bestCost;
      memoChoice[mask] = bestCell;
      return bestCost;
    }

    var optCost = solveMask(fullMask);
    if (!Number.isFinite(optCost)) return { cost: Infinity, cells: [] };

    var outCells = [];
    var cur = fullMask;
    while (cur !== 0) {
      var pick = memoChoice[cur];
      if (!pick) break;
      outCells.push(pick);
      cur ^= pick.intMask;
    }
    return { cost: optCost, cells: outCells };
  }

  // Exact multi-cell minimum-time traversal over all cell orders and 4-corner choices
  // (Coombes et al., Sec. 5), connecting cells by exact BSB trochoids.
  function routeCells(evalCells, thetaS, va, R, wx, wy, checkOpposite) {
    var m = evalCells.length;
    if (m === 0) return null;

    // Precompute exact inter-cell BSB transit times for all (i, ci) -> (j, cj).
    var transits = [];
    for (var i = 0; i < m; i++) {
      transits[i] = [];
      for (var ci = 0; ci < 4; ci++) {
        transits[i][ci] = [];
        for (var j = 0; j < m; j++) {
          transits[i][ci][j] = [null, null, null, null];
          if (i === j) continue;
          var qOut = evalCells[i].corners[ci].exitPose;
          for (var cj = 0; cj < 4; cj++) {
            var qIn = evalCells[j].corners[cj].entryPose;
            transits[i][ci][j][cj] = solveTrochoidBSB(qOut, qIn, va, R, wx, wy, checkOpposite);
          }
        }
      }
    }

    var order = [];

    if (m <= 8) {
      // Exact Held-Karp DP over (visitedMask, lastCell, lastCorner).
      var nStates = (1 << m) * m * 4;
      var dp = new Float64Array(nStates);
      var parCell = new Int8Array(nStates);
      var parCorner = new Int8Array(nStates);
      for (var s = 0; s < nStates; s++) {
        dp[s] = Infinity;
        parCell[s] = -1;
        parCorner[s] = -1;
      }

      var idxOf = function (mask, cell, corner) {
        return ((mask * m) + cell) * 4 + corner;
      };

      for (var c0 = 0; c0 < m; c0++) {
        var mask0 = 1 << c0;
        for (var k0 = 0; k0 < 4; k0++) {
          dp[idxOf(mask0, c0, k0)] = evalCells[c0].corners[k0].tTotal;
        }
      }

      var fullMask = (1 << m) - 1;
      for (var mask = 1; mask <= fullMask; mask++) {
        for (var last = 0; last < m; last++) {
          if (((mask >> last) & 1) === 0) continue;
          for (var lc = 0; lc < 4; lc++) {
            var curCost = dp[idxOf(mask, last, lc)];
            if (!Number.isFinite(curCost)) continue;
            for (var nxt = 0; nxt < m; nxt++) {
              if ((mask >> nxt) & 1) continue;
              var nMask = mask | (1 << nxt);
              for (var nc = 0; nc < 4; nc++) {
                var tr = transits[last][lc][nxt][nc];
                if (!tr) continue;
                var candCost = curCost + tr.T + evalCells[nxt].corners[nc].tTotal;
                var nIdx = idxOf(nMask, nxt, nc);
                if (candCost < dp[nIdx]) {
                  dp[nIdx] = candCost;
                  parCell[nIdx] = last;
                  parCorner[nIdx] = lc;
                }
              }
            }
          }
        }
      }

      var bestEndCost = Infinity;
      var bestLast = 0;
      var bestCorner = 0;
      for (var eCell = 0; eCell < m; eCell++) {
        for (var eCor = 0; eCor < 4; eCor++) {
          var v = dp[idxOf(fullMask, eCell, eCor)];
          if (v < bestEndCost) {
            bestEndCost = v;
            bestLast = eCell;
            bestCorner = eCor;
          }
        }
      }

      var curMask = fullMask;
      var curC = bestLast;
      var curK = bestCorner;
      while (curC >= 0) {
        order.push({ cellIdx: curC, cornerIdx: curK });
        var stIdx = idxOf(curMask, curC, curK);
        var pC = parCell[stIdx];
        var pK = parCorner[stIdx];
        curMask ^= (1 << curC);
        curC = pC;
        curK = pK;
      }
      order.reverse();
    } else {
      // Nearest-neighbor fallback for very large cell counts (> 8).
      var used = new Array(m);
      var curCell = 0;
      var curCor = 0;
      used[0] = true;
      order.push({ cellIdx: 0, cornerIdx: 0 });
      for (var step = 1; step < m; step++) {
        var bestN = -1, bestNC = 0, bestT = Infinity;
        for (var nj = 0; nj < m; nj++) {
          if (used[nj]) continue;
          for (var nk = 0; nk < 4; nk++) {
            var trN = transits[curCell][curCor][nj][nk];
            if (!trN) continue;
            var scN = trN.T + evalCells[nj].corners[nk].tTotal;
            if (scN < bestT) {
              bestT = scN;
              bestN = nj;
              bestNC = nk;
            }
          }
        }
        if (bestN < 0) break;
        used[bestN] = true;
        order.push({ cellIdx: bestN, cornerIdx: bestNC });
        curCell = bestN;
        curCor = bestNC;
      }
    }

    // Assemble ordered mission segments with exact timestamps and diagnostics.
    var segments = [];
    var tNow = 0;
    var sweepTime = 0;
    var turnTime = 0;
    var transitTime = 0;
    var numTracks = 0;
    var numTurns = 0;
    var numTransits = 0;
    var maxPosErr = 0;
    var maxHeadingErr = 0;
    var maxAbsKappaA = 0;
    var orderedCells = [];
    var externalUsed = 0;

    for (var oi = 0; oi < order.length; oi++) {
      var item = order[oi];
      var cellObj = evalCells[item.cellIdx];
      var corObj = cellObj.corners[item.cornerIdx];
      orderedCells.push({
        polyWorld: cellObj.polyWorld,
        extCount: cellObj.extCount,
        nTracks: cellObj.nTracks,
        altitude: cellObj.altitude,
        area: cellObj.area,
        cornerIdx: item.cornerIdx
      });
      if (cellObj.extCount > 0) externalUsed += cellObj.extCount;

      if (oi > 0) {
        var prevItem = order[oi - 1];
        var trSeg = transits[prevItem.cellIdx][prevItem.cornerIdx][item.cellIdx][item.cornerIdx];
        if (trSeg) {
          segments.push({
            kind: 'trochoid',
            legType: 'transit',
            tStart: tNow,
            tEnd: tNow + trSeg.T,
            dt: trSeg.T,
            turn: trSeg,
            cellOrderIdx: oi
          });
          tNow += trSeg.T;
          transitTime += trSeg.T;
          numTransits++;
          if (trSeg.posErr > maxPosErr) maxPosErr = trSeg.posErr;
          if (trSeg.headingErr > maxHeadingErr) maxHeadingErr = trSeg.headingErr;
          if (trSeg.t1 > 1e-12 || trSeg.t2 > 1e-12) maxAbsKappaA = Math.max(maxAbsKappaA, 1 / R);
        }
      }

      for (var ti = 0; ti < corObj.tracks.length; ti++) {
        var trk = corObj.tracks[ti];
        segments.push({
          kind: 'sweep',
          legType: trk.legType,
          tStart: tNow,
          tEnd: tNow + trk.dt,
          dt: trk.dt,
          start: trk.start,
          end: trk.end,
          len: trk.len,
          course: trk.course,
          heading: trk.heading,
          crab: trk.crab,
          vg: trk.vg,
          cellOrderIdx: oi
        });
        tNow += trk.dt;
        sweepTime += trk.dt;
        numTracks++;

        if (ti < corObj.turns.length && corObj.turns[ti]) {
          var turnSeg = corObj.turns[ti];
          segments.push({
            kind: 'trochoid',
            legType: 'turn',
            tStart: tNow,
            tEnd: tNow + turnSeg.T,
            dt: turnSeg.T,
            turn: turnSeg,
            cellOrderIdx: oi
          });
          tNow += turnSeg.T;
          turnTime += turnSeg.T;
          numTurns++;
          if (turnSeg.posErr > maxPosErr) maxPosErr = turnSeg.posErr;
          if (turnSeg.headingErr > maxHeadingErr) maxHeadingErr = turnSeg.headingErr;
          if (turnSeg.t1 > 1e-12 || turnSeg.t2 > 1e-12) maxAbsKappaA = Math.max(maxAbsKappaA, 1 / R);
        }
      }
    }

    return {
      thetaS: thetaS,
      thetaDeg: modPi(thetaS) * RAD2DEG,
      cells: orderedCells,
      segments: segments,
      totalTime: tNow,
      sweepTime: sweepTime,
      turnTime: turnTime,
      transitTime: transitTime,
      nonSweepTime: turnTime + transitTime,
      numCells: orderedCells.length,
      externalUsed: externalUsed,
      numTracks: numTracks,
      numTurns: numTurns,
      numTransits: numTransits,
      maxPosErr: maxPosErr,
      maxHeadingErr: maxHeadingErr,
      maxAbsKappaA: maxAbsKappaA
    };
  }

  // Solve optimal FTIW decomposition + routing for a single sweep angle thetaS.
  function solveAtAngleFTIW(polyCCW, thetaS, swath, va, R, wx, wy, allowExternal, checkOpposite) {
    var decomp = decomposeInSweepFrame(polyCCW, thetaS);
    if (!decomp.intCount) return null;

    var rawSuper = enumerateConvexSuperCells(decomp, allowExternal);
    var evalList = [];
    for (var i = 0; i < rawSuper.length; i++) {
      evalList.push(evaluateCellSweep(rawSuper[i], thetaS, swath, va, R, wx, wy, checkOpposite));
    }

    // Test multiple inter-cell split penalties so DP explores distinct cell
    // recombinations before evaluating exact trochoidal inter-cell transfers.
    var basePen = (Math.PI * R) / va;
    var pens = [0, 0.5 * basePen, basePen, 2 * basePen, 4 * basePen];
    var seenKeys = {};
    var plan = null;
    for (var pi = 0; pi < pens.length; pi++) {
      var dpRes = dpRecombine(decomp.intCount, evalList, function (sc) { return sc.minTime; }, pens[pi]);
      if (!dpRes.cells.length) continue;
      var masks = dpRes.cells.map(function (c) { return c.intMask; }).sort(function (a, b) { return a - b; });
      var key = masks.join(',');
      if (seenKeys[key]) continue;
      seenKeys[key] = true;
      var candP = routeCells(dpRes.cells, thetaS, va, R, wx, wy, checkOpposite);
      if (candP && (!plan || candP.totalTime < plan.totalTime)) plan = candP;
    }
    if (!plan) return null;

    // Always test the single convex-hull cell directly when allowExternal is true
    // (guaranteed valid coverage of P, even when reflex vertices lie inside conv(P)).
    if (allowExternal && decomp.hull && decomp.hull.length >= 3) {
      var fullMask = (1 << decomp.intCount) - 1;
      var hyMin = Infinity, hyMax = -Infinity;
      for (var hi = 0; hi < decomp.hull.length; hi++) {
        if (decomp.hull[hi].y < hyMin) hyMin = decomp.hull[hi].y;
        if (decomp.hull[hi].y > hyMax) hyMax = decomp.hull[hi].y;
      }
      var hullEval = evaluateCellSweep({
        intMask: fullMask,
        extCount: Math.max(1, decomp.extCount),
        yMin: hyMin,
        yMax: hyMax,
        altitude: hyMax - hyMin,
        polySweep: decomp.hull,
        area: signedArea(decomp.hull)
      }, thetaS, swath, va, R, wx, wy, checkOpposite);
      var hullPlan = routeCells([hullEval], thetaS, va, R, wx, wy, checkOpposite);
      if (hullPlan && hullPlan.totalTime < plan.totalTime) plan = hullPlan;
    }

    return plan;
  }

  // Solve zero-wind Minimum Sum of Altitudes (MSA, Huang 2001) decomposition at angle thetaS.
  function solveAtAngleMSA(polyCCW, thetaS) {
    var decomp = decomposeInSweepFrame(polyCCW, thetaS);
    if (!decomp.intCount) return null;
    var rawSuper = enumerateConvexSuperCells(decomp, false);
    // Minimize sum of cell altitudes (tiny tie-breaker for fewer cells).
    var dpRes = dpRecombine(decomp.intCount, rawSuper, function (sc) { return sc.altitude; }, 1e-3);
    if (!dpRes.cells.length) return null;
    var sumAlt = 0;
    for (var i = 0; i < dpRes.cells.length; i++) sumAlt += dpRes.cells[i].altitude;
    return {
      thetaS: thetaS,
      sumAltitude: sumAlt,
      rawCells: dpRes.cells
    };
  }

  // Evaluate exact vehicle state at mission time t in [0, plan.totalTime].
  function stateAtTime(plan, t, va, R, wx, wy) {
    if (!plan || !plan.segments || !plan.segments.length) return null;
    var segs = plan.segments;
    var tc = clamp(t, 0, plan.totalTime);
    var lo = 0;
    var hi = segs.length - 1;
    while (lo < hi) {
      var mid = (lo + hi) >> 1;
      if (segs[mid].tEnd < tc) lo = mid + 1;
      else hi = mid;
    }
    var seg = segs[lo];
    var tau = clamp(tc - seg.tStart, 0, seg.dt);
    if (seg.kind === 'sweep') {
      var frac = seg.dt > 1e-12 ? tau / seg.dt : 0;
      return {
        t: tc,
        x: seg.start.x + frac * (seg.end.x - seg.start.x),
        y: seg.start.y + frac * (seg.end.y - seg.start.y),
        heading: seg.heading,
        course: seg.course,
        crab: seg.crab,
        kappaA: 0,
        vg: seg.vg,
        legType: seg.legType
      };
    }
    var st = evalTrochoid(seg.turn, tau, va, R, wx, wy);
    return {
      t: tc,
      x: st.x,
      y: st.y,
      heading: st.heading,
      course: st.course,
      crab: wrapAngle(st.course - st.heading),
      kappaA: st.kappaA,
      vg: st.vg,
      legType: seg.legType
    };
  }

  // Sample entire trajectory into dense points for drawing or CSV export.
  function sampleTrajectory(plan, va, R, wx, wy, dtSweep, dtTurn) {
    if (!plan || !plan.segments) return [];
    var dSweep = dtSweep || 1.2;
    var dTurn = dtTurn || 0.25;
    var pts = [];
    for (var i = 0; i < plan.segments.length; i++) {
      var seg = plan.segments[i];
      var step = seg.kind === 'sweep' ? dSweep : dTurn;
      var n = Math.max(2, Math.ceil(seg.dt / step));
      for (var k = 0; k <= n; k++) {
        if (i > 0 && k === 0) continue;
        var tau = (seg.dt * k) / n;
        var t = seg.tStart + tau;
        if (seg.kind === 'sweep') {
          var frac = seg.dt > 1e-12 ? tau / seg.dt : 0;
          pts.push({
            t: t,
            x: seg.start.x + frac * (seg.end.x - seg.start.x),
            y: seg.start.y + frac * (seg.end.y - seg.start.y),
            heading: seg.heading,
            course: seg.course,
            kappaA: 0,
            vg: seg.vg,
            legType: seg.legType
          });
        } else {
          var st = evalTrochoid(seg.turn, tau, va, R, wx, wy);
          pts.push({
            t: t,
            x: st.x,
            y: st.y,
            heading: st.heading,
            course: st.course,
            kappaA: st.kappaA,
            vg: st.vg,
            legType: seg.legType
          });
        }
      }
    }
    return pts;
  }

  // Upgrade an already-routed plan by testing opposite-side BSB words (LSR, RSL)
  // on each turn and inter-cell transit, keeping any strictly shorter exact trochoid.
  function refinePlanTrochoids(plan, va, R, wx, wy) {
    if (!plan || !plan.segments || !plan.segments.length) return plan;
    var tNow = 0;
    var sweepTime = 0;
    var turnTime = 0;
    var transitTime = 0;
    var maxPosErr = 0;
    var maxHeadingErr = 0;
    var maxAbsKappaA = 0;
    var newSegs = [];

    for (var i = 0; i < plan.segments.length; i++) {
      var seg = plan.segments[i];
      if (seg.kind === 'sweep') {
        newSegs.push({
          kind: 'sweep',
          legType: seg.legType,
          tStart: tNow,
          tEnd: tNow + seg.dt,
          dt: seg.dt,
          start: seg.start,
          end: seg.end,
          len: seg.len,
          course: seg.course,
          heading: seg.heading,
          crab: seg.crab,
          vg: seg.vg,
          cellOrderIdx: seg.cellOrderIdx
        });
        tNow += seg.dt;
        sweepTime += seg.dt;
      } else {
        var bestTurn = seg.turn;
        var cand = solveTrochoidBSB(bestTurn.p0, bestTurn.p1, va, R, wx, wy, true);
        if (cand && cand.T < bestTurn.T) bestTurn = cand;
        newSegs.push({
          kind: 'trochoid',
          legType: seg.legType,
          tStart: tNow,
          tEnd: tNow + bestTurn.T,
          dt: bestTurn.T,
          turn: bestTurn,
          cellOrderIdx: seg.cellOrderIdx
        });
        tNow += bestTurn.T;
        if (seg.legType === 'transit') transitTime += bestTurn.T;
        else turnTime += bestTurn.T;
        if (bestTurn.posErr > maxPosErr) maxPosErr = bestTurn.posErr;
        if (bestTurn.headingErr > maxHeadingErr) maxHeadingErr = bestTurn.headingErr;
        if (bestTurn.t1 > 1e-12 || bestTurn.t2 > 1e-12) maxAbsKappaA = Math.max(maxAbsKappaA, 1 / R);
      }
    }

    return {
      thetaS: plan.thetaS,
      thetaDeg: plan.thetaDeg,
      cells: plan.cells,
      segments: newSegs,
      totalTime: tNow,
      sweepTime: sweepTime,
      turnTime: turnTime,
      transitTime: transitTime,
      nonSweepTime: turnTime + transitTime,
      numCells: plan.numCells,
      externalUsed: plan.externalUsed,
      numTracks: plan.numTracks,
      numTurns: plan.numTurns,
      numTransits: plan.numTransits,
      maxPosErr: maxPosErr,
      maxHeadingErr: maxHeadingErr,
      maxAbsKappaA: maxAbsKappaA,
      msaAltitude: plan.msaAltitude
    };
  }

  // Main solver: optimizes sweep angle and cell decomposition in wind (FTIW),
  // computes zero-wind MSA baseline evaluated in the same wind, and optionally
  // evaluates a user-selected manual sweep angle.
  function solve(opts) {
    var t0 = (typeof performance !== 'undefined' && performance.now) ? performance.now() : Date.now();

    var va = opts.va || DEFAULT_VA;
    var windRatio = clamp(opts.windRatio !== undefined ? opts.windRatio : 0.5, 0, 0.78);
    var windDirDeg = opts.windDirDeg !== undefined ? opts.windDirDeg : 0;
    var windDir = windDirDeg * DEG2RAD;
    var w = windRatio * va;
    var wx = w * Math.cos(windDir);
    var wy = w * Math.sin(windDir);
    var R = clamp(opts.R !== undefined ? opts.R : 15, 6, 50);
    var swath = clamp(opts.swath !== undefined ? opts.swath : 38, 16, 80);
    var allowExternal = opts.allowExternal !== false;
    var manualAngleDeg = (opts.manualAngleDeg !== null && opts.manualAngleDeg !== undefined)
      ? modPi(opts.manualAngleDeg * DEG2RAD) * RAD2DEG
      : null;

    var polyCCW = ensureCCW(opts.polygon || PRESETS['l-field'].polygon);
    var polyArea = signedArea(polyCCW);
    // When track spacing is tighter than turning diameter (2*R), opposite-side
    // LSR/RSL teardrop turns avoid 540-deg loops and can change the optimal sweep angle.
    var needOpp = (swath < 2.15 * R * (1 + 0.5 * windRatio)) ? 'fast' : false;

    // Collect polygon edge directions and convex hull edge directions (mod pi),
    // since sharp alignment minima occur along polygon and hull edges.
    var edgeDegs = [];
    var addEdgeAngles = function (pList) {
      for (var ei = 0; ei < pList.length; ei++) {
        var pa = pList[ei];
        var pb = pList[(ei + 1) % pList.length];
        if (Math.hypot(pb.x - pa.x, pb.y - pa.y) < 1e-6) continue;
        var ed = modPi(Math.atan2(pb.y - pa.y, pb.x - pa.x)) * RAD2DEG;
        var dup = false;
        for (var ej = 0; ej < edgeDegs.length; ej++) {
          var diff = Math.abs(edgeDegs[ej] - ed);
          if (Math.min(diff, 180 - diff) < 0.15) { dup = true; break; }
        }
        if (!dup) edgeDegs.push(ed);
      }
    };
    addEdgeAngles(polyCCW);
    addEdgeAngles(convexHull(polyCCW));

    // 1. Coarse scan over 36 angles (every 5 deg) plus exact polygon/hull edge angles
    // and wind-perpendicular angle using fast O(1) analytical LSL/RSR trochoids.
    var coarseStep = 5;
    var angleCurve = [];
    var bestMsa = null;
    var coarsePlans = [];

    for (var deg = 0; deg < 180; deg += coarseStep) {
      var th = deg * DEG2RAD;
      var msa = solveAtAngleMSA(polyCCW, th);
      var ftiw = solveAtAngleFTIW(polyCCW, th, swath, va, R, wx, wy, allowExternal, needOpp);
      if (msa && (!bestMsa || msa.sumAltitude < bestMsa.sumAltitude - 1e-6)) {
        bestMsa = msa;
      }
      if (ftiw) {
        coarsePlans.push({ deg: deg, plan: ftiw });
        angleCurve.push({
          deg: deg,
          ftiwTime: ftiw.totalTime,
          msaAltitude: msa ? msa.sumAltitude : null,
          numCells: ftiw.numCells,
          externalUsed: ftiw.externalUsed
        });
      }
    }

    // Check exact polygon/hull edge directions for both MSA (Huang 2001 exactness) and FTIW.
    for (var ek = 0; ek < edgeDegs.length; ek++) {
      var eDeg = edgeDegs[ek];
      var eTh = eDeg * DEG2RAD;
      var msaE = solveAtAngleMSA(polyCCW, eTh);
      if (msaE && (!bestMsa || msaE.sumAltitude < bestMsa.sumAltitude - 1e-6)) {
        bestMsa = msaE;
      }
      var ftiwE = solveAtAngleFTIW(polyCCW, eTh, swath, va, R, wx, wy, allowExternal, needOpp);
      if (ftiwE) coarsePlans.push({ deg: eDeg, plan: ftiwE });
    }

    // When external cells are allowed, also scan the single convex-hull cell at 1-deg
    // resolution (fast: no polygon decomposition) so narrow ceil(H/swath) track-count
    // troughs between 5-deg coarse steps are never missed.
    if (allowExternal) {
      var hullCCW = convexHull(polyCCW);
      var hullArea = signedArea(hullCCW);
      var hullScan = [];
      var hStep = needOpp ? 3 : 1;
      for (var hDeg = 0; hDeg < 180; hDeg += hStep) {
        var hTh = hDeg * DEG2RAD;
        var hRot = rotatePoly(hullCCW, -hTh);
        var hMin = Infinity, hMax = -Infinity;
        for (var hvi = 0; hvi < hRot.length; hvi++) {
          if (hRot[hvi].y < hMin) hMin = hRot[hvi].y;
          if (hRot[hvi].y > hMax) hMax = hRot[hvi].y;
        }
        var hCell = evaluateCellSweep({
          intMask: 1,
          extCount: 1,
          yMin: hMin,
          yMax: hMax,
          altitude: hMax - hMin,
          polySweep: hRot,
          area: hullArea
        }, hTh, swath, va, R, wx, wy, needOpp);
        hullScan.push({ deg: hDeg, t: hCell.minTime });
      }
      hullScan.sort(function (a, b) { return a.t - b.t; });
      var addedH = 0;
      for (var hsi = 0; hsi < hullScan.length && addedH < 6; hsi++) {
        var hd = hullScan[hsi].deg;
        var hPlan = solveAtAngleFTIW(polyCCW, hd * DEG2RAD, swath, va, R, wx, wy, allowExternal, needOpp);
        if (hPlan) { coarsePlans.push({ deg: hd, plan: hPlan }); addedH++; }
      }
    }

    // Refine MSA to 1 deg around its coarse minimum.
    if (bestMsa) {
      var msaCenter = Math.round(bestMsa.thetaS * RAD2DEG);
      for (var md = -4; md <= 4; md++) {
        if (md === 0) continue;
        var mDeg = ((msaCenter + md) % 180 + 180) % 180;
        var mCand = solveAtAngleMSA(polyCCW, mDeg * DEG2RAD);
        if (mCand && mCand.sumAltitude < bestMsa.sumAltitude - 1e-6) {
          bestMsa = mCand;
        }
      }
    }

    // Evaluate the zero-wind MSA decomposition in the ACTUAL wind, then refine turns with all 4 BSB words.
    var baselinePlan = null;
    if (bestMsa) {
      var baseEvalCells = [];
      for (var bi = 0; bi < bestMsa.rawCells.length; bi++) {
        baseEvalCells.push(evaluateCellSweep(bestMsa.rawCells[bi], bestMsa.thetaS, swath, va, R, wx, wy, false));
      }
      baselinePlan = routeCells(baseEvalCells, bestMsa.thetaS, va, R, wx, wy, false);
      if (baselinePlan) {
        baselinePlan.msaAltitude = bestMsa.sumAltitude;
        baselinePlan = refinePlanTrochoids(baselinePlan, va, R, wx, wy);
      }
    }

    // 2. Refine FTIW to 1 deg around up to 4 distinct coarse minima, edge angles,
    // wind-perpendicular angle, and MSA angle, then apply sub-degree continuous
    // refinement and full 4-word BSB routing on the top candidates.
    coarsePlans.sort(function (a, b) { return a.plan.totalTime - b.plan.totalTime; });
    var refineDegs = [];
    var addRefineDeg = function (d) {
      var norm = ((d % 180) + 180) % 180;
      for (var ri = 0; ri < refineDegs.length; ri++) {
        var df = Math.abs(refineDegs[ri] - norm);
        if (Math.min(df, 180 - df) < 0.25) return;
      }
      refineDegs.push(norm);
    };

    var chosenBasins = [];
    for (var ci = 0; ci < coarsePlans.length && chosenBasins.length < 4; ci++) {
      var cd = coarsePlans[ci].deg;
      var far = true;
      for (var cb = 0; cb < chosenBasins.length; cb++) {
        var df = Math.abs(chosenBasins[cb] - cd);
        if (Math.min(df, 180 - df) < 6) { far = false; break; }
      }
      if (far) {
        chosenBasins.push(cd);
        var rad = chosenBasins.length <= 2 ? 4 : 2;
        for (var off = -rad; off <= rad; off++) addRefineDeg(cd + off);
      }
    }
    var perpDeg = modPi(windDir + Math.PI * 0.5) * RAD2DEG;
    for (var po = -2; po <= 2; po++) addRefineDeg(perpDeg + po);
    if (bestMsa) addRefineDeg(bestMsa.thetaS * RAD2DEG);

    var refinedCands = [];
    for (var rk = 0; rk < refineDegs.length; rk++) {
      var rDeg = refineDegs[rk];
      var candPlan = solveAtAngleFTIW(polyCCW, rDeg * DEG2RAD, swath, va, R, wx, wy, allowExternal, needOpp);
      if (candPlan) refinedCands.push(candPlan);
    }

    // Sub-degree coordinate refinement around the top 3 distinct refined basins.
    refinedCands.sort(function (a, b) { return a.totalTime - b.totalTime; });
    var subBasins = [];
    for (var si = 0; si < refinedCands.length && subBasins.length < 3; si++) {
      var sd = refinedCands[si].thetaDeg;
      var sFar = true;
      for (var sb = 0; sb < subBasins.length; sb++) {
        var sdf = Math.abs(subBasins[sb].thetaDeg - sd);
        if (Math.min(sdf, 180 - sdf) < 2.0) { sFar = false; break; }
      }
      if (sFar) subBasins.push(refinedCands[si]);
    }
    for (var bi2 = 0; bi2 < subBasins.length; bi2++) {
      var bestSub = subBasins[bi2];
      var subSteps = [0.5, 0.2, 0.08, 0.025];
      for (var st = 0; st < subSteps.length; st++) {
        var hDeg = subSteps[st];
        for (var dir = -1; dir <= 1; dir += 2) {
          var testDeg = ((bestSub.thetaDeg + dir * hDeg) % 180 + 180) % 180;
          var testPlan = solveAtAngleFTIW(polyCCW, testDeg * DEG2RAD, swath, va, R, wx, wy, allowExternal, needOpp);
          if (testPlan && testPlan.totalTime < bestSub.totalTime - 1e-6) {
            bestSub = testPlan;
            refinedCands.push(testPlan);
          }
        }
      }
    }

    refinedCands.sort(function (a, b) { return a.totalTime - b.totalTime; });
    var optimalPlan = null;
    var seenOpt = [];
    for (var ui = 0; ui < refinedCands.length && seenOpt.length < 5; ui++) {
      var rc = refinedCands[ui];
      var dupOpt = false;
      for (var soi = 0; soi < seenOpt.length; soi++) {
        var odf = Math.abs(seenOpt[soi] - rc.thetaDeg);
        if (Math.min(odf, 180 - odf) < 0.05) { dupOpt = true; break; }
      }
      if (dupOpt) continue;
      seenOpt.push(rc.thetaDeg);
      // For the top 2 angles, run full 4-word BSB during cell evaluation & routing;
      // for the next 3, upgrade turns via refinePlanTrochoids.
      var up = seenOpt.length <= 2
        ? solveAtAngleFTIW(polyCCW, rc.thetaS, swath, va, R, wx, wy, allowExternal, true)
        : refinePlanTrochoids(rc, va, R, wx, wy);
      if (up && (!optimalPlan || up.totalTime < optimalPlan.totalTime)) {
        optimalPlan = up;
      }
    }

    // Guarantee mathematical dominance: FTIW optimum is never worse than MSA baseline.
    if (baselinePlan && (!optimalPlan || baselinePlan.totalTime < optimalPlan.totalTime)) {
      optimalPlan = baselinePlan;
    }

    // Active plan: either manual override or auto-optimal.
    var activePlan = optimalPlan;
    if (manualAngleDeg !== null) {
      var manPlan = solveAtAngleFTIW(polyCCW, manualAngleDeg * DEG2RAD, swath, va, R, wx, wy, allowExternal, false);
      if (manPlan) activePlan = refinePlanTrochoids(manPlan, va, R, wx, wy);
    }

    // Update matching coarse curve entry if active/optimal improved via 4-word BSB.
    for (var ai = 0; ai < angleCurve.length; ai++) {
      if (optimalPlan && Math.abs(angleCurve[ai].deg - optimalPlan.thetaDeg) < 0.6) {
        if (optimalPlan.totalTime < angleCurve[ai].ftiwTime) {
          angleCurve[ai].ftiwTime = optimalPlan.totalTime;
        }
      }
    }

    var savingsSec = (baselinePlan && activePlan) ? (baselinePlan.totalTime - activePlan.totalTime) : 0;
    var savingsPct = (baselinePlan && baselinePlan.totalTime > 1e-9)
      ? (100 * savingsSec / baselinePlan.totalTime)
      : 0;
    var optSavingsSec = (baselinePlan && optimalPlan) ? (baselinePlan.totalTime - optimalPlan.totalTime) : 0;
    var optSavingsPct = (baselinePlan && baselinePlan.totalTime > 1e-9)
      ? (100 * optSavingsSec / baselinePlan.totalTime)
      : 0;

    var t1 = (typeof performance !== 'undefined' && performance.now) ? performance.now() : Date.now();

    return {
      polygon: polyCCW,
      hull: convexHull(polyCCW),
      polyArea: polyArea,
      va: va,
      windRatio: windRatio,
      windSpeed: w,
      windDirDeg: windDirDeg,
      windDir: windDir,
      wx: wx,
      wy: wy,
      R: R,
      swath: swath,
      allowExternal: allowExternal,
      manualAngleDeg: manualAngleDeg,
      perpWindDeg: perpDeg,
      activePlan: activePlan,
      optimalPlan: optimalPlan,
      baselinePlan: baselinePlan,
      angleCurve: angleCurve,
      savingsSec: savingsSec,
      savingsPct: savingsPct,
      optSavingsSec: optSavingsSec,
      optSavingsPct: optSavingsPct,
      solveMs: t1 - t0
    };
  }

  // Theoretical pair-of-tracks flight time factor from Theorem 1 (Coombes et al., Eq. 7-11).
  function pairTrackTimePerMeter(thetaS, va, windRatio, windDir) {
    var w = windRatio * va;
    var s = Math.sin(windDir - thetaS);
    return (2 * Math.sqrt(Math.max(0, va * va - w * w * s * s))) / (va * va - w * w);
  }

  global.WindCoverage = {
    DEFAULT_VA: DEFAULT_VA,
    PRESETS: PRESETS,
    mod2pi: mod2pi,
    wrapAngle: wrapAngle,
    modPi: modPi,
    clonePoly: clonePoly,
    signedArea: signedArea,
    ensureCCW: ensureCCW,
    isSimplePolygon: isSimplePolygon,
    convexHull: convexHull,
    crabAndGroundSpeed: crabAndGroundSpeed,
    solveTrochoidBSB: solveTrochoidBSB,
    evalTrochoid: evalTrochoid,
    stateAtTime: stateAtTime,
    sampleTrajectory: sampleTrajectory,
    pairTrackTimePerMeter: pairTrackTimePerMeter,
    solve: solve
  };
})(typeof window !== 'undefined' ? window : global);
