// Randomized continuous target monitoring for curvature-constrained agents
// using quintic Bezier transition curves with control-point curvature, length,
// and exclusion-zone bounds.
//
// Based on: S. Stephens, S. G. Manyam, D. W. Casbeer, V. Cichella, and
// D. L. Kunz, "Randomized Continuous Monitoring of a Target by Agents with
// Turn Radius Constraints," ICUAS 2019, pp. 588-595.
// https://doi.org/10.1109/ICUAS.2019.8798373

const RandomizedMonitoring = (() => {
  'use strict';

  const TAU = 2 * Math.PI;
  const BINOM4 = [1, 4, 6, 4, 1];
  const BINOM3 = [1, 3, 3, 1];
  const BINOM5 = [1, 5, 10, 10, 5, 1];
  const BINOM7 = [1, 7, 21, 35, 35, 21, 7, 1];
  const BINOM8 = [1, 8, 28, 56, 70, 56, 28, 8, 1];

  // Deterministic PRNG (Mulberry32)
  function mulberry32(seed) {
    let a = (seed >>> 0) || 1;
    return function () {
      a |= 0;
      a = (a + 0x6D2B79F5) | 0;
      let t = Math.imul(a ^ (a >>> 15), 1 | a);
      t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
      return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
    };
  }

  function wrapAngle(a) {
    let r = a % TAU;
    if (r < 0) r += TAU;
    return r;
  }

  function signedAngleDiff(a, b) {
    let d = (b - a) % TAU;
    if (d > Math.PI) d -= TAU;
    if (d < -Math.PI) d += TAU;
    return d;
  }

  // Evaluate quintic Bezier r(z), r'(z), r''(z) at parameter z in [0, 1]
  function evalQuintic(P, z) {
    const u = 1 - z;
    const u2 = u * u, u3 = u2 * u, u4 = u3 * u, u5 = u4 * u;
    const z2 = z * z, z3 = z2 * z, z4 = z3 * z, z5 = z4 * z;

    // Position r(z)
    const b0 = u5, b1 = 5 * u4 * z, b2 = 10 * u3 * z2, b3 = 10 * u2 * z3, b4 = 5 * u * z4, b5 = z5;
    const x = b0 * P[0].x + b1 * P[1].x + b2 * P[2].x + b3 * P[3].x + b4 * P[4].x + b5 * P[5].x;
    const y = b0 * P[0].y + b1 * P[1].y + b2 * P[2].y + b3 * P[3].y + b4 * P[4].y + b5 * P[5].y;

    // First derivative r'(z) = sum_{k=0}^4 Q_k b_k^4(z), Q_k = 5 (P_{k+1} - P_k)
    const d0 = u4, d1 = 4 * u3 * z, d2 = 6 * u2 * z2, d3 = 4 * u * z3, d4 = z4;
    const q0x = 5 * (P[1].x - P[0].x), q0y = 5 * (P[1].y - P[0].y);
    const q1x = 5 * (P[2].x - P[1].x), q1y = 5 * (P[2].y - P[1].y);
    const q2x = 5 * (P[3].x - P[2].x), q2y = 5 * (P[3].y - P[2].y);
    const q3x = 5 * (P[4].x - P[3].x), q3y = 5 * (P[4].y - P[3].y);
    const q4x = 5 * (P[5].x - P[4].x), q4y = 5 * (P[5].y - P[4].y);
    const dx = d0 * q0x + d1 * q1x + d2 * q2x + d3 * q3x + d4 * q4x;
    const dy = d0 * q0y + d1 * q1y + d2 * q2y + d3 * q3y + d4 * q4y;

    // Second derivative r''(z) = sum_{k=0}^3 A_k b_k^3(z), A_k = 4 (Q_{k+1} - Q_k)
    const c0 = u3, c1 = 3 * u2 * z, c2 = 3 * u * z2, c3 = z3;
    const a0x = 4 * (q1x - q0x), a0y = 4 * (q1y - q0y);
    const a1x = 4 * (q2x - q1x), a1y = 4 * (q2y - q1y);
    const a2x = 4 * (q3x - q2x), a2y = 4 * (q3y - q2y);
    const a3x = 4 * (q4x - q3x), a3y = 4 * (q4y - q3y);
    const ddx = c0 * a0x + c1 * a1x + c2 * a2x + c3 * a3x;
    const ddy = c0 * a0y + c1 * a1y + c2 * a2y + c3 * a3y;

    const s2 = dx * dx + dy * dy;
    const s = Math.sqrt(s2);
    const cross = dx * ddy - dy * ddx;
    const psiDot = s2 > 1e-12 ? cross / s2 : 0;
    const kappa = s2 > 1e-12 ? cross / (s2 * s) : 0;
    const th = Math.atan2(dy, dx);
    return { x, y, dx, dy, ddx, ddy, s, s2, psiDot, kappa, th };
  }

  // Exact Bernstein control points of s(z)^2 (deg 8) and numerator N(z) elevated to deg 8
  // Implements Stephens et al. (2019) Eqs. (9)-(10) and (14)-(15)
  function bernsteinBounds(P) {
    const Q = new Array(5);
    for (let k = 0; k < 5; k++) {
      Q[k] = { x: 5 * (P[k + 1].x - P[k].x), y: 5 * (P[k + 1].y - P[k].y) };
    }
    const A = new Array(4);
    for (let k = 0; k < 4; k++) {
      A[k] = { x: 4 * (Q[k + 1].x - Q[k].x), y: 4 * (Q[k + 1].y - Q[k].y) };
    }

    // cs[k] for k=0..8: control points of s(z)^2 = x'(z)^2 + y'(z)^2
    const cs = new Float64Array(9);
    for (let i = 0; i <= 4; i++) {
      for (let j = 0; j <= 4; j++) {
        const k = i + j;
        const w = (BINOM4[i] * BINOM4[j]) / BINOM8[k];
        cs[k] += w * (Q[i].x * Q[j].x + Q[i].y * Q[j].y);
      }
    }

    // cN7[k] for k=0..7: control points of x'(z) y''(z) - y'(z) x''(z)
    const cN7 = new Float64Array(8);
    for (let i = 0; i <= 4; i++) {
      for (let j = 0; j <= 3; j++) {
        const k = i + j;
        const w = (BINOM4[i] * BINOM3[j]) / BINOM7[k];
        cN7[k] += w * (Q[i].x * A[j].y - Q[i].y * A[j].x);
      }
    }

    // Degree-elevate cN7 to degree 8: cN8[k] = (k/8) cN7[k-1] + (1 - k/8) cN7[k]
    const cN8 = new Float64Array(9);
    cN8[0] = cN7[0];
    cN8[8] = cN7[7];
    for (let k = 1; k < 8; k++) {
      cN8[k] = (k / 8) * cN7[k - 1] + (1 - k / 8) * cN7[k];
    }

    let sumCs = 0;
    let minCs = Infinity;
    let maxRatio = 0;
    for (let k = 0; k < 9; k++) {
      sumCs += cs[k];
      if (cs[k] < minCs) minCs = cs[k];
      if (cs[k] > 1e-12) {
        const r = Math.abs(cN8[k] / cs[k]);
        if (r > maxRatio) maxRatio = r;
      } else {
        maxRatio = Infinity;
      }
    }

    const lengthUpper = Math.sqrt(Math.max(0, sumCs / 9));
    const kr = minCs > 0 ? Math.sqrt(minCs) : 0;
    const kappaBound = kr > 1e-9 ? maxRatio / kr : Infinity;
    return { cs, cN8, lengthUpper, minS2: minCs, maxPsiDotBound: maxRatio, kappaBound };
  }

  // de Casteljau split of a degree-5 Bezier curve at z = 0.5
  function splitQuintic(P) {
    const t = new Array(6);
    t[0] = P.slice();
    for (let lvl = 1; lvl <= 5; lvl++) {
      const prev = t[lvl - 1];
      const cur = new Array(6 - lvl);
      for (let i = 0; i < 6 - lvl; i++) {
        cur[i] = {
          x: 0.5 * (prev[i].x + prev[i + 1].x),
          y: 0.5 * (prev[i].y + prev[i + 1].y),
        };
      }
      t[lvl] = cur;
    }
    const left = [t[0][0], t[1][0], t[2][0], t[3][0], t[4][0], t[5][0]];
    const right = [t[5][0], t[4][1], t[3][2], t[2][3], t[1][4], t[0][5]];
    return [left, right];
  }

  // Recursively subdivide quintic Bezier into 2^depth sub-curves
  function subdivideQuintic(P, depth) {
    let list = [P];
    for (let d = 0; d < depth; d++) {
      const next = [];
      for (let i = 0; i < list.length; i++) {
        const [L, R] = splitQuintic(list[i]);
        next.push(L, R);
      }
      list = next;
    }
    return list;
  }

  // 2D convex hull (Andrew's monotone chain) for <= 6 points
  function convexHull(pts) {
    const p = pts.slice().sort((a, b) => (a.x !== b.x ? a.x - b.x : a.y - b.y));
    const n = p.length;
    if (n <= 2) return p;
    const cross = (o, a, b) => (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x);
    const lower = [];
    for (let i = 0; i < n; i++) {
      while (lower.length >= 2 && cross(lower[lower.length - 2], lower[lower.length - 1], p[i]) <= 0) {
        lower.pop();
      }
      lower.push(p[i]);
    }
    const upper = [];
    for (let i = n - 1; i >= 0; i--) {
      while (upper.length >= 2 && cross(upper[upper.length - 2], upper[upper.length - 1], p[i]) <= 0) {
        upper.pop();
      }
      upper.push(p[i]);
    }
    upper.pop();
    lower.pop();
    return lower.concat(upper);
  }

  // Signed distance from point T to convex polygon H (>0 outside, <=0 inside)
  function distPointToConvexPoly(T, H) {
    const n = H.length;
    if (n === 0) return Infinity;
    if (n === 1) return Math.hypot(T.x - H[0].x, T.y - H[0].y);
    let inside = n >= 3;
    let minD = Infinity;
    for (let i = 0; i < n; i++) {
      const a = H[i], b = H[(i + 1) % n];
      const ex = b.x - a.x, ey = b.y - a.y;
      const cross = ex * (T.y - a.y) - ey * (T.x - a.x);
      if (cross < 0) inside = false;
      const e2 = ex * ex + ey * ey;
      let t = e2 > 1e-12 ? ((T.x - a.x) * ex + (T.y - a.y) * ey) / e2 : 0;
      if (t < 0) t = 0;
      else if (t > 1) t = 1;
      const dx = T.x - (a.x + t * ex);
      const dy = T.y - (a.y + t * ey);
      const d = Math.hypot(dx, dy);
      if (d < minD) minD = d;
    }
    return inside ? -minD : minD;
  }

  // Construct 6 control points from boundary poses + free vector z = [gi, gf, x2, y2, x3, y3]
  function controlPointsFromVec(startPose, goalPose, z) {
    const gi = Math.max(0.15, z[0]);
    const gf = Math.max(0.15, z[1]);
    const P0 = { x: startPose.x, y: startPose.y };
    const P1 = { x: startPose.x + gi * Math.cos(startPose.th), y: startPose.y + gi * Math.sin(startPose.th) };
    const P2 = { x: z[2], y: z[3] };
    const P3 = { x: z[4], y: z[5] };
    const P5 = { x: goalPose.x, y: goalPose.y };
    const P4 = { x: goalPose.x - gf * Math.cos(goalPose.th), y: goalPose.y - gf * Math.sin(goalPose.th) };
    return [P0, P1, P2, P3, P4, P5];
  }

  // Evaluate curve metrics (length lower/upper bounds, max curvature, hull clearance)
  function evaluateCurve(P, target, Rn, kappaMax, numSamples) {
    const M = numSamples || 200;
    let prev = evalQuintic(P, 0);
    let lenLower = 0;
    let maxKappa = Math.abs(prev.kappa);
    let minSpeed = prev.s;
    let minDist = Math.hypot(prev.x - target.x, prev.y - target.y);
    let maxDist = minDist;

    for (let i = 1; i <= M; i++) {
      const z = i / M;
      const cur = evalQuintic(P, z);
      lenLower += Math.hypot(cur.x - prev.x, cur.y - prev.y);
      const ak = Math.abs(cur.kappa);
      if (ak > maxKappa) maxKappa = ak;
      if (cur.s < minSpeed) minSpeed = cur.s;
      const d = Math.hypot(cur.x - target.x, cur.y - target.y);
      if (d < minDist) minDist = d;
      if (d > maxDist) maxDist = d;
      prev = cur;
    }

    const bounds = bernsteinBounds(P);

    // Subdivide into 8 sub-curves via de Casteljau (depth 3) for tight hull & curvature bounds
    const subs = subdivideQuintic(P, 3);
    const RnPoly = Rn / Math.cos(Math.PI / 16); // outer 16-gon circumradius
    let minHullDist = Infinity;
    let subKappaBound = 0;
    let subLenUpper = 0;
    const hulls = [];
    for (let k = 0; k < subs.length; k++) {
      const h = convexHull(subs[k]);
      hulls.push(h);
      const hd = distPointToConvexPoly(target, h);
      if (hd < minHullDist) minHullDist = hd;
      const sb = bernsteinBounds(subs[k]);
      if (sb.kappaBound > subKappaBound) subKappaBound = sb.kappaBound;
      subLenUpper += sb.lengthUpper;
    }

    const feasibleCurvature = maxKappa <= kappaMax + 1e-6;
    const feasibleExclusion = minHullDist >= RnPoly - 1e-6 && minDist >= Rn - 1e-6;
    return {
      P,
      length: lenLower,
      lengthLower: lenLower,
      lengthUpper: bounds.lengthUpper,
      subLengthUpper: subLenUpper,
      maxKappa,
      subKappaBound,
      minSpeed,
      minDist,
      maxDist,
      minHullDist,
      RnPoly,
      hulls,
      feasibleCurvature,
      feasibleExclusion,
    };
  }

  // Fit P2, P3 by linear least squares to a sampled reference path (e.g., Dubins path)
  // keeping P0, P1, P4, P5 fixed via gi, gf.
  function fitInnerControlPoints(startPose, goalPose, pts, gi, gf) {
    const P0 = { x: startPose.x, y: startPose.y };
    const P1 = { x: startPose.x + gi * Math.cos(startPose.th), y: startPose.y + gi * Math.sin(startPose.th) };
    const P5 = { x: goalPose.x, y: goalPose.y };
    const P4 = { x: goalPose.x - gf * Math.cos(goalPose.th), y: goalPose.y - gf * Math.sin(goalPose.th) };

    const n = pts.length;
    if (n < 3) {
      return [
        gi, gf,
        (2 * P1.x + P4.x) / 3, (2 * P1.y + P4.y) / 3,
        (P1.x + 2 * P4.x) / 3, (P1.y + 2 * P4.y) / 3,
      ];
    }

    // Arc-length parameterization of pts
    const s = new Float64Array(n);
    for (let i = 1; i < n; i++) {
      s[i] = s[i - 1] + Math.hypot(pts[i].x - pts[i - 1].x, pts[i].y - pts[i - 1].y);
    }
    const tot = s[n - 1] || 1;

    let a11 = 0, a12 = 0, a22 = 0;
    let bx1 = 0, bx2 = 0, by1 = 0, by2 = 0;
    for (let i = 1; i < n - 1; i++) {
      const z = s[i] / tot;
      const u = 1 - z;
      const u2 = u * u, u3 = u2 * u, u4 = u3 * u, u5 = u4 * u;
      const z2 = z * z, z3 = z2 * z, z4 = z3 * z, z5 = z4 * z;
      const b0 = u5, b1 = 5 * u4 * z, b2 = 10 * u3 * z2, b3 = 10 * u2 * z3, b4 = 5 * u * z4, b5 = z5;
      const rx = pts[i].x - (b0 * P0.x + b1 * P1.x + b4 * P4.x + b5 * P5.x);
      const ry = pts[i].y - (b0 * P0.y + b1 * P1.y + b4 * P4.y + b5 * P5.y);
      a11 += b2 * b2;
      a12 += b2 * b3;
      a22 += b3 * b3;
      bx1 += b2 * rx;
      bx2 += b3 * rx;
      by1 += b2 * ry;
      by2 += b3 * ry;
    }

    const det = a11 * a22 - a12 * a12;
    if (Math.abs(det) < 1e-10) {
      return [gi, gf, 0.5 * (P1.x + P4.x), 0.5 * (P1.y + P4.y), 0.5 * (P1.x + P4.x), 0.5 * (P1.y + P4.y)];
    }
    const x2 = (a22 * bx1 - a12 * bx2) / det;
    const x3 = (a11 * bx2 - a12 * bx1) / det;
    const y2 = (a22 * by1 - a12 * by2) / det;
    const y3 = (a11 * by2 - a12 * by1) / det;
    return [gi, gf, x2, y2, x3, y3];
  }

  // Generate Dubins initial guess (direct or via clearance waypoint outside Cn)
  function buildDubinsGuess(startPose, goalPose, target, Rn, Ro, rMin, targetLength, side, dubinsApi) {
    if (!dubinsApi) return null;
    // Try direct Dubins path with adjusted turning radius (Stephens et al., 2019, Sec. IV)
    if (side === 0) {
      let bestPath = null;
      let bestErr = Infinity;
      for (let mult = 1.0; mult <= 4.0; mult += 0.35) {
        const rTry = rMin * mult;
        const p = dubinsApi.shortestPath(startPose, goalPose, rTry);
        if (!p) continue;
        const err = Math.abs(p.length - targetLength);
        if (err < bestErr) {
          bestErr = err;
          bestPath = { path: p, r: rTry };
        }
      }
      if (!bestPath) return null;
      const pts = dubinsApi.samplePath(startPose, bestPath.path.word, bestPath.path.tpq, bestPath.r, 0.25);
      return { pts, length: bestPath.path.length, word: bestPath.path.word, r: bestPath.r };
    }

    // Clearance-guided Dubins path going around target on side (+1 CCW, -1 CW)
    const phiS = Math.atan2(startPose.y - target.y, startPose.x - target.x);
    const phiG = Math.atan2(goalPose.y - target.y, goalPose.x - target.x);
    let dPhi = signedAngleDiff(phiS, phiG);
    if (side > 0 && dPhi <= 0.15) dPhi += TAU;
    if (side < 0 && dPhi >= -0.15) dPhi -= TAU;
    const midPhi = phiS + 0.5 * dPhi;
    const midRad = Math.max(Ro + 1.5, Rn + 3.5 * rMin + 2.5);
    const midTh = midPhi + side * Math.PI * 0.5;
    const midPose = {
      x: target.x + midRad * Math.cos(midPhi),
      y: target.y + midRad * Math.sin(midPhi),
      th: midTh,
    };
    const rUse = Math.max(rMin * 1.15, 0.6);
    const p1 = dubinsApi.shortestPath(startPose, midPose, rUse);
    const p2 = dubinsApi.shortestPath(midPose, goalPose, rUse);
    if (!p1 || !p2) return null;
    const pts1 = dubinsApi.samplePath(startPose, p1.word, p1.tpq, rUse, 0.3);
    const pts2 = dubinsApi.samplePath(midPose, p2.word, p2.tpq, rUse, 0.3);
    const pts = pts1.concat(pts2.slice(1));
    return { pts, length: p1.length + p2.length, word: p1.word + '+' + p2.word, r: rUse };
  }

  // Generate geometric CCW/CW arch initial guesses for z = [gi, gf, x2, y2, x3, y3]
  function buildGeometricGuesses(startPose, goalPose, target, Rn, Ri, Ro, rMin, targetLength) {
    const guesses = [];
    const phiS = Math.atan2(startPose.y - target.y, startPose.x - target.x);
    const phiG = Math.atan2(goalPose.y - target.y, goalPose.x - target.x);
    const rs = Math.hypot(startPose.x - target.x, startPose.y - target.y);
    const giBase = Math.max(0.8, Math.min(2.6, Math.max(0.5 * (rs - Rn), 1.4 * rMin)));
    const gfBase = Math.max(1.5, Math.min(4.8, 0.22 * targetLength));

    const sides = [1, -1];
    const swells = targetLength < 25.0 ? [0.62, 0.78, 0.96, 1.22] : [0.95, 1.35];
    for (let si = 0; si < sides.length; si++) {
      const side = sides[si];
      let dPhi = signedAngleDiff(phiS, phiG);
      if (side > 0 && dPhi <= 0.2) dPhi += TAU;
      if (side < 0 && dPhi >= -0.2) dPhi -= TAU;
      for (let wi = 0; wi < swells.length; wi++) {
        const sw = swells[wi];
        const rMid1 = Math.max(Ri + 2.5 * rMin, Rn + 3.0) * sw;
        const rMid2 = (Ro + 2.2 + 0.14 * targetLength) * sw;
        const ang1 = phiS + side * Math.min(Math.PI * 0.48, Math.max(0.45, Math.abs(dPhi) * 0.35));
        const ang2 = phiG - side * Math.min(Math.PI * 0.42, Math.max(0.35, Math.abs(dPhi) * 0.30));
        const x2 = target.x + rMid1 * Math.cos(ang1);
        const y2 = target.y + rMid1 * Math.sin(ang1);
        const x3 = target.x + rMid2 * Math.cos(ang2);
        const y3 = target.y + rMid2 * Math.sin(ang2);
        guesses.push([giBase, gfBase, x2, y2, x3, y3]);
      }
    }
    return guesses;
  }

  // Smooth feasibility penalty for BFGS optimization over z in R^6
  function feasibilityLoss(z, startPose, goalPose, target, Rn, kappaMax, lenMin, lenMax, targetLength, maxRadius, kSafeFrac, kWeight, lenWeight, exclWeight) {
    // Soft barrier for gi, gf > 0.2
    let pen = 0;
    if (z[0] < 0.25) pen += 5000 * (0.25 - z[0]) * (0.25 - z[0]);
    if (z[1] < 0.25) pen += 5000 * (0.25 - z[1]) * (0.25 - z[1]);

    const P = controlPointsFromVec(startPose, goalPose, z);
    const M = 72;
    const kSafe = (kSafeFrac || 0.90) * kappaMax;
    const kw = kWeight || 15000;
    let prev = evalQuintic(P, 0);
    let len = 0;
    let kPen = 0;
    let sPen = 0;
    let distPen = 0;
    let outPen = 0;
    const RnSafe = Rn / Math.cos(Math.PI / 16) + 0.18;

    const checkPt = (pt) => {
      const ak = Math.abs(pt.kappa);
      if (ak > kSafe) {
        const e = (ak - kSafe) / kappaMax;
        kPen += e * e;
      }
      if (pt.s < 2.0) {
        const e = 2.0 - pt.s;
        sPen += e * e;
      }
      const d = Math.hypot(pt.x - target.x, pt.y - target.y);
      if (d < RnSafe) {
        const e = RnSafe - d;
        distPen += e * e;
      }
      if (d > maxRadius) {
        const e = d - maxRadius;
        outPen += e * e;
      }
    };

    checkPt(prev);
    for (let i = 1; i <= M; i++) {
      const cur = evalQuintic(P, i / M);
      len += Math.hypot(cur.x - prev.x, cur.y - prev.y);
      checkPt(cur);
      prev = cur;
    }

    // de Casteljau 8-subcurve convex hull clearance (Stephens et al., 2019, Eq. 17)
    const subs = subdivideQuintic(P, 3);
    let hullPen = 0;
    for (let k = 0; k < subs.length; k++) {
      const h = convexHull(subs[k]);
      const hd = distPointToConvexPoly(target, h);
      if (hd < RnSafe) {
        const e = RnSafe - hd;
        hullPen += e * e;
      }
    }

    // Length bounds (Stephens et al., 2019, Eqs. 11, 15) + gentle target length for timing/spacing
    const b = bernsteinBounds(P);
    const lw = lenWeight || 180;
    const ew = exclWeight || 1.0;
    let lenPen = 0;
    if (len < lenMin) lenPen += lw * (lenMin - len) * (lenMin - len);
    if (b.lengthUpper > lenMax) lenPen += 4 * (b.lengthUpper - lenMax) * (b.lengthUpper - lenMax);
    if (len > lenMax) lenPen += lw * (len - lenMax) * (len - lenMax);
    if (targetLength > 0) {
      const e = len - targetLength;
      lenPen += 1.2 * e * e;
    }

    // Small regularizer on control polygon compactness
    const reg = 0.0015 * (z[0] * z[0] + z[1] * z[1]);
    return pen + kw * kPen + 12 * sPen + (400 * ew) * distPen + (350 * ew) * hullPen + lenPen + 3 * outPen + reg;
  }

  // BFGS minimizer in R^6 with Armijo backtracking
  function bfgsMinimize(f, z0, maxIter) {
    const n = z0.length;
    let z = z0.slice();
    const eps = 1e-5;

    function grad(x) {
      const g = new Float64Array(n);
      const f0 = f(x);
      for (let i = 0; i < n; i++) {
        const h = eps * Math.max(1, Math.abs(x[i]));
        const old = x[i];
        x[i] = old + h;
        const fp = f(x);
        x[i] = old - h;
        const fm = f(x);
        x[i] = old;
        g[i] = (fp - fm) / (2 * h);
      }
      return { f0, g };
    }

    // Inverse Hessian approximation H = I
    let H = [];
    for (let i = 0; i < n; i++) {
      const row = new Float64Array(n);
      row[i] = 1;
      H.push(row);
    }

    let { f0, g } = grad(z);
    for (let iter = 0; iter < maxIter; iter++) {
      let gNorm2 = 0;
      for (let i = 0; i < n; i++) gNorm2 += g[i] * g[i];
      if (gNorm2 < 1e-9 || f0 < 1e-5) break;

      // Search direction p = -H * g
      const p = new Float64Array(n);
      let pg = 0;
      for (let i = 0; i < n; i++) {
        let sum = 0;
        for (let j = 0; j < n; j++) sum += H[i][j] * g[j];
        p[i] = -sum;
        pg += p[i] * g[i];
      }
      if (pg >= 0) {
        // Reset H to identity
        for (let i = 0; i < n; i++) {
          H[i].fill(0);
          H[i][i] = 1;
          p[i] = -g[i];
        }
        pg = -gNorm2;
      }

      // Clamp step magnitude to avoid huge jumps
      let pNorm = 0;
      for (let i = 0; i < n; i++) pNorm += p[i] * p[i];
      pNorm = Math.sqrt(pNorm);
      let alpha = pNorm > 4.0 ? 4.0 / pNorm : 1.0;

      let accepted = false;
      let zNext = z.slice();
      let fNext = f0;
      for (let ls = 0; ls < 16; ls++) {
        for (let i = 0; i < n; i++) zNext[i] = z[i] + alpha * p[i];
        fNext = f(zNext);
        if (fNext <= f0 + 1e-4 * alpha * pg) {
          accepted = true;
          break;
        }
        alpha *= 0.5;
      }
      if (!accepted) break;

      const { g: gNext } = grad(zNext);
      const s = new Float64Array(n);
      const y = new Float64Array(n);
      let sy = 0;
      for (let i = 0; i < n; i++) {
        s[i] = zNext[i] - z[i];
        y[i] = gNext[i] - g[i];
        sy += s[i] * y[i];
      }

      if (sy > 1e-12) {
        const rho = 1 / sy;
        // Hy = H * y
        const Hy = new Float64Array(n);
        let yHy = 0;
        for (let i = 0; i < n; i++) {
          let sum = 0;
          for (let j = 0; j < n; j++) sum += H[i][j] * y[j];
          Hy[i] = sum;
          yHy += y[i] * sum;
        }
        const fac = rho * (1 + rho * yHy);
        for (let i = 0; i < n; i++) {
          for (let j = 0; j < n; j++) {
            H[i][j] += fac * s[i] * s[j] - rho * (Hy[i] * s[j] + s[i] * Hy[j]);
          }
        }
      }

      z = zNext;
      f0 = fNext;
      g = gNext;
    }
    return { z, loss: f0 };
  }

  // Solve a single feasible quintic Bezier transition curve from startPose to goalPose
  function solveSingleTransition(opts) {
    const {
      startPose, goalPose, target, Rn, Ri, Ro, rMin,
      lenMin, lenMax, targetLength, maxRadius, dubinsApi,
    } = opts;
    const kappaMax = 1 / rMin;
    const boundR = maxRadius || Math.max(Ro + 9.5, 19.0);

    // Collect Dubins initial guesses (for visualization & seeding) + geometric guesses
    const dubinsDirect = buildDubinsGuess(startPose, goalPose, target, Rn, Ro, rMin, targetLength, 0, dubinsApi);
    const dubinsCCW = buildDubinsGuess(startPose, goalPose, target, Rn, Ro, rMin, targetLength, 1, dubinsApi);
    const dubinsCW = buildDubinsGuess(startPose, goalPose, target, Rn, Ro, rMin, targetLength, -1, dubinsApi);

    const candidates = buildGeometricGuesses(startPose, goalPose, target, Rn, Ri, Ro, rMin, targetLength);
    const giSeed = Math.max(0.8, Math.min(2.2, 1.3 * rMin));
    const gfSeed = Math.max(1.5, Math.min(4.0, 0.2 * targetLength));
    if (dubinsCCW) candidates.push(fitInnerControlPoints(startPose, goalPose, dubinsCCW.pts, giSeed, gfSeed));
    if (dubinsCW) candidates.push(fitInnerControlPoints(startPose, goalPose, dubinsCW.pts, giSeed, gfSeed));
    if (dubinsDirect) candidates.push(fitInnerControlPoints(startPose, goalPose, dubinsDirect.pts, giSeed, gfSeed));

    const lossFn = (z) => feasibilityLoss(
      z, startPose, goalPose, target, Rn, kappaMax, lenMin, lenMax, targetLength, boundR
    );

    // Rank initial guesses by raw penalty and optimize top 3
    const ranked = candidates.map((z, idx) => ({ z, idx, loss: lossFn(z) }))
      .sort((a, b) => a.loss - b.loss);

    let bestEval = null;
    let bestScore = Infinity;

    const tryCount = Math.min(ranked.length, 5);
    for (let i = 0; i < ranked.length; i++) {
      if (i >= tryCount && bestEval && bestEval.maxKappa <= kappaMax && bestEval.minHullDist >= bestEval.RnPoly && bestEval.minDist >= Rn && bestEval.lengthLower >= lenMin && bestEval.length <= lenMax) break;
      let opt = bfgsMinimize(lossFn, ranked[i].z, 110);
      let P = controlPointsFromVec(startPose, goalPose, opt.z);
      let ev = evaluateCurve(P, target, Rn, kappaMax, 200);
      if (ev.maxKappa > kappaMax || ev.minHullDist < ev.RnPoly || ev.minDist < Rn || ev.length > lenMax || ev.lengthLower < lenMin) {
        const tightLoss = (z) => feasibilityLoss(
          z, startPose, goalPose, target, Rn, kappaMax, lenMin, lenMax, 0, boundR,
          ev.maxKappa > kappaMax ? 0.85 : 0.91,
          ev.maxKappa > kappaMax ? 50000 : 20000,
          (ev.length > lenMax || ev.lengthLower < lenMin) ? 1200 : 200,
          (ev.minHullDist < ev.RnPoly || ev.minDist < Rn) ? 6.0 : 1.5
        );
        opt = bfgsMinimize(tightLoss, opt.z, 90);
        P = controlPointsFromVec(startPose, goalPose, opt.z);
        ev = evaluateCurve(P, target, Rn, kappaMax, 200);
      }
      if (ev.maxKappa > kappaMax || ev.minHullDist < ev.RnPoly || ev.minDist < Rn || ev.length > lenMax || ev.lengthLower < lenMin) {
        const hardLoss = (z) => feasibilityLoss(
          z, startPose, goalPose, target, Rn, kappaMax, lenMin, lenMax, 0, boundR,
          0.88, 90000, 3000, 14.0
        );
        opt = bfgsMinimize(hardLoss, opt.z, 90);
        P = controlPointsFromVec(startPose, goalPose, opt.z);
        ev = evaluateCurve(P, target, Rn, kappaMax, 200);
      }

      const lenViol = Math.max(0, lenMin - ev.lengthLower) + Math.max(0, ev.length - lenMax);
      const kViol = Math.max(0, ev.maxKappa - kappaMax) / kappaMax;
      const nfzViol = Math.max(0, ev.RnPoly - ev.minHullDist) + Math.max(0, Rn - ev.minDist);
      const lenErr = targetLength > 0 ? Math.abs(ev.length - targetLength) : 0;
      const score = 1e5 * kViol + 1e4 * nfzViol + 1200 * lenViol + lenErr;

      if (score < bestScore) {
        bestScore = score;
        bestEval = ev;
      }
      // Early exit if strictly feasible and accurate length
      if (kViol === 0 && nfzViol === 0 && lenViol === 0 && lenErr < 0.8) break;
    }

    // Pick the clearance-respecting Dubins path closest in length for optional display
    let dubinsRef = dubinsCCW;
    if (dubinsCW && (!dubinsRef || Math.abs(dubinsCW.length - bestEval.length) < Math.abs(dubinsRef.length - bestEval.length))) {
      dubinsRef = dubinsCW;
    }
    if (!dubinsRef) dubinsRef = dubinsDirect;

    bestEval.dubinsRef = dubinsRef;
    bestEval.startPose = startPose;
    bestEval.goalPose = goalPose;
    bestEval.feasibleLength = bestEval.lengthLower >= lenMin - 0.05 && bestEval.length <= lenMax + 0.05;
    bestEval.feasible = bestEval.feasibleCurvature && bestEval.feasibleExclusion && bestEval.feasibleLength;

    // Pre-sample dense points + arc-length lookup for smooth constant-speed animation
    const M = 100;
    const samples = new Array(M + 1);
    let acc = 0;
    for (let i = 0; i <= M; i++) {
      const zeta = i / M;
      const pt = evalQuintic(bestEval.P, zeta);
      if (i > 0) acc += Math.hypot(pt.x - samples[i - 1].x, pt.y - samples[i - 1].y);
      samples[i] = {
        zeta, s: acc, x: pt.x, y: pt.y, th: pt.th,
        kappa: pt.kappa, psiDot: pt.psiDot, paramSpeed: pt.s,
      };
    }
    bestEval.samples = samples;
    bestEval.arcLength = acc;
    return bestEval;
  }

  // Sample pose along a pre-sampled curve at arc-length distance d in [0, arcLength]
  function sampleByArcLength(samples, dist) {
    const n = samples.length;
    if (dist <= 0) return samples[0];
    if (dist >= samples[n - 1].s) return samples[n - 1];
    let lo = 0, hi = n - 1;
    while (lo + 1 < hi) {
      const mid = (lo + hi) >> 1;
      if (samples[mid].s <= dist) lo = mid;
      else hi = mid;
    }
    const a = samples[lo], b = samples[hi];
    const span = b.s - a.s;
    const f = span > 1e-9 ? (dist - a.s) / span : 0;
    const dth = signedAngleDiff(a.th, b.th);
    return {
      x: a.x + f * (b.x - a.x),
      y: a.y + f * (b.y - a.y),
      th: a.th + f * dth,
      kappa: a.kappa + f * (b.kappa - a.kappa),
      zeta: a.zeta + f * (b.zeta - a.zeta),
    };
  }

  // Estimate d_max and minimum required agents n_min from Stephens et al. (2019) Eq. (1)
  function estimateMinAgents(target, Rn, Ri, Ro, rMin, sMin, sMax, dubinsApi) {
    const Rm = Math.max(0.1, Ro - Ri);
    let dMax = 0;
    const p0 = { x: target.x + Ri, y: target.y, th: Math.PI };
    const samples = 24;
    for (let i = 0; i < samples; i++) {
      const phi = (i / samples) * TAU;
      const p1 = {
        x: target.x + Ro * Math.cos(phi),
        y: target.y + Ro * Math.sin(phi),
        th: wrapAngle(phi + Math.PI),
      };
      if (dubinsApi) {
        const sp = dubinsApi.shortestPath(p0, p1, rMin);
        if (sp && sp.length > dMax) dMax = sp.length;
      } else {
        const d = Math.hypot(p1.x - p0.x, p1.y - p0.y) + Math.PI * rMin;
        if (d > dMax) dMax = d;
      }
    }
    // Add minimum detour around Cn if straight chord crosses Cn
    dMax = Math.max(dMax, Ri + Ro + Math.PI * Math.max(rMin, Rn * 0.5));
    const nMin = Math.ceil((dMax * sMin) / (Rm * sMax)) + 1;
    return { dMax, nMin };
  }

  // Generate randomized azimuths on Co separated enough for visual clarity while remaining random
  function randomAzimuths(rng, count, prevAngles) {
    const out = [];
    for (let i = 0; i < count; i++) {
      let best = rng() * TAU;
      // Pick from 2 draws so simultaneous segments are not directly on top of each other
      for (let tries = 0; tries < 4; tries++) {
        const cand = rng() * TAU;
        let ok = true;
        for (let j = 0; j < out.length; j++) {
          if (Math.abs(signedAngleDiff(cand, out[j])) < 0.35) ok = false;
        }
        if (prevAngles && prevAngles[i] !== undefined) {
          // Ensure fresh direction relative to previous monitoring segment
          if (Math.abs(signedAngleDiff(cand, prevAngles[i])) < 0.25) ok = false;
        }
        if (ok) { best = cand; break; }
      }
      out.push(best);
    }
    return out;
  }

  function radialPose(target, radius, phi) {
    return {
      x: target.x + radius * Math.cos(phi),
      y: target.y + radius * Math.sin(phi),
      th: wrapAngle(phi + Math.PI), // radially inward toward target
    };
  }

  // Main mission planner: supports 'persistent' (multi-round receding-horizon relay,
  // Stephens et al. (2019) Fig. 7 & Tables I-II) and 'initial' (simultaneous launch from outside Co, Fig. 5)
  function planMission(config) {
    const target = config.target || { x: 0, y: 0 };
    const Rn = config.Rn !== undefined ? config.Rn : 2.0;
    const Ri = config.Ri !== undefined ? config.Ri : 5.0;
    const Ro = config.Ro !== undefined ? config.Ro : 10.0;
    const rMin = config.rMin !== undefined ? config.rMin : 0.6;
    const numAgents = config.numAgents === 2 ? 2 : 3;
    const scenario = config.scenario === 'initial' ? 'initial' : 'persistent';
    const seed = config.seed !== undefined ? config.seed : 1;
    const sMin = config.sMin || 1.0;
    const sMax = config.sMax || 4.5;
    const dubinsApi = config.dubinsApi || (typeof DubinsCore !== 'undefined' ? DubinsCore : null);

    const Rm = Math.max(0.5, Ro - Ri);
    const kappaMax = 1 / rMin;
    const rng = mulberry32(seed * 7919 + numAgents * 131 + (scenario === 'initial' ? 17 : 3));
    const est = estimateMinAgents(target, Rn, Ri, Ro, rMin, sMin, sMax, dubinsApi);

    // Physical clearance floor: turning immediately at rMin from Ri heading inward
    const minPossibleDist = Math.sqrt(Ri * Ri + rMin * rMin) - rMin;
    const geometryFeasible = minPossibleDist > Rn + 0.05;

    if (scenario === 'initial') {
      // Stephens et al. (2019) Fig. 5: k agents start outside Co and arrive sequentially on Co with spacing < Rm*(sc/sMax)
      const sc = 2.6; // constant cruise speed during initial deployment
      const monitorSpeed = 1.0; // speed during monitoring segment
      const maxGapLen = Rm * (sc / monitorSpeed) * 0.94;
      const gapLen = Math.min(Rm * 0.65 * (sc / monitorSpeed), 4.5);
      const baseLen = Math.max(21.0, Ro + 11.0 + 3.0 * rMin);
      const lenMin = Math.max(14.0, baseLen - 5.0);
      const lenMax = baseLen + (numAgents - 1) * gapLen + 10.0;

      const goalAngles = randomAzimuths(rng, numAgents, null);
      // Fixed initial deployment poses outside Co along bottom-left edge
      const initPoses = [];
      for (let j = 0; j < numAgents; j++) {
        const yOff = -Ro - 3.5 + j * 3.5;
        initPoses.push({
          x: target.x - Ro - 5.5,
          y: target.y + yOff,
          th: 0.10 * (1 - j),
        });
      }

      const agents = [];
      let prevArcLen = null;
      for (let j = 0; j < numAgents; j++) {
        const targetL = prevArcLen !== null ? prevArcLen + Math.min(gapLen, 0.70 * maxGapLen) : baseLen;
        const jLenMin = prevArcLen !== null ? Math.max(lenMin, prevArcLen + 0.10 * maxGapLen) : lenMin;
        const jLenMax = prevArcLen !== null ? Math.min(lenMax, prevArcLen + 0.96 * maxGapLen) : lenMax;
        const startPose = initPoses[j];
        const goalPose = radialPose(target, Ro, goalAngles[j]);
        const endMonitorPose = radialPose(target, Ri, goalAngles[j]);

        const curve = solveSingleTransition({
          startPose, goalPose, target, Rn, Ri, Ro, rMin,
          lenMin: jLenMin, lenMax: jLenMax, targetLength: targetL,
          maxRadius: Ro + 11.5, dubinsApi,
        });
        prevArcLen = curve.arcLength;

        const tArrive = curve.arcLength / sc;
        const tMonitorEnd = tArrive + Rm / monitorSpeed;
        agents.push({
          id: j,
          label: 'V' + (j + 1),
          curves: [curve],
          segments: [{
            phi: goalAngles[j],
            start: { x: goalPose.x, y: goalPose.y },
            end: { x: endMonitorPose.x, y: endMonitorPose.y },
            tStart: tArrive,
            tEnd: tMonitorEnd,
          }],
          tArrive,
          tMonitorEnd,
          cruiseSpeed: sc,
          monitorSpeed,
        });
      }

      // Compute timeline duration and coverage verification after first arrival
      const tFirst = Math.min(...agents.map((a) => a.tArrive));
      const tLast = Math.max(...agents.map((a) => a.tMonitorEnd));
      const totalDuration = tLast + 1.0;

      const coverage = verifyCoverage(agents, tFirst, tLast, 300);
      const stats = summarizeStats(agents, kappaMax, Rn, coverage, est, geometryFeasible);
      stats.spacingMax = maxGapLen;
      return {
        scenario, target, Rn, Ri, Ro, Rm, rMin, kappaMax, numAgents, seed,
        sMin, sMax, totalDuration, tMonitorWindowStart: tFirst, tMonitorWindowEnd: tLast,
        agents, coverage, stats,
      };
    }

    // Persistent multi-round receding-horizon relay (Stephens et al., 2019, Fig. 7 & Tables I-II)
    // Plan 3 randomized monitoring rounds per agent that loop seamlessly back to round 0.
    const numRounds = 3;
    const Tm = Rm / sMin; // duration of one monitoring pass
    const overlapFrac = 0.01; // 1% positive handoff overlap for strictly continuous coverage
    const slotStep = Tm * (1 - overlapFrac);
    const transDuration = numAgents * slotStep - Tm; // time available to fly Ci -> Co

    // Choose target transition length inside feasible speed envelope [sMin, sMax]
    const maxLenBySpeed = sMax * transDuration;
    const minLenBySpeed = sMin * transDuration;
    const preferredLen = Math.max(19.5, 1.50 * (Ri + Ro) + 3.2 * rMin);
    const lenMax = Math.min(48.0, 0.992 * maxLenBySpeed);
    const nominalLen = Math.max(minLenBySpeed * 1.04, Math.min(preferredLen, 0.88 * maxLenBySpeed));
    const lenMin = Math.max(minLenBySpeed * 1.02, Math.min(nominalLen - 4.0, 0.65 * maxLenBySpeed));

    // Generate randomized azimuths for each round
    const roundAngles = [];
    let prev = null;
    for (let r = 0; r < numRounds; r++) {
      const angs = randomAzimuths(rng, numAgents, prev);
      roundAngles.push(angs);
      prev = angs;
    }

    const cycleDuration = numRounds * numAgents * slotStep;
    const agents = [];

    for (let j = 0; j < numAgents; j++) {
      const curves = [];
      const segments = [];
      for (let r = 0; r < numRounds; r++) {
        const phiCur = roundAngles[r][j];
        const phiNext = roundAngles[(r + 1) % numRounds][j];
        const sPt = radialPose(target, Ro, phiCur);
        const fPt = radialPose(target, Ri, phiCur);
        const nextSPt = radialPose(target, Ro, phiNext);

        const curve = solveSingleTransition({
          startPose: fPt,
          goalPose: nextSPt,
          target, Rn, Ri, Ro, rMin,
          lenMin, lenMax,
          targetLength: nominalLen,
          maxRadius: Ro + 9.0,
          dubinsApi,
        });

        const tMonStart = (r * numAgents + j) * slotStep;
        const tMonEnd = tMonStart + Tm;
        const tTransEnd = tMonEnd + transDuration;

        curves.push(curve);
        segments.push({
          round: r,
          phi: phiCur,
          nextPhi: phiNext,
          start: { x: sPt.x, y: sPt.y },
          end: { x: fPt.x, y: fPt.y },
          tStart: tMonStart,
          tEnd: tMonEnd,
          tTransStart: tMonEnd,
          tTransEnd: tTransEnd,
          transSpeed: curve.arcLength / Math.max(1e-6, transDuration),
        });
      }
      agents.push({
        id: j,
        label: 'V' + (j + 1),
        curves,
        segments,
        monitorSpeed: sMin,
        transDuration,
      });
    }

    const coverage = verifyCoveragePersistent(agents, cycleDuration, 600);
    const stats = summarizeStats(agents, kappaMax, Rn, coverage, est, geometryFeasible);
    stats.transDuration = transDuration;
    stats.Tm = Tm;
    stats.slotStep = slotStep;
    stats.maxTransSpeed = Math.max(...agents.flatMap((a) => a.segments.map((sg) => sg.transSpeed)));
    stats.speedFeasible = stats.maxTransSpeed <= sMax + 0.05;

    return {
      scenario, target, Rn, Ri, Ro, Rm, rMin, kappaMax, numAgents, seed,
      sMin, sMax, numRounds, totalDuration: cycleDuration,
      tMonitorWindowStart: 0, tMonitorWindowEnd: cycleDuration,
      agents, coverage, stats,
    };
  }

  function verifyCoverage(agents, tStart, tEnd, N) {
    let covered = 0;
    let minActive = Infinity;
    const timeline = [];
    for (let i = 0; i < N; i++) {
      const t = tStart + ((i + 0.5) / N) * (tEnd - tStart);
      let active = [];
      for (let j = 0; j < agents.length; j++) {
        const sg = agents[j].segments[0];
        if (t >= sg.tStart - 1e-6 && t <= sg.tEnd + 1e-6) active.push(j);
      }
      if (active.length > 0) covered++;
      if (active.length < minActive) minActive = active.length;
      timeline.push({ t, active });
    }
    return { fraction: covered / N, continuous: covered === N, minActive, timeline };
  }

  function verifyCoveragePersistent(agents, cycleDuration, N) {
    let covered = 0;
    let minActive = Infinity;
    const timeline = [];
    for (let i = 0; i < N; i++) {
      const t = ((i + 0.5) / N) * cycleDuration;
      let active = [];
      for (let j = 0; j < agents.length; j++) {
        const segs = agents[j].segments;
        for (let r = 0; r < segs.length; r++) {
          const sg = segs[r];
          // Check wrapped modulo cycleDuration
          let dt = (t - sg.tStart) % cycleDuration;
          if (dt < 0) dt += cycleDuration;
          if (dt <= (sg.tEnd - sg.tStart) + 1e-6) {
            active.push(j);
            break;
          }
        }
      }
      if (active.length > 0) covered++;
      if (active.length < minActive) minActive = active.length;
      timeline.push({ t, active });
    }
    return { fraction: covered / N, continuous: covered === N, minActive, timeline };
  }

  function summarizeStats(agents, kappaMax, Rn, coverage, est, geometryFeasible) {
    let maxKappa = 0;
    let maxSubKappaBound = 0;
    let minDist = Infinity;
    let minHullDist = Infinity;
    let allCurvFeasible = true;
    let allExclFeasible = true;
    const lengths = [];

    for (let j = 0; j < agents.length; j++) {
      const cs = agents[j].curves;
      for (let r = 0; r < cs.length; r++) {
        const c = cs[r];
        if (c.maxKappa > maxKappa) maxKappa = c.maxKappa;
        if (c.subKappaBound > maxSubKappaBound) maxSubKappaBound = c.subKappaBound;
        if (c.minDist < minDist) minDist = c.minDist;
        if (c.minHullDist < minHullDist) minHullDist = c.minHullDist;
        if (!c.feasibleCurvature) allCurvFeasible = false;
        if (!c.feasibleExclusion) allExclFeasible = false;
        if (r === 0) lengths.push(c.arcLength);
      }
    }

    return {
      maxKappa,
      maxSubKappaBound,
      kappaMax,
      minDist,
      minHullDist,
      Rn,
      allCurvFeasible,
      allExclFeasible,
      continuous: coverage.continuous,
      coverageFraction: coverage.fraction,
      lengths,
      dMax: est.dMax,
      nMin: est.nMin,
      geometryFeasible,
    };
  }

  // Evaluate agent pose & monitoring state at arbitrary time t
  function evalAgentAtTime(plan, agentIdx, t) {
    const a = plan.agents[agentIdx];
    const T = plan.target;
    if (plan.scenario === 'initial') {
      const sg = a.segments[0];
      const curve = a.curves[0];
      if (t <= sg.tStart) {
        const dist = Math.max(0, t) * a.cruiseSpeed;
        const pt = sampleByArcLength(curve.samples, dist);
        return {
          x: pt.x, y: pt.y, th: pt.th, kappa: pt.kappa,
          monitoring: false, round: 0, zeta: pt.zeta,
          distToTarget: Math.hypot(pt.x - T.x, pt.y - T.y),
        };
      }
      if (t <= sg.tEnd) {
        const frac = (t - sg.tStart) / Math.max(1e-6, sg.tEnd - sg.tStart);
        const x = sg.start.x + frac * (sg.end.x - sg.start.x);
        const y = sg.start.y + frac * (sg.end.y - sg.start.y);
        const th = wrapAngle(sg.phi + Math.PI);
        return {
          x, y, th, kappa: 0,
          monitoring: true, round: 0, zeta: 1,
          distToTarget: Math.hypot(x - T.x, y - T.y),
        };
      }
      // After monitoring segment ends, hold briefly at f_j
      const th = wrapAngle(sg.phi + Math.PI);
      return {
        x: sg.end.x, y: sg.end.y, th, kappa: 0,
        monitoring: false, round: 0, zeta: 1,
        distToTarget: Math.hypot(sg.end.x - T.x, sg.end.y - T.y),
      };
    }

    // Persistent cyclic relay modulo totalDuration
    const cyc = plan.totalDuration;
    let tw = t % cyc;
    if (tw < 0) tw += cyc;

    const segs = a.segments;
    for (let r = 0; r < segs.length; r++) {
      const sg = segs[r];
      const monDur = sg.tEnd - sg.tStart;
      const totSeg = sg.tTransEnd - sg.tStart;
      let dt = (tw - sg.tStart) % cyc;
      if (dt < 0) dt += cyc;
      if (dt <= totSeg + 1e-9) {
        if (dt <= monDur) {
          const frac = dt / Math.max(1e-6, monDur);
          const x = sg.start.x + frac * (sg.end.x - sg.start.x);
          const y = sg.start.y + frac * (sg.end.y - sg.start.y);
          const th = wrapAngle(sg.phi + Math.PI);
          return {
            x, y, th, kappa: 0,
            monitoring: true, round: r, zeta: 0,
            distToTarget: Math.hypot(x - T.x, y - T.y),
          };
        }
        const curve = a.curves[r];
        const tInCurve = dt - monDur;
        const dist = tInCurve * sg.transSpeed;
        const pt = sampleByArcLength(curve.samples, dist);
        return {
          x: pt.x, y: pt.y, th: pt.th, kappa: pt.kappa,
          monitoring: false, round: r, zeta: pt.zeta,
          distToTarget: Math.hypot(pt.x - T.x, pt.y - T.y),
        };
      }
    }
    const p0 = a.curves[0].samples[0];
    return {
      x: p0.x, y: p0.y, th: p0.th, kappa: p0.kappa,
      monitoring: false, round: 0, zeta: 0,
      distToTarget: Math.hypot(p0.x - T.x, p0.y - T.y),
    };
  }

  return {
    evalQuintic,
    bernsteinBounds,
    splitQuintic,
    subdivideQuintic,
    convexHull,
    distPointToConvexPoly,
    evaluateCurve,
    estimateMinAgents,
    planMission,
    evalAgentAtTime,
  };
})();

if (typeof module !== 'undefined' && module.exports) {
  module.exports = RandomizedMonitoring;
}
