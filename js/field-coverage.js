// Coverage of a convex field with parallel swaths and headland turns. No DOM
// access. Needs dubins-core.js and reeds-shepp.js.
//
// Method: G. Mier, J. Valente, and S. de Bruin, "Fields2Cover: An open-source
// coverage path planning library for unmanned agricultural vehicles," IEEE
// Robotics and Automation Letters, 2023. Authors' code (please use and cite
// it): https://github.com/Fields2Cover/Fields2Cover
//
// Optional tight-turn C^2 B-spline mode: J. Keller, D. Thakur, M. Likhachev,
// J. Gallier, and V. Kumar, "Coordinated path planning for fixed-wing UAS
// conducting persistent surveillance missions," IEEE Transactions on
// Automation Science and Engineering, vol. 14, no. 1, pp. 17-24, Jan. 2017.
//
// The swath placement, the search over swath angles, and the boustrophedon,
// snake, and spiral orders are unofficial adaptations of the Fields2Cover
// sources (commit 0834ca1), with changes. The authors have not reviewed or
// endorsed this file.
//
// Notice for Fields2Cover (BSD 3-Clause License):
//
// Copyright (c) 2020-2024, Wageningen University
// All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
// * Redistributions of source code must retain the above copyright notice, this
//   list of conditions and the following disclaimer.
//
// * Redistributions in binary form must reproduce the above copyright notice,
//   this list of conditions and the following disclaimer in the documentation
//   and/or other materials provided with the distribution.
//
// * Neither the name of the copyright holder nor the names of its
//   contributors may be used to endorse or promote products derived from
//   this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
// DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
// FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
// DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
// SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
// CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
// OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
// OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
//
// Polygons are arrays of {x, y} in counterclockwise order.

const FieldCoverage = (() => {
  const DEG = Math.PI / 180;
  const SPIRAL_SIZE = 6;

  const area = (poly) => poly.reduce((s, p, i) => {
    const q = poly[(i + 1) % poly.length];
    return s + p.x * q.y - q.x * p.y;
  }, 0) / 2;

  // True if every turn of the boundary is to the left and the boundary winds once.
  function isConvex(poly) {
    let total = 0;
    for (let i = 0; i < poly.length; i++) {
      const a = poly[i], b = poly[(i + 1) % poly.length], c = poly[(i + 2) % poly.length];
      const ux = b.x - a.x, uy = b.y - a.y, vx = c.x - b.x, vy = c.y - b.y;
      const cross = ux * vy - uy * vx;
      if (cross <= 1e-9) return false;
      total += Math.atan2(cross, ux * vx + uy * vy);
    }
    return Math.abs(total - 2 * Math.PI) < 1e-6;
  }

  // Part of poly in the half-plane nx*x + ny*y >= c.
  function clip(poly, nx, ny, c) {
    const out = [];
    for (let i = 0; i < poly.length; i++) {
      const p = poly[i], q = poly[(i + 1) % poly.length];
      const dp = nx * p.x + ny * p.y - c, dq = nx * q.x + ny * q.y - c;
      if (dp >= 0) out.push(p);
      if (dp * dq < 0) {
        const t = dp / (dp - dq);
        out.push({ x: p.x + t * (q.x - p.x), y: p.y + t * (q.y - p.y) });
      }
    }
    return out;
  }

  // Field without a headland of constant width h (may be empty).
  function mainland(field, h) {
    let out = field.slice();
    field.forEach((a, i) => {
      const b = field[(i + 1) % field.length];
      const len = Math.hypot(b.x - a.x, b.y - a.y);
      const nx = -(b.y - a.y) / len, ny = (b.x - a.x) / len;
      out = clip(out, nx, ny, nx * a.x + ny * a.y + h);
    });
    return out.length >= 3 && area(out) > 1e-9 ? out : [];
  }

  const rotate = (p, a) => ({
    x: Math.cos(a) * p.x - Math.sin(a) * p.y,
    y: Math.sin(a) * p.x + Math.cos(a) * p.y,
  });

  // Swaths in the frame rotated by -ang, ordered from bottom to top.
  function swathsRotated(poly, w) {
    const ys = poly.map((p) => p.y), y0 = Math.min(...ys), height = Math.max(...ys) - y0;
    const out = [];
    for (let k = 0; k * w < height - 1e-9; k++) {
      const y = y0 + (k + 0.5) * w;
      const xs = [];
      poly.forEach((p, i) => {
        const q = poly[(i + 1) % poly.length];
        if ((p.y - y) * (q.y - y) <= 0 && p.y !== q.y) {
          xs.push(p.x + (y - p.y) / (q.y - p.y) * (q.x - p.x));
        }
      });
      if (xs.length < 2) continue;
      const x0 = Math.min(...xs), x1 = Math.max(...xs);
      if (x1 - x0 > 1e-6) out.push({ x0, x1, y });
    }
    return out;
  }

  // Fraction of the mainland inside the swath rectangles (they do not overlap).
  function coverage(poly, swaths, w) {
    const total = area(poly);
    if (!(total > 0)) return 0;
    let covered = 0;
    for (const s of swaths) {
      let part = clip(poly, 1, 0, s.x0);
      part = clip(part, -1, 0, -s.x1);
      part = clip(part, 0, 1, s.y - w / 2);
      part = clip(part, 0, -1, -(s.y + w / 2));
      if (part.length >= 3) covered += area(part);
    }
    return covered / total;
  }

  const totalLength = (swaths) => swaths.reduce((s, v) => s + v.x1 - v.x0, 0);

  // Value to be minimized at swath angle ang.
  function cost(inner, w, ang, objective) {
    const poly = inner.map((p) => rotate(p, -ang));
    const swaths = swathsRotated(poly, w);
    if (!swaths.length) return Infinity;
    if (objective === 'count') return swaths.length;
    if (objective === 'length') return totalLength(swaths);
    return -coverage(poly, swaths, w);
  }

  // Coarse grid + exact polygon-edge orientations (exact minimum-width directions)
  // followed by multi-scale sub-degree refinement around top candidates.
  function bestAngle(inner, w, objective, step = DEG) {
    const TWO_PI = 2 * Math.PI;
    const modA = (a) => ((a % TWO_PI) + TWO_PI) % TWO_PI;
    const cands = [];
    const n = Math.round(TWO_PI / step);
    for (let i = 0; i < n; i++) cands.push(i * step);
    for (let i = 0; i < inner.length; i++) {
      const a = inner[i], b = inner[(i + 1) % inner.length];
      if (Math.hypot(b.x - a.x, b.y - a.y) > 1e-9) {
        const ea = modA(Math.atan2(b.y - a.y, b.x - a.x));
        cands.push(ea, modA(ea + Math.PI));
      }
    }
    const scored = [];
    let best = 0, value = Infinity;
    for (let i = 0; i < cands.length; i++) {
      const ang = cands[i];
      const c = cost(inner, w, ang, objective);
      scored.push({ ang, c });
      if (c < value - 1e-9) { value = c; best = ang; }
    }
    if (step <= 2 * DEG) {
      scored.sort((u, v) => u.c - v.c);
      const seeds = [];
      for (const s of scored) {
        if (seeds.every((q) => {
          const d = Math.abs(modA(q - s.ang + Math.PI) - Math.PI);
          return d > 1.5 * step;
        })) {
          seeds.push(s.ang);
          if (seeds.length === 3) break;
        }
      }
      for (const sd of seeds) {
        let cur = sd, curV = cost(inner, w, cur, objective);
        for (const h of [step / 4, step / 16, step / 64]) {
          for (const k of [-3, -2, -1, 1, 2, 3]) {
            const a = modA(cur + k * h);
            const v = cost(inner, w, a, objective);
            if (v < curV - 1e-9) { curV = v; cur = a; }
          }
        }
        if (curV < value - 1e-9) { value = curV; best = cur; }
      }
    }
    return best;
  }

  // Visiting order of n swaths numbered from 0 across the field.
  function order(n, pattern) {
    const a = Array.from({ length: n }, (_, i) => i);
    const move = (from, to) => a.splice(to, 0, a.splice(from, 1)[0]);
    if (pattern === 'snake' && n > 2) {
      let i;
      for (i = 1; i < Math.floor((n - 1) / 2) + 1; i++) move(i, n - 1);
      a.push(...a.splice(i + 1).reverse());
      if (n % 2 === 1) move(i, n - 1);
    }
    if (pattern === 'spiral') {
      const spiral = (offset, size) => {
        for (let j = (offset + 1) % 2; j < size; j += 2) move(offset + size - 1, offset + j);
      };
      const full = Math.floor(n / SPIRAL_SIZE);
      for (let i = 0; i < full; i++) spiral(i * SPIRAL_SIZE, SPIRAL_SIZE);
      if (n - full * SPIRAL_SIZE > 1) spiral(full * SPIRAL_SIZE, n - full * SPIRAL_SIZE);
    }
    return a;
  }

  // Block-interleaved skip-track ordering of n swaths with minimum step stride
  // whenever n >= 2 * stride. Visits every swath 0..n-1 exactly once.
  function orderSkipTrack(n, stride) {
    const k = Math.max(1, Math.floor(stride));
    if (n <= 1 || k <= 1) return Array.from({ length: n }, (_, i) => i);
    if (n < 2 * k) {
      if (n === 2) return [0, 1];
      const h = Math.floor(n / 2), out = [];
      if (n % 2 === 1) {
        for (let j = 0; j < h; j++) out.push(j, j + h + 1);
        out.push(h);
      } else {
        for (let j = h - 1; j >= 0; j--) out.push(j, j + h);
      }
      return out;
    }
    if (n === 2 * k) {
      const out = [];
      for (let j = k - 1; j >= 0; j--) out.push(j, j + k);
      return out;
    }
    const m = Math.floor(n / (2 * k + 1));
    const base = Math.floor(n / m), rem = n % m;
    const sizes = Array.from({ length: m }, (_, b) => base + (b < rem ? 1 : 0));
    for (let b = 0; b < m - 1; b++) {
      if (sizes[b] % 2 === 0) { sizes[b] -= 1; sizes[m - 1] += 1; }
    }
    const out = [];
    let off = 0;
    for (let b = 0; b < m; b++) {
      const B = sizes[b], h = Math.floor(B / 2);
      if (B % 2 === 1) {
        for (let j = 0; j < h; j++) out.push(off + j, off + j + h + 1);
        out.push(off + h);
      } else {
        for (let j = 0; j < h; j++) out.push(off + j, off + j + h);
      }
      off += B;
    }
    return out;
  }

  // Clamped cubic B-spline (degree 3) utilities for C^2 headland turns.
  const GL4_X = [-0.8611363115940526, -0.3399810435848563, 0.3399810435848563, 0.8611363115940526];
  const GL4_W = [0.3478548451374538, 0.6521451548625461, 0.6521451548625461, 0.3478548451374538];

  function chordClampedKnots(P) {
    const k = 3, n = P.length - 1;
    const d = [0];
    for (let i = 0; i < n; i++) {
      d.push(d[i] + Math.max(1e-9, Math.hypot(P[i + 1][0] - P[i][0], P[i + 1][1] - P[i][1])));
    }
    const tot = d[n], t = d.map((v) => v / tot);
    const U = [0, 0, 0, 0];
    for (let j = 1; j <= n - k; j++) U.push((t[j] + t[j + 1] + t[j + 2]) / 3);
    U.push(1, 1, 1, 1);
    return U;
  }

  function bsplineDerivs(P, U) {
    const n = P.length - 1;
    const Q = new Array(n);
    for (let i = 0; i < n; i++) {
      const denom = U[i + 4] - U[i + 1];
      Q[i] = [3 * (P[i + 1][0] - P[i][0]) / denom, 3 * (P[i + 1][1] - P[i][1]) / denom];
    }
    const U1 = U.slice(1, -1);
    const R = new Array(n - 1);
    for (let i = 0; i < n - 1; i++) {
      const denom = U1[i + 3] - U1[i + 1];
      R[i] = [2 * (Q[i + 1][0] - Q[i][0]) / denom, 2 * (Q[i + 1][1] - Q[i][1]) / denom];
    }
    const U2 = U1.slice(1, -1);
    return { Q, U1, R, U2 };
  }

  function deBoor(pts, deg, knots, t) {
    const nn = pts.length - 1;
    let sp;
    if (t >= knots[knots.length - 1]) sp = nn;
    else if (t <= knots[0]) sp = deg;
    else {
      sp = deg;
      while (sp < nn && knots[sp + 1] <= t) sp++;
    }
    const dx = new Array(deg + 1), dy = new Array(deg + 1);
    for (let j = 0; j <= deg; j++) {
      dx[j] = pts[sp - deg + j][0];
      dy[j] = pts[sp - deg + j][1];
    }
    for (let r = 1; r <= deg; r++) {
      for (let j = deg; j >= r; j--) {
        const i = sp - deg + j;
        const denom = knots[i + deg + 1 - r] - knots[i];
        const a = denom === 0 ? 0 : (t - knots[i]) / denom;
        dx[j] = (1 - a) * dx[j - 1] + a * dx[j];
        dy[j] = (1 - a) * dy[j - 1] + a * dy[j];
      }
    }
    return [dx[deg], dy[deg]];
  }

  function evalBSplinePeak(P, U, perSpan) {
    const n = P.length - 1;
    const { Q, U1, R, U2 } = bsplineDerivs(P, U);
    let kmax = 0;
    for (let sp = 3; sp <= n; sp++) {
      const a = U[sp], b = U[sp + 1];
      if (b - a <= 1e-12) continue;
      const steps = sp === n ? perSpan + 1 : perSpan;
      for (let j = 0; j < steps; j++) {
        const t = j === perSpan ? b : a + (b - a) * j / perSpan;
        const c1 = deBoor(Q, 2, U1, t);
        const c2 = deBoor(R, 1, U2, t);
        const speed = Math.hypot(c1[0], c1[1]);
        const kap = speed > 1e-12 ? Math.abs((c1[0] * c2[1] - c1[1] * c2[0]) / (speed * speed * speed)) : 1e9;
        if (kap > kmax) kmax = kap;
      }
    }
    return kmax;
  }

  function evalBSplineLength(P, U) {
    const n = P.length - 1;
    const { Q, U1 } = bsplineDerivs(P, U);
    let total = 0;
    for (let sp = 3; sp <= n; sp++) {
      const a = U[sp], b = U[sp + 1];
      if (b - a <= 1e-12) continue;
      const mid = 0.5 * (a + b), half = 0.5 * (b - a);
      let s = 0;
      for (let q = 0; q < 4; q++) {
        const c1 = deBoor(Q, 2, U1, mid + half * GL4_X[q]);
        s += GL4_W[q] * Math.hypot(c1[0], c1[1]);
      }
      total += half * s;
    }
    return total;
  }

  function addStaggerCtrl(P, dx, D, step) {
    if (dx > 1e-6) {
      const nSeg = Math.max(1, Math.ceil(dx / step));
      const pre = [];
      for (let i = 0; i < nSeg; i++) pre.push([dx * i / nSeg, 0]);
      return pre.concat(P);
    }
    if (dx < -1e-6) {
      const nSeg = Math.max(1, Math.ceil(-dx / step));
      const post = [];
      for (let i = 0; i < nSeg; i++) post.push([dx * (i + 1) / nSeg, D]);
      return P.concat(post);
    }
    return P;
  }

  // Convex C^2 cubic B-spline U-turn control polygon: 3 collinear entry points on
  // y=0 and 3 collinear exit points on y=D enforce exact kappa(0)=kappa(1)=0.
  function buildConvexCtrl(D, Rc, dx) {
    const x0 = Math.max(0, dx);
    const Reff = Math.min(Rc, 0.5 * D);
    const gap = D - 2 * Reff;
    const nq = 4, dth = 0.5 * Math.PI / nq;
    const rCirc = Reff / Math.cos(0.5 * dth);
    const chordArc = 2 * Reff * Math.tan(0.5 * dth);
    const xc = x0 + 2.5 * chordArc;
    const P = [[x0, 0], [x0 + 0.75 * chordArc, 0], [x0 + 1.5 * chordArc, 0]];
    for (let j = 0; j < nq; j++) {
      const ang = -0.5 * Math.PI + (j + 0.5) * dth;
      P.push([xc + rCirc * Math.cos(ang), Reff + rCirc * Math.sin(ang)]);
    }
    if (gap > 0.7 * chordArc) {
      const nb = Math.max(2, Math.round(gap / chordArc));
      const xVert = xc + rCirc * Math.cos(0.5 * dth);
      for (let j = 1; j < nb; j++) P.push([xVert, Reff + gap * j / nb]);
    }
    for (let j = 0; j < nq; j++) {
      const ang = (j + 0.5) * dth;
      P.push([xc + rCirc * Math.cos(ang), (D - Reff) + rCirc * Math.sin(ang)]);
    }
    P.push([x0 + 1.5 * chordArc, D], [x0 + 0.75 * chordArc, D], [x0, D]);
    const Ps = addStaggerCtrl(P, dx, D, chordArc);
    return { P: Ps, U: chordClampedKnots(Ps) };
  }

  // Symmetric flared (omega) C^2 cubic B-spline turnaround for tight gaps D <= 2.15r.
  function buildOmegaCtrl(D, Rbig, Lf, dx) {
    const x0 = Math.max(0, dx);
    const flare = Rbig - 0.5 * D;
    const nArc = 8, dth = Math.PI / nArc;
    const rCirc = Rbig / Math.cos(0.5 * dth);
    const chordArc = 2 * Rbig * Math.tan(0.5 * dth);
    const xS0 = x0 + 1.8 * chordArc;
    const xc = xS0 + Lf;
    const nS = Math.max(3, Math.round(Lf / chordArc));
    const sBot = [];
    for (let j = 1; j <= nS; j++) {
      const u = j / (nS + 1);
      sBot.push([xS0 + Lf * u, -0.5 * flare * (1 - Math.cos(Math.PI * u))]);
    }
    const P = [[x0, 0], [x0 + 0.9 * chordArc, 0], [xS0, 0]].concat(sBot);
    for (let j = 0; j < nArc; j++) {
      const ang = -0.5 * Math.PI + (j + 0.5) * dth;
      P.push([xc + rCirc * Math.cos(ang), 0.5 * D + rCirc * Math.sin(ang)]);
    }
    for (let j = sBot.length - 1; j >= 0; j--) P.push([sBot[j][0], D - sBot[j][1]]);
    P.push([xS0, D], [x0 + 0.9 * chordArc, D], [x0, D]);
    const Ps = addStaggerCtrl(P, dx, D, chordArc);
    return { P: Ps, U: chordClampedKnots(Ps) };
  }

  const c2ShapeCache = new Map();

  function solveC2TurnLocal(D, r, dx) {
    const klim = 0.99 / r;
    if (D >= 2.05 * r) {
      const rcMax = Math.min(0.5 * D, 1.35 * r);
      const hiC = buildConvexCtrl(D, rcMax, dx);
      if (evalBSplinePeak(hiC.P, hiC.U, 10) <= klim) {
        let lo = r, hi = rcMax;
        for (let it = 0; it < 14; it++) {
          const mid = 0.5 * (lo + hi);
          const mC = buildConvexCtrl(D, mid, dx);
          if (evalBSplinePeak(mC.P, mC.U, 10) <= klim) hi = mid;
          else lo = mid;
        }
        return { kind: 'convex', rc: hi, ctrl: buildConvexCtrl(D, hi, dx) };
      }
    }
    let best = null;
    const rbFactors = [1.15, 1.25, 1.40, 1.60, 1.85];
    for (let f = 0; f < rbFactors.length; f++) {
      const Rbig = Math.max(rbFactors[f] * r, 0.5 * D + 0.15 * r);
      const LfHi = Math.max(4.0 * Rbig, 4.5 * r);
      const hiO = buildOmegaCtrl(D, Rbig, LfHi, dx);
      if (evalBSplinePeak(hiO.P, hiO.U, 10) > klim) continue;
      let lo = 0.4 * r, hi = LfHi;
      for (let it = 0; it < 14; it++) {
        const mid = 0.5 * (lo + hi);
        const mO = buildOmegaCtrl(D, Rbig, mid, dx);
        if (evalBSplinePeak(mO.P, mO.U, 10) <= klim) hi = mid;
        else lo = mid;
      }
      const fin = buildOmegaCtrl(D, Rbig, hi, dx);
      const km = evalBSplinePeak(fin.P, fin.U, 12);
      if (km <= 0.998 / r) {
        const len = evalBSplineLength(fin.P, fin.U);
        if (!best || len < best.len) best = { kind: 'omega', rb: Rbig, lf: hi, len, ctrl: fin };
      }
    }
    return best;
  }

  function wrapAngle(a) {
    let x = (a + Math.PI) % (2 * Math.PI);
    if (x < 0) x += 2 * Math.PI;
    return x - Math.PI;
  }

  // Continuous-curvature C^2 cubic B-spline turnaround between antiparallel swath
  // end pose a and next swath start pose b, enforcing kappa(0)=kappa(1)=0 and
  // |kappa(t)| <= 1/r everywhere.
  function c2BSplineTurn(a, b, r, sampleStep) {
    const ux = Math.cos(a.th), uy = Math.sin(a.th);
    const nx = -uy, ny = ux;
    const rx = b.x - a.x, ry = b.y - a.y;
    const dx = rx * ux + ry * uy;
    const dy = rx * nx + ry * ny;
    const signY = dy >= 0 ? 1 : -1;
    const D = Math.max(Math.abs(dy), 1e-3 * r);

    const key = Math.round((D / r) * 1000);
    let shape = c2ShapeCache.get(key);
    if (!shape) {
      const solved = solveC2TurnLocal(D / r, 1, 0) || { kind: 'convex', rc: Math.max(1.0, D / (2 * r)) };
      shape = solved.kind === 'convex'
        ? { kind: 'convex', rc: solved.rc }
        : { kind: 'omega', rb: solved.rb, lf: solved.lf };
      if (c2ShapeCache.size > 512) c2ShapeCache.clear();
      c2ShapeCache.set(key, shape);
    }

    let ctrl = shape.kind === 'convex'
      ? buildConvexCtrl(D, shape.rc * r, dx)
      : buildOmegaCtrl(D, shape.rb * r, shape.lf * r, dx);
    let kind = shape.kind;
    if (evalBSplinePeak(ctrl.P, ctrl.U, 12) > 0.999 / r) {
      const exact = solveC2TurnLocal(D, r, dx);
      ctrl = exact.ctrl;
      kind = exact.kind;
    }

    const { P, U } = ctrl;
    const n = P.length - 1;
    const { Q, U1, R, U2 } = bsplineDerivs(P, U);
    const length = evalBSplineLength(P, U);
    const step = sampleStep || 0.2;
    const perSpan = Math.min(24, Math.max(12, Math.ceil((length / Math.max(1, n - 2)) / step)));

    const points = [];
    let kmax = 0, sAcc = 0, prevX = 0, prevY = 0;
    let kStart = 0, kEnd = 0, thStart = a.th, thEnd = b.th;

    for (let sp = 3; sp <= n; sp++) {
      const tA = U[sp], tB = U[sp + 1];
      if (tB - tA <= 1e-12) continue;
      const count = sp === n ? perSpan + 1 : perSpan;
      for (let j = 0; j < count; j++) {
        const t = j === perSpan ? tB : tA + (tB - tA) * j / perSpan;
        const c0 = deBoor(P, 3, U, t);
        const c1 = deBoor(Q, 2, U1, t);
        const c2 = deBoor(R, 1, U2, t);
        const speed = Math.hypot(c1[0], c1[1]);
        const kapLocal = speed > 1e-12 ? (c1[0] * c2[1] - c1[1] * c2[0]) / (speed * speed * speed) : 0;
        const kappa = signY * kapLocal;
        const lx = c0[0], ly = signY * c0[1];
        const wx = a.x + lx * ux + ly * nx;
        const wy = a.y + lx * uy + ly * ny;
        const wdx = c1[0] * ux + signY * c1[1] * nx;
        const wdy = c1[0] * uy + signY * c1[1] * ny;
        const th = Math.atan2(wdy, wdx);
        if (points.length > 0) sAcc += Math.hypot(wx - prevX, wy - prevY);
        if (points.length === 0) { kStart = kappa; thStart = th; }
        kEnd = kappa; thEnd = th;
        if (Math.abs(kappa) > kmax) kmax = Math.abs(kappa);
        points.push({ x: wx, y: wy, th, s: sAcc, kappa });
        prevX = wx; prevY = wy;
      }
    }

    return {
      word: kind === 'convex' ? 'C2-U' : 'C2-F',
      kind,
      length,
      points,
      kmax,
      kStart,
      kEnd,
      tanErrStart: Math.abs(wrapAngle(thStart - a.th)),
      tanErrEnd: Math.abs(wrapAngle(thEnd - b.th)),
    };
  }

  function dubinsCurvatureSegs(c, r) {
    const segs = [];
    let s = 0;
    for (let i = 0; i < 3; i++) {
      const len = c.tpq[i] * r;
      if (len <= 1e-9) continue;
      const ch = c.word[i];
      const kappa = ch === 'L' ? 1 / r : ch === 'R' ? -1 / r : 0;
      segs.push({ s0: s, s1: s + len, kappa });
      s += len;
    }
    return segs;
  }

  // Turn from pose a to pose b: {word, length, points}.
  function turn(a, b, r, type, step) {
    if (type === 'rs') {
      const c = ReedsShepp.candidates(a, b, r)[0];
      return { word: c.word, length: c.length, points: ReedsShepp.samplePath(a, c.segs, r, step) };
    }
    const c = DubinsCore.shortestPath(a, b, r);
    return { word: c.word, length: c.length, points: DubinsCore.samplePath(a, c.word, c.tpq, r, step) };
  }

  const inside = (poly, p) => poly.every((a, i) => {
    const b = poly[(i + 1) % poly.length];
    return (b.x - a.x) * (p.y - a.y) - (b.y - a.y) * (p.x - a.x) >= -1e-6 * Math.hypot(b.x - a.x, b.y - a.y);
  });

  // opts: {width, headland, radius, objective: 'count' | 'length' | 'coverage' |
  // 'manual', angle (rad, used if manual), pattern, turns: 'dubins' | 'rs',
  // angleStep (rad), sampleStep, c2TightTurn (bool)}
  function plan(field, opts) {
    const { width: w, headland, radius, objective, pattern, turns: type } = opts;
    const inner = mainland(field, headland);
    if (!inner.length) return { inner, swaths: [], turns: [] };
    const angle = objective === 'manual' ? opts.angle
      : bestAngle(inner, w, objective, opts.angleStep || DEG);
    const poly = inner.map((p) => rotate(p, -angle));
    const flat = swathsRotated(poly, w);
    if (!flat.length) return { inner, angle, swaths: [], turns: [] };

    const useC2 = !!opts.c2TightTurn;
    const stride = useC2 ? Math.max(1, Math.ceil(2 * radius / w)) : 1;
    const seq = useC2 ? orderSkipTrack(flat.length, stride) : order(flat.length, pattern);

    // The travel direction alternates along the route.
    const swaths = seq.map((index, i) => {
      const s = flat[index], forward = i % 2 === 0, th = forward ? angle : angle + Math.PI;
      const a = rotate({ x: forward ? s.x0 : s.x1, y: s.y }, angle);
      const b = rotate({ x: forward ? s.x1 : s.x0, y: s.y }, angle);
      return { index, start: { ...a, th }, end: { ...b, th }, length: s.x1 - s.x0 };
    });
    const turns = [];
    let straight = 0, outside = 0;
    let dubinsTurnLength = 0, maxK = 0, maxEndK = 0, maxTanErr = 0, convexCount = 0, omegaCount = 0;
    const dubinsTurns = useC2 ? [] : null;
    for (let i = 1; i < swaths.length; i++) {
      const a = swaths[i - 1].end, b = swaths[i].start;
      const t = useC2
        ? c2BSplineTurn(a, b, radius, opts.sampleStep || 0.2)
        : turn(a, b, radius, type, opts.sampleStep || 0.2);
      t.leaves = !t.points.every((p) => inside(field, p));
      if (t.leaves) outside++;
      straight += Math.hypot(b.x - a.x, b.y - a.y);
      turns.push(t);
      if (useC2) {
        if (t.kmax > maxK) maxK = t.kmax;
        const endK = Math.max(Math.abs(t.kStart), Math.abs(t.kEnd));
        if (endK > maxEndK) maxEndK = endK;
        const tanErr = Math.max(t.tanErrStart, t.tanErrEnd);
        if (tanErr > maxTanErr) maxTanErr = tanErr;
        if (t.kind === 'convex') convexCount++; else omegaCount++;
        const dc = DubinsCore.shortestPath(a, b, radius);
        dubinsTurnLength += dc.length;
        dubinsTurns.push({ word: dc.word, length: dc.length, tpq: dc.tpq, segs: dubinsCurvatureSegs(dc, radius) });
      }
    }
    const swathLength = totalLength(flat);
    const turnLength = turns.reduce((s, t) => s + t.length, 0);
    const out = {
      inner, angle, swaths, turns, outside,
      swathLength, turnLength,
      pathLength: swathLength + turnLength,
      inPlaceLength: swathLength + straight,
      coverage: coverage(poly, flat, w),
      mainlandRatio: area(inner) / area(field),
    };
    if (useC2) {
      out.c2 = {
        stride,
        ratioRW: radius / w,
        kappaLimit: 1 / radius,
        kappaMax: maxK,
        maxEndpointKappa: maxEndK,
        maxTangentError: maxTanErr,
        convexCount,
        omegaCount,
        dubinsTurnLength,
        dubinsPathLength: swathLength + dubinsTurnLength,
        dubinsTurns,
      };
    }
    return out;
  }

  return { area, isConvex, mainland, swathsRotated, coverage, cost, bestAngle, order, orderSkipTrack, turn, c2BSplineTurn, plan };
})();
