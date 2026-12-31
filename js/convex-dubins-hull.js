// Shortest closed convex C^1 curves of curvature at most 1/r enclosing a
// planar point set (J.-D. Boissonnat and S. Lazard, "Convex hulls of bounded
// curvature", CCCG 1996).
//
// Proposition 3 of the paper: the hull is the Minkowski sum of the disk of
// radius r and a polygon Q of minimal perimeter that meets every disk of
// radius r centred at a vertex of the Euclidean convex hull. Theorem 16: Q is
// obtained from a convex programme, solved here by a barrier interior-point
// method with a computed lower bound on the optimal value.

(function (root) {
  'use strict';

  const TAU = 2 * Math.PI;
  const EPS = 1e-12;

  function dist(a, b) {
    return Math.hypot(a.x - b.x, a.y - b.y);
  }

  function dist2(a, b) {
    const dx = a.x - b.x, dy = a.y - b.y;
    return dx * dx + dy * dy;
  }

  function cross(o, a, b) {
    return (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x);
  }

  function clamp(v, lo, hi) {
    return v < lo ? lo : v > hi ? hi : v;
  }

  function normAngle(a) {
    let x = a % TAU;
    if (x < 0) x += TAU;
    return x;
  }

  function ccwSweep(a0, a1) {
    let d = (a1 - a0) % TAU;
    if (d < 0) d += TAU;
    return d;
  }

  // Strict counterclockwise convex hull (Andrew's monotone chain).
  function convexHull(points) {
    if (!points || points.length === 0) return [];
    const sorted = points
      .map((p) => ({ x: +p.x, y: +p.y }))
      .sort((a, b) => (a.x !== b.x ? a.x - b.x : a.y - b.y));

    const pts = [];
    for (let i = 0; i < sorted.length; i++) {
      if (pts.length === 0 || dist(sorted[i], pts[pts.length - 1]) > 1e-11) {
        pts.push(sorted[i]);
      }
    }
    if (pts.length <= 2) return pts;

    const lower = [];
    for (let i = 0; i < pts.length; i++) {
      while (lower.length >= 2 && cross(lower[lower.length - 2], lower[lower.length - 1], pts[i]) <= 1e-12) {
        lower.pop();
      }
      lower.push(pts[i]);
    }
    const upper = [];
    for (let i = pts.length - 1; i >= 0; i--) {
      while (upper.length >= 2 && cross(upper[upper.length - 2], upper[upper.length - 1], pts[i]) <= 1e-12) {
        upper.pop();
      }
      upper.push(pts[i]);
    }
    lower.pop();
    upper.pop();
    const hull = lower.concat(upper);
    // All input points collinear: return the two extreme endpoints.
    if (hull.length < 2) return [pts[0], pts[pts.length - 1]];
    return hull;
  }

  function polygonPerimeter(verts) {
    const n = verts.length;
    if (n <= 1) return 0;
    if (n === 2) return 2 * dist(verts[0], verts[1]);
    let s = 0;
    for (let i = 0; i < n; i++) {
      s += dist(verts[i], verts[(i + 1) % n]);
    }
    return s;
  }

  function circleFrom2(a, b) {
    return {
      cx: 0.5 * (a.x + b.x),
      cy: 0.5 * (a.y + b.y),
      r: 0.5 * dist(a, b),
    };
  }

  function circleFrom3(a, b, c) {
    const ax = a.x, ay = a.y, bx = b.x, by = b.y, cx = c.x, cy = c.y;
    const d = 2 * (ax * (by - cy) + bx * (cy - ay) + cx * (ay - by));
    if (Math.abs(d) < 1e-14) return null;
    const a2 = ax * ax + ay * ay;
    const b2 = bx * bx + by * by;
    const c2 = cx * cx + cy * cy;
    const ux = (a2 * (by - cy) + b2 * (cy - ay) + c2 * (ay - by)) / d;
    const uy = (a2 * (cx - bx) + b2 * (ax - cx) + c2 * (bx - ax)) / d;
    return { cx: ux, cy: uy, r: Math.hypot(ax - ux, ay - uy) };
  }

  function inCircle(c, p, tol) {
    return Math.hypot(p.x - c.cx, p.y - c.cy) <= c.r + tol;
  }

  // Exact minimum enclosing circle (incremental Welzl on hull vertices).
  function minEnclosingCircle(points) {
    const verts = convexHull(points);
    const n = verts.length;
    if (n === 0) return { cx: 0, cy: 0, r: 0 };
    if (n === 1) return { cx: verts[0].x, cy: verts[0].y, r: 0 };
    if (n === 2) return circleFrom2(verts[0], verts[1]);

    // Deterministic Fisher-Yates shuffle (LCG) for O(n) expected performance.
    const pts = verts.slice();
    let seed = 1337 + 31 * n;
    for (let i = n - 1; i > 0; i--) {
      seed = (seed * 1103515245 + 12345) & 0x7fffffff;
      const j = seed % (i + 1);
      const tmp = pts[i];
      pts[i] = pts[j];
      pts[j] = tmp;
    }

    let c = { cx: pts[0].x, cy: pts[0].y, r: 0 };
    for (let i = 1; i < n; i++) {
      if (inCircle(c, pts[i], 1e-12)) continue;
      c = { cx: pts[i].x, cy: pts[i].y, r: 0 };
      for (let j = 0; j < i; j++) {
        if (inCircle(c, pts[j], 1e-12)) continue;
        c = circleFrom2(pts[i], pts[j]);
        for (let k = 0; k < j; k++) {
          if (inCircle(c, pts[k], 1e-12)) continue;
          const c3 = circleFrom3(pts[i], pts[j], pts[k]);
          if (c3) c = c3;
        }
      }
    }
    return c;
  }

  // Closest point on segment [a, b] to point p.
  function closestOnSegment(p, a, b) {
    const dx = b.x - a.x, dy = b.y - a.y;
    const len2 = dx * dx + dy * dy;
    if (len2 < 1e-24) return { x: a.x, y: a.y };
    const t = clamp(((p.x - a.x) * dx + (p.y - a.y) * dy) / len2, 0, 1);
    return { x: a.x + t * dx, y: a.y + t * dy };
  }

  // Distance from point p to compact convex polygon K (given by CCW vertices).
  function distToConvexPolygon(p, poly) {
    const n = poly.length;
    if (n === 0) return Infinity;
    if (n === 1) return dist(p, poly[0]);
    if (n === 2) return dist(p, closestOnSegment(p, poly[0], poly[1]));
    let inside = true;
    let best = Infinity;
    for (let i = 0; i < n; i++) {
      const a = poly[i], b = poly[(i + 1) % n];
      if (cross(a, b, p) < -1e-12) inside = false;
      const d = dist(p, closestOnSegment(p, a, b));
      if (d < best) best = d;
    }
    return inside ? 0 : best;
  }

  function simplify(poly, r) {
    const K = poly.slice();
    for (let i = 0; K.length > 1 && i < K.length; i++) {
      const a = K[(i + K.length - 1) % K.length], c = K[i], b = K[(i + 1) % K.length];
      const flat = K.length > 2 && dist(c, closestOnSegment(c, a, b)) < 1e-8 * r;
      if (dist(a, c) < 1e-7 * r || flat) {
        K.splice(i, 1);
        i = Math.max(-1, i - 2);
      }
    }
    return K;
  }

  // Cholesky solve of the symmetric positive definite system H x = b
  // (row-major n x n, overwritten). Returns false if a pivot is not positive.
  function cholSolve(H, b, n) {
    for (let j = 0; j < n; j++) {
      let d = H[j * n + j];
      for (let k = 0; k < j; k++) d -= H[j * n + k] * H[j * n + k];
      if (!(d > 0)) return false;
      d = Math.sqrt(d);
      H[j * n + j] = d;
      for (let i = j + 1; i < n; i++) {
        let s = H[i * n + j];
        for (let k = 0; k < j; k++) s -= H[i * n + k] * H[j * n + k];
        H[i * n + j] = s / d;
      }
    }
    for (let i = 0; i < n; i++) {
      let s = b[i];
      for (let k = 0; k < i; k++) s -= H[i * n + k] * b[k];
      b[i] = s / H[i * n + i];
    }
    for (let i = n - 1; i >= 0; i--) {
      let s = b[i];
      for (let k = i + 1; k < n; k++) s -= H[k * n + i] * b[k];
      b[i] = s / H[i * n + i];
    }
    return true;
  }

  // Theorem 16 of Boissonnat and Lazard: minimise
  //   f(q_1, ..., q_n) = sum_j |q_j - q_{j+1}|  subject to  q_j in D_j,
  // with D_j the disk of radius r about hull vertex v_j. The paper proposes an
  // interior-point method. Here the logarithmic barrier of each second-order
  // cone is minimised analytically over its slack, which leaves the smooth
  // convex term phi(e) = w - log(1 + w), w = sqrt(1 + t^2 |e|^2), per edge e,
  // plus -log(r^2 - |q_j - v_j|^2) per disk. Newton steps, increasing t.
  // The barrier gradient p_j = t e_j / (1 + w) has |p_j| < 1, so
  //   sum_j [ p_j . (v_j - v_{j+1}) - r |p_j - p_{j-1}| ]
  // is a lower bound on the minimum; it certifies the accuracy of the result.
  function solveInnerPolygon(verts, r) {
    const n = verts.length, N = 2 * n;
    // Unit of length r, origin at the vertex mean.
    let mx = 0, my = 0;
    for (const v of verts) { mx += v.x / n; my += v.y / n; }
    const V = verts.map((v) => [(v.x - mx) / r, (v.y - my) / r]);
    let size = 0;
    for (const v of V) size = Math.max(size, Math.hypot(v[0], v[1]));
    const x = new Float64Array(N);
    for (let i = 0; i < n; i++) {
      const d = Math.hypot(V[i][0], V[i][1]) || 1;
      const s = Math.min(0.5, d) / d;
      x[2 * i] = V[i][0] * (1 - s);
      x[2 * i + 1] = V[i][1] * (1 - s);
    }

    // Change of the barrier function along step s * dx (computed as a sum of
    // differences, which keeps accuracy when t is large).
    function delta(t, dx, s) {
      let sum = 0;
      for (let i = 0; i < n; i++) {
        const j = (i + 1) % n;
        const ex = x[2 * i] - x[2 * j], ey = x[2 * i + 1] - x[2 * j + 1];
        const fx = s * (dx[2 * i] - dx[2 * j]), fy = s * (dx[2 * i + 1] - dx[2 * j + 1]);
        const w0 = Math.sqrt(1 + t * t * (ex * ex + ey * ey));
        const w1 = Math.sqrt(1 + t * t * ((ex + fx) * (ex + fx) + (ey + fy) * (ey + fy)));
        const dw = t * t * (2 * (ex * fx + ey * fy) + fx * fx + fy * fy) / (w0 + w1);
        sum += dw - Math.log1p(dw / (1 + w0));
        const ux = x[2 * i] - V[i][0], uy = x[2 * i + 1] - V[i][1];
        const vx = s * dx[2 * i], vy = s * dx[2 * i + 1];
        const g0 = 1 - ux * ux - uy * uy;
        const dg = -(2 * (ux * vx + uy * vy) + vx * vx + vy * vy);
        if (g0 + dg <= 0) return Infinity;
        sum -= Math.log1p(dg / g0);
      }
      return sum;
    }

    function certificate(t) {
      let primal = 0, dual = 0;
      const p = [];
      for (let i = 0; i < n; i++) {
        const j = (i + 1) % n;
        const ex = x[2 * i] - x[2 * j], ey = x[2 * i + 1] - x[2 * j + 1];
        const w = Math.sqrt(1 + t * t * (ex * ex + ey * ey));
        p.push([t * ex / (1 + w), t * ey / (1 + w)]);
        primal += Math.hypot(ex, ey);
      }
      for (let i = 0; i < n; i++) {
        const j = (i + 1) % n, h = (i + n - 1) % n;
        dual += p[i][0] * (V[i][0] - V[j][0]) + p[i][1] * (V[i][1] - V[j][1]);
        dual -= Math.hypot(p[i][0] - p[h][0], p[i][1] - p[h][1]);
      }
      return { primal, dual };
    }

    let best = null;
    const tEnd = 1e12 * n / Math.max(1, size);
    for (let t = 1; ; t *= 8) {
      for (let it = 0; it < 60; it++) {
        const g = new Float64Array(N), H = new Float64Array(N * N);
        for (let i = 0; i < n; i++) {
          const j = (i + 1) % n;
          const ex = x[2 * i] - x[2 * j], ey = x[2 * i + 1] - x[2 * j + 1];
          const w = Math.sqrt(1 + t * t * (ex * ex + ey * ey));
          const c = t * t / (1 + w), k = c * c / w;
          const hxx = c - k * ex * ex, hxy = -k * ex * ey, hyy = c - k * ey * ey;
          g[2 * i] += c * ex; g[2 * i + 1] += c * ey;
          g[2 * j] -= c * ex; g[2 * j + 1] -= c * ey;
          for (const [a, b, sg] of [[i, i, 1], [j, j, 1], [i, j, -1], [j, i, -1]]) {
            H[2 * a * N + 2 * b] += sg * hxx;
            H[2 * a * N + 2 * b + 1] += sg * hxy;
            H[(2 * a + 1) * N + 2 * b] += sg * hxy;
            H[(2 * a + 1) * N + 2 * b + 1] += sg * hyy;
          }
          const ux = x[2 * i] - V[i][0], uy = x[2 * i + 1] - V[i][1];
          const q = 2 / (1 - ux * ux - uy * uy);
          g[2 * i] += q * ux; g[2 * i + 1] += q * uy;
          H[2 * i * N + 2 * i] += q + q * q * ux * ux;
          H[2 * i * N + 2 * i + 1] += q * q * ux * uy;
          H[(2 * i + 1) * N + 2 * i] += q * q * ux * uy;
          H[(2 * i + 1) * N + 2 * i + 1] += q + q * q * uy * uy;
        }
        let dx = null;
        for (let ridge = 0; ridge < 12 && !dx; ridge++) {
          const A = H.slice(), b = g.map((v) => -v);
          if (ridge) {
            for (let i = 0; i < N; i++) A[i * N + i] *= 1 + Math.pow(10, ridge - 14);
          }
          if (cholSolve(A, b, N)) dx = b;
        }
        if (!dx) break;
        let slope = 0;
        for (let i = 0; i < N; i++) slope += g[i] * dx[i];
        if (-slope < 1e-10) break;
        let s = 1;
        while (s > 1e-12 && !(delta(t, dx, s) <= 0.25 * s * slope)) s *= 0.5;
        if (s <= 1e-12) break;
        for (let i = 0; i < N; i++) x[i] += s * dx[i];
      }
      const c = certificate(t);
      if (!best) best = { primal: c.primal, dual: c.dual, x: x.slice() };
      if (c.dual > best.dual) best.dual = c.dual;
      if (c.primal <= best.primal) { best.primal = c.primal; best.x = x.slice(); }
      if (t >= tEnd || best.primal - best.dual <= 1e-11 * (best.primal + TAU)) break;
    }

    // q_j lies strictly inside D_j, so the convex hull of the q_j is feasible.
    const q = [];
    for (let i = 0; i < n; i++) q.push({ x: mx + r * best.x[2 * i], y: my + r * best.x[2 * i + 1] });
    // Remove the numerically flat or repeated vertices left by the barrier
    // (changes of order 1e-8 r).
    const centers = simplify(convexHull(q), r);
    return {
      centers,
      q,
      gap: Math.max(0, polygonPerimeter(centers) - r * best.dual),
      dualBound: r * best.dual,
    };
  }

  // Construct exact closed C^1 offset boundary partial(K + B_r) from CCW vertices
  // of K. Returns { elements, arcs, segments, length, regime }.
  function buildOffsetCurve(centers, r) {
    const k = centers.length;
    if (k === 0) {
      return { elements: [], arcs: [], segments: [], length: 0, regime: 'empty' };
    }
    if (k === 1) {
      const c = centers[0];
      const arc = {
        type: 'arc',
        cx: c.x,
        cy: c.y,
        r,
        a0: 0,
        a1: TAU,
        sweep: TAU,
        length: TAU * r,
        p0: { x: c.x + r, y: c.y },
        p1: { x: c.x + r, y: c.y },
      };
      return {
        elements: [arc],
        arcs: [arc],
        segments: [],
        length: TAU * r,
        regime: 'mec',
      };
    }

    if (k === 2) {
      const c0 = centers[0], c1 = centers[1];
      const dx = c1.x - c0.x, dy = c1.y - c0.y;
      const segLen = Math.hypot(dx, dy);
      if (segLen < 1e-12) return buildOffsetCurve([c0], r);
      const alpha = Math.atan2(dy, dx);
      const n0 = normAngle(alpha - Math.PI / 2);
      const n1 = normAngle(alpha + Math.PI / 2);
      const ux0 = Math.cos(n0), uy0 = Math.sin(n0);
      const ux1 = Math.cos(n1), uy1 = Math.sin(n1);

      const arc0 = {
        type: 'arc',
        cx: c0.x,
        cy: c0.y,
        r,
        a0: n1,
        a1: n1 + Math.PI,
        sweep: Math.PI,
        length: Math.PI * r,
        p0: { x: c0.x + r * ux1, y: c0.y + r * uy1 },
        p1: { x: c0.x + r * ux0, y: c0.y + r * uy0 },
      };
      const seg0 = {
        type: 'segment',
        p0: { x: c0.x + r * ux0, y: c0.y + r * uy0 },
        p1: { x: c1.x + r * ux0, y: c1.y + r * uy0 },
        nx: ux0,
        ny: uy0,
        angle: alpha,
        length: segLen,
      };
      const arc1 = {
        type: 'arc',
        cx: c1.x,
        cy: c1.y,
        r,
        a0: n0,
        a1: n0 + Math.PI,
        sweep: Math.PI,
        length: Math.PI * r,
        p0: { x: c1.x + r * ux0, y: c1.y + r * uy0 },
        p1: { x: c1.x + r * ux1, y: c1.y + r * uy1 },
      };
      const seg1 = {
        type: 'segment',
        p0: { x: c1.x + r * ux1, y: c1.y + r * uy1 },
        p1: { x: c0.x + r * ux1, y: c0.y + r * uy1 },
        nx: ux1,
        ny: uy1,
        angle: normAngle(alpha + Math.PI),
        length: segLen,
      };
      return {
        elements: [arc0, seg0, arc1, seg1],
        arcs: [arc0, arc1],
        segments: [seg0, seg1],
        length: 2 * segLen + TAU * r,
        regime: 'arc-tangent',
      };
    }

    // General k >= 3 convex polygon K.
    const normals = [];
    const edgeLens = [];
    const edgeAngles = [];
    for (let i = 0; i < k; i++) {
      const a = centers[i], b = centers[(i + 1) % k];
      const dx = b.x - a.x, dy = b.y - a.y;
      const L = Math.hypot(dx, dy);
      edgeLens.push(L);
      edgeAngles.push(Math.atan2(dy, dx));
      // Outward unit normal for CCW polygon: rotate edge direction by -pi/2.
      normals.push(normAngle(Math.atan2(-dx, dy)));
    }

    const elements = [];
    const arcs = [];
    const segments = [];
    let totalLen = 0;

    for (let i = 0; i < k; i++) {
      const prevN = normals[(i - 1 + k) % k];
      const currN = normals[i];
      const sweep = ccwSweep(prevN, currN);
      const c = centers[i];
      const p0 = { x: c.x + r * Math.cos(prevN), y: c.y + r * Math.sin(prevN) };
      const p1 = { x: c.x + r * Math.cos(currN), y: c.y + r * Math.sin(currN) };
      if (sweep > 1e-12) {
        const arc = {
          type: 'arc',
          cx: c.x,
          cy: c.y,
          r,
          a0: prevN,
          a1: prevN + sweep,
          sweep,
          length: r * sweep,
          p0,
          p1,
        };
        elements.push(arc);
        arcs.push(arc);
        totalLen += arc.length;
      }

      const nextC = centers[(i + 1) % k];
      const ux = Math.cos(currN), uy = Math.sin(currN);
      const sp0 = p1;
      const sp1 = { x: nextC.x + r * ux, y: nextC.y + r * uy };
      const seg = {
        type: 'segment',
        p0: sp0,
        p1: sp1,
        nx: ux,
        ny: uy,
        angle: edgeAngles[i],
        length: edgeLens[i],
      };
      elements.push(seg);
      segments.push(seg);
      totalLen += seg.length;
    }

    return {
      elements,
      arcs,
      segments,
      length: totalLen,
      regime: 'arc-tangent',
    };
  }

  // Sample closed curve into polyline points for rendering or geometry checks.
  function sampleCurve(curve, arcStep) {
    const step = arcStep || 0.05;
    const pts = [];
    if (!curve || !curve.elements || curve.elements.length === 0) return pts;
    for (let i = 0; i < curve.elements.length; i++) {
      const el = curve.elements[i];
      if (el.type === 'arc') {
        const n = Math.max(8, Math.ceil(el.sweep / step));
        for (let j = 0; j < n; j++) {
          const a = el.a0 + (el.sweep * j) / n;
          pts.push({ x: el.cx + el.r * Math.cos(a), y: el.cy + el.r * Math.sin(a) });
        }
      } else {
        pts.push({ x: el.p0.x, y: el.p0.y });
      }
    }
    if (pts.length > 0) pts.push({ x: pts[0].x, y: pts[0].y });
    return pts;
  }

  // Main solver: given planar points S and minimum turning radius r > 0.
  function solve(points, r) {
    const pts = (points || []).map((p) => ({ x: +p.x, y: +p.y }));
    const hull = convexHull(pts);
    const euclidLen = polygonPerimeter(hull);
    const mec = minEnclosingCircle(hull);
    const minkowski = buildOffsetCurve(hull, r);

    if (hull.length === 0) {
      return {
        r,
        points: pts,
        hull: [],
        mec,
        innerCenters: [],
        optimal: buildOffsetCurve([], r),
        minkowski,
        euclidLength: 0,
        minkowskiLength: 0,
        optimalLength: 0,
        savedVsMinkowski: 0,
        regime: 'empty',
        activeVertices: [],
        dualityGap: 0,
      };
    }

    // Regime 1: Minimum enclosing circle covers S when r >= R_MEC.
    if (hull.length === 1 || r >= mec.r - 1e-11) {
      const center = { x: mec.cx, y: mec.cy };
      const optimal = buildOffsetCurve([center], r);
      const activeVertices = hull.filter((v) => Math.abs(dist(v, center) - r) <= Math.max(1e-3 * r, 1e-3));
      return {
        r,
        points: pts,
        hull,
        mec,
        innerCenters: [center],
        optimal,
        minkowski,
        euclidLength: euclidLen,
        minkowskiLength: minkowski.length,
        optimalLength: optimal.length,
        savedVsMinkowski: Math.max(0, minkowski.length - optimal.length),
        regime: 'mec',
        activeVertices,
        dualityGap: 0,
      };
    }

    // Regime 2: r < R_MEC -> unique shortest convex bounded-curvature hull C* = K* + B_r.
    const solved = solveInnerPolygon(hull, r);
    const optimal = buildOffsetCurve(solved.centers, r);

    // Identify hull vertices lying on the boundary of C* (touching an arc).
    const activeTol = Math.max(1e-3 * r, 1e-3);
    const activeVertices = hull.filter((v) => Math.abs(distToConvexPolygon(v, solved.centers) - r) <= activeTol);

    return {
      r,
      points: pts,
      hull,
      mec,
      innerCenters: solved.centers,
      optimal,
      minkowski,
      euclidLength: euclidLen,
      minkowskiLength: minkowski.length,
      optimalLength: optimal.length,
      savedVsMinkowski: Math.max(0, minkowski.length - optimal.length),
      regime: optimal.regime,
      activeVertices,
      dualityGap: solved.gap,
    };
  }

  // Numerical verification of all geometric and optimality invariants.
  function verifySolution(sol) {
    const r = sol.r;
    const pts = sol.points;
    const K = sol.innerCenters;
    const curve = sol.optimal;

    // 1. Point enclosure: every p in S satisfies dist(p, K) <= r.
    let maxEnclosureErr = 0;
    for (let i = 0; i < pts.length; i++) {
      const err = distToConvexPolygon(pts[i], K) - r;
      if (err > maxEnclosureErr) maxEnclosureErr = err;
    }

    // 2. C^1 continuity (position and tangent continuity across every junction).
    let maxPosGap = 0;
    let maxTanGap = 0;
    const els = curve.elements;
    const nEl = els.length;
    function endPose(el, atEnd) {
      if (el.type === 'arc') {
        const ang = atEnd ? el.a1 : el.a0;
        return {
          x: el.cx + el.r * Math.cos(ang),
          y: el.cy + el.r * Math.sin(ang),
          tx: -Math.sin(ang),
          ty: Math.cos(ang),
        };
      }
      const p = atEnd ? el.p1 : el.p0;
      const dx = el.p1.x - el.p0.x, dy = el.p1.y - el.p0.y;
      const L = Math.hypot(dx, dy) || 1;
      return { x: p.x, y: p.y, tx: dx / L, ty: dy / L };
    }
    for (let i = 0; i < nEl; i++) {
      const e0 = els[i];
      const e1 = els[(i + 1) % nEl];
      const pEnd = endPose(e0, true);
      const pStart = endPose(e1, false);
      const pg = Math.hypot(pEnd.x - pStart.x, pEnd.y - pStart.y);
      if (pg > maxPosGap) maxPosGap = pg;
      const dot = pEnd.tx * pStart.tx + pEnd.ty * pStart.ty;
      const crs = Math.abs(pEnd.tx * pStart.ty - pEnd.ty * pStart.tx);
      const tg = Math.atan2(crs, dot);
      if (tg > maxTanGap) maxTanGap = tg;
    }

    // 3. Curvature bound and convexity (total CCW sweep == 2*pi, all sweeps > 0).
    let maxKappa = 0;
    let totalSweep = 0;
    let convexOk = true;
    for (let i = 0; i < nEl; i++) {
      const el = els[i];
      if (el.type === 'arc') {
        const k = 1 / el.r;
        if (k > maxKappa) maxKappa = k;
        if (el.sweep <= 0) convexOk = false;
        totalSweep += el.sweep;
      }
    }
    if (nEl > 0 && Math.abs(totalSweep - TAU) > 1e-9) convexOk = false;

    // 4. Length inequalities.
    const euclidOk = sol.euclidLength <= sol.optimalLength + 1e-9;
    const minkOk = sol.optimalLength <= sol.minkowskiLength + 1e-9;
    const circleOk = nEl === 0 || sol.optimalLength >= TAU * r - 1e-9;

    const ok =
      maxEnclosureErr <= 1e-7 * r &&
      maxPosGap <= 1e-9 &&
      maxTanGap <= 1e-6 &&
      maxKappa <= 1 / r + 1e-9 &&
      convexOk &&
      euclidOk &&
      minkOk &&
      circleOk;

    return {
      ok,
      maxEnclosureErr,
      maxPosGap,
      maxTanGap,
      maxKappa,
      kappaBound: 1 / r,
      totalSweep,
      convexOk,
      euclidOk,
      minkOk,
      circleOk,
      dualityGap: sol.dualityGap,
    };
  }

  root.ConvexDubinsHull = {
    convexHull,
    polygonPerimeter,
    minEnclosingCircle,
    distToConvexPolygon,
    buildOffsetCurve,
    sampleCurve,
    solve,
    verifySolution,
  };
})(typeof window !== 'undefined' ? window : globalThis);
