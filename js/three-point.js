// Shortest Dubins or Reeds-Shepp path through three points, with given headings
// at the first and last points and a free heading at the middle point. No DOM
// access.
//
// Dubins problem: Z. Chen and T. Shima, "Shortest Dubins paths through three
// points," Automatica, 105, 2019. The candidate middle headings are the zeros
// of polynomials obtained from formula (8) of the paper, together with the
// headings of the degenerate types (Lemma 3).
//
// Reeds-Shepp problem: X. Zhou, W. Zhang, L. Li, H. Gao, D. Zhang, Z. Zhang,
// Z. Li, and Q. Lei, "MIPLP: A Mixed-Integer Piecewise-Linear Programming
// Path-Planning Approach for the Three-Point Reeds-Shepp Problem," Drones,
// vol. 10, no. 6, art. 408, 2026. Rather than solving a mixed-integer
// piecewise-linear program, the sum of the two exact analytic Reeds-Shepp leg
// lengths is minimized over the middle heading via uniform sampling, geometric
// seed headings, and one-dimensional Brent refinement.
//
// Requires dubins-core.js and path-to-circle.js (and reeds-shepp.js for
// solveReedsShepp).

const ThreePoint = (() => {
  const PI = Math.PI, TAU = 2 * Math.PI;
  const { WORDS, words } = PathToCircle;
  const RS_GRID = 240;

  // Headings at mid if it lies on a turning circle of the start or goal.
  function arcHeadings(p0, mid, p1, r) {
    const out = [];
    for (const { x, y, th } of [p0, p1]) {
      for (const s of [1, -1]) {
        const cx = x - s * r * Math.sin(th), cy = y + s * r * Math.cos(th);
        if (Math.abs(Math.hypot(mid.x - cx, mid.y - cy) - r) < 1e-9 * r) {
          out.push(Math.atan2(mid.y - cy, mid.x - cx) + s * Math.PI / 2);
        }
      }
    }
    return out;
  }

  // ---- Polynomial-based method of Chen and Shima (2019), Section 4 ----

  // Headings from the degenerate types of Lemma 3. Each condition has the form
  // A cos(th) + B sin(th) = C. Units of r, middle point at the origin.
  function lemmaHeadings(ends) {
    const out = [];
    const solveTrig = (A, B, C) => {
      const h = Math.hypot(A, B);
      if (h < 1e-12 || Math.abs(C) > h * (1 + 1e-9)) return;
      const base = Math.atan2(B, A), d = Math.acos(Math.max(-1, Math.min(1, C / h)));
      out.push(base + d, base - d);
    };
    for (const e of ends) {
      out.push(e.th);                                               // S
      for (const s of [1, -1]) {
        const cx = e.x - s * Math.sin(e.th), cy = e.y + s * Math.cos(e.th);
        const d2 = cx * cx + cy * cy;
        // C: the middle point lies on the end circle.
        if (Math.abs(Math.sqrt(d2) - 1) < 1e-9) out.push(Math.atan2(-cy, -cx) + s * PI / 2);
        // CC: the middle circle of the opposite direction touches the end circle.
        // Its center is -s (-sin th, cos th), at distance 2r.
        solveTrig(2 * s * cy, -2 * s * cx, 4 - d2 - 1);
        // Arc at the end point, straight segment through the middle point.
        for (const k of [1, -1]) solveTrig(cy, -cx, k);
        // Straight segment at the end point, arc at the middle point:
        // the distance from the middle circle center to the end line is r.
        const nx = -Math.sin(e.th), ny = Math.cos(e.th), off = -(nx * e.x + ny * e.y);
        for (const k of [1, -1]) solveTrig(s * ny, -s * nx, k - off);
      }
    }
    return out;
  }

  // Roots of the polynomial with real coefficients c[0] + ... + c[n] z^n
  // (simultaneous Aberth iteration).
  function polyRoots(c) {
    const n = c.length - 1;
    if (n < 1) return [];
    const lead = c[n];
    const radius = Math.pow(Math.hypot(c[0][0], c[0][1]) / Math.hypot(lead[0], lead[1]), 1 / n) || 1;
    const z = Array.from({ length: n }, (_, i) => [radius * Math.cos(TAU * i / n + 0.4), radius * Math.sin(TAU * i / n + 0.4)]);
    const div = (a, b) => { const d = b[0] * b[0] + b[1] * b[1]; return [(a[0] * b[0] + a[1] * b[1]) / d, (a[1] * b[0] - a[0] * b[1]) / d]; };
    for (let it = 0; it < 80; it++) {
      let moved = 0;
      for (let i = 0; i < n; i++) {
        let p = lead, dp = [0, 0];
        for (let k = n - 1; k >= 0; k--) {
          dp = [dp[0] * z[i][0] - dp[1] * z[i][1] + p[0], dp[0] * z[i][1] + dp[1] * z[i][0] + p[1]];
          p = [p[0] * z[i][0] - p[1] * z[i][1] + c[k][0], p[0] * z[i][1] + p[1] * z[i][0] + c[k][1]];
        }
        if (p[0] === 0 && p[1] === 0) continue;
        const w = div(p, dp);
        let sx = 0, sy = 0;
        for (let j = 0; j < n; j++) {
          if (j === i) continue;
          const v = div([1, 0], [z[i][0] - z[j][0], z[i][1] - z[j][1]]);
          sx += v[0]; sy += v[1];
        }
        const step = div(w, [1 - (w[0] * sx - w[1] * sy), -(w[0] * sy + w[1] * sx)]);
        if (!Number.isFinite(step[0]) || !Number.isFinite(step[1])) continue;
        z[i] = [z[i][0] - step[0], z[i][1] - step[1]];
        moved = Math.max(moved, Math.hypot(step[0], step[1]));
      }
      if (moved < 1e-14) break;
    }
    return z;
  }

  const SAMPLES = 32, DEGREE = 10;
  const COS = Array.from({ length: SAMPLES }, (_, i) => Math.cos(i * TAU / SAMPLES));
  const SIN = Array.from({ length: SAMPLES }, (_, i) => Math.sin(i * TAU / SAMPLES));

  // Real zeros in [0, 2 pi) of a trigonometric polynomial given by its values
  // at SAMPLES equally spaced angles. With z = exp(i th) it is an ordinary
  // polynomial in z whose roots on the unit circle are the zeros.
  function trigZeros(values) {
    const re = [], im = [];
    let max = 0;
    for (let k = 0; k <= DEGREE; k++) {
      let a = 0, b = 0;
      for (let i = 0; i < SAMPLES; i++) {
        const j = (k * i) % SAMPLES;
        a += values[i] * COS[j]; b -= values[i] * SIN[j];
      }
      re.push(a / SAMPLES); im.push(b / SAMPLES);
      max = Math.max(max, Math.abs(a / SAMPLES), Math.abs(b / SAMPLES));
    }
    if (!(max > 0)) return [];
    let deg = DEGREE;
    while (deg > 0 && Math.hypot(re[deg], im[deg]) < 1e-12 * max) deg--;
    if (!deg) return [];
    const c = [];
    for (let k = -deg; k <= deg; k++) c.push([re[Math.abs(k)], k < 0 ? -im[-k] : im[k]]);
    return polyRoots(c).filter(([x, y]) => Math.abs(Math.hypot(x, y) - 1) < 0.02).map(([x, y]) => Math.atan2(y, x));
  }

  // Zeros of formula (8) for the 18 types. For each side, the quantity
  // g = cos(phi - th) / cos(alpha / 2) satisfies a quadratic
  // a2 g^2 + a1 g + a0 = 0 whose coefficients are trigonometric polynomials,
  // and (8) states that g1 = g2 or g1 = -g2 (after squaring). The polynomial in
  // th is the resultant of the two quadratics.
  function formulaHeadings(ends) {
    const out = [];
    for (const s of [1, -1]) {                       // direction of the middle arc
      const side = (e) => {
        const list = [];
        for (const t of ['CSC', 'CSC2', 'CCC']) {
          const se = t === 'CSC' ? s : t === 'CSC2' ? -s : s;
          const cx = e.x - se * Math.sin(e.th), cy = e.y + se * Math.cos(e.th);
          // Circles of CCC must be at most 4r apart.
          if (t === 'CCC' && Math.hypot(cx, cy) > 5) continue;
          const k = t === 'CCC' ? 0 : s - se, q = [];
          for (let i = 0; i < SAMPLES; i++) {
            const X = -(cx * COS[i] + cy * SIN[i]), Y = cx * SIN[i] - cy * COS[i] + s;
            const D = X * X + Y * Y;
            q.push(t === 'CCC' ? [D * (16 - D), 0, -16 * X * X] : [D, -2 * k * Y, k * k - X * X]);
          }
          list.push({ q, linear: k !== 0 });
        }
        return list;
      };
      const left = side(ends[0]), right = side(ends[1]);
      for (const p of left) {
        for (const q of right) {
          for (const sign of p.linear && q.linear ? [1, -1] : [1]) {
            const values = p.q.map(([a2, a1, a0], i) => {
              const b2 = q.q[i][0], b1 = sign * q.q[i][1], b0 = q.q[i][2];
              const e = a2 * b0 - a0 * b2;
              if (!p.linear && !q.linear) return e;
              return e * e - (a2 * b1 - a1 * b2) * (a1 * b0 - a0 * b1);
            });
            out.push(...trigZeros(values));
          }
        }
      }
    }
    return out;
  }

  // Candidate middle headings of the paper (steps 1 and 2), each with its two
  // shortest legs, sorted by total length (step 3). p0, p1: {x, y, th};
  // mid: {x, y}.
  function candidates(p0, mid, p1, r) {
    const ends = [p0, p1].map((p) => ({ x: (p.x - mid.x) / r, y: (p.y - mid.y) / r, th: p.th }));
    const headings = lemmaHeadings(ends).concat(formulaHeadings(ends));
    const shortest = (all) => {
      let best = null;
      for (const w of WORDS) if (all[w] && (!best || all[w].length < best.length)) best = { word: w, ...all[w] };
      return best;
    };
    const out = [];
    // A degenerate heading lies where the length jumps; rounding can put it on
    // the far side, so its close neighbors are evaluated too.
    for (const th of headings.flatMap((h) => [h, h - 1e-9, h + 1e-9, h - 1e-7, h + 1e-7])) {
      const m = { x: mid.x, y: mid.y, th };
      const a = shortest(words(p0, m, r)), b = shortest(words(m, p1, r));
      if (!a || !b) continue;
      out.push({ words: [a.word, b.word], heading: DubinsCore.mod2pi(th), length: a.length + b.length, tpq: [a.tpq, b.tpq] });
    }
    out.sort((a, b) => a.length - b.length);
    const kept = [];
    for (const c of out) if (kept.every((k) => angDist(k.heading, c.heading) > 0.01)) kept.push(c);
    return kept;
  }

  // One-dimensional Brent minimization on [a, b] (parabolic steps with
  // golden-section fallback for non-smooth kinks).
  function brentMin(f, a, b, tol = 1e-10, maxIter = 60) {
    const CGOLD = 0.3819660112501051;
    const ZEPS = 1e-14;
    let x = a + CGOLD * (b - a), w = x, v = x;
    let fx = f(x), fw = fx, fv = fx;
    let d = 0, e = 0;
    for (let iter = 0; iter < maxIter; iter++) {
      const xm = 0.5 * (a + b);
      const tol1 = tol * Math.abs(x) + ZEPS;
      const tol2 = 2 * tol1;
      if (Math.abs(x - xm) <= tol2 - 0.5 * (b - a)) break;
      let useGolden = true;
      if (Math.abs(e) > tol1) {
        const r = (x - w) * (fx - fv);
        let q = (x - v) * (fx - fw);
        let p = (x - v) * q - (x - w) * r;
        q = 2 * (q - r);
        if (q > 0) p = -p; else q = -q;
        const etemp = e;
        e = d;
        if (Math.abs(p) < Math.abs(0.5 * q * etemp) && p > q * (a - x) && p < q * (b - x)) {
          d = p / q;
          const u = x + d;
          if (u - a < tol2 || b - u < tol2) d = x < xm ? tol1 : -tol1;
          useGolden = false;
        }
      }
      if (useGolden) {
        e = x >= xm ? a - x : b - x;
        d = CGOLD * e;
      }
      const u = Math.abs(d) >= tol1 ? x + d : x + (d >= 0 ? tol1 : -tol1);
      const fu = f(u);
      if (fu <= fx) {
        if (u >= x) a = x; else b = x;
        v = w; fv = fw; w = x; fw = fx; x = u; fx = fu;
      } else {
        if (u < x) a = u; else b = u;
        if (fu <= fw || w === x) { v = w; fv = fw; w = u; fw = fu; }
        else if (fu <= fv || v === x || v === w) { v = u; fv = fu; }
      }
    }
    return [x, fx];
  }

  function advanceSeg(pose, seg, r) {
    const [l, s] = seg;
    let { x, y, th } = pose;
    if (l === 'S') {
      x += s * r * Math.cos(th);
      y += s * r * Math.sin(th);
    } else {
      const k = l === 'L' ? 1 : -1;
      x += k * r * (Math.sin(th + k * s) - Math.sin(th));
      y -= k * r * (Math.cos(th + k * s) - Math.cos(th));
      th += k * s;
    }
    return { x, y, th };
  }

  function traceCusps(p0, leg1, midPose, leg2, r) {
    const cusps = [];
    const EPS = 1e-6;
    let pose = { x: p0.x, y: p0.y, th: p0.th };
    let prevDir = 0;
    for (const seg of leg1.segs) {
      if (Math.abs(seg[1]) <= EPS) { pose = advanceSeg(pose, seg, r); continue; }
      const dir = seg[1] > 0 ? 1 : -1;
      if (prevDir && dir !== prevDir) cusps.push({ x: pose.x, y: pose.y, atMid: false });
      pose = advanceSeg(pose, seg, r);
      prevDir = dir;
    }
    pose = { x: midPose.x, y: midPose.y, th: midPose.th };
    let firstOnLeg2 = true;
    for (const seg of leg2.segs) {
      if (Math.abs(seg[1]) <= EPS) { pose = advanceSeg(pose, seg, r); continue; }
      const dir = seg[1] > 0 ? 1 : -1;
      if (prevDir && dir !== prevDir) cusps.push({ x: pose.x, y: pose.y, atMid: firstOnLeg2 });
      pose = advanceSeg(pose, seg, r);
      prevDir = dir;
      firstOnLeg2 = false;
    }
    return cusps;
  }

  function angDist(a, b) {
    const d = Math.abs(DubinsCore.mod2pi(a) - DubinsCore.mod2pi(b));
    return Math.min(d, TAU - d);
  }

  // Shortest three-point Reeds-Shepp path from p0 through p1 (free heading) to
  // p2 with minimum turning radius r. p0, p2: {x, y, th}; p1: {x, y}.
  function solveReedsShepp(p0, p1, p2, r, extraSeeds = []) {
    const pose = (th) => ({ x: p1.x, y: p1.y, th });
    const shortestLeg = (a, b) => {
      const c = ReedsShepp.candidates(a, b, r);
      return c.length ? c[0] : null;
    };
    const cost = (th) => {
      const m = pose(th);
      const a = shortestLeg(p0, m), b = shortestLeg(m, p2);
      return a && b ? a.length + b.length : Infinity;
    };

    const step = TAU / RS_GRID;
    const curve = new Array(RS_GRID);
    const samples = [];
    for (let i = 0; i < RS_GRID; i++) {
      const th = i * step;
      const v = cost(th);
      curve[i] = v;
      samples.push({ th, v });
    }

    // Add geometric seed headings where non-smooth or isolated minima can sit.
    const rawSeeds = [p0.th, p0.th + PI, p2.th, p2.th + PI, ...extraSeeds];
    if (Math.hypot(p1.x - p0.x, p1.y - p0.y) > 1e-12) {
      const a01 = Math.atan2(p1.y - p0.y, p1.x - p0.x);
      rawSeeds.push(a01, a01 + PI);
    }
    if (Math.hypot(p2.x - p1.x, p2.y - p1.y) > 1e-12) {
      const a12 = Math.atan2(p2.y - p1.y, p2.x - p1.x);
      rawSeeds.push(a12, a12 + PI);
    }
    if (Math.hypot(p2.x - p0.x, p2.y - p0.y) > 1e-12) {
      const a02 = Math.atan2(p2.y - p0.y, p2.x - p0.x);
      rawSeeds.push(a02, a02 + PI);
    }
    for (const th of arcHeadings(p0, p1, p2, r)) rawSeeds.push(th, th + PI);
    if (typeof ReedsShepp.freeHeadingCandidates === 'function') {
      for (const c of ReedsShepp.freeHeadingCandidates(p0, p1, r)) rawSeeds.push(c.heading, c.heading + PI);
      for (const c of ReedsShepp.freeHeadingCandidates(p2, p1, r)) rawSeeds.push(c.heading, c.heading + PI);
    }

    // Merge unique geometric seeds into the circular sample list.
    for (const s of rawSeeds) {
      if (!Number.isFinite(s)) continue;
      const th = DubinsCore.mod2pi(s);
      if (samples.every((p) => angDist(p.th, th) > 1e-7)) {
        samples.push({ th, v: cost(th) });
      }
    }
    samples.sort((a, b) => a.th - b.th);

    // Collect local minima on the circular merged sample list, collapsing
    // flat plateaus (e.g., coincident poses with constant cost) so we never
    // run redundant refinements on floating-point jitter.
    const M = samples.length;
    const minIndices = [];
    for (let i = 0; i < M; i++) {
      const cur = samples[i];
      if (cur.v === Infinity) continue;
      const prev = samples[(i + M - 1) % M];
      const next = samples[(i + 1) % M];
      if (cur.v > prev.v + 1e-12 || cur.v > next.v + 1e-12) continue;
      if (Math.abs(cur.v - prev.v) < 1e-11 && minIndices.length && minIndices[minIndices.length - 1] === i - 1) continue;
      minIndices.push(i);
    }
    // Sort by sample value and refine the top 16 local minima.
    minIndices.sort((ia, ib) => samples[ia].v - samples[ib].v);
    const topIndices = minIndices.slice(0, 16);

    const rawSols = [];
    const refineInterval = (a, b, seedTh, seedV) => {
      let [x, fx] = brentMin(cost, a, b, 1e-12, 70);
      if (seedV < fx) { x = seedTh; fx = seedV; }
      if (!Number.isFinite(fx)) return null;
      return { x, fx };
    };

    for (const i of topIndices) {
      const cur = samples[i];
      const prev = samples[(i + M - 1) % M];
      const next = samples[(i + 1) % M];
      const a = prev.th < cur.th ? prev.th : prev.th - TAU;
      const b = next.th > cur.th ? next.th : next.th + TAU;
      // Split into two halves around cur.th to catch narrow adjacent dips.
      const left = refineInterval(a, cur.th, cur.th, cur.v);
      const right = refineInterval(cur.th, b, cur.th, cur.v);
      const picks = [];
      if (left && !(left.x - a < 1e-5 && left.fx >= cur.v - 1e-9)) picks.push(left);
      if (right && !(b - right.x < 1e-5 && right.fx >= cur.v - 1e-9)) {
        if (!picks.length || angDist(picks[0].x, right.x) > 1e-4) picks.push(right);
      }
      if (!picks.length) picks.push({ x: cur.th, fx: cur.v });

      for (const pk of picks) {
        const heading = DubinsCore.mod2pi(pk.x);
        const m = pose(heading);
        const leg1 = shortestLeg(p0, m), leg2 = shortestLeg(m, p2);
        if (!leg1 || !leg2) continue;
        const cusps = traceCusps(p0, leg1, m, leg2, r);
        rawSols.push({
          heading,
          length: leg1.length + leg2.length,
          leg1,
          leg2,
          words: [leg1.word || '--', leg2.word || '--'],
          reversals: cusps.length,
          cusps,
        });
      }
    }

    if (!rawSols.length) {
      let bestSample = null;
      for (const s of samples) if (s.v < Infinity && (!bestSample || s.v < bestSample.v)) bestSample = s;
      if (bestSample) {
        const heading = DubinsCore.mod2pi(bestSample.th);
        const m = pose(heading);
        const leg1 = shortestLeg(p0, m), leg2 = shortestLeg(m, p2);
        if (leg1 && leg2) {
          const cusps = traceCusps(p0, leg1, m, leg2, r);
          rawSols.push({
            heading, length: leg1.length + leg2.length, leg1, leg2,
            words: [leg1.word || '--', leg2.word || '--'], reversals: cusps.length, cusps,
          });
        }
      }
    }

    rawSols.sort((a, b) => a.length - b.length);

    // Keep distinct local minima (sorted by length, global optimum first).
    const rsCands = [];
    for (const s of rawSols) {
      const dup = rsCands.some((k) => {
        const d = angDist(k.heading, s.heading);
        if (d < 1e-3) return true;
        return d < 0.05 && k.words[0] === s.words[0] && k.words[1] === s.words[1];
      });
      if (!dup) rsCands.push(s);
    }

    const best = rsCands[0] || null;
    if (!best) return null;
    return {
      heading: best.heading,
      length: best.length,
      leg1: best.leg1,
      leg2: best.leg2,
      words: best.words,
      reversals: best.reversals,
      cusps: best.cusps,
      candidates: rsCands,
      curve,
    };
  }

  return { candidates, solveReedsShepp };
})();
