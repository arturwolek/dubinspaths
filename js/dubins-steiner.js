// Curvature-constrained Steiner networks for three directed terminals:
// the Melzak-like construction over all eight turning-circle topologies, the
// limacon locus and the three-dimensional iteration of Kirszenblat et al.
// (2018), with Euclidean Steiner and Dubins spanning-tree comparisons.

const DubinsSteiner = (() => {
  const TAU = 2 * Math.PI;
  const THIRD = TAU / 3;
  const EPS = 1e-9;

  function mod2pi(a) {
    const m = ((a % TAU) + TAU) % TAU;
    return TAU - m < 1e-12 ? 0 : m;
  }

  function rot(vx, vy, ang) {
    const c = Math.cos(ang), s = Math.sin(ang);
    return { x: vx * c - vy * s, y: vx * s + vy * c };
  }

  function cross(ax, ay, bx, by) {
    return ax * by - ay * bx;
  }

  function dot(ax, ay, bx, by) {
    return ax * bx + ay * by;
  }

  // Center of the radius-r Dubins turning circle at directed terminal p.
  // sig = +1 selects the left (CCW) circle; sig = -1 selects the right (CW) circle.
  function circleCenter(p, r, sig) {
    return {
      x: p.x - sig * r * Math.sin(p.th),
      y: p.y + sig * r * Math.cos(p.th),
    };
  }

  // Exact CS branch from directed terminal p to junction q on circle sig.
  function csBranch(p, r, sig, q) {
    const c = circleCenter(p, r, sig);
    const dx = q.x - c.x, dy = q.y - c.y;
    const d = Math.hypot(dx, dy);
    if (d < r - 1e-7) return null;
    const dc = Math.max(d, r);
    const psi = Math.atan2(dy, dx);
    const gam = Math.acos(Math.min(1, r / dc));
    const phi0 = p.th - sig * (Math.PI / 2);
    const phit = psi - sig * gam;
    const beta = mod2pi(sig * (phit - phi0));
    const t = { x: c.x + r * Math.cos(phit), y: c.y + r * Math.sin(phit) };
    const segLen = Math.sqrt(Math.max(0, dc * dc - r * r));
    const arcLen = r * beta;
    const thOut = phit + sig * (Math.PI / 2);
    const u = segLen > 1e-9
      ? { x: (q.x - t.x) / segLen, y: (q.y - t.y) / segLen }
      : { x: Math.cos(thOut), y: Math.sin(thOut) };
    return {
      length: arcLen + segLen,
      arcLen,
      segLen,
      beta,
      c,
      t,
      phi0,
      phit,
      sig,
      u,
    };
  }

  // Circumcircle of three points (used for the auxiliary circle through c1, c2, m).
  function circumcircle(a, b, c) {
    const d = 2 * (a.x * (b.y - c.y) + b.x * (c.y - a.y) + c.x * (a.y - b.y));
    if (Math.abs(d) < 1e-12) return null;
    const a2 = a.x * a.x + a.y * a.y;
    const b2 = b.x * b.x + b.y * b.y;
    const c2 = c.x * c.x + c.y * c.y;
    const cx = (a2 * (b.y - c.y) + b2 * (c.y - a.y) + c2 * (a.y - b.y)) / d;
    const cy = (a2 * (c.x - b.x) + b2 * (a.x - c.x) + c2 * (b.x - a.x)) / d;
    return { cx, cy, R: Math.hypot(a.x - cx, a.y - cy) };
  }

  // Melzak-like construction for one turning-circle triple sigs = [s1, s2, s3]
  // and junction angles alphas (2*pi/3 in the unweighted case). Returns every
  // full solution (both Melzak points and both tangent lines).
  function topologySolutions(p1, p2, p3, r, sigs, alphas = [THIRD, THIRD, THIRD]) {
    const [s1, s2, s3] = sigs;
    const [a1, a2, a3] = alphas;
    const c1 = circleCenter(p1, r, s1);
    const c2 = circleCenter(p2, r, s2);
    const c3 = circleCenter(p3, r, s3);
    const sinA1 = Math.sin(a1), sinA2 = Math.sin(a2), sinA3 = Math.sin(a3);
    if (Math.abs(sinA3) < 1e-12) return [];

    const found = [];
    const scale = sinA2 / sinA3;
    const dPerp = -r * (s1 * sinA1 + s2 * sinA2) / sinA3;
    const h = dPerp - r * s3;
    const code = (s1 > 0 ? 'L' : 'R') + (s2 > 0 ? 'L' : 'R') + (s3 > 0 ? 'L' : 'R');
    const topology = s1 === s2 ? 'even' : 'odd';

    for (const eta of [1, -1]) {
      // Melzak point m completes triangle c1-c2-m with angles pi-a1 at c1 and pi-a2 at c2 (Eq. 31).
      const vm = rot(c2.x - c1.x, c2.y - c1.y, -eta * (Math.PI - a1));
      const m = { x: c1.x + scale * vm.x, y: c1.y + scale * vm.y };
      const dx = c3.x - m.x, dy = c3.y - m.y;
      const D = Math.hypot(dx, dy);
      if (D < Math.abs(h) + 1e-10) continue;

      const Phi = Math.atan2(dy, dx);
      const ratio = Math.max(-1, Math.min(1, -h / D));
      const asinVal = Math.asin(ratio);
      const branches = [Phi + asinVal, Phi + Math.PI - asinVal];

      for (const thW of branches) {
        // u3 points from t3 toward s'; w = -u3 points along the Simpson line m' -> t3.
        const u3 = { x: -Math.cos(thW), y: -Math.sin(thW) };
        const u1 = rot(u3.x, u3.y, eta * a2);
        const u2 = rot(u3.x, u3.y, -eta * a1);

        const t1 = { x: c1.x + s1 * r * u1.y, y: c1.y - s1 * r * u1.x };
        const t2 = { x: c2.x + s2 * r * u2.y, y: c2.y - s2 * r * u2.x };
        const t3 = { x: c3.x + s3 * r * u3.y, y: c3.y - s3 * r * u3.x };

        const denom = cross(u1.x, u1.y, u2.x, u2.y);
        if (Math.abs(denom) < 1e-12) continue;
        const dtx = t2.x - t1.x, dty = t2.y - t1.y;
        const l1 = cross(dtx, dty, u2.x, u2.y) / denom;
        const l2 = cross(dtx, dty, u1.x, u1.y) / denom;
        const sp = { x: t1.x + l1 * u1.x, y: t1.y + l1 * u1.y };

        const res3 = Math.abs(cross(sp.x - t3.x, sp.y - t3.y, u3.x, u3.y));
        const l3 = dot(sp.x - t3.x, sp.y - t3.y, u3.x, u3.y);
        if (res3 > 1e-6 || l1 < -1e-6 || l2 < -1e-6 || l3 < -1e-6) continue;

        const b1 = csBranch(p1, r, s1, sp);
        const b2 = csBranch(p2, r, s2, sp);
        const b3 = csBranch(p3, r, s3, sp);
        if (!b1 || !b2 || !b3) continue;

        const errT = Math.max(
          Math.hypot(b1.t.x - t1.x, b1.t.y - t1.y),
          Math.hypot(b2.t.x - t2.x, b2.t.y - t2.y),
          Math.hypot(b3.t.x - t3.x, b3.t.y - t3.y)
        );
        if (errT > 1e-4) continue;

        const length = b1.length + b2.length + b3.length;

        // Auxiliary point s on circumcircle of c1, c2, m and tangency point m' on Melzak circle.
        const shiftX = (r / (eta * sinA3)) * (s2 * u1.x - s1 * u2.x);
        const shiftY = (r / (eta * sinA3)) * (s2 * u1.y - s1 * u2.y);
        const sAux = { x: sp.x - shiftX, y: sp.y - shiftY };
        const mPrime = { x: m.x - dPerp * u3.y, y: m.y + dPerp * u3.x };
        const auxCircle = circumcircle(c1, c2, m);

        // Measured angles between outgoing rays (-u1, -u2, -u3) from s'.
        const ang = (a, b) => Math.acos(Math.max(-1, Math.min(1, dot(a.x, a.y, b.x, b.y))));
        const angles = [ang(b1.u, b2.u), ang(b2.u, b3.u), ang(b3.u, b1.u)];

        found.push({
          alphas: [a1, a2, a3],
          type: 'steiner',
          code,
          topology,
          sigs: [s1, s2, s3],
          eta,
          length,
          sp,
          sAux,
          m,
          mPrime,
          rm: Math.abs(dPerp),
          rs: Math.hypot(shiftX, shiftY),
          auxCircle,
          branches: [b1, b2, b3],
          angles,
        });
      }
    }
    return found;
  }

  // Shortest horizontal-plane solution for one circle triple.
  function solveTopology(p1, p2, p3, r, sigs, alphas = [THIRD, THIRD, THIRD]) {
    let best = null;
    for (const s of topologySolutions(p1, p2, p3, r, sigs, alphas)) {
      if (!best || s.length < best.length) best = s;
    }
    return best;
  }

  // Edge weights of Section 3 give the junction angles (Eq. 30).
  function anglesFromWeights(w) {
    const out = [];
    for (let i = 0; i < 3; i++) {
      const a = w[i], b = w[(i + 1) % 3], c = w[(i + 2) % 3];
      const cosv = (b * b + c * c - a * a) / (2 * b * c);
      if (!(cosv > -1 && cosv < 1)) return null;
      out.push(Math.PI - Math.acos(cosv));
    }
    return out;
  }

  // Section 3 of Kirszenblat et al.: terminals at heights z_i, each edge a
  // constant-gradient lift of its horizontal CS path, of length
  // sqrt(L_i^2 + (z_s - z_i)^2). Starting from a horizontal solution with 120
  // degree angles: (i) unroll each arc onto the line of the straight segment,
  // giving points p'_i at distance L_i from s'; (ii) place s' on the plane
  // through the three lifted points p'_i; (iii) take the weights
  // w_i = 1 / sqrt(1 + g_i^2) from the edge gradients g_i; (iv) solve the
  // weighted horizontal problem again; repeat until the length settles.
  function liftSolution(p1, p2, p3, r, start, tol = 1e-13) {
    const P = [p1, p2, p3];
    let sol = start, prev = Infinity, prevSp = { x: Infinity, y: Infinity };
    for (let it = 0; it < 400; it++) {
      const L = sol.branches.map((b) => b.length);
      const q = sol.branches.map((b) => ({ x: -b.length * b.u.x, y: -b.length * b.u.y }));
      // Barycentric coordinates of s' (the origin) in the triangle p'_1 p'_2 p'_3.
      const lam = [cross(q[1].x, q[1].y, q[2].x, q[2].y), cross(q[2].x, q[2].y, q[0].x, q[0].y),
        cross(q[0].x, q[0].y, q[1].x, q[1].y)];
      const sum = lam[0] + lam[1] + lam[2];
      if (Math.abs(sum) < 1e-12) return null;
      const z = (lam[0] * P[0].z + lam[1] * P[1].z + lam[2] * P[2].z) / sum;
      const edge = L.map((l, i) => Math.hypot(l, z - P[i].z));
      const length = edge[0] + edge[1] + edge[2];
      const moved = Math.hypot(sol.sp.x - prevSp.x, sol.sp.y - prevSp.y);
      prevSp = sol.sp;
      if (Math.abs(length - prev) <= tol * (1 + length) && moved < 1e-9) {
        // Residual of the vertical balance sum (z - z_i) / len_i = 0.
        const vres = Math.abs(edge.reduce((a, len, i) => a + (z - P[i].z) / len, 0));
        if (vres < 1e-5) {
          return Object.assign({}, sol, {
            planLength: sol.length, length, z, edgeLengths: edge, iterations: it,
            gradients: L.map((l, i) => (z - P[i].z) / l), vres,
          });
        }
      }
      prev = length;
      const al = anglesFromWeights(L.map((l, i) => l / edge[i]));
      if (!al) return null;
      let next = null, dmin = Infinity;
      for (const c of topologySolutions(p1, p2, p3, r, sol.sigs, al)) {
        if (c.eta !== sol.eta) continue;
        const d = Math.hypot(c.sp.x - sol.sp.x, c.sp.y - sol.sp.y);
        if (d < dmin) { dmin = d; next = c; }
      }
      if (!next) return null;
      sol = next;
    }
    return null;
  }

  // Theorem 1 limacon locus of potential Steiner points s' for fixed circles
  // (c1, s1) and (c2, s2) as the third terminal varies.
  function limaconCurve(c1, c2, s1, s2, r, eta, alphas = [THIRD, THIRD, THIRD], n = 240) {
    const [a1, a2] = alphas;
    const all = [];
    const feasible = [];
    let current = [];
    for (let k = 0; k <= n; k++) {
      const phi = (TAU * k) / n;
      const u3x = Math.cos(phi), u3y = Math.sin(phi);
      const u1 = rot(u3x, u3y, eta * a2);
      const u2 = rot(u3x, u3y, -eta * a1);
      const t1x = c1.x + s1 * r * u1.y, t1y = c1.y - s1 * r * u1.x;
      const t2x = c2.x + s2 * r * u2.y, t2y = c2.y - s2 * r * u2.x;
      const denom = cross(u1.x, u1.y, u2.x, u2.y);
      if (Math.abs(denom) < 1e-12) continue;
      const dtx = t2x - t1x, dty = t2y - t1y;
      const l1 = cross(dtx, dty, u2.x, u2.y) / denom;
      const l2 = cross(dtx, dty, u1.x, u1.y) / denom;
      const pt = { x: t1x + l1 * u1.x, y: t1y + l1 * u1.y };
      all.push(pt);
      if (l1 >= 0 && l2 >= 0) {
        current.push(pt);
      } else if (current.length) {
        feasible.push(current);
        current = [];
      }
    }
    if (current.length) feasible.push(current);
    return { all, feasible };
  }

  // Classical Euclidean Steiner tree (Fermat-Torricelli point via Melzak's construction).
  function euclideanSteiner(p1, p2, p3) {
    const pts = [p1, p2, p3];
    const d12 = Math.hypot(p2.x - p1.x, p2.y - p1.y);
    const d23 = Math.hypot(p3.x - p2.x, p3.y - p2.y);
    const d31 = Math.hypot(p1.x - p3.x, p1.y - p3.y);
    const triAngle = (a, b, c) => {
      if (a < 1e-12 || b < 1e-12) return Math.PI;
      return Math.acos(Math.max(-1, Math.min(1, (a * a + b * b - c * c) / (2 * a * b))));
    };
    const ang1 = triAngle(d12, d31, d23);
    const ang2 = triAngle(d12, d23, d31);
    const ang3 = triAngle(d23, d31, d12);

    if (ang1 >= THIRD - 1e-9) {
      return { sp: { x: p1.x, y: p1.y }, length: d12 + d31, degenerate: true, hubIndex: 0, segments: [[p1, p2], [p1, p3]] };
    }
    if (ang2 >= THIRD - 1e-9) {
      return { sp: { x: p2.x, y: p2.y }, length: d12 + d23, degenerate: true, hubIndex: 1, segments: [[p2, p1], [p2, p3]] };
    }
    if (ang3 >= THIRD - 1e-9) {
      return { sp: { x: p3.x, y: p3.y }, length: d23 + d31, degenerate: true, hubIndex: 2, segments: [[p3, p1], [p3, p2]] };
    }

    const v12x = p2.x - p1.x, v12y = p2.y - p1.y;
    const v13x = p3.x - p1.x, v13y = p3.y - p1.y;
    const eta = cross(v12x, v12y, v13x, v13y) >= 0 ? 1 : -1;
    const vm = rot(v12x, v12y, -eta * (Math.PI / 3));
    const m = { x: p1.x + vm.x, y: p1.y + vm.y };
    const L = Math.hypot(p3.x - m.x, p3.y - m.y);
    const u3 = { x: (m.x - p3.x) / L, y: (m.y - p3.y) / L };
    const u1 = rot(u3.x, u3.y, eta * THIRD);
    const u2 = rot(u3.x, u3.y, -eta * THIRD);
    const denom = cross(u1.x, u1.y, u2.x, u2.y);
    const l1 = cross(p2.x - p1.x, p2.y - p1.y, u2.x, u2.y) / denom;
    const sp = { x: p1.x + l1 * u1.x, y: p1.y + l1 * u1.y };
    return {
      sp,
      length: L,
      degenerate: false,
      hubIndex: -1,
      segments: [[p1, sp], [p2, sp], [p3, sp]],
    };
  }

  // Minimum curvature-constrained spanning tree over three directed terminals.
  // Follows Kirszenblat et al.'s two-terminal convention: a path from p_i to p_j
  // leaves p_i with tangent +vec(p_i) and arrives at p_j with tangent -vec(p_j).
  function dubinsSpanningTree(p1, p2, p3, r) {
    const pts = [p1, p2, p3];
    const pairEdge = (i, j) => {
      const a = pts[i], b = pts[j];
      const goal = { x: b.x, y: b.y, th: mod2pi(b.th + Math.PI) };
      const res = DubinsCore.shortestPath(a, goal, r);
      return { i, j, from: a, to: goal, word: res.word, tpq: res.tpq,
        length: Math.hypot(res.length, (a.z || 0) - (b.z || 0)) };
    };
    const edges = [pairEdge(0, 1), pairEdge(1, 2), pairEdge(2, 0)]
      .sort((a, b) => a.length - b.length);
    const chosen = [edges[0], edges[1]];
    const counts = [0, 0, 0];
    chosen.forEach((e) => { counts[e.i]++; counts[e.j]++; });
    const hubIndex = counts.indexOf(2);
    return {
      type: 'spanning',
      code: 'MST',
      topology: 'degenerate',
      length: chosen[0].length + chosen[1].length,
      edges: chosen,
      hubIndex,
    };
  }

  // Back-up for triples where the 120 degree starting solution of the paper's
  // iteration does not exist: damped Newton iteration on the same objective
  // sum_i sqrt(L_i(s')^2 + (z - z_i)^2), which the iteration minimises. The
  // stationary point is then rebuilt with the weighted construction.
  function newtonStart(P, r, sigs) {
    function grad(v) {
      const g = [0, 0, 0];
      let f = 0;
      const L = [];
      for (let i = 0; i < 3; i++) {
        const b = csBranch(P[i], r, sigs[i], { x: v[0], y: v[1] });
        if (!b || b.segLen < 1e-6 || Math.hypot(v[0] - b.c.x, v[1] - b.c.y) < r) return null;
        const len = Math.hypot(b.length, v[2] - P[i].z);
        g[0] += (b.length / len) * b.u.x;
        g[1] += (b.length / len) * b.u.y;
        g[2] += (v[2] - P[i].z) / len;
        f += len;
        L.push(b.length);
      }
      return { f, g, L };
    }
    const c = P.map((p, i) => circleCenter(p, r, sigs[i]));
    const mid = { x: (c[0].x + c[1].x + c[2].x) / 3, y: (c[0].y + c[1].y + c[2].y) / 3 };
    const pMid = { x: (P[0].x + P[1].x + P[2].x) / 3, y: (P[0].y + P[1].y + P[2].y) / 3 };
    const z0 = (P[0].z + P[1].z + P[2].z) / 3;
    const seeds = [mid, pMid];
    for (const q of c) seeds.push({ x: (q.x + mid.x) / 2, y: (q.y + mid.y) / 2 });
    for (const p of P) seeds.push({ x: p.x + 1.5 * r * Math.cos(p.th), y: p.y + 1.5 * r * Math.sin(p.th) });
    for (const seed of seeds) {
      let v = [seed.x, seed.y, z0], cur = grad(v);
      for (let it = 0; it < 60 && cur; it++) {
        const res = Math.hypot(...cur.g);
        if (res < 1e-10) break;
        const H = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
        let ok = true;
        for (let k = 0; k < 3 && ok; k++) {
          const w = v.slice();
          w[k] += 1e-6;
          const d = grad(w);
          if (!d) { ok = false; break; }
          for (let j = 0; j < 3; j++) H[j][k] = (d.g[j] - cur.g[j]) / 1e-6;
        }
        if (!ok) break;
        const det3 = (M) => M[0][0] * (M[1][1] * M[2][2] - M[1][2] * M[2][1])
          - M[0][1] * (M[1][0] * M[2][2] - M[1][2] * M[2][0])
          + M[0][2] * (M[1][0] * M[2][1] - M[1][1] * M[2][0]);
        const D = det3(H);
        let step = Math.abs(D) > 1e-12
          ? [0, 1, 2].map((k) => -det3(H.map((row, j) => row.map((x, i) => (i === k ? cur.g[j] : x)))) / D)
          : cur.g.map((x) => -x);
        if (step[0] * cur.g[0] + step[1] * cur.g[1] + step[2] * cur.g[2] > 0) step = cur.g.map((x) => -x);
        let a = Math.min(1, 1 / Math.hypot(...step)), next = null;
        for (; a > 1e-10; a /= 2) {
          const w = v.map((x, k) => x + a * step[k]);
          const d = grad(w);
          if (d && (d.f < cur.f - 1e-14 || Math.hypot(...d.g) < 0.5 * res)) { next = d; v = w; break; }
        }
        cur = next;
      }
      if (cur && Math.hypot(...cur.g) < 1e-8) {
        const al = anglesFromWeights(cur.L.map((l, i) => l / Math.hypot(l, v[2] - P[i].z)));
        if (al) {
          for (const s of topologySolutions(P[0], P[1], P[2], r, sigs, al)) {
            if (Math.hypot(s.sp.x - v[0], s.sp.y - v[1]) < 1e-4) return s;
          }
        }
        // Build directly from the converged 3D stationary point if Melzak reconstruction missed due to near-collinearity.
        const sp = { x: v[0], y: v[1] };
        const branches = P.map((p, i) => csBranch(p, r, sigs[i], sp));
        if (branches.every((b) => b)) {
          const edge = branches.map((b, i) => Math.hypot(b.length, v[2] - P[i].z));
          const code = (sigs[0] > 0 ? 'L' : 'R') + (sigs[1] > 0 ? 'L' : 'R') + (sigs[2] > 0 ? 'L' : 'R');
          const ang = (a, b) => Math.acos(Math.max(-1, Math.min(1, dot(a.x, a.y, b.x, b.y))));
          return {
            _directLifted: true,
            alphas: al || [THIRD, THIRD, THIRD],
            type: 'steiner',
            code,
            topology: sigs[0] === sigs[1] ? 'even' : 'odd',
            sigs: sigs.slice(),
            eta: 1,
            planLength: branches[0].length + branches[1].length + branches[2].length,
            length: edge[0] + edge[1] + edge[2],
            z: v[2],
            edgeLengths: edge,
            gradients: branches.map((b, i) => (v[2] - P[i].z) / b.length),
            iterations: 0,
            sp,
            sAux: sp,
            m: sp,
            mPrime: sp,
            rm: 0,
            rs: 0,
            auxCircle: null,
            branches,
            angles: [ang(branches[0].u, branches[1].u), ang(branches[1].u, branches[2].u), ang(branches[2].u, branches[0].u)],
          };
        }
      }
    }
    return null;
  }

  // Three-dimensional Euclidean Steiner tree: the planar construction in the
  // plane of the three terminals, mapped back through barycentric coordinates.
  function euclidean3D(p1, p2, p3) {
    const P = [p1, p2, p3];
    const d = (a, b) => Math.hypot(a.x - b.x, a.y - b.y, (a.z || 0) - (b.z || 0));
    const c = d(p1, p2), b = d(p1, p3), a = d(p2, p3);
    const cx = (b * b + c * c - a * a) / (2 * c || 1);
    const T = [{ x: 0, y: 0 }, { x: c, y: 0 }, { x: cx, y: Math.sqrt(Math.max(0, b * b - cx * cx)) }];
    const e = euclideanSteiner(T[0], T[1], T[2]);
    let sp = e.hubIndex >= 0 ? P[e.hubIndex] : null;
    if (!sp) {
      const l1 = T[2].y > 1e-12 ? e.sp.y / T[2].y : 0;
      const l2 = (e.sp.x - l1 * T[2].x) / (c || 1);
      const w = [1 - l1 - l2, l2, l1];
      sp = { x: 0, y: 0 };
      P.forEach((q, i) => { sp.x += w[i] * q.x; sp.y += w[i] * q.y; });
    }
    const segments = P.map((q) => [q, sp]).filter((_, i) => i !== e.hubIndex);
    return { sp: { x: sp.x, y: sp.y }, length: e.length, degenerate: e.degenerate, hubIndex: e.hubIndex, segments };
  }

  // Optimal junction height z_s minimizing sum_i sqrt(L_i^2 + (z - z_i)^2) (strictly convex in z).
  function optimalJunctionZ(L, Z) {
    const zMin = Math.min(Z[0], Z[1], Z[2]), zMax = Math.max(Z[0], Z[1], Z[2]);
    if (zMax - zMin < 1e-12) return { z: zMin, edge: L.slice(), length: L[0] + L[1] + L[2] };
    // Check if any L_i == 0 (cusp at z = Z[i]).
    for (let i = 0; i < 3; i++) {
      if (L[i] < 1e-10) {
        let gOther = 0;
        for (let j = 0; j < 3; j++) if (j !== i) {
          const dz = Z[i] - Z[j], d = Math.hypot(L[j], dz);
          if (d > 1e-12) gOther += dz / d;
        }
        if (Math.abs(gOther) <= 1 + 1e-12) {
          const z = Z[i];
          const edge = L.map((l, m) => Math.hypot(l, z - Z[m]));
          return { z, edge, length: edge[0] + edge[1] + edge[2] };
        }
      }
    }
    let lo = zMin, hi = zMax;
    for (let it = 0; it < 48; it++) {
      const mid = 0.5 * (lo + hi);
      let g = 0;
      for (let i = 0; i < 3; i++) {
        const dz = mid - Z[i], d = Math.hypot(L[i], dz);
        if (d > 1e-12) g += dz / d;
      }
      if (g < 0) lo = mid; else hi = mid;
    }
    const z = 0.5 * (lo + hi);
    const edge = L.map((l, m) => Math.hypot(l, z - Z[m]));
    return { z, edge, length: edge[0] + edge[1] + edge[2] };
  }

  // Enumerate degenerate arc-junction Steiner networks (CS + CS + C, including
  // beta_k = 0 where s' coincides with terminal p_k) on each of the 6 turning circles.
  function degenerateArcSolutions(P, r, flat) {
    const Z = P.map((p) => p.z || 0);
    const phiGr = 0.6180339887498949;
    const out = [];
    for (let k = 0; k < 3; k++) {
      const pk = P[k];
      const o1 = (k + 1) % 3, o2 = (k + 2) % 3;
      for (const sk of [1, -1]) {
        const ck = circleCenter(pk, r, sk);
        const phi0 = pk.th - sk * (Math.PI / 2);
        const evalBeta = (beta) => {
          const phit = phi0 + sk * beta;
          const sp = { x: ck.x + r * Math.cos(phit), y: ck.y + r * Math.sin(phit) };
          let b1 = null, b2 = null;
          for (const s of [1, -1]) {
            const c = csBranch(P[o1], r, s, sp);
            if (c && (!b1 || c.length < b1.length)) b1 = c;
          }
          for (const s of [1, -1]) {
            const c = csBranch(P[o2], r, s, sp);
            if (c && (!b2 || c.length < b2.length)) b2 = c;
          }
          if (!b1 || !b2) return null;
          const thOut = phit + sk * (Math.PI / 2);
          const bk = {
            length: r * beta,
            arcLen: r * beta,
            segLen: 0,
            beta,
            c: ck,
            t: sp,
            phi0,
            phit,
            sig: sk,
            u: { x: Math.cos(thOut), y: Math.sin(thOut) },
          };
          const branches = [null, null, null];
          branches[k] = bk; branches[o1] = b1; branches[o2] = b2;
          const L = branches.map((b) => b.length);
          const zInfo = flat
            ? { z: Z[0], edge: L, length: L[0] + L[1] + L[2] }
            : optimalJunctionZ(L, Z);
          return { beta, sp, branches, zInfo };
        };
        const N = 24;
        const vals = [];
        for (let i = 0; i <= N; i++) {
          const beta = (TAU * i) / N;
          const ev = evalBeta(beta);
          vals.push({ beta, ev });
        }
        let bestEv = null;
        for (let i = 0; i <= N; i++) {
          if (!vals[i].ev) continue;
          const c = vals[i].ev.zInfo.length;
          const pVal = i > 0 && vals[i - 1].ev ? vals[i - 1].ev.zInfo.length : Infinity;
          const nVal = i < N && vals[i + 1].ev ? vals[i + 1].ev.zInfo.length : Infinity;
          if (i === 0 || c <= pVal + 1e-9 && c <= nVal + 1e-9) {
            let a = Math.max(0, vals[i].beta - TAU / N);
            let b = Math.min(TAU - 1e-7, vals[i].beta + TAU / N);
            let x1 = b - phiGr * (b - a), x2 = a + phiGr * (b - a);
            let e1 = evalBeta(x1), e2 = evalBeta(x2);
            for (let g = 0; g < 22; g++) {
              const v1 = e1 ? e1.zInfo.length : Infinity;
              const v2 = e2 ? e2.zInfo.length : Infinity;
              if (v1 < v2) { b = x2; x2 = x1; e2 = e1; x1 = b - phiGr * (b - a); e1 = evalBeta(x1); }
              else { a = x1; x1 = x2; e1 = e2; x2 = a + phiGr * (b - a); e2 = evalBeta(x2); }
            }
            for (const cand of [vals[i].ev, e1, e2, evalBeta(0.5 * (a + b))]) {
              if (cand && (!bestEv || cand.zInfo.length < bestEv.zInfo.length)) bestEv = cand;
            }
          }
        }
        if (bestEv) {
          const br = bestEv.branches;
          const sigs = br.map((b) => b.sig);
          const code = (sigs[0] > 0 ? 'L' : 'R') + (sigs[1] > 0 ? 'L' : 'R') + (sigs[2] > 0 ? 'L' : 'R');
          const ang = (a, b) => Math.acos(Math.max(-1, Math.min(1, dot(a.x, a.y, b.x, b.y))));
          const planLength = br[0].length + br[1].length + br[2].length;
          out.push({
            alphas: [THIRD, THIRD, THIRD],
            type: 'steiner',
            code: code + (bestEv.beta < 1e-5 ? 'p' + (k + 1) : 'c' + (k + 1)),
            topology: 'degenerate',
            sigs,
            eta: 1,
            planLength,
            length: bestEv.zInfo.length,
            z: bestEv.zInfo.z,
            edgeLengths: bestEv.zInfo.edge,
            gradients: br.map((b, m) => (b.length > 1e-9 ? (bestEv.zInfo.z - Z[m]) / b.length : 0)),
            iterations: 0,
            sp: bestEv.sp,
            sAux: bestEv.sp,
            m: bestEv.sp,
            mPrime: bestEv.sp,
            rm: 0,
            rs: 0,
            auxCircle: null,
            branches: br,
            angles: [ang(br[0].u, br[1].u), ang(br[1].u, br[2].u), ang(br[2].u, br[0].u)],
          });
        }
      }
    }
    out.sort((a, b) => a.length - b.length);
    // Keep only distinct shortest degenerate candidates (avoid cluttering candidate list).
    const kept = [];
    for (const c of out) {
      if (kept.every((q) => Math.hypot(q.sp.x - c.sp.x, q.sp.y - c.sp.y) > 1e-3 || Math.abs(q.length - c.length) > 1e-3)) {
        kept.push(c);
        if (kept.length === 3) break;
      }
    }
    return kept;
  }

  // All eight circle triples, each lifted by Section 3 when the heights differ,
  // together with degenerate arc-junction networks, the two-edge spanning tree,
  // and the Euclidean Steiner tree.
  function solveAll(p1, p2, p3, r) {
    const z = [p1.z || 0, p2.z || 0, p3.z || 0];
    const flat = Math.abs(z[0] - z[1]) < 1e-12 && Math.abs(z[0] - z[2]) < 1e-12;
    const P = [p1, p2, p3].map((p, i) => ({ x: p.x, y: p.y, th: p.th, z: z[i] }));
    const steinerSols = [];
    let notConverged = 0;
    for (const s1 of [1, -1]) {
      for (const s2 of [1, -1]) {
        for (const s3 of [1, -1]) {
          let best = null;
          const sigs = [s1, s2, s3];
          let starts = topologySolutions(P[0], P[1], P[2], r, sigs);
          let failed = false;
          for (const start of starts) {
            let sol;
            if (flat) {
              sol = Object.assign({}, start, { planLength: start.length, z: z[0], edgeLengths: start.branches.map((q) => q.length), gradients: [0, 0, 0], iterations: 0 });
            } else {
              sol = liftSolution(P[0], P[1], P[2], r, start);
              if (!sol) { failed = true; continue; }
            }
            if (!best || sol.length < best.length) best = sol;
          }
          if (!flat && (failed || !best)) {
            const seed = newtonStart(P, r, sigs);
            const sol = seed && (seed._directLifted ? seed : liftSolution(P[0], P[1], P[2], r, seed));
            if (sol && (!best || sol.length < best.length)) best = sol;
            else if (failed && !best) notConverged++;
          }
          if (best) steinerSols.push(best);
        }
      }
    }
    steinerSols.sort((a, b) => a.length - b.length);
    const degenerateSols = degenerateArcSolutions(P, r, flat);
    // In 3D lifted mode, also test whether the shortest degenerate arc-junction
    // solution improves by moving off its boundary circle into the interior (full CS+CS+CS).
    if (!flat && degenerateSols.length) {
      const ds0 = degenerateSols[0];
      const seed0 = [ds0.sp.x, ds0.sp.y, ds0.z];
      const eval3 = (vx, vy, vz, sigs) => {
        let tot = 0;
        for (let i = 0; i < 3; i++) {
          const b = csBranch(P[i], r, sigs[i], { x: vx, y: vy });
          if (!b) return Infinity;
          tot += Math.hypot(b.length, vz - P[i].z);
        }
        return tot;
      };
      const v = seed0.slice();
      let f = eval3(v[0], v[1], v[2], ds0.sigs), h = 0.25 * r;
      while (h > 1e-6) {
        let imp = false;
        for (const d of [[1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0], [0, 0, 1], [0, 0, -1], [1, 1, 0], [-1, -1, 0], [1, -1, 0], [-1, 1, 0]]) {
          const nf = eval3(v[0] + d[0] * h, v[1] + d[1] * h, v[2] + d[2] * h, ds0.sigs);
          if (nf < f - 1e-10) { f = nf; v[0] += d[0] * h; v[1] += d[1] * h; v[2] += d[2] * h; imp = true; }
        }
        if (!imp) h *= 0.5;
      }
      if (f < ds0.length - 1e-6) {
        const sp = { x: v[0], y: v[1] };
        const branches = P.map((p, i) => csBranch(p, r, ds0.sigs[i], sp));
        if (branches.every((b) => b)) {
          const edge = branches.map((b, i) => Math.hypot(b.length, v[2] - P[i].z));
          const candLen = edge[0] + edge[1] + edge[2];
          const sigs = ds0.sigs.slice();
          const code = (sigs[0] > 0 ? 'L' : 'R') + (sigs[1] > 0 ? 'L' : 'R') + (sigs[2] > 0 ? 'L' : 'R');
          const existingIdx = steinerSols.findIndex((s) => s.code === code);
          if (existingIdx < 0 || candLen < steinerSols[existingIdx].length - 1e-5) {
            const ang = (a, b) => Math.acos(Math.max(-1, Math.min(1, dot(a.x, a.y, b.x, b.y))));
            const al = anglesFromWeights(branches.map((b, i) => b.length / edge[i]));
            const cand = {
              alphas: al || [THIRD, THIRD, THIRD],
              type: 'steiner',
              code,
              topology: sigs[0] === sigs[1] ? 'even' : 'odd',
              sigs,
              eta: 1,
              planLength: branches[0].length + branches[1].length + branches[2].length,
              length: candLen,
              z: v[2],
              edgeLengths: edge,
              gradients: branches.map((b, i) => (b.length > 1e-9 ? (v[2] - P[i].z) / b.length : 0)),
              iterations: 0,
              sp,
              sAux: sp,
              m: sp,
              mPrime: sp,
              rm: 0,
              rs: 0,
              auxCircle: null,
              branches,
              angles: [ang(branches[0].u, branches[1].u), ang(branches[1].u, branches[2].u), ang(branches[2].u, branches[0].u)],
            };
            if (existingIdx >= 0) steinerSols[existingIdx] = cand;
            else steinerSols.push(cand);
            steinerSols.sort((a, b) => a.length - b.length);
          }
        }
      }
    }
    const spanning = dubinsSpanningTree(P[0], P[1], P[2], r);
    const euclidean = euclidean3D(P[0], P[1], P[2]);
    const candidates = steinerSols.concat(degenerateSols, [spanning]).sort((a, b) => a.length - b.length);
    return {
      best: candidates[0],
      bestSteiner: steinerSols.length ? steinerSols[0] : null,
      steinerSols,
      degenerateSols,
      spanning,
      euclidean,
      candidates,
      notConverged,
      flat,
    };
  }

  // Sample a single CS branch into a polyline with spacing roughly `step`.
  function sampleCSBranch(p, branch, r, sp, step = 0.05) {
    const pts = [{ x: p.x, y: p.y }];
    if (branch.arcLen > 1e-7) {
      const nArc = Math.max(4, Math.ceil(branch.arcLen / step));
      for (let k = 1; k <= nArc; k++) {
        const ang = branch.phi0 + branch.sig * (branch.beta * k) / nArc;
        pts.push({ x: branch.c.x + r * Math.cos(ang), y: branch.c.y + r * Math.sin(ang) });
      }
    }
    if (branch.segLen > 1e-7) {
      const nSeg = Math.max(2, Math.ceil(branch.segLen / step));
      for (let k = 1; k <= nSeg; k++) {
        const f = k / nSeg;
        pts.push({
          x: branch.t.x + f * (sp.x - branch.t.x),
          y: branch.t.y + f * (sp.y - branch.t.y),
        });
      }
    }
    return pts;
  }

  // Sample every branch of a Steiner or spanning-tree solution into polylines.
  function sampleNetwork(sol, terminals, r, step = 0.05) {
    if (!sol) return [];
    if (sol.type === 'steiner') {
      return sol.branches.map((b, i) => sampleCSBranch(terminals[i], b, r, sol.sp, step));
    }
    return sol.edges.map((e) => DubinsCore.samplePath(e.from, e.word, e.tpq, r, step));
  }

  // Numerical curvature check via discrete Menger curvature along every smooth branch.
  function verifyCurvature(polylines, r) {
    let maxKappa = 0;
    for (const poly of polylines) {
      // Remove near-duplicate consecutive vertices before measuring curvature.
      const clean = [];
      for (const pt of poly) {
        if (!clean.length || Math.hypot(pt.x - clean[clean.length - 1].x, pt.y - clean[clean.length - 1].y) > 1e-5) {
          clean.push(pt);
        }
      }
      for (let i = 1; i < clean.length - 1; i++) {
        const a = clean[i - 1], b = clean[i], c = clean[i + 1];
        const ab = Math.hypot(b.x - a.x, b.y - a.y);
        const bc = Math.hypot(c.x - b.x, c.y - b.y);
        const ca = Math.hypot(c.x - a.x, c.y - a.y);
        const denom = ab * bc * ca;
        if (denom < 1e-12) continue;
        const area2 = Math.abs(cross(b.x - a.x, b.y - a.y, c.x - b.x, c.y - b.y));
        const kappa = (2 * area2) / denom;
        if (kappa > maxKappa) maxKappa = kappa;
      }
    }
    const bound = 1 / r;
    return { maxKappa, bound, ok: maxKappa <= bound + 1e-3 };
  }

  return {
    circleCenter,
    csBranch,
    solveTopology,
    topologySolutions,
    liftSolution,
    newtonStart,
    limaconCurve,
    euclideanSteiner,
    dubinsSpanningTree,
    solveAll,
    sampleCSBranch,
    sampleNetwork,
    verifyCurvature,
  };
})();
