// Moving-target Dubins TSP solver combining the Iterated Random Generalized (IRG)
// TSP framework (Bhat et al., arXiv:2509.08743) with exact bitmask subset DP,
// exact-length curvature-bounded legs (Chen, Wang, and Shi, 2023, via CoopTiming
// with local close-range attainable-length verification), and continuous
// interception-time and heading refinement.
// Pure computation, no DOM access. Requires DubinsCore and CoopTiming.

const MovingTargetTSP = (() => {
  const Core = typeof DubinsCore !== 'undefined' ? DubinsCore : require('./dubins-core.js');
  const Coop = typeof CoopTiming !== 'undefined' ? CoopTiming : require('./cooperative-timing.js');

  const TWO_PI = 2 * Math.PI;
  const SIGN = { L: 1, S: 0, R: -1 };
  const WORLD_HALF = 30;
  const V_MAX = 5.0; // m/s (matches Bhat et al. Sec. VIII-A2)
  const RESTARTS = 2;

  function mod2pi(a) {
    const w = ((a % TWO_PI) + TWO_PI) % TWO_PI;
    return TWO_PI - w < 1e-12 ? 0 : w;
  }

  function wrapPi(a) {
    return a - TWO_PI * Math.round(a / TWO_PI);
  }

  function makeRng(seed) {
    let a = (seed >>> 0) || 1;
    return () => {
      a = (a + 0x6D2B79F5) >>> 0;
      let t = a;
      t = Math.imul(t ^ (t >>> 15), t | 1);
      t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
      return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
    };
  }

  // Target kinematics: evaluate position and velocity at time t.
  // speedScale scales target speed relative to the nominal speed ratio (0.30).
  function targetState(target, t, speedScale = 1.0) {
    if (target.kind === 'orbit') {
      const w = target.omega * speedScale;
      const ang = target.a0 + w * t;
      const ca = Math.cos(ang), sa = Math.sin(ang);
      return {
        x: target.cx + target.R * ca,
        y: target.cy + target.R * sa,
        vx: -target.R * w * sa,
        vy: target.R * w * ca,
      };
    }
    const vx = target.vx * speedScale;
    const vy = target.vy * speedScale;
    return {
      x: target.x0 + vx * t,
      y: target.y0 + vy * t,
      vx,
      vy,
    };
  }

  // Discrete speed set S_speed (Bhat et al. Sec. III-B2 and VIII-A2).
  function speedSet(vMax, speedMode) {
    if (speedMode === 'variable') {
      const vMin = 0.5 * vMax;
      return [
        vMin,
        vMin + (vMax - vMin) / 3,
        vMin + 2 * (vMax - vMin) / 3,
        vMax,
      ];
    }
    return [vMax];
  }

  // Exact analytic advancement along a segment [kind, length, rho].
  function advanceSeg(p, seg) {
    const [kind, length, rho] = seg;
    if (kind === 'S' || !Number.isFinite(rho) || length <= 0) {
      return {
        x: p.x + length * Math.cos(p.th),
        y: p.y + length * Math.sin(p.th),
        th: p.th,
      };
    }
    const s = SIGN[kind];
    const dth = s * length / rho;
    const half = 0.5 * dth;
    const h2 = half * half;
    const sinc = Math.abs(half) < 1e-4 ? 1 - h2 / 6 + (h2 * h2) / 120 : Math.sin(half) / half;
    return {
      x: p.x + length * sinc * Math.cos(p.th + half),
      y: p.y + length * sinc * Math.sin(p.th + half),
      th: p.th + dth,
    };
  }

  function endPoseExact(p0, segs) {
    let p = p0;
    for (let i = 0; i < segs.length; i++) p = advanceSeg(p, segs[i]);
    return p;
  }

  function segsLength(segs) {
    let s = 0;
    for (let i = 0; i < segs.length; i++) s += segs[i][1];
    return s;
  }

  function poseAtDistance(p0, segs, dist) {
    let p = p0;
    let rem = Math.max(0, dist);
    for (let i = 0; i < segs.length; i++) {
      const seg = segs[i];
      if (rem <= seg[1]) return advanceSeg(p, [seg[0], rem, seg[2]]);
      p = advanceSeg(p, seg);
      rem -= seg[1];
    }
    return p;
  }

  function verifySegs(p0, p1, segs, rMinLeg, targetLen) {
    if (!segs || !segs.length) return false;
    let tot = 0;
    for (let i = 0; i < segs.length; i++) {
      const [kind, len, rho] = segs[i];
      if (!Number.isFinite(len) || len < -1e-7) return false;
      if (kind !== 'S' && len > 1e-9 && (!Number.isFinite(rho) || rho < rMinLeg - 1e-6)) return false;
      tot += Math.max(0, len);
    }
    if (Math.abs(tot - targetLen) > 1e-3) return false;
    const end = endPoseExact(p0, segs);
    const posErr = Math.hypot(end.x - p1.x, end.y - p1.y);
    const thErr = Math.abs(wrapPi(end.th - p1.th));
    return posErr <= 1e-3 && thErr <= 1e-3;
  }

  function cleanSegs(segs) {
    const out = [];
    for (let i = 0; i < segs.length; i++) {
      const [kind, len, rho] = segs[i];
      if (len > 1e-9) out.push([kind, len, kind === 'S' ? 1 : rho]);
    }
    return out;
  }

  // Zero-allocation planar Dubins shortest length across all 6 words.
  function dubinsMinLenFast(x0, y0, th0, x1, y1, th1, r) {
    const dx = x1 - x0, dy = y1 - y0;
    const d = Math.hypot(dx, dy) / r;
    if (d < 1e-12 && Math.abs(wrapPi(th1 - th0)) < 1e-9) return 0;
    const th = Math.atan2(dy, dx);
    const a = mod2pi(th0 - th), b = mod2pi(th1 - th);
    const sa = Math.sin(a), sb = Math.sin(b), ca = Math.cos(a), cb = Math.cos(b);
    const cab = Math.cos(a - b);
    let best = 1e18;
    // LSL
    {
      const p2 = 2 + d * d - 2 * cab + 2 * d * (sa - sb);
      if (p2 >= -1e-12) {
        const p = p2 > 0 ? Math.sqrt(p2) : 0;
        const tmp = Math.atan2(cb - ca, d + sa - sb);
        const L = mod2pi(-a + tmp) + p + mod2pi(b - tmp);
        if (L < best) best = L;
      }
    }
    // RSR
    {
      const p2 = 2 + d * d - 2 * cab + 2 * d * (sb - sa);
      if (p2 >= -1e-12) {
        const p = p2 > 0 ? Math.sqrt(p2) : 0;
        const tmp = Math.atan2(ca - cb, d - sa + sb);
        const L = mod2pi(a - tmp) + p + mod2pi(-b + tmp);
        if (L < best) best = L;
      }
    }
    // LSR
    {
      const p2 = -2 + d * d + 2 * cab + 2 * d * (sa + sb);
      if (p2 >= -1e-12) {
        const p = p2 > 0 ? Math.sqrt(p2) : 0;
        const tmp = Math.atan2(-ca - cb, d + sa + sb) - Math.atan2(-2, p);
        const L = mod2pi(-a + tmp) + p + mod2pi(-b + tmp);
        if (L < best) best = L;
      }
    }
    // RSL
    {
      const p2 = -2 + d * d + 2 * cab - 2 * d * (sa + sb);
      if (p2 >= -1e-12) {
        const p = p2 > 0 ? Math.sqrt(p2) : 0;
        const tmp = Math.atan2(ca + cb, d - sa - sb) - Math.atan2(2, p);
        const L = mod2pi(a - tmp) + p + mod2pi(b - tmp);
        if (L < best) best = L;
      }
    }
    // RLR
    {
      const tmp = (6 - d * d + 2 * cab + 2 * d * (sa - sb)) / 8;
      if (Math.abs(tmp) <= 1) {
        const p = mod2pi(TWO_PI - Math.acos(tmp));
        const t = mod2pi(a - Math.atan2(ca - cb, d - sa + sb) + p / 2);
        const L = t + p + mod2pi(a - b - t + p);
        if (L < best) best = L;
      }
    }
    // LRL
    {
      const tmp = (6 - d * d + 2 * cab + 2 * d * (sb - sa)) / 8;
      if (Math.abs(tmp) <= 1) {
        const p = mod2pi(TWO_PI - Math.acos(tmp));
        const t = mod2pi(-a - Math.atan2(ca - cb, d + sa - sb) + p / 2);
        const L = t + p + mod2pi(b - a - t + p);
        if (L < best) best = L;
      }
    }
    return best * r;
  }

  // Exact free-final-heading shortest Dubins path (CS or CC).
  function dubinsFreeEnd(x0, y0, th0, x1, y1, r) {
    let bestL = 1e18, bestTh = th0;
    for (const s of [1, -1]) {
      const cx = x0 - s * r * Math.sin(th0), cy = y0 + s * r * Math.cos(th0);
      const vx = x1 - cx, vy = y1 - cy, D = Math.hypot(vx, vy);
      if (D >= r - 1e-12) {
        const beta = Math.atan2(vy, vx);
        const alpha = Math.acos(Math.min(1, r / Math.max(D, r)));
        const thEnd = beta - s * alpha + s * Math.PI / 2;
        const L = mod2pi(s * (thEnd - th0)) * r + Math.sqrt(Math.max(0, D * D - r * r));
        if (L < bestL) { bestL = L; bestTh = thEnd; }
      } else if (D > 1e-12) {
        const cosG = (3 * r * r + D * D) / (4 * r * D);
        if (Math.abs(cosG) <= 1) {
          const beta = Math.atan2(vy, vx), gamma = Math.acos(cosG);
          for (const side of [1, -1]) {
            const angC2 = beta + side * gamma;
            const c2x = cx + 2 * r * Math.cos(angC2), c2y = cy + 2 * r * Math.sin(angC2);
            const h1 = angC2 + s * Math.PI / 2;
            const h2 = Math.atan2(y1 - c2y, x1 - c2x) - s * Math.PI / 2;
            const L = (mod2pi(s * (h1 - th0)) + mod2pi(-s * (h2 - h1))) * r;
            if (L < bestL) { bestL = L; bestTh = h2; }
          }
        }
      }
    }
    return { L: bestL, th: bestTh };
  }

  // Fast check whether two poses have same-sense turning centers >= 4r apart.
  function circlesFar4r(x0, y0, th0, x1, y1, th1, r) {
    const s0 = Math.sin(th0), c0 = Math.cos(th0);
    const s1 = Math.sin(th1), c1 = Math.cos(th1);
    const r4sq = 16 * r * r - 1e-5 * r;
    // Left centers
    const dlx = (x1 - r * s1) - (x0 - r * s0);
    const dly = (y1 + r * c1) - (y0 + r * c0);
    if (dlx * dlx + dly * dly >= r4sq) return true;
    // Right centers
    const drx = (x1 + r * s1) - (x0 + r * s0);
    const dry = (y1 - r * c1) - (y0 - r * c0);
    return drx * drx + dry * dry >= r4sq;
  }

  // Direct exact-length curvature-bounded trajectory (fast on true gaps when
  // fastGapReject=true during sampling; full exact constructions for final realization).
  function tryDirectExact(q0, q1, r, targetLen, fastGapReject = false) {
    const check = (segs) => {
      if (!verifySegs(q0, q1, segs, r, targetLen)) return null;
      return cleanSegs(segs);
    };

    const base = Coop.shortest(q0, q1, r);
    if (!base || targetLen < base.length - 1e-3) return null;
    if (Math.abs(base.length - targetLen) <= 1e-3) {
      const ok = check(base.segs);
      if (ok) return ok;
    }

    const words = Coop.wordsAll(q0, q1, r);
    for (const w of Object.keys(words)) {
      const segs = words[w];
      if (Math.abs(segsLength(segs) - targetLen) <= 1e-3) {
        const ok = check(segs);
        if (ok) return ok;
      }
    }

    // Check if close-range target falls inside a CoopTiming.classify gap.
    const farOrLoop = targetLen >= base.length + TWO_PI * r - 1e-4
      || circlesFar4r(q0.x, q0.y, q0.th, q1.x, q1.y, q1.th, r);
    let inClassifyGap = false;
    if (!farOrLoop) {
      const info = Coop.classify(q0, q1, r);
      if (info.l1 !== null && targetLen > info.l1 + 1e-4 && targetLen < info.l2 - 1e-4) {
        inClassifyGap = true;
      }
    }

    // Smooth radius elongation first (also recovers valid larger-radius paths
    // inside close-range gaps misreported by CoopTiming.classify).
    if (inClassifyGap || targetLen < base.length * 1.65) {
      const radSegs = Coop.ELONGATE.radius(q0, q1, r, targetLen);
      const ok = check(radSegs);
      if (ok) return ok;
    }

    // During fast IRG sampling, avoid ELONGATE.exact's 300ms stretchFirstTurn on true gaps.
    if (inClassifyGap && fastGapReject) {
      const stGap = Coop.ELONGATE.straight(q0, q1, r, targetLen);
      const okGap = check(stGap);
      if (okGap) return okGap;
      return null;
    }

    // Complete Chen-Wang-Shi exact elongation (with tiny-shift fallback).
    for (const shift of [0, 1e-7 * r]) {
      const goal = shift === 0
        ? q1
        : { x: q1.x + shift * Math.cos(q1.th), y: q1.y + shift * Math.sin(q1.th), th: q1.th };
      const exSegs = Coop.ELONGATE.exact(q0, goal, r, targetLen);
      const ok = check(exSegs);
      if (ok) return ok;
    }

    // Straight-padding elongation fallback.
    const stSegs = Coop.ELONGATE.straight(q0, q1, r, targetLen);
    const okSt = check(stSegs);
    if (okSt) return okSt;

    // Radius elongation fallback for larger stretch ratios.
    const radSegs2 = Coop.ELONGATE.radius(q0, q1, r, targetLen);
    const okRad = check(radSegs2);
    if (okRad) return okRad;

    // Guaranteed full-loop + opposite-tangent stretch fallback when L >= lm + 2*pi*r.
    if (targetLen >= base.length + TWO_PI * r - 1e-4) {
      const extra = Math.max(0, targetLen - (base.length + TWO_PI * r)) * 0.5;
      for (const turn of ['L', 'R']) {
        const looped = [[turn, Math.PI * r, r], ['S', extra, 1], [turn, Math.PI * r, r], ['S', extra, 1], ...base.segs];
        const okLoop = check(looped);
        if (okLoop) return okLoop;
      }
    }

    return null;
  }

  // Fast zero-allocation check whether any of the 6 Dubins words continuously
  // crosses length L as the turning radius increases above r.
  function radiusBracketHit(x0, y0, th0, x1, y1, th1, r, L) {
    const dx = x1 - x0, dy = y1 - y0, dist = Math.hypot(dx, dy);
    const th = Math.atan2(dy, dx);
    const a = mod2pi(th0 - th), b = mod2pi(th1 - th);
    const sa = Math.sin(a), sb = Math.sin(b), ca = Math.cos(a), cb = Math.cos(b);
    const cab = Math.cos(a - b);
    const wordLens = (rr) => {
      const d = dist / rr;
      const out = [-1, -1, -1, -1, -1, -1];
      let p2 = 2 + d * d - 2 * cab + 2 * d * (sa - sb);
      if (p2 >= -1e-12) { const p = p2 > 0 ? Math.sqrt(p2) : 0; const t = Math.atan2(cb - ca, d + sa - sb); out[0] = (mod2pi(-a + t) + p + mod2pi(b - t)) * rr; }
      p2 = 2 + d * d - 2 * cab + 2 * d * (sb - sa);
      if (p2 >= -1e-12) { const p = p2 > 0 ? Math.sqrt(p2) : 0; const t = Math.atan2(ca - cb, d - sa + sb); out[1] = (mod2pi(a - t) + p + mod2pi(-b + t)) * rr; }
      p2 = -2 + d * d + 2 * cab + 2 * d * (sa + sb);
      if (p2 >= -1e-12) { const p = p2 > 0 ? Math.sqrt(p2) : 0; const t = Math.atan2(-ca - cb, d + sa + sb) - Math.atan2(-2, p); out[2] = (mod2pi(-a + t) + p + mod2pi(-b + t)) * rr; }
      p2 = -2 + d * d + 2 * cab - 2 * d * (sa + sb);
      if (p2 >= -1e-12) { const p = p2 > 0 ? Math.sqrt(p2) : 0; const t = Math.atan2(ca + cb, d - sa - sb) - Math.atan2(2, p); out[3] = (mod2pi(a - t) + p + mod2pi(b - t)) * rr; }
      let tmp = (6 - d * d + 2 * cab + 2 * d * (sa - sb)) / 8;
      if (Math.abs(tmp) <= 1) { const p = mod2pi(TWO_PI - Math.acos(tmp)); const t = mod2pi(a - Math.atan2(ca - cb, d - sa + sb) + p / 2); out[4] = (t + p + mod2pi(a - b - t + p)) * rr; }
      tmp = (6 - d * d + 2 * cab + 2 * d * (sb - sa)) / 8;
      if (Math.abs(tmp) <= 1) { const p = mod2pi(TWO_PI - Math.acos(tmp)); const t = mod2pi(-a - Math.atan2(ca - cb, d + sa - sb) + p / 2); out[5] = (t + p + mod2pi(b - a - t + p)) * rr; }
      return out;
    };
    const muls = [1.0, 1.15, 1.35, 1.65, 2.1, 2.8, 4.0];
    let prev = wordLens(r);
    for (let m = 1; m < muls.length; m++) {
      const rr = r * muls[m];
      const cur = wordLens(rr);
      for (let w = 0; w < 6; w++) {
        if (prev[w] >= 0 && cur[w] >= 0) {
          const lo = Math.min(prev[w], cur[w]), hi = Math.max(prev[w], cur[w]);
          // Guard against 2*pi branch jump (continuous change stays well below 2*pi*r)
          if (lo <= L + 1e-4 && L <= hi + 1e-4 && (hi - lo) < 3.5 * rr) return true;
        }
      }
      prev = cur;
    }
    return false;
  }

  // Fast gap-aware attainable-length check without false length gaps.
  // O(1) for all non-close or tight/looped legs; uses classify + fast radius bracket on close gaps.
  function isAttainableFast(x0, y0, th0, x1, y1, th1, r, L, lm, rescueGap) {
    if (L < lm - 1e-6) return false;
    if (L <= lm + 1e-4 || L >= lm + TWO_PI * r - 1e-5) return true;
    if (circlesFar4r(x0, y0, th0, x1, y1, th1, r)) return true;
    const q0 = { x: x0, y: y0, th: th0 }, q1 = { x: x1, y: y1, th: th1 };
    const info = Coop.classify(q0, q1, r);
    if (info.l1 === null || L <= info.l1 + 1e-5 || L >= info.l2 - 1e-5) return true;
    if (!rescueGap) return false;
    return radiusBracketHit(x0, y0, th0, x1, y1, th1, r, L);
  }

  // Fast kinematic TrajExists check (no false length gaps; lazy exact construction verifies edges).
  function trajExistsFast(q0, t0, q1, t1, speeds, rMin, vMax) {
    const dt = t1 - t0;
    if (!(dt > 1e-5)) return null;
    const dist = Math.hypot(q1.x - q0.x, q1.y - q0.y);
    if (dist > vMax * dt + 1e-7) return null;
    for (let i = 0; i < speeds.length; i++) {
      const v = speeds[i];
      const L = v * dt;
      if (dist > L + 1e-7) continue;
      const r = rMin * (v / vMax);
      const lm = dubinsMinLenFast(q0.x, q0.y, q0.th, q1.x, q1.y, q1.th, r);
      if (L >= lm - 1e-6 && isAttainableFast(q0.x, q0.y, q0.th, q1.x, q1.y, q1.th, r, L, lm, false)) {
        return { v, r, L, lm };
      }
    }
    return null;
  }

  // Earliest feasible interception time for a fixed speed v, radius r, and heading (or freeEnd).
  function earliestInterceptFast(x0, y0, th0, t0, tar, th1, v, r, sScale, freeEnd, coarse = false) {
    const tLo = Math.max(t0 + 1e-4, tar.tMin);
    const tHi = tar.tMax;
    if (tLo > tHi + 1e-9) return null;
    const f = (t) => {
      const st = targetState(tar, t, sScale);
      const lm = freeEnd
        ? dubinsFreeEnd(x0, y0, th0, st.x, st.y, r).L
        : dubinsMinLenFast(x0, y0, th0, st.x, st.y, th1, r);
      return lm - v * (t - t0);
    };
    if (f(tLo) <= 1e-6) return tLo;
    const M = coarse ? 12 : 18;
    const nBis = coarse ? 12 : 24;
    let a = tLo;
    for (let k = 1; k <= M; k++) {
      const b = tLo + (tHi - tLo) * k / M;
      if (f(b) <= 0) {
        let lo = a, hi = b;
        for (let it = 0; it < nBis; it++) {
          const mid = 0.5 * (lo + hi);
          if (f(mid) <= 0) hi = mid; else lo = mid;
        }
        return hi;
      }
      a = b;
    }
    return null;
  }

  // Build sample point graph G = (V, E) over clusters {S_0, S_1, ..., S_n}.
  function buildSampleGraph(depot, clusters, speeds, rMin, vMax) {
    const nodes = [{ targetIdx: -1, pose: depot, t: 0 }];
    const clusterStart = [];
    const clusterEnd = [];
    for (let i = 0; i < clusters.length; i++) {
      clusterStart.push(nodes.length);
      for (let k = 0; k < clusters[i].length; k++) nodes.push(clusters[i][k]);
      clusterEnd.push(nodes.length);
    }
    const N = nodes.length;
    const adj = Array.from({ length: N }, () => []);
    for (let u = 0; u < N; u++) {
      const nu = nodes[u];
      for (let w = 1; w < N; w++) {
        const nw = nodes[w];
        if (nw.targetIdx === nu.targetIdx) continue;
        if (nw.t <= nu.t + 1e-5) continue;
        const fe = trajExistsFast(nu.pose, nu.t, nw.pose, nw.t, speeds, rMin, vMax);
        if (fe) {
          adj[u].push({ to: w, cost: fe.L, v: fe.v, r: fe.r, blocked: false });
        }
      }
    }
    return { nodes, adj, clusterStart, clusterEnd, nTar: clusters.length };
  }

  // Algorithm 4 of Bhat et al.: DAG-DFS with BEFORE pruning for initial feasible tour.
  function dagDfsInitialTour(graph) {
    const { nodes, adj, nTar } = graph;
    const fullMask = (1 << nTar) - 1;
    const N = nodes.length;

    const beforeMask = new Int32Array(N);
    for (let s = 0; s < N; s++) {
      let reach = 0;
      const edges = adj[s];
      for (let e = 0; e < edges.length; e++) {
        if (!edges[e].blocked) reach |= (1 << nodes[edges[e].to].targetIdx);
      }
      const ownBit = nodes[s].targetIdx >= 0 ? (1 << nodes[s].targetIdx) : 0;
      beforeMask[s] = fullMask & ~reach & ~ownBit;
    }

    const closed = new Set();
    const stack = [{ mask: 0, node: 0, parent: null, edge: null }];
    let expansions = 0;
    const maxExpansions = 12000;

    while (stack.length > 0 && expansions < maxExpansions) {
      const u = stack.pop();
      const key = u.mask * N + u.node;
      if (closed.has(key)) continue;
      closed.add(key);
      expansions++;

      if (u.mask === fullMask) {
        const tourNodes = [];
        const tourEdges = [];
        let cur = u;
        while (cur) {
          tourNodes.push(cur.node);
          if (cur.edge) tourEdges.push(cur.edge);
          cur = cur.parent;
        }
        tourNodes.reverse();
        tourEdges.reverse();
        return { tourNodes, tourEdges };
      }

      const edges = adj[u.node];
      const succ = [];
      for (let i = 0; i < edges.length; i++) {
        const e = edges[i];
        if (e.blocked) continue;
        const w = e.to;
        const tBit = 1 << nodes[w].targetIdx;
        if (u.mask & tBit) continue;
        if ((beforeMask[w] & ~u.mask) !== 0) continue;
        const nextMask = u.mask | tBit;
        if (closed.has(nextMask * N + w)) continue;
        succ.push({ mask: nextMask, node: w, parent: u, edge: e, cost: e.cost });
      }
      succ.sort((a, b) => b.cost - a.cost);
      for (let i = 0; i < succ.length; i++) stack.push(succ[i]);
    }
    return null;
  }

  // Exact bitmask dynamic programming GTSP solver on G (optimal over the sampled graph).
  function exactGtspDP(graph) {
    const { nodes, adj, nTar } = graph;
    const N = nodes.length;
    const numMasks = 1 << nTar;
    const INF = 1e18;

    const dp = new Float64Array(numMasks * N);
    const parentNode = new Int32Array(numMasks * N);
    const parentEdgeIdx = new Int32Array(numMasks * N);
    dp.fill(INF);
    parentNode.fill(-1);
    parentEdgeIdx.fill(-1);

    const depotEdges = adj[0];
    for (let i = 0; i < depotEdges.length; i++) {
      const e = depotEdges[i];
      if (e.blocked) continue;
      const w = e.to;
      const m = 1 << nodes[w].targetIdx;
      const idx = m * N + w;
      if (e.cost < dp[idx]) {
        dp[idx] = e.cost;
        parentNode[idx] = 0;
        parentEdgeIdx[idx] = i;
      }
    }

    for (let mask = 1; mask < numMasks - 1; mask++) {
      const base = mask * N;
      for (let u = 1; u < N; u++) {
        const curCost = dp[base + u];
        if (curCost >= INF * 0.5) continue;
        const edges = adj[u];
        for (let i = 0; i < edges.length; i++) {
          const e = edges[i];
          if (e.blocked) continue;
          const w = e.to;
          const bit = 1 << nodes[w].targetIdx;
          if (mask & bit) continue;
          const nMask = mask | bit;
          const nIdx = nMask * N + w;
          const cand = curCost + e.cost;
          if (cand < dp[nIdx]) {
            dp[nIdx] = cand;
            parentNode[nIdx] = u;
            parentEdgeIdx[nIdx] = i;
          }
        }
      }
    }

    const fullMask = numMasks - 1;
    const fullBase = fullMask * N;
    let bestU = -1;
    let bestCost = INF;
    for (let u = 1; u < N; u++) {
      if (dp[fullBase + u] < bestCost) {
        bestCost = dp[fullBase + u];
        bestU = u;
      }
    }
    if (bestU < 0 || bestCost >= INF * 0.5) return null;

    const tourNodes = [];
    const tourEdges = [];
    let curMask = fullMask;
    let curU = bestU;
    while (curU !== 0) {
      tourNodes.push(curU);
      const idx = curMask * N + curU;
      const pNode = parentNode[idx];
      const eIdx = parentEdgeIdx[idx];
      tourEdges.push(adj[pNode][eIdx]);
      curMask ^= (1 << nodes[curU].targetIdx);
      curU = pNode;
    }
    tourNodes.push(0);
    tourNodes.reverse();
    tourEdges.reverse();
    return { tourNodes, tourEdges, cost: bestCost };
  }

  function verifyTourLazy(graph, tour, edgeCache) {
    const legs = [];
    let totalCost = 0;
    for (let k = 0; k < tour.tourEdges.length; k++) {
      const uIdx = tour.tourNodes[k];
      const wIdx = tour.tourNodes[k + 1];
      const edge = tour.tourEdges[k];
      const nu = graph.nodes[uIdx];
      const nw = graph.nodes[wIdx];
      const key = `${uIdx}->${wIdx}`;
      let segs;
      if (edgeCache.has(key)) {
        segs = edgeCache.get(key);
      } else {
        segs = tryDirectExact(nu.pose, nw.pose, edge.r, edge.v * (nw.t - nu.t), true);
        edgeCache.set(key, segs);
      }
      if (!segs) {
        edge.blocked = true;
        return null;
      }
      const len = segsLength(segs);
      totalCost += len;
      legs.push({
        from: nu,
        to: nw,
        v: edge.v,
        r: edge.r,
        t0: nu.t,
        t1: nw.t,
        length: len,
        segs,
      });
    }
    return { legs, cost: totalCost, tFinal: legs[legs.length - 1].t1 };
  }

  // ---- Continuous Optimization & Global Order Discovery ----

  function nelderMead(fn, x0, steps, maxIter) {
    const d = x0.length;
    const simplex = [x0.slice()];
    for (let i = 0; i < d; i++) {
      const pt = x0.slice();
      pt[i] += steps[i];
      simplex.push(pt);
    }
    const fvals = simplex.map(fn);
    const order = Array.from({ length: d + 1 }, (_, i) => i);
    const c = new Float64Array(d), xr = new Float64Array(d), xe = new Float64Array(d), xc = new Float64Array(d);
    for (let it = 0; it < maxIter; it++) {
      order.sort((a, b) => fvals[a] - fvals[b]);
      const best = order[0], worst = order[d], sw = order[d - 1];
      if (fvals[worst] - fvals[best] < 1e-6) break;
      c.fill(0);
      for (let k = 0; k < d; k++) {
        const pt = simplex[order[k]];
        for (let j = 0; j < d; j++) c[j] += pt[j];
      }
      for (let j = 0; j < d; j++) c[j] /= d;
      for (let j = 0; j < d; j++) xr[j] = c[j] + (c[j] - simplex[worst][j]);
      const fr = fn(xr);
      if (fr < fvals[best]) {
        for (let j = 0; j < d; j++) xe[j] = c[j] + 2 * (xr[j] - c[j]);
        const fe = fn(xe);
        if (fe < fr) { simplex[worst] = Array.from(xe); fvals[worst] = fe; }
        else { simplex[worst] = Array.from(xr); fvals[worst] = fr; }
      } else if (fr < fvals[sw]) {
        simplex[worst] = Array.from(xr); fvals[worst] = fr;
      } else {
        if (fr < fvals[worst]) { for (let j = 0; j < d; j++) xc[j] = c[j] + 0.5 * (xr[j] - c[j]); }
        else { for (let j = 0; j < d; j++) xc[j] = c[j] + 0.5 * (simplex[worst][j] - c[j]); }
        const fc = fn(xc);
        if (fc < Math.min(fr, fvals[worst])) { simplex[worst] = Array.from(xc); fvals[worst] = fc; }
        else {
          const bp = simplex[best];
          for (let k = 1; k <= d; k++) {
            const idx = order[k], pt = simplex[idx];
            for (let j = 0; j < d; j++) pt[j] = bp[j] + 0.5 * (pt[j] - bp[j]);
            fvals[idx] = fn(pt);
          }
        }
      }
    }
    order.sort((a, b) => fvals[a] - fvals[b]);
    return { x: simplex[order[0]], f: fvals[order[0]] };
  }

  // Zoomed layered DP for a fixed visiting order ord.
  function zoomedOrderDP(depot, targets, ord, speeds, vMax, rMin, sScale, tRanges, hRanges, NT, NH) {
    const n = ord.length;
    const tGrid = [], xGrid = [], yGrid = [], hGrid = [];
    for (let k = 0; k < n; k++) {
      const tar = targets[ord[k]];
      const [tA, tB] = tRanges[k];
      const tg = new Float64Array(NT), xg = new Float64Array(NT), yg = new Float64Array(NT);
      for (let i = 0; i < NT; i++) {
        const t = NT === 1 ? tA : tA + (tB - tA) * i / (NT - 1);
        const st = targetState(tar, t, sScale);
        tg[i] = t; xg[i] = st.x; yg[i] = st.y;
      }
      tGrid.push(tg); xGrid.push(xg); yGrid.push(yg);
      const [hC, hHalf] = hRanges[k];
      const hg = new Float64Array(NH);
      for (let i = 0; i < NH; i++) {
        hg[i] = hHalf >= Math.PI - 1e-6
          ? (-Math.PI + TWO_PI * i / NH)
          : wrapPi(hC - hHalf + 2 * hHalf * i / Math.max(1, NH - 1));
      }
      hGrid.push(hg);
    }
    const S = NT * NH;
    let prev = new Float64Array(S).fill(1e18);
    const par = Array.from({ length: n }, () => new Int32Array(S).fill(-1));
    for (let ti = 0; ti < NT; ti++) {
      const dt = tGrid[0][ti]; if (dt <= 1e-4) continue;
      const x1 = xGrid[0][ti], y1 = yGrid[0][ti];
      const dE = Math.hypot(x1 - depot.x, y1 - depot.y);
      if (dE > vMax * dt + 1e-6) continue;
      for (let hi = 0; hi < NH; hi++) {
        for (let si = 0; si < speeds.length; si++) {
          const v = speeds[si], L = v * dt;
          if (dE > L + 1e-6) continue;
          if (dubinsMinLenFast(depot.x, depot.y, depot.th, x1, y1, hGrid[0][hi], rMin * v / vMax) <= L + 1e-6) {
            prev[ti * NH + hi] = L; break;
          }
        }
      }
    }
    for (let step = 1; step < n; step++) {
      const cur = new Float64Array(S).fill(1e18);
      const isLast = (step === n - 1);
      for (let ta = 0; ta < NT; ta++) {
        const t0v = tGrid[step - 1][ta], x0 = xGrid[step - 1][ta], y0 = yGrid[step - 1][ta];
        for (let tb = 0; tb < NT; tb++) {
          const dt = tGrid[step][tb] - t0v; if (dt <= 1e-4) continue;
          const x1 = xGrid[step][tb], y1 = yGrid[step][tb];
          const dE = Math.hypot(x1 - x0, y1 - y0);
          if (dE > vMax * dt + 1e-6) continue;
          for (let ha = 0; ha < NH; ha++) {
            const cPrev = prev[ta * NH + ha]; if (cPrev >= 1e17) continue;
            if (isLast) {
              const idxB = tb * NH;
              if (cPrev + speeds[0] * dt >= cur[idxB]) continue;
              for (let si = 0; si < speeds.length; si++) {
                const v = speeds[si], L = v * dt;
                if (dE > L + 1e-6 || cPrev + L >= cur[idxB]) continue;
                if (dubinsFreeEnd(x0, y0, hGrid[step - 1][ha], x1, y1, rMin * v / vMax).L <= L + 1e-6) {
                  cur[idxB] = cPrev + L; par[step][idxB] = ta * NH + ha; break;
                }
              }
            } else {
              for (let hb = 0; hb < NH; hb++) {
                const idxB = tb * NH + hb;
                if (cPrev + speeds[0] * dt >= cur[idxB]) continue;
                for (let si = 0; si < speeds.length; si++) {
                  const v = speeds[si], L = v * dt;
                  if (dE > L + 1e-6 || cPrev + L >= cur[idxB]) continue;
                  if (dubinsMinLenFast(x0, y0, hGrid[step - 1][ha], x1, y1, hGrid[step][hb], rMin * v / vMax) <= L + 1e-6) {
                    cur[idxB] = cPrev + L; par[step][idxB] = ta * NH + ha; break;
                  }
                }
              }
            }
          }
        }
      }
      prev = cur;
    }
    let bestIdx = -1, bestC = 1e18;
    for (let i = 0; i < S; i++) if (prev[i] < bestC) { bestC = prev[i]; bestIdx = i; }
    if (bestIdx < 0) return null;
    const times = new Array(n), headings = new Array(n).fill(0);
    let idx = bestIdx;
    for (let k = n - 1; k >= 0; k--) {
      times[k] = tGrid[k][Math.floor(idx / NH)];
      headings[k] = hGrid[k][idx % NH];
      idx = par[k][idx];
    }
    return { cost: bestC, times, headings };
  }

  // Convert a continuous (ord, times, headings) candidate into a fully verified
  // exact curvature-bounded tour with exact segment realization.
  function realizeTour(depot, targets, ord, times, headings, speeds, vMax, rMin, sScale) {
    const n = ord.length;
    const legs = [];
    const pts = new Array(n);
    let prevNode = { targetIdx: -1, pose: { x: depot.x, y: depot.y, th: depot.th }, t: 0 };
    let totalCost = 0;

    for (let k = 0; k < n; k++) {
      const tIdx = ord[k];
      const tar = targets[tIdx];
      const isLast = (k === n - 1);
      let tk = Math.max(tar.tMin, Math.min(tar.tMax, times[k]));
      if (tk <= prevNode.t + 1e-5) return null;
      let hk = wrapPi(headings[k]);
      let built = null;

      // Try exact realization at tk, then tiny positive nudges within [tMin, tMax]
      // to guard against tight lm == L rounding or rare close-range gaps.
      const nudges = [0, 2e-5, 1e-4, 5e-4, 2e-3];
      for (let ni = 0; ni < nudges.length && !built; ni++) {
        const tCand = Math.min(tar.tMax, tk + nudges[ni]);
        const dt = tCand - prevNode.t;
        if (dt <= 1e-5) continue;
        const st = targetState(tar, tCand, sScale);
        const dE = Math.hypot(st.x - prevNode.pose.x, st.y - prevNode.pose.y);
        if (dE > vMax * dt + 1e-6) continue;

        for (let si = 0; si < speeds.length && !built; si++) {
          const v = speeds[si], L = v * dt;
          if (dE > L + 1e-6) continue;
          const r = rMin * (v / vMax);
          if (isLast) {
            // Free final heading: start from closed-form free-end heading, then
            // scan heading offsets if needed to avoid any close-range gap.
            const fe = dubinsFreeEnd(prevNode.pose.x, prevNode.pose.y, prevNode.pose.th, st.x, st.y, r);
            if (fe.L > L + 1e-4) continue;
            const hTry = [fe.th, hk];
            for (let a = 0; a < 12; a++) hTry.push(wrapPi(fe.th + TWO_PI * (a + 1) / 13));
            for (let hi = 0; hi < hTry.length; hi++) {
              const q1 = { x: st.x, y: st.y, th: wrapPi(hTry[hi]) };
              const segs = tryDirectExact(prevNode.pose, q1, r, L);
              if (segs) { built = { t: tCand, pose: q1, v, r, segs }; break; }
            }
          } else {
            const lm = dubinsMinLenFast(prevNode.pose.x, prevNode.pose.y, prevNode.pose.th, st.x, st.y, hk, r);
            if (lm > L + 1e-4) continue;
            const q1 = { x: st.x, y: st.y, th: hk };
            const segs = tryDirectExact(prevNode.pose, q1, r, L);
            if (segs) { built = { t: tCand, pose: q1, v, r, segs }; break; }
          }
        }
      }

      if (!built) return null;
      const len = segsLength(built.segs);
      const endP = endPoseExact(prevNode.pose, built.segs);
      const nextNode = { targetIdx: tIdx, pose: { x: built.pose.x, y: built.pose.y, th: wrapPi(endP.th) }, t: built.t };
      legs.push({
        from: prevNode,
        to: nextNode,
        v: built.v,
        r: built.r,
        t0: prevNode.t,
        t1: built.t,
        length: len,
        segs: built.segs,
      });
      pts[tIdx] = { targetIdx: tIdx, pose: nextNode.pose, t: built.t };
      totalCost += len;
      prevNode = nextNode;
    }

    return { legs, cost: totalCost, tFinal: legs[legs.length - 1].t1, points: pts };
  }

  // Continuous optimization of (t_0..t_{n-1}, th_0..th_{n-1}) for a fixed visiting order.
  function polishOrderContinuous(depot, targets, ord, initT, initH, speeds, vMax, rMin, sScale, speedMode) {
    const n = ord.length;

    function evalPrefix(tPre, hPre) {
      let x0 = depot.x, y0 = depot.y, th0 = depot.th, tPrev = 0, tot = 0;
      const usedT = new Array(n), usedH = new Array(n);
      for (let k = 0; k < n - 1; k++) {
        const tar = targets[ord[k]];
        const tk = Math.max(tar.tMin, Math.min(tar.tMax, tPre[k]));
        if (tk <= tPrev + 1e-5) return { cost: 1e18 };
        const st = targetState(tar, tk, sScale);
        const dt = tk - tPrev, dE = Math.hypot(st.x - x0, st.y - y0);
        if (dE > vMax * dt + 1e-7) return { cost: 1e18 };
        let bestL = 1e18;
        const hk = wrapPi(hPre[k]);
        for (let si = 0; si < speeds.length; si++) {
          const v = speeds[si], L = v * dt;
          if (dE > L + 1e-7) continue;
          const r = rMin * v / vMax;
          if (dubinsMinLenFast(x0, y0, th0, st.x, st.y, hk, r) <= L + 1e-6) {
            bestL = L; break;
          }
        }
        if (bestL >= 1e17) return { cost: 1e18 };
        tot += bestL;
        usedT[k] = tk; usedH[k] = hk;
        x0 = st.x; y0 = st.y; th0 = hk; tPrev = tk;
      }
      const lastTar = targets[ord[n - 1]];
      let bestLast = 1e18, bestLastT = 0, bestLastH = 0;
      for (let si = 0; si < speeds.length; si++) {
        const v = speeds[si], r = rMin * v / vMax;
        const tLast = earliestInterceptFast(x0, y0, th0, tPrev, lastTar, 0, v, r, sScale, true, false);
        if (tLast !== null) {
          const L = v * (tLast - tPrev);
          if (L < bestLast) {
            bestLast = L; bestLastT = tLast;
            const st = targetState(lastTar, tLast, sScale);
            bestLastH = dubinsFreeEnd(x0, y0, th0, st.x, st.y, r).th;
          }
        }
      }
      if (bestLast >= 1e17) return { cost: 1e18 };
      usedT[n - 1] = bestLastT; usedH[n - 1] = bestLastH;
      return { cost: tot + bestLast, times: usedT, headings: usedH };
    }

    function evalFixedHeadings(hPre) {
      let x0 = depot.x, y0 = depot.y, th0 = depot.th, tPrev = 0;
      const ts = new Array(n), hs = new Array(n);
      for (let k = 0; k < n; k++) {
        const isLast = (k === n - 1);
        const hk = isLast ? 0 : wrapPi(hPre[k]);
        const tk = earliestInterceptFast(x0, y0, th0, tPrev, targets[ord[k]], hk, vMax, rMin, sScale, isLast, false);
        if (tk === null) return { cost: 1e18 };
        ts[k] = tk;
        const st = targetState(targets[ord[k]], tk, sScale);
        hs[k] = isLast ? dubinsFreeEnd(x0, y0, th0, st.x, st.y, rMin).th : hk;
        x0 = st.x; y0 = st.y; th0 = hs[k]; tPrev = tk;
      }
      return { cost: vMax * tPrev, times: ts, headings: hs };
    }

    let best = evalPrefix(initT.slice(0, n - 1), initH.slice(0, n - 1));

    // In fixed-speed mode, forward earliest-intercept optimization over headings
    // smoothly pulls all arrival times together without coupling drag.
    if (speedMode === 'fixed') {
      const fh = initH.slice(0, n - 1);
      let fBest = evalFixedHeadings(fh);
      if (fBest.cost < 1e17) {
        for (const step of [0.6, 0.25, 0.1, 0.03, 0.01, 0.003]) {
          for (let pass = 0; pass < 3; pass++) {
            let imp = false;
            for (let k = 0; k < n - 1; k++) {
              if (step >= 0.59 && pass === 0) {
                let bh = fh[k];
                for (let a = 0; a < 16; a++) {
                  fh[k] = -Math.PI + TWO_PI * a / 16;
                  const r = evalFixedHeadings(fh);
                  if (r.cost < fBest.cost - 1e-6) { fBest = r; bh = fh[k]; imp = true; }
                }
                fh[k] = bh;
              } else {
                const orig = fh[k];
                for (const dir of [-1, 1]) {
                  fh[k] = wrapPi(orig + dir * step);
                  const r = evalFixedHeadings(fh);
                  if (r.cost < fBest.cost - 1e-6) { fBest = r; imp = true; break; }
                  fh[k] = orig;
                }
              }
            }
            if (!imp) break;
          }
        }
        const nmH = nelderMead((v) => evalFixedHeadings(v).cost, fh, Array(n - 1).fill(0.12), 200);
        if (nmH.f < fBest.cost - 1e-6) {
          const r = evalFixedHeadings(nmH.x);
          if (r.cost < fBest.cost) fBest = r;
        }
        if (fBest.cost < best.cost) best = fBest;
      }
    }

    if (best.cost >= 1e17) return null;

    // Joint (t_0..t_{n-2}, th_0..th_{n-2}) coordinate + pairwise + speed-threshold + Nelder-Mead
    let curT = best.times.slice(0, n - 1), curH = best.headings.slice(0, n - 1);
    for (const sc of [1.0, 0.4, 0.15, 0.05, 0.015, 0.004]) {
      for (let pass = 0; pass < 3; pass++) {
        let imp = false;
        for (let k = 0; k < n - 1; k++) {
          const tar = targets[ord[k]];
          const dtStep = Math.max(0.002, (tar.tMax - tar.tMin) * 0.08 * sc);
          const tOrig = curT[k];
          for (const dir of [-1, 1]) {
            curT[k] = Math.max(tar.tMin, Math.min(tar.tMax, tOrig + dir * dtStep));
            const r = evalPrefix(curT, curH);
            if (r.cost < best.cost - 1e-6) { best = r; imp = true; break; }
            curT[k] = tOrig;
          }
          if (sc >= 0.4 && speedMode === 'variable') {
            let px = depot.x, py = depot.y, pth = depot.th, pt = 0;
            if (k > 0) {
              const pst = targetState(targets[ord[k - 1]], curT[k - 1], sScale);
              px = pst.x; py = pst.y; pth = curH[k - 1]; pt = curT[k - 1];
            }
            for (let si = 0; si < speeds.length; si++) {
              const v = speeds[si];
              const te = earliestInterceptFast(px, py, pth, pt, tar, curH[k], v, rMin * v / vMax, sScale, false);
              if (te !== null) {
                const tSave = curT[k]; curT[k] = te;
                const r = evalPrefix(curT, curH);
                if (r.cost < best.cost - 1e-6) { best = r; imp = true; } else curT[k] = tSave;
              }
            }
          }
          const hOrig = curH[k];
          if (sc >= 0.99 && pass === 0) {
            let bh = hOrig;
            for (let a = 0; a < 16; a++) {
              curH[k] = -Math.PI + TWO_PI * a / 16;
              const r = evalPrefix(curT, curH);
              if (r.cost < best.cost - 1e-6) { best = r; bh = curH[k]; imp = true; }
            }
            curH[k] = bh;
          } else {
            for (const dir of [-1, 1]) {
              curH[k] = wrapPi(hOrig + dir * 0.5 * sc);
              const r = evalPrefix(curT, curH);
              if (r.cost < best.cost - 1e-6) { best = r; imp = true; break; }
              curH[k] = hOrig;
            }
          }
          if (k < n - 2) {
            const t0a = curT[k], t0b = curT[k + 1];
            const tarB = targets[ord[k + 1]];
            for (const [da, db] of [[1, 1], [-1, -1], [1, -1], [-1, 1]]) {
              curT[k] = Math.max(tar.tMin, Math.min(tar.tMax, t0a + da * dtStep));
              curT[k + 1] = Math.max(tarB.tMin, Math.min(tarB.tMax, t0b + db * dtStep));
              const r = evalPrefix(curT, curH);
              if (r.cost < best.cost - 1e-6) { best = r; imp = true; break; }
              curT[k] = t0a; curT[k + 1] = t0b;
            }
          }
        }
        if (!imp) break;
      }
    }

    const xInit = [...curT, ...curH];
    const steps = [
      ...curT.map((_, k) => Math.max(0.05, (targets[ord[k]].tMax - targets[ord[k]].tMin) * 0.04)),
      ...curH.map(() => 0.25),
    ];
    const nm = nelderMead((v) => evalPrefix(v.slice(0, n - 1), v.slice(n - 1)).cost, xInit, steps, 240);
    if (nm.f < best.cost - 1e-6) {
      const r = evalPrefix(nm.x.slice(0, n - 1), nm.x.slice(n - 1));
      if (r.cost < best.cost) best = r;
    }

    return { ord, cost: best.cost, times: best.times, headings: best.headings };
  }

  // Deterministic Held-Karp subset DP over all visiting orders (for n <= 6)
  // to discover top distinct visiting orders and time/heading basins.
  function discoverGlobalOrders(depot, targets, speeds, vMax, rMin, sScale, speedMode) {
    const n = targets.length;
    if (n > 6) return [];
    const numMasks = 1 << n, fullMask = numMasks - 1;
    const cands = [];
    const byKey = new Map();
    const pushCand = (ord, cost, times, headings) => {
      const key = ord.join(',');
      const ex = byKey.get(key);
      if (!ex) {
        const obj = { ord, cost, times, headings };
        byKey.set(key, obj);
        cands.push(obj);
      } else if (cost < ex.cost) {
        ex.cost = cost; ex.times = times; ex.headings = headings;
      }
    };

    if (speedMode === 'fixed') {
      const NH = 10;
      for (const hShift of [0, Math.PI / NH]) {
        const hGrid = Array.from({ length: NH }, (_, k) => wrapPi(-Math.PI + hShift + TWO_PI * k / NH));
        const strideU = NH, strideM = n * NH;
        const dp = new Float64Array(numMasks * strideM).fill(1e18);
        const parU = new Int32Array(numMasks * strideM).fill(-1);
        const parH = new Int32Array(numMasks * strideM).fill(-1);

        for (let u = 0; u < n; u++) {
          const m = 1 << u;
          for (let hi = 0; hi < NH; hi++) {
            const t1 = earliestInterceptFast(depot.x, depot.y, depot.th, 0, targets[u], hGrid[hi], vMax, rMin, sScale, false, true);
            if (t1 !== null) dp[m * strideM + u * strideU + hi] = t1;
          }
        }
        for (let mask = 1; mask < fullMask; mask++) {
          for (let u = 0; u < n; u++) {
            if (!(mask & (1 << u))) continue;
            for (let ha = 0; ha < NH; ha++) {
              const tA = dp[mask * strideM + u * strideU + ha];
              if (tA >= 1e17) continue;
              const stA = targetState(targets[u], tA, sScale);
              for (let w = 0; w < n; w++) {
                if (mask & (1 << w)) continue;
                const nMask = mask | (1 << w);
                const isLast = (nMask === fullMask);
                if (isLast) {
                  const tB = earliestInterceptFast(stA.x, stA.y, hGrid[ha], tA, targets[w], 0, vMax, rMin, sScale, true, true);
                  if (tB !== null) {
                    const idx = nMask * strideM + w * strideU;
                    if (tB < dp[idx]) { dp[idx] = tB; parU[idx] = u; parH[idx] = ha; }
                  }
                } else {
                  for (let hb = 0; hb < NH; hb++) {
                    const tB = earliestInterceptFast(stA.x, stA.y, hGrid[ha], tA, targets[w], hGrid[hb], vMax, rMin, sScale, false, true);
                    if (tB !== null) {
                      const idx = nMask * strideM + w * strideU + hb;
                      if (tB < dp[idx]) { dp[idx] = tB; parU[idx] = u; parH[idx] = ha; }
                    }
                  }
                }
              }
            }
          }
        }
        // Extract best order for EVERY (penultimate u, final w) pair so runner-up orders are never pruned!
        for (let w = 0; w < n; w++) {
          const prevMask = fullMask ^ (1 << w);
          for (let u = 0; u < n; u++) {
            if (u === w) continue;
            let bestT = 1e18, bestHa = -1;
            for (let ha = 0; ha < NH; ha++) {
              const tA = dp[prevMask * strideM + u * strideU + ha];
              if (tA >= 1e17) continue;
              const stA = targetState(targets[u], tA, sScale);
              const tB = earliestInterceptFast(stA.x, stA.y, hGrid[ha], tA, targets[w], 0, vMax, rMin, sScale, true, true);
              if (tB !== null && tB < bestT) { bestT = tB; bestHa = ha; }
            }
            if (bestHa >= 0) {
              const ord = new Array(n), times = new Array(n), headings = new Array(n).fill(0);
              ord[n - 1] = w; times[n - 1] = bestT; headings[n - 1] = 0;
              let cm = prevMask, cu = u, ch = bestHa;
              for (let k = n - 2; k >= 0; k--) {
                const ci = cm * strideM + cu * strideU + ch;
                ord[k] = cu; times[k] = dp[ci]; headings[k] = hGrid[ch];
                const pu = parU[ci], ph = parH[ci];
                cm ^= (1 << cu); cu = pu; ch = ph;
              }
              pushCand(ord, vMax * bestT, times, headings);
            }
          }
        }
      }
    }

    // Time-heading subset DP (primary in variable mode; also catches delayed-leg basins in fixed mode)
    const NT = speedMode === 'variable' ? 16 : 12;
    const NH = 8;
    const S = NT * NH;
    const hGrid = Array.from({ length: NH }, (_, k) => -Math.PI + TWO_PI * k / NH);
    const fracs = speedMode === 'variable' ? [1.0, 0.65] : [0.85];
    for (const tFrac of fracs) {
      const tGrid = [], xGrid = [], yGrid = [];
      for (let i = 0; i < n; i++) {
        const tar = targets[i];
        const tg = new Float64Array(NT), xg = new Float64Array(NT), yg = new Float64Array(NT);
        const span = (tar.tMax - tar.tMin) * tFrac;
        for (let k = 0; k < NT; k++) {
          const t = (k === NT - 1) ? tar.tMax : (tar.tMin + span * k / (NT - 2));
          const st = targetState(tar, t, sScale);
          tg[k] = t; xg[k] = st.x; yg[k] = st.y;
        }
        tGrid.push(tg); xGrid.push(xg); yGrid.push(yg);
      }
      const strideU = S, strideM = n * S;
      const dp = new Float64Array(numMasks * strideM).fill(1e18);
      const parU = new Int32Array(numMasks * strideM).fill(-1);
      const parS = new Int32Array(numMasks * strideM).fill(-1);

      for (let u = 0; u < n; u++) {
        const m = 1 << u;
        for (let ti = 0; ti < NT; ti++) {
          const dt = tGrid[u][ti]; if (dt <= 1e-4) continue;
          const x1 = xGrid[u][ti], y1 = yGrid[u][ti];
          const dE = Math.hypot(x1 - depot.x, y1 - depot.y);
          if (dE > vMax * dt + 1e-6) continue;
          for (let hi = 0; hi < NH; hi++) {
            for (let si = 0; si < speeds.length; si++) {
              const v = speeds[si], L = v * dt;
              if (dE > L + 1e-6) continue;
              if (dubinsMinLenFast(depot.x, depot.y, depot.th, x1, y1, hGrid[hi], rMin * v / vMax) <= L + 1e-6) {
                dp[m * strideM + u * strideU + ti * NH + hi] = L; break;
              }
            }
          }
        }
      }
      for (let mask = 1; mask < fullMask; mask++) {
        for (let u = 0; u < n; u++) {
          if (!(mask & (1 << u))) continue;
          const baseU = mask * strideM + u * strideU;
          for (let ta = 0; ta < NT; ta++) {
            let anyH = false;
            for (let ha = 0; ha < NH; ha++) if (dp[baseU + ta * NH + ha] < 1e17) { anyH = true; break; }
            if (!anyH) continue;
            const t0v = tGrid[u][ta], x0 = xGrid[u][ta], y0 = yGrid[u][ta];
            for (let w = 0; w < n; w++) {
              if (mask & (1 << w)) continue;
              const nMask = mask | (1 << w);
              const isLast = (nMask === fullMask);
              const baseW = nMask * strideM + w * strideU;
              for (let tb = 0; tb < NT; tb++) {
                const dt = tGrid[w][tb] - t0v; if (dt <= 1e-4) continue;
                const x1 = xGrid[w][tb], y1 = yGrid[w][tb];
                const dE = Math.hypot(x1 - x0, y1 - y0);
                if (dE > vMax * dt + 1e-6) continue;
                for (let ha = 0; ha < NH; ha++) {
                  const cPrev = dp[baseU + ta * NH + ha];
                  if (cPrev >= 1e17) continue;
                  if (isLast) {
                    const idxB = baseW + tb * NH;
                    if (cPrev + speeds[0] * dt >= dp[idxB]) continue;
                    for (let si = 0; si < speeds.length; si++) {
                      const v = speeds[si], L = v * dt;
                      if (dE > L + 1e-6 || cPrev + L >= dp[idxB]) continue;
                      if (dubinsFreeEnd(x0, y0, hGrid[ha], x1, y1, rMin * v / vMax).L <= L + 1e-6) {
                        dp[idxB] = cPrev + L; parU[idxB] = u; parS[idxB] = ta * NH + ha; break;
                      }
                    }
                  } else {
                    for (let hb = 0; hb < NH; hb++) {
                      const idxB = baseW + tb * NH + hb;
                      if (cPrev + speeds[0] * dt >= dp[idxB]) continue;
                      for (let si = 0; si < speeds.length; si++) {
                        const v = speeds[si], L = v * dt;
                        if (dE > L + 1e-6 || cPrev + L >= dp[idxB]) continue;
                        if (dubinsMinLenFast(x0, y0, hGrid[ha], x1, y1, hGrid[hb], rMin * v / vMax) <= L + 1e-6) {
                          dp[idxB] = cPrev + L; parU[idxB] = u; parS[idxB] = ta * NH + ha; break;
                        }
                      }
                    }
                  }
                }
              }
            }
          }
        }
      }
      for (let w = 0; w < n; w++) {
        const baseW = fullMask * strideM + w * strideU;
        for (let tb = 0; tb < NT; tb++) {
          const idx = baseW + tb * NH;
          if (dp[idx] < 1e17) {
            const ord = new Array(n), times = new Array(n), headings = new Array(n).fill(0);
            let cm = fullMask, cu = w, cs = tb * NH;
            for (let k = n - 1; k >= 0; k--) {
              const ci = cm * strideM + cu * strideU + cs;
              ord[k] = cu;
              times[k] = tGrid[cu][Math.floor(cs / NH)];
              headings[k] = hGrid[cs % NH];
              const pu = parU[ci], ps = parS[ci];
              cm ^= (1 << cu); cu = pu; cs = ps;
            }
            pushCand(ord, dp[idx], times, headings);
          }
        }
      }
    }

    cands.sort((a, b) => a.cost - b.cost);
    return cands;
  }

  // Algorithm 2: uniform random time in the window and uniform random heading.
  function randomSampleNode(target, targetIdx, speedScale, rand) {
    const t = target.tMin + (target.tMax - target.tMin) * rand();
    const st = targetState(target, t, speedScale);
    return { targetIdx, pose: { x: st.x, y: st.y, th: -Math.PI + TWO_PI * rand() }, t };
  }

  function finalizeResult(depot, targets, incumbent, initialCost, history, lastClusters, rMin, speedScale, tStartMs) {
    let maxRendezvousErr = 0;
    let maxCurvature = 0;
    let maxCurvViolation = 0;
    let allInWindows = true;
    const visitOrder = [];

    for (let k = 0; k < incumbent.legs.length; k++) {
      const leg = incumbent.legs[k];
      const tIdx = leg.to.targetIdx;
      const tar = targets[tIdx];
      const endP = endPoseExact(leg.from.pose, leg.segs);
      const tarAtT = targetState(tar, leg.t1, speedScale);
      const rErr = Math.hypot(endP.x - tarAtT.x, endP.y - tarAtT.y);
      if (rErr > maxRendezvousErr) maxRendezvousErr = rErr;

      if (leg.t1 < tar.tMin - 1e-5 || leg.t1 > tar.tMax + 1e-5) allInWindows = false;

      const legKappaLimit = 1 / leg.r;
      for (let s = 0; s < leg.segs.length; s++) {
        const [kind, len, rho] = leg.segs[s];
        if (kind !== 'S' && len > 1e-9) {
          const kappa = 1 / rho;
          if (kappa > maxCurvature) maxCurvature = kappa;
          const viol = kappa - legKappaLimit;
          if (viol > maxCurvViolation) maxCurvViolation = viol;
        }
      }

      visitOrder.push({
        order: k + 1,
        targetIdx: tIdx,
        label: tar.label || `T${tIdx + 1}`,
        t: leg.t1,
        x: leg.to.pose.x,
        y: leg.to.pose.y,
        th: leg.to.pose.th,
        speed: leg.v,
        radius: leg.r,
        legLength: leg.length,
      });
    }

    const solveMs = (typeof performance !== 'undefined' ? performance.now() : Date.now()) - tStartMs;

    return {
      feasible: true,
      legs: incumbent.legs,
      visitOrder,
      totalDist: incumbent.cost,
      initialCost,
      tFinal: incumbent.tFinal,
      history,
      samples: lastClusters,
      metrics: {
        maxRendezvousErr,
        maxCurvature,
        curvLimit: 1 / rMin,
        maxCurvViolation,
        allInWindows,
        solveMs,
      },
    };
  }

  // One IRG-TSP run (Algorithms 1 to 4) plus continuous refinement.
  function* run(problem, opts = {}) {
    const tStartMs = typeof performance !== 'undefined' ? performance.now() : Date.now();
    const depot = problem.depot;
    const targets = problem.targets;
    const vMax = opts.vMax ?? V_MAX;
    const rMin = opts.rMin ?? 4.0;
    const speedScale = opts.speedScale ?? 1.0;
    const speedMode = opts.speedMode || 'fixed';
    const iterations = Math.max(1, Math.min(2000, opts.iterations ?? 30));
    const seed = opts.seed ?? 1;
    const rand = makeRng(seed);
    const speeds = speedSet(vMax, speedMode);
    const nTar = targets.length;
    const doGlobalRefine = opts._globalRefine !== false;

    // ---- Step 1: GenerateInitialTour (Alg. 3 + Alg. 4 DAG-DFS, exact DP fallback) ----
    const initClusters = Array.from({ length: nTar }, () => []);
    let incumbent = null;

    const initBatch = 10;
    for (let round = 0; round < 3 && !incumbent; round++) {
      for (let i = 0; i < nTar; i++) {
        for (let k = 0; k < initBatch; k++) {
          initClusters[i].push(randomSampleNode(targets[i], i, speedScale, rand));
        }
      }
      const graph = buildSampleGraph(depot, initClusters, speeds, rMin, vMax);
      const edgeCache = new Map();
      for (let lazy = 0; lazy < 4; lazy++) {
        const cand = dagDfsInitialTour(graph);
        if (!cand) break;
        const verified = verifyTourLazy(graph, cand, edgeCache);
        if (verified) {
          const pts = new Array(nTar);
          for (let k = 0; k < verified.legs.length; k++) {
            const nw = verified.legs[k].to;
            pts[nw.targetIdx] = { targetIdx: nw.targetIdx, pose: nw.pose, t: nw.t };
          }
          incumbent = { ...verified, points: pts };
          break;
        }
      }
      if (!incumbent) {
        for (let lazy = 0; lazy < 4; lazy++) {
          const cand = exactGtspDP(graph);
          if (!cand) break;
          const verified = verifyTourLazy(graph, cand, edgeCache);
          if (verified) {
            const pts = new Array(nTar);
            for (let k = 0; k < verified.legs.length; k++) {
              const nw = verified.legs[k].to;
              pts[nw.targetIdx] = { targetIdx: nw.targetIdx, pose: nw.pose, t: nw.t };
            }
            incumbent = { ...verified, points: pts };
            break;
          }
        }
      }
    }

    // Helper: realize a polished candidate with smooth gap-penalized Stage B repair.
    function realizePolished(pol, capCost) {
      let real = realizeTour(depot, targets, pol.ord, pol.times, pol.headings, speeds, vMax, rMin, speedScale);
      if (real) return real;
      const evalPen = (tPre, hPre) => {
        let x0 = depot.x, y0 = depot.y, th0 = depot.th, tPrev = 0, tot = 0, pen = 0;
        const usedT = new Array(nTar), usedH = new Array(nTar);
        for (let k = 0; k < nTar - 1; k++) {
          const tar = targets[pol.ord[k]];
          const tk = Math.max(tar.tMin, Math.min(tar.tMax, tPre[k]));
          if (tk <= tPrev + 1e-5) return { obj: 1e18, cost: 1e18, pen: 1e18 };
          const st = targetState(tar, tk, speedScale);
          const dt = tk - tPrev, dE = Math.hypot(st.x - x0, st.y - y0);
          if (dE > vMax * dt + 1e-7) return { obj: 1e18, cost: 1e18, pen: 1e18 };
          const hk = wrapPi(hPre[k]);
          let bestObj = 1e18, bestL = 1e18, bestP = 1e18;
          for (let si = 0; si < speeds.length; si++) {
            const v = speeds[si], L = v * dt;
            if (dE > L + 1e-7) continue;
            const r = rMin * v / vMax;
            const lm = dubinsMinLenFast(x0, y0, th0, st.x, st.y, hk, r);
            if (L < lm - 1e-6) continue;
            let pLeg = 0;
            if (L > lm + 1e-4 && L < lm + TWO_PI * r - 1e-5 && !circlesFar4r(x0, y0, th0, st.x, st.y, hk, r)) {
              const info = Coop.classify({ x: x0, y: y0, th: th0 }, { x: st.x, y: st.y, th: hk }, r);
              if (info.l1 !== null && L > info.l1 + 1e-5 && L < info.l2 - 1e-5) {
                if (!radiusBracketHit(x0, y0, th0, st.x, st.y, hk, r, L)) {
                  pLeg = 80 + 15 * Math.min(L - info.l1, info.l2 - L);
                }
              }
            }
            if (L + pLeg < bestObj) { bestObj = L + pLeg; bestL = L; bestP = pLeg; }
          }
          if (bestObj >= 1e17) return { obj: 1e18, cost: 1e18, pen: 1e18 };
          tot += bestL; pen += bestP;
          usedT[k] = tk; usedH[k] = hk;
          x0 = st.x; y0 = st.y; th0 = hk; tPrev = tk;
        }
        const lastTar = targets[pol.ord[nTar - 1]];
        let bestLast = 1e18, bestLastT = 0, bestLastH = 0;
        for (let si = 0; si < speeds.length; si++) {
          const v = speeds[si], r = rMin * v / vMax;
          const tLast = earliestInterceptFast(x0, y0, th0, tPrev, lastTar, 0, v, r, speedScale, true, false);
          if (tLast !== null) {
            const L = v * (tLast - tPrev);
            if (L < bestLast) {
              bestLast = L; bestLastT = tLast;
              const st = targetState(lastTar, tLast, speedScale);
              bestLastH = dubinsFreeEnd(x0, y0, th0, st.x, st.y, r).th;
            }
          }
        }
        if (bestLast >= 1e17) return { obj: 1e18, cost: 1e18, pen: 1e18 };
        usedT[nTar - 1] = bestLastT; usedH[nTar - 1] = bestLastH;
        return { obj: tot + bestLast + pen, cost: tot + bestLast, pen, times: usedT, headings: usedH };
      };

      const repT = pol.times.slice(0, nTar - 1), repH = pol.headings.slice(0, nTar - 1);
      let bestR = evalPen(repT, repH);
      if (bestR.obj < 1e17) {
        for (const sc of [1.0, 0.35, 0.12, 0.03]) {
          for (let pass = 0; pass < 3; pass++) {
            let imp = false;
            for (let k = 0; k < nTar - 1; k++) {
              const tar = targets[pol.ord[k]];
              const dtStep = Math.max(0.005, (tar.tMax - tar.tMin) * 0.08 * sc);
              if (sc >= 0.99 && pass === 0) {
                let bh = repH[k];
                for (let a = 0; a < 16; a++) {
                  repH[k] = -Math.PI + TWO_PI * a / 16;
                  const r = evalPen(repT, repH);
                  if (r.obj < bestR.obj - 1e-5) { bestR = r; bh = repH[k]; imp = true; }
                }
                repH[k] = bh;
              } else {
                const ho = repH[k];
                for (const dir of [-1, 1]) {
                  repH[k] = wrapPi(ho + dir * 0.5 * sc);
                  const r = evalPen(repT, repH);
                  if (r.obj < bestR.obj - 1e-5) { bestR = r; imp = true; break; }
                  repH[k] = ho;
                }
              }
              const to = repT[k];
              for (const dir of [-1, 1]) {
                repT[k] = Math.max(tar.tMin, Math.min(tar.tMax, to + dir * dtStep));
                const r = evalPen(repT, repH);
                if (r.obj < bestR.obj - 1e-5) { bestR = r; imp = true; break; }
                repT[k] = to;
              }
            }
            if (!imp) break;
          }
        }
        if (bestR.pen < 1e-3) {
          const preNm = bestR;
          const xRep = [...repT, ...repH];
          const stRep = [
            ...repT.map((_, k) => Math.max(0.03, (targets[pol.ord[k]].tMax - targets[pol.ord[k]].tMin) * 0.03)),
            ...repH.map(() => 0.18),
          ];
          const nmR = nelderMead((v) => evalPen(v.slice(0, nTar - 1), v.slice(nTar - 1)).obj, xRep, stRep, 180);
          if (nmR.f < preNm.obj - 1e-5) {
            const r2 = evalPen(nmR.x.slice(0, nTar - 1), nmR.x.slice(nTar - 1));
            if (r2.pen < 1e-3 && r2.cost < capCost) {
              real = realizeTour(depot, targets, pol.ord, r2.times, r2.headings, speeds, vMax, rMin, speedScale);
            }
          }
          if (!real && preNm.cost < capCost) {
            real = realizeTour(depot, targets, pol.ord, preNm.times, preNm.headings, speeds, vMax, rMin, speedScale);
          }
        }
      }
      return real;
    }

    // Deterministic Held-Karp fallback if random initial samples missed a narrow window.
    let globalCands = null;
    if (!incumbent && doGlobalRefine) {
      globalCands = discoverGlobalOrders(depot, targets, speeds, vMax, rMin, speedScale, speedMode);
      for (let i = 0; i < Math.min(12, globalCands.length); i++) {
        const c = globalCands[i];
        const pol = polishOrderContinuous(depot, targets, c.ord, c.times, c.headings, speeds, vMax, rMin, speedScale, speedMode);
        if (!pol) continue;
        const real = realizePolished(pol, incumbent ? incumbent.cost - 1e-5 : 1e18);
        if (real && (!incumbent || real.cost < incumbent.cost)) incumbent = real;
      }
    }

    if (!incumbent) {
      return {
        feasible: false,
        reason: 'No feasible interception tour found within the time windows.',
        history: [],
        legs: [],
        samples: initClusters,
      };
    }

    const initialCost = incumbent.cost;
    const history = [{ iter: 0, cost: incumbent.cost, tFinal: incumbent.tFinal }];
    let lastClusters = initClusters;

    // ---- Step 2: Fast IRG Tour Improvement Loop (Alg. 1) ----
    const nRand = opts.nRand ?? 6;
    const nLocal = opts.nLocal ?? 5;
    const LEVELS = 8;

    for (let iter = 1; iter <= iterations; iter++) {
      const scale = Math.pow(0.5, (iter - 1) % LEVELS);
      const clusters = Array.from({ length: nTar }, () => []);
      for (let i = 0; i < nTar; i++) {
        clusters[i].push(incumbent.points[i]);
        for (let k = 0; k < nRand; k++) {
          clusters[i].push(randomSampleNode(targets[i], i, speedScale, rand));
        }
        const inc = incumbent.points[i];
        const span = targets[i].tMax - targets[i].tMin;
        for (let k = 0; k < nLocal; k++) {
          const t = Math.max(targets[i].tMin,
            Math.min(targets[i].tMax, inc.t + (2 * rand() - 1) * 0.25 * span * scale));
          const th = wrapPi(inc.pose.th + (2 * rand() - 1) * Math.PI * 0.5 * scale);
          const st = targetState(targets[i], t, speedScale);
          clusters[i].push({ targetIdx: i, pose: { x: st.x, y: st.y, th }, t });
        }
      }

      const graph = buildSampleGraph(depot, clusters, speeds, rMin, vMax);
      const edgeCache = new Map();
      for (let k = 0; k < incumbent.legs.length; k++) {
        const leg = incumbent.legs[k];
        const uNode = k === 0 ? 0 : graph.clusterStart[leg.from.targetIdx];
        const wNode = graph.clusterStart[leg.to.targetIdx];
        edgeCache.set(`${uNode}->${wNode}`, leg.segs);
      }

      for (let lazy = 0; lazy < 4; lazy++) {
        const cand = exactGtspDP(graph);
        if (!cand || cand.cost >= incumbent.cost - 1e-6) break;
        const verified = verifyTourLazy(graph, cand, edgeCache);
        if (verified) {
          if (verified.cost < incumbent.cost - 1e-6) {
            const pts = new Array(nTar);
            for (let k = 0; k < verified.legs.length; k++) {
              const nw = verified.legs[k].to;
              pts[nw.targetIdx] = { targetIdx: nw.targetIdx, pose: nw.pose, t: nw.t };
            }
            incumbent = { ...verified, points: pts };
          }
          break;
        }
      }

      history.push({ iter, cost: incumbent.cost, tFinal: incumbent.tFinal });
      lastClusters = clusters;
      yield;
    }

    // ---- Step 3: Global Order Verification + Continuous Space-Time-Heading Polishing ----
    const polishList = [];
    const seenPol = new Set();
    const addToPolish = (ord, times, headings, cost) => {
      const key = ord.join(',');
      if (!seenPol.has(key)) {
        seenPol.add(key);
        polishList.push({ ord, times, headings, cost });
      }
    };

    // Always include the IRG incumbent's visiting order.
    addToPolish(
      incumbent.legs.map((l) => l.to.targetIdx),
      incumbent.legs.map((l) => l.t1),
      incumbent.legs.map((l) => l.to.pose.th),
      incumbent.cost
    );

    if (doGlobalRefine) {
      if (!globalCands) {
        globalCands = discoverGlobalOrders(depot, targets, speeds, vMax, rMin, speedScale, speedMode);
      }
      const topK = Math.min(10, globalCands.length);
      for (let i = 0; i < topK; i++) {
        const c = globalCands[i];
        addToPolish(c.ord, c.times, c.headings, c.cost);
      }
    }

    for (let pi = 0; pi < polishList.length; pi++) {
      let cand = polishList[pi];
      if (speedMode === 'variable' && doGlobalRefine) {
        for (let z = 0; z < 2; z++) {
          const f = Math.pow(0.32, z + 1);
          const tR = cand.ord.map((idx, k) => {
            const tar = targets[idx], hw = (tar.tMax - tar.tMin) * 0.35 * f;
            return [Math.max(tar.tMin, cand.times[k] - hw), Math.min(tar.tMax, cand.times[k] + hw)];
          });
          const hR = cand.ord.map((_, k) => [cand.headings[k], Math.PI * 0.55 * f]);
          const rz = zoomedOrderDP(depot, targets, cand.ord, speeds, vMax, rMin, speedScale, tR, hR, 16, 8);
          if (rz && rz.cost < cand.cost) cand = { ord: cand.ord, ...rz };
        }
      }
      const pol = polishOrderContinuous(depot, targets, cand.ord, cand.times, cand.headings, speeds, vMax, rMin, speedScale, speedMode);
      if (pol && pol.cost < incumbent.cost - 1e-5) {
        const real = realizePolished(pol, incumbent.cost - 1e-5);
        if (real && real.cost < incumbent.cost - 1e-5) {
          incumbent = real;
        }
      }
    }

    if (history.length > 0 && incumbent.cost < history[history.length - 1].cost - 1e-6) {
      history[history.length - 1] = { iter: iterations, cost: incumbent.cost, tFinal: incumbent.tFinal };
    }

    return finalizeResult(depot, targets, incumbent, initialCost, history, lastClusters, rMin, speedScale, tStartMs);
  }

  // Independent runs of IRG-TSP with different random streams; global deterministic
  // order discovery runs once on the first pass so multi-run search stays fast.
  function* search(problem, opts = {}) {
    const runs = opts.restarts ?? RESTARTS;
    const seed = opts.seed ?? 1;
    let best = null, last = null;
    for (let k = 0; k < runs; k++) {
      const g = run(problem, { ...opts, seed: seed + 7919 * k, _globalRefine: k === 0 });
      let step = g.next();
      while (!step.done) {
        yield { run: k + 1, runs, best };
        step = g.next();
      }
      last = step.value;
      if (last.feasible && (!best || last.totalDist < best.totalDist)) best = last;
      yield { run: k + 1, runs, best };
    }
    return best || last;
  }

  function solve(problem, opts = {}) {
    const g = search(problem, opts);
    let step = g.next();
    while (!step.done) step = g.next();
    return step.value;
  }

  function agentPoseAtTime(solution, t) {
    if (!solution || !solution.feasible || !solution.legs.length) return null;
    const legs = solution.legs;
    if (t <= 0) return { ...legs[0].from.pose, legIdx: 0, speed: legs[0].v };
    for (let k = 0; k < legs.length; k++) {
      const leg = legs[k];
      if (t <= leg.t1 || k === legs.length - 1) {
        const dt = Math.max(0, Math.min(leg.t1 - leg.t0, t - leg.t0));
        const pose = poseAtDistance(leg.from.pose, leg.segs, leg.v * dt);
        return { ...pose, legIdx: k, speed: leg.v };
      }
    }
    const last = legs[legs.length - 1];
    return { ...last.to.pose, legIdx: legs.length - 1, speed: last.v };
  }

  function sampleSolutionPolyline(solution, step = 0.25) {
    if (!solution || !solution.feasible) return [];
    const pts = [];
    for (let k = 0; k < solution.legs.length; k++) {
      const leg = solution.legs[k];
      let p = leg.from.pose;
      let sAcc = 0;
      if (k === 0) pts.push({ x: p.x, y: p.y, th: p.th, t: leg.t0, legIdx: k });
      for (let si = 0; si < leg.segs.length; si++) {
        const seg = leg.segs[si];
        const len = seg[1];
        if (len <= 1e-9) continue;
        const n = Math.max(1, Math.ceil(len / step));
        for (let j = 1; j <= n; j++) {
          const frac = j / n;
          const q = advanceSeg(p, [seg[0], len * frac, seg[2]]);
          const sCur = sAcc + len * frac;
          pts.push({ x: q.x, y: q.y, th: q.th, t: leg.t0 + sCur / leg.v, legIdx: k });
        }
        p = advanceSeg(p, seg);
        sAcc += len;
      }
    }
    return pts;
  }

  function getPreset(key) {
    const presets = {
      crossing: {
        name: 'Crossing corridors',
        rMin: 4.0,
        speedRatio: 0.30,
        speedMode: 'fixed',
        depot: { x: -22, y: -18, th: 0.35 },
        targets: [
          { label: 'T1', kind: 'linear', x0: -20, y0: 10, vx: 1.15, vy: 0.35, tMin: 1, tMax: 28 },
          { label: 'T2', kind: 'linear', x0: -10, y0: -22, vx: 0.75, vy: 0.95, tMin: 1, tMax: 28 },
          { label: 'T3', kind: 'linear', x0: 14, y0: 22, vx: -0.65, vy: -0.90, tMin: 1, tMax: 28 },
          { label: 'T4', kind: 'linear', x0: 22, y0: -14, vx: -0.95, vy: 0.45, tMin: 1, tMax: 28 },
          { label: 'T5', kind: 'linear', x0: -22, y0: -2, vx: 1.05, vy: -0.35, tMin: 1, tMax: 28 },
        ],
      },
      orbiting: {
        name: 'Orbiting targets',
        rMin: 3.5,
        speedRatio: 0.28,
        speedMode: 'fixed',
        depot: { x: 0, y: -23, th: Math.PI / 2 },
        targets: [
          { label: 'T1', kind: 'orbit', cx: -14, cy: -8, R: 5.5, a0: 0.2, omega: 0.22, tMin: 1, tMax: 34 },
          { label: 'T2', kind: 'orbit', cx: -13, cy: 12, R: 5.2, a0: -1.1, omega: -0.23, tMin: 1, tMax: 34 },
          { label: 'T3', kind: 'orbit', cx: 13, cy: 12, R: 5.6, a0: 2.2, omega: 0.21, tMin: 1, tMax: 34 },
          { label: 'T4', kind: 'orbit', cx: 14, cy: -9, R: 5.2, a0: 0.9, omega: -0.24, tMin: 1, tMax: 34 },
          { label: 'T5', kind: 'orbit', cx: 0, cy: 2, R: 4.6, a0: -0.5, omega: 0.25, tMin: 1, tMax: 34 },
        ],
      },
      windows: {
        name: 'Staggered time windows',
        rMin: 4.0,
        speedRatio: 0.30,
        speedMode: 'variable',
        depot: { x: -22, y: 0, th: 0.0 },
        targets: [
          { label: 'T1', kind: 'linear', x0: -12, y0: -16, vx: 0.80, vy: 1.05, tMin: 2, tMax: 8 },
          { label: 'T2', kind: 'linear', x0: -6, y0: 18, vx: 1.00, vy: -0.75, tMin: 6, tMax: 13 },
          { label: 'T3', kind: 'linear', x0: 16, y0: 16, vx: -0.75, vy: -0.95, tMin: 10, tMax: 18 },
          { label: 'T4', kind: 'linear', x0: 18, y0: -16, vx: -0.90, vy: 0.75, tMin: 14, tMax: 22 },
          { label: 'T5', kind: 'linear', x0: -14, y0: 10, vx: 0.95, vy: -0.40, tMin: 18, tMax: 26 },
        ],
      },
    };
    const p = presets[key] || presets.crossing;
    return JSON.parse(JSON.stringify(p));
  }

  return {
    WORLD_HALF,
    V_MAX,
    targetState,
    speedSet,
    advanceSeg,
    endPoseExact,
    segsLength,
    poseAtDistance,
    solve,
    search,
    RESTARTS,
    agentPoseAtTime,
    sampleSolutionPolyline,
    getPreset,
  };
})();

if (typeof module !== 'undefined') module.exports = MovingTargetTSP;
