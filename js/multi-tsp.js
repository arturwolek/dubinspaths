// Solver for the multi-vehicle Dubins traveling salesman problem (no DOM code).
// Requires DubinsCore (js/dubins-core.js) and DubinsTSP (js/dubins-tsp.js).
// Implements:
//  - Default mode: Nayak and Rathinam (Sensors, 2023, doi:10.3390/s23146432)
//    Cheapest/Greedy insertion + General Variable Neighborhood Search (GVNS,
//    Algs. 8-9: Shake/Shake_mod + VNDseq with 1-point, 2-point, or-opt2,
//    3-point, and 2-opt moves) with exact per-route heading DP.
//  - Neighborhood mode: Macharet et al. (IROS 2013, doi:10.1109/iros.2013.6696904)
//    overlapping-region clique grouping, k-SPLITOUR, Alternating Algorithm /
//    Mean Angle, cyclic disk-pose DP, and continuous coordinate refinement.
//  - Refueling mode: Sundar and Rathinam (IEEE T-ASE, 2014,
//    doi:10.1109/tase.2013.2279544) Eq. (1) l_xy metric, exact per-route
//    refueling-depot and heading DP, and 2-opt / 3-opt / cross-vehicle search.

const MultiTSP = (() => {
  const K = 8; // legacy constant for neighborhood centerSets
  const K_SEARCH = 16; // discrete heading grid for point-target routing search
  const K_RF = 12; // discrete heading grid for refueling DP
  const TAU = 2 * Math.PI;
  const wrapAngle = (a) => ((a % TAU) + TAU) % TAU;
  const mod2pi = (a) => { const v = ((a % TAU) + TAU) % TAU; return TAU - v < 1e-12 ? 0 : v; };
  const dist2 = (a, b) => Math.hypot(a.x - b.x, a.y - b.y);

  // Zero-allocation exact shortest Dubins path length matching DubinsCore.shortestPath (1e-12 snap).
  function dubinsLen(a, b, r) {
    const dx = b.x - a.x, dy = b.y - a.y;
    const D = Math.hypot(dx, dy) / r;
    if (D < 1e-12 && Math.min(mod2pi(b.th - a.th), mod2pi(a.th - b.th)) < 1e-12) return 0;
    const theta = Math.atan2(dy, dx);
    const alpha = mod2pi(a.th - theta);
    const beta = mod2pi(b.th - theta);
    const sa = Math.sin(alpha), ca = Math.cos(alpha);
    const sb = Math.sin(beta), cb = Math.cos(beta);
    const cab = Math.cos(alpha - beta);
    let best = Infinity;

    // LSL (using cancellation-free hypot for straight length p)
    {
      const tmp0 = D + sa - sb;
      const p = Math.hypot(cb - ca, tmp0);
      const tmp1 = p < 1e-12 ? alpha : Math.atan2(cb - ca, tmp0);
      const L = mod2pi(-alpha + tmp1) + p + mod2pi(beta - tmp1);
      if (L < best) best = L;
    }
    // RSR
    {
      const tmp0 = D - sa + sb;
      const p = Math.hypot(ca - cb, tmp0);
      const tmp1 = p < 1e-12 ? alpha : Math.atan2(ca - cb, tmp0);
      const L = mod2pi(alpha - tmp1) + p + mod2pi(-beta + tmp1);
      if (L < best) best = L;
    }
    // LSR
    {
      const pSq = -2 + D * D + 2 * cab + 2 * D * (sa + sb);
      if (pSq >= 0) {
        const p = Math.sqrt(pSq);
        const tmp2 = Math.atan2(-ca - cb, D + sa + sb) - Math.atan2(-2, p);
        const L = mod2pi(-alpha + tmp2) + p + mod2pi(-mod2pi(beta) + tmp2);
        if (L < best) best = L;
      }
    }
    // RSL
    {
      const pSq = D * D - 2 + 2 * cab - 2 * D * (sa + sb);
      if (pSq >= 0) {
        const p = Math.sqrt(pSq);
        const tmp2 = Math.atan2(ca + cb, D - sa - sb) - Math.atan2(2, p);
        const L = mod2pi(alpha - tmp2) + p + mod2pi(beta - tmp2);
        if (L < best) best = L;
      }
    }
    // RLR
    {
      const tmp = (6 - D * D + 2 * cab + 2 * D * (sa - sb)) / 8;
      if (Math.abs(tmp) <= 1) {
        const p = mod2pi(TAU - Math.acos(tmp));
        const tmp0 = D - sa + sb;
        const tmp1 = Math.hypot(ca - cb, tmp0) < 1e-12 ? alpha : Math.atan2(ca - cb, tmp0);
        const t = mod2pi(alpha - tmp1 + p / 2);
        const q = mod2pi(alpha - beta - t + p);
        const L = t + p + q;
        if (L < best) best = L;
      }
    }
    // LRL
    {
      const tmp = (6 - D * D + 2 * cab + 2 * D * (sb - sa)) / 8;
      if (Math.abs(tmp) <= 1) {
        const p = mod2pi(TAU - Math.acos(tmp));
        const tmp0 = D + sa - sb;
        const tmp1 = Math.hypot(ca - cb, tmp0) < 1e-12 ? -alpha : Math.atan2(ca - cb, tmp0);
        const t = mod2pi(-alpha - tmp1 + p / 2);
        const q = mod2pi(mod2pi(beta) - alpha - t + p);
        const L = t + p + q;
        if (L < best) best = L;
      }
    }
    return best * r;
  }

  // Exact geometric-angle-enriched K-heading cyclic DP + continuous golden-section
  // coordinate descent for a fixed closed route.
  function optimizeRouteHeadings(allPts, route, r, Kinit = 32) {
    const L = route.length;
    if (L < 2) return { configs: [], length: 0 };
    const stateSets = new Array(L);
    for (let i = 0; i < L; i++) {
      const p = allPts[route[i]];
      const prev = allPts[route[(i + L - 1) % L]];
      const next = allPts[route[(i + 1) % L]];
      const angs = [];
      for (let h = 0; h < Kinit; h++) angs.push((TAU * h) / Kinit);
      const addA = (a) => {
        const w = wrapAngle(a);
        for (let k = 0; k < angs.length; k++) {
          const d = Math.abs(angs[k] - w);
          if (Math.min(d, TAU - d) < 1e-3) return;
        }
        angs.push(w);
      };
      if (dist2(prev, p) > 1e-9) {
        const aIn = Math.atan2(p.y - prev.y, p.x - prev.x);
        addA(aIn); addA(aIn + Math.PI / 2); addA(aIn - Math.PI / 2);
      }
      if (dist2(p, next) > 1e-9) {
        const aOut = Math.atan2(next.y - p.y, next.x - p.x);
        addA(aOut); addA(aOut + Math.PI / 2); addA(aOut - Math.PI / 2);
      }
      addA(meanAngleAt(prev, p, next));
      stateSets[i] = angs.map((th) => ({ x: p.x, y: p.y, th }));
    }
    const dpRes = cyclicDP(stateSets, r);
    const configs = dpRes.configs;
    for (let sw = 0; sw < 5; sw++) {
      let imp = false;
      const halfSpan = (Math.PI / 16) * Math.pow(0.45, sw);
      for (let i = 0; i < L; i++) {
        const prev = configs[(i + L - 1) % L], next = configs[(i + 1) % L];
        const cx = configs[i].x, cy = configs[i].y;
        const ev = (t) => dubinsLen(prev, { x: cx, y: cy, th: t }, r) + dubinsLen({ x: cx, y: cy, th: t }, next, r);
        let lo = configs[i].th - halfSpan, hi = configs[i].th + halfSpan;
        let bt = configs[i].th, bc = ev(bt);
        for (let it = 0; it < 12; it++) {
          const m1 = lo + 0.381966 * (hi - lo), m2 = hi - 0.381966 * (hi - lo);
          const f1 = ev(m1), f2 = ev(m2);
          if (f1 < bc) { bc = f1; bt = m1; imp = true; }
          if (f2 < bc) { bc = f2; bt = m2; imp = true; }
          if (f1 < f2) hi = m2; else lo = m1;
        }
        configs[i].th = wrapAngle(bt);
      }
      if (!imp) break;
    }
    return { configs, length: exactTourLength(configs, r) };
  }

  function problem(depots, targets, vehicles, r, objective) {
    const allPts = depots.concat(targets);
    const N = allPts.length;
    const K16 = K_SEARCH;
    const K2 = K16 * K16;
    const flatTab = new Float64Array(N * N * K2);
    const minEdge = new Float64Array(N * N);
    const minOut = new Float64Array(N * N * K16);
    const minIn = new Float64Array(N * N * K16);
    const ths = new Float64Array(K16);
    const saArr = new Float64Array(K16), caArr = new Float64Array(K16);
    const alArr = new Float64Array(K16);
    for (let h = 0; h < K16; h++) ths[h] = (TAU * h) / K16;
    for (let i = 0; i < N; i++) {
      const xi = allPts[i].x, yi = allPts[i].y;
      for (let j = 0; j < N; j++) {
        if (i === j) continue;
        const dx = allPts[j].x - xi, dy = allPts[j].y - yi;
        const D = Math.hypot(dx, dy) / r;
        const theta = Math.atan2(dy, dx);
        for (let h = 0; h < K16; h++) {
          const al = mod2pi(ths[h] - theta);
          alArr[h] = al;
          saArr[h] = Math.sin(al);
          caArr[h] = Math.cos(al);
        }
        const base = (i * N + j) * K2;
        const moBase = (i * N + j) * K16;
        let eMin = Infinity;
        for (let h2 = 0; h2 < K16; h2++) minIn[moBase + h2] = Infinity;
        for (let h1 = 0; h1 < K16; h1++) {
          const alpha = alArr[h1], sa = saArr[h1], ca = caArr[h1];
          const off = base + h1 * K16;
          let rowMin = Infinity;
          for (let h2 = 0; h2 < K16; h2++) {
            const beta = alArr[h2], sb = saArr[h2], cb = caArr[h2];
            let best;
            if (D < 1e-12 && Math.min(mod2pi(beta - alpha), mod2pi(alpha - beta)) < 1e-12) {
              best = 0;
            } else {
              const cab = ca * cb + sa * sb;
              best = Infinity;
              // LSL
              {
                const tmp0 = D + sa - sb;
                const p = Math.hypot(cb - ca, tmp0);
                const tmp1 = p < 1e-12 ? alpha : Math.atan2(cb - ca, tmp0);
                const L = mod2pi(-alpha + tmp1) + p + mod2pi(beta - tmp1);
                if (L < best) best = L;
              }
              // RSR
              {
                const tmp0 = D - sa + sb;
                const p = Math.hypot(ca - cb, tmp0);
                const tmp1 = p < 1e-12 ? alpha : Math.atan2(ca - cb, tmp0);
                const L = mod2pi(alpha - tmp1) + p + mod2pi(-beta + tmp1);
                if (L < best) best = L;
              }
              // LSR
              {
                const pSq = -2 + D * D + 2 * cab + 2 * D * (sa + sb);
                if (pSq >= 0) {
                  const p = Math.sqrt(pSq);
                  const tmp2 = Math.atan2(-ca - cb, D + sa + sb) - Math.atan2(-2, p);
                  const L = mod2pi(-alpha + tmp2) + p + mod2pi(-beta + tmp2);
                  if (L < best) best = L;
                }
              }
              // RSL
              {
                const pSq = D * D - 2 + 2 * cab - 2 * D * (sa + sb);
                if (pSq >= 0) {
                  const p = Math.sqrt(pSq);
                  const tmp2 = Math.atan2(ca + cb, D - sa - sb) - Math.atan2(2, p);
                  const L = mod2pi(alpha - tmp2) + p + mod2pi(beta - tmp2);
                  if (L < best) best = L;
                }
              }
              // RLR
              {
                const tmp = (6 - D * D + 2 * cab + 2 * D * (sa - sb)) / 8;
                if (Math.abs(tmp) <= 1) {
                  const p = mod2pi(TAU - Math.acos(tmp));
                  const tmp0 = D - sa + sb;
                  const tmp1 = Math.hypot(ca - cb, tmp0) < 1e-12 ? alpha : Math.atan2(ca - cb, tmp0);
                  const t = mod2pi(alpha - tmp1 + p / 2);
                  const q = mod2pi(alpha - beta - t + p);
                  const L = t + p + q;
                  if (L < best) best = L;
                }
              }
              // LRL
              {
                const tmp = (6 - D * D + 2 * cab + 2 * D * (sb - sa)) / 8;
                if (Math.abs(tmp) <= 1) {
                  const p = mod2pi(TAU - Math.acos(tmp));
                  const tmp0 = D + sa - sb;
                  const tmp1 = Math.hypot(ca - cb, tmp0) < 1e-12 ? -alpha : Math.atan2(ca - cb, tmp0);
                  const t = mod2pi(-alpha - tmp1 + p / 2);
                  const q = mod2pi(beta - alpha - t + p);
                  const L = t + p + q;
                  if (L < best) best = L;
                }
              }
              best *= r;
            }
            flatTab[off + h2] = best;
            if (best < rowMin) rowMin = best;
            if (best < minIn[moBase + h2]) minIn[moBase + h2] = best;
          }
          minOut[moBase + h1] = rowMin;
          if (rowMin < eMin) eMin = rowMin;
        }
        minEdge[i * N + j] = eMin;
      }
    }
    const cache = new Map();
    const dpCur = new Float64Array(K16);
    const dpNxt = new Float64Array(K16);
    const remLB = new Float64Array(Math.max(32, N + 4));
    const h0LB = new Float64Array(K16);
    const h0Ord = new Int32Array(K16);

    const routeLB = (route) => {
      const L = route.length;
      if (L < 2) return 0;
      let s = 0;
      for (let i = 0; i < L - 1; i++) s += minEdge[route[i] * N + route[i + 1]];
      s += minEdge[route[L - 1] * N + route[0]];
      return s;
    };

    const lengthBound = (route, cutoff) => {
      const L = route.length;
      if (L < 2) return 0;
      const r0 = route[0], rLast = route[L - 1];
      const closeMin = minEdge[rLast * N + r0];
      remLB[L] = 0;
      remLB[L - 1] = closeMin;
      for (let i = L - 2; i >= 0; i--) {
        remLB[i] = remLB[i + 1] + minEdge[route[i] * N + route[i + 1]];
      }
      if (remLB[0] >= cutoff) return Infinity;
      const key = route.join();
      const cached = cache.get(key);
      if (cached !== undefined) return cached < cutoff ? cached : Infinity;

      const r1 = route[1];
      const midLB = remLB[1] - closeMin;
      const firstMo = (r0 * N + r1) * K16;
      const closeMi = (rLast * N + r0) * K16;
      for (let h = 0; h < K16; h++) {
        h0LB[h] = minOut[firstMo + h] + minIn[closeMi + h] + midLB;
        h0Ord[h] = h;
      }
      // Insertion sort 16 entries by lower bound
      for (let i = 1; i < K16; i++) {
        const idx = h0Ord[i], val = h0LB[idx];
        let j = i - 1;
        while (j >= 0 && h0LB[h0Ord[j]] > val) { h0Ord[j + 1] = h0Ord[j]; j--; }
        h0Ord[j + 1] = idx;
      }

      let best = cutoff;
      const firstBase = (r0 * N + r1) * K2;
      const closeBase = (rLast * N + r0) * K2;
      for (let oi = 0; oi < K16; oi++) {
        const h0 = h0Ord[oi];
        if (h0LB[h0] >= best) break;
        const h0Extra = minIn[closeMi + h0] - closeMin;
        let cur = dpCur, nxt = dpNxt;
        const fOff = firstBase + h0 * K16;
        for (let b = 0; b < K16; b++) cur[b] = flatTab[fOff + b];
        let alive = true;
        for (let i = 2; i < L - 1; i++) {
          const u = route[i - 1], w = route[i];
          const base = (u * N + w) * K2;
          const mo = (u * N + w) * K16;
          const rem = remLB[i] + h0Extra;
          nxt.fill(Infinity);
          let any = false;
          for (let a = 0; a < K16; a++) {
            const ca = cur[a];
            if (ca + minOut[mo + a] + rem >= best) continue;
            const off = base + a * K16;
            for (let b = 0; b < K16; b++) {
              const x = ca + flatTab[off + b];
              if (x < nxt[b]) { nxt[b] = x; any = true; }
            }
          }
          if (!any) { alive = false; break; }
          const tmp = cur; cur = nxt; nxt = tmp;
        }
        if (!alive) continue;
        if (L === 2) {
          for (let a = 0; a < K16; a++) {
            const x = cur[a] + flatTab[closeBase + a * K16 + h0];
            if (x < best) best = x;
          }
        } else {
          const u = route[L - 2], w = rLast;
          const base = (u * N + w) * K2;
          const mo = (u * N + w) * K16;
          const remLast = minIn[closeMi + h0];
          for (let a = 0; a < K16; a++) {
            const ca = cur[a];
            if (ca + minOut[mo + a] + remLast >= best) continue;
            const off = base + a * K16;
            for (let b = 0; b < K16; b++) {
              const x = ca + flatTab[off + b] + flatTab[closeBase + b * K16 + h0];
              if (x < best) best = x;
            }
          }
        }
      }
      if (best < cutoff) {
        cache.set(key, best);
        return best;
      }
      return Infinity;
    };

    const length = (route) => lengthBound(route, Infinity);

    const contCache = new Map();
    const contTour = (route) => {
      if (route.length < 2) return { configs: [], length: 0 };
      const key = route.join();
      let res = contCache.get(key);
      if (!res) {
        res = optimizeRouteHeadings(allPts, route, r, 32);
        contCache.set(key, res);
      }
      return res;
    };
    // For the longest-tour objective, a small multiple of the total length
    // breaks ties between solutions with the same longest tour.
    const score = (lengths) => {
      let total = 0, mx = 0;
      for (let i = 0; i < lengths.length; i++) {
        total += lengths[i];
        if (lengths[i] > mx) mx = lengths[i];
      }
      return objective === 'max' ? mx + 1e-4 * total : total;
    };
    const home = Array.from({ length: vehicles }, (_, k) => k % depots.length);
    return { allPts, N, minEdge, routeLB, length, lengthBound, contTour, score, home, nd: depots.length, nt: targets.length, r, objective };
  }

  const insert = (route, k, t) => route.slice(0, k).concat(t, route.slice(k));
  const insertPair = (route, k, t1, t2) => route.slice(0, k).concat(t1, t2, route.slice(k));

  // Exact upper bound on new length of route a so score(lengths) < cur - 1e-9.
  function maxSingleCap(isMax, cur, otherMax, otherSum) {
    if (!isMax) return cur - 1e-9 - otherSum;
    const c1 = (cur - 1e-9 - 1e-4 * otherSum) / 1.0001;
    const c2 = (cur - 1e-9 - otherMax) * 1e4 - otherSum;
    return c1 < c2 ? c1 : c2;
  }

  // Nayak and Rathinam (2023) Algorithm 1 (Greedy insertion) / general sequential insertion.
  function construct(P, order) {
    const routes = P.home.map((d) => [d]), lengths = routes.map(() => 0), lbs = routes.map(() => 0);
    const minEdge = P.minEdge, N = P.N, isMax = P.objective === 'max';
    for (const t of order) {
      let best = Infinity, pick = null;
      let totalAll = 0;
      for (let v = 0; v < routes.length; v++) totalAll += lengths[v];
      for (let v = 0; v < routes.length; v++) {
        const rt = routes[v], L = rt.length;
        const old = lengths[v], lbV = lbs[v];
        const otherSum = totalAll - old;
        let otherMax = 0;
        if (isMax) {
          for (let u = 0; u < routes.length; u++) if (u !== v && lengths[u] > otherMax) otherMax = lengths[u];
        }
        for (let k = 1; k <= L; k++) {
          const prev = rt[k - 1], next = rt[k === L ? 0 : k];
          const newLB = L < 2
            ? minEdge[prev * N + t] + minEdge[t * N + prev]
            : lbV - minEdge[prev * N + next] + minEdge[prev * N + t] + minEdge[t * N + next];
          let cutoff = Infinity;
          if (best < Infinity) {
            cutoff = maxSingleCap(isMax, best, otherMax, otherSum);
            if (newLB >= cutoff) continue;
          }
          const cand = insert(rt, k, t);
          const len = P.lengthBound(cand, cutoff);
          if (len >= Infinity) continue;
          const s = isMax
            ? (len > otherMax ? len : otherMax) + 1e-4 * (otherSum + len)
            : otherSum + len;
          if (s < best) { best = s; pick = { v, cand, len, lb: newLB }; }
        }
      }
      routes[pick.v] = pick.cand;
      lengths[pick.v] = pick.len;
      lbs[pick.v] = pick.lb;
    }
    return { routes, lengths };
  }

  // Nayak and Rathinam (2023) Algorithm 2 (Cheapest insertion into the shortest tour).
  function constructCheapest(P, ids) {
    const routes = P.home.map((d) => [d]), lengths = routes.map(() => 0), lbs = routes.map(() => 0);
    const minEdge = P.minEdge, N = P.N;
    const rem = ids.slice();
    while (rem.length) {
      let vMin = 0;
      for (let v = 1; v < routes.length; v++) {
        if (lengths[v] < lengths[vMin]) vMin = v;
      }
      const rt = routes[vMin], L = rt.length, lbV = lbs[vMin], oldLen = lengths[vMin];
      let bestLen = Infinity, pickIdx = 0, pickCand = null, pickLB = 0;
      for (let rIdx = 0; rIdx < rem.length; rIdx++) {
        const t = rem[rIdx];
        for (let k = 1; k <= L; k++) {
          const prev = rt[k - 1], next = rt[k === L ? 0 : k];
          const newLB = L < 2
            ? minEdge[prev * N + t] + minEdge[t * N + prev]
            : lbV - minEdge[prev * N + next] + minEdge[prev * N + t] + minEdge[t * N + next];
          if (newLB >= bestLen) continue;
          const cand = insert(rt, k, t);
          const len = P.lengthBound(cand, bestLen);
          if (len < bestLen) { bestLen = len; pickIdx = rIdx; pickCand = cand; pickLB = newLB; }
        }
      }
      routes[vMin] = pickCand;
      lengths[vMin] = bestLen;
      lbs[vMin] = pickLB;
      rem.splice(pickIdx, 1);
    }
    return { routes, lengths };
  }

  // Intra-tour 2-opt (+ 3-opt for routes up to length 15) descent (Nayak & Rathinam Alg. 9 line 13).
  function applyTwoOptRoutes(P, sol, dirty) {
    const routes = sol.routes.map((rt) => rt.slice());
    const lengths = sol.lengths.slice();
    const minEdge = P.minEdge, N = P.N;
    const fwdPref = new Float64Array(Math.max(32, P.N + 4));
    const revPref = new Float64Array(Math.max(32, P.N + 4));
    for (let a = 0; a < routes.length; a++) {
      if (dirty && !dirty[a]) continue;
      let improved = true;
      while (improved) {
        improved = false;
        const rt = routes[a];
        const L = rt.length;
        if (L < 3) break;
        const curL = lengths[a];
        const cutoff = curL - 1e-9;
        fwdPref[0] = 0;
        for (let t = 0; t < L - 1; t++) fwdPref[t + 1] = fwdPref[t] + minEdge[rt[t] * N + rt[t + 1]];
        fwdPref[L] = fwdPref[L - 1] + minEdge[rt[L - 1] * N + rt[0]];
        revPref[0] = 0;
        for (let t = 0; t < L - 1; t++) revPref[t + 1] = revPref[t] + minEdge[rt[t + 1] * N + rt[t]];

        for (let i = 1; i < L - 1 && !improved; i++) {
          const prevI = rt[i - 1], ri = rt[i], head = fwdPref[i - 1], revI = revPref[i];
          for (let j = i + 1; j < L; j++) {
            const nextJ = j + 1 < L ? rt[j + 1] : rt[0];
            const tail = j + 1 < L ? fwdPref[L] - fwdPref[j + 1] : 0;
            const lb = head + minEdge[prevI * N + rt[j]] + (revPref[j] - revI) + minEdge[ri * N + nextJ] + tail;
            if (lb >= cutoff) continue;
            const cand = rt.slice(0, i).concat(rt.slice(i, j + 1).reverse(), rt.slice(j + 1));
            const nl = P.lengthBound(cand, cutoff);
            if (nl < cutoff) {
              routes[a] = cand;
              lengths[a] = nl;
              improved = true;
              break;
            }
          }
        }
        if (!improved && L >= 5 && L <= 15) {
          outer3:
          for (let i = 1; i < L - 2; i++) {
            const a1 = rt[i - 1], b0 = rt[i], head = fwdPref[i - 1];
            for (let j = i + 1; j < L - 1; j++) {
              const b1 = rt[j - 1], c0 = rt[j];
              const f2 = fwdPref[j - 1] - fwdPref[i];
              const r2 = revPref[j - 1] - revPref[i];
              const a1c0 = minEdge[a1 * N + c0];
              const a1b1 = minEdge[a1 * N + b1];
              for (let k = j + 1; k < L; k++) {
                const c1 = rt[k];
                const d0 = k + 1 < L ? rt[k + 1] : rt[0];
                const base = head + (k + 1 < L ? fwdPref[L] - fwdPref[k + 1] : 0);
                const f3 = fwdPref[k] - fwdPref[j];
                const r3 = revPref[k] - revPref[j];
                const lb0 = base + a1c0 + f3 + minEdge[c1 * N + b0] + f2 + minEdge[b1 * N + d0];
                const lb1 = base + minEdge[a1 * N + c1] + r3 + minEdge[c0 * N + b0] + f2 + minEdge[b1 * N + d0];
                const lb2 = base + a1c0 + f3 + minEdge[c1 * N + b1] + r2 + minEdge[b0 * N + d0];
                const lb3 = base + a1b1 + r2 + minEdge[b0 * N + c1] + r3 + minEdge[c0 * N + d0];
                if (lb0 >= cutoff && lb1 >= cutoff && lb2 >= cutoff && lb3 >= cutoff) continue;
                const s1 = rt.slice(0, i), s2 = rt.slice(i, j), s3 = rt.slice(j, k + 1), s4 = rt.slice(k + 1);
                if (lb0 < cutoff) {
                  const cand = s1.concat(s3, s2, s4);
                  const nl = P.lengthBound(cand, cutoff);
                  if (nl < cutoff) { routes[a] = cand; lengths[a] = nl; improved = true; break outer3; }
                }
                if (lb1 < cutoff) {
                  const cand = s1.concat(s3.slice().reverse(), s2, s4);
                  const nl = P.lengthBound(cand, cutoff);
                  if (nl < cutoff) { routes[a] = cand; lengths[a] = nl; improved = true; break outer3; }
                }
                if (lb2 < cutoff) {
                  const cand = s1.concat(s3, s2.slice().reverse(), s4);
                  const nl = P.lengthBound(cand, cutoff);
                  if (nl < cutoff) { routes[a] = cand; lengths[a] = nl; improved = true; break outer3; }
                }
                if (lb3 < cutoff) {
                  const cand = s1.concat(s2.slice().reverse(), s3.slice().reverse(), s4);
                  const nl = P.lengthBound(cand, cutoff);
                  if (nl < cutoff) { routes[a] = cand; lengths[a] = nl; improved = true; break outer3; }
                }
              }
            }
          }
        }
      }
    }
    return { routes, lengths, score: P.score(lengths) };
  }

  function applyTwoOptAll(P, sol) {
    return applyTwoOptRoutes(P, sol, null);
  }

  // Candidate changes used by neighborhood-mode fast search:
  // move one target, exchange two targets, or reverse part of a route.
  function* moves(routes) {
    const m = routes.length;
    for (let a = 0; a < m; a++) {
      for (let i = 1; i < routes[a].length; i++) {
        const t = routes[a][i], rest = routes[a].filter((_, j) => j !== i);
        for (let b = 0; b < m; b++) {
          const into = a === b ? rest : routes[b];
          for (let k = 1; k <= into.length; k++) {
            if (a === b) { if (k !== i) yield [[a, insert(rest, k, t)]]; }
            else yield [[a, rest], [b, insert(into, k, t)]];
          }
        }
        for (let b = a + 1; b < m; b++) {
          for (let j = 1; j < routes[b].length; j++) {
            const x = routes[a].slice(), y = routes[b].slice();
            x[i] = routes[b][j];
            y[j] = t;
            yield [[a, x], [b, y]];
          }
        }
        for (let j = i + 1; j < routes[a].length; j++) {
          const x = routes[a].slice(0, i).concat(routes[a].slice(i, j + 1).reverse(), routes[a].slice(j + 1));
          yield [[a, x]];
        }
      }
    }
  }

  // Nayak and Rathinam (2023) Algorithm 9 (VNDseq):
  // l = 1: one-point move (intra/inter-tour single-target relocation)
  // l = 2: two-point move (inter-tour 1-for-1 swap)
  // l = 3: or-opt2 move (transfer a pair of adjacent targets to another tour/position)
  // l = 4: three-point move (exchange 2 adjacent targets from one tour with 1 target from another)
  // After any improving move, apply intra-tour 2-opt on modified routes and restart from l = 1.
  function vndSeq(P, startSol) {
    let sol = applyTwoOptAll(P, startSol);
    const m = sol.routes.length;
    const isMax = P.objective === 'max';
    const minEdge = P.minEdge, N = P.N;

    function orderedSources(lengths) {
      const idx = Array.from({ length: m }, (_, i) => i);
      if (isMax) idx.sort((a, b) => lengths[b] - lengths[a]);
      return idx;
    }

    function otherStats1(lengths, a) {
      let oSum = 0, oMax = 0;
      for (let v = 0; v < m; v++) {
        if (v === a) continue;
        oSum += lengths[v];
        if (lengths[v] > oMax) oMax = lengths[v];
      }
      return [oMax, oSum];
    }

    function otherStats2(lengths, a, b) {
      let oSum = 0, oMax = 0;
      for (let v = 0; v < m; v++) {
        if (v === a || v === b) continue;
        oSum += lengths[v];
        if (lengths[v] > oMax) oMax = lengths[v];
      }
      return [oMax, oSum];
    }

    function tryNeighborhood(l) {
      const routes = sol.routes, lengths = sol.lengths, cur = sol.score;
      const lbs = routes.map(P.routeLB);
      const srcs = orderedSources(lengths);

      if (l === 1) {
        // One-point move (relocate single target within or across tours)
        for (const a of srcs) {
          const rtA = routes[a], LA = rtA.length, lbA0 = lbs[a];
          if (LA < 2) continue;
          const [oMax1, oSum1] = otherStats1(lengths, a);
          const capIntra = maxSingleCap(isMax, cur, oMax1, oSum1);
          for (let i = 1; i < LA; i++) {
            const t = rtA[i];
            const prevA = rtA[i - 1], nextA = rtA[i + 1 === LA ? 0 : i + 1];
            const lbRest = LA === 2 ? 0 : lbA0 - minEdge[prevA * N + t] - minEdge[t * N + nextA] + minEdge[prevA * N + nextA];
            let rest = null, lenRest = -1;
            for (let b = 0; b < m; b++) {
              if (a === b) {
                if (LA < 3) continue;
                const LR = LA - 1;
                for (let k = 1; k <= LR; k++) {
                  if (k === i) continue;
                  // Map position k in rest back to rtA without allocating rest yet
                  const uIdx = k - 1 < i ? k - 1 : k;
                  const wIdx = k === LR ? 0 : (k < i ? k : k + 1);
                  const u = rtA[uIdx], w = rtA[wIdx];
                  const lbCand = lbRest - minEdge[u * N + w] + minEdge[u * N + t] + minEdge[t * N + w];
                  if (lbCand >= capIntra) continue;
                  if (!rest) rest = rtA.slice(0, i).concat(rtA.slice(i + 1));
                  const candB = insert(rest, k, t);
                  const lenB = P.lengthBound(candB, capIntra);
                  if (lenB >= capIntra) continue;
                  const L = lengths.slice();
                  L[a] = lenB;
                  const s = P.score(L);
                  if (s < cur - 1e-9) {
                    const nr = routes.slice();
                    nr[a] = candB;
                    const dirty = new Uint8Array(m); dirty[a] = 1;
                    return { routes: nr, lengths: L, score: s, dirty };
                  }
                }
              } else {
                const rtB = routes[b], LB = rtB.length, lbB0 = lbs[b];
                const [oMax2, oSum2] = otherStats2(lengths, a, b);
                // Quick check if rest alone already makes improving impossible
                if (isMax && oMax2 + 1e-4 * (oSum2 + lbRest) >= cur - 1e-9) continue;
                for (let k = 1; k <= LB; k++) {
                  const u = rtB[k - 1], w = rtB[k === LB ? 0 : k];
                  const lbCandB = LB < 2
                    ? minEdge[u * N + t] + minEdge[t * N + u]
                    : lbB0 - minEdge[u * N + w] + minEdge[u * N + t] + minEdge[t * N + w];
                  const lbScore = isMax
                    ? Math.max(oMax2, lbRest, lbCandB) + 1e-4 * (oSum2 + lbRest + lbCandB)
                    : oSum2 + lbRest + lbCandB;
                  if (lbScore >= cur - 1e-9) continue;
                  if (lenRest < 0) {
                    if (!rest) rest = rtA.slice(0, i).concat(rtA.slice(i + 1));
                    lenRest = P.length(rest);
                  }
                  const capB = maxSingleCap(isMax, cur, Math.max(oMax2, lenRest), oSum2 + lenRest);
                  if (lbCandB >= capB) continue;
                  const candB = insert(rtB, k, t);
                  const lenB = P.lengthBound(candB, capB);
                  if (lenB >= capB) continue;
                  const L = lengths.slice();
                  L[a] = lenRest; L[b] = lenB;
                  const s = P.score(L);
                  if (s < cur - 1e-9) {
                    const nr = routes.slice();
                    nr[a] = rest; nr[b] = candB;
                    const dirty = new Uint8Array(m); dirty[a] = 1; dirty[b] = 1;
                    return { routes: nr, lengths: L, score: s, dirty };
                  }
                }
              }
            }
          }
        }
      } else if (l === 2 && m > 1) {
        // Two-point move (swap 1 target between two tours)
        for (const a of srcs) {
          const rtA = routes[a], LA = rtA.length, lbA0 = lbs[a];
          if (LA < 2) continue;
          for (let b = 0; b < m; b++) {
            if (b === a) continue;
            if (!isMax && b < a) continue;
            const rtB = routes[b], LB = rtB.length, lbB0 = lbs[b];
            if (LB < 2) continue;
            const [oMax2, oSum2] = otherStats2(lengths, a, b);
            for (let i = 1; i < LA; i++) {
              const tA = rtA[i], prevA = rtA[i - 1], nextA = rtA[i + 1 === LA ? 0 : i + 1];
              const baseA = lbA0 - minEdge[prevA * N + tA] - minEdge[tA * N + nextA];
              for (let j = 1; j < LB; j++) {
                const tB = rtB[j], prevB = rtB[j - 1], nextB = rtB[j + 1 === LB ? 0 : j + 1];
                const lbCandA = baseA + minEdge[prevA * N + tB] + minEdge[tB * N + nextA];
                const lbCandB = lbB0 - minEdge[prevB * N + tB] - minEdge[tB * N + nextB] + minEdge[prevB * N + tA] + minEdge[tA * N + nextB];
                const lbScore = isMax
                  ? Math.max(oMax2, lbCandA, lbCandB) + 1e-4 * (oSum2 + lbCandA + lbCandB)
                  : oSum2 + lbCandA + lbCandB;
                if (lbScore >= cur - 1e-9) continue;
                const capA = maxSingleCap(isMax, cur, Math.max(oMax2, lbCandB), oSum2 + lbCandB);
                if (lbCandA >= capA) continue;
                const candA = rtA.slice(); candA[i] = tB;
                const lenA = P.lengthBound(candA, capA);
                if (lenA >= capA) continue;
                const capB = maxSingleCap(isMax, cur, Math.max(oMax2, lenA), oSum2 + lenA);
                if (lbCandB >= capB) continue;
                const candB = rtB.slice(); candB[j] = tA;
                const lenB = P.lengthBound(candB, capB);
                if (lenB >= capB) continue;
                const L = lengths.slice();
                L[a] = lenA; L[b] = lenB;
                const s = P.score(L);
                if (s < cur - 1e-9) {
                  const nr = routes.slice();
                  nr[a] = candA; nr[b] = candB;
                  const dirty = new Uint8Array(m); dirty[a] = 1; dirty[b] = 1;
                  return { routes: nr, lengths: L, score: s, dirty };
                }
              }
            }
          }
        }
      } else if (l === 3) {
        // Or-opt2 move (transfer a pair of 2 adjacent targets)
        for (const a of srcs) {
          const rtA = routes[a], LA = rtA.length, lbA0 = lbs[a];
          if (LA < 3) continue;
          const [oMax1, oSum1] = otherStats1(lengths, a);
          const capIntra = maxSingleCap(isMax, cur, oMax1, oSum1);
          for (let i = 1; i < LA - 1; i++) {
            const t1 = rtA[i], t2 = rtA[i + 1];
            const prevA = rtA[i - 1], nextA = rtA[i + 2 === LA ? 0 : i + 2];
            const pairEdge = minEdge[t1 * N + t2];
            const lbRest = LA === 3 ? 0 : lbA0 - minEdge[prevA * N + t1] - pairEdge - minEdge[t2 * N + nextA] + minEdge[prevA * N + nextA];
            let rest = null, lenRest = -1;
            for (let b = 0; b < m; b++) {
              if (a === b) {
                if (LA < 4) continue;
                const LR = LA - 2;
                for (let k = 1; k <= LR; k++) {
                  if (k === i) continue;
                  const uIdx = k - 1 < i ? k - 1 : k + 1;
                  const wIdx = k === LR ? 0 : (k < i ? k : k + 2);
                  const u = rtA[uIdx], w = rtA[wIdx];
                  const lbCand = lbRest - minEdge[u * N + w] + minEdge[u * N + t1] + pairEdge + minEdge[t2 * N + w];
                  if (lbCand >= capIntra) continue;
                  if (!rest) rest = rtA.slice(0, i).concat(rtA.slice(i + 2));
                  const candB = insertPair(rest, k, t1, t2);
                  const lenB = P.lengthBound(candB, capIntra);
                  if (lenB >= capIntra) continue;
                  const L = lengths.slice();
                  L[a] = lenB;
                  const s = P.score(L);
                  if (s < cur - 1e-9) {
                    const nr = routes.slice();
                    nr[a] = candB;
                    const dirty = new Uint8Array(m); dirty[a] = 1;
                    return { routes: nr, lengths: L, score: s, dirty };
                  }
                }
              } else {
                const rtB = routes[b], LB = rtB.length, lbB0 = lbs[b];
                const [oMax2, oSum2] = otherStats2(lengths, a, b);
                if (isMax && oMax2 + 1e-4 * (oSum2 + lbRest) >= cur - 1e-9) continue;
                for (let k = 1; k <= LB; k++) {
                  const u = rtB[k - 1], w = rtB[k === LB ? 0 : k];
                  const lbCandB = LB < 2
                    ? minEdge[u * N + t1] + pairEdge + minEdge[t2 * N + u]
                    : lbB0 - minEdge[u * N + w] + minEdge[u * N + t1] + pairEdge + minEdge[t2 * N + w];
                  const lbScore = isMax
                    ? Math.max(oMax2, lbRest, lbCandB) + 1e-4 * (oSum2 + lbRest + lbCandB)
                    : oSum2 + lbRest + lbCandB;
                  if (lbScore >= cur - 1e-9) continue;
                  if (lenRest < 0) {
                    if (!rest) rest = rtA.slice(0, i).concat(rtA.slice(i + 2));
                    lenRest = P.length(rest);
                  }
                  const capB = maxSingleCap(isMax, cur, Math.max(oMax2, lenRest), oSum2 + lenRest);
                  if (lbCandB >= capB) continue;
                  const candB = insertPair(rtB, k, t1, t2);
                  const lenB = P.lengthBound(candB, capB);
                  if (lenB >= capB) continue;
                  const L = lengths.slice();
                  L[a] = lenRest; L[b] = lenB;
                  const s = P.score(L);
                  if (s < cur - 1e-9) {
                    const nr = routes.slice();
                    nr[a] = rest; nr[b] = candB;
                    const dirty = new Uint8Array(m); dirty[a] = 1; dirty[b] = 1;
                    return { routes: nr, lengths: L, score: s, dirty };
                  }
                }
              }
            }
          }
        }
      } else if (l === 4 && m > 1) {
        // Three-point move (exchange 2 adjacent targets from tour a with 1 target from tour b)
        for (const a of srcs) {
          const rtA = routes[a], LA = rtA.length, lbA0 = lbs[a];
          if (LA < 3) continue;
          for (let i = 1; i < LA - 1; i++) {
            const t1 = rtA[i], t2 = rtA[i + 1];
            const prevA = rtA[i - 1], nextA = rtA[i + 2 === LA ? 0 : i + 2];
            const pairEdge = minEdge[t1 * N + t2];
            const baseA = lbA0 - minEdge[prevA * N + t1] - pairEdge - minEdge[t2 * N + nextA];
            for (let b = 0; b < m; b++) {
              if (b === a) continue;
              const rtB = routes[b], LB = rtB.length, lbB0 = lbs[b];
              if (LB < 2) continue;
              const [oMax2, oSum2] = otherStats2(lengths, a, b);
              for (let j = 1; j < LB; j++) {
                const tB = rtB[j], prevB = rtB[j - 1], nextB = rtB[j + 1 === LB ? 0 : j + 1];
                const lbCandA = baseA + minEdge[prevA * N + tB] + minEdge[tB * N + nextA];
                const lbCandB = lbB0 - minEdge[prevB * N + tB] - minEdge[tB * N + nextB] + minEdge[prevB * N + t1] + pairEdge + minEdge[t2 * N + nextB];
                const lbScore = isMax
                  ? Math.max(oMax2, lbCandA, lbCandB) + 1e-4 * (oSum2 + lbCandA + lbCandB)
                  : oSum2 + lbCandA + lbCandB;
                if (lbScore >= cur - 1e-9) continue;
                const capA = maxSingleCap(isMax, cur, Math.max(oMax2, lbCandB), oSum2 + lbCandB);
                if (lbCandA >= capA) continue;
                const candA = rtA.slice(0, i).concat(tB, rtA.slice(i + 2));
                const lenA = P.lengthBound(candA, capA);
                if (lenA >= capA) continue;
                const capB = maxSingleCap(isMax, cur, Math.max(oMax2, lenA), oSum2 + lenA);
                if (lbCandB >= capB) continue;
                const candB = rtB.slice(0, j).concat(t1, t2, rtB.slice(j + 1));
                const lenB = P.lengthBound(candB, capB);
                if (lenB >= capB) continue;
                const L = lengths.slice();
                L[a] = lenA; L[b] = lenB;
                const s = P.score(L);
                if (s < cur - 1e-9) {
                  const nr = routes.slice();
                  nr[a] = candA; nr[b] = candB;
                  const dirty = new Uint8Array(m); dirty[a] = 1; dirty[b] = 1;
                  return { routes: nr, lengths: L, score: s, dirty };
                }
              }
            }
          }
        }
      }
      return null;
    }

    let l = 1;
    let guard = 0;
    while (l <= 4 && guard < 80) {
      guard++;
      const nxt = tryNeighborhood(l);
      if (nxt) {
        sol = applyTwoOptRoutes(P, nxt, nxt.dirty);
        l = 1;
      } else {
        l++;
      }
    }
    return sol;
  }

  // Nayak and Rathinam (2023) Algorithm 8 (GVNS):
  // Shaking (Shake = random cross-tour swap; Shake_mod = transfer from longest tour) + VNDseq.
  function gvns(P, startSol, random, maxShakes) {
    let best = vndSeq(P, startSol);
    const m = best.routes.length;
    if (m < 2 || P.nt < 4) return best;

    for (let s = 0; s < maxShakes; s++) {
      let kappa = 1;
      while (kappa <= 2) {
        const routes = best.routes.map((rt) => rt.slice());
        const nonEmpty = [];
        for (let v = 0; v < m; v++) if (routes[v].length > 1) nonEmpty.push(v);
        if (!nonEmpty.length) break;

        if (kappa === 1) {
          // Shake_mod: transfer a random target from the longest tour to another tour (greedy insertion)
          let vA = nonEmpty[0];
          for (let v = 1; v < m; v++) if (best.lengths[v] > best.lengths[vA] && routes[v].length > 1) vA = v;
          const vB = (vA + 1 + Math.floor(random() * (m - 1))) % m;
          const iA = 1 + Math.floor(random() * (routes[vA].length - 1));
          const t = routes[vA].splice(iA, 1)[0];
          let bestK = 1, bestL = Infinity;
          for (let k = 1; k <= routes[vB].length; k++) {
            const len = P.length(insert(routes[vB], k, t));
            if (len < bestL) { bestL = len; bestK = k; }
          }
          routes[vB] = insert(routes[vB], bestK, t);
        } else {
          // Shake: swap two random targets between two random non-empty tours (or double transfer)
          if (nonEmpty.length >= 2) {
            const idx1 = Math.floor(random() * nonEmpty.length);
            const idx2 = (idx1 + 1 + Math.floor(random() * (nonEmpty.length - 1))) % nonEmpty.length;
            const vA = nonEmpty[idx1], vB = nonEmpty[idx2];
            const iA = 1 + Math.floor(random() * (routes[vA].length - 1));
            const iB = 1 + Math.floor(random() * (routes[vB].length - 1));
            const tmp = routes[vA][iA];
            routes[vA][iA] = routes[vB][iB];
            routes[vB][iB] = tmp;
          } else {
            const vA = nonEmpty[0];
            if (routes[vA].length > 2) {
              const i1 = 1 + Math.floor(random() * (routes[vA].length - 1));
              const i2 = 1 + Math.floor(random() * (routes[vA].length - 1));
              const tmp = routes[vA][i1];
              routes[vA][i1] = routes[vA][i2];
              routes[vA][i2] = tmp;
            }
          }
        }
        const cand = vndSeq(P, { routes, lengths: routes.map(P.length) });
        if (cand.score < best.score - 1e-9) {
          best = cand;
          kappa = 1;
        } else {
          kappa++;
        }
      }
    }
    return best;
  }

  // Configurations of each route with continuous heading optimization.
  function finish(P, sol) {
    const res = sol.routes.map((route) => P.contTour(route));
    const tours = res.map((x) => x.configs);
    const lengths = res.map((x) => x.length);
    return { routes: sol.routes, tours, lengths, total: lengths.reduce((a, b) => a + b, 0), longest: Math.max(...lengths) };
  }

  // Exact partition & permutation solver for small instances (nt <= 6, vehicles <= 2).
  function solveExactSmall(P, ids) {
    const m = P.home.length, nt = ids.length;
    const perms = (arr) => {
      if (arr.length <= 1) return [arr.slice()];
      const out = [];
      for (let i = 0; i < arr.length; i++) {
        const rest = arr.slice(0, i).concat(arr.slice(i + 1));
        for (const p of perms(rest)) out.push([arr[i]].concat(p));
      }
      return out;
    };
    const bestOrders = (depotId, grp) => {
      if (!grp.length) return [{ rt: [depotId], len: 0 }];
      let b1 = { rt: null, len: Infinity }, b2 = { rt: null, len: Infinity };
      for (const p of perms(grp)) {
        const rt = [depotId].concat(p);
        const l = P.length(rt);
        if (l < b1.len) { b2 = b1; b1 = { rt, len: l }; }
        else if (l < b2.len) { b2 = { rt, len: l }; }
      }
      return b2.rt ? [b1, b2] : [b1];
    };
    const top = [];
    const maskMax = m === 1 ? 1 : (1 << nt);
    for (let mask = 0; mask < maskMax; mask++) {
      const g0 = [], g1 = [];
      for (let i = 0; i < nt; i++) ((mask >> i) & 1 ? g1 : g0).push(ids[i]);
      const r0s = bestOrders(P.home[0], g0);
      if (m === 1) {
        for (const r0 of r0s) top.push({ routes: [r0.rt], lengths: [r0.len], score: P.score([r0.len]) });
      } else {
        const r1s = bestOrders(P.home[1], g1);
        for (const r0 of r0s) {
          for (const r1 of r1s) {
            const lens = [r0.len, r1.len];
            top.push({ routes: [r0.rt, r1.rt], lengths: lens, score: P.score(lens) });
          }
        }
      }
    }
    top.sort((a, b) => a.score - b.score);
    let bestSol = null, bestContScore = Infinity;
    for (let k = 0; k < Math.min(12, top.length); k++) {
      const f = finish(P, top[k]);
      const sc = P.score(f.lengths);
      if (sc < bestContScore) { bestContScore = sc; bestSol = f; }
    }
    return bestSol;
  }

  // Multi-start construction (Cheapest insertion, Farthest insertion, Nearest
  // insertion, per-depot single-vehicle seed for sum, and seeded random orders)
  // improved by Nayak and Rathinam (2023) VNDseq and GVNS, followed by
  // continuous heading optimization.
  function solve(depots, targets, vehicles, r, objective = 'max', starts = 6, extra = []) {
    const P = problem(depots, targets, vehicles, r, objective);
    const ids = targets.map((_, i) => P.nd + i);
    if (P.nt <= 5 && vehicles <= 2) return solveExactSmall(P, ids);

    const far = (t) => Math.min(...depots.map((d) => Math.hypot(targets[t - P.nd].x - d.x, targets[t - P.nd].y - d.y)));
    let seed = 1;
    const random = () => (seed = (seed * 48271) % 2147483647) / 2147483647;
    const topCands = [];
    const seenKeys = new Set();
    let best = null;
    const record = (sol) => {
      if (!best || sol.score < best.score - 1e-9) best = sol;
      const key = sol.routes.map((rt) => rt.join(',')).join('|');
      if (!seenKeys.has(key)) {
        seenKeys.add(key);
        topCands.push(sol);
        topCands.sort((a, b) => a.score - b.score);
        if (topCands.length > 8) topCands.pop();
      }
    };
    const seenStarts = new Set();
    const consider = (start) => {
      const sk = start.routes.map((rt) => rt.join(',')).join('|');
      if (seenStarts.has(sk)) return;
      seenStarts.add(sk);
      record(vndSeq(P, start));
    };

    // Nayak & Rathinam Alg. 2: Cheapest insertion
    consider(constructCheapest(P, ids));
    // Macharet et al. k-SPLITOUR balanced Euclidean-TSP partition seed
    const ksRoutes = kSplitourRoutes(depots, targets, P.home, ids);
    consider({ routes: ksRoutes, lengths: ksRoutes.map(P.length) });
    // Single-vehicle ETSP seed per distinct depot (strong global order for sum and single-vehicle tours)
    if (P.nt >= 3) {
      for (let d = 0; d < Math.min(vehicles, P.nd); d++) {
        const pts = [depots[d]].concat(targets);
        const et = DubinsTSP.etsp(pts).order;
        const z = et.indexOf(0);
        const rot = et.slice(z).concat(et.slice(0, z));
        const ord = rot.slice(1).map((idx) => P.nd + idx - 1);
        const oneV = P.home.map((h) => [h]);
        oneV[d] = [d].concat(ord);
        consider({ routes: oneV, lengths: oneV.map(P.length) });
        const oneVRev = P.home.map((h) => [h]);
        oneVRev[d] = [d].concat(ord.slice().reverse());
        consider({ routes: oneVRev, lengths: oneVRev.map(P.length) });
      }
    }
    // For total-length objective, explicitly seed per-depot 1-vehicle partition
    // so duplicate-depot vehicles can remain empty without getting trapped in multi-tour local optima.
    if (objective === 'sum' && vehicles > 1) {
      const single = P.home.map((d) => [d]);
      const ordFar = ids.slice().sort((a, b) => far(b) - far(a));
      for (const t of ordFar) {
        // Assign to nearest unique depot's primary vehicle
        let bestV = 0, bestD = Infinity;
        for (let v = 0; v < Math.min(vehicles, P.nd); v++) {
          const d = dist2(targets[t - P.nd], depots[P.home[v]]);
          if (d < bestD) { bestD = d; bestV = v; }
        }
        let bestK = 1, bestL = Infinity;
        for (let k = 1; k <= single[bestV].length; k++) {
          const l = P.lengthBound(insert(single[bestV], k, t), bestL);
          if (l < bestL) { bestL = l; bestK = k; }
        }
        single[bestV] = insert(single[bestV], bestK, t);
      }
      consider({ routes: single, lengths: single.map(P.length) });
      // Also pure 1-vehicle tour from each distinct depot
      for (let d = 0; d < Math.min(vehicles, P.nd); d++) {
        const oneV = P.home.map((h) => [h]);
        for (const t of ordFar) {
          let bestK = 1, bestL = Infinity;
          for (let k = 1; k <= oneV[d].length; k++) {
            const l = P.lengthBound(insert(oneV[d], k, t), bestL);
            if (l < bestL) { bestL = l; bestK = k; }
          }
          oneV[d] = insert(oneV[d], bestK, t);
        }
        consider({ routes: oneV, lengths: oneV.map(P.length) });
      }
    }

    // Nayak & Rathinam Alg. 1: Farthest, Nearest, and Random insertion orders
    const nStarts = Math.max(starts, 14);
    for (let s = 0; s < nStarts; s++) {
      const order = ids.slice();
      if (s === 0) order.sort((a, b) => far(b) - far(a));
      else if (s === 1) order.sort((a, b) => far(a) - far(b));
      else {
        for (let i = order.length - 1; i > 0; i--) {
          const j = Math.floor(random() * (i + 1));
          [order[i], order[j]] = [order[j], order[i]];
        }
      }
      consider(construct(P, order));
    }
    for (const routes of extra) consider({ routes, lengths: routes.map(P.length) });
    // Apply GVNS shaking + VNDseq polish to top 3 distinct starts to escape local optima
    record(gvns(P, best, random, 10));
    if (topCands.length > 1) record(gvns(P, topCands[1], random, 6));
    if (topCands.length > 2) record(gvns(P, topCands[2], random, 5));

    // Re-score top distinct discrete candidates under exact continuous headings and pick the best
    let bestFinal = null, bestFinalScore = Infinity;
    for (let k = 0; k < Math.min(6, topCands.length); k++) {
      const f = finish(P, topCands[k]);
      const sc = P.score(f.lengths);
      if (sc < bestFinalScore) { bestFinalScore = sc; bestFinal = f; }
    }
    return bestFinal;
  }

  // Headings only, for routes that are already fixed (used while dragging).
  function reheading(depots, targets, routes, r) {
    const P = problem(depots, targets, routes.length, r, 'max');
    return finish(P, { routes });
  }

  // ------------------------------------------------------------------
  // Multi-vehicle Dubins TSP with circular neighborhoods (k-DTSPN),
  // inspired by Macharet, Alves Neto, da Camara Neto, and Campos,
  // IEEE/RSJ IROS 2013 (doi:10.1109/iros.2013.6696904).
  // ------------------------------------------------------------------

  function clampDisk(x, y, c, rho) {
    if (rho <= 0) return { x: c.x, y: c.y };
    const dx = x - c.x, dy = y - c.y;
    const d = Math.hypot(dx, dy);
    if (d <= rho * (1 - 1e-12)) return { x, y };
    const s = (rho * (1 - 1e-12)) / (d || 1);
    return { x: c.x + dx * s, y: c.y + dy * s };
  }

  function exactTourLength(configs, r) {
    const n = configs.length;
    if (n < 2) return 0;
    let total = 0;
    for (let i = 0; i < n; i++) {
      total += dubinsLen(configs[i], configs[(i + 1) % n], r);
    }
    return total;
  }

  function legPosErr(a, b, r) {
    const p = DubinsCore.shortestPath(a, b, r);
    let x = a.x, y = a.y, th = a.th;
    for (let i = 0; i < 3; i++) {
      const L = p.word[i], seg = p.tpq[i] * r;
      if (L === 'S') { x += seg * Math.cos(th); y += seg * Math.sin(th); }
      else {
        const sgn = L === 'L' ? 1 : -1;
        const dth = (sgn / r) * seg;
        x += r * (Math.sin(th + dth) - Math.sin(th)) * sgn;
        y += r * (-Math.cos(th + dth) + Math.cos(th)) * sgn;
        th += dth;
      }
    }
    return Math.hypot(x - b.x, y - b.y);
  }

  // Guard against DubinsCore.candidates LSL/RSR sqrt(eps) cancellation when two
  // consecutive poses sit on the exact same turning circle (p_true ~ 0).
  function sanitizeTourCusps(configs, r, targets, nd, route, rho) {
    const n = configs.length;
    if (n < 2) return configs;
    const out = configs.map((c) => ({ x: c.x, y: c.y, th: c.th }));
    for (let i = 0; i < n; i++) {
      const nxt = (i + 1) % n;
      if (legPosErr(out[i], out[nxt], r) <= 1e-10) continue;
      // Pick a target endpoint (idx >= 1) whose disk position/heading can be nudged by ~1e-4*r
      const idx = nxt !== 0 ? nxt : i;
      const prevIdx = (idx + n - 1) % n, nextIdx = (idx + 1) % n;
      const orig = { ...out[idx] };
      const origL = dubinsLen(out[prevIdx], orig, r) + dubinsLen(orig, out[nextIdx], r);
      const c = idx > 0 && targets && route ? targets[route[idx] - nd] : null;
      const cands = [];
      if (c && rho > 0) {
        const epsP = Math.min(2e-4 * r, 0.25 * rho);
        for (const [dx, dy] of [[epsP, 0], [-epsP, 0], [0, epsP], [0, -epsP], [epsP, epsP], [-epsP, -epsP]]) {
          const np = clampDisk(orig.x + dx, orig.y + dy, c, rho);
          cands.push({ x: np.x, y: np.y, th: orig.th });
        }
      }
      for (const epsA of [5e-5, -5e-5, 2e-4, -2e-4]) {
        cands.push({ x: orig.x, y: orig.y, th: wrapAngle(orig.th + epsA) });
      }
      let best = orig, bestL = Infinity;
      for (const cand of cands) {
        if (legPosErr(out[prevIdx], cand, r) < 1e-10 && legPosErr(cand, out[nextIdx], r) < 1e-10) {
          const L = dubinsLen(out[prevIdx], cand, r) + dubinsLen(cand, out[nextIdx], r);
          if (L < bestL) { bestL = L; best = cand; }
        }
      }
      if (bestL <= origL + 5e-3 * Math.max(1, r)) out[idx] = best;
    }
    return out;
  }

  function scoreObjective(lengths, objective) {
    let total = 0, mx = 0;
    for (let i = 0; i < lengths.length; i++) {
      total += lengths[i];
      if (lengths[i] > mx) mx = lengths[i];
    }
    return objective === 'max' ? mx + 1e-3 * total : total;
  }

  function buildVisitPoses(nd, nt, routes, tours) {
    const visitPoses = new Array(nt);
    for (let v = 0; v < routes.length; v++) {
      const route = routes[v], tour = tours[v];
      for (let j = 1; j < route.length; j++) {
        const tIdx = route[j] - nd;
        const p = tour[j];
        if (tIdx >= 0 && tIdx < nt && p) {
          visitPoses[tIdx] = { x: p.x, y: p.y, th: p.th, vehicle: v };
        }
      }
    }
    return visitPoses;
  }

  // Euclidean chord-pull-in inside target disks (Macharet et al., 2013,
  // Sec. III.C), keeping depot fixed at index 0.
  function euclidPullIn(depots, targets, nd, route, rho) {
    const L = route.length;
    const pts = new Array(L);
    pts[0] = { x: depots[route[0]].x, y: depots[route[0]].y };
    for (let j = 1; j < L; j++) {
      const c = targets[route[j] - nd];
      pts[j] = { x: c.x, y: c.y };
    }
    if (L < 2 || rho <= 0) return pts;
    const rSafe = rho * (1 - 1e-12);
    for (let sweep = 0; sweep < 5; sweep++) {
      for (let j = 1; j < L; j++) {
        const c = targets[route[j] - nd];
        const A = pts[j - 1];
        const B = pts[(j + 1) % L];
        const abx = B.x - A.x, aby = B.y - A.y;
        const ab2 = abx * abx + aby * aby;
        const t = ab2 > 1e-18
          ? Math.max(0, Math.min(1, ((c.x - A.x) * abx + (c.y - A.y) * aby) / ab2))
          : 0;
        const qx = A.x + t * abx, qy = A.y + t * aby;
        if (Math.hypot(qx - c.x, qy - c.y) <= rSafe) {
          pts[j] = { x: qx, y: qy };
          continue;
        }
        const da = Math.hypot(A.x - c.x, A.y - c.y);
        const db = Math.hypot(B.x - c.x, B.y - c.y);
        let vx = (da > 1e-12 ? (A.x - c.x) / da : 0) + (db > 1e-12 ? (B.x - c.x) / db : 0);
        let vy = (da > 1e-12 ? (A.y - c.y) / da : 0) + (db > 1e-12 ? (B.y - c.y) / db : 0);
        if (Math.hypot(vx, vy) < 1e-12) {
          vx = -aby;
          vy = abx;
          if (Math.hypot(vx, vy) < 1e-12) { vx = 1; vy = 0; }
        }
        let phi = Math.atan2(vy, vx);
        let bestX = c.x + rSafe * Math.cos(phi), bestY = c.y + rSafe * Math.sin(phi);
        let bestD = Math.hypot(bestX - A.x, bestY - A.y) + Math.hypot(bestX - B.x, bestY - B.y);
        let step = 0.25;
        for (let it = 0; it < 5; it++) {
          let moved = false;
          for (const sgn of [-1, 1]) {
            const np = phi + sgn * step;
            const nx = c.x + rSafe * Math.cos(np), ny = c.y + rSafe * Math.sin(np);
            const ndist = Math.hypot(nx - A.x, ny - A.y) + Math.hypot(nx - B.x, ny - B.y);
            if (ndist < bestD - 1e-12) {
              bestD = ndist; phi = np; bestX = nx; bestY = ny; moved = true;
            }
          }
          if (!moved) step *= 0.45;
        }
        pts[j] = { x: bestX, y: bestY };
      }
    }
    return pts;
  }

  function meanAngleAt(prev, cur, next) {
    const dx1 = cur.x - prev.x, dy1 = cur.y - prev.y, d1 = Math.hypot(dx1, dy1);
    const dx2 = next.x - cur.x, dy2 = next.y - cur.y, d2 = Math.hypot(dx2, dy2);
    const vx = (d1 > 1e-12 ? dx1 / d1 : 0) + (d2 > 1e-12 ? dx2 / d2 : 0);
    const vy = (d1 > 1e-12 ? dy1 / d1 : 0) + (d2 > 1e-12 ? dy2 / d2 : 0);
    if (Math.hypot(vx, vy) > 1e-12) return wrapAngle(Math.atan2(vy, vx));
    if (d2 > 1e-12) return wrapAngle(Math.atan2(dy2, dx2));
    if (d1 > 1e-12) return wrapAngle(Math.atan2(dy1, dx1));
    return 0;
  }

  // Fast neighborhood route length estimator using Euclidean disk pull-in
  // plus Macharet et al.'s Mean Angle and Alternating Algorithm headings.
  function fastRouteLength(depots, targets, nd, route, r, rho) {
    const L = route.length;
    if (L < 2) return 0;
    const pts = euclidPullIn(depots, targets, nd, route, rho);
    // 1. Mean Angle headings (Macharet et al., 2013, Eq. 12)
    const cfgsMA = new Array(L);
    for (let j = 0; j < L; j++) {
      cfgsMA[j] = { x: pts[j].x, y: pts[j].y, th: meanAngleAt(pts[(j + L - 1) % L], pts[j], pts[(j + 1) % L]) };
    }
    let best = exactTourLength(cfgsMA, r);

    // 2. Alternating Algorithm (both parities)
    for (let parity = 0; parity < (L >= 3 ? 2 : 1); parity++) {
      const th = new Array(L);
      for (let k = 0; k < L; k += 2) {
        const a = (k + parity) % L, b = (k + 1 + parity) % L;
        const dx = pts[b].x - pts[a].x, dy = pts[b].y - pts[a].y;
        const h = Math.hypot(dx, dy) > 1e-12 ? wrapAngle(Math.atan2(dy, dx)) : 0;
        th[a] = h;
        if (k + 1 < L) th[b] = h;
      }
      const cfgsAA = new Array(L);
      for (let j = 0; j < L; j++) cfgsAA[j] = { x: pts[j].x, y: pts[j].y, th: th[j] };
      const lenAA = exactTourLength(cfgsAA, r);
      if (lenAA < best) best = lenAA;
    }
    return best;
  }

  // Check if the direct Dubins leg a -> b already passes through disk B(c, rho).
  function directLegDiskHit(a, b, r, c, rho) {
    const p = DubinsCore.shortestPath(a, b, r);
    const rSafe = rho * (1 - 1e-12);
    const types = { L: 1, S: 0, R: -1 };
    let x = a.x, y = a.y, th = a.th;
    let bestS = null, bestSD = rSafe;
    let bestC = null, bestCD = rSafe;
    const test = (px, py, pth, isStraight) => {
      const d = Math.hypot(px - c.x, py - c.y);
      if (isStraight) {
        if (d <= bestSD) { bestSD = d; bestS = { x: px, y: py, th: wrapAngle(pth) }; }
      } else {
        if (d <= bestCD) { bestCD = d; bestC = { x: px, y: py, th: wrapAngle(pth) }; }
      }
    };
    for (let i = 0; i < 3; i++) {
      const letter = p.word[i];
      const segLen = p.tpq[i] * r;
      if (segLen <= 1e-12) continue;
      const n = Math.max(2, Math.min(10, Math.ceil(segLen / Math.max(0.25 * rho, 0.1))));
      const ds = segLen / n;
      const sgn = types[letter];
      const isS = letter === 'S';
      for (let k = 0; k < n; k++) {
        if (isS) {
          x += ds * Math.cos(th);
          y += ds * Math.sin(th);
        } else {
          const dth = (sgn / r) * ds;
          x += r * (Math.sin(th + dth) - Math.sin(th)) * sgn;
          y += r * (-Math.cos(th + dth) + Math.cos(th)) * sgn;
          th += dth;
        }
        test(x, y, th, isS);
      }
    }
    if (bestS) return { ...clampDisk(bestS.x, bestS.y, c, rho), th: bestS.th };
    if (!bestC) return null;
    // Offset pure-arc hits by a tiny 1e-4*r radial step toward disk center so
    // turning circles do not coincide identically (avoids sqrt(eps) LSL/RSR
    // cancellation in DubinsCore.candidates while keeping detour < 1e-4).
    const dx = c.x - bestC.x, dy = c.y - bestC.y, dm = Math.hypot(dx, dy);
    const eps = Math.min(1e-4 * r, 0.25 * rSafe);
    const nx = dm > 1e-12 ? bestC.x + (dx / dm) * Math.min(eps, dm) : bestC.x + eps * Math.cos(bestC.th + Math.PI / 2);
    const ny = dm > 1e-12 ? bestC.y + (dy / dm) * Math.min(eps, dm) : bestC.y + eps * Math.sin(bestC.th + Math.PI / 2);
    return { ...clampDisk(nx, ny, c, rho), th: bestC.th };
  }

  // Cyclic DP over variable-sized pose candidate sets for one closed route.
  function cyclicDP(stateSets, r) {
    const L = stateSets.length;
    const tables = new Array(L);
    const minOut = new Array(L);
    const minEdge = new Float64Array(L);
    for (let i = 0; i < L; i++) {
      const A = stateSets[i], B = stateSets[(i + 1) % L];
      const nA = A.length, nB = B.length;
      const mat = new Float64Array(nA * nB);
      const mo = new Float64Array(nA);
      let eMin = Infinity;
      for (let a = 0; a < nA; a++) {
        const off = a * nB;
        let rMin = Infinity;
        for (let b = 0; b < nB; b++) {
          const d = dubinsLen(A[a], B[b], r);
          mat[off + b] = d;
          if (d < rMin) rMin = d;
        }
        mo[a] = rMin;
        if (rMin < eMin) eMin = rMin;
      }
      tables[i] = mat;
      minOut[i] = mo;
      minEdge[i] = eMin;
    }
    const remLB = new Float64Array(L + 1);
    for (let i = L - 1; i >= 0; i--) remLB[i] = remLB[i + 1] + minEdge[i];
    const S0 = stateSets[0].length;
    const closeMat = tables[L - 1], lastLen = stateSets[L - 1].length;
    const closeMinIn = new Float64Array(S0);
    closeMinIn.fill(Infinity);
    for (let a = 0; a < lastLen; a++) {
      const off = a * S0;
      for (let s = 0; s < S0; s++) {
        const v = closeMat[off + s];
        if (v < closeMinIn[s]) closeMinIn[s] = v;
      }
    }
    const midLB = remLB[1] - minEdge[L - 1];
    const sLB = new Float64Array(S0);
    const sOrd = new Int32Array(S0);
    for (let s = 0; s < S0; s++) {
      sLB[s] = minOut[0][s] + closeMinIn[s] + midLB;
      sOrd[s] = s;
    }
    for (let i = 1; i < S0; i++) {
      const idx = sOrd[i], val = sLB[idx];
      let j = i - 1;
      while (j >= 0 && sLB[sOrd[j]] > val) { sOrd[j + 1] = sOrd[j]; j--; }
      sOrd[j + 1] = idx;
    }

    let bestLen = Infinity, bestChoice = null;
    const back = stateSets.map((s) => new Int32Array(s.length));
    let maxS = 0;
    for (let i = 0; i < L; i++) if (stateSets[i].length > maxS) maxS = stateSets[i].length;
    const bufA = new Float64Array(maxS), bufB = new Float64Array(maxS);

    for (let oi = 0; oi < S0; oi++) {
      const s = sOrd[oi];
      if (sLB[s] >= bestLen) break;
      let cost = bufA, next = bufB;
      const n1 = stateSets[1].length;
      const mat0 = tables[0];
      const off0 = s * n1;
      for (let b = 0; b < n1; b++) { cost[b] = mat0[off0 + b]; back[1][b] = s; }
      let alive = true;
      for (let i = 2; i < L && alive; i++) {
        const A = stateSets[i - 1].length, B = stateSets[i].length;
        const mat = tables[i - 1];
        const mo = minOut[i - 1];
        const rem = remLB[i];
        for (let b = 0; b < B; b++) next[b] = Infinity;
        let any = false;
        for (let a = 0; a < A; a++) {
          const ca = cost[a];
          if (ca + mo[a] + rem >= bestLen) continue;
          const off = a * B;
          for (let b = 0; b < B; b++) {
            const v = ca + mat[off + b];
            if (v < next[b]) { next[b] = v; back[i][b] = a; any = true; }
          }
        }
        const tmp = cost; cost = next; next = tmp;
        alive = any;
      }
      if (!alive) continue;
      let endIdx = -1;
      for (let a = 0; a < lastLen; a++) {
        const v = cost[a] + closeMat[a * S0 + s];
        if (v < bestLen - 1e-12) { bestLen = v; endIdx = a; }
      }
      if (endIdx >= 0) {
        bestChoice = new Array(L);
        let cur = endIdx;
        for (let i = L - 1; i >= 1; i--) {
          bestChoice[i] = cur;
          cur = back[i][cur];
        }
        bestChoice[0] = s;
      }
    }
    const configs = bestChoice.map((idx, i) => ({ ...stateSets[i][idx] }));
    return { configs, length: exactTourLength(configs, r) };
  }

  // Deterministic continuous LIO coordinate refinement over depot heading
  // and each target's (x, y, th) inside disk B(c_j, rho).
  function refineTourContinuous(depots, targets, nd, route, initConfigs, r, rho, sweeps) {
    const L = route.length;
    const q = initConfigs.map((c) => ({ x: c.x, y: c.y, th: wrapAngle(c.th) }));
    const rSafe = rho * (1 - 1e-12);

    for (let sweep = 0; sweep < sweeps; sweep++) {
      let improved = false;

      // 1. Optimize depot heading q[0].th
      {
        const prev = q[L - 1], next = q[1];
        const d0 = depots[route[0]];
        let bestTh = q[0].th;
        let bestC = dubinsLen(prev, q[0], r) + dubinsLen(q[0], next, r);
        const ma0 = meanAngleAt(prev, d0, next);
        const cMa = dubinsLen(prev, { x: d0.x, y: d0.y, th: ma0 }, r) +
          dubinsLen({ x: d0.x, y: d0.y, th: ma0 }, next, r);
        if (cMa < bestC - 1e-11) { bestC = cMa; bestTh = ma0; improved = true; }
        if (sweep === 0) {
          for (let h = 0; h < 16; h++) {
            const nt = (TAU * h) / 16;
            const c = dubinsLen(prev, { x: d0.x, y: d0.y, th: nt }, r) + dubinsLen({ x: d0.x, y: d0.y, th: nt }, next, r);
            if (c < bestC - 1e-11) { bestC = c; bestTh = nt; improved = true; }
          }
        }
        let aStep = (Math.PI / 6) * Math.pow(0.5, Math.min(sweep, 2));
        for (let it = 0; it < 10 && aStep > 1e-4; it++) {
          let moved = false;
          for (const sgn of [-1, 1]) {
            const nt = wrapAngle(bestTh + sgn * aStep);
            const p = { x: d0.x, y: d0.y, th: nt };
            const c = dubinsLen(prev, p, r) + dubinsLen(p, next, r);
            if (c < bestC - 1e-11) { bestC = c; bestTh = nt; moved = true; improved = true; }
          }
          if (!moved) aStep *= 0.45;
        }
        q[0] = { x: d0.x, y: d0.y, th: bestTh };
      }

      // 2. Optimize each target pose q[j] inside disk B(c_j, rho)
      for (let j = 1; j < L; j++) {
        const c = targets[route[j] - nd];
        const prev = q[j - 1], next = q[(j + 1) % L];
        const evalP = (p) => dubinsLen(prev, p, r) + dubinsLen(p, next, r);
        let cur = q[j];
        let curC = evalP(cur);

        // (a) Overlap snap to neighbor pose if inside disk
        if (Math.hypot(prev.x - c.x, prev.y - c.y) <= rSafe) {
          const cand = { ...clampDisk(prev.x, prev.y, c, rho), th: prev.th };
          const cc = evalP(cand);
          if (cc < curC - 1e-11) { cur = cand; curC = cc; improved = true; }
        }
        if (Math.hypot(next.x - c.x, next.y - c.y) <= rSafe) {
          const cand = { ...clampDisk(next.x, next.y, c, rho), th: next.th };
          const cc = evalP(cand);
          if (cc < curC - 1e-11) { cur = cand; curC = cc; improved = true; }
        }

        // (b) Direct-leg geodesic grazing (zero detour when direct Dubins path enters disk)
        if (L >= 3) {
          const hit = directLegDiskHit(prev, next, r, c, rho);
          if (hit) {
            const hc = evalP(hit);
            if (hc < curC - 1e-11) { cur = hit; curC = hc; improved = true; }
          }
        }

        // (c) Mean-angle + global 16-angle heading trial at current position
        {
          const ma = meanAngleAt(prev, cur, next);
          const cand = { x: cur.x, y: cur.y, th: ma };
          const cc = evalP(cand);
          if (cc < curC - 1e-11) { cur = cand; curC = cc; improved = true; }
          if (sweep === 0) {
            for (let h = 0; h < 16; h++) {
              const candH = { x: cur.x, y: cur.y, th: (TAU * h) / 16 };
              const ch = evalP(candH);
              if (ch < curC - 1e-11) { cur = candH; curC = ch; improved = true; }
            }
          }
        }

        // (d) Coupled Cartesian/polar disk position + heading coordinate search
        let pStep = Math.min(rho * 0.45, Math.max(0.02 * rho, rho * Math.pow(0.62, sweep)));
        let aStep = (Math.PI / 6) * Math.pow(0.55, Math.min(sweep, 3));
        const maxIt = sweep === 0 ? 9 : 6;
        for (let it = 0; it < maxIt && (pStep > 1e-4 * Math.max(1, rho) || aStep > 1e-4); it++) {
          let moved = false;

          // Position directions: 4 Cartesian + 4 diagonal + 2 tangential circle moves
          const dxC = cur.x - c.x, dyC = cur.y - c.y;
          const rad = Math.hypot(dxC, dyC);
          const diag = pStep * 0.70710678;
          const dirs = [
            [pStep, 0], [-pStep, 0], [0, pStep], [0, -pStep],
            [diag, diag], [-diag, diag], [diag, -diag], [-diag, -diag],
          ];
          if (rad > 0.25 * rho) {
            const ux = dxC / rad, uy = dyC / rad;
            const phiStep = Math.min(0.6, pStep / Math.max(rad, 1e-6));
            const cp = Math.cos(phiStep), sp = Math.sin(phiStep);
            const rx1 = rad * (ux * cp - uy * sp), ry1 = rad * (ux * sp + uy * cp);
            const rx2 = rad * (ux * cp + uy * sp), ry2 = rad * (-ux * sp + uy * cp);
            dirs.push([rx1 - dxC, ry1 - dyC], [rx2 - dxC, ry2 - dyC]);
          }
          let bestPos = null, bestPosC = curC;
          for (let d = 0; d < dirs.length; d++) {
            const np = clampDisk(cur.x + dirs[d][0], cur.y + dirs[d][1], c, rho);
            const cand = { x: np.x, y: np.y, th: cur.th };
            const cc = evalP(cand);
            if (cc < bestPosC - 1e-11) { bestPosC = cc; bestPos = cand; }
          }
          if (bestPos) { cur = bestPos; curC = bestPosC; moved = true; improved = true; }

          // Heading step
          let bestAng = null, bestAngC = curC;
          for (const sgn of [-1, 1]) {
            const cand = { x: cur.x, y: cur.y, th: wrapAngle(cur.th + sgn * aStep) };
            const cc = evalP(cand);
            if (cc < bestAngC - 1e-11) { bestAngC = cc; bestAng = cand; }
          }
          if (bestAng) { cur = bestAng; curC = bestAngC; moved = true; improved = true; }

          if (!moved) {
            pStep *= 0.45;
            aStep *= 0.45;
          }
        }
        q[j] = cur;
      }
      if (!improved) break;
    }
    return { configs: q, length: exactTourLength(q, r) };
  }

  // Full single-vehicle tour optimizer: compares center-only K=8 DP with
  // boundary+interior+overlap disk DP, then refines continuously inside disks.
  function optimizeSingleTour(depots, targets, nd, route, r, rho, quick = false) {
    const L = route.length;
    if (L < 2) return { configs: [], length: 0 };
    const rSafe = rho * (1 - 1e-12);
    const euPts = euclidPullIn(depots, targets, nd, route, rho);

    // 1. Center-only K=8 DP (guarantees <= point-visit baseline for this route)
    const centerSets = new Array(L);
    for (let j = 0; j < L; j++) {
      const p = j === 0 ? depots[route[0]] : targets[route[j] - nd];
      const arr = new Array(K);
      for (let h = 0; h < K; h++) arr[h] = { x: p.x, y: p.y, th: (TAU * h) / K };
      centerSets[j] = arr;
    }
    let best = cyclicDP(centerSets, r);

    // 2. Boundary + Euclidean-pull-in + overlap disk DP
    const diskSets = new Array(L);
    {
      const d0 = depots[route[0]];
      const ths0 = [];
      for (let h = 0; h < K; h++) ths0.push((TAU * h) / K);
      const addTh = (a) => {
        const w = wrapAngle(a);
        if (!ths0.some((u) => Math.min(Math.abs(u - w), TAU - Math.abs(u - w)) < 0.1)) ths0.push(w);
      };
      if (dist2(d0, euPts[1]) > 1e-9) addTh(Math.atan2(euPts[1].y - d0.y, euPts[1].x - d0.x));
      if (dist2(euPts[L - 1], d0) > 1e-9) addTh(Math.atan2(d0.y - euPts[L - 1].y, d0.x - euPts[L - 1].x));
      diskSets[0] = ths0.map((th) => ({ x: d0.x, y: d0.y, th }));
    }
    const M = quick ? 4 : 5;
    const H = 6;
    for (let j = 1; j < L; j++) {
      const c = targets[route[j] - nd];
      const posList = [];
      const addPos = (px, py) => {
        const cp = clampDisk(px, py, c, rho);
        if (!posList.some((u) => Math.hypot(u.x - cp.x, u.y - cp.y) < 0.08 * rho)) posList.push(cp);
      };
      addPos(euPts[j].x, euPts[j].y);
      addPos(c.x, c.y);
      const phi0 = Math.hypot(euPts[j].x - c.x, euPts[j].y - c.y) > 1e-9
        ? Math.atan2(euPts[j].y - c.y, euPts[j].x - c.x) : 0;
      for (let m = 0; m < M; m++) {
        const phi = phi0 + (TAU * m) / M;
        addPos(c.x + rSafe * Math.cos(phi), c.y + rSafe * Math.sin(phi));
      }
      // Overlap midpoints with consecutive disks (Macharet et al., 2013, Sec. III.A)
      if (j > 1) {
        const cPrev = targets[route[j - 1] - nd];
        if (dist2(c, cPrev) <= 2 * rho) addPos(0.5 * (c.x + cPrev.x), 0.5 * (c.y + cPrev.y));
      }
      if (j < L - 1) {
        const cNext = targets[route[j + 1] - nd];
        if (dist2(c, cNext) <= 2 * rho) addPos(0.5 * (c.x + cNext.x), 0.5 * (c.y + cNext.y));
      }
      const ma = meanAngleAt(euPts[j - 1], euPts[j], euPts[(j + 1) % L]);
      const states = [];
      for (let pi = 0; pi < posList.length; pi++) {
        const p = posList[pi];
        for (let h = 0; h < H; h++) states.push({ x: p.x, y: p.y, th: (TAU * h) / H });
        if (pi === 0) states.push({ x: p.x, y: p.y, th: ma });
      }
      diskSets[j] = states;
    }
    const diskSol = cyclicDP(diskSets, r);
    if (diskSol.length < best.length) best = diskSol;

    // 3. Continuous LIO refinement on the best discrete solution.
    const refined = refineTourContinuous(depots, targets, nd, route, best.configs, r, rho, quick ? 2 : 10);
    return refined.length < best.length ? refined : best;
  }

  // Macharet et al. (2013) Algorithm 1 k-SPLITOUR seed for partitioning active
  // targets among vehicles assigned to each depot.
  function kSplitourRoutes(depots, targets, home, activeIds) {
    const nd = depots.length, vehicles = home.length;
    const routes = home.map((d) => [d]);
    if (!activeIds.length) return routes;

    // Group vehicles by depot and assign each active target to its nearest active depot
    const byDepot = Array.from({ length: nd }, () => []);
    for (let v = 0; v < vehicles; v++) byDepot[home[v]].push(v);
    const depotTargets = Array.from({ length: nd }, () => []);
    for (const id of activeIds) {
      const t = targets[id - nd];
      let bestD = home[0], bestDist = Infinity;
      for (let d = 0; d < nd; d++) {
        if (!byDepot[d].length) continue;
        const dd = dist2(t, depots[d]);
        if (dd < bestDist) { bestDist = dd; bestD = d; }
      }
      depotTargets[bestD].push(id);
    }

    for (let d = 0; d < nd; d++) {
      const vList = byDepot[d], tIds = depotTargets[d];
      if (!vList.length || !tIds.length) continue;
      const pts = [depots[d]].concat(tIds.map((id) => targets[id - nd]));
      let ordered;
      if (pts.length >= 3) {
        const et = DubinsTSP.etsp(pts).order;
        const z = et.indexOf(0);
        const rot = et.slice(z).concat(et.slice(0, z));
        ordered = rot.slice(1).map((idx) => tIds[idx - 1]);
      } else {
        ordered = tIds.slice();
      }
      const kv = vList.length;
      if (kv === 1) {
        routes[vList[0]] = [d].concat(ordered);
        continue;
      }
      // Compute cumulative Euclidean path cost along T0 from depot
      const n = ordered.length;
      const cum = new Float64Array(n + 1);
      let cMax = 0;
      for (let i = 1; i <= n; i++) {
        const prevP = i === 1 ? depots[d] : targets[ordered[i - 2] - nd];
        const curP = targets[ordered[i - 1] - nd];
        cum[i] = cum[i - 1] + dist2(prevP, curP);
        const dc = dist2(depots[d], curP);
        if (dc > cMax) cMax = dc;
      }
      const L = cum[n] + dist2(targets[ordered[n - 1] - nd], depots[d]);
      const cuts = [0];
      for (let j = 1; j < kv; j++) {
        const thr = (j / kv) * (L - 2 * cMax) + cMax;
        let idx = cuts[cuts.length - 1];
        while (idx < n && cum[idx + 1] <= thr) idx++;
        cuts.push(idx);
      }
      cuts.push(n);
      for (let j = 0; j < kv; j++) {
        routes[vList[j]] = [d].concat(ordered.slice(cuts[j], cuts[j + 1]));
      }
    }
    return routes;
  }

  // Multi-vehicle Dubins TSP with circular target neighborhoods of radius rho.
  // Accepts either a single depot {x, y} or an array of depots [{x, y}, ...].
  function solveNeighborhoods(depot, targets, vehicles, r, rho, opts = {}) {
    const depots = Array.isArray(depot) ? depot : [depot];
    const nd = depots.length, nt = targets.length;
    const objective = opts.objective || 'max';
    const starts = opts.starts !== undefined ? opts.starts : 6;
    const extra = opts.extra || [];
    const home = Array.from({ length: vehicles }, (_, k) => k % nd);

    if (nt === 0) {
      const routes = home.map((d) => [d]);
      const tours = routes.map(() => []);
      const lengths = routes.map(() => 0);
      const empty = { routes, tours, lengths, total: 0, longest: 0 };
      return { ...empty, makespan: 0, rho: Math.max(0, rho || 0), visitPoses: [], baseline: empty };
    }

    const base = opts.baseline || solve(depots, targets, vehicles, r, objective, starts, extra);
    if (!(rho > 0)) {
      return {
        ...base,
        makespan: base.longest,
        rho: 0,
        visitPoses: buildVisitPoses(nd, nt, base.routes, base.tours),
        baseline: base,
      };
    }

    // Separate targets whose disks already contain an active vehicle's depot (zero detour).
    const coveredBy = Array.from({ length: vehicles }, () => []);
    const coveredSet = new Set();
    const activeIds = [];
    for (let i = 0; i < nt; i++) {
      const c = targets[i];
      let pickV = -1, pickCount = Infinity;
      for (let v = 0; v < vehicles; v++) {
        if (dist2(c, depots[home[v]]) <= rho * (1 - 1e-12)) {
          if (coveredBy[v].length < pickCount) { pickCount = coveredBy[v].length; pickV = v; }
        }
      }
      if (pickV >= 0) {
        coveredBy[pickV].push(nd + i);
        coveredSet.add(nd + i);
      } else {
        activeIds.push(nd + i);
      }
    }

    const attachCovered = (routes, tours, lengths) => {
      const outRoutes = routes.map((rt, v) => {
        const cov = coveredBy[v];
        if (!cov.length) return rt.slice();
        return [rt[0]].concat(cov, rt.slice(1));
      });
      const outTours = tours.map((tr, v) => {
        const clean = sanitizeTourCusps(tr, r, targets, nd, routes[v], rho);
        const cov = coveredBy[v];
        if (!cov.length) return clean;
        const d0 = depots[home[v]];
        if (!clean.length) {
          const q0 = { x: d0.x, y: d0.y, th: 0 };
          return Array.from({ length: 1 + cov.length }, () => ({ ...q0 }));
        }
        const q0 = clean[0];
        return [q0].concat(cov.map(() => ({ x: q0.x, y: q0.y, th: q0.th })), clean.slice(1));
      });
      const outLengths = outTours.map((tr) => exactTourLength(tr, r));
      const total = outLengths.reduce((a, b) => a + b, 0);
      const longest = outLengths.length ? Math.max(...outLengths) : 0;
      return {
        routes: outRoutes,
        tours: outTours,
        lengths: outLengths,
        total,
        longest,
        makespan: longest,
        rho,
        visitPoses: buildVisitPoses(nd, nt, outRoutes, outTours),
        baseline: base,
      };
    };

    if (!activeIds.length) {
      return attachCovered(home.map((d) => [d]), home.map(() => []), home.map(() => 0));
    }

    // Fast cached evaluator for combinatorial partitioning & local search.
    const fastCache = new Map();
    const fastLen = (route) => {
      if (route.length < 2) return 0;
      const key = route.join();
      let v = fastCache.get(key);
      if (v === undefined) {
        v = fastRouteLength(depots, targets, nd, route, r, rho);
        fastCache.set(key, v);
      }
      return v;
    };

    const stripCovered = (routes) => routes.map((rt, v) => [home[v]].concat(rt.slice(1).filter((id) => !coveredSet.has(id))));

    const improveFast = (startRoutes) => {
      let routes = startRoutes.map((rt) => rt.slice());
      let lengths = routes.map(fastLen);
      let cur = scoreObjective(lengths, objective);
      let changed = true, passes = 0;
      while (changed && passes < 12) {
        changed = false;
        passes++;
        for (const move of moves(routes)) {
          const L = lengths.slice();
          for (const [v, route] of move) L[v] = fastLen(route);
          const s = scoreObjective(L, objective);
          if (s < cur - 1e-9) {
            routes = routes.slice();
            for (const [v, route] of move) routes[v] = route;
            lengths = L;
            cur = s;
            changed = true;
            break;
          }
        }
      }
      return { routes, lengths, score: cur };
    };

    const constructFast = (order) => {
      const routes = home.map((d) => [d]), lengths = routes.map(() => 0);
      for (const t of order) {
        let best = Infinity, pick = null;
        for (let v = 0; v < vehicles; v++) {
          const old = lengths[v];
          for (let k = 1; k <= routes[v].length; k++) {
            const cand = insert(routes[v], k, t);
            lengths[v] = fastLen(cand);
            const s = scoreObjective(lengths, objective);
            if (s < best) { best = s; pick = { v, cand, len: lengths[v] }; }
          }
          lengths[v] = old;
        }
        routes[pick.v] = pick.cand;
        lengths[pick.v] = pick.len;
      }
      return { routes, lengths };
    };

    // Build diverse deterministic candidate partitions.
    const candMap = new Map();
    const addCand = (routes, priority) => {
      const key = routes.map((rt) => rt.join(',')).join('|');
      if (!candMap.has(key)) {
        const lengths = routes.map(fastLen);
        candMap.set(key, { routes, score: scoreObjective(lengths, objective), priority });
      }
    };

    const baseStripped = stripCovered(base.routes);
    addCand(baseStripped, true);
    addCand(improveFast(baseStripped).routes, false);

    for (const ex of extra) {
      if (ex && ex.length === vehicles) {
        const st = stripCovered(ex);
        const count = st.reduce((a, rt) => a + rt.length - 1, 0);
        if (count === activeIds.length) {
          addCand(st, false);
          addCand(improveFast(st).routes, false);
        }
      }
    }

    const splitRoutes = kSplitourRoutes(depots, targets, home, activeIds);
    addCand(splitRoutes, false);
    addCand(improveFast(splitRoutes).routes, false);

    // Macharet et al. (2013) Sec. III.A: overlapping-disk intersection grouping seed.
    // Greedily merge mutually overlapping disks with a common feasible point into
    // super-targets so clustered disks stay together on one vehicle, then run k-SPLITOUR.
    if (activeIds.length >= 2) {
      const rem = activeIds.slice();
      const groups = [];
      const groupCenters = [];
      const rCheck = rho * (1 - 1e-6);
      const commonPoint = (ids) => {
        // Test centroid of centers and pairwise midpoints + iterative projection onto all disks
        let cx = 0, cy = 0;
        for (const id of ids) { cx += targets[id - nd].x; cy += targets[id - nd].y; }
        cx /= ids.length; cy /= ids.length;
        for (let it = 0; it < 12; it++) {
          let maxOver = 0;
          for (const id of ids) {
            const c = targets[id - nd];
            const d = Math.hypot(cx - c.x, cy - c.y);
            if (d > rCheck) {
              maxOver = Math.max(maxOver, d - rCheck);
              const s = rCheck / d;
              cx = c.x + (cx - c.x) * s;
              cy = c.y + (cy - c.y) * s;
            }
          }
          if (maxOver <= 1e-6) return { x: cx, y: cy };
        }
        for (const id of ids) {
          if (Math.hypot(cx - targets[id - nd].x, cy - targets[id - nd].y) > rho * (1 + 1e-6)) return null;
        }
        return { x: cx, y: cy };
      };
      while (rem.length) {
        let bestClique = [rem[0]], bestPt = { x: targets[rem[0] - nd].x, y: targets[rem[0] - nd].y };
        for (let i = 0; i < rem.length; i++) {
          const seedId = rem[i];
          const clique = [seedId];
          let pt = { x: targets[seedId - nd].x, y: targets[seedId - nd].y };
          for (let j = 0; j < rem.length; j++) {
            if (i === j) continue;
            const candId = rem[j];
            if (clique.every((id) => dist2(targets[id - nd], targets[candId - nd]) <= 2 * rho)) {
              const test = commonPoint(clique.concat(candId));
              if (test) { clique.push(candId); pt = test; }
            }
          }
          if (clique.length > bestClique.length) { bestClique = clique; bestPt = pt; }
        }
        groups.push(bestClique);
        groupCenters.push(bestPt);
        const drop = new Set(bestClique);
        for (let k = rem.length - 1; k >= 0; k--) if (drop.has(rem[k])) rem.splice(k, 1);
      }
      if (groups.length < activeIds.length) {
        const superIds = groups.map((_, gi) => nd + gi);
        const superRoutes = kSplitourRoutes(depots, groupCenters, home, superIds);
        const expanded = superRoutes.map((rt) => {
          const out = [rt[0]];
          for (let j = 1; j < rt.length; j++) {
            const grp = groups[rt[j] - nd];
            for (const tid of grp) out.push(tid);
          }
          return out;
        });
        addCand(expanded, false);
        addCand(improveFast(expanded).routes, false);
      }
    }

    const effFar = (id) => {
      const t = targets[id - nd];
      return Math.max(0, Math.min(...depots.map((d) => dist2(t, d))) - rho);
    };
    let seed = 1;
    const rand = () => (seed = (seed * 48271) % 2147483647) / 2147483647;
    const nGreedy = activeIds.length <= 12 ? 3 : 2;
    for (let s = 0; s < nGreedy; s++) {
      const order = activeIds.slice();
      if (s === 0) order.sort((a, b) => effFar(b) - effFar(a));
      else {
        for (let i = order.length - 1; i > 0; i--) {
          const j = Math.floor(rand() * (i + 1));
          [order[i], order[j]] = [order[j], order[i]];
        }
      }
      addCand(improveFast(constructFast(order).routes).routes, false);
    }

    // Rank candidates and evaluate the top set with full DP + continuous LIO.
    const allCands = Array.from(candMap.values());
    allCands.sort((a, b) => (a.priority === b.priority ? a.score - b.score : (a.priority ? -1 : 1)));
    const keep = allCands.slice(0, activeIds.length <= 14 ? 3 : 2);

    const fullCache = new Map();
    let fullEvals = 0;
    const fullOpt = (route) => {
      if (route.length < 2) return { configs: [], length: 0 };
      const key = route.join();
      let res = fullCache.get(key);
      if (!res) {
        fullEvals++;
        res = optimizeSingleTour(depots, targets, nd, route, r, rho, false);
        fullCache.set(key, res);
      }
      return res;
    };

    const evalPartition = (routes) => {
      const res = routes.map(fullOpt);
      const tours = res.map((x) => x.configs);
      const lengths = res.map((x) => x.length);
      return { routes: routes.map((rt) => rt.slice()), tours, lengths, score: scoreObjective(lengths, objective) };
    };

    let bestSol = null;
    for (const c of keep) {
      const sol = evalPartition(c.routes);
      if (!bestSol || sol.score < bestSol.score - 1e-12) bestSol = sol;
    }

    // Targeted exact cross-vehicle polish (relocate, swap, 2-opt) with bounded budget.
    const maxFullEvals = fullEvals + (activeIds.length <= 12 ? 22 : 14);
    for (let pass = 0; pass < 3 && fullEvals < maxFullEvals; pass++) {
      let accepted = false;
      const routes = bestSol.routes, lengths = bestSol.lengths;
      const scoredMoves = [];

      if (objective === 'max') {
        let vMax = 0;
        for (let v = 1; v < vehicles; v++) if (lengths[v] > lengths[vMax]) vMax = v;
        const rtA = routes[vMax];
        for (let i = 1; i < rtA.length; i++) {
          const t = rtA[i], rest = rtA.filter((_, j) => j !== i);
          // Intra-route relocate & 2-opt on bottleneck vehicle
          for (let k = 1; k <= rest.length; k++) {
            if (k !== i) {
              const candA = insert(rest, k, t);
              const L = lengths.slice(); L[vMax] = fastLen(candA);
              scoredMoves.push({ move: [[vMax, candA]], est: scoreObjective(L, objective) });
            }
          }
          for (let j = i + 1; j < rtA.length; j++) {
            const candA = rtA.slice(0, i).concat(rtA.slice(i, j + 1).reverse(), rtA.slice(j + 1));
            const L = lengths.slice(); L[vMax] = fastLen(candA);
            scoredMoves.push({ move: [[vMax, candA]], est: scoreObjective(L, objective) });
          }
          // Relocate from bottleneck vehicle to another vehicle
          for (let b = 0; b < vehicles; b++) {
            if (b === vMax) continue;
            for (let k = 1; k <= routes[b].length; k++) {
              const candB = insert(routes[b], k, t);
              const fB = fastLen(candB);
              if (fB > lengths[vMax] * 1.12) continue;
              const L = lengths.slice(); L[vMax] = fastLen(rest); L[b] = fB;
              scoredMoves.push({ move: [[vMax, rest], [b, candB]], est: scoreObjective(L, objective) });
            }
            // Swap with another vehicle
            for (let j = 1; j < routes[b].length; j++) {
              const candA = rtA.slice(), candB = routes[b].slice();
              candA[i] = routes[b][j];
              candB[j] = t;
              const L = lengths.slice(); L[vMax] = fastLen(candA); L[b] = fastLen(candB);
              scoredMoves.push({ move: [[vMax, candA], [b, candB]], est: scoreObjective(L, objective) });
            }
          }
        }
      } else {
        for (const move of moves(routes)) {
          const L = lengths.slice();
          for (const [v, rt] of move) L[v] = fastLen(rt);
          scoredMoves.push({ move, est: scoreObjective(L, objective) });
        }
      }

      scoredMoves.sort((a, b) => a.est - b.est);
      const tryLimit = Math.min(scoredMoves.length, 6);
      for (let m = 0; m < tryLimit && fullEvals < maxFullEvals; m++) {
        const { move } = scoredMoves[m];
        const newRoutes = routes.slice();
        const newTours = bestSol.tours.slice();
        const newLengths = lengths.slice();
        for (const [v, rt] of move) {
          const res = fullOpt(rt);
          newRoutes[v] = rt;
          newTours[v] = res.configs;
          newLengths[v] = res.length;
        }
        const s = scoreObjective(newLengths, objective);
        if (s < bestSol.score - 1e-9) {
          bestSol = { routes: newRoutes, tours: newTours, lengths: newLengths, score: s };
          accepted = true;
          break;
        }
      }
      if (!accepted) break;
    }

    return attachCovered(bestSol.routes, bestSol.tours, bestSol.lengths);
  }

  // Fast pose re-optimization for fixed routes while dragging in neighborhood mode.
  function reheadingNeighborhoods(depot, targets, routes, r, rho) {
    const depots = Array.isArray(depot) ? depot : [depot];
    const nd = depots.length, nt = targets.length;
    if (!(rho > 0)) {
      const base = reheading(depots, targets, routes, r);
      return { ...base, makespan: base.longest, rho: 0, visitPoses: buildVisitPoses(nd, nt, base.routes, base.tours) };
    }
    const outRoutes = [], outTours = [];
    for (let v = 0; v < routes.length; v++) {
      const rt = routes[v];
      const dIdx = rt[0], d0 = depots[dIdx];
      const cov = [], act = [];
      for (let j = 1; j < rt.length; j++) {
        const id = rt[j];
        if (dist2(targets[id - nd], d0) <= rho * (1 - 1e-12)) cov.push(id);
        else act.push(id);
      }
      const actRoute = [dIdx].concat(act);
      const res = optimizeSingleTour(depots, targets, nd, actRoute, r, rho, true);
      const clean = sanitizeTourCusps(res.configs, r, targets, nd, actRoute, rho);
      if (!cov.length) {
        outRoutes.push(actRoute);
        outTours.push(clean);
      } else {
        outRoutes.push([dIdx].concat(cov, act));
        if (!clean.length) {
          const q0 = { x: d0.x, y: d0.y, th: 0 };
          outTours.push(Array.from({ length: 1 + cov.length }, () => ({ ...q0 })));
        } else {
          const q0 = clean[0];
          outTours.push([q0].concat(cov.map(() => ({ x: q0.x, y: q0.y, th: q0.th })), clean.slice(1)));
        }
      }
    }
    const lengths = outTours.map((tr) => exactTourLength(tr, r));
    const total = lengths.reduce((a, b) => a + b, 0);
    const longest = lengths.length ? Math.max(...lengths) : 0;
    return {
      routes: outRoutes,
      tours: outTours,
      lengths,
      total,
      longest,
      makespan: longest,
      rho,
      visitPoses: buildVisitPoses(nd, nt, outRoutes, outTours),
    };
  }

  // ------------------------------------------------------------------
  // Fuel-constrained Dubins routing with refueling depots (FCURP),
  // following K. Sundar and S. Rathinam, IEEE TASE, vol. 11, no. 1,
  // pp. 287-294, Jan. 2014 (doi:10.1109/tase.2013.2279544).
  // ------------------------------------------------------------------
  function buildRefuelContext(depots, targets, r, fuelCap) {
    const nd = depots.length, nt = targets.length;
    const M = nd * K;
    const sets = DubinsTSP.samples(depots.concat(targets), K);
    const nAll = sets.length;
    const tabCache = new Map();
    const table = (i, j) => {
      const key = i * nAll + j;
      let d = tabCache.get(key);
      if (!d) {
        const A = sets[i], B = sets[j];
        const nA = A.length, nB = B.length;
        d = new Float64Array(nA * nB);
        for (let a = 0; a < nA; a++) {
          const off = a * nB;
          for (let b = 0; b < nB; b++) d[off + b] = dubinsLen(A[a], B[b], r);
        }
        tabCache.set(key, d);
      }
      return d;
    };

    // All-pairs shortest fuel-feasible depot-to-depot paths over depot poses.
    // Only distinct depots have direct transitions so routes never self-loop.
    const depotDist = new Float64Array(M * M);
    const depotNext = new Int32Array(M * M);
    depotDist.fill(Infinity);
    depotNext.fill(-1);
    for (let u = 0; u < M; u++) depotDist[u * M + u] = 0;
    for (let d1 = 0; d1 < nd; d1++) {
      for (let d2 = 0; d2 < nd; d2++) {
        if (d1 === d2) continue;
        const mat = table(d1, d2);
        for (let h1 = 0; h1 < K; h1++) {
          const u = d1 * K + h1;
          for (let h2 = 0; h2 < K; h2++) {
            const c = mat[h1 * K + h2];
            if (c <= fuelCap) {
              const v = d2 * K + h2;
              depotDist[u * M + v] = c;
              depotNext[u * M + v] = v;
            }
          }
        }
      }
    }
    for (let k = 0; k < M; k++) {
      const kOff = k * M;
      for (let i = 0; i < M; i++) {
        const dik = depotDist[i * M + k];
        if (dik === Infinity) continue;
        const iOff = i * M;
        for (let j = 0; j < M; j++) {
          const v = dik + depotDist[kOff + j];
          if (v < depotDist[iOff + j] - 1e-12) {
            depotDist[iOff + j] = v;
            depotNext[iOff + j] = depotNext[iOff + k];
          }
        }
      }
    }

    const minFromDepot = new Float64Array(nt);
    const minToDepot = new Float64Array(nt);
    const minFromSpecDepot = new Float64Array(nt * nd);
    const minToSpecDepot = new Float64Array(nt * nd);
    minFromDepot.fill(Infinity);
    minToDepot.fill(Infinity);
    for (let t = 0; t < nt; t++) {
      const tid = nd + t;
      for (let d = 0; d < nd; d++) {
        const mIn = table(d, tid), mOut = table(tid, d);
        let bIn = Infinity, bOut = Infinity;
        for (let idx = 0; idx < K * K; idx++) {
          if (mIn[idx] < bIn) bIn = mIn[idx];
          if (mOut[idx] < bOut) bOut = mOut[idx];
        }
        minFromSpecDepot[t * nd + d] = bIn;
        minToSpecDepot[t * nd + d] = bOut;
        if (bIn < minFromDepot[t]) minFromDepot[t] = bIn;
        if (bOut < minToDepot[t]) minToDepot[t] = bOut;
      }
    }

    const minTT = new Float64Array(nt * nt);
    for (let a = 0; a < nt; a++) {
      for (let b = 0; b < nt; b++) {
        if (a === b) { minTT[a * nt + b] = 0; continue; }
        const mat = table(nd + a, nd + b);
        let best = Infinity;
        for (let idx = 0; idx < K * K; idx++) if (mat[idx] < best) best = mat[idx];
        minTT[a * nt + b] = best;
      }
    }

    // Sundar & Rathinam (2014) Eq. (1) shortest feasible target-to-target metric l_xy.
    const toDepPose = new Float64Array(nt * M);
    const fromDepPose = new Float64Array(M * nt);
    toDepPose.fill(Infinity);
    fromDepPose.fill(Infinity);
    for (let t = 0; t < nt; t++) {
      const tid = nd + t;
      const maxExit = fuelCap - minFromDepot[t];
      const maxEnter = fuelCap - minToDepot[t];
      for (let d = 0; d < nd; d++) {
        const mOut = table(tid, d), mIn = table(d, tid);
        for (let hd = 0; hd < K; hd++) {
          let bestOut = Infinity, bestIn = Infinity;
          for (let ht = 0; ht < K; ht++) {
            const co = mOut[ht * K + hd];
            if (co < bestOut) bestOut = co;
            const ci = mIn[hd * K + ht];
            if (ci < bestIn) bestIn = ci;
          }
          const u = d * K + hd;
          if (bestOut <= maxExit + 1e-12) toDepPose[t * M + u] = bestOut;
          if (bestIn <= maxEnter + 1e-12) fromDepPose[u * nt + t] = bestIn;
        }
      }
    }
    const xToDep = new Float64Array(nt * M);
    xToDep.fill(Infinity);
    for (let x = 0; x < nt; x++) {
      const xOff = x * M;
      for (let u = 0; u < M; u++) {
        const c1 = toDepPose[xOff + u];
        if (c1 === Infinity) continue;
        const uOff = u * M;
        for (let v = 0; v < M; v++) {
          const c = c1 + depotDist[uOff + v];
          if (c < xToDep[xOff + v]) xToDep[xOff + v] = c;
        }
      }
    }
    const lxy = new Float64Array(nt * nt);
    for (let x = 0; x < nt; x++) {
      for (let y = 0; y < nt; y++) {
        if (x === y) { lxy[x * nt + y] = 0; continue; }
        const dxy = minTT[x * nt + y];
        if (minFromDepot[x] + dxy + minToDepot[y] <= fuelCap) {
          lxy[x * nt + y] = dxy;
        } else {
          let best = Infinity;
          const xOff = x * M;
          for (let v = 0; v < M; v++) {
            const c = xToDep[xOff + v] + fromDepPose[v * nt + y];
            if (c < best) best = c;
          }
          lxy[x * nt + y] = best;
        }
      }
    }

    function reconstructDepotPath(u, v) {
      if (u === v) return [];
      const out = [];
      let cur = u, guard = 0;
      while (cur !== v && guard <= M) {
        const nxt = depotNext[cur * M + v];
        if (nxt < 0) return null;
        out.push(nxt);
        cur = nxt;
        guard++;
      }
      return cur === v ? out : null;
    }

    // Minimum fuel required for target t to be visited from any depot and return to any depot.
    function minTargetRoundTrip(t) {
      const tid = nd + t;
      let best = Infinity;
      for (let d1 = 0; d1 < nd; d1++) {
        const mIn = table(d1, tid);
        for (let d2 = 0; d2 < nd; d2++) {
          const mOut = table(tid, d2);
          for (let ht = 0; ht < K; ht++) {
            let bIn = Infinity, bOut = Infinity;
            for (let h1 = 0; h1 < K; h1++) if (mIn[h1 * K + ht] < bIn) bIn = mIn[h1 * K + ht];
            for (let h2 = 0; h2 < K; h2++) if (mOut[ht * K + h2] < bOut) bOut = mOut[ht * K + h2];
            if (bIn + bOut < best) best = bIn + bOut;
          }
        }
      }
      return best;
    }

    // Reconstruct optimal internal target headings along one feasible strand u -> tSeq[i..j-1] -> w.
    function traceStrandHeadings(u, tSeq, i, j, w) {
      const len = j - i;
      const du = Math.floor(u / K), hu = u % K;
      const dw = Math.floor(w / K), hw = w % K;
      const dp = new Float64Array(len * K);
      const back = new Int32Array(len * K);
      const m0 = table(du, tSeq[i]);
      for (let h = 0; h < K; h++) dp[h] = m0[hu * K + h];
      for (let k = 1; k < len; k++) {
        const mat = table(tSeq[i + k - 1], tSeq[i + k]);
        const prevOff = (k - 1) * K, curOff = k * K;
        for (let h2 = 0; h2 < K; h2++) {
          let best = Infinity, bestH = 0;
          for (let h1 = 0; h1 < K; h1++) {
            const c = dp[prevOff + h1] + mat[h1 * K + h2];
            if (c < best) { best = c; bestH = h1; }
          }
          dp[curOff + h2] = best;
          back[curOff + h2] = bestH;
        }
      }
      const mEnd = table(tSeq[j - 1], dw);
      let bestEnd = Infinity, endH = 0;
      const lastOff = (len - 1) * K;
      for (let h = 0; h < K; h++) {
        const c = dp[lastOff + h] + mEnd[h * K + hw];
        if (c < bestEnd) { bestEnd = c; endH = h; }
      }
      const heads = new Int32Array(len);
      for (let k = len - 1, cur = endH; k >= 0; k--) {
        heads[k] = cur;
        if (k > 0) cur = back[k * K + cur];
      }
      return heads;
    }

    return {
      depots, targets, nd, nt, r, fuelCap, M, sets, table,
      depotDist, depotNext, reconstructDepotPath,
      minFromDepot, minToDepot, minFromSpecDepot, minToSpecDepot, minTT, lxy,
      minTargetRoundTrip, traceStrandHeadings,
      cache: new Map(),
      evalCount: 0,
    };
  }

  // Exact per-vehicle refueling depot insertion and discrete heading DP for a
  // fixed target sequence tSeq starting and ending at homeDepot.
  function optimizeVehicleRefuel(ctx, homeDepot, tSeq, needTrace = false) {
    const p = tSeq.length;
    if (p === 0) {
      return {
        feasible: true,
        length: 0,
        route: [homeDepot],
        configs: [],
        refuelStops: 0,
        strands: [],
        legs: [],
        minFuelMargin: ctx.fuelCap,
      };
    }
    const cacheKey = homeDepot + ':' + tSeq.join(',');
    if (!needTrace) {
      const hit = ctx.cache.get(cacheKey);
      if (hit) return hit;
    }
    ctx.evalCount++;

    const { nd, nt, M, table, depotDist, fuelCap, minToDepot, minToSpecDepot, minTT } = ctx;

    // Precompute all feasible strand transitions (u, w, cost) for 0 <= i < j <= p.
    // Stored as flat parallel arrays per (i, j) for minimal allocation.
    const edgeU = Array.from({ length: p }, () => new Array(p + 1));
    const edgeW = Array.from({ length: p }, () => new Array(p + 1));
    const edgeC = Array.from({ length: p }, () => new Array(p + 1));

    let cur = new Float64Array(M * K);
    let next = new Float64Array(M * K);
    const uMin = new Float64Array(M);

    for (let i = 0; i < p; i++) {
      const tFirst = tSeq[i];
      for (let d = 0; d < nd; d++) {
        const mat = table(d, tFirst);
        for (let hu = 0; hu < K; hu++) {
          const u = d * K + hu;
          const uOff = u * K;
          let rMin = Infinity;
          for (let h = 0; h < K; h++) {
            const c = mat[hu * K + h];
            cur[uOff + h] = c;
            if (c < rMin) rMin = c;
          }
          uMin[u] = rMin;
        }
      }

      for (let j = i + 1; j <= p; j++) {
        const tLast = tSeq[j - 1];
        const tLastIdx = tLast - nd;
        const minExAll = minToDepot[tLastIdx];
        const us = [], ws = [], cs = [];

        for (let u = 0; u < M; u++) {
          if (uMin[u] + minExAll > fuelCap + 1e-12) continue;
          const uOff = u * K;
          for (let dw = 0; dw < nd; dw++) {
            if (uMin[u] + minToSpecDepot[tLastIdx * nd + dw] > fuelCap + 1e-12) continue;
            const exMat = table(tLast, dw);
            for (let hw = 0; hw < K; hw++) {
              let best = Infinity;
              for (let h = 0; h < K; h++) {
                const c = cur[uOff + h] + exMat[h * K + hw];
                if (c < best) best = c;
              }
              if (best <= fuelCap) {
                us.push(u);
                ws.push(dw * K + hw);
                cs.push(best);
              }
            }
          }
        }

        if (us.length) {
          edgeU[i][j] = us;
          edgeW[i][j] = ws;
          edgeC[i][j] = cs;
        }

        if (j < p) {
          const tNext = tSeq[j];
          const tNextIdx = tNext - nd;
          const minStep = minTT[tLastIdx * nt + tNextIdx] + minToDepot[tNextIdx];
          const ttMat = table(tLast, tNext);
          let anyAlive = false;
          for (let u = 0; u < M; u++) {
            if (uMin[u] + minStep > fuelCap + 1e-12) { uMin[u] = Infinity; continue; }
            const uOff = u * K;
            let rMin = Infinity;
            for (let h2 = 0; h2 < K; h2++) {
              let best = Infinity;
              for (let h1 = 0; h1 < K; h1++) {
                const c = cur[uOff + h1] + ttMat[h1 * K + h2];
                if (c < best) best = c;
              }
              next[uOff + h2] = best;
              if (best < rMin) rMin = best;
            }
            uMin[u] = rMin;
            if (rMin <= fuelCap) anyAlive = true;
          }
          const tmp = cur; cur = next; next = tmp;
          if (!anyAlive) break;
        }
      }
    }

    // Outer DP over layers i = 0..p for each starting heading h0 at homeDepot.
    const dpArr = new Float64Array((p + 1) * M);
    const dpDep = new Float64Array((p + 1) * M);
    let parI = null, parU = null, parHop = null;
    if (needTrace) {
      parI = new Int32Array((p + 1) * M);
      parU = new Int32Array((p + 1) * M);
      parHop = new Int32Array((p + 1) * M);
    }

    let bestLen = Infinity, bestH0 = -1;
    let bestParI = null, bestParU = null, bestParHop = null;

    for (let h0 = 0; h0 < K; h0++) {
      const s0 = homeDepot * K + h0;
      dpArr.fill(Infinity);
      dpDep.fill(Infinity);
      if (needTrace) { parI.fill(-1); parU.fill(-1); parHop.fill(-1); }
      dpArr[s0] = 0;

      for (let i = 0; i <= p; i++) {
        const iOff = i * M;
        // Relax depot-to-depot hops within layer i: dpDep[i][u] = min_w (dpArr[i][w] + depotDist[w][u]).
        for (let w = 0; w < M; w++) {
          const baseC = dpArr[iOff + w];
          if (baseC >= bestLen) continue;
          const wOff = w * M;
          for (let u = 0; u < M; u++) {
            const c = baseC + depotDist[wOff + u];
            if (c < dpDep[iOff + u] - 1e-12) {
              dpDep[iOff + u] = c;
              if (needTrace) parHop[iOff + u] = w;
            }
          }
        }
        if (i === p) break;

        // Expand feasible strands i -> j.
        for (let j = i + 1; j <= p; j++) {
          const us = edgeU[i][j];
          if (!us) continue;
          const ws = edgeW[i][j], cs = edgeC[i][j];
          const jOff = j * M;
          for (let e = 0; e < us.length; e++) {
            const u = us[e];
            const depC = dpDep[iOff + u];
            if (depC >= bestLen) continue;
            const c = depC + cs[e];
            const w = ws[e];
            if (c < dpArr[jOff + w] - 1e-12) {
              dpArr[jOff + w] = c;
              if (needTrace) { parI[jOff + w] = i; parU[jOff + w] = u; }
            }
          }
        }
      }

      const tourLen = dpDep[p * M + s0];
      if (tourLen < bestLen - 1e-12) {
        bestLen = tourLen;
        bestH0 = h0;
        if (needTrace) {
          bestParI = parI.slice();
          bestParU = parU.slice();
          bestParHop = parHop.slice();
        }
      }
    }

    if (bestH0 < 0 || !Number.isFinite(bestLen)) {
      const fail = { feasible: false, length: Infinity };
      ctx.cache.set(cacheKey, fail);
      return fail;
    }

    if (!needTrace) {
      const quickRes = { feasible: true, length: bestLen };
      ctx.cache.set(cacheKey, quickRes);
      return quickRes;
    }

    // Reconstruct chronological segments from (0, s0) to (p, s0).
    const s0 = homeDepot * K + bestH0;
    const chunks = [];
    let curI = p, curW = bestParHop[p * M + s0];
    if (curW !== s0) chunks.push({ kind: 'hop', from: curW, to: s0 });
    while (curI > 0) {
      const idx = curI * M + curW;
      const prevI = bestParI[idx], u = bestParU[idx];
      chunks.push({ kind: 'strand', i: prevI, j: curI, u, w: curW });
      const prevW = bestParHop[prevI * M + u];
      if (prevW !== u) chunks.push({ kind: 'hop', from: prevW, to: u });
      curI = prevI;
      curW = prevW;
    }
    chunks.reverse();

    const route = [homeDepot];
    const configs = [{ ...ctx.sets[homeDepot][bestH0] }];
    for (const ch of chunks) {
      if (ch.kind === 'hop') {
        const hops = ctx.reconstructDepotPath(ch.from, ch.to);
        if (!hops) return { feasible: false, length: Infinity };
        for (const pose of hops) {
          const d = Math.floor(pose / K), h = pose % K;
          route.push(d);
          configs.push({ ...ctx.sets[d][h] });
        }
      } else {
        const heads = ctx.traceStrandHeadings(ch.u, tSeq, ch.i, ch.j, ch.w);
        for (let k = ch.i; k < ch.j; k++) {
          const tid = tSeq[k];
          route.push(tid);
          configs.push({ ...ctx.sets[tid][heads[k - ch.i]] });
        }
        const dw = Math.floor(ch.w / K), hw = ch.w % K;
        route.push(dw);
        configs.push({ ...ctx.sets[dw][hw] });
      }
    }
    // Pop closing s0 because the route is cyclic (last -> route[0]).
    route.pop();
    configs.pop();

    // Continuous fuel-feasible heading polish along all strands of the reconstructed route.
    if (route.length >= 2) {
      const Lr = route.length;
      const strandOk = () => {
        let s = 0;
        for (let i = 0; i < Lr; i++) {
          s += dubinsLen(configs[i], configs[(i + 1) % Lr], ctx.r);
          if (route[(i + 1) % Lr] < nd) {
            if (s > fuelCap + 1e-9) return false;
            s = 0;
          }
        }
        return true;
      };
      // First pass: global 16-angle + chord/bisector scan per node to escape any K=8 loop cliff
      for (let sw0 = 0; sw0 < 2; sw0++) {
        let imp0 = false;
        for (let i = 0; i < Lr; i++) {
          const prev = configs[(i + Lr - 1) % Lr], next = configs[(i + 1) % Lr];
          const oldTh = configs[i].th;
          let bt = oldTh, bc = dubinsLen(prev, configs[i], ctx.r) + dubinsLen(configs[i], next, ctx.r);
          const tries = [meanAngleAt(prev, configs[i], next)];
          if (dist2(prev, configs[i]) > 1e-9) tries.push(Math.atan2(configs[i].y - prev.y, configs[i].x - prev.x));
          if (dist2(configs[i], next) > 1e-9) tries.push(Math.atan2(next.y - configs[i].y, next.x - configs[i].x));
          for (let h = 0; h < 16; h++) tries.push((TAU * h) / 16);
          for (let ti = 0; ti < tries.length; ti++) {
            configs[i].th = wrapAngle(tries[ti]);
            const c = dubinsLen(prev, configs[i], ctx.r) + dubinsLen(configs[i], next, ctx.r);
            if (c < bc - 1e-11 && strandOk()) { bc = c; bt = configs[i].th; imp0 = true; }
          }
          configs[i].th = bt;
        }
        if (!imp0) break;
      }
      // Fine continuous golden-section coordinate descent
      for (let sw = 0; sw < 5; sw++) {
        let imp = false;
        const hs = (Math.PI / 8) * Math.pow(0.42, sw);
        for (let i = 0; i < Lr; i++) {
          const prev = configs[(i + Lr - 1) % Lr], next = configs[(i + 1) % Lr];
          const oldTh = configs[i].th;
          let bt = oldTh, bc = dubinsLen(prev, configs[i], ctx.r) + dubinsLen(configs[i], next, ctx.r);
          let lo = oldTh - hs, hi = oldTh + hs;
          for (let it = 0; it < 12; it++) {
            const m1 = lo + 0.381966 * (hi - lo), m2 = hi - 0.381966 * (hi - lo);
            configs[i].th = m1;
            const f1 = strandOk() ? dubinsLen(prev, configs[i], ctx.r) + dubinsLen(configs[i], next, ctx.r) : 1e9;
            configs[i].th = m2;
            const f2 = strandOk() ? dubinsLen(prev, configs[i], ctx.r) + dubinsLen(configs[i], next, ctx.r) : 1e9;
            if (f1 < bc - 1e-11) { bc = f1; bt = m1; imp = true; }
            if (f2 < bc - 1e-11) { bc = f2; bt = m2; imp = true; }
            if (f1 < f2) hi = m2; else lo = m1;
          }
          configs[i].th = wrapAngle(bt);
        }
        if (!imp) break;
      }
    }

    // Compute exact per-leg and per-strand fuel telemetry.
    const L = route.length;
    const legs = [];
    const strands = [];
    let fuel = fuelCap;
    let totalLen = 0;
    let minFuelMargin = fuelCap;
    let strandStartDepot = route[0];
    let strandLen = 0;
    let refuelStops = 0;
    for (let idx = 1; idx < L; idx++) if (route[idx] < nd) refuelStops++;

    for (let idx = 0; idx < L; idx++) {
      const nxt = (idx + 1) % L;
      const a = route[idx], b = route[nxt];
      const legLen = DubinsTSP.path(configs[idx], configs[nxt], ctx.r).length;
      const startFuel = fuel;
      const endFuel = fuel - legLen;
      const isRefuelLeg = (a < nd && idx !== 0) || (b < nd && nxt !== 0) || (a < nd && b < nd);
      legs.push({ from: a, to: b, length: legLen, startFuel, endFuel, isRefuelLeg });
      totalLen += legLen;
      strandLen += legLen;
      if (endFuel < minFuelMargin) minFuelMargin = endFuel;
      if (b < nd) {
        strands.push({
          startDepot: strandStartDepot,
          endDepot: b,
          length: strandLen,
          fuelRemaining: endFuel,
        });
        fuel = fuelCap;
        strandStartDepot = b;
        strandLen = 0;
      } else {
        fuel = endFuel;
      }
    }

    const fullRes = {
      feasible: minFuelMargin >= -1e-9,
      length: totalLen,
      route,
      configs,
      refuelStops,
      strands,
      legs,
      minFuelMargin,
    };
    ctx.cache.set(cacheKey, { feasible: fullRes.feasible, length: fullRes.length });
    return fullRes;
  }

  // Fuel-constrained multi-vehicle (and single-vehicle) Dubins routing solver.
  function solveRefueling(depots, targets, vehicles, r, fuelCap, opts = {}) {
    const nd = depots.length, nt = targets.length;
    const objective = opts.objective || 'max';
    const starts = opts.starts !== undefined ? opts.starts : 6;
    const extra = opts.extra || [];
    const home = Array.from({ length: vehicles }, (_, k) => k % nd);
    const base = opts.baseline || solve(depots, targets, vehicles, r, objective, starts, []);

    if (nt === 0) {
      const routes = home.map((d) => [d]);
      const tours = routes.map(() => []);
      const lengths = routes.map(() => 0);
      return {
        feasible: true,
        infeasibleTargets: [],
        minFuelNeeded: 0,
        fuelCap,
        routes,
        tours,
        lengths,
        total: 0,
        longest: 0,
        refuelStops: 0,
        minFuelMargin: fuelCap,
        perVehicle: home.map((d) => ({ homeDepot: d, targets: 0, refuelStops: 0, strands: [], legs: [], minFuelMargin: fuelCap })),
        targetOrders: home.map(() => []),
        baseline: base,
      };
    }

    const ctx = buildRefuelContext(depots, targets, r, fuelCap);

    // Check individual target reachability from at least one active vehicle.
    const infeasibleTargets = [];
    let minFuelNeeded = 0;
    const targetReachableBy = Array.from({ length: nt }, () => []);
    for (let t = 0; t < nt; t++) {
      const tid = nd + t;
      let anyV = false;
      for (let v = 0; v < vehicles; v++) {
        const res = optimizeVehicleRefuel(ctx, home[v], [tid], false);
        if (res.feasible) {
          anyV = true;
          targetReachableBy[t].push(v);
        }
      }
      if (!anyV) {
        infeasibleTargets.push(t);
        const lb = ctx.minTargetRoundTrip(t);
        if (lb > minFuelNeeded) minFuelNeeded = lb;
      }
    }

    if (infeasibleTargets.length > 0) {
      // Also account for depot-bridge distance if depots are disconnected from home depots.
      if (minFuelNeeded <= fuelCap) minFuelNeeded = fuelCap + 0.5;
      const routes = home.map((d) => [d]);
      const tours = routes.map(() => []);
      const lengths = routes.map(() => 0);
      return {
        feasible: false,
        infeasibleTargets,
        minFuelNeeded,
        fuelCap,
        routes,
        tours,
        lengths,
        total: 0,
        longest: 0,
        refuelStops: 0,
        minFuelMargin: 0,
        perVehicle: home.map((d) => ({ homeDepot: d, targets: 0, refuelStops: 0, strands: [], legs: [], minFuelMargin: 0 })),
        targetOrders: home.map(() => []),
        baseline: base,
      };
    }

    // Fast Sundar & Rathinam surrogate length for a vehicle's target order using l_xy.
    const surrLen = (v, tSeq) => {
      const p = tSeq.length;
      if (p === 0) return 0;
      const hd = home[v];
      let s = ctx.minFromSpecDepot[(tSeq[0] - nd) * nd + hd];
      for (let i = 0; i < p - 1; i++) {
        const c = ctx.lxy[(tSeq[i] - nd) * nt + (tSeq[i + 1] - nd)];
        if (!Number.isFinite(c)) return Infinity;
        s += c;
      }
      s += ctx.minToSpecDepot[(tSeq[p - 1] - nd) * nd + hd];
      return s;
    };

    const evalExactOrders = (orders) => {
      const lengths = new Array(vehicles);
      for (let v = 0; v < vehicles; v++) {
        const res = optimizeVehicleRefuel(ctx, home[v], orders[v], false);
        if (!res.feasible) return null;
        lengths[v] = res.length;
      }
      return { orders: orders.map((o) => o.slice()), lengths, score: scoreObjective(lengths, objective) };
    };

    // Fast surrogate local search (2-opt, relocate, cross-vehicle moves).
    const improveSurrogate = (startOrders) => {
      let orders = startOrders.map((o) => o.slice());
      let lengths = orders.map((o, v) => surrLen(v, o));
      let cur = scoreObjective(lengths, objective);
      if (!Number.isFinite(cur)) return orders;
      let changed = true, passes = 0;
      while (changed && passes < 16) {
        changed = false;
        passes++;
        outer:
        for (let a = 0; a < vehicles; a++) {
          const oa = orders[a];
          // Intra-vehicle 2-opt
          for (let i = 0; i < oa.length; i++) {
            for (let j = i + 1; j < oa.length; j++) {
              const cand = oa.slice(0, i).concat(oa.slice(i, j + 1).reverse(), oa.slice(j + 1));
              const la = surrLen(a, cand);
              const L = lengths.slice(); L[a] = la;
              const s = scoreObjective(L, objective);
              if (s < cur - 1e-9) { orders[a] = cand; lengths = L; cur = s; changed = true; break outer; }
            }
          }
          // Relocate within or across vehicles
          for (let i = 0; i < oa.length; i++) {
            const t = oa[i];
            const rest = oa.slice(0, i).concat(oa.slice(i + 1));
            for (let b = 0; b < vehicles; b++) {
              const into = a === b ? rest : orders[b];
              for (let k = 0; k <= into.length; k++) {
                if (a === b && k === i) continue;
                const candB = into.slice(0, k).concat(t, into.slice(k));
                const L = lengths.slice();
                if (a === b) L[a] = surrLen(a, candB);
                else { L[a] = surrLen(a, rest); L[b] = surrLen(b, candB); }
                const s = scoreObjective(L, objective);
                if (s < cur - 1e-9) {
                  if (a === b) orders[a] = candB;
                  else { orders[a] = rest; orders[b] = candB; }
                  lengths = L; cur = s; changed = true; break outer;
                }
              }
            }
            // Cross-vehicle swap
            for (let b = a + 1; b < vehicles; b++) {
              for (let j = 0; j < orders[b].length; j++) {
                const candA = oa.slice(), candB = orders[b].slice();
                candA[i] = orders[b][j];
                candB[j] = t;
                const L = lengths.slice();
                L[a] = surrLen(a, candA);
                L[b] = surrLen(b, candB);
                const s = scoreObjective(L, objective);
                if (s < cur - 1e-9) {
                  orders[a] = candA; orders[b] = candB;
                  lengths = L; cur = s; changed = true; break outer;
                }
              }
            }
          }
        }
      }
      return orders;
    };

    const constructSurrogate = (targetIds) => {
      const orders = Array.from({ length: vehicles }, () => []);
      const lengths = new Array(vehicles).fill(0);
      for (const tid of targetIds) {
        let bestS = Infinity, pickV = -1, pickCand = null, pickL = 0;
        const allowed = targetReachableBy[tid - nd];
        for (const v of allowed) {
          const old = lengths[v];
          for (let k = 0; k <= orders[v].length; k++) {
            const cand = orders[v].slice(0, k).concat(tid, orders[v].slice(k));
            const lv = surrLen(v, cand);
            if (!Number.isFinite(lv)) continue;
            lengths[v] = lv;
            const s = scoreObjective(lengths, objective);
            if (s < bestS) { bestS = s; pickV = v; pickCand = cand; pickL = lv; }
          }
          lengths[v] = old;
        }
        if (pickV < 0) {
          pickV = allowed[0];
          pickCand = orders[pickV].concat(tid);
          pickL = surrLen(pickV, pickCand);
        }
        orders[pickV] = pickCand;
        lengths[pickV] = pickL;
      }
      return improveSurrogate(orders);
    };

    // Build diverse candidate target partitions.
    const candMap = new Map();
    const addCand = (orders) => {
      if (!orders || orders.length !== vehicles) return;
      const seen = new Set();
      for (let v = 0; v < vehicles; v++) {
        for (const id of orders[v]) {
          if (id < nd || id >= nd + nt || seen.has(id)) return;
          seen.add(id);
        }
      }
      if (seen.size !== nt) return;
      const key = orders.map((o) => o.join(',')).join('|');
      if (!candMap.has(key)) candMap.set(key, orders.map((o) => o.slice()));
    };

    // Seed 1: Unconstrained Dubins TSP partition.
    addCand(base.routes.map((rt) => rt.slice(1)));

    // Seed 2: Warm starts from extra.
    for (const ex of extra) addCand(ex);

    // Seed 3: Sundar & Rathinam l_xy surrogate constructions (farthest-first + seeded randoms).
    const allIds = targets.map((_, i) => nd + i);
    const farDist = (tid) => ctx.minFromDepot[tid - nd] + ctx.minToDepot[tid - nd];
    let seed = 7;
    const rand = () => (seed = (seed * 48271) % 2147483647) / 2147483647;
    for (let s = 0; s < 3; s++) {
      const ord = allIds.slice();
      if (s === 0) ord.sort((a, b) => farDist(b) - farDist(a));
      else {
        for (let i = ord.length - 1; i > 0; i--) {
          const j = Math.floor(rand() * (i + 1));
          [ord[i], ord[j]] = [ord[j], ord[i]];
        }
      }
      addCand(constructSurrogate(ord));
    }

    // Seed 4: Nearest-neighbor under l_xy for single vehicle.
    if (vehicles === 1) {
      const rem = new Set(allIds);
      const seq = [];
      let curT = -1;
      while (rem.size) {
        let pick = -1, bestC = Infinity;
        for (const tid of rem) {
          const c = curT < 0 ? ctx.minFromSpecDepot[(tid - nd) * nd + home[0]] : ctx.lxy[(curT - nd) * nt + (tid - nd)];
          if (c < bestC) { bestC = c; pick = tid; }
        }
        if (pick < 0) pick = rem.values().next().value;
        seq.push(pick);
        rem.delete(pick);
        curT = pick;
      }
      addCand(improveSurrogate([seq]));
    }

    // Seed 5: Direct exact greedy insertion for small/medium instances.
    if (nt <= 12) {
      const ord = allIds.slice().sort((a, b) => farDist(b) - farDist(a));
      const gOrders = Array.from({ length: vehicles }, () => []);
      const gLens = new Array(vehicles).fill(0);
      let ok = true;
      for (const tid of ord) {
        let bestS = Infinity, pickV = -1, pickCand = null, pickL = 0;
        for (const v of targetReachableBy[tid - nd]) {
          const old = gLens[v];
          for (let k = 0; k <= gOrders[v].length; k++) {
            const cand = gOrders[v].slice(0, k).concat(tid, gOrders[v].slice(k));
            const res = optimizeVehicleRefuel(ctx, home[v], cand, false);
            if (!res.feasible) continue;
            gLens[v] = res.length;
            const s = scoreObjective(gLens, objective);
            if (s < bestS) { bestS = s; pickV = v; pickCand = cand; pickL = res.length; }
          }
          gLens[v] = old;
        }
        if (pickV < 0) { ok = false; break; }
        gOrders[pickV] = pickCand;
        gLens[pickV] = pickL;
      }
      if (ok) addCand(gOrders);
    }

    // Guaranteed-feasible fallback partition: assign each target to its nearest reachable vehicle.
    {
      const fb = Array.from({ length: vehicles }, () => []);
      for (let t = 0; t < nt; t++) {
        let bestV = targetReachableBy[t][0], bestD = Infinity;
        for (const v of targetReachableBy[t]) {
          const d = dist2(targets[t], depots[home[v]]);
          if (d < bestD) { bestD = d; bestV = v; }
        }
        fb[bestV].push(nd + t);
      }
      addCand(fb);
    }

    // Evaluate all candidates with exact refueling DP and pick the best feasible solution.
    let bestSol = null;
    for (const orders of candMap.values()) {
      const ev = evalExactOrders(orders);
      if (ev && (!bestSol || ev.score < bestSol.score - 1e-12)) bestSol = ev;
    }

    if (!bestSol) {
      const routes = home.map((d) => [d]);
      const tours = routes.map(() => []);
      const lengths = routes.map(() => 0);
      return {
        feasible: false,
        infeasibleTargets: [],
        minFuelNeeded: fuelCap + 0.5,
        fuelCap,
        routes,
        tours,
        lengths,
        total: 0,
        longest: 0,
        refuelStops: 0,
        minFuelMargin: 0,
        perVehicle: home.map((d) => ({ homeDepot: d, targets: 0, refuelStops: 0, strands: [], legs: [], minFuelMargin: 0 })),
        targetOrders: home.map(() => []),
        baseline: base,
      };
    }

    // Exact refueling local search (Sundar & Rathinam Algorithm 1: 2-opt, relocate,
    // swap, cross-vehicle moves; exact DP implicitly performs optimal Depot Exchange).
    const evalBudget = ctx.evalCount + (nt <= 12 ? 260 : 120);
    const maxPasses = nt <= 12 ? 8 : 5;
    for (let pass = 0; pass < maxPasses && ctx.evalCount < evalBudget; pass++) {
      let accepted = false;
      const orders = bestSol.orders, lengths = bestSol.lengths;
      const cands = [];

      const activeVehicles = [];
      if (objective === 'max' && vehicles > 1) {
        let vMax = 0;
        for (let v = 1; v < vehicles; v++) if (lengths[v] > lengths[vMax]) vMax = v;
        activeVehicles.push(vMax);
        for (let v = 0; v < vehicles; v++) if (v !== vMax && orders[v].length > 1) activeVehicles.push(v);
      } else {
        for (let v = 0; v < vehicles; v++) activeVehicles.push(v);
      }

      for (const a of activeVehicles) {
        const oa = orders[a];
        // Intra-vehicle 2-opt
        for (let i = 0; i < oa.length; i++) {
          for (let j = i + 1; j < oa.length; j++) {
            const cand = oa.slice(0, i).concat(oa.slice(i, j + 1).reverse(), oa.slice(j + 1));
            const L = lengths.slice(); L[a] = surrLen(a, cand);
            cands.push({ move: [[a, cand]], est: scoreObjective(L, objective) });
          }
        }
        // Intra-vehicle 3-opt reconnections (Sundar & Rathinam 2014 Alg. 1 / Fig. 7)
        if (oa.length >= 4 && oa.length <= 14) {
          for (let i = 0; i < oa.length - 2; i++) {
            for (let j = i + 1; j < oa.length - 1; j++) {
              for (let k = j + 1; k < oa.length; k++) {
                const seg1 = oa.slice(0, i + 1);
                const seg2 = oa.slice(i + 1, j + 1);
                const seg3 = oa.slice(j + 1, k + 1);
                const seg4 = oa.slice(k + 1);
                const recons = [
                  seg1.concat(seg3, seg2, seg4),
                  seg1.concat(seg3.slice().reverse(), seg2, seg4),
                  seg1.concat(seg3, seg2.slice().reverse(), seg4),
                  seg1.concat(seg2.slice().reverse(), seg3.slice().reverse(), seg4),
                ];
                for (let ri = 0; ri < recons.length; ri++) {
                  const L = lengths.slice(); L[a] = surrLen(a, recons[ri]);
                  cands.push({ move: [[a, recons[ri]]], est: scoreObjective(L, objective) });
                }
              }
            }
          }
        }
        // Intra-vehicle & cross-vehicle relocate
        for (let i = 0; i < oa.length; i++) {
          const t = oa[i];
          const rest = oa.slice(0, i).concat(oa.slice(i + 1));
          const allowed = targetReachableBy[t - nd];
          for (const b of allowed) {
            const into = a === b ? rest : orders[b];
            for (let k = 0; k <= into.length; k++) {
              if (a === b && k === i) continue;
              const candB = into.slice(0, k).concat(t, into.slice(k));
              const L = lengths.slice();
              if (a === b) {
                L[a] = surrLen(a, candB);
                cands.push({ move: [[a, candB]], est: scoreObjective(L, objective) });
              } else {
                L[a] = surrLen(a, rest);
                L[b] = surrLen(b, candB);
                cands.push({ move: [[a, rest], [b, candB]], est: scoreObjective(L, objective) });
              }
            }
          }
          // Cross-vehicle swap
          for (let b = a + 1; b < vehicles; b++) {
            if (!allowed.includes(b)) continue;
            for (let j = 0; j < orders[b].length; j++) {
              const tb = orders[b][j];
              if (!targetReachableBy[tb - nd].includes(a)) continue;
              const candA = oa.slice(), candB = orders[b].slice();
              candA[i] = tb;
              candB[j] = t;
              const L = lengths.slice();
              L[a] = surrLen(a, candA);
              L[b] = surrLen(b, candB);
              cands.push({ move: [[a, candA], [b, candB]], est: scoreObjective(L, objective) });
            }
          }
        }
      }

      cands.sort((x, y) => x.est - y.est);
      const tryLimit = Math.min(cands.length, nt <= 12 ? 36 : 20);
      for (let m = 0; m < tryLimit && ctx.evalCount < evalBudget; m++) {
        const { move } = cands[m];
        const newOrders = orders.slice();
        const newLengths = lengths.slice();
        let feasibleMove = true;
        for (const [v, seq] of move) {
          const res = optimizeVehicleRefuel(ctx, home[v], seq, false);
          if (!res.feasible) { feasibleMove = false; break; }
          newOrders[v] = seq;
          newLengths[v] = res.length;
        }
        if (!feasibleMove) continue;
        const s = scoreObjective(newLengths, objective);
        if (s < bestSol.score - 1e-9) {
          bestSol = { orders: newOrders, lengths: newLengths, score: s };
          accepted = true;
          break;
        }
      }
      if (!accepted) break;
    }

    return finalizeRefuelSolution(ctx, home, bestSol.orders, base);
  }

  function finalizeRefuelSolution(ctx, home, targetOrders, base) {
    const vehicles = home.length;
    const routes = [], tours = [], lengths = [], perVehicle = [];
    let totalRefuelStops = 0;
    let minFuelMargin = ctx.fuelCap;
    let allFeasible = true;

    for (let v = 0; v < vehicles; v++) {
      const tr = optimizeVehicleRefuel(ctx, home[v], targetOrders[v], true);
      if (!tr.feasible) {
        allFeasible = false;
        routes.push([home[v]]);
        tours.push([]);
        lengths.push(0);
        perVehicle.push({ homeDepot: home[v], targets: 0, refuelStops: 0, strands: [], legs: [], minFuelMargin: 0 });
      } else {
        routes.push(tr.route);
        tours.push(tr.configs);
        lengths.push(tr.length);
        totalRefuelStops += tr.refuelStops;
        if (tr.configs.length && tr.minFuelMargin < minFuelMargin) minFuelMargin = tr.minFuelMargin;
        perVehicle.push({
          homeDepot: home[v],
          targets: targetOrders[v].length,
          refuelStops: tr.refuelStops,
          strands: tr.strands,
          legs: tr.legs,
          minFuelMargin: tr.minFuelMargin,
        });
      }
    }

    if (!allFeasible) {
      return {
        feasible: false,
        infeasibleTargets: [],
        minFuelNeeded: ctx.fuelCap + 0.5,
        fuelCap: ctx.fuelCap,
        routes: home.map((d) => [d]),
        tours: home.map(() => []),
        lengths: home.map(() => 0),
        total: 0,
        longest: 0,
        refuelStops: 0,
        minFuelMargin: 0,
        perVehicle: home.map((d) => ({ homeDepot: d, targets: 0, refuelStops: 0, strands: [], legs: [], minFuelMargin: 0 })),
        targetOrders: targetOrders.map((o) => o.slice()),
        baseline: base || null,
      };
    }

    const total = lengths.reduce((a, b) => a + b, 0);
    const longest = lengths.length ? Math.max(...lengths) : 0;
    return {
      feasible: true,
      infeasibleTargets: [],
      minFuelNeeded: 0,
      fuelCap: ctx.fuelCap,
      routes,
      tours,
      lengths,
      total,
      longest,
      refuelStops: totalRefuelStops,
      minFuelMargin: Math.max(0, minFuelMargin),
      perVehicle,
      targetOrders: targetOrders.map((o) => o.slice()),
      baseline: base || null,
    };
  }

  // Fast refueling-depot and heading re-optimization for fixed target orders while dragging.
  function reheadingRefueling(depots, targets, targetOrders, r, fuelCap) {
    const nd = depots.length;
    const home = Array.from({ length: targetOrders.length }, (_, k) => k % nd);
    const ctx = buildRefuelContext(depots, targets, r, fuelCap);
    return finalizeRefuelSolution(ctx, home, targetOrders, null);
  }

  return { solve, reheading, solveNeighborhoods, reheadingNeighborhoods, solveRefueling, reheadingRefueling };
})();
