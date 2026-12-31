// Single- and multi-robot line coverage with Dubins turning costs and smooth
// corner transitions. No DOM access. Needs dubins-core.js.
//
// Formulations based on:
// - S. Agarwal and S. Akella, "Line Coverage With Multiple Robots: Algorithms
//   and Experiments," IEEE Trans. Robotics, vol. 40, pp. 1664-1683, 2024.
// - S. Agarwal and S. Akella, "The single robot line coverage problem: Theory,
//   algorithms, and experiments," Networks, vol. 82, no. 4, pp. 479-505, 2023.
//
// Clean-room JavaScript implementation written from the papers for
// dubinspaths.com (not derived from the GPL-3.0 LineCoverage-library).

const LineCoverage = (() => {
  const TWO_PI = 2 * Math.PI;
  const EPS = 1e-9;

  function normAngle(a) {
    let x = ((a % TWO_PI) + TWO_PI) % TWO_PI;
    if (x > Math.PI) x -= TWO_PI;
    return x;
  }

  function angleDiff(a, b) {
    return Math.abs(normAngle(a - b));
  }

  // Exact 2D Dubins shortest path with zero-length handling for identical poses.
  function dubinsBetween(p0, p1, r) {
    const dist = Math.hypot(p1.x - p0.x, p1.y - p0.y);
    if (dist < EPS && angleDiff(p0.th, p1.th) < EPS) {
      return { word: 'S', length: 0, tpq: [0, 0, 0], zero: true };
    }
    return DubinsCore.shortestPath(p0, p1, r);
  }

  // Sample a Dubins path (or zero-length transition) into {x, y, th} points.
  function sampleDubins(p0, p1, path, r, step = 0.06) {
    if (!path || path.zero || path.length < EPS) {
      return [{ x: p0.x, y: p0.y, th: p0.th }];
    }
    const pts = DubinsCore.samplePath(p0, path.word, path.tpq, r, step);
    pts[pts.length - 1] = { x: p1.x, y: p1.y, th: p1.th };
    return pts;
  }

  // Compute transition between consecutive directed required arcs a1 -> a2.
  // When a1 and a2 share a corner vertex and deltaMax > 0, test the inscribed
  // tangent arc of radius r (Agarwal and Akella 2024, Sec. IV-C.1-2, Figs. 5-6).
  // Half-edge modularity (trim <= 0.5 * min(len1, len2)) guarantees non-overlapping
  // corner trims across any sequence of edges. Otherwise fall back to Dubins.
  function transitionBetween(a1, len1, a2, len2, r, deltaMax) {
    const gap = Math.hypot(a1.exit.x - a2.entry.x, a1.exit.y - a2.entry.y);
    if (gap < EPS) {
      const dth = normAngle(a2.entry.th - a1.exit.th);
      const phi = Math.abs(dth);
      if (phi < EPS) {
        return {
          smooth: false,
          zero: true,
          trim: 0,
          arcLen: 0,
          deltaCost: 0,
          deviation: 0,
          path: { word: 'S', length: 0, tpq: [0, 0, 0], zero: true },
        };
      }
      if (deltaMax > EPS && phi < Math.PI - 1e-6) {
        const halfPhi = 0.5 * phi;
        const trim = r * Math.tan(halfPhi);
        const deviation = r * (1 / Math.cos(halfPhi) - 1);
        if (deviation <= deltaMax + 1e-12 &&
            trim <= 0.5 * len1 + 1e-12 &&
            trim <= 0.5 * len2 + 1e-12) {
          const arcLen = r * phi;
          const sign = dth > 0 ? 1 : -1;
          return {
            smooth: true,
            zero: false,
            trim,
            arcLen,
            deltaCost: arcLen - 2 * trim,
            deviation,
            phi,
            sign,
            corner: { x: a1.exit.x, y: a1.exit.y },
            th1: a1.exit.th,
            th2: a2.entry.th,
            path: null,
          };
        }
      }
    }
    const path = dubinsBetween(a1.exit, a2.entry, r);
    return {
      smooth: false,
      zero: Boolean(path.zero),
      trim: 0,
      arcLen: 0,
      deltaCost: path.length,
      deviation: 0,
      path,
    };
  }

  // Sample a smooth circular corner arc of radius r between a1 and a2.
  function sampleSmoothCorner(tr, r, step = 0.05) {
    const t = tr.trim;
    const tx1 = tr.corner.x - t * Math.cos(tr.th1);
    const ty1 = tr.corner.y - t * Math.sin(tr.th1);
    const cx = tx1 - tr.sign * r * Math.sin(tr.th1);
    const cy = ty1 + tr.sign * r * Math.cos(tr.th1);
    const psi0 = tr.th1 - tr.sign * (Math.PI / 2);
    const n = Math.max(4, Math.ceil(tr.arcLen / step));
    const pts = [];
    for (let i = 0; i <= n; i++) {
      const f = i / n;
      const psi = psi0 + tr.sign * f * tr.phi;
      pts.push({
        x: cx + r * Math.cos(psi),
        y: cy + r * Math.sin(psi),
        th: normAngle(tr.th1 + tr.sign * f * tr.phi),
      });
    }
    return pts;
  }

  // Binary max-heap for MEM-Turns savings tuples (Agarwal and Akella 2024, Alg. 1).
  class MaxHeap {
    constructor(items) {
      this.a = items ? items.slice() : [];
      for (let i = (this.a.length >> 1) - 1; i >= 0; i--) this._down(i);
    }
    get size() { return this.a.length; }
    push(item) {
      this.a.push(item);
      this._up(this.a.length - 1);
    }
    pop() {
      const a = this.a;
      if (!a.length) return null;
      const top = a[0];
      const last = a.pop();
      if (a.length) {
        a[0] = last;
        this._down(0);
      }
      return top;
    }
    _better(x, y) {
      if (x.saving !== y.saving) return x.saving > y.saving;
      if (x.p !== y.p) return x.p < y.p;
      return x.q < y.q;
    }
    _up(i) {
      const a = this.a;
      while (i > 0) {
        const parent = (i - 1) >> 1;
        if (!this._better(a[i], a[parent])) break;
        const tmp = a[i]; a[i] = a[parent]; a[parent] = tmp;
        i = parent;
      }
    }
    _down(i) {
      const a = this.a;
      const n = a.length;
      while (true) {
        let best = i;
        const l = 2 * i + 1;
        const r = l + 1;
        if (l < n && this._better(a[l], a[best])) best = l;
        if (r < n && this._better(a[r], a[best])) best = r;
        if (best === i) break;
        const tmp = a[i]; a[i] = a[best]; a[best] = tmp;
        i = best;
      }
    }
  }

  // Built-in infrastructure scenes.
  function presets() {
    return {
      grid: {
        label: 'Grid network',
        depot: { x: 0.0, y: -4.2, th: 0.0 },
        nodes: [
          { x: -3.6, y: 2.8 },
          { x: 0.0, y: 2.8 },
          { x: 3.6, y: 2.8 },
          { x: -3.6, y: -1.0 },
          { x: 0.0, y: -1.0 },
          { x: 3.6, y: -1.0 },
        ],
        edges: [
          [0, 1], [1, 2],
          [3, 4], [4, 5],
          [0, 3], [1, 4], [2, 5],
        ],
      },
      corridor: {
        label: 'Power-line corridor',
        depot: { x: -0.4, y: -4.2, th: 0.0 },
        nodes: [
          { x: -4.2, y: 3.0 },
          { x: -1.0, y: 3.0 },
          { x: 1.8, y: 3.0 },
          { x: -4.2, y: -0.4 },
          { x: -1.0, y: -0.4 },
          { x: 1.4, y: -2.0 },
          { x: 3.8, y: 3.2 },
          { x: 3.8, y: 0.0 },
          { x: 4.2, y: -2.8 },
        ],
        edges: [
          [0, 1], [1, 2],
          [3, 4], [1, 4], [4, 5],
          [6, 7], [7, 8],
        ],
      },
      junction: {
        label: 'Road junction',
        depot: { x: 0.0, y: -4.2, th: Math.PI / 2 },
        nodes: [
          { x: 0.0, y: 0.6 },
          { x: -3.4, y: 2.6 },
          { x: 3.4, y: 2.6 },
          { x: -3.6, y: -1.6 },
          { x: 3.6, y: -1.6 },
          { x: 0.0, y: 4.0 },
        ],
        edges: [
          [0, 1], [0, 2], [0, 3], [0, 4], [0, 5],
          [1, 5], [2, 4],
        ],
      },
    };
  }

  // Build directed service arcs and exact Dubins / smooth-turn transition tables.
  function buildTable(nodes, edges, depot, r, deltaMax = 0) {
    const m = edges.length;
    const arcs = [];
    const lengths = [];
    for (let i = 0; i < m; i++) {
      const u = nodes[edges[i][0]];
      const v = nodes[edges[i][1]];
      const len = Math.hypot(v.x - u.x, v.y - u.y);
      const th0 = Math.atan2(v.y - u.y, v.x - u.x);
      const th1 = normAngle(th0 + Math.PI);
      lengths.push(len);
      arcs.push([
        { entry: { x: u.x, y: u.y, th: th0 }, exit: { x: v.x, y: v.y, th: th0 } },
        { entry: { x: v.x, y: v.y, th: th1 }, exit: { x: u.x, y: u.y, th: th1 } },
      ]);
    }

    const depotToArc = Array.from({ length: m }, (_, i) => [
      dubinsBetween(depot, arcs[i][0].entry, r),
      dubinsBetween(depot, arcs[i][1].entry, r),
    ]);
    const arcToDepot = Array.from({ length: m }, (_, i) => [
      dubinsBetween(arcs[i][0].exit, depot, r),
      dubinsBetween(arcs[i][1].exit, depot, r),
    ]);
    const trans = Array.from({ length: m }, (_, i) =>
      [0, 1].map((d1) =>
        Array.from({ length: m }, (_, j) =>
          [0, 1].map((d2) =>
            i === j ? null : transitionBetween(arcs[i][d1], lengths[i], arcs[j][d2], lengths[j], r, deltaMax)
          )
        )
      )
    );

    let minFeasibleQ = 0;
    for (let i = 0; i < m; i++) {
      const c0 = depotToArc[i][0].length + lengths[i] + arcToDepot[i][0].length;
      const c1 = depotToArc[i][1].length + lengths[i] + arcToDepot[i][1].length;
      minFeasibleQ = Math.max(minFeasibleQ, Math.min(c0, c1));
    }

    return { m, nodes, edges, depot, r, deltaMax, arcs, lengths, depotToArc, arcToDepot, trans, minFeasibleQ };
  }

  // Evaluate a fixed sequence of directed arcs [{e, d}, ...].
  function evalDirected(t, seq) {
    const p = seq.length;
    if (!p) {
      return { serviceLen: 0, smoothLen: 0, deadheadLen: 0, totalLen: 0, smoothCount: 0 };
    }
    let serviceLen = 0;
    let smoothLen = 0;
    let smoothCount = 0;
    let deadheadLen = t.depotToArc[seq[0].e][seq[0].d].length;
    for (let i = 0; i < p; i++) {
      let edgeStraight = t.lengths[seq[i].e];
      if (i > 0) {
        const prevTr = t.trans[seq[i - 1].e][seq[i - 1].d][seq[i].e][seq[i].d];
        if (prevTr.smooth) edgeStraight -= prevTr.trim;
      }
      if (i + 1 < p) {
        const nextTr = t.trans[seq[i].e][seq[i].d][seq[i + 1].e][seq[i + 1].d];
        if (nextTr.smooth) {
          edgeStraight -= nextTr.trim;
          smoothLen += nextTr.arcLen;
          smoothCount++;
        } else {
          deadheadLen += nextTr.deltaCost;
        }
      }
      serviceLen += edgeStraight;
    }
    const last = seq[p - 1];
    deadheadLen += t.arcToDepot[last.e][last.d].length;
    return {
      serviceLen,
      smoothLen,
      deadheadLen,
      totalLen: serviceLen + smoothLen + deadheadLen,
      smoothCount,
    };
  }

  function packRoute(t, seq) {
    const ev = evalDirected(t, seq);
    return {
      order: seq.map((a) => a.e),
      dirs: seq.map((a) => a.d),
      seq: seq.slice(),
      serviceLen: ev.serviceLen,
      smoothLen: ev.smoothLen,
      deadheadLen: ev.deadheadLen,
      totalLen: ev.totalLen,
      smoothCount: ev.smoothCount,
    };
  }

  function reverseSeq(seq) {
    const out = new Array(seq.length);
    for (let i = 0; i < seq.length; i++) {
      const a = seq[seq.length - 1 - i];
      out[i] = { e: a.e, d: a.d ^ 1 };
    }
    return out;
  }

  // Merge-Embed-Merge with turning costs (Agarwal and Akella 2024, Alg. 1 & Sec. IV-C).
  // Uses a binary max-heap over feasible route-pair merges and tests all 8 permutations.
  function memTurns(t, Q, lambda = 0) {
    const m = t.m;
    const routes = [];

    // 1. Initialization of routes (Alg. 1, lines 1-7; MD-MEM-Turns::Initialize)
    for (let i = 0; i < m; i++) {
      const s0 = [{ e: i, d: 0 }];
      const s1 = [{ e: i, d: 1 }];
      const c0 = evalDirected(t, s0).totalLen;
      const c1 = evalDirected(t, s1).totalLen;
      const seq = c0 <= c1 ? s0 : s1;
      const len = Math.min(c0, c1);
      routes.push({ active: true, seq, len, cost: len + lambda });
    }

    function bestMerge(rp, rq) {
      const pFwd = rp.seq;
      const pRev = reverseSeq(rp.seq);
      const qFwd = rq.seq;
      const qRev = reverseSeq(rq.seq);
      const perms = [
        pFwd.concat(qFwd), pFwd.concat(qRev), pRev.concat(qFwd), pRev.concat(qRev),
        qFwd.concat(pFwd), qFwd.concat(pRev), qRev.concat(pFwd), qRev.concat(pRev),
      ];
      let best = null;
      for (let k = 0; k < 8; k++) {
        const seq = perms[k];
        const len = evalDirected(t, seq).totalLen;
        if (len > Q + EPS) continue;
        const cost = len + lambda;
        const saving = rp.cost + rq.cost - cost;
        if (!best || saving > best.saving + 1e-12) {
          best = { seq, len, cost, saving };
        }
      }
      return best;
    }

    // 2. Compute savings and build max-heap S (Alg. 1, lines 8-13)
    const initItems = [];
    for (let p = 0; p < m; p++) {
      for (let q = p + 1; q < m; q++) {
        const bm = bestMerge(routes[p], routes[q]);
        if (bm && bm.saving >= -EPS) {
          initItems.push({ p, q, saving: bm.saving, merged: bm });
        }
      }
    }
    const heap = new MaxHeap(initItems);

    // 3-4. Repeated Merge and Embed (Alg. 1, lines 14-23)
    while (heap.size > 0) {
      const top = heap.pop();
      if (!routes[top.p].active || !routes[top.q].active) continue;

      // Merge
      const kIdx = routes.length;
      routes.push({
        active: true,
        seq: top.merged.seq,
        len: top.merged.len,
        cost: top.merged.cost,
      });
      routes[top.p].active = false;
      routes[top.q].active = false;

      // Embed
      for (let i = 0; i < kIdx; i++) {
        if (!routes[i].active) continue;
        const bm = bestMerge(routes[kIdx], routes[i]);
        if (bm && bm.saving >= -EPS) {
          heap.push({ p: kIdx, q: i, saving: bm.saving, merged: bm });
        }
      }
    }

    const rawRoutes = routes
      .filter((rt) => rt.active)
      .map((rt) => rt.seq);

    return refineMemRoutes(t, rawRoutes, Q, lambda).map((seq) => packRoute(t, seq));
  }

  // Exact shortest directed tour for a small subset of edges (|S| <= 9).
  function optimalSingleRoute(t, edgeList) {
    const k = edgeList.length;
    if (k === 0) return { seq: [], len: 0 };
    if (k === 1) {
      const e = edgeList[0];
      const c0 = t.depotToArc[e][0].length + t.lengths[e] + t.arcToDepot[e][0].length;
      const c1 = t.depotToArc[e][1].length + t.lengths[e] + t.arcToDepot[e][1].length;
      return c0 <= c1 ? { seq: [{ e, d: 0 }], len: c0 } : { seq: [{ e, d: 1 }], len: c1 };
    }
    if (k > 9) {
      // Fallback: greedy nearest insertion with direction choice + 2-opt
      const seq = [{ e: edgeList[0], d: 0 }];
      for (let i = 1; i < k; i++) {
        let bestSeq = null, bestL = Infinity;
        for (let pos = 0; pos <= seq.length; pos++) {
          for (let d = 0; d < 2; d++) {
            const cand = seq.slice(0, pos).concat([{ e: edgeList[i], d }], seq.slice(pos));
            const l = evalDirected(t, cand).totalLen;
            if (l < bestL) { bestL = l; bestSeq = cand; }
          }
        }
        seq.splice(0, seq.length, ...bestSeq);
      }
      return { seq, len: evalDirected(t, seq).totalLen };
    }
    const numMasks = 1 << k;
    const stPer = 2 * k;
    const dp = new Float64Array(numMasks * stPer);
    const par = new Int32Array(numMasks * stPer);
    dp.fill(Infinity);
    par.fill(-1);
    for (let i = 0; i < k; i++) {
      const e = edgeList[i];
      const m = 1 << i;
      dp[m * stPer + 2 * i] = t.depotToArc[e][0].length + t.lengths[e];
      dp[m * stPer + 2 * i + 1] = t.depotToArc[e][1].length + t.lengths[e];
    }
    for (let mask = 1; mask < numMasks; mask++) {
      const base = mask * stPer;
      for (let i = 0; i < k; i++) {
        if (!(mask & (1 << i))) continue;
        const ei = edgeList[i];
        for (let d = 0; d < 2; d++) {
          const cur = dp[base + 2 * i + d];
          if (!Number.isFinite(cur)) continue;
          const trRow = t.trans[ei][d];
          for (let j = 0; j < k; j++) {
            if (mask & (1 << j)) continue;
            const ej = edgeList[j];
            const nb = (mask | (1 << j)) * stPer + 2 * j;
            const lenJ = t.lengths[ej];
            const c0 = cur + trRow[ej][0].deltaCost + lenJ;
            if (c0 < dp[nb]) { dp[nb] = c0; par[nb] = 2 * i + d; }
            const c1 = cur + trRow[ej][1].deltaCost + lenJ;
            if (c1 < dp[nb + 1]) { dp[nb + 1] = c1; par[nb + 1] = 2 * i + d; }
          }
        }
      }
    }
    const full = numMasks - 1;
    let bestL = Infinity, bestSt = -1;
    for (let i = 0; i < k; i++) {
      const ei = edgeList[i];
      for (let d = 0; d < 2; d++) {
        const val = dp[full * stPer + 2 * i + d] + t.arcToDepot[ei][d].length;
        if (val < bestL) { bestL = val; bestSt = 2 * i + d; }
      }
    }
    const seq = [];
    let cm = full, st = bestSt;
    while (st >= 0 && cm > 0) {
      const i = st >> 1, d = st & 1;
      seq.push({ e: edgeList[i], d });
      const prev = par[cm * stPer + st];
      cm ^= (1 << i);
      st = prev;
    }
    seq.reverse();
    return { seq, len: bestL };
  }

  // Capacity-feasible local search over MEM-Turns routes: intra-route optimal
  // ordering, route re-merging, 1-edge relocate, and 1-edge swap.
  function refineMemRoutes(t, seqList, Q, lambda) {
    let routes = seqList.map((seq) => optimalSingleRoute(t, seq.map((a) => a.e)));
    for (let iter = 0; iter < 30; iter++) {
      let improved = false;

      // 1. Try merging any pair of routes under optimal ordering
      for (let a = 0; a < routes.length && !improved; a++) {
        for (let b = a + 1; b < routes.length && !improved; b++) {
          const unionEdges = routes[a].seq.map((x) => x.e).concat(routes[b].seq.map((x) => x.e));
          const merged = optimalSingleRoute(t, unionEdges);
          if (merged.len <= Q + EPS && merged.len + lambda < routes[a].len + routes[b].len + 2 * lambda - 1e-7) {
            routes.splice(b, 1);
            routes[a] = merged;
            improved = true;
          }
        }
      }
      if (improved) continue;

      // 2. Try 1-edge relocate between routes (removing empty route if emptied)
      for (let a = 0; a < routes.length && !improved; a++) {
        const ea = routes[a].seq.map((x) => x.e);
        for (let idx = 0; idx < ea.length && !improved; idx++) {
          const moved = ea[idx];
          const remA = ea.slice(0, idx).concat(ea.slice(idx + 1));
          const optA = remA.length ? optimalSingleRoute(t, remA) : { seq: [], len: 0 };
          const costA = remA.length ? optA.len + lambda : 0;
          for (let b = 0; b < routes.length && !improved; b++) {
            if (b === a) continue;
            const eb = routes[b].seq.map((x) => x.e).concat([moved]);
            const optB = optimalSingleRoute(t, eb);
            if (optB.len <= Q + EPS && costA + optB.len + lambda < routes[a].len + routes[b].len + 2 * lambda - 1e-7) {
              routes[b] = optB;
              if (remA.length) routes[a] = optA;
              else routes.splice(a, 1);
              improved = true;
            }
          }
        }
      }
      if (improved) continue;

      // 3. Try 1-edge swap between routes
      for (let a = 0; a < routes.length && !improved; a++) {
        const ea = routes[a].seq.map((x) => x.e);
        for (let b = a + 1; b < routes.length && !improved; b++) {
          const eb = routes[b].seq.map((x) => x.e);
          const curSum = routes[a].len + routes[b].len;
          for (let ia = 0; ia < ea.length && !improved; ia++) {
            for (let ib = 0; ib < eb.length && !improved; ib++) {
              const na = ea.slice(), nb = eb.slice();
              const tmp = na[ia]; na[ia] = nb[ib]; nb[ib] = tmp;
              const optA = optimalSingleRoute(t, na);
              if (optA.len > Q + EPS) continue;
              const optB = optimalSingleRoute(t, nb);
              if (optB.len <= Q + EPS && optA.len + optB.len < curSum - 1e-7) {
                routes[a] = optA;
                routes[b] = optB;
                improved = true;
              }
            }
          }
        }
      }

      if (!improved) break;
    }
    return routes.map((r) => r.seq);
  }

  // Exact subset Held-Karp DP for all non-empty subsets of required edges (m <= 12).
  function buildSubsetTours(t) {
    const m = t.m;
    const numMasks = 1 << m;
    const statesPerMask = m * 2;
    const dp = new Float64Array(numMasks * statesPerMask);
    const parent = new Int32Array(numMasks * statesPerMask);
    dp.fill(Infinity);
    parent.fill(-1);

    for (let e = 0; e < m; e++) {
      const mask = 1 << e;
      for (let d = 0; d < 2; d++) {
        dp[mask * statesPerMask + e * 2 + d] = t.depotToArc[e][d].length + t.lengths[e];
      }
    }

    for (let mask = 1; mask < numMasks; mask++) {
      const base = mask * statesPerMask;
      for (let e = 0; e < m; e++) {
        if (!(mask & (1 << e))) continue;
        for (let d = 0; d < 2; d++) {
          const cur = dp[base + e * 2 + d];
          if (!Number.isFinite(cur)) continue;
          const trRow = t.trans[e][d];
          for (let ne = 0; ne < m; ne++) {
            if (mask & (1 << ne)) continue;
            const nmask = mask | (1 << ne);
            const nbase = nmask * statesPerMask + ne * 2;
            const lenNe = t.lengths[ne];
            const c0 = cur + trRow[ne][0].deltaCost + lenNe;
            if (c0 < dp[nbase]) {
              dp[nbase] = c0;
              parent[nbase] = e * 2 + d;
            }
            const c1 = cur + trRow[ne][1].deltaCost + lenNe;
            if (c1 < dp[nbase + 1]) {
              dp[nbase + 1] = c1;
              parent[nbase + 1] = e * 2 + d;
            }
          }
        }
      }
    }

    const bestLen = new Float64Array(numMasks);
    const bestLast = new Int32Array(numMasks);
    bestLen.fill(Infinity);
    bestLast.fill(-1);
    bestLen[0] = 0;

    for (let mask = 1; mask < numMasks; mask++) {
      const base = mask * statesPerMask;
      let best = Infinity;
      let bl = -1;
      for (let e = 0; e < m; e++) {
        if (!(mask & (1 << e))) continue;
        for (let d = 0; d < 2; d++) {
          const val = dp[base + e * 2 + d] + t.arcToDepot[e][d].length;
          if (val < best) {
            best = val;
            bl = e * 2 + d;
          }
        }
      }
      bestLen[mask] = best;
      bestLast[mask] = bl;
    }

    function reconstruct(mask) {
      const seq = [];
      let curMask = mask;
      let state = bestLast[mask];
      while (state >= 0 && curMask > 0) {
        const e = state >> 1;
        const d = state & 1;
        seq.push({ e, d });
        const prev = parent[curMask * statesPerMask + state];
        curMask ^= (1 << e);
        state = prev;
      }
      seq.reverse();
      return packRoute(t, seq);
    }

    return { bestLen, reconstruct, fullMask: numMasks - 1 };
  }

  // Exact global optimum of the capacitated multi-robot line coverage problem
  // (min sum_k c(pi_k) s.t. c(pi_k) <= Q, Agarwal and Akella 2024 Eqs. 10-15).
  function solveExact(t, Q, lambda = 0, subsetData = null) {
    const m = t.m;
    if (m > 12) return null;
    const sub = subsetData || buildSubsetTours(t);
    const numMasks = 1 << m;
    const bestLen = sub.bestLen;

    if (!Number.isFinite(Q) || bestLen[sub.fullMask] <= Q + EPS) {
      return [sub.reconstruct(sub.fullMask)];
    }

    const partCost = new Float64Array(numMasks);
    const partCount = new Int32Array(numMasks);
    const firstSub = new Int32Array(numMasks);
    partCost.fill(Infinity);
    partCount.fill(1e9);
    firstSub.fill(-1);
    partCost[0] = 0;
    partCount[0] = 0;

    for (let mask = 1; mask < numMasks; mask++) {
      const lsb = mask & -mask;
      const restAll = mask ^ lsb;
      let bestC = Infinity;
      let bestK = 1e9;
      let bestS = -1;
      for (let s = restAll; ; s = (s - 1) & restAll) {
        const group = s | lsb;
        const gLen = bestLen[group];
        if (gLen <= Q + EPS) {
          const rem = mask ^ group;
          const remCost = partCost[rem];
          if (Number.isFinite(remCost)) {
            const c = gLen + lambda + remCost;
            const k = 1 + partCount[rem];
            if (c < bestC - EPS || (Math.abs(c - bestC) <= EPS && k < bestK)) {
              bestC = c;
              bestK = k;
              bestS = group;
            }
          }
        }
        if (s === 0) break;
      }
      partCost[mask] = bestC;
      partCount[mask] = bestK;
      firstSub[mask] = bestS;
    }

    if (!Number.isFinite(partCost[sub.fullMask])) return null;
    const routes = [];
    let cur = sub.fullMask;
    while (cur > 0) {
      const group = firstSub[cur];
      routes.push(sub.reconstruct(group));
      cur ^= group;
    }
    return routes;
  }

  // Sample full geometric legs (servicing + smooth corners + Dubins deadheading)
  // and verify C^1 continuity, closure, and length accounting.
  function buildRouteLegs(t, route) {
    const legs = [];
    let maxPoseErr = 0;
    let sumLegLen = 0;
    const p = route.order.length;
    if (!p) return { legs, maxPoseErr, lenErr: 0 };

    const checkClose = (a, b) => {
      const posErr = Math.hypot(a.x - b.x, a.y - b.y);
      const thErr = angleDiff(a.th, b.th);
      maxPoseErr = Math.max(maxPoseErr, posErr, thErr);
    };

    const e0 = route.order[0];
    const d0 = route.dirs[0];
    const firstEntry = t.arcs[e0][d0].entry;
    const outPath = t.depotToArc[e0][d0];
    const outPts = sampleDubins(t.depot, firstEntry, outPath, t.r);
    if (!outPath.zero) {
      const rawEnd = DubinsCore.samplePath(t.depot, outPath.word, outPath.tpq, t.r, 0.08);
      checkClose(rawEnd[rawEnd.length - 1], firstEntry);
    }
    legs.push({ type: 'deadhead', points: outPts, length: outPath.length, word: outPath.word });
    sumLegLen += outPath.length;

    for (let i = 0; i < p; i++) {
      const ei = route.order[i];
      const di = route.dirs[i];
      const arc = t.arcs[ei][di];
      const th = arc.entry.th;
      const trimIn = (i > 0 && t.trans[route.order[i - 1]][route.dirs[i - 1]][ei][di].smooth)
        ? t.trans[route.order[i - 1]][route.dirs[i - 1]][ei][di].trim : 0;
      const trimOut = (i + 1 < p && t.trans[ei][di][route.order[i + 1]][route.dirs[i + 1]].smooth)
        ? t.trans[ei][di][route.order[i + 1]][route.dirs[i + 1]].trim : 0;

      const pStart = {
        x: arc.entry.x + trimIn * Math.cos(th),
        y: arc.entry.y + trimIn * Math.sin(th),
        th,
      };
      const pEnd = {
        x: arc.exit.x - trimOut * Math.cos(th),
        y: arc.exit.y - trimOut * Math.sin(th),
        th,
      };
      const segLen = Math.max(0, t.lengths[ei] - trimIn - trimOut);
      legs.push({
        type: 'service',
        edgeIndex: ei,
        dir: di,
        points: [pStart, pEnd],
        fullPoints: [arc.entry, arc.exit],
        length: segLen,
      });
      sumLegLen += segLen;

      if (i + 1 < p) {
        const ej = route.order[i + 1];
        const dj = route.dirs[i + 1];
        const nextArc = t.arcs[ej][dj];
        const tr = t.trans[ei][di][ej][dj];
        if (tr.smooth) {
          const smPts = sampleSmoothCorner(tr, t.r);
          checkClose(smPts[0], pEnd);
          const nextStart = {
            x: nextArc.entry.x + tr.trim * Math.cos(nextArc.entry.th),
            y: nextArc.entry.y + tr.trim * Math.sin(nextArc.entry.th),
            th: nextArc.entry.th,
          };
          checkClose(smPts[smPts.length - 1], nextStart);
          legs.push({ type: 'smooth', points: smPts, length: tr.arcLen, deviation: tr.deviation });
          sumLegLen += tr.arcLen;
        } else {
          const trPts = sampleDubins(arc.exit, nextArc.entry, tr.path, t.r);
          if (!tr.path.zero) {
            const rawEnd = DubinsCore.samplePath(arc.exit, tr.path.word, tr.path.tpq, t.r, 0.08);
            checkClose(rawEnd[rawEnd.length - 1], nextArc.entry);
          }
          legs.push({ type: 'deadhead', points: trPts, length: tr.path.length, word: tr.path.word });
          sumLegLen += tr.path.length;
        }
      }
    }

    const eLast = route.order[p - 1];
    const dLast = route.dirs[p - 1];
    const lastExit = t.arcs[eLast][dLast].exit;
    const backPath = t.arcToDepot[eLast][dLast];
    const backPts = sampleDubins(lastExit, t.depot, backPath, t.r);
    if (!backPath.zero) {
      const rawEnd = DubinsCore.samplePath(lastExit, backPath.word, backPath.tpq, t.r, 0.08);
      checkClose(rawEnd[rawEnd.length - 1], t.depot);
    }
    legs.push({ type: 'deadhead', points: backPts, length: backPath.length, word: backPath.word });
    sumLegLen += backPath.length;

    return { legs, maxPoseErr, lenErr: Math.abs(sumLegLen - route.totalLen) };
  }

  // Count connected components of the undirected required graph G_r.
  function requiredComponents(nodes, edges) {
    const parent = nodes.map((_, i) => i);
    const used = new Set();
    const find = (x) => (parent[x] === x ? x : (parent[x] = find(parent[x])));
    for (const [u, v] of edges) {
      used.add(u); used.add(v);
      const ru = find(u), rv = find(v);
      if (ru !== rv) parent[ru] = rv;
    }
    const roots = new Set();
    for (const u of used) roots.add(find(u));
    return roots.size;
  }

  function sortRoutesDeterministic(routes) {
    return routes.slice().sort((a, b) => {
      const fa = a.order.length ? Math.min(...a.order) : 999;
      const fb = b.order.length ? Math.min(...b.order) : 999;
      return fa - fb;
    });
  }

  // Main entry point: solve capacitated Dubins line coverage using MEM-Turns
  // (Agarwal and Akella 2024, Alg. 1 & Sec. IV-C) or exact capacitated DP.
  function solve({
    nodes,
    edges,
    depot,
    r,
    capacity = null,
    capacityFraction = 0.6,
    deltaMax = 0.35,
    algo = 'exact',
    lambda = 0,
  }) {
    const t0 = typeof performance !== 'undefined' ? performance.now() : Date.now();
    const table = buildTable(nodes, edges, depot, r, deltaMax);
    const m = table.m;

    // Exact single-robot baseline (for capacity fraction scaling, Agarwal & Akella 2024 Fig. 10)
    const subsetData = m <= 12 ? buildSubsetTours(table) : null;
    const singleOptLen = subsetData
      ? subsetData.bestLen[subsetData.fullMask]
      : memTurns(table, Infinity, 0).reduce((acc, rt) => acc + rt.totalLen, 0);

    let Q;
    if (capacity !== null && capacity !== undefined) {
      Q = capacity;
    } else if (capacityFraction >= 0.999) {
      Q = Infinity;
    } else {
      Q = Math.max(table.minFeasibleQ + 1e-6, capacityFraction * singleOptLen);
    }

    const memRoutes = sortRoutesDeterministic(memTurns(table, Q, lambda));
    const exactRoutes = subsetData ? sortRoutesDeterministic(solveExact(table, Q, lambda, subsetData) || []) : null;

    const chosenRoutes = (algo === 'exact' && exactRoutes && exactRoutes.length)
      ? exactRoutes
      : memRoutes;

    let totalService = 0;
    let totalSmooth = 0;
    let totalDeadhead = 0;
    let totalCost = 0;
    let maxRouteLen = 0;
    let maxPoseErr = 0;
    let maxLenErr = 0;
    let smoothCount = 0;
    const seen = new Set();

    const routesOut = chosenRoutes.map((rt) => {
      const { legs, maxPoseErr: err, lenErr } = buildRouteLegs(table, rt);
      maxPoseErr = Math.max(maxPoseErr, err);
      maxLenErr = Math.max(maxLenErr, lenErr);
      rt.order.forEach((e) => seen.add(e));
      totalService += rt.serviceLen;
      totalSmooth += rt.smoothLen;
      totalDeadhead += rt.deadheadLen;
      totalCost += rt.totalLen;
      smoothCount += rt.smoothCount;
      if (rt.totalLen > maxRouteLen) maxRouteLen = rt.totalLen;
      return { ...rt, legs };
    });

    const exactTotalLen = exactRoutes && exactRoutes.length
      ? exactRoutes.reduce((acc, rt) => acc + rt.totalLen, 0)
      : null;
    const exactRouteCount = exactRoutes && exactRoutes.length ? exactRoutes.length : null;
    const memTotalLen = memRoutes.reduce((acc, rt) => acc + rt.totalLen, 0);
    const optGapPct = exactTotalLen && exactTotalLen > EPS
      ? Math.max(0, 100 * (totalCost - exactTotalLen) / exactTotalLen)
      : null;

    const elapsedMs = (typeof performance !== 'undefined' ? performance.now() : Date.now()) - t0;
    return {
      algo: (algo === 'exact' && exactRoutes && exactRoutes.length) ? 'exact' : 'mem',
      routes: routesOut,
      routeCount: routesOut.length,
      serviceLen: totalService,
      smoothLen: totalSmooth,
      smoothCount,
      deadheadLen: totalDeadhead,
      totalLen: totalCost,
      maxRouteLen,
      capacity: Q,
      minFeasibleQ: table.minFeasibleQ,
      singleOptLen,
      exactTotalLen,
      exactRouteCount,
      memTotalLen,
      optGapPct,
      capacitySatisfied: !Number.isFinite(Q) || maxRouteLen <= Q + 1e-6,
      components: requiredComponents(nodes, edges),
      edgeCount: m,
      coveredCount: seen.size,
      maxCurvature: 1 / r,
      maxPoseErr,
      maxLenErr,
      elapsedMs,
    };
  }

  return { presets, solve, buildTable, memTurns, solveExact, dubinsBetween, evalDirected };
})();
