// Variable-Speed Traveling Salesman Problem (VS-TSP) for curvature-constrained vehicles.
// Implements K. Kucerova, P. Vana, and J. Faigl, IEEE/RSJ IROS 2021
// (doi:10.1109/IROS51168.2021.9636762), combining speed-coupled multi-radius CSC
// maneuvers (Kucerova, Vana, and Faigl, ACM SAC 2020) with Randomized Variable
// Neighborhood Search and sliding-window Fast Sequence Rejection
// (Faigl, Vana, and Drchal, IEEE/RSJ IROS 2020).

(function (global) {
  'use strict';

  const TAU = 2 * Math.PI;
  const G_ACCEL = 9.80665;
  const CSC_WORDS = ['LSL', 'RSR', 'LSR', 'RSL'];

  function mod2pi(a) {
    const r = ((a % TAU) + TAU) % TAU;
    return TAU - r < 1e-12 ? 0.0 : r;
  }

  function snap(a) {
    return TAU - a < 1e-9 ? 0.0 : a;
  }

  function lateralAccel(phiMaxDeg) {
    return G_ACCEL * Math.tan((phiMaxDeg * Math.PI) / 180.0);
  }

  // Eq. (5)-(6): v <= sqrt(K_v / |kappa|) = sqrt(r * K_v), so r(v) = v^2 / K_v.
  function speedForRadius(r, vMax, latAccel) {
    return Math.min(vMax, Math.sqrt(Math.max(0, r * latAccel)));
  }

  function radiusForSpeed(v, latAccel) {
    return (v * v) / latAccel;
  }

  // Deterministic PRNG (Mulberry32) for reproducible VNS shaking and local search.
  function makeRng(seed) {
    let s = (seed >>> 0) || 1;
    return function () {
      s = (s + 0x6d2b79f5) >>> 0;
      let t = Math.imul(s ^ (s >>> 15), 1 | s);
      t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
      return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
    };
  }

  // Exact closed-form multi-radius CSC maneuver (r1 on first arc, r2 on second arc).
  function cscMultiRadius(p0, p1, r1, r2, word) {
    const s1 = word[0] === 'L' ? 1 : -1;
    const s2 = word[2] === 'L' ? 1 : -1;
    const c1x = p0.x - s1 * r1 * Math.sin(p0.th);
    const c1y = p0.y + s1 * r1 * Math.cos(p0.th);
    const c2x = p1.x - s2 * r2 * Math.sin(p1.th);
    const c2y = p1.y + s2 * r2 * Math.cos(p1.th);
    const dx = c2x - c1x;
    const dy = c2y - c1y;
    const dist = Math.hypot(dx, dy);
    let straight;
    let ang;
    if (s1 === s2) {
      const dr = r1 - r2;
      if (dist < Math.abs(dr) - 1e-9) return null;
      if (dist < 1e-12 && Math.abs(dr) < 1e-12) {
        straight = 0;
        ang = p0.th;
      } else {
        straight = Math.sqrt(Math.max(0, dist * dist - dr * dr));
        ang = Math.atan2(dy, dx) + Math.atan2(s1 * dr, straight);
      }
    } else {
      const sr = r1 + r2;
      if (dist < sr - 1e-9) return null;
      straight = Math.sqrt(Math.max(0, dist * dist - sr * sr));
      ang = Math.atan2(dy, dx) + Math.atan2(s1 * sr, straight);
    }
    const phi1 = snap(mod2pi(s1 * (ang - p0.th)));
    const phi2 = snap(mod2pi(s2 * (p1.th - ang)));
    const l1 = r1 * phi1;
    const l2 = straight;
    const l3 = r2 * phi2;
    return { word: word, r1: r1, r2: r2, l1: l1, l2: l2, l3: l3, length: l1 + l2 + l3 };
  }

  // Exact minimum-time bang-cruise-bang profile on one segment of length L with
  // boundary speeds v0 -> v1, speed cap vCap, acceleration aMax > 0, deceleration dMax > 0.
  function segmentMinTime(length, v0, v1, vCap, aMax, dMax) {
    if (length <= 1e-12) {
      return Math.abs(v0 - v1) < 1e-6 ? { t: 0, vp: v0 } : { t: Infinity, vp: v0 };
    }
    if (v0 > vCap + 1e-9 || v1 > vCap + 1e-9) return { t: Infinity, vp: v0 };
    if (v1 * v1 > v0 * v0 + 2 * aMax * length + 1e-9) return { t: Infinity, vp: v0 };
    if (v0 * v0 > v1 * v1 + 2 * dMax * length + 1e-9) return { t: Infinity, vp: v0 };
    const vpSq = (2 * aMax * dMax * length + dMax * v0 * v0 + aMax * v1 * v1) / (aMax + dMax);
    const vp = Math.min(vCap, Math.sqrt(Math.max(0, vpSq)));
    const sAcc = Math.max(0, (vp * vp - v0 * v0) / (2 * aMax));
    const sDec = Math.max(0, (vp * vp - v1 * v1) / (2 * dMax));
    const sCruise = Math.max(0, length - sAcc - sDec);
    const t = (vp - v0) / aMax + (vp - v1) / dMax + (vp > 1e-12 ? sCruise / vp : 0);
    return { t: t, vp: vp };
  }

  // Exact continuous-time optimal speed profile along a fixed 3-segment CSC path
  // subject to v(0)=vIn, v(L)=vOut, v(s) in [vMin, vCap_i], a in [-dMax, aMax].
  // When allowStraightAccel is false, speed on the straight segment is capped at
  // max(vIn, vOut) so constant-speed DTSP baselines can be evaluated cleanly.
  function legMinTime(path, vIn, vOut, vMin, vMax, aMax, dMax, latAccel, allowStraightAccel) {
    if (!path) return { t: Infinity, prof: null };
    const vCap1 = speedForRadius(path.r1, vMax, latAccel);
    const vCap2 = allowStraightAccel === false ? Math.max(vIn, vOut) : vMax;
    const vCap3 = speedForRadius(path.r2, vMax, latAccel);
    if (vIn > vCap1 + 1e-9 || vOut > vCap3 + 1e-9) return { t: Infinity, prof: null };

    const l1 = path.l1;
    const l2 = path.l2;
    const l3 = path.l3;

    // Forward/backward feasible speed intervals at junctions 1 (between C1 & S) and 2 (between S & C2).
    const vaHiFwd = Math.min(vCap1, Math.sqrt(vIn * vIn + 2 * aMax * l1));
    const vaLoFwd = Math.max(vMin, Math.sqrt(Math.max(0, vIn * vIn - 2 * dMax * l1)));
    const vbHiBwd = Math.min(vCap3, Math.sqrt(vOut * vOut + 2 * dMax * l3));
    const vbLoBwd = Math.max(vMin, Math.sqrt(Math.max(0, vOut * vOut - 2 * aMax * l3)));

    const vaHi = Math.min(vaHiFwd, vCap2, Math.sqrt(vbHiBwd * vbHiBwd + 2 * dMax * l2));
    const vaLo = Math.max(vaLoFwd, Math.sqrt(Math.max(0, vbLoBwd * vbLoBwd - 2 * aMax * l2)));
    if (vaLo > vaHi + 1e-9) return { t: Infinity, prof: null };

    const va = vaHi;
    const vbHi = Math.min(vbHiBwd, vCap2, Math.sqrt(va * va + 2 * aMax * l2));
    const vbLo = Math.max(vbLoBwd, Math.sqrt(Math.max(0, va * va - 2 * dMax * l2)));
    if (vbLo > vbHi + 1e-9) return { t: Infinity, prof: null };
    const vb = vbHi;

    const s1 = segmentMinTime(l1, vIn, va, vCap1, aMax, dMax);
    const s2 = segmentMinTime(l2, va, vb, vCap2, aMax, dMax);
    const s3 = segmentMinTime(l3, vb, vOut, vCap3, aMax, dMax);
    const tot = s1.t + s2.t + s3.t;
    if (!Number.isFinite(tot)) return { t: Infinity, prof: null };
    return {
      t: tot,
      prof: {
        vIn: vIn,
        va: va,
        vb: vb,
        vOut: vOut,
        vp1: s1.vp,
        vp2: s2.vp,
        vp3: s3.vp,
        t1: s1.t,
        t2: s2.t,
        t3: s3.t,
      },
    };
  }

  // Exact Kučerová, Váňa, Faigl (IROS 2021, Sec. IV, Fig. 2-3) segment evaluation:
  // turning radii are coupled directly to the endpoint speeds r1 = vIn^2 / K_v,
  // r2 = vOut^2 / K_v, testing all 4 multi-radius CSC words {LSL, RSR, LSR, RSL}.
  function fastestCoupledLeg(p0, p1, vIn, vOut, vMin, vMax, aMax, dMax, latAccel, allowStraightAccel) {
    const r1 = radiusForSpeed(vIn, latAccel);
    const r2 = radiusForSpeed(vOut, latAccel);
    let bestT = Infinity;
    let bestPath = null;
    let bestProf = null;
    for (let w = 0; w < 4; w++) {
      const cand = cscMultiRadius(p0, p1, r1, r2, CSC_WORDS[w]);
      if (!cand) continue;
      const res = legMinTime(cand, vIn, vOut, vMin, vMax, aMax, dMax, latAccel, allowStraightAccel);
      if (
        res.t < bestT - 1e-9 ||
        (Math.abs(res.t - bestT) <= 1e-9 && bestPath && cand.length < bestPath.length)
      ) {
        bestT = res.t;
        bestPath = cand;
        bestProf = res.prof;
      }
    }
    return { time: bestT, path: bestPath, profile: bestProf };
  }

  function sampleLegWithSpeed(p0, path, prof, aMax, dMax, nPerSeg) {
    let x = p0.x;
    let y = p0.y;
    let th = p0.th;
    let tAcc = 0;
    let sAcc = 0;
    const pts = [{ x: x, y: y, th: mod2pi(th), s: 0, t: 0, v: prof.vIn, kappa: 0, a: 0 }];
    const segs = [
      { kind: path.word[0], rad: path.r1, len: path.l1, v0: prof.vIn, v1: prof.va, vp: prof.vp1 },
      { kind: 'S', rad: Infinity, len: path.l2, v0: prof.va, v1: prof.vb, vp: prof.vp2 },
      { kind: path.word[2], rad: path.r2, len: path.l3, v0: prof.vb, v1: prof.vOut, vp: prof.vp3 },
    ];
    const nSeg = Math.max(4, nPerSeg || 18);
    for (let si = 0; si < 3; si++) {
      const sg = segs[si];
      if (sg.len <= 1e-9) continue;
      const sUp = Math.max(0, (sg.vp * sg.vp - sg.v0 * sg.v0) / (2 * aMax));
      const sDn = Math.max(0, (sg.vp * sg.vp - sg.v1 * sg.v1) / (2 * dMax));
      const sMid = Math.max(0, sg.len - sUp - sDn);
      const tUp = (sg.vp - sg.v0) / aMax;
      const tMid = sg.vp > 1e-12 ? sMid / sg.vp : 0;
      const kappa = sg.kind === 'S' ? 0 : (sg.kind === 'L' ? 1 / sg.rad : -1 / sg.rad);
      let prevU = 0;
      for (let m = 1; m <= nSeg; m++) {
        const u = (sg.len * m) / nSeg;
        const ds = u - prevU;
        prevU = u;
        if (sg.kind === 'S') {
          x += ds * Math.cos(th);
          y += ds * Math.sin(th);
        } else {
          const sgn = sg.kind === 'L' ? 1 : -1;
          const nxt = th + (sgn * ds) / sg.rad;
          x += sgn * sg.rad * (Math.sin(nxt) - Math.sin(th));
          y -= sgn * sg.rad * (Math.cos(nxt) - Math.cos(th));
          th = nxt;
        }
        let vU;
        let dtLoc;
        let aLoc;
        if (u <= sUp + 1e-12 && sUp > 1e-12) {
          vU = Math.sqrt(Math.max(0, sg.v0 * sg.v0 + 2 * aMax * u));
          dtLoc = (vU - sg.v0) / aMax;
          aLoc = aMax;
        } else if (u <= sUp + sMid + 1e-12) {
          vU = sg.vp;
          dtLoc = tUp + (sg.vp > 1e-12 ? (u - sUp) / sg.vp : 0);
          aLoc = 0;
        } else {
          const rem = Math.max(0, sg.len - u);
          vU = Math.sqrt(Math.max(0, sg.v1 * sg.v1 + 2 * dMax * rem));
          dtLoc = tUp + tMid + (sg.vp - vU) / dMax;
          aLoc = -dMax;
        }
        pts.push({ x: x, y: y, th: mod2pi(th), s: sAcc + u, t: tAcc + dtLoc, v: vU, kappa: kappa, a: aLoc });
      }
      tAcc += segmentMinTime(sg.len, sg.v0, sg.v1, sg.vp, aMax, dMax).t;
      sAcc += sg.len;
    }
    return pts;
  }

  // Exact closed-loop O(n * m^3) dynamic program over the precomputed graph G (Fig. 4).
  function exactClosedTour(order, getEdge, m, needStates) {
    const n = order.length;
    const edges = new Array(n);
    for (let i = 0; i < n; i++) {
      edges[i] = getEdge(order[i], order[(i + 1) % n]);
    }
    let bestTime = Infinity;
    let bestStates = null;
    const dp = new Float64Array(m);
    const nextDp = new Float64Array(m);
    const back = needStates ? Array.from({ length: n - 1 }, () => new Int32Array(m)) : null;

    for (let s0 = 0; s0 < m; s0++) {
      dp.fill(Infinity);
      dp[s0] = 0;
      for (let step = 0; step < n - 1; step++) {
        const tbl = edges[step];
        nextDp.fill(Infinity);
        const ch = back ? back[step] : null;
        for (let a = 0; a < m; a++) {
          const da = dp[a];
          if (da >= bestTime) continue;
          const off = a * m;
          for (let b = 0; b < m; b++) {
            const val = da + tbl[off + b];
            if (val < nextDp[b]) {
              nextDp[b] = val;
              if (ch) ch[b] = a;
            }
          }
        }
        for (let b = 0; b < m; b++) dp[b] = nextDp[b];
      }
      const closeTbl = edges[n - 1];
      for (let a = 0; a < m; a++) {
        const tot = dp[a] + closeTbl[a * m + s0];
        if (tot < bestTime) {
          bestTime = tot;
          if (needStates) {
            const idxs = new Array(n);
            idxs[n - 1] = a;
            for (let step = n - 2; step >= 0; step--) {
              idxs[step] = back[step][idxs[step + 1]];
            }
            bestStates = idxs;
          }
        }
      }
    }
    return { time: bestTime, states: bestStates };
  }

  // Sliding-window open-loop subtour lower bound L_w(Sigma, H_{k,l})
  // from Faigl, Vana, and Drchal (IROS 2020, Eqs. 4-5, Algorithm 2).
  // Keys are strictly directed because a_max != |a_min| breaks reversal symmetry.
  function makeWindowEvaluator(getEdge, m) {
    const cache = new Map();
    let cacheHits = 0;
    let cacheMisses = 0;
    const dp = new Float64Array(m);
    const nextDp = new Float64Array(m);

    function subtourCost(order, startIdx, w) {
      const n = order.length;
      let key = '';
      for (let k = 0; k <= w; k++) {
        key += (k ? ',' : '') + order[(startIdx + k) % n];
      }
      const cached = cache.get(key);
      if (cached !== undefined) {
        cacheHits++;
        return cached;
      }
      cacheMisses++;
      dp.fill(0);
      for (let step = 0; step < w; step++) {
        const u = order[(startIdx + step) % n];
        const v = order[(startIdx + step + 1) % n];
        const tbl = getEdge(u, v);
        nextDp.fill(Infinity);
        for (let a = 0; a < m; a++) {
          const da = dp[a];
          if (!Number.isFinite(da)) continue;
          const off = a * m;
          for (let b = 0; b < m; b++) {
            const val = da + tbl[off + b];
            if (val < nextDp[b]) nextDp[b] = val;
          }
        }
        for (let b = 0; b < m; b++) dp[b] = nextDp[b];
      }
      let best = Infinity;
      for (let b = 0; b < m; b++) {
        if (dp[b] < best) best = dp[b];
      }
      cache.set(key, best);
      return best;
    }

    function lowerBound(order, w) {
      const n = order.length;
      let sum = 0;
      for (let i = 0; i < n; i++) {
        sum += subtourCost(order, i, w);
      }
      return sum / w;
    }

    return {
      lowerBound: lowerBound,
      stats: () => ({ cacheHits: cacheHits, cacheMisses: cacheMisses, cacheSize: cache.size }),
    };
  }

  // VNS Shake operators from Faigl, Vana, and Drchal (IROS 2020, Sec. IV):
  // pathMove moves a contiguous subsequence; pathExchange swaps two non-overlapping subsequences.
  function pathMove(order, rng) {
    const n = order.length;
    if (n < 4) return order.slice();
    const len = 1 + Math.floor(rng() * Math.max(1, Math.floor(n / 2)));
    const start = Math.floor(rng() * (n - len + 1));
    const seg = order.slice(start, start + len);
    const rest = order.slice(0, start).concat(order.slice(start + len));
    const dst = Math.floor(rng() * (rest.length + 1));
    return rest.slice(0, dst).concat(seg, rest.slice(dst));
  }

  function pathExchange(order, rng) {
    const n = order.length;
    if (n < 4) return order.slice();
    const a = Math.floor(rng() * n);
    const b = Math.floor(rng() * n);
    const i1 = Math.min(a, b);
    const i2 = Math.max(a, b);
    if (i2 - i1 < 2) return pathMove(order, rng);
    const maxL1 = Math.max(1, Math.floor((i2 - i1) / 2));
    const l1 = 1 + Math.floor(rng() * maxL1);
    const maxL2 = Math.max(1, Math.min(n - i2, Math.floor(n / 3)));
    const l2 = 1 + Math.floor(rng() * maxL2);
    const s1 = order.slice(i1, i1 + l1);
    const s2 = order.slice(i2, i2 + l2);
    return order
      .slice(0, i1)
      .concat(s2, order.slice(i1 + l1, i2), s1, order.slice(i2 + l2));
  }

  // VNS Local Search operators from Faigl, Vana, and Drchal (IROS 2020, Sec. IV):
  // onePointMove relocates one target; onePointExchange swaps two targets.
  function onePointMove(order, rng) {
    const n = order.length;
    const i = Math.floor(rng() * n);
    let j = Math.floor(rng() * (n - 1));
    if (j >= i) j++;
    const out = order.slice();
    const [node] = out.splice(i, 1);
    out.splice(j, 0, node);
    return out;
  }

  function onePointExchange(order, rng) {
    const n = order.length;
    const i = Math.floor(rng() * n);
    let j = Math.floor(rng() * (n - 1));
    if (j >= i) j++;
    const out = order.slice();
    const tmp = out[i];
    out[i] = out[j];
    out[j] = tmp;
    return out;
  }

  function twoOptReverse(order, rng) {
    const n = order.length;
    if (n < 4) return onePointExchange(order, rng);
    let i = 1 + Math.floor(rng() * (n - 2));
    let j = i + 1 + Math.floor(rng() * (n - 1 - i));
    return order.slice(0, i).concat(order.slice(i, j + 1).reverse(), order.slice(j + 1));
  }

  // Best-insertion initialization (Kucerova et al., IROS 2021, Sec. IV, Alg. 1 line 2):
  // starts from 3 targets and greedily inserts remaining targets at minimum added cost.
  function bestInsertionInit(targets, rng, getMinEdgeCost) {
    const n = targets.length;
    if (n <= 3) return Array.from({ length: n }, (_, i) => i);
    const pool = Array.from({ length: n }, (_, i) => i);
    // Shuffle pool deterministically for initial 3 targets (or preserve 0 first for canonical cycle)
    for (let i = n - 1; i > 0; i--) {
      const j = Math.floor(rng() * (i + 1));
      const tmp = pool[i];
      pool[i] = pool[j];
      pool[j] = tmp;
    }
    const order = pool.slice(0, 3);
    const remaining = pool.slice(3);
    while (remaining.length) {
      let best = null;
      for (let ri = 0; ri < remaining.length; ri++) {
        const cand = remaining[ri];
        for (let pos = 0; pos < order.length; pos++) {
          const u = order[pos];
          const v = order[(pos + 1) % order.length];
          const delta = getMinEdgeCost(u, cand) + getMinEdgeCost(cand, v) - getMinEdgeCost(u, v);
          if (!best || delta < best.delta) {
            best = { delta: delta, cand: cand, pos: pos + 1, ri: ri };
          }
        }
      }
      order.splice(best.pos, 0, best.cand);
      remaining.splice(best.ri, 1);
    }
    return order;
  }

  function canonicalizeCycle(order) {
    const idx = order.indexOf(0);
    if (idx <= 0) return order.slice();
    return order.slice(idx).concat(order.slice(0, idx));
  }

  function solveVsTsp(opts) {
    const targets = opts.targets;
    const vMin = opts.vMin !== undefined ? opts.vMin : 30.0;
    const vMax = opts.vMax !== undefined ? opts.vMax : 67.0;
    const aMax = opts.aMax !== undefined ? opts.aMax : 2.0;
    const dMax = opts.dMax !== undefined ? opts.dMax : 3.0;
    const phiMaxDeg = opts.phiMaxDeg !== undefined ? opts.phiMaxDeg : 60.0;
    const nHeadings = opts.nHeadings || 8;
    const nSpeeds = opts.nSpeeds || 3;
    const mode = opts.mode || 'variable'; // 'variable' | 'fixed_min' | 'fixed_max' | 'const_min'
    const vnsIters = opts.vnsIters !== undefined ? opts.vnsIters : 12;
    const seed = opts.seed !== undefined ? opts.seed : 42;
    const exactSmall = opts.exactSmall !== undefined ? opts.exactSmall : true;

    const n = targets.length;
    if (n < 2) return null;
    const latAccel = lateralAccel(phiMaxDeg);
    const rMin = radiusForSpeed(vMin, latAccel);
    const rMax = radiusForSpeed(vMax, latAccel);

    let speeds;
    let allowStraightAccel = true;
    if (mode === 'fixed_min') {
      // Kucerova et al. (IROS 2021) Sec. V-A: turns at vMin (rMin), straight acceleration allowed.
      speeds = [vMin];
      allowStraightAccel = true;
    } else if (mode === 'const_min') {
      // Pure constant-speed Dubins TSP at vMin everywhere.
      speeds = [vMin];
      allowStraightAccel = false;
    } else if (mode === 'fixed_max') {
      speeds = [vMax];
      allowStraightAccel = true;
    } else {
      if (nSpeeds <= 1 || Math.abs(vMax - vMin) < 1e-9) {
        speeds = [vMin];
      } else {
        speeds = Array.from(
          { length: nSpeeds },
          (_, i) => vMin + ((vMax - vMin) * i) / (nSpeeds - 1)
        );
      }
      allowStraightAccel = true;
    }

    // When speed is fixed (l = 1), use at least 16 headings internally (m <= 16 is still
    // much faster than variable mode's m = 40) to prevent 2*pi*r_max loop quantization.
    const effHeadings = speeds.length === 1 ? Math.max(nHeadings, 16) : nHeadings;
    const headings = Array.from({ length: effHeadings }, (_, i) => (TAU * i) / effHeadings);
    const stateList = [];
    for (let hi = 0; hi < headings.length; hi++) {
      for (let vi = 0; vi < speeds.length; vi++) {
        stateList.push({ th: headings[hi], v: speeds[vi] });
      }
    }
    const m = stateList.length;

    // Precompute / lazily cache flat Float64Array(m*m) travel-time matrices G[u, v].
    const edgeCache = new Map();
    const minEdgeCache = new Map();
    function getEdge(u, v) {
      const key = u * 1024 + v;
      let tbl = edgeCache.get(key);
      if (!tbl) {
        const pu = targets[u];
        const pv = targets[v];
        tbl = new Float64Array(m * m);
        let minVal = Infinity;
        for (let a = 0; a < m; a++) {
          const sa = stateList[a];
          const p0 = { x: pu.x, y: pu.y, th: sa.th };
          const off = a * m;
          for (let b = 0; b < m; b++) {
            const sb = stateList[b];
            const t = fastestCoupledLeg(
              p0,
              { x: pv.x, y: pv.y, th: sb.th },
              sa.v,
              sb.v,
              vMin,
              vMax,
              aMax,
              dMax,
              latAccel,
              allowStraightAccel
            ).time;
            tbl[off + b] = t;
            if (t < minVal) minVal = t;
          }
        }
        edgeCache.set(key, tbl);
        minEdgeCache.set(key, minVal);
      }
      return tbl;
    }

    function getMinEdgeCost(u, v) {
      const key = u * 1024 + v;
      let val = minEdgeCache.get(key);
      if (val === undefined) {
        getEdge(u, v);
        val = minEdgeCache.get(key);
      }
      return val;
    }

    // Window sizes W = {1, 2, 4} truncated to < n (Faigl et al. IROS 2020 Alg. 2).
    const windows = [];
    for (let w = 1; w < n && windows.length < 3; w *= 2) windows.push(w);
    const winEval = makeWindowEvaluator(getEdge, m);

    let rejectedCount = 0;
    let exactEvalCount = 0;

    // Algorithm 2 (Faigl, Vana, and Drchal, IROS 2020): Fast Sequence Rejection.
    // Returns true if candSeq is provably worse than refSeq (or refSeq's window bound
    // exceeds bestExactTime), avoiding O(n*m^3) full DP calls.
    function fastReject(candSeq, refSeq, bestExactTime) {
      let maxIdx = windows.length - 1;
      const refBounds = new Array(windows.length);
      for (let i = 0; i < windows.length; i++) {
        refBounds[i] = winEval.lowerBound(refSeq, windows[i]);
        if (refBounds[i] > bestExactTime + 1e-9) {
          maxIdx = i;
          break;
        }
      }
      const refCap = refBounds[maxIdx];
      for (let j = 0; j <= maxIdx; j++) {
        const candLb = winEval.lowerBound(candSeq, windows[j]);
        if (candLb > refCap + 1e-9) {
          rejectedCount++;
          return true;
        }
      }
      return false;
    }

    // Exact Euclidean Held-Karp tour seed (n <= 12) for strong VNS initialization
    function heldKarpEuclidOrder() {
      if (n > 12 || n < 3) return null;
      const dist = Array.from({ length: n }, (_, i) =>
        Array.from({ length: n }, (_, j) => Math.hypot(targets[i].x - targets[j].x, targets[i].y - targets[j].y))
      );
      const mm = n - 1, numMasks = 1 << mm;
      const dp = new Float64Array(numMasks * mm).fill(1e18);
      const par = new Int32Array(numMasks * mm).fill(-1);
      for (let i = 0; i < mm; i++) dp[(1 << i) * mm + i] = dist[0][i + 1];
      for (let mask = 1; mask < numMasks; mask++) {
        for (let u = 0; u < mm; u++) {
          if (!(mask & (1 << u))) continue;
          const cur = dp[mask * mm + u];
          if (cur >= 1e17) continue;
          for (let v = 0; v < mm; v++) {
            if (mask & (1 << v)) continue;
            const nm = mask | (1 << v);
            const c = cur + dist[u + 1][v + 1];
            if (c < dp[nm * mm + v]) { dp[nm * mm + v] = c; par[nm * mm + v] = u; }
          }
        }
      }
      const full = numMasks - 1;
      let bestU = 0, bestC = 1e18;
      for (let u = 0; u < mm; u++) {
        const c = dp[full * mm + u] + dist[u + 1][0];
        if (c < bestC) { bestC = c; bestU = u; }
      }
      const ord = [0], rev = [];
      let cm = full, cu = bestU;
      while (cu >= 0) { rev.push(cu + 1); const pu = par[cm * mm + cu]; cm ^= (1 << cu); cu = pu; }
      for (let i = rev.length - 1; i >= 0; i--) ord.push(rev[i]);
      return ord;
    }

    // Track top distinct visiting orders discovered during search for continuous polishing
    const orderPool = new Map();
    function recordOrder(ord, t) {
      if (!Number.isFinite(t)) return;
      const can = canonicalizeCycle(ord);
      const key = can.join(',');
      const ex = orderPool.get(key);
      if (!ex || t < ex.time) orderPool.set(key, { order: can, time: t });
    }

    const rng = makeRng(seed);
    let bestOrder;
    let bestExact;

    // For small instances (n <= 5), evaluate all (n-1)! <= 24 cyclic orders directly.
    if (exactSmall && n <= 5) {
      const rest = Array.from({ length: n - 1 }, (_, i) => i + 1);
      bestOrder = [0].concat(rest);
      bestExact = exactClosedTour(bestOrder, getEdge, m, true);
      exactEvalCount++;
      recordOrder(bestOrder, bestExact.time);
      function permute(arr, l) {
        if (l === arr.length) {
          const cand = [0].concat(arr);
          const res = exactClosedTour(cand, getEdge, m, false);
          exactEvalCount++;
          recordOrder(cand, res.time);
          if (res.time < bestExact.time - 1e-9) {
            bestOrder = cand.slice();
            bestExact = exactClosedTour(bestOrder, getEdge, m, true);
          }
          return;
        }
        for (let i = l; i < arr.length; i++) {
          const tmp = arr[l];
          arr[l] = arr[i];
          arr[i] = tmp;
          permute(arr, l + 1);
          arr[i] = arr[l];
          arr[l] = tmp;
        }
      }
      permute(rest, 0);
    } else {
      // Algorithm 1 (Kucerova, Vana, and Faigl, IROS 2021):
      // 1) Best-insertion initialization + exact Held-Karp Euclidean seeds (both orientations)
      bestOrder = canonicalizeCycle(bestInsertionInit(targets, rng, getMinEdgeCost));
      bestExact = exactClosedTour(bestOrder, getEdge, m, true);
      exactEvalCount++;
      recordOrder(bestOrder, bestExact.time);

      const hk = heldKarpEuclidOrder();
      if (hk) {
        for (const seedOrd of [hk, [0].concat(hk.slice(1).reverse())]) {
          const res = exactClosedTour(seedOrd, getEdge, m, false);
          exactEvalCount++;
          recordOrder(seedOrd, res.time);
          if (res.time < bestExact.time - 1e-7) {
            bestOrder = canonicalizeCycle(seedOrd);
            bestExact = exactClosedTour(bestOrder, getEdge, m, true);
          }
        }
      }

      // Deterministic 2-opt and 1-point warm pass using fast sequence rejection first
      let warmImproved = true;
      let warmPass = 0;
      while (warmImproved && warmPass < 3) {
        warmImproved = false;
        warmPass++;
        for (let i = 1; i < n - 1; i++) {
          for (let j = i + 1; j < n; j++) {
            const cand = bestOrder
              .slice(0, i)
              .concat(bestOrder.slice(i, j + 1).reverse(), bestOrder.slice(j + 1));
            if (fastReject(cand, bestOrder, bestExact.time)) continue;
            const res = exactClosedTour(cand, getEdge, m, false);
            exactEvalCount++;
            recordOrder(cand, res.time);
            if (res.time < bestExact.time - 1e-7) {
              bestOrder = canonicalizeCycle(cand);
              bestExact = exactClosedTour(bestOrder, getEdge, m, true);
              warmImproved = true;
            }
          }
        }
        // Single-target relocate warm pass
        for (let i = 1; i < n; i++) {
          for (let j = 1; j < n; j++) {
            if (i === j) continue;
            const cand = bestOrder.slice();
            const [node] = cand.splice(i, 1);
            cand.splice(j, 0, node);
            if (fastReject(cand, bestOrder, bestExact.time)) continue;
            const res = exactClosedTour(cand, getEdge, m, false);
            exactEvalCount++;
            recordOrder(cand, res.time);
            if (res.time < bestExact.time - 1e-7) {
              bestOrder = canonicalizeCycle(cand);
              bestExact = exactClosedTour(bestOrder, getEdge, m, true);
              warmImproved = true;
            }
          }
        }
      }

      // 2) Randomized VNS loop: shake (pathMove / pathExchange) + localSearch (onePointMove / onePointExchange)
      const lsSamples = Math.min(n * n, 64);
      for (let it = 0; it < vnsIters; it++) {
        let curr = it % 2 === 0 ? pathMove(bestOrder, rng) : pathExchange(bestOrder, rng);
        let currRef = curr;
        // Randomized local search neighborhood with Fast Sequence Rejection
        for (let s = 0; s < lsSamples; s++) {
          const r = rng();
          const cand =
            r < 0.45
              ? onePointMove(curr, rng)
              : r < 0.85
                ? onePointExchange(curr, rng)
                : twoOptReverse(curr, rng);
          if (fastReject(cand, currRef, bestExact.time)) continue;
          const candLbMax = winEval.lowerBound(cand, windows[windows.length - 1]);
          const currLbMax = winEval.lowerBound(curr, windows[windows.length - 1]);
          if (candLbMax < currLbMax - 1e-9) {
            curr = cand;
            currRef = cand;
          } else {
            const res = exactClosedTour(cand, getEdge, m, false);
            exactEvalCount++;
            recordOrder(cand, res.time);
            if (res.time < bestExact.time - 1e-7) {
              bestOrder = canonicalizeCycle(cand);
              bestExact = exactClosedTour(bestOrder, getEdge, m, true);
              curr = bestOrder.slice();
              currRef = bestOrder;
            }
          }
        }
        // Final exact check on local-search survivor curr (Algorithm 1 lines 6-8)
        if (!fastReject(curr, bestOrder, bestExact.time)) {
          const res = exactClosedTour(curr, getEdge, m, false);
          exactEvalCount++;
          recordOrder(curr, res.time);
          if (res.time < bestExact.time - 1e-7) {
            bestOrder = canonicalizeCycle(curr);
            bestExact = exactClosedTour(bestOrder, getEdge, m, true);
          }
        }
      }
    }

    // Continuous multi-scale refinement of (theta_0..theta_{n-1}, v_0..v_{n-1}) over
    // top candidate orders, eliminating heading/speed discretization gaps and 2*pi*r loops.
    const continuousRefine = opts.continuousRefine !== false;
    const isFixedSpeed = mode !== 'variable';
    const fixedV = mode === 'fixed_max' ? vMax : vMin;

    function polishContinuous(ord, initThs, initVs) {
      const ths = initThs.slice();
      const vs = initVs.slice();
      const legTime = (k) => {
        const kn = (k + 1) % n;
        const pu = targets[ord[k]], pv = targets[ord[kn]];
        return fastestCoupledLeg(
          { x: pu.x, y: pu.y, th: ths[k] },
          { x: pv.x, y: pv.y, th: ths[kn] },
          vs[k], vs[kn], vMin, vMax, aMax, dMax, latAccel, allowStraightAccel
        ).time;
      };
      const pairCost = (k) => legTime((k + n - 1) % n) + legTime(k);
      const tripleCost = (k) => legTime((k + n - 1) % n) + legTime(k) + legTime((k + 1) % n);

      const vSpan = Math.max(1e-6, vMax - vMin);
      const vMid = 0.5 * (vMin + vMax);
      for (const sc of [1.0, 0.4, 0.15, 0.05, 0.015, 0.004]) {
        const thStep = 0.35 * sc;
        const vStep = 0.22 * vSpan * sc;
        for (let pass = 0; pass < 4; pass++) {
          let imp = false;
          for (let k = 0; k < n; k++) {
            let cur = pairCost(k);
            if (sc >= 0.99 && pass === 0) {
              // 16-heading global kick (plus speed kicks in variable mode) to escape 2*pi*r loop basins
              let bTh = ths[k], bV = vs[k];
              const tryVs = isFixedSpeed ? [fixedV] : [bV, vMin, vMid, vMax];
              for (let vi = 0; vi < tryVs.length; vi++) {
                vs[k] = tryVs[vi];
                for (let a = 0; a < 16; a++) {
                  ths[k] = (TAU * a) / 16;
                  const c = pairCost(k);
                  if (c < cur - 1e-7) { cur = c; bTh = ths[k]; bV = vs[k]; imp = true; }
                }
              }
              ths[k] = bTh; vs[k] = bV;
            } else {
              const oTh = ths[k];
              for (const dir of [1, -1]) {
                ths[k] = mod2pi(oTh + dir * thStep);
                const c = pairCost(k);
                if (c < cur - 1e-7) { cur = c; imp = true; break; }
                ths[k] = oTh;
              }
              if (!isFixedSpeed) {
                const oV = vs[k];
                for (const dir of [1, -1]) {
                  const nv = Math.max(vMin, Math.min(vMax, oV + dir * vStep));
                  if (Math.abs(nv - oV) < 1e-9) continue;
                  vs[k] = nv;
                  const c = pairCost(k);
                  if (c < cur - 1e-7) { cur = c; imp = true; break; }
                  vs[k] = oV;
                }
                // Coupled (th_k, v_k) diagonal move
                const oTh2 = ths[k], oV2 = vs[k];
                for (const [dt, dv] of [[1, 1], [1, -1], [-1, 1], [-1, -1]]) {
                  const nv = Math.max(vMin, Math.min(vMax, oV2 + dv * vStep));
                  ths[k] = mod2pi(oTh2 + dt * thStep);
                  vs[k] = nv;
                  const c = pairCost(k);
                  if (c < cur - 1e-7) { cur = c; imp = true; break; }
                  ths[k] = oTh2; vs[k] = oV2;
                }
              }
            }
            // Coupled adjacent heading move (th_k, th_{k+1}) on medium/coarse scales
            if (sc >= 0.04) {
              const kn = (k + 1) % n;
              let tri = tripleCost(k);
              const o1 = ths[k], o2 = ths[kn];
              for (const [d1, d2] of [[1, 1], [-1, -1], [1, -1], [-1, 1]]) {
                ths[k] = mod2pi(o1 + d1 * thStep);
                ths[kn] = mod2pi(o2 + d2 * thStep);
                const c = tripleCost(k);
                if (c < tri - 1e-7) { tri = c; imp = true; break; }
                ths[k] = o1; ths[kn] = o2;
              }
            }
          }
          if (!imp) break;
        }
      }
      let tot = 0;
      for (let k = 0; k < n; k++) tot += legTime(k);
      return { time: tot, ths: ths, vs: vs };
    }

    function geomStartForOrder(ord, vInit) {
      const ths = new Array(n);
      const vs = new Array(n).fill(vInit);
      for (let k = 0; k < n; k++) {
        const prev = targets[ord[(k + n - 1) % n]];
        const cur = targets[ord[k]];
        const next = targets[ord[(k + 1) % n]];
        const d1 = Math.hypot(cur.x - prev.x, cur.y - prev.y);
        const d2 = Math.hypot(next.x - cur.x, next.y - cur.y);
        const ux = (d1 > 1e-9 ? (cur.x - prev.x) / d1 : 0) + (d2 > 1e-9 ? (next.x - cur.x) / d2 : 0);
        const uy = (d1 > 1e-9 ? (cur.y - prev.y) / d1 : 0) + (d2 > 1e-9 ? (next.y - cur.y) / d2 : 0);
        ths[k] = mod2pi(Math.hypot(ux, uy) > 1e-6 ? Math.atan2(uy, ux) : Math.atan2(next.y - cur.y, next.x - cur.x));
      }
      return { ths: ths, vs: vs };
    }

    let finalOrder = bestOrder;
    let finalThs = bestExact.states.map((si) => stateList[si].th);
    let finalVs = bestExact.states.map((si) => stateList[si].v);
    let finalTime = bestExact.time;

    if (continuousRefine) {
      const topList = Array.from(orderPool.values()).sort((a, b) => a.time - b.time);
      // For n <= 5, polish all <= 24 cyclic orders with geometric starts so k=8
      // discretization loops never rank the true optimal order out of topK.
      const quickLimit = vnsIters <= 4 ? 3 : (n <= 5 ? topList.length : Math.min(12, topList.length));
      const vMidInit = 0.5 * (vMin + vMax);

      // Ensure Euclidean Held-Karp (both orientations) are always in the polished pool
      if (n > 5 && n <= 12) {
        const hk2 = heldKarpEuclidOrder();
        if (hk2) {
          for (const hOrd of [hk2, [0].concat(hk2.slice(1).reverse())]) {
            const key = canonicalizeCycle(hOrd).join(',');
            if (!topList.slice(0, quickLimit).some((x) => x.order.join(',') === key)) {
              topList.splice(Math.min(2, topList.length), 0, { order: canonicalizeCycle(hOrd), time: Infinity });
            }
          }
        }
      }

      const maxPol = Math.min(quickLimit, topList.length);
      for (let ci = 0; ci < maxPol; ci++) {
        const ord = topList[ci].order;
        if (ci < 6) {
          const dpRes = ci === 0 && ord.join(',') === bestOrder.join(',')
            ? bestExact
            : exactClosedTour(ord, getEdge, m, true);
          if (dpRes.states) {
            const p1 = polishContinuous(
              ord,
              dpRes.states.map((si) => stateList[si].th),
              dpRes.states.map((si) => stateList[si].v)
            );
            if (p1.time < finalTime - 1e-7) {
              finalTime = p1.time; finalOrder = ord; finalThs = p1.ths; finalVs = p1.vs;
            }
          }
        }
        // Geometric chord-bisector starts (at vMin and vMax in variable mode) break
        // any discrete heading-quantization 2*pi*r loop basins.
        const gStart1 = geomStartForOrder(ord, isFixedSpeed ? fixedV : vMin);
        const p2 = polishContinuous(ord, gStart1.ths, gStart1.vs);
        if (p2.time < finalTime - 1e-7) {
          finalTime = p2.time; finalOrder = ord; finalThs = p2.ths; finalVs = p2.vs;
        }
        if (!isFixedSpeed && ci < 6) {
          const gStart2 = geomStartForOrder(ord, vMidInit);
          const p3 = polishContinuous(ord, gStart2.ths, gStart2.vs);
          if (p3.time < finalTime - 1e-7) {
            finalTime = p3.time; finalOrder = ord; finalThs = p3.ths; finalVs = p3.vs;
          }
        }
      }

      // Fine 12-heading cyclic DP + continuous polish on top 2 orders in variable mode
      // to catch narrow multi-turn speed/heading combinations missed by k=8.
      if (!isFixedSpeed && vnsIters > 4 && effHeadings < 12) {
        const fineH = Array.from({ length: 12 }, (_, i) => (TAU * i) / 12);
        const fineSt = [];
        for (let hi = 0; hi < fineH.length; hi++) {
          for (let vi = 0; vi < speeds.length; vi++) fineSt.push({ th: fineH[hi], v: speeds[vi] });
        }
        const fm = fineSt.length;
        const fineEdgeCache = new Map();
        const getFineEdge = (u, v) => {
          const key = u * 1024 + v;
          let tbl = fineEdgeCache.get(key);
          if (!tbl) {
            const pu = targets[u], pv = targets[v];
            tbl = new Float64Array(fm * fm);
            for (let a = 0; a < fm; a++) {
              const sa = fineSt[a], off = a * fm;
              const p0 = { x: pu.x, y: pu.y, th: sa.th };
              for (let b = 0; b < fm; b++) {
                const sb = fineSt[b];
                tbl[off + b] = fastestCoupledLeg(p0, { x: pv.x, y: pv.y, th: sb.th }, sa.v, sb.v, vMin, vMax, aMax, dMax, latAccel, allowStraightAccel).time;
              }
            }
            fineEdgeCache.set(key, tbl);
          }
          return tbl;
        };
        const fineOrds = [finalOrder];
        for (let ci = 0; ci < topList.length && fineOrds.length < 3; ci++) {
          const k = topList[ci].order.join(',');
          if (!fineOrds.some((o) => o.join(',') === k)) fineOrds.push(topList[ci].order);
        }
        for (let fi = 0; fi < fineOrds.length; fi++) {
          const ord = fineOrds[fi];
          const dpF = exactClosedTour(ord, getFineEdge, fm, true);
          if (dpF.states) {
            const pf = polishContinuous(ord, dpF.states.map((si) => fineSt[si].th), dpF.states.map((si) => fineSt[si].v));
            if (pf.time < finalTime - 1e-7) {
              finalTime = pf.time; finalOrder = ord; finalThs = pf.ths; finalVs = pf.vs;
            }
          }
        }
      }
    }

    // Retrieve exact trajectory segments along finalOrder and continuous (finalThs, finalVs)
    const legs = [];
    let totalLength = 0;
    let verifiedTime = 0;
    for (let k = 0; k < n; k++) {
      const u = finalOrder[k];
      const v = finalOrder[(k + 1) % n];
      const kn = (k + 1) % n;
      const p0 = { x: targets[u].x, y: targets[u].y, th: finalThs[k] };
      const p1 = { x: targets[v].x, y: targets[v].y, th: finalThs[kn] };
      const leg = fastestCoupledLeg(
        p0,
        p1,
        finalVs[k],
        finalVs[kn],
        vMin,
        vMax,
        aMax,
        dMax,
        latAccel,
        allowStraightAccel
      );
      totalLength += leg.path.length;
      verifiedTime += leg.time;
      legs.push({ p0: p0, p1: p1, vIn: finalVs[k], vOut: finalVs[kn], time: leg.time, path: leg.path, profile: leg.profile });
    }

    const wStats = winEval.stats();
    return {
      mode: mode,
      order: finalOrder,
      states: bestExact.states,
      totalTime: verifiedTime,
      totalLength: totalLength,
      rMin: rMin,
      rMax: rMax,
      legs: legs,
      aMax: aMax,
      dMax: dMax,
      vMin: vMin,
      vMax: vMax,
      latAccel: latAccel,
      nHeadings: nHeadings,
      nSpeeds: speeds.length,
      vnsStats: {
        rejected: rejectedCount,
        exactEvals: exactEvalCount,
        windowCacheHits: wStats.cacheHits,
        windowCacheSize: wStats.cacheSize,
      },
    };
  }

  // Backward-compatible wrapper preserving fastestLeg signature if called externally
  function fastestLeg(p0, p1, vIn, vOut, _radii, vMin, vMax, aMax, dMax, latAccel) {
    return fastestCoupledLeg(p0, p1, vIn, vOut, vMin, vMax, aMax, dMax, latAccel, true);
  }

  global.VariableSpeedTSP = {
    TAU: TAU,
    G_ACCEL: G_ACCEL,
    lateralAccel: lateralAccel,
    speedForRadius: speedForRadius,
    radiusForSpeed: radiusForSpeed,
    cscMultiRadius: cscMultiRadius,
    segmentMinTime: segmentMinTime,
    legMinTime: legMinTime,
    fastestCoupledLeg: fastestCoupledLeg,
    fastestLeg: fastestLeg,
    sampleLegWithSpeed: sampleLegWithSpeed,
    exactClosedTour: exactClosedTour,
    makeWindowEvaluator: makeWindowEvaluator,
    solveVsTsp: solveVsTsp,
  };
})(typeof window !== 'undefined' ? window : globalThis);
