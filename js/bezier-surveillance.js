/*
 * Surveillance planning with Bezier curves (planar case), following
 * J. Faigl and P. Vana, IEEE Robotics and Automation Letters 3(2):750-757, 2018,
 * doi:10.1109/LRA.2018.2789844.
 *
 * A growing ring of neurons (waypoints) adapts toward the sensing disks
 * (Sec. III). Each neuron carries a tangent angle and two handle lengths, so the
 * ring is a closed G1 chain of cubic Bezier curves. After the learning epochs,
 * candidate visiting orders (the learned ring, Held-Karp orders for small n,
 * and 2-opt swaps) are refined by multi-scale full-tour optimization over
 * waypoint disk positions, tangent headings, and handle lengths using the exact
 * velocity profile of Sec. II-A.
 *
 * This is a new JavaScript implementation from the paper. The authors' C++ code
 * is at https://github.com/comrob/cetsp-bezier-gsoa.
 */
(function (global) {
  'use strict';

  const MU = 0.5;            // learning rate (paper)
  const ALPHA = 0.1;         // gain decreasing rate (paper)
  const EPOCHS = 100;        // maximum number of learning epochs (paper)
  const SAMPLES = 200;       // samples per Bezier curve (paper)
  const LIO_PASSES = 3;      // passes of the local optimization over the ring (paper)
  const LIO_MAX_ITER = 35;   // cap on hill-climbing iterations per neuron during epochs

  function rng(seed) {
    let s = (seed >>> 0) || 1;
    return () => {
      s = (s + 0x6D2B79F5) >>> 0;
      let t = Math.imul(s ^ (s >>> 15), 1 | s);
      t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
      return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
    };
  }

  const bases = {};
  function basis(n) {
    if (bases[n]) return bases[n];
    const B = [], D = [], E = [];
    for (let i = 0; i <= n; i++) {
      const t = i / n, s = 1 - t;
      B.push([s * s * s, 3 * s * s * t, 3 * s * t * t, t * t * t]);
      D.push([3 * s * s, 6 * s * t, 3 * t * t]);
      E.push([6 * s, 6 * t]);
    }
    return (bases[n] = { B, D, E });
  }

  // Control points of the curve from neuron a to neuron b, Eqs. (13)-(14).
  function controlPoints(a, b) {
    return {
      p0: { x: a.x, y: a.y },
      p1: { x: a.x + a.la * Math.cos(a.th), y: a.y + a.la * Math.sin(a.th) },
      p2: { x: b.x - b.lb * Math.cos(b.th), y: b.y - b.lb * Math.sin(b.th) },
      p3: { x: b.x, y: b.y },
    };
  }

  /*
   * Travel time estimate (Sec. II-A, horizontal motion only) along the chain of
   * curves through `nodes`. Speeds at the two ends are v0 and v1; interior
   * neurons with `depot` set are passed at zero speed.
   */
  let cap = 4096;
  let X = new Float64Array(cap), Y = new Float64Array(cap), K = new Float64Array(cap);
  let L = new Float64Array(cap), W = new Float64Array(cap);
  let STOP = new Uint8Array(cap);

  function grow(n) {
    if (n <= cap) return;
    while (cap < n) cap *= 2;
    X = new Float64Array(cap); Y = new Float64Array(cap); K = new Float64Array(cap);
    L = new Float64Array(cap); W = new Float64Array(cap);
    STOP = new Uint8Array(cap);
  }

  function profile(nodes, vMax, aMax, v0, v1, samples, wantPoints) {
    const bs = basis(samples);
    const segs = nodes.length - 1;
    grow(segs * (samples + 1) + 1);
    const tiny = vMax * 1e-5;
    let n = 0;
    for (let k = 0; k < segs; k++) {
      const c = controlPoints(nodes[k], nodes[k + 1]);
      const { p0, p1, p2, p3 } = c;
      const d0x = p1.x - p0.x, d0y = p1.y - p0.y;
      const d1x = p2.x - p1.x, d1y = p2.y - p1.y;
      const d2x = p3.x - p2.x, d2y = p3.y - p2.y;
      for (let i = 0; i <= samples; i++) {
        const B = bs.B[i], D = bs.D[i], E = bs.E[i];
        const x = B[0] * p0.x + B[1] * p1.x + B[2] * p2.x + B[3] * p3.x;
        const y = B[0] * p0.y + B[1] * p1.y + B[2] * p2.y + B[3] * p3.y;
        const dx = D[0] * d0x + D[1] * d1x + D[2] * d2x;
        const dy = D[0] * d0y + D[1] * d1y + D[2] * d2y;
        const ex = E[0] * (d1x - d0x) + E[1] * (d2x - d1x);
        const ey = E[0] * (d1y - d0y) + E[1] * (d2y - d1y);
        const sp = Math.sqrt(dx * dx + dy * dy);
        const kap = sp > 1e-9 ? Math.abs(dx * ey - dy * ex) / (sp * sp * sp) : 0;
        const stop = i === 0 && k > 0 && nodes[k].depot ? 1 : 0;
        if (n > 0 && (x - X[n - 1]) * (x - X[n - 1]) + (y - Y[n - 1]) * (y - Y[n - 1]) <= tiny * tiny) {
          if (kap > K[n - 1]) K[n - 1] = kap;
          if (stop) STOP[n - 1] = 1;
          continue;
        }
        X[n] = x; Y[n] = y; K[n] = kap; STOP[n] = stop; n++;
      }
    }

    for (let i = 0; i < n - 1; i++) {
      const dx = X[i + 1] - X[i], dy = Y[i + 1] - Y[i];
      L[i] = Math.sqrt(dx * dx + dy * dy);
    }
    const sharp = Math.cos(0.5);
    for (let i = 1; i < n - 1; i++) {
      const dot = (X[i] - X[i - 1]) * (X[i + 1] - X[i]) + (Y[i] - Y[i - 1]) * (Y[i + 1] - Y[i]);
      if (dot >= sharp * L[i] * L[i - 1]) continue;
      const est = 2 * Math.acos(Math.max(-1, dot / (L[i] * L[i - 1]))) / (L[i] + L[i - 1]);
      if (est > 2 * K[i] + 1e-3) K[i] = est;
    }

    const w2 = vMax * vMax, a2 = aMax * aMax;
    for (let i = 0; i < n; i++) {
      let w = K[i] > 0 ? Math.min(w2, aMax / K[i]) : w2;
      if (STOP[i]) w = 0;
      W[i] = w;
    }
    W[0] = Math.min(W[0], v0 * v0);
    W[n - 1] = Math.min(W[n - 1], v1 * v1);

    const limit = (from, to, ds) => {
      const wf = W[from], an = K[from] * wf;
      let w = wf + 2 * ds * Math.sqrt(Math.max(0, a2 - an * an));
      const c = 0.5 / ds, k2 = K[to] * K[to], c2 = c * c;
      const disc = a2 * (k2 + c2) - k2 * c2 * wf * wf;
      if (disc >= 0) {
        const root = (c2 * wf + Math.sqrt(disc)) / (k2 + c2);
        if (root < w) w = root;
      }
      if (w < W[to] - 1e-11 * w2) { W[to] = w; return true; }
      return false;
    };
    for (let sweep = 0; sweep < 20; sweep++) {
      let changed = false;
      for (let i = 0; i < n - 1; i++) if (limit(i, i + 1, L[i])) changed = true;
      for (let i = n - 1; i > 0; i--) if (limit(i, i - 1, L[i - 1])) changed = true;
      if (!changed) break;
    }

    let time = 0, length = 0;
    for (let i = 0; i < n - 1; i++) {
      const s = Math.sqrt(W[i]) + Math.sqrt(W[i + 1]);
      time += s > 0 ? 2 * L[i] / s : 2 * Math.sqrt(2 * L[i] / aMax);
      length += L[i];
    }
    if (!wantPoints) return time;

    const points = [];
    let t = 0, maxSpeed = 0, maxCurvature = 0;
    for (let i = 0; i < n; i++) {
      const v = Math.sqrt(W[i]);
      if (i) {
        const s = Math.sqrt(W[i - 1]) + v;
        t += s > 0 ? 2 * L[i - 1] / s : 2 * Math.sqrt(2 * L[i - 1] / aMax);
      }
      if (v > maxSpeed) maxSpeed = v;
      if (K[i] > maxCurvature) maxCurvature = K[i];
      points.push({ x: X[i], y: Y[i], v, t, kappa: K[i] });
    }
    return { time, length, points, maxSpeed, maxCurvature };
  }

  // Full closed tour: it starts and ends at the depot with zero speed.
  function tourProfile(ring, o, samples, wantPoints) {
    let d = ring.findIndex((n) => n.depot);
    if (d < 0) d = 0;
    const nodes = ring.slice(d).concat(ring.slice(0, d));
    nodes.push(nodes[0]);
    return profile(nodes, o.vMax, o.aMax, 0, 0, samples, wantPoints);
  }

  // Local iterative optimization during GSOA learning epochs (uses fast coarse sampling
  // so 100 interactive learning epochs stay snappy; full-tour 200-sample polish follows).
  function optimizeRing(ring, o) {
    const R = o.vMax * o.vMax / o.aMax;
    const span = Math.min(R, o.span);
    const steps = { th: 0.02 * Math.PI, la: 0.01 * span, lb: 0.01 * span };
    const minLen = 0.005 * span;
    const M = ring.length;
    const epochSamples = Math.min(o.samples, 20);
    for (let pass = 0; pass < 1; pass++) {
      for (let i = 0; i < M; i++) {
        const prev = ring[(i + M - 1) % M], cur = ring[i], next = ring[(i + 1) % M];
        const chain = [prev, cur, next];
        const v0 = prev.depot ? 0 : o.vMax, v1 = next.depot ? 0 : o.vMax;
        const cost = () => profile(chain, o.vMax, o.aMax, v0, v1, epochSamples, false);
        let best = cost();
        for (let it = 0; it < LIO_MAX_ITER; it++) {
          let changed = false;
          for (const key of ['th', 'la', 'lb']) {
            const old = cur[key];
            for (const dir of [1, -1]) {
              const cand = old + dir * steps[key];
              if (key !== 'th' && cand < minLen) continue;
              cur[key] = cand;
              const t = cost();
              if (t < best - 1e-9) { best = t; changed = true; break; }
              cur[key] = old;
            }
          }
          if (!changed) break;
        }
      }
    }
  }

  // ---- Exact Small-n Held-Karp Order Discovery + Rubber-Band Disk Initialization ----

  function heldKarpOrder(targets, shrink) {
    const n = targets.length;
    if (n <= 2) return targets.map((_, i) => i);
    const dist = Array.from({ length: n }, (_, i) =>
      Array.from({ length: n }, (_, j) => {
        if (i === j) return 0;
        const d = Math.hypot(targets[i].x - targets[j].x, targets[i].y - targets[j].y);
        const s = (i === 0 ? 0 : shrink) + (j === 0 ? 0 : shrink);
        return Math.max(0, d - s);
      })
    );
    const m = n - 1;
    const numMasks = 1 << m;
    const dp = new Float64Array(numMasks * m).fill(1e18);
    const par = new Int32Array(numMasks * m).fill(-1);
    for (let i = 0; i < m; i++) dp[(1 << i) * m + i] = dist[0][i + 1];
    for (let mask = 1; mask < numMasks; mask++) {
      for (let u = 0; u < m; u++) {
        if (!(mask & (1 << u))) continue;
        const cur = dp[mask * m + u];
        if (cur >= 1e17) continue;
        for (let v = 0; v < m; v++) {
          if (mask & (1 << v)) continue;
          const nm = mask | (1 << v);
          const cand = cur + dist[u + 1][v + 1];
          if (cand < dp[nm * m + v]) { dp[nm * m + v] = cand; par[nm * m + v] = u; }
        }
      }
    }
    const full = numMasks - 1;
    let bestU = 0, bestC = 1e18;
    for (let u = 0; u < m; u++) {
      const c = dp[full * m + u] + dist[u + 1][0];
      if (c < bestC) { bestC = c; bestU = u; }
    }
    const ord = [0];
    const rev = [];
    let cm = full, cu = bestU;
    while (cu >= 0) {
      rev.push(cu + 1);
      const pu = par[cm * m + cu];
      cm ^= (1 << cu);
      cu = pu;
    }
    for (let i = rev.length - 1; i >= 0; i--) ord.push(rev[i]);
    return ord;
  }

  function buildRubberBandRing(targets, ord, o) {
    const n = ord.length;
    const pts = ord.map((idx) => ({ x: targets[idx].x, y: targets[idx].y }));
    const delta = o.delta;
    if (delta > 1e-6) {
      for (let it = 0; it < 25; it++) {
        for (let k = 1; k < n; k++) {
          const prev = pts[k - 1], next = pts[(k + 1) % n], c = targets[ord[k]];
          const vx = next.x - prev.x, vy = next.y - prev.y;
          const v2 = vx * vx + vy * vy;
          let projX = 0.5 * (prev.x + next.x), projY = 0.5 * (prev.y + next.y);
          if (v2 > 1e-12) {
            const t = Math.max(0, Math.min(1, ((c.x - prev.x) * vx + (c.y - prev.y) * vy) / v2));
            projX = prev.x + t * vx; projY = prev.y + t * vy;
          }
          const dx = projX - c.x, dy = projY - c.y, d = Math.hypot(dx, dy);
          if (d <= delta) { pts[k].x = projX; pts[k].y = projY; }
          else { pts[k].x = c.x + dx * delta / d; pts[k].y = c.y + dy * delta / d; }
        }
      }
    }
    const R = o.vMax * o.vMax / o.aMax;
    const minLen = 0.005 * Math.min(R, o.span);
    const ring = [];
    for (let k = 0; k < n; k++) {
      const prev = pts[(k + n - 1) % n], cur = pts[k], next = pts[(k + 1) % n];
      const d1 = Math.hypot(cur.x - prev.x, cur.y - prev.y);
      const d2 = Math.hypot(next.x - cur.x, next.y - cur.y);
      const u1x = d1 > 1e-9 ? (cur.x - prev.x) / d1 : 1, u1y = d1 > 1e-9 ? (cur.y - prev.y) / d1 : 0;
      const u2x = d2 > 1e-9 ? (next.x - cur.x) / d2 : 1, u2y = d2 > 1e-9 ? (next.y - cur.y) / d2 : 0;
      let tx = u1x + u2x, ty = u1y + u2y;
      if (Math.hypot(tx, ty) < 1e-6) { tx = u2x; ty = u2y; }
      const th = k === 0 ? Math.atan2(u2y, u2x) : Math.atan2(ty, tx);
      const lb = Math.max(minLen, Math.min(0.45 * R, 0.28 * d1));
      const la = Math.max(minLen, Math.min(0.45 * R, 0.28 * d2));
      ring.push({ x: cur.x, y: cur.y, th, la, lb, target: ord[k], winner: true, depot: ord[k] === 0 });
    }
    return ring;
  }

  // Multi-scale full-tour joint optimization over (x, y, th, la, lb) of every waypoint.
  // Non-depot waypoints stay strictly inside their sensing disk |nu_i - s_i| <= delta.
  function optimizeFullTour(ring, targets, o, fineOnly, skipDepotScan) {
    const n = ring.length;
    const R = o.vMax * o.vMax / o.aMax;
    const scaleL = Math.min(R, o.span);
    const minH = 0.003 * scaleL;
    const maxH = Math.min(2.0 * R, 1.5 * o.span);
    const delta = o.delta;
    const diag = Math.SQRT1_2;
    const dirs8 = [[1, 0], [-1, 0], [0, 1], [0, -1], [diag, diag], [diag, -diag], [-diag, diag], [-diag, -diag]];

    const clampDisk = (node, c) => {
      const dx = node.x - c.x, dy = node.y - c.y, d = Math.hypot(dx, dy);
      if (d > delta) {
        const s = (delta * (1 - 1e-9)) / d;
        node.x = c.x + dx * s;
        node.y = c.y + dy * s;
      }
    };

    // At the depot (v=0), test 8 departure/arrival headings at 64 samples so sharp
    // depot corners never get trapped, without disturbing smooth interior tangents.
    if (!fineOnly && !skipDepotScan) {
      let dIdx = ring.findIndex((m) => m.depot);
      if (dIdx < 0) dIdx = 0;
      const cur = ring[dIdx];
      let best0 = tourProfile(ring, o, 64, false);
      let bestTh = cur.th;
      for (let a = 0; a < 8; a++) {
        cur.th = -Math.PI + (2 * Math.PI * a) / 8;
        const t = tourProfile(ring, o, 64, false);
        if (t < best0 - 1e-6) { best0 = t; bestTh = cur.th; }
      }
      cur.th = bestTh;
    }

    const stages = fineOnly
      ? [
          { samples: 100, thS: 0.04, hS: 0.015 * scaleL, pS: 0.06 * delta, passes: 4 },
          { samples: o.samples, thS: 0.015, hS: 0.005 * scaleL, pS: 0.02 * delta, passes: 4 },
          { samples: o.samples, thS: 0.005, hS: 0.002 * scaleL, pS: 0.007 * delta, passes: 3 },
        ]
      : [
          { samples: 40, thS: 0.35, hS: 0.12 * scaleL, pS: 0.45 * delta, passes: 5 },
          { samples: 64, thS: 0.12, hS: 0.04 * scaleL, pS: 0.18 * delta, passes: 5 },
          { samples: 100, thS: 0.04, hS: 0.015 * scaleL, pS: 0.06 * delta, passes: 4 },
        ];

    for (const st of stages) {
      let best = tourProfile(ring, o, st.samples, false);
      for (let pass = 0; pass < st.passes; pass++) {
        let imp = false;
        for (let k = 0; k < n; k++) {
          const cur = ring[k];
          // Tangent heading and handle lengths
          for (const [key, step] of [['th', st.thS], ['la', st.hS], ['lb', st.hS]]) {
            const orig = cur[key];
            for (const dir of [1, -1]) {
              const cand = orig + dir * step;
              if (key !== 'th' && (cand < minH || cand > maxH)) continue;
              cur[key] = cand;
              const t = tourProfile(ring, o, st.samples, false);
              if (t < best - 1e-7) { best = t; imp = true; break; }
              cur[key] = orig;
            }
          }
          // Coupled symmetric handle length move (la, lb together)
          {
            const oa = cur.la, ob = cur.lb;
            for (const dir of [1, -1]) {
              const ca = oa + dir * st.hS, cb = ob + dir * st.hS;
              if (ca < minH || ca > maxH || cb < minH || cb > maxH) continue;
              cur.la = ca; cur.lb = cb;
              const t = tourProfile(ring, o, st.samples, false);
              if (t < best - 1e-7) { best = t; imp = true; break; }
              cur.la = oa; cur.lb = ob;
            }
          }
          // Waypoint position inside sensing disk (8 directions)
          if (!cur.depot && delta > 1e-6 && st.pS > 1e-4) {
            const c = targets[cur.target];
            const ox = cur.x, oy = cur.y;
            let bx = ox, by = oy;
            for (let di = 0; di < dirs8.length; di++) {
              cur.x = ox + dirs8[di][0] * st.pS;
              cur.y = oy + dirs8[di][1] * st.pS;
              clampDisk(cur, c);
              const t = tourProfile(ring, o, st.samples, false);
              if (t < best - 1e-7) { best = t; bx = cur.x; by = cur.y; imp = true; }
            }
            cur.x = bx; cur.y = by;
          }
        }
        if (!imp) break;
      }
    }

    return tourProfile(ring, o, o.samples, false);
  }

  // Refine the best GSOA ring together with top global visiting orders (Held-Karp + 2-opt).
  function refineFinalBest(bestGsoa, targets, o) {
    const n = targets.length;
    const ordMap = new Map();
    const candidates = [];

    const canonicalKey = (ord) => {
      const k1 = ord.join(',');
      const rev = [0, ...ord.slice(1).reverse()].join(',');
      return k1 < rev ? k1 : rev;
    };

    // Normalize GSOA ring to start at depot index 0
    const addRingCand = (ring) => {
      let d = ring.findIndex((m) => m.depot);
      if (d < 0) d = 0;
      const ordered = ring.slice(d).concat(ring.slice(0, d)).map((m) => Object.assign({}, m));
      const ord = ordered.map((m) => m.target);
      const key = canonicalKey(ord);
      const t = tourProfile(ordered, o, 32, false);
      if (!ordMap.has(key)) {
        ordMap.set(key, true);
        candidates.push({ ring: ordered, ord, quickT: t });
      }
    };

    if (bestGsoa && bestGsoa.ring) addRingCand(bestGsoa.ring);

    // Held-Karp exact orders for n <= 11 plus single 2-opt neighbors
    const baseOrds = [];
    if (n <= 11) {
      baseOrds.push(heldKarpOrder(targets, 0));
      if (o.delta > 0.05) {
        baseOrds.push(heldKarpOrder(targets, 0.5 * o.delta));
        baseOrds.push(heldKarpOrder(targets, 0.7 * o.delta));
        baseOrds.push(heldKarpOrder(targets, 1.0 * o.delta));
      }
    } else if (candidates.length > 0) {
      baseOrds.push(candidates[0].ord);
    }

    const addOrder = (ord) => {
      const key = canonicalKey(ord);
      if (ordMap.has(key)) return;
      ordMap.set(key, true);
      const ring = buildRubberBandRing(targets, ord, o);
      const t = tourProfile(ring, o, 32, false);
      candidates.push({ ring, ord, quickT: t });
    };

    for (let i = 0; i < baseOrds.length; i++) addOrder(baseOrds[i]);

    // Always also include the rubber-band initialization for GSOA's visiting order
    // (an unoptimized rubber-band ring can start slower than GSOA's 100-epoch ring
    // yet converge to a better disk-boundary basin under full-tour optimization).
    if (bestGsoa && bestGsoa.ring) {
      const gOrd = candidates[0].ord;
      const rbRing = buildRubberBandRing(targets, gOrd, o);
      const rbT = tourProfile(rbRing, o, 32, false);
      candidates.push({ ring: rbRing, ord: gOrd, quickT: Math.min(rbT, candidates[0].quickT) });
    }

    // All single 2-opt swaps of the primary Held-Karp / best order
    const seedOrd = baseOrds.length > 0 ? baseOrds[Math.min(1, baseOrds.length - 1)] : (candidates[0] ? candidates[0].ord : null);
    if (seedOrd) {
      for (let i = 1; i < n - 1; i++) {
        for (let j = i + 1; j < n; j++) {
          const sw = seedOrd.slice();
          for (let a = i, b = j; a < b; a++, b--) { const tmp = sw[a]; sw[a] = sw[b]; sw[b] = tmp; }
          addOrder(sw);
        }
      }
    }

    candidates.sort((a, b) => a.quickT - b.quickT);

    // Full-tour multi-scale optimization on top 8 candidates; explore both depot
    // heading basins (8-angle scan and smooth outgoing tangent) on the top 5.
    let winRing = null, winTime = Infinity;
    const topK = Math.min(8, candidates.length);
    for (let i = 0; i < topK; i++) {
      const ring = candidates[i].ring.map((m) => Object.assign({}, m));
      const t = optimizeFullTour(ring, targets, o, false, false);
      if (t < winTime) { winTime = t; winRing = ring; }
      if (i < 5) {
        const ring2 = candidates[i].ring.map((m) => Object.assign({}, m));
        const t2 = optimizeFullTour(ring2, targets, o, false, true);
        if (t2 < winTime) { winTime = t2; winRing = ring2; }
      }
    }

    // Final exact 200-sample fine polish on the winning ring
    if (winRing) {
      winTime = optimizeFullTour(winRing, targets, o, true, true);
    }

    if (winRing && (!bestGsoa || winTime < bestGsoa.time - 1e-6)) {
      return { ring: winRing, time: winTime, epoch: bestGsoa ? bestGsoa.epoch : o.maxEpochs, forced: false, refined: true };
    }
    return bestGsoa;
  }

  // Closest point of the ring to s: segment index, parameter and distance.
  function closest(ring, s, samples) {
    const bs = basis(samples);
    let best = { d: Infinity, k: 0, t: 0, x: 0, y: 0 };
    const M = ring.length;
    for (let k = 0; k < M; k++) {
      const { p0, p1, p2, p3 } = controlPoints(ring[k], ring[(k + 1) % M]);
      for (let i = 0; i <= samples; i++) {
        const B = bs.B[i];
        const x = B[0] * p0.x + B[1] * p1.x + B[2] * p2.x + B[3] * p3.x;
        const y = B[0] * p0.y + B[1] * p1.y + B[2] * p2.y + B[3] * p3.y;
        const d = (x - s.x) * (x - s.x) + (y - s.y) * (y - s.y);
        if (d < best.d) best = { d, k, t: i / samples, x, y };
      }
    }
    best.d = Math.sqrt(best.d);
    return best;
  }

  // Insert a neuron at the closest point, splitting the curve there.
  function insertAt(ring, hit, minLen) {
    const M = ring.length;
    const a = ring[hit.k], b = ring[(hit.k + 1) % M];
    const { p0, p1, p2, p3 } = controlPoints(a, b);
    const t = Math.min(0.98, Math.max(0.02, hit.t));
    const mix = (u, v) => ({ x: u.x + (v.x - u.x) * t, y: u.y + (v.y - u.y) * t });
    const q0 = mix(p0, p1), q1 = mix(p1, p2), q2 = mix(p2, p3);
    const r0 = mix(q0, q1), r1 = mix(q1, q2);
    const m = mix(r0, r1);
    const node = {
      x: m.x, y: m.y,
      th: Math.atan2(r1.y - r0.y, r1.x - r0.x),
      lb: Math.max(minLen, Math.hypot(m.x - r0.x, m.y - r0.y)),
      la: Math.max(minLen, Math.hypot(r1.x - m.x, r1.y - m.y)),
      target: -1, winner: false, depot: false,
    };
    a.la = Math.max(minLen, a.la * t);
    b.lb = Math.max(minLen, b.lb * (1 - t));
    ring.splice(hit.k + 1, 0, node);
    return node;
  }

  // Point inside the disk of s, on the segment from p toward s (Fig. 3).
  function alternate(p, s, delta) {
    const d = Math.hypot(p.x - s.x, p.y - s.y);
    const r = 0.9 * delta;
    if (d <= r) return { x: p.x, y: p.y };
    return { x: s.x + (p.x - s.x) * r / d, y: s.y + (p.y - s.y) * r / d };
  }

  /*
   * targets[0] is the depot, visited exactly (delta = 0). Returns an object whose
   * step() performs one learning epoch; `best` holds the fastest admissible ring.
   */
  function createSolver(opts) {
    const o = Object.assign({ delta: 1, vMax: 5, aMax: 2, seed: 1, samples: SAMPLES, maxEpochs: EPOCHS }, opts);
    const targets = o.targets.map((p) => ({ x: p.x, y: p.y }));
    const n = targets.length;
    const rand = rng(o.seed);
    const xs = targets.map((p) => p.x), ys = targets.map((p) => p.y);
    o.span = Math.max(1e-3, Math.max(...xs) - Math.min(...xs), Math.max(...ys) - Math.min(...ys));
    const depot = targets[0];
    const r0 = o.span / 10;
    let ring = [{ x: depot.x, y: depot.y, th: 0, la: r0 / 2, lb: r0 / 2, target: 0, winner: true, depot: true }];
    for (let i = 1; i < n; i++) {
      const a = 2 * Math.PI * i / n - Math.PI / 2;
      const h = (4 / 3) * Math.tan(Math.PI / (2 * n)) * r0;
      ring.push({
        x: depot.x + r0 * Math.cos(a), y: depot.y + r0 * (1 + Math.sin(a)),
        th: a + Math.PI / 2, la: h, lb: h, target: -1, winner: false, depot: false,
      });
    }
    ring[0].la = ring[0].lb = (4 / 3) * Math.tan(Math.PI / (2 * n)) * r0;

    let sigma = 12.41 * n + 0.6;
    let epoch = 0;
    let best = null;
    let done = false;
    const minLen = 0.005 * Math.min(o.vMax * o.vMax / o.aMax, o.span);

    function step() {
      if (done) return true;
      epoch++;
      ring.forEach((m) => { m.winner = m.depot; });
      const order = [];
      for (let i = 1; i < n; i++) order.push(i);
      for (let i = order.length - 1; i > 0; i--) {
        const j = Math.floor(rand() * (i + 1));
        const tmp = order[i]; order[i] = order[j]; order[j] = tmp;
      }
      for (const ti of order) {
        const s = targets[ti];
        const hit = closest(ring, s, 32);
        const win = insertAt(ring, hit, minLen);
        win.target = ti; win.winner = true;
        if (Math.hypot(win.x - s.x, win.y - s.y) <= o.delta) continue;
        const sp = alternate(win, s, o.delta);
        const M = ring.length;
        const iw = ring.indexOf(win);
        const reach = 0.2 * M;
        const moved = new Set();
        const move = (node, d) => {
          if (node.depot || moved.has(node)) return;
          moved.add(node);
          const f = MU * Math.exp(-(d * d) / (sigma * sigma));
          node.x += f * (sp.x - node.x);
          node.y += f * (sp.y - node.y);
        };
        move(win, 0);
        for (let d = 1; d < reach; d++) {
          move(ring[(iw + d) % M], d);
          move(ring[(iw - d + M) % M], d);
        }
      }
      // Ring regeneration: keep winners, then fast local heading/handle optimization
      ring = ring.filter((m) => m.winner);
      optimizeRing(ring, o);

      let inside = true;
      for (const m of ring) {
        if (m.depot) continue;
        const s = targets[m.target];
        if (Math.hypot(m.x - s.x, m.y - s.y) > o.delta + 1e-3) { inside = false; break; }
      }
      const sol = ring.map((m) => Object.assign({}, m));
      for (const m of sol) {
        if (m.depot) continue;
        const s = targets[m.target];
        if (o.delta === 0 || Math.hypot(m.x - s.x, m.y - s.y) > o.delta) {
          const q = o.delta === 0 ? s : alternate(m, s, o.delta / 0.9);
          m.x = q.x; m.y = q.y;
        }
      }
      const time = tourProfile(sol, o, o.samples, false);
      if ((inside || o.delta === 0) && (!best || best.forced || time < best.time)) {
        best = { ring: sol, time, epoch, forced: false };
      }
      sigma *= 1 - ALPHA;
      if (epoch >= o.maxEpochs) {
        done = true;
        if (!best) best = { ring: sol, time, epoch, forced: true };
        best = refineFinalBest(best, targets, o);
      }
      return done;
    }

    return {
      step,
      get epoch() { return epoch; },
      get done() { return done; },
      get ring() { return ring; },
      get best() { return best; },
      result() {
        if (!best) return null;
        const prof = tourProfile(best.ring, o, o.samples, true);
        const M = best.ring.length;
        return {
          ring: best.ring,
          profile: prof,
          epoch: best.epoch,
          refined: !!best.refined,
          segments: best.ring.map((m, i) => controlPoints(m, best.ring[(i + 1) % M])),
          waypoints: best.ring.map((m) => ({ x: m.x, y: m.y, target: m.target })),
          vMax: o.vMax,
        };
      },
    };
  }

  global.BezierSurveillance = { createSolver, tourProfile, profile, controlPoints };
})(typeof window !== 'undefined' ? window : globalThis);
