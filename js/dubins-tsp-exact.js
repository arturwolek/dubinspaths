// Dubins TSP methods as described in the cited papers. No DOM code.
// Requires dubins-core.js, dubins-tsp.js (Euclidean tour, Dubins and
// steady-wind legs) and free-heading.js.
//
// Alternating Algorithm: Savla, Frazzoli, and Bullo, ACC 2005.
// Nearest neighbor and heading discretization: Le Ny, Feron, and Frazzoli,
// IEEE TAC 2012.
// Multi-lookahead (MLA) and multi-neighbor multi-lookahead (MNMLA): Sujit,
// Hudzietz, and Saripalli, JIRS 2013, Algorithms 1 and 2.
// Arrival directions in steady wind: McNeely, Iyer, and Chandler, JGCD 2007.

const DubinsTSPExact = (() => {
  const TAU = 2 * Math.PI;

  const length = (configs, leg) => configs.reduce((s, a, i) => s + leg(a, configs[(i + 1) % configs.length]), 0);

  // Shortest closed tour that takes one pose from every set, with the order
  // free (order = null) or fixed. Dynamic program over (visited, pose).
  function oneInSet(sets, leg, order) {
    const n = sets.length;
    const seq = order || sets.map((_, i) => i);
    const nodes = [], city = [];
    seq.forEach((t, c) => sets[t].forEach((q) => { nodes.push(q); city.push(c); }));
    const M = nodes.length, K0 = sets[seq[0]].length;
    const D = new Float64Array(M * M);
    for (let a = 0; a < M; a++) for (let b = 0; b < M; b++) if (city[a] !== city[b]) D[a * M + b] = leg(nodes[a], nodes[b]);
    const full = (1 << (n - 1)) - 1;
    const cost = new Float64Array((full + 1) * M), back = new Int32Array((full + 1) * M);
    let best = Infinity, bestIds = null;
    for (let s = 0; s < K0; s++) {
      cost.fill(Infinity);
      cost[s] = 0;
      for (let mask = 0; mask <= full; mask++) {
        // With a fixed order the visited sets are the prefixes only.
        if (order && (mask & (mask + 1))) continue;
        for (let a = 0; a < M; a++) {
          const v = cost[mask * M + a];
          if (v >= best) continue;
          if (mask === full) {
            if (v + D[a * M + s] < best) {
              best = v + D[a * M + s];
              bestIds = [];
              for (let k = a, m = mask; ;) {
                bestIds.unshift(k);
                if (k === s) break;
                const p = back[m * M + k];
                m &= ~(1 << (city[k] - 1));
                k = p;
              }
            }
            continue;
          }
          for (let b = K0; b < M; b++) {
            const bit = 1 << (city[b] - 1);
            if (mask & bit) continue;
            if (order && city[b] !== city[a] + 1) continue;
            const t = v + D[a * M + b], at = (mask | bit) * M + b;
            if (t < cost[at]) { cost[at] = t; back[at] = a; }
          }
        }
      }
    }
    return { order: bestIds.map((k) => seq[city[k]]), configs: bestIds.map((k) => nodes[k]), length: best };
  }

  // Alternating Algorithm on the Euclidean tour.
  function alternating(pts, r) {
    return DubinsTSP.alternating(pts, DubinsTSP.etsp(pts).order, r);
  }

  // Continuous coordinate and local-order refinement of target headings for a
  // free-heading Dubins tour. Never worsens the input tour.
  function refineContinuousTour(pts, orderInit, thInit, r) {
    const n = orderInit.length;
    const leg = (a, b) => DubinsTSP.path(a, b, r).length;
    const wrap = (a) => ((a % TAU) + TAU) % TAU;

    function polishHeadings(ord, thStart) {
      const cfgs = ord.map((id, i) => ({ x: pts[id].x, y: pts[id].y, th: wrap(thStart[i]) }));
      const steps = [0.4, 0.16, 0.06, 0.02, 0.006, 0.0015, 0.0003];
      for (let sweep = 0; sweep < 6; sweep++) {
        let moved = 0;
        for (let i = 0; i < n; i++) {
          const prev = cfgs[(i - 1 + n) % n];
          const cur = cfgs[i];
          const next = cfgs[(i + 1) % n];
          const evalTh = (t) => {
            const q = { x: cur.x, y: cur.y, th: wrap(t) };
            return leg(prev, q) + leg(q, next);
          };
          let bestTh = cur.th;
          let bestV = evalTh(bestTh);
          if (sweep === 0) {
            const chord = Math.atan2(next.y - prev.y, next.x - prev.x);
            for (const candTh of [chord, Math.atan2(next.y - cur.y, next.x - cur.x), Math.atan2(cur.y - prev.y, cur.x - prev.x)]) {
              const v = evalTh(candTh);
              if (v < bestV - 1e-10) { bestV = v; bestTh = wrap(candTh); }
            }
            // Global 16-angle scan at vertex i escapes 2*pi*r Dubins loop cliffs.
            for (let m = 0; m < 16; m++) {
              const candTh = (TAU * m) / 16;
              const v = evalTh(candTh);
              if (v < bestV - 1e-10) { bestV = v; bestTh = candTh; }
            }
          }
          for (let si = 0; si < steps.length; si++) {
            const h = steps[si];
            let improved = true;
            while (improved) {
              improved = false;
              const vp = evalTh(bestTh + h);
              if (vp < bestV - 1e-10) { bestV = vp; bestTh = wrap(bestTh + h); improved = true; continue; }
              const vm = evalTh(bestTh - h);
              if (vm < bestV - 1e-10) { bestV = vm; bestTh = wrap(bestTh - h); improved = true; }
            }
          }
          // Final golden-section refinement in [bestTh - 0.0006, bestTh + 0.0006].
          let a = bestTh - 0.0006, b = bestTh + 0.0006;
          const phi = 0.6180339887498949;
          let c = b - phi * (b - a), d = a + phi * (b - a);
          let fc = evalTh(c), fd = evalTh(d);
          for (let g = 0; g < 16; g++) {
            if (fc < fd) { b = d; d = c; fd = fc; c = b - phi * (b - a); fc = evalTh(c); }
            else { a = c; c = d; fc = fd; d = a + phi * (b - a); fd = evalTh(d); }
          }
          const gTh = wrap(0.5 * (a + b));
          const gV = evalTh(gTh);
          if (gV < bestV) { bestV = gV; bestTh = gTh; }
          if (Math.abs(bestTh - cur.th) > 1e-9) { moved++; cur.th = bestTh; }
        }
        if (!moved) break;
      }
      return { order: ord.slice(), configs: cfgs, length: length(cfgs, leg) };
    }

    let best = polishHeadings(orderInit, thInit);

    // Check reversed orientation (Dubins lengths are asymmetric) and ETSP/NN seeds
    // with chord-angle initializations so large-r loop cliffs do not trap the order.
    const trySeed = (ord, ths) => {
      const s1 = polishHeadings(ord, ths);
      if (s1.length < best.length - 1e-9) best = s1;
      const rOrd = [ord[0]].concat(ord.slice(1).reverse());
      const rTh = [ths[0] + Math.PI].concat(ths.slice(1).reverse().map((t) => t + Math.PI));
      const s2 = polishHeadings(rOrd, rTh);
      if (s2.length < best.length - 1e-9) best = s2;
    };
    const chordThs = (ord) => ord.map((id, i) => {
      const p = pts[ord[(i - 1 + n) % n]], q = pts[ord[(i + 1) % n]];
      return Math.atan2(q.y - p.y, q.x - p.x);
    });
    const revOrd0 = [orderInit[0]].concat(orderInit.slice(1).reverse());
    const revTh0 = [thInit[0] + Math.PI].concat(thInit.slice(1).reverse().map((t) => t + Math.PI));
    const revSol0 = polishHeadings(revOrd0, revTh0);
    if (revSol0.length < best.length - 1e-9) best = revSol0;
    const etOrd = DubinsTSP.etsp(pts).order;
    trySeed(etOrd, chordThs(etOrd));
    const nnRes = nearestNeighbor(pts, r);
    trySeed(nnRes.order, nnRes.configs.map((c) => c.th));

    // Local 2-opt segment reversals and single-node relocations with heading polish.
    if (n >= 4 && n <= 12) {
      let improved = true;
      for (let round = 0; round < 4 && improved; round++) {
        improved = false;
        const curOrd = best.order;
        const curTh = best.configs.map((c) => c.th);
        // 2-opt reversals
        for (let i = 1; i < n - 1 && !improved; i++) {
          for (let j = i + 1; j < n && !improved; j++) {
            const candOrd = curOrd.slice(0, i).concat(curOrd.slice(i, j + 1).reverse(), curOrd.slice(j + 1));
            const candTh = curTh.slice(0, i).concat(curTh.slice(i, j + 1).reverse().map((t) => t + Math.PI), curTh.slice(j + 1));
            const sol = polishHeadings(candOrd, candTh);
            if (sol.length < best.length - 1e-7) { best = sol; improved = true; }
          }
        }
        // Single-node relocations
        for (let i = 1; i < n && !improved; i++) {
          for (let j = 1; j < n && !improved; j++) {
            if (i === j) continue;
            const candOrd = curOrd.slice();
            const candTh = curTh.slice();
            const [oi] = candOrd.splice(i, 1);
            const [ti] = candTh.splice(i, 1);
            candOrd.splice(j, 0, oi);
            candTh.splice(j, 0, ti);
            const sol = polishHeadings(candOrd, candTh);
            if (sol.length < best.length - 1e-7) { best = sol; improved = true; }
          }
        }
      }
    }
    return best;
  }

  // K uniform headings and the Alternating Algorithm heading at every target,
  // solved exactly by DP over the discrete set, then continuously refined when K > 0.
  function headingDiscretization(pts, r, K) {
    const aa = DubinsTSP.alternatingHeadings(pts, DubinsTSP.etsp(pts).order);
    const sets = pts.map((p, i) => [...Array(K).keys()].map((h) => (TAU * h) / K).concat(aa[i]).map((th) => ({ x: p.x, y: p.y, th })));
    const disc = oneInSet(sets, (a, b) => DubinsTSP.path(a, b, r).length);
    if (K <= 0) return disc;
    const ref = refineContinuousTour(pts, disc.order, disc.configs.map((c) => c.th), r);
    return ref.length < disc.length ? ref : disc;
  }

  // Closest unvisited target by the Dubins distance with free arrival
  // heading. The initial heading (arbitrary in the paper) points from target 1
  // to its closest neighbor.
  function nearestNeighbor(pts, r) {
    let first = 1;
    const dist = (j) => Math.hypot(pts[j].x - pts[0].x, pts[j].y - pts[0].y);
    for (let j = 2; j < pts.length; j++) if (dist(j) < dist(first)) first = j;
    const order = [0];
    const configs = [{ x: pts[0].x, y: pts[0].y, th: Math.atan2(pts[first].y - pts[0].y, pts[first].x - pts[0].x) }];
    const left = new Set(pts.keys());
    left.delete(0);
    while (left.size) {
      let best = null, pick = -1;
      for (const j of left) {
        const c = FreeHeading.candidates(configs[configs.length - 1], pts[j], r)[0];
        if (!best || c.length < best.length) { best = c; pick = j; }
      }
      order.push(pick);
      configs.push({ x: pts[pick].x, y: pts[pick].y, th: best.heading });
      left.delete(pick);
    }
    return { order, configs, length: length(configs, (a, b) => DubinsTSP.path(a, b, r).length) };
  }

  // The two allowed poses of every target: ground-track direction theta_i or
  // theta_i + pi. In steady wind (w relative to the airspeed, |w| < 1) the air
  // heading th is chosen so that the ground velocity points along phi.
  function anglePoses(pts, angles, wind) {
    return pts.map((p, i) => [angles[i], angles[i] + Math.PI].map((phi) => ({
      x: p.x, y: p.y, phi,
      th: wind ? phi + Math.asin(wind.wx * Math.sin(phi) - wind.wy * Math.cos(phi)) : phi,
    })));
  }

  // Leg length (still air) or leg time (steady wind).
  const angleLeg = (r, wind) => (wind
    ? (a, b) => DubinsTSP.windTime(a, b, r, wind.wx, wind.wy)
    : (a, b) => DubinsTSP.path(a, b, r).length);

  // Sujit et al., Algorithm 1: the Euclidean order is kept, and the arrival
  // direction at the next target is chosen by looking q targets ahead.
  function mla(sets, leg, order, q) {
    const n = order.length, configs = [sets[order[0]][0]];
    for (let i = 1; i < n; i++) {
      const last = Math.min(n, i + q);
      const look = (from, k) => {
        if (k === last) return k === n ? leg(from, configs[0]) : 0;
        return Math.min(...sets[order[k]].map((p) => leg(from, p) + look(p, k + 1)));
      };
      let best = Infinity, pick = null;
      for (const p of sets[order[i]]) {
        const v = leg(configs[i - 1], p) + look(p, i + 1);
        if (v < best) { best = v; pick = p; }
      }
      configs.push(pick);
    }
    return { order: order.slice(), configs, length: length(configs, leg) };
  }

  // Sujit et al., Algorithm 2: the next target is one of the nb closest
  // unvisited targets (by leg cost), and the choice looks q targets ahead.
  function mnmla(sets, leg, start, q, nb) {
    const n = sets.length, order = [start], configs = [sets[start][0]];
    const seen = new Set([start]);
    const cheapest = (from, j) => Math.min(...sets[j].map((p) => leg(from, p)));
    const near = (from) => sets.map((_, j) => j).filter((j) => !seen.has(j))
      .map((j) => [cheapest(from, j), j]).sort((a, b) => a[0] - b[0]).slice(0, nb).map((e) => e[1]);
    while (order.length < n) {
      let best = Infinity, pick = null, at = -1;
      const look = (from, depth, sum) => {
        if (depth === q || seen.size === n) return sum + (seen.size === n ? leg(from, configs[0]) : 0);
        let low = Infinity;
        for (const j of near(from)) {
          seen.add(j);
          for (const p of sets[j]) low = Math.min(low, look(p, depth + 1, sum + leg(from, p)));
          seen.delete(j);
        }
        return low;
      };
      const here = configs[configs.length - 1];
      for (const j of near(here)) {
        seen.add(j);
        for (const p of sets[j]) {
          const v = look(p, 1, leg(here, p));
          if (v < best) { best = v; pick = p; at = j; }
        }
        seen.delete(j);
      }
      seen.add(at);
      order.push(at);
      configs.push(pick);
    }
    return { order, configs, length: length(configs, leg) };
  }

  return { oneInSet, alternating, headingDiscretization, nearestNeighbor, anglePoses, angleLeg, mla, mnmla, length };
})();
