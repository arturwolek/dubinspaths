// Dubins orienteering with sampled headings, optional disk sensing
// neighborhoods (DOPN, Penicka et al., Autonomous Robots, 2019), and optional
// multi-vehicle team orienteering (DTOP, Sundar, Sanjeevi, and Montez, EJTL,
// 2022): closed tours from a depot collecting the largest total score within a
// per-vehicle length budget. No DOM access. Requires dubins-core.js,
// path-to-circle.js, and dtspn.js.

const Orienteering = (() => {
  const TAU = 2 * Math.PI, H = 8, H_DOP = 16;

  // Continuous coordinate + golden-section heading refinement for a fixed target
  // sequence (fixed target positions, free headings). Never worsens tour length.
  function refinePointHeadings(depot, initPoses, r) {
    const m = initPoses.length;
    if (m === 0) return { poses: [], length: 0 };
    const poses = initPoses.map((q) => ({ x: q.x, y: q.y, th: angMod(q.th) }));
    const seg = (a, b) => dubinsLen(a.x, a.y, a.th, b.x, b.y, b.th, r);
    const steps = [0.22, 0.08, 0.025, 0.007, 0.0018, 0.0004];
    const phi = 0.6180339887498949;
    for (let sweep = 0; sweep < 5; sweep++) {
      let moved = false;
      for (let k = 0; k < m; k++) {
        const prev = k === 0 ? depot : poses[k - 1];
        const next = k === m - 1 ? depot : poses[k + 1];
        const cur = poses[k];
        const evalTh = (t) => {
          const th = angMod(t);
          return seg(prev, { x: cur.x, y: cur.y, th }) + seg({ x: cur.x, y: cur.y, th }, next);
        };
        let bestTh = cur.th, bestV = evalTh(bestTh);
        if (sweep === 0) {
          for (let h = 0; h < 16; h++) {
            const ct = (h * TAU) / 16;
            const v = evalTh(ct);
            if (v < bestV - 1e-10) { bestV = v; bestTh = ct; }
          }
        }
        for (let si = 0; si < steps.length; si++) {
          const h = steps[si];
          let imp = true;
          while (imp) {
            imp = false;
            const vp = evalTh(bestTh + h);
            if (vp < bestV - 1e-10) { bestV = vp; bestTh = angMod(bestTh + h); imp = true; continue; }
            const vm = evalTh(bestTh - h);
            if (vm < bestV - 1e-10) { bestV = vm; bestTh = angMod(bestTh - h); imp = true; }
          }
        }
        let a = bestTh - 0.0008, b = bestTh + 0.0008;
        let c = b - phi * (b - a), d = a + phi * (b - a);
        let fc = evalTh(c), fd = evalTh(d);
        for (let g = 0; g < 14; g++) {
          if (fc < fd) { b = d; d = c; fd = fc; c = b - phi * (b - a); fc = evalTh(c); }
          else { a = c; c = d; fc = fd; d = a + phi * (b - a); fd = evalTh(d); }
        }
        const gTh = angMod(0.5 * (a + b)), gV = evalTh(gTh);
        if (gV < bestV) { bestV = gV; bestTh = gTh; }
        if (Math.abs(bestTh - cur.th) > 1e-9) { cur.th = bestTh; moved = true; }
      }
      if (!moved) break;
    }
    let total = seg(depot, poses[0]);
    for (let i = 0; i < m - 1; i++) total += seg(poses[i], poses[i + 1]);
    total += seg(poses[m - 1], depot);
    return { poses, length: total };
  }

  // Exact over uniformly sampled headings (24 for n <= 6, 16 for n <= 8, 8 otherwise)
  // via Held-Karp subset dynamic programming, followed by continuous heading
  // refinement on top candidate subsets.
  function solve(depot, targets, budget, r) {
    const n = targets.length;
    if (n === 0 || !(budget > 0)) return { score: 0, length: 0, order: [], legs: [] };
    const mH = n <= 6 ? 24 : (n <= 8 ? H_DOP : H);
    const N = n * mH;
    const node = new Array(N);
    const nodeCos = new Float64Array(N);
    const nodeSin = new Float64Array(N);
    for (let i = 0; i < n; i++) {
      const tx = targets[i].x, ty = targets[i].y;
      for (let h = 0; h < mH; h++) {
        const th = (h * TAU) / mH;
        const u = i * mH + h;
        node[u] = { x: tx, y: ty, th };
        nodeCos[u] = Math.cos(th);
        nodeSin[u] = Math.sin(th);
      }
    }
    const dCos = Math.cos(depot.th), dSin = Math.sin(depot.th);
    const out = new Float64Array(N);
    const home = new Float64Array(N);
    const lenMat = new Float64Array(N * N);
    for (let u = 0; u < N; u++) {
      const a = node[u], cau = nodeCos[u], sau = nodeSin[u], ti = (u / mH) | 0;
      out[u] = dubinsLenTrig(depot.x, depot.y, depot.th, dCos, dSin, a.x, a.y, a.th, cau, sau, r);
      home[u] = dubinsLenTrig(a.x, a.y, a.th, cau, sau, depot.x, depot.y, depot.th, dCos, dSin, r);
      const row = u * N;
      for (let v = 0; v < N; v++) {
        if (((v / mH) | 0) === ti) continue;
        const b = node[v];
        lenMat[row + v] = dubinsLenTrig(a.x, a.y, a.th, cau, sau, b.x, b.y, b.th, nodeCos[v], nodeSin[v], r);
      }
    }
    const size = 1 << n;
    const relax = budget * 1.15;
    const cost = new Float64Array(size * N).fill(Infinity);
    const from = new Int32Array(size * N).fill(-1);
    const maskScore = new Float64Array(size);
    const maskBestLen = new Float64Array(size).fill(Infinity);
    const maskBestEnd = new Int32Array(size).fill(-1);
    for (let a = 0; a < N; a++) cost[(1 << ((a / mH) | 0)) * N + a] = out[a];
    for (let mask = 1; mask < size; mask++) {
      let score = 0;
      for (let i = 0; i < n; i++) if ((mask >> i) & 1) score += targets[i].score;
      maskScore[mask] = score;
      const base = mask * N;
      for (let a = 0; a < N; a++) {
        const c = cost[base + a];
        if (c > relax + 1e-6) continue;
        const total = c + home[a];
        if (total < maskBestLen[mask]) {
          maskBestLen[mask] = total;
          maskBestEnd[mask] = a;
        }
        const row = a * N;
        for (let j = 0; j < n; j++) {
          if ((mask >> j) & 1) continue;
          const nBase = (mask | (1 << j)) * N;
          const jOff = j * mH;
          for (let h = 0; h < mH; h++) {
            const b = jOff + h;
            const v = c + lenMat[row + b];
            if (v < cost[nBase + b]) { cost[nBase + b] = v; from[nBase + b] = a; }
          }
        }
      }
    }

    const extractMask = (mask) => {
      const poses = [], order = [];
      for (let a = maskBestEnd[mask], cur = mask; a >= 0;) {
        const ti = (a / mH) | 0;
        poses.unshift(node[a]);
        order.unshift(ti);
        const prev = from[cur * N + a];
        cur ^= 1 << ti;
        a = prev;
      }
      return { order, poses };
    };

    const cands = [];
    for (let mask = 1; mask < size; mask++) {
      if (maskBestEnd[mask] >= 0 && maskBestLen[mask] <= relax) cands.push(mask);
    }
    cands.sort((a, b) => (maskScore[b] - maskScore[a]) || (maskBestLen[a] - maskBestLen[b]));

    let best = { score: 0, length: 0, order: [], poses: [] };
    let eqChecked = 0;
    for (let ci = 0; ci < cands.length; ci++) {
      const mask = cands[ci];
      const sc = maskScore[mask];
      if (sc < best.score) break;
      if (sc === best.score && eqChecked >= 8 && maskBestLen[mask] > best.length * 1.08) continue;
      if (sc === best.score) eqChecked++;
      const ext = extractMask(mask);
      const ref = refinePointHeadings(depot, ext.poses, r);
      const usePoses = ref.length < maskBestLen[mask] ? ref.poses : ext.poses;
      const useLen = Math.min(ref.length, maskBestLen[mask]);
      if (useLen <= budget + 1e-9 && (sc > best.score || (sc === best.score && useLen < best.length - 1e-9))) {
        best = { score: sc, length: useLen, order: ext.order, poses: usePoses };
      }
    }
    const built = buildLegs(depot, best.poses, r);
    return { score: best.score, length: built.length, order: best.order, poses: best.poses, legs: built.legs };
  }

  const SNAP = 1e-7;
  const angMod = (a) => { const v = ((a % TAU) + TAU) % TAU; return TAU - v < 1e-9 ? 0 : v; };
  const mod2 = (a) => {
    let v = a % TAU;
    if (v < 0) v += TAU;
    return TAU - v < 1e-6 ? 0 : v;
  };

  // Fast scalar shortest Dubins path length matching DTSPN.leg using precomputed
  // cos/sin of the two headings to avoid redundant trig calls in pairwise tables.
  function dubinsLenTrig(ax, ay, ath, cau, sau, bx, by, bth, cav, sav, r) {
    const dx = bx - ax, dy = by - ay;
    const dist = Math.hypot(dx, dy);
    if (dist < 1e-12 && angMod(bth - ath) < SNAP) return 0;
    const D = dist / r;
    let line = 0, cl = 1, sl = 0;
    if (dist > 0) {
      line = Math.atan2(dy, dx);
      cl = dx / dist;
      sl = dy / dist;
    }
    const alpha = mod2(ath - line);
    const beta = mod2(bth - line);
    const ca = cau * cl + sau * sl, sa = sau * cl - cau * sl;
    const cb = cav * cl + sav * sl, sb = sav * cl - cav * sl;
    const cab = cau * cav + sau * sav;
    let best = Infinity, pSq, p, tmp, t, q, L;
    pSq = 2 + D * D - 2 * cab + 2 * D * (sa - sb);
    if (pSq >= -1e-10) {
      p = pSq > 0 ? Math.sqrt(pSq) : 0;
      tmp = Math.atan2(cb - ca, D + sa - sb);
      t = mod2(-alpha + tmp); if (t > TAU - SNAP) t = 0;
      q = mod2(beta - tmp); if (q > TAU - SNAP) q = 0;
      L = t + p + q; if (L < best) best = L;
    }
    pSq = 2 + D * D - 2 * cab + 2 * D * (sb - sa);
    if (pSq >= -1e-10) {
      p = pSq > 0 ? Math.sqrt(pSq) : 0;
      tmp = Math.atan2(ca - cb, D - sa + sb);
      t = mod2(alpha - tmp); if (t > TAU - SNAP) t = 0;
      q = mod2(-beta + tmp); if (q > TAU - SNAP) q = 0;
      L = t + p + q; if (L < best) best = L;
    }
    pSq = -2 + D * D + 2 * cab + 2 * D * (sa + sb);
    if (pSq >= -1e-10) {
      p = pSq > 0 ? Math.sqrt(pSq) : 0;
      tmp = Math.atan2(-ca - cb, D + sa + sb) - Math.atan2(-2, p);
      t = mod2(-alpha + tmp); if (t > TAU - SNAP) t = 0;
      q = mod2(-beta + tmp); if (q > TAU - SNAP) q = 0;
      L = t + p + q; if (L < best) best = L;
    }
    pSq = D * D - 2 + 2 * cab - 2 * D * (sa + sb);
    if (pSq >= -1e-10) {
      p = pSq > 0 ? Math.sqrt(pSq) : 0;
      tmp = Math.atan2(ca + cb, D - sa - sb) - Math.atan2(2, p);
      t = mod2(alpha - tmp); if (t > TAU - SNAP) t = 0;
      q = mod2(beta - tmp); if (q > TAU - SNAP) q = 0;
      L = t + p + q; if (L < best) best = L;
    }
    tmp = (6 - D * D + 2 * cab + 2 * D * (sa - sb)) / 8;
    if (tmp >= -1 && tmp <= 1) {
      p = mod2(TAU - Math.acos(tmp)); if (p > TAU - SNAP) p = 0;
      t = mod2(alpha - Math.atan2(ca - cb, D - sa + sb) + p * 0.5); if (t > TAU - SNAP) t = 0;
      q = mod2(alpha - beta - t + p); if (q > TAU - SNAP) q = 0;
      L = t + p + q; if (L < best) best = L;
    }
    tmp = (6 - D * D + 2 * cab + 2 * D * (sb - sa)) / 8;
    if (tmp >= -1 && tmp <= 1) {
      p = mod2(TAU - Math.acos(tmp)); if (p > TAU - SNAP) p = 0;
      t = mod2(-alpha - Math.atan2(ca - cb, D + sa - sb) + p * 0.5); if (t > TAU - SNAP) t = 0;
      q = mod2(beta - alpha - t + p); if (q > TAU - SNAP) q = 0;
      L = t + p + q; if (L < best) best = L;
    }
    return best * r;
  }

  function dubinsLen(ax, ay, ath, bx, by, bth, r) {
    return dubinsLenTrig(ax, ay, ath, Math.cos(ath), Math.sin(ath), bx, by, bth, Math.cos(bth), Math.sin(bth), r);
  }

  // Clamp point (x, y) to the closed sensing disk of radius rho around c.
  function clampDisk(x, y, c, rho) {
    const dx = x - c.x, dy = y - c.y, d = Math.hypot(dx, dy);
    const rSafe = rho * (1 - 1e-12);
    if (d <= rSafe) return { x, y };
    const sc = rSafe / d;
    return { x: c.x + dx * sc, y: c.y + dy * sc };
  }

  // Continuous Local Iterative Optimization (LIO) over waypoint positions
  // inside each sensing disk and headings, for a fixed visiting sequence
  // (Penicka et al., 2019, Section 4.3).
  function refineSequence(depot, targets, order, initPoses, r, rho, maxPass = 8) {
    const m = order.length;
    if (m === 0) return { poses: [], length: 0 };
    const poses = initPoses.map((q, k) => {
      const pt = clampDisk(q.x, q.y, targets[order[k]], rho);
      return { x: pt.x, y: pt.y, th: angMod(q.th) };
    });
    const segCost = (a, b) => dubinsLen(a.x, a.y, a.th, b.x, b.y, b.th, r);
    const totalCost = () => {
      let s = segCost(depot, poses[0]);
      for (let i = 0; i < m - 1; i++) s += segCost(poses[i], poses[i + 1]);
      return s + segCost(poses[m - 1], depot);
    };
    let prevTotal = totalCost();
    const rSafe = rho * (1 - 1e-12);
    for (let pass = 0; pass < maxPass; pass++) {
      let stepPos = rho * Math.pow(0.45, pass);
      let stepAng = (Math.PI / 4) * Math.pow(0.45, pass);
      for (let k = 0; k < m; k++) {
        const prev = k === 0 ? depot : poses[k - 1];
        const next = k === m - 1 ? depot : poses[k + 1];
        const c = targets[order[k]];
        let q = poses[k];
        let bestC = segCost(prev, q) + segCost(q, next);
        let sPos = stepPos, sAng = stepAng;
        for (let it = 0; it < 6; it++) {
          // Optimize heading
          for (const sgn of [1, -1]) {
            const th = angMod(q.th + sgn * sAng);
            const cand = { x: q.x, y: q.y, th };
            const cost = segCost(prev, cand) + segCost(cand, next);
            if (cost < bestC - 1e-9) { q = cand; bestC = cost; }
          }
          // Optimize angular position on circle at current radius, boundary, and interior half-radius
          const rx = q.x - c.x, ry = q.y - c.y;
          const rad = Math.hypot(rx, ry);
          const phi0 = rad > 1e-9 ? Math.atan2(ry, rx) : Math.atan2(prev.y - c.y, prev.x - c.x);
          const rads = rad > 1e-6 && rad < rSafe * 0.99 ? [rad, rSafe, 0.5 * rad] : [rSafe, 0.5 * rSafe];
          for (const rr of rads) {
            for (const sgn of [1, -1]) {
              const phi = phi0 + sgn * sAng;
              const cand = { x: c.x + rr * Math.cos(phi), y: c.y + rr * Math.sin(phi), th: q.th };
              const cost = segCost(prev, cand) + segCost(cand, next);
              if (cost < bestC - 1e-9) { q = cand; bestC = cost; }
            }
          }
          // Check radial contraction toward target center
          if (rad > 1e-6) {
            for (const rr of [0, 0.5 * rad]) {
              const cand = { x: c.x + rr * Math.cos(phi0), y: c.y + rr * Math.sin(phi0), th: q.th };
              const cost = segCost(prev, cand) + segCost(cand, next);
              if (cost < bestC - 1e-9) { q = cand; bestC = cost; }
            }
          }
          // Optimize projected Cartesian step inside disk
          for (const [dx, dy] of [[sPos, 0], [-sPos, 0], [0, sPos], [0, -sPos]]) {
            const pt = clampDisk(q.x + dx, q.y + dy, c, rho);
            const cand = { x: pt.x, y: pt.y, th: q.th };
            const cost = segCost(prev, cand) + segCost(cand, next);
            if (cost < bestC - 1e-9) { q = cand; bestC = cost; }
          }
          sPos *= 0.5;
          sAng *= 0.5;
        }
        poses[k] = q;
      }
      const curTotal = totalCost();
      if (prevTotal - curTotal < 1e-5) break;
      prevTotal = curTotal;
    }
    return { poses, length: prevTotal };
  }

  function buildLegs(depot, poses, r) {
    if (!poses.length) return { legs: [], length: 0 };
    const tour = [depot, ...poses, depot];
    const legs = [];
    let total = 0;
    for (let i = 0; i < tour.length - 1; i++) {
      const a = tour[i], b = tour[i + 1];
      const leg = (Math.hypot(b.x - a.x, b.y - a.y) < 1e-12 && angMod(b.th - a.th) < SNAP)
        ? { word: 'LSL', tpq: [0, 0, 0], length: 0 }
        : DTSPN.leg(a, b, r);
      legs.push({ start: a, ...leg });
      total += leg.length;
    }
    return { legs, length: total };
  }

  // Dubins Orienteering Problem with Neighborhoods (Penicka et al., 2019):
  // exact subset DP on sampled disk configurations followed by continuous
  // local iterative optimization (LIO) of waypoint positions and headings.
  function solveNeighborhoods(depot, targets, budget, r, rho) {
    if (!(rho > 0)) return solve(depot, targets, budget, r);
    const n = targets.length;
    if (n === 0) return { score: 0, length: 0, order: [], poses: [], legs: [] };

    // Sample center (ensuring rho=0 tours are included) + O boundary points,
    // each with H headings, plus depot pose when depot lies inside a disk.
    const O = 8;
    const rSafe = rho * (1 - 1e-12);
    const sets = [];
    const offsets = new Int32Array(n + 1);
    const node = [];
    for (let i = 0; i < n; i++) {
      offsets[i] = node.length;
      const c = targets[i];
      const pts = [{ x: c.x, y: c.y }];
      for (let k = 0; k < O; k++) {
        const a = (k * TAU) / O;
        pts.push({ x: c.x + rSafe * Math.cos(a), y: c.y + rSafe * Math.sin(a) });
      }
      const list = [];
      for (let p = 0; p < pts.length; p++) {
        for (let h = 0; h < H; h++) {
          const q = { x: pts[p].x, y: pts[p].y, th: (h * TAU) / H };
          list.push(q);
          node.push(q);
        }
      }
      if (Math.hypot(depot.x - c.x, depot.y - c.y) <= rho + 1e-12) {
        const q = { x: depot.x, y: depot.y, th: angMod(depot.th) };
        list.push(q);
        node.push(q);
      }
      sets.push(list);
    }
    offsets[n] = node.length;
    const totalNodes = node.length;

    // Fallback heuristic for large target counts (n > 8).
    if (n > 8) {
      const bestSample = (prev, idx, next) => {
        let pick = sets[idx][0], bestC = Infinity;
        for (const q of sets[idx]) {
          const c = dubinsLen(prev.x, prev.y, prev.th, q.x, q.y, q.th, r)
            + dubinsLen(q.x, q.y, q.th, next.x, next.y, next.th, r);
          if (c < bestC) { bestC = c; pick = q; }
        }
        return pick;
      };
      let order = [], poses = [], score = 0, len = 0;
      const used = new Uint8Array(n);
      while (true) {
        let bestGain = -1, bestCand = null;
        for (let i = 0; i < n; i++) {
          if (used[i]) continue;
          for (let pos = 0; pos <= order.length; pos++) {
            const prev = pos === 0 ? depot : poses[pos - 1];
            const next = pos === order.length ? depot : poses[pos];
            const q = bestSample(prev, i, next);
            const candOrder = order.slice(0, pos).concat([i], order.slice(pos));
            const candPoses = poses.slice(0, pos).concat([q], poses.slice(pos));
            const ref = refineSequence(depot, targets, candOrder, candPoses, r, rho, 5);
            if (ref.length <= budget + 1e-9) {
              const delta = Math.max(1e-6, ref.length - len);
              const gain = targets[i].score / delta;
              if (gain > bestGain) {
                bestGain = gain;
                bestCand = { i, order: candOrder, poses: ref.poses, length: ref.length };
              }
            }
          }
        }
        if (!bestCand) break;
        used[bestCand.i] = 1;
        order = bestCand.order;
        poses = bestCand.poses;
        len = bestCand.length;
        score += targets[bestCand.i].score;
      }
      const built = buildLegs(depot, poses, r);
      return { score, length: built.length, order, poses, legs: built.legs };
    }

    // Precompute pairwise Dubins distances (skipping same-target pairs and reusing heading trig).
    const targetOf = new Int32Array(totalNodes);
    const nodeCos = new Float64Array(totalNodes);
    const nodeSin = new Float64Array(totalNodes);
    for (let i = 0; i < n; i++) {
      for (let u = offsets[i]; u < offsets[i + 1]; u++) {
        targetOf[u] = i;
        nodeCos[u] = Math.cos(node[u].th);
        nodeSin[u] = Math.sin(node[u].th);
      }
    }
    const dCos = Math.cos(depot.th), dSin = Math.sin(depot.th);
    const out = new Float64Array(totalNodes);
    const home = new Float64Array(totalNodes);
    const lenMat = new Float64Array(totalNodes * totalNodes);
    for (let u = 0; u < totalNodes; u++) {
      const a = node[u], cau = nodeCos[u], sau = nodeSin[u], ti = targetOf[u];
      out[u] = dubinsLenTrig(depot.x, depot.y, depot.th, dCos, dSin, a.x, a.y, a.th, cau, sau, r);
      home[u] = dubinsLenTrig(a.x, a.y, a.th, cau, sau, depot.x, depot.y, depot.th, dCos, dSin, r);
      const row = u * totalNodes;
      for (let v = 0; v < totalNodes; v++) {
        if (targetOf[v] === ti) continue;
        const b = node[v];
        lenMat[row + v] = dubinsLenTrig(a.x, a.y, a.th, cau, sau, b.x, b.y, b.th, nodeCos[v], nodeSin[v], r);
      }
    }

    // Stage 1: Exact subset DP over all sampled configurations.
    const size = 1 << n;
    const relax = budget * 1.45;
    const cost = new Float64Array(size * totalNodes).fill(Infinity);
    const from = new Int32Array(size * totalNodes).fill(-1);
    for (let i = 0; i < n; i++) {
      for (let u = offsets[i]; u < offsets[i + 1]; u++) {
        cost[(1 << i) * totalNodes + u] = out[u];
      }
    }

    const maskScore = new Float64Array(size);
    const maskBestLen = new Float64Array(size).fill(Infinity);
    const maskBestEnd = new Int32Array(size).fill(-1);
    for (let mask = 1; mask < size; mask++) {
      let sc = 0;
      for (let i = 0; i < n; i++) if ((mask >> i) & 1) sc += targets[i].score;
      maskScore[mask] = sc;
      const base = mask * totalNodes;
      for (let i = 0; i < n; i++) {
        if (!((mask >> i) & 1)) continue;
        for (let u = offsets[i]; u < offsets[i + 1]; u++) {
          const c = cost[base + u];
          if (c > relax) continue;
          const tot = c + home[u];
          if (tot < maskBestLen[mask]) {
            maskBestLen[mask] = tot;
            maskBestEnd[mask] = u;
          }
          const row = u * totalNodes;
          for (let j = 0; j < n; j++) {
            if ((mask >> j) & 1) continue;
            const nBase = (mask | (1 << j)) * totalNodes;
            for (let v = offsets[j]; v < offsets[j + 1]; v++) {
              const nv = c + lenMat[row + v];
              if (nv < cost[nBase + v]) {
                cost[nBase + v] = nv;
                from[nBase + v] = u;
              }
            }
          }
        }
      }
    }

    // Fast center-only subset DP (n*H nodes) so large-rho boundary samples never
    // trap a subset in a worse visiting order than a smaller-radius interior tour.
    const cN = n * H;
    const cCost = new Float64Array(size * cN).fill(Infinity);
    const cFrom = new Int32Array(size * cN).fill(-1);
    const cBestLen = new Float64Array(size).fill(Infinity);
    const cBestEnd = new Int32Array(size).fill(-1);
    for (let i = 0; i < n; i++) {
      for (let h = 0; h < H; h++) {
        const u = offsets[i] + h;
        cCost[(1 << i) * cN + i * H + h] = out[u];
      }
    }
    for (let mask = 1; mask < size; mask++) {
      const base = mask * cN;
      for (let i = 0; i < n; i++) {
        if (!((mask >> i) & 1)) continue;
        for (let h = 0; h < H; h++) {
          const a = i * H + h, c = cCost[base + a];
          if (c === Infinity) continue;
          const u = offsets[i] + h;
          const tot = c + home[u];
          if (tot < cBestLen[mask]) { cBestLen[mask] = tot; cBestEnd[mask] = a; }
          const row = u * totalNodes;
          for (let j = 0; j < n; j++) {
            if ((mask >> j) & 1) continue;
            const nBase = (mask | (1 << j)) * cN;
            const jOff = offsets[j];
            for (let hb = 0; hb < H; hb++) {
              const b = j * H + hb;
              const nv = c + lenMat[row + jOff + hb];
              if (nv < cCost[nBase + b]) { cCost[nBase + b] = nv; cFrom[nBase + b] = a; }
            }
          }
        }
      }
    }

    function extractMask(mask) {
      const poses = [], order = [];
      for (let u = maskBestEnd[mask], m = mask; u >= 0;) {
        const ti = targetOf[u];
        poses.unshift(node[u]);
        order.unshift(ti);
        const prev = from[m * totalNodes + u];
        m ^= 1 << ti;
        u = prev;
      }
      return { order, poses };
    }

    function extractCenterMask(mask) {
      const poses = [], order = [];
      for (let a = cBestEnd[mask], m = mask; a >= 0;) {
        const ti = (a / H) | 0, h = a - ti * H;
        poses.unshift(node[offsets[ti] + h]);
        order.unshift(ti);
        const prev = cFrom[m * cN + a];
        m ^= 1 << ti;
        a = prev;
      }
      return { order, poses };
    }

    // Stage 2: Continuous LIO on top candidate subsets.
    let best = { score: 0, length: 0, order: [], poses: [] };
    const cands = [];
    for (let mask = 1; mask < size; mask++) {
      if ((maskBestEnd[mask] >= 0 && maskBestLen[mask] <= relax) || (cBestEnd[mask] >= 0 && cBestLen[mask] <= relax * 1.4)) {
        cands.push(mask);
      }
    }
    cands.sort((a, b) => (maskScore[b] - maskScore[a]) || (Math.min(maskBestLen[a], cBestLen[a]) - Math.min(maskBestLen[b], cBestLen[b])));

    const consider = (sc, ord, pos, passes = 8) => {
      const ref = refineSequence(depot, targets, ord, pos, r, rho, passes);
      if (ref.length <= budget + 1e-9) {
        if (sc > best.score || (sc === best.score && ref.length < best.length - 1e-9)) {
          const full = passes < 8 ? refineSequence(depot, targets, ord, ref.poses, r, rho, 8) : ref;
          if (full.length <= budget + 1e-9 && (sc > best.score || (sc === best.score && full.length < best.length - 1e-9))) {
            best = { score: sc, length: full.length, order: ord.slice(), poses: full.poses };
          }
          return full;
        }
      }
      return ref;
    };

    const tryOrderNeighbors = (sc, seedOrd, seedPos, stopOnBeat, withReloc, passes) => {
      const m = seedOrd.length;
      if (m < 2) return;
      for (let a = 0; a < m && (!stopOnBeat || sc > best.score); a++) {
        for (let b = a + 1; b < m && (!stopOnBeat || sc > best.score); b++) {
          const ord = seedOrd.slice(), pos = seedPos.slice();
          const tO = ord[a]; ord[a] = ord[b]; ord[b] = tO;
          const tP = pos[a]; pos[a] = pos[b]; pos[b] = tP;
          consider(sc, ord, pos, passes);
        }
      }
      if (!withReloc) return;
      for (let a = 0; a < m && (!stopOnBeat || sc > best.score); a++) {
        for (let b = 0; b < m && (!stopOnBeat || sc > best.score); b++) {
          if (b === a || b === a - 1) continue;
          const ord = seedOrd.slice(), pos = seedPos.slice();
          const [oA] = ord.splice(a, 1);
          const [pA] = pos.splice(a, 1);
          ord.splice(b > a ? b - 1 : b, 0, oA);
          pos.splice(b > a ? b - 1 : b, 0, pA);
          consider(sc, ord, pos, passes);
        }
      }
    };

    let refinedEqual = 0, rescues = 0;
    for (let ci = 0; ci < cands.length; ci++) {
      const mask = cands[ci];
      const sc = maskScore[mask];
      if (sc < best.score) break;
      if (sc === best.score && refinedEqual >= 6 && maskBestLen[mask] > best.length * 1.15) continue;
      if (sc === best.score) refinedEqual++;
      let ref = null, refOrd = null;
      if (maskBestEnd[mask] >= 0) {
        const ext = extractMask(mask);
        ref = consider(sc, ext.order, ext.poses, 8);
        refOrd = ext.order;
      }
      if (cBestEnd[mask] >= 0) {
        const cExt = extractCenterMask(mask);
        const sameOrd = refOrd && cExt.order.length === refOrd.length && cExt.order.every((v, k) => v === refOrd[k]);
        if (!sameOrd || sc > best.score) {
          const cRef = consider(sc, cExt.order, cExt.poses, 6);
          if (!ref || cRef.length < ref.length) { ref = cRef; refOrd = cExt.order; }
        }
      }
      if (ref && refOrd && refOrd.length > 1) {
        if (sc > best.score && rescues < 2 && ref.length > budget + 1e-9 && ref.length <= budget * 1.15) {
          rescues++;
          tryOrderNeighbors(sc, refOrd, ref.poses, true, true, 5);
        }
      }
    }

    // Stage 3: Claim any unvisited target whose sensing disk is crossed by the tour at zero extra length.
    let built = buildLegs(depot, best.poses, r);
    const visited = new Uint8Array(n);
    for (const ti of best.order) visited[ti] = 1;
    let addedFree = true;
    while (addedFree && built.legs.length) {
      addedFree = false;
      for (let legIdx = 0; legIdx < built.legs.length && !addedFree; legIdx++) {
        const leg = built.legs[legIdx];
        if (leg.length <= 1e-9) continue;
        const pts = DubinsCore.samplePath(leg.start, leg.word, leg.tpq, r, 0.05);
        for (let ti = 0; ti < n && !addedFree; ti++) {
          if (visited[ti]) continue;
          const c = targets[ti];
          let bestPt = null, bestD = rho * (1 - 1e-6);
          for (let pi = 0; pi < pts.length; pi++) {
            const d = Math.hypot(pts[pi].x - c.x, pts[pi].y - c.y);
            if (d <= bestD) { bestD = d; bestPt = pts[pi]; }
          }
          if (bestPt) {
            const candOrder = best.order.slice(0, legIdx).concat([ti], best.order.slice(legIdx));
            const candPoses = best.poses.slice(0, legIdx).concat([{ x: bestPt.x, y: bestPt.y, th: angMod(bestPt.th) }], best.poses.slice(legIdx));
            const candBuilt = buildLegs(depot, candPoses, r);
            if (candBuilt.length <= budget + 1e-7) {
              visited[ti] = 1;
              best = { score: best.score + targets[ti].score, length: candBuilt.length, order: candOrder, poses: candPoses };
              const refFree = refineSequence(depot, targets, best.order, best.poses, r, rho, 4);
              if (refFree.length <= best.length + 1e-9) {
                best.poses = refFree.poses;
                best.length = refFree.length;
              }
              built = buildLegs(depot, best.poses, r);
              addedFree = true;
            }
          }
        }
      }
    }
    if (built.length > budget + 1e-7) {
      // Safety fallback if rounding pushed slightly past budget: fall back to exact baseline.
      const base = solve(depot, targets, budget, r);
      return { ...base, poses: base.order.map((i, k) => base.legs[k + 1] ? base.legs[k + 1].start : { x: targets[i].x, y: targets[i].y, th: 0 }) };
    }
    return { score: best.score, length: built.length, order: best.order, poses: best.poses, legs: built.legs };
  }

  // Dubins Team Orienteering Problem (DTOP, Sundar, Sanjeevi, and Montez,
  // EJTL, 2022): m identical Dubins vehicles share a depot and a per-vehicle
  // length budget, collecting each target's score at most once to maximize
  // total team score on the H-heading discretized graph.
  function solveTeam(depot, targets, budget, r, vehicleCount) {
    const t0 = typeof performance !== 'undefined' ? performance.now() : 0;
    const m = Math.max(1, Math.floor(vehicleCount || 1));
    const n = targets.length;
    const emptyRoute = (v) => ({ vehicle: v, score: 0, length: 0, utilization: 0, order: [], poses: [], legs: [] });
    if (n === 0 || !(budget > 0)) {
      const routes = Array.from({ length: m }, (_, v) => emptyRoute(v));
      return {
        score: 0, totalLength: 0, maxLength: 0, budget, vehicleCount: m,
        routes, visited: [],
        singleBaseline: { score: 0, length: 0, order: [] },
        method: n <= 10 ? 'exact-dp' : 'vns',
        solveMs: typeof performance !== 'undefined' ? performance.now() - t0 : 0,
      };
    }

    // Build H_TEAM-heading nodes for all targets (16 for n <= 6, 8 otherwise) and precompute pairwise Dubins distances.
    const HT = n <= 6 ? H_DOP : H;
    const N = n * HT;
    const node = new Array(N);
    const nodeCos = new Float64Array(N);
    const nodeSin = new Float64Array(N);
    for (let i = 0; i < n; i++) {
      const tx = targets[i].x, ty = targets[i].y;
      for (let h = 0; h < HT; h++) {
        const th = (h * TAU) / HT;
        const u = i * HT + h;
        node[u] = { x: tx, y: ty, th };
        nodeCos[u] = Math.cos(th);
        nodeSin[u] = Math.sin(th);
      }
    }
    const dCos = Math.cos(depot.th), dSin = Math.sin(depot.th);
    const out = new Float64Array(N);
    const home = new Float64Array(N);
    const lenMat = new Float64Array(N * N);
    for (let u = 0; u < N; u++) {
      const a = node[u], cau = nodeCos[u], sau = nodeSin[u], ti = (u / HT) | 0;
      out[u] = dubinsLenTrig(depot.x, depot.y, depot.th, dCos, dSin, a.x, a.y, a.th, cau, sau, r);
      home[u] = dubinsLenTrig(a.x, a.y, a.th, cau, sau, depot.x, depot.y, depot.th, dCos, dSin, r);
      const row = u * N;
      for (let v = 0; v < N; v++) {
        if (((v / HT) | 0) === ti) continue;
        const b = node[v];
        lenMat[row + v] = dubinsLenTrig(a.x, a.y, a.th, cau, sau, b.x, b.y, b.th, nodeCos[v], nodeSin[v], r);
      }
    }

    // Helper: optimal discretized headings along a fixed target sequence.
    function evalSeq(seq) {
      const len = seq.length;
      if (len === 0) return { length: 0, headings: [] };
      let prev = new Float64Array(HT);
      const t0i = seq[0];
      for (let h = 0; h < HT; h++) prev[h] = out[t0i * HT + h];
      const back = new Int8Array(len * HT);
      for (let step = 1; step < len; step++) {
        const cur = new Float64Array(HT).fill(Infinity);
        const uOff = seq[step - 1] * HT, vOff = seq[step] * HT;
        for (let hu = 0; hu < HT; hu++) {
          const c = prev[hu];
          if (c > budget + 1e-6) continue;
          const row = (uOff + hu) * N + vOff;
          for (let hv = 0; hv < HT; hv++) {
            const val = c + lenMat[row + hv];
            if (val < cur[hv]) {
              cur[hv] = val;
              back[step * HT + hv] = hu;
            }
          }
        }
        prev = cur;
      }
      const lastOff = seq[len - 1] * HT;
      let bestL = Infinity, bestH = -1;
      for (let h = 0; h < HT; h++) {
        const tot = prev[h] + home[lastOff + h];
        if (tot < bestL) { bestL = tot; bestH = h; }
      }
      if (bestH < 0) return { length: Infinity, headings: [] };
      const headings = new Array(len);
      let hCur = bestH;
      for (let step = len - 1; step >= 0; step--) {
        headings[step] = hCur;
        if (step > 0) hCur = back[step * HT + hCur];
      }
      return { length: bestL, headings };
    }

    function finalizeRoutes(rawRoutes, singleBaseline, method) {
      const builtRoutes = [];
      for (const rr of rawRoutes) {
        if (!rr.order.length) continue;
        const built = buildLegs(depot, rr.poses, r);
        const sc = rr.order.reduce((s, ti) => s + targets[ti].score, 0);
        builtRoutes.push({
          vehicle: 0,
          score: sc,
          length: built.length,
          utilization: budget > 0 ? built.length / budget : 0,
          order: rr.order.slice(),
          poses: rr.poses.slice(),
          legs: built.legs,
        });
      }
      builtRoutes.sort((a, b) => (b.score - a.score) || (a.order[0] - b.order[0]));
      while (builtRoutes.length < m) builtRoutes.push(emptyRoute(builtRoutes.length));
      let totalScore = 0, totalLength = 0, maxLength = 0;
      const visited = [];
      for (let v = 0; v < m; v++) {
        builtRoutes[v].vehicle = v;
        totalScore += builtRoutes[v].score;
        totalLength += builtRoutes[v].length;
        if (builtRoutes[v].length > maxLength) maxLength = builtRoutes[v].length;
        for (const ti of builtRoutes[v].order) visited.push(ti);
      }
      return {
        score: totalScore,
        totalLength,
        maxLength,
        budget,
        vehicleCount: m,
        routes: builtRoutes,
        visited,
        singleBaseline,
        method,
        solveMs: typeof performance !== 'undefined' ? performance.now() - t0 : 0,
      };
    }

    // Exact D-DTOP subset DP + continuous heading refinement + set-packing DP (Sundar et al., 2022, Eq. 1-4) for n <= 10.
    if (n <= 10) {
      const size = 1 << n;
      const relax = budget * 1.12;
      const cost = new Float64Array(size * N).fill(Infinity);
      const from = new Int32Array(size * N).fill(-1);
      for (let a = 0; a < N; a++) cost[(1 << ((a / HT) | 0)) * N + a] = out[a];

      const maskScore = new Float64Array(size);
      const bestMaskLen = new Float64Array(size).fill(Infinity);
      const bestMaskEnd = new Int32Array(size).fill(-1);

      for (let mask = 1; mask < size; mask++) {
        let sc = 0;
        for (let i = 0; i < n; i++) if ((mask >> i) & 1) sc += targets[i].score;
        maskScore[mask] = sc;
        const base = mask * N;
        for (let a = 0; a < N; a++) {
          const c = cost[base + a];
          if (c > relax + 1e-6) continue;
          const tot = c + home[a];
          if (tot < bestMaskLen[mask]) {
            bestMaskLen[mask] = tot;
            bestMaskEnd[mask] = a;
          }
          const row = a * N;
          for (let j = 0; j < n; j++) {
            if ((mask >> j) & 1) continue;
            const nBase = (mask | (1 << j)) * N;
            const jOff = j * HT;
            for (let h = 0; h < HT; h++) {
              const b = jOff + h;
              const v = c + lenMat[row + b];
              if (v < cost[nBase + b]) {
                cost[nBase + b] = v;
                from[nBase + b] = a;
              }
            }
          }
        }
      }

      function extractMaskRaw(mask) {
        const order = [], poses = [];
        for (let a = bestMaskEnd[mask], cur = mask; a >= 0;) {
          const ti = (a / HT) | 0;
          order.unshift(ti);
          poses.unshift(node[a]);
          const prev = from[cur * N + a];
          cur ^= 1 << ti;
          a = prev;
        }
        return { order, poses };
      }

      // Continuously refine headings for feasible / near-budget single-vehicle masks
      // before running exact set-packing DP over k = 1..m vehicles.
      const refinedMasks = new Array(size);
      for (let mask = 1; mask < size; mask++) {
        if (bestMaskEnd[mask] < 0 || bestMaskLen[mask] > relax) {
          bestMaskLen[mask] = Infinity;
          continue;
        }
        const ext = extractMaskRaw(mask);
        const ref = refinePointHeadings(depot, ext.poses, r);
        const poses = ref.length < bestMaskLen[mask] ? ref.poses : ext.poses;
        const exactLen = buildLegs(depot, poses, r).length;
        if (exactLen <= budget + 1e-9) {
          bestMaskLen[mask] = exactLen;
          refinedMasks[mask] = { order: ext.order, poses };
        } else {
          bestMaskLen[mask] = Infinity;
        }
      }

      function extractMask(mask) {
        return refinedMasks[mask] || extractMaskRaw(mask);
      }

      // Single-vehicle baseline (k = 1) directly from the feasible single-vehicle table.
      let baseMask = 0, baseScore = 0, baseLen = 0;
      for (let mask = 1; mask < size; mask++) {
        if (bestMaskLen[mask] === Infinity) continue;
        if (maskScore[mask] > baseScore || (maskScore[mask] === baseScore && bestMaskLen[mask] < baseLen - 1e-9)) {
          baseMask = mask;
          baseScore = maskScore[mask];
          baseLen = bestMaskLen[mask];
        }
      }
      const baseExt = baseMask > 0 ? extractMask(baseMask) : { order: [], poses: [] };
      const baseExactLen = baseMask > 0 ? buildLegs(depot, baseExt.poses, r).length : 0;
      const singleBaseline = { score: baseScore, length: baseExactLen, order: baseExt.order };

      // Exact set-packing DP over k = 1..m disjoint feasible routes.
      const dp = Array.from({ length: m + 1 }, () => new Float64Array(size).fill(Infinity));
      const dpMax = Array.from({ length: m + 1 }, () => new Float64Array(size).fill(Infinity));
      const split = Array.from({ length: m + 1 }, () => new Int32Array(size));
      dp[1][0] = 0;
      dpMax[1][0] = 0;
      for (let mask = 1; mask < size; mask++) {
        if (bestMaskLen[mask] < Infinity) {
          dp[1][mask] = bestMaskLen[mask];
          dpMax[1][mask] = bestMaskLen[mask];
          split[1][mask] = mask;
        }
      }
      for (let k = 2; k <= m; k++) {
        dp[k].set(dp[k - 1]);
        dpMax[k].set(dpMax[k - 1]);
        for (let mask = 1; mask < size; mask++) {
          for (let sub = (mask - 1) & mask; sub > 0; sub = (sub - 1) & mask) {
            const lSub = bestMaskLen[sub];
            if (lSub === Infinity) continue;
            const rem = mask ^ sub;
            const lRem = dp[k - 1][rem];
            if (lRem === Infinity) continue;
            const tot = lRem + lSub;
            const mx = Math.max(dpMax[k - 1][rem], lSub);
            if (tot < dp[k][mask] - 1e-9 || (Math.abs(tot - dp[k][mask]) <= 1e-9 && mx < dpMax[k][mask] - 1e-9)) {
              dp[k][mask] = tot;
              dpMax[k][mask] = mx;
              split[k][mask] = sub;
            }
          }
        }
      }

      let bestM = 0, bestScore = 0, bestTotal = 0, bestMax = 0;
      for (let mask = 1; mask < size; mask++) {
        if (dp[m][mask] === Infinity) continue;
        const sc = maskScore[mask], tot = dp[m][mask], mx = dpMax[m][mask];
        if (
          sc > bestScore
          || (sc === bestScore && tot < bestTotal - 1e-9)
          || (sc === bestScore && Math.abs(tot - bestTotal) <= 1e-9 && mx < bestMax - 1e-9)
        ) {
          bestM = mask; bestScore = sc; bestTotal = tot; bestMax = mx;
        }
      }

      const routeMasks = [];
      for (let k = m, cur = bestM; k >= 1 && cur > 0; k--) {
        const sub = split[k][cur];
        if (sub > 0) {
          routeMasks.push(sub);
          cur ^= sub;
        }
      }
      const rawRoutes = routeMasks.map((mask) => extractMask(mask));
      return finalizeRoutes(rawRoutes, singleBaseline, 'exact-dp');
    }

    // Heuristic fallback for larger target sets (n > 10): parallel greedy
    // insertion + multi-route local search (2-opt, relocate, swap, reinsert).
    function solveHeuristic(numVeh, seedRoutes) {
      const seqs = Array.from({ length: numVeh }, (_, v) => (seedRoutes && seedRoutes[v] ? seedRoutes[v].slice() : []));
      const used = new Uint8Array(n);
      for (const s of seqs) for (const ti of s) used[ti] = 1;
      const lens = seqs.map((s) => evalSeq(s).length);

      function greedyInsert() {
        while (true) {
          let bestGain = -1, bestMove = null;
          for (let ti = 0; ti < n; ti++) {
            if (used[ti]) continue;
            for (let v = 0; v < numVeh; v++) {
              const s = seqs[v];
              for (let pos = 0; pos <= s.length; pos++) {
                const cand = s.slice(0, pos).concat([ti], s.slice(pos));
                const ev = evalSeq(cand);
                if (ev.length <= budget - 1e-7) {
                  const delta = Math.max(0.05, ev.length - lens[v]);
                  const gain = targets[ti].score / delta;
                  if (gain > bestGain) {
                    bestGain = gain;
                    bestMove = { ti, v, cand, len: ev.length };
                  }
                }
              }
              if (s.length === 0) break; // symmetric empty routes
            }
          }
          if (!bestMove) break;
          used[bestMove.ti] = 1;
          seqs[bestMove.v] = bestMove.cand;
          lens[bestMove.v] = bestMove.len;
        }
      }

      greedyInsert();

      const deadline = t0 + 45;
      let improved = true;
      while (improved && (typeof performance === 'undefined' || performance.now() < deadline)) {
        improved = false;
        // 1. Intra-route 2-opt
        for (let v = 0; v < numVeh; v++) {
          const s = seqs[v];
          for (let a = 0; a < s.length - 1; a++) {
            for (let b = a + 1; b < s.length; b++) {
              const cand = s.slice(0, a).concat(s.slice(a, b + 1).reverse(), s.slice(b + 1));
              const ev = evalSeq(cand);
              if (ev.length < lens[v] - 1e-6) {
                seqs[v] = cand; lens[v] = ev.length; improved = true;
              }
            }
          }
        }
        // 2. Inter-route relocate
        for (let u = 0; u < numVeh && numVeh > 1; u++) {
          for (let idx = 0; idx < seqs[u].length; idx++) {
            const ti = seqs[u][idx];
            const remU = seqs[u].slice(0, idx).concat(seqs[u].slice(idx + 1));
            const evU = evalSeq(remU);
            for (let v = 0; v < numVeh; v++) {
              if (v === u) continue;
              for (let pos = 0; pos <= seqs[v].length; pos++) {
                const addV = seqs[v].slice(0, pos).concat([ti], seqs[v].slice(pos));
                const evV = evalSeq(addV);
                if (evV.length <= budget - 1e-7 && evU.length + evV.length < lens[u] + lens[v] - 1e-6) {
                  seqs[u] = remU; lens[u] = evU.length;
                  seqs[v] = addV; lens[v] = evV.length;
                  improved = true;
                  break;
                }
              }
              if (improved) break;
            }
            if (improved) break;
          }
          if (improved) break;
        }
        // 3. Inter-route 1-1 swap
        for (let u = 0; u < numVeh && numVeh > 1 && !improved; u++) {
          for (let v = u + 1; v < numVeh && !improved; v++) {
            for (let ia = 0; ia < seqs[u].length && !improved; ia++) {
              for (let ib = 0; ib < seqs[v].length && !improved; ib++) {
                const candU = seqs[u].slice(), candV = seqs[v].slice();
                const tmp = candU[ia]; candU[ia] = candV[ib]; candV[ib] = tmp;
                const evU = evalSeq(candU), evV = evalSeq(candV);
                if (evU.length <= budget - 1e-7 && evV.length <= budget - 1e-7 && evU.length + evV.length < lens[u] + lens[v] - 1e-6) {
                  seqs[u] = candU; lens[u] = evU.length;
                  seqs[v] = candV; lens[v] = evV.length;
                  improved = true;
                }
              }
            }
          }
        }
        // 4. Try inserting any newly feasible unvisited target or replacing a lower-score target
        const prevCount = used.reduce((a, b) => a + b, 0);
        greedyInsert();
        if (used.reduce((a, b) => a + b, 0) > prevCount) improved = true;
        for (let ti = 0; ti < n && !improved; ti++) {
          if (used[ti]) continue;
          for (let v = 0; v < numVeh && !improved; v++) {
            for (let idx = 0; idx < seqs[v].length && !improved; idx++) {
              const oldT = seqs[v][idx];
              if (targets[ti].score <= targets[oldT].score) continue;
              const cand = seqs[v].slice();
              cand[idx] = ti;
              const ev = evalSeq(cand);
              if (ev.length <= budget - 1e-7) {
                used[oldT] = 0; used[ti] = 1;
                seqs[v] = cand; lens[v] = ev.length;
                improved = true;
              }
            }
          }
        }
      }
      return seqs.map((seq) => {
        const ev = evalSeq(seq);
        return {
          order: seq,
          poses: seq.map((ti, k) => node[ti * HT + ev.headings[k]]),
          score: seq.reduce((s, ti) => s + targets[ti].score, 0),
          length: ev.length,
        };
      });
    }

    const baseRes = solveHeuristic(1, null)[0];
    const baseExact = buildLegs(depot, baseRes.poses, r).length;
    const singleBaseline = { score: baseRes.score, length: baseExact, order: baseRes.order };

    let teamRaw = solveHeuristic(m, null);
    const teamSc = teamRaw.reduce((s, rr) => s + rr.score, 0);
    if (teamSc < singleBaseline.score) {
      teamRaw = solveHeuristic(m, [baseRes.order]);
    }
    return finalizeRoutes(teamRaw, singleBaseline, 'vns');
  }

  return { solve, solveNeighborhoods, solveTeam };
})();
