// Sampled + continuously refined Dubins TSP with disk neighborhoods, after
// J. T. Isaacs and J. P. Hespanha, "Dubins traveling salesman problem with
// neighborhoods: A graph-based approach," Algorithms 6(1), 2013.
// Halton samples on disk boundaries (plus lens intersections for overlapping
// disks) are solved to exact discrete optimality by bitmask DP (Problem 2.2),
// followed by continuous coordinate and heading refinement inside each disk
// (and disk intersection) to approach the continuous DTSPN optimum.
// No DOM access. Requires dtspn.js (shortest Dubins leg).

const DtspnSampled = (() => {
  const TAU = 2 * Math.PI;
  const PI = Math.PI;
  const PHI = 0.5 * (Math.sqrt(5) - 1);

  function halton(i, base) {
    let f = 1, v = 0;
    while (i > 0) { f /= base; v += f * (i % base); i = Math.floor(i / base); }
    return v;
  }

  function wrap2pi(a) {
    a %= TAU;
    return a < 0 ? a + TAU : a;
  }

  // perDisk samples on each disk boundary, plus intersection-lens points when
  // disks overlap. The boundary sample sets are nested in perDisk.
  function samples(centers, rho, perDisk) {
    const n = centers.length, out = [];
    for (let k = 0; k < perDisk; k++) {
      for (let d = 0; d < n; d++) {
        const c = centers[d];
        const i = k * n + d + 1, a = TAU * halton(i, 2);
        const q = { x: c.x + rho * Math.cos(a), y: c.y + rho * Math.sin(a), th: TAU * halton(i, 3), disk: d };
        let mask = 1 << d;
        for (let j = 0; j < n; j++) {
          if (Math.hypot(q.x - centers[j].x, q.y - centers[j].y) <= rho + 1e-9) mask |= (1 << j);
        }
        q.mask = mask;
        out.push(q);
      }
    }
    // Add overlap-midpoint samples for intersecting disk pairs so a single
    // interior pose covering multiple disks is always represented.
    if (rho > 1e-9 && n >= 2) {
      const nH = Math.min(8, Math.max(4, Math.floor(perDisk / 5)));
      for (let i = 0; i < n; i++) {
        for (let j = i + 1; j < n; j++) {
          const dist = Math.hypot(centers[i].x - centers[j].x, centers[i].y - centers[j].y);
          if (dist <= 2 * rho - 1e-9) {
            const mx = 0.5 * (centers[i].x + centers[j].x);
            const my = 0.5 * (centers[i].y + centers[j].y);
            let mask = 0;
            for (let d = 0; d < n; d++) {
              if (Math.hypot(mx - centers[d].x, my - centers[d].y) <= rho + 1e-9) mask |= (1 << d);
            }
            for (let h = 0; h < nH; h++) {
              out.push({ x: mx, y: my, th: (h * TAU) / nH, disk: i, mask });
            }
          }
        }
      }
    }
    return out;
  }

  // Shortest closed sequence of samples that covers all disks. Every sample
  // after the first covers at least one new disk; by the triangle inequality of
  // the Dubins distance, other samples never shorten a tour.
  function solveSamples(S, n, r) {
    const m = S.length, full = (1 << n) - 1;
    const D = new Float64Array(m * m);
    for (let i = 0; i < m; i++) {
      for (let j = 0; j < m; j++) {
        if (i !== j) D[i * m + j] = DTSPN.leg(S[i], S[j], r).length;
      }
    }
    const cost = new Float64Array((full + 1) * m), back = new Int32Array((full + 1) * m);
    let best = Infinity, bestSeq = null;
    for (let s = 0; s < m; s++) {
      if (!(S[s].mask & 1)) continue;
      cost.fill(Infinity);
      cost[S[s].mask * m + s] = 0;
      for (let mask = S[s].mask; mask <= full; mask++) {
        for (let i = 0; i < m; i++) {
          const v = cost[mask * m + i];
          if (v >= best) continue;
          if (mask === full) {
            const total = v + D[i * m + s];
            if (total < best) {
              best = total;
              bestSeq = [];
              for (let k = i, set = mask; ;) {
                bestSeq.unshift(k);
                if (k === s) break;
                const prev = back[set * m + k];
                k = prev % m; set = (prev - k) / m;
              }
            }
            continue;
          }
          for (let j = 0; j < m; j++) {
            const next = mask | S[j].mask;
            if (next === mask) continue;
            const t = v + D[i * m + j], at = next * m + j;
            if (t < cost[at]) { cost[at] = t; back[at] = mask * m + i; }
          }
        }
      }
    }
    return { length: best, seq: bestSeq };
  }

  // Check that point (x, y) lies inside every disk indexed in mask.
  function insideMask(x, y, centers, rho, mask) {
    const r2 = (rho + 1e-12) * (rho + 1e-12);
    for (let d = 0; d < centers.length; d++) {
      if ((mask >> d) & 1) {
        const dx = x - centers[d].x, dy = y - centers[d].y;
        if (dx * dx + dy * dy > r2) return false;
      }
    }
    return true;
  }

  // Project (x, y) back into the intersection of all disks in mask (POCS).
  function projectMask(x, y, centers, rho, mask) {
    let px = x, py = y;
    const disks = [];
    for (let d = 0; d < centers.length; d++) if ((mask >> d) & 1) disks.push(centers[d]);
    if (disks.length === 1) {
      const c = disks[0], dx = px - c.x, dy = py - c.y, dist = Math.hypot(dx, dy);
      if (dist > rho) { const s = (rho - 1e-12) / dist; px = c.x + dx * s; py = c.y + dy * s; }
      return { x: px, y: py };
    }
    for (let it = 0; it < 10; it++) {
      let ok = true;
      for (let i = 0; i < disks.length; i++) {
        const c = disks[i], dx = px - c.x, dy = py - c.y, dist = Math.hypot(dx, dy);
        if (dist > rho) {
          const s = (rho - 1e-12) / dist;
          px = c.x + dx * s; py = c.y + dy * s;
          ok = false;
        }
      }
      if (ok) break;
    }
    return insideMask(px, py, centers, rho, mask) ? { x: px, y: py } : null;
  }

  // Golden-section 1D heading optimization at fixed position p between prev and next.
  function optHeading(prev, p, next, r, thInit, win) {
    const evalTh = (th) => {
      const q = { x: p.x, y: p.y, th: wrap2pi(th) };
      return DTSPN.leg(prev, q, r).length + DTSPN.leg(q, next, r).length;
    };
    let lo = thInit - win, hi = thInit + win;
    let c1 = hi - PHI * (hi - lo), c2 = lo + PHI * (hi - lo);
    let f1 = evalTh(c1), f2 = evalTh(c2);
    for (let it = 0; it < 14; it++) {
      if (f1 < f2) { hi = c2; c2 = c1; f2 = f1; c1 = hi - PHI * (hi - lo); f1 = evalTh(c1); }
      else { lo = c1; c1 = c2; f1 = f2; c2 = lo + PHI * (hi - lo); f2 = evalTh(c2); }
    }
    const mid = 0.5 * (lo + hi);
    return { th: wrap2pi(mid), cost: evalTh(mid) };
  }

  // Continuous multi-scale refinement of pose positions (inside each covered disk
  // or disk intersection) and headings along a closed tour.
  function refineTour(centers, rho, r, initPoses) {
    const k = initPoses.length;
    if (k <= 1) return initPoses.map((q) => ({ ...q }));
    const poses = initPoses.map((q) => ({ x: q.x, y: q.y, th: wrap2pi(q.th), disk: q.disk, mask: q.mask }));
    const pairCost = (i, q) => {
      const prev = poses[(i + k - 1) % k], next = poses[(i + 1) % k];
      return DTSPN.leg(prev, q, r).length + DTSPN.leg(q, next, r).length;
    };

    // 1. Coarse heading sweep + boundary/chord snap for each pose.
    for (let pass = 0; pass < 2; pass++) {
      for (let i = 0; i < k; i++) {
        const prev = poses[(i + k - 1) % k], next = poses[(i + 1) % k];
        let bestQ = poses[i], bestC = pairCost(i, bestQ);
        // Try pulling point onto the straight segment from prev to next (projected into mask).
        if (rho > 1e-9) {
          const sx = next.x - prev.x, sy = next.y - prev.y, s2 = sx * sx + sy * sy;
          const t = s2 > 1e-12 ? Math.max(0, Math.min(1, ((bestQ.x - prev.x) * sx + (bestQ.y - prev.y) * sy) / s2)) : 0.5;
          const proj = projectMask(prev.x + t * sx, prev.y + t * sy, centers, rho, bestQ.mask);
          if (proj) {
            const angSeg = Math.atan2(sy, sx);
            for (const th of [bestQ.th, angSeg, wrap2pi(angSeg + PI)]) {
              const cand = { ...bestQ, x: proj.x, y: proj.y, th: wrap2pi(th) };
              const c = pairCost(i, cand);
              if (c < bestC - 1e-9) { bestC = c; bestQ = cand; }
            }
          }
        }
        // Global heading scan (12 angles) + golden-section polish.
        let bestTh = bestQ.th;
        for (let h = 0; h < 12; h++) {
          const th = (h * TAU) / 12;
          const c = pairCost(i, { ...bestQ, th });
          if (c < bestC - 1e-9) { bestC = c; bestTh = th; }
        }
        const opt = optHeading(prev, bestQ, next, r, bestTh, TAU / 12);
        if (opt.cost < bestC - 1e-9) { bestC = opt.cost; bestQ = { ...bestQ, th: opt.th }; }
        else bestQ = { ...bestQ, th: bestTh };
        poses[i] = bestQ;
      }
    }

    // 2. Multi-scale joint (x, y, th) coordinate + diagonal pattern search.
    const posScales = rho > 1e-9 ? [0.45 * rho, 0.2 * rho, 0.08 * rho, 0.03 * rho, 0.01 * rho, 0.003 * rho] : [0];
    const thScales = [0.35, 0.16, 0.07, 0.03, 0.012, 0.004];
    const nScales = Math.max(posScales.length, thScales.length);
    for (let si = 0; si < nScales; si++) {
      const sp = posScales[Math.min(si, posScales.length - 1)];
      const st = thScales[Math.min(si, thScales.length - 1)];
      for (let sweep = 0; sweep < 3; sweep++) {
        let moved = false;
        for (let i = 0; i < k; i++) {
          let cur = poses[i], curC = pairCost(i, cur);
          const prev = poses[(i + k - 1) % k], next = poses[(i + 1) % k];
          if (sp > 1e-9) {
            const dirs = [
              [sp, 0], [-sp, 0], [0, sp], [0, -sp],
              [0.707 * sp, 0.707 * sp], [-0.707 * sp, 0.707 * sp],
              [0.707 * sp, -0.707 * sp], [-0.707 * sp, -0.707 * sp],
            ];
            for (let di = 0; di < dirs.length; di++) {
              const proj = projectMask(cur.x + dirs[di][0], cur.y + dirs[di][1], centers, rho, cur.mask);
              if (!proj) continue;
              const cand = { ...cur, x: proj.x, y: proj.y };
              const c = pairCost(i, cand);
              if (c < curC - 1e-8) { cur = cand; curC = c; moved = true; }
            }
          }
          // Refine heading with golden section around current heading.
          const opt = optHeading(prev, cur, next, r, cur.th, st * 2.5);
          if (opt.cost < curC - 1e-8) { cur = { ...cur, th: opt.th }; curC = opt.cost; moved = true; }
          poses[i] = cur;
        }
        if (!moved) break;
      }
    }

    // Recompute exact coverage mask for each refined pose.
    for (let i = 0; i < k; i++) {
      let mask = poses[i].mask;
      for (let d = 0; d < centers.length; d++) {
        if (Math.hypot(poses[i].x - centers[d].x, poses[i].y - centers[d].y) <= rho + 1e-7) mask |= (1 << d);
      }
      poses[i].mask = mask;
    }
    return poses;
  }

  function tourLength(poses, r) {
    const k = poses.length;
    if (k <= 1) return TAU * r;
    let sum = 0;
    for (let i = 0; i < k; i++) sum += DTSPN.leg(poses[i], poses[(i + 1) % k], r).length;
    return sum;
  }

  // Build an initial pose list along a given disk order (pulling each point
  // onto its disk boundary toward the bisector of neighbors) and refine it.
  function solveOrderContinuous(centers, order, rho, r) {
    const n = order.length;
    const init = order.map((d, i) => {
      const prev = centers[order[(i + n - 1) % n]];
      const cur = centers[d];
      const next = centers[order[(i + 1) % n]];
      const v1x = prev.x - cur.x, v1y = prev.y - cur.y, l1 = Math.hypot(v1x, v1y) || 1;
      const v2x = next.x - cur.x, v2y = next.y - cur.y, l2 = Math.hypot(v2x, v2y) || 1;
      let bx = v1x / l1 + v2x / l2, by = v1y / l1 + v2y / l2;
      const bl = Math.hypot(bx, by);
      let x = cur.x, y = cur.y;
      if (rho > 1e-9 && bl > 1e-6) { x += (rho * 0.999) * bx / bl; y += (rho * 0.999) * by / bl; }
      const th = wrap2pi(Math.atan2(next.y - prev.y, next.x - prev.x));
      let mask = 1 << d;
      for (let j = 0; j < centers.length; j++) {
        if (Math.hypot(x - centers[j].x, y - centers[j].y) <= rho + 1e-9) mask |= (1 << j);
      }
      return { x, y, th, disk: d, mask };
    });
    const ref = refineTour(centers, rho, r, init);
    return { poses: ref, length: tourLength(ref, r) };
  }

  function solve(centers, rho, r, perDisk) {
    const n = centers.length;
    const S = samples(centers, rho, perDisk);
    const res = solveSamples(S, n, r);
    const discPoses = res.seq.map((i) => S[i]);
    if (discPoses.length === 1) {
      const q = discPoses[0];
      const order = [];
      for (let j = 0; j < n; j++) order.push(j);
      return { length: TAU * r, poses: discPoses, order, loiter: true, legs: [{ start: q, word: 'LSL', tpq: [PI, 0, PI], length: TAU * r }] };
    }

    // Refine the exact discrete DP solution continuously.
    let bestPoses = refineTour(centers, rho, r, discPoses);
    let bestLen = tourLength(bestPoses, r);

    // Also test the reversed orientation of the DP tour and (for n <= 5) alternative
    // Euclidean-short orders via continuous refinement in case sampling favored a
    // suboptimal order.
    const revDisc = discPoses.slice().reverse().map((q) => ({ ...q, th: wrap2pi(q.th + PI) }));
    const refRev = refineTour(centers, rho, r, revDisc);
    const revLen = tourLength(refRev, r);
    if (revLen < bestLen - 1e-7) { bestPoses = refRev; bestLen = revLen; }

    if (n >= 3 && n <= 6) {
      // Enumerate cyclic orders; for n <= 5 screen all (n-1)! orders by quick
      // 8-heading Dubins cyclic DP and continuously refine the top 8 orders.
      const orders = [];
      const perm = (seq, rest, acc) => {
        if (!rest.length) {
          const dEnd = Math.hypot(centers[seq[seq.length - 1]].x - centers[seq[0]].x, centers[seq[seq.length - 1]].y - centers[seq[0]].y);
          orders.push({ seq, score: acc + dEnd });
          return;
        }
        for (let i = 0; i < rest.length; i++) {
          const nxt = rest[i], prev = seq[seq.length - 1];
          const step = Math.hypot(centers[nxt].x - centers[prev].x, centers[nxt].y - centers[prev].y);
          perm(seq.concat(nxt), rest.slice(0, i).concat(rest.slice(i + 1)), acc + step);
        }
      };
      perm([0], Array.from({ length: n - 1 }, (_, i) => i + 1), 0);
      if (n <= 5) {
        const H = 8;
        const hs = Array.from({ length: H }, (_, h) => (h * TAU) / H);
        const tab = Array.from({ length: n }, () => new Array(n));
        for (let i = 0; i < n; i++) {
          for (let j = 0; j < n; j++) {
            if (i === j) continue;
            const m = new Float64Array(H * H);
            for (let a = 0; a < H; a++) {
              for (let b = 0; b < H; b++) {
                m[a * H + b] = DTSPN.leg({ x: centers[i].x, y: centers[i].y, th: hs[a] }, { x: centers[j].x, y: centers[j].y, th: hs[b] }, r).length;
              }
            }
            tab[i][j] = m;
          }
        }
        for (let oi = 0; oi < orders.length; oi++) {
          const seq = orders[oi].seq;
          let dBest = Infinity;
          for (let s = 0; s < H; s++) {
            let dp = new Float64Array(H).fill(Infinity); dp[s] = 0;
            for (let t = 0; t < n; t++) {
              const ndp = new Float64Array(H).fill(Infinity);
              const m = tab[seq[t]][seq[(t + 1) % n]];
              for (let a = 0; a < H; a++) {
                if (dp[a] >= dBest) continue;
                for (let b = 0; b < H; b++) {
                  const v = dp[a] + m[a * H + b];
                  if (v < ndp[b]) ndp[b] = v;
                }
              }
              dp = ndp;
            }
            if (dp[s] < dBest) dBest = dp[s];
          }
          orders[oi].score = dBest;
        }
      }
      orders.sort((a, b) => a.score - b.score);
      const tryCount = Math.min(orders.length, n <= 5 ? 10 : 4);
      for (let oi = 0; oi < tryCount; oi++) {
        const cand = solveOrderContinuous(centers, orders[oi].seq, rho, r);
        if (cand.length < bestLen - 1e-7) { bestPoses = cand.poses; bestLen = cand.length; }
      }
    }

    const order = [];
    bestPoses.forEach((q) => { for (let j = 0; j < n; j++) if ((q.mask >> j) & 1 && !order.includes(j)) order.push(j); });
    const legs = bestPoses.map((a, i) => ({ start: a, ...DTSPN.leg(a, bestPoses[(i + 1) % bestPoses.length], r) }));
    return { length: bestLen, poses: bestPoses, order, legs, loiter: false };
  }

  return { halton, samples, solveSamples, solve };
})();
