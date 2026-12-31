// Coverage of a polygonal region by a Dubins car. No DOM access. Needs
// dubins-core.js.
//
// Method: J. S. Lewis, W. Edwards, K. Benson, I. Rekleitis, and J. M. O'Kane,
// "Semi-boustrophedon coverage with a Dubins vehicle," IEEE/RSJ IROS, 2017,
// doi:10.1109/IROS.2017.8206451. This is a simplified version written for
// dubinspaths.com. It is not the authors' code. The tour is found by a local
// search and not by the solver of the paper.

const DubinsCoverage = (() => {
  const HALF_PI = Math.PI / 2;
  const EPS = 1e-9;

  const yAt = ([p, q], x) => p[1] + (q[1] - p[1]) * (x - p[0]) / (q[0] - p[0]);

  // Boustrophedon cell decomposition with a vertical sweep line. The region is
  // given by closed rings of [x, y] vertices (outer boundaries and holes).
  function decompose(rings) {
    const edges = [];
    for (const ring of rings) ring.forEach((p, i) => edges.push([p, ring[(i + 1) % ring.length]]));
    const xs = [];
    for (const x of rings.flat().map((p) => p[0]).sort((a, b) => a - b)) {
      if (!xs.length || x - xs[xs.length - 1] > 1e-7) xs.push(x);
    }
    const cells = [];
    let previous = [];
    for (let s = 0; s + 1 < xs.length; s++) {
      const xa = xs[s], xb = xs[s + 1], xm = (xa + xb) / 2;
      const cross = edges.filter(([p, q]) => (p[0] - xm) * (q[0] - xm) < 0)
        .sort((e, f) => yAt(e, xm) - yAt(f, xm));
      const current = [];
      for (let i = 0; i + 1 < cross.length; i += 2) current.push({ xa, xb, lo: cross[i], hi: cross[i + 1] });
      // Intervals of neighboring slabs that share a segment of the sweep line.
      const touch = (u, v) => Math.min(yAt(u.hi, xa), yAt(v.hi, xa)) - Math.max(yAt(u.lo, xa), yAt(v.lo, xa)) > 1e-7;
      for (const v of current) {
        const left = previous.filter((u) => touch(u, v));
        // A cell continues only if the connectivity is one to one.
        if (left.length === 1 && current.filter((w) => touch(left[0], w)).length === 1) {
          v.cell = left[0].cell;
          v.cell.pieces.push(v);
          v.cell.x1 = xb;
        } else {
          v.cell = { x0: xa, x1: xb, pieces: [v] };
          cells.push(v.cell);
        }
      }
      previous = current;
    }
    return cells;
  }

  // Vertical passes of equal width, at most 2 phi, across one cell. The ends
  // {y0, y1} of each covering segment are chosen so that disks of radius phi
  // centered on the segment cover the part of the cell that belongs to the pass.
  function cellPasses(cell, phi) {
    const n = Math.max(1, Math.ceil((cell.x1 - cell.x0) / (2 * phi) - 1e-7));
    const w = (cell.x1 - cell.x0) / n;
    return Array.from({ length: n }, (_, i) => {
      const left = cell.x0 + i * w, right = left + w, x = left + w / 2;
      let low = Infinity, high = -Infinity;
      for (const piece of cell.pieces) {
        const a = Math.max(left, piece.xa), b = Math.min(right, piece.xb);
        if (b - a < EPS) continue;
        for (let k = 0; k <= 80; k++) {
          const u = a + (b - a) * k / 80;
          const reach = Math.sqrt(Math.max(0, phi * phi - (u - x) * (u - x)));
          low = Math.min(low, yAt(piece.lo, u) + reach);
          high = Math.max(high, yAt(piece.hi, u) - reach);
        }
      }
      // A short pass needs a single point only.
      if (high < low) low = high = (low + high) / 2;
      return { x, y0: low, y1: high, left, right };
    });
  }

  function passes(rings, phi) {
    const list = [];
    decompose(rings).forEach((cell, c) => cellPasses(cell, phi).forEach((p, i) => list.push({ ...p, cell: c, index: i })));
    return list;
  }

  // Configurations at the two ends of pass p. dir 0 is up, dir 1 is down.
  const entry = (p, dir) => ({ x: p.x, y: dir ? p.y1 : p.y0, th: dir ? -HALF_PI : HALF_PI });
  const exit = (p, dir) => ({ x: p.x, y: dir ? p.y0 : p.y1, th: dir ? -HALF_PI : HALF_PI });

  // Small seeded generator, so that results are repeatable.
  function random(seed) {
    let a = seed >>> 0;
    return () => {
      a = (a + 0x6D2B79F5) >>> 0;
      let t = Math.imul(a ^ (a >>> 15), 1 | a);
      t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
      return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
    };
  }

  // Specified directions: a random direction for the first pass of each cell,
  // and then alternating directions within the cell.
  function specifiedDirections(list, seed) {
    const rand = random(seed), first = [];
    return list.map((p) => {
      if (first[p.cell] === undefined) first[p.cell] = rand() < 0.5 ? 0 : 1;
      return (first[p.cell] + p.index) % 2;
    });
  }

  // turn[i][d][j][e] is the Dubins length from the exit of pass i (direction d)
  // to the entry of pass j (direction e).
  function turns(list, rho) {
    return list.map((p, i) => [0, 1].map((d) => list.map((q, j) => [0, 1].map((e) =>
      (i === j ? 0 : DubinsCore.shortestPath(exit(p, d), entry(q, e), rho).length)))));
  }

  // Length of the turns of the closed tour that visits the passes in `order`.
  // With `fixed` directions this is a sum. Otherwise the directions are chosen
  // by a dynamic program, which is exact for the given order.
  function cycle(turn, order, fixed) {
    const n = order.length;
    if (fixed) {
      let total = 0;
      for (let m = 0; m < n; m++) {
        const i = order[m], j = order[(m + 1) % n];
        total += i === j ? 0 : turn[i][fixed[i]][j][fixed[j]];
      }
      return { length: total, dirs: order.map((i) => fixed[i]) };
    }
    if (n === 1) return { length: 0, dirs: [0] };
    let best = null;
    for (const start of [0, 1]) {
      let a = start ? Infinity : 0, b = start ? 0 : Infinity;
      const from = [];
      for (let m = 1; m < n; m++) {
        const u = turn[order[m - 1]], j = order[m];
        const a0 = a + u[0][j][0], a1 = b + u[1][j][0], b0 = a + u[0][j][1], b1 = b + u[1][j][1];
        from.push((a0 <= a1 ? 0 : 1) + (b0 <= b1 ? 0 : 2));
        a = a0 <= a1 ? a0 : a1; b = b0 <= b1 ? b0 : b1;
      }
      const last = turn[order[n - 1]], first = order[0];
      const ea = a + last[0][first][start], eb = b + last[1][first][start];
      const length = Math.min(ea, eb);
      if (!best || length < best.length) best = { length, from, end: ea <= eb ? 0 : 1 };
    }
    const dirs = [best.end];
    for (let m = best.from.length - 1; m >= 0; m--) dirs.unshift(dirs[0] ? best.from[m] >> 1 : best.from[m] & 1);
    return { length: best.length, dirs };
  }

  // Relocate (Or-opt 1..4), reverse (2-opt), and 3-opt pieces of the order while length decreases.
  function improve(turn, order, fixed) {
    let best = order, value = cycle(turn, order, fixed).length;
    const n = order.length;
    const attempt = (o) => {
      const v = cycle(turn, o, fixed).length;
      if (v < value - 1e-9) { best = o; value = v; return true; }
      return false;
    };
    for (let changed = true; changed;) {
      changed = false;
      const maxSz = Math.min(4, Math.max(1, n - 2));
      for (let size = 1; size <= maxSz; size++) {
        for (let i = 0; i + size <= n; i++) {
          for (let j = 0; j <= n - size; j++) {
            if (j === i) continue;
            const rest = best.slice(0, i).concat(best.slice(i + size));
            if (attempt(rest.slice(0, j).concat(best.slice(i, i + size), rest.slice(j)))) changed = true;
          }
        }
      }
      for (let i = 0; i < n; i++) {
        for (let j = i + 1; j < n; j++) {
          if (attempt(best.slice(0, i).concat(best.slice(i, j + 1).reverse(), best.slice(j + 1)))) changed = true;
        }
      }
      if (!changed && n >= 6 && n <= 28) {
        // One pass of 3-opt segment swaps/reversals when 2-opt/Or-opt reaches a local minimum.
        outer3:
        for (let a = 1; a < n - 3; a++) {
          for (let b = a + 1; b < n - 1; b++) {
            for (let c = b + 1; c < n; c++) {
              const p1 = best.slice(0, a), p2 = best.slice(a, b), p3 = best.slice(b, c), p4 = best.slice(c);
              if (attempt(p1.concat(p3, p2, p4))) { changed = true; break outer3; }
              if (attempt(p1.concat(p3, p2.slice().reverse(), p4))) { changed = true; break outer3; }
              if (attempt(p1.concat(p3.slice().reverse(), p2, p4))) { changed = true; break outer3; }
            }
          }
        }
      }
    }
    return { order: best, value };
  }

  // Exact Held-Karp bitmask DP for Specified Directions ATSP (n <= 16).
  function exactAtsp(turn, fixed) {
    const n = turn.length;
    if (n <= 1) return [0];
    const m = n - 1;
    const size = 1 << m;
    // Flat cost matrix w[i * n + j]
    const w = new Float64Array(n * n);
    for (let i = 0; i < n; i++) {
      for (let j = 0; j < n; j++) w[i * n + j] = i === j ? 0 : turn[i][fixed[i]][j][fixed[j]];
    }
    const dp = new Float64Array(size * m).fill(Infinity);
    const par = new Int8Array(size * m).fill(-1);
    for (let i = 0; i < m; i++) dp[(1 << i) * m + i] = w[0 * n + (i + 1)];
    for (let mask = 1; mask < size; mask++) {
      const mOff = mask * m;
      for (let i = 0; i < m; i++) {
        if (!((mask >> i) & 1)) continue;
        const c = dp[mOff + i];
        if (c === Infinity) continue;
        const row = (i + 1) * n;
        for (let j = 0; j < m; j++) {
          const bit = 1 << j;
          if (mask & bit) continue;
          const nv = c + w[row + (j + 1)];
          const dst = (mask | bit) * m + j;
          if (nv < dp[dst]) { dp[dst] = nv; par[dst] = i; }
        }
      }
    }
    const full = size - 1, fOff = full * m;
    let best = Infinity, last = 0;
    for (let i = 0; i < m; i++) {
      const tot = dp[fOff + i] + w[(i + 1) * n + 0];
      if (tot < best) { best = tot; last = i; }
    }
    const order = [];
    for (let cm = full, ci = last; cm > 0;) {
      order.push(ci + 1);
      const p = par[cm * m + ci];
      cm ^= 1 << ci;
      ci = p;
    }
    order.push(0);
    order.reverse();
    return order;
  }

  // Exact Held-Karp bitmask DP for Complete Graph GTSP (2 directions per pass, n <= 14).
  function exactGtsp(turn) {
    const n = turn.length;
    if (n <= 1) return [0];
    const m = n - 1;
    const size = 1 << m;
    const stride = m * 2;
    const dp = new Float64Array(size * stride);
    const par = new Int8Array(size * stride);
    let bestTotal = Infinity, bestOrder = null;

    for (let d0 = 0; d0 < 2; d0++) {
      dp.fill(Infinity);
      par.fill(-1);
      for (let i = 0; i < m; i++) {
        const bOff = (1 << i) * stride + i * 2;
        dp[bOff] = turn[0][d0][i + 1][0];
        dp[bOff + 1] = turn[0][d0][i + 1][1];
      }
      for (let mask = 1; mask < size; mask++) {
        const mOff = mask * stride;
        for (let i = 0; i < m; i++) {
          if (!((mask >> i) & 1)) continue;
          const tI = turn[i + 1];
          const c0 = dp[mOff + i * 2], c1 = dp[mOff + i * 2 + 1];
          if (c0 === Infinity && c1 === Infinity) continue;
          for (let j = 0; j < m; j++) {
            const bit = 1 << j;
            if (mask & bit) continue;
            const dst = (mask | bit) * stride + j * 2;
            const u0 = tI[0][j + 1], u1 = tI[1][j + 1];
            // Arrive at j+1 with dir 0
            const v00 = c0 + u0[0], v10 = c1 + u1[0];
            if (v00 <= v10) {
              if (v00 < dp[dst]) { dp[dst] = v00; par[dst] = i * 2; }
            } else {
              if (v10 < dp[dst]) { dp[dst] = v10; par[dst] = i * 2 + 1; }
            }
            // Arrive at j+1 with dir 1
            const v01 = c0 + u0[1], v11 = c1 + u1[1];
            if (v01 <= v11) {
              if (v01 < dp[dst + 1]) { dp[dst + 1] = v01; par[dst + 1] = i * 2; }
            } else {
              if (v11 < dp[dst + 1]) { dp[dst + 1] = v11; par[dst + 1] = i * 2 + 1; }
            }
          }
        }
      }
      const full = size - 1, fOff = full * stride;
      let bestEnd = -1, bestD = 0, bestC = Infinity;
      for (let i = 0; i < m; i++) {
        const e0 = dp[fOff + i * 2] + turn[i + 1][0][0][d0];
        if (e0 < bestC) { bestC = e0; bestEnd = i; bestD = 0; }
        const e1 = dp[fOff + i * 2 + 1] + turn[i + 1][1][0][d0];
        if (e1 < bestC) { bestC = e1; bestEnd = i; bestD = 1; }
      }
      if (bestC < bestTotal) {
        bestTotal = bestC;
        const order = [];
        let cm = full, ci = bestEnd, cd = bestD;
        while (cm > 0) {
          order.push(ci + 1);
          const p = par[cm * stride + ci * 2 + cd];
          cm ^= 1 << ci;
          ci = p >> 1;
          cd = p & 1;
        }
        order.push(0);
        order.reverse();
        bestOrder = order;
      }
    }
    return bestOrder;
  }

  // Exact Held-Karp DP for small/medium graphs (n <= 17 SDD ATSP, n <= 15
  // complete GTSP when not dragging) and multi-start ILS for larger n.
  function tour(turn, fixed, kicks, seed) {
    const n = turn.length;
    if (kicks > 0) {
      if (fixed && n <= 17) return exactAtsp(turn, fixed);
      if (!fixed && n <= 15) return exactGtsp(turn);
    }
    const ids = turn.map((_, i) => i), rand = random(seed + 1);
    const minEdge = (i, j) => {
      if (fixed) return turn[i][fixed[i]][j][fixed[j]];
      return Math.min(turn[i][0][j][0], turn[i][0][j][1], turn[i][1][j][0], turn[i][1][j][1]);
    };
    const seeds = [];
    // 1. Skip-sweep seeds (skip = 1..6).
    for (let skip = 1; skip <= Math.min(6, n); skip++) {
      const o = [];
      for (let c = 0; c < skip; c++) {
        const group = ids.filter((i) => i % skip === c);
        o.push(...(c % 2 ? group.reverse() : group));
      }
      seeds.push(o);
    }
    // 2. Greedy nearest-neighbor seeds from several starts.
    for (let sIdx = 0; sIdx < Math.min(4, n); sIdx++) {
      const s0 = Math.floor((sIdx * n) / Math.min(4, n));
      const used = new Uint8Array(n);
      const o = [s0];
      used[s0] = 1;
      for (let step = 1; step < n; step++) {
        const cur = o[o.length - 1];
        let bestJ = -1, bestD = Infinity;
        for (let j = 0; j < n; j++) {
          if (used[j]) continue;
          const d = minEdge(cur, j);
          if (d < bestD) { bestD = d; bestJ = j; }
        }
        used[bestJ] = 1;
        o.push(bestJ);
      }
      seeds.push(o);
    }
    // 3. Cheapest-insertion seed.
    if (n >= 3) {
      const used = new Uint8Array(n);
      const o = [0, Math.floor(n / 2)];
      used[0] = 1; used[o[1]] = 1;
      while (o.length < n) {
        let bestJ = -1, bestPos = 0, bestDelta = Infinity;
        for (let j = 0; j < n; j++) {
          if (used[j]) continue;
          for (let pos = 0; pos < o.length; pos++) {
            const u = o[pos], v = o[(pos + 1) % o.length];
            const delta = minEdge(u, j) + minEdge(j, v) - minEdge(u, v);
            if (delta < bestDelta) { bestDelta = delta; bestJ = j; bestPos = pos + 1; }
          }
        }
        used[bestJ] = 1;
        o.splice(bestPos, 0, bestJ);
      }
      seeds.push(o);
    }

    seeds.sort((a, b) => cycle(turn, a, fixed).length - cycle(turn, b, fixed).length);
    let best = improve(turn, seeds[0], fixed);
    const nStarts = kicks ? Math.min(4, seeds.length) : 1;
    for (let si = 1; si < nStarts; si++) {
      const other = improve(turn, seeds[si], fixed);
      if (other.value < best.value - 1e-9) best = other;
    }
    const nKicks = kicks > 0 ? Math.max(kicks, 50) : 0;
    if (n >= 5 && nKicks > 0) {
      for (let k = 0; k < nKicks; k++) {
        const s = Math.floor(rand() * n), o = best.order.slice(s).concat(best.order.slice(0, s));
        const cuts = [];
        while (cuts.length < 3) {
          const c = 1 + Math.floor(rand() * (n - 1));
          if (!cuts.includes(c)) cuts.push(c);
        }
        const [a, b, c] = cuts.sort((x, y) => x - y);
        const next = improve(turn, o.slice(0, a).concat(o.slice(b, c), o.slice(a, b), o.slice(c)), fixed);
        if (next.value < best.value - 1e-9) best = next;
      }
    }
    return best.order;
  }

  // Closed coverage path. graph is 'complete' or 'specified'.
  function plan(list, rho, { graph = 'specified', seed = 1, kicks = 30, turn = null } = {}) {
    const n = list.length;
    const table = turn || turns(list, rho);
    const fixed = graph === 'specified' ? specifiedDirections(list, seed) : null;
    const order = tour(table, fixed, kicks, seed);
    const { length, dirs } = cycle(table, order, fixed);
    const sweep = list.reduce((s, p) => s + p.y1 - p.y0, 0);
    const vertices = fixed ? n : 2 * n;
    // Directed edges between vertices that belong to different passes.
    const edges = (fixed ? 1 : 4) * n * (n - 1);
    const exact = kicks > 0 && ((fixed && n <= 17) || (!fixed && n <= 15));
    return { order, dirs, turnLength: length, sweepLength: sweep, length: length + sweep, vertices, edges, exact };
  }

  // The pieces of the path, as polylines of {x, y}.
  function path(list, result, rho, step = 0.05) {
    const { order, dirs } = result;
    return order.map((i, m) => {
      const sweep = [entry(list[i], dirs[m]), exit(list[i], dirs[m])];
      const j = order[(m + 1) % order.length], e = dirs[(m + 1) % order.length];
      const from = sweep[1], to = entry(list[j], e);
      const best = DubinsCore.shortestPath(from, to, rho);
      const turn = order.length > 1 ? DubinsCore.samplePath(from, best.word, best.tpq, rho, step) : [];
      return { sweep, turn };
    });
  }

  return { decompose, cellPasses, passes, entry, exit, random, specifiedDirections, turns, cycle, plan, path };
})();
