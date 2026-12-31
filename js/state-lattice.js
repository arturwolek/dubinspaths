// State lattice motion planner with cubic polynomial curvature spirals and HLUT A* search.
// Implements the state lattice formulation of M. Pivtoraiko, R. A. Knepper, and A. Kelly,
// "Differentially constrained mobile robot motion planning in state lattices,"
// Journal of Field Robotics, vol. 26, no. 3, pp. 308-333, 2009 (doi:10.1002/rob.20285),
// using cubic polynomial curvature spirals kappa(s) = a + b*s + c*s^2 + d*s^3 (Eq. 1),
// irregular lattice heading sampling (Sec. 4.1), Algorithm 1 shortest-edges control sets
// (Sec. 4.2), optional reverse and turn-in-place controls (Sec. 5.1.4), and an admissible
// precomputed Heuristic Look-Up Table (HLUT, Sec. 3.2).
// No DOM access. Requires DubinsCore (dubins-core.js) and Obstacles (obstacles.js).
const StateLattice = (() => {
  const TWO_PI = 2 * Math.PI;
  const wrapPi = (a) => {
    let x = ((a + Math.PI) % TWO_PI + TWO_PI) % TWO_PI - Math.PI;
    if (x <= -Math.PI) x += TWO_PI;
    return x;
  };

  // 16-point Gauss-Legendre quadrature nodes and weights on [0, 1].
  const GL_T = [
    0.005299532504175034, 0.027712488463383712, 0.06718439880608412, 0.12229779582249848,
    0.19106187779867814, 0.2709916111713863, 0.35919822461037055, 0.45249374508118125,
    0.5475062549188187, 0.6408017753896295, 0.7290083888286137, 0.8089381222013219,
    0.8777022041775015, 0.9328156011939159, 0.9722875115366163, 0.994700467495825,
  ];
  const GL_W = [
    0.013576229705877047, 0.031126761969323946, 0.04757925584124639, 0.062314485627766936,
    0.07479799440828837, 0.08457825969750127, 0.09130170752246179, 0.09472530522753425,
    0.09472530522753425, 0.09130170752246179, 0.08457825969750127, 0.07479799440828837,
    0.062314485627766936, 0.04757925584124639, 0.031126761969323946, 0.013576229705877047,
  ];

  // Irregular heading sampling (Sec. 4.1): integer directions so straight paths hit grid vertices.
  function directions(count) {
    const first = count === 16 ? [[1, 0], [2, 1], [1, 1], [1, 2]] : [[1, 0], [1, 1]];
    let quad = first;
    const out = [];
    for (let q = 0; q < 4; q++) {
      out.push(...quad);
      quad = quad.map(([i, j]) => [-j, i]);
    }
    return out;
  }
  const headings = (count) => directions(count).map(([i, j]) => Math.atan2(j, i));

  // Exact cubic polynomial curvature spiral with zero endpoint curvature:
  //   kappa(t) = (6 * dth * t * (1 - t) + 2 * w * t * (1 - t) * (1 - 2 * t)) / sf,  t = s / sf in [0, 1]
  //   theta(t) = th0 + dth * (3 * t^2 - 2 * t^3) + w * t^2 * (1 - t)^2.
  // Satisfies kappa(0) = kappa(1) = 0, theta(0) = th0, theta(1) = th0 + dth identically.
  // Returns { sf, w, dth, maxK, coeffs: [a, b, c, d] } or null if no feasible spiral satisfies |kappa| <= 1/r.
  function solveSpiral(dx, dy, th0, th1, r, monotonicSign = 0) {
    const kmax = 1 / r;
    const c0 = Math.cos(th0), s0 = Math.sin(th0);
    const xf = c0 * dx + s0 * dy;
    const yf = -s0 * dx + c0 * dy;
    const dth = wrapPi(th1 - th0);
    const L0 = Math.hypot(xf, yf);
    if (L0 < 1e-12 || xf < -1e-9) return null;

    // Straight line exact solution
    if (Math.abs(dth) < 1e-12 && Math.abs(yf) < 1e-12 && xf > 0) {
      return { sf: xf, w: 0, dth: 0, maxK: 0, coeffs: [0, 0, 0, 0] };
    }

    let sf = Math.max(L0 * 1.001, Math.abs(dth) * 1.5 / kmax);
    let w = 0;
    for (let iter = 0; iter < 32; iter++) {
      let x = 0, y = 0, dxdw = 0, dydw = 0;
      for (let q = 0; q < 16; q++) {
        const t = GL_T[q], wt = GL_W[q];
        const omt = 1 - t;
        const dp = t * t * omt * omt;
        const phi = dth * (3 * t * t - 2 * t * t * t) + w * dp;
        const cp = Math.cos(phi), sp = Math.sin(phi);
        x += wt * cp;
        y += wt * sp;
        dxdw += wt * (-sp) * dp;
        dydw += wt * cp * dp;
      }
      const ex = sf * x - xf;
      const ey = sf * y - yf;
      if (Math.hypot(ex, ey) < 1e-12) {
        if (monotonicSign !== 0) {
          if (Math.sign(dth) !== monotonicSign || Math.abs(w) > 3 * Math.abs(dth) + 1e-9) return null;
        }
        // Analytic maximum of |kappa(t)| on [0, 1] from dk/dt = 0.
        const A = 12 * w;
        const B = -(12 * dth + 12 * w);
        const C = 6 * dth + 2 * w;
        const cands = [0, 0.5, 1];
        if (Math.abs(A) < 1e-12) {
          if (Math.abs(B) > 1e-12) {
            const root = -C / B;
            if (root > 0 && root < 1) cands.push(root);
          }
        } else {
          const disc = B * B - 4 * A * C;
          if (disc >= 0) {
            const sd = Math.sqrt(disc);
            const r1 = (-B - sd) / (2 * A);
            const r2 = (-B + sd) / (2 * A);
            if (r1 > 0 && r1 < 1) cands.push(r1);
            if (r2 > 0 && r2 < 1) cands.push(r2);
          }
        }
        let maxK = 0;
        for (const t of cands) {
          const k = Math.abs((6 * dth * t * (1 - t) + 2 * w * t * (1 - t) * (1 - 2 * t)) / sf);
          if (k > maxK) maxK = k;
        }
        if (sf > 0 && maxK <= kmax + 1e-9) {
          // kappa(s) = a + b*s + c*s^2 + d*s^3 (Eq. 1)
          const inv2 = 1 / (sf * sf), inv3 = inv2 / sf, inv4 = inv3 / sf;
          const b = (6 * dth + 2 * w) * inv2;
          const c = -(6 * dth + 6 * w) * inv3;
          const d = (4 * w) * inv4;
          return { sf, w, dth, maxK, coeffs: [0, b, c, d] };
        }
        return null;
      }
      const j00 = x, j01 = sf * dxdw;
      const j10 = y, j11 = sf * dydw;
      const det = j00 * j11 - j01 * j10;
      if (Math.abs(det) < 1e-14) return null;
      const dsf = -(j11 * ex - j01 * ey) / det;
      const dw = -(-j10 * ex + j00 * ey) / det;
      let step = 1;
      while (sf + step * dsf <= 0.1 * L0 && step > 1e-4) step *= 0.5;
      sf += step * dsf;
      w += step * dw;
      if (sf > 20 * L0 || Math.abs(w) > 30 || !Number.isFinite(sf) || !Number.isFinite(w)) return null;
    }
    return null;
  }

  // Sample a cubic spiral primitive starting at (0, 0) using 2-point Gauss-Legendre per subinterval.
  function sampleSpiralLocal(th0, dth, w, sf, targetDx, targetDy, step = 0.04) {
    const n = Math.max(8, Math.ceil(sf / step));
    const dt = 1 / n;
    const g1 = 0.5 - Math.sqrt(3) / 6, g2 = 0.5 + Math.sqrt(3) / 6;
    const pts = [{ x: 0, y: 0 }];
    let x = 0, y = 0;
    for (let m = 0; m < n; m++) {
      const t0 = m * dt;
      const ta = t0 + g1 * dt, tb = t0 + g2 * dt;
      const pa = th0 + dth * (3 * ta * ta - 2 * ta * ta * ta) + w * ta * ta * (1 - ta) * (1 - ta);
      const pb = th0 + dth * (3 * tb * tb - 2 * tb * tb * tb) + w * tb * tb * (1 - tb) * (1 - tb);
      x += 0.5 * sf * dt * (Math.cos(pa) + Math.cos(pb));
      y += 0.5 * sf * dt * (Math.sin(pa) + Math.sin(pb));
      pts.push({ x, y });
    }
    if (Number.isFinite(targetDx) && Number.isFinite(targetDy)) {
      pts[pts.length - 1] = { x: targetDx, y: targetDy };
    }
    return pts;
  }

  // Rotate a primitive counterclockwise by 90*q degrees.
  function rotatePrim(p, q, count) {
    let di = p.di, dj = p.dj;
    let pts = p.pts;
    for (let t = 0; t < q; t++) {
      const ni = -dj, nj = di;
      di = ni; dj = nj;
      pts = pts.map((pt) => ({ x: -pt.y, y: pt.x }));
    }
    return {
      di, dj, dk: p.dk,
      len: p.len, cost: p.cost,
      rev: p.rev, tip: p.tip,
      sf: p.sf, dth: p.dth, w: p.w, maxK: p.maxK,
      th0: p.th0 + q * Math.PI / 2,
      coeffs: p.coeffs,
      pts,
    };
  }

  // Algorithm 1 (Shortest Edges Algorithm, Sec. 4.2) with 4-fold rotational symmetry.
  // opts: { r, h, headings, mode: 'forward' | 'reverse' | 'tip' }
  function primitives(opts) {
    const { r, h } = opts;
    const count = opts.headings;
    const mode = opts.mode || 'forward';
    const allowRev = mode === 'reverse' || mode === 'tip';
    const allowTip = mode === 'tip';
    const dirs = directions(count), ths = headings(count);
    const qStep = count / 4;
    const maxRing = Math.max(10, Math.ceil(4 * r / h) + 6);
    const sampleStep = Math.min(0.04, r * 0.04);

    // Compute canonical first-quadrant forward primitives (k = 0 .. qStep - 1).
    const baseFwd = [];
    for (let k = 0; k < qStep; k++) {
      const [a, b] = dirs[k], th0 = ths[k];
      const out = [];
      // Short and long straight primitives
      for (const m of [1, 4]) {
        const di = m * a, dj = m * b;
        const len = m * Math.hypot(a, b) * h;
        const pts = sampleSpiralLocal(th0, 0, 0, len, di * h, dj * h, sampleStep);
        out.push({
          di, dj, dk: 0, len, cost: len, rev: false, tip: false,
          sf: len, dth: 0, w: 0, maxK: 0, th0, coeffs: [0, 0, 0, 0], pts,
        });
      }
      // Turns of +-1 and +-2 heading steps (Algorithm 1 over increasing L_inf rings)
      for (const dk of [-2, -1, 1, 2]) {
        const th1 = ths[(k + dk + count) % count];
        const sgn = Math.sign(dk);
        let found = null;
        for (let ring = 1; ring <= maxRing && !found; ring++) {
          let best = null;
          for (let i = -ring; i <= ring; i++) {
            for (let j = -ring; j <= ring; j++) {
              if (Math.max(Math.abs(i), Math.abs(j)) !== ring) continue;
              if (i * a + j * b <= 0) continue;
              const sol = solveSpiral(i * h, j * h, th0, th1, r, sgn);
              if (sol && (!best || sol.sf < best.sol.sf - 1e-9)) {
                best = { i, j, sol };
              }
            }
          }
          if (best) found = best;
        }
        if (found) {
          const { i, j, sol } = found;
          const pts = sampleSpiralLocal(th0, sol.dth, sol.w, sol.sf, i * h, j * h, sampleStep);
          out.push({
            di: i, dj: j, dk, len: sol.sf, cost: sol.sf, rev: false, tip: false,
            sf: sol.sf, dth: sol.dth, w: sol.w, maxK: sol.maxK, th0, coeffs: sol.coeffs, pts,
          });
        }
      }
      // S-shaped lane shifts keeping initial heading (dk = 0, lateral offset to left/right)
      for (const side of [-1, 1]) {
        let found = null;
        for (let ring = 1; ring <= maxRing && !found; ring++) {
          let best = null;
          for (let i = -ring; i <= ring; i++) {
            for (let j = -ring; j <= ring; j++) {
              if (Math.max(Math.abs(i), Math.abs(j)) !== ring) continue;
              if (Math.sign(a * j - b * i) !== side || i * a + j * b <= 0) continue;
              const sol = solveSpiral(i * h, j * h, th0, th0, r, 0);
              if (sol && (!best || sol.sf < best.sol.sf - 1e-9)) {
                best = { i, j, sol };
              }
            }
          }
          if (best) found = best;
        }
        if (found) {
          const { i, j, sol } = found;
          const pts = sampleSpiralLocal(th0, sol.dth, sol.w, sol.sf, i * h, j * h, sampleStep);
          out.push({
            di: i, dj: j, dk: 0, len: sol.sf, cost: sol.sf, rev: false, tip: false,
            sf: sol.sf, dth: sol.dth, w: sol.w, maxK: sol.maxK, th0, coeffs: sol.coeffs, pts,
          });
        }
      }
      baseFwd.push(out);
    }

    // Expand to all 4 quadrants by exact 90-degree rotational symmetry.
    const all = Array.from({ length: count }, () => []);
    for (let q = 0; q < 4; q++) {
      for (let k0 = 0; k0 < qStep; k0++) {
        const k = q * qStep + k0;
        for (const p of baseFwd[k0]) {
          all[k].push(rotatePrim(p, q, count));
        }
      }
    }

    // Reverse primitives: exact time-reversed copy of each forward primitive.
    if (allowRev) {
      const fwdSnapshot = all.map((arr) => arr.slice());
      for (let k = 0; k < count; k++) {
        for (const p of fwdSnapshot[k]) {
          const kEnd = (k + p.dk + count) % count;
          const endX = p.di * h, endY = p.dj * h;
          const revPts = [];
          for (let idx = p.pts.length - 1; idx >= 0; idx--) {
            revPts.push({ x: p.pts[idx].x - endX, y: p.pts[idx].y - endY });
          }
          all[kEnd].push({
            di: -p.di, dj: -p.dj, dk: -p.dk,
            len: p.len, cost: p.cost,
            rev: true, tip: false,
            sf: p.sf, dth: -p.dth, w: -p.w, maxK: p.maxK,
            th0: ths[kEnd], coeffs: p.coeffs,
            pts: revPts,
          });
        }
      }
    }

    // Turn-in-place primitives (Sec. 5.1.4, Fig. 18: incremental heading change +-1, cost = 5 * h).
    if (allowTip) {
      const tipCost = 5 * h;
      for (let k = 0; k < count; k++) {
        for (const dk of [-1, 1]) {
          all[k].push({
            di: 0, dj: 0, dk,
            len: 0, cost: tipCost,
            rev: false, tip: true,
            sf: 0, dth: wrapPi(ths[(k + dk + count) % count] - ths[k]), w: 0, maxK: 0,
            th0: ths[k], coeffs: [0, 0, 0, 0],
            pts: [{ x: 0, y: 0 }],
          });
        }
      }
    }

    return all;
  }

  // Nearest lattice state to a pose, as {i, j, k}.
  function snap(p, opts, half) {
    const n = Math.floor(half / opts.h + 1e-9), ths = headings(opts.headings);
    const clamp = (v) => Math.max(-n, Math.min(n, Math.round(v / opts.h)));
    let k = 0;
    ths.forEach((t, q) => { if (Math.cos(t - p.th) > Math.cos(ths[k] - p.th)) k = q; });
    return { i: clamp(p.x), j: clamp(p.y), k };
  }
  const pose = (s, opts) => ({ x: s.i * opts.h, y: s.j * opts.h, th: headings(opts.headings)[s.k] });

  // Translate a primitive's sampled points to world pose p.
  const placePts = (prim, p) => prim.pts.map((pt) => ({ x: pt.x + p.x, y: pt.y + p.y }));

  // Check if a placed primitive stays inside [-half, half]^2 and clear of all circular obstacles.
  // Includes the exact chord sagitta margin (step^2 / (8*r)) so no obstacle can pass between samples.
  function primFree(prim, p, world, r) {
    const half = world.half + 1e-9;
    const pts = prim.pts;
    const obs = world.obstacles;
    const step = prim.pts.length > 1 ? prim.sf / (prim.pts.length - 1) : 0;
    const sagitta = step * step / (8 * r);
    const pad = world.clearance + sagitta;
    for (let idx = 0; idx < pts.length; idx++) {
      const wx = pts[idx].x + p.x, wy = pts[idx].y + p.y;
      if (Math.abs(wx) > half || Math.abs(wy) > half) return false;
      // Distance from each obstacle center to the chord ending at this sample.
      const prev = pts[Math.max(0, idx - 1)];
      const ax = prev.x + p.x, ay = prev.y + p.y, ux = wx - ax, uy = wy - ay;
      const u2 = ux * ux + uy * uy;
      for (let m = 0; m < obs.length; m++) {
        const o = obs[m];
        const rr = o.rad + pad;
        const t = u2 > 0 ? Math.max(0, Math.min(1, ((o.x - ax) * ux + (o.y - ay) * uy) / u2)) : 0;
        const dx = ax + t * ux - o.x, dy = ay + t * uy - o.y;
        if (dx * dx + dy * dy < rr * rr) return false;
      }
    }
    return true;
  }

  function heap() {
    const a = [];
    return {
      get size() { return a.length; },
      push(f, v) {
        let i = a.length;
        a.push(null);
        while (i > 0) {
          const j = (i - 1) >> 1;
          if (a[j].f <= f) break;
          a[i] = a[j]; i = j;
        }
        a[i] = { f, v };
      },
      pop() {
        const top = a[0], last = a.pop();
        if (a.length) {
          let i = 0;
          for (;;) {
            let j = 2 * i + 1;
            if (j >= a.length) break;
            if (j + 1 < a.length && a[j + 1].f < a[j].f) j++;
            if (a[j].f >= last.f) break;
            a[i] = a[j]; i = j;
          }
          a[i] = last;
        }
        return top.v;
      },
    };
  }

  // Precomputed Heuristic Look-Up Table (HLUT, Sec. 3.2):
  // Runs backward Dijkstra from (0, 0, kg0) for each canonical first-quadrant goal heading kg0.
  // Stopping after maxStates popped nodes gives exact free-space lattice costs for all popped
  // relative states and a guaranteed admissible lower bound (cutoff) for all unpopped states.
  function buildHLUT(prims, opts, maxStates = 6000) {
    const count = opts.headings;
    const qStep = count / 4;
    // Build reverse adjacency list: incoming[kTo] = [{ fromK, di, dj, cost }]
    const incoming = Array.from({ length: count }, () => []);
    for (let k = 0; k < count; k++) {
      for (const m of prims[k]) {
        const kTo = (k + m.dk + count) % count;
        incoming[kTo].push({ fromK: k, di: m.di, dj: m.dj, cost: m.cost });
      }
    }
    // Pack relative (dx, dy, k) into an integer key for fast Map lookup.
    const OFF = 512, STRIDE = 1024;
    const pack = (dx, dy, k) => ((dx + OFF) * STRIDE + (dy + OFF)) * 32 + k;

    const tables = [];
    const cutoffs = [];
    for (let kg0 = 0; kg0 < qStep; kg0++) {
      const dist = new Map();
      const closed = new Set();
      const open = heap();
      const rootKey = pack(0, 0, kg0);
      dist.set(rootKey, 0);
      open.push(0, { dx: 0, dy: 0, k: kg0, cost: 0 });
      let popped = 0, lastCost = 0;
      while (open.size && popped < maxStates) {
        const cur = open.pop();
        const ck = pack(cur.dx, cur.dy, cur.k);
        if (closed.has(ck)) continue;
        closed.add(ck);
        popped++;
        lastCost = cur.cost;
        for (const inc of incoming[cur.k]) {
          const ndx = cur.dx - inc.di;
          const ndy = cur.dy - inc.dj;
          if (Math.abs(ndx) >= OFF - 2 || Math.abs(ndy) >= OFF - 2) continue;
          const nk = inc.fromK;
          const nKey = pack(ndx, ndy, nk);
          if (closed.has(nKey)) continue;
          const nc = cur.cost + inc.cost;
          if (nc < (dist.get(nKey) ?? Infinity) - 1e-9) {
            dist.set(nKey, nc);
            open.push(nc, { dx: ndx, dy: ndy, k: nk, cost: nc });
          }
        }
      }
      // Keep only closed (exact) entries in the table so every stored value is exact.
      const exact = new Map();
      for (const ck of closed) exact.set(ck, dist.get(ck));
      tables.push(exact);
      cutoffs.push(lastCost);
    }

    function lookup(dx, dy, k, kg) {
      const q = Math.floor(kg / qStep);
      const kg0 = kg - q * qStep;
      // Rotate (dx, dy, k) clockwise by q * 90 degrees so goal heading maps to kg0.
      let rx = dx, ry = dy;
      for (let t = 0; t < q; t++) {
        const nx = ry, ny = -rx;
        rx = nx; ry = ny;
      }
      const rk = (k - q * qStep + count) % count;
      if (Math.abs(rx) < OFF - 2 && Math.abs(ry) < OFF - 2) {
        const val = tables[kg0].get(pack(rx, ry, rk));
        if (val !== undefined) return val;
      }
      return cutoffs[kg0];
    }

    return { tables, cutoffs, lookup };
  }

  // A* search on the state lattice (Sec. 3.1-3.2).
  // opts.heuristic: 'hlut' (default), 'dubins', 'euclid', or false/'none' (Dijkstra).
  function plan(start, goal, world, prims, opts, hlut = null) {
    const r = opts.r, hStep = opts.h, ths = headings(opts.headings), count = opts.headings;
    const mode = opts.mode || 'forward';
    const hMode = opts.heuristic === false ? 'none' : (opts.heuristic || 'hlut');
    const s = snap(start, opts, world.half), t = snap(goal, opts, world.half);
    const sp = pose(s, opts), tp = pose(t, opts);
    const edges = [], result = { start: sp, goal: tp, edges, expansions: 0, solution: null };
    if (!Obstacles.pointFree(sp, world) || !Obstacles.pointFree(tp, world)) return result;

    const activeHLUT = (hMode === 'hlut') ? (hlut || buildHLUT(prims, opts)) : null;
    const key = (n) => `${n.i},${n.j},${n.k}`, target = key(t);

    function baseH(node, p) {
      if (hMode === 'none') return 0;
      const euclid = Math.hypot(tp.x - p.x, tp.y - p.y);
      if (hMode === 'euclid') return euclid;
      if (hMode === 'dubins' || (mode === 'forward' && typeof Obstacles !== 'undefined')) {
        const dLen = Obstacles.words(p, tp, r)[0].len;
        return Math.max(euclid, dLen);
      }
      return euclid;
    }

    function heuristic(node, p) {
      if (hMode === 'none') return 0;
      const b = baseH(node, p);
      if (hMode === 'hlut' && activeHLUT) {
        const hl = activeHLUT.lookup(node.i - t.i, node.j - t.j, node.k, t.k);
        return Math.max(b, hl);
      }
      return b;
    }

    const open = heap(), bestCost = new Map(), closed = new Set();
    const root = { i: s.i, j: s.j, k: s.k, cost: 0, len: 0, parent: null, pts: null, prim: null };
    open.push(heuristic(s, sp), root);
    bestCost.set(key(s), 0);

    while (open.size) {
      const node = open.pop(), kn = key(node);
      if (closed.has(kn)) continue;
      closed.add(kn);
      if (node.pts && node.pts.length > 1) edges.push(node.pts);
      if (kn === target) {
        const primList = [];
        const states = [node];
        const pathPts = [];
        for (let n = node; n.parent; n = n.parent) {
          primList.unshift(n.prim);
          states.unshift(n.parent);
        }
        let nRev = 0, nTip = 0, maxK = 0;
        for (let idx = 0; idx < primList.length; idx++) {
          const pr = primList[idx];
          const stPose = pose(states[idx], opts);
          if (pr.rev) nRev++;
          if (pr.tip) nTip++;
          if (pr.maxK > maxK) maxK = pr.maxK;
          const pts = placePts(pr, stPose);
          for (let q = idx === 0 ? 0 : 1; q < pts.length; q++) pathPts.push(pts[q]);
        }
        if (!pathPts.length) pathPts.push({ x: sp.x, y: sp.y });
        result.solution = {
          cost: node.cost,
          length: node.len,
          pts: pathPts,
          prims: primList,
          states: states.map((n) => pose(n, opts)),
          nRev, nTip, maxK,
        };
        break;
      }
      result.expansions++;
      const p = { x: node.i * hStep, y: node.j * hStep, th: ths[node.k] };
      for (const m of prims[node.k]) {
        const next = { i: node.i + m.di, j: node.j + m.dj, k: (node.k + m.dk + count) % count };
        const kc = key(next), cost = node.cost + m.cost;
        if (closed.has(kc) || cost >= (bestCost.get(kc) ?? Infinity) - 1e-9) continue;
        const q = { x: next.i * hStep, y: next.j * hStep, th: ths[next.k] };
        if (Math.abs(q.x) > world.half + 1e-9 || Math.abs(q.y) > world.half + 1e-9) continue;
        if (!primFree(m, p, world, r)) continue;
        bestCost.set(kc, cost);
        open.push(cost + heuristic(next, q), Object.assign(next, {
          cost, len: node.len + m.len, parent: node, pts: placePts(m, p), prim: m,
        }));
      }
    }
    return result;
  }

  return {
    directions, headings, solveSpiral, sampleSpiralLocal,
    primitives, buildHLUT, snap, pose, placePts, primFree, plan,
  };
})();
if (typeof module !== 'undefined') module.exports = StateLattice;
