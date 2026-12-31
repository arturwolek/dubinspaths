// Clean-room JavaScript implementation of the Euler-Mumford elastica
// Fast-Marching method from J.-M. Mirebeau, "Fast Marching methods for
// Curvature Penalized Shortest Paths," Journal of Mathematical Imaging and
// Vision, vol. 60, no. 6, pp. 784-815, 2018.

const Elastica = (() => {
  const TWO_PI = 2 * Math.PI;
  const HALF = 6;

  function wrapAngle(a) {
    let r = a % TWO_PI;
    if (r < 0) r += TWO_PI;
    return r;
  }

  function angleDiff(a, b) {
    let d = (a - b + Math.PI) % TWO_PI;
    if (d < 0) d += TWO_PI;
    return d - Math.PI;
  }

  // Gauss-Legendre quadrature on [-1, 1] mapped by t = sin(phi) to [-pi/2, pi/2]
  // with cosine weight: int_{-pi/2}^{pi/2} f(phi) cos(phi) dphi = int_{-1}^{1} f(asin(t)) dt.
  function cosineQuadrature(K) {
    const phis = new Float64Array(K);
    const alphas = new Float64Array(K);
    for (let i = 1; i <= K; i++) {
      let x = Math.cos(Math.PI * (i - 0.25) / (K + 0.5));
      let dp = 1;
      for (let it = 0; it < 40; it++) {
        let p0 = 1, p1 = x;
        for (let n = 2; n <= K; n++) {
          const p2 = ((2 * n - 1) * x * p1 - (n - 1) * p0) / n;
          p0 = p1;
          p1 = p2;
        }
        dp = K * (x * p1 - p0) / (x * x - 1);
        const dx = -p1 / dp;
        x += dx;
        if (Math.abs(dx) < 1e-15) break;
      }
      phis[i - 1] = Math.asin(Math.max(-1, Math.min(1, x)));
      alphas[i - 1] = 2 / ((1 - x * x) * dp * dp);
    }
    return { phis, alphas };
  }

  // 3D Selling's algorithm (Voronoi's first reduction, Mirebeau Section 4.1).
  // Decomposes a symmetric positive definite 3x3 matrix M = [m00, m01, m02, m11, m12, m22]
  // as M = sum_{m} lam_m * (v_m x v_m^T) with lam_m >= 0 and integer vectors v_m in Z^3.
  const PAIRS = [
    [0, 1, 2, 3], [0, 2, 1, 3], [0, 3, 1, 2],
    [1, 2, 0, 3], [1, 3, 0, 2], [2, 3, 0, 1]
  ];

  function quadDot(M, a, b) {
    const bx = M[0] * b[0] + M[1] * b[1] + M[2] * b[2];
    const by = M[1] * b[0] + M[3] * b[1] + M[4] * b[2];
    const bz = M[2] * b[0] + M[4] * b[1] + M[5] * b[2];
    return a[0] * bx + a[1] * by + a[2] * bz;
  }

  function selling3D(M) {
    // Canonical superbase of Z^3: e0 + e1 + e2 + e3 = 0, |det| = 1.
    const e = [[-1, -1, -1], [1, 0, 0], [0, 1, 0], [0, 0, 1]];
    for (let it = 0; it < 300; it++) {
      let bestVal = 1e-13;
      let bestPair = -1;
      for (let p = 0; p < 6; p++) {
        const pair = PAIRS[p];
        const v = quadDot(M, e[pair[0]], e[pair[1]]);
        if (v > bestVal) {
          bestVal = v;
          bestPair = p;
        }
      }
      if (bestPair < 0) break;
      const [i, , k, l] = PAIRS[bestPair];
      const ei0 = e[i][0], ei1 = e[i][1], ei2 = e[i][2];
      e[i][0] = -ei0; e[i][1] = -ei1; e[i][2] = -ei2;
      e[k][0] += ei0; e[k][1] += ei1; e[k][2] += ei2;
      e[l][0] += ei0; e[l][1] += ei1; e[l][2] += ei2;
    }

    const out = [];
    for (let p = 0; p < 6; p++) {
      const [i, j, k, l] = PAIRS[p];
      const lam = -quadDot(M, e[i], e[j]);
      if (lam > 1e-14) {
        const ek = e[k], el = e[l];
        const vx = ek[1] * el[2] - ek[2] * el[1];
        const vy = ek[2] * el[0] - ek[0] * el[2];
        const vz = ek[0] * el[1] - ek[1] * el[0];
        out.push({ lam, vx, vy, vz });
      }
    }
    return out;
  }

  // Build forward and reverse sparse stencils for each angular slice ith in [0, Nth).
  // Uses Mirebeau's integral Euler-Mumford Hamiltonian (Proposition 2.9) and
  // Selling decomposition in the intrinsic elastica metric scaled to the grid.
  function buildStencils(Nth, hx, xi, eps = 0.1, K = 5, th0 = 0) {
    const hth = TWO_PI / Nth;
    const { phis, alphas } = cosineQuadrature(K);
    const gx = 1 / (hx * hx);
    const gt = 1 / (xi * hth * xi * hth);
    const e2 = eps * eps;
    const oneMinusE2 = 1 - e2;

    const fwd = new Array(Nth);
    const revMaps = Array.from({ length: Nth }, () => new Map());

    for (let ith = 0; ith < Nth; ith++) {
      const th = th0 + ith * hth;
      const ct = Math.cos(th), st = Math.sin(th);
      const acc = new Map();

      for (let q = 0; q < K; q++) {
        const cp = Math.cos(phis[q]), sp = Math.sin(phis[q]);
        const u0 = ct * cp / hx;
        const u1 = st * cp / hx;
        const u2 = sp / (xi * hth);
        const M = [
          oneMinusE2 * u0 * u0 + e2 * gx,
          oneMinusE2 * u0 * u1,
          oneMinusE2 * u0 * u2,
          oneMinusE2 * u1 * u1 + e2 * gx,
          oneMinusE2 * u1 * u2,
          oneMinusE2 * u2 * u2 + e2 * gt
        ];
        // Orientation vector S * D_xi * v_hat for Proposition 4.14 sign choice.
        const ox = hx * ct * cp;
        const oy = hx * st * cp;
        const oz = xi * hth * sp;
        const terms = selling3D(M);
        const scale = 0.75 * alphas[q];

        for (let t = 0; t < terms.length; t++) {
          let { lam, vx, vy, vz } = terms[t];
          if (vx * ox + vy * oy + vz * oz < 0) {
            vx = -vx; vy = -vy; vz = -vz;
          }
          const w = scale * lam;
          if (w <= 1e-14) continue;
          const key = (vx + 64) | ((vy + 64) << 8) | ((vz + 64) << 16);
          const prev = acc.get(key);
          if (prev) prev.w += w;
          else acc.set(key, { vx, vy, vz, w });
        }
      }

      const n = acc.size;
      const ex = new Int8Array(n);
      const ey = new Int8Array(n);
      const eth = new Int8Array(n);
      const w = new Float64Array(n);
      let idx = 0;
      for (const entry of acc.values()) {
        ex[idx] = entry.vx;
        ey[idx] = entry.vy;
        eth[idx] = entry.vz;
        w[idx] = entry.w;
        idx++;
        const jth = ((ith - entry.vz) % Nth + Nth) % Nth;
        const rkey = (entry.vx + 64) | ((entry.vy + 64) << 8) | ((entry.vz + 64) << 16);
        if (!revMaps[jth].has(rkey)) {
          revMaps[jth].set(rkey, [entry.vx, entry.vy, entry.vz]);
        }
      }
      fwd[ith] = { n, ex, ey, eth, w };
    }

    const rev = new Array(Nth);
    for (let jth = 0; jth < Nth; jth++) {
      const m = revMaps[jth].size;
      const ex = new Int8Array(m);
      const ey = new Int8Array(m);
      const eth = new Int8Array(m);
      let idx = 0;
      for (const entry of revMaps[jth].values()) {
        ex[idx] = entry[0];
        ey[idx] = entry[1];
        eth[idx] = entry[2];
        idx++;
      }
      rev[jth] = { n: m, ex, ey, eth };
    }

    return { fwd, rev, hth };
  }

  // Binary min-heap for Fast Marching (indices + keys in flat typed arrays).
  function createMinHeap(initialCap) {
    let cap = initialCap;
    let keys = new Float64Array(cap);
    let ids = new Int32Array(cap);
    let size = 0;

    function grow() {
      cap *= 2;
      const nk = new Float64Array(cap);
      const ni = new Int32Array(cap);
      nk.set(keys);
      ni.set(ids);
      keys = nk;
      ids = ni;
    }

    function push(key, id) {
      if (size >= cap) grow();
      let i = size++;
      while (i > 0) {
        const p = (i - 1) >> 1;
        if (keys[p] <= key) break;
        keys[i] = keys[p];
        ids[i] = ids[p];
        i = p;
      }
      keys[i] = key;
      ids[i] = id;
    }

    function popId() {
      const top = ids[0];
      size--;
      if (size > 0) {
        const k = keys[size];
        const id = ids[size];
        let i = 0;
        const half = size >> 1;
        while (i < half) {
          let c = (i << 1) + 1;
          const r = c + 1;
          if (r < size && keys[r] < keys[c]) c = r;
          if (k <= keys[c]) break;
          keys[i] = keys[c];
          ids[i] = ids[c];
          i = c;
        }
        keys[i] = k;
        ids[i] = id;
      }
      return top;
    }

    return { push, popId, size: () => size };
  }

  // Exact solution to sum_{r=0}^{m-1} w[r] * max(0, u - vals[r])^2 = alpha2.
  // Uses insertion sort (m is small, typically <= 24) and shifted coordinates
  // to avoid numerical cancellation.
  const tmpVals = new Float64Array(64);
  const tmpWs = new Float64Array(64);

  function solveLocalQuadratic(m, alpha2) {
    if (m === 0) return Infinity;
    for (let i = 1; i < m; i++) {
      const v = tmpVals[i], w = tmpWs[i];
      let j = i - 1;
      while (j >= 0 && tmpVals[j] > v) {
        tmpVals[j + 1] = tmpVals[j];
        tmpWs[j + 1] = tmpWs[j];
        j--;
      }
      tmpVals[j + 1] = v;
      tmpWs[j + 1] = w;
    }
    const u0 = tmpVals[0];
    let sw = tmpWs[0];
    let swd = 0;
    let swd2 = 0;
    let t = Math.sqrt(alpha2 / sw);
    for (let i = 1; i < m; i++) {
      const d = tmpVals[i] - u0;
      if (d >= t) break;
      const w = tmpWs[i];
      sw += w;
      swd += w * d;
      swd2 += w * d * d;
      let disc = swd * swd - sw * (swd2 - alpha2);
      if (disc < 0) disc = 0;
      t = (swd + Math.sqrt(disc)) / sw;
    }
    return u0 + t;
  }

  function pointInRect(x, y, obs, pad = 0) {
    for (let i = 0; i < obs.length; i++) {
      const r = obs[i];
      if (x >= r.x0 - pad && x <= r.x1 + pad && y >= r.y0 - pad && y <= r.y1 + pad) {
        return true;
      }
    }
    return false;
  }

  // Cache stencils keyed by (Nth, hx, xi, eps, K, th0).
  const stencilCache = new Map();
  function getStencils(Nth, hx, xi, eps, K, th0) {
    const key = `${Nth}|${hx.toFixed(6)}|${xi.toFixed(4)}|${eps}|${K}|${th0.toFixed(5)}`;
    let entry = stencilCache.get(key);
    if (!entry) {
      if (stencilCache.size > 16) stencilCache.clear();
      entry = buildStencils(Nth, hx, xi, eps, K, th0);
      stencilCache.set(key, entry);
    }
    return entry;
  }

  function segmentBlocked(blocked, Nxy, x0, y0, dx, dy) {
    // Check intermediate cells along the stencil step (x0, y0) -> (x0 - dx, y0 - dy)
    // so wide stencils cannot tunnel across thin walls or clip obstacle corners.
    const steps = Math.max(Math.abs(dx), Math.abs(dy)) * 2;
    if (steps <= 2) return false;
    for (let s = 1; s < steps; s++) {
      const ix = Math.round(x0 - (dx * s) / steps);
      const iy = Math.round(y0 - (dy * s) / steps);
      if (blocked[iy * Nxy + ix]) return true;
    }
    return false;
  }

  // Solve the generalized eikonal PDE on [-half, half]^2 x S^1 from a seed pose `start`.
  // opts: { start: {x, y, th}, xi, Nxy, Nth, half, obstacles, eps, K, order }
  function solveField(opts) {
    const t0 = performance.now();
    const half = opts.half ?? HALF;
    const Nxy = opts.Nxy ?? 45;
    const Nth = opts.Nth ?? 36;
    const xi = opts.xi ?? 1.2;
    const eps = opts.eps ?? 0.1;
    const K = opts.K ?? 5;
    const order = opts.order ?? 2;
    const obstacles = opts.obstacles ?? [];
    const start = opts.start;

    const hx = (2 * half) / (Nxy - 1);
    const th0 = wrapAngle(start.th);
    const { fwd, rev, hth } = getStencils(Nth, hx, xi, eps, K, th0);

    // Shift grid origin by at most +-0.5 cell so `start` lies on an exact grid node.
    const sx = Math.max(0, Math.min(Nxy - 1, Math.round((start.x + half) / hx)));
    const sy = Math.max(0, Math.min(Nxy - 1, Math.round((start.y + half) / hx)));
    const xmin = start.x - sx * hx;
    const ymin = start.y - sy * hx;
    const sth = 0; // Grid angle slice ith corresponds to th0 + ith * hth.

    const N = Nxy * Nxy * Nth;
    const U = new Float64Array(N);
    U.fill(Infinity);
    const state = new Uint8Array(N); // 0=far, 1=trial, 2=accepted

    // Spatial obstacle mask (same for all orientations), padded slightly so
    // wide stencils and continuous backtracking stay clear of obstacle edges.
    const hasObs = obstacles.length > 0;
    const blocked = new Uint8Array(Nxy * Nxy);
    if (hasObs) {
      const pad = 0.35 * hx;
      for (let iy = 0; iy < Nxy; iy++) {
        const y = ymin + iy * hx;
        for (let ix = 0; ix < Nxy; ix++) {
          const x = xmin + ix * hx;
          if (pointInRect(x, y, obstacles, pad)) {
            blocked[iy * Nxy + ix] = 1;
          }
        }
      }
      // Ensure the start cell itself is never blocked.
      blocked[sy * Nxy + sx] = 0;
    }

    const sId = (sy * Nxy + sx) * Nth + sth;
    U[sId] = 0;
    state[sId] = 1;
    const heap = createMinHeap(Math.min(N, 16384));
    heap.push(0, sId);

    const strideY = Nxy * Nth;

    // Fast-Marching main loop (causal single-pass dynamic programming).
    while (heap.size() > 0) {
      const cur = heap.popId();
      if (state[cur] === 2) continue;
      state[cur] = 2;

      const ith = cur % Nth;
      const xy = (cur - ith) / Nth;
      const ix = xy % Nxy;
      const iy = (xy - ix) / Nxy;

      const r = rev[ith];
      const rex = r.ex, rey = r.ey, reth = r.eth, rn = r.n;

      for (let a = 0; a < rn; a++) {
        const nx = ix + rex[a];
        const ny = iy + rey[a];
        if (nx < 0 || nx >= Nxy || ny < 0 || ny >= Nxy) continue;
        if (blocked[ny * Nxy + nx]) continue;

        let nth = ith + reth[a];
        while (nth < 0) nth += Nth;
        while (nth >= Nth) nth -= Nth;

        const nid = ny * strideY + nx * Nth + nth;
        if (state[nid] === 2) continue;

        // Evaluate forward stencil at (nx, ny, nth) using only Accepted neighbors.
        const f = fwd[nth];
        const fex = f.ex, fey = f.ey, feth = f.eth, fw = f.w, fn = f.n;
        let m = 0;

        for (let b = 0; b < fn; b++) {
          const dx = fex[b], dy = fey[b], dt = feth[b];
          const qx = nx - dx;
          const qy = ny - dy;
          if (qx < 0 || qx >= Nxy || qy < 0 || qy >= Nxy) continue;
          if (hasObs && (blocked[qy * Nxy + qx] || segmentBlocked(blocked, Nxy, nx, ny, dx, dy))) continue;
          let qth = nth - dt;
          while (qth < 0) qth += Nth;
          while (qth >= Nth) qth -= Nth;

          const qid = qy * strideY + qx * Nth + qth;
          if (state[qid] !== 2) continue;
          const u1 = U[qid];

          if (order === 2) {
            const qx2 = nx - 2 * dx;
            const qy2 = ny - 2 * dy;
            if (qx2 >= 0 && qx2 < Nxy && qy2 >= 0 && qy2 < Nxy &&
                (!hasObs || (!blocked[qy2 * Nxy + qx2] && !segmentBlocked(blocked, Nxy, qx, qy, dx, dy)))) {
              let qth2 = nth - 2 * dt;
              while (qth2 < 0) qth2 += Nth;
              while (qth2 >= Nth) qth2 -= Nth;
              const qid2 = qy2 * strideY + qx2 * Nth + qth2;
              if (state[qid2] === 2 && U[qid2] <= u1) {
                tmpVals[m] = (4 * u1 - U[qid2]) / 3;
                tmpWs[m] = fw[b] * 2.25;
                m++;
                continue;
              }
            }
          }
          tmpVals[m] = u1;
          tmpWs[m] = fw[b];
          m++;
        }

        const uNew = solveLocalQuadratic(m, 1.0);
        if (uNew < U[nid]) {
          U[nid] = uNew;
          state[nid] = 1;
          heap.push(uNew, nid);
        }
      }
    }

    const solveTimeMs = performance.now() - t0;

    return {
      U, blocked, fwd, Nxy, Nth, xmin, ymin, hx, hth, th0, xi, eps, K, order,
      sx, sy, sth, sId, start: { x: start.x, y: start.y, th: start.th },
      obstacles, solveTimeMs
    };
  }

  // Evaluate PDE value U at an arbitrary pose (x, y, th) using jump-safe interpolation.
  function valueAt(field, x, y, th) {
    const { U, Nxy, Nth, xmin, ymin, hx, hth, th0, xi } = field;
    const fx = (x - xmin) / hx;
    const fy = (y - ymin) / hx;
    const ft = wrapAngle(th - th0) / hth;
    const ix = Math.max(0, Math.min(Nxy - 2, Math.floor(fx)));
    const iy = Math.max(0, Math.min(Nxy - 2, Math.floor(fy)));
    const it = ((Math.floor(ft) % Nth) + Nth) % Nth;
    const tx = Math.max(0, Math.min(1, fx - ix));
    const ty = Math.max(0, Math.min(1, fy - iy));
    const tt = ft - Math.floor(ft);

    let uMin = Infinity;
    const cVals = new Float64Array(8);
    const cWs = new Float64Array(8);
    let k = 0;
    for (let dx = 0; dx <= 1; dx++) {
      const wx = dx ? tx : 1 - tx;
      for (let dy = 0; dy <= 1; dy++) {
        const wy = dy ? ty : 1 - ty;
        for (let dt = 0; dt <= 1; dt++) {
          const wt = dt ? tt : 1 - tt;
          const id = ((iy + dy) * Nxy + (ix + dx)) * Nth + ((it + dt) % Nth);
          const v = U[id];
          cVals[k] = v;
          cWs[k] = wx * wy * wt;
          if (v < uMin) uMin = v;
          k++;
        }
      }
    }
    if (!Number.isFinite(uMin)) return Infinity;
    const tol = 2.0 * (hx + xi * hth);
    let sum = 0, wSum = 0;
    for (let i = 0; i < 8; i++) {
      if (Number.isFinite(cVals[i]) && cVals[i] <= uMin + tol) {
        sum += cWs[i] * cVals[i];
        wSum += cWs[i];
      }
    }
    return wSum > 1e-12 ? sum / wSum : uMin;
  }

  // Minimum value over all orientations at each spatial node (for level-set display).
  function minValueGrid(field) {
    const { U, Nxy, Nth, blocked } = field;
    const out = new Float64Array(Nxy * Nxy);
    let maxFinite = 0;
    for (let xy = 0; xy < Nxy * Nxy; xy++) {
      if (blocked[xy]) {
        out[xy] = Infinity;
        continue;
      }
      let m = Infinity;
      const base = xy * Nth;
      for (let ith = 0; ith < Nth; ith++) {
        const v = U[base + ith];
        if (v < m) m = v;
      }
      out[xy] = m;
      if (Number.isFinite(m) && m > maxFinite) maxFinite = m;
    }
    return { values: out, maxFinite };
  }

  // Upwind geodesic backtracking from goal to start (Mirebeau Section 5.1).
  // Integrates d(gamma)/dt = -dH(du(gamma)) with Heun's 2nd-order method
  // and discontinuity-safe cell interpolation around the seed and cut loci.
  function extractPath(field, goal) {
    const { U, blocked, fwd, Nxy, Nth, xmin, ymin, hx, hth, th0, xi, sId, start, obstacles } = field;
    const strideY = Nxy * Nth;

    if (pointInRect(goal.x, goal.y, obstacles, 0)) {
      return { reachable: false, points: [], cost: Infinity, length: Infinity, bending: Infinity, maxKappa: 0, pdeValue: Infinity };
    }
    const pdeValue = valueAt(field, goal.x, goal.y, goal.th);
    if (!Number.isFinite(pdeValue)) {
      return { reachable: false, points: [], cost: Infinity, length: Infinity, bending: Infinity, maxKappa: 0, pdeValue: Infinity };
    }

    const hasObs = obstacles.length > 0;

    function nodeFlow(ix, iy, ith, out) {
      const nid = iy * strideY + ix * Nth + ith;
      const uc = U[nid];
      if (!Number.isFinite(uc) || nid === sId) {
        out[0] = 0; out[1] = 0; out[2] = 0;
        return false;
      }
      const f = fwd[ith];
      const fex = f.ex, fey = f.ey, feth = f.eth, fw = f.w, fn = f.n;
      let vx = 0, vy = 0, vt = 0;
      for (let b = 0; b < fn; b++) {
        const dx = fex[b], dy = fey[b], dt = feth[b];
        const qx = ix - dx;
        const qy = iy - dy;
        if (qx < 0 || qx >= Nxy || qy < 0 || qy >= Nxy) continue;
        if (hasObs && (blocked[qy * Nxy + qx] || segmentBlocked(blocked, Nxy, ix, iy, dx, dy))) continue;
        let qth = ith - dt;
        while (qth < 0) qth += Nth;
        while (qth >= Nth) qth -= Nth;
        const du = uc - U[qy * strideY + qx * Nth + qth];
        if (du > 0) {
          const c = fw[b] * du;
          vx += c * dx * hx;
          vy += c * dy * hx;
          vt += c * dt * hth;
        }
      }
      out[0] = vx; out[1] = vy; out[2] = vt;
      return vx !== 0 || vy !== 0 || vt !== 0;
    }

    const tmpFlow = new Float64Array(3);
    const jumpTol = 2.0 * (hx + xi * hth);

    function cellFlow(x, y, th, uCap, out) {
      const fx = (x - xmin) / hx;
      const fy = (y - ymin) / hx;
      const ft = wrapAngle(th - th0) / hth;
      const ix = Math.max(0, Math.min(Nxy - 2, Math.floor(fx)));
      const iy = Math.max(0, Math.min(Nxy - 2, Math.floor(fy)));
      const it = ((Math.floor(ft) % Nth) + Nth) % Nth;
      const tx = Math.max(0, Math.min(1, fx - ix));
      const ty = Math.max(0, Math.min(1, fy - iy));
      const tt = ft - Math.floor(ft);

      let uMin = Infinity;
      let hasSeed = false;
      const cX = new Int32Array(8), cY = new Int32Array(8), cT = new Int32Array(8);
      const cU = new Float64Array(8), cW = new Float64Array(8);
      let count = 0;

      for (let dx = 0; dx <= 1; dx++) {
        const wx = dx ? tx : 1 - tx;
        const cx = ix + dx;
        for (let dy = 0; dy <= 1; dy++) {
          const wy = dy ? ty : 1 - ty;
          const cy = iy + dy;
          if (blocked[cy * Nxy + cx]) continue;
          for (let dt = 0; dt <= 1; dt++) {
            const wt = dt ? tt : 1 - tt;
            const ct = (it + dt) % Nth;
            const cid = cy * strideY + cx * Nth + ct;
            if (cid === sId) hasSeed = true;
            const uc = U[cid];
            if (Number.isFinite(uc)) {
              if (uc < uMin) uMin = uc;
              cX[count] = cx; cY[count] = cy; cT[count] = ct;
              cU[count] = uc; cW[count] = wx * wy * wt;
              count++;
            }
          }
        }
      }

      const thresh = Math.min(uMin + jumpTol, uCap + jumpTol);
      let vx = 0, vy = 0, vt = 0, wSum = 0, uSum = 0;
      for (let i = 0; i < count; i++) {
        if (cU[i] <= thresh && nodeFlow(cX[i], cY[i], cT[i], tmpFlow)) {
          const w = cW[i];
          vx += w * tmpFlow[0];
          vy += w * tmpFlow[1];
          vt += w * tmpFlow[2];
          wSum += w;
          uSum += w * cU[i];
        }
      }

      if (wSum > 1e-12) {
        out[0] = vx / wSum;
        out[1] = vy / wSum;
        out[2] = vt / wSum;
        return { ok: true, u: uSum / wSum, hasSeed };
      }

      // Fallback: choose the lowest-U non-seed corner in the cell.
      let bestU = Infinity;
      let bestIdx = -1;
      for (let i = 0; i < count; i++) {
        if (cU[i] < bestU && nodeFlow(cX[i], cY[i], cT[i], tmpFlow)) {
          bestU = cU[i];
          bestIdx = i;
        }
      }
      if (bestIdx >= 0) {
        nodeFlow(cX[bestIdx], cY[bestIdx], cT[bestIdx], out);
        return { ok: true, u: bestU, hasSeed };
      }
      out[0] = 0; out[1] = 0; out[2] = 0;
      return { ok: false, u: uMin, hasSeed };
    }

    let x = goal.x, y = goal.y, th = goal.th;
    const raw = [{ x, y, th }];
    const maxStep = 0.22 * hx;
    const v1 = new Float64Array(3), v2 = new Float64Array(3);
    let uCur = pdeValue;
    let reached = false;

    for (let step = 0; step < 3000; step++) {
      const dPos = Math.hypot(x - start.x, y - start.y);
      const dTh = Math.abs(angleDiff(th, start.th));
      const r1 = cellFlow(x, y, th, uCur, v1);
      if (r1.u < uCur) uCur = r1.u;

      if ((r1.hasSeed && dPos < 1.15 * hx && dTh < 1.5 * hth) ||
          (dPos < 0.55 * hx && dTh < 1.1 * hth && r1.u < 3.0 * (hx + xi * hth))) {
        reached = true;
        break;
      }
      if (!r1.ok) break;

      const spd1 = Math.hypot(v1[0], v1[1], xi * v1[2]);
      if (spd1 < 1e-12) break;
      const h = Math.min(maxStep, 0.45 * (dPos + xi * dTh) + 0.04 * hx) / spd1;

      const x1 = x - h * v1[0];
      const y1 = y - h * v1[1];
      const th1 = th - h * v1[2];
      const r2 = cellFlow(x1, y1, th1, uCur, v2);
      const spd2 = Math.hypot(v2[0], v2[1], xi * v2[2]);

      let nx, ny, nth;
      if (!r2.ok || spd2 < 1e-12) {
        nx = x1; ny = y1; nth = th1;
      } else {
        nx = x - 0.5 * h * (v1[0] + v2[0]);
        ny = y - 0.5 * h * (v1[1] + v2[1]);
        nth = th - 0.5 * h * (v1[2] + v2[2]);
      }

      // Clamp to grid domain bounds.
      nx = Math.max(xmin, Math.min(xmin + (Nxy - 1) * hx, nx));
      ny = Math.max(ymin, Math.min(ymin + (Nxy - 1) * hx, ny));

      // Keep continuous backtracking cleanly outside obstacle faces when rounding sharp corners.
      if (hasObs) {
        const margin = 0.04 * hx;
        for (let oi = 0; oi < obstacles.length; oi++) {
          const r = obstacles[oi];
          if (nx > r.x0 - margin && nx < r.x1 + margin && ny > r.y0 - margin && ny < r.y1 + margin) {
            const dL = Math.abs(nx - (r.x0 - margin));
            const dR = Math.abs((r.x1 + margin) - nx);
            const dB = Math.abs(ny - (r.y0 - margin));
            const dT = Math.abs((r.y1 + margin) - ny);
            const m = Math.min(dL, dR, dB, dT);
            if (m === dL) nx = r.x0 - margin;
            else if (m === dR) nx = r.x1 + margin;
            else if (m === dB) ny = r.y0 - margin;
            else ny = r.y1 + margin;
          }
        }
      }

      if (Math.hypot(nx - x, ny - y, xi * (nth - th)) < 1e-9) break;
      x = nx; y = ny; th = nth;
      raw.push({ x, y, th });
    }

    // Finish cleanly at the exact start pose without introducing sub-cell kinks.
    if (reached) {
      const last = raw[raw.length - 1];
      const gap = Math.hypot(last.x - start.x, last.y - start.y);
      if (gap > 1e-4) {
        // Linearly interpolate position and heading over the single sub-cell gap
        // (<= ~1 grid cell) so curvature stays smooth into the seed node.
        const subN = Math.max(2, Math.ceil(gap / (0.22 * hx)));
        const dth = angleDiff(start.th, last.th);
        for (let i = 1; i <= subN; i++) {
          const t = i / subN;
          raw.push({
            x: last.x + t * (start.x - last.x),
            y: last.y + t * (start.y - last.y),
            th: last.th + t * dth
          });
        }
      } else {
        raw[raw.length - 1] = { x: start.x, y: start.y, th: start.th };
      }
    }

    raw.reverse();

    // Compute arc length, signed curvature profile, bending energy, and total elastica cost.
    const points = [];
    let s = 0, bending = 0, maxKappa = 0;
    const n = raw.length;
    const segDs = new Float64Array(n);
    const segK = new Float64Array(n);

    for (let i = 0; i < n - 1; i++) {
      const ds = Math.hypot(raw[i + 1].x - raw[i].x, raw[i + 1].y - raw[i].y);
      segDs[i] = ds;
      if (ds > 1e-10) {
        const dth = angleDiff(raw[i + 1].th, raw[i].th);
        segK[i] = dth / ds;
      }
    }

    for (let i = 0; i < n; i++) {
      let k;
      if (i === 0) k = segK[0];
      else if (i === n - 1) k = segK[Math.max(0, n - 2)];
      else {
        const d1 = segDs[i - 1], d2 = segDs[i];
        k = (d1 + d2 > 1e-10) ? (segK[i - 1] * d1 + segK[i] * d2) / (d1 + d2) : 0;
      }
      if (Math.abs(k) > maxKappa) maxKappa = Math.abs(k);
      points.push({ x: raw[i].x, y: raw[i].y, th: raw[i].th, s, k });
      if (i < n - 1) {
        const ds = segDs[i];
        s += ds;
        bending += ds * (xi * segK[i]) * (xi * segK[i]);
      }
    }

    return {
      reachable: reached,
      points,
      length: s,
      bending,
      cost: s + bending,
      maxKappa,
      pdeValue
    };
  }

  // =========================================================================
  // High-accuracy free-space solution of the same problem by shooting on the
  // Pontryagin (Hamilton) equations. With unit speed and Lagrangian
  // 1 + xi^2 kappa^2, the costate of the position is a constant vector (a, b)
  // up to sign, the free length gives H = 0, i.e.
  //     xi^2 kappa^2 + a cos(theta) + b sin(theta) = 1,
  // and the adjoint of theta gives
  //     kappa' = (a sin(theta) - b cos(theta)) / (2 xi^2).
  // Unknowns (kappa0, a, b, T); residuals: end pose and H(0) = 0.
  // The global free-space minimum is the cheapest extremal; it is searched with
  // many initial guesses, plus the fast-marching path.
  // =========================================================================
  function shootIntegrate(z, start, xi, N, keep) {
    const k2 = 1 / (2 * xi * xi);
    const [k0, a, b, T] = z;
    const h = T / N;
    let x = start.x, y = start.y, th = start.th, k = k0, J = 0, kmax = Math.abs(k0);
    const pts = keep ? [{ x, y, th, k, s: 0 }] : null;
    for (let i = 0; i < N; i++) {
      const c1 = Math.cos(th), s1 = Math.sin(th);
      const d1 = (a * s1 - b * c1) * k2, q1 = k * k;
      const th2 = th + 0.5 * h * k, k_2 = k + 0.5 * h * d1;
      const c2 = Math.cos(th2), s2 = Math.sin(th2);
      const d2 = (a * s2 - b * c2) * k2, q2 = k_2 * k_2;
      const th3 = th + 0.5 * h * k_2, k_3 = k + 0.5 * h * d2;
      const c3 = Math.cos(th3), s3 = Math.sin(th3);
      const d3 = (a * s3 - b * c3) * k2, q3 = k_3 * k_3;
      const th4 = th + h * k_3, k_4 = k + h * d3;
      const c4 = Math.cos(th4), s4 = Math.sin(th4);
      const d4 = (a * s4 - b * c4) * k2, q4 = k_4 * k_4;
      x += h * (c1 + 2 * c2 + 2 * c3 + c4) / 6;
      y += h * (s1 + 2 * s2 + 2 * s3 + s4) / 6;
      th += h * (k + 2 * k_2 + 2 * k_3 + k_4) / 6;
      J += h * (1 + xi * xi * (q1 + 2 * q2 + 2 * q3 + q4) / 6);
      k += h * (d1 + 2 * d2 + 2 * d3 + d4) / 6;
      if (Math.abs(k) > kmax) kmax = Math.abs(k);
      if (keep) pts.push({ x, y, th, k, s: (i + 1) * h });
    }
    return { x, y, th, k, J, kmax, pts };
  }

  function solveLinear(A, r) {
    const n = r.length;
    for (let c = 0; c < n; c++) {
      let p = c;
      for (let i = c + 1; i < n; i++) if (Math.abs(A[i][c]) > Math.abs(A[p][c])) p = i;
      if (Math.abs(A[p][c]) < 1e-14) return null;
      [A[c], A[p]] = [A[p], A[c]];
      [r[c], r[p]] = [r[p], r[c]];
      for (let i = c + 1; i < n; i++) {
        const f = A[i][c] / A[c][c];
        for (let j = c; j < n; j++) A[i][j] -= f * A[c][j];
        r[i] -= f * r[c];
      }
    }
    for (let i = n - 1; i >= 0; i--) {
      for (let j = i + 1; j < n; j++) r[i] -= A[i][j] * r[j];
      r[i] /= A[i][i];
    }
    return r;
  }

  // Damped Newton (Levenberg-Marquardt) from the guess z0. The goal heading is
  // taken modulo 2*pi (nearest branch at every evaluation).
  function shootNewton(z0, start, goal, xi, N, maxIt, tol) {
    const ct0 = Math.cos(start.th), st0 = Math.sin(start.th);
    let turns = null;
    const res = (z) => {
      const e = shootIntegrate(z, start, xi, N, false);
      if (turns === null) turns = Math.round((e.th - goal.th) / TWO_PI);
      return [e.x - goal.x, e.y - goal.y, xi * (e.th - goal.th - TWO_PI * turns),
        z[1] * ct0 + z[2] * st0 + xi * xi * z[0] * z[0] - 1];
    };
    const norm = (r) => Math.hypot(r[0], r[1], r[2], r[3]);
    let z = z0.slice(), r = res(z), nr = norm(r), mu = 1e-3;
    for (let it = 0; it < maxIt && nr > tol; it++) {
      const J = [[0, 0, 0, 0], [0, 0, 0, 0], [0, 0, 0, 0], [0, 0, 0, 0]];
      for (let j = 0; j < 4; j++) {
        const h = 1e-6 * Math.max(1, Math.abs(z[j]));
        const zp = z.slice(); zp[j] += h;
        const rp = res(zp);
        for (let i = 0; i < 4; i++) J[i][j] = (rp[i] - r[i]) / h;
      }
      let better = false;
      while (mu < 1e8) {
        const A = [], g = [];
        for (let i = 0; i < 4; i++) {
          A.push([0, 0, 0, 0]);
          let gi = 0;
          for (let m = 0; m < 4; m++) gi -= J[m][i] * r[m];
          g.push(gi);
          for (let j = 0; j < 4; j++) for (let m = 0; m < 4; m++) A[i][j] += J[m][i] * J[m][j];
          A[i][i] += mu * (A[i][i] + 1e-6);
        }
        const d = solveLinear(A, g);
        if (d) {
          const zn = [z[0] + d[0], z[1] + d[1], z[2] + d[2], Math.max(1e-3, z[3] + d[3])];
          if (zn[3] < 80) {
            const rn = res(zn), nn = norm(rn);
            if (nn < nr) {
              better = true;
              z = zn; r = rn; nr = nn; mu = Math.max(1e-7, mu * 0.2);
              break;
            }
          }
        }
        mu *= 8;
      }
      if (!better) break;
    }
    return { z, res: nr, ok: nr <= tol };
  }

  // Initial guess from an approximate path: linear least squares for (a, b) in
  // a cos(th) + b sin(th) = 1 - xi^2 kappa^2.
  function seedFromPath(path, start, xi) {
    const p = path.points;
    if (!p || p.length < 8) return null;
    let cc = 0, cs = 0, ss = 0, cv = 0, sv = 0;
    for (const q of p) {
      const c = Math.cos(q.th), s = Math.sin(q.th), v = 1 - xi * xi * q.k * q.k;
      cc += c * c; cs += c * s; ss += s * s; cv += c * v; sv += s * v;
    }
    const det = cc * ss - cs * cs + 1e-9;
    const a = (ss * cv - cs * sv) / det, b = (cc * sv - cs * cv) / det;
    const k0 = Math.sqrt(Math.max(0, 1 - a * Math.cos(start.th) - b * Math.sin(start.th))) / xi;
    const lead = p[Math.min(p.length - 1, Math.round(p.length / 12))].k;
    return [lead < 0 ? -k0 : k0, a, b, path.length];
  }

  // All initial guesses used for the global search.
  function shootSeeds(start, goal, xi, level) {
    const d = Math.hypot(goal.x - start.x, goal.y - start.y);
    const radii = level > 1 ? [0.2, 0.6, 0.95, 1.2, 1.8, 3, 6] : [0.6, 1.0, 1.8, 4];
    const nPhi = level > 1 ? 16 : 8;
    const lengths = level > 1
      ? [d + 0.3 * xi, 1.2 * d + 1.5 * xi, d + Math.PI * xi, d + 2 * Math.PI * xi, 1.5 * d + 4 * Math.PI * xi]
      : [d + 0.5 * xi, d + Math.PI * xi, d + 2 * Math.PI * xi];
    const seeds = [];
    for (const r of radii) {
      for (let i = 0; i < nPhi; i++) {
        const phi = start.th + (TWO_PI * (i + 0.5)) / nPhi;
        const a = r * Math.cos(phi), b = r * Math.sin(phi);
        const q = 1 - a * Math.cos(start.th) - b * Math.sin(start.th);
        if (q < -0.3) continue;
        const k0 = Math.sqrt(Math.max(0, q)) / xi;
        for (const T of lengths) {
          seeds.push([k0, a, b, T]);
          if (k0 > 1e-6) seeds.push([-k0, a, b, T]);
        }
      }
    }
    return seeds;
  }

  // Cheapest extremal joining the two poses in free space.
  // opts.guesses: list of [kappa0, a, b, T]; opts.level: 0 (guesses only), 1, 2.
  function shoot(start, goal, xi, opts = {}) {
    const level = opts.level ?? 1;
    let best = null;
    const consider = (z0, coarseN) => {
      const c = shootNewton(z0, start, goal, xi, coarseN, 25, 1e-5);
      if (!c.ok) return;
      const e = shootIntegrate(c.z, start, xi, coarseN, false);
      if (best && e.J > best.J + 1e-3) return;
      const f = shootNewton(c.z, start, goal, xi, 800, 15, 1e-9);
      if (!f.ok && f.res > 1e-7) return;
      const g = shootIntegrate(f.z, start, xi, 800, false);
      if (!best || g.J < best.J - 1e-9) best = { J: g.J, z: f.z, res: f.res };
    };
    for (const z of opts.guesses || []) if (z) consider(z, 200);
    if (level > 0) for (const z of shootSeeds(start, goal, xi, level)) consider(z, 80);
    if (!best) return null;
    const out = shootIntegrate(best.z, start, xi, 800, true);
    const T = best.z[3];
    return {
      reachable: true, exact: true, points: out.pts, cost: out.J, length: T,
      bending: out.J - T, maxKappa: out.kmax, residual: best.res, z: best.z
    };
  }

  // Multiple shooting: the path is cut into M arcs whose start states are also
  // unknowns. This is needed when the extremal has long nearly straight parts,
  // where single shooting is very sensitive to the initial values.
  // guess: {pts: [{x, y, th, s}], a, b} sampled along an initial path.
  function segment(x, y, th, k, a, b, h, xi, n) {
    const e = shootIntegrate([k, a, b, h], { x, y, th }, xi, n, false);
    return [e.x, e.y, e.th, e.k, e.J];
  }

  function multipleShoot(guess, start, goal, xi, maxIt = 40) {
    const P = guess.pts, T0 = P[P.length - 1].s;
    if (!(T0 > 1e-3)) return null;
    const M = Math.max(4, Math.min(20, Math.ceil(T0 / (1.2 * xi))));
    const at = (s) => {
      let i = 1;
      while (i < P.length - 1 && P[i].s < s) i++;
      const p = P[i - 1], q = P[i], t = q.s > p.s ? Math.max(0, Math.min(1, (s - p.s) / (q.s - p.s))) : 0;
      return [p.x + t * (q.x - p.x), p.y + t * (q.y - p.y), p.th + t * (q.th - p.th), p.k + t * (q.k - p.k)];
    };
    const steps = Math.max(12, Math.min(60, Math.ceil((T0 / M) * 16 / xi)));
    const n = 4 * M;
    const v = new Array(n);
    v[0] = P[0].k; v[1] = guess.a; v[2] = guess.b; v[3] = T0;
    for (let j = 1; j < M; j++) {
      const q = at((T0 * j) / M);
      for (let c = 0; c < 4; c++) v[4 * j + c] = q[c];
    }
    const thEnd = at(T0)[2];
    const thGoal = goal.th + TWO_PI * Math.round((thEnd - goal.th) / TWO_PI);
    const scale = [1, 1, xi, xi];
    const node = (u, j) => j === 0 ? [start.x, start.y, start.th, u[0]] : [u[4 * j], u[4 * j + 1], u[4 * j + 2], u[4 * j + 3]];
    const segRes = (u, j, z) => {
      const e = segment(z[0], z[1], z[2], z[3], u[1], u[2], u[3] / M, xi, steps);
      if (j < M - 1) {
        const q = node(u, j + 1);
        return [0, 1, 2, 3].map((c) => scale[c] * (e[c] - q[c]));
      }
      return [e[0] - goal.x, e[1] - goal.y, xi * (e[2] - thGoal),
        u[1] * Math.cos(start.th) + u[2] * Math.sin(start.th) + xi * xi * u[0] * u[0] - 1];
    };
    const residual = (u) => {
      const r = [];
      for (let j = 0; j < M; j++) r.push(...segRes(u, j, node(u, j)));
      return r;
    };
    const norm = (r) => Math.sqrt(r.reduce((q, x) => q + x * x, 0));
    let r = residual(v), nr = norm(r), mu = 1e-3;
    for (let it = 0; it < maxIt && nr > 1e-8; it++) {
      const J = Array.from({ length: n }, () => new Array(n).fill(0));
      const d = 1e-6;
      for (let j = 0; j < M; j++) {
        // columns: a, b, T and the start state of this arc
        const cols = [1, 2, 3];
        if (j === 0) cols.push(0); else cols.push(4 * j, 4 * j + 1, 4 * j + 2, 4 * j + 3);
        if (j === M - 1) cols.push(0); // H(0) = 0 involves kappa(0)
        for (const c of cols) {
          const u = v.slice(); u[c] += d;
          const rp = segRes(u, j, node(u, j));
          for (let i = 0; i < 4; i++) J[4 * j + i][c] = (rp[i] - r[4 * j + i]) / d;
        }
        if (j < M - 1) for (let c = 0; c < 4; c++) J[4 * j + c][4 * (j + 1) + c] = -scale[c];
      }
      // normal equations (J is sparse)
      const A = Array.from({ length: n }, () => new Array(n).fill(0));
      const g = new Array(n).fill(0);
      for (let m = 0; m < n; m++) {
        const nz = [];
        for (let i = 0; i < n; i++) if (J[m][i] !== 0) nz.push(i);
        for (const i of nz) {
          g[i] -= J[m][i] * r[m];
          for (const k of nz) A[i][k] += J[m][i] * J[m][k];
        }
      }
      let better = false;
      while (mu < 1e9) {
        const B = A.map((row, i) => { const c = row.slice(); c[i] += mu * (c[i] + 1e-6); return c; });
        const step = solveLinear(B, g.slice());
        if (step) {
          const u = v.map((x, i) => x + step[i]);
          if (u[3] > 1e-2 && u[3] < 80) {
            const rn = residual(u), nn = norm(rn);
            if (nn < nr) {
              for (let i = 0; i < n; i++) v[i] = u[i];
              r = rn; nr = nn; mu = Math.max(1e-9, mu * 0.15); better = true;
              break;
            }
          }
        }
        mu *= 10;
      }
      if (!better || (it === 14 && nr > 1)) break;
    }
    if (!(nr <= 1e-6)) return null;
    let J = 0;
    for (let j = 0; j < M; j++) {
      const z = node(v, j);
      J += segment(z[0], z[1], z[2], z[3], v[1], v[2], v[3] / M, xi, 4 * steps)[4];
    }
    return { J, v, M, res: nr, a: v[1], b: v[2], T: v[3], node: (j) => node(v, j) };
  }

  // Re-integrate a converged multiple-shooting solution arc by arc.
  function msPath(m, xi) {
    const pts = [];
    const h = m.T / m.M, n = Math.ceil(800 / m.M);
    let J = 0, kmax = 0, gap = 0, last = null;
    for (let j = 0; j < m.M; j++) {
      const z = m.node(j);
      const e = shootIntegrate([z[3], m.a, m.b, h], { x: z[0], y: z[1], th: z[2] }, xi, n, true);
      if (last) gap = Math.max(gap, Math.hypot(last.x - z[0], last.y - z[1]));
      for (const q of e.pts.slice(j ? 1 : 0)) pts.push({ x: q.x, y: q.y, th: q.th, k: q.k, s: j * h + q.s });
      J += e.J; kmax = Math.max(kmax, e.kmax); last = e;
    }
    return {
      reachable: true, exact: true, points: pts, cost: J, length: m.T, bending: J - m.T,
      maxKappa: kmax, residual: m.res, gap, z: [m.node(0)[3], m.a, m.b, m.T]
    };
  }

  // Initial paths for multiple shooting.
  function fitCostate(pts, xi) {
    let cc = 0, cs = 0, ss = 0, cv = 0, sv = 0;
    for (const q of pts) {
      const c = Math.cos(q.th), s = Math.sin(q.th), w = 1 - xi * xi * q.k * q.k;
      cc += c * c; cs += c * s; ss += s * s; cv += c * w; sv += s * w;
    }
    const det = cc * ss - cs * cs + 1e-6;
    return { pts, a: (ss * cv - cs * sv) / det, b: (cc * sv - cs * cv) / det };
  }

  function guessFromPath(path, xi) {
    return path && path.points && path.points.length > 7 ? fitCostate(path.points, xi) : null;
  }

  // The bounded-curvature words of Dubins (dubins-core.js), at a few radii,
  // used only as initial paths that cover the different ways of turning.
  function dubinsGuesses(start, goal, xi, factors = [0.7, 1.1, 2.2]) {
    if (typeof DubinsCore === 'undefined') return [];
    const out = [];
    for (const f of factors) {
      const rad = f * xi;
      const dx = goal.x - start.x, dy = goal.y - start.y;
      const D = Math.hypot(dx, dy) / rad, dir = Math.atan2(dy, dx);
      const cands = DubinsCore.candidates(DubinsCore.mod2pi(start.th - dir), DubinsCore.mod2pi(goal.th - dir), D);
      for (const word of Object.keys(cands)) {
        const tpq = cands[word];
        const L = (tpq[0] + tpq[1] + tpq[2]) * rad;
        if (!(L > 1e-3)) continue;
        const poly = DubinsCore.samplePath(start, word, tpq, rad, L / 120);
        let s = 0;
        const pts = poly.map((q, i) => {
          if (i) s += Math.hypot(q.x - poly[i - 1].x, q.y - poly[i - 1].y);
          return { x: q.x, y: q.y, th: q.th, s, k: 0 };
        });
        for (let i = 0; i < pts.length; i++) {
          const p = pts[Math.max(0, i - 4)], q = pts[Math.min(pts.length - 1, i + 4)];
          pts[i].k = q.s > p.s ? (q.th - p.th) / (q.s - p.s) : 0;
        }
        out.push({ ...fitCostate(pts, xi), length: L });
      }
    }
    return out.sort((p, q) => p.length - q.length);
  }

  // Cubic Bezier curves with the two end tangents, as initial paths for short
  // connections between nearby poses, which bend very sharply.
  function bezierGuesses(start, goal, xi) {
    const d = Math.hypot(goal.x - start.x, goal.y - start.y);
    if (!(d > 1e-3)) return [];
    return [0.35, 0.8, 1.6].map((f) => {
      const P = [[start.x, start.y], [start.x + f * d * Math.cos(start.th), start.y + f * d * Math.sin(start.th)],
        [goal.x - f * d * Math.cos(goal.th), goal.y - f * d * Math.sin(goal.th)], [goal.x, goal.y]];
      const pts = [];
      let th = start.th, s = 0, px = start.x, py = start.y;
      for (let i = 0; i <= 100; i++) {
        const t = i / 100, u = 1 - t;
        const at = (c) => u * u * u * P[0][c] + 3 * u * u * t * P[1][c] + 3 * u * t * t * P[2][c] + t * t * t * P[3][c];
        const dv = (c) => 3 * u * u * (P[1][c] - P[0][c]) + 6 * u * t * (P[2][c] - P[1][c]) + 3 * t * t * (P[3][c] - P[2][c]);
        const x = at(0), y = at(1);
        th += angleDiff(Math.atan2(dv(1), dv(0)), th);
        s += Math.hypot(x - px, y - py);
        px = x; py = y;
        pts.push({ x, y, th, s, k: 0 });
      }
      for (let i = 0; i <= 100; i++) {
        const a = pts[Math.max(0, i - 2)], b = pts[Math.min(100, i + 2)];
        pts[i].k = b.s > a.s ? (b.th - a.th) / (b.s - a.s) : 0;
      }
      return fitCostate(pts, xi);
    });
  }

  // Table of extremals leaving the origin with heading 0, one for every
  // constant costate (a, b) and sign of the initial curvature. Points where a
  // table curve passes close to the goal pose give further initial paths.
  let elTable = null;

  function extremalSeeds(start, goal, xi, maxSeeds = 14) {
    if (!elTable || elTable.xi !== xi) {
      const lams = [0.15, 0.35, 0.55, 0.75, 0.9, 0.97, 0.995, 0.9995, 1.0005, 1.005, 1.03, 1.1, 1.25, 1.5, 1.9, 2.5, 3.5, 5, 8, 13, 25, 50];
      const nPhi = 72, rows = [];
      const sMax = 9 * xi + 14, h = 0.07 * xi, n = Math.ceil(sMax / h);
      for (const lam of lams) {
        for (let i = 0; i < nPhi; i++) {
          const phi = (TWO_PI * (i + 0.5)) / nPhi;
          const a = lam * Math.cos(phi), b = lam * Math.sin(phi), q = 1 - a;
          if (q < 0) continue;
          for (const sign of q < 1e-12 ? [1] : [1, -1]) {
            const k0 = (sign * Math.sqrt(q)) / xi;
            const e = shootIntegrate([k0, a, b, n * h], { x: 0, y: 0, th: 0 }, xi, n, true);
            const pts = new Float32Array(4 * (n + 1));
            e.pts.forEach((p, j) => { pts[4 * j] = p.x; pts[4 * j + 1] = p.y; pts[4 * j + 2] = p.th; pts[4 * j + 3] = p.k; });
            rows.push({ a, b, pts });
          }
        }
      }
      elTable = { xi, rows, h, n };
    }
    const { rows, h, n } = elTable;
    const c = Math.cos(start.th), s = Math.sin(start.th);
    const gx = c * (goal.x - start.x) + s * (goal.y - start.y);
    const gy = -s * (goal.x - start.x) + c * (goal.y - start.y);
    const gth = goal.th - start.th;
    const hits = [];
    const reach2 = (0.9 * Math.max(1, xi)) ** 2;
    for (const row of rows) {
      const p = row.pts;
      let prev = Infinity, cur = Infinity;
      for (let j = 1; j <= n + 1; j++) {
        let d = Infinity;
        if (j <= n) {
          const dx = p[4 * j] - gx, dy = p[4 * j + 1] - gy, r2 = dx * dx + dy * dy;
          d = r2;
          if (r2 < reach2) {
            const w = angleDiff(p[4 * j + 2], gth);
            d += xi * xi * w * w;
          } else d = r2 + 40 * xi * xi;
        }
        if (cur < reach2 && cur <= prev && cur < d) {
          const m = j - 1, T = m * h;
          const J = 2 * T - row.a * p[4 * m] - row.b * p[4 * m + 1];
          hits.push({ row, m, d: cur, J: J + 1.5 * Math.sqrt(cur) });
        }
        prev = cur;
        cur = d;
      }
    }
    hits.sort((p, q) => p.J - q.J);
    const chosen = [];
    for (const q of hits) {
      if (chosen.length >= maxSeeds) break;
      const e = q.m * h;
      if (chosen.some((o) => Math.abs(o.m * h - e) < 0.6 * xi && Math.hypot(o.row.a - q.row.a, o.row.b - q.row.b) < 0.35 &&
        o.row.pts[3] * q.row.pts[3] >= 0)) continue;
      chosen.push(q);
    }
    return chosen.map((q) => {
      const p = q.row.pts, pts = [];
      for (let j = 0; j <= q.m; j++) {
        pts.push({
          x: start.x + c * p[4 * j] - s * p[4 * j + 1], y: start.y + s * p[4 * j] + c * p[4 * j + 1],
          th: start.th + p[4 * j + 2], k: p[4 * j + 3], s: j * h
        });
      }
      return { pts, a: c * q.row.a - s * q.row.b, b: s * q.row.a + c * q.row.b };
    });
  }

  // Cheapest extremal joining the two poses in free space. opts.paths: initial
  // paths; opts.warm: previous solution. opts.level: 0 (quick update from the
  // given guesses), 1 (global search), 2 (denser search, used in tests).
  function solveFree(start, goal, xi, opts = {}) {
    const level = opts.level ?? 1;
    let out = null;
    const take = (sol) => { if (sol && (!out || sol.cost < out.cost - 1e-6)) out = sol; };
    const guesses = [];
    for (const p of opts.paths || []) { const g = guessFromPath(p, xi); if (g) guesses.push(g); }
    if (level > 0) guesses.push(...dubinsGuesses(start, goal, xi, level > 1 ? [0.5, 0.7, 0.9, 1.1, 1.5, 2.2, 3.2, 4.5] : [0.7, 1.1, 2.2]));
    if (level > 0) guesses.push(...bezierGuesses(start, goal, xi));
    if (level > 0) guesses.push(...extremalSeeds(start, goal, xi, level > 1 ? 60 : 14));
    let best = null;
    for (const g of guesses) {
      const m = multipleShoot(g, start, goal, xi);
      if (m && (!best || m.J < best.J - 1e-9)) best = m;
    }
    if (best) take(msPath(best, xi));
    take(shoot(start, goal, xi, { guesses: opts.warm ? [opts.warm.z] : [], level }));
    return out;
  }

  // With obstacles: local refinement of the fast-marching path. The heading is
  // discretized at N + 1 points with equal arc length steps (midpoint rule for
  // the position), and T + xi^2 * integral(kappa^2) is minimized subject to the
  // end position and obstacle clearance by an augmented Lagrangian method with
  // damped Gauss-Newton inner iterations. The result is a local minimum next to
  // the grid path, with discretization error of order (T / N)^2.
  function rectDistance(x, y, r) {
    const dx = Math.max(r.x0 - x, x - r.x1), dy = Math.max(r.y0 - y, y - r.y1);
    if (dx > 0 || dy > 0) {
      const ex = Math.max(dx, 0), ey = Math.max(dy, 0), d = Math.hypot(ex, ey);
      return { d, gx: (x > r.x1 ? ex : -ex) / d, gy: (y > r.y1 ? ey : -ey) / d };
    }
    if (dx > dy) return { d: dx, gx: x - r.x1 > r.x0 - x ? 1 : -1, gy: 0 };
    return { d: dy, gx: 0, gy: y - r.y1 > r.y0 - y ? 1 : -1 };
  }

  function refineConstrained(path, start, goal, xi, obstacles, N = 160) {
    const P = path.points, T0 = path.length;
    if (!P || P.length < 8 || !(T0 > 0)) return null;
    const thEnd = P[P.length - 1].th;
    const thGoal = goal.th + TWO_PI * Math.round((thEnd - goal.th) / TWO_PI);
    const thStart = P[0].th;
    let i0 = 1;
    let v = [];
    for (let i = 1; i < N; i++) {
      const s = (T0 * i) / N;
      while (i0 < P.length - 1 && P[i0].s < s) i0++;
      const a = P[i0 - 1], b = P[i0], t = b.s > a.s ? Math.max(0, Math.min(1, (s - a.s) / (b.s - a.s))) : 0;
      v.push(a.th + t * (b.th - a.th));
    }
    v.push(T0);
    const n = N; // N - 1 headings and T
    const lam = [0, 0];
    const PTS = 3;
    const mu = obstacles.map(() => new Float64Array(PTS * N));
    let rho = 20;

    function evaluate(u, wantJ) {
      const T = u[n - 1], ds = T / N;
      const th = (i) => (i === 0 ? thStart : i === N ? thGoal : u[i - 1]);
      const xs = new Float64Array(N + 1), ys = new Float64Array(N + 1);
      const sm = new Float64Array(N), cm = new Float64Array(N);
      xs[0] = start.x; ys[0] = start.y;
      for (let j = 0; j < N; j++) {
        const m = 0.5 * (th(j) + th(j + 1));
        sm[j] = Math.sin(m); cm[j] = Math.cos(m);
        xs[j + 1] = xs[j] + ds * cm[j]; ys[j + 1] = ys[j] + ds * sm[j];
      }
      const rows = []; // [value, indices, derivatives]
      const sq = xi / Math.sqrt(ds);
      for (let j = 0; j < N; j++) {
        const d = th(j + 1) - th(j), val = sq * d;
        const idx = [], der = [];
        if (j >= 1) { idx.push(j - 1); der.push(-sq); }
        if (j + 1 <= N - 1) { idx.push(j); der.push(sq); }
        idx.push(n - 1); der.push((-0.5 * val) / T);
        rows.push([val, idx, der]);
      }
      rows.push([Math.sqrt(T), [n - 1], [0.5 / Math.sqrt(T)]]);
      // gradient of the position of node k (or, with frac > 0, of the point
      // that fraction of the way to node k + 1) along direction (gx, gy)
      const posRow = (k, gx, gy, val, w, frac = 0) => {
        const idx = [], der = [];
        if (wantJ) {
          const dense = new Float64Array(n);
          for (const [node, share] of [[k, 1 - frac], [k + 1, frac]]) {
            if (share === 0) continue;
            for (let i = 1; i <= Math.min(node, N - 1); i++) {
              let d = gx * -sm[i - 1] + gy * cm[i - 1];
              if (i < node) d += gx * -sm[i] + gy * cm[i];
              dense[i - 1] += share * w * 0.5 * ds * d;
            }
            dense[n - 1] += share * w * (gx * (xs[node] - start.x) + gy * (ys[node] - start.y)) / T;
          }
          for (let i = 0; i < n; i++) if (dense[i] !== 0) { idx.push(i); der.push(dense[i]); }
        }
        rows.push([val, idx, der]);
      };
      const w = Math.sqrt(rho);
      const c = [xs[N] - goal.x, ys[N] - goal.y];
      posRow(N, 1, 0, w * (c[0] + lam[0] / rho), w);
      posRow(N, 0, 1, w * (c[1] + lam[1] / rho), w);
      // Clearance is imposed at three points per step, so that an obstacle
      // corner cannot be cut between nodes by more than a negligible amount.
      const g = obstacles.map(() => new Float64Array(PTS * N));
      let viol = Math.hypot(c[0], c[1]);
      for (let o = 0; o < obstacles.length; o++) {
        for (let q = 1; q < PTS * N; q++) {
          const k = Math.floor(q / PTS), frac = (q % PTS) / PTS;
          const px = frac ? xs[k] + frac * (xs[k + 1] - xs[k]) : xs[k];
          const py = frac ? ys[k] + frac * (ys[k + 1] - ys[k]) : ys[k];
          const r = rectDistance(px, py, obstacles[o]);
          g[o][q] = -r.d;
          viol = Math.max(viol, -r.d);
          const a = -r.d + mu[o][q] / rho;
          if (a > 0) posRow(k, -r.gx, -r.gy, w * a, w, frac);
        }
      }
      let f = 0;
      for (const row of rows) f += row[0] * row[0];
      return { rows, f, c, g, viol, xs, ys };
    }

    let prevCost = Infinity;
    for (let outer = 0; outer < 30; outer++) {
      let lm = 1e-4, e = evaluate(v, true);
      for (let it = 0; it < 300; it++) {
        const A = Array.from({ length: n }, () => new Array(n).fill(0));
        const b = new Array(n).fill(0);
        for (const [val, idx, der] of e.rows) {
          for (let p = 0; p < idx.length; p++) {
            b[idx[p]] -= der[p] * val;
            const row = A[idx[p]];
            for (let q = 0; q < idx.length; q++) row[idx[q]] += der[p] * der[q];
          }
        }
        let better = false, size = 0;
        while (lm < 1e10) {
          const B = A.map((row, i) => { const c = row.slice(); c[i] += lm * (c[i] + 1e-6); return c; });
          const step = solveLinear(B, b.slice());
          if (step) {
            const u = v.map((x, i) => x + step[i]);
            if (u[n - 1] > 0.05) {
              const trial = evaluate(u, false);
              if (trial.f < e.f) {
                size = e.f - trial.f;
                v = u; e = evaluate(v, true); lm = Math.max(1e-9, lm * 0.2); better = true;
                break;
              }
            }
          }
          lm *= 10;
        }
        if (!better || size < 1e-11 * e.f) break;
      }
      lam[0] += rho * e.c[0]; lam[1] += rho * e.c[1];
      for (let o = 0; o < obstacles.length; o++) {
        for (let k = 1; k < PTS * N; k++) mu[o][k] = Math.max(0, mu[o][k] + rho * e.g[o][k]);
      }
      let cost = 0;
      const ds = v[n - 1] / N;
      for (let j = 0; j < N; j++) cost += e.rows[j][0] ** 2;
      cost += v[n - 1];
      if (e.viol < 2e-4 && Math.abs(cost - prevCost) < 2e-4 * cost) break;
      prevCost = cost;
      rho = Math.min(rho * 3, 2e4);
    }

    const e = evaluate(v, false);
    if (e.viol > 5e-3) return null;
    const T = v[n - 1], ds = T / N;
    const th = (i) => (i === 0 ? thStart : i === N ? thGoal : v[i - 1]);
    const points = [];
    let bending = 0, maxKappa = 0;
    for (let i = 0; i <= N; i++) {
      const k = (th(Math.min(N, i + 1)) - th(Math.max(0, i - 1))) / (ds * (i === 0 || i === N ? 1 : 2));
      maxKappa = Math.max(maxKappa, Math.abs(k));
      points.push({ x: e.xs[i], y: e.ys[i], th: th(i), k, s: i * ds });
      if (i < N) bending += (xi * (th(i + 1) - th(i))) ** 2 / ds;
    }
    return {
      reachable: true, refined: true, points, length: T, bending, cost: T + bending,
      maxKappa, violation: e.viol
    };
  }

  // A free-space path that avoids every obstacle is also optimal among
  // obstacle-avoiding paths.
  function pathIsClear(points, obstacles) {
    return !points.some((p) => pointInRect(p.x, p.y, obstacles || [], 0));
  }

  // =========================================================================
  // W58: Bicycle tracks, non-inflectional elasticae, and Euler soliton
  // A. Ardentov, G. Bor, E. Le Donne, R. Montgomery, and Y. Sachkov,
  // "Bicycle paths, elasticae and sub-Riemannian geometry," Nonlinearity,
  // vol. 34, no. 7, pp. 4661-4683, 2021.
  //
  // Implements Lemma 5.1 (exact closed-form Euler soliton & tractrix at a = 1),
  // Eq. (10) (unit-speed sub-Riemannian bicycle geodesics for general a > 0),
  // and Lemma 3.2 (the isometric 180-deg flip involution Phi(b, f) = (b, 2b - f)).
  // =========================================================================

  function computeBicycleGeodesic(opts = {}) {
    const ell = Math.max(0.2, opts.ell ?? 1.5);
    const a = Math.max(0.25, opts.a ?? 1.0);
    const xi = opts.xi ?? 1.2;
    const halfSpan = opts.halfSpan ?? 5.4;
    const isSoliton = Math.abs(a - 1.0) < 1e-6;

    const samples = [];
    let maxWheelbaseErr = 0;
    let maxNoSkidErr = 0;
    let maxSpeedErr = 0;

    function pushPoint(t, fx, fy, th, kappa, dfx, dfy, dbx, dby) {
      const c = Math.cos(th), s = Math.sin(th);
      const bx = fx - ell * c;
      const by = fy - ell * s;
      const ffx = 2 * bx - fx; // Lemma 3.2 flip involution Phi(b, f) = (b, 2b - f)
      const ffy = 2 * by - fy;
      const wbErr = Math.abs(Math.hypot(fx - bx, fy - by) - ell);
      const nsErr = Math.abs(dbx * (fy - by) - dby * (fx - bx));
      const spErr = Math.abs(Math.hypot(dfx, dfy) - 1);
      if (wbErr > maxWheelbaseErr) maxWheelbaseErr = wbErr;
      if (nsErr > maxNoSkidErr) maxNoSkidErr = nsErr;
      if (spErr > maxSpeedErr) maxSpeedErr = spErr;
      // Steering angle phi: angle from bicycle frame v=(c,s) to front velocity df=(dfx,dfy)
      const fPar = dfx * c + dfy * s;
      const fPerp = -dfx * s + dfy * c;
      const steer = Math.atan2(fPerp, fPar);
      samples.push({
        t, fx, fy, bx, by, ffx, ffy, th, kappa, steer, dfx, dfy, dbx, dby,
        sFront: 0, sRear: 0
      });
    }

    if (isSoliton) {
      // Exact closed-form Euler soliton & tractrix (Lemma 5.1, Theorem 1.2)
      const nHalf = 220;
      const dt = halfSpan / nHalf;
      for (let i = -nHalf; i <= nHalf; i++) {
        const t = i * dt;
        const u = t / ell;
        const thU = Math.tanh(u);
        const seU = 1 / Math.cosh(u);
        const fx = t - 2 * ell * thU;
        const fy = 2 * ell * seU;
        const th = Math.atan2(seU, -thU);
        const kappa = (2 * seU) / ell;
        const dfx = 1 - 2 * seU * seU;
        const dfy = -2 * seU * thU;
        const dbx = thU * thU;
        const dby = -seU * thU;
        pushPoint(t, fx, fy, th, kappa, dfx, dfy, dbx, dby);
      }
    } else {
      // General non-inflectional elastica geodesic from Eq. (10) (wide: 0<a<1, narrow: a>1)
      // Scaled by wheelbase ell: tau = t / ell, (x, y) = ell*(xhat, yhat), kappa = khat / ell.
      function deriv(st) {
        const c = Math.cos(st[2]), s = Math.sin(st[2]);
        const k = st[3];
        return [a - k * s, k * c, k - a * s, a * k * c];
      }
      function rk4Step(st, h) {
        const k1 = deriv(st);
        const s2 = [st[0] + 0.5 * h * k1[0], st[1] + 0.5 * h * k1[1], st[2] + 0.5 * h * k1[2], st[3] + 0.5 * h * k1[3]];
        const k2 = deriv(s2);
        const s3 = [st[0] + 0.5 * h * k2[0], st[1] + 0.5 * h * k2[1], st[2] + 0.5 * h * k2[2], st[3] + 0.5 * h * k2[3]];
        const k3 = deriv(s3);
        const s4 = [st[0] + h * k3[0], st[1] + h * k3[1], st[2] + h * k3[2], st[3] + h * k3[3]];
        const k4 = deriv(s4);
        return [
          st[0] + (h / 6) * (k1[0] + 2 * k2[0] + 2 * k3[0] + k4[0]),
          st[1] + (h / 6) * (k1[1] + 2 * k2[1] + 2 * k3[1] + k4[1]),
          st[2] + (h / 6) * (k1[2] + 2 * k2[2] + 2 * k3[2] + k4[2]),
          st[3] + (h / 6) * (k1[3] + 2 * k2[3] + 2 * k3[3] + k4[3])
        ];
      }
      const st0 = [0, (1 + a) / a, Math.PI / 2, 1 + a];
      const tauMax = halfSpan / ell;
      const nHalf = 220;
      const subSteps = 4;
      const hTau = tauMax / (nHalf * subSteps);

      const negStates = new Array(nHalf);
      let st = st0.slice();
      for (let i = 1; i <= nHalf; i++) {
        for (let s = 0; s < subSteps; s++) st = rk4Step(st, -hTau);
        negStates[nHalf - i] = { t: -i * (halfSpan / nHalf), st: st.slice() };
      }
      const posStates = new Array(nHalf);
      st = st0.slice();
      for (let i = 1; i <= nHalf; i++) {
        for (let s = 0; s < subSteps; s++) st = rk4Step(st, hTau);
        posStates[i - 1] = { t: i * (halfSpan / nHalf), st: st.slice() };
      }

      const all = negStates.concat([{ t: 0, st: st0 }], posStates);
      for (let i = 0; i < all.length; i++) {
        const { t, st: cur } = all[i];
        const fx = ell * cur[0];
        const fy = ell * cur[1];
        const th = cur[2];
        const khat = cur[3];
        const kappa = khat / ell;
        const c = Math.cos(th), s = Math.sin(th);
        const dfx = a - khat * s;
        const dfy = khat * c;
        // Exact rear velocity from no-skid: db = (df . v) v = (a * cos(th)) (cos(th), sin(th))
        const vb = a * c;
        const dbx = vb * c;
        const dby = vb * s;
        pushPoint(t, fx, fy, th, kappa, dfx, dfy, dbx, dby);
      }
    }

    // Accumulate front/rear arc lengths and bending energy
    let sFront = 0, sRear = 0, bendingIntegral = 0;
    for (let i = 0; i < samples.length; i++) {
      samples[i].sFront = sFront;
      samples[i].sRear = sRear;
      if (i < samples.length - 1) {
        const p = samples[i], q = samples[i + 1];
        const dsf = Math.hypot(q.fx - p.fx, q.fy - p.fy);
        const dsb = Math.hypot(q.bx - p.bx, q.by - p.by);
        sFront += dsf;
        sRear += dsb;
        bendingIntegral += 0.5 * (p.kappa * p.kappa + q.kappa * q.kappa) * dsf;
      }
    }

    const regime = isSoliton ? 'soliton' : (a < 1 ? 'wide' : 'narrow');
    const width = a <= 1 ? 2 * ell : (2 * ell) / a;
    const kappaMin = isSoliton ? 0 : Math.abs(1 - a) / ell;
    const kappaMax = (1 + a) / ell;
    const elasticaCost = sFront + xi * xi * bendingIntegral;

    return {
      ell, a, xi, regime, isSoliton, width,
      kappaMin, kappaMax,
      frontLength: sFront,
      rearLength: sRear,
      bendingIntegral,
      elasticaCost,
      maxWheelbaseErr,
      maxNoSkidErr,
      maxSpeedErr,
      samples
    };
  }

  // Presets listed in alphabetical order (matching site convention).
  const PRESETS = [
    {
      id: 'wall',
      name: 'Around a wall',
      start: { x: -3.5, y: -1.5, th: 0.15 },
      goal: { x: 3.5, y: 1.5, th: -0.15 },
      xi: 1.2,
      obstacles: [{ x0: -0.5, y0: -6.0, x1: 0.5, y1: 1.6 }]
    },
    {
      id: 'c-curve',
      name: 'C-curve',
      start: { x: -3.2, y: -0.5, th: Math.PI / 3 },
      goal: { x: 3.2, y: -0.5, th: -Math.PI / 3 },
      xi: 1.2,
      obstacles: []
    },
    {
      id: 'corridor',
      name: 'Corridor',
      start: { x: -4.2, y: -2.8, th: 0.25 },
      goal: { x: 4.2, y: 2.8, th: 0.25 },
      xi: 1.0,
      obstacles: [
        { x0: -1.8, y0: -6.0, x1: -1.0, y1: 0.8 },
        { x0: 1.0, y0: -0.8, x1: 1.8, y1: 6.0 }
      ]
    },
    {
      id: 's-curve',
      name: 'S-curve',
      start: { x: -3.5, y: -1.8, th: 0 },
      goal: { x: 3.5, y: 1.8, th: 0 },
      xi: 1.2,
      obstacles: []
    },
    {
      id: 'u-turn',
      name: 'U-turn',
      start: { x: -2.2, y: -2.0, th: 0 },
      goal: { x: -2.2, y: 2.0, th: Math.PI },
      xi: 1.2,
      obstacles: []
    }
  ];

  return {
    HALF,
    PRESETS,
    cosineQuadrature,
    selling3D,
    buildStencils,
    solveField,
    valueAt,
    minValueGrid,
    extractPath,
    computeBicycleGeodesic,
    shoot,
    seedFromPath,
    shootIntegrate,
    pathIsClear,
    multipleShoot,
    dubinsGuesses,
    extremalSeeds,
    solveFree,
    refineConstrained
  };
})();
