// Closed Dubins tour through disks (Dubins TSP with neighborhoods), sampled,
// optional field-of-view heading cones with reversible Reeds-Shepp legs
// (Rathinam, Manyam, and Zhang, IEEE RA-L, 2019), and optional visibility
// annuli with dwell-time constraints (Peters et al., ASME JDSMC, 2019).
// No DOM access. Requires dubins-core.js, path-to-circle.js, and reeds-shepp.js.

const DTSPN = (() => {
  const TAU = 2 * Math.PI, POINTS = 8, HEADINGS = 8;

  // Shortest closed order of the disk centers (all permutations).
  function order(c) {
    let best = null;
    const d = (a, b) => Math.hypot(c[a].x - c[b].x, c[a].y - c[b].y);
    (function visit(seq, rest) {
      if (!rest.length) {
        const len = seq.reduce((s, a, i) => s + d(a, seq[(i + 1) % seq.length]), 0);
        if (!best || len < best.len) best = { seq, len };
        return;
      }
      rest.forEach((x) => visit(seq.concat(x), rest.filter((y) => y !== x)));
    })([0], c.map((_, i) => i).slice(1));
    return best.seq;
  }

  // Sampled configurations of one disk: the center and boundary points.
  function samples(c, rho) {
    const pts = [{ x: c.x, y: c.y }];
    if (rho > 0) for (let i = 0; i < POINTS; i++) pts.push({ x: c.x + rho * Math.cos(i * TAU / POINTS), y: c.y + rho * Math.sin(i * TAU / POINTS) });
    return pts.flatMap((p) => Array.from({ length: HEADINGS }, (_, h) => ({ x: p.x, y: p.y, th: h * TAU / HEADINGS })));
  }

  const leg = (a, b, r) => {
    let best = null;
    const all = PathToCircle.words(a, b, r);
    for (const word in all) if (!best || all[word].length < best.length) best = { word, ...all[word] };
    return best;
  };

  // Shortest closed tour over the samples in the given order (dynamic program).
  function solve(centers, rho, r) {
    const seq = order(centers), sets = seq.map((i) => samples(centers[i], rho)), n = sets.length;
    const tables = sets.map((set, i) => set.map((a) => sets[(i + 1) % n].map((b) => leg(a, b, r).length)));
    let best = null;
    for (let s = 0; s < sets[0].length; s++) {
      let cost = sets[0].map((_, j) => (j === s ? 0 : Infinity));
      const back = [];
      for (let i = 0; i < n; i++) {
        const next = new Array(sets[(i + 1) % n].length).fill(Infinity), from = [];
        cost.forEach((v, j) => {
          if (v === Infinity) return;
          tables[i][j].forEach((len, k) => { if (v + len < next[k]) { next[k] = v + len; from[k] = j; } });
        });
        cost = next; back.push(from);
      }
      if (!best || cost[s] < best.length) {
        const idx = [];
        let k = s;
        for (let i = n - 1; i >= 0; i--) { k = back[i][k]; idx[i] = k; }
        best = { length: cost[s], poses: idx.map((j, i) => sets[i][j]) };
      }
    }
    best.legs = best.poses.map((a, i) => ({ start: a, ...leg(a, best.poses[(i + 1) % n], r) }));
    best.order = seq;
    return best;
  }

  // ------------------------------------------------------------------
  // Reeds-Shepp Interval Problem (RSIP) and FOV-constrained closed tour
  // (Rathinam, Manyam, and Zhang, IEEE RA-L, 2019, Theorem 1 & Sec. VI).
  // ------------------------------------------------------------------
  const PI = Math.PI;
  const RS_SWAP = { L: 'R', R: 'L', S: 'S' };
  const modPi = (a) => {
    a = ((a % TAU) + TAU) % TAU;
    return a > PI ? a - TAU : a;
  };
  const mod2piSnap = (a) => {
    a = ((a % TAU) + TAU) % TAU;
    return TAU - a < 1e-10 ? 0 : a;
  };
  const inCone = (th, iv) => iv.half >= PI - 1e-9 || Math.abs(modPi(th - iv.mid)) <= iv.half;

  function endRS(segs) {
    let x = 0, y = 0, th = 0;
    for (const [l, s] of segs) {
      if (l === 'S') { x += s * Math.cos(th); y += s * Math.sin(th); }
      else {
        const k = l === 'L' ? 1 : -1;
        x += k * (Math.sin(th + k * s) - Math.sin(th));
        y -= k * (Math.cos(th + k * s) - Math.cos(th));
        th += k * s;
      }
    }
    return [x, y, th];
  }

  function reverseSegs(segs) {
    return segs.slice().reverse().map(([l, s]) => [l, -s]);
  }

  function segsWord(segs) {
    return segs.map(([l, q]) => l + (q > 0 ? '+' : '-')).join(' ');
  }

  function rsShortest(a, b, r) {
    const cands = ReedsShepp.candidates(a, b, r);
    return cands[0] || { word: '', length: 0, segs: [] };
  }

  // Cases 6 & 9 of Theorem 1 (Table II): fixed start heading th1, free end
  // heading inside interval iv2. Sufficient family: C S, C|C, C C|C, C|C_{pi/2} S.
  function rsipFixedStart(p1, th1, p2, iv2, r) {
    const c = Math.cos(th1), s = Math.sin(th1);
    const x0 = (c * (p2.x - p1.x) + s * (p2.y - p1.y)) / r;
    const y0 = (-s * (p2.x - p1.x) + c * (p2.y - p1.y)) / r;
    let best = null;

    function consider(baseSegs, flip, refl) {
      const tSegs = [];
      for (const [l, q] of baseSegs) {
        if (Math.abs(q) > 1e-10) tSegs.push([refl > 0 ? l : RS_SWAP[l], flip * q]);
      }
      const [ex, ey, eth] = endRS(tSegs);
      if (Math.hypot(ex - x0, ey - y0) > 1e-6) return;
      const th2 = modPi(th1 + eth);
      if (!inCone(th2, iv2)) return;
      const len = r * tSegs.reduce((acc, [, q]) => acc + Math.abs(q), 0);
      if (!best || len < best.length) {
        best = { length: len, th1: modPi(th1), th2, segs: tSegs };
      }
    }

    for (const flip of [1, -1]) {
      for (const refl of [1, -1]) {
        const x = flip * x0, y = refl * y0;
        const vx = x, vy = y - 1;
        const rho2 = vx * vx + vy * vy, rho = Math.sqrt(rho2);
        const gamma = Math.atan2(vy, vx);

        // 1. L+(a) S+(d)
        if (rho >= 1 - 1e-10) {
          const d = Math.sqrt(Math.max(0, rho2 - 1));
          const a = mod2piSnap(gamma + Math.atan2(1, d));
          if (a <= PI + 1e-9) consider([['L', a], ['S', d]], flip, refl);
        }

        // 2. L+(a) R-(b)
        if (rho >= 1 - 1e-10 && rho <= 3 + 1e-10) {
          const cosA = Math.max(-1, Math.min(1, (rho2 + 3) / (4 * Math.max(rho, 1e-12))));
          const alpha = Math.acos(cosA);
          for (const sgn of [1, -1]) {
            const a = mod2piSnap(gamma + sgn * alpha + PI / 2);
            if (a <= PI + 1e-9) {
              const c2x = 2 * Math.sin(a), c2y = 1 - 2 * Math.cos(a);
              const phi = Math.atan2(c2x - x, y - c2y);
              const b = mod2piSnap(phi - a);
              if (b <= PI + 1e-9) consider([['L', a], ['R', -b]], flip, refl);
            }
          }
        }

        // 3. L+(a) R+(b) L-(b)
        if (rho2 >= 0.5 - 1e-10 && rho2 <= 5 + 1e-10) {
          const rad = Math.sqrt(Math.max(0, 2 * rho2 - 1));
          for (const sgn of [1, -1]) {
            const cosB = (3 + sgn * rad) / 4;
            if (cosB >= -1e-10 && cosB <= 1 + 1e-10) {
              const b = Math.acos(Math.max(0, Math.min(1, cosB)));
              const re = -1 + 2 * (1 - cosB) * cosB;
              const im = -2 * (1 - cosB) * Math.sin(b);
              const a = mod2piSnap(gamma - Math.atan2(im, re) - PI / 2);
              if (a <= PI + 1e-9) consider([['L', a], ['R', b], ['L', -b]], flip, refl);
            }
          }
        }

        // 4. L+(a) R-(pi/2) S-(d)
        if (rho2 >= 5 - 1e-10) {
          const d = Math.sqrt(Math.max(0, rho2 - 1)) - 2;
          if (d >= -1e-10) {
            const dd = Math.max(0, d);
            const a = mod2piSnap(gamma - Math.atan2(-(2 + dd), -1));
            if (a <= PI + 1e-9) consider([['L', a], ['R', -PI / 2], ['S', -dd]], flip, refl);
          }
        }
      }
    }
    return best;
  }

  // Exact Reeds-Shepp Interval Problem between (p1, iv1) and (p2, iv2),
  // where each interval is { mid, half } with half in [0, pi].
  // Optional precomputed boundary table corners = [[c00, c01], [c10, c11]].
  function rsip(p1, iv1, p2, iv2, r, corners) {
    let best = null;
    const upd = (cand) => { if (cand && (!best || cand.length < best.length)) best = cand; };
    const dx = (p2.x - p1.x) / r, dy = (p2.y - p1.y) / r;
    const D = Math.hypot(dx, dy);

    if (D < 1e-10) {
      const probes = [iv1.mid, iv2.mid, iv1.mid - iv1.half, iv1.mid + iv1.half, iv2.mid - iv2.half, iv2.mid + iv2.half];
      for (const th of probes) {
        if (inCone(th, iv1) && inCone(th, iv2)) {
          return { length: 0, th1: modPi(th), th2: modPi(th), segs: [], word: '' };
        }
      }
    }

    const psi = Math.atan2(dy, dx);

    // Case 5 (Table II): Interior-Interior { S, l|l, r|r, l_{pi/2}|l_{pi/2} S }
    for (const sign of [1, -1]) {
      const th = modPi(sign > 0 ? psi : psi + PI);
      if (inCone(th, iv1) && inCone(th, iv2)) {
        upd({ length: r * D, th1: th, th2: th, segs: D > 1e-10 ? [['S', sign * D]] : [] });
      }
    }
    if (D <= 2 + 1e-10) {
      const b = Math.acos(Math.max(-1, Math.min(1, 1 - D / 2)));
      const sym = [
        [psi + PI / 2 - b, psi + PI / 2 + b, [['L', b], ['R', -b]]],
        [psi - PI / 2 - b, psi - PI / 2 + b, [['R', -b], ['L', b]]],
        [psi - PI / 2 + b, psi - PI / 2 - b, [['R', b], ['L', -b]]],
        [psi + PI / 2 + b, psi + PI / 2 - b, [['L', -b], ['R', b]]],
      ];
      for (const [t1, t2, segs] of sym) {
        const m1 = modPi(t1), m2 = modPi(t2);
        if (inCone(m1, iv1) && inCone(m2, iv2)) {
          upd({ length: 2 * r * b, th1: m1, th2: m2, segs: b > 1e-10 ? segs : [] });
        }
      }
    }
    if (D >= 2 - 1e-10) {
      const d = Math.max(0, D - 2);
      const sym = [
        [psi, psi + PI, [['L', PI / 2], ['R', -PI / 2], ['S', -d]]],
        [psi + PI, psi, [['R', -PI / 2], ['L', PI / 2], ['S', d]]],
      ];
      for (const [t1, t2, segs] of sym) {
        const m1 = modPi(t1), m2 = modPi(t2);
        if (inCone(m1, iv1) && inCone(m2, iv2)) {
          upd({ length: r * (PI + d), th1: m1, th2: m2, segs: segs.filter(([, q]) => Math.abs(q) > 1e-10) });
        }
      }
    }

    const b1 = iv1.half >= PI - 1e-9 ? [] : (iv1.half < 1e-11 ? [iv1.mid] : [iv1.mid - iv1.half, iv1.mid + iv1.half]);
    const b2 = iv2.half >= PI - 1e-9 ? [] : (iv2.half < 1e-11 ? [iv2.mid] : [iv2.mid - iv2.half, iv2.mid + iv2.half]);

    // Cases 1-4 (Table II): Boundary-Boundary
    for (let i1 = 0; i1 < b1.length; i1++) {
      for (let i2 = 0; i2 < b2.length; i2++) {
        const res = corners ? corners[i1][i2] : rsShortest({ x: p1.x, y: p1.y, th: b1[i1] }, { x: p2.x, y: p2.y, th: b2[i2] }, r);
        upd({ length: res.length, th1: modPi(b1[i1]), th2: modPi(b2[i2]), segs: res.segs });
      }
    }

    // Cases 6 & 9 (Table II): Fixed start boundary, free end interior
    for (let i1 = 0; i1 < b1.length; i1++) {
      upd(rsipFixedStart(p1, b1[i1], p2, iv2, r));
    }

    // Cases 7 & 8 (Table II): Free start interior, fixed end boundary
    for (let i2 = 0; i2 < b2.length; i2++) {
      const rev = rsipFixedStart(p2, b2[i2], p1, iv1, r);
      if (rev) upd({ length: rev.length, th1: rev.th2, th2: rev.th1, segs: reverseSegs(rev.segs) });
    }

    if (best) best.word = segsWord(best.segs);
    return best;
  }

  // Count total cusps (direction reversals) and their world positions along a closed tour.
  function countCusps(legs, r) {
    const pts = [];
    const firstSign = [], lastSign = [];
    for (let li = 0; li < legs.length; li++) {
      const leg = legs[li];
      let { x, y, th } = leg.start;
      let fS = 0, prevS = 0;
      for (const [l, s] of leg.segs) {
        if (Math.abs(s) <= 1e-10) continue;
        const sgn = s > 0 ? 1 : -1;
        if (fS === 0) fS = sgn;
        else if (sgn !== prevS) pts.push({ x, y });
        if (l === 'S') { x += s * r * Math.cos(th); y += s * r * Math.sin(th); }
        else {
          const k = l === 'L' ? 1 : -1;
          x += k * r * (Math.sin(th + k * s) - Math.sin(th));
          y -= k * r * (Math.cos(th + k * s) - Math.cos(th));
          th += k * s;
        }
        prevS = sgn;
      }
      firstSign.push(fS);
      lastSign.push(prevS);
    }
    for (let li = 0; li < legs.length; li++) {
      const next = (li + 1) % legs.length;
      if (lastSign[li] !== 0 && firstSign[next] !== 0 && lastSign[li] !== firstSign[next]) {
        pts.push({ x: legs[next].start.x, y: legs[next].start.y });
      }
    }
    return { count: pts.length, points: pts };
  }

  // Partition each waypoint's FOV interval [th - half, th + half] into k sub-intervals.
  function makeSubIntervals(waypoints, halfAngle, k) {
    return waypoints.map((w) => {
      const center = w.th || 0;
      if (halfAngle <= 1e-11) {
        return { bounds: [center], ivs: [{ mid: modPi(center), half: 0 }] };
      }
      if (k <= 1 && halfAngle >= PI - 1e-9) {
        return { bounds: [center], ivs: [{ mid: modPi(center), half: halfAngle }] };
      }
      const bounds = [];
      for (let j = 0; j <= k; j++) bounds.push(center - halfAngle + (2 * halfAngle * j) / k);
      const ivs = [];
      const subHalf = halfAngle / k;
      for (let m = 0; m < k; m++) {
        ivs.push({ mid: modPi(0.5 * (bounds[m] + bounds[m + 1])), half: subHalf });
      }
      return { bounds, ivs };
    });
  }

  // Precompute pairwise RSIP edge table for all ordered waypoint pairs and sub-intervals.
  function buildRsipTables(waypoints, parts, r) {
    const n = waypoints.length;
    const edges = Array.from({ length: n }, () => new Array(n));
    for (let i = 0; i < n; i++) {
      for (let j = i + 1; j < n; j++) {
        const pi = waypoints[i], pj = waypoints[j];
        const bi = parts[i].bounds, bj = parts[j].bounds;
        const ivi = parts[i].ivs, ivj = parts[j].ivs;
        const ki = ivi.length, kj = ivj.length;
        const bb = Array.from({ length: bi.length }, (_, a) =>
          Array.from({ length: bj.length }, (_, b) =>
            rsShortest({ x: pi.x, y: pi.y, th: bi[a] }, { x: pj.x, y: pj.y, th: bj[b] }, r)
          )
        );
        const fwd = Array.from({ length: ki }, () => new Array(kj));
        const bwd = Array.from({ length: kj }, () => new Array(ki));
        for (let m = 0; m < ki; m++) {
          for (let p = 0; p < kj; p++) {
            const cMat = bi.length > 1 && bj.length > 1
              ? [[bb[m][p], bb[m][p + 1]], [bb[m + 1][p], bb[m + 1][p + 1]]]
              : [[bb[0][0]]];
            const res = rsip(pi, ivi[m], pj, ivj[p], r, cMat);
            fwd[m][p] = res;
            bwd[p][m] = { length: res.length, th1: res.th2, th2: res.th1, segs: reverseSegs(res.segs) };
          }
        }
        edges[i][j] = fwd;
        edges[j][i] = bwd;
      }
    }
    return edges;
  }

  // Step 4: Convert a sequence and lower-bound sub-interval assignment into a feasible
  // closed Reeds-Shepp tour with continuous headings inside every waypoint cone.
  function feasibleOnSequence(waypoints, seq, halfAngle, r, lbAngles, parts) {
    const n = seq.length;
    // Collect candidate headings per waypoint strictly inside its FOV cone.
    const cands = seq.map((w, t) => {
      const wp = waypoints[w], center = wp.th || 0;
      if (halfAngle <= 1e-11) return [modPi(center)];
      const raw = [];
      if (lbAngles) { raw.push(lbAngles[t].a, lbAngles[t].d); }
      raw.push(center);
      if (parts) parts[w].bounds.forEach((b) => raw.push(b));
      const prev = waypoints[seq[(t + n - 1) % n]];
      const next = waypoints[seq[(t + 1) % n]];
      const pIn = Math.atan2(wp.y - prev.y, wp.x - prev.x);
      const pOut = Math.atan2(next.y - wp.y, next.x - wp.x);
      raw.push(pIn, pIn + PI, pOut, pOut + PI);
      const iv = { mid: modPi(center), half: halfAngle };
      const uniq = [];
      for (const a of raw) {
        const ma = modPi(a);
        if (!inCone(ma, iv)) continue;
        if (!uniq.some((u) => Math.abs(modPi(u - ma)) < 1e-4)) uniq.push(ma);
      }
      return uniq.length ? uniq : [modPi(center)];
    });

    // Exact cyclic DP over the candidate headings along seq.
    const costTab = seq.map((w, t) => {
      const p1 = waypoints[w], p2 = waypoints[seq[(t + 1) % n]];
      const c1 = cands[t], c2 = cands[(t + 1) % n];
      return c1.map((t1) => c2.map((t2) => rsShortest({ x: p1.x, y: p1.y, th: t1 }, { x: p2.x, y: p2.y, th: t2 }, r).length));
    });

    let bestLen = Infinity, bestIdx = null;
    const m0Count = cands[0].length;
    for (let s = 0; s < m0Count; s++) {
      let dp = new Array(m0Count).fill(Infinity);
      dp[s] = 0;
      const back = [];
      for (let t = 0; t < n; t++) {
        const nextCount = cands[(t + 1) % n].length;
        const nextDp = new Array(nextCount).fill(Infinity);
        const from = new Array(nextCount).fill(-1);
        for (let j = 0; j < dp.length; j++) {
          if (dp[j] === Infinity) continue;
          const row = costTab[t][j];
          for (let k = 0; k < nextCount; k++) {
            const v = dp[j] + row[k];
            if (v < nextDp[k]) { nextDp[k] = v; from[k] = j; }
          }
        }
        dp = nextDp;
        back.push(from);
      }
      if (dp[s] < bestLen) {
        bestLen = dp[s];
        const idx = new Array(n);
        let cur = s;
        for (let t = n - 1; t >= 0; t--) { cur = back[t][cur]; idx[t] = cur; }
        bestIdx = idx;
      }
    }

    // Continuous golden-section coordinate refinement strictly inside each cone.
    const offsets = bestIdx.map((idx, t) => {
      const center = waypoints[seq[t]].th || 0;
      return Math.max(-halfAngle, Math.min(halfAngle, modPi(cands[t][idx] - center)));
    });
    if (halfAngle > 1e-11 && n >= 2) {
      const PHI = 0.5 * (Math.sqrt(5) - 1);
      const stepWin = Math.min(halfAngle, PI / 4);
      for (let sweep = 0; sweep < 4; sweep++) {
        const win = stepWin * Math.pow(0.45, sweep);
        for (let t = 0; t < n; t++) {
          const wPrev = waypoints[seq[(t + n - 1) % n]];
          const wCur = waypoints[seq[t]];
          const wNext = waypoints[seq[(t + 1) % n]];
          const thPrev = (wPrev.th || 0) + offsets[(t + n - 1) % n];
          const thNext = (wNext.th || 0) + offsets[(t + 1) % n];
          const center = wCur.th || 0;
          const evalOff = (u) => {
            const th = center + u;
            return rsShortest({ x: wPrev.x, y: wPrev.y, th: thPrev }, { x: wCur.x, y: wCur.y, th }, r).length
              + rsShortest({ x: wCur.x, y: wCur.y, th }, { x: wNext.x, y: wNext.y, th: thNext }, r).length;
          };
          let bestU = offsets[t], bestF = evalOff(bestU);
          let lo = Math.max(-halfAngle, bestU - win);
          let hi = Math.min(halfAngle, bestU + win);
          let c1 = hi - PHI * (hi - lo), c2 = lo + PHI * (hi - lo);
          let f1 = evalOff(c1), f2 = evalOff(c2);
          for (let it = 0; it < 14; it++) {
            if (f1 < f2) { hi = c2; c2 = c1; f2 = f1; c1 = hi - PHI * (hi - lo); f1 = evalOff(c1); }
            else { lo = c1; c1 = c2; f1 = f2; c2 = lo + PHI * (hi - lo); f2 = evalOff(c2); }
          }
          const candU = Math.max(-halfAngle, Math.min(halfAngle, 0.5 * (lo + hi)));
          const candF = evalOff(candU);
          if (candF < bestF) offsets[t] = candU;
        }
      }
    }

    const poses = seq.map((w, t) => {
      const wp = waypoints[w];
      const u = Math.max(-halfAngle, Math.min(halfAngle, offsets[t]));
      return { x: wp.x, y: wp.y, th: modPi((wp.th || 0) + u), wpIndex: w };
    });
    const legs = poses.map((a, t) => {
      const b = poses[(t + 1) % n];
      const res = rsShortest(a, b, r);
      return { start: a, end: b, word: res.word, length: res.length, segs: res.segs };
    });
    const length = legs.reduce((acc, l) => acc + l.length, 0);
    const cuspInfo = countCusps(legs, r);
    return { order: seq.slice(), poses, legs, length, cusps: cuspInfo.count, cuspPoints: cuspInfo.points };
  }

  // Variant 1 (closed tour on a fixed visiting sequence seq): computes both the
  // Algorithm Approx lower bound and feasible upper-bounding Reeds-Shepp tour.
  function solveFovFixedOrder(waypoints, seq, halfAngle, r, opts) {
    const n = seq.length;
    const half = Math.max(0, Math.min(PI, halfAngle));
    const k = half <= 1e-11 ? 1 : ((opts && opts.subIntervals) || (half <= PI / 2 ? 8 : 12));
    const parts = makeSubIntervals(waypoints, half, k);
    const edges = buildRsipTables(waypoints, parts, r);

    let lb = Infinity, bestSubs = null;
    for (let s = 0; s < k; s++) {
      let dp = new Array(k).fill(Infinity);
      dp[s] = 0;
      const back = [];
      for (let t = 0; t < n; t++) {
        const u = seq[t], v = seq[(t + 1) % n];
        const nextDp = new Array(k).fill(Infinity);
        const from = new Array(k).fill(-1);
        for (let m = 0; m < k; m++) {
          if (dp[m] === Infinity) continue;
          const row = edges[u][v][m];
          for (let p = 0; p < k; p++) {
            const val = dp[m] + row[p].length;
            if (val < nextDp[p]) { nextDp[p] = val; from[p] = m; }
          }
        }
        dp = nextDp;
        back.push(from);
      }
      if (dp[s] < lb) {
        lb = dp[s];
        const subs = new Array(n);
        let cur = s;
        for (let t = n - 1; t >= 0; t--) { cur = back[t][cur]; subs[t] = cur; }
        bestSubs = subs;
      }
    }

    const lbLegs = seq.map((u, t) => {
      const v = seq[(t + 1) % n];
      const e = edges[u][v][bestSubs[t]][bestSubs[(t + 1) % n]];
      return { start: { x: waypoints[u].x, y: waypoints[u].y, th: e.th1 }, end: { x: waypoints[v].x, y: waypoints[v].y, th: e.th2 }, length: e.length, segs: e.segs };
    });
    const lbAngles = seq.map((_, t) => ({ a: lbLegs[(t + n - 1) % n].end.th, d: lbLegs[t].start.th }));
    const feas = feasibleOnSequence(waypoints, seq, half, r, lbAngles, parts);
    return { ...feas, lowerBound: lb, lbLegs, subIntervals: k, deltaTheta: k > 0 ? (2 * half) / k : 0 };
  }

  // Variant 2 (closed tour, unspecified visiting sequence): Algorithm Approx
  // (Rathinam, Manyam, and Zhang, 2019, Sec. VI.A) solving the One-in-a-Set TSP
  // lower bound exactly via Held-Karp DP, followed by feasible tour construction.
  function solveFovTour(waypoints, halfAngle, r, opts) {
    const t0 = typeof performance !== 'undefined' ? performance.now() : 0;
    const n = waypoints.length;
    const half = Math.max(0, Math.min(PI, halfAngle));
    if (n <= 1) {
      const p = n ? [{ x: waypoints[0].x, y: waypoints[0].y, th: modPi(waypoints[0].th || 0), wpIndex: 0 }] : [];
      return { order: n ? [0] : [], poses: p, legs: [], length: 0, lowerBound: 0, lbLegs: [], cusps: 0, cuspPoints: [], subIntervals: 1, deltaTheta: 0, solveMs: 0 };
    }
    const kDef = half <= 1e-11 ? 1 : (n <= 5 ? 16 : (n <= 7 ? 8 : 4));
    const k = half <= 1e-11 ? 1 : ((opts && opts.subIntervals) || kDef);
    const parts = makeSubIntervals(waypoints, half, k);
    const edges = buildRsipTables(waypoints, parts, r);

    let lb = Infinity, bestSeq = null, bestSubs = null;
    if (n === 2) {
      for (let m0 = 0; m0 < k; m0++) {
        for (let m1 = 0; m1 < k; m1++) {
          const cost = edges[0][1][m0][m1].length + edges[1][0][m1][m0].length;
          if (cost < lb) { lb = cost; bestSeq = [0, 1]; bestSubs = [m0, m1]; }
        }
      }
    } else {
      const rem = n - 1;
      const maskCount = 1 << rem;
      const strideW = k;
      const strideM = rem * strideW;
      const dp = new Float64Array(maskCount * strideM);
      const parentW = new Int8Array(maskCount * strideM);
      const parentS = new Int8Array(maskCount * strideM);
      const fullMask = maskCount - 1;

      for (let m0 = 0; m0 < k; m0++) {
        dp.fill(Infinity);
        for (let u = 0; u < rem; u++) {
          const mask = 1 << u;
          const base = mask * strideM + u * strideW;
          const row = edges[0][u + 1][m0];
          for (let mu = 0; mu < k; mu++) {
            dp[base + mu] = row[mu].length;
            parentW[base + mu] = -1;
            parentS[base + mu] = m0;
          }
        }
        for (let mask = 1; mask < maskCount; mask++) {
          if ((mask & (mask - 1)) === 0) continue;
          for (let v = 0; v < rem; v++) {
            const vBit = 1 << v;
            if (!(mask & vBit)) continue;
            const prevMask = mask ^ vBit;
            const dstBase = mask * strideM + v * strideW;
            for (let u = 0; u < rem; u++) {
              if (!(prevMask & (1 << u))) continue;
              const srcBase = prevMask * strideM + u * strideW;
              const tab = edges[u + 1][v + 1];
              for (let mu = 0; mu < k; mu++) {
                const baseVal = dp[srcBase + mu];
                if (baseVal === Infinity) continue;
                const row = tab[mu];
                for (let mv = 0; mv < k; mv++) {
                  const cand = baseVal + row[mv].length;
                  if (cand < dp[dstBase + mv]) {
                    dp[dstBase + mv] = cand;
                    parentW[dstBase + mv] = u;
                    parentS[dstBase + mv] = mu;
                  }
                }
              }
            }
          }
        }
        for (let u = 0; u < rem; u++) {
          const base = fullMask * strideM + u * strideW;
          const retTab = edges[u + 1][0];
          for (let mu = 0; mu < k; mu++) {
            const total = dp[base + mu] + retTab[mu][m0].length;
            if (total < lb) {
              lb = total;
              const seq = new Array(n);
              const subs = new Array(n);
              seq[0] = 0; subs[0] = m0;
              let curMask = fullMask, curU = u, curS = mu;
              for (let pos = n - 1; pos >= 1; pos--) {
                seq[pos] = curU + 1;
                subs[pos] = curS;
                const idx = curMask * strideM + curU * strideW + curS;
                const pU = parentW[idx], pS = parentS[idx];
                curMask ^= (1 << curU);
                curU = pU;
                curS = pS;
              }
              bestSeq = seq;
              bestSubs = subs;
            }
          }
        }
      }
    }

    const lbLegs = bestSeq.map((u, t) => {
      const v = bestSeq[(t + 1) % n];
      const e = edges[u][v][bestSubs[t]][bestSubs[(t + 1) % n]];
      return { start: { x: waypoints[u].x, y: waypoints[u].y, th: e.th1 }, end: { x: waypoints[v].x, y: waypoints[v].y, th: e.th2 }, length: e.length, segs: e.segs };
    });
    const lbAngles = bestSeq.map((_, t) => ({ a: lbLegs[(t + n - 1) % n].end.th, d: lbLegs[t].start.th }));
    let bestFeas = feasibleOnSequence(waypoints, bestSeq, half, r, lbAngles, parts);

    // Also check reversed lower-bound order and Euclidean TSP order (both directions).
    if (n >= 3 && n <= 8) {
      const euSeq = order(waypoints);
      const revBest = [bestSeq[0]].concat(bestSeq.slice(1).reverse());
      const revEu = [euSeq[0]].concat(euSeq.slice(1).reverse());
      const seen = new Set([bestSeq.join(',')]);
      for (const candSeq of [revBest, euSeq, revEu]) {
        const key = candSeq.join(',');
        if (seen.has(key)) continue;
        seen.add(key);
        const alt = feasibleOnSequence(waypoints, candSeq, half, r, null, parts);
        if (alt.length < bestFeas.length) bestFeas = alt;
      }
    }

    const solveMs = typeof performance !== 'undefined' ? performance.now() - t0 : 0;
    return {
      ...bestFeas,
      lowerBound: lb,
      lbLegs,
      subIntervals: k,
      deltaTheta: k > 0 ? (2 * half) / k : 0,
      solveMs,
    };
  }

  // ------------------------------------------------------------------
  // Visibility annuli with dwell-time constraints (Peters et al., 2019).
  // Each target defines an annulus rMin <= ||p - c_i|| <= rMax and requires
  // a continuous curvature-bounded dwell segment of length >= dwellLen
  // inside that annulus, coupled via exact planar Dubins transit legs.
  // ------------------------------------------------------------------
  function maxArcDwellInAnnulus(rMin, rMax, r) {
    if (rMax <= rMin + 1e-12 || r <= 1e-12) return 0;
    if (r <= rMax + 1e-12) return Infinity;
    const r0Star = r - Math.sqrt(Math.max(0, r * r - rMax * rMax));
    if (r0Star >= rMin - 1e-12) {
      return 2 * r * Math.asin(Math.min(1, rMax / r));
    }
    const cosPhi = 1 - (rMax * rMax - rMin * rMin) / (2 * r * (r - rMin));
    return 2 * r * Math.acos(Math.max(-1, Math.min(1, cosPhi)));
  }

  function grazingR0Bounds(rMin, rMax, dwellLen, r) {
    const phi = dwellLen / (2 * r);
    if (phi > PI / 2 + 1e-11) return null;
    const sinPhi = Math.sin(phi);
    const disc = rMax * rMax - r * r * sinPhi * sinPhi;
    if (disc < -1e-10) return null;
    const sq = Math.sqrt(Math.max(0, disc));
    const rc = r * (1 - Math.cos(phi));
    const lo = Math.max(rMin, rc - sq);
    const hi = Math.min(rMax, rc + sq);
    if (lo > hi + 1e-9) return null;
    if (lo > hi) {
      const mid = 0.5 * (lo + hi);
      return { lo: mid, hi: mid };
    }
    return { lo, hi };
  }

  function makeDwellCandidate(center, kind, param, alpha, dir, dwellLen, r) {
    if (kind === 'concentric') {
      const R = param;
      const angle0 = alpha;
      const dAngle = dir * (dwellLen / R);
      const angle1 = angle0 + dAngle;
      const entry = {
        x: center.x + R * Math.cos(angle0),
        y: center.y + R * Math.sin(angle0),
        th: DubinsCore.mod2pi(angle0 + dir * PI / 2),
      };
      const exit = {
        x: center.x + R * Math.cos(angle1),
        y: center.y + R * Math.sin(angle1),
        th: DubinsCore.mod2pi(angle1 + dir * PI / 2),
      };
      return {
        kind, type: 'arc', targetCenter: center,
        arcCenter: { x: center.x, y: center.y },
        R, r0: R, alpha, dir, angle0, dAngle, length: dwellLen, entry, exit,
      };
    }
    if (kind === 'grazing') {
      const r0 = param;
      const phi = dwellLen / (2 * r);
      const ox = center.x - (r - r0) * Math.cos(alpha);
      const oy = center.y - (r - r0) * Math.sin(alpha);
      const angle0 = alpha - dir * phi;
      const dAngle = dir * (2 * phi);
      const angle1 = alpha + dir * phi;
      const entry = {
        x: ox + r * Math.cos(angle0),
        y: oy + r * Math.sin(angle0),
        th: DubinsCore.mod2pi(angle0 + dir * PI / 2),
      };
      const exit = {
        x: ox + r * Math.cos(angle1),
        y: oy + r * Math.sin(angle1),
        th: DubinsCore.mod2pi(angle1 + dir * PI / 2),
      };
      return {
        kind, type: 'arc', targetCenter: center,
        arcCenter: { x: ox, y: oy },
        R: r, r0, alpha, dir, angle0, dAngle, length: dwellLen, entry, exit,
      };
    }
    // Straight tangent chord staying strictly within [rMin, rMax].
    const r0 = param;
    const th = DubinsCore.mod2pi(alpha + dir * PI / 2);
    const mx = center.x + r0 * Math.cos(alpha);
    const my = center.y + r0 * Math.sin(alpha);
    const halfL = 0.5 * dwellLen;
    const ux = Math.cos(th), uy = Math.sin(th);
    const entry = { x: mx - halfL * ux, y: my - halfL * uy, th };
    const exit = { x: mx + halfL * ux, y: my + halfL * uy, th };
    return {
      kind: 'chord', type: 'line', targetCenter: center,
      arcCenter: null, R: Infinity, r0, alpha, dir,
      angle0: alpha, dAngle: 0, length: dwellLen, entry, exit,
    };
  }

  function sampleDwell(dwell, step = 0.04) {
    const pts = [];
    if (dwell.type === 'line') {
      const n = Math.max(2, Math.ceil(dwell.length / step));
      for (let i = 0; i <= n; i++) {
        const u = i / n;
        pts.push({
          x: dwell.entry.x + u * (dwell.exit.x - dwell.entry.x),
          y: dwell.entry.y + u * (dwell.exit.y - dwell.entry.y),
          th: dwell.entry.th,
        });
      }
      return pts;
    }
    const n = Math.max(6, Math.ceil(dwell.length / step));
    const cx = dwell.arcCenter.x, cy = dwell.arcCenter.y, R = dwell.R;
    for (let i = 0; i <= n; i++) {
      const ang = dwell.angle0 + (i / n) * dwell.dAngle;
      pts.push({
        x: cx + R * Math.cos(ang),
        y: cy + R * Math.sin(ang),
        th: DubinsCore.mod2pi(ang + dwell.dir * PI / 2),
      });
    }
    return pts;
  }

  function dubinsLegExact(a, b, r) {
    if (Math.hypot(b.x - a.x, b.y - a.y) < 1e-12 && Math.abs(modPi(b.th - a.th)) < 1e-12) {
      return { start: a, end: b, word: 'LSL', tpq: [0, 0, 0], length: 0 };
    }
    const sp = DubinsCore.shortestPath(a, b, r);
    return { start: a, end: b, word: sp.word, tpq: sp.tpq, length: sp.length };
  }

  function buildDwellCandidates(center, rMin, rMax, dwellLen, r, nAngles) {
    const cands = [];
    if (r <= rMax + 1e-12) {
      const rLo = Math.min(rMax, Math.max(r, rMin));
      const rHi = rMax;
      const radii = rHi - rLo > 0.05 ? [rLo, rHi] : [0.5 * (rLo + rHi)];
      for (const R of radii) {
        for (let j = 0; j < nAngles; j++) {
          const alpha = (j * TAU) / nAngles;
          cands.push(makeDwellCandidate(center, 'concentric', R, alpha, 1, dwellLen, r));
          cands.push(makeDwellCandidate(center, 'concentric', R, alpha, -1, dwellLen, r));
        }
      }
    } else {
      const bounds = grazingR0Bounds(rMin, rMax, dwellLen, r);
      if (bounds) {
        const radii = bounds.hi - bounds.lo > 0.05 ? [bounds.lo, bounds.hi] : [0.5 * (bounds.lo + bounds.hi)];
        for (const r0 of radii) {
          for (let j = 0; j < nAngles; j++) {
            const alpha = (j * TAU) / nAngles;
            cands.push(makeDwellCandidate(center, 'grazing', r0, alpha, 1, dwellLen, r));
            cands.push(makeDwellCandidate(center, 'grazing', r0, alpha, -1, dwellLen, r));
          }
        }
      }
    }
    const maxChord = 2 * Math.sqrt(Math.max(0, rMax * rMax - rMin * rMin));
    if (dwellLen <= maxChord - 1e-7) {
      const nChord = Math.min(8, nAngles);
      for (let j = 0; j < nChord; j++) {
        const alpha = (j * TAU) / nChord;
        cands.push(makeDwellCandidate(center, 'chord', rMin, alpha, 1, dwellLen, r));
        cands.push(makeDwellCandidate(center, 'chord', rMin, alpha, -1, dwellLen, r));
      }
    }
    return cands;
  }

  function verifyAnnulusTour(sol, centers, rMin, rMax, dwellLen, r) {
    if (!sol || !sol.feasible) {
      return {
        ok: false, countOk: 0, total: centers.length,
        maxRadialViolation: Infinity, maxCurvatureViolation: Infinity,
        maxLengthDeficit: Infinity, maxG1PosErr: Infinity, maxG1AngErr: Infinity,
      };
    }
    const n = sol.dwells.length;
    let countOk = 0;
    let maxRadialViolation = 0;
    let maxCurvatureViolation = 0;
    let maxLengthDeficit = 0;
    let maxG1PosErr = 0;
    let maxG1AngErr = 0;

    for (let t = 0; t < n; t++) {
      const d = sol.dwells[t];
      const c = centers[sol.order[t]];
      const pts = sampleDwell(d, Math.max(0.005, d.length / 200));
      let segRadViol = 0;
      for (const p of pts) {
        const dist = Math.hypot(p.x - c.x, p.y - c.y);
        segRadViol = Math.max(segRadViol, rMin - dist, dist - rMax);
      }
      const kappa = d.type === 'line' ? 0 : 1 / d.R;
      const curvViol = Math.max(0, kappa - 1 / r);
      const lenDef = Math.max(0, dwellLen - d.length);
      maxRadialViolation = Math.max(maxRadialViolation, segRadViol);
      maxCurvatureViolation = Math.max(maxCurvatureViolation, curvViol);
      maxLengthDeficit = Math.max(maxLengthDeficit, lenDef);
      if (segRadViol <= 1e-6 && curvViol <= 1e-9 && lenDef <= 1e-6) countOk++;

      // Verify G1 continuity at transit leg start and integrated terminal pose.
      const legObj = sol.legs[t];
      const nextDwell = sol.dwells[(t + 1) % n];
      const sPosErr = Math.hypot(legObj.start.x - d.exit.x, legObj.start.y - d.exit.y);
      const sAngErr = Math.abs(modPi(legObj.start.th - d.exit.th));
      const integrated = PathToCircle.integratePath(legObj.start, legObj.word, legObj.tpq, r);
      const ePosErr = Math.hypot(integrated.x - nextDwell.entry.x, integrated.y - nextDwell.entry.y);
      const eAngErr = Math.abs(modPi(integrated.th - nextDwell.entry.th));
      maxG1PosErr = Math.max(maxG1PosErr, sPosErr, ePosErr);
      maxG1AngErr = Math.max(maxG1AngErr, sAngErr, eAngErr);
    }

    const ok = countOk === n && maxRadialViolation <= 1e-6 && maxCurvatureViolation <= 1e-9
      && maxLengthDeficit <= 1e-6 && maxG1PosErr <= 1e-9 && maxG1AngErr <= 1e-9;
    return {
      ok, countOk, total: n,
      maxRadialViolation, maxCurvatureViolation, maxLengthDeficit,
      maxG1PosErr, maxG1AngErr,
    };
  }

  // Visibility-annulus and dwell-time closed Dubins tour planner
  // (Peters, Surana, Taylor, Turpin, and Bullo, ASME JDSMC, 2019).
  function solveAnnulusDwellTour(centers, rMin, rMax, dwellLen, r, opts) {
    const t0 = typeof performance !== 'undefined' ? performance.now() : 0;
    const n = centers.length;
    const maxDwell = maxArcDwellInAnnulus(rMin, rMax, r);
    if (n === 0 || rMax <= rMin + 1e-9 || dwellLen < 0 || dwellLen > maxDwell + 1e-9) {
      return {
        feasible: false,
        maxDwell,
        order: [],
        dwells: [],
        legs: [],
        length: Infinity,
        dwellLength: 0,
        transitLength: Infinity,
        verification: { ok: false, countOk: 0, total: n },
        solveMs: typeof performance !== 'undefined' ? performance.now() - t0 : 0,
      };
    }

    const nAngles = (opts && opts.angles) || (n <= 5 ? 8 : 6);
    const sets = centers.map((c) => buildDwellCandidates(c, rMin, rMax, dwellLen, r, nAngles));
    if (sets.some((s) => s.length === 0)) {
      return {
        feasible: false,
        maxDwell,
        order: [],
        dwells: [],
        legs: [],
        length: Infinity,
        dwellLength: 0,
        transitLength: Infinity,
        verification: { ok: false, countOk: 0, total: n },
        solveMs: typeof performance !== 'undefined' ? performance.now() - t0 : 0,
      };
    }

    let bestSeq = null, bestIdx = null;
    if (n === 1) {
      let bestCost = Infinity, bestJ = 0;
      for (let j = 0; j < sets[0].length; j++) {
        const c = dubinsLegExact(sets[0][j].exit, sets[0][j].entry, r).length;
        if (c < bestCost) { bestCost = c; bestJ = j; }
      }
      bestSeq = [0];
      bestIdx = [bestJ];
    } else if (n <= 6) {
      // Precompute pairwise Dubins transit lengths for the GTSP graph.
      const m = sets[0].length;
      const dist = Array.from({ length: n }, () => new Array(n));
      for (let u = 0; u < n; u++) {
        for (let v = 0; v < n; v++) {
          if (u === v) continue;
          const su = sets[u], sv = sets[v];
          const mu = su.length, mv = sv.length;
          const tab = new Float64Array(mu * mv);
          for (let a = 0; a < mu; a++) {
            const ex = su[a].exit;
            const rowOff = a * mv;
            for (let b = 0; b < mv; b++) {
              tab[rowOff + b] = dubinsLegExact(ex, sv[b].entry, r).length;
            }
          }
          dist[u][v] = tab;
        }
      }

      if (n === 2) {
        let bestCost = Infinity;
        const m0 = sets[0].length, m1 = sets[1].length;
        const d01 = dist[0][1], d10 = dist[1][0];
        for (let a = 0; a < m0; a++) {
          for (let b = 0; b < m1; b++) {
            const c = d01[a * m1 + b] + d10[b * m0 + a];
            if (c < bestCost) { bestCost = c; bestSeq = [0, 1]; bestIdx = [a, b]; }
          }
        }
      } else {
        // Exact Held-Karp GTSP dynamic program over all tour orders and dwell candidates.
        const rem = n - 1;
        const maskCount = 1 << rem;
        const strideW = m;
        const strideM = rem * strideW;
        const dp = new Float64Array(maskCount * strideM);
        const parentW = new Int8Array(maskCount * strideM);
        const parentS = new Int16Array(maskCount * strideM);
        const fullMask = maskCount - 1;
        let bestCost = Infinity;

        for (let s0 = 0; s0 < m; s0++) {
          dp.fill(Infinity);
          for (let u = 0; u < rem; u++) {
            const mask = 1 << u;
            const base = mask * strideM + u * strideW;
            const tab = dist[0][u + 1];
            const rowOff = s0 * m;
            for (let mu = 0; mu < m; mu++) {
              dp[base + mu] = tab[rowOff + mu];
              parentW[base + mu] = -1;
              parentS[base + mu] = s0;
            }
          }
          for (let mask = 1; mask < maskCount; mask++) {
            if ((mask & (mask - 1)) === 0) continue;
            for (let v = 0; v < rem; v++) {
              const vBit = 1 << v;
              if (!(mask & vBit)) continue;
              const prevMask = mask ^ vBit;
              const dstBase = mask * strideM + v * strideW;
              for (let u = 0; u < rem; u++) {
                if (!(prevMask & (1 << u))) continue;
                const srcBase = prevMask * strideM + u * strideW;
                const tab = dist[u + 1][v + 1];
                for (let mu = 0; mu < m; mu++) {
                  const baseVal = dp[srcBase + mu];
                  if (baseVal === Infinity) continue;
                  const rowOff = mu * m;
                  for (let mv = 0; mv < m; mv++) {
                    const cand = baseVal + tab[rowOff + mv];
                    if (cand < dp[dstBase + mv]) {
                      dp[dstBase + mv] = cand;
                      parentW[dstBase + mv] = u;
                      parentS[dstBase + mv] = mu;
                    }
                  }
                }
              }
            }
          }
          for (let u = 0; u < rem; u++) {
            const base = fullMask * strideM + u * strideW;
            const retTab = dist[u + 1][0];
            for (let mu = 0; mu < m; mu++) {
              const total = dp[base + mu] + retTab[mu * m + s0];
              if (total < bestCost) {
                bestCost = total;
                const seq = new Array(n);
                const idx = new Array(n);
                seq[0] = 0; idx[0] = s0;
                let curMask = fullMask, curU = u, curS = mu;
                for (let pos = n - 1; pos >= 1; pos--) {
                  seq[pos] = curU + 1;
                  idx[pos] = curS;
                  const cell = curMask * strideM + curU * strideW + curS;
                  const pU = parentW[cell], pS = parentS[cell];
                  curMask ^= (1 << curU);
                  curU = pU;
                  curS = pS;
                }
                bestSeq = seq;
                bestIdx = idx;
              }
            }
          }
        }
      }
    } else {
      // Fallback for n > 6: nearest-neighbor + 2-opt Euclidean order, then cyclic DP.
      const seq = [0];
      const used = new Array(n).fill(false);
      used[0] = true;
      for (let step = 1; step < n; step++) {
        const prev = centers[seq[seq.length - 1]];
        let bestNext = -1, bestD = Infinity;
        for (let i = 0; i < n; i++) {
          if (used[i]) continue;
          const d = Math.hypot(centers[i].x - prev.x, centers[i].y - prev.y);
          if (d < bestD) { bestD = d; bestNext = i; }
        }
        used[bestNext] = true;
        seq.push(bestNext);
      }
      const m0 = sets[seq[0]].length;
      let bestCost = Infinity;
      for (let s0 = 0; s0 < m0; s0++) {
        let dp = new Array(m0).fill(Infinity);
        dp[s0] = 0;
        const back = [];
        for (let t = 0; t < n; t++) {
          const su = sets[seq[t]], sv = sets[seq[(t + 1) % n]];
          const nextDp = new Array(sv.length).fill(Infinity);
          const from = new Array(sv.length).fill(-1);
          for (let j = 0; j < su.length; j++) {
            if (dp[j] === Infinity) continue;
            for (let k = 0; k < sv.length; k++) {
              const v = dp[j] + dubinsLegExact(su[j].exit, sv[k].entry, r).length;
              if (v < nextDp[k]) { nextDp[k] = v; from[k] = j; }
            }
          }
          dp = nextDp; back.push(from);
        }
        if (dp[s0] < bestCost) {
          bestCost = dp[s0];
          const idx = new Array(n);
          let cur = s0;
          for (let t = n - 1; t >= 0; t--) { cur = back[t][cur]; idx[t] = cur; }
          bestSeq = seq;
          bestIdx = idx;
        }
      }
    }

    // Continuous coordinate refinement of each target's entry angle and orbit radius.
    const dwells = bestSeq.map((w, t) => sets[w][bestIdx[t]]);
    const PHI = 0.5 * (Math.sqrt(5) - 1);
    const rLoConc = Math.min(rMax, Math.max(r, rMin));
    const maxChordR0 = dwellLen <= 2 * Math.sqrt(Math.max(0, rMax * rMax - rMin * rMin)) - 1e-7
      ? Math.sqrt(Math.max(rMin * rMin, rMax * rMax - 0.25 * dwellLen * dwellLen))
      : rMin;
    const gBounds = r > rMax + 1e-12 ? grazingR0Bounds(rMin, rMax, dwellLen, r) : null;

    if (n >= 2) {
      for (let sweep = 0; sweep < 3; sweep++) {
        const angWin = (1.35 * PI / nAngles) * Math.pow(0.42, sweep);
        for (let t = 0; t < n; t++) {
          const w = bestSeq[t];
          const c = centers[w];
          const prevExit = dwells[(t + n - 1) % n].exit;
          const nextEntry = dwells[(t + 1) % n].entry;
          let cur = dwells[t];
          const evalCand = (cand) => dubinsLegExact(prevExit, cand.entry, r).length
            + dubinsLegExact(cand.exit, nextEntry, r).length;
          let bestF = evalCand(cur);

          // Refine polar angle alpha continuously via golden-section search.
          let lo = cur.alpha - angWin, hi = cur.alpha + angWin;
          let c1 = hi - PHI * (hi - lo), c2 = lo + PHI * (hi - lo);
          let d1 = makeDwellCandidate(c, cur.kind, cur.r0, c1, cur.dir, dwellLen, r);
          let d2 = makeDwellCandidate(c, cur.kind, cur.r0, c2, cur.dir, dwellLen, r);
          let f1 = evalCand(d1), f2 = evalCand(d2);
          for (let it = 0; it < 14; it++) {
            if (f1 < f2) {
              hi = c2; c2 = c1; d2 = d1; f2 = f1;
              c1 = hi - PHI * (hi - lo);
              d1 = makeDwellCandidate(c, cur.kind, cur.r0, c1, cur.dir, dwellLen, r);
              f1 = evalCand(d1);
            } else {
              lo = c1; c1 = c2; d1 = d2; f1 = f2;
              c2 = lo + PHI * (hi - lo);
              d2 = makeDwellCandidate(c, cur.kind, cur.r0, c2, cur.dir, dwellLen, r);
              f2 = evalCand(d2);
            }
          }
          const midA = 0.5 * (lo + hi);
          const candA = makeDwellCandidate(c, cur.kind, cur.r0, midA, cur.dir, dwellLen, r);
          const fA = evalCand(candA);
          if (fA < bestF) { cur = candA; bestF = fA; }

          // Refine radial parameter strictly inside the feasible radial range.
          let rLo = cur.r0, rHi = cur.r0;
          if (cur.kind === 'concentric') { rLo = rLoConc; rHi = rMax; }
          else if (cur.kind === 'grazing' && gBounds) { rLo = gBounds.lo; rHi = gBounds.hi; }
          else if (cur.kind === 'chord') { rLo = rMin; rHi = maxChordR0; }
          if (rHi - rLo > 1e-6) {
            let aR = rLo, bR = rHi;
            let x1 = bR - PHI * (bR - aR), x2 = aR + PHI * (bR - aR);
            let rd1 = makeDwellCandidate(c, cur.kind, x1, cur.alpha, cur.dir, dwellLen, r);
            let rd2 = makeDwellCandidate(c, cur.kind, x2, cur.alpha, cur.dir, dwellLen, r);
            let rf1 = evalCand(rd1), rf2 = evalCand(rd2);
            for (let it = 0; it < 12; it++) {
              if (rf1 < rf2) {
                bR = x2; x2 = x1; rd2 = rd1; rf2 = rf1;
                x1 = bR - PHI * (bR - aR);
                rd1 = makeDwellCandidate(c, cur.kind, x1, cur.alpha, cur.dir, dwellLen, r);
                rf1 = evalCand(rd1);
              } else {
                aR = x1; x1 = x2; rd1 = rd2; rf1 = rf2;
                x2 = aR + PHI * (bR - aR);
                rd2 = makeDwellCandidate(c, cur.kind, x2, cur.alpha, cur.dir, dwellLen, r);
                rf2 = evalCand(rd2);
              }
            }
            const midR = Math.max(rLo, Math.min(rHi, 0.5 * (aR + bR)));
            const candR = makeDwellCandidate(c, cur.kind, midR, cur.alpha, cur.dir, dwellLen, r);
            const fR = evalCand(candR);
            if (fR < bestF) { cur = candR; bestF = fR; }
          }
          dwells[t] = cur;
        }
      }
    }

    const legs = dwells.map((d, t) => dubinsLegExact(d.exit, dwells[(t + 1) % n].entry, r));
    const dwellLength = dwells.reduce((acc, d) => acc + d.length, 0);
    const transitLength = legs.reduce((acc, l) => acc + l.length, 0);
    const length = dwellLength + transitLength;
    const sol = {
      feasible: true,
      maxDwell,
      order: bestSeq.slice(),
      dwells,
      legs,
      dwellLength,
      transitLength,
      length,
      rMin,
      rMax,
      dwellTarget: dwellLen,
      solveMs: typeof performance !== 'undefined' ? performance.now() - t0 : 0,
    };
    sol.verification = verifyAnnulusTour(sol, centers, rMin, rMax, dwellLen, r);
    return sol;
  }

  return {
    order, samples, leg, solve,
    rsip, solveFovTour, solveFovFixedOrder, countCusps,
    maxArcDwellInAnnulus, sampleDwell, verifyAnnulusTour, solveAnnulusDwellTour,
  };
})();
