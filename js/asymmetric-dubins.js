// Shortest paths with different minimum turning radii for left and right
// turns, plus optional unidirectional (one-sided) turning constraints. No DOM access.
//
// Asymmetric two-sided problem and candidate family: E. Bakolas and P. Tsiotras,
// "Optimal synthesis of the asymmetric sinistral/dextral Markov-Dubins problem,"
// J. Optim. Theory Appl., 2011. The closed-form durations use signed radii, as in
// the formulation of Wilson, Gupta, and Wettergren (IEEE Trans. Robotics, 2025).
//
// Unidirectional turning problem: H. Choi, "Time-Optimal Paths for a Dubins Car
// and Dubins Airplane with a Unidirectional Turning Constraint," Ph.D.
// dissertation, University of Michigan, 2014 (Chapter IV, Theorem IV.1 and
// Algorithm 4.2), together with its straight-flight limit r_max -> infinity.
// Written for dubinspaths.com.

const AsymmetricDubins = (() => {
  const TAU = 2 * Math.PI;
  const WORDS = ['LSL', 'RSR', 'LSR', 'RSL', 'RLR', 'LRL'];

  // Turn angle in [0, 2 pi) in direction d (+1 left, -1 right).
  function sweep(d, from, to) {
    const a = (((d * (to - from)) % TAU) + TAU) % TAU;
    return a > TAU - 1e-9 ? 0 : a;
  }

  function wrapPi(a) {
    let x = ((a + Math.PI) % TAU + TAU) % TAU - Math.PI;
    if (x <= -Math.PI) x += TAU;
    return x;
  }

  function clamp(v, lo, hi) {
    return Math.max(lo, Math.min(hi, v));
  }

  // Segment lengths of every path with the given word. A three-arc word has up
  // to two solutions, one on each side of the line between the outer circles.
  function solveWord(p0, p1, word, rL, rR) {
    const radius = { L: rL, R: -rR, S: 0 }, dir = { L: 1, R: -1 };
    const [r1, r2, r3] = [...word].map((c) => radius[c]);
    const a = p1.x - p0.x + r1 * Math.sin(p0.th) - r3 * Math.sin(p1.th);
    const b = p1.y - p0.y - r1 * Math.cos(p0.th) + r3 * Math.cos(p1.th);
    const d = Math.hypot(a, b), base = -Math.atan2(-b, a);
    const d1 = dir[word[0]], d3 = dir[word[2]];

    if (word[1] === 'S') {
      const r31 = r3 - r1, sq = d * d - r31 * r31;
      if (sq < -1e-12) return [];
      const th1 = d > 1e-12 ? base + Math.asin(Math.max(-1, Math.min(1, -r31 / d))) : p0.th;
      return [[Math.abs(r1) * sweep(d1, p0.th, th1), Math.sqrt(Math.max(0, sq)),
        Math.abs(r3) * sweep(d3, th1, p1.th)]];
    }

    const r12 = r1 - r2, r23 = r2 - r3;
    if (d < 1e-12) return [];
    let q1 = (d * d + r12 * r12 - r23 * r23) / (2 * r12 * d);
    let q2 = (d * d + r23 * r23 - r12 * r12) / (2 * r23 * d);
    if (Math.abs(q1) > 1 + 1e-12 || Math.abs(q2) > 1 + 1e-12) return [];
    q1 = Math.max(-1, Math.min(1, q1)); q2 = Math.max(-1, Math.min(1, q2));
    return [1, -1].map((side) => {
      const angle = (q) => base + (side > 0 ? Math.PI - Math.asin(q) : Math.asin(q));
      const th1 = angle(q1), th2 = angle(q2);
      return [Math.abs(r1) * sweep(d1, p0.th, th1), Math.abs(r2) * sweep(-d1, th1, th2),
        Math.abs(r3) * sweep(d3, th2, p1.th)];
    });
  }

  // All candidates from p0 to p1 (poses {x, y, th}), sorted by length.
  function candidates(p0, p1, rL, rR) {
    const out = [];
    for (const word of WORDS)
      for (const seg of solveWord(p0, p1, word, rL, rR))
        out.push({ word, seg, length: seg[0] + seg[1] + seg[2] });
    return out.sort((u, v) => u.length - v.length);
  }

  // Poses along a path, roughly `step` apart.
  function sample(p0, word, seg, rL, rR, step = 0.04) {
    let { x, y, th } = p0;
    const pts = [{ x, y, th }];
    [...word].forEach((c, i) => {
      const n = Math.ceil(seg[i] / step), h = seg[i] / n;
      for (let j = 0; j < n; j++) {
        if (c === 'S') {
          x += h * Math.cos(th); y += h * Math.sin(th);
        } else {
          const R = c === 'L' ? rL : -rR, next = th + h / R;
          x += R * (Math.sin(next) - Math.sin(th));
          y -= R * (Math.cos(next) - Math.cos(th));
          th = next;
        }
        pts.push({ x, y, th });
      }
    });
    return pts;
  }

  // -------------------------------------------------------------------------
  // Unidirectional turning (Choi, 2014, Chapter IV + r_max -> infinity limit)
  // -------------------------------------------------------------------------

  // Reference half-angle gamma_R in (0, pi/2) solving Choi Eq. (4.15):
  // tan(gamma_R) - gamma_R = pi * rMin / (rMax - rMin).
  function solveGammaR(rMin, rMax) {
    const rhs = (Math.PI * rMin) / (rMax - rMin);
    let lo = 0, hi = Math.PI / 2 - 1e-12;
    for (let i = 0; i < 70; i++) {
      const mid = 0.5 * (lo + hi);
      if (Math.tan(mid) - mid < rhs) lo = mid;
      else hi = mid;
    }
    return 0.5 * (lo + hi);
  }

  // Closed-form boundary half-angle gamma in [0, pi/2] where switching line
  // L(gamma) contains a pose of heading `phi` on its initial/final circle.
  function boundaryGamma(phi, aPQ, dPQ, delta, signBeta) {
    const k = delta / dPQ;
    const u = phi - aPQ;
    const cu = Math.cos(u), su = Math.sin(u);
    if (cu < -1e-12) return null;
    if (cu <= 1e-15) return Math.PI / 2;
    const A = 1 - signBeta * k * su;
    const denom = Math.hypot(A, k * cu);
    if (denom < 1e-15) return 0;
    return Math.acos(clamp(cu / denom, 0, 1));
  }

  function formatStrictWord(combo, m, letter) {
    const w = letter + 'w', t = letter + 't';
    if (m === 0) {
      if (combo === 'WW') return w;
      if (combo === 'TT') return t;
      return combo === 'WT' ? w + '-' + t : t + '-' + w;
    }
    if (m === 1) {
      if (combo === 'WW') return w + '-' + t + '-' + w;
      if (combo === 'TT') return t + '-' + w + '-' + t;
      if (combo === 'WT') return w + '-' + t + '-' + w + '-' + t;
      return t + '-' + w + '-' + t + '-' + w;
    }
    if (combo === 'WW') return w + '-(' + t + '-' + w + ')x' + m;
    if (combo === 'TT') return t + '-(' + w + '-' + t + ')x' + m;
    if (combo === 'WT') return w + '-(' + t + '-' + w + ')x' + m + '-' + t;
    return t + '-(' + w + '-' + t + ')x' + m + '-' + w;
  }

  function integrateSegEnd(p0, segs) {
    let x = p0.x, y = p0.y, th = p0.th;
    const switchPts = [];
    for (let i = 0; i < segs.length; i++) {
      const s = segs[i];
      if (s.length > 1e-15) {
        if (s.type === 'S') {
          x += s.length * Math.cos(th);
          y += s.length * Math.sin(th);
        } else {
          const next = th + s.length / s.radius;
          x += s.radius * (Math.sin(next) - Math.sin(th));
          y -= s.radius * (Math.cos(next) - Math.cos(th));
          th = next;
        }
      }
      if (i < segs.length - 1) switchPts.push({ x, y });
    }
    return { x, y, th, switchPts };
  }

  // Build one left-only strictly unidirectional candidate (u in [1/rMax, 1/rMin]).
  function buildStrictLeft(p0, p1, rMin, rMax, combo, m) {
    if (m < 0 || !Number.isFinite(m) || m > 5000) return null;
    const r0 = combo[0] === 'W' ? rMax : rMin;
    const rT = combo[1] === 'W' ? rMax : rMin;
    const Px = p0.x - r0 * Math.sin(p0.th), Py = p0.y + r0 * Math.cos(p0.th);
    const Qx = p1.x - rT * Math.sin(p1.th), Qy = p1.y + rT * Math.cos(p1.th);
    const vx = Qx - Px, vy = Qy - Py;
    const dPQ = Math.hypot(vx, vy);
    const delta = rMax - rMin;
    const eps = 1e-9;

    const pushSeg = (arr, kind, radius, angle) => {
      const a = Math.max(0, angle);
      arr.push({ type: 'L', kind, radius, angle: a, length: radius * a });
    };

    if (combo === 'WW' || combo === 'TT') {
      if (m === 0) {
        if (dPQ > eps) return null;
        const ang = sweep(1, p0.th, p1.th);
        const segs = [];
        pushSeg(segs, combo[0], r0, ang);
        const length = r0 * ang;
        return {
          word: formatStrictWord(combo, 0, 'L'),
          combo, dir: 'left', rMin, rMax, m: 0, n: 1, gamma: 0, dphi: 0, psi: p0.th,
          segs, seg: segs.map((s) => s.length), length, switchLine: null,
        };
      }
      const s = dPQ / (2 * m * delta);
      if (s > 1 + 1e-12) return null;
      const gamma = Math.asin(clamp(s, 0, 1));
      const psi = dPQ > 1e-12 ? Math.atan2(vy, vx) : p0.th;
      const u0 = wrapPi(p0.th - psi), u1 = wrapPi(p1.th - psi);
      const tol = 1e-8;
      if (combo === 'WW' && (Math.abs(u0) > gamma + tol || Math.abs(u1) > gamma + tol)) return null;
      if (combo === 'TT' && (Math.abs(u0) < gamma - tol || Math.abs(u1) < gamma - tol)) return null;

      const segs = [];
      if (combo === 'WW') {
        const a0 = gamma - clamp(u0, -gamma, gamma);
        const aT = clamp(u1, -gamma, gamma) + gamma;
        pushSeg(segs, 'W', rMax, a0);
        for (let i = 0; i < m; i++) {
          pushSeg(segs, 'T', rMin, TAU - 2 * gamma);
          if (i < m - 1) pushSeg(segs, 'W', rMax, 2 * gamma);
        }
        pushSeg(segs, 'W', rMax, aT);
      } else {
        const w0 = clamp(wrapPi(p0.th - (psi + Math.PI)), -(Math.PI - gamma), Math.PI - gamma);
        const w1 = clamp(wrapPi(p1.th - (psi + Math.PI)), -(Math.PI - gamma), Math.PI - gamma);
        const a0 = (Math.PI - gamma) - w0;
        const aT = w1 + (Math.PI - gamma);
        pushSeg(segs, 'T', rMin, a0);
        for (let i = 0; i < m; i++) {
          pushSeg(segs, 'W', rMax, 2 * gamma);
          if (i < m - 1) pushSeg(segs, 'T', rMin, TAU - 2 * gamma);
        }
        pushSeg(segs, 'T', rMin, aT);
      }
      const length = segs.reduce((acc, sg) => acc + sg.length, 0);
      const end = integrateSegEnd(p0, segs);
      const nx = -Math.sin(psi), ny = Math.cos(psi);
      const lx = Px - r0 * Math.cos(gamma) * nx;
      const ly = Py - r0 * Math.cos(gamma) * ny;
      return {
        word: formatStrictWord(combo, m, 'L'),
        combo, dir: 'left', rMin, rMax, m, n: m + 1, gamma, dphi: 2 * gamma, psi,
        segs, seg: segs.map((sg) => sg.length), length,
        switchLine: { x: lx, y: ly, dx: Math.cos(psi), dy: Math.sin(psi), points: end.switchPts },
      };
    }

    // Mixed combinations: WT or TW.
    if (m === 0) {
      if (Math.abs(dPQ - delta) > eps) return null;
      const aPQ = Math.atan2(vy, vx);
      const phSw = combo === 'WT' ? aPQ + Math.PI / 2 : aPQ - Math.PI / 2;
      const a0 = sweep(1, p0.th, phSw);
      const a1 = sweep(1, phSw, p1.th);
      const segs = [];
      pushSeg(segs, combo[0], r0, a0);
      pushSeg(segs, combo[1], rT, a1);
      const length = segs[0].length + segs[1].length;
      const end = integrateSegEnd(p0, segs);
      return {
        word: formatStrictWord(combo, 0, 'L'),
        combo, dir: 'left', rMin, rMax, m: 0, n: 1, gamma: 0, dphi: 0, psi: aPQ,
        segs, seg: segs.map((sg) => sg.length), length,
        switchLine: { x: end.switchPts[0].x, y: end.switchPts[0].y, dx: Math.cos(phSw), dy: Math.sin(phSw), points: end.switchPts },
      };
    }

    if (dPQ < delta - 1e-12) return null;
    const num = Math.max(0, (dPQ / delta) * (dPQ / delta) - 1);
    const s2 = num / (4 * m * (m + 1));
    if (s2 > 1 + 1e-12) return null;
    const gamma = Math.asin(Math.sqrt(clamp(s2, 0, 1)));
    const aPQ = Math.atan2(vy, vx);
    const beta = Math.atan2(Math.cos(gamma), (2 * m + 1) * Math.sin(gamma));
    const psi = combo === 'WT' ? aPQ + beta : aPQ - beta;

    const u0 = wrapPi(p0.th - psi), u1 = wrapPi(p1.th - psi);
    const tol = 1e-8;
    if (combo === 'WT' && (Math.abs(u0) > gamma + tol || Math.abs(u1) < gamma - tol)) return null;
    if (combo === 'TW' && (Math.abs(u0) < gamma - tol || Math.abs(u1) > gamma + tol)) return null;

    const segs = [];
    if (combo === 'WT') {
      const a0 = gamma - clamp(u0, -gamma, gamma);
      const w1 = clamp(wrapPi(p1.th - (psi + Math.PI)), -(Math.PI - gamma), Math.PI - gamma);
      const aT = w1 + (Math.PI - gamma);
      pushSeg(segs, 'W', rMax, a0);
      for (let i = 0; i < m; i++) {
        pushSeg(segs, 'T', rMin, TAU - 2 * gamma);
        pushSeg(segs, 'W', rMax, 2 * gamma);
      }
      pushSeg(segs, 'T', rMin, aT);
    } else {
      const w0 = clamp(wrapPi(p0.th - (psi + Math.PI)), -(Math.PI - gamma), Math.PI - gamma);
      const a0 = (Math.PI - gamma) - w0;
      const aT = clamp(u1, -gamma, gamma) + gamma;
      pushSeg(segs, 'T', rMin, a0);
      for (let i = 0; i < m; i++) {
        pushSeg(segs, 'W', rMax, 2 * gamma);
        pushSeg(segs, 'T', rMin, TAU - 2 * gamma);
      }
      pushSeg(segs, 'W', rMax, aT);
    }
    const length = segs.reduce((acc, sg) => acc + sg.length, 0);
    const end = integrateSegEnd(p0, segs);
    const nx = -Math.sin(psi), ny = Math.cos(psi);
    const lx = Px - r0 * Math.cos(gamma) * nx;
    const ly = Py - r0 * Math.cos(gamma) * ny;
    return {
      word: formatStrictWord(combo, m, 'L'),
      combo, dir: 'left', rMin, rMax, m, n: m + 1, gamma, dphi: 2 * gamma, psi,
      segs, seg: segs.map((sg) => sg.length), length,
      switchLine: { x: lx, y: ly, dx: Math.cos(psi), dy: Math.sin(psi), points: end.switchPts },
    };
  }

  // Choi (2014) Algorithm 4.2: O(1) exact optimal solver for left-only
  // strictly unidirectional turning u in [1/rMax, 1/rMin].
  function solveStrictLeft(p0, p1, rMin, rMax) {
    const gR = solveGammaR(rMin, rMax);
    const sinGR = Math.sin(gR);
    const delta = rMax - rMin;
    const out = [];

    for (const combo of ['WW', 'TT', 'WT', 'TW']) {
      const r0 = combo[0] === 'W' ? rMax : rMin;
      const rT = combo[1] === 'W' ? rMax : rMin;
      const Px = p0.x - r0 * Math.sin(p0.th), Py = p0.y + r0 * Math.cos(p0.th);
      const Qx = p1.x - rT * Math.sin(p1.th), Qy = p1.y + rT * Math.cos(p1.th);
      const vx = Qx - Px, vy = Qy - Py;
      const dPQ = Math.hypot(vx, vy);
      const aPQ = dPQ > 1e-12 ? Math.atan2(vy, vx) : p0.th;

      const mSet = new Set();
      if (combo === 'WW' || combo === 'TT') {
        if (dPQ < 1e-9) {
          mSet.add(0);
        } else {
          const d0 = Math.abs(wrapPi(p0.th - aPQ));
          const d1 = Math.abs(wrapPi(p1.th - aPQ));
          let gLo, gHi;
          if (combo === 'WW') {
            if (Math.max(d0, d1) > Math.PI / 2 + 1e-9) continue;
            gLo = Math.max(d0, d1); gHi = Math.PI / 2;
          } else {
            gLo = 0; gHi = Math.min(Math.PI / 2, d0, d1);
          }
          if (gHi < gLo - 1e-9 || gHi < 1e-12) continue;
          const mMin = Math.max(1, Math.ceil(dPQ / (2 * delta * Math.sin(gHi)) - 1e-12));
          const mMax = gLo > 1e-12 ? Math.floor(dPQ / (2 * delta * Math.sin(gLo)) + 1e-12) : 5000;
          const mStar = dPQ / (2 * delta * sinGR);
          for (const m of [mMin, mMin + 1, Math.floor(mStar), Math.ceil(mStar), mMax - 1, mMax]) {
            if (m >= mMin && m <= mMax && m <= 5000) mSet.add(m);
          }
        }
      } else {
        if (dPQ < delta - 1e-9) continue;
        if (Math.abs(dPQ - delta) < 1e-9) {
          mSet.add(0);
        } else {
          const sb = combo === 'WT' ? 1 : -1;
          const g0 = boundaryGamma(p0.th, aPQ, dPQ, delta, sb);
          const g1 = boundaryGamma(p1.th, aPQ, dPQ, delta, sb);
          let gLo, gHi;
          if (combo === 'WT') {
            if (g0 === null) continue;
            gLo = g0; gHi = g1 !== null ? g1 : Math.PI / 2;
          } else {
            if (g1 === null) continue;
            gLo = g1; gHi = g0 !== null ? g0 : Math.PI / 2;
          }
          if (gHi < gLo - 1e-9 || gHi < 1e-12) continue;
          const num = Math.max(0, (dPQ / delta) * (dPQ / delta) - 1);
          const mFromG = (g) => {
            const s = Math.sin(g);
            return s < 1e-12 ? 1e9 : 0.5 * (-1 + Math.sqrt(1 + num / (s * s)));
          };
          const mMin = Math.max(1, Math.ceil(mFromG(gHi) - 1e-12));
          const mMax = gLo > 1e-12 ? Math.floor(mFromG(gLo) + 1e-12) : 5000;
          const mStar = mFromG(gR);
          for (const m of [mMin, mMin + 1, Math.floor(mStar), Math.ceil(mStar), mMax - 1, mMax]) {
            if (m >= mMin && m <= mMax && m <= 5000) mSet.add(m);
          }
        }
      }

      let best = null;
      for (const m of mSet) {
        const c = buildStrictLeft(p0, p1, rMin, rMax, combo, m);
        if (c && (!best || c.length < best.length)) best = c;
      }
      if (best) out.push(best);
    }

    return out.sort((u, v) => u.length - v.length);
  }

  // Straight-allowed limit rMax -> infinity: u in [0, 1/rMin].
  // Complete optimal set by PMP: {LSL, SLS}.
  function solveStraightLeft(p0, p1, rMin) {
    const Px = p0.x - rMin * Math.sin(p0.th), Py = p0.y + rMin * Math.cos(p0.th);
    const Qx = p1.x - rMin * Math.sin(p1.th), Qy = p1.y + rMin * Math.cos(p1.th);
    const vx = Qx - Px, vy = Qy - Py;
    const d = Math.hypot(vx, vy);
    const out = [];

    // LSL (always feasible)
    const th1 = d > 1e-12 ? Math.atan2(vy, vx) : p0.th;
    const a1 = sweep(1, p0.th, th1);
    const a3 = sweep(1, th1, p1.th);
    const lslSegs = [
      { type: 'L', kind: 'T', radius: rMin, angle: a1, length: rMin * a1 },
      { type: 'S', kind: 'S', radius: 0, angle: 0, length: d },
      { type: 'L', kind: 'T', radius: rMin, angle: a3, length: rMin * a3 },
    ];
    out.push({
      word: 'LSL', combo: 'LSL', dir: 'left', rMin, rMax: Infinity,
      segs: lslSegs, seg: lslSegs.map((s) => s.length),
      length: lslSegs[0].length + lslSegs[1].length + lslSegs[2].length,
      switchLine: null,
    });

    // SLS (feasible when det = sin(p1.th - p0.th) != 0 and s1, s2 >= 0)
    const det = Math.sin(p1.th - p0.th);
    if (Math.abs(det) > 1e-12) {
      const c0 = Math.cos(p0.th), s0 = Math.sin(p0.th);
      const c1 = Math.cos(p1.th), s1 = Math.sin(p1.th);
      const t1 = (vx * s1 - vy * c1) / det;
      const t2 = (-vx * s0 + vy * c0) / det;
      if (t1 >= -1e-10 && t2 >= -1e-10) {
        const s1Len = Math.max(0, t1), s2Len = Math.max(0, t2);
        const a2 = sweep(1, p0.th, p1.th);
        const slsSegs = [
          { type: 'S', kind: 'S', radius: 0, angle: 0, length: s1Len },
          { type: 'L', kind: 'T', radius: rMin, angle: a2, length: rMin * a2 },
          { type: 'S', kind: 'S', radius: 0, angle: 0, length: s2Len },
        ];
        out.push({
          word: 'SLS', combo: 'SLS', dir: 'left', rMin, rMax: Infinity,
          segs: slsSegs, seg: slsSegs.map((s) => s.length),
          length: slsSegs[0].length + slsSegs[1].length + slsSegs[2].length,
          switchLine: null,
        });
      }
    }

    return out.sort((u, v) => u.length - v.length);
  }

  function mirrorPose(p) {
    return { x: p.x, y: -p.y, th: -p.th };
  }

  function mirrorCandidateToRight(c) {
    const word = c.word.replace(/L/g, 'R');
    const combo = c.combo.replace(/L/g, 'R');
    const segs = c.segs.map((s) => ({
      type: s.type === 'L' ? 'R' : s.type,
      kind: s.kind,
      radius: s.type === 'S' ? 0 : -s.radius,
      angle: s.angle,
      length: s.length,
    }));
    const switchLine = c.switchLine ? {
      x: c.switchLine.x,
      y: -c.switchLine.y,
      dx: c.switchLine.dx,
      dy: -c.switchLine.dy,
      points: c.switchLine.points.map((pt) => ({ x: pt.x, y: -pt.y })),
    } : null;
    return {
      ...c,
      word,
      combo,
      dir: 'right',
      psi: c.psi !== undefined ? -c.psi : undefined,
      segs,
      switchLine,
    };
  }

  // Solve unidirectional turning problem for left-only or right-only motion.
  // opts: { dir: 'left' | 'right', rMin: number, rMax?: number (Infinity for straight allowed) }.
  function solveUnidirectional(p0, p1, opts = {}) {
    const dir = opts.dir === 'right' ? 'right' : 'left';
    const rMin = opts.rMin > 0 ? opts.rMin : 1;
    const rMax = opts.rMax === undefined ? Infinity : opts.rMax;
    const q0 = dir === 'right' ? mirrorPose(p0) : p0;
    const q1 = dir === 'right' ? mirrorPose(p1) : p1;
    const raw = Number.isFinite(rMax) && rMax > rMin + 1e-9
      ? solveStrictLeft(q0, q1, rMin, rMax)
      : solveStraightLeft(q0, q1, rMin);
    return dir === 'right' ? raw.map(mirrorCandidateToRight) : raw;
  }

  // Sample exact poses along a list of typed segments ({type, radius, length}).
  function sampleSegs(p0, segs, step = 0.04) {
    let { x, y, th } = p0;
    const total = segs.reduce((acc, s) => acc + s.length, 0);
    const effStep = Math.max(step, total / 3000);
    const pts = [{ x, y, th }];
    for (const s of segs) {
      if (s.length <= 1e-15) continue;
      const n = Math.max(1, Math.ceil(s.length / effStep));
      const h = s.length / n;
      for (let j = 0; j < n; j++) {
        if (s.type === 'S') {
          x += h * Math.cos(th);
          y += h * Math.sin(th);
        } else {
          const R = s.radius, next = th + h / R;
          x += R * (Math.sin(next) - Math.sin(th));
          y -= R * (Math.cos(next) - Math.cos(th));
          th = next;
        }
        pts.push({ x, y, th });
      }
    }
    return pts;
  }

  return { solveWord, candidates, sample, solveUnidirectional, sampleSegs };
})();

// Front-page planner. Each turn direction has its own radius slider.
if (typeof window !== 'undefined') {
  window.Planners = window.Planners || {};
  window.Planners.asymmetric = {
    label: 'Asymmetric turns',
    twoRadii: true,
    solutions(start, goal, r, wind, o) {
      return AsymmetricDubins.candidates(start, goal, r, o.rRight).map((c) => ({
        word: c.word, cost: c.length,
        points: AsymmetricDubins.sample(start, c.word, c.seg, r, o.rRight),
      }));
    },
  };
}

if (typeof module !== 'undefined') module.exports = AsymmetricDubins;
