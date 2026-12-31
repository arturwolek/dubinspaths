// Skid-to-turn minimum-time path planner in steady uniform wind.
// Implements the fast eight-family air-mass-frame algorithm of
// N. Yokoyama and Y. Ochi, "Path Planning Algorithms for Skid-to-Turn
// Unmanned Aerial Vehicles," Journal of Guidance, Control, and Dynamics,
// vol. 32, no. 5, pp. 1531-1543, 2009 (doi:10.2514/1.41822).
//
// Coordinate convention (standard planar XY, +x right, +y up, psi CCW from +x):
//   dx/dt = V cos(psi - betaHat * u) + wx
//   dy/dt = V sin(psi - betaHat * u) + wy
//   dpsi/dt = (V / rho) * u,   |u| <= 1
// where u = delta_r / delta_r_max, rho = V / (|a_psi| * delta_r_max) is the
// minimum air-relative turning radius, and betaHat = -a_beta * delta_r_max >= 0
// is the maximum sideslip magnitude. Setting betaHat = 0 recovers the
// bank-to-turn convected Dubins model.

const SkidToTurn = (() => {
  const TAU = 2 * Math.PI;
  const WORDS = ['LSL', 'RSR', 'LSR', 'RSL', 'LRL_g', 'LRL_a', 'RLR_g', 'RLR_a'];

  function mod2pi(a) {
    const m = ((a % TAU) + TAU) % TAU;
    return TAU - m < 1e-12 ? 0 : m;
  }

  function wrapPi(a) {
    return Math.atan2(Math.sin(a), Math.cos(a));
  }

  function displayWord(word) {
    if (word === 'LRL_g') return 'LR(g)L';
    if (word === 'LRL_a') return 'LR(a)L';
    if (word === 'RLR_g') return 'RL(g)R';
    if (word === 'RLR_a') return 'RL(a)R';
    return word;
  }

  function circleCenter(x, y, psi, s, rho, betaHat) {
    return {
      x: x - s * rho * Math.sin(psi - s * betaHat),
      y: y + s * rho * Math.cos(psi - s * betaHat),
    };
  }

  // Evaluate one air-mass-frame candidate path from (x0, y0, psi0) to (xf, yf, psif).
  // Returns { word, L, segs: [d1, d2, d3], senses: [s1, s2, s3], centers } or null.
  // For arc segments (s != 0), segs[i] is turn angle in radians (arc length = rho * segs[i]).
  // For straight segments (s == 0), segs[i] is L_S / rho (straight length = rho * segs[i]).
  function evalWordAir(word, x0, y0, psi0, xf, yf, psif, rho, betaHat) {
    const cb = Math.cos(betaHat);

    if (word === 'LSL' || word === 'RSR') {
      const s = word === 'LSL' ? 1 : -1;
      const c0 = circleCenter(x0, y0, psi0, s, rho, betaHat);
      const cf = circleCenter(xf, yf, psif, s, rho, betaHat);
      const dx = cf.x - c0.x;
      const dy = cf.y - c0.y;
      const Ls = Math.hypot(dx, dy);
      const psim = Ls > 1e-12 ? Math.atan2(dy, dx) : psi0;
      const d1 = mod2pi(s * (psim - psi0));
      const d3 = mod2pi(s * (psif - psim));
      return {
        word,
        L: rho * (d1 + d3) + Ls,
        segs: [d1, Ls / rho, d3],
        senses: [s, 0, s],
        centers: [c0, null, cf],
      };
    }

    if (word === 'LSR' || word === 'RSL') {
      const s = word === 'LSR' ? 1 : -1;
      const c0 = circleCenter(x0, y0, psi0, s, rho, betaHat);
      const cf = circleCenter(xf, yf, psif, -s, rho, betaHat);
      const dx = cf.x - c0.x;
      const dy = cf.y - c0.y;
      const D = Math.hypot(dx, dy);
      const minD = 2 * rho * cb;
      if (D < minD - 1e-11) return null;
      const Ls = Math.sqrt(Math.max(0, D * D - minD * minD));
      const phi = Math.atan2(dy, dx);
      const psim = phi + s * Math.atan2(minD, Ls);
      const d1 = mod2pi(s * (psim - psi0));
      const d3 = mod2pi(-s * (psif - psim));
      return {
        word,
        L: rho * (d1 + d3) + Ls,
        segs: [d1, Ls / rho, d3],
        senses: [s, 0, -s],
        centers: [c0, null, cf],
      };
    }

    // CCC families: LRL_g (middle arc in [pi, 2pi]), LRL_a (middle arc in [0, pi]),
    // RLR_g, and RLR_a.
    const s = word.startsWith('LRL') ? 1 : -1;
    const isGamma = word.endsWith('_g');
    const c0 = circleCenter(x0, y0, psi0, s, rho, betaHat);
    const cf = circleCenter(xf, yf, psif, s, rho, betaHat);
    const dx = cf.x - c0.x;
    const dy = cf.y - c0.y;
    const D = Math.hypot(dx, dy);
    const Rc = 2 * rho * cb;
    if (D > 2 * Rc + 1e-11) return null;

    const phi = D < 1e-12 ? psi0 : Math.atan2(dy, dx);
    const h = D < 1e-12 ? Rc : Math.sqrt(Math.max(0, Rc * Rc - 0.25 * D * D));
    const mx = 0.5 * (c0.x + cf.x);
    const my = 0.5 * (c0.y + cf.y);
    const sigma = isGamma ? s : -s;
    const cm = {
      x: mx - sigma * h * Math.sin(phi),
      y: my + sigma * h * Math.cos(phi),
    };
    const psi1 = Math.atan2(s * (cm.x - c0.x), -s * (cm.y - c0.y));
    const psi2 = Math.atan2(s * (cm.x - cf.x), -s * (cm.y - cf.y));
    const d1 = mod2pi(s * (psi1 - psi0));
    const d2 = mod2pi(-s * (psi2 - psi1));
    const d3 = mod2pi(s * (psif - psi2));
    return {
      word,
      L: rho * (d1 + d2 + d3),
      segs: [d1, d2, d3],
      senses: [s, -s, s],
      centers: [c0, cm, cf],
    };
  }

  // All times at which each Dubins-type word reaches the goal in wind (unit airspeed).
  // Each word reduces to a closed form (LSL, RSR) or to the zeros of a smooth
  // function of one turn angle (LSR, RSL, and the three-arc words).  The zeros are
  // bracketed with a bound on the derivative, so that close pairs and roots next to
  // a 0 / 2*pi wrap are kept.  beta is the sideslip angle (zero for a Dubins car).
  function allRoots(start, goal, rho, beta, wx, wy) {
    const TAU = 2 * Math.PI, EPS = 1e-9;
    const wrap2 = (a) => { const m = ((a % TAU) + TAU) % TAU; return TAU - m < EPS ? 0 : m; };
    const inTurn = (a) => (a < -EPS || a > TAU - EPS ? null : Math.max(0, a));
    const nx = (h) => Math.sin(h), ny = (h) => -Math.cos(h);
    const gx = goal.x - start.x, gy = goal.y - start.y, W = Math.hypot(wx, wy), cb = Math.cos(beta);
    const out = [];

    function record(kind, s, a, mid, b) {
      const straight = kind === 'CSC';
      const s2 = straight ? mid.s2 : s;
      const segs = [a, straight ? mid.p / rho : mid.c, b];
      const senses = [s, straight ? 0 : -s, s2];
      let x = start.x, y = start.y, h = start.th, T = 0;
      for (let k = 0; k < 3; k++) {
        const u = senses[k], dur = segs[k] * rho;
        if (u === 0) { x += dur * Math.cos(h); y += dur * Math.sin(h); }
        else {
          const h1 = h + u * segs[k];
          x += u * rho * (nx(h1 - u * beta) - nx(h - u * beta));
          y += u * rho * (ny(h1 - u * beta) - ny(h - u * beta));
          h = h1;
        }
        T += dur;
      }
      x += wx * T; y += wy * T;
      const err = Math.hypot(x - goal.x, y - goal.y) + Math.abs(Math.atan2(Math.sin(h - goal.th), Math.cos(h - goal.th)));
      if (err < 1e-6) out.push({ s, s2, three: !straight, segs, senses, T });
    }

    // Candidate zeros of fn on [lo, hi], given |fn'| <= M.
    function zeros(fn, lo, hi, M, hit) {
      if (hi < lo - EPS) return;
      if (hi - lo <= EPS) { hit(lo); return; }
      hit(lo); hit(hi);
      let budget = 200000;
      const stack = [[lo, hi, fn(lo), fn(hi)]];
      while (stack.length && budget-- > 0) {
        const [a, b, fa, fb] = stack.pop();
        const half = 0.5 * (b - a), m = a + half, fm = fn(m);
        if (Math.abs(fm) > M * half) continue;
        if (half < 2e-3 && (fa > 0) !== (fb > 0)) {
          let u = a, v = b, fu = fa;
          for (let i = 0; i < 52; i++) {
            const c = 0.5 * (u + v), fc = fn(c);
            if ((fc > 0) === (fu > 0)) { u = c; fu = fc; } else v = c;
          }
          hit(0.5 * (u + v));
          // A second or third zero may share this interval.
          if (half > 1e-7) stack.push([a, m, fa, fm], [m, b, fm, fb]);
          continue;
        }
        if (half < 1e-7) { hit(m); continue; }
        stack.push([a, m, fa, fm], [m, b, fm, fb]);
      }
    }

    for (const s of [1, -1]) {
      const sx = nx(start.th - s * beta), sy = ny(start.th - s * beta);
      const base = wrap2(s * (goal.th - start.th));

      // Same-sense turns with a straight segment: closed form.
      {
        const Dx0 = gx - s * rho * (nx(goal.th - s * beta) - sx);
        const Dy0 = gy - s * rho * (ny(goal.th - s * beta) - sy);
        for (let m = 0; m < 2; m++) {
          const Th = base + m * TAU;
          const Dx = Dx0 - wx * rho * Th, Dy = Dy0 - wy * rho * Th;
          const D2 = Dx * Dx + Dy * Dy;
          if (D2 < 1e-16 * rho * rho) {
            const a = Th < TAU - EPS ? Th : Th - TAU + EPS;
            const b = inTurn(Th - a);
            if (inTurn(a) !== null && b !== null) record('CSC', s, a, { p: 0, s2: s }, b);
            continue;
          }
          const q = Dx * wx + Dy * wy, k = 1 - W * W;
          const p = (-q + Math.sqrt(q * q + k * D2)) / k;
          const h = Math.atan2(Dy - p * wy, Dx - p * wx);
          const a = wrap2(s * (h - start.th));
          const b = inTurn(Th - a);
          if (b !== null) record('CSC', s, a, { p, s2: s }, b);
        }
      }

      // Opposite-sense turns with a straight segment.
      {
        const s2 = -s;
        const delta = wrap2(s * (goal.th - start.th));
        const Dx0 = gx + s * rho * (sx + nx(goal.th + s * beta));
        const Dy0 = gy + s * rho * (sy + ny(goal.th + s * beta));
        for (const k of [0, 1]) {
          const shift = -delta + k * TAU; // b = a + shift
          const lo = Math.max(0, -shift), hi = Math.min(TAU, TAU - shift);
          const V = (a) => {
            const h = start.th + s * a, T = rho * (2 * a + shift);
            return [h, Dx0 - 2 * s * rho * cb * nx(h) - wx * T, Dy0 - 2 * s * rho * cb * ny(h) - wy * T];
          };
          const F = (a) => { const [h, vx, vy] = V(a); return (Math.cos(h) + wx) * vy - (Math.sin(h) + wy) * vx; };
          const Vmax = Math.hypot(Dx0, Dy0) + 2 * rho + W * rho * 4 * TAU;
          const M = Vmax + (1 + W) * 2 * rho * (1 + W);
          zeros(F, lo, hi, M, (a0) => {
            const [h, vx, vy] = V(a0);
            const ux = Math.cos(h) + wx, uy = Math.sin(h) + wy;
            const p = (vx * ux + vy * uy) / (ux * ux + uy * uy);
            const a = inTurn(a0), b = inTurn(a0 + shift);
            if (p > -1e-7 && a !== null && b !== null) record('CSC', s, a, { p: Math.max(0, p), s2 }, b);
          });
        }
      }

      // Three arcs, turning s, -s, s.  The total time depends only on the middle angle c.
      {
        const Dx = gx - s * rho * (nx(goal.th - s * beta) - sx);
        const Dy = gy - s * rho * (ny(goal.th - s * beta) - sy);
        for (const k of [-1, 0, 1]) {
          const sum = base + k * TAU; // a + b - c
          const lo = Math.max(0, -sum), hi = Math.min(TAU, 2 * TAU - sum);
          const V = (c) => { const T = rho * (sum + 2 * c); return [Dx - wx * T, Dy - wy * T]; };
          const R = 4 * rho * cb;
          const G = (c) => { const [vx, vy] = V(c), e = R * Math.sin(0.5 * c); return vx * vx + vy * vy - e * e; };
          const Vmax = Math.hypot(Dx, Dy) + W * rho * 4 * TAU;
          zeros(G, lo, hi, 4 * rho * W * Vmax + 0.5 * R * R + 1e-9, (c) => {
            const [vx, vy] = V(c);
            const phis = Math.hypot(vx, vy) < 1e-9 * rho ? [start.th - s * 0.5 * c, start.th] : [Math.atan2(vy, vx)];
            for (const phi of phis) {
              const psi1 = phi + s * 0.5 * c;
              const a = wrap2(s * (psi1 - start.th));
              const b = inTurn(sum + c - a);
              if (b !== null) record('CCC', s, a, { c }, b);
            }
          });
        }
      }
    }
    out.sort((u, v) => u.T - v.T);
    return out;
  }

  // Exact analytical advancement over one constant-control segment.
  function advanceExact(st, dur, s, wx, wy, V, rho, betaHat) {
    if (dur <= 1e-15) return { ...st };
    if (s === 0) {
      const dxAir = V * Math.cos(st.psi) * dur;
      const dyAir = V * Math.sin(st.psi) * dur;
      return {
        x: st.x + dxAir + wx * dur,
        y: st.y + dyAir + wy * dur,
        ax: st.ax + dxAir,
        ay: st.ay + dyAir,
        psi: st.psi,
        t: st.t + dur,
      };
    }
    const psi1 = st.psi + s * (V / rho) * dur;
    const dxAir = s * rho * (Math.sin(psi1 - s * betaHat) - Math.sin(st.psi - s * betaHat));
    const dyAir = -s * rho * (Math.cos(psi1 - s * betaHat) - Math.cos(st.psi - s * betaHat));
    return {
      x: st.x + dxAir + wx * dur,
      y: st.y + dyAir + wy * dur,
      ax: st.ax + dxAir,
      ay: st.ay + dyAir,
      psi: psi1,
      t: st.t + dur,
    };
  }

  // Independent 4th-order Runge-Kutta verification of the exact ODEs:
  //   dx/dt = V cos(psi - betaHat*u) + wx
  //   dy/dt = V sin(psi - betaHat*u) + wy
  //   dpsi/dt = (V/rho) * u
  function verifyRK4(start, goal, sol, opts) {
    const V = opts.V !== undefined ? opts.V : 1.0;
    const rho = opts.rho;
    const betaHat = opts.betaHat;
    const wx = opts.wx;
    const wy = opts.wy;
    let x = start.x, y = start.y, psi = start.th;
    const omegaMax = V / rho;
    let maxU = 0;
    let maxTurnRateErr = 0;
    let maxBetaErr = 0;

    for (let k = 0; k < 3; k++) {
      const dur = sol.segs[k] * rho / V;
      if (dur <= 1e-15) continue;
      const u = sol.senses[k];
      if (Math.abs(u) > maxU) maxU = Math.abs(u);
      const beta = -u * betaHat;
      const wPsi = u * omegaMax;
      const rateErr = Math.max(0, Math.abs(wPsi) - omegaMax);
      const betaErr = Math.max(0, Math.abs(beta) - betaHat);
      if (rateErr > maxTurnRateErr) maxTurnRateErr = rateErr;
      if (betaErr > maxBetaErr) maxBetaErr = betaErr;

      const n = Math.min(400, Math.max(32, Math.ceil((dur * V) / (0.04 * rho))));
      const h = dur / n;
      for (let i = 0; i < n; i++) {
        const k1x = V * Math.cos(psi + beta) + wx;
        const k1y = V * Math.sin(psi + beta) + wy;
        const psi2 = psi + 0.5 * h * wPsi;
        const k2x = V * Math.cos(psi2 + beta) + wx;
        const k2y = V * Math.sin(psi2 + beta) + wy;
        const psi4 = psi + h * wPsi;
        const k4x = V * Math.cos(psi4 + beta) + wx;
        const k4y = V * Math.sin(psi4 + beta) + wy;
        x += (h / 6) * (k1x + 4 * k2x + k4x);
        y += (h / 6) * (k1y + 4 * k2y + k4y);
        psi = psi4;
      }
    }

    return {
      posErr: Math.hypot(x - goal.x, y - goal.y),
      angErr: Math.abs(wrapPi(psi - goal.th)),
      maxU,
      maxTurnRateErr,
      maxBetaErr,
      finalState: { x, y, th: psi },
    };
  }

  // Enrich a raw candidate solution with switch points, kink counts, and RK4 verification.
  function finalizeCandidate(start, goal, raw, opts) {
    const V = opts.V !== undefined ? opts.V : 1.0;
    const rho = opts.rho;
    const betaHat = opts.betaHat;
    const wx = opts.wx;
    const wy = opts.wy;

    let cur = { x: start.x, y: start.y, ax: start.x, ay: start.y, psi: start.th, t: 0 };
    const switchGround = [];
    const switchAir = [];
    const activeIndices = [];
    for (let k = 0; k < 3; k++) {
      if (raw.segs[k] * rho / V > 1e-6) activeIndices.push(k);
    }

    const segEnds = [];
    for (let k = 0; k < 3; k++) {
      const dur = raw.segs[k] * rho / V;
      cur = advanceExact(cur, dur, raw.senses[k], wx, wy, V, rho, betaHat);
      segEnds.push(cur);
    }

    // Record switch points between active consecutive segments with distinct controls.
    const kinks = [];
    for (let idx = 0; idx < activeIndices.length - 1; idx++) {
      const i1 = activeIndices[idx];
      const i2 = activeIndices[idx + 1];
      const s1 = raw.senses[i1];
      const s2 = raw.senses[i2];
      if (s1 !== s2) {
        const pt = segEnds[i1];
        const kinkRad = Math.abs(s2 - s1) * betaHat;
        switchGround.push({ x: pt.x, y: pt.y, t: pt.t, kinkRad });
        switchAir.push({ x: pt.ax, y: pt.ay, t: pt.t, kinkRad });
        kinks.push({ t: pt.t, kinkRad, fromSense: s1, toSense: s2 });
      }
    }

    const rk4 = verifyRK4(start, goal, raw, opts);
    return {
      word: raw.word,
      displayWord: displayWord(raw.word),
      T: raw.T,
      segs: raw.segs,
      senses: raw.senses,
      centers: raw.centers,
      switchGround,
      switchAir,
      kinks,
      virtualGoal: { x: goal.x - wx * raw.T, y: goal.y - wy * raw.T, th: goal.th },
      rk4,
    };
  }

  // Solve for the minimum-time skid-to-turn path across all 8 candidate families.
  function solve(start, goal, opts) {
    const V = opts.V !== undefined ? opts.V : 1.0;
    const rho = opts.rho;
    const betaHat = opts.betaHat;
    const wx = opts.wx;
    const wy = opts.wy;
    const W = Math.hypot(wx, wy);

    if (!(V > 0 && rho > 0 && W < V - 1e-9)) {
      return { best: null, candidates: [] };
    }

    // Zero-distance coincidence check.
    if (
      Math.hypot(goal.x - start.x, goal.y - start.y) < 1e-10 &&
      Math.abs(wrapPi(goal.th - start.th)) < 1e-8
    ) {
      const c0 = circleCenter(start.x, start.y, start.th, 1, rho, betaHat);
      const raw = { word: 'LSL', T: 0, segs: [0, 0, 0], senses: [1, 0, 1], centers: [c0, null, c0] };
      const fin = finalizeCandidate(start, goal, raw, opts);
      return { best: fin, candidates: [fin] };
    }

    // Fastest solution of each of the eight families.
    const candidates = [];
    const seen = new Set();
    for (const r of allRoots(start, goal, rho, betaHat, wx / V, wy / V)) {
      const [a, mid, b] = r.segs;
      const L = (u) => (u > 0 ? 'L' : 'R');
      const word = r.three ? `${L(r.s)}${L(-r.s)}${L(r.s)}_${mid >= Math.PI ? 'g' : 'a'}` : `${L(r.s)}S${L(r.s2)}`;
      if (seen.has(word)) continue;
      seen.add(word);
      const T = r.T / V;
      const c0 = circleCenter(start.x, start.y, start.th, r.s, rho, betaHat);
      const cf = circleCenter(goal.x - wx * T, goal.y - wy * T, goal.th, r.s2, rho, betaHat);
      let cm = null;
      if (r.three) {
        const psi1 = start.th + r.s * a;
        cm = {
          x: c0.x + 2 * r.s * rho * Math.cos(betaHat) * Math.sin(psi1),
          y: c0.y - 2 * r.s * rho * Math.cos(betaHat) * Math.cos(psi1),
        };
      }
      candidates.push(finalizeCandidate(start, goal, { word, T, segs: r.segs, senses: r.senses, centers: [c0, cm, cf] }, opts));
    }

    candidates.sort((a, b) => a.T - b.T);
    return { best: candidates[0] || null, candidates };
  }

  // Sample ground-frame and air-relative trajectories with exact segment-boundary knots
  // so discontinuous sideslip beta(t) and air-relative course psi(t) + beta(t) render cleanly.
  function samplePath(start, sol, opts, step = 0.04) {
    const V = opts.V !== undefined ? opts.V : 1.0;
    const rho = opts.rho;
    const betaHat = opts.betaHat;
    const wx = opts.wx;
    const wy = opts.wy;

    const ground = [];
    const air = [];
    let cur = { x: start.x, y: start.y, ax: start.x, ay: start.y, psi: start.th, t: 0 };

    let hasActive = false;
    for (let k = 0; k < 3; k++) {
      const dur = sol.segs[k] * rho / V;
      if (dur <= 1e-12) continue;
      hasActive = true;
      const s = sol.senses[k];
      const beta = -s * betaHat;
      const n = Math.max(2, Math.ceil((dur * V) / step));
      for (let i = 0; i <= n; i++) {
        const dt = (dur * i) / n;
        const st = advanceExact(cur, dt, s, wx, wy, V, rho, betaHat);
        ground.push({
          x: st.x, y: st.y, psi: st.psi, beta, courseAir: st.psi + beta, u: s, t: st.t, seg: k,
        });
        air.push({
          x: st.ax, y: st.ay, psi: st.psi, beta, courseAir: st.psi + beta, u: s, t: st.t, seg: k,
        });
      }
      cur = advanceExact(cur, dur, s, wx, wy, V, rho, betaHat);
    }

    if (!hasActive) {
      const pt = { x: start.x, y: start.y, psi: start.th, beta: 0, courseAir: start.th, u: 0, t: 0, seg: 0 };
      ground.push(pt);
      air.push(pt);
    }

    return { ground, air };
  }

  // Presets ordered alphabetically by label (no author names).
  const PRESETS = [
    {
      id: 'crosswind-loop',
      label: 'Crosswind loop',
      start: { x: -1.3, y: -1.6, th: 0.0 },
      goal: { x: 1.0, y: -1.6, th: 0.0 },
      rho: 1.35,
      betaDeg: 14,
      windSpeed: 0.50,
      windDirDeg: -90,
    },
    {
      id: 'crosswind-sturn',
      label: 'Crosswind S-turn',
      start: { x: -3.2, y: -2.0, th: -0.6 },
      goal: { x: 2.6, y: 1.0, th: -0.9 },
      rho: 1.35,
      betaDeg: 16,
      windSpeed: 0.32,
      windDirDeg: -90,
    },
    {
      id: 'headwind-cruise',
      label: 'Headwind cruise',
      start: { x: -3.5, y: -1.8, th: 0.0 },
      goal: { x: 1.8, y: 1.8, th: Math.PI / 2 },
      rho: 1.35,
      betaDeg: 15,
      windSpeed: 0.30,
      windDirDeg: 180,
    },
    {
      id: 'windless-sturn',
      label: 'Windless S-turn',
      start: { x: -3.2, y: -1.5, th: 1.2 },
      goal: { x: 3.2, y: 1.5, th: 1.2 },
      rho: 1.35,
      betaDeg: 18,
      windSpeed: 0.0,
      windDirDeg: 0,
    },
  ];

  return {
    WORDS,
    PRESETS,
    mod2pi,
    wrapPi,
    displayWord,
    circleCenter,
    evalWordAir,
    solve,
    samplePath,
    verifyRK4,
  };
})();

if (typeof window !== 'undefined') window.SkidToTurn = SkidToTurn;
if (typeof module !== 'undefined' && module.exports) module.exports = SkidToTurn;
