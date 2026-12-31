// Speed-varying minimum-time rendezvous with a moving and maneuvering target.
// Follows Levin and DeLaurentis (JGCD, 2026) and Levin (Purdue Ph.D. thesis, 2025, Ch. 6):
// decoupled constant-curvature Dubins path + 7-arc axial speed profile + scalar residual root search.

const MovingGoalRendezvous = (() => {
  const WORDS = ['LSL', 'RSR', 'LSR', 'RSL', 'RLR', 'LRL'];
  const TWO_PI = 2 * Math.PI;
  const EPS = 1e-9;

  // Integrate the target kinematics:
  //   xdot = v cos(th), ydot = v sin(th), thdot = aLat / v, vdot = aX
  function rk4Step(s, h, aX, aLat) {
    const f = (x, y, th, v) => {
      const vs = Math.max(v, 1e-3);
      return [vs * Math.cos(th), vs * Math.sin(th), aLat / vs, aX];
    };
    const k1 = f(s.x, s.y, s.th, s.v);
    const k2 = f(s.x + 0.5 * h * k1[0], s.y + 0.5 * h * k1[1], s.th + 0.5 * h * k1[2], s.v + 0.5 * h * k1[3]);
    const k3 = f(s.x + 0.5 * h * k2[0], s.y + 0.5 * h * k2[1], s.th + 0.5 * h * k2[2], s.v + 0.5 * h * k2[3]);
    const k4 = f(s.x + h * k3[0], s.y + h * k3[1], s.th + h * k3[2], s.v + h * k3[3]);
    return {
      t: s.t + h,
      x: s.x + (h / 6) * (k1[0] + 2 * k2[0] + 2 * k3[0] + k4[0]),
      y: s.y + (h / 6) * (k1[1] + 2 * k2[1] + 2 * k3[1] + k4[1]),
      th: s.th + (h / 6) * (k1[2] + 2 * k2[2] + 2 * k3[2] + k4[2]),
      v: s.v + (h / 6) * (k1[3] + 2 * k2[3] + 2 * k3[3] + k4[3]),
    };
  }

  function targetState(t, target, maxStep = 0.05) {
    if (t <= 0) return { t: 0, x: target.x, y: target.y, th: target.th, v: target.v };
    if (Math.abs(target.aX) < EPS && Math.abs(target.aLat) < EPS) {
      return {
        t,
        x: target.x + target.v * Math.cos(target.th) * t,
        y: target.y + target.v * Math.sin(target.th) * t,
        th: target.th,
        v: target.v,
      };
    }
    const n = Math.max(1, Math.ceil(t / maxStep));
    const h = t / n;
    let s = { t: 0, x: target.x, y: target.y, th: target.th, v: target.v };
    for (let i = 0; i < n; i++) {
      if (s.v <= 1) break;
      s = rk4Step(s, h, target.aX, target.aLat);
    }
    return s;
  }

  function sampleTarget(tEnd, target, n = 200) {
    const pts = [{ t: 0, x: target.x, y: target.y, th: target.th, v: target.v }];
    if (tEnd <= 0 || n <= 0) return pts;
    const dt = tEnd / n;
    const sub = Math.max(1, Math.ceil(dt / 0.05));
    const h = dt / sub;
    let s = pts[0];
    for (let i = 0; i < n; i++) {
      for (let j = 0; j < sub; j++) {
        if (s.v <= 1) break;
        s = rk4Step(s, h, target.aX, target.aLat);
      }
      pts.push(s);
    }
    return pts;
  }

  // 7-arc axial speed profile compatible with a constant-radius Dubins path (Sec. 6.3, Eqs. 6.25-6.32).
  // Returns null if Vref > Vmax or minimum arclength d_x1 + d_x7 exceeds total path length dlat.
  function axialSpeedProfile(word, segs, v0, vf, vMax, aXMin, aXMax) {
    const [d1, d2, d3] = segs;
    const dlat = d1 + d2 + d3;
    const vRef = Math.max(v0, vf);
    if (vRef > vMax + 1e-6 || v0 <= 0 || vf <= 0 || aXMax <= 0 || aXMin >= 0) return null;

    // Arc 1: accelerate v0 -> vRef at aXMax; Arc 7: decelerate vRef -> vf at aXMin
    const dx1 = vRef > v0 ? (vRef * vRef - v0 * v0) / (2 * aXMax) : 0;
    const dx7 = vf < vRef ? (vf * vf - vRef * vRef) / (2 * aXMin) : 0;

    // Minimum required arclength (Eq. 6.26)
    if (dx1 + dx7 > dlat + 1e-7) return null;

    // Holding arcs 2 and 6 on the turn segments (Eqs. 6.27-6.28)
    let dx2 = 0, dx6 = 0;
    if (v0 <= vf) {
      dx2 = Math.max(d1 - dx1, 0);
      const ddx6 = Math.max(dx1 - d1 - d2, 0);
      dx6 = Math.max(d3 - ddx6, 0);
    } else {
      dx6 = Math.max(d3 - dx7, 0);
      const ddx2 = Math.max(dx7 - d3 - d2, 0);
      dx2 = Math.max(d1 - ddx2, 0);
    }

    // Remaining arclength on the middle segment (Eq. 6.29)
    const dz = Math.max(0, dlat - dx1 - dx2 - dx6 - dx7);
    const isCSC = word[1] === 'S';

    let vPeak = vRef, dx3 = 0, dx4 = 0, dx5 = 0;
    if (isCSC && dz > 1e-9 && vMax > vRef + 1e-9) {
      // Zoom up to vPeak <= vMax and brake back to vRef before the final turn (Eqs. 6.30-6.31)
      const dx3Bar = (-aXMin * dz) / (aXMax - aXMin);
      const vf3Bar = Math.sqrt(Math.max(vRef * vRef, vRef * vRef + 2 * dx3Bar * aXMax));
      vPeak = Math.min(vMax, vf3Bar);
      dx3 = Math.max(0, (vPeak * vPeak - vRef * vRef) / (2 * aXMax));
      dx5 = Math.max(0, (vRef * vRef - vPeak * vPeak) / (2 * aXMin));
      dx4 = Math.max(0, dz - dx3 - dx5);
    } else {
      // CCC paths (or no room / no speed headroom to zoom): cruise at vRef
      dx4 = dz;
    }

    const raw = [
      [1, dx1, v0, vRef, aXMax],
      [2, dx2, vRef, vRef, 0],
      [3, dx3, vRef, vPeak, aXMax],
      [4, dx4, vPeak, vPeak, 0],
      [5, dx5, vPeak, vRef, aXMin],
      [6, dx6, vRef, vRef, 0],
      [7, dx7, vRef, vf, aXMin],
    ];

    const arcs = [];
    let tCum = 0, dCum = 0;
    const activeArcs = [];
    for (const [index, d, va, vb, ax] of raw) {
      const dt = d > 1e-9 ? (2 * d) / (va + vb) : 0;
      arcs.push({ index, d, v0: va, vf: vb, ax, dt, t0: tCum, t1: tCum + dt, d0: dCum, d1: dCum + d });
      if (d > 1e-4) activeArcs.push(index);
      tCum += dt;
      dCum += d;
    }

    return { tf: tCum, vRef, vPeak, dlat, dz: isCSC ? dz : 0, arcs, activeArcs };
  }

  // Evaluate all 6 Dubins candidates and their 7-arc travel times for a target pose at guessed time tHat.
  function evalAtState(start, tgt, params) {
    const vRef = Math.max(start.v, tgt.v);
    if (vRef > params.vMax + 1e-6 || tgt.v <= 1 || params.aLatMax <= 0) {
      return { r: NaN, vRef, byWord: {}, best: null };
    }
    const r = (vRef * vRef) / params.aLatMax;
    const dx = tgt.x - start.x;
    const dy = tgt.y - start.y;
    const D = Math.hypot(dx, dy) / r;
    const theta = Math.atan2(dy, dx);
    const alpha = DubinsCore.mod2pi(start.th - theta);
    const beta = DubinsCore.mod2pi(tgt.th - theta);
    const cands = DubinsCore.candidates(alpha, beta, D);

    const byWord = {};
    let best = null;
    for (const word of WORDS) {
      const tpq = cands[word];
      if (!tpq) continue;
      const segs = [tpq[0] * r, tpq[1] * r, tpq[2] * r];
      const profile = axialSpeedProfile(word, segs, start.v, tgt.v, params.vMax, params.aXMin, params.aXMax);
      if (!profile) continue;
      const entry = { word, tpq, segs, r, profile, tf: profile.tf };
      byWord[word] = entry;
      if (!best || entry.tf < best.tf) best = entry;
    }
    return { r, vRef, byWord, best };
  }

  // Refine a single word's residual eps_w(tHat) = tHat - t_{f,w}(tHat) = 0 on [tA, tB].
  function bisectWord(word, start, target, sA, tA, tB, eA, params) {
    let lo = tA, hi = tB, sLo = sA, eLo = eA;
    for (let iter = 0; iter < 42; iter++) {
      const mid = 0.5 * (lo + hi);
      const sMid = advanceTarget(sLo, mid - lo, target);
      const ev = evalAtState(start, sMid, params);
      const cand = ev.byWord[word];
      if (!cand) return null;
      const eMid = mid - cand.tf;
      if ((eLo <= 0 && eMid <= 0) || (eLo >= 0 && eMid >= 0)) {
        lo = mid; sLo = sMid; eLo = eMid;
      } else {
        hi = mid;
      }
      if (hi - lo < 1e-8) break;
    }
    const tRoot = 0.5 * (lo + hi);
    const sRoot = advanceTarget(sLo, tRoot - lo, target);
    const ev = evalAtState(start, sRoot, params);
    const cand = ev.byWord[word];
    if (!cand || Math.abs(tRoot - cand.tf) > 1e-3) return null;
    return {
      t: tRoot,
      word,
      r: cand.r,
      tpq: cand.tpq,
      segs: cand.segs,
      profile: cand.profile,
      start: { ...start },
      targetAtMeet: sRoot,
      residual: tRoot - cand.tf,
    };
  }

  function advanceTarget(s0, dt, target) {
    if (dt <= 0) return s0;
    const sub = Math.max(1, Math.ceil(dt / 0.05));
    const h = dt / sub;
    let s = s0;
    for (let i = 0; i < sub; i++) {
      if (s.v <= 1) break;
      s = rk4Step(s, h, target.aX, target.aLat);
    }
    return s;
  }

  // Scan tHat in [0, tMax] to find the earliest continuous rendezvous root and build residual curves.
  function solve(start, target, params, tMax = 200, dt = 0.1) {
    const steps = Math.floor(tMax / dt);
    let sPrev = { t: 0, x: target.x, y: target.y, th: target.th, v: target.v };
    let evPrev = evalAtState(start, sPrev, params);
    let bestRoot = null;
    if (evPrev.best && evPrev.best.tf <= 1e-6) {
      const c0 = evPrev.best;
      bestRoot = {
        t: 0,
        word: c0.word,
        r: c0.r,
        tpq: c0.tpq,
        segs: c0.segs,
        profile: c0.profile,
        start: { ...start },
        targetAtMeet: { ...sPrev },
        residual: -c0.tf,
      };
    }
    let firstJump = null;
    const curve = [];
    const jumpThreshold = 5 * dt;

    for (let i = 1; i <= steps; i++) {
      const t = i * dt;
      const sCur = advanceTarget(sPrev, dt, target);
      if (sCur.v <= 2 || sCur.v > params.vMax + 1e-6) {
        if (sCur.v <= 2) break;
      }
      const evCur = evalAtState(start, sCur, params);

      // Record curve point for plotting
      const row = { t, epsMin: evCur.best ? t - evCur.best.tf : null, byWord: {} };
      for (const w of WORDS) {
        if (evCur.byWord[w]) row.byWord[w] = t - evCur.byWord[w].tf;
      }
      curve.push(row);

      if (evPrev) {
        // Check combined residual jump across zero (like Example 2 of Levin Ch. 6)
        if (!firstJump && evPrev.best && evCur.best) {
          const e0 = (t - dt) - evPrev.best.tf;
          const e1 = t - evCur.best.tf;
          if (e0 < 0 && e1 > 0 && Math.abs(evCur.best.tf - evPrev.best.tf) >= jumpThreshold) {
            firstJump = { t, eBefore: e0, eAfter: e1, wordBefore: evPrev.best.word, wordAfter: evCur.best.word };
          }
        }
        // Check each word's continuous sign change (Eq. 6.33)
        for (const w of WORDS) {
          const c0 = evPrev.byWord[w];
          const c1 = evCur.byWord[w];
          if (!c0 && !c1) continue;
          let tA = t - dt, tB = t, sA = sPrev, eA = c0 ? tA - c0.tf : null, eB = c1 ? tB - c1.tf : null;
          if (!c0 || !c1) {
            // The word exists at only one end: locate the edge of its domain by bisection.
            let lo = t - dt, hi = t;
            for (let k = 0; k < 40; k++) {
              const mid = 0.5 * (lo + hi);
              const has = !!evalAtState(start, advanceTarget(sPrev, mid - (t - dt), target), params).byWord[w];
              if (has === !!c0) lo = mid; else hi = mid;
            }
            const tEdge = c0 ? lo : hi;
            const sEdge = advanceTarget(sPrev, tEdge - (t - dt), target);
            const cE = evalAtState(start, sEdge, params).byWord[w];
            if (!cE) continue;
            if (c0) { tB = tEdge; eB = tEdge - cE.tf; }
            else { tA = tEdge; sA = sEdge; eA = tEdge - cE.tf; }
          }
          const hitEdge = !c0 || !c1;
          if ((eA <= 0 && eB >= 0) || (eA >= 0 && eB <= 0)) {
            const root = bisectWord(w, start, target, sA, tA, tB, eA, params);
            if (root && (!bestRoot || root.t < bestRoot.t)) {
              bestRoot = root;
            }
          }
          if (hitEdge || Math.abs(eA) < 2.0 || Math.abs(eB) < 2.0 || Math.abs(eB - eA) > 5.0) {
            // Subdivide near domain boundaries, 2*pi branch wraps, or near-zero passes
            // to catch roots hidden behind a wrap or narrow double-root inside one step.
            const nSub = 8;
            let tSub0 = tA, sSub0 = sA, eSub0 = eA;
            for (let sub = 1; sub <= nSub; sub++) {
              const tSub1 = tA + ((tB - tA) * sub) / nSub;
              const sSub1 = advanceTarget(sSub0, tSub1 - tSub0, target);
              const cSub1 = evalAtState(start, sSub1, params).byWord[w];
              if (!cSub1) break;
              const eSub1 = tSub1 - cSub1.tf;
              if ((eSub0 <= 0 && eSub1 >= 0) || (eSub0 >= 0 && eSub1 <= 0)) {
                const root = bisectWord(w, start, target, sSub0, tSub0, tSub1, eSub0, params);
                if (root && (!bestRoot || root.t < bestRoot.t)) bestRoot = root;
              }
              tSub0 = tSub1; sSub0 = sSub1; eSub0 = eSub1;
            }
          }
        }
      }

      sPrev = sCur;
      evPrev = evCur;
    }

    return {
      solution: bestRoot,
      jump: firstJump,
      curve,
      tMax,
    };
  }

  // Evaluate exact vehicle pose at arc length s along a 3-segment Dubins path.
  function poseAtArclength(start, word, segs, r, s) {
    const types = { L: 1, S: 0, R: -1 };
    let rem = Math.max(0, Math.min(s, segs[0] + segs[1] + segs[2]));
    let x = start.x, y = start.y, th = start.th;
    for (let i = 0; i < 3; i++) {
      const letter = word[i];
      const len = segs[i];
      const take = i === 2 ? rem : Math.min(rem, len);
      const sgn = types[letter];
      if (letter === 'S') {
        x += take * Math.cos(th);
        y += take * Math.sin(th);
      } else {
        const dth = (sgn / r) * take;
        x += r * (Math.sin(th + dth) - Math.sin(th)) * sgn;
        y += r * (-Math.cos(th + dth) + Math.cos(th)) * sgn;
        th += dth;
      }
      if (rem <= len + 1e-9 || i === 2) {
        return { x, y, th, kappa: sgn / r, segIndex: i };
      }
      rem -= len;
    }
    return { x, y, th, kappa: 0, segIndex: 2 };
  }

  // Exact analytical state along the solved 7-arc speed-varying trajectory at time t in [0, sol.t].
  function stateAtTime(sol, t) {
    const tc = Math.max(0, Math.min(t, sol.t));
    const arcs = sol.profile.arcs;
    let arc = arcs[arcs.length - 1];
    for (let i = 0; i < arcs.length; i++) {
      if (arcs[i].dt > 0 && tc <= arcs[i].t1 + 1e-9) {
        arc = arcs[i];
        break;
      }
    }
    const tau = Math.max(0, Math.min(tc - arc.t0, arc.dt));
    const v = arc.v0 + arc.ax * tau;
    const d = arc.d0 + arc.v0 * tau + 0.5 * arc.ax * tau * tau;
    const pose = poseAtArclength(sol.start, sol.word, sol.segs, sol.r, d);
    return {
      t: tc,
      d,
      v,
      ax: arc.ax,
      x: pose.x,
      y: pose.y,
      th: pose.th,
      kappa: pose.kappa,
      aLat: pose.kappa * v * v,
      arcIndex: arc.index,
      segIndex: pose.segIndex,
    };
  }

  function sampleTrajectory(sol, n = 360) {
    const pts = [];
    for (let i = 0; i <= n; i++) {
      pts.push(stateAtTime(sol, (sol.t * i) / n));
    }
    return pts;
  }

  // =========================================================================
  // W48: Constant-speed Dubins car pose-matching rendezvous and time-varying
  // wind equivalence (Buzikov and Galyaev, Automatica, vol. 135, 109968, 2022).
  // Implements all 10 algebraic equations (Eqs. 9, 11, 13, 15) over the 3D
  // reachable-set boundary B~(t).
  // =========================================================================
  const PoseWind = (() => {
    const mod2pi = (a) => ((a % TWO_PI) + TWO_PI) % TWO_PI;
    const wrapPi = (a) => {
      let d = mod2pi(a + Math.PI) - Math.PI;
      return d;
    };
    const atan2Pos = (y, x) => mod2pi(Math.atan2(y, x));

    // Built-in scenarios (normalized / physical units).
    // Wind modes solve air-relative virtual target E_a(t) = (xg - Wx(t), yg - Wy(t), phig)
    // and add W(t) = \int_0^t w(tau) dtau to recover the exact ground-frame trajectory.
    const SCENARIOS = {
      'turning-wind': {
        label: 'Time-varying turning wind',
        isWind: true,
        start: { x: 0, y: 0, th: 0 },
        target: { x: 4.2, y: 2.2, th: 70 * Math.PI / 180 },
        v: 1.0,
        r: 1.0,
        windAmp: 0.42,
        windFreq: 0.45,
        windPhase: 0.3,
        tMax: 24,
      },
      'oscillating-wind': {
        label: 'Oscillating crosswind',
        isWind: true,
        start: { x: 0, y: 0, th: 0.25 * Math.PI },
        target: { x: 4.5, y: 1.0, th: -0.25 * Math.PI },
        v: 1.0,
        r: 1.0,
        windAmp: 0.48,
        windFreq: 0.75,
        windPhase: 0.0,
        tMax: 24,
      },
      'circular-target': {
        label: 'Circular moving target',
        isWind: false,
        start: { x: 0, y: 0, th: Math.PI / 2 },
        target: { x: 1.5, y: -1.5, th: 0, speed: 0.568, omega: Math.PI / (2 * (Math.PI + 1)), radius: 1.5, cx: 3.0, cy: -1.5 },
        v: 1.0,
        r: 1.0,
        windAmp: 0,
        windFreq: 0,
        windPhase: 0,
        tMax: 16,
      },
      'rotating-heading': {
        label: 'Rotating-heading target',
        isWind: false,
        start: { x: 0, y: 0, th: Math.PI / 2 },
        target: { x: 1 - 3 / Math.SQRT2, y: 0, th: Math.PI / 2, vx: 0, vy: (8 + 2 * Math.SQRT2) / (5 * Math.PI), dphi: 0.2 },
        v: 1.0,
        r: 1.0,
        windAmp: 0,
        windFreq: 0,
        windPhase: 0,
        tMax: 14,
      },
      'straight-target': {
        label: 'Straight moving target',
        isWind: false,
        start: { x: 0, y: 0, th: Math.PI / 2 },
        target: { x: -3.0, y: 0, th: Math.PI / 2, vx: 0, vy: 2 / (Math.PI + 1), dphi: 0 },
        v: 1.0,
        r: 1.0,
        windAmp: 0,
        windFreq: 0,
        windPhase: 0,
        tMax: 16,
      },
    };

    // Exact wind velocity w(t) and analytical drift integral W(t) = \int_0^t w(tau) dtau.
    function windAt(cfg, t) {
      const w0 = cfg.windAmp || 0;
      const om = cfg.windFreq || 0;
      const ph = cfg.windPhase || 0;
      if (!cfg.isWind || Math.abs(w0) < 1e-12) {
        return { wx: 0, wy: 0, Wx: 0, Wy: 0 };
      }
      if (cfg.scenario === 'oscillating-wind') {
        const wx = w0 * Math.sin(om * t + ph);
        const wy = 0.5 * w0 * Math.cos(om * t + ph);
        let Wx, Wy;
        if (Math.abs(om) > 1e-7) {
          Wx = (w0 / om) * (Math.cos(ph) - Math.cos(om * t + ph));
          Wy = (0.5 * w0 / om) * (Math.sin(om * t + ph) - Math.sin(ph));
        } else {
          Wx = w0 * Math.sin(ph) * t;
          Wy = 0.5 * w0 * Math.cos(ph) * t;
        }
        return { wx, wy, Wx, Wy };
      }
      // Turning wind: w(t) = w0 * (cos(om*t + ph), sin(om*t + ph))
      const wx = w0 * Math.cos(om * t + ph);
      const wy = w0 * Math.sin(om * t + ph);
      let Wx, Wy;
      if (Math.abs(om) > 1e-7) {
        Wx = (w0 / om) * (Math.sin(om * t + ph) - Math.sin(ph));
        Wy = (w0 / om) * (Math.cos(ph) - Math.cos(om * t + ph));
      } else {
        Wx = w0 * Math.cos(ph) * t;
        Wy = w0 * Math.sin(ph) * t;
      }
      return { wx, wy, Wx, Wy };
    }

    // Target pose in ground coordinates (or air-relative virtual target when in wind mode).
    function targetPose(cfg, t) {
      if (cfg.isWind) {
        const w = windAt(cfg, t);
        return {
          x: cfg.target.x - w.Wx,
          y: cfg.target.y - w.Wy,
          th: cfg.target.th,
          gx: cfg.target.x,
          gy: cfg.target.y,
          wx: w.wx,
          wy: w.wy,
          Wx: w.Wx,
          Wy: w.Wy,
        };
      }
      if (cfg.scenario === 'circular-target') {
        const om = cfg.target.omega;
        const R = cfg.target.radius;
        // Center offset relative to draggable target start (x0, y0)
        const cx = cfg.target.x + R;
        const cy = cfg.target.y;
        const ang = om * t;
        const x = cx - R * Math.cos(ang);
        const y = cy + R * Math.sin(ang);
        const th = cfg.target.th - ang;
        return { x, y, th, gx: x, gy: y, wx: 0, wy: 0, Wx: 0, Wy: 0 };
      }
      if (cfg.scenario === 'rotating-heading') {
        const x = cfg.target.x + cfg.target.vx * t;
        const y = cfg.target.y + cfg.target.vy * t;
        const th = cfg.target.th + cfg.target.dphi * t;
        return { x, y, th, gx: x, gy: y, wx: 0, wy: 0, Wx: 0, Wy: 0 };
      }
      // Uniform straight moving target
      const x = cfg.target.x + cfg.target.vx * t;
      const y = cfg.target.y + cfg.target.vy * t;
      const th = cfg.target.th + (cfg.target.dphi || 0) * t;
      return { x, y, th, gx: x, gy: y, wx: 0, wy: 0, Wx: 0, Wy: 0 };
    }

    // Transform air-frame pose (x, y, th) into canonical Dubins frame starting at (0, 0, pi/2) with unit radius.
    function toCanonical(cfg, pose) {
      const a0 = Math.PI / 2 - cfg.start.th;
      const ca = Math.cos(a0), sa = Math.sin(a0);
      const dx = (pose.x - cfg.start.x) / cfg.r;
      const dy = (pose.y - cfg.start.y) / cfg.r;
      return {
        x: dx * ca - dy * sa,
        y: dx * sa + dy * ca,
        phi: pose.th + a0,
      };
    }

    function fromCanonical(cfg, cx, cy, cphi) {
      const a0 = cfg.start.th - Math.PI / 2;
      const ca = Math.cos(a0), sa = Math.sin(a0);
      return {
        x: cfg.start.x + cfg.r * (cx * ca - cy * sa),
        y: cfg.start.y + cfg.r * (cx * sa + cy * ca),
        th: cphi + a0,
      };
    }

    // Evaluate canonical CSC terminal pose P_CSC^{s,sigma}(tBar; tau1, tau2) (Eq. 6).
    function evalCanonicalCSC(s, sigma, tBar, tau1, tau2) {
      const t = Math.max(0, tBar);
      if (t <= tau1) {
        const phi = Math.PI / 2 + s * t;
        return {
          x: s * (Math.cos(t) - 1),
          y: Math.sin(t),
          phi,
          u: s,
        };
      }
      if (t <= tau2) {
        const dt = t - tau1;
        return {
          x: s * (Math.cos(tau1) - 1 - dt * Math.sin(tau1)),
          y: Math.sin(tau1) + dt * Math.cos(tau1),
          phi: Math.PI / 2 + s * tau1,
          u: 0,
        };
      }
      const d3 = t - tau2;
      const ang = s * tau1 + sigma * d3;
      return {
        x: s * (Math.cos(tau1) - 1 - (tau2 - tau1) * Math.sin(tau1)) + sigma * (Math.cos(ang) - Math.cos(tau1)),
        y: Math.sin(tau1) + (tau2 - tau1) * Math.cos(tau1) - sigma * (s * Math.sin(tau1) - Math.sin(ang)),
        phi: Math.PI / 2 + ang,
        u: sigma,
      };
    }

    // Evaluate canonical CCC terminal pose P_CCC^{s}(tBar; tau1, tau2) (Eq. 7).
    function evalCanonicalCCC(s, tBar, tau1, tau2) {
      const t = Math.max(0, tBar);
      if (t <= tau1) {
        return {
          x: s * (Math.cos(t) - 1),
          y: Math.sin(t),
          phi: Math.PI / 2 + s * t,
          u: s,
        };
      }
      if (t <= tau2) {
        const ang2 = 2 * tau1 - t;
        return {
          x: s * (2 * Math.cos(tau1) - 1 - Math.cos(ang2)),
          y: 2 * Math.sin(tau1) - Math.sin(ang2),
          phi: Math.PI / 2 + s * ang2,
          u: -s,
        };
      }
      const ang2 = 2 * tau1 - tau2;
      const ang3 = 2 * tau1 - 2 * tau2 + t;
      return {
        x: s * (2 * Math.cos(tau1) - 1 - 2 * Math.cos(ang2) + Math.cos(ang3)),
        y: 2 * Math.sin(tau1) - 2 * Math.sin(ang2) + Math.sin(ang3),
        phi: Math.PI / 2 + ang3 * s,
        u: s,
      };
    }

    // Eq. (9): F_CSC^{s,sigma}(tBar)
    function residualCSC(s, sigma, tBar, E) {
      const xi = s * E.x + 1 - s * sigma * Math.sin(E.phi);
      const eta = E.y + sigma * Math.cos(E.phi);
      const rho2 = xi * xi + eta * eta;
      const d = 1 - s * sigma;
      if (rho2 < d * d - 1e-12) return null;
      const L2 = Math.sqrt(Math.max(0, rho2 - d * d));
      let tau1 = 0;
      if (rho2 > 1e-14) {
        const C = (eta * L2 + d * xi) / rho2;
        const S = (-xi * L2 + d * eta) / rho2;
        tau1 = atan2Pos(S, C);
      }
      const tau2 = tau1 + L2;
      const d3 = mod2pi(sigma * (E.phi - Math.PI / 2) - s * sigma * tau1);
      const total = tau2 + d3;
      return { F: total - tBar, tau1, tau2, total, d3 };
    }

    // Eq. (13): F_CCC^{s,mu}(tBar)
    function residualCCC(s, mu, tBar, E) {
      const xi = 0.5 * (s * E.x + 1 - Math.sin(E.phi));
      const eta = 0.5 * (E.y + s * Math.cos(E.phi));
      const rho2 = xi * xi + eta * eta;
      if (rho2 > 4 + 1e-12) return null;
      const c2 = Math.max(-1, Math.min(1, 1 - 0.5 * rho2));
      const s2 = mu * Math.sqrt(Math.max(0, 1 - c2 * c2));
      let tau1 = 0;
      if (rho2 > 1e-14) {
        const C = (eta * s2) / rho2 + 0.5 * xi;
        const S = (-xi * s2) / rho2 + 0.5 * eta;
        tau1 = atan2Pos(S, C);
      }
      const L2 = -Math.PI * (mu - 1) + mu * Math.acos(c2);
      const tau2 = tau1 + L2;
      const d3 = mod2pi(s * (E.phi - Math.PI / 2) - 2 * tau1 + tau2);
      const total = tau2 + d3;
      return { F: total - tBar, tau1, tau2, total, d3 };
    }

    // Eq. (11): F_SC(tBar) for cycled CSC (tau1 = 0, tau2 = tBar - 2*pi, tBar >= 2*pi)
    function residualSC(tBar, E) {
      if (tBar < TWO_PI - 1e-9) return null;
      const dx = E.x;
      const dy = E.y - (tBar - TWO_PI);
      const dphi = wrapPi(E.phi - Math.PI / 2);
      return Math.sqrt(dx * dx + dy * dy + dphi * dphi);
    }

    // Eq. (15): F_CC(tBar) for cycled CCC (tau1 = 0, tau2 = tBar - 2*pi, tBar >= 2*pi)
    function residualCC(s, tBar, E) {
      if (tBar < TWO_PI - 1e-9) return null;
      const dx = E.x - s * (1 - Math.cos(tBar));
      const dy = E.y - Math.sin(tBar);
      const dphi = wrapPi(E.phi - (Math.PI / 2 - s * tBar));
      return Math.sqrt(dx * dx + dy * dy + dphi * dphi);
    }

    const BRANCHES = [
      { id: 'LSL', kind: 'CSC', s: 1, sigma: 1 },
      { id: 'RSR', kind: 'CSC', s: -1, sigma: -1 },
      { id: 'LSR', kind: 'CSC', s: 1, sigma: -1 },
      { id: 'RSL', kind: 'CSC', s: -1, sigma: 1 },
      { id: 'LRL+', kind: 'CCC', s: 1, mu: 1 },
      { id: 'LRL-', kind: 'CCC', s: 1, mu: -1 },
      { id: 'RLR+', kind: 'CCC', s: -1, mu: 1 },
      { id: 'RLR-', kind: 'CCC', s: -1, mu: -1 },
    ];

    function evalBranch(br, cfg, t) {
      const rate = cfg.v / cfg.r;
      const tBar = t * rate;
      const E = toCanonical(cfg, targetPose(cfg, t));
      return br.kind === 'CSC'
        ? residualCSC(br.s, br.sigma, tBar, E)
        : residualCCC(br.s, br.mu, tBar, E);
    }

    function verifyCandidate(cfg, cand) {
      const rate = cfg.v / cfg.r;
      const tBar = cand.t * rate;
      const E = toCanonical(cfg, targetPose(cfg, cand.t));
      const endC = cand.kind === 'CSC'
        ? evalCanonicalCSC(cand.s, cand.sigma, tBar, cand.tau1, cand.tau2)
        : evalCanonicalCCC(cand.s, tBar, cand.tau1, cand.tau2);
      const posErr = Math.hypot(endC.x - E.x, endC.y - E.y) * cfg.r;
      const angErr = Math.abs(wrapPi(endC.phi - E.phi));
      return { posErr, angErr, ok: posErr < 1e-3 * Math.max(1, cfg.r) && angErr < 1e-3 };
    }

    function bisectBranch(br, cfg, tLo, tHi, fLo) {
      let a = tLo, b = tHi, fa = fLo;
      for (let iter = 0; iter < 54; iter++) {
        const m = 0.5 * (a + b);
        const ev = evalBranch(br, cfg, m);
        if (!ev) return null;
        if ((fa <= 0 && ev.F <= 0) || (fa >= 0 && ev.F >= 0)) {
          a = m; fa = ev.F;
        } else {
          b = m;
        }
        if (b - a < 1e-11) break;
      }
      const tRoot = 0.5 * (a + b);
      const ev = evalBranch(br, cfg, tRoot);
      if (!ev || Math.abs(ev.F) > 1e-3) return null;
      const cand = {
        t: tRoot,
        tBar: tRoot * (cfg.v / cfg.r),
        word: br.id,
        kind: br.kind,
        s: br.s,
        sigma: br.sigma,
        mu: br.mu,
        tau1: ev.tau1,
        tau2: ev.tau2,
        d3: ev.d3,
      };
      const chk = verifyCandidate(cfg, cand);
      if (!chk.ok) return null;
      cand.posErr = chk.posErr;
      cand.angErr = chk.angErr;
      return cand;
    }

    // Refine local minimum of a non-negative distance function (for cycled SC/CC eqs. 11, 15).
    function goldenMin(fn, a, b) {
      const phi = 0.5 * (Math.sqrt(5) - 1);
      let x1 = b - phi * (b - a), x2 = a + phi * (b - a);
      let f1 = fn(x1), f2 = fn(x2);
      for (let i = 0; i < 48; i++) {
        if (f1 < f2) {
          b = x2; x2 = x1; f2 = f1;
          x1 = b - phi * (b - a); f1 = fn(x1);
        } else {
          a = x1; x1 = x2; f1 = f2;
          x2 = a + phi * (b - a); f2 = fn(x2);
        }
      }
      const t = 0.5 * (a + b);
      return { t, val: fn(t) };
    }

    function solve(cfg) {
      const tMax = cfg.tMax || 20;
      const rate = cfg.v / cfg.r;
      const dt = Math.min(0.01, tMax / 1600);
      const nSteps = Math.ceil(tMax / dt);
      const curve = [];
      let best = null;

      // Check t = 0 exact match
      const p0 = targetPose(cfg, 0);
      if (Math.hypot(p0.x - cfg.start.x, p0.y - cfg.start.y) < 1e-6 && Math.abs(wrapPi(p0.th - cfg.start.th)) < 1e-6) {
        best = {
          t: 0, tBar: 0, word: 'LSL', kind: 'CSC', s: 1, sigma: 1,
          tau1: 0, tau2: 0, d3: 0, posErr: 0, angErr: 0,
        };
      }

      const prev = {};
      const prevSC = { t: 0, v: Infinity, vPrev: Infinity };
      const prevCC = { 1: { v: Infinity, vPrev: Infinity }, [-1]: { v: Infinity, vPrev: Infinity } };

      for (let i = 0; i <= nSteps; i++) {
        const t = i * dt;
        const tBar = t * rate;
        const E = toCanonical(cfg, targetPose(cfg, t));
        const row = { t, byWord: {} };
        let minF = Infinity;

        for (const br of BRANCHES) {
          const ev = br.kind === 'CSC'
            ? residualCSC(br.s, br.sigma, tBar, E)
            : residualCCC(br.s, br.mu, tBar, E);
          if (ev) {
            row.byWord[br.id] = ev.F / rate;
            if (Math.abs(ev.F) < Math.abs(minF)) minF = ev.F;
          }
          const pr = prev[br.id];
          if (pr && (ev || pr.ev)) {
            let tA = pr.t, tB = t, fA = pr.ev ? pr.ev.F : null, fB = ev ? ev.F : null;
            if (!ev || !pr.ev) {
              // The branch exists at only one end: locate the edge of its domain by bisection.
              let lo = pr.t, hi = t;
              for (let k = 0; k < 50; k++) {
                const mid = 0.5 * (lo + hi);
                if (!!evalBranch(br, cfg, mid) === !!pr.ev) lo = mid; else hi = mid;
              }
              const tEdge = pr.ev ? lo : hi;
              const eE = evalBranch(br, cfg, tEdge);
              if (eE) { if (pr.ev) { tB = tEdge; fB = eE.F; } else { tA = tEdge; fA = eE.F; } }
            }
            if (fA !== null && fB !== null && ((fA <= 0 && fB >= 0) || (fA >= 0 && fB <= 0))) {
              const cand = bisectBranch(br, cfg, tA, tB, fA);
              if (cand && (!best || cand.t < best.t)) best = cand;
            } else if (fA !== null && fB !== null && (Math.abs(fA) < 0.08 || Math.abs(fB) < 0.08)) {
              let tSub0 = tA, fSub0 = fA;
              for (let sub = 1; sub <= 4; sub++) {
                const tSub1 = tA + ((tB - tA) * sub) / 4;
                const eSub1 = evalBranch(br, cfg, tSub1);
                if (!eSub1) break;
                const fSub1 = eSub1.F;
                if ((fSub0 <= 0 && fSub1 >= 0) || (fSub0 >= 0 && fSub1 <= 0)) {
                  const cand = bisectBranch(br, cfg, tSub0, tSub1, fSub0);
                  if (cand && (!best || cand.t < best.t)) best = cand;
                  break;
                }
                tSub0 = tSub1; fSub0 = fSub1;
              }
            }
          }
          prev[br.id] = { t, ev };
        }

        // Check cycled SC (Eq. 11) and CC (Eq. 15) when tBar >= 2*pi
        if (tBar >= TWO_PI) {
          const vSC = residualSC(tBar, E);
          if (i >= 2 && prevSC.v <= prevSC.vPrev && prevSC.v <= vSC && prevSC.v < 0.3) {
            const g = goldenMin((tt) => {
              const EE = toCanonical(cfg, targetPose(cfg, tt));
              return residualSC(tt * rate, EE) ?? 1e9;
            }, Math.max(TWO_PI / rate, t - 2 * dt), t);
            if (g.val < 1e-3) {
              const cand = {
                t: g.t, tBar: g.t * rate, word: 'SC', kind: 'CSC', s: 1, sigma: -1,
                tau1: 0, tau2: g.t * rate - TWO_PI, d3: TWO_PI,
              };
              const chk = verifyCandidate(cfg, cand);
              if (chk.ok && (!best || cand.t < best.t)) {
                cand.posErr = chk.posErr; cand.angErr = chk.angErr; best = cand;
              }
            }
          }
          prevSC.vPrev = prevSC.v;
          prevSC.v = vSC;

          for (const s of [1, -1]) {
            const vCC = residualCC(s, tBar, E);
            const st = prevCC[s];
            if (i >= 2 && st.v <= st.vPrev && st.v <= vCC && st.v < 0.3) {
              const g = goldenMin((tt) => {
                const EE = toCanonical(cfg, targetPose(cfg, tt));
                return residualCC(s, tt * rate, EE) ?? 1e9;
              }, Math.max(TWO_PI / rate, t - 2 * dt), t);
              if (g.val < 1e-3) {
                const cand = {
                  t: g.t, tBar: g.t * rate, word: 'CC', kind: 'CCC', s,
                  tau1: 0, tau2: g.t * rate - TWO_PI, d3: TWO_PI,
                };
                const chk = verifyCandidate(cfg, cand);
                if (chk.ok && (!best || cand.t < best.t)) {
                  cand.posErr = chk.posErr; cand.angErr = chk.angErr; best = cand;
                }
              }
            }
            st.vPrev = st.v;
            st.v = vCC;
          }
        }

        if (i % 8 === 0) curve.push(row);
      }

      if (best) {
        best.length = best.t * cfg.v;
        best.targetAtMeet = targetPose(cfg, best.t);
        best.windAtMeet = windAt(cfg, best.t);
      }
      return { solution: best, curve, tMax };
    }

    function stateAtTime(cfg, sol, t) {
      const tc = Math.max(0, Math.min(t, sol.t));
      const rate = cfg.v / cfg.r;
      const tBar = tc * rate;
      const cState = sol.kind === 'CSC'
        ? evalCanonicalCSC(sol.s, sol.sigma, tBar, sol.tau1, sol.tau2)
        : evalCanonicalCCC(sol.s, tBar, sol.tau1, sol.tau2);
      const air = fromCanonical(cfg, cState.x, cState.y, cState.phi);
      const w = windAt(cfg, tc);
      return {
        t: tc,
        ax: air.x,
        ay: air.y,
        x: air.x + w.Wx,
        y: air.y + w.Wy,
        th: air.th,
        u: cState.u * rate,
        kappa: cState.u / cfg.r,
        wx: w.wx,
        wy: w.wy,
        vGround: Math.hypot(cfg.v * Math.cos(air.th) + w.wx, cfg.v * Math.sin(air.th) + w.wy),
      };
    }

    function sampleTrajectory(cfg, sol, n = 260) {
      const pts = [];
      for (let i = 0; i <= n; i++) {
        pts.push(stateAtTime(cfg, sol, (sol.t * i) / n));
      }
      return pts;
    }

    function sampleTarget(cfg, tEnd, n = 160) {
      const pts = [];
      for (let i = 0; i <= n; i++) {
        const t = (tEnd * i) / n;
        const p = targetPose(cfg, t);
        pts.push({ t, ...p });
      }
      return pts;
    }

    return {
      SCENARIOS,
      BRANCHES,
      windAt,
      targetPose,
      solve,
      stateAtTime,
      sampleTrajectory,
      sampleTarget,
    };
  })();

  return {
    WORDS,
    targetState,
    sampleTarget,
    axialSpeedProfile,
    evalAtState,
    solve,
    poseAtArclength,
    stateAtTime,
    sampleTrajectory,
    PoseWind,
  };
})();
