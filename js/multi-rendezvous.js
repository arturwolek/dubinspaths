// Minimum-time rendezvous of several Dubins cars at one destination with equally
// spaced arrival headings. No DOM access. Needs dubins-core.js,
// cooperative-timing.js, and prescribed-length.js.
//
// Method: A. Bhatia and E. Frazzoli, "Decentralized algorithm for minimum-time
// rendezvous of Dubins vehicles," American Control Conference, 2008. The search
// over the arrival angle and the path extension follow the paper. The messages
// between vehicles are not simulated, and an optional search over assignments
// was added for dubinspaths.com.

const Rendezvous = (() => {
  const TAU = 2 * Math.PI, TOL = 1e-9, PHI = (Math.sqrt(5) - 1) / 2;

  function permutations(n) {
    if (n === 1) return [[0]];
    const out = [];
    for (const p of permutations(n - 1)) {
      for (let i = 0; i <= p.length; i++) out.push([...p.slice(0, i), n - 1, ...p.slice(i)]);
    }
    return out;
  }

  // Smallest length that is attainable for every vehicle (all speeds are 1).
  function commonTime(sets) {
    let T = Math.max(...sets.map((s) => s.lm));
    for (let changed = true; changed;) {
      changed = false;
      for (const { intervals } of sets) {
        if (intervals.length > 1 && T > intervals[0][1] + TOL && T < intervals[1][0] - TOL) {
          T = intervals[1][0]; changed = true;
        }
      }
    }
    return T;
  }

  const goal = (dest, th) => ({ x: dest.x, y: dest.y, th });

  // Best assignment of vehicles to arrival headings phi + 2*pi*j/n.
  function evaluate(vehicles, dest, r, phi, orders) {
    const n = vehicles.length;
    const table = vehicles.map((v) => Array.from({ length: n },
      (_, j) => PrescribedLength.attainable(v, goal(dest, phi + TAU * j / n), r)));
    let best = null;
    for (const slots of orders) {
      const T = commonTime(slots.map((j, i) => table[i][j]));
      if (!best || T < best.T - 1e-12) best = { T, slots, phi };
    }
    return best;
  }

  // ---- Algorithm of Bhatia and Frazzoli (2008), run in one program ----

  // Section II assumes d >= 7 (in turning radii) for every vehicle.
  const assumptionHolds = (vehicles, dest, r) => vehicles.every((v) => Math.hypot(v.x - dest.x, v.y - dest.y) >= 7 * r);

  const shortestLength = (v, dest, r, th) => PrescribedLength.shortest(v, goal(dest, th), r).length;

  // Golden-section minimization until the bracket is shorter than tol.
  function golden(f, a, b, tol) {
    let x = b - PHI * (b - a), y = a + PHI * (b - a), fx = f(x), fy = f(y);
    while (b - a > tol) {
      if (fx < fy) { b = y; y = x; fy = fx; x = b - PHI * (b - a); fx = f(x); }
      else { a = x; x = y; fx = fy; y = a + PHI * (b - a); fy = f(y); }
    }
    return fx < fy ? [x, fx] : [y, fy];
  }

  // Arrival headings at which the derivative of one vehicle's cost changes sign
  // (Section III-B), located numerically.
  function criticalHeadings(f, samples = 360) {
    const h = TAU / samples, v = Array.from({ length: samples }, (_, i) => f(i * h)), out = [];
    for (let i = 0; i < samples; i++) {
      const before = v[i] - v[(i + samples - 1) % samples], after = v[(i + 1) % samples] - v[i];
      if (before * after > 0 || (before === 0 && after === 0)) continue;
      const sign = before < 0 || after > 0 ? 1 : -1;
      out.push(golden((t) => sign * f(t), (i - 1) * h, (i + 1) * h, 1e-9)[0]);
    }
    return out;
  }

  const mod = (a) => ((a % TAU) + TAU) % TAU;

  // Optimal phase for one assignment: golden-section search of the team cost on
  // each interval between critical phases, where every vehicle cost is monotone.
  function searchPhase(costs, critical, slots, n, range, eps, best) {
    const offset = slots.map((j) => TAU * j / n);
    const points = [0, range];
    critical.forEach((list, i) => list.forEach((c) => { const p = mod(c - offset[i]); if (p < range) points.push(p); }));
    points.sort((a, b) => a - b);
    const team = (phi) => Math.max(...costs.map((f, i) => f(phi + offset[i])));
    const at = points.map((p) => costs.map((f, i) => f(p + offset[i])));
    const update = (phi, T) => { if (T < best.T - 1e-12) { best.T = T; best.phi = mod(phi); best.slots = slots; } };
    points.forEach((p, k) => update(p, Math.max(...at[k])));
    for (let k = 0; k + 1 < points.length; k++) {
      const a = points[k], b = points[k + 1];
      // Monotone costs are not below their smaller end value.
      const bound = Math.max(...costs.map((_, i) => Math.min(at[k][i], at[k + 1][i])));
      if (bound >= best.T - 1e-12 || b - a <= eps / 2) continue;
      const [phi, T] = golden(team, a, b, eps / 2);
      update(phi, T);
    }
    return best;
  }

  // Lengthening of the shortest path to the given length (Section IV): full
  // circles, then a left-right-left detour or a square detour on the straight
  // segment. Returns segments [kind, length, radius].
  function extend(v, dest, r, th, length) {
    const base = PrescribedLength.shortest(v, goal(dest, th), r);
    let extra = length - base.length;
    if (extra < 1e-9) return base.segs;
    const loops = Math.floor((extra + 1e-9) / (TAU * r));
    extra = Math.max(0, extra - loops * TAU * r);
    const out = [];
    if (loops) out.push(['L', loops * TAU * r, r]);
    if (extra < 1e-9) return out.concat(base.segs);
    const straight = base.segs.findIndex((s) => s[0] === 'S');
    if (straight < 0 || base.segs[straight][1] < 4 * r - 1e-9) return null;
    let detour, advance;
    if (extra <= (TAU - 4) * r) {
      let lo = 0, hi = 4 * r;
      for (let i = 0; i < 100; i++) {
        const d = 0.5 * (lo + hi);
        if (4 * r * Math.asin(d / (4 * r)) - d < extra) lo = d; else hi = d;
      }
      advance = 0.5 * (lo + hi);
      const u = Math.asin(Math.min(1, advance / (4 * r)));
      detour = [['L', u * r, r], ['R', 2 * u * r, r], ['L', u * r, r]];
    } else {
      const side = (extra - (TAU - 4) * r) / 2;
      advance = 4 * r;
      detour = [['L', r * Math.PI / 2, r], ['S', side, r], ['R', r * Math.PI, r], ['S', side, r], ['L', r * Math.PI / 2, r]];
    }
    const rest = base.segs[straight][1] - advance;
    return out.concat(base.segs.slice(0, straight), detour, [['S', rest, r]], base.segs.slice(straight + 1));
  }

  // mode "best": the algorithm is repeated for every assignment of vehicles to
  // headings. mode "fixed": vehicle i arrives with heading phi + 2*pi*i/n, as in
  // the paper. eps is the accuracy of the search. step is used only when the
  // distance assumption fails.
  function solve(vehicles, dest, r, { mode = 'best', step = Math.PI / 180, eps = 1e-6 } = {}) {
    const n = vehicles.length;
    const orders = mode === 'best' ? permutations(n) : [vehicles.map((_, i) => i)];
    const range = mode === 'best' ? TAU / n : TAU;
    if (!assumptionHolds(vehicles, dest, r)) return solveClose(vehicles, dest, r, orders, range, step);
    const costs = vehicles.map((v) => (th) => shortestLength(v, dest, r, mod(th)));
    const critical = costs.map((f) => criticalHeadings(f));
    const best = { T: Infinity, phi: 0, slots: orders[0] };
    for (const slots of orders) searchPhase(costs, critical, slots, n, range, eps, best);
    const headings = best.slots.map((j) => mod(best.phi + TAU * j / n));
    const paths = vehicles.map((v, i) => extend(v, dest, r, headings[i], best.T));
    const shortest = vehicles.map((v, i) => costs[i](headings[i]));
    return { time: best.T, phi: best.phi, slots: best.slots, headings, paths, shortest, far: true };
  }

  // Outside the assumption of the paper: a sampled search over phi in which
  // the lengths each vehicle can attain are taken into account.
  function solveClose(vehicles, dest, r, orders, range, step) {
    const n = vehicles.length;
    const m = Math.ceil(range / step), h = range / m;
    const grid = Array.from({ length: m }, (_, a) => evaluate(vehicles, dest, r, a * h, orders));
    const sorted = grid.slice().sort((a, b) => a.T - b.T);
    let best = sorted[0];
    const f = (phi) => {
      const e = evaluate(vehicles, dest, r, phi, orders);
      if (e.T < best.T) best = e;
      return e.T;
    };
    for (const seed of sorted.slice(0, 5)) golden(f, seed.phi - h, seed.phi + h, 1e-8);
    const phi = mod(best.phi);
    const headings = best.slots.map((j) => mod(phi + TAU * j / n));
    const T = commonTime(vehicles.map((v, i) => PrescribedLength.attainable(v, goal(dest, headings[i]), r)));
    const paths = vehicles.map((v, i) => PrescribedLength.path(v, goal(dest, headings[i]), r, T));
    const shortest = vehicles.map((v, i) => PrescribedLength.shortest(v, goal(dest, headings[i]), r).length);
    return { time: T, phi, slots: best.slots, headings, paths, shortest, far: false };
  }

  // Coordinated circular orbit phasing using two-constant-curvature-arc path
  // shaping (G1 biarcs) following H. Oh, D. Turchi, S. Kim, A. Tsourdos,
  // L. Pollini, and B. White, IEEE Trans. Aerosp. Electron. Syst., vol. 50,
  // no. 1, pp. 348-363, 2014.
  const wrapPi = (a) => Math.atan2(Math.sin(a), Math.cos(a));

  function evalBiarc(ps, pf, kBranch, ths, rMin) {
    const dx = pf.x - ps.x, dy = pf.y - ps.y;
    const d = Math.hypot(dx, dy);
    if (d < 1e-9) return null;
    const beta = Math.atan2(dy, dx);
    const a = wrapPi(ps.th - beta);
    const g = wrapPi(pf.th - beta);
    const tot = (g - a) + TAU * kBranch;
    const thf = tot - ths;
    if (Math.abs(ths) > 1.85 * Math.PI || Math.abs(thf) > 1.85 * Math.PI) return null;
    const eta1 = a + 0.5 * ths;
    const eta2 = a + ths + 0.5 * thf;
    const D = Math.sin(eta2 - eta1);
    let ds, df;
    if (Math.abs(D) < 1e-7) {
      // Degenerate collinear straight line or symmetric S-curve
      if (Math.abs(Math.sin(eta1)) > 1e-5) return null;
      ds = 0.5 * d;
      df = 0.5 * d;
    } else {
      ds = (d * Math.sin(eta2)) / D;
      df = (-d * Math.sin(eta1)) / D;
    }
    if (ds <= 1e-6 || df <= 1e-6) return null;
    const ks = (2 * Math.sin(0.5 * ths)) / ds;
    const kf = (2 * Math.sin(0.5 * thf)) / df;
    const kMax = 1 / rMin;
    if (Math.abs(ks) > kMax + 1e-9 || Math.abs(kf) > kMax + 1e-9) return null;
    const Ls = Math.abs(ths) < 1e-8 ? ds : Math.abs(ths / ks);
    const Lf = Math.abs(thf) < 1e-8 ? df : Math.abs(thf / kf);
    const L = Ls + Lf;
    if (!isFinite(L) || L > 4.5 * d + 14 * rMin) return null;
    const vi = {
      x: ps.x + ds * Math.cos(beta + eta1),
      y: ps.y + ds * Math.sin(beta + eta1),
      th: ps.th + ths,
    };
    const endX = vi.x + df * Math.cos(beta + eta2);
    const endY = vi.y + df * Math.sin(beta + eta2);
    return {
      kBranch, ths, thf, ks, kf,
      rs: Math.abs(ks) < 1e-9 ? Infinity : 1 / Math.abs(ks),
      rf: Math.abs(kf) < 1e-9 ? Infinity : 1 / Math.abs(kf),
      ds, df, Ls, Lf, L, vi,
      endErr: Math.hypot(endX - pf.x, endY - pf.y),
      tanErr: Math.abs(wrapPi(ps.th + ths + thf - pf.th)),
      curvJump: Math.abs(kf - ks),
    };
  }

  function advanceArc(p, k, L) {
    if (Math.abs(k) < 1e-9) {
      return { x: p.x + L * Math.cos(p.th), y: p.y + L * Math.sin(p.th), th: p.th };
    }
    const r = 1 / k;
    const th1 = p.th + k * L;
    return {
      x: p.x + r * (Math.sin(th1) - Math.sin(p.th)),
      y: p.y + r * (Math.cos(p.th) - Math.cos(th1)),
      th: th1,
    };
  }

  function sampleBiarc(ps, b, dsStep = 0.06) {
    const out = [{ x: ps.x, y: ps.y, th: ps.th, s: 0 }];
    const n1 = Math.max(8, Math.ceil(b.Ls / dsStep));
    for (let i = 1; i <= n1; i++) {
      const s = (b.Ls * i) / n1;
      out.push({ ...advanceArc(ps, b.ks, s), s });
    }
    const pMid = out[out.length - 1];
    const n2 = Math.max(8, Math.ceil(b.Lf / dsStep));
    for (let i = 1; i <= n2; i++) {
      const s = (b.Lf * i) / n2;
      out.push({ ...advanceArc(pMid, b.kf, s), s: b.Ls + s });
    }
    return out;
  }

  // Scan feasible biarc branches for (ps -> pf) under minimum turning radius rMin.
  // Returns contiguous feasible runs of { ths, L, kBranch } plus global Lmin/Lmax.
  function biarcRuns(ps, pf, rMin, nScan = 72) {
    const dx = pf.x - ps.x, dy = pf.y - ps.y;
    const d = Math.hypot(dx, dy);
    if (d < 1e-6) return { runs: [], minL: Infinity, maxL: -Infinity, shortest: null };
    const beta = Math.atan2(dy, dx);
    const a = wrapPi(ps.th - beta);
    const g = wrapPi(pf.th - beta);
    const runs = [];
    let shortest = null;
    let minL = Infinity, maxL = -Infinity;

    for (const kBranch of [-1, 0, 1]) {
      const tot = (g - a) + TAU * kBranch;
      const lo = Math.max(-1.85 * Math.PI, tot - 1.85 * Math.PI);
      const hi = Math.min(1.85 * Math.PI, tot + 1.85 * Math.PI);
      if (hi <= lo + 1e-4) continue;
      let curRun = null;
      for (let i = 0; i <= nScan; i++) {
        const ths = lo + ((hi - lo) * i) / nScan;
        const ev = evalBiarc(ps, pf, kBranch, ths, rMin);
        if (ev) {
          if (!curRun) curRun = { kBranch, pts: [], minL: Infinity, maxL: -Infinity };
          curRun.pts.push({ ths, L: ev.L });
          if (ev.L < curRun.minL) curRun.minL = ev.L;
          if (ev.L > curRun.maxL) curRun.maxL = ev.L;
          if (ev.L < minL) { minL = ev.L; shortest = ev; }
          if (ev.L > maxL) maxL = ev.L;
        } else if (curRun) {
          if (curRun.pts.length >= 2) runs.push(curRun);
          curRun = null;
        }
      }
      if (curRun && curRun.pts.length >= 2) runs.push(curRun);
    }
    return { runs, minL, maxL, shortest };
  }

  // Construct an exact biarc of target length targetL (to ~1e-10) via bisection.
  function biarcAtLength(ps, pf, rMin, targetL, scanInfo) {
    const info = scanInfo || biarcRuns(ps, pf, rMin, 96);
    let best = null;
    for (const run of info.runs) {
      if (targetL < run.minL - 1e-6 || targetL > run.maxL + 1e-6) continue;
      for (let i = 1; i < run.pts.length; i++) {
        const p0 = run.pts[i - 1], p1 = run.pts[i];
        const f0 = p0.L - targetL, f1 = p1.L - targetL;
        if (f0 * f1 <= 0 || Math.abs(f0) < 1e-6 || Math.abs(f1) < 1e-6) {
          let a = p0.ths, b = p1.ths, fa = f0;
          for (let it = 0; it < 42; it++) {
            const mid = 0.5 * (a + b);
            const ev = evalBiarc(ps, pf, run.kBranch, mid, rMin);
            if (!ev) break;
            const fm = ev.L - targetL;
            if (Math.abs(fm) < 1e-10) { a = b = mid; break; }
            if (fa * fm <= 0) b = mid;
            else { a = mid; fa = fm; }
          }
          const sol = evalBiarc(ps, pf, run.kBranch, 0.5 * (a + b), rMin);
          if (sol && Math.abs(sol.L - targetL) < 1e-5) {
            if (!best || sol.curvJump < best.curvJump) best = sol;
          }
        }
      }
    }
    if (!best && info.shortest && Math.abs(info.shortest.L - targetL) < 1e-3) {
      best = info.shortest;
    }
    return best;
  }

  function orbitPose(dest, R, beta, dir) {
    return {
      x: dest.x + R * Math.cos(beta),
      y: dest.y + R * Math.sin(beta),
      th: beta + dir * (Math.PI / 2),
      beta,
    };
  }

  // Solve simultaneous phased circular orbit insertion for N constant-speed vehicles.
  function solveOrbitPhasing(vehicles, dest, rMin, {
    orbitRadius = 2.5,
    orbitDir = 1,
    mode = 'best',
    step = (4 * Math.PI) / 180,
  } = {}) {
    const n = vehicles.length;
    const R = Math.max(orbitRadius, rMin);
    const orders = mode === 'best' ? permutations(n) : [vehicles.map((_, i) => i)];
    const range = mode === 'best' ? TAU / n : TAU;
    const m = Math.max(12, Math.ceil(range / step));
    const h = range / m;

    const evalPhi = (phi, nScan) => {
      const goals = Array.from({ length: n }, (_, j) => orbitPose(dest, R, phi + (TAU * j) / n, orbitDir));
      const table = vehicles.map((v) => goals.map((g) => biarcRuns(v, g, rMin, nScan)));
      let bestPure = null;
      let bestCoast = null;
      for (const slots of orders) {
        let lo = -Infinity, hi = Infinity, pureOk = true;
        let maxMin = -Infinity, coastOk = true;
        for (let i = 0; i < n; i++) {
          const info = table[i][slots[i]];
          if (!info.shortest) { pureOk = false; coastOk = false; break; }
          if (info.minL > maxMin) maxMin = info.minL;
          if (!info.runs.length) { pureOk = false; continue; }
          if (info.minL > lo) lo = info.minL;
          if (info.maxL < hi) hi = info.maxL;
        }
        if (pureOk && lo <= hi + 1e-6) {
          // Verify that T = lo lies inside an actual run for every vehicle
          const T = lo + 1e-5;
          let allHit = true;
          for (let i = 0; i < n; i++) {
            const info = table[i][slots[i]];
            const hit = info.runs.some((run) => T >= run.minL - 1e-4 && T <= run.maxL + 1e-4);
            if (!hit) { allHit = false; break; }
          }
          if (allHit && (!bestPure || T < bestPure.T)) {
            bestPure = { T, slots, phi, pure: true };
          }
        }
        if (coastOk && (!bestCoast || maxMin < bestCoast.T)) {
          bestCoast = { T: maxMin, slots, phi, pure: false };
        }
      }
      return { bestPure, bestCoast };
    };

    let bestPure = null, bestCoast = null;
    for (let a = 0; a < m; a++) {
      const r = evalPhi(a * h, 48);
      if (r.bestPure && (!bestPure || r.bestPure.T < bestPure.T)) bestPure = r.bestPure;
      if (r.bestCoast && (!bestCoast || r.bestCoast.T < bestCoast.T)) bestCoast = r.bestCoast;
    }

    // Local refinement around best phi
    const target = bestPure || bestCoast;
    if (!target) {
      return { feasible: false, orbitRadius: R, orbitDir };
    }
    let best = target;
    let span = h;
    for (let iter = 0; iter < 6; iter++) {
      span *= 0.45;
      for (const delta of [-span, span]) {
        const r = evalPhi(best.phi + delta, 72);
        const cand = best.pure ? r.bestPure : (r.bestPure || r.bestCoast);
        if (cand && (cand.pure && !best.pure || (cand.pure === best.pure && cand.T < best.T))) {
          best = cand;
        }
      }
    }

    const mod = (a) => ((a % TAU) + TAU) % TAU;
    const phi = mod(best.phi);
    const betas = best.slots.map((j) => mod(phi + (TAU * j) / n));
    const goals = betas.map((b) => orbitPose(dest, R, b, orbitDir));
    const runsList = vehicles.map((v, i) => biarcRuns(v, goals[i], rMin, 120));

    let T = best.T;
    let pureTwoArc = best.pure;
    const biarcs = [];
    const coastAngles = [];

    if (pureTwoArc) {
      // Tighten T to exact max(minL) on the fine scan
      let Tfine = -Infinity;
      for (let i = 0; i < n; i++) {
        if (runsList[i].minL > Tfine) Tfine = runsList[i].minL;
      }
      T = Tfine + 1e-4;
      for (let i = 0; i < n; i++) {
        const b = biarcAtLength(vehicles[i], goals[i], rMin, T, runsList[i]);
        if (!b) { pureTwoArc = false; break; }
        biarcs.push(b);
        coastAngles.push(0);
      }
    }

    if (!pureTwoArc) {
      // Fallback: solve exact phased orbit-entry biarc + orbit coasting so L(entry) + R*dBeta = T
      const findCoasted = (v, betaTarget, Tcur, directInfo) => {
        const directExact = biarcAtLength(v, orbitPose(dest, R, betaTarget, orbitDir), rMin, Tcur, directInfo);
        if (directExact) return { ok: true, b: directExact, dBeta: 0 };
        const maxDB = Math.max(0, Tcur / R);
        const N = 64;
        let prevDB = null, prevF = null;
        let nextT = Infinity;
        for (let k = 0; k <= N; k++) {
          const dBeta = (maxDB * k) / N;
          const targetL = Tcur - dBeta * R;
          if (targetL < 1e-3) break;
          const entryGoal = orbitPose(dest, R, betaTarget - orbitDir * dBeta, orbitDir);
          const info = biarcRuns(v, entryGoal, rMin, 72);
          if (!info.shortest) { prevDB = null; prevF = null; continue; }
          const sumMin = info.minL + dBeta * R;
          if (sumMin > Tcur + 1e-4 && sumMin < nextT) nextT = sumMin;
          if (info.runs.length && targetL >= info.minL - 1e-4 && targetL <= info.maxL + 1e-4) {
            const bExact = biarcAtLength(v, entryGoal, rMin, targetL, info);
            if (bExact) return { ok: true, b: bExact, dBeta };
          }
          const fVal = info.minL - targetL;
          if (Math.abs(fVal) < 2e-3) return { ok: true, b: info.shortest, dBeta };
          if (prevDB !== null && prevF * fVal <= 0) {
            let a = prevDB, bnd = dBeta, fa = prevF;
            for (let it = 0; it < 28; it++) {
              const mid = 0.5 * (a + bnd);
              const eg = orbitPose(dest, R, betaTarget - orbitDir * mid, orbitDir);
              const infM = biarcRuns(v, eg, rMin, 72);
              if (!infM.shortest) break;
              const fm = infM.minL - (Tcur - mid * R);
              if (Math.abs(fm) < 1e-6) { a = bnd = mid; break; }
              if (fa * fm <= 0) bnd = mid;
              else { a = mid; fa = fm; }
            }
            const dbSol = 0.5 * (a + bnd);
            const egSol = orbitPose(dest, R, betaTarget - orbitDir * dbSol, orbitDir);
            const infSol = biarcRuns(v, egSol, rMin, 96);
            if (infSol.shortest && Math.abs(infSol.shortest.L + dbSol * R - Tcur) < 5e-3) {
              return { ok: true, b: infSol.shortest, dBeta: dbSol };
            }
          }
          prevDB = dBeta;
          prevF = fVal;
        }
        return { ok: false, nextT };
      };

      const shortestList = runsList.map((info) => info.shortest);
      let Ttry = Math.max(...shortestList.map((b) => b.L));
      let solved = false;
      for (let round = 0; round < 6; round++) {
        const candB = [], candC = [];
        let maxNextT = -Infinity;
        let allOk = true;
        for (let i = 0; i < n; i++) {
          const solI = findCoasted(vehicles[i], betas[i], Ttry, runsList[i]);
          if (!solI.ok) {
            allOk = false;
            if (isFinite(solI.nextT) && solI.nextT > maxNextT) maxNextT = solI.nextT;
          } else {
            candB.push(solI.b);
            candC.push(solI.dBeta);
          }
        }
        if (allOk) {
          T = Ttry;
          biarcs.length = 0;
          coastAngles.length = 0;
          for (let i = 0; i < n; i++) { biarcs.push(candB[i]); coastAngles.push(candC[i]); }
          solved = true;
          break;
        }
        Ttry = isFinite(maxNextT) && maxNextT > Ttry ? maxNextT + 1e-3 : Ttry + 0.5 * R;
      }
      if (!solved) {
        T = Math.max(...shortestList.map((b) => b.L));
        biarcs.length = 0;
        coastAngles.length = 0;
        for (let i = 0; i < n; i++) {
          biarcs.push(shortestList[i]);
          coastAngles.push(Math.max(0, (T - shortestList[i].L) / R));
        }
      }
    }

    const paths = vehicles.map((v, i) => sampleBiarc(v, biarcs[i], 0.05));
    const maxEndErr = Math.max(...biarcs.map((b) => b.endErr));
    const maxTanErr = Math.max(...biarcs.map((b) => b.tanErr));
    const minRadiusUsed = Math.min(...biarcs.map((b) => Math.min(b.rs, b.rf)));
    const maxLenDiff = Math.max(...biarcs.map((b, i) => Math.abs(b.L + coastAngles[i] * R - T)));

    return {
      feasible: true,
      pureTwoArc,
      time: T,
      phi,
      orbitRadius: R,
      orbitDir,
      slots: best.slots,
      betas,
      goals,
      biarcs,
      coastAngles,
      paths,
      maxEndErr,
      maxTanErr,
      minRadiusUsed,
      maxLenDiff,
    };
  }

  return { permutations, commonTime, evaluate, solve, evalBiarc, biarcRuns, biarcAtLength, solveOrbitPhasing };
})();

if (typeof module !== 'undefined') module.exports = Rendezvous;
