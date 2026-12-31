// Parafoil homing to a circle by nonlinear shooting on the Pontryagin
// conditions, after R. Pedenon-Orlanducci, A. Zaydan, S. Achiche, and
// D. Saussie, "A hybrid optimal path planner for parafoil systems," AIAA
// 2024-2205, Section IV. Equation numbers below refer to that paper. No DOM.
//
// Frame of the paper: x1 north, x2 east, heading clockwise from north, no wind.
// State: x1' = V cos x3, x2' = V sin x3, x3' = x4, x4' = b u, b = K V^2.
// Cost: integral of (alpha + u^2/2), Eq. (14).
//
// With u = -b lambda4 (Eq. 8) and the costate equations (10), the heading obeys
// x3'''' = b^2 V (lambda1 sin x3 - lambda2 cos x3). Time is measured here in
// units of tau and length in units of V tau, so that
//   psi'''' = m1 sin psi - m2 cos psi,  m = b^2 V tau^4 (lambda1, lambda2),
// and x4' = psi'' / tau^2. Terminal conditions: on the circle and tangent to
// it (Eq. 4); lambda4 = 0, that is psi'' = 0; the transversality conditions
// (12), which reduce to psi''' = g (m1 cos psi + m2 sin psi) with
// g = -sin psi d1 + cos psi d2 and d the position relative to the centre; and
// H = 0 (Eq. 13), that is A - psi''^2/2 + psi''' psi' + m1 cos psi +
// m2 sin psi = 0 with A = alpha b^2 tau^4.

const ParafoilCircleHoming = (() => {
  const PAPER = { V: 2.5, K: -0.0173, R: 10 };
  const b = PAPER.K * PAPER.V * PAPER.V;

  function rate(s, m1, m2) {
    const c = Math.cos(s[2]), n = Math.sin(s[2]);
    return [c, n, s[3], s[4], s[5], m1 * n - m2 * c, s[4] * s[4] / 2];
  }

  // z = [m1, m2, psi''(0), psi'''(0), S]. State: x1, x2, psi, psi', psi'',
  // psi''', integral of psi''^2/2.
  function integrate(z, pr, n, keep) {
    const [m1, m2, p0, q0, S] = z, h = S / n;
    let s = [0, 0, pr.psi0, pr.w0, p0, q0, 0];
    const out = keep ? [s] : null, t = new Array(7);
    for (let i = 0; i < n; i++) {
      const a = rate(s, m1, m2);
      for (let j = 0; j < 7; j++) t[j] = s[j] + h / 2 * a[j];
      const c = rate(t, m1, m2);
      for (let j = 0; j < 7; j++) t[j] = s[j] + h / 2 * c[j];
      const d = rate(t, m1, m2);
      for (let j = 0; j < 7; j++) t[j] = s[j] + h * d[j];
      const e = rate(t, m1, m2);
      s = s.map((v, j) => v + h / 6 * (a[j] + 2 * c[j] + 2 * d[j] + e[j]));
      if (keep) out.push(s);
    }
    return keep ? out : s;
  }

  function residual(z, pr, n) {
    const s = integrate(z, pr, n), c = Math.cos(s[2]), sn = Math.sin(s[2]);
    const d1 = s[0] - pr.cx, d2 = s[1] - pr.cy, g = -sn * d1 + c * d2;
    return [
      (d1 * d1 + d2 * d2 - pr.r * pr.r) / (2 * pr.r),
      c * d1 + sn * d2,
      s[4],
      s[5] - g * (z[0] * c + z[1] * sn),
      pr.A - s[4] * s[4] / 2 + s[5] * s[3] + z[0] * c + z[1] * sn,
    ];
  }

  function solveLinear(M, r) {
    const n = r.length, T = M.map((row, i) => [...row, r[i]]);
    for (let c = 0; c < n; c++) {
      let p = c;
      for (let i = c + 1; i < n; i++) if (Math.abs(T[i][c]) > Math.abs(T[p][c])) p = i;
      [T[c], T[p]] = [T[p], T[c]];
      if (!T[c][c]) return null;
      for (let i = 0; i < n; i++) {
        if (i === c) continue;
        const f = T[i][c] / T[c][c];
        for (let j = c; j <= n; j++) T[i][j] -= f * T[c][j];
      }
    }
    return T.map((row, i) => row[n] / row[i]);
  }

  // Levenberg-Marquardt iteration on the five shooting unknowns.
  function shoot(z, pr, n, iters) {
    const norm = r => Math.hypot(...r);
    let r = residual(z, pr, n), e = norm(r), mu = 1e-2;
    if (!Number.isFinite(e)) return { z, error: Infinity };
    for (let it = 0; it < iters && e > 1e-10; it++) {
      const J = [0, 1, 2, 3, 4].map(j => {
        const h = 1e-7 * Math.max(1, Math.abs(z[j])), u = z.slice();
        u[j] += h;
        return residual(u, pr, n).map((v, i) => (v - r[i]) / h);
      });
      const A = J.map((c, i) => J.map((d, j) => c.reduce((s, v, k) => s + v * d[k], 0) + (i === j ? mu : 0)));
      const d = solveLinear(A, J.map(c => -c.reduce((s, v, k) => s + v * r[k], 0)));
      if (!d || d.some(v => !Number.isFinite(v))) break;
      const len = Math.hypot(...d), scale = len > 2 ? 2 / len : 1;
      const u = z.map((v, i) => v + scale * d[i]);
      u[4] = Math.max(0.15, Math.min(18, Math.max(0.3 * z[4], Math.min(3 * z[4], u[4]))));
      const rn = residual(u, pr, n), en = norm(rn);
      if (Number.isFinite(en) && en < e) { z = u; r = rn; e = en; mu = Math.max(mu / 5, 1e-9); }
      else { mu *= 10; if (mu > 1e8) break; }
    }
    return { z, error: e };
  }

  function wrapPi(a) {
    const TAU = 2 * Math.PI;
    let m = (a + Math.PI) % TAU;
    if (m < 0) m += TAU;
    return m - Math.PI;
  }

  // problem: {a, b (circle centre north, east, m), R, psi0 (rad), w0 (rad/s),
  // alpha}. Returns the distinct extremals found, lowest cost first.
  function solve(problem, opts) {
    const V = PAPER.V, R = problem.R || PAPER.R;
    const dist = Math.hypot(problem.a, problem.b);
    const t0Raw = (Math.abs(problem.a) + Math.abs(problem.b) + dist) / (2 * V); // Eq. (17)
    // Safe time-scale floor prevents degeneration when the target circle is close to the origin.
    const t0 = Math.max(t0Raw, (dist + 3 * R) / V, 35);
    const tau = t0 / 4;
    const tCap = Math.max(2.5 * t0Raw, (dist + 18 * R) / V + 80);
    const pr = {
      psi0: problem.psi0, w0: (problem.w0 || 0) * tau, r: R / (V * tau),
      cx: problem.a / (V * tau), cy: problem.b / (V * tau),
      A: (problem.alpha || 0) * b * b * Math.pow(tau, 4),
    };
    let seed = 1;
    const rnd = () => (seed = (seed * 16807) % 2147483647) / 2147483647 * 2 - 1;
    const found = [];

    const acceptSol = (zSol) => {
      const sol = shoot(zSol, pr, 200, 25);
      if (sol.error > 1e-7) return false;
      const S = sol.z[4], T = S * tau;
      if (!(T > 0) || T > tCap) return false;
      if (found.some(f => Math.abs(f.T - T) < 1e-2 && Math.abs(f.z[0] - sol.z[0]) < 1e-3)) return true;
      const end = integrate(sol.z, pr, 200);
      const effort = end[6] / (b * b * tau * tau * tau); // integral of u^2/2
      const d1 = end[0] - pr.cx, d2 = end[1] - pr.cy;
      found.push({
        z: sol.z, T, tau, pr, effort, cost: effort + (problem.alpha || 0) * T, error: sol.error,
        sense: Math.sign(d1 * Math.sin(end[2]) - d2 * Math.cos(end[2])), // +1 clockwise seen from above
      });
      return true;
    };

    const trySeed = (z0, nCoarse, itCoarse) => {
      const sol = shoot(z0, pr, nCoarse, itCoarse);
      if (sol.error > 1e-5) return false;
      return acceptSol(sol.z);
    };

    // Physics-informed structured seeds: gentle cubic-heading turn guesses for both CW and CCW.
    const brg = dist > 1e-6 ? Math.atan2(problem.b, problem.a) : problem.psi0;
    const dCenter = wrapPi(brg - problem.psi0);
    const offAng = dist > R ? Math.asin(Math.min(0.95, R / dist)) : 0.6;
    const deltas = [
      dCenter + offAng,
      dCenter - offAng,
      dCenter > 0 ? dCenter - 2 * Math.PI + offAng : dCenter + 2 * Math.PI - offAng,
      dCenter > 0 ? dCenter - 2 * Math.PI - offAng : dCenter + 2 * Math.PI + offAng,
    ];
    for (const del of deltas) {
      for (const S0 of [3.6, 5.2]) {
        const p0 = (6 * del) / (S0 * S0);
        const q0 = (-12 * del) / (S0 * S0 * S0);
        const mMag = Math.min(2.5, Math.abs(q0) * 0.5);
        const m1 = -mMag * Math.cos(brg), m2 = -mMag * Math.sin(brg);
        trySeed([m1, m2, p0, q0, S0], 40, 60);
      }
    }

    // Gentle-basin multi-start shooting (strictly preserves baseline convergence basin).
    const tries = (opts && opts.tries) || 80;
    for (let i = 0; i < tries; i++) {
      const stretch = i < 4 ? [1, 0.9, 1.15, 1.4][i] : 0.65 + 1.35 * Math.abs(rnd());
      const scale = i < 4 ? 0 : [0.1, 0.4, 1.2, 2.5][i % 4];
      const z = [scale * rnd(), scale * rnd(), scale * rnd(), scale * rnd(), 4 * stretch];
      trySeed(z, 40, 60);
    }

    // Additive homotopy continuation in A when alpha > 0 and fewer than 2 branches converged
    // (or pr.A is large/small): solve at well-conditioned A_mid = 1.0, then continue to pr.A.
    if (pr.A > 0 && (found.length < 2 || pr.A > 4 || pr.A < 0.05)) {
      const prMid = Object.assign({}, pr, { A: 1.0 });
      const midSols = [];
      for (const del of deltas) {
        const S0 = 4.2;
        const p0 = (6 * del) / (S0 * S0), q0 = (-12 * del) / (S0 * S0 * S0);
        const s = shoot([-0.5 * Math.cos(brg), -0.5 * Math.sin(brg), p0, q0, S0], prMid, 40, 60);
        if (s.error < 1e-5 && s.z[4] > 0.2 && s.z[4] < 14) {
          if (midSols.every(q => Math.abs(q[4] - s.z[4]) > 0.05 || Math.abs(q[0] - s.z[0]) > 0.05)) {
            midSols.push(s.z);
          }
        }
      }
      for (let i = 0; i < 20 && midSols.length < 4; i++) {
        const sc = [0.2, 0.7, 1.6][i % 3];
        const s = shoot([sc * rnd(), sc * rnd(), sc * rnd(), sc * rnd(), 3.0 + 3.0 * Math.abs(rnd())], prMid, 40, 60);
        if (s.error < 1e-5 && s.z[4] > 0.2 && s.z[4] < 14) {
          if (midSols.every(q => Math.abs(q[4] - s.z[4]) > 0.05 || Math.abs(q[0] - s.z[0]) > 0.05)) {
            midSols.push(s.z);
          }
        }
      }
      const nCont = Math.max(4, Math.min(14, Math.ceil(Math.abs(Math.log(pr.A)) * 2.5)));
      for (const zStart of midSols) {
        let zCur = zStart.slice(), ok = true;
        for (let step = 1; step <= nCont; step++) {
          const frac = step / nCont;
          const aCur = Math.exp(frac * Math.log(pr.A));
          const prStep = Object.assign({}, pr, { A: aCur });
          const res = shoot(zCur, prStep, 50, 60);
          if (res.error > 1e-4) { ok = false; break; }
          zCur = res.z;
        }
        if (ok) acceptSol(zCur);
      }
    }

    // Broad fallback wave if still no solution converged.
    if (found.length === 0) {
      for (const del of [0.8, -0.8, 2.2, -2.2, 3.6, -3.6, 5.0, -5.0]) {
        for (const S0 of [2.5, 4.5, 7.0, 10.0]) {
          const p0 = (6 * del) / (S0 * S0);
          const q0 = (-12 * del) / (S0 * S0 * S0);
          trySeed([0, 0, p0, q0, S0], 60, 80);
          if (found.length >= 2) break;
        }
        if (found.length >= 2) break;
      }
    }

    found.sort((p, q) => p.cost - q.cost);
    return found;
  }

  // Samples {t, north, east, psi, w (rad/s), u (m)} along a solution.
  function sample(sol, n) {
    const V = PAPER.V, tau = sol.tau;
    return integrate(sol.z, sol.pr, n || 400, true).map((s, i, all) => ({
      t: sol.T * i / (all.length - 1), north: s[0] * V * tau, east: s[1] * V * tau,
      psi: s[2], w: s[3] / tau, u: s[4] / (tau * tau * b),
    }));
  }

  // The five use cases of Section IV.C: centre (north, east) and initial heading.
  const CASES = [
    { a: 200, b: 200, psi0: Math.PI / 3 },
    { a: 200, b: 200, psi0: -Math.PI / 8 },
    { a: 200, b: 50, psi0: 0 },
    { a: 100, b: -300, psi0: 0 },
    { a: 200, b: 200, psi0: 0 },
  ];

  return { PAPER, CASES, solve, sample };
})();

if (typeof window !== 'undefined') window.ParafoilCircleHoming = ParafoilCircleHoming;
if (typeof module !== 'undefined') module.exports = ParafoilCircleHoming;
