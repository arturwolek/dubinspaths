// Energy-optimal level flight of a solar-powered aircraft, after A. T. Klesh
// and P. T. Kabamba, AIAA 2007-6655. Equation numbers refer to that paper.
// Discretization method of Section V: bank angle and speed are constant on n
// intervals of equal duration, the final time is free up to TM, and the final
// energy is maximized subject to the final position and heading. The paper
// uses fmincon; here a sequential quadratic programming iteration with a
// damped BFGS Hessian, analytic adjoint derivatives, and warm-started active
// set is used. Angles are in rad, counterclockwise from x.

const SolarAircraft = (() => {
  // Table 5.
  const A = { S: 0.1566, m: 1.2, g: 9.81, b: 0.711, oswald: 0.992, cd0: 0.011, etaProp: 0.7, rho: 1.29 };
  A.W = A.m * A.g;
  A.K = A.S / (Math.PI * A.oswald * A.b * A.b);
  const V0_CONST = Math.pow(4 * A.K * A.W * A.W / (3 * A.cd0 * A.rho * A.rho * A.S * A.S), 0.25);
  const POUT_C1 = 0.5 * A.rho * A.S * A.cd0 / A.etaProp;
  const POUT_C2 = 2 * A.K * A.W * A.W / (A.rho * A.S * A.etaProp);

  // Eq. (15).
  const vmin = (phi) => V0_CONST / Math.sqrt(Math.cos(phi));

  // Eqs. (7)-(11).
  function pOut(phi, V) {
    const cphi = Math.cos(phi);
    return POUT_C1 * V * V * V + POUT_C2 / (V * cphi * cphi);
  }

  // z = [phi_1..phi_n, s_1..s_n, tf/TM] with V_j = s_j vmin(phi_j), s_j >= 1.
  // pr: {x0, y0, th0, sun: {a, e}, power: eta Psd S (W), TM, n}.
  function rollout(z, pr) {
    const n = pr.n, dt = z[2 * n] * pr.TM / n, a = pr.sun.a, e = pr.sun.e;
    const se = Math.sin(e), ce = Math.cos(e);
    let x = pr.x0, y = pr.y0, psi = pr.th0, ein = 0, eout = 0;
    const segs = new Array(n);
    for (let j = 0; j < n; j++) {
      const phi = z[j], cphi = Math.cos(phi), sphi = Math.sin(phi);
      const V = z[n + j] * V0_CONST / Math.sqrt(cphi);
      const om = A.g * (sphi / cphi) / V;
      const h = 0.5 * om * dt;
      const sinc = Math.abs(h) < 1e-4 ? 1 - h * h / 6 : Math.sin(h) / h;
      const mid = psi + h;
      const out = POUT_C1 * V * V * V + POUT_C2 / (V * cphi * cphi);
      // Eqs. (4)-(6): the heading is linear in time, so the integral is exact.
      const inc = dt * (cphi * se - ce * sphi * Math.sin(a - mid) * sinc);
      segs[j] = { x, y, psi, phi, V, om, t: j * dt, dt };
      x += V * dt * sinc * Math.cos(mid);
      y += V * dt * sinc * Math.sin(mid);
      psi += om * dt;
      ein += pr.power * inc;
      eout += out * dt;
    }
    return { x, y, psi, ein, eout, energy: ein - eout, tf: z[2 * n] * pr.TM, segs };
  }

  // In-place Gaussian elimination with partial pivoting on flat (k x (k+1)) matrix T.
  function solveFlat(T, k, out) {
    const stride = k + 1;
    for (let c = 0; c < k; c++) {
      let p = c, maxv = Math.abs(T[c * stride + c]);
      for (let i = c + 1; i < k; i++) {
        const av = Math.abs(T[i * stride + c]);
        if (av > maxv) { maxv = av; p = i; }
      }
      if (maxv < 1e-14) return false;
      if (p !== c) {
        const rc = c * stride, rp = p * stride;
        for (let j = c; j <= k; j++) {
          const tmp = T[rc + j]; T[rc + j] = T[rp + j]; T[rp + j] = tmp;
        }
      }
      const rc = c * stride, piv = T[rc + c];
      for (let i = c + 1; i < k; i++) {
        const ri = i * stride, f = T[ri + c] / piv;
        if (f !== 0) {
          for (let j = c + 1; j <= k; j++) T[ri + j] -= f * T[rc + j];
        }
      }
    }
    for (let i = k - 1; i >= 0; i--) {
      const ri = i * stride;
      let s = T[ri + k];
      for (let j = i + 1; j < k; j++) s -= T[ri + j] * out[j];
      out[i] = s / T[ri + i];
    }
    return true;
  }

  // Local optimization from one starting point. goal: {x, y, th}, where th
  // includes the whole turns.
  function optimize(z0, pr, goal, iters) {
    const n = pr.n, N = 2 * n + 1, L = 100, E = 1000;
    const invL = 1 / L, invE = 1 / E;
    const TM = pr.TM, ddtDu = TM / n, sunA = pr.sun.a, power = pr.power;
    const se = Math.sin(pr.sun.e), ce = Math.cos(pr.sun.e);
    const x0 = pr.x0, y0 = pr.y0, th0 = pr.th0;
    const gx = goal.x, gy = goal.y, gth = goal.th;

    const lo = new Float64Array(N), hi = new Float64Array(N);
    for (let j = 0; j < n; j++) { lo[j] = -1.2; hi[j] = 1.2; }
    for (let j = 0; j < n; j++) { lo[n + j] = 1; hi[n + j] = 2.5; }
    lo[2 * n] = 0.02; hi[2 * n] = 1;

    // Preallocated work arrays for zero-allocation SQP iterations.
    let z = new Float64Array(N), z2 = new Float64Array(N);
    for (let i = 0; i < N; i++) z[i] = Math.max(lo[i], Math.min(hi[i], z0[i]));
    let g = new Float64Array(N), g2 = new Float64Array(N);
    let J0 = new Float64Array(N), J1 = new Float64Array(N), J2 = new Float64Array(N);
    let J0n = new Float64Array(N), J1n = new Float64Array(N), J2n = new Float64Array(N);
    const cVal = new Float64Array(3), cVal2 = new Float64Array(3);

    // Forward-pass segment buffers for O(n) reverse-mode analytic derivatives.
    const bDx = new Float64Array(n), bDy = new Float64Array(n);
    const bDEin = new Float64Array(n), bDEout = new Float64Array(n);
    const bV = new Float64Array(n), bOm = new Float64Array(n);
    const bCphi = new Float64Array(n), bSphi = new Float64Array(n), bTphi = new Float64Array(n);
    const bSinc = new Float64Array(n), bDsinc = new Float64Array(n);
    const bCmid = new Float64Array(n), bSmid = new Float64Array(n);
    const bSam = new Float64Array(n), bCam = new Float64Array(n);
    const bPout = new Float64Array(n);

    // Fast objective + constraint evaluation without allocating segments.
    function evalOnly(zv, cOut) {
      const dt = zv[2 * n] * ddtDu;
      let x = x0, y = y0, psi = th0, ein = 0, eout = 0;
      for (let j = 0; j < n; j++) {
        const phi = zv[j], cphi = Math.cos(phi), sphi = Math.sin(phi);
        const V = zv[n + j] * V0_CONST / Math.sqrt(cphi);
        const om = A.g * (sphi / cphi) / V;
        const h = 0.5 * om * dt;
        const sinc = Math.abs(h) < 1e-4 ? 1 - h * h / 6 : Math.sin(h) / h;
        const mid = psi + h;
        const out = POUT_C1 * V * V * V + POUT_C2 / (V * cphi * cphi);
        const inc = dt * (cphi * se - ce * sphi * Math.sin(sunA - mid) * sinc);
        const vdt = V * dt * sinc;
        x += vdt * Math.cos(mid);
        y += vdt * Math.sin(mid);
        psi += om * dt;
        ein += power * inc;
        eout += out * dt;
      }
      cOut[0] = (x - gx) * invL;
      cOut[1] = (y - gy) * invL;
      cOut[2] = psi - gth;
      return -(ein - eout) * invE;
    }

    // Exact O(n) forward + reverse adjoint evaluation of f, c, g, and J.
    function evalWithDerivs(zv, cOut, gOut, j0Out, j1Out, j2Out) {
      const dt = zv[2 * n] * ddtDu;
      let x = x0, y = y0, psi = th0, ein = 0, eout = 0;
      for (let j = 0; j < n; j++) {
        const phi = zv[j], sj = zv[n + j];
        const cphi = Math.cos(phi), sphi = Math.sin(phi), tphi = sphi / cphi;
        const V = sj * V0_CONST / Math.sqrt(cphi);
        const om = A.g * tphi / V;
        const h = 0.5 * om * dt;
        let sinc, dsinc;
        if (Math.abs(h) < 1e-4) {
          const h2 = h * h;
          sinc = 1 - h2 / 6;
          dsinc = (-h / 3) * (1 - 0.1 * h2);
        } else {
          sinc = Math.sin(h) / h;
          dsinc = (Math.cos(h) - sinc) / h;
        }
        const mid = psi + h;
        const cmid = Math.cos(mid), smid = Math.sin(mid);
        const am = sunA - mid, sam = Math.sin(am), cam = Math.cos(am);
        const out = POUT_C1 * V * V * V + POUT_C2 / (V * cphi * cphi);
        const inc = dt * (cphi * se - ce * sphi * sam * sinc);
        const vdt = V * dt * sinc;
        const dx = vdt * cmid, dy = vdt * smid;
        const dEin = power * inc, dEout = out * dt;
        x += dx; y += dy; psi += om * dt;
        ein += dEin; eout += dEout;
        bDx[j] = dx; bDy[j] = dy; bDEin[j] = dEin; bDEout[j] = dEout;
        bV[j] = V; bOm[j] = om;
        bCphi[j] = cphi; bSphi[j] = sphi; bTphi[j] = tphi;
        bSinc[j] = sinc; bDsinc[j] = dsinc;
        bCmid[j] = cmid; bSmid[j] = smid; bSam[j] = sam; bCam[j] = cam;
        bPout[j] = out;
      }
      cOut[0] = (x - gx) * invL;
      cOut[1] = (y - gy) * invL;
      cOut[2] = psi - gth;

      // Reverse adjoint accumulation for downstream heading sensitivities.
      let adjX = 0, adjY = 0, adjEin = 0;
      let dxDdt = 0, dyDdt = 0, dpsiDdt = 0, dEinDdt = 0, dEoutDdt = 0;
      const pDt = power * dt;
      for (let j = n - 1; j >= 0; j--) {
        const sj = zv[n + j];
        const dx = bDx[j], dy = bDy[j], dEin = bDEin[j], dEout = bDEout[j];
        const V = bV[j], om = bOm[j];
        const cphi = bCphi[j], sphi = bSphi[j], tphi = bTphi[j];
        const sinc = bSinc[j], dsinc = bDsinc[j];
        const cmid = bCmid[j], smid = bSmid[j], sam = bSam[j], cam = bCam[j];
        const out = bPout[j];

        const vDt = V * dt;
        const ddxDh = vDt * (dsinc * cmid - sinc * smid);
        const ddyDh = vDt * (dsinc * smid + sinc * cmid);
        const pDtCeSphi = pDt * ce * sphi;
        const ddEinDh = pDtCeSphi * (cam * sinc - sam * dsinc);

        // Derivative wrt phi_j
        const domDphi = (A.g / V) * (1 + 0.5 * tphi * tphi);
        const dhDphi = 0.5 * dt * domDphi;
        const ddpsiDphi = dt * domDphi;
        const halfT = 0.5 * tphi;
        const dxDphi = dx * halfT + ddxDh * dhDphi + adjX * ddpsiDphi;
        const dyDphi = dy * halfT + ddyDh * dhDphi + adjY * ddpsiDphi;
        const dEinDphi = pDt * (-sphi * se - ce * cphi * sam * sinc) + ddEinDh * dhDphi + adjEin * ddpsiDphi;
        const dEoutDphi = 1.5 * dEout * tphi;
        gOut[j] = -(dEinDphi - dEoutDphi) * invE;
        j0Out[j] = dxDphi * invL;
        j1Out[j] = dyDphi * invL;
        j2Out[j] = ddpsiDphi;

        // Derivative wrt s_j
        const invS = 1 / sj;
        const domDs = -om * invS;
        const dhDs = 0.5 * dt * domDs;
        const ddpsiDs = dt * domDs;
        const dxDs = dx * invS + ddxDh * dhDs + adjX * ddpsiDs;
        const dyDs = dy * invS + ddyDh * dhDs + adjY * ddpsiDs;
        const dEinDs = ddEinDh * dhDs + adjEin * ddpsiDs;
        const dEoutDs = dt * (3 * POUT_C1 * V * V * V - POUT_C2 / (V * cphi * cphi)) * invS;
        gOut[n + j] = -(dEinDs - dEoutDs) * invE;
        j0Out[n + j] = dxDs * invL;
        j1Out[n + j] = dyDs * invL;
        j2Out[n + j] = ddpsiDs;

        // Contribution to derivative wrt dt (then scaled by ddtDu = TM / n)
        const invDt = 1 / dt;
        const halfOm = 0.5 * om;
        dxDdt += dx * invDt + ddxDh * halfOm + adjX * om;
        dyDdt += dy * invDt + ddyDh * halfOm + adjY * om;
        dpsiDdt += om;
        dEinDdt += dEin * invDt + ddEinDh * halfOm + adjEin * om;
        dEoutDdt += out;

        // Accumulate sensitivities wrt psi_j for upstream segments
        adjX -= dy;
        adjY += dx;
        adjEin += pDtCeSphi * cam * sinc;
      }
      gOut[2 * n] = -(dEinDdt - dEoutDdt) * ddtDu * invE;
      j0Out[2 * n] = dxDdt * ddtDu * invL;
      j1Out[2 * n] = dyDdt * ddtDu * invL;
      j2Out[2 * n] = dpsiDdt * ddtDu;

      return -(ein - eout) * invE;
    }

    let fVal = evalWithDerivs(z, cVal, g, J0, J1, J2);
    let pen = 10;

    // Flat NxN damped BFGS Hessian approximation B.
    const B = new Float64Array(N * N);
    for (let i = 0; i < N; i++) B[i * N + i] = i < 2 * n ? 1 : 2;

    // Preallocated QP & BFGS scratch buffers.
    const maxK = N + 3;
    const Tmat = new Float64Array(maxK * (maxK + 1));
    const qSol = new Float64Array(maxK);
    const d = new Float64Array(N);
    const lam = new Float64Array(3);
    const activeBound = new Int8Array(N); // warm-start active set: 0 free, -1 lo, +1 hi
    const fixedState = new Int8Array(N);
    const fixedVal = new Float64Array(N);
    const freeIdx = new Int32Array(N);
    const fixedIdx = new Int32Array(N);
    const sVec = new Float64Array(N);
    const yVec = new Float64Array(N);
    const Bs = new Float64Array(N);
    const wVec = new Float64Array(N);

    for (let it = 0; it < iters; it++) {
      // Warm-start active set from previous SQP iteration.
      for (let i = 0; i < N; i++) {
        const ab = activeBound[i];
        fixedState[i] = ab;
        if (ab === -1) fixedVal[i] = lo[i] - z[i];
        else if (ab === 1) fixedVal[i] = hi[i] - z[i];
        else fixedVal[i] = 0;
      }

      let qpOk = false;
      const maxPass = N + 8;
      for (let attempt = 0; attempt < 2; attempt++) {
        if (attempt === 1) {
          // Fallback to cold start if warm start cycled.
          fixedState.fill(0);
          fixedVal.fill(0);
        }
        let converged = false;
        for (let pass = 0; pass < maxPass; pass++) {
          let m = 0, nFix = 0;
          for (let i = 0; i < N; i++) {
            if (fixedState[i] === 0) freeIdx[m++] = i;
            else fixedIdx[nFix++] = i;
          }
          const k = m + 3, stride = k + 1;
          for (let p = 0; p < m; p++) {
            const i = freeIdx[p], rowB = i * N, rowT = p * stride;
            for (let q = 0; q < m; q++) Tmat[rowT + q] = B[rowB + freeIdx[q]];
            Tmat[rowT + m] = J0[i];
            Tmat[rowT + m + 1] = J1[i];
            Tmat[rowT + m + 2] = J2[i];
            let rhs = -g[i];
            for (let q = 0; q < nFix; q++) {
              const fj = fixedIdx[q];
              rhs -= B[rowB + fj] * fixedVal[fj];
            }
            Tmat[rowT + k] = rhs;
          }
          // 3 equality constraint rows
          for (let c = 0; c < 3; c++) {
            const Jc = c === 0 ? J0 : c === 1 ? J1 : J2;
            const rowT = (m + c) * stride;
            for (let q = 0; q < m; q++) Tmat[rowT + q] = Jc[freeIdx[q]];
            Tmat[rowT + m] = 0;
            Tmat[rowT + m + 1] = 0;
            Tmat[rowT + m + 2] = 0;
            Tmat[rowT + m + c] = -1e-9;
            let rhs = -cVal[c];
            for (let q = 0; q < nFix; q++) {
              const fj = fixedIdx[q];
              rhs -= Jc[fj] * fixedVal[fj];
            }
            Tmat[rowT + k] = rhs;
          }

          if (!solveFlat(Tmat, k, qSol)) return null;
          for (let p = 0; p < m; p++) d[freeIdx[p]] = qSol[p];
          for (let q = 0; q < nFix; q++) {
            const fj = fixedIdx[q];
            d[fj] = fixedVal[fj];
          }
          lam[0] = qSol[m]; lam[1] = qSol[m + 1]; lam[2] = qSol[m + 2];

          let worst = -1, excess = 1e-12;
          for (let p = 0; p < m; p++) {
            const i = freeIdx[p], zi = z[i] + d[i];
            const exLo = lo[i] - zi, exHi = zi - hi[i];
            const ex = exLo > exHi ? exLo : exHi;
            if (ex > excess) { excess = ex; worst = i; }
          }
          if (worst >= 0) {
            if (z[worst] + d[worst] < lo[worst]) {
              fixedState[worst] = -1;
              fixedVal[worst] = lo[worst] - z[worst];
            } else {
              fixedState[worst] = 1;
              fixedVal[worst] = hi[worst] - z[worst];
            }
            continue;
          }
          // Release a bound whose multiplier has the wrong sign.
          let rel = -1, big = 1e-9;
          for (let q = 0; q < nFix; q++) {
            const i = fixedIdx[q], rowB = i * N;
            let s = g[i] + J0[i] * lam[0] + J1[i] * lam[1] + J2[i] * lam[2];
            for (let j = 0; j < N; j++) s += B[rowB + j] * d[j];
            const bad = fixedState[i] === -1 ? -s : s;
            if (bad > big) { big = bad; rel = i; }
          }
          if (rel < 0) { converged = true; break; }
          fixedState[rel] = 0;
          fixedVal[rel] = 0;
        }
        if (converged) { qpOk = true; break; }
      }
      if (!qpOk) {
        // Accept current step even if pass limit hit on fallback
      }
      for (let i = 0; i < N; i++) activeBound[i] = fixedState[i];

      let len = 0;
      for (let i = 0; i < N; i++) {
        const ad = Math.abs(d[i]);
        if (ad > len) len = ad;
      }
      const viol = Math.max(Math.abs(cVal[0]), Math.abs(cVal[1]), Math.abs(cVal[2]));
      if (len < 1e-7 && viol < 1e-7) break;

      const maxLam = Math.max(Math.abs(lam[0]), Math.abs(lam[1]), Math.abs(lam[2]));
      if (2 * maxLam + 1 > pen) pen = 2 * maxLam + 1;
      const merit0 = fVal + pen * (Math.abs(cVal[0]) + Math.abs(cVal[1]) + Math.abs(cVal[2]));

      let t = Math.min(1, 0.5 / Math.max(len, 1e-12));
      let accepted = false;
      for (; t > 1e-7; t *= 0.5) {
        for (let i = 0; i < N; i++) {
          const val = z[i] + t * d[i];
          z2[i] = val < lo[i] ? lo[i] : (val > hi[i] ? hi[i] : val);
        }
        const f2 = evalOnly(z2, cVal2);
        const merit2 = f2 + pen * (Math.abs(cVal2[0]) + Math.abs(cVal2[1]) + Math.abs(cVal2[2]));
        if (merit2 < merit0 - 1e-10) {
          accepted = true;
          break;
        }
      }
      if (!accepted) break;

      const f2 = evalWithDerivs(z2, cVal2, g2, J0n, J1n, J2n);
      const l0 = lam[0], l1 = lam[1], l2 = lam[2];
      for (let i = 0; i < N; i++) {
        sVec[i] = z2[i] - z[i];
        yVec[i] = g2[i] - g[i] + (J0n[i] - J0[i]) * l0 + (J1n[i] - J1[i]) * l1 + (J2n[i] - J2[i]) * l2;
      }
      let sBs = 0, sy = 0;
      for (let i = 0; i < N; i++) {
        const rowB = i * N;
        let acc = 0;
        for (let j = 0; j < N; j++) acc += B[rowB + j] * sVec[j];
        Bs[i] = acc;
        sBs += sVec[i] * acc;
        sy += sVec[i] * yVec[i];
      }
      const th = sy >= 0.2 * sBs ? 1 : 0.8 * sBs / (sBs - sy);
      const omTh = 1 - th;
      let sw = 0;
      for (let i = 0; i < N; i++) {
        const wi = th * yVec[i] + omTh * Bs[i];
        wVec[i] = wi;
        sw += sVec[i] * wi;
      }
      if (sw > 1e-16 && sBs > 1e-16) {
        const invSBs = 1 / sBs, invSw = 1 / sw;
        for (let i = 0; i < N; i++) {
          const rowB = i * N, bsi = Bs[i] * invSBs, wi = wVec[i] * invSw;
          for (let j = 0; j < N; j++) B[rowB + j] += wi * wVec[j] - bsi * Bs[j];
        }
      }
      // Swap buffers
      let tmp;
      tmp = z; z = z2; z2 = tmp;
      tmp = g; g = g2; g2 = tmp;
      tmp = J0; J0 = J0n; J0n = tmp;
      tmp = J1; J1 = J1n; J1n = tmp;
      tmp = J2; J2 = J2n; J2n = tmp;
      cVal[0] = cVal2[0]; cVal[1] = cVal2[1]; cVal[2] = cVal2[2];
      fVal = f2;
    }
    const err = Math.max(Math.abs(cVal[0]) * L, Math.abs(cVal[1]) * L);
    if (err > 1e-3 || Math.abs(cVal[2]) > 1e-5) return null;
    const zArr = Array.from(z);
    return Object.assign(rollout(zArr, pr), { z: zArr, posError: err });
  }

  // problem: {start: {x, y, th}, goal: {x, y, th}, a, e (rad), power (W), TM, n}.
  // Returns the best solution over several starting points, or null.
  function solve(problem) {
    const s = problem.start, goal = problem.goal, n = problem.n || 10;
    const pr = { x0: s.x, y0: s.y, th0: s.th, sun: { a: problem.a, e: problem.e }, power: problem.power, TM: problem.TM, n };
    const TAU = 2 * Math.PI;
    let base = goal.th - s.th;
    base -= TAU * Math.floor(base / TAU);
    const V = vmin(0), dist = Math.hypot(goal.x - s.x, goal.y - s.y);
    const chord = Math.atan2(goal.y - s.y, goal.x - s.x);
    let seed = 7;
    const rnd = () => (seed = (seed * 48271) % 2147483647) / 2147483647;
    const found = [];
    const turns = [base - TAU, base];
    // Include extra full-circle loiter windings when endurance allows looping (e.g. PR > 1).
    const minLoopDist = 2 * Math.PI * (V * V / (A.g * Math.tan(0.6)));
    if (V * pr.TM > dist + minLoopDist * 1.15) {
      turns.push(base + TAU);
      turns.push(base - 2 * TAU);
    }
    const prRatio = powerRatio(pr.power, pr.sun.e);
    for (const turn of turns) {
      // constant turn rate, turn-straight-turn, sun-tilting, and random schedules
      const starts = [];
      const fracs = [1];
      const fShort = Math.min(1, 1.05 * dist / (V * pr.TM));
      const fMed = Math.min(1, 1.3 * dist / (V * pr.TM));
      if (fMed < 0.96) fracs.push(fMed);
      if (fShort >= 0.05 && Math.abs(fShort - fMed) > 0.08 && fShort < 0.95) fracs.push(fShort);
      for (const frac of fracs) {
        const T = frac * pr.TM, k = Math.atan(V * turn / (A.g * T));
        starts.push([...Array(n).fill(k), ...Array(n).fill(1), frac]);
        let first = chord - s.th;
        first -= TAU * Math.round(first / TAU);
        const q = Math.max(1, Math.round(n / 5)), dt = T / n;
        const bank = (angle) => Math.atan(V * angle / (A.g * q * dt));
        starts.push([...Array.from({ length: n }, (_, j) => (j < q ? bank(first) : j >= n - q ? bank(turn - first) : 0)), ...Array(n).fill(1), frac]);
        // Sun-tilting initial guess: slight sinusoidal bank leaning toward sun azimuth.
        if (prRatio > 0.5 && Math.abs(turn) < 1.5 * TAU) {
          const sunSgn = Math.sin(pr.sun.a - chord) >= 0 ? -1 : 1;
          starts.push([...Array.from({ length: n }, (_, j) => k + sunSgn * 0.12 * Math.sin(Math.PI * (j + 0.5) / n)), ...Array(n).fill(1), frac]);
        }
      }
      const nRand = Math.abs(turn) <= TAU + 1e-6 ? 5 : 2;
      for (let i = 0; i < nRand; i++) {
        const p = rnd() * TAU, amp = 0.05 + 0.45 * rnd(), k = Math.atan(V * turn / (A.g * pr.TM));
        const sp = 1 + 0.15 * rnd();
        starts.push([...Array.from({ length: n }, (_, j) => k + amp * Math.sin(p + TAU * j / n)), ...Array(n).fill(sp), 0.35 + 0.65 * rnd()]);
      }
      for (const z of starts) {
        const r = optimize(z, pr, { x: goal.x, y: goal.y, th: s.th + turn }, problem.iters || 160);
        if (r) found.push(r);
      }
    }
    // Fallback retry with higher iteration cap and elevated speed guesses if needed.
    if (!found.length) {
      for (const turn of [base - TAU, base]) {
        for (const sp of [1.15, 1.45, 1.85]) {
          const k = Math.atan(V * sp * turn / (A.g * pr.TM));
          const r = optimize([...Array(n).fill(k), ...Array(n).fill(sp), 1], pr, { x: goal.x, y: goal.y, th: s.th + turn }, problem.iters || 240);
          if (r) found.push(r);
        }
      }
    }
    found.sort((p, q) => q.energy - p.energy);
    if (!found.length) return null;
    return Object.assign(found[0], { pr, found: found.map((f) => f.energy) });
  }

  // Points {x, y, psi, t, phi, V} along a solution.
  function sample(sol) {
    const out = [];
    for (const g of sol.segs) {
      const m = Math.max(2, Math.ceil(Math.abs(g.om * g.dt) / 0.05), Math.ceil(g.V * g.dt / 20));
      for (let i = 0; i <= m; i++) {
        const t = g.dt * i / m, h = g.om * t / 2, sinc = Math.abs(h) < 1e-4 ? 1 - h * h / 6 : Math.sin(h) / h;
        out.push({ x: g.x + g.V * t * sinc * Math.cos(g.psi + h), y: g.y + g.V * t * sinc * Math.sin(g.psi + h),
          psi: g.psi + g.om * t, t: g.t + t, phi: g.phi, V: g.V });
      }
    }
    return out;
  }

  // Eq. (36).
  const powerRatio = (power, e) => power * Math.sin(e) / pOut(0, vmin(0));

  return { AIRCRAFT: A, vmin, pOut, rollout, optimize, solve, sample, powerRatio };
})();

if (typeof module !== 'undefined') module.exports = SolarAircraft;
