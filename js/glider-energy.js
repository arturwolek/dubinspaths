// Energy-optimal glider paths with speed and load factor controls. Model and
// extremal controls: A. Wolek, E. M. Cliff, and C. A. Woolsey, JGCD, 2016,
// doi:10.2514/1.G001345. Equation numbers below refer to that paper. The
// numerical solution of the boundary value problem was written for this site.
//
// Units are those of the paper: speed is divided by the best-glide speed and
// length by (best-glide speed)^2 / g.

const GliderEnergy = (() => {
  const TAU = 2 * Math.PI, EPS = 0.02, LUT_N = 128;
  const wrap = (a) => a - TAU * Math.round(a / TAU);
  const mod = (a) => ((a % TAU) + TAU) % TAU;

  // q = { ld, nmax, vmin }
  function model(q) {
    const p2 = 1 / (q.vmin * q.vmin), nmax = q.nmax;
    const p2sq = p2 * p2;
    const klim = Math.sqrt((p2sq - 1) / (p2sq + 1));
    const nmaxSq = nmax * nmax;
    if (nmaxSq < 1 + klim * klim) throw new Error('nmax is too small for this stall speed');
    const corner = (1 + 1 / p2sq) * nmaxSq * Math.sqrt(nmaxSq - 1) / 2;
    const cScale = 2 * p2sq / (1 + p2sq);
    const stallCostFactor = 0.5 * (p2 + 1 / p2);
    const cornerTurn = p2 * Math.sqrt((nmaxSq - 1) / nmaxSq);
    const cornerCost = nmax * stallCostFactor;
    const kSpan = corner - klim;
    const invKSpan = kSpan > 1e-12 ? LUT_N / kSpan : 0;
    const wLut = new Float64Array(LUT_N + 1);
    wLut[0] = 1 + klim * klim;
    wLut[LUT_N] = nmaxSq;
    if (kSpan > 1e-12) {
      let w = nmaxSq;
      for (let i = LUT_N - 1; i >= 1; i--) {
        const k = klim + kSpan * i / LUT_N;
        const c = k * cScale, c2 = c * c;
        for (let it = 0; it < 30; it++) {
          const d = (w * w * (w - 1) - c2) / (3 * w * w - 2 * w);
          w -= d;
          if (Math.abs(d) < 1e-13) break;
        }
        wLut[i] = w;
      }
    }
    return {
      p2, p2sq, nmax, nmaxSq, klim, corner, ld: q.ld,
      cScale, stallCostFactor, cornerTurn, cornerCost, invKSpan, wLut,
    };
  }

  // Solve w^2 (w - 1) = c^2 on the stall boundary (klim < ak < corner) to
  // machine precision using the lookup table and two Newton steps.
  function stallW(m, ak) {
    const c = ak * m.cScale, c2 = c * c;
    const pos = (ak - m.klim) * m.invKSpan;
    let idx = pos | 0;
    if (idx >= LUT_N) idx = LUT_N - 1;
    let w = m.wLut[idx] + (pos - idx) * (m.wLut[idx + 1] - m.wLut[idx]);
    w -= (w * w * (w - 1) - c2) / (3 * w * w - 2 * w);
    w -= (w * w * (w - 1) - c2) / (3 * w * w - 2 * w);
    return w;
  }

  // Extremal load factor and speed for k = |eta_psi| / (2 eta_0 p1),
  // Eqs. (34), (35), (45), and the corner condition.
  function controls(m, k) {
    if (k <= m.klim) return { n: Math.sqrt(1 + k * k), v: Math.sqrt(Math.sqrt(1 - k * k)) };
    const n = k < m.corner ? Math.sqrt(stallW(m, k)) : m.nmax;
    return { n, v: Math.sqrt(n / m.p2) };
  }

  const cost = (c) => (c.v * c.v + c.n * c.n / (c.v * c.v)) / 2; // sink rate times L/D, Eq. (20)
  const turnRate = (c) => Math.sqrt(Math.max(0, c.n * c.n - 1)) / (c.v * c.v); // Eq. (15)

  function turnRateAt(m, ak) {
    if (ak <= m.klim) return ak / Math.sqrt(1 - ak * ak);
    if (ak >= m.corner) return m.cornerTurn;
    const w = stallW(m, ak);
    return m.p2 * Math.sqrt((w - 1) / w);
  }

  function costAt(m, ak) {
    if (ak <= m.klim) return 1 / Math.sqrt(1 - ak * ak);
    if (ak >= m.corner) return m.cornerCost;
    return Math.sqrt(stallW(m, ak)) * m.stallCostFactor;
  }

  // Control-dependent part of the Hamiltonian divided by 2 eta_0 p1.
  function hmin(m, k) {
    const ak = k < 0 ? -k : k;
    if (ak <= m.klim) return Math.sqrt(1 - ak * ak);
    if (ak >= m.corner) return m.cornerCost - ak * m.cornerTurn;
    const w = stallW(m, ak);
    return Math.sqrt(w) * m.stallCostFactor - ak * m.p2 * Math.sqrt((w - 1) / w);
  }

  // Zero-allocation scalar RK4 integration of [x, y, psi, k, J] into out[0..4].
  function integrateInto(m, k0, a, b, s1, nSteps, needJ, out) {
    const h = s1 / nSteps, h2 = 0.5 * h, h6 = h / 6;
    let x = 0, y = 0, psi = 0, k = k0, J = 0;
    for (let i = 0; i < nSteps; i++) {
      let cp = Math.cos(psi), sp = Math.sin(psi);
      let ak = k < 0 ? -k : k;
      let tr = turnRateAt(m, ak);
      const f1x = cp, f1y = sp, f1p = k > 0 ? -tr : (k < 0 ? tr : 0), f1k = a * sp - b * cp;
      const f1j = needJ ? costAt(m, ak) : 0;

      const psi2 = psi + h2 * f1p, k2 = k + h2 * f1k;
      cp = Math.cos(psi2); sp = Math.sin(psi2);
      ak = k2 < 0 ? -k2 : k2;
      tr = turnRateAt(m, ak);
      const f2x = cp, f2y = sp, f2p = k2 > 0 ? -tr : (k2 < 0 ? tr : 0), f2k = a * sp - b * cp;
      const f2j = needJ ? costAt(m, ak) : 0;

      const psi3 = psi + h2 * f2p, k3 = k + h2 * f2k;
      cp = Math.cos(psi3); sp = Math.sin(psi3);
      ak = k3 < 0 ? -k3 : k3;
      tr = turnRateAt(m, ak);
      const f3x = cp, f3y = sp, f3p = k3 > 0 ? -tr : (k3 < 0 ? tr : 0), f3k = a * sp - b * cp;
      const f3j = needJ ? costAt(m, ak) : 0;

      const psi4 = psi + h * f3p, k4 = k + h * f3k;
      cp = Math.cos(psi4); sp = Math.sin(psi4);
      ak = k4 < 0 ? -k4 : k4;
      tr = turnRateAt(m, ak);
      const f4x = cp, f4y = sp, f4p = k4 > 0 ? -tr : (k4 < 0 ? tr : 0), f4k = a * sp - b * cp;
      const f4j = needJ ? costAt(m, ak) : 0;

      x += h6 * (f1x + 2 * f2x + 2 * f3x + f4x);
      y += h6 * (f1y + 2 * f2y + 2 * f3y + f4y);
      psi += h6 * (f1p + 2 * f2p + 2 * f3p + f4p);
      k += h6 * (f1k + 2 * f2k + 2 * f3k + f4k);
      if (needJ) J += h6 * (f1j + 2 * f2j + 2 * f3j + f4j);
    }
    out[0] = x; out[1] = y; out[2] = psi; out[3] = k; out[4] = J;
  }

  // Extremal from the origin with zero heading. H = 0 at s = 0 gives a.
  function extremal(m, k0, b, s1, step, keep, fixedN) {
    const a = -hmin(m, k0), n = fixedN || Math.max(1, Math.ceil(s1 / step)), h = s1 / n;
    if (!keep) {
      const out = new Array(5);
      integrateInto(m, k0, a, b, s1, n, true, out);
      return out;
    }
    const h2 = 0.5 * h, h6 = h / 6;
    let x = 0, y = 0, psi = 0, k = k0, J = 0;
    const out = [[0, 0, 0, k0, 0]];
    for (let i = 0; i < n; i++) {
      let cp = Math.cos(psi), sp = Math.sin(psi);
      let ak = k < 0 ? -k : k;
      let tr = turnRateAt(m, ak);
      const f1x = cp, f1y = sp, f1p = k > 0 ? -tr : (k < 0 ? tr : 0), f1k = a * sp - b * cp, f1j = costAt(m, ak);

      const psi2 = psi + h2 * f1p, k2 = k + h2 * f1k;
      cp = Math.cos(psi2); sp = Math.sin(psi2);
      ak = k2 < 0 ? -k2 : k2;
      tr = turnRateAt(m, ak);
      const f2x = cp, f2y = sp, f2p = k2 > 0 ? -tr : (k2 < 0 ? tr : 0), f2k = a * sp - b * cp, f2j = costAt(m, ak);

      const psi3 = psi + h2 * f2p, k3 = k + h2 * f2k;
      cp = Math.cos(psi3); sp = Math.sin(psi3);
      ak = k3 < 0 ? -k3 : k3;
      tr = turnRateAt(m, ak);
      const f3x = cp, f3y = sp, f3p = k3 > 0 ? -tr : (k3 < 0 ? tr : 0), f3k = a * sp - b * cp, f3j = costAt(m, ak);

      const psi4 = psi + h * f3p, k4 = k + h * f3k;
      cp = Math.cos(psi4); sp = Math.sin(psi4);
      ak = k4 < 0 ? -k4 : k4;
      tr = turnRateAt(m, ak);
      const f4x = cp, f4y = sp, f4p = k4 > 0 ? -tr : (k4 < 0 ? tr : 0), f4k = a * sp - b * cp, f4j = costAt(m, ak);

      x += h6 * (f1x + 2 * f2x + 2 * f3x + f4x);
      y += h6 * (f1y + 2 * f2y + 2 * f3y + f4y);
      psi += h6 * (f1p + 2 * f2p + 2 * f3p + f4p);
      k += h6 * (f1k + 2 * f2k + 2 * f3k + f4k);
      J += h6 * (f1j + 2 * f2j + 2 * f3j + f4j);
      out.push([x, y, psi, k, J]);
    }
    return out;
  }

  // k >= 0 such that hmin(k) = h, for h <= 1.
  function inverse(m, h) {
    let lo = 0, hi = 2;
    while (hmin(m, hi) > h) hi *= 2;
    for (let i = 0; i < 40; i++) {
      const mid = (lo + hi) / 2;
      if (hmin(m, mid) > h) lo = mid; else hi = mid;
    }
    return (lo + hi) / 2;
  }

  // A table of extremals that is used to find starting guesses. It is indexed
  // by p3 (dense near 1, where the paths have long shallow parts), theta, and
  // the sense of the first turn. Uses exact reflection symmetry
  // (a, -b, -k0) -> (x, -y, -psi) to halve integration work.
  function family(m, sMax) {
    const step = 0.1, h2 = 0.5 * step, h6 = step / 6, len = Math.ceil(sMax / step), table = [];
    const levels = [0.05, 0.3, 0.6, 0.8, 0.9, 0.97, 0.99, 0.997, 0.999,
      1.0001, 1.0003, 1.001, 1.003, 1.01, 1.03, 1.1, 1.3, 1.6, 2, 2.8, 4, 6, 9, 13, 22, 40, 75];
    for (let li = 0; li < levels.length; li++) {
      const p3 = levels[li];
      for (let j = 0; j < 36; j++) {
        const theta = TAU * (j + 0.5) / 72, a = p3 * Math.cos(theta), b = p3 * Math.sin(theta);
        if (-a > 1) continue;
        const kInit = inverse(m, -a);
        for (let sgn = 1; sgn >= -1; sgn -= 2) {
          const k0 = sgn * kInit;
          const pts = new Float32Array(3 * len);
          const ptsM = new Float32Array(3 * len);
          let x = 0, y = 0, psi = 0, k = k0;
          for (let t = 0; t < len; t++) {
            let cp = Math.cos(psi), sp = Math.sin(psi);
            let ak = k < 0 ? -k : k;
            let tr = turnRateAt(m, ak);
            const f1x = cp, f1y = sp, f1p = k > 0 ? -tr : (k < 0 ? tr : 0), f1k = a * sp - b * cp;

            const psi2 = psi + h2 * f1p, k2 = k + h2 * f1k;
            cp = Math.cos(psi2); sp = Math.sin(psi2);
            ak = k2 < 0 ? -k2 : k2;
            tr = turnRateAt(m, ak);
            const f2x = cp, f2y = sp, f2p = k2 > 0 ? -tr : (k2 < 0 ? tr : 0), f2k = a * sp - b * cp;

            const psi3 = psi + h2 * f2p, k3 = k + h2 * f2k;
            cp = Math.cos(psi3); sp = Math.sin(psi3);
            ak = k3 < 0 ? -k3 : k3;
            tr = turnRateAt(m, ak);
            const f3x = cp, f3y = sp, f3p = k3 > 0 ? -tr : (k3 < 0 ? tr : 0), f3k = a * sp - b * cp;

            const psi4 = psi + step * f3p, k4 = k + step * f3k;
            cp = Math.cos(psi4); sp = Math.sin(psi4);
            ak = k4 < 0 ? -k4 : k4;
            tr = turnRateAt(m, ak);
            const f4x = cp, f4y = sp, f4p = k4 > 0 ? -tr : (k4 < 0 ? tr : 0), f4k = a * sp - b * cp;

            x += h6 * (f1x + 2 * f2x + 2 * f3x + f4x);
            y += h6 * (f1y + 2 * f2y + 2 * f3y + f4y);
            psi += h6 * (f1p + 2 * f2p + 2 * f3p + f4p);
            k += h6 * (f1k + 2 * f2k + 2 * f3k + f4k);
            const o = 3 * t;
            pts[o] = x; pts[o + 1] = y; pts[o + 2] = psi;
            ptsM[o] = x; ptsM[o + 1] = -y; ptsM[o + 2] = -psi;
          }
          table.push({ k0, b, pts });
          table.push({ k0: -k0, b: -b, pts: ptsM });
        }
      }
    }
    return { m, step, table };
  }

  // Solve 3x3 symmetric positive-definite linear system via Cramer/Gaussian elimination.
  function solve3(a00, a01, a02, a11, a12, a22, b0, b1, b2, out) {
    // Cholesky factorization for SPD JTJ + mu I
    if (a00 <= 1e-18) return false;
    const l00 = Math.sqrt(a00);
    const l10 = a01 / l00;
    const l20 = a02 / l00;
    const d11 = a11 - l10 * l10;
    if (d11 <= 1e-18) return false;
    const l11 = Math.sqrt(d11);
    const l21 = (a12 - l20 * l10) / l11;
    const d22 = a22 - l20 * l20 - l21 * l21;
    if (d22 <= 1e-18) return false;
    const l22 = Math.sqrt(d22);
    const y0 = b0 / l00;
    const y1 = (b1 - l10 * y0) / l11;
    const y2 = (b2 - l20 * y0 - l21 * y1) / l22;
    const x2 = y2 / l22;
    const x1 = (y1 - l21 * x2) / l11;
    const x0 = (y0 - l10 * x1 - l20 * x2) / l00;
    out[0] = x0; out[1] = x1; out[2] = x2;
    return true;
  }

  const _s0 = new Float64Array(5);
  const _s1 = new Float64Array(5);
  const _step3 = new Float64Array(3);

  // One stage of Levenberg-Marquardt on (k0, b, s1) at step size stepH.
  // Uses analytic endpoint derivative for d/ds1 and caches Jacobian across
  // rejected damping steps.
  function refineStage(m, z, goal, sMax, stepH, maxIter, tol, earlyAbort) {
    const gx = goal.x, gy = goal.y, gth = goal.th;
    let z0 = z[0], z1 = z[1], z2 = z[2];
    let a0 = -hmin(m, z0);
    let nSteps = Math.max(1, Math.ceil(z2 / stepH));
    integrateInto(m, z0, a0, z1, z2, nSteps, false, _s0);
    let r0 = _s0[0] - gx, r1 = _s0[1] - gy, r2 = wrap(_s0[2] - gth);
    let psiEnd = _s0[2], kEnd = _s0[3];
    let err = Math.hypot(r0, r1, r2);
    let mu = 1e-3;
    let needJac = true;
    let g00 = 0, g01 = 0, g02 = 0, g11 = 0, g12 = 0, g22 = 0, rhs0 = 0, rhs1 = 0, rhs2 = 0;

    for (let it = 0; it < maxIter && err > tol; it++) {
      if (earlyAbort && it === 12 && err > 0.25) break;
      if (needJac) {
        // Column 0: finite difference in k0
        const d0 = 1e-6 * Math.max(1, Math.abs(z0));
        const k0p = z0 + d0;
        integrateInto(m, k0p, -hmin(m, k0p), z1, z2, nSteps, false, _s1);
        const j00 = (_s1[0] - gx - r0) / d0;
        const j10 = (_s1[1] - gy - r1) / d0;
        const j20 = wrap(_s1[2] - gth - r2) / d0;

        // Column 1: finite difference in b (same a0)
        const d1 = 1e-6 * Math.max(1, Math.abs(z1));
        integrateInto(m, z0, a0, z1 + d1, z2, nSteps, false, _s1);
        const j01 = (_s1[0] - gx - r0) / d1;
        const j11 = (_s1[1] - gy - r1) / d1;
        const j21 = wrap(_s1[2] - gth - r2) / d1;

        // Column 2: exact analytic derivative wrt s1 at endpoint
        const j02 = Math.cos(psiEnd);
        const j12 = Math.sin(psiEnd);
        const akEnd = kEnd < 0 ? -kEnd : kEnd;
        const trEnd = turnRateAt(m, akEnd);
        const j22 = kEnd > 0 ? -trEnd : (kEnd < 0 ? trEnd : 0);

        g00 = j00 * j00 + j10 * j10 + j20 * j20;
        g01 = j00 * j01 + j10 * j11 + j20 * j21;
        g02 = j00 * j02 + j10 * j12 + j20 * j22;
        g11 = j01 * j01 + j11 * j11 + j21 * j21;
        g12 = j01 * j02 + j11 * j12 + j21 * j22;
        g22 = j02 * j02 + j12 * j12 + j22 * j22;

        rhs0 = -(j00 * r0 + j10 * r1 + j20 * r2);
        rhs1 = -(j01 * r0 + j11 * r1 + j21 * r2);
        rhs2 = -(j02 * r0 + j12 * r1 + j22 * r2);
        needJac = false;
      }

      if (!solve3(g00 + mu, g01, g02, g11 + mu, g12, g22 + mu, rhs0, rhs1, rhs2, _step3)) {
        mu *= 8;
        if (mu > 1e6) break;
        continue;
      }
      const lim0 = Math.max(2, 2 * Math.abs(z0));
      const lim1 = Math.max(2, 2 * Math.abs(z1));
      const lim2 = Math.max(1, 0.5 * z2);
      const u0 = z0 + Math.max(-lim0, Math.min(lim0, _step3[0]));
      const u1 = z1 + Math.max(-lim1, Math.min(lim1, _step3[1]));
      const u2 = Math.max(1e-5, Math.min(sMax, z2 + Math.max(-lim2, Math.min(lim2, _step3[2]))));
      const an = -hmin(m, u0);
      const nNew = Math.max(1, Math.ceil(u2 / stepH));
      integrateInto(m, u0, an, u1, u2, nNew, false, _s1);
      const rn0 = _s1[0] - gx, rn1 = _s1[1] - gy, rn2 = wrap(_s1[2] - gth);
      const errN = Math.hypot(rn0, rn1, rn2);
      if (errN < err) {
        z0 = u0; z1 = u1; z2 = u2; a0 = an; nSteps = nNew;
        r0 = rn0; r1 = rn1; r2 = rn2; err = errN;
        psiEnd = _s1[2]; kEnd = _s1[3];
        mu = Math.max(1e-9, mu / 4);
        needJac = true;
      } else {
        mu *= 8;
        if (mu > 1e6) break;
      }
    }
    z[0] = z0; z[1] = z1; z[2] = z2;
    return err;
  }

  // Coarse-to-fine Levenberg-Marquardt iteration on (k0, b, s1).
  function refine(m, zInit, goal, sMax) {
    const z = [zInit[0], zInit[1], zInit[2]];
    let err = refineStage(m, z, goal, sMax, 0.06, 24, 1.5e-3, true);
    if (err < 0.06) {
      err = refineStage(m, z, goal, sMax, 0.02, 24, 1e-6, false);
    }
    return { z, error: err };
  }

  function shoot(fam, goal, maxJ) {
    const { m, step, table } = fam;
    const gx = goal.x, gy = goal.y, gth = goal.th;
    const seeds = [];
    for (let ti = 0; ti < table.length; ti++) {
      const e = table[ti], p = e.pts, n = p.length / 3;
      let prev = Infinity, cur = Infinity;
      for (let i = 0; i < n; i++) {
        const t = 3 * i;
        const dx = p[t] - gx, dy = p[t + 1] - gy;
        const d = dx * dx + dy * dy;
        const nxt = d < 1 ? d + 2 * (1 - Math.cos(p[t + 2] - gth)) : Infinity;
        if (i >= 1 && cur < 1 && cur <= prev && cur < nxt) {
          seeds.push({ d: cur, z: [e.k0, e.b, i * step] });
        }
        prev = cur; cur = nxt;
      }
      if (cur < 1 && cur <= prev) seeds.push({ d: cur, z: [e.k0, e.b, n * step] });
    }
    // shortest of the near misses first, plus looping passes (s1 > 1) so
    // close-in goals are not crowded out by initial samples near the origin
    const sortedByMiss = [...seeds].sort((p, q) => p.d - q.d);
    const byMiss = sortedByMiss.slice(0, 45);
    const byLength = seeds.filter((c) => c.d < 0.25).sort((p, q) => p.z[2] - q.z[2]).slice(0, 30);
    const byLoop = seeds.filter((c) => c.z[2] > 1.0 && c.d < 0.5).sort((p, q) => p.d - q.d).slice(0, 30);
    const found = [], sMax = step * table[0].pts.length / 3;
    // the nearest misses of each range of path lengths, so that a short path is
    // not crowded out by the many near misses of long ones
    const bins = {}, byBin = [];
    for (let i = 0; i < sortedByMiss.length; i++) {
      const c = sortedByMiss[i];
      const key = Math.floor(c.z[2] / 0.5);
      bins[key] = (bins[key] || 0) + 1;
      if (bins[key] <= 8) byBin.push(c);
    }
    byBin.sort((p, q) => p.z[2] - q.z[2]);
    // Direct CSC-heading seeds near p3 = 1 for far goals whose optimal turn-straight-turn
    // extremal lies in the narrow p3 ~ 1 layer between table grid angles.
    const extra = [];
    if (typeof DubinsCore !== 'undefined') {
      const dist = Math.hypot(gx, gy);
      const nMid = Math.min(m.nmax, Math.sqrt(1 + m.klim * m.klim) * 1.1);
      const rMid = 1 / turnRate({ n: nMid, v: Math.sqrt(nMid / m.p2) });
      const base = Math.atan2(gy, gx);
      const cands = DubinsCore.candidates(mod(-base), mod(gth - base), dist / rMid);
      for (const w of ['LSL', 'RSR', 'LSR', 'RSL']) {
        const tpq = cands[w];
        if (!tpq) continue;
        const d1 = w[0] === 'L' ? 1 : -1, d2 = w[2] === 'L' ? 1 : -1;
        const chi = mod(d1 * tpq[0]);
        const sEst = Math.min(sMax, (tpq[0] + tpq[1] + tpq[2]) * rMid);
        if (d1 === d2) {
          for (const dp of [3e-4, 3e-3, 2e-2]) {
            const p3 = 1 - dp;
            const a = -p3 * Math.cos(chi), b = -p3 * Math.sin(chi);
            if (-a > 1) continue;
            extra.push({ d: 0, z: [-d1 * inverse(m, -a), b, sEst], extra: true });
          }
        } else {
          // Inflectional (LSR/RSL): k crosses 0 at psi = chi with hmin(0) = 1 and k'(chi) = d1 * slope
          for (const sl of [1e-3, 1e-2, 5e-2, 0.2]) {
            const a = -Math.cos(chi) + d1 * sl * Math.sin(chi);
            const b = -Math.sin(chi) - d1 * sl * Math.cos(chi);
            if (-a > 1) continue;
            extra.push({ d: 0, z: [-d1 * inverse(m, -a), b, sEst], extra: true });
          }
        }
      }
    }

    let bestJ = typeof maxJ === 'number' ? maxJ : Infinity;
    const seenObj = new Set();
    const tried = [];
    const endBuf = new Float64Array(5);
    const allSeeds = [...extra, ...byBin, ...byMiss, ...byLength, ...byLoop];

    for (let si = 0; si < allSeeds.length; si++) {
      const c = allSeeds[si];
      if (seenObj.has(c)) continue;
      seenObj.add(c);
      const cz = c.z;
      if (cz[2] > 1.25 * bestJ + 0.5) continue;
      if (!c.extra) {
        let dup = false;
        const tk0 = cz[0], tb = cz[1], ts = cz[2];
        const tolK = 0.05 * (1 + Math.abs(tk0)), tolB = 0.05 * (1 + Math.abs(tb));
        for (let j = 0; j < tried.length; j++) {
          const t = tried[j];
          if (Math.abs(ts - t[2]) < 0.25 && Math.abs(tk0 - t[0]) < tolK && Math.abs(tb - t[1]) < tolB) {
            dup = true;
            break;
          }
        }
        if (dup) continue;
        tried.push(cz);
      }
      const sol = refine(m, cz, goal, sMax);
      if (sol.error > 5e-4) continue;
      const sz = sol.z;
      integrateInto(m, sz[0], -hmin(m, sz[0]), sz[1], sz[2], Math.max(1, Math.ceil(sz[2] / 0.02)), true, endBuf);
      const J = endBuf[4];
      if (J < bestJ) bestJ = J;
      found.push({ type: 'extremal', k0: sz[0], b: sz[1], length: sz[2], loss: J / m.ld, error: sol.error });
    }
    return found;
  }

  // Limit p3 = 1: a turn, a straight segment at the best-glide speed, and a
  // turn. Along a turn, H = 0 gives hmin(k) = cos(delta), where delta is the
  // heading change that remains before the straight segment.
  function turnControls(m, delta) {
    const c = Math.cos(delta), p2 = m.p2;
    if (c >= Math.sqrt(1 - m.klim * m.klim)) return { n: Math.sqrt(2 - c * c), v: Math.sqrt(c) };
    // stall boundary, Eq. (48): n^3 - 2 n + 2 p2 c / (1 + p2^2) = 0
    const q = 2 * p2 * c / (1 + m.p2sq);
    let n = m.nmax;
    if (m.nmax * m.nmaxSq - 2 * m.nmax + q > 0) {
      for (let i = 0; i < 30; i++) {
        const d = (n * n * n - 2 * n + q) / (3 * n * n - 2);
        n -= d;
        if (Math.abs(d) < 1e-12) break;
      }
    }
    return { n, v: Math.sqrt(n / p2) };
  }

  // Turn of angle delta0 toward heading 0, run in the direction dir until
  // EPS radians remain. Returns points from the far end, in the frame where
  // the straight segment has heading 0: [x, y, psi, s, J, n, v].
  function turnArc(m, delta0, dir, fine) {
    const pts = [];
    let x = 0, y = 0, s = 0, J = 0, delta = delta0;
    const put = () => {
      const c = turnControls(m, Math.max(delta, EPS));
      pts.push([x, y, -dir * delta, s, J, c.n, c.v]);
    };
    put();
    const big = fine ? 0.02 : 0.05, ratio = fine ? 0.03 : 0.08;
    while (delta > EPS) {
      const d = Math.min(delta - EPS, big, ratio * delta);
      const mid = delta - d / 2, c = turnControls(m, mid), ds = d / turnRate(c);
      x += ds * Math.cos(-dir * mid); y += ds * Math.sin(-dir * mid);
      s += ds; J += ds * cost(c); delta -= d;
      put();
    }
    return pts;
  }

  // chi is the heading of the straight segment.
  function cscParts(m, goal, chi, d1, d2, fine) {
    const A = turnArc(m, mod(d1 * chi), d1, fine);
    // the second turn is the first kind traversed from its near end
    const B = turnArc(m, mod(d2 * (goal.th - chi)), -d2, fine);
    const a = A[A.length - 1], b = B[B.length - 1];
    const c = Math.cos(chi), s = Math.sin(chi);
    const ex = c * (a[0] + b[0]) - s * (a[1] + b[1]), ey = s * (a[0] + b[0]) + c * (a[1] + b[1]);
    const rx = goal.x - ex, ry = goal.y - ey;
    return { A, B, L: c * rx + s * ry, miss: c * ry - s * rx };
  }

  function csc(m, goal) {
    const found = [], N = 72;
    for (const d1 of [1, -1]) {
      for (const d2 of [1, -1]) {
        let prev = cscParts(m, goal, 1e-6, d1, d2), pc = 1e-6;
        for (let i = 1; i <= N; i++) {
          const chi = i === N ? TAU - 1e-6 : i * TAU / N;
          const cur = cscParts(m, goal, chi, d1, d2);
          if (prev.miss * cur.miss <= 0 && Math.max(prev.L, cur.L) > 0) {
            let lo = pc, hi = chi;
            let mlo = cscParts(m, goal, lo, d1, d2, true).miss;
            let mhi = cscParts(m, goal, hi, d1, d2, true).miss;
            if (mlo * mhi <= 0) {
              for (let it = 0; it < 40; it++) {
                const mid = (lo + hi) / 2, r = cscParts(m, goal, mid, d1, d2, true);
                if (r.miss * mlo <= 0) hi = mid; else { lo = mid; mlo = r.miss; }
              }
              const mid = (lo + hi) / 2;
              const sol = cscParts(m, goal, mid, d1, d2, true);
              if (Math.abs(sol.miss) < 1e-4 && sol.L >= 0) {
                const a = sol.A[sol.A.length - 1], b = sol.B[sol.B.length - 1];
                found.push({ type: 'turn-straight-turn', chi: mid, d1, d2, L: sol.L,
                  length: a[3] + sol.L + b[3], loss: (a[4] + sol.L + b[4]) / m.ld, error: Math.abs(sol.miss) });
              }
            }
          }
          prev = cur; pc = chi;
        }
      }
    }
    return found;
  }

  // Least altitude loss over both families. Returns null if nothing is found.
  function plan(fam, goal) {
    if (Math.hypot(goal.x, goal.y) < 1e-9 && Math.abs(wrap(goal.th)) < 1e-9) {
      return { type: 'extremal', k0: 0, b: 0, length: 0, loss: 0, error: 0 };
    }
    const cscFound = csc(fam.m, goal);
    let maxJ = Infinity;
    for (let i = 0; i < cscFound.length; i++) {
      const J = cscFound[i].loss * fam.m.ld;
      if (J < maxJ) maxJ = J;
    }
    const all = [...shoot(fam, goal, maxJ), ...cscFound];
    all.sort((p, q) => p.loss - q.loss);
    return all[0] || null;
  }

  // Samples {x, y, th, s, J, n, v} of a solution.
  function sample(m, sol, goal) {
    const make = (x, y, th, s, J, n, v) => ({ x, y, th, s, J: J / m.ld, n, v });
    if (sol.type === 'extremal') {
      if (sol.length <= 1e-12) {
        return [make(0, 0, 0, 0, 0, 1, 1), make(0, 0, 0, 0, 0, 1, 1)];
      }
      return extremal(m, sol.k0, sol.b, sol.length, 0.02, true).map((u, i, all) => {
        const c = controls(m, Math.abs(u[3]));
        return make(u[0], u[1], u[2], sol.length * i / (all.length - 1), u[4], c.n, c.v);
      });
    }
    const p = cscParts(m, goal, sol.chi, sol.d1, sol.d2, true);
    const c = Math.cos(sol.chi), s = Math.sin(sol.chi);
    const turn = (u) => ({ x: c * u[0] - s * u[1], y: s * u[0] + c * u[1] });
    const out = p.A.map((u) => { const r = turn(u); return make(r.x, r.y, sol.chi + u[2], u[3], u[4], u[5], u[6]); });
    const a = out[out.length - 1], J1 = p.A[p.A.length - 1][4];
    const n = Math.max(2, Math.ceil(sol.L / 0.05));
    for (let i = 1; i <= n; i++) {
      const d = sol.L * i / n;
      out.push(make(a.x + d * c, a.y + d * s, sol.chi, a.s + d, J1 + d, 1, 1));
    }
    const b = out[out.length - 1], end = p.B[p.B.length - 1];
    for (let i = p.B.length - 1; i >= 0; i--) {
      const u = p.B[i], r = turn([end[0] - u[0], end[1] - u[1]]);
      out.push(make(b.x + r.x, b.y + r.y, sol.chi + u[2], b.s + end[3] - u[3], J1 + sol.L + end[4] - u[4], u[5], u[6]));
    }
    return out;
  }

  // Comparison: Dubins paths flown at one load factor n on the stall boundary
  // in the turns and at the best-glide speed on the straight segment.
  function dubins(m, goal) {
    let best = null;
    const nlim = Math.sqrt(1 + m.klim * m.klim);
    for (let i = 0; i <= 40; i++) {
      const n = nlim + (m.nmax - nlim) * i / 40, c = { n, v: Math.sqrt(n / m.p2) };
      const radius = 1 / turnRate(c), f = cost(c);
      const d = Math.hypot(goal.x, goal.y) / radius, base = Math.atan2(goal.y, goal.x);
      const words = DubinsCore.candidates(mod(-base), mod(goal.th - base), d);
      for (const [word, tpq] of Object.entries(words)) {
        let loss = 0;
        [...word].forEach((w, j) => { loss += radius * tpq[j] * (w === 'S' ? 1 : f); });
        loss /= m.ld;
        if (!best || loss < best.loss) best = { loss, word, tpq, radius, n };
      }
    }
    return best;
  }

  return { model, controls, hmin, extremal, family, shoot, csc, plan, sample, dubins };
})();

if (typeof module !== 'undefined') module.exports = GliderEnergy;
