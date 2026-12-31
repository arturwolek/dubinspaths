// 3D paths for a vehicle with separate pitch and yaw rate limits, following
// Kumar, Darbha, Manyam, and Casbeer (IEEE Trans. Robotics 2026,
// arXiv:2509.24143). A path joins a sphere tangent to the start to a sphere
// tangent to the goal through a cylinder, a cross-tangent plane, or a third
// sphere. By default, each family is seeded on a fine grid augmented with
// free-final-heading spherical tangents and refined continuously over its
// parameters; passing { n: 15, m: 15, refine: false } reproduces the paper's
// fixed-grid discretization (Table I). Written for dubinspaths.com; requires
// dubins-core.js and dubins-sphere.js.

(function () {
  const root = typeof window !== 'undefined' ? window : globalThis;
  const Planar = typeof DubinsCore !== 'undefined' ? DubinsCore : root.DubinsCore;
  const Sphere = root.DubinsSphere;
  const PI = Math.PI, TWO_PI = 2 * PI;

  const add = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
  const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
  const mul = (a, s) => [a[0] * s, a[1] * s, a[2] * s];
  const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
  const norm = a => Math.hypot(a[0], a[1], a[2]);
  const unit = a => mul(a, 1 / norm(a));
  const comb = (a, s, b, t) => [a[0] * s + b[0] * t, a[1] * s + b[1] * t, a[2] * s + b[2] * t];
  const wrap = a => {
    a = ((a % TWO_PI) + TWO_PI) % TWO_PI;
    return a > TWO_PI - 1e-11 ? 0 : a;
  };

  // Position and frame from heading, pitch, and roll (radians). T is forward,
  // Y is to the left, and U = T x Y.
  function config(x, y, z, heading, pitch, roll) {
    const T = [Math.cos(heading) * Math.cos(pitch), Math.sin(heading) * Math.cos(pitch), Math.sin(pitch)];
    const Y0 = [-Math.sin(heading), Math.cos(heading), 0];
    const Y = comb(Y0, Math.cos(roll), cross(T, Y0), Math.sin(roll));
    return { p: [x, y, z], T, Y, U: cross(T, Y) };
  }

  // The four sphere types. kind 'p' is a pitch sphere (centre along U) and
  // kind 'y' is a yaw sphere (centre along Y).
  const TYPES = [
    { name: 'inner', kind: 'p', sign: 1 }, { name: 'outer', kind: 'p', sign: -1 },
    { name: 'left', kind: 'y', sign: 1 }, { name: 'right', kind: 'y', sign: -1 }];
  const OPPOSITE = [1, 0, 3, 2];

  const radius = (type, lim) => type.kind === 'p' ? lim.Rp : lim.Ry;   // sphere radius
  const turn = (type, lim) => type.kind === 'p' ? lim.Ry : lim.Rp;     // the other limit
  const rhat = (type, lim) => turn(type, lim) / Math.hypot(lim.Rp, lim.Ry);
  const centre = (cfg, type, lim) => comb(cfg.p, 1, type.kind === 'p' ? cfg.U : cfg.Y, type.sign * radius(type, lim));

  // ---------- Fast zero-allocation planar Dubins length ----------
  function planarLen(dx, dy, th0, th1, r) {
    const D = Math.hypot(dx, dy) / r;
    if (D < 1e-11) {
      const da = wrap(th1 - th0);
      if (da < 1e-11 || TWO_PI - da < 1e-11) return 0;
    }
    const phi = Math.atan2(dy, dx);
    const a = wrap(th0 - phi), b = wrap(th1 - phi);
    const ca = Math.cos(a), sa = Math.sin(a), cb = Math.cos(b), sb = Math.sin(b);
    const cab = Math.cos(a - b);
    let best = Infinity;
    {
      const p2 = 2 + D * D - 2 * cab + 2 * D * (sa - sb);
      if (p2 >= -1e-12) {
        const p = Math.sqrt(Math.max(0, p2)), t1 = Math.atan2(cb - ca, D + sa - sb);
        const L = wrap(t1 - a) + p + wrap(b - t1); if (L < best) best = L;
      }
    }
    {
      const p2 = 2 + D * D - 2 * cab + 2 * D * (sb - sa);
      if (p2 >= -1e-12) {
        const p = Math.sqrt(Math.max(0, p2)), t1 = Math.atan2(ca - cb, D - sa + sb);
        const L = wrap(a - t1) + p + wrap(t1 - b); if (L < best) best = L;
      }
    }
    {
      const p2 = -2 + D * D + 2 * cab + 2 * D * (sa + sb);
      if (p2 >= -1e-12) {
        const p = Math.sqrt(Math.max(0, p2));
        const t2 = Math.atan2(-ca - cb, D + sa + sb) - Math.atan2(-2, p);
        const L = wrap(t2 - a) + p + wrap(t2 - b); if (L < best) best = L;
      }
    }
    {
      const p2 = -2 + D * D + 2 * cab - 2 * D * (sa + sb);
      if (p2 >= -1e-12) {
        const p = Math.sqrt(Math.max(0, p2));
        const t2 = Math.atan2(ca + cb, D - sa - sb) - Math.atan2(2, p);
        const L = wrap(a - t2) + p + wrap(b - t2); if (L < best) best = L;
      }
    }
    {
      const tmp = (6 - D * D + 2 * cab + 2 * D * (sa - sb)) / 8;
      if (Math.abs(tmp) <= 1 + 1e-12) {
        const p = wrap(TWO_PI - Math.acos(Math.max(-1, Math.min(1, tmp))));
        const t1 = Math.atan2(ca - cb, D - sa + sb);
        const t = wrap(a - t1 + p / 2), q = wrap(a - b - t + p);
        const L = t + p + q; if (L < best) best = L;
      }
    }
    {
      const tmp = (6 - D * D + 2 * cab + 2 * D * (sb - sa)) / 8;
      if (Math.abs(tmp) <= 1 + 1e-12) {
        const p = wrap(TWO_PI - Math.acos(Math.max(-1, Math.min(1, tmp))));
        const t1 = Math.atan2(ca - cb, D + sa - sb);
        const t = wrap(-a - t1 + p / 2), q = wrap(wrap(b) - a - t + p);
        const L = t + p + q; if (L < best) best = L;
      }
    }
    return best * r;
  }

  // ---------- Fast exact spherical Dubins (flat 9-element SO(3)) ----------
  // Exact match to DubinsSphere.candidates for r <= sqrt(3)/2, using closed-form
  // quadratic (CCCC) and cubic (CCCCC) equations in cos(theta) plus lower-bound pruning.
  const _M1 = new Float64Array(9), _M2 = new Float64Array(9), _M3 = new Float64Array(9);
  const _T1 = new Float64Array(9), _T2 = new Float64Array(9), _Rf = new Float64Array(9);
  const WORDS3_SPEC = [
    ['LGL', 1, 0, 1], ['RGR', -1, 0, -1], ['LGR', 1, 0, -1],
    ['RGL', -1, 0, 1], ['LRL', 1, -1, 1], ['RLR', -1, 1, -1]
  ];
  const WORDS4_SPEC = [['LRLR', 1, -1, 1, -1], ['RLRL', -1, 1, -1, 1]];
  const WORDS5_SPEC = [['LRLRL', 1, -1, 1, -1, 1], ['RLRLR', -1, 1, -1, 1, -1]];

  function rotFlat(ax, az, phi, out) {
    const c = Math.cos(phi), s = Math.sin(phi), k = 1 - c;
    out[0] = c + k * ax * ax; out[1] = -s * az; out[2] = k * ax * az;
    out[3] = s * az; out[4] = c; out[5] = -s * ax;
    out[6] = k * ax * az; out[7] = s * ax; out[8] = c + k * az * az;
  }
  function mulFlat(A, B, out) {
    out[0] = A[0]*B[0]+A[1]*B[3]+A[2]*B[6]; out[1] = A[0]*B[1]+A[1]*B[4]+A[2]*B[7]; out[2] = A[0]*B[2]+A[1]*B[5]+A[2]*B[8];
    out[3] = A[3]*B[0]+A[4]*B[3]+A[5]*B[6]; out[4] = A[3]*B[1]+A[4]*B[4]+A[5]*B[7]; out[5] = A[3]*B[2]+A[4]*B[5]+A[5]*B[8];
    out[6] = A[6]*B[0]+A[7]*B[3]+A[8]*B[6]; out[7] = A[6]*B[1]+A[7]*B[4]+A[8]*B[7]; out[8] = A[6]*B[2]+A[7]*B[5]+A[8]*B[8];
  }
  function angleAround(ax, az, vx, vy, vz, wx, wy, wz) {
    const av = ax * vx + az * vz, aw = ax * wx + az * wz;
    const vpx = vx - av * ax, vpz = vz - av * az;
    const wpx = wx - aw * ax, wpz = wz - aw * az;
    if (vpx * vpx + vy * vy + vpz * vpz < 1e-18) return 0;
    const cx = vy * wpz - vpz * wy, cy = vpz * wpx - vpx * wpz, cz = vpx * wy - vy * wpx;
    return wrap(Math.atan2(ax * cx + az * cz, vpx * wpx + vy * wy + vpz * wpz));
  }

  function makeFrameFlat(c, p, T) {
    const dx = p[0] - c[0], dy = p[1] - c[1], dz = p[2] - c[2];
    const inv = 1 / Math.hypot(dx, dy, dz);
    const x0 = dx * inv, x1 = dy * inv, x2 = dz * inv;
    const n0 = x1 * T[2] - x2 * T[1], n1 = x2 * T[0] - x0 * T[2], n2 = x0 * T[1] - x1 * T[0];
    return [x0, T[0], n0, x1, T[1], n1, x2, T[2], n2];
  }

  function sphereSolveRf(Rf, r, wantDetail) {
    const cr = Math.sqrt(1 - r * r);
    let bestCost = Infinity, bestWord = null, bestAngles = null;

    for (let wi = 0; wi < 6; wi++) {
      const sp = WORDS3_SPEC[wi], w0 = sp[1], w1 = sp[2], w2 = sp[3];
      const a1x = w0 * cr, a1z = r;
      const a2x = w1 === 0 ? 0 : w1 * cr, a2z = w1 === 0 ? 1 : r;
      const a3x = w2 * cr, a3z = r;
      const wx = Rf[0] * a3x + Rf[2] * a3z, wy = Rf[3] * a3x + Rf[5] * a3z, wz = Rf[6] * a3x + Rf[8] * a3z;
      const a1w = a1x * wx + a1z * wz;
      let cm;
      if (w1 === 0) cm = (a1w - a1z * a3z) / (a1x * a3x);
      else { const c12 = a1x * a2x + a1z * a2z; cm = (a1w - c12 * c12) / (1 - c12 * c12); }
      if (Math.abs(cm) > 1 + 1e-9) continue;
      const phi = Math.acos(Math.max(-1, Math.min(1, cm)));
      for (let br = 0; br < 2; br++) {
        const mid = wrap(br === 0 ? phi : -phi);
        const cMid = mid * (w1 === 0 ? 1 : r);
        if (cMid >= bestCost) continue;
        rotFlat(a2x, a2z, mid, _M2);
        const vx = _M2[0] * a3x + _M2[2] * a3z, vy = _M2[3] * a3x + _M2[5] * a3z, vz = _M2[6] * a3x + _M2[8] * a3z;
        const first = angleAround(a1x, a1z, vx, vy, vz, wx, wy, wz);
        const cost0 = first * r + cMid;
        if (cost0 >= bestCost) continue;
        rotFlat(a1x, a1z, first, _M1);
        mulFlat(_M1, _M2, _T1);
        const r1 = Rf[1], r4 = Rf[4], r7 = Rf[7];
        const qx = _T1[0] * r1 + _T1[3] * r4 + _T1[6] * r7;
        const qy = _T1[1] * r1 + _T1[4] * r4 + _T1[7] * r7;
        const qz = _T1[2] * r1 + _T1[5] * r4 + _T1[8] * r7;
        const last = wrap(Math.atan2(a3x * qz - a3z * qx, qy));
        const cost = cost0 + last * r;
        if (cost >= bestCost) continue;
        rotFlat(a3x, a3z, last, _M3);
        mulFlat(_T1, _M3, _T2);
        let err = 0;
        for (let k = 0; k < 9; k++) { const d = Math.abs(_T2[k] - Rf[k]); if (d > err) err = d; }
        if (err < 1e-6) {
          bestCost = cost;
          if (wantDetail) { bestWord = sp[0]; bestAngles = [first, mid, last]; }
        }
      }
    }

    if (r > 0.5 + 1e-9 && bestCost > TWO_PI * r - 1e-6) {
      const p = 2 * r * r - 1, u = 1 - p * p;
      const checkTurn = (sp, n, t) => {
        const ax = sp[1] * cr, ex = sp[n] * cr;
        const wx = Rf[0] * ex + Rf[2] * r, wy = Rf[3] * ex + Rf[5] * r, wz = Rf[6] * ex + Rf[8] * r;
        rotFlat(sp[2] * cr, r, t, _M2);
        for (let i = 3; i <= n - 1; i++) {
          rotFlat(sp[i] * cr, r, t, _M3);
          mulFlat(_M2, _M3, _T1);
          for (let k = 0; k < 9; k++) _M2[k] = _T1[k];
        }
        const vx = _M2[0] * ex + _M2[2] * r, vy = _M2[3] * ex + _M2[5] * r, vz = _M2[6] * ex + _M2[8] * r;
        const first = angleAround(ax, r, vx, vy, vz, wx, wy, wz);
        const cost0 = (first + (n - 2) * t) * r;
        if (cost0 >= bestCost) return;
        rotFlat(ax, r, first, _M1);
        mulFlat(_M1, _M2, _T1);
        const r1 = Rf[1], r4 = Rf[4], r7 = Rf[7];
        const qx = _T1[0] * r1 + _T1[3] * r4 + _T1[6] * r7;
        const qy = _T1[1] * r1 + _T1[4] * r4 + _T1[7] * r7;
        const qz = _T1[2] * r1 + _T1[5] * r4 + _T1[8] * r7;
        const last = wrap(Math.atan2(ex * qz - r * qx, qy));
        const cost = cost0 + last * r;
        if (cost >= bestCost) return;
        rotFlat(ex, r, last, _M3);
        mulFlat(_T1, _M3, _T2);
        let err = 0;
        for (let k = 0; k < 9; k++) { const d = Math.abs(_T2[k] - Rf[k]); if (d > err) err = d; }
        if (err < 1e-6) {
          bestCost = cost;
          if (wantDetail) {
            bestWord = sp[0];
            bestAngles = n === 4 ? [first, t, t, last] : [first, t, t, t, last];
          }
        }
      };

      const A4 = (p - 1) * (p + 1) * (p + 1), B4 = 2 * p * u, C4 = u + p * p * p;
      for (let wi = 0; wi < 2; wi++) {
        const sp = WORDS4_SPEC[wi], ax = sp[1] * cr, ex = sp[4] * cr;
        const wx = Rf[0] * ex + Rf[2] * r, wz = Rf[6] * ex + Rf[8] * r;
        const tgt = ax * wx + r * wz;
        const disc = B4 * B4 - 4 * A4 * (C4 - tgt);
        if (disc >= -1e-12 && Math.abs(A4) > 1e-14) {
          const sd = Math.sqrt(Math.max(0, disc));
          for (let sgn = -1; sgn <= 1; sgn += 2) {
            const x = (-B4 + sgn * sd) / (2 * A4);
            if (x >= -1 - 1e-9 && x <= 1 + 1e-9) checkTurn(sp, 4, TWO_PI - Math.acos(Math.max(-1, Math.min(1, x))));
          }
        }
      }

      if (r > Math.SQRT1_2 + 1e-9 && bestCost > 3 * PI * r - 1e-6) {
        const d3 = (1 - p) * Math.pow(1 + p, 3);
        const d2 = u * (1 - 2 * p - 3 * p * p);
        const d1 = u * (3 * p * p - 2 * p - 1);
        const d0 = p * p * p * p + 2 * p * u;
        for (let wi = 0; wi < 2; wi++) {
          const sp = WORDS5_SPEC[wi], ax = sp[1] * cr, ex = sp[5] * cr;
          const wx = Rf[0] * ex + Rf[2] * r, wz = Rf[6] * ex + Rf[8] * r;
          const tgt = ax * wx + r * wz;
          const a = d2 / d3, b = d1 / d3, c = (d0 - tgt) / d3;
          const P3 = b - a * a / 3, Q3 = (2 * a * a * a) / 27 - (a * b) / 3 + c;
          const disc = Q3 * Q3 / 4 + P3 * P3 * P3 / 27;
          if (disc > 1e-13) {
            const sd = Math.sqrt(disc);
            const x = Math.cbrt(-Q3 / 2 + sd) + Math.cbrt(-Q3 / 2 - sd) - a / 3;
            if (x >= -1 - 1e-8 && x <= 1 + 1e-8) checkTurn(sp, 5, TWO_PI - Math.acos(Math.max(-1, Math.min(1, x))));
          } else {
            const rho = Math.sqrt(Math.max(0, -P3 * P3 * P3 / 27));
            const th = rho > 1e-15 ? Math.acos(Math.max(-1, Math.min(1, -Q3 / (2 * rho)))) : 0;
            const m = 2 * Math.cbrt(rho);
            for (let k = 0; k < 3; k++) {
              const x = m * Math.cos((th + TWO_PI * k) / 3) - a / 3;
              if (x >= -1 - 1e-8 && x <= 1 + 1e-8) checkTurn(sp, 5, TWO_PI - Math.acos(Math.max(-1, Math.min(1, x))));
            }
          }
        }
      }
    }
    return wantDetail ? (bestWord ? { cost: bestCost, word: bestWord, angles: bestAngles } : null) : bestCost;
  }

  function sphereCost(R0, R1, R, r) {
    _Rf[0] = R0[0]*R1[0]+R0[3]*R1[3]+R0[6]*R1[6]; _Rf[1] = R0[0]*R1[1]+R0[3]*R1[4]+R0[6]*R1[7]; _Rf[2] = R0[0]*R1[2]+R0[3]*R1[5]+R0[6]*R1[8];
    _Rf[3] = R0[1]*R1[0]+R0[4]*R1[3]+R0[7]*R1[6]; _Rf[4] = R0[1]*R1[1]+R0[4]*R1[4]+R0[7]*R1[7]; _Rf[5] = R0[1]*R1[2]+R0[4]*R1[5]+R0[7]*R1[8];
    _Rf[6] = R0[2]*R1[0]+R0[5]*R1[3]+R0[8]*R1[6]; _Rf[7] = R0[2]*R1[1]+R0[5]*R1[4]+R0[8]*R1[7]; _Rf[8] = R0[2]*R1[2]+R0[5]*R1[5]+R0[8]*R1[8];
    const c = sphereSolveRf(_Rf, r, false);
    return c < Infinity ? c * R : Infinity;
  }

  // Shortest path object on a sphere of centre c between two positions and tangents.
  function onSphere(c, type, lim, p0, T0, p1, T1) {
    const R = radius(type, lim), r = rhat(type, lim);
    const F0 = makeFrameFlat(c, p0, T0), F1 = makeFrameFlat(c, p1, T1);
    _Rf[0] = F0[0]*F1[0]+F0[3]*F1[3]+F0[6]*F1[6]; _Rf[1] = F0[0]*F1[1]+F0[3]*F1[4]+F0[6]*F1[7]; _Rf[2] = F0[0]*F1[2]+F0[3]*F1[5]+F0[6]*F1[8];
    _Rf[3] = F0[1]*F1[0]+F0[4]*F1[3]+F0[7]*F1[6]; _Rf[4] = F0[1]*F1[1]+F0[4]*F1[4]+F0[7]*F1[7]; _Rf[5] = F0[1]*F1[2]+F0[4]*F1[5]+F0[7]*F1[8];
    _Rf[6] = F0[2]*F1[0]+F0[5]*F1[3]+F0[8]*F1[6]; _Rf[7] = F0[2]*F1[1]+F0[5]*F1[4]+F0[8]*F1[7]; _Rf[8] = F0[2]*F1[2]+F0[5]*F1[5]+F0[8]*F1[8];
    const best = sphereSolveRf(_Rf, r, true);
    if (!best) return null;
    const R0 = [[F0[0], F0[1], F0[2]], [F0[3], F0[4], F0[5]], [F0[6], F0[7], F0[8]]];
    return { length: best.cost * R, word: best.word, angles: best.angles, R0, c, R, r, type };
  }

  // Optimal free-final-heading arrival tangents on the unit sphere (LG, RG, LR, RL).
  function freeTangents(R0, Xf, r) {
    const xf0 = R0[0]*Xf[0]+R0[3]*Xf[1]+R0[6]*Xf[2];
    const xf1 = R0[1]*Xf[0]+R0[4]*Xf[1]+R0[7]*Xf[2];
    const xf2 = R0[2]*Xf[0]+R0[5]*Xf[1]+R0[8]*Xf[2];
    const cr = Math.sqrt(1 - r * r), out = [];
    for (let wi = 0; wi < 4; wi++) {
      const s1 = wi % 2 === 0 ? 1 : -1, isG = wi < 2;
      const a1x = s1 * cr, d = (a1x * xf0 + r * xf2) / (s1 * cr);
      const c2 = isG ? d : (d - (1 - 2 * r * r)) / (2 * r * r);
      if (Math.abs(c2) > 1 + 1e-9) continue;
      const phi = Math.acos(Math.max(-1, Math.min(1, c2)));
      const p2 = wrap(isG ? phi : -phi);
      if (!isG && p2 > 1e-9 && p2 <= PI + 1e-9) continue;
      rotFlat(isG ? 0 : -s1 * cr, isG ? 1 : r, p2, _M2);
      const p1 = angleAround(a1x, r, _M2[0], _M2[3], _M2[6], xf0, xf1, xf2);
      rotFlat(a1x, r, p1, _M1);
      mulFlat(_M1, _M2, _T1);
      if (Math.hypot(_T1[0] - xf0, _T1[3] - xf1, _T1[6] - xf2) < 1e-5) {
        out.push({
          cost: p1 * r + p2 * (isG ? 1 : r),
          T: [
            R0[0]*_T1[1]+R0[1]*_T1[4]+R0[2]*_T1[7],
            R0[3]*_T1[1]+R0[4]*_T1[4]+R0[5]*_T1[7],
            R0[6]*_T1[1]+R0[7]*_T1[4]+R0[8]*_T1[7]
          ]
        });
      }
    }
    out.sort((a, b) => a.cost - b.cost);
    return out;
  }

  // Exact azimuths where the geodesic (G) and full-rate turn circles (L, R)
  // from frame R0 intersect the contact circle dot(X, k) = c0 on the unit sphere,
  // parameterized as X(a) = c0*k + radSign*sa*(cos(a)*x + sin(a)*y).
  function circleCrossings(R0, k, x, y, c0, radSign, r) {
    const X0 = [R0[0], R0[3], R0[6]], N0 = [R0[2], R0[5], R0[8]];
    const cr = Math.sqrt(1 - r * r), out = [];
    const axes = [N0, comb(X0, cr, N0, r), comb(X0, -cr, N0, r)];
    for (let ai = 0; ai < 3; ai++) {
      const w = axes[ai], d0 = dot(X0, w);
      const u = comb(X0, 1, w, -d0), v = cross(w, X0);
      const A = dot(u, k), B = dot(v, k), M = Math.hypot(A, B);
      if (M < 1e-12) continue;
      const rhs = c0 - d0 * dot(w, k), alpha = Math.atan2(B, A);
      const phis = Math.abs(rhs) <= M + 1e-9
        ? [alpha + Math.acos(Math.max(-1, Math.min(1, rhs / M))), alpha - Math.acos(Math.max(-1, Math.min(1, rhs / M)))]
        : [rhs > 0 ? alpha : alpha + PI];
      for (let pi = 0; pi < phis.length; pi++) {
        const phi = phis[pi], cp = Math.cos(phi), sp = Math.sin(phi);
        const X = [d0 * w[0] + u[0] * cp + v[0] * sp, d0 * w[1] + u[1] * cp + v[1] * sp, d0 * w[2] + u[2] * cp + v[2] * sp];
        const px = radSign * dot(X, x), py = radSign * dot(X, y);
        if (Math.hypot(px, py) > 1e-9) out.push(wrap(Math.atan2(py, px)));
      }
    }
    return out;
  }

  // Unit vector normal to the axis k, taken from the global x axis if possible.
  function normalTo(k) {
    for (const v of [[1, 0, 0], [0, 1, 0], [0, 0, 1]]) {
      const w = comb(v, 1, k, -dot(v, k));
      if (norm(w) > 0.01) return unit(w);
    }
  }

  const planar = (x, y, th0, th1, r) => Planar.shortestPath({ x: 0, y: 0, th: th0 }, { x, y, th: th1 }, r);
  const grid = (n, lo, hi, closed) => Array.from({ length: n }, (_, i) => lo + (hi - lo) * i / (closed ? n - 1 : n));

  // Maintain spatially diverse low-cost seeds so multiple basins are refined.
  function diverseKeeper(maxK, minDist) {
    const list = [];
    const md2 = minDist * minDist;
    return {
      list,
      limit: () => list.length < maxK ? Infinity : list[list.length - 1].length,
      add(length, params) {
        if (!(length < Infinity)) return;
        if (list.length >= maxK && length >= list[list.length - 1].length) return;
        for (let i = 0; i < list.length; i++) {
          let d2 = 0;
          const q = list[i].params;
          for (let j = 0; j < params.length; j++) {
            let da = Math.abs(params[j] - q[j]);
            if (da > PI) da = Math.abs(da - TWO_PI);
            d2 += da * da;
          }
          if (d2 < md2) {
            if (length < list[i].length) { list[i] = { length, params }; list.sort((a, b) => a.length - b.length); }
            return;
          }
        }
        list.push({ length, params });
        list.sort((a, b) => a.length - b.length);
        if (list.length > maxK) list.pop();
      }
    };
  }

  // Hooke-Jeeves pattern search + coupled diagonal moves on scalar cost function.
  function refineScalar(costFn, x0, steps, bounds) {
    const d = x0.length;
    const clamp = v => {
      for (let i = 0; i < d; i++) if (bounds[i]) v[i] = Math.max(bounds[i][0], Math.min(bounds[i][1], v[i]));
      return v;
    };
    let x = clamp(x0.slice()), f = costFn(x), h = steps.slice();
    let maxH = Math.max(...h);
    const pairs = d === 4 ? [[0, 1], [2, 3], [0, 2], [1, 3], [0, 3], [1, 2]] : [[1, 2], [0, 1], [0, 2]];

    for (let it = 0; it < 180 && maxH > 1e-5; it++) {
      const prev = x.slice();
      let moved = false;
      // Coordinate exploratory moves
      for (let i = 0; i < d; i++) {
        for (const dir of [1, -1]) {
          const y = x.slice(); y[i] += dir * h[i];
          if (bounds[i]) y[i] = Math.max(bounds[i][0], Math.min(bounds[i][1], y[i]));
          const fy = costFn(y);
          if (fy < f - 1e-9) { x = y; f = fy; moved = true; break; }
        }
      }
      // Pattern extrapolation move along successful step direction
      if (moved) {
        const xp = clamp(x.map((v, i) => v + (v - prev[i])));
        const fp = costFn(xp);
        if (fp < f - 1e-9) { x = xp; f = fp; }
        continue;
      }
      // Coupled diagonal moves to traverse narrow valleys
      for (let pi = 0; pi < pairs.length && !moved; pi++) {
        const i = pairs[pi][0], j = pairs[pi][1];
        for (const [a, b] of [[1, 1], [1, -1], [-1, 1], [-1, -1]]) {
          const y = x.slice(); y[i] += a * h[i]; y[j] += b * h[j];
          if (bounds[i]) y[i] = Math.max(bounds[i][0], Math.min(bounds[i][1], y[i]));
          if (bounds[j]) y[j] = Math.max(bounds[j][0], Math.min(bounds[j][1], y[j]));
          const fy = costFn(y);
          if (fy < f - 1e-9) { x = y; f = fy; moved = true; break; }
        }
      }
      if (!moved) {
        maxH = 0;
        for (let i = 0; i < d; i++) { h[i] *= 0.5; if (h[i] > maxH) maxH = h[i]; }
      }
    }
    return { length: f, params: x };
  }

  // Simplex polish from a refined basin to follow oblique 3D/4D valleys.
  function simplexPolish(costFn, x0, steps, bounds, maxIt) {
    const d = x0.length;
    const clamp = v => {
      for (let i = 0; i < d; i++) if (bounds[i]) v[i] = Math.max(bounds[i][0], Math.min(bounds[i][1], v[i]));
      return v;
    };
    const S = [{ x: clamp(x0.slice()), f: costFn(clamp(x0.slice())) }];
    for (let i = 0; i < d; i++) {
      const xi = x0.slice(); xi[i] += steps[i];
      clamp(xi);
      S.push({ x: xi, f: costFn(xi) });
    }
    for (let it = 0; it < maxIt; it++) {
      S.sort((a, b) => a.f - b.f);
      if (S[d].f - S[0].f < 1e-7) break;
      const c = new Array(d).fill(0);
      for (let i = 0; i < d; i++) for (let j = 0; j < d; j++) c[j] += S[i].x[j] / d;
      const xr = clamp(c.map((v, j) => v + (v - S[d].x[j])));
      const fr = costFn(xr);
      if (fr < S[0].f) {
        const xe = clamp(c.map((v, j) => v + 2 * (xr[j] - v)));
        const fe = costFn(xe);
        S[d] = fe < fr ? { x: xe, f: fe } : { x: xr, f: fr };
      } else if (fr < S[d - 1].f) {
        S[d] = { x: xr, f: fr };
      } else {
        const xc = clamp(c.map((v, j) => v + 0.5 * (fr < S[d].f ? xr[j] - v : S[d].x[j] - v)));
        const fc = costFn(xc);
        if (fc < Math.min(fr, S[d].f)) S[d] = { x: xc, f: fc };
        else {
          for (let i = 1; i <= d; i++) {
            const xs = clamp(S[0].x.map((v, j) => v + 0.5 * (S[i].x[j] - v)));
            S[i] = { x: xs, f: costFn(xs) };
          }
        }
      }
    }
    S.sort((a, b) => a.f - b.f);
    return { length: S[0].f, params: S[0].x };
  }

  // Class 1: a cylinder that joins two spheres of the same type.
  function cylinderFamily(start, goal, type, lim, n, m, doRefine) {
    const R = radius(type, lim), tr = turn(type, lim), rh = rhat(type, lim);
    const ci = centre(start, type, lim), cf = centre(goal, type, lim);
    const h = norm(sub(cf, ci));
    if (h < 1e-6) return null;
    const k = unit(sub(cf, ci)), x = normalTo(k), y = cross(k, x);
    const radial = a => comb(x, Math.cos(a), y, Math.sin(a));
    const around = a => comb(x, -Math.sin(a), y, Math.cos(a));
    const tangent = (a, f) => comb(around(a), Math.cos(f), k, Math.sin(f));
    const point = (c, a) => comb(c, 1, radial(a), R);
    const R0s = makeFrameFlat(ci, start.p, start.T);
    const R1g = makeFrameFlat(cf, goal.p, goal.T);

    const thetas = grid(n, 0, TWO_PI), phis = grid(m, 0, PI, true);
    const first = Array.from({ length: n }, (_, i) => {
      const a = thetas[i], p = point(ci, a);
      return phis.map(f => sphereCost(R0s, makeFrameFlat(ci, p, tangent(a, f)), R, rh));
    });
    const last = Array.from({ length: n }, (_, i) => {
      const a = thetas[i], p = point(cf, a);
      return phis.map(f => sphereCost(makeFrameFlat(cf, p, tangent(a, f)), R1g, R, rh));
    });
    const middle = Array.from({ length: m }, (_, j) => Array.from({ length: m }, (_, l) => {
      const f0 = phis[j], f1 = phis[l];
      return Array.from({ length: n }, (_, d) => {
        const da = TWO_PI * d / n;
        return Math.min(planarLen(R * da, h, f0, f1, tr), planarLen(R * (da - TWO_PI), h, f0, f1, tr));
      });
    }));

    const build = ([a0, a1, f0, f1]) => {
      const s0 = onSphere(ci, type, lim, start.p, start.T, point(ci, a0), tangent(a0, f0));
      const s1 = onSphere(cf, type, lim, point(cf, a1), tangent(a1, f1), goal.p, goal.T);
      if (!s0 || !s1) return null;
      const d = ((a1 - a0) % TWO_PI + TWO_PI) % TWO_PI;
      let mid = null;
      for (const da of [d, d - TWO_PI]) {
        const q = planar(R * da, h, f0, f1, tr);
        if (q && (!mid || q.length < mid.length)) mid = q;
      }
      if (!mid) return null;
      return {
        cls: 'cylinder', label: `${type.name} sphere, cylinder, ${type.name} sphere`,
        length: s0.length + mid.length + s1.length,
        pieces: [s0, { surface: 'cylinder', length: mid.length, q: mid, c: ci, k, x, y, R, a0, th: f0, r: tr, type }, s1]
      };
    };

    if (!doRefine) {
      let bestL = Infinity, bestP = null;
      // Exact minimum over the fixed n x m grid (matches paper Table I).
      const minF = first.map(r => Math.min(...r));
      const minL = last.map(r => Math.min(...r));
      const minM = Array.from({ length: n }, (_, d) => {
        const da = Math.min(TWO_PI * d / n, TWO_PI - TWO_PI * d / n);
        return Math.hypot(R * da, h);
      });
      for (let i = 0; i < n; i++) for (let o = 0; o < n; o++) {
        const d = (o - i + n) % n;
        if (minF[i] + minM[d] + minL[o] >= bestL) continue;
        const fi = first[i], lo = last[o];
        for (let j = 0; j < m; j++) {
          const a = fi[j];
          if (a + minM[d] + minL[o] >= bestL) continue;
          const mj = middle[j];
          for (let l = 0; l < m; l++) {
            const tot = a + mj[l][d] + lo[l];
            if (tot < bestL) { bestL = tot; bestP = [thetas[i], thetas[o], phis[j], phis[l]]; }
          }
        }
      }
      return bestP ? { direct: build(bestP) } : null;
    }

    // Continuous mode: grid + 2D torus local minima + free-heading & helix seeding.
    const seeds = diverseKeeper(8, 0.30);
    const ioBest = Array.from({ length: n }, () => new Float64Array(n).fill(Infinity));
    const ioBestJL = Array.from({ length: n }, () => new Int32Array(n * 2));
    const jOrd = first.map(row => Array.from({ length: m }, (_, j) => j).sort((a, b) => row[a] - row[b]));
    const lOrd = last.map(row => Array.from({ length: m }, (_, l) => l).sort((a, b) => row[a] - row[b]));
    const minM = Array.from({ length: n }, (_, d) => {
      const da = Math.min(TWO_PI * d / n, TWO_PI - TWO_PI * d / n);
      return Math.hypot(R * da, h);
    });
    for (let i = 0; i < n; i++) {
      const fi = first[i], jo = jOrd[i];
      for (let o = 0; o < n; o++) {
        const lo = last[o], lOr = lOrd[o], d = (o - i + n) % n, md = minM[d];
        let best = Infinity, bj = 0, bl = 0;
        for (let jj = 0; jj < m; jj++) {
          const j = jo[jj], a = fi[j];
          if (a + md + lo[lOr[0]] >= best) break;
          const mj = middle[j];
          for (let ll = 0; ll < m; ll++) {
            const l = lOr[ll], b = lo[l];
            if (a + md + b >= best) break;
            const tot = a + mj[l][d] + b;
            if (tot < best) { best = tot; bj = j; bl = l; }
          }
        }
        ioBest[i][o] = best;
        ioBestJL[i][o * 2] = bj;
        ioBestJL[i][o * 2 + 1] = bl;
        seeds.add(best, [thetas[i], thetas[o], phis[bj], phis[bl]]);
      }
    }
    // Also inject 2D torus local minima on (i, o) so secondary basins are captured
    for (let i = 0; i < n; i++) for (let o = 0; o < n; o++) {
      const v = ioBest[i][o];
      if (!(v < Infinity)) continue;
      let isMin = true;
      for (let di = -1; di <= 1 && isMin; di++) for (let do_ = -1; do_ <= 1; do_++) {
        if ((di || do_) && ioBest[(i + di + n) % n][(o + do_ + n) % n] < v) isMin = false;
      }
      if (isMin) seeds.add(v, [thetas[i], thetas[o], phis[ioBestJL[i][o * 2]], phis[ioBestJL[i][o * 2 + 1]]]);
    }
    // Analytical free-heading + exact G/L/R contact-circle crossing seeds
    const R1Rev = makeFrameFlat(cf, goal.p, mul(goal.T, -1));
    const a0Extra = circleCrossings(R0s, k, x, y, 0, 1, rh);
    const a1Extra = circleCrossings(R1Rev, k, x, y, 0, 1, rh);
    const a0Seeds = thetas.concat(a0Extra);
    const a1Seeds = thetas.concat(a1Extra);
    const f0Free = [], s0Free = [], f1Free = [], s1Free = [];
    for (let i = 0; i < a0Seeds.length; i++) {
      const a = a0Seeds[i], rad = radial(a), ar = around(a), p0 = point(ci, a);
      const c0 = freeTangents(R0s, rad, rh).map(q => Math.max(0, Math.min(PI, Math.atan2(dot(q.T, k), dot(q.T, ar)))));
      const f0s = c0.slice(0, 2);
      if (f0s.length === 0) f0s.push(0.5 * PI);
      f0Free.push(f0s);
      s0Free.push(f0s.map(f => sphereCost(R0s, makeFrameFlat(ci, p0, tangent(a, f)), R, rh)));
    }
    for (let i = 0; i < a1Seeds.length; i++) {
      const a = a1Seeds[i], rad = radial(a), ar = around(a), p1 = point(cf, a);
      const c1 = freeTangents(R1Rev, rad, rh).map(q => Math.max(0, Math.min(PI, Math.atan2(-dot(q.T, k), -dot(q.T, ar)))));
      const f1s = c1.slice(0, 2);
      if (f1s.length === 0) f1s.push(0.5 * PI);
      f1Free.push(f1s);
      s1Free.push(f1s.map(f => sphereCost(makeFrameFlat(cf, p1, tangent(a, f)), R1g, R, rh)));
    }
    for (let i = 0; i < a0Seeds.length; i++) {
      const a0 = a0Seeds[i], f0s = f0Free[i], s0s = s0Free[i];
      for (let o = 0; o < a1Seeds.length; o++) {
        const a1 = a1Seeds[o], f1s = f1Free[o], s1s = s1Free[o];
        const d = wrap(a1 - a0);
        for (let u = 0; u < f0s.length; u++) for (let v = 0; v < f1s.length; v++) {
          const mid = Math.min(planarLen(R * d, h, f0s[u], f1s[v], tr), planarLen(R * (d - TWO_PI), h, f0s[u], f1s[v], tr));
          seeds.add(s0s[u] + mid + s1s[v], [a0, a1, f0s[u], f1s[v]]);
        }
      }
    }
    // Also inject pure helix-heading seeds for the best (a0, a1) crossing pairs
    for (let i = n; i < a0Seeds.length; i++) {
      const a0 = a0Seeds[i];
      for (let o = n; o < a1Seeds.length; o++) {
        const a1 = a1Seeds[o], d = wrap(a1 - a0);
        for (const da of [d, d - TWO_PI]) {
          const fh = Math.atan2(h, R * da);
          const s0h = sphereCost(R0s, makeFrameFlat(ci, point(ci, a0), tangent(a0, fh)), R, rh);
          const s1h = sphereCost(makeFrameFlat(cf, point(cf, a1), tangent(a1, fh)), R1g, R, rh);
          seeds.add(s0h + Math.hypot(R * da, h) + s1h, [a0, a1, fh, fh]);
        }
      }
    }
    if (!seeds.list.length) return null;

    const costFn = ([a0, a1, f0, f1]) => {
      const s0 = sphereCost(R0s, makeFrameFlat(ci, point(ci, a0), tangent(a0, f0)), R, rh);
      if (!(s0 < Infinity)) return Infinity;
      const s1 = sphereCost(makeFrameFlat(cf, point(cf, a1), tangent(a1, f1)), R1g, R, rh);
      if (!(s1 < Infinity)) return Infinity;
      const d = wrap(a1 - a0);
      return s0 + Math.min(planarLen(R * d, h, f0, f1, tr), planarLen(R * (d - TWO_PI), h, f0, f1, tr)) + s1;
    };
    return {
      seeds: seeds.list, costFn, build,
      steps: [TWO_PI / n, TWO_PI / n, PI / m, PI / m],
      bounds: [null, null, [0, PI], [0, PI]]
    };
  }

  // Class 2: a cross-tangent plane that joins two spheres of opposite types.
  function planeFamily(start, goal, type, other, lim, n, m, doRefine) {
    const R = radius(type, lim), tr = turn(type, lim), rh = rhat(type, lim);
    const ci = centre(start, type, lim), cf = centre(goal, other, lim);
    const d = norm(sub(cf, ci));
    if (d < 2 * R - 1e-9) return null;
    const k = unit(sub(cf, ci)), x = normalTo(k), y = cross(k, x);
    const ca = Math.min(1, 2 * R / d), sa = Math.sqrt(Math.max(0, 1 - ca * ca));
    const run = Math.sqrt(Math.max(0, d * d - 4 * R * R));
    const R0s = makeFrameFlat(ci, start.p, start.T);
    const R1g = makeFrameFlat(cf, goal.p, goal.T);
    const place = a => {
      const radial = comb(x, Math.cos(a), y, Math.sin(a));
      const e = comb(k, ca, radial, sa);
      const A = comb(ci, 1, e, R), B = comb(cf, 1, e, -R);
      const t = run > 1e-6 ? unit(sub(B, A)) : radial;
      return { e, A, B, t, s: cross(e, t) };
    };
    const tangent = (g, f) => comb(g.t, Math.cos(f), g.s, Math.sin(f));
    const thetas = grid(n, 0, TWO_PI), phis = grid(m, -PI / 2, PI / 2, true);
    const places = thetas.map(place);
    const first = places.map(g => phis.map(f => sphereCost(R0s, makeFrameFlat(ci, g.A, tangent(g, f)), R, rh)));
    const last = places.map(g => phis.map(f => sphereCost(makeFrameFlat(cf, g.B, tangent(g, f)), R1g, R, rh)));
    const middle = phis.map(f0 => phis.map(f1 => planarLen(run, 0, f0, f1, tr)));

    const build = ([a, f0, f1]) => {
      const g = place(a);
      const s0 = onSphere(ci, type, lim, start.p, start.T, g.A, tangent(g, f0));
      const s1 = onSphere(cf, other, lim, g.B, tangent(g, f1), goal.p, goal.T);
      const mid = planar(run, 0, f0, f1, tr);
      if (!s0 || !s1 || !mid) return null;
      return {
        cls: 'plane', label: `${type.name} sphere, plane, ${other.name} sphere`,
        length: s0.length + mid.length + s1.length,
        pieces: [s0, { surface: 'plane', length: mid.length, q: mid, o: g.A, e1: g.t, e2: g.s, e: g.e, th: f0, r: tr, type }, s1]
      };
    };

    if (!doRefine) {
      let bestL = Infinity, bestP = null;
      for (let i = 0; i < n; i++) for (let j = 0; j < m; j++) for (let l = 0; l < m; l++) {
        const tot = first[i][j] + middle[j][l] + last[i][l];
        if (tot < bestL) { bestL = tot; bestP = [thetas[i], phis[j], phis[l]]; }
      }
      return bestP ? { direct: build(bestP) } : null;
    }

    const seeds = diverseKeeper(6, 0.30);
    for (let i = 0; i < n; i++) {
      let bi = Infinity, bj = 0, bl = 0;
      for (let j = 0; j < m; j++) for (let l = 0; l < m; l++) {
        const tot = first[i][j] + middle[j][l] + last[i][l];
        if (tot < bi) { bi = tot; bj = j; bl = l; }
        seeds.add(tot, [thetas[i], phis[j], phis[l]]);
      }
      seeds.add(bi, [thetas[i], phis[bj], phis[bl]]);
    }
    // Analytical free-heading + straight-across (f=0) + G/L/R crossing seeds
    const R1Rev = makeFrameFlat(cf, goal.p, mul(goal.T, -1));
    const aAll = thetas.concat(circleCrossings(R0s, k, x, y, ca, 1, rh), circleCrossings(R1Rev, k, x, y, -ca, -1, rh));
    for (let i = 0; i < aAll.length; i++) {
      const a = aAll[i], g = i < n ? places[i] : place(a);
      const c0 = freeTangents(R0s, g.e, rh).map(q => Math.max(-PI / 2, Math.min(PI / 2, Math.atan2(dot(q.T, g.s), dot(q.T, g.t)))));
      const c1 = freeTangents(R1Rev, mul(g.e, -1), rh).map(q => Math.max(-PI / 2, Math.min(PI / 2, Math.atan2(-dot(q.T, g.s), -dot(q.T, g.t)))));
      const f0s = [0, ...c0.slice(0, 2)], f1s = [0, ...c1.slice(0, 2)];
      const s0s = f0s.map(f => sphereCost(R0s, makeFrameFlat(ci, g.A, tangent(g, f)), R, rh));
      const s1s = f1s.map(f => sphereCost(makeFrameFlat(cf, g.B, tangent(g, f)), R1g, R, rh));
      for (let u = 0; u < f0s.length; u++) for (let v = 0; v < f1s.length; v++) {
        seeds.add(s0s[u] + planarLen(run, 0, f0s[u], f1s[v], tr) + s1s[v], [a, f0s[u], f1s[v]]);
      }
    }
    if (!seeds.list.length) return null;

    const costFn = ([a, f0, f1]) => {
      const g = place(a);
      const s0 = sphereCost(R0s, makeFrameFlat(ci, g.A, tangent(g, f0)), R, rh);
      if (!(s0 < Infinity)) return Infinity;
      const s1 = sphereCost(makeFrameFlat(cf, g.B, tangent(g, f1)), R1g, R, rh);
      if (!(s1 < Infinity)) return Infinity;
      return s0 + planarLen(run, 0, f0, f1, tr) + s1;
    };
    const half = [-PI / 2, PI / 2];
    return {
      seeds: seeds.list, costFn, build,
      steps: [TWO_PI / n, PI / m, PI / m],
      bounds: [null, half, half]
    };
  }

  // Class 3: a third sphere that touches two spheres of the same type.
  function sphereFamily(start, goal, type, lim, n, m, doRefine) {
    const R = radius(type, lim), rh = rhat(type, lim);
    const ci = centre(start, type, lim), cf = centre(goal, type, lim);
    const d = norm(sub(cf, ci));
    if (d > 4 * R || d < 1e-6) return null;
    const k = unit(sub(cf, ci)), x = normalTo(k), y = cross(k, x);
    const ca = d / (4 * R), sa = Math.sqrt(Math.max(0, 1 - ca * ca));
    if (sa < 1e-6) return null;
    const R0s = makeFrameFlat(ci, start.p, start.T);
    const R1g = makeFrameFlat(cf, goal.p, goal.T);
    const middleType = { ...type, sign: -type.sign };
    const place = a => {
      const c = comb(comb(ci, 0.5, cf, 0.5), 1, comb(x, Math.cos(a), y, Math.sin(a)), 2 * R * sa);
      const end = (cs, axis) => {
        const p = comb(cs, 0.5, c, 0.5), e = mul(sub(p, cs), 1 / R);
        const u = comb(axis, 1 / sa, e, -ca / sa);
        return { p, e, u, v: cross(e, u) };
      };
      return { c, A: end(ci, k), B: end(cf, mul(k, -1)) };
    };
    const tangent = (g, f) => comb(g.u, Math.cos(f), g.v, Math.sin(f));
    const thetas = grid(n, 0, TWO_PI), phis = grid(m, 0, TWO_PI);
    const places = thetas.map(place);
    const first = places.map(g => phis.map(f => sphereCost(R0s, makeFrameFlat(ci, g.A.p, tangent(g.A, f)), R, rh)));
    const last = places.map(g => phis.map(f => sphereCost(makeFrameFlat(cf, g.B.p, tangent(g.B, f)), R1g, R, rh)));
    const g0 = places[0];
    const mA = phis.map(f => makeFrameFlat(g0.c, g0.A.p, tangent(g0.A, f)));
    const mB = phis.map(f => makeFrameFlat(g0.c, g0.B.p, tangent(g0.B, f)));
    const middle = mA.map(fa => mB.map(fb => sphereCost(fa, fb, R, rh)));

    const build = ([a, f0, f1]) => {
      const g = place(a);
      const s0 = onSphere(ci, type, lim, start.p, start.T, g.A.p, tangent(g.A, f0));
      const mid = onSphere(g.c, middleType, lim, g.A.p, tangent(g.A, f0), g.B.p, tangent(g.B, f1));
      const s1 = onSphere(cf, type, lim, g.B.p, tangent(g.B, f1), goal.p, goal.T);
      if (!s0 || !mid || !s1) return null;
      return {
        cls: 'sphere', label: `${type.name}, ${TYPES[OPPOSITE[TYPES.indexOf(type)]].name}, ${type.name} spheres`,
        length: s0.length + mid.length + s1.length,
        pieces: [s0, mid, s1]
      };
    };

    if (!doRefine) {
      let bestL = Infinity, bestP = null;
      for (let i = 0; i < n; i++) for (let j = 0; j < m; j++) for (let l = 0; l < m; l++) {
        const tot = first[i][j] + middle[j][l] + last[i][l];
        if (tot < bestL) { bestL = tot; bestP = [thetas[i], phis[j], phis[l]]; }
      }
      return bestP ? { direct: build(bestP) } : null;
    }

    const seeds = diverseKeeper(6, 0.30);
    for (let i = 0; i < n; i++) {
      let bi = Infinity, bj = 0, bl = 0;
      for (let j = 0; j < m; j++) for (let l = 0; l < m; l++) {
        const tot = first[i][j] + middle[j][l] + last[i][l];
        if (tot < bi) { bi = tot; bj = j; bl = l; }
        seeds.add(tot, [thetas[i], phis[j], phis[l]]);
      }
      seeds.add(bi, [thetas[i], phis[bj], phis[bl]]);
    }
    // Analytical free-heading + middle-sphere geodesic (f0=0, f1=PI) + G/L/R crossing seeds
    const R1Rev = makeFrameFlat(cf, goal.p, mul(goal.T, -1));
    const aAll = thetas.concat(circleCrossings(R0s, k, x, y, ca, 1, rh), circleCrossings(R1Rev, k, x, y, -ca, 1, rh));
    for (let i = 0; i < aAll.length; i++) {
      const a = aAll[i], g = i < n ? places[i] : place(a);
      const c0 = freeTangents(R0s, g.A.e, rh).map(q => wrap(Math.atan2(dot(q.T, g.A.v), dot(q.T, g.A.u))));
      const c1 = freeTangents(R1Rev, g.B.e, rh).map(q => wrap(Math.atan2(-dot(q.T, g.B.v), -dot(q.T, g.B.u))));
      const f0s = [0, ...c0.slice(0, 2)], f1s = [PI, ...c1.slice(0, 2)];
      const s0s = f0s.map(f => sphereCost(R0s, makeFrameFlat(ci, g.A.p, tangent(g.A, f)), R, rh));
      const s1s = f1s.map(f => sphereCost(makeFrameFlat(cf, g.B.p, tangent(g.B, f)), R1g, R, rh));
      const fA = f0s.map(f => makeFrameFlat(g.c, g.A.p, tangent(g.A, f)));
      const fB = f1s.map(f => makeFrameFlat(g.c, g.B.p, tangent(g.B, f)));
      for (let u = 0; u < f0s.length; u++) for (let v = 0; v < f1s.length; v++) {
        seeds.add(s0s[u] + sphereCost(fA[u], fB[v], R, rh) + s1s[v], [a, f0s[u], f1s[v]]);
      }
    }
    if (!seeds.list.length) return null;

    const costFn = ([a, f0, f1]) => {
      const g = place(a);
      const T0 = tangent(g.A, f0), T1 = tangent(g.B, f1);
      const s0 = sphereCost(R0s, makeFrameFlat(ci, g.A.p, T0), R, rh);
      if (!(s0 < Infinity)) return Infinity;
      const mid = sphereCost(makeFrameFlat(g.c, g.A.p, T0), makeFrameFlat(g.c, g.B.p, T1), R, rh);
      if (!(mid < Infinity)) return Infinity;
      const s1 = sphereCost(makeFrameFlat(cf, g.B.p, T1), R1g, R, rh);
      return s0 + mid + s1;
    };
    return {
      seeds: seeds.list, costFn, build,
      steps: [TWO_PI / n, TWO_PI / m, TWO_PI / m],
      bounds: [null, null, null]
    };
  }

  // Shortest path found for each surface and sphere pair, sorted by length.
  // lim = {Rp, Ry}; opts = {n, m, cylinder, refine}.
  // Default (opts omitted or refine !== false): fine grid + free-heading seeds
  // + continuous multi-basin refinement across all twelve families.
  // Passing { n: 15, m: 15, refine: false } runs the paper's fixed-grid method.
  function solve(start, goal, lim, opts) {
    const doRefine = !opts || opts.refine !== false;
    const nCyl = (opts && opts.n) || (doRefine ? 20 : 15);
    const mCyl = (opts && opts.m) || (doRefine ? 15 : 15);
    const nPS = (opts && opts.n) || (doRefine ? 24 : 15);
    const mPS = (opts && opts.m) || (doRefine ? 15 : 15);
    const mSph = (opts && opts.m) || (doRefine ? 18 : 15);

    const fams = [];
    TYPES.forEach((type, i) => {
      if (!opts || opts.cylinder !== false) fams.push(cylinderFamily(start, goal, type, lim, nCyl, mCyl, doRefine));
      fams.push(planeFamily(start, goal, type, TYPES[OPPOSITE[i]], lim, nPS, mPS, doRefine));
      fams.push(sphereFamily(start, goal, type, lim, nPS, mSph, doRefine));
    });

    if (!doRefine) {
      return fams.map(f => f && f.direct).filter(Boolean).sort((a, b) => a.length - b.length);
    }

    // Refine all promising diverse basins across all families (no premature family skip).
    let bestSeed = Infinity;
    for (const fam of fams) if (fam && fam.seeds[0].length < bestSeed) bestSeed = fam.seeds[0].length;
    const margin = 4 * Math.max(lim.Rp, lim.Ry);
    const out = [];
    for (const fam of fams) {
      if (!fam) continue;
      const gridLen = fam.seeds[0].length;
      let best = { length: gridLen, params: fam.seeds[0].params };
      for (let si = 0; si < fam.seeds.length; si++) {
        const sd = fam.seeds[si];
        if (si >= 2 && sd.length > bestSeed + 4 * Math.max(lim.Rp, lim.Ry)) continue;
        if (si >= 5 && sd.length > bestSeed + 2 * Math.max(lim.Rp, lim.Ry)) continue;
        let r = refineScalar(fam.costFn, sd.params, fam.steps, fam.bounds);
        if (r.length < best.length + 15) {
          const rs = simplexPolish(fam.costFn, r.params, fam.steps.map(s => s * 0.45), fam.bounds, 100);
          if (rs.length < r.length) r = rs;
        }
        if (r.length < best.length) best = r;
      }
      const rFine = simplexPolish(fam.costFn, best.params, fam.steps.map(s => s * 0.1), fam.bounds, 70);
      if (rFine.length < best.length) best = rFine;
      const built = fam.build(best.params);
      if (built) out.push({ ...built, gridLength: gridLen });
    }
    return out.sort((a, b) => a.length - b.length);
  }

  // Points {p, T, Y, U, s, surface} along a candidate, `step` apart or less.
  function sample(path, step) {
    const out = [];
    let s0 = 0;
    path.pieces.forEach(piece => {
      const push = (p, T, vec, s) => {
        const pitchType = piece.type.kind === 'p';
        const Y = pitchType ? cross(vec, T) : vec, U = pitchType ? vec : cross(T, vec);
        out.push({ p, T, Y, U, s: s0 + s, surface: piece.surface || 'sphere' });
      };
      if (!piece.surface) {                       // sphere
        const { c, R, r, type } = piece;
        let M = piece.R0, s = 0;
        const emit = () => {
          const xh = [M[0][0], M[1][0], M[2][0]];
          push(comb(c, 1, xh, R), [M[0][1], M[1][1], M[2][1]], mul(xh, -type.sign), s);
        };
        emit();
        piece.angles.forEach((phi, i) => {
          const g = phi * R * (piece.word[i] === 'G' ? 1 : r);
          if (g < 1e-9) return;
          const num = Math.ceil(g / step), D = Sphere.rot(Sphere.axis(piece.word[i], r), phi / num);
          for (let q = 0; q < num; q++) { M = Sphere.mul(M, D); s += g / num; emit(); }
        });
      } else {                                    // cylinder or plane
        const q = piece.q;
        const pts = Planar.samplePath({ x: 0, y: 0, th: piece.th }, q.word, q.tpq, piece.r, step);
        const lens = [0];
        q.tpq.forEach(v => {
          const g = v * piece.r, num = Math.max(1, Math.round(g / step));
          for (let i = 0; i < num; i++) lens.push(lens[lens.length - 1] + g / num);
        });
        pts.forEach((pt, i) => {
          const s = lens[i];
          if (piece.surface === 'plane') {
            push(comb(comb(piece.o, 1, piece.e1, pt.x), 1, piece.e2, pt.y),
              comb(piece.e1, Math.cos(pt.th), piece.e2, Math.sin(pt.th)), mul(piece.e, -piece.type.sign), s);
          } else {
            const a = piece.a0 + pt.x / piece.R;
            const rad = comb(piece.x, Math.cos(a), piece.y, Math.sin(a));
            const around = comb(piece.x, -Math.sin(a), piece.y, Math.cos(a));
            push(comb(comb(piece.c, 1, rad, piece.R), 1, piece.k, pt.y),
              comb(around, Math.cos(pt.th), piece.k, Math.sin(pt.th)), mul(rad, -piece.type.sign), s);
          }
        });
      }
      s0 += piece.length;
    });
    // Yaw (geodesic) and pitch (normal) curvature from the change of T.
    out.forEach((a, i) => {
      const b = out[i + 1], ds = b ? b.s - a.s : 0;
      if (ds > 1e-9 && a.surface === b.surface) {
        const dT = mul(sub(b.T, a.T), 1 / ds);
        a.kg = dot(dT, unit(add(a.Y, b.Y)));
        a.kn = dot(dT, unit(add(a.U, b.U)));
      }
    });
    return out;
  }

  root.PitchYawDubins = { config, solve, sample, TYPES };
})();
