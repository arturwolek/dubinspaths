// Planar Dubins paths across two half-planes separated by a horizontal line y = yb.
// Supports two heterogeneous-media models:
//   1. Position-varying turn limit (Herisse and Pepy, IEEE CDC 2013):
//      constant forward speed, minimum turning radii rLo (y < yb) and rUp (y > yb),
//      minimizing arc length.
//   2. Region-varying forward speed (Sanfelice and Frazzoli, HSCC 2008):
//      constant maximum turn rate omega, forward speeds vUp (y > yb) and vLo (y < yb),
//      turning radii rUp = vUp / omega and rLo = vLo / omega, minimizing travel time.

const HeterogeneousMedia = (() => {
  const TWO_PI = 2 * Math.PI;
  const PI = Math.PI;
  const HALF_PI = Math.PI / 2;

  function mod2pi(a) {
    const r = ((a % TWO_PI) + TWO_PI) % TWO_PI;
    return TWO_PI - r < 1e-10 ? 0 : r;
  }

  function wrapPi(a) {
    let r = ((a + PI) % TWO_PI + TWO_PI) % TWO_PI - PI;
    if (r < -PI) r += TWO_PI;
    return r;
  }

  function angleInArcCCW(target, start, sweep) {
    const d = ((target - start) % TWO_PI + TWO_PI) % TWO_PI;
    return d <= sweep + 1e-11;
  }

  // Exact vertical bounds and endpoint of a single Dubins segment (L, S, or R).
  function segmentYBounds(x0, y0, th0, letter, length, r) {
    if (length <= 1e-11) {
      return { ymin: y0, ymax: y0, x1: x0, y1: y0, th1: th0 };
    }
    if (letter === 'S') {
      const x1 = x0 + length * Math.cos(th0);
      const y1 = y0 + length * Math.sin(th0);
      return {
        ymin: Math.min(y0, y1),
        ymax: Math.max(y0, y1),
        x1, y1, th1: th0
      };
    }
    const sgn = letter === 'L' ? 1 : -1;
    const dth = sgn * length / r;
    const th1 = th0 + dth;
    const cx = x0 - sgn * r * Math.sin(th0);
    const cy = y0 + sgn * r * Math.cos(th0);
    const x1 = cx + sgn * r * Math.sin(th1);
    const y1 = cy - sgn * r * Math.cos(th1);
    let ymin = Math.min(y0, y1);
    let ymax = Math.max(y0, y1);
    const phi0 = th0 - sgn * HALF_PI;
    const sweep = Math.abs(dth);
    if (sgn > 0) {
      if (angleInArcCCW(-HALF_PI, phi0, sweep)) ymin = Math.min(ymin, cy - r);
      if (angleInArcCCW(HALF_PI, phi0, sweep)) ymax = Math.max(ymax, cy + r);
    } else {
      if (angleInArcCCW(-HALF_PI, phi0 - sweep, sweep)) ymin = Math.min(ymin, cy - r);
      if (angleInArcCCW(HALF_PI, phi0 - sweep, sweep)) ymax = Math.max(ymax, cy + r);
    }
    return { ymin, ymax, x1, y1, th1 };
  }

  // Shortest Dubins path between p0 and p1 with turning radius r constrained to:
  //   side = +1: y >= yb
  //   side = -1: y <= yb
  //   side =  0: unconstrained
  function dubinsInHalfPlane(p0, p1, r, side, yb = 0, tol = 1e-6) {
    const dx = p1.x - p0.x;
    const dy = p1.y - p0.y;
    const dist = Math.hypot(dx, dy);
    if (dist < 1e-11 && Math.abs(wrapPi(p1.th - p0.th)) < 1e-9) {
      return { word: 'LSL', tpq: [0, 0, 0], length: 0 };
    }
    const D = dist / r;
    const theta = Math.atan2(dy, dx);
    const alpha = mod2pi(p0.th - theta);
    const beta = mod2pi(p1.th - theta);
    const cands = DubinsCore.candidates(alpha, beta, D);

    // Pure arcs: the CSC formulas are ill-conditioned when the straight length vanishes,
    // which is exactly the case for states reached by one arc crossing the boundary.
    for (const [word, u] of [['LSL', 1], ['RSR', -1]]) {
      const t = mod2pi(u * (p1.th - p0.th));
      const ex = p0.x + u * r * (Math.sin(p0.th + u * t) - Math.sin(p0.th));
      const ey = p0.y - u * r * (Math.cos(p0.th + u * t) - Math.cos(p0.th));
      if (Math.hypot(ex - p1.x, ey - p1.y) < 1e-6) {
        const own = cands[word];
        if (!own || own[0] + own[1] + own[2] > t + 1e-9) cands[word] = [t, 0, 0];
      }
    }

    let best = null;
    for (const word of Object.keys(cands)) {
      // An arc within rounding of a full turn is a zero arc (seen at tangential boundary states).
      const tpq = cands[word].map((t, i) => (word[i] !== 'S' && t > TWO_PI - 1e-6 ? 0 : t));
      const L = (tpq[0] + tpq[1] + tpq[2]) * r;
      if (best && L >= best.length) continue;
      if (side !== 0) {
        let x = p0.x, y = p0.y, th = p0.th;
        let ok = true;
        for (let i = 0; i < 3; i++) {
          const segL = tpq[i] * r;
          const b = segmentYBounds(x, y, th, word[i], segL, r);
          if (side > 0 && b.ymin < yb - tol) { ok = false; break; }
          if (side < 0 && b.ymax > yb + tol) { ok = false; break; }
          x = b.x1; y = b.y1; th = b.th1;
        }
        if (!ok) continue;
      }
      best = { word, tpq, length: L };
    }
    return best;
  }

  // Convert a single-region Dubins solution into explicit segment descriptors.
  function dubinsToSegments(p0, sol, r, v, region) {
    const segs = [];
    let x = p0.x, y = p0.y, th = p0.th;
    for (let i = 0; i < 3; i++) {
      const letter = sol.word[i];
      const len = sol.tpq[i] * r;
      const b = segmentYBounds(x, y, th, letter, len, r);
      if (len > 1e-6) {
        segs.push({
          letter, length: len, r, v, region,
          x0: x, y0: y, th0: th,
          x1: b.x1, y1: b.y1, th1: b.th1
        });
      }
      x = b.x1; y = b.y1; th = b.th1;
    }
    return segs;
  }

  // Exact closed-form tangent paths (LSL, LSR, RSL, RSR) between two circles of
  // possibly different radii r0 (at p0, in side s0) and r1 (at p1, in side s1),
  // crossing y = yb along the straight segment S.
  function circleTangentsDiffRadii(p0, p1, r0, r1, v0, v1, s0, s1, yb = 0, tol = 1e-5) {
    const out = [];
    const reg0 = s0 > 0 ? 'upper' : 'lower';
    const reg1 = s1 > 0 ? 'upper' : 'lower';
    const pairs = [
      ['L', 1, 'L', 1],
      ['R', -1, 'R', -1],
      ['L', 1, 'R', -1],
      ['R', -1, 'L', 1]
    ];

    for (const [l0, u0, l1, u1] of pairs) {
      const cx0 = p0.x - u0 * r0 * Math.sin(p0.th);
      const cy0 = p0.y + u0 * r0 * Math.cos(p0.th);
      const cx1 = p1.x - u1 * r1 * Math.sin(p1.th);
      const cy1 = p1.y + u1 * r1 * Math.cos(p1.th);

      const dx = cx1 - cx0;
      const dy = cy1 - cy0;
      const d = Math.hypot(dx, dy);
      if (d < 1e-9) continue;

      // Tangent direction thS satisfies:
      //   tangent point on circle 0: (cx0 + u0*r0*sin(thS), cy0 - u0*r0*cos(thS))
      //   tangent point on circle 1: (cx1 + u1*r1*sin(thS), cy1 - u1*r1*cos(thS))
      //   dot(pT1 - pT0, normal) = 0 with normal = (-sin(thS), cos(thS)):
      //   -dx*sin(thS) + dy*cos(thS) = u1*r1 - u0*r0
      // Let beta = atan2(dy, dx). Then dx*sin(thS) - dy*cos(thS) = d*sin(thS - beta) = u0*r0 - u1*r1.
      const rhs = (u0 * r0 - u1 * r1) / d;
      if (Math.abs(rhs) > 1 - 1e-12) continue;

      const beta = Math.atan2(dy, dx);
      // Forward tangent: cos(thS - beta) >= 0 -> thS = beta + asin(rhs)
      const thS = beta + Math.asin(Math.max(-1, Math.min(1, rhs)));
      const st = Math.sin(thS), ct = Math.cos(thS);
      const tx0 = cx0 + u0 * r0 * st;
      const ty0 = cy0 - u0 * r0 * ct;
      const tx1 = cx1 + u1 * r1 * st;
      const ty1 = cy1 - u1 * r1 * ct;

      const sLen = (tx1 - tx0) * ct + (ty1 - ty0) * st;
      if (sLen < -1e-7) continue;

      const phi0 = mod2pi(u0 * (thS - p0.th));
      const phi1 = mod2pi(u1 * (p1.th - thS));
      const len0 = phi0 * r0;
      const len1 = phi1 * r1;

      const b0 = segmentYBounds(p0.x, p0.y, p0.th, l0, len0, r0);
      const b1 = segmentYBounds(tx1, ty1, thS, l1, len1, r1);

      // Check containment of arc 0 in side s0 and arc 1 in side s1
      if (s0 > 0 && b0.ymin < yb - tol) continue;
      if (s0 < 0 && b0.ymax > yb + tol) continue;
      if (s1 > 0 && b1.ymin < yb - tol) continue;
      if (s1 < 0 && b1.ymax > yb + tol) continue;

      // Split straight segment at y = yb
      const segs = [];
      if (len0 > 1e-6) {
        segs.push({
          letter: l0, length: len0, r: r0, v: v0, region: reg0,
          x0: p0.x, y0: p0.y, th0: p0.th, x1: tx0, y1: ty0, th1: thS
        });
      }

      let crossing = null;
      const sClamped = Math.max(0, sLen);
      if (sClamped > 1e-6 && Math.abs(st) > 1e-9) {
        const sc = (yb - ty0) / st;
        if (sc >= -1e-5 && sc <= sClamped + 1e-5) {
          const sc0 = Math.max(0, Math.min(sClamped, sc));
          const sc1 = sClamped - sc0;
          const xc = tx0 + sc0 * ct;
          crossing = { x: xc, y: yb, th: wrapPi(thS), kind: 'S' };
          if (sc0 > 1e-6) {
            segs.push({
              letter: 'S', length: sc0, r: r0, v: v0, region: reg0,
              x0: tx0, y0: ty0, th0: thS, x1: xc, y1: yb, th1: thS
            });
          }
          if (sc1 > 1e-6) {
            segs.push({
              letter: 'S', length: sc1, r: r1, v: v1, region: reg1,
              x0: xc, y0: yb, th0: thS, x1: tx1, y1: ty1, th1: thS
            });
          }
        } else {
          continue;
        }
      } else if (sClamped <= 1e-6 && Math.abs(ty0 - yb) < 1e-4) {
        crossing = { x: tx0, y: yb, th: wrapPi(thS), kind: 'C' };
      } else {
        continue;
      }

      if (len1 > 1e-6) {
        segs.push({
          letter: l1, length: len1, r: r1, v: v1, region: reg1,
          x0: tx1, y0: ty1, th0: thS, x1: p1.x, y1: p1.y, th1: p1.th
        });
      }

      let totalLen = 0, totalTime = 0;
      for (const s of segs) { totalLen += s.length; totalTime += s.length / s.v; }
      out.push({
        segs,
        length: totalLen,
        time: totalTime,
        crossings: crossing ? [crossing] : [],
        thS: wrapPi(thS),
        tag: 'csc-tangent'
      });
    }
    return out;
  }

  // Exact 1D root-finder for Herisse & Pepy (2013) CS_{-a}CS_{+a}C reflections.
  // Both p0 and p1 lie in the wider-turn half-plane; the vehicle dips into the
  // tighter-turn half-plane and reflects symmetrically with line angles -alpha and +alpha.
  function solveMode1Reflection(p0, p1, rLo, rUp, yb = 0) {
    if (Math.abs(rLo - rUp) < 1e-7) return [];
    // Normalize so wider-turn region is y >= 0 (radius rWide) and tighter is y <= 0 (rTight).
    const flip = rUp < rLo;
    const rTight = flip ? rUp : rLo;
    const rWide = flip ? rLo : rUp;
    const q0 = flip
      ? { x: p0.x, y: yb - p0.y, th: -p0.th }
      : { x: p0.x, y: p0.y - yb, th: p0.th };
    const q1 = flip
      ? { x: p1.x, y: yb - p1.y, th: -p1.th }
      : { x: p1.x, y: p1.y - yb, th: p1.th };

    if (q0.y < -1e-5 || q1.y < -1e-5) return [];

    // k = (cTight - cWide) / cTight = 1 - rTight / rWide in (0, 1)
    const k = 1 - rTight / rWide;

    function thetaSForAlpha(alpha, um) {
      const A = Math.sin(alpha);
      const B = k * Math.cos(alpha);
      const R = Math.hypot(A, B);
      if (R < k - 1e-12) return null;
      const val = Math.max(-1, Math.min(1, k / R));
      const psi = Math.atan2(B, A);
      const as = Math.asin(val);
      if (um > 0) {
        const ths = as - psi;
        return (ths > 1e-8 && ths < alpha - 1e-8) ? ths : null;
      } else {
        const ths = PI - as - psi;
        return (ths > alpha + 1e-8 && ths < PI - 1e-8) ? ths : null;
      }
    }

    function evalRefl(alpha, u0, um, uf) {
      const ths = thetaSForAlpha(alpha, um);
      if (ths === null) return null;
      const sa = Math.sin(alpha), ca = Math.cos(alpha);
      const st = Math.sin(ths), ct = Math.cos(ths);

      let phi0 = mod2pi(u0 * (-alpha - q0.th));
      if (phi0 > TWO_PI - 1e-8) phi0 = 0;
      const b0 = segmentYBounds(q0.x, q0.y, q0.th, u0 > 0 ? 'L' : 'R', phi0 * rWide, rWide);
      if (b0.ymin < -1e-5) return null;

      let phif = mod2pi(uf * (q1.th - alpha));
      if (phif > TWO_PI - 1e-8) phif = 0;
      const x2 = q1.x - uf * rWide * (Math.sin(q1.th) - sa);
      const y2 = q1.y - uf * rWide * (-Math.cos(q1.th) + ca);
      const bf = segmentYBounds(x2, y2, alpha, uf > 0 ? 'L' : 'R', phif * rWide, rWide);
      if (bf.ymin < -1e-5) return null;

      let ym, dxMid, arcMidLen;
      if (um > 0) {
        ym = rWide * (ct - ca);
        dxMid = 2 * rWide * (sa - st) + 2 * rTight * st;
        arcMidLen = 2 * rWide * (alpha - ths) + 2 * rTight * ths;
      } else {
        ym = rWide * (ca - ct);
        dxMid = 2 * rWide * (st - sa) - 2 * rTight * st;
        arcMidLen = 2 * rWide * (ths - alpha) + 2 * rTight * (PI - ths);
      }

      const L1 = (b0.y1 - ym) / sa;
      const L2 = (y2 - ym) / sa;
      if (L1 < -1e-6 || L2 < -1e-6) return null;
      const L1c = Math.max(0, L1), L2c = Math.max(0, L2);
      const xEnd = b0.x1 + L1c * ca + dxMid + L2c * ca;
      const residual = xEnd - x2;
      const totalLen = phi0 * rWide + L1c + arcMidLen + L2c + phif * rWide;
      return {
        residual, totalLen, alpha, ths, phi0, phif, L1: L1c, L2: L2c,
        x1: b0.x1, y1: b0.y1, x2, y2, ym, u0, um, uf
      };
    }

    const wideReg = flip ? 'lower' : 'upper';
    const tightReg = flip ? 'upper' : 'lower';

    function buildSegments(sol) {
      const { alpha, ths, phi0, phif, L1, L2, u0, um, uf } = sol;
      const raw = [];
      let x = q0.x, y = q0.y, th = q0.th;

      function pushSeg(letter, len, r, reg) {
        const b = segmentYBounds(x, y, th, letter, len, r);
        if (len > 1e-6) {
          raw.push({ letter, length: len, r, reg, x0: x, y0: y, th0: th, x1: b.x1, y1: b.y1, th1: b.th1 });
        }
        x = b.x1; y = b.y1; th = b.th1;
      }

      const l0 = u0 > 0 ? 'L' : 'R';
      const lm = um > 0 ? 'L' : 'R';
      const lf = uf > 0 ? 'L' : 'R';

      pushSeg(l0, phi0 * rWide, rWide, wideReg);
      th = -alpha;
      pushSeg('S', L1, rWide, wideReg);
      const dOuter = um > 0 ? (alpha - ths) : (ths - alpha);
      const dInner = um > 0 ? (2 * ths) : (2 * (PI - ths));
      pushSeg(lm, dOuter * rWide, rWide, wideReg);
      const c1 = { x, y: 0, th: -ths };
      pushSeg(lm, dInner * rTight, rTight, tightReg);
      const c2 = { x, y: 0, th: ths };
      pushSeg(lm, dOuter * rWide, rWide, wideReg);
      th = alpha;
      pushSeg('S', L2, rWide, wideReg);
      pushSeg(lf, phif * rWide, rWide, wideReg);

      // Unflip back to world coordinates
      const segs = raw.map((s) => {
        if (!flip) {
          return {
            letter: s.letter, length: s.length, r: s.r, v: 1, region: s.reg,
            x0: s.x0, y0: s.y0 + yb, th0: s.th0,
            x1: s.x1, y1: s.y1 + yb, th1: s.th1
          };
        }
        const fLet = s.letter === 'L' ? 'R' : (s.letter === 'R' ? 'L' : 'S');
        return {
          letter: fLet, length: s.length, r: s.r, v: 1, region: s.reg,
          x0: s.x0, y0: yb - s.y0, th0: -s.th0,
          x1: s.x1, y1: yb - s.y1, th1: -s.th1
        };
      });

      const crossings = [
        { x: c1.x, y: yb, th: wrapPi(flip ? -c1.th : c1.th), kind: 'C' },
        { x: c2.x, y: yb, th: wrapPi(flip ? -c2.th : c2.th), kind: 'C' }
      ];

      const lhs = Math.sin(ths) * Math.sin(alpha);
      const rhs = k * (1 - Math.cos(ths) * Math.cos(alpha));
      return {
        segs,
        length: sol.totalLen,
        time: sol.totalLen,
        crossings,
        tag: 'mode1-reflection',
        meta: {
          alpha,
          thetaS: ths,
          reflectionResidual: Math.abs(lhs - rhs),
          isReflection: true
        }
      };
    }

    const results = [];
    const N = 160;
    const alphas = [];
    for (let i = 0; i <= N; i++) alphas.push(1e-3 + (PI - 2e-3) * i / N);

    for (const u0 of [1, -1]) {
      for (const um of [1, -1]) {
        for (const uf of [1, -1]) {
          let prev = null;
          for (const a of alphas) {
            const cur = evalRefl(a, u0, um, uf);
            if (cur && prev) {
              // Guard against mod2pi wrap discontinuity in phi0 or phif
              const continuous = Math.abs(cur.phi0 - prev.phi0) < 1.5 && Math.abs(cur.phif - prev.phif) < 1.5;
              if (continuous && prev.residual * cur.residual <= 0) {
                let lo = prev.alpha, hi = cur.alpha, flo = prev.residual;
                for (let iter = 0; iter < 50; iter++) {
                  const mid = 0.5 * (lo + hi);
                  const vm = evalRefl(mid, u0, um, uf);
                  if (!vm) break;
                  if (flo * vm.residual <= 0) hi = mid;
                  else { lo = mid; flo = vm.residual; }
                }
                const sol = evalRefl(0.5 * (lo + hi), u0, um, uf);
                if (sol && Math.abs(sol.residual) < 1e-5) {
                  results.push(buildSegments(sol));
                }
              }
            }
            prev = cur;
          }
        }
      }
    }
    results.sort((a, b) => a.length - b.length);
    return results;
  }

  // Exact 1D root-finder for Sanfelice & Frazzoli (2008) generalized-Snell CLCLC
  // paths (plus exact orthogonal straight crossings C L_perp C).
  function solveMode2Clclc(p0, p1, vUp, vLo, omega = 1, yb = 0) {
    if ((p0.y - yb) * (p1.y - yb) > 1e-9) return [];
    const flip = p0.y < yb;
    const va = flip ? vLo : vUp;
    const vb = flip ? vUp : vLo;
    const ra = va / omega;
    const rb = vb / omega;
    const regA = flip ? 'lower' : 'upper';
    const regB = flip ? 'upper' : 'lower';
    const q0 = flip
      ? { x: p0.x, y: yb - p0.y, th: -p0.th }
      : { x: p0.x, y: p0.y - yb, th: p0.th };
    const q1 = flip
      ? { x: p1.x, y: yb - p1.y, th: -p1.th }
      : { x: p1.x, y: p1.y - yb, th: p1.th };

    function evalClclc(gamma1, u0, uf) {
      const sg1 = Math.sin(gamma1);
      const sg2 = (vb / va) * sg1;
      if (Math.abs(sg2) >= 1 - 1e-9) return null;
      const gamma2 = Math.asin(sg2);
      const psi1 = gamma1 - HALF_PI;
      const psi2 = gamma2 - HALF_PI;
      const psiStar = 0.5 * (psi1 + psi2);

      let phi0 = mod2pi(u0 * (psi1 - q0.th));
      if (phi0 > TWO_PI - 1e-8) phi0 = 0;
      const b0 = segmentYBounds(q0.x, q0.y, q0.th, u0 > 0 ? 'L' : 'R', phi0 * ra, ra);
      if (b0.ymin < -1e-5) return null;

      let phif = mod2pi(uf * (q1.th - psi2));
      if (phif > TWO_PI - 1e-8) phif = 0;
      const x3 = q1.x - uf * rb * (Math.sin(q1.th) - Math.sin(psi2));
      const y3 = q1.y - uf * rb * (-Math.cos(q1.th) + Math.cos(psi2));
      const bf = segmentYBounds(x3, y3, psi2, uf > 0 ? 'L' : 'R', phif * rb, rb);
      if (bf.ymax > 1e-5) return null;

      const dpsi = psi2 - psi1;
      let um = 0, dxm1 = 0, dym1 = 0, dxm2 = 0, dym2 = 0, d1 = 0, d2 = 0;
      if (Math.abs(dpsi) >= 1e-11) {
        um = dpsi > 0 ? 1 : -1;
        d1 = Math.abs(psiStar - psi1);
        d2 = Math.abs(psi2 - psiStar);
        dxm1 = um * ra * (Math.sin(psiStar) - Math.sin(psi1));
        dym1 = um * ra * (-Math.cos(psiStar) + Math.cos(psi1));
        dxm2 = um * rb * (Math.sin(psi2) - Math.sin(psiStar));
        dym2 = um * rb * (-Math.cos(psi2) + Math.cos(psiStar));
      }
      const ym1 = -dym1;
      const ym2 = dym2;
      if (ym1 < -1e-6 || ym2 > 1e-6) return null;

      const L1 = (ym1 - b0.y1) / Math.sin(psi1);
      const L2 = (y3 - ym2) / Math.sin(psi2);
      if (L1 < -1e-6 || L2 < -1e-6) return null;
      const L1c = Math.max(0, L1), L2c = Math.max(0, L2);

      const xEnd = b0.x1 + L1c * Math.cos(psi1) + dxm1 + dxm2 + L2c * Math.cos(psi2);
      const residual = xEnd - x3;
      const totalTime = phi0 / omega + L1c / va + (d1 + d2) / omega + L2c / vb + phif / omega;
      const totalLen = phi0 * ra + L1c + d1 * ra + d2 * rb + L2c + phif * rb;
      return {
        residual, totalTime, totalLen, gamma1, gamma2, psi1, psiStar, psi2,
        phi0, phif, L1: L1c, L2: L2c, d1, d2, um, u0, uf
      };
    }

    function buildSegments(sol) {
      const { psi1, psiStar, psi2, phi0, phif, L1, L2, d1, d2, um, u0, uf } = sol;
      const raw = [];
      let x = q0.x, y = q0.y, th = q0.th;

      function pushSeg(letter, len, r, v, reg) {
        const b = segmentYBounds(x, y, th, letter, len, r);
        if (len > 1e-6) {
          raw.push({ letter, length: len, r, v, reg, x0: x, y0: y, th0: th, x1: b.x1, y1: b.y1, th1: b.th1 });
        }
        x = b.x1; y = b.y1; th = b.th1;
      }

      pushSeg(u0 > 0 ? 'L' : 'R', phi0 * ra, ra, va, regA);
      th = psi1;
      pushSeg('S', L1, ra, va, regA);
      let crossing;
      if (um !== 0) {
        const lm = um > 0 ? 'L' : 'R';
        pushSeg(lm, d1 * ra, ra, va, regA);
        crossing = { x, y: 0, th: psiStar, kind: 'C' };
        pushSeg(lm, d2 * rb, rb, vb, regB);
      } else {
        crossing = { x, y: 0, th: psiStar, kind: 'S' };
      }
      th = psi2;
      pushSeg('S', L2, rb, vb, regB);
      pushSeg(uf > 0 ? 'L' : 'R', phif * rb, rb, vb, regB);

      const segs = raw.map((s) => {
        if (!flip) {
          return {
            letter: s.letter, length: s.length, r: s.r, v: s.v, region: s.reg,
            x0: s.x0, y0: s.y0 + yb, th0: s.th0,
            x1: s.x1, y1: s.y1 + yb, th1: s.th1
          };
        }
        const fLet = s.letter === 'L' ? 'R' : (s.letter === 'R' ? 'L' : 'S');
        return {
          letter: fLet, length: s.length, r: s.r, v: s.v, region: s.reg,
          x0: s.x0, y0: yb - s.y0, th0: -s.th0,
          x1: s.x1, y1: yb - s.y1, th1: -s.th1
        };
      });

      const worldCross = {
        x: crossing.x,
        y: yb,
        th: wrapPi(flip ? -crossing.th : crossing.th),
        kind: crossing.kind
      };

      // Sanfelice & Frazzoli Eq. (6) refraction angles from normal to boundary
      const th1SF = HALF_PI - psi1;
      const th2SF = HALF_PI - psi2;
      const thsSF = HALF_PI - psiStar;
      let refractionResidual = 0;
      if (Math.abs(Math.sin(th1SF)) > 1e-6 && Math.abs(Math.sin(th2SF)) > 1e-6 && Math.abs(Math.sin(thsSF)) > 1e-6) {
        const cot = (a) => Math.cos(a) / Math.sin(a);
        const eq6 = (1 + cot(th2SF) * cot(thsSF)) / (1 + cot(th1SF) * cot(thsSF));
        refractionResidual = Math.abs(eq6 - va / vb);
      }

      return {
        segs,
        length: sol.totalLen,
        time: sol.totalTime,
        crossings: [worldCross],
        tag: um === 0 ? 'mode2-orthogonal' : 'mode2-clclc',
        meta: {
          incidenceDeg: Math.abs(sol.gamma1) * 180 / PI,
          refractionDeg: Math.abs(sol.gamma2) * 180 / PI,
          crossingFromNormalDeg: Math.abs(0.5 * (sol.gamma1 + sol.gamma2)) * 180 / PI,
          refractionResidual,
          orthogonalCrossing: Math.abs(sol.gamma1) < 1e-3 && Math.abs(sol.gamma2) < 1e-3,
          isRefraction: true
        }
      };
    }

    let gmax = HALF_PI - 1e-3;
    if (vb > va) gmax = Math.min(gmax, Math.asin(va / vb) - 1e-3);

    const results = [];
    const N = 160;
    const gs = [];
    for (let i = 0; i <= N; i++) gs.push(-gmax + 2 * gmax * i / N);

    for (const u0 of [1, -1]) {
      for (const uf of [1, -1]) {
        // Explicit orthogonal check (gamma1 = 0)
        const orth = evalClclc(0, u0, uf);
        if (orth && Math.abs(orth.residual) < 1e-4) {
          results.push(buildSegments(orth));
        }

        let prev = null;
        for (const g of gs) {
          const cur = evalClclc(g, u0, uf);
          if (cur && prev) {
            const continuous = Math.abs(cur.phi0 - prev.phi0) < 1.5 && Math.abs(cur.phif - prev.phif) < 1.5;
            if (continuous && prev.residual * cur.residual <= 0) {
              let lo = prev.gamma1, hi = cur.gamma1, flo = prev.residual;
              for (let iter = 0; iter < 50; iter++) {
                const mid = 0.5 * (lo + hi);
                const vm = evalClclc(mid, u0, uf);
                if (!vm) break;
                if (flo * vm.residual <= 0) hi = mid;
                else { lo = mid; flo = vm.residual; }
              }
              const sol = evalClclc(0.5 * (lo + hi), u0, uf);
              if (sol && Math.abs(sol.residual) < 1e-5) {
                results.push(buildSegments(sol));
              }
            }
          }
          prev = cur;
        }
      }
    }
    results.sort((a, b) => a.time - b.time);
    return results;
  }

  // Standard Nelder-Mead simplex minimizer for 2D/4D Bellman boundary refinement.
  function nelderMead(f, x0, steps, iters = 160, tol = 1e-10) {
    const n = x0.length;
    const simplex = [x0.slice()];
    for (let i = 0; i < n; i++) {
      const pt = x0.slice();
      pt[i] += steps[i];
      simplex.push(pt);
    }
    const vals = simplex.map(f);

    for (let iter = 0; iter < iters; iter++) {
      // Sort vertices by value
      const idx = Array.from({ length: n + 1 }, (_, i) => i).sort((a, b) => vals[a] - vals[b]);
      const sSorted = idx.map((i) => simplex[i]);
      const vSorted = idx.map((i) => vals[i]);
      for (let i = 0; i <= n; i++) { simplex[i] = sSorted[i]; vals[i] = vSorted[i]; }

      if (vals[n] - vals[0] < tol) break;

      const centroid = new Array(n).fill(0);
      for (let i = 0; i < n; i++) {
        for (let j = 0; j < n; j++) centroid[j] += simplex[i][j] / n;
      }

      const xr = centroid.map((c, j) => c + (c - simplex[n][j]));
      const vr = f(xr);
      if (vr >= vals[0] && vr < vals[n - 1]) {
        simplex[n] = xr; vals[n] = vr;
      } else if (vr < vals[0]) {
        const xe = centroid.map((c, j) => c + 2 * (xr[j] - c));
        const ve = f(xe);
        if (ve < vr) { simplex[n] = xe; vals[n] = ve; }
        else { simplex[n] = xr; vals[n] = vr; }
      } else {
        const xc = centroid.map((c, j) => c + 0.5 * (simplex[n][j] - c));
        const vc = f(xc);
        if (vc < vals[n]) {
          simplex[n] = xc; vals[n] = vc;
        } else {
          for (let i = 1; i <= n; i++) {
            simplex[i] = simplex[0].map((v, j) => v + 0.5 * (simplex[i][j] - v));
            vals[i] = f(simplex[i]);
          }
        }
      }
    }
    return { x: simplex[0], val: vals[0] };
  }

  // Collect exact boundary intersections along rays/turning circles from a pose
  // and along unconstrained Dubins candidates to seed narrow feasible windows.
  function poseBoundaryHits(p, r, side, dir, yb) {
    // dir = +1: forward from p leaving `side`; dir = -1: backward from p entering `side`.
    const hits = [];
    const wantSign = -dir * side; // desired sign of sin(th) at y = yb
    const sTh = Math.sin(p.th), cTh = Math.cos(p.th);
    if (wantSign * sTh > 1e-6) {
      const dist = dir * (yb - p.y) / sTh;
      if (dist >= -1e-6) {
        hits.push([p.x + dir * Math.max(0, dist) * cTh, wrapPi(p.th)]);
      }
    }
    for (const u of [1, -1]) {
      const cx = p.x - u * r * sTh;
      const cy = p.y + u * r * cTh;
      const dy = yb - cy;
      if (Math.abs(dy) <= r + 1e-9) {
        const dx = Math.sqrt(Math.max(0, r * r - dy * dy));
        for (const sx of [-1, 1]) {
          const xh = cx + sx * dx;
          const thh = wrapPi(Math.atan2(dy, sx * dx) + u * HALF_PI);
          if (wantSign * Math.sin(thh) >= -1e-5) hits.push([xh, thh]);
        }
      }
    }
    return hits;
  }

  function unconstrainedCrossings(p0, p1, radii, yb) {
    const out1 = [], out2 = [];
    const dx = p1.x - p0.x, dy = p1.y - p0.y, dist = Math.hypot(dx, dy);
    const theta = Math.atan2(dy, dx);
    for (const r of radii) {
      if (r <= 1e-9) continue;
      const cands = DubinsCore.candidates(mod2pi(p0.th - theta), mod2pi(p1.th - theta), dist / r);
      for (const word of Object.keys(cands)) {
        const segs = dubinsToSegments(p0, { word, tpq: cands[word] }, r, 1, 'upper');
        const pts = sampleSegments(segs, Math.max(0.04, 0.08 * r));
        const xs = [];
        for (let i = 1; i < pts.length; i++) {
          const a = pts[i - 1], b = pts[i];
          const ya = a.y - yb, yb1 = b.y - yb;
          if ((ya > 0 && yb1 <= 0) || (ya < 0 && yb1 >= 0)) {
            const f = Math.abs(yb1 - ya) > 1e-12 ? -ya / (yb1 - ya) : 0.5;
            const xc = a.x + f * (b.x - a.x);
            const thc = wrapPi(a.th + f * wrapPi(b.th - a.th));
            if (!xs.length || Math.hypot(xc - xs[xs.length - 1][0], wrapPi(thc - xs[xs.length - 1][1])) > 1e-3) {
              xs.push([xc, thc]);
            }
          }
        }
        if (xs.length === 1) out1.push(xs[0]);
        else if (xs.length === 2) out2.push([xs[0][0], xs[0][1], xs[1][0], xs[1][1]]);
        else if (xs.length > 2) {
          out1.push(xs[0], xs[xs.length - 1]);
          out2.push([xs[0][0], xs[0][1], xs[xs.length - 1][0], xs[xs.length - 1][1]]);
        }
      }
    }
    return { out1, out2 };
  }

  // General 1-crossing Bellman solver over boundary crossing state (xs, ths).
  function solve1CrossBellman(p0, p1, rUp, rLo, vUp, vLo, yb = 0, extraSeeds = [], forceS0 = null) {
    const s0 = forceS0 !== null ? forceS0 : (p0.y >= yb ? 1 : -1);
    const s1 = -s0;
    const r0 = s0 > 0 ? rUp : rLo;
    const v0 = s0 > 0 ? vUp : vLo;
    const r1 = s1 > 0 ? rUp : rLo;
    const v1 = s1 > 0 ? vUp : vLo;
    const reg0 = s0 > 0 ? 'upper' : 'lower';
    const reg1 = s1 > 0 ? 'upper' : 'lower';

    function obj(z) {
      const xs = z[0], ths = z[1];
      if (s0 * Math.sin(ths) > 1e-5) return 1e9;
      const ps = { x: xs, y: yb, th: ths };
      const a = dubinsInHalfPlane(p0, ps, r0, s0, yb);
      if (!a) return 1e9;
      const b = dubinsInHalfPlane(ps, p1, r1, s1, yb);
      if (!b) return 1e9;
      return a.length / v0 + b.length / v1;
    }

    const pad = 2 * Math.max(r0, r1) + 1;
    const xmin = Math.min(p0.x, p1.x) - pad;
    const xmax = Math.max(p0.x, p1.x) + pad;

    const scored = [];
    const nx = 48, nt = 32;
    for (let ix = 0; ix < nx; ix++) {
      const xs = xmin + (xmax - xmin) * ix / (nx - 1);
      for (let it = 0; it < nt; it++) {
        const ths = s0 > 0
          ? (-PI + PI * (it + 0.5) / nt)
          : (PI * (it + 0.5) / nt);
        const val = obj([xs, ths]);
        if (val < 1e8) scored.push({ val, z: [xs, ths] });
      }
    }
    const autoSeeds = [
      ...extraSeeds,
      ...poseBoundaryHits(p0, r0, s0, 1, yb),
      ...poseBoundaryHits(p1, r1, s1, -1, yb),
      ...unconstrainedCrossings(p0, p1, [r0, r1, 0.5 * (r0 + r1)], yb).out1,
    ];
    for (const s of autoSeeds) {
      const val = obj(s);
      if (val < 1e8) scored.push({ val, z: s });
    }
    scored.sort((a, b) => a.val - b.val);

    // Keep spatially distinct top seeds
    const seeds = [];
    for (const item of scored) {
      if (seeds.length >= 12) break;
      const dup = seeds.some((u) => Math.hypot(u.z[0] - item.z[0], u.z[1] - item.z[1]) < 0.25);
      if (!dup) seeds.push(item);
    }

    let best = null;
    for (const seed of seeds) {
      const rA = nelderMead(obj, seed.z, [(xmax - xmin) / 20, 0.25], 160, 1e-10);
      const rB = nelderMead(obj, rA.x, [0.05, 0.03], 120, 1e-12);
      if (rB.val < 1e8 && (!best || rB.val < best.val)) best = rB;
    }
    if (!best) return null;

    // Rebuild from the exact optimizer state: rewrapping the angle can flip a
    // tangential piece into a full loop.
    const ps = { x: best.x[0], y: yb, th: best.x[1] };
    const a = dubinsInHalfPlane(p0, ps, r0, s0, yb);
    const b = dubinsInHalfPlane(ps, p1, r1, s1, yb);
    if (!a || !b) return null;

    const segs = [
      ...dubinsToSegments(p0, a, r0, v0, reg0),
      ...dubinsToSegments(ps, b, r1, v1, reg1)
    ];
    let length = 0, time = 0;
    for (const s of segs) { length += s.length; time += s.length / s.v; }
    const lastA = segs.findLast ? segs.findLast((s) => s.region === reg0) : segs.filter((s) => s.region === reg0).pop();
    const kind = lastA && lastA.letter === 'S' ? 'S' : 'C';
    return {
      segs,
      length,
      time,
      crossings: [{ x: ps.x, y: yb, th: wrapPi(ps.th), kind }],
      tag: 'bellman-1cross'
    };
  }

  // General 2-crossing Bellman solver for start and goal in the same half-plane.
  function solve2CrossBellman(p0, p1, rUp, rLo, vUp, vLo, yb = 0, extraSeeds = [], forceSa = null, fast = false) {
    const sa = forceSa !== null ? forceSa : (p0.y >= yb ? 1 : -1);
    const sb = -sa;
    const ra = sa > 0 ? rUp : rLo;
    const va = sa > 0 ? vUp : vLo;
    const rb = sb > 0 ? rUp : rLo;
    const vb = sb > 0 ? vUp : vLo;
    const regA = sa > 0 ? 'upper' : 'lower';
    const regB = sb > 0 ? 'upper' : 'lower';

    function obj(z) {
      const x1 = z[0], th1 = z[1], x2 = z[2], th2 = z[3];
      if (sa * Math.sin(th1) > 1e-5 || sa * Math.sin(th2) < -1e-5) return 1e9;
      const ps1 = { x: x1, y: yb, th: th1 };
      const ps2 = { x: x2, y: yb, th: th2 };
      const a = dubinsInHalfPlane(p0, ps1, ra, sa, yb);
      if (!a) return 1e9;
      const m = dubinsInHalfPlane(ps1, ps2, rb, sb, yb);
      if (!m) return 1e9;
      const b = dubinsInHalfPlane(ps2, p1, ra, sa, yb);
      if (!b) return 1e9;
      return a.length / va + m.length / vb + b.length / va;
    }

    const rawSeeds = extraSeeds.slice();
    const xm = 0.5 * (p0.x + p1.x);
    const span = Math.max(2, Math.abs(p1.x - p0.x));

    // Tight-turn dip seeds (key for Mode 1 reflections and short dips)
    for (const off of [-0.35 * span, 0, 0.35 * span]) {
      const xc = xm + off;
      for (const ang of [0.45, 0.95, 1.35]) {
        const sAng = rb * Math.sin(ang);
        if (sa > 0) {
          rawSeeds.push([xc - sAng, -ang, xc + sAng, ang]);
          rawSeeds.push([xc + sAng, -(PI - ang), xc - sAng, PI - ang]);
        } else {
          rawSeeds.push([xc - sAng, ang, xc + sAng, -ang]);
          rawSeeds.push([xc + sAng, PI - ang, xc - sAng, -(PI - ang)]);
        }
      }
    }

    // Fast-region highway detour seeds (key for Mode 2 fast-region excursions)
    const dirX = p1.x >= p0.x ? 1 : -1;
    const fracs = [[0.15, 0.85], [0.28, 0.72], [0.06, 0.94], [0.4, 0.6]];
    for (const [f1, f2] of fracs) {
      const x1 = p0.x + f1 * (p1.x - p0.x);
      const x2 = p0.x + f2 * (p1.x - p0.x);
      for (const tilt of [0.35, 0.75, 1.15]) {
        const th1 = sa > 0
          ? (dirX > 0 ? -tilt : -(PI - tilt))
          : (dirX > 0 ? tilt : (PI - tilt));
        const th2 = sa > 0
          ? (dirX > 0 ? tilt : (PI - tilt))
          : (dirX > 0 ? -tilt : -(PI - tilt));
        rawSeeds.push([x1, th1, x2, th2]);
      }
    }

    const uCross = unconstrainedCrossings(p0, p1, [ra, rb, 0.5 * (ra + rb)], yb);
    for (const z of uCross.out2) rawSeeds.push(z);
    const hits0 = poseBoundaryHits(p0, ra, sa, 1, yb);
    const hits1 = poseBoundaryHits(p1, ra, sa, -1, yb);
    for (const h0 of hits0) {
      for (const h1 of hits1) {
        rawSeeds.push([h0[0], h0[1], h1[0], h1[1]]);
      }
      // Also pair each exit hit with a symmetric re-entry turn in region B
      const thExit = h0[1];
      const thRet = wrapPi(-thExit);
      const dxTurn = 2 * rb * Math.sin(Math.abs(thExit));
      for (const sgn of [-1, 1]) {
        rawSeeds.push([h0[0], thExit, h0[0] + sgn * dxTurn, thRet]);
      }
    }
    for (const h1 of hits1) {
      const thRet = h1[1];
      const thExit = wrapPi(-thRet);
      const dxTurn = 2 * rb * Math.sin(Math.abs(thRet));
      for (const sgn of [-1, 1]) {
        rawSeeds.push([h1[0] + sgn * dxTurn, thExit, h1[0], thRet]);
      }
    }

    // Deterministic global samples of the two crossing states.
    let state = 11;
    const uni = (a, b) => {
      state = (state * 48271) % 2147483647;
      return a + (b - a) * state / 2147483647;
    };
    const pad = 2 * Math.max(ra, rb) + 1;
    const xmin = Math.min(p0.x, p1.x) - pad, xmax = Math.max(p0.x, p1.x) + pad;
    for (let i = 0; i < (fast ? 0 : 1500); i++) {
      const a1 = uni(0, PI), a2 = uni(0, PI);
      rawSeeds.push([uni(xmin, xmax), sa > 0 ? -a1 : a1, uni(xmin, xmax), sa > 0 ? a2 : -a2]);
    }

    // Pin one crossing to an exact arc or straight hit and sample the other.
    for (let i = 0; i < (fast ? 0 : 100); i++) {
      const x = uni(xmin, xmax), a = uni(0, PI);
      for (const h0 of hits0) rawSeeds.push([h0[0], h0[1], x, sa > 0 ? a : -a]);
      for (const h1 of hits1) rawSeeds.push([x, sa > 0 ? -a : a, h1[0], h1[1]]);
    }

    const scored = [];
    for (const z of rawSeeds) {
      const val = obj(z);
      if (val < 1e8) scored.push({ val, z });
    }
    scored.sort((a, b) => a.val - b.val);

    const seeds = [];
    for (const item of scored) {
      if (seeds.length >= 16) break;
      const dup = seeds.some((u) => {
        const d2 = (u.z[0] - item.z[0]) ** 2 + (u.z[2] - item.z[2]) ** 2 +
                   (u.z[1] - item.z[1]) ** 2 + (u.z[3] - item.z[3]) ** 2;
        return d2 < 0.2;
      });
      if (!dup) seeds.push(item);
    }

    let best = null;
    for (const seed of seeds) {
      const rA = nelderMead(obj, seed.z, [0.45, 0.28, 0.45, 0.28], 190, 1e-9);
      const rB = nelderMead(obj, rA.x, [0.06, 0.04, 0.06, 0.04], 150, 1e-11);
      if (rB.val < 1e8 && (!best || rB.val < best.val)) best = rB;
    }
    if (!best) return null;

    const ps1 = { x: best.x[0], y: yb, th: best.x[1] };
    const ps2 = { x: best.x[2], y: yb, th: best.x[3] };
    const a = dubinsInHalfPlane(p0, ps1, ra, sa, yb);
    const m = dubinsInHalfPlane(ps1, ps2, rb, sb, yb);
    const b = dubinsInHalfPlane(ps2, p1, ra, sa, yb);
    if (!a || !m || !b) return null;

    const segs = [
      ...dubinsToSegments(p0, a, ra, va, regA),
      ...dubinsToSegments(ps1, m, rb, vb, regB),
      ...dubinsToSegments(ps2, b, ra, va, regA)
    ];
    let length = 0, time = 0;
    for (const s of segs) { length += s.length; time += s.length / s.v; }
    return {
      segs,
      length,
      time,
      crossings: [
        { x: ps1.x, y: yb, th: wrapPi(ps1.th), kind: 'C' },
        { x: ps2.x, y: yb, th: wrapPi(ps2.th), kind: 'C' }
      ],
      tag: 'bellman-2cross'
    };
  }

  // Format segment sequence into human-readable word with "|" at region changes
  // and canonical paper-style type (merging identical adjacent letters across "|").
  function formatWords(segs) {
    if (!segs.length) return { word: '(zero)', cleanWord: '(zero)', paperType: '(zero)' };
    const filtered = segs.filter((s) => s.length > 1e-3);
    if (!filtered.length) return { word: '(zero)', cleanWord: '(zero)', paperType: '(zero)' };

    // Detailed word showing "|" where the region changes
    const parts = [];
    for (let i = 0; i < filtered.length; i++) {
      if (i > 0 && filtered[i].region !== filtered[i - 1].region) parts.push('|');
      parts.push(filtered[i].letter);
    }
    const word = parts.join('');

    // Merged control sequence (consecutive identical letters combined)
    const merged = [];
    for (const s of filtered) {
      if (!merged.length || merged[merged.length - 1] !== s.letter) merged.push(s.letter);
    }
    const cleanWord = merged.join('');
    const paperType = merged.map((c) => (c === 'S' ? 'S' : 'C')).join('');
    return { word, cleanWord, paperType };
  }

  // Sample segments into a dense polyline [{x, y, th, region, s, t}]
  function sampleSegments(segs, step = 0.05) {
    if (!segs.length) return [];
    const pts = [{ x: segs[0].x0, y: segs[0].y0, th: segs[0].th0, region: segs[0].region, s: 0, t: 0 }];
    let sAcc = 0, tAcc = 0;
    for (const seg of segs) {
      const n = Math.max(2, Math.ceil(seg.length / step));
      const ds = seg.length / n;
      let x = seg.x0, y = seg.y0, th = seg.th0;
      const sgn = seg.letter === 'L' ? 1 : (seg.letter === 'R' ? -1 : 0);
      for (let k = 0; k < n; k++) {
        if (sgn === 0) {
          x += ds * Math.cos(th);
          y += ds * Math.sin(th);
        } else {
          const dth = sgn * ds / seg.r;
          x += sgn * seg.r * (Math.sin(th + dth) - Math.sin(th));
          y += sgn * seg.r * (-Math.cos(th + dth) + Math.cos(th));
          th += dth;
        }
        sAcc += ds;
        tAcc += ds / seg.v;
        pts.push({ x, y, th, region: seg.region, s: sAcc, t: tAcc });
      }
    }
    return pts;
  }

  // Enrich a solution with refraction/reflection diagnostics when not already set.
  function annotateMeta(sol, mode, rUp, rLo, vUp, vLo) {
    const meta = sol.meta ? { ...sol.meta } : {};
    const segs = sol.segs.filter((s) => s.length > 1e-3);

    if (mode === 'speed' && sol.crossings.length === 1 && !meta.isRefraction) {
      // Find straight segments or inflection angles immediately before and after the crossing
      let crossIdx = -1;
      for (let i = 1; i < segs.length; i++) {
        if (segs[i].region !== segs[i - 1].region) { crossIdx = i; break; }
      }
      if (crossIdx > 0) {
        const before = segs[crossIdx - 1];
        const after = segs[crossIdx];
        const thCross = sol.crossings[0].th;
        // Angle from vertical normal (-pi/2 or +pi/2)
        const crossFromNormal = Math.abs(Math.atan2(Math.cos(thCross), Math.abs(Math.sin(thCross)))) * 180 / PI;
        meta.crossingFromNormalDeg = crossFromNormal;
        if (before.letter === 'S' && after.letter === 'S') {
          meta.orthogonalCrossing = crossFromNormal < 1.0;
        } else {
          // Incidence/refraction angles are start of crossing arc in reg0 and end of crossing arc in reg1
          const psi1 = before.th0;
          const psi2 = after.th1;
          const g1 = Math.abs(Math.atan2(Math.cos(psi1), Math.abs(Math.sin(psi1))));
          const g2 = Math.abs(Math.atan2(Math.cos(psi2), Math.abs(Math.sin(psi2))));
          meta.incidenceDeg = g1 * 180 / PI;
          meta.refractionDeg = g2 * 180 / PI;
          const th1SF = HALF_PI - psi1;
          const th2SF = HALF_PI - psi2;
          const thsSF = HALF_PI - thCross;
          const va = before.v, vb = after.v;
          if (Math.abs(Math.sin(th1SF)) > 1e-4 && Math.abs(Math.sin(th2SF)) > 1e-4 && Math.abs(Math.sin(thsSF)) > 1e-4) {
            const cot = (a) => Math.cos(a) / Math.sin(a);
            const eq6 = (1 + cot(th2SF) * cot(thsSF)) / (1 + cot(th1SF) * cot(thsSF));
            meta.refractionResidual = Math.abs(eq6 - va / vb);
          }
          meta.isRefraction = true;
        }
      }
    }
    return meta;
  }

  function finalize(sol, mode, rUp, rLo, vUp, vLo) {
    if (!sol) return null;
    const words = formatWords(sol.segs);
    const points = sampleSegments(sol.segs, 0.05);
    const meta = annotateMeta(sol, mode, rUp, rLo, vUp, vLo);
    return {
      ...sol,
      ...words,
      cost: mode === 'curvature' ? sol.length : sol.time,
      points,
      meta
    };
  }

  // Main unified solver.
  // params:
  //   mode: 'curvature' | 'speed'
  //   start: {x, y, th}, goal: {x, y, th}
  //   yb: boundary height (default 0)
  //   Mode 'curvature': rLo (y < yb), rUp (y > yb)
  //   Mode 'speed': vUp (y > yb), vLo (y < yb), omega (max turn rate)
  function solve(params) {
    const mode = params.mode || 'curvature';
    const p0 = params.start;
    const p1 = params.goal;
    const yb = params.yb || 0;

    let rUp, rLo, vUp, vLo, omega;
    if (mode === 'curvature') {
      rLo = params.rLo;
      rUp = params.rUp;
      vUp = 1;
      vLo = 1;
      omega = 1;
    } else {
      vUp = params.vUp;
      vLo = params.vLo;
      omega = params.omega || 1;
      rUp = vUp / omega;
      rLo = vLo / omega;
    }

    const uniform = Math.abs(rUp - rLo) < 1e-8 && Math.abs(vUp - vLo) < 1e-8;
    const costOf = (c) => (mode === 'curvature' ? c.length : c.time);
    const candidates = [];

    // Uniform-medium fast exact path (guarantees exact reduction to standard Dubins)
    if (uniform) {
      const uSol = dubinsInHalfPlane(p0, p1, rUp, 0, yb);
      if (uSol) {
        const reg = p0.y >= yb ? 'upper' : 'lower';
        const segs = dubinsToSegments(p0, uSol, rUp, vUp, reg);
        const res = finalize({
          segs,
          length: uSol.length,
          time: uSol.length / vUp,
          crossings: [],
          tag: 'uniform-dubins'
        }, mode, rUp, rLo, vUp, vLo);
        return { best: res, baseline: null, candidates: [res] };
      }
    }

    const onBoundary0 = Math.abs(p0.y - yb) < 1e-5;
    const onBoundary1 = Math.abs(p1.y - yb) < 1e-5;
    const sameSide = !onBoundary0 && !onBoundary1 && ((p0.y - yb) * (p1.y - yb) > 0);
    const oppSide = !onBoundary0 && !onBoundary1 && ((p0.y - yb) * (p1.y - yb) < 0);

    let baseline = null;

    if (sameSide) {
      const side = p0.y >= yb ? 1 : -1;
      const rSame = side > 0 ? rUp : rLo;
      const vSame = side > 0 ? vUp : vLo;
      const regSame = side > 0 ? 'upper' : 'lower';

      // 0-crossing constrained Dubins in the shared half-plane
      const c0 = dubinsInHalfPlane(p0, p1, rSame, side, yb);
      if (c0) {
        const sol0 = {
          segs: dubinsToSegments(p0, c0, rSame, vSame, regSame),
          length: c0.length,
          time: c0.length / vSame,
          crossings: [],
          tag: 'same-region-dubins'
        };
        candidates.push(sol0);
        baseline = sol0;
      }

      // Unconstrained single-region Dubins (for Mode 1 baseline when constrained doesn't exist)
      if (!baseline) {
        const uSame = dubinsInHalfPlane(p0, p1, rSame, 0, yb);
        if (uSame) {
          baseline = {
            segs: dubinsToSegments(p0, uSame, rSame, vSame, regSame),
            length: uSame.length,
            time: uSame.length / vSame,
            crossings: [],
            tag: 'uniform-region-baseline'
          };
        }
      }

      // 2-crossing exact reflections (Mode 1)
      const extra2Seeds = [];
      if (mode === 'curvature') {
        const refls = solveMode1Reflection(p0, p1, rLo, rUp, yb);
        for (const r of refls.slice(0, 3)) {
          candidates.push(r);
          if (r.crossings.length === 2) {
            extra2Seeds.push([r.crossings[0].x, r.crossings[0].th, r.crossings[1].x, r.crossings[1].th]);
          }
        }
      }

      // General 2-crossing Bellman solver (handles short dips, CCC dips, and Mode 2 fast-region detours)
      const b2 = solve2CrossBellman(p0, p1, rUp, rLo, vUp, vLo, yb, extra2Seeds, null, params.fast);
      if (b2) candidates.push(b2);
    } else if (oppSide) {
      const s0 = p0.y >= yb ? 1 : -1;
      const s1 = -s0;
      const r0 = s0 > 0 ? rUp : rLo;
      const v0 = s0 > 0 ? vUp : vLo;
      const r1 = s1 > 0 ? rUp : rLo;
      const v1 = s1 > 0 ? vUp : vLo;

      // Exact circle-circle straight-crossing tangents (optimal CSC in Mode 1; naive baseline in Mode 2)
      const tangents = circleTangentsDiffRadii(p0, p1, r0, r1, v0, v1, s0, s1, yb);
      tangents.sort((a, b) => costOf(a) - costOf(b));
      const extra1Seeds = [];
      if (tangents.length) {
        if (mode === 'curvature') {
          candidates.push(tangents[0]);
        } else {
          // In Mode 2, non-orthogonal straight crossing is non-optimal (Sanfelice & Frazzoli Fig. 5a),
          // so keep it as the visual comparison baseline (and only as candidate if orthogonal!).
          baseline = tangents[0];
          const bestOrth = tangents.find((t) => Math.abs(Math.cos(t.thS)) < 1e-3);
          if (bestOrth) candidates.push(bestOrth);
        }
        for (const t of tangents.slice(0, 3)) {
          if (t.crossings.length) extra1Seeds.push([t.crossings[0].x, t.crossings[0].th]);
        }
      }

      // Exact 1D generalized Snell CLCLC solver (Mode 2)
      if (mode === 'speed') {
        const clclcs = solveMode2Clclc(p0, p1, vUp, vLo, omega, yb);
        for (const c of clclcs.slice(0, 3)) {
          candidates.push(c);
          if (c.crossings.length) extra1Seeds.push([c.crossings[0].x, c.crossings[0].th]);
        }
      }

      // General 1-crossing Bellman solver
      const b1 = solve1CrossBellman(p0, p1, rUp, rLo, vUp, vLo, yb, extra1Seeds);
      if (b1) candidates.push(b1);

      // Three crossings: one arc or straight piece to (or from) the boundary, followed
      // (or preceded) by a two-crossing solve from that exact boundary state.
      const join = (first, rest, th, x) => {
        const segs = [...first, ...rest.segs];
        let length = 0, time = 0;
        for (const g of segs) { length += g.length; time += g.length / g.v; }
        return {
          segs, length, time, tag: 'bellman-3cross',
          crossings: [{ x, y: yb, th: wrapPi(th), kind: 'C' }, ...rest.crossings]
        };
      };
      for (const dir of params.fast ? [] : [1, -1]) {
        const end = dir > 0 ? p0 : p1;
        const side = dir > 0 ? s0 : s1;
        const r = dir > 0 ? r0 : r1;
        const v = dir > 0 ? v0 : v1;
        const reg = side > 0 ? 'upper' : 'lower';
        for (const h of poseBoundaryHits(end, r, side, dir, yb).slice(0, 3)) {
          const ps = { x: h[0], y: yb, th: h[1] };
          const d = dir > 0 ? dubinsInHalfPlane(p0, ps, r, side, yb) : dubinsInHalfPlane(ps, p1, r, side, yb);
          if (!d) continue;
          // A crude straight-line bound discards hits that cannot improve the incumbent.
          const far = dir > 0 ? p1 : p0;
          const bound = d.length / v + Math.hypot(far.x - ps.x, far.y - ps.y) / Math.max(vUp, vLo);
          if (candidates.length && bound >= Math.min(...candidates.map(costOf))) continue;
          const rest = dir > 0
            ? solve2CrossBellman(ps, p1, rUp, rLo, vUp, vLo, yb, [], -s0, false)
            : solve2CrossBellman(p0, ps, rUp, rLo, vUp, vLo, yb, [], s0);
          if (!rest) continue;
          const own = dubinsToSegments(dir > 0 ? p0 : ps, d, r, v, reg);
          if (dir > 0) {
            candidates.push(join(own, rest, ps.th, ps.x));
          } else {
            const segs = [...rest.segs, ...own];
            let length = 0, time = 0;
            for (const g of segs) { length += g.length; time += g.length / g.v; }
            candidates.push({
              segs, length, time, tag: 'bellman-3cross',
              crossings: [...rest.crossings, { x: ps.x, y: yb, th: wrapPi(ps.th), kind: 'C' }]
            });
          }
        }
      }

      // Baseline for Mode 1 opposite sides: uniform wide-radius Dubins path
      if (mode === 'curvature') {
        const rWide = Math.max(rUp, rLo);
        const uWide = dubinsInHalfPlane(p0, p1, rWide, 0, yb);
        if (uWide) {
          baseline = {
            segs: dubinsToSegments(p0, uWide, rWide, 1, 'upper'),
            length: uWide.length,
            time: uWide.length,
            crossings: [],
            tag: 'uniform-wide-baseline'
          };
        }
      }
    } else {
      // One or both endpoints lie right on y = yb: try single-region on both sides and 1-crossing
      for (const side of [1, -1]) {
        const rS = side > 0 ? rUp : rLo;
        const vS = side > 0 ? vUp : vLo;
        const regS = side > 0 ? 'upper' : 'lower';
        const c = dubinsInHalfPlane(p0, p1, rS, side, yb);
        if (c) {
          candidates.push({
            segs: dubinsToSegments(p0, c, rS, vS, regS),
            length: c.length,
            time: c.length / vS,
            crossings: [],
            tag: 'boundary-same-side'
          });
        }
      }
      // Try 1-crossing directly from exact boundary poses for all valid side assignments
      const s0Opts = onBoundary0 ? [1, -1] : [p0.y >= yb ? 1 : -1];
      const s1Opts = onBoundary1 ? [1, -1] : [p1.y >= yb ? 1 : -1];
      for (const s0 of s0Opts) {
        if (s1Opts.includes(-s0)) {
          const b1 = solve1CrossBellman(p0, p1, rUp, rLo, vUp, vLo, yb, [], s0);
          if (b1) candidates.push(b1);
        }
        if (s1Opts.includes(s0)) {
          const b2 = solve2CrossBellman(p0, p1, rUp, rLo, vUp, vLo, yb, [], s0);
          if (b2) candidates.push(b2);
        }
      }
    }

    // Prefer exact analytical candidates over numerical Bellman on near-ties (<= 1e-4)
    const isExact = (c) => c.tag === 'mode1-reflection' || c.tag === 'mode2-clclc' || c.tag === 'mode2-orthogonal' || c.tag === 'csc-tangent';
    candidates.sort((a, b) => {
      const diff = costOf(a) - costOf(b);
      if (Math.abs(diff) <= 1e-4) {
        const ea = isExact(a) ? 0 : 1;
        const eb = isExact(b) ? 0 : 1;
        if (ea !== eb) return ea - eb;
      }
      return diff;
    });
    const finCands = candidates.map((c) => finalize(c, mode, rUp, rLo, vUp, vLo));
    const best = finCands[0] || null;
    let finBase = baseline ? finalize(baseline, mode, rUp, rLo, vUp, vLo) : null;
    // Hide baseline if it is identical to the best path
    if (finBase && best && Math.abs(finBase.cost - best.cost) < 1e-3 && finBase.word === best.word) {
      finBase = null;
    }

    return { best, baseline: finBase, candidates: finCands };
  }

  // Presets sorted alphabetically within each mode (strictly ground-robot & aerospace wording)
  const PRESETS = {
    curvature: [
      {
        id: 'angled-reflection',
        label: 'Angled reflection dip (CSCSC)',
        start: { x: -1.9, y: 4.1, th: -2 * PI / 3 },
        goal: { x: 1.9, y: 4.1, th: PI / 6 },
        rLo: 0.4, rUp: 2.6, yb: 0
      },
      {
        id: 'straight-crossing',
        label: 'Boundary crossing (CSC)',
        start: { x: -1.5, y: -1.5, th: 0 },
        goal: { x: 2.8, y: 3.5, th: PI / 6 },
        rLo: 0.5, rUp: 3.0, yb: 0
      },
      {
        id: 'uniform-curvature',
        label: 'Uniform turn limit (standard Dubins)',
        start: { x: -3.0, y: -1.8, th: PI / 6 },
        goal: { x: 3.0, y: 2.0, th: -PI / 4 },
        rLo: 1.2, rUp: 1.2, yb: 0
      },
      {
        id: 'vertical-reflection',
        label: 'Vertical reflection reversal (CSCSC)',
        start: { x: -1.4, y: 3.2, th: -HALF_PI },
        goal: { x: 1.4, y: 3.2, th: HALF_PI },
        rLo: 0.45, rUp: 3.0, yb: 0
      }
    ],
    speed: [
      {
        id: 'fast-detour',
        label: 'Fast-region detour (two crossings)',
        start: { x: -4.4, y: -1.2, th: 0 },
        goal: { x: 4.4, y: -1.2, th: 0 },
        vUp: 2.4, vLo: 1.0, omega: 1.0, yb: 0
      },
      {
        id: 'orthogonal-crossing',
        label: 'Orthogonal straight crossing (CLC)',
        start: { x: -2.0, y: 3.6, th: 0 },
        goal: { x: 1.0, y: -3.0, th: 0 },
        vUp: 2.0, vLo: 1.0, omega: 1.0, yb: 0
      },
      {
        id: 'refracted-crossing',
        label: 'Refracted crossing (CLCLC)',
        start: { x: -3.6, y: 2.8, th: PI / 6 },
        goal: { x: 3.4, y: -3.0, th: -5 * PI / 6 },
        vUp: 2.0, vLo: 1.0, omega: 1.0, yb: 0
      },
      {
        id: 'uniform-speed',
        label: 'Uniform speed (standard Dubins)',
        start: { x: -3.2, y: 2.2, th: 0.2 },
        goal: { x: 3.2, y: -2.2, th: -0.4 },
        vUp: 1.5, vLo: 1.5, omega: 1.0, yb: 0
      }
    ]
  };

  // 3D shortest CSC paths with altitude-dependent maximum curvature
  // c(z) = c0 * exp(-z / zr) following P. Pharpatara, B. Herisse, and
  // Y. Bestaoui, IFAC-PapersOnLine, vol. 48, no. 9, pp. 186-191, 2015.
  const GL16_X = [
    -0.9894009349916499, -0.9445750230732326, -0.8656312023878318, -0.7554044083550030,
    -0.6178762444026438, -0.4580167776572274, -0.2816035507792589, -0.0950125098376374,
     0.0950125098376374,  0.2816035507792589,  0.4580167776572274,  0.6178762444026438,
     0.7554044083550030,  0.8656312023878318,  0.9445750230732326,  0.9894009349916499
  ];
  const GL16_W = [
    0.0271524594117541, 0.0622535239386479, 0.0951585116824928, 0.1246289712555339,
    0.1495959888165767, 0.1691565193950025, 0.1826034150449236, 0.1894506104550685,
    0.1894506104550685, 0.1826034150449236, 0.1691565193950025, 0.1495959888165767,
    0.1246289712555339, 0.0951585116824928, 0.0622535239386479, 0.0271524594117541
  ];

  const PI3D = Math.PI;
  const HALF_PI3D = Math.PI / 2;
  const TAU3D = 2 * Math.PI;
  const v3Dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  const v3Cross = (a, b) => [
    a[1] * b[2] - a[2] * b[1],
    a[2] * b[0] - a[0] * b[2],
    a[0] * b[1] - a[1] * b[0]
  ];
  const v3Norm = (a) => Math.hypot(a[0], a[1], a[2]);
  const v3Scale = (a, s) => [a[0] * s, a[1] * s, a[2] * s];
  const v3Add = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
  const v3Sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
  const v3Dir = (g, c) => [Math.cos(g) * Math.cos(c), Math.cos(g) * Math.sin(c), Math.sin(g)];

  // Integrate planar maximum-curvature curve C in plane P spanning (vRef, vTarget).
  // Exact integral over planar heading angle theta_p using kappa(theta_p) = alpha + beta*cos(theta_p).
  function arcInTiltedPlane(pRef, vRef, vTarget, dirSign, isBackward, c0, zr) {
    const cr = v3Cross(vRef, vTarget);
    const cn = v3Norm(cr);
    const dp = Math.max(-1, Math.min(1, v3Dot(vRef, vTarget)));
    let b;
    if (cn < 1e-11) {
      if (dp > 0) {
        return {
          ok: true, pt: pRef.slice(), L: 0, dth: 0,
          e1: [1, 0, 0], e3: [0, 1, 0], thA: 0, thB: 0, alpha: c0, beta: 0, pRef: pRef.slice(), isBackward
        };
      }
      const horiz = Math.hypot(vRef[0], vRef[1]);
      b = horiz > 1e-9 ? [-vRef[1] / horiz, vRef[0] / horiz, 0] : [1, 0, 0];
    } else {
      b = v3Scale(cr, 1 / cn);
    }
    const bh = Math.hypot(b[0], b[1]);
    let e1, e3, cosPhi;
    if (bh < 1e-11) {
      if (b[2] < 0) b = v3Scale(b, -1);
      e1 = [1, 0, 0]; e3 = [0, 1, 0]; cosPhi = 0;
    } else {
      e1 = [-b[1] / bh, b[0] / bh, 0];
      e3 = v3Cross(b, e1);
      cosPhi = bh;
    }
    const thRef = Math.atan2(v3Dot(vRef, e3), v3Dot(vRef, e1));
    const thTgt = Math.atan2(v3Dot(vTarget, e3), v3Dot(vTarget, e1));
    const u = dirSign;
    let dth;
    if (!isBackward) {
      dth = (((u * (thTgt - thRef)) % TAU3D) + TAU3D) % TAU3D;
      if (dth > TAU3D - 1e-12) dth = 0;
      dth *= u;
    } else {
      dth = (((u * (thRef - thTgt)) % TAU3D) + TAU3D) % TAU3D;
      if (dth > TAU3D - 1e-12) dth = 0;
      dth *= u;
    }
    const thA = isBackward ? thRef - dth : thRef;
    const thB = isBackward ? thRef : thRef + dth;
    const kRef = isFinite(zr) ? c0 * Math.exp(-pRef[2] / zr) : c0;
    const beta = isFinite(zr) ? (u * cosPhi) / zr : 0;
    const alpha = kRef - beta * Math.cos(thRef);

    // Check strict positivity of kappa(th) on [thA, thB] (oblique asymptote check for C2 curves).
    let kMin = Math.min(alpha + beta * Math.cos(thA), alpha + beta * Math.cos(thB));
    const lo = Math.min(thA, thB), hi = Math.max(thA, thB);
    for (let m = Math.ceil(lo / PI3D); m <= Math.floor(hi / PI3D); m++) {
      kMin = Math.min(kMin, alpha + beta * (m % 2 === 0 ? 1 : -1));
    }
    if (kMin <= 1e-10) return { ok: false };

    // Narrow panels: 1/kappa is sharply peaked when the curvature nearly vanishes.
    const nSeg = Math.max(1, Math.ceil(Math.abs(dth) / (PI3D / 12)));
    let L = 0, dxp = 0, dzp = 0;
    for (let seg = 0; seg < nSeg; seg++) {
      const a = thA + ((thB - thA) * seg) / nSeg;
      const c = thA + ((thB - thA) * (seg + 1)) / nSeg;
      const mid = 0.5 * (a + c), half = 0.5 * (c - a);
      for (let i = 0; i < 16; i++) {
        const th = mid + half * GL16_X[i];
        const w = Math.abs(half) * GL16_W[i];
        const invk = 1 / (alpha + beta * Math.cos(th));
        L += w * invk;
        dxp += w * Math.cos(th) * invk;
        dzp += w * Math.sin(th) * invk;
      }
    }
    const sgn = isBackward ? -1 : 1;
    const pt = v3Add(pRef, v3Add(v3Scale(e1, sgn * dxp), v3Scale(e3, sgn * dzp)));
    return { ok: true, pt, L, dth, e1, e3, b, thA, thB, alpha, beta, u, pRef: pRef.slice(), isBackward };
  }

  function sampleTiltedArc(arc, nSteps, sStart, c0True, zrTrue, segIdx) {
    const out = [];
    if (arc.L < 1e-12) return out;
    const n = Math.max(12, nSteps);
    // Start point of forward traversal along this arc
    const startPt = arc.isBackward ? arc.pt : arc.pRef;
    let sAcc = sStart, xp = 0, zp = 0;
    for (let i = 0; i <= n; i++) {
      const thPrev = i === 0 ? arc.thA : arc.thA + ((arc.thB - arc.thA) * (i - 1)) / n;
      const thCur = arc.thA + ((arc.thB - arc.thA) * i) / n;
      if (i > 0) {
        const mid = 0.5 * (thPrev + thCur), half = 0.5 * (thCur - thPrev);
        for (let q = 0; q < 16; q++) {
          const th = mid + half * GL16_X[q];
          const w = Math.abs(half) * GL16_W[q];
          const invk = 1 / (arc.alpha + arc.beta * Math.cos(th));
          sAcc += w * invk;
          xp += w * Math.cos(th) * invk;
          zp += w * Math.sin(th) * invk;
        }
      }
      const p = v3Add(startPt, v3Add(v3Scale(arc.e1, xp), v3Scale(arc.e3, zp)));
      const kappa = arc.alpha + arc.beta * Math.cos(thCur);
      const umax = c0True * Math.exp(-p[2] / zrTrue);
      const tan = v3Add(v3Scale(arc.e1, Math.cos(thCur)), v3Scale(arc.e3, Math.sin(thCur)));
      out.push({ x: p[0], y: p[1], z: p[2], s: sAcc, kappa, umax, seg: segIdx, tan });
    }
    return out;
  }

  function solve3DCscRaw(x0, xf, c0Model, zrModel, c0True, zrTrue) {
    const p0 = [x0.x, x0.y, x0.z], v0 = v3Dir(x0.gam, x0.chi);
    const pf = [xf.x, xf.y, xf.z], vf = v3Dir(xf.gam, xf.chi);
    const chord = v3Sub(pf, p0);
    const chLen = v3Norm(chord);
    if (chLen < 1e-9) return null;
    const gInit = Math.asin(Math.max(-0.98, Math.min(0.98, chord[2] / chLen)));
    const cInit = Math.atan2(chord[1], chord[0]);

    let best = null;
    const seeds = [
      [gInit, cInit],
      [0, cInit],
      [gInit, cInit + 0.45],
      [gInit, cInit - 0.45],
      [Math.max(-1.2, Math.min(1.2, gInit + 0.35)), cInit],
      [Math.max(-1.2, Math.min(1.2, gInit - 0.35)), cInit],
      [0.2, cInit + 0.9],
      [0.2, cInit - 0.9],
      // Seeds aligned with start/goal azimuths for high-altitude or steep-dive narrow feasible cones
      [Math.max(-1.45, Math.min(1.45, xf.gam + 0.15)), xf.chi],
      [Math.max(-1.45, Math.min(1.45, xf.gam + 0.45)), xf.chi],
      [0.15, xf.chi],
      [0.35, xf.chi],
      [0.6, xf.chi],
      [Math.max(-1.45, Math.min(1.45, x0.gam - 0.25)), x0.chi],
      [0.15, x0.chi]
    ];

    // Always search targeted seeds plus a compact spherical grid (prevents stopping at a longer CSC loop).
    const grid = [];
    for (const g of [-1.25, -0.65, 0.0, 0.65, 1.25]) {
      for (let i = 0; i < 8; i++) grid.push([g, cInit + i * PI3D / 4]);
    }
    const allSeeds = seeds.concat(grid);

    for (const s1 of [1, -1]) {
      for (const s2 of [1, -1]) {
        const evalRes = (g, c) => {
          const l = v3Dir(g, c);
          const a1 = arcInTiltedPlane(p0, v0, l, s1, false, c0Model, zrModel);
          if (!a1.ok) return null;
          const a2 = arcInTiltedPlane(pf, vf, l, s2, true, c0Model, zrModel);
          if (!a2.ok) return null;
          const d = v3Sub(a2.pt, a1.pt);
          const Ls = v3Dot(d, l);
          const t1 = [-Math.sin(g) * Math.cos(c), -Math.sin(g) * Math.sin(c), Math.cos(g)];
          const t2 = [-Math.sin(c), Math.cos(c), 0];
          return { F1: v3Dot(d, t1), F2: v3Dot(d, t2), Ls, a1, a2, l, d };
        };

        for (const [gs, cs] of allSeeds) {
          let g = gs, c = cs;
          let cur = evalRes(g, c);
          if (!cur) continue;
          for (let it = 0; it < 28; it++) {
            const err = Math.hypot(cur.F1, cur.F2);
            if (err < 1e-10) break;
            const eps = 1e-6;
            let dg = evalRes(g + eps, c), eg = eps;
            if (!dg) { dg = evalRes(g - eps, c); eg = -eps; }
            let dc = evalRes(g, c + eps), ec = eps;
            if (!dc) { dc = evalRes(g, c - eps); ec = -eps; }
            if (!dg || !dc) break;
            const J11 = (dg.F1 - cur.F1) / eg, J21 = (dg.F2 - cur.F2) / eg;
            const J12 = (dc.F1 - cur.F1) / ec, J22 = (dc.F2 - cur.F2) / ec;
            const det = J11 * J22 - J12 * J21;
            if (Math.abs(det) < 1e-14) break;
            const sg = -(J22 * cur.F1 - J12 * cur.F2) / det;
            const sc = -(-J21 * cur.F1 + J11 * cur.F2) / det;
            let lam = 1, nxt = null;
            while (lam > 1e-4) {
              const gn = Math.max(-HALF_PI3D + 1e-4, Math.min(HALF_PI3D - 1e-4, g + lam * sg));
              const cn = c + lam * sc;
              const r = evalRes(gn, cn);
              if (r && Math.hypot(r.F1, r.F2) < err) { nxt = r; g = gn; c = cn; break; }
              lam *= 0.5;
            }
            if (!nxt) break;
            cur = nxt;
          }
          const finalErr = cur ? Math.hypot(cur.F1, cur.F2) : Infinity;
          if (finalErr < 1e-7 && cur.Ls >= -1e-5) {
            const Ls = Math.max(0, cur.Ls);
            const total = cur.a1.L + Ls + cur.a2.L;
            if (!best || total < best.total) {
              best = { total, L1: cur.a1.L, Ls, L2: cur.a2.L, s1, s2, resErr: finalErr, a1: cur.a1, a2: cur.a2, l: cur.l };
            }
          }
        }
      }
    }
    if (!best) return null;

    // Sample full 3D CSC curve with exact curvature and altitude-bound evaluation.
    const pts1 = sampleTiltedArc(best.a1, 400, 0, c0True, zrTrue, 1);
    const pts = pts1.length ? pts1.slice() : [{
      x: p0[0], y: p0[1], z: p0[2], s: 0, kappa: 0,
      umax: c0True * Math.exp(-p0[2] / zrTrue), seg: 2, tan: best.l.slice()
    }];
    const nS = 24;
    for (let i = 1; i <= nS; i++) {
      const ds = (best.Ls * i) / nS;
      const p = v3Add(best.a1.pt, v3Scale(best.l, ds));
      pts.push({
        x: p[0], y: p[1], z: p[2], s: best.L1 + ds,
        kappa: 0, umax: c0True * Math.exp(-p[2] / zrTrue), seg: 2, tan: best.l.slice()
      });
    }
    const pts2 = sampleTiltedArc(best.a2, 400, best.L1 + best.Ls, c0True, zrTrue, 3);
    for (let i = 1; i < pts2.length; i++) pts.push(pts2[i]);

    const first = pts[0], last = pts[pts.length - 1];
    const startErr = Math.hypot(first.x - p0[0], first.y - p0[1], first.z - p0[2]);
    const endErr = Math.hypot(last.x - pf[0], last.y - pf[1], last.z - pf[2]);
    const tanStartErr = v3Norm(v3Sub(first.tan, v0));
    const tanEndErr = v3Norm(v3Sub(last.tan, vf));
    let maxCurvViolation = 0;
    for (const q of pts) {
      const viol = q.kappa - q.umax;
      if (viol > maxCurvViolation) maxCurvViolation = viol;
    }
    return {
      total: best.total,
      L1: best.L1,
      Ls: best.Ls,
      L2: best.L2,
      xi1: best.a1.pt,
      xi2: best.a2.pt,
      l: best.l,
      resErr: best.resErr,
      startErr,
      endErr,
      tanStartErr,
      tanEndErr,
      maxCurvViolation,
      points: pts
    };
  }

  const PRESETS_3D = [
    {
      id: 'case1',
      label: 'Case 1: Low-altitude near-uniform, 0 to 0.5 km (Table 1)',
      x0: { x: 0, y: 0, z: 0.005, gam: 0, chi: -PI / 3 },
      xf: { x: 2, y: 4, z: 0.5, gam: 0, chi: (2 * PI) / 3 },
      c0: 1.4, zr: 7.5
    },
    {
      id: 'case2',
      label: 'Case 2: High-altitude climb, 10 to 25 km (Table 1)',
      x0: { x: 0, y: 0, z: 10, gam: PI / 12, chi: PI / 12 },
      xf: { x: 20, y: 15, z: 25, gam: 0, chi: (-2 * PI) / 3 },
      c0: 1.4, zr: 7.5
    },
    {
      id: 'case3',
      label: 'Case 3: Steep climb, 5 to 25 km (Table 1)',
      x0: { x: 0, y: 0, z: 5, gam: HALF_PI, chi: (5 * PI) / 6 },
      xf: { x: 15, y: 15, z: 25, gam: -PI / 12, chi: PI / 3 },
      c0: 1.4, zr: 7.5
    }
  ];

  function solve3D({ x0, xf, c0 = 1.4, zr = 7.5 }) {
    const hetero = solve3DCscRaw(x0, xf, c0, zr, c0, zr);
    const zMid = 0.5 * (x0.z + xf.z);
    const cMid = c0 * Math.exp(-zMid / zr);
    const constant = solve3DCscRaw(x0, xf, cMid, Infinity, c0, zr);
    return {
      hetero,
      constant,
      c0,
      zr,
      cStart: c0 * Math.exp(-x0.z / zr),
      cGoal: c0 * Math.exp(-xf.z / zr),
      cMid,
      rStart: Math.exp(x0.z / zr) / c0,
      rGoal: Math.exp(xf.z / zr) / c0,
      x0,
      xf
    };
  }

  return {
    mod2pi,
    wrapPi,
    segmentYBounds,
    dubinsInHalfPlane,
    circleTangentsDiffRadii,
    solveMode1Reflection,
    solveMode2Clclc,
    solve1CrossBellman,
    solve2CrossBellman,
    solve,
    solve3D,
    PRESETS,
    PRESETS_3D
  };
})();
