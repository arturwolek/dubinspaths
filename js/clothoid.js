// Continuous-curvature (CC) paths for a forward-only vehicle with bounded
// curvature and bounded curvature derivative (sharpness), and the G1 fit of a
// single clothoid between two poses. No DOM access.
//
// CC turns and tangency conditions: T. Fraichard and A. Scheuer, "From Reeds
// and Shepp's to continuous-curvature paths," IEEE Trans. Robotics, 2004.
// G1 fit: E. Bertolazzi and M. Frego, "G1 fitting with clothoids," Math.
// Methods Appl. Sci., 2015.
// Turning Dubins Vehicle (TDV) smooth transitions: H. Choi and E. M. Atkins,
// "Smooth transitions for a turning Dubins vehicle," AIAA GNC, 2010
// (doi:10.2514/6.2010-7551).
// Four-parameter logistic (4PL) smooth paths: S. Upadhyay and A. Ratnoo,
// "Smooth path planning for unmanned aerial vehicles with airspace
// restrictions," J. Guidance, Control, and Dynamics, 2017
// (doi:10.2514/1.G002400). Written for dubinspaths.com.

const Clothoid = (() => {
  const TAU = 2 * Math.PI;
  const mod = (a) => ((a % TAU) + TAU) % TAU;
  const wrap = (a) => Math.atan2(Math.sin(a), Math.cos(a));

  // Five-point Gauss-Legendre quadrature of f over [0, 1] in n panels.
  const NODES = [-0.906179845938664, -0.5384693101056831, 0, 0.5384693101056831, 0.906179845938664];
  const WEIGHTS = [0.23692688505618908, 0.47862867049936647, 0.5688888888888889, 0.47862867049936647, 0.23692688505618908];
  function quad(f, n) {
    let sum = 0;
    for (let i = 0; i < n; i++)
      for (let j = 0; j < 5; j++) sum += WEIGHTS[j] * f((i + 0.5 + 0.5 * NODES[j]) / n);
    return sum / (2 * n);
  }

  // Pose after arc length s on a segment with initial curvature k and sharpness c.
  function advance(q, k, c, s) {
    const th = (u) => q.th + k * u + 0.5 * c * u * u;
    const turn = Math.abs(k * s) + Math.abs(0.5 * c * s * s);
    const n = 1 + Math.floor(turn / 0.5);
    return {
      x: q.x + s * quad((t) => Math.cos(th(t * s)), n),
      y: q.y + s * quad((t) => Math.sin(th(t * s)), n),
      th: th(s),
    };
  }

  // Geometry of the circle reached by a CC turn (radius r, angle mu).
  function circle(kmax, smax) {
    const l = kmax / smax;
    const e = advance({ x: 0, y: 0, th: 0 }, 0, smax, l);
    const xc = e.x - Math.sin(e.th) / kmax, yc = e.y + Math.cos(e.th) / kmax;
    return { kmax, smax, r: Math.hypot(xc, yc), mu: Math.atan2(xc, yc), dmin: kmax * kmax / smax };
  }

  // Segments {len, k, c} of a CC turn with direction d (+1 left, -1 right) and
  // deflection delta in [0, 2 pi).
  function turn(delta, d, p) {
    if (delta < 1e-9 || delta > TAU - 1e-9) return [{ len: 2 * p.r * Math.sin(p.mu), k: 0, c: 0 }];
    // Elementary path (two symmetric clothoids) for small deflections.
    if (delta < p.dmin && delta < 4.5948) {
      const u = Math.sqrt(delta / Math.PI), h = delta / 2;
      const D = u * quad((t) => Math.cos(h - Math.PI * u * u * t * t / 2), 4);
      const chord = p.r * Math.sin(h + p.mu);
      const sharp = Math.PI * D * D / (chord * chord);
      if (chord > 0 && sharp <= p.smax * (1 + 1e-9)) {
        const len = Math.sqrt(delta / sharp);
        return [{ len, k: 0, c: d * sharp }, { len, k: d * sharp * len, c: -d * sharp }];
      }
    }
    const l = p.kmax / p.smax;
    return [
      { len: l, k: 0, c: d * p.smax },
      { len: mod(delta - p.dmin) / p.kmax, k: d * p.kmax, c: 0 },
      { len: l, k: d * p.kmax, c: -d * p.smax },
    ];
  }

  const lengthOf = (segs) => segs.reduce((a, s) => a + s.len, 0);

  // All CC-Dubins candidates from p0 to p1 (poses {x, y, th}, zero curvature
  // at both ends), sorted by length.
  function candidates(p0, p1, kmax, smax) {
    const p = circle(kmax, smax), { r, mu } = p;
    const sm = Math.sin(mu), cm = Math.cos(mu);
    const centre = (q, ax, ay) => ({
      x: q.x + r * (ax * Math.cos(q.th) - ay * Math.sin(q.th)),
      y: q.y + r * (ax * Math.sin(q.th) + ay * Math.cos(q.th)),
    });
    const out = [];
    const add = (word, parts) => {
      const segments = parts.flat();
      out.push({ word, segments, length: lengthOf(segments) });
    };
    const name = (d) => (d > 0 ? 'L' : 'R');

    // Turn, straight, turn.
    for (const d1 of [1, -1]) for (const d2 of [1, -1]) {
      const a = centre(p0, sm, d1 * cm), b = centre(p1, -sm, d2 * cm);
      const dx = b.x - a.x, dy = b.y - a.y, D = Math.hypot(dx, dy);
      let len, phi = Math.atan2(dy, dx);
      if (d1 === d2) {
        len = D - 2 * r * sm;
      } else {
        if (D < 2 * r) continue;
        len = Math.sqrt(D * D - 4 * r * r * cm * cm) - 2 * r * sm;
        phi += d1 * Math.atan2(2 * r * cm, len + 2 * r * sm);
      }
      if (len < -1e-9) continue;
      add(name(d1) + 'S' + name(d2), [
        turn(mod(d1 * (phi - p0.th)), d1, p),
        [{ len: Math.max(0, len), k: 0, c: 0 }],
        turn(mod(d2 * (p1.th - phi)), d2, p),
      ]);
    }

    // Three turns.
    for (const d of [1, -1]) {
      const a = centre(p0, sm, d * cm), b = centre(p1, -sm, d * cm);
      const dx = b.x - a.x, dy = b.y - a.y, D = Math.hypot(dx, dy);
      if (D > 4 * r || D < 1e-12) continue;
      const h = Math.sqrt(Math.max(0, 4 * r * r - D * D / 4));
      for (const side of [1, -1]) {
        const m = { x: (a.x + b.x) / 2 - side * h * dy / D, y: (a.y + b.y) / 2 + side * h * dx / D };
        const phi1 = Math.atan2(m.y - a.y, m.x - a.x) + d * (Math.PI / 2 - mu);
        const phi2 = Math.atan2(b.y - m.y, b.x - m.x) - d * (Math.PI / 2 - mu);
        add(name(d) + name(-d) + name(d), [
          turn(mod(d * (phi1 - p0.th)), d, p),
          turn(mod(-d * (phi2 - phi1)), -d, p),
          turn(mod(d * (p1.th - phi2)), d, p),
        ]);
      }
    }
    return out.sort((u, v) => u.length - v.length);
  }

  // Poses along a segment list, with arc length s and curvature k.
  function sample(p0, segments, step = 0.05) {
    let q = { x: p0.x, y: p0.y, th: p0.th }, s = 0;
    const pts = [{ ...q, s, k: segments.length ? segments[0].k : 0 }];
    for (const g of segments) {
      if (g.len <= 0) continue;
      const n = Math.max(1, Math.ceil(g.len / step), Math.ceil(Math.abs(g.c) * g.len * g.len));
      const h = g.len / n;
      pts.push({ ...q, s, k: g.k });
      for (let i = 0; i < n; i++) {
        q = advance(q, g.k + g.c * i * h, g.c, h);
        s += h;
        pts.push({ ...q, s, k: g.k + g.c * (i + 1) * h });
      }
    }
    return pts;
  }

  // Single clothoid that matches both end positions and headings. The end
  // curvatures are not prescribed and no bounds are enforced.
  function g1(p0, p1) {
    const dx = p1.x - p0.x, dy = p1.y - p0.y, R = Math.hypot(dx, dy);
    if (R < 1e-9) return null;
    const phi = Math.atan2(dy, dx), a0 = wrap(p0.th - phi), a1 = wrap(p1.th - phi), d = a1 - a0;
    let A = 3 * (a0 + a1);
    const ang = (t) => A * t * t + (d - A) * t + a0;
    const panels = () => 4 + Math.ceil((Math.abs(A) + Math.abs(d)) / 0.5);
    let ok = false;
    for (let i = 0; i < 50 && !ok; i++) {
      const n = panels();
      const g = quad((t) => Math.sin(ang(t)), n);
      if (Math.abs(g) < 1e-12) { ok = true; break; }
      const dg = quad((t) => Math.cos(ang(t)) * (t * t - t), n);
      if (Math.abs(dg) < 1e-14) break;
      A -= g / dg;
    }
    const X = quad((t) => Math.cos(ang(t)), panels());
    if (!ok || X <= 1e-9) return null;
    const L = R / X;
    const segments = [{ len: L, k: (d - A) / L, c: 2 * A / (L * L) }];
    return { word: 'G1 clothoid', segments, length: L };
  }

  // Closed-form pose advance along a piecewise-linear radius transition
  // r(s) = rStart + M * s (M != 0) for turning direction d in {+1, -1}
  // (Choi and Atkins, 2010, Eqs. 17-25).
  function tdvTransition(q, rStart, rEnd, M, d) {
    const L = (rEnd - rStart) / M;
    const u1 = (d / M) * Math.log(rEnd / rStart);
    const a = d * M;
    const denom = 1 + a * a;
    const th1 = q.th + u1;
    const dx = d * (rEnd * (a * Math.cos(th1) + Math.sin(th1))
      - rStart * (a * Math.cos(q.th) + Math.sin(q.th))) / denom;
    const dy = d * (rEnd * (a * Math.sin(th1) - Math.cos(th1))
      - rStart * (a * Math.sin(q.th) - Math.cos(q.th))) / denom;
    return { x: q.x + dx, y: q.y + dy, th: th1, len: L };
  }

  // Circular arc advance of radius r, turning direction d, deflection ang >= 0.
  function tdvArc(q, r, d, ang) {
    const th1 = q.th + d * ang;
    return {
      x: q.x + d * r * (Math.sin(th1) - Math.sin(q.th)),
      y: q.y - d * r * (Math.cos(th1) - Math.cos(q.th)),
      th: th1,
      len: r * ang,
    };
  }

  // Turning Dubins Vehicle (TDV) smooth-transition candidates connecting p0 to
  // p1 with turning radius bounded in [rMin, rMax] and linear radius transition
  // rate mRate = M_T21 = -M_T12 > 0 (Choi and Atkins, 2010, Sections II-V).
  function tdvCandidates(p0, p1, rMin, rMax, mRate) {
    const r2 = rMin, r1 = rMax, M = mRate;
    if (!(r2 > 0 && r1 > r2 + 1e-9 && M > 1e-9)) return [];
    const MT12 = -M;
    const ET0 = Math.log(r1 / r2) / M;
    const denom = 1 + MT12 * MT12;
    const ET112 = (r2 / denom) * (Math.sin(ET0) + MT12 * Math.cos(ET0) - MT12 * (r1 / r2));
    const ET212 = (r2 / denom) * (Math.cos(ET0) - MT12 * Math.sin(ET0) - (r1 / r2));
    const stepStraight = 2 * M * ET112;
    if (stepStraight <= 1e-9) return [];
    const out = [];

    for (const d of [1, -1]) {
      const c1 = { x: p0.x - d * r1 * Math.sin(p0.th), y: p0.y + d * r1 * Math.cos(p0.th) };
      const cf = { x: p1.x - d * r1 * Math.sin(p1.th), y: p1.y + d * r1 * Math.cos(p1.th) };
      const dx = cf.x - c1.x, dy = cf.y - c1.y, dist = Math.hypot(dx, dy);
      const dirName = d > 0 ? 'L' : 'R';

      if (dist < 1e-7) {
        const ang = mod(d * (p1.th - p0.th));
        const segments = [{ kind: 'arc', len: r1 * ang, r0: r1, r1, M: 0, d }];
        out.push({
          word: 'TDV ' + dirName + ' (n=0)',
          segments,
          length: r1 * ang,
          n: 0,
          d,
          r1,
          r2,
          r2Eff: r1,
          refCircle: null,
          mode: 'coincident',
        });
        continue;
      }

      // Minimum sequence count n_m from Eq. (54).
      const ratio = dist / stepStraight;
      let nm = Math.ceil(ratio);
      if (Math.abs(ratio - nm) < 1e-12) nm += 1;
      if (nm < 1) nm = 1;

      const stepMax = 2 * M * Math.hypot(ET112, ET212);
      for (const eps of [1, -1]) {
        const sBeta = d * eps;
        const nStart = (-sBeta * ET212 > 0)
          ? Math.max(1, Math.min(nm, Math.floor(dist / stepMax)))
          : nm;
        let sol = null;
        for (let n = nStart; n <= nm + 4 && !sol; n++) {
          for (const mode of ['minor', 'major']) {
            const residual = (rr) => {
              if (2 * rr <= dist) return null;
              const d1f = 2 * Math.asin(Math.min(1, dist / (2 * rr)));
              const totalAng = mode === 'minor' ? d1f : TAU - d1f;
              const d12p = totalAng / (2 * n);
              if (d12p <= 1e-9 || d12p >= Math.PI - 1e-9) return null;
              const actual = 2 * (M * ET112 * Math.cos(d12p / 2)
                - sBeta * M * ET212 * Math.sin(d12p / 2));
              return 2 * rr * Math.sin(d12p) - actual;
            };
            const lo = (dist / 2) * (1 + 1e-9);
            const hi = Math.max(dist * 1e5, 1e6);
            const steps = 320;
            let prevR = null, prevV = null;
            for (let i = 0; i <= steps; i++) {
              const rr = lo * Math.pow(hi / lo, i / steps);
              const v = residual(rr);
              if (v !== null && prevV !== null && v * prevV <= 0) {
                let a = prevR, b = rr, va = prevV;
                for (let it = 0; it < 72; it++) {
                  const mid = 0.5 * (a + b);
                  const vm = residual(mid);
                  if (vm === null) break;
                  if (va * vm <= 0) b = mid; else { a = mid; va = vm; }
                }
                const rSol = 0.5 * (a + b);
                const d1f = 2 * Math.asin(Math.min(1, dist / (2 * rSol)));
                const totalAng = mode === 'minor' ? d1f : TAU - d1f;
                const d12p = totalAng / (2 * n);
                const beta = Math.PI + sBeta * d12p;
                const alpha2 = beta - 2 * ET0;
                if (alpha2 >= -1e-9 && beta > 1e-9) {
                  sol = { n, mode, rr: rSol, d12p, beta, alpha2: Math.max(0, alpha2) };
                  break;
                }
              }
              prevR = rr;
              prevV = v;
            }
            if (sol) break;
          }
        }
        if (!sol) continue;

        const { n, mode, rr, d12p, beta, alpha2 } = sol;
        const mx = 0.5 * (c1.x + cf.x), my = 0.5 * (c1.y + cf.y);
        const h = Math.sqrt(Math.max(0, rr * rr - 0.25 * dist * dist));
        const ocSign = mode === 'minor' ? eps : -eps;
        const Ox = mx + ocSign * h * (-dy / dist);
        const Oy = my + ocSign * h * (dx / dist);
        const angC1 = Math.atan2(c1.y - Oy, c1.x - Ox);
        const angC3 = angC1 + eps * 2 * d12p;
        const c3x = Ox + rr * Math.cos(angC3), c3y = Oy + rr * Math.sin(angC3);
        const phiChord = Math.atan2(c3y - c1.y, c3x - c1.x);
        const psi1Seq0 = phiChord - d * beta / 2 - Math.PI;

        const segments = [];
        const initTurn = mod(d * (psi1Seq0 - p0.th));
        if (initTurn > 1e-9) segments.push({ kind: 'arc', len: r1 * initTurn, r0: r1, r1, M: 0, d });
        let psi = p0.th + d * initTurn;
        const tLen = (r1 - r2) / M;
        for (let seq = 0; seq < n; seq++) {
          segments.push({ kind: 'trans', len: tLen, r0: r1, r1: r2, M: -M, d });
          psi += d * ET0;
          if (alpha2 > 1e-9) {
            segments.push({ kind: 'arc', len: r2 * alpha2, r0: r2, r1: r2, M: 0, d });
            psi += d * alpha2;
          }
          segments.push({ kind: 'trans', len: tLen, r0: r2, r1, M, d });
          psi += d * ET0;
          if (seq < n - 1) {
            const a1Turn = mod(d * (eps * 2 * d12p - d * beta));
            if (a1Turn > 1e-9) {
              segments.push({ kind: 'arc', len: r1 * a1Turn, r0: r1, r1, M: 0, d });
              psi += d * a1Turn;
            }
          }
        }
        const finTurn = mod(d * (p1.th - psi));
        if (finTurn > 1e-9) segments.push({ kind: 'arc', len: r1 * finTurn, r0: r1, r1, M: 0, d });
        const length = lengthOf(segments);
        const r2Eff = r1 - 2 * rr * Math.sin(d12p / 2);
        out.push({
          word: 'TDV ' + dirName + (eps > 0 ? '+' : '-') + ' (n=' + n + ')',
          segments,
          length,
          n,
          d,
          r1,
          r2,
          r2Eff,
          refCircle: { x: Ox, y: Oy, r: rr },
          mode,
        });
      }
    }
    return out.sort((u, v) => u.length - v.length);
  }

  // Poses along a TDV segment list, with arc length s and curvature k = d / r(s).
  function sampleTdv(p0, segments, step = 0.05) {
    let q = { x: p0.x, y: p0.y, th: p0.th }, s = 0;
    const k0 = segments.length ? segments[0].d / segments[0].r0 : 0;
    const pts = [{ ...q, s, k: k0 }];
    for (const g of segments) {
      if (g.len <= 1e-9) continue;
      const n = Math.max(1, Math.ceil(g.len / step));
      const h = g.len / n;
      for (let i = 1; i <= n; i++) {
        if (g.kind === 'arc') {
          q = tdvArc(q, g.r0, g.d, h / g.r0);
          s += h;
          pts.push({ x: q.x, y: q.y, th: q.th, s, k: g.d / g.r0 });
        } else {
          const ra = g.r0 + g.M * (i - 1) * h;
          const rb = g.r0 + g.M * i * h;
          q = tdvTransition(q, ra, rb, g.M, g.d);
          s += h;
          pts.push({ x: q.x, y: q.y, th: q.th, s, k: g.d / rb });
        }
      }
    }
    return pts;
  }

  // Evaluate 4PL curve y(x) = yf - yf / (1 + (x/C)^B) and its first two
  // derivatives and exact curvature k(x) = y'' / (1 + y'^2)^(3/2) for x >= 0
  // (Upadhyay and Ratnoo, 2017, Eqs. 2-8).
  function fplEval(x, yf, B, C) {
    if (x <= 0 || !(C > 0) || !(B > 2) || Math.abs(yf) < 1e-15) {
      return { y: 0, dy: 0, ddy: 0, k: 0 };
    }
    const u = x / C;
    const p = Math.pow(u, B);
    const denom = 1 + p;
    const y = yf * p / denom;
    const dy = (B * yf / C) * Math.pow(u, B - 1) / (denom * denom);
    const ddy = (B * yf / (C * C)) * Math.pow(u, B - 2) * ((B - 1) - (B + 1) * p) / (denom * denom * denom);
    const k = ddy / Math.pow(1 + dy * dy, 1.5);
    return { y, dy, ddy, k };
  }

  // Conservative analytic curvature bound max |y''(x)| from Table 1 of
  // Upadhyay and Ratnoo (2017).
  function fplKbound(yf, B, C, halfS = false) {
    if (!(C > 0) || !(B > 2) || Math.abs(yf) < 1e-15) return 0;
    const disc = Math.sqrt(Math.max(0, 3 * B * B * B * B - 3 * B * B));
    const den = B * B + 3 * B + 2;
    const z1 = (2 * B * B - 2 - disc) / den;
    const z2 = (2 * B * B - 2 + disc) / den;
    const zs = halfS ? [z1] : [z1, z2];
    let km = 0;
    for (const z of zs) {
      if (!(z > 0)) continue;
      const val = Math.abs(-B * yf * (z * (B + 1) - (B - 1)))
        / (C * C * Math.pow(1 + z, 3) * Math.pow(z, (2 - B) / B));
      if (val > km) km = val;
    }
    return km;
  }

  // Exact maximum curvature |k(x)| on [0, xf] via dense scan and golden-section
  // refinement around each local peak.
  function fplExactKmax(xf, yf, B, C, n = 96) {
    if (!(xf > 0) || Math.abs(yf) < 1e-15) return 0;
    let bestX = 0, bestK = 0;
    const vals = new Float64Array(n + 1);
    for (let i = 0; i <= n; i++) {
      const k = Math.abs(fplEval(xf * i / n, yf, B, C).k);
      vals[i] = k;
      if (k > bestK) { bestK = k; bestX = xf * i / n; }
    }
    const refine = (a0, b0) => {
      let a = Math.max(0, a0), b = Math.min(xf, b0);
      const gr = 0.6180339887498949;
      let c = b - gr * (b - a), d = a + gr * (b - a);
      let fc = Math.abs(fplEval(c, yf, B, C).k), fd = Math.abs(fplEval(d, yf, B, C).k);
      for (let it = 0; it < 28; it++) {
        if (fc > fd) { b = d; d = c; fd = fc; c = b - gr * (b - a); fc = Math.abs(fplEval(c, yf, B, C).k); }
        else { a = c; c = d; fc = fd; d = a + gr * (b - a); fd = Math.abs(fplEval(d, yf, B, C).k); }
      }
      const km = Math.abs(fplEval(0.5 * (a + b), yf, B, C).k);
      if (km > bestK) bestK = km;
    };
    const h = xf / n;
    for (let i = 1; i < n; i++) {
      if (vals[i] >= vals[i - 1] && vals[i] >= vals[i + 1]) refine((i - 1) * h, (i + 1) * h);
    }
    if (bestX > 0 && bestX < xf) refine(bestX - h, bestX + h);
    return bestK;
  }

  function fplArcLength(xf, yf, B, C, panels = 16) {
    if (!(xf > 0)) return 0;
    if (Math.abs(yf) < 1e-15) return xf;
    return xf * quad((t) => {
      const { dy } = fplEval(t * xf, yf, B, C);
      return Math.hypot(1, dy);
    }, panels);
  }

  // Unit-scale (dx = 1) half-S 4PL turn statistics for deflection alpha in
  // (-pi/2, pi/2) and shape parameter B > 2 (Table 1 of Upadhyay and Ratnoo).
  function fplHalfSUnit(alpha, B) {
    const ratio = 2 * Math.tan(alpha) / (B + 1);
    const C = Math.pow((B + 1) / (B - 1), 1 / B);
    const yv = 2 * B * ratio / (B - 1);
    const kb = fplKbound(yv, B, C, true);
    const ke = fplExactKmax(1, yv, B, C, 80);
    const L = fplArcLength(1, yv, B, C, 12);
    return { ratio, C, yv, kb, ke, L };
  }

  function fplMakeTurn(th0, phi, kLimit, B, m) {
    if (Math.abs(phi) < 1e-7) return { segs: [], disp: { x: 0, y: 0 }, len: 0 };
    const a = phi / m;
    if (Math.abs(a) >= Math.PI / 2 - 0.04) return null;
    const u = fplHalfSUnit(a, B);
    if (!(u.ke > 0)) return null;
    const dx = u.ke / kLimit;
    let x = 0, y = 0, th = th0;
    const segs = [];
    for (let i = 0; i < m; i++) {
      const c = Math.cos(th), s = Math.sin(th);
      const dy = dx * u.ratio;
      segs.push({
        kind: 'half-s',
        dx,
        dy,
        yf: dx * u.yv,
        B,
        C: dx * u.C,
        th0: th,
        dth: a,
        len: dx * u.L,
        kmax: u.ke / dx,
        kbound: u.kb / dx,
      });
      x += dx * c - dy * s;
      y += dx * s + dy * c;
      th += a;
    }
    return { segs, disp: { x, y }, len: m * dx * u.L };
  }

  // Confinement polygons (Proposition 1 rectangle R_cs, Corollary 1 triangle
  // R_hs) and waypoints in the global frame for a 4PL segment list.
  function fplGeometry(p0, segs) {
    const regions = [];
    const waypoints = [{ x: p0.x, y: p0.y, th: p0.th }];
    let q = { x: p0.x, y: p0.y, th: p0.th };
    for (const g of segs) {
      const c = Math.cos(q.th), s = Math.sin(q.th);
      const toW = (lx, ly) => ({ x: q.x + lx * c - ly * s, y: q.y + lx * s + ly * c });
      if (g.kind === 's') {
        regions.push({
          kind: 'Rcs',
          poly: [toW(0, 0), toW(g.dx, 0), toW(g.dx, g.dy), toW(0, g.dy)],
        });
      } else if (g.kind === 'half-s') {
        regions.push({
          kind: 'Rhs',
          poly: [toW(0, 0), toW(g.dx, 0), toW(g.dx, g.dy)],
        });
      }
      const end = toW(g.dx, g.dy);
      q = { x: end.x, y: end.y, th: q.th + (g.dth || 0) };
      waypoints.push({ ...q });
    }
    return { regions, waypoints };
  }

  // Check confinement of sampled 4PL points and Proposition 1 / Corollary 1
  // confinement regions against a corridor of half-width around the p0-p1 line.
  function fplConfinement(p0, p1, pts, regions, halfWidth) {
    const dx = p1.x - p0.x, dy = p1.y - p0.y, d = Math.hypot(dx, dy);
    const nx = d > 1e-9 ? -dy / d : -Math.sin(p0.th);
    const ny = d > 1e-9 ? dx / d : Math.cos(p0.th);
    const perp = (pt) => Math.abs((pt.x - p0.x) * nx + (pt.y - p0.y) * ny);
    let pathMaxOffset = 0;
    for (const pt of pts) {
      const v = perp(pt);
      if (v > pathMaxOffset) pathMaxOffset = v;
    }
    let regionMaxOffset = 0;
    for (const r of regions) {
      for (const vtx of r.poly) {
        const v = perp(vtx);
        if (v > regionMaxOffset) regionMaxOffset = v;
      }
    }
    return {
      halfWidth,
      pathMaxOffset,
      regionMaxOffset,
      clearance: halfWidth - pathMaxOffset,
      regionClearance: halfWidth - regionMaxOffset,
      confined: pathMaxOffset <= halfWidth + 1e-9,
      regionConfined: regionMaxOffset <= halfWidth + 1e-9,
    };
  }

  // Sample poses {x, y, th, s, k} along a 4PL segment list with exact analytic
  // curvature k(x) from Eq. (7) of Upadhyay and Ratnoo (2017).
  function sampleFpl(p0, segments, step = 0.05) {
    let q = { x: p0.x, y: p0.y, th: p0.th }, s = 0;
    const pts = [{ x: q.x, y: q.y, th: q.th, s: 0, k: 0 }];
    for (const g of segments) {
      if (!(g.dx > 1e-12)) continue;
      const c = Math.cos(q.th), sn = Math.sin(q.th);
      const n = Math.max(8, Math.ceil((g.len || g.dx) / step));
      if (g.kind === 'line') {
        for (let i = 1; i <= n; i++) {
          const lx = g.dx * i / n;
          pts.push({ x: q.x + lx * c, y: q.y + lx * sn, th: q.th, s: s + lx, k: 0 });
        }
        s += g.dx;
        q = { x: q.x + g.dx * c, y: q.y + g.dx * sn, th: q.th };
        continue;
      }
      let prevX = 0, prevY = 0;
      for (let i = 1; i <= n; i++) {
        const lx = g.dx * i / n;
        const ev = fplEval(lx, g.yf, g.B, g.C);
        const ds = (lx - prevX) * quad((t) => {
          const xm = prevX + t * (lx - prevX);
          return Math.hypot(1, fplEval(xm, g.yf, g.B, g.C).dy);
        }, 2);
        s += ds;
        prevX = lx; prevY = ev.y;
        pts.push({
          x: q.x + lx * c - ev.y * sn,
          y: q.y + lx * sn + ev.y * c,
          th: q.th + Math.atan(ev.dy),
          s,
          k: ev.k,
        });
      }
      q = {
        x: q.x + g.dx * c - g.dy * sn,
        y: q.y + g.dx * sn + g.dy * c,
        th: q.th + (g.dth || 0),
      };
    }
    return pts;
  }

  // Four-parameter logistic (4PL) continuous-curvature candidates connecting
  // p0 to p1 with |k(x)| <= kmax (Upadhyay and Ratnoo, 2017). Includes direct
  // single S-shaped and half-S-shaped paths when geometrically reachable, plus
  // multi-segment C2 half-S / line 4PL chains for general poses.
  function fplCandidates(p0, p1, kmax, BParam = 5.0, corridorHalfWidth = 2.2) {
    if (!(kmax > 0)) return [];
    const B = Math.max(2.5, Math.min(12.0, BParam));
    const kLimit = kmax * (1 - 1e-6);
    const out = [];

    const pushCand = (word, segments, meta = {}) => {
      const length = segments.reduce((acc, g) => acc + g.len, 0);
      const peakK = Math.max(0, ...segments.map((g) => g.kmax || 0));
      const boundK = Math.max(0, ...segments.map((g) => g.kbound || 0));
      const { regions, waypoints } = fplGeometry(p0, segments);
      const points = sampleFpl(p0, segments);
      const confinement = fplConfinement(p0, p1, points, regions, corridorHalfWidth);
      out.push({
        word, segments, length, kmax: peakK, kbound: boundK,
        regions, waypoints, points, confinement, ...meta,
      });
    };

    // Transform p1 into p0's local frame (Sec. II).
    const c0 = Math.cos(p0.th), s0 = Math.sin(p0.th);
    const dxL = (p1.x - p0.x) * c0 + (p1.y - p0.y) * s0;
    const dyL = -(p1.x - p0.x) * s0 + (p1.y - p0.y) * c0;
    const dth = wrap(p1.th - p0.th);

    // 1. Direct single S-shaped 4PL path when end headings match (Table 1).
    if (dxL > 1e-4 && Math.abs(dth) < 0.025) {
      if (Math.abs(dyL) < 1e-5) {
        pushCand('4PL Line', [{ kind: 'line', dx: dxL, dy: 0, th0: p0.th, dth: 0, len: dxL, kmax: 0, kbound: 0 }], { shape: 'line' });
      } else {
        const eps = 0.01;
        const buildS = (bVal) => {
          const C = dxL * Math.pow(eps / (1 - eps), 1 / bVal);
          const yf = dyL / (1 - eps);
          const ke = fplExactKmax(dxL, yf, bVal, C, 96);
          const kb = fplKbound(yf, bVal, C, false);
          if (ke > kmax + 1e-9) return null;
          return {
            kind: 's', dx: dxL, dy: dyL, yf, B: bVal, C, th0: p0.th, dth: 0,
            len: fplArcLength(dxL, yf, bVal, C, 18), kmax: ke, kbound: kb,
          };
        };
        const sUser = buildS(B);
        if (sUser) pushCand('4PL S (B=' + B.toFixed(1) + ')', [sUser], { shape: 'S', B, C: sUser.C });
        // Curvature-optimal (B*, C*) over B in [2.5, 16] (Sec. VI.A.1).
        let bestS = null;
        for (let i = 0; i <= 54; i++) {
          const bTry = 2.5 + 13.5 * i / 54;
          const cand = buildS(bTry);
          if (cand && (!bestS || cand.kmax < bestS.kmax)) bestS = cand;
        }
        if (bestS && (!sUser || Math.abs(bestS.B - B) > 0.35)) {
          pushCand('4PL S (min k, B=' + bestS.B.toFixed(1) + ')', [bestS], { shape: 'S', B: bestS.B, C: bestS.C });
        }
      }
    }

    // 2. Direct single half-S-shaped 4PL path when in Remark 3 wedge (Table 1).
    if (dxL > 1e-4 && Math.abs(dyL) > 1e-5 && Math.abs(dth) < Math.PI / 2 - 1e-3 && dyL * dth > 0) {
      const bExact = 2 * dxL * Math.tan(dth) / dyL - 1;
      if (bExact > 2.02 && bExact < 80) {
        const cExact = dxL * Math.pow((bExact + 1) / (bExact - 1), 1 / bExact);
        const yv = 2 * bExact * dyL / (bExact - 1);
        const ke = fplExactKmax(dxL, yv, bExact, cExact, 96);
        const kb = fplKbound(yv, bExact, cExact, true);
        if (ke <= kmax + 1e-9) {
          pushCand('4PL Half-S (B=' + bExact.toFixed(1) + ')', [{
            kind: 'half-s', dx: dxL, dy: dyL, yf: yv, B: bExact, C: cExact,
            th0: p0.th, dth, len: fplArcLength(dxL, yv, bExact, cExact, 18), kmax: ke, kbound: kb,
          }], { shape: 'Half-S', B: bExact, C: cExact });
        }
      }
    }

    // 3. Multi-segment C2 4PL CSC chains (Half-S turns + straight 4PL segment),
    //    a site extension providing feasible paths for arbitrary start/goal poses.
    const MAX_STEP = 1.15;
    for (const d1 of [1, -1]) {
      for (const d2 of [1, -1]) {
        const rawCuts = [0, TAU];
        for (let j = 0; j < 6; j++) {
          rawCuts.push(mod(p0.th + d1 * j * MAX_STEP));
          rawCuts.push(mod(p1.th - d2 * j * MAX_STEP));
        }
        rawCuts.sort((a, b) => a - b);
        const cuts = [rawCuts[0]];
        for (let i = 1; i < rawCuts.length; i++) {
          if (rawCuts[i] - cuts[cuts.length - 1] > 1e-5) cuts.push(rawCuts[i]);
        }
        let bestForWord = null;
        const word = '4PL ' + (d1 > 0 ? 'L' : 'R') + 'S' + (d2 > 0 ? 'L' : 'R');

        for (let ci = 0; ci < cuts.length - 1; ci++) {
          const lo = cuts[ci] + 1e-6, hi = cuts[ci + 1] - 1e-6;
          if (hi <= lo + 1e-5) continue;
          const mid = 0.5 * (lo + hi);
          const m1 = Math.max(1, Math.ceil(mod(d1 * (mid - p0.th)) / MAX_STEP));
          const m2 = Math.max(1, Math.ceil(mod(d2 * (p1.th - mid)) / MAX_STEP));

          const evalPhi = (phi) => {
            const a1 = mod(d1 * (phi - p0.th));
            const a2 = mod(d2 * (p1.th - phi));
            const t1 = fplMakeTurn(p0.th, d1 * a1, kLimit, B, m1);
            const t2 = fplMakeTurn(phi, d2 * a2, kLimit, B, m2);
            if (!t1 || !t2) return null;
            const rx = p1.x - p0.x - t1.disp.x - t2.disp.x;
            const ry = p1.y - p0.y - t1.disp.y - t2.disp.y;
            const cross = -rx * Math.sin(phi) + ry * Math.cos(phi);
            const ls = rx * Math.cos(phi) + ry * Math.sin(phi);
            return { cross, ls, t1, t2 };
          };

          const steps = 12;
          let prevPhi = null, prevC = null;
          for (let i = 0; i <= steps; i++) {
            const phi = lo + (hi - lo) * i / steps;
            const res = evalPhi(phi);
            if (!res) { prevPhi = null; prevC = null; continue; }
            if (prevC !== null && res.cross * prevC <= 0) {
              let a = prevPhi, b = phi, fa = prevC;
              for (let it = 0; it < 36; it++) {
                const m = 0.5 * (a + b);
                const rm = evalPhi(m);
                if (!rm) break;
                if (fa * rm.cross <= 0) b = m; else { a = m; fa = rm.cross; }
              }
              const phiSol = 0.5 * (a + b);
              const rs = evalPhi(phiSol);
              if (rs && Math.abs(rs.cross) < 1e-5 && rs.ls >= -1e-5) {
                const ls = Math.max(0, rs.ls);
                const segs = rs.t1.segs.slice();
                if (ls > 1e-6) {
                  segs.push({ kind: 'line', dx: ls, dy: 0, th0: phiSol, dth: 0, len: ls, kmax: 0, kbound: 0 });
                }
                segs.push(...rs.t2.segs);
                const totalLen = rs.t1.len + ls + rs.t2.len;
                if (!bestForWord || totalLen < bestForWord.totalLen) {
                  bestForWord = { totalLen, segs };
                }
              }
            }
            prevPhi = phi;
            prevC = res.cross;
          }
        }
        if (bestForWord) pushCand(word, bestForWord.segs, { shape: 'multi', B });
      }
    }

    return out.sort((u, v) => u.length - v.length);
  }

  return {
    mod, wrap, circle, turn, candidates, sample, g1, advance,
    tdvTransition, tdvCandidates, sampleTdv,
    fplEval, fplKbound, fplExactKmax, fplArcLength, fplConfinement, fplCandidates, sampleFpl,
  };
})();

if (typeof module !== 'undefined') module.exports = Clothoid;
