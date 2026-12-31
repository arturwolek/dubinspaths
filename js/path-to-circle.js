// Shortest Dubins path from a configuration to a target circle, arriving
// tangent to the circle. No DOM access.
//
// Problem: S. G. Manyam, D. Casbeer, A. L. Von Moll, and Z. Fuchs, "Shortest
// Dubins path to a circle," AIAA Scitech 2019 Forum (default numerical search
// over arrival angle), and Z. Chen, "On Dubins paths to a circle," Automatica,
// vol. 117, 108996, 2020 (closed-form 12-type sufficient family for arbitrary
// circle radius). Requires dubins-core.js.

const PathToCircle = (() => {
  const TAU = 2 * Math.PI;
  const GRID = 720, ITERATIONS = 50, SNAP = 1e-7;
  const WORDS = ['LSL', 'RSR', 'LSR', 'RSL', 'RLR', 'LRL'];
  const CHEN_EPS = 1e-7, VERIFY_TOL = 1e-9;

  // All feasible words from p0 to p1: {word: {length, tpq}}.
  function words(p0, p1, r) {
    const dx = p1.x - p0.x, dy = p1.y - p0.y, base = Math.atan2(dy, dx), out = {};
    const raw = DubinsCore.candidates(DubinsCore.mod2pi(p0.th - base), DubinsCore.mod2pi(p1.th - base), Math.hypot(dx, dy) / r);
    for (const w in raw) {
      // Arcs within SNAP of a full turn are set to zero.
      const tpq = raw[w].map((v, i) => (w[i] !== 'S' && v > TAU - SNAP ? 0 : v));
      out[w] = { length: (tpq[0] + tpq[1] + tpq[2]) * r, tpq };
    }
    return out;
  }

  // Configuration on the circle at the given angle. dir: +1 counterclockwise,
  // -1 clockwise.
  const endPose = (c, rho, dir, a) => ({ x: c.x + rho * Math.cos(a), y: c.y + rho * Math.sin(a), th: a + dir * Math.PI / 2 });

  // Golden-section search for a minimum of f on [a, b]; returns [x, f(x)].
  function golden(f, a, b) {
    const g = (Math.sqrt(5) - 1) / 2;
    let x1 = b - g * (b - a), x2 = a + g * (b - a), f1 = f(x1), f2 = f(x2);
    for (let i = 0; i < ITERATIONS; i++) {
      if (f1 <= f2) { b = x2; x2 = x1; f2 = f1; x1 = b - g * (b - a); f1 = f(x1); }
      else { a = x1; x1 = x2; f1 = f2; x2 = a + g * (b - a); f2 = f(x2); }
    }
    return f1 <= f2 ? [x1, f1] : [x2, f2];
  }

  // Minimum of a periodic function, given samples on the grid.
  function minimize(values, f) {
    const step = TAU / GRID;
    let best = null;
    for (let i = 0; i < GRID; i++) {
      const v = values[i];
      if (v === Infinity || v > values[(i + GRID - 1) % GRID] || v > values[(i + 1) % GRID]) continue;
      let [x, fx] = golden(f, (i - 1) * step, (i + 1) * step);
      if (v < fx) { x = i * step; fx = v; }
      if (!best || fx < best.value) best = { x, value: fx };
    }
    return best;
  }

  // The best path of each word and circle direction, sorted by length.
  function candidates(p0, center, rho, r, dirs = [1, -1]) {
    const out = [];
    for (const dir of dirs) {
      const table = Array.from({ length: GRID }, (_, i) => words(p0, endPose(center, rho, dir, i * TAU / GRID), r));
      for (const word of WORDS) {
        const f = (a) => { const w = words(p0, endPose(center, rho, dir, a), r)[word]; return w ? w.length : Infinity; };
        const best = minimize(table.map((row) => (row[word] ? row[word].length : Infinity)), f);
        if (!best) continue;
        const end = endPose(center, rho, dir, best.x);
        out.push({ word, dir, angle: DubinsCore.mod2pi(best.x), length: best.value, tpq: words(p0, end, r)[word].tpq, end });
      }
    }
    return out.sort((a, b) => a.length - b.length);
  }

  // Advance pose along a single Dubins segment of normalized length seg.
  function stepSegment(p, letter, seg, r) {
    if (letter === 'S') return { x: p.x + seg * r * Math.cos(p.th), y: p.y + seg * r * Math.sin(p.th), th: p.th };
    const sgn = letter === 'L' ? 1 : -1;
    const dth = sgn * seg;
    return {
      x: p.x + r * (Math.sin(p.th + dth) - Math.sin(p.th)) * sgn,
      y: p.y + r * (-Math.cos(p.th + dth) + Math.cos(p.th)) * sgn,
      th: p.th + dth,
    };
  }

  // Exact forward integration of a 3-segment Dubins word.
  function integratePath(p0, word, tpq, r) {
    let p = { x: p0.x, y: p0.y, th: p0.th };
    for (let i = 0; i < 3; i++) p = stepSegment(p, word[i], tpq[i], r);
    return { x: p.x, y: p.y, th: DubinsCore.mod2pi(p.th) };
  }

  // Verify terminal position lies on the target circle and heading is tangent
  // with the requested sense (dir = +1 ccw, -1 cw) within tol.
  function verifyEndpoint(p0, word, tpq, r, center, rho, dir, tol = VERIFY_TOL) {
    const end = integratePath(p0, word, tpq, r);
    const ex = end.x - center.x, ey = end.y - center.y;
    const radErr = Math.abs(Math.hypot(ex, ey) - rho);
    const scale = Math.max(rho, 1e-12);
    const tanErr = Math.abs(ex * Math.cos(end.th) + ey * Math.sin(end.th)) / scale;
    const senseErr = Math.abs((ex * Math.sin(end.th) - ey * Math.cos(end.th)) / scale - dir);
    const ok = Number.isFinite(radErr) && Number.isFinite(tanErr) && Number.isFinite(senseErr)
      && radErr <= tol && tanErr <= tol && senseErr <= tol;
    return { ok, end, radErr, tanErr, senseErr };
  }

  // Closed-form 12-type sufficient family of Chen (Automatica, 2020):
  // F = {RLR, LRL, RSR, RSL, LSL, LSR, SR, SL, RL, LR, R, L}.
  // Works for arbitrary target radius rho > 0 and turning radius r > 0.
  function chenCandidates(p0, center, rho, r, dirs = [1, -1]) {
    const x0 = p0.x - center.x, y0 = p0.y - center.y, th0 = p0.th;
    const byKey = new Map();

    // Start turning-circle centers in target-centered coordinates.
    const O1 = {
      1: { x: x0 - r * Math.sin(th0), y: y0 + r * Math.cos(th0) },
      '-1': { x: x0 + r * Math.sin(th0), y: y0 - r * Math.cos(th0) },
    };

    function record(word, dir, tpq) {
      if (tpq.some((v) => !Number.isFinite(v) || v < -1e-11)) return;
      const clean = tpq.map((v, i) => {
        let val = v < 0 ? 0 : v;
        if (word[i] !== 'S' && val > TAU - 1e-11) val = 0;
        return val;
      });
      const check = verifyEndpoint(p0, word, clean, r, center, rho, dir, VERIFY_TOL);
      if (!check.ok) return;

      // Classify into Chen's 12-type sufficient family (merging adjacent equal arcs).
      let type = '', finalArc = 0, lastLetter = '';
      for (let i = 0; i < 3; i++) {
        if (clean[i] <= CHEN_EPS) continue;
        if (word[i] === lastLetter) {
          finalArc += clean[i];
        } else {
          type += word[i];
          lastLetter = word[i];
          if (word[i] !== 'S') finalArc = clean[i];
        }
      }
      if (!type) {
        type = dir > 0 ? 'L' : 'R';
        lastLetter = type;
        finalArc = 0;
      }
      // Exclude pure S or CS substrings (not in Chen's sufficient family).
      if (type[type.length - 1] === 'S') return;

      const lastSign = lastLetter === 'L' ? 1 : -1;
      const tangency = lastSign === -dir ? 'external' : 'internal';
      const length = (clean[0] + clean[1] + clean[2]) * r;
      const ex = check.end.x - center.x, ey = check.end.y - center.y;
      const angle = DubinsCore.mod2pi(Math.atan2(ey, ex));

      let collinearPts = null;
      if (type === 'LRL' || type === 'RLR') {
        const pA = stepSegment(p0, word[0], clean[0], r);
        const pB = stepSegment(pA, word[1], clean[1], r);
        collinearPts = [{ x: pA.x, y: pA.y }, { x: pB.x, y: pB.y }];
      }

      const key = type + ':' + dir;
      const prev = byKey.get(key);
      if (!prev || length < prev.length - 1e-12) {
        byKey.set(key, {
          word,
          type,
          dir,
          angle,
          length,
          tpq: clean,
          finalArc,
          tangency,
          collinearPts,
          end: check.end,
          radErr: check.radErr,
          tanErr: check.tanErr,
        });
      }
    }

    for (const dir of dirs) {
      // 0. Zero-length arrival if already on and tangent to the target circle.
      if (Math.abs(Math.hypot(x0, y0) - rho) < 1e-9) {
        const a0 = Math.atan2(y0, x0);
        const thReq = a0 + dir * Math.PI / 2;
        if (Math.abs(Math.sin(th0 - thReq)) < 1e-9 && Math.cos(th0 - thReq) > 0.999) {
          record(dir > 0 ? 'LSL' : 'RSR', dir, [0, 0, 0]);
        }
      }

      // 1. Single-arc C types: L, R.
      for (const s1 of [1, -1]) {
        const { x: xc, y: yc } = O1[s1];
        const D1 = Math.hypot(xc, yc);
        const delta = -s1 * dir;
        const R1 = rho + delta * r;
        if (Math.abs(D1 - Math.abs(R1)) < 1e-7) {
          let alpha;
          if (Math.abs(R1) < 1e-9) alpha = DubinsCore.mod2pi(th0 - dir * Math.PI / 2);
          else {
            const phi = Math.atan2(yc, xc);
            alpha = R1 > 0 ? phi : phi + Math.PI;
          }
          const thf = alpha + dir * Math.PI / 2;
          const t1 = DubinsCore.mod2pi(s1 * (thf - th0));
          record(s1 === 1 ? 'LSL' : 'RSR', dir, [t1, 0, 0]);
        }
      }

      // 2. CSC and SC types: LSL, RSR, LSR, RSL (and SL, SR when t1 = 0).
      // Lemma 1: straight segment S is collinear with circle center.
      // Lemma 2: final arc angle satisfies cos(alpha_c) = r/(rho+r) (external)
      // or cos(pi - alpha_c) = r/(rho-r) (internal, requires rho > 2r).
      for (const s1 of [1, -1]) {
        const { x: xc, y: yc } = O1[s1];
        const D1 = Math.hypot(xc, yc);
        if (D1 < r - 1e-11) continue;
        const beta1 = Math.atan2(yc, xc);
        const gamma1 = Math.asin(Math.min(1, r / D1));
        const L1 = Math.sqrt(Math.max(0, D1 * D1 - r * r));
        const starts = [
          [beta1 + Math.PI + s1 * gamma1, -L1],
          [beta1 - s1 * gamma1, L1],
        ];
        for (const s3 of [1, -1]) {
          const delta = -s3 * dir;
          const R3 = rho + delta * r;
          if (R3 < r - 1e-11) continue;
          const L3 = Math.sqrt(Math.max(0, R3 * R3 - r * r));
          const phi3 = Math.acos(Math.min(1, r / R3));
          const w = (s1 === 1 ? 'L' : 'R') + 'S' + (s3 === 1 ? 'L' : 'R');
          for (const [alphaS, sStart] of starts) {
            const ends = [
              [-L3, alphaS + s3 * (Math.PI / 2 + phi3)],
              [L3, alphaS + s3 * (Math.PI / 2 - phi3)],
            ];
            for (const [sEnd, alpha] of ends) {
              const pLen = sEnd - sStart;
              if (pLen < -1e-9) continue;
              const t1 = DubinsCore.mod2pi(s1 * (alphaS - th0));
              const thf = alpha + dir * Math.PI / 2;
              const t3 = DubinsCore.mod2pi(s3 * (thf - alphaS));
              record(w, dir, [t1, Math.max(0, pLen) / r, t3]);
            }
          }
        }
      }

      // 3. Two-arc CC types: LR, RL (circle-circle intersection ||O2 - O1|| = 2r).
      for (const s1 of [1, -1]) {
        const s2 = -s1;
        const { x: xc, y: yc } = O1[s1];
        const D1 = Math.hypot(xc, yc);
        const delta = -s2 * dir;
        const R2 = rho + delta * r;
        const absR2 = Math.abs(R2);
        const w = s1 === 1 ? 'LRL' : 'RLR';
        if (absR2 < 1e-11) {
          if (Math.abs(D1 - 2 * r) < 1e-7) {
            const psiM = Math.atan2(-yc, -xc);
            const thM = psiM + s1 * Math.PI / 2;
            const t1 = DubinsCore.mod2pi(s1 * (thM - th0));
            record(w, dir, [t1, 0, 0]);
          }
        } else if (D1 > 1e-11) {
          const cosEta = (D1 * D1 + absR2 * absR2 - 4 * r * r) / (2 * D1 * absR2);
          if (Math.abs(cosEta) <= 1 + 1e-11) {
            const eta = Math.acos(Math.max(-1, Math.min(1, cosEta)));
            const beta1 = Math.atan2(yc, xc);
            for (const sgn of [1, -1]) {
              const phiO2 = beta1 + sgn * eta;
              const O2x = absR2 * Math.cos(phiO2), O2y = absR2 * Math.sin(phiO2);
              const alpha = R2 > 0 ? phiO2 : phiO2 + Math.PI;
              const psiM = Math.atan2(O2y - yc, O2x - xc);
              const thM = psiM + s1 * Math.PI / 2;
              const t1 = DubinsCore.mod2pi(s1 * (thM - th0));
              const thf = alpha + dir * Math.PI / 2;
              const t2 = DubinsCore.mod2pi(s2 * (thf - thM));
              record(w, dir, [t1, t2, 0]);
            }
          }
        }
      }

      // 4. Three-arc CCC types: LRL, RLR (Lemma 3 and Lemma 8).
      // Rotating into the O1 frame reduces Chen's quartic Eq. (20)/(32) to a
      // quadratic in u = cos(alpha - beta1).
      for (const s1 of [1, -1]) {
        const { x: xc, y: yc } = O1[s1];
        const D1 = Math.hypot(xc, yc);
        const delta = -s1 * dir;
        const R3 = rho + delta * r;
        const w = s1 === 1 ? 'LRL' : 'RLR';
        if (D1 < 1e-11 || Math.abs(R3) < 1e-11) continue;
        const beta1 = Math.atan2(yc, xc);
        const S = D1 * D1 + R3 * R3;
        const P = D1 * R3;
        const discInner = S * S - 16 * r * r * S + 16 * Math.pow(r, 4) + 12 * P * P;
        if (discInner < -1e-10) continue;
        const sq = Math.sqrt(Math.max(0, discInner));
        for (const sgnRoot of [1, -1]) {
          let u = (-(S - 8 * r * r) + sgnRoot * 2 * sq) / (6 * P);
          if (Math.abs(u) > 1 + 1e-9) continue;
          u = Math.max(-1, Math.min(1, u));
          const Lsq = S - 2 * P * u;
          if (Lsq < 1e-12 || Lsq > 16 * r * r + 1e-9) continue;
          const psi = Math.acos(u);
          for (const sgnPsi of [1, -1]) {
            const alpha = beta1 + sgnPsi * psi;
            // Exact major-arc CCC via DubinsCore at the analytic root angle,
            // kept only when its switching points are collinear with the center (Lemma 3).
            const ep = endPose(center, rho, dir, alpha);
            const dx = ep.x - p0.x, dy = ep.y - p0.y, base = Math.atan2(dy, dx);
            const raw = DubinsCore.candidates(DubinsCore.mod2pi(p0.th - base), DubinsCore.mod2pi(ep.th - base), Math.hypot(dx, dy) / r);
            if (raw[w]) {
              const pA = stepSegment(p0, w[0], raw[w][0], r);
              const pB = stepSegment(pA, w[1], raw[w][1], r);
              const ax = pA.x - center.x, ay = pA.y - center.y;
              const bx = pB.x - center.x, by = pB.y - center.y;
              if (Math.abs(ax * by - ay * bx) <= 1e-5 * (Math.hypot(ax, ay) + Math.hypot(bx, by) + 1)) {
                record(w, dir, raw[w]);
              }
            }

            // Direct geometric construction for both middle-circle placements.
            const O3x = R3 * Math.cos(alpha), O3y = R3 * Math.sin(alpha);
            const ddx = O3x - xc, ddy = O3y - yc;
            const L = Math.hypot(ddx, ddy);
            if (L < 1e-11 || L > 4 * r + 1e-9) continue;
            const h = Math.sqrt(Math.max(0, 4 * r * r - L * L / 4));
            const mx = (xc + O3x) / 2, my = (yc + O3y) / 2;
            const nx = -ddy / L, ny = ddx / L;
            for (const sig of [1, -1]) {
              const O2x = mx + sig * h * nx, O2y = my + sig * h * ny;
              const Ax = (xc + O2x) / 2, Ay = (yc + O2y) / 2;
              const Bx = (O3x + O2x) / 2, By = (O3y + O2y) / 2;
              if (Math.abs(Ax * By - Ay * Bx) > 1e-6 * (L + 1)) continue;
              const psiA = Math.atan2(O2y - yc, O2x - xc);
              const thA = psiA + s1 * Math.PI / 2;
              const psiB = Math.atan2(O3y - O2y, O3x - O2x);
              const thB = psiB - s1 * Math.PI / 2;
              const thf = alpha + dir * Math.PI / 2;
              const t1 = DubinsCore.mod2pi(s1 * (thA - th0));
              const t2 = DubinsCore.mod2pi(-s1 * (thB - thA));
              const t3 = DubinsCore.mod2pi(s1 * (thf - thB));
              record(w, dir, [t1, t2, t3]);
            }
          }
        }
      }
    }

    return Array.from(byKey.values()).sort((a, b) => a.length - b.length);
  }

  return { GRID, WORDS, words, endPose, golden, minimize, candidates, integratePath, verifyEndpoint, chenCandidates };
})();
