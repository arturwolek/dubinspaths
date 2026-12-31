// Shortest Dubins path from a configuration onto a directed line, arriving
// aligned with the line. No DOM access. Requires dubins-core.js and
// path-to-circle.js.

const PathToLine = (() => {
  const N = 800, SPAN = 25;
  // Goal pose at signed distance s along the line.
  const pose = (line, s) => ({ x: line.x + s * Math.cos(line.th), y: line.y + s * Math.sin(line.th), th: line.th });

  // For each word, sample s along the line and refine the shortest samples.
  function solve(p0, line, r) {
    const s0 = (p0.x - line.x) * Math.cos(line.th) + (p0.y - line.y) * Math.sin(line.th);
    const at = (i) => s0 - SPAN + 2 * SPAN * i / N;
    const table = Array.from({ length: N + 1 }, (_, i) => PathToCircle.words(p0, pose(line, at(i)), r));
    let best = null;
    // Every sample close to the best sampled length is refined by resampling
    // its neighborhood, which also covers jumps in the length of a word.
    const ds = 2 * SPAN / N;
    for (const word of PathToCircle.WORDS) {
      const v = table.map((row) => (row[word] ? row[word].length : Infinity));
      v.forEach((len, i) => { if (len < Infinity && (!best || len < best.length)) best = { word, s: at(i), length: len }; });
    }
    const limit = best ? best.length + 2 * ds : 0;
    table.forEach((row, i) => {
      for (const word of PathToCircle.WORDS) {
        if (!row[word] || row[word].length > limit) continue;
        for (let j = -100; j <= 100; j++) {
          const s = at(i) + ds * j / 100, w = PathToCircle.words(p0, pose(line, s), r)[word];
          if (w && w.length < best.length) best = { word, s, length: w.length };
        }
      }
    });
    // A word's length jumps in s where one of its arcs vanishes or the straight
    // segment is perpendicular to the line, so those arrival points are tried exactly.
    const y0 = -(p0.x - line.x) * Math.sin(line.th) + (p0.y - line.y) * Math.cos(line.th);
    const th0 = p0.th - line.th;
    const sCandidates = [];
    for (const d1 of [1, -1]) for (const d2 of [1, -1]) {
      const phis = [Math.PI / 2, -Math.PI / 2, th0];
      const c = (d2 * r - d1 * r * Math.cos(th0) - y0) / ((d2 - d1) * r);
      if (d1 !== d2 && Math.abs(c) <= 1) phis.push(Math.acos(c), -Math.acos(c));
      for (const phi of phis) {
        const x1 = d1 * r * (Math.sin(phi) - Math.sin(th0)), y1 = d1 * r * (Math.cos(th0) - Math.cos(phi));
        const x2 = -d2 * r * Math.sin(phi), y2 = d2 * r * (Math.cos(phi) - 1);
        const ls = Math.abs(Math.sin(phi)) > 1e-9 ? -(y0 + y1 + y2) / Math.sin(phi) : 0;
        if (ls >= -1e-9) sCandidates.push(s0 + x1 + Math.max(0, ls) * Math.cos(phi) + x2);
      }
    }
    for (const sc of sCandidates) {
      for (const off of [-1e-7, 0, 1e-7]) {
        const words = PathToCircle.words(p0, pose(line, sc + off), r);
        for (const word of PathToCircle.WORDS) {
          if (words[word] && (!best || words[word].length < best.length)) best = { word, s: sc + off, length: words[word].length };
        }
      }
    }
    if (best) {
      best.end = pose(line, best.s);
      best.tpq = PathToCircle.words(p0, best.end, r)[best.word].tpq;
    }
    return best;
  }

  const TAU = 2 * Math.PI;
  const mod = (a) => { const m = ((a % TAU) + TAU) % TAU; return TAU - m < 1e-13 ? 0 : m; };
  const wrap = (a) => Math.atan2(Math.sin(a), Math.cos(a));

  // Eight-point Gauss-Legendre quadrature on [0, 1] in n panels.
  const GL_X = [
    -0.9602898564975363, -0.7966664774136267, -0.5255324099163290, -0.1834346424956498,
     0.1834346424956498,  0.5255324099163290,  0.7966664774136267,  0.9602898564975363,
  ];
  const GL_W = [
    0.1012285362903763, 0.2223810344533745, 0.3137066458778873, 0.3626837833783620,
    0.3626837833783620, 0.3137066458778873, 0.2223810344533745, 0.1012285362903763,
  ];
  function quad01(fn, panels) {
    let sum = 0;
    for (let i = 0; i < panels; i++) {
      for (let j = 0; j < 8; j++) sum += GL_W[j] * fn((i + 0.5 + 0.5 * GL_X[j]) / panels);
    }
    return sum / (2 * panels);
  }

  // Advance pose q = {x, y, th} by arc length s along a segment with initial
  // curvature k and constant sharpness c = dk/ds.
  function advance(q, k, c, s) {
    if (s <= 0) return { x: q.x, y: q.y, th: q.th };
    if (Math.abs(c) < 1e-15) {
      if (Math.abs(k) < 1e-15) {
        return { x: q.x + s * Math.cos(q.th), y: q.y + s * Math.sin(q.th), th: q.th };
      }
      const th1 = q.th + k * s;
      return {
        x: q.x + (Math.sin(th1) - Math.sin(q.th)) / k,
        y: q.y - (Math.cos(th1) - Math.cos(q.th)) / k,
        th: th1,
      };
    }
    const turn = Math.abs(k * s) + 0.5 * Math.abs(c) * s * s;
    const panels = Math.max(2, Math.ceil(turn / 0.4));
    const th = (u) => q.th + k * u + 0.5 * c * u * u;
    return {
      x: q.x + s * quad01((t) => Math.cos(th(t * s)), panels),
      y: q.y + s * quad01((t) => Math.sin(th(t * s)), panels),
      th: th(s),
    };
  }

  function makeCCParams(r, smax) {
    const kmax = 1 / r, tr = kmax / smax, dsat = kmax * tr;
    let Ic = 0, Is = 0;
    if (dsat <= TAU + 1e-9) {
      const panels = Math.max(2, Math.ceil(dsat / 0.4));
      Ic = quad01((v) => Math.cos(0.5 * dsat * v * v), panels);
      Is = quad01((v) => Math.sin(0.5 * dsat * v * v), panels);
    }
    const A = (2 / kmax) * Math.cos(0.5 * dsat) + 2 * tr * Is;
    const B = -(2 / kmax) * Math.sin(0.5 * dsat) + 2 * tr * Ic;
    return { r, kmax, smax, tr, dsat, A, B };
  }

  // Chord length C(delta) of a symmetric bang-bang continuous-curvature turn
  // from curvature 0 to 0 with total heading deflection delta >= 0.
  function ccChord(delta, p) {
    if (delta <= 1e-15) return 0;
    if (delta <= p.dsat) {
      const ell = Math.sqrt(delta / p.smax);
      const panels = Math.max(2, Math.ceil(delta / 0.4));
      return 2 * ell * quad01((v) => Math.cos(0.5 * delta * (1 - v * v)), panels);
    }
    return p.A * Math.sin(0.5 * delta) + p.B * Math.cos(0.5 * delta);
  }

  function ccTurnLen(delta, p) {
    if (delta <= 1e-15) return 0;
    if (delta <= p.dsat) return 2 * Math.sqrt(delta / p.smax);
    return p.tr + delta / p.kmax;
  }

  function ccTurnSegments(delta, d, p) {
    if (delta <= 1e-13) return [];
    if (delta <= p.dsat) {
      const ell = Math.sqrt(delta / p.smax);
      const kp = d * p.smax * ell;
      return [
        { len: ell, k: 0, c: d * p.smax },
        { len: ell, k: kp, c: -d * p.smax },
      ];
    }
    const arc = (delta - p.dsat) / p.kmax;
    const km = d * p.kmax;
    const segs = [{ len: p.tr, k: 0, c: d * p.smax }];
    if (arc > 1e-13) segs.push({ len: arc, k: km, c: 0 });
    segs.push({ len: p.tr, k: km, c: -d * p.smax });
    return segs;
  }

  // Drop negligible segments, merge adjacent segments of equal sharpness
  // (e.g., the middle inflection clothoid of a 2-turn S-curve), and propagate
  // exact continuous curvature starting from k(0) = 0.
  function normalizeSegments(raw) {
    const out = [];
    for (const seg of raw) {
      if (seg.len <= 1e-12) continue;
      if (out.length && Math.abs(out[out.length - 1].c - seg.c) < 1e-12) {
        out[out.length - 1].len += seg.len;
      } else {
        out.push({ len: seg.len, k: seg.k, c: seg.c });
      }
    }
    let kCur = 0;
    for (const seg of out) {
      seg.k = kCur;
      kCur += seg.c * seg.len;
    }
    return out;
  }

  // Minimal-length G2 continuous-curvature return path from p0 onto directed
  // line `line`, with k(0) = k(L) = 0, |k(s)| <= 1/r, and |dk/ds| <= smax.
  // Inspired by T. Tuttle and J. P. Wilhelm (Frontiers in Aerospace
  // Engineering, 2022), using exact symmetric bang-bang clothoid/arc turns
  // and optional straight segments so every offset pose has a valid return.
  function dipFamily(y0, th0, r, smax, bestLength, consider) {
    const K = 1 / r;
    for (const d of [1, -1]) {
      for (const extra of [0, TAU]) {
        const delta = mod(-d * th0) + extra;
        // Segments for middle level m and peaks p1, p2 with total hold H split as a, H - a.
        const build = (m, p1, p2, a) => {
          const H = (delta - (p1 * p1 + p2 * p2 - m * m) / smax) / K;
          if (H < -1e-12 || (p1 < K && a > 1e-12) || (p2 < K && H - a > 1e-12) || a < -1e-12 || a > H + 1e-12) return null;
          const c = d * smax;
          return [
            { len: p1 / smax, k: 0, c },
            { len: Math.max(0, a), k: d * p1, c: 0 },
            { len: (p1 - m) / smax, k: d * p1, c: -c },
            { len: (p2 - m) / smax, k: d * m, c },
            { len: Math.max(0, H - a), k: d * p2, c: 0 },
            { len: p2 / smax, k: d * p2, c: -c },
          ];
        };
        const yEnd = (segs) => {
          let q = { x: 0, y: y0, th: th0 };
          for (const g of segs) q = advance(q, g.k, g.c, g.len);
          return q.y;
        };
        const lengthOf = (segs) => segs.reduce((sum, g) => sum + g.len, 0);
        // Shortest root in the free variable v of one subfamily at middle level m.
        const solveAt = (m, kind) => {
          let lo, hi, make;
          if (kind === 0) { // both peaks at 1/r, v = hold a
            lo = 0;
            hi = (delta - (2 * K * K - m * m) / smax) / K;
            make = (v) => build(m, K, K, v);
          } else { // one peak at 1/r, v = the other peak
            lo = Math.max(m, 0);
            hi = K;
            make = (v) => {
              const p1 = kind === 1 ? K : v, p2 = kind === 1 ? v : K;
              const H = (delta - (K * K + v * v - m * m) / smax) / K;
              return build(m, p1, p2, kind === 1 ? H : 0);
            };
          }
          if (!(hi >= lo)) return null;
          const n = 16;
          let found = null, prevV = null, prevY = null;
          for (let i = 0; i <= n; i++) {
            const v = lo + (hi - lo) * i / n, segs = make(v);
            const y = segs ? yEnd(segs) : null;
            if (y !== null && prevY !== null && y * prevY <= 0) {
              let a = prevV, b = v, ya = prevY;
              for (let it = 0; it < 40; it++) {
                const mid = 0.5 * (a + b), sm = make(mid);
                if (!sm) break;
                const ym = yEnd(sm);
                if (ya * ym <= 0) b = mid; else { a = mid; ya = ym; }
              }
              const root = make(0.5 * (a + b));
              if (root && Math.abs(yEnd(root)) < 1e-8) {
                const L = lengthOf(root);
                if (!found || L < found.L) found = { L, segs: root };
              }
            }
            prevV = v;
            prevY = y;
          }
          return found;
        };
        for (let kind = 0; kind < 3; kind++) {
          const M = 40, step = 2 * K / M;
          let local = null, at = 0;
          for (let i = 0; i <= M; i++) {
            const m = -K + step * i;
            // lower bound on the length of the symmetric subfamily
            if (kind === 0 && (4 * K - 2 * m) / smax + (delta - (2 * K * K - m * m) / smax) / K >= bestLength()) continue;
            const root = solveAt(m, kind);
            if (root && (!local || root.L < local.L)) { local = root; at = m; }
          }
          if (!local || local.L > 1.2 * bestLength()) continue;
          for (let h = step / 2; h > 1e-6; h /= 2) {
            for (const m of [at - h, at + h]) {
              if (m < -K || m > K) continue;
              const root = solveAt(m, kind);
              if (root && root.L < local.L) { local = root; at = m; }
            }
          }
          if (local.L < bestLength()) {
            const turnName = d > 0 ? 'L' : 'R';
            consider(local.L, at < 0 ? turnName + (d > 0 ? 'R' : 'L') + turnName : turnName + turnName, local.segs);
          }
        }
      }
    }
  }

  function solveClothoid(p0, line, r, smax) {
    if (!(r > 0 && smax > 0)) return null;
    const cL = Math.cos(line.th), sL = Math.sin(line.th);
    const dx0 = p0.x - line.x, dy0 = p0.y - line.y;
    const sProj = dx0 * cL + dy0 * sL;
    const y0 = -dx0 * sL + dy0 * cL;
    const th0 = wrap(p0.th - line.th);
    const p = makeCCParams(r, smax);

    if (Math.hypot(y0, th0) < 1e-12) {
      return {
        word: 'S', segments: [], length: 0, s: sProj,
        end: pose(line, sProj), peakK: 0, r, smax,
      };
    }

    let best = null;
    function consider(length, word, rawSegs) {
      if (!Number.isFinite(length) || length < -1e-12) return;
      if (!best || length < best.length) best = { length: Math.max(0, length), word, rawSegs };
    }

    // Family 1: Straight-then-turn (SL, SR) and single turn (L, R), including
    // reduced-curvature single turns (k_sub <= 1/r, full sharpness +-smax).
    for (const d of [1, -1]) {
      const dirName = d > 0 ? 'L' : 'R';
      const delta = mod(-d * th0);
      const sinMid = Math.sin(th0 + 0.5 * d * delta);
      const c0 = ccChord(delta, p);
      const dyTurn = c0 * sinMid;
      if (Math.abs(Math.sin(th0)) > 1e-12) {
        const ls = -(y0 + dyTurn) / Math.sin(th0);
        if (ls >= -1e-11) {
          const sLen = Math.max(0, ls);
          const segs = sLen > 1e-11 ? [{ len: sLen, k: 0, c: 0 }].concat(ccTurnSegments(delta, d, p)) : ccTurnSegments(delta, d, p);
          consider(sLen + ccTurnLen(delta, p), sLen > 1e-10 ? 'S' + dirName : dirName, segs);
        }
      } else if (Math.abs(y0 + dyTurn) < 1e-10) {
        consider(ccTurnLen(delta, p), dirName, ccTurnSegments(delta, d, p));
      }

      if (delta > 1e-9 && Math.abs(sinMid) > 1e-12) {
        const targetChord = -y0 / sinMid;
        if (targetChord >= c0 - 1e-10 && targetChord > 0) {
          if (Math.abs(targetChord - c0) < 1e-10) {
            consider(ccTurnLen(delta, p), dirName, ccTurnSegments(delta, d, p));
          } else {
            const rLo = Math.max(r, 1 / Math.sqrt(delta * smax));
            let rHi = Math.max(rLo * 2, targetChord / Math.max(0.05, Math.sin(0.5 * delta)) + 2);
            while (ccChord(delta, makeCCParams(rHi, smax)) < targetChord && rHi < 1e6) rHi *= 2;
            if (ccChord(delta, makeCCParams(rHi, smax)) >= targetChord) {
              let lo = rLo, hi = rHi;
              for (let it = 0; it < 60; it++) {
                const mid = 0.5 * (lo + hi);
                if (ccChord(delta, makeCCParams(mid, smax)) < targetChord) lo = mid; else hi = mid;
              }
              const pSub = makeCCParams(0.5 * (lo + hi), smax);
              if (Math.abs(y0 + ccChord(delta, pSub) * sinMid) < 1e-9) {
                consider(ccTurnLen(delta, pSub), dirName, ccTurnSegments(delta, d, pSub));
              }
            }
          }
        }
      }
    }

    // Family 2: Turn-straight-turn (LSL, RSR, LSR, RSL) and two-turn (LR, RL,
    // LL, RR when straight length is zero), split at heading-wrap breakpoints.
    const rawBps = [-Math.PI, 0, Math.PI, th0].sort((a, b) => a - b);
    const bps = [rawBps[0]];
    for (let i = 1; i < rawBps.length; i++) {
      if (rawBps[i] - bps[bps.length - 1] > 1e-12) bps.push(rawBps[i]);
    }
    const edgeFracs = [1e-10, 1e-8, 1e-6, 1e-4, 1e-2];
    const GR = 0.5 * (Math.sqrt(5) - 1);

    for (const d1 of [1, -1]) {
      const n1 = d1 > 0 ? 'L' : 'R';
      for (const d2 of [1, -1]) {
        const n2 = d2 > 0 ? 'L' : 'R';
        for (let bi = 0; bi < bps.length - 1; bi++) {
          const a = bps[bi], b = bps[bi + 1], span = b - a;
          const eps = 1e-12 * span;
          const lo = a + eps, hi = b - eps;
          if (hi <= lo) continue;

          const evalG = (thm) => {
            const dlt1 = mod(d1 * (thm - th0));
            const dlt2 = mod(-d2 * thm);
            const dy1 = ccChord(dlt1, p) * Math.sin(th0 + 0.5 * d1 * dlt1);
            const dy2 = ccChord(dlt2, p) * Math.sin(thm + 0.5 * d2 * dlt2);
            return { g: y0 + dy1 + dy2, dlt1, dlt2 };
          };
          const evalF = (thm) => {
            const ev = evalG(thm);
            const s = Math.sin(thm);
            if (Math.abs(s) < 1e-12) return null;
            const ls = -ev.g / s;
            if (ls < -1e-11) return null;
            const sLen = Math.max(0, ls);
            return {
              L: ccTurnLen(ev.dlt1, p) + sLen + ccTurnLen(ev.dlt2, p),
              ls: sLen, dlt1: ev.dlt1, dlt2: ev.dlt2,
            };
          };

          const M = 48;
          const grid = [];
          for (let k = 0; k <= M; k++) grid.push(lo + (hi - lo) * k / M);
          for (const f of edgeFracs) {
            const p1 = a + f * span, p2 = b - f * span;
            if (p1 > lo && p1 < hi) grid.push(p1);
            if (p2 > lo && p2 < hi) grid.push(p2);
          }
          for (const special of [-0.5 * Math.PI, 0.5 * Math.PI]) {
            if (special > lo && special < hi) grid.push(special);
          }
          grid.sort((u, v) => u - v);
          const ths = [grid[0]];
          for (let k = 1; k < grid.length; k++) {
            if (grid[k] - ths[ths.length - 1] > 1e-14) ths.push(grid[k]);
          }

          const G = ths.length;
          const gs = new Array(G);
          const Fs = new Array(G);
          for (let k = 0; k < G; k++) {
            const ev = evalG(ths[k]);
            gs[k] = ev.g;
            const s = Math.sin(ths[k]);
            if (Math.abs(s) >= 1e-12) {
              const ls = -ev.g / s;
              Fs[k] = ls >= -1e-11 ? ccTurnLen(ev.dlt1, p) + Math.max(0, ls) + ccTurnLen(ev.dlt2, p) : Infinity;
            } else {
              Fs[k] = Infinity;
            }
          }

          // (a) Roots of g(thm) = 0 (two-turn paths with zero straight length).
          for (let k = 0; k < G - 1; k++) {
            if (gs[k] * gs[k + 1] <= 0) {
              let u = ths[k], v = ths[k + 1], gu = gs[k];
              for (let it = 0; it < 64; it++) {
                const mid = 0.5 * (u + v), gm = evalG(mid).g;
                if (gm === 0 || v - u < 1e-15) { u = v = mid; break; }
                if (gu * gm <= 0) v = mid; else { u = mid; gu = gm; }
              }
              const tStar = 0.5 * (u + v);
              const ev = evalG(tStar);
              if (Math.abs(ev.g) < 1e-9) {
                const segs = ccTurnSegments(ev.dlt1, d1, p).concat(ccTurnSegments(ev.dlt2, d2, p));
                consider(ccTurnLen(ev.dlt1, p) + ccTurnLen(ev.dlt2, p), n1 + n2, segs);
              }
            }
          }

          // (b) Local minima of F(thm) where straight length ls >= 0.
          for (let k = 0; k < G; k++) {
            if (!Number.isFinite(Fs[k])) continue;
            if ((k === 0 || Fs[k] <= Fs[k - 1]) && (k === G - 1 || Fs[k] <= Fs[k + 1])) {
              let u = ths[Math.max(0, k - 1)], v = ths[Math.min(G - 1, k + 1)];
              let c1 = v - GR * (v - u), c2 = u + GR * (v - u);
              let f1 = evalF(c1), f2 = evalF(c2);
              let v1 = f1 ? f1.L : Infinity, v2 = f2 ? f2.L : Infinity;
              for (let it = 0; it < 55; it++) {
                if (v1 < v2) {
                  v = c2; c2 = c1; v2 = v1;
                  c1 = v - GR * (v - u); f1 = evalF(c1); v1 = f1 ? f1.L : Infinity;
                } else {
                  u = c1; c1 = c2; v1 = v2;
                  c2 = u + GR * (v - u); f2 = evalF(c2); v2 = f2 ? f2.L : Infinity;
                }
              }
              const rF = evalF(0.5 * (u + v));
              if (rF) {
                const segs = ccTurnSegments(rF.dlt1, d1, p);
                if (rF.ls > 1e-11) segs.push({ len: rF.ls, k: 0, c: 0 });
                const allSegs = segs.concat(ccTurnSegments(rF.dlt2, d2, p));
                const word = rF.ls > 1e-10 ? n1 + 'S' + n2 : n1 + n2;
                consider(rF.L, word, allSegs);
              }
            }
          }
        }
      }
    }

    // Family 3: Four-segment bang-bang clothoids (c = [d*smax, -d*smax, d*smax, -d*smax]),
    // covering W-shaped single-direction turns (where curvature dips without crossing zero)
    // and three-turn LRL/RLR returns when curvature does not saturate.
    if (best) {
      const eval4Y = (d, t1, t2, t3, t4) => {
        const s1 = d * smax, s2 = -s1;
        const k1 = s1 * t1, k2 = k1 + s2 * t2, k3 = k2 + s1 * t3;
        let y = y0, th = th0;
        const segs = [
          [t1, 0, s1], [t2, k1, s2], [t3, k2, s1], [t4, k3, s2],
        ];
        for (let i = 0; i < 4; i++) {
          const len = segs[i][0], k0 = segs[i][1], c = segs[i][2];
          if (len <= 0) continue;
          const turn = Math.abs(k0 * len) + 0.5 * smax * len * len;
          const panels = Math.max(2, Math.ceil(turn / 0.4));
          y += len * quad01((u) => Math.sin(th + k0 * u * len + 0.5 * c * (u * len) * (u * len)), panels);
          th += k0 * len + 0.5 * c * len * len;
        }
        return y;
      };
      const eval4At = (d, A, t1, t2) => {
        if (t1 <= 0 || t1 > p.tr + 1e-12 || t2 <= 0 || t2 > t1 + p.tr + 1e-12) return null;
        const rhs = t2 * t2 - 2 * t1 * t2 + A;
        if (rhs < 0) return null;
        const t4 = Math.sqrt(rhs);
        if (t4 > p.tr + 1e-12) return null;
        const t3 = t2 - t1 + t4;
        if (t3 < 0) return null;
        return { t1, t2, t3, t4, L: 2 * (t2 + t4) };
      };
      const solveT2ForT1 = (d, A, t1, t2Lo, t2Hi, bestL) => {
        const N2 = 32;
        let prevY = null, prevT2 = 0, bestRoot = null;
        for (let j = 0; j <= N2; j++) {
          const t2 = t2Lo + ((t2Hi - t2Lo) * j) / N2;
          const st = eval4At(d, A, t1, t2);
          if (!st || st.L > bestL * 1.15) { prevY = null; continue; }
          const yv = eval4Y(d, t1, t2, st.t3, st.t4);
          if (prevY !== null && prevY * yv <= 0) {
            let lo = prevT2, hi = t2, ylo = prevY;
            for (let it = 0; it < 52; it++) {
              const mid = 0.5 * (lo + hi);
              const sm = eval4At(d, A, t1, mid);
              if (!sm) break;
              const ym = eval4Y(d, t1, mid, sm.t3, sm.t4);
              if (ym === 0 || hi - lo < 1e-14) { lo = hi = mid; break; }
              if (ylo * ym <= 0) hi = mid; else { lo = mid; ylo = ym; }
            }
            const t2s = 0.5 * (lo + hi);
            const ss = eval4At(d, A, t1, t2s);
            if (ss && ss.L < bestL * 1.12 && Math.abs(eval4Y(d, t1, t2s, ss.t3, ss.t4)) < 1e-9) {
              if (!bestRoot || ss.L < bestRoot.L) bestRoot = ss;
            }
          }
          prevY = yv; prevT2 = t2;
        }
        return bestRoot;
      };

      for (const d of [1, -1]) {
        const dirMain = d > 0 ? 'L' : 'R';
        const dirMid = d > 0 ? 'R' : 'L';
        for (const mTurn of [-1, 0, 1]) {
          const A = (d * (-th0 + TAU * mTurn)) / smax;
          if (A < -p.tr * p.tr || A > 2 * p.tr * p.tr) continue;
          const t1Max = Math.min(p.tr, 0.5 * best.length);
          if (t1Max <= 1e-9) continue;
          const N1 = 20;
          const t1Grid = [];
          const roots = [];
          for (let i = 1; i <= N1; i++) {
            const t1 = (t1Max * i) / N1;
            const t2Max = Math.min(t1 + p.tr, 0.5 * best.length);
            if (t2Max <= 1e-9) continue;
            t1Grid.push(t1);
            roots.push(solveT2ForT1(d, A, t1, 1e-7 * t2Max, t2Max, best.length));
          }
          for (let i = 0; i < roots.length; i++) {
            if (!roots[i] || roots[i].L > best.length * 1.08) continue;
            const Li = roots[i].L;
            const prevL = i > 0 && roots[i - 1] ? roots[i - 1].L : Infinity;
            const nextL = i + 1 < roots.length && roots[i + 1] ? roots[i + 1].L : Infinity;
            if (Li <= prevL && Li <= nextL) {
              let u = i > 0 ? t1Grid[i - 1] : 1e-6 * t1Max;
              let v = i + 1 < t1Grid.length ? t1Grid[i + 1] : t1Max;
              const evalOpt = (t1) => {
                const t2Max = Math.min(t1 + p.tr, 0.5 * best.length);
                return t2Max > 1e-9 ? solveT2ForT1(d, A, t1, 1e-7 * t2Max, t2Max, best.length) : null;
              };
              let c1 = v - GR * (v - u), c2 = u + GR * (v - u);
              let r1 = evalOpt(c1), r2 = evalOpt(c2);
              let v1 = r1 ? r1.L : Infinity, v2 = r2 ? r2.L : Infinity;
              let bestLoc = roots[i];
              if (r1 && r1.L < bestLoc.L) bestLoc = r1;
              if (r2 && r2.L < bestLoc.L) bestLoc = r2;
              for (let it = 0; it < 24; it++) {
                if (v1 < v2) {
                  v = c2; c2 = c1; r2 = r1; v2 = v1;
                  c1 = v - GR * (v - u); r1 = evalOpt(c1); v1 = r1 ? r1.L : Infinity;
                  if (r1 && r1.L < bestLoc.L) bestLoc = r1;
                } else {
                  u = c1; c1 = c2; r1 = r2; v1 = v2;
                  c2 = u + GR * (v - u); r2 = evalOpt(c2); v2 = r2 ? r2.L : Infinity;
                  if (r2 && r2.L < bestLoc.L) bestLoc = r2;
                }
              }
              if (bestLoc && bestLoc.L < best.length) {
                const s1 = d * smax, s2 = -s1;
                const k1 = s1 * bestLoc.t1;
                const k2 = k1 + s2 * bestLoc.t2;
                const k3 = k2 + s1 * bestLoc.t3;
                const word = bestLoc.t1 - bestLoc.t2 < -1e-9 ? dirMain + dirMid + dirMain : dirMain;
                consider(bestLoc.L, word, [
                  { len: bestLoc.t1, k: 0, c: s1 },
                  { len: bestLoc.t2, k: k1, c: s2 },
                  { len: bestLoc.t3, k: k2, c: s1 },
                  { len: bestLoc.t4, k: k3, c: s2 },
                ]);
              }
            }
          }
        }
      }
    }

    // Family 4: two turns of the same sense whose curvature dips to a level m
    // between them without the straight segment (p1 up to m up to p2, peaks p1
    // and p2, hold a at p1 = 1/r and hold b at p2 = 1/r).
    if (best) dipFamily(y0, th0, r, smax, () => best.length, consider);

    if (!best) return null;
    const segments = normalizeSegments(best.rawSegs);
    const length = segments.reduce((acc, seg) => acc + seg.len, 0);
    let q = { x: p0.x, y: p0.y, th: p0.th };
    let peakK = 0;
    for (const seg of segments) {
      peakK = Math.max(peakK, Math.abs(seg.k), Math.abs(seg.k + seg.c * seg.len));
      q = advance(q, seg.k, seg.c, seg.len);
    }
    const sEnd = (q.x - line.x) * cL + (q.y - line.y) * sL;
    return {
      word: best.word,
      segments,
      length,
      s: sEnd,
      end: { x: q.x, y: q.y, th: line.th },
      peakK,
      r,
      smax,
    };
  }

  // Sample poses {x, y, th, s, k} along a continuous-curvature segment list.
  function sampleClothoid(p0, segments, step = 0.05) {
    let q = { x: p0.x, y: p0.y, th: p0.th }, s = 0;
    const pts = [{ x: q.x, y: q.y, th: q.th, s: 0, k: segments.length ? segments[0].k : 0 }];
    for (const g of segments) {
      if (g.len <= 0) continue;
      const n = Math.max(1, Math.ceil(g.len / step), Math.ceil(Math.abs(g.c) * g.len * g.len));
      const h = g.len / n;
      for (let i = 0; i < n; i++) {
        q = advance(q, g.k + g.c * i * h, g.c, h);
        s += h;
        pts.push({ x: q.x, y: q.y, th: q.th, s, k: g.k + g.c * (i + 1) * h });
      }
    }
    return pts;
  }

  return { pose, solve, solveClothoid, sampleClothoid, advance };
})();
