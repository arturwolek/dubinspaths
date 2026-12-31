// Path of prescribed length for one Dubins car (no DOM).
// Requires js/dubins-core.js and js/cooperative-timing.js.

const PrescribedLength = (() => {
  const Coop = typeof CoopTiming !== 'undefined' ? CoopTiming : require('./cooperative-timing.js');
  const TWO_PI = 2 * Math.PI, HALF_PI = Math.PI / 2, TOL = 1e-9;
  const mod2pi = (a) => ((a % TWO_PI) + TWO_PI) % TWO_PI;
  const turnDiff = (a) => a - TWO_PI * Math.round(a / TWO_PI);
  const wrapZero = (a) => {
    const w = mod2pi(a);
    return (w > TWO_PI - 1e-12 || w < 1e-12) ? 0 : w;
  };

  const same = Coop.samePose, dubinsWords = Coop.wordsAll;

  function advanceExact(p, [kind, length, rho]) {
    if (kind === 'S' || !Number.isFinite(rho)) {
      return { x: p.x + length * Math.cos(p.th), y: p.y + length * Math.sin(p.th), th: p.th };
    }
    const s = kind === 'L' ? 1 : -1;
    const dth = s * length / rho;
    const half = 0.5 * dth;
    const h2 = half * half;
    const sinc = Math.abs(half) < 1e-4 ? 1 - h2 / 6 + (h2 * h2) / 120 : Math.sin(half) / half;
    return {
      x: p.x + length * sinc * Math.cos(p.th + half),
      y: p.y + length * sinc * Math.sin(p.th + half),
      th: p.th + dth,
    };
  }

  const endPoseExact = (p0, segs) => segs.reduce(advanceExact, p0);

  function simplifyActive(segs) {
    const out = [];
    for (const [kind, length, rho] of segs) {
      if (!(length > 1e-10)) continue;
      const kappa = (kind === 'S' || !Number.isFinite(rho)) ? 0 : (kind === 'L' ? 1 / rho : -1 / rho);
      if (out.length && Math.abs(out[out.length - 1].kappa - kappa) <= 1e-9) {
        out[out.length - 1].length += length;
      } else {
        out.push({ kind, length, rho, kappa });
      }
    }
    return out;
  }

  function countSwitches(segs) {
    if (!segs || !segs.length) return 0;
    return Math.max(0, simplifyActive(segs).length - 1);
  }

  function changeoverPoints(p0, segs) {
    const active = simplifyActive(segs);
    const pts = [];
    let p = p0;
    for (let i = 0; i < active.length - 1; i++) {
      p = advanceExact(p, [active[i].kind, active[i].length, active[i].rho]);
      pts.push({ x: p.x, y: p.y });
    }
    return pts;
  }

  function shortest(p0, p1, r) {
    let best = { word: '', segs: [], length: 0 };
    if (same(p0, p1)) return best;
    best.length = Infinity;
    for (const [word, segs] of Object.entries(dubinsWords(p0, p1, r))) {
      const length = Coop.pathLength(segs);
      if (length < best.length) best = { word, segs, length };
    }
    return best;
  }

  // Closed intervals of attainable lengths (the upper end may be Infinity).
  // reason: "gap", "ccc", "turn", "straight", "circles", or "order".
  function attainable(p0, p1, r) {
    const { lm, word, reason, l1, l2 } = Coop.classify(p0, p1, r);
    const intervals = l1 === null ? [[lm, Infinity]] : [[lm, l1], [l2, Infinity]];
    return { lm, word, reason, intervals };
  }

  const isAttainable = (info, length) => info.intervals.some(([lo, hi]) => length >= lo - TOL && length <= hi + TOL);

  // Segments [kind, length, radius] of a path of the given length, or null.
  function path(p0, p1, r, length) {
    const info = attainable(p0, p1, r);
    if (!isAttainable(info, length)) return null;
    if (same(p0, p1)) return length < TOL ? [] : [['L', length, length / TWO_PI]];
    if (length < info.lm + TOL) return shortest(p0, p1, r).segs;
    // In the ill-conditioned cases of degenerate words, the constructions are
    // repeated with the goal moved forward by a very small distance.
    for (const shift of [0, 1e-7 * r]) {
      const goal = { x: p1.x + shift * Math.cos(p1.th), y: p1.y + shift * Math.sin(p1.th), th: p1.th };
      const segs = Coop.ELONGATE.exact(p0, goal, r, length);
      if (!segs) continue;
      const end = Coop.endPose(p0, segs);
      const miss = Math.hypot(end.x - p1.x, end.y - p1.y) + Math.abs(turnDiff(end.th - p1.th));
      if (miss <= 1e-5 && Math.abs(Coop.pathLength(segs) - length) <= 1e-5) return segs;
    }
    return null;
  }

  // Evaluate C_{r1} C_{r2} C_{r3} on hyperbola branch eps in {+1, -1} at k in (-pi/2, pi/2)
  // following Rao and Tripathy (2025), using cancellation-free unit normals in the rotated frame.
  function evalBranch(p0, p1, r1, r3, eps, k, rMin, geom) {
    const u = Math.cos(k), v = Math.sin(k);
    if (u <= 1e-15) return null;
    const { cbar, bbar, delta, cMinusAbsD, nx, ny } = geom;
    const r2 = 0.5 * (r1 + r3) + eps * cbar / u;
    if (!Number.isFinite(r2) || Math.abs(r2) < rMin - 1e-11) return null;

    const absD = Math.abs(delta);
    const sh = Math.sin(0.5 * k);
    const oneMinusU = 2 * sh * sh;
    const d1 = eps * delta < 0 ? cMinusAbsD + absD * oneMinusU : cbar + eps * delta * u;
    const d2 = eps * delta > 0 ? cMinusAbsD + absD * oneMinusU : cbar - eps * delta * u;
    if (!(d1 > 0) || !(d2 > 0)) return null;
    const n1xp = (eps * delta < 0 ? eps * (cMinusAbsD - cbar * oneMinusU) : delta + eps * cbar * u) / d1;
    const n1yp = (eps * bbar * v) / d1;
    const n2xp = (eps * delta > 0 ? -eps * (cMinusAbsD - cbar * oneMinusU) : delta - eps * cbar * u) / d2;
    const n2yp = (eps * bbar * v) / d2;

    const n1x = nx * n1xp - ny * n1yp;
    const n1y = ny * n1xp + nx * n1yp;
    const n2x = nx * n2xp - ny * n2yp;
    const n2y = ny * n2xp + nx * n2yp;

    const psi1 = Math.atan2(-n1x, n1y);
    const psi2 = Math.atan2(-n2x, n2y);

    const s1 = r1 > 0 ? 1 : -1;
    const s2 = r2 > 0 ? 1 : -1;
    const s3 = r3 > 0 ? 1 : -1;

    const gamma = v >= 0 ? 2 * Math.atan2(bbar * u, cbar * v) : -2 * Math.atan2(bbar * u, -cbar * v);
    const th1 = wrapZero(s1 * (psi1 - p0.th));
    const th3 = wrapZero(s3 * (p1.th - psi2));
    const th2 = s2 * gamma >= 0 ? Math.abs(gamma) : TWO_PI - Math.abs(gamma);

    const l1 = th1 * Math.abs(r1);
    const l2 = th2 * Math.abs(r2);
    const l3 = th3 * Math.abs(r3);
    const k1 = r1 > 0 ? 'L' : 'R';
    const k2 = r2 > 0 ? 'L' : 'R';
    const k3 = r3 > 0 ? 'L' : 'R';
    const segs = [[k1, l1, Math.abs(r1)], [k2, l2, Math.abs(r2)], [k3, l3, Math.abs(r3)]];
    return {
      segs,
      length: l1 + l2 + l3,
      word: k1 + k2 + k3,
      radii: [r1, r2, r3],
      k,
    };
  }

  // Exact closed-form jump discontinuities k_a (c1 = A) and k_b (c2 = B) from Lemma 6.
  function branchDiscontinuities(p0, p1, eps, geom) {
    const { cbar, delta, cMinusAbsD, nx, ny } = geom;
    const absD = Math.abs(delta);
    const pts = [];
    const nAx = -Math.sin(p0.th), nAy = Math.cos(p0.th);
    const px = nx * nAx + ny * nAy;
    const py = -ny * nAx + nx * nAy;
    const denA = px * delta > 0 ? cMinusAbsD + absD * (py * py) / (1 + Math.abs(px)) : cbar - px * delta;
    const numA = px * delta > 0
      ? Math.sign(px) * (cMinusAbsD - cbar * (py * py) / (1 + Math.abs(px)))
      : px * cbar - delta;
    const ua = denA > 0 ? eps * numA / denA : NaN;
    if (ua > 1e-14 && ua <= 1 + 1e-12) {
      const ka = Math.acos(Math.min(1, ua));
      pts.push(eps * py < 0 ? -ka : ka);
    }
    const nBx = -Math.sin(p1.th), nBy = Math.cos(p1.th);
    const qx = nx * nBx + ny * nBy;
    const qy = -ny * nBx + nx * nBy;
    const denB = qx * delta > 0 ? cMinusAbsD + absD * (qy * qy) / (1 + Math.abs(qx)) : cbar - qx * delta;
    const numB = qx * delta > 0
      ? -Math.sign(qx) * (cMinusAbsD - cbar * (qy * qy) / (1 + Math.abs(qx)))
      : delta - qx * cbar;
    const ub = denB > 0 ? eps * numB / denB : NaN;
    if (ub > 1e-14 && ub <= 1 + 1e-12) {
      const kb = Math.acos(Math.min(1, ub));
      pts.push(eps * qy < 0 ? -kb : kb);
    }
    return pts;
  }

  function solveOnInterval(p0, p1, r1, r3, eps, rMin, geom, lo, hi, target) {
    if (hi <= lo + 1e-13) return null;
    const ks = [lo, hi];
    const N = 48;
    for (let i = 1; i < N; i++) ks.push(lo + (hi - lo) * i / N);
    // Log-spaced refinement near +-pi/2 where |r2| grows rapidly.
    for (const sign of [-1, 1]) {
      const edge = sign * HALF_PI;
      if (Math.abs(lo - edge) < 0.25 || Math.abs(hi - edge) < 0.25) {
        for (let p = 1; p <= 9; p++) {
          const u = Math.pow(10, -p);
          for (const mult of [1, 3]) {
            const um = mult * u;
            if (um < 1) {
              const kk = sign * (HALF_PI - Math.asin(um));
              if (kk > lo && kk < hi) ks.push(kk);
            }
          }
        }
      }
    }
    ks.sort((a, b) => a - b);

    const evals = [];
    let bestNear = null;
    for (let i = 0; i < ks.length; i++) {
      if (i > 0 && ks[i] - ks[i - 1] < 1e-14) continue;
      const res = evalBranch(p0, p1, r1, r3, eps, ks[i], rMin, geom);
      if (!res) { evals.push(null); continue; }
      const f = res.length - target;
      if (Math.abs(f) < 1e-9) return res;
      evals.push({ k: ks[i], f, res });
      if (!bestNear || Math.abs(f) < Math.abs(bestNear.f)) bestNear = { idx: evals.length - 1, f };
      const prev = evals.length >= 2 ? evals[evals.length - 2] : null;
      if (prev && (prev.f > 0) !== (f > 0)) {
        let a = prev.k, fa = prev.f, b = ks[i];
        for (let it = 0; it < 64; it++) {
          const m = 0.5 * (a + b);
          const rm = evalBranch(p0, p1, r1, r3, eps, m, rMin, geom);
          if (!rm) break;
          const fm = rm.length - target;
          if (Math.abs(fm) < 1e-11) return rm;
          if ((fm > 0) === (fa > 0)) { a = m; fa = fm; } else { b = m; }
        }
        const rm = evalBranch(p0, p1, r1, r3, eps, 0.5 * (a + b), rMin, geom);
        if (rm && Math.abs(rm.length - target) < 1e-6) return rm;
      }
    }

    // Golden-section search around a near-tangential local minimum of |L(k) - target|.
    if (bestNear && Math.abs(bestNear.f) < 0.1) {
      const idx = bestNear.idx;
      const left = idx > 0 && evals[idx - 1] ? evals[idx - 1].k : evals[idx].k;
      const right = idx + 1 < evals.length && evals[idx + 1] ? evals[idx + 1].k : evals[idx].k;
      if (right > left + 1e-13) {
        let a = left, b = right;
        const gr = 0.6180339887498949;
        let c = b - gr * (b - a), d = a + gr * (b - a);
        const absF = (kk) => {
          const r0 = evalBranch(p0, p1, r1, r3, eps, kk, rMin, geom);
          return r0 ? Math.abs(r0.length - target) : Infinity;
        };
        let fc = absF(c), fd = absF(d);
        for (let it = 0; it < 50; it++) {
          if (fc < fd) { b = d; d = c; fd = fc; c = b - gr * (b - a); fc = absF(c); }
          else { a = c; c = d; fc = fd; d = a + gr * (b - a); fd = absF(d); }
        }
        const rm = evalBranch(p0, p1, r1, r3, eps, 0.5 * (a + b), rMin, geom);
        if (rm && Math.abs(rm.length - target) < 1e-6) return rm;
      }
    }
    return null;
  }

  function validateCandidate(p0, p1, rMin, target, cand) {
    if (!cand || !cand.segs) return null;
    let total = 0;
    for (const [kind, length, rho] of cand.segs) {
      if (!Number.isFinite(length) || length < -1e-12) return null;
      if (kind !== 'S' && (!Number.isFinite(rho) || rho < rMin - 1e-11)) return null;
      total += length;
    }
    if (Math.abs(total - target) > 1e-6) return null;
    const end = endPoseExact(p0, cand.segs);
    const posErr = Math.hypot(end.x - p1.x, end.y - p1.y);
    const thErr = Math.abs(turnDiff(end.th - p1.th));
    if (posErr > 1e-8 || thErr > 1e-8) return null;
    const switches = countSwitches(cand.segs);
    if (switches > 2) return null;
    return {
      segs: cand.segs,
      word: cand.word,
      radii: cand.radii,
      length: total,
      switches,
      changeovers: changeoverPoints(p0, cand.segs),
      k: cand.k !== undefined ? cand.k : null,
    };
  }

  function formatRadiiFromSegs(segs) {
    return segs.map(([kind, , rho]) => (kind === 'S' ? Infinity : (kind === 'L' ? rho : -rho)));
  }

  // Minimum-curvature-discontinuity trajectory of prescribed length (Rao and Tripathy, 2025).
  // Returns { segs, word, radii, length, switches, changeovers, k } or null if infeasible.
  function minDiscontinuity(p0, p1, r, length) {
    if (!Number.isFinite(r) || r <= 0 || !Number.isFinite(length) || length < -TOL) return null;
    const info = attainable(p0, p1, r);
    if (!isAttainable(info, length)) return null;

    // Coincident start and goal: 0 length or a single circle (0 discontinuities).
    if (same(p0, p1)) {
      if (length < TOL) {
        return { segs: [], word: '', radii: [], length: 0, switches: 0, changeovers: [], k: null };
      }
      const rho = length / TWO_PI;
      if (rho < r - 1e-11) return null;
      return {
        segs: [['L', length, rho]],
        word: 'L',
        radii: [rho],
        length,
        switches: 0,
        changeovers: [],
        k: null,
      };
    }

    const valid = [];
    const addCand = (cand) => {
      const ok = validateCandidate(p0, p1, r, length, cand);
      if (ok) valid.push(ok);
    };

    // Limiting Dubins words (CSC as |r2| -> inf per Corollary 1, or exact CCC) and +2*pi*r CSC loops.
    const words = dubinsWords(p0, p1, r);
    for (const [w, segs] of Object.entries(words)) {
      const L = Coop.pathLength(segs);
      if (Math.abs(L - length) <= 1e-7) {
        addCand({ segs, word: w, radii: formatRadiiFromSegs(segs), k: null });
      }
      if (w[1] === 'S' && Math.abs(L + TWO_PI * r - length) <= 1e-7) {
        const s2 = [[segs[0][0], segs[0][1] + TWO_PI * r, segs[0][2]], segs[1], segs[2]];
        addCand({ segs: s2, word: w, radii: formatRadiiFromSegs(s2), k: null });
      }
    }
    for (const s of [1, -1]) {
      const sc = Coop.shortCCC(p0, p1, r, s);
      if (sc && Math.abs(Coop.pathLength(sc) - length) <= 1e-7) {
        const w = s > 0 ? 'LRL' : 'RLR';
        addCand({ segs: sc, word: w, radii: formatRadiiFromSegs(sc), k: null });
      }
    }

    // Degenerate coincident turning circle o1 == o3 (exact 1- or 2-arc internally tangent path).
    for (const s of [1, -1]) {
      const o1x = p0.x - s * r * Math.sin(p0.th), o1y = p0.y + s * r * Math.cos(p0.th);
      const o3x = p1.x - s * r * Math.sin(p1.th), o3y = p1.y + s * r * Math.cos(p1.th);
      if (Math.hypot(o3x - o1x, o3y - o1y) < 1e-9 * r) {
        const kind = s > 0 ? 'L' : 'R';
        const arcLen = mod2pi(s * (p1.th - p0.th)) * r;
        if (Math.abs(length - arcLen) <= 1e-7) {
          addCand({ segs: [[kind, arcLen, r]], word: kind, radii: [s * r], k: null });
        } else if (length >= arcLen + TWO_PI * r - 1e-9) {
          const r2 = Math.max(r, (length - arcLen) / TWO_PI);
          if (Math.abs(r2 - r) <= 1e-9) {
            addCand({ segs: [[kind, length, r]], word: kind, radii: [s * r], k: null });
          } else {
            addCand({
              segs: [[kind, TWO_PI * r2, r2], [kind, arcLen, r]],
              word: kind + kind,
              radii: [s * r2, s * r],
              k: null,
            });
          }
        }
      }
    }

    // Main Rao and Tripathy (2025) solver: all eight C_{r1}C_{r2}C_{r3} branches with r1, r3 in {+r, -r}.
    const dpX = p1.x - p0.x, dpY = p1.y - p0.y;
    const n0x = -Math.sin(p0.th), n0y = Math.cos(p0.th);
    const n1x = -Math.sin(p1.th), n1y = Math.cos(p1.th);
    const sinHalfDth = Math.sin(0.5 * (p1.th - p0.th));
    for (const r1 of [r, -r]) {
      for (const r3 of [r, -r]) {
        const o1x = p0.x + r1 * n0x, o1y = p0.y + r1 * n0y;
        const o3x = p1.x + r3 * n1x, o3y = p1.y + r3 * n1y;
        const dx = o3x - o1x, dy = o3y - o1y;
        const d = Math.hypot(dx, dy);
        const cbar = 0.5 * d, delta = 0.5 * (r3 - r1);
        const diffSq = dpX * dpX + dpY * dpY
          + 2 * (dpX * (r3 * n1x - r1 * n0x) + dpY * (r3 * n1y - r1 * n0y))
          + 4 * r1 * r3 * sinHalfDth * sinHalfDth;
        if (!(diffSq > 1e-28 * r * r) || d <= 1e-15 * r) continue;
        const bbar = 0.5 * Math.sqrt(diffSq);
        const cMinusAbsD = (bbar * bbar) / (cbar + Math.abs(delta));
        const geom = { cbar, bbar, delta, cMinusAbsD, nx: dx / d, ny: dy / d };
        const uEdge = Math.min(1e-7, cbar / Math.max(8 * length, 1e4 * r));
        const kLim = HALF_PI - Math.asin(Math.min(0.5, uEdge));

        for (const eps of [1, -1]) {
          let baseIntervals;
          if (r1 === r3 && ((r1 > 0 && eps === -1) || (r1 < 0 && eps === 1))) {
            if (cbar < 2 * r) {
              const kMin = Math.acos(Math.min(1, cbar / (2 * r)));
              baseIntervals = [[-kLim, -kMin], [kMin, kLim]];
            } else {
              baseIntervals = [[-kLim, kLim]];
            }
          } else {
            baseIntervals = [[-kLim, kLim]];
          }

          const discs = branchDiscontinuities(p0, p1, eps, geom);
          const intervals = [];
          for (const [lo, hi] of baseIntervals) {
            const cuts = discs.filter((c) => c > lo + 1e-11 && c < hi - 1e-11).sort((a, b) => a - b);
            const pts = [lo, ...cuts, hi];
            for (let i = 0; i < pts.length - 1; i++) {
              const a = pts[i] + (i > 0 ? 1e-11 : 0);
              const b = pts[i + 1] - (i < pts.length - 2 ? 1e-11 : 0);
              if (b > a) intervals.push([a, b]);
            }
          }

          for (const [lo, hi] of intervals) {
            const sol = solveOnInterval(p0, p1, r1, r3, eps, r, geom, lo, hi, length);
            if (sol) addCand(sol);
          }
        }
      }
    }

    if (!valid.length) return null;
    // Prefer fewer switches, then exact limiting words over near-asymptotic huge |r2|, then compact |r2|.
    const rank = (c) => {
      const finiteMax = Math.max(...c.radii.map((v) => (Number.isFinite(v) ? Math.abs(v) : 0)));
      const isExactLimit = c.k === null && Math.abs(c.length - length) < 1e-9;
      return isExactLimit ? Math.max(finiteMax, 1e4 * r) : Math.max(finiteMax, c.radii.some((v) => !Number.isFinite(v)) ? 1e12 : 0);
    };
    valid.sort((a, b) => {
      if (a.switches !== b.switches) return a.switches - b.switches;
      return rank(a) - rank(b);
    });
    return valid[0];
  }

  // Evaluate quadratic Bezier curve B(t) = (1-t)^2 P0 + 2t(1-t) P1 + t^2 P2
  // (Variny, Moleski, and Wilhelm, 2025, Eqs. 1-2).
  function qbcEval(p0, p1, p2, t) {
    const u = 1 - t;
    const x = u * u * p0.x + 2 * u * t * p1.x + t * t * p2.x;
    const y = u * u * p0.y + 2 * u * t * p1.y + t * t * p2.y;
    const dx = 2 * u * (p1.x - p0.x) + 2 * t * (p2.x - p1.x);
    const dy = 2 * u * (p1.y - p0.y) + 2 * t * (p2.y - p1.y);
    const ddx = 2 * (p0.x - 2 * p1.x + p2.x);
    const ddy = 2 * (p0.y - 2 * p1.y + p2.y);
    const spd = Math.hypot(dx, dy);
    const k = spd > 1e-12 ? (dx * ddy - dy * ddx) / (spd * spd * spd) : 0;
    return { x, y, dx, dy, th: Math.atan2(dy, dx), k };
  }

  // Exact closed-form arc length of a quadratic Bezier curve
  // (Variny, Moleski, and Wilhelm, 2025, Eq. 3; Manyam et al., 2021, Eq. 3).
  function qbcLength(p0, p1, p2) {
    const ax = p0.x - 2 * p1.x + p2.x;
    const ay = p0.y - 2 * p1.y + p2.y;
    const bx = 2 * (p1.x - p0.x);
    const by = 2 * (p1.y - p0.y);
    const A = 4 * (ax * ax + ay * ay);
    const B = 4 * (ax * bx + ay * by);
    const C = bx * bx + by * by;
    if (A < 1e-14) return Math.sqrt(C);
    const W = Math.sqrt(Math.max(0, A + B + C));
    const sA = Math.sqrt(A);
    const sC = Math.sqrt(C);
    const disc = 4 * C * A - B * B;
    if (disc <= 1e-12 * A * Math.max(C, 1)) {
      const t0 = -B / (2 * A);
      if (t0 > 0 && t0 < 1) return 0.5 * sA * (t0 * t0 + (1 - t0) * (1 - t0));
      return 0.5 * (W + sC);
    }
    const num = 2 * sA + B / sA + 2 * W;
    const den = B / sA + 2 * sC;
    if (!(num > 0 && den > 0)) return 0.5 * (W + sC);
    return (4 * A * sA * W + 2 * sA * B * (W - sC) + disc * Math.log(num / den)) / (8 * A * sA);
  }

  // Exact closed-form maximum curvature of a quadratic Bezier curve
  // (Manyam et al., 2021, Eq. 2, cited by Variny et al., 2025).
  function qbcKmax(p0, p1, p2) {
    const mx = 0.5 * (p0.x + p2.x), my = 0.5 * (p0.y + p2.y);
    const At = 0.5 * Math.abs((p1.x - p0.x) * (p2.y - p0.y) - (p1.y - p0.y) * (p2.x - p0.x));
    if (At < 1e-14) {
      const dot = (p1.x - p0.x) * (p2.x - p1.x) + (p1.y - p0.y) * (p2.y - p1.y);
      return dot >= -1e-12 ? 0 : Infinity;
    }
    const inC1 = (p1.x - p0.x) * (p1.x - mx) + (p1.y - p0.y) * (p1.y - my) <= 0;
    const inC2 = (p1.x - p2.x) * (p1.x - mx) + (p1.y - p2.y) * (p1.y - my) <= 0;
    if (inC1) {
      const d01 = Math.hypot(p1.x - p0.x, p1.y - p0.y);
      return d01 > 1e-12 ? At / (d01 * d01 * d01) : Infinity;
    }
    if (inC2) {
      const d12 = Math.hypot(p2.x - p1.x, p2.y - p1.y);
      return d12 > 1e-12 ? At / (d12 * d12 * d12) : Infinity;
    }
    const dm = Math.hypot(p1.x - mx, p1.y - my);
    return (dm * dm * dm) / (At * At);
  }

  function sampleBezier(curves, step = 0.05) {
    if (!curves || !curves.length) return [];
    const pts = [{ x: curves[0][0].x, y: curves[0][0].y }];
    for (const [p0, p1, p2] of curves) {
      const len = qbcLength(p0, p1, p2);
      const n = Math.max(12, Math.ceil(len / step));
      for (let i = 1; i <= n; i++) {
        const q = qbcEval(p0, p1, p2, i / n);
        pts.push({ x: q.x, y: q.y });
      }
    }
    return pts;
  }

  function goldenMin(f, lo, hi, iters = 32) {
    const gr = 0.6180339887498949;
    let a = lo, b = hi;
    let c = b - gr * (b - a), d = a + gr * (b - a);
    let fc = f(c), fd = f(d);
    for (let i = 0; i < iters; i++) {
      if (fc < fd) { b = d; d = c; fd = fc; c = b - gr * (b - a); fc = f(c); }
      else { a = c; c = d; fc = fd; d = a + gr * (b - a); fd = f(d); }
    }
    const x = 0.5 * (a + b);
    return { x, val: f(x) };
  }

  // Curvature-constrained quadratic Bezier TOA elongation (Variny, Moleski, and
  // Wilhelm, 2025). Matches start and goal positions and target length L under
  // kmax <= 1/r using a single quadratic Bezier (P0, P1, P2) when feasible, or
  // a symmetric G1-continuous two- or three-segment quadratic Bezier chain.
  function bezierToa(p0, p1, r, targetLength) {
    if (!Number.isFinite(r) || r <= 0 || !Number.isFinite(targetLength) || targetLength < -TOL) return null;
    const kLimit = 1 / r;
    const dx = p1.x - p0.x, dy = p1.y - p0.y, d = Math.hypot(dx, dy);
    if (targetLength < d - 1e-9) return null;
    const dubinsShort = shortest(p0, p1, r);

    const mx = 0.5 * (p0.x + p1.x), my = 0.5 * (p0.y + p1.y);
    const tx = d > 1e-9 ? dx / d : Math.cos(p0.th);
    const ty = d > 1e-9 ? dy / d : Math.sin(p0.th);
    const phi = Math.atan2(ty, tx);
    const hint = Math.sin(p0.th - phi) - Math.sin(p1.th - phi);
    const side = hint < -1e-6 ? -1 : 1;
    const nx = -side * ty, ny = side * tx;
    const toWorld = (u, v) => ({ x: mx + u * tx + v * nx, y: my + u * ty + v * ny });

    const pack = (kind, curves, controlPolygon, joinPoints, labels) => {
      const length = curves.reduce((s, c) => s + qbcLength(c[0], c[1], c[2]), 0);
      const kmax = Math.max(0, ...curves.map((c) => qbcKmax(c[0], c[1], c[2])));
      return {
        kind,
        curves,
        controlPolygon,
        joinPoints,
        labels,
        length,
        kmax,
        kLimit,
        chordLength: d,
        dubinsLength: dubinsShort.length,
      };
    };

    if (d < 1e-9 && targetLength < 1e-9) {
      const q0 = { x: p0.x, y: p0.y };
      return pack('1-QBC', [[q0, q0, q0]], [q0, q0, q0], [], ['P0', 'P1', 'P2']);
    }
    // Coincident endpoints (closed loop): regular m-segment G1 quadratic Bezier polygon
    // starting and ending at p0 with tangent (tx, ty) and exact peak curvature <= 1/r.
    if (d < 1e-6 * r && targetLength >= 2 * Math.PI * r - 1e-6) {
      const mList = [4, 6, 8, 10, 12, 16, 24, 32, 48, 64, 96, 128, 192, 256, 360];
      let chosenM = mList[mList.length - 1];
      let chosenMinL = 0;
      let chosenAmin = 0;
      for (const m of mList) {
        const ang = Math.PI / m;
        const sa = Math.sin(ang), ca = Math.cos(ang);
        const aMin = ((r * sa) / (ca * ca)) * (1 + 1e-11);
        const c = aMin * ca, h = aMin * sa;
        const lMin = m * qbcLength({ x: -c, y: 0 }, { x: 0, y: h }, { x: c, y: 0 });
        chosenM = m; chosenMinL = lMin; chosenAmin = aMin;
        if (lMin <= targetLength + 1e-9) break;
      }
      const scale = Math.max(1, targetLength / chosenMinL);
      const a = chosenAmin * scale;
      const ang = Math.PI / chosenM;
      const rIn = (a * Math.cos(ang)) / Math.sin(ang);
      const rOut = rIn / Math.cos(ang);
      const knots = [];
      const ctrls = [];
      for (let j = 0; j < chosenM; j++) {
        const al = -0.5 * Math.PI + (2 * Math.PI * j) / chosenM;
        const be = al + ang;
        knots.push(toWorld(rIn * Math.cos(al), rIn * (1 + Math.sin(al))));
        ctrls.push(toWorld(rOut * Math.cos(be), rIn + rOut * Math.sin(be)));
      }
      const curves = [];
      for (let j = 0; j < chosenM; j++) {
        curves.push([knots[j], ctrls[j], knots[(j + 1) % chosenM]]);
      }
      const poly = [knots[0], ...ctrls, knots[0]];
      const joins = chosenM <= 16 ? knots.slice(1) : [];
      const labels = chosenM <= 8 ? ['P0', ...ctrls.map((_, j) => 'Q' + (j + 1)), 'P0'] : [];
      return pack(chosenM + '-QBC loop (G1)', curves, poly, joins, labels);
    }
    if (d > 1e-9 && Math.abs(targetLength - d) <= 1e-9) {
      const q0 = toWorld(-0.5 * d, 0), q1 = toWorld(0, 0), q2 = toWorld(0.5 * d, 0);
      return pack('1-QBC', [[q0, q1, q2]], [q0, q1, q2], [], ['P0', 'P1', 'P2']);
    }

    // Stage 1: Single quadratic Bezier (P0, P1, P2) with P1 on perpendicular bisector.
    if (d > 1e-9) {
      const q0L = { x: -0.5 * d, y: 0 }, q2L = { x: 0.5 * d, y: 0 };
      const hMax = (d * d) / (4 * r);
      const lenMax1 = qbcLength(q0L, { x: 0, y: hMax }, q2L);
      if (targetLength <= lenMax1 + 1e-9) {
        let lo = 0, hi = hMax;
        for (let it = 0; it < 60; it++) {
          const m = 0.5 * (lo + hi);
          if (qbcLength(q0L, { x: 0, y: m }, q2L) < targetLength) lo = m; else hi = m;
        }
        const h = 0.5 * (lo + hi);
        const P0 = toWorld(-0.5 * d, 0), P1 = toWorld(0, h), P2 = toWorld(0.5 * d, 0);
        return pack('1-QBC', [[P0, P1, P2]], [P0, P1, P2], [], ['P0', 'P1', 'P2']);
      }
    }

    // Stage 2: Variny et al. G1-continuous two-QBC pair with join P21 = P02 = 0.5*(P11 + P12).
    const q0L = { x: -0.5 * d, y: 0 };
    const eval2 = (h) => {
      const sHi = Math.max(0.5 * d + 2 * h, 4 * r);
      const opt = goldenMin((s) => qbcKmax(q0L, { x: -s, y: h }, { x: 0, y: h }), 1e-4, sHi, 34);
      const L = 2 * qbcLength(q0L, { x: -opt.x, y: h }, { x: 0, y: h });
      return { s: opt.x, k: opt.val, L };
    };
    const build2 = (h, s) => {
      const P01 = toWorld(-0.5 * d, 0), P11 = toWorld(-s, h), P21 = toWorld(0, h);
      const P12 = toWorld(s, h), P22 = toWorld(0.5 * d, 0);
      return pack('2-QBC (G1)', [[P01, P11, P21], [P21, P12, P22]], [P01, P11, P21, P12, P22], [P21], ['P0', 'P11', 'P21', 'P12', 'P2']);
    };

    const hMaxSearch = Math.max(targetLength, 4 * r);
    let prev = null;
    for (let i = 1; i <= 140; i++) {
      const h = hMaxSearch * Math.pow(i / 140, 1.3);
      const e = eval2(h);
      const feas = e.k <= kLimit + 1e-9;
      if (feas && Math.abs(e.L - targetLength) < 1e-7) return build2(h, e.s);
      if (prev && prev.feas && feas && (prev.L - targetLength) * (e.L - targetLength) <= 0) {
        let a = prev.h, b = h, fa = prev.L - targetLength;
        for (let it = 0; it < 52; it++) {
          const m = 0.5 * (a + b);
          const em = eval2(m);
          if ((em.L - targetLength) * fa <= 0) b = m; else { a = m; fa = em.L - targetLength; }
        }
        const hm = 0.5 * (a + b);
        const em = eval2(hm);
        if (em.k <= kLimit + 1e-7 && Math.abs(em.L - targetLength) < 1e-6) return build2(hm, em.s);
      }
      prev = { h, s: e.s, L: e.L, feas };
    }

    // Stage 3: Symmetric G1 three-QBC chain (Manyam et al. / Variny et al.
    // G1 concatenation with m = 3) for lengths inside the two-QBC curvature gap.
    const beta = 0.55;
    const eval3 = (h) => {
      const kOfA = (al) => {
        const a = al * h, y1 = beta * h;
        const p1L = { x: -a, y: y1 }, p2L = { x: 0, y: h };
        const m1L = { x: -0.5 * a, y: 0.5 * (y1 + h) }, m2L = { x: 0.5 * a, y: 0.5 * (y1 + h) };
        return Math.max(qbcKmax(q0L, p1L, m1L), qbcKmax(m1L, p2L, m2L));
      };
      const opt = goldenMin(kOfA, 0.2, 1.6, 28);
      const a = opt.x * h, y1 = beta * h;
      const p1L = { x: -a, y: y1 }, p2L = { x: 0, y: h };
      const m1L = { x: -0.5 * a, y: 0.5 * (y1 + h) }, m2L = { x: 0.5 * a, y: 0.5 * (y1 + h) };
      const L = 2 * qbcLength(q0L, p1L, m1L) + qbcLength(m1L, p2L, m2L);
      return { al: opt.x, k: opt.val, L };
    };
    const build3 = (h, al) => {
      const a = al * h, y1 = beta * h;
      const P0 = toWorld(-0.5 * d, 0), P1 = toWorld(-a, y1), P2 = toWorld(0, h);
      const P3 = toWorld(a, y1), P4 = toWorld(0.5 * d, 0);
      const M1 = { x: 0.5 * (P1.x + P2.x), y: 0.5 * (P1.y + P2.y) };
      const M2 = { x: 0.5 * (P2.x + P3.x), y: 0.5 * (P2.y + P3.y) };
      return pack(
        '3-QBC (G1)',
        [[P0, P1, M1], [M1, P2, M2], [M2, P3, P4]],
        [P0, P1, P2, P3, P4],
        [M1, M2],
        ['P0', 'P1', 'P2', 'P3', 'P4']
      );
    };

    prev = null;
    for (let i = 1; i <= 120; i++) {
      const h = hMaxSearch * Math.pow(i / 120, 1.3);
      const e = eval3(h);
      const feas = e.k <= kLimit + 1e-9;
      if (feas && Math.abs(e.L - targetLength) < 1e-7) return build3(h, e.al);
      if (prev && prev.feas && feas && (prev.L - targetLength) * (e.L - targetLength) <= 0) {
        let a = prev.h, b = h, fa = prev.L - targetLength;
        for (let it = 0; it < 52; it++) {
          const m = 0.5 * (a + b);
          const em = eval3(m);
          if ((em.L - targetLength) * fa <= 0) b = m; else { a = m; fa = em.L - targetLength; }
        }
        const hm = 0.5 * (a + b);
        const em = eval3(hm);
        if (em.k <= kLimit + 1e-7 && Math.abs(em.L - targetLength) < 1e-6) return build3(hm, em.al);
      }
      prev = { h, al: e.al, L: e.L, feas };
    }
    return null;
  }

  return {
    attainable, isAttainable, path, shortest, minDiscontinuity, countSwitches, advanceExact,
    qbcEval, qbcLength, qbcKmax, sampleBezier, bezierToa,
  };
})();

if (typeof module !== 'undefined') module.exports = PrescribedLength;
