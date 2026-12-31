// Simultaneous arrival of several vehicles with continuous-curvature paths of
// equal length. No DOM access. Needs clothoid.js. Poses are {x, y, th}.
//
// Problem and three phases (flyable clothoid paths, safety, equal lengths):
// M. Shanmugavel, A. Tsourdos, B. White, and R. Zbikowski, "Co-operative path
// planning of multiple UAVs using Dubins paths with clothoid arcs," Control
// Engineering Practice, 2010, doi:10.1016/j.conengprac.2009.02.010.
// The clothoid turns (Fraichard and Scheuer) and the search over candidate
// paths are this site's own constructions, written for dubinspaths.com.

const SimArrival = (() => {
  const WORDS = ['LSL', 'RSR', 'LSR', 'RSL', 'RLR', 'LRL'];
  const TOL = 1e-6;      // length error of an accepted path
  const STEP = 0.04;     // sample spacing for the separation check

  // Turn-straight-turn paths, shortest first (phase one of the paper). Paths of
  // three turns are used only if there is no turn-straight-turn path.
  function flyable(p0, p1, kmax, smax) {
    const all = Clothoid.candidates(p0, p1, kmax, smax);
    const csc = all.filter((c) => c.word[1] === 'S');
    return csc.length ? csc : all;
  }

  // Shortest path of each word (CSC and CCC) at curvature limit kmax for lengthening.
  function allWords(p0, p1, kmax, smax) {
    const out = {};
    for (const c of Clothoid.candidates(p0, p1, kmax, smax)) if (!out[c.word]) out[c.word] = c;
    return out;
  }

  const shortest = (p0, p1, kmax, smax) => flyable(p0, p1, kmax, smax)[0];

  function advanceSegs(p0, segs) {
    let q = { x: p0.x, y: p0.y, th: p0.th };
    for (const g of segs) if (g.len > 0) q = Clothoid.advance(q, g.k, g.c, g.len);
    return q;
  }

  // Symmetric clothoid turn of deflection alpha > 0, direction d in {+1, -1},
  // curvature <= kmax, sharpness <= smax, starting and ending with k = 0.
  function symTurnSegs(alpha, d, kmax, smax) {
    if (alpha <= 1e-13) return { segs: [], L1: 0 };
    const dmin = (kmax * kmax) / smax;
    if (alpha <= dmin) {
      const len = Math.sqrt(alpha / smax);
      const kPeak = smax * len;
      return {
        segs: [
          { len, k: 0, c: d * smax },
          { len, k: d * kPeak, c: -d * smax },
        ],
        L1: 2 * len,
      };
    }
    const l0 = kmax / smax;
    const arcLen = (alpha - dmin) / kmax;
    return {
      segs: [
        { len: l0, k: 0, c: d * smax },
        { len: arcLen, k: d * kmax, c: 0 },
        { len: l0, k: d * kmax, c: -d * smax },
      ],
      L1: 2 * l0 + arcLen,
    };
  }

  function symTurnGeom(alpha, kmax, smax) {
    if (alpha <= 1e-13) return { L1: 0, ex: 0, ey: 0 };
    const { segs, L1 } = symTurnSegs(alpha, 1, kmax, smax);
    const q = advanceSegs({ x: 0, y: 0, th: 0 }, segs);
    return { L1, ex: q.x, ey: q.y };
  }

  // Exact zero-lateral-offset symmetric 4-turn clothoid S-bump inserted inside
  // a straight segment of length straightLen (or zero-footprint 2-turn racetrack
  // loop S(leg) -> Turn(pi) -> S(leg) -> Turn(pi) when excess >= 2*L1(pi)).
  function buildSBump(straightLen, targetExcess, side, posFrac, kmax, smax) {
    if (targetExcess <= TOL) return null;

    const assemble = (alpha, leg, sMid, rem) => {
      if (rem < -1e-7 || leg < -1e-9 || sMid < -1e-9) return null;
      const rUse = Math.max(0, rem);
      const tP = symTurnSegs(alpha, side, kmax, smax).segs;
      const tM = symTurnSegs(alpha, -side, kmax, smax).segs;
      const segs = [];
      const pushS = (len) => { if (len > 1e-12) segs.push({ len, k: 0, c: 0 }); };
      pushS(posFrac * rUse);
      segs.push(...tP);
      pushS(leg);
      segs.push(...tM);
      pushS(sMid);
      segs.push(...tM);
      pushS(leg);
      segs.push(...tP);
      pushS((1 - posFrac) * rUse);
      return segs;
    };

    const halfPi = Math.PI / 2;
    const gHalf = symTurnGeom(halfPi, kmax, smax);

    // Regime 1: bump fits inside straightLen with alpha in (0, pi/2], leg = 0.
    if (straightLen > 1e-7) {
      let alphaCap = halfPi;
      let gCap = gHalf;
      if (4 * gHalf.ex > straightLen) {
        let lo = 0, hi = halfPi;
        for (let i = 0; i < 52; i++) {
          const mid = 0.5 * (lo + hi);
          const gm = symTurnGeom(mid, kmax, smax);
          if (4 * gm.ex <= straightLen) lo = mid; else hi = mid;
        }
        alphaCap = lo;
        gCap = symTurnGeom(alphaCap, kmax, smax);
      }
      const exCap = 4 * (gCap.L1 - gCap.ex);
      if (targetExcess <= exCap + 1e-12) {
        let lo = 0, hi = alphaCap;
        for (let i = 0; i < 56; i++) {
          const mid = 0.5 * (lo + hi);
          const gm = symTurnGeom(mid, kmax, smax);
          if (4 * (gm.L1 - gm.ex) < targetExcess) lo = mid; else hi = mid;
        }
        const a = 0.5 * (lo + hi);
        const ga = symTurnGeom(a, kmax, smax);
        if (Math.abs(4 * (ga.L1 - ga.ex) - targetExcess) < TOL) {
          return assemble(a, 0, 0, straightLen - 4 * ga.ex);
        }
      }
      // Regime 2: alpha = pi/2 with vertical straight legs (exact for any larger excess).
      if (4 * gHalf.ex <= straightLen + 1e-9) {
        const leg = (targetExcess - 4 * (gHalf.L1 - gHalf.ex)) / 2;
        if (leg >= -1e-9) {
          return assemble(halfPi, Math.max(0, leg), 0, straightLen - 4 * gHalf.ex);
        }
      }
    }

    // Regime 3: zero-footprint 2-turn racetrack loop S(leg) -> Turn(pi) -> S(leg) -> Turn(pi)
    // Exact X = 0, Y = 0, th = 2*pi, excess = 2*L1(pi) + 2*leg for any excess >= 2*L1(pi).
    const gPi = symTurnGeom(Math.PI, kmax, smax);
    const loopMin = 2 * gPi.L1;
    if (targetExcess >= loopMin - 1e-12) {
      const leg = Math.max(0, (targetExcess - loopMin) / 2);
      const tPi = symTurnSegs(Math.PI, side, kmax, smax).segs;
      const segs = [];
      const pushS = (len) => { if (len > 1e-12) segs.push({ len, k: 0, c: 0 }); };
      pushS(posFrac * straightLen);
      pushS(leg);
      segs.push(...tPi);
      pushS(leg);
      segs.push(...tPi);
      pushS((1 - posFrac) * straightLen);
      return segs;
    }

    const exHalf = 4 * (gHalf.L1 - gHalf.ex);
    if (targetExcess >= exHalf - 1e-12) {
      let lo = halfPi, hi = Math.PI;
      for (let i = 0; i < 52; i++) {
        const mid = 0.5 * (lo + hi);
        const gm = symTurnGeom(mid, kmax, smax);
        if (4 * (gm.L1 - gm.ex) < targetExcess) lo = mid; else hi = mid;
      }
      const a0 = 0.5 * (lo + hi);
      const g0 = symTurnGeom(a0, kmax, smax);
      if (4 * g0.ex <= straightLen + 1e-9 && Math.abs(4 * (g0.L1 - g0.ex) - targetExcess) < TOL) {
        return assemble(a0, 0, 0, straightLen - 4 * g0.ex);
      }
      for (let k = 1; k <= 24; k++) {
        const a = halfPi + (a0 - halfPi) * (k / 25);
        const ga = symTurnGeom(a, kmax, smax);
        const ca = Math.cos(a);
        const leg = (targetExcess - 4 * (ga.L1 - ga.ex)) / (2 * (1 - ca));
        if (leg < 0) continue;
        const x0 = 4 * ga.ex + 2 * leg * ca;
        const sMid = Math.max(0, -x0);
        const rem = straightLen - (x0 + sMid);
        if (rem >= -1e-7) return assemble(a, leg, sMid, rem);
      }
    }
    return null;
  }

  // Insert an exact S-bump or racetrack loop into the longest straight segment of base
  // (or at p0 if none) to hit target length exactly while preserving pose and continuity.
  function bumpPath(base, targetLen, side, posFrac, kmax, smax) {
    const excess = targetLen - base.length;
    if (excess <= TOL) return null;
    let sIdx = -1, bestSLen = 0;
    for (let i = 0; i < base.segments.length; i++) {
      const g = base.segments[i];
      if (Math.abs(g.k) < 1e-9 && Math.abs(g.c) < 1e-9 && g.len > bestSLen) {
        bestSLen = g.len;
        sIdx = i;
      }
    }
    let segs = null;
    if (sIdx >= 0 && bestSLen > 1e-7) {
      const bump = buildSBump(bestSLen, excess, side, posFrac, kmax, smax);
      if (bump) {
        segs = [
          ...base.segments.slice(0, sIdx),
          ...bump,
          ...base.segments.slice(sIdx + 1),
        ];
      }
    }
    if (!segs) {
      const bump0 = buildSBump(0, excess, side, 0.5, kmax, smax);
      if (bump0) segs = [...bump0, ...base.segments];
    }
    if (!segs) return null;
    let tot = 0;
    for (const g of segs) tot += g.len;
    if (Math.abs(tot - targetLen) > TOL) return null;
    return { word: base.word + (side > 0 ? '+L' : '+R'), segments: segs, length: tot, scale: 1, side };
  }

  // First t in [lo, hi] at which the path build(t) has the target length.
  // The length may jump, so each sign change is checked after bisection.
  function solveLength(build, target, lo, hi, n) {
    const res = (t) => { const p = build(t); return p ? p.length - target : null; };
    let a = lo, fa = res(lo);
    if (fa !== null && Math.abs(fa) < TOL) return build(lo);
    for (let i = 1; i <= n; i++) {
      const b = lo + (hi - lo) * i / n, fb = res(b);
      if (fa !== null && fb !== null && (fa > 0) !== (fb > 0)) {
        let l = a, r = b;
        for (let j = 0; j < 50; j++) {
          const m = (l + r) / 2, fm = res(m);
          if (fm === null || (fm > 0) !== (fa > 0)) r = m; else l = m;
        }
        const fr = res(r);
        if (fr !== null && Math.abs(fr) < TOL) return build(r);
      }
      a = b; fa = fb;
    }
    return null;
  }

  // Prefix / suffix symmetric clothoid turn and straight-extension lengthening:
  // smoothly varies departure/arrival geometry to hit target length even inside
  // the short-distance (d < 4*rho) Dubins singular zone and shift crossing times.
  function turnPrefixSuffixCandidates(p0, p1, kmax, smax, length, wantAll) {
    const out = [];
    const maxA = 2 * Math.PI;
    const nSteps = wantAll ? 24 : 36;
    const maxH = Math.max(length * 0.65, 6 / kmax);
    const nH = wantAll ? 20 : 32;

    // 1. Prefix straight S(h) from p0 -> shortest(q, p1)
    {
      const c0 = Math.cos(p0.th), s0 = Math.sin(p0.th);
      const buildPreS = (h) => {
        const q = { x: p0.x + h * c0, y: p0.y + h * s0, th: p0.th };
        const b = shortest(q, p1, kmax, smax);
        const segs = h > 1e-12 ? [{ len: h, k: 0, c: 0 }, ...b.segments] : b.segments;
        return { word: 'S+' + b.word, segments: segs, length: h + b.length };
      };
      const path = solveLength(buildPreS, length, 0, maxH, nH);
      if (path) {
        out.push({ ...path, scale: 1, side: 1 });
        if (!wantAll) return out;
      }
    }

    // 2. Suffix straight S(h) into p1: shortest(p0, qBack) -> S(h)
    {
      const c1 = Math.cos(p1.th), s1 = Math.sin(p1.th);
      const buildSufS = (h) => {
        const qBack = { x: p1.x - h * c1, y: p1.y - h * s1, th: p1.th };
        const a = shortest(p0, qBack, kmax, smax);
        const segs = h > 1e-12 ? [...a.segments, { len: h, k: 0, c: 0 }] : a.segments;
        return { word: a.word + '+S', segments: segs, length: a.length + h };
      };
      const path = solveLength(buildSufS, length, 0, maxH, nH);
      if (path) {
        out.push({ ...path, scale: 1, side: -1 });
        if (!wantAll) return out;
      }
    }

    // 3. Prefix turns from p0
    for (const side of [1, -1]) {
      const buildPre = (alpha) => {
        const t = symTurnSegs(alpha, side, kmax, smax);
        const q = advanceSegs(p0, t.segs);
        const b = shortest(q, p1, kmax, smax);
        return { word: (side > 0 ? 'L+' : 'R+') + b.word, segments: [...t.segs, ...b.segments], length: t.L1 + b.length };
      };
      const path = solveLength(buildPre, length, 0, maxA, nSteps);
      if (path) {
        out.push({ ...path, scale: 1, side });
        if (!wantAll) return out;
      }
    }

    // 4. Suffix turns into p1 (via exact time-reversal symmetry of symTurnSegs)
    const p1Rev = { x: p1.x, y: p1.y, th: p1.th + Math.PI };
    for (const side of [1, -1]) {
      const buildSuf = (alpha) => {
        const tRev = symTurnSegs(alpha, -side, kmax, smax);
        const r = advanceSegs(p1Rev, tRev.segs);
        const qBack = { x: r.x, y: r.y, th: r.th + Math.PI };
        const a = shortest(p0, qBack, kmax, smax);
        const tFwd = symTurnSegs(alpha, side, kmax, smax);
        return { word: a.word + (side > 0 ? '+L' : '+R'), segments: [...a.segments, ...tFwd.segs], length: a.length + tFwd.L1 };
      };
      const path = solveLength(buildSuf, length, 0, maxA, nSteps);
      if (path) {
        out.push({ ...path, scale: 1, side });
        if (!wantAll) return out;
      }
    }

    // 5. Fallback for short-distance singular gaps: fixed Turn(±a) + S(h) -> shortest
    if (!out.length) {
      for (const ang of [Math.PI / 4, Math.PI / 2, 3 * Math.PI / 4]) {
        for (const side of [1, -1]) {
          const t = symTurnSegs(ang, side, kmax, smax);
          const q0 = advanceSegs(p0, t.segs);
          const cq = Math.cos(q0.th), sq = Math.sin(q0.th);
          const buildTS = (h) => {
            const q = { x: q0.x + h * cq, y: q0.y + h * sq, th: q0.th };
            const b = shortest(q, p1, kmax, smax);
            const segs = h > 1e-12 ? [...t.segs, { len: h, k: 0, c: 0 }, ...b.segments] : [...t.segs, ...b.segments];
            return { word: (side > 0 ? 'LS+' : 'RS+') + b.word, segments: segs, length: t.L1 + h + b.length };
          };
          const path = solveLength(buildTS, length, 0, maxH, 28);
          if (path) {
            out.push({ ...path, scale: 1, side });
            return out;
          }
        }
      }
    }
    return out;
  }

  // Paths from p0 to p1 with the given length:
  // 1. Radius-lengthened clothoid words (kmax * exp(-u))
  // 2. Sharpness-lengthened clothoid words (smax * exp(-u))
  // 3. Exact symmetric clothoid S-bumps / racetrack loops
  // 4. Prefix/suffix symmetric clothoid turn detours (continuous from base.length)
  // 5. Side-point intermediate-pose detours as fallback / extra collision avoidance
  function candidates(p0, p1, kmax, smax, length, wantDetours = false) {
    const found = [];
    const base = shortest(p0, p1, kmax, smax);
    if (base.length > length + TOL) return found;
    if (base.length > length - TOL) found.push({ ...base, scale: 1, side: 0 });

    // 1. Radius lengthening across all 6 clothoid words
    for (const word of WORDS) {
      const build = (u) => allWords(p0, p1, kmax * Math.exp(-u), smax)[word] || null;
      const path = solveLength(build, length, 0, Math.log(32), 28);
      if (path && !found.some((q) => q.word === path.word && Math.abs(q.scale - 1) < TOL)) {
        const used = Math.max(...path.segments.map((g) => Math.abs(g.k)));
        found.push({ ...path, scale: used > 0 ? Math.max(1, kmax / used) : 1, side: 0 });
      }
    }

    // 2. Sharpness lengthening on base word
    if (!found.length || wantDetours) {
      const buildS = (u) => allWords(p0, p1, kmax, smax * Math.exp(-u))[base.word] || null;
      const pathS = solveLength(buildS, length, 0, Math.log(32), 24);
      if (pathS) {
        const used = Math.max(...pathS.segments.map((g) => Math.abs(g.k)));
        found.push({ ...pathS, scale: used > 0 ? Math.max(1, kmax / used) : 1, side: 0 });
      }
    }

    // 3. Exact symmetric clothoid S-bumps / racetrack loops
    if ((!found.length || wantDetours) && length > base.length + TOL) {
      const fracs = wantDetours ? [0.5, 0.25, 0.75] : [0.5];
      for (const frac of fracs) {
        for (const side of [1, -1]) {
          const bp = bumpPath(base, length, side, frac, kmax, smax);
          if (bp) found.push(bp);
        }
        if (!wantDetours && found.length) break;
      }
    }

    // 4. Prefix/suffix symmetric clothoid turn lengthening
    if ((!found.length || wantDetours) && length > base.length + TOL) {
      const tps = turnPrefixSuffixCandidates(p0, p1, kmax, smax, length, wantDetours);
      for (const p of tps) found.push(p);
    }

    if (found.length && !wantDetours) return found.sort((a, b) => (a.side ? 1 : 0) - (b.side ? 1 : 0) || a.scale - b.scale);

    // 5. Intermediate pose detours with offset h to one side of anchor poses
    const dx = p1.x - p0.x, dy = p1.y - p0.y, d = Math.hypot(dx, dy), th = Math.atan2(dy, dx);
    const at = (f, heading) => ({ x: p0.x + f * dx, y: p0.y + f * dy, th: heading });
    const anchors = [];
    const straight = base.segments.findIndex((g) => Math.abs(g.k) < 1e-9 && Math.abs(g.c) < 1e-9 && g.len > 1e-6);
    if (straight >= 0) {
      let q = p0;
      for (const g of base.segments.slice(0, straight)) q = Clothoid.advance(q, g.k, g.c, g.len);
      anchors.push(Clothoid.advance(q, 0, 0, base.segments[straight].len / 2));
      anchors.push(q);
      anchors.push(Clothoid.advance(q, 0, 0, base.segments[straight].len));
    }
    if (base.length > 1e-6) {
      const onPath = positions(p0, base.segments, base.length, 4);
      anchors.push(onPath[2], onPath[1], onPath[3]);
    }
    anchors.push(at(0.5, th));
    for (const f of [0.25, 0.75, 0, 1]) anchors.push(at(f, th));
    for (const f of [0.5, 0, 1]) anchors.push(at(f, p0.th), at(f, p1.th), at(f, th + Math.PI));

    const maxH = Math.max(length * 0.6, d, 4 / kmax);
    let detourCount = 0;
    const maxDetours = wantDetours ? 4 : 2;
    const anchorLimit = wantDetours ? Math.min(4, anchors.length) : anchors.length;
    const nSteps = wantDetours ? 20 : 48;
    for (let ai = 0; ai < anchorLimit; ai++) {
      const c = anchors[ai];
      for (const side of [1, -1]) {
        const build = (h) => {
          const via = { x: c.x - side * h * Math.sin(c.th), y: c.y + side * h * Math.cos(c.th), th: c.th };
          const a = shortest(p0, via, kmax, smax), b = shortest(via, p1, kmax, smax);
          return { word: a.word + ' ' + b.word, segments: [...a.segments, ...b.segments], length: a.length + b.length };
        };
        const path = solveLength(build, length, 0, maxH, nSteps);
        if (path) {
          found.push({ ...path, scale: 1, side });
          detourCount++;
        }
      }
      if (detourCount >= maxDetours || (!wantDetours && found.length)) break;
    }
    return found.sort((a, b) => (a.side ? 1 : 0) - (b.side ? 1 : 0) || a.scale - b.scale);
  }

  // Positions along a path at equal arc length steps (the last point is kept
  // once the end is reached).
  function positions(p0, segments, total, n) {
    const out = [];
    let q = { x: p0.x, y: p0.y, th: p0.th }, done = 0, i = 0;
    for (let k = 0; k <= n; k++) {
      const s = total * k / n;
      while (i < segments.length && s > done + segments[i].len) {
        const g = segments[i];
        q = Clothoid.advance(q, g.k, g.c, g.len);
        done += g.len; i++;
      }
      const g = segments[i];
      out.push(g ? Clothoid.advance(q, g.k, g.c, s - done) : q);
    }
    return out;
  }

  // Smallest distance at equal times, with the relative position interpolated
  // linearly between samples.
  function separation(a, b) {
    let min = Infinity, px = a[0].x - b[0].x, py = a[0].y - b[0].y;
    for (let k = 1; k < a.length; k++) {
      const qx = a[k].x - b[k].x, qy = a[k].y - b[k].y, dx = qx - px, dy = qy - py, d2 = dx * dx + dy * dy;
      const t = d2 > 0 ? Math.max(0, Math.min(1, -(px * dx + py * dy) / d2)) : 0;
      min = Math.min(min, Math.hypot(px + t * dx, py + t * dy));
      px = qx; py = qy;
    }
    return min;
  }

  // Deduplicate candidate paths whose 5-point signatures are nearly identical
  function dedupeCandidates(list) {
    const kept = [];
    for (const p of list) {
      const m = p.pts.length - 1;
      const sig = [
        p.pts[Math.floor(m * 0.25)],
        p.pts[Math.floor(m * 0.5)],
        p.pts[Math.floor(m * 0.75)],
      ];
      let dup = false;
      for (const q of kept) {
        let diff = 0;
        for (let k = 0; k < 3; k++) {
          const qp = q.pts[Math.floor(m * (0.25 * (k + 1)))];
          diff = Math.max(diff, Math.hypot(sig[k].x - qp.x, sig[k].y - qp.y));
        }
        if (diff < 0.08) { dup = true; break; }
      }
      if (!dup) kept.push(p);
      if (kept.length >= 12) break;
    }
    return kept;
  }

  // Common length and one path per vehicle. vehicles are {start, goal}.
  // Returns {length, paths, separation, shortest} or {reason, shortest}.
  function plan(vehicles, rho = 1, smax = 1, sep = 0.8) {
    const kmax = 1 / rho;
    const base = vehicles.map((v) => shortest(v.start, v.goal, kmax, smax));
    for (let i = 0; i < vehicles.length; i++)
      for (let j = 0; j < i; j++) {
        const a = vehicles[i], b = vehicles[j];
        if (Math.hypot(a.start.x - b.start.x, a.start.y - b.start.y) < sep
          || Math.hypot(a.goal.x - b.goal.x, a.goal.y - b.goal.y) < sep)
          return { reason: `vehicles ${j + 1} and ${i + 1} start or end closer than the separation`, shortest: base };
      }
    const longest = Math.max(...base.map((p) => p.length));
    // Common lengths tried: exact reference length first, then fine sub-1% relative
    // increments, then coarser steps up to 16 rho.
    const offsets = [
      0,
      0.002 * longest / rho,
      0.005 * longest / rho,
      0.009 * longest / rho,
      0.02, 0.05, 0.1, 0.15, 0.2, 0.3, 0.4, 0.5, 0.7, 1.0,
    ];
    for (let s = 1.25; s <= 10.01; s += 0.25) offsets.push(s);
    offsets.push(12, 16);

    const tryLength = (length, wantDetours) => {
      const sets = [];
      for (const v of vehicles) {
        const c = candidates(v.start, v.goal, kmax, smax, length, wantDetours);
        if (!c.length) return null;
        const n = Math.ceil(length / STEP);
        const withPts = c.map((p) => ({ ...p, pts: positions(v.start, p.segments, length, n) }));
        sets.push(wantDetours ? dedupeCandidates(withPts) : withPts);
      }
      const chosen = [];
      let min = Infinity;
      let nodes = 0;
      const maxNodes = 1500;
      const choose = (i, current) => {
        if (i === sets.length) { min = current; return true; }
        for (const p of sets[i]) {
          if (++nodes > maxNodes) return false;
          let d = current;
          for (const q of chosen) d = Math.min(d, separation(p.pts, q.pts));
          if (d < sep) continue;
          chosen.push(p);
          if (choose(i + 1, d)) return true;
          chosen.pop();
        }
        return false;
      };
      return choose(0, Infinity) ? { length, paths: chosen, separation: min, shortest: base } : null;
    };

    const detourOffCap = sep > 0 ? Math.max(2.0, 3.0 * sep / rho) : 0;
    for (const off of offsets) {
      const length = longest + off * rho;
      const r1 = tryLength(length, false);
      if (r1) return r1;
      if (sep > 0 && (off <= detourOffCap || off >= 10)) {
        const r2 = tryLength(length, true);
        if (r2) return r2;
      }
    }
    return { reason: 'no set of equal-length paths with this separation was found', shortest: base };
  }

  return { plan, candidates, flyable, shortest, positions, separation };
})();

if (typeof module !== 'undefined') module.exports = SimArrival;
