// Time-optimal speed profile and radius optimization for multi-radius CSC paths
// (Kucerova, Vana, and Faigl, ACM SAC 2020). Requires multiradius.js.
(function () {
  const root = typeof window !== 'undefined' ? window : globalThis;
  const M = root.MultiRadius;

  // Fastest speed along a given path when the speed limit of each segment and
  // the bounds on acceleration and deceleration are respected. In terms of
  // w = v^2 the fastest profile is piecewise linear in arc length s: the
  // minimum of the segment limit, the limit reached by accelerating from the
  // first turn, and the limit imposed by braking for the last turn.
  function profile(seg, r1, r2, p) {
    const [l1, l2, l3] = seg, a = 2 * p.accel, d = 2 * p.decel;
    const w1 = M.speed(r1, p) ** 2, w3 = M.speed(r2, p) ** 2, wm = p.vMax ** 2;
    const s2 = l1 + l2, len = s2 + l3;
    const up = (s) => w1 + a * Math.max(0, s - l1);
    const down = (s) => w3 + d * Math.max(0, s2 - s);
    const cuts = [0, l1, s2, len];
    for (const w of [wm, w3]) cuts.push(l1 + (w - w1) / a);
    for (const w of [wm, w1]) cuts.push(s2 - (w - w3) / d);
    cuts.push((w3 - w1 + a * l1 + d * s2) / (a + d));
    const s = cuts.filter((c) => c >= 0 && c <= len).sort((x, y) => x - y);
    let time = 0;
    const points = [];
    for (let i = 1; i < s.length; i++) {
      const s0 = s[i - 1], h = s[i] - s0;
      if (h <= 0) continue;
      const mid = s0 + h / 2, lim = mid < l1 ? w1 : mid < s2 ? wm : w3;
      const va = Math.sqrt(Math.min(lim, up(s0), down(s0))), vb = Math.sqrt(Math.min(lim, up(s[i]), down(s[i])));
      time += 2 * h / (va + vb);
      points.push({ s: s0, v: va }, { s: s[i], v: vb });
    }
    let vp = 0;
    for (const q of points) vp = Math.max(vp, q.v);
    return { time, v1: points[0].v, vp, v3: points[points.length - 1].v, points };
  }

  function evaluate(start, goal, word, r1, r2, p) {
    const seg = M.csc(start, goal, word, r1, r2);
    if (!seg) return null;
    return Object.assign({ word, r1, r2, seg }, profile(seg, r1, r2, p));
  }

  // Global search over both radii in [rMin, rMax]: a grid followed by a
  // pattern search from the best grid points. The travel time jumps where a
  // turn angle passes through zero, so the search uses no derivatives.
  function optimizeWord(start, goal, word, p, grid = 60, starts = 8) {
    const lo = p.rMin, hi = p.rMax, step = (hi - lo) / grid, seeds = [];
    const radius = (i) => (i === grid ? hi : lo + i * step);
    for (let i = 0; i <= grid; i++) {
      for (let j = 0; j <= grid; j++) {
        const q = evaluate(start, goal, word, radius(i), radius(j), p);
        if (q) seeds.push(q);
      }
    }
    seeds.sort((a, b) => a.time - b.time);
    const chosen = [];
    for (const q of seeds) {
      if (chosen.every((c) => Math.max(Math.abs(c.r1 - q.r1), Math.abs(c.r2 - q.r2)) > 2.5 * step)) chosen.push(q);
      if (chosen.length === starts) break;
    }
    const clamp = (r) => Math.min(hi, Math.max(lo, r));
    let best = null;
    for (let q of chosen) {
      let h = step, turn = 0;
      while (h > 1e-4) {
        let next = null;
        // The set of directions is rotated each time so that the search can
        // follow a slanted boundary of the feasible region.
        turn += 2.399963;
        for (let k = 0; k < 8; k++) {
          const t = turn + k * Math.PI / 4;
          const c = evaluate(start, goal, word, clamp(q.r1 + h * Math.cos(t)), clamp(q.r2 + h * Math.sin(t)), p);
          if (c && c.time < (next || q).time - 1e-9) next = c;
        }
        if (next) q = next; else h *= 0.6;
      }
      if (!best || q.time < best.time) best = q;
    }
    return best;
  }

  // Best pair of each word, sorted by travel time. With params.n > 0 the radii
  // are restricted to n equally spaced values, as in the discrete variant.
  function solve(start, goal, params) {
    const p = Object.assign({}, M.PAPER, params), out = [];
    for (const word of M.WORDS) {
      let best = null;
      if (p.continuous) best = optimizeWord(start, goal, word, p, p.grid, p.starts);
      else {
        const radii = M.radiiSet(p);
        for (const r1 of radii) {
          for (const r2 of radii) {
            const q = evaluate(start, goal, word, r1, r2, p);
            if (q && (!best || q.time < best.time)) best = q;
          }
        }
      }
      if (best) out.push(best);
    }
    return out.sort((a, b) => a.time - b.time);
  }

  // Shortest CSC path with both radii at the minimum.
  function baseline(start, goal, params) {
    const p = Object.assign({}, M.PAPER, params);
    let best = null;
    for (const word of M.WORDS) {
      const q = evaluate(start, goal, word, p.rMin, p.rMin, p);
      if (q && (!best || q.seg[0] + q.seg[1] + q.seg[2] < best.seg[0] + best.seg[1] + best.seg[2])) best = q;
    }
    return best;
  }

  // Page coordinates: r is the minimum radius in page units, and the page is
  // scaled so that r corresponds to R_min in meters.
  function pageSolve(start, goal, r, options) {
    const m = M.PAPER.rMin / r;
    const conv = (c) => ({ x: c.x * m, y: c.y * m, th: c.th });
    const s = conv(start), g = conv(goal);
    const toPage = (q) => {
      q.pathPoints = M.sample(s, q.word, q.seg, q.r1, q.r2, 0.04 * m).map((c) => ({ x: c.x / m, y: c.y / m, th: c.th }));
      return q;
    };
    const base = baseline(s, g, options);
    return { solutions: solve(s, g, options).map(toPage), baseline: base && toPage(base) };
  }

  root.MultiRadiusExact = { profile, evaluate, optimizeWord, solve, baseline, pageSolve };
})();
