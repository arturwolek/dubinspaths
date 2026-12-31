// Weighted Markov-Dubins problem: unit speed, left turning radius rl, right
// turning radius rr, cost = length + mul * (left turn angle) + mur * (right
// turn angle). No DOM access.
//
// The candidate path types follow D. P. Kumar, S. Darbha, S. G. Manyam, and
// D. Casbeer, "The weighted Markov-Dubins problem", IEEE Robotics and
// Automation Letters, 2023, doi:10.1109/LRA.2023.3239316. Written for dubinspaths.com.

const WeightedDubins = (() => {
  const TAU = 2 * Math.PI;
  const SIGN = { L: 1, R: -1 };
  const mod2pi = (a) => { a = ((a % TAU) + TAU) % TAU; return a > TAU - 1e-11 ? 0 : a; };

  // Move along one segment [kind, value]: an angle for L, R, a length for S.
  function advance(p, kind, v, rl, rr) {
    if (kind === 'S') return { x: p.x + v * Math.cos(p.th), y: p.y + v * Math.sin(p.th), th: p.th };
    const sg = SIGN[kind], r = kind === 'L' ? rl : rr, end = p.th + sg * v;
    return {
      x: p.x + sg * r * (Math.sin(end) - Math.sin(p.th)),
      y: p.y - sg * r * (Math.cos(end) - Math.cos(p.th)), th: end,
    };
  }
  const follow = (p, segs, rl, rr) => segs.reduce((q, s) => advance(q, s[0], s[1], rl, rr), p);

  function center(p, turn, rl, rr) {
    const k = SIGN[turn] * (turn === 'L' ? rl : rr);
    return { x: p.x - k * Math.sin(p.th), y: p.y + k * Math.cos(p.th) };
  }

  // CSC types. Zero lengths give the C, S, CC, CS and SC types.
  function csc(p0, p1, rl, rr, out) {
    for (const a of 'LR') for (const b of 'LR') {
      const c0 = center(p0, a, rl, rr), c1 = center(p1, b, rl, rr);
      const dx = c1.x - c0.x, dy = c1.y - c0.y;
      const k = SIGN[b] * (b === 'L' ? rl : rr) - SIGN[a] * (a === 'L' ? rl : rr);
      const d2 = dx * dx + dy * dy;
      if (d2 - k * k < -1e-12) continue;
      const len = Math.sqrt(Math.max(d2 - k * k, 0));
      const h = d2 < 1e-18 ? p0.th : Math.atan2(dy, dx) - Math.atan2(k, len);
      out.push([[a, mod2pi(SIGN[a] * (h - p0.th))], ['S', len], [b, mod2pi(SIGN[b] * (p1.th - h))]]);
    }
  }

  function scs(p0, p1, rl, rr, out) {
    const det = Math.sin(p1.th - p0.th);
    if (Math.abs(det) < 1e-9) return;  // covered by the CS and SC types
    for (const c of 'LR') {
      const angle = mod2pi(SIGN[c] * (p1.th - p0.th));
      const arc = advance({ x: 0, y: 0, th: p0.th }, c, angle, rl, rr);
      const dx = p1.x - p0.x - arc.x, dy = p1.y - p0.y - arc.y;
      const s0 = (dx * Math.sin(p1.th) - dy * Math.cos(p1.th)) / det;
      const s1 = (dy * Math.cos(p0.th) - dx * Math.sin(p0.th)) / det;
      if (s0 > -1e-9 && s1 > -1e-9) out.push([['S', Math.max(s0, 0)], [c, angle], ['S', Math.max(s1, 0)]]);
    }
  }

  // Four- and five-segment types, in closed form. theta = acos(1/lambda) in the
  // paper. A turn between two straight segments has the angle 2 pi - 2 theta, and
  // a straight segment between a left and a right turn has the length
  // (mul + mur) / tan(theta).
  function long(p0, p1, rl, rr, mul, mur, out) {
    const mu = mul + mur, sum = rl + rr;
    for (const [a, b] of [['L', 'R'], ['R', 'L']]) {
      const sg = SIGN[a], ra = a === 'L' ? rl : rr, rb = b === 'L' ? rl : rr;

      // Four segments. The heading condition leaves one free turn. Across the
      // heading of the free straight segment, the position condition reads
      // (rl + rr + mu) cos(2 theta) = -(sg v + mu), and along it, it gives the
      // length of that segment.
      const four = (vx, vy, h, build) => {
        const along = vx * Math.cos(h) + vy * Math.sin(h);
        const across = vy * Math.cos(h) - vx * Math.sin(h);
        let c = -(sg * across + mu) / (sum + mu);
        if (!(Math.abs(c) <= 1 + 1e-12)) return;
        c = Math.max(-1, Math.min(1, c));
        const t = 0.5 * Math.acos(c);
        if (t < 1e-9 || t > Math.PI / 2 - 1e-12 && mu > 0) return;
        const ls = mu / Math.tan(t), free = along + sum * Math.sin(2 * t) - ls * Math.cos(2 * t);
        if (free < -1e-9) return;
        build(t, ls, TAU - 2 * t, Math.max(free, 0));
      };
      // A S B S: the final heading is that of the free straight segment.
      const c0 = center(p0, a, rl, rr);
      four(p1.x - c0.x - sg * rb * -Math.sin(p1.th), p1.y - c0.y - sg * rb * Math.cos(p1.th), p1.th,
        (t, ls, full, s) => out.push([[a, mod2pi(sg * (p1.th - p0.th) + full)], ['S', ls], [b, full], ['S', s]]));
      // S A S B: the initial heading is that of the free straight segment.
      const c1 = center(p1, b, rl, rr);
      four(c1.x - p0.x - sg * ra * -Math.sin(p0.th), c1.y - p0.y - sg * ra * Math.cos(p0.th), p0.th,
        (t, ls, full, s) => out.push([['S', s], [a, full], ['S', ls], [b, mod2pi(sg * (p0.th - p1.th) + full)]]));

      // A S B S A: the two outer circle centers are 2 |k| apart, where
      // k = (mu / tan(theta)) cos(theta) - (rl + rr) sin(theta). With
      // q = sin(theta) this is (rl + rr + mu) q^2 +- (d / 2) q - mu = 0.
      const e = center(p1, a, rl, rr), d = Math.hypot(e.x - c0.x, e.y - c0.y);
      const root = Math.sqrt(d * d / 4 + 4 * mu * (sum + mu));
      for (const side of [1, -1]) {
        const q = (side * d / 2 + root) / (2 * (sum + mu));
        if (!(q > 1e-12 && q <= 1 + 1e-12)) continue;
        const t = Math.asin(Math.min(q, 1)), full = TAU - 2 * t;
        const ls = mu > 0 ? mu / Math.tan(t) : 0;
        const k = ls * Math.cos(t) - sum * Math.sin(t);
        // With coincident centers every heading h works; h = p0.th drops the first turn.
        const h = d < 1e-12 ? p0.th
          : Math.atan2(e.y - c0.y, e.x - c0.x) - sg * t - (k < 0 ? Math.PI : 0);
        out.push([[a, mod2pi(sg * (h - p0.th))], ['S', ls], [b, full],
          ['S', ls], [a, mod2pi(sg * (p1.th - h) + full)]]);
      }
    }
  }

  // p0, p1: {x, y, th}. Returns {cost, length, word, segs} or null.
  function solve(p0, p1, rl = 1, rr = 1, mul = 0, mur = 0) {
    const all = [];
    csc(p0, p1, rl, rr, all);
    scs(p0, p1, rl, rr, all);
    long(p0, p1, rl, rr, mul, mur, all);
    let best = null;
    for (const cand of all) {
      const q = follow(p0, cand, rl, rr);
      const turn = (((q.th - p1.th + Math.PI) % TAU) + TAU) % TAU - Math.PI;
      if (Math.hypot(q.x - p1.x, q.y - p1.y) > 1e-8 || Math.abs(turn) > 1e-8) continue;
      const segs = cand.filter((s) => s[1] > 1e-9);
      let cost = 0, length = 0;
      for (const [k, v] of segs) {
        const r = k === 'L' ? rl : k === 'R' ? rr : 1;
        length += r * v;
        cost += (r + (k === 'L' ? mul : k === 'R' ? mur : 0)) * v;
      }
      if (!best || cost < best.cost) best = { cost, length, word: segs.map((s) => s[0]).join(''), segs };
    }
    return best;
  }

  return { advance, follow, solve };
})();
