// Shortest Dubins path to a circle that moves on a straight line, with the
// final heading free. No DOM access. Needs dubins-core.js.
//
// Problem: S. G. Manyam, D. W. Casbeer, A. Von Moll, and I. Weintraub,
// "Shortest Dubins path to a moving circle with free final heading," American
// Control Conference, 2025. Written for dubinspaths.com.

const MovingCircle = (() => {
  const TAU = 2 * Math.PI, SNAP = 1e-7, GRID = 72, ITERATIONS = 40;
  const SIGN = { L: 1, S: 0, R: -1 };
  const EXACT_WORDS = ['LRL', 'LSL', 'LSR', 'RLR', 'RSL', 'RSR'];
  const wrap = (a) => { const b = ((a % TAU) + TAU) % TAU; return b > TAU - SNAP ? 0 : b; };
  const turnCenter = (p, s, r) => ({ x: p.x - s * r * Math.sin(p.th), y: p.y + s * r * Math.cos(p.th) });

  // Pose after turning through the angle a. s: +1 left, -1 right.
  function turn(p, s, a, r) {
    const o = turnCenter(p, s, r), th = p.th + s * a;
    return { x: o.x + s * r * Math.sin(th), y: o.y - s * r * Math.cos(th), th };
  }

  // Smallest turn angle at which the arc meets the circle, or Infinity.
  function arcHit(p, s, c, R, r) {
    const o = turnCenter(p, s, r), dx = c.x - o.x, dy = c.y - o.y, d = Math.hypot(dx, dy);
    if (d < 1e-12) return Math.abs(r - R) < 1e-9 ? 0 : Infinity;
    const q = (r * r + d * d - R * R) / (2 * r * d);
    if (Math.abs(q) > 1 + 1e-12) return Infinity;
    const mid = Math.atan2(dy, dx), half = Math.acos(Math.max(-1, Math.min(1, q)));
    const at = (b) => wrap(s * (b - p.th + s * Math.PI / 2));
    return Math.min(at(mid + half), at(mid - half));
  }

  // Arc followed by a straight segment along a radius of the circle, either
  // toward the center (from outside) or away from it (from inside).
  function radial(p, s, c, R, r) {
    const o = turnCenter(p, s, r), dx = c.x - o.x, dy = c.y - o.y, d = Math.hypot(dx, dy);
    if (d < r) return [];
    const T = Math.sqrt(d * d - r * r), mid = Math.atan2(dy, dx), out = [];
    if (T >= R) out.push({ a: wrap(s * (mid + Math.atan2(s * r, T) - p.th)), line: T - R });
    if (T <= R) out.push({ a: wrap(s * (mid - Math.atan2(-s * r, -T) - p.th)), line: R - T });
    return out;
  }

  // Two arcs of opposite direction. The first angle is found numerically.
  function twoArcs(p, s, c, R, r) {
    const f = (a) => a + arcHit(turn(p, s, a, r), -s, c, R, r);
    const step = TAU / GRID, values = Array.from({ length: GRID }, (_, i) => f(i * step));
    let best = null;
    const keep = (a) => { const v = f(a); if (v < Infinity && (!best || v < best.v)) best = { a, v }; };
    const g = (Math.sqrt(5) - 1) / 2;
    for (let i = 0; i < GRID; i++) {
      const v = values[i];
      if (v === Infinity || v > values[(i + GRID - 1) % GRID] || v > values[(i + 1) % GRID]) continue;
      keep(i * step);
      let lo = Math.max(0, (i - 1) * step), hi = (i + 1) * step;
      let x1 = hi - g * (hi - lo), x2 = lo + g * (hi - lo), f1 = f(x1), f2 = f(x2);
      for (let k = 0; k < ITERATIONS; k++) {
        if (f1 <= f2) { hi = x2; x2 = x1; f2 = f1; x1 = hi - g * (hi - lo); f1 = f(x1); }
        else { lo = x1; x1 = x2; f1 = f2; x2 = lo + g * (hi - lo); f2 = f(x2); }
      }
      keep(f1 <= f2 ? x1 : x2);
    }
    return best;
  }

  // Shortest path from p to the circle of center c and radius R (the two-turn
  // candidates LR and RL are skipped if paper is true):
  // {word, length, a, b, line}, with turn angles a, b and straight length line.
  function shortest(p, c, R, r, paper = false) {
    if (Math.abs(Math.hypot(p.x - c.x, p.y - c.y) - R) < 1e-9) return { word: '', length: 0, a: 0, b: 0, line: 0 };
    let best = null;
    const keep = (word, a, b, line) => {
      const length = r * (a + b) + line;
      if (length < (best ? best.length - 1e-9 : Infinity)) best = { word, length, a, b, line };
    };
    for (const s of [1, -1]) {
      const name = s > 0 ? 'L' : 'R', a = arcHit(p, s, c, R, r);
      if (a < Infinity) keep(name, a, 0, 0);
      for (const q of radial(p, s, c, R, r)) keep(q.line > SNAP ? (q.a > SNAP ? name + 'S' : 'S') : name, q.a, 0, q.line);
    }
    for (const s of paper ? [] : [1, -1]) {
      const two = twoArcs(p, s, c, R, r);
      if (!two) continue;
      const b = arcHit(turn(p, s, two.a, r), -s, c, R, r);
      keep(s > 0 ? 'LR' : 'RL', two.a, b, 0);
    }
    return best;
  }

  const center = (m, t) => ({ x: m.x + m.v * t * Math.cos(m.course), y: m.y + m.v * t * Math.sin(m.course) });

  // Critical times of Table I of the paper, where the shortest path changes its
  // type or has a local extremum, and the times at which the circle passes over
  // the start. All are closed form.
  function criticalTimes(p, m, r) {
    const ux = Math.cos(m.course), uy = Math.sin(m.course), out = [];
    if (!(m.v > 0)) return out;
    const add = (t) => { if (t > 0 && Number.isFinite(t)) out.push(t); };
    // Times at which the center is at distance d from the point q.
    const distance = (q, d) => {
      const wx = m.x - q.x, wy = m.y - q.y, b = wx * ux + wy * uy, disc = b * b - wx * wx - wy * wy + d * d;
      if (disc < 0) return;
      for (const s of [1, -1]) add((-b + s * Math.sqrt(disc)) / m.v);
    };
    // Time at which the center crosses the line through q with heading th.
    const crossing = (q, th) => {
      const hx = Math.cos(th), hy = Math.sin(th);
      add(-(hx * (m.y - q.y) - hy * (m.x - q.x)) / (m.v * (hx * uy - hy * ux)));
    };
    distance(p, m.R);
    crossing(p, p.th);
    for (const s of [1, -1]) {
      const o = turnCenter(p, s, r);
      // Switches between L and LS, and limits of the feasible intervals.
      for (const d of [Math.hypot(r, m.R), r + m.R, Math.abs(r - m.R), r]) distance(o, d);
      // Local minima of LS and RS: the straight segment is perpendicular to the course.
      for (const q of [1, -1]) {
        const psi = m.course + q * Math.PI / 2;
        crossing({ x: o.x + s * r * Math.sin(psi), y: o.y - s * r * Math.cos(psi) }, psi);
      }
      // Local minima of L and R: the radius at the end point is perpendicular to the course.
      for (const q of [1, -1]) {
        const height = q * m.R + uy * (o.x - m.x) - ux * (o.y - m.y);
        if (Math.abs(height) > r) continue;
        for (const side of [1, -1]) {
          const along = side * Math.sqrt(r * r - height * height);
          add(((o.x - m.x) * ux + (o.y - m.y) * uy + along) / m.v);
        }
      }
    }
    return out.sort((a, b) => a - b);
  }

  // End pose of three segments with the letters of word and the lengths len.
  function follow(p, word, len, r) {
    let q = p;
    for (let i = 0; i < word.length; i++) {
      const s = SIGN[word[i]], d = len[i];
      if (s) q = turn(q, s, d / r, r);
      else q = { x: q.x + d * Math.cos(q.th), y: q.y + d * Math.sin(q.th), th: q.th };
    }
    return q;
  }

  // Heuristic of Section V of the paper: a path of one of the six Dubins types
  // with length exactly T that ends on the circle of center c, or null. The
  // first two segment lengths are sampled and the extreme points are refined;
  // the path is then found by bisection between a point inside the circle and
  // a point outside it.
  function exactPath(p, c, R, r, T, n = 32) {
    for (const word of EXACT_WORDS) {
      // u, w: the first two lengths as fractions of T, with u + w <= 1.
      const lengths = ([u, w]) => [T * u, T * w, Math.max(0, T * (1 - u - w))];
      const gap = (z) => { const q = follow(p, word, lengths(z), r); return Math.hypot(q.x - c.x, q.y - c.y) - R; };
      let low = null, high = null;
      for (let i = 0; i <= n; i++) {
        for (let j = 0; i + j <= n; j++) {
          const z = [i / n, j / n], g = gap(z);
          if (!low || g < low.g) low = { z, g };
          if (!high || g > high.g) high = { z, g };
        }
      }
      const refine = (best, sign) => {
        let h = 1 / n;
        for (let it = 0; it < 200 && h > 1e-7 && sign * best.g > 0; it++) {
          let moved = false;
          for (const [du, dw] of [[1, 0], [-1, 0], [0, 1], [0, -1], [1, -1], [-1, 1]]) {
            const u = Math.min(1, Math.max(0, best.z[0] + du * h)), w = Math.min(1 - u, Math.max(0, best.z[1] + dw * h));
            const g = gap([u, w]);
            if (sign * g < sign * best.g - 1e-12) { best = { z: [u, w], g }; moved = true; break; }
          }
          if (!moved) h /= 2;
        }
        return best;
      };
      low = refine(low, 1);
      if (low.g > 0) continue;
      high = refine(high, -1);
      if (high.g < 0) continue;
      const at = (f) => [0, 1].map((k) => low.z[k] + f * (high.z[k] - low.z[k]));
      let a = 0, b = 1;
      for (let it = 0; it < 50; it++) {
        const mid = (a + b) / 2;
        if (gap(at(mid)) > 0) b = mid; else a = mid;
      }
      const len = lengths(at(a));
      const segs = [...word].map((letter, q) => [letter, len[q]]).filter((q) => q[1] > 1e-9);
      return { word: segs.map((q) => q[0]).join(''), length: T, segs };
    }
    return null;
  }

  // First time at which D(t) <= t, where D is the shortest length. The critical
  // times split the time axis, and the step between them is limited by the gap
  // D(t) - t. The sign change is then located by bisection.
  function firstCrossing(start, m, r, tMax, paper) {
    const length = (t) => shortest(start, center(m, t), m.R, r, paper).length;
    if (length(0) <= 1e-9) return 0;
    const critical = criticalTimes(start, m, r).filter((t) => t < tMax);
    let lo = 0, gap = length(0), next = 0, hi = null;
    while (lo < tMax) {
      let t = lo + Math.max(0.02, Number.isFinite(gap) ? 0.9 * gap / (1 + m.v) : 0.02);
      while (next < critical.length && critical[next] <= lo + 1e-9) next++;
      if (next < critical.length && critical[next] < t) t = critical[next];
      gap = length(t) - t;
      // Test just before a critical time, where the length can jump.
      if (gap > 0 && t === critical[next]) {
        for (const s of [t - 1e-9, t + 1e-9]) if (length(s) - s <= 0) { hi = s; break; }
      } else if (gap <= 0) hi = t;
      if (hi !== null) break;
      lo = t;
    }
    if (hi === null) return null;
    for (let i = 0; i < 60; i++) {
      const mid = (lo + hi) / 2;
      if (length(mid) - mid > 0) lo = mid; else hi = mid;
    }
    return hi;
  }

  // Earliest time t at which a path of length t ends on the circle at time t
  // (unit speed). lower is the first time at which the shortest length is at
  // most t, which bounds the arrival time from below.
  function solve(start, m, r, tMax = 600) {
    const lower = firstCrossing(start, m, r, tMax, false);
    if (lower === null) return null;
    let t = lower, path = shortest(start, center(m, lower), m.R, r);
    // If the shortest length jumps below t, a longer path of length t is needed.
    if (Math.abs(path.length - lower) > 1e-6) {
      const at = (s) => exactPath(start, center(m, s), m.R, r, s);
      path = at(lower);
      let lo = lower;
      // The step grows from 0.02 to 0.1 while no path of that length is found.
      for (let i = 1; !path && i <= 600; i++) {
        t = lo + Math.min(0.1, 0.02 * i);
        path = at(t);
        if (!path) lo = t;
      }
      if (!path) return null;
      for (let i = 0; i < 30 && t - lo > 1e-7; i++) {
        const mid = (lo + t) / 2, found = at(mid);
        if (found) { t = mid; path = found; } else lo = mid;
      }
    }
    const end = center(m, t);
    const ux = end.x - m.x, uy = end.y - m.y, uu = ux * ux + uy * uy;
    const u = uu ? Math.max(0, Math.min(1, ((start.x - m.x) * ux + (start.y - m.y) * uy) / uu)) : 0;
    const near = Math.hypot(start.x - m.x - u * ux, start.y - m.y - u * uy);
    const far = Math.max(Math.hypot(start.x - m.x, start.y - m.y), Math.hypot(start.x - end.x, start.y - end.y));
    return { t, lower, center: end, path, swept: near <= m.R && m.R <= far, jump: t - lower > 1e-4 };
  }

  // The segments of a path as [letter, length] pairs.
  function segments(path, r) {
    if (path.segs) return path.segs;
    const first = path.word[0] === 'R' ? 'R' : 'L', out = [];
    if (path.a > 0) out.push([first, path.a * r]);
    if (path.b > 0) out.push([first === 'L' ? 'R' : 'L', path.b * r]);
    if (path.line > 0) out.push(['S', path.line]);
    return out;
  }

  // Polyline of a path returned by shortest() or solve().
  function sample(p, path, r, step = 0.05) {
    const pts = [{ x: p.x, y: p.y, th: p.th }];
    let q = pts[0];
    for (const [letter, len] of segments(path, r)) {
      const n = Math.ceil(len / step), from = q;
      for (let i = 1; i <= n; i++) pts.push(follow(from, letter, [len * i / n], r));
      q = pts[pts.length - 1];
    }
    return pts;
  }

  // The method of the paper alone (L, R, LS, RS), used for testing.
  const paperTime = (start, m, r, tMax = 600) => firstCrossing(start, m, r, tMax, true);

  return { turn, arcHit, shortest, center, criticalTimes, segments, solve, paperTime, sample };
})();
