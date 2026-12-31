// Earliest rendezvous of a Dubins car (unit speed) with a point moving on a
// circle, matching its heading. No DOM access. Requires dubins-core.js and
// path-to-circle.js.

const MovingPoint = (() => {
  const pose = (s, t) => PathToCircle.endPose(s.circle, s.rho, s.dir, s.a0 + s.dir * s.v * t / s.rho);

  const CSC = ['LSL', 'RSR', 'LSR', 'RSL'];

  // The paper's separation condition: every point of the circle is more than 4r from the start.
  const separated = (p0, s, r) => Math.abs(Math.hypot(s.circle.x - p0.x, s.circle.y - p0.y) - s.rho) >= 4 * r - 1e-9
    && Math.hypot(s.circle.x - p0.x, s.circle.y - p0.y) > s.rho;

  // Shortest CSC path length to the pose of the point at time t.
  function dcsc(p0, s, r, t) {
    const row = PathToCircle.words(p0, pose(s, t), r);
    let best = null;
    for (const word of CSC) if (row[word] && (!best || row[word].length < best.length)) best = { word, length: row[word].length, tpq: row[word].tpq };
    return best;
  }

  function bisect(f, lo, hi) {
    for (let k = 0; k < 60; k++) { const mid = (lo + hi) / 2; if (f(mid) > 0) lo = mid; else hi = mid; }
    return hi;
  }

  // Earliest interception time. Under the separation condition the length D(t) of the shortest CSC
  // path is continuous (Manyam et al., 2019, Theorem 1) and its first root of D(t) = t is the
  // optimum. Otherwise all six Dubins words are searched and the first
  // exact solution is returned, which is feasible but need not be optimal.
  function solve(p0, s, r, tMax = 80, dt = 0.005) {
    const sep = separated(p0, s, r);
    if (sep) {
      // |dD/dt| <= v (1 + 2r / rho) = K, so f(t) = D(t) - t falls at rate at most 1 + K and a step
      // of f / (1 + K) can never pass the first root.
      const K = s.v * (1 + 2 * r / s.rho);
      let t = 0;
      for (let i = 0; i < 1e6 && t <= tMax; i++) {
        const c = dcsc(p0, s, r, t), f = c.length - t;
        if (f <= 1e-9) return { t, word: c.word, tpq: c.tpq, end: pose(s, t), sep };
        t += f / (1 + K);
      }
      return null;
    }
    const lag = (word, t) => { const w = PathToCircle.words(p0, pose(s, t), r)[word]; return w ? w.length - t : Infinity; };
    const previous = {};
    PathToCircle.WORDS.forEach((w) => { previous[w] = lag(w, 0); });
    for (const w of PathToCircle.WORDS) {
      if (Math.abs(previous[w]) < 1e-6) return { t: 0, word: w, tpq: PathToCircle.words(p0, pose(s, 0), r)[w].tpq, end: pose(s, 0), sep };
    }
    for (let i = 1; i * dt <= tMax; i++) {
      const t = i * dt, row = PathToCircle.words(p0, pose(s, t), r);
      let best = null;
      for (const word of PathToCircle.WORDS) {
        const f = row[word] ? row[word].length - t : Infinity;
        if ((previous[word] > 0) !== (f > 0) && Number.isFinite(f) && Number.isFinite(previous[word])) {
          const sign = previous[word] > 0 ? 1 : -1;
          const root = bisect((u) => sign * lag(word, u), t - dt, t);
          if (Math.abs(lag(word, root)) < 1e-6 && (!best || root < best.t)) {
            const end = pose(s, root);
            best = { t: root, word, tpq: PathToCircle.words(p0, end, r)[word].tpq, end, sep };
          }
        }
        previous[word] = f;
      }
      if (best) return best;
    }
    return null;
  }

  return { pose, solve, dcsc, separated };
})();
