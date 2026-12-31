// Earliest rendezvous of a Dubins car (unit speed) with a point moving on a
// racetrack, matching its heading. No DOM access. Requires dubins-core.js.

const Racetrack = (() => {
  const WORDS = ['LSL', 'RSR', 'LSR', 'RSL', 'RLR', 'LRL'];
  const PI = Math.PI;
  const lap = (s) => 2 * s.ell + 2 * PI * s.rho;

  // Pose at arc length d along the track, traveled counterclockwise.
  function pose(s, d) {
    const total = lap(s), ell = s.ell, rho = s.rho;
    d = ((d % total) + total) % total;
    let x, y, th;
    if (d < ell) { x = -ell / 2 + d; y = -rho; th = 0; }
    else if (d < ell + PI * rho) {
      const a = -PI / 2 + (d - ell) / rho;
      x = ell / 2 + rho * Math.cos(a); y = rho * Math.sin(a); th = a + PI / 2;
    } else if (d < 2 * ell + PI * rho) { x = ell / 2 - (d - ell - PI * rho); y = rho; th = PI; }
    else {
      const a = PI / 2 + (d - 2 * ell - PI * rho) / rho;
      x = -ell / 2 + rho * Math.cos(a); y = rho * Math.sin(a); th = a + PI / 2;
    }
    const c = Math.cos(s.rot), n = Math.sin(s.rot);
    return { x: s.center.x + c * x - n * y, y: s.center.y + n * x + c * y, th: th + s.rot };
  }

  function pointPose(s, t) {
    const q = pose(s, s.s0 + s.dir * s.v * t);
    if (s.dir < 0) q.th += PI;
    return q;
  }

  function words(p0, p1, r) {
    const dx = p1.x - p0.x, dy = p1.y - p0.y, a = Math.atan2(dy, dx);
    return DubinsCore.candidates(DubinsCore.mod2pi(p0.th - a), DubinsCore.mod2pi(p1.th - a), Math.hypot(dx, dy) / r);
  }

  const CSC = 4; // the first four entries of WORDS are the CSC words

  // Smallest distance from a point to the racetrack curve.
  function trackDistance(s, p) {
    const c = Math.cos(s.rot), n = Math.sin(s.rot), dx = p.x - s.center.x, dy = p.y - s.center.y;
    const x = c * dx + n * dy, y = -n * dx + c * dy;
    const d = Math.hypot(Math.max(0, Math.abs(x) - s.ell / 2), y);
    return Math.abs(d - s.rho);
  }
  // Separation condition of Manyam and Casbeer (2020): the whole track is more than 4r from the start.
  const separated = (p0, s, r) => trackDistance(s, p0) >= 4 * r - 1e-9;

  // Shortest CSC length to the pose of the point at time t.
  function dcsc(p0, s, r, t) {
    const row = words(p0, pointPose(s, t), r);
    let best = null;
    for (let j = 0; j < CSC; j++) {
      const w = row[WORDS[j]];
      if (!w) continue;
      const length = (w[0] + w[1] + w[2]) * r;
      if (!best || length < best.length) best = { word: WORDS[j], tpq: w, length };
    }
    return best;
  }

  // Earliest interception. Under the separation condition D(t), the shortest CSC length, is continuous
  // and |dD/dt| <= v (1 + 2r / rho) = K. So D(t) - t falls at rate at most 1 + K, a step of
  // (D(t) - t) / (1 + K) cannot pass the first root, and the march converges to it. Otherwise all six
  // words are scanned and the first exact solution is returned (feasible, not necessarily optimal).
  function solve(p0, s, r, tMax = 200, dt = 0.005) {
    const sep = separated(p0, s, r);
    if (sep) {
      const K = s.v * (1 + 2 * r / s.rho);
      let t = 0;
      for (let i = 0; i < 1e6 && t <= tMax; i++) {
        const c = dcsc(p0, s, r, t), f = c.length - t;
        if (f <= 1e-9) return { t, word: c.word, tpq: c.tpq, end: pointPose(s, t), sep };
        t += f / (1 + K);
      }
      return null;
    }
    const q0 = pointPose(s, 0);
    const dth0 = Math.abs(Math.atan2(Math.sin(p0.th - q0.th), Math.cos(p0.th - q0.th)));
    if (Math.hypot(p0.x - q0.x, p0.y - q0.y) < 1e-9 && dth0 < 1e-9) {
      return { t: 0, word: 'LSL', tpq: [0, 0, 0], end: q0, sep };
    }
    const lags = (t) => {
      const row = words(p0, pointPose(s, t), r);
      return WORDS.map((w) => (row[w] ? (row[w][0] + row[w][1] + row[w][2]) * r - t : Infinity));
    };
    let previous = lags(0);
    for (let i = 1; i * dt <= tMax; i++) {
      const t = i * dt, current = lags(t);
      let best = null;
      WORDS.forEach((word, j) => {
        const positive = previous[j] > 0;
        if (positive === (current[j] > 0)) return;
        let lo = t - dt, hi = t;
        for (let n = 0; n < 50; n++) { const mid = (lo + hi) / 2; if ((lags(mid)[j] > 0) === positive) lo = mid; else hi = mid; }
        if (Math.abs(lags(hi)[j]) < 1e-6 && (!best || hi < best.t)) {
          const end = pointPose(s, hi);
          best = { t: hi, word, tpq: words(p0, end, r)[word], end, sep };
        }
      });
      if (best) return best;
      previous = current;
    }
    return null;
  }

  return { lap, pose, pointPose, solve, dcsc, separated };
})();
