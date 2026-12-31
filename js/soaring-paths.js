// Paths of least altitude loss for a sailplane with a quadratic glide polar.
// Method: A. Wolek and C. Woolsey, Technical Soaring 40(2), 9-23, 2016.
// Equation numbers refer to that paper.

const SoaringPaths = (() => {
  const TAU = 2 * Math.PI;

  // The DG-1001M polar of Eq. (27) is given for speed in km/h.
  function sailplane(turnRate = Math.PI / 15) {
    const a = 0.0002093 * 3.6 * 3.6, b = -0.0381 * 3.6, c = 2.3146;
    const p = { a, b, c, u: turnRate, vStall: 75.6 / 3.6, vMs: -b / (2 * a), vStf: Math.sqrt(c / a) };
    p.sink = (v) => a * v * v + b * v + c;
    return p;
  }

  // Turn from heading psi by delta with constant lam and theta, at speed
  // V - lam cos(psi - theta), Eqs. (32)-(35). Returns [dx, dy, altitude loss].
  function piece(p, V, psi, delta, theta, lam) {
    const end = psi + delta, k = Math.sign(delta) / p.u;
    const dx = V * (Math.sin(end) - Math.sin(psi)) - lam / 2 *
      (delta * Math.cos(theta) + (Math.sin(2 * end - theta) - Math.sin(2 * psi - theta)) / 2);
    const dy = V * (Math.cos(psi) - Math.cos(end)) - lam / 2 *
      (delta * Math.sin(theta) - (Math.cos(2 * end - theta) - Math.cos(2 * psi - theta)) / 2);
    const dh = p.sink(V) * delta + p.a * lam * lam / 2 *
      (delta + (Math.sin(2 * (end - theta)) - Math.sin(2 * (psi - theta))) / 2);
    return [k * dx, k * dy, k * dh];
  }

  // Turn with speed max(vStall, vMs - lam cos(psi - theta)). The heading
  // interval is split where the speed reaches or leaves the stall speed.
  function arc(p, psi, delta, theta, lam) {
    if (delta === 0) return [0, 0, 0];
    if (lam <= p.vMs - p.vStall) return piece(p, p.vMs, psi, delta, theta, lam);
    const half = Math.acos((p.vMs - p.vStall) / lam), lo = Math.min(psi, psi + delta), hi = Math.max(psi, psi + delta);
    const cuts = [lo, hi];
    for (const off of [-half, half]) {
      for (let x = theta + off + TAU * Math.ceil((lo - theta - off) / TAU); x < hi; x += TAU) cuts.push(x);
    }
    cuts.sort((a, b) => a - b);
    const sum = [0, 0, 0];
    for (let i = 0; i + 1 < cuts.length; i++) {
      const a = delta > 0 ? cuts[i] : cuts[i + 1], d = (delta > 0 ? 1 : -1) * (cuts[i + 1] - cuts[i]);
      if (d === 0) continue;
      const stalled = Math.cos(a + d / 2 - theta) > (p.vMs - p.vStall) / lam;
      const r = stalled ? piece(p, p.vStall, a, d, theta, 0) : piece(p, p.vMs, a, d, theta, lam);
      sum[0] += r[0]; sum[1] += r[1]; sum[2] += r[2];
    }
    return sum;
  }

  // The angle of sense s (+1 left, -1 right) equal to angle modulo 2 pi.
  function sense(angle, s) {
    const a = (((s * angle) % TAU) + TAU) % TAU;
    return s * (a > TAU - 1e-9 ? 0 : a);
  }

  function bsbParts(p, goal, alpha, s2) {
    const lam = p.vStf - p.vMs, theta = alpha - Math.PI; // straight heading is theta + pi
    const gamma = sense(goal.th - alpha, s2);
    const a = arc(p, 0, alpha, theta, lam), b = arc(p, alpha, gamma, theta, lam);
    const rx = goal.x - a[0] - b[0], ry = goal.y - a[1] - b[1];
    const c = Math.cos(alpha), s = Math.sin(alpha), L = c * rx + s * ry;
    return { miss: c * ry - s * rx, L, gamma, loss: a[2] + b[2] + L * p.sink(p.vStf) / p.vStf };
  }

  // Turn, straight segment at the speed to fly, turn.
  function bsb(p, goal) {
    const found = [], num = 90;
    for (const s1 of [1, -1]) {
      for (const s2 of [1, -1]) {
        let pa = 0, prev = bsbParts(p, goal, 0, s2);
        for (let i = 1; i <= num; i++) {
          const alpha = s1 * TAU * i / num, cur = bsbParts(p, goal, alpha, s2);
          if (prev.miss * cur.miss <= 0) {
            let lo = pa, hi = alpha, mlo = prev.miss;
            for (let it = 0; it < 40; it++) {
              const mid = (lo + hi) / 2, miss = bsbParts(p, goal, mid, s2).miss;
              if (miss * mlo <= 0) hi = mid; else { lo = mid; mlo = miss; }
            }
            const r = bsbParts(p, goal, lo, s2);
            if (Math.abs(r.miss) < 1e-3 && r.L >= -1e-6) {
              const theta = lo - Math.PI, lam = p.vStf - p.vMs;
              found.push({ type: 'BSB', loss: r.loss,
                segs: [{ d: lo, theta, lam }, { L: Math.max(r.L, 0) }, { d: r.gamma, theta, lam }] });
            }
          }
          pa = alpha; prev = cur;
        }
      }
    }
    return found;
  }

  // Segments of a turns-only candidate, or null. q = (alpha, w): size of the
  // first turn, and the heading width w of a full turn between two switches of
  // turn direction (half of it for BB). The turn rate switches where H = 0 and
  // the heading adjoint is zero, which gives v = vStf there, and therefore
  // lam cos(w / 2) = -(vStf - vMs). So lam follows from w.
  function turns(p, cls, goal, s, q) {
    const [alpha, w] = q, half = cls === 'BB' ? w : w / 2;
    if (alpha < -1e-9 || half < Math.PI / 2 + 0.003 || half > Math.PI + 1e-9) return null;
    const lam = -(p.vStf - p.vMs) / Math.cos(half);
    const a = s * alpha;
    if (cls === 'BB') {
      if (alpha > 2 * w + 1e-9) return null;
      const theta = a - s * w, g = sense(goal.th - a, -s);
      return Math.abs(g) > 2 * w + 1e-9 ? null : [{ d: a, theta, lam }, { d: g, theta, lam }];
    }
    if (alpha > w + 1e-9) return null;
    const beta = -s * w, theta = a + beta / 2;
    let segs, g;
    if (cls === 'BBB') {
      g = sense(goal.th - a - beta, s);
      segs = [{ d: a, theta, lam }, { d: beta, theta, lam }, { d: g, theta, lam }];
    } else {
      g = sense(goal.th - a, -s);
      segs = [{ d: a, theta, lam }, { d: beta, theta, lam }, { d: -beta, theta, lam }, { d: g, theta, lam }];
    }
    return Math.abs(g) <= w + 1e-9 ? segs : null;
  }

  // Damped Newton iteration on two unknowns for the final position. build(u)
  // returns the list of segments, or null if u is not admissible.
  function newton(p, goal, build, q) {
    const residual = (u) => {
      const segs = build(u);
      if (!segs) return null;
      let x = 0, y = 0, h = 0, psi = 0;
      for (const g of segs) {
        const d = arc(p, psi, g.d, g.theta, g.lam);
        x += d[0]; y += d[1]; h += d[2]; psi += g.d;
      }
      return { x: x - goal.x, y: y - goal.y, h, segs };
    };
    let r = residual(q);
    for (let it = 0; it < 30 && r; it++) {
      const norm = Math.hypot(r.x, r.y);
      if (norm < 1e-6) return { loss: r.h, segs: r.segs, q };
      const jac = [];
      for (let j = 0; j < 2; j++) {
        for (const step of [1e-6, -1e-6]) {
          const u = q.slice(); u[j] += step;
          const rn = residual(u);
          if (rn) { jac.push([(rn.x - r.x) / step, (rn.y - r.y) / step]); break; }
        }
      }
      if (jac.length < 2) return null;
      const [[a, c], [b, d]] = jac, det = a * d - b * c;
      if (Math.abs(det) < 1e-12) return null;
      const du = [-(d * r.x - b * r.y) / det, -(a * r.y - c * r.x) / det];
      let scale = 1, u = null, rn = null;
      while (scale > 0.02) {
        u = [q[0] + scale * du[0], q[1] + scale * du[1]];
        rn = residual(u);
        if (rn && Math.hypot(rn.x, rn.y) < norm) break;
        scale /= 2; rn = null;
      }
      if (!rn) return null;
      q = u; r = rn;
    }
    return null;
  }

  // Best candidate of each class B, BB, BBB, BBBB and first turn sense.
  function turnsOnly(p, goal) {
    const found = [];
    if (Math.hypot(goal.x, goal.y) > 8 * p.vStf / p.u) return found;
    let seed = 1;
    const rand = () => (seed = (seed * 48271) % 2147483647) / 2147483647;
    for (const cls of ['B', 'BB', 'BBB', 'BBBB']) {
      for (const s of [1, -1]) {
        let best = null;
        const full = cls === 'BB' ? Math.PI : TAU;
        const build = cls === 'B'
          // a single turn: theta and lam are both free
          ? (u) => (u[1] < 0 ? null : [{ d: sense(goal.th, s), theta: u[0], lam: u[1] }])
          : (u) => turns(p, cls, goal, s, u);
        for (let tries = 0, starts = 0; starts < 60 && tries < 3000; tries++) {
          let q;
          if (cls === 'B') q = [rand() * TAU, rand() * 2 * (p.vStf - p.vMs)];
          else {
            const w = full / 2 + rand() * full / 2;
            q = [rand() * (cls === 'BB' ? 2 * w : w), w];
          }
          if (!build(q)) continue;
          starts++;
          const sol = newton(p, goal, build, q);
          if (sol && (!best || sol.loss < best.loss)) best = sol;
        }
        if (best) found.push({ type: cls, loss: best.loss, segs: best.segs, lam: best.segs[0].lam });
      }
    }
    return found;
  }

  // Dubins path at the speed to fly, for comparison.
  function dubins(p, goal) {
    const r = p.vStf / p.u, base = Math.atan2(goal.y, goal.x);
    const words = DubinsCore.candidates(DubinsCore.mod2pi(-base), DubinsCore.mod2pi(goal.th - base),
      Math.hypot(goal.x, goal.y) / r);
    let best = null;
    for (const [word, tpq] of Object.entries(words)) {
      const length = r * (tpq[0] + tpq[1] + tpq[2]);
      if (!best || length < best.length) best = { word, tpq, length, radius: r };
    }
    best.loss = best.length * p.sink(p.vStf) / p.vStf;
    return best;
  }

  function plan(p, goal) {
    // Candidates that exceed the maximum speed are not admissible. The value of
    // vMax (270 km/h) was chosen for this site.
    const vMax = 270 / 3.6;
    return [...bsb(p, goal), ...turnsOnly(p, goal)]
      .filter((c) => sample(p, c).every((q) => q.v <= vMax + 1e-9))
      .sort((a, b) => a.loss - b.loss);
  }

  const word = (c) => c.segs.map((g) => (g.L !== undefined ? 'S' : g.d > 0 ? 'L' : 'R')).join('');

  // Samples {x, y, th, t, v, turn} along a candidate.
  function sample(p, cand) {
    const out = [];
    let x = 0, y = 0, psi = 0, t = 0;
    for (const g of cand.segs) {
      if (g.L !== undefined) {
        const n = Math.max(2, Math.ceil(g.L / 10));
        for (let i = 0; i <= n; i++) {
          const d = g.L * i / n;
          out.push({ x: x + d * Math.cos(psi), y: y + d * Math.sin(psi), th: psi, t: t + d / p.vStf, v: p.vStf, turn: 0 });
        }
        x += g.L * Math.cos(psi); y += g.L * Math.sin(psi); t += g.L / p.vStf;
      } else {
        const n = Math.max(2, Math.ceil(Math.abs(g.d) / 0.04));
        for (let i = 0; i <= n; i++) {
          const d = g.d * i / n, r = arc(p, psi, d, g.theta, g.lam);
          out.push({ x: x + r[0], y: y + r[1], th: psi + d, t: t + Math.abs(d) / p.u,
            v: Math.max(p.vStall, p.vMs - g.lam * Math.cos(psi + d - g.theta)), turn: Math.sign(g.d) * p.u });
        }
        const r = arc(p, psi, g.d, g.theta, g.lam);
        x += r[0]; y += r[1]; t += Math.abs(g.d) / p.u; psi += g.d;
      }
    }
    return out;
  }

  return { sailplane, arc, bsb, turnsOnly, plan, dubins, word, sample };
})();

if (typeof module !== 'undefined') module.exports = SoaringPaths;
