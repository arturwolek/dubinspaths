// Shortest Dubins path from a point on one circular arc to a point on another
// arc, tangent to both arcs. No DOM access. Needs dubins-core.js and
// path-to-circle.js.
//
// S. G. Manyam and D. W. Casbeer, "On shortest arc-to-arc Dubins path," IEEE
// ICRA, 2023: the shortest path is among a finite set of configurations.
// For every path type, either the arc angle is at the end of its interval, or
// an interior condition holds: the straight segment (CSC) or the inflection
// points (CCC, CS, SC, CC) lie on a line through the center of the arc whose
// angle is free. The conditions are solved here in closed form where possible
// and by a one-dimensional root search otherwise. Both directions of travel on
// each arc are handled. Written for dubinspaths.com.
//
// An arc is {x, y, radius, from, span}, with angles in radians measured
// counterclockwise. A direction is +1 (counterclockwise) or -1 (clockwise).

const ArcToArc = (() => {
  const TAU = 2 * Math.PI, HALF_PI = Math.PI / 2;
  const WORDS = ['LRL', 'LSL', 'LSR', 'RLR', 'RSL', 'RSR'];
  const SIDES = [1, -1];

  const pose = (arc, dir, a) => PathToCircle.endPose(arc, arc.radius, dir, a);
  const mod = (a) => ((a % TAU) + TAU) % TAU;

  // The angle a if it lies on the arc (ends included), otherwise null.
  function onArc(arc, a) {
    const t = mod(a - arc.from);
    if (t <= arc.span + 1e-9) return arc.from + Math.min(t, arc.span);
    return t > TAU - 1e-9 ? arc.from : null;
  }

  // All roots of f on [lo, hi] that show a sign change between samples.
  function roots(f, lo, hi, n = 360) {
    const out = [], step = (hi - lo) / n;
    let x0 = lo, f0 = f(lo);
    for (let i = 1; i <= n; i++) {
      const x1 = i === n ? hi : lo + i * step, f1 = f(x1);
      if (f0 === 0) out.push(x0);
      if (Number.isFinite(f0) && Number.isFinite(f1) && f0 * f1 < 0) {
        let a = x0, b = x1, fa = f0;
        for (let k = 0; k < 60; k++) {
          const m = (a + b) / 2, fm = f(m);
          if (fa * fm <= 0) b = m; else { a = m; fa = fm; }
        }
        out.push((a + b) / 2);
      }
      x0 = x1; f0 = f1;
    }
    if (f0 === 0) out.push(x0);
    return out;
  }

  // Intersection points of two circles.
  function meet(a, ra, b, rb) {
    const dx = b.x - a.x, dy = b.y - a.y, d = Math.hypot(dx, dy);
    if (d < 1e-12 || d > ra + rb + 1e-9 || d < Math.abs(ra - rb) - 1e-9) return [];
    const u = (ra * ra - rb * rb + d * d) / (2 * d), h = Math.sqrt(Math.max(0, ra * ra - u * u));
    return SIDES.map((s) => ({ x: a.x + (u * dx - s * h * dy) / d, y: a.y + (u * dy + s * h * dx) / d }));
  }

  // Candidate pairs of arc angles [alpha1, alpha2] of Theorem 1 of the paper.
  function pairs(arc1, dir1, arc2, dir2, r) {
    const arcs = [arc1, arc2], dirs = [dir1, dir2], out = [];
    const ends = arcs.map((a) => (a.span < TAU - 1e-9 ? [a.from, a.from + a.span] : [a.from]));
    const add = (i, a, b) => {
      // a belongs to arc i and b to the other arc.
      const first = onArc(arcs[0], i ? b : a), second = onArc(arcs[1], i ? a : b);
      if (first !== null && second !== null) out.push([first, second]);
    };
    // Signed distance from the arc center to the turn center along the radius.
    const offset = (i, s) => arcs[i].radius - dirs[i] * s * r;
    const center = (i, s, a) => ({ x: arcs[i].x + offset(i, s) * Math.cos(a), y: arcs[i].y + offset(i, s) * Math.sin(a) });
    // Arc angle of the turn center c, or null if c cannot be reached.
    const angleOf = (i, s, c) => {
      const d = offset(i, s), dx = c.x - arcs[i].x, dy = c.y - arcs[i].y;
      if (Math.abs(d) < 1e-9 || Math.abs(Math.hypot(dx, dy) - Math.abs(d)) > 1e-6) return null;
      return Math.atan2(dy, dx) + (d < 0 ? Math.PI : 0);
    };
    // Arc angles whose turn center is at signed distance s r from a line of heading psi through the arc center.
    const onLine = (i, s, psi) => {
      const d = offset(i, s);
      if (Math.abs(d) < 1e-12 || Math.abs(r / d) > 1 + 1e-12) return [];
      const t = Math.asin(Math.max(-1, Math.min(1, s * r / d)));
      return [psi + t, psi + Math.PI - t];
    };
    // Headings psi with g sin(beta - psi) = value, for the vector (g, beta).
    const headings = (v, value) => {
      const g = Math.hypot(v.x, v.y), beta = Math.atan2(v.y, v.x);
      if (g < 1e-12 || Math.abs(value / g) > 1 + 1e-12) return [];
      const t = Math.asin(Math.max(-1, Math.min(1, value / g)));
      return [beta - t, beta - Math.PI + t];
    };

    for (const a of ends[0]) for (const b of ends[1]) add(0, a, b);

    const D = Math.hypot(arc2.x - arc1.x, arc2.y - arc1.y), phi = Math.atan2(arc2.y - arc1.y, arc2.x - arc1.x);
    const e = { x: Math.cos(phi), y: Math.sin(phi) };

    // S: one straight segment tangent to both arcs.
    for (const psi of headings({ x: arc2.x - arc1.x, y: arc2.y - arc1.y }, dir2 * arc2.radius - dir1 * arc1.radius)) {
      add(0, psi - dir1 * HALF_PI, psi - dir2 * HALF_PI);
    }

    // CSC, both angles free: the straight segment lies on the line of the two centers.
    for (const psi of [phi, phi + Math.PI]) {
      for (const s1 of SIDES) for (const s2 of SIDES) {
        for (const a of onLine(0, s1, psi)) for (const b of onLine(1, s2, psi)) add(0, a, b);
      }
    }

    for (const i of [0, 1]) {
      const j = 1 - i, own = arcs[i], other = arcs[j];
      // In the list below, arc i carries the turn and arc j the other end.
      for (const fixed of ends[j]) {
        const end = pose(other, dirs[j], fixed);
        for (const s of SIDES) {
          // CSC with one angle at a bound: the line passes through the free center.
          const c = center(j, s, fixed);
          for (const psi of headings({ x: c.x - own.x, y: c.y - own.y }, s * r)) {
            for (const s2 of SIDES) for (const a of onLine(i, s2, psi)) add(i, a, fixed);
          }
          // CS or SC ending with a straight segment at the fixed arc point.
          const u = { x: Math.cos(end.th), y: Math.sin(end.th) };
          const q = { x: end.x - s * r * u.y, y: end.y + s * r * u.x };
          const wx = q.x - own.x, wy = q.y - own.y, b = wx * u.x + wy * u.y;
          const disc = b * b - wx * wx - wy * wy + offset(i, s) ** 2;
          if (disc > -1e-9) {
            for (const sign of SIDES) {
              const t = -b + sign * Math.sqrt(Math.max(0, disc));
              const a = angleOf(i, s, { x: q.x + t * u.x, y: q.y + t * u.y });
              if (a !== null) add(i, a, fixed);
            }
          }
          // CS or SC with the turn at the fixed arc point.
          const cf = center(j, s, fixed);
          for (const psi of headings({ x: cf.x - own.x, y: cf.y - own.y }, s * r - dirs[i] * own.radius)) {
            add(i, psi - dirs[i] * HALF_PI, fixed);
          }
          // CC with one angle at a bound.
          for (const p of meet(cf, 2 * r, own, Math.abs(offset(i, -s)))) {
            const a = angleOf(i, -s, p);
            if (a !== null) add(i, a, fixed);
          }
          // CCC with one angle at a bound: inflection points on a line through the free center.
          const vx = cf.x - own.x, vy = cf.y - own.y, g = Math.hypot(vx, vy), beta = Math.atan2(vy, vx);
          for (const k of [-1, 0, 1]) {
            const x3 = (w) => g * Math.cos(w) + 4 * k * Math.sqrt(r * r - (g * Math.sin(w)) ** 2);
            const f = (w) => (g * Math.sin(w)) ** 2 + x3(w) ** 2 - offset(i, s) ** 2;
            const half = g > r ? Math.asin(r / g) : 0;
            const ranges = g > r ? [[-half, half], [Math.PI - half, Math.PI + half]] : [[0, TAU]];
            for (const [lo, hi] of ranges) {
              for (const w of roots(f, lo + 1e-12, hi - 1e-12, 240)) {
                const psi = beta - w, h = g * Math.sin(w), x = x3(w);
                const a = angleOf(i, s, { x: own.x + x * Math.cos(psi) - h * Math.sin(psi), y: own.y + x * Math.sin(psi) + h * Math.cos(psi) });
                if (a !== null) add(i, a, fixed);
              }
            }
          }
        }
      }

      // CS (i = 0) or SC (i = 1), both free: the junction lies on the line of the two centers.
      for (const s of SIDES) {
        const d = offset(i, s), axis = i ? phi + Math.PI : phi;
        for (const branch of [0, 1]) {
          const alpha = (psi) => {
            const x = s * r * Math.cos(psi - axis) / d;
            if (!(Math.abs(x) <= 1)) return NaN;
            return axis + (branch ? Math.PI - Math.asin(x) : Math.asin(x));
          };
          const f = (psi) => {
            const c = center(i, s, alpha(psi));
            return Math.cos(psi) * (c.y - other.y) - Math.sin(psi) * (c.x - other.x) - s * r + dirs[j] * other.radius;
          };
          for (const psi of roots(f, axis - Math.PI, axis + Math.PI, 720)) add(i, alpha(psi), psi - dirs[j] * HALF_PI);
        }
      }
    }

    for (const s of SIDES) {
      const d1 = offset(0, s);
      // C: one arc of radius r tangent to both arcs.
      for (const c of meet(arc1, Math.abs(d1), arc2, Math.abs(offset(1, s)))) {
        const a = angleOf(0, s, c), b = angleOf(1, s, c);
        if (a !== null && b !== null) add(0, a, b);
      }
      if (D < 1e-9) continue;

      // CC, both free: the inflection point lies on the line of the two centers.
      {
        const d2 = offset(1, -s), reach = Math.abs(d1) + r;
        const cubic = (t) => 2 * t * t * t - 3 * D * t * t + (D * D - d1 * d1 - d2 * d2 + 2 * r * r) * t + D * (d1 * d1 - r * r);
        for (const t of roots(cubic, -reach, reach, 720)) {
          if (Math.abs(t) < 1e-9 || Math.abs(d1) < 1e-9) continue;
          const along = (t * t + d1 * d1 - r * r) / (2 * t), across = d1 * d1 - along * along;
          if (across < -1e-9) continue;
          for (const side of SIDES) {
            const h = side * Math.sqrt(Math.max(0, across));
            const c1 = { x: arc1.x + along * e.x - h * e.y, y: arc1.y + along * e.y + h * e.x };
            const c2 = { x: 2 * (arc1.x + t * e.x) - c1.x, y: 2 * (arc1.y + t * e.y) - c1.y };
            const a = angleOf(0, s, c1), b = angleOf(1, -s, c2);
            if (a !== null && b !== null) add(0, a, b);
          }
        }
      }

      // CCC, both free: the two inflection points lie on the line of the two centers.
      {
        const d3 = offset(1, s), hm = Math.min(r, Math.abs(d1), Math.abs(d3));
        if (hm < 1e-9) continue;
        for (const e1 of SIDES) for (const e3 of SIDES) for (const k of [-1, 0, 1]) {
          const x1 = (h) => e1 * Math.sqrt(Math.max(0, d1 * d1 - h * h));
          const f = (w) => {
            const h = hm * Math.sin(w);
            return D + e3 * Math.sqrt(Math.max(0, d3 * d3 - h * h)) - x1(h) - 4 * k * Math.sqrt(Math.max(0, r * r - h * h));
          };
          for (const w of roots(f, -HALF_PI, HALF_PI, 240)) {
            const h = hm * Math.sin(w), a1 = x1(h), a3 = a1 + 4 * k * Math.sqrt(Math.max(0, r * r - h * h));
            const at = (x) => ({ x: arc1.x + x * e.x - h * e.y, y: arc1.y + x * e.y + h * e.x });
            const a = angleOf(0, s, at(a1)), b = angleOf(1, s, at(a3));
            if (a !== null && b !== null) add(0, a, b);
          }
        }
      }
    }
    return out;
  }

  // The best path of each word over the candidate configurations, by length.
  function candidates(arc1, dir1, arc2, dir2, r) {
    const best = {};
    for (const [a, b] of pairs(arc1, dir1, arc2, dir2, r)) {
      // A small shift guards against round-off where a word starts to exist.
      for (const [da, db] of [[0, 0], [1e-9, 0], [-1e-9, 0], [0, 1e-9], [0, -1e-9]]) {
        const a1 = onArc(arc1, a + da), a2 = onArc(arc2, b + db);
        if (a1 === null || a2 === null) continue;
        const found = PathToCircle.words(pose(arc1, dir1, a1), pose(arc2, dir2, a2), r);
        for (const word of WORDS) {
          if (found[word] && (!best[word] || found[word].length < best[word].length)) {
            best[word] = { word, length: found[word].length, tpq: found[word].tpq, angles: [a1, a2] };
          }
        }
      }
    }
    return Object.values(best)
      .map((s) => ({ ...s, start: pose(arc1, dir1, s.angles[0]), end: pose(arc2, dir2, s.angles[1]) }))
      .sort((a, b) => a.length - b.length);
  }

  return { WORDS, pose, pairs, candidates };
})();
