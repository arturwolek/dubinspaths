// Waypoint generation for a total loss of thrust, after E. M. Atkins,
// I. A. Portillo, and M. J. Strube, "Emergency flight planning applied to total
// loss of thrust," Journal of Aircraft, 43(4):1205-1216, 2006 (Figs. 5 and 7).
// Lateral path: turns and straight segments. Vertical path: a constant flight
// path angle on each segment. x east, y north, headings counterclockwise from
// east inside this file, SI units. No DOM access.
//
// The paper does not state the step sizes of its iterations or the placement of
// the intermediate turn. The choices made here are marked "choice".

const GlidingDubins = (() => {
  const TAU = 2 * Math.PI, NM = 1852, FT = 0.3048, DEG = Math.PI / 180;
  // Values of Section V.B of the paper.
  const PAPER = {
    mass: 300000, area: 512, k: 0.045, cd0: 0.022, bank: 30 * DEG,
    gMax: -0.05644,      // best glide, straight flight
    gMaxTurn: -0.06514,  // best glide in a turn
    gNom: -0.10472,      // nominal, turns
    gFinal: -0.07854,    // nominal, final approach
    gMin: -0.17453,      // steepest
    dFinal: 3 * NM, dStep: 0.5 * NM,   // the increment of Algorithm 4c is a choice
  };
  const WORDS = ['LSL', 'RSR', 'LSR', 'RSL'];
  const SIGN = { L: 1, R: -1 };

  // Standard atmosphere density (troposphere and lower stratosphere).
  function density(h) {
    if (h <= 11000) return 1.225 * Math.pow(1 - 2.25577e-5 * h, 4.2559);
    return 0.36392 * Math.exp(-(h - 11000) / 6341.6);
  }
  // Turn radius of the paper.
  const radius = (g, h, p = PAPER) =>
    2 * p.mass / (p.area * density(h)) * Math.sqrt(p.k / p.cd0) * Math.cos(g) / Math.tan(p.bank);

  const mod = a => { const m = ((a % TAU) + TAU) % TAU; return m > TAU - 1e-9 ? 0 : m; };
  const centre = (q, s, r) => ({ x: q.x - s * r * Math.sin(q.th), y: q.y + s * r * Math.cos(q.th) });

  // Common tangent of two turning circles flown in directions s1 and s2.
  function tangent(c1, s1, r1, c2, s2, r2) {
    const dx = c2.x - c1.x, dy = c2.y - c1.y, k = s2 * r2 - s1 * r1;
    const L2 = dx * dx + dy * dy - k * k;
    if (L2 < 0) return null;
    const L = Math.sqrt(L2);
    return { th: Math.atan2(dy, dx) - Math.atan2(k, L), L };
  }

  // Path with two turns (circles = null) or three turns, the second of which is
  // placed a distance e to one side of the middle of the straight segment.
  // gam: {t1, tm, t3} turn angles. Returns segment data with the altitude that
  // remains for the straight segments, or null.
  function lateral(a, h0, b, hb, word, gam, p, mid) {
    const s1 = SIGN[word[0]], s3 = SIGN[word[2]];
    let h1 = h0, h3 = hb, hm = (h0 + hb) / 2, out = null;
    for (let it = 0; it < 30; it++) {
      const r1 = radius(gam.t1, h1, p), r3 = radius(gam.t3, h3, p);
      const c1 = centre(a, s1, r1), c3 = centre(b, s3, r3);
      const base = tangent(c1, s1, r1, c3, s3, r3);
      if (!base) return null;
      const turns = [], legs = [];
      if (!mid) {
        turns.push({ s: s1, r: r1, a: mod(s1 * (base.th - a.th)), g: gam.t1 });
        legs.push({ th: base.th, L: base.L });
        turns.push({ s: s3, r: r3, a: mod(s3 * (b.th - base.th)), g: gam.t3 });
      } else {
        // choice: the circle of the intermediate turn is offset from the
        // midpoint of the original straight segment, so that e = 0 gives that
        // segment back and the path lengthens as e grows.
        const rm = radius(gam.tm, hm, p), side = mid.side, sm = -side;
        const u = { x: Math.cos(base.th), y: Math.sin(base.th) }, n = { x: -u.y, y: u.x };
        const T1 = { x: c1.x + s1 * r1 * u.y, y: c1.y - s1 * r1 * u.x };
        const cm = { x: T1.x + u.x * base.L / 2 + n.x * side * (mid.e - rm),
                     y: T1.y + u.y * base.L / 2 + n.y * side * (mid.e - rm) };
        const l1 = tangent(c1, s1, r1, cm, sm, rm), l2 = tangent(cm, sm, rm, c3, s3, r3);
        if (!l1 || !l2) return null;
        let am = mod(sm * (l2.th - l1.th));
        if (am > TAU - 1e-6) am = 0;
        turns.push({ s: s1, r: r1, a: mod(s1 * (l1.th - a.th)), g: gam.t1 });
        legs.push({ th: l1.th, L: l1.L });
        turns.push({ s: sm, r: rm, a: am, g: gam.tm });
        legs.push({ th: l2.th, L: l2.L });
        turns.push({ s: s3, r: r3, a: mod(s3 * (b.th - l2.th)), g: gam.t3 });
      }
      const drop = turns.map(t => t.r * t.a * Math.tan(-t.g));
      const straight = legs.reduce((s, l) => s + l.L, 0);
      const spare = h0 - hb - drop.reduce((s, d) => s + d, 0);   // for the straight legs
      // radii are evaluated at the altitude halfway through each turn
      const n1 = h0 - drop[0] / 2, n3 = hb + drop[drop.length - 1] / 2;
      const nm = mid ? h0 - drop[0] - spare * legs[0].L / straight - drop[1] / 2 : hm;
      const change = Math.abs(n1 - h1) + Math.abs(n3 - h3) + Math.abs(nm - hm);
      h1 = n1; h3 = n3; hm = nm;
      out = { word, turns, legs, drop, straight, spare, g2: -Math.atan(spare / straight),
              length: straight + turns.reduce((s, t) => s + t.r * t.a, 0) };
      if (change < 1e-3) break;
    }
    return out;
  }

  // Shortest of the four turn-straight-turn paths.
  function shortest(a, h0, b, hb, gam, p) {
    let best = null;
    for (const word of WORDS) {
      const q = lateral(a, h0, b, hb, word, gam, p);
      if (q && (!best || q.length < best.length)) best = q;
    }
    return best;
  }

  const approach = (goal, d, g4) => ({
    q: { x: goal.x - d * Math.cos(goal.th), y: goal.y - d * Math.sin(goal.th), th: goal.th },
    h: goal.h + d * Math.tan(-g4),
  });

  // Algorithm 4a, steps 1 to 4, for one final approach length and set of angles.
  // Turn 3 uses g3 (defaults to gTurn; paper case studies use gFinal on the final turn).
  function direct(start, goal, d, gTurn, g4, p, g3) {
    const w3 = approach(goal, d, g4);
    const q = shortest(start, start.h, w3.q, w3.h, { t1: gTurn, t3: g3 !== undefined ? g3 : gTurn }, p);
    return q && Object.assign(q, { d, g4, start, goal });
  }

  const within = (g, p) => g > p.gMin - 1e-9 && g < p.gMax + 1e-9;

  // Algorithm 4b: intermediate turn so that the straight legs have the nominal angle.
  function sTurn(q4a, p) {
    const { start, goal, d, g4, word } = q4a;
    const w3 = approach(goal, d, g4);
    const gam = { t1: p.gNom, tm: p.gNom, t3: p.gNom };
    let best = null;
    for (const side of [1, -1]) {
      const at = e => lateral(start, start.h, w3.q, w3.h, word, gam, p, { side, e });
      const f = q => q.straight * Math.tan(-p.gNom) - q.spare;   // zero at the nominal angle
      let lo = 0, qlo = at(0);
      if (!qlo || f(qlo) > 0) continue;
      let hi = null, last = qlo;
      const top = 6 * q4a.straight;
      for (let i = 1; i <= 600; i++) {                             // choice: scan of the offset
        const e = top * i / 600, q = at(e);
        if (!q || q.turns[1].a > 170 * DEG) break;                 // choice: largest turn
        if (f(q) >= 0) { hi = e; break; }
        lo = e; last = q;
      }
      let q = last;
      if (hi !== null) {
        for (let i = 0; i < 60; i++) {
          const m = (lo + hi) / 2, t = at(m);
          if (!t || f(t) >= 0) hi = m; else lo = m;
        }
        q = at((lo + hi) / 2);
      }
      // choice: if the nominal angle is out of reach, the longest detour is kept
      // provided that its angle is inside the limits
      if (!q || !within(q.g2, p)) continue;
      const miss = Math.abs(q.g2 - p.gNom), was = best ? Math.abs(best.g2 - p.gNom) : Infinity;
      if (miss < was - 1e-6 || (miss < was + 1e-6 && q.length < best.length)) best = q;
    }
    return best && Object.assign(best, { d, g4, start, goal });
  }

  // Algorithm 4c: lengthen the final approach until the straight angle is allowed,
  // then bisect within the bracketed step to the exact minimum feasible d_final.
  function extended(start, goal, p) {
    let prevD = p.dFinal;
    for (let k = 1; k <= 200; k++) {
      const d = p.dFinal + k * p.dStep;
      const q = direct(start, goal, d, p.gNom, p.gFinal, p);
      if (q && within(q.g2, p)) {
        let lo = prevD, hi = d, best = q;
        for (let it = 0; it < 20; it++) {
          const mid = 0.5 * (lo + hi);
          const qm = direct(start, goal, mid, p.gNom, p.gFinal, p);
          if (qm && within(qm.g2, p)) { hi = mid; best = qm; }
          else lo = mid;
        }
        return best;
      }
      prevD = d;
    }
    return null;
  }

  // start, goal: {x, y, th, h}. Returns {type, path} or {type: 'none', reason}.
  function plan(start, goal, p = PAPER) {
    // Step 3 of Fig. 5: is the runway within reach at best glide?
    const reach = shortest(start, start.h, goal, goal.h, { t1: p.gMaxTurn, t3: p.gMaxTurn }, p);
    if (!reach) {
      // Geometric exception (Atkins et al. Sec. IV): aircraft nearly overhead
      // where a pure Dubins tangent fails -> invoke extended final approach (4c).
      const ex = extended(start, goal, p);
      if (ex) return { type: 'extended final approach', path: ex };
      return { type: 'none', reason: 'the runway cannot be reached at best glide' };
    }
    if (-reach.g2 < -p.gMax - 1e-9)
      return { type: 'none', reason: 'the runway cannot be reached at best glide' };

    const q = direct(start, goal, p.dFinal, p.gNom, p.gFinal, p);
    if (q && within(q.g2, p)) return { type: 'direct', path: q };

    if (!q || q.g2 > p.gMax) {
      // Algorithm 4a, step 6: shorter final approach and shallower angles (bisected).
      let prevT = 0;
      for (let i = 1; i <= 100; i++) {
        const t = i / 100;
        const r = direct(start, goal, (1 - t) * p.dFinal,
          p.gNom + t * (p.gMaxTurn - p.gNom), p.gFinal + t * (p.gMax - p.gFinal), p);
        if (r && within(r.g2, p)) {
          let lo = prevT, hi = t, bestR = r;
          for (let it = 0; it < 16; it++) {
            const tm = 0.5 * (lo + hi);
            const rm = direct(start, goal, (1 - tm) * p.dFinal,
              p.gNom + tm * (p.gMaxTurn - p.gNom), p.gFinal + tm * (p.gMax - p.gFinal), p);
            if (rm && within(rm.g2, p)) { hi = tm; bestR = rm; }
            else lo = tm;
          }
          return { type: 'shortened final approach', path: bestR };
        }
        prevT = t;
      }
    } else if (q.straight > 2 * q.turns[0].r) {
      const s = sTurn(q, p);
      if (s) return { type: 'S-turn', path: s };
    }
    const e = extended(start, goal, p);
    if (e) return { type: 'extended final approach', path: e };
    return { type: 'none', reason: 'no strategy of the method gives an allowed flight path angle' };
  }

  // Waypoints and segments of a planned path, in flying order.
  function segments(path) {
    const out = [];
    path.turns.forEach((t, i) => {
      out.push({ c: t.s > 0 ? 'L' : 'R', len: t.r * t.a, R: t.r, g: t.g });
      if (i < path.legs.length) out.push({ c: 'S', len: path.legs[i].L, g: path.g2 });
    });
    out.push({ c: 'S', len: path.d, g: path.g4 });
    return out;
  }

  // Points {x, y, z, th, pitch, s} along the path, about `step` apart.
  function sample(path, step) {
    let { x, y, th } = path.start, z = path.start.h, s = 0;
    const pts = [];
    for (const g of segments(path)) {
      if (g.len <= 1e-6) continue;
      const n = Math.ceil(g.len / step), ds = g.len / n, slope = Math.tan(-g.g);
      pts.push({ x, y, z, th, pitch: g.g, s });
      for (let j = 0; j < n; j++) {
        if (g.c === 'S') { x += ds * Math.cos(th); y += ds * Math.sin(th); }
        else {
          const R = g.c === 'L' ? g.R : -g.R, next = th + ds / R;
          x += R * (Math.sin(next) - Math.sin(th));
          y -= R * (Math.cos(next) - Math.cos(th));
          th = next;
        }
        z -= ds * slope; s += ds;
        pts.push({ x, y, z, th, pitch: g.g, s });
      }
    }
    return pts;
  }

  return { PAPER, NM, FT, density, radius, plan, direct, segments, sample };
})();

if (typeof module !== 'undefined') module.exports = GlidingDubins;
