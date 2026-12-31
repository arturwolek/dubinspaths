// Continuous-curvature smoothing of a waypoint path with cubic Bezier spirals
// (K. Yang and S. Sukkarieh, IEEE T-RO, 2010) and planar exact-pass loop
// trajectories (S. Hota and D. Ghose, JIRS, 2017, Sec. 3.3).

(function (root) {
  const C2 = 0.58;                            // g / h
  const C3 = (C2 + 4) / (7.2364 + 6);         // h / d
  const CD = (C2 + 4) ** 2 / (54 * C3);       // d * kappaMax * cos(beta)^2 / sin(beta)

  const unit = (x, y) => { const n = Math.hypot(x, y); return n > 1e-12 ? { x: x / n, y: y / n } : { x: 0, y: 0 }; };
  const move = (p, u, s) => ({ x: p.x + s * u.x, y: p.y + s * u.y });

  // Two Bezier spirals that round the corner at w2. The path follows B from
  // B[0] to B[3] and then E from E[3] to E[0].
  function corner(w1, w2, w3, kappaMax, d) {
    const u1 = unit(w1.x - w2.x, w1.y - w2.y), u2 = unit(w3.x - w2.x, w3.y - w2.y);
    const dot = Math.max(-1, Math.min(1, -(u1.x * u2.x + u1.y * u2.y)));
    const beta = Math.min(Math.acos(dot) / 2, Math.PI / 2 - 1e-4);
    const need = CD * Math.sin(beta) / (kappaMax * Math.cos(beta) ** 2);
    if (d === undefined) d = need;
    if (beta < 1e-6 || d <= 0) return { beta, need: 0, d: 0, kappa: 0, B: null, E: null };
    const h = C3 * d, g = C2 * h, k = 6 * h * Math.cos(beta) / (C2 + 4);
    const B0 = move(w2, u1, d), B1 = move(B0, u1, -g), B2 = move(B1, u1, -h);
    const E0 = move(w2, u2, d), E1 = move(E0, u2, -g), E2 = move(E1, u2, -h);
    const v = unit(E2.x - B2.x, E2.y - B2.y);
    return { beta, need, d, kappa: kappaMax * need / d, B: [B0, B1, B2, move(B2, v, k)], E: [E0, E1, E2, move(E2, v, -k)] };
  }

  // Corners at points[1..n-2]. When two corners need more than the segment
  // between them, both are shortened in proportion.
  function smooth(points, kappaMax) {
    const n = points.length;
    const need = points.map((p, i) => (i && i < n - 1 ? corner(points[i - 1], p, points[i + 1], kappaMax).need : 0));
    const scale = points.map(() => 1);
    for (let i = 0; i < n - 1; i++) {
      const total = need[i] + need[i + 1];
      const length = Math.hypot(points[i + 1].x - points[i].x, points[i + 1].y - points[i].y);
      if (total > length) for (const j of [i, i + 1]) scale[j] = Math.min(scale[j], length / total);
    }
    return points.slice(1, -1).map((p, i) => corner(points[i], p, points[i + 2], kappaMax, need[i + 1] * scale[i + 1]));
  }

  function bezier(P, t) {
    const s = 1 - t;
    const f = (c) => ({
      p: s ** 3 * P[0][c] + 3 * s * s * t * P[1][c] + 3 * s * t * t * P[2][c] + t ** 3 * P[3][c],
      v: 3 * (s * s * (P[1][c] - P[0][c]) + 2 * s * t * (P[2][c] - P[1][c]) + t * t * (P[3][c] - P[2][c])),
      a: 6 * (s * (P[2][c] - 2 * P[1][c] + P[0][c]) + t * (P[3][c] - 2 * P[2][c] + P[1][c])),
    });
    const x = f('x'), y = f('y'), speed = Math.hypot(x.v, y.v);
    return { x: x.p, y: y.p, kappa: speed > 1e-9 ? (x.v * y.a - y.v * x.a) / speed ** 3 : 0 };
  }

  // Samples {s, x, y, kappa, corner} along the smoothed path.
  function sample(points, corners, n = 50) {
    const out = [{ s: 0, x: points[0].x, y: points[0].y, kappa: 0, corner: -1 }];
    const add = (p, kappa, index) => {
      const q = out[out.length - 1];
      out.push({ s: q.s + Math.hypot(p.x - q.x, p.y - q.y), x: p.x, y: p.y, kappa, corner: index });
    };
    corners.forEach((c, index) => {
      if (!c.B) return;
      for (const [P, reverse] of [[c.B, false], [c.E, true]]) {
        for (let j = 0; j <= n; j++) {
          const b = bezier(P, reverse ? 1 - j / n : j / n);
          add(b, reverse ? -b.kappa : b.kappa, index);
        }
      }
    });
    add(points[points.length - 1], 0, -1);
    return out;
  }

  // Planar exact-pass loop trajectory at interior waypoint w2 (Hota and Ghose,
  // 2017, Sec. 3.3, horizontal plane theta = 0 so r_t = r_h = 1 / kappaMax).
  // The path arrives at w2 along e1, executes three tangent arcs of radius r
  // (LRL for a left turn, RLR for a right turn), and returns to w2 along e2.
  function loopCorner(w1, w2, w3, kappaMax) {
    const r = kappaMax > 0 ? 1 / kappaMax : 0;
    const L1 = Math.hypot(w2.x - w1.x, w2.y - w1.y);
    const L2 = Math.hypot(w3.x - w2.x, w3.y - w2.y);
    if (L1 <= 1e-12 || L2 <= 1e-12 || r <= 0) {
      return { active: false, degenerate: true, waypoint: w2, turnAngle: 0, beta: 0, xi: 0, sigma: 0, r, theta1: 0, theta2: 0, theta3: 0, length: 0, arcs: [] };
    }
    const e1 = { x: (w2.x - w1.x) / L1, y: (w2.y - w1.y) / L1 };
    const e2 = { x: (w3.x - w2.x) / L2, y: (w3.y - w2.y) / L2 };
    const dot = Math.max(-1, Math.min(1, e1.x * e2.x + e1.y * e2.y));
    const cross = e1.x * e2.y - e1.y * e2.x;
    const turnAngle = Math.atan2(Math.abs(cross), dot);
    if (turnAngle < 1e-10) {
      return { active: false, degenerate: false, waypoint: w2, turnAngle, beta: turnAngle / 2, xi: 0, sigma: 0, r, theta1: 0, theta2: 0, theta3: 0, e1, e2, length: 0, arcs: [] };
    }
    const sigma = cross < -1e-12 ? -1 : 1;
    const beta = turnAngle / 2;
    const xi = Math.asin(0.5 * Math.sin(beta));
    const theta1 = beta - xi;
    const theta3 = theta1;
    const theta2 = 2 * Math.PI - 2 * xi;

    const perp = (v, s) => ({ x: -s * v.y, y: s * v.x });
    const y1 = perp(e1, sigma);
    const O1 = { x: w2.x + r * y1.x, y: w2.y + r * y1.y };
    const P1 = {
      x: O1.x + r * (e1.x * Math.sin(theta1) - y1.x * Math.cos(theta1)),
      y: O1.y + r * (e1.y * Math.sin(theta1) - y1.y * Math.cos(theta1)),
    };
    const e12 = {
      x: e1.x * Math.cos(theta1) + y1.x * Math.sin(theta1),
      y: e1.y * Math.cos(theta1) + y1.y * Math.sin(theta1),
    };

    const y3 = perp(e2, sigma);
    const O3 = { x: w2.x + r * y3.x, y: w2.y + r * y3.y };
    const P2 = {
      x: O3.x - r * (e2.x * Math.sin(theta3) + y3.x * Math.cos(theta3)),
      y: O3.y - r * (e2.y * Math.sin(theta3) + y3.y * Math.cos(theta3)),
    };
    const e23 = {
      x: e2.x * Math.cos(theta3) - y3.x * Math.sin(theta3),
      y: e2.y * Math.cos(theta3) - y3.y * Math.sin(theta3),
    };

    const y12 = perp(e12, -sigma);
    const O2 = { x: P1.x + r * y12.x, y: P1.y + r * y12.y };
    const y3Start = perp(e23, sigma);

    const arcs = [
      { center: O1, start: w2, end: P1, tangent: e1, normal: y1, radius: r, angle: theta1, dir: sigma, kappa: sigma * kappaMax, length: r * theta1 },
      { center: O2, start: P1, end: P2, tangent: e12, normal: y12, radius: r, angle: theta2, dir: -sigma, kappa: -sigma * kappaMax, length: r * theta2 },
      { center: O3, start: P2, end: w2, tangent: e23, normal: y3Start, radius: r, angle: theta3, dir: sigma, kappa: sigma * kappaMax, length: r * theta3 },
    ];
    return {
      active: true, degenerate: false, waypoint: w2, turnAngle, beta, xi, sigma, r,
      theta1, theta2, theta3, O1, O2, O3, P1, P2, e1, e2, e12, e23,
      length: r * (theta1 + theta2 + theta3), arcs,
    };
  }

  // Exact-pass loop trajectory through all waypoints points[0..n-1].
  function loops(points, kappaMax) {
    const clean = [];
    let hasDegenerate = false;
    for (const p of points) {
      const prev = clean[clean.length - 1];
      if (!prev || Math.hypot(p.x - prev.x, p.y - prev.y) > 1e-12) clean.push(p);
      else hasDegenerate = true;
    }
    const n = clean.length;
    const corners = [];
    const segments = [];
    let s = 0, polylineLength = 0, loopLength = 0;

    for (let i = 0; i < n - 1; i++) {
      const a = clean[i], b = clean[i + 1];
      const len = Math.hypot(b.x - a.x, b.y - a.y);
      const tangent = { x: (b.x - a.x) / len, y: (b.y - a.y) / len };
      segments.push({ type: 'line', from: a, to: b, tangent, length: len, kappa: 0, corner: -1, s0: s, s1: s + len });
      s += len;
      polylineLength += len;
      if (i < n - 2) {
        const lc = loopCorner(clean[i], clean[i + 1], clean[i + 2], kappaMax);
        corners.push(lc);
        if (lc.degenerate) hasDegenerate = true;
        if (lc.active) {
          lc.arcs.forEach((arc, arcIndex) => {
            segments.push({ type: 'arc', corner: i, arcIndex, ...arc, s0: s, s1: s + arc.length });
            s += arc.length;
            loopLength += arc.length;
          });
        }
      }
    }
    const peakKappa = corners.some((c) => c.active) ? kappaMax : 0;
    return { points, kappaMax, corners, segments, length: s, polylineLength, loopLength, peakKappa, hasDegenerate };
  }

  function evalLoopSegment(seg, u) {
    if (seg.type === 'line') {
      const frac = seg.length > 0 ? u / seg.length : 0;
      return {
        x: seg.from.x + frac * (seg.to.x - seg.from.x),
        y: seg.from.y + frac * (seg.to.y - seg.from.y),
        tx: seg.tangent.x, ty: seg.tangent.y, kappa: 0,
      };
    }
    const t = u / seg.radius;
    const ct = Math.cos(t), st = Math.sin(t);
    return {
      x: seg.center.x + seg.radius * (seg.tangent.x * st - seg.normal.x * ct),
      y: seg.center.y + seg.radius * (seg.tangent.y * st - seg.normal.y * ct),
      tx: seg.tangent.x * ct + seg.normal.x * st,
      ty: seg.tangent.y * ct + seg.normal.y * st,
      kappa: seg.kappa,
    };
  }

  function evalLoopPath(loopData, sQuery) {
    const segs = loopData.segments;
    if (!segs.length) {
      const p = loopData.points[0] || { x: 0, y: 0 };
      return { s: 0, x: p.x, y: p.y, tx: 1, ty: 0, kappa: 0, segmentIndex: -1 };
    }
    const s = Math.max(0, Math.min(loopData.length, sQuery));
    let lo = 0, hi = segs.length - 1;
    while (lo < hi) {
      const mid = (lo + hi) >> 1;
      if (segs[mid].s1 < s) lo = mid + 1; else hi = mid;
    }
    const seg = segs[lo];
    const st = evalLoopSegment(seg, Math.max(0, Math.min(seg.length, s - seg.s0)));
    return { s, ...st, segmentIndex: lo };
  }

  // Samples {s, x, y, kappa, corner} with exact arc length and crisp curvature jumps.
  function sampleLoops(loopData, ptsPerRad = 24) {
    const out = [];
    for (const seg of loopData.segments) {
      if (seg.type === 'line') {
        out.push({ s: seg.s0, x: seg.from.x, y: seg.from.y, kappa: 0, corner: -1 });
        out.push({ s: seg.s1, x: seg.to.x, y: seg.to.y, kappa: 0, corner: -1 });
      } else {
        const m = Math.max(8, Math.ceil(seg.angle * ptsPerRad));
        for (let j = 0; j <= m; j++) {
          const u = seg.length * j / m;
          const st = evalLoopSegment(seg, u);
          out.push({ s: seg.s0 + u, x: st.x, y: st.y, kappa: seg.kappa, corner: seg.corner });
        }
      }
    }
    if (!out.length && loopData.points.length) {
      const p = loopData.points[0];
      out.push({ s: 0, x: p.x, y: p.y, kappa: 0, corner: -1 });
    }
    return out;
  }

  const api = { C2, C3, CD, corner, smooth, bezier, sample, loopCorner, loops, evalLoopPath, sampleLoops };
  if (typeof module !== 'undefined') module.exports = api;
  else root.PathSmoothing = api;
})(this);
