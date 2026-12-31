// Shortest Dubins path ending with a point of interest inside a range interval
// and a camera field of view. No DOM access. Requires dubins-core.js.

const RangeFov = (() => {
  const TAU = 2 * Math.PI;
  const SIGN = { L: 1, S: 0, R: -1 };

  function move(p, letter, length, r) {
    const s = SIGN[letter];
    if (!s) return { x: p.x + length * Math.cos(p.th), y: p.y + length * Math.sin(p.th), th: p.th };
    const th = p.th + s * length / r;
    return { x: p.x + s * r * (Math.sin(th) - Math.sin(p.th)), y: p.y - s * r * (Math.cos(th) - Math.cos(p.th)), th };
  }

  // c: {dmin, dmax, fov, mount}, angles in radians.
  function feasible(q, goal, c) {
    const dx = goal.x - q.x, dy = goal.y - q.y, d = Math.hypot(dx, dy);
    if (d < c.dmin - 1e-9 || d > c.dmax + 1e-9) return false;
    if (d <= 1e-9) return true;
    const off = Math.atan2(dy, dx) - q.th - c.mount;
    return Math.abs(Math.atan2(Math.sin(off), Math.cos(off))) <= c.fov / 2 + 1e-9;
  }

  // Paths of at most two segments.
  function twoSegments(p0, goal, r, c, step = 0.02) {
    const straight = Math.hypot(goal.x - p0.x, goal.y - p0.y) + c.dmax + 4 * r;
    const longest = { L: TAU * r, R: TAU * r, S: straight };
    let best = { length: Infinity };
    function tryFirst(word, a) {
      if (a >= best.length) return;
      const mid = move(p0, word[0], a, r), top = Math.min(longest[word[1]], best.length - a);
      let hi = -1;
      for (let i = 0; i * step <= top + step; i++) {
        if (feasible(move(mid, word[1], i * step, r), goal, c)) { hi = i * step; break; }
      }
      if (hi < 0) return;
      let lo = Math.max(hi - step, 0);
      for (let n = 0; n < 30; n++) {
        const m = (lo + hi) / 2;
        if (feasible(move(mid, word[1], m, r), goal, c)) hi = m; else lo = m;
      }
      if (a + hi < best.length) best = { length: a + hi, word, a, b: hi };
    }
    for (const word of ['LS', 'RS', 'SL', 'SR', 'LR', 'RL']) {
      for (let i = 0; i * step <= longest[word[0]] + step; i++) tryFirst(word, i * step);
    }
    if (!best.word) return best;
    for (const half of [step, step / 20]) {
      const { word, a } = best;
      for (let i = -20; i <= 20; i++) tryFirst(word, Math.max(a + i * half / 20, 0));
    }
    best.end = move(move(p0, best.word[0], best.a, r), best.word[1], best.b, r);
    return best;
  }

  // Dubins paths to sampled final poses z = [range, bearing, offset].
  function poseSearch(p0, goal, r, c, seeds = 40) {
    const low = [c.dmin, -Infinity, -c.fov / 2], high = [c.dmax, Infinity, c.fov / 2];
    const pose = (z) => ({ x: goal.x + z[0] * Math.cos(z[1]), y: goal.y + z[0] * Math.sin(z[1]), th: z[1] + Math.PI - c.mount + z[2] });
    const cost = (z) => DubinsCore.shortestPath(p0, pose(z), r).length;
    const grid = [];
    for (let i = 0; i < 7; i++) for (let j = 0; j < 96; j++) for (let m = 0; m < 7; m++) {
      const z = [c.dmin + (c.dmax - c.dmin) * i / 6, TAU * j / 96, c.fov * (m / 6 - 0.5)];
      grid.push({ value: cost(z), z });
    }
    grid.sort((a, b) => a.value - b.value);
    const moves = [];
    for (let i = -1; i <= 1; i++) for (let j = -1; j <= 1; j++) for (let m = -1; m <= 1; m++) if (i || j || m) moves.push([i, j, m]);
    let best = grid[0];
    for (let { value, z } of grid.slice(0, seeds)) {
      const h = [(c.dmax - c.dmin) / 6, TAU / 96, c.fov / 6];
      for (let n = 0; n < 200 && Math.max(...h) >= 1e-6; n++) {
        let next = null;
        for (const m of moves) {
          const trial = z.map((q, i) => Math.min(Math.max(q + m[i] * h[i], low[i]), high[i]));
          const v = cost(trial);
          if (!next || v < next.value) next = { value: v, z: trial };
        }
        if (next.value < value - 1e-10) ({ value, z } = next);
        else h.forEach((q, i) => { h[i] = q / 2; });
      }
      if (value < best.value) best = { value, z };
    }
    const end = pose(best.z), found = DubinsCore.shortestPath(p0, end, r);
    return { length: found.length, path: found.word, tpq: found.tpq, end };
  }

  // Candidate paths of Theorem 1 of Manyam, Casbeer, Von Moll, and Weintraub
  // (IEEE L-CSS, 2025) for a sensor that looks along the heading and has no
  // minimum range: C, CS, CC on the range limit, and CC inside the range limit
  // with the radius to the inflection point perpendicular to the radius to the
  // end point. Each is computed in closed form, checked, and the shortest is
  // returned (null if none). Two further families derived for this page are
  // also evaluated (see the comments below). c: {dmax, fov}.
  function paperPath(p0, goal, r, c) {
    const half = c.fov / 2, mod = (a) => { const b = ((a % TAU) + TAU) % TAU; return b > TAU - 1e-9 ? 0 : b; };
    const range = { dmin: 0, dmax: c.dmax, fov: c.fov, mount: 0 };
    let best = null;
    // a, b: turn angles of the first and last turns; line: straight length.
    const keep = (word, a, b, line) => {
      const length = r * (a + b) + line;
      if (best && length >= best.length) return;
      const path = (word + 'SS').slice(0, 3);
      const tpq = word.length === 3 ? [a, line / r, b] : [a, word[1] === 'S' ? line / r : (word[1] ? b : 0), 0];
      let end = p0;
      for (let i = 0; i < 3; i++) end = move(end, path[i], r * tpq[i], r);
      if (feasible(end, goal, range)) best = { length, path, tpq, end };
    };
    if (feasible(p0, goal, range)) return { length: 0, path: 'SSS', tpq: [0, 0, 0], end: p0 };

    for (const s of [1, -1]) {
      const name = s > 0 ? 'L' : 'R';
      // Turn center relative to the target.
      const cx = p0.x - goal.x - s * r * Math.sin(p0.th), cy = p0.y - goal.y + s * r * Math.cos(p0.th);
      const h = Math.hypot(cx, cy), beta = Math.atan2(cy, cx);
      const arc = (th) => mod(s * (th - p0.th));
      // C: first point of the turn at a limit of the field of view or of the range.
      for (const e of [half, -half]) {
        const x = -s * r * Math.cos(e) / h;
        if (Math.abs(x) <= 1) for (const phi of [beta + Math.asin(x), beta + Math.PI - Math.asin(x)]) keep(name, arc(phi - e), 0, 0);
      }
      const q = (c.dmax * c.dmax - h * h - r * r) / (2 * h * r);
      if (Math.abs(q) <= 1) {
        for (const g of [1, -1]) {
          const radial = beta + g * Math.acos(q);
          keep(name, arc(radial + s * Math.PI / 2), 0, 0);
        }
      }
      // CS: the straight segment points at the target and ends at the range limit.
      if (h >= r) {
        const t = Math.sqrt(h * h - r * r);
        if (t >= c.dmax) keep(name + 'S', arc(beta + Math.PI + Math.atan2(s * r, t)), 0, t - c.dmax);
      }
      // CSC inside the range limit (derived for this page): the straight segment
      // lies on a line through the target, perpendicular to the end point.
      if (Math.abs(s * r / h) <= 1) {
        for (const psi of [beta - Math.asin(s * r / h), beta - Math.PI + Math.asin(s * r / h)]) {
          const first = arc(psi), along = cx * Math.cos(psi) + cy * Math.sin(psi);
          for (const s3 of [1, -1]) {
            for (const e of [half, -half]) {
              for (const q2 of [1, -1]) {
                // End point q2 * d * (-sin psi, cos psi), seen at the angle e.
                const th = psi - q2 * Math.PI / 2 - e, junction = -s3 * r * Math.sin(th - psi), line = junction - along;
                const d = q2 * s3 * r * (1 - Math.cos(th - psi));
                if (line < -1e-9 || d < -1e-9 || d > c.dmax + 1e-9) continue;
                keep(name + 'S' + (s3 > 0 ? 'L' : 'R'), first, mod(s3 * (th - psi)), Math.max(0, line));
              }
            }
          }
        }
      }
      // CC: the second turn center is at distance g from the target.
      const s2 = -s, other = s2 > 0 ? 'L' : 'R';
      // CC ending on the range limit with any heading in view (derived for this
      // page): the target, the inflection point, and the end point are collinear.
      for (const k of [c.dmax, -c.dmax]) {
        const disc = k * k - 8 * (r * r - h * h);
        if (disc < 0) continue;
        for (const sign of [1, -1]) {
          const t = (k + sign * Math.sqrt(disc)) / 4, m2 = r * r - (t - k) ** 2 / 4;
          if (m2 < -1e-9) continue;
          for (const side of [1, -1]) {
            const m = side * Math.sqrt(Math.max(0, m2)), n = beta - Math.atan2(-m, (3 * t - k) / 2);
            const nx = Math.cos(n), ny = Math.sin(n);
            const vx = (t + k) / 2 * nx - m * ny, vy = (t + k) / 2 * ny + m * nx;
            const inflection = Math.atan2(vy - cy, vx - cx);
            const th = Math.atan2(vy - k * ny, vx - k * nx) - s2 * Math.PI / 2;
            keep(name + other, mod(s * (inflection - (p0.th - s * Math.PI / 2))), mod(s2 * ((th - s2 * Math.PI / 2) - (inflection + Math.PI))), 0);
          }
        }
      }
      for (const e of [half, -half]) {
        // Ends with the second turn at the distance d, on the limit e of the view.
        const turns = (g, distances) => {
          const u = (4 * r * r - g * g + h * h) / (2 * h);
          let w = 4 * r * r - u * u;
          if (w < -1e-9) return;
          w = Math.sqrt(Math.max(0, w));
          for (const side of [1, -1]) {
            // Second center, relative to the target.
            const vx = cx + (-u * cx + side * w * cy) / h, vy = cy + (-u * cy - side * w * cx) / h;
            const inflection = Math.atan2(vy - cy, vx - cx);
            const first = mod(s * (inflection - (p0.th - s * Math.PI / 2)));
            for (const d of distances) {
              const th = Math.atan2(-vy, -vx) - Math.atan2(d * Math.sin(e) - s2 * r, d * Math.cos(e));
              const second = mod(s2 * ((th - s2 * Math.PI / 2) - (inflection + Math.PI)));
              keep(name + other, first, second, 0);
            }
          }
        };
        // End point on the range limit.
        turns(Math.sqrt(c.dmax * c.dmax + r * r - 2 * c.dmax * r * s2 * Math.sin(e)), [c.dmax]);
        // End point inside the range limit: Eq. (33) of the paper.
        const cos = Math.cos(e), disc = 16 * cos * cos - 12 * (cos * cos + 1 - (h / r) ** 2);
        if (disc < 0) continue;
        for (const sign of [1, -1]) {
          const eta = (4 * cos + sign * Math.sqrt(disc)) / 6;
          if (Math.abs(eta) > 1) continue;
          const root = Math.sqrt(1 - eta * eta);
          const distances = [1, -1].map((k) => r * (s2 * Math.sin(e) + k * root)).filter((d) => d >= 0 && d <= c.dmax + 1e-9);
          turns(r * Math.sqrt(cos * cos + 1 - eta * eta), distances);
        }
      }
    }
    return best;
  }

  const isPaperCase = (c) => c.dmin <= 1e-9 && Math.abs(Math.sin(c.mount / 2)) < 1e-9;

  // Returns {length, word, path, tpq, end}. path and tpq are for samplePath,
  // and word lists the segments of nonzero length.
  function solve(p0, goal, r, c) {
    if (feasible(p0, goal, c)) return { length: 0, word: '', path: 'SSS', tpq: [0, 0, 0], end: p0 };
    let out = isPaperCase(c) ? paperPath(p0, goal, r, c) : null;
    if (!out) {
      const short = twoSegments(p0, goal, r, c), full = poseSearch(p0, goal, r, c);
      out = short.length <= full.length + 1e-6
        ? { length: short.length, path: short.word + 'S', tpq: [short.a / r, short.b / r, 0], end: short.end }
        : full;
    }
    out.word = [...out.path].filter((_, i) => out.tpq[i] > 1e-4).join('');
    return out;
  }

  function wrap(a) { return Math.atan2(Math.sin(a), Math.cos(a)); }

  // Success set S_i of Hanson, Richardson, and Girard (2011). Target t must be
  // seen along its required direction t.psi (the bearing from the vehicle to
  // the target). For each sensor the set holds the positions at nr ranges along
  // that line and nh headings that keep the direction inside the sector:
  // theta = psi - mount + delta, |delta| <= fov / 2.
  function successSet(t, sensors, nr, nh) {
    const out = [];
    sensors.forEach((c, sensor) => {
      const ranges = c.dmax - c.dmin < 1e-9 ? [c.dmax]
        : Array.from({ length: nr }, (_, k) => c.dmax - (c.dmax - c.dmin) * k / (nr - 1));
      for (const d of ranges) {
        for (let l = 0; l < nh; l++) {
          const delta = c.fov * (l / (nh - 1) - 0.5);
          out.push({ x: t.x - d * Math.cos(t.psi), y: t.y - d * Math.sin(t.psi), th: t.psi - c.mount + delta, range: d, offset: -delta, sensor });
        }
      }
    });
    return out;
  }

  const same = (a, b) => Math.hypot(b.x - a.x, b.y - a.y) < 1e-9 && Math.abs(wrap(b.th - a.th)) < 1e-9;

  function dubins(a, b, r) {
    if (same(a, b)) return { length: 0, word: 'SSS', tpq: [0, 0, 0] };
    return DubinsCore.shortestPath(a, b, r);
  }

  // Shortest path from p0 through one state of each success set, in the given
  // order of the targets. Dynamic programming over the layers gives the same
  // minimum as the exhaustive search of the paper.
  function solveSequence(p0, targets, r, sensors, nr = 5, nh = 9) {
    let layer = [{ q: p0, cost: 0, from: null }];
    for (const t of targets) {
      layer = successSet(t, sensors, nr, nh).map((q) => {
        let cost = Infinity, from = null;
        for (const prev of layer) {
          if (prev.cost + Math.hypot(q.x - prev.q.x, q.y - prev.q.y) >= cost) continue;
          const v = prev.cost + dubins(prev.q, q, r).length;
          if (v < cost) { cost = v; from = prev; }
        }
        return { q, cost, from };
      });
    }
    let node = layer.reduce((a, b) => (b.cost < a.cost ? b : a));
    const length = node.cost, legs = [];
    for (let i = targets.length - 1; i >= 0; i--) {
      const start = node.from.q, end = node.q, found = dubins(start, end, r);
      const word = [...found.word].filter((_, k) => found.tpq[k] > 1e-4).join('');
      legs.unshift({ start, end, target: targets[i], length: found.length, path: found.word, tpq: found.tpq, word,
        range: end.range, bearingOffset: end.offset, sensor: end.sensor });
      node = node.from;
    }
    return { length, legs, word: legs.map((l) => l.word || '0').join('-') };
  }

  return { move, feasible, twoSegments, poseSearch, paperPath, solve, successSet, solveSequence };
})();
