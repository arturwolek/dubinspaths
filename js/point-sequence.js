// Bounds on the shortest Dubins path through an ordered sequence of points with
// free headings. No DOM access. Needs dubins-core.js, free-heading.js,
// dubins-interval.js, and path-to-circle.js.
//
// Problem and lower bound: S. G. Manyam, S. Rathinam, D. Casbeer, and
// E. Garcia, "Tightly bounding the shortest Dubins paths through a sequence of
// points," J. Intelligent & Robotic Systems, 2017. Written for dubinspaths.com.

const PointSequence = (() => {
  const TAU = 2 * Math.PI;

  // Shortest Dubins path between two configurations: {word, length, tpq}.
  function leg(p, q, a, b, r) {
    const all = PathToCircle.words({ x: p.x, y: p.y, th: a }, { x: q.x, y: q.y, th: b }, r);
    let best = null;
    for (const word in all) if (!best || all[word].length < best.length) best = { word, ...all[word] };
    return best;
  }

  // Dynamic program. costs[i][a][b] is the cost of leg i from choice a to b.
  function chain(costs, n) {
    let total = new Array(n).fill(0);
    const back = [];
    for (const cost of costs) {
      const next = new Array(n).fill(Infinity), choice = new Array(n).fill(0);
      for (let b = 0; b < n; b++) {
        for (let a = 0; a < n; a++) {
          const v = total[a] + cost[a][b];
          if (v < next[b]) { next[b] = v; choice[b] = a; }
        }
      }
      total = next;
      back.push(choice);
    }
    let last = 0;
    for (let b = 1; b < n; b++) if (total[b] < total[last]) last = b;
    const path = [last];
    for (let i = back.length - 1; i >= 0; i--) path.unshift(back[i][path[0]]);
    return { value: total[last], path };
  }

  // Two-point Dubins interval problem (Theorem 1). DubinsInterval lists every
  // candidate type of the theorem except the pair of equal arcs longer than a
  // half turn with both headings free, which is added here.
  function interval(p, q, first, second, r) {
    let best = DubinsInterval.candidates(p, q, first, second, r)[0];
    const dx = q.x - p.x, dy = q.y - p.y, l = Math.hypot(dx, dy);
    if (l > 1e-12 && l <= 4 * r) {
      const turn = TAU - 2 * Math.asin(l / (4 * r)), line = Math.atan2(dy, dx);
      const length = 2 * r * turn;
      if (!best || length < best.length) {
        for (const [d, first1, second1] of [[1, 'L', 'R'], [-1, 'R', 'L']]) {
          const th = line - d * turn / 2;
          if (DubinsInterval.inside(th, first) && DubinsInterval.inside(th, second)) {
            best = { word: first1 + second1, length, segments: [[first1, r * turn], [second1, r * turn]],
              startHeading: FreeHeading.mod(th), goalHeading: FreeHeading.mod(th) };
          }
        }
      }
    }
    return best;
  }

  const cell = (a, k) => ({ lo: a * TAU / k, width: TAU / k });
  const fixed = (th) => ({ lo: th, width: 0 });
  const ALL = { lo: 0, width: TAU };

  // Lower bound of Algorithm 1 (Relax-2-point): every point is relaxed.
  function lowerBound(points, r, k) {
    const solve = (i, a, b) => interval(points[i], points[i + 1], cell(a, k), cell(b, k), r);
    const costs = points.slice(1).map((_, i) => Array.from({ length: k }, (_, a) =>
      Array.from({ length: k }, (_, b) => solve(i, a, b).length)));
    const { value, path } = chain(costs, k);
    return { value, cells: path, legs: points.slice(1).map((_, i) => solve(i, path[i], path[i + 1])) };
  }

  // Headings psi at q at which the leg lengths can jump: a turning circle at q
  // passes through a neighbouring point, or its centre is 2r or 4r from the
  // centre of a turning circle at a neighbour whose heading is an interval end.
  function jumpHeadings(q, x, ends, r) {
    const out = [];
    const add = (cx, cy, d) => {
      for (const side of [1, -1]) {
        // |q + side r (-sin psi, cos psi) - (cx, cy)| = d
        const dx = q.x - cx, dy = q.y - cy;
        const A = 2 * side * r * dy, B = -2 * side * r * dx, C = d * d - r * r - dx * dx - dy * dy;
        const R = Math.hypot(A, B);
        if (R < 1e-12 || Math.abs(C) > R) continue;
        const base = Math.atan2(B, A), off = Math.acos(C / R);
        for (const t of [base + off, base - off]) {
          for (const e of [-1e-7, 0, 1e-7]) out.push(FreeHeading.mod(t + e));
        }
      }
    };
    add(x.x, x.y, r);
    for (const th of ends) {
      for (const side of [1, -1]) {
        const cx = x.x - side * r * Math.sin(th), cy = x.y + side * r * Math.cos(th);
        add(cx, cy, 2 * r);
        add(cx, cy, 4 * r);
      }
    }
    return out;
  }

  // Three-point Dubins interval problem (Section 4): from p through q to s,
  // headings at p and s in the given intervals, heading psi at q free. The
  // minimum over psi is found from samples (the paper's discretisation), here
  // augmented with the headings at which the lengths can jump, and refined by
  // golden-section search between samples. Returns a table with the sampled
  // minima and a function that refines one entry.
  function threeSampled(p, q, s, firsts, seconds, r, samples) {
    const ends = (ivs) => [...new Set(ivs.flatMap((iv) => [iv.lo, iv.lo + iv.width])
      .map((v) => FreeHeading.mod(v).toFixed(12)))].map(Number);
    const psis = Array.from({ length: samples }, (_, j) => j * TAU / samples);
    psis.push(FreeHeading.mod(Math.atan2(q.y - p.y, q.x - p.x)), FreeHeading.mod(Math.atan2(s.y - q.y, s.x - q.x)));
    for (const iv of firsts) psis.push(FreeHeading.mod(interval(p, q, iv, ALL, r).goalHeading));
    for (const iv of seconds) psis.push(FreeHeading.mod(interval(q, s, ALL, iv, r).startHeading));
    psis.push(...jumpHeadings(q, p, ends(firsts), r), ...jumpHeadings(q, s, ends(seconds), r));
    psis.sort((x, y) => x - y);
    const into = firsts.map((iv) => psis.map((t) => interval(p, q, iv, fixed(t), r).length));
    const out = seconds.map((iv) => psis.map((t) => interval(q, s, fixed(t), iv, r).length));
    const M = psis.length;
    const table = firsts.map((_, a) => seconds.map((_, c) => {
      let value = Infinity, psi = 0;
      for (let j = 0; j < M; j++) {
        const v = into[a][j] + out[c][j];
        if (v < value) { value = v; psi = psis[j]; }
      }
      return { value, psi, refined: false };
    }));
    function refineEntry(a, c) {
      const e = table[a][c];
      if (e.refined) return 0;
      e.refined = true;
      const h = (t) => interval(p, q, firsts[a], fixed(t), r).length + interval(q, s, fixed(t), seconds[c], r).length;
      const v = psis.map((_, j) => into[a][j] + out[c][j]);
      const near = e.value + 0.1 * r, before0 = e.value;
      for (let j = 0; j < M; j++) {
        const before = (j + M - 1) % M, after = (j + 1) % M;
        if (v[j] > near || v[j] > v[before] || v[j] > v[after]) continue;
        const lo = psis[before] - (j === 0 ? TAU : 0), hi = psis[after] + (j === M - 1 ? TAU : 0);
        for (const [x0, x1] of [[lo, psis[j]], [psis[j], hi]]) {
          if (x1 - x0 < 1e-6) continue;
          const [x, fx] = PathToCircle.golden(h, x0, x1);
          if (fx < e.value) { e.value = fx; e.psi = x; }
        }
      }
      return before0 - e.value;
    }
    return { table, refineEntry };
  }

  function threePoint(p, q, s, firsts, seconds, r, samples) {
    const t = threeSampled(p, q, s, firsts, seconds, r, samples);
    firsts.forEach((_, a) => seconds.forEach((_, c) => t.refineEntry(a, c)));
    return t.table;
  }

  // Lower bound of Algorithm 2 (Relax-3-point): points 1, 3, 5, ... are relaxed
  // and the paths between them pass through the other points with continuous
  // heading. With an even number of points the last leg ends with free heading.
  // Only the entries that lie on a sequence within 0.02 r of the best one are
  // refined beyond the samples; the loop repeats until none is left.
  function lowerBound3(points, r, k, samples = 180) {
    const n = points.length, cells = Array.from({ length: k }, (_, a) => cell(a, k));
    const triples = [];
    for (let i = 0; i + 2 < n; i += 2) {
      triples.push(threeSampled(points[i], points[i + 1], points[i + 2], cells, cells, r, samples));
    }
    const even = n % 2 === 0;
    // The last, single leg when n is even: its cost does not depend on the second index.
    const tail = even ? cells.map((iv) => interval(points[n - 2], points[n - 1], iv, ALL, r).length) : null;
    const costs = () => {
      const all = triples.map((t) => t.table.map((row) => row.map((e) => e.value)));
      if (even) all.push(tail.map((v) => new Array(k).fill(v)));
      return all;
    };
    let value, path;
    for (let pass = 0; pass < 20; pass++) {
      const c = costs();
      ({ value, path } = chain(c, k));
      const fwd = [new Array(k).fill(0)], bwd = new Array(c.length + 1);
      for (let i = 0; i < c.length; i++) {
        fwd.push(cells.map((_, b) => Math.min(...cells.map((__, a) => fwd[i][a] + c[i][a][b]))));
      }
      bwd[c.length] = new Array(k).fill(0);
      for (let i = c.length - 1; i >= 0; i--) {
        bwd[i] = cells.map((_, a) => Math.min(...cells.map((__, b) => c[i][a][b] + bwd[i + 1][b])));
      }
      let changed = false;
      triples.forEach((t, i) => {
        for (let a = 0; a < k; a++) {
          for (let b = 0; b < k; b++) {
            if (!t.table[a][b].refined && fwd[i][a] + c[i][a][b] + bwd[i + 1][b] <= value + 0.02 * r) {
              t.refineEntry(a, b);
              changed = true;
            }
          }
        }
      });
      if (!changed) break;
    }
    const legs = [];
    triples.forEach((t, j) => {
      const i = 2 * j, a = path[j], c = path[j + 1], psi = t.table[a][c].psi;
      legs.push(interval(points[i], points[i + 1], cells[a], fixed(psi), r));
      legs.push(interval(points[i + 1], points[i + 2], fixed(psi), cells[c], r));
    });
    if (even) legs.push(interval(points[n - 2], points[n - 1], cells[path[triples.length]], ALL, r));
    return { value, cells: path, legs };
  }

  const pathLength = (points, headings, r) => points.slice(1)
    .reduce((sum, q, i) => sum + leg(points[i], q, headings[i], headings[i + 1], r).length, 0);

  // Improve one heading at a time.
  function refine(points, start, r, sweeps = 20) {
    const headings = start.slice(), n = points.length;
    for (let sweep = 0; sweep < sweeps; sweep++) {
      let gain = 0;
      for (let i = 0; i < n; i++) {
        const f = (th) => (i > 0 ? leg(points[i - 1], points[i], headings[i - 1], th, r).length : 0)
          + (i < n - 1 ? leg(points[i], points[i + 1], th, headings[i + 1], r).length : 0);
        const old = f(headings[i]);
        let bestX = headings[i], bestF = old;
        for (const half of [Math.PI / 16, Math.PI / 256]) {
          const step = half / 4, center = bestX;
          for (let j = -4; j <= 4; j++) {
            const [x, v] = PathToCircle.golden(f, center + (j - 1) * step, center + (j + 1) * step);
            if (v < bestF) { bestX = x; bestF = v; }
          }
        }
        headings[i] = bestX;
        gain += old - bestF;
      }
      if (gain < 1e-9) break;
    }
    return headings;
  }

  // Upper bound of Section 6: dynamic program over k = 128 sampled headings per
  // point (discrete), then refined one heading at a time (not in the paper).
  // Returns {value, headings, discrete}. extra holds further starting headings.
  function upperBound(points, r, k = 128, extra = []) {
    const samples = Array.from({ length: k }, (_, a) => a * TAU / k);
    const costs = points.slice(1).map((q, i) => samples.map((a) => samples.map((b) => leg(points[i], q, a, b, r).length)));
    const dp = chain(costs, k);
    const seeds = [dp.path.map((a) => samples[a]), ...extra];
    let best = null;
    for (const seed of seeds) {
      const headings = refine(points, seed, r), value = pathLength(points, headings, r);
      if (!best || value < best.value) best = { value, headings };
    }
    return { ...best, discrete: dp.value };
  }

  function bounds(points, r, k, samples = 180, heads = 128) {
    const two = lowerBound(points, r, k);
    const lower = lowerBound3(points, r, k, samples);
    const seeds = [two.legs.map((c) => c.startHeading).concat(two.legs[two.legs.length - 1].goalHeading),
      lower.legs.map((c) => c.startHeading).concat(lower.legs[lower.legs.length - 1].goalHeading)];
    return { two, lower, upper: upperBound(points, r, heads, seeds) };
  }

  return { leg, chain, interval, lowerBound, threePoint, lowerBound3, pathLength, refine, upperBound, bounds };
})();
