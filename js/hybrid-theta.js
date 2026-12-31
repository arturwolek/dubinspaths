// Path search for a Dubins car with a limit on an integral along the path. No
// DOM access. Needs dubins-core.js.
//
// Problem and algorithm: S. G. Manyam, D. W. Casbeer, and C. Taylor, "Hybrid
// Theta*: Motion planning for Dubins vehicles with integral constraints," IEEE
// Robotics and Automation Letters, vol. 10, no. 2, pp. 1497-1504, 2025
// (Algorithms 1 and 2). Written for dubinspaths.com. The authors' code is at
// https://github.com/manyamgupta/HybridThetaStar

const HybridTheta = (() => {
  const TAU = 2 * Math.PI, HALF = 6, SNAP = 1e-7;
  // Differences below TOL are quadrature and rounding error.
  const TOL = 1e-6;
  const STEP = 0.5, CELL = 0.4, HEADINGS = 24, DS = 0.1, FOCAL = 1.1, LIMIT = 15000, ETA = 10;

  // Rate of exposure at (x, y). sources: [{x, y, sigma}].
  function rate(x, y, sources) {
    let q = 0;
    for (const s of sources) q += Math.exp(-((x - s.x) ** 2 + (y - s.y) ** 2) / (2 * s.sigma ** 2));
    return q;
  }

  // All Dubins paths from p to q, shortest first.
  function paths(p, q, r) {
    const dx = q.x - p.x, dy = q.y - p.y, base = Math.atan2(dy, dx);
    const raw = DubinsCore.candidates(DubinsCore.mod2pi(p.th - base), DubinsCore.mod2pi(q.th - base), Math.hypot(dx, dy) / r);
    return Object.keys(raw).map((word) => {
      // Arcs within SNAP of a full turn are set to zero.
      const tpq = raw[word].map((v, i) => (word[i] !== 'S' && v > TAU - SNAP ? 0 : v));
      return { word, tpq, length: (tpq[0] + tpq[1] + tpq[2]) * r };
    }).sort((a, b) => a.length - b.length);
  }

  // Integral of the rate along a path of three segments, by Simpson's rule on
  // intervals of length at most ds. Infinity if the path leaves the square.
  function exposure(p, path, r, sources, ds = DS) {
    let { x, y, th } = p, total = 0, prev = rate(x, y, sources);
    if (Math.abs(x) > HALF || Math.abs(y) > HALF) return Infinity;
    for (let i = 0; i < path.word.length; i++) {
      const length = path.tpq[i] * r;
      if (length <= 0) continue;
      const n = Math.max(1, Math.ceil(length / ds - 1e-6)), h = length / n;
      const s = path.word[i] === 'L' ? 1 : path.word[i] === 'R' ? -1 : 0;
      const x0 = x, y0 = y, th0 = th;
      const at = (d) => {
        if (s) {
          th = th0 + s * d / r;
          x = x0 + s * r * (Math.sin(th) - Math.sin(th0));
          y = y0 - s * r * (Math.cos(th) - Math.cos(th0));
        } else {
          x = x0 + d * Math.cos(th0);
          y = y0 + d * Math.sin(th0);
        }
        return Math.abs(x) > HALF || Math.abs(y) > HALF ? Infinity : rate(x, y, sources);
      };
      for (let j = 1; j <= n; j++) {
        const mid = at((j - 0.5) * h), next = at(j * h);
        total += h * (prev + 4 * mid + next) / 6;
        if (total === Infinity) return Infinity;
        prev = next;
      }
    }
    return total;
  }

  function advance(p, letter, r, step = STEP) {
    const s = letter === 'L' ? 1 : letter === 'R' ? -1 : 0;
    if (!s) return { x: p.x + step * Math.cos(p.th), y: p.y + step * Math.sin(p.th), th: p.th };
    const th = p.th + s * step / r;
    return { x: p.x + s * r * (Math.sin(th) - Math.sin(p.th)), y: p.y - s * r * (Math.cos(th) - Math.cos(p.th)), th };
  }

  // Values that differ only by rounding are treated as equal, and ties are
  // broken by the order in which labels were created.
  const round = (v) => Math.round(v * 1e7) / 1e7;
  const before = (a, b) => a.f < b.f || (a.f === b.f && a.seq < b.seq);

  // Binary heap ordered by f.
  function push(heap, node) {
    let i = heap.length;
    heap.push(node);
    while (i > 0) {
      const up = (i - 1) >> 1;
      if (!before(node, heap[up])) break;
      heap[i] = heap[up]; i = up;
    }
    heap[i] = node;
  }
  function removeAt(heap, i) {
    const out = heap[i], node = heap.pop();
    if (i === heap.length) return out;
    while (i > 0 && before(node, heap[(i - 1) >> 1])) { heap[i] = heap[(i - 1) >> 1]; i = (i - 1) >> 1; }
    for (;;) {
      let c = 2 * i + 1;
      if (c >= heap.length) break;
      if (c + 1 < heap.length && before(heap[c + 1], heap[c])) c++;
      if (!before(heap[c], node)) break;
      heap[i] = heap[c]; i = c;
    }
    heap[i] = node;
    return out;
  }

  // Focal selection: among labels with f at most FOCAL times the smallest f,
  // the one with the smallest exposure.
  function focal(heap) {
    while (heap.length && heap[0].dead) removeAt(heap, 0);
    if (!heap.length) return null;
    const bound = FOCAL * heap[0].f, stack = [0];
    let best = 0;
    while (stack.length) {
      const i = stack.pop();
      if (i >= heap.length || heap[i].f > bound) continue;
      const a = heap[i], b = heap[best];
      if (!a.dead && (round(a.e) < round(b.e) || (round(a.e) === round(b.e) && a.seq < b.seq))) best = i;
      stack.push(2 * i + 1, 2 * i + 2);
    }
    return removeAt(heap, best);
  }

  // End configuration of one segment of length d.
  function endOf(p, letter, d, r) { return advance(p, letter, r, d); }

  // Algorithm 2 (path smoothing): for skips of 3 to ETA segments, the segments
  // between two of their end configurations are replaced by the shortest Dubins
  // path when it is shorter and its exposure is no larger.
  function smooth(segments, r, sources, budget) {
    // One entry per arc or straight segment.
    let list = [];
    const split = (from, word, tpq) => {
      let p = from;
      const out = [];
      for (let i = 0; i < word.length; i++) {
        if (!(tpq[i] > 0)) continue;
        const piece = { from: p, word: word[i] + 'SS', tpq: [tpq[i], 0, 0] };
        piece.length = tpq[i] * r;
        piece.e = exposure(p, piece, r, sources);
        out.push(piece);
        p = endOf(p, word[i], piece.length, r);
      }
      return { pieces: out, end: p };
    };
    for (const s of segments) list.push(...split(s.from, s.word, s.tpq).pieces);
    const endPose = (i) => endOf(list[i].from, list[i].word[0], list[i].length, r);
    for (let pass = 0; pass < 3; pass++) {
      let changed = false;
      for (let eta = 3; eta <= ETA; eta++) {
        for (let i = 0; i + eta <= list.length; i++) {
          let length = 0, e = 0;
          for (let j = i; j < i + eta; j++) { length += list[j].length; e += list[j].e; }
          const direct = paths(list[i].from, endPose(i + eta - 1), r)[0];
          if (direct.length >= length - 1e-6) continue;
          if (!(exposure(list[i].from, direct, r, sources) <= e + TOL)) continue;
          list.splice(i, eta, ...split(list[i].from, direct.word, direct.tpq).pieces);
          changed = true;
        }
      }
      if (!changed) break;
    }
    let length = 0, e = 0;
    for (const s of list) { length += s.length; e += s.e; }
    return { segments: list.map(({ from, word, tpq }) => ({ from, word, tpq })), length, exposure: e };
  }

  // Algorithm 1. select is 'label' or 'focal'. opts overrides the discretization.
  // Returns {found, segments: [{from, word, tpq}], length, exposure, expanded}.
  function search(start, goal, r, sources, budget, select = 'label', opts = {}) {
    const { step = STEP, cell = CELL, headings = HEADINGS, limit = LIMIT } = opts;
    if (Math.abs(start.x) > HALF || Math.abs(start.y) > HALF || Math.abs(goal.x) > HALF || Math.abs(goal.y) > HALF) {
      return { found: false, segments: [], expanded: 0, exhausted: true };
    }
    const cells = new Map(), closed = new Map(), heap = [];
    let seq = 0;
    const key = (p) => Math.floor((p.x + HALF) / cell) + ',' + Math.floor((p.y + HALF) / cell) + ','
      + Math.floor(DubinsCore.mod2pi(p.th) / (TAU / headings));

    // A label is dominated if another open or already-expanded label in the same
    // cell has no larger length and no larger exposure (Pareto dominance, Def. 1).
    function insert(node) {
      const id = node.id;
      const doneList = closed.get(id);
      if (doneList && doneList.some((n) => n.g <= node.g + TOL && n.e <= node.e + TOL)) return;
      const labels = cells.get(id) || [];
      const less = (a, b) => a < b - TOL, same = (a, b) => Math.abs(a - b) <= TOL;
      if (labels.some((n) => (n.g <= node.g + TOL && n.e <= node.e + TOL) || (same(n.g, node.g) && same(n.e, node.e)))) return;
      const rest = labels.filter((n) => !(less(node.g, n.g) && less(node.e, n.e) && (n.dead = true)));
      rest.push(node);
      cells.set(id, rest);
      node.f = round(node.g + paths(node.pose, goal, r)[0].length);
      node.seq = seq++;
      push(heap, node);
    }

    insert({ id: key(start), pose: start, g: 0, e: 0, parent: null });
    let expanded = 0;
    while (heap.length && expanded < limit) {
      const node = select === 'focal' ? focal(heap) : removeAt(heap, 0);
      if (!node || node.dead) continue;
      expanded++;
      cells.set(node.id, cells.get(node.id).filter((n) => n !== node));
      const cList = closed.get(node.id);
      if (cList) cList.push({ g: node.g, e: node.e });
      else closed.set(node.id, [{ g: node.g, e: node.e }]);

      // Analytical expansion: the shortest Dubins path to the goal.
      const last = paths(node.pose, goal, r)[0];
      const rest = exposure(node.pose, last, r, sources);
      if (node.e + rest <= budget) {
        const segments = [{ from: node.pose, word: last.word, tpq: last.tpq }];
        for (let n = node; n.parent; n = n.parent) segments.unshift({ from: n.parent.pose, ...n.edge });
        const out = opts.noSmoothing ? { segments, length: node.g + last.length, exposure: node.e + rest }
          : smooth(segments, r, sources, budget);
        return { found: true, ...out, expanded };
      }

      for (const letter of 'LSR') {
        const pose = advance(node.pose, letter, r, step);
        const edge = { word: letter + 'SS', tpq: [step / r, 0, 0] };
        const e = node.e + exposure(node.pose, edge, r, sources);
        if (e === Infinity) continue;
        let child = { pose, g: node.g + step, e, parent: node, edge };
        // Theta* step: connect to the grandparent if the direct path is
        // feasible and adds no exposure.
        if (node.parent) {
          const short = paths(node.parent.pose, pose, r)[0];
          const eShort = node.parent.e + exposure(node.parent.pose, short, r, sources);
          if (eShort <= e + TOL) {
            child = { pose, g: node.parent.g + short.length, e: eShort, parent: node.parent, edge: { word: short.word, tpq: short.tpq } };
          }
        }
        child.id = key(pose);
        if (child.e <= budget) insert(child);
      }
    }
    return { found: false, segments: [], expanded, exhausted: !heap.length };
  }

  return { STEP, CELL, HEADINGS, FOCAL, LIMIT, ETA, rate, paths, exposure, advance, smooth, search };
})();
