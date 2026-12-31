// Shortest path of bounded curvature among disjoint disks whose radius equals
// the minimum turning radius (no DOM access). This is the moderate obstacle
// case of J.-D. Boissonnat and S. Lazard, "A polynomial-time algorithm for
// computing a shortest path of bounded curvature amidst moderate obstacles"
// (INRIA RR-2887, 1996), restricted to disks. The graph holds the families of
// arcs and segments of Theorems 9 and 10. The paper obtains the pairs of free
// circles from a polynomial system; here the same stationary points are found
// by one-dimensional minimization. Requires DubinsCore (dubins-core.js).
//
// All computation is in units of the turning radius: every circle and every
// obstacle has radius 1.
const TangentGraph = (() => {
  const TAU = 2 * Math.PI, HALF_PI = Math.PI / 2, TOL = 1e-7;
  const mod = (a) => { const b = a % TAU; return b < 0 ? b + TAU : b; };
  // Round-off can give a turn of 2 pi where the arc length is zero.
  const turn = (a) => { const b = mod(a); return TAU - b < 1e-6 ? 0 : b; };
  const wrap = (a) => mod(a + Math.PI) - Math.PI;

  // A segment is {type: 'L'|'R'|'S', x, y, th, len} given by its start pose.
  function poseAt(g, s, r = 1) {
    if (g.type === 'S') return { x: g.x + s * Math.cos(g.th), y: g.y + s * Math.sin(g.th), th: g.th };
    const k = g.type === 'L' ? 1 : -1, th = g.th + k * s / r;
    return { x: g.x + k * r * (Math.sin(th) - Math.sin(g.th)), y: g.y - k * r * (Math.cos(th) - Math.cos(g.th)), th };
  }

  // Distance from the point (px, py) to a segment of a unit-radius path.
  function distance(g, px, py) {
    if (g.type === 'S') {
      const ux = Math.cos(g.th), uy = Math.sin(g.th);
      const s = Math.max(0, Math.min(g.len, (px - g.x) * ux + (py - g.y) * uy));
      return Math.hypot(px - g.x - s * ux, py - g.y - s * uy);
    }
    const k = g.type === 'L' ? 1 : -1;
    const cx = g.x - k * Math.sin(g.th), cy = g.y + k * Math.cos(g.th);
    const a0 = Math.atan2(g.y - cy, g.x - cx), a = Math.atan2(py - cy, px - cx);
    if (mod(k * (a - a0)) <= g.len) return Math.abs(Math.hypot(px - cx, py - cy) - 1);
    const e = poseAt(g, g.len);
    return Math.min(Math.hypot(px - g.x, py - g.y), Math.hypot(px - e.x, py - e.y));
  }

  function freeSegment(g, obstacles) {
    if (g.len <= 1e-9) return true;
    for (const o of obstacles) if (distance(g, o.x, o.y) < 1 - TOL) return false;
    return true;
  }
  const free = (segs, obstacles) => segs.every((g) => freeSegment(g, obstacles));

  const lengthOf = (segs) => segs.reduce((a, g) => a + g.len, 0);

  // Circles are traveled counterclockwise (s = 1) or clockwise (s = -1). The
  // point with heading th lies at polar angle th - s pi/2 about the center.
  const pointOn = (c, s, th) => ({ x: c.x + s * Math.sin(th), y: c.y - s * Math.cos(th), th });
  const arc = (c, s, from, to) => {
    const p = pointOn(c, s, from);
    return { type: s > 0 ? 'L' : 'R', x: p.x, y: p.y, th: from, len: turn(s * (to - from)) };
  };

  // Common tangent leaving circle a (direction sa) and joining circle b
  // (direction sb) with matching headings: {th, len} or null. Length zero means
  // that the circles touch and the path passes from one to the other.
  function tangent(a, sa, b, sb) {
    const dx = b.x - a.x, dy = b.y - a.y, D2 = dx * dx + dy * dy;
    const h = sb - sa, L2 = D2 - h * h;
    if (D2 < 1e-12 || L2 < -1e-8) return null;
    const len = L2 < 1e-12 ? 0 : Math.sqrt(L2);
    return { th: Math.atan2(dy, dx) - Math.atan2(h, len), len };
  }
  const segment = (a, sa, t) => ({ type: 'S', ...pointOn(a, sa, t.th), len: t.len });

  // Centers of the unit circles that touch both unit circles centered at a and b.
  function touching(a, b) {
    const dx = b.x - a.x, dy = b.y - a.y, d = Math.hypot(dx, dy);
    if (d < 1e-9 || d > 4 + 1e-12) return [];
    const h = Math.sqrt(Math.max(0, 4 - d * d / 4));
    const mx = (a.x + b.x) / 2, my = (a.y + b.y) / 2;
    const out = [{ x: mx - h * dy / d, y: my + h * dx / d }];
    if (h > 1e-9) out.push({ x: mx + h * dy / d, y: my - h * dx / d });
    return out;
  }

  // Free Dubins words from start to goal.
  function direct(start, goal, obstacles) {
    const dx = goal.x - start.x, dy = goal.y - start.y, th = Math.atan2(dy, dx);
    const c = DubinsCore.candidates(DubinsCore.mod2pi(start.th - th), DubinsCore.mod2pi(goal.th - th), Math.hypot(dx, dy));
    const out = [];
    for (const word of Object.keys(c)) {
      let p = start;
      const segs = [];
      for (let i = 0; i < 3; i++) {
        const q = word[i] !== 'S' && c[word][i] > TAU - 1e-6 ? 0 : c[word][i];
        const g = { type: word[i], x: p.x, y: p.y, th: p.th, len: q };
        segs.push(g);
        p = poseAt(g, g.len);
      }
      if (free(segs, obstacles)) out.push(segs);
    }
    return out;
  }

  function golden(f, a, b) {
    const k = (Math.sqrt(5) - 1) / 2;
    let x1 = b - k * (b - a), x2 = a + k * (b - a), f1 = f(x1), f2 = f(x2);
    for (let i = 0; i < 40; i++) {
      if (f1 < f2) { b = x2; x2 = x1; f2 = f1; x1 = b - k * (b - a); f1 = f(x1); }
      else { a = x1; x1 = x2; f1 = f2; x2 = a + k * (b - a); f2 = f(x2); }
    }
    return f1 < f2 ? x1 : x2;
  }

  // Pairs of touching free circles C, C' touching the obstacles O and O':
  // subpaths X S C C' S X' (Theorem 10). The center of C is
  // I = O + 2 (cos t, sin t) and I' = touching(I, O')[side].
  function pairGeometry(O, P, t, side) {
    const I = { x: O.x + 2 * Math.cos(t), y: O.y + 2 * Math.sin(t) };
    const dx = P.x - I.x, dy = P.y - I.y, d = Math.hypot(dx, dy);
    if (d < 1e-9 || d > 4) return null;
    const h = side * Math.sqrt(Math.max(0, 4 - d * d / 4));
    const J = { x: (I.x + P.x) / 2 - h * dy / d, y: (I.y + P.y) / 2 + h * dx / d };
    if (Math.hypot(J.x - I.x, J.y - I.y) < 1e-6) return null;
    return { I, J, phi: Math.atan2(J.y - I.y, J.x - I.x) };
  }

  // Length of the part of the subpath on the entry side: arc on X up to the
  // tangent point (measured from an arbitrary reference), segment, arc on C.
  function entry(X, sx, g, s) {
    const t = tangent(X.c, sx, g.I, s);
    if (!t) return null;
    const joint = g.phi + s * HALF_PI;
    const a = mod(s * (joint - t.th));
    if (a < Math.PI - 1e-6) return null;   // Lemma 5
    const ref = Math.atan2(g.I.y - X.c.y, g.I.x - X.c.x) - sx * HALF_PI;
    return { t, a, ref, len: t.len + a };
  }
  function exit(Y, sy, g, s) {
    const t = tangent(g.J, -s, Y.c, sy);
    if (!t) return null;
    const joint = g.phi + s * HALF_PI;
    const a = mod(-s * (t.th - joint));
    if (a < Math.PI - 1e-6) return null;
    return { t, a, len: t.len + a };
  }

  // Heap keyed by distance.
  function dijkstra(adj, source) {
    const dist = new Array(adj.length).fill(Infinity), prev = new Array(adj.length).fill(null);
    const heap = [[0, source]];
    dist[source] = 0;
    const push = (item) => {
      let i = heap.push(item) - 1;
      while (i > 0) {
        const p = (i - 1) >> 1;
        if (heap[p][0] <= item[0]) break;
        heap[i] = heap[p]; i = p;
      }
      heap[i] = item;
    };
    const pop = () => {
      const top = heap[0], last = heap.pop();
      let i = 0;
      while (heap.length) {
        let j = 2 * i + 1;
        if (j >= heap.length) break;
        if (j + 1 < heap.length && heap[j + 1][0] < heap[j][0]) j++;
        if (heap[j][0] >= last[0]) break;
        heap[i] = heap[j]; i = j;
      }
      if (heap.length) heap[i] = last;
      return top;
    };
    while (heap.length) {
      const [d, u] = pop();
      if (d > dist[u]) continue;
      for (const e of adj[u]) {
        const v = d + e.len;
        if (v < dist[e.v] - 1e-12) { dist[e.v] = v; prev[e.v] = e; push([v, e.v]); }
      }
    }
    return { dist, prev };
  }

  // Unit problem. start, goal: {x, y, th}; obstacles: [{x, y}], centers at
  // least 2 apart. opts.pairs = false leaves out the subpaths of Theorem 10,
  // opts.samples is the number of values of t searched for them.
  function solve(start, goal, obstacles, opts = {}) {
    const samples = opts.samples || 48;
    const usable = (p) => obstacles.every((o) => Math.hypot(p.x - o.x, p.y - o.y) >= 1 - TOL);
    if (!usable(start) || !usable(goal)) return { path: null, nodes: 0, edges: [], circles: [] };

    // ---------- circles ----------
    const circles = [], index = new Map();
    function circle(x, y, type, dirs) {
      const key = type === 'start' || type === 'goal' ? type + dirs : Math.round(x * 1e7) + ',' + Math.round(y * 1e7);
      let c = index.get(key);
      if (!c) {
        c = { x, y, type, dirs: typeof dirs === 'number' ? [dirs] : dirs, on: { 1: [], '-1': [] } };
        index.set(key, c);
        circles.push(c);
      }
      return c;
    }
    const terminalCenter = (p, s) => ({ x: p.x - s * Math.sin(p.th), y: p.y + s * Math.cos(p.th) });
    const starts = [1, -1].map((s) => { const c = terminalCenter(start, s); return circle(c.x, c.y, 'start', s); });
    const goals = [1, -1].map((s) => { const c = terminalCenter(goal, s); return circle(c.x, c.y, 'goal', s); });
    obstacles.forEach((o) => circle(o.x, o.y, 'obstacle', [1, -1]));
    const centers = [...obstacles, ...starts, ...goals];
    // Anchored circles, and the middle circle of a CCC path.
    for (let i = 0; i < centers.length; i++) {
      for (let j = i + 1; j < centers.length; j++) {
        for (const p of touching(centers[i], centers[j])) circle(p.x, p.y, 'anchored', [1, -1]);
      }
    }
    const main = circles.slice();
    // Circles of the subpaths C_t C C and C C (one circle anchored).
    for (const a of main) {
      if (a.type !== 'anchored') continue;
      for (const b of centers) for (const p of touching(a, b)) circle(p.x, p.y, 'other', [1, -1]);
    }

    // ---------- graph ----------
    const adj = [], edges = [];
    const addNode = () => adj.push([]) - 1;
    const source = addNode(), target = addNode();
    const addEdge = (u, v, segs) => {
      const e = { u, v, segs, len: lengthOf(segs) };
      adj[u].push(e);
      edges.push(e);
    };
    const node = (c, s, th) => {
      const key = mod(th);
      const list = c.on[s];
      const id = addNode();
      list.push({ id, th: key });
      return id;
    };
    starts.forEach((c) => c.on[c.dirs[0]].push({ id: source, th: mod(start.th) }));
    goals.forEach((c) => c.on[c.dirs[0]].push({ id: target, th: mod(goal.th) }));
    for (const segs of direct(start, goal, obstacles)) addEdge(source, target, segs);

    // Straight segments (and points of contact) between directed circles.
    for (const a of circles) {
      if (a.type === 'goal') continue;
      for (const b of circles) {
        if (b === a || b.type === 'start') continue;
        if (a.type === 'other' && b.type === 'other') continue;
        for (const sa of a.dirs) {
          for (const sb of b.dirs) {
            const t = tangent(a, sa, b, sb);
            if (!t) continue;
            if ((a.type === 'other' || b.type === 'other') && t.len > 1e-6) {
              // Segment next to a free circle: shorter than 4 (Lemma 11) unless it
              // leads to a terminal circle, and an anchored circle on its other end
              // is traveled the same way (Lemma 13).
              const x = a.type === 'other' ? b : a;
              if (x.type !== 'start' && x.type !== 'goal' && t.len > 4 + 1e-6) continue;
              if (x.type === 'anchored' && sa !== sb) continue;
            }
            const seg = segment(a, sa, t);
            if (!freeSegment(seg, obstacles)) continue;
            addEdge(node(a, sa, t.th), node(b, sb, t.th), [seg]);
          }
        }
      }
    }

    // Arcs between consecutive points of each directed circle. Returns the
    // adjacency lists with these arcs added.
    function withArcs() {
      const full = adj.map((l) => l.slice());
      for (const c of circles) {
        for (const s of c.dirs) {
          const list = c.on[s].slice().sort((p, q) => mod(s * p.th) - mod(s * q.th));
          if (list.length < 2) continue;
          for (let i = 0; i < list.length; i++) {
            const p = list[i], q = list[(i + 1) % list.length];
            const g = arc(c, s, p.th, q.th);
            if (freeSegment(g, obstacles)) full[p.id].push({ u: p.id, v: q.id, segs: [g], len: g.len });
          }
        }
      }
      return full;
    }

    let graph = withArcs();
    let { dist, prev } = dijkstra(graph, source);

    // ---------- pairs of free circles (Theorem 10) ----------
    let pairs = 0;
    if (opts.pairs !== false && obstacles.length) {
      const bound = dist[target];
      const far = (p, o) => Math.max(0, Math.hypot(p.x - o.x, p.y - o.y) - 3);
      const ports = main.filter((c) => c.type !== 'other');
      for (const O of obstacles) {
        for (const P of obstacles) {
          if (Math.hypot(O.x - P.x, O.y - P.y) > 6) continue;
          if (far(start, O) + TAU + far(goal, P) >= bound) continue;
          for (const side of [1, -1]) {
            const geo = [];
            for (let i = 0; i < samples; i++) geo.push(pairGeometry(O, P, i * TAU / samples, side));
            if (!geo.some(Boolean)) continue;
            for (const s of [1, -1]) pairs += addPairs(O, P, side, s, geo, ports);
          }
        }
      }
      if (pairs) {
        graph = withArcs();
        ({ dist, prev } = dijkstra(graph, source));
      }
    }

    function addPairs(O, P, side, s, geo, ports) {
      // Candidate circles X and X' with the straight segment shorter than 4
      // unless terminal (Lemma 11), traveled like the adjacent circle when
      // neither is terminal nor an obstacle boundary (Lemma 13).
      const table = (kind, which) => {
        const out = [];
        for (const X of ports) {
          const terminal = X.type === 'start' || X.type === 'goal';
          if (X.type === (which ? 'start' : 'goal')) continue;
          const base = which ? P : O;
          if (!terminal && Math.hypot(X.x - base.x, X.y - base.y) > 6.5) continue;
          for (const sx of X.dirs) {
            const adjacent = which ? -s : s;
            if (X.type === 'anchored' && sx !== adjacent) continue;
            let any = false;
            const values = geo.map((g) => {
              if (!g) return null;
              const v = kind({ c: X }, sx, g, s);
              if (!v || (!terminal && v.t.len > 4 + 1e-6)) return null;
              any = true;
              return v;
            });
            if (any) out.push({ X, sx, values });
          }
        }
        return out;
      };
      const ins = table(entry, 0), outs = table(exit, 1);
      if (!ins.length || !outs.length) return 0;
      let added = 0;
      const step = TAU / geo.length;
      for (const a of ins) {
        for (const b of outs) {
          const total = (i) => {
            const j = (i + geo.length) % geo.length, u = a.values[j], v = b.values[j];
            return u && v ? { u, v } : null;
          };
          for (let i = 0; i < geo.length; i++) {
            const mid = total(i), left = total(i - 1), right = total(i + 1);
            if (!mid || !left || !right) continue;
            // Arc lengths on X and X' are measured from the middle sample.
            const th0 = mid.u.t.th, th1 = mid.v.t.th;
            const value = (w) => w.u.len + w.v.len + a.sx * wrap(w.u.t.th - th0) - b.sx * wrap(w.v.t.th - th1);
            const fm = value(mid);
            if (!(fm <= value(left) && fm < value(right))) continue;
            const f = (t) => {
              const g = pairGeometry(O, P, t, side);
              if (!g) return Infinity;
              const u = entry({ c: a.X }, a.sx, g, s), v = exit({ c: b.X }, b.sx, g, s);
              return u && v ? value({ u, v }) : Infinity;
            };
            const t = golden(f, (i - 1) * step, (i + 1) * step);
            const g = pairGeometry(O, P, t, side);
            if (!g) continue;
            const u = entry({ c: a.X }, a.sx, g, s), v = exit({ c: b.X }, b.sx, g, s);
            if (!u || !v) continue;
            const joint = g.phi + s * HALF_PI;
            const segs = [segment(a.X, a.sx, u.t), arc(g.I, s, u.t.th, joint), arc(g.J, -s, joint, v.t.th), segment(g.J, -s, v.t)];
            if (!free(segs, obstacles)) continue;
            addEdge(node(a.X, a.sx, u.t.th), node(b.X, b.sx, v.t.th), segs);
            added++;
          }
        }
      }
      return added;
    }

    let path = null;
    if (prev[target]) {
      const segs = [];
      for (let e = prev[target]; e; e = prev[e.u]) segs.unshift(...e.segs);
      // Join the pieces of one arc or line that were split at graph nodes.
      const joined = [];
      for (const g of segs) {
        if (g.len <= 1e-7) continue;
        const last = joined[joined.length - 1];
        if (last && last.type === g.type) last.len += g.len;
        else joined.push({ ...g });
      }
      path = { segs: joined, len: dist[target] };
    }
    return { path, nodes: adj.length, edges, pairs, circles };
  }

  // Problem with turning radius r, which is also the radius of every obstacle.
  function plan(start, goal, obstacles, r, opts) {
    const down = (p) => ({ x: p.x / r, y: p.y / r, th: p.th });
    const res = solve(down(start), down(goal), obstacles.map(down), opts);
    const up = (g) => ({ type: g.type, x: g.x * r, y: g.y * r, th: g.th, len: g.len * r });
    const path = res.path ? { segs: res.path.segs.map(up), len: res.path.len * r } : null;
    return { path, nodes: res.nodes, edges: res.edges.map((e) => ({ segs: e.segs.map(up), len: e.len * r })), pairs: res.pairs, circles: res.circles };
  }

  function samplePath(segs, step, r = 1) {
    const pts = [];
    for (const g of segs) {
      const n = Math.max(1, Math.ceil(g.len / step));
      for (let k = 0; k <= n; k++) pts.push(poseAt(g, g.len * k / n, r));
    }
    return pts;
  }

  return { plan, solve, poseAt, samplePath, distance, free, tangent };
})();
