// Dubins paths among circular obstacles (no DOM access).
// RRT, k-nearest RRT* (Karaman and Frazzoli, 2011), Informed RRT* (Gammell et al.,
// 2014, with its graph pruning), and Hybrid A* (Dolgov et al., 2010) with forward
// Dubins motions. Used by obstacles.html; rrtx.html and state-lattice.html use obstacles.js.
// Written for dubinspaths.com from the papers. Requires DubinsCore (dubins-core.js).
const Obstacles = (() => {
  const TWO_PI = 2 * Math.PI;
  const mod2pi = (a) => ((a % TWO_PI) + TWO_PI) % TWO_PI;

  // Seeded generator (mulberry32) so that runs can be repeated.
  function rng(seed) {
    let a = seed >>> 0;
    return () => {
      a = (a + 0x6D2B79F5) >>> 0;
      let t = a;
      t = Math.imul(t ^ (t >>> 15), t | 1);
      t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
      return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
    };
  }

  // A segment is {type, x, y, th, len} with the start pose and arc length.
  // Returns the pose at distance s along the segment.
  function poseAt(g, s, r) {
    if (g.type === 'S') return { x: g.x + s * Math.cos(g.th), y: g.y + s * Math.sin(g.th), th: g.th };
    const k = g.type === 'L' ? 1 : -1, th = g.th + k * s / r;
    return { x: g.x + k * r * (Math.sin(th) - Math.sin(g.th)), y: g.y - k * r * (Math.cos(th) - Math.cos(g.th)), th };
  }

  function segments(p0, word, tpq, r) {
    const out = [];
    let p = p0;
    for (let i = 0; i < 3; i++) {
      // An arc within round-off of a full circle has zero length.
      const q = word[i] !== 'S' && tpq[i] > TWO_PI - 1e-9 ? 0 : tpq[i];
      const g = { type: word[i], x: p.x, y: p.y, th: p.th, len: q * r };
      out.push(g);
      p = poseAt(g, g.len, r);
    }
    return out;
  }

  const lengthOf = (segs) => segs.reduce((a, g) => a + g.len, 0);
  const endPose = (segs, r) => poseAt(segs[segs.length - 1], segs[segs.length - 1].len, r);

  // The part of a path up to distance L.
  function truncate(segs, L) {
    const out = [];
    for (const g of segs) {
      const len = Math.min(g.len, L);
      out.push({ type: g.type, x: g.x, y: g.y, th: g.th, len });
      L -= len;
      if (L <= 0) break;
    }
    return out;
  }

  // Exact distance from the point (px, py) to a line or arc segment.
  function distance(g, px, py, r) {
    if (g.type === 'S') {
      const ux = Math.cos(g.th), uy = Math.sin(g.th);
      const s = Math.max(0, Math.min(g.len, (px - g.x) * ux + (py - g.y) * uy));
      return Math.hypot(px - g.x - s * ux, py - g.y - s * uy);
    }
    const k = g.type === 'L' ? 1 : -1;
    const cx = g.x - k * r * Math.sin(g.th), cy = g.y + k * r * Math.cos(g.th);
    const a0 = Math.atan2(g.y - cy, g.x - cx), a = Math.atan2(py - cy, px - cx);
    if (mod2pi(k * (a - a0)) <= g.len / r) return Math.abs(Math.hypot(px - cx, py - cy) - r);
    const e = poseAt(g, g.len, r);
    return Math.min(Math.hypot(px - g.x, py - g.y), Math.hypot(px - e.x, py - e.y));
  }

  // Exact test that a segment stays inside the square |x|, |y| <= half.
  function inside(g, r, half) {
    const e = poseAt(g, g.len, r), pts = [[g.x, g.y], [e.x, e.y]];
    if (g.type !== 'S') {
      const k = g.type === 'L' ? 1 : -1;
      const cx = g.x - k * r * Math.sin(g.th), cy = g.y + k * r * Math.cos(g.th);
      const a0 = Math.atan2(g.y - cy, g.x - cx);
      for (let i = 0; i < 4; i++) {
        const a = i * Math.PI / 2;
        if (mod2pi(k * (a - a0)) <= g.len / r) pts.push([cx + r * Math.cos(a), cy + r * Math.sin(a)]);
      }
    }
    return pts.every(([x, y]) => Math.abs(x) <= half + 1e-9 && Math.abs(y) <= half + 1e-9);
  }

  // world = {obstacles: [{x, y, rad}], clearance, half}
  function free(segs, world, r) {
    for (const g of segs) {
      if (!inside(g, r, world.half)) return false;
      for (const o of world.obstacles) {
        if (distance(g, o.x, o.y, r) < o.rad + world.clearance) return false;
      }
    }
    return true;
  }

  const pointFree = (p, world) => Math.abs(p.x) <= world.half && Math.abs(p.y) <= world.half
    && world.obstacles.every((o) => Math.hypot(p.x - o.x, p.y - o.y) >= o.rad + world.clearance);

  // Candidate Dubins words from p0 to p1, shortest first.
  function words(p0, p1, r) {
    const dx = p1.x - p0.x, dy = p1.y - p0.y, th = Math.atan2(dy, dx);
    const c = DubinsCore.candidates(mod2pi(p0.th - th), mod2pi(p1.th - th), Math.hypot(dx, dy) / r);
    return Object.keys(c).map((word) => {
      let len = 0;
      for (let i = 0; i < 3; i++) len += word[i] !== 'S' && c[word][i] > TWO_PI - 1e-9 ? 0 : c[word][i];
      return { word, tpq: c[word], len: len * r };
    }).sort((a, b) => a.len - b.len);
  }

  // Shortest collision-free Dubins word with length below `limit`, or null.
  function connect(p0, p1, world, r, limit = Infinity) {
    for (const w of words(p0, p1, r)) {
      if (w.len >= limit) return null;
      const segs = segments(p0, w.word, w.tpq, r);
      if (free(segs, world, r)) return { segs, len: w.len };
    }
    return null;
  }

  // Collision-free Dubins shortcutting and multi-scale continuous waypoint polish.
  function polishWaypoints(waypoints, world, r) {
    if (!waypoints || waypoints.length < 2) return null;
    // Build initial pose list and subdivide long edges so shortcutting can cut corners.
    let pts = [waypoints[0]];
    for (let i = 0; i < waypoints.length - 1; i++) {
      const a = waypoints[i], b = waypoints[i + 1];
      const c = connect(a, b, world, r);
      if (!c) return null;
      if (c.len > 1.6 * r) {
        const half = truncate(c.segs, 0.5 * c.len);
        const mid = endPose(half, r);
        mid.th = mod2pi(mid.th + Math.PI) - Math.PI;
        if (pointFree(mid, world)) pts.push(mid);
      }
      pts.push(b);
    }

    function evalChain(arr) {
      let segs = [], total = 0;
      for (let i = 0; i < arr.length - 1; i++) {
        const c = connect(arr[i], arr[i + 1], world, r);
        if (!c) return null;
        segs = segs.concat(c.segs);
        total += c.len;
      }
      return { segs, cost: total };
    }

    function shortcut(arr) {
      let cur = arr.slice();
      let changed = true;
      while (changed && cur.length > 2) {
        changed = false;
        const edgeLens = [];
        for (let i = 0; i < cur.length - 1; i++) {
          const c = connect(cur[i], cur[i + 1], world, r);
          if (!c) return cur;
          edgeLens.push(c.len);
        }
        outer:
        for (let i = 0; i < cur.length - 2; i++) {
          for (let j = cur.length - 1; j >= i + 2; j--) {
            let subLen = 0;
            for (let k = i; k < j; k++) subLen += edgeLens[k];
            const c = connect(cur[i], cur[j], world, r, subLen - 1e-9);
            if (c) {
              cur = cur.slice(0, i + 1).concat(cur.slice(j));
              changed = true;
              break outer;
            }
          }
        }
      }
      return cur;
    }

    pts = shortcut(pts);

    // Multi-scale continuous coordinate polish on interior waypoints (x, y, th).
    const xySteps = [0.4, 0.16, 0.06, 0.02, 0.006, 0.0015];
    const thSteps = [0.35, 0.12, 0.04, 0.012, 0.003];
    for (let pass = 0; pass < 3 && pts.length > 2; pass++) {
      let moved = false;
      for (let k = 1; k < pts.length - 1; k++) {
        const prev = pts[k - 1], next = pts[k + 1];
        let curP = { ...pts[k] };
        const c1 = connect(prev, curP, world, r), c2 = connect(curP, next, world, r);
        if (!c1 || !c2) continue;
        let bestL = c1.len + c2.len;
        const tryPose = (q) => {
          if (!pointFree(q, world)) return false;
          const a = connect(prev, q, world, r, bestL - 1e-9);
          if (!a) return false;
          const b = connect(q, next, world, r, bestL - a.len - 1e-9);
          if (!b) return false;
          if (a.len + b.len < bestL - 1e-9) {
            bestL = a.len + b.len;
            curP = q;
            moved = true;
            return true;
          }
          return false;
        };
        for (const h of xySteps) {
          let imp = true;
          while (imp) {
            imp = false;
            for (const [dx, dy] of [[h,0],[-h,0],[0,h],[0,-h],[h,h],[-h,h],[h,-h],[-h,-h]]) {
              if (tryPose({ x: curP.x + dx, y: curP.y + dy, th: curP.th })) { imp = true; break; }
            }
          }
        }
        for (const h of thSteps) {
          let imp = true;
          while (imp) {
            imp = false;
            if (tryPose({ x: curP.x, y: curP.y, th: mod2pi(curP.th + h + Math.PI) - Math.PI })) { imp = true; continue; }
            if (tryPose({ x: curP.x, y: curP.y, th: mod2pi(curP.th - h + Math.PI) - Math.PI })) { imp = true; }
          }
        }
        pts[k] = curP;
      }
      pts = shortcut(pts);
      if (!moved) break;
    }

    return evalChain(pts);
  }

  // ---------- sampling-based planners ----------
  // opts: {method: 'rrt' | 'rrtstar' | 'informed', r, eta, goalBias, seed}
  function sampler(start, goal, world, opts) {
    const r = opts.r, rand = rng(opts.seed), star = opts.method !== 'rrt';
    const nodes = [{ p: start, cost: 0, parent: null, segs: null, children: [] }];
    const links = []; // collision-free connections to the goal: {node, segs, len}
    const history = [];
    let iter = 0, best = null;
    const ok = pointFree(start, world) && pointFree(goal, world);

    function sample() {
      if (rand() < (opts.goalBias ?? 0.05)) return goal;
      const c = opts.method === 'informed' && best ? best.cost : null;
      for (;;) {
        let x, y;
        if (c === null) {
          x = world.half * (2 * rand() - 1); y = world.half * (2 * rand() - 1);
        } else {
          // Uniform sample in the ellipse with foci at the start and goal positions.
          // A Dubins path is no shorter than the straight line, so no better path leaves it.
          const d = Math.hypot(goal.x - start.x, goal.y - start.y);
          const a = c / 2, b = Math.sqrt(Math.max(0, c * c - d * d)) / 2;
          const rho = Math.sqrt(rand()), phi = TWO_PI * rand(), psi = Math.atan2(goal.y - start.y, goal.x - start.x);
          const u = a * rho * Math.cos(phi), v = b * rho * Math.sin(phi);
          x = (start.x + goal.x) / 2 + u * Math.cos(psi) - v * Math.sin(psi);
          y = (start.y + goal.y) / 2 + u * Math.sin(psi) + v * Math.cos(psi);
          if (Math.abs(x) > world.half || Math.abs(y) > world.half) continue;
        }
        return { x, y, th: TWO_PI * rand() - Math.PI };
      }
    }

    // The k tree nodes closest in Dubins length to (from = false) or from (from = true) p.
    function near(p, k, from) {
      const out = [];
      for (const n of nodes) {
        // The Euclidean distance is a lower bound on the Dubins length.
        if (out.length === k && Math.hypot(n.p.x - p.x, n.p.y - p.y) >= out[k - 1].len) continue;
        const len = (from ? words(p, n.p, r) : words(n.p, p, r))[0].len;
        if (out.length === k && len >= out[k - 1].len) continue;
        let i = out.length;
        while (i > 0 && out[i - 1].len > len) i--;
        out.splice(i, 0, { n, len });
        if (out.length > k) out.pop();
      }
      return out;
    }

    function shift(n, delta) {
      const stack = [n];
      while (stack.length) {
        const m = stack.pop();
        m.cost += delta;
        stack.push(...m.children);
      }
    }

    function extend() {
      const q = sample();
      const from = near(q, 1, false)[0].n;
      const w = words(from.p, q, r)[0];
      let segs = segments(from.p, w.word, w.tpq, r);
      if (w.len > opts.eta) segs = truncate(segs, opts.eta);
      if (lengthOf(segs) < 1e-6 || !free(segs, world, r)) return;
      const p = endPose(segs, r);
      p.th = mod2pi(p.th + Math.PI) - Math.PI;
      let parent = from, cost = from.cost + lengthOf(segs);
      const k = Math.ceil(2 * Math.E * Math.log(nodes.length + 1));
      if (star) {
        for (const { n, len } of near(p, k, false)) {
          if (n.cost + len >= cost) continue;
          const c = connect(n.p, p, world, r, cost - n.cost);
          if (c) { parent = n; segs = c.segs; cost = n.cost + c.len; }
        }
      }
      const node = { p, cost, parent, segs, children: [] };
      parent.children.push(node);
      nodes.push(node);
      if (star) {
        for (const { n, len } of near(p, k, true)) {
          if (n === parent || n === node || cost + len >= n.cost - 1e-9) continue;
          const c = connect(p, n.p, world, r, n.cost - cost - 1e-9);
          if (!c) continue;
          n.parent.children.splice(n.parent.children.indexOf(n), 1);
          n.parent = node; n.segs = c.segs; node.children.push(n);
          shift(n, cost + c.len - n.cost);
        }
      }
      const g = connect(p, goal, world, r);
      if (g) links.push({ node, segs: g.segs, len: g.len });
    }

    // Graph pruning of Informed RRT* (Gammell et al., Algorithm 7): leaves that cannot
    // belong to a shorter path are removed until none remains. A vertex with a
    // descendant that may still help is kept.
    const lower = (p) => Math.hypot(p.x - start.x, p.y - start.y) + Math.hypot(goal.x - p.x, goal.y - p.y);
    function prune(c) {
      const gone = new Set(), stack = nodes.filter((n) => n.parent && !n.children.length);
      while (stack.length) {
        const n = stack.pop();
        if (n.children.length || !n.parent || lower(n.p) <= c + 1e-9) continue;
        const m = n.parent;
        m.children.splice(m.children.indexOf(n), 1);
        gone.add(n);
        stack.push(m);
      }
      if (!gone.size) return;
      for (let i = nodes.length - 1; i >= 0; i--) if (gone.has(nodes[i])) nodes.splice(i, 1);
      for (let i = links.length - 1; i >= 0; i--) if (gone.has(links[i].node)) links.splice(i, 1);
    }

    function update() {
      let b = null;
      for (const l of links) {
        const cost = l.node.cost + l.len;
        if (!b || cost < b.cost) b = { cost, link: l };
      }
      best = b;
    }

    if (ok) {
      const g = connect(start, goal, world, r);
      if (g) links.push({ node: nodes[0], segs: g.segs, len: g.len });
      update();
    }

    let cachedRawCost = Infinity, cachedSol = null;
    return {
      ok,
      nodes,
      history,
      step(count) {
        for (let i = 0; ok && i < count; i++) {
          extend();
          iter++;
          const before = best ? best.cost : Infinity;
          update();
          if (opts.method === 'informed' && best && best.cost < before - 1e-9) prune(best.cost);
          history.push(best ? best.cost : null);
        }
      },
      get iterations() { return iter; },
      solution() {
        if (!best) return null;
        if (cachedSol && Math.abs(best.cost - cachedRawCost) < 1e-12) return cachedSol;
        let segs = best.link.segs.slice();
        const wps = [goal];
        for (let n = best.link.node; n; n = n.parent) {
          wps.unshift(n.p);
          if (n.parent) segs = n.segs.concat(segs);
        }
        let sol = { segs, cost: best.cost };
        if (star && wps.length > 2) {
          const pol = polishWaypoints(wps, world, r);
          if (pol && pol.cost < sol.cost - 1e-9) sol = pol;
        }
        cachedRawCost = best.cost;
        cachedSol = sol;
        return sol;
      },
    };
  }

  // ---------- Hybrid A* ----------
  function heap() {
    const a = [];
    return {
      get size() { return a.length; },
      get min() { return a[0].f; },
      push(f, v) {
        let i = a.length;
        a.push(null);
        while (i > 0) {
          const j = (i - 1) >> 1;
          if (a[j].f <= f) break;
          a[i] = a[j]; i = j;
        }
        a[i] = { f, v };
      },
      pop() {
        const top = a[0], last = a.pop();
        if (a.length) {
          let i = 0;
          for (;;) {
            let j = 2 * i + 1;
            if (j >= a.length) break;
            if (j + 1 < a.length && a[j + 1].f < a[j].f) j++;
            if (a[j].f >= last.f) break;
            a[i] = a[j]; i = j;
          }
          a[i] = last;
        }
        return top.v;
      },
    };
  }

  // Eight-connected distance to the goal on a grid with obstacles (Dijkstra).
  function gridHeuristic(goal, world, cell) {
    const n = Math.ceil(2 * world.half / cell);
    const index = (v) => Math.max(0, Math.min(n - 1, Math.floor((v + world.half) / cell)));
    const dist = new Array(n * n).fill(Infinity), q = heap();
    const s = index(goal.x) * n + index(goal.y);
    dist[s] = 0; q.push(0, [s, 0]);
    while (q.size) {
      const [u, du] = q.pop();
      if (du > dist[u]) continue;
      const i = Math.floor(u / n), j = u % n;
      for (let di = -1; di <= 1; di++) {
        for (let dj = -1; dj <= 1; dj++) {
          const a = i + di, b = j + dj;
          if ((!di && !dj) || a < 0 || b < 0 || a >= n || b >= n) continue;
          const p = { x: -world.half + (a + 0.5) * cell, y: -world.half + (b + 0.5) * cell };
          if (!pointFree(p, world)) continue;
          const d = du + cell * Math.hypot(di, dj);
          if (d < dist[a * n + b]) { dist[a * n + b] = d; q.push(d, [a * n + b, d]); }
        }
      }
    }
    return (p) => dist[index(p.x) * n + index(p.y)];
  }

  // opts: {r, cell, step, headings, maxExpansions}
  function hybridAstar(start, goal, world, opts) {
    const r = opts.r, cell = opts.cell ?? 0.25, step = opts.step ?? 0.4, bins = opts.headings ?? 72;
    const limit = opts.maxExpansions ?? 40000;
    const nodes = [];
    if (!pointFree(start, world) || !pointFree(goal, world)) return { nodes, expansions: 0, solution: null };
    const grid = gridHeuristic(goal, world, cell);
    const h = (p) => {
      const g = grid(p);
      return Math.max(words(p, goal, r)[0].len, Number.isFinite(g) ? g : 0);
    };
    const key = (p) => `${Math.floor(p.x / cell)},${Math.floor(p.y / cell)},${Math.floor(mod2pi(p.th) / TWO_PI * bins)}`;
    const open = heap(), bestCost = new Map(), closed = new Set();
    const root = { p: start, cost: 0, parent: null, segs: null };
    open.push(h(start), root);
    bestCost.set(key(start), 0);
    let expansions = 0, solution = null;
    // The best Dubins connection is kept until no open node has a smaller cost estimate.
    while (open.size && expansions < limit && !(solution && open.min >= solution.cost)) {
      const node = open.pop(), k = key(node.p);
      if (closed.has(k)) continue;
      closed.add(k);
      nodes.push(node);
      // Analytic expansion: try to reach the goal exactly with one Dubins path.
      if (expansions % 10 === 0 || Math.hypot(node.p.x - goal.x, node.p.y - goal.y) < 2 * r) {
        const c = connect(node.p, goal, world, r);
        if (c && (!solution || node.cost + c.len < solution.cost)) {
          let segs = c.segs;
          for (let n = node; n.parent; n = n.parent) segs = n.segs.concat(segs);
          solution = { segs, cost: node.cost + c.len };
        }
      }
      expansions++;
      for (const type of ['L', 'S', 'R']) {
        const seg = { type, x: node.p.x, y: node.p.y, th: node.p.th, len: step };
        const p = poseAt(seg, step, r), kc = key(p), cost = node.cost + step;
        if (closed.has(kc) || cost >= (bestCost.get(kc) ?? Infinity) || !free([seg], world, r)) continue;
        bestCost.set(kc, cost);
        open.push(cost + h(p), { p, cost, parent: node, segs: [seg] });
      }
    }
    if (solution) {
      // Extract coarse waypoints along the Hybrid A* solution and polish continuously.
      const rawWps = [start];
      let acc = 0;
      for (const g of solution.segs) {
        acc += g.len;
        if (acc >= 0.8 * r) {
          const ep = poseAt(g, g.len, r);
          ep.th = mod2pi(ep.th + Math.PI) - Math.PI;
          rawWps.push(ep);
          acc = 0;
        }
      }
      rawWps.push(goal);
      const pol = polishWaypoints(rawWps, world, r);
      if (pol && pol.cost < solution.cost - 1e-9) solution = pol;
    }
    return { nodes, expansions, solution };
  }

  // Poses along a path, spaced at most `ds` apart (for drawing and testing).
  function samplePath(segs, r, ds = 0.05) {
    const pts = [];
    for (const g of segs) {
      const n = Math.max(1, Math.ceil(g.len / ds));
      for (let i = 0; i <= n; i++) pts.push(poseAt(g, g.len * i / n, r));
    }
    return pts;
  }

  return { rng, poseAt, segments, lengthOf, endPose, truncate, distance, inside, free, pointFree, words, connect, sampler, hybridAstar, samplePath };
})();
if (typeof module !== 'undefined') module.exports = Obstacles;
