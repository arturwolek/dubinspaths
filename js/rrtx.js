// RRTX replanning for a Dubins vehicle among circular obstacles (no DOM access).
// Written for dubinspaths.com from the pseudocode (Algorithms 1-14) of M. Otte
// and E. Frazzoli, "RRTX: Asymptotically optimal single-query sampling-based
// motion planning with quick replanning", IJRR, 2016. It contains no code from
// the authors. Requires DubinsCore (dubins-core.js) and Obstacles (obstacles.js).
//
// The graph is directed (an edge v -> u is a Dubins path from v to u) and the
// shortest-path tree is rooted at the goal. lmc is the one-step lookahead cost
// to the goal, and g is the cost that was last propagated to the neighbors.
// Extracted paths are shortened by collision-free Dubins shortcutting and
// continuous interior-pose refinement while leaving the RRTX graph intact.
const RRTX = (() => {
  const TWO_PI = 2 * Math.PI;
  const wrapPi = (a) => a - TWO_PI * Math.round(a / TWO_PI);

  // Binary heap on the key (min(g, lmc), g). Outdated entries are skipped.
  function queue() {
    let a = [];
    const less = (x, y) => x.k < y.k || (x.k === y.k && x.g < y.g);
    function push(v) {
      const e = { k: Math.min(v.g, v.lmc), g: v.g, v, stamp: ++v.stamp };
      v.queued = true;
      let i = a.length;
      a.push(e);
      while (i > 0) {
        const j = (i - 1) >> 1;
        if (!less(e, a[j])) break;
        a[i] = a[j]; i = j;
      }
      a[i] = e;
    }
    function pop() {
      while (a.length) {
        const top = a[0], last = a.pop();
        if (a.length) {
          let i = 0;
          for (;;) {
            let j = 2 * i + 1;
            if (j >= a.length) break;
            if (j + 1 < a.length && less(a[j + 1], a[j])) j++;
            if (!less(a[j], last)) break;
            a[i] = a[j]; i = j;
          }
          a[i] = last;
        }
        if (top.v.queued && top.stamp === top.v.stamp) { top.v.queued = false; return top.v; }
      }
      return null;
    }
    return { push, pop };
  }

  // opts: {r, delta, gamma, epsilon, maxNodes, seed, half, goalBias, obstacles}
  function planner(start, goal, opts) {
    const r = opts.r, delta = opts.delta ?? 3, gamma = opts.gamma ?? 16, eps = opts.epsilon ?? 0.01;
    const maxNodes = opts.maxNodes ?? 3000, half = opts.half ?? 6, bias = opts.goalBias ?? 0.05;
    const rand = Obstacles.rng(opts.seed ?? 1);
    let obstacles = (opts.obstacles ?? []).map((o) => ({ x: o.x, y: o.y, rad: o.rad }));
    const world = () => ({ obstacles, clearance: 0, half });
    let startPose = { ...start };
    const Q = queue();
    let samples = 0, orphans = new Set();
    let stateRev = 0;
    let cachedSol = null, cachedKey = '';

    const node = (p) => ({
      p, g: Infinity, lmc: Infinity, parent: null, children: new Set(), queued: false, stamp: 0,
      // Original neighbors are never removed. Running neighbors are culled.
      outOrig: new Set(), outRun: new Set(), inOrig: new Set(), inRun: new Set(),
    });
    const root = node({ ...goal });
    root.g = 0; root.lmc = 0;
    const nodes = [root], edges = [];

    const radius = () => Math.min(delta, gamma * Math.cbrt(Math.log(nodes.length + 1) / (nodes.length + 1)));

    // Shortest Dubins word from p to q (independent of the obstacles).
    function steer(p, q) {
      const w = Obstacles.words(p, q, r)[0];
      return { segs: Obstacles.segments(p, w.word, w.tpq, r), len: w.len };
    }
    const isFree = (segs) => Obstacles.free(segs, world(), r);

    function setParent(v, edge) {
      if (v.parent) v.parent.to.children.delete(v);
      v.parent = edge;
      if (edge) edge.to.children.add(v);
    }

    function verifyQueue(v) { Q.push(v); }
    function removeFromQueue(v) { v.queued = false; v.stamp++; }

    function cullNeighbors(v, rad) {
      for (const e of v.outRun) {
        if (rad < e.len && v.parent !== e) { v.outRun.delete(e); e.to.inRun.delete(e); }
      }
    }

    function rewireNeighbors(v) {
      if (!(v.g - v.lmc > eps)) return;
      cullNeighbors(v, radius());
      for (const set of [v.inOrig, v.inRun]) {
        for (const e of set) {
          const u = e.from;
          if (e.blocked || u === root || (v.parent && v.parent.to === u)) continue;
          if (u.lmc > e.len + v.lmc) {
            u.lmc = e.len + v.lmc;
            setParent(u, e);
            if (u.g - u.lmc > eps) verifyQueue(u);
          }
        }
      }
    }

    function updateLMC(v) {
      if (v === root) return;
      cullNeighbors(v, radius());
      let best = null;
      for (const set of [v.outOrig, v.outRun]) {
        for (const e of set) {
          const u = e.to;
          if (e.blocked || orphans.has(u) || (u.parent && u.parent.to === v)) continue;
          if (v.lmc > e.len + u.lmc) { v.lmc = e.len + u.lmc; best = e; }
        }
      }
      if (best) setParent(v, best);
    }

    // The cascade is run until the queue is empty.
    function reduceInconsistency() {
      for (let v = Q.pop(); v; v = Q.pop()) {
        if (v.g - v.lmc > eps) {
          updateLMC(v);
          rewireNeighbors(v);
        }
        v.g = v.lmc;
      }
    }

    function propagateDescendants() {
      for (const v of orphans) for (const c of v.children) orphans.add(c);
      for (const v of orphans) {
        const mark = (u) => { if (!orphans.has(u)) { u.g = Infinity; verifyQueue(u); } };
        v.outOrig.forEach((e) => mark(e.to));
        v.outRun.forEach((e) => mark(e.to));
        if (v.parent) mark(v.parent.to);
      }
      for (const v of orphans) {
        removeFromQueue(v);
        v.g = Infinity; v.lmc = Infinity;
        setParent(v, null);
      }
      orphans = new Set();
    }

    // Algorithm 8 (updateObstacles): handle removed obstacles first (reduceInconsistency),
    // then added obstacles (propagateDescendants + reduceInconsistency).
    function setObstacles(list) {
      const key = (o) => `${o.x},${o.y},${o.rad}`;
      const before = new Set(obstacles.map(key)), after = new Set(list.map(key));
      const vanished = obstacles.filter((o) => !after.has(key(o)));
      const appeared = list.filter((o) => !before.has(key(o)));
      if (!vanished.length && !appeared.length) return;
      stateRev++;

      // Phase 1: remove vanished obstacles (Algorithm 11 + Algorithm 8 lines 1-4).
      if (vanished.length) {
        obstacles = obstacles.filter((o) => after.has(key(o)));
        const freed = new Set();
        for (const e of edges) {
          if (!e.blocked) continue;
          const p = e.from.p;
          if (!vanished.some((o) => Math.hypot(p.x - o.x, p.y - o.y) <= e.len + o.rad)) continue;
          if (isFree(e.segs)) {
            e.blocked = false;
            freed.add(e.from);
          }
        }
        for (const v of freed) {
          updateLMC(v);
          if (v.lmc !== v.g) verifyQueue(v);
        }
        reduceInconsistency();
      }

      // Phase 2: add appeared obstacles (Algorithm 12 + Algorithm 8 lines 5-10).
      if (appeared.length) {
        obstacles = list.map((o) => ({ x: o.x, y: o.y, rad: o.rad }));
        for (const e of edges) {
          if (e.blocked) continue;
          const p = e.from.p;
          if (!appeared.some((o) => Math.hypot(p.x - o.x, p.y - o.y) <= e.len + o.rad)) continue;
          if (!isFree(e.segs)) {
            e.blocked = true;
            if (e.from.parent === e) {
              removeFromQueue(e.from);
              orphans.add(e.from);
            }
          }
        }
        propagateDescendants();
        reduceInconsistency();
      }
    }

    function addEdge(from, to, path, blocked, newNode) {
      const e = { from, to, segs: path.segs, len: path.len, blocked };
      edges.push(e);
      if (from === newNode) { from.outOrig.add(e); to.inRun.add(e); } else { from.outRun.add(e); to.inOrig.add(e); }
      return e;
    }

    // One iteration of the main loop: sample, saturate, extend, and rewire.
    function sample() {
      if (nodes.length >= maxNodes) return;
      samples++;
      const rad = radius();
      const uRand = rand();
      let p;
      if (uRand < bias) {
        p = { ...startPose };
      } else if (obstacles.length > 0 && uRand < bias + 0.12) {
        // Sample obstacle-tangent rings so both homotopy corridors stay populated.
        const o = obstacles[Math.floor(rand() * obstacles.length)];
        const ang = TWO_PI * rand() - Math.PI;
        const pad = 0.08 + 0.45 * rand();
        const R = o.rad + pad;
        const sense = rand() < 0.5 ? 1 : -1;
        p = {
          x: Math.max(-half + 0.05, Math.min(half - 0.05, o.x + R * Math.cos(ang))),
          y: Math.max(-half + 0.05, Math.min(half - 0.05, o.y + R * Math.sin(ang))),
          th: wrapPi(ang + sense * Math.PI / 2 + (rand() - 0.5) * 0.35),
        };
      } else {
        p = { x: half * (2 * rand() - 1), y: half * (2 * rand() - 1), th: TWO_PI * rand() - Math.PI };
      }

      // Nearest node in Dubins length from the sample (Euclidean distance is a lower bound).
      let near = null, path = null;
      for (const n of nodes) {
        if (n.lmc === Infinity) continue;
        if (path && Math.hypot(n.p.x - p.x, n.p.y - p.y) >= path.len) continue;
        const w = steer(p, n.p);
        if (!path || w.len < path.len) { path = w; near = n; }
      }
      if (!near || path.len < 1e-6) return;
      if (path.len > delta) {
        // Keep the last part of the path, of length delta, which ends at the nearest node.
        let skip = path.len - delta * 0.999;
        for (const s of path.segs) {
          if (skip <= s.len) { p = Obstacles.poseAt(s, skip, r); break; }
          skip -= s.len;
        }
      }
      if (!Obstacles.pointFree(p, world())) return;

      const v = node(p), out = [], into = [];
      for (const u of nodes) {
        if (Math.hypot(u.p.x - p.x, u.p.y - p.y) > rad) continue;
        const a = steer(p, u.p), b = steer(u.p, p);
        if (a.len <= rad || u === near) out.push({ u, path: a, blocked: !isFree(a.segs) });
        if (b.len <= rad) into.push({ u, path: b, blocked: !isFree(b.segs) });
      }
      // The nearest node can be farther than the radius.
      if (!out.some((c) => c.u === near)) {
        const a = steer(p, near.p);
        if (a.len <= delta) out.push({ u: near, path: a, blocked: !isFree(a.segs) });
      }
      // findParent
      let parent = null;
      for (const c of out) {
        if (!c.blocked && c.path.len + c.u.lmc < v.lmc) { v.lmc = c.path.len + c.u.lmc; parent = c; }
      }
      if (!parent) return;
      nodes.push(v);
      for (const c of out) {
        const e = addEdge(v, c.u, c.path, c.blocked, v);
        if (c === parent) setParent(v, e);
      }
      for (const c of into) addEdge(c.u, v, c.path, c.blocked, v);
      rewireNeighbors(v);
      v.g = v.lmc;
      reduceInconsistency();
    }

    // Edges of the tree path from node n to the goal.
    function chain(n) {
      const list = [];
      for (let v = n; v.parent; v = v.parent.to) list.push(v.parent);
      return list;
    }

    // Shorten a collision-free Dubins path by DAG pose shortcutting and continuous
    // interior-waypoint (x, y, th) refinement (strictly collision-free & bounded).
    function refinePath(rawSegs, rawCost, wld) {
      // 1. Collect sampled poses along rawSegs (including start and goal)
      const poses = [{ x: startPose.x, y: startPose.y, th: startPose.th }];
      let acc = 0;
      const spacing = Math.max(0.45, Math.min(1.0, rawCost / 20));
      for (const g of rawSegs) {
        if (g.len <= 1e-7) continue;
        const steps = Math.max(1, Math.ceil(g.len / spacing));
        for (let i = 1; i <= steps; i++) {
          const q = Obstacles.poseAt(g, (g.len * i) / steps, r);
          acc += g.len / steps;
          if (acc >= spacing * 0.5) {
            poses.push({ x: q.x, y: q.y, th: wrapPi(q.th) });
            acc = 0;
          }
        }
      }
      const lastP = poses[poses.length - 1];
      if (Math.hypot(lastP.x - root.p.x, lastP.y - root.p.y) > 1e-4 || Math.abs(wrapPi(lastP.th - root.p.th)) > 1e-4) {
        poses.push({ x: root.p.x, y: root.p.y, th: root.p.th });
      } else {
        poses[poses.length - 1] = { x: root.p.x, y: root.p.y, th: root.p.th };
      }

      // 2. Exact DAG shortest-path Dubins shortcutting over poses
      const M = poses.length;
      const dist = new Float64Array(M).fill(Infinity);
      const par = new Int32Array(M).fill(-1);
      const conn = new Array(M).fill(null);
      dist[0] = 0;
      for (let i = 0; i < M - 1; i++) {
        if (!Number.isFinite(dist[i])) continue;
        const pi = poses[i];
        for (let j = i + 1; j < M; j++) {
          const pj = poses[j];
          const eu = Math.hypot(pj.x - pi.x, pj.y - pi.y);
          if (dist[i] + eu >= dist[j] - 1e-6) continue;
          const c = Obstacles.connect(pi, pj, wld, r, dist[j] - dist[i] - 1e-6);
          if (c && dist[i] + c.len < dist[j] - 1e-6) {
            dist[j] = dist[i] + c.len;
            par[j] = i;
            conn[j] = c;
          }
        }
      }

      let bestSegs = rawSegs, bestCost = rawCost;
      if (Number.isFinite(dist[M - 1]) && dist[M - 1] < bestCost - 1e-6) {
        const wps = [];
        for (let cur = M - 1; cur >= 0; cur = par[cur]) wps.push({ ...poses[cur] });
        wps.reverse();

        // 3. Continuous multi-scale refinement of interior waypoints (x, y, th)
        const rebuild = (pts) => {
          const segs = [];
          let tot = 0;
          for (let k = 0; k < pts.length - 1; k++) {
            const c = Obstacles.connect(pts[k], pts[k + 1], wld, r);
            if (!c) return null;
            for (const g of c.segs) segs.push(g);
            tot += c.len;
          }
          return { segs, cost: tot };
        };

        if (wps.length >= 3) {
          const diag = Math.SQRT1_2;
          for (const sc of [0.55, 0.22, 0.08, 0.025, 0.008]) {
            const thSc = Math.min(0.6, sc * 1.1);
            for (let pass = 0; pass < 3; pass++) {
              let imp = false;
              for (let i = 1; i < wps.length - 1; i++) {
                // First check if waypoint i can now be removed altogether
                const cSkip = Obstacles.connect(wps[i - 1], wps[i + 1], wld, r);
                const c1 = Obstacles.connect(wps[i - 1], wps[i], wld, r);
                const c2 = c1 ? Obstacles.connect(wps[i], wps[i + 1], wld, r) : null;
                let pairC = (c1 && c2) ? c1.len + c2.len : Infinity;
                if (cSkip && cSkip.len < pairC - 1e-5) {
                  wps.splice(i, 1);
                  i--;
                  imp = true;
                  continue;
                }
                const p = wps[i];
                const moves = [
                  [sc, 0, 0], [-sc, 0, 0], [0, sc, 0], [0, -sc, 0],
                  [sc * diag, sc * diag, 0], [sc * diag, -sc * diag, 0],
                  [-sc * diag, sc * diag, 0], [-sc * diag, -sc * diag, 0],
                  [0, 0, thSc], [0, 0, -thSc],
                ];
                for (let mi = 0; mi < moves.length; mi++) {
                  const ox = p.x, oy = p.y, oth = p.th;
                  p.x = ox + moves[mi][0];
                  p.y = oy + moves[mi][1];
                  p.th = wrapPi(oth + moves[mi][2]);
                  if (Obstacles.pointFree(p, wld)) {
                    const nc1 = Obstacles.connect(wps[i - 1], p, wld, r, pairC);
                    const nc2 = nc1 ? Obstacles.connect(p, wps[i + 1], wld, r, pairC - nc1.len) : null;
                    if (nc1 && nc2 && nc1.len + nc2.len < pairC - 1e-5) {
                      pairC = nc1.len + nc2.len;
                      imp = true;
                      continue;
                    }
                  }
                  p.x = ox; p.y = oy; p.th = oth;
                }
              }
              if (!imp) break;
            }
          }
        }

        const built = rebuild(wps);
        if (built && built.cost < bestCost) {
          bestSegs = built.segs;
          bestCost = built.cost;
        }
      }
      return { segs: bestSegs, cost: bestCost };
    }

    // Path from the start pose: direct check, diverse RRTX tree entries, and
    // collision-free Dubins shortcutting + continuous waypoint refinement.
    function solution() {
      const wld = world();
      if (!Obstacles.pointFree(startPose, wld) || !Obstacles.pointFree(root.p, wld)) return null;

      // 1. Direct collision-free Dubins path start -> goal
      const direct = Obstacles.connect(startPose, root.p, wld, r);
      if (direct && obstacles.length === 0) {
        return { segs: direct.segs, cost: direct.len };
      }

      let best = direct ? { segs: direct.segs, cost: direct.len } : null;
      let bestCost = best ? best.cost : Infinity;

      // 2. Find diverse reachable tree-entry connections (no artificial delta cap)
      const entries = [];
      for (const n of nodes) {
        if (n === root || n.lmc === Infinity) continue;
        const d = Math.hypot(n.p.x - startPose.x, n.p.y - startPose.y);
        if (d + n.lmc >= bestCost * 1.55 && entries.length >= 12) continue;
        entries.push({ n, lb: d + n.lmc });
      }
      entries.sort((a, b) => a.lb - b.lb);

      const rawCands = [];
      let bestRawKey = direct ? `D:${direct.len.toFixed(4)}` : 'NONE';
      for (let i = 0; i < entries.length && rawCands.length < 6; i++) {
        const n = entries[i].n;
        if (entries[i].lb >= bestCost * 1.35 && rawCands.length >= 3) break;
        if (rawCands.some((rc) => Math.hypot(rc.via.p.x - n.p.x, rc.via.p.y - n.p.y) < 1.4 && Math.abs(wrapPi(rc.via.p.th - n.p.th)) < 0.8)) {
          continue;
        }
        const limit = rawCands.length === 0 ? Math.min(bestCost * 1.4, Infinity) : Math.min(bestCost * 1.4, rawCands[0].cost * 1.4);
        const c = Obstacles.connect(startPose, n.p, wld, r, limit - n.lmc);
        if (c) {
          const list = chain(n);
          const segs = list.reduce((s, e) => s.concat(e.segs), c.segs.slice());
          const cost = list.reduce((s, e) => s + e.len, c.len);
          rawCands.push({ via: n, segs, cost });
        }
      }

      if (rawCands.length > 0) {
        rawCands.sort((a, b) => a.cost - b.cost);
        bestRawKey = `${stateRev}|${nodes.length}|${rawCands[0].cost.toFixed(4)}|${rawCands.length}`;
      } else {
        bestRawKey = `${stateRev}|${nodes.length}|${bestRawKey}`;
      }

      if (bestRawKey === cachedKey && cachedSol) return cachedSol;

      // 3. Refine each diverse RRTX tree candidate via shortcutting + pose polish
      for (let i = 0; i < rawCands.length; i++) {
        const ref = refinePath(rawCands[i].segs, rawCands[i].cost, wld);
        if (ref.cost < bestCost) {
          bestCost = ref.cost;
          best = ref;
        }
      }

      // 4. Direct 2-hop bridge through existing RRTX nodes (start -> n -> goal):
      // recovers newly opened corridors immediately after obstacle moves and checks
      // alternate homotopy sides without modifying the RRTX graph.
      if (obstacles.length > 0 || !best) {
        const bridges = [];
        for (let i = 1; i < nodes.length; i++) {
          const p = nodes[i].p;
          if (!Obstacles.pointFree(p, wld)) continue;
          const lb = Math.hypot(p.x - startPose.x, p.y - startPose.y) + Math.hypot(root.p.x - p.x, root.p.y - p.y);
          if (lb < bestCost * 1.15) bridges.push({ p, lb });
        }
        bridges.sort((a, b) => a.lb - b.lb);
        const bridgeCands = [];
        const maxTry = Math.min(48, bridges.length);
        for (let i = 0; i < maxTry && bridgeCands.length < 4; i++) {
          const p = bridges[i].p;
          if (bridges[i].lb >= bestCost * 1.08 && bridgeCands.length >= 2) break;
          if (bridgeCands.some((bc) => Math.hypot(bc.p.x - p.x, bc.p.y - p.y) < 1.2)) continue;
          const cap = bestCost * 1.08;
          const c1 = Obstacles.connect(startPose, p, wld, r, cap);
          if (!c1) continue;
          const c2 = Obstacles.connect(p, root.p, wld, r, cap - c1.len);
          if (c2) {
            bridgeCands.push({ p, segs: c1.segs.concat(c2.segs), cost: c1.len + c2.len });
          }
        }
        for (let i = 0; i < bridgeCands.length; i++) {
          const ref = refinePath(bridgeCands[i].segs, bridgeCands[i].cost, wld);
          if (ref.cost < bestCost) {
            bestCost = ref.cost;
            best = ref;
          }
        }
      }

      cachedKey = bestRawKey;
      cachedSol = best;
      return best;
    }

    return {
      nodes,
      edges,
      setObstacles,
      setStart(p) { startPose = { ...p }; stateRev++; },
      step(count) { for (let i = 0; i < count; i++) sample(); },
      get samples() { return samples; },
      get full() { return nodes.length >= maxNodes; },
      get radius() { return radius(); },
      solution,
      chain,
    };
  }

  return { planner };
})();
if (typeof module !== 'undefined') module.exports = RRTX;
