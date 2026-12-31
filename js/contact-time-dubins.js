// Shortest viable data-collection path of Huang and Savkin (Computer Communications, 2017).
// Elements are circles: a visiting circle of radius R = R_min around the base and each sensor, and a
// circular safety boundary around each obstacle. The robot moves along arcs of the circles and along
// collision-free common tangents (tangent graph). A sensor is read on its visiting circle, adding
// whole revolutions until the arc is at least l_i = v * delta_i (the reading adjustment, Eq. 10).
const ContactTour = (() => {
  const TAU = 2 * Math.PI, EPS = 1e-9;
  const mod = (a) => { const m = ((a % TAU) + TAU) % TAU; return m > TAU - 1e-9 ? 0 : m; };

  // elements[0] is the base, then sensors (kind 'node'), then obstacles (kind 'obs').
  function build(field, R) {
    const el = [{ kind: 'node', x: field.base.x, y: field.base.y, r: R, need: 0 }];
    for (const s of field.sensors) el.push({ kind: 'node', x: s.x, y: s.y, r: R, need: s.need });
    for (const o of field.obstacles) el.push({ kind: 'obs', x: o.x, y: o.y, r: o.r, need: 0 });
    return el;
  }

  // Directed common tangent from circle i (orientation si: +1 counterclockwise) to circle j (sj).
  function tangent(el, i, si, j, sj) {
    const a = el[i], b = el[j], dx = b.x - a.x, dy = b.y - a.y, k = sj * b.r - si * a.r;
    const L2 = dx * dx + dy * dy - k * k;
    if (L2 < 0) return null;
    const len = Math.sqrt(L2), psi = Math.atan2(dy, dx) - Math.atan2(k, len);
    // the centre of an orientation-s circle lies at p + s r n, n = left normal of the heading
    const nx = -Math.sin(psi), ny = Math.cos(psi);
    const p = { x: a.x - si * a.r * nx, y: a.y - si * a.r * ny };
    const q = { x: b.x - sj * b.r * nx, y: b.y - sj * b.r * ny };
    for (let m = 0; m < el.length; m++) {
      if (m === i || m === j) continue;
      if (segDist(el[m], p, q) < el[m].r - 1e-7) return null;
    }
    return { i, si, j, sj, len, psi, p, q };
  }

  function segDist(c, p, q) {
    const dx = q.x - p.x, dy = q.y - p.y, l2 = dx * dx + dy * dy;
    const t = l2 < EPS ? 0 : Math.max(0, Math.min(1, ((c.x - p.x) * dx + (c.y - p.y) * dy) / l2));
    return Math.hypot(p.x + t * dx - c.x, p.y + t * dy - c.y);
  }

  const id = (s) => (s > 0 ? 0 : 1);

  function graph(el) {
    const out = el.map(() => [[], []]); // out[i][orientation] = list of edges
    for (let i = 0; i < el.length; i++) for (let j = 0; j < el.length; j++) {
      if (i === j) continue;
      for (const si of [1, -1]) for (const sj of [1, -1]) {
        const e = tangent(el, i, si, j, sj);
        if (e) out[i][id(si)].push(e);
      }
    }
    return out;
  }

  // Angle travelled on a circle of orientation s between headings.
  const sweep = (s, psiIn, psiOut) => mod(s * (psiOut - psiIn));
  // Reading adjustment: smallest arc of the form partial + k full circles that is at least `need`.
  function adjusted(partial, r, need) {
    if (partial >= need - 1e-9) return partial;
    return partial + Math.ceil((need - partial) / (TAU * r) - 1e-12) * TAU * r;
  }

  function heap() {
    const a = [];
    return {
      size: () => a.length,
      push(k, v) {
        let i = a.length; a.push(null);
        while (i > 0) { const p = (i - 1) >> 1; if (a[p][0] <= k) break; a[i] = a[p]; i = p; }
        a[i] = [k, v];
      },
      pop() {
        const top = a[0], last = a.pop();
        if (a.length) {
          let i = 0;
          for (;;) {
            let c = 2 * i + 1; if (c >= a.length) break;
            if (c + 1 < a.length && a[c + 1][0] < a[c][0]) c++;
            if (last[0] <= a[c][0]) break;
            a[i] = a[c]; i = c;
          }
          a[i] = last;
        }
        return top;
      },
    };
  }

  // X0: the point of the base circle at angle start.phi, travelled with orientation start.s.
  const x0Heading = (start) => start.phi + start.s * Math.PI / 2;

  // Turn a list of tangent edges and arc lengths into drawable segments.
  // steps = [{edge, arcBefore, read}] ; the arc before an edge lies on the circle edge.i.
  function segments(el, steps, finalArc, s0, psi0) {
    const segs = [];
    let psi = psi0;
    for (const st of steps) {
      const e = st.edge, c = el[e.i];
      segs.push({ type: 'arc', elem: e.i, cx: c.x, cy: c.y, r: c.r, s: e.si, psi0: psi, len: st.arcBefore, read: st.read });
      segs.push({ type: 'line', p: e.p, q: e.q, psi: e.psi, len: e.len });
      psi = e.psi;
    }
    segs.push({ type: 'arc', elem: 0, cx: el[0].x, cy: el[0].y, r: el[0].r, s: s0, psi0: psi, len: finalArc, read: false });
    return segs;
  }

  const total = (segs) => segs.reduce((a, g) => a + g.len, 0);

  // Shortest viable path in the whole tangent graph, over all visiting orders (Problem 11 restricted
  // to the tangent graph): Dijkstra over (last tangent, set of sensors already read).
  function optimal(field, R, start) {
    const el = build(field, R), out = graph(el), n = field.sensors.length;
    const full = (1 << n) - 1, E = [];
    for (let i = 0; i < el.length; i++) for (let o = 0; o < 2; o++) for (const e of out[i][o]) { e.k = E.length; E.push(e); }
    const size = E.length * (full + 1);
    const dist = new Float64Array(size).fill(Infinity), prev = new Int32Array(size).fill(-1);
    const readAt = new Uint8Array(size), done = new Uint8Array(size);
    const Q = heap(), s0 = start.s, psi0 = x0Heading(start);
    let best = Infinity, bestState = -1;
    for (const e of out[0][id(s0)]) {
      const d = el[0].r * sweep(s0, psi0, e.psi) + e.len, st = e.k * (full + 1);
      if (d < dist[st]) { dist[st] = d; Q.push(d, st); }
    }
    while (Q.size()) {
      const [d, st] = Q.pop();
      if (d >= best) break;
      if (done[st]) continue;
      done[st] = 1;
      const e = E[(st / (full + 1)) | 0], mask = st % (full + 1), j = e.j, c = el[j];
      if (j === 0 && e.sj === s0 && mask === full) {
        const t = d + c.r * sweep(s0, e.psi, psi0);
        if (t < best) { best = t; bestState = st; }
      }
      const bit = c.kind === 'node' && j > 0 ? 1 << (j - 1) : 0;
      for (const f of out[j][id(e.sj)]) {
        const part = c.r * sweep(e.sj, e.psi, f.psi);
        for (let read = 0; read <= (bit && !(mask & bit) ? 1 : 0); read++) {
          const arc = read ? adjusted(part, c.r, c.need) : part;
          const nst = f.k * (full + 1) + (read ? mask | bit : mask), nd = d + arc + f.len;
          if (nd < dist[nst] - 1e-12) { dist[nst] = nd; prev[nst] = st; readAt[nst] = read; Q.push(nd, nst); }
        }
      }
    }
    if (bestState < 0) return null;
    const chain = [];
    for (let st = bestState; st >= 0; st = prev[st]) chain.push(st);
    chain.reverse();
    const steps = [], order = [];
    let psi = psi0;
    chain.forEach((st, k) => {
      const e = E[(st / (full + 1)) | 0], c = el[e.i];
      const part = c.r * sweep(e.si, psi, e.psi), read = k > 0 && !!readAt[st];
      steps.push({ edge: e, arcBefore: read ? adjusted(part, c.r, c.need) : part, read });
      if (read) order.push(e.i);
      psi = e.psi;
    });
    const last = E[(chain[chain.length - 1] / (full + 1)) | 0];
    const segs = segments(el, steps, el[0].r * sweep(s0, last.psi, psi0), s0, psi0);
    return { length: total(segs), search: best, segs, order, el };
  }

  // Shortest route between two visiting circles with given orientations, passing only obstacle
  // boundaries in between. Returns {len, via: [obstacle indices]} or null.
  function route(el, out, a, sa, b, sb) {
    const Q = heap(), seen = new Set();
    for (const e of out[a][id(sa)]) if (e.j === b ? e.sj === sb : el[e.j].kind === 'obs') Q.push(e.len, [e, []]);
    while (Q.size()) {
      const [d, [e, via]] = Q.pop();
      if (e.j === b) return { len: d, via };
      const key = `${e.i},${e.si},${e.j},${e.sj}`;
      if (seen.has(key)) continue;
      seen.add(key);
      const c = el[e.j];
      for (const f of out[e.j][id(e.sj)]) {
        if (!(f.j === b ? f.sj === sb : el[f.j].kind === 'obs')) continue;
        Q.push(d + c.r * sweep(e.sj, e.psi, f.psi) + f.len, [f, [...via, e.j]]);
      }
    }
    return null;
  }

  // Exact asymmetric TSP by Held-Karp; node 0 is the start.
  function atsp(w) {
    const n = w.length - 1;
    if (n === 0) return [0];
    const D = Array.from({ length: 1 << n }, () => new Array(n).fill(Infinity));
    const P = Array.from({ length: 1 << n }, () => new Array(n).fill(-1));
    for (let j = 0; j < n; j++) D[1 << j][j] = w[0][j + 1];
    for (let m = 1; m < 1 << n; m++) for (let j = 0; j < n; j++) {
      if (D[m][j] === Infinity) continue;
      for (let k = 0; k < n; k++) {
        if (m & (1 << k)) continue;
        const v = D[m][j] + w[j + 1][k + 1], nm = m | (1 << k);
        if (v < D[nm][k]) { D[nm][k] = v; P[nm][k] = j; }
      }
    }
    let m = (1 << n) - 1, best = Infinity, j = -1;
    for (let k = 0; k < n; k++) if (D[m][k] + w[k + 1][0] < best) { best = D[m][k] + w[k + 1][0]; j = k; }
    if (j < 0) return null;
    const order = [];
    while (j >= 0) { order.push(j + 1); const p = P[m][j]; m ^= 1 << j; j = p; }
    order.push(0);
    return order.reverse();
  }

  // The SVPP algorithm (Algorithms 1 and 2): visiting order from a directed TSP, blocking obstacles
  // inserted into the order, then a layered shortest-path search over the orientations.
  function svpp(field, R, start) {
    const el = build(field, R), out = graph(el), N = field.sensors.length + 1;
    const routes = [], w = [];
    for (let a = 0; a < N; a++) {
      w.push([]); routes.push([]);
      for (let b = 0; b < N; b++) {
        if (a === b) { w[a].push(0); routes[a].push(null); continue; }
        const all = [];
        for (const sa of [1, -1]) for (const sb of [1, -1]) { const r = route(el, out, a, sa, b, sb); if (r) all.push(r); }
        if (!all.length) { w[a].push(Infinity); routes[a].push(null); continue; }
        w[a].push(all.reduce((s, r) => s + r.len, 0) / all.length + el[b].need);
        routes[a].push(all.reduce((m, r) => (r.len < m.len ? r : m)));
      }
    }
    const tsp = atsp(w);
    if (!tsp) return null;
    // The averaged weights are symmetric, so an order and its reverse have the same total.
    // Run the layered search for both and keep the shorter path.
    const reverse = [0, ...tsp.slice(1).reverse()];
    const a = layered(el, out, routes, tsp, start), b = layered(el, out, routes, reverse, start);
    if (!a || !b) return a || b;
    return b.length < a.length - 1e-9 ? b : a;
  }

  // Obstacle insertion and layered search for one visiting order.
  function layered(el, out, routes, order, start) {
    const seq = [];
    order.forEach((a, k) => {
      const b = order[(k + 1) % order.length];
      seq.push(a, ...(routes[a][b] ? routes[a][b].via : []));
    });
    seq.push(0);
    // layered search: state = tangent arriving at seq[layer]
    const s0 = start.s, psi0 = x0Heading(start);
    let layer = out[0][id(s0)].filter((e) => e.j === seq[1])
      .map((e) => ({ e, d: el[0].r * sweep(s0, psi0, e.psi) + e.len, from: null, arc: el[0].r * sweep(s0, psi0, e.psi), read: false }));
    for (let k = 1; k < seq.length - 1; k++) {
      const next = new Map(), c = el[seq[k]];
      const read = c.kind === 'node' && seq[k] > 0;
      for (const cur of layer) {
        for (const f of out[seq[k]][id(cur.e.sj)]) {
          if (f.j !== seq[k + 1]) continue;
          const part = c.r * sweep(cur.e.sj, cur.e.psi, f.psi);
          const arc = read ? adjusted(part, c.r, c.need) : part;
          const d = cur.d + arc + f.len, key = `${f.si},${f.sj}`;
          if (!next.has(key) || d < next.get(key).d) next.set(key, { e: f, d, from: cur, arc, read });
        }
      }
      layer = [...next.values()];
    }
    let best = null, len = Infinity;
    for (const c of layer) {
      if (c.e.sj !== s0) continue;
      const t = c.d + el[0].r * sweep(s0, c.e.psi, psi0);
      if (t < len) { len = t; best = c; }
    }
    if (!best) return null;
    const steps = [];
    for (let c = best; c; c = c.from) steps.push({ edge: c.e, arcBefore: c.arc, read: c.read });
    steps.reverse();
    const segs = segments(el, steps, el[0].r * sweep(s0, best.e.psi, psi0), s0, psi0);
    return { length: total(segs), search: len, segs, order: order.slice(1), el };
  }

  // Pose at arc length u along the path.
  function poseAt(segs, u) {
    let rem = u;
    for (let k = 0; k < segs.length; k++) {
      const g = segs[k];
      if (rem <= g.len || k === segs.length - 1) {
        const d = Math.max(0, Math.min(rem, g.len));
        if (g.type === 'line') return { x: g.p.x + d * Math.cos(g.psi), y: g.p.y + d * Math.sin(g.psi), th: g.psi, seg: g };
        const th = g.psi0 + g.s * d / g.r;
        return { x: g.cx + g.s * g.r * Math.sin(th), y: g.cy - g.s * g.r * Math.cos(th), th, seg: g };
      }
      rem -= g.len;
    }
    return null;
  }

  // Assumption 3.2: elements may not intersect.
  function disjoint(field, R) {
    const el = build(field, R);
    for (let i = 0; i < el.length; i++) for (let j = i + 1; j < el.length; j++) {
      if (Math.hypot(el[i].x - el[j].x, el[i].y - el[j].y) <= el[i].r + el[j].r + 1e-6) return false;
    }
    return true;
  }

  return { build, tangent, graph, optimal, svpp, poseAt, disjoint, adjusted, x0Heading };
})();
