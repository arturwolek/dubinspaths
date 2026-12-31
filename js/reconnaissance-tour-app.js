// Inspection tour at constant altitude: visibility polygons, Halton entry poses on
// their boundaries, and a tour that visits one pose per polygon (Obermeyer, Oberlin,
// and Darbha, 2012). The tour is solved by dynamic programming over target subsets.
(function () {
  const $ = id => document.getElementById(id);
  const canvas = $('tour-canvas'), ctx = canvas.getContext('2d');
  const TAU = 2 * Math.PI, HALF = 420;
  const box = (x, y, w, d, h) => ({ x0: x - w / 2, x1: x + w / 2, y0: y - d / 2, y1: y + d / 2, h });

  const PRESETS = {
    blocks: {
      targets: [[-220, -170], [190, -200], [230, 130], [-20, 230], [-240, 110]],
      buildings: [box(-220, -130, 90, 40, 110), box(-175, -185, 40, 80, 90), box(145, -200, 40, 100, 120),
        box(195, -155, 70, 40, 75), box(230, 90, 100, 40, 100), box(-20, 190, 110, 40, 130),
        box(25, 240, 40, 60, 80), box(-195, 115, 40, 110, 115), box(0, 0, 90, 90, 140)],
    },
    courtyards: {
      targets: [[-190, -150], [190, -150], [190, 160], [-190, 160]],
      buildings: [box(-245, -150, 40, 120, 100), box(-190, -210, 120, 40, 100), box(-135, -150, 30, 50, 100),
        box(190, -95, 130, 40, 110), box(245, -165, 40, 100, 110), box(190, 105, 130, 40, 90),
        box(135, 170, 40, 90, 90), box(-190, 215, 130, 40, 120), box(-135, 150, 40, 80, 120)],
    },
    street: {
      targets: [[-250, 0], [-120, 0], [10, 0], [140, 0], [260, 0]],
      buildings: [box(-185, 55, 80, 60, 120), box(-55, 55, 80, 60, 90), box(75, 55, 80, 60, 130), box(200, 55, 70, 60, 100),
        box(-185, -55, 80, 60, 100), box(-55, -55, 80, 60, 130), box(75, -55, 80, 60, 90), box(200, -55, 70, 60, 120)],
    },
  };

  let scene, result = null, drag = null, queued = false;
  function loadPreset() {
    const p = PRESETS[$('tour-preset').value];
    scene = { targets: p.targets.map(([x, y]) => ({ x, y, z: 0 })), buildings: p.buildings.map(b => ({ ...b })) };
  }
  const val = id => parseFloat($(id).value);

  // Halton sequence in the given base.
  function halton(k, base) {
    let f = 1, r = 0;
    while (k > 0) { f /= base; r += f * (k % base); k = Math.floor(k / base); }
    return r;
  }

  // An entry pose lies on a polygon boundary and heads into the polygon or along it.
  function entryPoses(polys, n) {
    const edges = [];
    let total = 0;
    polys.forEach((poly, i) => poly.forEach((a, k) => {
      const b = poly[(k + 1) % poly.length], len = Math.hypot(b.x - a.x, b.y - a.y);
      if (len < 1e-6) return;
      edges.push({ i, a, b, len, from: total });
      total += len;
    }));
    const poses = polys.map(() => []);
    const at = (s, turn) => {
      const e = edges.find(q => s < q.from + q.len) || edges[edges.length - 1];
      const f = (s - e.from) / e.len, th = Math.atan2(e.b.y - e.a.y, e.b.x - e.a.x);
      // The boundary runs counterclockwise, so the interior is to the left.
      poses[e.i].push({ x: e.a.x + f * (e.b.x - e.a.x), y: e.a.y + f * (e.b.y - e.a.y), th: th + turn * Math.PI });
    };
    for (let k = 1; k <= n; k++) at(halton(k, 2) * total, halton(k, 3));
    // A short polygon can receive no sample; it is given one at its own midpoint.
    poses.forEach((list, i) => {
      if (list.length) return;
      const own = edges.filter(e => e.i === i);
      at((own[0].from + own[own.length - 1].from + own[own.length - 1].len) / 2, 0.5);
    });
    return poses;
  }

  // Shortest closed tour with one pose from each cluster.
  function solve(clusters, r) {
    const nodes = [];
    clusters.forEach((list, c) => list.forEach(q => nodes.push({ ...q, c })));
    const n = clusters.length, m = nodes.length, full = (1 << n) - 1;
    const cost = new Float64Array(m * m).fill(Infinity);
    for (let u = 0; u < m; u++) for (let v = 0; v < m; v++) {
      if (nodes[u].c !== nodes[v].c) cost[u * m + v] = DubinsCore.shortestPath(nodes[u], nodes[v], r).length;
    }
    // The tour is started in the cluster with the fewest poses.
    let first = 0;
    clusters.forEach((list, c) => { if (list.length < clusters[first].length) first = c; });
    let best = { length: Infinity, order: [] };
    const d = new Float64Array((full + 1) * m), prev = new Int32Array((full + 1) * m);
    nodes.forEach((start, s) => {
      if (start.c !== first) return;
      d.fill(Infinity);
      d[(1 << first) * m + s] = 0;
      for (let mask = 1 << first; mask <= full; mask++) {
        if (!(mask & (1 << first))) continue;
        for (let u = 0; u < m; u++) {
          const du = d[mask * m + u];
          if (du >= best.length) continue;
          for (let v = 0; v < m; v++) {
            const bit = 1 << nodes[v].c;
            if (mask & bit) continue;
            const t = du + cost[u * m + v], j = (mask | bit) * m + v;
            if (t < d[j]) { d[j] = t; prev[j] = u; }
          }
        }
      }
      for (let u = 0; u < m; u++) {
        const L = d[full * m + u] + cost[u * m + s];
        if (L >= best.length) continue;
        const order = [];
        for (let mask = full, v = u; v !== s;) { order.unshift(v); const p = prev[mask * m + v]; mask &= ~(1 << nodes[v].c); v = p; }
        order.unshift(s);
        best = { length: L, order: order.map(k => nodes[k]) };
      }
    });
    return best;
  }

  function compute() {
    const h = val('tour-alt'), range = val('tour-range'), r = val('tour-radius'), n = val('tour-samples');
    $('tour-alt-val').textContent = h + ' m';
    $('tour-range-val').textContent = range + ' m';
    $('tour-radius-val').textContent = r + ' m';
    $('tour-samples-val').textContent = n;
    const polys = [], ids = [];
    scene.targets.forEach((t, i) => {
      const poly = DubinsAirplaneTSP.computeVisibilitySlice(t, h, scene.buildings, 0, 1e4, range, 0, 'gimbal', 0, 180);
      if (poly.length && DubinsAirplaneTSP.polygonArea(poly) > 1) { polys.push(poly); ids.push(i); }
    });
    result = { polys, ids, poses: [], tour: null };
    if (polys.length > 1) {
      result.poses = entryPoses(polys, n);
      result.tour = solve(result.poses, r);
      result.r = r;
    }
    const unseen = scene.targets.length - polys.length;
    $('tour-length').textContent = result.tour ? result.tour.length.toFixed(0) + ' m' : '\u2013';
    $('tour-order').textContent = result.tour ? result.tour.order.map(q => 'T' + (ids[q.c] + 1)).join(' \u2192 ') : '\u2013';
    $('tour-note').textContent = unseen ? unseen + ' target(s) cannot be seen from this altitude with this range and are left out.' : '';
    draw();
  }
  function update() {
    if (queued) return;
    queued = true;
    requestAnimationFrame(() => { queued = false; compute(); });
  }

  const css = name => getComputedStyle(document.documentElement).getPropertyValue(name).trim();
  function size() { return canvas.clientWidth; }
  const px = x => (x + HALF) / (2 * HALF) * size(), py = y => (HALF - y) / (2 * HALF) * size();

  function draw() {
    const s = size(), dpr = window.devicePixelRatio || 1;
    if (!s) return;
    canvas.width = canvas.height = Math.round(s * dpr);
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, s, s);
    const ink = css('--ink') || '#222', accent = css('--accent') || '#a4450f', blue = css('--accent2') || '#1d5f99';
    const trace = pts => { ctx.beginPath(); pts.forEach((p, k) => ctx[k ? 'lineTo' : 'moveTo'](px(p.x), py(p.y))); };
    ctx.lineWidth = 1.4;
    result.polys.forEach(poly => {
      trace(poly); ctx.closePath();
      ctx.fillStyle = 'rgba(15,118,110,0.18)'; ctx.fill();
      ctx.strokeStyle = '#0f766e'; ctx.stroke();
    });
    ctx.font = '12px Times New Roman, serif';
    ctx.textAlign = 'center';
    scene.buildings.forEach(b => {
      const x = px(b.x0), y = py(b.y1), w = px(b.x1) - x, d = py(b.y0) - y;
      ctx.fillStyle = 'rgba(128,128,128,0.55)'; ctx.fillRect(x, y, w, d);
      ctx.fillStyle = ink; ctx.fillText(b.h + ' m', x + w / 2, y + d / 2 + 4);
    });
    if ($('tour-show').checked) {
      ctx.strokeStyle = blue; ctx.lineWidth = 1;
      result.poses.flat().forEach(q => {
        ctx.beginPath(); ctx.arc(px(q.x), py(q.y), 2, 0, TAU); ctx.fillStyle = blue; ctx.fill();
        ctx.beginPath(); ctx.moveTo(px(q.x), py(q.y)); ctx.lineTo(px(q.x) + 9 * Math.cos(q.th), py(q.y) - 9 * Math.sin(q.th)); ctx.stroke();
      });
    }
    if (result.tour) {
      const order = result.tour.order;
      order.forEach((a, k) => {
        const b = order[(k + 1) % order.length], path = DubinsCore.shortestPath(a, b, result.r);
        const pts = DubinsCore.samplePath(a, path.word, path.tpq, result.r, 4);
        trace(pts); ctx.strokeStyle = accent; ctx.lineWidth = 2.5; ctx.stroke();
        const mid = pts[Math.floor(pts.length / 2)];
        ctx.save(); ctx.translate(px(mid.x), py(mid.y)); ctx.rotate(-mid.th);
        ctx.beginPath(); ctx.moveTo(7, 0); ctx.lineTo(-5, 5); ctx.lineTo(-5, -5); ctx.closePath();
        ctx.fillStyle = accent; ctx.fill(); ctx.restore();
        ctx.beginPath(); ctx.arc(px(a.x), py(a.y), 4.5, 0, TAU); ctx.fillStyle = '#fff'; ctx.fill(); ctx.stroke();
      });
    }
    scene.targets.forEach((t, i) => {
      ctx.beginPath(); ctx.arc(px(t.x), py(t.y), 6, 0, TAU); ctx.fillStyle = blue; ctx.fill();
      ctx.fillStyle = ink; ctx.fillText('T' + (i + 1), px(t.x), py(t.y) - 9);
    });
  }

  function world(e) {
    const rect = canvas.getBoundingClientRect();
    return { x: (e.clientX - rect.left) / rect.width * 2 * HALF - HALF, y: HALF - (e.clientY - rect.top) / rect.height * 2 * HALF };
  }
  const inside = (p, b) => p.x >= b.x0 && p.x <= b.x1 && p.y >= b.y0 && p.y <= b.y1;
  canvas.addEventListener('pointerdown', e => {
    const p = world(e);
    const target = scene.targets.find(t => Math.hypot(t.x - p.x, t.y - p.y) < 20);
    const building = !target && scene.buildings.find(b => inside(p, b));
    if (!target && !building) return;
    drag = { target, building, last: p };
    canvas.setPointerCapture(e.pointerId);
  });
  canvas.addEventListener('pointermove', e => {
    if (!drag) return;
    const p = world(e), dx = p.x - drag.last.x, dy = p.y - drag.last.y;
    drag.last = p;
    if (drag.target) { drag.target.x += dx; drag.target.y += dy; }
    else { const b = drag.building; b.x0 += dx; b.x1 += dx; b.y0 += dy; b.y1 += dy; }
    update();
  });
  ['pointerup', 'pointercancel'].forEach(t => canvas.addEventListener(t, () => { drag = null; }));
  $('tour-preset').addEventListener('change', () => { loadPreset(); update(); });
  ['tour-alt', 'tour-range', 'tour-radius', 'tour-samples'].forEach(id => $(id).addEventListener('input', update));
  $('tour-show').addEventListener('change', draw);
  $('tour-reset').addEventListener('click', () => { loadPreset(); update(); });
  window.addEventListener('resize', () => { if (result) draw(); });
  new ResizeObserver(() => { if (result) draw(); }).observe(canvas);
  loadPreset();
  compute();
})();
