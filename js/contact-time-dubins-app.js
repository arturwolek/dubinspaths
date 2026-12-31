// Interactive view of the shortest viable path planner (see contact-time-dubins.js).
(() => {
  const $ = (id) => document.getElementById(id);
  const canvas = $('canvas'), ctx = canvas.getContext('2d');
  const W = 32, H = 24, START_PHI = Math.PI;
  const PRESETS = {
    five: { R: 1, delta: 8, base: [4, 4], sensors: [[10, 17, 1], [20, 19, 0.5], [28, 13, 2], [24, 4, 0.5], [13, 8, 1.5]], obstacles: [[14, 13, 2.6], [23, 11, 2.2]] },
    heavy: { R: 1, delta: 20, base: [4, 5], sensors: [[9, 18, 1], [22, 18, 1], [26, 6, 1], [14, 5, 1]], obstacles: [[16, 12, 3]] },
    blocked: { R: 1.2, delta: 4, base: [3, 12], sensors: [[16, 20, 1], [29, 12, 1], [16, 4, 1]], obstacles: [[10, 15.6, 2.4], [22, 8.4, 2.4], [16, 12, 2.5]] },
  };
  let field, sols = {}, clock = 0, last = null, drag = null;

  function load(key) {
    const p = PRESETS[key];
    field = {
      base: { x: p.base[0], y: p.base[1] },
      sensors: p.sensors.map(([x, y, w]) => ({ x, y, w })),
      obstacles: p.obstacles.map(([x, y, r]) => ({ x, y, r })),
    };
    $('turn-radius').value = p.R;
    $('contact-time').value = p.delta;
  }
  const radius = () => parseFloat($('turn-radius').value);
  const delta = () => parseFloat($('contact-time').value);
  const start = () => ({ phi: START_PHI, s: parseInt($('start-heading').value, 10) });
  const current = () => sols[$('method').value];

  const scale = () => canvas.clientWidth / W;
  const X = (x) => x * scale();
  const Y = (y) => (H - y) * scale();

  function circle(c, r, fill, stroke, dash) {
    ctx.beginPath(); ctx.arc(X(c.x), Y(c.y), r * scale(), 0, 2 * Math.PI);
    if (fill) { ctx.fillStyle = fill; ctx.fill(); }
    ctx.setLineDash(dash || []); ctx.strokeStyle = stroke; ctx.lineWidth = 1.2; ctx.stroke(); ctx.setLineDash([]);
  }
  function stroke(seg, color, lw) {
    const n = seg.type === 'line' ? 1 : Math.max(2, Math.ceil(Math.min(seg.len, 2 * Math.PI * seg.r) / 0.15));
    const len = seg.type === 'line' ? seg.len : Math.min(seg.len, 2 * Math.PI * seg.r);
    ctx.beginPath();
    for (let k = 0; k <= n; k++) {
      const p = ContactTour.poseAt([seg], (len * k) / n);
      if (k) ctx.lineTo(X(p.x), Y(p.y)); else ctx.moveTo(X(p.x), Y(p.y));
    }
    ctx.strokeStyle = color; ctx.lineWidth = lw; ctx.lineCap = 'round'; ctx.stroke();
  }
  function label(text, x, y) {
    ctx.fillStyle = '#222'; ctx.font = '600 13px serif'; ctx.textAlign = 'center'; ctx.textBaseline = 'middle';
    ctx.fillText(text, X(x), Y(y));
  }

  function draw() {
    const w = canvas.clientWidth, R = radius(), sol = current();
    ctx.fillStyle = '#fbfaf6'; ctx.fillRect(0, 0, w, (w * H) / W);
    field.obstacles.forEach((o) => circle(o, o.r, '#d9d4c7', '#8a8577'));
    [field.base, ...field.sensors].forEach((s, i) => {
      circle(s, R, null, '#8a8577', [4, 3]);
      ctx.fillStyle = i ? '#2b5d8a' : '#222';
      ctx.fillRect(X(s.x) - 4, Y(s.y) - 4, 8, 8);
      label(i ? String(i) : 'B', s.x + 0.55, s.y + 0.55);
    });
    if (!sol) return;
    sol.segs.forEach((g) => stroke(g, g.read ? '#a4440f' : '#2b5d8a', g.read ? 3.5 : 2));
    sol.segs.forEach((g) => {
      if (!g.read) return;
      const turns = Math.floor(g.len / (2 * Math.PI * g.r));
      if (turns > 0) label('+' + turns + '\u00d7', g.cx, g.cy - g.r - 0.55);
    });
    const p = ContactTour.poseAt(sol.segs, clock);
    ctx.save(); ctx.translate(X(p.x), Y(p.y)); ctx.rotate(-p.th); ctx.fillStyle = '#222';
    ctx.beginPath(); ctx.moveTo(10, 0); ctx.lineTo(-7, 6); ctx.lineTo(-3, 0); ctx.lineTo(-7, -6); ctx.fill(); ctx.restore();
  }

  function outputs() {
    const sol = current(), o = sols.optimal, v = sols.svpp;
    $('len-out').textContent = sol ? sol.length.toFixed(3) : 'no viable path found';
    $('order-out').textContent = sol ? 'B, ' + sol.order.filter((i) => i > 0).join(', ') + ', B' : '\u2013';
    $('svpp-out').textContent = v ? v.length.toFixed(3) : 'none';
    $('opt-out').textContent = o ? o.length.toFixed(3) : 'none';
    $('gap-out').textContent = o && v ? (100 * (v.length - o.length) / o.length).toFixed(2) + '%' : '\u2013';
  }

  function update() {
    const R = radius();
    $('turn-radius-val').textContent = R.toFixed(2);
    $('contact-time-val').textContent = delta().toFixed(1);
    field.sensors.forEach((s) => { s.need = s.w * delta(); });
    if (ContactTour.disjoint(field, R)) {
      sols = { svpp: ContactTour.svpp(field, R, start()), optimal: ContactTour.optimal(field, R, start()) };
      $('warn-out').textContent = '';
    } else {
      sols = {};
      $('warn-out').textContent = 'Circles overlap, which the method does not allow. Move them apart or reduce R.';
    }
    clock = 0;
    outputs(); draw();
  }

  function resize() {
    const dpr = window.devicePixelRatio || 1, w = canvas.clientWidth;
    canvas.style.height = (w * H) / W + 'px';
    canvas.width = Math.round(w * dpr); canvas.height = Math.round((w * H * dpr) / W);
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    draw();
  }

  function frame(now) {
    const sol = current();
    if (sol && last !== null && !drag && $('animate').checked) {
      clock = (clock + Math.min(0.05, (now - last) / 1000) * 6) % sol.length;
      draw();
    }
    last = now;
    requestAnimationFrame(frame);
  }

  const pos = (e) => {
    const b = canvas.getBoundingClientRect();
    return { x: (e.clientX - b.left) / scale(), y: H - (e.clientY - b.top) / scale() };
  };
  const items = () => [field.base, ...field.sensors, ...field.obstacles];
  function moveItem(item, x, y) {
    const old = { x: item.x, y: item.y };
    item.x = Math.max(1, Math.min(W - 1, x)); item.y = Math.max(1, Math.min(H - 1, y));
    if (!ContactTour.disjoint(field, radius())) { item.x = old.x; item.y = old.y; return false; }
    return true;
  }
  canvas.addEventListener('pointerdown', (e) => {
    const p = pos(e);
    drag = items().find((c) => Math.hypot(c.x - p.x, c.y - p.y) < (c.r || 1.1)) || null;
    if (drag) { canvas.setPointerCapture(e.pointerId); e.preventDefault(); }
  });
  canvas.addEventListener('pointermove', (e) => {
    if (!drag) return;
    const p = pos(e);
    if (moveItem(drag, p.x, p.y)) update();
  });
  canvas.addEventListener('pointerup', () => { drag = null; });
  canvas.addEventListener('pointercancel', () => { drag = null; });

  $('preset').addEventListener('change', () => { load($('preset').value); update(); });
  ['turn-radius', 'contact-time', 'start-heading'].forEach((id) => $(id).addEventListener('input', update));
  $('method').addEventListener('change', () => { clock = 0; outputs(); draw(); });
  $('reset-btn').addEventListener('click', () => { load($('preset').value); update(); });
  window.addEventListener('resize', resize);

  load('five'); resize(); update();
  requestAnimationFrame(frame);

  (window.__dubinsA11yMarkers = window.__dubinsA11yMarkers || []).push({
    canvas,
    getMarkers: () => items().map((c, i) => ({
      id: 'item' + i,
      label: i === 0 ? 'Base station' : i <= field.sensors.length ? 'Sensor ' + i : 'Obstacle ' + (i - field.sensors.length),
      step: 0.5, fineStep: 0.1, canRotate: false,
      screen: () => ({ x: X(c.x), y: Y(c.y) }), pos: () => c,
      move: (dx, dy) => { if (moveItem(c, c.x + dx, c.y + dy)) update(); },
    })),
  });
  if (window.DubinsA11y && window.DubinsA11y.flush) window.DubinsA11y.flush();
})();
