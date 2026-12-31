// Parafoil homing to a circle. Plots east to the right and north up.
(function () {
  const P = ParafoilCircleHoming, $ = id => document.getElementById(id);
  const canvas = $('canvas'), ctx = canvas.getContext('2d');
  const chart = $('history'), hx = chart.getContext('2d');
  let sols = [], paths = [], chosen = 0, view = null, drag = false, timer = null;

  const problem = () => ({
    a: +$('north').value, b: +$('east').value, R: +$('radius').value,
    psi0: +$('psi0').value * Math.PI / 180, alpha: +$('alpha').value,
  });
  function labels() {
    $('north-val').textContent = $('north').value + ' m';
    $('east-val').textContent = $('east').value + ' m';
    $('radius-val').textContent = $('radius').value + ' m';
    $('psi0-val').textContent = $('psi0').value + ' deg';
  }
  function fit(c, g) {
    const dpr = window.devicePixelRatio || 1, r = c.getBoundingClientRect();
    c.width = r.width * dpr; c.height = r.height * dpr;
    g.setTransform(dpr, 0, 0, dpr, 0, 0);
    g.clearRect(0, 0, r.width, r.height);
    return r;
  }
  function line(g, pts, color, width, dash) {
    g.strokeStyle = color; g.lineWidth = width; g.setLineDash(dash || []); g.beginPath();
    pts.forEach((p, i) => (i ? g.lineTo(p[0], p[1]) : g.moveTo(p[0], p[1])));
    g.stroke(); g.setLineDash([]);
  }
  function drawPlan() {
    const r = fit(canvas, ctx), q = problem();
    if (!drag || !view) {
      const all = [{ north: 0, east: 0 }, { north: q.a + q.R, east: q.b + q.R }, { north: q.a - q.R, east: q.b - q.R }];
      if (paths[chosen]) all.push(...paths[chosen]);
      const e = all.map(p => p.east), n = all.map(p => p.north);
      const ce = (Math.min(...e) + Math.max(...e)) / 2, cn = (Math.min(...n) + Math.max(...n)) / 2;
      const k = Math.min(r.width / ((Math.max(...e) - Math.min(...e)) * 1.15 + 40), r.height / ((Math.max(...n) - Math.min(...n)) * 1.15 + 40));
      view = { k, ce, cn };
    }
    view.map = (east, north) => [r.width / 2 + (east - view.ce) * view.k, r.height / 2 - (north - view.cn) * view.k];
    ctx.font = '12px serif'; ctx.fillStyle = '#666666';
    for (let v = -1000; v <= 1000; v += 50) {
      const x = view.map(v, 0)[0], y = view.map(0, v)[1];
      line(ctx, [[x, 0], [x, r.height]], v ? '#e2e2e2' : '#999999', 1);
      line(ctx, [[0, y], [r.width, y]], v ? '#e2e2e2' : '#999999', 1);
      if (v % 100 === 0) { ctx.fillText(v, x + 2, r.height - 4); ctx.fillText(v, 3, y - 3); }
    }
    ctx.fillText('east (m)', r.width - 52, r.height - 18); ctx.fillText('north (m)', 34, 14);
    const c = view.map(q.b, q.a);
    ctx.strokeStyle = '#2e6b30'; ctx.lineWidth = 2; ctx.beginPath(); ctx.arc(c[0], c[1], q.R * view.k, 0, 2 * Math.PI); ctx.stroke();
    ctx.fillStyle = '#2e6b30'; ctx.beginPath(); ctx.arc(c[0], c[1], 5, 0, 2 * Math.PI); ctx.fill();
    paths.forEach((p, i) => { if (i !== chosen && $('others').checked) line(ctx, p.map(s => view.map(s.east, s.north)), '#999999', 1.3, [5, 4]); });
    if (paths[chosen]) line(ctx, paths[chosen].map(s => view.map(s.east, s.north)), '#a4450f', 3);
    const s = view.map(0, 0), tip = [s[0] + 24 * Math.sin(q.psi0), s[1] - 24 * Math.cos(q.psi0)];
    line(ctx, [s, tip], '#0b5394', 3);
    ctx.fillStyle = '#0b5394'; ctx.beginPath(); ctx.arc(s[0], s[1], 5, 0, 2 * Math.PI); ctx.fill();
  }
  function drawHistory() {
    const r = fit(chart, hx), p = paths[chosen];
    if (!p) return;
    const T = p[p.length - 1].t, h = (r.height - 44) / 2;
    hx.font = '12px serif';
    const panel = (top, key, label, color) => {
      const m = Math.max(1e-9, ...p.map(s => Math.abs(s[key])));
      const map = (t, v) => [56 + (r.width - 66) * t / T, top + h / 2 - (h / 2) * v / m];
      line(hx, [map(0, 0), map(T, 0)], '#999999', 1);
      line(hx, p.map(s => map(s.t, s[key])), color, 2);
      hx.fillStyle = '#444444';
      hx.fillText(m.toPrecision(2), 4, top + 10); hx.fillText('-' + m.toPrecision(2), 4, top + h);
      hx.fillText(label, 60, top + 10);
    };
    panel(6, 'w', 'turn rate (rad/s)', '#0b5394');
    panel(h + 22, 'u', 'control u (brake deflection)', '#a4450f');
    hx.fillText('time t from 0 to ' + T.toFixed(1) + ' s', r.width - 160, r.height - 4);
  }
  function draw() {
    labels(); drawPlan(); drawHistory();
    const s = sols[chosen];
    $('time-out').textContent = s ? s.T.toFixed(1) + ' s (' + (P.PAPER.V * s.T).toFixed(0) + ' m)' : 'none';
    $('effort-out').textContent = s ? s.effort.toExponential(3) : 'none';
    $('cost-out').textContent = s ? s.cost.toExponential(3) : 'none';
    $('sense-out').textContent = s ? (s.sense > 0 ? 'clockwise' : 'counterclockwise') : 'none';
    $('res-out').textContent = s ? s.error.toExponential(1) : 'none';
  }
  function list() {
    const sel = $('solution');
    sel.textContent = '';
    sols.forEach((s, i) => {
      const o = document.createElement('option');
      o.value = i;
      o.textContent = (i + 1) + ': cost ' + s.cost.toExponential(3) + ', time ' + s.T.toFixed(1) + ' s';
      sel.appendChild(o);
    });
  }
  function solve() {
    sols = P.solve(problem()).slice(0, 6);
    paths = sols.map(s => P.sample(s, 400));
    chosen = 0;
    list();
    $('status').textContent = sols.length ? '' : 'The iteration did not converge for this input.';
    draw();
  }
  function schedule() {
    $('status').textContent = 'Computing...';
    sols = []; paths = [];
    draw();
    clearTimeout(timer);
    timer = setTimeout(solve, 40);
  }
  function setCase() {
    const c = P.CASES[+$('case').value];
    if (c) {
      $('north').value = c.a; $('east').value = c.b; $('radius').value = P.PAPER.R;
      $('psi0').value = Math.round(c.psi0 * 180 / Math.PI * 10) / 10;
    }
    schedule();
  }
  $('case').addEventListener('change', setCase);
  for (const id of ['north', 'east', 'radius', 'psi0']) {
    $(id).addEventListener('input', () => { $('case').value = 'custom'; labels(); });
    $(id).addEventListener('change', schedule);
  }
  $('alpha').addEventListener('change', schedule);
  $('solution').addEventListener('change', () => { chosen = +$('solution').value; draw(); });
  $('others').addEventListener('change', draw);
  $('reset-btn').addEventListener('click', () => { $('case').value = '0'; $('alpha').value = '0.0001'; setCase(); });

  const at = e => { const r = canvas.getBoundingClientRect(); return [e.clientX - r.left, e.clientY - r.top]; };
  canvas.addEventListener('pointerdown', e => {
    const q = problem(), c = view.map(q.b, q.a), p = at(e);
    if (Math.hypot(p[0] - c[0], p[1] - c[1]) < 22) { drag = true; sols = []; paths = []; canvas.setPointerCapture(e.pointerId); }
  });
  canvas.addEventListener('pointermove', e => {
    if (!drag) return;
    const p = at(e), r = canvas.getBoundingClientRect(), clamp = v => Math.max(-400, Math.min(400, Math.round(v / 5) * 5));
    $('east').value = clamp(view.ce + (p[0] - r.width / 2) / view.k);
    $('north').value = clamp(view.cn - (p[1] - r.height / 2) / view.k);
    $('case').value = 'custom';
    labels(); drawPlan();
  });
  canvas.addEventListener('pointerup', () => { if (drag) { drag = false; schedule(); } });
  canvas.style.touchAction = 'none';
  window.addEventListener('resize', draw);
  window.__parafoilCircleApp = { solutions: () => sols };
  setCase();
})();
