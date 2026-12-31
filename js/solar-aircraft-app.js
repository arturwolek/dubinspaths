// Solar-powered aircraft page. Plan view with x to the right and y up.
(function () {
  const S = SolarAircraft, $ = (id) => document.getElementById(id), D = Math.PI / 180;
  const canvas = $('canvas'), ctx = canvas.getContext('2d');
  const chart = $('history'), hx = chart.getContext('2d');
  let goal = { x: 700, y: 1300 }, sol = null, path = [], view = null, drag = false, timer = null;

  const problem = () => ({
    start: { x: 0, y: 0, th: +$('th0').value * D }, goal: { x: goal.x, y: goal.y, th: +$('th1').value * D },
    a: +$('az').value * D, e: +$('el').value * D, power: +$('psd').value * S.AIRCRAFT.S,
    TM: +$('tm').value, n: +$('n').value,
  });
  function labels() {
    $('gx').value = goal.x; $('gy').value = goal.y;
    const units = { gx: ' m', gy: ' m', th0: ' deg', th1: ' deg', az: ' deg', el: ' deg', psd: ' W/m2', tm: ' s' };
    for (const id in units) $(id + '-val').textContent = $(id).value + units[id];
    const q = problem();
    $('pr-out').textContent = S.powerRatio(q.power, q.e).toFixed(2);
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
      const all = [{ x: 0, y: 0 }, goal, ...path];
      const xs = all.map((p) => p.x), ys = all.map((p) => p.y);
      const k = Math.min(r.width / ((Math.max(...xs) - Math.min(...xs)) * 1.2 + 300), r.height / ((Math.max(...ys) - Math.min(...ys)) * 1.15 + 300));
      view = { k, cx: (Math.max(...xs) + Math.min(...xs)) / 2, cy: (Math.max(...ys) + Math.min(...ys)) / 2 };
    }
    view.map = (x, y) => [r.width / 2 + (x - view.cx) * view.k, r.height / 2 - (y - view.cy) * view.k];
    ctx.font = '12px serif'; ctx.fillStyle = '#666666';
    for (let v = -6000; v <= 6000; v += 500) {
      const x = view.map(v, 0)[0], y = view.map(0, v)[1];
      line(ctx, [[x, 0], [x, r.height]], v ? '#e2e2e2' : '#999999', 1);
      line(ctx, [[0, y], [r.width, y]], v ? '#e2e2e2' : '#999999', 1);
      ctx.fillText(v, x + 2, r.height - 4); ctx.fillText(v, 3, y - 3);
    }
    if (path.length) {
      line(ctx, path.map((p) => view.map(p.x, p.y)), '#a4450f', 3);
      // a dot every 20 s, as in the figures of the paper
      ctx.fillStyle = '#a4450f';
      for (let t = 0, i = 0; t <= sol.tf + 1e-6; t += 20) {
        while (i < path.length - 2 && path[i + 1].t < t) i++;
        const a = path[i], b = path[i + 1], f = Math.max(0, Math.min(1, (t - a.t) / Math.max(1e-9, b.t - a.t)));
        const p = view.map(a.x + f * (b.x - a.x), a.y + f * (b.y - a.y));
        ctx.beginPath(); ctx.arc(p[0], p[1], 3.5, 0, 2 * Math.PI); ctx.fill();
      }
    }
    const arrow = (x, y, th, color) => {
      const a = view.map(x, y);
      line(ctx, [a, [a[0] + 24 * Math.cos(th), a[1] - 24 * Math.sin(th)]], color, 3);
      ctx.fillStyle = color; ctx.beginPath(); ctx.arc(a[0], a[1], 6, 0, 2 * Math.PI); ctx.fill();
    };
    arrow(0, 0, q.start.th, '#2e6b30');
    arrow(goal.x, goal.y, q.goal.th, '#0b5394');
    // direction toward the sun
    const c = [r.width - 46, 46], tip = [c[0] + 30 * Math.cos(q.a), c[1] - 30 * Math.sin(q.a)];
    line(ctx, [c, tip], '#c98a00', 2);
    ctx.fillStyle = '#c98a00'; ctx.beginPath(); ctx.arc(tip[0], tip[1], 6, 0, 2 * Math.PI); ctx.fill();
    ctx.fillText('sun azimuth', r.width - 82, 92);
  }
  function drawHistory() {
    const r = fit(chart, hx);
    if (!sol) return;
    const h = (r.height - 44) / 2, T = sol.tf;
    hx.font = '12px serif';
    const panel = (top, f, lo, hi, label, color) => {
      const map = (t, v) => [52 + (r.width - 62) * t / T, top + h - h * (v - lo) / (hi - lo)];
      line(hx, [map(0, hi), map(0, lo), map(T, lo)], '#888888', 1);
      if (lo < 0 && hi > 0) line(hx, [map(0, 0), map(T, 0)], '#bbbbbb', 1, [4, 4]);
      const pts = [];
      for (const g of sol.segs) pts.push(map(g.t, f(g)), map(g.t + g.dt, f(g)));
      line(hx, pts, color, 2);
      hx.fillStyle = '#444444';
      hx.fillText(hi.toFixed(1), 6, top + 10); hx.fillText(lo.toFixed(1), 6, top + h);
      hx.fillText(label, 58, top + 10);
    };
    const bank = sol.segs.map((g) => g.phi / D), speed = sol.segs.map((g) => g.V);
    const lo = Math.min(0, ...bank), hi = Math.max(0, ...bank);
    panel(6, (g) => g.phi / D, lo - 0.1, hi + 0.1, 'bank angle (deg)', '#a4450f');
    panel(h + 22, (g) => g.V, Math.min(...speed) - 0.5, Math.max(...speed) + 0.5, 'speed (m/s)', '#0b5394');
    hx.fillStyle = '#444444';
    hx.fillText('time from 0 to ' + T.toFixed(1) + ' s', r.width - 150, r.height - 4);
  }
  function draw() {
    labels(); drawPlan(); drawHistory();
    $('tf-out').textContent = sol ? sol.tf.toFixed(1) + ' s' : 'none';
    $('et-out').textContent = sol ? sol.energy.toFixed(0) + ' J' : 'none';
    $('ein-out').textContent = sol ? sol.ein.toFixed(0) + ' J' : 'none';
    $('eout-out').textContent = sol ? sol.eout.toFixed(0) + ' J' : 'none';
  }
  function solve() {
    sol = S.solve(problem());
    path = sol ? S.sample(sol) : [];
    $('status').textContent = sol ? '' : 'No path to the goal was found within the allowed duration.';
    draw();
  }
  function schedule() {
    $('status').textContent = 'Computing...';
    sol = null; path = [];
    draw();
    clearTimeout(timer);
    timer = setTimeout(solve, 40);
  }
  for (const id of ['gx', 'gy', 'th0', 'th1', 'az', 'el', 'psd', 'tm']) {
    $(id).addEventListener('input', () => { if (id === 'gx') goal.x = +$(id).value; if (id === 'gy') goal.y = +$(id).value; labels(); });
    $(id).addEventListener('change', schedule);
  }
  $('n').addEventListener('change', schedule);
  function preset(th1, el) {
    for (const id of ['th0', 'az', 'psd', 'tm']) $(id).value = $(id).defaultValue;
    goal = { x: 700, y: 1300 }; $('th1').value = th1; $('el').value = el; schedule();
  }
  $('fig1').addEventListener('click', () => preset(180, 45));
  $('fig2').addEventListener('click', () => preset(61, 0));

  const at = (e) => { const r = canvas.getBoundingClientRect(); return [e.clientX - r.left, e.clientY - r.top]; };
  canvas.addEventListener('pointerdown', (e) => {
    const g = view.map(goal.x, goal.y), p = at(e);
    if (Math.hypot(p[0] - g[0], p[1] - g[1]) < 22) { drag = true; sol = null; path = []; canvas.setPointerCapture(e.pointerId); }
  });
  canvas.addEventListener('pointermove', (e) => {
    if (!drag) return;
    const p = at(e), r = canvas.getBoundingClientRect(), clamp = (v) => Math.max(-3000, Math.min(3000, Math.round(v / 50) * 50));
    goal = { x: clamp(view.cx + (p[0] - r.width / 2) / view.k), y: clamp(view.cy - (p[1] - r.height / 2) / view.k) };
    labels(); drawPlan();
  });
  canvas.addEventListener('pointerup', () => { if (drag) { drag = false; schedule(); } });
  canvas.style.touchAction = 'none';
  window.addEventListener('resize', draw);
  window.__solarApp = { solution: () => sol };
  schedule();
})();
