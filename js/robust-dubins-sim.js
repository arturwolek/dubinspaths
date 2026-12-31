// Closed-loop tracking of the nominal and inflated-radius paths in a
// disturbance that changes with position and time, with |w| <= eps.
// The look-ahead steering law is illustrative and is not the law used in the paper.
const RobustSim = (() => {
  const HALF = 6, DT = 0.02, LOOKAHEAD = 0.5;

  // Small seeded generator so that a disturbance can be replayed.
  function random(seed) {
    let a = seed >>> 0;
    return () => {
      a = (a + 0x6D2B79F5) | 0;
      let t = Math.imul(a ^ (a >>> 15), 1 | a);
      t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
      return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
    };
  }

  // Direction and magnitude are sums of slow sinusoids in (x, y, t).
  function field(seed, eps) {
    const rnd = random(seed);
    const wave = () => ({
      kx: (rnd() - 0.5) * 0.7, ky: (rnd() - 0.5) * 0.7,
      om: (rnd() < 0.5 ? -1 : 1) * (0.25 + 0.5 * rnd()), ph: 2 * Math.PI * rnd(),
    });
    const value = (w, x, y, t) => Math.sin(w.kx * x + w.ky * y + w.om * t + w.ph);
    const a = wave(), b = wave(), c = wave(), base = 2 * Math.PI * rnd();
    return (x, y, t) => {
      const dir = base + 1.6 * value(a, x, y, t) + 1.2 * value(b, x, y, t);
      const mag = eps * (0.65 + 0.35 * value(c, x, y, t));  // between 0.3 eps and eps
      return { x: mag * Math.cos(dir), y: mag * Math.sin(dir) };
    };
  }

  // Unit airspeed and turn rate limit 1/r. The vehicle steers its ground
  // velocity toward a point a fixed distance ahead on the path and stops when
  // it reaches the end of the path.
  function track(path, start, r, w) {
    const s = [0];
    for (let i = 1; i < path.length; i++) s.push(s[i - 1] + Math.hypot(path[i].x - path[i - 1].x, path[i].y - path[i - 1].y));
    const L = s[s.length - 1], end = path[path.length - 1], before = path[path.length - 2] || end;
    const ex = end.x - before.x, ey = end.y - before.y;
    let x = start.x, y = start.y, psi = start.th, near = 0;
    const out = [{ x, y, psi }];
    for (let n = 0; n < (3 * L + 10) / DT; n++) {
      // Closest path point, searched forward only so that loops are followed in order.
      let best = Infinity, at = near;
      for (let i = near; i < path.length && s[i] <= s[near] + 2 * LOOKAHEAD; i++) {
        const d = Math.hypot(path[i].x - x, path[i].y - y);
        if (d < best) { best = d; at = i; }
      }
      near = at;
      if (near >= path.length - 2 && (x - end.x) * ex + (y - end.y) * ey >= 0) break;
      let j = near;
      while (j < path.length - 1 && s[j] < s[near] + LOOKAHEAD) j++;
      let tx = path[j].x, ty = path[j].y;
      const short = s[near] + LOOKAHEAD - s[j];  // extend past the end along the final tangent
      if (j === path.length - 1 && short > 0) {
        const m = Math.hypot(ex, ey) || 1;
        tx += short * ex / m; ty += short * ey / m;
      }
      const d = w(x, y, n * DT), vx = Math.cos(psi) + d.x, vy = Math.sin(psi) + d.y;
      const eta = Math.atan2(vx * (ty - y) - vy * (tx - x), vx * (tx - x) + vy * (ty - y));
      const cmd = Math.abs(eta) > Math.PI / 2 ? Math.sign(eta) / r : 2 * Math.hypot(vx, vy) * Math.sin(eta) / LOOKAHEAD;
      psi += Math.max(-1 / r, Math.min(1 / r, cmd)) * DT;
      x += vx * DT; y += vy * DT;
      out.push({ x, y, psi });
    }
    return { states: out, error: Math.hypot(x - end.x, y - end.y) };
  }

  // ---------- page interface ----------
  let canvas, ctx, runs = [], wind = null, seed = 1, t = 0, frame = 0, last = null, data = null;

  const width = () => canvas.getBoundingClientRect().width;
  const toScreen = (x, y) => ({ x: width() / 2 + x * width() / (2 * HALF), y: width() / 2 - y * width() / (2 * HALF) });

  function stroke(pts, color, lw, dash) {
    ctx.strokeStyle = color; ctx.lineWidth = lw; ctx.setLineDash(dash || []); ctx.beginPath();
    pts.forEach((q, i) => { const p = toScreen(q.x, q.y); if (i) ctx.lineTo(p.x, p.y); else ctx.moveTo(p.x, p.y); });
    ctx.stroke(); ctx.setLineDash([]);
  }

  function draw() {
    if (!data) return;
    const w = width(), k = w / (2 * HALF), dpr = window.devicePixelRatio || 1;
    if (canvas.width !== Math.round(w * dpr)) canvas.width = canvas.height = Math.round(w * dpr);
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, w, w);
    ctx.strokeStyle = '#3f8f8d'; ctx.lineWidth = 1.5; ctx.globalAlpha = 0.45;
    for (let x = -5.5; x <= 5.5; x++) for (let y = -5.5; y <= 5.5; y++) {
      const d = wind(x, y, t), len = 1.1 * Math.hypot(d.x, d.y) * k, p = toScreen(x, y);
      if (len < 1) continue;
      const head = Math.min(5, len / 2);
      ctx.save(); ctx.translate(p.x, p.y); ctx.rotate(Math.atan2(-d.y, d.x));
      ctx.beginPath();
      ctx.moveTo(-len / 2, 0); ctx.lineTo(len / 2, 0);
      ctx.moveTo(len / 2 - head, -0.7 * head); ctx.lineTo(len / 2, 0); ctx.lineTo(len / 2 - head, 0.7 * head);
      ctx.stroke(); ctx.restore();
    }
    ctx.globalAlpha = 1;
    const n = Math.floor(t / DT);
    runs.forEach((run) => {
      stroke(run.path, run.color, 1.5, [6, 5]);
      const i = Math.min(n, run.states.length - 1), q = run.states[i], p = toScreen(q.x, q.y), len = 0.45 * k;
      stroke(run.states.slice(0, i + 1), run.color, 3);
      ctx.save(); ctx.translate(p.x, p.y); ctx.rotate(-q.psi); ctx.fillStyle = run.color; ctx.beginPath();
      ctx.moveTo(len, 0); ctx.lineTo(-len * 0.6, len * 0.5); ctx.lineTo(-len * 0.3, 0); ctx.lineTo(-len * 0.6, -len * 0.5);
      ctx.fill(); ctx.restore();
    });
  }

  const duration = () => Math.max(0, ...runs.map((r) => (r.states.length - 1) * DT));

  function report() {
    const done = t >= duration();
    document.getElementById('sim-out').textContent = runs.map((r) =>
      r.name + ': ' + (done || t >= (r.states.length - 1) * DT ? r.error.toFixed(2) : '...')).join(', ');
  }

  function stop() {
    cancelAnimationFrame(frame); frame = 0; last = null;
    document.getElementById('sim-play').textContent = 'Play';
  }

  function step(now) {
    if (last !== null) t = Math.min(duration(), t + 2.5 * Math.min(0.05, (now - last) / 1000));
    last = now;
    draw(); report();
    if (t >= duration()) stop(); else frame = requestAnimationFrame(step);
  }

  function rebuild() {
    stop(); t = 0;
    const { start, r, eps, paths } = data;
    wind = field(seed, eps);
    runs = paths.map((p) => ({ ...p, ...track(p.path, start, r, wind) }));
    draw(); report();
  }

  // paths: [{name, color, path: [{x, y}]}]
  function update(start, r, eps, paths) {
    if (!canvas) {
      canvas = document.getElementById('sim');
      if (!canvas) return;
      ctx = canvas.getContext('2d');
      document.getElementById('sim-play').addEventListener('click', () => {
        if (frame) { stop(); return; }
        if (t >= duration()) t = 0;
        document.getElementById('sim-play').textContent = 'Pause';
        frame = requestAnimationFrame(step);
      });
      document.getElementById('sim-new').addEventListener('click', () => { seed++; rebuild(); });
      window.addEventListener('resize', draw);
    }
    data = { start: { ...start }, r, eps, paths };
    rebuild();
  }

  return { field, track, update };
})();
