// Dubins TSP visualizer. The methods are in js/dubins-tsp-exact.js.

(function () {
  const $ = (id) => document.getElementById(id);
  const canvas = $('canvas');
  const ctx = canvas.getContext('2d');
  const HALF = 6, MAXN = 12;
  const FREE = ['aa', 'hd', 'nn'];
  const ctl = {
    count: $('count'), radius: $('radius'), method: $('method'), levels: $('levels'), look: $('lookahead'), nb: $('neighbors'),
    euclid: $('show-euclid'), animate: $('animate'),
    wind: $('wind-mode'), windSpeed: $('wind-speed'), windDir: $('wind-dir'),
    axisAngle: $('axis-angle'), anglePattern: $('angle-pattern'),
  };

  // Fixed per-target direction offsets (degrees) for the
  // "Varied per target" pattern.
  const VARIED_DEG = [0, 35, 110, 65, 150, 20, 90, 135, 50, 165, 15, 80];

  let seed = 3, targets = [], results = {}, tour = [], cum = [], cumT = [], shown = null;
  let drag = null, timer = 0, travelled = 0, last = 0;

  const isAngle = () => !FREE.includes(ctl.method.value);
  const isWind = () => isAngle() && ctl.wind.checked;
  function windVec() {
    if (!isWind()) return { wx: 0, wy: 0, W: 0 };
    const W = parseFloat(ctl.windSpeed.value);
    const a = (parseFloat(ctl.windDir.value) * Math.PI) / 180;
    return { wx: W * Math.cos(a), wy: W * Math.sin(a), W };
  }
  function targetAngles() {
    const base = parseFloat(ctl.axisAngle.value);
    const varied = ctl.anglePattern.value === 'varied';
    return targets.map((_, i) => ((base + (varied ? VARIED_DEG[i % VARIED_DEG.length] : 0)) * Math.PI) / 180);
  }
  function syncUi() {
    const angle = isAngle(), wind = isWind();
    $('angle-controls').hidden = !angle;
    $('wind-controls').hidden = !wind;
    $('levels-control').hidden = ctl.method.value !== 'hd';
    $('lookahead-control').hidden = !['mla', 'mnmla'].includes(ctl.method.value);
    $('neighbors-control').hidden = ctl.method.value !== 'mnmla';
    $('default-methods-box').hidden = angle;
    $('angle-methods-box').hidden = !angle;
    $('ground-len-row').hidden = !wind;
    $('metric-label').textContent = wind ? 'tour time: ' : 'tour length: ';
    $('euclid-label').textContent = wind ? 'Euclidean (still air): ' : 'Euclidean: ';
  }
  // Seeded random numbers (mulberry32).
  function random() {
    seed = (seed + 0x6D2B79F5) | 0;
    let t = Math.imul(seed ^ (seed >>> 15), 1 | seed);
    t ^= t + Math.imul(t ^ (t >>> 7), 61 | t);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  }
  const newTarget = () => ({ x: 10 * random() - 5, y: 10 * random() - 5 });

  function setCount(n) {
    while (targets.length < n) targets.push(newTarget());
    targets.length = n;
  }

  const r = () => parseFloat(ctl.radius.value);

  // While dragging, only the selected method is computed.
  function compute(quick) {
    syncUi();
    const E = DubinsTSP.etsp(targets);
    const w = windVec(), wind = w.W > 1e-12 ? w : null;
    const sel = ctl.method.value;
    results = { etsp: E };
    if (isAngle()) {
      results.angles = targetAngles();
      const sets = DubinsTSPExact.anglePoses(targets, results.angles, wind);
      const leg = DubinsTSPExact.angleLeg(r(), wind);
      if (!quick || sel === 'mla') results.mla = DubinsTSPExact.mla(sets, leg, E.order, +ctl.look.value);
      if (!quick || sel === 'mnmla') results.mnmla = DubinsTSPExact.mnmla(sets, leg, E.order[0], +ctl.look.value, +ctl.nb.value);
      if (!quick || sel === 'exact') results.exact = DubinsTSPExact.oneInSet(sets, leg);
    } else {
      if (!quick || sel === 'aa') results.aa = DubinsTSPExact.alternating(targets, r());
      if (!quick || sel === 'nn') results.nn = DubinsTSPExact.nearestNeighbor(targets, r());
      if (!quick || sel === 'hd') results.hd = DubinsTSPExact.headingDiscretization(targets, r(), +ctl.levels.value);
    }
    shown = results[sel];
    tour = wind
      ? DubinsTSP.sampleWindTour(shown.configs, r(), wind.wx, wind.wy)
      : DubinsTSP.sampleTour(shown.configs, r());
    cum = [0];
    cumT = [0];
    for (let i = 1; i < tour.length; i++) {
      cum.push(cum[i - 1] + Math.hypot(tour[i].x - tour[i - 1].x, tour[i].y - tour[i - 1].y));
      cumT.push(wind ? tour[i].t : cum[i]);
    }
    readout(quick);
    draw();
  }

  function schedule() {
    syncUi();
    $('len-out').textContent = 'computing';
    clearTimeout(timer);
    timer = setTimeout(() => compute(false), 30);
  }

  function readout(quick) {
    $('word-out').textContent = ctl.method.options[ctl.method.selectedIndex].text;
    $('len-out').textContent = shown.length.toFixed(2);
    if (isWind()) $('ground-len-out').textContent = cum[cum.length - 1].toFixed(2);
    $('euclid-out').textContent = results.etsp.length.toFixed(2);
    for (const m of ['aa', 'hd', 'nn', 'mla', 'mnmla', 'exact']) {
      $('t-' + m).textContent = !quick && results[m] ? results[m].length.toFixed(2) : '\u2013';
    }
  }

  // ---------- drawing ----------
  const css = (name) => getComputedStyle(document.documentElement).getPropertyValue(name).trim();
  const scale = () => canvas.getBoundingClientRect().width / (2 * HALF);
  const toScreen = (p) => ({ x: (p.x + HALF) * scale(), y: (HALF - p.y) * scale() });
  const toWorld = (p) => ({ x: p.x / scale() - HALF, y: HALF - p.y / scale() });

  function polyline(pts, color, width) {
    ctx.strokeStyle = color;
    ctx.lineWidth = width;
    ctx.lineJoin = 'round';
    ctx.beginPath();
    pts.forEach((p, i) => {
      const q = toScreen(p);
      if (i) ctx.lineTo(q.x, q.y); else ctx.moveTo(q.x, q.y);
    });
    ctx.stroke();
  }

  function arrow(cfg, size, color) {
    const p = toScreen(cfg), s = size * scale();
    ctx.save();
    ctx.translate(p.x, p.y);
    ctx.rotate(-cfg.th);
    ctx.fillStyle = color;
    ctx.beginPath();
    ctx.moveTo(s, 0);
    ctx.lineTo(-0.6 * s, 0.6 * s);
    ctx.lineTo(-0.3 * s, 0);
    ctx.lineTo(-0.6 * s, -0.6 * s);
    ctx.closePath();
    ctx.fill();
    ctx.restore();
  }

  function drawAxis(pt, th, color) {
    const p = toScreen(pt);
    const half = Math.max(15, Math.min(26, 0.48 * scale()));
    const tip = 4.5;
    ctx.save();
    ctx.translate(p.x, p.y);
    ctx.rotate(-th);
    ctx.strokeStyle = color;
    ctx.globalAlpha = 0.72;
    ctx.lineWidth = 1.6;
    ctx.beginPath();
    ctx.moveTo(-half, 0);
    ctx.lineTo(half, 0);
    // Small open chevrons at both ends indicating bidirectional axis {th, th + pi}.
    ctx.moveTo(half - tip, -tip * 0.7);
    ctx.lineTo(half, 0);
    ctx.lineTo(half - tip, tip * 0.7);
    ctx.moveTo(-half + tip, -tip * 0.7);
    ctx.lineTo(-half, 0);
    ctx.lineTo(-half + tip, tip * 0.7);
    ctx.stroke();
    ctx.restore();
  }

  function draw() {
    const w = canvas.getBoundingClientRect().width;
    ctx.clearRect(0, 0, w, w);
    for (let g = -HALF; g <= HALF; g++) {
      polyline([{ x: g, y: -HALF }, { x: g, y: HALF }], css('--panel-border'), g ? 0.5 : 1.2);
      polyline([{ x: -HALF, y: g }, { x: HALF, y: g }], css('--panel-border'), g ? 0.5 : 1.2);
    }
    const wv = windVec();
    if (wv.W > 1e-12) {
      ctx.save();
      ctx.strokeStyle = css('--accent2');
      ctx.globalAlpha = 0.34;
      ctx.lineWidth = 1.4;
      const sc = scale(), L = (0.35 + 0.8 * wv.W) * sc, ang = Math.atan2(-wv.wy, wv.wx);
      for (let gx = -5; gx <= 5; gx += 2) {
        for (let gy = -5; gy <= 5; gy += 2) {
          const p = toScreen({ x: gx, y: gy });
          ctx.save(); ctx.translate(p.x, p.y); ctx.rotate(ang);
          ctx.beginPath();
          ctx.moveTo(-L / 2, 0); ctx.lineTo(L / 2, 0);
          ctx.moveTo(L / 2 - 5, -3.5); ctx.lineTo(L / 2, 0); ctx.lineTo(L / 2 - 5, 3.5);
          ctx.stroke(); ctx.restore();
        }
      }
      ctx.restore();
    }
    if (ctl.euclid.checked && results.etsp && results.etsp.order.length === targets.length) {
      ctx.setLineDash([6, 5]);
      const loop = results.etsp.order.map((i) => targets[i]);
      polyline(loop.concat([loop[0]]), css('--accent2'), 1.2);
      ctx.setLineDash([]);
    }
    if (isAngle() && results.angles) {
      targets.forEach((t, i) => {
        if (i < results.angles.length) drawAxis(t, results.angles[i], css('--accent2'));
      });
    }
    polyline(tour, css('--accent'), 2.5);
    if (isAngle()) {
      shown.configs.forEach((c) => {
        arrow({ x: c.x + 0.24 * Math.cos(c.th), y: c.y + 0.24 * Math.sin(c.th), th: c.th }, 0.24, css('--ink'));
      });
    } else {
      shown.configs.forEach((c) => arrow(c, 0.22, css('--ink-dim')));
    }
    targets.forEach((t, i) => {
      const p = toScreen(t);
      ctx.fillStyle = css('--ink');
      ctx.beginPath();
      ctx.arc(p.x, p.y, 5, 0, 2 * Math.PI);
      ctx.fill();
      ctx.font = '600 15px sans-serif';
      ctx.fillText(String(i + 1), p.x + 7, p.y - 7);
    });
    if (ctl.animate.checked && tour.length > 1) {
      const prog = isWind() && cumT.length === tour.length ? cumT : cum;
      const total = prog[prog.length - 1] || 1;
      const s = travelled % total;
      let i = 1;
      while (i < prog.length - 1 && prog[i] < s) i++;
      const a = tour[i - 1], b = tour[i], f = prog[i] > prog[i - 1] ? (s - prog[i - 1]) / (prog[i] - prog[i - 1]) : 0;
      arrow({ x: a.x + f * (b.x - a.x), y: a.y + f * (b.y - a.y), th: b.th }, 0.4, css('--ok'));
    }
  }

  function frame(now) {
    if (!ctl.animate.checked) return;
    travelled += 3 * Math.min(0.05, (now - last) / 1000);
    last = now;
    draw();
    requestAnimationFrame(frame);
  }

  // ---------- pointer input ----------
  function pointer(evt) {
    const rect = canvas.getBoundingClientRect();
    return { x: evt.clientX - rect.left, y: evt.clientY - rect.top };
  }
  const hit = (pt) => targets.findIndex((t) => {
    const p = toScreen(t);
    return Math.hypot(pt.x - p.x, pt.y - p.y) < 14;
  });

  function syncCount() {
    ctl.count.value = targets.length;
    $('count-val').textContent = targets.length;
  }

  canvas.addEventListener('pointerdown', (evt) => {
    const pt = pointer(evt), i = hit(pt);
    if (evt.shiftKey) {
      if (i >= 0 && targets.length > 3) { targets.splice(i, 1); syncCount(); schedule(); }
      return;
    }
    if (i >= 0) {
      drag = i;
      canvas.setPointerCapture(evt.pointerId);
    } else if (targets.length < MAXN) {
      targets.push(toWorld(pt));
      syncCount();
      schedule();
    }
  });
  canvas.addEventListener('pointermove', (evt) => {
    if (drag === null) return;
    const w = toWorld(pointer(evt));
    targets[drag] = { x: Math.max(-HALF, Math.min(HALF, w.x)), y: Math.max(-HALF, Math.min(HALF, w.y)) };
    clearTimeout(timer);
    compute(true);
  });
  const release = () => { if (drag !== null) { drag = null; schedule(); } };
  canvas.addEventListener('pointerup', release);
  canvas.addEventListener('pointercancel', release);

  // ---------- controls ----------
  function labels() {
    $('radius-val').textContent = r().toFixed(2);
    $('count-val').textContent = ctl.count.value;
    if (ctl.windSpeed && $('wind-speed-val')) $('wind-speed-val').textContent = parseFloat(ctl.windSpeed.value).toFixed(2);
    if (ctl.windDir && $('wind-dir-val')) $('wind-dir-val').textContent = ctl.windDir.value + ' deg';
    if (ctl.axisAngle && $('axis-angle-val')) $('axis-angle-val').textContent = ctl.axisAngle.value + ' deg';
  }
  ctl.count.addEventListener('input', () => { setCount(+ctl.count.value); labels(); schedule(); });
  ctl.radius.addEventListener('input', () => { labels(); schedule(); });
  ctl.method.addEventListener('change', schedule);
  ctl.levels.addEventListener('change', schedule);
  ctl.look.addEventListener('change', schedule);
  ctl.nb.addEventListener('change', schedule);
  ctl.euclid.addEventListener('change', draw);
  ctl.wind.addEventListener('change', schedule);
  ctl.windSpeed.addEventListener('input', () => { labels(); schedule(); });
  ctl.windDir.addEventListener('input', () => { labels(); schedule(); });
  ctl.axisAngle.addEventListener('input', () => { labels(); schedule(); });
  ctl.anglePattern.addEventListener('change', schedule);
  ctl.animate.addEventListener('change', () => {
    if (ctl.animate.checked) { last = performance.now(); requestAnimationFrame(frame); } else draw();
  });
  $('new-btn').addEventListener('click', () => {
    const n = targets.length;
    targets = [];
    setCount(n);
    schedule();
  });
  $('reset-btn').addEventListener('click', () => {
    seed = 3;
    targets = [];
    ctl.count.value = 10;
    ctl.radius.value = 0.8;
    ctl.method.value = 'hd';
    ctl.levels.value = '8';
    ctl.look.value = '2';
    ctl.nb.value = '2';
    if (ctl.windSpeed) ctl.windSpeed.value = ctl.windSpeed.defaultValue;
    if (ctl.windDir) ctl.windDir.value = ctl.windDir.defaultValue;
    if (ctl.axisAngle) ctl.axisAngle.value = ctl.axisAngle.defaultValue;
    if (ctl.anglePattern) ctl.anglePattern.value = 'uniform';
    setCount(10);
    labels();
    schedule();
  });

  function resize() {
    const w = canvas.getBoundingClientRect().width, dpr = window.devicePixelRatio || 1;
    canvas.width = w * dpr;
    canvas.height = w * dpr;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    if (shown) draw();
  }
  window.addEventListener('resize', resize);

  setCount(+ctl.count.value);
  labels();
  resize();
  compute(false);

  (window.__dubinsShareProviders = window.__dubinsShareProviders || []).push({
    get: () => ({
      pts: targets.map((t) => [t.x, t.y]),
    }),
    set: (p) => {
      if (typeof p.pts !== 'string' || !p.pts) return;
      const parsed = [];
      for (const item of p.pts.split(';')) {
        const parts = item.split(',').map(Number);
        if (parts.length === 2 && Number.isFinite(parts[0]) && Number.isFinite(parts[1])) {
          parsed.push({
            x: Math.max(-HALF, Math.min(HALF, parts[0])),
            y: Math.max(-HALF, Math.min(HALF, parts[1])),
          });
        }
      }
      if (parsed.length >= 3 && parsed.length <= MAXN) {
        targets = parsed;
        syncCount();
        labels();
        clearTimeout(timer);
        compute(false);
      }
    },
  });
  if (window.DubinsShare && window.DubinsShare.sync) window.DubinsShare.sync();

  (window.__dubinsA11yMarkers = window.__dubinsA11yMarkers || []).push({
    canvas,
    getMarkers: () => targets.slice(0, 12).map((t, i) => ({
      id: 'target-' + i,
      label: 'Target ' + (i + 1),
      step: 0.25,
      screen: () => toScreen(targets[i]),
      pos: () => targets[i],
      canRotate: false,
      move: (dx, dy) => {
        if (!targets[i]) return;
        targets[i] = {
          x: Math.max(-HALF, Math.min(HALF, targets[i].x + dx)),
          y: Math.max(-HALF, Math.min(HALF, targets[i].y + dy)),
        };
        clearTimeout(timer);
        compute(false);
      },
    })),
  });
  if (window.DubinsA11y && window.DubinsA11y.flush) window.DubinsA11y.flush();
})();
