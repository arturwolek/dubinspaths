// Visualizer for the Dubins orienteering problem.

(function () {
  const $ = (id) => document.getElementById(id);
  const HALF = 6, TAU = 2 * Math.PI, SCORES = [2, 1, 3, 2, 3, 1];
  const TEAM_COLORS = ['#a4450f', '#0b5394', '#2e6b30', '#7b2d8e'];
  const canvas = $('canvas'), ctx = canvas.getContext('2d');
  const width = () => canvas.getBoundingClientRect().width;
  const k = () => width() / (2 * HALF);
  const toScreen = (p) => ({ x: width() / 2 + p.x * k(), y: width() / 2 - p.y * k() });
  const depot = { x: 0, y: 0, th: 0 };
  const init = () => [[-4, -1], [-1.5, -3.5], [2.5, -3], [4, 0.5], [1.5, 3.5], [-2.5, 2.5]].map(([x, y], i) => ({ x, y, score: SCORES[i] }));
  const isSensing = () => !!($('sensing-mode') && $('sensing-mode').checked);
  const isTeam = () => !!($('team-mode') && $('team-mode').checked);
  const sensingRho = () => (isSensing() && $('rho') ? parseFloat($('rho').value) : 0);
  const teamCount = () => ($('team-count') ? parseInt($('team-count').value, 10) : 2);
  let targets = init(), sol = null;

  function syncModeUi() {
    const sensing = isSensing(), team = isTeam();
    if ($('sensing-controls')) $('sensing-controls').hidden = !sensing;
    if ($('sensing-readout')) $('sensing-readout').hidden = !sensing;
    if ($('team-controls')) $('team-controls').hidden = !team;
    if ($('team-readout')) $('team-readout').hidden = !team;
    if ($('len-label')) $('len-label').textContent = team ? 'total length' : 'tour length';
  }

  function line(pts, color, lw) {
    ctx.strokeStyle = color; ctx.lineWidth = lw; ctx.beginPath();
    pts.forEach((q, i) => { const p = toScreen(q); if (i) ctx.lineTo(p.x, p.y); else ctx.moveTo(p.x, p.y); });
    ctx.stroke();
  }

  function drawArrow(q, color, size) {
    const p = toScreen(q);
    const tx = Math.cos(q.th), ty = -Math.sin(q.th);
    const nx = -ty, ny = tx;
    ctx.save();
    ctx.fillStyle = color;
    ctx.beginPath();
    ctx.moveTo(p.x + tx * size, p.y + ty * size);
    ctx.lineTo(p.x - tx * size * 0.75 + nx * size * 0.62, p.y - ty * size * 0.75 + ny * size * 0.62);
    ctx.lineTo(p.x - tx * size * 0.75 - nx * size * 0.62, p.y - ty * size * 0.75 - ny * size * 0.62);
    ctx.closePath();
    ctx.fill();
    ctx.restore();
  }

  function render() {
    const r = parseFloat($('radius').value);
    const sensing = isSensing(), team = isTeam(), rho = sensingRho();
    const maxScore = targets.reduce((s, t) => s + t.score, 0);
    ctx.clearRect(0, 0, width(), width());
    for (let g = -HALF; g <= HALF; g++) {
      line([{ x: g, y: -HALF }, { x: g, y: HALF }], g ? '#dddddd' : '#888888', 1);
      line([{ x: -HALF, y: g }, { x: HALF, y: g }], g ? '#dddddd' : '#888888', 1);
    }

    if (team) {
      const owner = new Int32Array(targets.length).fill(-1);
      if (sol && sol.routes) {
        sol.routes.forEach((route) => {
          const color = TEAM_COLORS[route.vehicle % TEAM_COLORS.length];
          route.order.forEach((ti) => { owner[ti] = route.vehicle; });
          if (!route.legs.length) return;
          const sampledLegs = route.legs.map((l) => DubinsCore.samplePath(l.start, l.word, l.tpq, r, 0.05));
          line(sampledLegs.flat(), color, 3);
          sampledLegs.forEach((pts, li) => {
            if (route.legs[li].length > 0.6 && pts.length > 2) {
              drawArrow(pts[(pts.length * 0.5) | 0], color, 7);
            }
          });
        });
      }
      ctx.font = '600 15px serif';
      targets.forEach((c, i) => {
        const p = toScreen(c);
        const rad = 5 + 2.5 * c.score;
        const veh = owner[i];
        if (veh >= 0) {
          const color = TEAM_COLORS[veh % TEAM_COLORS.length];
          ctx.fillStyle = color;
          ctx.strokeStyle = '#faf8f2';
          ctx.lineWidth = 2;
          ctx.beginPath(); ctx.arc(p.x, p.y, rad, 0, TAU); ctx.fill(); ctx.stroke();
          ctx.fillStyle = color;
          ctx.fillText(String(c.score), p.x + 14, p.y - 10);
        } else {
          ctx.save();
          ctx.fillStyle = '#999999';
          ctx.beginPath(); ctx.arc(p.x, p.y, rad, 0, TAU); ctx.fill();
          ctx.strokeStyle = '#999999';
          ctx.lineWidth = 1.4;
          ctx.setLineDash([4, 3]);
          ctx.beginPath(); ctx.arc(p.x, p.y, rad + 4, 0, TAU); ctx.stroke();
          ctx.restore();
          ctx.fillStyle = '#777777';
          ctx.fillText(String(c.score), p.x + 14, p.y - 10);
        }
      });
      const d = toScreen(depot);
      ctx.save();
      ctx.fillStyle = '#1c1c1c';
      ctx.strokeStyle = '#faf8f2';
      ctx.lineWidth = 1.8;
      ctx.fillRect(d.x - 7, d.y - 7, 14, 14);
      ctx.strokeRect(d.x - 7, d.y - 7, 14, 14);
      ctx.fillStyle = '#1c1c1c';
      ctx.fillText('depot', d.x + 12, d.y - 10);
      ctx.restore();
      $('score-out').textContent = sol ? sol.score + ' of ' + maxScore : '...';
      $('len-out').textContent = sol ? sol.totalLength.toFixed(2) : '...';
      if ($('team-base-out')) {
        if (sol && sol.singleBaseline) {
          const gain = sol.score - sol.singleBaseline.score;
          $('team-base-out').textContent = sol.singleBaseline.score + '/' + maxScore + ' (' + (gain >= 0 ? '+' : '') + gain + ')';
        } else {
          $('team-base-out').textContent = '...';
        }
      }
      if ($('team-routes-out')) {
        const box = $('team-routes-out');
        box.textContent = '';
        if (sol && sol.routes) {
          sol.routes.forEach((route) => {
            const row = document.createElement('div');
            const tag = document.createElement('span');
            tag.style.color = TEAM_COLORS[route.vehicle % TEAM_COLORS.length];
            tag.style.fontWeight = '600';
            tag.textContent = 'V' + (route.vehicle + 1);
            row.appendChild(tag);
            const pct = Math.round(route.utilization * 100);
            const info = route.order.length
              ? ': ' + route.length.toFixed(2) + ' (' + pct + '%) ' + route.score + 'pt'
              : ': idle (0%) 0pt';
            row.appendChild(document.createTextNode(info));
            box.appendChild(row);
          });
        }
      }
      return;
    }

    if (sensing && rho > 0) {
      const pxR = rho * k();
      targets.forEach((c, i) => {
        const p = toScreen(c);
        const collected = !!(sol && sol.order.includes(i));
        ctx.save();
        ctx.beginPath();
        ctx.arc(p.x, p.y, pxR, 0, TAU);
        if (collected) {
          ctx.fillStyle = 'rgba(46, 107, 48, 0.12)';
          ctx.fill();
          ctx.strokeStyle = '#2e6b30';
          ctx.lineWidth = 1.8;
        } else {
          ctx.strokeStyle = '#999999';
          ctx.lineWidth = 1.4;
          ctx.setLineDash([5, 4]);
        }
        ctx.stroke();
        ctx.restore();
      });
    }
    if (sol) line(sol.legs.flatMap((l) => DubinsCore.samplePath(l.start, l.word, l.tpq, r, 0.05)), '#a4450f', 3);
    ctx.font = '600 15px serif';
    targets.forEach((c, i) => {
      const p = toScreen(c);
      ctx.fillStyle = sol && sol.order.includes(i) ? '#2e6b30' : '#999999';
      ctx.beginPath(); ctx.arc(p.x, p.y, 5 + 2.5 * c.score, 0, TAU); ctx.fill();
      ctx.fillText(String(c.score), p.x + 14, p.y - 10);
    });
    if (sensing && rho > 0 && sol && sol.poses) {
      sol.poses.forEach((q) => {
        const p = toScreen(q);
        ctx.fillStyle = '#a4450f';
        ctx.strokeStyle = '#faf8f2';
        ctx.lineWidth = 1.5;
        ctx.beginPath(); ctx.arc(p.x, p.y, 4.5, 0, TAU); ctx.fill(); ctx.stroke();
      });
    }
    const d = toScreen(depot);
    ctx.fillStyle = '#0b5394'; ctx.fillRect(d.x - 7, d.y - 7, 14, 14); ctx.fillText('depot', d.x + 10, d.y - 10);
    $('score-out').textContent = sol ? sol.score + ' of ' + maxScore : '...';
    $('len-out').textContent = sol ? sol.length.toFixed(2) : '...';
    if ($('visited-out')) $('visited-out').textContent = sol ? sol.order.length + ' of ' + targets.length : '...';
  }

  // Computed after a change is complete, since it takes a moment.
  let solveTimer = 0;
  function update() {
    syncModeUi();
    $('radius-val').textContent = parseFloat($('radius').value).toFixed(2);
    $('budget-val').textContent = parseFloat($('budget').value).toFixed(1);
    if ($('rho') && $('rho-val')) $('rho-val').textContent = parseFloat($('rho').value).toFixed(2);
    if ($('team-count') && $('team-count-val')) $('team-count-val').textContent = String(teamCount());
    sol = null; render();
    clearTimeout(solveTimer);
    solveTimer = setTimeout(() => {
      const B = parseFloat($('budget').value), r = parseFloat($('radius').value);
      sol = isTeam()
        ? Orienteering.solveTeam(depot, targets, B, r, teamCount())
        : (isSensing()
          ? Orienteering.solveNeighborhoods(depot, targets, B, r, parseFloat($('rho').value))
          : Orienteering.solve(depot, targets, B, r));
      render();
    }, 30);
  }

  function resize() {
    const dpr = window.devicePixelRatio || 1, w = width();
    canvas.width = canvas.height = w * dpr; ctx.setTransform(dpr, 0, 0, dpr, 0, 0); render();
  }

  let drag = -1;
  const at = (e) => { const b = canvas.getBoundingClientRect(), t = e.touches ? e.touches[0] : e; return { x: (t.clientX - b.left - width() / 2) / k(), y: (width() / 2 - t.clientY + b.top) / k() }; };
  function down(e) {
    const p = at(e);
    drag = targets.findIndex((c) => Math.hypot(p.x - c.x, p.y - c.y) < 0.45);
    if (drag >= 0) e.preventDefault();
  }
  function move(e) {
    if (drag < 0) return;
    e.preventDefault();
    const p = at(e);
    Object.assign(targets[drag], { x: Math.max(-HALF, Math.min(HALF, p.x)), y: Math.max(-HALF, Math.min(HALF, p.y)) });
    sol = null; render();
  }
  function up() { if (drag >= 0) { drag = -1; update(); } }
  canvas.addEventListener('mousedown', down);
  window.addEventListener('mousemove', move);
  window.addEventListener('mouseup', up);
  canvas.addEventListener('touchstart', down, { passive: false });
  window.addEventListener('touchmove', move, { passive: false });
  window.addEventListener('touchend', up);
  window.addEventListener('resize', resize);
  $('radius').addEventListener('input', () => { $('radius-val').textContent = parseFloat($('radius').value).toFixed(2); });
  $('budget').addEventListener('input', () => { $('budget-val').textContent = parseFloat($('budget').value).toFixed(1); });
  ['radius', 'budget'].forEach((id) => $(id).addEventListener('change', update));
  if ($('sensing-mode')) {
    $('sensing-mode').addEventListener('change', () => {
      if ($('sensing-mode').checked && $('team-mode')) $('team-mode').checked = false;
      update();
    });
  }
  if ($('team-mode')) {
    $('team-mode').addEventListener('change', () => {
      if ($('team-mode').checked && $('sensing-mode')) $('sensing-mode').checked = false;
      update();
    });
  }
  if ($('rho')) {
    $('rho').addEventListener('input', () => { if ($('rho-val')) $('rho-val').textContent = parseFloat($('rho').value).toFixed(2); render(); });
    $('rho').addEventListener('change', update);
  }
  if ($('team-count')) {
    $('team-count').addEventListener('input', () => { if ($('team-count-val')) $('team-count-val').textContent = String(teamCount()); });
    $('team-count').addEventListener('change', update);
  }
  $('reset-btn').addEventListener('click', () => {
    $('radius').value = $('radius').defaultValue;
    $('budget').value = $('budget').defaultValue;
    if ($('rho')) $('rho').value = $('rho').defaultValue;
    if ($('team-count')) $('team-count').value = $('team-count').defaultValue;
    targets = init();
    update();
  });

  resize(); update();

  const clampH = (v) => Math.max(-HALF, Math.min(HALF, v));
  (window.__dubinsShareProviders = window.__dubinsShareProviders || []).push({
    get: () => ({ tgts: targets.map((t) => [t.x, t.y]) }),
    set: (p) => {
      if (typeof p.tgts !== 'string' || !p.tgts) return;
      const parts = p.tgts.split(';');
      if (parts.length !== targets.length) return;
      const parsed = [];
      for (let i = 0; i < parts.length; i++) {
        const nums = parts[i].split(',').map(Number);
        if (nums.length !== 2 || !Number.isFinite(nums[0]) || !Number.isFinite(nums[1])) return;
        parsed.push({ x: clampH(nums[0]), y: clampH(nums[1]), score: targets[i].score });
      }
      targets = parsed;
      update();
    },
  });
  if (window.DubinsShare && window.DubinsShare.sync) window.DubinsShare.sync();

  (window.__dubinsA11yMarkers = window.__dubinsA11yMarkers || []).push({
    canvas,
    getMarkers: () => targets.map((t, i) => ({
      id: 'target-' + i,
      label: 'Target ' + (i + 1) + ' (score ' + t.score + ')',
      step: 0.25,
      canRotate: false,
      screen: () => toScreen(targets[i]),
      pos: () => targets[i],
      move: (dx, dy) => {
        targets[i].x = clampH(targets[i].x + dx);
        targets[i].y = clampH(targets[i].y + dy);
        update();
      },
    })),
  });
  if (window.DubinsA11y && window.DubinsA11y.flush) window.DubinsA11y.flush();
})();
