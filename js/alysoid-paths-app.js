// Interactive browser interface for bounded-acceleration planar paths (alysoid arcs).
(function () {
  const $ = (id) => document.getElementById(id);
  const canvas = $('canvas');
  const ctx = canvas.getContext('2d');
  const chart = $('chart');

  const HDG_VIEW = { xMin: 0, xMax: 18, yMin: -2, yMax: 16, gridStep: 2, velScale: 0.2, vMin: 1.0, vMax: 14.0 };

  // Exact numerical example from Aneesh & Bhat (2006), Sec. IV, Fig. 2-3:
  // xi = [2, 3]^T, vi = [10, 0]^T, theta_f = 44 deg, a_max = 5 m/s^2.
  const defaultHeading = () => ({
    start: { x: 2.0, y: 3.0 },
    v0: { x: 10.0, y: 0.0 },
    thetaF: (44 * Math.PI) / 180,
    amax: 5.0,
  });

  let hdg = defaultHeading();
  let lastResult = null;
  let lastVerify = null;

  const cssVar = (name) => getComputedStyle(document.documentElement).getPropertyValue(name).trim();
  // Drawing window fitted to the content; HDG_VIEW still bounds the dragging.
  let win = null;
  const view = () => win || HDG_VIEW;
  const width = () => canvas.getBoundingClientRect().width;
  const height = () => canvas.getBoundingClientRect().height;
  const toScreen = (x, y) => {
    const v = view(), w = width(), h = height();
    return {
      x: ((x - v.xMin) / (v.xMax - v.xMin)) * w,
      y: ((v.yMax - y) / (v.yMax - v.yMin)) * h,
    };
  };
  const toWorld = (sx, sy) => {
    const v = view(), w = width(), h = height();
    return {
      x: v.xMin + (sx / w) * (v.xMax - v.xMin),
      y: v.yMax - (sy / h) * (v.yMax - v.yMin),
    };
  };
  const pxPerUnit = () => {
    const v = view();
    return width() / (v.xMax - v.xMin);
  };

  function syncSlidersFromState() {
    $('amax').value = hdg.amax.toFixed(1);
    $('amax-val').textContent = hdg.amax.toFixed(1) + ' m/s^2';
    const deg = Math.round((hdg.thetaF * 180) / Math.PI);
    $('theta-f').value = String(deg);
    $('theta-f-val').textContent = deg + ' deg';
  }

  function solveCurrent() {
    lastResult = AlysoidPaths.solveHeadingChange(hdg.start, hdg.v0, hdg.thetaF, hdg.amax);
    lastVerify = AlysoidPaths.verifyTrajectory(
      lastResult.opt.pts, hdg.start, hdg.v0, { thetaF: hdg.thetaF }, hdg.amax
    );
  }

  // Size the canvas and the window to the curves and handles (not while dragging).
  function fitView() {
    if (drag || !lastResult) return;
    const s = hdg.start, v = HDG_VIEW;
    const pts = [s,
      { x: s.x + hdg.v0.x * v.velScale, y: s.y + hdg.v0.y * v.velScale },
      { x: s.x + 4.2 * Math.cos(hdg.thetaF), y: s.y + 4.2 * Math.sin(hdg.thetaF) }];
    pts.push(...lastResult.opt.pts);
    if ($('show-dubins').checked && lastResult.dubins) pts.push(...lastResult.dubins.pts);
    if ($('show-time-opt').checked && lastResult.timeOpt) pts.push(...lastResult.timeOpt.pts);
    if (lastResult.bisector) pts.push({ x: s.x + 4.6 * lastResult.bisector.x, y: s.y + 4.6 * lastResult.bisector.y });
    const xs = pts.map((p) => p.x), ys = pts.map((p) => p.y);
    const lx = Math.min(...xs) - 0.9, hx = Math.max(...xs) + 1.6, ly = Math.min(...ys) - 1.2, hy = Math.max(...ys) + 0.8;
    const aspect = Math.max(0.6, Math.min(1, (hy - ly) / (hx - lx)));
    const spanX = Math.max(hx - lx, (hy - ly) / aspect, 6), spanY = spanX * aspect;
    const cx = (lx + hx) / 2, cy = (ly + hy) / 2;
    win = {
      xMin: cx - spanX / 2, xMax: cx + spanX / 2, yMin: cy - spanY / 2, yMax: cy + spanY / 2,
      gridStep: 2, velScale: v.velScale, vMin: v.vMin, vMax: v.vMax,
    };
    const w = width(), dpr = window.devicePixelRatio || 1;
    canvas.style.aspectRatio = 'auto';
    canvas.style.height = Math.round(w * aspect) + 'px';
    canvas.width = Math.max(1, Math.round(w * dpr));
    canvas.height = Math.max(1, Math.round(w * aspect * dpr));
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  }

  function strokePolyline(pts, color, lw, dash = [], alpha = 1) {
    if (!pts || pts.length < 2) return;
    ctx.save();
    ctx.strokeStyle = color;
    ctx.lineWidth = lw;
    ctx.globalAlpha = alpha;
    ctx.lineJoin = 'round';
    ctx.lineCap = 'round';
    ctx.setLineDash(dash);
    ctx.beginPath();
    for (let i = 0; i < pts.length; i++) {
      const q = toScreen(pts[i].x, pts[i].y);
      if (i === 0) ctx.moveTo(q.x, q.y);
      else ctx.lineTo(q.x, q.y);
    }
    ctx.stroke();
    ctx.restore();
  }

  function drawArrow(x0, y0, x1, y1, color, lw, headLen = 8, alpha = 1) {
    const p0 = toScreen(x0, y0), p1 = toScreen(x1, y1);
    const dx = p1.x - p0.x, dy = p1.y - p0.y;
    const len = Math.hypot(dx, dy);
    if (len < 2) return;
    const ang = Math.atan2(dy, dx);
    ctx.save();
    ctx.strokeStyle = color;
    ctx.fillStyle = color;
    ctx.lineWidth = lw;
    ctx.globalAlpha = alpha;
    ctx.lineCap = 'round';
    ctx.beginPath();
    ctx.moveTo(p0.x, p0.y);
    ctx.lineTo(p1.x, p1.y);
    ctx.stroke();
    ctx.beginPath();
    ctx.moveTo(p1.x, p1.y);
    ctx.lineTo(p1.x - headLen * Math.cos(ang - 0.42), p1.y - headLen * Math.sin(ang - 0.42));
    ctx.lineTo(p1.x - headLen * Math.cos(ang + 0.42), p1.y - headLen * Math.sin(ang + 0.42));
    ctx.closePath();
    ctx.fill();
    ctx.restore();
  }

  function drawPoseAndVelocity(pos, vel, color, label, labelOffset = { dx: 9, dy: -9 }) {
    const v = view();
    const p = toScreen(pos.x, pos.y);
    const tipWorld = { x: pos.x + vel.x * v.velScale, y: pos.y + vel.y * v.velScale };
    const tip = toScreen(tipWorld.x, tipWorld.y);

    // Velocity vector arrow
    drawArrow(pos.x, pos.y, tipWorld.x, tipWorld.y, color, 2.4, 9, 0.9);

    // Draggable velocity tip handle
    ctx.save();
    ctx.beginPath();
    ctx.arc(tip.x, tip.y, 6, 0, 2 * Math.PI);
    ctx.fillStyle = '#faf8f2';
    ctx.fill();
    ctx.strokeStyle = color;
    ctx.lineWidth = 2;
    ctx.stroke();
    ctx.restore();

    // Position marker
    ctx.save();
    ctx.beginPath();
    ctx.arc(p.x, p.y, 6.5, 0, 2 * Math.PI);
    ctx.fillStyle = color;
    ctx.fill();
    ctx.strokeStyle = '#faf8f2';
    ctx.lineWidth = 1.8;
    ctx.stroke();
    ctx.fillStyle = cssVar('--ink');
    ctx.font = '600 13px serif';
    ctx.fillText(label, p.x + labelOffset.dx, p.y + labelOffset.dy);
    ctx.restore();

    return { posScreen: p, tipScreen: tip };
  }

  function drawGrid() {
    const v = view(), w = width(), h = height();
    ctx.clearRect(0, 0, w, h);
    const border = cssVar('--panel-border');
    const faint = cssVar('--ink-faint');

    const g0 = (lo) => Math.ceil(lo / v.gridStep) * v.gridStep;
    for (let x = g0(v.xMin); x <= v.xMax + 1e-9; x += v.gridStep) {
      const p0 = toScreen(x, v.yMin), p1 = toScreen(x, v.yMax);
      ctx.strokeStyle = Math.abs(x) < 1e-9 ? faint : border;
      ctx.lineWidth = Math.abs(x) < 1e-9 ? 1.2 : 0.8;
      ctx.beginPath(); ctx.moveTo(p0.x, p0.y); ctx.lineTo(p1.x, p1.y); ctx.stroke();
    }
    for (let y = g0(v.yMin); y <= v.yMax + 1e-9; y += v.gridStep) {
      const p0 = toScreen(v.xMin, y), p1 = toScreen(v.xMax, y);
      ctx.strokeStyle = Math.abs(y) < 1e-9 ? faint : border;
      ctx.lineWidth = Math.abs(y) < 1e-9 ? 1.2 : 0.8;
      ctx.beginPath(); ctx.moveTo(p0.x, p0.y); ctx.lineTo(p1.x, p1.y); ctx.stroke();
    }

    // Subtle tick labels along bottom and left borders
    ctx.save();
    ctx.fillStyle = faint;
    ctx.font = '11px ui-monospace, Menlo, Consolas, monospace';
    const labelStep = v.gridStep * 2;
    for (let x = g0(v.xMin + 1); x < v.xMax - 1e-9; x += v.gridStep) {
      if (x % labelStep) continue;
      const p = toScreen(x, v.yMin);
      ctx.fillText(String(x), p.x - 6, h - 5);
    }
    for (let y = g0(v.yMin + 1); y < v.yMax - 1e-9; y += v.gridStep) {
      if (y % labelStep) continue;
      const p = toScreen(v.xMin, y);
      ctx.fillText(String(y), 5, p.y + 4);
    }
    ctx.restore();
  }

  let handles = {};

  function drawCanvas() {
    fitView();
    drawGrid();
    if (!lastResult) return;

    const accent = cssVar('--accent');
    const accent2 = cssVar('--accent2');
    const v = view();
    const amax = hdg.amax;

    // 1. Constant-speed Dubins comparison (dashed gray)
    if ($('show-dubins').checked && lastResult.dubins && lastResult.dubins.pts) {
      strokePolyline(lastResult.dubins.pts, '#777777', 2.2, [7, 5], 0.9);
    }

    // 2. Time-optimal parabola comparison in heading-change mode (dashed blue)
    if ($('show-time-opt').checked && lastResult.timeOpt && lastResult.timeOpt.pts) {
      strokePolyline(lastResult.timeOpt.pts, accent2, 2.2, [5, 4], 0.85);
    }

    // 3. Angle bisector reference ray in heading-change mode
    if (lastResult.bisector) {
      const b = lastResult.bisector;
      const rayLen = 4.6;
      const p0 = toScreen(hdg.start.x, hdg.start.y);
      const p1 = toScreen(hdg.start.x + rayLen * b.x, hdg.start.y + rayLen * b.y);
      ctx.save();
      ctx.strokeStyle = '#38761d';
      ctx.lineWidth = 1.4;
      ctx.setLineDash([3, 3]);
      ctx.beginPath(); ctx.moveTo(p0.x, p0.y); ctx.lineTo(p1.x, p1.y); ctx.stroke();
      ctx.fillStyle = '#38761d';
      ctx.font = 'italic 600 13px serif';
      ctx.fillText('bisector c', p1.x + 4, p1.y - 3);
      ctx.restore();
    }

    // 4. Length-optimal bounded-acceleration path (solid orange)
    const optPts = lastResult.opt.pts;
    strokePolyline(optPts, accent, 4.5, [], 1);

    // 5. Optional acceleration vectors along the orange path
    if ($('show-accel').checked && optPts.length > 4) {
      const totalS = optPts[optPts.length - 1].s;
      const nArrows = 7;
      const accScale = 1.7 / Math.max(0.5, amax);
      for (let k = 1; k < nArrows; k++) {
        const sTarget = (totalS * k) / nArrows;
        let pt = optPts[0];
        for (let i = 1; i < optPts.length; i++) {
          if (optPts[i].s >= sTarget) { pt = optPts[i]; break; }
        }
        if (pt.aMag > 1e-4) {
          drawArrow(pt.x, pt.y, pt.x + pt.ax * accScale, pt.y + pt.ay * accScale, '#134f5c', 1.6, 6, 0.8);
        }
      }
    }

    // 7. Interactive pose and velocity handles
    handles = {};
    const sp0 = Math.hypot(hdg.v0.x, hdg.v0.y).toFixed(1);
    handles.start = drawPoseAndVelocity(hdg.start, hdg.v0, accent2, 'start (' + sp0 + ' m/s)', { dx: -4, dy: 20 });
    // Desired terminal heading ray & handle from start
    const hLen = 4.2;
    const hx = hdg.start.x + hLen * Math.cos(hdg.thetaF);
    const hy = hdg.start.y + hLen * Math.sin(hdg.thetaF);
    const p0 = toScreen(hdg.start.x, hdg.start.y);
    const ph = toScreen(hx, hy);
    ctx.save();
    ctx.strokeStyle = accent;
    ctx.lineWidth = 1.6;
    ctx.setLineDash([4, 4]);
    ctx.beginPath(); ctx.moveTo(p0.x, p0.y); ctx.lineTo(ph.x, ph.y); ctx.stroke();
    ctx.setLineDash([]);
    ctx.beginPath(); ctx.arc(ph.x, ph.y, 6.5, 0, 2 * Math.PI);
    ctx.fillStyle = '#faf8f2'; ctx.fill();
    ctx.strokeStyle = accent; ctx.lineWidth = 2.2; ctx.stroke();
    ctx.fillStyle = cssVar('--ink');
    ctx.font = '600 13px serif';
    ctx.fillText('target heading', ph.x + 8, ph.y - 6);
    ctx.restore();
    handles.headingTip = ph;

    // Mark terminal points of all three curves
    if (optPts.length) {
      const e = optPts[optPts.length - 1];
      const pe = toScreen(e.x, e.y);
      ctx.save();
      ctx.beginPath(); ctx.arc(pe.x, pe.y, 5, 0, 2 * Math.PI);
      ctx.fillStyle = accent; ctx.fill();
      ctx.restore();
    }
    drawLegend([
      ['length-optimal', accent, 4.5, []],
      $('show-time-opt').checked ? ['time-optimal', accent2, 2.2, [5, 4]] : null,
      $('show-dubins').checked ? ['constant speed', '#777777', 2.2, [7, 5]] : null,
    ].filter(Boolean));
  }

  function drawLegend(rows) {
    ctx.save();
    ctx.font = '13px serif';
    const x = width() - 154, y = height() - 24 - 19 * rows.length;
    ctx.fillStyle = 'rgba(250,248,242,0.92)';
    ctx.fillRect(x, y, 146, 8 + 19 * rows.length);
    rows.forEach(([text, color, lw, dash], i) => {
      const yy = y + 13 + 19 * i;
      ctx.strokeStyle = color; ctx.lineWidth = lw; ctx.setLineDash(dash);
      ctx.beginPath(); ctx.moveTo(x + 8, yy); ctx.lineTo(x + 36, yy); ctx.stroke(); ctx.setLineDash([]);
      ctx.fillStyle = cssVar('--ink'); ctx.fillText(text, x + 44, yy + 4);
    });
    ctx.restore();
  }

  function updateReadout() {
    if (!lastResult) return;
    const amax = hdg.amax;
    const opt = lastResult.opt;
    const dub = lastResult.dubins;
    const to = lastResult.timeOpt;
    const dDeg = ((lastResult.dth * 180) / Math.PI).toFixed(1);
    const sign = lastResult.dth >= 0 ? '+' : '';
    $('word-out').textContent = opt.type + ' (heading change ' + sign + dDeg + ' deg)';
    $('len-out').textContent = opt.length.toFixed(3) + ' m (time ' + opt.duration.toFixed(3) +
      ' s, final speed ' + opt.vf.toFixed(3) + ' m/s)';
    $('spd-out').textContent = 'time-optimal: ' + to.length.toFixed(3) + ' m (time ' + to.duration.toFixed(3) + ' s)';
    $('cmp-out').textContent = 'constant speed, R=' + dub.radius.toFixed(2) + ' m: ' +
      dub.length.toFixed(3) + ' m (time ' + dub.duration.toFixed(3) + ' s)';
  }

  // Dual-axis profile chart: speed ||v(s)|| (orange, left axis) and ||a(s)|| (blue, right axis) vs arc length s.
  function drawChart() {
    const w = chart.getBoundingClientRect().width;
    const h = 190;
    const dpr = window.devicePixelRatio || 1;
    chart.width = Math.max(1, Math.round(w * dpr));
    chart.height = Math.round(h * dpr);
    const c = chart.getContext('2d');
    c.setTransform(dpr, 0, 0, dpr, 0, 0);
    c.clearRect(0, 0, w, h);

    const accent = cssVar('--accent');
    const accent2 = cssVar('--accent2');
    const ink = cssVar('--ink');
    const dim = cssVar('--ink-dim');
    const border = cssVar('--panel-border');

    if (!lastResult || !lastResult.opt.pts || lastResult.opt.pts.length < 2) {
      c.fillStyle = dim;
      c.font = '13px serif';
      c.fillText('Zero-length trajectory (start and target already aligned).', 14, 28);
      return;
    }

    const pts = lastResult.opt.pts;
    const amax = hdg.amax;
    const S = Math.max(1e-6, pts[pts.length - 1].s);
    const vTop = Math.max(1.0, lastResult.opt.maxSpeed * 1.15, (lastResult.dubins ? lastResult.dubins.refSpeed * 1.15 : 0));
    const aTop = Math.max(1.0, amax * 1.2);

    const padL = 44, padR = 44, padT = 26, padB = 30;
    const plotW = Math.max(40, w - padL - padR);
    const plotH = h - padT - padB;
    const X = (s) => padL + (s / S) * plotW;
    const Yv = (v) => padT + plotH * (1 - v / vTop);
    const Ya = (a) => padT + plotH * (1 - a / aTop);

    // Subtle horizontal grid
    c.strokeStyle = border;
    c.lineWidth = 0.8;
    for (let k = 0; k <= 4; k++) {
      const y = padT + (plotH * k) / 4;
      c.beginPath(); c.moveTo(padL, y); c.lineTo(padL + plotW, y); c.stroke();
    }

    // Axes frame
    c.strokeStyle = '#888888';
    c.lineWidth = 1;
    c.beginPath();
    c.moveTo(padL, padT); c.lineTo(padL, padT + plotH);
    c.lineTo(padL + plotW, padT + plotH); c.lineTo(padL + plotW, padT);
    c.stroke();

    // Dashed horizontal a_max line (blue)
    const yAmax = Ya(amax);
    c.save();
    c.strokeStyle = accent2;
    c.globalAlpha = 0.65;
    c.lineWidth = 1.3;
    c.setLineDash([5, 4]);
    c.beginPath(); c.moveTo(padL, yAmax); c.lineTo(padL + plotW, yAmax); c.stroke();
    c.restore();

    // Reference constant speed line (gray dashed) in heading mode
    if (lastResult.dubins) {
      const yRef = Yv(lastResult.dubins.refSpeed);
      c.save();
      c.strokeStyle = '#777777';
      c.lineWidth = 1.2;
      c.setLineDash([4, 4]);
      c.beginPath(); c.moveTo(padL, yRef); c.lineTo(padL + plotW, yRef); c.stroke();
      c.restore();
    }

    // Acceleration curve ||a(s)|| (blue)
    c.save();
    c.strokeStyle = accent2;
    c.lineWidth = 2;
    c.beginPath();
    for (let i = 0; i < pts.length; i++) {
      const px = X(pts[i].s), py = Ya(pts[i].aMag);
      if (i === 0) c.moveTo(px, py);
      else c.lineTo(px, py);
    }
    c.stroke();
    c.restore();

    // Speed curve ||v(s)|| (orange)
    c.save();
    c.strokeStyle = accent;
    c.lineWidth = 2.4;
    c.beginPath();
    for (let i = 0; i < pts.length; i++) {
      const px = X(pts[i].s), py = Yv(pts[i].speed);
      if (i === 0) c.moveTo(px, py);
      else c.lineTo(px, py);
    }
    c.stroke();
    c.restore();

    // Left axis labels (speed, orange)
    c.font = '11px ui-monospace, Menlo, Consolas, monospace';
    c.fillStyle = accent;
    c.textAlign = 'right';
    c.fillText(vTop.toFixed(1), padL - 5, padT + 4);
    c.fillText((vTop / 2).toFixed(1), padL - 5, padT + plotH / 2 + 4);
    c.fillText('0', padL - 5, padT + plotH + 4);

    // Right axis labels (accel, blue)
    c.fillStyle = accent2;
    c.textAlign = 'left';
    c.fillText(amax.toFixed(1), padL + plotW + 5, yAmax + 4);
    c.fillText('0', padL + plotW + 5, padT + plotH + 4);

    // X-axis labels
    c.fillStyle = dim;
    c.textAlign = 'left';
    c.fillText('0', padL, h - 10);
    c.textAlign = 'center';
    c.fillText('arc length s (m)', padL + plotW / 2, h - 8);
    c.textAlign = 'right';
    c.fillText(S.toFixed(2), padL + plotW, h - 10);

    // Top legend (compact so it fits on 375px phone)
    c.textAlign = 'left';
    c.font = '12px serif';
    let lx = padL;
    c.fillStyle = accent;
    c.fillRect(lx, 9, 12, 3);
    c.fillStyle = ink;
    c.fillText('||v(s)|| (m/s)', lx + 16, 14);
    lx += w < 380 ? 102 : 120;
    c.fillStyle = accent2;
    c.fillRect(lx, 9, 12, 3);
    c.fillStyle = ink;
    c.fillText('||a(s)|| (m/s^2)', lx + 16, 14);
    if (w >= 430) {
      lx += 130;
      c.save();
      c.strokeStyle = accent2;
      c.setLineDash([4, 3]);
      c.beginPath(); c.moveTo(lx, 10.5); c.lineTo(lx + 14, 10.5); c.stroke();
      c.restore();
      c.fillStyle = dim;
      c.fillText('a_max bound', lx + 18, 14);
    }
  }

  function update() {
    solveCurrent();
    drawCanvas();
    updateReadout();
    drawChart();
  }

  // ---------- Pointer / touch dragging ----------
  let drag = null;

  function pointer(evt) {
    const rect = canvas.getBoundingClientRect();
    const t = evt.touches ? evt.touches[0] : evt;
    return { x: t.clientX - rect.left, y: t.clientY - rect.top };
  }

  function clampVelocity(vx, vy) {
    const v = view();
    const sp = Math.hypot(vx, vy);
    if (sp < 1e-6) return { x: v.vMin, y: 0 };
    const clamped = Math.max(v.vMin, Math.min(v.vMax, sp));
    return { x: (vx / sp) * clamped, y: (vy / sp) * clamped };
  }

  function clampPos(x, y) {
    const v = view();
    const pad = 0.25 * v.gridStep;
    return {
      x: Math.max(v.xMin + pad, Math.min(v.xMax - pad, x)),
      y: Math.max(v.yMin + pad, Math.min(v.yMax - pad, y)),
    };
  }

  function onDown(evt) {
    const pt = pointer(evt);
    const near = (q, r) => q && Math.hypot(pt.x - q.x, pt.y - q.y) <= r;

    if (near(handles.headingTip, 16)) drag = { kind: 'thetaF' };
    else if (near(handles.start && handles.start.tipScreen, 16)) drag = { kind: 'v0' };
    else if (near(handles.start && handles.start.posScreen, 16)) drag = { kind: 'start' };
    if (drag) evt.preventDefault();
  }

  function onMove(evt) {
    if (!drag) return;
    evt.preventDefault();
    const pt = pointer(evt);
    const w = toWorld(pt.x, pt.y);
    const v = view();

    if (drag.kind === 'start') {
      hdg.start = clampPos(w.x, w.y);
    } else if (drag.kind === 'v0') {
      hdg.v0 = clampVelocity((w.x - hdg.start.x) / v.velScale, (w.y - hdg.start.y) / v.velScale);
    } else if (drag.kind === 'thetaF') {
      hdg.thetaF = Math.atan2(w.y - hdg.start.y, w.x - hdg.start.x);
      const deg = Math.round((hdg.thetaF * 180) / Math.PI);
      $('theta-f').value = String(deg);
      $('theta-f-val').textContent = deg + ' deg';
    }
    update();
  }

  const onUp = () => { if (drag) { drag = null; drawCanvas(); } };

  canvas.addEventListener('mousedown', onDown);
  window.addEventListener('mousemove', onMove);
  window.addEventListener('mouseup', onUp);
  canvas.addEventListener('touchstart', onDown, { passive: false });
  window.addEventListener('touchmove', onMove, { passive: false });
  window.addEventListener('touchend', onUp);

  // ---------- Controls ----------
  $('amax').addEventListener('input', () => {
    const val = parseFloat($('amax').value);
    hdg.amax = val;
    $('amax-val').textContent = val.toFixed(1) + ' m/s^2';
    update();
  });

  $('theta-f').addEventListener('input', () => {
    const deg = parseFloat($('theta-f').value);
    hdg.thetaF = (deg * Math.PI) / 180;
    $('theta-f-val').textContent = Math.round(deg) + ' deg';
    update();
  });

  ['show-dubins', 'show-accel', 'show-time-opt'].forEach((id) => {
    $(id).addEventListener('change', () => { drawCanvas(); drawChart(); });
  });

  $('paper-btn').addEventListener('click', () => {
    hdg = defaultHeading();
    syncSlidersFromState();
    update();
  });

  $('reset-btn').addEventListener('click', () => {
    hdg = defaultHeading();
    syncSlidersFromState();
    update();
  });

  function resize() {
    const w = width();
    const dpr = window.devicePixelRatio || 1;
    if (!win) {
      canvas.width = Math.max(1, Math.round(w * dpr));
      canvas.height = Math.max(1, Math.round(w * dpr));
      ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    }
    drawCanvas();
    drawChart();
  }

  // Expose state snapshot for automated verification
  window.__alysoidDebug = () => ({
    hdg,
    result: lastResult,
    verify: lastVerify,
  });

  window.addEventListener('resize', resize);
  syncSlidersFromState();
  solveCurrent();
  resize();
  updateReadout();

  const clampInView = (x, y, v) => {
    const pad = 0.25 * v.gridStep;
    return {
      x: Math.max(v.xMin + pad, Math.min(v.xMax - pad, x)),
      y: Math.max(v.yMin + pad, Math.min(v.yMax - pad, y)),
    };
  };
  const clampVelInView = (vx, vy, v) => {
    const sp = Math.hypot(vx, vy);
    if (sp < 1e-6) return { x: v.vMin, y: 0 };
    const c = Math.max(v.vMin, Math.min(v.vMax, sp));
    return { x: (vx / sp) * c, y: (vy / sp) * c };
  };
  const rotVec = (vel, dth) => {
    const c = Math.cos(dth), s = Math.sin(dth);
    return { x: vel.x * c - vel.y * s, y: vel.x * s + vel.y * c };
  };
  const parseVec = (raw, n) => {
    if (typeof raw !== 'string' || !raw) return null;
    const arr = raw.split(',').map(parseFloat);
    return arr.length === n && arr.every(Number.isFinite) ? arr : null;
  };

  (window.__dubinsShareProviders = window.__dubinsShareProviders || []).push({
    get: () => ({
      hs: [hdg.start.x, hdg.start.y, hdg.v0.x, hdg.v0.y],
    }),
    set: (p, params) => {
      let changed = false;
      const g = (k) => (params ? params.get(k) : p[k]);
      const hs = parseVec(g('hs'), 4);
      if (hs) {
        hdg.start = clampInView(hs[0], hs[1], HDG_VIEW);
        hdg.v0 = clampVelInView(hs[2], hs[3], HDG_VIEW);
        changed = true;
      }
      if (changed) update();
    },
  });
  if (window.DubinsShare && window.DubinsShare.sync) window.DubinsShare.sync();

  (window.__dubinsA11yMarkers = window.__dubinsA11yMarkers || []).push({
    canvas,
    getMarkers: () => {
      return [
        {
          id: 'start', label: 'Start pose', step: 0.4, rotStep: Math.PI / 18,
          screen: () => toScreen(hdg.start.x, hdg.start.y),
          pos: () => ({ x: hdg.start.x, y: hdg.start.y, th: Math.atan2(hdg.v0.y, hdg.v0.x) }),
          canRotate: true,
          move: (dx, dy) => { hdg.start = clampPos(hdg.start.x + dx, hdg.start.y + dy); update(); },
          rotate: (dth) => { hdg.v0 = clampVelocity(...Object.values(rotVec(hdg.v0, dth))); update(); },
        },
        {
          id: 'target-heading', label: 'Target heading handle', step: 0.4, rotStep: Math.PI / 18,
          screen: () => toScreen(hdg.start.x + 4.2 * Math.cos(hdg.thetaF), hdg.start.y + 4.2 * Math.sin(hdg.thetaF)),
          pos: () => ({ x: hdg.start.x, y: hdg.start.y, th: hdg.thetaF }),
          canRotate: true,
          move: (dx, dy) => {
            hdg.thetaF = Math.atan2(Math.sin(hdg.thetaF) + dy * 0.2, Math.cos(hdg.thetaF) + dx * 0.2);
            const deg = Math.round((hdg.thetaF * 180) / Math.PI);
            $('theta-f').value = String(deg);
            $('theta-f-val').textContent = deg + ' deg';
            update();
          },
          rotate: (dth) => {
            hdg.thetaF += dth;
            const deg = Math.round((hdg.thetaF * 180) / Math.PI);
            $('theta-f').value = String(deg);
            $('theta-f-val').textContent = deg + ' deg';
            update();
          },
        },
      ];
    },
  });
  if (window.DubinsA11y && window.DubinsA11y.flush) window.DubinsA11y.flush();
})();
