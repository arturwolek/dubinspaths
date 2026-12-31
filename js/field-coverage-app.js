// Visualizer for field coverage with headland turns.

(function () {
  const $ = (id) => document.getElementById(id);
  const SIZE = 150, TAU = 2 * Math.PI, DEG = Math.PI / 180;
  const canvas = $('canvas'), ctx = canvas.getContext('2d');
  const curvCanvas = $('curvature-canvas'), curvCtx = curvCanvas ? curvCanvas.getContext('2d') : null;
  const width = () => canvas.getBoundingClientRect().width;
  const k = () => width() / SIZE;
  const toScreen = (p) => ({ x: p.x * k(), y: width() - p.y * k() });

  // About 1 ha.
  const init = () => [{ x: 22, y: 30 }, { x: 122, y: 20 }, { x: 134, y: 100 }, { x: 72, y: 126 }, { x: 16, y: 92 }];
  let field = init(), result = null, drag = null, savedBeforeC2 = null;

  const num = (id) => parseFloat($(id).value);

  function trace(pts, close) {
    ctx.beginPath();
    pts.forEach((q, i) => { const p = toScreen(q); if (i) ctx.lineTo(p.x, p.y); else ctx.moveTo(p.x, p.y); });
    if (close) ctx.closePath();
  }

  function line(pts, color, lw, dashed) {
    ctx.strokeStyle = color; ctx.lineWidth = lw; ctx.lineCap = 'round'; ctx.lineJoin = 'round';
    ctx.setLineDash(dashed ? [5, 4] : []);
    trace(pts); ctx.stroke(); ctx.setLineDash([]);
  }

  function dot(q, color, size) {
    const p = toScreen(q);
    ctx.fillStyle = color; ctx.beginPath(); ctx.arc(p.x, p.y, size, 0, TAU); ctx.fill();
  }

  function render() {
    ctx.clearRect(0, 0, width(), width());
    for (let g = 25; g < SIZE; g += 25) {
      line([{ x: g, y: 0 }, { x: g, y: SIZE }], '#dddddd', 1);
      line([{ x: 0, y: g }, { x: SIZE, y: g }], '#dddddd', 1);
    }
    // Headland shaded, mainland light.
    ctx.fillStyle = '#e3dcc8'; trace(field, true); ctx.fill();
    if (result.inner.length) { ctx.fillStyle = '#fbfaf6'; trace(result.inner, true); ctx.fill(); }
    line([...field, field[0]], '#1c1c1c', 1.6);

    if ($('show-width').checked) {
      ctx.globalAlpha = 0.14;
      result.swaths.forEach((s) => {
        ctx.strokeStyle = '#0b5394'; ctx.lineWidth = num('width') * k() * 0.92; ctx.lineCap = 'butt';
        trace([s.start, s.end]); ctx.stroke();
      });
      ctx.globalAlpha = 1;
    }
    result.swaths.forEach((s) => line([s.start, s.end], '#0b5394', 1.5));
    result.turns.forEach((t) => {
      // Reverse motion is dashed.
      let from = 0;
      for (let i = 1; i <= t.points.length; i++) {
        if (i === t.points.length || (i > 1 && t.points[i].rev !== t.points[i - 1].rev)) {
          line(t.points.slice(from, i), '#a4450f', 2, !!t.points[i - 1].rev);
          from = i - 1;
        }
      }
    });
    if (result.swaths.length) {
      const first = result.swaths[0].start, last = result.swaths[result.swaths.length - 1].end;
      ctx.font = '600 13px serif';
      [[first, 'start', '#2e6b30'], [last, 'end', '#a4450f']].forEach(([q, text, color]) => {
        dot(q, color, 4.5);
        const p = toScreen(q);
        ctx.fillStyle = color; ctx.fillText(text, p.x + 6, p.y - 6);
      });
    }
    field.forEach((q) => dot(q, '#1c1c1c', 6));
    renderCurvature();
  }

  function renderCurvature() {
    if (!curvCanvas || !curvCtx) return;
    const panel = $('c2-curvature-panel');
    const c2On = $('c2-tight-turn-mode') && $('c2-tight-turn-mode').checked;
    if (!c2On || !result || !result.c2 || !result.turns.length) {
      if (panel) panel.hidden = true;
      return;
    }
    panel.hidden = false;
    const rect = curvCanvas.getBoundingClientRect();
    const cw = rect.width, ch = rect.height;
    if (!(cw > 10 && ch > 10)) return;
    const dpr = window.devicePixelRatio || 1;
    if (curvCanvas.width !== Math.round(cw * dpr) || curvCanvas.height !== Math.round(ch * dpr)) {
      curvCanvas.width = Math.round(cw * dpr);
      curvCanvas.height = Math.round(ch * dpr);
    }
    curvCtx.setTransform(dpr, 0, 0, dpr, 0, 0);
    curvCtx.clearRect(0, 0, cw, ch);

    const padL = 48, padR = 12, padT = 16, padB = 24;
    const pw = cw - padL - padR, ph = ch - padT - padB;
    const klim = result.c2.kappaLimit;
    const yMax = klim * 1.25;
    const nShow = Math.min(3, result.turns.length);
    const stub = Math.max(2, 0.4 * num('radius'));

    // Build turn slots along cumulative arc length s (including straight-track join stubs at k=0).
    let sTotal = stub;
    const slots = [];
    for (let i = 0; i < nShow; i++) {
      const tLen = result.turns[i].length;
      const dLen = result.c2.dubinsTurns[i].length;
      const wSlot = Math.max(tLen, dLen);
      slots.push({ sStart: sTotal, wSlot, turn: result.turns[i], dub: result.c2.dubinsTurns[i] });
      sTotal += wSlot + stub;
    }

    const sx = (s) => padL + (s / sTotal) * pw;
    const sy = (kap) => padT + ph * (0.5 - kap / (2 * yMax));

    // Subtle shading on straight-track join stubs where kappa = 0.
    curvCtx.fillStyle = 'rgba(11, 83, 148, 0.08)';
    curvCtx.fillRect(sx(0), padT, sx(stub) - sx(0), ph);
    slots.forEach((sl) => {
      const x1 = sx(sl.sStart + sl.wSlot);
      curvCtx.fillRect(x1, padT, sx(sl.sStart + sl.wSlot + stub) - x1, ph);
    });

    // Zero baseline and +-1/r curvature limit lines.
    curvCtx.strokeStyle = '#c9c3b5';
    curvCtx.lineWidth = 1;
    curvCtx.beginPath();
    curvCtx.moveTo(padL, sy(0)); curvCtx.lineTo(padL + pw, sy(0));
    curvCtx.stroke();

    curvCtx.strokeStyle = '#8a8579';
    curvCtx.setLineDash([4, 3]);
    curvCtx.beginPath();
    curvCtx.moveTo(padL, sy(klim)); curvCtx.lineTo(padL + pw, sy(klim));
    curvCtx.moveTo(padL, sy(-klim)); curvCtx.lineTo(padL + pw, sy(-klim));
    curvCtx.stroke();
    curvCtx.setLineDash([]);

    // Dubins piecewise-constant curvature (dashed gray) with discontinuous jumps.
    curvCtx.strokeStyle = '#6b6b6b';
    curvCtx.lineWidth = 1.4;
    curvCtx.setLineDash([4, 3]);
    curvCtx.beginPath();
    curvCtx.moveTo(sx(0), sy(0));
    slots.forEach((sl) => {
      curvCtx.lineTo(sx(sl.sStart), sy(0));
      let sCur = sl.sStart;
      sl.dub.segs.forEach((seg) => {
        curvCtx.lineTo(sx(sl.sStart + seg.s0), sy(seg.kappa));
        curvCtx.lineTo(sx(sl.sStart + seg.s1), sy(seg.kappa));
        sCur = sl.sStart + seg.s1;
      });
      curvCtx.lineTo(sx(sCur), sy(0));
      curvCtx.lineTo(sx(sl.sStart + sl.wSlot + stub), sy(0));
    });
    curvCtx.stroke();
    curvCtx.setLineDash([]);

    // Continuous C^2 cubic B-spline curvature (solid orange).
    curvCtx.strokeStyle = '#a4450f';
    curvCtx.lineWidth = 2;
    curvCtx.lineJoin = 'round';
    curvCtx.lineCap = 'round';
    curvCtx.beginPath();
    curvCtx.moveTo(sx(0), sy(0));
    slots.forEach((sl) => {
      curvCtx.lineTo(sx(sl.sStart), sy(0));
      const pts = sl.turn.points;
      for (let j = 0; j < pts.length; j++) {
        curvCtx.lineTo(sx(sl.sStart + pts[j].s), sy(pts[j].kappa));
      }
      curvCtx.lineTo(sx(sl.sStart + sl.turn.length), sy(0));
      curvCtx.lineTo(sx(sl.sStart + sl.wSlot + stub), sy(0));
    });
    curvCtx.stroke();

    // Axes frame and plain ASCII labels.
    curvCtx.strokeStyle = '#9b9588';
    curvCtx.lineWidth = 1;
    curvCtx.strokeRect(padL, padT, pw, ph);

    curvCtx.fillStyle = '#444444';
    curvCtx.font = '11px ui-monospace, Menlo, Consolas, monospace';
    curvCtx.textAlign = 'right';
    curvCtx.textBaseline = 'middle';
    curvCtx.fillText('+1/r', padL - 5, sy(klim));
    curvCtx.fillText('0', padL - 5, sy(0));
    curvCtx.fillText('-1/r', padL - 5, sy(-klim));

    curvCtx.textAlign = 'center';
    curvCtx.textBaseline = 'top';
    curvCtx.fillText('arc length s (m)', padL + pw / 2, padT + ph + 6);
    curvCtx.textAlign = 'left';
    curvCtx.fillText('0', padL, padT + ph + 6);
    curvCtx.textAlign = 'right';
    curvCtx.fillText(sTotal.toFixed(0) + ' m', padL + pw, padT + ph + 6);

    curvCtx.textBaseline = 'bottom';
    curvCtx.textAlign = 'left';
    curvCtx.fillStyle = '#a4450f';
    curvCtx.fillText('C2 B-spline', padL + 4, padT - 2);
    curvCtx.fillStyle = '#6b6b6b';
    curvCtx.textAlign = 'right';
    curvCtx.fillText('Dubins (step)', padL + pw - 2, padT - 2);
  }

  function readout() {
    const has = result.swaths.length > 0;
    const set = (id, text) => { $(id).textContent = has ? text : '\u2013'; };
    set('angle-out', (result.angle / DEG).toFixed(0) + '\u00b0');
    set('count-out', String(result.swaths.length));
    if (has) {
      set('swath-out', result.swathLength.toFixed(1) + ' m');
      set('turn-out', result.turnLength.toFixed(1) + ' m');
      set('path-out', result.pathLength.toFixed(1) + ' m');
      set('inplace-out', result.inPlaceLength.toFixed(1) + ' m');
      set('coverage-out', (100 * result.coverage).toFixed(1) + '%');
      set('ratio-out', (100 * result.mainlandRatio).toFixed(1) + '%');
      set('outside-out', result.outside + ' of ' + result.turns.length);
    } else {
      ['swath-out', 'turn-out', 'path-out', 'inplace-out', 'coverage-out', 'ratio-out', 'outside-out'].forEach((id) => set(id, ''));
    }
    const c2Box = $('c2-readout');
    const c2On = $('c2-tight-turn-mode') && $('c2-tight-turn-mode').checked;
    if (c2Box) c2Box.hidden = !c2On;
    if (c2On && has && result.c2) {
      const c2 = result.c2;
      $('c2-ratio-out').textContent = c2.ratioRW.toFixed(2);
      $('c2-stride-out').textContent = String(c2.stride) + ' swaths';
      $('c2-kmax-out').textContent = c2.kappaMax.toFixed(4) + ' / m';
      $('c2-klim-out').textContent = c2.kappaLimit.toFixed(4) + ' / m';
      $('c2-dubins-out').textContent = c2.dubinsPathLength.toFixed(1) + ' m / ' + c2.dubinsTurnLength.toFixed(1) + ' m';
      const dTurn = result.turnLength - c2.dubinsTurnLength;
      const pct = c2.dubinsPathLength > 0 ? (100 * dTurn / c2.dubinsPathLength) : 0;
      const sign = dTurn >= 0 ? '+' : '';
      $('c2-delta-out').textContent = sign + dTurn.toFixed(1) + ' m (' + sign + pct.toFixed(1) + '%)';
    } else if (c2On) {
      ['c2-ratio-out', 'c2-stride-out', 'c2-kmax-out', 'c2-klim-out', 'c2-dubins-out', 'c2-delta-out'].forEach((id) => { $(id).textContent = '-'; });
    }
    $('status-out').textContent = has ? '' : 'No swaths: the headland fills the field.';
  }

  // While a corner is dragged, the angle is searched in steps of 3 degrees.
  function update() {
    const objective = $('objective').value;
    const c2On = $('c2-tight-turn-mode') && $('c2-tight-turn-mode').checked;
    $('angle').disabled = objective !== 'manual';
    $('pattern').disabled = c2On;
    $('turns').disabled = c2On;
    result = FieldCoverage.plan(field, {
      width: num('width'), headland: num('headland'), radius: num('radius'),
      objective, angle: num('angle') * DEG,
      pattern: $('pattern').value, turns: $('turns').value,
      angleStep: (drag === null ? 1 : 3) * DEG,
      c2TightTurn: c2On,
    });
    if (objective !== 'manual' && result.angle !== undefined) $('angle').value = Math.round(result.angle / DEG);
    $('width-val').textContent = num('width').toFixed(1) + ' m';
    $('headland-val').textContent = num('headland').toFixed(1) + ' m';
    $('radius-val').textContent = num('radius').toFixed(1) + ' m';
    $('angle-val').textContent = num('angle').toFixed(0) + '\u00b0';
    render();
    readout();
  }

  let pending = false;
  function schedule() {
    if (pending) return;
    pending = true;
    requestAnimationFrame(() => { pending = false; update(); });
  }

  function resize() {
    const dpr = window.devicePixelRatio || 1, w = width();
    canvas.width = canvas.height = w * dpr;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    if (result) render();
  }

  function pointer(e) {
    const rect = canvas.getBoundingClientRect(), t = e.touches ? e.touches[0] : e;
    return { x: t.clientX - rect.left, y: t.clientY - rect.top };
  }
  function down(e) {
    const pt = pointer(e);
    const i = field.findIndex((q) => { const p = toScreen(q); return Math.hypot(pt.x - p.x, pt.y - p.y) < 16; });
    if (i >= 0) { drag = i; e.preventDefault(); }
  }
  // A move that would make the field nonconvex is ignored.
  function move(e) {
    if (drag === null) return;
    e.preventDefault();
    const pt = pointer(e), clamp = (v) => Math.max(2, Math.min(SIZE - 2, v));
    const next = field.slice();
    next[drag] = { x: clamp(pt.x / k()), y: clamp((width() - pt.y) / k()) };
    if (FieldCoverage.isConvex(next)) { field = next; schedule(); }
  }
  function up() { if (drag !== null) { drag = null; schedule(); } }

  canvas.addEventListener('mousedown', down);
  window.addEventListener('mousemove', move);
  window.addEventListener('mouseup', up);
  canvas.addEventListener('touchstart', down, { passive: false });
  window.addEventListener('touchmove', move, { passive: false });
  window.addEventListener('touchend', up);
  window.addEventListener('resize', resize);
  ['width', 'headland', 'radius', 'angle'].forEach((id) => $(id).addEventListener('input', schedule));
  ['objective', 'pattern', 'turns'].forEach((id) => $(id).addEventListener('change', update));
  $('show-width').addEventListener('change', render);
  if ($('c2-tight-turn-mode')) {
    $('c2-tight-turn-mode').addEventListener('change', () => {
      if ($('c2-tight-turn-mode').checked) {
        savedBeforeC2 = {
          radius: $('radius').value,
          radiusMax: $('radius').max,
          pattern: $('pattern').value,
          turns: $('turns').value,
        };
        $('radius').max = '15';
        if (num('radius') <= num('width')) {
          $('radius').value = Math.min(15, 2 * num('width')).toFixed(1);
        }
      } else if (savedBeforeC2) {
        $('radius').max = savedBeforeC2.radiusMax;
        $('radius').value = savedBeforeC2.radius;
        $('pattern').value = savedBeforeC2.pattern;
        $('turns').value = savedBeforeC2.turns;
        savedBeforeC2 = null;
      }
      update();
    });
  }
  $('reset-btn').addEventListener('click', () => {
    if ($('c2-tight-turn-mode')) $('c2-tight-turn-mode').checked = false;
    savedBeforeC2 = null;
    $('radius').max = '8';
    ['width', 'headland', 'radius', 'angle'].forEach((id) => { $(id).value = $(id).defaultValue; });
    $('objective').value = 'count';
    $('pattern').value = 'snake';
    $('turns').value = 'dubins';
    field = init(); update();
  });

  resize(); update();

  const clampFC = (v) => Math.max(2, Math.min(SIZE - 2, v));
  (window.__dubinsShareProviders = window.__dubinsShareProviders || []).push({
    get: () => ({
      poly: field.map((q) => [q.x, q.y]),
    }),
    set: (p) => {
      if (typeof p.poly !== 'string' || !p.poly) return;
      const parsed = [];
      for (const item of p.poly.split(';')) {
        const a = item.split(',').map(Number);
        if (a.length === 2 && a.every(Number.isFinite)) {
          parsed.push({ x: clampFC(a[0]), y: clampFC(a[1]) });
        }
      }
      if (parsed.length >= 3 && parsed.length <= 12 && FieldCoverage.isConvex(parsed)) {
        field = parsed;
        update();
      }
    },
  });
  if (window.DubinsShare && window.DubinsShare.sync) window.DubinsShare.sync();

  (window.__dubinsA11yMarkers = window.__dubinsA11yMarkers || []).push({
    canvas,
    getMarkers: () => field.slice(0, 12).map((q, i) => ({
      id: 'corner-' + i,
      label: 'Field corner ' + (i + 1),
      step: 4,
      fineStep: 1,
      screen: () => toScreen(field[i]),
      pos: () => field[i],
      canRotate: false,
      move: (dx, dy) => {
        if (!field[i]) return;
        const next = field.slice();
        next[i] = { x: clampFC(field[i].x + dx), y: clampFC(field[i].y + dy) };
        if (FieldCoverage.isConvex(next)) {
          field = next;
          update();
        }
      },
    })),
  });
  if (window.DubinsA11y && window.DubinsA11y.flush) window.DubinsA11y.flush();
})();
