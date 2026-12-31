// Interactive visualizer for Euler-Mumford elastica paths solved with
// Mirebeau's Fast-Marching method, plus a curvature profile chart.

(function () {
  const $ = (id) => document.getElementById(id);
  const HALF = Elastica.HALF;
  const TAU = 2 * Math.PI;
  const ORANGE = '#a4450f', BLUE = '#0b5394';

  const canvas = $('canvas'), ctx = canvas.getContext('2d');
  const chart = $('chart'), cc = chart.getContext('2d');
  const width = () => canvas.getBoundingClientRect().width;
  const k = () => width() / (2 * HALF);
  const toScreen = (x, y) => ({ x: width() / 2 + x * k(), y: width() / 2 - y * k() });

  const GRIDS = {
    coarse: { Nxy: 31, Nth: 30 },
    medium: { Nxy: 45, Nth: 36 },
    fine:   { Nxy: 61, Nth: 48 }
  };
  const PREVIEW_GRID = { Nxy: 29, Nth: 24 };

  const defaultPreset = Elastica.PRESETS.find((p) => p.id === 's-curve') || Elastica.PRESETS[0];
  let currentPreset = defaultPreset;
  let state = {
    start: { ...defaultPreset.start },
    goal: { ...defaultPreset.goal },
    xi: defaultPreset.xi,
    obstacles: defaultPreset.obstacles.map((r) => ({ ...r }))
  };

  let bikeState = {
    ell: 1.5,
    a: 1.0,
    sFrac: -0.18,
    animId: null,
    lastTs: 0
  };

  let field = null;
  let minGrid = null;
  let path = null;
  let bicycleData = null;
  let drag = null;
  let refineTimer = null;

  function activeMode() {
    return $('bicycle-soliton').checked ? 'bicycle' : 'default';
  }

  const presetSel = $('preset');
  Elastica.PRESETS.forEach((p) => {
    const opt = document.createElement('option');
    opt.value = p.id;
    opt.textContent = p.name;
    if (p.id === defaultPreset.id) opt.selected = true;
    presetSel.appendChild(opt);
  });

  function selectedGrid() {
    return GRIDS[$('grid-res').value] || GRIDS.medium;
  }

  // Fast marching gives a global grid solution. Without obstacles in the way,
  // the problem is then solved to high accuracy by shooting; otherwise the grid
  // path is refined locally with the obstacle constraints.
  let exact = null;   // last shooting solution (also reused as a warm start)
  let gridPath = null;

  function solvePath(usePreview) {
    gridPath = Elastica.extractPath(field, state.goal);
    const free = Elastica.solveFree(state.start, state.goal, state.xi,
      { paths: [gridPath], warm: exact, level: usePreview ? 0 : 1 });
    exact = free;
    if (free && Elastica.pathIsClear(free.points, state.obstacles)) {
      path = free;
      return;
    }
    const refined = gridPath.reachable
      ? Elastica.refineConstrained(gridPath, state.start, state.goal, state.xi, state.obstacles)
      : null;
    path = refined || gridPath;
  }

  function solvePDE(usePreview) {
    if (activeMode() === 'bicycle') {
      bicycleData = Elastica.computeBicycleGeodesic({
        ell: bikeState.ell,
        a: bikeState.a,
        xi: state.xi,
        halfSpan: 5.4
      });
      return;
    }
    const g = usePreview ? PREVIEW_GRID : selectedGrid();
    field = Elastica.solveField({
      start: state.start,
      xi: state.xi,
      Nxy: g.Nxy,
      Nth: g.Nth,
      half: HALF,
      obstacles: state.obstacles,
      eps: 0.1,
      K: 5,
      order: 2
    });
    minGrid = Elastica.minValueGrid(field);
    solvePath(usePreview);
  }

  function updateGoalOnly(usePreview) {
    if (activeMode() !== 'bicycle') {
      if (!field) solvePDE(false);
      else solvePath(usePreview);
    }
    render();
  }

  function drawLine(pts, color, lw, dashed) {
    if (pts.length < 2) return;
    ctx.strokeStyle = color;
    ctx.lineWidth = lw;
    ctx.lineCap = 'round';
    ctx.lineJoin = 'round';
    ctx.setLineDash(dashed ? [6, 5] : []);
    ctx.beginPath();
    for (let i = 0; i < pts.length; i++) {
      const p = toScreen(pts[i].x, pts[i].y);
      if (i === 0) ctx.moveTo(p.x, p.y);
      else ctx.lineTo(p.x, p.y);
    }
    ctx.stroke();
    ctx.setLineDash([]);
  }

  function drawLevelSets() {
    const f = field;
    const mg = minGrid;
    if (!$('show-field').checked || !f || !mg) return;
    const { Nxy, xmin, ymin, hx } = f;
    const { values, maxFinite } = mg;
    if (!(maxFinite > 0)) return;

    // Choose a clean contour spacing based on the field scale.
    const rawStep = maxFinite / 10;
    const mag = Math.pow(10, Math.floor(Math.log10(rawStep)));
    const norm = rawStep / mag;
    const step = (norm < 1.5 ? 1 : norm < 3.5 ? 2 : norm < 7.5 ? 5 : 10) * mag;

    // Smooth offscreen heatmap of min_theta U(x, y, theta) with zero cell-seam artifacts.
    const off = document.createElement('canvas');
    off.width = Nxy;
    off.height = Nxy;
    const octx = off.getContext('2d');
    const img = octx.createImageData(Nxy, Nxy);
    const data = img.data;
    const denom = maxFinite * 0.85;
    for (let iy = 0; iy < Nxy; iy++) {
      const row = Nxy - 1 - iy; // flip y for screen coordinates
      for (let ix = 0; ix < Nxy; ix++) {
        const v = values[iy * Nxy + ix];
        const p = (row * Nxy + ix) * 4;
        if (!Number.isFinite(v)) {
          data[p + 3] = 0;
          continue;
        }
        const t = Math.min(1, v / denom);
        data[p] = 11;
        data[p + 1] = 83;
        data[p + 2] = 148;
        data[p + 3] = Math.round((0.02 + 0.16 * t) * 255);
      }
    }
    octx.putImageData(img, 0, 0);
    const tl = toScreen(xmin, ymin + (Nxy - 1) * hx);
    const br = toScreen(xmin + (Nxy - 1) * hx, ymin);
    ctx.save();
    ctx.imageSmoothingEnabled = true;
    ctx.drawImage(off, tl.x, tl.y, br.x - tl.x, br.y - tl.y);
    ctx.restore();

    // Marching-squares iso-contours of min_theta U(x, y, theta).
    ctx.strokeStyle = 'rgba(11, 83, 148, 0.32)';
    ctx.lineWidth = 1;
    ctx.beginPath();
    const maxLevel = Math.min(maxFinite, step * 18);
    for (let level = step; level < maxLevel; level += step) {
      for (let iy = 0; iy < Nxy - 1; iy++) {
        const y0 = ymin + iy * hx, y1 = y0 + hx;
        for (let ix = 0; ix < Nxy - 1; ix++) {
          const v00 = values[iy * Nxy + ix];
          const v10 = values[iy * Nxy + ix + 1];
          const v01 = values[(iy + 1) * Nxy + ix];
          const v11 = values[(iy + 1) * Nxy + ix + 1];
          if (!Number.isFinite(v00) || !Number.isFinite(v10) ||
              !Number.isFinite(v01) || !Number.isFinite(v11)) continue;
          const b0 = v00 >= level ? 1 : 0;
          const b1 = v10 >= level ? 2 : 0;
          const b2 = v11 >= level ? 4 : 0;
          const b3 = v01 >= level ? 8 : 0;
          const code = b0 | b1 | b2 | b3;
          if (code === 0 || code === 15) continue;

          const x0 = xmin + ix * hx, x1 = x0 + hx;
          const pts = [];
          const interp = (va, vb, xa, ya, xb, yb) => {
            const frac = (level - va) / (vb - va);
            return toScreen(xa + frac * (xb - xa), ya + frac * (yb - ya));
          };
          if ((b0 > 0) !== (b1 > 0)) pts.push(interp(v00, v10, x0, y0, x1, y0));
          if ((b1 > 0) !== (b2 > 0)) pts.push(interp(v10, v11, x1, y0, x1, y1));
          if ((b2 > 0) !== (b3 > 0)) pts.push(interp(v11, v01, x1, y1, x0, y1));
          if ((b3 > 0) !== (b0 > 0)) pts.push(interp(v01, v00, x0, y1, x0, y0));
          if (pts.length >= 2) {
            ctx.moveTo(pts[0].x, pts[0].y);
            ctx.lineTo(pts[1].x, pts[1].y);
          }
          if (pts.length === 4) {
            ctx.moveTo(pts[2].x, pts[2].y);
            ctx.lineTo(pts[3].x, pts[3].y);
          }
        }
      }
    }
    ctx.stroke();
  }

  function drawGrid() {
    const w = width();
    ctx.clearRect(0, 0, w, w);
    drawLevelSets();
    for (let g = -HALF; g <= HALF; g++) {
      drawLine([{ x: g, y: -HALF }, { x: g, y: HALF }], g ? 'rgba(180,175,165,0.5)' : '#888888', 1, false);
      drawLine([{ x: -HALF, y: g }, { x: HALF, y: g }], g ? 'rgba(180,175,165,0.5)' : '#888888', 1, false);
    }
  }

  function drawObstacles() {
    for (const r of state.obstacles) {
      const p0 = toScreen(r.x0, r.y1);
      const p1 = toScreen(r.x1, r.y0);
      ctx.fillStyle = '#d8d3c8';
      ctx.strokeStyle = '#6b665c';
      ctx.lineWidth = 1.5;
      ctx.fillRect(p0.x, p0.y, p1.x - p0.x, p1.y - p0.y);
      ctx.strokeRect(p0.x, p0.y, p1.x - p0.x, p1.y - p0.y);
    }
  }

  function drawPose(cfg, color, label) {
    const p = toScreen(cfg.x, cfg.y), len = 0.6 * k(), h = 0.95 * k();
    ctx.save();
    ctx.translate(p.x, p.y);
    ctx.rotate(-cfg.th);
    ctx.fillStyle = color;
    ctx.beginPath();
    ctx.moveTo(len, 0);
    ctx.lineTo(-len * 0.6, len * 0.42);
    ctx.lineTo(-len * 0.3, 0);
    ctx.lineTo(-len * 0.6, -len * 0.42);
    ctx.closePath();
    ctx.fill();
    ctx.restore();

    ctx.fillStyle = color;
    ctx.globalAlpha = 0.55;
    ctx.beginPath();
    ctx.arc(p.x + h * Math.cos(cfg.th), p.y - h * Math.sin(cfg.th), 6, 0, TAU);
    ctx.fill();
    ctx.globalAlpha = 1;

    ctx.fillStyle = '#1c1c1c';
    ctx.font = '600 15px serif';
    ctx.fillText(label, p.x + 10, p.y - 10);
  }

  function currentBikeSample() {
    if (!bicycleData || !bicycleData.samples.length) return null;
    const arr = bicycleData.samples;
    const idx = Math.max(0, Math.min(arr.length - 1, Math.round(((bikeState.sFrac + 1) * 0.5) * (arr.length - 1))));
    return arr[idx];
  }

  function drawBicycleScene() {
    const w = width();
    ctx.clearRect(0, 0, w, w);
    if (!bicycleData) return;

    const samples = bicycleData.samples;
    let maxCoord = 4.6;
    for (let i = 0; i < samples.length; i++) {
      const p = samples[i];
      maxCoord = Math.max(maxCoord, Math.abs(p.fx), Math.abs(p.fy), Math.abs(p.bx), Math.abs(p.by), Math.abs(p.ffx), Math.abs(p.ffy));
    }
    const viewHalf = maxCoord > 4.6 ? Math.ceil(maxCoord * 1.06) : 5;
    const scale = w / (2 * viewHalf);
    // Shift vertically so directrix y=0 sits cleanly in the lower half of the canvas
    const yShift = bicycleData.isSoliton ? -bicycleData.ell * 0.65 : -0.5 * (bicycleData.ell / bicycleData.a);
    const ptScr = (wx, wy) => ({
      x: w / 2 + wx * scale,
      y: w / 2 - (wy + yShift) * scale
    });

    // Background grid
    const step = viewHalf > 8 ? 2 : 1;
    ctx.lineWidth = 1;
    for (let g = -viewHalf; g <= viewHalf; g += step) {
      const x0 = ptScr(g, -viewHalf - yShift), x1 = ptScr(g, viewHalf - yShift);
      ctx.strokeStyle = g === 0 ? '#999999' : 'rgba(180,175,165,0.45)';
      ctx.beginPath(); ctx.moveTo(x0.x, 0); ctx.lineTo(x1.x, w); ctx.stroke();

      const y0 = ptScr(-viewHalf, g), y1 = ptScr(viewHalf, g);
      ctx.strokeStyle = g === 0 ? '#888888' : 'rgba(180,175,165,0.45)';
      ctx.beginPath(); ctx.moveTo(0, y0.y); ctx.lineTo(w, y1.y); ctx.stroke();
    }

    // Directrix (y = 0)
    const dL = ptScr(-viewHalf, 0), dR = ptScr(viewHalf, 0);
    ctx.strokeStyle = '#777777';
    ctx.lineWidth = 1.2;
    ctx.setLineDash([4, 4]);
    ctx.beginPath(); ctx.moveTo(dL.x, dL.y); ctx.lineTo(dR.x, dR.y); ctx.stroke();
    ctx.setLineDash([]);

    function traceTrack(getter, color, lw, dashed) {
      ctx.strokeStyle = color;
      ctx.lineWidth = lw;
      ctx.lineCap = 'round';
      ctx.lineJoin = 'round';
      ctx.setLineDash(dashed ? [6, 5] : []);
      ctx.beginPath();
      for (let i = 0; i < samples.length; i++) {
        const [wx, wy] = getter(samples[i]);
        const p = ptScr(wx, wy);
        if (i === 0) ctx.moveTo(p.x, p.y);
        else ctx.lineTo(p.x, p.y);
      }
      ctx.stroke();
      ctx.setLineDash([]);
    }

    // Flipped front track Phi(b, f) = (b, 2b - f)
    if ($('bike-flip').checked) {
      traceTrack((s) => [s.ffx, s.ffy], '#6b665c', 2.0, true);
    }
    // Rear wheel track b(t) (tractrix for a = 1)
    traceTrack((s) => [s.bx, s.by], BLUE, 2.5, false);
    // Front wheel track f(t) (Euler soliton / non-inflectional elastica)
    traceTrack((s) => [s.fx, s.fy], ORANGE, 3.2, false);

    // Draw current bicycle pose
    const cur = currentBikeSample();
    if (cur) {
      const pb = ptScr(cur.bx, cur.by);
      const pf = ptScr(cur.fx, cur.fy);
      const pff = ptScr(cur.ffx, cur.ffy);

      // Flipped frame segment (b -> 2b - f)
      if ($('bike-flip').checked) {
        ctx.strokeStyle = 'rgba(107, 102, 92, 0.7)';
        ctx.lineWidth = 2;
        ctx.setLineDash([4, 4]);
        ctx.beginPath(); ctx.moveTo(pb.x, pb.y); ctx.lineTo(pff.x, pff.y); ctx.stroke();
        ctx.setLineDash([]);
        ctx.fillStyle = '#6b665c';
        ctx.beginPath(); ctx.arc(pff.x, pff.y, 4.5, 0, TAU); ctx.fill();
      }

      // Wheelbase frame rod (b -> f)
      ctx.strokeStyle = '#1c1c1c';
      ctx.lineWidth = 3.2;
      ctx.beginPath(); ctx.moveTo(pb.x, pb.y); ctx.lineTo(pf.x, pf.y); ctx.stroke();

      // Rear wheel tire aligned along frame direction (cos th, sin th)
      const tireLen = Math.max(10, 0.24 * bicycleData.ell * scale);
      function drawWheel(pt, angle, color) {
        ctx.save();
        ctx.translate(pt.x, pt.y);
        ctx.rotate(-angle);
        ctx.strokeStyle = color;
        ctx.lineWidth = 5;
        ctx.lineCap = 'round';
        ctx.beginPath();
        ctx.moveTo(-tireLen, 0);
        ctx.lineTo(tireLen, 0);
        ctx.stroke();
        ctx.fillStyle = '#ffffff';
        ctx.beginPath();
        ctx.arc(0, 0, 2.5, 0, TAU);
        ctx.fill();
        ctx.restore();
      }
      const frontHeading = Math.atan2(cur.dfy, cur.dfx);
      drawWheel(pb, cur.th, BLUE);
      drawWheel(pf, frontHeading, ORANGE);

      // Subtle steering angle arc at front wheel
      ctx.save();
      ctx.strokeStyle = 'rgba(164, 69, 15, 0.45)';
      ctx.lineWidth = 1.6;
      const arcR = tireLen * 1.15;
      const a0 = -cur.th;
      const a1 = -frontHeading;
      let dAng = a1 - a0;
      while (dAng > Math.PI) dAng -= TAU;
      while (dAng < -Math.PI) dAng += TAU;
      ctx.beginPath();
      ctx.arc(pf.x, pf.y, arcR, a0, a0 + dAng, dAng < 0);
      ctx.stroke();
      ctx.restore();

      ctx.fillStyle = '#1c1c1c';
      ctx.font = '600 13px serif';
      const fOffX = pf.x >= pb.x ? 12 : -68;
      const bOffX = pb.x <= pf.x ? -68 : 12;
      ctx.fillText('front f(s)', pf.x + fOffX, pf.y - 10);
      ctx.fillText('rear b(s)', pb.x + bOffX, pb.y + 18);
    }

    // Compact legend in upper-left
    ctx.save();
    ctx.fillStyle = 'rgba(255, 255, 255, 0.88)';
    ctx.strokeStyle = '#d8d3c8';
    ctx.lineWidth = 1;
    const legH = $('bike-flip').checked ? 62 : 44;
    ctx.fillRect(10, 10, 212, legH);
    ctx.strokeRect(10, 10, 212, legH);
    ctx.font = '13px serif';
    const items = [
      { color: ORANGE, dash: false, label: bicycleData.isSoliton ? 'front: Euler soliton' : 'front: non-inflectional elastica' },
      { color: BLUE, dash: false, label: bicycleData.isSoliton ? 'rear: tractrix (no-skid)' : 'rear: no-skid back track' }
    ];
    if ($('bike-flip').checked) {
      items.push({ color: '#6b665c', dash: true, label: bicycleData.isSoliton ? 'flip Phi: straight line' : 'flip Phi: dual front track' });
    }
    items.forEach((it, idx) => {
      const ly = 25 + idx * 18;
      ctx.strokeStyle = it.color;
      ctx.lineWidth = 2.5;
      ctx.setLineDash(it.dash ? [5, 4] : []);
      ctx.beginPath(); ctx.moveTo(18, ly - 4); ctx.lineTo(42, ly - 4); ctx.stroke();
      ctx.setLineDash([]);
      ctx.fillStyle = '#1c1c1c';
      ctx.fillText(it.label, 48, ly);
    });
    ctx.restore();
  }

  function plotCurvature() {
    const w = chart.clientWidth, h = chart.clientHeight, dpr = window.devicePixelRatio || 1;
    if (w <= 0 || h <= 0) return;
    chart.width = w * dpr;
    chart.height = h * dpr;
    cc.setTransform(dpr, 0, 0, dpr, 0, 0);
    cc.clearRect(0, 0, w, h);

    const mode = activeMode();
    if (mode === 'bicycle' && bicycleData) {
      const samples = bicycleData.samples;
      const S = bicycleData.frontLength > 1e-6 ? bicycleData.frontLength : 1;
      const lim = Math.max(0.5, bicycleData.kappaMax * 1.22);
      const x = (s) => 52 + (w - 64) * (s / S);
      const y = (kv) => h - 24 - (h - 44) * Math.max(0, Math.min(lim, kv)) / lim;

      cc.font = '12px serif';
      cc.fillStyle = '#1c1c1c';
      cc.lineWidth = 1;
      const refs = [[0, '0'], [bicycleData.kappaMax, bicycleData.kappaMax.toFixed(2)]];
      if (bicycleData.kappaMin > 1e-3) refs.push([bicycleData.kappaMin, bicycleData.kappaMin.toFixed(2)]);
      refs.forEach(([kv, label]) => {
        cc.strokeStyle = kv ? '#888888' : '#cccccc';
        cc.setLineDash(kv ? [3, 3] : []);
        cc.beginPath(); cc.moveTo(x(0), y(kv)); cc.lineTo(x(S), y(kv)); cc.stroke();
        cc.fillText(label, 6, y(kv) + 4);
      });
      cc.setLineDash([]);

      cc.strokeStyle = ORANGE;
      cc.lineWidth = 2.4;
      cc.beginPath();
      for (let i = 0; i < samples.length; i++) {
        const sx = x(samples[i].sFront), sy = y(samples[i].kappa);
        if (i === 0) cc.moveTo(sx, sy);
        else cc.lineTo(sx, sy);
      }
      cc.stroke();

      const cur = currentBikeSample();
      if (cur) {
        const cx = x(cur.sFront), cy = y(cur.kappa);
        cc.strokeStyle = 'rgba(11, 83, 148, 0.5)';
        cc.setLineDash([3, 3]);
        cc.beginPath(); cc.moveTo(cx, 18); cc.lineTo(cx, h - 24); cc.stroke();
        cc.setLineDash([]);
        cc.fillStyle = BLUE;
        cc.beginPath(); cc.arc(cx, cy, 4.5, 0, TAU); cc.fill();
      }

      cc.fillStyle = '#1c1c1c';
      cc.fillText(bicycleData.isSoliton ? 'front curvature (2/l sech(t/l))' : 'front curvature kappa(s)', 6, 13);
      cc.fillText('front arc length (0 to ' + S.toFixed(2) + ')', Math.max(52, w - 180), h - 5);
      return;
    }

    const activeP = path;
    const kRef = 1 / state.xi;
    const peak1 = activeP && activeP.reachable ? activeP.maxKappa : kRef;
    const peak2 = 0;
    const lim = Math.max(1.5 * kRef, Math.max(peak1, peak2) * 1.18);
    const S1 = activeP && activeP.reachable && activeP.length > 1e-6 ? activeP.length : 1;
    const S2 = 0;
    const S = Math.max(S1, S2);

    const x = (s) => 52 + (w - 64) * (s / S);
    const y = (kv) => h / 2 - 2 - (h / 2 - 22) * Math.max(-lim, Math.min(lim, kv)) / lim;

    cc.font = '12px serif';
    cc.fillStyle = '#1c1c1c';
    cc.lineWidth = 1;
    [[0, '0'], [kRef, '+' + kRef.toFixed(2)], [-kRef, (-kRef).toFixed(2)]].forEach(([kv, label]) => {
      cc.strokeStyle = kv ? '#888888' : '#cccccc';
      cc.setLineDash(kv ? [3, 3] : []);
      cc.beginPath();
      cc.moveTo(x(0), y(kv));
      cc.lineTo(x(S), y(kv));
      cc.stroke();
      cc.fillText(label, 6, y(kv) + 4);
    });
    cc.setLineDash([]);

    if (activeP && activeP.reachable && activeP.points.length > 1) {
      cc.strokeStyle = ORANGE;
      cc.lineWidth = 2.4;
      cc.beginPath();
      activeP.points.forEach((p, i) => {
        if (i === 0) cc.moveTo(x(p.s), y(p.k));
        else cc.lineTo(x(p.s), y(p.k));
      });
      cc.stroke();
    }

    cc.fillStyle = '#1c1c1c';
    cc.fillText('curvature (left +, right -)', 6, 13);
    cc.fillText('arc length (0 to ' + (activeP && activeP.reachable ? activeP.length.toFixed(2) : '--') + ')', Math.max(52, w - 160), h - 5);
  }

  function render() {
    const mode = activeMode();
    $('xi-val').textContent = state.xi.toFixed(2);
    $('bike-ell-val').textContent = bikeState.ell.toFixed(2);
    $('bike-a-val').textContent = bikeState.a.toFixed(2);

    if (mode === 'bicycle') {
      drawBicycleScene();
      const cur = currentBikeSample();
      if (bicycleData && cur) {
        $('bike-s-val').textContent = cur.t.toFixed(2);
        const regLabel = bicycleData.isSoliton
          ? 'Euler soliton (metric line)'
          : (bicycleData.regime === 'wide' ? 'wide NIE' : 'narrow NIE');
        $('bike-regime-out').textContent = regLabel;
        $('bike-len-out').textContent = `${bicycleData.frontLength.toFixed(2)} / ${bicycleData.rearLength.toFixed(2)}`;
        $('bike-bend-out').textContent = bicycleData.bendingIntegral.toFixed(3);
        $('bike-cost-out').textContent = bicycleData.elasticaCost.toFixed(3);
        $('bike-steer-out').textContent = `${(cur.steer * 180 / Math.PI).toFixed(1)} deg`;
        $('bike-kappa-out').textContent = cur.kappa.toFixed(3);
        $('bike-geom-out').textContent = `l = ${bicycleData.ell.toFixed(2)}, w = ${bicycleData.width.toFixed(2)}`;
      }
      plotCurvature();
      return;
    }

    drawGrid();
    drawObstacles();
    if (path && path.reachable) {
      drawLine(path.points, ORANGE, 3, false);
    }
    drawPose(state.start, BLUE, 'start');
    drawPose(state.goal, ORANGE, 'goal');

    if (path && path.reachable) {
      $('cost-out').textContent = path.cost.toFixed(3);
      $('len-out').textContent = path.length.toFixed(3);
      $('bend-out').textContent = path.bending.toFixed(3);
      $('kmax-out').textContent = path.maxKappa.toFixed(3);
      $('pde-out').textContent = gridPath.reachable ? gridPath.pdeValue.toFixed(3) : '--';
      $('method-out').textContent = path.exact
        ? 'shooting on the Hamilton equations (residual ' + path.residual.toExponential(1) + ')'
        : (path.refined
          ? 'grid path refined with obstacle constraints (local minimum)'
          : 'fast marching grid path (coarse)');
    } else {
      $('cost-out').textContent = 'blocked';
      $('len-out').textContent = '--';
      $('bend-out').textContent = '--';
      $('kmax-out').textContent = '--';
      $('pde-out').textContent = '--';
      $('method-out').textContent = '--';
    }
    if (field) {
      $('grid-out').textContent = `${field.Nxy} x ${field.Nxy} x ${field.Nth} (${Math.round(field.solveTimeMs)} ms)`;
    }
    plotCurvature();
  }

  function stopBikeAnim() {
    if (bikeState.animId !== null) {
      cancelAnimationFrame(bikeState.animId);
      bikeState.animId = null;
    }
    $('bike-animate').checked = false;
  }

  function stepBikeAnim(ts) {
    if (activeMode() !== 'bicycle' || !$('bike-animate').checked) {
      bikeState.animId = null;
      return;
    }
    if (!bikeState.lastTs) bikeState.lastTs = ts;
    const dt = Math.min(0.05, (ts - bikeState.lastTs) / 1000);
    bikeState.lastTs = ts;
    bikeState.sFrac += 0.22 * dt;
    if (bikeState.sFrac > 1) bikeState.sFrac = -1;
    $('bike-s').value = bikeState.sFrac.toFixed(2);
    render();
    bikeState.animId = requestAnimationFrame(stepBikeAnim);
  }

  function syncModeUI() {
    const mode = activeMode();
    $('bicycle-controls').hidden = mode !== 'bicycle';
    $('bicycle-readout').hidden = mode !== 'bicycle';
    $('default-readout').hidden = mode === 'bicycle';
    if (mode !== 'bicycle') stopBikeAnim();
  }

  function scheduleRefine() {
    if (refineTimer) clearTimeout(refineTimer);
    refineTimer = setTimeout(() => {
      refineTimer = null;
      solvePDE(false);
      render();
    }, 90);
  }

  function fullUpdate(usePreview) {
    solvePDE(usePreview);
    render();
    if (usePreview && activeMode() !== 'bicycle') scheduleRefine();
  }

  function resize() {
    const dpr = window.devicePixelRatio || 1, w = width();
    canvas.width = canvas.height = w * dpr;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    render();
  }

  function clampCoord(v) {
    return Math.max(-HALF + 0.15, Math.min(HALF - 0.15, v));
  }

  function pointer(e) {
    const rect = canvas.getBoundingClientRect(), t = e.touches ? e.touches[0] : e;
    return { x: t.clientX - rect.left, y: t.clientY - rect.top };
  }

  function down(e) {
    if (activeMode() === 'bicycle') return;
    const pt = pointer(e);
    for (const [mode, reach] of [['rotate', 13], ['move', 0.72 * k()]]) {
      for (const which of ['goal', 'start']) {
        const c = state[which], p = toScreen(c.x, c.y), h = mode === 'rotate' ? 0.95 * k() : 0;
        if (Math.hypot(pt.x - p.x - h * Math.cos(c.th), pt.y - p.y + h * Math.sin(c.th)) < reach) {
          drag = { which, mode };
          e.preventDefault();
          return;
        }
      }
    }
  }

  let pending = false;
  function move(e) {
    if (!drag) return;
    e.preventDefault();
    const pt = pointer(e);
    const x = (pt.x - width() / 2) / k(), y = (width() / 2 - pt.y) / k();
    const c = state[drag.which];
    if (drag.mode === 'move') {
      c.x = clampCoord(x);
      c.y = clampCoord(y);
    } else {
      c.th = Math.atan2(y - c.y, x - c.x);
    }
    if (!pending) {
      pending = true;
      requestAnimationFrame(() => {
        pending = false;
        if (drag && drag.which === 'goal') {
          updateGoalOnly(true);
        } else {
          fullUpdate(true);
        }
      });
    }
  }

  function up() {
    if (!drag) return;
    const needsFull = drag.which === 'start';
    drag = null;
    if (needsFull) {
      if (refineTimer) { clearTimeout(refineTimer); refineTimer = null; }
      fullUpdate(false);
    } else {
      updateGoalOnly(false);
    }
  }

  function applyPreset(preset) {
    currentPreset = preset;
    state = {
      start: { ...preset.start },
      goal: { ...preset.goal },
      xi: preset.xi,
      obstacles: preset.obstacles.map((r) => ({ ...r }))
    };
    exact = null;
    $('xi').value = String(preset.xi);
    fullUpdate(false);
  }

  canvas.addEventListener('mousedown', down);
  window.addEventListener('mousemove', move);
  window.addEventListener('mouseup', up);
  canvas.addEventListener('touchstart', down, { passive: false });
  window.addEventListener('touchmove', move, { passive: false });
  window.addEventListener('touchend', up);
  window.addEventListener('resize', resize);

  $('xi').addEventListener('input', () => {
    state.xi = parseFloat($('xi').value);
    fullUpdate(true);
  });
  $('xi').addEventListener('change', () => {
    state.xi = parseFloat($('xi').value);
    if (refineTimer) { clearTimeout(refineTimer); refineTimer = null; }
    fullUpdate(false);
  });
  $('grid-res').addEventListener('change', () => fullUpdate(false));
  $('show-field').addEventListener('change', render);
  presetSel.addEventListener('change', () => {
    const found = Elastica.PRESETS.find((p) => p.id === presetSel.value);
    if (found) applyPreset(found);
  });
  $('reset-btn').addEventListener('click', () => {
    if (activeMode() === 'bicycle') {
      stopBikeAnim();
      bikeState.ell = 1.5;
      bikeState.a = 1.0;
      bikeState.sFrac = -0.18;
      $('bike-ell').value = '1.5';
      $('bike-a').value = '1.0';
      $('bike-s').value = '-0.18';
      $('bike-flip').checked = true;
      fullUpdate(false);
      return;
    }
    applyPreset(currentPreset);
  });

  // Bicycle tracks and Euler soliton mode
  $('bicycle-soliton').addEventListener('change', () => {
    syncModeUI();
    fullUpdate(false);
  });
  $('bike-ell').addEventListener('input', () => {
    bikeState.ell = parseFloat($('bike-ell').value);
    fullUpdate(false);
  });
  $('bike-a').addEventListener('input', () => {
    bikeState.a = parseFloat($('bike-a').value);
    fullUpdate(false);
  });
  $('bike-s').addEventListener('input', () => {
    bikeState.sFrac = parseFloat($('bike-s').value);
    render();
  });
  $('bike-flip').addEventListener('change', render);
  $('bike-animate').addEventListener('change', () => {
    if ($('bike-animate').checked && activeMode() === 'bicycle') {
      bikeState.lastTs = 0;
      bikeState.animId = requestAnimationFrame(stepBikeAnim);
    } else if (bikeState.animId !== null) {
      cancelAnimationFrame(bikeState.animId);
      bikeState.animId = null;
    }
  });

  // Expose lightweight hooks for automated browser verification.
  window.ElasticaApp = {
    getState: () => state,
    getPath: () => path,
    getField: () => field,
    getMode: activeMode,
    getBicycleData: () => bicycleData,
    setMode: (mode) => {
      $('bicycle-soliton').checked = mode === 'bicycle';
      syncModeUI();
      fullUpdate(false);
    },
    applyPresetById: (id) => {
      const found = Elastica.PRESETS.find((p) => p.id === id);
      if (found) {
        presetSel.value = id;
        applyPreset(found);
      }
    }
  };

  syncModeUI();
  solvePDE(false);
  resize();

  (window.__dubinsShareProviders = window.__dubinsShareProviders || []).push({
    get: () => ({
      start: [state.start.x, state.start.y, state.start.th],
      goal: [state.goal.x, state.goal.y, state.goal.th],
    }),
    set: (p) => {
      let changed = false;
      if (Array.isArray(p.start) && p.start.length === 3 && p.start.every(Number.isFinite)) {
        state.start.x = clampCoord(p.start[0]);
        state.start.y = clampCoord(p.start[1]);
        state.start.th = p.start[2];
        changed = true;
      }
      if (Array.isArray(p.goal) && p.goal.length === 3 && p.goal.every(Number.isFinite)) {
        state.goal.x = clampCoord(p.goal[0]);
        state.goal.y = clampCoord(p.goal[1]);
        state.goal.th = p.goal[2];
        changed = true;
      }
      if (changed) fullUpdate(false);
    },
  });
  if (window.DubinsShare && window.DubinsShare.sync) window.DubinsShare.sync();

  (window.__dubinsA11yMarkers = window.__dubinsA11yMarkers || []).push({
    canvas,
    getMarkers: () => [
      {
        id: 'start', label: 'Start pose', step: 0.25, rotStep: Math.PI / 18,
        screen: () => toScreen(state.start.x, state.start.y),
        pos: () => state.start,
        canRotate: () => activeMode() !== 'bicycle',
        move: (dx, dy) => {
          if (activeMode() === 'bicycle') return;
          state.start.x = clampCoord(state.start.x + dx);
          state.start.y = clampCoord(state.start.y + dy);
          fullUpdate(false);
        },
        rotate: (dth) => {
          if (activeMode() === 'bicycle') return;
          state.start.th += dth;
          fullUpdate(false);
        },
      },
      {
        id: 'goal', label: 'Goal pose', step: 0.25, rotStep: Math.PI / 18,
        screen: () => toScreen(state.goal.x, state.goal.y),
        pos: () => state.goal,
        canRotate: () => activeMode() !== 'bicycle',
        move: (dx, dy) => {
          if (activeMode() === 'bicycle') return;
          state.goal.x = clampCoord(state.goal.x + dx);
          state.goal.y = clampCoord(state.goal.y + dy);
          updateGoalOnly(false);
        },
        rotate: (dth) => {
          if (activeMode() === 'bicycle') return;
          state.goal.th += dth;
          updateGoalOnly(false);
        },
      },
    ],
  });
  if (window.DubinsA11y && window.DubinsA11y.flush) window.DubinsA11y.flush();
})();
