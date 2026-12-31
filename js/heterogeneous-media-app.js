// Interactive canvas application for Dubins paths in heterogeneous media.
(() => {
  const HALF = 6;
  const $ = (id) => document.getElementById(id);

  const canvas = $('canvas');
  const ctx = canvas.getContext('2d');

  const modeSel = $('mode-select');
  const presetSel = $('preset-select');
  const curPanel = $('curvature-controls');
  const spdPanel = $('speed-controls');
  const rLoEl = $('r-lo'), rUpEl = $('r-up');
  const vUpEl = $('v-up'), vLoEl = $('v-lo'), omegaEl = $('omega-max');
  const ybEl = $('y-bound');
  const showBaseEl = $('show-baseline');
  const showMarksEl = $('show-marks');
  const resetBtn = $('reset-btn');
  const mode3dEl = $('hetero-3d-mode');
  const panel2d = $('hetero-2d-panel');
  const panel3d = $('hetero-3d-panel');
  const chart3d = $('curv-3d-chart');
  const chartCtx = chart3d ? chart3d.getContext('2d') : null;
  const preset3dSel = $('preset-3d');
  const c0El = $('c0-3d'), zrEl = $('zr-3d'), zfEl = $('zf-3d'), chifEl = $('chif-3d'), gamfEl = $('gamf-3d');
  const view3dSel = $('view-3d'), showConst3dEl = $('show-const-3d');

  const is3D = () => !!(mode3dEl && mode3dEl.checked);
  const VIEWS_3D = { oblique: [-52, 24], top: [-90, 89.5], side: [-90, 0] };
  const state3d = {
    presetId: 'case3',
    x0: { x: 0, y: 0, z: 5, gam: Math.PI / 2, chi: (5 * Math.PI) / 6 },
    xf: { x: 15, y: 15, z: 25, gam: -Math.PI / 12, chi: Math.PI / 3 },
    c0: 1.4,
    zr: 7.5,
    az: -52,
    el: 24
  };
  let last3DResult = null;
  let drag3d = null;

  const DEFAULT_PRESET = {
    curvature: 'vertical-reflection',
    speed: 'refracted-crossing'
  };

  const state = {
    mode: 'speed',
    presetId: DEFAULT_PRESET.speed,
    start: { x: -1.4, y: 3.2, th: -Math.PI / 2 },
    goal: { x: 1.4, y: 3.2, th: Math.PI / 2 },
    rLo: 0.45,
    rUp: 3.0,
    vUp: 2.0,
    vLo: 1.0,
    omega: 1.0,
    yb: 0
  };

  let lastResult = null;
  let drag = null;

  const width = () => canvas.getBoundingClientRect().width;
  const scale = () => width() / (2 * HALF);
  const toScreen = (x, y) => ({ x: width() / 2 + x * scale(), y: width() / 2 - y * scale() });
  const toWorld = (px, py) => ({ x: (px - width() / 2) / scale(), y: (width() / 2 - py) / scale() });

  function populatePresets(mode, selectedId) {
    const list = HeterogeneousMedia.PRESETS[mode];
    presetSel.textContent = '';
    for (const p of list) {
      const opt = document.createElement('option');
      opt.value = p.id;
      opt.textContent = p.label;
      if (p.id === selectedId) opt.selected = true;
      presetSel.appendChild(opt);
    }
  }

  function applyPreset(mode, id) {
    const list = HeterogeneousMedia.PRESETS[mode];
    const p = list.find((item) => item.id === id) || list[0];
    state.mode = mode;
    state.presetId = p.id;
    state.start = { ...p.start };
    state.goal = { ...p.goal };
    state.yb = p.yb !== undefined ? p.yb : 0;
    if (mode === 'curvature') {
      state.rLo = p.rLo;
      state.rUp = p.rUp;
    } else {
      state.vUp = p.vUp;
      state.vLo = p.vLo;
      state.omega = p.omega;
    }
    syncUI();
    solveAndDraw();
  }

  function syncUI() {
    modeSel.value = state.mode;
    const isCurv = state.mode === 'curvature';
    curPanel.hidden = !isCurv;
    spdPanel.hidden = isCurv;

    rLoEl.value = state.rLo;
    rUpEl.value = state.rUp;
    vUpEl.value = state.vUp;
    vLoEl.value = state.vLo;
    omegaEl.value = state.omega;
    ybEl.value = state.yb;

    $('r-lo-val').textContent = state.rLo.toFixed(2);
    $('r-up-val').textContent = state.rUp.toFixed(2);
    $('v-up-val').textContent = state.vUp.toFixed(2);
    $('v-lo-val').textContent = state.vLo.toFixed(2);
    $('omega-max-val').textContent = state.omega.toFixed(2);
    $('y-bound-val').textContent = state.yb.toFixed(2);

    const modeHint = $('mode-hint');
    if (isCurv) {
      modeHint.textContent = 'H\u00e9riss\u00e9 and Pepy (2013): constant speed, position-varying minimum turning radius, minimum path length.';
    } else {
      modeHint.textContent = 'Sanfelice and Frazzoli (2008): constant turn-rate limit, region-varying forward speed, minimum travel time.';
    }
  }

  function readSliders() {
    state.rLo = parseFloat(rLoEl.value);
    state.rUp = parseFloat(rUpEl.value);
    state.vUp = parseFloat(vUpEl.value);
    state.vLo = parseFloat(vLoEl.value);
    state.omega = parseFloat(omegaEl.value);
    state.yb = parseFloat(ybEl.value);
    syncUI();
  }

  function drawPolyline(pts, color, lw, dash = []) {
    if (!pts || pts.length < 2) return;
    ctx.save();
    ctx.strokeStyle = color;
    ctx.lineWidth = lw;
    ctx.lineCap = 'round';
    ctx.lineJoin = 'round';
    ctx.setLineDash(dash);
    ctx.beginPath();
    const p0 = toScreen(pts[0].x, pts[0].y);
    ctx.moveTo(p0.x, p0.y);
    for (let i = 1; i < pts.length; i++) {
      const p = toScreen(pts[i].x, pts[i].y);
      ctx.lineTo(p.x, p.y);
    }
    ctx.stroke();
    ctx.restore();
  }

  function drawRegionsAndGrid() {
    const w = width();
    ctx.clearRect(0, 0, w, w);
    ctx.fillStyle = '#faf8f2';
    ctx.fillRect(0, 0, w, w);

    const by = toScreen(0, state.yb).y;
    const isCurv = state.mode === 'curvature';

    // Shade the tighter-turn region (Mode 1) or slower region (Mode 2)
    if (isCurv) {
      if (Math.abs(state.rLo - state.rUp) > 1e-4) {
        ctx.fillStyle = 'rgba(11, 83, 148, 0.09)';
        if (state.rLo < state.rUp) ctx.fillRect(0, by, w, w - by);
        else ctx.fillRect(0, 0, w, by);
      }
    } else {
      if (Math.abs(state.vUp - state.vLo) > 1e-4) {
        ctx.fillStyle = 'rgba(110, 102, 90, 0.12)';
        if (state.vLo < state.vUp) ctx.fillRect(0, by, w, w - by);
        else ctx.fillRect(0, 0, w, by);
      }
    }

    // Coordinate grid
    for (let g = -HALF; g <= HALF; g++) {
      const col = g === 0 ? '#b8b2a4' : '#e2ddd0';
      drawPolyline([{ x: g, y: -HALF }, { x: g, y: HALF }], col, 1);
      drawPolyline([{ x: -HALF, y: g }, { x: HALF, y: g }], col, 1);
    }

    // Horizontal media boundary y = yb
    ctx.save();
    ctx.strokeStyle = '#4a4a4a';
    ctx.lineWidth = 1.8;
    ctx.setLineDash([7, 5]);
    ctx.beginPath();
    ctx.moveTo(0, by);
    ctx.lineTo(w, by);
    ctx.stroke();
    ctx.restore();

    // Region corner labels
    ctx.save();
    ctx.font = '13px ui-monospace, Menlo, Consolas, monospace';
    ctx.fillStyle = '#444444';
    if (isCurv) {
      const upTag = state.rUp < state.rLo ? 'tight turns' : (state.rUp > state.rLo ? 'wide turns' : 'uniform');
      const loTag = state.rLo < state.rUp ? 'tight turns' : (state.rLo > state.rUp ? 'wide turns' : 'uniform');
      ctx.fillText(`upper (${upTag}): r = ${state.rUp.toFixed(2)}`, 10, 20);
      ctx.fillText(`lower (${loTag}): r = ${state.rLo.toFixed(2)}`, 10, w - 10);
    } else {
      const upTag = state.vUp > state.vLo ? 'faster' : (state.vUp < state.vLo ? 'slower' : 'uniform');
      const loTag = state.vLo > state.vUp ? 'faster' : (state.vLo < state.vUp ? 'slower' : 'uniform');
      ctx.fillText(`upper (${upTag}): v = ${state.vUp.toFixed(2)}, r = ${(state.vUp / state.omega).toFixed(2)}`, 10, 20);
      ctx.fillText(`lower (${loTag}): v = ${state.vLo.toFixed(2)}, r = ${(state.vLo / state.omega).toFixed(2)}`, 10, w - 10);
    }
    ctx.restore();
  }

  function drawPose(cfg, color, label) {
    const p = toScreen(cfg.x, cfg.y);
    const k = scale();
    const len = 0.56 * k;
    const h = 0.92 * k;

    // Heading stem & circular handle
    ctx.save();
    ctx.strokeStyle = color;
    ctx.globalAlpha = 0.45;
    ctx.lineWidth = 1.6;
    ctx.beginPath();
    ctx.moveTo(p.x, p.y);
    ctx.lineTo(p.x + h * Math.cos(cfg.th), p.y - h * Math.sin(cfg.th));
    ctx.stroke();

    ctx.fillStyle = color;
    ctx.globalAlpha = 0.6;
    ctx.beginPath();
    ctx.arc(p.x + h * Math.cos(cfg.th), p.y - h * Math.sin(cfg.th), 6, 0, 2 * Math.PI);
    ctx.fill();
    ctx.restore();

    // Vehicle arrow
    ctx.save();
    ctx.translate(p.x, p.y);
    ctx.rotate(-cfg.th);
    ctx.fillStyle = color;
    ctx.beginPath();
    ctx.moveTo(len, 0);
    ctx.lineTo(-len * 0.58, len * 0.42);
    ctx.lineTo(-len * 0.28, 0);
    ctx.lineTo(-len * 0.58, -len * 0.42);
    ctx.closePath();
    ctx.fill();
    ctx.restore();

    ctx.save();
    ctx.fillStyle = '#1c1c1c';
    ctx.font = '600 15px "Times New Roman", Times, serif';
    // Offset label opposite the heading handle when handle points up-right
    const lx = Math.cos(cfg.th) > 0.3 && Math.sin(cfg.th) > 0.1 ? p.x - 42 : p.x + 12;
    const ly = Math.sin(cfg.th) > 0.5 ? p.y + 20 : p.y - 12;
    ctx.fillText(label, lx, ly);
    ctx.restore();
  }

  function drawMarkers(sol) {
    if (!sol) return;
    if (showMarksEl.checked) {
      // Segment transitions (control switches)
      ctx.save();
      ctx.fillStyle = '#1c1c1c';
      for (let i = 1; i < sol.segs.length; i++) {
        const prev = sol.segs[i - 1], cur = sol.segs[i];
        if (prev.letter !== cur.letter) {
          const p = toScreen(cur.x0, cur.y0);
          ctx.beginPath();
          ctx.arc(p.x, p.y, 3.6, 0, 2 * Math.PI);
          ctx.fill();
        }
      }
      ctx.restore();
    }

    // Boundary crossing markers
    ctx.save();
    for (const c of sol.crossings) {
      const p = toScreen(c.x, c.y);
      ctx.fillStyle = '#faf8f2';
      ctx.strokeStyle = '#a4440f';
      ctx.lineWidth = 2.4;
      ctx.beginPath();
      ctx.arc(p.x, p.y, 5.2, 0, 2 * Math.PI);
      ctx.fill();
      ctx.stroke();
    }
    ctx.restore();
  }

  function updateReadout(res) {
    const best = res && res.best;
    const base = res && res.baseline;
    const isCurv = state.mode === 'curvature';

    $('word-out').textContent = best ? `${best.cleanWord} (${best.word})` : '--';
    if (isCurv) {
      $('cost-label').textContent = 'path length:';
      $('cost-out').textContent = best ? best.length.toFixed(3) : '--';
      $('aux-row').hidden = true;
    } else {
      $('cost-label').textContent = 'travel time:';
      $('cost-out').textContent = best ? best.time.toFixed(3) : '--';
      $('aux-row').hidden = false;
      $('aux-out').textContent = best ? best.length.toFixed(3) : '--';
    }

    if (base && best) {
      const diff = base.cost - best.cost;
      const pct = base.cost > 1e-9 ? (100 * diff / base.cost) : 0;
      const tag = isCurv ? 'uniform-region' : (base.tag === 'csc-tangent' ? 'straight-crossing' : 'same-region');
      $('base-out').textContent = `${base.cost.toFixed(3)} (${tag}${pct > 0.05 ? `; shorter by ${pct.toFixed(1)}%` : ''})`;
    } else {
      $('base-out').textContent = 'none (matches baseline)';
    }

    if (!best) {
      $('cross-out').textContent = '--';
      return;
    }

    const nc = best.crossings.length;
    let info = `${nc} crossing${nc === 1 ? '' : 's'}`;
    if (isCurv && best.meta && best.meta.isReflection) {
      const aDeg = (best.meta.alpha * 180 / Math.PI).toFixed(1);
      const sDeg = (best.meta.thetaS * 180 / Math.PI).toFixed(1);
      info = `2 crossings (reflection, line ${aDeg} deg, crossing ${sDeg} deg)`;
    } else if (!isCurv && best.meta && best.meta.orthogonalCrossing) {
      info = '1 crossing (orthogonal straight segment, 0 deg from normal)';
    } else if (!isCurv && best.meta && best.meta.isRefraction && nc === 1) {
      const g1 = best.meta.incidenceDeg.toFixed(1);
      const g2 = best.meta.refractionDeg.toFixed(1);
      const gs = best.meta.crossingFromNormalDeg.toFixed(1);
      info = `1 crossing (refraction: ${g1} deg -> ${gs} deg -> ${g2} deg from normal)`;
    } else if (nc > 0) {
      const angs = best.crossings.map((c) => `${(c.th * 180 / Math.PI).toFixed(1)} deg`).join(', ');
      info = `${nc} crossing${nc === 1 ? '' : 's'} (heading ${angs})`;
    }
    $('cross-out').textContent = info;
  }

  function populatePresets3D() {
    if (!preset3dSel) return;
    preset3dSel.textContent = '';
    for (const p of HeterogeneousMedia.PRESETS_3D) {
      const opt = document.createElement('option');
      opt.value = p.id;
      opt.textContent = p.label;
      if (p.id === state3d.presetId) opt.selected = true;
      preset3dSel.appendChild(opt);
    }
  }

  function applyPreset3D(id) {
    const p = HeterogeneousMedia.PRESETS_3D.find((item) => item.id === id) || HeterogeneousMedia.PRESETS_3D[0];
    state3d.presetId = p.id;
    state3d.x0 = { ...p.x0 };
    state3d.xf = { ...p.xf };
    state3d.c0 = p.c0;
    state3d.zr = p.zr;
    sync3DUI();
    solveAndDraw();
  }

  function sync3DUI() {
    if (!c0El) return;
    c0El.value = state3d.c0;
    zrEl.value = state3d.zr;
    zfEl.value = state3d.xf.z;
    chifEl.value = Math.round((state3d.xf.chi * 180) / Math.PI);
    gamfEl.value = Math.round((state3d.xf.gam * 180) / Math.PI);
    $('c0-3d-val').textContent = state3d.c0.toFixed(1) + ' km^-1';
    $('zr-3d-val').textContent = state3d.zr.toFixed(1) + ' km';
    $('zf-3d-val').textContent = state3d.xf.z.toFixed(1) + ' km';
    $('chif-3d-val').textContent = Math.round((state3d.xf.chi * 180) / Math.PI) + ' deg';
    $('gamf-3d-val').textContent = Math.round((state3d.xf.gam * 180) / Math.PI) + ' deg';
  }

  function draw3DCanvas() {
    const w = width();
    ctx.clearRect(0, 0, w, w);
    ctx.fillStyle = '#faf8f2';
    ctx.fillRect(0, 0, w, w);
    const res = last3DResult;
    if (!res || !res.hetero) {
      ctx.fillStyle = '#444444';
      ctx.font = '15px serif';
      ctx.fillText('No 3D CSC solution found for this pose.', 24, 40);
      return;
    }
    const hPts = res.hetero.points;
    const cPts = (showConst3dEl && showConst3dEl.checked && res.constant) ? res.constant.points : [];
    const all = hPts.concat(cPts, [
      { x: res.x0.x, y: res.x0.y, z: res.x0.z },
      { x: res.xf.x, y: res.xf.y, z: res.xf.z }
    ]);
    const lo = [
      Math.min(...all.map((p) => p.x)),
      Math.min(...all.map((p) => p.y)),
      Math.min(0, ...all.map((p) => p.z))
    ];
    const hi = [
      Math.max(...all.map((p) => p.x)),
      Math.max(...all.map((p) => p.y)),
      Math.max(...all.map((p) => p.z))
    ];
    const mid = [0.5 * (lo[0] + hi[0]), 0.5 * (lo[1] + hi[1]), 0.5 * (lo[2] + hi[2])];
    const span = Math.max(1, 0.52 * Math.hypot(hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]));
    const k = (0.43 * w) / span;
    const DEG = Math.PI / 180;
    const ca = Math.cos(state3d.az * DEG), sa = Math.sin(state3d.az * DEG);
    const ce = Math.cos(state3d.el * DEG), se = Math.sin(state3d.el * DEG);
    const proj = (x, y, z) => {
      const dx = x - mid[0], dy = y - mid[1], dz = z - mid[2];
      return [
        w / 2 + k * (-sa * dx + ca * dy),
        w / 2 - k * (-se * (ca * dx + sa * dy) + ce * dz)
      ];
    };
    const strokePts = (pts, col, lw, dash = []) => {
      if (pts.length < 2) return;
      ctx.save();
      ctx.strokeStyle = col;
      ctx.lineWidth = lw;
      ctx.setLineDash(dash);
      ctx.beginPath();
      ctx.moveTo(pts[0][0], pts[0][1]);
      for (let i = 1; i < pts.length; i++) ctx.lineTo(pts[i][0], pts[i][1]);
      ctx.stroke();
      ctx.restore();
    };

    const floor = Math.max(0, Math.floor(lo[2]));
    const xySpan = Math.max(hi[0] - lo[0], hi[1] - lo[1], 1);
    const step = Math.pow(10, Math.floor(Math.log10(xySpan / 2)));
    const x0g = Math.floor(lo[0] / step) * step, x1g = Math.ceil(hi[0] / step) * step;
    const y0g = Math.floor(lo[1] / step) * step, y1g = Math.ceil(hi[1] / step) * step;
    for (let gx = x0g; gx <= x1g + 1e-6; gx += step) {
      strokePts([proj(gx, y0g, floor), proj(gx, y1g, floor)], '#e2ddd0', 1);
    }
    for (let gy = y0g; gy <= y1g + 1e-6; gy += step) {
      strokePts([proj(x0g, gy, floor), proj(x1g, gy, floor)], '#e2ddd0', 1);
    }
    // Axes
    const axLen = Math.max(step, xySpan * 0.28);
    const zLen = Math.max(step, (hi[2] - floor) * 0.9);
    const origin = proj(x0g, y0g, floor);
    for (const [end, label] of [
      [proj(x0g + axLen, y0g, floor), 'x (km)'],
      [proj(x0g, y0g + axLen, floor), 'y (km)'],
      [proj(x0g, y0g, floor + zLen), 'z (km)']
    ]) {
      strokePts([origin, end], '#777777', 1.3);
      ctx.fillStyle = '#555555';
      ctx.font = '12px ui-monospace, Menlo, Consolas, monospace';
      const axTw = ctx.measureText(label).width;
      const axX = Math.max(6, Math.min(w - axTw - 6, end[0] + 4));
      const axY = Math.max(14, Math.min(w - 22, end[1] - 3));
      ctx.fillText(label, axX, axY);
    }

    // Ground shadow and constant-curvature 3D CSC baseline
    strokePts(hPts.map((p) => proj(p.x, p.y, floor)), '#a8a296', 1.2, [4, 3]);
    if (cPts.length) {
      strokePts(cPts.map((p) => proj(p.x, p.y, p.z)), '#2b5d8a', 2.1, [7, 5]);
    }
    // Altitude-dependent heterogeneous 3D CSC path
    strokePts(hPts.map((p) => proj(p.x, p.y, p.z)), '#a4440f', 3.2);

    // Transition points xi1 and xi2
    for (const xi of [res.hetero.xi1, res.hetero.xi2]) {
      const q = proj(xi[0], xi[1], xi[2]);
      ctx.fillStyle = '#faf8f2';
      ctx.strokeStyle = '#a4440f';
      ctx.lineWidth = 2.2;
      ctx.beginPath();
      ctx.arc(q[0], q[1], 4.5, 0, 2 * Math.PI);
      ctx.fill();
      ctx.stroke();
    }

    // Start & goal 3D velocity arrows
    const arrowLen = Math.max(0.5, span * 0.22);
    for (const [pose, col, lbl] of [[res.x0, '#0b5394', 'start'], [res.xf, '#a4440f', 'goal']]) {
      const vx = Math.cos(pose.gam) * Math.cos(pose.chi);
      const vy = Math.cos(pose.gam) * Math.sin(pose.chi);
      const vz = Math.sin(pose.gam);
      const a = proj(pose.x, pose.y, pose.z);
      const b = proj(pose.x + arrowLen * vx, pose.y + arrowLen * vy, pose.z + arrowLen * vz);
      strokePts([a, b], col, 2.5);
      const ang = Math.atan2(b[1] - a[1], b[0] - a[0]);
      strokePts([
        [b[0] - 8 * Math.cos(ang - 0.45), b[1] - 8 * Math.sin(ang - 0.45)],
        b,
        [b[0] - 8 * Math.cos(ang + 0.45), b[1] - 8 * Math.sin(ang + 0.45)]
      ], col, 2.5);
      ctx.fillStyle = col;
      ctx.beginPath();
      ctx.arc(a[0], a[1], 4.8, 0, 2 * Math.PI);
      ctx.fill();
      ctx.fillStyle = '#1c1c1c';
      ctx.font = '600 13px "Times New Roman", Times, serif';
      const lblText = lbl + ' (z=' + pose.z.toFixed(1) + ')';
      const lblTw = ctx.measureText(lblText).width;
      const lx = a[0] + 7 + lblTw > w - 6 ? Math.max(6, a[0] - lblTw - 8) : Math.max(6, a[0] + 7);
      const ly = Math.max(16, Math.min(w - 24, a[1] - 6));
      ctx.fillText(lblText, lx, ly);
    }

    ctx.fillStyle = '#444444';
    ctx.font = '12px ui-monospace, Menlo, Consolas, monospace';
    ctx.fillText('drag to rotate 3D view  |  grid: ' + step + ' km', 10, w - 10);
  }

  function draw3DCurvatureChart() {
    if (!chart3d || !chartCtx || !is3D()) return;
    const dpr = window.devicePixelRatio || 1;
    const rect = chart3d.getBoundingClientRect();
    if (rect.width <= 0) return;
    chart3d.width = Math.round(rect.width * dpr);
    chart3d.height = Math.round(rect.height * dpr);
    chartCtx.setTransform(dpr, 0, 0, dpr, 0, 0);
    chartCtx.clearRect(0, 0, rect.width, rect.height);
    chartCtx.fillStyle = '#faf8f2';
    chartCtx.fillRect(0, 0, rect.width, rect.height);

    const res = last3DResult;
    if (!res || !res.hetero) return;
    const pts = res.hetero.points;
    const cPts = (showConst3dEl && showConst3dEl.checked && res.constant) ? res.constant.points : [];
    const sMax = Math.max(res.hetero.total, cPts.length ? res.constant.total : 0, 1e-6);
    const kMax = Math.max(
      ...pts.map((p) => Math.max(p.kappa, p.umax)),
      ...(cPts.length ? cPts.map((p) => p.kappa) : [0]),
      1e-3
    ) * 1.15;
    const narrow = rect.width < 480;
    const padL = narrow ? 46 : 54, padR = 14, padT = narrow ? 34 : 22, padB = 26;
    const pw = rect.width - padL - padR, ph = rect.height - padT - padB;
    const at = (s, k) => [padL + (s / sMax) * pw, padT + ph - (k / kMax) * ph];

    const stroke = (arr, col, lw, dash = []) => {
      if (arr.length < 2) return;
      chartCtx.save();
      chartCtx.strokeStyle = col;
      chartCtx.lineWidth = lw;
      chartCtx.setLineDash(dash);
      chartCtx.beginPath();
      chartCtx.moveTo(arr[0][0], arr[0][1]);
      for (let i = 1; i < arr.length; i++) chartCtx.lineTo(arr[i][0], arr[i][1]);
      chartCtx.stroke();
      chartCtx.restore();
    };
    stroke([at(0, kMax), at(0, 0), at(sMax, 0)], '#888888', 1);
    stroke(pts.map((p) => at(p.s, p.umax)), '#2e6b30', 1.8, [5, 4]);
    if (cPts.length) {
      stroke(cPts.map((p) => at(p.s, p.kappa)), '#2b5d8a', 1.6, [6, 4]);
    }
    stroke(pts.map((p) => at(p.s, p.kappa)), '#a4440f', 2.4);

    chartCtx.fillStyle = '#333333';
    chartCtx.font = (narrow ? '10px' : '11px') + ' ui-monospace, Menlo, Consolas, monospace';
    chartCtx.fillText('kappa(s) vs u_max(z) [km^-1]', padL + 2, 12);
    chartCtx.fillText(kMax.toFixed(2), 4, padT + 6);
    chartCtx.fillText('0', padL - 14, padT + ph + 4);
    chartCtx.fillText('arc length s: 0 to ' + sMax.toFixed(2) + ' km', padL + 2, rect.height - 7);
    chartCtx.save();
    if (narrow) {
      chartCtx.fillStyle = '#a4440f';
      chartCtx.fillText('solid: hetero 3D', padL + 2, 26);
      chartCtx.textAlign = 'right';
      chartCtx.fillStyle = '#2e6b30';
      chartCtx.fillText('dashed: u_max(z)', rect.width - 10, 26);
    } else {
      chartCtx.textAlign = 'right';
      chartCtx.fillStyle = '#a4440f';
      chartCtx.fillText('solid: hetero 3D', rect.width - 10, 14);
      chartCtx.fillStyle = '#2e6b30';
      chartCtx.fillText('dashed: u_max(z)', rect.width - 128, 14);
    }
    chartCtx.restore();
  }

  function update3DReadout() {
    const res = last3DResult;
    const h = res && res.hetero;
    const c = res && res.constant;
    $('word-label').textContent = '3D path:';
    $('word-out').textContent = h ? `CSC (C1 ${h.L1.toFixed(2)} + S ${h.Ls.toFixed(2)} + C2 ${h.L2.toFixed(2)} km)` : '--';
    $('cost-label').textContent = 'path length:';
    $('cost-out').textContent = h ? h.total.toFixed(3) + ' km' : '--';
    $('aux-row').hidden = false;
    $('aux-label').textContent = 'turn radius r(z):';
    $('aux-out').textContent = res ? `${res.rStart.toFixed(2)} km (start) -> ${res.rGoal.toFixed(2)} km (goal)` : '--';
    $('base-label').textContent = 'const-curv CSC:';
    if (c && h) {
      const viol = c.maxCurvViolation > 1e-4 ? `; exceeds u_max(z) by ${c.maxCurvViolation.toFixed(3)} km^-1` : '; feasible';
      $('base-out').textContent = `${c.total.toFixed(3)} km (r_mid = ${(1 / res.cMid).toFixed(2)} km${viol})`;
    } else {
      $('base-out').textContent = '--';
    }
    $('cross-label').textContent = 'curvature check:';
    $('cross-out').textContent = h
      ? `max(kappa - u_max) = ${h.maxCurvViolation.toExponential(1)}, closure = ${Math.max(h.endErr, h.resErr).toExponential(1)} km`
      : '--';
  }

  function sync3DModeVisibility() {
    const m3 = is3D();
    if (panel2d) panel2d.hidden = m3;
    if (panel3d) panel3d.hidden = !m3;
    if (chart3d) chart3d.hidden = !m3;
    if ($('word-label') && !m3) {
      $('word-label').textContent = 'path:';
      $('aux-label').textContent = 'path length:';
      $('base-label').textContent = 'baseline:';
      $('cross-label').textContent = 'boundary:';
    }
    if ($('canvas-hint')) $('canvas-hint').hidden = m3;
    if ($('canvas-hint-3d')) $('canvas-hint-3d').hidden = !m3;
  }

  function render() {
    if (is3D()) {
      draw3DCanvas();
      draw3DCurvatureChart();
      update3DReadout();
      return;
    }
    drawRegionsAndGrid();
    if (lastResult) {
      if (showBaseEl.checked && lastResult.baseline) {
        drawPolyline(lastResult.baseline.points, '#2b5d8a', 2.2, [7, 5]);
      }
      if (lastResult.best) {
        drawPolyline(lastResult.best.points, '#a4440f', 3.2);
        drawMarkers(lastResult.best);
      }
    }
    drawPose(state.start, '#0b5394', 'start');
    drawPose(state.goal, '#a4440f', 'goal');
    updateReadout(lastResult);
  }

  function solveAndDraw() {
    if (is3D()) {
      last3DResult = HeterogeneousMedia.solve3D(state3d);
      render();
      return;
    }
    // A reduced search keeps dragging responsive; the full one runs on release.
    lastResult = HeterogeneousMedia.solve(drag ? Object.assign({ fast: true }, state) : state);
    render();
  }

  function resize() {
    const dpr = window.devicePixelRatio || 1;
    const w = width();
    if (w <= 0) return;
    canvas.width = Math.round(w * dpr);
    canvas.height = Math.round(w * dpr);
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    render();
  }

  function pointerPos(e) {
    const rect = canvas.getBoundingClientRect();
    const t = e.touches ? e.touches[0] : e;
    return { x: t.clientX - rect.left, y: t.clientY - rect.top };
  }

  function onDown(e) {
    if (is3D()) {
      const t = e.touches ? e.touches[0] : e;
      drag3d = { x: t.clientX, y: t.clientY, az: state3d.az, el: state3d.el };
      e.preventDefault();
      return;
    }
    const pt = pointerPos(e);
    const k = scale();
    for (const [kind, reach] of [['rotate', 14], ['move', 0.68 * k]]) {
      for (const which of ['start', 'goal']) {
        const c = state[which];
        const p = toScreen(c.x, c.y);
        const h = kind === 'rotate' ? 0.92 * k : 0;
        const hx = p.x + h * Math.cos(c.th);
        const hy = p.y - h * Math.sin(c.th);
        if (Math.hypot(pt.x - hx, pt.y - hy) < reach) {
          drag = { which, kind };
          e.preventDefault();
          return;
        }
      }
    }
    // Allow dragging the horizontal boundary line directly
    const by = toScreen(0, state.yb).y;
    if (Math.abs(pt.y - by) < 9) {
      drag = { which: 'boundary', kind: 'boundary' };
      e.preventDefault();
    }
  }

  function onMove(e) {
    if (is3D()) {
      if (!drag3d) return;
      e.preventDefault();
      const t = e.touches ? e.touches[0] : e;
      state3d.az = drag3d.az - (t.clientX - drag3d.x) * 0.5;
      state3d.el = Math.max(-89, Math.min(89, drag3d.el + (t.clientY - drag3d.y) * 0.5));
      render();
      return;
    }
    if (!drag) return;
    e.preventDefault();
    const pt = pointerPos(e);
    const wpt = toWorld(pt.x, pt.y);
    if (drag.kind === 'boundary') {
      state.yb = Math.max(-3, Math.min(3, Math.round(wpt.y * 20) / 20));
      syncUI();
      solveAndDraw();
      return;
    }
    const c = state[drag.which];
    if (drag.kind === 'move') {
      c.x = Math.max(-HALF + 0.2, Math.min(HALF - 0.2, wpt.x));
      c.y = Math.max(-HALF + 0.2, Math.min(HALF - 0.2, wpt.y));
    } else {
      c.th = Math.atan2(wpt.y - c.y, wpt.x - c.x);
    }
    solveAndDraw();
  }

  function onUp() {
    const wasDragging = !!drag;
    drag = null; drag3d = null;
    if (wasDragging) solveAndDraw();
  }

  canvas.addEventListener('mousedown', onDown);
  window.addEventListener('mousemove', onMove);
  window.addEventListener('mouseup', onUp);
  canvas.addEventListener('touchstart', onDown, { passive: false });
  window.addEventListener('touchmove', onMove, { passive: false });
  window.addEventListener('touchend', onUp);
  window.addEventListener('resize', resize);

  modeSel.addEventListener('change', () => {
    const nextMode = modeSel.value;
    const defId = DEFAULT_PRESET[nextMode];
    populatePresets(nextMode, defId);
    applyPreset(nextMode, defId);
  });

  presetSel.addEventListener('change', () => {
    applyPreset(state.mode, presetSel.value);
  });

  [rLoEl, rUpEl, vUpEl, vLoEl, omegaEl, ybEl].forEach((el) => {
    el.addEventListener('input', () => {
      readSliders();
      solveAndDraw();
    });
  });

  [showBaseEl, showMarksEl].forEach((el) => {
    el.addEventListener('change', render);
  });

  resetBtn.addEventListener('click', () => {
    if (is3D()) {
      state3d.az = VIEWS_3D.oblique[0];
      state3d.el = VIEWS_3D.oblique[1];
      if (view3dSel) view3dSel.value = 'oblique';
      applyPreset3D(state3d.presetId);
      return;
    }
    applyPreset(state.mode, state.presetId);
  });

  if (mode3dEl) {
    mode3dEl.addEventListener('change', () => {
      sync3DModeVisibility();
      if (is3D()) {
        sync3DUI();
      }
      solveAndDraw();
      resize();
    });
  }
  if (preset3dSel) {
    preset3dSel.addEventListener('change', () => applyPreset3D(preset3dSel.value));
  }
  [c0El, zrEl, zfEl, chifEl, gamfEl].forEach((el) => {
    if (!el) return;
    el.addEventListener('input', () => {
      state3d.c0 = parseFloat(c0El.value);
      state3d.zr = parseFloat(zrEl.value);
      state3d.xf.z = parseFloat(zfEl.value);
      state3d.xf.chi = (parseFloat(chifEl.value) * Math.PI) / 180;
      state3d.xf.gam = (parseFloat(gamfEl.value) * Math.PI) / 180;
      sync3DUI();
      solveAndDraw();
    });
  });
  if (view3dSel) {
    view3dSel.addEventListener('change', () => {
      const v = VIEWS_3D[view3dSel.value] || VIEWS_3D.oblique;
      state3d.az = v[0];
      state3d.el = v[1];
      render();
    });
  }
  if (showConst3dEl) {
    showConst3dEl.addEventListener('change', render);
  }

  // Expose minimal test handle on window for headless browser verification
  window.__heteroApp = {
    getState: () => ({ ...state, start: { ...state.start }, goal: { ...state.goal } }),
    getResult: () => lastResult,
    get3DResult: () => last3DResult,
    is3D,
    setMode: (mode, presetId) => {
      const pid = presetId || DEFAULT_PRESET[mode];
      populatePresets(mode, pid);
      applyPreset(mode, pid);
    },
    setPreset: (presetId) => {
      presetSel.value = presetId;
      applyPreset(state.mode, presetId);
    },
    setPreset3D: (presetId) => {
      if (preset3dSel) preset3dSel.value = presetId;
      applyPreset3D(presetId);
    }
  };

  populatePresets(state.mode, state.presetId);
  populatePresets3D();
  sync3DModeVisibility();
  applyPreset(state.mode, state.presetId);
  resize();

  const clampHM = (v) => Math.max(-HALF + 0.2, Math.min(HALF - 0.2, v));
  (window.__dubinsShareProviders = window.__dubinsShareProviders || []).push({
    get: () => ({
      start: [state.start.x, state.start.y, state.start.th],
      goal: [state.goal.x, state.goal.y, state.goal.th],
      cam: [state3d.az, state3d.el],
    }),
    set: (p) => {
      let changed = false;
      if (Array.isArray(p.start) && p.start.length === 3 && p.start.every(Number.isFinite)) {
        state.start.x = clampHM(p.start[0]);
        state.start.y = clampHM(p.start[1]);
        state.start.th = p.start[2];
        changed = true;
      }
      if (Array.isArray(p.goal) && p.goal.length === 3 && p.goal.every(Number.isFinite)) {
        state.goal.x = clampHM(p.goal[0]);
        state.goal.y = clampHM(p.goal[1]);
        state.goal.th = p.goal[2];
        changed = true;
      }
      if (typeof p.cam === 'string' && p.cam) {
        const c = p.cam.split(',').map(Number);
        if (c.length === 2 && c.every(Number.isFinite)) {
          state3d.az = c[0];
          state3d.el = Math.max(-89, Math.min(89, c[1]));
          changed = true;
        }
      }
      if (changed) solveAndDraw();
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
        canRotate: () => !is3D(),
        move: (dx, dy) => {
          if (is3D()) {
            state3d.az += dx * 24;
            state3d.el = Math.max(-89, Math.min(89, state3d.el + dy * 24));
            render();
            return;
          }
          state.start.x = clampHM(state.start.x + dx);
          state.start.y = clampHM(state.start.y + dy);
          solveAndDraw();
        },
        rotate: (dth) => { if (!is3D()) { state.start.th += dth; solveAndDraw(); } },
      },
      {
        id: 'goal', label: 'Goal pose', step: 0.25, rotStep: Math.PI / 18,
        screen: () => toScreen(state.goal.x, state.goal.y),
        pos: () => state.goal,
        canRotate: () => !is3D(),
        move: (dx, dy) => {
          if (is3D()) {
            state3d.az += dx * 24;
            state3d.el = Math.max(-89, Math.min(89, state3d.el + dy * 24));
            render();
            return;
          }
          state.goal.x = clampHM(state.goal.x + dx);
          state.goal.y = clampHM(state.goal.y + dy);
          solveAndDraw();
        },
        rotate: (dth) => { if (!is3D()) { state.goal.th += dth; solveAndDraw(); } },
      },
      {
        id: 'boundary', label: 'Media boundary', step: 0.2, fineStep: 0.05,
        screen: () => toScreen(0, state.yb),
        pos: () => ({ x: 0, y: state.yb }),
        canRotate: false,
        move: (dx, dy) => {
          if (is3D()) {
            state3d.az += dx * 24;
            state3d.el = Math.max(-89, Math.min(89, state3d.el + dy * 24));
            render();
            return;
          }
          state.yb = Math.max(-3, Math.min(3, Math.round((state.yb + dy) * 20) / 20));
          syncUI();
          solveAndDraw();
        },
      },
    ],
  });
  if (window.DubinsA11y && window.DubinsA11y.flush) window.DubinsA11y.flush();
})();
