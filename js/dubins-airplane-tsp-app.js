// Interactive 3D visualizer for Dubins airplane inspection tours
// (Hague, Willis, Maity, and Wolek, JAIS 2026, doi:10.2514/1.I011541;
//  Obermeyer, AIAA GNC 2009, doi:10.2514/6.2009-5888;
//  Obermeyer, Oberlin, and Darbha, JGCD 2012, doi:10.2514/1.48949).

(function () {
  'use strict';

  const $ = (id) => document.getElementById(id);
  const TAU = 2 * Math.PI;
  const FOV_HALF = 35 * Math.PI / 180;
  const H_VIEW = 140;
  const Z_CENTER = 135;
  const GRID_HALF = 360;

  const canvas = $('canvas');
  const ctx = canvas.getContext('2d');
  const altCanvas = $('alt-canvas');
  const altCtx = altCanvas.getContext('2d');

  // All presets obey Hague et al. (2026) Eqs. (5), (7), (8), (9) and Sec. IV.B:
  // hMax = 75 m, rhoMin = 40 m -> zMin = 160 m > hMax + 2*rhoMin (155 m);
  // hMax + hView = 215 m <= dMax (235 m).
  // Ground targets (z = 0) have zLo = 160 m (wide LOS radius ~172 m) while rooftop
  // targets (z = 40 m) have zLo = 180 m, producing genuine model-driven
  // climbs and descents, crisp building LOS shadow cutouts, and shorter 3D tours
  // than the constant-altitude Obermeyer baseline when t_dwell = 0. Tall buildings
  // stand close to the targets, so the visibility volumes are cut by their shadows.
  const PRESETS = {
    clustered: {
      targets: [
        { x: -235, y: -170, z: 0 },
        { x: -90, y: -60, z: 0 },
        { x: 225, y: -175, z: 40 },
        { x: 215, y: 180, z: 0 },
        { x: -170, y: 200, z: 40 },
      ],
      buildings: [
        { x0: -223, x1: -178, y0: -210, y1: -158, h: 75 },
        { x0: -275, x1: -195, y0: -158, y1: -113, h: 75 },
        { x0: -147, x1: -102, y0: -72, y1: -20, h: 75 },
        { x0: -130, x1: -50, y0: -117, y1: -72, h: 75 },
        { x0: 200, x1: 250, y0: -200, y1: -150, h: 40 },
        { x0: 152, x1: 197, y0: -215, y1: -135, h: 75 },
        { x0: 175, x1: 255, y0: 123, y1: 168, h: 75 },
        { x0: 158, x1: 203, y0: 168, y1: 220, h: 75 },
        { x0: -195, x1: -145, y0: 175, y1: 225, h: 40 },
        { x0: -142, x1: -97, y0: 160, y1: 240, h: 75 },
      ],
      zMin: 160, zMax: 300, defaultSlice: 215,
    },
    elevated: {
      targets: [
        { x: -245, y: -165, z: 0 },
        { x: 225, y: -200, z: 40 },
        { x: 255, y: 185, z: 40 },
        { x: -35, y: 245, z: 0 },
        { x: -240, y: 140, z: 40 },
      ],
      buildings: [
        { x0: -233, x1: -188, y0: -205, y1: -153, h: 75 },
        { x0: -285, x1: -205, y0: -153, y1: -108, h: 75 },
        { x0: 200, x1: 250, y0: -225, y1: -175, h: 40 },
        { x0: 185, x1: 265, y0: -172, y1: -127, h: 75 },
        { x0: 230, x1: 280, y0: 160, y1: 210, h: 40 },
        { x0: 182, x1: 227, y0: 145, y1: 225, h: 75 },
        { x0: -75, x1: 5, y0: 188, y1: 233, h: 75 },
        { x0: -23, x1: 22, y0: 233, y1: 285, h: 75 },
        { x0: -265, x1: -215, y0: 115, y1: 165, h: 40 },
        { x0: -280, x1: -200, y0: 67, y1: 112, h: 75 },
      ],
      zMin: 160, zMax: 300, defaultSlice: 218,
    },
    skyline: {
      targets: [
        { x: -245, y: -185, z: 0 },
        { x: 230, y: -190, z: 40 },
        { x: 250, y: 165, z: 0 },
        { x: -25, y: 235, z: 40 },
        { x: -245, y: 140, z: 0 },
      ],
      buildings: [
        { x0: -285, x1: -205, y0: -173, y1: -128, h: 75 },
        { x0: -233, x1: -188, y0: -225, y1: -173, h: 75 },
        { x0: 205, x1: 255, y0: -215, y1: -165, h: 40 },
        { x0: 157, x1: 202, y0: -230, y1: -150, h: 75 },
        { x0: 193, x1: 238, y0: 153, y1: 205, h: 75 },
        { x0: 210, x1: 290, y0: 108, y1: 153, h: 75 },
        { x0: -50, x1: 0, y0: 210, y1: 260, h: 40 },
        { x0: 3, x1: 48, y0: 195, y1: 275, h: 75 },
        { x0: -285, x1: -205, y0: 83, y1: 128, h: 75 },
        { x0: -233, x1: -188, y0: 128, y1: 180, h: 75 },
      ],
      zMin: 160, zMax: 300, defaultSlice: 218,
    },
    urban: {
      targets: [
        { x: -245, y: -175, z: 0 },
        { x: 230, y: -185, z: 40 },
        { x: 250, y: 165, z: 0 },
        { x: -25, y: 235, z: 40 },
        { x: -240, y: 155, z: 0 },
      ],
      buildings: [
        { x0: -285, x1: -205, y0: -163, y1: -118, h: 75 },
        { x0: -233, x1: -188, y0: -215, y1: -163, h: 75 },
        { x0: 205, x1: 255, y0: -210, y1: -160, h: 40 },
        { x0: 157, x1: 202, y0: -225, y1: -145, h: 75 },
        { x0: 210, x1: 290, y0: 108, y1: 153, h: 75 },
        { x0: 193, x1: 238, y0: 153, y1: 205, h: 75 },
        { x0: -50, x1: 0, y0: 210, y1: 260, h: 40 },
        { x0: -98, x1: -53, y0: 195, y1: 275, h: 75 },
        { x0: -228, x1: -183, y0: 143, y1: 195, h: 75 },
        { x0: -280, x1: -200, y0: 98, y1: 143, h: 75 },
      ],
      zMin: 160, zMax: 300, defaultSlice: 218,
    },
  };

  function cloneScene(src) {
    return {
      targets: src.targets.map((t) => ({ x: t.x, y: t.y, z: t.z })),
      buildings: src.buildings.map((b) => ({ x0: b.x0, x1: b.x1, y0: b.y0, y1: b.y1, h: b.h })),
      zMin: src.zMin,
      zMax: src.zMax,
      defaultSlice: src.defaultSlice,
    };
  }

  let scene = cloneScene(PRESETS.urban);
  let result = null;
  let yaw = 0.65;
  let elev = 0.45;
  let dragState = null;
  let hoverItem = null;
  let lastSolveMs = 0;

  const width = () => canvas.getBoundingClientRect().width || 540;
  const height = () => canvas.getBoundingClientRect().height || 540;

  function project(p) {
    const w = width();
    const h = height();
    const cy = Math.cos(yaw), sy = Math.sin(yaw);
    const ce = Math.cos(elev), se = Math.sin(elev);
    const xr = p.x * cy - p.y * sy;
    const yr = p.x * sy + p.y * cy;
    const zr = p.z - Z_CENTER;
    const yp = yr * ce - zr * se;
    const zp = yr * se + zr * ce;
    const s = w / 1040;
    return { x: w * 0.5 + xr * s, y: h * 0.56 - zp * s, depth: yp };
  }

  function unprojectToZ(sx, syScreen, zPlane) {
    const w = width();
    const h = height();
    const cy = Math.cos(yaw), sy = Math.sin(yaw);
    const ce = Math.cos(elev), se = Math.max(0.12, Math.sin(elev));
    const s = w / 1040;
    const xr = (sx - w * 0.5) / s;
    const zp = (h * 0.56 - syScreen) / s;
    const zr = zPlane - Z_CENTER;
    const yr = (zp - zr * ce) / se;
    return {
      x: xr * cy + yr * sy,
      y: -xr * sy + yr * cy,
    };
  }

  function pointInRect(x, y, b) {
    return x >= b.x0 && x <= b.x1 && y >= b.y0 && y <= b.y1;
  }

  function pointInPoly2D(px, py, pts) {
    let inside = false;
    for (let i = 0, j = pts.length - 1; i < pts.length; j = i++) {
      const xi = pts[i].x, yi = pts[i].y;
      const xj = pts[j].x, yj = pts[j].y;
      const intersect = ((yi > py) !== (yj > py)) &&
        (px < (xj - xi) * (py - yi) / ((yj - yi) || 1e-9) + xi);
      if (intersect) inside = !inside;
    }
    return inside;
  }

  function syncTargetHeights() {
    scene.targets.forEach((t) => {
      let h = 0;
      for (let i = 0; i < scene.buildings.length; i++) {
        const b = scene.buildings[i];
        if (pointInRect(t.x, t.y, b) && b.h > h) h = b.h;
      }
      t.z = h;
    });
  }

  function drawLine3D(pts, color, lw, dash) {
    if (pts.length < 2) return;
    ctx.strokeStyle = color;
    ctx.lineWidth = lw;
    ctx.lineCap = 'round';
    ctx.lineJoin = 'round';
    ctx.setLineDash(dash || []);
    ctx.beginPath();
    pts.forEach((pt, i) => {
      const s = project(pt);
      if (i) ctx.lineTo(s.x, s.y);
      else ctx.moveTo(s.x, s.y);
    });
    ctx.stroke();
    ctx.setLineDash([]);
  }

  function drawPoly3D(pts, fillCol, strokeCol, lw, dash) {
    if (!pts || pts.length < 3) return;
    ctx.beginPath();
    for (let i = 0; i < pts.length; i++) {
      const s = project(pts[i]);
      if (i) ctx.lineTo(s.x, s.y);
      else ctx.moveTo(s.x, s.y);
    }
    ctx.closePath();
    if (fillCol) { ctx.fillStyle = fillCol; ctx.fill(); }
    if (strokeCol) {
      ctx.strokeStyle = strokeCol;
      ctx.lineWidth = lw || 1.2;
      ctx.setLineDash(dash || []);
      ctx.stroke();
      ctx.setLineDash([]);
    }
  }

  function drawBuilding(b, idx, isHot) {
    const base = [
      { x: b.x0, y: b.y0, z: 0 }, { x: b.x1, y: b.y0, z: 0 },
      { x: b.x1, y: b.y1, z: 0 }, { x: b.x0, y: b.y1, z: 0 },
    ];
    const top = base.map((p) => ({ x: p.x, y: p.y, z: b.h }));
    const sideFaces = [
      [base[0], base[1], top[1], top[0]],
      [base[1], base[2], top[2], top[1]],
      [base[2], base[3], top[3], top[2]],
      [base[3], base[0], top[0], top[3]],
    ];
    const sortedSides = sideFaces.map((f) => ({
      f,
      d: f.reduce((acc, p) => acc + project(p).depth, 0) / 4,
    })).sort((a, b2) => b2.d - a.d);

    sortedSides.forEach(({ f }) => {
      drawPoly3D(
        f,
        isHot ? 'rgba(180, 148, 108, 0.68)' : 'rgba(165, 159, 147, 0.60)',
        isHot ? '#a4450f' : '#6f6a60',
        isHot ? 1.6 : 1.0
      );
    });
    drawPoly3D(
      top,
      isHot ? 'rgba(164, 128, 90, 0.84)' : 'rgba(136, 130, 118, 0.80)',
      isHot ? '#a4450f' : '#575249',
      isHot ? 1.8 : 1.1
    );

    // Place building label neatly on the front-right base corner to avoid ground targets
    const baseCtr = project({ x: 0.5 * (b.x0 + b.x1), y: 0.5 * (b.y0 + b.y1), z: 0 });
    const narrow = width() < 420;
    ctx.fillStyle = '#47423a';
    ctx.font = narrow ? '600 9px ui-monospace, Menlo, monospace' : '600 10px ui-monospace, Menlo, monospace';
    ctx.textAlign = 'center';
    ctx.fillText(narrow ? 'B' + (idx + 1) : 'B' + (idx + 1) + ' (' + b.h + 'm)', baseCtr.x, baseCtr.y + 13);
    ctx.textAlign = 'left';
  }

  function drawVisibilityVolume(target, params) {
    const zLo = Math.max(scene.zMin, target.z + params.hView);
    const zHi = Math.min(scene.zMax, target.z + params.dMax - 2);
    if (zHi < zLo - 1e-3) return;
    const levels = [
      zLo,
      zLo + 0.35 * (zHi - zLo),
      zLo + 0.70 * (zHi - zLo),
      zHi,
    ];
    const strokeCol = params.camera === 'downward' ? 'rgba(11, 83, 148, 0.42)' : 'rgba(116, 27, 71, 0.38)';
    const fillCol = params.camera === 'downward' ? 'rgba(11, 83, 148, 0.06)' : 'rgba(116, 27, 71, 0.05)';
    const polys = [];

    levels.forEach((zl, li) => {
      const poly = DubinsAirplaneTSP.computeVisibilitySlice(
        target, zl, scene.buildings, scene.zMin, scene.zMax, params.dMax, params.hView, params.camera, FOV_HALF, 72
      );
      if (poly.length < 3) return;
      polys.push(poly);
      drawPoly3D(poly, li === 0 ? fillCol : null, strokeCol, li === 0 ? 1.35 : 0.85);
    });

    if (polys.length >= 2) {
      const ribCol = params.camera === 'downward' ? 'rgba(11, 83, 148, 0.22)' : 'rgba(116, 27, 71, 0.20)';
      for (let k = 0; k < 12; k++) {
        const ang = TAU * k / 12;
        const rib = [];
        for (let pi = 0; pi < polys.length; pi++) {
          const poly = polys[pi];
          let best = poly[0], bestDiff = Infinity;
          for (let j = 0; j < poly.length; j++) {
            let d = Math.abs(poly[j].phi - ang);
            if (d > Math.PI) d = TAU - d;
            if (d < bestDiff) { bestDiff = d; best = poly[j]; }
          }
          rib.push(best);
        }
        drawLine3D(rib, ribCol, 0.8);
      }
    }

    drawLine3D([target, { x: target.x, y: target.y, z: zLo }], strokeCol, 1.0, [3, 3]);
  }

  function drawHorizontalSlicePlane(zSlice, params) {
    const frame = [
      { x: -GRID_HALF, y: -GRID_HALF, z: zSlice },
      { x: GRID_HALF, y: -GRID_HALF, z: zSlice },
      { x: GRID_HALF, y: GRID_HALF, z: zSlice },
      { x: -GRID_HALF, y: GRID_HALF, z: zSlice },
    ];
    drawPoly3D(frame, 'rgba(15, 118, 110, 0.03)', 'rgba(15, 118, 110, 0.42)', 1.0, [5, 4]);

    scene.targets.forEach((t) => {
      const poly = DubinsAirplaneTSP.computeVisibilitySlice(
        t, zSlice, scene.buildings, scene.zMin, scene.zMax, params.dMax, params.hView, params.camera, FOV_HALF, 96
      );
      if (poly.length < 3) return;
      drawPoly3D(poly, 'rgba(15, 118, 110, 0.16)', '#0f766e', 1.85);
      // Drop line from the slice to the target that this region sees.
      drawLine3D([t, { x: t.x, y: t.y, z: zSlice }], 'rgba(15, 118, 110, 0.45)', 1.0, [3, 4]);
    });

    // Highlight intersecting clique slices (Hague et al., 2026, Fig. 13b)
    if (result && result.cliques && result.cliques.length) {
      result.cliques.forEach((cl) => {
        const sl = DubinsAirplaneTSP.computeCliqueSlice(
          cl.targets, zSlice, scene.targets, scene.buildings,
          scene.zMin, scene.zMax, params.dMax, params.hView, params.camera, FOV_HALF
        );
        if (!sl || sl.poly.length < 3) return;
        const fill = cl.targets.length >= 3 ? 'rgba(180, 40, 80, 0.30)' : 'rgba(217, 119, 6, 0.28)';
        const stroke = cl.targets.length >= 3 ? '#9d174d' : '#b45309';
        drawPoly3D(sl.poly, fill, stroke, 2.0);
      });
    }

    // Label at rightmost corner of the slice plane
    let rightPt = project(frame[0]);
    for (let i = 1; i < 4; i++) {
      const p = project(frame[i]);
      if (p.x > rightPt.x) rightPt = p;
    }
    ctx.fillStyle = '#0f766e';
    ctx.font = '600 10.5px ui-monospace, Menlo, monospace';
    ctx.textAlign = 'right';
    ctx.fillText('slice z=' + zSlice.toFixed(0) + 'm', Math.min(width() - 8, rightPt.x), rightPt.y - 5);
    ctx.textAlign = 'left';
  }

  // Place vertical altitude axis at whichever grid corner projects furthest left
  // so it never overlaps buildings or targets as the user orbits the camera.
  function drawAltitudeAxis(zSlice) {
    const corners = [
      { x: -GRID_HALF, y: -GRID_HALF },
      { x: GRID_HALF, y: -GRID_HALF },
      { x: GRID_HALF, y: GRID_HALF },
      { x: -GRID_HALF, y: GRID_HALF },
    ];
    let leftCorner = corners[0], minX = Infinity;
    corners.forEach((c) => {
      const p = project({ x: c.x, y: c.y, z: 0 });
      if (p.x < minX) { minX = p.x; leftCorner = c; }
    });
    const axX = leftCorner.x, axY = leftCorner.y;
    drawLine3D([{ x: axX, y: axY, z: 0 }, { x: axX, y: axY, z: scene.zMax }], '#7a7468', 1.25);

    const ticks = [
      { z: 0, lbl: '0m', col: '#666' },
      { z: scene.zMin, lbl: 'z_min ' + scene.zMin + 'm', col: '#5a5347' },
      { z: zSlice, lbl: 'z=' + zSlice.toFixed(0) + 'm', col: '#0f766e' },
      { z: scene.zMax, lbl: scene.zMax + 'm', col: '#5a5347' },
    ];
    ctx.font = '600 9.5px ui-monospace, Menlo, monospace';
    ticks.forEach((tk) => {
      const p0 = project({ x: axX, y: axY, z: tk.z });
      ctx.strokeStyle = tk.col;
      ctx.lineWidth = 1.2;
      ctx.beginPath();
      ctx.moveTo(p0.x, p0.y);
      ctx.lineTo(p0.x + 6, p0.y);
      ctx.stroke();
      ctx.fillStyle = tk.col;
      ctx.fillText(tk.lbl, p0.x + 8, p0.y + 3);
    });
  }

  function drawArrowhead(pPrev, pCur, color) {
    const a = project(pPrev), b = project(pCur);
    const dx = b.x - a.x, dy = b.y - a.y;
    const len = Math.hypot(dx, dy);
    if (len < 2.5) return;
    const ux = dx / len, uy = dy / len;
    const sz = 6.5;
    ctx.fillStyle = color;
    ctx.beginPath();
    ctx.moveTo(b.x, b.y);
    ctx.lineTo(b.x - sz * ux - 0.55 * sz * uy, b.y - sz * uy + 0.55 * sz * ux);
    ctx.lineTo(b.x - sz * ux + 0.55 * sz * uy, b.y - sz * uy - 0.55 * sz * ux);
    ctx.closePath();
    ctx.fill();
  }

  function getParams() {
    const method = $('method').value;
    const dDwell = (method === 'bisect') ? 0 : parseFloat($('dwell').value);
    const useCliquesEl = $('use-cliques');
    return {
      method,
      camera: $('camera').value,
      rhoMin: parseFloat($('rho').value),
      gMax: parseFloat($('gmax').value) * Math.PI / 180,
      gMin: -parseFloat($('gmax').value) * 0.75 * Math.PI / 180,
      dMax: parseFloat($('dmax').value),
      hView: H_VIEW,
      dDwell,
      useCliques: useCliquesEl ? useCliquesEl.checked : true,
      zSlice: parseFloat($('zslice').value),
    };
  }

  function renderAltitudePlot(params) {
    const rect = altCanvas.getBoundingClientRect();
    const w = rect.width || 540;
    const h = rect.height || 165;
    altCtx.clearRect(0, 0, w, h);

    const padL = 44, padR = 26, padT = 26, padB = 26;
    const pw = Math.max(40, w - padL - padR);
    const ph = Math.max(40, h - padT - padB);

    altCtx.fillStyle = '#faf8f2';
    altCtx.fillRect(padL, padT, pw, ph);

    const zTop = scene.zMax + 15;
    const yOf = (z) => padT + ph * (1 - Math.max(0, Math.min(zTop, z)) / zTop);

    let hMax = 0;
    scene.buildings.forEach((b) => { if (b.h > hMax) hMax = b.h; });
    if (hMax > 0) {
      const yRoof = yOf(hMax);
      altCtx.fillStyle = 'rgba(136, 130, 118, 0.22)';
      altCtx.fillRect(padL, yRoof, pw, padT + ph - yRoof);
      altCtx.strokeStyle = 'rgba(111, 106, 96, 0.6)';
      altCtx.lineWidth = 1;
      altCtx.beginPath();
      altCtx.moveTo(padL, yRoof);
      altCtx.lineTo(padL + pw, yRoof);
      altCtx.stroke();
      altCtx.fillStyle = '#5a5347';
      altCtx.font = '10px ui-monospace, Menlo, monospace';
      altCtx.fillText('buildings <= ' + hMax + ' m', padL + 6, yRoof + 12);
    }

    const drawRef = (zVal, col, label, dash, labelRight, below) => {
      const yy = yOf(zVal);
      altCtx.strokeStyle = col;
      altCtx.lineWidth = 1;
      altCtx.setLineDash(dash || [4, 4]);
      altCtx.beginPath();
      altCtx.moveTo(padL, yy);
      altCtx.lineTo(padL + pw, yy);
      altCtx.stroke();
      altCtx.setLineDash([]);
      altCtx.fillStyle = col;
      altCtx.font = '9.5px ui-monospace, Menlo, monospace';
      const lx = labelRight ? (padL + pw - altCtx.measureText(label).width - 4) : (padL + 4);
      altCtx.fillText(label, lx, below ? (yy + 11) : (yy - 3));
    };
    drawRef(scene.zMin, '#7a7468', 'z_min=' + scene.zMin + 'm', [4, 4], false, true);
    drawRef(scene.zMax, '#999284', 'z_max=' + scene.zMax + 'm', [3, 4], true, false);
    if ($('show-slice').checked) {
      drawRef(params.zSlice, '#0f766e', w >= 420 ? ('slice=' + params.zSlice.toFixed(0) + 'm') : ('z=' + params.zSlice.toFixed(0) + 'm'), [2, 3], true, false);
    }

    altCtx.fillStyle = '#444';
    altCtx.font = '10px ui-monospace, Menlo, monospace';
    altCtx.textAlign = 'right';
    [0, 100, 200, 300].forEach((zv) => {
      if (zv <= zTop) altCtx.fillText(zv + 'm', padL - 5, yOf(zv) + 3);
    });
    altCtx.textAlign = 'left';

    altCtx.fillStyle = '#1c1c1c';
    altCtx.font = '600 11.5px "Times New Roman", Times, serif';
    altCtx.fillText('Tour altitude z(s) vs. path length s', padL, 16);

    if (!result || result.infeasible || !result.profile || result.profile.length < 2) {
      altCtx.fillStyle = '#a4450f';
      altCtx.font = '12px sans-serif';
      altCtx.fillText(result && result.reason ? result.reason : 'No feasible tour', padL + 8, padT + ph * 0.5);
      return;
    }

    const totalS = Math.max(1, result.totalLength);
    const xOf = (s) => padL + pw * (s / totalS);

    result.stops.forEach((st) => {
      if (st.isDwell && st.sEnd > st.sStart) {
        altCtx.fillStyle = 'rgba(46, 107, 48, 0.14)';
        altCtx.fillRect(xOf(st.sStart), padT, xOf(st.sEnd) - xOf(st.sStart), ph);
      }
    });

    const prof = result.profile;
    for (let i = 1; i < prof.length; i++) {
      const a = prof[i - 1], b = prof[i];
      altCtx.strokeStyle = b.isDwell ? '#2e6b30' : '#a4450f';
      altCtx.lineWidth = b.isDwell ? 3.2 : 2.2;
      altCtx.beginPath();
      altCtx.moveTo(xOf(a.s), yOf(a.z));
      altCtx.lineTo(xOf(b.s), yOf(b.z));
      altCtx.stroke();
    }

    result.stops.forEach((st, idx) => {
      const sx = xOf(0.5 * (st.sStart + st.sEnd));
      const sy = yOf(st.z);
      altCtx.fillStyle = '#faf8f2';
      altCtx.strokeStyle = st.isDwell ? '#2e6b30' : '#a4450f';
      altCtx.lineWidth = 1.8;
      altCtx.beginPath();
      altCtx.arc(sx, sy, 3.5, 0, TAU);
      altCtx.fill();
      altCtx.stroke();
      altCtx.fillStyle = '#1c1c1c';
      altCtx.font = '600 10px ui-monospace, Menlo, monospace';
      altCtx.textAlign = idx === 0 && sx < padL + 16 ? 'left' : 'center';
      // Place stop label below the marker whenever it sits near the slice or z_max
      // reference line on the right half so it never overlaps reference labels.
      const nearSliceRight = $('show-slice').checked && sx > padL + pw * 0.55 && Math.abs(st.z - params.zSlice) < 35;
      const flatOnSlice = result.constantAltitude !== null;
      const ly = (nearSliceRight || flatOnSlice) ? (sy + 14) : (sy - 6);
      const stopLbl = (st.clique && st.clique.length > 1)
        ? st.clique.map((i) => 'T' + (i + 1)).join('+')
        : ('T' + (st.targetIndex + 1));
      altCtx.fillText(stopLbl, sx, ly);
    });
    altCtx.textAlign = 'left';

    altCtx.strokeStyle = '#c9c3b5';
    altCtx.lineWidth = 1;
    altCtx.strokeRect(padL, padT, pw, ph);
    altCtx.fillStyle = '#444';
    altCtx.font = '10px ui-monospace, Menlo, monospace';
    altCtx.textAlign = 'center';
    for (let k = 0; k <= 4; k++) {
      const sv = totalS * k / 4;
      altCtx.fillText(sv.toFixed(0) + ' m', xOf(sv), padT + ph + 15);
    }
    altCtx.textAlign = 'left';

    const badge = result.constantAltitude !== null
      ? 'constant z*=' + result.constantAltitude.toFixed(0) + 'm | pitch 0.0 deg'
      : 'dz=' + result.zSpan.toFixed(0) + 'm | pitch [' + result.pitchMinDeg.toFixed(1) + ', +' + result.pitchMaxDeg.toFixed(1) + '] deg';
    altCtx.fillStyle = result.constantAltitude !== null ? '#0f766e' : '#a4450f';
    altCtx.font = '600 10px ui-monospace, Menlo, monospace';
    const bw = altCtx.measureText(badge).width;
    if (padL + 215 + bw < w - 4) {
      altCtx.fillText(badge, w - padR - bw, 16);
    }
  }

  function render() {
    const w = width();
    const h = height();
    ctx.clearRect(0, 0, w, h);
    const params = getParams();

    // Ground plane grid at z = 0
    for (let g = -GRID_HALF; g <= GRID_HALF; g += 90) {
      drawLine3D([{ x: g, y: -GRID_HALF, z: 0 }, { x: g, y: GRID_HALF, z: 0 }], g === 0 ? '#bdb6a8' : '#e5e0d5', 1);
      drawLine3D([{ x: -GRID_HALF, y: g, z: 0 }, { x: GRID_HALF, y: g, z: 0 }], g === 0 ? '#bdb6a8' : '#e5e0d5', 1);
    }

    drawAltitudeAxis(params.zSlice);

    // Tour ground shadow on z = 0
    if (result && !result.infeasible && result.legs) {
      result.legs.forEach((leg, idx) => {
        if (!leg) return;
        const pts = DubinsAirplaneTSP.sampleDubins3D(result.chosen[idx].outPose, leg, 10);
        drawLine3D(pts.map((p) => ({ x: p.x, y: p.y, z: 0 })), 'rgba(164, 69, 15, 0.30)', 1.6, [4, 4]);
      });
      result.chosen.forEach((c) => {
        const pIn = c.inPose, pOut = c.outPose;
        if (Math.hypot(pOut.x - pIn.x, pOut.y - pIn.y) > 1e-3) {
          drawLine3D([{ x: pIn.x, y: pIn.y, z: 0 }, { x: pOut.x, y: pOut.y, z: 0 }], 'rgba(46, 107, 48, 0.32)', 2.2);
        }
      });
    }

    // Buildings sorted back-to-front
    const bOrder = scene.buildings.map((b, idx) => ({
      b, idx,
      depth: project({ x: 0.5 * (b.x0 + b.x1), y: 0.5 * (b.y0 + b.y1), z: 0.5 * b.h }).depth,
    })).sort((a, b2) => b2.depth - a.depth);
    bOrder.forEach(({ b, idx }) => {
      const isHot = (dragState && dragState.kind === 'building' && dragState.idx === idx) ||
        (hoverItem && hoverItem.kind === 'building' && hoverItem.idx === idx);
      drawBuilding(b, idx, isHot);
    });

    // 3D LOS visibility volumes
    if ($('show-vol').checked) {
      scene.targets.forEach((t) => drawVisibilityVolume(t, params));
    }

    // Horizontal LOS slice at z_slice
    if ($('show-slice').checked) {
      drawHorizontalSlicePlane(params.zSlice, params);
    }

    // Targets on ground / rooftops
    const narrowT = width() < 420;
    scene.targets.forEach((t, idx) => {
      const s = project(t);
      const isHot = (dragState && dragState.kind === 'target' && dragState.idx === idx) ||
        (hoverItem && hoverItem.kind === 'target' && hoverItem.idx === idx);
      ctx.fillStyle = '#faf8f2';
      ctx.beginPath();
      ctx.arc(s.x, s.y, isHot ? 8.2 : 6.4, 0, TAU);
      ctx.fill();
      ctx.fillStyle = isHot ? '#a4450f' : '#0b5394';
      ctx.beginPath();
      ctx.arc(s.x, s.y, isHot ? 5.8 : 4.6, 0, TAU);
      ctx.fill();
      ctx.fillStyle = '#0b5394';
      ctx.font = narrowT ? '600 10.5px "Times New Roman", Times, serif' : '600 11.5px "Times New Roman", Times, serif';
      const lbl = narrowT ? 'T' + (idx + 1) : 'T' + (idx + 1) + ' (' + t.z.toFixed(0) + 'm)';
      // Put T1 label to the left of its dot so it stays clear of adjacent building B1
      if (idx === 0) {
        ctx.textAlign = 'right';
        ctx.fillText(lbl, s.x - 8, s.y + 4);
        ctx.textAlign = 'left';
      } else {
        ctx.fillText(lbl, s.x + 8, s.y - 5);
      }
    });

    if (!result || result.infeasible) {
      renderAltitudePlot(params);
      return;
    }

    if ($('show-lb').checked) {
      for (let i = 0; i < result.chosen.length; i++) {
        const a = result.chosen[i].outPose;
        const b = result.chosen[(i + 1) % result.chosen.length].inPose;
        drawLine3D([a, b], '#666666', 1.4, [6, 5]);
      }
    }

    // Drop lines and 3D Dubins tour legs
    result.legs.forEach((leg, idx) => {
      if (!leg) return;
      const pts = DubinsAirplaneTSP.sampleDubins3D(result.chosen[idx].outPose, leg, 10);
      const stepDrop = Math.max(5, Math.floor(pts.length / 3));
      for (let m = stepDrop; m < pts.length - 1; m += stepDrop) {
        const p = pts[m];
        drawLine3D([{ x: p.x, y: p.y, z: 0 }, p], 'rgba(164, 69, 15, 0.25)', 1.0, [2, 3]);
      }
      drawLine3D(pts, '#a4450f', 2.8);
      if (pts.length >= 4) {
        const mid = Math.floor(pts.length * 0.52);
        drawArrowhead(pts[mid - 1], pts[mid], '#a4450f');
      }
    });

    // Dwell segments, drop lines, and altitude tags at waypoints
    result.chosen.forEach((c) => {
      const pIn = c.inPose, pOut = c.outPose;
      drawLine3D([{ x: pIn.x, y: pIn.y, z: 0 }, pIn], 'rgba(120, 65, 25, 0.45)', 1.1, [3, 3]);
      const gPt = project({ x: pIn.x, y: pIn.y, z: 0 });
      ctx.fillStyle = 'rgba(164, 69, 15, 0.45)';
      ctx.beginPath();
      ctx.arc(gPt.x, gPt.y, 2.3, 0, TAU);
      ctx.fill();

      if (Math.hypot(pOut.x - pIn.x, pOut.y - pIn.y) > 1e-3) {
        drawLine3D([pIn, pOut], '#2e6b30', 4.4);
      }
      const s = project(pIn);
      ctx.fillStyle = '#faf8f2';
      ctx.strokeStyle = '#a4450f';
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.arc(s.x, s.y, 4.0, 0, TAU);
      ctx.fill();
      ctx.stroke();
      if (!narrowT) {
        const zTag = pIn.z.toFixed(0) + 'm';
        ctx.font = '600 9.5px ui-monospace, Menlo, monospace';
        const tw = ctx.measureText(zTag).width;
        const tx = s.x + 6, ty = s.y - 6;
        ctx.fillStyle = 'rgba(245, 242, 234, 0.85)';
        ctx.fillRect(tx - 2, ty - 9, tw + 4, 11);
        ctx.fillStyle = '#6f2e08';
        ctx.fillText(zTag, tx, ty);
      }
    });

    renderAltitudePlot(params);
  }

  function solveAndRender() {
    const params = getParams();
    $('rho-val').textContent = params.rhoMin.toFixed(0) + ' m';
    $('gmax-val').textContent = (params.gMax * 180 / Math.PI).toFixed(0) + ' deg';
    $('dmax-val').textContent = params.dMax.toFixed(0) + ' m';
    $('dwell-val').textContent = params.dDwell.toFixed(0) + ' m';
    $('zslice-val').textContent = params.zSlice.toFixed(0) + ' m';
    $('dwell').disabled = params.method === 'bisect';
    const cliquesEl = $('use-cliques');
    if (cliquesEl) cliquesEl.disabled = (params.method === 'bisect' || params.method === 'obermeyer');

    const t0 = performance.now();
    result = DubinsAirplaneTSP.solveTour({
      targets: scene.targets,
      buildings: scene.buildings,
      rhoMin: params.rhoMin,
      gMin: params.gMin,
      gMax: params.gMax,
      zMin: scene.zMin,
      zMax: scene.zMax,
      dMax: params.dMax,
      hView: params.hView,
      camera: params.camera,
      fovHalf: FOV_HALF,
      dDwell: params.dDwell,
      method: params.method,
      useCliques: params.useCliques,
      nPts: 6,
      nPsi: 4,
    });
    lastSolveMs = performance.now() - t0;

    if (result && !result.infeasible) {
      $('len-out').textContent = result.totalLength.toFixed(1) + ' m';
      $('alt-out').textContent = result.constantAltitude !== null
        ? 'constant ' + result.constantAltitude.toFixed(0) + ' m'
        : result.zMinTour.toFixed(0) + ' to ' + result.zMaxTour.toFixed(0) + ' m (dz = ' + result.zSpan.toFixed(0) + ' m)';
      $('pitch-out').textContent = result.constantAltitude !== null
        ? '0.0 deg'
        : result.pitchMinDeg.toFixed(1) + ' to +' + result.pitchMaxDeg.toFixed(1) + ' deg';
      $('lb-out').textContent = result.lowerBound.toFixed(1) + ' m';
      $('dwell-out').textContent = result.dwellLength.toFixed(1) + ' m';
      const orderStr = result.chosen.map((c) =>
        c.clique && c.clique.length > 1
          ? '{' + c.clique.map((i) => 'T' + (i + 1)).join(', ') + '}'
          : 'T' + ((c.clique ? c.clique[0] : 0) + 1)
      ).join(' -> ');
      $('order-out').textContent = orderStr;
    } else {
      $('len-out').textContent = 'infeasible';
      $('alt-out').textContent = '-';
      $('pitch-out').textContent = '-';
      $('lb-out').textContent = '-';
      $('dwell-out').textContent = '-';
      $('order-out').textContent = result && result.reason ? result.reason : '-';
    }
    render();
  }

  function resize() {
    const dpr = window.devicePixelRatio || 1;
    const w = width();
    canvas.width = w * dpr;
    canvas.height = w * dpr;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);

    const aw = altCanvas.getBoundingClientRect().width || w;
    const ah = altCanvas.getBoundingClientRect().height || 165;
    altCanvas.width = aw * dpr;
    altCanvas.height = ah * dpr;
    altCtx.setTransform(dpr, 0, 0, dpr, 0, 0);
    render();
  }

  function canvasCoords(e) {
    const rect = canvas.getBoundingClientRect();
    const pt = e.touches ? e.touches[0] : e;
    return { x: pt.clientX - rect.left, y: pt.clientY - rect.top, clientX: pt.clientX, clientY: pt.clientY };
  }

  function hitTest(cx, cy) {
    let bestT = null;
    scene.targets.forEach((t, idx) => {
      const s = project(t);
      const d = Math.hypot(cx - s.x, cy - s.y);
      if (d <= 15 && (!bestT || s.depth < bestT.depth)) {
        bestT = { kind: 'target', idx, depth: s.depth };
      }
    });
    if (bestT) return bestT;

    const bSorted = scene.buildings.map((b, idx) => ({
      b, idx,
      depth: project({ x: 0.5 * (b.x0 + b.x1), y: 0.5 * (b.y0 + b.y1), z: 0.5 * b.h }).depth,
    })).sort((a, b2) => a.depth - b2.depth);

    for (let i = 0; i < bSorted.length; i++) {
      const { b, idx } = bSorted[i];
      const top = [
        project({ x: b.x0, y: b.y0, z: b.h }),
        project({ x: b.x1, y: b.y0, z: b.h }),
        project({ x: b.x1, y: b.y1, z: b.h }),
        project({ x: b.x0, y: b.y1, z: b.h }),
      ];
      if (pointInPoly2D(cx, cy, top)) return { kind: 'building', idx };
      const base = [
        project({ x: b.x0, y: b.y0, z: 0 }),
        project({ x: b.x1, y: b.y0, z: 0 }),
        project({ x: b.x1, y: b.y1, z: 0 }),
        project({ x: b.x0, y: b.y1, z: 0 }),
      ];
      for (let e = 0; e < 4; e++) {
        const e2 = (e + 1) % 4;
        if (pointInPoly2D(cx, cy, [base[e], base[e2], top[e2], top[e]])) {
          return { kind: 'building', idx };
        }
      }
    }
    return null;
  }

  function onDown(e) {
    const pt = canvasCoords(e);
    const hit = hitTest(pt.x, pt.y);
    if (hit && hit.kind === 'target') {
      const t = scene.targets[hit.idx];
      const wStart = unprojectToZ(pt.x, pt.y, t.z);
      dragState = {
        kind: 'target',
        idx: hit.idx,
        zPlane: t.z,
        offX: t.x - wStart.x,
        offY: t.y - wStart.y,
      };
      canvas.style.cursor = 'grabbing';
    } else if (hit && hit.kind === 'building') {
      const b = scene.buildings[hit.idx];
      const wStart = unprojectToZ(pt.x, pt.y, b.h);
      const riders = [];
      scene.targets.forEach((t, ti) => {
        if (t.z > 0 && pointInRect(t.x, t.y, b)) riders.push(ti);
      });
      dragState = {
        kind: 'building',
        idx: hit.idx,
        zPlane: b.h,
        startWorld: wStart,
        origB: { x0: b.x0, x1: b.x1, y0: b.y0, y1: b.y1 },
        riders,
        origRiders: riders.map((ti) => ({ x: scene.targets[ti].x, y: scene.targets[ti].y })),
      };
      canvas.style.cursor = 'grabbing';
    } else {
      dragState = { kind: 'orbit', x: pt.clientX, y: pt.clientY, yaw, elev };
      canvas.style.cursor = 'grabbing';
    }
    e.preventDefault();
  }

  function onMove(e) {
    if (!dragState) {
      if (e.target === canvas && !e.touches) {
        const pt = canvasCoords(e);
        const hit = hitTest(pt.x, pt.y);
        const changed = (hit && !hoverItem) || (!hit && hoverItem) ||
          (hit && hoverItem && (hit.kind !== hoverItem.kind || hit.idx !== hoverItem.idx));
        hoverItem = hit;
        canvas.style.cursor = hit ? 'move' : 'grab';
        if (changed) render();
      }
      return;
    }

    const pt = canvasCoords(e);
    const lim = GRID_HALF - 10;
    if (dragState.kind === 'orbit') {
      yaw = dragState.yaw + (pt.clientX - dragState.x) * 0.008;
      elev = Math.max(0.14, Math.min(1.42, dragState.elev + (pt.clientY - dragState.y) * 0.008));
      render();
    } else if (dragState.kind === 'target') {
      const wPt = unprojectToZ(pt.x, pt.y, dragState.zPlane);
      const t = scene.targets[dragState.idx];
      t.x = Math.max(-lim, Math.min(lim, wPt.x + dragState.offX));
      t.y = Math.max(-lim, Math.min(lim, wPt.y + dragState.offY));
      syncTargetHeights();
      solveAndRender();
    } else if (dragState.kind === 'building') {
      const wPt = unprojectToZ(pt.x, pt.y, dragState.zPlane);
      const b = scene.buildings[dragState.idx];
      const ob = dragState.origB;
      const bw = ob.x1 - ob.x0, bh = ob.y1 - ob.y0;
      let dx = wPt.x - dragState.startWorld.x;
      let dy = wPt.y - dragState.startWorld.y;
      dx = Math.max(-lim - ob.x0, Math.min(lim - ob.x1, dx));
      dy = Math.max(-lim - ob.y0, Math.min(lim - ob.y1, dy));
      b.x0 = ob.x0 + dx; b.x1 = ob.x0 + dx + bw;
      b.y0 = ob.y0 + dy; b.y1 = ob.y0 + dy + bh;
      dragState.riders.forEach((ti, ri) => {
        scene.targets[ti].x = dragState.origRiders[ri].x + dx;
        scene.targets[ti].y = dragState.origRiders[ri].y + dy;
      });
      syncTargetHeights();
      solveAndRender();
    }
  }

  function onUp() {
    if (!dragState) return;
    dragState = null;
    canvas.style.cursor = hoverItem ? 'move' : 'grab';
  }

  canvas.addEventListener('mousedown', onDown);
  window.addEventListener('mousemove', onMove);
  window.addEventListener('mouseup', onUp);
  canvas.addEventListener('touchstart', onDown, { passive: false });
  window.addEventListener('touchmove', onMove, { passive: false });
  window.addEventListener('touchend', onUp);
  window.addEventListener('resize', resize);

  $('preset').addEventListener('change', () => {
    scene = cloneScene(PRESETS[$('preset').value]);
    $('zslice').value = String(scene.defaultSlice);
    solveAndRender();
  });
  $('method').addEventListener('change', () => {
    solveAndRender();
    if ($('method').value === 'obermeyer' && result && result.constantAltitude !== null) {
      const zInt = Math.max(160, Math.min(295, Math.round(result.constantAltitude)));
      $('zslice').value = String(zInt);
      $('zslice-val').textContent = parseFloat($('zslice').value).toFixed(0) + ' m';
      render();
    }
  });
  $('camera').addEventListener('change', solveAndRender);
  $('rho').addEventListener('change', solveAndRender);
  $('rho').addEventListener('input', () => { $('rho-val').textContent = $('rho').value + ' m'; });
  $('gmax').addEventListener('change', solveAndRender);
  $('gmax').addEventListener('input', () => { $('gmax-val').textContent = $('gmax').value + ' deg'; });
  $('dmax').addEventListener('change', solveAndRender);
  $('dmax').addEventListener('input', () => { $('dmax-val').textContent = $('dmax').value + ' m'; });
  $('dwell').addEventListener('change', solveAndRender);
  $('dwell').addEventListener('input', () => { $('dwell-val').textContent = $('dwell').value + ' m'; });
  $('zslice').addEventListener('input', () => {
    $('zslice-val').textContent = $('zslice').value + ' m';
    render();
  });
  $('show-vol').addEventListener('change', render);
  $('show-slice').addEventListener('change', render);
  $('show-lb').addEventListener('change', render);
  if ($('use-cliques')) $('use-cliques').addEventListener('change', solveAndRender);
  $('reset-btn').addEventListener('click', () => {
    $('preset').value = 'urban';
    $('method').value = 'edge';
    $('camera').value = 'gimballed';
    $('rho').value = '40';
    $('gmax').value = '20';
    $('dmax').value = '235';
    $('dwell').value = '35';
    $('zslice').value = '218';
    $('show-vol').checked = true;
    $('show-slice').checked = true;
    $('show-lb').checked = false;
    if ($('use-cliques')) $('use-cliques').checked = true;
    yaw = 0.65; elev = 0.45;
    scene = cloneScene(PRESETS.urban);
    solveAndRender();
  });

  window.__dubinsAirplaneApp = {
    getScene: () => scene,
    getResult: () => result,
    getParams,
    getLastSolveMs: () => lastSolveMs,
    solveAndRender,
  };

  resize();
  solveAndRender();

  const clampTsp = (v) => Math.max(-(GRID_HALF - 10), Math.min(GRID_HALF - 10, v));
  (window.__dubinsShareProviders = window.__dubinsShareProviders || []).push({
    get: () => ({
      tgts: scene.targets.map((t) => [t.x, t.y]),
      blds: scene.buildings.map((b) => [b.x0, b.x1, b.y0, b.y1, b.h]),
      cam: [yaw, elev],
    }),
    set: (p, params) => {
      let geomChanged = false;
      let camChanged = false;
      const g = (k) => (params ? params.get(k) : p[k]);
      const rawB = g('blds');
      if (typeof rawB === 'string' && rawB) {
        const rows = rawB.split(';').map((s) => s.split(',').map(parseFloat))
          .filter((a) => a.length === 5 && a.every(Number.isFinite));
        if (rows.length >= 1) {
          const lim = GRID_HALF - 10;
          scene.buildings = rows.slice(0, 12).map((r) => {
            const x0 = Math.max(-lim, Math.min(lim - 20, Math.min(r[0], r[1])));
            const x1 = Math.max(x0 + 20, Math.min(lim, Math.max(r[0], r[1])));
            const y0 = Math.max(-lim, Math.min(lim - 20, Math.min(r[2], r[3])));
            const y1 = Math.max(y0 + 20, Math.min(lim, Math.max(r[2], r[3])));
            const h = Math.max(10, Math.min(120, r[4]));
            return { x0, x1, y0, y1, h };
          });
          geomChanged = true;
        }
      }
      const rawT = g('tgts');
      if (typeof rawT === 'string' && rawT) {
        const rows = rawT.split(';').map((s) => s.split(',').map(parseFloat))
          .filter((a) => a.length === 2 && a.every(Number.isFinite));
        if (rows.length >= 2) {
          scene.targets = rows.slice(0, 12).map(([x, y]) => ({ x: clampTsp(x), y: clampTsp(y), z: 0 }));
          geomChanged = true;
        }
      }
      const rawC = g('cam');
      if (typeof rawC === 'string' && rawC) {
        const nums = rawC.split(',').map(parseFloat);
        if (nums.length >= 2 && nums.every(Number.isFinite)) {
          yaw = nums[0];
          elev = Math.max(0.14, Math.min(1.42, nums[1]));
          camChanged = true;
        }
      }
      if (geomChanged) {
        syncTargetHeights();
        solveAndRender();
      } else if (camChanged) {
        render();
      }
    },
  });
  if (window.DubinsShare && window.DubinsShare.sync) window.DubinsShare.sync();

  (window.__dubinsA11yMarkers = window.__dubinsA11yMarkers || []).push({
    canvas,
    getMarkers: () => scene.targets.slice(0, 12).map((t, i) => ({
      id: 'target-' + i,
      label: 'Target T' + (i + 1),
      step: 15,
      fineStep: 4,
      canRotate: false,
      screen: () => { const s = project(scene.targets[i]); return { x: s.x, y: s.y }; },
      pos: () => ({ x: scene.targets[i].x, y: scene.targets[i].y }),
      move: (dx, dy) => {
        scene.targets[i].x = clampTsp(scene.targets[i].x + dx);
        scene.targets[i].y = clampTsp(scene.targets[i].y + dy);
        syncTargetHeights();
        solveAndRender();
      },
    })),
  });
  if (window.DubinsA11y && window.DubinsA11y.flush) window.DubinsA11y.flush();
})();
