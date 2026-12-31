// Dubins airplane page. Start position is the origin.
// Supports default 3D Dubins airplane paths (Owen, Beard, and McLain, 2015)
// and optional steep-terrain navigation with periodic safe loiter sets
// (Lim et al., IEEE RA-L, 2024).
(function () {
  const $ = id => document.getElementById(id);
  const css = name => getComputedStyle(document.documentElement).getPropertyValue(name).trim();
  const rad = d => d * Math.PI / 180;
  const deg = a => a * 180 / Math.PI;

  const DEFAULT_CAMERA = { az: -0.6, el: 0.55, zoom: 1 };

  function setup(canvas, aspect) {
    const w = canvas.getBoundingClientRect().width, h = w * aspect;
    const dpr = window.devicePixelRatio || 1;
    canvas.width = w * dpr;
    canvas.height = h * dpr;
    const ctx = canvas.getContext('2d');
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, w, h);
    return { ctx, w, h };
  }

  function line(ctx, pts, color, width, dash) {
    if (!pts.length) return;
    ctx.strokeStyle = color;
    ctx.lineWidth = width;
    ctx.setLineDash(dash || []);
    ctx.beginPath();
    pts.forEach((p, i) => i ? ctx.lineTo(p[0], p[1]) : ctx.moveTo(p[0], p[1]));
    ctx.stroke();
    ctx.setLineDash([]);
  }

  const view = $('canvas');
  const profile = $('profile');
  const select = $('solution');
  const terrainCb = $('terrain-loiter-mode');
  const terrainControls = $('terrain-controls');
  const presetSelect = $('terrain-preset');

  const inputs = Array.from(document.querySelectorAll('input[data-key]'));
  const initial = inputs.map(i => i.value);
  const initialPreset = presetSelect ? presetSelect.value : 'ridge';

  let cam = { ...DEFAULT_CAMERA };
  let items = [];
  let values = {};
  let chosen = null;
  let pending = false;
  let terrainResult = null;
  let savedUncheckedSliders = null;

  const SLIDER_KEYS = ['x', 'y', 'z', 'th0', 'th1', 'r', 'gmax'];

  function captureSliders() {
    const snap = {};
    for (const k of SLIDER_KEYS) {
      const el = $(k);
      if (el) snap[k] = el.value;
    }
    return snap;
  }

  function applySliderValues(map) {
    for (const [k, val] of Object.entries(map)) {
      const el = $(k);
      if (el && val !== undefined) el.value = String(val);
    }
  }

  function applyPresetDefaults(presetId) {
    const pre = DubinsAirplane.Terrain.getPreset(presetId);
    applySliderValues(pre.defaults);
  }

  function read() {
    values = {};
    for (const i of inputs) {
      const v = i.type === 'checkbox' ? i.checked : parseFloat(i.value);
      values[i.dataset.key] = v;
      const out = $(i.id + '-val');
      if (out) out.textContent = v + (i.dataset.unit || '');
    }
  }

  function solveDefault(v) {
    const p0 = { x: 0, y: 0, z: 0, th: rad(v.th0) };
    const p1 = { x: v.x, y: v.y, z: v.z, th: rad(v.th1) };
    const gmax = rad(v.gmax);
    const all = DubinsAirplane.candidates(p0, p1, v.r, gmax);
    const bound = DubinsAirplane.lowerBound(p0, p1, v.r, gmax);
    const step = Math.max(v.r / 20, all[0].horizontal / 1500);
    const list = all.map(c => {
      const where = c.place ? ' at the ' + c.place + ', ' + (c.turn === 'L' ? 'left' : 'right') : '';
      const label = c.word + ', ' + c.kind + where + ', length ' + c.length.toFixed(2);
      return {
        id: [c.kind, c.word, c.place, c.turn].join('/'),
        label,
        points: DubinsAirplane.sample(p0, c, step),
        readout: [
          'planar word: ' + c.word,
          'construction: ' + c.kind + where,
          'length: ' + c.length.toFixed(3),
          'lower bound: ' + bound.toFixed(3),
          'turn radius: ' + c.radius.toFixed(3),
          'pitch angle: ' + (c.pitch * 180 / Math.PI).toFixed(2) + ' deg'
        ]
      };
    });
    const need = Math.abs(p1.z) / Math.tan(gmax);
    const lmin = Math.min(...Object.values(DubinsAirplane.words(p0, p1, v.r)).map(w => w.length));
    const level = need <= lmin ? 'low' : need > lmin + 2 * Math.PI * v.r ? 'high' : 'medium';
    return { items: list, message: 'Altitude case: ' + level + '.' };
  }

  function solveTerrain(v) {
    const p0 = { x: 0, y: 0, z: 0, th: rad(v.th0) };
    const p1 = { x: v.x, y: v.y, z: v.z, th: rad(v.th1) };
    const gmax = rad(v.gmax);
    const presetId = presetSelect ? presetSelect.value : 'ridge';
    const hMin = v.hmin;
    const hMax = Math.max(hMin + 0.1, v.hmax);

    const res = DubinsAirplane.Terrain.plan(p0, p1, v.r, gmax, presetId, hMin, hMax);
    terrainResult = res;

    const sLoiter = res.startLoiter;
    const gLoiter = res.goalLoiter;
    const base = res.baseline;
    const sp = res.safePath;

    const sTag = sLoiter.safe ? 'SAFE' : 'UNSAFE';
    const gTag = gLoiter.safe ? 'SAFE' : 'UNSAFE';
    const termTag = res.terminalSafe
      ? 'SAFE (non-ICS 360 deg)'
      : 'UNSAFE (ICS risk)';
    const baseTag = base.stats.collides ? 'COLLIDES' : 'clear';

    const list = [];
    if (sp) {
      list.push({
        id: 'terrain-safe',
        kind: 'terrain-safe',
        label: 'terrain-safe Dubins (' + sp.legs.length + ' legs), length ' + sp.length.toFixed(2),
        points: sp.points,
        readout: [
          'preset: ' + res.preset.name,
          'length: ' + sp.length.toFixed(3) + ' (baseline ' + base.candidate.length.toFixed(3) + ')',
          'legs: ' + sp.legs.length + ', min radius: ' + sp.minRadius.toFixed(3),
          'peak |pitch|: ' + deg(sp.maxAbsPitch).toFixed(2) + ' deg (limit ' + v.gmax.toFixed(0) + ')',
          'clearance: ' + sp.stats.minClear.toFixed(3) + ' to ' + sp.stats.maxAgl.toFixed(3) + ' AGL',
          'corridor: [' + hMin.toFixed(2) + ', ' + hMax.toFixed(2) + '] AGL',
          'start loiter (' + sLoiter.turn + '): ' + sTag + ' (' + sLoiter.minClear.toFixed(2) + '..' + sLoiter.maxAgl.toFixed(2) + ')',
          'goal loiter (' + gLoiter.turn + '): ' + gTag + ' (' + gLoiter.minClear.toFixed(2) + '..' + gLoiter.maxAgl.toFixed(2) + ')',
          'terminal safety: ' + termTag,
          'baseline min clear: ' + base.stats.minClear.toFixed(3) + ' (' + baseTag + ')'
        ]
      });
    }

    list.push({
      id: 'terrain-baseline',
      kind: 'terrain-baseline',
      label: 'unconstrained baseline (' + base.candidate.word + '), length ' + base.candidate.length.toFixed(2) + (base.stats.collides ? ' [collides]' : ''),
      points: base.points,
      readout: [
        'preset: ' + res.preset.name + ' (baseline)',
        'word: ' + base.candidate.word + ', length: ' + base.candidate.length.toFixed(3),
        'radius: ' + base.candidate.radius.toFixed(3) + ', pitch: ' + deg(base.candidate.pitch).toFixed(2) + ' deg',
        'clearance: ' + base.stats.minClear.toFixed(3) + ' to ' + base.stats.maxAgl.toFixed(3) + ' (' + baseTag + ')',
        'corridor: [' + hMin.toFixed(2) + ', ' + hMax.toFixed(2) + '] AGL',
        'start loiter (' + sLoiter.turn + '): ' + sTag + ' (' + sLoiter.minClear.toFixed(2) + '..' + sLoiter.maxAgl.toFixed(2) + ')',
        'goal loiter (' + gLoiter.turn + '): ' + gTag + ' (' + gLoiter.minClear.toFixed(2) + '..' + gLoiter.maxAgl.toFixed(2) + ')',
        'terminal safety: ' + termTag
      ]
    });

    let msg = '';
    if (!sp) {
      msg = 'No terrain-safe 3D Dubins path found inside [' + hMin.toFixed(2) + ', ' + hMax.toFixed(2) + '] AGL. Showing unconstrained baseline and loiter checks.';
    } else if (!res.terminalSafe) {
      msg = 'Warning: start or goal loiter circle violates terrain corridor (red circle, ICS risk).';
    } else if (base.stats.collides) {
      msg = 'Safe path clears terrain inside [' + hMin.toFixed(2) + ', ' + hMax.toFixed(2) + '] AGL; unconstrained baseline violates clearance (min ' + base.stats.minClear.toFixed(2) + ').';
    } else {
      msg = 'Safe path and both 360 deg loiter circles verified inside [' + hMin.toFixed(2) + ', ' + hMax.toFixed(2) + '] AGL.';
    }
    return { items: list, message: msg };
  }

  function solve() {
    read();
    const terrainOn = !!(terrainCb && terrainCb.checked);
    if (terrainControls) terrainControls.hidden = !terrainOn;
    if (!terrainOn) terrainResult = null;

    const result = terrainOn ? solveTerrain(values) : solveDefault(values);
    items = result.items;
    $('message').textContent = result.message || '';
    select.innerHTML = '';
    items.forEach((it, i) => {
      const prefix = !terrainOn && i === 0 ? 'shortest: ' : '';
      select.add(new Option(prefix + it.label, i));
    });
    const keep = items.findIndex(it => it.id === chosen);
    select.value = keep > 0 ? keep : 0;
    draw();
  }

  function draw() {
    const it = items[+select.value];
    $('readout').textContent = it ? it.readout.join('\n') : 'no feasible path found';
    if (terrainCb && terrainCb.checked && terrainResult) {
      draw3dTerrain(it, terrainResult);
      drawProfileTerrain(it, terrainResult);
    } else {
      draw3dDefault(it);
      drawProfileDefault(it);
    }
  }

  // Exact match to Dubins3DView default 3D projection and rendering.
  function draw3dDefault(it) {
    const { ctx, w, h } = setup(view, 0.8);
    if (!it) return;
    const all = $('show-all').checked ? items.flatMap(q => q.points) : it.points;
    const lo = {}, hi = {};
    for (const k of ['x', 'y', 'z']) {
      lo[k] = Math.min(...all.map(p => p[k]));
      hi[k] = Math.max(...all.map(p => p[k]));
    }
    const mid = { x: (lo.x + hi.x) / 2, y: (lo.y + hi.y) / 2, z: (lo.z + hi.z) / 2 };
    const size = Math.max(Math.hypot(hi.x - lo.x, hi.y - lo.y, hi.z - lo.z), 1e-6);
    const scale = cam.zoom * 0.92 * Math.min(w, h / 0.8) / size;
    const ca = Math.cos(cam.az), sa = Math.sin(cam.az), ce = Math.cos(cam.el), se = Math.sin(cam.el);
    const proj = (x, y, z) => {
      const u = x - mid.x, v = y - mid.y, t = z - mid.z;
      const xr = u * ca - v * sa, yr = u * sa + v * ca;
      return [w / 2 + scale * xr, h / 2 - scale * (t * ce + yr * se)];
    };
    const pt = p => proj(p.x, p.y, p.z);

    const raw = size / 8, mag = Math.pow(10, Math.floor(Math.log10(raw)));
    const d = mag * (raw / mag < 2 ? 2 : raw / mag < 5 ? 5 : 10);
    const x0 = Math.floor(lo.x / d) * d, x1 = Math.ceil(hi.x / d) * d;
    const y0 = Math.floor(lo.y / d) * d, y1 = Math.ceil(hi.y / d) * d;
    for (let x = x0; x <= x1 + d / 2; x += d) line(ctx, [proj(x, y0, lo.z), proj(x, y1, lo.z)], css('--panel-border'), 1);
    for (let y = y0; y <= y1 + d / 2; y += d) line(ctx, [proj(x0, y, lo.z), proj(x1, y, lo.z)], css('--panel-border'), 1);
    ctx.font = '15px serif';
    ctx.fillStyle = css('--ink-faint');
    for (const [name, v] of [['x', [d, 0, 0]], ['y', [0, d, 0]], ['z', [0, 0, d]]]) {
      const end = proj(x0 + v[0], y0 + v[1], lo.z + v[2]);
      line(ctx, [proj(x0, y0, lo.z), end], css('--ink'), 1.5);
      ctx.fillText(name, end[0] + 4, end[1] - 4);
    }
    ctx.fillText('grid spacing ' + +d.toPrecision(2), 8, h - 8);

    if ($('show-all').checked)
      for (const q of items) if (q !== it) line(ctx, q.points.map(pt), css('--panel-border'), 1.2, [7, 6]);
    line(ctx, it.points.map(p => proj(p.x, p.y, lo.z)), css('--ink-faint'), 1, [4, 3]);
    const stride = Math.max(1, Math.floor(it.points.length / 24));
    for (let i = 0; i < it.points.length; i += stride) {
      const p = it.points[i];
      line(ctx, [pt(p), proj(p.x, p.y, lo.z)], css('--panel-border'), 1);
    }
    line(ctx, it.points.map(pt), css('--accent'), 3);

    const ends = [[it.points[0], css('--accent2'), 'start'], [it.points[it.points.length - 1], css('--ok'), 'goal']];
    for (const [p, color, label] of ends) {
      const L = 0.07 * size, c = Math.cos(p.pitch);
      const tip = proj(p.x + L * c * Math.cos(p.th), p.y + L * c * Math.sin(p.th), p.z + L * Math.sin(p.pitch));
      const base = pt(p), a = Math.atan2(tip[1] - base[1], tip[0] - base[0]);
      line(ctx, [base, tip], color, 2.5);
      line(ctx, [[tip[0] - 8 * Math.cos(a - 0.45), tip[1] - 8 * Math.sin(a - 0.45)], tip,
                 [tip[0] - 8 * Math.cos(a + 0.45), tip[1] - 8 * Math.sin(a + 0.45)]], color, 2.5);
      ctx.fillStyle = color;
      ctx.beginPath();
      ctx.arc(base[0], base[1], 4, 0, 2 * Math.PI);
      ctx.fill();
      ctx.fillText(label, base[0] + 8, base[1] + 14);
    }
  }

  function panelDefault(ctx, box, pts, key, color, label, marks) {
    const smax = Math.max(pts[pts.length - 1].s, 1e-9);
    const vals = pts.map(key).concat(marks);
    let lo = Math.min(...vals), hi = Math.max(...vals);
    if (hi - lo < 1e-9) { lo -= 1; hi += 1; }
    const pad = 0.1 * (hi - lo);
    lo -= pad; hi += pad;
    const X = s => box.x + box.w * s / smax, Y = v => box.y + box.h * (1 - (v - lo) / (hi - lo));
    ctx.strokeStyle = css('--panel-border');
    ctx.lineWidth = 1;
    ctx.strokeRect(box.x, box.y, box.w, box.h);
    for (const m of marks) line(ctx, [[box.x, Y(m)], [box.x + box.w, Y(m)]], css('--ink-faint'), 1, [5, 4]);
    line(ctx, pts.map(p => [X(p.s), Y(key(p))]), color, 2);
    ctx.fillStyle = css('--ink-faint');
    ctx.font = '15px serif';
    ctx.fillText(label, box.x + 4, box.y - 4);
    ctx.textAlign = 'right';
    ctx.fillText((hi - pad).toFixed(1), box.x - 4, Y(hi - pad) + 4);
    ctx.fillText((lo + pad).toFixed(1), box.x - 4, Y(lo + pad) + 4);
    ctx.fillText('horizontal distance ' + smax.toFixed(2), box.x + box.w, box.y + box.h + 13);
    ctx.textAlign = 'left';
  }

  function drawProfileDefault(it) {
    const { ctx, w, h } = setup(profile, 0.55);
    if (!it) return;
    const x = 46, width = w - x - 8, height = h / 2 - 36;
    panelDefault(ctx, { x, y: 18, w: width, h: height }, it.points, p => p.z, css('--accent'), 'altitude z', []);
    const d2 = 180 / Math.PI;
    const lims = [-rad(values.gmax), rad(values.gmax)].map(v => v * d2);
    panelDefault(ctx, { x, y: h / 2 + 14, w: width, h: height }, it.points, p => p.pitch * d2,
                 css('--accent2'), 'pitch angle (deg), dashed lines at the limits', lims);
  }

  // ---------------------------------------------------------------------------
  // Steep-terrain 3D visualization (mesh + safe loiter circles + baseline + path)
  // ---------------------------------------------------------------------------
  function draw3dTerrain(it, res) {
    const { ctx, w, h } = setup(view, 0.8);
    if (!it || !res) return;
    const pre = res.preset;
    const heightFn = pre.height;

    // Determine terrain grid extent covering preset domain + start/goal/loiters/path
    const allPts = res.baseline.points.concat(
      res.startLoiter.pts,
      res.goalLoiter.pts,
      res.safePath ? res.safePath.points : []
    );
    let xMin = pre.domain.xMin, xMax = pre.domain.xMax;
    let yMin = pre.domain.yMin, yMax = pre.domain.yMax;
    for (const p of allPts) {
      if (p.x - 1.2 < xMin) xMin = p.x - 1.2;
      if (p.x + 1.2 > xMax) xMax = p.x + 1.2;
      if (p.y - 1.2 < yMin) yMin = p.y - 1.2;
      if (p.y + 1.2 > yMax) yMax = p.y + 1.2;
    }

    // Sample terrain elevation mesh
    const nx = 28, ny = 24;
    const grid = [];
    let zTerrMin = Infinity, zTerrMax = -Infinity;
    for (let ix = 0; ix <= nx; ix++) {
      const col = [];
      const x = xMin + (xMax - xMin) * (ix / nx);
      for (let iy = 0; iy <= ny; iy++) {
        const y = yMin + (yMax - yMin) * (iy / ny);
        const z = heightFn(x, y);
        if (z < zTerrMin) zTerrMin = z;
        if (z > zTerrMax) zTerrMax = z;
        col.push({ x, y, z });
      }
      grid.push(col);
    }

    const lo = {
      x: xMin,
      y: yMin,
      z: Math.min(zTerrMin, ...allPts.map(p => p.z))
    };
    const hi = {
      x: xMax,
      y: yMax,
      z: Math.max(zTerrMax, ...allPts.map(p => p.z))
    };
    const mid = { x: (lo.x + hi.x) / 2, y: (lo.y + hi.y) / 2, z: (lo.z + hi.z) / 2 };
    const size = Math.max(Math.hypot(hi.x - lo.x, hi.y - lo.y, hi.z - lo.z), 1e-6);
    const scale = cam.zoom * 0.96 * Math.min(w, h / 0.8) / size;
    const ca = Math.cos(cam.az), sa = Math.sin(cam.az), ce = Math.cos(cam.el), se = Math.sin(cam.el);

    const proj = (x, y, z) => {
      const u = x - mid.x, v = y - mid.y, t = z - mid.z;
      const xr = u * ca - v * sa, yr = u * sa + v * ca;
      return [w / 2 + scale * xr, h / 2 - scale * (t * ce + yr * se)];
    };
    const depthOf = (x, y, z) => {
      const u = x - mid.x, v = y - mid.y, t = z - mid.z;
      const yr = u * sa + v * ca;
      return t * se - yr * ce;
    };
    const pt = p => proj(p.x, p.y, p.z);

    // Subtle reference frame axes at lowest corner
    const raw = size / 8, mag = Math.pow(10, Math.floor(Math.log10(raw)));
    const d = mag * (raw / mag < 2 ? 2 : raw / mag < 5 ? 5 : 10);
    ctx.font = '14px serif';
    ctx.fillStyle = css('--ink-faint');
    for (const [name, vec] of [['x', [d, 0, 0]], ['y', [0, d, 0]], ['z', [0, 0, d]]]) {
      const end = proj(xMin + vec[0], yMin + vec[1], lo.z + vec[2]);
      line(ctx, [proj(xMin, yMin, lo.z), end], css('--ink'), 1.3);
      ctx.fillText(name, end[0] + 4, end[1] - 4);
    }

    // Build and painter-sort 3D terrain quads
    const zSpan = Math.max(zTerrMax - zTerrMin, 1e-6);
    const quads = [];
    for (let ix = 0; ix < nx; ix++) {
      for (let iy = 0; iy < ny; iy++) {
        const p00 = grid[ix][iy];
        const p10 = grid[ix + 1][iy];
        const p11 = grid[ix + 1][iy + 1];
        const p01 = grid[ix][iy + 1];
        const cx = 0.25 * (p00.x + p10.x + p11.x + p01.x);
        const cy = 0.25 * (p00.y + p10.y + p11.y + p01.y);
        const cz = 0.25 * (p00.z + p10.z + p11.z + p01.z);
        // Surface normal for gentle hill-shading
        const ex1 = p10.x - p00.x, ey1 = p10.y - p00.y, ez1 = p10.z - p00.z;
        const ex2 = p01.x - p00.x, ey2 = p01.y - p00.y, ez2 = p01.z - p00.z;
        let nxv = ey1 * ez2 - ez1 * ey2;
        let nyv = ez1 * ex2 - ex1 * ez2;
        let nzv = ex1 * ey2 - ey1 * ex2;
        const nLen = Math.hypot(nxv, nyv, nzv) || 1;
        nxv /= nLen; nyv /= nLen; nzv /= nLen;
        if (nzv < 0) { nxv = -nxv; nyv = -nyv; nzv = -nzv; }
        const shade = 0.72 + 0.28 * Math.max(0, -0.45 * nxv - 0.35 * nyv + 0.82 * nzv);
        const elev = (cz - zTerrMin) / zSpan;
        quads.push({ p00, p10, p11, p01, elev, shade, depth: depthOf(cx, cy, cz) });
      }
    }
    quads.sort((a, b) => a.depth - b.depth);

    for (let qi = 0; qi < quads.length; qi++) {
      const q = quads[qi];
      const e = q.elev;
      // Soft topographic palette matching site parchment aesthetic
      let rC, gC, bC;
      if (e < 0.45) {
        const t = e / 0.45;
        rC = 198 + t * 18;
        gC = 208 - t * 6;
        bC = 182 - t * 12;
      } else {
        const t = (e - 0.45) / 0.55;
        rC = 216 - t * 38;
        gC = 202 - t * 46;
        bC = 170 - t * 38;
      }
      const sh = q.shade;
      const fill = 'rgba(' + Math.round(rC * sh) + ',' + Math.round(gC * sh) + ',' + Math.round(bC * sh) + ',0.78)';
      const a = pt(q.p00), b = pt(q.p10), c = pt(q.p11), dPt = pt(q.p01);
      ctx.fillStyle = fill;
      ctx.strokeStyle = 'rgba(110,100,85,0.28)';
      ctx.lineWidth = 0.65;
      ctx.beginPath();
      ctx.moveTo(a[0], a[1]);
      ctx.lineTo(b[0], b[1]);
      ctx.lineTo(c[0], c[1]);
      ctx.lineTo(dPt[0], dPt[1]);
      ctx.closePath();
      ctx.fill();
      ctx.stroke();
    }

    // Draw safe/unsafe periodic loiter circles at start & goal
    const drawLoiter = (lc, tag) => {
      const col = lc.safe ? css('--ok') : '#b42318';
      const dash = lc.safe ? [] : [5, 3];
      // Vertical struts from circle down to terrain at 4 quarters
      for (let k = 0; k < 4; k++) {
        const idx = Math.floor(k * (lc.pts.length - 1) / 4);
        const p = lc.pts[idx];
        line(ctx, [pt(p), proj(p.x, p.y, p.zTerr)], lc.safe ? 'rgba(46,107,48,0.35)' : 'rgba(180,35,24,0.45)', 1);
      }
      // Terrain shadow ring
      line(ctx, lc.pts.map(p => proj(p.x, p.y, p.zTerr)), lc.safe ? 'rgba(46,107,48,0.28)' : 'rgba(180,35,24,0.32)', 1, [3, 3]);
      // Elevated loiter circle
      line(ctx, lc.pts.map(pt), col, 2.5, dash);
      const cp = proj(lc.cx, lc.cy, lc.cz);
      ctx.fillStyle = col;
      ctx.beginPath();
      ctx.arc(cp[0], cp[1], 2.5, 0, 2 * Math.PI);
      ctx.fill();
      if (!lc.safe) {
        ctx.font = '12px serif';
        ctx.fillText(tag + ' UNSAFE', cp[0] + 6, cp[1] - 5);
      }
    };
    drawLoiter(res.startLoiter, 'start');
    drawLoiter(res.goalLoiter, 'goal');

    // Draw dashed direct unconstrained Dubins baseline (highlight terrain collision in red)
    const basePts = res.baseline.points;
    const isBaselineSelected = it.kind === 'terrain-baseline';
    for (let i = 1; i < basePts.length; i++) {
      const pA = basePts[i - 1], pB = basePts[i];
      const bad = !pA.inCorridor || !pB.inCorridor;
      const col = bad ? '#c0392b' : '#5e656d';
      const lw = bad ? (isBaselineSelected ? 3.0 : 2.3) : (isBaselineSelected ? 2.4 : 1.7);
      line(ctx, [pt(pA), pt(pB)], col, lw, [6, 4]);
    }
    if (res.baseline.stats.collides && res.baseline.stats.minClearPt) {
      const mp = pt(res.baseline.stats.minClearPt);
      ctx.strokeStyle = '#b42318';
      ctx.lineWidth = 2.2;
      ctx.beginPath();
      ctx.moveTo(mp[0] - 5, mp[1] - 5); ctx.lineTo(mp[0] + 5, mp[1] + 5);
      ctx.moveTo(mp[0] + 5, mp[1] - 5); ctx.lineTo(mp[0] - 5, mp[1] + 5);
      ctx.stroke();
    }

    // Draw planned terrain-clearing 3D Dubins path in orange
    if (res.safePath && res.safePath.points.length > 1) {
      const spPts = res.safePath.points;
      const alphaPath = isBaselineSelected ? 0.55 : 1.0;
      // Ground track draped on terrain surface
      line(ctx, spPts.map(p => proj(p.x, p.y, p.zTerr)), 'rgba(164,69,15,0.32)', 1.2, [3, 3]);
      // Vertical clearance struts down to terrain
      const stride = Math.max(1, Math.floor(spPts.length / 22));
      for (let i = 0; i < spPts.length; i += stride) {
        const p = spPts[i];
        line(ctx, [pt(p), proj(p.x, p.y, p.zTerr)], 'rgba(164,69,15,0.28)', 1);
      }
      ctx.save();
      ctx.globalAlpha = alphaPath;
      line(ctx, spPts.map(pt), css('--accent'), isBaselineSelected ? 2.2 : 3.2);
      ctx.restore();
    }

    // Start and goal 3D pose arrows
    const endPts = (res.safePath && res.safePath.points.length) ? res.safePath.points : basePts;
    const ends = [
      [endPts[0], css('--accent2'), 'start'],
      [endPts[endPts.length - 1], css('--ok'), 'goal']
    ];
    ctx.font = '14px serif';
    for (const [p, color, label] of ends) {
      const L = 0.075 * size, c = Math.cos(p.pitch || 0);
      const tip = proj(p.x + L * c * Math.cos(p.th), p.y + L * c * Math.sin(p.th), p.z + L * Math.sin(p.pitch || 0));
      const baseP = pt(p), a = Math.atan2(tip[1] - baseP[1], tip[0] - baseP[0]);
      line(ctx, [baseP, tip], color, 2.5);
      line(ctx, [[tip[0] - 8 * Math.cos(a - 0.45), tip[1] - 8 * Math.sin(a - 0.45)], tip,
                 [tip[0] - 8 * Math.cos(a + 0.45), tip[1] - 8 * Math.sin(a + 0.45)]], color, 2.5);
      ctx.fillStyle = color;
      ctx.beginPath();
      ctx.arc(baseP[0], baseP[1], 4, 0, 2 * Math.PI);
      ctx.fill();
      ctx.fillText(label, baseP[0] + 8, baseP[1] + 14);
    }

    // Compact legend in top-left corner
    const legItems = [
      { label: 'planned 3D Dubins', color: css('--accent'), dash: [] },
      { label: res.terminalSafe ? 'safe loiter circles' : 'loiter (red = unsafe)', color: res.terminalSafe ? css('--ok') : '#b42318', dash: res.terminalSafe ? [] : [4, 2] },
      { label: 'unconstrained baseline', color: res.baseline.stats.collides ? '#c0392b' : '#5e656d', dash: [5, 3] }
    ];
    const lx = 10, ly = 10, lwBox = w < 380 ? 156 : 182, lhBox = 56;
    ctx.fillStyle = 'rgba(250,248,242,0.88)';
    ctx.strokeStyle = css('--panel-border');
    ctx.lineWidth = 1;
    ctx.fillRect(lx, ly, lwBox, lhBox);
    ctx.strokeRect(lx, ly, lwBox, lhBox);
    ctx.font = w < 380 ? '11px serif' : '12px serif';
    legItems.forEach((item, idx) => {
      const yy = ly + 15 + idx * 16;
      line(ctx, [[lx + 8, yy], [lx + 26, yy]], item.color, 2.2, item.dash);
      ctx.fillStyle = css('--ink');
      ctx.fillText(item.label, lx + 32, yy + 4);
    });

    ctx.fillStyle = css('--ink-faint');
    ctx.font = '13px serif';
    ctx.fillText('terrain: ' + pre.name + ' (equal axis scale)', 8, h - 8);
  }

  // Terrain-aware altitude corridor + pitch profile
  function drawProfileTerrain(it, res) {
    const { ctx, w, h } = setup(profile, 0.55);
    if (!it || !res) return;
    const pts = it.points;
    if (!pts || pts.length < 2) return;
    const x = 46, width = w - x - 8, height = h / 2 - 36;
    const boxTop = { x, y: 18, w: width, h: height };
    const smax = Math.max(pts[pts.length - 1].s, 1e-9);
    const hMin = res.hMin, hMax = res.hMax;

    const zVals = [];
    for (const p of pts) {
      zVals.push(p.z, p.zTerr, p.zTerr + hMin, p.zTerr + hMax);
    }
    let lo = Math.min(...zVals), hi = Math.max(...zVals);
    if (hi - lo < 1e-6) { lo -= 1; hi += 1; }
    const pad = 0.08 * (hi - lo);
    lo -= pad; hi += pad;
    const X = s => boxTop.x + boxTop.w * s / smax;
    const Y = v => boxTop.y + boxTop.h * (1 - (v - lo) / (hi - lo));

    ctx.strokeStyle = css('--panel-border');
    ctx.lineWidth = 1;
    ctx.strokeRect(boxTop.x, boxTop.y, boxTop.w, boxTop.h);

    // Shaded safe altitude corridor [z_terr + h_min, z_terr + h_max]
    ctx.fillStyle = 'rgba(46,107,48,0.09)';
    ctx.beginPath();
    pts.forEach((p, i) => i ? ctx.lineTo(X(p.s), Y(p.zTerr + hMax)) : ctx.moveTo(X(p.s), Y(p.zTerr + hMax)));
    for (let i = pts.length - 1; i >= 0; i--) ctx.lineTo(X(pts[i].s), Y(pts[i].zTerr + hMin));
    ctx.closePath();
    ctx.fill();

    // Shaded terrain profile z_terr(s)
    ctx.fillStyle = 'rgba(176,162,138,0.40)';
    ctx.beginPath();
    ctx.moveTo(X(pts[0].s), boxTop.y + boxTop.h);
    pts.forEach(p => ctx.lineTo(X(p.s), Y(p.zTerr)));
    ctx.lineTo(X(pts[pts.length - 1].s), boxTop.y + boxTop.h);
    ctx.closePath();
    ctx.fill();
    line(ctx, pts.map(p => [X(p.s), Y(p.zTerr)]), '#7d6e58', 1.4);

    // Dashed corridor limits
    line(ctx, pts.map(p => [X(p.s), Y(p.zTerr + hMin)]), css('--ok'), 1.1, [4, 4]);
    line(ctx, pts.map(p => [X(p.s), Y(p.zTerr + hMax)]), css('--ok'), 1.1, [4, 4]);

    // Active path altitude (color red wherever corridor is violated)
    for (let i = 1; i < pts.length; i++) {
      const a = pts[i - 1], b = pts[i];
      const bad = !a.inCorridor || !b.inCorridor;
      line(ctx, [[X(a.s), Y(a.z)], [X(b.s), Y(b.z)]], bad ? '#c0392b' : css('--accent'), 2.2);
    }

    ctx.fillStyle = css('--ink-faint');
    ctx.font = w < 420 ? '12px serif' : '14px serif';
    ctx.fillText(w < 420 ? 'altitude z vs terrain & corridor' : 'altitude z (orange), terrain (shaded), corridor [z_terr + h_min, z_terr + h_max]', boxTop.x + 4, boxTop.y - 4);
    ctx.textAlign = 'right';
    ctx.fillText((hi - pad).toFixed(1), boxTop.x - 4, Y(hi - pad) + 4);
    ctx.fillText((lo + pad).toFixed(1), boxTop.x - 4, Y(lo + pad) + 4);
    ctx.fillText('horizontal distance ' + smax.toFixed(2), boxTop.x + boxTop.w, boxTop.y + boxTop.h + 13);
    ctx.textAlign = 'left';

    // Bottom panel: pitch angle
    const d2 = 180 / Math.PI;
    const lims = [-rad(values.gmax), rad(values.gmax)].map(v => v * d2);
    const pitchLabel = w < 420 ? 'pitch angle (deg), limits dashed' : 'pitch angle (deg), dashed lines at the limits';
    panelTerrainPitch(ctx, { x, y: h / 2 + 14, w: width, h: height }, pts, p => p.pitch * d2,
                      css('--accent2'), pitchLabel, lims, w < 420 ? '12px serif' : '14px serif');
  }

  function panelTerrainPitch(ctx, box, pts, key, color, label, marks, font) {
    const smax = Math.max(pts[pts.length - 1].s, 1e-9);
    const vals = pts.map(key).concat(marks);
    let lo = Math.min(...vals), hi = Math.max(...vals);
    if (hi - lo < 1e-9) { lo -= 1; hi += 1; }
    const pad = 0.1 * (hi - lo);
    lo -= pad; hi += pad;
    const X = s => box.x + box.w * s / smax, Y = v => box.y + box.h * (1 - (v - lo) / (hi - lo));
    ctx.strokeStyle = css('--panel-border');
    ctx.lineWidth = 1;
    ctx.strokeRect(box.x, box.y, box.w, box.h);
    for (const m of marks) line(ctx, [[box.x, Y(m)], [box.x + box.w, Y(m)]], css('--ink-faint'), 1, [5, 4]);
    line(ctx, pts.map(p => [X(p.s), Y(key(p))]), color, 2);
    ctx.fillStyle = css('--ink-faint');
    ctx.font = font;
    ctx.fillText(label, box.x + 4, box.y - 4);
    ctx.textAlign = 'right';
    ctx.fillText((hi - pad).toFixed(1), box.x - 4, Y(hi - pad) + 4);
    ctx.fillText((lo + pad).toFixed(1), box.x - 4, Y(lo + pad) + 4);
    ctx.fillText('horizontal distance ' + smax.toFixed(2), box.x + box.w, box.y + box.h + 13);
    ctx.textAlign = 'left';
  }

  // Event wiring
  function schedule() {
    if (pending) return;
    pending = true;
    requestAnimationFrame(() => { pending = false; solve(); });
  }
  inputs.forEach(i => i.addEventListener('input', schedule));

  if (terrainCb) {
    terrainCb.addEventListener('change', () => {
      if (terrainCb.checked) {
        savedUncheckedSliders = captureSliders();
        applyPresetDefaults(presetSelect ? presetSelect.value : 'ridge');
      } else {
        if (savedUncheckedSliders) {
          applySliderValues(savedUncheckedSliders);
          savedUncheckedSliders = null;
        }
      }
      chosen = null;
      solve();
    });
  }

  if (presetSelect) {
    presetSelect.addEventListener('change', () => {
      if (terrainCb && terrainCb.checked) {
        applyPresetDefaults(presetSelect.value);
        chosen = null;
        solve();
      }
    });
  }

  select.addEventListener('change', () => {
    if (items[+select.value]) chosen = items[+select.value].id;
    draw();
  });
  $('show-all').addEventListener('change', draw);
  $('reset-btn').addEventListener('click', () => {
    inputs.forEach((i, k) => { i.value = initial[k]; if (i.type === 'checkbox') i.checked = i.defaultChecked; });
    if (terrainCb) terrainCb.checked = false;
    if (presetSelect) presetSelect.value = initialPreset;
    if (terrainControls) terrainControls.hidden = true;
    savedUncheckedSliders = null;
    cam = { ...DEFAULT_CAMERA };
    chosen = null;
    solve();
  });

  const setView = (az, el) => { cam.az = az; cam.el = el; draw(); };
  $('view-3d').addEventListener('click', () => setView(DEFAULT_CAMERA.az, DEFAULT_CAMERA.el));
  $('view-top').addEventListener('click', () => setView(0, Math.PI / 2));
  $('view-side').addEventListener('click', () => setView(0, 0));

  let last = null;
  view.addEventListener('pointerdown', e => { last = [e.clientX, e.clientY]; view.setPointerCapture(e.pointerId); });
  view.addEventListener('pointermove', e => {
    if (!last) return;
    cam.az += (e.clientX - last[0]) * 0.008;
    cam.el = Math.max(0, Math.min(Math.PI / 2, cam.el + (e.clientY - last[1]) * 0.008));
    last = [e.clientX, e.clientY];
    draw();
  });
  view.addEventListener('pointerup', () => { last = null; });
  view.addEventListener('pointercancel', () => { last = null; });
  view.addEventListener('wheel', e => {
    e.preventDefault();
    cam.zoom = Math.max(0.3, Math.min(5, cam.zoom * Math.exp(-e.deltaY * 0.001)));
    draw();
  }, { passive: false });
  window.addEventListener('resize', draw);

  solve();

  (window.__dubinsShareProviders = window.__dubinsShareProviders || []).push({
    get: () => ({ cam: [cam.az, cam.el, cam.zoom] }),
    set: (p, params) => {
      const raw = params ? params.get('cam') : p.cam;
      if (typeof raw === 'string' && raw) {
        const nums = raw.split(',').map(parseFloat);
        if (nums.length >= 2 && nums.every(Number.isFinite)) {
          cam.az = nums[0];
          cam.el = Math.max(0, Math.min(Math.PI / 2, nums[1]));
          if (nums.length >= 3) cam.zoom = Math.max(0.3, Math.min(5, nums[2]));
          draw();
        }
      }
    },
  });
  if (window.DubinsShare && window.DubinsShare.sync) window.DubinsShare.sync();

  (window.__dubinsA11yCameras = window.__dubinsA11yCameras || []).push({
    canvas: view,
    rotate: (dAz, dEl) => {
      cam.az += dAz;
      cam.el = Math.max(0, Math.min(Math.PI / 2, cam.el + dEl));
      draw();
    },
    zoom: (f) => {
      cam.zoom = Math.max(0.3, Math.min(5, cam.zoom * f));
      draw();
    },
  });
  if (window.DubinsA11y && window.DubinsA11y.flush) window.DubinsA11y.flush();
})();
