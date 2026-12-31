// Shared drawing and controls for the 3D planner pages: a rotatable
// orthographic view, an altitude profile, and the candidate selector.

const Dubins3DView = (() => {
  const $ = id => document.getElementById(id);
  const css = name => getComputedStyle(document.documentElement).getPropertyValue(name).trim();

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
    ctx.strokeStyle = color;
    ctx.lineWidth = width;
    ctx.setLineDash(dash || []);
    ctx.beginPath();
    pts.forEach((p, i) => i ? ctx.lineTo(p[0], p[1]) : ctx.moveTo(p[0], p[1]));
    ctx.stroke();
    ctx.setLineDash([]);
  }

  function wrapLines(ctx, text, maxW) {
    const words = String(text || '').trim().split(/\s+/).filter(Boolean);
    if (!words.length) return [];
    const lines = [];
    let cur = words[0];
    for (let i = 1; i < words.length; i++) {
      const next = cur + ' ' + words[i];
      if (ctx.measureText(next).width <= maxW) cur = next;
      else { lines.push(cur); cur = words[i]; }
    }
    lines.push(cur);
    return lines;
  }

  function drawBanner(ctx, w, text, yTop) {
    const fontSize = w < 400 ? 13 : 15;
    ctx.font = fontSize + 'px serif';
    const padX = 12, padY = 7, lineH = fontSize + 5;
    const maxTextW = Math.max(80, w - 2 * (12 + padX));
    const lines = wrapLines(ctx, text, maxTextW);
    if (!lines.length) return yTop;
    const textW = Math.max(...lines.map(l => ctx.measureText(l).width));
    const boxW = Math.min(w - 16, textW + 2 * padX);
    const boxH = lines.length * lineH + 2 * padY - 3;
    const bx = (w - boxW) / 2, by = yTop;
    ctx.save();
    ctx.fillStyle = css('--panel') || '#faf8f2';
    ctx.globalAlpha = 0.92;
    ctx.fillRect(bx, by, boxW, boxH);
    ctx.globalAlpha = 1;
    ctx.strokeStyle = css('--panel-border') || '#c9c3b5';
    ctx.lineWidth = 1;
    ctx.strokeRect(bx, by, boxW, boxH);
    ctx.fillStyle = css('--ink') || '#1c1c1c';
    ctx.textAlign = 'center';
    ctx.textBaseline = 'top';
    lines.forEach((l, i) => ctx.fillText(l, w / 2, by + padY + i * lineH));
    ctx.restore();
    return by + boxH;
  }

  function drawEndpoint(ctx, proj, pt, p, color, label, L, w, h, labelDy) {
    const pitch = Number.isFinite(p.pitch) ? p.pitch : 0;
    const c = Math.cos(pitch);
    const tip = proj(p.x + L * c * Math.cos(p.th), p.y + L * c * Math.sin(p.th), p.z + L * Math.sin(pitch));
    const base = pt(p);
    const dx = tip[0] - base[0], dy = tip[1] - base[1];
    line(ctx, [base, tip], color, 2.5);
    if (Math.hypot(dx, dy) > 2) {
      const a = Math.atan2(dy, dx);
      line(ctx, [[tip[0] - 8 * Math.cos(a - 0.45), tip[1] - 8 * Math.sin(a - 0.45)], tip,
                 [tip[0] - 8 * Math.cos(a + 0.45), tip[1] - 8 * Math.sin(a + 0.45)]], color, 2.5);
    }
    ctx.fillStyle = color;
    ctx.beginPath();
    ctx.arc(base[0], base[1], 4, 0, 2 * Math.PI);
    ctx.fill();
    const dyAdj = labelDy !== null ? labelDy : (dx > 0 && dy > 2 ? -8 : 14);
    const lx = Math.max(6, Math.min(w - 42, base[0] + 8));
    const ly = Math.max(16, Math.min(h - 22, base[1] + dyAdj));
    ctx.fillText(label, lx, ly);
  }

  const DEFAULT_CAMERA = { az: -0.6, el: 0.55, zoom: 1 };

  // config: {solve(values) -> {items, message, endpoints?, emptyMessage?}, limits(values) -> [lo, hi]}
  // An item is {label, points, readout}; points are {x, y, z, th, pitch, s}.
  function run(config) {
    const view = $('canvas'), profile = $('profile'), select = $('solution');
    const inputs = Array.from(document.querySelectorAll('input[data-key]'));
    const initial = inputs.map(i => i.value);
    let cam = { ...DEFAULT_CAMERA }, items = [], values = {}, chosen = null, pending = false;
    let endpoints = null, emptyMessage = 'No feasible path for these inputs.';

    function read() {
      values = {};
      for (const i of inputs) {
        const v = i.type === 'checkbox' ? i.checked : parseFloat(i.value);
        values[i.dataset.key] = v;
        const out = $(i.id + '-val');
        if (out) out.textContent = v + (i.dataset.unit || '');
      }
    }

    function solve() {
      read();
      const result = config.solve(values);
      items = result.items || [];
      endpoints = result.endpoints || null;
      emptyMessage = result.emptyMessage || result.message || 'No feasible path for these inputs.';
      $('message').textContent = result.message || '';
      select.innerHTML = '';
      const bestTag = result.bestPrefix !== undefined ? result.bestPrefix : (config.bestPrefix !== undefined ? config.bestPrefix : 'shortest: ');
      items.forEach((it, i) => select.add(new Option((i ? '' : bestTag) + it.label, i)));
      const keep = items.findIndex(it => it.id === chosen);
      select.value = keep > 0 ? keep : 0;
      draw();
    }

    function draw() {
      const it = items[+select.value];
      $('readout').textContent = it ? it.readout.join('\n') : 'no feasible path found';
      draw3d(it);
      drawProfile(it);
      if (config.onSelect) config.onSelect(it, +select.value, items);
    }

    function draw3d(it) {
      const { ctx, w, h } = setup(view, 0.8);
      if (w <= 0 || h <= 0) return;
      const hasPath = !!(it && it.points && it.points.length);
      let all, ends;
      if (hasPath) {
        all = $('show-all').checked ? items.flatMap(q => q.points) : it.points;
        ends = [
          [it.points[0], css('--accent2'), 'start'],
          [it.points[it.points.length - 1], css('--ok'), 'goal']
        ];
      } else {
        ends = [];
        if (endpoints && endpoints.start) ends.push([endpoints.start, css('--accent2'), 'start']);
        if (endpoints && endpoints.goal) ends.push([endpoints.goal, css('--ok'), 'goal']);
        all = ends.map(e => e[0]);
      }

      if (!all.length) {
        drawBanner(ctx, w, emptyMessage, Math.max(12, h / 2 - 18));
        return;
      }

      const lo = {}, hi = {};
      for (const k of ['x', 'y', 'z']) {
        lo[k] = Math.min(...all.map(p => p[k]));
        hi[k] = Math.max(...all.map(p => p[k]));
      }
      const mid = { x: (lo.x + hi.x) / 2, y: (lo.y + hi.y) / 2, z: (lo.z + hi.z) / 2 };
      const span = Math.hypot(hi.x - lo.x, hi.y - lo.y, hi.z - lo.z);
      const size = hasPath ? Math.max(span, 1e-6) : Math.max(span, 1);
      const scale = cam.zoom * (hasPath ? 0.92 : 0.68) * Math.min(w, h / 0.8) / size;
      const ca = Math.cos(cam.az), sa = Math.sin(cam.az), ce = Math.cos(cam.el), se = Math.sin(cam.el);
      const cy = hasPath ? h / 2 : h / 2 + 14;
      // equal scale on all axes (no vertical exaggeration)
      const proj = (x, y, z) => {
        const u = x - mid.x, v = y - mid.y, t = z - mid.z;
        const xr = u * ca - v * sa, yr = u * sa + v * ca;
        return [w / 2 + scale * xr, cy - scale * (t * ce + yr * se)];
      };
      const pt = p => proj(p.x, p.y, p.z);

      // ground grid at the lowest altitude
      const raw = size / 8, mag = Math.pow(10, Math.floor(Math.log10(raw)));
      const d = mag * (raw / mag < 2 ? 2 : raw / mag < 5 ? 5 : 10);
      let gxLo = lo.x, gxHi = hi.x, gyLo = lo.y, gyHi = hi.y;
      if (!hasPath) {
        const padXY = Math.max(d, size * 0.3);
        if (gxHi - gxLo < padXY) { gxLo = mid.x - padXY; gxHi = mid.x + padXY; }
        if (gyHi - gyLo < padXY) { gyLo = mid.y - padXY; gyHi = mid.y + padXY; }
      }
      const x0 = Math.floor(gxLo / d) * d, x1 = Math.ceil(gxHi / d) * d;
      const y0 = Math.floor(gyLo / d) * d, y1 = Math.ceil(gyHi / d) * d;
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

      if (hasPath) {
        if ($('show-all').checked)
          for (const q of items) if (q !== it) line(ctx, q.points.map(pt), css('--panel-border'), 1.2);
        line(ctx, it.points.map(p => proj(p.x, p.y, lo.z)), css('--ink-faint'), 1, [4, 3]); // ground track
        const stride = Math.max(1, Math.floor(it.points.length / 24));
        for (let i = 0; i < it.points.length; i += stride) {
          const p = it.points[i];
          line(ctx, [pt(p), proj(p.x, p.y, lo.z)], css('--panel-border'), 1);
        }
        line(ctx, it.points.map(pt), css('--accent'), 3);
      } else {
        for (const [p] of ends) {
          if (Math.abs(p.z - lo.z) > 1e-9) {
            const g = proj(p.x, p.y, lo.z);
            line(ctx, [pt(p), g], css('--ink-faint'), 1, [3, 3]);
            ctx.fillStyle = css('--ink-faint');
            ctx.beginPath();
            ctx.arc(g[0], g[1], 2.5, 0, 2 * Math.PI);
            ctx.fill();
          }
        }
      }

      const arrowLen = (hasPath ? 0.07 : 0.13) * size;
      const bases = ends.map(([p]) => pt(p));
      const closeEnds = bases.length === 2 && Math.hypot(bases[0][0] - bases[1][0], bases[0][1] - bases[1][1]) < 36;
      ctx.font = '15px serif';
      ends.forEach(([p, color, label], idx) => {
        const dy = closeEnds ? (idx === 1 ? -10 : 20) : null;
        drawEndpoint(ctx, proj, pt, p, color, label, arrowLen, w, h, dy);
      });

      if (!hasPath) {
        drawBanner(ctx, w, emptyMessage, 10);
      }
    }

    function panel(ctx, box, pts, key, color, label, marks) {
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
      ctx.font = box.w < 360 ? '12px serif' : '15px serif';
      ctx.fillText(label, box.x + 4, box.y - 4);
      ctx.textAlign = 'right';
      ctx.fillText((hi - pad).toFixed(1), box.x - 4, Y(hi - pad) + 4);
      ctx.fillText((lo + pad).toFixed(1), box.x - 4, Y(lo + pad) + 4);
      ctx.fillText('horizontal distance ' + smax.toFixed(2), box.x + box.w, box.y + box.h + 13);
      ctx.textAlign = 'left';
    }

    function emptyPanel(ctx, box, label, marks, ends, key, note) {
      ctx.strokeStyle = css('--panel-border');
      ctx.lineWidth = 1;
      ctx.strokeRect(box.x, box.y, box.w, box.h);
      const vals = marks.filter(Number.isFinite);
      const endPts = [];
      if (ends && key) {
        for (const [p, color] of ends) {
          const v = key(p);
          if (Number.isFinite(v)) { vals.push(v); endPts.push([v, color]); }
        }
      }
      ctx.font = box.w < 360 ? '12px serif' : '15px serif';
      if (vals.length) {
        let lo = Math.min(...vals), hi = Math.max(...vals);
        if (hi - lo < 1e-9) { lo -= 1; hi += 1; }
        const pad = 0.1 * (hi - lo);
        lo -= pad; hi += pad;
        const Y = v => box.y + box.h * (1 - (v - lo) / (hi - lo));
        for (const m of marks) {
          if (Number.isFinite(m)) line(ctx, [[box.x, Y(m)], [box.x + box.w, Y(m)]], css('--ink-faint'), 1, [5, 4]);
        }
        endPts.forEach(([v, color], idx) => {
          const px = endPts.length === 1 ? box.x + box.w / 2 : (idx === 0 ? box.x + 8 : box.x + box.w - 8);
          ctx.fillStyle = color;
          ctx.beginPath();
          ctx.arc(px, Y(v), 3.5, 0, 2 * Math.PI);
          ctx.fill();
        });
        ctx.fillStyle = css('--ink-faint');
        ctx.textAlign = 'right';
        ctx.fillText((hi - pad).toFixed(1), box.x - 4, Y(hi - pad) + 4);
        ctx.fillText((lo + pad).toFixed(1), box.x - 4, Y(lo + pad) + 4);
        ctx.textAlign = 'left';
      }
      ctx.fillStyle = css('--ink-faint');
      ctx.fillText(label, box.x + 4, box.y - 4);
      if (note) {
        ctx.save();
        ctx.textAlign = 'center';
        ctx.textBaseline = 'middle';
        ctx.fillText(note, box.x + box.w / 2, box.y + box.h / 2);
        ctx.restore();
      }
    }

    function drawProfile(it) {
      const { ctx, w, h } = setup(profile, 0.55);
      if (w <= 0 || h <= 0) return;
      const x = 46, width = w - x - 8, height = h / 2 - 36;
      const deg = 180 / Math.PI;
      const pitchTitle = w < 420 ? 'pitch angle (deg), limits dashed' : 'pitch angle (deg), dashed lines at the limits';
      const pitchMarks = config.limits(values).map(v => v * deg);
      if (!it || !it.points || !it.points.length) {
        const ends = [];
        if (endpoints && endpoints.start) ends.push([endpoints.start, css('--accent2')]);
        if (endpoints && endpoints.goal) ends.push([endpoints.goal, css('--ok')]);
        emptyPanel(ctx, { x, y: 18, w: width, h: height }, 'altitude z', [], ends, p => p.z, 'No feasible path');
        emptyPanel(ctx, { x, y: h / 2 + 14, w: width, h: height }, pitchTitle, pitchMarks, ends,
                   p => Number.isFinite(p.pitch) ? p.pitch * deg : NaN, 'No feasible path');
        return;
      }
      panel(ctx, { x, y: 18, w: width, h: height }, it.points, p => p.z, css('--accent'), 'altitude z', []);
      panel(ctx, { x, y: h / 2 + 14, w: width, h: height }, it.points, p => p.pitch * deg,
            css('--accent2'), pitchTitle, pitchMarks);
    }

    // At most one solution per frame while a slider is moving.
    function schedule() {
      if (pending) return;
      pending = true;
      requestAnimationFrame(() => { pending = false; solve(); });
    }
    inputs.forEach(i => i.addEventListener('input', schedule));
    select.addEventListener('change', () => {
      const it = items[+select.value];
      chosen = it ? it.id : null;
      draw();
    });
    $('show-all').addEventListener('change', draw);
    $('reset-btn').addEventListener('click', () => {
      inputs.forEach((i, k) => { i.value = initial[k]; if (i.type === 'checkbox') i.checked = i.defaultChecked; });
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

    const syncCamHash = () => {
      if (!/[?&]embed\b/.test(location.search) && window.DubinsShare && typeof window.DubinsShare.buildHash === 'function') {
        try {
          const q = window.DubinsShare.buildHash();
          if (q) history.replaceState(null, '', '#' + q);
          else if (location.hash && location.hash.indexOf('=') !== -1) history.replaceState(null, '', location.pathname + location.search);
        } catch (err) {}
      }
    };

    (window.__dubinsA11yCameras = window.__dubinsA11yCameras || []).push({
      canvas: view,
      rotate: (dAz, dEl) => {
        cam.az += dAz;
        cam.el = Math.max(0, Math.min(Math.PI / 2, cam.el + dEl));
        draw();
        syncCamHash();
      },
      zoom: factor => {
        cam.zoom = Math.max(0.3, Math.min(5, cam.zoom * factor));
        draw();
        syncCamHash();
      },
    });
    if (window.DubinsA11y && window.DubinsA11y.flush) window.DubinsA11y.flush();

    (window.__dubinsShareProviders = window.__dubinsShareProviders || []).push({
      get: () => ({ cam: [cam.az, cam.el, cam.zoom] }),
      set: (p, params) => {
        const raw = params ? params.get('cam') : (p && p.cam);
        if (!raw) return;
        const parts = Array.isArray(raw) ? raw.map(Number) : String(raw).split(',').map(Number);
        if (parts.length === 3 && parts.every(Number.isFinite)) {
          cam.az = parts[0];
          cam.el = Math.max(0, Math.min(Math.PI / 2, parts[1]));
          cam.zoom = Math.max(0.3, Math.min(5, parts[2]));
          draw();
        }
      },
    });
    if (window.DubinsShare && window.DubinsShare.sync) window.DubinsShare.sync();
  }

  return { run };
})();
