// Shared canvas interface for the planar planner pages: draggable start and
// goal poses, a list of candidate paths, and an optional uniform wind.
const PlanarViz = (() => {
  const HALF = 6;
  const COLORS = ['#0b5394', '#38761d', '#741b47', '#7f6000', '#134f5c', '#674ea7', '#783f04', '#555555'];

  // opts: start, goal, r, unit, solve(state) -> [{word, cost, points}],
  //       describe(selected, state, all) -> text, overlay(api, state, selected),
  //       after(state, selected, all)
  function create(opts) {
    const $ = (id) => document.getElementById(id);
    const canvas = $('canvas'), ctx = canvas.getContext('2d');
    const init = () => ({ start: { ...opts.start }, goal: { ...opts.goal }, r: opts.r });
    const state = init();
    let picked = null, sols = [];
    const width = () => canvas.getBoundingClientRect().width;
    const k = () => width() / (2 * HALF);
    const toScreen = (x, y) => ({ x: width() / 2 + x * k(), y: width() / 2 - y * k() });

    function line(pts, color, lw, alpha, dots) {
      ctx.strokeStyle = color; ctx.lineWidth = lw; ctx.globalAlpha = alpha; ctx.lineCap = 'round';
      for (let i = 1; i < pts.length; i++) {
        // Reverse motion is drawn dashed.
        const rev = !!pts[i].rev;
        ctx.setLineDash(dots || (rev ? [6, 5] : []));  // dots mark a longer path
        ctx.beginPath();
        let p = toScreen(pts[i - 1].x, pts[i - 1].y);
        ctx.moveTo(p.x, p.y);
        for (; i < pts.length && !!pts[i].rev === rev; i++) { p = toScreen(pts[i].x, pts[i].y); ctx.lineTo(p.x, p.y); }
        i--;
        ctx.stroke();
      }
      ctx.setLineDash([]); ctx.globalAlpha = 1;
    }

    function grid() {
      ctx.clearRect(0, 0, width(), width());
      for (let g = -HALF; g <= HALF; g++) {
        line([{ x: g, y: -HALF }, { x: g, y: HALF }], g ? '#dddddd' : '#888888', 1, 1);
        line([{ x: -HALF, y: g }, { x: HALF, y: g }], g ? '#dddddd' : '#888888', 1, 1);
      }
    }

    function field() {
      const w = state.wind;
      if (!w || !$('show-field') || !$('show-field').checked) return;
      const W = Math.hypot(w.x, w.y);
      if (!W) return;
      const L = (0.25 + 0.7 * W) * k(), ang = Math.atan2(-w.y, w.x);
      ctx.strokeStyle = '#3f8f8d'; ctx.globalAlpha = 0.4; ctx.lineWidth = 1.5;
      for (let x = -5.5; x <= 5.5; x++) for (let y = -5.5; y <= 5.5; y++) {
        const p = toScreen(x, y);
        ctx.save(); ctx.translate(p.x, p.y); ctx.rotate(ang);
        ctx.beginPath();
        ctx.moveTo(-L / 2, 0); ctx.lineTo(L / 2, 0);
        ctx.moveTo(L / 2 - 5, -3.5); ctx.lineTo(L / 2, 0); ctx.lineTo(L / 2 - 5, 3.5);
        ctx.stroke(); ctx.restore();
      }
      ctx.globalAlpha = 1;
    }

    const isFreeGoal = () => (typeof opts.freeGoalHeading === 'function' ? !!opts.freeGoalHeading(state) : !!opts.freeGoalHeading);

    function car(cfg, color, label, showHandle = true) {
      const p = toScreen(cfg.x, cfg.y), len = 0.6 * k(), h = 0.95 * k();
      ctx.save(); ctx.translate(p.x, p.y); ctx.rotate(-cfg.th);
      ctx.fillStyle = color; ctx.beginPath();
      ctx.moveTo(len, 0); ctx.lineTo(-len * 0.6, len * 0.42); ctx.lineTo(-len * 0.3, 0); ctx.lineTo(-len * 0.6, -len * 0.42);
      ctx.fill(); ctx.restore();
      if (showHandle) {
        ctx.fillStyle = color; ctx.globalAlpha = 0.55; ctx.beginPath();
        ctx.arc(p.x + h * Math.cos(cfg.th), p.y - h * Math.sin(cfg.th), 6, 0, 2 * Math.PI); ctx.fill();
        ctx.globalAlpha = 1;
      } else {
        ctx.fillStyle = '#faf8f2'; ctx.strokeStyle = color; ctx.lineWidth = 2; ctx.beginPath();
        ctx.arc(p.x, p.y, 4, 0, 2 * Math.PI); ctx.fill(); ctx.stroke();
      }
      ctx.fillStyle = '#1c1c1c'; ctx.font = '600 15px serif'; ctx.fillText(label, p.x + 10, p.y - 10);
    }

    // A candidate is identified by its word and its rank among equal words.
    const key = (s) => s.word + '#' + sols.filter((q) => q.word === s.word).indexOf(s);
    const selected = () => sols.find((s) => key(s) === picked) || sols[0];

    function render() {
      grid(); field();
      const sel = selected();
      if ($('show-all') && $('show-all').checked) {
        sols.forEach((s, i) => { if (s !== sel) line(s.points, COLORS[i % COLORS.length], 1.4, 0.55, [3, 5]); });
      }
      if (opts.overlay) opts.overlay({ line, toScreen, ctx }, state, sel);
      if (sel) line(sel.points, '#a4450f', 3, 1, sel.cost > sols[0].cost + 1e-6 ? [3, 5] : null);
      const freeGoal = isFreeGoal();
      const goalCfg = freeGoal && sel && sel.heading !== undefined ? { x: state.goal.x, y: state.goal.y, th: sel.heading } : state.goal;
      car(state.start, '#0b5394', 'start'); car(goalCfg, '#a4450f', 'goal', !freeGoal);

      $('word-out').textContent = sel ? sel.word || '(zero length)' : '--';
      $('len-out').textContent = sel ? sel.cost.toFixed(3) + ' ' + opts.unit : '--';
      if ($('seg-out')) $('seg-out').textContent = sel && opts.describe ? opts.describe(sel, state, sols) : '';
      if (opts.after) opts.after(state, sel, sols);
    }

    function list() {
      const box = $('cand-list');
      if (!box) return;
      const sel = selected();
      box.textContent = '';
      sols.forEach((s, i) => {
        const b = document.createElement('button');
        b.type = 'button'; b.className = 'btn secondary';
        b.style.cssText = 'display:flex;justify-content:space-between;gap:8px;width:100%;padding:2px 8px;font-family:var(--font-mono);font-size:0.75rem;'
          + (s === sel ? 'border-color:#a4450f;color:#a4450f;' : '');
        const name = document.createElement('span'), mark = document.createElement('span'), cost = document.createElement('span');
        mark.textContent = '\u25A0 ';
        mark.style.color = s === sel ? '#a4450f' : COLORS[i % COLORS.length];
        name.append(mark, s.word || '(zero length)');
        cost.textContent = s.cost.toFixed(3);
        b.append(name, cost);
        b.addEventListener('click', () => { picked = key(s); list(); render(); });
        box.appendChild(b);
      });
    }

    function update() { sols = opts.solve(state); list(); render(); }

    function resize() {
      const dpr = window.devicePixelRatio || 1, w = width();
      canvas.width = canvas.height = w * dpr;
      ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
      render();
    }

    let drag = null;
    function pointer(e) {
      const rect = canvas.getBoundingClientRect(), t = e.touches ? e.touches[0] : e;
      return { x: t.clientX - rect.left, y: t.clientY - rect.top };
    }
    function down(e) {
      const pt = pointer(e);
      for (const [mode, reach] of [['rotate', 12], ['move', 0.7 * k()]]) {
        for (const which of ['start', 'goal']) {
          if (mode === 'rotate' && which === 'goal' && isFreeGoal()) continue;
          const c = state[which], p = toScreen(c.x, c.y), h = mode === 'rotate' ? 0.95 * k() : 0;
          if (Math.hypot(pt.x - p.x - h * Math.cos(c.th), pt.y - p.y + h * Math.sin(c.th)) < reach) {
            drag = { which, mode }; picked = null; e.preventDefault(); return;
          }
        }
      }
    }
    function move(e) {
      if (!drag) return;
      e.preventDefault();
      const pt = pointer(e), c = state[drag.which];
      const x = (pt.x - width() / 2) / k(), y = (width() / 2 - pt.y) / k();
      if (drag.mode === 'move') { c.x = Math.max(-HALF, Math.min(HALF, x)); c.y = Math.max(-HALF, Math.min(HALF, y)); }
      else c.th = Math.atan2(y - c.y, x - c.x);
      update();
    }
    canvas.addEventListener('mousedown', down);
    window.addEventListener('mousemove', move);
    window.addEventListener('mouseup', () => { drag = null; });
    canvas.addEventListener('touchstart', down, { passive: false });
    window.addEventListener('touchmove', move, { passive: false });
    window.addEventListener('touchend', () => { drag = null; });
    window.addEventListener('resize', resize);

    // Each <input type="range" data-key="..."> writes state[key].
    const sliders = [...document.querySelectorAll('input[data-key]')];
    function readSliders() {
      sliders.forEach((s) => {
        state[s.dataset.key] = parseFloat(s.value);
        $(s.id + '-val').textContent = parseFloat(s.step) >= 1 ? s.value + ' deg' : parseFloat(s.value).toFixed(2);
      });
      if (state.windSpeed !== undefined) {
        const a = (state.windDir || 0) * Math.PI / 180;
        state.wind = { x: state.windSpeed * Math.cos(a), y: state.windSpeed * Math.sin(a) };
      }
    }
    sliders.forEach((s) => s.addEventListener('input', () => { readSliders(); update(); }));
    document.querySelectorAll('.controls input[type=checkbox], .controls select').forEach((c) => c.addEventListener('change', () => { picked = null; update(); }));
    $('reset-btn').addEventListener('click', () => {
      sliders.forEach((s) => { s.value = s.defaultValue; });
      Object.assign(state, init()); picked = null; readSliders(); update();
    });

    readSliders();
    sols = opts.solve(state); list(); resize();

    (window.__dubinsShareProviders = window.__dubinsShareProviders || []).push({
      get: () => {
        const out = {
          start: [state.start.x, state.start.y, state.start.th],
          goal: [state.goal.x, state.goal.y, state.goal.th],
        };
        if (picked) out.pick = picked;
        return out;
      },
      set: (p) => {
        let changed = false;
        if (p.start && p.start.length === 3) {
          state.start.x = Math.max(-HALF, Math.min(HALF, p.start[0]));
          state.start.y = Math.max(-HALF, Math.min(HALF, p.start[1]));
          state.start.th = p.start[2];
          changed = true;
        }
        if (p.goal && p.goal.length === 3) {
          state.goal.x = Math.max(-HALF, Math.min(HALF, p.goal[0]));
          state.goal.y = Math.max(-HALF, Math.min(HALF, p.goal[1]));
          state.goal.th = p.goal[2];
          changed = true;
        }
        if (typeof p.pick === 'string') { picked = p.pick; changed = true; }
        if (changed) update();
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
          canRotate: true,
          move: (dx, dy) => {
            state.start.x = Math.max(-HALF, Math.min(HALF, state.start.x + dx));
            state.start.y = Math.max(-HALF, Math.min(HALF, state.start.y + dy));
            picked = null; update();
          },
          rotate: (dth) => { state.start.th += dth; picked = null; update(); },
        },
        {
          id: 'goal', label: 'Goal pose', step: 0.25, rotStep: Math.PI / 18,
          screen: () => toScreen(state.goal.x, state.goal.y),
          pos: () => state.goal,
          canRotate: () => !isFreeGoal(),
          move: (dx, dy) => {
            state.goal.x = Math.max(-HALF, Math.min(HALF, state.goal.x + dx));
            state.goal.y = Math.max(-HALF, Math.min(HALF, state.goal.y + dy));
            picked = null; update();
          },
          rotate: (dth) => { if (!isFreeGoal()) { state.goal.th += dth; picked = null; update(); } },
        },
      ],
    });
    if (window.DubinsA11y && window.DubinsA11y.flush) window.DubinsA11y.flush();

    (window.__dubinsCsvProviders = window.__dubinsCsvProviders || []).push(() => {
      const sel = selected();
      if (!sel || !sel.points || !sel.points.length) return null;
      return {
        points: sel.points,
        params: {
          word: sel.word || '',
          cost: sel.cost.toFixed(6),
          start: [state.start.x, state.start.y, state.start.th].map((v) => v.toFixed(4)).join(';'),
          goal: [state.goal.x, state.goal.y, state.goal.th].map((v) => v.toFixed(4)).join(';'),
          r: state.r,
        },
      };
    });
    if (window.DubinsExport && window.DubinsExport.syncCsv) window.DubinsExport.syncCsv();
  }
  return { create };
})();
