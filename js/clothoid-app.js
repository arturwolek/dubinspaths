// Visualizer for continuous-curvature paths, with the curvature plot.

(function () {
  const $ = (id) => document.getElementById(id);
  const chart = $('chart'), cc = chart.getContext('2d');
  const GRAY = '#555555', GREEN = '#2e6b30', ORANGE = '#a4450f', TEAL = '#134f5c', RED = '#b22222';
  const isTdv = () => !!($('tdv-mode') && $('tdv-mode').checked);
  const isFpl = () => !!($('fpl-mode') && $('fpl-mode').checked);

  // Keep TDV and 4PL modes mutually exclusive before PlanarViz updates.
  if ($('tdv-mode') && $('fpl-mode')) {
    $('tdv-mode').addEventListener('change', () => { if ($('tdv-mode').checked) $('fpl-mode').checked = false; });
    $('fpl-mode').addEventListener('change', () => { if ($('fpl-mode').checked) $('tdv-mode').checked = false; });
  }

  let dubins = null, fit = null;

  function kinds(segments) {
    return segments.filter((s) => s.len > 1e-9)
      .map((s) => (s.c ? 'clothoid ' : s.k ? 'arc ' : 'line ') + s.len.toFixed(2)).join(', ');
  }

  function syncModeUi() {
    const tdv = isTdv();
    const fpl = isFpl();
    if ($('tdv-controls')) $('tdv-controls').hidden = !tdv;
    if ($('fpl-controls')) $('fpl-controls').hidden = !fpl;
    const sharpCtrl = $('sharp') && $('sharp').closest('.control');
    if (sharpCtrl) sharpCtrl.hidden = tdv || fpl;
  }

  // Curvature of the Dubins path as (arc length, curvature) points.
  function dubinsProfile(path, r) {
    const pts = [];
    let s = 0;
    path.word.split('').forEach((letter, i) => {
      const k = letter === 'L' ? 1 / r : letter === 'R' ? -1 / r : 0;
      pts.push({ s, k });
      s += path.tpq[i] * r;
      pts.push({ s, k });
    });
    return pts;
  }

  function plot(state, selected) {
    const w = chart.clientWidth, h = chart.clientHeight, dpr = window.devicePixelRatio || 1;
    chart.width = w * dpr; chart.height = h * dpr;
    cc.setTransform(dpr, 0, 0, dpr, 0, 0);
    cc.clearRect(0, 0, w, h);
    const kmax = 1 / state.r, lim = 2 * kmax;
    const curves = [];
    if ($('show-dubins').checked && dubins) curves.push({ pts: dubinsProfile(dubins, state.r), color: GRAY, dash: [6, 5], lw: 1.5 });
    if ($('show-g1').checked && fit) curves.push({ pts: Clothoid.sample(state.start, fit.segments), color: GREEN, dash: [], lw: 1.5 });
    if (selected) curves.push({ pts: selected.points, color: ORANGE, dash: [], lw: 2.5 });
    const S = Math.max(1e-6, ...curves.map((c) => c.pts[c.pts.length - 1].s));
    const x = (s) => 44 + (w - 54) * s / S;
    const y = (k) => h / 2 - 2 - (h / 2 - 20) * Math.max(-lim, Math.min(lim, k)) / lim;

    cc.font = '12px serif'; cc.fillStyle = '#1c1c1c'; cc.lineWidth = 1;
    const guides = [[0, '0', '#cccccc', []], [kmax, kmax.toFixed(2), '#888888', [2, 3]], [-kmax, (-kmax).toFixed(2), '#888888', [2, 3]]];
    if (isTdv() && state.tdvRatio > 1) {
      const kmin = 1 / (state.r * state.tdvRatio);
      const sep = Math.abs(y(kmin) - y(0)) > 14 && Math.abs(y(kmin) - y(kmax)) > 14;
      guides.push([kmin, sep ? kmin.toFixed(2) : '', TEAL, [2, 4]]);
      guides.push([-kmin, sep ? (-kmin).toFixed(2) : '', TEAL, [2, 4]]);
    }
    guides.forEach(([k, label, col, dash]) => {
      cc.strokeStyle = col;
      cc.setLineDash(dash);
      cc.beginPath(); cc.moveTo(x(0), y(k)); cc.lineTo(x(S), y(k)); cc.stroke();
      if (label) cc.fillText(label, 6, y(k) + 4);
    });
    curves.forEach((c) => {
      cc.strokeStyle = c.color; cc.lineWidth = c.lw; cc.setLineDash(c.dash);
      cc.beginPath();
      c.pts.forEach((p, i) => (i ? cc.lineTo(x(p.s), y(p.k)) : cc.moveTo(x(p.s), y(p.k))));
      cc.stroke();
    });
    cc.setLineDash([]);
    cc.fillText('curvature', 6, 13);
    cc.fillText('arc length (0 to ' + S.toFixed(2) + ')', x(S) - 120, h - 5);
  }

  PlanarViz.create({
    start: { x: -3, y: -1.5, th: 0.3 },
    goal: { x: 3, y: 2, th: 2.356 },
    r: 1,
    unit: 'units',
    solve(state) {
      syncModeUi();
      const kmax = 1 / state.r;
      dubins = DubinsCore.shortestPath(state.start, state.goal, state.r);
      fit = Clothoid.g1(state.start, state.goal);
      if (isTdv()) {
        const rMax = state.r * state.tdvRatio;
        return Clothoid.tdvCandidates(state.start, state.goal, state.r, rMax, state.tdvRate).map((c) => ({
          word: c.word, cost: c.length, segments: c.segments, tdv: c,
          points: Clothoid.sampleTdv(state.start, c.segments),
        }));
      }
      if (isFpl()) {
        return Clothoid.fplCandidates(state.start, state.goal, kmax, state.fplB, state.fplCorridor).map((c) => ({
          word: c.word, cost: c.length, segments: c.segments, fpl: c,
          points: c.points,
        }));
      }
      return Clothoid.candidates(state.start, state.goal, kmax, state.smax).map((c) => ({
        word: c.word, cost: c.length, segments: c.segments,
        points: Clothoid.sample(state.start, c.segments),
      }));
    },
    describe(sel) {
      if (sel.tdv) {
        const t = sel.tdv;
        const ref = t.refCircle ? ', ref radius ' + t.refCircle.r.toFixed(2) : '';
        return 'sequences ' + t.n + ', r_m ' + t.r2.toFixed(2) + ', r_M ' + t.r1.toFixed(2) + ref;
      }
      if (sel.fpl) {
        const f = sel.fpl;
        const cf = f.confinement;
        const status = cf.confined
          ? 'corridor confined (clearance ' + cf.clearance.toFixed(2) + ')'
          : 'exceeds corridor by ' + (-cf.clearance).toFixed(2);
        const regTag = cf.regionConfined ? ', regions inside' : '';
        return f.segments.length + (f.segments.length === 1 ? ' segment' : ' segments')
          + ', max |k| ' + f.kmax.toFixed(3) + ', ' + status + regTag;
      }
      return kinds(sel.segments);
    },
    overlay(api, state, sel) {
      if (isTdv() && sel && sel.tdv && sel.tdv.refCircle) {
        const rc = sel.tdv.refCircle;
        const o = api.toScreen(rc.x, rc.y);
        const scale = api.toScreen(1, 0).x - api.toScreen(0, 0).x;
        const pxR = rc.r * scale;
        if (pxR > 1 && pxR < 1e5) {
          api.ctx.save();
          api.ctx.strokeStyle = TEAL;
          api.ctx.globalAlpha = 0.45;
          api.ctx.lineWidth = 1.4;
          api.ctx.setLineDash([5, 5]);
          api.ctx.beginPath();
          api.ctx.arc(o.x, o.y, pxR, 0, 2 * Math.PI);
          api.ctx.stroke();
          api.ctx.restore();
        }
      }
      if (isFpl()) {
        const p0 = state.start, p1 = state.goal;
        const dx = p1.x - p0.x, dy = p1.y - p0.y, d = Math.hypot(dx, dy);
        const tx = d > 1e-9 ? dx / d : Math.cos(p0.th);
        const ty = d > 1e-9 ? dy / d : Math.sin(p0.th);
        const nx = -ty, ny = tx;
        const w = state.fplCorridor || 3.2;
        const ext = 14;
        const confined = !!(sel && sel.fpl && sel.fpl.confinement.confined);
        const wallCol = confined ? TEAL : RED;
        const a1 = api.toScreen(p0.x - ext * tx + w * nx, p0.y - ext * ty + w * ny);
        const b1 = api.toScreen(p1.x + ext * tx + w * nx, p1.y + ext * ty + w * ny);
        const a2 = api.toScreen(p0.x - ext * tx - w * nx, p0.y - ext * ty - w * ny);
        const b2 = api.toScreen(p1.x + ext * tx - w * nx, p1.y + ext * ty - w * ny);
        api.ctx.save();
        api.ctx.fillStyle = confined ? 'rgba(19, 79, 92, 0.06)' : 'rgba(178, 34, 34, 0.06)';
        api.ctx.beginPath();
        api.ctx.moveTo(a1.x, a1.y); api.ctx.lineTo(b1.x, b1.y);
        api.ctx.lineTo(b2.x, b2.y); api.ctx.lineTo(a2.x, a2.y);
        api.ctx.closePath();
        api.ctx.fill();
        api.ctx.strokeStyle = wallCol;
        api.ctx.globalAlpha = 0.55;
        api.ctx.lineWidth = 1.4;
        api.ctx.setLineDash([6, 5]);
        api.ctx.beginPath();
        api.ctx.moveTo(a1.x, a1.y); api.ctx.lineTo(b1.x, b1.y);
        api.ctx.moveTo(a2.x, a2.y); api.ctx.lineTo(b2.x, b2.y);
        api.ctx.stroke();
        api.ctx.setLineDash([]);
        // Draw Proposition 1 / Corollary 1 confinement regions (R_cs / R_hs).
        if (sel && sel.fpl && sel.fpl.regions) {
          api.ctx.fillStyle = 'rgba(19, 79, 92, 0.10)';
          api.ctx.strokeStyle = TEAL;
          api.ctx.globalAlpha = 0.55;
          api.ctx.lineWidth = 1.1;
          for (const reg of sel.fpl.regions) {
            api.ctx.beginPath();
            reg.poly.forEach((pt, idx) => {
              const sp = api.toScreen(pt.x, pt.y);
              if (idx) api.ctx.lineTo(sp.x, sp.y); else api.ctx.moveTo(sp.x, sp.y);
            });
            api.ctx.closePath();
            api.ctx.fill();
            api.ctx.stroke();
          }
        }
        api.ctx.restore();
      }
      if ($('show-g1').checked && fit) api.line(Clothoid.sample(state.start, fit.segments), GREEN, 1.8, 1);
      if ($('show-dubins').checked && dubins) {
        // The rev flag draws a dashed line.
        const pts = DubinsCore.samplePath(state.start, dubins.word, dubins.tpq, state.r, 0.05)
          .map((p) => ({ ...p, rev: true }));
        api.line(pts, GRAY, 1.8, 1);
      }
    },
    after(state, selected) {
      if (isTdv() && !selected) {
        $('seg-out').textContent = 'no feasible TDV candidate (increase transition rate)';
      } else if (isFpl() && !selected) {
        $('seg-out').textContent = 'no feasible 4PL candidate under this curvature bound';
      }
      $('dubins-out').textContent = dubins ? dubins.word + ', ' + dubins.length.toFixed(3) : '--';
      $('g1-out').textContent = fit
        ? fit.length.toFixed(3) + ' (peak curvature ' + Math.max(Math.abs(fit.segments[0].k),
          Math.abs(fit.segments[0].k + fit.segments[0].c * fit.length)).toFixed(2) + ')'
        : 'not found';
      plot(state, selected);
    },
  });
})();
