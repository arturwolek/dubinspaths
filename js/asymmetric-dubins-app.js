// Visualizer for paths with different left and right turning radii, plus
// optional one-sided (unidirectional) turning mode (Choi, 2014).

(function () {
  const $ = (id) => document.getElementById(id);
  const GRAY = '#555555';
  const TEAL = '#134f5c';
  const isOneSided = () => !!($('one-sided-mode') && $('one-sided-mode').checked);
  const getDir = () => ($('one-sided-dir') ? $('one-sided-dir').value : 'left');
  const getBound = () => ($('one-sided-bound') ? $('one-sided-bound').value : 'strict');

  let dubins = null;
  let dubinsRadius = 1;

  function syncModeUi() {
    const on = isOneSided();
    const dir = getDir();
    const strict = getBound() === 'strict';
    if ($('one-sided-controls')) $('one-sided-controls').hidden = !on;
    if ($('max-ratio-wrap')) $('max-ratio-wrap').hidden = !strict;
    if ($('ratio-row')) $('ratio-row').hidden = !on;

    const rLInput = $('radius'), rRInput = $('radius-r');
    const rLCtrl = rLInput && rLInput.closest('.control');
    const rRCtrl = rRInput && rRInput.closest('.control');
    if (rLInput && rRInput) {
      const disableL = on && dir === 'right';
      const disableR = on && dir === 'left';
      rLInput.disabled = disableL;
      rRInput.disabled = disableR;
      if (rLCtrl) rLCtrl.style.opacity = disableL ? '0.45' : '';
      if (rRCtrl) rRCtrl.style.opacity = disableR ? '0.45' : '';
    }

    if ($('dubins-lbl-l') && $('dubins-lbl-r')) {
      const useR = on && dir === 'right';
      $('dubins-lbl-l').hidden = useR;
      $('dubins-lbl-r').hidden = !useR;
    }
  }

  function formatStrictDesc(sel) {
    const u = sel.uni;
    const head = 'r_min ' + u.rMin.toFixed(2) + ', r_max ' + u.rMax.toFixed(2)
      + (u.m > 0 ? ', dphi ' + u.dphi.toFixed(2) + ' rad' : '');
    if (sel.seg.length <= 5) {
      return head + '; segments: ' + sel.seg.map((v) => v.toFixed(2)).join(', ');
    }
    const first = sel.seg[0].toFixed(2);
    const midA = sel.seg[1].toFixed(2), midB = sel.seg[2].toFixed(2);
    const last = sel.seg[sel.seg.length - 1].toFixed(2);
    const midLen = sel.seg.length - 2;
    const pairs = Math.floor(midLen / 2);
    const oddTail = (midLen % 2 === 1) ? ', ' + midA : '';
    return head + '; ' + sel.seg.length + ' arcs (' + first + ', [' + midA + ', ' + midB + ']x' + pairs + oddTail + ', ' + last + ')';
  }

  PlanarViz.create({
    start: { x: -2, y: -1, th: 0 },
    goal: { x: 2, y: 1, th: 0 },
    r: 1,
    unit: 'units',
    solve(state) {
      syncModeUi();
      if (!isOneSided()) {
        dubinsRadius = state.r;
        dubins = DubinsCore.shortestPath(state.start, state.goal, dubinsRadius);
        return AsymmetricDubins.candidates(state.start, state.goal, state.r, state.rR).map((c) => ({
          word: c.word, cost: c.length, seg: c.seg,
          points: AsymmetricDubins.sample(state.start, c.word, c.seg, state.r, state.rR),
        }));
      }

      const dir = getDir();
      const strict = getBound() === 'strict';
      const rMin = dir === 'right' ? state.rR : state.r;
      const ratio = state.rRatio || 4;
      const rMax = strict ? rMin * ratio : Infinity;
      dubinsRadius = rMin;
      dubins = DubinsCore.shortestPath(state.start, state.goal, dubinsRadius);

      return AsymmetricDubins.solveUnidirectional(state.start, state.goal, { dir, rMin, rMax }).map((c) => ({
        word: c.word, cost: c.length, seg: c.seg, uni: c,
        points: AsymmetricDubins.sampleSegs(state.start, c.segs),
      }));
    },
    describe(sel) {
      if (sel.uni && Number.isFinite(sel.uni.rMax)) return formatStrictDesc(sel);
      return 'segments: ' + sel.seg.map((v) => v.toFixed(2)).join(', ');
    },
    overlay(api, state, sel) {
      if (isOneSided() && sel && sel.uni && sel.uni.switchLine) {
        const sl = sel.uni.switchLine;
        const ext = 18;
        const a = api.toScreen(sl.x - ext * sl.dx, sl.y - ext * sl.dy);
        const b = api.toScreen(sl.x + ext * sl.dx, sl.y + ext * sl.dy);
        api.ctx.save();
        api.ctx.strokeStyle = TEAL;
        api.ctx.globalAlpha = 0.55;
        api.ctx.lineWidth = 1.3;
        api.ctx.setLineDash([5, 5]);
        api.ctx.beginPath();
        api.ctx.moveTo(a.x, a.y);
        api.ctx.lineTo(b.x, b.y);
        api.ctx.stroke();
        api.ctx.setLineDash([]);
        api.ctx.fillStyle = TEAL;
        api.ctx.globalAlpha = 0.85;
        for (const pt of sl.points) {
          const sp = api.toScreen(pt.x, pt.y);
          api.ctx.beginPath();
          api.ctx.arc(sp.x, sp.y, 3, 0, 2 * Math.PI);
          api.ctx.fill();
        }
        api.ctx.restore();
      }
      if (!$('show-dubins').checked || !dubins) return;
      // The rev flag draws a dashed line.
      const pts = DubinsCore.samplePath(state.start, dubins.word, dubins.tpq, dubinsRadius, 0.05)
        .map((p) => ({ ...p, rev: true }));
      api.line(pts, GRAY, 1.8, 1);
    },
    after(state, sel) {
      syncModeUi();
      $('dubins-out').textContent = dubins ? dubins.word + ', ' + dubins.length.toFixed(3) : '--';
      if ($('ratio-out')) {
        if (isOneSided() && sel && dubins && dubins.length > 1e-9) {
          const ratio = sel.cost / dubins.length;
          const diff = Math.max(0, sel.cost - dubins.length);
          $('ratio-out').textContent = ratio.toFixed(3) + 'x (+' + diff.toFixed(3) + ')';
        } else {
          $('ratio-out').textContent = '--';
        }
      }
    },
  });
})();
