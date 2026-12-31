// Bounded curvature and pitch angle page. Start position is the origin.
(function () {
  const rad = d => d * Math.PI / 180, deg = a => a * 180 / Math.PI;
  const $ = id => document.getElementById(id);
  const css = name => getComputedStyle(document.documentElement).getPropertyValue(name).trim();

  let lastClothoidPlot = null;

  function drawCurvaturePlot(ecPts, emptyNote) {
    const cv = $('curvature-plot');
    if (!cv || cv.hidden) return;
    const w = cv.getBoundingClientRect().width;
    const h = w * 0.30;
    if (w <= 0 || h <= 0) return;
    const dpr = window.devicePixelRatio || 1;
    cv.width = Math.round(w * dpr);
    cv.height = Math.round(h * dpr);
    const ctx = cv.getContext('2d');
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, w, h);

    const x = 46, y = 20, bw = w - x - 10, bh = h - 42;
    ctx.strokeStyle = css('--panel-border');
    ctx.lineWidth = 1;
    ctx.strokeRect(x, y, bw, bh);

    ctx.fillStyle = css('--ink-faint');
    ctx.font = w < 420 ? '12px serif' : '14px serif';
    ctx.fillText('curvature along the ECb3D path', x + 4, y - 5);

    if (!ecPts || !ecPts.length) {
      ctx.save();
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillText(emptyNote || 'No feasible path', x + bw / 2, y + bh / 2);
      ctx.restore();
      return;
    }

    const sMax = Math.max(ecPts[ecPts.length - 1].s3d, 1e-6);
    const kTop = Math.max(...ecPts.map(p => p.kappa), 1e-6) * 1.2;
    const X = s => x + (bw * s) / sMax;
    const Y = kv => y + bh * (1 - kv / kTop);

    // Continuous ECb3D curvature (orange)
    ctx.strokeStyle = css('--accent');
    ctx.lineWidth = 2.2;
    ctx.beginPath();
    ecPts.forEach((p, i) => {
      const px = X(p.s3d), py = Math.max(y, Math.min(y + bh, Y(p.kappa)));
      if (i) ctx.lineTo(px, py); else ctx.moveTo(px, py);
    });
    ctx.stroke();

    ctx.fillStyle = css('--ink-faint');
    ctx.textAlign = 'right';
    ctx.fillText((kTop / 1.2).toFixed(2), x - 4, Y(kTop / 1.2) + 4);
    ctx.fillText('0.0', x - 4, y + bh + 4);
    ctx.fillText('3D arc length ' + sMax.toFixed(2), x + bw, y + bh + 14);
    ctx.textAlign = 'left';
  }

  // Ensure programmatic 'change' events on checkboxes also trigger Dubins3DView's 'input' listener.
  const modeCb = $('clothoid-3d-mode');
  if (modeCb) {
    modeCb.addEventListener('change', () => {
      modeCb.dispatchEvent(new Event('input', { bubbles: true }));
    });
  }
  window.addEventListener('resize', () => {
    if (lastClothoidPlot && !$('curvature-plot').hidden) {
      drawCurvaturePlot(lastClothoidPlot.ecPts, lastClothoidPlot.note);
    }
  });

  Dubins3DView.run({
    limits: v => [rad(v.gmin), rad(v.gmax)],
    solve(v) {
      const gmin = rad(v.gmin), gmax = rad(v.gmax);
      const clamp = g => Math.max(gmin, Math.min(gmax, rad(g)));
      const p0 = { x: 0, y: 0, z: 0, th: rad(v.th0), pitch: clamp(v.g0) };
      const p1 = { x: v.x, y: v.y, z: v.z, th: rad(v.th1), pitch: clamp(v.g1) };

      const clothoidOn = !!v.clothoidMode;
      const ccCtrl = $('clothoid-controls');
      const curvCv = $('curvature-plot');
      if (ccCtrl) ccCtrl.hidden = !clothoidOn;
      if (curvCv) curvCv.hidden = !clothoidOn;

      // The maneuver of the paper starts and ends in level flight and leaves
      // the horizontal end position free.
      for (const id of ['x', 'y', 'g0', 'g1', 'r', 'gmin'].filter(id => $(id))) $(id).disabled = clothoidOn && !(id === 'gmin' && v.z < 0);
      if (clothoidOn) {
        $('optimize').disabled = true;
        $('multiplier').disabled = true;
        const wrap = a => Math.atan2(Math.sin(a), Math.cos(a));
        const psi = wrap(rad(v.th1 - v.th0));
        const cStart = { x: 0, y: 0, z: 0, th: rad(v.th0), pitch: 0 };
        const cGoal = { x: 0, y: 0, z: v.z, th: rad(v.th1), pitch: 0 };
        const c = Dubins3DCurvature.Clothoid3D.manoeuvre(rad(v.th0), psi, v.z, v.sigmaMax || 1.2, v.z < 0 ? -gmin : gmax);
        if (!c) {
          const note = 'Choose a heading change or an altitude change.';
          lastClothoidPlot = { ecPts: null, note };
          return {
            items: [],
            endpoints: { start: cStart, goal: cGoal },
            message: note,
            emptyMessage: note
          };
        }
        const pts = Dubins3DCurvature.Clothoid3D.sample(c, c.length / 800);
        const message = Math.abs(psi) / 2 > 1.36
          ? 'Each curve turns by more than 1.36 rad, outside the range in which the paper shows that the pitch and yaw angles are monotonic.'
          : '';
        const limit = v.z < 0 ? -gmin : gmax;
        const over = Math.max(c.maxPitch, -c.minPitch) - limit;
        const items = [{
          id: 'ecb3d',
          label: 'two ECb3D curves, length ' + c.length.toFixed(2),
          points: pts,
          readout: [
            'two ECb3D curves (Sec. V.C)',
            'length: ' + c.length.toFixed(3),
            'end position: (' + c.end.map(a => a.toFixed(2)).join(', ') + ')',
            'heading change: ' + deg(psi).toFixed(0) + ' deg',
            'pitch at the junction: ' + deg(c.pitchMid).toFixed(2) + ' deg',
            c.zMin === null ? 'level maneuver' : 'altitude change at the pitch limit: ' + c.zMin.toFixed(3)
              + (c.scale > 1 ? ' (lengths scaled by ' + c.scale.toFixed(3) + ')' : ''),
            'peak curvature: ' + c.maxCurv.toFixed(4),
            'peak sharpness |mu|, |rho|: ' + c.maxMu.toFixed(3) + ', ' + c.maxRho.toFixed(3),
            'pitch range: ' + deg(c.minPitch).toFixed(1) + ' to ' + deg(c.maxPitch).toFixed(1) + ' deg',
          ],
        }];
        lastClothoidPlot = { ecPts: pts, note: '' };
        return {
          items,
          endpoints: { start: cStart, goal: cGoal },
          message: message + (over > 1e-4 ? ' The pitch angle exceeds the limit by ' + deg(over).toFixed(2) + ' deg between the ends of a curve.' : ''),
          bestPrefix: '',
        };
      }

      // Default unchecked 3D Dubins path (bit-for-bit identical to original)
      $('optimize').disabled = false;
      $('multiplier').disabled = v.optimize;
      lastClothoidPlot = null;
      let found, message = '', emptyMessage = '';
      if (v.optimize) {
        found = Dubins3DCurvature.candidates(p0, p1, v.r, gmin, gmax);
      } else {
        const m = v.multiplier;
        found = ['LSL', 'RSR', 'LSR', 'RSL', 'RLR', 'LRL', 'LLL']
          .map(w => Dubins3DCurvature.build(p0, p1, v.r, gmin, gmax, m, w))
          .filter(c => c).sort((a, b) => a.length - b.length);
        if (!found.length) {
          emptyMessage = 'No path satisfies the pitch limits at this radius multiplier.';
          message = emptyMessage;
        }
      }
      if (!found.length && !emptyMessage) emptyMessage = 'No feasible path for these inputs.';
      if (p0.pitch !== rad(v.g0) || p1.pitch !== rad(v.g1))
        message += ' A start or goal pitch angle was clipped to the limits.';
      const items = found.map(c => ({
        id: c.word,
        label: c.word + ' horizontal, ' + c.vword + ' vertical, length ' + c.length.toFixed(2),
        points: Dubins3DCurvature.sample(p0, c, Math.max(v.r / 20, c.length / 1500)),
        readout: [
          'horizontal word: ' + c.word,
          'vertical word: ' + c.vword,
          'length: ' + c.length.toFixed(3),
          'radius multiplier \\(m\\): ' + c.m.toFixed(4),
          'horizontal radius: ' + c.rh.toFixed(3),
          'vertical radius: ' + (Number.isFinite(c.rv) ? c.rv.toFixed(3) : 'inf'),
          'pitch limits: ' + deg(gmin).toFixed(0) + ' to ' + deg(gmax).toFixed(0) + ' deg'
        ]
      }));
      return { items, endpoints: { start: p0, goal: p1 }, message: message.trim(), emptyMessage };
    },
    onSelect(it) {
      const curvCv = $('curvature-plot');
      if (curvCv && !curvCv.hidden) {
        drawCurvaturePlot(it ? it.points : null, lastClothoidPlot && lastClothoidPlot.note);
      }
    }
  });
})();
