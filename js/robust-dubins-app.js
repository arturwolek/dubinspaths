// Page interface for the feasible (inflated radius) Dubins planner.
(function () {
  const chart = document.getElementById('chart');
  const shown = (id) => document.getElementById(id).checked;
  const nominal = (s) => RobustDubins.candidates(s.start, s.goal, s.r)[0];

  // Required turn rate divided by the limit, against distance along the path.
  function drawChart(s, sel) {
    const w = chart.getBoundingClientRect().width, h = 200, dpr = window.devicePixelRatio || 1;
    chart.width = w * dpr; chart.height = h * dpr;
    const ctx = chart.getContext('2d');
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    if (!sel) return;
    const R = RobustDubins.radius(s.r, s.windSpeed);
    const inflated = RobustDubins.candidates(s.start, s.goal, R).find((c) => c.word === sel.word);
    const series = [[RobustDubins.turnProfile(s.start, nominal(s), s.wind, s.r), '#999999'],
      [RobustDubins.turnProfile(s.start, inflated, s.wind, s.r), '#a4450f']];
    const xmax = Math.max(1e-6, ...series.map(([p]) => p[p.length - 1].s));
    const ymax = Math.max(1.2, ...series.map(([p]) => 1.05 * Math.max(...p.map((q) => q.ratio))));
    const X = (x) => 36 + (w - 46) * x / xmax, Y = (y) => h - 28 - (h - 40) * y / ymax;
    const stroke = (pts, color, lw) => {
      ctx.strokeStyle = color; ctx.lineWidth = lw; ctx.beginPath();
      pts.forEach(([x, y], i) => (i ? ctx.lineTo(X(x), Y(y)) : ctx.moveTo(X(x), Y(y))));
      ctx.stroke();
    };
    stroke([[0, ymax], [0, 0], [xmax, 0]], '#888888', 1);
    ctx.setLineDash([5, 4]); stroke([[0, 1], [xmax, 1]], '#1c1c1c', 1); ctx.setLineDash([]);
    series.forEach(([p, color]) => stroke(p.map((q) => [q.s, q.ratio]), color, 2));
    ctx.fillStyle = '#444444'; ctx.font = '15px serif';
    ctx.fillText('0', 24, Y(0) + 4); ctx.fillText('1', 24, Y(1) + 4);
    ctx.fillText(ymax.toFixed(1), 8, Y(ymax) + 8);
    ctx.fillText('distance along path', w / 2 - 50, h - 8);
    ctx.fillText(xmax.toFixed(1), w - 30, h - 8);
    ctx.fillText('turn rate limit', w - 90, Y(1) - 4);
  }

  PlanarViz.create({
    start: { x: -3, y: -1.5, th: 0.3 },
    goal: { x: 3, y: 2, th: Math.PI * 0.75 },
    r: 0.9,
    unit: 'length units',
    solve: (s) => window.Planners['robust-dubins'].solutions(s.start, s.goal, s.r, s.wind),
    describe: (sel, s) => {
      const nomLen = nominal(s).length;
      const rel = nomLen > 1e-9
        ? (() => { const e = 100 * (sel.cost / nomLen - 1); return (e >= 0 ? '+' : '') + e.toFixed(1) + '%'; })()
        : (sel.cost <= 1e-9 ? '+0.0%' : 'n/a');
      return 'planning radius: ' + RobustDubins.radius(s.r, s.windSpeed).toFixed(2)
        + ', length relative to nominal shortest: ' + rel;
    },
    overlay: (api, s) => {
      if (!shown('show-nominal')) return;
      const n = nominal(s);
      api.line(DubinsCore.samplePath(s.start, n.word, n.tpq, s.r, 0.04), '#999999', 2.5, 0.9);
    },
    after: (s, sel) => {
      drawChart(s, sel);
      if (!sel) return;
      const n = nominal(s);
      RobustSim.update(s.start, s.r, s.windSpeed, [
        { name: 'nominal radius', color: '#777777', path: DubinsCore.samplePath(s.start, n.word, n.tpq, s.r, 0.03) },
        { name: 'planning radius', color: '#a4450f', path: sel.points },
      ]);
    },
  });
})();
