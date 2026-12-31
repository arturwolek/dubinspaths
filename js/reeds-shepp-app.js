// Page interface for the Reeds-Shepp planner (fixed and free final heading).
(function () {
  const $ = (id) => document.getElementById(id);
  const isFree = () => !!($('free-heading') && $('free-heading').checked);
  const REGION_NAMES = { R1: 'R1 (CS)', R2: 'R2 (CCS)', R3: 'R3 (CC)' };
  const deg = (a) => {
    const d = a * 180 / Math.PI;
    return (Math.abs(d) < 0.05 ? 0 : d).toFixed(1) + ' deg';
  };

  PlanarViz.create({
    start: { x: -1, y: -0.5, th: 0.3 },
    goal: { x: 1.5, y: 1, th: 2.6 },
    r: 1.2,
    unit: 'length units',
    freeGoalHeading: isFree,
    solve: (s) => (isFree()
      ? window.Planners['reeds-shepp'].freeHeadingSolutions(s.start, s.goal, s.r)
      : window.Planners['reeds-shepp'].solutions(s.start, s.goal, s.r)),
    describe: (sel, s, all) => {
      const gears = sel.word.match(/[+-]/g) || [];
      const reversals = gears.filter((g, i) => i && g !== gears[i - 1]).length;
      return 'direction reversals: ' + reversals + ', candidates: ' + all.length;
    },
    overlay: (api, s) => {
      if (!$('show-dubins').checked) return;
      if (isFree() && typeof FreeHeading !== 'undefined') {
        const d = FreeHeading.candidates(s.start, s.goal, s.r)[0];
        if (d) api.line(FreeHeading.sample(s.start, d.segments, s.r, 0.04), '#999999', 2.5, 0.9);
      } else {
        const d = DubinsCore.shortestPath(s.start, s.goal, s.r);
        if (d) api.line(DubinsCore.samplePath(s.start, d.word, d.tpq, s.r, 0.04), '#999999', 2.5, 0.9);
      }
    },
    after: (s, sel) => {
      const free = isFree();
      if ($('head-row')) $('head-row').hidden = !free;
      if ($('region-row')) $('region-row').hidden = !free;
      if (free && sel) {
        if ($('head-out')) $('head-out').textContent = deg(sel.heading);
        if ($('region-out')) $('region-out').textContent = REGION_NAMES[sel.region] || sel.region || '--';
      }
    },
  });
})();
