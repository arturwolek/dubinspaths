// Gliding (engine-out) page. The runway threshold is at the origin at altitude
// zero. Inputs: nautical miles, feet, compass headings. The view uses nautical
// miles on all three axes.
(function () {
  const G = GlidingDubins, NM = G.NM, FT = G.FT, rad = d => d * Math.PI / 180;
  const fromCompass = d => rad(90 - d);
  const toCompass = a => Math.round(((90 - a * 180 / Math.PI) % 360 + 360) % 360) % 360;
  Dubins3DView.run({
    // best glide in straight flight and the steepest allowed angle
    limits: () => [G.PAPER.gMin, G.PAPER.gMax],
    solve(v) {
      const start = { x: v.x * NM, y: v.y * NM, th: fromCompass(v.th), h: v.h * FT };
      const goal = { x: 0, y: 0, th: fromCompass(v.rw), h: 0 };
      const endpoints = {
        start: { x: v.x, y: v.y, z: (v.h * FT) / NM, th: start.th },
        goal: { x: 0, y: 0, z: 0, th: goal.th }
      };
      const res = G.plan(start, goal);
      if (res.type === 'none') {
        const msg = 'No path: ' + res.reason + '.';
        return { items: [], endpoints, message: msg, emptyMessage: msg };
      }
      const P = res.path, segs = G.segments(P);
      const length = segs.reduce((s, g) => s + g.len, 0);
      const points = G.sample(P, length / 1500).map(q => ({
        x: q.x / NM, y: q.y / NM, z: Math.abs(q.z) < 1e-3 ? 0 : q.z / NM, th: q.th, pitch: q.pitch, s: q.s / NM
      }));
      return {
        bestPrefix: '',
        endpoints,
        message: '',
        items: [{
          id: res.type,
          label: res.type + ', ' + P.word,
          points,
          readout: [
            'strategy: ' + res.type,
            'turn directions at the ends: ' + P.word[0] + ', ' + P.word[2],
            'turn radii (nm): ' + P.turns.map(t => (t.r / NM).toFixed(2)).join(', '),
            'turn angles (deg): ' + P.turns.map(t => (t.a * 180 / Math.PI).toFixed(0)).join(', '),
            'straight headings (deg): ' + P.legs.map(l => toCompass(l.th)).join(', '),
            'final approach (nm): ' + (P.d / NM).toFixed(2),
            'path length (nm): ' + (length / NM).toFixed(1),
            'flight path angles (rad):\n  ' + segs.map(s => s.c + ' ' + s.g.toFixed(4)).join('\n  ')
          ]
        }]
      };
    }
  });
})();
