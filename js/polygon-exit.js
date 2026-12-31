// Minimum time for a Dubins car to leave a convex polygon, following
// Weintraub, Von Moll, Casbeer, Manyam, Pachter, Taylor, and Chapman
// (arXiv:2410.01589). Each edge line has a closed-form solution (turn toward
// the outward normal, then go straight), and the smallest time over the edges
// is selected. The speed is one. Written for dubinspaths.com.

(function () {
  const root = typeof window !== 'undefined' ? window : globalThis;
  const PI = Math.PI, TWO_PI = 2 * PI;
  const wrap = a => a - TWO_PI * Math.ceil((a - PI) / TWO_PI);   // (-pi, pi]

  // Vertices [{x, y}] in counterclockwise order.
  const isConvex = poly => poly.every((a, i) => {
    const b = poly[(i + 1) % poly.length], c = poly[(i + 2) % poly.length];
    return (b.x - a.x) * (c.y - b.y) - (b.y - a.y) * (c.x - b.x) > 1e-9;
  });

  // Outward unit normal of edge i and the distance from p to its line.
  function edge(poly, i, p) {
    const a = poly[i], b = poly[(i + 1) % poly.length];
    const len = Math.hypot(b.x - a.x, b.y - a.y);
    const nx = (b.y - a.y) / len, ny = -(b.x - a.x) / len;
    return { a, b, normal: Math.atan2(ny, nx), d: nx * (a.x - p.x) + ny * (a.y - p.y) };
  }

  const inside = (poly, p) => poly.every((_, i) => edge(poly, i, p).d > 0);

  // Minimum time from the distance d to a line, with the heading theta measured
  // from the normal of the line, and turn radius R.
  function toLine(d, theta, R) {
    const th = Math.abs(theta), s = R * Math.sin(th);
    const turnOnly = th > 0 && s >= d;
    const final = turnOnly ? Math.asin(Math.min(1, (s - d) / R)) : 0;
    const arc = th - final, straight = turnOnly ? 0 : d - s;
    return {
      time: R * arc + straight, arc, straight, final,
      dir: theta > 0 ? 'R' : 'L',
      type: th < 1e-9 ? 'straight' : turnOnly ? 'turn' : 'turn-straight'
    };
  }

  // p: {x, y, th} inside the polygon. Returns one entry per edge, in order.
  function solve(poly, p, R) {
    return poly.map((_, i) => {
      const e = edge(poly, i, p), sol = toLine(e.d, wrap(p.th - e.normal), R);
      return { edge: i, ...sol, word: sol.dir + 'S' + sol.dir, tpq: [sol.arc, sol.straight / R, 0] };
    });
  }

  const best = sols => sols.reduce((a, b) => (b.time < a.time ? b : a));

  const mod2pi = a => {
    const m = ((a % TWO_PI) + TWO_PI) % TWO_PI;
    return TWO_PI - m < 1e-12 ? 0 : m;
  };

  const WORD_RANK = { S: 0, L: 1, R: 2, LS: 3, RS: 4 };

  // Minimum-time escape from a circular region of radius Rc centered at
  // `center` ({x, y}), following Molloy and Shames (IFAC-PapersOnLine, 2023).
  // Returns all feasible elementary candidates among {S, L, R, LS, RS}, sorted
  // by escape time ascending. Speed is one, so time equals path length.
  function solveCircle(p, center, Rc, R) {
    const ox = center ? center.x : 0, oy = center ? center.y : 0;
    const x0 = p.x - ox, y0 = p.y - oy, th0 = p.th;
    const d0 = Math.hypot(x0, y0);
    if (d0 >= Rc - 1e-12) {
      return [{
        word: 'S', time: 0, arc: 0, straight: 0, dir: 'S', type: 'outside',
        exit: { x: p.x, y: p.y }, switchPt: null, radialExit: false,
        finalHeading: th0, dubinsWord: 'LSL', tpq: [0, 0, 0]
      }];
    }

    const cands = [];
    const ux = Math.cos(th0), uy = Math.sin(th0);

    // 1. S: straight ray to the boundary.
    {
      const b = x0 * ux + y0 * uy;
      const diff = (Rc - d0) * (Rc + d0);
      const disc = Math.sqrt(Math.max(0, b * b + diff));
      const s = b >= 0 ? diff / (b + disc) : -b + disc;
      const ex = x0 + s * ux, ey = y0 + s * uy;
      const radialExit = d0 < 1e-12 || (Math.abs(x0 * uy - y0 * ux) <= 1e-9 * d0 && b >= 0);
      cands.push({
        word: 'S', time: s, arc: 0, straight: s, dir: 'S', type: 'straight',
        exit: { x: ox + ex, y: oy + ey }, switchPt: null, radialExit,
        finalHeading: th0, dubinsWord: 'LSL', tpq: [0, s / R, 0]
      });
    }

    // 2-5. L, R (pure turn to boundary) and LS, RS (turn to outward radial tangent, then straight).
    for (const [sig, letter] of [[1, 'L'], [-1, 'R']]) {
      const cx = x0 - sig * R * uy;
      const cy = y0 + sig * R * ux;
      const D = Math.hypot(cx, cy);
      const phiC = Math.atan2(cy, cx);
      const gamma0 = Math.atan2(y0 - cy, x0 - cx);
      // Exact algebraic form of D^2 - R^2 avoiding cancellation when d0 << R.
      const LtauSq = x0 * x0 + y0 * y0 - 2 * sig * R * (x0 * uy - y0 * ux);

      let alphaExit = Infinity;
      if (D + R >= Rc - 1e-12 && D > 1e-14) {
        const DmR = LtauSq / (D + R);
        const num = Math.max(0, (D + R - Rc) * (D + R + Rc));
        const den = Math.max(0, (Rc - DmR) * (Rc + DmR));
        const delta = 2 * Math.atan2(Math.sqrt(num), Math.sqrt(den));
        const gammaExit = phiC - sig * delta;
        let alpha = mod2pi(sig * (gammaExit - gamma0));
        if (alpha > TWO_PI - 1e-10 && (x0 * ux + y0 * uy) > 0 && Rc - d0 < 1e-7) alpha = 0;
        alphaExit = alpha;
        const ex = cx + R * Math.cos(gammaExit);
        const ey = cy + R * Math.sin(gammaExit);
        cands.push({
          word: letter, time: R * alpha, arc: alpha, straight: 0, dir: letter, type: 'turn',
          exit: { x: ox + ex, y: oy + ey }, switchPt: null, radialExit: false,
          finalHeading: th0 + sig * alpha, dubinsWord: letter + 'S' + letter, tpq: [alpha, 0, 0]
        });
      }

      if (LtauSq >= -1e-12 * R * R) {
        const Ltau = Math.sqrt(Math.max(0, LtauSq));
        if (Ltau < Rc - 1e-12) {
          const beta = Math.atan2(R, Ltau);
          const psi1 = phiC - sig * beta;
          const alpha = mod2pi(sig * (psi1 - th0));
          const straight = Rc - Ltau;
          if (alpha > 1e-9 && straight > 1e-9 && alpha <= alphaExit + 1e-10) {
            const sx = Ltau * Math.cos(psi1), sy = Ltau * Math.sin(psi1);
            const ex = Rc * Math.cos(psi1), ey = Rc * Math.sin(psi1);
            cands.push({
              word: letter + 'S', time: R * alpha + straight, arc: alpha, straight, dir: letter,
              type: 'turn-straight',
              exit: { x: ox + ex, y: oy + ey },
              switchPt: { x: ox + sx, y: oy + sy },
              radialExit: true,
              finalHeading: psi1, dubinsWord: letter + 'S' + letter, tpq: [alpha, straight / R, 0]
            });
          }
        }
      }
    }

    cands.sort((a, b) => {
      const dt = a.time - b.time;
      if (Math.abs(dt) > 1e-12) return dt;
      return (WORD_RANK[a.word] ?? 9) - (WORD_RANK[b.word] ?? 9);
    });
    return cands;
  }

  const bestCircle = sols => sols[0];

  root.PolygonExit = { isConvex, inside, edge, toLine, solve, best, solveCircle, bestCircle };
})();
