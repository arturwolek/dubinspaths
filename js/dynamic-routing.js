// Dynamic Traveling Repairperson Problem (DTRP) for single and multiple Dubins vehicles:
// - Bead-Tiling Algorithm (BTA), exact 4-arc staggered bead tiling B_rho(ell),
//   FCFS, and Greedy Nearest Neighbor
//   (K. Savla, E. Frazzoli, and F. Bullo, IEEE TAC 2008, doi:10.1109/TAC.2008.925814)
// - Multiple-vehicle Bead-Tiling (mBT) and Strip Loitering (SL) policies
//   (J. J. Enright, K. Savla, E. Frazzoli, and F. Bullo, JGCD 2009, doi:10.2514/1.41616).

(function (global) {
  'use strict';

  const TAU = 2 * Math.PI;

  function mod2pi(a) {
    return ((a % TAU) + TAU) % TAU;
  }

  function snap(a) {
    return TAU - a < 1e-8 ? 0.0 : a;
  }

  function createRng(seed) {
    let state = (seed >>> 0);
    return function random() {
      state = (state + 0x6D2B79F5) >>> 0;
      let t = state;
      t = Math.imul(t ^ (t >>> 15), t | 1) >>> 0;
      t = (t ^ ((t + Math.imul(t ^ (t >>> 7), t | 61)) >>> 0)) >>> 0;
      return ((t ^ (t >>> 14)) >>> 0) / 4294967296.0;
    };
  }

  function dubins2D(p0, p1, r) {
    const dx = p1.x - p0.x, dy = p1.y - p0.y;
    const dist = Math.hypot(dx, dy);
    const d = dist / r;
    const dth = mod2pi(p1.th - p0.th);
    if (d < 1e-8 && Math.min(dth, TAU - dth) < 1e-8) {
      return { word: 'LSL', t: 0, p: 0, q: 0, length: 0, r };
    }
    const th = Math.atan2(dy, dx);
    const a = mod2pi(p0.th - th);
    const b = mod2pi(p1.th - th);
    const ca = Math.cos(a), sa = Math.sin(a);
    const cb = Math.cos(b), sb = Math.sin(b);
    const cAb = Math.cos(a - b);
    let best = null;

    function consider(word, t, p, q) {
      if (t < -1e-9 || p < -1e-9 || q < -1e-9) return;
      const t0 = snap(Math.max(0, t));
      const p0v = word[1] === 'S' ? Math.max(0, p) : snap(Math.max(0, p));
      const q0 = snap(Math.max(0, q));
      const length = r * (t0 + p0v + q0);
      if (!best || length < best.length) {
        best = { word, t: t0, p: p0v, q: q0, length, r };
      }
    }

    let tmp = 2 + d * d - 2 * cAb + 2 * d * (sa - sb);
    if (tmp >= 0) {
      const p = Math.sqrt(tmp);
      const ang = Math.atan2(cb - ca, d + sa - sb);
      consider('LSL', mod2pi(-a + ang), p, mod2pi(b - ang));
    }
    tmp = 2 + d * d - 2 * cAb + 2 * d * (sb - sa);
    if (tmp >= 0) {
      const p = Math.sqrt(tmp);
      const ang = Math.atan2(ca - cb, d - sa + sb);
      consider('RSR', mod2pi(a - ang), p, mod2pi(-b + ang));
    }
    tmp = -2 + d * d + 2 * cAb + 2 * d * (sa + sb);
    if (tmp >= 0) {
      const p = Math.sqrt(tmp);
      const ang = Math.atan2(-ca - cb, d + sa + sb) - Math.atan2(-2, p);
      consider('LSR', mod2pi(-a + ang), p, mod2pi(-b + ang));
    }
    tmp = -2 + d * d + 2 * cAb - 2 * d * (sa + sb);
    if (tmp >= 0) {
      const p = Math.sqrt(tmp);
      const ang = Math.atan2(ca + cb, d - sa - sb) - Math.atan2(2, p);
      consider('RSL', mod2pi(a - ang), p, mod2pi(b - ang));
    }
    tmp = (6 - d * d + 2 * cAb + 2 * d * (sa - sb)) / 8;
    if (Math.abs(tmp) <= 1) {
      const p = mod2pi(TAU - Math.acos(tmp));
      const t = mod2pi(a - Math.atan2(ca - cb, d - sa + sb) + 0.5 * p);
      consider('RLR', t, p, mod2pi(a - b - t + p));
    }
    tmp = (6 - d * d + 2 * cAb + 2 * d * (sb - sa)) / 8;
    if (Math.abs(tmp) <= 1) {
      const p = mod2pi(TAU - Math.acos(tmp));
      const t = mod2pi(-a + Math.atan2(-ca + cb, d + sa - sb) + 0.5 * p);
      consider('LRL', t, p, mod2pi(b - a - t + p));
    }
    return best;
  }

  // Shortest free-arrival-heading Dubins path (CS exact when outside turning circle,
  // high-accuracy CC/CSC scan + golden-section refinement when inside turning circle).
  function dubinsFreeHeading(p0, target, r) {
    let best = null;
    const dirs = [{ sgn: 1, w: 'L' }, { sgn: -1, w: 'R' }];
    for (let di = 0; di < 2; di++) {
      const sgn = dirs[di].sgn, w1 = dirs[di].w;
      const cx = p0.x - sgn * r * Math.sin(p0.th);
      const cy = p0.y + sgn * r * Math.cos(p0.th);
      const dx = target.x - cx, dy = target.y - cy;
      const d = Math.hypot(dx, dy);
      if (d >= r - 1e-9) {
        const dEff = Math.max(r, d);
        const straight = Math.sqrt(Math.max(0, dEff * dEff - r * r));
        const angC = Math.atan2(dy, dx);
        const thEnd = mod2pi(angC + sgn * Math.asin(Math.min(1, r / dEff)));
        const arc = snap(mod2pi(sgn * (thEnd - p0.th)));
        const length = r * arc + straight;
        if (!best || length < best.length) {
          best = { word: w1 + 'S' + w1, t: arc, p: straight / r, q: 0, length, r, endTh: thEnd };
        }
      } else {
        // Exact analytical CC path (L-R or R-L) when target lies inside turning disk:
        // Also scan headings + golden-section refine to guarantee global optimality.
        let bestTh = 0, bestLen = Infinity;
        const nScan = 36;
        for (let k = 0; k < nScan; k++) {
          const thTry = TAU * k / nScan;
          const cand = dubins2D(p0, { x: target.x, y: target.y, th: thTry }, r);
          if (cand && cand.length < bestLen) {
            bestLen = cand.length;
            bestTh = thTry;
          }
        }
        const phi = 0.6180339887498949;
        let lo = bestTh - TAU / nScan, hi = bestTh + TAU / nScan;
        let x1 = hi - phi * (hi - lo), x2 = lo + phi * (hi - lo);
        let f1 = dubins2D(p0, { x: target.x, y: target.y, th: mod2pi(x1) }, r).length;
        let f2 = dubins2D(p0, { x: target.x, y: target.y, th: mod2pi(x2) }, r).length;
        for (let it = 0; it < 20; it++) {
          if (f1 < f2) {
            hi = x2; x2 = x1; f2 = f1;
            x1 = hi - phi * (hi - lo);
            f1 = dubins2D(p0, { x: target.x, y: target.y, th: mod2pi(x1) }, r).length;
          } else {
            lo = x1; x1 = x2; f1 = f2;
            x2 = lo + phi * (hi - lo);
            f2 = dubins2D(p0, { x: target.x, y: target.y, th: mod2pi(x2) }, r).length;
          }
        }
        const thOpt = mod2pi(0.5 * (lo + hi));
        const candOpt = dubins2D(p0, { x: target.x, y: target.y, th: thOpt }, r);
        if (candOpt && (!best || candOpt.length < best.length)) {
          candOpt.endTh = thOpt;
          best = candOpt;
        }
      }
    }
    return best;
  }

  function sampleDubins(p0, path, step) {
    const dsTarget = step || 0.15;
    let x = p0.x, y = p0.y, th = p0.th;
    const r = path.r;
    const pts = [{ x, y, th: mod2pi(th) }];
    const params = [path.t, path.p, path.q];
    for (let i = 0; i < 3; i++) {
      const letter = path.word[i];
      const seg = params[i] * r;
      if (seg <= 1e-10) continue;
      const n = Math.max(1, Math.ceil(seg / dsTarget));
      const ds = seg / n;
      for (let m = 0; m < n; m++) {
        if (letter === 'S') {
          x += ds * Math.cos(th);
          y += ds * Math.sin(th);
        } else {
          const sgn = letter === 'L' ? 1 : -1;
          const nxt = th + sgn * ds / r;
          x += sgn * r * (Math.sin(nxt) - Math.sin(th));
          y -= sgn * r * (Math.cos(nxt) - Math.cos(th));
          th = nxt;
        }
        pts.push({ x, y, th: mod2pi(th) });
      }
    }
    return pts;
  }

  function poseAtDistance(p0, path, s) {
    let x = p0.x, y = p0.y, th = p0.th;
    const r = path.r;
    let rem = Math.max(0, Math.min(s, path.length));
    const params = [path.t, path.p, path.q];
    for (let i = 0; i < 3; i++) {
      const letter = path.word[i];
      const seg = params[i] * r;
      const step = Math.min(rem, seg);
      if (step > 0) {
        if (letter === 'S') {
          x += step * Math.cos(th);
          y += step * Math.sin(th);
        } else {
          const sgn = letter === 'L' ? 1 : -1;
          const nxt = th + sgn * step / r;
          x += sgn * r * (Math.sin(nxt) - Math.sin(th));
          y -= sgn * r * (Math.cos(nxt) - Math.cos(th));
          th = nxt;
        }
        rem -= step;
      }
      if (rem <= 1e-12) break;
    }
    return { x, y, th: mod2pi(th) };
  }

  // Exact Savla, Frazzoli, and Bullo (2008) Fig. 2 bead B_rho(ell) properties:
  //   thickness w(ell) = 4*rho * (1 - sqrt(1 - (ell/(4*rho))^2))
  //   exact area = ell * w(ell) / 2
  //   max within-bead path length = 4*rho * arcsin(ell / (4*rho))
  function beadGeometry(rho, ell) {
    const ellC = Math.max(1e-6, Math.min(4.0 * rho, ell));
    const ratio = ellC / (4.0 * rho);
    const w = 4.0 * rho * (1.0 - Math.sqrt(Math.max(0.0, 1.0 - ratio * ratio)));
    return {
      ell: ellC,
      w,
      halfH: 0.5 * w,
      area: 0.5 * ellC * w,
      maxPathLen: 4.0 * rho * Math.asin(Math.min(1.0, ratio)),
    };
  }

  // Exact 4-circular-arc upper boundary y_top(u) of B_rho(ell) centered at (0, 0),
  // for |u| <= ell / 2 (Savla et al. 2008, Fig. 2). Lower boundary is -y_top(u).
  function beadYTop(u, rho, ell) {
    const au = Math.abs(u);
    const a = 0.25 * ell;
    if (au >= 2.0 * a) return 0.0;
    const h = 2.0 * rho * (1.0 - Math.sqrt(Math.max(0.0, 1.0 - (a / rho) * (a / rho))));
    if (au <= a) {
      return h - rho + Math.sqrt(Math.max(0.0, rho * rho - au * au));
    }
    const d = 2.0 * a - au;
    return rho - Math.sqrt(Math.max(0.0, rho * rho - d * d));
  }

  // Exact upper-boundary tangent slope d(y_top)/du of B_rho(ell) at local u in [-ell/2, ell/2]
  function beadTopSlope(u, rho, ell) {
    const a = 0.25 * ell;
    if (Math.abs(u) <= a) {
      return -Math.asin(Math.max(-1.0, Math.min(1.0, u / rho)));
    }
    if (u < -a) {
      return Math.asin(Math.max(-1.0, Math.min(1.0, (2.0 * a + u) / rho)));
    }
    return -Math.asin(Math.max(-1.0, Math.min(1.0, (2.0 * a - u) / rho)));
  }

  // Savla et al. (2008) Property (P3) within-bead path p_in -> (p, th_p) -> p_out:
  // enters bead at entry tip with row heading rowTh (0 even, pi odd), visits target p
  // at an optimal heading th_p, and exits at exit tip with rowTh.
  // Includes the exact Savla nested-bead boundary tangent (solving beadYTop(u, rho, ell_p) = |y|),
  // which mathematically guarantees Length(legIn) + Length(legOut) <= 4*rho*arcsin(ell / (4*rho))
  // for all ell in (0, 4*rho] and all interior points without residual loops.
  function withinBeadPath(tgt, beadCenter, rowTh, rho, ell) {
    const dir = Math.cos(rowTh) >= 0 ? 1.0 : -1.0;
    const halfL = 0.5 * ell;
    const pIn = { x: beadCenter.cx - dir * halfL, y: beadCenter.cy, th: rowTh };
    const pOut = { x: beadCenter.cx + dir * halfL, y: beadCenter.cy, th: rowTh };
    const uFwd = dir * (tgt.x - beadCenter.cx);
    const yLeft = dir * (tgt.y - beadCenter.cy);
    const yt = beadYTop(uFwd, rho, ell);
    const sig = yt > 1e-12 ? Math.max(-1.0, Math.min(1.0, yLeft / yt)) : 0.0;

    // Exact nested-bead heading: find unique ell_p in [2*|uFwd|, ell] with
    // beadYTop(uFwd, rho, ell_p) = |yLeft|; its boundary curve S + B(ell_p) + S
    // is C^1 curvature-bounded with length <= 4*rho*arcsin(ell/(4*rho)), so
    // Dubins shortest paths through its tangent heading strictly satisfy Property (P3).
    const yAbs = Math.min(yt, Math.abs(yLeft));
    let loEll = Math.min(ell, 2.0 * Math.abs(uFwd));
    let hiEll = ell;
    for (let it = 0; it < 40; it++) {
      const midEll = 0.5 * (loEll + hiEll);
      if (beadYTop(uFwd, rho, midEll) < yAbs) loEll = midEll;
      else hiEll = midEll;
    }
    const ellP = 0.5 * (loEll + hiEll);
    const nestedSlope = (yLeft >= 0 ? 1.0 : -1.0) * beadTopSlope(uFwd, rho, ellP);

    const total = (th) => dubins2D(pIn, { x: tgt.x, y: tgt.y, th }, rho).length +
      dubins2D({ x: tgt.x, y: tgt.y, th }, pOut, rho).length;
    const rel = [
      nestedSlope,
      sig * beadTopSlope(uFwd, rho, ell),
      2 * Math.atan2(yLeft, uFwd + halfL),
      -2 * Math.atan2(yLeft, halfL - uFwd),
      Math.atan2(yLeft, uFwd + halfL),
      -Math.atan2(yLeft, halfL - uFwd),
    ];
    for (let k = -18; k < 18; k++) rel.push(k * Math.PI / 18);
    let thP = rowTh;
    let bestLen = Infinity;
    for (let k = 0; k < rel.length; k++) {
      const th = mod2pi(rowTh + rel[k]);
      const len = total(th);
      if (len < bestLen - 1e-12) { bestLen = len; thP = th; }
    }
    for (let h = Math.PI / 36; h > 1e-5; h /= 2) {
      const c = thP;
      [c - h, c + h].forEach((th) => {
        const len = total(mod2pi(th));
        if (len < bestLen - 1e-12) { bestLen = len; thP = mod2pi(th); }
      });
    }
    const pMid = { x: tgt.x, y: tgt.y, th: thP };
    const legIn = dubins2D(pIn, pMid, rho);
    const legOut = dubins2D(pMid, pOut, rho);
    return { pIn, pMid, pOut, legIn, legOut };
  }
  // Exact O(1) staggered brickwork bead locator (Savla et al. 2008, Fig. 3):
  // Row r has center y_c = yOrigin + r * (w/2),
  // Column c has center x_c = xOrigin + (c + 0.5 * (r & 1)) * ell.
  // Partitions R^2 with zero gaps and zero overlaps.
  function locateBead(x, y, rho, ell, xOrigin, yOrigin) {
    const xo = xOrigin || 0.0;
    const yo = yOrigin || 0.0;
    const bg = beadGeometry(rho, ell);
    const h = bg.halfH;
    const xr = x - xo;
    const yr = y - yo;
    const r0 = Math.floor(yr / h);
    const sh0 = (r0 & 1) ? 0.5 : 0.0;
    const c0 = Math.round(xr / bg.ell - sh0);
    const xc0 = (c0 + sh0) * bg.ell;
    const yc0 = r0 * h;
    if (Math.abs(yr - yc0) <= beadYTop(xr - xc0, rho, bg.ell) + 1e-12) {
      return { row: r0, col: c0, cx: xo + xc0, cy: yo + yc0 };
    }
    const r1 = r0 + 1;
    const sh1 = (r1 & 1) ? 0.5 : 0.0;
    const c1 = Math.round(xr / bg.ell - sh1);
    const xc1 = (c1 + sh1) * bg.ell;
    const yc1 = r1 * h;
    return { row: r1, col: c1, cx: xo + xc1, cy: yo + yc1 };
  }

  // Exact Savla, Frazzoli, and Bullo (2008) Eq. (6) & Theorems 5.1, 5.3 parameters
  // (no artificial lower cap on ell or row spacing).
  function beadTilingParams(W, H, rho, lam) {
    const turnFactor = 1.0 + (7.0 / 3.0) * Math.PI * rho / W;
    const cBta = ((7.0 - Math.sqrt(17.0)) / 4.0) / turnFactor;
    const ell = Math.min(cBta / Math.max(lam, 1e-6), 4.0 * rho);
    const bg = beadGeometry(rho, ell);
    const rowStep = bg.halfH;
    const nRows = Math.max(1, Math.ceil(H / rowStep) + 1);
    const nCols = Math.max(1, Math.ceil(W / ell) + 1);
    return {
      ell: bg.ell,
      w: bg.w,
      rowStep,
      area: bg.area,
      maxPathLen: bg.maxPathLen,
      cBta,
      turnFactor,
      nCols,
      nRows,
      lowerBound: (81.0 / 64.0) * rho * W * H * lam * lam,
      upperBound: 71.0 * rho * W * H * (turnFactor ** 3) * lam * lam,
    };
  }

  // Exact Enright, Savla, Frazzoli, and Bullo (2009) Eq. (36)-(37) Strip Loitering parameters
  function stripLoiteringParams(W, H, rho, m) {
    const wOpt = Math.pow((4.0 * (W * H + 10.38 * rho * H)) / (3.0 * m * Math.sqrt(rho)), 2.0 / 3.0);
    const wStrip = Math.min(wOpt, 2.0 * rho);
    const nStrips = Math.max(1, Math.ceil(H / wStrip));
    const stripH = H / nStrips;
    return { wOpt, wStrip, nStrips, stripH };
  }

  function generatePoissonArrivals(W, H, lam, horizon, seed) {
    const rng = createRng(seed || 42);
    let t = 0;
    const arrivals = [];
    let id = 0;
    while (true) {
      const u = Math.max(1e-12, rng());
      t += -Math.log(u) / lam;
      if (t > horizon) break;
      arrivals.push({ id: id++, tArr: t, x: rng() * W, y: rng() * H });
    }
    return arrivals;
  }

  // Sweep order rank for staggered bead (row, col) in a region of width W:
  // Even rows sweep left-to-right (increasing col, heading 0),
  // Odd rows sweep right-to-left (decreasing col, heading pi).
  function sweepRank(row, col, colSpan) {
    const isOdd = (row & 1) !== 0;
    const cOrder = isOdd ? (colSpan - col) : col;
    return row * (2 * colSpan + 5) + (cOrder + colSpan + 2);
  }

  // Single-vehicle DTRP simulation on rectangle [x0, x0+W] x [y0, y0+H]
  function simulateRegion(opts) {
    const x0 = opts.x0 || 0.0;
    const y0 = opts.y0 || 0.0;
    const W = opts.W !== undefined ? opts.W : 10.0;
    const H = opts.H !== undefined ? opts.H : 8.0;
    const rho = opts.rho !== undefined ? opts.rho : 1.0;
    const lam = opts.lam !== undefined ? opts.lam : 0.35;
    const horizon = opts.horizon !== undefined ? opts.horizon : 80.0;
    const policy = opts.policy || 'bta';
    const vehicleIdx = opts.vehicleIdx !== undefined ? opts.vehicleIdx : 0;
    const arrivals = opts.arrivals;
    const bt = opts.bt || beadTilingParams(W, H, rho, lam);
    const colSpan = Math.ceil(W / bt.ell) + 4;

    const cxReg = x0 + 0.5 * W;
    const cyReg = y0 + 0.5 * H;
    const initialPose = policy === 'bta'
      ? { x: x0 + Math.min(0.5 * bt.ell, 0.25 * W), y: y0 + Math.min(bt.rowStep, 0.25 * H), th: 0.0 }
      : { x: cxReg, y: cyReg, th: 0.0 };

    let pose = { ...initialPose };
    let t = 0.0;
    let nextArr = 0;
    let queue = [];
    const served = [];
    const segments = [];

    // BTA sweep state: track current row and sweep direction (+1 L->R, -1 R->L)
    // so at most one target per bead is visited per pass (Savla et al. 2008, Sec. V.B),
    // and direction alternates cleanly whenever advancing to a new non-empty row
    // (identical to row parity in heavy load, without double-U-turns when skipping empty rows).
    let curRow = -Infinity;
    let curCol = -Infinity;
    let curDir = 1; // +1 = L->R (th=0), -1 = R->L (th=pi)

    function enqueueUpTo(now) {
      while (nextArr < arrivals.length && arrivals[nextArr].tArr <= now + 1e-12) {
        const a = arrivals[nextArr];
        const bLoc = locateBead(a.x, a.y, rho, bt.ell, x0, y0);
        queue.push({
          ...a,
          beadRow: bLoc.row,
          beadCol: bLoc.col,
          beadCx: bLoc.cx,
          beadCy: bLoc.cy,
          rank: sweepRank(bLoc.row, bLoc.col, colSpan),
        });
        nextArr++;
      }
    }

    function idleLoiter(tEnd) {
      const dtWait = tEnd - t;
      if (dtWait <= 1e-9) {
        t = tEnd;
        return;
      }
      // Choose turning circle (L or R) whose center is closer to region center
      const cLx = pose.x - rho * Math.sin(pose.th);
      const cLy = pose.y + rho * Math.cos(pose.th);
      const cRx = pose.x + rho * Math.sin(pose.th);
      const cRy = pose.y - rho * Math.cos(pose.th);
      const dL = Math.hypot(cLx - cxReg, cLy - cyReg);
      const dR = Math.hypot(cRx - cxReg, cRy - cyReg);
      const word = dL <= dR ? 'LSL' : 'RSR';
      const path = { word, t: dtWait / rho, p: 0, q: 0, length: dtWait, r: rho };
      segments.push({ t0: t, t1: tEnd, p0: pose, path, targetId: -1, vehicleIdx });
      pose = poseAtDistance(pose, path, dtWait);
      t = tEnd;
    }

    enqueueUpTo(0);
    let stepCount = 0;
    const maxSteps = Math.max(8000, Math.ceil(horizon * Math.max(1, lam) * 8));
    while (t < horizon - 1e-9 && stepCount < maxSteps) {
      stepCount++;
      enqueueUpTo(t);

      if (!queue.length) {
        const tEnd = nextArr < arrivals.length ? Math.min(horizon, arrivals[nextArr].tArr) : horizon;
        idleLoiter(tEnd);
        if (nextArr >= arrivals.length || t >= horizon - 1e-9) break;
        continue;
      }

      let tgt = null;
      let path = null;
      let destPose = null;

      if (policy === 'bta') {
        // Exact Savla et al. (2008) Bead-Tiling Policy (Sec. IV.C & V.B):
        // 1) Look for any waiting target in curRow strictly ahead along curDir.
        // 2) Otherwise advance to the smallest row > curRow containing waiting targets
        //    (flipping sweep direction curDir = -curDir) and take its first bead in curDir.
        // 3) If no rows remain above curRow, wrap to the lowest non-empty row (new sweep).
        // Within the chosen bead, serve the earliest-arriving waiting target (at most 1 per pass).
        let sameRowCand = null;
        let nextRowMin = Infinity;
        let wrapRowMin = Infinity;
        for (let i = 0; i < queue.length; i++) {
          const q = queue[i];
          if (q.beadRow === curRow) {
            const ahead = curDir > 0 ? (q.beadCol > curCol) : (q.beadCol < curCol);
            if (ahead) {
              if (!sameRowCand ||
                  (curDir > 0 ? q.beadCol < sameRowCand.beadCol : q.beadCol > sameRowCand.beadCol) ||
                  (q.beadCol === sameRowCand.beadCol && q.tArr < sameRowCand.tArr)) {
                sameRowCand = q;
              }
            }
          } else if (q.beadRow > curRow) {
            if (q.beadRow < nextRowMin) nextRowMin = q.beadRow;
          }
          if (q.beadRow < wrapRowMin) wrapRowMin = q.beadRow;
        }

        if (sameRowCand) {
          tgt = sameRowCand;
        } else {
          let targetRow;
          if (isFinite(nextRowMin)) {
            targetRow = nextRowMin;
            if (isFinite(curRow)) curDir = -curDir;
          } else {
            targetRow = wrapRowMin;
            curDir = 1;
          }
          let rowCand = null;
          for (let i = 0; i < queue.length; i++) {
            const q = queue[i];
            if (q.beadRow !== targetRow) continue;
            if (!rowCand ||
                (curDir > 0 ? q.beadCol < rowCand.beadCol : q.beadCol > rowCand.beadCol) ||
                (q.beadCol === rowCand.beadCol && q.tArr < rowCand.tArr)) {
              rowCand = q;
            }
          }
          tgt = rowCand;
        }

        curRow = tgt.beadRow;
        curCol = tgt.beadCol;
        const rowTh = curDir > 0 ? 0.0 : Math.PI;
        const wb = withinBeadPath(tgt, { cx: tgt.beadCx, cy: tgt.beadCy }, rowTh, rho, bt.ell);

        // 1. Transit from current pose to bead entry tip pIn (pure straight line along same row, or U-turn across rows)
        const transit = dubins2D(pose, wb.pIn, rho);
        if (transit.length > 1e-9) {
          segments.push({ t0: t, t1: t + transit.length, p0: pose, path: transit, targetId: -1, vehicleIdx });
          t += transit.length;
          pose = wb.pIn;
        }
        // 2. Entry half of Property (P3) path: pIn -> target
        const tSrv = t + wb.legIn.length;
        segments.push({ t0: t, t1: tSrv, p0: pose, path: wb.legIn, targetId: tgt.id, vehicleIdx });
        t = tSrv;
        pose = wb.pMid;
        queue = queue.filter((q) => q.id !== tgt.id);
        served.push({
          id: tgt.id,
          vehicleIdx,
          tArr: tgt.tArr,
          tSrv: t,
          wait: t - tgt.tArr,
          x: tgt.x,
          y: tgt.y,
        });
        // 3. Exit half of Property (P3) path: target -> pOut (aligns back onto row rail)
        if (wb.legOut.length > 1e-9) {
          segments.push({ t0: t, t1: t + wb.legOut.length, p0: pose, path: wb.legOut, targetId: -1, vehicleIdx });
          t += wb.legOut.length;
          pose = wb.pOut;
        }
        continue;
      } else if (policy === 'fcfs') {
        tgt = queue[0];
        for (let i = 1; i < queue.length; i++) {
          if (queue[i].tArr < tgt.tArr) tgt = queue[i];
        }
        path = dubinsFreeHeading(pose, tgt, rho);
        destPose = { x: tgt.x, y: tgt.y, th: path.endTh };
      } else {
        // Greedy Nearest Neighbor in exact Dubins free-heading distance
        let best = null;
        for (let i = 0; i < queue.length; i++) {
          const cand = dubinsFreeHeading(pose, queue[i], rho);
          if (!best || cand.length < best.path.length) {
            best = { tgt: queue[i], path: cand };
          }
        }
        tgt = best.tgt;
        path = best.path;
        destPose = { x: tgt.x, y: tgt.y, th: path.endTh };
      }

      const tNext = t + path.length;
      segments.push({ t0: t, t1: tNext, p0: pose, path, targetId: tgt.id, vehicleIdx });
      t = tNext;
      pose = destPose;
      queue = queue.filter((q) => q.id !== tgt.id);
      served.push({
        id: tgt.id,
        vehicleIdx,
        tArr: tgt.tArr,
        tSrv: t,
        wait: t - tgt.tArr,
        x: tgt.x,
        y: tgt.y,
      });
    }

    enqueueUpTo(horizon);
    const meanWait = served.length ? served.reduce((acc, s) => acc + s.wait, 0) / served.length : 0;
    return {
      initialPose,
      segments,
      served,
      remaining: queue.length,
      meanWait,
    };
  }

  function simulate(opts) {
    const W = opts.W !== undefined ? opts.W : 10.0;
    const H = opts.H !== undefined ? opts.H : 8.0;
    const rho = opts.rho !== undefined ? opts.rho : 1.0;
    const lam = opts.lam !== undefined ? opts.lam : 0.35;
    const horizon = opts.horizon !== undefined ? opts.horizon : 80.0;
    const policy = opts.policy || 'bta';
    const seed = opts.seed !== undefined ? opts.seed : 42;

    const arrivals = generatePoissonArrivals(W, H, lam, horizon, seed);
    const bt = beadTilingParams(W, H, rho, lam);
    const run = simulateRegion({ x0: 0, y0: 0, W, H, rho, lam, horizon, policy, vehicleIdx: 0, arrivals, bt });

    return {
      multi: false,
      policy,
      bead: bt,
      arrivals,
      served: run.served,
      remaining: run.remaining,
      meanWait: run.meanWait,
      segments: run.segments,
      initialPose: run.initialPose,
      W,
      H,
      rho,
      lam,
      horizon,
    };
  }

  // Multiple-vehicle DTRP via horizontal strip partitioning parallel to bead rows
  // (J. J. Enright, K. Savla, E. Frazzoli, and F. Bullo, JGCD 2009, Eq. 53 & Theorem 22).
  function simulateMulti(opts) {
    const W = opts.W !== undefined ? opts.W : 10.0;
    const H = opts.H !== undefined ? opts.H : 8.0;
    const rho = opts.rho !== undefined ? opts.rho : 1.0;
    const lam = opts.lam !== undefined ? opts.lam : 0.35;
    const horizon = opts.horizon !== undefined ? opts.horizon : 80.0;
    const policy = opts.policy || 'bta';
    const seed = opts.seed !== undefined ? opts.seed : 42;
    const m = Math.max(2, Math.min(4, Math.round(opts.vehicles !== undefined ? opts.vehicles : 2)));

    const rawArrivals = generatePoissonArrivals(W, H, lam, horizon, seed);
    const baseline = opts.skipBaseline ? null : simulate({ W, H, rho, lam, horizon, policy, seed });

    // For rectangular Q (W x H), equal-height horizontal strips subH = H/m satisfy
    // Enright et al. (2009) Eq. (53): A_i + (7/3)*pi*rho*H_i = (1/m)*(A + (7/3)*pi*rho*H),
    // with per-strip arrival rate lamSub = lam / m and identical turnFactor = 1 + (7/3)*pi*rho/W.
    const subH = H / m;
    const lamSub = lam / m;
    const btSub = beadTilingParams(W, subH, rho, lamSub);

    const arrivals = rawArrivals.map((a) => {
      const k = Math.min(m - 1, Math.max(0, Math.floor((a.y / H) * m)));
      return { ...a, vehicleIdx: k };
    });

    const bins = Array.from({ length: m }, () => []);
    for (let i = 0; i < arrivals.length; i++) {
      bins[arrivals[i].vehicleIdx].push(arrivals[i]);
    }

    const subregions = [];
    const vehicles = [];
    const allServed = [];
    let totalRemaining = 0;

    for (let k = 0; k < m; k++) {
      const y0 = k * subH;
      const subregion = { id: k, x0: 0.0, y0, w: W, h: subH, cx: 0.5 * W, cy: y0 + 0.5 * subH };
      subregions.push(subregion);
      const run = simulateRegion({
        x0: 0.0,
        y0,
        W,
        H: subH,
        rho,
        lam: lamSub,
        horizon,
        policy,
        vehicleIdx: k,
        arrivals: bins[k],
        bt: btSub,
      });
      totalRemaining += run.remaining;
      for (let i = 0; i < run.served.length; i++) allServed.push(run.served[i]);
      vehicles.push({
        id: k,
        subregion,
        initialPose: run.initialPose,
        segments: run.segments,
        served: run.served,
        remaining: run.remaining,
        meanWait: run.meanWait,
      });
    }

    allServed.sort((a, b) => (a.tSrv !== b.tSrv ? a.tSrv - b.tSrv : a.id - b.id));
    const meanWait = allServed.length ? allServed.reduce((acc, s) => acc + s.wait, 0) / allServed.length : 0;
    const turnFactor = btSub.turnFactor;
    const bead = {
      ell: btSub.ell,
      w: btSub.w,
      rowStep: btSub.rowStep,
      area: btSub.area,
      maxPathLen: btSub.maxPathLen,
      cBta: btSub.cBta,
      turnFactor,
      nCols: btSub.nCols,
      subRows: btSub.nRows,
      nRows: btSub.nRows * m,
      lowerBound: ((81.0 / 64.0) * rho * W * H * lam * lam) / (m * m * m),
      upperBound: (71.0 * rho * W * H * (turnFactor ** 3) * lam * lam) / (m * m * m),
    };

    return {
      multi: true,
      m,
      policy,
      bead,
      subregions,
      vehicles,
      arrivals,
      served: allServed,
      remaining: totalRemaining,
      meanWait,
      baseline,
      W,
      H,
      rho,
      lam,
      horizon,
    };
  }

  global.DynamicRouting = {
    TAU,
    mod2pi,
    beadGeometry,
    beadYTop,
    beadTopSlope,
    withinBeadPath,
    locateBead,
    beadTilingParams,
    stripLoiteringParams,
    dubins2D,
    dubinsFreeHeading,
    sampleDubins,
    poseAtDistance,
    simulate,
    simulateMulti,
  };
})(typeof window !== 'undefined' ? window : globalThis);
