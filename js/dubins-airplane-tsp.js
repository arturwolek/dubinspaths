// 3D Dubins airplane inspection tours with visibility volumes, dwell time, and
// overlapping-volume cliques
// (C. Hague, A. Willis, D. Maity, and A. Wolek, JAIS 2026, doi:10.2514/1.I011541),
// decoupled 3D Dubins paths with bounded curvature and pitch angle
// (P. Vana, A. Alves Neto, J. Faigl, and D. G. Macharet, ICRA 2020,
//  doi:10.1109/ICRA40945.2020.9197084),
// and constant-altitude entry-pose sampling for the PVDTSP
// (K. J. Obermeyer, AIAA GNC 2009, doi:10.2514/6.2009-5888;
//  K. J. Obermeyer, P. Oberlin, and S. Darbha, JGCD 2012, doi:10.2514/1.48949).

(function (global) {
  'use strict';

  const TAU = 2 * Math.PI;

  function mod2pi(a) {
    return ((a % TAU) + TAU) % TAU;
  }

  function wrapPi(a) {
    let x = mod2pi(a);
    if (x > Math.PI) x -= TAU;
    return x;
  }

  function snap(a) {
    return TAU - a < 1e-8 ? 0.0 : a;
  }

  // Exact 2D Dubins shortest path over {LSL, RSR, LSR, RSL, RLR, LRL}
  function dubins2D(p0, p1, r) {
    const dx = p1.x - p0.x, dy = p1.y - p0.y;
    const dist = Math.hypot(dx, dy);
    const d = dist / r;
    const dth = mod2pi(p1.th - p0.th);
    if (d < 1e-9 && Math.min(dth, TAU - dth) < 1e-9) {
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

  function sampleDubins2D(p0, path, s) {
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

  // Exact analytical pitch-limit and optional airspace altitude check for a
  // vertical 2D Dubins CSC path Dv in (s_h, z, gamma) (Vana et al., ICRA 2020).
  function isVerticalFeasible(vpath, z0, g0, g1, gMin, gMax, zFloor, zCeil) {
    if (!vpath) return false;
    const w = vpath.word;
    if (w === 'LRL' || w === 'RLR') return false;
    if (vpath.t > Math.PI - 1e-6 || vpath.q > Math.PI - 1e-6) return false;
    if (g0 < gMin - 1e-7 || g0 > gMax + 1e-7) return false;

    const rv = vpath.r;
    const sgn0 = w[0] === 'L' ? 1 : -1;
    const gMid = g0 + sgn0 * vpath.t;
    if (gMid < gMin - 1e-7 || gMid > gMax + 1e-7) return false;

    const sgn2 = w[2] === 'L' ? 1 : -1;
    const gEnd = gMid + sgn2 * vpath.q;
    if (Math.abs(gEnd - g1) > 1e-4) return false;

    if (zFloor !== undefined || zCeil !== undefined) {
      let z = z0;
      let g = g0;
      const params = [vpath.t, vpath.p, vpath.q];
      for (let i = 0; i < 3; i++) {
        const letter = w[i];
        const param = params[i];
        if (letter === 'S') {
          z += param * rv * Math.sin(g);
        } else {
          const sgn = letter === 'L' ? 1 : -1;
          const gNext = g + sgn * param;
          if (zFloor !== undefined && g < 0 && gNext > 0) {
            const zExt = z - sgn * rv * (1.0 - Math.cos(g));
            if (zExt < zFloor) return false;
          }
          if (zCeil !== undefined && g > 0 && gNext < 0) {
            const zExt = z - sgn * rv * (1.0 - Math.cos(g));
            if (zExt > zCeil) return false;
          }
          z -= sgn * rv * (Math.cos(gNext) - Math.cos(g));
          g = gNext;
        }
        if (zFloor !== undefined && z < zFloor) return false;
        if (zCeil !== undefined && z > zCeil) return false;
      }
    }
    return true;
  }

  // Exact Vana, Alves Neto, Faigl, and Macharet (ICRA 2020) Algorithm 2:
  // decoupled horizontal/vertical 2D Dubins paths with continuous local
  // hill-climbing optimization of the horizontal turning radius rho_h > rho_min.
  function dubins3D(q0, q1, rhoMin, gMin, gMax, zFloor, zCeil, tol) {
    const dz = q1.z - q0.z;
    if (Math.abs(dz) < 1e-9 && Math.abs(q0.gam) < 1e-9 && Math.abs(q1.gam) < 1e-9) {
      if (zFloor !== undefined && q0.z < zFloor) return null;
      if (zCeil !== undefined && q0.z > zCeil) return null;
      const hpath = dubins2D(
        { x: q0.x, y: q0.y, th: q0.psi },
        { x: q1.x, y: q1.y, th: q1.psi },
        rhoMin
      );
      if (!hpath) return null;
      return {
        hpath,
        vpath: { word: 'LSL', t: 0, p: hpath.length, q: 0, length: hpath.length, r: 1 },
        rh: rhoMin,
        rv: Infinity,
        length: hpath.length,
        isFlat: true,
      };
    }

    const p0xy = { x: q0.x, y: q0.y, th: q0.psi };
    const p1xy = { x: q1.x, y: q1.y, th: q1.psi };
    const p0sz = { x: 0.0, y: q0.z, th: q0.gam };
    const invRho2 = 1.0 / (rhoMin * rhoMin);
    const epsTol = tol !== undefined ? tol : 1e-7;

    function decoupled(b) {
      if (b <= 1.0 + 1e-12) return null;
      const rh = rhoMin * b;
      const diff = invRho2 - 1.0 / (rh * rh);
      if (diff <= 0) return null;
      const rv = 1.0 / Math.sqrt(diff);
      const hpath = dubins2D(p0xy, p1xy, rh);
      if (!hpath) return null;
      const vpath = dubins2D(p0sz, { x: hpath.length, y: q1.z, th: q1.gam }, rv);
      if (!isVerticalFeasible(vpath, q0.z, q0.gam, q1.gam, gMin, gMax, zFloor, zCeil)) {
        return null;
      }
      return { hpath, vpath, rh, rv, loops: 0, length: vpath.length, isFlat: false };
    }

    // Step 1: double b = rho_h / rho_min until a feasible vertical CSC path exists
    let b = 2.0;
    let best = decoupled(b);
    let iter = 0;
    while (!best && iter < 24) {
      b *= 2.0;
      best = decoupled(b);
      iter++;
    }

    // Fallback for collinear head-to-tail steep climb/descent where L(Dh) = dxy
    // is invariant to rh: prepend minimal full horizontal circle(s) of radius rh
    // (preserving C1 smoothness, kappa <= 1/rhoMin, and pitch bounds).
    if (!best) {
      const rh = 2.0 * rhoMin;
      const rv = 1.0 / Math.sqrt(invRho2 - 1.0 / (rh * rh));
      const hpath = dubins2D(p0xy, p1xy, rh);
      if (hpath) {
        for (let loops = 1; loops <= 16; loops++) {
          const sh = hpath.length + loops * TAU * rh;
          const vpath = dubins2D(p0sz, { x: sh, y: q1.z, th: q1.gam }, rv);
          if (isVerticalFeasible(vpath, q0.z, q0.gam, q1.gam, gMin, gMax, zFloor, zCeil)) {
            best = { hpath, vpath, rh, rv, loops, length: vpath.length, isFlat: false };
            break;
          }
        }
      }
      return best;
    }

    // Step 2: hill-climbing local optimization of b (Vana 2020, Alg. 2 lines 6-15)
    let delta = 0.1;
    iter = 0;
    while (Math.abs(delta) > epsTol && iter < 400) {
      const c = Math.max(1.0 + 1e-9, b + delta);
      const cand = decoupled(c);
      if (cand && cand.length < best.length) {
        best = cand;
        b = c;
        delta *= 2.0;
      } else {
        delta *= -0.1;
      }
      iter++;
    }

    return best;
  }

  function sampleDubins3D(q0, path3d, step) {
    const ds = step || 8.0;
    const hpath = path3d.hpath;
    if (path3d.isFlat) {
      const n = Math.max(6, Math.ceil(hpath.length / ds));
      const pts = [];
      for (let m = 0; m <= n; m++) {
        const s = hpath.length * m / n;
        const hp = sampleDubins2D({ x: q0.x, y: q0.y, th: q0.psi }, hpath, s);
        pts.push({ x: hp.x, y: hp.y, z: q0.z, psi: hp.th, gam: 0.0, s });
      }
      return pts;
    }

    const vpath = path3d.vpath;
    const rh = path3d.rh;
    const loops = path3d.loops || 0;
    const loopLen = loops * TAU * rh;
    const loopDir = hpath.word[0] === 'L' ? 1.0 : -1.0;
    const n = Math.max(8, Math.ceil(vpath.length / ds));
    const pts = [];
    for (let m = 0; m <= n; m++) {
      const sv = vpath.length * m / n;
      const vp = sampleDubins2D({ x: 0, y: q0.z, th: q0.gam }, vpath, sv);
      const gam = wrapPi(vp.th);
      let x, y, psi;
      if (loops > 0 && vp.x <= loopLen) {
        const ang = q0.psi + loopDir * vp.x / rh;
        x = q0.x + loopDir * rh * (Math.sin(ang) - Math.sin(q0.psi));
        y = q0.y - loopDir * rh * (Math.cos(ang) - Math.cos(q0.psi));
        psi = mod2pi(ang);
      } else {
        const hp = sampleDubins2D({ x: q0.x, y: q0.y, th: q0.psi }, hpath, vp.x - loopLen);
        x = hp.x; y = hp.y; psi = hp.th;
      }
      pts.push({ x, y, z: vp.y, psi, gam, s: sv });
    }
    return pts;
  }

  // Hague et al. (2026), Eq. (19): modified Euclidean lower bound D_hat(q_i, q_j) <= D(q_i, q_j)
  function modifiedEuclideanDist(p0, p1, gMin, gMax) {
    const dx = p1.x - p0.x, dy = p1.y - p0.y, dz = p1.z - p0.z;
    const eucl = Math.sqrt(dx * dx + dy * dy + dz * dz);
    if (Math.abs(dz) < 1e-12) return eucl;
    const gLim = dz > 0 ? gMax : Math.abs(gMin);
    return Math.max(Math.abs(dz) / Math.sin(gLim), eucl);
  }

  // Exact 3D line-segment vs. axis-aligned building box intersection
  function segmentHitsBox3D(p0, p1, b) {
    const dx = p1.x - p0.x, dy = p1.y - p0.y, dz = p1.z - p0.z;
    let tmin = 0, tmax = 1;
    const axes = [
      [p0.x, dx, b.x0, b.x1],
      [p0.y, dy, b.y0, b.y1],
      [p0.z, dz, 0.0, b.h],
    ];
    for (let i = 0; i < 3; i++) {
      const orig = axes[i][0], delta = axes[i][1], lo = axes[i][2], hi = axes[i][3];
      if (Math.abs(delta) < 1e-12) {
        if (orig < lo || orig > hi) return false;
      } else {
        let t1 = (lo - orig) / delta;
        let t2 = (hi - orig) / delta;
        if (t1 > t2) { const tmp = t1; t1 = t2; t2 = tmp; }
        if (t1 > tmin) tmin = t1;
        if (t2 < tmax) tmax = t2;
        if (tmin > tmax) return false;
      }
    }
    return tmax >= 1e-6 && tmin <= 1.0 - 1e-6;
  }

  function rayHitsBox2D(ox, oy, ux, uy, b) {
    let tmin = -Infinity, tmax = Infinity;
    if (Math.abs(ux) < 1e-12) {
      if (ox < b.x0 || ox > b.x1) return null;
    } else {
      let t1 = (b.x0 - ox) / ux;
      let t2 = (b.x1 - ox) / ux;
      if (t1 > t2) { const tmp = t1; t1 = t2; t2 = tmp; }
      if (t1 > tmin) tmin = t1;
      if (t2 < tmax) tmax = t2;
    }
    if (Math.abs(uy) < 1e-12) {
      if (oy < b.y0 || oy > b.y1) return null;
    } else {
      let t1 = (b.y0 - oy) / uy;
      let t2 = (b.y1 - oy) / uy;
      if (t1 > t2) { const tmp = t1; t1 = t2; t2 = tmp; }
      if (t1 > tmin) tmin = t1;
      if (t2 < tmax) tmax = t2;
    }
    if (tmax < 1e-6 || tmin > tmax) return null;
    return { enter: Math.max(0, tmin), exit: tmax };
  }

  function visibilityRadius(target, z, dMax, hView, camera, fovHalf) {
    const dz = z - target.z;
    if (dz < hView - 1e-9 || dz > dMax + 1e-9) return 0;
    const rSphere = Math.sqrt(Math.max(0, dMax * dMax - dz * dz));
    if (camera === 'downward') return Math.min(rSphere, dz * Math.tan(fovHalf));
    return rSphere;
  }

  function pointInVisibility(g, target, buildings, zMin, zMax, dMax, hView, camera, fovHalf) {
    if (g.z < zMin - 1e-9 || g.z > zMax + 1e-9) return false;
    const dz = g.z - target.z;
    if (dz < hView - 1e-9) return false;
    const dist = Math.sqrt((g.x - target.x) ** 2 + (g.y - target.y) ** 2 + dz * dz);
    if (dist > dMax + 1e-9) return false;
    if (camera === 'downward') {
      if (Math.hypot(g.x - target.x, g.y - target.y) > dz * Math.tan(fovHalf) + 1e-9) return false;
    }
    for (let i = 0; i < buildings.length; i++) {
      const b = buildings[i];
      if (b.h <= target.z + 1e-6) continue;
      if (segmentHitsBox3D(target, g, b)) return false;
    }
    return true;
  }

  // Exact horizontal slice of a target's 3D LOS visibility volume at altitude z.
  function computeVisibilitySlice(target, z, buildings, zMin, zMax, dMax, hView, camera, fovHalf, nAz) {
    if (z < zMin - 1e-9 || z > zMax + 1e-9) return [];
    const rMax = visibilityRadius(target, z, dMax, hView, camera, fovHalf);
    if (rMax <= 1e-6) return [];
    const dz = z - target.z;
    const count = nAz || 96;

    const angles = [];
    for (let i = 0; i < count; i++) angles.push(TAU * i / count);

    const bList = buildings || [];
    for (let bi = 0; bi < bList.length; bi++) {
      const b = bList[bi];
      if (b.h <= target.z + 1e-6) continue;
      const corners = [
        [b.x0, b.y0], [b.x1, b.y0], [b.x1, b.y1], [b.x0, b.y1],
      ];
      for (let ci = 0; ci < 4; ci++) {
        const dx = corners[ci][0] - target.x;
        const dy = corners[ci][1] - target.y;
        if (dx * dx + dy * dy < 1e-6) continue;
        const a = mod2pi(Math.atan2(dy, dx));
        angles.push(mod2pi(a - 2e-4), a, mod2pi(a + 2e-4));
      }
    }
    angles.sort((a, b) => a - b);

    const uniq = [];
    for (let i = 0; i < angles.length; i++) {
      if (!uniq.length || angles[i] - uniq[uniq.length - 1] > 1e-5) uniq.push(angles[i]);
    }
    if (uniq.length > 1 && TAU - uniq[uniq.length - 1] + uniq[0] < 1e-5) uniq.pop();

    const poly = [];
    for (let i = 0; i < uniq.length; i++) {
      const phi = uniq[i];
      const ux = Math.cos(phi), uy = Math.sin(phi);
      let r = rMax;
      for (let bi = 0; bi < bList.length; bi++) {
        const b = bList[bi];
        if (b.h <= target.z + 1e-6) continue;
        const hit = rayHitsBox2D(target.x, target.y, ux, uy, b);
        if (!hit) continue;
        if (hit.enter <= 1e-6) { r = 0; break; }
        const rBlock = hit.enter * dz / (b.h - target.z);
        if (rBlock < r) r = rBlock;
      }
      poly.push({
        x: target.x + r * ux,
        y: target.y + r * uy,
        z,
        r,
        phi,
      });
    }
    return poly;
  }

  function polygonArea(poly) {
    if (!poly || poly.length < 3) return 0;
    let sum = 0;
    for (let i = 0; i < poly.length; i++) {
      const a = poly[i], b = poly[(i + 1) % poly.length];
      sum += a.x * b.y - b.x * a.y;
    }
    return 0.5 * Math.abs(sum);
  }

  function polygonPerimeter(poly) {
    if (!poly || poly.length < 2) return 0;
    let perim = 0;
    for (let i = 0; i < poly.length; i++) {
      const a = poly[i], b = poly[(i + 1) % poly.length];
      perim += Math.hypot(b.x - a.x, b.y - a.y);
    }
    return perim;
  }

  function pointInPoly2D(px, py, poly) {
    let inside = false;
    for (let i = 0, j = poly.length - 1; i < poly.length; j = i++) {
      const xi = poly[i].x, yi = poly[i].y;
      const xj = poly[j].x, yj = poly[j].y;
      const intersect = ((yi > py) !== (yj > py)) &&
        (px < (xj - xi) * (py - yi) / ((yj - yi) || 1e-12) + xi);
      if (intersect) inside = !inside;
    }
    return inside;
  }

  // Exact minimum positive ray-polygon intersection distance (Hague et al. 2026,
  // Algorithm 6 line 8: intersectSegmentPolygon). For a point strictly inside a
  // simple polygon, the ray stays inside the polygon for all s in [0, dExit).
  function rayPolygonExitDist(ox, oy, ux, uy, poly) {
    let minT = Infinity;
    const m = poly.length;
    for (let i = 0; i < m; i++) {
      const a = poly[i], b = poly[(i + 1) % m];
      const ex = b.x - a.x, ey = b.y - a.y;
      const denom = ux * ey - uy * ex;
      if (Math.abs(denom) < 1e-12) continue;
      const rx = a.x - ox, ry = a.y - oy;
      const t = (rx * ey - ry * ex) / denom;
      if (t <= 1e-7 || t >= minT) continue;
      const u = (rx * uy - ry * ux) / denom;
      if (u >= -1e-7 && u <= 1.0 + 1e-7) {
        minT = t;
      }
    }
    return minT === Infinity ? 0.0 : minT;
  }

  // Dwell length per Hague et al. (2026), Eqs. (20)-(21):
  // gimballed camera multiplies dwell by nVol; fixed downward camera keeps 1x.
  function dwellDistanceForClique(dDwell, nVol, camera) {
    if (dDwell <= 1e-6) return 0.0;
    return camera === 'gimballed' ? dDwell * nVol : dDwell;
  }

  // Exact Algorithm 6 (DwellHeadings) over one or more horizontal visibility
  // polygons (single volume or intersection clique). Casts nRays rays over
  // [psi0, psi0 + pi] and computes exact minimum exit distance across all
  // polygons in polys, then distributes nPsi headings uniformly across valid
  // contiguous intervals.
  function dwellHeadings(pt, psi0, polys, lDwell, nPsi, nRays) {
    const rays = nRays || 72;
    const intervals = [];
    let startAng = null;
    let prevAng = null;
    for (let r = 0; r < rays; r++) {
      const psi = psi0 + Math.PI * r / (rays - 1);
      const ux = Math.cos(psi), uy = Math.sin(psi);
      let dExit = Infinity;
      for (let pi = 0; pi < polys.length; pi++) {
        const d = rayPolygonExitDist(pt.x, pt.y, ux, uy, polys[pi]);
        if (d < dExit) dExit = d;
      }
      const ok = dExit >= lDwell + 1e-3;
      if (ok && startAng === null) startAng = psi;
      else if (!ok && startAng !== null) {
        intervals.push([startAng, prevAng]);
        startAng = null;
      }
      prevAng = psi;
    }
    if (startAng !== null) intervals.push([startAng, prevAng]);
    if (!intervals.length) return [];

    let totalRange = 0;
    for (let i = 0; i < intervals.length; i++) {
      totalRange += Math.max(0, intervals[i][1] - intervals[i][0]);
    }
    const out = [];
    if (totalRange < 1e-6 || nPsi <= 1) {
      out.push(mod2pi(0.5 * (intervals[0][0] + intervals[0][1])));
      return out;
    }
    const dTheta = totalRange / (nPsi - 1);
    let theta = intervals[0][0];
    let idx = 0;
    while (idx < intervals.length && out.length < nPsi) {
      const cand = Math.min(theta, intervals[idx][1]);
      out.push(mod2pi(cand));
      theta += dTheta;
      while (idx < intervals.length && theta > intervals[idx][1] + 1e-6) {
        const overshoot = theta - intervals[idx][1];
        idx++;
        if (idx < intervals.length) {
          theta = intervals[idx][0] + overshoot;
        }
      }
    }
    return out;
  }

  // Uniform arc-length sampling along a CCW polygon boundary, inset slightly
  // along the inward edge normal so each sample lies strictly inside the polygon.
  function samplePolygonPerimeter(poly, nPts, inset, phaseOffset) {
    const eps = inset !== undefined ? inset : 0.35;
    const phase = phaseOffset !== undefined ? ((phaseOffset % 1) + 1) % 1 : 0.0;
    if (!poly || poly.length < 3) return [];
    const m = poly.length;
    const segLens = new Array(m);
    let total = 0;
    for (let i = 0; i < m; i++) {
      const a = poly[i], b = poly[(i + 1) % m];
      const L = Math.hypot(b.x - a.x, b.y - a.y);
      segLens[i] = L;
      total += L;
    }
    if (total < 1e-3) return [];

    // Signed area to ensure inward normal points inside
    let sArea = 0;
    for (let i = 0; i < m; i++) {
      const a = poly[i], b = poly[(i + 1) % m];
      sArea += a.x * b.y - b.x * a.y;
    }
    const ccw = sArea >= 0 ? 1 : -1;

    const fracs = [];
    for (let k = 0; k < nPts; k++) {
      fracs.push((phase + k / nPts) % 1.0);
    }
    fracs.sort((a, b) => a - b);

    const out = [];
    let segIdx = 0;
    let acc = 0;
    for (let k = 0; k < nPts; k++) {
      const sTarget = total * fracs[k];
      while (segIdx < m - 1 && acc + segLens[segIdx] < sTarget - 1e-9) {
        acc += segLens[segIdx];
        segIdx++;
      }
      const L = segLens[segIdx];
      const frac = L > 1e-9 ? Math.max(0, Math.min(1, (sTarget - acc) / L)) : 0;
      const a = poly[segIdx], b = poly[(segIdx + 1) % m];
      const bx = a.x + frac * (b.x - a.x);
      const by = a.y + frac * (b.y - a.y);
      const tx = L > 1e-9 ? (b.x - a.x) / L : 1;
      const ty = L > 1e-9 ? (b.y - a.y) / L : 0;
      // Inward normal for CCW polygon is (-ty, tx)
      const nx = -ccw * ty, ny = ccw * tx;
      const psiTan = mod2pi(Math.atan2(ccw * ty, ccw * tx));
      out.push({
        x: bx + eps * nx,
        y: by + eps * ny,
        z: a.z,
        psiTan,
      });
    }
    return out;
  }

  function dwellSegmentVisibleForTargets(pIn, psi, lDwell, targetList, buildings, zMin, zMax, dMax, hView, camera, fovHalf) {
    const ct = Math.cos(psi), st = Math.sin(psi);
    const nChk = Math.max(8, Math.ceil(lDwell / 8.0));
    for (let k = 0; k <= nChk; k++) {
      const d = lDwell * k / nChk;
      const pt = { x: pIn.x + d * ct, y: pIn.y + d * st, z: pIn.z };
      for (let ti = 0; ti < targetList.length; ti++) {
        if (!pointInVisibility(pt, targetList[ti], buildings, zMin, zMax, dMax, hView, camera, fovHalf)) {
          return false;
        }
      }
    }
    return true;
  }

  // Compute the exact horizontal intersection polygon of a clique of targets at altitude z.
  // Returns { poly, polys, area, diag } or null if empty.
  function computeCliqueSlice(clique, z, targets, buildings, zMin, zMax, dMax, hView, camera, fovHalf) {
    const polys = [];
    let xLo = -Infinity, xHi = Infinity, yLo = -Infinity, yHi = Infinity;
    for (let i = 0; i < clique.length; i++) {
      const t = targets[clique[i]];
      const r = visibilityRadius(t, z, dMax, hView, camera, fovHalf);
      if (r <= 1.0) return null;
      xLo = Math.max(xLo, t.x - r);
      xHi = Math.min(xHi, t.x + r);
      yLo = Math.max(yLo, t.y - r);
      yHi = Math.min(yHi, t.y + r);
      if (xLo >= xHi - 1e-3 || yLo >= yHi - 1e-3) return null;
      const poly = computeVisibilitySlice(t, z, buildings, zMin, zMax, dMax, hView, camera, fovHalf, 72);
      if (poly.length < 3 || polygonArea(poly) < 1.0) return null;
      polys.push(poly);
    }

    // Find an interior seed and tight bounding box of the intersection on a 18x18 grid
    const N = 18;
    let sumX = 0, sumY = 0, cnt = 0;
    let bxMin = Infinity, bxMax = -Infinity, byMin = Infinity, byMax = -Infinity;
    const cTargets = clique.map((idx) => targets[idx]);
    let bestSeed = null;
    let bestMargin = -1;
    for (let ix = 0; ix < N; ix++) {
      const gx = xLo + (xHi - xLo) * (ix + 0.5) / N;
      for (let iy = 0; iy < N; iy++) {
        const gy = yLo + (yHi - yLo) * (iy + 0.5) / N;
        const pt = { x: gx, y: gy, z };
        let ok = true;
        for (let ci = 0; ci < cTargets.length; ci++) {
          if (!pointInVisibility(pt, cTargets[ci], buildings, zMin, zMax, dMax, hView, camera, fovHalf)) {
            ok = false;
            break;
          }
        }
        if (ok) {
          sumX += gx; sumY += gy; cnt++;
          if (gx < bxMin) bxMin = gx;
          if (gx > bxMax) bxMax = gx;
          if (gy < byMin) byMin = gy;
          if (gy > byMax) byMax = gy;
          // Prefer a well-centered seed with large minimum distance to all polygon boundaries
          let margin = Infinity;
          for (let pi = 0; pi < polys.length; pi++) {
            const d0 = rayPolygonExitDist(gx, gy, 1, 0, polys[pi]);
            const d1 = rayPolygonExitDist(gx, gy, -1, 0, polys[pi]);
            const d2 = rayPolygonExitDist(gx, gy, 0, 1, polys[pi]);
            const d3 = rayPolygonExitDist(gx, gy, 0, -1, polys[pi]);
            margin = Math.min(margin, d0, d1, d2, d3);
          }
          if (margin > bestMargin) {
            bestMargin = margin;
            bestSeed = { x: gx, y: gy };
          }
        }
      }
    }
    if (!cnt || !bestSeed) return null;

    // Trace star-shaped boundary around bestSeed using exact minimum exit across all polygons
    const cx = bestSeed.x, cy = bestSeed.y;
    const nAz = 64;
    const interPoly = [];
    for (let k = 0; k < nAz; k++) {
      const phi = TAU * k / nAz;
      const ux = Math.cos(phi), uy = Math.sin(phi);
      let dMin = Infinity;
      for (let pi = 0; pi < polys.length; pi++) {
        const d = rayPolygonExitDist(cx, cy, ux, uy, polys[pi]);
        if (d < dMin) dMin = d;
      }
      if (!isFinite(dMin)) dMin = 0;
      interPoly.push({ x: cx + dMin * ux, y: cy + dMin * uy, z, phi, r: dMin });
    }
    const area = polygonArea(interPoly);
    if (area < 1.0) return null;
    // Update exact bounding box from traced boundary
    for (let k = 0; k < interPoly.length; k++) {
      if (interPoly[k].x < bxMin) bxMin = interPoly[k].x;
      if (interPoly[k].x > bxMax) bxMax = interPoly[k].x;
      if (interPoly[k].y < byMin) byMin = interPoly[k].y;
      if (interPoly[k].y > byMax) byMax = interPoly[k].y;
    }
    const diag = Math.hypot(bxMax - bxMin, byMax - byMin);
    return { poly: interPoly, polys, area, diag, center: { x: cx, y: cy, z } };
  }

  // Exact Algorithm 7 (findCliques) from Hague et al. (2026), Sec. VI.B:
  // proximity-based necessary conditions (d <= 2 d_max, 2r >= d_dwell(2)),
  // pairwise intersection test, clique enumeration up to nCliques = 3,
  // and bounding-box dwell feasibility screening.
  function findCliques(targets, buildings, zMin, zMax, dMax, hView, camera, fovHalf, dDwell, maxCliqueSize) {
    const n = targets.length;
    const maxK = maxCliqueSize || 3;
    const adj = Array.from({ length: n }, () => new Set());
    const d2Req = dwellDistanceForClique(dDwell, 2, camera);

    // Pairwise necessary condition + horizontal slice intersection check
    for (let i = 0; i < n - 1; i++) {
      for (let j = i + 1; j < n; j++) {
        const pi = targets[i], pj = targets[j];
        const d = Math.hypot(pj.x - pi.x, pj.y - pi.y, pj.z - pi.z);
        const l = 0.5 * d;
        if (d > 2.0 * dMax - 1e-3) continue;
        const rCap = Math.sqrt(Math.max(0, dMax * dMax - l * l));
        if (2.0 * rCap < d2Req - 1e-3) continue;

        const zLo = Math.max(zMin, pi.z + hView, pj.z + hView);
        const zHi = Math.min(zMax, pi.z + dMax - 1.5, pj.z + dMax - 1.5);
        if (zHi < zLo - 1e-3) continue;

        // Scan 7 altitudes across [zLo, zHi] to test non-empty overlap and bbox diagonal
        let pairOk = false;
        const nScan = 7;
        for (let s = 0; s < nScan; s++) {
          const z = nScan > 1 ? zLo + (zHi - zLo) * s / (nScan - 1) : zLo;
          const sl = computeCliqueSlice([i, j], z, targets, buildings, zMin, zMax, dMax, hView, camera, fovHalf);
          if (sl && sl.diag >= d2Req + 1e-3) {
            pairOk = true;
            break;
          }
        }
        if (pairOk) {
          adj[i].add(j);
          adj[j].add(i);
        }
      }
    }

    // Enumerate 2-cliques and (up to maxK)-cliques
    const rawCliques = [];
    for (let i = 0; i < n; i++) {
      for (let j = i + 1; j < n; j++) {
        if (!adj[i].has(j)) continue;
        rawCliques.push([i, j]);
        if (maxK >= 3) {
          for (let k = j + 1; k < n; k++) {
            if (adj[i].has(k) && adj[j].has(k)) {
              rawCliques.push([i, j, k]);
            }
          }
        }
      }
    }

    // Verify each clique's full altitude interval [zLo, zHi] and bounding-box condition (Alg. 7 line 23)
    const validCliques = [];
    for (let ci = 0; ci < rawCliques.length; ci++) {
      const c = rawCliques[ci];
      const lReq = dwellDistanceForClique(dDwell, c.length, camera);
      let zLo = zMin, zHi = zMax;
      for (let k = 0; k < c.length; k++) {
        zLo = Math.max(zLo, targets[c[k]].z + hView);
        zHi = Math.min(zHi, targets[c[k]].z + dMax - 1.5);
      }
      if (zHi < zLo - 1e-3) continue;
      let firstZ = null, lastZ = null, bestZ = null, bestArea = -1;
      const nScan = 9;
      for (let s = 0; s < nScan; s++) {
        const z = nScan > 1 ? zLo + (zHi - zLo) * s / (nScan - 1) : zLo;
        const sl = computeCliqueSlice(c, z, targets, buildings, zMin, zMax, dMax, hView, camera, fovHalf);
        if (sl && sl.diag >= lReq + 1e-3) {
          if (firstZ === null) firstZ = z;
          lastZ = z;
          if (sl.area > bestArea) {
            bestArea = sl.area;
            bestZ = z;
          }
        }
      }
      if (firstZ !== null) {
        let mask = 0;
        for (let k = 0; k < c.length; k++) mask |= (1 << c[k]);
        validCliques.push({
          targets: c,
          mask,
          zLo: firstZ,
          zHi: lastZ,
          bestZ,
          lDwell: lReq,
        });
      }
    }
    return validCliques;
  }

  // Hague et al. (2026), Sec. IV.B, Eq. (18): constant altitude maximizing the
  // sum of horizontal LOS visibility polygon areas across all targets.
  function optimalCommonAltitude(targets, buildings, zMin, zMax, dMax, hView, camera, fovHalf) {
    let lo = zMin;
    let hi = zMax;
    for (let i = 0; i < targets.length; i++) {
      lo = Math.max(lo, targets[i].z + hView);
      hi = Math.min(hi, targets[i].z + dMax - 1.0);
    }
    if (hi < lo - 1e-6) return null;
    const span = Math.max(0, hi - lo);
    const pad = Math.min(1.0, 0.02 * span);
    const zStart = lo + pad;
    const zEnd = Math.max(zStart, hi - pad);
    const nSlice = 32;
    let bestZ = null;
    let bestArea = -1;
    for (let s = 0; s < nSlice; s++) {
      const z = nSlice > 1 ? zStart + (zEnd - zStart) * s / (nSlice - 1) : zStart;
      let totalA = 0;
      let allOk = true;
      for (let i = 0; i < targets.length; i++) {
        const poly = computeVisibilitySlice(targets[i], z, buildings, zMin, zMax, dMax, hView, camera, fovHalf, 48);
        const area = polygonArea(poly);
        if (area < 1.0) { allOk = false; break; }
        totalA += area;
      }
      if (allOk && totalA > bestArea) {
        bestArea = totalA;
        bestZ = z;
      }
    }
    return bestZ !== null ? { z: bestZ, area: bestArea, zLo: lo, zHi: hi } : null;
  }

  // Sample entry poses or exact Algorithm 6 straight-and-level dwell chords on
  // a horizontal slice polygon (single target or intersection clique).
  function sampleSliceForClique(clique, poly, polys, z, targets, buildings, zMin, zMax, dMax, hView, camera, fovHalf, nPts, nPsi, lDwell, phaseOffset) {
    if (!poly || poly.length < 3 || polygonArea(poly) < 1.0) return [];
    const targetList = clique.map((idx) => targets[idx]);
    const perimPts = samplePolygonPerimeter(poly, nPts, 0.35, phaseOffset);
    const poses = [];
    let visitsMask = 0;
    for (let k = 0; k < clique.length; k++) visitsMask |= (1 << clique[k]);

    if (lDwell <= 1e-6) {
      for (let m = 0; m < perimPts.length; m++) {
        const pt = perimPts[m];
        let ok = true;
        for (let ti = 0; ti < targetList.length; ti++) {
          if (!pointInVisibility(pt, targetList[ti], buildings, zMin, zMax, dMax, hView, camera, fovHalf)) {
            ok = false;
            break;
          }
        }
        if (!ok) continue;
        for (let j = 0; j < nPsi; j++) {
          const psi = nPsi > 1 ? mod2pi(pt.psiTan + j * Math.PI / (nPsi - 1)) : mod2pi(pt.psiTan + 0.5 * Math.PI);
          const p = { x: pt.x, y: pt.y, z: pt.z, psi, gam: 0.0 };
          poses.push({ inPose: p, outPose: p, dwellLen: 0.0, clique: clique.slice(), visitsMask });
        }
      }
    } else {
      for (let m = 0; m < perimPts.length; m++) {
        const pt = perimPts[m];
        let ok = true;
        for (let ti = 0; ti < targetList.length; ti++) {
          if (!pointInVisibility(pt, targetList[ti], buildings, zMin, zMax, dMax, hView, camera, fovHalf)) {
            ok = false;
            break;
          }
        }
        if (!ok) continue;
        const headings = dwellHeadings(pt, pt.psiTan, polys, lDwell, nPsi, 72);
        for (let a = 0; a < headings.length; a++) {
          const psi = headings[a];
          if (!dwellSegmentVisibleForTargets(pt, psi, lDwell, targetList, buildings, zMin, zMax, dMax, hView, camera, fovHalf)) {
            continue;
          }
          const pIn = { x: pt.x, y: pt.y, z: pt.z, psi, gam: 0.0 };
          const pOut = {
            x: pt.x + lDwell * Math.cos(psi),
            y: pt.y + lDwell * Math.sin(psi),
            z: pt.z,
            psi,
            gam: 0.0,
          };
          poses.push({ inPose: pIn, outPose: pOut, dwellLen: lDwell, clique: clique.slice(), visitsMask });
        }
      }

      // Fallback centered chords when the slice is narrow relative to lDwell
      if (!poses.length) {
        let cx = 0, cy = 0;
        for (let k = 0; k < poly.length; k++) { cx += poly[k].x; cy += poly[k].y; }
        cx /= poly.length; cy /= poly.length;
        const halfD = 0.5 * lDwell;
        for (let m = 0; m < 12; m++) {
          const psi = TAU * m / 12;
          const pIn = { x: cx - halfD * Math.cos(psi), y: cy - halfD * Math.sin(psi), z, psi, gam: 0.0 };
          if (dwellSegmentVisibleForTargets(pIn, psi, lDwell, targetList, buildings, zMin, zMax, dMax, hView, camera, fovHalf)) {
            poses.push({
              inPose: pIn,
              outPose: { x: cx + halfD * Math.cos(psi), y: cy + halfD * Math.sin(psi), z, psi, gam: 0.0 },
              dwellLen: lDwell,
              clique: clique.slice(),
              visitsMask,
            });
          }
        }
      }
    }
    return poses;
  }

  // Hague et al. (2026), Algorithm 3 (3D-Edge sampling):
  // samples the lowest feasible altitude slice z = z_lo + 0.01 * (z_hi - z_lo)
  // of each visibility volume (and of each valid clique if cliques are enabled).
  function sampleEdge3D(targets, cliques, buildings, zMin, zMax, dMax, hView, camera, fovHalf, nPts, nPsi, dDwell) {
    const nodes = [];
    const perTargetCounts = new Array(targets.length).fill(0);

    for (let i = 0; i < targets.length; i++) {
      const t = targets[i];
      const zLo = Math.max(zMin, t.z + hView);
      const zHi = Math.min(zMax, t.z + dMax - 1.5);
      if (zHi < zLo - 1e-6) continue;
      const zEdge = zLo + 0.01 * (zHi - zLo);
      const poly = computeVisibilitySlice(t, zEdge, buildings, zMin, zMax, dMax, hView, camera, fovHalf, 72);
      const lDwell = dwellDistanceForClique(dDwell, 1, camera);
      let s = sampleSliceForClique([i], poly, [poly], zEdge, targets, buildings, zMin, zMax, dMax, hView, camera, fovHalf, nPts, nPsi, lDwell);
      // If the lowest slice is too narrow for lDwell (e.g., downward camera cone),
      // step upward to the lowest altitude that accommodates the dwell chord.
      if (!s.length && lDwell > 1e-6) {
        for (let k = 1; k <= 8; k++) {
          const zTry = zLo + (zHi - zLo) * k / 8;
          const pTry = computeVisibilitySlice(t, zTry, buildings, zMin, zMax, dMax, hView, camera, fovHalf, 72);
          s = sampleSliceForClique([i], pTry, [pTry], zTry, targets, buildings, zMin, zMax, dMax, hView, camera, fovHalf, nPts, nPsi, lDwell);
          if (s.length) break;
        }
      }
      perTargetCounts[i] = s.length;
      for (let k = 0; k < s.length; k++) nodes.push(s[k]);
    }

    for (let ci = 0; ci < cliques.length; ci++) {
      const c = cliques[ci];
      const zEdge = c.zLo + 0.01 * Math.max(0, c.zHi - c.zLo);
      let sl = computeCliqueSlice(c.targets, zEdge, targets, buildings, zMin, zMax, dMax, hView, camera, fovHalf);
      let s = sl ? sampleSliceForClique(c.targets, sl.poly, sl.polys, zEdge, targets, buildings, zMin, zMax, dMax, hView, camera, fovHalf, Math.max(4, Math.round(nPts * 0.75)), nPsi, c.lDwell) : [];
      if (!s.length && Math.abs(c.bestZ - zEdge) > 1.0) {
        sl = computeCliqueSlice(c.targets, c.bestZ, targets, buildings, zMin, zMax, dMax, hView, camera, fovHalf);
        if (sl) {
          s = sampleSliceForClique(c.targets, sl.poly, sl.polys, c.bestZ, targets, buildings, zMin, zMax, dMax, hView, camera, fovHalf, Math.max(4, Math.round(nPts * 0.75)), nPsi, c.lDwell);
        }
      }
      for (let k = 0; k < s.length; k++) nodes.push(s[k]);
    }
    return { nodes, perTargetCounts };
  }

  // Hague et al. (2026), Algorithm 4 (Global-Weighted-Face sampling):
  // slices all visibility volumes across nSlice global altitudes and allocates
  // each volume's nPts samples proportionally to the global perimeter distribution
  // zLengths across altitudes (matching GlobalPerimeterWeightedFaceSampleStrategy).
  function sampleGlobalWeightedFace(targets, cliques, buildings, zMin, zMax, dMax, hView, camera, fovHalf, nPts, nPsi, dDwell, nSlices) {
    const totalZ = nSlices || 10;
    const zRanges = [];
    let gZMin = Infinity, gZMax = -Infinity;
    for (let i = 0; i < targets.length; i++) {
      const lo = Math.max(zMin, targets[i].z + hView);
      const hi = Math.min(zMax, targets[i].z + dMax - 1.5);
      zRanges.push([lo, hi]);
      if (hi >= lo) {
        if (lo < gZMin) gZMin = lo;
        if (hi > gZMax) gZMax = hi;
      }
    }
    if (!isFinite(gZMin) || gZMax < gZMin) return { nodes: [], perTargetCounts: new Array(targets.length).fill(0) };

    const span = Math.max(1e-3, gZMax - gZMin);
    const zStart = gZMin + 0.005 * span;
    const zEnd = gZMax - 0.005 * span;
    const zGrid = [];
    for (let s = 0; s < totalZ; s++) {
      zGrid.push(totalZ > 1 ? zStart + (zEnd - zStart) * s / (totalZ - 1) : zStart);
    }

    const zLengths = new Array(totalZ).fill(0);
    const bodySlices = targets.map((t, i) => {
      const slices = [];
      for (let s = 0; s < totalZ; s++) {
        const z = zGrid[s];
        if (z < zRanges[i][0] - 1e-6 || z > zRanges[i][1] + 1e-6) {
          slices.push({ z, poly: null });
          continue;
        }
        const poly = computeVisibilitySlice(t, z, buildings, zMin, zMax, dMax, hView, camera, fovHalf, 64);
        if (poly.length >= 3 && polygonArea(poly) >= 1.0) {
          zLengths[s] += polygonPerimeter(poly);
          slices.push({ z, poly });
        } else {
          slices.push({ z, poly: null });
        }
      }
      return slices;
    });

    const nodes = [];
    const perTargetCounts = new Array(targets.length).fill(0);
    const lDwell1 = dwellDistanceForClique(dDwell, 1, camera);

    for (let i = 0; i < targets.length; i++) {
      const lo = zRanges[i][0], hi = zRanges[i][1];
      if (hi < lo - 1e-6) continue;
      const bSpan = Math.max(0, hi - lo);
      const bMin = lo + 0.005 * bSpan;
      const bMax = hi - 0.005 * bSpan;

      // Collect in-volume slices (including exact bottom and top slices) with interpolated global weights
      const candSlices = [];
      const weights = [];
      const pBot = computeVisibilitySlice(targets[i], bMin, buildings, zMin, zMax, dMax, hView, camera, fovHalf, 64);
      if (pBot.length >= 3 && polygonArea(pBot) >= 1.0) {
        let wBot = zLengths[0];
        for (let s = 1; s < totalZ; s++) {
          if (zGrid[s] >= bMin) {
            const frac = (bMin - zGrid[s - 1]) / Math.max(1e-6, zGrid[s] - zGrid[s - 1]);
            wBot = zLengths[s - 1] + Math.max(0, Math.min(1, frac)) * (zLengths[s] - zLengths[s - 1]);
            break;
          }
        }
        candSlices.push({ z: bMin, poly: pBot });
        weights.push(Math.max(1e-3, wBot));
      }
      for (let s = 0; s < totalZ; s++) {
        if (zGrid[s] > bMin + 1.0 && zGrid[s] < bMax - 1.0 && bodySlices[i][s].poly) {
          candSlices.push(bodySlices[i][s]);
          weights.push(Math.max(1e-3, zLengths[s]));
        }
      }
      const pTop = computeVisibilitySlice(targets[i], bMax, buildings, zMin, zMax, dMax, hView, camera, fovHalf, 64);
      if (pTop.length >= 3 && polygonArea(pTop) >= 1.0 && bMax - bMin > 2.0) {
        let wTop = zLengths[totalZ - 1];
        for (let s = 1; s < totalZ; s++) {
          if (zGrid[s] >= bMax) {
            const frac = (bMax - zGrid[s - 1]) / Math.max(1e-6, zGrid[s] - zGrid[s - 1]);
            wTop = zLengths[s - 1] + Math.max(0, Math.min(1, frac)) * (zLengths[s] - zLengths[s - 1]);
            break;
          }
        }
        candSlices.push({ z: bMax, poly: pTop });
        weights.push(Math.max(1e-3, wTop));
      }

      if (!candSlices.length) continue;
      let sumW = 0;
      for (let k = 0; k < weights.length; k++) sumW += weights[k];
      const alloc = weights.map((w) => Math.floor((w / sumW) * nPts));
      const fracs = weights.map((w, k) => ({ k, f: (w / sumW) * nPts - alloc[k] }))
        .sort((a, b) => b.f - a.f);
      let assigned = alloc.reduce((a, b) => a + b, 0);
      for (let r = 0; assigned < nPts; r++, assigned++) {
        alloc[fracs[r % fracs.length].k]++;
      }

      let tNodes = [];
      for (let k = 0; k < candSlices.length; k++) {
        if (alloc[k] <= 0) continue;
        const sl = candSlices[k];
        const phase = (k * 0.61803398875 + i * 0.38196601125) % 1.0;
        const s = sampleSliceForClique([i], sl.poly, [sl.poly], sl.z, targets, buildings, zMin, zMax, dMax, hView, camera, fovHalf, alloc[k], nPsi, lDwell1, phase);
        tNodes = tNodes.concat(s);
      }
      // Fallback if allocated slices could not fit dwell chord
      if (!tNodes.length) {
        let bestSl = candSlices[0], bestA = -1;
        for (let k = 0; k < candSlices.length; k++) {
          const a = polygonArea(candSlices[k].poly);
          if (a > bestA) { bestA = a; bestSl = candSlices[k]; }
        }
        tNodes = sampleSliceForClique([i], bestSl.poly, [bestSl.poly], bestSl.z, targets, buildings, zMin, zMax, dMax, hView, camera, fovHalf, nPts, nPsi, lDwell1);
      }
      perTargetCounts[i] = tNodes.length;
      for (let k = 0; k < tNodes.length; k++) nodes.push(tNodes[k]);
    }

    // Also sample clique intersections across their feasible altitude span
    for (let ci = 0; ci < cliques.length; ci++) {
      const c = cliques[ci];
      const alts = Math.abs(c.bestZ - c.zLo) > 8.0 ? [c.zLo, c.bestZ] : [c.bestZ];
      const nEach = Math.max(3, Math.round(nPts * 0.5 / alts.length));
      for (let ai = 0; ai < alts.length; ai++) {
        const sl = computeCliqueSlice(c.targets, alts[ai], targets, buildings, zMin, zMax, dMax, hView, camera, fovHalf);
        if (!sl) continue;
        const s = sampleSliceForClique(c.targets, sl.poly, sl.polys, alts[ai], targets, buildings, zMin, zMax, dMax, hView, camera, fovHalf, nEach, nPsi, c.lDwell);
        for (let k = 0; k < s.length; k++) nodes.push(s[k]);
      }
    }

    return { nodes, perTargetCounts };
  }

  function bitCount(x) {
    let c = 0;
    while (x) { x &= x - 1; c++; }
    return c;
  }

  // Exact Held-Karp bitmask DP for Generalized TSP and Overlapping-Volume GTSP.
  // Each node u has u.visitsMask (bitmask of targets visited by u).
  // Finds the globally minimum closed tour partitioning {0, ..., n-1} across nodes.
  function solveExactOverlappingGTSP(n, nodes, edgeCostFn) {
    const M = nodes.length;
    if (M === 0 || n < 1) return null;
    const fullMask = (1 << n) - 1;

    // Group nodes by visitsMask to iterate only valid disjoint transitions
    const maskToNodes = new Map();
    const startNodes = [];
    for (let u = 0; u < M; u++) {
      const vm = nodes[u].visitsMask;
      if (!maskToNodes.has(vm)) maskToNodes.set(vm, []);
      maskToNodes.get(vm).push(u);
      if (vm & 1) startNodes.push(u);
    }
    if (!startNodes.length) return null;
    const uniqueMasks = Array.from(maskToNodes.keys());

    // Precompute pairwise edge costs for all disjoint pairs (u.visitsMask & v.visitsMask) == 0
    // (plus self-return for fullMask single-clique tours)
    const costMat = new Float64Array(M * M);
    costMat.fill(Infinity);
    for (let u = 0; u < M; u++) {
      const mu = nodes[u].visitsMask;
      for (let v = 0; v < M; v++) {
        const mv = nodes[v].visitsMask;
        if ((mu & mv) === 0 || (u === v && mu === fullMask)) {
          costMat[u * M + v] = edgeCostFn(u, v);
        }
      }
    }

    // Order all masks with bit 0 set by increasing popcount
    const masksByPop = Array.from({ length: n + 1 }, () => []);
    for (let mask = 1; mask <= fullMask; mask += 2) {
      masksByPop[bitCount(mask)].push(mask);
    }

    let bestTotal = Infinity;
    let bestPath = null;

    // Reusable flat DP arrays for each start node s0 covering target 0
    const nStates = (1 << n);
    const dp = new Float64Array(nStates * M);
    const parentNode = new Int32Array(nStates * M);
    const parentMask = new Int32Array(nStates * M);

    for (let si = 0; si < startNodes.length; si++) {
      const s0 = startNodes[si];
      const m0 = nodes[s0].visitsMask;

      // Single-clique tour covering all n targets
      if (m0 === fullMask) {
        const c = costMat[s0 * M + s0];
        if (c < bestTotal) {
          bestTotal = c;
          bestPath = [s0];
        }
        continue;
      }

      dp.fill(Infinity);
      dp[m0 * M + s0] = 0.0;
      parentNode[m0 * M + s0] = -1;
      parentMask[m0 * M + s0] = 0;

      const pop0 = bitCount(m0);
      for (let pop = pop0; pop < n; pop++) {
        const layer = masksByPop[pop];
        for (let li = 0; li < layer.length; li++) {
          const mask = layer[li];
          if ((mask & m0) !== m0) continue;
          const base = mask * M;

          // Active end nodes u at this mask
          for (let ui = 0; ui < uniqueMasks.length; ui++) {
            const um = uniqueMasks[ui];
            if ((um & mask) !== um) continue;
            if (mask === m0 && um !== m0) continue;
            const uList = maskToNodes.get(um);

            // Next disjoint cluster masks vm
            for (let vi = 0; vi < uniqueMasks.length; vi++) {
              const vm = uniqueMasks[vi];
              if ((vm & mask) !== 0) continue;
              const nextMask = mask | vm;
              const nextBase = nextMask * M;
              const vList = maskToNodes.get(vm);

              for (let a = 0; a < uList.length; a++) {
                const u = uList[a];
                if (mask === m0 && u !== s0) continue;
                const dVal = dp[base + u];
                if (!isFinite(dVal)) continue;
                const rowOff = u * M;
                for (let b = 0; b < vList.length; b++) {
                  const v = vList[b];
                  const ec = costMat[rowOff + v];
                  if (!isFinite(ec)) continue;
                  const cand = dVal + ec;
                  if (cand < dp[nextBase + v]) {
                    dp[nextBase + v] = cand;
                    parentNode[nextBase + v] = u;
                    parentMask[nextBase + v] = mask;
                  }
                }
              }
            }
          }
        }
      }

      // Close the tour back to s0
      const fullBase = fullMask * M;
      for (let u = 0; u < M; u++) {
        const dVal = dp[fullBase + u];
        if (!isFinite(dVal)) continue;
        const closeCost = costMat[u * M + s0];
        if (!isFinite(closeCost)) continue;
        const tot = dVal + closeCost;
        if (tot < bestTotal) {
          bestTotal = tot;
          const seq = [];
          let curU = u;
          let curM = fullMask;
          while (curU !== -1) {
            seq.push(curU);
            const pU = parentNode[curM * M + curU];
            const pM = parentMask[curM * M + curU];
            curU = pU;
            curM = pM;
          }
          seq.reverse();
          bestPath = seq;
        }
      }
    }

    return bestPath ? { total: bestTotal, nodeIndices: bestPath } : null;
  }

  // Fallback greedy + 2-opt order + cyclic DP for n > 7 targets (URL-shared large scenes)
  function orderMETSPGreedy(points, gMin, gMax) {
    const n = points.length;
    if (n <= 2) return points.map((_, i) => i);
    const cost = Array.from({ length: n }, (_, i) =>
      Array.from({ length: n }, (_, j) => modifiedEuclideanDist(points[i], points[j], gMin, gMax))
    );
    const unvis = new Set();
    for (let i = 1; i < n; i++) unvis.add(i);
    const order = [0];
    while (unvis.size) {
      const cur = order[order.length - 1];
      let nxt = -1, best = Infinity;
      unvis.forEach((j) => { if (cost[cur][j] < best) { best = cost[cur][j]; nxt = j; } });
      order.push(nxt);
      unvis.delete(nxt);
    }
    return order;
  }

  function solveFixedOrderCyclicDP(orderedGroups, edgeCostFn) {
    const n = orderedGroups.length;
    const g0 = orderedGroups[0];
    let bestTotal = Infinity;
    let bestSeq = null;
    for (let s0i = 0; s0i < g0.length; s0i++) {
      const s0 = g0[s0i];
      let dp = [0.0];
      let prevNodes = [s0];
      const back = [];
      for (let step = 1; step < n; step++) {
        const curNodes = orderedGroups[step];
        const newDp = new Array(curNodes.length).fill(Infinity);
        const ch = new Array(curNodes.length).fill(0);
        for (let bi = 0; bi < curNodes.length; bi++) {
          const v = curNodes[bi];
          for (let ai = 0; ai < prevNodes.length; ai++) {
            const val = dp[ai] + edgeCostFn(prevNodes[ai], v);
            if (val < newDp[bi]) { newDp[bi] = val; ch[bi] = ai; }
          }
        }
        dp = newDp;
        prevNodes = curNodes;
        back.push(ch);
      }
      for (let ai = 0; ai < prevNodes.length; ai++) {
        const tot = dp[ai] + edgeCostFn(prevNodes[ai], s0);
        if (tot < bestTotal) {
          bestTotal = tot;
          const idxs = [ai];
          for (let b = back.length - 1; b >= 0; b--) idxs.push(back[b][idxs[idxs.length - 1]]);
          idxs.reverse();
          bestSeq = idxs.map((ci, k) => (k === 0 ? s0 : orderedGroups[k][ci]));
        }
      }
    }
    return bestSeq ? { total: bestTotal, nodeIndices: bestSeq } : null;
  }

  // Exact Algorithm 5 (Bisecting Angle Heuristic) from Hague et al. (2026), Sec. V.B
  function bisectingAngleHeuristic(vertices, rhoMin, gMin, gMax, zMin, zMax) {
    const n = vertices.length;
    const clampBoundaryPitch = (z, gam) => {
      let g = Math.max(gMin, Math.min(gMax, gam));
      if (zMin !== undefined && z <= zMin + 1.0) g = 0.0;
      if (zMax !== undefined && z >= zMax - 1.0) g = 0.0;
      return g;
    };

    const poses = vertices.map((vc, i) => {
      const vp = vertices[(i - 1 + n) % n];
      const vn = vertices[(i + 1) % n];
      const ux = vc.x - vp.x, uy = vc.y - vp.y, uz = vc.z - vp.z;
      const wx = vn.x - vc.x, wy = vn.y - vc.y, wz = vn.z - vc.z;
      const un = Math.sqrt(ux * ux + uy * uy + uz * uz) || 1;
      const wn = Math.sqrt(wx * wx + wy * wy + wz * wz) || 1;
      const bx = ux / un + wx / wn, by = uy / un + wy / wn, bz = uz / un + wz / wn;
      const bn = Math.hypot(bx, by);
      let psi, gam;
      if (bn < 1e-9) { psi = mod2pi(Math.atan2(wy, wx)); gam = 0; }
      else { psi = mod2pi(Math.atan2(by, bx)); gam = Math.atan2(bz, bn); }
      gam = clampBoundaryPitch(vc.z, gam);
      return { x: vc.x, y: vc.y, z: vc.z, psi, gam };
    });

    let i = 0;
    while (i < n) {
      const vc = vertices[i], vn = vertices[(i + 1) % n];
      const wx = vn.x - vc.x, wy = vn.y - vc.y, wz = vn.z - vc.z;
      const dist3 = Math.sqrt(wx * wx + wy * wy + wz * wz);
      const dxy = Math.hypot(wx, wy);
      if (dist3 < 4.0 * rhoMin && dxy > 1e-6) {
        const psi = mod2pi(Math.atan2(wy, wx));
        const rawGam = Math.atan2(wz, dxy);
        poses[i].psi = psi; poses[i].gam = clampBoundaryPitch(vc.z, rawGam);
        poses[(i + 1) % n].psi = psi; poses[(i + 1) % n].gam = clampBoundaryPitch(vn.z, rawGam);
        i += 2;
      } else {
        i += 1;
      }
    }
    return poses;
  }

  // Build dense altitude-versus-path-length profile and verify pitch/curvature/LOS diagnostics.
  function analyzeTour(chosen, legs, targets, buildings, rhoMin, gMin, gMax, zMin, zMax, dMax, hView, camera, fovHalf) {
    const profile = [];
    const stops = [];
    let sAcc = 0;
    let zMinTour = Infinity, zMaxTour = -Infinity;
    let pitchMin = Infinity, pitchMax = -Infinity;
    let maxPitchViolation = 0;
    let maxCurvatureRatio = 0;
    let allLosValid = true;
    const n = chosen.length;

    for (let k = 0; k < n; k++) {
      const c = chosen[k];
      const clique = c.clique;
      const targetList = clique.map((idx) => targets[idx]);
      const pIn = c.inPose, pOut = c.outPose;
      const dLen = Math.hypot(pOut.x - pIn.x, pOut.y - pIn.y, pOut.z - pIn.z);

      if (dLen > 1e-3) {
        if (!dwellSegmentVisibleForTargets(pIn, pIn.psi, dLen, targetList, buildings, zMin, zMax, dMax, hView, camera, fovHalf)) {
          allLosValid = false;
        }
        stops.push({
          targetIndex: clique[0],
          clique: clique.slice(),
          sStart: sAcc,
          sEnd: sAcc + dLen,
          z: pIn.z,
          isDwell: true,
        });
        profile.push({ s: sAcc, z: pIn.z, gam: 0, isDwell: true });
        profile.push({ s: sAcc + dLen, z: pOut.z, gam: 0, isDwell: true });
        zMinTour = Math.min(zMinTour, pIn.z, pOut.z);
        zMaxTour = Math.max(zMaxTour, pIn.z, pOut.z);
        pitchMin = Math.min(pitchMin, 0);
        pitchMax = Math.max(pitchMax, 0);
        sAcc += dLen;
      } else {
        for (let ti = 0; ti < targetList.length; ti++) {
          if (!pointInVisibility(pIn, targetList[ti], buildings, zMin, zMax, dMax, hView, camera, fovHalf)) {
            allLosValid = false;
          }
        }
        stops.push({
          targetIndex: clique[0],
          clique: clique.slice(),
          sStart: sAcc,
          sEnd: sAcc,
          z: pIn.z,
          isDwell: false,
        });
      }

      const leg = legs[k];
      if (!leg) continue;
      // Analytical worst-case curvature ratio: kappa_3D <= sqrt(cos^4(gam)/rh^2 + 1/rv^2) <= sqrt(1/rh^2 + 1/rv^2) = 1/rhoMin
      const kRatio = leg.isFlat ? (rhoMin / leg.rh) : (rhoMin * Math.hypot(1 / leg.rh, 1 / leg.rv));
      if (kRatio > maxCurvatureRatio) maxCurvatureRatio = kRatio;

      const pts = sampleDubins3D(pOut, leg, 6.0);
      for (let i = 0; i < pts.length; i++) {
        const pt = pts[i];
        if (pt.z < zMinTour) zMinTour = pt.z;
        if (pt.z > zMaxTour) zMaxTour = pt.z;
        if (pt.gam < pitchMin) pitchMin = pt.gam;
        if (pt.gam > pitchMax) pitchMax = pt.gam;
        if (pt.gam < gMin) maxPitchViolation = Math.max(maxPitchViolation, gMin - pt.gam);
        if (pt.gam > gMax) maxPitchViolation = Math.max(maxPitchViolation, pt.gam - gMax);
        if (i > 0 || !profile.length) {
          profile.push({ s: sAcc + pt.s, z: pt.z, gam: pt.gam, isDwell: false });
        }
      }
      sAcc += leg.length;
    }

    return {
      profile,
      stops,
      zMinTour,
      zMaxTour,
      zSpan: zMaxTour - zMinTour,
      pitchMinDeg: pitchMin * 180 / Math.PI,
      pitchMaxDeg: pitchMax * 180 / Math.PI,
      maxPitchViolationDeg: maxPitchViolation * 180 / Math.PI,
      maxCurvatureRatio,
      allLosValid,
    };
  }

  // Compact Nelder-Mead simplex optimizer for continuous visibility-volume pose refinement.
  function nelderMead(fn, x0, step, maxIt) {
    const d = x0.length;
    const Sx = [{ x: x0.slice(), f: fn(x0) }];
    for (let i = 0; i < d; i++) {
      const xi = x0.slice();
      xi[i] += step[i];
      Sx.push({ x: xi, f: fn(xi) });
    }
    const c = new Array(d), xr = new Array(d), xe = new Array(d), xc = new Array(d);
    for (let it = 0; it < maxIt; it++) {
      Sx.sort((a, b) => a.f - b.f);
      if (Sx[d].f - Sx[0].f < 1e-3) break;
      for (let j = 0; j < d; j++) {
        let sum = 0;
        for (let i = 0; i < d; i++) sum += Sx[i].x[j];
        c[j] = sum / d;
        xr[j] = c[j] + (c[j] - Sx[d].x[j]);
      }
      const fr = fn(xr);
      if (fr < Sx[0].f) {
        for (let j = 0; j < d; j++) xe[j] = c[j] + 2 * (xr[j] - c[j]);
        const fe = fn(xe);
        Sx[d] = fe < fr ? { x: xe.slice(), f: fe } : { x: xr.slice(), f: fr };
      } else if (fr < Sx[d - 1].f) {
        Sx[d] = { x: xr.slice(), f: fr };
      } else {
        const useR = fr < Sx[d].f;
        for (let j = 0; j < d; j++) xc[j] = c[j] + 0.5 * ((useR ? xr[j] : Sx[d].x[j]) - c[j]);
        const fc = fn(xc);
        if (fc < (useR ? fr : Sx[d].f)) {
          Sx[d] = { x: xc.slice(), f: fc };
        } else {
          for (let i = 1; i <= d; i++) {
            const xs = new Array(d);
            for (let j = 0; j < d; j++) xs[j] = Sx[0].x[j] + 0.5 * (Sx[i].x[j] - Sx[0].x[j]);
            Sx[i] = { x: xs, f: fn(xs) };
          }
        }
      }
    }
    Sx.sort((a, b) => a.f - b.f);
    return Sx[0];
  }

  // Continuous visibility-volume pose refinement for a discrete GTSP tour.
  // Optimizes each stop's pose (x, y, psi) for constant-altitude 2D tours, or
  // (x, y, z, psi [, gam]) inside the exact 3D LOS visibility volume while strictly
  // enforcing LOS visibility, full dwell-chord containment, pitch bounds, and airspace limits.
  function refineTourContinuous(chosenIn, targets, buildings, rhoMin, gMin, gMax, zMin, zMax, dMax, hView, camera, fovHalf, is2D, zOp, zFloorSafe) {
    const K = chosenIn.length;
    if (K < 1) return chosenIn;
    const stops = chosenIn.map((c) => ({
      inPose: { x: c.inPose.x, y: c.inPose.y, z: c.inPose.z, psi: c.inPose.psi, gam: c.inPose.gam },
      outPose: { x: c.outPose.x, y: c.outPose.y, z: c.outPose.z, psi: c.outPose.psi, gam: c.outPose.gam },
      dwellLen: c.dwellLen,
      clique: c.clique.slice(),
      visitsMask: c.visitsMask,
      tgts: c.clique.map((idx) => targets[idx]),
    }));

    const legFast = (p0, p1) => {
      if (is2D) {
        const l = dubins3D(p0, p1, rhoMin, gMin, gMax);
        return l ? l.length : 1e9;
      }
      const l = dubins3D(p0, p1, rhoMin, gMin, gMax, zMin - 1e-2, zMax + 1e-2, 1e-4) ||
        dubins3D(p0, p1, rhoMin, gMin, gMax, zFloorSafe, undefined, 1e-4);
      return l ? l.length : 1e9;
    };

    const stopVisible = (pIn, lD, tgts) => {
      if (lD > 1e-6) {
        return dwellSegmentVisibleForTargets(pIn, pIn.psi, lD, tgts, buildings, zMin, zMax, dMax, hView, camera, fovHalf);
      }
      for (let ti = 0; ti < tgts.length; ti++) {
        if (!pointInVisibility(pIn, tgts[ti], buildings, zMin, zMax, dMax, hView, camera, fovHalf)) return false;
      }
      return true;
    };

    if (K === 1) return stops;

    const currentTourLen = () => {
      let s = 0;
      for (let i = 0; i < K; i++) s += stops[i].dwellLen + legFast(stops[i].outPose, stops[(i + 1) % K].inPose);
      return s;
    };

    // Adaptive multi-sweep continuous optimization: keep step size large while coupled stops
    // are still sliding across wide visibility volumes / downward cones, then shrink smoothly.
    let sc = 1.0;
    let prevTourL = currentTourLen();
    for (let sw = 0; sw < 12 && sc >= 0.04; sw++) {
      let improved = false;
      for (let k = 0; k < K; k++) {
        const st = stops[k];
        const prevOut = stops[(k + K - 1) % K].outPose;
        const nextIn = stops[(k + 1) % K].inPose;
        const lD = st.dwellLen;
        const allowGam = !is2D && lD <= 1e-6;
        const zFix = is2D ? zOp : null;
        // Scale spatial step to the visibility volume size so simplex crosses wide polygons
        let zLoK = zMin, zHiK = zMax;
        for (let ti = 0; ti < st.tgts.length; ti++) {
          zLoK = Math.max(zLoK, st.tgts[ti].z + hView);
          zHiK = Math.min(zHiK, st.tgts[ti].z + dMax - 1.0);
        }
        const zSpanK = Math.max(20, zHiK - zLoK);
        const rVis = visibilityRadius(st.tgts[0], st.inPose.z, dMax, hView, camera, fovHalf) || 80;
        const baseXY = Math.max(36, Math.min(100, 0.60 * rVis));
        const baseZ = Math.max(20, Math.min(55, 0.50 * zSpanK));

        const makePoses = (x, y, z, psi, gam) => {
          const g = allowGam ? Math.max(gMin, Math.min(gMax, gam)) : 0.0;
          const pIn = { x, y, z, psi: mod2pi(psi), gam: g };
          const pOut = lD > 1e-6
            ? { x: x + lD * Math.cos(pIn.psi), y: y + lD * Math.sin(pIn.psi), z, psi: pIn.psi, gam: 0.0 }
            : pIn;
          return { pIn, pOut };
        };

        const evalStop = (v) => {
          const x = v[0], y = v[1];
          const z = is2D ? zFix : v[2];
          const psi = is2D ? v[2] : v[3];
          const gam = allowGam ? v[4] : 0.0;
          if (!is2D && (z < zMin || z > zMax)) return 1e9;
          if (allowGam && (gam < gMin || gam > gMax)) return 1e9;
          const ps = makePoses(x, y, z, psi, gam);
          if (!stopVisible(ps.pIn, lD, st.tgts)) return 1e9;
          const l1 = legFast(prevOut, ps.pIn);
          if (l1 > 1e8) return 1e9;
          const l2 = legFast(ps.pOut, nextIn);
          if (l2 > 1e8) return 1e9;
          return l1 + l2;
        };

        let curV = is2D
          ? [st.inPose.x, st.inPose.y, st.inPose.psi]
          : (allowGam ? [st.inPose.x, st.inPose.y, st.inPose.z, st.inPose.psi, st.inPose.gam]
                      : [st.inPose.x, st.inPose.y, st.inPose.z, st.inPose.psi]);
        const origF = evalStop(curV);
        let curF = origF;
        const psiIdx = is2D ? 2 : 3;

        // On coarse sweeps: try geodesic pull-in toward (prevOut, nextIn) + optimal altitude
        if (sc >= 0.45) {
          const mx = 0.5 * (prevOut.x + nextIn.x);
          const my = 0.5 * (prevOut.y + nextIn.y);
          const zWide = camera === 'downward' ? Math.min(zHiK, Math.max(zLoK, st.tgts[0].z + dMax * Math.cos(fovHalf))) : Math.max(zLoK, Math.min(zHiK, 0.5 * (prevOut.z + nextIn.z)));
          const mz = is2D ? zFix : Math.max(zLoK, Math.min(zHiK, 0.5 * (prevOut.z + nextIn.z)));
          const chordPsi = mod2pi(Math.atan2(nextIn.y - prevOut.y, nextIn.x - prevOut.x));
          const anchors = is2D
            ? [[mx, my, zFix], [0.75 * prevOut.x + 0.25 * nextIn.x, 0.75 * prevOut.y + 0.25 * nextIn.y, zFix], [0.25 * prevOut.x + 0.75 * nextIn.x, 0.25 * prevOut.y + 0.75 * nextIn.y, zFix]]
            : [[mx, my, mz], [mx, my, zWide], [0.7 * prevOut.x + 0.3 * nextIn.x, 0.7 * prevOut.y + 0.3 * nextIn.y, zWide], [0.3 * prevOut.x + 0.7 * nextIn.x, 0.3 * prevOut.y + 0.7 * nextIn.y, zWide]];
          for (let ai = 0; ai < anchors.length; ai++) {
            const ax = anchors[ai][0], ay = anchors[ai][1], az = anchors[ai][2];
            for (const alpha of [1.0, 0.7, 0.4]) {
              const tx = curV[0] + alpha * (ax - curV[0]);
              const ty = curV[1] + alpha * (ay - curV[1]);
              const tz = is2D ? zFix : (curV[2] + alpha * (az - curV[2]));
              for (const pTry of [chordPsi, curV[psiIdx]]) {
                const cand = is2D ? [tx, ty, pTry]
                  : (allowGam ? [tx, ty, tz, pTry, 0.0] : [tx, ty, tz, pTry]);
                const f = evalStop(cand);
                if (f < curF - 1e-3) { curF = f; curV = cand; improved = true; }
              }
            }
          }
        }
        // Periodic global 16-heading + bisector scan to escape heading loop traps as stops slide
        if (sw === 0 || sw === 2 || sw === 5) {
          for (let h = 0; h < 16; h++) {
            const cand = curV.slice();
            cand[psiIdx] = TAU * h / 16;
            const f = evalStop(cand);
            if (f < curF - 1e-3) { curF = f; curV = cand; improved = true; }
          }
          const bx = (curV[0] - prevOut.x) / (Math.hypot(curV[0] - prevOut.x, curV[1] - prevOut.y) || 1) +
            (nextIn.x - curV[0]) / (Math.hypot(nextIn.x - curV[0], nextIn.y - curV[1]) || 1);
          const by = (curV[1] - prevOut.y) / (Math.hypot(curV[0] - prevOut.x, curV[1] - prevOut.y) || 1) +
            (nextIn.y - curV[1]) / (Math.hypot(nextIn.x - curV[0], nextIn.y - curV[1]) || 1);
          if (Math.hypot(bx, by) > 1e-6) {
            const cand = curV.slice();
            cand[psiIdx] = mod2pi(Math.atan2(by, bx));
            const f = evalStop(cand);
            if (f < curF - 1e-3) { curF = f; curV = cand; improved = true; }
          }
          if (allowGam) {
            for (const gTry of [gMin, 0.5 * gMin, 0, 0.5 * gMax, gMax]) {
              const cand = curV.slice();
              cand[4] = gTry;
              const f = evalStop(cand);
              if (f < curF - 1e-3) { curF = f; curV = cand; improved = true; }
            }
          }
        }

        const step = is2D
          ? [baseXY * sc, baseXY * sc, 0.45 * sc]
          : (allowGam ? [baseXY * sc, baseXY * sc, baseZ * sc, 0.45 * sc, 0.18 * sc]
                      : [baseXY * sc, baseXY * sc, baseZ * sc, 0.45 * sc]);
        const r = nelderMead(evalStop, curV, step, sc >= 0.45 ? 65 : 45);
        const bestV = r.f < curF ? r.x : curV;
        const bestF = Math.min(r.f, curF);
        if (bestF < origF - 1e-3) {
          const x = bestV[0], y = bestV[1];
          const z = is2D ? zFix : bestV[2];
          const psi = is2D ? bestV[2] : bestV[3];
          const gam = allowGam ? bestV[4] : 0.0;
          const ps = makePoses(x, y, z, psi, gam);
          st.inPose = ps.pIn;
          st.outPose = ps.pOut;
          improved = true;
        }
      }
      const newTourL = currentTourLen();
      const relDrop = prevTourL > 1e-6 ? (prevTourL - newTourL) / prevTourL : 0;
      prevTourL = newTourL;
      if (!improved || relDrop < 0.012) {
        sc *= 0.45;
      }
      if (!improved && sc < 0.15) break;
    }

    return stops;
  }

  function solveTour(opts) {
    const targets = opts.targets;
    const buildings = opts.buildings || [];
    const rhoMin = opts.rhoMin !== undefined ? opts.rhoMin : 40.0;
    const gMin = opts.gMin !== undefined ? opts.gMin : -Math.PI / 12;
    const gMax = opts.gMax !== undefined ? opts.gMax : Math.PI / 9;
    const zMin = opts.zMin !== undefined ? opts.zMin : 160.0;
    const zMax = opts.zMax !== undefined ? opts.zMax : 300.0;
    const dMax = opts.dMax !== undefined ? opts.dMax : 235.0;
    const hView = opts.hView !== undefined ? opts.hView : 140.0;
    const camera = opts.camera || 'gimballed';
    const fovHalf = opts.fovHalf !== undefined ? opts.fovHalf : 35 * Math.PI / 180;
    const dDwell = opts.dDwell !== undefined ? opts.dDwell : 0.0;
    const method = opts.method || 'edge';
    const useCliques = opts.useCliques !== undefined ? !!opts.useCliques : true;
    const nPts = opts.nPts || 6;
    const nPsi = opts.nPsi || 4;

    const n = targets.length;
    if (n < 2) return null;

    let hMax = 0;
    for (let i = 0; i < buildings.length; i++) {
      if (buildings[i].h > hMax) hMax = buildings[i].h;
    }
    const zFloorSafe = hMax + 5.0;

    // -------------------------------------------------------------------------
    // Method 1: Constant-altitude 2D Entry-Pose sampling
    // (Obermeyer 2009, 2012; Hague et al. 2026, Sec. IV.B & VI.A)
    // -------------------------------------------------------------------------
    if (method === 'obermeyer') {
      const optAlt = optimalCommonAltitude(targets, buildings, zMin, zMax, dMax, hView, camera, fovHalf);
      if (!optAlt) {
        return { infeasible: true, reason: 'No common feasible altitude exists across all target visibility volumes for the current range and building heights.' };
      }
      const zOp = optAlt.z;
      const lDwell1 = dwellDistanceForClique(dDwell, 1, camera);
      const nodes = [];
      const perTargetGroups = [];
      for (let i = 0; i < n; i++) {
        const poly = computeVisibilitySlice(targets[i], zOp, buildings, zMin, zMax, dMax, hView, camera, fovHalf, 72);
        const s = sampleSliceForClique([i], poly, [poly], zOp, targets, buildings, zMin, zMax, dMax, hView, camera, fovHalf, nPts, nPsi, lDwell1);
        if (!s.length) {
          return { infeasible: true, reason: 'At least one target has no feasible entry/dwell pose at the common operating altitude z*=' + zOp.toFixed(0) + ' m.' };
        }
        const gIdxs = [];
        for (let k = 0; k < s.length; k++) {
          gIdxs.push(nodes.length);
          nodes.push(s[k]);
        }
        perTargetGroups.push(gIdxs);
      }

      const legCache = new Map();
      const getLeg = (u, v) => {
        const key = u * nodes.length + v;
        if (legCache.has(key)) return legCache.get(key);
        const leg = dubins3D(nodes[u].outPose, nodes[v].inPose, rhoMin, gMin, gMax);
        legCache.set(key, leg);
        return leg;
      };
      const edgeCost = (u, v) => {
        const leg = getLeg(u, v);
        return leg ? nodes[u].dwellLen + leg.length : Infinity;
      };

      const sol = n <= 7
        ? solveExactOverlappingGTSP(n, nodes, edgeCost)
        : solveFixedOrderCyclicDP(
            orderMETSPGreedy(targets.map((t) => ({ x: t.x, y: t.y, z: zOp })), gMin, gMax).map((idx) => perTargetGroups[idx]),
            edgeCost
          );
      if (!sol) return null;

      const rawChosen = sol.nodeIndices.map((idx) => nodes[idx]);
      const chosen = refineTourContinuous(rawChosen, targets, buildings, rhoMin, gMin, gMax, zMin, zMax, dMax, hView, camera, fovHalf, true, zOp, zFloorSafe);
      const legs = chosen.map((c, k) => dubins3D(c.outPose, chosen[(k + 1) % chosen.length].inPose, rhoMin, gMin, gMax));
      if (legs.some((l) => !l)) return null;
      const dwellLength = chosen.reduce((acc, c) => acc + c.dwellLen, 0);
      const totalLength = dwellLength + legs.reduce((acc, l) => acc + l.length, 0);
      let lb = dwellLength;
      for (let k = 0; k < chosen.length; k++) {
        lb += modifiedEuclideanDist(chosen[k].outPose, chosen[(k + 1) % chosen.length].inPose, gMin, gMax);
      }
      const order = [];
      chosen.forEach((c) => c.clique.forEach((ti) => order.push(ti)));
      const diag = analyzeTour(chosen, legs, targets, buildings, rhoMin, gMin, gMax, zMin, zMax, dMax, hView, camera, fovHalf);
      return Object.assign({
        order,
        chosen,
        legs,
        cliques: [],
        usedCliques: [],
        totalLength,
        dwellLength,
        lowerBound: lb,
        constantAltitude: zOp,
      }, diag);
    }

    // -------------------------------------------------------------------------
    // Method 2: Bisecting Angle Heuristic / METSPN (Hague et al. 2026, Sec. V.B, Alg. 5)
    // -------------------------------------------------------------------------
    if (method === 'bisect') {
      // Sample 3D visibility volumes with n_psi = 1, t_dwell = 0
      const sampled = sampleGlobalWeightedFace(
        targets, [], buildings, zMin, zMax, dMax, hView, camera, fovHalf,
        Math.max(8, nPts + 2), 1, 0.0, 8
      );
      if (sampled.perTargetCounts.some((c) => c === 0)) {
        return { infeasible: true, reason: 'At least one target has an empty visibility volume for the current range and building heights.' };
      }
      const nodes = sampled.nodes;
      const edgeCostMetsp = (u, v) => modifiedEuclideanDist(nodes[u].inPose, nodes[v].inPose, gMin, gMax);

      let sol;
      if (n <= 7) {
        sol = solveExactOverlappingGTSP(n, nodes, edgeCostMetsp);
      } else {
        const groups = Array.from({ length: n }, () => []);
        for (let u = 0; u < nodes.length; u++) groups[nodes[u].clique[0]].push(u);
        const rep = targets.map((t, i) => nodes[groups[i][0]].inPose);
        const ord = orderMETSPGreedy(rep, gMin, gMax);
        sol = solveFixedOrderCyclicDP(ord.map((i) => groups[i]), edgeCostMetsp);
      }
      if (!sol) return null;

      const bestVerts = sol.nodeIndices.map((idx) => nodes[idx].inPose);
      const bestCliques = sol.nodeIndices.map((idx) => nodes[idx].clique);
      const poses = bisectingAngleHeuristic(bestVerts, rhoMin, gMin, gMax, zMin, zMax);
      const chosen = poses.map((p, k) => ({
        inPose: p,
        outPose: p,
        dwellLen: 0.0,
        clique: bestCliques[k].slice(),
        visitsMask: nodes[sol.nodeIndices[k]].visitsMask,
      }));
      const legs = poses.map((p, k) => {
        const qNext = poses[(k + 1) % poses.length];
        return dubins3D(p, qNext, rhoMin, gMin, gMax, zMin - 1e-2, zMax + 1e-2) ||
          dubins3D(p, qNext, rhoMin, gMin, gMax, zFloorSafe);
      });
      if (legs.some((l) => !l)) return null;
      const totalLength = legs.reduce((acc, l) => acc + l.length, 0);
      const order = [];
      chosen.forEach((c) => c.clique.forEach((ti) => order.push(ti)));
      const diag = analyzeTour(chosen, legs, targets, buildings, rhoMin, gMin, gMax, zMin, zMax, dMax, hView, camera, fovHalf);
      return Object.assign({
        order,
        chosen,
        legs,
        cliques: [],
        usedCliques: [],
        totalLength,
        dwellLength: 0.0,
        lowerBound: sol.total,
        constantAltitude: null,
      }, diag);
    }

    // -------------------------------------------------------------------------
    // Method 3 & 4: 3D-Edge (Alg. 3) and Global-Weighted-Face (Alg. 4)
    // with exact Vana 3D Dubins legs, Alg. 6 dwell headings, Alg. 7 cliques,
    // and exact Held-Karp Overlapping-GTSP optimization.
    // -------------------------------------------------------------------------
    const cliques = (useCliques && n <= 7)
      ? findCliques(targets, buildings, zMin, zMax, dMax, hView, camera, fovHalf, dDwell, 3)
      : [];

    const sampled = method === 'gwf'
      ? sampleGlobalWeightedFace(targets, cliques, buildings, zMin, zMax, dMax, hView, camera, fovHalf, nPts, nPsi, dDwell, 4)
      : sampleEdge3D(targets, cliques, buildings, zMin, zMax, dMax, hView, camera, fovHalf, nPts, nPsi, dDwell);

    // Ensure every target is covered by at least one single-target or clique node
    const coveredMask = sampled.nodes.reduce((m, nd) => m | nd.visitsMask, 0);
    if (coveredMask !== ((1 << n) - 1)) {
      return { infeasible: true, reason: 'At least one target cannot accommodate the requested dwell length inside its visibility volume.' };
    }

    const nodes = sampled.nodes;
    const M = nodes.length;
    const legCache = new Map();
    const getLeg = (u, v) => {
      const key = u * M + v;
      if (legCache.has(key)) return legCache.get(key);
      const leg = dubins3D(nodes[u].outPose, nodes[v].inPose, rhoMin, gMin, gMax, zMin - 1e-2, zMax + 1e-2, 1e-3) ||
        dubins3D(nodes[u].outPose, nodes[v].inPose, rhoMin, gMin, gMax, zFloorSafe, undefined, 1e-3);
      legCache.set(key, leg);
      return leg;
    };
    const edgeCost = (u, v) => {
      const leg = getLeg(u, v);
      return leg ? nodes[u].dwellLen + leg.length : Infinity;
    };

    let sol;
    if (n <= 7) {
      sol = solveExactOverlappingGTSP(n, nodes, edgeCost);
    } else {
      const groups = Array.from({ length: n }, () => []);
      for (let u = 0; u < M; u++) {
        if (nodes[u].clique.length === 1) groups[nodes[u].clique[0]].push(u);
      }
      const rep = targets.map((t, i) => nodes[groups[i][0]].inPose);
      const ord = orderMETSPGreedy(rep, gMin, gMax);
      sol = solveFixedOrderCyclicDP(ord.map((i) => groups[i]), edgeCost);
    }
    if (!sol) return null;

    // Continuously refine chosen poses inside their exact 3D visibility volumes,
    // then refine final legs to high tolerance (1e-8).
    const rawChosen = sol.nodeIndices.map((idx) => nodes[idx]);
    const chosen = refineTourContinuous(rawChosen, targets, buildings, rhoMin, gMin, gMax, zMin, zMax, dMax, hView, camera, fovHalf, false, null, zFloorSafe);
    const legs = chosen.map((c, k) => {
      const nxt = chosen[(k + 1) % chosen.length];
      return dubins3D(c.outPose, nxt.inPose, rhoMin, gMin, gMax, zMin - 1e-2, zMax + 1e-2, 1e-8) ||
        dubins3D(c.outPose, nxt.inPose, rhoMin, gMin, gMax, zFloorSafe, undefined, 1e-8);
    });
    if (legs.some((l) => !l)) return null;

    const dwellLength = chosen.reduce((acc, c) => acc + c.dwellLen, 0);
    const totalLength = dwellLength + legs.reduce((acc, l) => acc + l.length, 0);
    let lb = dwellLength;
    for (let k = 0; k < chosen.length; k++) {
      lb += modifiedEuclideanDist(chosen[k].outPose, chosen[(k + 1) % chosen.length].inPose, gMin, gMax);
    }
    const order = [];
    const usedCliques = [];
    chosen.forEach((c) => {
      if (c.clique.length > 1) usedCliques.push(c.clique.slice());
      c.clique.forEach((ti) => order.push(ti));
    });

    const diag = analyzeTour(chosen, legs, targets, buildings, rhoMin, gMin, gMax, zMin, zMax, dMax, hView, camera, fovHalf);
    return Object.assign({
      order,
      chosen,
      legs,
      cliques,
      usedCliques,
      totalLength,
      dwellLength,
      lowerBound: lb,
      constantAltitude: null,
    }, diag);
  }

  global.DubinsAirplaneTSP = {
    TAU,
    mod2pi,
    dubins2D,
    dubins3D,
    sampleDubins3D,
    modifiedEuclideanDist,
    segmentHitsBox3D,
    visibilityRadius,
    pointInVisibility,
    computeVisibilitySlice,
    computeCliqueSlice,
    findCliques,
    dwellHeadings,
    dwellDistanceForClique,
    polygonArea,
    polygonPerimeter,
    optimalCommonAltitude,
    solveTour,
  };
})(typeof window !== 'undefined' ? window : globalThis);
