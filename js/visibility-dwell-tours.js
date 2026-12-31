// Unmanned Aerial Vehicle Surveillance Under Visibility and Dwell-Time Constraints
// Exact implementation of Algorithms 1-5 and Sec. 5.1-5.2 from:
// J. R. Peters, A. Surana, G. S. Taylor, T. S. Turpin, and F. Bullo,
// "Unmanned Aerial Vehicle Surveillance Under Visibility and Dwell-Time Constraints,"
// ASME Journal of Dynamic Systems, Measurement, and Control, vol. 141, no. 6, 064501, 2019.
// doi:10.1115/1.4042669

(function (global) {
  'use strict';

  var TWO_PI = 2 * Math.PI;
  var HALF_PI = 0.5 * Math.PI;
  var INF = 1e18;

  // Exact presets including Peters et al. (2019) Table 1 / Sec. 5.1 benchmark
  var PRESETS = {
    'peters-table1': {
      name: 'Peters et al. (2019), Table 1',
      r: 750,
      altitude: 1000,
      speed: 39,
      v0: { x: -2500, y: 500, th: 0 },
      eps: 110,
      epsRange: [55, 210],
      deltaT: Math.PI / 8,
      targets: [
        { x: 5000, y: -5000, beh: 'FULL', tau: 2, phiT: Math.PI / 4, deltaT: Math.PI / 8, phiA: 0, deltaA: Math.PI },
        { x: 4300, y: -1750, beh: 'ANGLE', tau: 1, phiT: Math.PI / 4, deltaT: Math.PI / 8, phiA: Math.PI / 2, deltaA: Math.PI / 4 },
        { x: 0, y: 4000, beh: 'FULL', tau: 3, phiT: Math.PI / 4, deltaT: Math.PI / 8, phiA: 0, deltaA: Math.PI },
        { x: -8000, y: -2000, beh: 'ANY', tau: 1, phiT: Math.PI / 4, deltaT: Math.PI / 8, phiA: 0, deltaA: Math.PI },
        { x: -2000, y: 8000, beh: 'ANGLE', tau: 0, phiT: Math.PI / 4, deltaT: Math.PI / 8, phiA: 1.75 * Math.PI, deltaA: Math.PI / 4 }
      ]
    },
    'all-full-360': {
      name: '5-target 360-deg inspection (all FULL)',
      r: 750,
      altitude: 1000,
      speed: 39,
      v0: { x: -2500, y: 500, th: 0 },
      eps: 140,
      epsRange: [55, 220],
      deltaT: Math.PI / 8,
      targets: [
        { x: 5000, y: -5000, beh: 'FULL', tau: 3, phiT: Math.PI / 4, deltaT: Math.PI / 8, phiA: 0, deltaA: Math.PI },
        { x: 4300, y: -1750, beh: 'FULL', tau: 3, phiT: Math.PI / 4, deltaT: Math.PI / 8, phiA: 0, deltaA: Math.PI },
        { x: 0, y: 4000, beh: 'FULL', tau: 3, phiT: Math.PI / 4, deltaT: Math.PI / 8, phiA: 0, deltaA: Math.PI },
        { x: -8000, y: -2000, beh: 'FULL', tau: 3, phiT: Math.PI / 4, deltaT: Math.PI / 8, phiA: 0, deltaA: Math.PI },
        { x: -2000, y: 8000, beh: 'FULL', tau: 3, phiT: Math.PI / 4, deltaT: Math.PI / 8, phiA: 0, deltaA: Math.PI }
      ]
    },
    'mixed-sectors': {
      name: '5-target directional sectors',
      r: 650,
      altitude: 1000,
      speed: 39,
      v0: { x: 0, y: 0, th: 0.4 },
      eps: 140,
      epsRange: [40, 240],
      deltaT: Math.PI / 8,
      targets: [
        { x: 6000, y: 2500, beh: 'ANGLE', tau: 1, phiT: Math.PI / 4, deltaT: Math.PI / 8, phiA: Math.PI, deltaA: Math.PI / 3 },
        { x: 3500, y: -5500, beh: 'FULL', tau: 2, phiT: Math.PI / 4, deltaT: Math.PI / 8, phiA: 0, deltaA: Math.PI },
        { x: -4500, y: -5000, beh: 'ANGLE', tau: 1, phiT: Math.PI / 4, deltaT: Math.PI / 8, phiA: Math.PI / 4, deltaA: Math.PI / 3 },
        { x: -6500, y: 2000, beh: 'ANY', tau: 2, phiT: Math.PI / 4, deltaT: Math.PI / 8, phiA: 0, deltaA: Math.PI },
        { x: -1000, y: 6500, beh: 'ANGLE', tau: 0, phiT: Math.PI / 4, deltaT: Math.PI / 8, phiA: 1.5 * Math.PI, deltaA: Math.PI / 4 }
      ]
    },
    'zero-dwell-sectors': {
      name: '5-target zero-dwell sectors (PVDTSP limit)',
      r: 750,
      altitude: 1000,
      speed: 39,
      v0: { x: -2500, y: 500, th: 0 },
      eps: 120,
      epsRange: [50, 210],
      deltaT: Math.PI / 8,
      targets: [
        { x: 5000, y: -5000, beh: 'ANY', tau: 0, phiT: Math.PI / 4, deltaT: Math.PI / 8, phiA: 0, deltaA: Math.PI },
        { x: 4300, y: -1750, beh: 'ANGLE', tau: 0, phiT: Math.PI / 4, deltaT: Math.PI / 8, phiA: Math.PI / 2, deltaA: Math.PI / 4 },
        { x: 0, y: 4000, beh: 'ANY', tau: 0, phiT: Math.PI / 4, deltaT: Math.PI / 8, phiA: 0, deltaA: Math.PI },
        { x: -8000, y: -2000, beh: 'ANY', tau: 0, phiT: Math.PI / 4, deltaT: Math.PI / 8, phiA: 0, deltaA: Math.PI },
        { x: -2000, y: 8000, beh: 'ANGLE', tau: 0, phiT: Math.PI / 4, deltaT: Math.PI / 8, phiA: 1.75 * Math.PI, deltaA: Math.PI / 4 }
      ]
    }
  };

  function mod2pi(a) {
    var v = ((a % TWO_PI) + TWO_PI) % TWO_PI;
    return (TWO_PI - v < 1e-12) ? 0 : v;
  }

  function wrapPi(a) {
    var v = mod2pi(a);
    return v > Math.PI ? v - TWO_PI : v;
  }

  function clamp(v, lo, hi) {
    return v < lo ? lo : (v > hi ? hi : v);
  }

  function cloneTargets(arr) {
    return arr.map(function (t) {
      return {
        x: Number(t.x),
        y: Number(t.y),
        beh: t.beh || 'ANY',
        tau: Math.max(0, Math.round(Number(t.tau || 0))),
        phiT: Number(t.phiT !== undefined ? t.phiT : Math.PI / 4),
        deltaT: Number(t.deltaT !== undefined ? t.deltaT : Math.PI / 8),
        phiA: Number(t.phiA !== undefined ? t.phiA : 0),
        deltaA: Number(t.deltaA !== undefined ? t.deltaA : Math.PI)
      };
    });
  }

  // Fast allocation-free 2D Dubins shortest path length over all 6 words
  function dubinsLengthFast(x0, y0, th0, x1, y1, th1, R) {
    var dx = x1 - x0;
    var dy = y1 - y0;
    var dist = Math.hypot(dx, dy);
    if (dist < 1e-9 && Math.abs(wrapPi(th1 - th0)) < 1e-9) return 0;
    var D = dist / R;
    var phi = Math.atan2(dy, dx);
    var alpha = mod2pi(th0 - phi);
    var beta = mod2pi(th1 - phi);
    var sa = Math.sin(alpha), ca = Math.cos(alpha);
    var sb = Math.sin(beta), cb = Math.cos(beta);
    var cab = Math.cos(alpha - beta);
    var best = INF;
    var tmp0, pSq, p, tmp1, tmp2, t, q, L, tmp;

    // LSL
    tmp0 = D + sa - sb;
    pSq = 2 + D * D - 2 * cab + 2 * D * (sa - sb);
    if (pSq >= -1e-12) {
      p = pSq > 0 ? Math.sqrt(pSq) : 0;
      tmp1 = Math.hypot(cb - ca, tmp0) < 1e-12 ? alpha : Math.atan2(cb - ca, tmp0);
      t = mod2pi(-alpha + tmp1);
      q = mod2pi(beta - tmp1);
      L = t + p + q;
      if (L < best) best = L;
    }
    // RSR
    tmp0 = D - sa + sb;
    pSq = 2 + D * D - 2 * cab + 2 * D * (sb - sa);
    if (pSq >= -1e-12) {
      p = pSq > 0 ? Math.sqrt(pSq) : 0;
      tmp1 = Math.hypot(ca - cb, tmp0) < 1e-12 ? alpha : Math.atan2(ca - cb, tmp0);
      t = mod2pi(alpha - tmp1);
      q = mod2pi(-beta + tmp1);
      L = t + p + q;
      if (L < best) best = L;
    }
    // LSR
    pSq = -2 + D * D + 2 * cab + 2 * D * (sa + sb);
    if (pSq >= -1e-14) {
      p = pSq > 0 ? Math.sqrt(pSq) : 0;
      tmp2 = Math.atan2(-ca - cb, D + sa + sb) - Math.atan2(-2, p);
      t = mod2pi(-alpha + tmp2);
      q = mod2pi(-beta + tmp2);
      L = t + p + q;
      if (L < best) best = L;
    }
    // RSL
    pSq = D * D - 2 + 2 * cab - 2 * D * (sa + sb);
    if (pSq >= -1e-14) {
      p = pSq > 0 ? Math.sqrt(pSq) : 0;
      tmp2 = Math.atan2(ca + cb, D - sa - sb) - Math.atan2(2, p);
      t = mod2pi(alpha - tmp2);
      q = mod2pi(beta - tmp2);
      L = t + p + q;
      if (L < best) best = L;
    }
    // RLR
    tmp = (6 - D * D + 2 * cab + 2 * D * (sa - sb)) / 8;
    if (Math.abs(tmp) <= 1 + 1e-12) {
      p = mod2pi(TWO_PI - Math.acos(clamp(tmp, -1, 1)));
      tmp0 = D - sa + sb;
      tmp1 = Math.hypot(ca - cb, tmp0) < 1e-12 ? alpha : Math.atan2(ca - cb, tmp0);
      t = mod2pi(alpha - tmp1 + 0.5 * p);
      q = mod2pi(alpha - beta - t + p);
      L = t + p + q;
      if (L < best) best = L;
    }
    // LRL
    tmp = (6 - D * D + 2 * cab + 2 * D * (sb - sa)) / 8;
    if (Math.abs(tmp) <= 1 + 1e-12) {
      p = mod2pi(TWO_PI - Math.acos(clamp(tmp, -1, 1)));
      tmp0 = D + sa - sb;
      tmp1 = Math.hypot(ca - cb, tmp0) < 1e-12 ? -alpha : Math.atan2(ca - cb, tmp0);
      t = mod2pi(-alpha - tmp1 + 0.5 * p);
      q = mod2pi(beta - alpha - t + p);
      L = t + p + q;
      if (L < best) best = L;
    }

    return best * R;
  }

  function dubinsShortest(p0, p1, R) {
    if (global && global.DubinsCore && typeof global.DubinsCore.shortestPath === 'function') {
      var res = global.DubinsCore.shortestPath(p0, p1, R);
      if (res) return res;
    }
    var dx = p1.x - p0.x, dy = p1.y - p0.y;
    var dist = Math.hypot(dx, dy);
    if (dist < 1e-9 && Math.abs(wrapPi(p1.th - p0.th)) < 1e-9) {
      return { word: 'LSL', length: 0, tpq: [0, 0, 0] };
    }
    var D = dist / R;
    var phi = Math.atan2(dy, dx);
    var alpha = mod2pi(p0.th - phi);
    var beta = mod2pi(p1.th - phi);
    var sa = Math.sin(alpha), ca = Math.cos(alpha);
    var sb = Math.sin(beta), cb = Math.cos(beta);
    var cab = Math.cos(alpha - beta);
    var best = null;
    function consider(word, t, p, q) {
      var L = (t + p + q) * R;
      if (!best || L < best.length) best = { word: word, length: L, tpq: [t, p, q] };
    }
    var tmp0, pSq, p, tmp1, tmp2, t, q, tmp;
    tmp0 = D + sa - sb;
    pSq = 2 + D * D - 2 * cab + 2 * D * (sa - sb);
    if (pSq >= -1e-12) {
      p = Math.sqrt(Math.max(0, pSq));
      tmp1 = Math.hypot(cb - ca, tmp0) < 1e-12 ? alpha : Math.atan2(cb - ca, tmp0);
      consider('LSL', mod2pi(-alpha + tmp1), p, mod2pi(beta - tmp1));
    }
    tmp0 = D - sa + sb;
    pSq = 2 + D * D - 2 * cab + 2 * D * (sb - sa);
    if (pSq >= -1e-12) {
      p = Math.sqrt(Math.max(0, pSq));
      tmp1 = Math.hypot(ca - cb, tmp0) < 1e-12 ? alpha : Math.atan2(ca - cb, tmp0);
      consider('RSR', mod2pi(alpha - tmp1), p, mod2pi(-beta + tmp1));
    }
    pSq = -2 + D * D + 2 * cab + 2 * D * (sa + sb);
    if (pSq >= -1e-14) {
      p = Math.sqrt(Math.max(0, pSq));
      tmp2 = Math.atan2(-ca - cb, D + sa + sb) - Math.atan2(-2, p);
      consider('LSR', mod2pi(-alpha + tmp2), p, mod2pi(-beta + tmp2));
    }
    pSq = D * D - 2 + 2 * cab - 2 * D * (sa + sb);
    if (pSq >= -1e-14) {
      p = Math.sqrt(Math.max(0, pSq));
      tmp2 = Math.atan2(ca + cb, D - sa - sb) - Math.atan2(2, p);
      consider('RSL', mod2pi(alpha - tmp2), p, mod2pi(beta - tmp2));
    }
    tmp = (6 - D * D + 2 * cab + 2 * D * (sa - sb)) / 8;
    if (Math.abs(tmp) <= 1 + 1e-12) {
      p = mod2pi(TWO_PI - Math.acos(clamp(tmp, -1, 1)));
      tmp0 = D - sa + sb;
      tmp1 = Math.hypot(ca - cb, tmp0) < 1e-12 ? alpha : Math.atan2(ca - cb, tmp0);
      t = mod2pi(alpha - tmp1 + 0.5 * p);
      q = mod2pi(alpha - beta - t + p);
      consider('RLR', t, p, q);
    }
    tmp = (6 - D * D + 2 * cab + 2 * D * (sb - sa)) / 8;
    if (Math.abs(tmp) <= 1 + 1e-12) {
      p = mod2pi(TWO_PI - Math.acos(clamp(tmp, -1, 1)));
      tmp0 = D + sa - sb;
      tmp1 = Math.hypot(ca - cb, tmp0) < 1e-12 ? -alpha : Math.atan2(ca - cb, tmp0);
      t = mod2pi(-alpha - tmp1 + 0.5 * p);
      q = mod2pi(beta - alpha - t + p);
      consider('LRL', t, p, q);
    }
    return best || { word: 'LSL', length: 0, tpq: [0, 0, 0] };
  }

  // Algorithm 1 (Peters et al. 2019): Visibility Region Construction
  function buildVisibilityRegion(target, altitude, deltaTOverride) {
    var phiT = target.phiT !== undefined ? target.phiT : Math.PI / 4;
    var deltaT = deltaTOverride !== undefined ? deltaTOverride : (target.deltaT !== undefined ? target.deltaT : Math.PI / 8);
    var tLo = clamp(phiT - deltaT, 0.05, HALF_PI - 0.10);
    var tHi = clamp(phiT + deltaT, tLo + 0.05, HALF_PI - 0.02);
    var rMin = altitude / Math.tan(tHi);
    var rMax = altitude / Math.tan(tLo);
    var isSector = target.beh === 'ANGLE';
    var aMin = isSector ? (target.phiA - target.deltaA) : 0;
    var aMax = isSector ? (target.phiA + target.deltaA) : TWO_PI;
    return {
      cx: target.x,
      cy: target.y,
      beh: target.beh,
      tau: target.tau,
      rMin: rMin,
      rMax: rMax,
      isSector: isSector,
      aMin: aMin,
      aMax: aMax,
      phiA: target.phiA,
      deltaA: target.deltaA
    };
  }

  function angleInSector(ang, aMin, aMax, tol) {
    var span = aMax - aMin;
    if (span >= TWO_PI - 1e-9) return true;
    var eps = tol || 1e-6;
    var rel = mod2pi(ang - aMin);
    return rel <= span + eps || TWO_PI - rel <= eps;
  }

  function pointInVis(x, y, vis, tol) {
    var eps = tol || 1e-3;
    var d = Math.hypot(x - vis.cx, y - vis.cy);
    if (d < vis.rMin - eps || d > vis.rMax + eps) return false;
    if (vis.isSector) {
      var ang = Math.atan2(y - vis.cy, x - vis.cx);
      if (!angleInSector(ang, vis.aMin, vis.aMax, 1e-4)) return false;
    }
    return true;
  }

  // Algorithm 2 (Peters et al. 2019): Configuration Space Sampling of DWL_j
  // Every sample v = (x, y, th) is both the entry and exit configuration of its
  // valid dwell-time maneuver (0 loops if tau = 0; tau concentric circles of radius
  // rho around target if FULL; tau off-center circles of radius r about a pivot point
  // wholly contained in VIS_j if ANY or ANGLE).
  function sampleDwlForTarget(targetIdx, vis, r, speed, fine) {
    var samples = [];
    var tx = vis.cx, ty = vis.cy;
    var rMin = vis.rMin, rMax = vis.rMax;
    var tau = vis.tau;
    var k, ka, kh, kp, sgn, ang, rho, dp, ap, cx, cy, px, py, th;

    if (tau === 0) {
      var nR = fine ? 3 : 2;
      var nA = vis.isSector ? (fine ? 4 : 3) : (fine ? 6 : 4);
      var nH = 4;
      for (k = 0; k < nR; k++) {
        rho = nR === 1 ? 0.5 * (rMin + rMax) : (rMin + (rMax - rMin) * k / (nR - 1));
        for (ka = 0; ka < nA; ka++) {
          ang = vis.isSector
            ? (vis.aMin + (vis.aMax - vis.aMin) * (ka + 0.5) / nA)
            : (TWO_PI * ka / nA);
          px = tx + rho * Math.cos(ang);
          py = ty + rho * Math.sin(ang);
          for (kh = 0; kh < nH; kh++) {
            th = mod2pi(ang + HALF_PI + (TWO_PI * kh) / nH);
            samples.push({
              targetIdx: targetIdx,
              x: px,
              y: py,
              th: th,
              dwellTime: 0,
              tau: 0,
              beh: vis.beh,
              loopCenter: { x: tx, y: ty },
              loopRadius: 0,
              loopDir: 0
            });
          }
        }
      }
      return samples;
    }

    if (vis.beh === 'FULL') {
      var rhoLo = Math.max(r, rMin);
      if (rhoLo > rMax + 1e-6) return samples;
      var nRad = (rMax - rhoLo < 1e-3) ? 1 : (fine ? 5 : 4);
      var nAngF = fine ? 8 : 6;
      for (k = 0; k < nRad; k++) {
        rho = nRad === 1 ? rhoLo : (rhoLo + (rMax - rhoLo) * k / (nRad - 1));
        var dwF = (TWO_PI * rho * tau) / speed;
        for (ka = 0; ka < nAngF; ka++) {
          ang = (TWO_PI * ka) / nAngF;
          px = tx + rho * Math.cos(ang);
          py = ty + rho * Math.sin(ang);
          for (sgn = -1; sgn <= 1; sgn += 2) {
            samples.push({
              targetIdx: targetIdx,
              x: px,
              y: py,
              th: mod2pi(ang + sgn * HALF_PI),
              dwellTime: dwF,
              tau: tau,
              beh: 'FULL',
              loopCenter: { x: tx, y: ty },
              loopRadius: rho,
              loopDir: sgn
            });
          }
        }
      }
      return samples;
    }

    // ANY or ANGLE with tau > 0: pivot circle of radius r wholly inside VIS_j
    var dpLo = rMin + r;
    var dpHi = rMax - r;
    if (dpLo > dpHi + 1e-6) return samples;
    var dwP = (TWO_PI * r * tau) / speed;

    if (vis.beh === 'ANY') {
      var dpListA = (dpHi - dpLo < 1e-3) ? [dpLo] : (fine ? [dpLo, 0.5 * (dpLo + dpHi), dpHi] : [dpLo, dpHi]);
      var nPivA = fine ? 8 : 6;
      var nTanA = fine ? 4 : 3;
      for (k = 0; k < dpListA.length; k++) {
        dp = dpListA[k];
        for (kp = 0; kp < nPivA; kp++) {
          ap = (TWO_PI * kp) / nPivA;
          cx = tx + dp * Math.cos(ap);
          cy = ty + dp * Math.sin(ap);
          for (ka = 0; ka < nTanA; ka++) {
            ang = mod2pi(ap + (TWO_PI * ka) / nTanA);
            px = cx + r * Math.cos(ang);
            py = cy + r * Math.sin(ang);
            for (sgn = -1; sgn <= 1; sgn += 2) {
              samples.push({
                targetIdx: targetIdx,
                x: px,
                y: py,
                th: mod2pi(ang + sgn * HALF_PI),
                dwellTime: dwP,
                tau: tau,
                beh: 'ANY',
                loopCenter: { x: cx, y: cy },
                loopRadius: r,
                loopDir: sgn
              });
            }
          }
        }
      }
      return samples;
    }

    // ANGLE with tau > 0: pivot angle must keep entire disk B(c_p, r) inside sector [aMin, aMax]
    var dpListS = (dpHi - dpLo < 1e-3) ? [dpHi] : (fine ? [dpLo + 0.25 * (dpHi - dpLo), 0.5 * (dpLo + dpHi), dpHi] : [0.5 * (dpLo + dpHi), dpHi]);
    var nTanS = fine ? 6 : 4;
    for (k = 0; k < dpListS.length; k++) {
      dp = dpListS[k];
      if (r > dp + 1e-9) continue;
      var angMargin = Math.asin(clamp(r / dp, 0, 1));
      var pLo = vis.aMin + angMargin;
      var pHi = vis.aMax - angMargin;
      if (pHi < pLo - 1e-7) continue;
      var nPivS = (pHi - pLo < 0.04) ? 1 : (fine ? 3 : 2);
      for (kp = 0; kp < nPivS; kp++) {
        ap = nPivS === 1 ? 0.5 * (pLo + pHi) : (pLo + (pHi - pLo) * kp / (nPivS - 1));
        cx = tx + dp * Math.cos(ap);
        cy = ty + dp * Math.sin(ap);
        for (ka = 0; ka < nTanS; ka++) {
          ang = (TWO_PI * ka) / nTanS;
          px = cx + r * Math.cos(ang);
          py = cy + r * Math.sin(ang);
          for (sgn = -1; sgn <= 1; sgn += 2) {
            samples.push({
              targetIdx: targetIdx,
              x: px,
              y: py,
              th: mod2pi(ang + sgn * HALF_PI),
              dwellTime: dwP,
              tau: tau,
              beh: 'ANGLE',
              loopCenter: { x: cx, y: cy },
              loopRadius: r,
              loopDir: sgn
            });
          }
        }
      }
    }
    return samples;
  }

  // Algorithm 3 (Peters et al. 2019): Augmented Directed Graph Construction
  function buildGraph(targets, v0, r, speed, altitude, deltaTOverride, fine) {
    var M = targets.length;
    var regions = new Array(M);
    var clusters = new Array(M);
    var infeasibleReasons = [];
    var i, j, a, b;

    for (i = 0; i < M; i++) {
      regions[i] = buildVisibilityRegion(targets[i], altitude, deltaTOverride);
      clusters[i] = sampleDwlForTarget(i, regions[i], r, speed, fine);
      if (!clusters[i].length) {
        infeasibleReasons.push('Target T' + (i + 1) + ' (' + targets[i].beh + ', tau=' + targets[i].tau +
          ') cannot fit a radius-' + r.toFixed(0) + ' m dwell orbit inside its visibility region [' +
          regions[i].rMin.toFixed(0) + ', ' + regions[i].rMax.toFixed(0) + '] m.');
      }
    }
    if (infeasibleReasons.length) {
      return { feasible: false, reason: infeasibleReasons[0], regions: regions, clusters: clusters };
    }

    var v0Time = new Array(M);
    var minV0 = INF;
    for (i = 0; i < M; i++) {
      var cl = clusters[i];
      var arr = new Float64Array(cl.length);
      for (a = 0; a < cl.length; a++) {
        var t0 = dubinsLengthFast(v0.x, v0.y, v0.th, cl[a].x, cl[a].y, cl[a].th, r) / speed;
        arr[a] = t0;
        if (t0 < minV0) minV0 = t0;
      }
      v0Time[i] = arr;
    }

    // Augmented edge weight matrices: W(v_a, v_b) = dwellTime(v_a) + L_Dubins(v_a, v_b; r) / speed
    var edgeMats = new Array(M);
    for (i = 0; i < M; i++) {
      edgeMats[i] = new Array(M);
      var clA = clusters[i];
      var mA = clA.length;
      for (j = 0; j < M; j++) {
        if (i === j) continue;
        var clB = clusters[j];
        var mB = clB.length;
        var mat = new Float64Array(mA * mB);
        for (a = 0; a < mA; a++) {
          var pa = clA[a];
          var rowOff = a * mB;
          for (b = 0; b < mB; b++) {
            var pb = clB[b];
            mat[rowOff + b] = pa.dwellTime + dubinsLengthFast(pa.x, pa.y, pa.th, pb.x, pb.y, pb.th, r) / speed;
          }
        }
        edgeMats[i][j] = mat;
      }
    }

    return {
      feasible: true,
      M: M,
      r: r,
      speed: speed,
      altitude: altitude,
      v0: { x: v0.x, y: v0.y, th: mod2pi(v0.th) },
      targets: targets,
      regions: regions,
      clusters: clusters,
      v0Time: v0Time,
      minV0Time: minV0,
      edgeMats: edgeMats
    };
  }

  // Exact Problem 2 / Algorithm 4 solver using Held-Karp bitmask DP over GTSP:
  // For each starting target jHat with reachable nodes INL* = {v in V_{jHat} : W(v0, v) <= eps},
  // solves the exact GTSP starting & ending at s0 in INL* and returns the minimum closed tour time.
  function solveEpsilonGTSP(graph, eps) {
    if (!graph || !graph.feasible) return null;
    var M = graph.M;
    var clusters = graph.clusters;
    var edgeMats = graph.edgeMats;
    var v0Time = graph.v0Time;

    var bestClosed = INF;
    var bestInit = INF;
    var bestOrder = null;
    var bestNodes = null;

    var maxCluster = 0;
    for (var ci = 0; ci < M; ci++) {
      if (clusters[ci].length > maxCluster) maxCluster = clusters[ci].length;
    }

    var mRem = M - 1;
    var numSub = 1 << mRem;
    var fullMask = numSub - 1;
    var stride = mRem * maxCluster;
    var dp = new Float64Array(numSub * stride);
    var parB = new Int8Array(numSub * stride);
    var parC = new Int16Array(numSub * stride);

    for (var jHat = 0; jHat < M; jHat++) {
      var inl = [];
      var vt = v0Time[jHat];
      for (var sIdx = 0; sIdx < vt.length; sIdx++) {
        if (vt[sIdx] <= eps + 1e-6) inl.push(sIdx);
      }
      if (!inl.length) continue;

      // Map bit b in 0..mRem-1 -> target index others[b]
      var others = [];
      for (var k = 0; k < M; k++) {
        if (k !== jHat) others.push(k);
      }

      for (var ii = 0; ii < inl.length; ii++) {
        var s0 = inl[ii];
        var tInit0 = vt[s0];
        dp.fill(INF);

        var b, nb, mask, nmask, c, nc;
        for (b = 0; b < mRem; b++) {
          var tB = others[b];
          var mB = clusters[tB].length;
          var mat0 = edgeMats[jHat][tB];
          var row0 = s0 * mB;
          var dst0 = (1 << b) * stride + b * maxCluster;
          for (c = 0; c < mB; c++) {
            dp[dst0 + c] = mat0[row0 + c];
            parB[dst0 + c] = -1;
            parC[dst0 + c] = s0;
          }
        }

        for (mask = 1; mask < fullMask; mask++) {
          var maskOff = mask * stride;
          for (b = 0; b < mRem; b++) {
            if ((mask & (1 << b)) === 0) continue;
            var tFrom = others[b];
            var mFrom = clusters[tFrom].length;
            var srcOff = maskOff + b * maxCluster;
            for (nb = 0; nb < mRem; nb++) {
              if ((mask & (1 << nb)) !== 0) continue;
              nmask = mask | (1 << nb);
              var tTo = others[nb];
              var mTo = clusters[tTo].length;
              var dstOff = nmask * stride + nb * maxCluster;
              var mat = edgeMats[tFrom][tTo];
              for (c = 0; c < mFrom; c++) {
                var curVal = dp[srcOff + c];
                if (curVal >= bestClosed) continue;
                var rowOff = c * mTo;
                for (nc = 0; nc < mTo; nc++) {
                  var nv = curVal + mat[rowOff + nc];
                  if (nv < dp[dstOff + nc]) {
                    dp[dstOff + nc] = nv;
                    parB[dstOff + nc] = b;
                    parC[dstOff + nc] = c;
                  }
                }
              }
            }
          }
        }

        var fullOff = fullMask * stride;
        var bestLastB = -1, bestLastC = -1;
        var mStart = clusters[jHat].length;
        for (b = 0; b < mRem; b++) {
          var tLast = others[b];
          var mLast = clusters[tLast].length;
          var lastOff = fullOff + b * maxCluster;
          var closeMat = edgeMats[tLast][jHat];
          for (c = 0; c < mLast; c++) {
            var vClose = dp[lastOff + c] + closeMat[c * mStart + s0];
            if (vClose < bestClosed - 1e-9 || (Math.abs(vClose - bestClosed) <= 1e-9 && tInit0 < bestInit - 1e-9)) {
              bestClosed = vClose;
              bestInit = tInit0;
              bestLastB = b;
              bestLastC = c;
            }
          }
        }

        if (bestLastB >= 0) {
          bestOrder = new Array(M);
          bestNodes = new Array(M);
          bestOrder[0] = jHat;
          bestNodes[0] = clusters[jHat][s0];
          var curMask = fullMask;
          var curB = bestLastB;
          var curC = bestLastC;
          for (var pos = M - 1; pos >= 1; pos--) {
            bestOrder[pos] = others[curB];
            bestNodes[pos] = clusters[others[curB]][curC];
            var pIdx = curMask * stride + curB * maxCluster + curC;
            var prevB = parB[pIdx];
            var prevC = parC[pIdx];
            curMask ^= (1 << curB);
            curB = prevB;
            curC = prevC;
          }
        }
      }
    }

    if (!bestNodes) return null;

    // Continuous manifold polish inside each target's exact DWL_j configuration space
    // (preserving strict VIS_j containment and the initial-arrival bound T_init <= eps).
    var r = graph.r, speed = graph.speed, v0 = graph.v0, regions = graph.regions;
    var makeNodeFromParams = function (tIdx, vis, params) {
      var tx = vis.cx, ty = vis.cy, tau = vis.tau;
      if (tau === 0) {
        var rho0 = clamp(params.rho, vis.rMin, vis.rMax);
        var ang0 = vis.isSector ? clampSectorAngle(params.ang, vis.aMin, vis.aMax) : mod2pi(params.ang);
        return {
          targetIdx: tIdx, x: tx + rho0 * Math.cos(ang0), y: ty + rho0 * Math.sin(ang0),
          th: mod2pi(params.th), dwellTime: 0, tau: 0, beh: vis.beh,
          loopCenter: { x: tx, y: ty }, loopRadius: 0, loopDir: 0
        };
      }
      if (vis.beh === 'FULL') {
        var rhoF = clamp(params.rho, Math.max(r, vis.rMin), vis.rMax);
        var angF = mod2pi(params.ang);
        var dirF = params.dir >= 0 ? 1 : -1;
        return {
          targetIdx: tIdx, x: tx + rhoF * Math.cos(angF), y: ty + rhoF * Math.sin(angF),
          th: mod2pi(angF + dirF * HALF_PI), dwellTime: (TWO_PI * rhoF * tau) / speed,
          tau: tau, beh: 'FULL', loopCenter: { x: tx, y: ty }, loopRadius: rhoF, loopDir: dirF
        };
      }
      // ANY or ANGLE with tau > 0
      var dpLo = vis.rMin + r, dpHi = vis.rMax - r;
      var dp = clamp(params.dp, dpLo, dpHi);
      var ap = mod2pi(params.ap);
      if (vis.isSector) {
        var mrg = Math.asin(clamp(r / Math.max(dp, r), 0, 1)) + 1e-4;
        var pLo = vis.aMin + mrg, pHi = vis.aMax - mrg;
        if (pHi < pLo) return null;
        ap = clampSectorAngle(params.ap, pLo, pHi);
      }
      var cx = tx + dp * Math.cos(ap), cy = ty + dp * Math.sin(ap);
      var ta = mod2pi(params.ta);
      var dirP = params.dir >= 0 ? 1 : -1;
      return {
        targetIdx: tIdx, x: cx + r * Math.cos(ta), y: cy + r * Math.sin(ta),
        th: mod2pi(ta + dirP * HALF_PI), dwellTime: (TWO_PI * r * tau) / speed,
        tau: tau, beh: vis.beh, loopCenter: { x: cx, y: cy }, loopRadius: r, loopDir: dirP
      };
    };
    var clampSectorAngle = function (ang, lo, hi) {
      var span = hi - lo;
      var rel = mod2pi(ang - lo);
      if (rel <= span) return lo + rel;
      return (rel - span) < (TWO_PI - rel) ? hi : lo;
    };
    var extractParams = function (nd, vis) {
      if (vis.tau === 0) {
        return { rho: Math.hypot(nd.x - vis.cx, nd.y - vis.cy), ang: Math.atan2(nd.y - vis.cy, nd.x - vis.cx), th: nd.th };
      }
      if (vis.beh === 'FULL') {
        return { rho: nd.loopRadius, ang: Math.atan2(nd.y - vis.cy, nd.x - vis.cx), dir: nd.loopDir };
      }
      return {
        dp: Math.hypot(nd.loopCenter.x - vis.cx, nd.loopCenter.y - vis.cy),
        ap: Math.atan2(nd.loopCenter.y - vis.cy, nd.loopCenter.x - vis.cx),
        ta: Math.atan2(nd.y - nd.loopCenter.y, nd.x - nd.loopCenter.x),
        dir: nd.loopDir
      };
    };

    var curNodes = bestNodes.slice();
    var pairClosed = function (idx, cand) {
      var prev = curNodes[(idx + M - 1) % M], next = curNodes[(idx + 1) % M];
      return prev.dwellTime + dubinsLengthFast(prev.x, prev.y, prev.th, cand.x, cand.y, cand.th, r) / speed
        + cand.dwellTime + dubinsLengthFast(cand.x, cand.y, cand.th, next.x, next.y, next.th, r) / speed;
    };
    var okEps = function (idx, cand) {
      if (idx !== 0) return true;
      return dubinsLengthFast(v0.x, v0.y, v0.th, cand.x, cand.y, cand.th, r) / speed <= eps + 1e-6;
    };

    var fracSteps = [0.25, 0.10, 0.04, 0.015, 0.005];
    var angSteps = [0.35, 0.15, 0.06, 0.025, 0.008];
    for (var si = 0; si < fracSteps.length; si++) {
      var fs = fracSteps[si], as = angSteps[si];
      for (var pass = 0; pass < 2; pass++) {
        var moved = false;
        for (var idx = 0; idx < M; idx++) {
          var tIdx = curNodes[idx].targetIdx;
          var vis = regions[tIdx];
          var par = extractParams(curNodes[idx], vis);
          var bestN = curNodes[idx], bestVal = pairClosed(idx, bestN);
          var tryPar = function (np) {
            var nd = makeNodeFromParams(tIdx, vis, np);
            if (!nd || !okEps(idx, nd)) return;
            var val = pairClosed(idx, nd);
            if (val < bestVal - 1e-7) { bestVal = val; bestN = nd; par = np; moved = true; }
          };
          if (vis.tau === 0) {
            var dr0 = (vis.rMax - vis.rMin) * fs;
            tryPar({ rho: par.rho + dr0, ang: par.ang, th: par.th });
            tryPar({ rho: par.rho - dr0, ang: par.ang, th: par.th });
            tryPar({ rho: par.rho, ang: par.ang + as, th: par.th });
            tryPar({ rho: par.rho, ang: par.ang - as, th: par.th });
            tryPar({ rho: par.rho, ang: par.ang, th: par.th + as });
            tryPar({ rho: par.rho, ang: par.ang, th: par.th - as });
          } else if (vis.beh === 'FULL') {
            var drF = (vis.rMax - Math.max(r, vis.rMin)) * fs;
            tryPar({ rho: par.rho - drF, ang: par.ang, dir: par.dir });
            tryPar({ rho: par.rho + drF, ang: par.ang, dir: par.dir });
            tryPar({ rho: par.rho, ang: par.ang + as, dir: par.dir });
            tryPar({ rho: par.rho, ang: par.ang - as, dir: par.dir });
            if (si === 0) tryPar({ rho: par.rho, ang: par.ang, dir: -par.dir });
          } else {
            var drP = Math.max(0, (vis.rMax - r) - (vis.rMin + r)) * fs;
            tryPar({ dp: par.dp + drP, ap: par.ap, ta: par.ta, dir: par.dir });
            tryPar({ dp: par.dp - drP, ap: par.ap, ta: par.ta, dir: par.dir });
            tryPar({ dp: par.dp, ap: par.ap + as, ta: par.ta, dir: par.dir });
            tryPar({ dp: par.dp, ap: par.ap - as, ta: par.ta, dir: par.dir });
            tryPar({ dp: par.dp, ap: par.ap, ta: par.ta + as, dir: par.dir });
            tryPar({ dp: par.dp, ap: par.ap, ta: par.ta - as, dir: par.dir });
            if (si === 0) tryPar({ dp: par.dp, ap: par.ap, ta: par.ta, dir: -par.dir });
          }
          curNodes[idx] = bestN;
        }
        if (!moved) break;
      }
    }

    var polClosed = 0;
    for (var pi = 0; pi < M; pi++) {
      var aN = curNodes[pi], bN = curNodes[(pi + 1) % M];
      polClosed += aN.dwellTime + dubinsLengthFast(aN.x, aN.y, aN.th, bN.x, bN.y, bN.th, r) / speed;
    }
    var polInit = dubinsLengthFast(v0.x, v0.y, v0.th, curNodes[0].x, curNodes[0].y, curNodes[0].th, r) / speed;
    if (polClosed < bestClosed - 1e-7 && polInit <= eps + 1e-6) {
      bestClosed = polClosed;
      bestInit = polInit;
      bestNodes = curNodes;
    }

    return {
      eps: eps,
      closedTime: bestClosed,
      initTime: bestInit,
      order: bestOrder,
      nodes: bestNodes
    };
  }

  // Exact Sec. 5.2 Greedy Alternative (Peters et al. 2019, Fig. 6):
  // Starting from v0, picks nearest node in Dubins distance (within eps for v1),
  // then greedily selects nearest unvisited target node in Dubins distance,
  // appends dwell maneuvers, and closes v_M -> v_1.
  function solveGreedyBaseline(graph, eps) {
    if (!graph || !graph.feasible) return null;
    var M = graph.M;
    var clusters = graph.clusters;
    var v0Time = graph.v0Time;
    var r = graph.r;
    var speed = graph.speed;

    var visited = new Array(M).fill(false);
    var order = [];
    var nodes = [];

    // Choose v1 as closest node to v0 (must satisfy <= eps)
    var bestJ = -1, bestIdx = -1, bestT0 = INF;
    for (var j = 0; j < M; j++) {
      var vt = v0Time[j];
      for (var k = 0; k < vt.length; k++) {
        if (vt[k] <= eps + 1e-6 && vt[k] < bestT0) {
          bestT0 = vt[k];
          bestJ = j;
          bestIdx = k;
        }
      }
    }
    if (bestJ < 0) return null;
    visited[bestJ] = true;
    order.push(bestJ);
    nodes.push(clusters[bestJ][bestIdx]);
    var initTime = bestT0;

    for (var step = 1; step < M; step++) {
      var cur = nodes[nodes.length - 1];
      var nxtJ = -1, nxtNode = null, bestD = INF;
      for (var jj = 0; jj < M; jj++) {
        if (visited[jj]) continue;
        var cl = clusters[jj];
        for (var kk = 0; kk < cl.length; kk++) {
          var cand = cl[kk];
          var d = dubinsLengthFast(cur.x, cur.y, cur.th, cand.x, cand.y, cand.th, r);
          if (d < bestD) {
            bestD = d;
            nxtJ = jj;
            nxtNode = cand;
          }
        }
      }
      visited[nxtJ] = true;
      order.push(nxtJ);
      nodes.push(nxtNode);
    }

    var closedTime = 0;
    for (var i = 0; i < M; i++) {
      var a = nodes[i], b = nodes[(i + 1) % M];
      closedTime += a.dwellTime + dubinsLengthFast(a.x, a.y, a.th, b.x, b.y, b.th, r) / speed;
    }
    return {
      eps: eps,
      closedTime: closedTime,
      initTime: initTime,
      order: order,
      nodes: nodes
    };
  }

  // Compute complete epsilon-constraint Pareto front (Peters et al. 2019, Sec. 5.1 & Fig. 5)
  function computeParetoFront(graph, epsValues) {
    if (!graph || !graph.feasible) return [];
    var pts = [];
    var bestSoFar = INF;
    var bestInitSoFar = INF;
    for (var i = 0; i < epsValues.length; i++) {
      var eps = epsValues[i];
      var sol = solveEpsilonGTSP(graph, eps);
      if (sol && sol.closedTime < bestSoFar - 1e-9) {
        bestSoFar = sol.closedTime;
        bestInitSoFar = sol.initTime;
      }
      if (bestSoFar < INF * 0.5) {
        pts.push({
          eps: eps,
          closedTime: bestSoFar,
          initTime: bestInitSoFar
        });
      }
    }
    return pts;
  }

  // Algorithm 5 (Peters et al. 2019): Recover full continuous trajectory
  // (Initial Maneuver v0 -> v1 + Closed Trajectory v1 -> ... -> vM -> v1 with tau_j dwell loops)
  function buildRouteTrajectory(solution, graph) {
    if (!solution || !graph) return null;
    var r = graph.r;
    var speed = graph.speed;
    var nodes = solution.nodes;
    var M = nodes.length;
    var step = Math.max(25, r * 0.10);

    var samples = [];
    var segments = [];
    var tCur = 0;

    function appendDubins(p0, p1, phase, fromId, toId) {
      var d = dubinsShortest(p0, p1, r);
      var types = { L: 1, S: 0, R: -1 };
      var x = p0.x, y = p0.y, th = p0.th;
      var t0 = tCur;
      var idxStart = samples.length;
      if (!samples.length) {
        samples.push({ t: 0, x: x, y: y, theta: mod2pi(th), kappa: 0, phase: phase, targetId: 0 });
      }
      for (var seg = 0; seg < 3; seg++) {
        var letter = d.word[seg];
        var segLen = d.tpq[seg] * r;
        if (segLen < 1e-7) continue;
        var n = Math.max(2, Math.ceil(segLen / step));
        var ds = segLen / n;
        var sgn = types[letter];
        var kappa = sgn / r;
        for (var k = 1; k <= n; k++) {
          if (letter === 'S') {
            x += ds * Math.cos(th);
            y += ds * Math.sin(th);
          } else {
            var dth = kappa * ds;
            x += r * (Math.sin(th + dth) - Math.sin(th)) * sgn;
            y += r * (-Math.cos(th + dth) + Math.cos(th)) * sgn;
            th = mod2pi(th + dth);
          }
          tCur += ds / speed;
          samples.push({ t: tCur, x: x, y: y, theta: th, kappa: kappa, phase: phase, targetId: 0 });
        }
      }
      if (samples.length > 0 && d.length > 1e-7) {
        var last = samples[samples.length - 1];
        last.x = p1.x;
        last.y = p1.y;
        last.theta = mod2pi(p1.th);
        last.t = t0 + d.length / speed;
        tCur = last.t;
      }
      segments.push({
        phase: phase,
        word: d.word,
        fromTargetId: fromId,
        toTargetId: toId,
        tStart: t0,
        tEnd: tCur,
        duration: tCur - t0,
        sampleStart: Math.max(0, idxStart - 1),
        sampleEnd: samples.length - 1
      });
      return tCur - t0;
    }

    function appendDwellLoops(node) {
      var t0 = tCur;
      var targetId = node.targetIdx + 1;
      var idxStart = samples.length - 1;
      if (node.tau <= 0 || node.loopRadius <= 1e-6) {
        samples.push({ t: tCur, x: node.x, y: node.y, theta: mod2pi(node.th), kappa: 0, phase: 'dwell', targetId: targetId });
        segments.push({
          phase: 'dwell',
          beh: node.beh,
          tau: 0,
          targetIdx: node.targetIdx,
          targetId: targetId,
          tStart: t0,
          tEnd: tCur,
          duration: 0,
          sampleStart: Math.max(0, idxStart),
          sampleEnd: samples.length - 1,
          node: node
        });
        return 0;
      }
      var cx = node.loopCenter.x, cy = node.loopCenter.y;
      var rho = node.loopRadius;
      var sgn = node.loopDir;
      var alpha0 = Math.atan2(node.y - cy, node.x - cx);
      var totalArc = TWO_PI * rho * node.tau;
      var n = Math.max(24 * node.tau, Math.ceil(totalArc / step));
      var kappa = sgn / rho;
      for (var k = 1; k <= n; k++) {
        var frac = k / n;
        var ang = alpha0 + sgn * TWO_PI * node.tau * frac;
        var px = cx + rho * Math.cos(ang);
        var py = cy + rho * Math.sin(ang);
        var pth = mod2pi(ang + sgn * HALF_PI);
        tCur = t0 + (totalArc * frac) / speed;
        samples.push({ t: tCur, x: px, y: py, theta: pth, kappa: kappa, phase: 'dwell', targetId: targetId });
      }
      // Exact loop closure back to node
      var endS = samples[samples.length - 1];
      endS.x = node.x;
      endS.y = node.y;
      endS.theta = mod2pi(node.th);
      segments.push({
        phase: 'dwell',
        beh: node.beh,
        tau: node.tau,
        targetIdx: node.targetIdx,
        targetId: targetId,
        tStart: t0,
        tEnd: tCur,
        duration: tCur - t0,
        sampleStart: Math.max(0, idxStart),
        sampleEnd: samples.length - 1,
        node: node
      });
      return tCur - t0;
    }

    // 1. Initial maneuver v0 -> v1
    var initDur = appendDubins(graph.v0, nodes[0], 'initial', 0, nodes[0].targetIdx + 1);
    var closedStartIdx = samples.length - 1;

    // 2. Closed repeatable tour v1 -> v2 -> ... -> vM -> v1 with tau_j dwell loops at each v_k
    var dwellTotal = 0;
    var transitTotal = 0;
    for (var i = 0; i < M; i++) {
      dwellTotal += appendDwellLoops(nodes[i]);
      var nxt = nodes[(i + 1) % M];
      transitTotal += appendDubins(nodes[i], nxt, 'transit', nodes[i].targetIdx + 1, nxt.targetIdx + 1);
    }

    // Verify strict VIS_j containment for every dwell sample & curvature bound |kappa| <= 1/r
    var allVisOk = true;
    var maxAbsKappa = 0;
    for (var s = 0; s < samples.length; s++) {
      var sp = samples[s];
      if (Math.abs(sp.kappa) > maxAbsKappa) maxAbsKappa = Math.abs(sp.kappa);
      if (sp.phase === 'dwell' && sp.targetId > 0) {
        if (!pointInVis(sp.x, sp.y, graph.regions[sp.targetId - 1], 1e-2)) {
          allVisOk = false;
        }
      }
    }

    var pClosed0 = samples[closedStartIdx];
    var pClosed1 = samples[samples.length - 1];
    var closurePosErr = Math.hypot(pClosed1.x - pClosed0.x, pClosed1.y - pClosed0.y);
    var closureThErr = Math.abs(wrapPi(pClosed1.theta - pClosed0.theta));

    return {
      order: solution.order.slice(),
      nodes: nodes,
      segments: segments,
      samples: samples,
      initTime: initDur,
      closedTime: dwellTotal + transitTotal,
      dwellTimeTotal: dwellTotal,
      transitTimeTotal: transitTotal,
      totalMissionTime: tCur,
      maxAbsKappa: maxAbsKappa,
      closurePosErr: closurePosErr,
      closureThErr: closureThErr,
      allVisOk: allVisOk,
      epsSatisfied: initDur <= solution.eps + 1e-4
    };
  }

  function sampleAtTime(traj, tQuery) {
    if (!traj || !traj.samples || !traj.samples.length) return null;
    var samples = traj.samples;
    var T = traj.totalMissionTime;
    if (T <= 1e-9) return samples[0];
    var t = clamp(tQuery, 0, T);
    var lo = 0, hi = samples.length - 1;
    while (lo + 1 < hi) {
      var mid = (lo + hi) >> 1;
      if (samples[mid].t <= t) lo = mid;
      else hi = mid;
    }
    var a = samples[lo], b = samples[hi];
    var dt = b.t - a.t;
    if (dt < 1e-9) return a;
    var u = clamp((t - a.t) / dt, 0, 1);
    return {
      t: t,
      x: a.x + (b.x - a.x) * u,
      y: a.y + (b.y - a.y) * u,
      theta: mod2pi(a.theta + wrapPi(b.theta - a.theta) * u),
      kappa: a.kappa,
      phase: u < 0.5 ? a.phase : b.phase,
      targetId: u < 0.5 ? a.targetId : b.targetId
    };
  }

  function solve(opts) {
    var t0 = (typeof performance !== 'undefined' && performance.now) ? performance.now() : Date.now();
    var preset = PRESETS['peters-table1'];
    var targets = cloneTargets(opts.targets || preset.targets);
    var r = Number(opts.r !== undefined ? opts.r : preset.r);
    var altitude = Number(opts.altitude !== undefined ? opts.altitude : preset.altitude);
    var speed = Number(opts.speed !== undefined ? opts.speed : preset.speed);
    var v0 = opts.v0 ? { x: Number(opts.v0.x), y: Number(opts.v0.y), th: mod2pi(Number(opts.v0.th || 0)) } : { x: preset.v0.x, y: preset.v0.y, th: preset.v0.th };
    var eps = Number(opts.eps !== undefined ? opts.eps : preset.eps);
    var deltaTOverride = opts.deltaT !== undefined ? Number(opts.deltaT) : undefined;
    var includePareto = opts.includePareto !== false;
    var includeGreedy = Boolean(opts.includeGreedy);
    var fine = Boolean(opts.fine);

    var graph = buildGraph(targets, v0, r, speed, altitude, deltaTOverride, fine);
    if (!graph.feasible) {
      var tFail = (typeof performance !== 'undefined' && performance.now) ? performance.now() : Date.now();
      return {
        feasible: false,
        reason: graph.reason,
        regions: graph.regions,
        solution: null,
        trajectory: null,
        pareto: [],
        greedy: null,
        greedyTrajectory: null,
        minV0Time: INF,
        computeMs: tFail - t0
      };
    }

    var solution = solveEpsilonGTSP(graph, eps);
    var trajectory = solution ? buildRouteTrajectory(solution, graph) : null;

    var pareto = [];
    if (includePareto) {
      var eMin = Math.max(5, Math.floor(graph.minV0Time / 5) * 5);
      var eMax = Math.max(eMin + 120, Math.ceil(Math.max(eps, eMin + 140) / 10) * 10);
      var epsList = [];
      var nPts = 16;
      for (var k = 0; k <= nPts; k++) {
        epsList.push(eMin + (eMax - eMin) * k / nPts);
      }
      pareto = computeParetoFront(graph, epsList);
    }

    var greedy = null;
    var greedyTrajectory = null;
    if (includeGreedy && solution) {
      greedy = solveGreedyBaseline(graph, eps);
      if (greedy) greedyTrajectory = buildRouteTrajectory(greedy, graph);
    }

    var t1 = (typeof performance !== 'undefined' && performance.now) ? performance.now() : Date.now();
    return {
      feasible: Boolean(trajectory),
      reason: trajectory ? '' : ('No target configuration is reachable within epsilon = ' + eps.toFixed(0) + ' s (min reachable: ' + graph.minV0Time.toFixed(1) + ' s).'),
      regions: graph.regions,
      minV0Time: graph.minV0Time,
      solution: solution,
      trajectory: trajectory,
      pareto: pareto,
      greedy: greedy,
      greedyTrajectory: greedyTrajectory,
      computeMs: t1 - t0
    };
  }

  var api = {
    PRESETS: PRESETS,
    cloneTargets: cloneTargets,
    buildVisibilityRegion: buildVisibilityRegion,
    pointInVis: pointInVis,
    buildGraph: buildGraph,
    solveEpsilonGTSP: solveEpsilonGTSP,
    solveGreedyBaseline: solveGreedyBaseline,
    computeParetoFront: computeParetoFront,
    buildRouteTrajectory: buildRouteTrajectory,
    sampleAtTime: sampleAtTime,
    dubinsLengthFast: dubinsLengthFast,
    dubinsShortest: dubinsShortest,
    solve: solve
  };

  if (typeof module !== 'undefined' && module.exports) module.exports = api;
  if (global) global.VisibilityDwellTours = api;
})(typeof window !== 'undefined' ? window : globalThis);
