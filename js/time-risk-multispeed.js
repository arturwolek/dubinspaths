// Time-risk optimal multi-speed Dubins motion planner (T*-Lite).
// Clean-room implementation based on J. P. Wilson, Z. Shen, S. Gupta, and
// T. A. Wettergren, "T*-Lite: A Fast Time-Risk Optimal Motion Planning
// Algorithm for Multi-Speed Autonomous Vehicles," Global Oceans 2020, pp. 1-6.
//
// Core components:
//  1. 4D configuration space (x, y, theta, v) sampling-based RRT* with
//     parent selection and tree rewiring.
//  2. Closed-form Generalized Multi-speed Dubins Motion-model (GMDM)
//     kinodynamic steering across all six words (LSL, LSR, RSL, RSR, LRL, RLR)
//     with exact speed-dependent turning radii R(v) = v / u_max.
//  3. Exact T* time-risk cost J(gamma) = R(gamma) * T(gamma) combining
//     travel time T with collision-time risk factor R = (max risk)^k,
//     where k = 4 * alpha for normalized risk weight alpha in [0, 1].
//
// Pure ASCII JavaScript. No DOM access.

(function (root) {
  'use strict';

  var TAU = 2 * Math.PI;
  var HALF_PI = 0.5 * Math.PI;
  var WORDS = ['LSL', 'LSR', 'RSL', 'RSR', 'LRL', 'RLR'];
  var WORD_DIRS = {
    LSL: [1, 0, 1],
    LSR: [1, 0, -1],
    RSL: [-1, 0, 1],
    RSR: [-1, 0, -1],
    LRL: [1, -1, 1],
    RLR: [-1, 1, -1]
  };

  var WORLD_W = 30.0;
  var WORLD_H = 30.0;
  var GRID_N = 150;
  var BODY_MARGIN = 0.28;
  var WALL_MARGIN = 0.55;
  var LAT_FACTOR = 1.75;

  var DEFAULTS = {
    vMin: 0.50,
    vMid: 0.75,
    vMax: 1.00,
    uMax: 0.50,
    tStar: 6.0,
    alpha: 0.50,
    kScale: 4.0
  };

  var SPEEDS = [DEFAULTS.vMin, DEFAULTS.vMid, DEFAULTS.vMax];

  var PRESETS = {
    'strait-bypass': {
      id: 'strait-bypass',
      name: 'Narrow strait vs wide safe bypass',
      start: { x: 2.6, y: 13.5, th: 0.0 },
      goal: { x: 27.4, y: 13.5, th: 0.0 },
      uMax: 0.50,
      alpha: 0.50,
      obstacles: [
        { x: 12.6, y: 17.30, r: 2.35 },
        { x: 12.6, y: 9.70, r: 2.35 },
        { x: 17.4, y: 17.30, r: 2.35 },
        { x: 17.4, y: 9.70, r: 2.35 },
        { x: 15.0, y: 21.8, r: 2.05 },
        { x: 15.0, y: 4.0, r: 2.65 }
      ]
    },
    'archipelago': {
      id: 'archipelago',
      name: 'Cluttered archipelago slalom',
      start: { x: 2.8, y: 3.6, th: 0.55 },
      goal: { x: 26.8, y: 26.2, th: 0.45 },
      uMax: 0.50,
      alpha: 0.50,
      obstacles: [
        { x: 8.6, y: 9.2, r: 2.05 },
        { x: 13.8, y: 14.4, r: 2.25 },
        { x: 19.6, y: 19.8, r: 2.10 },
        { x: 15.6, y: 7.4, r: 2.15 },
        { x: 8.4, y: 17.8, r: 2.10 },
        { x: 22.4, y: 11.6, r: 2.20 },
        { x: 14.2, y: 22.8, r: 1.95 },
        { x: 24.4, y: 20.6, r: 1.65 }
      ]
    },
    'chicane': {
      id: 'chicane',
      name: 'Tight chicane speed-down corridor',
      start: { x: 2.8, y: 7.5, th: 0.0 },
      goal: { x: 27.2, y: 22.5, th: 0.0 },
      uMax: 0.50,
      alpha: 0.50,
      obstacles: [
        { x: 10.2, y: 12.6, r: 2.40 },
        { x: 10.2, y: 17.4, r: 2.30 },
        { x: 10.2, y: 22.0, r: 2.15 },
        { x: 19.8, y: 8.0, r: 2.15 },
        { x: 19.8, y: 12.6, r: 2.30 },
        { x: 19.8, y: 17.4, r: 2.40 },
        { x: 15.0, y: 3.6, r: 1.90 },
        { x: 15.0, y: 26.4, r: 1.90 }
      ]
    },
    'harbour': {
      id: 'harbour',
      name: 'Harbour entrance obstacle field',
      start: { x: 2.8, y: 25.0, th: -0.45 },
      goal: { x: 27.0, y: 5.5, th: -0.35 },
      uMax: 0.50,
      alpha: 0.50,
      obstacles: [
        { x: 11.2, y: 19.6, r: 2.30 },
        { x: 15.2, y: 17.0, r: 2.10 },
        { x: 14.8, y: 10.4, r: 2.25 },
        { x: 19.4, y: 8.8, r: 2.05 },
        { x: 7.6, y: 12.2, r: 2.15 },
        { x: 22.2, y: 16.8, r: 2.15 },
        { x: 18.6, y: 23.6, r: 2.15 },
        { x: 9.8, y: 5.2, r: 1.95 }
      ]
    }
  };

  function clamp(v, lo, hi) {
    return v < lo ? lo : (v > hi ? hi : v);
  }

  function wrapAngle(a) {
    var r = ((a % TAU) + TAU) % TAU;
    return r > Math.PI ? r - TAU : r;
  }

  function mod2pi(a) {
    var r = ((a % TAU) + TAU) % TAU;
    return TAU - r < 1e-11 ? 0.0 : r;
  }

  function sweepAngle(dir, from, to) {
    var diff = mod2pi(dir * (to - from));
    return diff > TAU - 1e-9 ? 0.0 : diff;
  }

  // Deterministic Mulberry32 PRNG for reproducible 4D RRT* trees.
  function makeRng(seed) {
    var s = seed >>> 0;
    return function () {
      s = (s + 0x6D2B79F5) >>> 0;
      var t = Math.imul(s ^ (s >>> 15), 1 | s);
      t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
      return ((t ^ (t >>> 14)) >>> 0) / 4294967296.0;
    };
  }

  // Halton radical inverse for low-discrepancy quasi-random 4D sampling.
  function halton(idx, base) {
    var f = 1.0;
    var r = 0.0;
    var i = idx;
    while (i > 0) {
      f /= base;
      r += f * (i % base);
      i = Math.floor(i / base);
    }
    return r;
  }

  function sceneHash(start, goal, obstacles, uMax) {
    var h = 2166136261 >>> 0;
    function mix(val) {
      var iv = Math.round(val * 100);
      h ^= (iv & 0xffff);
      h = Math.imul(h, 16777619) >>> 0;
    }
    mix(start.x); mix(start.y); mix(start.th * 10);
    mix(goal.x); mix(goal.y); mix(goal.th * 10);
    mix(uMax * 100);
    for (var i = 0; i < obstacles.length; i++) {
      mix(obstacles[i].x); mix(obstacles[i].y); mix(obstacles[i].r);
    }
    return h >>> 0;
  }

  // Exact clearance to nearest obstacle surface (negative inside obstacle).
  function obstacleClearance(x, y, obstacles) {
    var best = 1e9;
    for (var i = 0; i < obstacles.length; i++) {
      var o = obstacles[i];
      var d = Math.hypot(x - o.x, y - o.y) - o.r;
      if (d < best) best = d;
    }
    return best;
  }

  // Exact clearance to arena boundary walls.
  function wallClearance(x, y) {
    var dx = x < WORLD_W - x ? x : WORLD_W - x;
    var dy = y < WORLD_H - y ? y : WORLD_H - y;
    return dx < dy ? dx : dy;
  }

  function isPointFree(x, y, obstacles, margin) {
    var m = margin === undefined ? BODY_MARGIN : margin;
    if (x < WALL_MARGIN || x > WORLD_W - WALL_MARGIN || y < WALL_MARGIN || y > WORLD_H - WALL_MARGIN) {
      return false;
    }
    for (var i = 0; i < obstacles.length; i++) {
      var o = obstacles[i];
      var dx = x - o.x;
      var dy = y - o.y;
      var lim = o.r + m;
      if (dx * dx + dy * dy < lim * lim) return false;
    }
    return true;
  }

  function clampPoseSafe(pose, obstacles, margin) {
    var m = margin === undefined ? BODY_MARGIN + 0.35 : margin;
    var x = clamp(pose.x, WALL_MARGIN + 0.3, WORLD_W - WALL_MARGIN - 0.3);
    var y = clamp(pose.y, WALL_MARGIN + 0.3, WORLD_H - WALL_MARGIN - 0.3);
    for (var iter = 0; iter < 6; iter++) {
      var pushed = false;
      for (var i = 0; i < obstacles.length; i++) {
        var o = obstacles[i];
        var dx = x - o.x;
        var dy = y - o.y;
        var dist = Math.hypot(dx, dy);
        var minD = o.r + m;
        if (dist < minD) {
          if (dist < 1e-6) {
            dx = 1.0; dy = 0.0; dist = 1.0;
          }
          x = o.x + (dx / dist) * (minD + 0.02);
          y = o.y + (dy / dist) * (minD + 0.02);
          pushed = true;
        }
      }
      x = clamp(x, WALL_MARGIN + 0.3, WORLD_W - WALL_MARGIN - 0.3);
      y = clamp(y, WALL_MARGIN + 0.3, WORLD_H - WALL_MARGIN - 0.3);
      if (!pushed) break;
    }
    return { x: x, y: y, th: wrapAngle(pose.th || 0) };
  }

  // Exact forward tangent ray collision distance d_ray from (x, y) along heading th
  // to the nearest circular obstacle (Eq. 6 of Wilson et al. 2020).
  function rayObstacleDistance(x, y, th, obstacles, maxRange) {
    var ct = Math.cos(th);
    var st = Math.sin(th);
    var best = maxRange;
    for (var i = 0; i < obstacles.length; i++) {
      var o = obstacles[i];
      var dx = o.x - x;
      var dy = o.y - y;
      var proj = dx * ct + dy * st;
      if (proj <= 0.0) continue;
      var rEff = o.r + BODY_MARGIN * 0.5;
      if (proj - rEff >= best) continue;
      var perpSq = dx * dx + dy * dy - proj * proj;
      var rSq = rEff * rEff;
      if (perpSq < rSq) {
        var hit = proj - Math.sqrt(rSq - perpSq);
        if (hit < 0.0) hit = 0.005;
        if (hit < best) best = hit;
      }
    }
    return best;
  }

  // Exact T* instantaneous state risk (Eq. 6-7 of Wilson et al. 2020):
  //   t_c = d_ray / v,
  //   risk(p) = 1 + ln(t* / t_c)  if t_c < t*, else 1.
  // Uses forward tangent ray collision distance d_ray ONLY (no lateral factor).
  function stateRisk(x, y, th, v, obstacles, tStar) {
    var dObs = obstacleClearance(x, y, obstacles);
    var maxRange = v * tStar + 0.1;
    var dRay = rayObstacleDistance(x, y, th, obstacles, maxRange);
    var tCol = dRay / Math.max(0.05, v);
    var riskVal = 1.0;
    if (tCol < tStar) {
      riskVal = 1.0 + Math.log(tStar / Math.max(0.02, tCol));
    }
    return {
      risk: riskVal,
      excessRisk: riskVal - 1.0,
      tCol: tCol,
      dObs: dObs,
      dRay: dRay,
      dEff: dRay
    };
  }

  // Omnidirectional spatial risk field (for heatmap visualization at reference speed vRef).
  function buildRiskGrid(obstacles, tStar, vRef) {
    var n = GRID_N;
    var clr = new Float32Array(n * n);
    var risk = new Float32Array(n * n);
    var dx = WORLD_W / n;
    var dy = WORLD_H / n;
    for (var j = 0; j < n; j++) {
      var y = (j + 0.5) * dy;
      for (var i = 0; i < n; i++) {
        var x = (i + 0.5) * dx;
        var idx = j * n + i;
        var d = obstacleClearance(x, y, obstacles);
        clr[idx] = d;
        if (d <= 0.0) {
          risk[idx] = -1.0;
        } else {
          var tCol = (LAT_FACTOR * Math.max(0.01, d)) / vRef;
          risk[idx] = tCol < tStar ? Math.log(tStar / Math.max(0.02, tCol)) : 0.0;
        }
      }
    }
    return { n: n, clr: clr, risk: risk, dx: dx, dy: dy };
  }

  // Advance pose along one GMDM elementary motion primitive (Eq. 4a-4c).
  function advancePrimitive(x, y, th, dir, v, tau, uMax) {
    if (dir === 0) {
      var ds = v * tau;
      return {
        x: x + ds * Math.cos(th),
        y: y + ds * Math.sin(th),
        th: th
      };
    }
    var rSigned = dir * (v / uMax);
    var nextTh = th + dir * uMax * tau;
    return {
      x: x - rSigned * Math.sin(th) + rSigned * Math.sin(nextTh),
      y: y + rSigned * Math.cos(th) - rSigned * Math.cos(nextTh),
      th: nextTh
    };
  }

  // Closed-form GMDM solver for one CSC word (LSL, LSR, RSL, RSR).
  // Note: geometry (a1, Ls, a3) depends only on v1 and v3, NOT on v2!
  function solveCSCGeometry(p0, p1, word, v1, v3, uMax) {
    var dirs = WORD_DIRS[word];
    var d1 = dirs[0];
    var d3 = dirs[2];
    var r1 = d1 * v1 / uMax;
    var r3 = d3 * v3 / uMax;
    var c1x = p0.x - r1 * Math.sin(p0.th);
    var c1y = p0.y + r1 * Math.cos(p0.th);
    var c3x = p1.x - r3 * Math.sin(p1.th);
    var c3y = p1.y + r3 * Math.cos(p1.th);
    var dx = c3x - c1x;
    var dy = c3y - c1y;
    var D = Math.hypot(dx, dy);
    var dr = r3 - r1;
    var sq = D * D - dr * dr;
    if (sq < -1e-9) return null;
    var Ls = Math.sqrt(Math.max(0.0, sq));
    var phi = Math.atan2(dy, dx);
    var thMid = D > 1e-10 ? phi - Math.asin(clamp(dr / D, -1.0, 1.0)) : p0.th;
    var a1 = sweepAngle(d1, p0.th, thMid);
    var a3 = sweepAngle(d3, thMid, p1.th);
    var tau1 = a1 / uMax;
    var tau3 = a3 / uMax;
    var length = v1 * tau1 + Ls + v3 * tau3;

    // Verify endpoint closure to guarantee geometric accuracy.
    var m1 = advancePrimitive(p0.x, p0.y, p0.th, d1, v1, tau1, uMax);
    var m2 = advancePrimitive(m1.x, m1.y, m1.th, 0, 1.0, Ls, uMax);
    var m3 = advancePrimitive(m2.x, m2.y, m2.th, d3, v3, tau3, uMax);
    var err = Math.hypot(m3.x - p1.x, m3.y - p1.y);
    if (err > 1e-3) return null;

    return {
      word: word,
      dirs: dirs,
      v1: v1,
      v3: v3,
      tau1: tau1,
      Ls: Ls,
      tau3: tau3,
      length: length,
      isCCC: false
    };
  }

  // Closed-form GMDM solver for one CCC word (LRL, RLR).
  function solveCCCWord(p0, p1, word, v1, v2, v3, uMax) {
    var dirs = WORD_DIRS[word];
    var d1 = dirs[0];
    var d2 = dirs[1];
    var d3 = dirs[2];
    var rho1 = v1 / uMax;
    var rho2 = v2 / uMax;
    var rho3 = v3 / uMax;
    var r1 = d1 * rho1;
    var r3 = d3 * rho3;
    var c1x = p0.x - r1 * Math.sin(p0.th);
    var c1y = p0.y + r1 * Math.cos(p0.th);
    var c3x = p1.x - r3 * Math.sin(p1.th);
    var c3y = p1.y + r3 * Math.cos(p1.th);
    var dx = c3x - c1x;
    var dy = c3y - c1y;
    var D = Math.hypot(dx, dy);
    var s12 = rho1 + rho2;
    var s23 = rho2 + rho3;
    if (D < 1e-9 || D > s12 + s23 + 1e-9 || D < Math.abs(s12 - s23) - 1e-9) {
      return null;
    }
    var cosG1 = clamp((D * D + s12 * s12 - s23 * s23) / (2.0 * D * s12), -1.0, 1.0);
    var g1 = Math.acos(cosG1);
    var phi = Math.atan2(dy, dx);

    var best = null;
    for (var sIdx = 0; sIdx < 2; sIdx++) {
      var sgn = sIdx === 0 ? 1.0 : -1.0;
      var psi12 = phi + sgn * g1;
      var c2x = c1x + s12 * Math.cos(psi12);
      var c2y = c1y + s12 * Math.sin(psi12);
      var psi23 = Math.atan2(c3y - c2y, c3x - c2x);

      var th1 = psi12 + d1 * HALF_PI;
      var th2 = psi23 + Math.PI + d3 * HALF_PI;
      var a1 = sweepAngle(d1, p0.th, th1);
      var a2 = sweepAngle(d2, th1, th2);
      var a3 = sweepAngle(d3, th2, p1.th);
      var tau1 = a1 / uMax;
      var tau2 = a2 / uMax;
      var tau3 = a3 / uMax;

      var m1 = advancePrimitive(p0.x, p0.y, p0.th, d1, v1, tau1, uMax);
      var m2 = advancePrimitive(m1.x, m1.y, m1.th, d2, v2, tau2, uMax);
      var m3 = advancePrimitive(m2.x, m2.y, m2.th, d3, v3, tau3, uMax);
      var err = Math.hypot(m3.x - p1.x, m3.y - p1.y);
      var angErr = Math.abs(wrapAngle(m3.th - p1.th));
      if (err > 1e-3 || angErr > 1e-2) continue;

      var time = tau1 + tau2 + tau3;
      if (!best || time < best.time) {
        best = {
          word: word,
          dirs: dirs,
          v: [v1, v2, v3],
          tau: [tau1, tau2, tau3],
          time: time,
          length: v1 * tau1 + v2 * tau2 + v3 * tau3,
          isCCC: true
        };
      }
    }
    return best;
  }

  // Check collision and evaluate T* risk statistics along a GMDM curve.
  // Returns null if colliding with any obstacle or arena wall.
  function evaluateCurveCollisionAndRisk(p0, dirs, vArr, tauArr, uMax, obstacles, tStar) {
    var x = p0.x;
    var y = p0.y;
    var th = p0.th;
    var totalT = tauArr[0] + tauArr[1] + tauArr[2];
    if (totalT <= 1e-9) {
      var sr0 = stateRisk(x, y, th, vArr[0], obstacles, tStar);
      if (sr0.dObs < BODY_MARGIN) return null;
      return {
        time: 0.0,
        length: 0.0,
        maxRisk: sr0.risk,
        integRisk: 0.0,
        minClr: sr0.dObs
      };
    }

    var maxRisk = 1.0;
    var integRisk = 0.0;
    var minClr = 1e9;
    var totalLen = 0.0;

    // Check initial pose using the speed of the first active (nonzero-duration) segment
    if (!isPointFree(x, y, obstacles, BODY_MARGIN)) return null;
    var vStart = vArr[0];
    for (var s0 = 0; s0 < 3; s0++) {
      if (tauArr[s0] > 1e-10) { vStart = vArr[s0]; break; }
    }
    var sInit = stateRisk(x, y, th, vStart, obstacles, tStar);
    if (sInit.risk > maxRisk) maxRisk = sInit.risk;
    if (sInit.dObs < minClr) minClr = sInit.dObs;

    for (var seg = 0; seg < 3; seg++) {
      var tau = tauArr[seg];
      if (tau <= 1e-10) continue;
      var v = vArr[seg];
      var d = dirs[seg];
      var segLen = v * tau;
      totalLen += segLen;

      // Dense collision check (spacing <= 0.20 m) + exact T* forward-ray risk evaluation
      var nSteps = Math.max(2, Math.ceil(segLen / 0.20));
      var dt = tau / nSteps;
      var riskStride = Math.max(1, Math.floor(nSteps / 8));

      for (var j = 1; j <= nSteps; j++) {
        var nxt = advancePrimitive(x, y, th, d, v, dt, uMax);
        x = nxt.x;
        y = nxt.y;
        th = nxt.th;

        if (!isPointFree(x, y, obstacles, BODY_MARGIN)) return null;

        // Evaluate risk at M interpolated states along each segment (and endpoints)
        if (j === nSteps || (j % riskStride === 0)) {
          var sr = stateRisk(x, y, th, v, obstacles, tStar);
          if (sr.risk > maxRisk) maxRisk = sr.risk;
          if (sr.dObs < minClr) minClr = sr.dObs;
          integRisk += sr.excessRisk * (dt * (j === nSteps ? (nSteps % riskStride || riskStride) : riskStride));
        } else {
          var dObs = obstacleClearance(x, y, obstacles);
          if (dObs < minClr) minClr = dObs;
        }
      }
    }

    return {
      time: totalT,
      length: totalLen,
      maxRisk: maxRisk,
      integRisk: integRisk,
      minClr: minClr
    };
  }

  // Fast collision check for a CSC curve geometry (independent of v2).
  // Also collects dense geometry samples along segment 0, 1, 2 so evaluating
  // all 3 middle speeds v2 takes almost zero extra geometry work!
  function checkCSCGeometryAndCollect(p0, geom, uMax, obstacles) {
    var x = p0.x;
    var y = p0.y;
    var th = p0.th;
    if (!isPointFree(x, y, obstacles, BODY_MARGIN)) return null;

    var segSamples = [[], [], []];
    var minClr = obstacleClearance(x, y, obstacles);

    var segSpecs = [
      { d: geom.dirs[0], v: geom.v1, tau: geom.tau1, len: geom.v1 * geom.tau1 },
      { d: 0, v: 1.0, tau: geom.Ls, len: geom.Ls },
      { d: geom.dirs[2], v: geom.v3, tau: geom.tau3, len: geom.v3 * geom.tau3 }
    ];

    var firstActiveSeg = 0;
    for (var s0 = 0; s0 < 3; s0++) {
      if (segSpecs[s0].len > 1e-9) { firstActiveSeg = s0; break; }
    }
    segSamples[firstActiveSeg].push({ x: x, y: y, th: th, dObs: minClr });

    for (var s = 0; s < 3; s++) {
      var sp = segSpecs[s];
      if (sp.len <= 1e-9) continue;
      var nSteps = Math.max(2, Math.ceil(sp.len / 0.20));
      var dt = sp.tau / nSteps;
      var stride = Math.max(1, Math.floor(nSteps / 8));
      for (var j = 1; j <= nSteps; j++) {
        var nxt = advancePrimitive(x, y, th, sp.d, sp.v, dt, uMax);
        x = nxt.x;
        y = nxt.y;
        th = nxt.th;
        if (!isPointFree(x, y, obstacles, BODY_MARGIN)) return null;
        var dObs = obstacleClearance(x, y, obstacles);
        if (dObs < minClr) minClr = dObs;
        if (j === nSteps || (j % stride === 0)) {
          segSamples[s].push({ x: x, y: y, th: th, dObs: dObs });
        }
      }
    }
    return { segSamples: segSamples, minClr: minClr };
  }

  // Evaluate T* risk for a pre-checked CSC geometry at a specific middle speed v2.
  function scoreCSCSamples(geom, checked, v2, obstacles, tStar) {
    var vArr = [geom.v1, v2, geom.v3];
    var tauArr = [geom.tau1, geom.Ls / v2, geom.tau3];
    var maxRisk = 1.0;
    var integRisk = 0.0;

    for (var s = 0; s < 3; s++) {
      var arr = checked.segSamples[s];
      if (arr.length === 0) continue;
      var v = vArr[s];
      var maxRange = v * tStar + 0.1;
      var dtPerPt = tauArr[s] / arr.length;
      for (var i = 0; i < arr.length; i++) {
        var pt = arr[i];
        var dRay = rayObstacleDistance(pt.x, pt.y, pt.th, obstacles, maxRange);
        var tCol = dRay / v;
        if (tCol < tStar) {
          var rk = 1.0 + Math.log(tStar / Math.max(0.02, tCol));
          if (rk > maxRisk) maxRisk = rk;
          integRisk += (rk - 1.0) * dtPerPt;
        }
      }
    }

    return {
      word: geom.word,
      dirs: geom.dirs,
      v: vArr,
      tau: tauArr,
      time: tauArr[0] + tauArr[1] + tauArr[2],
      length: geom.length,
      maxRisk: maxRisk,
      integRisk: integRisk,
      minClr: checked.minClr
    };
  }

  // Exact T* time-risk cost J(gamma) = (maxRisk)^k * time, with k = kScale * alpha.
  function edgeCost(edge, alpha) {
    var k = DEFAULTS.kScale * alpha;
    if (k <= 1e-9) return edge.time;
    return Math.pow(edge.maxRisk, k) * edge.time;
  }

  // GMDM local steering function: finds all Pareto-relevant collision-free GMDM
  // trajectories connecting 4D state p0 = (x, y, th, v1) to p1 = (x, y, th, v3)
  // across all 6 words and |v| = 3 middle speeds.
  // Returns { best, candidates } where best minimizes J(gamma) for risk weight alpha.
  function steerGMDM(p0, p1, uMax, obstacles, tStar, alpha, maxLen, speedSet) {
    var vList = speedSet || SPEEDS;
    var v1 = p0.v;
    var v3 = p1.v;
    var euclid = Math.hypot(p1.x - p0.x, p1.y - p0.y);
    var lenLimit = maxLen || Math.max(12.0, euclid * 2.2 + 4.0);

    var cands = [];
    var best = null;
    var bestJ = 1e18;

    // 1. Evaluate 4 CSC words (sorted by geometric length so shortest is checked first)
    var cscGeoms = [];
    for (var wi = 0; wi < 4; wi++) {
      var g = solveCSCGeometry(p0, p1, WORDS[wi], v1, v3, uMax);
      if (g && g.length <= lenLimit) cscGeoms.push(g);
    }
    cscGeoms.sort(function (a, b) { return a.length - b.length; });

    for (var gi = 0; gi < cscGeoms.length; gi++) {
      var geom = cscGeoms[gi];
      var checked = checkCSCGeometryAndCollect(p0, geom, uMax, obstacles);
      if (!checked) continue;

      // Score all |v| = 3 middle speeds (reusing collision-checked curve!)
      for (var si = 0; si < vList.length; si++) {
        var cand = scoreCSCSamples(geom, checked, vList[si], obstacles, tStar);
        cands.push(cand);
        var jVal = edgeCost(cand, alpha);
        if (jVal < bestJ) {
          bestJ = jVal;
          best = cand;
        }
      }
      // Only short-circuit after the shortest CSC word when risk is negligible (or pure min-time)
      if (gi === 0 && geom.length < euclid * 1.45 + 1.2 && (alpha <= 1e-4 || (best && best.maxRisk <= 1.001))) break;
    }

    // 2. Evaluate 2 CCC words only when endpoints are within CCC reach
    var maxR = Math.max(v1, v3, vList[vList.length - 1]) / uMax;
    if (euclid <= 4.2 * maxR + 0.5) {
      for (var ci = 4; ci < 6; ci++) {
        for (var vi = 0; vi < vList.length; vi++) {
          var ccc = solveCCCWord(p0, p1, WORDS[ci], v1, vList[vi], v3, uMax);
          if (!ccc || ccc.length > lenLimit) continue;
          var ev = evaluateCurveCollisionAndRisk(p0, ccc.dirs, ccc.v, ccc.tau, uMax, obstacles, tStar);
          if (!ev) continue;
          var candC = {
            word: ccc.word,
            dirs: ccc.dirs,
            v: ccc.v,
            tau: ccc.tau,
            time: ev.time,
            length: ev.length,
            maxRisk: ev.maxRisk,
            integRisk: ev.integRisk,
            minClr: ev.minClr
          };
          cands.push(candC);
          var jc = edgeCost(candC, alpha);
          if (jc < bestJ) {
            bestJ = jc;
            best = candC;
          }
        }
      }
    }

    return { best: best, candidates: cands };
  }

  // Keep only non-dominated (time, maxRisk) GMDM candidates between two 4D nodes
  // so the stored RRT*+GMDM roadmap stays tiny while exact for EVERY alpha in [0, 1].
  function filterParetoEdges(cands) {
    if (cands.length <= 1) return cands;
    cands.sort(function (a, b) {
      return a.time !== b.time ? a.time - b.time : a.maxRisk - b.maxRisk;
    });
    var out = [];
    var minRiskSoFar = 1e18;
    for (var i = 0; i < cands.length; i++) {
      var c = cands[i];
      if (c.maxRisk < minRiskSoFar - 1e-4) {
        out.push(c);
        minRiskSoFar = c.maxRisk;
      }
    }
    return out;
  }

  // Spatial hash for O(1) neighbor queries in the 4D RRT* tree.
  function createSpatialHash(cellSize) {
    var nx = Math.ceil(WORLD_W / cellSize);
    var ny = Math.ceil(WORLD_H / cellSize);
    var buckets = new Array(nx * ny);
    for (var i = 0; i < buckets.length; i++) buckets[i] = [];

    return {
      insert: function (node) {
        var cx = clamp(Math.floor(node.x / cellSize), 0, nx - 1);
        var cy = clamp(Math.floor(node.y / cellSize), 0, ny - 1);
        buckets[cy * nx + cx].push(node);
      },
      query: function (x, y, radius) {
        var rCell = Math.ceil(radius / cellSize);
        var cx0 = clamp(Math.floor(x / cellSize) - rCell, 0, nx - 1);
        var cx1 = clamp(Math.floor(x / cellSize) + rCell, 0, nx - 1);
        var cy0 = clamp(Math.floor(y / cellSize) - rCell, 0, ny - 1);
        var cy1 = clamp(Math.floor(y / cellSize) + rCell, 0, ny - 1);
        var rSq = radius * radius;
        var out = [];
        for (var cy = cy0; cy <= cy1; cy++) {
          for (var cx = cx0; cx <= cx1; cx++) {
            var b = buckets[cy * nx + cx];
            for (var k = 0; k < b.length; k++) {
              var n = b[k];
              var dx = n.x - x;
              var dy = n.y - y;
              if (dx * dx + dy * dy <= rSq) out.push(n);
            }
          }
        }
        return out;
      }
    };
  }

  // Propagate RRT* cost improvements to descendants after rewiring.
  function propagateRewire(nodes, children, rootId, alpha) {
    var stack = [rootId];
    while (stack.length > 0) {
      var uId = stack.pop();
      var u = nodes[uId];
      var kids = children[uId];
      for (var i = 0; i < kids.length; i++) {
        var vId = kids[i];
        var vNode = nodes[vId];
        if (vNode.parent !== uId || !vNode.parentEdge) continue;
        var newCost = u.cost + edgeCost(vNode.parentEdge, alpha);
        if (newCost < vNode.cost - 1e-9) {
          vNode.cost = newCost;
          stack.push(vId);
        }
      }
    }
  }

  // Build the T*-Lite 4D RRT* + GMDM tree and kinodynamic roadmap for a scene.
  // Samples 4D states (x, y, theta, v), connects via exact GMDM steering,
  // selects minimum time-risk parents, and rewires nearby vertices.
  function buildSceneRRTStar(start, goal, obstacles, uMax, tStar, initAlpha, opts) {
    var t0 = Date.now();
    var speedSet = (opts && opts.speedSet) ? opts.speedSet : SPEEDS;
    var nSamples = (opts && opts.nSamples) ? opts.nSamples : 380;
    var connRadius = 9.2;
    var kNearMax = 12;

    var seed = sceneHash(start, goal, obstacles, uMax);
    var rng = makeRng(seed ^ (speedSet.length === 1 ? 0x55AA3311 : 0x13579BDF));

    var nodes = [];
    var children = [];
    var adj = [];
    var spatial = createSpatialHash(4.5);

    function addNode(x, y, th, v, isGoal, isStart) {
      var id = nodes.length;
      var node = {
        id: id,
        x: x,
        y: y,
        th: wrapAngle(th),
        v: v,
        parent: -1,
        parentEdge: null,
        cost: isStart ? 0.0 : 1e18,
        isGoal: !!isGoal,
        isStart: !!isStart
      };
      nodes.push(node);
      children.push([]);
      adj.push([]);
      spatial.insert(node);
      return node;
    }

    function addAdjEdge(uId, vId, edge) {
      adj[uId].push({ to: vId, edge: edge });
    }

    // Create start state(s) at allowed initial speeds
    var startIds = [];
    for (var si = 0; si < speedSet.length; si++) {
      var sn = addNode(start.x, start.y, start.th, speedSet[si], false, true);
      startIds.push(sn.id);
    }

    // Goal states (added as target nodes for RRT* connections)
    var goalIds = [];
    for (var gi = 0; gi < speedSet.length; gi++) {
      var gn = addNode(goal.x, goal.y, goal.th, speedSet[gi], true, false);
      goalIds.push(gn.id);
    }

    // Try direct start -> goal GMDM connection when endpoints are within local reach
    var directDist = Math.hypot(goal.x - start.x, goal.y - start.y);
    if (directDist <= 12.0) {
      for (var s0 = 0; s0 < startIds.length; s0++) {
        for (var g0 = 0; g0 < goalIds.length; g0++) {
          var direct = steerGMDM(nodes[startIds[s0]], nodes[goalIds[g0]], uMax, obstacles, tStar, initAlpha, 16.0, speedSet);
          if (direct.candidates.length > 0) {
            var pared = filterParetoEdges(direct.candidates);
            for (var pi = 0; pi < pared.length; pi++) {
              addAdjEdge(startIds[s0], goalIds[g0], pared[pi]);
            }
            if (direct.best) {
              var jc = edgeCost(direct.best, initAlpha);
              if (jc < nodes[goalIds[g0]].cost) {
                nodes[goalIds[g0]].cost = jc;
                nodes[goalIds[g0]].parent = startIds[s0];
                nodes[goalIds[g0]].parentEdge = direct.best;
                children[startIds[s0]].push(goalIds[g0]);
              }
            }
          }
        }
      }
    }

    // Helper: pick an informed heading near obstacles or toward goal
    var sgAngle = Math.atan2(goal.y - start.y, goal.x - start.x);
    function sampleHeading(x, y, idx) {
      var mode = idx % 5;
      var toGoal = Math.atan2(goal.y - y, goal.x - x);
      if (mode === 0) {
        return wrapAngle(toGoal + (rng() - 0.5) * 0.70);
      }
      if (mode === 1) {
        // Tangent to nearest obstacle (helps smooth wrapping around circular rocks)
        var bestD = 1e9;
        var nearO = null;
        for (var i = 0; i < obstacles.length; i++) {
          var d = Math.hypot(x - obstacles[i].x, y - obstacles[i].y) - obstacles[i].r;
          if (d < bestD) { bestD = d; nearO = obstacles[i]; }
        }
        if (nearO && bestD < 5.0) {
          var rad = Math.atan2(y - nearO.y, x - nearO.x);
          var t1 = wrapAngle(rad + HALF_PI);
          var t2 = wrapAngle(rad - HALF_PI);
          var pick = Math.abs(wrapAngle(t1 - toGoal)) < Math.abs(wrapAngle(t2 - toGoal)) ? t1 : t2;
          return wrapAngle(pick + (rng() - 0.5) * 0.35);
        }
        return wrapAngle(toGoal + (rng() - 0.5) * 0.85);
      }
      if (mode === 2) {
        return wrapAngle(sgAngle + (rng() - 0.5) * 1.15);
      }
      if (mode === 3) {
        var fromStart = Math.atan2(y - start.y, x - start.x);
        return wrapAngle(0.5 * (fromStart + toGoal) + (rng() - 0.5) * 0.75);
      }
      return wrapAngle((rng() - 0.5) * TAU);
    }

    // Generate 4D free-space sample candidates using quasi-random Halton + jitter
    var samplePoints = [];
    var hIdx = 1;
    var attempts = 0;
    while (samplePoints.length < nSamples && attempts < nSamples * 6) {
      attempts++;
      var hx = halton(hIdx, 2);
      var hy = halton(hIdx, 3);
      hIdx++;
      var x = WALL_MARGIN + 0.5 + clamp(hx + (rng() - 0.5) * 0.04, 0.0, 1.0) * (WORLD_W - 2.0 * WALL_MARGIN - 1.0);
      var y = WALL_MARGIN + 0.5 + clamp(hy + (rng() - 0.5) * 0.04, 0.0, 1.0) * (WORLD_H - 2.0 * WALL_MARGIN - 1.0);
      if (!isPointFree(x, y, obstacles, BODY_MARGIN + 0.14)) continue;

      var dObs = obstacleClearance(x, y, obstacles);
      var th = sampleHeading(x, y, samplePoints.length);

      // Obstacle-aware 4D speed sampling: sample all speeds across the map,
      // biasing tighter-clearance zones toward vMin/vMid and open water toward vMax
      var v;
      if (speedSet.length === 1) {
        v = speedSet[0];
      } else {
        var uR = rng();
        if (dObs < 2.2) {
          v = uR < 0.52 ? speedSet[0] : (uR < 0.82 ? speedSet[1] : speedSet[2]);
        } else if (dObs < 3.6) {
          v = uR < 0.28 ? speedSet[0] : (uR < 0.65 ? speedSet[1] : speedSet[2]);
        } else {
          v = uR < 0.15 ? speedSet[0] : (uR < 0.38 ? speedSet[1] : speedSet[2]);
        }
      }
      samplePoints.push({ x: x, y: y, th: th, v: v, dObs: dObs });
    }

    // Sort samples roughly by projected progress along start->goal with random mixing
    // so the RRT* tree rapidly expands across both direct corridors and wide bypasses
    var sgDx = goal.x - start.x;
    var sgDy = goal.y - start.y;
    var sgDist = Math.max(1.0, Math.hypot(sgDx, sgDy));
    samplePoints.sort(function (a, b) {
      var pa = ((a.x - start.x) * sgDx + (a.y - start.y) * sgDy) / sgDist;
      var pb = ((b.x - start.x) * sgDx + (b.y - start.y) * sgDy) / sgDist;
      return pa - pb;
    });

    // Main T*-Lite 4D RRT* loop: parent selection + rewiring with GMDM steering
    for (var idx = 0; idx < samplePoints.length; idx++) {
      var sp = samplePoints[idx];
      var nearNodes = spatial.query(sp.x, sp.y, connRadius);
      if (nearNodes.length === 0) continue;

      // Filter and rank candidate parents by Euclidean + heading proxy
      var parentCands = [];
      for (var ni = 0; ni < nearNodes.length; ni++) {
        var u = nearNodes[ni];
        if (u.isGoal || u.cost >= 1e17) continue;
        var dx = sp.x - u.x;
        var dy = sp.y - u.y;
        var dist = Math.hypot(dx, dy);
        if (dist < 0.8 || dist > connRadius) continue;
        var dirAng = Math.atan2(dy, dx);
        var aOut = Math.abs(wrapAngle(dirAng - u.th));
        var aIn = Math.abs(wrapAngle(sp.th - dirAng));
        if (aOut > 1.75 && dist > 2.8) continue;
        if (aIn > 1.75 && dist > 2.8) continue;
        var score = dist + 1.25 * (aOut + aIn);
        parentCands.push({ node: u, dist: dist, score: score });
      }
      if (parentCands.length === 0) continue;

      parentCands.sort(function (a, b) { return a.score - b.score; });
      if (parentCands.length > kNearMax) parentCands.length = kNearMax;

      var bestParent = null;
      var bestParentEdge = null;
      var bestNewCost = 1e18;
      var incomingEdges = [];

      for (var pi2 = 0; pi2 < parentCands.length; pi2++) {
        var pu = parentCands[pi2].node;
        var maxEdgeLen = parentCands[pi2].dist * 1.65 + 3.2;
        var st = steerGMDM(pu, sp, uMax, obstacles, tStar, initAlpha, maxEdgeLen, speedSet);
        if (!st.best) continue;
        var paredIn = filterParetoEdges(st.candidates);
        incomingEdges.push({ fromId: pu.id, edges: paredIn });
        var candCost = pu.cost + edgeCost(st.best, initAlpha);
        if (candCost < bestNewCost) {
          bestNewCost = candCost;
          bestParent = pu;
          bestParentEdge = st.best;
        }
      }

      if (!bestParent) continue;

      // Add new 4D node to RRT* tree
      var newNode = addNode(sp.x, sp.y, sp.th, sp.v, false, false);
      newNode.parent = bestParent.id;
      newNode.parentEdge = bestParentEdge;
      newNode.cost = bestNewCost;
      children[bestParent.id].push(newNode.id);

      for (var ie = 0; ie < incomingEdges.length; ie++) {
        var rec = incomingEdges[ie];
        for (var ek = 0; ek < rec.edges.length; ek++) {
          addAdjEdge(rec.fromId, newNode.id, rec.edges[ek]);
        }
      }

      // RRT* Rewiring: test connecting newNode -> nearby existing non-start nodes
      var rewireCands = [];
      for (var ri = 0; ri < nearNodes.length; ri++) {
        var w = nearNodes[ri];
        if (w.isStart || w.id === bestParent.id) continue;
        var rdx = w.x - newNode.x;
        var rdy = w.y - newNode.y;
        var rDist = Math.hypot(rdx, rdy);
        if (rDist < 0.8 || rDist > connRadius) continue;
        var rAng = Math.atan2(rdy, rdx);
        var rOut = Math.abs(wrapAngle(rAng - newNode.th));
        var rIn = Math.abs(wrapAngle(w.th - rAng));
        if (rOut > 1.65 && rDist > 2.8) continue;
        if (rIn > 1.65 && rDist > 2.8) continue;
        rewireCands.push({ node: w, dist: rDist, score: rDist + 1.2 * (rOut + rIn) });
      }
      rewireCands.sort(function (a, b) { return a.score - b.score; });
      if (rewireCands.length > 8) rewireCands.length = 8;

      for (var rw = 0; rw < rewireCands.length; rw++) {
        var wn = rewireCands[rw].node;
        var stR = steerGMDM(newNode, wn, uMax, obstacles, tStar, initAlpha, rewireCands[rw].dist * 1.65 + 3.2, speedSet);
        if (!stR.best) continue;
        var paredOut = filterParetoEdges(stR.candidates);
        for (var pk = 0; pk < paredOut.length; pk++) {
          addAdjEdge(newNode.id, wn.id, paredOut[pk]);
        }
        var rewireCost = newNode.cost + edgeCost(stR.best, initAlpha);
        if (rewireCost < wn.cost - 1e-6) {
          wn.parent = newNode.id;
          wn.parentEdge = stR.best;
          wn.cost = rewireCost;
          children[newNode.id].push(wn.id);
          propagateRewire(nodes, children, wn.id, initAlpha);
        }
      }

      // Goal connection check whenever within goal connection radius
      var gDist = Math.hypot(goal.x - newNode.x, goal.y - newNode.y);
      if (gDist <= 11.5) {
        for (var gj = 0; gj < goalIds.length; gj++) {
          var gNode = nodes[goalIds[gj]];
          var stG = steerGMDM(newNode, gNode, uMax, obstacles, tStar, initAlpha, gDist * 1.75 + 3.5, speedSet);
          if (!stG.best) continue;
          var paredG = filterParetoEdges(stG.candidates);
          for (var pg = 0; pg < paredG.length; pg++) {
            addAdjEdge(newNode.id, gNode.id, paredG[pg]);
          }
          var gCost = newNode.cost + edgeCost(stG.best, initAlpha);
          if (gCost < gNode.cost - 1e-6) {
            gNode.parent = newNode.id;
            gNode.parentEdge = stG.best;
            gNode.cost = gCost;
            children[newNode.id].push(gNode.id);
          }
        }
      }
    }

    // Ensure at least one fallback connection if the goal was still unreachable
    // (for instance if the user drags goal into a tight alcove)
    var anyGoalConnected = false;
    for (var gc = 0; gc < goalIds.length; gc++) {
      if (nodes[goalIds[gc]].cost < 1e17) { anyGoalConnected = true; break; }
    }
    if (!anyGoalConnected) {
      var closestNodes = [];
      for (var ci2 = 0; ci2 < nodes.length; ci2++) {
        var nd = nodes[ci2];
        if (nd.isGoal || nd.cost >= 1e17) continue;
        closestNodes.push({ node: nd, d: Math.hypot(goal.x - nd.x, goal.y - nd.y) });
      }
      closestNodes.sort(function (a, b) { return a.d - b.d; });
      var lim = Math.min(24, closestNodes.length);
      for (var cf = 0; cf < lim; cf++) {
        var src = closestNodes[cf].node;
        for (var gf = 0; gf < goalIds.length; gf++) {
          var dst = nodes[goalIds[gf]];
          var stF = steerGMDM(src, dst, uMax, obstacles, tStar, initAlpha, closestNodes[cf].d * 2.2 + 6.0, speedSet);
          if (!stF.best) continue;
          var paredF = filterParetoEdges(stF.candidates);
          for (var pf = 0; pf < paredF.length; pf++) {
            addAdjEdge(src.id, dst.id, paredF[pf]);
          }
          var fc = src.cost + edgeCost(stF.best, initAlpha);
          if (fc < dst.cost) {
            dst.parent = src.id;
            dst.parentEdge = stF.best;
            dst.cost = fc;
          }
        }
      }
    }

    // Collect compact RRT* tree edge list for optional visualization
    var treeEdges = [];
    for (var ti = 0; ti < nodes.length; ti++) {
      var tn = nodes[ti];
      if (tn.parent >= 0 && tn.parentEdge) {
        treeEdges.push({
          from: { x: nodes[tn.parent].x, y: nodes[tn.parent].y, th: nodes[tn.parent].th },
          edge: tn.parentEdge
        });
      }
    }

    return {
      nodes: nodes,
      adj: adj,
      startIds: startIds,
      goalIds: goalIds,
      treeEdges: treeEdges,
      obstacles: obstacles,
      uMax: uMax,
      tStar: tStar,
      speedSet: speedSet,
      buildMs: Date.now() - t0
    };
  }

  // Binary min-heap for fast Dijkstra extraction on the 4D RRT*+GMDM roadmap.
  function createMinHeap() {
    var data = [];
    return {
      size: function () { return data.length; },
      push: function (item) {
        data.push(item);
        var i = data.length - 1;
        while (i > 0) {
          var p = (i - 1) >> 1;
          if (data[p].cost <= data[i].cost) break;
          var tmp = data[p]; data[p] = data[i]; data[i] = tmp;
          i = p;
        }
      },
      pop: function () {
        var top = data[0];
        var last = data.pop();
        if (data.length > 0) {
          data[0] = last;
          var i = 0;
          var n = data.length;
          while (true) {
            var l = 2 * i + 1;
            var r = l + 1;
            var s = i;
            if (l < n && data[l].cost < data[s].cost) s = l;
            if (r < n && data[r].cost < data[s].cost) s = r;
            if (s === i) break;
            var tmp = data[i]; data[i] = data[s]; data[s] = tmp;
            i = s;
          }
        }
        return top;
      }
    };
  }

  // Exact GMDM speed-chain dynamic programming + shortcutting along an extracted
  // RRT* waypoint sequence, minimizing exact T* time-risk cost J_alpha.
  function polishTrajectory(waypoints, edgesInit, uMax, obstacles, tStar, alpha, speedSet) {
    var pts = waypoints.slice();
    var edges = edgesInit.slice();

    // Pass 1: greedy GMDM shortcutting strictly reducing exact J_alpha
    var improved = true;
    var guard = 0;
    while (improved && guard < 8 && pts.length > 2) {
      improved = false;
      guard++;
      for (var i = 0; i < pts.length - 2; i++) {
        var maxJump = Math.min(pts.length - 1, i + 3);
        for (var j = maxJump; j >= i + 2; j--) {
          var oldCost = 0.0;
          for (var k = i; k < j; k++) oldCost += edgeCost(edges[k], alpha);
          var dist = Math.hypot(pts[j].x - pts[i].x, pts[j].y - pts[i].y);
          var bestCut = null;
          var bestCutCost = oldCost - 1e-4;
          var bestVi = pts[i].v;
          var bestVj = pts[j].v;

          // Try shortcut at current endpoint speeds
          var st = steerGMDM(pts[i], pts[j], uMax, obstacles, tStar, alpha, dist * 1.8 + 4.0, speedSet);
          if (st.best) {
            var sc = edgeCost(st.best, alpha);
            if (sc < bestCutCost) {
              bestCutCost = sc;
              bestCut = st.best;
            }
          }
          if (bestCut) {
            pts.splice(i + 1, j - i - 1);
            edges.splice(i, j - i, bestCut);
            pts[i].v = bestVi;
            pts[i + 1].v = bestVj;
            improved = true;
            break;
          }
        }
        if (improved) break;
      }
    }

    // Pass 1b: split long edges (> 7.0 m) that traverse spatially varying risk
    // into sub-waypoints so the DP speed chain can slow down strictly inside
    // obstacle halos and cruise at v_max in open water.
    if (alpha > 1e-4 && speedSet.length > 1) {
      var splitPts = [pts[0]];
      var splitEdges = [];
      for (var ei0 = 0; ei0 < edges.length; ei0++) {
        var ed0 = edges[ei0];
        var pA = pts[ei0];
        var pB = pts[ei0 + 1];
        if (ed0.length > 7.0 && ed0.maxRisk > 1.04) {
          var nSub = Math.min(4, Math.ceil(ed0.length / 5.5));
          var subTraj = sampleTrajectory([pA, pB], [ed0], uMax, obstacles, tStar);
          var subCuts = [pA];
          for (var sc = 1; sc < nSub; sc++) {
            var targetS = (sc / nSub) * subTraj.totalLength;
            var bestSm = subTraj.samples[0];
            for (var si2 = 0; si2 < subTraj.samples.length; si2++) {
              if (subTraj.samples[si2].s >= targetS) { bestSm = subTraj.samples[si2]; break; }
            }
            subCuts.push({ x: bestSm.x, y: bestSm.y, th: bestSm.th, v: bestSm.v });
          }
          subCuts.push(pB);
          var subOk = true;
          var newSubEdges = [];
          for (var sk = 0; sk < subCuts.length - 1; sk++) {
            var dSub = Math.hypot(subCuts[sk + 1].x - subCuts[sk].x, subCuts[sk + 1].y - subCuts[sk].y);
            var stSub = steerGMDM(subCuts[sk], subCuts[sk + 1], uMax, obstacles, tStar, alpha, dSub * 1.9 + 3.0, speedSet);
            if (!stSub.best) { subOk = false; break; }
            newSubEdges.push(stSub.best);
          }
          if (subOk) {
            for (var ak = 0; ak < newSubEdges.length; ak++) {
              splitEdges.push(newSubEdges[ak]);
              splitPts.push(subCuts[ak + 1]);
            }
            continue;
          }
        }
        splitEdges.push(ed0);
        splitPts.push(pB);
      }
      pts = splitPts;
      edges = splitEdges;
    }

    // Pass 2: exact 1D Dynamic Programming over all waypoint speeds v_i in speedSet
    // and all middle-segment speeds v2 in speedSet along the corridor!
    var m = pts.length;
    var ns = speedSet.length;
    if (m >= 2 && ns > 1) {
      var dpCost = [];
      var dpPrev = [];
      var dpEdge = [];
      for (var p = 0; p < m; p++) {
        dpCost.push(new Array(ns));
        dpPrev.push(new Array(ns));
        dpEdge.push(new Array(ns));
        for (var s = 0; s < ns; s++) {
          dpCost[p][s] = p === 0 ? 0.0 : 1e18;
          dpPrev[p][s] = -1;
          dpEdge[p][s] = null;
        }
      }

      for (var seg = 0; seg < m - 1; seg++) {
        var pa = pts[seg];
        var pb = pts[seg + 1];
        var dSeg = Math.hypot(pb.x - pa.x, pb.y - pa.y);
        var maxL = Math.max(edges[seg].length * 1.45, dSeg * 1.9 + 3.5);
        for (var s0 = 0; s0 < ns; s0++) {
          if (dpCost[seg][s0] >= 1e17) continue;
          var qa = { x: pa.x, y: pa.y, th: pa.th, v: speedSet[s0] };
          for (var s1 = 0; s1 < ns; s1++) {
            var qb = { x: pb.x, y: pb.y, th: pb.th, v: speedSet[s1] };
            var stP = steerGMDM(qa, qb, uMax, obstacles, tStar, alpha, maxL, speedSet);
            if (!stP.best) continue;
            var cTot = dpCost[seg][s0] + edgeCost(stP.best, alpha);
            if (cTot < dpCost[seg + 1][s1]) {
              dpCost[seg + 1][s1] = cTot;
              dpPrev[seg + 1][s1] = s0;
              dpEdge[seg + 1][s1] = stP.best;
            }
          }
        }
      }

      var bestEndS = -1;
      var bestEndCost = 1e18;
      for (var se = 0; se < ns; se++) {
        if (dpCost[m - 1][se] < bestEndCost) {
          bestEndCost = dpCost[m - 1][se];
          bestEndS = se;
        }
      }

      var origCost = 0.0;
      for (var oe = 0; oe < edges.length; oe++) origCost += edgeCost(edges[oe], alpha);

      if (bestEndS >= 0 && bestEndCost < origCost - 1e-6) {
        var newEdges = new Array(m - 1);
        var newSpeeds = new Array(m);
        var curS = bestEndS;
        for (var b = m - 1; b >= 1; b--) {
          newSpeeds[b] = speedSet[curS];
          newEdges[b - 1] = dpEdge[b][curS];
          curS = dpPrev[b][curS];
        }
        newSpeeds[0] = speedSet[curS];
        for (var u = 0; u < m; u++) {
          pts[u] = { x: pts[u].x, y: pts[u].y, th: pts[u].th, v: newSpeeds[u] };
        }
        edges = newEdges;
      }
    }

    return { waypoints: pts, edges: edges };
  }

  // Dense trajectory sampling for rendering, animation, diagnostics, and CSV export.
  function sampleTrajectory(waypoints, edges, uMax, obstacles, tStar) {
    var samples = [];
    var tAcc = 0.0;
    var sAcc = 0.0;
    var peakRisk = 1.0;
    var integRisk = 0.0;
    var minClr = 1e9;
    var maxKappaErr = 0.0;
    var timeBySpeed = [0.0, 0.0, 0.0];

    for (var ei = 0; ei < edges.length; ei++) {
      var p0 = waypoints[ei];
      var edge = edges[ei];
      var x = p0.x;
      var y = p0.y;
      var th = p0.th;

      for (var seg = 0; seg < 3; seg++) {
        var tau = edge.tau[seg];
        if (tau <= 1e-10) continue;
        var v = edge.v[seg];
        var d = edge.dirs[seg];
        var Rv = v / uMax;
        var kappa = d === 0 ? 0.0 : (d * uMax / v);
        var kappaErr = Math.abs(kappa) - (1.0 / Rv);
        if (kappaErr > maxKappaErr) maxKappaErr = kappaErr;

        if (v < 0.62) timeBySpeed[0] += tau;
        else if (v < 0.87) timeBySpeed[1] += tau;
        else timeBySpeed[2] += tau;

        var segLen = v * tau;
        var nSteps = Math.max(2, Math.ceil(segLen / 0.16));
        var dt = tau / nSteps;
        var ds = segLen / nSteps;

        var jStart = (samples.length === 0) ? 0 : 1;
        for (var j = jStart; j <= nSteps; j++) {
          if (j > 0) {
            var nxt = advancePrimitive(x, y, th, d, v, dt, uMax);
            x = nxt.x;
            y = nxt.y;
            th = nxt.th;
            tAcc += dt;
            sAcc += ds;
          }
          var sr = stateRisk(x, y, th, v, obstacles, tStar);
          if (sr.risk > peakRisk) peakRisk = sr.risk;
          if (sr.dObs < minClr) minClr = sr.dObs;
          if (j > 0) integRisk += sr.excessRisk * dt;

          samples.push({
            t: tAcc,
            s: sAcc,
            x: x,
            y: y,
            th: wrapAngle(th),
            v: v,
            Rv: Rv,
            kappa: kappa,
            dir: d,
            risk: sr.risk,
            excessRisk: sr.excessRisk,
            tCol: sr.tCol,
            dObs: sr.dObs,
            dRay: sr.dRay
          });
        }
      }
    }

    var meanSpeed = tAcc > 1e-9 ? sAcc / tAcc : 0.0;
    return {
      waypoints: waypoints,
      edges: edges,
      samples: samples,
      totalTime: tAcc,
      totalLength: sAcc,
      peakRisk: peakRisk,
      integRisk: integRisk,
      minClearance: minClr < 1e8 ? minClr : 0.0,
      meanSpeed: meanSpeed,
      maxKappaErr: maxKappaErr,
      timeBySpeed: timeBySpeed
    };
  }

  // Extract raw shortest path on the 4D RRT*+GMDM graph for a given alpha.
  function extractRawGraphPath(graph, alpha) {
    var n = graph.nodes.length;
    var dist = new Float64Array(n);
    var prevNode = new Int32Array(n);
    var prevEdge = new Array(n);
    for (var i = 0; i < n; i++) {
      dist[i] = 1e18;
      prevNode[i] = -1;
      prevEdge[i] = null;
    }

    var heap = createMinHeap();
    for (var s = 0; s < graph.startIds.length; s++) {
      var sid = graph.startIds[s];
      dist[sid] = 0.0;
      heap.push({ id: sid, cost: 0.0 });
    }

    while (heap.size() > 0) {
      var cur = heap.pop();
      if (cur.cost > dist[cur.id] + 1e-9) continue;
      var list = graph.adj[cur.id];
      for (var k = 0; k < list.length; k++) {
        var e = list[k];
        var nc = cur.cost + edgeCost(e.edge, alpha);
        if (nc < dist[e.to] - 1e-9) {
          dist[e.to] = nc;
          prevNode[e.to] = cur.id;
          prevEdge[e.to] = e.edge;
          heap.push({ id: e.to, cost: nc });
        }
      }
    }

    var bestGoal = -1;
    var bestCost = 1e18;
    for (var g = 0; g < graph.goalIds.length; g++) {
      var gid = graph.goalIds[g];
      if (dist[gid] < bestCost) {
        bestCost = dist[gid];
        bestGoal = gid;
      }
    }

    if (bestGoal < 0 || bestCost >= 1e17) return null;

    var revNodes = [];
    var revEdges = [];
    var curId = bestGoal;
    while (curId >= 0) {
      revNodes.push(graph.nodes[curId]);
      if (prevEdge[curId]) revEdges.push(prevEdge[curId]);
      curId = prevNode[curId];
    }
    revNodes.reverse();
    revEdges.reverse();

    var waypoints = revNodes.map(function (nd) {
      return { x: nd.x, y: nd.y, th: nd.th, v: nd.v };
    });
    return { waypoints: waypoints, edges: revEdges };
  }

  function finalizePolished(graph, raw, alpha) {
    var polished = polishTrajectory(
      raw.waypoints, raw.edges, graph.uMax, graph.obstacles, graph.tStar, alpha, graph.speedSet
    );
    var traj = sampleTrajectory(
      polished.waypoints, polished.edges, graph.uMax, graph.obstacles, graph.tStar
    );
    var costJ = 0.0;
    for (var ei = 0; ei < polished.edges.length; ei++) {
      costJ += edgeCost(polished.edges[ei], alpha);
    }
    traj.alpha = alpha;
    traj.k = DEFAULTS.kScale * alpha;
    traj.costJ = costJ;
    return traj;
  }

  // Extract optimal multi-speed trajectory on an existing 4D RRT*+GMDM graph for a given alpha.
  function solveGraphForAlpha(graph, alpha, extraCorridors) {
    var raw = extractRawGraphPath(graph, alpha);
    if (!raw) return null;
    var bestTraj = finalizePolished(graph, raw, alpha);

    // Also evaluate any alternate homotopy corridors (e.g., min-time or high-clearance
    // corridor) with exact GMDM speed-chain optimization at this alpha, keeping strictly
    // lower exact T* cost J_alpha.
    if (extraCorridors && extraCorridors.length > 0) {
      for (var ci = 0; ci < extraCorridors.length; ci++) {
        var altRaw = extraCorridors[ci];
        if (!altRaw) continue;
        var altTraj = finalizePolished(graph, altRaw, alpha);
        if (altTraj && altTraj.costJ < bestTraj.costJ - 1e-6) {
          bestTraj = altTraj;
        }
      }
    }
    return bestTraj;
  }

  // Binary-search interpolation along trajectory samples at time t.
  function sampleAtTime(traj, t) {
    if (!traj || !traj.samples || traj.samples.length === 0) return null;
    var arr = traj.samples;
    if (t <= arr[0].t) return arr[0];
    var last = arr[arr.length - 1];
    if (t >= last.t) return last;

    var lo = 0;
    var hi = arr.length - 1;
    while (hi - lo > 1) {
      var mid = (lo + hi) >> 1;
      if (arr[mid].t <= t) lo = mid;
      else hi = mid;
    }
    var a = arr[lo];
    var b = arr[hi];
    var dt = b.t - a.t;
    var u = dt > 1e-9 ? (t - a.t) / dt : 0.0;
    var dth = wrapAngle(b.th - a.th);
    return {
      t: t,
      s: a.s + u * (b.s - a.s),
      x: a.x + u * (b.x - a.x),
      y: a.y + u * (b.y - a.y),
      th: wrapAngle(a.th + u * dth),
      v: b.v,
      Rv: b.Rv,
      kappa: b.kappa,
      dir: b.dir,
      risk: a.risk + u * (b.risk - a.risk),
      excessRisk: a.excessRisk + u * (b.excessRisk - a.excessRisk),
      tCol: a.tCol + u * (b.tCol - a.tCol),
      dObs: a.dObs + u * (b.dObs - a.dObs),
      dRay: a.dRay + u * (b.dRay - a.dRay)
    };
  }

  // Full planner entry point with scene-graph caching so alpha slider sweeps
  // are instantaneous (< 5 ms) and strictly consistent along the Pareto curve.
  var cachedSceneKey = '';
  var cachedGraph = null;
  var cachedRiskGrid = null;
  var cachedPareto = null;
  var cachedMinTime = null;
  var cachedMinRisk = null;
  var cachedCorridors = null;

  function makeSceneKey(start, goal, obstacles, uMax, tStar) {
    var parts = [
      start.x.toFixed(3), start.y.toFixed(3), start.th.toFixed(3),
      goal.x.toFixed(3), goal.y.toFixed(3), goal.th.toFixed(3),
      uMax.toFixed(4), tStar.toFixed(2)
    ];
    for (var i = 0; i < obstacles.length; i++) {
      parts.push(obstacles[i].x.toFixed(2), obstacles[i].y.toFixed(2), obstacles[i].r.toFixed(2));
    }
    return parts.join('|');
  }

  function plan(cfg) {
    var tStartMs = Date.now();
    var presetId = cfg.preset || 'chicane';
    var preset = PRESETS[presetId] || PRESETS['chicane'];
    var obstacles = cfg.obstacles || preset.obstacles;
    var uMax = clamp(cfg.uMax !== undefined ? cfg.uMax : DEFAULTS.uMax, 0.25, 0.90);
    var tStar = clamp(cfg.tStar !== undefined ? cfg.tStar : DEFAULTS.tStar, 2.0, 10.0);
    var alpha = clamp(cfg.alpha !== undefined ? cfg.alpha : DEFAULTS.alpha, 0.0, 1.0);
    var start = clampPoseSafe(cfg.start || preset.start, obstacles, BODY_MARGIN + 0.30);
    var goal = clampPoseSafe(cfg.goal || preset.goal, obstacles, BODY_MARGIN + 0.30);

    var key = makeSceneKey(start, goal, obstacles, uMax, tStar);
    var rebuilt = false;

    if (cfg.forceRebuild || key !== cachedSceneKey || !cachedGraph) {
      rebuilt = true;
      cachedSceneKey = key;
      cachedRiskGrid = buildRiskGrid(obstacles, tStar, DEFAULTS.vMax);
      cachedGraph = buildSceneRRTStar(start, goal, obstacles, uMax, tStar, 0.50);

      // Harvest canonical homotopy corridors from the RRT*+GMDM graph at alpha=0 and alpha=1
      var raw0 = extractRawGraphPath(cachedGraph, 0.0);
      var raw1 = extractRawGraphPath(cachedGraph, 1.0);
      cachedCorridors = [];
      if (raw0) {
        var pol0 = polishTrajectory(raw0.waypoints, raw0.edges, uMax, obstacles, tStar, 0.0, SPEEDS);
        cachedCorridors.push({ waypoints: pol0.waypoints, edges: pol0.edges });
      }
      if (raw1) {
        var pol1 = polishTrajectory(raw1.waypoints, raw1.edges, uMax, obstacles, tStar, 1.0, SPEEDS);
        cachedCorridors.push({ waypoints: pol1.waypoints, edges: pol1.edges });
      }

      // Compute exact Pareto frontier across alpha in {0, 0.25, 0.5, 0.75, 1.0}
      var alphas = [0.0, 0.25, 0.50, 0.75, 1.0];
      cachedPareto = [];
      cachedMinTime = null;
      cachedMinRisk = null;
      for (var ai = 0; ai < alphas.length; ai++) {
        var a = alphas[ai];
        var tr = solveGraphForAlpha(cachedGraph, a, cachedCorridors);
        if (a === 0.0) cachedMinTime = tr;
        if (a === 1.0) cachedMinRisk = tr;
        if (tr) {
          cachedPareto.push({
            alpha: a,
            k: DEFAULTS.kScale * a,
            time: tr.totalTime,
            length: tr.totalLength,
            peakRisk: tr.peakRisk,
            integRisk: tr.integRisk,
            minClearance: tr.minClearance,
            meanSpeed: tr.meanSpeed,
            costJ: tr.costJ
          });
        }
      }
    }

    var active = solveGraphForAlpha(cachedGraph, alpha, cachedCorridors);
    var computeMs = Date.now() - tStartMs;

    return {
      presetId: presetId,
      presetName: preset.name,
      start: start,
      goal: goal,
      obstacles: obstacles,
      uMax: uMax,
      tStar: tStar,
      alpha: alpha,
      k: DEFAULTS.kScale * alpha,
      speeds: SPEEDS.slice(),
      radii: SPEEDS.map(function (v) { return v / uMax; }),
      active: active,
      minTime: cachedMinTime,
      minRisk: cachedMinRisk,
      pareto: cachedPareto ? cachedPareto.slice() : [],
      riskGrid: cachedRiskGrid,
      treeEdges: cachedGraph ? cachedGraph.treeEdges : [],
      nodeCount: cachedGraph ? cachedGraph.nodes.length : 0,
      rebuilt: rebuilt,
      computeMs: computeMs
    };
  }

  var api = {
    WORLD_W: WORLD_W,
    WORLD_H: WORLD_H,
    GRID_N: GRID_N,
    BODY_MARGIN: BODY_MARGIN,
    WALL_MARGIN: WALL_MARGIN,
    DEFAULTS: DEFAULTS,
    SPEEDS: SPEEDS,
    PRESETS: PRESETS,
    clamp: clamp,
    wrapAngle: wrapAngle,
    obstacleClearance: obstacleClearance,
    isPointFree: isPointFree,
    clampPoseSafe: clampPoseSafe,
    stateRisk: stateRisk,
    solveCSCGeometry: solveCSCGeometry,
    solveCCCWord: solveCCCWord,
    steerGMDM: steerGMDM,
    sampleAtTime: sampleAtTime,
    plan: plan
  };

  if (typeof module !== 'undefined' && module.exports) {
    module.exports = api;
  } else {
    root.TimeRiskMultispeed = api;
  }
})(typeof window !== 'undefined' ? window : globalThis);
