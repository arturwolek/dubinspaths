// Dynamically-Constrained Traveling Salesman Problem with Neighborhoods (DC-TSPN)
// Clean-room implementation based on:
// D.-S. Jang, H.-J. Chae, and H.-L. Choi,
// "Optimal control-based UAV path planning with dynamically-constrained TSP with neighborhoods,"
// 2017 17th International Conference on Control, Automation and Systems (ICCAS),
// pp. 373-378, 2017. doi:10.23919/ICCAS.2017.8204468

(function (global) {
  'use strict';

  var TAU = 2 * Math.PI;
  var EPS = 1e-9;

  var DEFAULT_V_MAX = 40.0;
  var DEFAULT_SPEED_RATIO = 0.45;
  var DEFAULT_A_LON = 10.0;
  var DEFAULT_A_LAT = 6.0;
  var DEFAULT_DISK_RADIUS = 55.0;

  var PRESETS = {
    'tight-cluster': {
      name: 'Tight 5-target cluster',
      diskRadius: 55,
      speedRatio: 0.45,
      aLatMax: 6.0,
      targets: [
        { x: -275, y: -75 },
        { x: -195, y: 85 },
        { x: -100, y: -45 },
        { x: 265, y: 115 },
        { x: 250, y: -125 }
      ]
    },
    'hairpin-ridge': {
      name: 'Hairpin 6-target ridge',
      diskRadius: 45,
      speedRatio: 0.45,
      aLatMax: 6.0,
      targets: [
        { x: -305, y: -55 },
        { x: -20, y: -70 },
        { x: 300, y: -50 },
        { x: 295, y: 70 },
        { x: -15, y: 75 },
        { x: -300, y: 65 }
      ]
    },
    'mixed-tour': {
      name: 'Wide-and-tight 7-target mixed tour',
      diskRadius: 50,
      speedRatio: 0.45,
      aLatMax: 6.0,
      targets: [
        { x: -275, y: -135 },
        { x: -155, y: -195 },
        { x: -145, y: -55 },
        { x: -255, y: 195 },
        { x: 50, y: 235 },
        { x: 285, y: 80 },
        { x: 230, y: -175 }
      ]
    },
    'overlapping-survey': {
      name: 'Overlapping-disks 6-target survey',
      diskRadius: 75,
      speedRatio: 0.45,
      aLatMax: 6.0,
      targets: [
        { x: -265, y: -95 },
        { x: -170, y: -130 },
        { x: 185, y: -120 },
        { x: 265, y: -55 },
        { x: 220, y: 130 },
        { x: -215, y: 120 }
      ]
    }
  };

  function mod2pi(a) {
    var r = a % TAU;
    return r < 0 ? r + TAU : r;
  }

  function wrapPi(a) {
    var r = mod2pi(a + Math.PI) - Math.PI;
    return r;
  }

  function snapAngle(a) {
    return TAU - a < 1e-7 ? 0.0 : a;
  }

  function clamp(v, lo, hi) {
    return v < lo ? lo : (v > hi ? hi : v);
  }

  function halton(index, base) {
    var f = 1.0;
    var r = 0.0;
    var i = index;
    while (i > 0) {
      f /= base;
      r += f * (i % base);
      i = Math.floor(i / base);
    }
    return r;
  }

  function cloneTargets(arr) {
    var out = [];
    for (var i = 0; i < arr.length; i++) {
      out.push({ x: arr[i].x, y: arr[i].y });
    }
    return out;
  }

  function radiusForSpeed(v, aLatMax) {
    return (v * v) / aLatMax;
  }

  function speedForRadius(r, vMax, aLatMax) {
    return Math.min(vMax, Math.sqrt(Math.max(0, r * aLatMax)));
  }

  function radiiSamplesExp(rMin, rMax, count) {
    if (count <= 1 || rMax <= rMin * (1 + 1e-7)) return [rMin];
    var l0 = Math.log(rMin);
    var l1 = Math.log(rMax);
    var out = [];
    for (var i = 0; i < count; i++) {
      out.push(Math.exp(l0 + (l1 - l0) * i / (count - 1)));
    }
    return out;
  }

  // Multi-radius CSC Dubins primitive (LSL, RSR, LSR, RSL)
  function cscMultiRadius(p0, p1, r1, r2, word) {
    var s1 = word.charCodeAt(0) === 76 ? 1 : -1; // 'L' = 76
    var s2 = word.charCodeAt(2) === 76 ? 1 : -1;
    var c1x = p0.x - s1 * r1 * Math.sin(p0.th);
    var c1y = p0.y + s1 * r1 * Math.cos(p0.th);
    var c2x = p1.x - s2 * r2 * Math.sin(p1.th);
    var c2y = p1.y + s2 * r2 * Math.cos(p1.th);
    var dx = c2x - c1x;
    var dy = c2y - c1y;
    var dist = Math.hypot(dx, dy);
    var straight, ang;
    if (s1 === s2) {
      var dr = r1 - r2;
      if (dist < Math.abs(dr) - 1e-9) return null;
      if (dist < 1e-12 && Math.abs(dr) < 1e-12) {
        straight = 0.0;
        ang = p0.th;
      } else {
        straight = Math.sqrt(Math.max(0.0, dist * dist - dr * dr));
        ang = Math.atan2(dy, dx) + Math.atan2(s1 * dr, straight);
      }
    } else {
      var sr = r1 + r2;
      if (dist < sr - 1e-9) return null;
      straight = Math.sqrt(Math.max(0.0, dist * dist - sr * sr));
      ang = Math.atan2(dy, dx) + Math.atan2(s1 * sr, straight);
    }
    var phi1 = snapAngle(mod2pi(s1 * (ang - p0.th)));
    var phi2 = snapAngle(mod2pi(s2 * (p1.th - ang)));
    var l1 = r1 * phi1;
    var l2 = straight;
    var l3 = r2 * phi2;
    return {
      family: 'CSC',
      word: word,
      r1: r1,
      r2: Infinity,
      r3: r2,
      l1: l1,
      l2: l2,
      l3: l3,
      length: l1 + l2 + l3
    };
  }

  // Equal-radius CCC Dubins primitive (LRL, RLR) for short-range maneuvers
  function cccEqualRadius(p0, p1, r, word) {
    var s1 = word.charCodeAt(0) === 76 ? 1 : -1;
    var s2 = -s1;
    var c1x = p0.x - s1 * r * Math.sin(p0.th);
    var c1y = p0.y + s1 * r * Math.cos(p0.th);
    var c3x = p1.x - s1 * r * Math.sin(p1.th);
    var c3y = p1.y + s1 * r * Math.cos(p1.th);
    var dx = c3x - c1x;
    var dy = c3y - c1y;
    var dist = Math.hypot(dx, dy);
    if (dist >= 4.0 * r - 1e-9 || dist < 1e-12) return null;
    var cosA = clamp(dist / (4.0 * r), -1.0, 1.0);
    var alpha = Math.acos(cosA);
    var baseAng = Math.atan2(dy, dx);
    // Optimal Dubins CCC branch (middle arc sweep pi + 2*alpha > pi):
    // center of middle circle lies at angle baseAng + s1 * alpha from c1
    var midAng = baseAng + s1 * alpha;
    // Tangent heading leaving arc 1 onto middle arc
    var th1 = mod2pi(midAng + s1 * Math.PI * 0.5);
    // Vector c2 -> c3 has angle baseAng - s1 * alpha
    var c2ToC3Ang = baseAng - s1 * alpha;
    // Tangent heading leaving middle arc onto arc 3
    var th2 = mod2pi(c2ToC3Ang - s1 * Math.PI * 0.5);
    var phi1 = snapAngle(mod2pi(s1 * (th1 - p0.th)));
    var phi2 = snapAngle(mod2pi(s2 * (th2 - th1)));
    var phi3 = snapAngle(mod2pi(s1 * (p1.th - th2)));
    var l1 = r * phi1;
    var l2 = r * phi2;
    var l3 = r * phi3;
    return {
      family: 'CCC',
      word: word,
      r1: r,
      r2: r,
      r3: r,
      l1: l1,
      l2: l2,
      l3: l3,
      length: l1 + l2 + l3
    };
  }

  var CSC_WORDS = ['LSL', 'RSR', 'LSR', 'RSL'];
  var CCC_WORDS = ['LRL', 'RLR'];

  // Shortest standard 6-word Dubins length at fixed radius r (for devious-path pruning)
  function shortestDubinsLength(p0, p1, r) {
    var best = Infinity;
    var i, c;
    for (i = 0; i < 4; i++) {
      c = cscMultiRadius(p0, p1, r, r, CSC_WORDS[i]);
      if (c && c.length < best) best = c.length;
    }
    for (i = 0; i < 2; i++) {
      c = cccEqualRadius(p0, p1, r, CCC_WORDS[i]);
      if (c && c.length < best) best = c.length;
    }
    return best;
  }

  // Exact analytical minimum time for one constant-cap segment with bang-cruise-bang profile
  function segmentMinTime(length, v0, v1, vCap, aMax, dMax) {
    if (length <= 1e-9) {
      return Math.abs(v0 - v1) <= 1e-5 ? { t: 0.0, vp: v0 } : { t: Infinity, vp: v0 };
    }
    if (v0 > vCap + 1e-7 || v1 > vCap + 1e-7) return { t: Infinity, vp: v0 };
    var v0Sq = v0 * v0;
    var v1Sq = v1 * v1;
    if (v1Sq > v0Sq + 2.0 * aMax * length + 1e-6) return { t: Infinity, vp: v0 };
    if (v0Sq > v1Sq + 2.0 * dMax * length + 1e-6) return { t: Infinity, vp: v0 };
    var vpSq = (2.0 * aMax * dMax * length + dMax * v0Sq + aMax * v1Sq) / (aMax + dMax);
    var vp = Math.min(vCap, Math.sqrt(Math.max(0.0, vpSq)));
    if (vp < Math.max(v0, v1)) vp = Math.max(v0, v1);
    var sAcc = Math.max(0.0, (vp * vp - v0Sq) / (2.0 * aMax));
    var sDec = Math.max(0.0, (vp * vp - v1Sq) / (2.0 * dMax));
    var sCruise = Math.max(0.0, length - sAcc - sDec);
    var t = (vp - v0) / aMax + (vp - v1) / dMax + (vp > 1e-12 ? sCruise / vp : 0.0);
    return { t: t, vp: vp };
  }

  // Exact minimum-time speed profile across a 3-segment (CSC or CCC) geometric path
  function legMinTime(path, vIn, vOut, vMin, vMax, aMax, dMax, aLatMax) {
    if (!path) return { t: Infinity, prof: null };
    var l1 = path.l1;
    var l2 = path.l2;
    var l3 = path.l3;

    var vCap1 = (l1 > 1e-9 && Number.isFinite(path.r1)) ? speedForRadius(path.r1, vMax, aLatMax) : vMax;
    var vCap2 = (l2 > 1e-9 && Number.isFinite(path.r2)) ? speedForRadius(path.r2, vMax, aLatMax) : vMax;
    var vCap3 = (l3 > 1e-9 && Number.isFinite(path.r3)) ? speedForRadius(path.r3, vMax, aLatMax) : vMax;

    if (vIn > vCap1 + 1e-7 || vOut > vCap3 + 1e-7) return { t: Infinity, prof: null };
    if (l1 <= 1e-9 && vIn > vCap2 + 1e-7) return { t: Infinity, prof: null };
    if (l3 <= 1e-9 && vOut > vCap2 + 1e-7) return { t: Infinity, prof: null };

    // Forward-backward pointwise-maximal junction speeds va (end of seg 1) and vb (end of seg 2)
    var vaCap = Math.min(vCap1, vCap2);
    var vbCap = Math.min(vCap2, vCap3);
    if (l1 <= 1e-9) vaCap = vCap2;
    if (l2 <= 1e-9) {
      vaCap = Math.min(vCap1, vCap3);
      vbCap = vaCap;
    }
    if (l3 <= 1e-9) vbCap = vCap2;

    var vaHiFwd = Math.min(vaCap, Math.sqrt(vIn * vIn + 2.0 * aMax * l1));
    var vaLoFwd = Math.max(vMin, Math.sqrt(Math.max(0.0, vIn * vIn - 2.0 * dMax * l1)));

    var vbHiBwd = Math.min(vbCap, Math.sqrt(vOut * vOut + 2.0 * dMax * l3));
    var vbLoBwd = Math.max(vMin, Math.sqrt(Math.max(0.0, vOut * vOut - 2.0 * aMax * l3)));

    var vaHi = Math.min(vaHiFwd, Math.sqrt(vbHiBwd * vbHiBwd + 2.0 * dMax * l2));
    var vaLo = Math.max(vaLoFwd, Math.sqrt(Math.max(0.0, vbLoBwd * vbLoBwd - 2.0 * aMax * l2)));
    if (vaLo > vaHi + 1e-7) return { t: Infinity, prof: null };
    var va = clamp(vaHi, vaLo, vaHi);

    var vbHi = Math.min(vbHiBwd, Math.sqrt(va * va + 2.0 * aMax * l2));
    var vbLo = Math.max(vbLoBwd, Math.sqrt(Math.max(0.0, va * va - 2.0 * dMax * l2)));
    if (vbLo > vbHi + 1e-7) return { t: Infinity, prof: null };
    var vb = clamp(vbHi, vbLo, vbHi);

    var s1 = segmentMinTime(l1, vIn, va, vCap1, aMax, dMax);
    var s2 = segmentMinTime(l2, va, vb, vCap2, aMax, dMax);
    var s3 = segmentMinTime(l3, vb, vOut, vCap3, aMax, dMax);
    var tot = s1.t + s2.t + s3.t;
    if (!Number.isFinite(tot)) return { t: Infinity, prof: null };

    return {
      t: tot,
      prof: {
        vIn: vIn,
        va: va,
        vb: vb,
        vOut: vOut,
        vp1: s1.vp,
        vp2: s2.vp,
        vp3: s3.vp,
        t1: s1.t,
        t2: s2.t,
        t3: s3.t
      }
    };
  }

  // Exact closed-form integral of Jang et al. (2017) Eq. (1) under constant
  // longitudinal acceleration a = c1 * u1 (|u1| = 1) and full steering u2 = s in {-1, +1}:
  //   v(t) = v0 + a*t,  theta(t) = th0 + k * ln(v/v0)  with k = s * aLat / a,
  //   dx + i*dy = ((2 - i*k) / (a * (4 + k^2))) * (v1^2 e^{i*th1} - v0^2 e^{i*th0}).
  function spiralStep(x0, y0, th0, v0, v1, a, s, aLat) {
    if (Math.abs(v1 - v0) < 1e-12) {
      return { x: x0, y: y0, th: th0, dt: 0.0, len: 0.0 };
    }
    var dt = (v1 - v0) / a;
    var k = (s * aLat) / a;
    var th1 = th0 + k * Math.log(v1 / v0);
    var re = v1 * v1 * Math.cos(th1) - v0 * v0 * Math.cos(th0);
    var im = v1 * v1 * Math.sin(th1) - v0 * v0 * Math.sin(th0);
    var den = a * (4.0 + k * k);
    return {
      x: x0 + (2.0 * re + k * im) / den,
      y: y0 + (-k * re + 2.0 * im) / den,
      th: th1,
      dt: dt,
      len: 0.5 * (v0 + v1) * dt
    };
  }

  // Exact closed-form 7-segment Eq. (1) Pontryagin spiral-arc-straight primitive:
  //   B1 (v0->vc1, s1) -> C1 (const vc1, s1) -> A1 (vc1->ve1, s1)
  //   -> S (straight bang-cruise-bang, ve1->ve2, cap vMax)
  //   -> B2 (ve2->vc2, s2) -> C2 (const vc2, s2) -> A2 (vc2->v1, s2).
  function solveSpiral7Seg(p0, p1, v0, v1, s1, s2, vc1, ve1, ve2, vc2, vMax, aLon, aLat) {
    var aB1 = vc1 >= v0 ? aLon : -aLon;
    var stB1 = spiralStep(p0.x, p0.y, p0.th, v0, vc1, aB1, s1, aLat);
    var r1 = (vc1 * vc1) / aLat;
    var c1x = stB1.x - s1 * r1 * Math.sin(stB1.th);
    var c1y = stB1.y + s1 * r1 * Math.cos(stB1.th);

    var aA2 = v1 >= vc2 ? aLon : -aLon;
    var dThA2 = Math.abs(v1 - vc2) > 1e-12 ? ((s2 * aLat) / aA2) * Math.log(v1 / vc2) : 0.0;
    var th1p = p1.th - dThA2;
    var stA2 = spiralStep(0.0, 0.0, th1p, vc2, v1, aA2, s2, aLat);
    var x1p = p1.x - stA2.x;
    var y1p = p1.y - stA2.y;
    var r2 = (vc2 * vc2) / aLat;
    var c2x = x1p - s2 * r2 * Math.sin(th1p);
    var c2y = y1p + s2 * r2 * Math.cos(th1p);

    var aA1 = ve1 >= vc1 ? aLon : -aLon;
    var d1 = Math.abs(ve1 - vc1) > 1e-12 ? ((s1 * aLat) / aA1) * Math.log(ve1 / vc1) : 0.0;
    var stA1 = spiralStep(0.0, 0.0, -d1, vc1, ve1, aA1, s1, aLat);
    var p1Par = -s1 * r1 * Math.sin(d1) + stA1.x;
    var p1Perp = -s1 * r1 * Math.cos(d1) + stA1.y;

    var aB2 = vc2 >= ve2 ? aLon : -aLon;
    var d2 = Math.abs(vc2 - ve2) > 1e-12 ? ((s2 * aLat) / aB2) * Math.log(vc2 / ve2) : 0.0;
    var stB2 = spiralStep(0.0, 0.0, 0.0, ve2, vc2, aB2, s2, aLat);
    var p2Par = s2 * r2 * Math.sin(d2) - stB2.x;
    var p2Perp = -s2 * r2 * Math.cos(d2) - stB2.y;

    var dx = c2x - c1x;
    var dy = c2y - c1y;
    var dist = Math.hypot(dx, dy);
    var dPerp = p1Perp - p2Perp;
    if (dist < Math.abs(dPerp) - 1e-9) return null;
    var dPar = Math.sqrt(Math.max(0.0, dist * dist - dPerp * dPerp));
    var lS = dPar - (p1Par - p2Par);
    if (lS < -1e-7) return null;
    if (lS < 0.0) lS = 0.0;

    var phiC = Math.atan2(dy, dx);
    var thM = phiC - Math.atan2(dPerp, dPar);
    var phi1 = snapAngle(mod2pi(s1 * (thM - d1 - stB1.th)));
    var phi2 = snapAngle(mod2pi(s2 * (th1p - thM - d2)));

    var lC1 = r1 * phi1;
    var lC2 = r2 * phi2;
    var tC1 = lC1 / vc1;
    var tC2 = lC2 / vc2;
    var sRes = segmentMinTime(lS, ve1, ve2, vMax, aLon, aLon);
    if (!Number.isFinite(sRes.t)) return null;

    var totTime = stB1.dt + tC1 + stA1.dt + sRes.t + stB2.dt + tC2 + stA2.dt;
    var totLen = stB1.len + lC1 + stA1.len + lS + stB2.len + lC2 + stA2.len;

    return {
      time: totTime,
      path: {
        family: 'SPIRAL7',
        word: (s1 > 0 ? 'L' : 'R') + 'S' + (s2 > 0 ? 'L' : 'R'),
        s1: s1,
        s2: s2,
        v0: v0,
        v1: v1,
        vc1: vc1,
        ve1: ve1,
        ve2: ve2,
        vc2: vc2,
        aB1: aB1,
        aA1: aA1,
        aB2: aB2,
        aA2: aA2,
        r1: r1,
        r2: r2,
        phi1: phi1,
        phi2: phi2,
        lC1: lC1,
        lS: lS,
        lC2: lC2,
        vpS: sRes.vp,
        tB1: stB1.dt,
        tC1: tC1,
        tA1: stA1.dt,
        tS: sRes.t,
        tB2: stB2.dt,
        tC2: tC2,
        tA2: stA2.dt,
        aLon: aLon,
        aLat: aLat,
        length: totLen
      },
      profile: {
        vIn: v0,
        vOut: v1,
        vc1: vc1,
        ve1: ve1,
        ve2: ve2,
        vc2: vc2,
        vpS: sRes.vp
      }
    };
  }

  // Exact closed-form B1 -> CCC(rc) -> A2 primitive for close-range variable-speed turns
  function solveSpiralCcc(p0, p1, v0, v1, vc, word, aLon, aLat) {
    var s1 = word.charCodeAt(0) === 76 ? 1 : -1;
    var aB1 = vc >= v0 ? aLon : -aLon;
    var stB1 = spiralStep(p0.x, p0.y, p0.th, v0, vc, aB1, s1, aLat);
    var aA2 = v1 >= vc ? aLon : -aLon;
    var dThA2 = Math.abs(v1 - vc) > 1e-12 ? ((s1 * aLat) / aA2) * Math.log(v1 / vc) : 0.0;
    var th1p = p1.th - dThA2;
    var stA2 = spiralStep(0.0, 0.0, th1p, vc, v1, aA2, s1, aLat);
    var rc = (vc * vc) / aLat;
    var ccc = cccEqualRadius(
      { x: stB1.x, y: stB1.y, th: mod2pi(stB1.th) },
      { x: p1.x - stA2.x, y: p1.y - stA2.y, th: mod2pi(th1p) },
      rc,
      word
    );
    if (!ccc) return null;
    var tMid = ccc.length / vc;
    return {
      time: stB1.dt + tMid + stA2.dt,
      path: {
        family: 'SPIRAL_CCC',
        word: word,
        s1: s1,
        v0: v0,
        v1: v1,
        vc: vc,
        aB1: aB1,
        aA2: aA2,
        rc: rc,
        ccc: ccc,
        tB1: stB1.dt,
        tMid: tMid,
        tA2: stA2.dt,
        aLon: aLon,
        aLat: aLat,
        length: stB1.len + ccc.length + stA2.len
      },
      profile: { vIn: v0, vOut: v1, vc: vc }
    };
  }

  // Solve 4x4 linear system A * x = b by partial pivoting (for Gauss-Newton terminal closure)
  function solve4x4(A, b) {
    var M = [
      [A[0][0], A[0][1], A[0][2], A[0][3], b[0]],
      [A[1][0], A[1][1], A[1][2], A[1][3], b[1]],
      [A[2][0], A[2][1], A[2][2], A[2][3], b[2]],
      [A[3][0], A[3][1], A[3][2], A[3][3], b[3]]
    ];
    for (var col = 0; col < 4; col++) {
      var piv = col;
      var maxV = Math.abs(M[col][col]);
      for (var r = col + 1; r < 4; r++) {
        if (Math.abs(M[r][col]) > maxV) { maxV = Math.abs(M[r][col]); piv = r; }
      }
      if (maxV < 1e-14) return null;
      if (piv !== col) { var tmp = M[col]; M[col] = M[piv]; M[piv] = tmp; }
      var inv = 1.0 / M[col][col];
      for (var r2 = col + 1; r2 < 4; r2++) {
        var f = M[r2][col] * inv;
        for (var c2 = col; c2 < 5; c2++) M[r2][c2] -= f * M[col][c2];
      }
    }
    var x = [0, 0, 0, 0];
    for (var i = 3; i >= 0; i--) {
      var s = M[i][4];
      for (var j = i + 1; j < 4; j++) s -= M[i][j] * x[j];
      x[i] = s / M[i][i];
    }
    return x;
  }

  // Direct-transcription optimal control solver for Jang et al. (2017) Eq. (1):
  //   dx/dt = v cos(th), dy/dt = v sin(th), dv/dt = aLon * u1, dth/dt = (aLat / v) * u2
  // with piecewise-constant (u1_i, u2_i) in [-1, 1]^2 over K intervals and free final time T.
  // Uses adaptive-substep RK4 dynamics, exact reverse-mode adjoint gradient, normalized
  // Barzilai-Borwein SPG ALM, 4x4 Gauss-Newton terminal closure, and strict 8-substep RK4 check.
  function solveOcpLeg(p0, p1, v0, v1, baseLeg, vMin, vMax, aLon, aLat, brakeSeed) {
    if (!baseLeg || !baseLeg.path || !Number.isFinite(baseLeg.time) || baseLeg.time <= 1e-4) return null;
    var K = 32;
    var T0 = baseLeg.time;
    var SUB = T0 > 18.0 ? 2 : 1;
    var NS = SUB * K;
    var nVar = 2 * K + 1;

    var pts = sampleLeg(p0, baseLeg.path, baseLeg.profile, aLon, aLon, 20);
    var Tsc = Math.max(1.0, T0);
    var Lsc = Math.max(50.0, Math.hypot(p1.x - p0.x, p1.y - p0.y), (vMax * vMax) / aLat);
    var z0 = new Float64Array(nVar);
    var thTarget = p0.th;
    var i, k;
    for (i = 0; i < K; i++) {
      var tm = (i + 0.5) * T0 / K;
      var loI = 0, hiI = pts.length - 1;
      while (hiI - loI > 1) {
        var midI = (loI + hiI) >> 1;
        if (pts[midI].t <= tm) loI = midI;
        else hiI = midI;
      }
      z0[i] = brakeSeed ? (i < K / 2 ? -0.5 : 0.8) : clamp(pts[loI].aLon / aLon, -1.0, 1.0);
      z0[K + i] = clamp(pts[loI].aLat / aLat, -1.0, 1.0);
    }
    for (i = 0; i + 1 < pts.length; i++) thTarget += wrapPi(pts[i + 1].th - pts[i].th);
    z0[2 * K] = T0;

    var lo = new Float64Array(nVar);
    var hi = new Float64Array(nVar);
    for (i = 0; i < K; i++) { lo[i] = -1.0; hi[i] = 1.0; lo[K + i] = -1.0; hi[K + i] = 1.0; }
    lo[2 * K] = 0.05;
    hi[2 * K] = Math.max(80.0, 2.5 * T0);

    var xs = new Float64Array(NS + 1), ys = new Float64Array(NS + 1);
    var ths = new Float64Array(NS + 1), vs = new Float64Array(NS + 1);
    var stV1 = new Float64Array(NS), stV2 = new Float64Array(NS), stV4 = new Float64Array(NS);
    var stC1 = new Float64Array(NS), stS1 = new Float64Array(NS);
    var stC2 = new Float64Array(NS), stS2 = new Float64Array(NS);
    var stC3 = new Float64Array(NS), stS3 = new Float64Array(NS);
    var stC4 = new Float64Array(NS), stS4 = new Float64Array(NS);
    var stW1 = new Float64Array(NS), stW2 = new Float64Array(NS), stW3 = new Float64Array(NS), stW4 = new Float64Array(NS);
    var vEps = Math.min(0.001, 0.0003 * Math.max(0.0, vMax - vMin));

    function forward(zv, saveStages) {
      var T = zv[2 * K];
      var h = T / NS;
      xs[0] = p0.x; ys[0] = p0.y; ths[0] = p0.th; vs[0] = v0;
      for (var si = 0; si < NS; si++) {
        var ci = SUB === 2 ? (si >> 1) : si;
        var a = aLon * zv[ci];
        var l = aLat * zv[K + ci];
        var v1s = vs[si] > 1.0 ? vs[si] : 1.0;
        var th1s = ths[si];
        var c1 = Math.cos(th1s), s1 = Math.sin(th1s), w1 = l / v1s;
        var v2s = v1s + 0.5 * h * a; if (v2s < 1.0) v2s = 1.0;
        var th2s = th1s + 0.5 * h * w1;
        var c2 = Math.cos(th2s), s2 = Math.sin(th2s), w2 = l / v2s;
        var th3s = th1s + 0.5 * h * w2;
        var c3 = Math.cos(th3s), s3 = Math.sin(th3s), w3 = l / v2s;
        var v4s = v1s + h * a; if (v4s < 1.0) v4s = 1.0;
        var th4s = th1s + h * w3;
        var c4 = Math.cos(th4s), s4 = Math.sin(th4s), w4 = l / v4s;
        xs[si + 1] = xs[si] + (h / 6.0) * (v1s * c1 + 2.0 * v2s * c2 + 2.0 * v2s * c3 + v4s * c4);
        ys[si + 1] = ys[si] + (h / 6.0) * (v1s * s1 + 2.0 * v2s * s2 + 2.0 * v2s * s3 + v4s * s4);
        ths[si + 1] = th1s + (h / 6.0) * (w1 + 2.0 * w2 + 2.0 * w3 + w4);
        vs[si + 1] = vs[si] + h * a;
        if (saveStages) {
          stV1[si] = v1s; stV2[si] = v2s; stV4[si] = v4s;
          stC1[si] = c1; stS1[si] = s1; stC2[si] = c2; stS2[si] = s2;
          stC3[si] = c3; stS3[si] = s3; stC4[si] = c4; stS4[si] = s4;
          stW1[si] = w1; stW2[si] = w2; stW3[si] = w3; stW4[si] = w4;
        }
      }
      return [(xs[NS] - p1.x) / Lsc, (ys[NS] - p1.y) / Lsc, ths[NS] - thTarget, (vs[NS] - v1) / vMax];
    }

    function backprop(zv, ax0, ay0, ath0, av0, gT0, lamVLo, lamVHi, rhoV, outG) {
      outG.fill(0);
      var T = zv[2 * K];
      var h = T / NS;
      var h6 = h / 6.0;
      var ax = ax0, ay = ay0, ath = ath0, av = av0, gT = gT0;
      for (var si = NS - 1; si >= 0; si--) {
        if (lamVLo && (SUB === 1 || (si & 1) === 1) && si + 1 < NS) {
          var ck = SUB === 2 ? (si >> 1) : si;
          var vn = vs[si + 1];
          var tLo = lamVLo[ck] + rhoV * (vMin + vEps - vn) / vMax;
          if (tLo > 0.0) av -= tLo / vMax;
          var tHi = lamVHi[ck] + rhoV * (vn - (vMax - vEps)) / vMax;
          if (tHi > 0.0) av += tHi / vMax;
        }
        var ci = SUB === 2 ? (si >> 1) : si;
        var a = aLon * zv[ci], l = aLat * zv[K + ci];
        var v1s = stV1[si], v2s = stV2[si], v4s = stV4[si];
        var c1 = stC1[si], s1 = stS1[si], c2 = stC2[si], s2 = stS2[si];
        var c3 = stC3[si], s3 = stS3[si], c4 = stC4[si], s4 = stS4[si];
        var w1 = stW1[si], w2 = stW2[si], w3 = stW3[si], w4 = stW4[si];

        var gh = (ax * (v1s * c1 + 2.0 * v2s * c2 + 2.0 * v2s * c3 + v4s * c4)
                + ay * (v1s * s1 + 2.0 * v2s * s2 + 2.0 * v2s * s3 + v4s * s4)
                + ath * (w1 + 2.0 * w2 + 2.0 * w3 + w4)) / 6.0 + av * a;
        var ga = av * h, gl = 0.0;

        var av4 = h6 * (ax * c4 + ay * s4), ath4 = h6 * (-ax * v4s * s4 + ay * v4s * c4), aw4 = h6 * ath;
        var av3 = 2.0 * h6 * (ax * c3 + ay * s3), ath3 = 2.0 * h6 * (-ax * v2s * s3 + ay * v2s * c3), aw3 = 2.0 * h6 * ath;
        var av2 = 2.0 * h6 * (ax * c2 + ay * s2), ath2 = 2.0 * h6 * (-ax * v2s * s2 + ay * v2s * c2), aw2 = 2.0 * h6 * ath;
        var av1 = h6 * (ax * c1 + ay * s1), ath1 = ath + h6 * (-ax * v1s * s1 + ay * v1s * c1), aw1 = h6 * ath;

        gl += aw4 / v4s; av4 -= aw4 * w4 / v4s;
        ath1 += ath4; aw3 += ath4 * h; gh += ath4 * w3;
        av1 += av4; ga += av4 * h; gh += av4 * a;

        gl += aw3 / v2s; av3 -= aw3 * w3 / v2s;
        ath1 += ath3; aw2 += ath3 * 0.5 * h; gh += ath3 * 0.5 * w2;
        av2 += av3;

        gl += aw2 / v2s; av2 -= aw2 * w2 / v2s;
        ath1 += ath2; aw1 += ath2 * 0.5 * h; gh += ath2 * 0.5 * w1;
        av1 += av2; ga += av2 * 0.5 * h; gh += av2 * 0.5 * a;

        gl += aw1 / v1s; av1 -= aw1 * w1 / v1s;

        outG[ci] += ga * aLon;
        outG[K + ci] += gl * aLat;
        gT += gh / NS;
        ath = ath1;
        av = av + av1;
      }
      outG[2 * K] = gT;
    }

    function evalAll(zv, lamEq, lamVLo, lamVHi, rhoEq, rhoV, outG) {
      var eq = forward(zv, Boolean(outG));
      var penV = 0.0;
      for (var ii = 0; ii < K - 1; ii++) {
        var vn = vs[SUB * (ii + 1)];
        var gLo = (vMin + vEps - vn) / vMax;
        var tLo = lamVLo[ii] + rhoV * gLo;
        penV += tLo > 0.0 ? (tLo * tLo - lamVLo[ii] * lamVLo[ii]) / (2.0 * rhoV) : -(lamVLo[ii] * lamVLo[ii]) / (2.0 * rhoV);
        var gHi = (vn - (vMax - vEps)) / vMax;
        var tHi = lamVHi[ii] + rhoV * gHi;
        penV += tHi > 0.0 ? (tHi * tHi - lamVHi[ii] * lamVHi[ii]) / (2.0 * rhoV) : -(lamVHi[ii] * lamVHi[ii]) / (2.0 * rhoV);
      }
      var L = zv[2 * K] / Tsc + penV;
      for (var kk = 0; kk < 4; kk++) L += lamEq[kk] * eq[kk] + 0.5 * rhoEq * eq[kk] * eq[kk];
      if (outG) {
        backprop(zv, (lamEq[0] + rhoEq * eq[0]) / Lsc, (lamEq[1] + rhoEq * eq[1]) / Lsc,
                 lamEq[2] + rhoEq * eq[2], (lamEq[3] + rhoEq * eq[3]) / vMax,
                 1.0 / Tsc, lamVLo, lamVHi, rhoV, outG);
      }
      return { L: L, eq: eq };
    }

    var z = new Float64Array(z0);
    var lamEq = [0.0, 0.0, 0.0, 0.0];
    var lamVLo = new Float64Array(K);
    var lamVHi = new Float64Array(K);
    var rhoEq = 8.0, rhoV = 15.0, lastErr = Infinity;

    var g = new Float64Array(nVar), gn = new Float64Array(nVar);
    var zn = new Float64Array(nVar), d = new Float64Array(nVar);

    for (var outer = 0; outer < 14; outer++) {
      var e = evalAll(z, lamEq, lamVLo, lamVHi, rhoEq, rhoV, g);
      var step = 0.05;
      var hist = [e.L];
      for (var it = 0; it < 180; it++) {
        var dMax = 0.0, gd = 0.0;
        for (i = 0; i < nVar; i++) {
          var zi = clamp(z[i] - step * g[i], lo[i], hi[i]);
          var di = zi - z[i];
          d[i] = di;
          if (Math.abs(di) > dMax) dMax = Math.abs(di);
          gd += di * g[i];
        }
        if (dMax < 1e-7) break;
        var ref = -Infinity;
        for (var hIdx = Math.max(0, hist.length - 6); hIdx < hist.length; hIdx++) {
          if (hist[hIdx] > ref) ref = hist[hIdx];
        }
        var tLs = 1.0, en = null;
        for (var ls = 0; ls < 18; ls++) {
          for (i = 0; i < nVar; i++) zn[i] = z[i] + tLs * d[i];
          en = evalAll(zn, lamEq, lamVLo, lamVHi, rhoEq, rhoV, null);
          if (Number.isFinite(en.L) && en.L <= ref + 1e-4 * tLs * gd) break;
          tLs *= 0.5;
        }
        en = evalAll(zn, lamEq, lamVLo, lamVHi, rhoEq, rhoV, gn);
        var ss = 0.0, sy = 0.0;
        for (i = 0; i < nVar; i++) {
          var siV = zn[i] - z[i], yiV = gn[i] - g[i];
          ss += siV * siV; sy += siV * yiV;
        }
        step = sy > 1e-18 ? clamp(ss / sy, 1e-5, 6.0) : 0.15;
        for (i = 0; i < nVar; i++) { z[i] = zn[i]; g[i] = gn[i]; }
        e = en;
        hist.push(e.L);
      }

      var eqO = forward(z, false);
      var errEq = Math.hypot(eqO[0], eqO[1], eqO[2], eqO[3]);
      var maxVViol = 0.0;
      for (i = 0; i < K - 1; i++) {
        var vnO = vs[SUB * (i + 1)];
        var gLoO = (vMin + vEps - vnO) / vMax;
        var gHiO = (vnO - (vMax - vEps)) / vMax;
        if (gLoO > maxVViol) maxVViol = gLoO;
        if (gHiO > maxVViol) maxVViol = gHiO;
        lamVLo[i] = clamp(lamVLo[i] + rhoV * gLoO, 0.0, 1e6);
        lamVHi[i] = clamp(lamVHi[i] + rhoV * gHiO, 0.0, 1e6);
      }
      for (k = 0; k < 4; k++) lamEq[k] += rhoEq * eqO[k];
      var totErr = Math.max(errEq, maxVViol);
      if (totErr < 2e-6) break;
      if (totErr > 0.35 * lastErr) {
        rhoEq = Math.min(1e6, rhoEq * 3.8);
        rhoV = Math.min(1e6, rhoV * 3.8);
      }
      lastErr = totErr;
    }

    // 4x4 Gauss-Newton exact terminal closure polish
    var J = [new Float64Array(nVar), new Float64Array(nVar), new Float64Array(nVar), new Float64Array(nVar)];
    var eqGN = forward(z, true);
    var errGN = Math.hypot(eqGN[0], eqGN[1], eqGN[2], eqGN[3]);
    for (var gnIt = 0; gnIt < 8 && errGN > 1e-9 && errGN < 0.15; gnIt++) {
      backprop(z, 1.0 / Lsc, 0.0, 0.0, 0.0, 0.0, null, null, 0.0, J[0]);
      backprop(z, 0.0, 1.0 / Lsc, 0.0, 0.0, 0.0, null, null, 0.0, J[1]);
      backprop(z, 0.0, 0.0, 1.0, 0.0, 0.0, null, null, 0.0, J[2]);
      backprop(z, 0.0, 0.0, 0.0, 1.0 / vMax, 0.0, null, null, 0.0, J[3]);
      var wt = new Float64Array(nVar);
      for (i = 0; i < nVar; i++) {
        var slack = Math.min(z[i] - lo[i], hi[i] - z[i]);
        wt[i] = slack > 1e-4 ? 1.0 : (slack > 1e-7 ? 0.15 : 0.02);
      }
      wt[2 * K] = 1.0;
      var G4 = [[0, 0, 0, 0], [0, 0, 0, 0], [0, 0, 0, 0], [0, 0, 0, 0]];
      for (var r = 0; r < 4; r++) {
        for (var c = r; c < 4; c++) {
          var sum = 0.0;
          for (i = 0; i < nVar; i++) sum += wt[i] * J[r][i] * J[c][i];
          G4[r][c] = sum + (r === c ? 1e-10 : 0.0);
          G4[c][r] = G4[r][c];
        }
      }
      var lamGN = solve4x4(G4, [-eqGN[0], -eqGN[1], -eqGN[2], -eqGN[3]]);
      if (!lamGN) break;
      var stepGN = new Float64Array(nVar);
      for (i = 0; i < nVar; i++) {
        stepGN[i] = wt[i] * (J[0][i] * lamGN[0] + J[1][i] * lamGN[1] + J[2][i] * lamGN[2] + J[3][i] * lamGN[3]);
      }
      var alGN = 1.0, improvedGN = false;
      for (var lsG = 0; lsG < 10; lsG++) {
        for (i = 0; i < nVar; i++) zn[i] = clamp(z[i] + alGN * stepGN[i], lo[i], hi[i]);
        var eqTry = forward(zn, false);
        var errTry = Math.hypot(eqTry[0], eqTry[1], eqTry[2], eqTry[3]);
        var vOk = true;
        for (i = 1; i < K; i++) {
          if (vs[SUB * i] < vMin - 1e-7 || vs[SUB * i] > vMax + 1e-7) { vOk = false; break; }
        }
        if (vOk && errTry < errGN) {
          for (i = 0; i < nVar; i++) z[i] = zn[i];
          eqGN = forward(z, true);
          errGN = errTry;
          improvedGN = true;
          break;
        }
        alGN *= 0.5;
      }
      if (!improvedGN) break;
    }

    // Strict independent 8-substep RK4 verification over exact piecewise-constant controls
    var Tfin = z[2 * K];
    if (!Number.isFinite(Tfin) || Tfin <= 1e-4 || Tfin >= baseLeg.time - 1e-6) return null;
    var dT = Tfin / K;
    var x = p0.x, y = p0.y, th = p0.th, v = v0;
    var vViol = 0.0, arcLen = 0.0;
    var u1Out = new Float64Array(K);
    var u2Out = new Float64Array(K);
    for (i = 0; i < K; i++) {
      var u1i = clamp(z[i], -1.0, 1.0);
      var u2i = clamp(z[K + i], -1.0, 1.0);
      u1Out[i] = u1i;
      u2Out[i] = u2i;
      var ai = aLon * u1i, li = aLat * u2i;
      var hSub = dT / 8.0;
      for (var sub = 0; sub < 8; sub++) {
        var k1x = v * Math.cos(th), k1y = v * Math.sin(th), k1th = li / v, k1v = ai;
        var v2 = v + 0.5 * hSub * k1v, th2 = th + 0.5 * hSub * k1th;
        var k2x = v2 * Math.cos(th2), k2y = v2 * Math.sin(th2), k2th = li / v2, k2v = ai;
        var v3 = v + 0.5 * hSub * k2v, th3 = th + 0.5 * hSub * k2th;
        var k3x = v3 * Math.cos(th3), k3y = v3 * Math.sin(th3), k3th = li / v3, k3v = ai;
        var v4 = v + hSub * k3v, th4 = th + hSub * k3th;
        var k4x = v4 * Math.cos(th4), k4y = v4 * Math.sin(th4), k4th = li / v4, k4v = ai;
        x += hSub * (k1x + 2.0 * k2x + 2.0 * k3x + k4x) / 6.0;
        y += hSub * (k1y + 2.0 * k2y + 2.0 * k3y + k4y) / 6.0;
        th += hSub * (k1th + 2.0 * k2th + 2.0 * k3th + k4th) / 6.0;
        var vPrev = v;
        v += hSub * (k1v + 2.0 * k2v + 2.0 * k3v + k4v) / 6.0;
        arcLen += 0.5 * (vPrev + v) * hSub;
        var viol = Math.max(vMin - v, v - vMax);
        if (viol > vViol) vViol = viol;
      }
    }
    var posErr = Math.hypot(x - p1.x, y - p1.y);
    var thErr = Math.abs(wrapPi(th - p1.th));
    var vErr = Math.abs(v - v1);
    if (posErr > 1e-3 || thErr > 1e-4 || vErr > 1e-4 || vViol > 1e-6) return null;

    return {
      time: Tfin,
      path: {
        family: 'OCP',
        word: 'OCP',
        K: K,
        T: Tfin,
        u1: u1Out,
        u2: u2Out,
        v0: v0,
        v1: v1,
        aLon: aLon,
        aLat: aLat,
        length: arcLen
      },
      profile: { vIn: v0, vOut: v1 }
    };
  }

  // Fastest variable-speed dynamically feasible leg between two states (x, y, th, v)
  // under Jang et al. (2017) Eq. (1): searches exact closed-form 7-segment
  // B1-C1-A1-S-B2-C2-A2 spirals + B1-CCC-A2 + fixed-radius CSC/CCC primitives,
  // and (when polish=true) refines with direct-transcription optimal control.
  function fastestLeg(p0, p1, vIn, vOut, radii, vMin, vMax, aMax, dMax, aLatMax, polish) {
    var bestT = Infinity;
    var bestPath = null;
    var bestProf = null;
    var altT = Infinity;
    var altPath = null;
    var altProf = null;
    var rReq1 = radiusForSpeed(vIn, aLatMax);
    var rReq2 = radiusForSpeed(vOut, aLatMax);
    var rMax = radiusForSpeed(vMax, aLatMax);

    function recordCand(t, path, prof) {
      if (t < bestT - 1e-9 || (Math.abs(t - bestT) <= 1e-9 && bestPath && path.length < bestPath.length)) {
        if (bestPath && (bestPath.word !== path.word || bestPath.family !== path.family) && bestT < altT) {
          altT = bestT; altPath = bestPath; altProf = bestProf;
        }
        bestT = t; bestPath = path; bestProf = prof;
      } else if (bestPath && (path.word !== bestPath.word || path.family !== bestPath.family) && t < altT - 1e-9) {
        altT = t; altPath = path; altProf = prof;
      }
    }

    // 1. Fixed-radius multi-radius CSC + equal-radius CCC (exact for constant speed & wide turns)
    var r1List = [];
    var r2List = [];
    var i, j, w, cand, res;
    for (i = 0; i < radii.length; i++) {
      if (radii[i] >= rReq1 - 1e-6) r1List.push(radii[i]);
      if (radii[i] >= rReq2 - 1e-6) r2List.push(radii[i]);
    }
    if (r1List.length === 0 || Math.abs(r1List[0] - rReq1) > 1e-3 * Math.max(1.0, rMax)) {
      r1List.unshift(Math.min(rMax, rReq1));
    }
    if (r2List.length === 0 || Math.abs(r2List[0] - rReq2) > 1e-3 * Math.max(1.0, rMax)) {
      r2List.unshift(Math.min(rMax, rReq2));
    }

    for (i = 0; i < r1List.length; i++) {
      var r1 = r1List[i];
      for (j = 0; j < r2List.length; j++) {
        var r2 = r2List[j];
        for (w = 0; w < 4; w++) {
          cand = cscMultiRadius(p0, p1, r1, r2, CSC_WORDS[w]);
          if (!cand) continue;
          if (cand.length / vMax >= Math.max(bestT, altT) - 1e-9) continue;
          res = legMinTime(cand, vIn, vOut, vMin, vMax, aMax, dMax, aLatMax);
          if (Number.isFinite(res.t)) recordCand(res.t, cand, res.prof);
        }
      }
    }

    var dist = Math.hypot(p1.x - p0.x, p1.y - p0.y);
    var rReqBoth = Math.max(rReq1, rReq2);
    if (dist < 4.0 * rMax) {
      var rCccList = [Math.min(rMax, rReqBoth)];
      for (i = 0; i < radii.length; i++) {
        if (radii[i] >= rReqBoth - 1e-6 && Math.abs(radii[i] - rReqBoth) > 1e-3 * Math.max(1.0, rMax)) {
          rCccList.push(radii[i]);
        }
      }
      for (i = 0; i < rCccList.length; i++) {
        var rc = rCccList[i];
        if (dist >= 4.0 * rc) continue;
        for (w = 0; w < 2; w++) {
          cand = cccEqualRadius(p0, p1, rc, CCC_WORDS[w]);
          if (!cand) continue;
          if (cand.length / vMax >= Math.max(bestT, altT) - 1e-9) continue;
          res = legMinTime(cand, vIn, vOut, vMin, vMax, aMax, dMax, aLatMax);
          if (Number.isFinite(res.t)) recordCand(res.t, cand, res.prof);
        }
      }
    }

    // 2. Exact closed-form 7-segment Eq. (1) spiral-arc-straight & B1-CCC-A2 primitives
    // (active whenever variable speed is permitted, vMax > vMin)
    if (vMax > vMin + 1e-4) {
      var vMid = 0.5 * (vMin + vMax);
      var vc1Set = [vMin];
      if (Math.abs(vIn - vMin) > 1e-3) vc1Set.push(vIn);
      if (polish) {
        if (Math.abs(vMid - vMin) > 1e-3 && Math.abs(vMid - vIn) > 1e-3) vc1Set.push(vMid);
        if (Math.abs(vMax - vIn) > 1e-3) vc1Set.push(vMax);
      }
      var vc2Set = [vMin];
      if (Math.abs(vOut - vMin) > 1e-3) vc2Set.push(vOut);
      if (polish) {
        if (Math.abs(vMid - vMin) > 1e-3 && Math.abs(vMid - vOut) > 1e-3) vc2Set.push(vMid);
        if (Math.abs(vMax - vOut) > 1e-3) vc2Set.push(vMax);
      }

      var signs = [1, -1];
      for (var si1 = 0; si1 < 2; si1++) {
        var s1 = signs[si1];
        for (var si2 = 0; si2 < 2; si2++) {
          var s2 = signs[si2];
          for (var i1 = 0; i1 < vc1Set.length; i1++) {
            var vc1 = vc1Set[i1];
            var ve1Opts = [vc1, vMax];
            if (vMid > vc1 + 1e-3 && vMid < vMax - 1e-3) ve1Opts.push(vMid);
            for (var i2 = 0; i2 < vc2Set.length; i2++) {
              var vc2 = vc2Set[i2];
              var ve2Opts = [vc2, vMax];
              if (vMid > vc2 + 1e-3 && vMid < vMax - 1e-3) ve2Opts.push(vMid);
              for (var k1 = 0; k1 < ve1Opts.length; k1++) {
                var ve1 = ve1Opts[k1];
                for (var k2 = 0; k2 < ve2Opts.length; k2++) {
                  var ve2 = ve2Opts[k2];
                  var sp7 = solveSpiral7Seg(p0, p1, vIn, vOut, s1, s2, vc1, ve1, ve2, vc2, vMax, aMax, aLatMax);
                  if (sp7) recordCand(sp7.time, sp7.path, sp7.profile);
                }
              }
            }
          }
        }
      }

      // B1-CCC-A2 across candidate corner speeds (vMin, plus vMid and vMax when polishing)
      var vcCccSet = polish ? [vMin, 0.5 * (vMin + vMid), vMid, 0.5 * (vMid + vMax), vMax] : [vMin, vMid];
      for (var ci = 0; ci < vcCccSet.length; ci++) {
        var vcC = vcCccSet[ci];
        for (w = 0; w < 2; w++) {
          var spc = solveSpiralCcc(p0, p1, vIn, vOut, vcC, CCC_WORDS[w], aMax, aLatMax);
          if (spc) recordCand(spc.time, spc.path, spc.profile);
        }
      }

      // Optional continuous coordinate polish over (vc1, ve1, ve2, vc2) or vc for final tour legs
      if (polish && bestPath && bestPath.family === 'SPIRAL7') {
        var cur = [bestPath.vc1, bestPath.ve1, bestPath.ve2, bestPath.vc2];
        var bs1 = bestPath.s1;
        var bs2 = bestPath.s2;
        var step = 0.25 * (vMax - vMin);
        for (var rnd = 0; rnd < 5; rnd++) {
          for (var dim = 0; dim < 4; dim++) {
            var tryDeltas = [-step, step];
            for (var td = 0; td < 2; td++) {
              var nxtV = cur.slice();
              nxtV[dim] = clamp(cur[dim] + tryDeltas[td], vMin, vMax);
              var candP = solveSpiral7Seg(p0, p1, vIn, vOut, bs1, bs2, nxtV[0], nxtV[1], nxtV[2], nxtV[3], vMax, aMax, aLatMax);
              if (candP && candP.time < bestT - 1e-9) {
                bestT = candP.time;
                bestPath = candP.path;
                bestProf = candP.profile;
                cur = nxtV;
              }
            }
          }
          step *= 0.4;
        }
      } else if (polish && bestPath && bestPath.family === 'SPIRAL_CCC') {
        var curVc = bestPath.vc;
        var bWord = bestPath.word;
        var cStep = 0.2 * (vMax - vMin);
        for (var cRnd = 0; cRnd < 6; cRnd++) {
          for (var cDir = -1; cDir <= 1; cDir += 2) {
            var tryVc = clamp(curVc + cDir * cStep, vMin, vMax);
            var candC = solveSpiralCcc(p0, p1, vIn, vOut, tryVc, bWord, aMax, aLatMax);
            if (candC && candC.time < bestT - 1e-9) {
              bestT = candC.time;
              bestPath = candC.path;
              bestProf = candC.profile;
              curVc = tryVc;
            }
          }
          cStep *= 0.45;
        }
      }

      // Direct-transcription optimal control polish on final/polished legs
      if (polish && bestPath && Math.abs(aMax - dMax) < 1e-6) {
        var baseSnap = { time: bestT, path: bestPath, profile: bestProf };
        var ocp1 = solveOcpLeg(p0, p1, vIn, vOut, baseSnap, vMin, vMax, aMax, aLatMax, false);
        if (ocp1 && ocp1.time < bestT - 1e-6) {
          bestT = ocp1.time;
          bestPath = ocp1.path;
          bestProf = ocp1.profile;
        }
        if (dist < 2.5 * rMax) {
          var ocpB = solveOcpLeg(p0, p1, vIn, vOut, baseSnap, vMin, vMax, aMax, aLatMax, true);
          if (ocpB && ocpB.time < bestT - 1e-6) {
            bestT = ocpB.time;
            bestPath = ocpB.path;
            bestProf = ocpB.profile;
          }
        }
        if (altPath && altT < baseSnap.time * 1.15) {
          var ocp2 = solveOcpLeg(p0, p1, vIn, vOut, { time: altT, path: altPath, profile: altProf }, vMin, vMax, aMax, aLatMax, false);
          if (ocp2 && ocp2.time < bestT - 1e-6) {
            bestT = ocp2.time;
            bestPath = ocp2.path;
            bestProf = ocp2.profile;
          }
        }
      }
    }

    return { time: bestT, path: bestPath, profile: bestProf };
  }

  // Exact minimum distance from a line segment AB to point C
  function distPointToSegment(ax, ay, bx, by, cx, cy) {
    var vx = bx - ax;
    var vy = by - ay;
    var l2 = vx * vx + vy * vy;
    if (l2 <= 1e-12) return Math.hypot(cx - ax, cy - ay);
    var u = clamp(((cx - ax) * vx + (cy - ay) * vy) / l2, 0.0, 1.0);
    return Math.hypot(cx - (ax + u * vx), cy - (ay + u * vy));
  }

  // Exact minimum distance from a circular arc to point C
  function distPointToArc(x0, y0, th0, sgn, r, len, cx, cy) {
    var ox = x0 - sgn * r * Math.sin(th0);
    var oy = y0 + sgn * r * Math.cos(th0);
    var a0 = Math.atan2(y0 - oy, x0 - ox);
    var sweep = len / r;
    var ac = Math.atan2(cy - oy, cx - ox);
    var rel = mod2pi(sgn * (ac - a0));
    if (rel <= sweep + 1e-9) {
      return Math.abs(Math.hypot(cx - ox, cy - oy) - r);
    }
    var th1 = th0 + sgn * sweep;
    var x1 = ox + sgn * r * Math.sin(th1);
    var y1 = oy - sgn * r * Math.cos(th1);
    return Math.min(Math.hypot(cx - x0, cy - y0), Math.hypot(cx - x1, cy - y1));
  }

  // Advance pose along one primitive segment ('S', 'L', or 'R')
  function advancePose(x, y, th, kind, r, len) {
    if (len <= 1e-12) return { x: x, y: y, th: th };
    if (kind === 'S') {
      return { x: x + len * Math.cos(th), y: y + len * Math.sin(th), th: th };
    }
    var sgn = kind === 'L' ? 1 : -1;
    var nxt = th + sgn * len / r;
    return {
      x: x + sgn * r * (Math.sin(nxt) - Math.sin(th)),
      y: y - sgn * r * (Math.cos(nxt) - Math.cos(th)),
      th: mod2pi(nxt)
    };
  }

  function distPointToSpiral(x0, y0, th0, v0, v1, a, s, aLat, cx, cy) {
    var best = Math.hypot(cx - x0, cy - y0);
    if (Math.abs(v1 - v0) < 1e-12) return best;
    var nSub = 10;
    var px = x0, py = y0;
    for (var m = 1; m <= nSub; m++) {
      var vm = v0 + (v1 - v0) * m / nSub;
      var st = spiralStep(x0, y0, th0, v0, vm, a, s, aLat);
      var d = distPointToSegment(px, py, st.x, st.y, cx, cy);
      if (d < best) best = d;
      px = st.x;
      py = st.y;
    }
    return best;
  }

  // Exact minimum distance from a leg (CSC, CCC, SPIRAL7, SPIRAL_CCC, or OCP) to a disk center
  function minDistanceLegToPoint(p0, path, cx, cy) {
    if (path.family === 'OCP') {
      var xo = p0.x, yo = p0.y, tho = p0.th, vo = path.v0;
      var bestO = Math.hypot(cx - xo, cy - yo);
      var dTo = path.T / path.K;
      for (var oi = 0; oi < path.K; oi++) {
        var ai = path.aLon * path.u1[oi], li = path.aLat * path.u2[oi];
        var hO = dTo * 0.5;
        for (var so = 0; so < 2; so++) {
          var pxo = xo, pyo = yo;
          var k1x = vo * Math.cos(tho), k1y = vo * Math.sin(tho), k1th = li / vo, k1v = ai;
          var v2 = vo + 0.5 * hO * k1v, th2 = tho + 0.5 * hO * k1th;
          var k2x = v2 * Math.cos(th2), k2y = v2 * Math.sin(th2), k2th = li / v2, k2v = ai;
          var v3 = vo + 0.5 * hO * k2v, th3 = tho + 0.5 * hO * k2th;
          var k3x = v3 * Math.cos(th3), k3y = v3 * Math.sin(th3), k3th = li / v3, k3v = ai;
          var v4 = vo + hO * k3v, th4 = tho + hO * k3th;
          var k4x = v4 * Math.cos(th4), k4y = v4 * Math.sin(th4), k4th = li / v4, k4v = ai;
          xo += hO * (k1x + 2.0 * k2x + 2.0 * k3x + k4x) / 6.0;
          yo += hO * (k1y + 2.0 * k2y + 2.0 * k3y + k4y) / 6.0;
          tho += hO * (k1th + 2.0 * k2th + 2.0 * k3th + k4th) / 6.0;
          vo += hO * (k1v + 2.0 * k2v + 2.0 * k3v + k4v) / 6.0;
          var dSeg = distPointToSegment(pxo, pyo, xo, yo, cx, cy);
          if (dSeg < bestO) bestO = dSeg;
        }
      }
      return bestO;
    }

    if (path.family === 'SPIRAL7') {
      var x = p0.x, y = p0.y, th = p0.th;
      var best7 = Math.hypot(cx - x, cy - y);
      var d7;
      // B1
      if (path.tB1 > 1e-9) {
        d7 = distPointToSpiral(x, y, th, path.v0, path.vc1, path.aB1, path.s1, path.aLat, cx, cy);
        if (d7 < best7) best7 = d7;
        var sB1 = spiralStep(x, y, th, path.v0, path.vc1, path.aB1, path.s1, path.aLat);
        x = sB1.x; y = sB1.y; th = sB1.th;
      }
      // C1
      if (path.lC1 > 1e-9) {
        d7 = distPointToArc(x, y, th, path.s1, path.r1, path.lC1, cx, cy);
        if (d7 < best7) best7 = d7;
        var nC1 = advancePose(x, y, th, path.s1 > 0 ? 'L' : 'R', path.r1, path.lC1);
        x = nC1.x; y = nC1.y; th = nC1.th;
      }
      // A1
      if (path.tA1 > 1e-9) {
        d7 = distPointToSpiral(x, y, th, path.vc1, path.ve1, path.aA1, path.s1, path.aLat, cx, cy);
        if (d7 < best7) best7 = d7;
        var sA1 = spiralStep(x, y, th, path.vc1, path.ve1, path.aA1, path.s1, path.aLat);
        x = sA1.x; y = sA1.y; th = sA1.th;
      }
      // S
      if (path.lS > 1e-9) {
        var nxS = x + path.lS * Math.cos(th), nyS = y + path.lS * Math.sin(th);
        d7 = distPointToSegment(x, y, nxS, nyS, cx, cy);
        if (d7 < best7) best7 = d7;
        x = nxS; y = nyS;
      }
      // B2
      if (path.tB2 > 1e-9) {
        d7 = distPointToSpiral(x, y, th, path.ve2, path.vc2, path.aB2, path.s2, path.aLat, cx, cy);
        if (d7 < best7) best7 = d7;
        var sB2 = spiralStep(x, y, th, path.ve2, path.vc2, path.aB2, path.s2, path.aLat);
        x = sB2.x; y = sB2.y; th = sB2.th;
      }
      // C2
      if (path.lC2 > 1e-9) {
        d7 = distPointToArc(x, y, th, path.s2, path.r2, path.lC2, cx, cy);
        if (d7 < best7) best7 = d7;
        var nC2 = advancePose(x, y, th, path.s2 > 0 ? 'L' : 'R', path.r2, path.lC2);
        x = nC2.x; y = nC2.y; th = nC2.th;
      }
      // A2
      if (path.tA2 > 1e-9) {
        d7 = distPointToSpiral(x, y, th, path.vc2, path.v1, path.aA2, path.s2, path.aLat, cx, cy);
        if (d7 < best7) best7 = d7;
      }
      return best7;
    }

    if (path.family === 'SPIRAL_CCC') {
      var xc = p0.x, yc = p0.y, thc = p0.th;
      var bestC = Math.hypot(cx - xc, cy - yc);
      if (path.tB1 > 1e-9) {
        var dB = distPointToSpiral(xc, yc, thc, path.v0, path.vc, path.aB1, path.s1, path.aLat, cx, cy);
        if (dB < bestC) bestC = dB;
        var sB = spiralStep(xc, yc, thc, path.v0, path.vc, path.aB1, path.s1, path.aLat);
        xc = sB.x; yc = sB.y; thc = sB.th;
      }
      var dM = minDistanceLegToPoint({ x: xc, y: yc, th: mod2pi(thc) }, path.ccc, cx, cy);
      if (dM < bestC) bestC = dM;
      var n1 = advancePose(xc, yc, mod2pi(thc), path.ccc.word[0], path.rc, path.ccc.l1);
      var n2 = advancePose(n1.x, n1.y, n1.th, path.ccc.word[1], path.rc, path.ccc.l2);
      var n3 = advancePose(n2.x, n2.y, n2.th, path.ccc.word[2], path.rc, path.ccc.l3);
      if (path.tA2 > 1e-9) {
        var dA = distPointToSpiral(n3.x, n3.y, n3.th, path.vc, path.v1, path.aA2, path.s1, path.aLat, cx, cy);
        if (dA < bestC) bestC = dA;
      }
      return bestC;
    }

    var x = p0.x;
    var y = p0.y;
    var th = p0.th;
    var kinds = [path.word[0], path.word[1], path.word[2]];
    var radii = [path.r1, path.r2, path.r3];
    var lens = [path.l1, path.l2, path.l3];
    var best = Math.hypot(cx - x, cy - y);

    for (var i = 0; i < 3; i++) {
      var len = lens[i];
      if (len <= 1e-10) continue;
      var k = kinds[i];
      var d;
      var nxt = advancePose(x, y, th, k, radii[i], len);
      if (k === 'S') {
        d = distPointToSegment(x, y, nxt.x, nxt.y, cx, cy);
      } else {
        d = distPointToArc(x, y, th, k === 'L' ? 1 : -1, radii[i], len, cx, cy);
      }
      if (d < best) best = d;
      x = nxt.x;
      y = nxt.y;
      th = nxt.th;
    }
    return best;
  }

  function legIntersectsDisk(p0, path, center, radius) {
    return minDistanceLegToPoint(p0, path, center.x, center.y) <= radius + 1e-6;
  }

  // Sample a single leg (CSC, CCC, SPIRAL7, SPIRAL_CCC, or OCP) with exact analytical/RK4
  // t, x, y, theta, v, aLon, aLat, kappa obeying Eq. (1) everywhere.
  function sampleLeg(p0, path, prof, aMax, dMax, nPerSeg) {
    var nSeg = Math.max(6, nPerSeg || 18);

    if (path.family === 'OCP') {
      var ptsO = [];
      var xo = p0.x, yo = p0.y, tho = p0.th, vo = path.v0;
      var tO = 0.0, sO = 0.0;
      var dTo = path.T / path.K;
      var nSub = Math.max(4, Math.round(nSeg / 4));
      var aLon0O = path.aLon * path.u1[0];
      var aLat0O = path.aLat * path.u2[0];
      ptsO.push({
        t: 0.0, s: 0.0, x: xo, y: yo, th: mod2pi(tho),
        v: vo, aLon: aLon0O, aLat: aLat0O, kappa: aLat0O / (vo * vo)
      });
      for (var oi = 0; oi < path.K; oi++) {
        var ai = path.aLon * path.u1[oi];
        var li = path.aLat * path.u2[oi];
        var hSub = dTo / nSub;
        for (var so = 0; so < nSub; so++) {
          var k1x = vo * Math.cos(tho), k1y = vo * Math.sin(tho), k1th = li / vo, k1v = ai;
          var v2 = vo + 0.5 * hSub * k1v, th2 = tho + 0.5 * hSub * k1th;
          var k2x = v2 * Math.cos(th2), k2y = v2 * Math.sin(th2), k2th = li / v2, k2v = ai;
          var v3 = vo + 0.5 * hSub * k2v, th3 = tho + 0.5 * hSub * k2th;
          var k3x = v3 * Math.cos(th3), k3y = v3 * Math.sin(th3), k3th = li / v3, k3v = ai;
          var v4 = vo + hSub * k3v, th4 = tho + hSub * k3th;
          var k4x = v4 * Math.cos(th4), k4y = v4 * Math.sin(th4), k4th = li / v4, k4v = ai;
          xo += hSub * (k1x + 2.0 * k2x + 2.0 * k3x + k4x) / 6.0;
          yo += hSub * (k1y + 2.0 * k2y + 2.0 * k3y + k4y) / 6.0;
          tho += hSub * (k1th + 2.0 * k2th + 2.0 * k3th + k4th) / 6.0;
          var vPrev = vo;
          vo += hSub * (k1v + 2.0 * k2v + 2.0 * k3v + k4v) / 6.0;
          tO += hSub;
          sO += 0.5 * (vPrev + vo) * hSub;
          ptsO.push({
            t: tO, s: sO, x: xo, y: yo, th: mod2pi(tho),
            v: vo, aLon: ai, aLat: li, kappa: li / (vo * vo)
          });
        }
      }
      return ptsO;
    }

    if (path.family === 'SPIRAL7' || path.family === 'SPIRAL_CCC') {
      var pts7 = [];
      var x = p0.x, y = p0.y, th = p0.th;
      var tAcc = 0.0, sAcc = 0.0;

      function pushSpiral(vStart, vEnd, a, sgn, dtTot) {
        if (dtTot <= 1e-9) return;
        var nSp = Math.max(6, Math.round(nSeg * 0.65));
        for (var m = 1; m <= nSp; m++) {
          var tau = dtTot * m / nSp;
          var vm = vStart + a * tau;
          var st = spiralStep(x, y, th, vStart, vm, a, sgn, path.aLat);
          pts7.push({
            t: tAcc + tau,
            s: sAcc + st.len,
            x: st.x,
            y: st.y,
            th: mod2pi(st.th),
            v: vm,
            aLon: a,
            aLat: sgn * path.aLat,
            kappa: (sgn * path.aLat) / (vm * vm)
          });
        }
        var endSt = spiralStep(x, y, th, vStart, vEnd, a, sgn, path.aLat);
        x = endSt.x; y = endSt.y; th = endSt.th;
        tAcc += endSt.dt; sAcc += endSt.len;
      }

      function pushConstArc(vConst, sgn, r, len) {
        if (len <= 1e-9) return;
        var kind = sgn > 0 ? 'L' : 'R';
        var kappa = sgn / r;
        var prevU = 0.0;
        for (var m = 1; m <= nSeg; m++) {
          var u = len * m / nSeg;
          var nxt = advancePose(x, y, th, kind, r, u - prevU);
          prevU = u;
          x = nxt.x; y = nxt.y; th = nxt.th;
          pts7.push({
            t: tAcc + u / vConst,
            s: sAcc + u,
            x: x,
            y: y,
            th: mod2pi(th),
            v: vConst,
            aLon: 0.0,
            aLat: sgn * path.aLat,
            kappa: kappa
          });
        }
        tAcc += len / vConst;
        sAcc += len;
      }

      function pushStraight(len, vStart, vEnd, vp) {
        if (len <= 1e-9) return;
        var a = path.aLon;
        var sUp = Math.max(0.0, (vp * vp - vStart * vStart) / (2.0 * a));
        var sDn = Math.max(0.0, (vp * vp - vEnd * vEnd) / (2.0 * a));
        var sMid = Math.max(0.0, len - sUp - sDn);
        var tUp = (vp - vStart) / a;
        var tMid = vp > 1e-12 ? sMid / vp : 0.0;
        var cth = Math.cos(th), sth = Math.sin(th);
        for (var m = 1; m <= nSeg; m++) {
          var u = len * m / nSeg;
          var vU, dtLoc, aLon;
          if (u <= sUp + 1e-9 && sUp > 1e-9) {
            vU = Math.sqrt(Math.max(0.0, vStart * vStart + 2.0 * a * u));
            dtLoc = (vU - vStart) / a;
            aLon = a;
          } else if (u <= sUp + sMid + 1e-9) {
            vU = vp;
            dtLoc = tUp + (vp > 1e-12 ? (u - sUp) / vp : 0.0);
            aLon = 0.0;
          } else {
            var rem = Math.max(0.0, len - u);
            vU = Math.sqrt(Math.max(0.0, vEnd * vEnd + 2.0 * a * rem));
            dtLoc = tUp + tMid + (vp - vU) / a;
            aLon = -a;
          }
          pts7.push({
            t: tAcc + dtLoc,
            s: sAcc + u,
            x: x + u * cth,
            y: y + u * sth,
            th: mod2pi(th),
            v: vU,
            aLon: aLon,
            aLat: 0.0,
            kappa: 0.0
          });
        }
        x += len * cth;
        y += len * sth;
        tAcc += segmentMinTime(len, vStart, vEnd, vp, a, a).t;
        sAcc += len;
      }

      // Initial point at t = 0
      var initALon = 0.0, initALat = 0.0, initKappa = 0.0;
      if (path.tB1 > 1e-9) {
        initALon = path.aB1;
        initALat = path.s1 * path.aLat;
        initKappa = initALat / (path.v0 * path.v0);
      } else if (path.family === 'SPIRAL7' && path.lC1 > 1e-9) {
        initALat = path.s1 * path.aLat;
        initKappa = path.s1 / path.r1;
      } else if (path.family === 'SPIRAL7' && path.tA1 > 1e-9) {
        initALon = path.aA1;
        initALat = path.s1 * path.aLat;
        initKappa = initALat / (path.v0 * path.v0);
      } else if (path.family === 'SPIRAL_CCC') {
        initALat = path.s1 * path.aLat;
        initKappa = path.s1 / path.rc;
      }
      pts7.push({
        t: 0.0, s: 0.0, x: p0.x, y: p0.y, th: mod2pi(p0.th),
        v: path.v0, aLon: initALon, aLat: initALat, kappa: initKappa
      });

      if (path.family === 'SPIRAL7') {
        pushSpiral(path.v0, path.vc1, path.aB1, path.s1, path.tB1);
        pushConstArc(path.vc1, path.s1, path.r1, path.lC1);
        pushSpiral(path.vc1, path.ve1, path.aA1, path.s1, path.tA1);
        pushStraight(path.lS, path.ve1, path.ve2, path.vpS);
        pushSpiral(path.ve2, path.vc2, path.aB2, path.s2, path.tB2);
        pushConstArc(path.vc2, path.s2, path.r2, path.lC2);
        pushSpiral(path.vc2, path.v1, path.aA2, path.s2, path.tA2);
      } else {
        pushSpiral(path.v0, path.vc, path.aB1, path.s1, path.tB1);
        pushConstArc(path.vc, path.s1, path.rc, path.ccc.l1);
        pushConstArc(path.vc, -path.s1, path.rc, path.ccc.l2);
        pushConstArc(path.vc, path.s1, path.rc, path.ccc.l3);
        pushSpiral(path.vc, path.v1, path.aA2, path.s1, path.tA2);
      }
      return pts7;
    }

    var x = p0.x;
    var y = p0.y;
    var th = mod2pi(p0.th);
    var tAcc = 0.0;
    var sAcc = 0.0;
    var segs = [
      { kind: path.word[0], rad: path.r1, len: path.l1, v0: prof.vIn, v1: prof.va, vp: prof.vp1 },
      { kind: path.word[1], rad: path.r2, len: path.l2, v0: prof.va, v1: prof.vb, vp: prof.vp2 },
      { kind: path.word[2], rad: path.r3, len: path.l3, v0: prof.vb, v1: prof.vOut, vp: prof.vp3 }
    ];

    // Initial kinematics at start of first non-zero segment
    var firstSeg = segs[0];
    for (var fi = 0; fi < 3; fi++) {
      if (segs[fi].len > 1e-9) { firstSeg = segs[fi]; break; }
    }
    var k0 = firstSeg.kind === 'S' ? 0.0 : (firstSeg.kind === 'L' ? 1.0 / firstSeg.rad : -1.0 / firstSeg.rad);
    var sUp0 = Math.max(0.0, (firstSeg.vp * firstSeg.vp - firstSeg.v0 * firstSeg.v0) / (2.0 * aMax));
    var aLon0 = sUp0 > 1e-9 ? aMax : (firstSeg.v0 > firstSeg.v1 + 1e-7 && firstSeg.len <= Math.max(0.0, (firstSeg.v0 * firstSeg.v0 - firstSeg.v1 * firstSeg.v1) / (2.0 * dMax)) + 1e-7 ? -dMax : 0.0);

    var pts = [{
      t: 0.0,
      s: 0.0,
      x: x,
      y: y,
      th: th,
      v: prof.vIn,
      aLon: aLon0,
      aLat: prof.vIn * prof.vIn * k0,
      kappa: k0
    }];

    for (var si = 0; si < 3; si++) {
      var sg = segs[si];
      if (sg.len <= 1e-9) continue;
      var sUp = Math.max(0.0, (sg.vp * sg.vp - sg.v0 * sg.v0) / (2.0 * aMax));
      var sDn = Math.max(0.0, (sg.vp * sg.vp - sg.v1 * sg.v1) / (2.0 * dMax));
      var sMid = Math.max(0.0, sg.len - sUp - sDn);
      var tUp = (sg.vp - sg.v0) / aMax;
      var tMid = sg.vp > 1e-12 ? sMid / sg.vp : 0.0;
      var kappa = sg.kind === 'S' ? 0.0 : (sg.kind === 'L' ? 1.0 / sg.rad : -1.0 / sg.rad);

      var prevU = 0.0;
      for (var m = 1; m <= nSeg; m++) {
        var u = sg.len * m / nSeg;
        var ds = u - prevU;
        prevU = u;
        var nxt = advancePose(x, y, th, sg.kind, sg.rad, ds);
        x = nxt.x;
        y = nxt.y;
        th = nxt.th;

        var vU, dtLoc, aLon;
        if (u <= sUp + 1e-9 && sUp > 1e-9) {
          vU = Math.sqrt(Math.max(0.0, sg.v0 * sg.v0 + 2.0 * aMax * u));
          dtLoc = (vU - sg.v0) / aMax;
          aLon = aMax;
        } else if (u <= sUp + sMid + 1e-9) {
          vU = sg.vp;
          dtLoc = tUp + (sg.vp > 1e-12 ? (u - sUp) / sg.vp : 0.0);
          aLon = 0.0;
        } else {
          var rem = Math.max(0.0, sg.len - u);
          vU = Math.sqrt(Math.max(0.0, sg.v1 * sg.v1 + 2.0 * dMax * rem));
          dtLoc = tUp + tMid + (sg.vp - vU) / dMax;
          aLon = -dMax;
        }

        pts.push({
          t: tAcc + dtLoc,
          s: sAcc + u,
          x: x,
          y: y,
          th: th,
          v: vU,
          aLon: aLon,
          aLat: vU * vU * kappa,
          kappa: kappa
        });
      }
      tAcc += segmentMinTime(sg.len, sg.v0, sg.v1, sg.vp, aMax, dMax).t;
      sAcc += sg.len;
    }
    return pts;
  }

  // Extract the closest point on a sampled leg to a disk center (clamped inside the disk)
  function closestStateOnLegToDisk(p0, leg, center, diskRadius, aMax, dMax) {
    var pts = sampleLeg(p0, leg.path, leg.profile, aMax, dMax, 24);
    var bestIdx = 0;
    var bestD = Infinity;
    for (var i = 0; i < pts.length; i++) {
      var d = Math.hypot(pts[i].x - center.x, pts[i].y - center.y);
      if (d < bestD) {
        bestD = d;
        bestIdx = i;
      }
    }
    var pt = pts[bestIdx];
    var px = pt.x;
    var py = pt.y;
    if (bestD > diskRadius && bestD > 1e-9) {
      px = center.x + (px - center.x) * (diskRadius / bestD);
      py = center.y + (py - center.y) * (diskRadius / bestD);
    }
    return { x: px, y: py, th: pt.th, v: pt.v, dist: bestD, t: pt.t };
  }

  // Nonholonomic necessarily intersecting neighborhoods check (Jang et al. 2017, Sec. III-C, Fig. 2)
  // Traces forward decelerating and backward accelerating maximally steered trajectories
  // (left and right) up to |delta_theta| <= pi/2 and checks unavoidable disk intersections.
  function traceExtremeFunnel(sample, dirSign, turnSign, vMin, vMax, aLonMax, aLatMax) {
    var x = sample.x;
    var y = sample.y;
    var th = sample.th;
    var v = sample.v;
    var pts = [{ x: x, y: y }];
    var dThetaAcc = 0.0;
    var maxAngle = Math.PI * 0.5;
    var dt = 0.08;
    var steps = 36;
    for (var i = 0; i < steps && dThetaAcc < maxAngle; i++) {
      var omega = turnSign * aLatMax / Math.max(vMin, v);
      var stepDt = dt;
      if (dThetaAcc + Math.abs(omega) * stepDt > maxAngle) {
        stepDt = (maxAngle - dThetaAcc) / Math.max(1e-6, Math.abs(omega));
      }
      var thMid = th + dirSign * 0.5 * omega * stepDt;
      var vNext = clamp(v - aLonMax * stepDt, vMin, vMax);
      var vMid = 0.5 * (v + vNext);
      x += dirSign * vMid * Math.cos(thMid) * stepDt;
      y += dirSign * vMid * Math.sin(thMid) * stepDt;
      th = mod2pi(th + dirSign * omega * stepDt);
      v = vNext;
      dThetaAcc += Math.abs(omega) * stepDt;
      pts.push({ x: x, y: y });
    }
    return pts;
  }

  function polylineHitsDisk(pts, cx, cy, r) {
    for (var i = 1; i < pts.length; i++) {
      if (distPointToSegment(pts[i - 1].x, pts[i - 1].y, pts[i].x, pts[i].y, cx, cy) <= r + 1e-6) {
        return true;
      }
    }
    return false;
  }

  function detectNecessaryIntersections(sample, groupIdx, targets, diskRadius, vMin, vMax, aLonMax, aLatMax) {
    var n = targets.length;
    var mask = (1 << groupIdx);
    var count = 0;
    var fwdL = null;
    var fwdR = null;
    var bwdL = null;
    var bwdR = null;
    var maxReach = Math.PI * 0.5 * radiusForSpeed(vMax, aLatMax) + diskRadius;

    for (var k = 0; k < n; k++) {
      if (k === groupIdx) continue;
      var cx = targets[k].x;
      var cy = targets[k].y;
      var d = Math.hypot(sample.x - cx, sample.y - cy);
      if (d <= diskRadius + 1e-6) {
        mask |= (1 << k);
        count++;
        continue;
      }
      if (diskRadius <= 1e-6 || d > maxReach) continue;

      if (!fwdL) {
        fwdL = traceExtremeFunnel(sample, 1, 1, vMin, vMax, aLonMax, aLatMax);
        fwdR = traceExtremeFunnel(sample, 1, -1, vMin, vMax, aLonMax, aLatMax);
        bwdL = traceExtremeFunnel(sample, -1, 1, vMin, vMax, aLonMax, aLatMax);
        bwdR = traceExtremeFunnel(sample, -1, -1, vMin, vMax, aLonMax, aLatMax);
      }

      var hitFwd = polylineHitsDisk(fwdL, cx, cy, diskRadius) && polylineHitsDisk(fwdR, cx, cy, diskRadius);
      var hitBwd = polylineHitsDisk(bwdL, cx, cy, diskRadius) && polylineHitsDisk(bwdR, cx, cy, diskRadius);
      if (hitFwd || hitBwd) {
        mask |= (1 << k);
        count++;
      }
    }
    return { mask: mask, extraCount: count };
  }

  // Generate Halton quasi-random state samples on the boundary of each target disk
  // (Jang et al. 2017, Sec. III-B, Fig. 1: entering headings, speeds in [vMin, vMax])
  function buildSamples(targets, diskRadius, speeds, samplesPerDisk, vMin, vMax, aLonMax, aLatMax) {
    var n = targets.length;
    var nodes = [];
    var groups = [];
    var necPairs = 0;
    for (var i = 0; i < n; i++) {
      var gList = [];
      for (var j = 0; j < samplesPerDisk; j++) {
        // Offset index per target so different disks do not mirror identical angles
        var hIdx = i * samplesPerDisk + j + 1;
        var uAlpha = halton(hIdx, 2);
        var uHead = halton(hIdx, 3);
        var uSpeed = halton(hIdx, 5);
        var alpha = uAlpha * TAU;
        var px = targets[i].x + diskRadius * Math.cos(alpha);
        var py = targets[i].y + diskRadius * Math.sin(alpha);
        var th;
        if (diskRadius > 1e-6) {
          // Entering heading: within (-82 deg, +82 deg) of inward normal (alpha + pi)
          th = mod2pi(alpha + Math.PI + (uHead - 0.5) * Math.PI * 0.92);
        } else {
          th = uHead * TAU;
        }
        var spIdx = Math.min(speeds.length - 1, Math.floor(uSpeed * speeds.length));
        var v = speeds[spIdx];
        var node = {
          id: nodes.length,
          group: i,
          x: px,
          y: py,
          th: th,
          v: v,
          alpha: alpha,
          necMask: (1 << i),
          necExtra: 0
        };
        var nec = detectNecessaryIntersections(node, i, targets, diskRadius, vMin, vMax, aLonMax, aLatMax);
        node.necMask = nec.mask;
        node.necExtra = nec.extraCount;
        necPairs += nec.extraCount;
        nodes.push(node);
        gList.push(node.id);
      }
      groups.push(gList);
    }
    return { nodes: nodes, groups: groups, necPairs: necPairs };
  }

  // Construct reduced roadmap with devious-path pruning (Jang et al. 2017, Sec. III-B)
  // and exact trajectory-to-disk intersection masks.
  function buildRoadmap(sampleData, targets, diskRadius, radii, vMin, vMax, aLonMax, aLatMax, enablePruning) {
    var nodes = sampleData.nodes;
    var M = nodes.length;
    var n = targets.length;
    var rMin = radiusForSpeed(vMin, aLatMax);
    var cost = new Float64Array(M * M);
    var mask = new Int32Array(M * M);
    for (var z = 0; z < M * M; z++) cost[z] = Infinity;

    var totalPairs = 0;
    var prunedPairs = 0;

    // Track best fallback edge per (node u, target group g) in case pruning removes all edges to g
    var bestFallback = [];
    for (var u0 = 0; u0 < M; u0++) {
      var row = [];
      for (var g0 = 0; g0 < n; g0++) row.push({ w: -1, dub: Infinity });
      bestFallback.push(row);
    }

    for (var u = 0; u < M; u++) {
      var nu = nodes[u];
      for (var w = 0; w < M; w++) {
        var nw = nodes[w];
        if (nu.group === nw.group) continue;
        totalPairs++;
        var euclid = Math.hypot(nw.x - nu.x, nw.y - nu.y);
        var dDub = shortestDubinsLength(nu, nw, rMin);
        if (dDub < bestFallback[u][nw.group].dub) {
          bestFallback[u][nw.group] = { w: w, dub: dDub };
        }
        // Jang et al. Sec. III-B devious-path heuristic: skip when L_Dubins(R_min) > 2 * straight-line distance
        if (enablePruning && euclid > 1e-3 && dDub > 2.0 * euclid) {
          prunedPairs++;
          continue;
        }
        var leg = fastestLeg(nu, nw, nu.v, nw.v, radii, vMin, vMax, aLonMax, aLonMax, aLatMax);
        if (!Number.isFinite(leg.time) || !leg.path) continue;
        var idx = u * M + w;
        cost[idx] = leg.time;
        var eMask = nu.necMask | nw.necMask;
        for (var k = 0; k < n; k++) {
          if (eMask & (1 << k)) continue;
          if (legIntersectsDisk(nu, leg.path, targets[k], diskRadius)) {
            eMask |= (1 << k);
          }
        }
        mask[idx] = eMask;
      }
    }

    // Ensure every node retains at least one edge to every other group if pruning removed all
    if (enablePruning) {
      for (var u2 = 0; u2 < M; u2++) {
        var nu2 = nodes[u2];
        for (var g2 = 0; g2 < n; g2++) {
          if (g2 === nu2.group) continue;
          var hasEdge = false;
          var grpNodes = sampleData.groups[g2];
          for (var gi = 0; gi < grpNodes.length; gi++) {
            if (Number.isFinite(cost[u2 * M + grpNodes[gi]])) {
              hasEdge = true;
              break;
            }
          }
          if (!hasEdge && bestFallback[u2][g2].w >= 0) {
            var wf = bestFallback[u2][g2].w;
            var nwf = nodes[wf];
            var legF = fastestLeg(nu2, nwf, nu2.v, nwf.v, radii, vMin, vMax, aLonMax, aLonMax, aLatMax);
            if (Number.isFinite(legF.time) && legF.path) {
              var idxF = u2 * M + wf;
              cost[idxF] = legF.time;
              var eMaskF = (1 << nu2.group) | (1 << nwf.group);
              for (var kf = 0; kf < n; kf++) {
                if (eMaskF & (1 << kf)) continue;
                if (legIntersectsDisk(nu2, legF.path, targets[kf], diskRadius)) {
                  eMaskF |= (1 << kf);
                }
              }
              mask[idxF] = eMaskF;
              prunedPairs = Math.max(0, prunedPairs - 1);
            }
          }
        }
      }
    }

    // Build compact adjacency list per node for fast GTSP DP transitions
    var adj = [];
    for (var u3 = 0; u3 < M; u3++) {
      var list = [];
      for (var w3 = 0; w3 < M; w3++) {
        var c3 = cost[u3 * M + w3];
        if (Number.isFinite(c3)) {
          list.push({ w: w3, g: nodes[w3].group, c: c3, m: mask[u3 * M + w3] });
        }
      }
      adj.push(list);
    }

    return {
      M: M,
      cost: cost,
      mask: mask,
      adj: adj,
      totalPairs: totalPairs,
      prunedPairs: prunedPairs
    };
  }

  // Exact bitmask GTSP solver over the reduced roadmap with intersecting neighborhoods (for n <= 8)
  function solveGtspExact(sampleData, roadmap, n) {
    var nodes = sampleData.nodes;
    var M = roadmap.M;
    var cost = roadmap.cost;
    var edgeMask = roadmap.mask;
    var adj = roadmap.adj;
    var fullMask = (1 << n) - 1;
    var numMasks = 1 << n;

    // Anchor on group 0: any valid tour must cover group 0, either via a sample of group 0
    // or via an edge intersecting group 0. Check all nodes covering group 0 (starting with group 0).
    var startSet = new Int8Array(M);
    var starts = [];
    var g0 = sampleData.groups[0];
    var i;
    for (i = 0; i < g0.length; i++) {
      startSet[g0[i]] = 1;
      starts.push(g0[i]);
    }
    for (i = 0; i < M; i++) {
      if (!startSet[i] && (nodes[i].necMask & 1)) {
        startSet[i] = 1;
        starts.push(i);
      }
    }

    // Group masks by popcount so DP advances strictly monotonically
    var masksByPop = [];
    for (i = 0; i <= n; i++) masksByPop.push([]);
    for (var m = 1; m < numMasks; m++) {
      var pc = 0;
      var tmp = m;
      while (tmp) { pc += tmp & 1; tmp >>= 1; }
      masksByPop[pc].push(m);
    }

    var dp = new Float64Array(numMasks * M);
    var prevNode = new Int16Array(numMasks * M);
    var prevMask = new Int32Array(numMasks * M);

    var bestTime = Infinity;
    var bestSeq = null;

    for (var si = 0; si < starts.length; si++) {
      var s0 = starts[si];
      var initMask = nodes[s0].necMask;
      dp.fill(Infinity);
      dp[initMask * M + s0] = 0.0;
      prevNode[initMask * M + s0] = -1;
      prevMask[initMask * M + s0] = 0;

      for (var pcIdx = 1; pcIdx <= n; pcIdx++) {
        var mList = masksByPop[pcIdx];
        for (var mi = 0; mi < mList.length; mi++) {
          var cm = mList[mi];
          if ((cm & initMask) === 0) continue;
          var base = cm * M;
          for (var u = 0; u < M; u++) {
            var curCost = dp[base + u];
            if (!Number.isFinite(curCost) || curCost >= bestTime) continue;

            // Check tour closure back to s0
            var closeCost = cost[u * M + s0];
            if (u !== s0 && Number.isFinite(closeCost)) {
              var finalMask = cm | edgeMask[u * M + s0];
              if (finalMask === fullMask) {
                var tot = curCost + closeCost;
                if (tot < bestTime) {
                  bestTime = tot;
                  // Reconstruct sequence
                  var seq = [];
                  var cu = u;
                  var ck = cm;
                  while (cu >= 0) {
                    seq.push(cu);
                    var pIdx = ck * M + cu;
                    var pu = prevNode[pIdx];
                    var pk = prevMask[pIdx];
                    cu = pu;
                    ck = pk;
                  }
                  seq.reverse();
                  bestSeq = seq;
                }
              }
            }

            if (cm === fullMask) continue;
            var edges = adj[u];
            for (var ei = 0; ei < edges.length; ei++) {
              var e = edges[ei];
              // Only advance into a group not yet covered
              if (cm & (1 << e.g)) continue;
              var nm = cm | e.m;
              if (nm === cm) continue;
              var nc = curCost + e.c;
              if (nc >= bestTime) continue;
              var nIdx = nm * M + e.w;
              if (nc < dp[nIdx]) {
                dp[nIdx] = nc;
                prevNode[nIdx] = u;
                prevMask[nIdx] = cm;
              }
            }
          }
        }
      }
    }

    return { time: bestTime, nodeSeq: bestSeq };
  }

  // Heuristic GTSP fallback for n > 8 (nearest-group + 2-opt order + cyclic DP over samples)
  function solveGtspHeuristic(sampleData, roadmap, targets) {
    var n = targets.length;
    var order = [0];
    var used = new Int8Array(n);
    used[0] = 1;
    for (var step = 1; step < n; step++) {
      var last = order[order.length - 1];
      var bestJ = -1;
      var bestD = Infinity;
      for (var j = 0; j < n; j++) {
        if (used[j]) continue;
        var d = Math.hypot(targets[j].x - targets[last].x, targets[j].y - targets[last].y);
        if (d < bestD) { bestD = d; bestJ = j; }
      }
      order.push(bestJ);
      used[bestJ] = 1;
    }

    // 2-opt on Euclidean center order
    var improved = true;
    while (improved) {
      improved = false;
      for (var a = 1; a < n - 1; a++) {
        for (var b = a + 1; b < n; b++) {
          var pA = targets[order[a - 1]];
          var pB = targets[order[a]];
          var pC = targets[order[b]];
          var pD = targets[order[(b + 1) % n]];
          var before = Math.hypot(pB.x - pA.x, pB.y - pA.y) + Math.hypot(pD.x - pC.x, pD.y - pC.y);
          var after = Math.hypot(pC.x - pA.x, pC.y - pA.y) + Math.hypot(pD.x - pB.x, pD.y - pB.y);
          if (after + 1e-6 < before) {
            var rev = order.slice(a, b + 1).reverse();
            order = order.slice(0, a).concat(rev, order.slice(b + 1));
            improved = true;
          }
        }
      }
    }

    var M = roadmap.M;
    var cost = roadmap.cost;
    var groups = sampleData.groups;
    var g0 = groups[order[0]];
    var bestTime = Infinity;
    var bestSeq = null;

    for (var s0i = 0; s0i < g0.length; s0i++) {
      var s0 = g0[s0i];
      var curDp = new Map();
      curDp.set(s0, 0.0);
      var back = [];
      for (var k = 1; k < n; k++) {
        var nextGrp = groups[order[k]];
        var nextDp = new Map();
        var prevMap = new Map();
        for (var ni = 0; ni < nextGrp.length; ni++) {
          var w = nextGrp[ni];
          var bestW = Infinity;
          var bestU = -1;
          curDp.forEach(function (val, u) {
            var c = cost[u * M + w];
            if (val + c < bestW) {
              bestW = val + c;
              bestU = u;
            }
          });
          if (bestU >= 0) {
            nextDp.set(w, bestW);
            prevMap.set(w, bestU);
          }
        }
        curDp = nextDp;
        back.push(prevMap);
      }
      curDp.forEach(function (val, u) {
        var tot = val + cost[u * M + s0];
        if (tot < bestTime) {
          bestTime = tot;
          var seq = [u];
          var cur = u;
          for (var bk = back.length - 1; bk >= 0; bk--) {
            cur = back[bk].get(cur);
            seq.push(cur);
          }
          seq.reverse();
          bestSeq = seq;
        }
      });
    }

    return { time: bestTime, nodeSeq: bestSeq };
  }

  // Re-partition a GTSP tour into exactly n ordered target-visit waypoints
  // (Jang et al. 2017, Sec. III-E: creates entering states for any disks visited in transit)
  function repartitionTour(nodeSeq, nodes, targets, diskRadius, radii, vMin, vMax, aLonMax, aLatMax) {
    var n = targets.length;
    var visited = new Int8Array(n);
    var waypoints = [];
    var kLen = nodeSeq.length;

    for (var i = 0; i < kLen; i++) {
      var nu = nodes[nodeSeq[i]];
      var nw = nodes[nodeSeq[(i + 1) % kLen]];
      if (!visited[nu.group]) {
        visited[nu.group] = 1;
        waypoints.push({
          targetIdx: nu.group,
          x: nu.x,
          y: nu.y,
          th: nu.th,
          v: nu.v
        });
      }
      // Check any unvisited disks intersected along the leg nu -> nw in time order
      var leg = fastestLeg(nu, nw, nu.v, nw.v, radii, vMin, vMax, aLonMax, aLonMax, aLatMax);
      if (!leg.path) continue;
      var inTransit = [];
      for (var tIdx = 0; tIdx < n; tIdx++) {
        if (visited[tIdx] || tIdx === nw.group) continue;
        if (legIntersectsDisk(nu, leg.path, targets[tIdx], diskRadius)) {
          var st = closestStateOnLegToDisk(nu, leg, targets[tIdx], diskRadius, aLonMax, aLonMax);
          inTransit.push({ targetIdx: tIdx, x: st.x, y: st.y, th: st.th, v: st.v, t: st.t });
        }
      }
      inTransit.sort(function (a, b) { return a.t - b.t; });
      for (var j = 0; j < inTransit.length; j++) {
        visited[inTransit[j].targetIdx] = 1;
        waypoints.push({
          targetIdx: inTransit[j].targetIdx,
          x: inTransit[j].x,
          y: inTransit[j].y,
          th: inTransit[j].th,
          v: inTransit[j].v
        });
      }
    }

    // Safety fallback if any disk remained unmarked due to numerical boundary tolerance
    for (var r = 0; r < n; r++) {
      if (!visited[r]) {
        waypoints.push({
          targetIdx: r,
          x: targets[r].x,
          y: targets[r].y,
          th: 0.0,
          v: vMin
        });
      }
    }
    return waypoints;
  }

  function projectToDisk(x, y, cx, cy, r) {
    if (r <= 1e-9) return { x: cx, y: cy };
    var dx = x - cx;
    var dy = y - cy;
    var d = Math.hypot(dx, dy);
    if (d <= r) return { x: x, y: y };
    return { x: cx + dx * (r / d), y: cy + dy * (r / d) };
  }

  // Evaluate closed tour legs for a given waypoint sequence (with continuous spiral speed polish)
  function buildTourFromWaypoints(waypoints, radii, vMin, vMax, aLonMax, aLatMax, polish) {
    var n = waypoints.length;
    var legs = [];
    var totalTime = 0.0;
    var totalLength = 0.0;
    for (var i = 0; i < n; i++) {
      var a = waypoints[i];
      var b = waypoints[(i + 1) % n];
      var leg = fastestLeg(a, b, a.v, b.v, radii, vMin, vMax, aLonMax, aLonMax, aLatMax, Boolean(polish));
      if (!Number.isFinite(leg.time) || !leg.path) return null;
      legs.push({
        fromTarget: a.targetIdx,
        toTarget: b.targetIdx,
        p0: { x: a.x, y: a.y, th: a.th, v: a.v },
        p1: { x: b.x, y: b.y, th: b.th, v: b.v },
        time: leg.time,
        length: leg.path.length,
        path: leg.path,
        profile: leg.profile
      });
      totalTime += leg.time;
      totalLength += leg.path.length;
    }
    return {
      waypoints: waypoints,
      legs: legs,
      totalTime: totalTime,
      totalLength: totalLength
    };
  }

  // Step 4: Alternating 3-state continuous tour refinement (Jang et al. 2017, Sec. III-E)
  // Holds (k-1) and (k+1) fixed while continuously optimizing (x_k, y_k, th_k, v_k)
  // inside disk D_k x [0, 2pi) x [vMin, vMax], alternating even and odd indices.
  function refineTour(initWaypoints, targets, diskRadius, radii, vMin, vMax, aLonMax, aLatMax, numSweeps, fixedSpeed, polishLegs) {
    var wps = [];
    var n = initWaypoints.length;
    var i;
    for (i = 0; i < n; i++) {
      wps.push({
        targetIdx: initWaypoints[i].targetIdx,
        x: initWaypoints[i].x,
        y: initWaypoints[i].y,
        th: initWaypoints[i].th,
        v: fixedSpeed !== null ? fixedSpeed : initWaypoints[i].v
      });
    }

    var scales = numSweeps >= 3 ? [1.0, 0.42, 0.16] : (numSweeps === 2 ? [1.0, 0.35] : [0.8]);
    var basePosStep = Math.max(4.0, diskRadius * 0.45);
    var baseAngStep = 0.42;
    var baseSpdStep = Math.max(0.5, (vMax - vMin) * 0.35);

    function pairCost(prev, curr, next) {
      var l1 = fastestLeg(prev, curr, prev.v, curr.v, radii, vMin, vMax, aLonMax, aLonMax, aLatMax);
      if (!Number.isFinite(l1.time)) return Infinity;
      var l2 = fastestLeg(curr, next, curr.v, next.v, radii, vMin, vMax, aLonMax, aLonMax, aLatMax);
      if (!Number.isFinite(l2.time)) return Infinity;
      return l1.time + l2.time;
    }

    for (var sweep = 0; sweep < scales.length; sweep++) {
      var sc = scales[sweep];
      var dp = basePosStep * sc;
      var da = baseAngStep * sc;
      var dv = baseSpdStep * sc;

      for (var parity = 0; parity < 2; parity++) {
        for (var k = parity; k < n; k += 2) {
          var prev = wps[(k - 1 + n) % n];
          var curr = wps[k];
          var next = wps[(k + 1) % n];
          var ctr = targets[curr.targetIdx];
          var best = { targetIdx: curr.targetIdx, x: curr.x, y: curr.y, th: curr.th, v: curr.v };
          var bestC = pairCost(prev, best, next);

          // 1. Direct pass-through test: if direct leg prev -> next already visits disk D_k
          var directLeg = fastestLeg(prev, next, prev.v, next.v, radii, vMin, vMax, aLonMax, aLonMax, aLatMax);
          if (directLeg.path && legIntersectsDisk(prev, directLeg.path, ctr, diskRadius)) {
            var passSt = closestStateOnLegToDisk(prev, directLeg, ctr, diskRadius, aLonMax, aLonMax);
            var candPass = {
              targetIdx: curr.targetIdx,
              x: passSt.x,
              y: passSt.y,
              th: passSt.th,
              v: fixedSpeed !== null ? fixedSpeed : clamp(passSt.v, vMin, vMax)
            };
            var cPass = pairCost(prev, candPass, next);
            if (cPass < bestC - 1e-6) {
              best = candPass;
              bestC = cPass;
            }
          }

          // 2. Chord-aligned heading probe (useful after moving targets)
          var chordTh = mod2pi(Math.atan2(next.y - prev.y, next.x - prev.x));
          if (Math.abs(wrapPi(chordTh - best.th)) > 0.08) {
            var candCh = { targetIdx: best.targetIdx, x: best.x, y: best.y, th: chordTh, v: best.v };
            var cCh = pairCost(prev, candCh, next);
            if (cCh < bestC - 1e-6) { best = candCh; bestC = cCh; }
          }

          // 3. Position coordinate search inside closed disk D_k (4 cardinal + 2 diagonal directions)
          if (diskRadius > 1e-6) {
            var dirs = [
              [dp, 0], [-dp, 0], [0, dp], [0, -dp],
              [0.707 * dp, 0.707 * dp], [-0.707 * dp, 0.707 * dp],
              [0.707 * dp, -0.707 * dp], [-0.707 * dp, -0.707 * dp]
            ];
            for (var di = 0; di < dirs.length; di++) {
              var pr = projectToDisk(best.x + dirs[di][0], best.y + dirs[di][1], ctr.x, ctr.y, diskRadius);
              var candP = { targetIdx: best.targetIdx, x: pr.x, y: pr.y, th: best.th, v: best.v };
              var cP = pairCost(prev, candP, next);
              if (cP < bestC - 1e-6) {
                best = candP;
                bestC = cP;
              }
            }
          }

          // 4. Heading coordinate search
          var angOffsets = [da, -da, 0.5 * da, -0.5 * da];
          for (var ai = 0; ai < angOffsets.length; ai++) {
            var candA = { targetIdx: best.targetIdx, x: best.x, y: best.y, th: mod2pi(best.th + angOffsets[ai]), v: best.v };
            var cA = pairCost(prev, candA, next);
            if (cA < bestC - 1e-6) {
              best = candA;
              bestC = cA;
            }
          }

          // 5. Speed coordinate search in [vMin, vMax] (only when variable speed is active)
          if (fixedSpeed === null && vMax > vMin + 1e-6) {
            var spdCands = [
              clamp(best.v - dv, vMin, vMax),
              clamp(best.v + dv, vMin, vMax),
              vMin,
              vMax
            ];
            for (var vi = 0; vi < spdCands.length; vi++) {
              var sv = spdCands[vi];
              if (Math.abs(sv - best.v) < 1e-4) continue;
              var candV = { targetIdx: best.targetIdx, x: best.x, y: best.y, th: best.th, v: sv };
              var cV = pairCost(prev, candV, next);
              if (cV < bestC - 1e-6) {
                best = candV;
                bestC = cV;
              }
            }
          }

          wps[k] = best;
        }
      }
    }

    return buildTourFromWaypoints(wps, radii, vMin, vMax, aLonMax, aLatMax, polishLegs !== false);
  }

  // Sample an entire closed tour into a uniform diagnostic / animation / CSV array
  function sampleTour(tour, targets, diskRadius, aLonMax, aLatMax, ptsPerSeg) {
    var samples = [];
    var visitTimes = [];
    var tOffset = 0.0;
    var n = tour.legs.length;
    var targetCount = targets.length;

    for (var li = 0; li < n; li++) {
      var leg = tour.legs[li];
      visitTimes.push({
        t: tOffset,
        targetIdx: leg.fromTarget,
        x: leg.p0.x,
        y: leg.p0.y,
        th: leg.p0.th,
        v: leg.p0.v
      });
      var legPts = sampleLeg(leg.p0, leg.path, leg.profile, aLonMax, aLonMax, ptsPerSeg || 18);
      var startIdx = li === 0 ? 0 : 1;
      for (var j = startIdx; j < legPts.length; j++) {
        var pt = legPts[j];
        // Determine which target disk (1-indexed) contains this point, or 0 if in transit
        var tId = 0;
        var bestD = diskRadius + 1e-3;
        for (var k = 0; k < targetCount; k++) {
          var dk = Math.hypot(pt.x - targets[k].x, pt.y - targets[k].y);
          if (dk <= bestD) {
            bestD = dk;
            tId = k + 1;
          }
        }
        samples.push({
          t: tOffset + pt.t,
          x: pt.x,
          y: pt.y,
          theta: pt.th,
          v: pt.v,
          aLon: pt.aLon,
          aLat: pt.aLat,
          kappa: pt.kappa,
          turnRadius: (pt.v * pt.v) / aLatMax,
          targetId: tId,
          legIdx: li
        });
      }
      tOffset += leg.time;
    }

    // Ensure exact closure sample at t = totalTime
    if (samples.length > 0) {
      var last = samples[samples.length - 1];
      last.t = tour.totalTime;
    }

    return { samples: samples, visitTimes: visitTimes };
  }

  // Evaluate state at arbitrary time t in [0, totalTime] by linear interpolation
  function stateAtTime(samples, t) {
    if (!samples || !samples.length) return null;
    var n = samples.length;
    if (t <= samples[0].t) return samples[0];
    if (t >= samples[n - 1].t) return samples[n - 1];
    var lo = 0;
    var hi = n - 1;
    while (hi - lo > 1) {
      var mid = (lo + hi) >> 1;
      if (samples[mid].t <= t) lo = mid;
      else hi = mid;
    }
    var a = samples[lo];
    var b = samples[hi];
    var dt = b.t - a.t;
    var f = dt > 1e-9 ? clamp((t - a.t) / dt, 0.0, 1.0) : 0.0;
    var dTh = wrapPi(b.theta - a.theta);
    return {
      t: t,
      x: a.x + f * (b.x - a.x),
      y: a.y + f * (b.y - a.y),
      theta: mod2pi(a.theta + f * dTh),
      v: a.v + f * (b.v - a.v),
      aLon: f < 0.5 ? a.aLon : b.aLon,
      aLat: a.aLat + f * (b.aLat - a.aLat),
      kappa: a.kappa + f * (b.kappa - a.kappa),
      turnRadius: a.turnRadius + f * (b.turnRadius - a.turnRadius),
      targetId: f < 0.5 ? a.targetId : b.targetId
    };
  }

  // Solve a single mode (either variable-speed DC-TSPN or constant-speed DTSPN)
  function solveMode(targets, diskRadius, vMin, vMax, aLonMax, aLatMax, opts) {
    var n = targets.length;
    var rMin = radiusForSpeed(vMin, aLatMax);
    var rMax = radiusForSpeed(vMax, aLatMax);
    var fixedSpeed = opts.fixedSpeed !== undefined ? opts.fixedSpeed : null;
    var samplesPerDisk = opts.samplesPerDisk || 8;
    var nRadii = opts.nRadii || 4;
    var refineSweeps = opts.refineSweeps !== undefined ? opts.refineSweeps : 3;

    var radii, speeds;
    if (fixedSpeed !== null) {
      var rFix = radiusForSpeed(fixedSpeed, aLatMax);
      radii = [rFix];
      speeds = [fixedSpeed];
    } else if (vMax - vMin <= 1e-4) {
      radii = [rMax];
      speeds = [vMax];
    } else {
      radii = radiiSamplesExp(rMin, rMax, nRadii);
      speeds = [];
      for (var ri = 0; ri < radii.length; ri++) {
        speeds.push(clamp(speedForRadius(radii[ri], vMax, aLatMax), vMin, vMax));
      }
    }

    var sampleData = buildSamples(
      targets,
      diskRadius,
      speeds,
      samplesPerDisk,
      fixedSpeed !== null ? fixedSpeed : vMin,
      fixedSpeed !== null ? fixedSpeed : vMax,
      aLonMax,
      aLatMax
    );

    var roadmap = buildRoadmap(
      sampleData,
      targets,
      diskRadius,
      radii,
      fixedSpeed !== null ? fixedSpeed : vMin,
      fixedSpeed !== null ? fixedSpeed : vMax,
      aLonMax,
      aLatMax,
      true
    );

    var gtsp = n <= 8
      ? solveGtspExact(sampleData, roadmap, n)
      : solveGtspHeuristic(sampleData, roadmap, targets);

    // Fallback without pruning if rare edge case returned Infinity
    if (!gtsp.nodeSeq || !Number.isFinite(gtsp.time)) {
      roadmap = buildRoadmap(
        sampleData,
        targets,
        diskRadius,
        radii,
        fixedSpeed !== null ? fixedSpeed : vMin,
        fixedSpeed !== null ? fixedSpeed : vMax,
        aLonMax,
        aLatMax,
        false
      );
      gtsp = n <= 8
        ? solveGtspExact(sampleData, roadmap, n)
        : solveGtspHeuristic(sampleData, roadmap, targets);
    }

    var initWps = repartitionTour(
      gtsp.nodeSeq,
      sampleData.nodes,
      targets,
      diskRadius,
      radii,
      fixedSpeed !== null ? fixedSpeed : vMin,
      fixedSpeed !== null ? fixedSpeed : vMax,
      aLonMax,
      aLatMax
    );

    var preTour = buildTourFromWaypoints(
      initWps,
      radii,
      fixedSpeed !== null ? fixedSpeed : vMin,
      fixedSpeed !== null ? fixedSpeed : vMax,
      aLonMax,
      aLatMax
    );
    var preRefineTime = preTour ? preTour.totalTime : gtsp.time;

    var tour = refineTour(
      initWps,
      targets,
      diskRadius,
      radii,
      fixedSpeed !== null ? fixedSpeed : vMin,
      fixedSpeed !== null ? fixedSpeed : vMax,
      aLonMax,
      aLatMax,
      refineSweeps,
      fixedSpeed,
      opts.polishLegs !== false
    );

    if (!tour || (preTour && preTour.totalTime < tour.totalTime)) {
      tour = preTour;
    }

    return {
      tour: tour,
      preRefineTime: preRefineTime,
      samples: sampleData.nodes,
      necPairs: sampleData.necPairs,
      totalPairs: roadmap.totalPairs,
      prunedPairs: roadmap.prunedPairs,
      radii: radii
    };
  }

  // Main entry point: solves DC-TSPN and constant-speed DTSPN (v_max) baseline
  function solve(opts) {
    var t0 = (typeof performance !== 'undefined' && performance.now) ? performance.now() : Date.now();
    var targets = opts.targets || PRESETS['tight-cluster'].targets;
    var n = targets.length;
    if (n < 3) return null;

    var diskRadius = Math.max(0.0, opts.diskRadius !== undefined ? opts.diskRadius : DEFAULT_DISK_RADIUS);
    var vMax = opts.vMax !== undefined ? opts.vMax : DEFAULT_V_MAX;
    var speedRatio = clamp(opts.speedRatio !== undefined ? opts.speedRatio : DEFAULT_SPEED_RATIO, 0.25, 1.0);
    var vMin = vMax * speedRatio;
    var aLonMax = opts.aLonMax !== undefined ? opts.aLonMax : DEFAULT_A_LON;
    var aLatMax = Math.max(1.0, opts.aLatMax !== undefined ? opts.aLatMax : DEFAULT_A_LAT);
    var fastDrag = Boolean(opts.fastDrag);

    var rMin = radiusForSpeed(vMin, aLatMax);
    var rMax = radiusForSpeed(vMax, aLatMax);

    var samplesVar = fastDrag ? 6 : (n >= 7 ? 7 : 8);
    var samplesConst = fastDrag ? 6 : 8;
    var sweepsVar = fastDrag ? 1 : 3;
    var sweepsConst = fastDrag ? 1 : 3;
    var nRadii = fastDrag ? 3 : 4;

    // 1. Solve variable-speed DC-TSPN
    var varRes = solveMode(targets, diskRadius, vMin, vMax, aLonMax, aLatMax, {
      fixedSpeed: null,
      samplesPerDisk: samplesVar,
      nRadii: nRadii,
      refineSweeps: sweepsVar,
      polishLegs: !fastDrag
    });

    // 2. Solve constant-speed DTSPN baseline at v = v_max (with equal refinement effort)
    var constMaxRes = solveMode(targets, diskRadius, vMax, vMax, aLonMax, aLatMax, {
      fixedSpeed: vMax,
      samplesPerDisk: samplesConst,
      nRadii: 1,
      refineSweeps: sweepsConst,
      polishLegs: false
    });

    // Fair baseline check: also refine a constant-v_max tour from varRes's visiting order
    if (constMaxRes && constMaxRes.tour && varRes && varRes.tour) {
      var constFromVar = refineTour(
        varRes.tour.waypoints,
        targets,
        diskRadius,
        constMaxRes.radii,
        vMax,
        vMax,
        aLonMax,
        aLatMax,
        fastDrag ? 1 : 2,
        vMax,
        false
      );
      if (constFromVar && constFromVar.totalTime < constMaxRes.tour.totalTime - 1e-6) {
        constMaxRes.tour = constFromVar;
      }
    }

    // 3. Warm-start guarantee: constant-speed DTSPN is a feasible subset of DC-TSPN,
    // so if refining from constMaxRes improves upon varRes, adopt the refined solution.
    if (constMaxRes && constMaxRes.tour && varRes && varRes.tour) {
      if (constMaxRes.tour.totalTime < varRes.tour.totalTime + 1e-3 || speedRatio >= 0.999) {
        var warmRefined = refineTour(
          constMaxRes.tour.waypoints,
          targets,
          diskRadius,
          varRes.radii,
          vMin,
          vMax,
          aLonMax,
          aLatMax,
          fastDrag ? 1 : 2,
          null,
          !fastDrag
        );
        if (warmRefined && warmRefined.totalTime < varRes.tour.totalTime - 1e-6) {
          varRes.tour = warmRefined;
        }
        // Final exact dominance guard at speedRatio == 1
        if (constMaxRes.tour.totalTime < varRes.tour.totalTime) {
          varRes.tour = constMaxRes.tour;
        }
      }
    }

    // 4. Sample dense trajectories for rendering, diagnostics, animation, and CSV export
    var varSampled = sampleTour(varRes.tour, targets, diskRadius, aLonMax, aLatMax, fastDrag ? 12 : 20);
    var constSampled = sampleTour(constMaxRes.tour, targets, diskRadius, aLonMax, aLatMax, fastDrag ? 10 : 16);

    // 5. Verify disk coverage & dynamic bounds for diagnostic telemetry
    var maxDiskErr = 0.0;
    for (var ti = 0; ti < n; ti++) {
      var minD = Infinity;
      for (var si = 0; si < varSampled.samples.length; si++) {
        var sp = varSampled.samples[si];
        var d = Math.hypot(sp.x - targets[ti].x, sp.y - targets[ti].y);
        if (d < minD) minD = d;
      }
      var err = Math.max(0.0, minD - diskRadius);
      if (err > maxDiskErr) maxDiskErr = err;
    }

    var t1 = (typeof performance !== 'undefined' && performance.now) ? performance.now() : Date.now();
    var savingsPct = constMaxRes.tour.totalTime > 1e-9
      ? 100.0 * (constMaxRes.tour.totalTime - varRes.tour.totalTime) / constMaxRes.tour.totalTime
      : 0.0;
    var refineGainPct = varRes.preRefineTime > 1e-9
      ? 100.0 * (varRes.preRefineTime - varRes.tour.totalTime) / varRes.preRefineTime
      : 0.0;

    return {
      targets: cloneTargets(targets),
      diskRadius: diskRadius,
      vMin: vMin,
      vMax: vMax,
      speedRatio: speedRatio,
      aLonMax: aLonMax,
      aLatMax: aLatMax,
      rMin: rMin,
      rMax: rMax,
      tour: varRes.tour,
      samples: varSampled.samples,
      visitTimes: varSampled.visitTimes,
      roadmapSamples: varRes.samples,
      preRefineTime: varRes.preRefineTime,
      refineGainPct: Math.max(0.0, refineGainPct),
      necPairs: varRes.necPairs,
      totalPairs: varRes.totalPairs,
      prunedPairs: varRes.prunedPairs,
      prunedPct: varRes.totalPairs > 0 ? (100.0 * varRes.prunedPairs / varRes.totalPairs) : 0.0,
      baselineTour: constMaxRes.tour,
      baselineSamples: constSampled.samples,
      savingsPct: savingsPct,
      maxDiskErr: maxDiskErr,
      computeMs: t1 - t0
    };
  }

  global.DynamicDTSPN = {
    TAU: TAU,
    DEFAULT_V_MAX: DEFAULT_V_MAX,
    DEFAULT_SPEED_RATIO: DEFAULT_SPEED_RATIO,
    DEFAULT_A_LON: DEFAULT_A_LON,
    DEFAULT_A_LAT: DEFAULT_A_LAT,
    DEFAULT_DISK_RADIUS: DEFAULT_DISK_RADIUS,
    PRESETS: PRESETS,
    cloneTargets: cloneTargets,
    radiusForSpeed: radiusForSpeed,
    speedForRadius: speedForRadius,
    cscMultiRadius: cscMultiRadius,
    cccEqualRadius: cccEqualRadius,
    spiralStep: spiralStep,
    solveSpiral7Seg: solveSpiral7Seg,
    legMinTime: legMinTime,
    fastestLeg: fastestLeg,
    sampleLeg: sampleLeg,
    sampleTour: sampleTour,
    stateAtTime: stateAtTime,
    solve: solve
  };
})(typeof window !== 'undefined' ? window : globalThis);
