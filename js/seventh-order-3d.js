// Seventh-order 3D parametric polynomial / Bezier trajectory generator with
// exact G3 continuity, bounded spatial curvature kappa(s) <= kappa_max,
// bounded pitch angle |gamma(s)| <= gamma_max, multi-waypoint chains, and
// 3D spherical obstacle bypass.
// Pure ASCII only.

(function (global) {
  'use strict';

  var DEG = Math.PI / 180.0;
  var RAD = 180.0 / Math.PI;
  var EPS = 1e-12;

  function vadd(a, b) { return [a[0] + b[0], a[1] + b[1], a[2] + b[2]]; }
  function vsub(a, b) { return [a[0] - b[0], a[1] - b[1], a[2] - b[2]]; }
  function vmul(a, s) { return [a[0] * s, a[1] * s, a[2] * s]; }
  function vdot(a, b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
  function vcross(a, b) {
    return [
      a[1] * b[2] - a[2] * b[1],
      a[2] * b[0] - a[0] * b[2],
      a[0] * b[1] - a[1] * b[0]
    ];
  }
  function vnorm(a) { return Math.sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]); }
  function vunit(a) {
    var n = vnorm(a);
    if (n < EPS) return [1.0, 0.0, 0.0];
    return [a[0] / n, a[1] / n, a[2] / n];
  }
  function clamp(v, lo, hi) { return v < lo ? lo : (v > hi ? hi : v); }

  function dirFromAngles(yawDeg, pitchDeg) {
    var y = yawDeg * DEG;
    var p = pitchDeg * DEG;
    var cp = Math.cos(p);
    return [cp * Math.cos(y), cp * Math.sin(y), Math.sin(p)];
  }

  function anglesFromDir(t) {
    var u = vunit(t);
    var pitch = Math.asin(clamp(u[2], -1.0, 1.0)) * RAD;
    var yaw = Math.atan2(u[1], u[0]) * RAD;
    return { yaw: yaw, pitch: pitch };
  }

  function tangentFrame(t) {
    var h = Math.hypot(t[0], t[1]);
    var uLat;
    if (h > 1e-6) {
      uLat = [-t[1] / h, t[0] / h, 0.0];
    } else {
      uLat = [0.0, 1.0, 0.0];
    }
    var uUp = vcross(t, uLat);
    return { lat: uLat, up: uUp };
  }

  // Quaternion Hopf map Q * i * Q^* = d (Alves Neto et al., 2015, Eqs. 13-15)
  function qMul(a, b) {
    return [
      a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
      a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
      a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
      a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0]
    ];
  }
  function qConj(a) { return [a[0], -a[1], -a[2], -a[3]]; }
  function qHopf(a, b) {
    var r = qMul(qMul(a, [0.0, 1.0, 0.0, 0.0]), qConj(b));
    return [r[1], r[2], r[3]];
  }
  function solveQuaternionHopf(d, phi) {
    var nd = vnorm(d);
    if (nd < EPS) return [0.0, 0.0, 0.0, 0.0];
    var lam = d[0] / nd;
    var mu = d[1] / nd;
    var nu = d[2] / nd;
    var c = Math.cos(phi);
    var s = Math.sin(phi);
    if (1.0 + lam < 1e-10) {
      var rt = Math.sqrt(nd);
      return [0.0, 0.0, rt * c, rt * s];
    }
    var fac = Math.sqrt(0.5 * nd * (1.0 + lam));
    var inv = 1.0 / (1.0 + lam);
    return [
      -fac * s,
      fac * c,
      fac * (mu * c + nu * s) * inv,
      fac * (nu * c - mu * s) * inv
    ];
  }

  // Exact closed-form 8x8 Hermite monomial matrix M_7 mapping
  // (p0, p1, r0', r1', r0'', r1'', r0''', r1''') to monomial coefficients c[0..7]
  // and equivalent 7th-order Bezier control points b[0..7].
  function hermite7Coeffs(p0, p1, r0p, r1p, r0pp, r1pp, r0ppp, r1ppp) {
    var c0 = [p0[0], p0[1], p0[2]];
    var c1 = [r0p[0], r0p[1], r0p[2]];
    var c2 = [0.5 * r0pp[0], 0.5 * r0pp[1], 0.5 * r0pp[2]];
    var c3 = [r0ppp[0] / 6.0, r0ppp[1] / 6.0, r0ppp[2] / 6.0];
    var c4 = [0.0, 0.0, 0.0];
    var c5 = [0.0, 0.0, 0.0];
    var c6 = [0.0, 0.0, 0.0];
    var c7 = [0.0, 0.0, 0.0];

    var i;
    for (i = 0; i < 3; i++) {
      var dp = p1[i] - p0[i];
      var a0 = r0p[i], a1 = r1p[i];
      var b0 = r0pp[i], b1 = r1pp[i];
      var j0 = r0ppp[i], j1 = r1ppp[i];
      c4[i] = 35.0 * dp - 20.0 * a0 - 15.0 * a1 - 5.0 * b0 + 2.5 * b1 - (2.0 / 3.0) * j0 - (1.0 / 6.0) * j1;
      c5[i] = -84.0 * dp + 45.0 * a0 + 39.0 * a1 + 10.0 * b0 - 7.0 * b1 + j0 + 0.5 * j1;
      c6[i] = 70.0 * dp - 36.0 * a0 - 34.0 * a1 - 7.5 * b0 + 6.5 * b1 - (2.0 / 3.0) * j0 - 0.5 * j1;
      c7[i] = -20.0 * dp + 10.0 * a0 + 10.0 * a1 + 2.0 * b0 - 2.0 * b1 + (1.0 / 6.0) * j0 + (1.0 / 6.0) * j1;
    }

    // Equivalent 7th-order Bezier control points (Alves Neto et al., 2015, Eq. 4)
    var bez = [
      [p0[0], p0[1], p0[2]],
      [p0[0] + r0p[0] / 7.0, p0[1] + r0p[1] / 7.0, p0[2] + r0p[2] / 7.0],
      [
        p0[0] + (2.0 / 7.0) * r0p[0] + r0pp[0] / 42.0,
        p0[1] + (2.0 / 7.0) * r0p[1] + r0pp[1] / 42.0,
        p0[2] + (2.0 / 7.0) * r0p[2] + r0pp[2] / 42.0
      ],
      [
        p0[0] + (3.0 / 7.0) * r0p[0] + r0pp[0] / 14.0 + r0ppp[0] / 210.0,
        p0[1] + (3.0 / 7.0) * r0p[1] + r0pp[1] / 14.0 + r0ppp[1] / 210.0,
        p0[2] + (3.0 / 7.0) * r0p[2] + r0pp[2] / 14.0 + r0ppp[2] / 210.0
      ],
      [
        p1[0] - (3.0 / 7.0) * r1p[0] + r1pp[0] / 14.0 - r1ppp[0] / 210.0,
        p1[1] - (3.0 / 7.0) * r1p[1] + r1pp[1] / 14.0 - r1ppp[1] / 210.0,
        p1[2] - (3.0 / 7.0) * r1p[2] + r1pp[2] / 14.0 - r1ppp[2] / 210.0
      ],
      [
        p1[0] - (2.0 / 7.0) * r1p[0] + r1pp[0] / 42.0,
        p1[1] - (2.0 / 7.0) * r1p[1] + r1pp[1] / 42.0,
        p1[2] - (2.0 / 7.0) * r1p[2] + r1pp[2] / 42.0
      ],
      [p1[0] - r1p[0] / 7.0, p1[1] - r1p[1] / 7.0, p1[2] - r1p[2] / 7.0],
      [p1[0], p1[1], p1[2]]
    ];

    return {
      c: [c0, c1, c2, c3, c4, c5, c6, c7],
      bez: bez
    };
  }

  // Construct a G3-parameterized 7th-order segment from geometric boundary data
  // (p, t, k, j) and 6 scalar shaping parameters eta = [e1, e2, e3, e4, e5, e6].
  // Here k is the curvature vector (k . t = 0) and j is the geometric jerk
  // vector dk/ds_perp = kdot*N + kappa*tau*B (j . t = 0).
  function buildG3Segment(p0, t0, k0, j0, p1, t1, k1, j1, eta) {
    var e1 = eta[0], e2 = eta[1];
    var e3 = eta[2], e4 = eta[3];
    var e5 = eta[4], e6 = eta[5];
    var e1sq = e1 * e1;
    var e2sq = e2 * e2;
    var e1cu = e1sq * e1;
    var e2cu = e2sq * e2;
    var k0sq = vdot(k0, k0);
    var k1sq = vdot(k1, k1);

    var r0p = vmul(t0, e1);
    var r1p = vmul(t1, e2);
    var r0pp = [
      e3 * t0[0] + e1sq * k0[0],
      e3 * t0[1] + e1sq * k0[1],
      e3 * t0[2] + e1sq * k0[2]
    ];
    var r1pp = [
      e4 * t1[0] + e2sq * k1[0],
      e4 * t1[1] + e2sq * k1[1],
      e4 * t1[2] + e2sq * k1[2]
    ];
    var t0c = e5 - e1cu * k0sq;
    var t1c = e6 - e2cu * k1sq;
    var k0c = 3.0 * e1 * e3;
    var k1c = 3.0 * e2 * e4;
    var r0ppp = [
      t0c * t0[0] + k0c * k0[0] + e1cu * j0[0],
      t0c * t0[1] + k0c * k0[1] + e1cu * j0[1],
      t0c * t0[2] + k0c * k0[2] + e1cu * j0[2]
    ];
    var r1ppp = [
      t1c * t1[0] + k1c * k1[0] + e2cu * j1[0],
      t1c * t1[1] + k1c * k1[1] + e2cu * j1[1],
      t1c * t1[2] + k1c * k1[2] + e2cu * j1[2]
    ];
    return hermite7Coeffs(p0, p1, r0p, r1p, r0pp, r1pp, r0ppp, r1ppp);
  }

  // Evaluate position, derivatives, tangent, curvature, pitch, torsion, dk/ds
  function evalPoly7(seg, u) {
    var c = seg.c;
    var c0 = c[0], c1 = c[1], c2 = c[2], c3 = c[3];
    var c4 = c[4], c5 = c[5], c6 = c[6], c7 = c[7];
    var u2 = u * u;
    var u3 = u2 * u;
    var u4 = u3 * u;
    var u5 = u4 * u;
    var u6 = u5 * u;
    var u7 = u6 * u;

    var px = c0[0] + c1[0] * u + c2[0] * u2 + c3[0] * u3 + c4[0] * u4 + c5[0] * u5 + c6[0] * u6 + c7[0] * u7;
    var py = c0[1] + c1[1] * u + c2[1] * u2 + c3[1] * u3 + c4[1] * u4 + c5[1] * u5 + c6[1] * u6 + c7[1] * u7;
    var pz = c0[2] + c1[2] * u + c2[2] * u2 + c3[2] * u3 + c4[2] * u4 + c5[2] * u5 + c6[2] * u6 + c7[2] * u7;

    var dx = c1[0] + 2 * c2[0] * u + 3 * c3[0] * u2 + 4 * c4[0] * u3 + 5 * c5[0] * u4 + 6 * c6[0] * u5 + 7 * c7[0] * u6;
    var dy = c1[1] + 2 * c2[1] * u + 3 * c3[1] * u2 + 4 * c4[1] * u3 + 5 * c5[1] * u4 + 6 * c6[1] * u5 + 7 * c7[1] * u6;
    var dz = c1[2] + 2 * c2[2] * u + 3 * c3[2] * u2 + 4 * c4[2] * u3 + 5 * c5[2] * u4 + 6 * c6[2] * u5 + 7 * c7[2] * u6;

    var ddx = 2 * c2[0] + 6 * c3[0] * u + 12 * c4[0] * u2 + 20 * c5[0] * u3 + 30 * c6[0] * u4 + 42 * c7[0] * u5;
    var ddy = 2 * c2[1] + 6 * c3[1] * u + 12 * c4[1] * u2 + 20 * c5[1] * u3 + 30 * c6[1] * u4 + 42 * c7[1] * u5;
    var ddz = 2 * c2[2] + 6 * c3[2] * u + 12 * c4[2] * u2 + 20 * c5[2] * u3 + 30 * c6[2] * u4 + 42 * c7[2] * u5;

    var dddx = 6 * c3[0] + 24 * c4[0] * u + 60 * c5[0] * u2 + 120 * c6[0] * u3 + 210 * c7[0] * u4;
    var dddy = 6 * c3[1] + 24 * c4[1] * u + 60 * c5[1] * u2 + 120 * c6[1] * u3 + 210 * c7[1] * u4;
    var dddz = 6 * c3[2] + 24 * c4[2] * u + 60 * c5[2] * u2 + 120 * c6[2] * u3 + 210 * c7[2] * u4;

    var sp2 = dx * dx + dy * dy + dz * dz;
    var sp = Math.sqrt(sp2);
    if (sp < 1e-9) {
      return {
        p: [px, py, pz],
        t: [1.0, 0.0, 0.0],
        kvec: [0.0, 0.0, 0.0],
        sp: 0.0,
        kappa: 1e6,
        pitch: 0.0,
        torsion: 0.0,
        dkds: 0.0
      };
    }

    var invSp = 1.0 / sp;
    var tx = dx * invSp, ty = dy * invSp, tz = dz * invSp;

    var cx = dy * ddz - dz * ddy;
    var cy = dz * ddx - dx * ddz;
    var cz = dx * ddy - dy * ddx;
    var cr2 = cx * cx + cy * cy + cz * cz;
    var crn = Math.sqrt(cr2);
    var sp3 = sp2 * sp;
    var kappa = crn / sp3;
    var pitch = Math.asin(clamp(tz, -1.0, 1.0));

    // Curvature vector k = (ddp - (ddp . t) t) / sp^2 = (dp x ddp) x dp / sp^4
    var dotDT = ddx * tx + ddy * ty + ddz * tz;
    var invSp2 = invSp * invSp;
    var kvec = [
      (ddx - dotDT * tx) * invSp2,
      (ddy - dotDT * ty) * invSp2,
      (ddz - dotDT * tz) * invSp2
    ];

    var torsion = 0.0;
    var dkds = 0.0;
    if (crn > 1e-8 * sp3) {
      torsion = (cx * dddx + cy * dddy + cz * dddz) / cr2;
      var cpx = dy * dddz - dz * dddy;
      var cpy = dz * dddx - dx * dddz;
      var cpz = dx * dddy - dy * dddx;
      var dcrn = (cx * cpx + cy * cpy + cz * cpz) / crn;
      var dpDotDdp = dx * ddx + dy * ddy + dz * ddz;
      var dkdu = dcrn / sp3 - 3.0 * crn * dpDotDdp / (sp3 * sp2);
      dkds = dkdu * invSp;
    }

    return {
      p: [px, py, pz],
      t: [tx, ty, tz],
      kvec: kvec,
      sp: sp,
      kappa: kappa,
      pitch: pitch,
      torsion: torsion,
      dkds: dkds
    };
  }

  // Fast segment evaluation during optimization (skips torsion/dkds)
  function evalSegFast(seg, kLim, gMin, gMax, n, obs) {
    var c = seg.c;
    var c0 = c[0], c1 = c[1], c2 = c[2], c3 = c[3];
    var c4 = c[4], c5 = c[5], c6 = c[6], c7 = c[7];
    var du = 1.0 / n;
    var L = 0.0;
    var bend = 0.0;
    var maxK = 0.0;
    var minG = 1e9;
    var maxG = -1e9;
    var minSp = 1e9;
    var minClear = 1e9;
    var oc = obs ? obs.center : null;
    var orad = obs ? obs.radius : 0.0;

    var i;
    for (i = 0; i <= n; i++) {
      var u = i * du;
      var u2 = u * u;
      var u3 = u2 * u;
      var u4 = u3 * u;
      var u5 = u4 * u;
      var u6 = u5 * u;

      var dx = c1[0] + 2 * c2[0] * u + 3 * c3[0] * u2 + 4 * c4[0] * u3 + 5 * c5[0] * u4 + 6 * c6[0] * u5 + 7 * c7[0] * u6;
      var dy = c1[1] + 2 * c2[1] * u + 3 * c3[1] * u2 + 4 * c4[1] * u3 + 5 * c5[1] * u4 + 6 * c6[1] * u5 + 7 * c7[1] * u6;
      var dz = c1[2] + 2 * c2[2] * u + 3 * c3[2] * u2 + 4 * c4[2] * u3 + 5 * c5[2] * u4 + 6 * c6[2] * u5 + 7 * c7[2] * u6;

      var ddx = 2 * c2[0] + 6 * c3[0] * u + 12 * c4[0] * u2 + 20 * c5[0] * u3 + 30 * c6[0] * u4 + 42 * c7[0] * u5;
      var ddy = 2 * c2[1] + 6 * c3[1] * u + 12 * c4[1] * u2 + 20 * c5[1] * u3 + 30 * c6[1] * u4 + 42 * c7[1] * u5;
      var ddz = 2 * c2[2] + 6 * c3[2] * u + 12 * c4[2] * u2 + 20 * c5[2] * u3 + 30 * c6[2] * u4 + 42 * c7[2] * u5;

      var sp2 = dx * dx + dy * dy + dz * dz;
      var sp = Math.sqrt(sp2);
      if (sp < minSp) minSp = sp;
      if (sp < 1e-7) {
        return {
          L: 1e6, bend: 1e6, maxK: 1e6, minG: -1.5, maxG: 1.5,
          minSp: 0.0, minClear: -10.0, kViol: 1e6, gViol: 1.5, spViol: 1.0, obsViol: obs ? 10.0 : 0.0
        };
      }

      var cx = dy * ddz - dz * ddy;
      var cy = dz * ddx - dx * ddz;
      var cz = dx * ddy - dy * ddx;
      var k = Math.sqrt(cx * cx + cy * cy + cz * cz) / (sp2 * sp);
      var g = Math.asin(clamp(dz / sp, -1.0, 1.0));

      if (k > maxK) maxK = k;
      if (g > maxG) maxG = g;
      if (g < minG) minG = g;

      var w = (i === 0 || i === n) ? 0.5 : 1.0;
      L += w * sp * du;
      bend += w * k * k * sp * du;

      if (oc) {
        var u7 = u6 * u;
        var px = c0[0] + c1[0] * u + c2[0] * u2 + c3[0] * u3 + c4[0] * u4 + c5[0] * u5 + c6[0] * u6 + c7[0] * u7;
        var py = c0[1] + c1[1] * u + c2[1] * u2 + c3[1] * u3 + c4[1] * u4 + c5[1] * u5 + c6[1] * u6 + c7[1] * u7;
        var pz = c0[2] + c1[2] * u + c2[2] * u2 + c3[2] * u3 + c4[2] * u4 + c5[2] * u5 + c6[2] * u6 + c7[2] * u7;
        var ox = px - oc[0], oy = py - oc[1], oz = pz - oc[2];
        var clr = Math.sqrt(ox * ox + oy * oy + oz * oz) - orad;
        if (clr < minClear) minClear = clr;
      }
    }

    var kViol = maxK > kLim ? maxK - kLim : 0.0;
    var gViolHi = maxG > gMax ? maxG - gMax : 0.0;
    var gViolLo = minG < gMin ? gMin - minG : 0.0;
    var gViol = gViolHi > gViolLo ? gViolHi : gViolLo;
    var spViol = minSp < 0.15 ? 0.15 - minSp : 0.0;
    var obsViol = oc && minClear < 0.22 ? 0.22 - minClear : 0.0;

    return {
      L: L,
      bend: bend,
      maxK: maxK,
      minG: minG,
      maxG: maxG,
      minSp: minSp,
      minClear: minClear,
      kViol: kViol,
      gViol: gViol,
      spViol: spViol,
      obsViol: obsViol
    };
  }

  // Hooke-Jeeves coordinate pattern search with extrapolation move
  function hookeJeeves(fn, x0, steps, maxIters) {
    var dim = x0.length;
    var x = x0.slice();
    var st = steps.slice();
    var best = fn(x);
    var cand = x.slice();
    var it, i;

    for (it = 0; it < maxIters; it++) {
      var prevX = x.slice();
      var improved = false;
      for (i = 0; i < dim; i++) {
        var orig = x[i];
        x[i] = orig + st[i];
        var vp = fn(x);
        if (vp < best) {
          best = vp;
          improved = true;
          continue;
        }
        x[i] = orig - st[i];
        var vm = fn(x);
        if (vm < best) {
          best = vm;
          improved = true;
          continue;
        }
        x[i] = orig;
      }
      if (improved) {
        // Pattern extrapolation move
        for (i = 0; i < dim; i++) cand[i] = x[i] + 0.75 * (x[i] - prevX[i]);
        var ve = fn(cand);
        if (ve < best) {
          best = ve;
          for (i = 0; i < dim; i++) x[i] = cand[i];
        }
      } else {
        var maxS = 0.0;
        for (i = 0; i < dim; i++) {
          st[i] *= 0.5;
          if (st[i] > maxS) maxS = st[i];
        }
        if (maxS < 2e-4) break;
      }
    }
    return { x: x, cost: best };
  }

  // Nelder-Mead simplex optimizer for coupled (eta1..eta6, j0, j1) shaping variables
  function nelderMead(fn, x0, steps, maxIters) {
    var dim = x0.length;
    var simp = [{ x: x0.slice(), v: fn(x0) }];
    var i, d, it;
    for (d = 0; d < dim; d++) {
      var xi = x0.slice();
      xi[d] += steps[d];
      simp.push({ x: xi, v: fn(xi) });
    }
    var cen = new Array(dim);
    var xr = new Array(dim);
    var xe = new Array(dim);
    var xc = new Array(dim);
    for (it = 0; it < maxIters; it++) {
      simp.sort(function (a, b) { return a.v - b.v; });
      if (simp[dim].v - simp[0].v < 1e-4 && it > 25) break;
      for (d = 0; d < dim; d++) cen[d] = 0.0;
      for (i = 0; i < dim; i++) {
        for (d = 0; d < dim; d++) cen[d] += simp[i].x[d];
      }
      var invD = 1.0 / dim;
      for (d = 0; d < dim; d++) cen[d] *= invD;
      var worst = simp[dim];
      for (d = 0; d < dim; d++) xr[d] = cen[d] + (cen[d] - worst.x[d]);
      var vr = fn(xr);
      if (vr < simp[dim - 1].v && vr >= simp[0].v) {
        simp[dim] = { x: xr.slice(), v: vr };
        continue;
      }
      if (vr < simp[0].v) {
        for (d = 0; d < dim; d++) xe[d] = cen[d] + 2.0 * (xr[d] - cen[d]);
        var ve = fn(xe);
        simp[dim] = ve < vr ? { x: xe.slice(), v: ve } : { x: xr.slice(), v: vr };
        continue;
      }
      for (d = 0; d < dim; d++) xc[d] = cen[d] + 0.5 * (worst.x[d] - cen[d]);
      var vc = fn(xc);
      if (vc < worst.v) {
        simp[dim] = { x: xc.slice(), v: vc };
        continue;
      }
      var bestX = simp[0].x;
      for (i = 1; i <= dim; i++) {
        var xs = new Array(dim);
        for (d = 0; d < dim; d++) xs[d] = bestX[d] + 0.5 * (simp[i].x[d] - bestX[d]);
        simp[i] = { x: xs, v: fn(xs) };
      }
    }
    simp.sort(function (a, b) { return a.v - b.v; });
    return { x: simp[0].x, cost: simp[0].v };
  }

  // Optimize shaping parameters eta = (eta1..eta6) + optional boundary jerk
  // (keeping k0, k1 exact, so kappa(0)=||k0|| and kappa(1)=||k1|| identically)
  function optimizeG3Segment(p0, t0, k0, j0In, p1, t1, k1, j1In, opts) {
    var Rmin = opts.Rmin;
    var kmax = 1.0 / Rmin;
    var gmax = opts.gmaxDeg * DEG;
    var gmin = -gmax;
    var kTarget = kmax * 0.992;
    var gTarget = gmax - 0.08 * DEG;
    var freeJ0 = !!opts.freeJ0;
    var freeJ1 = !!opts.freeJ1;
    var obs = opts.obs || null;
    var fast = !!opts.fast;

    var dist = Math.max(0.5, vnorm(vsub(p1, p0)));
    var f0 = tangentFrame(t0);
    var f1 = tangentFrame(t1);
    var nEval = fast ? 36 : 56;

    function buildFromVec(x) {
      var j0 = j0In;
      var j1 = j1In;
      var idx = 6;
      if (freeJ0) {
        j0 = [
          j0In[0] + x[idx] * f0.lat[0] + x[idx + 1] * f0.up[0],
          j0In[1] + x[idx] * f0.lat[1] + x[idx + 1] * f0.up[1],
          j0In[2] + x[idx] * f0.lat[2] + x[idx + 1] * f0.up[2]
        ];
        idx += 2;
      }
      if (freeJ1) {
        j1 = [
          j1In[0] + x[idx] * f1.lat[0] + x[idx + 1] * f1.up[0],
          j1In[1] + x[idx] * f1.lat[1] + x[idx + 1] * f1.up[1],
          j1In[2] + x[idx] * f1.lat[2] + x[idx + 1] * f1.up[2]
        ];
      }
      return {
        seg: buildG3Segment(p0, t0, k0, j0, p1, t1, k1, j1, x),
        j0: j0,
        j1: j1
      };
    }

    var eMin = 0.20 * dist;
    var eMax = 8.0 * dist;
    function costFn(x) {
      if (x[0] < eMin || x[1] < eMin || x[0] > eMax || x[1] > eMax) return 1e12;
      var built = buildFromVec(x);
      var m = evalSegFast(built.seg, kTarget, -gTarget, gTarget, nEval, obs);
      var pen = 45000.0 * (m.kViol * m.kViol + 1.5 * m.kViol) +
                80000.0 * (m.gViol * m.gViol + 2.0 * m.gViol) +
                80000.0 * (m.spViol * m.spViol + m.spViol) +
                45000.0 * (m.obsViol * m.obsViol + 1.5 * m.obsViol);
      var reg = 0.0;
      for (var i = 6; i < x.length; i++) reg += x[i] * x[i];
      return m.L + 0.002 * m.bend + 0.0005 * reg + pen;
    }

    var extra = (freeJ0 ? 2 : 0) + (freeJ1 ? 2 : 0);
    var startList = [];
    var scales = fast ? [1.15, 2.0] : [1.15, 2.0, 2.8];
    var si, j;
    for (si = 0; si < scales.length; si++) {
      var s = scales[si];
      var x0 = [s * dist, s * dist, 0.0, 0.0, 0.0, 0.0];
      for (j = 0; j < extra; j++) x0.push(0.0);
      startList.push(x0);
    }

    // Add best lateral-jerk seed for sharp yaw turns / heading reversals
    if (freeJ0 && freeJ1 && !fast) {
      var dotT = vdot(t0, t1);
      if (dotT < 0.0) {
        var latSeed = 0.25 * kmax;
        var latP = [1.85 * dist, 1.85 * dist, 0.0, 0.0, 0.0, 0.0, latSeed, 0.0, -latSeed, 0.0];
        var latM = [1.85 * dist, 1.85 * dist, 0.0, 0.0, 0.0, 0.0, -latSeed, 0.0, latSeed, 0.0];
        startList.push(costFn(latP) <= costFn(latM) ? latP : latM);
      }
    }

    var stepsNM = [0.35 * dist, 0.35 * dist, 0.65 * dist, 0.65 * dist, 1.10 * dist, 1.10 * dist];
    for (j = 0; j < extra; j++) stepsNM.push(0.22 * kmax);

    var nStarts = fast ? 1 : startList.length;
    if (fast) {
      startList.sort(function (a, b) { return costFn(a) - costFn(b); });
    }
    var bestRes = null;
    var bestExact = null;
    var bestFeas = false;

    for (var ns = 0; ns < nStarts; ns++) {
      var nmRes = nelderMead(costFn, startList[ns], stepsNM, fast ? 95 : 220);
      var stepsHJ = [0.16 * dist, 0.16 * dist, 0.30 * dist, 0.30 * dist, 0.50 * dist, 0.50 * dist];
      for (j = 0; j < extra; j++) stepsHJ.push(0.10 * kmax);
      var res = hookeJeeves(costFn, nmRes.x, stepsHJ, fast ? 24 : 48);
      var built = buildFromVec(res.x);
      var exact = evalSegFast(built.seg, kmax, gmin, gmax, fast ? 72 : 160, obs);
      var feas = (exact.maxK <= kmax && exact.maxG <= gmax && exact.minG >= gmin && exact.minSp >= 0.08 && (!obs || exact.minClear >= 0.01));
      var take = false;
      if (!bestRes) take = true;
      else if (feas !== bestFeas) take = feas;
      else if (feas) take = exact.L < bestExact.L;
      else take = res.cost < bestRes.cost;
      if (take) {
        bestRes = { res: res, built: built };
        bestExact = exact;
        bestFeas = feas;
      }
    }

    return {
      seg: bestRes.built.seg,
      eta: bestRes.res.x.slice(0, 6),
      j0: bestRes.built.j0,
      j1: bestRes.built.j1,
      k0: k0.slice(),
      k1: k1.slice(),
      p0: p0.slice(),
      p1: p1.slice(),
      t0: t0.slice(),
      t1: t1.slice(),
      metrics: bestExact
    };
  }

  function isChainFeasible(segs, kmax, gmaxDeg, obs) {
    var kTol = 6e-4;
    var gTol = 0.08 * DEG;
    for (var i = 0; i < segs.length; i++) {
      var m = segs[i].metrics;
      if (m.maxK > kmax + kTol) return false;
      if (m.maxG > gmaxDeg * DEG + gTol || m.minG < -gmaxDeg * DEG - gTol) return false;
      if (m.minSp < 0.08) return false;
      if (obs && m.minClear < 0.02) return false;
    }
    return true;
  }

  function chainScore(segs, kmax, gmaxDeg, obs) {
    var L = 0.0;
    var viol = 0.0;
    var gmax = gmaxDeg * DEG;
    var kTol = 6e-4;
    var gTol = 0.08 * DEG;
    for (var i = 0; i < segs.length; i++) {
      var m = segs[i].metrics;
      L += m.L;
      if (m.maxK > kmax + kTol) viol += 120.0 * (m.maxK - kmax);
      if (m.maxG > gmax + gTol) viol += 250.0 * (m.maxG - gmax);
      if (m.minG < -gmax - gTol) viol += 250.0 * (-gmax - m.minG);
      if (m.minSp < 0.08) viol += 600.0 * (0.08 - m.minSp);
      if (obs && m.minClear < 0.05) viol += 180.0 * (0.05 - m.minClear);
    }
    return { L: L, viol: viol, feasible: viol === 0.0 };
  }

  function isBetterScore(a, b) {
    if (a.feasible !== b.feasible) return a.feasible;
    if (!a.feasible) {
      if (Math.abs(a.viol - b.viol) > 1e-6) return a.viol < b.viol;
    }
    return a.L < b.L;
  }

  function wrap2Pi(a) {
    var twopi = 2.0 * Math.PI;
    var r = a % twopi;
    return r < 0.0 ? r + twopi : r;
  }

  // Construct an exact G3-continuous 7th-order chain following a smooth
  // constant-radius horizontal LSL/RSR path of radius Rc >= 1.65*Rmin,
  // adding a smooth climbing helical orbit when |dz| / tan(gmax) demands
  // additional horizontal distance.
  function buildHelicalG3Fallback(p0, t0, k0, j0, p1, t1, k1, j1, opts) {
    var Rmin = opts.Rmin;
    var kmax = 1.0 / Rmin;
    var gmaxDeg = opts.gmaxDeg;
    var gmax = gmaxDeg * DEG;
    var obs = opts.obs || null;
    var freeJ0 = opts.freeJ0 !== false;
    var freeJ1 = opts.freeJ1 !== false;

    var yaw0 = Math.atan2(t0[1], t0[0]);
    var yaw1 = Math.atan2(t1[1], t1[0]);
    var dz = p1[2] - p0[2];
    var tanLim = Math.tan(Math.max(4.0, gmaxDeg * 0.80) * DEG);
    var reqH = Math.abs(dz) / Math.max(0.05, tanLim);

    var RcList = [1.28 * Rmin, 1.62 * Rmin];
    var bestChain = null;
    var bestScore = null;

    var side, addLoop, rci;
    for (rci = 0; rci < RcList.length; rci++) {
      var Rc = RcList[rci];
      for (side = 1.0; side >= -1.0; side -= 2.0) {
      // Circle centers for LSL (side=+1) or RSR (side=-1)
      var c0x = p0[0] - side * Rc * Math.sin(yaw0);
      var c0y = p0[1] + side * Rc * Math.cos(yaw0);
      var c1x = p1[0] - side * Rc * Math.sin(yaw1);
      var c1y = p1[1] + side * Rc * Math.cos(yaw1);
      var vx = c1x - c0x;
      var vy = c1y - c0y;
      var dStr = Math.hypot(vx, vy);
      var psiMid = dStr > 1e-5 ? Math.atan2(vy, vx) : yaw0;

      var dth1 = side > 0 ? wrap2Pi(psiMid - yaw0) : wrap2Pi(yaw0 - psiMid);
      var dth2 = side > 0 ? wrap2Pi(yaw1 - psiMid) : wrap2Pi(psiMid - yaw1);
      var baseLen = Rc * (dth1 + dth2) + dStr;

      // Decide whether a 360-deg climbing orbit is needed for pitch bound
      var loops = [];
      if (baseLen >= reqH * 0.98) loops.push(0);
      var extraLoops = Math.max(1, Math.ceil(Math.max(0.0, reqH - baseLen) / (2.0 * Math.PI * Rc)));
      if (extraLoops <= 4 && (baseLen < reqH * 1.25 || loops.length === 0)) {
        loops.push(extraLoops);
      }
      if (loops.length === 1 && loops[0] === 0) loops.push(1);

      for (var li = 0; li < loops.length; li++) {
        addLoop = loops[li];
        var totalArc1 = dth1 + addLoop * 2.0 * Math.PI;
        var totalH = Rc * (totalArc1 + dth2) + dStr;
        var gClimb = clamp(Math.atan2(dz, Math.max(1.0, totalH)), -0.82 * gmax, 0.82 * gmax);
        var cg = Math.cos(gClimb);
        var sg = Math.sin(gClimb);
        var kHoriz = Math.min(0.62 * kmax, (cg * cg) / Rc);

        // Build ordered G3 waypoint nodes along: start arc -> straight -> end arc
        // Subdivide any circular arc > 105 deg so every 7th-order segment stays well below kmax
        var nodes = [{ p: p0.slice(), t: t0.slice(), k: k0.slice(), j: j0.slice() }];
        var sAccum = 0.0;

        function pushArcNodes(cx, cy, psiStart, sweepAbs, includeEnd) {
          if (sweepAbs < 0.06) return;
          var nSub = Math.max(1, Math.ceil(sweepAbs / (1.55))); // <= 89 deg per segment
          var stepA = sweepAbs / nSub;
          var endIdx = includeEnd ? nSub : nSub - 1;
          for (var m = 1; m <= endIdx; m++) {
            var a = stepA * m;
            sAccum += Rc * stepA;
            var psi = psiStart + side * a;
            var px = cx + side * Rc * Math.sin(psi);
            var py = cy - side * Rc * Math.cos(psi);
            var pz = p0[2] + (sAccum / Math.max(1e-6, totalH)) * dz;
            var tx = cg * Math.cos(psi);
            var ty = cg * Math.sin(psi);
            var tz = sg;
            // Inward normal of circle at angle psi
            var nx = -side * Math.sin(psi);
            var ny = side * Math.cos(psi);
            var kvec = [kHoriz * nx, kHoriz * ny, 0.0];
            // At transition onto straight line (m === nSub && includeEnd), smoothly set k = 0
            if (includeEnd && m === nSub) kvec = [0.0, 0.0, 0.0];
            nodes.push({
              p: [px, py, pz],
              t: [tx, ty, tz],
              k: kvec,
              j: [0.0, 0.0, 0.0]
            });
          }
        }

        // First arc (plus any climbing helix loops)
        pushArcNodes(c0x, c0y, yaw0, totalArc1, true);

        // Straight tangent leg (only add end node if dStr > 0.4 and dth2 > 0.06)
        if (dStr > 0.4 && dth2 > 0.06) {
          sAccum += dStr;
          var q2x = c1x + side * Rc * Math.sin(psiMid);
          var q2y = c1y - side * Rc * Math.cos(psiMid);
          var q2z = p0[2] + (sAccum / Math.max(1e-6, totalH)) * dz;
          nodes.push({
            p: [q2x, q2y, q2z],
            t: [cg * Math.cos(psiMid), cg * Math.sin(psiMid), sg],
            k: [0.0, 0.0, 0.0],
            j: [0.0, 0.0, 0.0]
          });
        } else {
          sAccum += dStr;
        }

        // Second arc intermediate subdivisions (excluding final p1)
        pushArcNodes(c1x, c1y, psiMid, dth2, false);

        // Final goal node
        nodes.push({ p: p1.slice(), t: t1.slice(), k: k1.slice(), j: j1.slice() });

        // Optimize each segment in the G3 chain with exact shared (p, t, k, j)
        var segs = [];
        var wpsOut = [];
        for (var ni = 0; ni < nodes.length - 1; ni++) {
          var aNode = nodes[ni];
          var bNode = nodes[ni + 1];
          if (ni > 0) wpsOut.push(aNode);
          var segRes = optimizeG3Segment(
            aNode.p, aNode.t, aNode.k, aNode.j,
            bNode.p, bNode.t, bNode.k, bNode.j,
            {
              Rmin: Rmin,
              gmaxDeg: gmaxDeg,
              freeJ0: (ni === 0) ? freeJ0 : false,
              freeJ1: (ni === nodes.length - 2) ? freeJ1 : false,
              obs: obs,
              fast: true
            }
          );
          segs.push(segRes);
        }

        var sc = chainScore(segs, kmax, gmaxDeg, obs);
        if (!bestScore || isBetterScore(sc, bestScore)) {
          bestScore = sc;
          bestChain = {
            segments: segs,
            waypoints: wpsOut,
            mode: addLoop > 0 ? 'helical_g3' : 'three_segment_g3',
            score: sc
          };
        }
        if (sc.feasible) break;
      }
      if (bestScore && bestScore.feasible) break;
    }
    if (bestScore && bestScore.feasible) break;
    }

    return bestChain;
  }

  // Solve between two poses (p0, t0, k0, j0) -> (p1, t1, k1, j1), lifting to a
  // 2-segment or helical G3 chain when obstacle or curvature/pitch bounds require it.
  function solvePairG3(p0, t0, k0, j0, p1, t1, k1, j1, opts) {
    var Rmin = opts.Rmin;
    var kmax = 1.0 / Rmin;
    var gmaxDeg = opts.gmaxDeg;
    var gmax = gmaxDeg * DEG;
    var obs = opts.obs || null;
    var fast = !!opts.fast;
    var freeJ0 = opts.freeJ0 !== false;
    var freeJ1 = opts.freeJ1 !== false;

    // 1. Try direct single 7th-order G3 segment first
    var direct = optimizeG3Segment(p0, t0, k0, j0, p1, t1, k1, j1, {
      Rmin: Rmin, gmaxDeg: gmaxDeg, freeJ0: freeJ0, freeJ1: freeJ1, obs: obs, fast: fast
    });
    if (isChainFeasible([direct], kmax, gmaxDeg, obs)) {
      return { segments: [direct], waypoints: [], mode: 'single' };
    }

    var best = {
      segments: [direct],
      waypoints: [],
      mode: 'single',
      score: chainScore([direct], kmax, gmaxDeg, obs)
    };

    var chord = vsub(p1, p0);
    var dxy = Math.hypot(chord[0], chord[1]);
    var dz = chord[2];
    var chordDirH = dxy > 1e-5 ? [chord[0] / dxy, chord[1] / dxy, 0.0] : [t0[0], t0[1], 0.0];
    chordDirH = vunit([chordDirH[0], chordDirH[1], 0.0]);
    var perpL = [-chordDirH[1], chordDirH[0], 0.0];
    var mid = vmul(vadd(p0, p1), 0.5);

    var tanLim = Math.tan(Math.max(4.0, gmaxDeg * 0.82) * DEG);
    var reqH = Math.abs(dz) / Math.max(0.06, tanLim);
    var extraLat = reqH > dxy ? 0.58 * Math.sqrt(Math.max(0.0, reqH * reqH - dxy * dxy)) : 0.0;
    var baseLat = Math.max(1.35 * Rmin, extraLat, 0.35 * dxy);

    // 2. Try 2-segment G3 lift (lateral bow for obstacle or moderate climb)
    var candidates = [];
    if (obs) {
      var obsRad = obs.radius;
      var obsOffs = [obsRad + 0.85, obsRad + 1.35, obsRad + 2.00];
      var oi, sgn;
      for (oi = 0; oi < obsOffs.length; oi++) {
        for (sgn = 1.0; sgn >= -1.0; sgn -= 2.0) {
          var pmO = [
            obs.center[0] + sgn * obsOffs[oi] * perpL[0],
            obs.center[1] + sgn * obsOffs[oi] * perpL[1],
            mid[2]
          ];
          candidates.push({ pm: pmO, sgn: sgn, lat: obsOffs[oi], isObs: true });
        }
      }
    } else {
      var lats = [baseLat, baseLat * 1.45];
      var li, sg;
      for (li = 0; li < lats.length; li++) {
        for (sg = 1.0; sg >= -1.0; sg -= 2.0) {
          var pmL = [
            mid[0] + sg * lats[li] * perpL[0],
            mid[1] + sg * lats[li] * perpL[1],
            mid[2]
          ];
          candidates.push({ pm: pmL, sgn: sg, lat: lats[li], isObs: false });
        }
      }
    }

    var ci;
    for (ci = 0; ci < candidates.length; ci++) {
      var cand = candidates[ci];
      var pm = cand.pm;
      var sgnC = cand.sgn;
      var avgH = 0.5 * (Math.hypot(pm[0] - p0[0], pm[1] - p0[1]) + Math.hypot(p1[0] - pm[0], p1[1] - pm[1]));
      var gMid = clamp(Math.atan2(dz, Math.max(0.5, 2.0 * avgH)), -0.82 * gmax, 0.82 * gmax);
      var cgm = Math.cos(gMid);
      var tm = [cgm * chordDirH[0], cgm * chordDirH[1], Math.sin(gMid)];
      var kMag = Math.min(0.45 * kmax, 1.05 / Math.max(1.2, cand.lat + 0.7 * Rmin));
      var km = vmul(perpL, -sgnC * kMag);
      km = vsub(km, vmul(tm, vdot(km, tm)));
      var jm = [0.0, 0.0, 0.0];

      var s1 = optimizeG3Segment(p0, t0, k0, j0, pm, tm, km, jm, {
        Rmin: Rmin, gmaxDeg: gmaxDeg, freeJ0: freeJ0, freeJ1: false, obs: obs, fast: true
      });
      var s2 = optimizeG3Segment(pm, tm, km, jm, p1, t1, k1, j1, {
        Rmin: Rmin, gmaxDeg: gmaxDeg, freeJ0: false, freeJ1: freeJ1, obs: obs, fast: true
      });
      var sc = chainScore([s1, s2], kmax, gmaxDeg, obs);
      if (isBetterScore(sc, best.score)) {
        best = {
          segments: [s1, s2],
          waypoints: [{ p: pm, t: tm, k: km, j: jm }],
          mode: cand.isObs ? 'obstacle_bypass' : 'two_segment_g3',
          score: sc
        };
      }
      if (sc.feasible && ci >= 1) break;
    }

    if (!fast && best.segments.length === 2 && best.waypoints.length === 1) {
      var wp = best.waypoints[0];
      var r1 = optimizeG3Segment(p0, t0, k0, j0, wp.p, wp.t, wp.k, wp.j, {
        Rmin: Rmin, gmaxDeg: gmaxDeg, freeJ0: freeJ0, freeJ1: false, obs: obs, fast: false
      });
      var r2 = optimizeG3Segment(wp.p, wp.t, wp.k, wp.j, p1, t1, k1, j1, {
        Rmin: Rmin, gmaxDeg: gmaxDeg, freeJ0: false, freeJ1: freeJ1, obs: obs, fast: false
      });
      var rsc = chainScore([r1, r2], kmax, gmaxDeg, obs);
      if (isBetterScore(rsc, best.score) || rsc.feasible) {
        best.segments = [r1, r2];
        best.score = rsc;
      }
    }

    if (isChainFeasible(best.segments, kmax, gmaxDeg, obs)) {
      return { segments: best.segments, waypoints: best.waypoints, mode: best.mode };
    }

    // 3. Constant-radius LSL/RSR + climbing-helix G3 fallback (guarantees feasibility
    // even for steep climbs with tight pitch limits and large Rmin)
    var helical = buildHelicalG3Fallback(p0, t0, k0, j0, p1, t1, k1, j1, opts);
    if (helical && isBetterScore(helical.score, best.score)) {
      best = helical;
    }

    return { segments: best.segments, waypoints: best.waypoints, mode: best.mode };
  }

  // Standard 3D cubic Hermite comparison chain (degree 3, G1 continuous only)
  function buildCubicHermiteChain(poses) {
    var segs = [];
    var i;
    for (i = 0; i < poses.length - 1; i++) {
      var p0 = poses[i].p;
      var p1 = poses[i + 1].p;
      var t0 = poses[i].t;
      var t1 = poses[i + 1].t;
      var d = Math.max(0.5, vnorm(vsub(p1, p0)));
      var sc = 1.25 * d;
      var m0 = vmul(t0, sc);
      var m1 = vmul(t1, sc);
      var dp = vsub(p1, p0);
      // r(u) = c0 + c1 u + c2 u^2 + c3 u^3
      var c0 = p0.slice();
      var c1 = m0.slice();
      var c2 = [
        3.0 * dp[0] - 2.0 * m0[0] - m1[0],
        3.0 * dp[1] - 2.0 * m0[1] - m1[1],
        3.0 * dp[2] - 2.0 * m0[2] - m1[2]
      ];
      var c3 = [
        -2.0 * dp[0] + m0[0] + m1[0],
        -2.0 * dp[1] + m0[1] + m1[1],
        -2.0 * dp[2] + m0[2] + m1[2]
      ];
      segs.push({ c: [c0, c1, c2, c3] });
    }

    var pts = [];
    var sCum = 0.0;
    var maxK = 0.0;
    var minG = 1e9;
    var maxG = -1e9;
    var bend = 0.0;
    var maxJumpK = 0.0;
    var prevEndK = null;
    var perSeg = 64;

    for (i = 0; i < segs.length; i++) {
      var c = segs[i].c;
      var c0 = c[0], c1 = c[1], c2 = c[2], c3 = c[3];
      var prevP = null;
      for (var j = 0; j <= perSeg; j++) {
        var u = j / perSeg;
        var u2 = u * u, u3 = u2 * u;
        var p = [
          c0[0] + c1[0] * u + c2[0] * u2 + c3[0] * u3,
          c0[1] + c1[1] * u + c2[1] * u2 + c3[1] * u3,
          c0[2] + c1[2] * u + c2[2] * u2 + c3[2] * u3
        ];
        var dp = [
          c1[0] + 2 * c2[0] * u + 3 * c3[0] * u2,
          c1[1] + 2 * c2[1] * u + 3 * c3[1] * u2,
          c1[2] + 2 * c2[2] * u + 3 * c3[2] * u2
        ];
        var ddp = [
          2 * c2[0] + 6 * c3[0] * u,
          2 * c2[1] + 6 * c3[1] * u,
          2 * c2[2] + 6 * c3[2] * u
        ];
        var sp = Math.max(1e-7, vnorm(dp));
        var cr = vcross(dp, ddp);
        var k = vnorm(cr) / (sp * sp * sp);
        var g = Math.asin(clamp(dp[2] / sp, -1.0, 1.0));
        if (prevP) {
          var ds = vnorm(vsub(p, prevP));
          sCum += ds;
          bend += k * k * ds;
        }
        prevP = p;
        if (j === 0 && prevEndK !== null) {
          var jk = Math.abs(k - prevEndK);
          if (jk > maxJumpK) maxJumpK = jk;
        }
        if (j === perSeg) prevEndK = k;
        if (k > maxK) maxK = k;
        if (g > maxG) maxG = g;
        if (g < minG) minG = g;
        // Avoid duplicating join sample except keeping the discontinuity visible
        if (i > 0 && j === 0) {
          pts.push({
            s: sCum, x: p[0], y: p[1], z: p[2],
            tx: dp[0] / sp, ty: dp[1] / sp, tz: dp[2] / sp,
            kappa: k, pitchDeg: g * RAD
          });
        } else {
          pts.push({
            s: sCum, x: p[0], y: p[1], z: p[2],
            tx: dp[0] / sp, ty: dp[1] / sp, tz: dp[2] / sp,
            kappa: k, pitchDeg: g * RAD
          });
        }
      }
    }

    return {
      points: pts,
      length: sCum,
      maxKappa: maxK,
      minPitchDeg: minG * RAD,
      maxPitchDeg: maxG * RAD,
      kStart: pts.length ? pts[0].kappa : 0.0,
      kEnd: pts.length ? pts[pts.length - 1].kappa : 0.0,
      maxJumpKappa: maxJumpK,
      bendingEnergy: bend
    };
  }

  // Sample a G3 segment chain densely with exact arc-length quadrature,
  // curvature, pitch, torsion, curvature derivative, and continuity audit.
  function sampleG3Chain(segments, obs) {
    var pts = [];
    var joinArcLengths = [];
    var sCum = 0.0;
    var maxK = 0.0;
    var minG = 1e9;
    var maxG = -1e9;
    var bend = 0.0;
    var minClear = 1e9;
    var minSp = 1e9;
    var maxJoinPosErr = 0.0;
    var maxJoinTanErr = 0.0;
    var maxJoinKJump = 0.0;
    var maxJoinDkJump = 0.0;
    var maxJoinTauJump = 0.0;
    var prevEnd = null;
    var perSeg = 160;

    for (var si = 0; si < segments.length; si++) {
      var seg = segments[si].seg;
      var prevP = null;
      for (var j = 0; j <= perSeg; j++) {
        var u = j / perSeg;
        var ev = evalPoly7(seg, u);
        if (ev.sp < minSp) minSp = ev.sp;
        if (prevP) {
          var ds = vnorm(vsub(ev.p, prevP));
          sCum += ds;
          bend += ev.kappa * ev.kappa * ds;
        }
        prevP = ev.p;

        if (j === 0 && prevEnd !== null) {
          joinArcLengths.push(sCum);
          var pe = vnorm(vsub(ev.p, prevEnd.p));
          var te = vnorm(vsub(ev.t, prevEnd.t));
          var ke = Math.abs(ev.kappa - prevEnd.kappa);
          var dke = Math.abs(ev.dkds - prevEnd.dkds);
          var taue = (ev.kappa > 1e-4 && prevEnd.kappa > 1e-4) ? Math.abs(ev.torsion - prevEnd.torsion) : 0.0;
          if (pe > maxJoinPosErr) maxJoinPosErr = pe;
          if (te > maxJoinTanErr) maxJoinTanErr = te;
          if (ke > maxJoinKJump) maxJoinKJump = ke;
          if (dke > maxJoinDkJump) maxJoinDkJump = dke;
          if (taue > maxJoinTauJump) maxJoinTauJump = taue;
        }
        if (j === perSeg) prevEnd = ev;

        if (ev.kappa > maxK) maxK = ev.kappa;
        if (ev.pitch > maxG) maxG = ev.pitch;
        if (ev.pitch < minG) minG = ev.pitch;
        if (obs) {
          var clr = vnorm(vsub(ev.p, obs.center)) - obs.radius;
          if (clr < minClear) minClear = clr;
        }

        if (si > 0 && j === 0) continue;
        pts.push({
          s: sCum,
          u: u,
          segIdx: si,
          x: ev.p[0],
          y: ev.p[1],
          z: ev.p[2],
          tx: ev.t[0],
          ty: ev.t[1],
          tz: ev.t[2],
          kx: ev.kvec[0],
          ky: ev.kvec[1],
          kz: ev.kvec[2],
          kappa: ev.kappa,
          pitchDeg: ev.pitch * RAD,
          torsion: ev.torsion,
          dkds: ev.dkds
        });
      }
    }

    return {
      points: pts,
      joinArcLengths: joinArcLengths,
      length: sCum,
      maxKappa: maxK,
      minPitchDeg: minG * RAD,
      maxPitchDeg: maxG * RAD,
      kStart: pts.length ? pts[0].kappa : 0.0,
      kEnd: pts.length ? pts[pts.length - 1].kappa : 0.0,
      bendingEnergy: bend,
      minSp: minSp,
      minObsClearance: obs ? minClear : null,
      continuity: {
        posErr: maxJoinPosErr,
        tanErr: maxJoinTanErr,
        kappaJump: maxJoinKJump,
        dkdsJump: maxJoinDkJump,
        torsionJump: maxJoinTauJump
      }
    };
  }

  // Main entry point: solve 7th-order G3 3D trajectory for 2-pose or multi-waypoint input
  function solveTrajectory(params) {
    var tStart = (typeof performance !== 'undefined' && performance.now) ? performance.now() : Date.now();
    var Rmin = Math.max(0.35, params.Rmin || 1.5);
    var kmax = 1.0 / Rmin;
    var gmaxDeg = clamp(params.gmaxDeg || 22.0, 6.0, 50.0);
    var obs = params.showObstacle && params.obstacle ? params.obstacle : null;
    var fast = !!params.fast;

    // Build waypoint pose list with clamped pitches so endpoints are always feasible
    var rawWps = params.waypoints;
    var poses = [];
    var i;
    var safePitchLim = Math.max(1.0, gmaxDeg - 0.5);
    for (i = 0; i < rawWps.length; i++) {
      var w = rawWps[i];
      var pitchClamped = clamp(w.pitch, -safePitchLim, safePitchLim);
      poses.push({
        p: [w.p[0], w.p[1], w.p[2]],
        yaw: w.yaw,
        pitch: pitchClamped,
        t: dirFromAngles(w.yaw, pitchClamped)
      });
    }

    // Compute smooth shared interior curvature vectors k_m for multi-waypoint presets
    var nWps = poses.length;
    var ks = [];
    var js = [];
    for (i = 0; i < nWps; i++) {
      ks.push([0.0, 0.0, 0.0]);
      js.push([0.0, 0.0, 0.0]);
    }
    for (i = 1; i < nWps - 1; i++) {
      var dPrev = vunit(vsub(poses[i].p, poses[i - 1].p));
      var dNext = vunit(vsub(poses[i + 1].p, poses[i].p));
      var turn = vsub(dNext, dPrev);
      var tc = poses[i].t;
      var turnOrth = vsub(turn, vmul(tc, vdot(turn, tc)));
      var avgL = 0.5 * (vnorm(vsub(poses[i].p, poses[i - 1].p)) + vnorm(vsub(poses[i + 1].p, poses[i].p)));
      var kEst = vmul(turnOrth, 0.65 / Math.max(1.8, avgL));
      var kn = vnorm(kEst);
      if (kn > 0.35 * kmax) {
        kEst = vmul(kEst, (0.35 * kmax) / kn);
      }
      ks[i] = kEst;
    }

    var allSegments = [];
    var shapingWaypoints = [];
    var mode = nWps > 2 ? 'multi_waypoint_g3' : 'single';

    for (i = 0; i < nWps - 1; i++) {
      var res = solvePairG3(
        poses[i].p, poses[i].t, ks[i], js[i],
        poses[i + 1].p, poses[i + 1].t, ks[i + 1], js[i + 1],
        {
          Rmin: Rmin,
          gmaxDeg: gmaxDeg,
          obs: obs,
          fast: fast,
          freeJ0: i === 0,
          freeJ1: i === nWps - 2
        }
      );
      for (var s = 0; s < res.segments.length; s++) allSegments.push(res.segments[s]);
      for (var wIdx = 0; wIdx < res.waypoints.length; wIdx++) shapingWaypoints.push(res.waypoints[wIdx]);
      if (nWps === 2) mode = res.mode;
    }

    var sampled = sampleG3Chain(allSegments, obs);
    var cubic = buildCubicHermiteChain(poses);

    // Endpoint pose error audit
    var pStart = sampled.points[0];
    var pEnd = sampled.points[sampled.points.length - 1];
    var posErr0 = vnorm(vsub([pStart.x, pStart.y, pStart.z], poses[0].p));
    var posErr1 = vnorm(vsub([pEnd.x, pEnd.y, pEnd.z], poses[nWps - 1].p));
    var tanErr0 = vnorm(vsub([pStart.tx, pStart.ty, pStart.tz], poses[0].t));
    var tanErr1 = vnorm(vsub([pEnd.tx, pEnd.ty, pEnd.tz], poses[nWps - 1].t));

    var tEnd = (typeof performance !== 'undefined' && performance.now) ? performance.now() : Date.now();

    return {
      Rmin: Rmin,
      kmax: kmax,
      gmaxDeg: gmaxDeg,
      poses: poses,
      shapingWaypoints: shapingWaypoints,
      obstacle: obs,
      mode: mode,
      segments: allSegments,
      points: sampled.points,
      joinArcLengths: sampled.joinArcLengths,
      length: sampled.length,
      maxKappa: sampled.maxKappa,
      minPitchDeg: sampled.minPitchDeg,
      maxPitchDeg: sampled.maxPitchDeg,
      kStart: sampled.kStart,
      kEnd: sampled.kEnd,
      bendingEnergy: sampled.bendingEnergy,
      minObsClearance: sampled.minObsClearance,
      continuity: sampled.continuity,
      poseErrors: {
        posErr: Math.max(posErr0, posErr1),
        tanErr: Math.max(tanErr0, tanErr1)
      },
      cubic: cubic,
      solveMs: tEnd - tStart,
      feasible: (sampled.maxKappa <= kmax + 1e-4) &&
                (Math.max(Math.abs(sampled.minPitchDeg), Math.abs(sampled.maxPitchDeg)) <= gmaxDeg + 0.02) &&
                (sampled.minSp >= 0.05) &&
                (!obs || sampled.minObsClearance >= 0.0)
    };
  }

  // Four 3D presets matching the mathematical benchmarks and multi-waypoint/obstacle scenarios
  var PRESETS = {
    climbing_s: {
      name: 'Steep climbing S-turn',
      Rmin: 1.50,
      gmaxDeg: 22.0,
      showObstacle: false,
      showCubic: true,
      showComb: false,
      showBezier: false,
      obstacle: { center: [3.5, 2.5, 1.4], radius: 1.25 },
      waypoints: [
        { p: [0.0, 0.0, 0.0], yaw: 0.0, pitch: 5.0 },
        { p: [7.0, 5.0, 2.8], yaw: 35.0, pitch: 8.0 }
      ],
      cam: { az: -0.78, el: 0.42, zoom: 1.02 }
    },
    heading_reversal: {
      name: '3D heading reversal climb',
      Rmin: 1.00,
      gmaxDeg: 20.0,
      showObstacle: false,
      showCubic: true,
      showComb: false,
      showBezier: false,
      obstacle: { center: [3.8, -1.8, 1.2], radius: 1.30 },
      waypoints: [
        { p: [0.0, 0.0, 0.0], yaw: 180.0, pitch: -5.0 },
        { p: [7.5, -3.75, -2.5], yaw: 0.0, pitch: -5.0 }
      ],
      cam: { az: -1.10, el: 0.48, zoom: 0.98 }
    },
    mountain_slalom: {
      name: 'Multi-waypoint G3 mountain slalom',
      Rmin: 1.50,
      gmaxDeg: 22.0,
      showObstacle: false,
      showCubic: true,
      showComb: false,
      showBezier: false,
      obstacle: { center: [8.0, 1.0, 1.9], radius: 1.40 },
      waypoints: [
        { p: [0.0, 0.0, 0.0], yaw: 0.0, pitch: 4.0 },
        { p: [6.0, 3.2, 1.4], yaw: 20.0, pitch: 10.0 },
        { p: [12.0, -1.2, 2.6], yaw: -10.0, pitch: 8.0 },
        { p: [18.0, 2.8, 3.6], yaw: 25.0, pitch: 2.0 }
      ],
      cam: { az: -0.68, el: 0.46, zoom: 1.04 }
    },
    obstacle_bypass: {
      name: '3D spherical obstacle bypass',
      Rmin: 1.50,
      gmaxDeg: 22.0,
      showObstacle: true,
      showCubic: true,
      showComb: false,
      showBezier: false,
      obstacle: { center: [5.0, 1.0, 1.25], radius: 1.85 },
      waypoints: [
        { p: [0.0, 0.0, 0.0], yaw: 10.0, pitch: 5.0 },
        { p: [10.0, 2.0, 2.4], yaw: 10.0, pitch: 5.0 }
      ],
      cam: { az: -0.52, el: 0.72, zoom: 1.04 }
    }
  };

  var api = {
    DEG: DEG,
    RAD: RAD,
    PRESETS: PRESETS,
    dirFromAngles: dirFromAngles,
    anglesFromDir: anglesFromDir,
    solveQuaternionHopf: solveQuaternionHopf,
    qHopf: qHopf,
    hermite7Coeffs: hermite7Coeffs,
    buildG3Segment: buildG3Segment,
    evalPoly7: evalPoly7,
    buildCubicHermiteChain: buildCubicHermiteChain,
    solveTrajectory: solveTrajectory
  };

  if (typeof module !== 'undefined' && module.exports) {
    module.exports = api;
  }
  global.SeventhOrder3D = api;
})(typeof window !== 'undefined' ? window : globalThis);
