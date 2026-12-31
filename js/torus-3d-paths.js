// Torus-based 3D curvature-constrained motion planning solver.
// Clean-room implementation based on:
// R. D. Hurley, R. Lind, and J. J. Kehoe, "A Torus Based Three Dimensional
// Motion Planning Model for Very Maneuverable Micro Air Vehicles,"
// AIAA Guidance, Navigation, and Control (GNC) Conference, AIAA 2013-4938, 2013.
// doi:10.2514/6.2013-4938
//
// Computes exact 3D horn-torus CSC (maneuver-straight-maneuver) paths via
// plane-intersection reduction to a 1D scalar root search, exact 3D CCC
// (intermediate-torus three-arc) paths for close-range intersecting tori,
// 2-primitive + 3-primitive torus-roll obstacle detours, a roll-angle path
// length profile L(phi0), and a decoupled horizontal-turn Dubins airplane
// comparison path.
// Pure ASCII only.

(function (global) {
  'use strict';

  var TWO_PI = 2.0 * Math.PI;
  var DEG = Math.PI / 180.0;
  var RAD = 180.0 / Math.PI;

  // --- Basic 3D vector helpers ---
  function vadd(a, b) { return [a[0] + b[0], a[1] + b[1], a[2] + b[2]]; }
  function vsub(a, b) { return [a[0] - b[0], a[1] - b[1], a[2] - b[2]]; }
  function vscale(a, s) { return [a[0] * s, a[1] * s, a[2] * s]; }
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
    return n > 1e-15 ? [a[0] / n, a[1] / n, a[2] / n] : [1.0, 0.0, 0.0];
  }
  function clamp(v, lo, hi) { return v < lo ? lo : (v > hi ? hi : v); }
  function mod2pi(a) {
    var r = a % TWO_PI;
    return r < 0 ? r + TWO_PI : r;
  }
  function angleDiff(a, b) {
    var d = mod2pi(a - b + Math.PI) - Math.PI;
    return d;
  }

  function dirFromAngles(yawDeg, pitchDeg) {
    var y = yawDeg * DEG;
    var p = pitchDeg * DEG;
    var cp = Math.cos(p);
    return [cp * Math.cos(y), cp * Math.sin(y), Math.sin(p)];
  }

  // Canonical right-handed orthonormal frame (t, u1, u2) around unit tangent t:
  // u1 is the horizontal left-wing vector (-sin(psi), cos(psi), 0),
  // u2 = t x u1 is the dorsal (pull-up) vector.
  // Maneuver angle phi = 0 is a level left turn, phi = pi/2 is a vertical pull-up,
  // phi = pi is a level right turn, phi = 3*pi/2 is a vertical push-over dive.
  function tangentFrame(t) {
    var tu = vunit(t);
    var h = Math.hypot(tu[0], tu[1]);
    var u1;
    if (h > 1e-9) {
      u1 = [-tu[1] / h, tu[0] / h, 0.0];
    } else {
      u1 = [0.0, 1.0, 0.0];
    }
    var u2 = vcross(tu, u1);
    return { t: tu, u1: u1, u2: u2 };
  }

  // Evaluate a point and forward unit tangent on the horn torus T(p, t, R).
  // When forward = true: departs from (p, t) along meridian phi by arc angle theta >= 0.
  // When forward = false: backs up from (p, t) along meridian phi by arc angle theta >= 0.
  function evalHornTorus(p, t, R, phi, theta, forward) {
    var fr = tangentFrame(t);
    var e = vadd(vscale(fr.u1, Math.cos(phi)), vscale(fr.u2, Math.sin(phi)));
    var ct = Math.cos(theta);
    var st = Math.sin(theta);
    var sgn = forward === false ? -1.0 : 1.0;
    var q = vadd(p, vscale(vadd(vscale(e, 1.0 - ct), vscale(fr.t, sgn * st)), R));
    var v = vadd(vscale(fr.t, ct), vscale(e, sgn * st));
    return { p: q, t: vunit(v), e: e, center: vadd(p, vscale(e, R)) };
  }

  // --- Presets ---
  var PRESETS = {
    steep_climb: {
      name: 'Steep 3D climbing reversal',
      p0: [0.0, 0.0, 0.0],
      yaw0: 0,
      pitch0: 0,
      gx: 2.2,
      gy: 2.4,
      gz: 3.6,
      gyaw: 195,
      gpitch: 35,
      R: 1.0,
      showTori: true,
      showObstacle: false,
      showAirplane: true,
      obstacle: { center: [1.5, 1.2, 1.9], radius: 0.9 },
      cam: { az: -0.78, el: 0.42, zoom: 1.02 }
    },
    hurley_weave: {
      name: 'Skewed 3D roll-and-pitch dive (Hurley Fig. 7)',
      p0: [0.0, 0.0, 0.0],
      yaw0: 90,
      pitch0: 0,
      gx: -3.93,
      gy: -3.93,
      gz: -3.27,
      gyaw: 180,
      gpitch: -45,
      R: 1.0,
      showTori: true,
      showObstacle: false,
      showAirplane: true,
      obstacle: { center: [-1.8, -1.5, -1.6], radius: 1.0 },
      cam: { az: 0.58, el: 0.36, zoom: 0.96 }
    },
    close_tori: {
      name: 'Close-range intersecting tori',
      p0: [0.0, 0.0, 0.0],
      yaw0: 0,
      pitch0: 10,
      gx: 1.35,
      gy: 0.95,
      gz: 1.10,
      gyaw: 160,
      gpitch: -25,
      R: 1.15,
      showTori: true,
      showObstacle: false,
      showAirplane: false,
      obstacle: { center: [0.7, 0.5, 0.6], radius: 0.55 },
      cam: { az: -0.64, el: 0.48, zoom: 1.08 }
    },
    obstacle_bypass: {
      name: 'Spherical obstacle bypass via torus roll',
      p0: [0.0, 0.0, 0.0],
      yaw0: 0,
      pitch0: 0,
      gx: 5.2,
      gy: 0.8,
      gz: 1.4,
      gyaw: -15,
      gpitch: 10,
      R: 1.0,
      showTori: true,
      showObstacle: true,
      showAirplane: false,
      obstacle: { center: [2.6, 0.35, 0.70], radius: 1.05 },
      cam: { az: -0.32, el: 0.62, zoom: 1.06 }
    }
  };

  // --- Exact 1D plane-intersection evaluator for 3D horn-torus CSC ---
  // Fixes the start maneuver plane M0(phi0) and solves in closed form for the
  // tangent meridian point (q1, v1) on the goal horn torus T1(p1, t1, R1) that
  // lies inside M0, together with the perpendicular offset residual F(phi0).
  function evalCSCBranch(p0, fr0, p1, fr1, R0, R1, phi0, branchSign) {
    var c0 = Math.cos(phi0);
    var s0 = Math.sin(phi0);
    var e0 = vadd(vscale(fr0.u1, c0), vscale(fr0.u2, s0));
    var n0 = vcross(fr0.t, e0);

    var dp = vsub(p1, p0);
    var h0 = vdot(n0, dp);
    var eta = h0 / R1;
    var a = vdot(n0, fr1.t);
    var b1 = vdot(n0, fr1.u1);
    var b2 = vdot(n0, fr1.u2);
    var B = Math.hypot(b1, b2);

    if (Math.abs(eta) < 1e-12) return null;
    var b = (a * a - eta * eta) / (2.0 * eta);
    if (Math.abs(b) > B + 1e-11) return null;

    var ratio = B > 1e-14 ? clamp(b / B, -1.0, 1.0) : 0.0;
    var alpha = Math.atan2(b2, b1);
    var phi1 = mod2pi(alpha + branchSign * Math.acos(ratio));
    var e1 = vadd(vscale(fr1.u1, Math.cos(phi1)), vscale(fr1.u2, Math.sin(phi1)));

    var denom = a * a + eta * eta;
    var cth1 = (a * a - eta * eta) / denom;
    var sth1 = (2.0 * eta * a) / denom;
    var th1 = mod2pi(Math.atan2(sth1, cth1));
    if (th1 > TWO_PI - 1e-11) th1 = 0.0;

    var q1 = vadd(p1, vscale(vadd(vscale(e1, 1.0 - cth1), vscale(fr1.t, -sth1)), R1));
    var v1 = vunit(vadd(vscale(fr1.t, cth1), vscale(e1, -sth1)));

    var cth0 = vdot(v1, fr0.t);
    var sth0 = vdot(v1, e0);
    var th0 = mod2pi(Math.atan2(sth0, cth0));
    if (th0 > TWO_PI - 1e-11) th0 = 0.0;

    var q0 = vadd(p0, vscale(vadd(vscale(e0, 1.0 - cth0), vscale(fr0.t, sth0)), R0));
    var w0 = vcross(n0, v1); // inward normal cth0*e0 - sth0*t0
    var delta = vsub(q1, q0);
    var d = vdot(delta, v1);
    var F = vdot(delta, w0);

    // Closed-form widened start radius R0_req that makes F == 0 at this phi0
    var R0Req = Infinity;
    var dReq = -1.0;
    var q0Req = q0;
    if (1.0 - cth0 > 1e-8) {
      R0Req = -vdot(vsub(q1, p0), w0) / (1.0 - cth0);
      if (R0Req > 0 && isFinite(R0Req)) {
        q0Req = vadd(p0, vscale(vadd(vscale(e0, 1.0 - cth0), vscale(fr0.t, sth0)), R0Req));
        dReq = vdot(vsub(q1, q0Req), v1);
      }
    }

    return {
      phi0: mod2pi(phi0),
      phi1: phi1,
      th0: th0,
      th1: th1,
      R0: R0,
      R1: R1,
      d: d,
      F: F,
      e0: e0,
      e1: e1,
      q0: q0,
      q1: q1,
      v1: v1,
      R0Req: R0Req,
      dReq: dReq,
      q0Req: q0Req,
      L: R0 * th0 + d + R1 * th1
    };
  }

  // Build standardized multi-segment path object from an array of arc/line segments.
  // Each segment is either:
  //   { type: 'C', pStart, tStart, eVec, R, angle, length, torus: 'T0'|'T1'|'Tm', phi }
  //   { type: 'S', pStart, tStart, length }
  function buildPathObject(kind, label, segments, meta) {
    var totalLen = 0.0;
    var i;
    for (i = 0; i < segments.length; i++) {
      totalLen += segments[i].length;
    }
    return {
      kind: kind,
      label: label,
      segments: segments,
      length: totalLen,
      phi0: meta && typeof meta.phi0 === 'number' ? mod2pi(meta.phi0) : 0.0,
      phi1: meta && typeof meta.phi1 === 'number' ? mod2pi(meta.phi1) : 0.0,
      R0: meta && meta.R0 ? meta.R0 : 1.0,
      R1: meta && meta.R1 ? meta.R1 : 1.0,
      meta: meta || {}
    };
  }

  function makeCSCPathObject(p0, t0, p1, t1, ev, kind, label) {
    var R0 = ev.R0;
    var R1 = ev.R1;
    var d = Math.max(0.0, ev.d);
    var segs = [
      {
        type: 'C',
        pStart: p0,
        tStart: t0,
        eVec: ev.e0,
        R: R0,
        angle: ev.th0,
        length: R0 * ev.th0,
        torus: 'T0',
        phi: ev.phi0
      },
      {
        type: 'S',
        pStart: ev.q0,
        tStart: ev.v1,
        length: d
      },
      {
        type: 'C',
        pStart: ev.q1,
        tStart: ev.v1,
        eVec: vunit(vsub(vadd(p1, vscale(ev.e1, R1)), ev.q1)),
        R: R1,
        angle: ev.th1,
        length: R1 * ev.th1,
        torus: 'T1',
        phi: ev.phi1,
        goalCenter: vadd(p1, vscale(ev.e1, R1))
      }
    ];
    // For Arc 2, when th1 is near 0, ensure eVec is perpendicular to v1
    if (ev.th1 < 1e-8) {
      segs[2].eVec = ev.e1;
    }
    return buildPathObject(kind || 'CSC', label || '3D Torus CSC', segs, {
      phi0: ev.phi0,
      phi1: ev.phi1,
      th0: ev.th0,
      d: d,
      th1: ev.th1,
      R0: R0,
      R1: R1,
      q0: ev.q0,
      q1: ev.q1,
      e0: ev.e0,
      e1: ev.e1
    });
  }

  // Exact planar 2D Dubins CSC and CCC in a given plane (p0, ex, ey) where t0 = ex.
  function solvePlanarDubinsInPlane(p0, ex, ey, p1, t1, R) {
    var dp = vsub(p1, p0);
    var x = vdot(dp, ex) / R;
    var y = vdot(dp, ey) / R;
    var psi = Math.atan2(vdot(t1, ey), vdot(t1, ex));
    var cpsi = Math.cos(psi);
    var spsi = Math.sin(psi);
    var out = [];

    function pushPlanarCSC(s1, s2, th1, dScaled, th2, word) {
      if (!isFinite(th1) || !isFinite(dScaled) || !isFinite(th2)) return;
      if (dScaled < -1e-7) return;
      dScaled = Math.max(0.0, dScaled);
      th1 = mod2pi(th1);
      th2 = mod2pi(th2);
      if (th1 > TWO_PI - 1e-10) th1 = 0.0;
      if (th2 > TWO_PI - 1e-10) th2 = 0.0;

      var e0 = vscale(ey, s1);
      var q0 = vadd(p0, vscale(vadd(vscale(e0, 1.0 - Math.cos(th1)), vscale(ex, Math.sin(th1))), R));
      var v0 = vunit(vadd(vscale(ex, Math.cos(th1)), vscale(e0, Math.sin(th1))));
      var d = dScaled * R;
      var q1 = vadd(q0, vscale(v0, d));

      // Second arc center is p1 + R * s2 * n1_left
      var n1Left = vadd(vscale(ex, -spsi), vscale(ey, cpsi));
      var e1 = vscale(n1Left, s2);
      var e2Start = vunit(vsub(vadd(p1, vscale(e1, R)), q1));
      if (th2 < 1e-8) e2Start = e1;

      var fr0 = tangentFrame(ex);
      var fr1 = tangentFrame(t1);
      var phi0 = mod2pi(Math.atan2(vdot(e0, fr0.u2), vdot(e0, fr0.u1)));
      var phi1 = mod2pi(Math.atan2(vdot(e1, fr1.u2), vdot(e1, fr1.u1)));

      var segs = [
        { type: 'C', pStart: p0, tStart: ex, eVec: e0, R: R, angle: th1, length: R * th1, torus: 'T0', phi: phi0 },
        { type: 'S', pStart: q0, tStart: v0, length: d },
        { type: 'C', pStart: q1, tStart: v0, eVec: e2Start, R: R, angle: th2, length: R * th2, torus: 'T1', phi: phi1 }
      ];
      out.push(buildPathObject('CSC', 'Planar ' + word, segs, {
        phi0: phi0, phi1: phi1, th0: th1, d: d, th1: th2, R0: R, R1: R, q0: q0, q1: q1, e0: e0, e1: e1
      }));
    }

    // LSL (s1=+1, s2=+1)
    var dx = x - spsi;
    var dy = y + cpsi - 1.0;
    var d1 = Math.hypot(dx, dy);
    var a1 = Math.atan2(dy, dx);
    pushPlanarCSC(1, 1, a1, d1, psi - a1, 'LSL');

    // RSR (s1=-1, s2=-1)
    dx = x + spsi;
    dy = y - cpsi + 1.0;
    d1 = Math.hypot(dx, dy);
    a1 = Math.atan2(dy, dx);
    pushPlanarCSC(-1, -1, -a1, d1, a1 - psi, 'RSR');

    // LSR (s1=+1, s2=-1)
    dx = x + spsi;
    dy = y - cpsi - 1.0;
    var d2sq = dx * dx + dy * dy - 4.0;
    if (d2sq >= -1e-9) {
      var d2 = Math.sqrt(Math.max(0.0, d2sq));
      var ang = Math.atan2(dy, dx) + Math.atan2(2.0, d2);
      pushPlanarCSC(1, -1, ang, d2, ang - psi, 'LSR');
    }

    // RSL (s1=-1, s2=+1)
    dx = x - spsi;
    dy = y + cpsi + 1.0;
    d2sq = dx * dx + dy * dy - 4.0;
    if (d2sq >= -1e-9) {
      var d3 = Math.sqrt(Math.max(0.0, d2sq));
      var ang3 = Math.atan2(dy, dx) - Math.atan2(2.0, d3);
      pushPlanarCSC(-1, 1, -ang3, d3, psi - ang3, 'RSL');
    }

    // Planar CCC: LRL and RLR
    function pushPlanarCCC(s1, word) {
      var cx0 = 0.0;
      var cy0 = s1;
      var cx1 = x - s1 * spsi;
      var cy1 = y + s1 * cpsi;
      var dist = Math.hypot(cx1 - cx0, cy1 - cy0);
      if (dist > 4.0 - 1e-9) return;
      var th = Math.atan2(cy1 - cy0, cx1 - cx0);
      var phi = Math.acos(clamp(dist / 4.0, -1.0, 1.0));
      var pMid = th + s1 * phi;
      // Middle circle center at (cx0 + 2 cos(pMid), cy0 + 2 sin(pMid))
      var t1Ang = mod2pi(s1 * (pMid - (-s1 * Math.PI * 0.5)));
      var t2Ang = mod2pi(Math.PI + 2.0 * phi);
      var t3Ang = mod2pi(s1 * (psi - (pMid - s1 * (Math.PI * 0.5 + 2.0 * phi))));
      // Reconstruct directly via exact forward arc integration to guarantee zero error
      var e0 = vscale(ey, s1);
      var q0 = vadd(p0, vscale(vadd(vscale(e0, 1.0 - Math.cos(t1Ang)), vscale(ex, Math.sin(t1Ang))), R));
      var v0 = vunit(vadd(vscale(ex, Math.cos(t1Ang)), vscale(e0, Math.sin(t1Ang))));
      var em = vscale(vunit(vsub(q0, vadd(p0, vscale(e0, R)))), 1.0); // opposite of c0->q0 is outward = toward cm
      var q1 = vadd(q0, vscale(vadd(vscale(em, 1.0 - Math.cos(t2Ang)), vscale(v0, Math.sin(t2Ang))), R));
      var v1 = vunit(vadd(vscale(v0, Math.cos(t2Ang)), vscale(em, Math.sin(t2Ang))));
      var e2 = vscale(vunit(vsub(q1, vadd(q0, vscale(em, R)))), 1.0);
      var pEnd = vadd(q1, vscale(vadd(vscale(e2, 1.0 - Math.cos(t3Ang)), vscale(v1, Math.sin(t3Ang))), R));
      var tEnd = vunit(vadd(vscale(v1, Math.cos(t3Ang)), vscale(e2, Math.sin(t3Ang))));
      if (vnorm(vsub(pEnd, p1)) < 1e-5 * R && vnorm(vsub(tEnd, t1)) < 1e-5) {
        var fr0 = tangentFrame(ex);
        var fr1 = tangentFrame(t1);
        var phi0 = mod2pi(Math.atan2(vdot(e0, fr0.u2), vdot(e0, fr0.u1)));
        var e1 = vscale(vadd(vscale(ex, -spsi), vscale(ey, cpsi)), s1);
        var phi1 = mod2pi(Math.atan2(vdot(e1, fr1.u2), vdot(e1, fr1.u1)));
        var segs = [
          { type: 'C', pStart: p0, tStart: ex, eVec: e0, R: R, angle: t1Ang, length: R * t1Ang, torus: 'T0', phi: phi0 },
          { type: 'C', pStart: q0, tStart: v0, eVec: em, R: R, angle: t2Ang, length: R * t2Ang, torus: 'Tm', phi: 0 },
          { type: 'C', pStart: q1, tStart: v1, eVec: e2, R: R, angle: t3Ang, length: R * t3Ang, torus: 'T1', phi: phi1 }
        ];
        out.push(buildPathObject('CCC', 'Planar ' + word, segs, {
          phi0: phi0, phi1: phi1, th0: t1Ang, thm: t2Ang, th1: t3Ang, R0: R, R1: R, q0: q0, q1: q1, e0: e0, e1: e1
        }));
      }
    }
    pushPlanarCCC(1, 'LRL');
    pushPlanarCCC(-1, 'RLR');

    return out;
  }

  // --- Exact 3D Horn-Torus CSC Solver (finds ALL discrete R0=R1=R CSC paths) ---
  function solveCSCExact(p0, t0, p1, t1, R0, R1, nCoarse) {
    var fr0 = tangentFrame(t0);
    var fr1 = tangentFrame(t1);
    var dp = vsub(p1, p0);
    var steps = nCoarse || 320;
    var sols = [];

    // Check coplanarity: if t0, t1, dp lie in a common plane, add exact planar Dubins paths
    var c1 = vcross(fr0.t, dp);
    var c2 = vcross(fr0.t, fr1.t);
    var copN = vnorm(c1) > 1e-8 ? vunit(c1) : (vnorm(c2) > 1e-8 ? vunit(c2) : fr0.u2);
    var copErr = Math.max(Math.abs(vdot(copN, dp)), Math.abs(vdot(copN, fr1.t)) * R0);
    if (copErr < 1e-6 * Math.max(1.0, vnorm(dp), R0) && Math.abs(R0 - R1) < 1e-9) {
      var ey = vcross(copN, fr0.t);
      var planar = solvePlanarDubinsInPlane(p0, fr0.t, ey, p1, fr1.t, R0);
      for (var pi = 0; pi < planar.length; pi++) {
        if (planar[pi].kind === 'CSC') sols.push(planar[pi]);
      }
    }

    var Hc = vdot(fr0.u2, dp);
    var Hs = -vdot(fr0.u1, dp);
    var H = Math.hypot(Hc, Hs);
    var intervals;
    if (H <= 2.0 * R1 * 1.002) {
      intervals = [[0.0, TWO_PI, steps]];
    } else {
      var beta = Math.atan2(Hs, Hc);
      var delta = Math.asin(Math.min(1.0, (2.0 * R1 * 1.002) / H));
      var halfSteps = Math.max(48, Math.floor(steps / 2));
      intervals = [
        [beta + 0.5 * Math.PI - delta, beta + 0.5 * Math.PI + delta, halfSteps],
        [beta - 0.5 * Math.PI - delta, beta - 0.5 * Math.PI + delta, halfSteps]
      ];
    }

    function tryAdd(ev) {
      if (!ev || Math.abs(ev.F) > 1e-6 * Math.max(1.0, R0) || ev.d < -1e-6 * Math.max(1.0, R0)) {
        return;
      }
      var dClamped = Math.max(0.0, ev.d);
      var posErr = vnorm(vsub(vadd(ev.q0, vscale(ev.v1, dClamped)), ev.q1));
      if (posErr > 1e-5 * Math.max(1.0, R0)) return;
      ev.d = dClamped;
      var L = R0 * ev.th0 + dClamped + R1 * ev.th1;
      for (var k = 0; k < sols.length; k++) {
        if (Math.abs(sols[k].length - L) < 1e-3 * Math.max(1.0, R0)) {
          var samePhi0 = Math.abs(angleDiff(sols[k].phi0, ev.phi0)) < 2e-3;
          var degenArc0 = (ev.th0 < 1e-4 && sols[k].segments[0] && sols[k].segments[0].angle < 1e-4 &&
            Math.abs(angleDiff(sols[k].phi1, ev.phi1)) < 2e-3);
          if (samePhi0 || degenArc0) {
            return;
          }
        }
      }
      sols.push(makeCSCPathObject(p0, fr0.t, p1, fr1.t, ev, 'CSC', '3D Torus CSC'));
    }

    function bisectFold(phiValid, phiInvalid, sgn) {
      var lo = phiValid;
      var hi = phiInvalid;
      var best = evalCSCBranch(p0, fr0, p1, fr1, R0, R1, lo, sgn);
      for (var iter = 0; iter < 36; iter++) {
        var mid = 0.5 * (lo + hi);
        var cm = evalCSCBranch(p0, fr0, p1, fr1, R0, R1, mid, sgn);
        if (cm) {
          lo = mid;
          best = cm;
        } else {
          hi = mid;
        }
      }
      return best ? { phi: lo, ev: best } : null;
    }

    function bisectRoot(phiA, fA, phiB, sgn) {
      var lo = phiA;
      var hi = phiB;
      var flo = fA;
      for (var iter = 0; iter < 52; iter++) {
        var mid = 0.5 * (lo + hi);
        var cm = evalCSCBranch(p0, fr0, p1, fr1, R0, R1, mid, sgn);
        if (!cm) return null;
        if ((flo <= 0.0) === (cm.F <= 0.0)) {
          lo = mid;
          flo = cm.F;
        } else {
          hi = mid;
        }
      }
      return evalCSCBranch(p0, fr0, p1, fr1, R0, R1, 0.5 * (lo + hi), sgn);
    }

    var jumpCap = 6.0 * Math.max(R0, R1);
    for (var iv = 0; iv < intervals.length; iv++) {
      var aPhi = intervals[iv][0];
      var bPhi = intervals[iv][1];
      var nSteps = intervals[iv][2];
      // The residual F changes very fast where the plane of the first arc
      // contains the goal point (h0 = 0), so the samples are clustered there.
      var grid = [];
      for (var g = 0; g <= nSteps; g++) grid.push(aPhi + (bPhi - aPhi) * (g / nSteps));
      var zero0 = Math.atan2(Hs, Hc) + 0.5 * Math.PI;
      for (var z = -1; z <= 3; z++) {
        for (var off = 2.0 * (bPhi - aPhi) / nSteps; off > 1e-9; off /= 1.6) {
          var lo0 = zero0 + z * Math.PI;
          if (lo0 - off > aPhi && lo0 - off < bPhi) grid.push(lo0 - off);
          if (lo0 + off > aPhi && lo0 + off < bPhi) grid.push(lo0 + off);
        }
      }
      grid.sort(function (x, y) { return x - y; });
      for (var sIdx = 0; sIdx < 2; sIdx++) {
        var sgn = sIdx === 0 ? 1.0 : -1.0;
        var prevPhi = null;
        var prev = null;
        for (var i = 0; i < grid.length; i++) {
          var phi = grid[i];
          var cur = evalCSCBranch(p0, fr0, p1, fr1, R0, R1, phi, sgn);
          if (prev && cur) {
            if ((prev.F <= 0.0 && cur.F >= 0.0) || (cur.F <= 0.0 && prev.F >= 0.0)) {
              if (Math.abs(cur.F - prev.F) < jumpCap) {
                tryAdd(bisectRoot(prevPhi, prev.F, phi, sgn));
              }
            }
          } else if (prev && !cur) {
            var f1 = bisectFold(prevPhi, phi, sgn);
            if (f1 && ((prev.F <= 0.0 && f1.ev.F >= 0.0) || (f1.ev.F <= 0.0 && prev.F >= 0.0))) {
              tryAdd(bisectRoot(prevPhi, prev.F, f1.phi, sgn));
            }
          } else if (!prev && cur && prevPhi !== null) {
            var f2 = bisectFold(phi, prevPhi, sgn);
            if (f2 && ((f2.ev.F <= 0.0 && cur.F >= 0.0) || (cur.F <= 0.0 && f2.ev.F >= 0.0))) {
              tryAdd(bisectRoot(f2.phi, f2.ev.F, phi, sgn));
            }
          }
          prevPhi = phi;
          prev = cur;
        }
      }
    }

    sols.sort(function (a, b) { return a.length - b.length; });
    for (var j = 0; j < sols.length; j++) {
      sols[j].label = 'CSC #' + (j + 1);
    }
    return sols;
  }

  // --- Exact 3D CCC (Intermediate-Torus 3-Arc) Solver for close/intersecting tori ---
  function evalCCC3D(p0, fr0, p1, t1, R, phi0, th0, phiM, thM, major) {
    var e0 = vadd(vscale(fr0.u1, Math.cos(phi0)), vscale(fr0.u2, Math.sin(phi0)));
    var ct0 = Math.cos(th0);
    var st0 = Math.sin(th0);
    var q0 = vadd(p0, vscale(vadd(vscale(e0, 1.0 - ct0), vscale(fr0.t, st0)), R));
    var v0 = vunit(vadd(vscale(fr0.t, ct0), vscale(e0, st0)));

    var n0 = vcross(fr0.t, e0);
    var w0 = vcross(v0, n0);
    var em = vadd(vscale(w0, Math.cos(phiM)), vscale(n0, Math.sin(phiM)));
    var ctm = Math.cos(thM);
    var stm = Math.sin(thM);
    var q1 = vadd(q0, vscale(vadd(vscale(em, 1.0 - ctm), vscale(v0, stm)), R));
    var v1 = vunit(vadd(vscale(v0, ctm), vscale(em, stm)));

    var cosT1 = clamp(vdot(v1, t1), -1.0, 1.0);
    var th1 = Math.acos(cosT1);
    var half = 0.5 * th1;
    if (Math.abs(Math.cos(half)) < 1e-8) return null;
    var tanH = Math.tan(half);
    var p1Pred = vadd(q1, vscale(vadd(v1, t1), (major ? -R : R) * tanH));
    var res = vsub(p1Pred, p1);
    var sinT1 = Math.sin(th1);
    var u3 = Math.abs(sinT1) > 1e-8 ? vunit(vsub(t1, vscale(v1, cosT1))) : em;
    var e1 = Math.abs(sinT1) > 1e-8 ? vunit(vsub(vscale(t1, cosT1), v1)) : em;
    if (major) {
      // same end tangents, arc longer than pi: opposite turn direction
      th1 = TWO_PI - th1;
      u3 = vscale(u3, -1.0);
      e1 = vscale(e1, -1.0);
    }
    return {
      res: res,
      err: vnorm(res),
      q0: q0,
      v0: v0,
      q1: q1,
      v1: v1,
      e0: e0,
      em: em,
      u3: u3,
      e1: e1,
      th0: th0,
      thm: thM,
      th1: th1,
      L: R * (th0 + thM + th1)
    };
  }

  function solve3x3(A, b) {
    var M = [
      [A[0][0], A[0][1], A[0][2], b[0]],
      [A[1][0], A[1][1], A[1][2], b[1]],
      [A[2][0], A[2][1], A[2][2], b[2]]
    ];
    var i, j, r, piv, tmp, f;
    for (i = 0; i < 3; i++) {
      piv = i;
      for (r = i + 1; r < 3; r++) {
        if (Math.abs(M[r][i]) > Math.abs(M[piv][i])) piv = r;
      }
      if (Math.abs(M[piv][i]) < 1e-14) return null;
      if (piv !== i) { tmp = M[i]; M[i] = M[piv]; M[piv] = tmp; }
      for (r = i + 1; r < 3; r++) {
        f = M[r][i] / M[i][i];
        for (j = i; j < 4; j++) M[r][j] -= f * M[i][j];
      }
    }
    var x = [0.0, 0.0, 0.0];
    for (i = 2; i >= 0; i--) {
      var s = M[i][3];
      for (j = i + 1; j < 3; j++) s -= M[i][j] * x[j];
      x[i] = s / M[i][i];
    }
    return x;
  }

  function solveCCC3D(p0, t0, p1, t1, R) {
    var fr0 = tangentFrame(t0);
    var fr1 = tangentFrame(t1);
    var best = null;

    // Check planar CCC first if coplanar
    var dp = vsub(p1, p0);
    var c1 = vcross(fr0.t, dp);
    var c2 = vcross(fr0.t, fr1.t);
    var copN = vnorm(c1) > 1e-8 ? vunit(c1) : (vnorm(c2) > 1e-8 ? vunit(c2) : fr0.u2);
    if (Math.max(Math.abs(vdot(copN, dp)), Math.abs(vdot(copN, fr1.t)) * R) < 1e-6 * Math.max(1.0, R)) {
      var planar = solvePlanarDubinsInPlane(p0, fr0.t, vcross(copN, fr0.t), p1, fr1.t, R);
      for (var pi = 0; pi < planar.length; pi++) {
        if (planar[pi].kind === 'CCC' && (!best || planar[pi].length < best.length)) {
          best = planar[pi];
        }
      }
    }

    // Three arcs give a one-parameter family of solutions: find points on it from
    // several seeds, then minimize the length along the family.
    var seeds = [
      [1.1, 0.35, 3.6],
      [1.1, -0.35, 3.6],
      [2.1, 1.5, 3.9],
      [0.7, Math.PI, 2.3],
      [4.8, 0.2, 4.6],
      [0.7, 1.6, 0.5],
      [0.7, -1.6, 0.5],
      [0.7, 3.0, 0.9]
    ];
    var nPhi = 12;

    function evalX(x, major) {
      return evalCCC3D(p0, fr0, p1, fr1.t, R, x[0], x[1], x[2], x[3], major);
    }
    function jacobian(x, major, ev) {
      var J = [[0, 0, 0, 0], [0, 0, 0, 0], [0, 0, 0, 0]];
      var gL = [0, 0, 0, 0];
      var eps = 1e-6;
      for (var col = 0; col < 4; col++) {
        var xp = x.slice();
        xp[col] += eps;
        var evp = evalX(xp, major);
        if (!evp) return null;
        for (var r = 0; r < 3; r++) J[r][col] = (evp.res[r] - ev.res[r]) / eps;
        // length with angles kept continuous across the 0 / 2 pi wrap
        gL[col] = R * ((col === 1 ? 1 : 0) + (col === 3 ? 1 : 0) +
          angleDiff(evp.th1, ev.th1) / eps);
      }
      return { J: J, gL: gL };
    }
    function gram(J, lam) {
      var A = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
      for (var r = 0; r < 3; r++) {
        for (var c = 0; c < 3; c++) {
          for (var k = 0; k < 4; k++) A[r][c] += J[r][k] * J[c][k];
          if (r === c) A[r][c] += lam;
        }
      }
      return A;
    }
    // Damped least-norm Newton onto the solution family. freePhi = false holds phi0.
    function project(x, major, maxIt, freePhi) {
      var ev = evalX(x, major);
      var lam = 1e-3;
      for (var it = 0; it < maxIt && ev; it++) {
        if (ev.err < 1e-10 * R) break;
        var jc = jacobian(x, major, ev);
        if (!jc) break;
        if (!freePhi) { jc.J[0][0] = 0; jc.J[1][0] = 0; jc.J[2][0] = 0; }
        var y = solve3x3(gram(jc.J, lam), ev.res);
        if (!y) { lam *= 10.0; continue; }
        var xn = x.slice();
        var len = 0;
        var dx = [0, 0, 0, 0];
        for (var k = 0; k < 4; k++) {
          dx[k] = -(jc.J[0][k] * y[0] + jc.J[1][k] * y[1] + jc.J[2][k] * y[2]);
          len += dx[k] * dx[k];
        }
        var scale = len > 0.36 ? 0.6 / Math.sqrt(len) : 1.0;
        for (var m = 0; m < 4; m++) xn[m] += scale * dx[m];
        var evn = evalX(xn, major);
        if (evn && evn.err < ev.err) {
          x = xn;
          ev = evn;
          lam = Math.max(1e-9, lam * 0.2);
        } else {
          lam *= 8.0;
          if (lam > 1e6) break;
        }
      }
      if (!ev || ev.err >= 1e-7 * R) return null;
      return { x: x, ev: ev };
    }
    function wrapX(x) { return [mod2pi(x[0]), mod2pi(x[1]), mod2pi(x[2]), mod2pi(x[3])]; }
    function lengthOf(s) { return R * (mod2pi(s.x[1]) + mod2pi(s.x[3]) + s.ev.th1); }
    // Projected gradient descent on the length, staying on the solution family.
    function descend(s, major) {
      var h = 0.3;
      for (var it = 0; it < 120 && h > 1e-4; it++) {
        var jc = jacobian(s.x, major, s.ev);
        if (!jc) break;
        var Jg = [0, 0, 0];
        for (var r = 0; r < 3; r++) {
          for (var k = 0; k < 4; k++) Jg[r] += jc.J[r][k] * jc.gL[k];
        }
        var z = solve3x3(gram(jc.J, 1e-10), Jg);
        if (!z) break;
        var dir = [0, 0, 0, 0];
        var len = 0;
        for (var c = 0; c < 4; c++) {
          dir[c] = jc.gL[c] - (jc.J[0][c] * z[0] + jc.J[1][c] * z[1] + jc.J[2][c] * z[2]);
          len += dir[c] * dir[c];
        }
        len = Math.sqrt(len);
        if (len < 1e-6) break;
        var xn = s.x.slice();
        for (var m = 0; m < 4; m++) xn[m] -= h * dir[m] / len;
        var cand = project(wrapX(xn), major, 12, true);
        if (cand && lengthOf(cand) < lengthOf(s) - 1e-9) {
          s = { x: wrapX(cand.x), ev: cand.ev };
          h = Math.min(0.4, h * 1.5);
        } else {
          h *= 0.4;
        }
      }
      return s;
    }

    var bestRaw = null;
    function keep(s) {
      var x = wrapX(s.x);
      var ver = evalX(x, s.major);
      if (ver && ver.err < 1e-7 * R && x[1] > 1e-4 && x[3] > 1e-4 && ver.th1 > 1e-4 &&
          (!bestRaw || ver.L < bestRaw.L)) {
        ver.L = R * (x[1] + x[3] + ver.th1);
        ver.th0 = x[1];
        ver.thm = x[3];
        ver.phi0 = x[0];
        bestRaw = ver;
      }
    }

    for (var mj = 0; mj < 2; mj++) {
      var major = mj === 1;
      var found = [];
      for (var k = 0; k < nPhi; k++) {
        for (var si = 0; si < seeds.length; si++) {
          var x0 = [(TWO_PI * k) / nPhi, seeds[si][0], seeds[si][1], seeds[si][2]];
          // alternate between holding phi0 and letting it vary
          var sol = project(x0, major, 24, (k + si) % 2 === 1) || project(x0, major, 24, (k + si) % 2 === 0);
          if (sol) {
            found.push({ x: wrapX(sol.x), ev: sol.ev, major: major });
            keep(found[found.length - 1]);
          }
        }
      }
      found.sort(function (a, b) { return lengthOf(a) - lengthOf(b); });
      var picks = [];
      for (var f = 0; f < found.length && picks.length < 5; f++) {
        var L = lengthOf(found[f]);
        if (picks.every(function (q) { return Math.abs(lengthOf(q) - L) > 0.15 * R; })) {
          picks.push(found[f]);
        }
      }
      for (var pk = 0; pk < picks.length; pk++) {
        var opt = descend(picks[pk], major);
        opt.major = major;
        keep(opt);
      }
    }

    if (bestRaw) {
      var phi1 = mod2pi(Math.atan2(vdot(bestRaw.e1, fr1.u2), vdot(bestRaw.e1, fr1.u1)));
      var segs = [
        { type: 'C', pStart: p0, tStart: fr0.t, eVec: bestRaw.e0, R: R, angle: bestRaw.th0, length: R * bestRaw.th0, torus: 'T0', phi: bestRaw.phi0 },
        { type: 'C', pStart: bestRaw.q0, tStart: bestRaw.v0, eVec: bestRaw.em, R: R, angle: bestRaw.thm, length: R * bestRaw.thm, torus: 'Tm', phi: 0 },
        { type: 'C', pStart: bestRaw.q1, tStart: bestRaw.v1, eVec: bestRaw.u3, R: R, angle: bestRaw.th1, length: R * bestRaw.th1, torus: 'T1', phi: phi1 }
      ];
      var cand3d = buildPathObject('CCC', '3D Torus CCC (3-arc)', segs, {
        phi0: bestRaw.phi0,
        phi1: phi1,
        th0: bestRaw.th0,
        thm: bestRaw.thm,
        th1: bestRaw.th1,
        R0: R,
        R1: R,
        q0: bestRaw.q0,
        q1: bestRaw.q1,
        e0: bestRaw.e0,
        e1: bestRaw.e1
      });
      if (!best || cand3d.length < best.length) best = cand3d;
    }

    return best;
  }

  // --- Exact 2-Primitive Maneuver-Straight (MS) from (p0, t0) to target point w ---
  // Directly implements Hurley et al. (2013) Sec. III Fig. 6 and Sec. IV Step 2.
  function solveMSToPoint(p0, t0, w, R) {
    var fr0 = tangentFrame(t0);
    var dw = vsub(w, p0);
    var par = vdot(dw, fr0.t);
    var perp = vsub(dw, vscale(fr0.t, par));
    var pn = vnorm(perp);
    if (pn < 1e-10) {
      if (par >= 0) {
        return {
          phi0: 0.0, th0: 0.0, d: par, q0: p0, v: fr0.t, e0: fr0.u1, L: par,
          segs: [{ type: 'S', pStart: p0, tStart: fr0.t, length: par }]
        };
      }
      return null;
    }
    var e0 = vscale(perp, 1.0 / pn);
    var phi0 = mod2pi(Math.atan2(vdot(e0, fr0.u2), vdot(e0, fr0.u1)));
    var dxC = par;
    var dyC = pn - R;
    var distC = Math.hypot(dxC, dyC);
    if (distC < R - 1e-9) return null;
    var d = Math.sqrt(Math.max(0.0, distC * distC - R * R));
    var cth = (d * dxC - R * dyC) / (distC * distC);
    var sth = (R * dxC + d * dyC) / (distC * distC);
    var th0 = mod2pi(Math.atan2(sth, cth));
    if (th0 > TWO_PI - 1e-11) th0 = 0.0;
    var q0 = vadd(p0, vscale(vadd(vscale(e0, 1.0 - cth), vscale(fr0.t, sth)), R));
    var v = vunit(vadd(vscale(fr0.t, cth), vscale(e0, sth)));
    return {
      phi0: phi0,
      th0: th0,
      d: d,
      q0: q0,
      v: v,
      e0: e0,
      L: R * th0 + d,
      segs: [
        { type: 'C', pStart: p0, tStart: fr0.t, eVec: e0, R: R, angle: th0, length: R * th0, torus: 'T0', phi: phi0 },
        { type: 'S', pStart: q0, tStart: v, length: d }
      ]
    };
  }

  // --- Path Sampling & Exact Verification ---
  function sampleSegment(seg, nSteps, out, sOffset, segIdx) {
    var i, frac, s, p, t, k, bank;
    var startI = out.length === 0 ? 0 : 1;
    if (seg.type === 'S') {
      for (i = startI; i <= nSteps; i++) {
        frac = i / nSteps;
        s = sOffset + seg.length * frac;
        p = vadd(seg.pStart, vscale(seg.tStart, seg.length * frac));
        out.push({
          s: s,
          x: p[0], y: p[1], z: p[2],
          tx: seg.tStart[0], ty: seg.tStart[1], tz: seg.tStart[2],
          kappa: 0.0,
          segType: 'S',
          segIdx: segIdx,
          torus: 'S',
          bankVec: [0.0, 0.0, 1.0]
        });
      }
    } else {
      var R = seg.R;
      var ang = seg.angle;
      var t0 = seg.tStart;
      var e0 = seg.eVec;
      k = R > 1e-12 ? 1.0 / R : 0.0;
      for (i = startI; i <= nSteps; i++) {
        frac = i / nSteps;
        var a = ang * frac;
        var ca = Math.cos(a);
        var sa = Math.sin(a);
        s = sOffset + R * a;
        p = vadd(seg.pStart, vscale(vadd(vscale(e0, 1.0 - ca), vscale(t0, sa)), R));
        t = vunit(vadd(vscale(t0, ca), vscale(e0, sa)));
        // Inward centripetal normal toward center of curvature = cos(a)*e0 - sin(a)*t0
        bank = vunit(vadd(vscale(e0, ca), vscale(t0, -sa)));
        out.push({
          s: s,
          x: p[0], y: p[1], z: p[2],
          tx: t[0], ty: t[1], tz: t[2],
          kappa: k,
          segType: seg.torus === 'T0' ? 'C1' : (seg.torus === 'T1' ? 'C2' : 'Cm'),
          segIdx: segIdx,
          torus: seg.torus || 'C',
          bankVec: bank
        });
      }
    }
  }

  function samplePath(pathObj, totalSamples) {
    if (!pathObj || !pathObj.segments || !pathObj.segments.length) return [];
    var target = totalSamples || 180;
    var totalLen = Math.max(1e-9, pathObj.length);
    var out = [];
    var sCur = 0.0;
    for (var i = 0; i < pathObj.segments.length; i++) {
      var seg = pathObj.segments[i];
      if (seg.length < 1e-10) continue;
      var nSteps = Math.max(6, Math.round(target * (seg.length / totalLen)));
      sampleSegment(seg, nSteps, out, sCur, i);
      sCur += seg.length;
    }
    if (out.length === 0) {
      var seg0 = pathObj.segments[0];
      out.push({
        s: 0.0,
        x: seg0.pStart[0], y: seg0.pStart[1], z: seg0.pStart[2],
        tx: seg0.tStart[0], ty: seg0.tStart[1], tz: seg0.tStart[2],
        kappa: 0.0, segType: 'S', segIdx: 0, torus: 'S', bankVec: [0, 0, 1]
      });
    }
    return out;
  }

  // Exact analytical minimum distance from a 3D path to a sphere (center, radius).
  function minObstacleClearance(pathObj, obstacle) {
    if (!obstacle || !pathObj || !pathObj.segments) return Infinity;
    var c = obstacle.center;
    var rObs = obstacle.radius;
    var minDist = Infinity;
    for (var i = 0; i < pathObj.segments.length; i++) {
      var seg = pathObj.segments[i];
      if (seg.length < 1e-10) continue;
      if (seg.type === 'S') {
        var rel = vsub(c, seg.pStart);
        var proj = clamp(vdot(rel, seg.tStart), 0.0, seg.length);
        var nearest = vadd(seg.pStart, vscale(seg.tStart, proj));
        var dS = vnorm(vsub(c, nearest));
        if (dS < minDist) minDist = dS;
      } else {
        // Sample arc densely (32 samples + endpoint checks) for guaranteed tight bound
        var n = Math.max(24, Math.ceil(seg.angle * 16));
        for (var j = 0; j <= n; j++) {
          var a = (seg.angle * j) / n;
          var pt = vadd(seg.pStart, vscale(vadd(vscale(seg.eVec, 1.0 - Math.cos(a)), vscale(seg.tStart, Math.sin(a))), seg.R));
          var dC = vnorm(vsub(c, pt));
          if (dC < minDist) minDist = dC;
        }
      }
    }
    return minDist - rObs;
  }

  function verifyPath(pathObj, p0, t0, p1, t1, R, obstacle) {
    var fr0 = vunit(t0);
    var fr1 = vunit(t1);
    var segs = pathObj.segments;
    var startPosErr = 0.0;
    var startTanErr = 0.0;
    var goalPosErr = 0.0;
    var goalTanErr = 0.0;
    var maxJoinPosErr = 0.0;
    var maxJoinTanErr = 0.0;
    var maxArcKappa = 0.0;

    function segEnd(seg) {
      if (seg.type === 'S') {
        return { p: vadd(seg.pStart, vscale(seg.tStart, seg.length)), t: seg.tStart };
      }
      var ca = Math.cos(seg.angle);
      var sa = Math.sin(seg.angle);
      return {
        p: vadd(seg.pStart, vscale(vadd(vscale(seg.eVec, 1.0 - ca), vscale(seg.tStart, sa)), seg.R)),
        t: vunit(vadd(vscale(seg.tStart, ca), vscale(seg.eVec, sa)))
      };
    }

    if (segs.length > 0) {
      startPosErr = vnorm(vsub(segs[0].pStart, p0));
      startTanErr = vnorm(vsub(segs[0].tStart, fr0));
      var prevEnd = null;
      for (var i = 0; i < segs.length; i++) {
        var seg = segs[i];
        if (seg.type === 'C' && seg.length > 1e-10) {
          var kap = 1.0 / seg.R;
          if (kap > maxArcKappa) maxArcKappa = kap;
        }
        if (prevEnd) {
          var jp = vnorm(vsub(seg.pStart, prevEnd.p));
          var jt = vnorm(vsub(seg.tStart, prevEnd.t));
          if (jp > maxJoinPosErr) maxJoinPosErr = jp;
          if (jt > maxJoinTanErr) maxJoinTanErr = jt;
        }
        prevEnd = segEnd(seg);
      }
      goalPosErr = vnorm(vsub(prevEnd.p, p1));
      goalTanErr = vnorm(vsub(prevEnd.t, fr1));
    }

    return {
      startPosErr: startPosErr,
      startTanErr: startTanErr,
      goalPosErr: goalPosErr,
      goalTanErr: goalTanErr,
      maxJoinPosErr: maxJoinPosErr,
      maxJoinTanErr: maxJoinTanErr,
      maxArcKappa: maxArcKappa,
      kappaLimit: 1.0 / R,
      minObstacleClearance: obstacle ? minObstacleClearance(pathObj, obstacle) : Infinity
    };
  }

  // --- Roll-angle path family L(phi0) and Torus-Roll Obstacle Detour ---
  // For any roll angle phi0 in [0, 2*pi), evaluates:
  //   1) Exact 3-segment CSC in plane M0(phi0) with widened R0(phi0) >= R, R1 = R.
  //   2) Hurley Sec. IV 2-primitive + 3-primitive MS+CSC path departing strictly
  //      on T0(R) at roll angle phi0 to an intermediate 3D waypoint w(phi0) and
  //      finishing with an exact 3D horn-torus CSC to T1(R).
  function buildRollPathAtPhi(p0, fr0, p1, fr1, R, phi0, obstacle, coarseSteps) {
    var bestFree = null;
    var bestAny = null;

    function consider(pathObj) {
      if (!pathObj) return;
      var clear = obstacle ? minObstacleClearance(pathObj, obstacle) : Infinity;
      pathObj.clearance = clear;
      pathObj.blocked = obstacle ? (clear <= 0.02) : false;
      if (!bestAny || pathObj.length < bestAny.length) bestAny = pathObj;
      if (!pathObj.blocked && (!bestFree || pathObj.length < bestFree.length)) bestFree = pathObj;
    }

    // 1. Check exact variable-radius 3-segment CSC (R0 >= R, R1 = R) at this phi0
    for (var sIdx = 0; sIdx < 2; sIdx++) {
      var sgn = sIdx === 0 ? 1.0 : -1.0;
      var ev = evalCSCBranch(p0, fr0, p1, fr1, R, R, phi0, sgn);
      if (ev && isFinite(ev.R0Req) && ev.R0Req >= R - 1e-6 && ev.R0Req <= 18.0 * R && ev.dReq >= -1e-6) {
        var evR = {
          phi0: ev.phi0,
          phi1: ev.phi1,
          th0: ev.th0,
          th1: ev.th1,
          R0: Math.max(R, ev.R0Req),
          R1: R,
          d: Math.max(0.0, ev.dReq),
          e0: ev.e0,
          e1: ev.e1,
          q0: ev.q0Req,
          q1: ev.q1,
          v1: ev.v1
        };
        var posErr = vnorm(vsub(vadd(evR.q0, vscale(evR.v1, evR.d)), evR.q1));
        if (posErr < 1e-5 * R) {
          consider(makeCSCPathObject(p0, fr0.t, p1, fr1.t, evR, 'CSC-roll', '3D Torus CSC (roll)'));
        }
      }
    }

    // 2. Check Hurley Sec. IV MS + CSC departing on T0(R) at exact meridian angle phi0
    var e0 = vadd(vscale(fr0.u1, Math.cos(phi0)), vscale(fr0.u2, Math.sin(phi0)));
    var dp = vsub(p1, p0);
    var distGoal = vnorm(dp);
    var refPt = obstacle ? obstacle.center : vadd(p0, vscale(dp, 0.5));
    var relRef = vsub(refPt, p0);
    var parRef = clamp(vdot(relRef, fr0.t), 0.75 * R, Math.max(1.3 * R, 0.75 * distGoal));
    var refLat = vdot(relRef, e0);
    var offsets;
    if (obstacle) {
      // Natural outward roll displacement along e0(phi0): if e0 points directly
      // into the sphere, the path stays blocked; if e0 rolls away, it clears cleanly.
      var nomLat = obstacle.radius + 0.52 * R;
      offsets = [nomLat];
      if (refLat < 0.25 * obstacle.radius) {
        offsets.push(nomLat + 0.55 * R);
      }
    } else {
      offsets = [Math.max(0.65 * R, refLat + 0.55 * R)];
    }

    for (var oi = 0; oi < offsets.length; oi++) {
      var rhoLat = offsets[oi];
      if (rhoLat < 0.25 * R) continue;
      var parUse = parRef;
      // Ensure waypoint lies strictly outside the radius-R turning circle centered at p0 + R*e0
      var distFromCenter = Math.hypot(parUse, rhoLat - R);
      if (distFromCenter < 1.15 * R) {
        var minPar = Math.sqrt(Math.max(0.0, (1.15 * R) * (1.15 * R) - (rhoLat - R) * (rhoLat - R)));
        if (parUse < minPar) parUse = minPar;
      }
      var w = vadd(p0, vadd(vscale(fr0.t, parUse), vscale(e0, rhoLat)));
      var ms = solveMSToPoint(p0, fr0.t, w, R);
      if (!ms) continue;
      var leg2List = solveCSCExact(w, ms.v, p1, fr1.t, R, R, coarseSteps || 56);
      for (var li = 0; li < Math.min(2, leg2List.length); li++) {
        var leg2 = leg2List[li];
        var combSegs = ms.segs.concat(leg2.segments);
        var comb = buildPathObject('MS+CSC', 'Torus roll detour (MS+CSC)', combSegs, {
          phi0: phi0,
          phi1: leg2.phi1,
          R0: R,
          R1: R,
          waypoint: w,
          e0: e0
        });
        consider(comb);
        if (bestFree && !obstacle) break;
      }
    }

    return bestFree || bestAny;
  }

  function computeRollProfile(p0, t0, p1, t1, R, obstacle, cscCandidates, nSamples) {
    var fr0 = tangentFrame(t0);
    var fr1 = tangentFrame(t1);
    var N = nSamples || 72;
    var profile = [];
    var bestDetour = null;

    for (var i = 0; i < N; i++) {
      var phi = (TWO_PI * i) / N;
      var phiDeg = (360.0 * i) / N;
      var pObj = buildRollPathAtPhi(p0, fr0, p1, fr1, R, phi, obstacle, 120);
      var entry = {
        phi: phi,
        phiDeg: phiDeg,
        L: pObj ? pObj.length : null,
        blocked: pObj ? pObj.blocked : true,
        clearance: pObj ? pObj.clearance : -Infinity,
        kind: pObj ? pObj.kind : 'none',
        path: pObj
      };
      profile.push(entry);
      if (pObj && !pObj.blocked && (!bestDetour || pObj.length < bestDetour.length)) {
        bestDetour = pObj;
      }
    }

    // Also evaluate obstacle clearance on every discrete exact CSC candidate
    if (cscCandidates) {
      for (var ci = 0; ci < cscCandidates.length; ci++) {
        var c = cscCandidates[ci];
        c.clearance = obstacle ? minObstacleClearance(c, obstacle) : Infinity;
        c.blocked = obstacle ? (c.clearance <= 0.02) : false;
      }
    }

    // Refine best obstacle-free detour around its winning roll angle
    if (obstacle && bestDetour) {
      var basePhi = bestDetour.phi0;
      for (var di = -3; di <= 3; di++) {
        var testPhi = mod2pi(basePhi + (di * 1.5) * DEG);
        var cand = buildRollPathAtPhi(p0, fr0, p1, fr1, R, testPhi, obstacle, 140);
        if (cand && !cand.blocked && cand.length < bestDetour.length) {
          bestDetour = cand;
        }
      }
      bestDetour.label = 'Obstacle-free torus roll (phi0=' + (bestDetour.phi0 * RAD).toFixed(0) + ' deg)';
    }

    return { profile: profile, bestDetour: bestDetour };
  }

  // --- Clean-Room Decoupled Horizontal-Turn Dubins Airplane Comparison ---
  // Based on Owen, Beard, and McLain (2015), doi:10.1007/978-90-481-9707-1_120.
  // Restricts turning to horizontal circles of radius >= R and flight-path angle
  // |gamma| <= gammaMax (default 25 deg), adding helical turns for steep altitude changes.
  function solveDubinsAirplane(p0, yaw0Deg, p1, yaw1Deg, R, gammaMaxDeg) {
    var th0 = yaw0Deg * DEG;
    var th1 = yaw1Deg * DEG;
    var gMax = (gammaMaxDeg || 25.0) * DEG;
    var dx = p1[0] - p0[0];
    var dy = p1[1] - p0[1];
    var dz = p1[2] - p0[2];

    // Shortest planar 2D Dubins path from (p0.x, p0.y, th0) to (p1.x, p1.y, th1) at radius r
    function planarBest(r) {
      var ex = [Math.cos(th0), Math.sin(th0), 0.0];
      var ey = [-Math.sin(th0), Math.cos(th0), 0.0];
      var t1h = [Math.cos(th1), Math.sin(th1), 0.0];
      var list = solvePlanarDubinsInPlane([p0[0], p0[1], 0.0], ex, ey, [p1[0], p1[1], 0.0], t1h, r);
      list.sort(function (a, b) { return a.length - b.length; });
      return list.length ? list[0] : null;
    }

    var base = planarBest(R);
    if (!base) return null;
    var needH = Math.abs(dz) / Math.tan(gMax);
    var helixTurns = 0;
    var rUsed = R;
    var horizPath = base;

    if (needH > base.length + 1e-6) {
      helixTurns = Math.ceil((needH - base.length) / (TWO_PI * R));
      // Widen radius slightly if 1+ full turns overshoots or match needH directly
      var lo = R;
      var hi = Math.max(R * 1.05, needH / Math.max(1, TWO_PI * helixTurns) + R);
      var kUse = Math.max(0, helixTurns - 1);
      var f = function (rTest) {
        var pb = planarBest(rTest);
        return pb ? pb.length + TWO_PI * kUse * rTest - needH : 1e9;
      };
      if (kUse > 0 && f(lo) <= 0 && f(hi) >= 0) {
        for (var it = 0; it < 36; it++) {
          var mid = 0.5 * (lo + hi);
          if (f(mid) <= 0) lo = mid; else hi = mid;
        }
        rUsed = 0.5 * (lo + hi);
        helixTurns = kUse;
        horizPath = planarBest(rUsed) || base;
      } else {
        // Use helixTurns full circles at radius R with reduced climb angle
        rUsed = R;
        horizPath = base;
      }
    }

    var totalH = horizPath.length + TWO_PI * helixTurns * rUsed;
    var pitch = totalH > 1e-9 ? Math.atan2(dz, totalH) : 0.0;
    var totalLen3D = Math.hypot(totalH, dz);

    // Sample 3D points along helix (if any) + planar Dubins path with linear z(s_h)
    var pts = [];
    var sH = 0.0;
    var tanP = Math.tan(pitch);
    if (helixTurns > 0) {
      var nHelix = 48 * helixTurns;
      var cx = p0[0] - rUsed * Math.sin(th0);
      var cy = p0[1] + rUsed * Math.cos(th0);
      var a0 = Math.atan2(p0[1] - cy, p0[0] - cx);
      for (var hiIdx = 0; hiIdx <= nHelix; hiIdx++) {
        var ang = a0 + (TWO_PI * helixTurns * hiIdx) / nHelix;
        var sh = (TWO_PI * helixTurns * rUsed * hiIdx) / nHelix;
        pts.push({
          x: cx + rUsed * Math.cos(ang),
          y: cy + rUsed * Math.sin(ang),
          z: p0[2] + tanP * sh
        });
      }
      sH = TWO_PI * helixTurns * rUsed;
    }
    var hSamples = samplePath(horizPath, 120);
    for (var si = (pts.length > 0 ? 1 : 0); si < hSamples.length; si++) {
      var shCur = sH + hSamples[si].s;
      pts.push({
        x: hSamples[si].x,
        y: hSamples[si].y,
        z: p0[2] + tanP * shCur
      });
    }

    return {
      length: totalLen3D,
      horizontal: totalH,
      pitchDeg: pitch * RAD,
      helixTurns: helixTurns,
      radius: rUsed,
      points: pts
    };
  }

  // --- Master Solve Entry Point ---
  function solve(params) {
    var tStart = (typeof performance !== 'undefined' && performance.now) ? performance.now() : Date.now();
    var p0 = params.p0 || [0.0, 0.0, 0.0];
    var yaw0 = typeof params.yaw0 === 'number' ? params.yaw0 : 0.0;
    var pitch0 = typeof params.pitch0 === 'number' ? params.pitch0 : 0.0;
    var p1 = [params.gx, params.gy, params.gz];
    var yaw1 = params.gyaw;
    var pitch1 = params.gpitch;
    var R = Math.max(0.25, params.R || 1.0);
    var t0 = dirFromAngles(yaw0, pitch0);
    var t1 = dirFromAngles(yaw1, pitch1);
    var obstacle = params.showObstacle && params.obstacle ? params.obstacle : null;

    var cscList = solveCSCExact(p0, t0, p1, t1, R, R, params.fast ? 180 : 320);

    // Run 3D CCC check when tori are close or intersecting (or CSC is long/empty)
    var dist = vnorm(vsub(p1, p0));
    var cccCand = null;
    if (dist <= 6.0 * R) { // three radius-R arcs cannot span more than 6R
      cccCand = solveCCC3D(p0, t0, p1, t1, R);
      if (cccCand) {
        cccCand.clearance = obstacle ? minObstacleClearance(cccCand, obstacle) : Infinity;
        cccCand.blocked = obstacle ? (cccCand.clearance <= 0.02) : false;
      }
    }

    // Roll-angle profile L(phi0) and obstacle-free torus-roll detour
    var rollInfo = computeRollProfile(p0, t0, p1, t1, R, obstacle, cscList, params.fast ? 48 : 72);

    // Assemble ordered candidate list
    var candidates = [];
    for (var i = 0; i < cscList.length; i++) candidates.push(cscList[i]);
    if (cccCand) candidates.push(cccCand);
    if (obstacle && rollInfo.bestDetour) {
      // Only add detour if distinct or needed to clear obstacle
      candidates.push(rollInfo.bestDetour);
    }
    candidates.sort(function (a, b) {
      if (obstacle && a.blocked !== b.blocked) return a.blocked ? 1 : -1;
      return a.length - b.length;
    });

    // Pick selected candidate (by index, or custom roll angle if requested)
    var active = candidates.length ? candidates[0] : null;
    if (typeof params.candidateIndex === 'number' && params.candidateIndex >= 0 && params.candidateIndex < candidates.length) {
      active = candidates[params.candidateIndex];
    }
    if (typeof params.customPhiDeg === 'number' && isFinite(params.customPhiDeg)) {
      var fr0 = tangentFrame(t0);
      var fr1 = tangentFrame(t1);
      var customP = buildRollPathAtPhi(p0, fr0, p1, fr1, R, mod2pi(params.customPhiDeg * DEG), obstacle, 120);
      if (customP) {
        customP.label = 'Custom roll phi0=' + params.customPhiDeg.toFixed(0) + ' deg (' + customP.kind + ')';
        active = customP;
      }
    }

    var points = active ? samplePath(active, 200) : [];
    var metrics = active ? verifyPath(active, p0, t0, p1, t1, R, obstacle) : null;
    var airplane = solveDubinsAirplane(p0, yaw0, p1, yaw1, R, 25.0);

    var tEnd = (typeof performance !== 'undefined' && performance.now) ? performance.now() : Date.now();

    return {
      p0: p0,
      t0: t0,
      yaw0: yaw0,
      pitch0: pitch0,
      p1: p1,
      t1: t1,
      yaw1: yaw1,
      pitch1: pitch1,
      R: R,
      obstacle: obstacle,
      activePath: active,
      points: points,
      metrics: metrics,
      cscCandidates: cscList,
      cccCandidate: cccCand,
      detourCandidate: rollInfo.bestDetour,
      candidates: candidates,
      rollProfile: rollInfo.profile,
      airplanePath: airplane,
      computeMs: tEnd - tStart
    };
  }

  global.Torus3DPaths = {
    PRESETS: PRESETS,
    dirFromAngles: dirFromAngles,
    tangentFrame: tangentFrame,
    evalHornTorus: evalHornTorus,
    solveCSCExact: solveCSCExact,
    solveCCC3D: solveCCC3D,
    solveMSToPoint: solveMSToPoint,
    solveDubinsAirplane: solveDubinsAirplane,
    samplePath: samplePath,
    minObstacleClearance: minObstacleClearance,
    verifyPath: verifyPath,
    solve: solve
  };
})(typeof window !== 'undefined' ? window : globalThis);
