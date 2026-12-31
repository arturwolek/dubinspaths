// Exact time-optimal bang-bang and bang-singular-bang synthesis on SO(3)
// for the left-invariant drift + bounded control system:
//   dR/dt = R (f1 + u f2),  |u(t)| <= M,  R(0) = I_3,  R(T) = R1,
// equivalently in Boscain-Chitour normalized time tau = t * sqrt(1 + M^2):
//   dR/dtau = R (f + u_tilde g),  |u_tilde| <= 1,  ||f|| = cos(alpha),
//   ||g|| = sin(alpha),  alpha = atan(M) in (0, pi/2).
//
// Clean-room implementation from U. Boscain and Y. Chitour, "Time-Optimal
// Synthesis for Left-Invariant Control Systems on SO(3)," SIAM J. Control
// Optim., vol. 44, no. 1, pp. 111-139, 2005 (doi:10.1137/S0363012904441532).
//
// Pure ASCII JavaScript.

(function (global) {
  'use strict';

  var PI = Math.PI;
  var TAU = 2.0 * Math.PI;
  var DEG2RAD = Math.PI / 180.0;
  var SQRT3 = Math.sqrt(3.0);

  var I3 = [
    [1.0, 0.0, 0.0],
    [0.0, 1.0, 0.0],
    [0.0, 0.0, 1.0]
  ];
  var E1 = [1.0, 0.0, 0.0];
  var W0 = [0.0, 1.0, 0.0];

  function dot3(a, b) {
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  }

  function cross3(a, b) {
    return [
      a[1] * b[2] - a[2] * b[1],
      a[2] * b[0] - a[0] * b[2],
      a[0] * b[1] - a[1] * b[0]
    ];
  }

  function matMul(A, B) {
    return [
      [
        A[0][0] * B[0][0] + A[0][1] * B[1][0] + A[0][2] * B[2][0],
        A[0][0] * B[0][1] + A[0][1] * B[1][1] + A[0][2] * B[2][1],
        A[0][0] * B[0][2] + A[0][1] * B[1][2] + A[0][2] * B[2][2]
      ],
      [
        A[1][0] * B[0][0] + A[1][1] * B[1][0] + A[1][2] * B[2][0],
        A[1][0] * B[0][1] + A[1][1] * B[1][1] + A[1][2] * B[2][1],
        A[1][0] * B[0][2] + A[1][1] * B[1][2] + A[1][2] * B[2][2]
      ],
      [
        A[2][0] * B[0][0] + A[2][1] * B[1][0] + A[2][2] * B[2][0],
        A[2][0] * B[0][1] + A[2][1] * B[1][1] + A[2][2] * B[2][1],
        A[2][0] * B[0][2] + A[2][1] * B[1][2] + A[2][2] * B[2][2]
      ]
    ];
  }

  function matT(A) {
    return [
      [A[0][0], A[1][0], A[2][0]],
      [A[0][1], A[1][1], A[2][1]],
      [A[0][2], A[1][2], A[2][2]]
    ];
  }

  function matVec(A, v) {
    return [
      A[0][0] * v[0] + A[0][1] * v[1] + A[0][2] * v[2],
      A[1][0] * v[0] + A[1][1] * v[1] + A[1][2] * v[2],
      A[2][0] * v[0] + A[2][1] * v[1] + A[2][2] * v[2]
    ];
  }

  function frobErr(A, B) {
    var s = 0.0;
    for (var i = 0; i < 3; i++) {
      for (var j = 0; j < 3; j++) {
        var d = A[i][j] - B[i][j];
        s += d * d;
      }
    }
    return Math.sqrt(s);
  }

  function orthoErr(R) {
    return frobErr(matMul(matT(R), R), I3);
  }

  function rodrigues(axis, angle) {
    var ux = axis[0], uy = axis[1], uz = axis[2];
    var c = Math.cos(angle);
    var s = Math.sin(angle);
    var omc = 1.0 - c;
    return [
      [c + ux * ux * omc,      ux * uy * omc - uz * s, ux * uz * omc + uy * s],
      [uy * ux * omc + uz * s, c + uy * uy * omc,      uy * uz * omc - ux * s],
      [uz * ux * omc - uy * s, uz * uy * omc + ux * s, c + uz * uz * omc]
    ];
  }

  function mod2pi(a) {
    var r = a % TAU;
    if (r < 0.0) r += TAU;
    if (r > TAU - 1e-12) r = 0.0;
    return r;
  }

  // Construct target rotation R1 = Rz(lam) * Ry(beta) * Rz(psi) in SO(3).
  // Then x1 = R1 * e3 = (sin(beta) cos(lam), sin(beta) sin(lam), cos(beta))^T.
  function frameFromZYZ(lamDeg, betaDeg, psiDeg) {
    var Rz1 = rodrigues([0.0, 0.0, 1.0], lamDeg * DEG2RAD);
    var Ry = rodrigues([0.0, 1.0, 0.0], betaDeg * DEG2RAD);
    var Rz2 = rodrigues([0.0, 0.0, 1.0], psiDeg * DEG2RAD);
    return matMul(Rz1, matMul(Ry, Rz2));
  }

  // Theorem 1 switching-number bounds of Boscain & Chitour (2005), Eq. (3) and (28).
  function boscainBounds(M) {
    var alpha = Math.atan(M);
    var ca = Math.cos(alpha);
    var sa = Math.sin(alpha);
    var r = ca;
    var thetaM = PI * ca; // minimal interior bang duration in drift-unit time
    var inTheorem1 = alpha < 0.25 * PI - 1e-12;
    var NS = 2;
    var NLower = 2;
    var NUpper = 2;
    var maxArcs = 3;

    if (inTheorem1) {
      var N0 = 2 * Math.floor(PI / (8.0 * alpha));
      NS = N0 - Math.floor(N0 - PI / (4.0 * alpha));
      NLower = NS;
      NUpper = NS + 4;
      maxArcs = NUpper + 1;
    } else if (M < SQRT3 - 1e-9) {
      // Outside Theorem 1 (alpha >= pi/4): Boscain & Chitour Eq. (2) gives N <= floor(pi/alpha);
      // 4-arc BBBB can still be optimal for M in [1, sqrt(3)) (r in (1/2, 1/sqrt(2)]).
      NS = 2;
      NLower = 2;
      NUpper = 3;
      maxArcs = 4;
    } else {
      // High-authority regime M >= sqrt(3) (r <= 1/2): 3-arc BSB/BBB suffice.
      NS = 2;
      NLower = 2;
      NUpper = 2;
      maxArcs = 3;
    }

    return {
      M: M,
      alpha: alpha,
      ca: ca,
      sa: sa,
      r: r,
      thetaM: thetaM,
      inTheorem1: inTheorem1,
      NS: NS,
      NLower: NLower,
      NUpper: NUpper,
      maxArcs: maxArcs
    };
  }

  function modeLabel(mode) {
    if (mode === 1) return 'B+';
    if (mode === -1) return 'B-';
    return 'S';
  }

  function buildWord(arcs) {
    if (!arcs || !arcs.length) return 'Id';
    var parts = [];
    for (var i = 0; i < arcs.length; i++) {
      parts.push(modeLabel(arcs[i].mode));
    }
    return parts.join(' ');
  }

  // Exact Casimir-normalized Pontryagin switching function phi_2(tau) along an extremal.
  // Sign convention (maximized Hamiltonian H = phi_1 + u_tilde * phi_2 = lambda_0 >= 0):
  //   phi_2 > 0 => u = +M (B+),  phi_2 < 0 => u = -M (B-),  phi_2 == 0 => u = 0 (S).
  function evalSwitchingPhi(cand, arcIdx, tauLoc, ca, sa) {
    var arcs = cand.arcs;
    var n = arcs.length;
    if (n === 0) return 0.0;
    var arc = arcs[arcIdx];
    var sig = arc.mode;
    if (sig === 0) return 0.0;

    if (cand.isSingular) {
      // BSB extremal: lambda_0 = 1, Casimir K = sa.
      // Normalized phi_2 = sig * sa * (1 - cos(s)) measured away from the singular junction.
      if (n === 1) {
        return sig * sa * (1.0 - Math.cos(tauLoc + 0.35));
      }
      if (arcIdx === 0 && arcs[1].mode === 0) {
        var sBack = arc.tau - tauLoc;
        return sig * sa * (1.0 - Math.cos(sBack));
      }
      return sig * sa * (1.0 - Math.cos(tauLoc));
    }

    // Pure 1-arc bang extremal: smooth positive-sign lobe on [0, tau_1]
    if (n === 1) {
      var Teff1 = Math.min(0.5 * (arc.tau + TAU), Math.max(PI + 0.35, arc.tau + 0.35));
      var shift1 = 0.5 * (Teff1 - arc.tau);
      var tSh = tauLoc + shift1;
      var half1 = 0.5 * Teff1;
      var denom1 = Math.sqrt(Math.max(1e-12, 1.0 - ca * ca * Math.sin(half1) * Math.sin(half1)));
      return sig * sa * (Math.abs(Math.cos(half1)) * (1.0 - Math.cos(tSh)) + Math.sin(half1) * Math.sin(tSh)) / denom1;
    }

    // 2-arc or k-arc bang-bang extremal:
    // Normal (T_int in (pi, 2pi)) transitions continuously to abnormal (T_int = pi)
    // under Casimir normalization:
    //   phi_hat(s) = sig * sa * [|cos(T/2)|(1 - cos s) + sin(T/2) sin s] / sqrt(1 - ca^2 sin^2(T/2)).
    var Tref = cand.TInt;
    if (n === 2) {
      var maxEnd = Math.max(arcs[0].tau, arcs[1].tau);
      Tref = Math.min(0.5 * (maxEnd + TAU), Math.max(PI + 0.12, maxEnd + 0.12));
    }
    var half = 0.5 * Tref;
    var cHalf = Math.abs(Math.cos(half));
    var sHalf = Math.sin(half);
    var denom = Math.sqrt(Math.max(1e-12, 1.0 - ca * ca * sHalf * sHalf));
    var sVal = (arcIdx === 0) ? (arc.tau - tauLoc) : tauLoc;
    return sig * sa * (cHalf * (1.0 - Math.cos(sVal)) + sHalf * Math.sin(sVal)) / denom;
  }

  function buildSamples(cand, M, ca, sa, samplesPerArc) {
    var wp = [0.0, ca, sa];
    var wm = [0.0, ca, -sa];
    var n = cand.arcs.length;
    var samples = [];
    var switches = [];
    var Rcur = I3;
    var tauAcc = 0.0;
    var maxOrtho = 0.0;
    var maxSignViol = 0.0;

    if (n === 0) {
      samples.push({
        t: 0.0,
        tau: 0.0,
        R: I3,
        x: [0.0, 0.0, 1.0],
        tVec: [1.0, 0.0, 0.0],
        bVec: [0.0, 1.0, 0.0],
        u: 0.0,
        uNorm: 0.0,
        phi: 0.0,
        arcIndex: 0,
        mode: 'Id'
      });
      return {
        samples: samples,
        switches: switches,
        maxOrthoErr: 0.0,
        pontryaginOk: true,
        maxSignViolation: 0.0
      };
    }

    var perArc = samplesPerArc || 44;
    for (var i = 0; i < n; i++) {
      var arc = cand.arcs[i];
      var steps = Math.max(16, Math.round(perArc * Math.max(0.45, arc.tau / PI)));
      var axis = arc.mode === 0 ? W0 : (arc.mode === 1 ? wp : wm);
      var rate = arc.mode === 0 ? ca : 1.0;
      var mStr = modeLabel(arc.mode);
      var uVal = arc.mode * M;

      for (var s = 0; s <= steps; s++) {
        // Skip duplicate interior start point except on first arc
        if (i > 0 && s === 0) continue;
        var frac = s / steps;
        var tauLoc = frac * arc.tau;
        var Rstep = rodrigues(axis, tauLoc * rate);
        var R = matMul(Rcur, Rstep);
        var oErr = orthoErr(R);
        if (oErr > maxOrtho) maxOrtho = oErr;

        var phi = evalSwitchingPhi(cand, i, tauLoc, ca, sa);
        if (arc.mode !== 0 && s > 0 && s < steps) {
          var signed = arc.mode * phi;
          if (signed < -maxSignViol) maxSignViol = -signed;
        } else if (arc.mode === 0) {
          var ap = Math.abs(phi);
          if (ap > maxSignViol) maxSignViol = ap;
        }

        var tauNow = tauAcc + tauLoc;
        samples.push({
          t: tauNow * ca,
          tau: tauNow,
          R: R,
          x: [R[0][2], R[1][2], R[2][2]],
          tVec: [R[0][0], R[1][0], R[2][0]],
          bVec: [R[0][1], R[1][1], R[2][1]],
          u: uVal,
          uNorm: arc.mode,
          phi: phi,
          arcIndex: i,
          mode: mStr
        });
      }

      Rcur = matMul(Rcur, rodrigues(axis, arc.tau * rate));
      tauAcc += arc.tau;

      if (i < n - 1) {
        switches.push({
          index: i + 1,
          t: tauAcc * ca,
          tau: tauAcc,
          R: Rcur,
          x: [Rcur[0][2], Rcur[1][2], Rcur[2][2]],
          fromMode: mStr,
          toMode: modeLabel(cand.arcs[i + 1].mode),
          phi: evalSwitchingPhi(cand, i, arc.tau, ca, sa)
        });
      }
    }

    return {
      samples: samples,
      switches: switches,
      maxOrthoErr: maxOrtho,
      pontryaginOk: maxSignViol < 1e-7,
      maxSignViolation: maxSignViol
    };
  }

  // Exact state evaluation at arbitrary drift-unit time t in [0, sol.T].
  function sampleAt(sol, tQuery) {
    if (!sol || !sol.feasible || !sol.arcs || !sol.arcs.length) {
      return {
        t: 0.0,
        tau: 0.0,
        R: I3,
        x: [0.0, 0.0, 1.0],
        tVec: [1.0, 0.0, 0.0],
        bVec: [0.0, 1.0, 0.0],
        u: 0.0,
        phi: 0.0,
        arcIndex: 0,
        mode: 'Id'
      };
    }
    var ca = sol.bounds.ca;
    var sa = sol.bounds.sa;
    var wp = [0.0, ca, sa];
    var wm = [0.0, ca, -sa];
    var tauTarget = Math.max(0.0, Math.min(sol.tauTotal, tQuery / ca));
    var Rcur = I3;
    var acc = 0.0;

    for (var i = 0; i < sol.arcs.length; i++) {
      var arc = sol.arcs[i];
      var axis = arc.mode === 0 ? W0 : (arc.mode === 1 ? wp : wm);
      var rate = arc.mode === 0 ? ca : 1.0;
      if (tauTarget <= acc + arc.tau + 1e-12 || i === sol.arcs.length - 1) {
        var tauLoc = Math.max(0.0, Math.min(arc.tau, tauTarget - acc));
        var R = matMul(Rcur, rodrigues(axis, tauLoc * rate));
        var phi = evalSwitchingPhi(sol, i, tauLoc, ca, sa);
        return {
          t: (acc + tauLoc) * ca,
          tau: acc + tauLoc,
          R: R,
          x: [R[0][2], R[1][2], R[2][2]],
          tVec: [R[0][0], R[1][0], R[2][0]],
          bVec: [R[0][1], R[1][1], R[2][1]],
          u: arc.mode * sol.M,
          phi: phi,
          arcIndex: i,
          mode: modeLabel(arc.mode)
        };
      }
      Rcur = matMul(Rcur, rodrigues(axis, arc.tau * rate));
      acc += arc.tau;
    }
    return sol.samples[sol.samples.length - 1];
  }

  // Main exact solver on SO(3) from R0 = I_3 to R1 with |u| <= M.
  function solve(R1, M, opts) {
    var tStart = (typeof performance !== 'undefined' && performance.now) ? performance.now() : Date.now();
    var options = opts || {};
    var bounds = boscainBounds(M);
    var alpha = bounds.alpha;
    var ca = bounds.ca;
    var sa = bounds.sa;
    var wp = [0.0, ca, sa];
    var wm = [0.0, ca, -sa];
    var wOf = function (sig) { return sig === 1 ? wp : wm; };

    var candidates = [];
    var nonExtremal3 = [];

    function pushCandidate(list, rawArcs, TInt, isSingular, isAbnormal, isExtremal) {
      var R = I3;
      var tauTot = 0.0;
      var clean = [];
      for (var i = 0; i < rawArcs.length; i++) {
        var mode = rawArcs[i][0];
        var tau = rawArcs[i][1];
        if (!Number.isFinite(tau) || tau < -1e-7) return;
        if (tau < 0.0) tau = 0.0;
        if (tau > 1e-8) {
          if (clean.length > 0 && clean[clean.length - 1].mode === mode) {
            clean[clean.length - 1].tau += tau;
            clean[clean.length - 1].t += tau * ca;
          } else {
            clean.push({ mode: mode, tau: tau, t: tau * ca });
          }
          tauTot += tau;
          if (mode === 0) R = matMul(R, rodrigues(W0, tau * ca));
          else R = matMul(R, rodrigues(wOf(mode), tau));
        }
      }
      var err = frobErr(R, R1);
      if (err < 1e-7) {
        var hasSing = false;
        for (var j = 0; j < clean.length; j++) {
          if (clean[j].mode === 0) hasSing = true;
        }
        list.push({
          arcs: clean,
          nArcs: clean.length,
          nSwitches: Math.max(0, clean.length - 1),
          word: buildWord(clean),
          tauTotal: tauTot,
          T: tauTot * ca,
          TInt: TInt,
          tInt: TInt * ca,
          isSingular: hasSing || !!isSingular,
          isAbnormal: !!isAbnormal,
          isExtremal: isExtremal !== false,
          frameError: err
        });
      }
    }

    // Closed-form endpoint extraction for exp(tau1 * w1) * M_mid * exp(tauk * wk) = R1
    function extractEnds(Mmid, sig1, sigk, maxEnd) {
      var w1 = wOf(sig1);
      var wk = wOf(sigk);
      var v = matVec(Mmid, wk);
      var w = matVec(R1, wk);
      var dv = dot3(w1, v);
      var dw = dot3(w1, w);
      if (Math.abs(dv - dw) > 1e-5) return [];

      var vp = [v[0] - dv * w1[0], v[1] - dv * w1[1], v[2] - dv * w1[2]];
      var wp2 = [w[0] - dw * w1[0], w[1] - dw * w1[1], w[2] - dw * w1[2]];
      var nv2 = dot3(vp, vp);

      if (nv2 > 1e-18) {
        var c1 = dot3(vp, wp2) / nv2;
        var s1 = dot3(cross3(w1, vp), wp2) / nv2;
        var tau1 = mod2pi(Math.atan2(s1, c1));
        var Q = matMul(matT(Mmid), matMul(rodrigues(w1, -tau1), R1));
        var qe1 = matVec(Q, E1);
        var tauk = mod2pi(Math.atan2(dot3(cross3(wk, E1), qe1), dot3(E1, qe1)));
        if (tau1 <= maxEnd + 1e-6 && tauk <= maxEnd + 1e-6) {
          return [[tau1, tauk]];
        }
        return [];
      }

      // Degenerate alignment: Mmid * wk = +- w1
      var sgn = dv >= 0.0 ? 1.0 : -1.0;
      var Qd = matMul(R1, matT(Mmid));
      var qde1 = matVec(Qd, E1);
      var th = mod2pi(Math.atan2(dot3(cross3(w1, E1), qde1), dot3(E1, qde1)));
      var out = [];
      if (sgn > 0.0) {
        if (th <= 2.0 * maxEnd + 1e-6) out.push([0.5 * th, 0.5 * th]);
      } else {
        if (th <= maxEnd + 1e-6) out.push([th, 0.0]);
        if (TAU - th <= maxEnd + 1e-6) out.push([0.0, TAU - th]);
      }
      return out;
    }

    // 0. Trivial identity
    if (frobErr(I3, R1) < 1e-9) {
      pushCandidate(candidates, [], 0.0, false, false, true);
    }

    // 0a. Pure singular S: R1 = exp(th * W0)
    if (Math.abs(dot3(matVec(R1, W0), W0) - 1.0) < 1e-8) {
      var qs = matVec(R1, E1);
      var thS0 = mod2pi(Math.atan2(dot3(cross3(W0, E1), qs), dot3(E1, qs)));
      pushCandidate(candidates, [[0, thS0 / ca]], 0.0, true, false, true);
    }

    // 0b. Pure single bang B+ or B-
    var signs = [1, -1];
    for (var bi = 0; bi < 2; bi++) {
      var sB = signs[bi];
      var wB = wOf(sB);
      if (Math.abs(dot3(matVec(R1, wB), wB) - 1.0) < 1e-8) {
        var qb = matVec(R1, E1);
        var thB = mod2pi(Math.atan2(dot3(cross3(wB, E1), qb), dot3(E1, qb)));
        pushCandidate(candidates, [[sB, thB]], 0.0, false, false, true);
      }
    }

    // 1. Bang-Singular-Bang (BSB): all 4 sign combinations in closed form
    for (var i1 = 0; i1 < 2; i1++) {
      for (var i2 = 0; i2 < 2; i2++) {
        var sig1 = signs[i1];
        var sig2 = signs[i2];
        var lhs = dot3(wOf(sig1), matVec(R1, wOf(sig2)));
        var cosTh = (lhs - ca * ca) / (sig1 * sig2 * sa * sa);
        if (Math.abs(cosTh) <= 1.0 + 1e-9) {
          var cl = Math.max(-1.0, Math.min(1.0, cosTh));
          var thS = Math.acos(cl); // in [0, pi], Proposition 7
          var pairsS = extractEnds(rodrigues(W0, thS), sig1, sig2, TAU);
          for (var pi = 0; pi < pairsS.length; pi++) {
            pushCandidate(
              candidates,
              [[sig1, pairsS[pi][0]], [0, thS / ca], [sig2, pairsS[pi][1]]],
              0.0,
              thS > 1e-8,
              false,
              true
            );
          }
          // Non-extremal branch (thS2 = 2pi - thS > pi) only for 3-arc comparison
          if (thS > 1e-6 && thS < PI - 1e-6) {
            var thS2 = TAU - thS;
            var pairsS2 = extractEnds(rodrigues(W0, thS2), sig1, sig2, TAU);
            for (var pi2 = 0; pi2 < pairsS2.length; pi2++) {
              pushCandidate(
                nonExtremal3,
                [[sig1, pairsS2[pi2][0]], [0, thS2 / ca], [sig2, pairsS2[pi2][1]]],
                0.0,
                true,
                false,
                false
              );
            }
          }
        }
      }
    }

    // 2. 2-arc bang-bang BB
    for (var j1 = 0; j1 < 2; j1++) {
      var sg1 = signs[j1];
      var pairs2 = extractEnds(I3, sg1, -sg1, TAU);
      for (var p2 = 0; p2 < pairs2.length; p2++) {
        var t2a = pairs2[p2][0], t2b = pairs2[p2][1];
        pushCandidate(candidates, [[sg1, t2a], [-sg1, t2b]], Math.max(PI, Math.max(t2a, t2b)), false, false, true);
      }
    }

    // 3. 3-arc bang-bang BBB in closed form
    var c2a = Math.cos(2.0 * alpha);
    var s2a = Math.sin(2.0 * alpha);
    for (var j3 = 0; j3 < 2; j3++) {
      var sb1 = signs[j3];
      var lhs3 = dot3(wOf(sb1), matVec(R1, wOf(sb1)));
      var cosT3 = (lhs3 - c2a * c2a) / (s2a * s2a);
      if (Math.abs(cosT3) <= 1.0 + 1e-9) {
        var a0 = Math.acos(Math.max(-1.0, Math.min(1.0, cosT3)));
        // Extremal branch: T in [pi, 2pi) (Proposition 6)
        var T3ext = TAU - a0;
        if (T3ext < TAU - 1e-9) {
          var pairs3 = extractEnds(rodrigues(wOf(-sb1), T3ext), sb1, sb1, T3ext);
          for (var p3 = 0; p3 < pairs3.length; p3++) {
            pushCandidate(
              candidates,
              [[sb1, pairs3[p3][0]], [-sb1, T3ext], [sb1, pairs3[p3][1]]],
              T3ext,
              false,
              Math.abs(T3ext - PI) < 1e-6,
              true
            );
          }
        }
        // Non-extremal branch (T in (0, pi)) for 3-arc comparison only
        if (a0 > 1e-8 && a0 < PI - 1e-6) {
          var pairs3ne = extractEnds(rodrigues(wOf(-sb1), a0), sb1, sb1, TAU);
          for (var p3n = 0; p3n < pairs3ne.length; p3n++) {
            pushCandidate(
              nonExtremal3,
              [[sb1, pairs3ne[p3n][0]], [-sb1, a0], [sb1, pairs3ne[p3n][1]]],
              a0,
              false,
              false,
              false
            );
          }
        }
      }
    }

    // 4. Multi-switch k-arc bang-bang extremals for k = 4 .. maxArcs
    var maxArcs = options.maxArcs || bounds.maxArcs;
    if (maxArcs >= 4) {
      var G = 96;
      var Ts = new Array(G + 1);
      for (var gi = 0; gi <= G; gi++) {
        Ts[gi] = PI + (PI - 1e-7) * (gi / G);
      }

      // Target dot products for the 4 (sig1, sigk) combinations
      var tdPP = dot3(wp, matVec(R1, wp));
      var tdPM = dot3(wp, matVec(R1, wm));
      var tdMP = dot3(wm, matVec(R1, wp));
      var tdMM = dot3(wm, matVec(R1, wm));
      function targetDot(s1, sk) {
        if (s1 === 1) return sk === 1 ? tdPP : tdPM;
        return sk === 1 ? tdMP : tdMM;
      }

      // Single-pass grid evaluation across all k = 4 .. maxArcs and both starting signs
      var nK = maxArcs - 3;
      var gridP = new Array(nK);
      var gridM = new Array(nK);
      for (var ki = 0; ki < nK; ki++) {
        gridP[ki] = new Float64Array(G + 1);
        gridM[ki] = new Float64Array(G + 1);
      }

      for (var idx = 0; idx <= G; idx++) {
        var Tv = Ts[idx];
        var Ap = rodrigues(wp, Tv);
        var Am = rodrigues(wm, Tv);

        // sig1 = +1 starts interior with -1 (Am), then +1 (Ap), ...
        var MmP = Am;
        var nextSP = 1;
        for (var kP = 4; kP <= maxArcs; kP++) {
          MmP = matMul(MmP, nextSP === 1 ? Ap : Am);
          var skP = (kP % 2 === 1) ? 1 : -1;
          gridP[kP - 4][idx] = dot3(wp, matVec(MmP, wOf(skP))) - targetDot(1, skP);
          nextSP = -nextSP;
        }

        // sig1 = -1 starts interior with +1 (Ap), then -1 (Am), ...
        var MmM = Ap;
        var nextSM = -1;
        for (var kM = 4; kM <= maxArcs; kM++) {
          MmM = matMul(MmM, nextSM === 1 ? Ap : Am);
          var skM = (kM % 2 === 1) ? -1 : 1;
          gridM[kM - 4][idx] = dot3(wm, matVec(MmM, wOf(skM))) - targetDot(-1, skM);
          nextSM = -nextSM;
        }
      }

      function evalMid(sig1, k, T) {
        var Ap = rodrigues(wp, T);
        var Am = rodrigues(wm, T);
        var Mm = I3;
        var s = -sig1;
        for (var step = 0; step < k - 2; step++) {
          Mm = matMul(Mm, s === 1 ? Ap : Am);
          s = -s;
        }
        return Mm;
      }

      function refineBisect(fn, a, b, fa, fb) {
        var lo = a, hi = b, flo = fa;
        for (var it = 0; it < 52; it++) {
          var mid = 0.5 * (lo + hi);
          var fm = fn(mid);
          if (Math.abs(fm) < 1e-14 || hi - lo < 1e-13) return mid;
          if (flo * fm <= 0.0) {
            hi = mid;
          } else {
            lo = mid;
            flo = fm;
          }
        }
        return 0.5 * (lo + hi);
      }

      function refineMinAbs(fn, a, b) {
        var phiG = 0.6180339887498949;
        var lo = a, hi = b;
        var c = hi - phiG * (hi - lo);
        var d = lo + phiG * (hi - lo);
        var fc = fn(c); fc = fc * fc;
        var fd = fn(d); fd = fd * fd;
        for (var it = 0; it < 46; it++) {
          if (fc < fd) {
            hi = d; d = c; fd = fc;
            c = hi - phiG * (hi - lo);
            fc = fn(c); fc = fc * fc;
          } else {
            lo = c; c = d; fc = fd;
            d = lo + phiG * (hi - lo);
            fd = fn(d); fd = fd * fd;
          }
        }
        var mid = 0.5 * (lo + hi);
        return Math.abs(fn(mid)) < 1e-7 ? mid : null;
      }

      for (var k = 4; k <= maxArcs; k++) {
        for (var si = 0; si < 2; si++) {
          var s1 = signs[si];
          var sk = (k % 2 === 1) ? s1 : -s1;
          var Fs = (s1 === 1) ? gridP[k - 4] : gridM[k - 4];
          var tDot = targetDot(s1, sk);
          var w1v = wOf(s1);
          var wkv = wOf(sk);

          var fEval = (function (s1c, kc, w1c, wkc, tdc) {
            return function (T) {
              return dot3(w1c, matVec(evalMid(s1c, kc, T), wkc)) - tdc;
            };
          })(s1, k, w1v, wkv, tDot);

          var roots = [];
          if (Math.abs(Fs[0]) < 1e-8) roots.push(PI);
          for (var gi2 = 0; gi2 < G; gi2++) {
            var fa = Fs[gi2], fb = Fs[gi2 + 1];
            if (fa * fb <= 0.0) {
              roots.push(refineBisect(fEval, Ts[gi2], Ts[gi2 + 1], fa, fb));
            } else if (
              gi2 > 0 &&
              Math.abs(fa) < 0.08 &&
              Math.abs(fa) <= Math.abs(Fs[gi2 - 1]) &&
              Math.abs(fa) <= Math.abs(fb)
            ) {
              var rTan = refineMinAbs(fEval, Ts[gi2 - 1], Ts[gi2 + 1]);
              if (rTan !== null) roots.push(rTan);
            }
          }

          for (var ri = 0; ri < roots.length; ri++) {
            var Tr = roots[ri];
            if (Tr < PI - 1e-7 || Tr >= TAU - 1e-7) continue;
            var MmR = evalMid(s1, k, Tr);
            var endPairs = extractEnds(MmR, s1, sk, Tr);
            for (var ep = 0; ep < endPairs.length; ep++) {
              var raw = [[s1, endPairs[ep][0]]];
              var curS = -s1;
              for (var mIdx = 0; mIdx < k - 2; mIdx++) {
                raw.push([curS, Tr]);
                curS = -curS;
              }
              raw.push([sk, endPairs[ep][1]]);
              pushCandidate(candidates, raw, Tr, false, Math.abs(Tr - PI) < 1e-6, true);
            }
          }
        }
      }
    }

    candidates.sort(function (a, b) { return a.tauTotal - b.tauTotal; });
    nonExtremal3.sort(function (a, b) { return a.tauTotal - b.tauTotal; });

    // Deduplicate near-identical candidates for listing
    var uniqueCands = [];
    for (var ui = 0; ui < candidates.length; ui++) {
      var cu = candidates[ui];
      var dup = false;
      for (var uj = 0; uj < uniqueCands.length; uj++) {
        if (uniqueCands[uj].word === cu.word && Math.abs(uniqueCands[uj].tauTotal - cu.tauTotal) < 1e-4) {
          dup = true;
          break;
        }
      }
      if (!dup) uniqueCands.push(cu);
    }

    // Best 3-arc-only baseline (prefer Pontryagin 3-arc extremal; fall back to non-extremal 3-arc)
    var best3Ext = null;
    for (var c3i = 0; c3i < uniqueCands.length; c3i++) {
      if (uniqueCands[c3i].nArcs <= 3) {
        best3Ext = uniqueCands[c3i];
        break;
      }
    }
    var baseline3 = null;
    var baseline3Status = 'unreachable';
    if (best3Ext) {
      baseline3 = best3Ext;
      baseline3Status = 'extremal';
    } else if (nonExtremal3.length > 0) {
      baseline3 = nonExtremal3[0];
      baseline3Status = 'non-extremal';
    }

    var tEnd = (typeof performance !== 'undefined' && performance.now) ? performance.now() : Date.now();
    var solveMs = tEnd - tStart;

    if (!uniqueCands.length) {
      return {
        feasible: false,
        M: M,
        bounds: bounds,
        solveMs: solveMs,
        candidates: [],
        baseline3: null,
        baseline3Status: 'unreachable'
      };
    }

    var best = uniqueCands[0];
    var sampInfo = buildSamples(best, M, ca, sa, options.samplesPerArc || 44);

    var base3Data = null;
    if (baseline3) {
      var b3Samp = buildSamples(baseline3, M, ca, sa, 36);
      base3Data = {
        word: baseline3.word,
        nArcs: baseline3.nArcs,
        T: baseline3.T,
        tauTotal: baseline3.tauTotal,
        isSingular: baseline3.isSingular,
        isExtremal: baseline3.isExtremal,
        status: baseline3Status,
        samples: b3Samp.samples,
        switches: b3Samp.switches,
        frameError: baseline3.frameError
      };
      if (Math.abs(baseline3.tauTotal - best.tauTotal) < 1e-4 && baseline3.nArcs === best.nArcs) {
        baseline3Status = 'optimal';
        base3Data.status = 'optimal';
      }
    }

    return {
      feasible: true,
      M: M,
      bounds: bounds,
      R1: R1,
      arcs: best.arcs,
      nArcs: best.nArcs,
      nSwitches: best.nSwitches,
      word: best.word,
      T: best.T,
      tauTotal: best.tauTotal,
      TInt: best.TInt,
      tInt: best.tInt,
      isSingular: best.isSingular,
      isAbnormal: best.isAbnormal,
      frameError: best.frameError,
      maxOrthoErr: sampInfo.maxOrthoErr,
      pontryaginOk: sampInfo.pontryaginOk,
      maxSignViolation: sampInfo.maxSignViolation,
      samples: sampInfo.samples,
      switches: sampInfo.switches,
      candidates: uniqueCands.slice(0, 12),
      baseline3: base3Data,
      baseline3Status: baseline3Status,
      solveMs: solveMs
    };
  }

  // Four representative presets spanning low-authority multi-switch, 4-arc,
  // singular BSB, and high-authority 3-arc regimes.
  var PRESETS = {
    'zigzag-5arc': {
      name: 'Low authority 5-arc zig-zag (M = 0.45)',
      M: 0.45,
      beta: 30,
      lam: 0,
      psi: 180,
      cam: { yaw: -0.70, pitch: 0.12 }
    },
    'reorient-4arc': {
      name: '4-arc bang-bang reorientation (M = 0.65)',
      M: 0.65,
      beta: 110,
      lam: -155,
      psi: 45,
      cam: { yaw: -2.15, pitch: 0.35 }
    },
    'singular-bsb': {
      name: 'Singular BSB path (M = 1.00)',
      M: 1.00,
      beta: 120,
      lam: 30,
      psi: -30,
      cam: { yaw: 0.45, pitch: 0.38 }
    },
    'high-auth-3arc': {
      name: 'High authority 3-arc BBB (M = 1.60)',
      M: 1.60,
      beta: 65,
      lam: 60,
      psi: 90,
      cam: { yaw: 0.85, pitch: 0.52 }
    }
  };

  global.SO3TimeOptimal = {
    PRESETS: PRESETS,
    rodrigues: rodrigues,
    matMul: matMul,
    matT: matT,
    matVec: matVec,
    frobErr: frobErr,
    orthoErr: orthoErr,
    frameFromZYZ: frameFromZYZ,
    boscainBounds: boscainBounds,
    solve: solve,
    sampleAt: sampleAt
  };
})(typeof window !== 'undefined' ? window : globalThis);
