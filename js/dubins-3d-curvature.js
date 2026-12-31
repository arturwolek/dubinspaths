// 3D Dubins path with bounded curvature and pitch angle (Vana, Alves Neto,
// Faigl, and Macharet, ICRA 2020, doi:10.1109/ICRA40945.2020.9197084).
// Follows the authors' code, https://github.com/comrob/Dubins3D.jl, with each
// horizontal word optimized separately, a grid search over the radius
// multiplier, and pitch limits checked on both vertical arcs.
// Requires dubins-core.js and dubins-airplane.js (planar primitives).
//
// Notice for Dubins3D.jl (BSD 2-Clause License):
// Copyright (c) 2020, Petr Vana. All rights reserved.
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
// 1. Redistributions of source code must retain the above copyright notice,
// this list of conditions and the following disclaimer.
// 2. Redistributions in binary form must reproduce the above copyright notice,
// this list of conditions and the following disclaimer in the documentation
// and/or other materials provided with the distribution.
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

const Dubins3DCurvature = (() => {
  const TWO_PI = 2 * Math.PI;
  const { advance, SIGN } = DubinsAirplane;
  const CSC = ['LSL', 'RSR', 'LSR', 'RSL'];
  // radius multipliers: fine near 1 up to about 30, coarse up to 50000
  const GRID = Array.from({ length: 421 }, (_, i) => 1 + 1e-5 * Math.pow(3e6, i / 420))
    .concat(Array.from({ length: 65 }, (_, i) => 31 * Math.pow(1600, (i + 1) / 65)));

  function horizontalWords(p0, p1, r) {
    const out = DubinsAirplane.words(p0, p1, r);
    // Same planar pose with an altitude change: one full circle.
    if (Math.hypot(p1.x - p0.x, p1.y - p0.y) < 1e-9 && Math.abs(Math.sin((p1.th - p0.th) / 2)) < 1e-9)
      out.LLL = { segs: [['L', TWO_PI * r, r]], length: TWO_PI * r };
    return out;
  }

  // Shortest CSC path from (0, z0, g0) to (h, z1, g1) within the pitch limits.
  function vertical(z0, g0, h, z1, g1, rv, gmin, gmax) {
    const words = DubinsAirplane.words({ x: 0, y: z0, th: g0 }, { x: h, y: z1, th: g1 }, rv);
    let best = null;
    for (const w of CSC) {
      if (!words[w]) continue;
      const { segs, length } = words[w];
      const gs = g0 + SIGN[w[0]] * segs[0][1] / rv;   // straight segment
      const ge = gs + SIGN[w[2]] * segs[2][1] / rv;   // end, not wrapped
      if (gs < gmin - 1e-9 || gs > gmax + 1e-9 || Math.abs(ge - g1) > 1e-6) continue;
      if (!best || length < best.length) best = { word: w, segs, length };
    }
    return best;
  }

  // Path with horizontal radius m*rmin (m > 1). word = null selects the
  // shortest horizontal word. Returns null if the pitch limits are violated.
  function build(p0, p1, rmin, gmin, gmax, m, word) {
    const rh = m * rmin, rv = 1 / Math.sqrt(1 / (rmin * rmin) - 1 / (rh * rh));
    const options = horizontalWords(p0, p1, rh);
    if (word === null)
      word = Object.keys(options).reduce((a, b) => options[b].length < options[a].length ? b : a);
    const hw = options[word];
    if (!hw || hw.length <= 1e-9) return null;
    const v = vertical(p0.z, p0.pitch, hw.length, p1.z, p1.pitch, rv, gmin, gmax);
    if (!v) return null;
    return { word, vword: v.word, m, rh, rv, hsegs: hw.segs, horizontal: hw.length,
             vsegs: v.segs, length: v.length };
  }

  // Shortest path for one horizontal word over the radius multiplier.
  function optimise(p0, p1, rmin, gmin, gmax, word) {
    const at = m => build(p0, p1, rmin, gmin, gmax, m, word);
    const all = GRID.map(at);
    const found = [];
    all.forEach((c, i) => { if (c) found.push(i); });
    if (!found.length) return null;
    // minima often lie on a feasibility limit
    const edges = found.filter(i => i > 0 && i < GRID.length - 1 && !(all[i - 1] && all[i + 1]));
    found.sort((a, b) => all[a].length - all[b].length);
    let best = all[found[0]];
    for (const i of edges) {
      for (const j of [i - 1, i + 1]) { // bisect toward an infeasible neighbor
        if (all[j]) continue;
        let a = GRID[i], b = GRID[j];
        for (let k = 0; k < 40; k++) {
          const mid = (a + b) / 2, d = at(mid);
          if (d) { a = mid; if (d.length < best.length) best = d; } else b = mid;
        }
      }
    }
    for (const i of found.slice(0, 4).concat(edges)) {
      let c = all[i];
      let step = (GRID[Math.min(i + 1, GRID.length - 1)] - GRID[Math.max(i - 1, 0)]) / 2;
      while (Math.abs(step) > 1e-9) {
        const d = at(Math.max(1 + 1e-9, c.m + step));
        if (d && d.length < c.length - 1e-12) { c = d; step *= 2; } else step *= -0.5;
      }
      if (c.length < best.length) best = c;
    }
    return best;
  }

  // Local search of Dubins3D.jl over m with the shortest horizontal word.
  function referenceSearch(p0, p1, rmin, gmin, gmax) {
    const at = m => build(p0, p1, rmin, gmin, gmax, m, null);
    let m = 1, best = null;
    while (!best && m < 5000) { m *= 2; best = at(m); }
    if (!best) return null;
    let step = 0.1;
    while (Math.abs(step) > 1e-10) {
      const d = at(Math.max(1 + 1e-9, best.m + step));
      if (d && d.length < best.length) { best = d; step *= 2; } else step *= -0.1;
    }
    return best;
  }

  // Best path for each horizontal word, shortest first. p: {x, y, z, th, pitch}.
  function candidates(p0, p1, rmin, gmin, gmax) {
    if (Math.hypot(p1.x - p0.x, p1.y - p0.y) < 1e-9 && Math.abs(p1.z - p0.z) < 1e-9
        && Math.abs(Math.sin((p1.th - p0.th) / 2)) < 1e-9 && Math.abs(p1.pitch - p0.pitch) < 1e-9) {
      return [{ word: 'S', vword: 'S', m: 1, rh: rmin, rv: Infinity,
                hsegs: [['S', 0, rmin]], horizontal: 0, vsegs: [['S', 0, rmin]], length: 0 }];
    }
    const out = {};
    for (const w of ['LSL', 'RSR', 'LSR', 'RSL', 'RLR', 'LRL', 'LLL']) {
      const c = optimise(p0, p1, rmin, gmin, gmax, w);
      if (c) out[w] = c;
    }
    const ref = referenceSearch(p0, p1, rmin, gmin, gmax);
    if (ref && (!out[ref.word] || ref.length < out[ref.word].length)) out[ref.word] = ref;
    // Level flight needs no vertical curvature, so the radius can be rmin (m = 1).
    if (Math.max(Math.abs(p1.z - p0.z), Math.abs(p0.pitch), Math.abs(p1.pitch)) < 1e-9) {
      const options = horizontalWords(p0, p1, rmin);
      const word = Object.keys(options).reduce((a, b) => options[b].length < options[a].length ? b : a);
      const { segs, length: h } = options[word];
      if (h > 0) {
        // A shorter result would be round-off.
        for (const w of Object.keys(out)) if (out[w].length <= h) delete out[w];
        out[word] = { word, vword: 'S', m: 1, rh: rmin, rv: Infinity, hsegs: segs,
                      horizontal: h, vsegs: [['S', h, rmin]], length: h };
      }
    }
    return Object.values(out).sort((a, b) => a.length - b.length);
  }

  // Polyline of {x, y, z, th, pitch, s}; s is the horizontal distance traveled.
  function sample(p0, path, step) {
    const ends = [];
    let pose = p0, s = 0, i = 0;
    for (const [letter, length, r] of path.hsegs) {
      ends.push({ a: s, b: s + length, pose, letter, r });
      pose = advance(pose, letter, length, r);
      s += length;
    }
    let vpose = { x: 0, y: p0.z, th: p0.pitch };
    const pts = [{ x: p0.x, y: p0.y, z: p0.z, th: p0.th, pitch: p0.pitch, s: 0 }];
    for (const [letter, length, r] of path.vsegs) {
      const n = Math.max(1, Math.ceil(length / step));
      for (let j = 1; j <= n; j++) {
        const v = advance(vpose, letter, length * j / n, r);
        while (i < ends.length - 1 && v.x > ends[i].b) i++;
        const e = ends[i], q = advance(e.pose, e.letter, v.x - e.a, e.r);
        pts.push({ x: q.x, y: q.y, z: v.y, th: q.th, pitch: v.th, s: v.x });
      }
      vpose = advance(vpose, letter, length, r);
    }
    return pts;
  }

  // =========================================================================
  // Elementary clothoid-based 3D curve, ECb3D (L. Armesto, G. Vanegas, and
  // V. Girbes-Juan, JGCD, vol. 45, no. 12, pp. 2421-2431, 2022,
  // doi:10.2514/1.G006935). Curvature is continuous and the curvature and
  // torsion sharpness are bounded.
  // =========================================================================
  const Clothoid3D = (() => {
    // 16-point Gauss-Legendre nodes and weights on [0, 1]
    const GL_X = [
      0.005299532504175034, 0.027712488463383712, 0.06718439880608414, 0.12229779582249848,
      0.19106187779867812, 0.2709916111713863, 0.35919822461037054, 0.45249374508118125,
      0.5475062549188187, 0.6408017753896295, 0.7290083888286137, 0.8089381222013219,
      0.8777022041775015, 0.9328156011939159, 0.9722875115366163, 0.994700467495825,
    ];
    const GL_W = [
      0.013576229705877047, 0.031126761969323946, 0.04757925584124639, 0.062314485627766936,
      0.07479799440828837, 0.08457825969750127, 0.09130170752246179, 0.09472530522753425,
      0.09472530522753425, 0.09130170752246179, 0.08457825969750127, 0.07479799440828837,
      0.062314485627766936, 0.04757925584124639, 0.031126761969323946, 0.013576229705877047,
    ];

    function fresnel(s, sigma) {
      let C = 0, S = 0;
      const half = 0.5 * sigma;
      for (let i = 0; i < 16; i++) {
        const xi = s * GL_X[i];
        const ang = half * xi * xi;
        const w = s * GL_W[i];
        C += w * Math.cos(ang);
        S += w * Math.sin(ang);
      }
      return [C, S];
    }

    // Cb3D point, tangent, and exact 3D curvature (ENU: z up, gamma = +0.5*rho*s^2).
    function cb3dEval(s, mu, rho) {
      const [cRho, sRho] = fresnel(s, rho);
      const [cMu, sMu] = fresnel(cRho, mu);
      const gamma = 0.5 * rho * s * s;
      const psi = 0.5 * mu * cRho * cRho;
      const cg = Math.cos(gamma), sg = Math.sin(gamma);
      const cp = Math.cos(psi), sp = Math.sin(psi);
      const dGamma = rho * s;
      const dPsi = mu * cRho * cg;
      const kappa = Math.sqrt(dGamma * dGamma + cg * cg * dPsi * dPsi);
      return {
        p: [cMu, sMu, sRho],
        T: [cp * cg, sp * cg, sg],
        kappa,
      };
    }

    // Vector helpers
    const vAdd = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
    const vSub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
    const vScale = (a, s) => [a[0] * s, a[1] * s, a[2] * s];
    const vDot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    const vCross = (a, b) => [
      a[1] * b[2] - a[2] * b[1],
      a[2] * b[0] - a[0] * b[2],
      a[0] * b[1] - a[1] * b[0],
    ];
    const vNorm = (a) => Math.hypot(a[0], a[1], a[2]);
    const vUnit = (a) => {
      const n = vNorm(a);
      return n > 1e-12 ? [a[0] / n, a[1] / n, a[2] / n] : [1, 0, 0];
    };

    function poseTangent(p) {
      const cg = Math.cos(p.pitch);
      return [cg * Math.cos(p.th), cg * Math.sin(p.th), Math.sin(p.pitch)];
    }

    // Local orthonormal frame R0 = Rz(psi) * Ry(-gamma) with first column = u.
    function frameFromTangent(u) {
      const psi = Math.atan2(u[1], u[0]);
      const gamma = Math.asin(Math.max(-1, Math.min(1, u[2])));
      const cp = Math.cos(psi), sp = Math.sin(psi);
      const cg = Math.cos(gamma), sg = Math.sin(gamma);
      // Columns: e1 = u, e2 = (-sin psi, cos psi, 0), e3 = (-cos psi sin gamma, -sin psi sin gamma, cos gamma)
      return [
        [cp * cg, -sp, -cp * sg],
        [sp * cg,  cp, -sp * sg],
        [sg,        0,  cg],
      ];
    }

    function matMulVec(R, v) {
      return [
        R[0][0] * v[0] + R[0][1] * v[1] + R[0][2] * v[2],
        R[1][0] * v[0] + R[1][1] * v[1] + R[1][2] * v[2],
        R[2][0] * v[0] + R[2][1] * v[1] + R[2][2] * v[2],
      ];
    }

    function matTMulVec(R, v) {
      return [
        R[0][0] * v[0] + R[1][0] * v[1] + R[2][0] * v[2],
        R[0][1] * v[0] + R[1][1] * v[1] + R[2][1] * v[2],
        R[0][2] * v[0] + R[1][2] * v[1] + R[2][2] * v[2],
      ];
    }

    // Build an Armesto et al. (2022) ECb3D transition from unit tangent u to unit tangent v,
    // satisfying kappa(s) <= 1/rMin and |mu|, |rho| <= sigmaMax, with exact symmetric trim Ltrim.
    function buildECb3D(u, v, rMin, sigmaMax) {
      const d = Math.max(-1, Math.min(1, vDot(u, v)));
      const alpha = Math.acos(d);
      if (alpha < 1e-7) {
        return {
          u, v, alpha: 0, sHalf: 0, length: 0, mu: 0, rho: 0,
          disp: [0, 0, 0], lTrim: 0, kPeak: 0,
          R0: frameFromTangent(u), Tmid: [1, 0, 0], Cmid: [0, 0, 0],
          minPitch: Math.asin(Math.max(-1, Math.min(1, u[2]))),
          maxPitch: Math.asin(Math.max(-1, Math.min(1, u[2]))),
        };
      }
      if (alpha > Math.PI - 0.18) return null; // avoid near-180 single-ECb3D singularity

      const R0 = frameFromTangent(u);
      const tLoc = matTMulVec(R0, v);
      // Midpoint unit tangent T(sHalf) = (e_x + tLoc) / ||e_x + tLoc|| (Eqs. 19, 27-28)
      const exPlusT = [1 + tLoc[0], tLoc[1], tLoc[2]];
      const nBis = vNorm(exPlusT);
      if (nBis < 1e-6) return null;
      const Tmid = vScale(exPlusT, 1 / nBis);
      const gammaMid = Math.asin(Math.max(-1, Math.min(1, Tmid[2])));
      const psiMid = Math.atan2(Tmid[1], Tmid[0]);
      if (Math.abs(psiMid) > 1.48) return null;

      // Unit half-length sHalf = 1 parameters (Eqs. 4-5)
      const rho0 = 2 * gammaMid;
      const [c1] = fresnel(1, rho0);
      if (Math.abs(c1) < 1e-6) return null;
      const mu0 = (2 * psiMid) / (c1 * c1);

      // Compute exact peak curvature on unit half-curve [0, 1]
      let k0 = 0;
      for (let i = 1; i <= 16; i++) {
        const uu = i / 16;
        const ev = cb3dEval(uu, mu0, rho0);
        if (ev.kappa > k0) k0 = ev.kappa;
      }

      // Exact minimum half-length satisfying both curvature bound and sharpness bound (Lemma III.2)
      const sMinCurv = k0 * rMin;
      const sMinSharp = Math.sqrt(Math.max(Math.abs(mu0), Math.abs(rho0)) / Math.max(1e-6, sigmaMax));
      const sHalf = Math.max(sMinCurv, sMinSharp, 1e-6);
      const mu = mu0 / (sHalf * sHalf);
      const rho = rho0 / (sHalf * sHalf);

      const midEval = cb3dEval(sHalf, mu, rho);
      const Cmid = midEval.p;
      // Exact ECb3D endpoint: E(2*sHalf) = 2 * (Tmid . Cmid) * Tmid
      const projDist = 2 * vDot(Tmid, Cmid);
      if (projDist <= 1e-9) return null;
      const dispLoc = vScale(Tmid, projDist);
      const disp = matMulVec(R0, dispLoc);
      const lTrim = projDist / vNorm(vAdd(u, v));

      // Check pitch bounds densely along both primary and secondary halves
      let minPitch = Infinity, maxPitch = -Infinity;
      const nChk = 36;
      for (let i = 0; i <= 2 * nChk; i++) {
        const s = (2 * sHalf * i) / (2 * nChk);
        let Tw;
        if (s <= sHalf) {
          Tw = matMulVec(R0, cb3dEval(s, mu, rho).T);
        } else {
          const Tb = cb3dEval(s - 2 * sHalf, mu, rho).T;
          // R_Tmid(pi) * Tb = 2*(Tmid . Tb)*Tmid - Tb
          const Tsec = vSub(vScale(Tmid, 2 * vDot(Tmid, Tb)), Tb);
          Tw = matMulVec(R0, Tsec);
        }
        const pitch = Math.asin(Math.max(-1, Math.min(1, Tw[2])));
        if (pitch < minPitch) minPitch = pitch;
        if (pitch > maxPitch) maxPitch = pitch;
      }

      return {
        u, v, alpha, sHalf, length: 2 * sHalf, mu, rho,
        disp, lTrim, kPeak: k0 / sHalf,
        R0, Tmid, Cmid, minPitch, maxPitch,
      };
    }

    // Evaluate a single ECb3D segment at local arc length s in [0, 2*sHalf] starting at pStart.
    function evalECb3D(seg, pStart, s) {
      if (seg.sHalf <= 1e-12) {
        const pitch = Math.asin(Math.max(-1, Math.min(1, seg.u[2])));
        const th = Math.atan2(seg.u[1], seg.u[0]);
        return { p: pStart, T: seg.u, th, pitch, kappa: 0 };
      }
      const sc = Math.max(0, Math.min(2 * seg.sHalf, s));
      let pLoc, Tloc, kappa;
      if (sc <= seg.sHalf) {
        const ev = cb3dEval(sc, seg.mu, seg.rho);
        pLoc = ev.p; Tloc = ev.T; kappa = ev.kappa;
      } else {
        const sBack = sc - 2 * seg.sHalf;
        const ev = cb3dEval(sBack, seg.mu, seg.rho);
        const q = vAdd(ev.p, seg.Cmid);
        // R_Tmid(pi) * q + Cmid
        pLoc = vAdd(vSub(vScale(seg.Tmid, 2 * vDot(seg.Tmid, q)), q), seg.Cmid);
        Tloc = vSub(vScale(seg.Tmid, 2 * vDot(seg.Tmid, ev.T)), ev.T);
        kappa = ev.kappa;
      }
      const p = vAdd(pStart, matMulVec(seg.R0, pLoc));
      const T = matMulVec(seg.R0, Tloc);
      const pitch = Math.asin(Math.max(-1, Math.min(1, T[2])));
      const th = Math.atan2(T[1], T[0]);
      return { p, T, th, pitch, kappa };
    }

    // Heading and altitude manoeuvre of Armesto et al. (2022), Sec. V.C: two
    // ECb3D curves from level flight to level flight, joined at heading psi/2
    // and pitch thetaMax toward the altitude change z. Only sharpness is
    // bounded. Start at the origin, heading th0.
    function pair(th0, psi, pitchMid, sigma) {
      const dir = (th, g) => [Math.cos(g) * Math.cos(th), Math.cos(g) * Math.sin(th), Math.sin(g)];
      const u0 = dir(th0, 0), um = dir(th0 + psi / 2, pitchMid), u1 = dir(th0 + psi, 0);
      const a = buildECb3D(u0, um, 0, sigma), b = buildECb3D(um, u1, 0, sigma);
      return a && b ? { corners: [a, b], dz: a.disp[2] + b.disp[2] } : null;
    }

    function manoeuvre(th0, psi, z, sigmaMax, pitchMax) {
      if (Math.abs(psi) < 1e-9 && Math.abs(z) < 1e-9) return null;
      const sign = z >= 0 ? 1 : -1;
      const peakPitchOf = (mObj) => Math.max(
        Math.abs(mObj.corners[0].minPitch), Math.abs(mObj.corners[0].maxPitch),
        Math.abs(mObj.corners[1].minPitch), Math.abs(mObj.corners[1].maxPitch)
      );
      // Enforce strict pitch-angle compliance along both ECb3D curves (peak pitch can
      // slightly exceed junction pitchMid for large yaw changes; Lemma III.2 scaling
      // preserves peak pitch exactly).
      let safePitchCap = pitchMax;
      if (Math.abs(z) >= 1e-9) {
        const mTest = pair(th0, psi, sign * pitchMax, sigmaMax);
        if (!mTest) return null;
        if (peakPitchOf(mTest) > pitchMax + 1e-9) {
          let lo = 0, hi = pitchMax;
          for (let i = 0; i < 40; i++) {
            const mid = 0.5 * (lo + hi);
            const c = pair(th0, psi, sign * mid, sigmaMax);
            if (c && peakPitchOf(c) <= pitchMax - 1e-9) lo = mid; else hi = mid;
          }
          safePitchCap = lo;
        }
      }
      let pitchMid = Math.abs(z) < 1e-9 ? 0 : sign * safePitchCap;
      let m = pair(th0, psi, pitchMid, sigmaMax);
      if (!m) return null;
      const zMin = Math.abs(z) < 1e-9 ? null : Math.abs(m.dz);
      let scale = 1;
      if (zMin !== null && Math.abs(z) > zMin) {
        // Scaling property (Lemma III.2): lengths scale by z/zMin while preserving peak pitch.
        scale = Math.abs(z) / zMin;
        m = pair(th0, psi, pitchMid, sigmaMax / (scale * scale));
      } else if (zMin !== null) {
        let lo = 0, hi = safePitchCap;
        for (let i = 0; i < 60; i++) {
          const mid = (lo + hi) / 2, c = pair(th0, psi, sign * mid, sigmaMax);
          if (c && Math.abs(c.dz) < Math.abs(z)) lo = mid; else hi = mid;
        }
        pitchMid = sign * (lo + hi) / 2;
        m = pair(th0, psi, pitchMid, sigmaMax);
      }
      let p = [0, 0, 0];
      const pieces = m.corners.map(ec => {
        const piece = { kind: 'E', p0: p, ec, len: ec.length };
        p = vAdd(p, ec.disp);
        return piece;
      });
      const [a, b] = m.corners;
      return {
        pieces, end: p, zMin, scale, pitchMid,
        length: a.length + b.length,
        maxCurv: Math.max(a.kPeak, b.kPeak),
        maxMu: Math.max(Math.abs(a.mu), Math.abs(b.mu)),
        maxRho: Math.max(Math.abs(a.rho), Math.abs(b.rho)),
        minPitch: Math.min(a.minPitch, b.minPitch),
        maxPitch: Math.max(a.maxPitch, b.maxPitch),
      };
    }

    function sample(path, step = 0.05) {
      const pts = [];
      let sHoriz = 0, sTotal = 0;
      let prev = null;
      for (let pi = 0; pi < path.pieces.length; pi++) {
        const pc = path.pieces[pi];
        const n = Math.max(4, Math.ceil(pc.len / step));
        const i0 = pi === 0 ? 0 : 1;
        for (let i = i0; i <= n; i++) {
          const loc = (pc.len * i) / n;
          let pt;
          if (pc.kind === 'S') {
            const p = vAdd(pc.p0, vScale(pc.dir, loc));
            const pitch = Math.asin(Math.max(-1, Math.min(1, pc.dir[2])));
            const th = Math.atan2(pc.dir[1], pc.dir[0]);
            pt = { x: p[0], y: p[1], z: p[2], th, pitch, kappa: 0 };
          } else {
            const ev = evalECb3D(pc.ec, pc.p0, loc);
            pt = { x: ev.p[0], y: ev.p[1], z: ev.p[2], th: ev.th, pitch: ev.pitch, kappa: ev.kappa };
          }
          if (prev) {
            sHoriz += Math.hypot(pt.x - prev.x, pt.y - prev.y);
            sTotal += Math.hypot(pt.x - prev.x, pt.y - prev.y, pt.z - prev.z);
          }
          pt.s = sHoriz;
          pt.s3d = sTotal;
          pts.push(pt);
          prev = pt;
        }
      }
      return pts;
    }

    return {
      fresnel,
      cb3dEval,
      buildECb3D,
      manoeuvre,
      sample,
    };
  })();

  return { build, candidates, sample, Clothoid3D };
})();
