// 3D Dubins paths for a vehicle with a turn radius and a pitch limit.
// Algorithms 1 and 2 of M. Moll, "3D Dubins paths for underwater vehicles,"
// OCEANS 2024. Parts are adapted from ompl::base::VanaOwenStateSpace of the
// Open Motion Planning Library (https://github.com/ompl/ompl, commit ac1e5f33,
// BSD 3-clause license, Copyright (c) 2024, Metron, Inc., author Mark Moll).
// The planar Dubins candidates are those of dubins-core.js.
//
// This is an unofficial adaptation. License of the adapted source:
//
// Copyright (c) 2024, Metron, Inc.
// All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions
// are met:
//
// * Redistributions of source code must retain the above copyright
//   notice, this list of conditions and the following disclaimer.
// * Redistributions in binary form must reproduce the above
//   copyright notice, this list of conditions and the following
//   disclaimer in the documentation and/or other materials provided
//   with the distribution.
// * Neither the name of the Metron, Inc. nor the names of its
//   contributors may be used to endorse or promote products derived
//   from this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
// "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
// LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
// FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
// COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
// INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
// BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
// LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
// CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
// LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
// ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.
//
// State: {x, y, z, pitch, yaw}, angles in radians.

const VanaOwen = (() => {
  const TWO_PI = 2 * Math.PI;
  const WORDS = ['LSL', 'RSR', 'RSL', 'LSR', 'RLR', 'LRL'];
  const SIGN = { L: 1, S: 0, R: -1 };
  const MAX_ITER = 64;

  // Same snapping of angles near 0 and 2*pi as the OMPL Dubins solver.
  const snap = (a) => (TWO_PI - a < 5e-7 ? 0 : a);

  // Shortest planar Dubins path; segment parameters are in units of the radius.
  function dubins(a, b, r) {
    const dx = b.x - a.x, dy = b.y - a.y;
    const d = Math.hypot(dx, dy) / r;
    const th = Math.atan2(dy, dx);
    const alpha = DubinsCore.mod2pi(a.th - th), beta = DubinsCore.mod2pi(b.th - th);
    if (d < 1e-6 && Math.abs(alpha - beta) < 1e-6) return { word: 'LSL', p: [0, d, 0], len: d };
    const c = DubinsCore.candidates(alpha, beta, d);
    let best = null;
    for (const word of WORDS) {
      if (!c[word]) continue;
      const p = word[1] === 'S' ? [snap(c[word][0]), c[word][1], snap(c[word][2])] : c[word].map(snap);
      const len = p[0] + p[1] + p[2];
      if (!best || len < best.len) best = { word, p, len };
    }
    return best;
  }

  // Pose after traveling a distance s along a three-segment path of radius r.
  function along(a, path, r, s) {
    let x = a.x, y = a.y, th = a.th, left = s;
    for (let i = 0; i < 3 && left > 0; i++) {
      const v = Math.min(left, path.p[i] * r);
      left -= v;
      const g = SIGN[path.word[i]];
      if (g === 0) {
        x += v * Math.cos(th);
        y += v * Math.sin(th);
      } else {
        const next = th + g * v / r;
        x += g * r * (Math.sin(next) - Math.sin(th));
        y -= g * r * (Math.cos(next) - Math.cos(th));
        th = next;
      }
    }
    return { x, y, th };
  }

  // Constant-radius turn through the signed angle.
  function turn(a, r, angle) {
    const th = a.th + angle, rs = angle > 0 ? r : -r;
    return { x: a.x + rs * (Math.sin(th) - Math.sin(a.th)), y: a.y - rs * (Math.cos(th) - Math.cos(a.th)), th };
  }

  // Bisection on a bracket [a, b] with f(a) and f(b) of opposite sign.
  function bisect(f, a, b, fa) {
    for (let i = 0; i < 100; i++) {
      const m = 0.5 * (a + b);
      if (m === a || m === b) break;
      const fm = f(m);
      if (fm === 0) return m;
      if ((fm < 0) === (fa < 0)) { a = m; fa = fm; } else b = m;
    }
    return 0.5 * (a + b);
  }

  // True if the vertical path is turn-straight-turn and respects the pitch limits.
  function pitchOk(sz, pitch0, pitch1, lo, hi) {
    if (sz.word[1] !== 'S') return false;
    const straight = pitch0 + SIGN[sz.word[0]] * sz.p[0];
    if (straight < lo - 1e-9 || straight > hi + 1e-9) return false;
    const endPitch = straight + SIGN[sz.word[2]] * sz.p[2];
    return Math.abs(endPitch - pitch1) <= 1e-6;
  }

  // Smallest x in [a, b] at which the piecewise continuous function f reaches
  // zero: f is sampled, and each sign change is bisected until one is a root.
  function firstRoot(f, a, b, steps) {
    let x0 = a, f0 = f(a);
    for (let i = 1; i <= steps; i++) {
      const x1 = a + (b - a) * i / steps, f1 = f(x1);
      if ((f0 <= 0) !== (f1 <= 0)) {
        const x = bisect(f, x0, x1, f0);
        if (Math.abs(f(x)) < 1e-6) return x;
      }
      x0 = x1; f0 = f1;
    }
    return null;
  }

  const verticalRadius = (rho, R) => 1 / Math.sqrt(1 / (rho * rho) - 1 / (R * R));

  // Algorithm 2 (Vana-Owen decoupled): path for a horizontal turn radius R, or
  // null if none is found.
  function decoupled(from, to, R, cfg) {
    const { rho, lo, hi } = cfg;
    const q0 = { x: from.x, y: from.y, th: from.yaw }, q1 = { x: to.x, y: to.y, th: to.yaw };
    const dz = to.z - from.z;
    let xy = dubins(q0, q1, R);
    const base = { R, xy, phi: 0, turns: 0, from, to };
    const len = R * xy.len;
    const make = (path, sz, radiusV, endS) =>
      Object.assign(path, { rv: radiusV, sz, endS, length: radiusV * (sz.p[0] + sz.p[1] + sz.p[2]) });

    if (R <= rho) {   // edge case: only a straight line in the vertical plane
      const slope = Math.atan2(dz, len);
      if (Math.abs(slope - from.pitch) < 1e-8 && Math.abs(slope - to.pitch) < 1e-8 && slope >= lo && slope <= hi) {
        return Object.assign(base, { rv: 0, sz: { word: 'LSL', p: [0, 0, 0] }, endS: len, length: Math.hypot(len, dz) });
      }
      return null;
    }
    const rv = verticalRadius(rho, R);
    const s0 = { x: 0, y: from.z, th: from.pitch };
    const szTo = (s, radiusV) => dubins(s0, { x: s, y: to.z, th: to.pitch }, radiusV);

    let sz = szTo(len, rv);
    if (pitchOk(sz, from.pitch, to.pitch, lo, hi)) return make(base, sz, rv, len);   // low altitude

    const pitch = dz < 0 ? lo : hi, tanPitch = Math.tan(pitch);
    // Horizontal and vertical extent (s_turn, z_turn) of the two arcs that reach
    // the limiting pitch.
    const arcs = (radiusV) => {
      const a = turn(s0, radiusV, pitch - from.pitch);
      const b = turn({ x: 0, y: to.z, th: to.pitch + Math.PI }, radiusV, pitch - to.pitch);
      return { s: a.x - b.x, z: (a.y - from.z) + (to.z - b.y) };
    };
    const ext = arcs(rv);
    const zMax = (len - ext.s) * tanPitch + ext.z;   // Fig. 1

    if (Math.abs(zMax) + TWO_PI * R * Math.abs(tanPitch) <= Math.abs(dz)) {
      // High altitude: k helical turns, then a larger radius that meets the depth.
      const turns = Math.floor((Math.abs((dz - ext.z) / tanPitch) - len + ext.s) / (TWO_PI * R));
      if (turns < 1) return null;
      const fun = (r) => {
        const e = arcs(verticalRadius(rho, r));
        return (dubins(q0, q1, r).len * r + TWO_PI * turns * r - e.s) * tanPitch + e.z - dz;
      };
      const r = firstRoot(fun, R, 2 * R, 32);
      if (r === null) return null;
      const radiusV = verticalRadius(rho, r);
      xy = dubins(q0, q1, r);
      const endS = (xy.len + TWO_PI * turns) * r;
      sz = szTo(endS, radiusV);
      if (!pitchOk(sz, from.pitch, to.pitch, lo, hi)) return null;
      return make(Object.assign(base, { R: r, xy, turns }), sz, radiusV, endS);
    }

    // Medium altitude: an initial turn through phi lengthens the horizontal path
    // to the length required by the depth change.
    const sNeed = ext.s + (dz - ext.z) / tanPitch + 1e-7;
    let phi = null;
    for (const sign of [1, -1]) {
      const f = (a) => (a + dubins(turn(q0, R, sign * a), q1, R).len) * R - sNeed;
      const a = firstRoot(f, 0, TWO_PI, 64);
      if (a !== null && (phi === null || a < Math.abs(phi))) phi = sign * a;
    }
    if (phi === null) return null;
    const xyMed = dubins(turn(q0, R, phi), q1, R);
    const endS = (xyMed.len + Math.abs(phi)) * R;
    sz = szTo(endS, rv);
    if (!pitchOk(sz, from.pitch, to.pitch, lo, hi)) return null;
    return make(Object.assign(base, { xy: xyMed, phi }), sz, rv, endS);
  }

  // Algorithm 1: local search over the horizontal turn radius.
  // opts: {rho, maxPitch, optimize: true}
  function solve(from, to, opts = {}) {
    const rho = opts.rho || 1, gmax = opts.maxPitch || Math.PI / 6;
    const cfg = { rho, lo: -gmax, hi: gmax };
    let mult = 1, iter = 0, path = null;
    do { mult *= 2; path = decoupled(from, to, rho * mult, cfg); } while (!path && ++iter < MAX_ITER / 2);
    if (!path) return null;
    let step = opts.optimize === false ? 0 : 0.1;
    while (Math.abs(step) > 1e-6) {
      const m2 = Math.max(1, mult + step);
      const p2 = m2 === mult ? null : decoupled(from, to, rho * m2, cfg);
      if (p2 && p2.length < path.length) { mult = m2; path = p2; step *= 2; }
      else step *= -0.1;
    }
    path.rho = rho;
    path.category = path.phi === 0 ? (path.turns === 0 ? 'low' : 'high') : 'medium';
    path.horizontalLength = Math.abs(path.phi) * path.R + TWO_PI * path.turns * path.R + path.xy.len * path.R;
    return path;
  }

  // Horizontal position after a horizontal distance h.
  function horizontalAt(path, h) {
    const q0 = { x: path.from.x, y: path.from.y, th: path.from.yaw };
    const lead = path.phi !== 0 ? Math.abs(path.phi) * path.R : TWO_PI * path.turns * path.R;
    const sign = path.phi < 0 ? -1 : 1;
    if (h <= lead) return turn(q0, path.R, sign * h / path.R);
    return along(turn(q0, path.R, path.phi), path.xy, path.R, h - lead);
  }

  // States {x, y, z, pitch, yaw, s} at n+1 points; s is the horizontal distance.
  // Horizontal progress is synchronized with v.x so ds/dl = cos(pitch) holds.
  function sample(path, n = 400) {
    const s0 = { x: 0, y: path.from.z, th: path.from.pitch };
    const szLen = path.rv * (path.sz.p[0] + path.sz.p[1] + path.sz.p[2]);
    const out = [];
    for (let i = 0; i <= n; i++) {
      const t = i / n;
      const v = path.rv > 0 ? along(s0, path.sz, path.rv, t * szLen) : { x: t * path.endS, y: path.from.z + t * (path.to.z - path.from.z), th: path.from.pitch };
      const s = Math.max(0, Math.min(path.horizontalLength, v.x));
      const h = horizontalAt(path, s);
      out.push({ x: h.x, y: h.y, z: v.y, pitch: Math.atan2(Math.sin(v.th), Math.cos(v.th)), yaw: h.th, s });
    }
    return out;
  }

  return { solve, sample, dubins, decoupled };
})();
