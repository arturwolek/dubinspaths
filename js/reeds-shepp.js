// Reeds-Shepp car (Reeds and Shepp, 1990, Sec. 8). The base formulas and their
// symmetry transformations are adapted from ReedsSheppStateSpace.cpp of the
// Open Motion Planning Library (OMPL), Copyright (c) 2010, Rice University,
// BSD 3-Clause License (https://ompl.kavrakilab.org/license.html).
//
// This is an unofficial port. The OMPL source file names Mark Moll as its author.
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
// * Neither the name of the Rice University nor the names of its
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
// A segment is [letter, s]; s is the signed arc length divided by the turning radius.
const ReedsShepp = (() => {
  const PI = Math.PI, ZERO = 1e-10;
  const mod = (a) => { a %= 2 * PI; if (a < -PI) a += 2 * PI; else if (a > PI) a -= 2 * PI; return a; };
  const polar = (x, y) => [Math.hypot(x, y), Math.atan2(y, x)];
  function tauOmega(u, v, xi, eta, phi) {
    const d = mod(u - v), a = Math.sin(u) - Math.sin(d), b = Math.cos(u) - Math.cos(d) - 1;
    const t1 = Math.atan2(eta * a - xi * b, xi * a + eta * b);
    const t2 = 2 * (Math.cos(d) - Math.cos(v) - Math.cos(u)) + 3;
    const tau = t2 < 0 ? mod(t1 + PI) : mod(t1);
    return [tau, mod(tau - u + v - phi)];
  }
  function f81(x, y, phi) {
    const [u, t] = polar(x - Math.sin(phi), y - 1 + Math.cos(phi)), v = mod(phi - t);
    return t >= -ZERO && v >= -ZERO ? [['L', t], ['S', u], ['L', v]] : null;
  }
  function f82(x, y, phi) {
    const [u1, t1] = polar(x + Math.sin(phi), y - 1 - Math.cos(phi));
    if (u1 * u1 < 4) return null;
    const u = Math.sqrt(u1 * u1 - 4), t = mod(t1 + Math.atan2(2, u)), v = mod(t - phi);
    return t >= -ZERO && v >= -ZERO ? [['L', t], ['S', u], ['R', v]] : null;
  }
  function f83(x, y, phi) {
    const [r, th] = polar(x - Math.sin(phi), y - 1 + Math.cos(phi));
    if (r > 4) return null;
    const u = -2 * Math.asin(r / 4), t = mod(th + u / 2 + PI), v = mod(phi - t + u);
    return t >= -ZERO && u <= ZERO ? [['L', t], ['R', u], ['L', v]] : null;
  }
  function f87(x, y, phi) {
    const xi = x + Math.sin(phi), eta = y - 1 - Math.cos(phi), rho = (2 + Math.hypot(xi, eta)) / 4;
    if (rho > 1) return null;
    const u = Math.acos(rho), [t, v] = tauOmega(u, -u, xi, eta, phi);
    return t >= -ZERO && v <= ZERO ? [['L', t], ['R', u], ['L', -u], ['R', v]] : null;
  }
  function f88(x, y, phi) {
    const xi = x + Math.sin(phi), eta = y - 1 - Math.cos(phi), rho = (20 - xi * xi - eta * eta) / 16;
    if (rho < 0 || rho > 1) return null;
    const u = -Math.acos(rho);
    if (u < -PI / 2) return null;
    const [t, v] = tauOmega(u, u, xi, eta, phi);
    return t >= -ZERO && v >= -ZERO ? [['L', t], ['R', u], ['L', u], ['R', v]] : null;
  }
  function f89(x, y, phi) {
    const [rho, th] = polar(x - Math.sin(phi), y - 1 + Math.cos(phi));
    if (rho < 2) return null;
    const r = Math.sqrt(rho * rho - 4), u = 2 - r, t = mod(th + Math.atan2(r, -2)), v = mod(phi - PI / 2 - t);
    return t >= -ZERO && u <= ZERO && v <= ZERO ? [['L', t], ['R', -PI / 2], ['S', u], ['L', v]] : null;
  }
  function f810(x, y, phi) {
    const xi = x + Math.sin(phi), eta = y - 1 - Math.cos(phi), [rho, t] = polar(-eta, xi);
    if (rho < 2) return null;
    const u = 2 - rho, v = mod(t + PI / 2 - phi);
    return t >= -ZERO && u <= ZERO && v <= ZERO ? [['L', t], ['R', -PI / 2], ['S', u], ['R', v]] : null;
  }
  function f811(x, y, phi) {
    const xi = x + Math.sin(phi), eta = y - 1 - Math.cos(phi), rho = Math.hypot(xi, eta);
    if (rho < 2) return null;
    const u = 4 - Math.sqrt(rho * rho - 4);
    if (u > ZERO) return null;
    const t = mod(Math.atan2((4 - u) * xi - 2 * eta, -2 * xi + (u - 4) * eta)), v = mod(t - phi);
    return t >= -ZERO && v >= -ZERO ? [['L', t], ['R', -PI / 2], ['S', u], ['L', -PI / 2], ['R', v]] : null;
  }
  const SWAP = { L: 'R', R: 'L', S: 'S' };
  // [formula, whether the reversed-order ("backwards") transformation applies]
  const FORMULAS = [[f81, false], [f82, false], [f83, true], [f87, false], [f88, false], [f89, true], [f810, true], [f811, false]];

  function end(segs) {
    let x = 0, y = 0, th = 0;
    for (const [l, s] of segs) {
      if (l === 'S') { x += s * Math.cos(th); y += s * Math.sin(th); }
      else {
        const k = l === 'L' ? 1 : -1;
        x += k * (Math.sin(th + k * s) - Math.sin(th));
        y -= k * (Math.cos(th + k * s) - Math.cos(th));
        th += k * s;
      }
    }
    return [x, y, th];
  }

  // All candidates, sorted by length: [{word, length, segs}].
  function candidates(start, goal, r) {
    const dx = goal.x - start.x, dy = goal.y - start.y, c = Math.cos(start.th), s = Math.sin(start.th);
    const x = (c * dx + s * dy) / r, y = (-s * dx + c * dy) / r, phi = mod(goal.th - start.th);
    const out = [], seen = new Set();
    for (const [f, hasBack] of FORMULAS) {
      for (const back of hasBack ? [false, true] : [false]) {
        const bx = back ? x * Math.cos(phi) + y * Math.sin(phi) : x;
        const by = back ? x * Math.sin(phi) - y * Math.cos(phi) : y;
        for (const flip of [1, -1]) {
          for (const refl of [1, -1]) {
            let segs = f(flip * bx, refl * by, flip * refl * phi);
            if (!segs) continue;
            segs = segs.map(([l, q]) => [refl > 0 ? l : SWAP[l], flip * q]);
            if (back) segs.reverse();
            segs = segs.filter(([, q]) => Math.abs(q) > 1e-9);
            const [ex, ey, eth] = end(segs);
            if (Math.hypot(ex - x, ey - y) > 1e-6 || Math.abs(mod(eth - phi)) > 1e-6) continue;
            const key = segs.map(([l, q]) => l + q.toFixed(7)).join();
            if (seen.has(key)) continue;
            seen.add(key);
            out.push({
              word: segs.map(([l, q]) => l + (q > 0 ? '+' : '-')).join(' '),
              length: r * segs.reduce((a, [, q]) => a + Math.abs(q), 0),
              segs,
            });
          }
        }
      }
    }
    return out.sort((a, b) => a.length - b.length);
  }

  function samplePath(start, segs, r, step = 0.04) {
    let { x, y, th } = start;
    const pts = [{ x, y, th }];
    for (const [l, s] of segs) {
      const n = Math.max(1, Math.ceil(Math.abs(s) * r / step)), d = s / n;
      for (let i = 0; i < n; i++) {
        if (l === 'S') { x += d * r * Math.cos(th); y += d * r * Math.sin(th); }
        else {
          const k = l === 'L' ? 1 : -1;
          x += k * r * (Math.sin(th + k * d) - Math.sin(th));
          y -= k * r * (Math.cos(th + k * d) - Math.cos(th));
          th += k * d;
        }
        pts.push({ x, y, th, rev: d < 0 });
      }
    }
    return pts;
  }

  // Exact O(1) closed-form optimal Reeds-Shepp path with a free final heading
  // (I. Ibrahim, W. Decre, and J. Swevers, IEEE Trans. Robotics, vol. 41,
  // pp. 2691-2708, 2025). Maps the goal into the first quadrant of the start
  // frame, classifies it into R1 (CS), R2 (CCS with pi/2 middle turn), or
  // R3 (CC with cusp), and maps segments and arrival heading back to world frame.
  function freeHeading(start, goal, r) {
    const dx = goal.x - start.x, dy = goal.y - start.y;
    const c = Math.cos(start.th), s = Math.sin(start.th);
    const x = (c * dx + s * dy) / r, y = (-s * dx + c * dy) / r;
    const flip = x < 0 ? -1 : 1, refl = y < 0 ? -1 : 1;
    const X = Math.abs(x), Y = Math.abs(y);
    const dL2m1 = X * X + Y * (Y - 2);
    const dR2m1 = X * X + Y * (Y + 2);
    let region, segs, phi;
    if (dL2m1 >= 0 && (X >= 1 || Y <= 1)) {
      region = 'R1';
      const U = dL2m1 > 4 * Number.EPSILON * (X * X + 2 * Y) ? Math.sqrt(dL2m1) : 0;
      const T = Math.atan2(Y - 1, X) + Math.atan2(1, U);
      segs = [['L', T], ['S', U]];
      phi = T;
    } else if (dR2m1 >= 4) {
      region = 'R2';
      const U = dR2m1 - 4 > 4 * Number.EPSILON * (dR2m1 + 4) ? Math.sqrt(dR2m1) - 2 : 0;
      const T = Math.max(0, Math.atan2(Y + 1, X) - Math.atan2(2 + U, 1));
      segs = [['R', -T], ['L', PI / 2], ['S', U]];
      phi = T + PI / 2;
    } else {
      region = 'R3';
      const dR = Math.hypot(X, Y + 1);
      const U = 2 * Math.asin(Math.min(1, Math.sqrt(Math.max(0, dR2m1) / 8)));
      const sinG2 = Math.sqrt(Math.max(0, (3 - dR) * Math.max(0, dR2m1) / (8 * dR * (dR + 1))));
      const gamma = 2 * Math.asin(Math.min(1, sinG2));
      const T = Math.max(0, gamma - Math.atan2(X, Y + 1));
      segs = [['R', -T], ['L', U]];
      phi = T + U;
    }
    segs = segs.map(([l, q]) => [refl > 0 ? l : SWAP[l], flip * q]).filter(([, q]) => Math.abs(q) > 1e-10);
    const localPhi = mod(flip * refl * phi);
    return {
      word: segs.map(([l, q]) => l + (q > 0 ? '+' : '-')).join(' '),
      length: r * segs.reduce((a, [, q]) => a + Math.abs(q), 0),
      segs,
      heading: mod(start.th + localPhi),
      region,
    };
  }

  // All feasible elementary free-heading Reeds-Shepp candidates (CS, CCS with
  // pi/2 middle turn, and CC with cusp across all four quadrant symmetries),
  // sorted by length with the exact O(1) Ibrahim et al. (2025) optimum first.
  function freeHeadingCandidates(start, goal, r) {
    const dx = goal.x - start.x, dy = goal.y - start.y;
    const c = Math.cos(start.th), s = Math.sin(start.th);
    const x = (c * dx + s * dy) / r, y = (-s * dx + c * dy) / r;
    const opt = freeHeading(start, goal, r);
    const out = [opt], seen = new Set([opt.segs.map(([l, q]) => l + q.toFixed(7)).join()]);
    const dist = Math.hypot(x, y), tol = Math.min(1e-6, 1e-2 * dist);
    const add = (rawSegs, rawPhi, flip, refl, region) => {
      const segs = rawSegs.map(([l, q]) => [refl > 0 ? l : SWAP[l], flip * q]).filter(([, q]) => Math.abs(q) > 1e-10);
      if (!segs.length && dist > 1e-10) return;
      const [ex, ey] = end(segs);
      if (Math.hypot(ex - x, ey - y) > tol) return;
      const length = r * segs.reduce((a, [, q]) => a + Math.abs(q), 0);
      if (length < opt.length - 1e-12 * Math.max(1, r)) return;
      const key = segs.map(([l, q]) => l + q.toFixed(7)).join();
      if (seen.has(key)) return;
      seen.add(key);
      out.push({
        word: segs.map(([l, q]) => l + (q > 0 ? '+' : '-')).join(' '),
        length,
        segs,
        heading: mod(start.th + mod(flip * refl * rawPhi)),
        region,
      });
    };
    const mod2pi = (a) => { const m = ((a % (2 * PI)) + 2 * PI) % (2 * PI); return m > 2 * PI - 1e-10 ? 0 : m; };
    for (const flip of [1, -1]) {
      for (const refl of [1, -1]) {
        const X = flip * x, Y = refl * y;
        const dL2m1 = X * X + Y * (Y - 2);
        const dR2m1 = X * X + Y * (Y + 2);
        if (dL2m1 >= -1e-12) {
          const U = dL2m1 > 4 * Number.EPSILON * (X * X + 2 * Math.abs(Y)) ? Math.sqrt(dL2m1) : 0;
          const T = mod2pi(Math.atan2(Y - 1, X) + Math.atan2(1, U));
          if (T <= PI + 1e-9) add([['L', T], ['S', U]], T, flip, refl, 'R1');
        }
        if (dR2m1 >= 4 - 1e-12) {
          const U = dR2m1 - 4 > 4 * Number.EPSILON * (Math.abs(dR2m1) + 4) ? Math.sqrt(dR2m1) - 2 : 0;
          const T = mod(Math.atan2(Y + 1, X) - Math.atan2(2 + U, 1));
          if (T >= -1e-10 && T <= PI / 2 + 1e-9) {
            const Tc = Math.max(0, T);
            add([['R', -Tc], ['L', PI / 2], ['S', U]], Tc + PI / 2, flip, refl, 'R2');
          }
        }
        const dR = Math.hypot(X, Y + 1);
        if (dR >= 1 - 1e-12 && dR <= 3 + 1e-12) {
          const U = 2 * Math.asin(Math.min(1, Math.sqrt(Math.max(0, dR2m1) / 8)));
          const sinG2 = Math.sqrt(Math.max(0, (3 - dR) * Math.max(0, dR2m1) / (8 * dR * (dR + 1))));
          const gamma = 2 * Math.asin(Math.min(1, sinG2));
          const T = mod(Math.atan2(Y + 1, X) + gamma - PI / 2);
          if (T >= -1e-10 && T <= PI / 2 + 1e-9 && U <= PI + 1e-9) {
            const Tc = Math.max(0, T);
            add([['R', -Tc], ['L', U]], Tc + U, flip, refl, 'R3');
          }
        }
      }
    }
    return out.sort((a, b) => (Math.abs(a.length - b.length) < 1e-12 ? (a === opt ? -1 : b === opt ? 1 : 0) : a.length - b.length));
  }

  return { candidates, freeHeading, freeHeadingCandidates, samplePath };
})();

window.Planners = window.Planners || {};
window.Planners['reeds-shepp'] = {
  label: 'Reeds-Shepp car',
  solutions(start, goal, r) {
    return ReedsShepp.candidates(start, goal, r)
      .map((c) => ({ word: c.word, cost: c.length, points: ReedsShepp.samplePath(start, c.segs, r) }));
  },
  freeHeadingSolutions(start, goal, r) {
    return ReedsShepp.freeHeadingCandidates(start, goal, r)
      .map((c) => ({ word: c.word, cost: c.length, heading: c.heading, region: c.region, points: ReedsShepp.samplePath(start, c.segs, r) }));
  },
};
