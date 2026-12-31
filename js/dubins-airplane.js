// Dubins airplane (Owen, Beard, and McLain, doi:10.1007/978-90-481-9707-1_120).
// Minimum turn radius in the horizontal plane, maximum flight path angle, and a
// constant flight path angle along each path. The altitude cases are organized
// as in OwenStateSpace of OMPL (https://github.com/ompl/ompl) by Mark Moll.
// Requires dubins-core.js.
// Parts that follow OMPL are under the BSD 3-Clause License:
// Copyright (c) 2024, Metron, Inc. All rights reserved.
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
// (1) redistributions of source code must retain the above copyright notice,
// this list of conditions and the following disclaimer; (2) redistributions in
// binary form must reproduce the above copyright notice, this list of
// conditions and the following disclaimer in the documentation and/or other
// materials provided with the distribution; (3) neither the name of Metron,
// Inc. nor the names of its contributors may be used to endorse or promote
// products derived from this software without specific prior written
// permission. THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND
// CONTRIBUTORS "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT
// NOT LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A
// PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR
// CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
// EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
// PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS;
// OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
// WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR
// OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF
// ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

const DubinsAirplane = (() => {
  const TWO_PI = 2 * Math.PI;
  const SIGN = { L: 1, S: 0, R: -1 };
  const mod2pi = DubinsCore.mod2pi;
  const total = segs => segs.reduce((a, s) => a + s[1], 0);

  // All feasible planar words: {word: {segs, length}}; segs are [letter, length, radius].
  function words(p0, p1, r) {
    const dx = p1.x - p0.x, dy = p1.y - p0.y, th = Math.atan2(dy, dx);
    const c = DubinsCore.candidates(mod2pi(p0.th - th), mod2pi(p1.th - th), Math.hypot(dx, dy) / r);
    const out = {};
    for (const w of Object.keys(c)) {
      const segs = c[w].map((v, i) =>
        [w[i], (w[i] !== 'S' && v > TWO_PI - 1e-9 ? 0 : v) * r, r]); // drop round-off circles
      out[w] = { segs, length: total(segs) };
    }
    return out;
  }

  function advance(p, letter, length, r) {
    const s = SIGN[letter];
    if (s === 0) return { x: p.x + length * Math.cos(p.th), y: p.y + length * Math.sin(p.th), th: p.th };
    const th = p.th + s * length / r;
    return { x: p.x + s * r * (Math.sin(th) - Math.sin(p.th)),
             y: p.y - s * r * (Math.cos(th) - Math.cos(p.th)), th };
  }

  // Pose from which an arc of angle phi ends at the goal pose.
  function backedUp(g, letter, phi, r) {
    const s = SIGN[letter], th = g.th - s * phi;
    return { x: g.x - s * r * (Math.sin(g.th) - Math.sin(th)),
             y: g.y + s * r * (Math.cos(g.th) - Math.cos(th)), th };
  }

  // Roots of f on a grid by bisection. Sign changes at jumps are rejected.
  function root(f, grid) {
    let a = grid[0], fa = f(a);
    for (let i = 1; i < grid.length; i++) {
      const b = grid[i], fb = f(b);
      if (fa !== null && fb !== null && (fa <= 0) !== (fb <= 0)) {
        let lo = a, hi = b, flo = fa;
        for (let k = 0; k < 60; k++) {
          const mid = (lo + hi) / 2, fm = f(mid);
          if (fm === null) break;
          if ((fm <= 0) === (flo <= 0)) { lo = mid; flo = fm; } else hi = mid;
        }
        for (const x of [lo, hi]) {
          const v = f(x);
          if (v !== null && Math.abs(v) < 1e-7) return x;
        }
      }
      a = b; fa = fb;
    }
    return null;
  }

  // Feasible candidate paths, shortest first. p: {x, y, z, th}.
  function candidates(p0, p1, rmin, gmax) {
    const dz = p1.z - p0.z, need = Math.abs(dz) / Math.tan(gmax);
    const base = words(p0, p1, rmin);
    const short = Object.keys(base).reduce((a, b) => base[b].length < base[a].length ? b : a);
    const lmin = base[short].length;
    const out = [];
    const add = (kind, word, segments, radius, place = '', turn = '') => {
      const h = total(segments);
      if (h * Math.tan(gmax) < Math.abs(dz) - 1e-6) return;
      out.push({ kind, word, segments, radius, place, turn, horizontal: h,
                 length: Math.hypot(h, dz), pitch: h > 0 ? Math.atan2(dz, h) : 0 });
    };

    for (const w in base) if (base[w].length >= need - 1e-9) add('Dubins word', w, base[w].segs, rmin);

    if (need > lmin) {
      const k = Math.floor((need - lmin) / (TWO_PI * rmin));
      for (const w in base) { // larger radius, with k full turns (high altitude)
        for (const kk of new Set([k, Math.max(k - 1, 0)])) {
          const f = r => {
            const c = words(p0, p1, r)[w];
            return c ? c.length + TWO_PI * kk * r - need : null;
          };
          let rhi = kk ? need / (TWO_PI * kk) * 1.01 : Math.max(need, 2 * rmin);
          rhi = Math.max(rhi, 1.01 * rmin);
          const r = root(f, Array.from({ length: 121 }, (_, i) => rmin * Math.pow(rhi / rmin, i / 120)));
          if (r === null) continue;
          const segs = words(p0, p1, r)[w].segs;
          if (kk === 0) { add('widened radius', w, segs, r); continue; }
          for (const turn of ['L', 'R']) {
            const helix = [[turn, TWO_PI * kk * r, r]];
            add('helix', w, helix.concat(segs), r, 'start', turn);
            add('helix', w, segs.concat(helix), r, 'end', turn);
          }
        }
      }
      if (k === 0) { // intermediate arc (medium altitude)
        const grid = Array.from({ length: 181 }, (_, i) => TWO_PI * i / 180);
        for (const place of ['start', 'end']) for (const turn of ['L', 'R']) for (const w in base) {
          const ends = phi => place === 'start'
            ? [advance(p0, turn, phi * rmin, rmin), p1] : [p0, backedUp(p1, turn, phi, rmin)];
          const g = phi => {
            const c = words(...ends(phi), rmin)[w];
            return c ? phi * rmin + c.length - need : null;
          };
          const phi = root(g, grid);
          if (phi === null) continue;
          const arc = [[turn, phi * rmin, rmin]], segs = words(...ends(phi), rmin)[w].segs;
          add('intermediate arc', w, place === 'start' ? arc.concat(segs) : segs.concat(arc), rmin, place, turn);
        }
      }
      // Always feasible: full turns at minimum radius and a reduced pitch.
      const n = Math.ceil((need - lmin) / (TWO_PI * rmin));
      add('full turns, reduced pitch', short, [['L', TWO_PI * n * rmin, rmin]].concat(base[short].segs),
          rmin, 'start', 'L');
    }

    // Ties: climb first (helix or arc at the start), descend last (at the end).
    const pref = dz >= 0 ? 'start' : 'end';
    const key = c => [Math.round(c.length * 1e6), c.place !== '' && c.place !== pref ? 1 : 0,
                      c.word !== short ? 1 : 0, c.radius];
    return out.sort((a, b) => {
      const u = key(a), v = key(b);
      for (let i = 0; i < 4; i++) if (u[i] !== v[i]) return u[i] - v[i];
      return 0;
    });
  }

  function lowerBound(p0, p1, rmin, gmax) {
    const lmin = Math.min(...Object.values(words(p0, p1, rmin)).map(w => w.length));
    const dz = Math.abs(p1.z - p0.z);
    return Math.max(Math.hypot(lmin, dz), dz / Math.sin(gmax));
  }

  // Polyline of {x, y, z, th, pitch, s}; s is the horizontal distance traveled.
  function sample(p0, path, step) {
    let pose = p0, s = 0;
    const k = Math.tan(path.pitch);
    const pts = [{ x: p0.x, y: p0.y, z: p0.z, th: p0.th, pitch: path.pitch, s: 0 }];
    for (const [letter, length, r] of path.segments) {
      const n = Math.max(1, Math.ceil(length / step));
      for (let i = 1; i <= n; i++) {
        const q = advance(pose, letter, length * i / n, r), d = s + length * i / n;
        pts.push({ x: q.x, y: q.y, z: p0.z + k * d, th: q.th, pitch: path.pitch, s: d });
      }
      pose = advance(pose, letter, length, r);
      s += length;
    }
    return pts;
  }

  // ---------------------------------------------------------------------------
  // Steep-terrain navigation with periodic safe loiter sets
  // Clean-room implementation from J. Lim, F. Achermann, R. Girod, N. Lawrance,
  // and R. Siegwart, "Safe low-altitude navigation in steep terrain with
  // fixed-wing aerial vehicles," IEEE RA-L, vol. 9, no. 5, pp. 4599-4606, 2024.
  // ---------------------------------------------------------------------------
  const Terrain = (() => {
    const PRESETS = {
      ridge: {
        id: 'ridge',
        name: 'Valley ridge',
        defaults: { x: 7.0, y: 0.5, z: 1.2, th0: 0, th1: 0, hmin: 0.5, hmax: 3.0 },
        domain: { xMin: -2.5, xMax: 9.5, yMin: -4.8, yMax: 5.4 },
        height(x, y) {
          const floor = -1.4 + 0.17 * x;
          const ridge = 3.4 * Math.exp(-Math.pow((x - 3.5) / 1.35, 2) - Math.pow((y + 0.3) / 2.6, 2));
          const spur = 1.6 * Math.exp(-Math.pow((x - 3.7) / 1.6, 2) - Math.pow((y - 5.2) / 1.8, 2));
          const wallS = 1.8 * Math.exp(-Math.pow((y + 5.6) / 1.8, 2));
          return floor + ridge + spur + wallS;
        }
      },
      canyon: {
        id: 'canyon',
        name: 'Canyon pass',
        defaults: { x: 7.4, y: 1.0, z: 1.4, th0: 0, th1: 0, hmin: 0.5, hmax: 3.0 },
        domain: { xMin: -2.5, xMax: 9.8, yMin: -4.2, yMax: 5.8 },
        height(x, y) {
          const floor = -1.35 + 0.18 * x;
          const envX = Math.exp(-Math.pow((x - 3.7) / 1.75, 2));
          const yPass = 2.8 * Math.exp(-Math.pow((x - 3.7) / 2.4, 2));
          const distFromPass = y - yPass;
          const canyonWall = 3.5 * envX * (1 - Math.exp(-Math.pow(distFromPass / 1.45, 2)));
          const passFloor = 0.35 * envX;
          return floor + passFloor + canyonWall;
        }
      },
      peak: {
        id: 'peak',
        name: 'Mountain peak',
        defaults: { x: 7.2, y: -0.4, z: 1.5, th0: 0, th1: 15, hmin: 0.5, hmax: 3.0 },
        domain: { xMin: -2.5, xMax: 9.6, yMin: -5.2, yMax: 4.8 },
        height(x, y) {
          const floor = -1.4 + 0.20 * x;
          const peak = 4.2 * Math.exp(-(Math.pow((x - 3.6) / 1.65, 2) + Math.pow((y + 0.2) / 1.75, 2)));
          const shoulder = 2.0 * Math.exp(-(Math.pow((x - 3.9) / 1.5, 2) + Math.pow((y - 2.6) / 1.3, 2)));
          const foothill = 1.0 * Math.exp(-(Math.pow((x - 2.5) / 1.8, 2) + Math.pow((y + 4.4) / 1.5, 2)));
          return floor + peak + shoulder + foothill;
        }
      }
    };

    function getPreset(id) {
      return PRESETS[id] || PRESETS.ridge;
    }

    // Evaluate a horizontal tangent loiter circle of radius r (left 'L' or right 'R')
    // around its full 360-degree perimeter for non-ICS safety.
    function evalLoiter(pose, turn, r, heightFn, hMin, hMax, nSamples = 120) {
      const s = SIGN[turn];
      const cx = pose.x - s * r * Math.sin(pose.th);
      const cy = pose.y + s * r * Math.cos(pose.th);
      const cz = pose.z;
      const phi0 = Math.atan2(pose.y - cy, pose.x - cx);
      let minClear = Infinity;
      let maxAgl = -Infinity;
      const pts = [];
      for (let i = 0; i <= nSamples; i++) {
        const ang = phi0 + s * TWO_PI * (i / nSamples);
        const x = cx + r * Math.cos(ang);
        const y = cy + r * Math.sin(ang);
        const zt = heightFn(x, y);
        const clear = cz - zt;
        if (clear < minClear) minClear = clear;
        if (clear > maxAgl) maxAgl = clear;
        const th = mod2pi(ang + s * Math.PI / 2);
        pts.push({ x, y, z: cz, th, zTerr: zt, clear });
      }
      const safe = minClear >= hMin - 1e-9 && maxAgl <= hMax + 1e-9;
      const margin = Math.min(minClear - hMin, hMax - maxAgl);
      return { turn, r, cx, cy, cz, phi0, minClear, maxAgl, safe, margin, pts };
    }

    function bestLoiter(pose, r, heightFn, hMin, hMax) {
      const left = evalLoiter(pose, 'L', r, heightFn, hMin, hMax);
      const right = evalLoiter(pose, 'R', r, heightFn, hMin, hMax);
      const best = left.margin >= right.margin ? left : right;
      return { best, left, right };
    }

    // Evaluate terrain clearance along a sampled polyline.
    function evalClearance(pts, heightFn, hMin, hMax) {
      let minClear = Infinity;
      let maxAgl = -Infinity;
      let minIdx = 0;
      let maxIdx = 0;
      let lowCount = 0;
      let highCount = 0;
      for (let i = 0; i < pts.length; i++) {
        const p = pts[i];
        const zt = heightFn(p.x, p.y);
        const clear = p.z - zt;
        p.zTerr = zt;
        p.clear = clear;
        p.inCorridor = clear >= hMin - 1e-9 && clear <= hMax + 1e-9;
        if (clear < minClear) { minClear = clear; minIdx = i; }
        if (clear > maxAgl) { maxAgl = clear; maxIdx = i; }
        if (clear < hMin - 1e-9) lowCount++;
        if (clear > hMax + 1e-9) highCount++;
      }
      return {
        minClear,
        maxAgl,
        minClearPt: pts[minIdx] || null,
        maxAglPt: pts[maxIdx] || null,
        lowCount,
        highCount,
        collides: lowCount > 0 || highCount > 0
      };
    }

    // Check if a single Dubins airplane edge from pose a to pose b stays strictly
    // inside [z_terr + hMin, z_terr + hMax]. Uses exact planar words + pitch bound.
    function buildSafeEdge(a, b, r, gmax, heightFn, hMin, hMax, checkStep, allowFull = false) {
      const dz = b.z - a.z;
      const absDz = Math.abs(dz);
      const need = absDz / Math.tan(gmax);
      const base = words(a, b, r);
      const list = Object.keys(base).map(w => ({
        word: w,
        segments: base[w].segs,
        horizontal: base[w].length,
        radius: r
      })).sort((u, v) => u.horizontal - v.horizontal);

      let cands = list.filter(c => c.horizontal >= need - 1e-9);
      if (allowFull && !cands.length) {
        cands = candidates(a, b, r, gmax).slice(0, 6);
      }

      const marginEps = 1e-4;
      for (const c of cands) {
        const h = c.horizontal;
        if (h < 1e-9) continue;
        const pitch = Math.atan2(dz, h);
        if (Math.abs(pitch) > gmax + 1e-9) continue;
        const k = Math.tan(pitch);
        let pose = { x: a.x, y: a.y, th: a.th };
        let s = 0;
        let ok = true;
        let minClear = Infinity;
        let maxAgl = -Infinity;
        // Check start point
        const c0 = a.z - heightFn(a.x, a.y);
        if (c0 < hMin + marginEps || c0 > hMax - marginEps) {
          if (c0 < hMin - 1e-9 || c0 > hMax + 1e-9) continue;
        }
        minClear = Math.min(minClear, c0);
        maxAgl = Math.max(maxAgl, c0);

        for (let si = 0; si < c.segments.length && ok; si++) {
          const [letter, len, rad] = c.segments[si];
          const n = Math.max(2, Math.ceil(len / checkStep));
          for (let i = 1; i <= n; i++) {
            const d = len * i / n;
            const q = advance(pose, letter, d, rad);
            const z = a.z + k * (s + d);
            const clear = z - heightFn(q.x, q.y);
            if (clear < hMin + marginEps || clear > hMax - marginEps) {
              ok = false;
              break;
            }
            if (clear < minClear) minClear = clear;
            if (clear > maxAgl) maxAgl = clear;
          }
          pose = advance(pose, letter, len, rad);
          s += len;
        }
        if (ok) {
          return {
            p0: { x: a.x, y: a.y, z: a.z, th: a.th },
            p1: { x: b.x, y: b.y, z: b.z, th: b.th },
            word: c.word,
            segments: c.segments,
            horizontal: h,
            length: Math.hypot(h, dz),
            pitch,
            minRadius: c.segments.reduce((m, seg) => seg[0] === 'S' ? m : Math.min(m, seg[2]), Infinity),
            minClear,
            maxAgl
          };
        }
      }
      return null;
    }

    // Build a level circular arc leg along a safe loiter circle.
    function buildLoiterArcLeg(poseStart, turn, r, arcAngle, heightFn) {
      const len = arcAngle * r;
      const qEnd = advance(poseStart, turn, len, r);
      return {
        p0: { x: poseStart.x, y: poseStart.y, z: poseStart.z, th: poseStart.th },
        p1: { x: qEnd.x, y: qEnd.y, z: poseStart.z, th: mod2pi(qEnd.th) },
        word: turn,
        segments: [[turn, len, r]],
        horizontal: len,
        length: len,
        pitch: 0,
        minRadius: r,
        isLoiter: true
      };
    }

    // Sample a multi-leg 3D Dubins airplane path into dense points with cumulative s.
    function sampleLegs(legs, step, heightFn, hMin, hMax) {
      if (!legs.length) return [];
      const pts = [];
      let sCum = 0;
      for (let li = 0; li < legs.length; li++) {
        const leg = legs[li];
        const k = Math.tan(leg.pitch);
        let pose = { x: leg.p0.x, y: leg.p0.y, th: leg.p0.th };
        let sLocal = 0;
        if (li === 0) {
          const zt = heightFn(pose.x, pose.y);
          pts.push({
            x: pose.x, y: pose.y, z: leg.p0.z, th: pose.th,
            pitch: leg.pitch, s: 0, zTerr: zt, clear: leg.p0.z - zt,
            inCorridor: (leg.p0.z - zt >= hMin - 1e-9) && (leg.p0.z - zt <= hMax + 1e-9)
          });
        }
        for (const [letter, len, rad] of leg.segments) {
          if (len <= 1e-12) continue;
          const n = Math.max(1, Math.ceil(len / step));
          for (let i = 1; i <= n; i++) {
            const d = len * i / n;
            const q = advance(pose, letter, d, rad);
            const z = leg.p0.z + k * (sLocal + d);
            const zt = heightFn(q.x, q.y);
            pts.push({
              x: q.x, y: q.y, z, th: q.th,
              pitch: leg.pitch, s: sCum + sLocal + d, zTerr: zt, clear: z - zt,
              inCorridor: (z - zt >= hMin - 1e-9) && (z - zt <= hMax + 1e-9)
            });
          }
          pose = advance(pose, letter, len, rad);
          sLocal += len;
        }
        sCum += leg.horizontal;
      }
      return pts;
    }

    // Dijkstra shortest path over lazy or precomputed directed edge list.
    function dijkstra(nNodes, adj, startIdx, goalIdx) {
      const dist = new Float64Array(nNodes);
      const prev = new Int32Array(nNodes);
      const prevEdge = new Array(nNodes).fill(null);
      const visited = new Uint8Array(nNodes);
      dist.fill(Infinity);
      prev.fill(-1);
      dist[startIdx] = 0;

      for (let iter = 0; iter < nNodes; iter++) {
        let u = -1;
        let bestD = Infinity;
        for (let i = 0; i < nNodes; i++) {
          if (!visited[i] && dist[i] < bestD) { bestD = dist[i]; u = i; }
        }
        if (u === -1 || u === goalIdx) break;
        visited[u] = 1;
        const edges = adj[u];
        for (let e = 0; e < edges.length; e++) {
          const item = edges[e];
          const nd = bestD + item.cost;
          if (nd < dist[item.to]) {
            dist[item.to] = nd;
            prev[item.to] = u;
            prevEdge[item.to] = item.leg;
          }
        }
      }
      if (!Number.isFinite(dist[goalIdx])) return null;
      const legs = [];
      let cur = goalIdx;
      while (cur !== startIdx && cur !== -1) {
        if (prevEdge[cur]) legs.push(prevEdge[cur]);
        cur = prev[cur];
      }
      legs.reverse();
      return { legs, length: dist[goalIdx] };
    }

    // Shortcut consecutive non-loiter legs whenever a single safe Dubins leg is shorter.
    function shortcutLegs(legs, r, gmax, heightFn, hMin, hMax, checkStep) {
      if (legs.length <= 1) return legs;
      const out = legs.slice();
      let improved = true;
      let guard = 0;
      while (improved && guard < 12) {
        improved = false;
        guard++;
        for (let i = 0; i < out.length - 1; i++) {
          for (let j = out.length - 1; j > i; j--) {
            // Preserve explicit loiter legs only if shortcut is not shorter
            const a = out[i].p0;
            const b = out[j].p1;
            let oldLen = 0;
            for (let k = i; k <= j; k++) oldLen += out[k].length;
            const direct = buildSafeEdge(a, b, r, gmax, heightFn, hMin, hMax, checkStep, false);
            if (direct && direct.length < oldLen - 1e-4) {
              out.splice(i, j - i + 1, direct);
              improved = true;
              break;
            }
          }
          if (improved) break;
        }
      }
      return out;
    }

    // Build and search a structured multi-waypoint 3D Dubins airplane roadmap
    // connecting start/goal safe loiter circles across the terrain corridor.
    function searchRoadmap(p0, p1, r, gmax, heightFn, hMin, hMax, startLoiters, goalLoiters, denseMode) {
      const checkStep = Math.min(0.14, Math.max(0.05, r / 8));
      const dx = p1.x - p0.x, dy = p1.y - p0.y;
      const distXY = Math.hypot(dx, dy);
      const baseAngle = distXY > 1e-6 ? Math.atan2(dy, dx) : p0.th;
      const ux = Math.cos(baseAngle), uy = Math.sin(baseAngle);
      const vx = -uy, vy = ux;
      const band = hMax - hMin;
      if (band <= 0.02) return null;

      // Nodes: 0 = p0, 1 = p1, followed by safe loiter exit/entry nodes and terrain waypoints.
      const nodes = [
        { x: p0.x, y: p0.y, z: p0.z, th: p0.th, kind: 'start', layer: -1 },
        { x: p1.x, y: p1.y, z: p1.z, th: p1.th, kind: 'goal', layer: 999 }
      ];
      const adj = [[], []];

      // Add safe start loiter circle exit poses (orbit along safe circle from p0)
      const nLoiter = denseMode ? 12 : 8;
      const startActive = [0];
      for (const lc of startLoiters) {
        if (!lc.safe) continue;
        for (let k = 1; k < nLoiter; k++) {
          const arcAng = TWO_PI * k / nLoiter;
          const leg = buildLoiterArcLeg(p0, lc.turn, r, arcAng, heightFn);
          const idx = nodes.length;
          nodes.push({ x: leg.p1.x, y: leg.p1.y, z: leg.p1.z, th: leg.p1.th, kind: 'start-loiter', layer: 0 });
          adj.push([]);
          adj[0].push({ to: idx, cost: leg.length, leg });
          startActive.push(idx);
        }
      }

      // Add safe goal loiter circle entry poses (arrive onto circle, orbit to p1)
      const goalActive = [1];
      for (const lc of goalLoiters) {
        if (!lc.safe) continue;
        for (let k = 1; k < nLoiter; k++) {
          const arcAng = TWO_PI * k / nLoiter;
          const back = backedUp(p1, lc.turn, arcAng, r);
          const entryPose = { x: back.x, y: back.y, z: p1.z, th: mod2pi(back.th) };
          const leg = buildLoiterArcLeg(entryPose, lc.turn, r, arcAng, heightFn);
          const idx = nodes.length;
          nodes.push({ x: entryPose.x, y: entryPose.y, z: entryPose.z, th: entryPose.th, kind: 'goal-loiter', layer: 998 });
          adj.push([]);
          adj[idx].push({ to: 1, cost: leg.length, leg });
          goalActive.push(idx);
        }
      }

      // Try direct safe edges between start set and goal set first!
      for (const si of startActive) {
        for (const gi of goalActive) {
          const direct = buildSafeEdge(nodes[si], nodes[gi], r, gmax, heightFn, hMin, hMax, checkStep, true);
          if (direct) adj[si].push({ to: gi, cost: direct.length, leg: direct });
        }
      }

      // Generate structured corridor + flanking waypoints inside [z_terr + hMin, z_terr + hMax]
      const span = Math.max(distXY, 4 * r);
      const tFracs = denseMode
        ? [-0.15, 0.08, 0.22, 0.36, 0.50, 0.64, 0.78, 0.92, 1.12]
        : [0.16, 0.34, 0.50, 0.66, 0.84];
      const latVals = denseMode
        ? [-5.2, -3.9, -2.7, -1.5, 0, 1.5, 2.7, 3.9, 5.2]
        : [-4.4, -3.1, -1.9, -0.8, 0.4, 1.7, 2.9, 4.2];
      const zFracs = denseMode ? [0.22, 0.50, 0.78] : [0.32, 0.68];

      const layers = [];
      for (let ti = 0; ti < tFracs.length; ti++) {
        const layerIndices = [];
        const along = tFracs[ti] * span;
        for (let li = 0; li < latVals.length; li++) {
          const lat = latVals[li];
          const wx = p0.x + along * ux + lat * vx;
          const wy = p0.y + along * uy + lat * vy;
          const zt = heightFn(wx, wy);
          const dirToGoal = Math.atan2(p1.y - wy, p1.x - wx);
          const dirFromStart = Math.atan2(wy - p0.y, wx - p0.x);
          // Blend headings smoothly along the detour curve
          const headings = [baseAngle];
          if (Math.abs(mod2pi(dirToGoal - baseAngle + Math.PI) - Math.PI) > 0.2) headings.push(dirToGoal);
          if (Math.abs(mod2pi(dirFromStart - baseAngle + Math.PI) - Math.PI) > 0.25 &&
              Math.abs(mod2pi(dirFromStart - dirToGoal + Math.PI) - Math.PI) > 0.2) {
            headings.push(dirFromStart);
          }
          if (denseMode) {
            headings.push(mod2pi(baseAngle + 0.85), mod2pi(baseAngle - 0.85));
          }
          for (let zi = 0; zi < zFracs.length; zi++) {
            const wz = zt + hMin + zFracs[zi] * band;
            for (let hi = 0; hi < headings.length; hi++) {
              const idx = nodes.length;
              nodes.push({ x: wx, y: wy, z: wz, th: mod2pi(headings[hi]), kind: 'wp', layer: ti + 1 });
              adj.push([]);
              layerIndices.push(idx);
            }
          }
        }
        layers.push(layerIndices);
      }

      const tanG = Math.tan(gmax);
      const maxEdgeDist = denseMode ? Math.max(6.0, 5.5 * r) : Math.max(5.2, 4.8 * r);
      const minEdgeDist = Math.max(0.6, 0.8 * r);

      function connectSets(fromList, toList, maxK, maxD) {
        for (let fi = 0; fi < fromList.length; fi++) {
          const u = fromList[fi];
          const nu = nodes[u];
          const cand = [];
          for (let ti = 0; ti < toList.length; ti++) {
            const v = toList[ti];
            if (u === v) continue;
            const nv = nodes[v];
            const d = Math.hypot(nv.x - nu.x, nv.y - nu.y);
            if (d < minEdgeDist || d > maxD) continue;
            const dz = Math.abs(nv.z - nu.z);
            if (dz > d * tanG * 1.15) continue;
            cand.push({ v, score: Math.hypot(d, dz) });
          }
          cand.sort((a, b) => a.score - b.score);
          const lim = Math.min(maxK, cand.length);
          for (let k = 0; k < lim; k++) {
            const v = cand[k].v;
            const leg = buildSafeEdge(nu, nodes[v], r, gmax, heightFn, hMin, hMax, checkStep, false);
            if (leg) adj[u].push({ to: v, cost: leg.length, leg });
          }
        }
      }

      // Connect start set into early layers
      const earlyLayers = layers.slice(0, Math.min(3, layers.length)).flat();
      connectSets(startActive, earlyLayers, denseMode ? 14 : 10, maxEdgeDist * 1.35);

      // Connect consecutive layers (and allow skipping 1 layer for cleaner arcs)
      for (let l = 0; l < layers.length - 1; l++) {
        const nextPool = layers[l + 1].concat(l + 2 < layers.length ? layers[l + 2] : []);
        connectSets(layers[l], nextPool, denseMode ? 10 : 7, maxEdgeDist);
      }

      // In dense mode also allow lateral connections within the same layer (for steep climbs / switchbacks)
      if (denseMode) {
        for (let l = 0; l < layers.length; l++) {
          connectSets(layers[l], layers[l], 4, maxEdgeDist * 0.9);
        }
      }

      // Connect late layers into goal set
      const lateLayers = layers.slice(Math.max(0, layers.length - 3)).flat();
      connectSets(lateLayers, goalActive, denseMode ? 10 : 8, maxEdgeDist * 1.35);

      const sol = dijkstra(nodes.length, adj, 0, 1);
      if (!sol) return null;

      const tightStep = Math.min(0.08, Math.max(0.03, r / 14));
      const trimmed = shortcutLegs(sol.legs, r, gmax, heightFn, hMin, hMax, tightStep);
      const totalLen = trimmed.reduce((acc, lg) => acc + lg.length, 0);
      const totalHoriz = trimmed.reduce((acc, lg) => acc + lg.horizontal, 0);
      return { legs: trimmed, length: totalLen, horizontal: totalHoriz, nodesEvaluated: nodes.length };
    }

    // Main terrain-aware planner entry point.
    function plan(p0, p1, r, gmax, presetId, hMin, hMax) {
      const preset = getPreset(presetId);
      const heightFn = preset.height;
      const startLoiterInfo = bestLoiter(p0, r, heightFn, hMin, hMax);
      const goalLoiterInfo = bestLoiter(p1, r, heightFn, hMin, hMax);

      // Unconstrained direct Dubins airplane baseline
      const directAll = candidates(p0, p1, r, gmax);
      const baselineCand = directAll[0];
      const baseStep = Math.min(0.08, Math.max(0.03, r / 18, baselineCand.horizontal / 1000));
      const baselinePts = sample(p0, baselineCand, baseStep);
      const baselineStats = evalClearance(baselinePts, heightFn, hMin, hMax);

      // Terrain-aware path search (fast pass, then dense fallback if needed)
      const startLoiters = [startLoiterInfo.left, startLoiterInfo.right];
      const goalLoiters = [goalLoiterInfo.left, goalLoiterInfo.right];
      let planned = searchRoadmap(p0, p1, r, gmax, heightFn, hMin, hMax, startLoiters, goalLoiters, false);
      if (!planned) {
        planned = searchRoadmap(p0, p1, r, gmax, heightFn, hMin, hMax, startLoiters, goalLoiters, true);
      }

      let safePts = null;
      let safeStats = null;
      let minRadiusUsed = r;
      let maxAbsPitch = 0;
      if (planned) {
        const sampleStep = Math.min(0.07, Math.max(0.025, r / 18, planned.horizontal / 1200));
        safePts = sampleLegs(planned.legs, sampleStep, heightFn, hMin, hMax);
        safeStats = evalClearance(safePts, heightFn, hMin, hMax);
        minRadiusUsed = planned.legs.reduce((m, lg) => Math.min(m, lg.minRadius), Infinity);
        maxAbsPitch = planned.legs.reduce((m, lg) => Math.max(m, Math.abs(lg.pitch)), 0);
      }

      const terminalSafe = startLoiterInfo.best.safe && goalLoiterInfo.best.safe;
      return {
        preset,
        hMin,
        hMax,
        startLoiter: startLoiterInfo.best,
        goalLoiter: goalLoiterInfo.best,
        startLoiterBoth: startLoiterInfo,
        goalLoiterBoth: goalLoiterInfo,
        terminalSafe,
        baseline: {
          candidate: baselineCand,
          points: baselinePts,
          stats: baselineStats
        },
        safePath: planned ? {
          legs: planned.legs,
          length: planned.length,
          horizontal: planned.horizontal,
          minRadius: Number.isFinite(minRadiusUsed) ? minRadiusUsed : r,
          maxAbsPitch,
          points: safePts,
          stats: safeStats,
          nodesEvaluated: planned.nodesEvaluated
        } : null
      };
    }

    return { PRESETS, getPreset, evalLoiter, bestLoiter, evalClearance, plan };
  })();

  return { words, advance, candidates, lowerBound, sample, SIGN, Terrain };
})();
