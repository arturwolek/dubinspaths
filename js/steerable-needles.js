// Resolution-complete (RCS) and resolution-optimal (RCS*) open-loop 3D motion
// planner for bevel-tip steerable needles in SE(3).
// Implements exact circular-arc SE(3) kinematics, exact arc-to-sphere obstacle
// clearance, multi-resolution (dl, dtheta) primitive refinement, cost-aware
// duplicate detection, lookahead rank ordering, and exact analytical terminal
// connectors (single-arc, Dubins CS, and fixed-curvature 2-arc CC).
// Pure ASCII only.

(function (root, factory) {
  if (typeof module === 'object' && module.exports) {
    module.exports = factory();
  } else {
    root.SteerableNeedles = factory();
  }
}(typeof self !== 'undefined' ? self : this, function () {
  'use strict';

  var EPS = 1e-12;
  var TWO_PI = 2 * Math.PI;

  // --- Vector helpers ---
  function vAdd(a, b) { return [a[0] + b[0], a[1] + b[1], a[2] + b[2]]; }
  function vSub(a, b) { return [a[0] - b[0], a[1] - b[1], a[2] - b[2]]; }
  function vScale(a, s) { return [a[0] * s, a[1] * s, a[2] * s]; }
  function vDot(a, b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
  function vCross(a, b) {
    return [
      a[1] * b[2] - a[2] * b[1],
      a[2] * b[0] - a[0] * b[2],
      a[0] * b[1] - a[1] * b[0]
    ];
  }
  function vNorm(a) { return Math.sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]); }
  function vDist(a, b) {
    var dx = a[0] - b[0], dy = a[1] - b[1], dz = a[2] - b[2];
    return Math.sqrt(dx * dx + dy * dy + dz * dz);
  }
  function vUnit(a) {
    var n = vNorm(a);
    return n > EPS ? [a[0] / n, a[1] / n, a[2] / n] : [1, 0, 0];
  }
  function clamp(v, lo, hi) { return v < lo ? lo : (v > hi ? hi : v); }
  function wrapPi(a) {
    var r = ((a + Math.PI) % TWO_PI + TWO_PI) % TWO_PI - Math.PI;
    return r <= -Math.PI ? Math.PI : r;
  }

  // Re-orthonormalize a right-handed SE(3) frame (ex, ey, ez) with ez = tangent.
  function orthoPose(p, ex, ey, ez) {
    var z = vUnit(ez);
    var dotXZ = vDot(ex, z);
    var xRaw = [ex[0] - dotXZ * z[0], ex[1] - dotXZ * z[1], ex[2] - dotXZ * z[2]];
    var x = vUnit(xRaw);
    var y = vCross(z, x);
    return { p: [p[0], p[1], p[2]], ex: x, ey: y, ez: z };
  }

  // Build default initial pose at origin pointing along +x (ez = +x, ex = +z, ey = -y).
  function makeStartPose(pos, tangentDir) {
    var p = pos ? [pos[0], pos[1], pos[2]] : [0, 0, 0];
    var ez = tangentDir ? vUnit(tangentDir) : [1, 0, 0];
    var ref = Math.abs(ez[2]) < 0.9 ? [0, 0, 1] : [0, 1, 0];
    var dotRZ = vDot(ref, ez);
    var ex = vUnit([ref[0] - dotRZ * ez[0], ref[1] - dotRZ * ez[1], ref[2] - dotRZ * ez[2]]);
    var ey = vCross(ez, ex);
    return { p: p, ex: ex, ey: ey, ez: ez };
  }

  // Exact SE(3) propagation along circular-arc motion primitive M = { kappa, len, theta }.
  // First rolls frame around ez by theta, then advances by arc length s along
  // curvature kappa in the (ez, u) plane where u = cos(theta)*ex + sin(theta)*ey.
  function propagateAt(pose, kappa, s, theta) {
    var ct = Math.cos(theta);
    var st = Math.sin(theta);
    var ex = pose.ex, ey = pose.ey, ez = pose.ez, p = pose.p;
    var u = [
      ct * ex[0] + st * ey[0],
      ct * ex[1] + st * ey[1],
      ct * ex[2] + st * ey[2]
    ];
    var b = [
      -st * ex[0] + ct * ey[0],
      -st * ex[1] + ct * ey[1],
      -st * ex[2] + ct * ey[2]
    ];

    if (kappa <= 1e-11 || s <= 1e-12) {
      return {
        p: [p[0] + s * ez[0], p[1] + s * ez[1], p[2] + s * ez[2]],
        ex: u,
        ey: b,
        ez: [ez[0], ez[1], ez[2]]
      };
    }

    var r = 1.0 / kappa;
    var phi = kappa * s;
    var cp = Math.cos(phi);
    var sp = Math.sin(phi);
    var aT = r * sp;
    var aU = r * (1.0 - cp);

    var np = [
      p[0] + aT * ez[0] + aU * u[0],
      p[1] + aT * ez[1] + aU * u[1],
      p[2] + aT * ez[2] + aU * u[2]
    ];
    var nez = [
      cp * ez[0] + sp * u[0],
      cp * ez[1] + sp * u[1],
      cp * ez[2] + sp * u[2]
    ];
    var nex = [
      cp * u[0] - sp * ez[0],
      cp * u[1] - sp * ez[1],
      cp * u[2] - sp * ez[2]
    ];
    return orthoPose(np, nex, b, nez);
  }

  function propagatePrimitive(pose, prim) {
    return propagateAt(pose, prim.kappa, prim.len, prim.theta);
  }

  // Exact analytical minimum clearance from a circular-arc (or straight) primitive
  // to a list of spherical obstacles { c: [x,y,z], r }.
  // Returns { minSurfaceDist, collision } where minSurfaceDist = min_k (dist(arc, c_k) - r_k).
  function primitiveClearance(pose, prim, obstacles, clearancePad) {
    var minSurf = Infinity;
    var nObs = obstacles.length;
    if (nObs === 0) return { minSurfaceDist: Infinity, collision: false };

    var len = prim.len;
    var kappa = prim.kappa;
    var theta = prim.theta;
    var p = pose.p;
    var ez = pose.ez;

    if (kappa <= 1e-11) {
      // Exact point-to-segment distance.
      for (var i = 0; i < nObs; i++) {
        var obs = obstacles[i];
        var dx = obs.c[0] - p[0];
        var dy = obs.c[1] - p[1];
        var dz = obs.c[2] - p[2];
        var proj = clamp(dx * ez[0] + dy * ez[1] + dz * ez[2], 0, len);
        var rx = dx - proj * ez[0];
        var ry = dy - proj * ez[1];
        var rz = dz - proj * ez[2];
        var surf = Math.sqrt(rx * rx + ry * ry + rz * rz) - obs.r;
        if (surf < minSurf) minSurf = surf;
        if (surf < clearancePad - 1e-9) {
          return { minSurfaceDist: surf, collision: true };
        }
      }
      return { minSurfaceDist: minSurf, collision: false };
    }

    // Exact point-to-3D-circular-arc distance.
    var ct = Math.cos(theta);
    var st = Math.sin(theta);
    var ex = pose.ex, ey = pose.ey;
    var u = [
      ct * ex[0] + st * ey[0],
      ct * ex[1] + st * ey[1],
      ct * ex[2] + st * ey[2]
    ];
    var b = [
      -st * ex[0] + ct * ey[0],
      -st * ex[1] + ct * ey[1],
      -st * ex[2] + ct * ey[2]
    ];
    var r = 1.0 / kappa;
    var maxPhi = kappa * len;
    var cx = p[0] + r * u[0];
    var cy = p[1] + r * u[1];
    var cz = p[2] + r * u[2];
    var cosMax = Math.cos(maxPhi);
    var sinMax = Math.sin(maxPhi);

    for (var j = 0; j < nObs; j++) {
      var o = obstacles[j];
      var wx = o.c[0] - cx;
      var wy = o.c[1] - cy;
      var wz = o.c[2] - cz;
      var wu = wx * u[0] + wy * u[1] + wz * u[2];
      var wt = wx * ez[0] + wy * ez[1] + wz * ez[2];
      var wb = wx * b[0] + wy * b[1] + wz * b[2];
      var base = wb * wb + r * r + wu * wu + wt * wt;

      // Candidate 1: phi = 0 -> dot = -wu
      var bestDot = -wu;
      // Candidate 2: phi = maxPhi -> dot = -wu * cosMax + wt * sinMax
      var endDot = -wu * cosMax + wt * sinMax;
      if (endDot > bestDot) bestDot = endDot;
      // Candidate 3: interior stationary point phi* = atan2(wt, -wu) in (0, maxPhi)
      var magPlane = Math.sqrt(wu * wu + wt * wt);
      if (magPlane > 1e-12) {
        var phiStar = Math.atan2(wt, -wu);
        if (phiStar < 0) phiStar += TWO_PI;
        if (phiStar > 0 && phiStar < maxPhi) {
          if (magPlane > bestDot) bestDot = magPlane;
        }
      }
      var d2 = Math.max(0, base - 2 * r * bestDot);
      var surfD = Math.sqrt(d2) - o.r;
      if (surfD < minSurf) minSurf = surfD;
      if (surfD < clearancePad - 1e-9) {
        return { minSurfaceDist: surfD, collision: true };
      }
    }
    return { minSurfaceDist: minSurf, collision: false };
  }

  // Evaluate configuration-based cost integral along a primitive.
  // costType: 'length' -> c(x) = 1
  // costType: 'clearance' -> c(x) = 1 + w / max(cl(x), cFloor) (well-behaved bounded cost)
  function primitiveCost(pose, prim, obstacles, clearancePad, costType) {
    if (costType !== 'clearance' || obstacles.length === 0) {
      return prim.len;
    }
    var nSteps = Math.max(2, Math.ceil(prim.len / 2.5));
    var ds = prim.len / nSteps;
    var total = 0;
    var weight = 14.0;
    var floor = 0.8;
    for (var k = 0; k < nSteps; k++) {
      var sMid = (k + 0.5) * ds;
      var st = propagateAt(pose, prim.kappa, sMid, prim.theta);
      var minCl = Infinity;
      for (var i = 0; i < obstacles.length; i++) {
        var d = vDist(st.p, obstacles[i].c) - obstacles[i].r - clearancePad;
        if (d < minCl) minCl = d;
      }
      var cl = Math.max(floor, minCl);
      total += (1.0 + weight / cl) * ds;
    }
    return total;
  }

  // Project goal into the pose's curving plane: returns { x, y, dist, theta }.
  function goalInCurvingPlane(pose, goal) {
    var d = vSub(goal, pose.p);
    var dist = vNorm(d);
    var y = vDot(d, pose.ez);
    var perp = [
      d[0] - y * pose.ez[0],
      d[1] - y * pose.ez[1],
      d[2] - y * pose.ez[2]
    ];
    var x = vNorm(perp);
    var theta = 0;
    if (x > 1e-10) {
      var ux = perp[0] / x, uy = perp[1] / x, uz = perp[2] / x;
      theta = Math.atan2(
        ux * pose.ey[0] + uy * pose.ey[1] + uz * pose.ey[2],
        ux * pose.ex[0] + uy * pose.ex[1] + uz * pose.ex[2]
      );
    }
    return { x: x, y: y, dist: dist, theta: theta };
  }

  // Trumpet reachability check (Fu et al. IJRR 2023, Sec. 4.3.1).
  function isGoalReachable(pose, goal, rMin, tau, remainingLen) {
    var g = goalInCurvingPlane(pose, goal);
    if (g.dist <= tau) return true;
    if (g.dist - tau > remainingLen) return false;
    if (g.y < -tau) return false;
    if (g.y >= 0) {
      var distToCenter = Math.hypot(g.x - rMin, g.y);
      if (distToCenter < rMin - tau) return false;
    } else {
      // Slightly behind plane (within tau): only reachable if close to origin.
      if (g.x > tau) return false;
    }
    return true;
  }

  // Exact admissible Dubins CS lower-bound heuristic for length to goal sphere.
  function dubinsHeuristic(pose, goal, rMin, tau) {
    var g = goalInCurvingPlane(pose, goal);
    if (g.dist <= tau) return 0;
    if (g.y < 0) return Math.max(0, g.dist - tau);
    var u = rMin - g.x;
    var D = Math.hypot(u, g.y);
    if (D < rMin) return Math.max(0, g.dist - tau);
    var phi = Math.atan2(g.y, u) - Math.acos(clamp(rMin / D, -1, 1));
    if (phi < 0) phi = 0;
    var Ls = Math.sqrt(Math.max(0, D * D - rMin * rMin));
    var csLen = rMin * phi + Ls;
    return Math.max(0, csLen - tau);
  }

  // Direct 1-arc connection (duty-cycled kappa in [0, kappaMax]).
  function connectSingleArc(pose, goal, rMin, tau) {
    var g = goalInCurvingPlane(pose, goal);
    if (g.dist <= tau) return [];
    if (g.y < 0) return null;
    var kappaMax = 1.0 / rMin;

    if (g.x <= 1e-8) {
      return [{ kappa: 0, len: g.y, theta: 0 }];
    }

    var R = (g.x * g.x + g.y * g.y) / (2 * g.x);
    var kappa = 1.0 / R;
    if (kappa <= kappaMax + 1e-12) {
      var phi = 2 * Math.atan2(g.x, g.y);
      if (phi <= 0.62 * Math.PI) {
        return [{ kappa: Math.min(kappa, kappaMax), len: R * phi, theta: g.theta }];
      }
      return null;
    }

    // Slightly inside unreachable circle (within tolerance tau): steer at kappaMax to closest point.
    var distC = Math.hypot(g.x - rMin, g.y);
    if (rMin - distC <= tau) {
      var phiMax = clamp(Math.atan2(g.y, rMin - g.x), 0, 0.55 * Math.PI);
      var px = rMin * (1 - Math.cos(phiMax));
      var py = rMin * Math.sin(phiMax);
      if (Math.hypot(px - g.x, py - g.y) <= tau + 1e-9) {
        return [{ kappa: kappaMax, len: rMin * phiMax, theta: g.theta }];
      }
    }
    return null;
  }

  // Direct Dubins CS connection (arc at kappaMax + straight at kappa = 0).
  function connectDubinsCS(pose, goal, rMin, tau) {
    var g = goalInCurvingPlane(pose, goal);
    if (g.dist <= tau) return [];
    if (g.y < 0) return null;
    var kappaMax = 1.0 / rMin;

    if (g.x <= 1e-8) {
      return [{ kappa: 0, len: g.y, theta: 0 }];
    }

    var u = rMin - g.x;
    var D = Math.hypot(u, g.y);
    if (D >= rMin - 1e-9) {
      var Dc = Math.max(D, rMin);
      var phi = Math.atan2(g.y, u) - Math.acos(clamp(rMin / Dc, -1, 1));
      var Ls = Math.sqrt(Math.max(0, Dc * Dc - rMin * rMin));
      if (phi >= -1e-9 && phi <= 0.55 * Math.PI) {
        phi = Math.max(0, phi);
        var prims = [];
        if (phi * rMin > 1e-7) {
          prims.push({ kappa: kappaMax, len: rMin * phi, theta: g.theta });
        }
        if (Ls > 1e-7) {
          prims.push({ kappa: 0, len: Ls, theta: prims.length > 0 ? 0 : g.theta });
        }
        return prims;
      }
    } else if (rMin - D <= tau) {
      var phiB = clamp(Math.atan2(g.y, u), 0, 0.55 * Math.PI);
      var px = rMin * (1 - Math.cos(phiB));
      var py = rMin * Math.sin(phiB);
      if (Math.hypot(px - g.x, py - g.y) <= tau + 1e-9) {
        return [{ kappa: kappaMax, len: rMin * phiB, theta: g.theta }];
      }
    }
    return null;
  }

  // Direct Fixed-Curvature (kappa === kappaMax only) 1-arc or 2-arc CC connection.
  function connectFixedCC(pose, goal, rMin, tau) {
    var g = goalInCurvingPlane(pose, goal);
    if (g.dist <= tau) return [];
    if (g.y < 0) return null;
    var kappaMax = 1.0 / rMin;

    // 1) Try single arc of exact curvature kappaMax if target lies right on or inside the circle within tau.
    var distC = Math.hypot(g.x - rMin, g.y);
    if (distC <= rMin + 1e-6 && rMin - distC <= tau) {
      var phiSingle = clamp(Math.atan2(g.y, rMin - g.x), 0, 0.55 * Math.PI);
      var sx = rMin * (1 - Math.cos(phiSingle));
      var sy = rMin * Math.sin(phiSingle);
      if (Math.hypot(sx - g.x, sy - g.y) <= tau + 1e-9) {
        return [{ kappa: kappaMax, len: rMin * phiSingle, theta: g.theta }];
      }
    }

    // 2) Exact planar 2-arc CC with opposite bevel rolls (sign = +1 or -1).
    var best = null;
    var bestLen = Infinity;
    var signs = [1, -1];
    for (var si = 0; si < 2; si++) {
      var sgn = signs[si];
      var xs = sgn * g.x;
      var a = rMin - xs;
      var b = g.y;
      var D = Math.hypot(a, b);
      if (D < rMin - 1e-9 || D > 3 * rMin + 1e-9) continue;

      var cosVal = clamp((3 * rMin * rMin + D * D) / (4 * rMin * D), -1, 1);
      var gamma = Math.atan2(b, a);
      var delta = Math.acos(cosVal);
      var candidates = [gamma - delta, gamma + delta];

      for (var ci = 0; ci < 2; ci++) {
        var phi1 = candidates[ci];
        if (phi1 < -1e-7 || phi1 > 0.55 * Math.PI) continue;
        if (phi1 < 0) phi1 = 0;

        var c1 = Math.cos(phi1);
        var s1 = Math.sin(phi1);
        var c2x = rMin * (1 - 2 * c1);
        var c2y = 2 * rMin * s1;
        var vgx = xs - c2x;
        var vgy = g.y - c2y;
        var cosPhi2 = (vgx * c1 - vgy * s1) / rMin;
        var sinPhi2 = (vgx * s1 + vgy * c1) / rMin;
        var phi2 = Math.atan2(sinPhi2, cosPhi2);
        if (phi2 < -1e-7 || phi2 > 0.65 * Math.PI) continue;
        if (phi2 < 0) phi2 = 0;

        // Verify exact endpoint match in curving plane.
        var c2 = Math.cos(phi2);
        var s2 = Math.sin(phi2);
        var ex2 = c2x + rMin * (c2 * c1 + s2 * s1);
        var ey2 = c2y + rMin * (-c2 * s1 + s2 * c1);
        if (Math.hypot(ex2 - xs, ey2 - g.y) > 1e-4) continue;

        var totalLen = rMin * (phi1 + phi2);
        if (totalLen < bestLen) {
          bestLen = totalLen;
          var th1 = sgn === 1 ? g.theta : wrapPi(g.theta + Math.PI);
          var prims = [];
          if (phi1 * rMin > 1e-7) {
            prims.push({ kappa: kappaMax, len: rMin * phi1, theta: th1 });
          }
          if (phi2 * rMin > 1e-7) {
            prims.push({
              kappa: kappaMax,
              len: rMin * phi2,
              theta: prims.length > 0 ? Math.PI : wrapPi(th1 + Math.PI)
            });
          }
          best = prims;
        }
      }
    }
    return best;
  }

  // Binary min-heap keyed by node.f.
  function MinHeap() {
    this.a = [];
  }
  MinHeap.prototype.size = function () { return this.a.length; };
  MinHeap.prototype.peek = function () { return this.a.length ? this.a[0] : null; };
  MinHeap.prototype.push = function (item) {
    var a = this.a;
    a.push(item);
    var i = a.length - 1;
    while (i > 0) {
      var p = (i - 1) >> 1;
      if (a[p].f <= a[i].f) break;
      var tmp = a[p]; a[p] = a[i]; a[i] = tmp;
      i = p;
    }
  };
  MinHeap.prototype.pop = function () {
    var a = this.a;
    var n = a.length;
    if (n === 0) return null;
    var top = a[0];
    var last = a.pop();
    if (n > 1) {
      a[0] = last;
      var i = 0;
      var half = (n - 1) >> 1;
      while (i < half) {
        var l = (i << 1) + 1;
        var r = l + 1;
        var best = (r < n - 1 && a[r].f < a[l].f) ? r : l;
        if (a[i].f <= a[best].f) break;
        var tmp = a[i]; a[i] = a[best]; a[best] = tmp;
        i = best;
      }
    }
    return top;
  };

  // Rank-bucketed lookahead priority queue (Fu et al. IJRR 2023, Sec. 4.2.3).
  function LookaheadQueue(nLookahead) {
    this.nLa = nLookahead;
    this.buckets = [];
    this.count = 0;
  }
  LookaheadQueue.prototype.push = function (node) {
    var r = node.rank;
    while (this.buckets.length <= r) this.buckets.push(new MinHeap());
    this.buckets[r].push(node);
    this.count++;
  };
  LookaheadQueue.prototype.pop = function () {
    if (this.count === 0) return null;
    var rMin = -1;
    for (var i = 0; i < this.buckets.length; i++) {
      if (this.buckets[i].size() > 0) { rMin = i; break; }
    }
    if (rMin < 0) return null;
    var rHi = Math.min(this.buckets.length - 1, rMin + this.nLa);
    var bestR = rMin;
    var bestF = this.buckets[rMin].peek().f;
    for (var r = rMin + 1; r <= rHi; r++) {
      var top = this.buckets[r].peek();
      if (top && top.f < bestF) {
        bestF = top.f;
        bestR = r;
      }
    }
    this.count--;
    return this.buckets[bestR].pop();
  };

  // Spatial-hash duplicate detector (Sec. 4.1.4 & 4.2.2).
  function DuplicateGrid(dSim, alpha, costAware) {
    this.dSim = dSim;
    this.alpha = alpha;
    this.costAware = costAware;
    this.invCell = 1.0 / Math.max(dSim, 0.5);
    this.map = new Map();
  }
  DuplicateGrid.prototype._key = function (ix, iy, iz) {
    return ix + ',' + iy + ',' + iz;
  };
  DuplicateGrid.prototype.exists = function (pose, cost) {
    var p = pose.p;
    var ix = Math.floor(p[0] * this.invCell);
    var iy = Math.floor(p[1] * this.invCell);
    var iz = Math.floor(p[2] * this.invCell);
    var dSim = this.dSim;
    var alpha = this.alpha;
    var costAware = this.costAware;

    for (var dx = -1; dx <= 1; dx++) {
      for (var dy = -1; dy <= 1; dy++) {
        for (var dz = -1; dz <= 1; dz++) {
          var cell = this.map.get(this._key(ix + dx, iy + dy, iz + dz));
          if (!cell) continue;
          for (var k = 0; k < cell.length; k++) {
            var u = cell[k];
            if (costAware && u.cost > cost + 1e-6) continue;
            var dp = vDist(p, u.pose.p);
            if (dp >= dSim) continue;
            var ang = Math.acos(clamp(vDot(pose.ez, u.pose.ez), -1, 1));
            if (dp + alpha * ang < dSim) return true;
          }
        }
      }
    }
    return false;
  };
  DuplicateGrid.prototype.insert = function (pose, cost) {
    var p = pose.p;
    var ix = Math.floor(p[0] * this.invCell);
    var iy = Math.floor(p[1] * this.invCell);
    var iz = Math.floor(p[2] * this.invCell);
    var key = this._key(ix, iy, iz);
    var cell = this.map.get(key);
    if (!cell) {
      cell = [];
      this.map.set(key, cell);
    }
    cell.push({ pose: pose, cost: cost });
  };

  // Validate a sequence of terminal primitives, returning final pose, length, cost, minClearance.
  function evaluateTerminal(startPose, startLen, startCost, prims, obstacles, clearancePad, costType, maxLen, startDir) {
    var cur = startPose;
    var len = startLen;
    var cost = startCost;
    var minCl = Infinity;
    for (var i = 0; i < prims.length; i++) {
      var pr = prims[i];
      len += pr.len;
      if (len > maxLen + 1e-9) return null;
      var cl = primitiveClearance(cur, pr, obstacles, clearancePad);
      if (cl.collision) return null;
      if (cl.minSurfaceDist < minCl) minCl = cl.minSurfaceDist;
      cost += primitiveCost(cur, pr, obstacles, clearancePad, costType);
      cur = propagatePrimitive(cur, pr);
      // Enforce forward needle-steering constraint (no > 100 deg backward shear).
      if (vDot(cur.ez, startDir) < -0.18) return null;
    }
    return { pose: cur, len: len, cost: cost, minSurfaceDist: minCl, prims: prims };
  }

  // Reconstruct full primitive sequence from root to node + terminal primitives.
  function tracePrimitives(node, tailPrims) {
    var rev = [];
    var cur = node;
    while (cur && cur.prim) {
      rev.push(cur.prim);
      cur = cur.parent;
    }
    rev.reverse();
    if (tailPrims) {
      for (var i = 0; i < tailPrims.length; i++) rev.push(tailPrims[i]);
    }
    return rev;
  }

  // Sample full trajectory and compute physics/geometry verification metrics.
  function sampleTrajectory(startPose, primitives, obstacles, clearancePad, goal) {
    var samples = [];
    var segments = [];
    var cur = startPose;
    var sAccum = 0;
    var cumTheta = 0;
    var maxOrthoErr = 0;
    var maxSpeedErr = 0;
    var maxCurv = 0;
    var minSurfDist = Infinity;

    function frameErr(pose) {
      var e1 = Math.abs(vDot(pose.ex, pose.ex) - 1);
      var e2 = Math.abs(vDot(pose.ey, pose.ey) - 1);
      var e3 = Math.abs(vDot(pose.ez, pose.ez) - 1);
      var e4 = Math.abs(vDot(pose.ex, pose.ey));
      var e5 = Math.abs(vDot(pose.ey, pose.ez));
      var e6 = Math.abs(vDot(pose.ez, pose.ex));
      return Math.max(e1, e2, e3, e4, e5, e6);
    }

    samples.push({
      s: 0,
      p: cur.p.slice(),
      ex: cur.ex.slice(),
      ey: cur.ey.slice(),
      ez: cur.ez.slice(),
      kappa: primitives.length ? primitives[0].kappa : 0,
      theta: primitives.length ? wrapPi(primitives[0].theta) : 0,
      segIdx: 0
    });

    for (var i = 0; i < primitives.length; i++) {
      var pr = primitives[i];
      if (pr.kappa > maxCurv) maxCurv = pr.kappa;
      var cl = primitiveClearance(cur, pr, obstacles, clearancePad);
      if (cl.minSurfaceDist < minSurfDist) minSurfDist = cl.minSurfaceDist;

      cumTheta = wrapPi(cumTheta + pr.theta);
      var segStart = sAccum;
      var nSub = Math.max(4, Math.ceil(pr.len / 1.2));
      for (var k = 1; k <= nSub; k++) {
        var sl = (k / nSub) * pr.len;
        var st = propagateAt(cur, pr.kappa, sl, pr.theta);
        var fe = frameErr(st);
        if (fe > maxOrthoErr) maxOrthoErr = fe;
        var spErr = Math.abs(vNorm(st.ez) - 1);
        if (spErr > maxSpeedErr) maxSpeedErr = spErr;
        samples.push({
          s: sAccum + sl,
          p: st.p.slice(),
          ex: st.ex.slice(),
          ey: st.ey.slice(),
          ez: st.ez.slice(),
          kappa: pr.kappa,
          theta: cumTheta,
          segIdx: i
        });
      }
      cur = propagatePrimitive(cur, pr);
      sAccum += pr.len;
      segments.push({
        kappa: pr.kappa,
        len: pr.len,
        theta: pr.theta,
        cumTheta: cumTheta,
        s0: segStart,
        s1: sAccum
      });
    }

    var endPos = cur.p;
    var goalErr = goal ? vDist(endPos, goal) : 0;

    return {
      samples: samples,
      segments: segments,
      endPose: cur,
      length: sAccum,
      goalErr: goalErr,
      minClearance: minSurfDist,
      maxCurvature: maxCurv,
      maxOrthoErr: maxOrthoErr,
      maxSpeedErr: maxSpeedErr
    };
  }

  // Core RCS / RCS* solver.
  // Options:
  //   startPose, goal, obstacles, rMin, tau, clearancePad, maxLen,
  //   mode: 'duty-rcs-star' | 'duty-rcs' | 'duty-clearance' | 'fixed-kappa',
  //   captureTree: boolean (store light edge segments for 3D tree overlay)
  function planNeedle(opts) {
    var t0 = (typeof performance !== 'undefined' && performance.now) ? performance.now() : Date.now();
    var startPose = opts.startPose || makeStartPose([0, 0, 0], [1, 0, 0]);
    var goal = opts.goal;
    var obstacles = opts.obstacles || [];
    var rMin = opts.rMin || 50;
    var kappaMax = 1.0 / rMin;
    var tau = opts.tau !== undefined ? opts.tau : 1.0;
    var clearancePad = opts.clearancePad !== undefined ? opts.clearancePad : 1.0;
    var maxLen = opts.maxLen || 110;
    var mode = opts.mode || 'duty-rcs-star';
    var captureTree = !!opts.captureTree;

    var isFixedKappa = (mode === 'fixed-kappa');
    var isOptimal = (mode !== 'duty-rcs');
    var costType = (mode === 'duty-clearance') ? 'clearance' : 'length';

    // Check start and goal validity against obstacles.
    for (var oi = 0; oi < obstacles.length; oi++) {
      var o = obstacles[oi];
      if (vDist(startPose.p, o.c) < o.r + clearancePad - 1e-9) {
        return { ok: false, reason: 'Start pose inside obstacle clearance', mode: mode, timeMs: 0, expanded: 0, treeEdges: [] };
      }
      if (vDist(goal, o.c) < o.r + clearancePad - tau - 1e-9) {
        return { ok: false, reason: 'Target lies inside obstacle clearance', mode: mode, timeMs: 0, expanded: 0, treeEdges: [] };
      }
    }

    var startDir = startPose.ez;
    var dlMax = clamp(opts.dlMax || 18.0, 8.0, 26.0);
    var dthetaMax = Math.PI / 2;
    var maxLenLevel = 3; // down to dlMax / 8 (~2.25 mm)
    var maxAngLevel = isOptimal ? 3 : 2; // down to pi / 16 (11.25 deg) in optimal modes
    var curvatures = isFixedKappa ? [kappaMax] : [0, kappaMax];
    var coarseThetas = [0, Math.PI / 2, Math.PI, 1.5 * Math.PI];

    var dSim = isOptimal ? 1.5 : 3.0;
    var alpha = isOptimal ? 10.0 : 14.0;
    var nLookahead = isOptimal ? 3 : 0;
    var maxExpanded = opts.maxExpanded || (isOptimal ? 5200 : 3200);
    var postFindBudget = opts.postFindBudget || (mode === 'duty-clearance' ? 1400 : 1100);

    var open = new LookaheadQueue(nLookahead);
    var closed = new DuplicateGrid(dSim, alpha, isOptimal);
    var treeEdges = [];

    var bestPlan = null; // { primitives, cost, length, goalErr, minClearance }
    var expanded = 0;
    var expandedAfterFirst = 0;

    function tryDirectConnections(node) {
      var candidates = [];
      if (isFixedKappa) {
        var cc = connectFixedCC(node.pose, goal, rMin, tau);
        if (cc) candidates.push(cc);
      } else {
        var cs = connectDubinsCS(node.pose, goal, rMin, tau);
        if (cs) candidates.push(cs);
        var arc = connectSingleArc(node.pose, goal, rMin, tau);
        if (arc) candidates.push(arc);
      }

      for (var ci = 0; ci < candidates.length; ci++) {
        var cand = candidates[ci];
        var ev = evaluateTerminal(
          node.pose, node.len, node.cost, cand,
          obstacles, clearancePad, costType, maxLen, startDir
        );
        if (!ev) continue;
        var gErr = vDist(ev.pose.p, goal);
        if (gErr > tau + 1e-6) continue;
        if (!bestPlan || ev.cost < bestPlan.cost - 1e-9) {
          bestPlan = {
            primitives: tracePrimitives(node, cand),
            cost: ev.cost,
            length: ev.len,
            goalErr: gErr
          };
        }
      }
    }

    function addChild(parent, prim, lLen, lAng) {
      var key = (prim.kappa > 0 ? '1' : '0') + '|' +
        Math.round(prim.len * 1000) + '|' +
        Math.round(((prim.theta % TWO_PI) + TWO_PI) % TWO_PI * 1000);
      if (parent.used.has(key)) return;
      parent.used.add(key);

      var newLen = parent.len + prim.len;
      var newPose = propagatePrimitive(parent.pose, prim);
      var h = dubinsHeuristic(newPose, goal, rMin, tau);
      var fEst = parent.cost + prim.len + h;
      var childRank = parent.rank + lLen + lAng + 1;
      open.push({
        parent: parent,
        pose: newPose,
        prim: prim,
        lLen: lLen,
        lAng: lAng,
        rank: childRank,
        len: newLen,
        cost: parent.cost, // exact edge cost computed lazily on pop
        h: h,
        f: fEst,
        used: new Set()
      });
    }

    function expandCoarse(node) {
      for (var ki = 0; ki < curvatures.length; ki++) {
        var kap = curvatures[ki];
        if (kap === 0) {
          addChild(node, { kappa: 0, len: dlMax, theta: 0 }, 0, 0);
        } else {
          for (var ti = 0; ti < coarseThetas.length; ti++) {
            addChild(node, { kappa: kap, len: dlMax, theta: coarseThetas[ti] }, 0, 0);
          }
        }
      }
    }

    function refineParent(node) {
      var parent = node.parent;
      if (!parent) return;
      var pr = node.prim;
      // Refine insertion length (Eq. 2).
      if (node.lLen < maxLenLevel) {
        var stepL = dlMax * Math.pow(2, -(node.lLen + 1));
        if (node.lLen === 0) {
          addChild(parent, { kappa: pr.kappa, len: pr.len - stepL, theta: pr.theta }, 1, node.lAng);
        } else {
          if (pr.len - stepL > 1e-6) {
            addChild(parent, { kappa: pr.kappa, len: pr.len - stepL, theta: pr.theta }, node.lLen + 1, node.lAng);
          }
          if (pr.len + stepL <= dlMax + 1e-6) {
            addChild(parent, { kappa: pr.kappa, len: pr.len + stepL, theta: pr.theta }, node.lLen + 1, node.lAng);
          }
        }
      }
      // Refine axial roll angle (Eq. 3), only for curved primitives.
      if (pr.kappa > 0 && node.lAng < maxAngLevel) {
        var stepA = dthetaMax * Math.pow(2, -(node.lAng + 1));
        if (node.lAng === 0) {
          addChild(parent, { kappa: pr.kappa, len: pr.len, theta: pr.theta + stepA }, node.lLen, 1);
        } else {
          addChild(parent, { kappa: pr.kappa, len: pr.len, theta: (pr.theta - stepA + TWO_PI) % TWO_PI }, node.lLen, node.lAng + 1);
          addChild(parent, { kappa: pr.kappa, len: pr.len, theta: (pr.theta + stepA) % TWO_PI }, node.lLen, node.lAng + 1);
        }
      }
    }

    var rootNode = {
      parent: null,
      pose: startPose,
      prim: null,
      lLen: 0,
      lAng: 0,
      rank: 0,
      len: 0,
      cost: 0,
      h: dubinsHeuristic(startPose, goal, rMin, tau),
      f: dubinsHeuristic(startPose, goal, rMin, tau),
      used: new Set()
    };

    // Try direct connection from start pose immediately.
    tryDirectConnections(rootNode);

    // If direct Dubins CS from start succeeded in min-length duty-cycled mode, it is globally optimal!
    var directOptimal = (bestPlan && mode === 'duty-rcs-star' && bestPlan.length <= rootNode.h + tau + 1e-4);
    if (bestPlan && !isOptimal) {
      directOptimal = true;
    }

    if (!directOptimal) {
      closed.insert(rootNode.pose, 0);
      expandCoarse(rootNode);

      while (open.count > 0 && expanded < maxExpanded) {
        if (bestPlan && (!isOptimal || expandedAfterFirst >= postFindBudget)) break;

        var v = open.pop();
        if (!v) break;

        // Open node skipping (Sec. 4.2.5): skip if parent is already pruned.
        if (bestPlan && v.parent && v.parent.cost + v.parent.h >= bestPlan.cost - 1e-9) {
          continue;
        }

        // Lazy validation (Sec. 4.1.3 & 4.3.1): length, forward turn, trumpet reachability, collision.
        var valid = (v.len <= maxLen + 1e-9) &&
          (vDot(v.pose.ez, startDir) >= -0.18) &&
          isGoalReachable(v.pose, goal, rMin, tau, maxLen - v.len);

        if (valid) {
          var cl = primitiveClearance(v.parent.pose, v.prim, obstacles, clearancePad);
          if (cl.collision) valid = false;
        }

        if (valid) {
          var edgeCost = primitiveCost(v.parent.pose, v.prim, obstacles, clearancePad, costType);
          v.cost = v.parent.cost + edgeCost;
          v.f = v.cost + v.h;
          if (bestPlan && v.f >= bestPlan.cost - 1e-9) {
            valid = false;
          }
        }

        if (valid && !closed.exists(v.pose, v.cost)) {
          closed.insert(v.pose, v.cost);
          expanded++;
          if (bestPlan) expandedAfterFirst++;

          if (captureTree && treeEdges.length < 220) {
            var midPose = propagateAt(v.parent.pose, v.prim.kappa, 0.5 * v.prim.len, v.prim.theta);
            treeEdges.push([v.parent.pose.p, midPose.p, v.pose.p]);
          }

          if (vDist(v.pose.p, goal) <= tau + 1e-6) {
            if (!bestPlan || v.cost < bestPlan.cost - 1e-9) {
              bestPlan = {
                primitives: tracePrimitives(v, null),
                cost: v.cost,
                length: v.len,
                goalErr: vDist(v.pose.p, goal)
              };
              if (!isOptimal) break;
            }
          } else {
            tryDirectConnections(v);
            if (bestPlan && !isOptimal) break;
            expandCoarse(v);
          }
        }

        // Multi-resolution refinement of parent's extending primitive (Alg. 1 line 14).
        refineParent(v);
      }
    }

    if (!bestPlan) {
      return {
        ok: false,
        reason: isFixedKappa
          ? 'No valid fixed-curvature path within insertion limit'
          : 'No collision-free curvature-bounded path found',
        mode: mode,
        timeMs: ((typeof performance !== 'undefined' && performance.now) ? performance.now() : Date.now()) - t0,
        expanded: expanded,
        treeEdges: treeEdges
      };
    }

    // Continuous primitive shortcutting & coordinate polish for optimal modes:
    // removes resolution discretization slack while preserving exact SE(3) kinematics,
    // curvature bounds, obstacle clearance, insertion limit, and goal tolerance tau.
    if (isOptimal && bestPlan.primitives.length >= 2) {
      var evalPrefixAndConnect = function (prefix) {
        var cur = startPose, len = 0, cost = 0;
        for (var i = 0; i < prefix.length; i++) {
          var pr = prefix[i];
          if (pr.len < 1e-6) continue;
          len += pr.len;
          if (len > maxLen + 1e-9) return null;
          var cl = primitiveClearance(cur, pr, obstacles, clearancePad);
          if (cl.collision) return null;
          cost += primitiveCost(cur, pr, obstacles, clearancePad, costType);
          cur = propagatePrimitive(cur, pr);
          if (vDot(cur.ez, startDir) < -0.18) return null;
        }
        var cands = [];
        if (isFixedKappa) {
          var cc = connectFixedCC(cur, goal, rMin, tau);
          if (cc) cands.push(cc);
        } else {
          var cs = connectDubinsCS(cur, goal, rMin, tau);
          if (cs) cands.push(cs);
          var sa = connectSingleArc(cur, goal, rMin, tau);
          if (sa) cands.push(sa);
        }
        var bestEv = null;
        for (var ci = 0; ci < cands.length; ci++) {
          var ev = evaluateTerminal(cur, len, cost, cands[ci], obstacles, clearancePad, costType, maxLen, startDir);
          if (!ev) continue;
          var gErr = vDist(ev.pose.p, goal);
          if (gErr > tau + 1e-6) continue;
          if (!bestEv || ev.cost < bestEv.cost - 1e-9) {
            var full = [];
            for (var pi = 0; pi < prefix.length; pi++) if (prefix[pi].len >= 1e-6) full.push(prefix[pi]);
            for (var ti = 0; ti < cands[ci].length; ti++) full.push(cands[ci][ti]);
            bestEv = { primitives: full, cost: ev.cost, length: ev.len, goalErr: gErr };
          }
        }
        return bestEv;
      };

      // Also check a 1-arc continuous bypass family from start around blocking obstacles.
      if (obstacles.length > 0) {
        for (var ti = 0; ti < 16; ti++) {
          var th = (ti * TWO_PI) / 16;
          for (var li = 0; li < 4; li++) {
            var slen = 12 + li * 10;
            var cand1 = evalPrefixAndConnect([{ kappa: kappaMax, len: slen, theta: th }]);
            if (cand1 && cand1.cost < bestPlan.cost - 1e-7) bestPlan = cand1;
          }
        }
      }

      // First try direct shortcut from every intermediate knot to goal.
      for (var kCut = 0; kCut < bestPlan.primitives.length; kCut++) {
        var cutEv = evalPrefixAndConnect(bestPlan.primitives.slice(0, kCut));
        if (cutEv && cutEv.cost < bestPlan.cost - 1e-7) { bestPlan = cutEv; break; }
      }

      // Multi-scale coordinate descent on prefix primitives (leaving terminal connector exact).
      var nPref = Math.max(0, bestPlan.primitives.length - (isFixedKappa ? 2 : 1));
      if (nPref === 0 && bestPlan.primitives.length >= 2) nPref = bestPlan.primitives.length - 1;
      if (nPref > 0) {
        var pref = bestPlan.primitives.slice(0, nPref).map(function (p) {
          return { kappa: p.kappa, len: p.len, theta: p.theta };
        });
        var lSteps = [6.0, 2.5, 1.0, 0.35, 0.12];
        var aSteps = [0.28, 0.12, 0.05, 0.02, 0.008];
        for (var si = 0; si < lSteps.length; si++) {
          var dL = lSteps[si], dA = aSteps[si];
          for (var pass = 0; pass < 2; pass++) {
            var improved = false;
            for (var pi = 0; pi < pref.length; pi++) {
              var orig = pref[pi];
              // Optimize length
              for (var sgnL = -1; sgnL <= 1; sgnL += 2) {
                var nl = Math.max(0, orig.len + sgnL * dL);
                pref[pi] = { kappa: orig.kappa, len: nl, theta: orig.theta };
                var evL = evalPrefixAndConnect(pref);
                if (evL && evL.cost < bestPlan.cost - 1e-6) {
                  bestPlan = evL; orig = pref[pi]; improved = true;
                } else {
                  pref[pi] = orig;
                }
              }
              // Optimize roll angle theta (for curved segments)
              if (orig.kappa > 1e-9 && orig.len > 1e-6) {
                for (var sgnA = -1; sgnA <= 1; sgnA += 2) {
                  var na = wrapPi(orig.theta + sgnA * dA);
                  pref[pi] = { kappa: orig.kappa, len: orig.len, theta: na };
                  var evA = evalPrefixAndConnect(pref);
                  if (evA && evA.cost < bestPlan.cost - 1e-6) {
                    bestPlan = evA; orig = pref[pi]; improved = true;
                  } else {
                    pref[pi] = orig;
                  }
                }
              }
              // Optimize duty-cycled curvature kappa in [0, kappaMax] when not fixed-kappa
              if (!isFixedKappa && orig.len > 1e-6) {
                var dK = kappaMax * (0.25 / (si + 1));
                for (var sgnK = -1; sgnK <= 1; sgnK += 2) {
                  var nk = clamp(orig.kappa + sgnK * dK, 0, kappaMax);
                  pref[pi] = { kappa: nk, len: orig.len, theta: orig.theta };
                  var evK = evalPrefixAndConnect(pref);
                  if (evK && evK.cost < bestPlan.cost - 1e-6) {
                    bestPlan = evK; orig = pref[pi]; improved = true;
                  } else {
                    pref[pi] = orig;
                  }
                }
              }
            }
            if (!improved) break;
          }
        }
      }
    }

    var t1 = (typeof performance !== 'undefined' && performance.now) ? performance.now() : Date.now();

    var traj = sampleTrajectory(startPose, bestPlan.primitives, obstacles, clearancePad, goal);
    return {
      ok: true,
      mode: mode,
      timeMs: t1 - t0,
      expanded: expanded,
      cost: bestPlan.cost,
      primitives: bestPlan.primitives,
      samples: traj.samples,
      segments: traj.segments,
      endPose: traj.endPose,
      length: traj.length,
      goalErr: traj.goalErr,
      minClearance: traj.minClearance,
      maxCurvature: traj.maxCurvature,
      maxOrthoErr: traj.maxOrthoErr,
      maxSpeedErr: traj.maxSpeedErr,
      kappaMax: kappaMax,
      treeEdges: treeEdges
    };
  }

  // Solve primary mode plus optional fixed-curvature comparison.
  function solve(opts) {
    var primary = planNeedle(opts);
    var comparison = null;
    if (opts.compareFixed && opts.mode !== 'fixed-kappa') {
      comparison = planNeedle({
        startPose: opts.startPose,
        goal: opts.goal,
        obstacles: opts.obstacles,
        rMin: opts.rMin,
        tau: opts.tau,
        clearancePad: opts.clearancePad,
        maxLen: opts.maxLen,
        mode: 'fixed-kappa',
        captureTree: false,
        maxExpanded: 2800,
        postFindBudget: 450
      });
    }
    return {
      primary: primary,
      comparison: comparison,
      startPose: opts.startPose || makeStartPose([0, 0, 0], [1, 0, 0]),
      goal: opts.goal,
      obstacles: opts.obstacles || [],
      rMin: opts.rMin,
      tau: opts.tau,
      clearancePad: opts.clearancePad,
      maxLen: opts.maxLen,
      mode: opts.mode
    };
  }

  // Built-in presets (alphabetical keys matching <select id="preset">).
  var PRESETS = {
    clear: {
      name: 'Clear curved reach',
      rMin: 50,
      tau: 1.0,
      clearancePad: 1.0,
      maxLen: 105,
      goal: [65, 22, 14],
      obstacles: [
        { c: [36, -10, -4], r: 6.5, label: 'vessel' }
      ],
      cam: { az: -0.68, el: 0.42, zoom: 1.0 }
    },
    corridor: {
      name: 'Narrow corridor',
      rMin: 50,
      tau: 1.0,
      clearancePad: 1.0,
      maxLen: 105,
      goal: [72, 10, 8],
      obstacles: [
        { c: [34, 13, 6], r: 7.5, label: 'vessel 1' },
        { c: [36, -9, 1], r: 7.5, label: 'vessel 2' },
        { c: [54, 4, 18], r: 7.0, label: 'vessel 3' }
      ],
      cam: { az: -0.72, el: 0.46, zoom: 1.0 }
    },
    detour: {
      name: 'Tight target detour',
      rMin: 45,
      tau: 1.0,
      clearancePad: 1.0,
      maxLen: 110,
      goal: [64, 28, 18],
      obstacles: [
        { c: [36, 9, 6], r: 7.0, label: 'vessel 1' },
        { c: [50, 12, 22], r: 6.5, label: 'vessel 2' }
      ],
      cam: { az: -0.62, el: 0.44, zoom: 1.0 }
    },
    weave: {
      name: 'Obstacle weave',
      rMin: 45,
      tau: 1.0,
      clearancePad: 1.0,
      maxLen: 105,
      goal: [72, 14, 12],
      obstacles: [
        { c: [30, 3.5, 3.0], r: 6.5, label: 'vessel 1' },
        { c: [52, 16, 4], r: 6.5, label: 'vessel 2' },
        { c: [50, -4, 16], r: 6.0, label: 'vessel 3' }
      ],
      cam: { az: -0.45, el: 0.58, zoom: 1.0 }
    }
  };

  return {
    PRESETS: PRESETS,
    makeStartPose: makeStartPose,
    propagateAt: propagateAt,
    propagatePrimitive: propagatePrimitive,
    primitiveClearance: primitiveClearance,
    connectSingleArc: connectSingleArc,
    connectDubinsCS: connectDubinsCS,
    connectFixedCC: connectFixedCC,
    planNeedle: planNeedle,
    solve: solve
  };
}));
