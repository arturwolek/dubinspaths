// Randomized kinodynamic motion planning in state x time space for a car-like robot
// among moving obstacles, following Hsu, Kindel, Latombe, and Rock (IJRR 2002).

(function (global) {
  'use strict';

  var TWO_PI = 2 * Math.PI;
  var HALF_W = 6.0;
  var WHEELBASE = 0.5;
  var ROBOT_RADIUS = 0.40;
  var SAFETY_MARGIN = 0.035;
  var V_MIN = -0.7;
  var V_MAX = 1.2;
  var T_MAX = 24.0;

  function mod2pi(a) {
    var m = a % TWO_PI;
    return m < 0 ? m + TWO_PI : m;
  }

  function wrapAngle(a) {
    var m = (a + Math.PI) % TWO_PI;
    if (m < 0) m += TWO_PI;
    return m - Math.PI;
  }

  function clamp(v, lo, hi) {
    return v < lo ? lo : (v > hi ? hi : v);
  }

  // Deterministic PRNG (mulberry32).
  function createRng(seed) {
    var s = (seed >>> 0) || 1;
    return function () {
      s = (s + 0x6d2b79f5) | 0;
      var t = Math.imul(s ^ (s >>> 15), 1 | s);
      t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
      return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
    };
  }

  // Exact Dubins shortest-path solver (unit radius, then scaled by r)
  // used for canonical endgame connections (Hsu et al. 2002, Sec. 3.2.3).
  function dubinsWord(type, d, alpha, beta) {
    var sa = Math.sin(alpha), ca = Math.cos(alpha);
    var sb = Math.sin(beta), cb = Math.cos(beta);
    var cab = Math.cos(alpha - beta);
    var tmp, p2, t, p, q;
    if (type === 'LSL') {
      tmp = Math.atan2(cb - ca, d + sa - sb);
      p2 = 2 + d * d - 2 * cab + 2 * d * (sa - sb);
      if (p2 < 0) return null;
      t = mod2pi(-alpha + tmp);
      p = Math.sqrt(p2);
      q = mod2pi(beta - tmp);
      return [t, p, q];
    }
    if (type === 'RSR') {
      tmp = Math.atan2(ca - cb, d - sa + sb);
      p2 = 2 + d * d - 2 * cab + 2 * d * (sb - sa);
      if (p2 < 0) return null;
      t = mod2pi(alpha - tmp);
      p = Math.sqrt(p2);
      q = mod2pi(-beta + tmp);
      return [t, p, q];
    }
    if (type === 'LSR') {
      p2 = -2 + d * d + 2 * cab + 2 * d * (sa + sb);
      if (p2 < 0) return null;
      p = Math.sqrt(p2);
      tmp = Math.atan2(-ca - cb, d + sa + sb) - Math.atan2(-2.0, p);
      t = mod2pi(-alpha + tmp);
      q = mod2pi(-mod2pi(beta) + tmp);
      return [t, p, q];
    }
    if (type === 'RSL') {
      p2 = d * d - 2 + 2 * cab - 2 * d * (sa + sb);
      if (p2 < 0) return null;
      p = Math.sqrt(p2);
      tmp = Math.atan2(ca + cb, d - sa - sb) - Math.atan2(2.0, p);
      t = mod2pi(alpha - tmp);
      q = mod2pi(beta - tmp);
      return [t, p, q];
    }
    if (type === 'RLR') {
      tmp = (6 - d * d + 2 * cab + 2 * d * (sa - sb)) / 8;
      if (Math.abs(tmp) > 1) return null;
      p = mod2pi(TWO_PI - Math.acos(tmp));
      t = mod2pi(alpha - Math.atan2(ca - cb, d - sa + sb) + p / 2);
      q = mod2pi(alpha - beta - t + p);
      return [t, p, q];
    }
    if (type === 'LRL') {
      tmp = (6 - d * d + 2 * cab + 2 * d * (sb - sa)) / 8;
      if (Math.abs(tmp) > 1) return null;
      p = mod2pi(TWO_PI - Math.acos(tmp));
      t = mod2pi(-alpha - Math.atan2(ca - cb, d + sa - sb) + p / 2);
      q = mod2pi(mod2pi(beta) - alpha - t + p);
      return [t, p, q];
    }
    return null;
  }

  var DUBINS_WORDS = ['LSL', 'RSR', 'LSR', 'RSL', 'RLR', 'LRL'];

  function allDubins(start, goal, r) {
    var dx = goal.x - start.x;
    var dy = goal.y - start.y;
    var D = Math.hypot(dx, dy);
    var d = D / r;
    var theta = D > 1e-12 ? Math.atan2(dy, dx) : 0;
    var alpha = mod2pi(start.th - theta);
    var beta = mod2pi(goal.th - theta);

    var list = [];
    for (var i = 0; i < DUBINS_WORDS.length; i++) {
      var w = DUBINS_WORDS[i];
      var tpq = dubinsWord(w, d, alpha, beta);
      if (!tpq) continue;
      var len = (tpq[0] + tpq[1] + tpq[2]) * r;
      list.push({
        word: w,
        lengths: [tpq[0] * r, tpq[1] * r, tpq[2] * r],
        length: len
      });
    }
    list.sort(function (a, b) { return a.length - b.length; });
    return list;
  }

  function shortestDubins(start, goal, r) {
    var list = allDubins(start, goal, r);
    return list.length ? list[0] : null;
  }

  // Exact analytical integration of car-like kinematics under constant (v, phi):
  //   xdot = v cos(th), ydot = v sin(th), thdot = (v / L) tan(phi) = v * kappa.
  function propagatePose(pose, v, phi, dt, L) {
    var kappa = Math.tan(phi) / L;
    var omega = v * kappa;
    var nx, ny, nth;
    if (Math.abs(omega) < 1e-9 || Math.abs(kappa) < 1e-9) {
      nx = pose.x + v * dt * Math.cos(pose.th);
      ny = pose.y + v * dt * Math.sin(pose.th);
      nth = wrapAngle(pose.th);
    } else {
      var th1 = pose.th + omega * dt;
      nx = pose.x + (Math.sin(th1) - Math.sin(pose.th)) / kappa;
      ny = pose.y - (Math.cos(th1) - Math.cos(pose.th)) / kappa;
      nth = wrapAngle(th1);
    }
    return {
      x: nx,
      y: ny,
      th: nth,
      t: pose.t + dt
    };
  }

  // Presets (alphabetical by display name: Converging corridor, Crossing traffic, Slalom gates).
  var PRESETS = {
    converging: {
      name: 'Converging corridor',
      start: { x: -4.7, y: 0.0, th: 0.0 },
      goal: { x: 4.7, y: 0.0, th: 0.0 },
      obstacles: [
        { kind: 'oscillate', x0: -1.6, y0: 2.0, ax: 0.0, ay: -1.15, w: 0.72, ph: 0.3, r: 0.80 },
        { kind: 'oscillate', x0: -1.6, y0: -2.0, ax: 0.0, ay: 1.15, w: 0.72, ph: 0.3, r: 0.80 },
        { kind: 'linear', x0: 3.8, y0: 0.15, vx: -0.52, vy: 0.0, r: 0.80 },
        { kind: 'oscillate', x0: 2.0, y0: 2.2, ax: 0.0, ay: -1.25, w: 0.62, ph: 2.5, r: 0.80 },
        { kind: 'oscillate', x0: 2.0, y0: -2.2, ax: 0.0, ay: 1.25, w: 0.62, ph: 2.5, r: 0.80 }
      ]
    },
    crossing: {
      name: 'Crossing traffic',
      start: { x: -4.5, y: -3.2, th: 0.45 },
      goal: { x: 4.5, y: 3.2, th: 0.35 },
      obstacles: [
        { kind: 'linear', x0: -2.0, y0: 0.8, vx: 0.0, vy: -0.78, r: 0.80 },
        { kind: 'linear', x0: 2.3, y0: -2.3, vx: -0.48, vy: 0.48, r: 0.85 },
        { kind: 'linear', x0: 2.2, y0: 6.2, vx: 0.0, vy: -0.68, r: 0.80 },
        { kind: 'oscillate', x0: -0.2, y0: 2.3, ax: 2.2, ay: 0.0, w: 0.56, ph: 0.2, r: 0.75 },
        { kind: 'oscillate', x0: 1.6, y0: -2.1, ax: 2.1, ay: 0.0, w: 0.58, ph: 1.4, r: 0.75 }
      ]
    },
    slalom: {
      name: 'Slalom gates',
      start: { x: -4.7, y: -1.3, th: 0.12 },
      goal: { x: 4.7, y: 1.3, th: 0.0 },
      obstacles: [
        { kind: 'oscillate', x0: -2.2, y0: -0.3, ax: 0.0, ay: 2.2, w: 0.64, ph: 0.0, r: 0.85 },
        { kind: 'oscillate', x0: 0.0, y0: 0.3, ax: 0.0, ay: 2.3, w: 0.68, ph: 2.1, r: 0.88 },
        { kind: 'oscillate', x0: 2.2, y0: -0.2, ax: 0.0, ay: 2.2, w: 0.64, ph: 4.2, r: 0.85 },
        { kind: 'oscillate', x0: -0.8, y0: -3.5, ax: 1.7, ay: 0.0, w: 0.55, ph: 0.9, r: 0.72 },
        { kind: 'oscillate', x0: 1.0, y0: 3.5, ax: 1.7, ay: 0.0, w: 0.55, ph: 3.4, r: 0.72 }
      ]
    }
  };

  function evalObstacle(obs, t, speedScale) {
    var s = speedScale;
    if (obs.kind === 'linear') {
      return {
        x: obs.x0 + obs.vx * s * t,
        y: obs.y0 + obs.vy * s * t,
        vx: obs.vx * s,
        vy: obs.vy * s,
        r: obs.r
      };
    }
    if (obs.kind === 'oscillate') {
      var arg = obs.w * s * t + obs.ph;
      var sn = Math.sin(arg);
      var cs = Math.cos(arg);
      var rate = obs.w * s;
      return {
        x: obs.x0 + obs.ax * sn,
        y: obs.y0 + obs.ay * sn,
        vx: obs.ax * rate * cs,
        vy: obs.ay * rate * cs,
        r: obs.r
      };
    }
    return { x: obs.x0, y: obs.y0, vx: 0, vy: 0, r: obs.r };
  }

  function evalObstacles(obsList, t, speedScale) {
    var out = new Array(obsList.length);
    for (var i = 0; i < obsList.length; i++) {
      out[i] = evalObstacle(obsList[i], t, speedScale);
    }
    return out;
  }

  function clearanceAt(x, y, t, obsList, speedScale, robotRadius) {
    var minClr = Infinity;
    for (var i = 0; i < obsList.length; i++) {
      var o = evalObstacle(obsList[i], t, speedScale);
      var clr = Math.hypot(x - o.x, y - o.y) - (o.r + robotRadius);
      if (clr < minClr) minClr = clr;
    }
    return minClr;
  }

  function inWorkspace(x, y, halfW, robotRadius) {
    var lim = halfW - robotRadius;
    return x >= -lim && x <= lim && y >= -lim && y <= lim;
  }

  function checkSegment(pose, v, phi, dt, L, obsList, speedScale, halfW, robotRadius, margin) {
    if (dt < 0) return null;
    if (dt < 1e-9) {
      if (!inWorkspace(pose.x, pose.y, halfW, robotRadius)) return null;
      var c0 = clearanceAt(pose.x, pose.y, pose.t, obsList, speedScale, robotRadius);
      if (c0 < margin) return null;
      return { endPose: { x: pose.x, y: pose.y, th: pose.th, t: pose.t }, minClr: c0 };
    }
    var stepDt = 0.015;
    var n = Math.max(2, Math.ceil(dt / stepDt));
    var minClr = Infinity;
    var endPose = null;
    for (var k = 0; k <= n; k++) {
      var tau = (dt * k) / n;
      var p = propagatePose(pose, v, phi, tau, L);
      if (!inWorkspace(p.x, p.y, halfW, robotRadius)) return null;
      var clr = clearanceAt(p.x, p.y, p.t, obsList, speedScale, robotRadius);
      if (clr < margin) return null;
      if (clr < minClr) minClr = clr;
      if (k === n) endPose = p;
    }
    return { endPose: endPose, minClr: minClr };
  }

  // Try connecting a milestone to the goal using a canonical Dubins path
  // (all feasible Dubins words in length order, forward if vConn > 0 or reverse if vConn < 0)
  // executed at constant speed vConn (Hsu et al. 2002, Sec. 3.2.3).
  function tryDubinsEndgame(node, goal, r, L, phiMax, vConn, tMax, obsList, speedScale, halfW, robotRadius, margin, maxWords) {
    var speed = Math.abs(vConn);
    if (speed < 1e-9) return null;
    var rev = vConn < 0;
    var st = rev ? { x: node.x, y: node.y, th: wrapAngle(node.th + Math.PI) } : node;
    var gl = rev ? { x: goal.x, y: goal.y, th: wrapAngle(goal.th + Math.PI) } : goal;
    var cands = allDubins(st, gl, r);
    var limW = maxWords != null ? Math.min(maxWords, cands.length) : cands.length;
    for (var ci = 0; ci < limW; ci++) {
      var dub = cands[ci];
      var totalDt = dub.length / speed;
      if (node.t + totalDt >= tMax - 1e-6) break;

      var cur = { x: node.x, y: node.y, th: node.th, t: node.t };
      var segs = [];
      var minClr = Infinity;
      var ok = true;
      for (var i = 0; i < 3; i++) {
        var len = dub.lengths[i];
        if (len < 1e-7) continue;
        var dt = len / speed;
        var ch = dub.word.charAt(i);
        var phi = ch === 'L' ? (rev ? -phiMax : phiMax) : (ch === 'R' ? (rev ? phiMax : -phiMax) : 0);
        var chk = checkSegment(cur, vConn, phi, dt, L, obsList, speedScale, halfW, robotRadius, margin);
        if (!chk) { ok = false; break; }
        if (chk.minClr < minClr) minClr = chk.minClr;
        segs.push({
          start: cur,
          end: chk.endPose,
          v: vConn,
          phi: phi,
          kappa: Math.tan(phi) / L,
          dt: dt
        });
        cur = chk.endPose;
      }
      if (ok && Math.hypot(cur.x - goal.x, cur.y - goal.y) < 1e-3 && Math.abs(wrapAngle(cur.th - goal.th)) < 1e-3) {
        return {
          endPose: cur,
          segs: segs,
          minClr: minClr,
          arrivalT: cur.t
        };
      }
    }
    return null;
  }

  // Try waiting in place for waitDt >= 0, then executing an exact Dubins endgame connection.
  function tryWaitDubinsEndgame(node, waitDt, goal, r, L, phiMax, vConn, tMax, obsList, speedScale, halfW, robotRadius, margin) {
    if (waitDt < 1e-7) {
      return tryDubinsEndgame(node, goal, r, L, phiMax, vConn, tMax, obsList, speedScale, halfW, robotRadius, margin);
    }
    if (node.t + waitDt >= tMax - 1e-6) return null;
    var wChk = checkSegment(node, 0, 0, waitDt, L, obsList, speedScale, halfW, robotRadius, margin);
    if (!wChk) return null;
    var conn = tryDubinsEndgame(wChk.endPose, goal, r, L, phiMax, vConn, tMax, obsList, speedScale, halfW, robotRadius, margin);
    if (!conn) return null;
    var waitSeg = {
      start: { x: node.x, y: node.y, th: node.th, t: node.t },
      end: wChk.endPose,
      v: 0,
      phi: 0,
      kappa: 0,
      dt: waitDt
    };
    return {
      endPose: conn.endPose,
      segs: [waitSeg].concat(conn.segs),
      minClr: Math.min(wChk.minClr, conn.minClr),
      arrivalT: conn.arrivalT
    };
  }

  // Reconstruct segments along the tree from root to nodeIdx, then append optional endgame segments.
  function buildTrajectory(nodes, nodeIdx, endgameSegs) {
    var chain = [];
    var idx = nodeIdx;
    while (idx > 0) {
      var nd = nodes[idx];
      var par = nodes[nd.parent];
      chain.push({
        start: { x: par.x, y: par.y, th: par.th, t: par.t },
        end: { x: nd.x, y: nd.y, th: nd.th, t: nd.t },
        v: nd.v,
        phi: nd.phi,
        kappa: nd.kappa,
        dt: nd.dt
      });
      idx = nd.parent;
    }
    chain.reverse();
    if (endgameSegs && endgameSegs.length) {
      for (var i = 0; i < endgameSegs.length; i++) {
        chain.push(endgameSegs[i]);
      }
    }
    return chain;
  }

  // Sample a segment-based trajectory at uniform time step dtSample.
  function sampleTrajectory(segments, startPose, obsList, speedScale, L, robotRadius, dtSample) {
    var step = dtSample || 0.02;
    var pts = [];
    if (!segments || !segments.length) {
      var c0 = clearanceAt(startPose.x, startPose.y, 0, obsList, speedScale, robotRadius);
      return {
        points: [{ x: startPose.x, y: startPose.y, th: startPose.th, t: 0, v: 0, phi: 0, kappa: 0, clr: c0, rev: false }],
        length: 0,
        minClearance: c0,
        maxCurvature: 0,
        arrivalTime: 0,
        waitTime: 0,
        reverseLength: 0
      };
    }

    var totalTime = segments[segments.length - 1].end.t;
    var totalLen = 0;
    var waitTime = 0;
    var reverseLen = 0;
    var maxKappa = 0;
    for (var s = 0; s < segments.length; s++) {
      var sg = segments[s];
      totalLen += Math.abs(sg.v) * sg.dt;
      if (Math.abs(sg.v) < 1e-6) waitTime += sg.dt;
      if (sg.v < -1e-6) reverseLen += Math.abs(sg.v) * sg.dt;
      if (Math.abs(sg.v) > 1e-6 && Math.abs(sg.kappa) > maxKappa) {
        maxKappa = Math.abs(sg.kappa);
      }
    }

    var minClr = Infinity;
    var segIdx = 0;
    var nSteps = Math.max(1, Math.ceil(totalTime / step));
    for (var k = 0; k <= nSteps; k++) {
      var t = k === nSteps ? totalTime : (k * step);
      if (t > totalTime) t = totalTime;
      while (segIdx < segments.length - 1 && t > segments[segIdx].end.t + 1e-12) {
        segIdx++;
      }
      var seg = segments[segIdx];
      var localDt = clamp(t - seg.start.t, 0, seg.dt);
      var p = propagatePose(seg.start, seg.v, seg.phi, localDt, L);
      var clr = clearanceAt(p.x, p.y, t, obsList, speedScale, robotRadius);
      if (clr < minClr) minClr = clr;
      pts.push({
        x: p.x,
        y: p.y,
        th: p.th,
        t: t,
        v: seg.v,
        phi: seg.phi,
        kappa: seg.kappa,
        clr: clr,
        rev: seg.v < -1e-6
      });
    }

    return {
      points: pts,
      length: totalLen,
      minClearance: minClr,
      maxCurvature: maxKappa,
      arrivalTime: totalTime,
      waitTime: waitTime,
      reverseLength: reverseLen
    };
  }

  // Evaluate pose along segments at any continuous time t in [0, totalTime].
  function stateAtTime(segments, startPose, t, L) {
    if (!segments || !segments.length) {
      return { x: startPose.x, y: startPose.y, th: startPose.th, t: t, v: 0, phi: 0, kappa: 0 };
    }
    var totalTime = segments[segments.length - 1].end.t;
    var tc = clamp(t, 0, totalTime);
    for (var i = 0; i < segments.length; i++) {
      var seg = segments[i];
      if (tc <= seg.end.t + 1e-12 || i === segments.length - 1) {
        var localDt = clamp(tc - seg.start.t, 0, seg.dt);
        var p = propagatePose(seg.start, seg.v, seg.phi, localDt, L);
        return {
          x: p.x,
          y: p.y,
          th: p.th,
          t: tc,
          v: seg.v,
          phi: seg.phi,
          kappa: seg.kappa
        };
      }
    }
    var last = segments[segments.length - 1];
    return { x: last.end.x, y: last.end.y, th: last.end.th, t: totalTime, v: 0, phi: 0, kappa: 0 };
  }

  // Algorithm 1: Control-driven randomized expansion in state x time space.
  function solve(config) {
    var tStart = (typeof performance !== 'undefined' && performance.now) ? performance.now() : Date.now();
    var preset = PRESETS[config.preset || 'crossing'] || PRESETS.crossing;
    var start = {
      x: config.start ? config.start.x : preset.start.x,
      y: config.start ? config.start.y : preset.start.y,
      th: wrapAngle(config.start ? config.start.th : preset.start.th),
      t: 0
    };
    var goal = {
      x: config.goal ? config.goal.x : preset.goal.x,
      y: config.goal ? config.goal.y : preset.goal.y,
      th: wrapAngle(config.goal ? config.goal.th : preset.goal.th)
    };
    var obsList = config.obstacles || preset.obstacles;
    var r = config.r != null ? config.r : 1.2;
    var obsSpeed = config.obsSpeed != null ? config.obsSpeed : 1.0;
    var seed = config.seed != null ? (config.seed | 0) : 1;
    var L = config.L != null ? config.L : WHEELBASE;
    var robotRadius = config.robotRadius != null ? config.robotRadius : ROBOT_RADIUS;
    var halfW = config.halfW != null ? config.halfW : HALF_W;
    var margin = config.margin != null ? config.margin : SAFETY_MARGIN;
    var vMin = config.vMin != null ? config.vMin : V_MIN;
    var vMax = config.vMax != null ? config.vMax : V_MAX;
    var tMax = config.tMax != null ? config.tMax : T_MAX;
    var maxMilestones = config.maxMilestones != null ? config.maxMilestones : 2200;
    var maxAttempts = config.maxAttempts != null ? config.maxAttempts : 9000;
    var extraAfterFirst = config.extraAfterFirst != null ? config.extraAfterFirst : 220;
    var timeBudgetMs = config.timeBudgetMs != null ? config.timeBudgetMs : 160;
    var phiMax = Math.atan(L / r);

    var rng = createRng(seed);

    // Check if start or goal is outside workspace or start is initially in collision.
    var startClr = clearanceAt(start.x, start.y, 0, obsList, obsSpeed, robotRadius);
    if (!inWorkspace(start.x, start.y, halfW, robotRadius) || startClr < margin) {
      return {
        solved: false,
        reason: 'Start pose is in collision or outside the workspace.',
        nodes: [],
        segments: [],
        sampled: sampleTrajectory([], start, obsList, obsSpeed, L, robotRadius, 0.02),
        milestones: 0,
        attempts: 0,
        seed: seed,
        r: r,
        L: L,
        phiMax: phiMax,
        robotRadius: robotRadius,
        halfW: halfW,
        obsSpeed: obsSpeed,
        start: start,
        goal: goal,
        obstacles: obsList,
        solveMs: ((typeof performance !== 'undefined' && performance.now) ? performance.now() : Date.now()) - tStart
      };
    }

    // Configuration x time bins (10 x 10 x 10) for inverse-density milestone weights
    // (Hsu et al. 2002, Sec. 3.2.1 & Sec. 6.2.1).
    var NX = 10, NY = 10, NT = 10;
    var bins = Object.create(null);
    var nonEmptyKeys = [];

    function binKeyOf(x, y, t) {
      var ix = clamp(Math.floor(((x + halfW) / (2 * halfW)) * NX), 0, NX - 1);
      var iy = clamp(Math.floor(((y + halfW) / (2 * halfW)) * NY), 0, NY - 1);
      var it = clamp(Math.floor((t / tMax) * NT), 0, NT - 1);
      return ix + NX * (iy + NY * it);
    }

    var nodes = [];
    function addNode(x, y, th, t, parent, v, phi, kappa, dt) {
      var idx = nodes.length;
      var key = binKeyOf(x, y, t);
      nodes.push({
        x: x, y: y, th: th, t: t,
        parent: parent, v: v, phi: phi, kappa: kappa, dt: dt,
        binKey: key
      });
      if (!bins[key]) {
        bins[key] = [idx];
        nonEmptyKeys.push(key);
      } else {
        bins[key].push(idx);
      }
      return idx;
    }

    addNode(start.x, start.y, start.th, 0, -1, 0, 0, 0, 0);

    var bestSol = null; // { nodeIdx, endgameSegs, arrivalT, endPose }
    var bestT = tMax;
    var postSolBudget = -1;

    function considerEndgame(nodeIdx) {
      var nd = nodes[nodeIdx];
      var distG = Math.hypot(nd.x - goal.x, nd.y - goal.y);
      var dTh = Math.abs(wrapAngle(nd.th - goal.th));

      // Exact coincidence with goal pose.
      if (distG <= 1e-4 && dTh <= 1e-3 && nd.t < bestT) {
        bestSol = { nodeIdx: nodeIdx, endgameSegs: [], arrivalT: nd.t, endPose: nd, mode: 'exact' };
        bestT = nd.t;
        if (postSolBudget < 0) postSolBudget = extraAfterFirst;
        return true;
      }

      // Lower bound on earliest arrival time from this milestone.
      if (nd.t + distG / vMax >= bestT - 1e-4) return false;
      if (distG > 14.5) return false;

      // Exact canonical Dubins endgame connection (Sec. 3.2.3) at forward speeds,
      // plus reverse Dubins when very close to the goal.
      var speeds = distG < 2.0 ? [vMax, 0.78 * vMax, vMin] : [vMax, 0.78 * vMax];
      var mw = nodeIdx === 0 ? 6 : 1;
      var improved = false;
      for (var si = 0; si < speeds.length; si++) {
        var vc = speeds[si];
        var spd = Math.abs(vc);
        if (spd < 1e-6 || nd.t + distG / spd >= bestT - 1e-4) continue;
        var conn = tryDubinsEndgame(nd, goal, r, L, phiMax, vc, bestT, obsList, obsSpeed, halfW, robotRadius, margin, mw);
        if (conn && conn.arrivalT < bestT) {
          bestSol = {
            nodeIdx: nodeIdx,
            endgameSegs: conn.segs,
            arrivalT: conn.arrivalT,
            endPose: conn.endPose,
            mode: 'dubins'
          };
          bestT = conn.arrivalT;
          if (postSolBudget < 0) postSolBudget = extraAfterFirst;
          improved = true;
        }
      }
      return improved;
    }

    // Test direct canonical connection (and wait-then-Dubins) from initial state-time point.
    considerEndgame(0);
    if (!bestSol || bestT > Math.hypot(start.x - goal.x, start.y - goal.y) / vMax + 0.25) {
      var directDub = shortestDubins(start, goal, r);
      var minTravel = directDub ? directDub.length / vMax : 0;
      var maxW = Math.min(12.0, Math.max(0, bestT - minTravel - 0.05));
      for (var tw = 0.20; tw <= maxW + 1e-6; tw += 0.20) {
        if (tw + minTravel >= bestT - 1e-4) break;
        var wConn = tryWaitDubinsEndgame(nodes[0], tw, goal, r, L, phiMax, vMax, bestT, obsList, obsSpeed, halfW, robotRadius, margin);
        if (wConn && wConn.arrivalT < bestT) {
          // Refine earliest feasible wait time in [max(0, tw - 0.20), tw].
          var wLo = Math.max(0, tw - 0.20), wHi = tw, bestW = wConn;
          for (var bi = 0; bi < 8; bi++) {
            var wMid = 0.5 * (wLo + wHi);
            var cMid = tryWaitDubinsEndgame(nodes[0], wMid, goal, r, L, phiMax, vMax, bestW.arrivalT, obsList, obsSpeed, halfW, robotRadius, margin);
            if (cMid) { wHi = wMid; bestW = cMid; } else { wLo = wMid; }
          }
          bestSol = {
            nodeIdx: 0,
            endgameSegs: bestW.segs,
            arrivalT: bestW.arrivalT,
            endPose: bestW.endPose,
            mode: 'dubins'
          };
          bestT = bestW.arrivalT;
          if (postSolBudget < 0) postSolBudget = extraAfterFirst;
          break;
        }
      }
    }

    var attempts = 0;
    var nowMs = tStart;
    while (nodes.length < maxMilestones && attempts < maxAttempts) {
      if (postSolBudget === 0) break;
      if ((attempts & 63) === 0) {
        nowMs = (typeof performance !== 'undefined' && performance.now) ? performance.now() : Date.now();
        if (bestSol && (nowMs - tStart) > timeBudgetMs) break;
        if (!bestSol && (nowMs - tStart) > timeBudgetMs * 2.2) break;
      }
      attempts++;

      // Line 3 of Algorithm 1: pick a milestone with probability inversely proportional
      // to local density (uniform occupied bin, then uniform milestone inside that bin).
      var bk = nonEmptyKeys[(rng() * nonEmptyKeys.length) | 0];
      var bucket = bins[bk];
      var mIdx = bucket[(rng() * bucket.length) | 0];
      var m = nodes[mIdx];

      // Prune branches that cannot beat the best known arrival time.
      var lbDist = Math.hypot(m.x - goal.x, m.y - goal.y);
      if (m.t + lbDist / vMax >= bestT - 0.05) continue;

      // Line 4 of Algorithm 1: sample a piecewise-constant control (v, phi) and duration dt.
      var uDraw = rng();
      var v, phi, dt;
      if (uDraw < 0.11) {
        // Wait in place so a moving obstacle can pass.
        v = 0;
        phi = 0;
        dt = 0.40 + rng() * 1.15;
      } else if (uDraw < 0.22) {
        // Reverse maneuver.
        v = vMin + rng() * (Math.abs(vMin) * 0.65);
        phi = (rng() * 2 - 1) * phiMax;
        dt = 0.35 + rng() * 0.80;
      } else {
        // Forward maneuver: uniform steering angle in [-phiMax, phiMax] (Algorithm 1, line 4).
        v = 0.38 + rng() * (vMax - 0.38);
        phi = (rng() * 2 - 1) * phiMax;
        dt = 0.35 + rng() * 0.95;
      }

      if (m.t + dt > bestT - 0.02) {
        dt = bestT - 0.02 - m.t;
        if (dt < 0.20) continue;
      }

      // Line 5 of Algorithm 1: PROPAGATE(m, u) with collision check in state x time.
      var chk = checkSegment(m, v, phi, dt, L, obsList, obsSpeed, halfW, robotRadius, margin);
      if (!chk) continue;

      // Lines 7-8: add milestone and directed edge to tree T.
      var newIdx = addNode(
        chk.endPose.x, chk.endPose.y, chk.endPose.th, chk.endPose.t,
        mIdx, v, phi, Math.tan(phi) / L, dt
      );

      // Line 9: endgame check.
      considerEndgame(newIdx);
      if (postSolBudget > 0) postSolBudget--;
    }

    // Post-search shortcutting: test wait-then-Dubins from every ancestor on the
    // best tree branch directly to the goal to eliminate unnecessary detours.
    if (bestSol && bestSol.nodeIdx > 0) {
      var anc = [];
      for (var ai = bestSol.nodeIdx; ai >= 0; ai = nodes[ai].parent) anc.push(ai);
      for (var k = anc.length - 1; k >= 0; k--) {
        var idxA = anc[k];
        var ndA = nodes[idxA];
        var distA = Math.hypot(ndA.x - goal.x, ndA.y - goal.y);
        if (ndA.t + distA / vMax >= bestT - 1e-3) continue;
        for (var wt = 0; wt <= 2.4; wt += 0.3) {
          if (ndA.t + wt + distA / vMax >= bestT - 1e-3) break;
          var sc = tryWaitDubinsEndgame(ndA, wt, goal, r, L, phiMax, vMax, bestT, obsList, obsSpeed, halfW, robotRadius, margin);
          if (sc && sc.arrivalT < bestT - 1e-4) {
            bestSol = { nodeIdx: idxA, endgameSegs: sc.segs, arrivalT: sc.arrivalT, endPose: sc.endPose, mode: 'dubins' };
            bestT = sc.arrivalT;
            break;
          }
        }
      }
    }

    var segments = [];
    var goalPosErr = Infinity;
    var goalAngErr = Infinity;
    var endgameMode = 'none';
    if (bestSol) {
      segments = buildTrajectory(nodes, bestSol.nodeIdx, bestSol.endgameSegs);
      goalPosErr = Math.hypot(bestSol.endPose.x - goal.x, bestSol.endPose.y - goal.y);
      goalAngErr = Math.abs(wrapAngle(bestSol.endPose.th - goal.th));
      endgameMode = bestSol.mode;
    }

    var sampled = sampleTrajectory(segments, start, obsList, obsSpeed, L, robotRadius, 0.02);
    var solveMs = ((typeof performance !== 'undefined' && performance.now) ? performance.now() : Date.now()) - tStart;

    return {
      solved: Boolean(bestSol),
      endgameMode: endgameMode,
      nodes: nodes,
      segments: segments,
      sampled: sampled,
      milestones: nodes.length,
      occupiedBins: nonEmptyKeys.length,
      attempts: attempts,
      goalPosErr: goalPosErr,
      goalAngErr: goalAngErr,
      seed: seed,
      r: r,
      L: L,
      phiMax: phiMax,
      robotRadius: robotRadius,
      halfW: halfW,
      obsSpeed: obsSpeed,
      start: start,
      goal: goal,
      obstacles: obsList,
      solveMs: solveMs
    };
  }

  global.StateTimePRM = {
    HALF_W: HALF_W,
    WHEELBASE: WHEELBASE,
    ROBOT_RADIUS: ROBOT_RADIUS,
    V_MIN: V_MIN,
    V_MAX: V_MAX,
    T_MAX: T_MAX,
    PRESETS: PRESETS,
    mod2pi: mod2pi,
    wrapAngle: wrapAngle,
    shortestDubins: shortestDubins,
    propagatePose: propagatePose,
    evalObstacle: evalObstacle,
    evalObstacles: evalObstacles,
    clearanceAt: clearanceAt,
    stateAtTime: stateAtTime,
    sampleTrajectory: sampleTrajectory,
    solve: solve
  };
})(typeof window !== 'undefined' ? window : globalThis);
