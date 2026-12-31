// Planar length-optimal paths under a bounded acceleration magnitude ||a|| <= a_max,
// following V. Aneesh and S. P. Bhat, "Planar length-optimal paths under acceleration
// constraints," 2006 American Control Conference, pp. 5219-5224.
// The closed-form alysoid arc (Theorem 3.1) is computed next to the time-optimal
// parabola (Sec. IV) and the constant-speed circular arc.

const AlysoidPaths = (() => {
  const PI = Math.PI;
  const TWO_PI = 2 * PI;
  const HALF_PI = 0.5 * PI;
  const QUARTER_PI = 0.25 * PI;

  // 4-point Gauss-Legendre nodes and weights on [-1, 1] for exact time integration.
  const GL_X = [-0.8611363115940526, -0.3399810435848563, 0.3399810435848563, 0.8611363115940526];
  const GL_W = [0.3478548451374538, 0.6521451548625461, 0.6521451548625461, 0.3478548451374538];

  function wrapAngle(a) {
    let r = (a + PI) % TWO_PI;
    if (r < 0) r += TWO_PI;
    return r - PI;
  }

  // Exact elementary antiderivatives for Eq. (22) / (39) of Aneesh & Bhat (2006):
  //   I1(psi) = int cos(psi) / sin^2(2*psi) dpsi = 0.25 * (ln|sec(psi) + tan(psi)| - csc(psi))
  //   I2(psi) = int sin(psi) / sin^2(2*psi) dpsi = 0.25 * (ln|tan(psi/2)| + sec(psi))
  function integralCos(p) {
    const c = Math.cos(p);
    const s = Math.sin(p);
    return 0.25 * (Math.log(Math.abs((1 + s) / c)) - 1 / s);
  }

  function integralSin(p) {
    return 0.25 * (Math.log(Math.abs(Math.tan(0.5 * p))) + 1 / Math.cos(p));
  }

  // Evaluate endpoint and summary of an arc with a fixed velocity-acceleration bisector from (x0, v0) to heading psi.
  // Parameter phiF is the terminal heading relative to the fixed angle bisector c:
  //   CCW (dth > 0): -pi/2 + dth < phiF < 0  (phi0 = phiF - dth in (-pi/2, -dth))
  //   CW  (dth < 0): 0 < phiF < pi/2 + dth   (phi0 = phiF - dth in (-dth, pi/2))
  // Setting phiF = -sgn(dth) * pi/4 recovers Theorem 3.1 of Aneesh & Bhat (2006) exactly.
  function evalGeneralizedAlysoid(x0, v0, psi, phiF, amax) {
    const V0 = Math.hypot(v0.x, v0.y);
    if (V0 < 1e-10) {
      return { p: { x: x0.x, y: x0.y }, vf: 0, vmin: 0, vmax: 0, length: 0, kind: 'rest' };
    }
    const th0 = Math.atan2(v0.y, v0.x);
    const dth = wrapAngle(psi - th0);
    if (Math.abs(dth) < 1e-8) {
      return { p: { x: x0.x, y: x0.y }, vf: V0, vmin: V0, vmax: V0, length: 0, kind: 'aligned', dth: 0 };
    }
    if (Math.abs(dth) >= HALF_PI - 1e-6) return null;

    const phi0 = phiF - dth;
    if (dth > 0 && !(phi0 > -HALF_PI + 1e-7 && phiF < -1e-7)) return null;
    if (dth < 0 && !(phiF > 1e-7 && phi0 < HALF_PI - 1e-7)) return null;

    const s20 = Math.sin(2 * phi0);
    const s2f = Math.sin(2 * phiF);
    if (s20 * s2f <= 0 || Math.abs(s20) < 1e-11 || Math.abs(s2f) < 1e-11) return null;

    const gamma = th0 - phi0;
    const cx = Math.cos(gamma), cy = Math.sin(gamma);
    const jcx = -cy, jcy = cx;
    const K = V0 * V0 * s20;
    const vf = V0 * Math.sqrt(s20 / s2f);
    const midPhi = dth > 0 ? -QUARTER_PI : QUARTER_PI;
    const crossesMid = Math.min(phi0, phiF) <= midPhi && midPhi <= Math.max(phi0, phiF);
    const vmin = crossesMid ? Math.sqrt(Math.abs(K)) : Math.min(V0, vf);
    const vmax = Math.max(V0, vf);

    const z1 = -(K / amax) * (integralCos(phiF) - integralCos(phi0));
    const z2 = -(K / amax) * (integralSin(phiF) - integralSin(phi0));
    const length = (K / (2 * amax)) * (Math.cos(2 * phiF) / s2f - Math.cos(2 * phi0) / s20);
    if (!(length >= 0) || !Number.isFinite(length) || !Number.isFinite(z1) || !Number.isFinite(z2)) {
      return null;
    }

    return {
      p: { x: x0.x + z1 * cx + z2 * jcx, y: x0.y + z1 * cy + z2 * jcy },
      vf, vmin, vmax, length, kind: 'alysoid',
      x0: { x: x0.x, y: x0.y }, v0: { x: v0.x, y: v0.y },
      phi0, phiF, gamma, cx, cy, jcx, jcy, K, dth, amax,
    };
  }

  // Sample a generalized alysoid arc into dense trajectory points with exact (t, s, x, y, vx, vy, ax, ay, kappa).
  function sampleAlysoidArc(arc, nSteps = 80, tStart = 0, sStart = 0, reverse = false, segLabel = 'A') {
    const { x0, phi0, phiF, cx, cy, jcx, jcy, K, amax } = arc;
    const I10 = integralCos(phi0);
    const I20 = integralSin(phi0);
    const cot20 = Math.cos(2 * phi0) / Math.sin(2 * phi0);

    const raw = [];
    let tAcc = 0;
    // Uniform steps in cot(2 phi), which are uniform in arc length.
    const cotF = Math.cos(2 * phiF) / Math.sin(2 * phiF);
    const sgnPhi = phi0 > 0 ? 1 : -1;
    const phiAt = (i) => {
      if (i === 0) return phi0;
      if (i === nSteps) return phiF;
      const c = cot20 + (cotF - cot20) * (i / nSteps);
      return sgnPhi * 0.5 * (Math.PI / 2 - Math.atan(sgnPhi * c));
    };
    for (let i = 0; i <= nSteps; i++) {
      const phi = phiAt(i);
      const s2 = Math.sin(2 * phi);
      const V = Math.sqrt(K / s2);
      const cp = Math.cos(phi), sp = Math.sin(phi);
      const z1 = -(K / amax) * (integralCos(phi) - I10);
      const z2 = -(K / amax) * (integralSin(phi) - I20);
      const sLoc = (K / (2 * amax)) * (Math.cos(2 * phi) / s2 - cot20);
      const x = x0.x + z1 * cx + z2 * jcx;
      const y = x0.y + z1 * cy + z2 * jcy;
      const vx = V * (cp * cx + sp * jcx);
      const vy = V * (cp * cy + sp * jcy);
      // Acceleration is reflection of v/||v|| about bisector c: a = amax * (cos(phi)*c - sin(phi)*Jc)
      const ax = amax * (cp * cx - sp * jcx);
      const ay = amax * (cp * cy - sp * jcy);
      const kappa = -(amax * s2 * s2) / K;
      raw.push({ tLoc: tAcc, sLoc, x, y, vx, vy, speed: V, ax, ay, aMag: amax, kappa });

      if (i < nSteps) {
        const a = phi;
        const b = phiAt(i + 1);
        const mid = 0.5 * (a + b), half = 0.5 * (b - a);
        for (let q = 0; q < 4; q++) {
          const p = mid + half * GL_X[q];
          const sin2p = Math.sin(2 * p);
          const Vp = Math.sqrt(K / sin2p);
          const dtdp = -Vp / (amax * sin2p);
          tAcc += half * GL_W[q] * dtdp;
        }
      }
    }

    const totalT = raw[raw.length - 1].tLoc;
    const totalS = raw[raw.length - 1].sLoc;
    const pts = [];
    if (!reverse) {
      for (const r of raw) {
        pts.push({
          t: tStart + r.tLoc, s: sStart + r.sLoc,
          x: r.x, y: r.y, vx: r.vx, vy: r.vy, speed: r.speed,
          ax: r.ax, ay: r.ay, aMag: r.aMag, kappa: r.kappa, seg: segLabel,
        });
      }
    } else {
      // Time reversal: x~(tau) = x(T - tau), v~(tau) = -v(T - tau), a~(tau) = +a(T - tau).
      for (let i = raw.length - 1; i >= 0; i--) {
        const r = raw[i];
        pts.push({
          t: tStart + (totalT - r.tLoc), s: sStart + (totalS - r.sLoc),
          x: r.x, y: r.y, vx: -r.vx, vy: -r.vy, speed: r.speed,
          ax: r.ax, ay: r.ay, aMag: r.aMag, kappa: -r.kappa, seg: segLabel,
        });
      }
    }
    return { pts, duration: totalT, length: totalS };
  }

  // Brake straight to rest along v0 (or accelerate from rest if reversed).
  function evalBrakeStop(x0, v0, amax) {
    const V0 = Math.hypot(v0.x, v0.y);
    if (V0 < 1e-10) {
      return { p: { x: x0.x, y: x0.y }, vf: 0, vmin: 0, vmax: 0, length: 0, duration: 0, kind: 'rest' };
    }
    const ux = v0.x / V0, uy = v0.y / V0;
    const length = (V0 * V0) / (2 * amax);
    const duration = V0 / amax;
    return {
      p: { x: x0.x + length * ux, y: x0.y + length * uy },
      vf: 0, vmin: 0, vmax: V0, length, duration, kind: 'brake',
      x0: { x: x0.x, y: x0.y }, v0: { x: v0.x, y: v0.y }, ux, uy, V0, amax,
    };
  }

  function sampleBrakeStop(brk, nSteps = 40, tStart = 0, sStart = 0, reverse = false, segLabel = 'B') {
    const { x0, ux, uy, V0, duration, length, amax } = brk;
    if (length < 1e-12) return { pts: [], duration: 0, length: 0 };
    const pts = [];
    for (let i = 0; i <= nSteps; i++) {
      const f = i / nSteps;
      if (!reverse) {
        const tLoc = f * duration;
        const sLoc = V0 * tLoc - 0.5 * amax * tLoc * tLoc;
        const sp = Math.max(0, V0 - amax * tLoc);
        pts.push({
          t: tStart + tLoc, s: sStart + sLoc,
          x: x0.x + sLoc * ux, y: x0.y + sLoc * uy,
          vx: sp * ux, vy: sp * uy, speed: sp,
          ax: -amax * ux, ay: -amax * uy, aMag: amax, kappa: 0, seg: segLabel,
        });
      } else {
        // Time reversal of braking from (x0, -vf) to p: accelerate from p at +amax * (-u) to (x0, +vf).
        const tLoc = f * duration;
        const sLoc = 0.5 * amax * tLoc * tLoc;
        const sp = amax * tLoc;
        const px = brk.p.x - sLoc * ux;
        const py = brk.p.y - sLoc * uy;
        pts.push({
          t: tStart + tLoc, s: sStart + sLoc,
          x: px, y: py,
          vx: -sp * ux, vy: -sp * uy, speed: sp,
          ax: -amax * ux, ay: -amax * uy, aMag: amax, kappa: 0, seg: segLabel,
        });
      }
    }
    return { pts, duration, length };
  }

  function summarizePoints(pts) {
    if (!pts.length) return { length: 0, duration: 0, minSpeed: 0, maxSpeed: 0, maxAccel: 0 };
    let minSpeed = Infinity, maxSpeed = 0, maxAccel = 0;
    for (const p of pts) {
      if (p.speed < minSpeed) minSpeed = p.speed;
      if (p.speed > maxSpeed) maxSpeed = p.speed;
      if (p.aMag > maxAccel) maxAccel = p.aMag;
    }
    const last = pts[pts.length - 1];
    return { length: last.s, duration: last.t, minSpeed, maxSpeed, maxAccel };
  }

  // =========================================================================
  // Mode 1: Exact AP-06 Heading-Change Problem (free terminal position)
  // =========================================================================
  function solveHeadingChange(x0, v0, thetaF, amax) {
    const V0 = Math.hypot(v0.x, v0.y);
    const th0 = V0 > 1e-10 ? Math.atan2(v0.y, v0.x) : thetaF;
    const dth = wrapAngle(thetaF - th0);

    // 1. Length-optimal trajectory (Theorem 3.1 of Aneesh & Bhat, 2006)
    let optPts, optType, bisector = null, optEnd, optVf;
    if (V0 < 1e-10 || Math.abs(dth) < 1e-7) {
      optType = 'Zero-length (already aligned)';
      optPts = [{
        t: 0, s: 0, x: x0.x, y: x0.y, vx: v0.x, vy: v0.y, speed: V0,
        ax: 0, ay: 0, aMag: 0, kappa: 0, seg: 'S',
      }];
      optEnd = { x: x0.x, y: x0.y };
      optVf = V0;
    } else if (Math.abs(dth) < QUARTER_PI - 1e-6) {
      const phiF = dth > 0 ? -QUARTER_PI : QUARTER_PI;
      const arc = evalGeneralizedAlysoid(x0, v0, thetaF, phiF, amax);
      const samp = sampleAlysoidArc(arc, 120, 0, 0, false, 'A');
      optPts = samp.pts;
      optType = 'Alysoid arc (Theorem 3.1)';
      bisector = { x: arc.cx, y: arc.cy, angle: arc.gamma };
      optEnd = arc.p;
      optVf = arc.vf;
    } else {
      // |dth| >= 45 deg: straight-line braking to rest achieves infimum length V0^2 / (2 * amax).
      const brk = evalBrakeStop(x0, v0, amax);
      const samp = sampleBrakeStop(brk, 60, 0, 0, false, 'B');
      optPts = samp.pts;
      optType = 'Brake to rest (|dtheta| >= 45 deg)';
      optEnd = brk.p;
      optVf = 0;
    }
    const optSummary = summarizePoints(optPts);

    // 2. Time-optimal trajectory (Section IV of Aneesh & Bhat, 2006): constant acceleration
    //    perpendicular to e1 (parabolic arc) when |dth| < 90 deg, or straight brake to rest otherwise.
    const e1x = Math.cos(thetaF), e1y = Math.sin(thetaF);
    const je1x = -e1y, je1y = e1x;
    const vPar = e1x * v0.x + e1y * v0.y;
    const vPerp = je1x * v0.x + je1y * v0.y;
    let timePts = [], timeKind = 'Parabola (constant accel)';
    if (V0 < 1e-10 || Math.abs(dth) < 1e-7) {
      timePts = optPts.slice();
    } else if (vPar > 1e-6) {
      const sgn = vPerp > 0 ? -1 : 1;
      const ax = sgn * amax * je1x;
      const ay = sgn * amax * je1y;
      const T = Math.abs(vPerp) / amax;
      const N = 100;
      let sAcc = 0;
      for (let i = 0; i <= N; i++) {
        const t = T * (i / N);
        const x = x0.x + v0.x * t + 0.5 * ax * t * t;
        const y = x0.y + v0.y * t + 0.5 * ay * t * t;
        const vx = v0.x + ax * t;
        const vy = v0.y + ay * t;
        const sp = Math.hypot(vx, vy);
        if (i > 0) {
          const prev = timePts[i - 1];
          sAcc += 0.5 * (prev.speed + sp) * (T / N);
        }
        const kappa = sp > 1e-8 ? (vx * ay - vy * ax) / (sp * sp * sp) : 0;
        timePts.push({ t, s: sAcc, x, y, vx, vy, speed: sp, ax, ay, aMag: amax, kappa, seg: 'P' });
      }
    } else {
      // For |dth| >= 90 deg, braking straight to zero velocity reaches v.e1 = 0+ in minimum time V0/amax.
      const brk = evalBrakeStop(x0, v0, amax);
      timePts = sampleBrakeStop(brk, 60, 0, 0, false, 'B').pts;
      timeKind = 'Brake to rest (|dtheta| >= 90 deg)';
    }
    const timeSummary = summarizePoints(timePts);

    // 3. Constant-speed Dubins circular arc at speed V0 with R = V0^2 / amax
    const R = V0 > 1e-8 ? (V0 * V0) / amax : 0;
    const dubPts = [];
    if (V0 < 1e-10 || Math.abs(dth) < 1e-7) {
      dubPts.push({
        t: 0, s: 0, x: x0.x, y: x0.y, vx: v0.x, vy: v0.y, speed: V0,
        ax: 0, ay: 0, aMag: 0, kappa: 0, seg: 'D',
      });
    } else {
      const sgn = dth >= 0 ? 1 : -1;
      const cx = x0.x - sgn * R * Math.sin(th0);
      const cy = x0.y + sgn * R * Math.cos(th0);
      const N = 100;
      const S = R * Math.abs(dth);
      const T = S / V0;
      for (let i = 0; i <= N; i++) {
        const f = i / N;
        const th = th0 + f * dth;
        const x = cx + sgn * R * Math.sin(th);
        const y = cy - sgn * R * Math.cos(th);
        const vx = V0 * Math.cos(th), vy = V0 * Math.sin(th);
        const ax = -sgn * amax * Math.sin(th), ay = sgn * amax * Math.cos(th);
        dubPts.push({
          t: f * T, s: f * S, x, y, vx, vy, speed: V0,
          ax, ay, aMag: amax, kappa: sgn / R, seg: 'D',
        });
      }
    }
    const dubSummary = summarizePoints(dubPts);

    return {
      mode: 'heading',
      dth,
      bisector,
      opt: {
        type: optType,
        pts: optPts,
        end: optEnd,
        vf: optVf,
        ...optSummary,
      },
      timeOpt: {
        type: timeKind,
        pts: timePts,
        ...timeSummary,
      },
      dubins: {
        radius: R,
        refSpeed: V0,
        pts: dubPts,
        ...dubSummary,
      },
    };
  }

  // Independent numerical verification of kinematics (xdot = v, vdot = a), ||a|| <= amax,
  // arc length consistency, and endpoint boundary conditions.
  function verifyTrajectory(pts, x0, v0, target, amax) {
    if (!pts || pts.length < 2) {
      return { ok: true, maxAccel: 0, accelExcess: 0, maxPosRes: 0, maxVelRes: 0, startErr: 0, endErr: 0, lengthErr: 0 };
    }
    let maxAccel = 0, maxPosRes = 0, maxVelRes = 0, arcSum = 0;
    for (let i = 0; i < pts.length; i++) {
      const am = Math.hypot(pts[i].ax, pts[i].ay);
      if (am > maxAccel) maxAccel = am;
      if (i > 0) {
        const p = pts[i - 1], q = pts[i];
        const dt = q.t - p.t;
        const ds = Math.hypot(q.x - p.x, q.y - p.y);
        arcSum += ds;
        if (dt > 1e-9 && p.seg === q.seg) {
          const pxErr = Math.hypot((q.x - p.x) / dt - 0.5 * (p.vx + q.vx), (q.y - p.y) / dt - 0.5 * (p.vy + q.vy));
          const vxErr = Math.hypot((q.vx - p.vx) / dt - 0.5 * (p.ax + q.ax), (q.vy - p.vy) / dt - 0.5 * (p.ay + q.ay));
          if (pxErr > maxPosRes) maxPosRes = pxErr;
          if (vxErr > maxVelRes) maxVelRes = vxErr;
        }
      }
    }
    const first = pts[0], last = pts[pts.length - 1];
    const startErr = Math.hypot(first.x - x0.x, first.y - x0.y, first.vx - v0.x, first.vy - v0.y);
    let endErr = 0;
    if (last.speed > 1e-6) {
      const endTh = Math.atan2(last.vy, last.vx);
      endErr = Math.abs(wrapAngle(endTh - target.thetaF));
    }
    const accelExcess = Math.max(0, maxAccel - amax);
    const lengthErr = Math.abs(arcSum - last.s);
    const ok = accelExcess < 1e-7 && startErr < 1e-4 && endErr < 1e-3 && maxPosRes < 2e-2 && maxVelRes < 2e-2;
    return { ok, maxAccel, accelExcess, maxPosRes, maxVelRes, startErr, endErr, lengthErr };
  }

  return {
    wrapAngle,
    evalGeneralizedAlysoid,
    sampleAlysoidArc,
    solveHeadingChange,
    verifyTrajectory,
  };
})();

if (typeof module !== 'undefined' && module.exports) {
  module.exports = AlysoidPaths;
}
