// Autonomous parafoil terminal guidance using Modified Dubins Paths
// (B. J. Rademacher, P. Lu, A. L. Strahan, and C. J. Cerimele, JGCD 2009, doi:10.2514/1.44862).

(function (global) {
  'use strict';

  const TAU = 2 * Math.PI;
  const G_ACCEL = 9.80665;

  function mod2pi(a) {
    return ((a % TAU) + TAU) % TAU;
  }

  function snap(a) {
    return TAU - a < 1e-7 ? 0.0 : a;
  }

  function parafoilTurnParams(sigma, vG, glideRatio) {
    const tanGamG = 1.0 / glideRatio;
    const gamG = Math.atan(tanGamG);
    const cosS = Math.cos(sigma);
    const tanGam = tanGamG / cosS;
    const gam = Math.atan(tanGam);
    const v = vG * Math.sqrt(Math.cos(gam) / (Math.cos(gamG) * cosS));
    const r = (v * v * Math.cos(gam)) / (G_ACCEL * Math.tan(sigma));
    return {
      sigma, tanGamG, tanGam, gamG, gam, vG, v, r,
      sinkTurn: v * Math.sin(gam),
      sinkStraight: vG * Math.sin(gamG),
    };
  }

  function dubinsWordAtRadius(p0, p1, r, word) {
    const dx = p1.x - p0.x, dy = p1.y - p0.y;
    const dist = Math.hypot(dx, dy);
    const d = dist / r;
    const th = dist > 1e-12 ? Math.atan2(dy, dx) : p0.th;
    const a = mod2pi(p0.th - th);
    const b = mod2pi(p1.th - th);
    const ca = Math.cos(a), sa = Math.sin(a);
    const cb = Math.cos(b), sb = Math.sin(b);
    const cAb = Math.cos(a - b);

    if (word === 'LSL') {
      const tmp = 2 + d * d - 2 * cAb + 2 * d * (sa - sb);
      if (tmp < 0) return null;
      const p = Math.sqrt(tmp), ang = Math.atan2(cb - ca, d + sa - sb);
      const t = snap(mod2pi(-a + ang)), q = snap(mod2pi(b - ang));
      return { word, r, t, p, q, turnAng: t + q, straight: r * p };
    }
    if (word === 'RSR') {
      const tmp = 2 + d * d - 2 * cAb + 2 * d * (sb - sa);
      if (tmp < 0) return null;
      const p = Math.sqrt(tmp), ang = Math.atan2(ca - cb, d - sa + sb);
      const t = snap(mod2pi(a - ang)), q = snap(mod2pi(-b + ang));
      return { word, r, t, p, q, turnAng: t + q, straight: r * p };
    }
    if (word === 'LSR') {
      const tmp = -2 + d * d + 2 * cAb + 2 * d * (sa + sb);
      if (tmp < 0) return null;
      const p = Math.sqrt(tmp), ang = Math.atan2(-ca - cb, d + sa + sb) - Math.atan2(-2, p);
      const t = snap(mod2pi(-a + ang)), q = snap(mod2pi(-b + ang));
      return { word, r, t, p, q, turnAng: t + q, straight: r * p };
    }
    if (word === 'RSL') {
      const tmp = -2 + d * d + 2 * cAb - 2 * d * (sa + sb);
      if (tmp < 0) return null;
      const p = Math.sqrt(tmp), ang = Math.atan2(ca + cb, d - sa - sb) - Math.atan2(2, p);
      const t = snap(mod2pi(a - ang)), q = snap(mod2pi(b - ang));
      return { word, r, t, p, q, turnAng: t + q, straight: r * p };
    }
    if (word === 'RLR') {
      const tmp = (6 - d * d + 2 * cAb + 2 * d * (sa - sb)) / 8;
      if (Math.abs(tmp) > 1) return null;
      const p = snap(mod2pi(TAU - Math.acos(tmp)));
      const t = snap(mod2pi(a - Math.atan2(ca - cb, d - sa + sb) + 0.5 * p));
      const q = snap(mod2pi(a - b - t + p));
      return { word, r, t, p, q, turnAng: t + p + q, straight: 0 };
    }
    if (word === 'LRL') {
      const tmp = (6 - d * d + 2 * cAb + 2 * d * (sb - sa)) / 8;
      if (Math.abs(tmp) > 1) return null;
      const p = snap(mod2pi(TAU - Math.acos(tmp)));
      const t = snap(mod2pi(-a + Math.atan2(-ca + cb, d + sa - sb) + 0.5 * p));
      const q = snap(mod2pi(b - a - t + p));
      return { word, r, t, p, q, turnAng: t + p + q, straight: 0 };
    }
    return null;
  }

  function pathAltitudeDrop(cand, tp, extraCircles) {
    const turnRad = cand.turnAng + extraCircles * TAU;
    const tauTurn = tp.r * tp.tanGam * turnRad;
    const tauStr = cand.straight * tp.tanGamG;
    return { tau: tauTurn + tauStr, time: tauTurn / tp.sinkTurn + tauStr / tp.sinkStraight };
  }

  // Exhaustive search used when the ordered search above finds nothing.  With the
  // altitude condition imposed, every word reduces to one residual in the bank angle,
  // which avoids the fixed-point iteration on flight time (it can fail to converge).
  function exhaustiveSearch(o) {
    const { x0, y0, psi0, h0, vG, glideRatio, sigmaMax, sigLo, wx, wy, words } = o;
    const nx = (h) => Math.sin(h), ny = (h) => -Math.cos(h);
    const wrapPi = (a) => Math.atan2(Math.sin(a), Math.cos(a));

    function evaluate(word, N, branch, sigma) {
      const tp = parafoilTurnParams(sigma, vG, glideRatio);
      const r = tp.r, rT = r * tp.tanGam, tanG = tp.tanGamG;
      const s = word[0] === 'L' ? 1 : -1;
      const d0 = mod2pi(-s * psi0);

      if (word[1] !== 'S') {
        const phi = h0 / rT, tf = h0 / tp.sinkTurn;
        const c = 0.5 * (phi - d0 - TAU * N);
        if (c < Math.PI - 1e-9 || c > TAU) return null;
        const Dx = -(x0 + wx * tf) - s * r * (nx(0) - nx(psi0));
        const Dy = -(y0 + wy * tf) - s * r * (ny(0) - ny(psi0));
        const psi1 = Math.atan2(Dy, Dx) + s * 0.5 * c;
        const a = mod2pi(s * (psi1 - psi0));
        const b = snap(mod2pi(d0 + c - a));
        return { R: Math.hypot(Dx, Dy) - 4 * r * Math.sin(0.5 * c), a, mid: c, b, k: (phi - a - b - c) / TAU, tp, tf };
      }

      if (word[2] === word[0]) {
        const phi = d0 + TAU * N;
        const p = (h0 - rT * phi) / tanG;
        if (phi < 0 || p < 0) return null;
        const tf = rT * phi / tp.sinkTurn + p * tanG / tp.sinkStraight;
        const Dx = -(x0 + wx * tf) - s * r * (nx(0) - nx(psi0));
        const Dy = -(y0 + wy * tf) - s * r * (ny(0) - ny(psi0));
        const a = snap(mod2pi(s * (Math.atan2(Dy, Dx) - psi0)));
        const b = snap(mod2pi(d0 - a));
        return { R: Math.hypot(Dx, Dy) - p, a, mid: p / r, b, k: (phi - a - b) / TAU, tp, tf };
      }

      // Opposite turn senses: the first arc solves a quadratic for each bank angle.
      const shift = TAU * N - d0;
      const P0 = (h0 - rT * shift) / tanG, P1 = 2 * rT / tanG;
      const T0 = rT * shift / tp.sinkTurn + (h0 - rT * shift) / tp.sinkStraight;
      const T1 = 2 * rT * (1 / tp.sinkTurn - 1 / tp.sinkStraight);
      const Ex = -x0 + s * r * (nx(psi0) + nx(0)) - wx * T0;
      const Ey = -y0 + s * r * (ny(psi0) + ny(0)) - wy * T0;
      const Fx = wx * T1, Fy = wy * T1;
      const A = Fx * Fx + Fy * Fy - P1 * P1;
      const B = -2 * (Ex * Fx + Ey * Fy - P0 * P1);
      const C = Ex * Ex + Ey * Ey - P0 * P0 - 4 * r * r;
      const disc = B * B - 4 * A * C;
      if (disc < 0) return null;
      const a = (-B + branch * Math.sqrt(disc)) / (2 * A);
      const p = P0 - P1 * a;
      if (a < -0.05 || a > TAU + 0.05 || p < 0) return null;
      const h = Math.atan2(Ey - Fy * a, Ex - Fx * a) + Math.atan2(2 * s * r, p);
      const a1 = Math.abs(a) < 1e-9 ? 0 : a;
      const b = snap(mod2pi(a1 - d0));
      return { R: wrapPi(h - psi0 - s * a), a: a1, mid: p / r, b, k: (a1 + shift - b) / TAU, tp, tf: T0 + T1 * a };
    }

    function accept(word, sigma, v) {
      const k = Math.round(v.k);
      if (k < 0 || Math.abs(v.k - k) > 1e-5 || v.a < 0 || v.a > TAU) return null;
      const tp = v.tp, csc = word[1] === 'S';
      const turnAng = v.a + v.b + (csc ? 0 : v.mid);
      const straight = csc ? v.mid * tp.r : 0;
      // Check the landing point and the altitude by direct integration.
      let x = x0 + wx * v.tf, y = y0 + wy * v.tf, psi = psi0;
      const turns = [v.a + TAU * k, v.mid, v.b];
      for (let i = 0; i < 3; i++) {
        if (word[i] === 'S') {
          x += turns[i] * tp.r * Math.cos(psi); y += turns[i] * tp.r * Math.sin(psi);
        } else {
          const u = word[i] === 'L' ? 1 : -1, nxt = psi + u * turns[i];
          x += u * tp.r * (nx(nxt) - nx(psi)); y += u * tp.r * (ny(nxt) - ny(psi));
          psi = nxt;
        }
      }
      const tau = tp.r * tp.tanGam * (turnAng + TAU * k) + straight * tp.tanGamG;
      if (Math.hypot(x, y) > 0.1 || Math.abs(wrapPi(psi)) > 1e-4 || Math.abs(tau - h0) > 0.05) return null;
      return {
        word, sigma, extraCircles: k, flightTime: v.tf, tp,
        cand: { word, r: tp.r, t: v.a, p: v.mid, q: v.b, turnAng, straight },
      };
    }

    const nScan = 600;
    const sig = (i) => sigmaMax * Math.pow(sigLo / sigmaMax, i / nScan);
    const fast = parafoilTurnParams(sigmaMax, vG, glideRatio);
    const nMax = Math.ceil(h0 / (fast.r * fast.tanGam) / TAU) + 2;
    let best = null;
    words.forEach((word) => {
      const opposite = word[1] === 'S' && word[0] !== word[2];
      for (let N = word[1] !== 'S' ? -2 : 0; N <= nMax; N++) {
        for (const branch of opposite ? [1, -1] : [1]) {
          const f = (s) => evaluate(word, N, branch, s);
          let prevS = sig(0), prev = f(prevS);
          for (let i = 1; i <= nScan; i++) {
            const s = sig(i), v = f(s);
            let lo = prevS, hi = s, vlo = prev, vhi = v;
            prevS = s; prev = v;
            if (!vlo && !vhi) continue;
            if (!vlo || !vhi) {
              // Move to the edge of the range in which the residual is defined.
              let u = vlo ? lo : hi, z = vlo ? hi : lo, last = vlo || vhi;
              for (let it = 0; it < 40; it++) {
                const m = 0.5 * (u + z), vm = f(m);
                if (vm) { u = m; last = vm; } else z = m;
              }
              if (!vlo) { lo = u; vlo = last; } else { hi = u; vhi = last; }
            }
            if (vlo.R * vhi.R > 0 && Math.abs(vlo.R) > 1e-6 && Math.abs(vhi.R) > 1e-6) continue;
            if (opposite && Math.abs(vlo.R - vhi.R) > Math.PI) continue;
            let u = lo, z = hi, fu = vlo.R, sol = vlo;
            for (let it = 0; it < 50; it++) {
              const m = 0.5 * (u + z), vm = f(m);
              if (!vm) break;
              sol = vm;
              if (fu * vm.R <= 0) z = m; else { u = m; fu = vm.R; }
            }
            const got = accept(word, 0.5 * (u + z), sol) || accept(word, hi, vhi) || accept(word, lo, vlo);
            if (got && (!best || got.extraCircles < best.extraCircles)) best = got;
          }
        }
      }
    });
    return best;
  }

  function planParafoil(opts) {
    const x0 = opts.x0, y0 = opts.y0, psi0 = opts.psi0, h0 = opts.h0;
    const vG = opts.vG !== undefined ? opts.vG : 12.0;
    const glideRatio = opts.glideRatio !== undefined ? opts.glideRatio : 3.0;
    const sigmaMaxDeg = opts.sigmaMaxDeg !== undefined ? opts.sigmaMaxDeg : 45.0;
    const windSpeed = opts.windSpeed !== undefined ? opts.windSpeed : 3.0;
    const windDirDeg = opts.windDirDeg !== undefined ? opts.windDirDeg : 180.0;

    const sigmaMax = sigmaMaxDeg * Math.PI / 180.0;
    const windRad = windDirDeg * Math.PI / 180.0;
    const wx = windSpeed * Math.cos(windRad);
    const wy = windSpeed * Math.sin(windRad);

    const tpMax = parafoilTurnParams(sigmaMax, vG, glideRatio);
    const tEstG = h0 / tpMax.sinkStraight;

    function evalWordSigma(w, sig, extraK) {
      const tp = parafoilTurnParams(sig, vG, glideRatio);
      let tFlt = tEstG, prevT = null, prevR = null, c = null, drop = null, converged = false;
      for (let it = 0; it < 60; it++) {
        c = dubinsWordAtRadius({ x: x0 + wx * tFlt, y: y0 + wy * tFlt, th: psi0 }, { x: 0, y: 0, th: 0 }, tp.r, w);
        if (!c) return null;
        drop = pathAltitudeDrop(c, tp, extraK);
        const r = drop.time - tFlt;
        if (Math.abs(r) < 1e-8) { tFlt = drop.time; converged = true; break; }
        let nextT = drop.time;
        if (prevR !== null && r * prevR < 0) {
          nextT = 0.5 * (tFlt + prevT);
        } else if (prevR !== null && Math.abs(r - prevR) > 1e-12) {
          const sec = tFlt - r * (tFlt - prevT) / (r - prevR);
          if (Number.isFinite(sec) && sec >= 0 && Math.abs(sec - tFlt) < 500) nextT = sec;
        }
        prevT = tFlt; prevR = r; tFlt = nextT;
      }
      if (!converged) return null;
      return { f: drop.tau - h0, tau: drop.tau, cand: c, tp, tFlt, xw: x0 + wx * tFlt, yw: y0 + wy * tFlt };
    }

    const wordsOrder = ['RSR', 'LSL', 'RSL', 'LSR', 'LRL', 'RLR'];
    let minCand = null, minTau = Infinity, minXw0 = x0 + wx * tEstG, minYw0 = y0 + wy * tEstG;
    for (let i = 0; i < wordsOrder.length; i++) {
      const resMax = evalWordSigma(wordsOrder[i], sigmaMax, 0);
      if (!resMax) continue;
      if (resMax.tau < minTau) {
        minTau = resMax.tau;
        minCand = resMax.cand;
        minXw0 = resMax.xw;
        minYw0 = resMax.yw;
      }
    }

    const altCircle = TAU * tpMax.r * tpMax.tanGam;
    const altMargin = h0 - minTau;
    const eta = altMargin / altCircle;

    const ordered = !!minCand && altMargin >= -1e-6;
    const searchWords = ordered ? [minCand.word].concat(wordsOrder.filter((w) => w !== minCand.word)) : wordsOrder;
    const kStart = ordered ? Math.max(0, Math.floor(eta)) : 0;
    const kRaw = [0];
    for (let k = kStart; k >= 1; k--) kRaw.push(k);
    kRaw.push(kStart + 1);
    const seenK = [];
    kRaw.forEach((k) => { if (k >= 0 && seenK.indexOf(k) < 0) seenK.push(k); });

    let chosen = null;
    const sigLoGlobal = 1.5 * Math.PI / 180.0;

    for (let ki = 0; ordered && ki < seenK.length && !chosen; ki++) {
      const extraK = seenK[ki];
      for (let wi = 0; wi < searchWords.length && !chosen; wi++) {
        const w = searchWords[wi];
        const nScan = 80;
        let prevS = null, prevRes = null, found = null;
        for (let i = 0; i <= nScan; i++) {
          const s = sigmaMax * Math.pow(sigLoGlobal / sigmaMax, i / nScan);
          const res = evalWordSigma(w, s, extraK);
          const fval = res ? res.f : null;
          if (fval !== null && Math.abs(fval) < 1e-4) { found = { s, res }; break; }
          if (fval !== null && prevRes !== null) {
            const prevF = prevRes.f;
            const continuousBranch = Math.abs(res.cand.t - prevRes.cand.t) < 1.5
              && Math.abs(res.cand.q - prevRes.cand.q) < 1.5;
            if (continuousBranch && prevF * fval <= 0) {
              let lo = s, hi = prevS, flo = fval;
              for (let it = 0; it < 55; it++) {
                const mid = 0.5 * (lo + hi);
                const rm = evalWordSigma(w, mid, extraK);
                if (!rm) break;
                if (Math.abs(rm.f) < 1e-6) { found = { s: mid, res: rm }; break; }
                if (Math.abs(hi - lo) < 1e-11) break;
                if (flo * rm.f <= 0) hi = mid;
                else { lo = mid; flo = rm.f; }
              }
              if (!found) {
                const rm = evalWordSigma(w, 0.5 * (lo + hi), extraK);
                if (rm && Math.abs(rm.f) < 1e-2) found = { s: 0.5 * (lo + hi), res: rm };
              }
              if (found) break;
            }
          }
          prevS = s; prevRes = res;
        }
        if (found) {
          chosen = {
            feasible: true,
            word: w,
            sigmaDeg: found.s * 180.0 / Math.PI,
            radius: found.res.tp.r,
            extraCircles: extraK,
            flightTime: found.res.tFlt,
            altMargin, eta, minTau,
            cand: found.res.cand,
            tp: found.res.tp,
            xw0: found.res.xw,
            yw0: found.res.yw,
            wx, wy, h0, x0, y0, psi0,
            tpMax, minCand,
          };
        }
      }
    }

    if (!chosen) {
      const found = exhaustiveSearch({ x0, y0, psi0, h0, vG, glideRatio, sigmaMax, sigLo: sigLoGlobal, wx, wy, words: searchWords });
      if (found) {
        chosen = {
          feasible: true,
          word: found.word,
          sigmaDeg: found.sigma * 180.0 / Math.PI,
          radius: found.tp.r,
          extraCircles: found.extraCircles,
          flightTime: found.flightTime,
          altMargin, eta, minTau,
          cand: found.cand,
          tp: found.tp,
          xw0: x0 + wx * found.flightTime,
          yw0: y0 + wy * found.flightTime,
          wx, wy, h0, x0, y0, psi0,
          tpMax, minCand,
        };
      }
    }

    if (!chosen) {
      return { feasible: false, altMargin, eta, minTau, minWord: minCand ? minCand.word : null, xw0: minXw0, yw0: minYw0, wx, wy, tpMax, minCand };
    }
    return chosen;
  }

  function sampleParafoilTrajectory(plan, nPerSeg) {
    if (!plan || !plan.feasible) return [];
    const cand = plan.cand, tp = plan.tp, r = tp.r;
    const wx = plan.wx, wy = plan.wy, tTot = plan.flightTime;
    const baseN = nPerSeg || 32;

    const segs = [];
    if (plan.extraCircles > 0) segs.push({ kind: cand.word[0], hlen: plan.extraCircles * TAU * r, isTurn: true });
    const params = [cand.t, cand.p, cand.q];
    for (let i = 0; i < 3; i++) {
      if (params[i] > 1e-10) segs.push({ kind: cand.word[i], hlen: params[i] * r, isTurn: cand.word[i] !== 'S' });
    }

    let xw = plan.xw0, yw = plan.yw0, psi = plan.psi0, h = plan.h0, t = 0;
    const pts = [{ t, x: xw - wx * tTot, y: yw - wy * tTot, xw, yw, h, psi: mod2pi(psi) }];

    for (let si = 0; si < segs.length; si++) {
      const sg = segs[si];
      const n = Math.max(6, Math.floor(baseN * Math.max(1.0, sg.hlen / (r * 1.5))));
      const ds = sg.hlen / n;
      const tanG = sg.isTurn ? tp.tanGam : tp.tanGamG;
      const sink = sg.isTurn ? tp.sinkTurn : tp.sinkStraight;
      const dh = ds * tanG;
      const dt = dh / sink;
      for (let m = 0; m < n; m++) {
        if (!sg.isTurn) {
          xw += ds * Math.cos(psi);
          yw += ds * Math.sin(psi);
        } else {
          const sgn = sg.kind === 'L' ? 1 : -1;
          const nxt = psi + sgn * ds / r;
          xw += sgn * r * (Math.sin(nxt) - Math.sin(psi));
          yw -= sgn * r * (Math.cos(nxt) - Math.cos(psi));
          psi = nxt;
        }
        h -= dh;
        t += dt;
        pts.push({ t, x: xw - wx * (tTot - t), y: yw - wy * (tTot - t), xw, yw, h: Math.max(0, h), psi: mod2pi(psi) });
      }
    }
    return pts;
  }

  global.ParafoilGuidance = {
    TAU,
    G_ACCEL,
    parafoilTurnParams,
    dubinsWordAtRadius,
    planParafoil,
    sampleParafoilTrajectory,
  };
})(typeof window !== 'undefined' ? window : globalThis);
