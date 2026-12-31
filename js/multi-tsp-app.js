// Multi-vehicle Dubins TSP visualizer. The algorithm is in js/multi-tsp.js.

(function () {
  const $ = (id) => document.getElementById(id);
  const canvas = $('canvas');
  const ctx = canvas.getContext('2d');
  const HALF = 6;
  const COLORS = ['#2f6fdf', '#d9480f', '#2b8a3e', '#9c36b5', '#b08800'];
  const START_DEPOTS = [{ x: -4, y: -4 }, { x: 4, y: 4 }, { x: 4, y: -4 }, { x: -4, y: 4 }, { x: 0, y: 0 }];
  const START_REFUEL_DEPOTS = [{ x: -4.2, y: -2.0 }, { x: 4.0, y: 3.2 }, { x: 3.8, y: -3.2 }, { x: -3.8, y: 3.5 }];
  const REFUEL_COLOR = '#0f766e';
  const ctl = {
    objective: $('objective'), vehicles: $('vehicles'), depots: $('depots'), count: $('count'),
    radius: $('radius'), animate: $('animate'),
    nbhdMode: $('neighborhood-mode'), rho: $('rho'),
    refuelMode: $('refuel-mode'), fuelCap: $('fuel-cap'), depotCount: $('depot-count'),
  };

  let seed = 3, targets = [], depots = [], refuelDepots = [], sol = null, paths = [], last = {}, lastNbhd = {}, lastRefuel = {};
  let drag = null, timer = 0, travelled = 0, then = 0;

  const isNbhd = () => !!(ctl.nbhdMode && ctl.nbhdMode.checked);
  const isRefuel = () => !!(ctl.refuelMode && ctl.refuelMode.checked);
  const rho = () => (ctl.rho ? parseFloat(ctl.rho.value) : 0);
  const fuelCap = () => (ctl.fuelCap ? parseFloat(ctl.fuelCap.value) : 20);
  const depotCount = () => (ctl.depotCount ? +ctl.depotCount.value : 3);
  function syncModeUi() {
    const nbhdOn = isNbhd();
    const refuelOn = isRefuel();
    if ($('neighborhood-controls')) $('neighborhood-controls').hidden = !nbhdOn;
    if ($('savings-out')) $('savings-out').hidden = !nbhdOn;
    if ($('refuel-controls')) $('refuel-controls').hidden = !refuelOn;
    if ($('refuel-out')) $('refuel-out').hidden = !refuelOn;
    if ($('depots-control')) $('depots-control').hidden = refuelOn;
  }

  // Seeded random numbers (mulberry32).
  function random() {
    seed = (seed + 0x6D2B79F5) | 0;
    let t = Math.imul(seed ^ (seed >>> 15), 1 | seed);
    t ^= t + Math.imul(t ^ (t >>> 7), 61 | t);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  }
  const newTarget = () => ({ x: 10 * random() - 5, y: 10 * random() - 5 });

  function setCount(n) {
    while (targets.length < n) targets.push(newTarget());
    targets.length = n;
  }
  function setDepots(n) {
    while (depots.length < n) depots.push({ ...START_DEPOTS[depots.length] });
    depots.length = n;
  }
  function setRefuelDepots(n) {
    while (refuelDepots.length < n) refuelDepots.push({ ...START_REFUEL_DEPOTS[refuelDepots.length] });
    refuelDepots.length = n;
  }

  const r = () => parseFloat(ctl.radius.value);
  const vehicles = () => +ctl.vehicles.value;

  let lastSolveSig = '';
  function solveSig(quick) {
    const mode = isRefuel() ? 'R' : (isNbhd() ? 'N' : 'D');
    const deps = isRefuel() ? refuelDepots : depots;
    return mode + '|' + (quick ? 1 : 0) + '|' + ctl.objective.value + '|' + vehicles() + '|' + r() + '|' +
      (isNbhd() ? rho() : 0) + '|' + (isRefuel() ? fuelCap() : 0) + '|' +
      deps.map((d) => d.x + ',' + d.y).join(';') + '|' +
      targets.map((t) => t.x + ',' + t.y).join(';');
  }

  function compute(quick) {
    syncModeUi();
    const sig = solveSig(quick);
    if (sig === lastSolveSig && sol) {
      readout();
      draw();
      return;
    }
    lastSolveSig = sig;
    if (isRefuel()) {
      if (quick && sol && sol.feasible && sol.targetOrders && sol.targetOrders.length === vehicles() &&
          sol.targetOrders.reduce((a, o) => a + o.length, 0) === targets.length) {
        const prevBase = sol.baseline;
        sol = MultiTSP.reheadingRefueling(refuelDepots, targets, sol.targetOrders, r(), fuelCap());
        if (prevBase) sol.baseline = prevBase;
      } else {
        const key = [targets.length, refuelDepots.length, vehicles()].join();
        if (lastRefuel.key !== key) lastRefuel = { key };
        const extra = ['max', 'sum'].map((o) => lastRefuel[o]).filter(Boolean);
        sol = MultiTSP.solveRefueling(refuelDepots, targets, vehicles(), r(), fuelCap(), {
          objective: ctl.objective.value,
          starts: 6,
          extra,
        });
        if (sol.feasible && sol.targetOrders) lastRefuel[ctl.objective.value] = sol.targetOrders;
      }
    } else if (isNbhd()) {
      if (quick) {
        const prevBase = sol && sol.baseline;
        sol = MultiTSP.reheadingNeighborhoods(depots, targets, sol.routes, r(), rho());
        if (prevBase) sol.baseline = prevBase;
      } else {
        const key = [targets.length, depots.length, vehicles()].join();
        if (lastNbhd.key !== key) lastNbhd = { key };
        const extra = ['max', 'sum'].map((o) => lastNbhd[o]).filter(Boolean);
        sol = MultiTSP.solveNeighborhoods(depots, targets, vehicles(), r(), rho(), {
          objective: ctl.objective.value,
          starts: 6,
          extra,
        });
        lastNbhd[ctl.objective.value] = sol.routes;
      }
    } else if (quick) {
      sol = MultiTSP.reheading(depots, targets, sol.routes, r());
    } else {
      // The previous routes for this objective or the other one are also
      // tried as starting points, if they visit the same nodes.
      const key = [targets.length, depots.length, vehicles()].join();
      if (last.key !== key) last = { key };
      const extra = ['max', 'sum'].map((o) => last[o]).filter(Boolean);
      sol = MultiTSP.solve(depots, targets, vehicles(), r(), ctl.objective.value, 6, extra);
      last[ctl.objective.value] = sol.routes;
    }
    if (isRefuel()) {
      paths = sol.tours.map((configs, k) => {
        if (!configs.length) return { pts: [], cum: [0], legs: [] };
        const pv = sol.perVehicle && sol.perVehicle[k];
        const legsInfo = pv && pv.legs ? pv.legs : [];
        const pts = [];
        const cum = [0];
        const legs = [];
        const rad = r();
        for (let i = 0; i < configs.length; i++) {
          const c0 = configs[i], c1 = configs[(i + 1) % configs.length];
          const p = DubinsTSP.path(c0, c1, rad);
          const legPts = DubinsCore.samplePath(c0, p.word, p.tpq, rad, 0.04);
          const meta = legsInfo[i] || { isRefuelLeg: false, length: p.length, startFuel: fuelCap(), endFuel: fuelCap() - p.length };
          legs.push({ pts: legPts, isRefuelLeg: !!meta.isRefuelLeg, length: meta.length, startFuel: meta.startFuel, endFuel: meta.endFuel });
          for (let j = 0; j < legPts.length; j++) {
            if (pts.length > 0 && j === 0) continue;
            if (pts.length > 0) {
              const prev = pts[pts.length - 1];
              cum.push(cum[cum.length - 1] + Math.hypot(legPts[j].x - prev.x, legPts[j].y - prev.y));
            }
            pts.push(legPts[j]);
          }
        }
        return { pts, cum, legs };
      });
    } else {
      paths = sol.tours.map((configs) => {
        if (!configs.length) return { pts: [], cum: [0] };
        const pts = DubinsTSP.sampleTour(configs, r());
        const cum = [0];
        for (let i = 1; i < pts.length; i++) cum.push(cum[i - 1] + Math.hypot(pts[i].x - pts[i - 1].x, pts[i].y - pts[i - 1].y));
        return { pts, cum };
      });
    }
    readout();
    draw();
  }

  function schedule() {
    $('len-out').textContent = 'computing';
    clearTimeout(timer);
    timer = setTimeout(() => compute(false), 30);
  }

  function readout() {
    const max = ctl.objective.value === 'max';
    const refuelOn = isRefuel();
    if (refuelOn && !sol.feasible) {
      $('word-out').textContent = 'infeasible';
      $('len-out').textContent = 'F too small';
      $('other-out').textContent = sol.minFuelNeeded > 0 ? 'need F > ' + sol.minFuelNeeded.toFixed(1) : 'raise fuel capacity';
    } else {
      $('word-out').textContent = max ? 'longest tour' : 'total length';
      $('len-out').textContent = (max ? sol.longest : sol.total).toFixed(2);
      $('other-out').textContent = (max ? 'total length: ' + sol.total.toFixed(2) : 'longest tour: ' + sol.longest.toFixed(2));
    }
    const savEl = $('savings-out');
    if (savEl) {
      if (isNbhd() && sol.baseline) {
        const curVal = max ? sol.longest : sol.total;
        const baseVal = max ? sol.baseline.longest : sol.baseline.total;
        const pct = baseVal > 1e-9 ? ((baseVal - curVal) / baseVal) * 100 : 0;
        const pctStr = Math.max(0, pct).toFixed(1);
        savEl.textContent = 'point-visit: ' + baseVal.toFixed(2) + (pctStr === '0.0' ? ' (0.0%)' : ' (-' + pctStr + '%)');
        savEl.hidden = false;
      } else {
        savEl.textContent = '';
        savEl.hidden = true;
      }
    }
    const refEl = $('refuel-out');
    if (refEl) {
      const refText = $('refuel-summary');
      const refBase = $('refuel-compare');
      if (refuelOn) {
        refEl.hidden = false;
        if (!sol.feasible) {
          const cnt = sol.infeasibleTargets ? sol.infeasibleTargets.length : 0;
          if (refText) refText.textContent = cnt ? cnt + (cnt === 1 ? ' target unreachable' : ' targets unreachable') + ' at F = ' + fuelCap().toFixed(1) : 'no feasible tour at F = ' + fuelCap().toFixed(1);
          if (refBase) refBase.textContent = sol.baseline ? 'unconstrained total: ' + sol.baseline.total.toFixed(2) : '';
        } else {
          if (refText) refText.textContent = 'refuel stops: ' + sol.refuelStops + ', min fuel: ' + sol.minFuelMargin.toFixed(2) + ' / ' + fuelCap().toFixed(1);
          if (refBase) {
            if (sol.baseline) {
              const bTot = sol.baseline.total;
              const diff = bTot > 1e-9 ? ((sol.total - bTot) / bTot) * 100 : 0;
              const sign = diff >= 0 ? '+' : '';
              refBase.textContent = 'unconstrained total: ' + bTot.toFixed(2) + ' (' + sign + diff.toFixed(1) + '%)';
            } else {
              refBase.textContent = '';
            }
          }
        }
      } else {
        if (refText) refText.textContent = '';
        if (refBase) refBase.textContent = '';
        refEl.hidden = true;
      }
    }
    const list = $('tours-out');
    list.textContent = '';
    if (refuelOn) {
      sol.lengths.forEach((L, k) => {
        const row = document.createElement('div');
        row.style.color = COLORS[k];
        const pv = sol.perVehicle && sol.perVehicle[k];
        const dName = 'D' + ((k % refuelDepots.length) + 1);
        if (!sol.feasible) {
          row.textContent = 'vehicle ' + (k + 1) + ' (' + dName + '): --';
        } else if (!pv || !pv.targets) {
          row.textContent = 'vehicle ' + (k + 1) + ' (' + dName + '): not used';
        } else {
          const stopTxt = pv.refuelStops === 1 ? '1 refuel' : pv.refuelStops + ' refuels';
          row.textContent = 'vehicle ' + (k + 1) + ' (' + dName + '): ' + L.toFixed(2) + ', ' +
            pv.targets + (pv.targets > 1 ? ' targets' : ' target') + ', ' + stopTxt + ', min fuel ' + pv.minFuelMargin.toFixed(2);
        }
        list.appendChild(row);
      });
    } else {
      sol.lengths.forEach((L, k) => {
        const row = document.createElement('div');
        row.style.color = COLORS[k];
        const n = sol.routes[k].length - 1;
        row.textContent = 'vehicle ' + (k + 1) + ' (depot ' + String.fromCharCode(65 + (k % depots.length)) + '): ' +
          (n ? L.toFixed(2) + ', ' + n + (n > 1 ? ' targets' : ' target') : 'not used');
        list.appendChild(row);
      });
    }
  }

  function drawFuelChart() {
    const fc = $('fuel-chart');
    if (!fc || !isRefuel()) return;
    const rect = fc.getBoundingClientRect();
    const w = rect.width, h = rect.height;
    if (w < 10 || h < 10) return;
    const dpr = window.devicePixelRatio || 1;
    if (fc.width !== Math.round(w * dpr) || fc.height !== Math.round(h * dpr)) {
      fc.width = Math.round(w * dpr);
      fc.height = Math.round(h * dpr);
    }
    const fctx = fc.getContext('2d');
    fctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    fctx.clearRect(0, 0, w, h);

    const padL = 26, padR = 6, padT = 8, padB = 14;
    const pw = Math.max(1, w - padL - padR);
    const ph = Math.max(1, h - padT - padB);
    const F = fuelCap();
    const maxD = Math.max(1, sol && sol.feasible ? sol.longest : F);

    // Axes and capacity line
    fctx.strokeStyle = css('--panel-border');
    fctx.lineWidth = 1;
    fctx.beginPath();
    fctx.moveTo(padL, padT + ph);
    fctx.lineTo(padL + pw, padT + ph);
    fctx.moveTo(padL, padT);
    fctx.lineTo(padL, padT + ph);
    fctx.stroke();

    fctx.save();
    fctx.setLineDash([3, 3]);
    fctx.strokeStyle = REFUEL_COLOR;
    fctx.globalAlpha = 0.6;
    fctx.beginPath();
    fctx.moveTo(padL, padT);
    fctx.lineTo(padL + pw, padT);
    fctx.stroke();
    fctx.restore();

    fctx.fillStyle = css('--ink-faint');
    fctx.font = '10px ui-monospace, Menlo, Consolas, monospace';
    fctx.fillText(F.toFixed(0), 2, padT + 7);
    fctx.fillText('0', 12, padT + ph);
    fctx.fillText('fuel vs distance', padL + 4, h - 2);

    if (!sol || !sol.feasible) return;
    const sx = (d) => padL + (d / maxD) * pw;
    const sy = (f) => padT + (1 - Math.max(0, Math.min(F, f)) / F) * ph;

    sol.perVehicle.forEach((pv, k) => {
      if (!pv || !pv.legs || !pv.legs.length) return;
      fctx.strokeStyle = COLORS[k];
      fctx.lineWidth = 1.6;
      fctx.beginPath();
      let dist = 0;
      pv.legs.forEach((leg, li) => {
        const x0 = sx(dist), y0 = sy(leg.startFuel);
        const x1 = sx(dist + leg.length), y1 = sy(leg.endFuel);
        if (li === 0) fctx.moveTo(x0, y0);
        else fctx.lineTo(x0, y0);
        fctx.lineTo(x1, y1);
        dist += leg.length;
      });
      fctx.stroke();

      // Animated vehicle fuel indicator dot
      if (ctl.animate.checked && sol.lengths[k] > 1e-9) {
        const s = travelled % sol.lengths[k];
        let acc = 0, fNow = F;
        for (let li = 0; li < pv.legs.length; li++) {
          const leg = pv.legs[li];
          if (s <= acc + leg.length || li === pv.legs.length - 1) {
            const frac = leg.length > 1e-9 ? Math.max(0, Math.min(1, (s - acc) / leg.length)) : 0;
            fNow = leg.startFuel + frac * (leg.endFuel - leg.startFuel);
            break;
          }
          acc += leg.length;
        }
        fctx.fillStyle = COLORS[k];
        fctx.beginPath();
        fctx.arc(sx(s), sy(fNow), 3, 0, 2 * Math.PI);
        fctx.fill();
      }
    });
  }

  // ---------- drawing ----------
  const css = (name) => getComputedStyle(document.documentElement).getPropertyValue(name).trim();
  const scale = () => canvas.getBoundingClientRect().width / (2 * HALF);
  const toScreen = (p) => ({ x: (p.x + HALF) * scale(), y: (HALF - p.y) * scale() });
  const toWorld = (p) => ({ x: p.x / scale() - HALF, y: HALF - p.y / scale() });

  function polyline(pts, color, width) {
    ctx.strokeStyle = color;
    ctx.lineWidth = width;
    ctx.lineJoin = 'round';
    ctx.beginPath();
    pts.forEach((p, i) => {
      const q = toScreen(p);
      if (i) ctx.lineTo(q.x, q.y); else ctx.moveTo(q.x, q.y);
    });
    ctx.stroke();
  }

  function arrow(cfg, size, color) {
    const p = toScreen(cfg), s = size * scale();
    ctx.save();
    ctx.translate(p.x, p.y);
    ctx.rotate(-cfg.th);
    ctx.fillStyle = color;
    ctx.beginPath();
    ctx.moveTo(s, 0);
    ctx.lineTo(-0.6 * s, 0.6 * s);
    ctx.lineTo(-0.3 * s, 0);
    ctx.lineTo(-0.6 * s, -0.6 * s);
    ctx.closePath();
    ctx.fill();
    ctx.restore();
  }

  function draw() {
    const w = canvas.getBoundingClientRect().width;
    ctx.clearRect(0, 0, w, w);
    for (let g = -HALF; g <= HALF; g++) {
      polyline([{ x: g, y: -HALF }, { x: g, y: HALF }], css('--panel-border'), g ? 0.5 : 1.2);
      polyline([{ x: -HALF, y: g }, { x: HALF, y: g }], css('--panel-border'), g ? 0.5 : 1.2);
    }
    const nbhdOn = isNbhd();
    const refuelOn = isRefuel();
    const curRho = nbhdOn ? rho() : 0;
    if (nbhdOn && curRho > 0) {
      const radPx = curRho * scale();
      targets.forEach((t, i) => {
        const p = toScreen(t);
        const vp = sol.visitPoses && sol.visitPoses[i];
        const col = vp ? COLORS[vp.vehicle % COLORS.length] : css('--accent2');
        ctx.save();
        ctx.fillStyle = col;
        ctx.globalAlpha = 0.12;
        ctx.beginPath();
        ctx.arc(p.x, p.y, radPx, 0, 2 * Math.PI);
        ctx.fill();
        ctx.globalAlpha = 0.72;
        ctx.strokeStyle = col;
        ctx.lineWidth = 1.6;
        ctx.stroke();
        ctx.restore();
      });
    }
    if (refuelOn) {
      paths.forEach((path, k) => {
        if (!path.legs || !path.legs.length) return;
        path.legs.forEach((leg) => {
          if (!leg.pts.length) return;
          if (leg.isRefuelLeg) {
            ctx.save();
            ctx.globalAlpha = 0.3;
            polyline(leg.pts, COLORS[k], 3.4);
            ctx.globalAlpha = 1;
            ctx.setLineDash([7, 5]);
            polyline(leg.pts, REFUEL_COLOR, 2.5);
            ctx.restore();
          } else {
            polyline(leg.pts, COLORS[k], 2.5);
          }
        });
      });
    } else {
      paths.forEach((path, k) => { if (path.pts.length) polyline(path.pts, COLORS[k], 2.5); });
    }
    sol.tours.forEach((configs, k) => configs.forEach((c) => arrow(c, 0.22, COLORS[k])));
    if (nbhdOn && curRho > 0) {
      sol.tours.forEach((configs, k) => {
        for (let j = 1; j < configs.length; j++) {
          const vp = toScreen(configs[j]);
          ctx.save();
          ctx.fillStyle = COLORS[k];
          ctx.strokeStyle = css('--bg');
          ctx.lineWidth = 1.5;
          ctx.beginPath();
          ctx.arc(vp.x, vp.y, 4, 0, 2 * Math.PI);
          ctx.fill();
          ctx.stroke();
          ctx.restore();
        }
      });
    }
    const badSet = refuelOn && sol && !sol.feasible && sol.infeasibleTargets ? new Set(sol.infeasibleTargets) : null;
    ctx.font = '600 15px sans-serif';
    targets.forEach((t, i) => {
      const p = toScreen(t);
      if (badSet && badSet.has(i)) {
        ctx.save();
        ctx.strokeStyle = '#c92a2a';
        ctx.lineWidth = 2.2;
        ctx.beginPath();
        ctx.arc(p.x, p.y, 9, 0, 2 * Math.PI);
        ctx.stroke();
        ctx.restore();
      }
      ctx.fillStyle = badSet && badSet.has(i) ? '#c92a2a' : css('--ink');
      ctx.beginPath();
      ctx.arc(p.x, p.y, nbhdOn && curRho > 0 ? 3.5 : 5, 0, 2 * Math.PI);
      ctx.fill();
      ctx.fillText(String(i + 1), p.x + 7, p.y - 7);
    });
    if (refuelOn) {
      const usedRefuel = new Set();
      if (sol && sol.feasible && sol.routes) {
        sol.routes.forEach((rt) => {
          for (let j = 1; j < rt.length; j++) if (rt[j] < refuelDepots.length) usedRefuel.add(rt[j]);
        });
      }
      refuelDepots.forEach((d, i) => {
        const p = toScreen(d);
        if (usedRefuel.has(i)) {
          ctx.save();
          ctx.strokeStyle = REFUEL_COLOR;
          ctx.globalAlpha = 0.45;
          ctx.lineWidth = 2;
          ctx.strokeRect(p.x - 11, p.y - 11, 22, 22);
          ctx.restore();
        }
        ctx.fillStyle = REFUEL_COLOR;
        ctx.fillRect(p.x - 7, p.y - 7, 14, 14);
        ctx.strokeStyle = css('--bg');
        ctx.lineWidth = 1.6;
        ctx.strokeRect(p.x - 4, p.y - 4, 8, 8);
        ctx.fillStyle = REFUEL_COLOR;
        ctx.fillText('D' + (i + 1), p.x + 11, p.y + 16);
      });
    } else {
      depots.forEach((d, i) => {
        const p = toScreen(d);
        ctx.fillStyle = css('--ink');
        ctx.fillRect(p.x - 7, p.y - 7, 14, 14);
        ctx.fillText(String.fromCharCode(65 + i), p.x + 10, p.y + 16);
      });
    }
    if (ctl.animate.checked) {
      // All vehicles move at the same speed and repeat their own tours.
      paths.forEach(({ pts, cum }, k) => {
        if (pts.length < 2) return;
        const totalLen = cum[cum.length - 1];
        if (totalLen <= 1e-9) {
          arrow(pts[0], 0.4, COLORS[k]);
          return;
        }
        const s = travelled % totalLen;
        let i = 1;
        while (i < cum.length - 1 && cum[i] < s) i++;
        const a = pts[i - 1], b = pts[i], f = cum[i] > cum[i - 1] ? (s - cum[i - 1]) / (cum[i] - cum[i - 1]) : 0;
        arrow({ x: a.x + f * (b.x - a.x), y: a.y + f * (b.y - a.y), th: b.th }, 0.4, COLORS[k]);
      });
    }
    if (refuelOn) drawFuelChart();
  }

  function frame(now) {
    if (!ctl.animate.checked) return;
    travelled += 3 * Math.max(0, Math.min(0.05, (now - then) / 1000));
    then = now;
    draw();
    requestAnimationFrame(frame);
  }

  // ---------- pointer input ----------
  function pointer(evt) {
    const rect = canvas.getBoundingClientRect();
    return { x: evt.clientX - rect.left, y: evt.clientY - rect.top };
  }
  const hit = (list, pt) => list.findIndex((t) => {
    const p = toScreen(t);
    return Math.hypot(pt.x - p.x, pt.y - p.y) < 14;
  });

  function syncCount() {
    ctl.count.value = targets.length;
    $('count-val').textContent = targets.length;
  }

  canvas.addEventListener('pointerdown', (evt) => {
    // Finish a pending solve so that the routes match the nodes.
    if (sol.routes.length !== vehicles() || $('len-out').textContent === 'computing') {
      clearTimeout(timer);
      compute(false);
    }
    const activeDepots = isRefuel() ? refuelDepots : depots;
    const pt = pointer(evt), d = hit(activeDepots, pt), i = hit(targets, pt);
    if (evt.shiftKey) {
      if (i >= 0 && targets.length > 3) { targets.splice(i, 1); syncCount(); schedule(); }
      return;
    }
    if (d >= 0 || i >= 0) {
      drag = d >= 0 ? { list: activeDepots, i: d } : { list: targets, i };
      canvas.setPointerCapture(evt.pointerId);
    } else if (targets.length < 20) {
      targets.push(toWorld(pt));
      syncCount();
      schedule();
    }
  });
  canvas.addEventListener('pointermove', (evt) => {
    if (drag === null) return;
    const w = toWorld(pointer(evt));
    drag.list[drag.i] = { x: Math.max(-HALF, Math.min(HALF, w.x)), y: Math.max(-HALF, Math.min(HALF, w.y)) };
    clearTimeout(timer);
    compute(true);
  });
  const release = () => { if (drag !== null) { drag = null; schedule(); } };
  canvas.addEventListener('pointerup', release);
  canvas.addEventListener('pointercancel', release);

  // ---------- controls ----------
  function labels() {
    $('radius-val').textContent = r().toFixed(2);
    $('count-val').textContent = ctl.count.value;
    $('vehicles-val').textContent = ctl.vehicles.value;
    $('depots-val').textContent = ctl.depots.value;
    if ($('rho-val')) $('rho-val').textContent = rho().toFixed(2);
    if ($('fuel-cap-val')) $('fuel-cap-val').textContent = fuelCap().toFixed(1);
    if ($('depot-count-val')) $('depot-count-val').textContent = String(depotCount());
  }
  // There are never more depots than vehicles.
  function fleet() {
    ctl.depots.value = Math.min(+ctl.depots.value, vehicles());
    setDepots(+ctl.depots.value);
  }
  ctl.count.addEventListener('input', () => { setCount(+ctl.count.value); labels(); schedule(); });
  ctl.vehicles.addEventListener('input', () => { fleet(); labels(); schedule(); });
  ctl.depots.addEventListener('input', () => { fleet(); labels(); schedule(); });
  ctl.radius.addEventListener('input', () => { labels(); schedule(); });
  ctl.objective.addEventListener('change', schedule);
  if (ctl.nbhdMode) ctl.nbhdMode.addEventListener('change', () => {
    if (ctl.nbhdMode.checked && ctl.refuelMode) ctl.refuelMode.checked = false;
    syncModeUi();
    labels();
    schedule();
  });
  if (ctl.rho) ctl.rho.addEventListener('input', () => { labels(); schedule(); });
  if (ctl.refuelMode) ctl.refuelMode.addEventListener('change', () => {
    if (ctl.refuelMode.checked && ctl.nbhdMode) ctl.nbhdMode.checked = false;
    syncModeUi();
    labels();
    schedule();
  });
  if (ctl.fuelCap) ctl.fuelCap.addEventListener('input', () => { labels(); schedule(); });
  if (ctl.depotCount) ctl.depotCount.addEventListener('input', () => { setRefuelDepots(depotCount()); labels(); schedule(); });
  ctl.animate.addEventListener('change', () => {
    if (ctl.animate.checked) { then = performance.now(); requestAnimationFrame(frame); } else draw();
  });
  $('new-btn').addEventListener('click', () => {
    const n = targets.length;
    targets = [];
    setCount(n);
    schedule();
  });
  function reset() {
    seed = 3;
    targets = [];
    depots = [];
    refuelDepots = [];
    last = {};
    lastNbhd = {};
    lastRefuel = {};
    ctl.objective.value = 'max';
    ctl.vehicles.value = 3;
    ctl.depots.value = 2;
    ctl.count.value = 10;
    ctl.radius.value = 0.8;
    if (ctl.rho) ctl.rho.value = ctl.rho.defaultValue;
    if (ctl.fuelCap) ctl.fuelCap.value = ctl.fuelCap.defaultValue;
    if (ctl.depotCount) ctl.depotCount.value = ctl.depotCount.defaultValue;
    fleet();
    setRefuelDepots(depotCount());
    setCount(10);
    labels();
    syncModeUi();
  }
  $('reset-btn').addEventListener('click', () => { reset(); schedule(); });

  function resize() {
    const w = canvas.getBoundingClientRect().width, dpr = window.devicePixelRatio || 1;
    canvas.width = w * dpr;
    canvas.height = w * dpr;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    if (sol) draw();
  }
  window.addEventListener('resize', resize);

  reset();
  resize();
  compute(false);

  const clampPos = (v) => Math.max(-HALF, Math.min(HALF, v));
  function parsePairs(str, minN, maxN) {
    if (typeof str !== 'string' || !str) return null;
    const parts = str.split(';');
    if (parts.length < minN || parts.length > maxN) return null;
    const out = [];
    for (let i = 0; i < parts.length; i++) {
      const nums = parts[i].split(',').map(Number);
      if (nums.length !== 2 || !Number.isFinite(nums[0]) || !Number.isFinite(nums[1])) return null;
      out.push({ x: clampPos(nums[0]), y: clampPos(nums[1]) });
    }
    return out;
  }

  (window.__dubinsShareProviders = window.__dubinsShareProviders || []).push({
    get: () => ({
      tgts: targets.map((t) => [t.x, t.y]),
      dpts: depots.map((d) => [d.x, d.y]),
      rdpts: refuelDepots.map((d) => [d.x, d.y]),
    }),
    set: (p) => {
      let changed = false;
      const tList = parsePairs(p.tgts, 3, 20);
      if (tList) {
        targets = tList;
        ctl.count.value = targets.length;
        changed = true;
      }
      const dList = parsePairs(p.dpts, 1, 5);
      if (dList) {
        depots = dList;
        if (vehicles() < depots.length) ctl.vehicles.value = depots.length;
        ctl.depots.value = depots.length;
        changed = true;
      }
      const rList = parsePairs(p.rdpts, 1, 4);
      if (rList) {
        refuelDepots = rList;
        if (ctl.depotCount) ctl.depotCount.value = refuelDepots.length;
        changed = true;
      }
      if (changed) {
        labels();
        clearTimeout(timer);
        last = {};
        lastNbhd = {};
        lastRefuel = {};
        compute(false);
      }
    },
  });
  if (window.DubinsShare && window.DubinsShare.sync) window.DubinsShare.sync();

  (window.__dubinsA11yMarkers = window.__dubinsA11yMarkers || []).push({
    canvas,
    getMarkers: () => {
      const list = [];
      const activeDepots = isRefuel() ? refuelDepots : depots;
      for (let i = 0; i < activeDepots.length && list.length < 12; i++) {
        const idx = i;
        list.push({
          id: 'depot-' + idx,
          label: isRefuel() ? 'Refuel depot D' + (idx + 1) : 'Depot ' + String.fromCharCode(65 + idx),
          step: 0.25,
          canRotate: false,
          screen: () => toScreen((isRefuel() ? refuelDepots : depots)[idx]),
          pos: () => (isRefuel() ? refuelDepots : depots)[idx],
          move: (dx, dy) => {
            const arr = isRefuel() ? refuelDepots : depots;
            if (!arr[idx]) return;
            arr[idx] = { x: clampPos(arr[idx].x + dx), y: clampPos(arr[idx].y + dy) };
            clearTimeout(timer);
            compute(false);
          },
        });
      }
      for (let i = 0; i < targets.length && list.length < 12; i++) {
        const idx = i;
        list.push({
          id: 'target-' + idx,
          label: 'Target ' + (idx + 1),
          step: 0.25,
          canRotate: false,
          screen: () => toScreen(targets[idx]),
          pos: () => targets[idx],
          move: (dx, dy) => {
            if (!targets[idx]) return;
            targets[idx] = { x: clampPos(targets[idx].x + dx), y: clampPos(targets[idx].y + dy) };
            clearTimeout(timer);
            compute(false);
          },
        });
      }
      return list;
    },
  });
  if (window.DubinsA11y && window.DubinsA11y.flush) window.DubinsA11y.flush();
})();
