// Interactive visualizer for dynamic routing of a Dubins vehicle
// (Savla, Frazzoli, and Bullo, IEEE TAC 2008, doi:10.1109/TAC.2008.925814).

(function () {
  'use strict';

  const $ = (id) => document.getElementById(id);
  const TAU = 2 * Math.PI;
  const W = 10.0, H = 8.0, HORIZON = 80.0;
  const canvas = $('canvas');
  const ctx = canvas.getContext('2d');
  const VEHICLE_COLORS = [
    { solid: '#a4450f', faint: 'rgba(164, 69, 15, 0.22)', served: 'rgba(164, 69, 15, 0.28)', tint: 'rgba(164, 69, 15, 0.045)' },
    { solid: '#0b5394', faint: 'rgba(11, 83, 148, 0.22)', served: 'rgba(11, 83, 148, 0.28)', tint: 'rgba(11, 83, 148, 0.045)' },
    { solid: '#2e6b30', faint: 'rgba(46, 107, 48, 0.22)', served: 'rgba(46, 107, 48, 0.28)', tint: 'rgba(46, 107, 48, 0.045)' },
    { solid: '#7b2d8e', faint: 'rgba(123, 45, 142, 0.22)', served: 'rgba(123, 45, 142, 0.28)', tint: 'rgba(123, 45, 142, 0.045)' },
  ];

  const isMulti = () => !!($('multi-mode') && $('multi-mode').checked);

  function syncMultiUi() {
    const on = isMulti();
    if ($('multi-controls')) $('multi-controls').hidden = !on;
    if ($('baseline-row')) $('baseline-row').hidden = !on;
  }

  let sim = null;
  let curT = 30.0;
  let playing = false;
  let rafId = null;
  let lastTs = 0;
  let lastBeadTex = '';

  const width = () => canvas.getBoundingClientRect().width;
  const pad = 28;
  const scale = () => Math.min((width() - 2 * pad) / W, (width() - 2 * pad) / H);
  const origin = () => ({
    x: (width() - W * scale()) * 0.5,
    y: (width() + H * scale()) * 0.5,
  });
  const toScreen = (p) => {
    const o = origin(), s = scale();
    return { x: o.x + p.x * s, y: o.y - p.y * s };
  };

  // Draw exact 4-circular-arc Savla et al. (2008) Fig. 2 bead centered at (cx, cy)
  function drawExactBead(cx, cy, rho, ell, fillCol, strokeCol) {
    const nHalf = 14;
    const halfL = 0.5 * ell;
    ctx.beginPath();
    for (let i = 0; i <= nHalf; i++) {
      const u = -halfL + ell * i / nHalf;
      const yt = DynamicRouting.beadYTop(u, rho, ell);
      const sp = toScreen({ x: cx + u, y: cy + yt });
      if (i === 0) ctx.moveTo(sp.x, sp.y);
      else ctx.lineTo(sp.x, sp.y);
    }
    for (let i = nHalf - 1; i >= 0; i--) {
      const u = -halfL + ell * i / nHalf;
      const yt = DynamicRouting.beadYTop(u, rho, ell);
      const sp = toScreen({ x: cx + u, y: cy - yt });
      ctx.lineTo(sp.x, sp.y);
    }
    ctx.closePath();
    if (fillCol) {
      ctx.fillStyle = fillCol;
      ctx.fill();
    }
    if (strokeCol) {
      ctx.strokeStyle = strokeCol;
      ctx.lineWidth = 0.85;
      ctx.stroke();
    }
  }

  // Draw the exact staggered brickwork bead tiling clipped to [x0, x0+wReg] x [y0, y0+hReg]
  function drawBeadTilingRegion(x0, y0, wReg, hReg, rho, ell, rowStep) {
    const bTL = toScreen({ x: x0, y: y0 + hReg });
    const bBR = toScreen({ x: x0 + wReg, y: y0 });
    ctx.save();
    ctx.beginPath();
    ctx.rect(bTL.x, bTL.y, bBR.x - bTL.x, bBR.y - bTL.y);
    ctx.clip();

    const rMax = Math.ceil(hReg / rowStep) + 1;
    const cMax = Math.ceil(wReg / ell) + 1;
    // Adapt visual opacity when heavy load produces very thin beads
    const dense = rMax > 40;
    const strokeCol = dense ? 'rgba(11, 83, 148, 0.09)' : 'rgba(11, 83, 148, 0.22)';
    const fillEven = dense ? null : 'rgba(11, 83, 148, 0.05)';
    const fillOdd = dense ? null : 'rgba(11, 83, 148, 0.025)';
    const rowStride = rMax > 120 ? Math.ceil(rMax / 100) : 1;

    for (let r = 0; r <= rMax; r += rowStride) {
      const yc = y0 + r * rowStep;
      const sh = (r & 1) ? 0.5 : 0.0;
      const fillCol = (r & 1) ? fillOdd : fillEven;
      for (let c = -1; c <= cMax; c++) {
        const xc = x0 + (c + sh) * ell;
        if (xc + 0.5 * ell < x0 || xc - 0.5 * ell > x0 + wReg) continue;
        drawExactBead(xc, yc, rho, ell, fillCol, strokeCol);
      }
    }
    ctx.restore();
  }

  function drawVehicleTriangle(pose, fillColor) {
    const vp = toScreen(pose);
    ctx.save();
    ctx.translate(vp.x, vp.y);
    ctx.rotate(-pose.th);
    ctx.fillStyle = fillColor;
    ctx.strokeStyle = '#1c1c1c';
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    ctx.moveTo(11, 0);
    ctx.lineTo(-7, -6);
    ctx.lineTo(-4, 0);
    ctx.lineTo(-7, 6);
    ctx.closePath();
    ctx.fill();
    ctx.stroke();
    ctx.restore();
  }

  function ringMark(sp, color) {
    ctx.fillStyle = '#faf8f2';
    ctx.strokeStyle = color;
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.arc(sp.x, sp.y, 5.5, 0, TAU);
    ctx.fill();
    ctx.stroke();
  }

  // Key below the region: waiting and served targets, recent path, bead tiling.
  function drawLegend(multi) {
    const bottom = toScreen({ x: 0, y: 0 }).y, left = toScreen({ x: 0, y: 0 }).x;
    const regW = W * scale();
    const step = Math.min(170, regW / 3);
    ctx.save();
    ctx.font = '14px serif';
    const wWait = 22 + ctx.measureText('waiting target').width;
    const wServ = 22 + ctx.measureText('served target').width;
    const wPath = 32 + ctx.measureText('path, last 18 s').width;
    const label = (text, x, yy) => { ctx.fillStyle = '#1c1c1c'; ctx.fillText(text, x, yy + 5); };
    if (step >= Math.max(wWait, wServ) + 8 && left + 2 * step + wPath <= width() - 6) {
      const y = bottom + 24;
      ctx.fillStyle = multi ? '#1c1c1c' : '#0b5394';
      ctx.beginPath(); ctx.arc(left + 8, y, 7.5, 0, TAU); ctx.fill();
      label('waiting target', left + 22, y);
      ringMark({ x: left + step + 8, y }, multi ? '#1c1c1c' : '#2e6b30');
      label('served target', left + step + 22, y);
      ctx.strokeStyle = multi ? '#1c1c1c' : '#a4450f'; ctx.lineWidth = 2.6;
      ctx.beginPath(); ctx.moveTo(left + 2 * step, y); ctx.lineTo(left + 2 * step + 24, y); ctx.stroke();
      label('path, last 18 s', left + 2 * step + 32, y);
    } else {
      ctx.font = '13px serif';
      const y1 = bottom + 17, y2 = bottom + 37;
      const x2 = left + Math.max(128, regW * 0.52);
      ctx.fillStyle = multi ? '#1c1c1c' : '#0b5394';
      ctx.beginPath(); ctx.arc(left + 7, y1, 6.5, 0, TAU); ctx.fill();
      label('waiting target', left + 19, y1);
      ringMark({ x: x2 + 7, y: y1 }, multi ? '#1c1c1c' : '#2e6b30');
      label('served target', x2 + 19, y1);
      ctx.strokeStyle = multi ? '#1c1c1c' : '#a4450f'; ctx.lineWidth = 2.6;
      ctx.beginPath(); ctx.moveTo(left, y2); ctx.lineTo(left + 22, y2); ctx.stroke();
      label('path, last 18 s', left + 28, y2);
    }
    ctx.restore();
  }

  function renderMulti() {
    const w = width();
    ctx.clearRect(0, 0, w, w);
    if (!sim) return;

    // Region boundary [0, W] x [0, H]
    const bTL = toScreen({ x: 0, y: H }), bBR = toScreen({ x: W, y: 0 });
    ctx.fillStyle = '#faf8f2';
    ctx.fillRect(bTL.x, bTL.y, bBR.x - bTL.x, bBR.y - bTL.y);

    // Subtle per-subregion tint
    for (let k = 0; k < sim.subregions.length; k++) {
      const sr = sim.subregions[k];
      const sTL = toScreen({ x: sr.x0, y: sr.y0 + sr.h });
      const sBR = toScreen({ x: sr.x0 + sr.w, y: sr.y0 });
      ctx.fillStyle = VEHICLE_COLORS[k % VEHICLE_COLORS.length].tint;
      ctx.fillRect(sTL.x, sTL.y, sBR.x - sTL.x, sBR.y - sTL.y);
    }

    // Bead tiling inside each strip (when toggled)
    if ($('show-beads').checked) {
      const bt = sim.bead;
      for (let k = 0; k < sim.subregions.length; k++) {
        const sr = sim.subregions[k];
        drawBeadTilingRegion(sr.x0, sr.y0, sr.w, sr.h, sim.rho, bt.ell, bt.rowStep);
      }
    }

    // Dashed subregion partition boundaries and labels
    ctx.save();
    ctx.setLineDash([6, 4]);
    ctx.strokeStyle = 'rgba(68, 68, 68, 0.55)';
    ctx.lineWidth = 1.2;
    for (let k = 1; k < sim.subregions.length; k++) {
      const yDiv = sim.subregions[k].y0;
      const pL = toScreen({ x: 0, y: yDiv });
      const pR = toScreen({ x: W, y: yDiv });
      ctx.beginPath();
      ctx.moveTo(pL.x, pL.y);
      ctx.lineTo(pR.x, pR.y);
      ctx.stroke();
    }
    ctx.restore();

    ctx.strokeStyle = '#888276';
    ctx.lineWidth = 1.6;
    ctx.strokeRect(bTL.x, bTL.y, bBR.x - bTL.x, bBR.y - bTL.y);

    // Subregion labels (Q1..Qm)
    ctx.save();
    ctx.font = '600 12px ui-monospace, Menlo, Consolas, monospace';
    ctx.textBaseline = 'top';
    for (let k = 0; k < sim.subregions.length; k++) {
      const sr = sim.subregions[k];
      const lbl = toScreen({ x: sr.x0, y: sr.y0 + sr.h });
      ctx.fillStyle = VEHICLE_COLORS[k % VEHICLE_COLORS.length].solid;
      ctx.fillText('Q' + (k + 1), lbl.x + 6, lbl.y + 4);
    }
    ctx.restore();

    // Draw each vehicle's path up to curT and record its current pose
    const vehiclePoses = [];
    for (let k = 0; k < sim.vehicles.length; k++) {
      const veh = sim.vehicles[k];
      const col = VEHICLE_COLORS[k % VEHICLE_COLORS.length];
      let pose = veh.initialPose;
      for (let i = 0; i < veh.segments.length; i++) {
        const seg = veh.segments[i];
        if (seg.t0 > curT) break;
        const isRecent = curT - seg.t1 < 18.0;
        const pts = DynamicRouting.sampleDubins(seg.p0, seg.path, 0.14);
        const frac = seg.t1 > seg.t0 ? Math.min(1, Math.max(0, (curT - seg.t0) / (seg.t1 - seg.t0))) : 1;
        const maxIdx = Math.min(pts.length - 1, Math.max(1, Math.floor(frac * (pts.length - 1))));
        ctx.strokeStyle = isRecent ? col.solid : col.faint;
        ctx.lineWidth = isRecent ? 2.2 : 1.1;
        ctx.beginPath();
        for (let j = 0; j <= maxIdx; j++) {
          const sp = toScreen(pts[j]);
          if (j) ctx.lineTo(sp.x, sp.y);
          else ctx.moveTo(sp.x, sp.y);
        }
        ctx.stroke();
        if (seg.t1 >= curT) {
          pose = DynamicRouting.poseAtDistance(seg.p0, seg.path, curT - seg.t0);
          break;
        } else {
          pose = pts[pts.length - 1];
        }
      }
      vehiclePoses.push(pose);
    }

    // Build fleet served map up to curT
    const servedMap = new Map();
    let servedCount = 0, waitSum = 0;
    for (let i = 0; i < sim.served.length; i++) {
      const s = sim.served[i];
      if (s.tSrv <= curT) {
        servedMap.set(s.id, s);
        servedCount++;
        waitSum += s.wait;
      }
    }

    // Draw targets arrived by curT, color-coded by assigned subregion
    let activeQueue = 0;
    for (let i = 0; i < sim.arrivals.length; i++) {
      const a = sim.arrivals[i];
      if (a.tArr > curT) break;
      const sp = toScreen(a);
      const col = VEHICLE_COLORS[a.vehicleIdx % VEHICLE_COLORS.length];
      if (servedMap.has(a.id)) {
        ringMark(sp, col.solid);
      } else {
        activeQueue++;
        ctx.fillStyle = col.solid;
        ctx.strokeStyle = '#faf8f2';
        ctx.lineWidth = 1.5;
        ctx.beginPath();
        ctx.arc(sp.x, sp.y, 5.4, 0, TAU);
        ctx.fill();
        ctx.stroke();
      }
    }

    drawLegend(true);

    // Draw all m vehicle triangles
    for (let k = 0; k < vehiclePoses.length; k++) {
      drawVehicleTriangle(vehiclePoses[k], VEHICLE_COLORS[k % VEHICLE_COLORS.length].solid);
    }

    // Update readouts
    $('time-val').textContent = curT.toFixed(1) + ' s';
    $('served-out').textContent = `${servedCount} served, ${activeQueue} waiting (${sim.m} vehicles)`;
    const avgW = servedCount > 0 ? waitSum / servedCount : 0;
    $('wait-out').textContent = servedCount > 0 ? avgW.toFixed(2) + ' s' : '\u2013';
    $('total-wait-out').textContent = sim.meanWait.toFixed(2) + ' s (' + sim.served.length + ' / ' + sim.arrivals.length + ')';
    const baseWait = sim.baseline.meanWait;
    if (sim.baseline.served.length > 0 && baseWait > 1e-9) {
      const pct = ((sim.meanWait - baseWait) / baseWait) * 100;
      const absStr = Math.abs(pct).toFixed(1);
      const deltaStr = absStr === '0.0' ? ' (0.0%)' : (pct < 0 ? ' (-' + absStr + '%)' : ' (+' + absStr + '%)');
      $('baseline-out').textContent = baseWait.toFixed(2) + ' s' + deltaStr;
    } else {
      $('baseline-out').textContent = '\u2013';
    }
    const beadTxt = 'l = ' + sim.bead.ell.toFixed(2) + ', w = ' + sim.bead.w.toFixed(3) + ' (' + sim.bead.nCols + ' x ' + sim.bead.subRows + ' / strip)';
    if (beadTxt !== lastBeadTex) {
      lastBeadTex = beadTxt;
      $('bead-out').textContent = beadTxt;
    }
    $('lb-out').textContent = sim.bead.lowerBound.toFixed(2) + ' s';
  }

  function render() {
    if (sim && sim.multi) {
      renderMulti();
      return;
    }
    const w = width();
    ctx.clearRect(0, 0, w, w);
    if (!sim) return;

    // Region boundary [0, W] x [0, H]
    const bTL = toScreen({ x: 0, y: H }), bBR = toScreen({ x: W, y: 0 });
    ctx.fillStyle = '#faf8f2';
    ctx.fillRect(bTL.x, bTL.y, bBR.x - bTL.x, bBR.y - bTL.y);
    ctx.strokeStyle = '#888276';
    ctx.lineWidth = 1.6;
    ctx.strokeRect(bTL.x, bTL.y, bBR.x - bTL.x, bBR.y - bTL.y);

    // Exact staggered 4-arc bead tiling (Savla et al. 2008, Figs. 2-3)
    if ($('show-beads').checked) {
      const bt = sim.bead;
      drawBeadTilingRegion(0, 0, W, H, sim.rho, bt.ell, bt.rowStep);
    }

    // Draw Dubins vehicle path up to curT (recent trail solid, older trail faint)
    let vehiclePose = sim.initialPose || { x: 0.5 * W, y: 0.5 * H, th: 0 };
    for (let i = 0; i < sim.segments.length; i++) {
      const seg = sim.segments[i];
      if (seg.t0 > curT) break;
      const isRecent = curT - seg.t1 < 18.0;
      const pts = DynamicRouting.sampleDubins(seg.p0, seg.path, 0.14);
      const frac = seg.t1 > seg.t0 ? Math.min(1, Math.max(0, (curT - seg.t0) / (seg.t1 - seg.t0))) : 1;
      const maxIdx = Math.max(1, Math.floor(frac * (pts.length - 1)));
      ctx.strokeStyle = isRecent ? '#a4450f' : 'rgba(164, 69, 15, 0.22)';
      ctx.lineWidth = isRecent ? 3 : 1.2;
      ctx.beginPath();
      for (let k = 0; k <= maxIdx; k++) {
        const sp = toScreen(pts[k]);
        if (k) ctx.lineTo(sp.x, sp.y);
        else ctx.moveTo(sp.x, sp.y);
      }
      ctx.stroke();
      if (seg.t1 >= curT) {
        vehiclePose = DynamicRouting.poseAtDistance(seg.p0, seg.path, curT - seg.t0);
        break;
      } else {
        vehiclePose = pts[pts.length - 1];
      }
    }

    // Build served map up to curT
    const servedMap = new Map();
    let servedCount = 0, waitSum = 0;
    for (let i = 0; i < sim.served.length; i++) {
      const s = sim.served[i];
      if (s.tSrv <= curT) {
        servedMap.set(s.id, s);
        servedCount++;
        waitSum += s.wait;
      }
    }

    // Draw targets arrived by curT
    let activeQueue = 0;
    for (let i = 0; i < sim.arrivals.length; i++) {
      const a = sim.arrivals[i];
      if (a.tArr > curT) break;
      const sp = toScreen(a);
      if (servedMap.has(a.id)) {
        ringMark(sp, '#2e6b30');
      } else {
        activeQueue++;
        ctx.fillStyle = '#0b5394';
        ctx.strokeStyle = '#faf8f2';
        ctx.lineWidth = 1.5;
        ctx.beginPath();
        ctx.arc(sp.x, sp.y, 7.5, 0, TAU);
        ctx.fill();
        ctx.stroke();
      }
    }

    drawLegend(false);

    // Draw vehicle triangle at vehiclePose
    const vp = toScreen(vehiclePose);
    ctx.save();
    ctx.translate(vp.x, vp.y);
    ctx.rotate(-vehiclePose.th);
    ctx.fillStyle = '#a4450f';
    ctx.strokeStyle = '#1c1c1c';
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    ctx.moveTo(11, 0);
    ctx.lineTo(-7, -6);
    ctx.lineTo(-4, 0);
    ctx.lineTo(-7, 6);
    ctx.closePath();
    ctx.fill();
    ctx.stroke();
    ctx.restore();

    // Update readouts
    $('time-val').textContent = curT.toFixed(1) + ' s';
    $('served-out').textContent = `${servedCount} served, ${activeQueue} waiting`;
    const avgW = servedCount > 0 ? waitSum / servedCount : 0;
    $('wait-out').textContent = servedCount > 0 ? avgW.toFixed(2) + ' s' : '\u2013';
    $('total-wait-out').textContent = sim.meanWait.toFixed(2) + ' s (' + sim.served.length + ' / ' + sim.arrivals.length + ')';
    const beadTxt = 'l = ' + sim.bead.ell.toFixed(2) + ', w = ' + sim.bead.w.toFixed(3) + ' (' + sim.bead.nCols + ' x ' + sim.bead.nRows + ' staggered)';
    if (beadTxt !== lastBeadTex) {
      lastBeadTex = beadTxt;
      $('bead-out').textContent = beadTxt;
    }
    $('lb-out').textContent = sim.bead.lowerBound.toFixed(2) + ' s';
  }

  function runSim() {
    syncMultiUi();
    const policy = $('policy').value;
    const rho = parseFloat($('rho').value);
    const lam = parseFloat($('lambda').value);
    const seed = parseInt($('seed').value, 10);
    $('rho-val').textContent = rho.toFixed(2);
    $('lambda-val').textContent = lam.toFixed(2);
    if (isMulti()) {
      const vehicles = parseInt($('vehicles').value, 10);
      $('vehicles-val').textContent = String(vehicles);
      sim = DynamicRouting.simulateMulti({ W, H, rho, lam, horizon: HORIZON, policy, seed, vehicles });
    } else {
      if ($('baseline-out')) $('baseline-out').textContent = '\u2013';
      sim = DynamicRouting.simulate({ W, H, rho, lam, horizon: HORIZON, policy, seed });
    }
    render();
  }

  function stopAnim() {
    playing = false;
    if (rafId !== null) { cancelAnimationFrame(rafId); rafId = null; }
    $('play-btn').textContent = 'Animate';
  }

  function tick(ts) {
    if (!playing) return;
    const dt = lastTs ? Math.min(0.05, (ts - lastTs) / 1000) : 0;
    lastTs = ts;
    curT += dt * 4.0;
    if (curT >= HORIZON) {
      curT = HORIZON;
      $('time-slider').value = curT.toFixed(1);
      render();
      stopAnim();
      return;
    }
    $('time-slider').value = curT.toFixed(1);
    render();
    rafId = requestAnimationFrame(tick);
  }

  function resize() {
    const dpr = window.devicePixelRatio || 1;
    const w = width();
    canvas.width = canvas.height = w * dpr;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    render();
  }

  window.addEventListener('resize', resize);
  $('policy').addEventListener('change', runSim);
  $('rho').addEventListener('input', runSim);
  $('lambda').addEventListener('input', runSim);
  $('seed').addEventListener('change', runSim);
  $('show-beads').addEventListener('change', render);
  if ($('multi-mode')) $('multi-mode').addEventListener('change', runSim);
  if ($('vehicles')) $('vehicles').addEventListener('input', runSim);
  $('time-slider').addEventListener('input', () => {
    stopAnim();
    curT = parseFloat($('time-slider').value);
    render();
  });
  $('play-btn').addEventListener('click', () => {
    if (playing) { stopAnim(); return; }
    if (curT >= HORIZON - 0.1) curT = 0;
    playing = true;
    lastTs = 0;
    $('play-btn').textContent = 'Pause';
    rafId = requestAnimationFrame(tick);
  });
  $('reset-btn').addEventListener('click', () => {
    stopAnim();
    $('policy').value = 'bta';
    $('rho').value = '1.0';
    $('lambda').value = '0.35';
    $('seed').value = '42';
    if ($('vehicles')) $('vehicles').value = '2';
    curT = 30.0;
    $('time-slider').value = '30';
    runSim();
  });

  resize();
  runSim();
})();
