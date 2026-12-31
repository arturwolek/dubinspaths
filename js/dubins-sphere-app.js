// Visualizer for Dubins paths on a sphere (orthographic projection).

(function () {
  const $ = id => document.getElementById(id);
  const canvas = $('canvas'), ctx = canvas.getContext('2d');
  const COLORS = {
    LGL: '#a4450f', RGR: '#0b5394', LGR: '#2e6b30', RGL: '#6a3d9a', LRL: '#b8860b', RLR: '#c2185b',
    LRLR: '#00796b', RLRL: '#5d4037', LRLRL: '#455a64', RLRLR: '#827717',
    LG: '#a4450f', RG: '#0b5394', LR: '#b8860b', RL: '#c2185b',
  };
  const IDS = ['radius', 'start-head', 'goal-lat', 'goal-lon', 'goal-head'];
  const DEFAULTS = IDS.map(id => $(id).defaultValue);
  const CLOTHOID_IDS = ['clothoid-k0', 'clothoid-alpha', 'clothoid-len'];
  const CLOTHOID_DEFAULTS = CLOTHOID_IDS.map(id => $(id).defaultValue);
  // Values of the sliders, in the order of IDS.
  const EXAMPLES = { 'ex-cccc': [0.55, 0, 50, 170, -159], 'ex-pi': [0.75, 0, 40, -101, -110] };
  const rad = d => d * Math.PI / 180;
  // selected is null while the shortest candidate is followed.
  let yaw = rad(30), pitch = rad(20), size = 0, drag = null, selected = null, travel = null, playing = null;

  // Returns screen coordinates and whether the point faces the viewer.
  function project(p) {
    const c = Math.cos(yaw), s = Math.sin(yaw), cp = Math.cos(pitch), sp = Math.sin(pitch);
    const depth = c * p[0] + s * p[1], right = -s * p[0] + c * p[1];
    const up = cp * p[2] - sp * depth, k = 0.46 * size;
    return { x: size / 2 + k * right, y: size / 2 - k * up, front: cp * depth + sp * p[2] >= 0 };
  }

  function curve(points, color, width) {
    const q = points.map(project);
    ctx.strokeStyle = color; ctx.lineWidth = width;
    for (const front of [false, true]) {
      ctx.globalAlpha = front ? 1 : 0.25;
      ctx.beginPath();
      for (let i = 1; i < q.length; i++) {
        if (q[i].front !== front) continue;
        ctx.moveTo(q[i - 1].x, q[i - 1].y); ctx.lineTo(q[i].x, q[i].y);
      }
      ctx.stroke();
    }
    ctx.globalAlpha = 1;
  }

  function graticule() {
    ctx.strokeStyle = '#999'; ctx.lineWidth = 1;
    ctx.beginPath(); ctx.arc(size / 2, size / 2, 0.46 * size, 0, 7); ctx.stroke();
    const pt = (lat, lon) => [Math.cos(lat) * Math.cos(lon), Math.cos(lat) * Math.sin(lon), Math.sin(lat)];
    for (let lat = -60; lat <= 60; lat += 30) curve(Array.from({ length: 121 }, (_, i) => pt(rad(lat), rad(3 * i))), '#cccccc', 1);
    for (let lon = 0; lon < 360; lon += 30) curve(Array.from({ length: 61 }, (_, i) => pt(rad(3 * i - 90), rad(lon))), '#cccccc', 1);
  }

  function dot(p, radius, fill, stroke) {
    const q = project(p);
    ctx.globalAlpha = q.front ? 1 : 0.3;
    ctx.beginPath(); ctx.arc(q.x, q.y, radius, 0, 7);
    ctx.fillStyle = fill; ctx.fill();
    ctx.strokeStyle = stroke || fill; ctx.lineWidth = 1.5; ctx.stroke();
    ctx.globalAlpha = 1;
    return q;
  }

  const position = R => [R[0][0], R[1][0], R[2][0]];
  // Point a short great circle distance from R along its heading.
  const ahead = (R, d) => [0, 1, 2].map(j => Math.cos(d) * R[j][0] + Math.sin(d) * R[j][1]);

  function marker(R, label) {
    curve(Array.from({ length: 11 }, (_, i) => ahead(R, 0.02 * i)), '#1c1c1c', 3);
    const p = dot(position(R), 5, '#1c1c1c');
    ctx.globalAlpha = p.front ? 1 : 0.3;
    ctx.fillStyle = '#1c1c1c';
    ctx.font = '15px serif';
    ctx.fillText(label, p.x + 8, p.y + 16);
    ctx.globalAlpha = 1;
  }

  // Configuration after the arc length s along a path.
  function along(R, sol, r, s) {
    for (let i = 0; i < sol.angles.length; i++) {
      const rate = sol.word[i] === 'G' ? 1 : r, phi = Math.min(sol.angles[i], s / rate);
      R = DubinsSphere.mul(R, DubinsSphere.rot(DubinsSphere.axis(sol.word[i], r), phi));
      s -= phi * rate;
      if (s <= 0) break;
    }
    return R;
  }

  function stop() {
    if (playing) cancelAnimationFrame(playing);
    playing = null; travel = null;
    $('play-btn').textContent = 'Animate';
  }

  function syncMode() {
    const free = $('free-heading').checked;
    const cloth = $('spherical-clothoid').checked;
    $('radius-control').hidden = cloth;
    $('goal-lat-control').hidden = cloth;
    $('goal-lon-control').hidden = cloth;
    $('goal-head-control').hidden = cloth;
    $('cand-control').hidden = cloth;
    $('clothoid-controls').hidden = !cloth;
    $('goal-head').disabled = free && !cloth;
    $('goal-head-control').style.opacity = (free && !cloth) ? '0.45' : '';
    $('head-row').hidden = !(free && !cloth);
    $('show-all-label').textContent = cloth ? 'Compare with Dubins path' : 'Show all candidates';
  }

  function drawClothoid(R0) {
    const [k0, alpha, L] = CLOTHOID_IDS.map(id => parseFloat($(id).value));
    $('clothoid-k0-val').textContent = k0.toFixed(2);
    $('clothoid-alpha-val').textContent = alpha.toFixed(2);
    $('clothoid-len-val').textContent = L.toFixed(1);
    const cl = DubinsSphere.clothoidSample(R0, k0, alpha, L, 0.02);
    const showCompare = $('show-all').checked;
    let cmpSol = null;
    if (showCompare && cl.rEff >= 0.05 && cl.rEff <= DubinsSphere.R_MAX - 1e-4) {
      const dSols = DubinsSphere.candidates(R0, cl.Rf, cl.rEff);
      if (dSols.length) cmpSol = dSols[0];
    }

    ctx.clearRect(0, 0, size, size);
    graticule();
    if (cmpSol) curve(DubinsSphere.sample(R0, cmpSol.word, cmpSol.angles, cl.rEff, 0.02), '#a4450f', 1.8);
    curve(cl.pts, '#0b5394', 4);
    $('word-out').textContent = 'Spherical clothoid';
    $('len-out').textContent = L.toFixed(3);
    let segTxt = 'k(0) = ' + k0.toFixed(2) + ', k(L) = ' + cl.kEnd.toFixed(2) + ', r_eff = ' + cl.rEff.toFixed(3);
    if (cmpSol) segTxt += '; Dubins (' + cmpSol.word + '): ' + cmpSol.cost.toFixed(3);
    $('seg-out').textContent = segTxt;
    marker(R0, 'start');
    marker(cl.Rf, 'end');
    if (travel !== null) {
      const R = DubinsSphere.clothoidAt(R0, k0, alpha, travel * L, 0.01);
      curve(Array.from({ length: 11 }, (_, i) => ahead(R, 0.012 * i)), '#d32f2f', 3);
      dot(position(R), 6, '#d32f2f');
    }
  }

  function draw() {
    const [r, h0, lat, lon, h1] = IDS.map(id => parseFloat($(id).value));
    const free = $('free-heading').checked;
    const cloth = $('spherical-clothoid').checked;
    $('start-head-val').textContent = $('start-head').value + ' deg';
    const R0 = DubinsSphere.frame(0, 0, rad(h0));
    if (cloth) { drawClothoid(R0); return; }
    $('radius-val').textContent = r.toFixed(2);
    $('goal-lat-val').textContent = $('goal-lat').value + ' deg';
    $('goal-lon-val').textContent = $('goal-lon').value + ' deg';
    $('goal-head-val').textContent = free ? 'free' : ($('goal-head').value + ' deg');
    const Xf = [Math.cos(rad(lat)) * Math.cos(rad(lon)), Math.cos(rad(lat)) * Math.sin(rad(lon)), Math.sin(rad(lat))];
    const R1 = free ? null : DubinsSphere.frame(rad(lat), rad(lon), rad(h1));
    const sols = free ? DubinsSphere.candidatesFree(R0, Xf, r) : DubinsSphere.candidates(R0, R1, r);
    const chosen = sols.find(s => s.word === selected) || sols[0];
    const showAll = $('show-all').checked;

    ctx.clearRect(0, 0, size, size);
    graticule();
    const list = $('cand-list');
    list.textContent = '';
    sols.forEach((s, i) => {
      const lab = document.createElement('label'), box = document.createElement('input'), txt = document.createElement('span');
      box.type = 'radio'; box.name = 'cand'; box.checked = s === chosen;
      box.addEventListener('change', () => { selected = i === 0 ? null : s.word; stop(); draw(); });
      txt.textContent = ' ' + s.word + ': ' + s.cost.toFixed(3) + (i === 0 ? ' (shortest)' : '');
      txt.style.color = COLORS[s.word]; txt.style.fontWeight = s === chosen ? '600' : '400';
      lab.style.display = 'block';
      lab.append(box, txt); list.append(lab);
    });
    ctx.setLineDash([7, 6]);
    if (showAll) sols.forEach(s => {
      if (s !== chosen) curve(DubinsSphere.sample(R0, s.word, s.angles, r, 0.02), COLORS[s.word], 1.5);
    });
    ctx.setLineDash([]);
    if (chosen) {
      ctx.setLineDash(chosen.cost > sols[0].cost + 1e-6 ? [7, 6] : []);
      curve(DubinsSphere.sample(R0, chosen.word, chosen.angles, r, 0.02), COLORS[chosen.word], 4);
      ctx.setLineDash([]);
      // Switching points between arcs.
      let s = 0;
      chosen.angles.slice(0, -1).forEach((phi, i) => {
        s += phi * (chosen.word[i] === 'G' ? 1 : r);
        dot(position(along(R0, chosen, r, s)), 3.5, '#ffffff', '#1c1c1c');
      });
    }
    $('word-out').textContent = chosen ? chosen.word : '\u2013';
    $('len-out').textContent = chosen ? chosen.cost.toFixed(3) : '\u2013';
    if (free) {
      const ah = chosen ? DubinsSphere.headingAt(chosen.Rf, rad(lat), rad(lon)) * 180 / Math.PI : null;
      $('head-out').textContent = ah !== null ? ah.toFixed(1) + ' deg' : '\u2013';
    }
    $('seg-out').textContent = chosen
      ? 'arc angles: ' + chosen.angles.map((a, i) => chosen.word[i] + ' ' + (a * 180 / Math.PI).toFixed(1) + ' deg').join(', ')
      : '';
    marker(R0, 'start');
    if (free) {
      if (chosen) marker(chosen.Rf, 'goal');
      else dot(Xf, 5, '#1c1c1c');
    } else {
      marker(R1, 'goal');
    }
    if (chosen && travel !== null) {
      const R = along(R0, chosen, r, travel * chosen.cost);
      curve(Array.from({ length: 11 }, (_, i) => ahead(R, 0.012 * i)), '#d32f2f', 3);
      dot(position(R), 6, '#d32f2f');
    }
  }

  // In the animation, the vehicle moves 0.8 length units per second.
  function play() {
    if (playing) { stop(); draw(); return; }
    let last = null;
    travel = 0;
    $('play-btn').textContent = 'Stop';
    const tick = t => {
      const length = parseFloat($('len-out').textContent) || 1;
      if (last !== null) travel = Math.min(1, travel + 0.8 * (t - last) / 1000 / length);
      last = t;
      draw();
      if (travel < 1) playing = requestAnimationFrame(tick);
      else { playing = null; $('play-btn').textContent = 'Animate'; }
    };
    playing = requestAnimationFrame(tick);
  }

  function set(values) {
    IDS.forEach((id, i) => { $(id).value = values[i]; });
    yaw = rad(30); pitch = rad(20); selected = null;
    stop();
    draw();
  }

  function resize() {
    size = canvas.getBoundingClientRect().width;
    const d = window.devicePixelRatio || 1;
    canvas.width = canvas.height = size * d;
    ctx.setTransform(d, 0, 0, d, 0, 0);
    draw();
  }

  canvas.addEventListener('pointerdown', e => { drag = { x: e.clientX, y: e.clientY }; canvas.setPointerCapture(e.pointerId); });
  canvas.addEventListener('pointermove', e => {
    if (!drag) return;
    yaw -= (e.clientX - drag.x) * 0.01;
    pitch = Math.max(-1.5, Math.min(1.5, pitch + (e.clientY - drag.y) * 0.01));
    drag = { x: e.clientX, y: e.clientY };
    draw();
  });
  canvas.addEventListener('pointerup', () => { drag = null; });
  canvas.addEventListener('pointercancel', () => { drag = null; });

  IDS.forEach(id => $(id).addEventListener('input', () => {
    stop();
    draw();
  }));
  CLOTHOID_IDS.forEach(id => $(id).addEventListener('input', () => {
    stop();
    draw();
  }));
  $('free-heading').addEventListener('change', () => {
    if ($('free-heading').checked) $('spherical-clothoid').checked = false;
    selected = null; stop(); syncMode(); draw();
  });
  $('spherical-clothoid').addEventListener('change', () => {
    if ($('spherical-clothoid').checked) $('free-heading').checked = false;
    selected = null; stop(); syncMode(); draw();
  });
  $('show-all').addEventListener('change', draw);
  $('play-btn').addEventListener('click', play);
  Object.keys(EXAMPLES).forEach(id => $(id).addEventListener('click', () => {
    $('free-heading').checked = false;
    $('spherical-clothoid').checked = false;
    syncMode();
    set(EXAMPLES[id]);
  }));
  $('reset-btn').addEventListener('click', () => {
    $('show-all').checked = true;
    $('free-heading').checked = false;
    $('spherical-clothoid').checked = false;
    CLOTHOID_IDS.forEach((id, i) => { $(id).value = CLOTHOID_DEFAULTS[i]; });
    syncMode();
    set(DEFAULTS);
  });
  window.addEventListener('resize', resize);
  syncMode();
  resize();

  (window.__dubinsShareProviders = window.__dubinsShareProviders || []).push({
    get: () => ({ cam: [yaw, pitch], pick: selected || '' }),
    set: (p, params) => {
      let changed = false;
      const raw = params ? params.get('cam') : p.cam;
      if (typeof raw === 'string' && raw) {
        const nums = raw.split(',').map(parseFloat);
        if (nums.length >= 2 && nums.every(Number.isFinite)) {
          yaw = nums[0];
          pitch = Math.max(-1.5, Math.min(1.5, nums[1]));
          changed = true;
        }
      }
      const pk = params ? params.get('pick') : p.pick;
      if (typeof pk === 'string' && pk) {
        selected = pk;
        changed = true;
      }
      if (changed) draw();
    },
  });
  if (window.DubinsShare && window.DubinsShare.sync) window.DubinsShare.sync();

  (window.__dubinsA11yCameras = window.__dubinsA11yCameras || []).push({
    canvas,
    rotate: (dAz, dEl) => {
      yaw -= dAz;
      pitch = Math.max(-1.5, Math.min(1.5, pitch + dEl));
      draw();
    },
  });
  if (window.DubinsA11y && window.DubinsA11y.flush) window.DubinsA11y.flush();
})();
