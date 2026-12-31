// Zoomable tree of the Dubins path families. Selecting a family grows its
// branch and moves the view toward it; the root returns to all families.

(function () {
  // [page, method, optionalModeNote]. No author names: each planner page lists its references.
  const FAMILIES = [
    ['3D and sphere', [
      ['seventh-order-3d', '3D curvature and pitch angle: 7th-order polynomial', 'cubic Hermite comparison and 3D obstacle bypass'],
      ['so3-time-optimal', 'SO(3) time-optimal bang-bang', 'low-authority multi-switch arcs beyond three segments'],
      ['parafoil-circle-homing', 'Second-order parafoil circle homing'],
      ['torus-3d-paths', '3D curvature: turns on tori', 'roll-angle spherical obstacle bypass and close-range 3D CCC'],
      ['parafoil-guidance', 'Parafoil terminal guidance'],
      ['hyperbolic-dubins', 'Dubins paths on the hyperbolic plane'],
      ['curvature-3d', '3D curvature: shortest paths'],
      ['sphere-reeds-shepp', 'Reeds–Shepp vehicle on a sphere'],
      ['csc-3d', '3D curvature: all arc–line–arc paths'],
      ['airplane-wind', 'Flight performance limits: Dubins airplane in wind'],
      ['pitch-yaw-dubins', 'Pitch and yaw rates: full start and goal orientation'],
      ['dubins-airplane', 'Turn radius and climb angle: Dubins airplane', 'steep terrain with safe periodic loiter circles'],
      ['dubins-3d-curvature', '3D curvature and pitch angle: two coupled Dubins paths', '3D elementary clothoid curves'],
      ['chitsaz', 'Turn radius and climb rate: time-optimal Dubins airplane'],
      ['vana-owen', 'Turn radius and pitch angle: horizontal and vertical curves'],
      ['glider-energy', 'Energy-optimal glider paths'],
      ['soaring-paths', 'Gliding with a quadratic glide polar'],
      ['gliding-dubins', 'Gliding after loss of thrust'],
      ['dubins-sphere', 'Dubins vehicle on a sphere', 'generalized free final heading; spherical clothoids']]],
    ['Turning and speed', [
      ['alysoid-paths', 'Bounded-acceleration planar paths', 'arcs of alysoids'],
      ['solar-aircraft', 'Energy-optimal solar-powered aircraft paths'],
      ['heterogeneous-media', 'Dubins paths in heterogeneous media', '3D altitude-dependent turn radius'],
      ['variable-speed', 'Time-optimal variable speed', 'minimum motor energy'],
      ['multiradius', 'Multiple turn radii'],
      ['multispeed', 'Multispeed motion model'],
      ['decaying-speed', 'Decaying speed, maximum kinetic energy'],
      ['asymmetric-dubins', 'Different left and right radii', 'one-sided turning'],
      ['weighted-dubins', 'Weighted turn costs']]],
    ['Reverse and smoothness', [
      ['elastica', 'Euler elastica paths', 'bicycle tracks and Euler soliton'],
      ['sharpness-continuous', 'Sharpness-continuous paths', 'reverse motion'],
      ['minimax-curvature', 'Curves of minimax curvature'],
      ['path-smoothing', 'Path smoothing with Bézier spirals', 'exact-pass waypoint loops'],
      ['reeds-shepp', 'Forward and reverse motion', 'free final heading'],
      ['clothoid', 'Continuous curvature with clothoids', 'Turning Dubins vehicle smooth bank transitions; four-parameter logistic (4PL) corridor paths']]],
    ['Goals and waypoints', [
      ['convex-dubins-hull', 'Convex tours of bounded curvature'],
      ['moving-goal-rendezvous', 'Speed-varying rendezvous with a moving target', 'pose-matching with time-varying wind'],
      ['track-rendezvous', 'Rendezvous on a known track'],
      ['free-heading', 'Free final heading', 'quick selection rule for forced landing'],
      ['dubins-interval', 'Heading intervals'],
      ['three-point', 'Through three points', 'reversing (Reeds-Shepp)'],
      ['path-to-circle', 'Shortest path to a circle', 'arbitrary circle radius with CCC paths'],
      ['path-to-line', 'Shortest path to a line', 'continuous-curvature clothoid return'],
      ['polygon-exit', 'Minimum time to leave a polygon', 'circular exit region'],
      ['arc-to-arc', 'Shortest path from arc to arc'],
      ['point-sequence', 'Path through a sequence of points'],
      ['moving-circle', 'Shortest path to a moving circle'],
      ['moving-point', 'Rendezvous with a moving point'],
      ['racetrack-rendezvous', 'Rendezvous on a racetrack path'],
      ['range-fov', 'Range and field of view at the goal', 'sequential multi-target observation']]],
    ['Tours', [
      ['visibility-dwell-tours', 'Visibility-annulus and dwell-time tours', 'epsilon-constraint Pareto front and greedy baseline'],
      ['dynamic-dtspn', 'Variable-speed Dubins TSPN', 'constant-speed DTSPN baseline comparison'],
      ['wind-coverage', 'Wind-aware polygon survey coverage', 'zero-wind minimum-altitude baseline'],
      ['moving-target-tsp', 'Moving-target Dubins TSP', 'time windows'],
      ['randomized-monitoring', 'Randomized continuous target monitoring'],
      ['variable-speed-tsp', 'Variable-speed Dubins TSP'],
      ['reconnaissance-tour', 'Inspection tour at constant altitude'],
      ['dubins-airplane-tsp', 'Dubins airplane inspection tour', 'constant-altitude entry-pose sampling (PVDTSP)'],
      ['bezier-surveillance', 'Inspection tour with Bézier curves'],
      ['dubins-tsp', 'Dubins traveling salesman problem', 'steady wind (trochoid legs); bidirectional approach angles'],
      ['dtspn', 'TSP with neighborhoods', 'field-of-view heading cones with reverse motion'],
      ['orbiting-dtsp', 'Orbiting Dubins TSP'],
      ['orienteering', 'Dubins orienteering', 'non-zero sensing radius (DOPN); multi-vehicle team orienteering (DTOP)']]],
    ['Timing and length', [
      ['multi-tsp', 'Multi-vehicle Dubins TSP', 'non-zero sensing radius (k-DTSPN); fuel capacity and refueling depots'],
      ['dynamic-routing', 'Dynamic routing for a Dubins vehicle', 'multiple vehicles'],
      ['dubins-steiner', 'Curvature-constrained Steiner trees'],
      ['line-coverage', 'Line coverage with turning costs', 'capacitated multi-route MEM-Turns and exact DP'],
      ['multi-rendezvous', 'Rendezvous of several vehicles', 'circular orbit phasing via two-arc path shaping'],
      ['dubins-coverage', 'Coverage of a region with holes'],
      ['field-coverage', 'Field coverage with headland turns', 'tight-turn skip-track twice-differentiable B-spline turnarounds'],
      ['simultaneous-arrival', 'Arrival timing: smooth, separated paths'],
      ['cooperative-timing', 'Arrival timing: path lengthening'],
      ['prescribed-length', 'Paths of a prescribed length', 'minimum curvature discontinuities (three circular arcs); quadratic Bézier TOA elongation']]],
    ['Wind and obstacles', [
      ['steerable-needles', 'Steerable needles among obstacles (3D)'],
      ['waypoint-gates', 'Lower bounds with Dubins gates'],
      ['hybrid-theta', 'Integral constraints (Hybrid Theta*)'],
      ['state-lattice', 'State lattice search'],
      ['time-risk-multispeed', 'Time-risk multi-speed planning', 'min-time baseline and Time-vs-Risk Pareto curve'],
      ['contact-time-dubins', 'Obstacle-avoiding contact-time Dubins', 'tangent-graph shortest-path comparison'],
      ['convex-curvature-pocket', 'Maximum subset with bounded convex curvature', 'double-offset comparison and contour passes'],
      ['state-time-prm', 'State-time PRM with moving obstacles'],
      ['skid-to-turn', 'Skid-to-turn minimum-time paths in wind'],
      ['maneuver-automaton', 'Maneuver automaton motion planning'],
      ['convex-polygon', 'Path inside a convex polygon', 'reachable region from start'],
      ['dubins-wind', 'Minimum time in uniform wind', 'continuous curvature (bounded bank rate)'],
      ['robust-dubins', 'Feasible paths under disturbances'],
      ['obstacles', 'Sampling-based planning (RRT*)'],
      ['rrtx', 'Anytime replanning (RRTX)'],
      ['tangent-graph', 'Tangent graph among obstacles']]],
  ];
  // Families and planners are shown in alphabetical order.
  FAMILIES.sort((a, b) => a[0].localeCompare(b[0]));
  FAMILIES.forEach(f => f[1].sort((a, b) => a[1].localeCompare(b[1])));

  const map = document.getElementById('family-map'), back = document.getElementById('map-back');
  const SVG = 'http://www.w3.org/2000/svg';
  const make = (tag, attrs, parent) => {
    const el = document.createElementNS(SVG, tag);
    Object.entries(attrs).forEach(([k, v]) => el.setAttribute(k, v));
    if (parent) parent.append(el);
    return el;
  };

  // Optional mode note shown on hover/focus in the interactive tree.
  const noteBar = document.createElement('p');
  noteBar.className = 'hint';
  noteBar.id = 'map-note';
  noteBar.setAttribute('aria-live', 'polite');
  noteBar.style.minHeight = '1.5em';
  noteBar.style.margin = '4px 0 8px';
  map.before(noteBar);

  // The same tree as an indented list, on request and on narrow screens.
  const list = document.createElement('div'), toggle = document.createElement('button');
  list.className = 'fm-list';
  const rootItem = document.createElement('p');
  rootItem.className = 'fm-list-root';
  const rootLink = document.createElement('a');
  rootLink.href = 'dubins-2d.html';
  rootLink.textContent = 'Dubins car (2D)';
  rootItem.append('Root problem: ', rootLink);
  list.append(rootItem);
  FAMILIES.forEach(([name, leaves]) => {
    const d = document.createElement('details'), s = document.createElement('summary');
    s.textContent = name + ' (' + leaves.length + ')';
    d.open = true;
    d.append(s);
    window.subgroups(leaves, leaf => leaf[0]).forEach(([sub, items]) => {
    const group = document.createElement('details'), head = document.createElement('summary'), ul = document.createElement('ul');
    head.textContent = sub + ' (' + items.length + ')';
    group.style.margin = '0.5rem 0 0 0.6rem';
    group.append(head, ul);
    d.append(group);
    items.forEach(([page, method, also]) => {
      const li = document.createElement('li'), a = document.createElement('a');
      a.href = page + '.html'; a.textContent = method;
      li.append(a);
      if (also) {
        const span = document.createElement('span');
        span.style.color = 'var(--ink-faint)';
        span.textContent = ' (also includes: ' + also + ')';
        li.append(span);
      }
      ul.append(li);
    });
    });
    list.append(d);
  });
  map.after(list);
  const narrow = window.matchMedia('(max-width: 760px)').matches;
  toggle.type = 'button';
  toggle.className = 'btn secondary';
  toggle.hidden = narrow;
  back.before(toggle);
  function setList(on) {
    map.hidden = on;
    noteBar.hidden = on;
    list.hidden = !on;
    toggle.textContent = on ? 'Back to the interactive map' : 'View as a list';
    if (on) back.hidden = true;
  }
  toggle.addEventListener('click', () => {
    const on = !map.hidden;
    history.replaceState(null, '', on ? '#list' : location.pathname);
    setList(on);
    if (!on) show(-1);
  });

  const svg = make('svg', { role: 'group', 'aria-label': 'Tree of Dubins path families' }, map);
  const links = make('g', {}, svg), nodes = make('g', {}, svg);
  const curve = (x1, y1, x2, y2) => 'M' + x1 + ' ' + y1 + ' C' + (x1 + 40) + ' ' + y1 + ' ' + (x2 - 40) + ' ' + y2 + ' ' + x2 + ' ' + y2;

  function box(x, y, w, h, lines, cls, action) {
    const g = make(typeof action === 'string' ? 'a' : 'g', { class: 'fm-node ' + cls }, nodes);
    if (typeof action === 'string') g.setAttribute('href', action);
    else {
      g.setAttribute('tabindex', '0'); g.setAttribute('role', 'button');
      g.addEventListener('click', action);
      g.addEventListener('keydown', (e) => { if (e.key === 'Enter' || e.key === ' ') { e.preventDefault(); action(); } });
    }
    make('rect', { x, y: y - h / 2, width: w, height: h, rx: 10 }, g);
    lines.forEach((text, i) => {
      make('text', { x: x + w / 2, y: y + 6 + (i - (lines.length - 1) / 2) * 23, class: i ? 'fm-who' : '' }, g).textContent = text;
    });
    return g;
  }

  const GAP = 86, mid = (FAMILIES.length - 1) * GAP / 2;
  let open = -1, openSub = -1, view = null, frame = 0;
  // A branch shows the groups of one family. A group shows its methods on request.
  const families = FAMILIES.map(([name, leaves], i) => {
    const y = i * GAP;
    const trunk = make('path', { d: curve(170, mid, 230, y) }, links);
    const branch = make('g', { class: 'fm-branch' }, svg);
    const groups = window.subgroups(leaves, leaf => leaf[0]);
    const subs = groups.map(([sub, items], k) => {
      const sy = y + (k - (groups.length - 1) / 2) * 72;
      make('path', { d: curve(480, y, 540, sy) }, branch);
      const lines = [''];
      sub.split(' ').forEach(w => {
        const last = lines[lines.length - 1];
        if (last && (last + ' ' + w).length > 22) lines.push(w);
        else lines[lines.length - 1] = last ? last + ' ' + w : w;
      });
      const node = box(540, sy, 250, 58, lines.slice(0, 1), 'fm-family', () => showSub(openSub === k ? -1 : k));
      node.querySelector('text').remove();
      lines.forEach((text, n) => {
        make('text', { x: 665, y: sy + 6 + (n - (lines.length - 1) / 2) * 22 }, node).textContent = text;
      });
      node.setAttribute('aria-label', sub + ' (' + items.length + ')');
      branch.append(node);
      const set = make('g', { class: 'fm-branch' }, branch);
      items.forEach(([page, method, also], n) => {
        const ly = sy + (n - (items.length - 1) / 2) * 66;
        make('path', { d: curve(790, sy, 850, ly) }, set);
        const leafW = Math.max(460, Math.round(method.length * 9.8 + 44));
        const g = box(850, ly, leafW, 58, [method], 'fm-leaf', page + '.html');
        const tip = also ? method + ' (also includes: ' + also + ')' : method;
        make('title', {}, g).textContent = tip;
        g.setAttribute('aria-label', tip);
        if (also) {
          const showNote = () => { noteBar.textContent = method + ' also includes an optional mode for ' + also + '.'; };
          const clearNote = () => { noteBar.textContent = ''; };
          g.addEventListener('mouseenter', showNote);
          g.addEventListener('focus', showNote);
          g.addEventListener('mouseleave', clearNote);
          g.addEventListener('blur', clearNote);
        }
        set.append(g);
      });
      return { y: sy, size: items.length, node, set };
    });
    const node = box(230, y, 250, 56, [name], 'fm-family', () => show(open === i ? -1 : i));
    return { y, subs, trunk, branch, node };
  });
  const root = box(0, mid, 170, 64, ['Dubins path', '2D car'], 'fm-root', 'dubins-2d.html');
  root.addEventListener('click', (e) => {
    if (open >= 0) { e.preventDefault(); show(-1); }
  });

  // Ease the viewBox from the current view to the target.
  function zoom(target) {
    cancelAnimationFrame(frame);
    if (!view) { view = target; svg.setAttribute('viewBox', view.join(' ')); return; }
    const from = view.slice(), t0 = performance.now();
    const step = (now) => {
      const u = Math.min((now - t0) / 650, 1), e = u * u * (3 - 2 * u);
      view = from.map((v, k) => v + e * (target[k] - v));
      svg.setAttribute('viewBox', view.join(' '));
      if (u < 1) frame = requestAnimationFrame(step);
    };
    frame = requestAnimationFrame(step);
  }

  // Fit the view to the open family and, if one is open, its group.
  function frameView() {
    if (open < 0) { zoom([-60, -50, 600, 2 * mid + 100]); return; }
    const f = families[open], s = f.subs[openSub];
    const half = Math.max((f.subs.length - 1) * 36 + 60, 210);
    let top = Math.min(f.y - half, mid - 50), bottom = Math.max(f.y + half, mid + 50);
    if (s) {
      const reach = (s.size - 1) * 33 + 50;
      top = Math.min(top, s.y - reach);
      bottom = Math.max(bottom, s.y + reach);
    }
    zoom([s ? -10 : -270, top, 1330, bottom - top]);
  }

  function showSub(k) {
    openSub = k;
    noteBar.textContent = '';
    families.forEach((f, i) => f.subs.forEach((s, j) => {
      const on = i === open && j === k;
      s.set.classList.toggle('fm-shown', on);
      s.node.classList.toggle('fm-open', on);
      s.node.classList.toggle('fm-dim', i === open && k >= 0 && !on);
      s.node.setAttribute('aria-expanded', on);
    }));
    frameView();
  }

  function show(i) {
    open = i;
    families.forEach((f, k) => {
      f.branch.classList.toggle('fm-shown', k === i);
      f.node.classList.toggle('fm-open', k === i);
      f.trunk.classList.toggle('fm-open', k === i);
      f.node.classList.toggle('fm-dim', i >= 0 && k !== i);
      f.node.setAttribute('aria-expanded', k === i);
    });
    root.setAttribute('aria-label', i < 0 ? 'Dubins path: open the 2D Dubins car page' : 'Dubins path: zoom out to all families');
    back.hidden = i < 0;
    showSub(-1);
  }

  back.addEventListener('click', () => show(-1));
  show(-1);
  setList(narrow || location.hash === '#list');
})();