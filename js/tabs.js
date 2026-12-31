// Front-page tabs, one for each family of problems. The point-to-point panel is
// part of the page; the other panels load a planner page in a frame.
(function () {
  // Entries ending in .html are planner pages shown in a frame. The 2D and 3D
  // tabs also list the planners of the front-page canvas, read from Planners.
  const FAMILIES = [
    { id: '2d', label: '2D', dim: 2, pages: [['alysoid-paths.html', 'Bounded-acceleration planar paths'], ['skid-to-turn.html', 'Skid-to-turn minimum-time paths in wind'], ['solar-aircraft.html', 'Energy-optimal solar-powered aircraft paths'], ['heterogeneous-media.html', 'Dubins paths in heterogeneous media'], ['elastica.html', 'Euler elastica paths'], ['sharpness-continuous.html', 'Sharpness-continuous paths'], ['minimax-curvature.html', 'Curves of minimax curvature'], ['clothoid.html', 'Continuous curvature (clothoids)'], ['path-smoothing.html', 'Path smoothing with Bézier spirals'], ['weighted-dubins.html', 'Weighted turns'], ] },
    { id: '3d', label: '3D', dim: 3, pages: [['parafoil-guidance.html', 'Parafoil terminal guidance'], ['curvature-3d.html', '3D curvature: shortest paths'], ['glider-energy.html', 'Gliding with minimum energy loss'], ['soaring-paths.html', 'Gliding with a quadratic glide polar'], ['gliding-dubins.html', 'Gliding with asymmetric turns'], ['airplane-wind.html', 'Flight performance limits: Dubins airplane in wind'], ['pitch-yaw-dubins.html', 'Pitch and yaw rates: full start and goal orientation'], ['vana-owen.html', 'Turn radius and pitch angle: horizontal and vertical curves'], ['csc-3d.html', '3D curvature: all arc–line–arc paths'], ['sphere-reeds-shepp.html', 'Reeds–Shepp on a sphere'], ['torus-3d-paths.html', '3D curvature: turns on tori'], ['parafoil-circle-homing.html', 'Second-order parafoil circle homing'], ['seventh-order-3d.html', '3D curvature and pitch angle: 7th-order polynomial'], ['so3-time-optimal.html', 'SO(3) time-optimal bang-bang'], ['hyperbolic-dubins.html', 'Dubins paths on the hyperbolic plane']] },
    { id: 'waypoints', label: 'Goals and waypoints', pages: [['convex-dubins-hull.html', 'Convex tours of bounded curvature'], ['moving-goal-rendezvous.html', 'Speed-varying rendezvous with a moving target'], ['free-heading.html', 'Free final heading'],
      ['dubins-interval.html', 'Heading intervals'],
      ['arc-to-arc.html', 'Arc-to-arc shortest path'], ['point-sequence.html', 'Path through a sequence of points'], ['path-to-circle.html', 'Path to a circle'],
      ['path-to-line.html', 'Path to a line'],
      ['polygon-exit.html', 'Leaving a polygon'],
      ['moving-circle.html', 'Path to a moving circle'], ['moving-point.html', 'Rendezvous with a moving point'], ['racetrack-rendezvous.html', 'Rendezvous on a racetrack path'], ['range-fov.html', 'Range and field of view at the goal'], ['prescribed-length.html', 'Prescribed length'],
      ['three-point.html', 'Through three points'], ['track-rendezvous.html', 'Rendezvous on a known track'], ] },
    { id: 'obstacles', label: 'Obstacles', pages: [['steerable-needles.html', 'Steerable needles among obstacles (3D)'], ['state-lattice.html', 'State lattice'], ['hybrid-theta.html', 'Integral constraints (Hybrid Theta*)'], ['maneuver-automaton.html', 'Maneuver automaton motion planning'], ['waypoint-gates.html', 'Lower bounds with Dubins gates'], ['obstacles.html', 'Dubins among obstacles'], ['rrtx.html', 'RRTX replanning'], ['tangent-graph.html', 'Tangent graph'], ['convex-polygon.html', 'Path inside a convex polygon'], ['state-time-prm.html', 'State-time PRM with moving obstacles'], ['convex-curvature-pocket.html', 'Maximum subset with bounded convex curvature'], ['contact-time-dubins.html', 'Obstacle-avoiding contact-time Dubins'], ['time-risk-multispeed.html', 'Time-risk multi-speed planning']] },
    { id: 'tours', label: 'Dubins TSP', pages: [['reconnaissance-tour.html', 'Inspection tour at constant altitude'], ['moving-target-tsp.html', 'Moving-target Dubins TSP'], ['randomized-monitoring.html', 'Randomized continuous target monitoring'], ['line-coverage.html', 'Line coverage with turning costs'], ['variable-speed-tsp.html', 'Variable-speed Dubins TSP'], ['dubins-coverage.html', 'Coverage of a region with holes'], ['dubins-airplane-tsp.html', 'Dubins airplane inspection tour'], ['bezier-surveillance.html', 'Inspection tour with Bézier curves'], 
      ['dubins-tsp.html', 'Dubins TSP'], 
      ['dtspn.html', 'Dubins TSP with neighborhoods'],
      ['orienteering.html', 'Dubins orienteering'],
      ['orbiting-dtsp.html', 'Orbiting Dubins TSP'],
      ['field-coverage.html', 'Field coverage with headland turns'], ['wind-coverage.html', 'Wind-aware polygon survey coverage'], ['dynamic-dtspn.html', 'Variable-speed Dubins TSPN'], ['visibility-dwell-tours.html', 'Visibility-annulus and dwell-time tours'], ] },
    { id: 'team', label: 'Multiple vehicles', pages: [['dynamic-routing.html', 'Dynamic routing for a Dubins vehicle'], ['multi-tsp.html', 'Multi-vehicle TSP'], ['multi-rendezvous.html', 'Rendezvous of several vehicles'], ['cooperative-timing.html', 'Arrival timing: path lengthening'], ['simultaneous-arrival.html', 'Arrival timing: smooth, separated paths'], ['dubins-steiner.html', 'Curvature-constrained Steiner trees'], ] },
  ];
  const ORDER = ['2d', 'waypoints', '3d', 'tours', 'team', 'obstacles'];
  FAMILIES.sort((a, b) => ORDER.indexOf(a.id) - ORDER.indexOf(b.id));
  FAMILIES.forEach(f => f.pages.sort((a, b) => a[1].localeCompare(b[1])));
  // Drop-downs: subcategories in a chosen order, planners alphabetical within each.
  const GROUPS = {
    '2d': ['Basic car models', 'Turning and speed', 'Wind, currents, and disturbances', 'Smooth paths'],
    '3d': ['Turning, climb, and curvature limits', 'Gliding and landing', 'Curved surfaces'],
    'waypoints': ['Heading and terminal constraints', 'Waypoints and length', 'Lines, circles, and arcs', 'Moving targets'],
    'tours': ['Single-vehicle tours', 'Inspection tours', 'Coverage'],
    'team': ['Arrival timing', 'Coverage', 'Path finding', 'Multiple vehicles and arrivals'],
    'obstacles': ['Search-based and sampling planners', 'Geometric methods', 'Moving obstacles'],
  };
  // The planner selected when a tab is opened.
  const DEFAULT = {
    '2d': 'dubins', '3d': 'airplane-owen', waypoints: 'free-heading.html', tours: 'dubins-tsp.html',
    team: 'cooperative-timing.html', obstacles: 'obstacles.html',
  };
  const $ = id => document.getElementById(id);
  const bar = $('tabs'), canvasPanel = $('panel-p2p'), other = $('panel-other'), select = $('family-planner');
  const frame = $('family-frame'), link = $('family-link'), planner = $('planner');
  planner.closest('.control').hidden = true;

  // Full page of each planner drawn on the front-page canvas.
  const PAGES = {
    dubins: 'dubins-2d', wind: 'dubins-wind', asymmetric: 'asymmetric-dubins', multispeed: 'multispeed',
    'reeds-shepp': 'reeds-shepp', 'robust-dubins': 'robust-dubins', multiradius: 'multiradius',
    variable: 'variable-speed', decaying: 'decaying-speed', 'airplane-owen': 'dubins-airplane',
    'curvature-pitch': 'dubins-3d-curvature', 'airplane-time': 'chitsaz', sphere: 'dubins-sphere',
  };
  // Section title of the selected planner, with a button to its full description.
  const head = document.createElement('div'), title = document.createElement('h2'), read = document.createElement('a');
  head.className = 'planner-head';
  read.className = 'btn';
  read.textContent = 'Read the full description \u2192';
  head.append(title, read);
  // One radio button for each planner of the category. The hidden menu keeps the choice.
  const picks = document.createElement('fieldset');
  picks.className = 'planner-picks';
  select.closest('.control').style.display = 'none';
  select.closest('.control').after(picks, head);
  function drawPicks() {
    picks.textContent = '';
    const legend = document.createElement('legend');
    legend.textContent = 'Choose a planner:';
    picks.append(legend);
    [...select.children].forEach(group => {
      const column = document.createElement('div'), name = document.createElement('p');
      name.textContent = group.label;
      column.append(name);
      [...group.children].forEach(option => {
        const label = document.createElement('label'), radio = document.createElement('input');
        radio.type = 'radio';
        radio.name = 'planner-pick';
        radio.value = option.value;
        radio.checked = option.value === select.value;
        radio.addEventListener('change', () => { select.value = radio.value; load(); });
        label.append(radio, ' ' + option.text);
        column.append(label);
      });
      picks.append(column);
    });
  }
  link.closest('p').hidden = true;

  function fit() {
    const doc = frame.contentDocument;
    if (!doc || !doc.body) return;
    const h = Math.ceil(Math.max(doc.body.offsetHeight, doc.body.scrollHeight)) + 48 + 'px';
    if (frame.style.height !== h) frame.style.height = h;
  }
  // A frame is as tall as its page, so its plot cannot stick by itself. It is
  // moved down as this page scrolls, to stay beside the controls.
  function follow() {
    const doc = frame.contentDocument;
    if (!doc || !doc.body || other.hidden) return;
    const top = frame.getBoundingClientRect().top;
    doc.querySelectorAll('.viz-layout').forEach(layout => {
      const view = layout.firstElementChild;
      const wide = frame.clientWidth > 680;
      const room = layout.offsetHeight - view.offsetHeight;
      const shift = wide ? Math.max(0, Math.min(room, 12 - top - layout.getBoundingClientRect().top)) : 0;
      view.style.transform = shift > 0 ? 'translateY(' + shift + 'px)' : '';
    });
  }
  window.addEventListener('scroll', follow, { passive: true });
  // Plots and tables are filled after the frame loads, so the height is rechecked.
  frame.addEventListener('load', fit);
  setInterval(() => { if (!other.hidden) fit(); }, 500);

  function load() {
    const isPage = select.value.endsWith('.html');
    title.textContent = select.options[select.selectedIndex].text;
    read.href = isPage ? select.value : PAGES[select.value] + '.html';
    head.append(read);  // beside the title for every planner
    canvasPanel.hidden = isPage;
    other.hidden = !isPage;
    if (isPage) {
      link.href = select.value;
      frame.title = select.options[select.selectedIndex].text;
      frame.src = select.value + '?embed';
    } else {
      planner.value = select.value;
      planner.dispatchEvent(new Event('change'));
      window.dispatchEvent(new Event('resize'));
    }
  }

  function show(family) {
    bar.querySelectorAll('button').forEach(b => b.setAttribute('aria-selected', b.dataset.id === family.id));
    const native = Object.entries(window.Planners)
      .filter(([, p]) => (p.dim || 2) === family.dim)
      .map(([id, p]) => [id, p.label]);
    select.textContent = '';
    const items = native.concat(family.pages).sort((a, b) => a[1].localeCompare(b[1]));
    const slug = ([value]) => value.endsWith('.html') ? value.slice(0, -5) : PAGES[value];
    // Position in a preferred list; names that are not listed go last, alphabetically.
    const rank = (list, x) => { const i = list.indexOf(x); return i < 0 ? list.length : i; };
    const groups = GROUPS[family.id];
    window.subgroups(items, slug)
      .sort((a, b) => rank(groups, a[0]) - rank(groups, b[0]))
      .forEach(([name, list]) => {
        list.sort((a, b) => a[1].localeCompare(b[1]));
        const group = document.createElement('optgroup');
        group.label = name;
        list.forEach(([value, label]) => group.append(new Option(label, value)));
        select.append(group);
      });
    select.value = DEFAULT[family.id];
    if (select.selectedIndex < 0) select.selectedIndex = 0;
    load();
    drawPicks();
  }
  
  const cue = document.createElement('p');
  cue.className = 'tabs-cue';
  cue.textContent = 'Choose a category:';
  bar.before(cue);
  FAMILIES.forEach(family => {
    const b = document.createElement('button');
    b.type = 'button';
    b.role = 'tab';
    b.dataset.id = family.id;
    b.textContent = family.label;
    b.addEventListener('click', () => {
      history.replaceState(null, '', '#' + family.id);
      show(family);
    });
    bar.append(b);
  });
  show(FAMILIES.find(f => '#' + f.id === location.hash) || FAMILIES.find(f => f.id === '2d'));
})();
