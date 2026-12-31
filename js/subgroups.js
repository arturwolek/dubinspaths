// Subcategory of each planner page, shared by the front-page menu and the mind map.
// A page that is not listed appears under "Other".
(function () {
  const G = {
    'Basic car models': 'dubins-2d reeds-shepp',
    'Turning and speed': 'alysoid-paths asymmetric-dubins weighted-dubins multiradius multispeed variable-speed decaying-speed solar-aircraft',
    'Wind, currents, and disturbances': 'dubins-wind robust-dubins heterogeneous-media skid-to-turn',
    'Smooth paths': 'clothoid path-smoothing sharpness-continuous elastica minimax-curvature',
    'Turning, climb, and curvature limits': 'chitsaz dubins-airplane airplane-wind vana-owen dubins-3d-curvature curvature-3d pitch-yaw-dubins csc-3d torus-3d-paths seventh-order-3d',
    'Gliding and landing': 'glider-energy soaring-paths gliding-dubins parafoil-guidance parafoil-circle-homing',
    'Curved surfaces': 'dubins-sphere hyperbolic-dubins sphere-reeds-shepp so3-time-optimal',
    'Heading and terminal constraints': 'free-heading dubins-interval range-fov',
    'Lines, circles, and arcs': 'path-to-line path-to-circle arc-to-arc moving-circle polygon-exit convex-dubins-hull',
    'Waypoints and length': 'three-point point-sequence prescribed-length',
    'Moving targets': 'moving-point moving-goal-rendezvous track-rendezvous racetrack-rendezvous',
    'Search-based and sampling planners': 'steerable-needles obstacles state-lattice hybrid-theta maneuver-automaton time-risk-multispeed',
    'Geometric methods': 'waypoint-gates tangent-graph convex-polygon convex-curvature-pocket contact-time-dubins',
    'Moving obstacles': 'rrtx state-time-prm',
    'Single-vehicle tours': 'dubins-tsp dtspn variable-speed-tsp orbiting-dtsp orienteering moving-target-tsp dynamic-dtspn',
    'Inspection tours': 'reconnaissance-tour dubins-airplane-tsp bezier-surveillance randomized-monitoring visibility-dwell-tours',
    'Multiple vehicles and arrivals': 'multi-tsp dynamic-routing dubins-steiner',
    'Coverage': 'dubins-coverage field-coverage line-coverage wind-coverage',
    'Arrival timing': 'cooperative-timing simultaneous-arrival multi-rendezvous',
    'Path finding': '',
  };
  const of = {};
  Object.entries(G).forEach(([name, pages]) => pages.split(' ').forEach(p => { of[p] = name; }));
  // Returns [[subcategory, items]] in alphabetical order, with "Other" last.
  window.subgroups = (items, page) => {
    const out = {};
    items.forEach(it => (out[of[page(it)] || 'Other'] ||= []).push(it));
    return Object.entries(out).sort(([a], [b]) => (a === 'Other') - (b === 'Other') || a.localeCompare(b));
  };
})();
