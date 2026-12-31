// Collapsible "Try this" guided prompts for 10 core planner pages (T-083 Item 7).
// Every numerical answer is verified against the live page solver in headless Chrome.
// Loaded via js/search.js; skipped inside ?embed and ?reach frames.
(function () {
  if (/[?&](embed|reach)\b/.test(location.search)) return;
  if (document.getElementById('try-this')) return;

  var slug = (location.pathname.split('/').pop() || '').replace(/\.html$/i, '');
  var PROMPTS = {
  "clothoid": [
    [
      "Increase maximum sharpness from the default \\(\\sigma_{\\max} = 1.0\\) to \\(5.0\\) at \\(r = 1\\). Compare the continuous-curvature length with the dashed Dubins path.",
      "At \\(\\sigma_{\\max} = 5.0\\), the continuous-curvature word switches from \\(\\mathrm{RSL}\\) (length \\(8.647\\)) to \\(\\mathrm{LSL}\\) (length \\(8.083\\)), approaching the discontinuous Dubins \\(\\mathrm{LSL}\\) length \\(7.939\\) as the clothoid transition lengths shrink from \\(1.00\\) to \\(0.20\\)."
    ],
    [
      "Decrease maximum sharpness from \\(1.0\\) down to \\(0.2\\). Predict how slower curvature transitions affect the path length.",
      "At \\(\\sigma_{\\max} = 0.2\\), each curvature ramp requires much more arc length (up to \\(5.85\\) units), switching the optimal word to \\(\\mathrm{LSR}\\) and increasing total length from \\(8.647\\) to \\(18.747\\)."
    ],
    [
      "Return sharpness to \\(1.0\\) and enable the 4PL airspace-confinement mode at corridor width \\(3.2\\), then tighten corridor width to \\(1.0\\). What happens to corridor feasibility?",
      "The 4PL \\(\\mathrm{RSL}\\) path has length \\(9.828\\) and peak curvature \\(1.000\\). It fits inside the \\(3.2\\) corridor with clearance \\(0.37\\), but at corridor width \\(1.0\\) it exceeds the corridor boundary by \\(1.83\\)."
    ]
  ],
  "dubins-2d": [
    [
      "Decrease the turning radius from the default \\(r = 1.2\\) down to \\(r = 0.3\\). Predict how the optimal word and total length change as the turning circles shrink.",
      "At the default poses, shrinking \\(r\\) from \\(1.2\\) to \\(0.3\\) switches the shortest word from \\(\\mathrm{RSL}\\) (length \\(8.18\\)) to \\(\\mathrm{LSL}\\) (length \\(7.22\\)). The straight segment grows from \\(5.63\\) to \\(6.60\\), and the two arcs shrink to \\(0.17\\,\\mathrm{rad}\\) and \\(1.88\\,\\mathrm{rad}\\) as the path approaches the straight-line distance."
    ],
    [
      "Increase the turning radius from \\(r = 1.2\\) to \\(r = 2.5\\) while leaving the start and goal unchanged. Does the word family switch?",
      "At \\(r = 2.5\\), the shortest path remains \\(\\mathrm{RSL}\\), while its length increases from \\(8.18\\) to \\(10.26\\). The straight leg shortens from \\(5.63\\) to \\(2.05\\) because the larger turning circles consume more of the gap between start and goal."
    ],
    [
      "Push the turning radius to the slider maximum \\(r = 3.0\\). Predict whether a \\(\\mathrm{CSC}\\) or \\(\\mathrm{CCC}\\) path wins and how sharply the length changes.",
      "At \\(r = 3.0\\), the optimal word switches from \\(\\mathrm{CSC}\\) (\\(\\mathrm{RSL}\\)) to \\(\\mathrm{CCC}\\) (\\(\\mathrm{RLR}\\)), and the length jumps to \\(17.22\\) (arcs \\(1.38\\), \\(3.90\\), and \\(0.46\\,\\mathrm{rad}\\)). This illustrates the non-smooth jump that occurs when turning circles become large relative to the start-to-goal separation."
    ]
  ],
  "dubins-airplane": [
    [
      "At the default settings (\\(x = 4, y = 2, z = 5, r = 1, \\gamma_{\\max} = 15^\\circ\\)), lower goal altitude \\(z\\) from \\(5\\) to \\(1\\). Predict what happens to the helical loiter.",
      "At \\(z = 5\\), the climb requires a high-altitude helix (\\(\\mathrm{LSL}\\) with a left start helix, length \\(19.319 = 5 / \\sin 15^\\circ\\), stretched turn radius \\(1.106\\)). At \\(z = 1\\), the problem drops to the low-altitude regime: the helix disappears, giving a plain \\(\\mathrm{LSL}\\) path of length \\(4.838\\) at pitch \\(11.93^\\circ < 15^\\circ\\) and radius \\(1.000\\)."
    ],
    [
      "Return \\(z = 5\\) and increase maximum pitch angle \\(\\gamma_{\\max}\\) from \\(15^\\circ\\) to \\(45^\\circ\\). Check the construction type and compare the length with \\(|z| / \\sin \\gamma_{\\max}\\).",
      "At \\(\\gamma_{\\max} = 45^\\circ\\), the full helix is replaced by a medium-altitude intermediate right arc at the start, with length \\(7.071\\) matching the exact climb lower bound \\(5 / \\sin 45^\\circ = 7.071\\) at pitch \\(45.00^\\circ\\)."
    ],
    [
      "Return \\(\\gamma_{\\max}\\) to \\(15^\\circ\\) and enable the steep-terrain loiter mode on \"Valley ridge\" and \"Mountain peak\". Compare the safe path with the terrain-blind baseline.",
      "On \"Valley ridge\", the baseline path (length \\(7.120\\)) collides with terrain (minimum clearance \\(-1.847\\)), whereas the terrain-aware path (length \\(10.123\\)) keeps clearance in \\([0.909, 1.567]\\) AGL with safe \\(360^\\circ\\) start and goal loiters. On \"Mountain peak\", the safe path has length \\(11.456\\) (clearance \\(0.501\\) to \\(1.448\\)) versus baseline collision \\(-2.787\\)."
    ]
  ],
  "dubins-interval": [
    [
      "Set both heading half-widths to \\(0^\\circ\\) at the default poses and \\(r = 1\\). Verify what the interval solution reduces to.",
      "With zero half-widths, the heading intervals collapse to the single center headings (\\(108.9^\\circ\\) and \\(291.2^\\circ\\)), recovering the exact fixed-heading Dubins path \\(\\mathrm{RSR}\\) of length \\(6.487\\) (versus \\(5.728\\) at the default \\(\\pm 30^\\circ\\) intervals)."
    ],
    [
      "Expand both heading half-widths to \\(180^\\circ\\) (unconstrained start and goal headings). Predict the optimal word and length.",
      "With both headings free, the shortest path reduces to a pure straight segment \\(\\mathrm{S}\\) at heading \\(21.8^\\circ\\) of length \\(5.385\\), equal to the Euclidean distance between the start and goal points."
    ],
    [
      "Set the start half-width to \\(0^\\circ\\) and the goal half-width to \\(180^\\circ\\) (fixed start heading, free final heading). What word and length result?",
      "The solution becomes a turn-straight \\(\\mathrm{RS}\\) path of length \\(6.009\\) (right arc \\(1.74\\), straight line \\(4.27\\)) arriving at heading \\(9.3^\\circ\\), illustrating that free-final-heading Dubins paths are a special case of heading intervals."
    ]
  ],
  "dubins-sphere": [
    [
      "Increase the spherical turn radius from \\(r = 0.4\\) to \\(r = 0.7\\) at the default start and goal poses. Predict whether the optimal word stays \\(\\mathrm{CGC}\\) or switches to \\(\\mathrm{CCC}\\).",
      "At \\(r = 0.4\\), the shortest spherical path is \\(\\mathrm{RGL}\\) of length \\(1.756\\). At \\(r = 0.7\\) (above \\(1/2\\)), it switches to the three-turn \\(\\mathrm{LRL}\\) path of length \\(5.550\\) with a middle \\(R\\) arc of \\(309.7^\\circ\\)."
    ],
    [
      "Return \\(r = 0.4\\) and check \"Free final heading\". How much geodesic length is saved when the final heading is unconstrained?",
      "Checking \"Free final heading\" switches the optimal path from \\(\\mathrm{RGL}\\) (length \\(1.756\\)) to \\(\\mathrm{LG}\\) (length \\(1.283\\), arrival heading \\(14.6^\\circ\\)), reducing total length by \\(26.9\\%\\)."
    ],
    [
      "Uncheck \"Free final heading\", enable \"Spherical clothoid\" at default \\(k_0 = 0, \\alpha = 1, L = 5\\), and then raise sharpness \\(\\alpha\\) from \\(1\\) to \\(3\\). How do terminal curvature and effective radius change?",
      "Since geodesic curvature grows linearly as \\(\\kappa_g(s) = k_0 + \\alpha s\\), raising \\(\\alpha\\) from \\(1\\) to \\(3\\) over \\(L = 5\\) triples terminal curvature from \\(5.00\\) to \\(15.00\\) and tightens the effective radius from \\(0.196\\) to \\(0.067\\) as the spiral winds more tightly around a pole."
    ]
  ],
  "dubins-tsp": [
    [
      "At the default 10-target layout (\\(r = 0.8\\)), read the summary for all five methods. Why is \"Disk neighborhoods\" shorter than the Euclidean lower bound?",
      "At \\(r = 0.8\\), \"Order and headings\" achieves tour length \\(33.83\\) (versus \\(42.48\\) for Alternating Algorithm and \\(41.43\\) for Nearest neighbor), above the point-to-point Euclidean lower bound \\(26.49\\). \"Disk neighborhoods\" (\\(\\delta = 0.5\\)) reaches \\(23.24\\), which can lie below \\(26.49\\) because the vehicle only needs to touch each disk rather than visit its center."
    ],
    [
      "With \"Order and headings\" selected, raise the turning radius from \\(0.8\\) to \\(2.0\\). Compare how much \"Order and headings\" and \"Alternating Algorithm\" grow.",
      "At \\(r = 2.0\\), \"Order and headings\" increases from \\(33.83\\) to \\(46.67\\), whereas \"Alternating Algorithm\" jumps from \\(42.48\\) to \\(77.88\\) because fixing the Euclidean visit order forces tight loops between nearby points."
    ],
    [
      "Return \\(r = 0.8\\) and enable Steady wind (\\(w/v = 0.35\\), direction \\(0^\\circ\\)). Predict whether a closed tour takes more or less time in wind than in still air.",
      "A closed tour takes longer in uniform wind: travel time rises from \\(33.83\\) to \\(35.16\\) (with ground length \\(32.11\\)). Because every downwind leg must eventually be balanced by upwind progress, wind increases closed-tour travel time even when ground distance is slightly smaller."
    ]
  ],
  "dubins-wind": [
    [
      "Set Wind speed / airspeed from \\(0.4\\) to \\(0\\) (still air) at the default poses and \\(r = 1.2\\). Compare the travel time and path word with the default tailwind.",
      "With zero wind, the optimal word switches from \\(\\mathrm{LSL}\\) (\\(5.94\\) time units in the \\(0^\\circ\\) tailwind) to \\(\\mathrm{RSL}\\) with travel time \\(8.18\\), matching the standard still-air Dubins car."
    ],
    [
      "Restore Wind speed / airspeed to \\(0.4\\) and rotate Wind direction from \\(0^\\circ\\) (tailwind) to \\(180^\\circ\\) (headwind). Compare the travel-time ratio with \\((1 + w/v)/(1 - w/v)\\).",
      "In the \\(180^\\circ\\) headwind, the optimal word becomes \\(\\mathrm{RSL}\\) and travel time rises from \\(5.94\\) to \\(13.46\\) time units. The ratio \\(13.46 / 5.94 \\approx 2.27\\) is close to the straight-line speed ratio \\(1.4 / 0.6 \\approx 2.33\\)."
    ],
    [
      "Return Wind direction to \\(0^\\circ\\) and check the continuous-curvature wind mode at default sharpness \\(1.0\\), then raise sharpness to \\(10.0\\). How closely does it approach the trochoid time?",
      "At sharpness \\(1.0\\), the continuous-curvature \\(\\mathrm{LSL}\\) (Type 4) path takes \\(6.34\\) time units versus \\(5.94\\) for the discontinuous trochoid. Raising sharpness to \\(10.0\\) shortens the turn-rate ramps and lowers travel time to \\(5.98\\) (Type 1), within \\(0.04\\) time units of the trochoid optimum."
    ]
  ],
  "obstacles": [
    [
      "Switch Method to deterministic \"Hybrid A*\" at default \\(r = 1.0\\) and clearance \\(0.1\\). Record the path length and node expansions.",
      "At \\(r = 1.0\\) and clearance \\(0.1\\), Hybrid A* finds a \\(21\\)-segment obstacle-free path of length \\(12.39\\) using \\(41\\) node expansions."
    ],
    [
      "Keeping \"Hybrid A*\" selected, increase Turning radius from \\(1.0\\) to \\(1.8\\). Predict how the path length and search effort change.",
      "Raising \\(r\\) to \\(1.8\\) limits maneuverability between obstacles: path length increases from \\(12.39\\) to \\(12.67\\) (\\(25\\) segments) and node expansions rise from \\(41\\) to \\(60\\)."
    ],
    [
      "Return Turning radius to \\(1.0\\) under \"Hybrid A*\" and raise Clearance from \\(0.1\\) to \\(0.4\\) and then \\(0.5\\). How does inflating obstacle clearance affect path length?",
      "Inflating clearance forces wider arcs around the circular obstacles: Hybrid A* path length rises monotonically from \\(12.39\\) (clearance \\(0.1\\)) to \\(13.03\\) (clearance \\(0.4\\)) and \\(13.11\\) (clearance \\(0.5\\))."
    ]
  ],
  "reachable-sets": [
    [
      "With \"Dubins car\" (\\(r = 1\\)) selected, switch between \"within time \\(t\\)\" and \"at exact time \\(t\\)\" around \\(t = 4.58\\). Why are there two circular gaps beside the start?",
      "For a unit-speed forward Dubins car with \\(r = 1\\), the centers of the left and right turning circles at \\((0, \\pm 1)\\) require minimum time \\(T = 5.47\\) to reach, and the point \\((-1, 0)\\) directly behind the start requires \\(T = 5.71\\). At \\(t = 4.58\\), those regions remain unreachable holes."
    ],
    [
      "Switch Model to \"Reeds-Shepp car\" (\\(r = 1\\)) at \\(t = 4.58\\). Predict what happens to the unreachable side holes and backward reach.",
      "Allowing reverse motion eliminates the side holes immediately: minimum time to \\((-1, 0)\\) drops from \\(5.71\\) to \\(1.00\\), and minimum time to \\((0, 1)\\) drops from \\(5.47\\) to \\(1.82\\), producing a filled, symmetric reachable region."
    ],
    [
      "Switch Model to \"Different left and right radii\" (default \\(r_L = 1.8\\), \\(r_R = 0.8\\)). Compare the time required to reach \\((0, 3)\\) on the left versus \\((0, -3)\\) on the right.",
      "With \\(r_L = 1.8 > r_R = 0.8\\), the reachable set tilts strongly to the right: reaching \\((0, -3)\\) on the tighter right side takes \\(T = 3.60\\), whereas reaching the symmetric left point \\((0, 3)\\) takes \\(T = 7.65\\) (more than twice as long)."
    ]
  ],
  "reeds-shepp": [
    [
      "At the default poses and \\(r = 1.2\\), compare the solid Reeds-Shepp path against the dashed forward-only Dubins path. How much length does reversing save?",
      "The Reeds-Shepp path is \\(L^+ S^+ L^+ R^-\\) with length \\(4.098\\) and \\(1\\) direction reversal, compared to the forward-only Dubins \\(\\mathrm{RLR}\\) length of \\(6.177\\). Allowing reverse motion shortens the path by \\(33.7\\%\\)."
    ],
    [
      "Check \"Free final heading\" at the default poses and \\(r = 1.2\\). Predict whether the vehicle still needs to reverse.",
      "Dropping the terminal heading constraint eliminates the reversal altogether: the shortest path becomes \\(L^+ S^+\\) with length \\(2.918\\) (\\(0\\) reversals, final heading \\(31.7^\\circ\\), region \\(R_1\\))."
    ],
    [
      "Uncheck \"Free final heading\" and raise the turning radius from \\(r = 1.2\\) to \\(r = 2.5\\). How do the reversal count and length compare with forward-only Dubins?",
      "At \\(r = 2.5\\), the shortest Reeds-Shepp path switches to \\(L^+ R^- L^+\\) with length \\(5.750\\) and \\(2\\) reversals, whereas the forward-only Dubins \\(\\mathrm{LRL}\\) loop grows to \\(17.771\\) (more than three times as long)."
    ]
  ]
};
  var list = PROMPTS[slug];
  if (!list || !list.length) return;

  // Insert right below Section 3 interactive visualization (before Section 4 or #related-planners or #references).
  var target = null;
  var h2s = document.querySelectorAll('main h2');
  for (var i = 0; i < h2s.length; i++) {
    var txt = (h2s[i].textContent || '').trim();
    if (slug === 'reachable-sets' ? /^3\./.test(txt) : /^4\./.test(txt)) {
      target = h2s[i];
      break;
    }
  }
  if (!target) target = document.getElementById('related-planners') || document.getElementById('references');
  if (!target || !target.parentNode) return;

  if (!document.getElementById('try-this-css')) {
    var st = document.createElement('style');
    st.id = 'try-this-css';
    st.textContent = [
      '.try-this{margin:1.5rem 0 1.75rem;padding:1rem 1.2rem;background:var(--panel);border:1px solid var(--panel-border);border-radius:var(--radius);}',
      '.try-this h2{margin:0 0 0.35rem;font-size:1.15rem;border:none;padding:0;}',
      '.try-this .tt-note{margin:0 0 0.75rem;font-size:0.9rem;color:var(--ink-dim);}',
      '.try-this ol{margin:0;padding-left:1.3rem;display:grid;gap:0.75rem;}',
      '.try-this li{margin:0;line-height:1.45;overflow-wrap:anywhere;}',
      '.try-this details{margin-top:0.35rem;}',
      '.try-this summary{cursor:pointer;color:var(--accent2);font-size:0.92rem;font-weight:600;user-select:none;}',
      '.try-this summary:hover,.try-this summary:focus-visible{text-decoration:underline;}',
      '.try-this .tt-ans{margin:0.35rem 0 0;padding:0.55rem 0.75rem;background:var(--bg);border-left:3px solid var(--accent2);border-radius:0 var(--radius) var(--radius) 0;font-size:0.93rem;color:var(--ink);line-height:1.45;}',
      '@media (max-width:480px){.try-this{padding:0.85rem 0.95rem;}.try-this ol{padding-left:1.15rem;}}'
    ].join('\n');
    document.head.appendChild(st);
  }

  var sec = document.createElement('section');
  sec.id = 'try-this';
  sec.className = 'try-this';
  sec.setAttribute('aria-labelledby', 'try-this-heading');

  var h2 = document.createElement('h2');
  h2.id = 'try-this-heading';
  h2.textContent = 'Try this';
  sec.appendChild(h2);

  var note = document.createElement('p');
  note.className = 'tt-note';
  note.textContent = 'Predict the result first, adjust the controls above, then open the answer to check.';
  sec.appendChild(note);

  var ol = document.createElement('ol');
  for (var j = 0; j < list.length; j++) {
    var li = document.createElement('li');
    var q = document.createElement('div');
    q.className = 'tt-q';
    q.textContent = list[j][0];
    var det = document.createElement('details');
    var sum = document.createElement('summary');
    sum.textContent = 'Show answer';
    var ans = document.createElement('p');
    ans.className = 'tt-ans';
    ans.textContent = list[j][1];
    det.appendChild(sum);
    det.appendChild(ans);
    li.appendChild(q);
    li.appendChild(det);
    ol.appendChild(li);
  }
  sec.appendChild(ol);
  target.parentNode.insertBefore(sec, target);
})();
