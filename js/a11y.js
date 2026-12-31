// Keyboard and screen-reader accessibility for the Dubins Paths Explorer:
// - Skip link to <main> on standalone pages
// - role and descriptive aria-label on all canvases
// - aria-live="polite" on all .readout containers
// - Automatic label[for] pairing inside .control blocks
// - Shared focusable-marker helper (Arrow keys move, Shift+Arrow fine step, [ and ] rotate)
(function () {
  if (/[?&]reach\b/.test(location.search)) return;
  if (window.DubinsA11y && window.DubinsA11y._loaded) return;

  var IS_EMBED = /[?&]embed\b/.test(location.search);
  var queue = (window.__dubinsA11yMarkers = window.__dubinsA11yMarkers || []);
  var camQueue = (window.__dubinsA11yCameras = window.__dubinsA11yCameras || []);
  var attachedConfigs = [];
  var attachedCanvases = [];
  var initialized = false;

  function pageTopic() {
    var h1 = document.querySelector('h1');
    if (h1 && h1.textContent.trim()) return h1.textContent.trim();
    var t = (document.title || 'Dubins path planner').replace(/\s*[\u2014\u2013\-|].*$/, '').trim();
    return t || 'Dubins path planner';
  }

  function injectFallbackCss() {
    if (document.getElementById('dubins-a11y-css')) return;
    // Inject minimal fallback rules in case css/style.css is cached from an earlier version.
    var st = document.createElement('style');
    st.id = 'dubins-a11y-css';
    st.textContent = [
      '.skip-link{position:absolute;left:-9999px;top:8px;z-index:200;padding:8px 14px;background:var(--panel);color:var(--ink);border:2px solid var(--accent2);border-radius:4px;font-weight:600;text-decoration:none;box-shadow:0 4px 14px rgba(0,0,0,.18);}',
      '.skip-link:focus{position:fixed;left:8px;top:8px;}',
      'a:focus-visible,button:focus-visible,input:focus-visible,select:focus-visible,textarea:focus-visible,summary:focus-visible,[tabindex]:focus-visible{outline:2px solid var(--accent2);outline-offset:2px;}',
      '.a11y-canvas-wrap{position:relative;width:100%;min-width:0;align-self:start;}',
      '#panel-p2p .a11y-canvas-wrap{max-width:max(360px,calc(100vh - 300px));justify-self:center;}',
      '.a11y-canvas-wrap canvas#canvas{display:block;width:100%;}',
      '.a11y-marker{position:absolute;width:30px;height:30px;margin:0;padding:0;border:2px solid transparent;border-radius:50%;background:transparent;transform:translate(-50%,-50%);pointer-events:none;opacity:0;z-index:6;}',
      '.a11y-marker:focus,.a11y-marker:focus-visible,.a11y-marker.is-focused{opacity:1;border-color:var(--accent2);outline:3px solid var(--accent);outline-offset:2px;box-shadow:0 0 0 2px var(--bg);background:rgba(11,83,148,.12);}',
      '.a11y-kbd-hint{position:absolute;width:1px;height:1px;padding:0;margin:-1px;overflow:hidden;clip:rect(0,0,0,0);white-space:nowrap;border:0;}',
      '.a11y-canvas-wrap:focus-within .a11y-kbd-hint{position:static;width:auto;height:auto;margin:6px 0 0;padding:4px 8px;overflow:visible;clip:auto;white-space:normal;font-size:.78rem;color:var(--ink-dim);background:var(--bg);border:1px solid var(--panel-border);border-radius:2px;}'
    ].join('\n');
    document.head.appendChild(st);
  }

  function addSkipLink() {
    if (IS_EMBED) return;
    if (document.querySelector('.skip-link')) return;
    var main = document.querySelector('main');
    if (!main) return;
    if (!main.id) main.id = 'main-content';
    if (!main.hasAttribute('tabindex')) main.setAttribute('tabindex', '-1');
    var link = document.createElement('a');
    link.className = 'skip-link';
    link.href = '#' + main.id;
    link.textContent = 'Skip to main content';
    document.body.insertBefore(link, document.body.firstChild);
  }

  function canvasLabel(el, topic) {
    var id = (el.id || '').toLowerCase();
    if (/curv|kappa|omega|sharp/.test(id)) return 'Curvature profile plot for ' + topic;
    if (/pitch|alt|profile|elev|z/.test(id)) return 'Altitude and pitch profile plot for ' + topic;
    if (/speed|vel|energy|fuel|power/.test(id)) return 'Speed and energy profile plot for ' + topic;
    if (/chart|plot|cost|conv|hist/.test(id)) return 'Diagnostic plot for ' + topic;
    if (/reach/.test(id)) return 'Reachable set diagram for ' + topic;
    if (el.id === 'curve-canvas') return 'Interactive curve gallery for ' + topic;
    return 'Interactive path visualization for ' + topic;
  }

  function enhanceCanvases() {
    var topic = pageTopic();
    var canvases = document.querySelectorAll('canvas');
    for (var i = 0; i < canvases.length; i++) {
      var c = canvases[i];
      if (!c.getAttribute('role')) c.setAttribute('role', 'img');
      if (!c.getAttribute('aria-label')) c.setAttribute('aria-label', canvasLabel(c, topic));
    }
  }

  function enhanceReadouts() {
    var readouts = document.querySelectorAll('.readout');
    for (var i = 0; i < readouts.length; i++) {
      var r = readouts[i];
      if (!r.getAttribute('aria-live')) r.setAttribute('aria-live', 'polite');
      if (!r.getAttribute('aria-atomic')) r.setAttribute('aria-atomic', 'false');
    }
  }

  function pairControlLabels() {
    var blocks = document.querySelectorAll('.control');
    for (var i = 0; i < blocks.length; i++) {
      var block = blocks[i];
      var labels = block.querySelectorAll(':scope > label');
      if (labels.length !== 1) continue;
      var lbl = labels[0];
      if (lbl.hasAttribute('for') || lbl.querySelector('input, select, textarea')) continue;
      var input = block.querySelector(':scope > input[id], :scope > select[id], :scope > textarea[id]');
      if (input && input.id) lbl.setAttribute('for', input.id);
    }
  }

  function readoutSummary() {
    var w = document.getElementById('word-out');
    var l = document.getElementById('len-out');
    var parts = [];
    if (w && w.textContent.trim() && w.textContent.trim() !== '--') parts.push('word ' + w.textContent.trim());
    if (l && l.textContent.trim() && l.textContent.trim() !== '--') parts.push('length ' + l.textContent.trim());
    return parts.length ? ' Shortest path: ' + parts.join(', ') + '.' : '';
  }

  function degNorm(rad) {
    var d = Math.round((rad * 180 / Math.PI) % 360);
    if (d > 180) d -= 360;
    if (d <= -180) d += 360;
    return d;
  }

  function describeMarker(m) {
    if (typeof m.describe === 'function') return m.describe();
    var p = m.pos ? m.pos() : null;
    if (!p) return m.label;
    var rot = typeof m.canRotate === 'function' ? m.canRotate() : (m.canRotate !== false);
    if (typeof p.lat === 'number' && typeof p.lon === 'number') {
      var s = m.label + ' at latitude ' + degNorm(p.lat) + ' deg, longitude ' + degNorm(p.lon) + ' deg';
      if (rot && typeof p.th === 'number') s += ', heading ' + degNorm(p.th) + ' deg';
      return s;
    }
    var out = m.label + ' at x ' + p.x.toFixed(2) + ', y ' + p.y.toFixed(2);
    if (rot && typeof p.th === 'number') out += ', heading ' + degNorm(p.th) + ' deg';
    return out;
  }

  function attachMarkers(config) {
    if (!config || !config.canvas || typeof config.getMarkers !== 'function') return null;
    var canvas = config.canvas;
    if (attachedCanvases.indexOf(canvas) !== -1) return null;
    attachedCanvases.push(canvas);

    // Ensure canvas has a positioned wrapper without disturbing .viz-layout grid columns.
    var wrap = canvas.parentElement;
    if (!wrap || !wrap.classList.contains('a11y-canvas-wrap')) {
      wrap = document.createElement('div');
      wrap.className = 'a11y-canvas-wrap';
      canvas.parentNode.insertBefore(wrap, canvas);
      wrap.appendChild(canvas);
    }

    var markers = config.getMarkers() || [];
    var buttons = [];

    var hint = document.createElement('div');
    hint.className = 'a11y-kbd-hint';
    hint.setAttribute('aria-hidden', 'true');
    hint.textContent = 'Keyboard: arrow keys move, Shift+arrow fine step, [ and ] rotate heading.';

    var live = document.createElement('span');
    live.className = 'sr-only';
    live.setAttribute('aria-live', 'polite');

    var announceTimer = 0;
    function announce(msg) {
      if (announceTimer) clearTimeout(announceTimer);
      announceTimer = setTimeout(function () {
        announceTimer = 0;
        live.textContent = msg;
      }, 60);
    }

    function syncPositions() {
      var list = config.getMarkers() || [];
      var rect = canvas.getBoundingClientRect();
      var w = rect.width || canvas.offsetWidth || 0;
      var h = rect.height || canvas.offsetHeight || 0;
      for (var i = 0; i < buttons.length && i < list.length; i++) {
        var m = list[i];
        var btn = buttons[i];
        var pt = null;
        try { pt = m.screen ? m.screen() : null; } catch (e) {}
        if (pt && Number.isFinite(pt.x) && Number.isFinite(pt.y)) {
          var cx = Math.max(12, Math.min(Math.max(12, w - 12), pt.x));
          var cy = Math.max(12, Math.min(Math.max(12, h - 12), pt.y));
          btn.style.left = cx + 'px';
          btn.style.top = cy + 'px';
        }
        var rot = typeof m.canRotate === 'function' ? m.canRotate() : (m.canRotate !== false);
        var instructions = rot
          ? 'Use arrow keys to move, Shift plus arrows for fine steps, and left or right bracket to rotate.'
          : 'Use arrow keys to move, Shift plus arrows for fine steps.';
        btn.setAttribute('aria-label', describeMarker(m) + '. ' + instructions);
      }
    }

    for (var i = 0; i < markers.length; i++) {
      (function (idx) {
        var m0 = markers[idx];
        var btn = document.createElement('button');
        btn.type = 'button';
        btn.className = 'a11y-marker';
        btn.dataset.markerId = m0.id || ('marker-' + idx);
        btn.setAttribute('aria-roledescription', 'movable pose marker');

        btn.addEventListener('focus', function () {
          btn.classList.add('is-focused');
          syncPositions();
        });
        btn.addEventListener('blur', function () {
          btn.classList.remove('is-focused');
        });

        btn.addEventListener('keydown', function (e) {
          var list = config.getMarkers() || [];
          var m = list[idx];
          if (!m) return;
          var fine = e.shiftKey;
          var step = fine ? (m.fineStep || (m.step || 0.25) * 0.2) : (m.step || 0.25);
          var rStep = fine ? (m.fineRotStep || (m.rotStep || Math.PI / 18) * 0.2) : (m.rotStep || Math.PI / 18);
          var rot = typeof m.canRotate === 'function' ? m.canRotate() : (m.canRotate !== false);
          var handled = false;

          if (e.key === 'ArrowLeft') { if (m.move) { m.move(-step, 0); handled = true; } }
          else if (e.key === 'ArrowRight') { if (m.move) { m.move(step, 0); handled = true; } }
          else if (e.key === 'ArrowUp') { if (m.move) { m.move(0, step); handled = true; } }
          else if (e.key === 'ArrowDown') { if (m.move) { m.move(0, -step); handled = true; } }
          else if ((e.key === '[' || e.key === '{' || e.key === 'PageUp') && rot) {
            if (m.rotate) { m.rotate(rStep); handled = true; }
          } else if ((e.key === ']' || e.key === '}' || e.key === 'PageDown') && rot) {
            if (m.rotate) { m.rotate(-rStep); handled = true; }
          }

          if (handled) {
            e.preventDefault();
            if (typeof config.onAfterChange === 'function') config.onAfterChange();
            syncPositions();
            announce(describeMarker(m) + '.' + readoutSummary());
            if (window.DubinsShare && typeof window.DubinsShare.buildHash === 'function' && !IS_EMBED) {
              try {
                var q = window.DubinsShare.buildHash();
                if (q) history.replaceState(null, '', '#' + q);
              } catch (err) {}
            }
          }
        });

        wrap.appendChild(btn);
        buttons.push(btn);
      })(i);
    }

    wrap.appendChild(hint);
    wrap.appendChild(live);

    // Keep marker overlay positions synchronized after mouse/touch drag, controls, and resize.
    window.addEventListener('resize', syncPositions);
    window.addEventListener('mouseup', syncPositions);
    window.addEventListener('pointerup', syncPositions);
    window.addEventListener('touchend', syncPositions);
    document.addEventListener('change', syncPositions);
    document.addEventListener('input', syncPositions);
    document.addEventListener('click', function (e) {
      if (e.target && e.target.closest && e.target.closest('button')) setTimeout(syncPositions, 0);
    });

    syncPositions();
    setTimeout(syncPositions, 150);

    var handle = { sync: syncPositions, buttons: buttons, wrap: wrap };
    attachedConfigs.push(handle);
    return handle;
  }

  function attachCamera(config) {
    if (!config || !config.canvas || typeof config.rotate !== 'function') return null;
    var canvas = config.canvas;
    if (attachedCanvases.indexOf(canvas) !== -1) return null;
    attachedCanvases.push(canvas);

    var wrap = canvas.parentElement;
    if (!wrap || !wrap.classList.contains('a11y-canvas-wrap')) {
      wrap = document.createElement('div');
      wrap.className = 'a11y-canvas-wrap';
      canvas.parentNode.insertBefore(wrap, canvas);
      wrap.appendChild(canvas);
    }

    canvas.setAttribute('tabindex', '0');
    canvas.setAttribute('aria-roledescription', 'rotatable 3D view');
    var baseLabel = canvas.getAttribute('aria-label') || ('3D view for ' + pageTopic());
    if (baseLabel.indexOf('arrow keys') === -1) {
      canvas.setAttribute('aria-label', baseLabel + '. Use arrow keys to rotate the 3D view.');
    }

    var hint = document.createElement('div');
    hint.className = 'a11y-kbd-hint';
    hint.setAttribute('aria-hidden', 'true');
    hint.textContent = config.zoom
      ? 'Keyboard: arrow keys rotate 3D view, + and - zoom, Shift for fine step.'
      : 'Keyboard: arrow keys rotate 3D view, Shift for fine step.';
    wrap.appendChild(hint);

    canvas.addEventListener('keydown', function (e) {
      var step = e.shiftKey ? 0.04 : 0.14;
      var handled = false;
      if (e.key === 'ArrowLeft') { config.rotate(-step, 0); handled = true; }
      else if (e.key === 'ArrowRight') { config.rotate(step, 0); handled = true; }
      else if (e.key === 'ArrowUp') { config.rotate(0, step); handled = true; }
      else if (e.key === 'ArrowDown') { config.rotate(0, -step); handled = true; }
      else if ((e.key === '+' || e.key === '=') && typeof config.zoom === 'function') { config.zoom(1.12); handled = true; }
      else if ((e.key === '-' || e.key === '_') && typeof config.zoom === 'function') { config.zoom(1 / 1.12); handled = true; }
      if (handled) e.preventDefault();
    });

    return { wrap: wrap };
  }

  function flushQueue() {
    while (queue.length) {
      var cfg = queue.shift();
      try { attachMarkers(cfg); } catch (e) {}
    }
    while (camQueue.length) {
      var ccfg = camQueue.shift();
      try { attachCamera(ccfg); } catch (e) {}
    }
  }

  function init() {
    if (initialized) return;
    initialized = true;
    injectFallbackCss();
    addSkipLink();
    enhanceCanvases();
    enhanceReadouts();
    pairControlLabels();
    flushQueue();
  }

  window.DubinsA11y = {
    _loaded: true,
    attachMarkers: function (cfg) {
      if (!initialized) init();
      return attachMarkers(cfg);
    },
    attachCamera: function (cfg) {
      if (!initialized) init();
      return attachCamera(cfg);
    },
    syncAll: function () {
      for (var i = 0; i < attachedConfigs.length; i++) attachedConfigs[i].sync();
    },
    flush: flushQueue
  };

  if (document.readyState === 'loading') {
    document.addEventListener('DOMContentLoaded', function () { setTimeout(init, 0); });
  } else {
    setTimeout(init, 0);
  }
})();
