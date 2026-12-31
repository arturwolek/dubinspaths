// Readouts and explanations go below the plot, so the column beside it holds only
// the sliders, menus, and buttons.
(function () {
  document.querySelectorAll('.viz-layout > .controls').forEach(controls => {
    const text = [...controls.children].filter(e => e.matches('.readout, .hint, .legend, p, ul, ol, table') && !e.querySelector('input, select, button'));
    if (!text.length) return;
    const notes = document.createElement('div');
    notes.className = 'viz-notes';
    notes.append(...text);
    controls.parentNode.after(notes);
  });
})();

// With ?embed in the address, a planner page shows only its visualizer and the
// text next to it, for use inside the tabs of the front page.
// Planner pages keep their reachable set hidden. It is shown only with ?reach,
// inside the Reachable sets page.
(function () {
  if (/[?&]reach\b/.test(location.search)) return;
  const box = document.querySelector('main .reach-embed, main .reach-3d');
  for (let e = box; e; e = e.previousElementSibling) {
    e.style.display = 'none';
    if (/^H[23]$/.test(e.tagName)) break;
  }
})();

// With ?reach, the page shows only its reachable set, for use below the
// visualizer of the front page.
(function () {
  if (!/[?&]reach\b/.test(location.search)) return;
  const main = document.querySelector('main'), box = main && main.querySelector('.reach-embed, .reach-3d');
  if (!box) return;
  document.querySelectorAll('header.site, .hero, footer.site').forEach(e => { e.style.display = 'none'; });
  const keep = new Set([box]);
  for (let e = box.previousElementSibling; e && !/^H[23]$/.test(e.tagName) && !e.classList.contains('viz-wrap') && !e.classList.contains('hint'); e = e.previousElementSibling) {
    e.innerHTML = e.innerHTML.replace('The vehicle parameters are taken from the sliders above.', '');
    keep.add(e);
  }
  [...main.children].forEach(e => { if (!keep.has(e)) e.style.display = 'none'; });
  main.style.margin = '0';
  main.style.padding = '0 2px';
  document.body.style.minHeight = '0';
  if (window.frameElement) {
    new ResizeObserver(() => { window.frameElement.style.height = Math.ceil(main.getBoundingClientRect().bottom) + 48 + 'px'; }).observe(main);
  }
})();

(function () {
  if (!/[?&]embed\b/.test(location.search)) return;
  const hide = e => { e.style.display = 'none'; };
  document.querySelectorAll('header.site, .hero, footer.site').forEach(hide);
  const main = document.querySelector('main'), viz = main && main.querySelector(':scope > .viz-wrap');
  if (!viz) return;
  const keep = new Set([viz]);
  // the instructions above the visualizer
  for (let e = viz.previousElementSibling; e && e.tagName === 'P'; e = e.previousElementSibling) keep.add(e);
  // the reference and any plots below it, up to the next section
  for (let e = viz.nextElementSibling; e && e.tagName !== 'H2'; e = e.nextElementSibling) keep.add(e);
  // the short description goes above the visualizer and the references stay at the bottom
  const top = [...document.querySelectorAll('.hero .lede')];
  const refs = main.querySelector(':scope > #references');
  if (refs) { keep.add(refs); refs.querySelector('h2').textContent = 'References'; }
  main.prepend(...top);
  top.forEach(e => keep.add(e));
  [...main.children].forEach(e => { if (!keep.has(e)) hide(e); });
  main.style.margin = '0';
  main.style.padding = '0 2px';
  document.body.style.minHeight = '0';
  const base = document.createElement('base');
  base.target = '_top';
  document.head.append(base);
})();

// Each menu beside a plot is shown as radio buttons. The hidden menu keeps the
// choice, so the page scripts read and set it as before.
(function () {
  document.querySelectorAll('.viz-wrap select').forEach((select, i) => {
    const box = document.createElement('div');
    box.className = 'radio-list';
    box.setAttribute('role', 'radiogroup');
    const label = select.id && document.querySelector('label[for="' + select.id + '"]') || select.closest('.control')?.querySelector('label');
    if (label) box.setAttribute('aria-label', label.textContent.trim());
    select.after(box);
    select.style.display = 'none';
    // Clicks inside stay inside, so a label around the menu does not take them.
    box.addEventListener('click', e => e.stopPropagation());
    let drawn = '';
    function draw() {
      const options = [...select.options];
      const now = JSON.stringify([select.selectedIndex, select.disabled, options.map(o => [o.text, o.value, o.disabled, o.hidden])]);
      if (now === drawn) return;
      drawn = now;
      const held = box.contains(document.activeElement);
      box.textContent = '';
      options.forEach((option, k) => {
        if (option.hidden) return;
        const row = document.createElement('label'), radio = document.createElement('input');
        radio.type = 'radio';
        radio.name = 'radios-' + i;
        radio.checked = k === select.selectedIndex;
        radio.disabled = select.disabled || option.disabled;
        radio.addEventListener('input', e => e.stopPropagation());
        radio.addEventListener('change', e => {
          e.stopPropagation();
          select.selectedIndex = k;
          select.dispatchEvent(new Event('input', { bubbles: true }));
          select.dispatchEvent(new Event('change', { bubbles: true }));
          draw();
        });
        row.append(radio, ' ' + option.text);
        box.append(row);
      });
      if (held) box.querySelector('input:checked')?.focus();
    }
    draw();
    // A value set by a script fires no event, so the menu is checked regularly.
    setInterval(draw, 250);
  });
})();
