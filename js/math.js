// Renders LaTeX written as \( ... \) or $$ ... $$ with KaTeX, including text
// that other scripts add to the page later. Skips CDN requests on pages without
// math until math appears, and preloads auto-render in parallel with katex.
(function () {
  const base = 'https://cdnjs.cloudflare.com/ajax/libs/KaTeX/0.16.9/';
  const options = {
    delimiters: [{ left: '$$', right: '$$', display: true }, { left: '\\(', right: '\\)', display: false }],
    throwOnError: false,
  };
  const hasMath = e => /\\\(|\$\$/.test(e.textContent);

  const loadScript = src => new Promise((resolve, reject) => {
    const s = document.createElement('script');
    s.src = base + src;
    s.onload = resolve;
    s.onerror = reject;
    document.head.append(s);
  });

  let ready = null;
  function ensureLoaded() {
    if (ready) return ready;
    const css = document.createElement('link');
    css.rel = 'stylesheet';
    css.href = base + 'katex.min.css';
    document.head.append(css);

    if (!window.renderMathInElement) {
      const pre = document.createElement('link');
      pre.rel = 'preload';
      pre.as = 'script';
      pre.href = base + 'contrib/auto-render.min.js';
      document.head.append(pre);
    }

    ready = (window.katex ? Promise.resolve() : loadScript('katex.min.js'))
      .then(() => window.renderMathInElement || loadScript('contrib/auto-render.min.js'));
    return ready;
  }

  const queue = new Set();
  function schedule(el) {
    if (!el || !el.isConnected || !hasMath(el)) return;
    queue.add(el);
    ensureLoaded().then(() => {
      queue.forEach(node => {
        queue.delete(node);
        if (node.isConnected && hasMath(node)) window.renderMathInElement(node, options);
      });
    });
  }

  if (hasMath(document.body)) schedule(document.body);
  new MutationObserver(records => records.forEach(r => {
    const e = r.target.nodeType === 1 ? r.target : r.target.parentElement;
    if (e && !e.closest('.katex, script, style, textarea, svg')) schedule(e);
  })).observe(document.body, { childList: true, characterData: true, subtree: true });
})();
