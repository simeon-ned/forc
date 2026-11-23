// Keep navigation available without letting it dominate a narrow reading viewport.
const narrowScreen = window.matchMedia('(max-width: 820px)');
function arrangeNavigation() {
  document.querySelectorAll('[data-collapse-mobile]').forEach(panel => {
    panel.open = !narrowScreen.matches;
  });
}
arrangeNavigation();
narrowScreen.addEventListener('change', arrangeNavigation);

// Wide equations remain keyboard-scrollable instead of shrinking their notation.
function markWideEquations() {
  document.querySelectorAll('.lecture-body .katex-display').forEach(equation => {
    const wide = equation.scrollWidth > equation.clientWidth + 1;
    equation.classList.toggle('equation-scroll', wide);
    let hint = equation.nextElementSibling;
    if (!hint?.classList.contains('equation-hint')) hint = null;
    if (wide) {
      if (!hint) {
        hint = document.createElement('span');
        hint.className = 'equation-hint';
        hint.textContent = 'Scroll equation horizontally →';
        equation.insertAdjacentElement('afterend', hint);
      }
      equation.tabIndex = 0;
      equation.setAttribute('role', 'region');
      equation.setAttribute('aria-label', 'Equation: scroll horizontally to read all terms');
    } else {
      hint?.remove();
      equation.removeAttribute('tabindex');
      equation.removeAttribute('role');
      equation.removeAttribute('aria-label');
    }
  });
}
document.fonts.ready.then(markWideEquations);
window.addEventListener('resize', markWideEquations);

// Measure the scene in the document that actually scrolls. A lazy iframe may
// finish initializing while it is already in view.
const experiments = document.querySelectorAll('iframe.lecture-experiment');
function sceneOverlap(frame) {
  const scene = frame.contentDocument?.querySelector('#motion-stage,#viewport');
  if (!scene) return 0;
  const outer = frame.getBoundingClientRect();
  const inner = scene.getBoundingClientRect();
  const x = outer.left + frame.clientLeft, y = outer.top + frame.clientTop;
  const left = Math.max(0, x, x + inner.left);
  const right = Math.min(innerWidth, x + frame.clientWidth, x + inner.right);
  const top = Math.max(0, y, y + inner.top);
  const bottom = Math.min(innerHeight, y + frame.clientHeight, y + inner.bottom);
  return right > left ? Math.max(0, bottom - top) : 0;
}
function updatePlayback(frame) {
  const visible = String(!document.hidden && sceneOverlap(frame) > 0);
  if (frame.dataset.sceneVisible === visible) return;
  frame.dataset.sceneVisible = visible;
  frame.contentWindow?.dispatchEvent(new Event('forc-scene-visibility'));
}
if (experiments.length) {
  let scheduled = false;
  const refresh = () => {
    if (scheduled) return;
    scheduled = true;
    requestAnimationFrame(() => {
      scheduled = false;
      experiments.forEach(updatePlayback);
    });
  };
  window.addEventListener('scroll', refresh, {passive: true, capture: true});
  window.addEventListener('resize', refresh);
  window.addEventListener('pageshow', refresh);
  document.addEventListener('visibilitychange', () => experiments.forEach(updatePlayback));
}
for (const frame of experiments) {
  let observer;
  function fit() {
    observer?.disconnect();
    const body = frame.contentDocument?.body;
    if (!body) return;
    const resize = () => {
      const height = Math.ceil(body.getBoundingClientRect().height);
      if (height > 0) frame.style.height = height + 'px';
      updatePlayback(frame);
    };
    observer = new ResizeObserver(resize);
    observer.observe(body);
    resize();
  }
  frame.addEventListener('forc-measure-scene', () => updatePlayback(frame));
  frame.addEventListener('load', fit);
  fit();
}
document.querySelectorAll('details.derivation').forEach(detail =>
  detail.addEventListener('toggle', markWideEquations));

// Space on the reading page targets the most visible experiment scene.
document.addEventListener('keydown', event => {
  if (event.code !== 'Space' || event.defaultPrevented || event.altKey || event.ctrlKey || event.metaKey ||
      event.target.closest('button,input,select,textarea,summary,a,[contenteditable=true]')) return;
  let target, best = 0;
  for (const frame of experiments) {
    const overlap = sceneOverlap(frame);
    if (overlap > best) { best = overlap; target = frame; }
  }
  if (!target) return;
  event.preventDefault();
  if (!event.repeat) target.contentWindow.dispatchEvent(new Event('forc-toggle-playback'));
});
