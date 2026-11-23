for (const studio of document.querySelectorAll('.sim-window')) {
  const button = studio.querySelector('.sim-fullscreen');
  const tabs = [...studio.querySelectorAll('.sim-tab')];
  const frame = window.frameElement;
  function expanded() { return document.fullscreenElement === studio || studio.classList.contains('sim-expanded'); }
  function update() {
    button.textContent = expanded() ? 'Exit fullscreen' : 'Fullscreen';
    button.setAttribute('aria-pressed', String(expanded()));
    frame?.dispatchEvent(new Event('forc-measure-scene'));
  }
  function fallback(on) {
    studio.classList.toggle('sim-expanded', on);
    frame?.classList.toggle('expanded-simulation-frame', on);
    update();
  }
  button.addEventListener('click', async () => {
    if (document.fullscreenElement === studio) await document.exitFullscreen();
    else if (expanded()) fallback(false);
    else {
      try { await studio.requestFullscreen(); }
      catch { fallback(true); }
    }
    update();
  });
  document.addEventListener('fullscreenchange', update);
  // Compact panels share a single column; large scenes can show both.
  for (const tab of tabs) tab.addEventListener('toggle', () => {
    if (tab.open && studio.clientWidth < 720) {
      for (const other of tabs) if (other !== tab) other.open = false;
    }
  });
  document.addEventListener('keydown', event => {
    if (event.key !== 'Escape') return;
    if (studio.classList.contains('sim-expanded')) { fallback(false); button.focus(); }
    else if (!expanded()) {
      const tab = tabs.find(item => item.open && item.contains(document.activeElement)) || tabs.find(item => item.open);
      if (tab) { tab.open = false; tab.querySelector('summary').focus(); }
    }
  });
}
