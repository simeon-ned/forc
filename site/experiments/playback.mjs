// Keep the reader's pause choice independent of temporary viewport suspension.
export function visiblePlayback(stage, setRunning, onVisible, autoplay = true) {
  let visible = false, ready = false, wanted = autoplay, active = false;
  function sync() {
    const showing = visible && !document.hidden;
    if (showing) onVisible?.();
    const next = ready && wanted && showing;
    if (next !== active) {
      active = next;
      setRunning(next);
    }
  }
  function toggle() {
    if (!ready) return;
    wanted = !wanted;
    sync();
  }
  const lessonFrame = window.frameElement?.closest("iframe.lecture-experiment");
  function readVisibility() {
    if (lessonFrame?.dataset.sceneVisible !== undefined) {
      visible = lessonFrame.dataset.sceneVisible === "true";
    }
    sync();
  }
  window.addEventListener("forc-scene-visibility", readVisibility);
  const observer = new IntersectionObserver(entries => {
    const entry = entries.at(-1);
    visible = entry.isIntersecting && entry.intersectionRatio > 0;
    lessonFrame?.dispatchEvent(new Event("forc-measure-scene"));
    readVisibility();
  }, {threshold: [0, 0.001]});
  observer.observe(stage);
  // A lazy iframe can finish importing its viewer after the parent has measured it.
  queueMicrotask(readVisibility);
  document.addEventListener("visibilitychange", sync);
  document.addEventListener("keydown", event => {
    if (event.code !== "Space" || event.altKey || event.ctrlKey || event.metaKey ||
        event.target.closest?.("input,select,textarea,button,summary,a,[contenteditable=true]")) return;
    if (!ready) return;
    event.preventDefault();
    if (!event.repeat) toggle();
  });
  window.addEventListener("forc-toggle-playback", toggle);
  return {
    toggle,
    ready(value = true) { ready = value; readVisibility(); },
    request(value) { wanted = value; sync(); },
  };
}
