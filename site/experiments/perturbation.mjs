// Ordinary pointer events reach OrbitControls. Capture only simulation gestures,
// before the canvas sees them (OrbitControls also assigns meanings to Control).
export function bindPerturbation(stage, getCamera, onMove, onRelease) {
  let gesture;
  function release() {
    if (!gesture) return;
    const { id } = gesture;
    gesture = null;
    if (stage.hasPointerCapture(id)) stage.releasePointerCapture(id);
    stage.classList.remove("perturbing");
    onRelease();
  }
  stage.addEventListener("pointerdown", event => {
    if (gesture || !event.ctrlKey || ![0, 2].includes(event.button)) return;
    event.preventDefault();
    event.stopPropagation();
    stage.focus({ preventScroll: true });
    gesture = { id: event.pointerId, x: event.clientX, y: event.clientY,
      torque: event.button === 0 };
    stage.setPointerCapture(event.pointerId);
  }, true);
  stage.addEventListener("pointermove", event => {
    if (event.pointerId !== gesture?.id) return;
    event.stopPropagation();
    if (!event.ctrlKey) { release(); return; }
    const dx = event.clientX - gesture.x, dy = gesture.y - event.clientY;
    if (!gesture.moved && Math.hypot(dx, dy) < 4) return;
    gesture.moved = true;
    stage.classList.add("perturbing");
    const k = 1 / Math.max(1, stage.clientWidth / 4, Math.hypot(dx, dy));
    // Drag force in the camera plane. Torque rotates about the perpendicular
    // in-plane axis. The schematic fallback looks along world +y with z up.
    const a = k * (gesture.torque ? -dy : dx);
    const b = k * (gesture.torque ? dx : dy);
    const basis = getCamera()?.matrixWorld.elements;
    const vector = basis ? [0, 1, 2].map(i => a*basis[i] + b*basis[4+i]) : [a, 0, b];
    onMove(gesture.torque, vector);
  }, true);
  for (const name of ["pointerup", "pointercancel", "lostpointercapture"]) {
    stage.addEventListener(name, event => {
      if (gesture?.id === event.pointerId) { event.stopPropagation(); release(); }
    }, true);
  }
  stage.addEventListener("contextmenu", event => { if (event.ctrlKey) event.preventDefault(); });
  window.addEventListener("keyup", event => { if (event.key === "Control") release(); });
  window.addEventListener("blur", release);
  return release;
}
