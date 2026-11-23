export default {
  render({model, el}) {
    const config = model.get("settings");
    const view = crypto.randomUUID?.() ?? String(Math.random());
    const root = document.createElement("section");
    root.className = "forc-arm";
    root.innerHTML = `<div class="forc-arm-stage" tabindex="0">
      <img alt="Live MuJoCo arm and its target frame" draggable="false">
      <span class="forc-arm-time"></span></div>
      <div class="forc-arm-toolbar"><button type="button" class="play">Pause</button>
      <button type="button" class="reset">Reset</button><button type="button" class="push">Push wrist</button>
      <details open><summary>Experiment controls</summary><div class="options"></div></details></div>
      <p class="metrics" role="status">Connecting to Python…</p>`;
    el.append(root);
    const stage = root.querySelector(".forc-arm-stage");
    stage.setAttribute("aria-label", config.robot + " view. Drag to orbit. Space pauses.");
    const image = stage.querySelector("img");
    const play = root.querySelector(".play");
    const metrics = root.querySelector(".metrics");
    const options = root.querySelector(".options");
    let visible = false, playing = true, pending = false, closed = false, dirty = true;
    let timer, last = performance.now(), url, pointer;
    const actions = [];

    function schedule(delay = 0) {
      clearTimeout(timer);
      if (!closed && visible && !document.hidden && !pending && (playing || dirty)) {
        timer = setTimeout(request, delay);
      }
    }
    function request() {
      const now = performance.now();
      const seconds = playing ? Math.min(0.12, (now-last)/1000) : 0;
      last = now;
      pending = true;
      dirty = false;
      model.send({type:"frame", view, seconds, actions:actions.splice(0)});
    }
    function act(type, value = null) {
      actions.push([type,value]);
      dirty = true;
      schedule();
    }
    function toggle() {
      playing = !playing;
      play.textContent = playing ? "Pause" : "Run";
      last = performance.now();
      dirty = true;
      schedule();
    }
    function select(label, values, initial, onChange) {
      const wrap = document.createElement("label"), input = document.createElement("select");
      input.setAttribute("aria-label",label);
      wrap.append(label, input);
      for (const value of values) input.add(new Option(value, value));
      input.value = initial;
      input.onchange = () => onChange(input.value);
      options.append(wrap);
    }
    select("Controller", config.controllers, config.controller, value => act("controller",value));
    if (config.targets.length) {
      select("Target", config.targets, config.target, value => act("target",value));
    } else {
      select("Reach duration (s)", ["1.5","0.75"], config.duration, value => act("duration",Number(value)));
      select("Torque cap (N m)", [12,25,50,100], config.limit, value => act("limit",Number(value)));
    }
    play.onclick = toggle;
    root.querySelector(".reset").onclick = () => act("reset");
    root.querySelector(".push").onclick = () => act("push",12);
    stage.onkeydown = ev => {
      if (ev.code === "Space") { ev.preventDefault(); ev.stopPropagation(); toggle(); }
    };
    stage.oncontextmenu = ev => ev.preventDefault();
    stage.onpointerdown = ev => {
      ev.preventDefault();
      stage.focus();
      stage.setPointerCapture(ev.pointerId);
      pointer = [ev.clientX,ev.clientY];
    };
    stage.onpointermove = ev => {
      if (!pointer) return;
      const dx = ev.clientX-pointer[0], dy = ev.clientY-pointer[1];
      pointer = [ev.clientX,ev.clientY];
      if (ev.ctrlKey) act("push",Math.max(-25,Math.min(25,3*(dx || -dy))));
      else act("orbit",[dx,dy]);
    };
    stage.onlostpointercapture = () => { pointer = null; };
    function receive(msg, buffers) {
      if (msg.view !== view || closed) return;
      pending = false;
      if (msg.error) {
        playing = false;
        play.textContent = "Run";
        metrics.textContent = msg.error;
        return;
      }
      const next = URL.createObjectURL(new Blob([buffers[0]],{type:"image/jpeg"}));
      image.src = next;
      if (url) URL.revokeObjectURL(url);
      url = next;
      stage.querySelector(".forc-arm-time").textContent = msg.time.toFixed(2) + " s";
      metrics.textContent = msg.status;
      schedule(Math.max(0,65-(performance.now()-last)));
    }
    function visibility() {
      last = performance.now();
      dirty = true;
      schedule();
      if (!visible || document.hidden) model.send({type:"idle"});
    }
    const observer = new IntersectionObserver(entries => {
      visible = entries[0].isIntersecting;
      visibility();
    });
    observer.observe(stage);
    document.addEventListener("visibilitychange", visibility);
    model.on("msg:custom", receive);
    return () => {
      closed = true;
      clearTimeout(timer);
      observer.disconnect();
      document.removeEventListener("visibilitychange",visibility);
      model.off("msg:custom",receive);
      model.send({type:"idle"});
      if (url) URL.revokeObjectURL(url);
    };
  }
};
