import { ArmControl } from "./arm.mjs";
import { HoverCoordinates } from "./hover.mjs";
import { bindPerturbation } from "../perturbation.mjs";
import { visiblePlayback } from "../playback.mjs";
import { MotionView, loadVisual, freeVisual } from "./view.mjs";
import { getMujoco } from "../mujoco.mjs";

const $ = (id) => document.getElementById(id);
const views = {
  ur5e: ["How closely does the UR5e follow the moving joint reference?",
    "Blue: joint tracking error norm (mrad). Gold: zero error. The axes follow the desired tool pose."],
  panda: ["Can the elbow move while the tool holds its pose?",
    "Blue: tool position error (mm). Gold: zero error. The axes mark the selected tool target."],
  upright: ["How does the cart catch a pole released near upright?",
    "Blue: measured pole angle (rad). Gold: the upright target."],
  stance: ["Can G1 maintain single support after a lateral push?",
    "Blue: lateral center-of-mass error (mm). Gold: equilibrium. Each reset includes a 15 N lateral pulse from 1.0 to 1.1 s."],
  hover: [
    "Can four rotors correct six pose errors at once?",
    "Blue: measured error. Gold: zero error at the hover target.",
  ],
  cartpole: [
    "How closely does an open-loop replay follow the optimized swing?",
    "Blue: simulated pole angle (rad). Gold: planned angle.",
  ],
  g1: [
    "Where does the simulated pelvis depart from the reference during the flip?",
    "Blue: simulated pelvis height (m). Gold: reference. Translucent model: reference pose. The purple path is the committed part of the predicted pelvis path.",
  ],
  go2: [
    "How quickly can Go2 change direction?",
    "Blue: measured selected velocity. Gold: joystick command in the same units.",
  ],
  balance: [
    "Does G1 recover after a 60 N lateral push lasting 0.1 s?",
    "Blue: lateral center of mass (m). Gold: initial target (0 m).",
  ],
};
const run = $("run"),
  reset = $("reset");
const query = new URLSearchParams(location.search);
const mode = query.get("task");
const isArm = mode === "ur5e" || mode === "panda";
const isCart = mode === "cartpole" || mode === "upright";
const forceTargets = {
  ur5e: {body: "wrist_3_link", initial: 8, max: 40},
  panda: {body: "link7", initial: 8, max: 40},
  upright: { body: "cart", initial: 3, max: 15 },
  stance: { body: "pelvis", initial: 15, max: 100 },
  g1: { body: "pelvis", initial: 90, max: 240 },
  balance: { body: "pelvis", initial: 70, max: 180 },
  hover: { body: "x2", initial: 3, max: 12 },
  cartpole: { body: "cart", initial: 6, max: 20 },
  go2: { body: "base", initial: 30, max: 80 },
};
let targetBody, forceLimit, pulse = 0, pulseEnd = 0, drag = null, releaseDrag = () => {}, animation;

const recorded = mode === "g1" || mode === "balance";
const forceAxis = mode === "balance" || mode === "stance" ? 1 : 0;
let branch = false, samples, branchSteps;
let view;
let mj,
  m,
  d,
  data,
  state,
  running = false,
  frame = 0,
  trace = [],
  setup = 0;
let method, cmd, axis, lastTime, accumulated;
let armControl, stanceDelta, liftedPads, releaseAngle = 0.12;
const hoverLabels = ["Position x (m)", "Position y (m)", "Position z (m)",
  "Rotation x (rad)", "Rotation y (rad)", "Rotation z (rad)"];
const hoverStarts = { coupled: [0.15, -0.1, 0.12, 0.12, 0.2, -0.15],
  trim: [0, 0, 0, 0, 0, 0] };
let hoverGainKey = "gain";
let hover, heading = 0, offsets = [...hoverStarts.coupled], hoverAxis = 4;
const blue = "#205b95",
  gold = "#ac611b";
async function file(name, format = "json") {
  const response = await fetch("data/" + name);
  if (!response.ok) throw Error("Missing experiment asset: " + name);
  return response[format]();
}
function range(label, min, max, step, value, onInput, parent = $("inputs")) {
  const wrap = document.createElement("label"),
    input = document.createElement("input"),
    out = document.createElement("output");
  input.type = "range";
  Object.assign(input, { min, max, step, value });
  out.value = value;
  input.setAttribute("aria-label", label);
  input.oninput = () => {
    out.value = input.value;
    onInput(Number(input.value));
  };
  wrap.append(label, input, out);
  parent.append(wrap);
  return { input, out };
}
function choice(label, options, change) {
  const wrap = document.createElement("label"),
    sel = document.createElement("select");
  for (const [value, name] of options) sel.add(new Option(name, value));
  sel.setAttribute("aria-label", label);
  sel.onchange = () => change(sel.value);
  wrap.append(label, sel);
  $("inputs").append(wrap);
  return sel;
}
function pause() {
  running = false;
  cancelAnimationFrame(animation);
  releaseDrag();
  run.textContent = "Run";
}
function params() {
  $("inputs").replaceChildren();
  if (isArm) {
    const options = mode === "ur5e"
      ? [["gravity","PD + gravity"],["id","Inverse dynamics"],["pd","Joint PD"]]
      : [["projected","Projected posture"],["raw","Raw posture"],["hold","Tool only"]];
    choice("Controller", options, value => {armControl.method = value; restart();});
    if (mode === "ur5e") {
      choice("Reach duration", [["1.5","1.50 s"],["0.75","0.75 s"]], value => {
        armControl.duration = Number(value); restart();
      });
      range("Torque cap (N m)", 12, 100, 1, armControl.limit, value => {
        armControl.limit = value; restart();
      });
    } else {
      const poses = ["Hold", "Translate", "Rotate", "Moving cube"];
      choice("Target", poses.map(p => [p,p]), value => {
        armControl.setTarget(value,d.time);
        draw();
      });
    }
  }
  if (mode === "upright") range("Initial pole angle (rad)", -0.35, 0.35, 0.01, releaseAngle, angle => {
    releaseAngle = angle;
    restart();
  });
  if (mode === "hover") {
    const presets = choice("Initial pose", [["coupled", "Coupled six-axis error"],
      ["trim", "At trim"]], key => {
      offsets = [...hoverStarts[key]];
      sliders.forEach(({input, out}, i) => { input.value = out.value = offsets[i]; });
      restart();
    });
    choice("Rotor effort weight", [["gain", "R = 0.1 I"], ["effortGain", "R = 0.8 I"]], key => {
      hoverGainKey = key;
      restart();
    }).value = hoverGainKey;
    const custom = new Option("Custom", "custom");
    custom.disabled = true;
    presets.add(custom);
    range("Target heading (deg)", -180, 180, 5, 0, value => {
      heading = value * Math.PI / 180;
      restart();
    });
    const group = document.createElement("details"), summary = document.createElement("summary");
    summary.textContent = "Set individual pose offsets";
    group.append(summary);
    $("inputs").append(group);
    const sliders = hoverLabels.map((label, i) => range(label, i < 3 ? -0.4 : -1.4,
      i < 3 ? 0.4 : 1.4, 0.01, offsets[i], value => {
        offsets[i] = value;
        presets.value = "custom";
        restart();
      }, group));
    const plot = choice("Trace", hoverLabels.map((name, i) => [String(i), name]), value => {
      hoverAxis = Number(value);
      trace = [];
      draw();
    });
    plot.value = String(hoverAxis);
    $("pose-readout").hidden = false;
  }
  if (mode === "cartpole" || mode === "balance") {
    const opts =
      mode === "cartpole"
        ? [
            ["collocation", "Trapezoidal collocation"],
            ["ilqr", "iLQR"],
          ]
        : [
            ["PPO", "Stepping policy"],
            ["MPC", "Reduced-order MPC + joint PD"],
          ];
    method = opts[0][0];
    const selector = choice(mode === "cartpole" ? "Planning method" : "Controller", opts, (v) => {
      method = v;
      restart();
    });
    if (mode === "balance" && query.get("controller") === "MPC") selector.value = method = "MPC";
  }
  if (mode === "go2") {
    ["Forward (m/s)", "Lateral (m/s)", "Yaw (rad/s)"].forEach((l, i) =>
      range(l, -1, 1, 0.05, cmd[i], (v) => {
        cmd[i] = v;
      }),
    );
    choice(
      "Plot",
      [
        ["0", "Forward speed (m/s)"],
        ["1", "Lateral speed (m/s)"],
        ["2", "Yaw rate (rad/s)"],
      ],
      (v) => {
        axis = Number(v);
        trace = [];
      },
    );
  }
  if (mode === "g1") {
    range("Clip frame", 0, data.frames.length - 1, 1, 0, (v) => {
      playback.request(false);
      branch = false;
      updateStatus();
      frame = v;
      trace = [];
      draw();
    });
  }
}
function showForce(value, unit = "N") {
  const indicator = $("force-value");
  indicator.value = value.toFixed(1) + " " + unit;
  indicator.hidden = value === 0;
}
function configureDisturbance() {
  const { body, initial, max } = forceTargets[mode];
  targetBody = mj.mj_name2id(m, mj.mjtObj.mjOBJ_BODY.value, body);
  if (targetBody < 1) throw Error("Missing disturbance body: " + body);
  forceLimit = initial;
  $("disturbance").hidden = false;
  range("Force limit (N)", 1, max, 1, initial, v => { forceLimit = v; }, $("force-level"));
  const arm = {ur5e:0.2, panda:0.2, upright: 0.4, stance: 0.3, hover: 0.14, cartpole: 0.4, go2: 0.2, g1: 0.3, balance: 0.3}[mode];
  const torqueBody = isCart ? mj.mj_name2id(m, mj.mjtObj.mjOBJ_BODY.value, "pole") : targetBody;
  $("force-help").textContent = "Ctrl + right drag applies force to the " + body +
    ". Ctrl + left drag twists the " + (isCart ? "pole" : body) +
    ". Direction follows the camera. The buttons apply a 0.10 s pulse along world " + (forceAxis ? "y" : "x") + ".";
  if (forceAxis) {
    $("push").textContent = "Push +y";
    $("pull").textContent = "Pull −y";
  }
  const stage = $("motion-stage");

  function start() {
    if (ended()) restart(true);
    if (recorded && !branch) beginBranch();
    playback.request(true);
  }
  function impulse(sign) {
    start();
    releaseDrag();
    pulse = sign * forceLimit;
    pulseEnd = d.time + 0.1;
    showForce(pulse);
  }
  $("push").onclick = () => impulse(1);
  $("pull").onclick = () => impulse(-1);
  releaseDrag = bindPerturbation(stage, () => view?.camera, (torque, direction) => {
    if (!drag) { start(); pulse = 0; }
    const limit = forceLimit * (torque ? arm : 1);
    drag = { body: torque ? torqueBody : targetBody, offset: torque ? 3 : 0,
      vector: direction.map(v => limit*v) };
    showForce(Math.hypot(...drag.vector), torque ? "N·m" : "N");
  }, () => { drag = null; showForce(0); });
}
function stepWithForce(baseForce = 0) {
  const external = d.xfrc_applied;
  external.fill(0);
  external[6 * targetBody + forceAxis] = baseForce + (d.time + 1e-10 < pulseEnd ? pulse : 0);
  if (drag) drag.vector.forEach((v,i) => { external[6*drag.body + drag.offset + i] += v; });
  mj.mj_step(m, d);
}
function sensor(name) {
  const id = mj.mj_name2id(m, mj.mjtObj.mjOBJ_SENSOR.value, name);
  return d.sensordata.subarray(
    m.sensor_adr[id],
    m.sensor_adr[id] + m.sensor_dim[id],
  );
}
async function load() {
  const ticket = ++setup;
  view?.dispose();
  view = null;
  $("robot-view").hidden = true;
  $("scene").hidden = mode === "hover";
  $("hover-view-message").hidden = mode !== "hover";
  pause();
  run.disabled = reset.disabled = true;
  armControl?.dispose();
  hover?.dispose();
  stanceDelta?.delete();
  d?.delete();
  m?.delete();
  m = d = armControl = hover = stanceDelta = null;
  $("question").textContent = views[mode][0];
  $("legend").textContent = views[mode][1];
  $("status").textContent = "Loading…";
  const files = {
    upright: "upright", stance: "stance",
    hover: "hover",
    cartpole: "cartpole",
    go2: "go2-policy",
    g1: "g1",
    balance: "g1-balance",
  };
  const values = await Promise.all([
    file((isArm ? mode : files[mode]) + ".json"),
    file((isArm ? mode : { upright: "cartpole", stance: "g1-balance-live", hover: "quadrotor", cartpole: "cartpole", go2: "go2",
           g1: "g1-flip-live", balance: "g1-balance-live" }[mode]) + ".xml", "text"),
    getMujoco(message => { if (ticket === setup) $("status").textContent = message; }),
    recorded ? Promise.all((mode === "g1" ? ["g1-flip"] : ["g1-balance-MPC", "g1-balance-PPO"])
      .map(async name => new Float32Array(await file(name + ".bin", "arrayBuffer")))) : null,
  ]);
  if (ticket !== setup) return;
  data = values[0];
  {
    mj = values[2];
    mj.FS.writeFile("/teaching.xml", values[1]);
    m = mj.MjModel.from_xml_path("/teaching.xml");
    d = new mj.MjData(m);
  }
  let schematic = false;
  let visual;
  try {
    visual = await loadVisual(mode);
    if (ticket !== setup) { freeVisual(visual); return; }
    $("robot-view").hidden = false;
    view = new MotionView($("robot-view"), mode, visual, isArm ? data.camera : undefined);
    $("scene").hidden = true;
    $("hover-view-message").hidden = true;
  } catch (error) {
    if (ticket !== setup) return;
    if (visual) freeVisual(visual);
    $("robot-view").hidden = true;
    schematic = mode !== "hover";
    if (mode === "hover") $("hover-view-message").textContent = "3D view unavailable. The live pose and thrust readings are below.";
    $("retry").hidden = false;
    console.warn("Could not load the 3D view:", error);
  }
  if (isArm) armControl = new ArmControl(mj, m, data, mode);
  if (mode === "hover") hover = new HoverCoordinates(mj, m);
  if (mode === "stance") {
    stanceDelta = new mj.DoubleBuffer(m.nv);
    const foot = mj.mj_name2id(m, mj.mjtObj.mjOBJ_BODY.value, "right_ankle_roll_link");
    liftedPads = Array.from(m.geom_bodyid, (body,i) => body === foot ? i : -1).filter(i => i >= 0);
  }
  cmd = [0, 0, 0];
  axis = 0;
  params();
  if (recorded) {
    branchSteps = mode === "g1" ? 2 : 10;
    samples = mode === "g1" ? { flip: values[3][0] } : { MPC: values[3][0], PPO: values[3][1] };
    for (const [key, rows] of Object.entries(samples)) {
      const frames = mode === "g1" ? data.frames : data[key].frames;
      if (rows.length !== (frames.length - 1) * rowSize()) throw Error("Mismatched recording: " + key);
    }
  }
  configureDisturbance();
  restart();
  run.disabled = reset.disabled = false;
  updateStatus();
  if (schematic) $("status").textContent += " · schematic view";
  playback.ready();
}
function updateStatus() {
  $("status").textContent = recorded
    ? (branch ? "Live disturbance · recorded commands held open-loop" : "Recorded rollout · Ctrl + drag to branch into live physics")
    : "Live MuJoCo simulation";
}
function rowSize() {
  return m.nq + m.nv + branchSteps * m.nu;
}
function sampleRow() {
  const tape = mode === "g1" ? samples.flip : samples[method];
  const start = frame * rowSize();
  return tape.subarray(start, start + rowSize());
}
function beginBranch() {
  const row = sampleRow();
  mj.mj_resetData(m, d);
  d.qpos.set(row.subarray(0, m.nq));
  d.qvel.set(row.subarray(m.nq, m.nq + m.nv));
  d.time = mode === "balance" ? data[method].trace[frame][0] : frame * data.dt;
  mj.mj_forward(m, d);
  branch = true;
  updateStatus();
}
function advanceBranch() {
  const row = sampleRow();
  for (let j = 0; j < branchSteps; j++) {
    const start = m.nq + m.nv + j * m.nu;
    d.ctrl.set(row.subarray(start, start + m.nu));
    // Retain the recorded lateral pulse as well as the reader's intervention.
    const baseForce = mode === "balance" && d.time >= 2 - 1e-9 && d.time < 2.1 - 1e-9 ? 60 : 0;
    stepWithForce(baseForce);
  }
}
function restart(keepGesture = false) {
  if (keepGesture !== true) releaseDrag();
  branch = false;
  updateStatus();
  pulse = pulseEnd = 0;
  if (m) showForce(0);
  frame = 0;
  trace = [];
  state = { action: Array(12).fill(0), phase: 0 };
  if (m) {
    mj.mj_resetData(m, d);
    if (isArm) armControl.reset(d);
    if (mode === "upright") {
      d.qpos.set([0.15, releaseAngle]);
      applyLqr([...d.qpos, ...d.qvel]);
    }
    if (mode === "stance") {
      d.qpos.set(data.qpos);
      d.ctrl.set(data.trim);
      mj.mj_forward(m, d);
      state.comY = d.subtree_com[3*targetBody + 1];
    }
    if (mode === "hover") {
      hover.reset(d, offsets, heading);
      updateHoverControl();
      view?.setHoverHeading(heading);
    }
    if (mode === "cartpole") {
      m.opt.timestep = data.dt / 8;
      d.qpos[1] = Math.PI;
    }
    if (mode === "go2") {
      mj.mj_resetDataKeyframe(m, d, 0);
      d.qpos.set(data.stand, 7);
      mj.mj_forward(m, d);
      const feet = ["FL", "FR", "RL", "RR"].map((name) =>
        mj.mj_name2id(m, mj.mjtObj.mjOBJ_SITE.value, name),
      );
      d.qpos[2] += 0.023 - Math.min(...feet.map((i) => d.site_xpos[3 * i + 2]));
    }
    mj.mj_forward(m, d);
  }
  draw();
}
const dot = (a, b) => a.reduce((sum, v, i) => sum + v * b[i], 0);
function actor(obs) {
  let x = obs.map(
    (v, i) => (v - data.mean[i]) / (Math.sqrt(data.var[i]) + 1e-5),
  );
  for (const [i, l] of data.layers.entries()) {
    x = l.w.map((row, j) => dot(row, x) + l.b[j]);
    if (i < data.layers.length - 1)
      x = x.map((v) => (v >= 0 ? v : Math.expm1(v)));
  }
  return x;
}
function applyLqr(error, gain = data.gain) {
  const requested = gain.map((row, i) => data.trim[i] - dot(row, error));
  d.ctrl.set(requested.map((u, i) => Math.min(data.bounds[i][1], Math.max(data.bounds[i][0], u))));
  return requested;
}
function updateHoverControl() {
  state.requested = applyLqr(hover.feedbackError(d), data[hoverGainKey]);
}
function advance() {
  if (ended()) restart();
  if (branch) advanceBranch();
  if (isArm) {
    for (let i = 0; i < 5; i++) {
      mj.mj_forward(m, d);
      armControl.command(d);
      stepWithForce();
    }
  } else if (mode === "hover" || mode === "upright") {
    if (mode === "hover") updateHoverControl();
    else applyLqr([...d.qpos, ...d.qvel]);
    stepWithForce();
  } else if (mode === "stance") {
    // Five 2 ms closed-loop physics steps per 10 ms display sample.
    for (let i = 0; i < 5; i++) {
      mj.mj_differentiatePos(m, stanceDelta, 1, data.qpos, d.qpos);
      applyLqr([...stanceDelta.GetView(), ...d.qvel]);
      stepWithForce(d.time >= 1 - 1e-9 && d.time < 1.1 - 1e-9 ? 15 : 0);
    }
  } else if (mode === "go2") {
    const moving = Math.hypot(...cmd) > 0.01;
    const obs = [
      ...sensor("vel"),
      ...sensor("gyro"),
      ...sensor("up"),
      ...data.stand.map((v, i) => d.qpos[7 + i] - v),
      ...d.qvel.slice(6),
      ...state.action,
      ...cmd,
      moving ? Math.sin(state.phase) : 0,
      moving ? Math.cos(state.phase) : 0,
    ];
    const direct = actor(obs),
      reflected = actor(data.mirror.map((j, i) => obs[j] * data.sign[i]));
    state.action = direct.map(
      (v, i) => (v + reflected[data.legs[i]] * data.legSign[i]) / 2,
    );
    d.ctrl.set(state.action.map((a, i) => data.stand[i] + 0.5 * a));
    for (let j = 0; j < 5; j++) stepWithForce();
    state.phase = (state.phase + 2 * Math.PI * 2 * 0.02) % (2 * Math.PI);
  } else if (mode === "cartpole") {
    const u = data[method].u;
    for (let j = 0; j < 8; j++) {
      d.ctrl[0] =
        method === "ilqr"
          ? u[frame]
          : u[frame] + ((u[frame + 1] - u[frame]) * j) / 8;
      stepWithForce();
    }
  }
  if (m) {
    if (!drag) showForce(d.xfrc_applied[6 * targetBody + forceAxis]);
    mj.mj_forward(m, d);
  }
  frame++;
}
function ended() {
  if (isArm || ["hover", "upright", "stance"].includes(mode)) return false;
  if (mode === "cartpole") return frame >= data[method].x.length - 1;
  if (mode === "g1") return frame >= data.frames.length - 1;
  if (mode === "balance") return frame >= data[method].frames.length - 1;
  return frame > 0 && sensor("up")[2] < 0;
}
const ctx = $("scene").getContext("2d"),
  chart = $("plot").getContext("2d");
function stroke(context, points, color, width = 3) {
  if (!points.length) return;
  context.beginPath();
  context.strokeStyle = color;
  context.lineWidth = width;
  context.moveTo(...points[0]);
  for (const p of points.slice(1)) context.lineTo(...p);
  context.stroke();
}
function draw() {
  if (isArm) armControl.drawTarget(view, d.time);
  view?.update(data,d,frame,method,branch);
  ctx.clearRect(0, 0, 780, 320);
  stroke(
    ctx,
    [
      [0, 280],
      [780, 280],
    ],
    "#9aacc1",
    1,
  );
  let actual,
    ref,
    time,
    extra = "";
  function skeleton(pts, parents, center, scale, color) {
    const proj = ([x, y, z]) => [
      390 + scale * (x - center + 0.45 * y),
      280 - scale * (z - 0.12 * y),
    ];
    for (let i = 1; i < pts.length; i++)
      if (parents[i] > 0)
        stroke(ctx, [proj(pts[parents[i]]), proj(pts[i])], color, 4);
  }
  if (isArm) {
    time = d.time;
    ref = 0;
    if (mode === "ur5e") {
      actual = 1000*Math.hypot(...armControl.jointReference(time).q.map((q,i) => q-d.qpos[i]));
      const rms = Math.sqrt(armControl.sumSquares / Math.max(1,armControl.samples));
      extra = " · reach RMS " + (1000*rms).toFixed(2) + " mrad · " +
        (time < armControl.duration ? "moving" : "holding") +
        " · reach peak torque " + armControl.peakTorque.toFixed(2) + " N m" +
        " · clipped " + (100*armControl.clippedSteps/Math.max(1,armControl.movingSteps)).toFixed(1) + "%";
    } else {
      const e = armControl.poseError(d);
      actual = 1000*Math.hypot(...e.slice(0,3));
      extra = " · orientation error " + (Math.hypot(...e.slice(3))*180/Math.PI).toFixed(2) +
        "° · joint 3 travel " + ((d.qpos[2]-data.start[2])*180/Math.PI).toFixed(1) + "°";
    }
    if (!view) {
      const pts = Array.from({length:m.nbody}, (_,i) => d.xpos.subarray(3*i,3*i+3));
      skeleton(pts, m.body_parentid, 0, 240, blue);
    }
  } else if (mode === "hover") {
    const q = d.qpos;
    const errors = hover.poseError(q);
    actual = errors[hoverAxis];
    ref = 0;
    const format = values => Array.from(values, v => (Math.abs(v) < 0.0005 ? 0 : v).toFixed(3)).join("  ");
    $("position-error").textContent = format(errors.subarray(0,3));
    $("rotation-error").textContent = format(errors.subarray(3));
    $("requested-thrust").textContent = format(state.requested);
    $("applied-thrust").textContent = format(d.ctrl);
    time = d.time;
    extra = " · x " + q[0].toFixed(3) + " m · peak command " + Math.max(...d.ctrl).toFixed(2) + " N";
  } else if (mode === "stance") {
    time = d.time;
    ref = 0;
    actual = 1000 * (d.subtree_com[3*targetBody + 1] - state.comY);
    const clearance = Math.min(...liftedPads.map(i => d.geom_xpos[3*i + 2] - m.geom_size[3*i]));
    extra = " · right foot clearance " + (100*clearance).toFixed(1) + " cm";
    if (!view) {
      const pts = Array.from({length:m.nbody}, (_,i) => d.xpos.subarray(3*i, 3*i+3));
      skeleton(pts, m.body_parentid, 0, 160, blue);
    }
  } else if (isCart) {
    time = d.time;
    actual = d.qpos[1];
    ref = mode === "upright" ? 0 : data[method].x[frame][1];
    if (mode === "upright") extra = " · cart " + d.qpos[0].toFixed(3) + " m · motor " + d.ctrl[0].toFixed(2) + " N";
    const drawPole = (x, a, color) => {
      const px = 390 + 115 * x;
      stroke(
        ctx,
        [
          [px, 157],
          [px + 95 * Math.sin(a), 157 - 95 * Math.cos(a)],
        ],
        color,
        5,
      );
      ctx.fillStyle = color;
      ctx.fillRect(px - 16, 152, 32, 10);
    };
    drawPole(mode === "upright" ? 0 : data[method].x[frame][0], ref, gold);
    drawPole(d.qpos[0], actual, blue);
  } else if (mode === "g1" || mode === "balance") {
    const balance = mode === "balance",
      record = balance ? data[method] : data;
    const f = record.frames[frame],
      pts = branch ? Array.from({length:m.nbody}, (_, i) => d.xpos.subarray(3*i, 3*i+3)) : (balance ? f : f.body);
    if (!balance) {
      skeleton(f.ref, record.parents, 0, 155, "#89b9e1");
      const index = Math.min(
        Math.floor(frame / data.commit),
        data.windows.length - 1,
      );
      const path = data.windows[index].map(([x, y, z]) => [
        390 + 155 * (x + 0.45 * y),
        280 - 155 * (z - 0.12 * y),
      ]);
      stroke(ctx, path, "#bba67d", 2);
      stroke(ctx, path.slice(0, data.commit + 1), "#702f52", 4);
      const slider = $("inputs").querySelector("input");
      if (slider) {
        slider.value = frame;
        slider.nextElementSibling.value = frame;
      }
    }
    skeleton(pts, record.parents, 0, 155, blue);
    time = balance ? record.trace[frame][0] : frame * data.dt;
    actual = balance ? (branch ? d.subtree_com[3 * targetBody + 1] : record.trace[frame][1]) : pts[data.pelvis][2];
    ref = balance ? 0 : f.ref[data.pelvis][2];
    extra = branch ? " · pelvis x " + d.qpos[0].toFixed(3) + " m" : balance
      ? record.fell && ended()
        ? " · fall"
        : ""
      : " · L/R foot load " +
        f.footLoad.map((n) => n.toFixed(0)).join("/") +
        " N · torque norm " +
        f.torque.toFixed(1) +
        " N·m";
  } else {
    const pts = Array.from({ length: m.nbody }, (_, i) =>
      Array.from(d.xpos.slice(3 * i, 3 * i + 3)),
    );
    const center = d.qpos[0],
      project = ([x, y, z]) => [
        390 + 380 * (x - center + 0.45 * y),
        280 - 380 * (z - 0.12 * y),
      ];
    const base = mj.mj_name2id(m, mj.mjtObj.mjOBJ_BODY.value, "base");
    for (const name of ["FL", "FR", "RL", "RR"]) {
      const site = mj.mj_name2id(m, mj.mjtObj.mjOBJ_SITE.value, name);
      const foot = Array.from(d.site_xpos.slice(3 * site, 3 * site + 3));
      const knee = pts[m.site_bodyid[site]];
      stroke(ctx, [project(knee), project(foot)], blue, 5);
      const point = project(foot);
      ctx.fillStyle = gold;
      ctx.beginPath();
      ctx.arc(...point, 4, 0, 2 * Math.PI);
      ctx.fill();
    }
    const trunk = project(pts[base]);
    ctx.fillStyle = "#305d84";
    ctx.beginPath();
    ctx.ellipse(...trunk, 50, 12, 0, 0, 2 * Math.PI);
    ctx.fill();
    skeleton(pts, m.body_parentid, center, 380, blue);
    time = d.time;
    actual = axis === 2 ? sensor("gyro")[2] : sensor("vel")[axis];
    ref = cmd[axis];
    if (ended()) extra = " · fall";
  }
  if (!trace.length || trace.at(-1)[0] !== time)
    trace.push([time, actual, ref]);
  if (trace.length > 550) trace.shift();
  chart.clearRect(0, 0, 780, 130);
  const values = trace.flatMap((r) => r.slice(1)),
    lo = Math.min(-0.05, ...values),
    hi = Math.max(0.05, ...values);
  const y = (v) => 119 - (108 * (v - lo)) / (hi - lo);
  stroke(
    chart,
    [
      [0, y(0)],
      [780, y(0)],
    ],
    "#9aacc1",
    1,
  );
  for (const [j, color] of [
    [2, gold],
    [1, blue],
  ])
    stroke(
      chart,
      trace.map(r => [
        12 + 756 * (r[0] - trace[0][0]) / (time - trace[0][0] || 1),
        y(r[j]),
      ]),
      color,
      2,
    );
  chart.fillStyle = "#274057";
  chart.font = "12px system-ui";
  chart.fillText(hi.toFixed(2), 5, 12);
  chart.fillText(lo.toFixed(2), 5, 127);
  chart.fillText(trace[0][0].toFixed(1) + " s", 44, 127);
  chart.fillText(time.toFixed(1) + " s", 726, 127);
  const units = {
    upright: "rad", stance: "mm", ur5e:"mrad", panda:"mm",
    hover: hoverAxis < 3 ? "m" : "rad",
    cartpole: "rad",
    g1: "m",
    balance: "m",
    go2: axis === 2 ? "rad/s" : "m/s",
  }[mode];
  $("time").textContent = time.toFixed(2) + " s";
  $("signal").textContent =
    "Measured " +
    actual.toFixed(3) +
    " · reference " +
    ref.toFixed(3) +
    " " +
    units +
    extra;
}
function stepTime() {
  return isArm || ["hover", "stance", "upright"].includes(mode) ? 0.01 : mode === "cartpole" ? data.dt : 0.02;
}
function animate(now) {
  if (!running) return;
  accumulated += Math.min(0.05, (now - lastTime) / 1000);
  lastTime = now;
  const stepped = accumulated >= stepTime();
  while (running && accumulated >= stepTime()) {
    accumulated -= stepTime();
    advance();
  }
  if (stepped) draw();
  if (running) animation = requestAnimationFrame(animate);
}
let requested = false;
const playback = visiblePlayback($("motion-stage"), active => {
  if (!active) { pause(); return; }
  running = true;
  run.textContent = "Pause";
  accumulated = 0;
  lastTime = performance.now();
  animation = requestAnimationFrame(animate);
}, () => {
  if (window.parent !== window && !requested && Object.hasOwn(views, mode)) {
    requested = true;
    initialize();
  }
});
run.onclick = playback.toggle;
reset.onclick = restart;
function initialize() {
  $("retry").hidden = true;
  playback.ready(false);
  load().catch((e) => {
    $("status").textContent = "Could not start the simulation. " + e.message;
    $("retry").hidden = false;
  });
}
$("retry").onclick = initialize;
if (Object.hasOwn(views, mode) && window.parent === window) initialize();
