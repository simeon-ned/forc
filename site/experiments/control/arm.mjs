// P03 uses fixed-base arms with one unit-gear torque motor per hinge.
const dot = (a, b) => a.reduce((s, x, i) => s + x * b[i], 0);

export class ArmControl {
  constructor(mj, model, preset, robot) {
    this.mj = mj;
    this.model = model;
    this.preset = preset;
    this.robot = robot;
    this.duration = preset.cfg.reach_time;
    this.limit = preset.cfg.torque_limit;
    this.targetMode = "Hold";
    this.method = robot === "ur5e" ? "gravity" : "projected";
    this.scratch = new mj.MjData(model);
    this.site = mj.mj_name2id(model, mj.mjtObj.mjOBJ_SITE.value, "attachment_site");
    const n = model.nv;
    this.work = new mj.DoubleBuffer(n);
    this.quat = new mj.DoubleBuffer(4);
    if (robot === "panda") {
      this.jpos = new mj.DoubleBuffer(3*n);
      this.jrot = new mj.DoubleBuffer(3*n);
      this.rot = new mj.DoubleBuffer(3);
      this.metric = new mj.DoubleBuffer(36);
      this.solution = new mj.DoubleBuffer(6);
    }
  }
  reset(d) {
    d.qpos.set(this.preset.start);
    this.mj.mj_forward(this.model, d);
    this.sumSquares = 0;
    this.samples = 0;
    this.peakTorque = 0;
    this.clippedSteps = 0;
    this.movingSteps = 0;
    if (this.robot === "panda") {
      const i = this.site;
      this.target = d.site_xpos.slice(3*i, 3*i+3);
      this.mj.mju_mat2Quat(this.quat, d.site_xmat.subarray(9*i, 9*i+9));
      this.targetQuat = this.quat.GetView().slice();
      this.origin = this.target.slice();
      this.originQuat = this.targetQuat.slice();
      this.setTarget(this.targetMode, 0);
    }
  }
  setTarget(mode, time) {
    this.targetMode = mode;
    this.targetEpoch = time;
    this.updateTarget(time);
  }
  updateTarget(time) {
    const moving = this.targetMode === "Moving cube";
    const phase = (1 - Math.cos((time-this.targetEpoch)*Math.PI/2))/2;
    const delta = moving ? [-0.06*phase, 0.09*phase, 0.05*phase]
      : [0, this.targetMode === "Translate" ? 0.08 : 0, 0];
    this.target.set(this.origin.map((v,i) => v+delta[i]));
    const angle = (moving ? phase : Number(this.targetMode === "Rotate")) * Math.PI/9;
    // Left-multiply by a world-z rotation in MuJoCo's wxyz order.
    const c = Math.cos(angle/2), s = Math.sin(angle/2), [w,x,y,z] = this.originQuat;
    this.targetQuat.set([c*w-s*z, c*x-s*y, c*y+s*x, c*z+s*w]);
  }
  jointReference(t) {
    const s = Math.min(1, t/this.duration), h = s**3*(10-15*s+6*s*s);
    const dh = 30*s*s*(1-s)**2/this.duration;
    const ddh = 60*s*(1-s)*(1-2*s)/this.duration**2;
    const {goal, start} = this.preset;
    const delta = goal.map((v,i) => v-start[i]);
    return {q:start.map((v,i) => v+h*delta[i]), v:delta.map(v => dh*v), a:delta.map(v => ddh*v)};
  }
  gravity(d) {
    this.scratch.qpos.set(d.qpos);
    this.mj.mj_forward(this.model, this.scratch); // scratch velocity stays zero
    return this.scratch.qfrc_bias;
  }
  jointTorque(d) {
    const ref = this.jointReference(d.time), cfg = this.preset.cfg;
    const e = ref.q.map((q,i) => q-d.qpos[i]);
    const ev = ref.v.map((v,i) => v-d.qvel[i]);
    if (d.time <= this.duration + 1e-10) {
      this.sumSquares += dot(e,e);
      this.samples++;
    }
    if (this.method === "id") {
      const a = ref.a.map((v,i) => v+cfg.acc_kp*e[i]+cfg.acc_kd*ev[i]);
      this.mj.mj_mulM(this.model, d, this.work, a);
      return this.work.GetView().map((u,i) => u+d.qfrc_bias[i]-d.qfrc_passive[i]);
    }
    const g = this.method === "gravity" ? this.gravity(d) : null;
    return e.map((x,i) => cfg.kp*x + cfg.kd*ev[i] + (g ? g[i] : 0));
  }
  poseError(d) {
    const i = this.site;
    const R = d.site_xmat.subarray(9*i, 9*i+9);
    this.mj.mju_mat2Quat(this.quat, R);
    this.mj.mju_subQuat(this.rot, this.targetQuat, this.quat.GetView());
    const local = this.rot.GetView();
    return [...this.target.map((p,j) => p-d.site_xpos[3*i+j]),
      ...[0,1,2].map(j => dot(R.subarray(3*j,3*j+3), local))];
  }
  projected(d, J, candidate) {
    const {mj, model} = this;
    const inverseRows = J.map(row => {
      mj.mj_solveM(model, d, this.work, row);
      return this.work.GetView().slice();
    });
    const metric = this.metric.GetView();
    for (let i=0; i<6; i++) {
      for (let j=0; j<6; j++) metric[6*i+j] = dot(inverseRows[i], J[j]);
    }
    // Remain on the primary task if a disturbance reaches a singular posture.
    if (mj.mju_cholFactor(this.metric, 1e-10) !== 6) return candidate.map(() => 0);
    const rhs = inverseRows.map(row => dot(row, candidate));
    mj.mju_cholSolve(this.solution, this.metric.GetView(), rhs);
    const y = this.solution.GetView();
    return candidate.map((u,k) => u-J.reduce((s,row,i) => s+row[k]*y[i], 0));
  }
  poseTorque(d) {
    this.updateTarget(d.time);
    const n = this.model.nv, cfg = this.preset.cfg;
    this.mj.mj_jacSite(this.model, d, this.jpos, this.jrot, this.site);
    const J = [this.jpos, this.jrot].flatMap(buf =>
      [0,1,2].map(i => buf.GetView().subarray(i*n, (i+1)*n)));
    const wrench = this.poseError(d).map((e,i) => i < 3
      ? cfg.position_kp*e-cfg.position_kd*dot(J[i],d.qvel)
      : cfg.rotation_kp*e-cfg.rotation_kd*dot(J[i],d.qvel));
    const tau = this.gravity(d).map((g,k) => g+J.reduce((s,row,i) => s+row[k]*wrench[i],0));
    if (this.method === "hold") return tau;
    const posture = this.preset.goal.map((q,i) => cfg.posture_kp*(q-d.qpos[i])-cfg.posture_kd*d.qvel[i]);
    const secondary = this.method === "projected" ? this.projected(d,J,posture) : posture;
    return tau.map((u,i) => u+secondary[i]);
  }
  command(d) {
    const u = this.robot === "ur5e" ? this.jointTorque(d) : this.poseTorque(d);
    const bounds = this.model.actuator_ctrlrange;
    const applied = u.map((x,i) => Math.min(this.limit, bounds[2*i+1], Math.max(-this.limit,bounds[2*i],x)));
    d.ctrl.set(applied);
    if (this.robot === "ur5e" && d.time < this.duration - 1e-10) {
      this.peakTorque = Math.max(this.peakTorque, ...applied.map(Math.abs));
      if (u.some((x,i) => Math.abs(x-applied[i]) > 1e-9)) this.clippedSteps++;
      this.movingSteps++;
    }
  }
  drawTarget(view, time) {
    if (!view) return;
    if (this.robot === "panda") {
      view.setToolTarget(this.target, this.targetQuat);
      return;
    }
    this.scratch.qpos.set(this.jointReference(time).q);
    this.mj.mj_kinematics(this.model, this.scratch);
    const i = this.site;
    this.mj.mju_mat2Quat(this.quat, this.scratch.site_xmat.subarray(9*i, 9*i+9));
    view.setToolTarget(this.scratch.site_xpos.subarray(3*i, 3*i+3), this.quat.GetView());
  }
  dispose() {
    for (const buf of [this.scratch,this.work,this.jpos,this.jrot,this.quat,this.rot,this.metric,this.solution])
      buf?.delete();
  }
}
