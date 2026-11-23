// The exported gain is for a level vehicle at heading zero. Horizontal dynamics
// are yaw-symmetric in this still-air model. Express world vectors in the trim
// heading frame before applying that same gain at another heading.
function inHeadingFrame(vector, heading) {
  const [x, y, z] = vector, c = Math.cos(heading), s = Math.sin(heading);
  return [c*x + s*y, -s*x + c*y, z];
}

export class HoverCoordinates {
  constructor(mj, model) {
    this.mj = mj;
    this.model = model;
    this.pose = new mj.DoubleBuffer(model.nq);
    this.delta = new mj.DoubleBuffer(model.nv);
  }
  reset(data, offsets, heading) {
    this.heading = heading;
    this.reference = [0, 0, 1, Math.cos(heading/2), 0, 0, Math.sin(heading/2)];
    this.pose.GetView().set(this.reference);
    this.mj.mj_integratePos(this.model, this.pose, offsets, 1);
    data.qpos.set(this.pose.GetView());
    data.qvel.fill(0);
  }
  poseError(qpos) {
    this.mj.mj_differentiatePos(this.model, this.delta, 1, this.reference, qpos);
    return this.delta.GetView();
  }
  feedbackError(data) {
    const dq = this.poseError(data.qpos);
    return [...inHeadingFrame(dq.subarray(0,3), this.heading), ...dq.subarray(3),
      ...inHeadingFrame(data.qvel.subarray(0,3), this.heading), ...data.qvel.subarray(3)];
  }
  dispose() { this.pose.delete(); this.delta.delete(); }
}
