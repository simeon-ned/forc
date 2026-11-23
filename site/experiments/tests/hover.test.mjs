import test from "node:test";
import assert from "node:assert/strict";
import fs from "node:fs/promises";
import loadMujoco from "@mujoco/mujoco";
import { HoverCoordinates } from "../control/hover.mjs";

test("six-axis hover regulates in the target heading frame, including across the quaternion sign boundary", async () => {
  const root = new URL("../../public/experiments/control/data/", import.meta.url);
  const mj = await loadMujoco();
  mj.FS.writeFile("/hover.xml", await fs.readFile(new URL("quadrotor.xml", root)));
  const model = mj.MjModel.from_xml_path("/hover.xml"), d = new mj.MjData(model);
  const {gain, trim, bounds} = JSON.parse(await fs.readFile(new URL("hover.json", root)));
  const hover = new HoverCoordinates(mj, model);
  try {
    for (const angle of [0, Math.PI/2, Math.PI]) {
      const initial = [0.15, -0.10, 0.12, 0.12, 0.20, -0.15];
      mj.mj_resetData(model, d);
      hover.reset(d, initial, angle);
      const alternate = Array.from(d.qpos, (v,i) => i < 3 ? v : -v);
      for (const pose of [d.qpos, alternate]) {
        assert.ok(hover.poseError(pose).every((v,i) => Math.abs(v-initial[i]) < 1e-10));
      }
      for (let k = 0; k < 600; k++) {
        const err = hover.feedbackError(d);
        d.ctrl.set(gain.map((row,i) => Math.min(bounds[i][1], Math.max(bounds[i][0],
          trim[i] - row.reduce((sum,g,j) => sum + g*err[j], 0)))));
        mj.mj_step(model, d);
      }
      assert.ok(Math.hypot(...hover.feedbackError(d)) < 0.015, "hover heading " + angle);
    }
  } finally {
    hover.dispose(); d.delete(); model.delete();
  }
});
