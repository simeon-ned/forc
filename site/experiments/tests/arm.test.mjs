import test from "node:test";
import assert from "node:assert/strict";
import fs from "node:fs/promises";
import loadMujoco from "@mujoco/mujoco";
import {ArmControl} from "../control/arm.mjs";

test("P03 live arms reproduce the notebook's reach and posture comparisons", async () => {
  const mj = await loadMujoco();
  const root = new URL("../../public/experiments/control/data/", import.meta.url);
  for (const robot of ["ur5e", "panda"]) {
    const preset = JSON.parse(await fs.readFile(new URL(robot+".json",root)));
    mj.FS.writeFile("/arm.xml",await fs.readFile(new URL(robot+".xml",root)));
    const m = mj.MjModel.from_xml_path("/arm.xml"), d = new mj.MjData(m);
    const control = new ArmControl(mj,m,preset,robot);
    try {
      for (const [method, expected] of (robot === "ur5e"
        ? [["gravity",0.009779],["id",0.00016173]] : [["raw",0.020859],["projected",0.002147]])) {
        mj.mj_resetData(m,d);
        control.reset(d);
        control.method = method;
        let peak = 0;
        for (let k=0; k<2500; k++) {
          mj.mj_forward(m,d);
          control.command(d);
          mj.mj_step(m,d);
          if (robot === "panda") peak = Math.max(peak,Math.hypot(...control.poseError(d).slice(0,3)));
        }
        const measured = robot === "ur5e" ? Math.sqrt(control.sumSquares/control.samples) : peak;
        assert.ok(Math.abs(measured-expected)<0.015*expected, method+" measured "+measured);
      }
    } finally { control.dispose(); d.delete(); m.delete(); }
  }
});
