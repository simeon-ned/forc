import { test, before, after } from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs/promises';
import { unzipSync } from 'three/addons/libs/fflate.module.js';
import { createHash } from 'node:crypto';
import loadMujoco from '@mujoco/mujoco';
import { Experiment, History, DT, DEFAULTS } from '../go2/engine.mjs';
const manifest = JSON.parse(await fs.readFile(new URL('../go2/model.json', import.meta.url)));
let mj, exp;
before(async () => {
  mj = await loadMujoco();
  mj.FS.mkdirTree('/go2/assets');
  const archive = unzipSync(await fs.readFile(new URL('../go2/unitree_go2.zip', import.meta.url)));
  for (const item of manifest.files) {
    const bytes = archive[item.path];
    assert.equal(bytes.length, item.bytes, item.path);
    assert.equal(createHash('sha256').update(bytes).digest('hex'), item.sha256, item.path);
    mj.FS.writeFile('/go2/' + item.path, bytes);
  }
  exp = new Experiment(mj, mj.MjModel.from_xml_path('/go2/scene.xml'));
});
after(() => exp?.dispose());
function reset(extra = {}) { exp.configure({ ...DEFAULTS, ...extra }); exp.reset(); }

test('real Go2 preserves floating coordinates and named motor addresses', () => {
  assert.deepEqual([exp.model.nq, exp.model.nv, exp.model.nu], [19, 18, 12]);
  assert.equal(exp.joints[0].q, 7); assert.equal(exp.joints[0].v, 6);
  assert.equal(exp.joints[1].name, 'FL_thigh_joint');
  assert.equal(mj.mj_versionString(), '4.0.0');
});
test('zero-input motion advances at exactly 2 ms and develops ground contacts', () => {
  reset(); let contact = false;
  for (let i = 0; i < 500; i++) { const row = exp.step(); assert.equal(row[7], 0); contact ||= row[2] > 0; }
  assert.ok(Math.abs(exp.data.time - 1) < 1e-10); assert.ok(contact);
  assert.ok(exp.data.qpos[2] < 0.27 + DEFAULTS.lift);
});
test('PD maps targets to joint coordinates and clips actual torque', () => {
  reset({ mode: 'pd', kp: 100, kd: 0, joint: 0, offset: 0.3 });
  const row = exp.step();
  assert.ok(Math.abs(row[7] - 30) < 1e-9); // Requested first-joint torque.
  assert.ok(Math.abs(row[8] - exp.joints[0].high) < 1e-9);
  assert.equal(row[5], 0); assert.equal(row[9], 0.3);
});
test('reset clears force history and reproduces a trajectory and force pulse', () => {
  const rollout = () => {
    reset({ mode: 'pd' }); exp.pulse();
    assert.equal(exp.pulse(), false);
    return Array.from({ length: 250 }, () => exp.step());
  };
  const a = rollout(), b = rollout(); assert.deepEqual(a, b);
  assert.equal(a.filter(row => row[4] === 30).length, 50);
  assert.equal(a[50][4], 0); assert.equal(exp.events.length, 1);
  reset(); exp.pulse(-1);
  const pull = Array.from({ length: 51 }, () => exp.step()[4]);
  assert.deepEqual(pull, [...Array(50).fill(-30), 0]);
  assert.deepEqual(exp.events[0].force, [0, -30, 0]);
  reset(); assert.equal(exp.events.length, 0); assert.equal(exp.data.time, 0);
});
test('PD contact simulation stays finite through a 15-second recorded window', () => {
  reset({ mode: 'pd' });
  const begin = performance.now();
  for (let i = 0; i < 7500; i++) exp.step();
  assert.ok(Math.abs(exp.data.time - 15) < 1e-8);
  console.log(`15 simulated seconds: ${((performance.now() - begin) / 1000).toFixed(2)} s in this Node/WASM environment (not a browser benchmark).`);
});
test('history retains bounded chronological samples without aliasing the live state', () => {
  const h = new History(3); for (let i = 0; i < 5; i++) h.push([i]);
  assert.deepEqual(h.values(), [[2], [3], [4]]); h.clear(); assert.equal(h.length, 0);
  assert.equal(DT, 0.002);
});
test('invalid controller configuration is rejected', () => {
  assert.throws(() => exp.configure({ kp: NaN })); assert.throws(() => exp.configure({ joint: 0.5 }));
});
