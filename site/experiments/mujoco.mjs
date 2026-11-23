import createMujoco from '@mujoco/mujoco';
import { gunzipSync } from 'three/addons/libs/fflate.module.js';
import { downloadParts } from './download.mjs';

let runtime;
async function start(report) {
  const compressed = await downloadParts(FORC_ENGINE, 'MuJoCo', report);
  report('Starting MuJoCo…');
  return createMujoco({ wasmBinary: gunzipSync(compressed) });
}

export function getMujoco(report) {
  runtime ??= start(report).catch(error => {
    runtime = undefined;
    throw error;
  });
  return runtime;
}
