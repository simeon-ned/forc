import createMujoco from '@mujoco/mujoco';
import wasm from '@mujoco/mujoco/mujoco.wasm';

let runtime;
export function getMujoco() {
  runtime ??= createMujoco({
    locateFile: path => path.endsWith('.wasm') ? new URL(wasm, import.meta.url).href : path,
  }).catch(error => {
    runtime = undefined;
    throw error;
  });
  return runtime;
}
