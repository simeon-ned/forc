const path = require('node:path');
const fs = require('node:fs/promises');
const esbuild = require('esbuild');
const { gzipSync } = require('node:zlib');
const { createHash } = require('node:crypto');
const root = path.resolve(__dirname, '..');
// Static parts keep downloads small on slow Pages connections. The digest
// versions the complete sequence so cached parts from different builds cannot mix.
async function emitParts(name, bytes) {
  const digest = createHash('sha256').update(bytes).digest('hex').slice(0, 16);
  const chunkSize = 256 * 1024;
  const files = [];
  for (let offset = 0; offset < bytes.length; offset += chunkSize) {
    const file = `assets/${name}-${digest}-${files.length}.bin`;
    await fs.writeFile(path.join(root, '.lab-build', file), bytes.subarray(offset, offset + chunkSize));
    files.push(file);
  }
  return { files, size: bytes.length };
}

module.exports = function(config) {
  config.addWatchTarget('experiments/');
  config.watchIgnores.add('**/.lab-build/**');
  config.on('eleventy.before', async () => {
    await fs.mkdir(path.join(root, '.lab-build/assets'), { recursive: true });
    const wasm = await fs.readFile(require.resolve('@mujoco/mujoco/mujoco.wasm'));
    const archive = await fs.readFile(path.join(root, 'experiments/go2/unitree_go2.zip'));
    const [engine, go2] = await Promise.all([
      emitParts('mujoco', gzipSync(wasm, { level: 9 })),
      emitParts('unitree_go2', archive),
    ]);
    await esbuild.build({
      define: { FORC_ENGINE: JSON.stringify(engine), FORC_GO2: JSON.stringify(go2) },
      absWorkingDir: root,
      entryPoints: { control: 'experiments/control/control.mjs', main: 'experiments/go2/main.mjs', worker: 'experiments/go2/worker.mjs' },
      outdir: '.lab-build', bundle: true, format: 'esm', splitting: true, platform: 'browser',
      external: ['module'], // Emscripten's Node-only branch; never executed by the browser.
      target: ['es2022'],
      minify: true, sourcemap: true, logLevel: 'warning',
    });
    await fs.copyFile(path.join(root, 'experiments/go2/NOTICE.txt'), path.join(root, '.lab-build/NOTICE.txt'));
    await fs.cp(path.join(root, 'experiments/go2/licenses'), path.join(root, '.lab-build/licenses'), { recursive: true });
  });
  config.addPassthroughCopy({ '.lab-build': 'demos/lab' });
};
