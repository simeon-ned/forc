import { unzipSync } from 'three/addons/libs/fflate.module.js';
import manifest from './model.json';
export { manifest };

export async function loadAssets(mj, url, progress) {
  let cache, stored;
  try {
    cache = await caches.open('forc-go2-archives-v1');
    stored = await cache.match(url);
  } catch { /* Persistent storage is optional. */ }
  const response = stored ?? await fetch(url, { signal: AbortSignal.timeout(90000) });
  if (!response.ok) throw new Error(`Go2 model download failed (HTTP ${response.status}).`);
  const archive = await response.arrayBuffer();
  try {
    const files = unzipSync(new Uint8Array(archive));
    mj.FS.mkdirTree('/go2/assets');
    for (const [i, file] of manifest.files.entries()) {
      const bytes = files[file.path];
      if (bytes?.length !== file.bytes) throw new Error(`Incorrect size for ${file.path}.`);
      const digest = new Uint8Array(await crypto.subtle.digest('SHA-256', bytes));
      const hash = Array.from(digest, n => n.toString(16).padStart(2, '0')).join('');
      if (hash !== file.sha256) throw new Error(`Checksum failed for ${file.path}.`);
      mj.FS.writeFile('/go2/' + file.path, bytes);
      progress(i + 1, manifest.files.length);
    }
  } catch (error) {
    if (stored) await cache.delete(url);
    throw error;
  }
  if (!stored && cache) {
    try { await cache.put(url, new Response(archive)); } catch { /* Storage can be full. */ }
  }
}

// Render MuJoCo's compiled mesh coordinates, not unprocessed OBJ coordinates.
export function describeScene(model) {
  const meshes = {};
  for (let i = 0; i < model.nmesh; i++) {
    const va = model.mesh_vertadr[i], vn = model.mesh_vertnum[i];
    const fa = model.mesh_faceadr[i], fn = model.mesh_facenum[i];
    meshes[i] = { vertices: model.mesh_vert.slice(3 * va, 3 * (va + vn)), faces: model.mesh_face.slice(3 * fa, 3 * (fa + fn)) };
  }
  const geoms = Array.from({ length: model.ngeom }, (_, i) => {
    const material = model.geom_matid[i];
    return { id: i, type: model.geom_type[i], mesh: model.geom_dataid[i], group: model.geom_group[i],
      size: Array.from(model.geom_size.slice(3 * i, 3 * i + 3)),
      rgba: Array.from(material >= 0 ? model.mat_rgba.slice(4 * material, 4 * material + 4) : model.geom_rgba.slice(4 * i, 4 * i + 4)) };
  });
  return { meshes, geoms };
}
