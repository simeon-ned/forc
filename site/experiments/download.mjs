// Each output bundle lives beside assets/, both at the site root and on Pages.
export function assetUrl(path) {
  return new URL(path, import.meta.url).href;
}

export async function downloadParts(bundle, label, report) {
  const parts = new Array(bundle.files.length);
  const pending = bundle.files.entries();
  let received = 0;
  const cancel = new AbortController();
  async function download() {
    for (const [index, file] of pending) {
      const response = await fetch(assetUrl(file), { signal: cancel.signal });
      if (!response.ok) throw new Error(`${label} download failed (HTTP ${response.status}).`);
      parts[index] = new Uint8Array(await response.arrayBuffer());
      received += parts[index].length;
      report(`Downloading ${label} · ${(received / 1e6).toFixed(1)} of ${(bundle.size / 1e6).toFixed(1)} MB`);
    }
  }
  report(`Downloading ${label} · ${(bundle.size / 1e6).toFixed(1)} MB`);
  try {
    await Promise.all(Array.from({ length: Math.min(6, parts.length) }, download));
  } catch (error) {
    cancel.abort();
    throw error;
  }
  if (received !== bundle.size) throw new Error(`Incomplete ${label} download.`);
  const bytes = new Uint8Array(received);
  let offset = 0;
  for (const part of parts) {
    bytes.set(part, offset);
    offset += part.length;
  }
  return bytes;
}
