import * as THREE from 'three';

// Blue adaptation of the flat sky, broad checker tiles and directional sun
// used by the course's native MuJoCo studio.
export function lightStudio(scene, renderer) {
  const sky = 0xb6c9df;
  scene.background = new THREE.Color(sky);
  scene.fog = new THREE.Fog(sky, 5, 15);
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = THREE.PCFSoftShadowMap;
  scene.add(new THREE.HemisphereLight(0xf1f7ff, 0x78899e, 1.8));
  const sun = new THREE.DirectionalLight(0xf6f9ff, 2.1);
  sun.position.set(3.5, -2.5, 5);
  sun.castShadow = true;
  sun.shadow.mapSize.set(1024, 1024);
  Object.assign(sun.shadow.camera, {left:-3, right:3, top:3, bottom:-3});
  sun.shadow.bias = -0.0004;
  scene.add(sun);
  const pixels = new Uint8Array([180,198,217,255, 166,185,206,255, 166,185,206,255, 180,198,217,255]);
  const tiles = new THREE.DataTexture(pixels, 2, 2);
  tiles.colorSpace = THREE.SRGBColorSpace;
  tiles.wrapS = tiles.wrapT = THREE.RepeatWrapping;
  tiles.minFilter = THREE.LinearMipmapLinearFilter;
  tiles.generateMipmaps = true;
  tiles.anisotropy = Math.min(8, renderer.capabilities.getMaxAnisotropy());
  tiles.magFilter = THREE.NearestFilter;
  tiles.repeat.set(32,32);
  tiles.needsUpdate = true;
  const floor = new THREE.Mesh(new THREE.PlaneGeometry(48,48),
    new THREE.MeshStandardMaterial({map:tiles, roughness:1, metalness:0}));
  floor.receiveShadow = true;
  scene.add(floor);
  return () => {
    tiles.dispose(); floor.geometry.dispose(); floor.material.dispose();
    sun.shadow.dispose();
  };
}

