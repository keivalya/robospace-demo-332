// The two render profiles, with the real three.js (r150, installed for tests): which
// texture copy and tiling each profile samples, that a double-click selection survives
// the profile switches every capture makes, and that a reload disposes both copies.
//
//   npm run test:render-profile      (no network, no WebGL)
//
// No WebGL here, so this checks the state each profile leaves on a material, not
// pixels. Pixels are tools/render/parity.mjs, in headless Chrome.

import * as THREE from '../node_modules/three/build/three.module.js';
import { RenderProfiles, setHighlight } from '../examples/utils/renderProfile.js';
import { disposeSceneGraph } from '../examples/utils/disposeThree.js';

let failures = 0;
const ok = (m) => console.log(`  ok    ${m}`);
const bad = (m) => { failures++; console.log(`  FAIL  ${m}`); };
const check = (cond, m) => (cond ? ok(m) : bad(m));

// A scene as mujocoUtils builds it: a 'MuJoCo Root' group holding meshes whose material
// carries a DataTexture. The floor texture's repeat is the capture's (texrepeat 5 on an
// infinite plane), with MuJoCo's own tiling (x50) in rsStudioRepeat.
function build() {
  const scene = new THREE.Scene();
  const root = new THREE.Group();
  root.name = 'MuJoCo Root';
  scene.add(root);
  const tex = new THREE.DataTexture(new Uint8Array(4 * 4 * 4).fill(200), 4, 4, THREE.RGBAFormat, THREE.UnsignedByteType);
  tex.repeat = new THREE.Vector2(5, 5);
  tex.userData.rsStudioRepeat = [250, 250];
  const floorMat = new THREE.MeshPhysicalMaterial({ map: tex });
  const glowMat = new THREE.MeshPhysicalMaterial({ color: 0x804020 });
  const demo = { scene, renderer: null, lights: {} };
  const profiles = new RenderProfiles(demo, THREE, { screen: 'studio' });
  profiles.apply('studio');
  profiles.adopt(floorMat, { specular: 0.5, reflectance: 0, shininess: 0.5, metallic: -1, roughness: -1, emission: 0, rgb: [1, 1, 1], hasMaterial: true });
  // MJCF emission 0.5 on an orange material: studio glows, mujoco does not.
  profiles.adopt(glowMat, { specular: 0.5, reflectance: 0, shininess: 0.5, metallic: -1, roughness: -1, emission: 0.5, rgb: [0.8, 0.4, 0.2], hasMaterial: true });
  const floor = new THREE.Mesh(new THREE.PlaneGeometry(1, 1), floorMat);
  const body = new THREE.Mesh(new THREE.BoxGeometry(1, 1, 1), glowMat);
  root.add(floor, body);
  return { demo, profiles, tex, floorMat, glowMat, root };
}

console.log('textures and tiling per profile');
{
  const { profiles, tex, floorMat } = build();
  const maps = floorMat.userData.rsMaps;
  check(maps && maps.mujoco === tex && maps.studio !== tex, 'two copies: the original for captures, a clone for the screen');
  profiles.apply('mujoco');
  check(floorMat.map === tex && floorMat.map.repeat.x === 5 && floorMat.map.minFilter === THREE.NearestFilter,
    `a capture samples the original: repeat ${floorMat.map.repeat.x}, nearest-texel, as before profiles existed`);
  profiles.apply('studio');
  check(floorMat.map === maps.studio && floorMat.map.repeat.x === 250 && floorMat.map.repeat.y === 250,
    `the screen samples MuJoCo's tiling: repeat ${floorMat.map.repeat.x}`);
  check(floorMat.map.minFilter === THREE.LinearMipmapLinearFilter && floorMat.map.generateMipmaps, 'and filters it with mipmaps');
  check(tex.repeat.x === 5, 'setting the studio repeat did not touch the capture copy');
  // Control: a texture with no rsStudioRepeat (not a plane) tiles the same in both.
  const { profiles: p2, floorMat: m2, tex: t2 } = (() => {
    const s = build();
    return s;
  })();
  const plain = new THREE.DataTexture(new Uint8Array(16).fill(1), 2, 2, THREE.RGBAFormat, THREE.UnsignedByteType);
  plain.repeat.set(3, 3);
  const plainMat = new THREE.MeshPhysicalMaterial({ map: plain });
  p2.adopt(plainMat, { specular: 0.5, reflectance: 0, shininess: 0.5, metallic: -1, roughness: -1, emission: 0, rgb: [1, 1, 1], hasMaterial: true });
  check(plainMat.userData.rsMaps.studio.repeat.x === 3, 'control: a texture without rsStudioRepeat keeps its repeat on screen too');
  void m2; void t2;
}

console.log('selection highlight');
{
  const { profiles, glowMat } = build();
  profiles.apply('studio');
  const studioGlow = glowMat.emissive.getHex();
  check(studioGlow !== 0, `control: studio shows the MJCF emission (${studioGlow.toString(16)})`);
  setHighlight(glowMat, 0x0000ff);
  // camera_image() switches to mujoco for its render and back.
  profiles.apply('mujoco');
  check(glowMat.emissive.getHex() === 0x0000ff, 'a capture still sees the selection, as before profiles existed');
  profiles.apply('studio');
  check(glowMat.emissive.getHex() === 0x0000ff, 'and the screen keeps it after the capture');
  setHighlight(glowMat, null);
  check(glowMat.emissive.getHex() === studioGlow, `deselecting restores the studio emission, not black (${glowMat.emissive.getHex().toString(16)})`);
  profiles.apply('mujoco');
  check(glowMat.emissive.getHex() === 0, 'and mujoco is unlit again');
}

console.log('disposal');
{
  const { profiles, tex, floorMat, root } = build();
  profiles.apply('mujoco');      // the studio copy is now the one not in use
  const studio = floorMat.userData.rsMaps.studio;
  let disposedOriginal = 0, disposedStudio = 0;
  tex.addEventListener('dispose', () => { disposedOriginal++; });
  studio.addEventListener('dispose', () => { disposedStudio++; });
  const counts = disposeSceneGraph(root);
  check(disposedOriginal === 1 && disposedStudio === 1, `a reload disposes both copies once each (${disposedOriginal}, ${disposedStudio})`);
  check(counts.textures === 2, `and counts them: ${counts.textures} textures`);
}

console.log(`\n${failures} failure(s)`);
process.exit(failures ? 1 : 0);
