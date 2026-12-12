// examples/utils/renderProfile.js
//
// Two ways to draw the same scene: "studio" for people and "mujoco" for policies.
//
// WHY TWO
//
// The camera capture (CameraViewer.captureImage: Python's camera_image, the VLA loop)
// was tuned frame by frame against MuJoCo's own renderer on the inference board. The
// board's 8x8 luma signature agrees to 0.3 of 255, and textures alone moved a policy
// from 0/4 to 4/4. Anything that changes those pixels needs measuring on the board
// first. So "mujoco" is exactly what the capture drew before this file existed, and
// the capture always uses it unless a caller asks otherwise.
//
// What the screen showed before was the same pipeline with sRGB output encoding on
// top. MuJoCo's colours and texels are display values, and three.js treated them as
// linear and then encoded them again on the way out, so everything looked washed out.
// "studio" is the screen done properly:
//   - colours and texels decoded from sRGB to linear in the shader, so lighting
//     happens in linear space and the output encoding is right (rsDecode below);
//   - ACES Filmic tone mapping (r150 has no AgX);
//   - image-based lighting from three's RoomEnvironment through PMREM: no download;
//   - MJCF's PBR material values where the model sets them (metallic, roughness)
//     and its emission;
//   - a directional light's shadow frustum fitted to the scene, instead of three's
//     fixed 10 m box, and a shadow bias tuned for that.
//
// HOW THE CAPTURE STAYS UNCHANGED
//
// Everything studio changes is renderer state, a uniform, a light setting or which of
// two textures a material samples. The capture switches to "mujoco" for its one render
// and back, so no material is rebuilt and no texture re-uploaded. In r150, tone mapping and scene.environment apply to
// render targets too, and changing either is a program switch; three caches both
// programs after the first capture, so later switches are lookups. Measured by
// tools/render/parity.mjs: a capture is byte-identical with the screen in either
// profile (see docs/rendering.md).

const SRGB_DECODE_GLSL = `
uniform float rsDecode;
vec3 rsSRGBToLinear( in vec3 c ) {
  return mix( pow( c * 0.9478672986 + vec3( 0.0521327014 ), vec3( 2.4 ) ), c * 0.0773993808, vec3( lessThanEqual( c, vec3( 0.04045 ) ) ) );
}
`;

export const PROFILES = ['studio', 'mujoco'];

/**
 * Double-click selection (DragStateManager) tints a body through its material's
 * emissive colour. Through here, so a profile switch re-applies the tint rather than
 * wiping it, and clearing it restores the profile's own emission (MJCF emission in
 * studio) rather than black. `hex` null clears it.
 */
export function setHighlight(material, hex) {
  if (!material?.emissive) return;
  if (hex == null) {
    delete material.userData.rsHighlight;
    const p = material.userData.rsProfiles?.[material.userData.rsActive];
    if (p) material.emissive.setRGB(p.emissive[0], p.emissive[1], p.emissive[2]);
    else material.emissive.setHex(0x000000);
  } else {
    material.userData.rsHighlight = hex;
    material.emissive.setHex(hex);
  }
}

// Lighting moods for set_lighting(). Studio only: the capture never sees them.
export const LIGHTING = {
  noon: { exposure: 1.0, env: 0.55, key: [1.0, 1.0, 1.0], keyScale: 1.0, background: null },
  morning: { exposure: 0.95, env: 0.45, key: [1.0, 0.86, 0.7], keyScale: 0.85, background: [0.62, 0.55, 0.5] },
  evening: { exposure: 0.85, env: 0.3, key: [1.0, 0.62, 0.4], keyScale: 0.7, background: [0.25, 0.2, 0.28] },
};

/**
 * The per-material values each profile uses. MuJoCo's material arrays mark unset PBR
 * values with -1 (measured: every Menagerie robot sampled reads -1 for both).
 */
export function materialProfiles({ specular, reflectance, shininess, metallic, roughness, emission, rgb, hasMaterial }) {
  // "mujoco": what mujocoUtils has always built, kept bit for bit.
  const mujoco = hasMaterial
    ? { metalness: 0.1, roughness: 1.0 - shininess, emissive: [0, 0, 0], envMapIntensity: 1 }
    : { metalness: 0, roughness: 1, emissive: [0, 0, 0], envMapIntensity: 1 };
  const studio = { ...mujoco };
  if (hasMaterial) {
    studio.metalness = metallic >= 0 ? metallic : 0.1;
    studio.roughness = roughness >= 0 ? roughness : Math.min(1, Math.max(0.05, 1.0 - shininess));
    // MuJoCo's emission is a multiple of the material colour.
    studio.emissive = emission > 0 ? rgb.map((c) => Math.min(1, c * emission)) : [0, 0, 0];
    // Reflectance asks for a mirror-like surface; image lighting is how it shows here.
    studio.envMapIntensity = 0.6 + 0.6 * Math.max(0, reflectance || 0);
  } else {
    studio.envMapIntensity = 0.6;
  }
  return { mujoco, studio };
}

export class RenderProfiles {
  /**
   * @param {object} demo   needs renderer, scene, THREE (passed in: this module stays
   *                        importable in Node, where three.js is stubbed)
   */
  constructor(demo, THREE, { screen = 'studio' } = {}) {
    this.demo = demo;
    this.THREE = THREE;
    this.screen = PROFILES.includes(screen) ? screen : 'studio';
    this.active = null;
    this.decode = { value: 0 };          // one uniform object shared by every patched material
    this.envTexture = null;
    this.lighting = 'noon';
    this._shadowFit = new Map();         // light -> fitted shadow settings
    this._frames = 0;
  }

  /** Builds the image lighting. Needs the renderer; call once after it exists. */
  async init(RoomEnvironment) {
    const { THREE, demo } = this;
    if (RoomEnvironment && demo.renderer) {
      const pmrem = new THREE.PMREMGenerator(demo.renderer);
      this.envTexture = pmrem.fromScene(new RoomEnvironment(), 0.04).texture;
      pmrem.dispose();
    }
    this.apply(this.screen);
  }

  /**
   * Called by mujocoUtils for every material it builds. Patches the shader with the
   * decode step and records both profiles' values.
   */
  adopt(material, info) {
    if (!material || material.userData.rsProfiles) return material;
    material.userData.rsProfiles = materialProfiles(info);
    const decode = this.decode;
    material.onBeforeCompile = (shader) => {
      shader.uniforms.rsDecode = decode;
      shader.fragmentShader = SRGB_DECODE_GLSL + shader.fragmentShader
        .replace('#include <color_fragment>', '#include <color_fragment>\n  if ( rsDecode > 0.5 ) diffuseColor.rgb = rsSRGBToLinear( diffuseColor.rgb );')
        .replace('#include <emissivemap_fragment>', '#include <emissivemap_fragment>\n  if ( rsDecode > 0.5 ) totalEmissiveRadiance = rsSRGBToLinear( totalEmissiveRadiance );');
    };
    material.customProgramCacheKey = () => 'rs-decode-1';
    // Textures: mujocoUtils builds DataTextures, which three samples nearest-texel with
    // no mipmaps. That is what every capture so far was made with, so "mujoco" keeps
    // it. The screen gets a filtered, mipmapped copy of the same texels, as MuJoCo's own
    // renderer draws them: far floors stop shimmering. The copy shares the pixel data
    // and is uploaded only once a studio frame draws it.
    const map = material.map;
    if (map && map.isDataTexture) {
      const THREE = this.THREE;
      const smooth = map.clone();
      smooth.magFilter = THREE.LinearFilter;
      smooth.minFilter = THREE.LinearMipmapLinearFilter;
      smooth.generateMipmaps = true;
      const maxAniso = this.demo.renderer?.capabilities?.getMaxAnisotropy?.() || 1;
      smooth.anisotropy = Math.min(8, maxAniso);
      // MuJoCo's own plane tiling, which the capture does not use yet (mujocoUtils).
      const rep = map.userData?.rsStudioRepeat;
      if (rep) smooth.repeat.set(rep[0], rep[1]);
      smooth.needsUpdate = true;
      material.userData.rsMaps = { mujoco: map, studio: smooth };
    }
    this._applyMaterial(material, this.active || this.screen);
    return material;
  }

  _applyMaterial(material, name) {
    const p = material.userData.rsProfiles?.[name];
    if (!p) return;
    material.metalness = p.metalness;
    material.roughness = p.roughness;
    material.emissive?.setRGB(p.emissive[0], p.emissive[1], p.emissive[2]);
    material.userData.rsActive = name;
    // A double-clicked body stays selected through a profile switch, and every capture
    // makes two. Captures showed the highlight before profiles existed, so they still do.
    if (material.userData.rsHighlight != null) material.emissive?.setHex(material.userData.rsHighlight);
    material.envMapIntensity = p.envMapIntensity * (name === 'studio' ? LIGHTING[this.lighting].env / LIGHTING.noon.env : 1);
    // Swapping one map for another of the same kind is a uniform change, not a recompile.
    const maps = material.userData.rsMaps;
    if (maps) material.map = maps[name] || maps.mujoco;
  }

  // demo.lights is {} until the first scene loads and an array (with holes) after.
  _lights() {
    return Object.values(this.demo.lights || {}).filter((l) => l && l.isLight);
  }

  _materials() {
    const root = this.demo.scene?.getObjectByName?.('MuJoCo Root');
    const out = new Set();
    root?.traverse((o) => { if (o.material?.userData?.rsProfiles) out.add(o.material); });
    return out;
  }

  /** Sets everything for one profile. Cheap: renderer state, uniforms, light settings. */
  apply(name) {
    const { THREE, demo } = this;
    if (!PROFILES.includes(name)) throw new Error(`Unknown render profile "${name}". Use ${PROFILES.join(' or ')}.`);
    const studio = name === 'studio';
    const mood = LIGHTING[this.lighting];
    const r = demo.renderer;
    if (r) {
      r.toneMapping = studio ? THREE.ACESFilmicToneMapping : THREE.NoToneMapping;
      r.toneMappingExposure = studio ? mood.exposure : 1;
    }
    if (demo.scene) {
      demo.scene.environment = studio ? this.envTexture : null;
      if (studio && mood.background && demo.scene.background?.isColor && !this._backgroundOverridden()) {
        demo.scene.background.setRGB(mood.background[0], mood.background[1], mood.background[2]);
        demo.scene.fog?.color?.copy(demo.scene.background);
      } else if (demo.defaultBackground && demo.scene.background?.isColor && !this._backgroundOverridden()) {
        demo.scene.background.copy(demo.defaultBackground);
        demo.scene.fog?.color?.copy(demo.scene.background);
      }
    }
    this.decode.value = studio ? 1 : 0;
    for (const m of this._materials()) this._applyMaterial(m, name);
    for (const light of this._lights()) this._applyLight(light, name);
    this.active = name;
  }

  // The Meta-World path sets MuJoCo's clear colour on purpose (main.js); leave it.
  _backgroundOverridden() {
    const bg = this.demo.scene?.background;
    const d = this.demo.defaultBackground;
    if (!bg?.isColor || !d) return true;
    if (bg.equals(d)) return false;
    return !Object.values(LIGHTING).some((l) => l.background && Math.abs(bg.r - l.background[0]) < 1e-6
      && Math.abs(bg.g - l.background[1]) < 1e-6 && Math.abs(bg.b - l.background[2]) < 1e-6);
  }

  _applyLight(light, name) {
    const ud = light.userData;
    if (!ud.rsMujoco) {
      ud.rsMujoco = {
        color: light.color.clone(), intensity: light.intensity,
        bias: light.shadow?.bias ?? 0, normalBias: light.shadow?.normalBias ?? 0,
        cam: light.shadow ? this._camState(light.shadow.camera) : null,
      };
    }
    const studio = name === 'studio';
    const base = ud.rsMujoco;
    if (studio) {
      const mood = LIGHTING[this.lighting];
      light.color.copy(base.color).multiply(new this.THREE.Color(mood.key[0], mood.key[1], mood.key[2]));
      light.intensity = base.intensity * mood.keyScale;
    } else {
      light.color.copy(base.color);
      light.intensity = base.intensity;
    }
    if (!light.shadow) return;
    const fit = studio ? this._shadowFit.get(light) : null;
    if (fit) {
      light.shadow.bias = fit.bias;
      light.shadow.normalBias = fit.normalBias;
      this._setCam(light.shadow.camera, fit.cam);
    } else {
      light.shadow.bias = base.bias;
      light.shadow.normalBias = base.normalBias;
      if (base.cam) this._setCam(light.shadow.camera, base.cam);
    }
  }

  _camState(cam) {
    return cam.isOrthographicCamera
      ? { left: cam.left, right: cam.right, top: cam.top, bottom: cam.bottom, near: cam.near, far: cam.far }
      : { near: cam.near, far: cam.far };
  }

  _setCam(cam, s) {
    let changed = false;
    for (const k of Object.keys(s)) if (cam[k] !== s[k]) { cam[k] = s[k]; changed = true; }
    if (changed) cam.updateProjectionMatrix();
  }

  /**
   * Fits each shadow-casting light's frustum to the scene's bounds, as the light sees
   * them. three's default is a fixed box (near 1 m, far 10 m, +-5 m), which wastes most
   * of the map on empty space in a 1 m scene and clips a 12 m room.
   */
  fitShadows() {
    const { THREE, demo } = this;
    const root = demo.scene?.getObjectByName?.('MuJoCo Root');
    this._shadowFit.clear();
    if (!root) return;
    const box = new THREE.Box3();
    root.traverse((o) => {
      if (!o.isMesh || !o.visible || !o.geometry) return;
      // An infinite plane is drawn 100 m wide; it receives shadows but must not set
      // the frustum, or the fit is as wasteful as the default.
      const g = o.geometry;
      if (!g.boundingBox) g.computeBoundingBox();
      const size = g.boundingBox.getSize(new THREE.Vector3());
      if (Math.max(size.x, size.y, size.z) > 50) return;
      o.updateWorldMatrix(true, false);
      box.union(g.boundingBox.clone().applyMatrix4(o.matrixWorld));
    });
    if (box.isEmpty()) return;
    box.expandByScalar(0.05);
    const corners = [];
    for (const x of [box.min.x, box.max.x]) for (const y of [box.min.y, box.max.y]) for (const z of [box.min.z, box.max.z]) corners.push(new THREE.Vector3(x, y, z));
    for (const light of this._lights()) {
      if (!light.shadow || !light.castShadow) continue;
      light.updateWorldMatrix(true, false);
      light.target?.updateWorldMatrix?.(true, false);
      light.shadow.updateMatrices(light);
      const view = light.shadow.camera.matrixWorldInverse;
      let x0 = Infinity, x1 = -Infinity, y0 = Infinity, y1 = -Infinity, z0 = Infinity, z1 = -Infinity;
      for (const c of corners) {
        const v = c.clone().applyMatrix4(view);
        x0 = Math.min(x0, v.x); x1 = Math.max(x1, v.x);
        y0 = Math.min(y0, v.y); y1 = Math.max(y1, v.y);
        z0 = Math.min(z0, -v.z); z1 = Math.max(z1, -v.z);
      }
      if (!Number.isFinite(x0) || !Number.isFinite(z1)) continue;
      const near = Math.max(0.01, z0 - 0.5);
      const far = Math.max(near + 0.1, z1 + 0.5);
      const cam = light.shadow.camera.isOrthographicCamera
        ? { left: x0, right: x1, bottom: y0, top: y1, near, far }
        : { near, far };
      const span = Math.max(x1 - x0, y1 - y0, 0.1);
      const texel = span / (light.shadow.mapSize?.x || 1024);
      this._shadowFit.set(light, { cam, bias: -0.0002, normalBias: Math.min(0.05, 1.5 * texel) });
    }
    if (this.active === 'studio') for (const light of this._lights()) this._applyLight(light, 'studio');
  }

  /** Every new scene: adopt nothing new here (mujocoUtils does), but refit and reapply. */
  onSceneLoaded() {
    this.fitShadows();
    this.apply(this.screen);
  }

  /** Called once per rendered frame; refits now and then, for robots that walk off. */
  tick() {
    if (++this._frames % 120 === 0 && this.active === 'studio') this.fitShadows();
  }

  /** Runs fn with a profile active, then puts the screen's back. */
  withProfile(name, fn) {
    const previous = this.active;
    if (previous === name) return fn();
    this.apply(name);
    try { return fn(); } finally { this.apply(previous || this.screen); }
  }

  setLighting(mood) {
    if (!LIGHTING[mood]) throw new Error(`Unknown lighting "${mood}". Use ${Object.keys(LIGHTING).join(', ')}.`);
    this.lighting = mood;
    if (this.active === 'studio') this.apply('studio');
  }

  setScreenProfile(name) {
    if (!PROFILES.includes(name)) throw new Error(`Unknown render profile "${name}". Use ${PROFILES.join(' or ')}.`);
    this.screen = name;
    this.apply(name);
  }
}
