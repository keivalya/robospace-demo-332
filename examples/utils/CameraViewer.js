// examples/utils/CameraViewer.js
//
// Real-time camera viewer for robot cameras and virtual views.
// Renders directly into a Picture-in-Picture (PiP) viewport using
// WebGL scissor/viewport on the main renderer for zero-allocation,
// zero-copy 60 FPS performance. Also provides offscreen render target
// capture for Python scripts and screenshots.

import * as THREE from 'three';
import { readNames, getPosition } from '../mujocoUtils.js';
import { computeVisibleBounds, framingFor } from './cameraFraming.js';

export class CameraViewer {
  constructor(containerEl) {
    this._container = containerEl || (typeof document !== 'undefined' ? (document.getElementById('appbody') || document.body) : null);
    this._visible = false;
    this._minimized = false;
    this._activeCameraIndex = 0;
    this._cameras = [];
    // Visible-geometry bounds of the loaded model, set in onModelChanged. Null until
    // then, and null for a model with nothing drawable; _updateVirtualCamera falls
    // back to fixed placements in that case.
    this._bounds = null;

    this._threeCamera = new THREE.PerspectiveCamera(45, 4 / 3, 0.01, 100);
    this._matrix4 = new THREE.Matrix4();
    this._tempVec2 = new THREE.Vector2();

    this._offscreenTarget = null;
    this._offscreenCanvas = null;

    this._panel = null;
    this._viewportEl = null;
    this._selectEl = null;
    this._statusEl = null;
    this._toggleBtn = null;

    if (this._container && typeof document !== 'undefined') {
      this._createPanel();
      this._setupDragging();
    }
  }

  // ── Public API ──────────────────────────────────────────────

  get visible() {
    return this._visible;
  }

  get cameras() {
    return this._cameras;
  }

  get activeCamera() {
    return this._cameras[this._activeCameraIndex] || null;
  }

  get threeCamera() {
    return this._threeCamera;
  }

  show(cameraNameOrIndex) {
    if (this._cameras.length === 0) return;
    if (cameraNameOrIndex !== undefined && cameraNameOrIndex !== null) {
      this.selectCamera(cameraNameOrIndex);
    }
    this._visible = true;
    this._panel.style.display = 'flex';
    if (this._toggleBtn) this._toggleBtn.classList.add('active');
  }

  hide() {
    this._visible = false;
    this._panel.style.display = 'none';
    if (this._toggleBtn) this._toggleBtn.classList.remove('active');
  }

  toggle() {
    if (this._visible) this.hide();
    else this.show();
  }

  selectCamera(nameOrIndex) {
    if (typeof nameOrIndex === 'string') {
      const idx = this._cameras.findIndex((c) => c.name === nameOrIndex);
      if (idx >= 0) this._activeCameraIndex = idx;
    } else if (typeof nameOrIndex === 'number' && nameOrIndex >= 0 && nameOrIndex < this._cameras.length) {
      this._activeCameraIndex = nameOrIndex;
    }
    if (this._selectEl) {
      this._selectEl.value = String(this._activeCameraIndex);
    }
    this._updateStatus();
  }

  setToggleButton(btn) {
    if (this._toggleBtn && this._toggleBtnHandler) {
      this._toggleBtn.removeEventListener('click', this._toggleBtnHandler);
    }
    this._toggleBtn = btn;
    if (btn) {
      this._toggleBtnHandler = () => this.toggle();
      btn.addEventListener('click', this._toggleBtnHandler);
      this._updateButtonLabel();
      btn.classList.toggle('active', !!this._visible);
    }
  }

  /**
   * Called when a new model is loaded or reloaded.
   * Discovers native cameras or configures virtual fallbacks.
   */
  onModelChanged(model, simulation) {
    this._cameras = [];

    // Measured ONCE here, not per frame, and deliberately so. These bounds decide
    // where the Overhead and Front cameras sit; recomputing them every frame would
    // make both views drift and breathe as the arm extends and retracts, which is
    // worse than a view that is merely imperfect. The pose at load is representative.
    this._bounds = computeVisibleBounds(model, simulation);

    let hasWristCamera = false;
    let hasOverheadCamera = false;
    let hasFrontCamera = false;

    if (model && model.ncam > 0) {
      const names = readNames(model, model.name_camadr, model.ncam, 'camera');
      for (let i = 0; i < model.ncam; i++) {
        const fovy = (model.cam_fovy && model.cam_fovy[i] > 0) ? model.cam_fovy[i] : 45;
        const camName = names[i] || `camera_${i}`;
        const bodyId = model.cam_bodyid ? model.cam_bodyid[i] : -1;
        if (/(wrist|hand|grip|tool|ee)/i.test(camName)) {
          hasWristCamera = true;
        }
        if (/(overhead|top|head|birds_eye)/i.test(camName)) {
          hasOverheadCamera = true;
        }
        if (/(front|workspace)/i.test(camName)) {
          hasFrontCamera = true;
        }
        this._cameras.push({
          id: i,
          name: camName,
          displayName: camName,
          isVirtual: false,
          bodyId,
          fovy,
        });
      }
    }

    // 1. Always ensure an onboard gripper/wrist camera is available.
    if (!hasWristCamera && model) {
      let siteIdx = -1;
      let siteName = '';

      if (model.nsite > 0 && model.name_siteadr) {
        const siteNames = readNames(model, model.name_siteadr, model.nsite, 'site');
        const matchIdx = siteNames.findIndex((n) => /(attach|tool|wrist|grip|ee|tcp|pinch)/i.test(n));
        if (matchIdx >= 0) {
          siteIdx = matchIdx;
          siteName = siteNames[matchIdx];
        } else if (model.nsite === 1 && model.nbody > 1) {
          siteIdx = 0;
          siteName = siteNames[0] || 'attachment_site';
        }
      }

      let bodyIdx = -1;
      let bodyName = '';
      if (model.nbody > 1 && model.name_bodyadr) {
        const bodyNames = readNames(model, model.name_bodyadr, model.nbody, 'body');
        const bodyMatchIdx = bodyNames.findIndex((n) => /(gripper|hand|wrist_3|wrist3|tool|ee|end_effector)/i.test(n));
        if (bodyMatchIdx >= 0) {
          bodyIdx = bodyMatchIdx;
          bodyName = bodyNames[bodyMatchIdx];
        }
      }

      if (siteIdx >= 0) {
        this._cameras.push({
          id: 'gripper_pov',
          name: 'gripper_camera',
          displayName: `Gripper (${siteName})`,
          isVirtual: true,
          virtualType: 'gripper_pov',
          siteId: siteIdx,
          fovy: 75,
        });
      } else if (bodyIdx >= 0) {
        this._cameras.push({
          id: 'gripper_pov',
          name: 'gripper_camera',
          displayName: `Gripper (${bodyName})`,
          isVirtual: true,
          virtualType: 'gripper_pov',
          bodyId: bodyIdx,
          fovy: 75,
        });
      }
    }

    // 2. Ensure Overhead / Top-Down Camera is available for birds-eye robotics perspective
    if (!hasOverheadCamera) {
      this._cameras.push({
        id: 'overhead_camera',
        name: 'overhead_camera',
        displayName: 'Overhead (Top-Down)',
        isVirtual: true,
        virtualType: 'overhead',
        fovy: 60,
      });
    }

    // 3. Ensure Front / Angled Camera is available
    if (!hasFrontCamera) {
      this._cameras.push({
        id: 'front_camera',
        name: 'front_camera',
        displayName: 'Front (Angled)',
        isVirtual: true,
        virtualType: 'front',
        fovy: 55,
      });
    }

    // Default to the gripper camera if available
    this._activeCameraIndex = this.getGripperCameraIndex();
    this._rebuildSelectOptions();
    this._updateButtonLabel();
    this._updateStatus();
  }

  /**
   * Returns the index of the camera representing the gripper/wrist POV.
   * @returns {number}
   */
  getGripperCameraIndex() {
    if (this._cameras.length === 0) return 0;
    const gripIdx = this._cameras.findIndex((c) => c.virtualType === 'gripper_pov' || /(gripper|wrist|hand)/i.test(c.name));
    return gripIdx >= 0 ? gripIdx : 0;
  }

  /**
   * Returns the index of the camera representing the overhead/top-down POV.
   * @returns {number}
   */
  getOverheadCameraIndex() {
    if (this._cameras.length === 0) return 0;
    const idx = this._cameras.findIndex((c) => c.virtualType === 'overhead' || /(overhead|top|head|birds_eye)/i.test(c.name));
    return idx >= 0 ? idx : 0;
  }

  /**
   * Returns the index of the camera representing the front/angled POV.
   * @returns {number}
   */
  getFrontCameraIndex() {
    if (this._cameras.length === 0) return 0;
    const idx = this._cameras.findIndex((c) => c.virtualType === 'front' || /(front|workspace)/i.test(c.name));
    return idx >= 0 ? idx : 0;
  }

  /**
   * Updates camera pose and intrinsics from MuJoCo state.
   */
  updateCamera(simulation, model, cameraIndexOverride) {
    if (!model || !simulation || this._cameras.length === 0) return;

    const idx = cameraIndexOverride !== undefined ? cameraIndexOverride : this._activeCameraIndex;
    const cam = this._cameras[idx] || this._cameras[0];
    if (!cam) return;

    if (!cam.isVirtual && typeof cam.id === 'number' && cam.id < model.ncam) {
      const camId = cam.id;
      // MuJoCo camera position in world coordinates (Z-up, metres)
      const px = simulation.cam_xpos[3 * camId + 0];
      const py = simulation.cam_xpos[3 * camId + 1];
      const pz = simulation.cam_xpos[3 * camId + 2];

      // MuJoCo camera rotation matrix (3x3 row-major)
      const m = simulation.cam_xmat.subarray(9 * camId, 9 * camId + 9);

      // Coordinate change matrix S maps MuJoCo (x, y, z) to Three.js (x, z, -y):
      // S = [ [1,0,0], [0,0,1], [0,-1,0] ]
      // R_three = S * R_mujoco
      //
      // In Three.js, matrix4.set takes row-major elements:
      // Row 0: m[0],  m[1],  m[2],  px
      // Row 1: m[6],  m[7],  m[8],  pz
      // Row 2: -m[3], -m[4], -m[5], -py
      // Row 3: 0,     0,     0,     1
      this._matrix4.set(
        m[0],  m[1],  m[2],  px,
        m[6],  m[7],  m[8],  pz,
       -m[3], -m[4], -m[5], -py,
        0,     0,     0,     1
      );

      this._threeCamera.matrix.copy(this._matrix4);
      this._threeCamera.matrixWorld.copy(this._matrix4);
      this._threeCamera.matrixAutoUpdate = false;
      this._threeCamera.fov = cam.fovy || 45;
    } else if (cam.isVirtual) {
      this._updateVirtualCamera(cam, simulation, model);
    }
  }

  /**
   * Main render loop hook: renders the PiP into the canvas using scissor test.
   */
  render(renderer, scene, simulation, model) {
    if (!this._visible || this._minimized || !renderer || !scene || !model || !simulation) return;
    if (this._cameras.length === 0) return;

    const canvas = renderer.domElement;
    const canvasRect = canvas.getBoundingClientRect();
    const vpRect = this._viewportEl.getBoundingClientRect();

    // In Three.js, setScissor and setViewport accept logical CSS units.
    // Three.js internally multiplies them by _pixelRatio:
    //   _currentViewport.copy(_viewport).multiplyScalar(_pixelRatio).floor()
    // Do NOT multiply by pixelRatio here, or coordinates will be scaled by pixelRatio^2!
    const x = Math.round(vpRect.left - canvasRect.left);
    const y = Math.round(canvasRect.bottom - vpRect.bottom);
    const width = Math.round(vpRect.width);
    const height = Math.round(vpRect.height);

    if (width <= 2 || height <= 2) return;

    this._threeCamera.aspect = width / height;
    this._threeCamera.updateProjectionMatrix();

    this.updateCamera(simulation, model);

    // Save renderer's original CSS size for restoring the primary viewport
    renderer.getSize(this._tempVec2);
    const fullW = this._tempVec2.x;
    const fullH = this._tempVec2.y;

    // Temporarily suppress scene reflectors to avoid reflection pass overhead
    // and prevent Reflector from altering render targets or viewport state.
    //
    // Inert as of the plane fix: mujocoUtils.js no longer builds ground planes
    // as Reflectors, precisely because this loop hid them from every captured
    // frame -- the viewport showed a floor and the policy did not. Kept as
    // insurance for any scene that introduces one by another route; if nothing
    // ever does, these two traversals can go.
    const hiddenReflectors = [];
    scene.traverse((obj) => {
      if (obj.isReflector && obj.visible) {
        hiddenReflectors.push(obj);
        obj.visible = false;
      }
    });

    // Scissor & Viewport render
    renderer.setScissorTest(true);
    renderer.setScissor(x, y, width, height);
    renderer.setViewport(x, y, width, height);

    renderer.clear(true, true, true);
    renderer.render(scene, this._threeCamera);

    // Restore reflector visibility
    for (let i = 0; i < hiddenReflectors.length; i++) {
      hiddenReflectors[i].visible = true;
    }

    // Restore primary viewport, scissor, and scissor test
    renderer.setScissorTest(false);
    renderer.setViewport(0, 0, fullW, fullH);
    renderer.setScissor(0, 0, fullW, fullH);
  }

  /**
   * Adds MuJoCo's headlight to the scene for one capture, returning what to
   * undo. Null when the model has no active headlight, which _removeHeadlight
   * treats as a no-op.
   *
   * Must be called AFTER updateCamera(): a headlight is defined by the pose of
   * the camera doing the rendering, here _threeCamera, not the viewport camera.
   */
  _applyHeadlight(scene, model) {
    let hl = null;
    // model.vis is an embind handle, and reading it throws rather than returning
    // undefined on a build that does not expose it.
    try { hl = model && model.vis ? model.vis.headlight : null; } catch { hl = null; }
    if (!hl || !hl.active) return null;

    const undo = { lights: [], ambients: [] };

    // MuJoCo's headlight ambient REPLACES this app's rather than adding to it:
    // both are a flat lift on every surface, so leaving ours in place would
    // count the term twice and overshoot the board.
    scene.traverse((obj) => {
      if (obj.isAmbientLight) {
        undo.ambients.push([obj, obj.intensity]);
        obj.intensity = 0;
      }
    });

    const ambient = new THREE.AmbientLight(0xffffff, 1);
    ambient.color.setRGB(hl.ambient[0], hl.ambient[1], hl.ambient[2]);
    scene.add(ambient);
    undo.lights.push(ambient);

    const dir = new THREE.DirectionalLight(0xffffff, 1);
    dir.color.setRGB(hl.diffuse[0], hl.diffuse[1], hl.diffuse[2]);
    // A DirectionalLight shines from its position toward its target, so placing
    // it at the camera and aiming it down the camera's view axis is exactly what
    // "headlight" means. Shadows stay off: MuJoCo's headlight casts none, and
    // enabling them would add a shadow-map pass to every capture.
    dir.castShadow = false;
    this._threeCamera.updateMatrixWorld();
    dir.position.setFromMatrixPosition(this._threeCamera.matrixWorld);
    dir.target.position.copy(dir.position).add(
      new THREE.Vector3(0, 0, -1).applyQuaternion(this._threeCamera.quaternion));
    scene.add(dir);
    scene.add(dir.target);
    undo.lights.push(dir, dir.target);

    return undo;
  }

  /** Undoes _applyHeadlight, leaving the scene as the viewport expects it. */
  _removeHeadlight(scene, undo) {
    if (!undo) return;
    for (let i = 0; i < undo.lights.length; i++) scene.remove(undo.lights[i]);
    for (let i = 0; i < undo.ambients.length; i++) {
      undo.ambients[i][0].intensity = undo.ambients[i][1];
    }
  }

  /**
   * The studio capture's target. r150 writes every render target linear (its output
   * encoding applies to the canvas only), so a studio frame is tone-mapped linear light
   * and is encoded to sRGB on readback. Float where the device can render to it, so the
   * dark tones keep their precision through that encoding; 8-bit otherwise.
   */
  _studioTarget(renderer, width, height) {
    const floatOk = !!(renderer.capabilities && renderer.capabilities.isWebGL2
      && renderer.extensions && renderer.extensions.has('EXT_color_buffer_float'));
    const type = floatOk ? THREE.FloatType : THREE.UnsignedByteType;
    const t = this._studioOffscreen;
    if (!t || t.width !== width || t.height !== height || t.texture.type !== type) {
      if (t) t.dispose();
      this._studioOffscreen = new THREE.WebGLRenderTarget(width, height, {
        minFilter: THREE.NearestFilter, magFilter: THREE.NearestFilter, format: THREE.RGBAFormat, type,
      });
    }
    return this._studioOffscreen;
  }

  /** Reads a studio frame and encodes linear to sRGB bytes. */
  _readStudio(renderer, target, width, height) {
    const n = width * height * 4;
    const src = target.texture.type === THREE.FloatType ? new Float32Array(n) : new Uint8Array(n);
    renderer.readRenderTargetPixels(target, 0, 0, width, height, src);
    const scale = src instanceof Float32Array ? 1 : 1 / 255;
    const out = new Uint8Array(n);
    for (let i = 0; i < n; i++) {
      let v = src[i] * scale;
      v = v <= 0 ? 0 : v >= 1 ? 1 : v;
      if ((i & 3) !== 3) v = v <= 0.0031308 ? v * 12.92 : 1.055 * Math.pow(v, 1 / 2.4) - 0.055;
      out[i] = Math.round(v * 255);
    }
    return out;
  }

  /**
   * Captures an image from a camera into a buffer or data URL.
   * Reuses offscreen render target to avoid GPU memory leaks.
   */
  captureImage(renderer, scene, simulation, model, cameraId, width = 320, height = 240, format = 'numpy', profile = 'mujoco') {
    if (!renderer || !scene || !model || !simulation) return null;

    let camIdx = this.getGripperCameraIndex();
    if (typeof cameraId === 'string') {
      const idx = this._cameras.findIndex((c) => c.name === cameraId);
      if (idx >= 0) camIdx = idx;
    } else if (typeof cameraId === 'number' && cameraId >= 0 && cameraId < this._cameras.length) {
      camIdx = cameraId;
    }

    // Lazy init or resize offscreen target
    if (!this._offscreenTarget || this._offscreenTarget.width !== width || this._offscreenTarget.height !== height) {
      if (this._offscreenTarget) this._offscreenTarget.dispose();
      this._offscreenTarget = new THREE.WebGLRenderTarget(width, height, {
        minFilter: THREE.LinearFilter,
        magFilter: THREE.LinearFilter,
        format: THREE.RGBAFormat,
      });
    }
    const studio = profile === 'studio';
    const target = studio ? this._studioTarget(renderer, width, height) : this._offscreenTarget;

    const prevTarget = renderer.getRenderTarget();
    renderer.setRenderTarget(target);
    renderer.setScissorTest(false);

    // 1. Update camera pose and intrinsics first
    this.updateCamera(simulation, model, camIdx);

    // 2. Update aspect ratio and projection matrix with the updated fov
    const oldAspect = this._threeCamera.aspect;
    this._threeCamera.aspect = width / height;
    this._threeCamera.updateProjectionMatrix();

    // 3. Cleanly clear the offscreen render target
    renderer.clear(true, true, true);

    // Temporarily suppress scene reflectors during capture pass
    const hiddenReflectors = [];
    scene.traverse((obj) => {
      if (obj.isReflector && obj.visible) {
        hiddenReflectors.push(obj);
        obj.visible = false;
      }
    });

    // MuJoCo lights every render with a camera-attached headlight ON TOP of the
    // scene's own lights (mjVisual.headlight). three.js has no equivalent, so a
    // capture here was lit only by the MJCF's lights plus this app's
    // AmbientLight(0.1) -- far darker than the frames the policy was trained on,
    // and the observation is the thing that has to match.
    //
    // Measured against the board's own corner4 render of the Meta-World drawer
    // scene, as mean |diff| on an 8x8 luma grid out of 255:
    //
    //   no headlight at all .................... 42.2   (worst 107.8)
    //   this app today, ambient 0.1 only ....... 35.3   (worst  89.6)
    //   headlight ambient term alone ........... 14.5
    //   headlight diffuse term alone ........... 27.7
    //   ambient + diffuse together .............. 0.3   (worst   6.1)
    //
    // Both terms are needed, and specular is worth only the remaining 0.3, so it
    // is skipped -- matching a highlight would also need the material models to
    // agree, which MeshPhysicalMaterial and MuJoCo's shading do not.
    //
    // Rendered in the "mujoco" profile unless the caller asks for "studio": the screen's
    // tone mapping, image lighting and colour decoding are for people, and the frames a
    // policy is shown must stay what the board measured (utils/renderProfile.js).
    const draw = () => {
      const headlight = profile === 'mujoco' ? this._applyHeadlight(scene, model) : null;
      // A colour background is a clear colour: never tone mapped or encoded. The studio
      // capture is encoded to sRGB after readback, so it is cleared with the colour
      // decoded first, and comes out the colour the screen shows.
      const bg = studio && scene.background && scene.background.isColor ? scene.background : null;
      const bgWas = bg ? bg.clone() : null;
      if (bg) bg.convertSRGBToLinear();
      try {
        renderer.render(scene, this._threeCamera);
      } finally {
        if (bg) bg.copy(bgWas);
        this._removeHeadlight(scene, headlight);
      }
    };
    if (this.renderProfiles) this.renderProfiles.withProfile(profile, draw);
    else draw();

    for (let i = 0; i < hiddenReflectors.length; i++) {
      hiddenReflectors[i].visible = true;
    }

    let rawPixels;
    if (studio) {
      rawPixels = this._readStudio(renderer, target, width, height);
    } else {
      rawPixels = new Uint8Array(width * height * 4);
      renderer.readRenderTargetPixels(this._offscreenTarget, 0, 0, width, height, rawPixels);
    }

    renderer.setRenderTarget(prevTarget);
    this._threeCamera.aspect = oldAspect;
    this._threeCamera.updateProjectionMatrix();

    if (format === 'base64' || format === 'data_url' || format === 'jpeg') {
      if (!this._offscreenCanvas) {
        this._offscreenCanvas = document.createElement('canvas');
      }
      this._offscreenCanvas.width = width;
      this._offscreenCanvas.height = height;
      const ctx = this._offscreenCanvas.getContext('2d');
      const imgData = ctx.createImageData(width, height);

      // WebGL framebuffer is bottom-to-top, flip vertically for standard images
      for (let row = 0; row < height; row++) {
        const srcRow = height - 1 - row;
        for (let col = 0; col < width; col++) {
          const srcIdx = (srcRow * width + col) * 4;
          const dstIdx = (row * width + col) * 4;
          imgData.data[dstIdx + 0] = rawPixels[srcIdx + 0];
          imgData.data[dstIdx + 1] = rawPixels[srcIdx + 1];
          imgData.data[dstIdx + 2] = rawPixels[srcIdx + 2];
          imgData.data[dstIdx + 3] = rawPixels[srcIdx + 3];
        }
      }
      ctx.putImageData(imgData, 0, 0);
      // JPEG for anything crossing a network. A 256x256 PNG of a rendered scene
      // runs 3-5x larger than JPEG q85 at no visible quality cost, and the VLA
      // server decodes either. PNG stays the default so existing callers
      // (thumbnails and inference frames) are unaffected.
      if (format === 'jpeg') {
        return this._offscreenCanvas.toDataURL('image/jpeg', 0.85);
      }
      return this._offscreenCanvas.toDataURL('image/png');
    }

    // Format: 'numpy' (RGB uint8 array with vertical flip, shape: height x width x 3)
    const rgb = new Uint8Array(width * height * 3);
    for (let row = 0; row < height; row++) {
      const srcRow = height - 1 - row;
      for (let col = 0; col < width; col++) {
        const srcIdx = (srcRow * width + col) * 4;
        const dstIdx = (row * width + col) * 3;
        rgb[dstIdx + 0] = rawPixels[srcIdx + 0];
        rgb[dstIdx + 1] = rawPixels[srcIdx + 1];
        rgb[dstIdx + 2] = rawPixels[srcIdx + 2];
      }
    }
    return {
      width,
      height,
      channels: 3,
      data: rgb,
    };
  }

  dispose() {
    if (this._offscreenTarget) {
      this._offscreenTarget.dispose();
      this._offscreenTarget = null;
    }
    if (this._studioOffscreen) {
      this._studioOffscreen.dispose();
      this._studioOffscreen = null;
    }
    if (this._panel && this._panel.parentElement) {
      this._panel.parentElement.removeChild(this._panel);
    }
  }

  // ── Internal Helpers ────────────────────────────────────────

  _updateVirtualCamera(cam, simulation, model) {
    this._threeCamera.fov = cam.fovy || 75;
    // lookAt() takes the camera's position from matrixWorld, which it refreshes only
    // while matrixAutoUpdate is on. Every branch below turns it off at the end, so
    // without this each capture was aimed from the previous capture's position: the
    // front and gripper views, which the Panda policy loop alternates, were each aimed
    // from the other camera (docs/rendering.md, "Synthetic cameras are aimed from the
    // previous capture"). Changes policy images: measure on the board before merging.
    this._threeCamera.matrixAutoUpdate = true;

    // The two synthetic views. Both were hardcoded to the Franka workbench --
    // overhead 1.25 m above (0.45, 0), front at (0.95, 0.65, 0) -- with no reference
    // to the model, so for most of the ~70 Menagerie robots they pointed at empty
    // space. They are now derived from the model's own visible bounds; the literals
    // below survive only as the fallback for a model that exposes nothing drawable.
    if (cam.virtualType === 'overhead' || cam.virtualType === 'front') {
      const isOverhead = cam.virtualType === 'overhead';
      const fovy = cam.fovy || (isOverhead ? 60 : 55);
      const frame = framingFor(cam.virtualType, this._bounds, fovy);

      // MuJoCo is Z-up, three.js is Y-up: X_three = X_mu, Y_three = Z_mu, Z_three = -Y_mu.
      const toThree = (v) => new THREE.Vector3(v[0], v[2], -v[1]);

      if (frame) {
        this._threeCamera.position.copy(toThree(frame.position));
        // Overhead looks straight down, where the default up vector is degenerate:
        // pick +X so the view is stable and reads as "along the workspace".
        this._threeCamera.up.set(isOverhead ? 1 : 0, isOverhead ? 0 : 1, 0);
        this._threeCamera.lookAt(toThree(frame.target));
      } else if (isOverhead) {
        this._threeCamera.position.set(0.45, 1.25, 0);
        this._threeCamera.up.set(1, 0, 0);
        this._threeCamera.lookAt(new THREE.Vector3(0.45, 0, 0));
      } else {
        this._threeCamera.position.set(0.95, 0.65, 0.0);
        this._threeCamera.up.set(0, 1, 0);
        this._threeCamera.lookAt(new THREE.Vector3(0.45, 0.08, 0.0));
      }

      this._threeCamera.updateMatrix();
      this._threeCamera.updateMatrixWorld(true);
      this._threeCamera.matrixAutoUpdate = false;
      this._threeCamera.fov = fovy;
      return;
    }

    let baseX = 0, baseY = 0, baseZ = 0;
    let m = null;

    if (cam.siteId !== undefined && simulation.site_xpos && simulation.site_xmat) {
      const siteId = cam.siteId;
      baseX = simulation.site_xpos[3 * siteId + 0];
      baseY = simulation.site_xpos[3 * siteId + 1];
      baseZ = simulation.site_xpos[3 * siteId + 2];
      m = simulation.site_xmat.subarray(9 * siteId, 9 * siteId + 9);
    } else if (cam.bodyId !== undefined && simulation.xpos && simulation.xmat) {
      const bodyId = cam.bodyId;
      baseX = simulation.xpos[3 * bodyId + 0];
      baseY = simulation.xpos[3 * bodyId + 1];
      baseZ = simulation.xpos[3 * bodyId + 2];
      m = simulation.xmat.subarray(9 * bodyId, 9 * bodyId + 9);
    }

    if (m) {
      // In MuJoCo, orientation matrix m is 3x3 row-major:
      // Column 0 = local X: [m[0], m[3], m[6]]
      // Column 1 = local Y: [m[1], m[4], m[7]]
      // Column 2 = local Z (tool approach axis): [m[2], m[5], m[8]]

      // Position wrist-mounted camera: mounted on wrist/hand, looking down towards fingers
      const cZ = 0.04;
      const cY = -0.045;
      const px = baseX + m[2] * cZ + m[1] * cY;
      const py = baseY + m[5] * cZ + m[4] * cY;
      const pz = baseZ + m[8] * cZ + m[7] * cY;

      // Target lookAt point: centered between the fingertips / grasp point
      const tZ = 0.14;
      const tx = baseX + m[2] * tZ;
      const ty = baseY + m[5] * tZ;
      const tz = baseZ + m[8] * tZ;

      // Camera up vector in MuJoCo aligned with -local Y
      const ux = -m[1];
      const uy = -m[4];
      const uz = -m[7];

      // Swizzle MuJoCo (x, y, z) to Three.js (x, z, -y)
      this._threeCamera.position.set(px, pz, -py);
      this._threeCamera.up.set(ux, uz, -uy);
      this._threeCamera.lookAt(new THREE.Vector3(tx, tz, -ty));
      this._threeCamera.updateMatrix();
      this._threeCamera.updateMatrixWorld(true);
      this._threeCamera.matrixAutoUpdate = false;
      this._threeCamera.fov = cam.fovy || 75;
    }
  }

  _createPanel() {
    const panel = document.createElement('div');
    panel.id = 'camera-pip-panel';
    panel.className = 'camera-pip-panel';
    panel.style.display = 'none';

    panel.innerHTML = `
      <div id="camera-pip-header" class="camera-pip-header">
        <div class="camera-pip-title-group">
          <span class="camera-pip-icon">📷</span>
          <select id="camera-pip-select" class="camera-pip-select" title="Select camera"></select>
        </div>
        <div class="camera-pip-actions">
          <button id="camera-pip-min" class="camera-pip-btn" title="Minimize">_</button>
          <button id="camera-pip-close" class="camera-pip-btn" title="Close">✕</button>
        </div>
      </div>
      <div id="camera-pip-body" class="camera-pip-body">
        <div id="camera-pip-viewport" class="camera-pip-viewport">
          <div class="camera-pip-crosshair"></div>
        </div>
        <div id="camera-pip-footer" class="camera-pip-footer">
          <span id="camera-pip-status" class="camera-pip-status">Initializing…</span>
        </div>
      </div>
    `;

    this._container.appendChild(panel);
    this._panel = panel;
    this._viewportEl = panel.querySelector('#camera-pip-viewport');
    this._selectEl = panel.querySelector('#camera-pip-select');
    this._statusEl = panel.querySelector('#camera-pip-status');

    panel.querySelector('#camera-pip-close').addEventListener('click', () => this.hide());
    panel.querySelector('#camera-pip-min').addEventListener('click', () => this._toggleMinimize());

    this._selectEl.addEventListener('change', (e) => {
      this.selectCamera(Number(e.target.value));
    });
  }

  _toggleMinimize() {
    this._minimized = !this._minimized;
    const body = this._panel.querySelector('#camera-pip-body');
    if (body) body.style.display = this._minimized ? 'none' : 'flex';
    const minBtn = this._panel.querySelector('#camera-pip-min');
    if (minBtn) minBtn.textContent = this._minimized ? '▢' : '_';
  }

  _rebuildSelectOptions() {
    if (!this._selectEl) return;
    this._selectEl.innerHTML = '';
    this._cameras.forEach((cam, i) => {
      const opt = document.createElement('option');
      opt.value = String(i);
      opt.textContent = `${cam.displayName || cam.name} (${Math.round(cam.fovy)}°)`;
      this._selectEl.appendChild(opt);
    });
    this._selectEl.value = String(this._activeCameraIndex);
  }

  _updateButtonLabel() {
    if (!this._toggleBtn) return;
    if (this._cameras.length === 0) {
      this._toggleBtn.style.display = 'none';
      if (this._visible) this.hide();
      return;
    }
    this._toggleBtn.style.display = '';
    const nativeCount = this._cameras.filter((c) => !c.isVirtual).length;
    if (nativeCount > 0) {
      this._toggleBtn.textContent = nativeCount > 1 ? `📷 Camera (${nativeCount})` : '📷 Camera';
    } else {
      this._toggleBtn.textContent = '📷 Camera (POV)';
    }
  }

  _updateStatus() {
    if (!this._statusEl) return;
    const cam = this.activeCamera;
    if (cam) {
      this._statusEl.textContent = `${cam.name} • ${Math.round(cam.fovy)}° FOV`;
    } else {
      this._statusEl.textContent = 'No cameras';
    }
  }

  _setupDragging() {
    const header = this._panel.querySelector('#camera-pip-header');
    if (!header) return;

    let isDragging = false;
    let startX = 0;
    let startY = 0;
    let initLeft = 0;
    let initTop = 0;

    header.addEventListener('pointerdown', (e) => {
      if (e.target.tagName === 'SELECT' || e.target.tagName === 'BUTTON') return;
      isDragging = true;
      header.setPointerCapture(e.pointerId);

      startX = e.clientX;
      startY = e.clientY;

      const rect = this._panel.getBoundingClientRect();
      const parentRect = this._container.getBoundingClientRect();

      initLeft = rect.left - parentRect.left;
      initTop = rect.top - parentRect.top;

      // Switch from right-anchored to left/top anchored
      this._panel.style.right = 'auto';
      this._panel.style.left = `${initLeft}px`;
      this._panel.style.top = `${initTop}px`;

      e.preventDefault();
    });

    header.addEventListener('pointermove', (e) => {
      if (!isDragging) return;
      const dx = e.clientX - startX;
      const dy = e.clientY - startY;

      const parentRect = this._container.getBoundingClientRect();
      const panelRect = this._panel.getBoundingClientRect();

      const maxLeft = parentRect.width - panelRect.width - 4;
      const maxTop = parentRect.height - panelRect.height - 4;

      const nextLeft = Math.max(4, Math.min(maxLeft, initLeft + dx));
      const nextTop = Math.max(4, Math.min(maxTop, initTop + dy));

      this._panel.style.left = `${nextLeft}px`;
      this._panel.style.top = `${nextTop}px`;
    });

    const endDrag = (e) => {
      if (!isDragging) return;
      isDragging = false;
      try {
        header.releasePointerCapture(e.pointerId);
      } catch (_) {}
    };

    header.addEventListener('pointerup', endDrag);
    header.addEventListener('pointercancel', endDrag);
  }
}
