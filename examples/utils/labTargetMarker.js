// examples/utils/labTargetMarker.js
//
// Lightweight, non-colliding 3D target beacon for guided labs.
// Pure coordinate conversion and payload validation stay Three-free so
// ParentBridge.js and Node tests can import them directly.

import { disposeSceneGraph } from './disposeThree.js';

const MIN_RADIUS = 0.005;
const MAX_RADIUS = 0.5;
const DEFAULT_RADIUS = 0.04;

/**
 * Convert a raw MuJoCo [x, y, z] position (Z-up) into Three.js [x, y, z] (Y-up),
 * matching mujocoUtils.getPosition(..., swizzle = true).
 */
export function mujocoToThreePosition(pos) {
  return [pos[0], pos[2], -pos[1]];
}

/**
 * Validate and normalize a SET_LAB_TARGET payload.
 * Returns null to clear the marker, or { pos, radius, reached }.
 * Throws on malformed coordinates so invalid parent payloads fail loudly.
 */
export function normalizeLabTarget(spec) {
  if (!spec || spec.pos === null || spec.pos === undefined) return null;
  if (!Array.isArray(spec.pos) || spec.pos.length !== 3) {
    throw new Error('Lab target pos must be a [x, y, z] array or null.');
  }
  const pos = spec.pos.map(Number);
  if (pos.some((v) => !Number.isFinite(v) || Math.abs(v) > 20)) {
    throw new Error('Lab target pos must contain finite coordinates in metres.');
  }
  let radius = DEFAULT_RADIUS;
  if (spec.radius !== undefined && spec.radius !== null) {
    const r = Number(spec.radius);
    if (!Number.isFinite(r) || r <= 0) {
      throw new Error('Lab target radius must be a positive number.');
    }
    radius = Math.min(MAX_RADIUS, Math.max(MIN_RADIUS, r));
  }
  return {
    pos,
    radius,
    reached: Boolean(spec.reached),
  };
}

/**
 * Replace or clear the 3D lab target beacon on the Three.js scene.
 * Disposes prior geometry/materials via disposeSceneGraph so repeated updates
 * never leak GPU resources.
 */
export function applyLabTargetMarker(THREE, scene, currentGroup, rawSpec) {
  if (currentGroup) {
    disposeSceneGraph(currentGroup);
  }
  const spec = normalizeLabTarget(rawSpec);
  if (!spec || !scene || !THREE) return null;

  const [tx, ty, tz] = mujocoToThreePosition(spec.pos);
  const color = spec.reached ? 0x22c55e : 0x08d8c0;
  const noopRaycast = () => {};

  const group = new THREE.Group();
  group.name = 'RoboSpace Lab Target';
  group.raycast = noopRaycast;

  // Translucent outer tolerance sphere showing the acceptance radius.
  const outerGeo = new THREE.SphereGeometry(spec.radius, 24, 18);
  const outerMat = new THREE.MeshBasicMaterial({
    color,
    transparent: true,
    opacity: spec.reached ? 0.34 : 0.24,
    depthWrite: false,
  });
  const outerMesh = new THREE.Mesh(outerGeo, outerMat);
  outerMesh.position.set(tx, ty, tz);
  outerMesh.raycast = noopRaycast;
  group.add(outerMesh);

  // Solid core dot at the exact goal coordinate.
  const coreRadius = Math.min(0.014, spec.radius * 0.35);
  const coreGeo = new THREE.SphereGeometry(coreRadius, 18, 14);
  const coreMat = new THREE.MeshBasicMaterial({ color });
  const coreMesh = new THREE.Mesh(coreGeo, coreMat);
  coreMesh.position.set(tx, ty, tz);
  coreMesh.raycast = noopRaycast;
  group.add(coreMesh);

  // Thin vertical guide stem down to the floor (y = 0) for clear 3D depth cues.
  if (ty > 0.01) {
    const stemGeo = new THREE.CylinderGeometry(0.0025, 0.0025, ty, 8);
    const stemMat = new THREE.MeshBasicMaterial({
      color,
      transparent: true,
      opacity: 0.45,
      depthWrite: false,
    });
    const stemMesh = new THREE.Mesh(stemGeo, stemMat);
    stemMesh.position.set(tx, ty / 2, tz);
    stemMesh.raycast = noopRaycast;
    group.add(stemMesh);
  }

  scene.add(group);
  return group;
}
