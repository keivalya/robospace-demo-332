// examples/utils/labTargetMarker.js
//
// Lightweight, non-colliding 3D target beacon(s) for guided labs.
// Supports a single target sphere, an optional orientation arrow (axisDir),
// or an ordered sequence of waypoints connected by guide segments.
// Pure coordinate conversion and payload validation stay Three-free so
// ParentBridge.js and Node tests can import them directly.

import { disposeSceneGraph } from './disposeThree.js';

const MIN_RADIUS = 0.005;
const MAX_RADIUS = 0.5;
const DEFAULT_RADIUS = 0.04;
const MAX_WAYPOINTS = 12;

/**
 * Convert a raw MuJoCo [x, y, z] position or direction vector (Z-up) into
 * Three.js [x, y, z] (Y-up), matching mujocoUtils.getPosition(..., swizzle = true).
 */
export function mujocoToThreePosition(pos) {
  return [pos[0], pos[2], -pos[1]];
}

function normalizePos(raw, label) {
  if (!Array.isArray(raw) || raw.length !== 3) {
    throw new Error(`${label} must be a [x, y, z] array.`);
  }
  const pos = raw.map(Number);
  if (pos.some((v) => !Number.isFinite(v) || Math.abs(v) > 20)) {
    throw new Error(`${label} must contain finite coordinates in metres.`);
  }
  return pos;
}

function normalizeRadius(raw, fallback = DEFAULT_RADIUS) {
  if (raw === undefined || raw === null) return fallback;
  const r = Number(raw);
  if (!Number.isFinite(r) || r <= 0) {
    throw new Error('Lab target radius must be a positive number.');
  }
  return Math.min(MAX_RADIUS, Math.max(MIN_RADIUS, r));
}

function normalizeAxisDir(raw) {
  if (raw === undefined || raw === null) return null;
  if (!Array.isArray(raw) || raw.length !== 3) {
    throw new Error('Lab target axisDir must be a [dx, dy, dz] array.');
  }
  const v = raw.map(Number);
  if (v.some((n) => !Number.isFinite(n))) {
    throw new Error('Lab target axisDir must contain finite components.');
  }
  const len = Math.hypot(v[0], v[1], v[2]);
  if (!(len > 1e-6)) {
    throw new Error('Lab target axisDir must be non-zero.');
  }
  return [v[0] / len, v[1] / len, v[2] / len];
}

/**
 * Validate and normalize a SET_LAB_TARGET payload.
 * Returns null to clear the marker, or one of:
 *   - { pos, radius, reached, axisDir? }
 *   - { waypoints: [{ pos, radius, reached }], reached }
 * Throws on malformed coordinates so invalid parent payloads fail loudly.
 */
export function normalizeLabTarget(spec) {
  if (!spec) return null;

  if (Array.isArray(spec.waypoints)) {
    if (spec.waypoints.length === 0) return null;
    if (spec.waypoints.length > MAX_WAYPOINTS) {
      throw new Error(`Lab target accepts at most ${MAX_WAYPOINTS} waypoints.`);
    }
    const defaultRadius = normalizeRadius(spec.radius, DEFAULT_RADIUS);
    const waypoints = spec.waypoints.map((wp, idx) => {
      if (!wp || typeof wp !== 'object') {
        throw new Error(`Waypoint ${idx} must be an object with pos.`);
      }
      return {
        pos: normalizePos(wp.pos, `Waypoint ${idx} pos`),
        radius: normalizeRadius(wp.radius, defaultRadius),
        reached: Boolean(wp.reached),
      };
    });
    return {
      waypoints,
      reached: Boolean(spec.reached),
    };
  }

  if (spec.pos === null || spec.pos === undefined) return null;
  const pos = normalizePos(spec.pos, 'Lab target pos');
  const radius = normalizeRadius(spec.radius, DEFAULT_RADIUS);
  const axisDir = normalizeAxisDir(spec.axisDir);
  const out = {
    pos,
    radius,
    reached: Boolean(spec.reached),
  };
  if (axisDir) out.axisDir = axisDir;
  return out;
}

function addBeaconMeshes(THREE, group, { pos, radius, reached, axisDir }, noopRaycast) {
  const [tx, ty, tz] = mujocoToThreePosition(pos);
  const color = reached ? 0x22c55e : 0x08d8c0;

  // Translucent outer tolerance sphere showing the acceptance radius.
  const outerGeo = new THREE.SphereGeometry(radius, 24, 18);
  const outerMat = new THREE.MeshBasicMaterial({
    color,
    transparent: true,
    opacity: reached ? 0.34 : 0.24,
    depthWrite: false,
  });
  const outerMesh = new THREE.Mesh(outerGeo, outerMat);
  outerMesh.position.set(tx, ty, tz);
  outerMesh.raycast = noopRaycast;
  group.add(outerMesh);

  // Solid core dot at the exact goal coordinate.
  const coreRadius = Math.min(0.014, radius * 0.35);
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
      opacity: 0.42,
      depthWrite: false,
    });
    const stemMesh = new THREE.Mesh(stemGeo, stemMat);
    stemMesh.position.set(tx, ty / 2, tz);
    stemMesh.raycast = noopRaycast;
    group.add(stemMesh);
  }

  // Optional 3D orientation direction shaft + tip cone showing desired tool +Z axis.
  if (axisDir) {
    const [dx, dy, dz] = mujocoToThreePosition(axisDir);
    const dir = new THREE.Vector3(dx, dy, dz).normalize();
    const shaftLen = Math.max(0.09, radius * 2.4);
    const tipLen = 0.028;
    const up = new THREE.Vector3(0, 1, 0);
    const quat = new THREE.Quaternion().setFromUnitVectors(up, dir);

    const shaftGeo = new THREE.CylinderGeometry(0.004, 0.004, shaftLen, 10);
    const shaftMat = new THREE.MeshBasicMaterial({ color });
    const shaft = new THREE.Mesh(shaftGeo, shaftMat);
    shaft.position.set(
      tx + dir.x * (shaftLen / 2),
      ty + dir.y * (shaftLen / 2),
      tz + dir.z * (shaftLen / 2),
    );
    shaft.quaternion.copy(quat);
    shaft.raycast = noopRaycast;
    group.add(shaft);

    const coneGeo = new THREE.ConeGeometry(0.012, tipLen, 12);
    const coneMat = new THREE.MeshBasicMaterial({ color });
    const cone = new THREE.Mesh(coneGeo, coneMat);
    cone.position.set(
      tx + dir.x * (shaftLen + tipLen / 2),
      ty + dir.y * (shaftLen + tipLen / 2),
      tz + dir.z * (shaftLen + tipLen / 2),
    );
    cone.quaternion.copy(quat);
    cone.raycast = noopRaycast;
    group.add(cone);
  }

  return [tx, ty, tz];
}

/**
 * Replace or clear the 3D lab target beacon(s) on the Three.js scene.
 * Disposes prior geometry/materials via disposeSceneGraph so repeated updates
 * never leak GPU resources.
 */
export function applyLabTargetMarker(THREE, scene, currentGroup, rawSpec) {
  if (currentGroup) {
    disposeSceneGraph(currentGroup);
  }
  const spec = normalizeLabTarget(rawSpec);
  if (!spec || !scene || !THREE) return null;

  const noopRaycast = () => {};
  const group = new THREE.Group();
  group.name = 'RoboSpace Lab Target';
  group.raycast = noopRaycast;

  if (Array.isArray(spec.waypoints)) {
    const threePoints = spec.waypoints.map((wp) => addBeaconMeshes(THREE, group, wp, noopRaycast));
    // Connect consecutive waypoints with thin translucent path segments.
    const up = new THREE.Vector3(0, 1, 0);
    for (let i = 0; i < threePoints.length - 1; i++) {
      const a = new THREE.Vector3(...threePoints[i]);
      const b = new THREE.Vector3(...threePoints[i + 1]);
      const delta = new THREE.Vector3().subVectors(b, a);
      const dist = delta.length();
      if (!(dist > 1e-4)) continue;
      const segColor = (spec.waypoints[i].reached && spec.waypoints[i + 1].reached) ? 0x22c55e : 0x08d8c0;
      const segGeo = new THREE.CylinderGeometry(0.003, 0.003, dist, 8);
      const segMat = new THREE.MeshBasicMaterial({
        color: segColor,
        transparent: true,
        opacity: 0.55,
        depthWrite: false,
      });
      const seg = new THREE.Mesh(segGeo, segMat);
      seg.position.copy(a).add(b).multiplyScalar(0.5);
      seg.quaternion.setFromUnitVectors(up, delta.normalize());
      seg.raycast = noopRaycast;
      group.add(seg);
    }
  } else {
    addBeaconMeshes(THREE, group, spec, noopRaycast);
  }

  scene.add(group);
  return group;
}
