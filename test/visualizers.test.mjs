// Teaching overlays and live-plot sources (examples/utils/visualizers.js, plotSources.js)
// against the real WASM build, and the overlay drawing against the real three.js r150.
//
//   npm run test:visualizers      (no network, no WebGL)
//
// Parts:
//   1. contacts(): the normal forces of a resting box sum to its weight; on an incline the
//      world forces, friction included, sum to straight up (control: the normal alone
//      does not); only contacts the solver uses are listed.
//   2. centres of mass and the point under each, through the robot's own geoms (control:
//      an unfiltered ray stops on the robot itself).
//   3. which bodies are the room: rs_env_ bodies, rs_env_ materials, and their children.
//   4. joint axes in world axes, and energy against the analytic value.
//   5. reading contacts and energy does not change a trajectory (control: a 1e-12 nudge
//      does).
//   6. flags: unknown names and non-booleans are refused, and a refusal changes nothing.
//   7. drawing: every overlay object is on the overlay layer alone, so a capture camera
//      and a raycaster never see it (control: a scene mesh is seen by both); counts
//      follow the reads; pools grow; dispose removes everything.
//   8. plot sources: the contact force on a resting robot equals its weight.
//   9. source scans: the overlays are drawn inside the render loop's draw only, and no
//      capture camera enables the overlay layer.

import fs from 'node:fs';
import * as THREE from '../node_modules/three/build/three.module.js';
import { loadMujocoForTests, createNodeDemo } from './envHarness.mjs';
import {
  OVERLAY_LAYER, VISUALIZERS, Visualizers, environmentBodies, robotBodyList, readContacts,
  pointBelow, readCenters, readJointAxes, readFrames, readEnergy, overlayScale, mergeVisualizerFlags,
} from '../examples/utils/visualizers.js';
import {
  PLOT_SOURCES, checkPlotSource, plotLabels, plotContext, robotContactForce, framePlotValues,
} from '../examples/utils/plotSources.js';
import { readNames } from '../examples/mujocoUtils.js';
import { spreadLabels } from '../examples/utils/LivePlotter.js';

let failures = 0;
const ok = (m) => console.log(`  ok    ${m}`);
const bad = (m) => { failures++; console.log(`  FAIL  ${m}`); };
const check = (cond, m) => (cond ? ok(m) : bad(m));
const throwsWith = (fn, re, m) => {
  try { fn(); bad(`${m} (did not throw)`); } catch (e) { check(re.test(e.message), `${m}: "${e.message.slice(0, 90)}"`); }
};
const near = (a, b, tol) => Math.abs(a - b) <= tol;
const norm = (v) => Math.hypot(v[0], v[1], v[2]);
const G = 9.81;

const mujoco = await loadMujocoForTests();
async function load(name, xml) {
  mujoco.FS.writeFile(`/working/${name}`, xml);
  const demo = createNodeDemo(mujoco);
  await demo.reloadScene(name);
  return demo;
}
const bodyId = (model, name) => readNames(model, model.name_bodyadr, model.nbody, 'body').indexOf(name);

// ─── 1. contacts ────────────────────────────────────────────────────────────────
console.log('contacts');
{
  const demo = await load('vis_rest.xml', `<mujoco><option timestep="0.002"/><worldbody>
    <geom name="floor" type="plane" size="2 2 0.1"/>
    <body name="box" pos="0 0 0.2"><freejoint/><geom type="box" size="0.05 0.05 0.05" mass="2"/></body>
  </worldbody></mujoco>`);
  const m = demo.model, d = demo.simulation;
  for (let i = 0; i < 1000; i++) d.step();
  const box = bodyId(m, 'box');
  const cs = readContacts(mujoco, m, d);
  const sumN = cs.reduce((s, c) => s + c.normal_force, 0);
  check(cs.length >= 1 && near(sumN, 2 * G, 0.01 * 2 * G), `a resting 2 kg box: ${cs.length} contacts, normal forces sum to ${sumN.toFixed(3)} N (mg = ${(2 * G).toFixed(3)})`);
  const onBox = [0, 0, 0];
  for (const c of cs) {
    const sign = c.body2 === box ? 1 : c.body1 === box ? -1 : 0;
    for (let k = 0; k < 3; k++) onBox[k] += sign * c.force[k];
  }
  check(near(onBox[2], 2 * G, 0.02 * G) && Math.hypot(onBox[0], onBox[1]) < 1e-3,
    `the world forces on the box sum to straight up: [${onBox.map((v) => v.toFixed(4)).join(', ')}]`);
  check(cs.every((c) => norm(c.normal) > 0.999 && norm(c.normal) < 1.001 && c.dist < 1e-3), 'each normal is a unit vector, and each contact is touching');
  check(readContacts(mujoco, m, d, { max: 1 }).length === 1, 'max caps the list');
  d.free();
}
{
  // 20° incline, a box held by friction (tan 20° = 0.36 < μ = 1).
  const demo = await load('vis_incline.xml', `<mujoco><option timestep="0.002"/><worldbody>
    <geom name="ramp" type="box" size="1 1 0.05" euler="0 20 0"/>
    <body name="box" pos="0 0 0.112" euler="0 20 0"><freejoint/><geom type="box" size="0.05 0.05 0.05" mass="2"/></body>
  </worldbody></mujoco>`);
  const m = demo.model, d = demo.simulation;
  for (let i = 0; i < 1500; i++) d.step();
  const box = bodyId(m, 'box');
  const cs = readContacts(mujoco, m, d);
  const all = [0, 0, 0], normalOnly = [0, 0, 0];
  for (const c of cs) {
    const sign = c.body2 === box ? 1 : c.body1 === box ? -1 : 0;
    for (let k = 0; k < 3; k++) {
      all[k] += sign * c.force[k];
      normalOnly[k] += sign * c.normal_force * c.normal[k];
    }
  }
  const speed = Math.hypot(d.qvel[0], d.qvel[1], d.qvel[2]);
  // MuJoCo's contacts are soft, so a box held by friction still creeps, here about 2 mm/s.
  check(speed < 5e-3, `the box is held on the 20° incline (creeping ${(speed * 1000).toFixed(1)} mm/s, as soft contacts do)`);
  check(near(all[2], 2 * G, 0.02 * 2 * G) && Math.hypot(all[0], all[1]) < 0.02 * 2 * G,
    `normal and friction together hold it: world force [${all.map((v) => v.toFixed(3)).join(', ')}] N, straight up`);
  const sideways = Math.hypot(normalOnly[0], normalOnly[1]);
  check(near(sideways, 2 * G * Math.sin(20 * Math.PI / 180) * Math.cos(20 * Math.PI / 180), 0.3),
    `control: the normal force alone leans ${sideways.toFixed(3)} N downhill (mg sin cos = ${(2 * G * Math.sin(0.349) * Math.cos(0.349)).toFixed(3)}), so the friction rows are being read`);
  d.free();
}
{
  // MuJoCo lists near misses inside a margin too, with no constraint row (efc_address
  // -1) and so no force. The official build would not produce one from margin and gap
  // in a quick probe, so this is a stand-in for the contact list. It also covers a
  // build without mj_contactForce: positions and normals, and null forces.
  const fake = (efc) => ({ efc_address: efc, geom1: 0, geom2: 1, pos: [0, 0, 0.01], frame: [0, 0, 1, 1, 0, 0, 0, 1, 0], dist: 0.01 });
  const listed = readContacts(null, { geom_bodyid: [0, 1] }, { ncon: 3, contact: [fake(-1), fake(4), fake(-1)] });
  check(listed.length === 1 && listed[0].body2 === 1 && listed[0].normal[2] === 1,
    'a contact with no constraint row (efc_address -1) is left out; the one the solver uses is listed');
  check(listed[0].force === null && listed[0].normal_force === null, 'with no mj_contactForce, force and normal_force are null, not zero');
}

// ─── 2. centres of mass ─────────────────────────────────────────────────────────
console.log('centres of mass');
const COM_XML = `<mujoco><worldbody>
    <geom name="floor" type="plane" size="3 3 0.1"/>
    <body name="stool" pos="0 0 0.3"><freejoint/>
      <geom name="seat" type="box" size="0.1 0.1 0.02" mass="1"/>
      <geom name="leg" type="cylinder" fromto="0 0 -0.02 0 0 -0.29" size="0.01" mass="0.2"/>
    </body>
    <body name="rs_env_table" pos="1 0 0"><geom type="box" pos="0 0 0.2" size="0.3 0.3 0.02"/>
      <body name="rs_env_table_drawer" pos="0 0 0.1"><joint name="drawer" type="slide" axis="1 0 0" range="0 0.2" limited="true" damping="1"/><geom type="box" size="0.1 0.1 0.03" mass="0.5"/></body>
    </body>
    <body name="crate" pos="-1 0 0.5"><freejoint/><geom type="box" size="0.05 0.05 0.05" material="rs_env_prop_wood" mass="0.3"/></body>
    <body name="perch" pos="1 0 0.6"><freejoint/><geom type="sphere" size="0.05" mass="0.4"/></body>
    <body name="arm" pos="0 1 0.5" euler="0 0 90"><joint name="shoulder" type="hinge" axis="1 0 0"/>
      <geom type="capsule" fromto="0 0 0 0.3 0 0" size="0.02" mass="1"/>
      <body name="fore" pos="0.3 0 0"><joint name="extend" type="slide" axis="1 0 0"/><geom type="sphere" size="0.03" mass="0.5"/></body>
    </body>
    <body name="env_lookalike" pos="0 -1 0.5"><freejoint/><geom type="sphere" size="0.05" mass="0.1"/></body>
  </worldbody><asset><material name="rs_env_prop_wood" rgba="0.6 0.4 0.2 1"/></asset></mujoco>`;
{
  const demo = await load('vis_com.xml', COM_XML);
  const m = demo.model, d = demo.simulation;
  d.forward();
  const env = environmentBodies(m);
  const centers = readCenters(mujoco, m, d, env);
  const byName = Object.fromEntries(centers.map((c) => [c.name, c]));
  const stool = byName.stool;
  const sb = bodyId(m, 'stool');
  check(stool && near(stool.mass, 1.2, 1e-9) && [0, 1, 2].every((k) => stool.com[k] === d.subtree_com[3 * sb + k]),
    `the stool's centre of mass is MuJoCo's subtree_com, mass ${stool?.mass.toFixed(3)} kg`);
  check(stool && stool.below && Math.abs(stool.below[2]) < 1e-6 && stool.below[0] === stool.com[0] && stool.below[1] === stool.com[1],
    `the point under it is on the floor (z ${stool?.below?.[2]?.toExponential(1)}), straight down through its own seat and leg`);
  // Control: the same ray without skipping the robot stops on the robot.
  const gid = new mujoco.IntBuffer(1), nrm = new mujoco.DoubleBuffer(3);
  const dist = mujoco.mj_ray(m, d.state(), stool.com, [0, 0, -1], null, true, -1, gid, nrm);
  const hitBody = m.geom_bodyid[gid.GetView()[0]];
  gid.delete(); nrm.delete();
  check(hitBody === sb && stool.com[2] - dist > 0.005, `control: an unfiltered ray from there stops on the stool itself, at z ${(stool.com[2] - dist).toFixed(3)}`);
  check(byName.perch && near(byName.perch.below[2], 0.22, 1e-6), `a ball above a room table: the point under it is the table top (z ${byName.perch?.below?.[2]?.toFixed(3)})`);
  check(byName.arm && near(byName.arm.mass, 1.5, 1e-9) && byName.arm.free === false && byName.arm.below === null,
    'a fixed arm counts, with the bodies it carries, and has no point under it: it is bolted down');
  check(stool.free === true, 'control: the stool stands on its own');
  check(!byName.crate && !byName.rs_env_table && !byName.rs_env_table_drawer, 'props and the room are left out (and so is their drawer)');
  check(byName.env_lookalike, 'control: a body merely named env_ is not the room');
  const noRay = readCenters(mujoco, m, d, env, { below: false });
  check(noRay.every((c) => c.below === null) && noRay.length === centers.length, 'below: false skips the rays');
  check(pointBelow(mujoco, m, d, [0, 0, -1], sb) === null, 'nothing under a point below the floor: null');

  // ─── 3. room bodies ──────────────────────────────────────────────────────────
  console.log('room bodies');
  const isEnv = (n) => env[bodyId(m, n)] === 1;
  check(isEnv('rs_env_table') && isEnv('rs_env_table_drawer') && isEnv('crate'),
    'room bodies by name, their children, and props by material are the room');
  check(!isEnv('stool') && !isEnv('arm') && !isEnv('fore') && !isEnv('env_lookalike') && env[0] === 0, 'the robot and the world are not');
  const robot = robotBodyList(m, env);
  check(robot.length === m.nbody - 1 - 3 && !robot.includes(0), `robotBodyList: ${robot.length} bodies`);
  const frames = readFrames(m, d, env);
  check(frames.length === robot.length && frames.every((f) => f.xmat.length === 9), 'a frame per robot body');

  // ─── 4. joint axes and energy ────────────────────────────────────────────────
  console.log('joint axes and energy');
  const axes = readJointAxes(m, d);
  const ax = Object.fromEntries(axes.map((a) => [a.name, a]));
  check(axes.length === 3 && !axes.some((a) => a.type !== 'hinge' && a.type !== 'slide'), `hinge and slide joints only, free joints left out (${axes.length})`);
  check(ax.shoulder && near(ax.shoulder.axis[0], 0, 1e-12) && near(ax.shoulder.axis[1], 1, 1e-12) && near(ax.shoulder.anchor[1], 1, 1e-12),
    `a hinge along x on a body turned 90° about z points along world y: [${ax.shoulder?.axis.map((v) => v.toFixed(3)).join(', ')}]`);
  check(ax.extend?.type === 'slide' && near(ax.extend.anchor[1], 1.3, 1e-12), 'the slide joint is anchored at its body, 0.3 m along the arm');
  check(ax.drawer?.type === 'slide', 'the room drawer\'s slide is listed (joint axes are drawn for everything)');
  d.free();
}
{
  const demo = await load('vis_energy.xml', `<mujoco><option gravity="0 0 -9.81"/><worldbody>
    <body name="ball" pos="0 0 0.6"><freejoint/><geom type="sphere" size="0.04" mass="0.5"/></body>
  </worldbody></mujoco>`);
  const m = demo.model, d = demo.simulation;
  d.qvel.set([1, 2, 0, 0, 0, 0]);
  const e = readEnergy(mujoco, m, d);
  check(near(e.potential, 0.5 * G * 0.6, 1e-9) && near(e.kinetic, 0.5 * 0.5 * 5, 1e-9) && e.total === e.potential + e.kinetic,
    `a 0.5 kg ball at 0.6 m moving at √5 m/s: potential ${e.potential.toFixed(4)} J (mgz ${(0.5 * G * 0.6).toFixed(4)}), kinetic ${e.kinetic.toFixed(4)} J (½mv² 1.25)`);
  d.qvel.set([0, 0, 0, 0, 0, 3]);
  const spin = readEnergy(mujoco, m, d);
  const I = 0.4 * 0.5 * 0.04 * 0.04;
  check(near(spin.kinetic, 0.5 * I * 9, 1e-9), `spinning at 3 rad/s: kinetic ${spin.kinetic.toExponential(3)} J (½Iω² ${(0.5 * I * 9).toExponential(3)})`);
  check(m.opt.enableflags === 0 || (m.opt.enableflags & 2) === 0, 'works without the energy flag set in the model');
  d.free();
}

// ─── 5. reading does not change a trajectory ────────────────────────────────────
console.log('reading leaves the physics alone');
{
  mujoco.FS.writeFile('/working/vis_traj.xml', `<mujoco><option timestep="0.002"/><worldbody><geom name="floor" type="plane" size="2 2 0.1"/>
    <body name="box" pos="0 0 0.3" euler="10 20 30"><freejoint/><geom type="box" size="0.05 0.05 0.05" mass="2" condim="4"/></body>
    <body name="ball" pos="0.03 0.02 0.6"><freejoint/><geom type="sphere" size="0.04" mass="0.5" condim="6"/></body>
    <body pos="0.5 0 0.5"><joint type="hinge" axis="0 1 0" damping="0.1"/><geom type="capsule" fromto="0 0 0 0.3 0 0" size="0.02"/></body></worldbody></mujoco>`);
  const run = async (cone, mode) => {
    const demo = createNodeDemo(mujoco);
    await demo.reloadScene('vis_traj.xml');
    const m = demo.model, d = demo.simulation;
    m.opt.cone = cone;
    const env = environmentBodies(m);
    for (let i = 0; i < 1500; i++) {
      d.step();
      if (mode === 'read' && i % 7 === 0) {
        readEnergy(mujoco, m, d);
        readContacts(mujoco, m, d);
        readCenters(mujoco, m, d, env);
      }
      if (mode === 'nudge' && i === 300) d.qpos[0] += 1e-12;
    }
    const out = Array.from(d.qpos).concat(Array.from(d.qvel));
    d.free();
    return out;
  };
  for (const [cone, label] of [[0, 'pyramidal'], [1, 'elliptic']]) {
    const plain = await run(cone, 'plain');
    const read = await run(cone, 'read');
    const nudged = await run(cone, 'nudge');
    const diff = (a, b) => a.reduce((s, v, i) => Math.max(s, Math.abs(v - b[i])), 0);
    check(diff(plain, read) === 0, `${label} cone: 1500 steps reading energy, contacts and centres every 7th are bit-identical to 1500 without`);
    check(diff(plain, nudged) > 0, `control (${label}): a 1e-12 nudge at step 300 does show (${diff(plain, nudged).toExponential(1)})`);
  }
}

// ─── 6. flags ───────────────────────────────────────────────────────────────────
console.log('flags');
{
  const off = Object.fromEntries(VISUALIZERS.map((k) => [k, false]));
  check(JSON.stringify(mergeVisualizerFlags(off, { com: true, contacts: null })) === JSON.stringify({ ...off, com: true }), 'a change merges; None keeps the current value');
  throwsWith(() => mergeVisualizerFlags(off, { torque: true }), /Unknown visualizer "torque"/, 'an unknown overlay is refused');
  throwsWith(() => mergeVisualizerFlags(off, { com: 1 }), /must be True or False/, '1 is not a boolean');
  throwsWith(() => mergeVisualizerFlags(off, { com: 'yes' }), /must be True or False/, '"yes" is not a boolean');
  const scene = new THREE.Scene();
  const vis = new Visualizers(THREE, scene, new THREE.PerspectiveCamera(), { mujoco });
  vis.set({ com: true });
  let heard = 0;
  vis.onChange(() => heard++);
  try { vis.set({ contacts: true, frames: 'on' }); } catch (_) { /* refused */ }
  check(JSON.stringify(vis.state) === JSON.stringify({ ...off, com: true }) && heard === 0, 'a refused change changes nothing, not even the valid half, and tells no listener');
  vis.set({ com: false });
  check(vis.group.visible === false && heard === 1, 'all off hides the group');
  vis.dispose();
}

// ─── 7. drawing ─────────────────────────────────────────────────────────────────
console.log('drawing');
{
  const spheres = Array.from({ length: 20 }, (_, i) =>
    `<body name="s${i}" pos="${(i % 5) * 0.12 - 0.3} ${Math.floor(i / 5) * 0.12 - 0.2} 0.05"><freejoint/><geom type="sphere" size="0.04" mass="0.1"/></body>`).join('');
  const demo = await load('vis_draw.xml', COM_XML.replace('</worldbody>', `${spheres}</worldbody>`));
  const m = demo.model, d = demo.simulation;
  for (let i = 0; i < 200; i++) d.step();

  const scene = new THREE.Scene();
  const screen = new THREE.PerspectiveCamera();
  const capture = new THREE.PerspectiveCamera();      // as CameraViewer._threeCamera is made
  const vis = new Visualizers(THREE, scene, screen, { mujoco });
  vis.onSceneLoaded(m, d);
  vis.update(m, d);
  check(vis.last.contacts === 0 && vis.pools.contactDots.mesh.count === 0, 'with every overlay off, update reads nothing');
  vis.set({ contacts: true, com: true, joint_axes: true, frames: true });
  vis.update(m, d);

  const env = environmentBodies(m);
  const nContacts = readContacts(mujoco, m, d).length;
  const nCenters = readCenters(mujoco, m, d, env).length;
  const axes = readJointAxes(m, d);
  const nRobot = robotBodyList(m, env).length;
  const P = vis.pools;
  check(nContacts > 16 && P.contactDots.mesh.count === nContacts && P.contactDots.capacity >= nContacts,
    `a dot per contact (${nContacts}); the pool grew past its first 16 to ${P.contactDots.capacity}`);
  check(P.comDots.mesh.count === nCenters && P.comFeet.mesh.count === readCenters(mujoco, m, d, env).filter((c) => c.below).length, `a dot per centre of mass (${nCenters}), a disc under each one that stands on its own`);
  check(P.hingeShafts.mesh.count === axes.filter((a) => a.type === 'hinge').length && P.slideShafts.mesh.count === axes.filter((a) => a.type === 'slide').length,
    `an arrow per joint axis (${axes.length})`);
  check(vis.frameLines.geometry.drawRange.count === nRobot * 6, `three lines per robot body (${nRobot} bodies)`);
  const finite = Object.values(P).every((p) => p.mesh.instanceMatrix.array.subarray(0, p.mesh.count * 16).every(Number.isFinite));
  check(finite, 'every instance matrix is finite');

  const objects = [];
  vis.group.traverse((o) => objects.push(o));
  check(objects.length > 10 && objects.every((o) => o.layers.mask === (1 << OVERLAY_LAYER)), `all ${objects.length} overlay objects are on layer ${OVERLAY_LAYER} alone`);
  check(objects.every((o) => o.layers.test(screen.layers)), 'the screen camera sees them');
  check(objects.every((o) => !o.layers.test(capture.layers)), 'a capture camera made the way CameraViewer makes it sees none of them');
  const ray = new THREE.Raycaster();
  check(objects.every((o) => !o.layers.test(ray.layers)), 'nor does a raycaster, so a drag never grabs an arrow');
  const robotMesh = new THREE.Mesh(new THREE.BoxGeometry(), new THREE.MeshBasicMaterial());
  scene.add(robotMesh);
  check(robotMesh.layers.test(screen.layers) && robotMesh.layers.test(capture.layers) && robotMesh.layers.test(ray.layers),
    'control: a scene mesh is seen by the screen, the capture and the raycaster');

  const s = overlayScale(m, d, env);
  check(s.size >= 0.1 && s.size <= 3 && near(s.weight, s.mass * G, 1e-6), `scale: ${s.size.toFixed(2)} m across, weight ${s.weight.toFixed(2)} N`);

  vis.dispose();
  check(!scene.children.includes(vis.group) && vis.group.children.length === 0, 'dispose removes the overlays from the scene');
  d.free();
}

// ─── 8. plot sources ────────────────────────────────────────────────────────────
console.log('plot sources');
{
  check(checkPlotSource('energy') === 'energy', 'a known source passes');
  throwsWith(() => checkPlotSource('torque'), /Unknown plot "torque"/, 'an unknown source is refused');
  throwsWith(() => checkPlotSource('__proto__'), /Unknown plot/, 'an inherited name is refused');
  check(Object.keys(PLOT_SOURCES).join() === 'joints,energy,contact_force', 'three sources');
  check(plotLabels('energy').length === 3 && plotLabels('contact_force').length === 2 && plotLabels('joints', ['a']).join() === 'a', 'labels per source');
  const demo = await load('vis_plot.xml', `<mujoco><option timestep="0.002"/><worldbody>
    <geom name="floor" type="plane" size="2 2 0.1"/>
    <body name="robot" pos="0 0 0.2"><freejoint/><geom type="box" size="0.05 0.05 0.05" mass="3"/></body>
    <body name="rs_env_crate" pos="0.5 0 0.2"><freejoint/><geom type="box" size="0.05 0.05 0.05" mass="5"/></body>
  </worldbody></mujoco>`);
  const m = demo.model, d = demo.simulation;
  for (let i = 0; i < 1000; i++) d.step();
  const ctx = plotContext(m, d);
  const f = robotContactForce(mujoco, m, d, ctx.env);
  check(near(ctx.weight, 3 * G, 1e-9) && near(f, 3 * G, 0.01 * 3 * G),
    `a resting 3 kg robot: contact force ${f.toFixed(3)} N against its weight ${ctx.weight.toFixed(3)} N; the 5 kg crate beside it is not counted`);
  check(ctx.floating && plotLabels('contact_force', [], ctx).length === 2 && framePlotValues('contact_force', mujoco, m, d, ctx).length === 2,
    'a robot with a free joint stands on its own: its weight is plotted beside the force');
  const ev = framePlotValues('energy', mujoco, m, d, ctx);
  check(ev.length === 3 && near(ev[2], ev[0] + ev[1], 1e-12), 'energy gives potential, kinetic and their total');
  check(framePlotValues('joints', mujoco, m, d, ctx) === null, 'joints is not a per-frame source');
  d.free();
  // A fixed arm is held by its mount, which is no contact: no weight beside it.
  const arm = await load('vis_plot_arm.xml', `<mujoco><worldbody>
    <geom name="floor" type="plane" size="2 2 0.1"/>
    <body name="arm" pos="0 0 0.5"><joint type="hinge" axis="0 1 0"/><geom type="capsule" fromto="0 0 0 0.3 0 0" size="0.02" mass="1"/></body>
    <body name="rs_env_ball" pos="1 0 0.2"><freejoint/><geom type="sphere" size="0.05" mass="1"/></body>
  </worldbody></mujoco>`);
  const actx = plotContext(arm.model, arm.simulation);
  check(!actx.floating && plotLabels('contact_force', [], actx).join() === 'on the robot' && framePlotValues('contact_force', mujoco, arm.model, arm.simulation, actx).length === 1,
    "a fixed arm plots only the force on it (a prop's free joint does not count)");
  arm.simulation.free();
}

// The plot's labels: energy's total and potential sit within a pixel of each other.
{
  const ys = (tags) => tags.map((t) => t.y).join();
  check(ys(spreadLabels([{ y: 20 }, { y: 20.5 }, { y: 100 }], 12, 136)) === '20,32,100', 'labels a pixel apart are pushed 12 px apart; one far away stays put');
  check(ys(spreadLabels([{ y: 136 }, { y: 130 }, { y: 131 }], 12, 136)) === '112,124,136', 'at the bottom they stack upwards instead of falling off');
}

// ─── 9. source scans ────────────────────────────────────────────────────────────
console.log('source scans');
{
  const main = fs.readFileSync(new URL('../examples/main.js', import.meta.url), 'utf8');
  const cv = fs.readFileSync(new URL('../examples/utils/CameraViewer.js', import.meta.url), 'utf8');
  const updates = main.match(/this\.visualizers\.update\(/g) || [];
  const drawCalls = main.match(/this\._drawOverlays\(\)/g) || [];
  const drawFrame = main.slice(main.indexOf('  _drawFrame(pose) {'), main.indexOf('\n  }\n', main.indexOf('  _drawFrame(pose) {')));
  check(updates.length === 1 && main.indexOf('this.visualizers.update(') > main.indexOf('  _drawOverlays() {'), 'the overlays are updated in one place, _drawOverlays');
  check(drawCalls.length === 1 && /withReplayPose\(/.test(drawFrame) && drawFrame.includes('this._drawOverlays()'),
    'which only the frame draw calls, inside withReplayPose: overlays show what the screen shows');
  const replay = main.slice(main.indexOf('const pose = nextReplayPose('), main.indexOf('return;', main.indexOf('const pose = nextReplayPose(')));
  check(replay.length > 0 && !replay.includes('_sampleFramePlot'), 'a replay frame samples no energy or force: its velocity is zeroed');
  check(!/layers\.(enable|set|enableAll|toggle)/.test(cv) && !/OVERLAY_LAYER/.test(cv), 'CameraViewer never turns on another layer for its camera');
}

console.log(failures ? `\n${failures} failing` : '\nall visualizer checks passed');
process.exit(failures ? 1 : 0);
