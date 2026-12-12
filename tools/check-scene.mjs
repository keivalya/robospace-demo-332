// Runs a candidate scene through the exact pipeline the agent uses:
// validate → write into MEMFS beside the robot → compile → apply home pose →
// settle → step. Offline, no browser, no API key.
//
//   node --import ./test/register.mjs tools/check-scene.mjs <scene.xml> [robotId]
//
// Exit code is 0 only if the scene both validates and runs, so this doubles as a
// gate when iterating on the system prompt.

import fs from 'node:fs';
import { fileURLToPath } from 'node:url';
import path from 'node:path';
import { DOMParser } from '../../robospace-nextjs/node_modules/@xmldom/xmldom/lib/index.js';

import { loadMujocoModule as load_mujoco } from '../examples/utils/mujocoModule.js';
import { mujocoLogHooks } from '../examples/utils/mujocoLog.js';
import { compileModel } from '../examples/mujocoUtils.js';
import { writeGeneratedScene } from '../examples/utils/sceneWriter.js';
import { validateScene, formatValidation } from '../../robospace-nextjs/src/lib/agent/validate.js';
import { ROBOTS } from '../../robospace-nextjs/src/lib/agent/robots.js';

const [scenePath, robotId] = process.argv.slice(2);
if (!scenePath) {
  console.error('usage: node --import ./test/register.mjs tools/check-scene.mjs <scene.xml> [robotId]');
  process.exit(2);
}
const xml = fs.readFileSync(scenePath, 'utf8');

// Infer the robot from the <include> when not given, the way the agent's tool call
// carries it explicitly.
let robot = robotId ? ROBOTS[robotId] : null;
if (!robot) {
  const inc = /<include\s+file\s*=\s*"([^"]+)"/.exec(xml);
  if (inc) robot = Object.values(ROBOTS).find((r) => r.entry === inc[1]) || null;
}

console.log(`scene:  ${path.basename(scenePath)}  (${xml.split('\n').length} lines, ${xml.length} bytes)`);
console.log(`robot:  ${robot ? `${robot.id} (${robot.label})` : 'none detected'}`);

// ── step 1: validate ────────────────────────────────────────────────────────
const parseXml = (text) => {
  const problems = [];
  const doc = new DOMParser({
    onError: (level, message) => {
      if (level === 'error' || level === 'fatalError') problems.push(message);
    },
  }).parseFromString(text, 'text/xml');
  if (problems.length) throw new Error(problems.join('; '));
  return doc;
};

const result = validateScene(xml, { robot, parseXml });
console.log(`\n── validate ── ${result.errors.length} error(s), ${result.warnings.length} warning(s)`);
if (result.errors.length || result.warnings.length) console.log(formatValidation(result));
if (!result.ok) {
  console.log('\nFAILED validation — this is what the agent would be told to fix.');
  process.exit(1);
}

// ── step 2: compile and run ─────────────────────────────────────────────────
const mujoco = await load_mujoco(mujocoLogHooks);
mujoco.FS.mkdir('/working');
mujoco.FS.mount(mujoco.MEMFS, { root: '.' }, '/working');

const demo = {
  mujoco, params: { scene: null }, model: null, state: null, simulation: null, mujoco_time: 0,
  async reloadScene() {
    if (this.simulation) { try { this.simulation.free(); } catch (_) { /* ignore */ } }
    this.model = compileModel(mujoco, `/working/${this.params.scene}`);
    this.state = new mujoco.State(this.model);
    this.simulation = new mujoco.Simulation(this.model, this.state);
    this.simulation.forward();
  },
};

// Bundled robots already live in the simulator's scene folder; only registry packs
// are fetched. ur5e needs its files copied in the way the browser's boot does.
const needsFetch = robot && !robot.bundled;
if (robot?.bundled) {
  const src = path.join(fileURLToPath(new URL('.', import.meta.url)), '..', 'examples', 'scenes', 'universal_robots_ur5e');
  const dir = '/working/custom_scenes/check';
  for (const p of ['custom_scenes', 'custom_scenes/check', 'custom_scenes/check/assets']) {
    try { mujoco.FS.mkdir(`/working/${p}`); } catch (_) { /* exists */ }
  }
  for (const f of fs.readdirSync(src)) {
    const abs = path.join(src, f);
    if (!fs.statSync(abs).isDirectory()) mujoco.FS.writeFile(`${dir}/${f}`, new Uint8Array(fs.readFileSync(abs)));
  }
  for (const f of fs.readdirSync(path.join(src, 'assets'))) {
    mujoco.FS.writeFile(`${dir}/assets/${f}`, new Uint8Array(fs.readFileSync(path.join(src, 'assets', f))));
  }
}

try {
  const applied = await writeGeneratedScene(demo, {
    sceneName: 'check',
    robotPack: needsFetch ? robot.id : null,
    files: [{ path: 'scene.xml', content: xml }],
    // Settled whether the robot was fetched or copied: the stability check below
    // judges the settled scene. (Without a robotPack, writeGeneratedScene would
    // otherwise leave the scene as written.)
    settle: {},
    onProgress: ({ done, total, bytes, totalBytes }) => {
      if (done === total || done % 25 === 0) {
        process.stdout.write(`\r  fetching ${robot.id}: ${done}/${total} files, ${(bytes / 1048576).toFixed(1)}/${(totalBytes / 1048576).toFixed(1)} MB`);
      }
    },
  });
  if (needsFetch) process.stdout.write('\n');

  const s = applied.modelStats;
  console.log('\n── compile ── OK');
  console.log(`  nq=${s.nq} nv=${s.nv} nu=${s.nu} nbody=${s.nbody} ngeom=${s.ngeom}`);
  console.log(`  actuators: ${s.actuatorNames.join(', ') || '(none)'}`);
  for (const p of applied.patched) console.log(`  patched ${p.path}: ${p.notes.join('; ')}`);
  console.log(`  settled in ${applied.settled.steps} steps (${applied.settled.seconds.toFixed(2)}s)`
    + `${applied.settled.atRest ? ', at rest' : ', STILL MOVING when the budget ran out'}`);

  // Stability over a fixed span of SIMULATED time (not a step count: 1500 steps is
  // 3 s only at a 2 ms timestep). Fails, not warns, on what a user would see as broken:
  //   - non-finite state, or MuJoCo resetting the simulation itself (time jumps back:
  //     its auto-reset on a numerical blow-up, which leaves a plausible-looking state
  //     and hid rainbow_robotics_rby1 exploding every 10 ms in every room);
  //   - anything still moving: peak |qvel| over the WHOLE window, not the last step;
  //   - a free body drifting > 5 mm or turning > 1 degree (quaternion angle, not a
  //     difference of components, which is meaningless for rotation).
  const RUN_SECONDS = 3;
  const LIMITS = { peakQvel: 0.05, freeDrift: 5e-3, freeTurnDeg: 1 };
  const m = demo.model;
  const sim = demo.simulation;
  const dt = m.getOptions().timestep;
  const free = [];
  for (let j = 0; j < m.njnt; j++) if (m.jnt_type[j] === 0) free.push({ j, adr: m.jnt_qposadr[j] });
  const q0 = Array.from(sim.qpos);
  let peak = 0;
  let peakAt = 0;
  let reset = null;
  let lastTime = sim.time;
  const n = Math.round(RUN_SECONDS / dt);
  for (let i = 0; i < n; i++) {
    sim.step();
    if (sim.time < lastTime) { reset = { step: i, at: lastTime }; break; }
    lastTime = sim.time;
    const qv = sim.qvel;
    for (let k = 0; k < qv.length; k++) { const a = Math.abs(qv[k]); if (a > peak) { peak = a; peakAt = i; } }
  }
  const q1 = Array.from(sim.qpos);
  const finite = q1.every(Number.isFinite) && Array.from(sim.qvel).every(Number.isFinite);
  let worstDrift = 0;
  let worstTurn = 0;
  for (const { adr } of free) {
    worstDrift = Math.max(worstDrift, Math.hypot(q1[adr] - q0[adr], q1[adr + 1] - q0[adr + 1], q1[adr + 2] - q0[adr + 2]));
    const dot = Math.abs(q0[adr + 3] * q1[adr + 3] + q0[adr + 4] * q1[adr + 4] + q0[adr + 5] * q1[adr + 5] + q0[adr + 6] * q1[adr + 6]);
    worstTurn = Math.max(worstTurn, (2 * Math.acos(Math.min(1, dot)) * 180) / Math.PI);
  }
  console.log(`\n── run ${RUN_SECONDS} s of simulated time (${n} steps of ${dt} s) ──`);
  console.log(`  finite: ${finite}   peak |qvel| over the window: ${peak.toExponential(1)} (at ${(peakAt * dt).toFixed(2)} s)`);
  console.log(`  free bodies: ${free.length}, worst drift ${(worstDrift * 1000).toFixed(2)} mm, worst turn ${worstTurn.toFixed(2)} deg`);
  const problems = [];
  if (reset) problems.push(`MuJoCo reset the simulation at t=${reset.at.toFixed(3)} s (its response to a numerical blow-up)`);
  if (!finite) problems.push('state went non-finite');
  if (!reset && finite && peak > LIMITS.peakQvel) problems.push(`still moving: peak |qvel| ${peak.toExponential(1)} > ${LIMITS.peakQvel}`);
  if (!reset && finite && worstDrift > LIMITS.freeDrift) problems.push(`a free body drifted ${(worstDrift * 1000).toFixed(1)} mm > ${LIMITS.freeDrift * 1000} mm`);
  if (!reset && finite && worstTurn > LIMITS.freeTurnDeg) problems.push(`a free body turned ${worstTurn.toFixed(2)} deg > ${LIMITS.freeTurnDeg} deg`);
  if (!applied.settled.atRest) problems.push('it never came to rest while settling');
  if (problems.length) {
    console.log(`  UNSTABLE: ${problems.join('; ')}.`);
    process.exit(1);
  }
  console.log('  scene is stable.');
  process.exit(0);
} catch (err) {
  console.log('\n── compile ── FAILED');
  console.log(`  ${err.message}`);
  if (err.code === 'MJCF_COMPILE_ERROR' && !err.mujocoDiagnostic) {
    console.log('  (MuJoCo reported no reason; this is the gap validate.js is meant to cover —');
    console.log('   if this scene is genuinely broken in a way the validator missed, add a check.)');
  }
  process.exit(1);
}
