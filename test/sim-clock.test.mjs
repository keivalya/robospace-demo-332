// Simulation time: the SimClock itself, plus a source scan that every place stepping
// the simulation also advances the clock.
//
//   npm run test:clock
//
// The scan is the point. `d->time` is unbound in this WASM build, so simulation time
// has to be reconstructed as steps × timestep — which means it is only correct while
// every `simulation.step()` site feeds the clock. A fifth site added later would make
// time run slow with no error and no visible symptom beyond "my timed trajectory
// drifts", which is close to undiagnosable. This catches it at the only moment it is
// cheap to catch.

import fs from 'node:fs';
import { fileURLToPath } from 'node:url';
import path from 'node:path';
import { SimClock } from '../examples/utils/simClock.js';

let failures = 0;
const ok = (m) => console.log(`  ok    ${m}`);
const bad = (m) => { failures++; console.log(`  FAIL  ${m}`); };
const check = (cond, m) => (cond ? ok(m) : bad(m));
const near = (got, want, m) => check(Math.abs(got - want) < 1e-12, `${m} (got ${got})`);

console.log('SimClock');
{
  const c = new SimClock();
  check(c.steps === 0 && c.time === 0, 'starts at zero');

  c.advance(10, 0.002);
  near(c.time, 0.02, 'advance(10, 0.002) → 0.02 s');
  check(c.steps === 10, 'and counts 10 steps');

  c.advance(5, 0.002);
  near(c.time, 0.03, 'advance accumulates');

  // Guards, because both arguments come from a model that may be mid-teardown.
  c.advance(0, 0.002);
  c.advance(-3, 0.002);
  c.advance(5, 0);
  c.advance(5, NaN);
  c.advance(5, undefined);
  near(c.time, 0.03, 'non-positive or non-finite arguments are ignored');
  check(c.steps === 15, 'and do not move the step count');

  c.reset();
  check(c.steps === 0 && c.time === 0, 'reset() returns to zero');

  // resetDataKeyframe(k) sets d->time = key_time[k], so a keyframe reset carries one.
  c.reset(1.25);
  near(c.time, 1.25, 'reset(t) starts from t');
  check(c.steps === 0, 'and zeroes the step count');

  c.reset(NaN);
  near(c.time, 0, 'reset(NaN) falls back to zero rather than poisoning the clock');
}

console.log('\nevery stepping site advances the clock');
{
  const root = path.join(fileURLToPath(new URL('.', import.meta.url)), '..', 'examples');
  // Every module, found rather than listed: a hand-kept list and a pattern that only
  // matched `simulation.step(` missed motionRunner.js and the three Meta-World loops in
  // main.js, which call `sim.step()` (review E, 2026-12-11). They all fed the clock;
  // nothing would have noticed one that did not.
  const walk = (dir) => fs.readdirSync(dir, { withFileTypes: true }).flatMap((e) => {
    const full = path.join(dir, e.name);
    if (e.isDirectory()) return e.name === 'node_modules' ? [] : walk(full);
    return e.name.endsWith('.js') ? [path.relative(root, full)] : [];
  });
  const files = walk(root);

  const ALLOW = [
    // Dead code that no live path reaches: setupGUI and reloadFunc are never imported
    // by main.js. Listed so that if either is revived, this fails and the clock is wired.
    { file: 'mujocoUtils.js', contains: 'parentContext.simulation.resetData()' },
    // The shim's own definitions of step() and resetData(), not call sites.
    { file: 'utils/mujocoCompat.js', contains: 'step() { mj.mj_step(' },
    { file: 'utils/mujocoCompat.js', contains: 'resetData() { mj.mj_resetData(' },
    // Python text written into the export for native MuJoCo, which has its own d.time.
    { file: 'utils/sceneExport.js', contains: 'mujoco.mj_step(model, data)' },
  ];

  // simClock must appear within this many lines before or after. After is wider: a
  // stepping loop advances the clock once, after the loop.
  const BEFORE = 4;
  const AFTER = 12;
  const STEP = /\.step\s*\(\s*\)|\bmj_step\s*\(/;
  const RESET = /\.resetData\s*\(\s*\)|\bmj_resetData\s*\(/;
  function sites(rel, text) {
    const lines = text.split('\n');
    const out = [];
    for (let i = 0; i < lines.length; i++) {
      const t = lines[i].trim();
      if (t.startsWith('//') || t.startsWith('*')) continue;
      const isStep = STEP.test(lines[i]);
      if (!isStep && !RESET.test(lines[i])) continue;
      const allowed = ALLOW.some((a) => rel === a.file && lines[i].includes(a.contains));
      const context = lines.slice(Math.max(0, i - BEFORE), i + AFTER + 1).join('\n');
      out.push({ where: `${rel}:${i + 1}`, kind: isStep ? 'step' : 'reset', allowed, fed: /simClock/.test(context) });
    }
    return out;
  }

  const all = files.flatMap((rel) => sites(rel, fs.readFileSync(path.join(root, rel), 'utf8')));
  for (const site of all) {
    if (site.allowed) ok(`${site.where} allow-listed`);
    else check(site.fed, `${site.where} ${site.kind} site feeds simClock`);
  }
  const unusedAllow = ALLOW.filter((a) => !all.some((x) => x.allowed && x.where.startsWith(`${a.file}:`)));
  check(!unusedAllow.length, `every allow-list entry still matches a line${unusedAllow.length ? ` (stale: ${unusedAllow.map((a) => a.contains).join('; ')})` : ''}`);
  // Must happen: the sites the old scan could not see are seen now.
  const seen = (file, n) => all.filter((x) => x.where.startsWith(`${file}:`) && x.kind === 'step').length >= n;
  check(seen('utils/motionRunner.js', 1) && seen('main.js', 4),
    `the scan sees run()'s step in motionRunner.js and the Meta-World loops in main.js (${all.length} sites in ${files.length} files)`);
  // Must flag: a step with no clock nearby.
  const control = sites('x.js', 'function f(sim) {\n  for (let i = 0; i < 9; i++) sim.step();\n  return 1;\n}\n');
  check(control.length === 1 && !control[0].fed, 'control: a step site with no simClock near it is flagged');
}

console.log('\nget_time() must not be wired to the render loop accumulator');
{
  // The original bug: window.getSimTime returned demo.mujoco_time / 1000, which
  // render() resyncs to the requestAnimationFrame timestamp — so it reported seconds
  // since page load, not simulation time.
  const src = fs.readFileSync(
    path.join(fileURLToPath(new URL('.', import.meta.url)), '..', 'examples', 'pythonIntegration.js'), 'utf8',
  );
  const getSimTime = /window\.getSimTime\s*=\s*[^;]*;/.exec(src);
  check(getSimTime !== null, 'window.getSimTime is defined');
  check(getSimTime !== null && !/mujoco_time/.test(getSimTime[0]),
    'and does not read mujoco_time');
  check(getSimTime !== null && /simClock/.test(getSimTime[0]), 'it reads simClock instead');
}

console.log(`\n${failures} failure(s)`);
process.exit(failures ? 1 : 0);
