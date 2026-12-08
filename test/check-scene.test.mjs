// tools/check-scene.mjs is the gate the agent's scenes are iterated against. It used to
// fail only on NaN, so a scene that never stopped moving passed. This runs it twice:
// on the reference kitchen, which must pass, and on the same kitchen plus one undamped,
// non-colliding pendulum, which swings forever and must fail. (A colliding one came to
// rest against the cabinets and proved nothing.) Without the second, a checker that
// passes everything would look exactly like a working one.
//
//   npm run test:scene

import fs from 'node:fs';
import path from 'node:path';
import { spawnSync } from 'node:child_process';
import { fileURLToPath } from 'node:url';

const ROOT = fileURLToPath(new URL('..', import.meta.url));
const FIXTURE = path.join(ROOT, 'test/fixtures/kitchen_stretch.xml');
const OUT = path.join(ROOT, '.cache/check-scene');

let failures = 0;
const check = (cond, msg) => { console.log(`  ${cond ? 'ok  ' : 'FAIL'}  ${msg}`); if (!cond) failures += 1; };

function run(scene) {
  const r = spawnSync(process.execPath, ['--import', './test/register.mjs', 'tools/check-scene.mjs', scene],
    { cwd: ROOT, encoding: 'utf8', timeout: 300000 });
  return { code: r.status, out: `${r.stdout}${r.stderr}` };
}

const good = run(FIXTURE);
const tail = good.out.trim().split('\n').slice(-4).join('\n        ');
check(good.code === 0 && /scene is stable/.test(good.out), `the reference kitchen passes\n        ${tail}`);

fs.mkdirSync(OUT, { recursive: true });
const swinging = fs.readFileSync(FIXTURE, 'utf8').replace('</worldbody>', `    <body name="pendulum" pos="1.6 1.6 1.4">
      <joint name="swing" type="hinge" axis="0 1 0"/>
      <geom name="pendulum_rod" type="capsule" fromto="0 0 0 0.4 0 0" size="0.02" rgba="0.8 0.2 0.2 1" contype="0" conaffinity="0"/>
    </body>
  </worldbody>`);
// check-scene finds the robot from the <include> and writes the scene into MEMFS beside
// the pack, so the copy can live anywhere.
const controlPath = path.join(OUT, 'kitchen_stretch_pendulum.xml');
fs.writeFileSync(controlPath, swinging);
const bad = run(controlPath);
check(bad.code === 1 && /UNSTABLE:.*(still moving|never came to rest)/.test(bad.out),
  `control: the same kitchen with an undamped pendulum fails (must happen)\n        ${(bad.out.match(/UNSTABLE:.*$/m) || ['(no UNSTABLE line)'])[0]}`);

console.log(`\n${failures} failure(s)`);
process.exit(failures ? 1 : 0);
