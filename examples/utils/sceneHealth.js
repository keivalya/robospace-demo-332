// examples/utils/sceneHealth.js
//
// "Why is my robot floating?" answered from the live state, in plain language.
//
// Every switching bug users reported reduces to an invariant that a load or a reset
// broke. checkScene() tests each one against the page as it is right now, so the same
// function serves the ?debug=scene overlay, Python's scene_health(), the "Copy
// diagnostics" menu item and the switch-sequence harness (tools/browser/), which
// injects this module into the page and asserts on its report.
//
//   I1  a recording that is replaying was made for this model
//   I2  the simulation is paused only because someone paused it
//   I3  the scene has a spawn state Reset can return to, and at time zero (just
//       loaded or reset) the state is that spawn
//   I4  a floating robot stands on something (gap under the robot); a fixed base is on
//       its surface, or something is drawn to hold it there
//   I5  the robot can stand without a controller, or we say that it cannot
//   I6  the state is finite and rendering has not faulted
//   I7  the WASM heap has room left (it is capped at 2 GB and never shrinks)
//
// Pure apart from reading `demo`: no DOM, no writes. checkScene must never throw: a
// diagnostic that fails on a broken page is useless on exactly the pages that need it.

import { measureSupport, measureFixedBase, floatingRoot } from './spawnState.js';
import { heapBytes } from './wasmHeap.js';

export const HOVER_LIMIT = 0.004;      // m above the support: more than soft contact explains
export const SINK_LIMIT = -0.03;       // m into it: deeper than any Menagerie robot rests
export const MOUNT_LIMIT = 0.005;      // m under a fixed base before it needs a mount drawn
export const HEAP_CAP = 2048 * 1048576;
export const HEAP_WARN = 1700 * 1048576;

const issue = (code, severity, message, extra = {}) => ({ code, severity, message, ...extra });
const mm = (v) => `${(v * 1000).toFixed(1)} mm`;

/**
 * @param {object} demo  the page's demo (window._roboDemo), or a Node stand-in
 * @returns {{ ok: boolean, issues: object[], metrics: object }}
 *   ok is false only for 'error' issues; 'warn' and 'info' explain without failing.
 */
export function checkScene(demo) {
  const issues = [];
  const metrics = {};
  try {
    const model = demo?.model;
    const sim = demo?.simulation;
    metrics.scene = demo?.params?.scene ?? null;
    if (!model || !sim) {
      issues.push(issue('no_scene', 'error', 'No scene is loaded. The last load failed or has not finished.'));
      return finish(issues, metrics);
    }
    metrics.nq = model.nq;
    metrics.nv = model.nv;
    metrics.nu = model.nu;
    metrics.simTime = demo.simClock ? demo.simClock.time : null;

    // I1 — a recording must match the model it replays into.
    const pb = demo.playback;
    metrics.playbackFrames = pb?.frames?.length ?? 0;
    if (pb && pb.frames?.length) {
      const len = pb.frames[0]?.length;
      if (len !== model.nq) {
        issues.push(issue('playback_mismatch', 'error',
          `A recorded motion with ${len} joint values is replaying into a model with ${model.nq}. `
          + 'It was recorded for a different robot; the robot will freeze in a wrong pose.'));
      }
    }

    // I2 — paused, and by whom.
    metrics.paused = !!demo.params?.paused;
    metrics.pausedBy = demo.pausedBy ?? (demo.params?.paused ? 'unknown' : null);
    if (demo.params?.paused) {
      if (demo.pausedBy === 'fault') {
        issues.push(issue('paused_after_fault', 'error',
          'The simulation was paused after an error, so nothing moves. Press Play to resume.'));
      } else if (demo.pausedBy !== 'user') {
        issues.push(issue('paused_unknown', 'warn',
          'The simulation is paused, and nothing recorded who paused it. Press Play to resume.'));
      } else {
        issues.push(issue('paused', 'info', 'The simulation is paused. Press Play (or Space) to run it.'));
      }
    }

    // I3 — something to reset to.
    const spawn = demo.spawnState;
    const spawnLive = !!spawn && spawn.model === model;
    metrics.spawnRecorded = spawnLive;
    if (!spawnLive) {
      issues.push(issue('no_spawn', 'warn',
        'This scene has no recorded starting state, so Reset falls back to MuJoCo\'s default pose (qpos0), '
        + 'which for a registry robot may not be standing on anything.'));
    } else {
      metrics.spawnPosed = !!spawn.posed;
      metrics.spawnSnapped = spawn.snapped ? spawn.snapped.moved : 0;
      metrics.spawnUnstable = !!spawn.settled?.unstable;
      // The spawn is recorded at time zero and Reset returns to it with the clock at
      // zero, so at time zero the state should be the spawn. A load or reset path that
      // forgot to restore it shows here (a script that writes the pose before any step
      // would too, which is why this is a warning).
      const sq = spawn.state?.qpos;
      if (demo.simClock && demo.simClock.time === 0 && sq && sq.length === sim.qpos.length && !(pb && pb.frames?.length)) {
        let worst = 0;
        for (let i = 0; i < sq.length; i++) worst = Math.max(worst, Math.abs(sim.qpos[i] - sq[i]));
        metrics.spawnDeviation = worst;
        if (worst > 1e-6) {
          issues.push(issue('not_at_spawn', 'warn',
            `The scene is at time zero but not in its recorded starting state (off by up to ${worst.toPrecision(3)}). `
            + 'Reset should put it there; if it did not, that is a bug worth reporting.'));
        }
      }
    }

    // I4 — what a floating robot stands on.
    const root = floatingRoot(model);
    metrics.base = root ? 'floating' : 'fixed';
    if (root) {
      const m = measureSupport(model, sim);
      if (m) {
        metrics.gap = m.gap;
        metrics.support = m.support;
        metrics.lowest = m.lowest;
        const stepping = !demo.params?.paused && !(pb && pb.frames?.length);
        if (m.support === null) {
          issues.push(issue('no_support', 'error',
            'Nothing is under the robot: this scene has no floor beneath it, so it will fall forever. '
            + 'Choose an environment, or a robot scene that has a floor.'));
        } else if (m.gap > HOVER_LIMIT) {
          // Held up by its own actuators (skydio_x2's hover keyframe carries its
          // thrust): posed, not snapped, and still hovering after the load ran real
          // physics to settle it without falling. A robot posed above the floor with
          // nothing holding it lands during that settle, so it is not excused here.
          const byDesign = spawnLive && spawn.posed && !spawn.snapped
            && (spawn.settled?.steps || 0) > 0 && !spawn.settled?.unstable
            && typeof spawn.gap === 'number' && spawn.gap > HOVER_LIMIT;
          if (byDesign) {
            issues.push(issue('hovering_by_design', 'info',
              `The robot is ${mm(m.gap)} above the floor; its own home pose starts it ${mm(spawn.gap)} up `
              + '(a drone\'s hover pose, for example).'));
          } else if (!stepping) {
            issues.push(issue('hovering_not_stepping', 'warn',
              `The robot is ${mm(m.gap)} above the floor and the simulation is not running `
              + `(${demo.params?.paused ? 'paused' : 'replaying a recorded motion'}), so it stays there.`));
          } else if ((metrics.simTime ?? 0) > 2) {
            issues.push(issue('hovering', 'error',
              `The robot has been ${mm(m.gap)} above the floor for more than 2 s of running simulation. `
              + 'Something is holding it up: a pose being written every frame, or a weld.'));
          } else {
            issues.push(issue('hovering_now', 'info',
              `The robot is ${mm(m.gap)} above the floor right now; with the simulation running it should land.`));
          }
        } else if (m.gap < SINK_LIMIT) {
          issues.push(issue('inside_support', 'error',
            `The robot is ${mm(-m.gap)} inside the floor. The solver will push it out violently.`));
        }
      }
    } else {
      // A fixed base cannot fall, but it can look as if it floats.
      const f = measureFixedBase(model, sim);
      if (f && f.gap !== null) {
        metrics.gap = f.gap;
        metrics.support = f.support;
        metrics.mounted = f.mounted;
        if (f.gap > MOUNT_LIMIT && !f.mounted) {
          const inRoom = /robospace_environment\.xml$/.test(String(metrics.scene || ''));
          issues.push(issue('base_unsupported', inRoom ? 'warn' : 'info',
            `The robot's base is ${mm(f.gap)} above the surface under it, with nothing drawn in between. `
            + 'It is fixed to the world, so it does not fall; it only looks as if it floats.'));
        }
      }
    }

    // I5 — robots that cannot stand without a controller.
    if (spawnLive && spawn.settled?.unstable) {
      issues.push(issue('cannot_stand', 'info',
        'This robot has no controller holding it up, so it falls over when the simulation runs. '
        + 'That is the physics, not a bug: legged robots need a balance controller to stand.'));
    }

    // I6 — finite state, healthy rendering.
    const qpos = sim.qpos;
    let finite = true;
    for (let i = 0; i < qpos.length; i++) if (!Number.isFinite(qpos[i])) { finite = false; break; }
    metrics.finite = finite;
    if (!finite) issues.push(issue('non_finite', 'error', 'The simulation state is not finite (NaN). Reset it or reload the scene.'));
    metrics.renderFaults = demo._renderFaults ?? 0;
    if (metrics.renderFaults > 0) {
      issues.push(issue('render_faults', metrics.renderFaults >= 3 ? 'error' : 'warn',
        `Rendering failed ${metrics.renderFaults} time(s) since this scene loaded.`));
    }

    // I7 — the heap.
    const heap = heapBytes(model);
    metrics.heapMB = heap ? Math.round(heap / 1048576) : null;
    issues.push(...heapIssues(heap));
  } catch (e) {
    issues.push(issue('check_failed', 'warn', `The health check itself failed: ${e?.message || e}`));
  }
  return finish(issues, metrics);
}

/** I7 on its own, from a byte count, so it can be tested without filling a real heap. */
export function heapIssues(heap) {
  if (!(heap > HEAP_WARN)) return [];
  const mb = Math.round(heap / 1048576);
  return [issue('heap_high', 'warn',
    `The simulator has used ${mb} MB of its 2048 MB, and memory is only returned when the page reloads. `
    + 'A large robot may not load until you reload the page.')];
}

function finish(issues, metrics) {
  return { ok: !issues.some((i) => i.severity === 'error'), issues, metrics };
}

/** The report as lines of text, for the console and Python. */
export function formatHealth(report) {
  const lines = [];
  const m = report.metrics || {};
  lines.push(report.ok ? 'Scene health: OK' : 'Scene health: PROBLEMS FOUND');
  if (m.scene) lines.push(`  scene      ${m.scene}`);
  if (m.base) {
    lines.push(`  base       ${m.base}${m.gap !== undefined && m.gap !== null ? `, ${(m.gap * 1000).toFixed(1)} mm above its support` : ''}`);
  }
  lines.push(`  running    ${m.paused ? `paused (${m.pausedBy || 'unknown'})` : 'yes'}${m.playbackFrames ? `, replaying ${m.playbackFrames} frames` : ''}`);
  if (m.heapMB !== null && m.heapMB !== undefined) lines.push(`  memory     ${m.heapMB} MB of 2048 MB`);
  for (const i of report.issues) lines.push(`  ${i.severity.toUpperCase().padEnd(5)}  ${i.message}`);
  return lines;
}

/**
 * Everything a bug report needs, for the "Copy diagnostics" menu item. The scene path
 * is included: this goes to the user's own clipboard, and they choose who sees it.
 */
export function buildDiagnostics(demo, extra = {}) {
  const report = checkScene(demo);
  let version = '';
  try { version = new URL(document.querySelector('script[src*="main.js"]')?.src || '').searchParams.get('v') || ''; } catch (_) { /* no DOM */ }
  return {
    when: new Date().toISOString(),
    version,
    engine: demo?.mujocoImpl || null,
    page: typeof location !== 'undefined' ? location.pathname + location.search : null,
    scene: demo?.params?.scene ?? null,
    environment: demo?.environments?.active
      ? { envId: demo.environments.active.envId, slot: demo.environments.active.meta?.slot?.label ?? null }
      : null,
    loads: (demo?.loadHistory || []).slice(-10),
    health: report,
    userAgent: typeof navigator !== 'undefined' ? navigator.userAgent : null,
    ...extra,
  };
}

/** The ?debug=scene overlay: the report, refreshed twice a second. */
export function mountHealthOverlay(demo, doc = document) {
  const el = doc.createElement('pre');
  el.id = 'scene-health-overlay';
  el.setAttribute('aria-live', 'off');
  el.style.cssText = 'position:fixed;right:8px;bottom:8px;z-index:50;max-width:440px;max-height:45vh;overflow:auto;'
    + 'margin:0;padding:8px 10px;background:rgba(14,14,18,.88);color:#d8d8de;border:1px solid #2e2e36;'
    + 'border-radius:8px;font:11px/1.45 ui-monospace,Menlo,monospace;white-space:pre-wrap;pointer-events:none';
  doc.body.appendChild(el);
  const tick = () => { el.textContent = formatHealth(checkScene(demo)).join('\n'); };
  tick();
  const timer = setInterval(tick, 500);
  return () => { clearInterval(timer); el.remove(); };
}
