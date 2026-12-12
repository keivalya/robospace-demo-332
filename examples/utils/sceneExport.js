// examples/utils/sceneExport.js
//
// export_scene() from Python: the scene that is running, as a zip that loads in native
// MuJoCo, so a result found here can be checked, extended or published with the
// ordinary toolchain.
//
// What goes in:
//   - the folder holding the scene's entry file, as compiled: for a room that is the
//     composed robospace_environment.xml, the room, the props and the robot's own pack
//     files; for a robot alone, its folder;
//   - robospace_export.json: the entry path, the engine and app versions, the room's
//     robospace_env.json (room version, robot, slot) when there is one, the physics
//     options as they are now (set_physics() changes the live model, not the file),
//     the state now, and the spawn state Reset returns to;
//   - load_in_mujoco.py: loads the entry with the pip mujoco package, applies those
//     options and puts the data in that state.
//
// The state matters because a library robot's keyframe is stripped before it can be
// compiled here (the keyframe landmine) and its home pose written as state instead, so
// the XML alone starts at qpos0, not where the robot stood. test/scene-export.test.mjs
// loads an export natively and steps it beside this build.
//
// Pure apart from the MEMFS handle and the demo: the download itself is the caller's.

import { readPhysicsOptions, PHYSICS_ENUMS } from './physicsOptions.js';
import { captureState } from './spawnState.js';
import { trueState } from './motionRunner.js';

const EXPORT_SCHEMA = 1;
const MANIFEST = 'robospace_export.json';
const LOADER = 'load_in_mujoco.py';

// ── zip ──────────────────────────────────────────────────────────────────────────

let crcTable = null;
/** CRC-32 (IEEE), as zip uses it. */
export function crc32(bytes) {
  if (!crcTable) {
    crcTable = new Uint32Array(256);
    for (let n = 0; n < 256; n++) {
      let c = n;
      for (let k = 0; k < 8; k++) c = c & 1 ? 0xedb88320 ^ (c >>> 1) : c >>> 1;
      crcTable[n] = c >>> 0;
    }
  }
  let c = 0xffffffff;
  for (let i = 0; i < bytes.length; i++) c = crcTable[(c ^ bytes[i]) & 0xff] ^ (c >>> 8);
  return (c ^ 0xffffffff) >>> 0;
}

async function deflateRaw(bytes) {
  if (typeof CompressionStream === 'undefined') return null;
  try {
    const stream = new Blob([bytes]).stream().pipeThrough(new CompressionStream('deflate-raw'));
    return new Uint8Array(await new Response(stream).arrayBuffer());
  } catch (_) {
    return null;     // a browser without deflate-raw: store instead
  }
}

/**
 * A zip of `files` ([{path, bytes}]), deflated where that is smaller and the platform
 * has CompressionStream, stored otherwise. No zip64: refuses past 4 GB or 65535 files,
 * which the 2 GB WASM heap never reaches.
 */
export async function zipFiles(files, { compress = true } = {}) {
  if (files.length > 0xffff) throw new Error(`A zip holds at most 65535 files; this scene has ${files.length}.`);
  const enc = new TextEncoder();
  const chunks = [];
  const central = [];
  let offset = 0;
  // 1980-01-01 00:00: a fixed date keeps two exports of one scene byte-identical.
  const DOS_TIME = 0, DOS_DATE = (0 << 9) | (1 << 5) | 1;
  for (const f of files) {
    const name = enc.encode(f.path);
    const raw = f.bytes instanceof Uint8Array ? f.bytes : enc.encode(String(f.bytes));
    const crc = crc32(raw);
    let data = raw;
    let method = 0;
    if (compress && raw.length > 64) {
      const z = await deflateRaw(raw);
      if (z && z.length < raw.length) { data = z; method = 8; }
    }
    const local = new DataView(new ArrayBuffer(30));
    local.setUint32(0, 0x04034b50, true);
    local.setUint16(4, 20, true);
    local.setUint16(6, 0x0800, true);            // names are UTF-8
    local.setUint16(8, method, true);
    local.setUint16(10, DOS_TIME, true);
    local.setUint16(12, DOS_DATE, true);
    local.setUint32(14, crc, true);
    local.setUint32(18, data.length, true);
    local.setUint32(22, raw.length, true);
    local.setUint16(26, name.length, true);
    local.setUint16(28, 0, true);
    chunks.push(new Uint8Array(local.buffer), name, data);

    const cd = new DataView(new ArrayBuffer(46));
    cd.setUint32(0, 0x02014b50, true);
    cd.setUint16(4, 20, true);
    cd.setUint16(6, 20, true);
    cd.setUint16(8, 0x0800, true);
    cd.setUint16(10, method, true);
    cd.setUint16(12, DOS_TIME, true);
    cd.setUint16(14, DOS_DATE, true);
    cd.setUint32(16, crc, true);
    cd.setUint32(20, data.length, true);
    cd.setUint32(24, raw.length, true);
    cd.setUint16(28, name.length, true);
    cd.setUint32(42, offset, true);
    central.push(new Uint8Array(cd.buffer), name);
    offset += 30 + name.length + data.length;
    if (offset > 0xffffffff) throw new Error('The scene is larger than a zip without zip64 can hold (4 GB).');
  }
  const cdSize = central.reduce((n, c) => n + c.length, 0);
  const end = new DataView(new ArrayBuffer(22));
  end.setUint32(0, 0x06054b50, true);
  end.setUint16(8, files.length, true);
  end.setUint16(10, files.length, true);
  end.setUint32(12, cdSize, true);
  end.setUint32(16, offset, true);
  const parts = [...chunks, ...central, new Uint8Array(end.buffer)];
  const out = new Uint8Array(parts.reduce((n, p) => n + p.length, 0));
  let at = 0;
  for (const p of parts) { out.set(p, at); at += p.length; }
  return out;
}

// ── the scene ────────────────────────────────────────────────────────────────────

/**
 * Every file under the folder that holds `scene` (relative to /working), as
 * [{path, bytes}] with paths relative to that folder. Refuses a scene at the top of
 * /working, whose folder would be every scene there is.
 */
export function collectSceneFiles(FS, scene) {
  const slash = String(scene || '').lastIndexOf('/');
  if (slash <= 0) throw new Error(`The scene ${scene || '(none)'} is not in a folder of its own, so there is nothing self-contained to export.`);
  const dir = scene.slice(0, slash);
  const root = `/working/${dir}`;
  const files = [];
  const walk = (rel) => {
    const full = rel ? `${root}/${rel}` : root;
    for (const name of FS.readdir(full).sort()) {
      if (name === '.' || name === '..') continue;
      const r = rel ? `${rel}/${name}` : name;
      const st = FS.stat(`${root}/${r}`);
      if (FS.isDir(st.mode)) walk(r);
      else files.push({ path: r, bytes: FS.readFile(`${root}/${r}`) });
    }
  };
  walk('');
  return { dir, entry: scene.slice(slash + 1), files };
}

/** The physics options as numbers, enums as MuJoCo's integer values, for the loader. */
export function rawPhysicsOptions(model) {
  const named = readPhysicsOptions(model);
  const out = {};
  for (const [k, v] of Object.entries(named)) {
    out[k] = PHYSICS_ENUMS[k] ? PHYSICS_ENUMS[k].indexOf(v) : v;
  }
  return out;
}

const plain = (state) => {
  const out = {};
  for (const [k, v] of Object.entries(state)) out[k] = Array.from(v);
  return out;
};

/**
 * Everything export_scene() puts in the zip, as [{path, bytes}], plus the manifest.
 * The scene's own folder becomes the zip's `scene/` folder.
 *
 * @param {object} demo  needs mujoco.FS, model, simulation, params.scene; reads
 *                       playback, spawnState, simClock and environments when present
 * @param {{appVersion?: string, now?: Date, engine?: string}} [opts]
 */
export function buildSceneExport(demo, { appVersion = null, now = new Date(), engine = null } = {}) {
  const { model, simulation: sim } = demo;
  const FS = demo.mujoco?.FS;
  if (!model || !sim || !FS) throw new Error('No scene is loaded.');
  const { dir, entry, files } = collectSceneFiles(FS, demo.params?.scene);

  // While a replay has a recorded pose in the simulation, the true state is the one it
  // kept aside (motionRunner.js); otherwise the live state is, including anything the
  // script wrote after its last motion.
  const live = captureState(sim);
  const real = trueState(demo);
  live.qpos = real.qpos;
  live.qvel = real.qvel;
  // The solver warm-starts from the last step. A fresh native MjData has none, and
  // without it the two runs differ at solver tolerance on the first step, which
  // contact amplifies (tools/physics/parityCase.mjs measured this).
  if (sim.qacc_warmstart && typeof sim.qacc_warmstart.length === 'number') {
    live.qacc_warmstart = Float64Array.from(sim.qacc_warmstart);
  }
  const spawn = demo.spawnState && demo.spawnState.model === model ? demo.spawnState.state : null;
  let room = null;
  const roomFile = files.find((f) => f.path === 'robospace_env.json');
  if (roomFile) { try { room = JSON.parse(new TextDecoder().decode(roomFile.bytes)); } catch (_) { room = null; } }

  const manifest = {
    schema: EXPORT_SCHEMA,
    entry: `scene/${entry}`,
    exported_at: now.toISOString(),
    engine: engine || 'MuJoCo 3.14.0, official WebAssembly build',
    app_version: appVersion,
    source_folder: dir,
    environment: room,
    physics_options: rawPhysicsOptions(model),
    sizes: { nq: model.nq, nv: model.nv, nu: model.nu, na: model.na, nmocap: model.nmocap },
    time: demo.simClock ? demo.simClock.time : null,
    state: plain(live),
    spawn_state: spawn ? plain(spawn) : null,
    notes: [
      'state is the state when exported; spawn_state is where Reset returns to.',
      'physics_options are the live settings, which set_physics() may have changed from the XML.',
      'state includes the solver warm start (qacc_warmstart), without which native and this build part at solver tolerance on the first step.',
    ],
  };
  const enc = new TextEncoder();
  const out = files.map((f) => ({ path: `scene/${f.path}`, bytes: f.bytes }));
  out.push({ path: MANIFEST, bytes: enc.encode(`${JSON.stringify(manifest, null, 1)}\n`) });
  out.push({ path: LOADER, bytes: enc.encode(LOADER_PY) });
  const base = (room?.envId ? `${room.envId}-` : '') + dir.split('/').pop();
  const name = `robospace-${base.replace(/[^A-Za-z0-9_.-]+/g, '_')}.zip`;
  return { name, files: out, manifest };
}

export const LOADER_PY = [
  '"""Load a scene exported from RoboSpace in native MuJoCo, in the state it was exported in.',
  '',
  '    pip install mujoco==3.14.0',
  '    python load_in_mujoco.py            # loads, steps 2 s, prints the robot\'s qpos',
  '    python load_in_mujoco.py --spawn    # from the spawn state (where Reset returns to)',
  '    python load_in_mujoco.py --view     # opens the MuJoCo viewer',
  '',
  'From your own code:  from load_in_mujoco import load; model, data = load()',
  '"""',
  'import json',
  'import pathlib',
  'import sys',
  '',
  'import mujoco',
  'import numpy as np',
  '',
  'HERE = pathlib.Path(__file__).resolve().parent',
  'VECTORS = ("gravity", "wind")',
  '',
  '',
  'def load(spawn=False):',
  '    meta = json.loads((HERE / "robospace_export.json").read_text())',
  '    model = mujoco.MjModel.from_xml_path(str(HERE / meta["entry"]))',
  '    for key, value in meta["physics_options"].items():',
  '        if key in VECTORS:',
  '            getattr(model.opt, key)[:] = value',
  '        else:',
  '            setattr(model.opt, key, value)',
  '    data = mujoco.MjData(model)',
  '    state = meta["spawn_state"] if spawn and meta.get("spawn_state") else meta["state"]',
  '    for field, values in state.items():',
  '        if values:',
  '            getattr(data, field)[:] = np.asarray(values, dtype=float).reshape(getattr(data, field).shape)',
  '    if meta.get("time") is not None and not spawn:',
  '        data.time = meta["time"]',
  '    mujoco.mj_forward(model, data)',
  '    return model, data',
  '',
  '',
  'if __name__ == "__main__":',
  '    model, data = load(spawn="--spawn" in sys.argv)',
  '    if "--view" in sys.argv:',
  '        import mujoco.viewer',
  '        mujoco.viewer.launch(model, data)',
  '    else:',
  '        for _ in range(int(round(2.0 / model.opt.timestep))):',
  '            mujoco.mj_step(model, data)',
  '        np.set_printoptions(precision=5, suppress=True)',
  '        print("nq", model.nq, "after 2 s:", data.qpos)',
  '',
].join('\n');
