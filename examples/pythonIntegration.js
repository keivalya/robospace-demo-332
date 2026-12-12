// pythonIntegration.js
import * as THREE from 'three';
import { runVlaBenchmark, formatVlaResult } from './utils/vlaBenchmark.js';
import { TEACHER_TASKS } from './utils/macroTeacher.js';
import { getPosition, getQuaternion, readNames } from './mujocoUtils.js';
import { matToQuat } from './utils/mjmath.js';
import { solveIk } from './utils/ik.js';
import { appendConsoleLine, showConsoleWelcome } from './utils/consoleOutput.js';
import { STARTER_SCRIPT } from './utils/starterProgram.js';
import { createEditorStorage } from './utils/editorStorage.js';
import { checkScene, formatHealth } from './utils/sceneHealth.js';
import { readPhysicsOptions, writePhysicsOptions } from './utils/physicsOptions.js';
import { readFixtures } from './utils/fixtures.js';
import { runMotion, syncPlayback, endPlayback } from './utils/motionRunner.js';
import { buildSceneExport, zipFiles } from './utils/sceneExport.js';
import { readContacts, readEnergy } from './utils/visualizers.js';
const editorModuleVersion = new URL(import.meta.url).searchParams.get('v');
const { BlockEditor } = await import(`./utils/BlockEditor.js${editorModuleVersion ? `?v=${encodeURIComponent(editorModuleVersion)}` : ''}`);

// Keep the editor's error-navigation API in sync with this versioned module.
const { createCodeEditor } = await import(`./utils/CodeEditor.js${new URL(import.meta.url).search}`);

export async function initializePythonEnvironment(demo) {
    if (!window.pyodide) throw new Error("Pyodide has not loaded");
    demo.pythonApiReady = false;

    try {
        // Load required packages first
        await window.pyodide.loadPackage(["numpy"]);
        console.log("NumPy loaded successfully");

        // Setup JavaScript bridge functions
        window.getMujocoModel = () => demo.model;
        window.getMujocoSimulation = () => demo.simulation;
        window.getMujocoState = () => demo.state;

        window.setControl = (ctrlArray) => {
            if (!demo.simulation) return;
            // Normalize input: Pyodide passes Python lists as PyProxy (not Array).
            // Accept Array, PyProxy, iterable, or JSON string.
            let ctrl;
            if (Array.isArray(ctrlArray)) {
                ctrl = ctrlArray;
            } else if (typeof ctrlArray === 'string') {
                ctrl = JSON.parse(ctrlArray);
            } else if (ctrlArray && typeof ctrlArray.toJs === 'function') {
                ctrl = ctrlArray.toJs();
            } else {
                ctrl = Array.from(ctrlArray);
            }
            for (let i = 0; i < Math.min(ctrl.length, demo.model.nu); i++) {
                demo.simulation.ctrl[i] = Number(ctrl[i]);
            }
        };

        window.getControl = () => {
            if (!demo.simulation) return [];
            return Array.from(demo.simulation.ctrl);
        };

        // Back to the spawn the last load recorded (see spawnState.js), not qpos0:
        // a registry robot has no keyframe left, so qpos0 is wherever its file puts it.
        window.resetSimulation = () => {
            if (!demo.simulation) return;
            if (typeof demo.resetToSpawn === 'function') { demo.resetToSpawn(); return; }
            demo.simulation.resetData();
            demo.simulation.forward();
            demo.simClock?.reset(0);
        };

        // scene_health(): the invariants a load or reset can break, in plain language.
        window.robospaceSceneHealth = () => {
            const report = checkScene(demo);
            return JSON.stringify({ ...report, lines: formatHealth(report) });
        };

        window.stepSimulation = (n = 1) => {
            if (!demo.simulation) return 0;
            // Step from the true state, never from a replayed pose (motionRunner.js).
            syncPlayback(demo);
            const count = Math.max(1, Math.min(Math.floor(Number(n) || 1), 100000));
            for (let i = 0; i < count; i++) demo.simulation.step();
            // Keep the clock in step with every stepping site, or time silently runs
            // slow — see utils/simClock.js.
            demo.simClock?.advance(count, demo.model?.getOptions?.().timestep ?? 0);
            return count;
        };

        window.getNumActuators = () => {
            if (!demo.model) return 0;
            return demo.model.nu;
        };

        window.getActuatorNames = () => (demo.model
            ? readNames(demo.model, demo.model.name_actuatoradr, demo.model.nu, 'actuator')
            : []);

        window.getActuatorRanges = () => {
            if (!demo.model) return [];
            const ranges = [];
            for (let i = 0; i < demo.model.nu; i++) {
                if (demo.model.actuator_ctrllimited[i]) {
                    const rangeStart = i * 2;
                    ranges.push([
                        demo.model.actuator_ctrlrange[rangeStart],
                        demo.model.actuator_ctrlrange[rangeStart + 1]
                    ]);
                } else {
                    ranges.push([-1, 1]);
                }
            }
            return ranges;
        };

        // Real simulation time, not wall clock. demo.mujoco_time is a render-loop
        // catch-up accumulator resynced to the rAF timestamp, so returning it made
        // get_time() report seconds since page load: it never reset, froze while
        // paused, then jumped by the pause duration, and jumped again on every scene
        // load. See utils/simClock.js.
        window.getSimTime = () => (demo.simClock ? demo.simClock.time : 0);
        window.getSimSteps = () => (demo.simClock ? demo.simClock.steps : 0);
        window.getTimestep = () => (demo.model ? demo.model.getOptions().timestep : 0);
        window.isPaused = () => !!demo.params?.paused;

        window.getQpos = () => {
            if (!demo.simulation) return [];
            return Array.from(demo.simulation.qpos);
        };

        window.getQvel = () => {
            if (!demo.simulation) return [];
            return Array.from(demo.simulation.qvel);
        };

        // Setup Python output to go to the console panel
        let cachedOutputArea = null;
        window.pythonOutput = (text, level = 'output') => {
            cachedOutputArea ||= document.getElementById('python-output');
            appendConsoleLine(cachedOutputArea, text, level);
        };

        // Progress and diagnostics from load_robot / load_scene. These went only to
        // devtools, so a user awaiting a 33-73 MB download saw nothing at all in the
        // panel they were looking at.
        window.robospaceLog = (text, level = 'log') => {
            if (level === 'error') console.error(text);
            else if (level === 'warn') console.warn(text);
            else console.log(text);
            if (typeof window.pythonOutput === 'function') window.pythonOutput(text, level === 'log' ? 'info' : level);
        };
        // Add these window functions in initializePythonEnvironment()

        // name_camadr entries are byte offsets, not indices into a split array — see
        // readNames() in mujocoUtils.js. This used to return camera_0, camera_1, ...
        // for every model.
        window.getCameraNames = () => (demo.model
            ? readNames(demo.model, demo.model.name_camadr, demo.model.ncam, 'camera')
            : []);

        /**
         * Everything a script needs to address a model by name, in one crossing.
         *
         * One call rather than fifteen bridge functions: the names all come out of the
         * same packed buffer, so a single decode pass is both faster and the only way
         * the Python side can cache coherently (keyed on `epoch`, which changes
         * whenever a scene loads).
         *
         * The joint table is the part that matters most. Without `qposadr` and the
         * per-type widths, a script cannot map a joint to its slice of `qpos` — which
         * is why the shipped pd_control example indexes qpos by *actuator* number and
         * is silently wrong for any model with a free joint or a gripper.
         */
        window.getModelIndex = () => {
            const m = demo.model;
            if (!m) return null;

            const mj = demo.mujoco;
            const JNT = mj?.mjtJoint;
            const TRN = mj?.mjtTrn;
            // Widths of a joint's qpos / dof slice, by joint type.
            const widths = {
                [JNT?.mjJNT_FREE?.value ?? 0]: { nqpos: 7, ndof: 6, name: 'free' },
                [JNT?.mjJNT_BALL?.value ?? 1]: { nqpos: 4, ndof: 3, name: 'ball' },
                [JNT?.mjJNT_SLIDE?.value ?? 2]: { nqpos: 1, ndof: 1, name: 'slide' },
                [JNT?.mjJNT_HINGE?.value ?? 3]: { nqpos: 1, ndof: 1, name: 'hinge' },
            };

            const jointNames = readNames(m, m.name_jntadr, m.njnt, 'joint');
            const actuatorNames = readNames(m, m.name_actuatoradr, m.nu, 'actuator');

            const jointInfo = [];
            for (let i = 0; i < m.njnt; i++) {
                const type = m.jnt_type[i];
                const w = widths[type] || { nqpos: 1, ndof: 1, name: `type${type}` };
                const limited = !!m.jnt_limited[i];
                jointInfo.push({
                    name: jointNames[i],
                    type,
                    typeName: w.name,
                    limited,
                    // null rather than the meaningless contents of jnt_range: an
                    // unlimited joint has no range, and reporting one is a lie the
                    // caller would then clamp against.
                    range: limited ? [m.jnt_range[2 * i], m.jnt_range[2 * i + 1]] : null,
                    qposadr: m.jnt_qposadr[i],
                    dofadr: m.jnt_dofadr[i],
                    nqpos: w.nqpos,
                    ndof: w.ndof,
                });
            }

            const jointByName = new Map(jointInfo.map((j) => [j.name, j]));
            const actuators = [];
            for (let i = 0; i < m.nu; i++) {
                const isJointTransmission = m.actuator_trntype[i] === (TRN?.mjTRN_JOINT?.value ?? 0);
                const jointId = isJointTransmission ? m.actuator_trnid[2 * i] : -1;
                const jointName = (jointId >= 0 && jointId < jointNames.length) ? jointNames[jointId] : null;
                const ctrlLimited = !!m.actuator_ctrllimited[i];
                actuators.push({
                    name: actuatorNames[i],
                    joint: jointName,
                    ctrlrange: ctrlLimited
                        ? [m.actuator_ctrlrange[2 * i], m.actuator_ctrlrange[2 * i + 1]]
                        : null,
                    qposadr: jointName ? (jointByName.get(jointName)?.qposadr ?? null) : null,
                    dofadr: jointName ? (jointByName.get(jointName)?.dofadr ?? null) : null,
                });
            }

            const sensorInfo = [];
            const sensorNames = readNames(m, m.name_sensoradr, m.nsensor, 'sensor');
            for (let i = 0; i < m.nsensor; i++) {
                sensorInfo.push({
                    name: sensorNames[i],
                    adr: m.sensor_adr[i],
                    dim: m.sensor_dim[i],
                    type: m.sensor_type[i],
                });
            }

            return {
                epoch: demo.modelEpoch || 0,
                nq: m.nq, nv: m.nv, nu: m.nu, nbody: m.nbody, njnt: m.njnt,
                ngeom: m.ngeom, nsite: m.nsite, ncam: m.ncam, nsensor: m.nsensor, nkey: m.nkey,
                timestep: m.getOptions().timestep,
                bodies: readNames(m, m.name_bodyadr, m.nbody, 'body'),
                joints: jointNames,
                sites: readNames(m, m.name_siteadr, m.nsite, 'site'),
                geoms: readNames(m, m.name_geomadr, m.ngeom, 'geom'),
                cameras: readNames(m, m.name_camadr, m.ncam, 'camera'),
                sensors: sensorNames,
                actuators,
                jointInfo,
                sensorInfo,
            };
        };

        /**
         * World pose of a body, site, geom or camera, in RAW MuJoCo coordinates.
         *
         * Deliberately does not use getPosition/getQuaternion from mujocoUtils: those
         * swizzle Z-up into three.js's Y-up for rendering. A script must see the same
         * frame its scene XML is written in, or the two disagree in a way nobody can
         * learn from.
         *
         * Sites report `mat` and a quaternion derived from it, because MuJoCo stores no
         * `site_xquat` at all.
         */
        window.getFramePose = (kind, id) => {
            const m = demo.model;
            const sim = demo.simulation;
            if (!m || !sim) return null;

            const sources = {
                body: { pos: sim.xpos, mat: sim.xmat, quat: sim.xquat, count: m.nbody },
                site: { pos: sim.site_xpos, mat: sim.site_xmat, quat: null, count: m.nsite },
                geom: { pos: sim.geom_xpos, mat: sim.geom_xmat, quat: null, count: m.ngeom },
                camera: { pos: sim.cam_xpos, mat: sim.cam_xmat, quat: null, count: m.ncam },
            };
            const src = Object.prototype.hasOwnProperty.call(sources, kind) ? sources[kind] : null;
            if (!src) return null;
            const i = Number(id);
            if (!Number.isInteger(i) || i < 0 || i >= src.count) return null;

            const mat = Array.from(src.mat.subarray(9 * i, 9 * i + 9));
            const quat = src.quat
                ? Array.from(src.quat.subarray(4 * i, 4 * i + 4))
                : matToQuat(mat);
            return {
                pos: Array.from(src.pos.subarray(3 * i, 3 * i + 3)),
                mat,
                quat,
            };
        };

        /**
         * Privileged Simulator API: exact ground-truth world pose of any body, geom, or site.
         * Only accessible to the teacher script / macro engine.
         */
        window.simGetObjectPose = (name) => {
            const m = demo.model;
            const sim = demo.simulation;
            if (!m || !sim) return null;
            const sName = String(name);

            // 1. Check bodies
            const bNames = readNames(m, m.name_bodyadr, m.nbody, 'body');
            const bIdx = bNames.indexOf(sName);
            if (bIdx >= 0) return window.getFramePose('body', bIdx);

            // 2. Check geoms
            const gNames = readNames(m, m.name_geomadr, m.ngeom, 'geom');
            const gIdx = gNames.indexOf(sName);
            if (gIdx >= 0) return window.getFramePose('geom', gIdx);

            // 3. Check sites
            const sNames = readNames(m, m.name_siteadr, m.nsite, 'site');
            const sIdx = sNames.indexOf(sName);
            if (sIdx >= 0) return window.getFramePose('site', sIdx);

            return null;
        };

        /**
         * Privileged Simulator API: teleport a body with a free joint and zero its velocities.
         */
        window.simSetObjectPose = (name, posArray, quatArray) => {
            const m = demo.model;
            const sim = demo.simulation;
            if (!m || !sim) return false;
            const sName = String(name);
            const bNames = readNames(m, m.name_bodyadr, m.nbody, 'body');
            const bIdx = bNames.indexOf(sName);
            if (bIdx < 0) return false;

            const jAdr = m.body_jntadr[bIdx];
            const jNum = m.body_jntnum[bIdx];
            let freeJntAdr = -1;
            for (let j = jAdr; j < jAdr + jNum; j++) {
                if (m.jnt_type[j] === 0) { // mjJNT_FREE
                    freeJntAdr = j;
                    break;
                }
            }
            if (freeJntAdr < 0) return false;

            const qposadr = m.jnt_qposadr[freeJntAdr];
            const dofadr = m.jnt_dofadr[freeJntAdr];

            const pos = toNumberArray(posArray);
            const quat = toNumberArray(quatArray);

            if (pos.length >= 3) {
                sim.qpos[qposadr + 0] = Number(pos[0]);
                sim.qpos[qposadr + 1] = Number(pos[1]);
                sim.qpos[qposadr + 2] = Number(pos[2]);
            }
            if (quat.length >= 4) {
                sim.qpos[qposadr + 3] = Number(quat[0]);
                sim.qpos[qposadr + 4] = Number(quat[1]);
                sim.qpos[qposadr + 5] = Number(quat[2]);
                sim.qpos[qposadr + 6] = Number(quat[3]);
            }

            for (let k = 0; k < 6; k++) {
                sim.qvel[dofadr + k] = 0;
            }
            sim.forward();
            if (typeof demo._syncTransforms === 'function') demo._syncTransforms();
            return true;
        };

        /**
         * Privileged Simulator API: randomize object pose within ranges for domain randomization.
         */
        window.simRandomizeObjectPose = (name, xRange, yRange, z, yawRange) => {
            const xr = toNumberArray(xRange);
            const yr = toNumberArray(yRange);
            const ywr = toNumberArray(yawRange);
            const xMin = xr[0] != null ? xr[0] : 0.45;
            const xMax = xr[1] != null ? xr[1] : 0.55;
            const yMin = yr[0] != null ? yr[0] : -0.1;
            const yMax = yr[1] != null ? yr[1] : 0.1;
            const yawMin = ywr[0] != null ? ywr[0] : -0.5;
            const yawMax = ywr[1] != null ? ywr[1] : 0.5;

            const x = xMin + Math.random() * (xMax - xMin);
            const y = yMin + Math.random() * (yMax - yMin);
            const yaw = yawMin + Math.random() * (yawMax - yawMin);

            const half = yaw / 2;
            const quat = [Math.cos(half), 0, 0, Math.sin(half)];
            return window.simSetObjectPose(name, [x, y, z], quat);
        };

        /** Centre of mass of a body's subtree; 'world' (body 0) gives the whole model's. */
        window.getSubtreeCom = (bodyId) => {
            const sim = demo.simulation;
            if (!sim || !demo.model) return null;
            const i = Number(bodyId);
            if (!Number.isInteger(i) || i < 0 || i >= demo.model.nbody) return null;
            return Array.from(sim.subtree_com.subarray(3 * i, 3 * i + 3));
        };

        // Normalising numeric input from Python once, rather than in each setter. A
        // Python list arrives as a PyProxy that cannot be indexed directly on this side
        // — the same trap set_control() documents.
        const toNumberArray = (value) => {
            if (value == null) return [];
            if (typeof value === 'string') {
                try { return JSON.parse(value); } catch (_) { return []; }
            }
            if (Array.isArray(value)) return value;
            if (typeof value.toJs === 'function') return Array.from(value.toJs());
            if (typeof value.length === 'number') return Array.from(value);
            return [];
        };

        const writeInto = (target, values, label) => {
            const arr = toNumberArray(values);
            if (arr.length > target.length) {
                throw new Error(`${label}: got ${arr.length} values but this model has ${target.length}.`);
            }
            for (let i = 0; i < arr.length; i++) target[i] = Number(arr[i]);
            return arr.length;
        };

        // The state writers first take the true state back from a replay, if one has a
        // recorded pose in the simulation, so the write lands on what the script computed
        // and the replay keeps it (motionRunner.js).
        window.setQpos = (values) => {
            if (!demo.simulation) return 0;
            syncPlayback(demo);
            const n = writeInto(demo.simulation.qpos, values, 'set_qpos');
            demo.simulation.forward();
            return n;
        };

        window.setQvel = (values) => {
            if (!demo.simulation) return 0;
            syncPlayback(demo);
            const n = writeInto(demo.simulation.qvel, values, 'set_qvel');
            demo.simulation.forward();
            return n;
        };

        /** Positions only — about 16x cheaper than a full forward(), which matters when
         *  a solver evaluates kinematics hundreds of times. */
        window.mjKinematics = () => { if (demo.simulation) demo.simulation.kinematics(); };
        window.mjForward = () => { if (demo.simulation) demo.simulation.forward(); };

        /**
         * One crossing per solve. Everything about the algorithm, and why it is here
         * rather than in Python, is in utils/ik.js.
         */
        window.ikSolve = (specJson) => {
            let spec;
            try {
                spec = typeof specJson === 'string' ? JSON.parse(specJson) : specJson;
            } catch (e) {
                throw new Error(`ik: could not read the request (${e.message})`);
            }
            return solveIk(demo, spec);
        };

        /**
         * Resolves at the end of the next rendered frame.
         *
         * yield_control() used to be `await asyncio.sleep(0)`, which hands control to
         * Pyodide's webloop and lands on a setTimeout(0) — clamped to ~4 ms once nested,
         * so a control loop spun at ~250 Hz, competed with requestAnimationFrame for the
         * main thread, and had no guarantee the simulation had advanced at all between
         * iterations. Waiting on the render loop makes one loop iteration mean exactly
         * one simulation frame, which is what a time-parameterised trajectory needs.
         *
         * The timeout is not a nicety: requestAnimationFrame does not fire in a hidden
         * tab, so without it a backgrounded script would wait forever and could not even
         * be stopped.
         */
        window.robospaceNextFrame = (timeoutMs = 50) => new Promise((resolve) => {
            let settled = false;
            // The script resumes on the true state, not on a replayed pose: released after
            // the frame is drawn (main.js _releaseFrameWaiters), so the screen still shows
            // the replay, whose next frame keeps this state aside again (motionRunner.js).
            const finish = () => { if (!settled) { settled = true; syncPlayback(demo); resolve(); } };
            demo._frameWaiters.push(finish);
            setTimeout(finish, timeoutMs);
        });

        /**
         * Steps the simulation while ramping the control targets, and records the motion
         * for playback. This is what makes the whole motion API await-free.
         *
         * The insight is that stepping is far faster than real time: 2 s of simulation at
         * a 2 ms timestep is 1000 steps, which is tens of milliseconds of wall clock. So
         * a motion can just *run*, synchronously, inside one Python call — no coroutine,
         * no yielding, no await. The user's script finishes almost immediately with the
         * physics already correct.
         *
         * The cost of running synchronously is that nothing repaints while it does, so
         * the motion would be invisible. Recording a qpos frame every `recordEvery` steps
         * and letting the render loop replay them gives the animation back.
         *
         * @returns {{steps:number, recorded:number, ms:number}}
         */
        // The stepping and recording live in motionRunner.js, where a Node test runs them
        // against a real model.
        window.robospaceRunMotion = (specJson) => {
            const spec = typeof specJson === 'string' ? JSON.parse(specJson) : specJson;
            return runMotion(demo, spec, { shouldStop: () => !!window._pythonShouldStop });
        };

        /** Drops any pending playback and shows the current state immediately. */
        window.robospaceSkipPlayback = () => endPlayback(demo);

        window.resetKeyframe = (k) => {
            const m = demo.model;
            if (!m || !demo.simulation) return false;
            const i = Number(k);
            if (!Number.isInteger(i) || i < 0 || i >= m.nkey) return false;
            syncPlayback(demo);     // or the replay's end would put the old state back
            demo.simulation.resetDataKeyframe(i);
            demo.simulation.forward();
            // resetDataKeyframe sets d->time = key_time[k] in C, so mirror that rather
            // than zeroing — the keyframe may represent a moment mid-trajectory.
            demo.simClock?.reset(m.key_time ? m.key_time[i] : 0);
            return true;
        };

        /** Per-sensor values, sliced by sensor_adr/sensor_dim. get_sensor_data()
         *  returns the flat sensordata array, which callers were indexing by sensor
         *  number — wrong for any multi-dimensional sensor (framepos is 3, framequat
         *  is 4, force is 3). */
        window.getSensors = () => {
            const m = demo.model;
            if (!m || !demo.simulation) return [];
            if (m.nsensor > 0 && demo.simulation.sensordata) {
                const data = demo.simulation.sensordata;
                const names = readNames(m, m.name_sensoradr, m.nsensor, 'sensor');
                const out = [];
                for (let i = 0; i < m.nsensor; i++) {
                    const adr = m.sensor_adr[i];
                    const dim = m.sensor_dim[i];
                    out.push({
                        name: names[i],
                        adr,
                        dim,
                        value: Array.from(data.subarray(adr, adr + dim)),
                    });
                }
                return out;
            }
            return [];
        };

        window.getCameraNames = () => {
            if (demo.cameraViewer && demo.cameraViewer.cameras.length > 0) {
                return demo.cameraViewer.cameras.map((c) => c.name);
            }
            if (!demo.model || !demo.model.ncam) return [];
            return readNames(demo.model, demo.model.name_camadr, demo.model.ncam, 'camera');
        };

        window.getNumCameras = () => {
            if (demo.cameraViewer && demo.cameraViewer.cameras.length > 0) {
                return demo.cameraViewer.cameras.length;
            }
            if (!demo.model) return 0;
            return demo.model.ncam;
        };

        window.getCameraInfo = (cameraId) => {
            if (!demo.model || !demo.simulation) return null;
            const names = window.getCameraNames();
            let idx = -1;
            if (typeof cameraId === 'string') {
                idx = names.indexOf(cameraId);
            } else if (typeof cameraId === 'number') {
                idx = cameraId;
            }
            if (idx < 0 || idx >= demo.model.ncam) return null;

            const camName = names[idx];
            const camBodyId = demo.model.cam_bodyid ? demo.model.cam_bodyid[idx] : -1;
            const fovy = demo.model.cam_fovy ? demo.model.cam_fovy[idx] : 45;

            const pos = [
                demo.simulation.cam_xpos[idx * 3 + 0],
                demo.simulation.cam_xpos[idx * 3 + 1],
                demo.simulation.cam_xpos[idx * 3 + 2],
            ];
            const mat = Array.from(demo.simulation.cam_xmat.subarray(idx * 9, idx * 9 + 9));
            const quat = matToQuat(mat);

            return {
                id: idx,
                name: camName,
                bodyId: camBodyId,
                fov: fovy,
                pos,
                mat,
                quat,
            };
        };

        window.renderCameraImage = (nameOrId, width = 320, height = 240, format = 'numpy', profile = 'mujoco') => {
            if (!demo.cameraViewer || !demo.renderer || !demo.scene || !demo.simulation || !demo.model) return null;
            const p = profile === 'studio' ? 'studio' : 'mujoco';
            // While a recording replays, the bodies on screen are posed at a recorded frame
            // but the simulation (and so the camera's own pose) holds the true state
            // (motionRunner.js). Pose them from the true state, or the image would mix the
            // two. With no replay they are already posed from it, and are left alone so
            // captures stay what they were.
            if (demo.playback && typeof demo._syncTransforms === 'function') demo._syncTransforms();
            return demo.cameraViewer.captureImage(demo.renderer, demo.scene, demo.simulation, demo.model, nameOrId, width, height, format, p);
        };
        window.robospaceSetLighting = (mood) => {
            if (!demo.renderProfiles) throw new Error('Lighting moods need the default renderer.');
            demo.renderProfiles.setLighting(String(mood));
            return demo.renderProfiles.lighting;
        };
        // fixtures(): the room's moving parts (the kitchen drawer), see utils/fixtures.js.
        window.robospaceFixtures = () => JSON.stringify(readFixtures(demo.model, demo.simulation));

        // physics_options() / set_physics(): MuJoCo's solver settings (model.opt) by name.
        // A change lasts until the scene is loaded again; see utils/physicsOptions.js.
        window.robospacePhysicsOptions = () => JSON.stringify(readPhysicsOptions(demo.model));
        window.robospaceSetPhysics = (changesJson) =>
            JSON.stringify(writePhysicsOptions(demo.model, JSON.parse(String(changesJson))));
        // Simulated seconds per wall second over the last full second of live stepping,
        // or null while paused, replaying, or before a second has passed.
        // export_scene(): the scene and its state are captured now, synchronously, so
        // the zip is of this moment; compressing and downloading finish a moment later,
        // which is why Python needs no await (and cannot forget one).
        window.robospaceExportScene = (download = true) => {
            const exp = buildSceneExport(demo, { appVersion: editorModuleVersion ? 'v=' + editorModuleVersion : null });
            const bytes = exp.files.reduce((n, f) => n + f.bytes.length, 0);
            if (download) {
                zipFiles(exp.files).then((zip) => {
                    const url = URL.createObjectURL(new Blob([zip], { type: 'application/zip' }));
                    const a = document.createElement('a');
                    a.href = url;
                    a.download = exp.name;
                    document.body.appendChild(a);
                    a.click();
                    document.body.removeChild(a);
                    setTimeout(() => URL.revokeObjectURL(url), 10000);
                    window.pythonOutput?.('Downloaded ' + exp.name + ' (' + (zip.length / 1048576).toFixed(1) + ' MB).');
                }).catch((err) => {
                    window.pythonOutput?.('Could not export the scene: ' + (err && err.message ? err.message : err), 'error');
                });
            }
            return JSON.stringify({
                name: exp.name, entry: exp.manifest.entry, files: exp.files.length,
                megabytes: Math.round(bytes / 1048576 * 10) / 10,
                environment: exp.manifest.environment ? exp.manifest.environment.envId || null : null,
            });
        };
        window.robospaceRealTimeFactor = () => {
            const f = demo.realTime ? demo.realTime.factor : null;
            return Number.isFinite(f) ? f : null;
        };
        window.robospaceSetRenderProfile = (name) => {
            if (!demo.renderProfiles) throw new Error('Render profiles are not available.');
            demo.renderProfiles.setScreenProfile(String(name));
            return demo.renderProfiles.screen;
        };

        // ─── Teaching overlays and the live plot (utils/visualizers.js) ──────
        //
        // Read between frames, so always from the true state: the render loop borrows
        // the simulation only inside its own draw (motionRunner.js).
        window.robospaceVisualize = (changesJson) => {
            if (!demo.visualizers) throw new Error('Overlays are not available.');
            return JSON.stringify(demo.visualizers.set(JSON.parse(changesJson || '{}')));
        };
        // forward() first, so the list describes the state as it is now, including a
        // set_qpos() since the last step. It changes no trajectory: test:visualizers
        // steps 1,500 times with and without reads and compares bit for bit.
        window.robospaceContacts = () => {
            const m = demo.model, sim = demo.simulation;
            if (!m || !sim) return '[]';
            sim.forward();
            const geoms = readNames(m, m.name_geomadr, m.ngeom, 'geom');
            const bodies = readNames(m, m.name_bodyadr, m.nbody, 'body');
            const name = (list, i) => (i >= 0 ? list[i] : null);
            return JSON.stringify(readContacts(demo.mujoco, m, sim).map((c) => ({
                geom1: name(geoms, c.geom1), geom2: name(geoms, c.geom2),
                body1: name(bodies, c.body1), body2: name(bodies, c.body2),
                pos: c.pos, normal: c.normal, dist: c.dist,
                normal_force: c.normal_force, force: c.force,
            })));
        };
        window.robospaceEnergy = () => {
            if (!demo.model || !demo.simulation) throw new Error('No scene is loaded.');
            const e = readEnergy(demo.mujoco, demo.model, demo.simulation);
            if (!e) throw new Error('This physics build cannot compute energy.');
            return JSON.stringify(e);
        };
        window.robospacePlot = (source, show) => {
            if (typeof demo.setPlotSource !== 'function') throw new Error('The live plot is not available.');
            if (source !== null && source !== undefined) demo.setPlotSource(String(source));
            if (show !== null && show !== undefined) demo.setPlotVisible(!!show);
            return JSON.stringify({ source: demo.plotSource, visible: !!(demo.livePlotter && demo.livePlotter.visible) });
        };

        // ─── VLA transport ────────────────────────────────────────────────
        //
        // Self-contained on purpose. The obvious implementation is
        // demo.parentBridge.request('VLA_ACT', payload), and that is what this
        // used to do -- but ParentBridge.js is a *static* import in main.js, so
        // it resolves without the ?v=N that index.html puts on main.js and the
        // browser serves whatever it cached. A ParentBridge from before VLA
        // existed has no request(), which surfaced as "bridge.request is not a
        // function" on an object that plainly defines it, and survived repeated
        // hard reloads.
        //
        // Bumping ?v=N cannot fix that, so do not depend on it: this file *is*
        // reliably busted (main.js imports it dynamically through versioned()),
        // and postMessage correlation is about fifteen lines. The protocol is
        // the same one ParentBridge.request uses -- mint an id, park a promise,
        // the parent echoes the id back on VLA_ACT_RESULT or VLA_ACT_ERROR.
        const VLA_PROTOCOL_VERSION = 1;
        const VLA_TIMEOUT_MS = 20000;
        const vlaPending = new Map();
        let vlaListening = false;

        const vlaListen = () => {
            if (vlaListening) return;
            vlaListening = true;
            window.addEventListener('message', (event) => {
                // Re-read the origin per message rather than capturing it: the
                // handshake may complete after the first send is queued.
                const origin = demo.parentBridge && demo.parentBridge.parentOrigin;
                if (!origin || event.origin !== origin) return;
                const d = event.data;
                if (!d || d.source !== 'robospace') return;
                if (d.type !== 'VLA_ACT_RESULT' && d.type !== 'VLA_ACT_ERROR') return;
                const entry = vlaPending.get(d.id);
                if (!entry) return;
                vlaPending.delete(d.id);
                clearTimeout(entry.timer);
                if (d.type === 'VLA_ACT_ERROR') {
                    entry.reject(new Error((d.payload && d.payload.message) || 'inference failed'));
                } else {
                    entry.resolve(d.payload || {});
                }
            });
        };

        /**
         * Ask the parent app to run one VLA inference.
         *
         * The request goes through the parent rather than straight to the
         * inference server: this page is served from GitHub Pages, so any
         * credential shipped here would be public. The parent is same-origin
         * with its own API route, which holds the server token.
         *
         * @param {string} payloadJson  {images:{name:dataUrl}, state:number[], prompt:string}
         * @returns {Promise<object>}   {actions: number[][], ...}
         */
        window.robospaceVlaAct = async (payloadJson) => {
            const bridge = demo.parentBridge;
            const parentOrigin = bridge && bridge.parentOrigin;
            const payload = typeof payloadJson === 'string' ? JSON.parse(payloadJson) : payloadJson;

            // No parent app: try a same-origin /api/vla/act. tools/dev-server.mjs
            // provides one and keeps the token in the server process, so the
            // standalone page is usable locally. GitHub Pages has no such route,
            // so a 404 there still produces the explanation below rather than a
            // confusing network error -- and no credential ever ships in the
            // bundle either way.
            if (!parentOrigin) {
                let res;
                try {
                    res = await fetch('/api/vla/act', {
                        method: 'POST',
                        headers: { 'content-type': 'application/json' },
                        body: JSON.stringify(payload),
                    });
                } catch (e) {
                    throw new Error(
                        'VLA inference needs the simulator running inside the RoboSpace app, ' +
                        'or a local dev server proxying /api/vla/act. Neither answered: ' + e.message);
                }
                // 404 from a static host, 405 from one that serves the path
                // but refuses POST -- GitHub Pages answers 405. Both mean the
                // same thing: there is no proxy here.
                if (res.status === 404 || res.status === 405) {
                    // Name the origin. "it is unavailable on this static page"
                    // is true but unhelpful when the reader is looking at a URL
                    // they believe is the deployment, and the difference between
                    // the two is the entire problem.
                    const here = (typeof location !== 'undefined' && location.origin) || 'this page';
                    throw new Error(
                        'No VLA backend reachable from ' + here + ' (HTTP ' + res.status + '). ' +
                        'A static host cannot proxy inference, because the board token would ' +
                        'have to ship in the page. Open the simulator from a dev server that ' +
                        'proxies /api/vla/act instead — `npm run dev` in rs-demo serves it on ' +
                        'port 8001 and keeps the token server-side — or run it inside the ' +
                        'RoboSpace app, which routes through the parent bridge.');
                }
                if (!res.ok) {
                    let detail = '';
                    try { detail = (await res.json()).detail || ''; } catch { /* body not json */ }
                    throw new Error(`VLA_ACT failed: HTTP ${res.status}${detail ? ' — ' + detail : ''}`);
                }
                return await res.json();
            }
            vlaListen();
            const id = 'vla_' + Date.now().toString(36) + '_' +
                       Math.random().toString(36).slice(2, 8);
            return await new Promise((resolve, reject) => {
                const timer = setTimeout(() => {
                    vlaPending.delete(id);
                    reject(new Error('VLA_ACT timed out after ' + VLA_TIMEOUT_MS + ' ms'));
                }, VLA_TIMEOUT_MS);
                vlaPending.set(id, { resolve, reject, timer });
                try {
                    window.parent.postMessage({
                        source: 'robospace',
                        v: VLA_PROTOCOL_VERSION,
                        type: 'VLA_ACT',
                        id: id,
                        payload: payload,
                    }, parentOrigin);
                } catch (e) {
                    clearTimeout(timer);
                    vlaPending.delete(id);
                    reject(e);
                }
            });
        };

        /**
         * Load a teacher task's scene by key.
         *
         * Exists because load_robot() stands the arm on a bare floor via
         * defaultRobotScene, which has neither the block nor the cameras the
         * policy needs -- and the only other way to get a task scene was the
         * built-in task templates. Loading the same XML the panel and
         * vla_benchmark use means a hand test and a scored run see one world.
         */
        window.robospaceLoadTaskScene = async (key) => {
            const t = TEACHER_TASKS[key];
            if (!t) {
                throw new Error(`unknown task ${key}; have: `
                    + Object.keys(TEACHER_TASKS).join(', '));
            }
            if (!t.sceneXml) {
                throw new Error(`task ${key} declares no sceneXml, so it relies on `
                    + 'whatever scene is already loaded');
            }
            await window.robospaceLoadScene(t.sceneXml, t.robot, t.id);
            return { task: key, robot: t.robot,
                     description: t.description || t.name || key };
        };

        /**
         * Whether this page can carry VLA requests, as a string rather than a
         * boolean so a failure names itself instead of printing False.
         */
        window.robospaceVlaStatus = () => {
            const bridge = demo.parentBridge;
            if (!bridge) {
                return 'standalone: not embedded in the RoboSpace app, so there is ' +
                       'no parent to route inference through';
            }
            if (!bridge.parentOrigin) {
                return 'not-connected: bridge exists but never handshook with a parent';
            }
            return 'ready';
        };

        /**
         * Drop any in-flight inference when the user hits Stop.
         *
         * Rejects our own pending map rather than calling into ParentBridge, for
         * the same reason robospaceVlaAct does not: that module cannot be
         * cache-busted. It also runs from a finally block, so it must not throw
         * -- raising here would replace whatever real error sent us there, which
         * is exactly how a gripper TypeError once got reported as a missing
         * cancelRequests.
         */
        window.robospaceVlaCancel = () => {
            for (const [, p] of vlaPending) {
                clearTimeout(p.timer);
                p.reject(new Error('stopped'));
            }
            vlaPending.clear();
        };

        /**
         * Score the policy over N episodes of a teacher task.
         *
         * Reuses the teacher task's own scene, domain randomization and success
         * predicate, so a VLA number is directly comparable to a scripted-teacher
         * number on the same task rather than to a differently-posed variant.
         */
        window.robospaceVlaBenchmark = async (taskKey, episodes, duration, execute) => {
            const res = await runVlaBenchmark({
                demo,
                taskKey,
                episodes: episodes || 10,
                duration: duration || 30,
                execute: execute || 25,
                shouldStop: () => !!window._pythonShouldStop,
                onProgress: (p) => {
                    if (p.phase === 'episode') {
                        console.log(`[vla] ${taskKey} ep ${p.episode + 1}/${p.episodes}: ` +
                                    (p.success ? 'SUCCESS' : 'fail'));
                    }
                },
            });
            console.log('[vla] ' + formatVlaResult(res));
            // Plain primitives only -- the Python side reads these by key, and a
            // nested JsProxy would need converting on every access.
            return {
                taskKey: res.taskKey, trials: res.trials, successes: res.successes,
                rate: res.rate, ci_lo: res.ci95[0], ci_hi: res.ci95[1],
                ikFailureRate: res.ikFailureRate, totalSteps: res.totalSteps,
                wallSeconds: res.wallSeconds,
            };
        };

        window.showCameraViewer = (nameOrId) => {
            if (demo.cameraViewer) demo.cameraViewer.show(nameOrId);
        };

        window.hideCameraViewer = () => {
            if (demo.cameraViewer) demo.cameraViewer.hide();
        };

        // Simplified sensor data with proper checks
        window.getSensorData = () => {
            if (!demo.simulation || !demo.simulation.sensordata) return [];
            return Array.from(demo.simulation.sensordata);
        };

        window.getNumSensors = () => {
            if (!demo.model) return 0;
            return demo.model.nsensor;
        };

        // Was indexing the split-name array by a byte offset, so this returned
        // sensor_0, sensor_1, ... for every model that has sensors — which made the
        // sensor path (the only route to Cartesian feedback today) unusable.
        window.getSensorNames = () => (demo.model
            ? readNames(demo.model, demo.model.name_sensoradr, demo.model.nsensor, 'sensor')
            : []);

        // Set up interrupt buffer so Stop button can kill long-running scripts
        _setupInterruptBuffer();

        // Initialize Python environment with helper functions
        await window.pyodide.runPythonAsync(`
import numpy as np
from js import window
from pyodide.ffi import to_js
import json
import math
import sys
import io
import inspect
import asyncio

# Redirect stdout and stderr to the OUTPUT panel.
#
# Buffered by line rather than emitted per write(). print() calls write() once per
# argument plus once for the separator and once for the newline, and each write
# became its own block <div>, so print("a", "b") rendered on three lines. The old
# guard also dropped any write that was exactly a newline, which swallowed bare
# print() entirely.
class OutputRedirector:
    def __init__(self, level='output'):
        self._buf = ''
        self._level = level

    def write(self, text):
        if not text:
            return
        self._buf += text
        while '\\n' in self._buf:
            line, self._buf = self._buf.split('\\n', 1)
            window.pythonOutput(line, self._level)

    def flush(self):
        if self._buf:
            window.pythonOutput(self._buf, self._level)
            self._buf = ''

sys.stdout = OutputRedirector()
sys.stderr = OutputRedirector("error")

_last_heartbeat = 0.0

async def yield_control():
    """Wait for the next rendered frame. Required inside any long-running loop.

        while get_time() < 5:
            set_control(compute_control())
            await yield_control()

    One iteration of a loop containing this is one simulation frame, so time-based
    trajectories behave the same at 60 fps and at 20.

    This is also the only place a Stop is noticed. A loop without it freezes the tab
    unrecoverably -- Pyodide runs on the main thread and SharedArrayBuffer is
    unavailable here, so there is no way to interrupt from outside.
    """
    global _last_heartbeat
    # Checked on both sides of the await: while frames are not arriving (a hidden tab)
    # the wait falls back to a timer, and Stop must still land.
    if window._pythonShouldStop:
        raise KeyboardInterrupt("Stopped by user")
    await window.robospaceNextFrame()
    if window._pythonShouldStop:
        raise KeyboardInterrupt("Stopped by user")
    # A long correct run and a hung one look identical from the outside; say something
    # occasionally so they do not.
    now = window.performance.now() / 1000.0
    if _last_heartbeat == 0.0:
        _last_heartbeat = now
    elif now - _last_heartbeat > 10.0:
        _last_heartbeat = now
        print(f"  ... still running, sim time {get_time():.1f}s (Stop or Esc to end)")

def clamp_control(ctrl):
    """Clip each value to its actuator's control range.

    Unlimited actuators are left alone rather than being clipped to a made-up range --
    get_actuator_ranges() reports (-1, 1) for those, which is not real.
    """
    acts = _index()['actuators']
    out = []
    for i, v in enumerate(ctrl):
        rng = acts[i]['ctrlrange'] if i < len(acts) else None
        out.append(max(rng[0], min(rng[1], v)) if rng else v)
    return out

def set_actuator(actuator, value):
    """Set one actuator by name or index, leaving every other target unchanged."""
    names = [a['name'] for a in _index()['actuators']]
    if isinstance(actuator, int) and not isinstance(actuator, bool):
        idx = actuator
        if not (0 <= idx < len(names)):
            raise ValueError(f'actuator index {idx} is out of range (0..{len(names) - 1}).')
    elif actuator in names:
        idx = names.index(actuator)
    else:
        raise ValueError(f'no actuator named {actuator!r}. Available: ' + ', '.join(names))
    ctrl = list(get_control())
    ctrl[idx] = float(value)
    set_control(ctrl)

def _vla_axisangle(quat):
    """(w,x,y,z) quaternion -> 3-vector axis-angle, the layout LIBERO trains on."""
    w, x, y, z = float(quat[0]), float(quat[1]), float(quat[2]), float(quat[3])
    n = math.sqrt(x*x + y*y + z*z)
    if n < 1e-8:
        return [0.0, 0.0, 0.0]
    angle = 2.0 * math.atan2(n, w)
    if angle > math.pi:
        angle -= 2.0 * math.pi
    s = angle / n
    return [x * s, y * s, z * s]


def _vla_quat_from_axisangle(v):
    """Inverse of _vla_axisangle."""
    ang = math.sqrt(v[0]*v[0] + v[1]*v[1] + v[2]*v[2])
    if ang < 1e-8:
        return [1.0, 0.0, 0.0, 0.0]
    s = math.sin(ang / 2.0) / ang
    return [math.cos(ang / 2.0), v[0]*s, v[1]*s, v[2]*s]


# ---- SO-101 -----------------------------------------------------------------
#
# The SO-101 path is much simpler than the Panda one below, because the
# embodiment happens to match the simulator: these policies emit six ABSOLUTE
# JOINT TARGETS and this simulator drives joint targets. So there is no
# operational-space adapter, no IK inside the control loop, and no gripper
# special case -- the gripper is joint six.
#
# What is NOT simple is the contract. Each public checkpoint declares its own
# camera names, camera order, capture aspect and action units, and none of that
# is stated on any model card. Used zero-shot we cannot move the policy toward
# us, so we have to satisfy its contract exactly, which is why it lives here as
# data rather than as assumptions spread through the code. Read the values with
# bench/survey_so101.py in the vla_model repo.

_SO101_JOINTS = ('shoulder_pan', 'shoulder_lift', 'elbow_flex',
                 'wrist_flex', 'wrist_roll', 'gripper')

_VLA_PROFILES = {
    # szk1ck/so101-pickplace-sim-mujoco -- ACT, Apache-2.0, trained in MuJoCo on
    # 5000 episodes / 2.38M frames. Its actions are already RADIANS, so the
    # checkpoint and the MJCF agree and no unit conversion happens at all. That
    # removes the single largest silent-failure risk on this path.
    'so101-act-radians': {
        'cameras': (('front', 'front'), ('wrist_cam', 'wrist')),
        'capture': (640, 480),          # its features are [3, 480, 640], 4:3
        'units': 'radians',
        'prompt': 'pick_and_place',     # ACT ignores text; kept for the record
    },
    # taehunkim/so101_smolvla_sim_pick_cube -- SmolVLA fine-tune, language
    # conditioned. Its config declares generic camera1/2/3; the mapping back to
    # top/wrist/front exists ONLY in the saved preprocessor rename_map, and
    # server/policy.py does not apply it, so we must send the policy-side names.
    'so101-smolvla-norm': {
        'cameras': (('top', 'camera1'), ('wrist_cam', 'camera2'), ('front', 'camera3')),
        'capture': (256, 256),          # its features are [3, 256, 256], 1:1
        'units': 'normalized',
        'prompt': 'pick up the cube and place it in the bowl',
    },
}

_VLA_PROFILE = 'so101-act-radians'


def vla_profile(name=None):
    """Select, or report, which checkpoint contract the sim should satisfy.

        vla_profile()                        # report the active one
        vla_profile('so101-smolvla-norm')    # switch

    Exists so several candidates can be measured through one harness instead of
    one being hardcoded.
    """
    global _VLA_PROFILE
    if name is not None:
        if name not in _VLA_PROFILES:
            raise ValueError('unknown profile %r. Have: %s'
                             % (name, ', '.join(sorted(_VLA_PROFILES))))
        _VLA_PROFILE = name
    out = dict(_VLA_PROFILES[_VLA_PROFILE])
    out['name'] = _VLA_PROFILE
    return out


def _vla_is_so101():
    """True when the loaded model is an SO-101, by exact actuator names."""
    return tuple(a['name'] for a in _index()['actuators']) == _SO101_JOINTS


def _vla_ctrl_ranges():
    """(lo, hi) per joint, in MJCF units, in _SO101_JOINTS order."""
    acts = {a['name']: a for a in _index()['actuators']}
    out = []
    for name in _SO101_JOINTS:
        a = acts.get(name)
        if a is None or not a.get('ctrlrange'):
            raise RuntimeError('actuator %r missing or unlimited; not an SO-101?' % (name,))
        out.append((float(a['ctrlrange'][0]), float(a['ctrlrange'][1])))
    return out


def _vla_joint_positions():
    """The six joint positions, in MJCF units (radians)."""
    info = {j['name']: j for j in _index()['jointInfo']}
    qpos = get_qpos()
    out = []
    for name in _SO101_JOINTS:
        j = info.get(name)
        if j is None or j.get('qposadr') is None:
            raise RuntimeError('joint %r not found; is an SO-101 loaded?' % (name,))
        out.append(float(qpos[j['qposadr']]))
    return out


# LeRobot SO-101 followers report joint values NORMALIZED -- roughly -100..100
# for the revolute joints and 0..100 for the gripper -- while every SO-101 MJCF
# is in radians. The SO-ARM100 README says outright that this mapping "is not
# yet reflected in the current URDF and MuJoCo files", so it has to be applied
# here, per joint, against the real ctrlrange. Getting it wrong produces
# plausible-looking motion and no error anywhere, which is the same failure mode
# as a swapped camera.

def _vla_to_radians(action, units):
    if units == 'radians':
        return [float(v) for v in action]
    if units != 'normalized':
        raise ValueError('unknown units %r' % (units,))
    out = []
    for i, (lo, hi) in enumerate(_vla_ctrl_ranges()):
        v = float(action[i])
        frac = (v / 100.0) if i == 5 else ((v + 100.0) / 200.0)
        out.append(lo + max(0.0, min(1.0, frac)) * (hi - lo))
    return out


def _vla_from_radians(state, units):
    if units == 'radians':
        return [float(v) for v in state]
    if units != 'normalized':
        raise ValueError('unknown units %r' % (units,))
    out = []
    for i, (lo, hi) in enumerate(_vla_ctrl_ranges()):
        span = (hi - lo) or 1.0
        frac = (float(state[i]) - lo) / span
        out.append(frac * 100.0 if i == 5 else frac * 200.0 - 100.0)
    return out


def _vla_assert_in_range(ctrl):
    """Fail loudly on an out-of-range target rather than clamping it.

    A clamp would hide a units mismatch as slightly-wrong motion. This is the
    one place the conversion can be wrong, so it is the one place that checks.
    """
    bad = []
    for i, ((lo, hi), v) in enumerate(zip(_vla_ctrl_ranges(), ctrl)):
        if not (lo - 1e-4 <= v <= hi + 1e-4):
            bad.append('%s=%.4f outside [%.4f, %.4f]' % (_SO101_JOINTS[i], v, lo, hi))
    if bad:
        raise ValueError('joint target out of ctrlrange: ' + '; '.join(bad)
                         + '. That is a units mismatch, not a near miss -- check '
                         + 'vla_profile() against the checkpoint config.')


def vla_observation_so101(size=None):
    """Build the observation an SO-101 checkpoint expects.

    State is the six joint positions, converted into the checkpoint's units.
    Images are captured at the profile's aspect ratio, which matters: the policy
    letterboxes with aspect preserved, so feeding a square frame to a 4:3-trained
    checkpoint changes both the padding and the apparent object scale.
    """
    prof = vla_profile()
    if not _vla_is_so101():
        raise RuntimeError('not an SO-101. Actuators: '
                           + ', '.join(a['name'] for a in _index()['actuators']))
    state = _vla_from_radians(_vla_joint_positions(), prof['units'])
    w, h = prof['capture'] if size is None else (size, size)
    images = {}
    for cam, key in prof['cameras']:
        url = camera_image(cam, w, h, 'jpeg')
        if not url:
            raise RuntimeError('camera %r produced no image' % (cam,))
        images[key] = url.split(',', 1)[1] if ',' in url else url
    return {'images': images, 'state': state}


async def vla_act_so101(prompt=None, size=None):
    """One SO-101 inference. Returns a chunk of 6-D joint targets."""
    prof = vla_profile()
    obs = vla_observation_so101(size=size)
    obs['prompt'] = prof['prompt'] if prompt is None else prompt
    res = await window.robospaceVlaAct(json.dumps(obs))
    actions = res.actions.to_py() if hasattr(res.actions, 'to_py') else res.actions
    return [[float(v) for v in a] for a in actions]


async def vla_control_loop_so101(prompt=None, duration=30.0, execute=10,
                                 size=None, verbose=True):
    """Drive the SO-101 with a VLA policy, in joint space.

        await vla_control_loop_so101()

    'execute' is 10, not the whole chunk, and that is the single most important
    number here. SmolVLA's own paper measures executing 50 actions before
    re-observing at 51.8% against 82.8% at 10 on LIBERO, and LeRobot #4614
    replicates it at p=2e-7. The 50-action default upstream is a latency choice,
    not an accuracy one.
    """
    prof = vla_profile()
    if prompt is None:
        prompt = prof['prompt']
    t_end = get_time() + duration
    steps = 0
    try:
        while get_time() < t_end:
            await yield_control()        # settle transforms before capturing
            chunk = await vla_act_so101(prompt, size=size)
            for action in chunk[:execute]:
                if get_time() >= t_end:
                    break
                ctrl = _vla_to_radians(action, prof['units'])
                _vla_assert_in_range(ctrl)
                set_control(ctrl)
                steps += 1
                await yield_control()
    finally:
        window.robospaceVlaCancel()
        if verbose:
            print('vla: %d actions, execute=%d, profile %s'
                  % (steps, execute, prof['name']))
    return {'steps': steps, 'execute': execute, 'profile': prof['name']}


# Which policy input each RoboSpace camera feeds.
#
# Name these explicitly. The server matches on name when it recognises one and
# otherwise falls back to positional order, and its declared order is
# (wrist_image, image) -- the reverse of ours. Sending our own names would take
# the positional path and put the external view in the wrist slot and the wrist
# view in the external slot, with no error anywhere: the policy would simply act
# on a world it cannot see, which reads as a bad adapter rather than a bad feed.
#
# LIBERO trained agentview -> image and eye-in-hand -> wrist_image.
_VLA_CAMERA_SLOTS = {
    'front_camera': 'image',
    'gripper_camera': 'wrist_image',
}


# ─── Meta-World ─────────────────────────────────────────────────────────────

_METAWORLD_TASKS = {
    19: 'Open a drawer',
    18: 'Push and close a drawer',
}

_METAWORLD_PROFILE = {
    # jadechoghari/smolvla_metaworld. One camera, and it is corner4, not the
    # corner2 that Meta-World documents as its demo view: rendering all seven
    # cameras against a real training frame gives corner4 under a vertical +
    # horizontal flip at 1.91/255 against 34.09 for the runner-up.
    #
    # That flip is NOT free here, which this comment used to claim. corner4's
    # camera is rolled, so MuJoCo renders it upside down and the board corrects
    # it in render_frame; captureImage's vertical flip only undoes WebGL's
    # bottom-to-top framebuffer order, not a camera roll. Scored against the
    # board's 8x8 luma grid, the raw capture is 56.0 off and rot180 is 25.9,
    # every other orientation 30.5 or worse. _mw_capture() applies it.
    'camera': 'corner4',
    'capture': (480, 480),
    'image_key': 'image',           # policy feature is observation.image
    'replan': 5,                    # the checkpoint declares n_action_steps=1
    'max_steps': 200,               # scripted demos finish in 75-93
}


async def load_metaworld(pack='metaworld_drawer'):
    """Load a Meta-World scene: a Sawyer arm driven by a welded mocap body.

        await load_metaworld()
        print(metaworld_state())

    3.4 MB, cached after the first run. Unlike load_robot(), the pack's own XML
    is the scene rather than a robot included into a generated floor -- it
    already has a worldbody of its own.
    """
    res = await window.robospaceLoadMetaworld(pack)
    if res is None:
        return None
    tasks = [t.to_py() if hasattr(t, 'to_py') else t for t in res.tasks]
    print('Loaded %s. Tasks:' % pack)
    for t in tasks:
        print('   %s  "%s"' % (t['id'], t['text']))
    return res


async def metaworld_reset(task=19, drawer_x=None):
    """Reset for a task: place the drawer and goal, then home the arm.

        await metaworld_reset(19)      # drawer shut, goal marker out front
        await metaworld_reset(18)      # drawer already open, goal at the frame

    The task argument is not cosmetic. Each Meta-World task places the drawer,
    places the *visible* goal marker, and sets the drawer's starting position,
    and the marker is rendered into the frame the policy consumes. Reset for the
    wrong task and the policy is looking at the wrong target; reset for none at
    all and "Push and close a drawer" starts with the drawer already shut.

    'drawer_x' pins the drawer's left-right position, which is otherwise drawn
    from U(-0.1, 0.1) as on the board -- pass a number to repeat an episode.
    """
    res = await window.robospaceMetaworldReset(task, drawer_x)
    return [float(v) for v in res.state]


async def metaworld_state():
    """[hand_x, hand_y, hand_z, gripper_gap] -- the 4-D policy input."""
    return [float(v) for v in await window.robospaceMetaworldState()]


async def _mw_capture():
    """The observation frame, oriented the way the board produces it.

    Every Meta-World capture goes through here rather than calling
    camera_image() directly, because the 180 degree correction is not optional:
    corner4's camera is rolled, the board undoes it with [::-1, ::-1], and a
    frame that skips the rotation is upside down to the policy. One helper so
    the observation, the selftest and the breakdown cannot disagree about it.
    """
    w, h = _METAWORLD_PROFILE['capture']
    url = camera_image(_METAWORLD_PROFILE['camera'], w, h, 'jpeg')
    if not url:
        raise RuntimeError('camera %r produced no image. Cameras: %s'
                           % (_METAWORLD_PROFILE['camera'], ', '.join(camera_names())))
    return await window.robospaceRotate180(url)


async def metaworld_observation(prompt):
    """One observation in the shape the board's /v1/act expects."""
    url = await _mw_capture()
    return {
        'images': {_METAWORLD_PROFILE['image_key']:
                   url.split(',', 1)[1] if ',' in url else url},
        'state': await metaworld_state(),
        'prompt': prompt,
    }


# The drawer position the board signature below was captured at. The comparison
# is only meaningful if both sides put the drawer in the same place, and
# metaworld_reset() otherwise draws it from U(-0.1, 0.1) as the board does.
_MW_SIGNATURE_DRAWER_X = 0.0274

# The board's own corner4 render at the home pose, reduced to an 8x8 luma grid.
# The browser renders with three.js and WebGL where the board uses MuJoCo's
# OSMesa rasteriser, and that is the one link in this pipeline that cannot be
# checked off-browser -- everything else is pinned by
# test/metaworld-parity.test.mjs (physics within 2.6 mm of the board's older MuJoCo) and bench/e2e_metaworld.py
# (8/8 with the sentence, 0/8 against it, over HTTP). A signature rather than a
# whole image because it travels in source and only has to catch gross mismatch:
# a missing floor, stripped materials rendering black, a wrong camera.
_MW_BOARD_SIGNATURE = [
    116.7, 101.2, 124.5, 125.0, 125.0, 125.0, 125.0, 125.0,
    118.2, 57.0, 86.9, 118.6, 123.0, 125.0, 125.0, 125.0,
    79.5, 102.3, 131.8, 96.7, 103.8, 178.5, 154.1, 130.8,
    94.5, 134.5, 103.8, 95.4, 76.6, 154.2, 181.3, 212.5,
    86.6, 102.1, 92.9, 102.1, 106.4, 121.0, 107.3, 139.1,
    64.3, 84.2, 96.1, 108.1, 106.4, 103.0, 102.0, 103.9,
    49.6, 50.6, 96.2, 94.0, 109.7, 108.8, 105.0, 101.0,
    57.9, 40.4, 61.3, 107.6, 98.1, 109.3, 107.5, 100.3,
]


async def metaworld_selftest(verbose=True):
    """Check every link of the VLA pipeline and say which one is broken.

        await load_metaworld()
        await metaworld_selftest()

    Five checks, in the order a failure would cascade: scene, camera, capture,
    renderer agreement with the board, and one real inference. The transport
    line between the last two is informational, not a check -- a standalone page
    reaching the board through a dev server proxy reports 'standalone' there and
    still passes the round trip, so only the round trip decides.
    """
    results = []

    def note(name, ok, detail=''):
        results.append((name, ok, detail))
        if verbose:
            print('  %s  %s%s' % ('PASS' if ok else 'FAIL', name,
                                  ('   ' + detail) if detail else ''))

    try:
        # model_info()'s bodies/joints/sites/cameras are lists of NAMES. Only
        # actuators, jointInfo and sensorInfo are lists of dicts -- indexing a
        # name with ['name'] raises "string indices must be integers".
        names = list(_index()['bodies'])
    except Exception as exc:
        note('Meta-World scene loaded', False, str(exc)); return results
    need = ['hand', 'rightclaw', 'leftclaw', 'mocap']
    note('Meta-World scene loaded', all(n in names for n in need),
         'missing ' + ', '.join(n for n in need if n not in names)
         if not all(n in names for n in need) else 'hand, claws and mocap present')

    cams = camera_names()
    cam = _METAWORLD_PROFILE['camera']
    note('corner4 camera present', cam in cams, 'cameras: ' + ', '.join(cams))
    if cam not in cams:
        return results

    # Pin the scene to the exact layout the board signature was captured at,
    # otherwise the renderer comparison below also measures a drawer that moved.
    await metaworld_reset(19, _MW_SIGNATURE_DRAWER_X)

    w, h = _METAWORLD_PROFILE['capture']
    url = await _mw_capture()
    note('camera capture works', bool(url),
         '%d KB jpeg at %dx%d' % (len(url) * 3 // 4 // 1024, w, h) if url else 'no image')
    if not url:
        return results

    # Renderer agreement. Decoded in the browser because there is no image
    # library here; an 8x8 luma grid is enough to catch a wrong camera or an
    # unlit scene, which is what this is for.
    try:
        sig = await window.robospaceLumaSignature(url)
        sig = [float(v) for v in sig]
        diff = [abs(a - b) for a, b in zip(sig, _MW_BOARD_SIGNATURE)]
        worst = max(diff)
        mean = sum(diff) / len(diff)
        note('renderer agrees with the board', mean < 25.0,
             'mean |diff| %.1f, worst %.1f of 255 over an 8x8 luma grid%s'
             % (mean, worst, '' if mean < 25.0 else '  <- the policy sees a different scene'))
        # A failing check that only reports its own magnitude makes the next step
        # a guess. Print the breakdown right here so one run carries everything
        # needed to tell orientation from lighting from geometry.
        if mean >= 25.0:
            _mw_render_breakdown(sig)
    except Exception as exc:
        note('renderer agrees with the board', False, 'could not compare: %s' % exc)

    # robospaceVlaStatus() returns a STRING, not an object -- 'ready',
    # 'standalone: ...' or 'not-connected: ...'. It only describes the parent
    # bridge, and a standalone page can still reach the board through a dev
    # server proxying /api/vla/act, so this is context rather than a verdict.
    # The round trip below is what actually decides.
    print('  ..    transport: %s' % str(window.robospaceVlaStatus()))

    try:
        obs = await metaworld_observation(_METAWORLD_TASKS[19])
        res = await window.robospaceVlaAct(json.dumps(obs))
        actions = res.actions.to_py() if hasattr(res.actions, 'to_py') else res.actions
        a0 = [float(v) for v in actions[0]]
        ok = len(a0) == 4 and all(v == v for v in a0)
        note('one inference round trip', ok,
             'chunk of %d, first action [%s]' % (len(actions), ', '.join('%.3f' % v for v in a0)))
    except Exception as exc:
        note('one inference round trip', False, str(exc))
        print('        (in the RoboSpace app this routes through the parent; '
              'standalone it needs a dev server proxying /api/vla/act)')

    if verbose:
        bad = [n for n, ok, _ in results if not ok]
        print('')
        print('  all checks passed -- run vla_metaworld(19) or vla_metaworld(18)'
              if not bad else '  broken: ' + ', '.join(bad))
    return results


def _mw_render_breakdown(sig):
    """Say WHICH part of the frame disagrees with the board, not just how much.

    Three very different faults produce the same aggregate: the image being
    oriented differently, the whole frame being uniformly brighter or darker,
    and a genuine localised difference in geometry or materials. Printed
    automatically whenever the selftest's renderer check fails, because an
    aggregate on its own sends you guessing -- measured against this board,
    orientation alone cannot exceed mean 40.0, so a larger number rules it out
    rather than leaving it open.
    """
    b = list(_MW_BOARD_SIGNATURE)
    rows = [sig[r * 8:(r + 1) * 8] for r in range(8)]

    def mad(v):
        return sum(abs(x - y) for x, y in zip(v, b)) / 64.0

    print('browser 8x8 luma:')
    for row in rows:
        print('   ' + ' '.join('%6.1f' % x for x in row))
    print('board 8x8 luma:')
    for r in range(8):
        print('   ' + ' '.join('%6.1f' % x for x in b[r * 8:(r + 1) * 8]))
    print('means: browser %.1f   board %.1f   offset %+.1f'
          % (sum(sig) / 64, sum(b) / 64, sum(sig) / 64 - sum(b) / 64))

    # Orientation. The board applies [::-1, ::-1] to MuJoCo's frame and this
    # renderer is supposed to come out already upright. If that assumption is
    # wrong, one of the three transforms below scores far under 'as-is'.
    for name, v in (('as-is', sig),
                    ('rot180', [x for row in reversed(rows) for x in reversed(row)]),
                    ('fliplr', [x for row in rows for x in reversed(row)]),
                    ('flipud', [x for row in reversed(rows) for x in row])):
        print('mean|diff| %-7s %5.1f' % (name, mad(v)))

    # A near-constant offset is lighting or exposure; a large residual after
    # removing it is geometry, materials or camera pose.
    off = sum(sig) / 64 - sum(b) / 64
    print('mean|diff| with that offset removed: %5.1f'
          % (sum(abs((x - off) - y) for x, y in zip(sig, b)) / 64))
    print('per-row mean|diff| (top to bottom): ' + ' '.join(
        '%.0f' % (sum(abs(sig[r * 8 + c] - b[r * 8 + c]) for c in range(8)) / 8.0)
        for r in range(8)))

    vis = window.robospaceVisualInfo()
    if vis is not None:
        v = vis.to_py() if hasattr(vis, 'to_py') else vis
        print('headlight: %s' % (v.get('headlight'),))
        print('nlight %s   lights %s' % (v.get('nlight'), v.get('lights')))
        print('scene.background, three.js floats: %s' % (v.get('background'),))


async def metaworld_render_report():
    """Run _mw_render_breakdown against a fresh capture.

        await load_metaworld()
        await metaworld_render_report()

    The selftest prints the same breakdown on failure, so this is only needed to
    re-check after a change without running the other four checks.
    """
    await metaworld_reset(19, _MW_SIGNATURE_DRAWER_X)
    url = await _mw_capture()
    sig = [float(v) for v in await window.robospaceLumaSignature(url)]
    _mw_render_breakdown(sig)
    return sig


async def metaworld_rehome(iters=20):
    """Walk the arm home without disturbing the task.

    Not a reset: every object keeps its position, so a policy that has wedged
    its gripper or driven the hand somewhere it never saw in training gets a
    fresh approach at the CURRENT state rather than a new episode.
    """
    res = await window.robospaceMetaworldRehome(iters)
    return [float(v) for v in res.after]


# Words that carry no task meaning, so 'can you please open the drawer' scores
# the same as 'open drawer'.
_MW_STOPWORDS = frozenset((
    'a', 'an', 'the', 'and', 'to', 'of', 'with', 'by', 'it', 'its', 'is', 'then',
    'please', 'can', 'you', 'now', 'robot', 'arm', 'up', 'down', 'again',
))

# Only folds forms that cannot change which task is meant. Deliberately does NOT
# map 'pull' to 'open': task 26 is 'Pull a handle up', so that synonym would be
# wrong the moment a second pack is loaded.
_MW_SYNONYMS = {
    'shut': 'close', 'closed': 'close', 'closing': 'close', 'shuts': 'close',
    'opened': 'open', 'opening': 'open', 'opens': 'open', 'out': 'open',
    'pushed': 'push', 'pushing': 'push', 'pushes': 'push',
    'turn': 'rotate', 'turning': 'rotate', 'turns': 'rotate', 'rotating': 'rotate',
    'pressing': 'press', 'presses': 'press', 'pulling': 'pull', 'pulls': 'pull',
    'drawers': 'drawer', 'doors': 'door', 'windows': 'window', 'faucets': 'faucet',
}


def _mw_words(text):
    """Content words: lowercased, punctuation dropped, light synonyms folded."""
    flat = ''.join(c if c.isalnum() else ' ' for c in str(text).lower())
    return frozenset(_MW_SYNONYMS.get(w, w) for w in flat.split()
                     if w not in _MW_STOPWORDS)


def metaworld_match(text, verbose=True):
    """Which task a sentence resolves to, and why -- without running anything.

        metaworld_match('shut the drawer')      -> 18

    Returns the task id, or None when the sentence does not pick one. Scored by
    Jaccard overlap on content words, which is enough here and, unlike an
    embedding, can be read off the printout and argued with.

    Two ways to decline rather than guess:

      * no overlap at all -- the sentence is about something else entirely.
      * no discriminator -- the sentence matches only words the candidates
        SHARE. 'the drawer' scores 0.50 against 'Open a drawer' purely because
        both contain 'drawer'; it expresses no preference between opening and
        closing it, and picking the higher score would invent an intention.
    """
    ids = sorted(_METAWORLD_TASKS)
    q = _mw_words(text)
    ranked = sorted(
        ((len(q & _mw_words(_METAWORLD_TASKS[i]))
          / max(1, len(q | _mw_words(_METAWORLD_TASKS[i]))), i) for i in ids),
        key=lambda pair: (-pair[0], pair[1]))
    best_score, best = ranked[0]

    shared = frozenset()
    for i in ids:
        if i != best:
            shared = shared | _mw_words(_METAWORLD_TASKS[i])
    unique_to_best = _mw_words(_METAWORLD_TASKS[best]) - shared

    reason = 'ok'
    if best_score == 0.0:
        best, reason = None, 'nothing in that sentence matches any loaded task'
    elif unique_to_best and not (q & unique_to_best):
        best, reason = None, ('that sentence only uses words the loaded tasks '
                              'share, so it does not choose between them')

    if verbose:
        for score, i in ranked:
            print('  %5.2f  %2d  %s' % (score, i, _METAWORLD_TASKS[i]))
        print('  -> %s' % (reason if best is None else
                           '%d  %s' % (best, _METAWORLD_TASKS[best])))
    return best


def _mw_resolve(text, verbose=True):
    """metaworld_match, but raising with the options rather than returning None."""
    tid = metaworld_match(text, verbose=False)
    if tid is None:
        metaworld_match(text, verbose=True)
        raise ValueError(
            'could not tell which task %r means. Loaded tasks:\\n%s'
            % (text, '\\n'.join('    %2d  %s' % (i, _METAWORLD_TASKS[i])
                                for i in sorted(_METAWORLD_TASKS))))
    return tid


async def vla_metaworld(task=19, steps=None, replan=None, prompt=None,
                        drawer_x=None, recover=True, stall_steps=40,
                        max_recoveries=3, verbose=True, verbatim=False):
    """Drive the Meta-World Sawyer with the VLA policy on the board.

        await load_metaworld()
        await vla_metaworld('open the drawer')     # plain language
        await vla_metaworld('shut the drawer')     # same scene, opposite result
        await vla_metaworld(19)                    # or the task id directly

    LANGUAGE INPUT resolves to one of the loaded tasks through
    metaworld_match(), and then, by default, sends that task's TRAINING
    sentence rather than your words. That substitution is the whole point, not
    a shortcut: these checkpoints are measured as verbatim-sensitive, with
    paraphrase costing 22-52 points (LIBERO-Para) and SmolVLA among the most
    brittle of the models tested. So 'shut the drawer' selects task 18 and the
    policy is told 'Push and close a drawer', and the line printed below says
    so rather than leaving you to wonder which sentence was sent.

    Pass verbatim=True to send your own words instead. That is the interesting
    experiment and it is flagged off-distribution when you run it.

    The two tasks share one MJCF, so the scene is identical and only the
    sentence differs. Measured on the board over this same HTTP path: 8/8 with
    the matching sentence and 0/8 with the other, Fisher p = 0.000155. Pass
    'prompt' to try your own, which is the interesting thing to do and is
    flagged below as off-distribution.

    RECOVERY. A VLA has no notion of being stuck: it maps the current image to
    an action, and if the arm has wedged itself somewhere outside the training
    distribution it will keep emitting confident actions that do nothing until
    the horizon runs out. So the loop watches progress -- hand movement and the
    task joint together, because a policy pressing a drawer shut moves the hand
    very little while making real progress -- and when nothing has changed for
    'stall_steps' it walks the arm home and lets the policy try again from a
    pose it does recognise. Objects are left exactly where they are, so this
    resumes the episode rather than restarting it. Set recover=False to see the
    unassisted behaviour.
    """
    spoken = task if isinstance(task, str) else None
    if spoken is not None:
        task = _mw_resolve(spoken, verbose=verbose)
    if task not in _METAWORLD_TASKS:
        raise ValueError('unknown task %r. Have: %s'
                         % (task, ', '.join(str(k) for k in sorted(_METAWORLD_TASKS))))
    # The scene is reset for 'task'; only the sentence follows 'prompt'. That is
    # what makes a swapped prompt a controlled comparison rather than a
    # different setup.
    text = _METAWORLD_TASKS[task] if prompt is None else prompt
    if prompt is None and spoken is not None and verbatim:
        text = spoken
    # Derived from the sentence actually being sent, so verbatim=True and an
    # explicit prompt= are both reported honestly.
    off_distribution = text not in _METAWORLD_TASKS.values()
    if verbose and spoken is not None:
        if text == spoken:
            print('heard %r -> task %d, sending your words verbatim' % (spoken, task))
        else:
            print('heard %r -> task %d, sending %r' % (spoken, task, text))
    steps = _METAWORLD_PROFILE['max_steps'] if steps is None else int(steps)
    replan = _METAWORLD_PROFILE['replan'] if replan is None else int(replan)

    await metaworld_reset(task, drawer_x)
    if verbose:
        print('task %d: "%s"%s' % (task, text,
              '   <- your own sentence, not a training string' if off_distribution else ''))

    # A ring of recent samples, compared against the one from stall_steps ago.
    # That catches WANDERING, which is the failure that actually happens: the
    # policy keeps emitting large actions and the hand keeps moving, it just
    # orbits a point instead of converging. A since-last-movement counter never
    # fires on that -- measured on the board, it recovered zero times in five
    # episodes while every one of them failed.
    from collections import deque

    async def _sample():
        p = await window.robospaceMetaworldProgress()
        return ([float(v) for v in p.hand], float(p.task))

    history = deque(maxlen=stall_steps + 1)
    history.append(await _sample())
    recoveries, queue, chunks, done = 0, [], 0, 0
    succeeded, success_step = False, None
    t0 = window.performance.now()

    for i in range(steps):
        if not queue:
            obs = await metaworld_observation(text)
            res = await window.robospaceVlaAct(json.dumps(obs))
            actions = res.actions.to_py() if hasattr(res.actions, 'to_py') else res.actions
            queue = [[float(v) for v in a] for a in actions][:replan]
            chunks += 1
            if verbose and chunks == 1:
                print('  first chunk in %.2fs' % ((window.performance.now() - t0) / 1000.0))
        a = queue.pop(0)
        # Positional floats, not a list: see robospaceMetaworldAct in main.js.
        window.robospaceMetaworldAct(float(a[0]), float(a[1]), float(a[2]), float(a[3]))
        done = i + 1

        # Success is momentary -- about one frame in 88 in the scripted demos --
        # so it has to be tested every step, not at the end.
        verdict = await window.robospaceMetaworldSuccess(task)
        if verdict.ok and not succeeded:
            succeeded, success_step = True, done
            if verbose:
                print('  SUCCESS at step %d  (task joint %+.4f)' % (done, float(verdict.slide)))
            break

        now = await _sample()
        history.append(now)
        if recover and len(history) > stall_steps:
            then = history[0]
            net = max(max(abs(now[0][k] - then[0][k]) for k in range(3)),
                      abs(now[1] - then[1]))
            if net < 0.02:
                if recoveries >= max_recoveries:
                    if verbose:
                        print('  stalled again after %d recoveries; stopping at step %d'
                              % (recoveries, done))
                    break
                recoveries += 1
                if verbose:
                    print('  moved %.3f m in %d steps -- walking the arm home '
                          '(recovery %d of %d), task joint %+.4f'
                          % (net, stall_steps, recoveries, max_recoveries, now[1]))
                await metaworld_rehome()
                queue = []                  # the old chunk was computed elsewhere
                history.clear()
                history.append(await _sample())

    wall = (window.performance.now() - t0) / 1000.0
    st = await metaworld_state()
    verdict = await window.robospaceMetaworldSuccess(task)
    if verbose:
        print('')
        print('  %s   task %d: "%s"'
              % ('SUCCESS' if succeeded else 'FAILED ', task, text))
        if succeeded:
            print('    reached at step %d of %d' % (success_step, steps))
        else:
            print('    ran %d steps without reaching the goal (task joint %+.4f)'
                  % (done, float(verdict.slide) if verdict.slide is not None else float('nan')))
        print('    %d inferences, %d recoveries, %.1fs, %.0f ms/chunk'
              % (chunks, recoveries, wall, 1000.0 * wall / max(chunks, 1)))
        if off_distribution:
            print('    the sentence was your own, not one this policy was trained on')
    return {'task': task, 'prompt': text, 'success': succeeded,
            'success_step': success_step, 'steps': done, 'chunks': chunks,
            'recoveries': recoveries, 'seconds': wall, 'state': st,
            'task_joint': float(verdict.slide) if verdict.slide is not None else None,
            'off_distribution': off_distribution}


def vla_observation(cameras=('front_camera', 'gripper_camera'), size=256):
    """Build the observation dict the VLA server expects.

    State is [eef_pos(3), eef_axis_angle(3), gripper_qpos(2)] -- verified against
    the checkpoint's training data, not guessed.

    Capture happens after the caller has yielded a frame. camera_image() updates
    the three.js camera from MuJoCo but does not re-sync body transforms, so a
    capture taken mid-burst renders stale geometry.
    """
    pose = robot.get_ee_pose()
    grip = _vla_gripper_qpos()
    state = [float(v) for v in pose['pos']] + _vla_axisangle(pose['quat']) + grip
    images = {}
    for cam in cameras:
        url = camera_image(cam, size, size, 'jpeg')
        if not url:
            raise RuntimeError("camera %r produced no image" % (cam,))
        slot = _VLA_CAMERA_SLOTS.get(cam, cam)
        images[slot] = url.split(',', 1)[1] if ',' in url else url
    return {'images': images, 'state': state}


def _vla_gripper_qpos():
    """Two finger positions, or a symmetric pair synthesised from one.

    Read jointInfo, not joints: model_info()['joints'] is a list of names,
    and only jointInfo carries qposadr.
    """
    idx = _index()
    for j in idx['jointInfo']:
        if 'finger' in j['name'] and j.get('qposadr') is not None:
            qpos = get_qpos()
            a = float(qpos[j['qposadr']])
            nxt = j['qposadr'] + 1
            b = float(qpos[nxt]) if nxt < len(qpos) else -a
            return [a, b]
    return [0.0, 0.0]


async def load_task_scene(task='so101_pick_cube'):
    """Load a teacher task's scene, block and cameras. Must be awaited.

        await load_task_scene('so101_pick_cube')

    load_robot() is not enough for the VLA path: it stands the arm on a bare
    floor, so there is no block to pick and no declared cameras -- only the
    Panda-scale synthesised ones. This loads the same XML the task templates and
    vla_benchmark use, so a hand test and a scored run see the same world.
    """
    res = await window.robospaceLoadTaskScene(task)
    print('loaded %s on %s' % (task, res.robot))
    print('  task text: %s' % (res.description,))
    print('  cameras  : %s' % (camera_names(),))
    return res


def vla_ready():
    """Check the inference path before spending episodes on it.

        vla_ready()

    Reports the transport, the robot and the active checkpoint profile, because
    all three have to line up and each fails differently.
    """
    status = window.robospaceVlaStatus()
    print('vla: transport ' + status)
    ok = status == 'ready'

    try:
        acts = [a['name'] for a in _index()['actuators']]
    except Exception as e:
        print('vla: robot     no model loaded (%s)' % (e,))
        return False

    if _vla_is_so101():
        prof = vla_profile()
        cams = camera_names()
        want = [c for c, _ in prof['cameras']]
        missing = [c for c in want if c not in cams]
        print('vla: robot     SO-101 (6 joints, radians)')
        print('vla: profile   %s  units=%s  capture=%dx%d'
              % (prof['name'], prof['units'], prof['capture'][0], prof['capture'][1]))
        print('vla: cameras   %s -> %s' % (want, [k for _, k in prof['cameras']]))
        if missing:
            # captureImage silently substitutes the wrist view for an unknown
            # name, so a missing camera feeds the policy duplicate frames rather
            # than raising. SEVO measured one misplaced camera taking SmolVLA
            # from 79% to 12%.
            print('vla: MISSING   %s -- available: %s' % (missing, cams))
            ok = False
    else:
        print('vla: robot     NOT an SO-101 -- VLA control is SO-101 only.')
        print('vla:           actuators: %s' % (', '.join(acts),))
        ok = False

    return ok


async def vla_act(prompt, cameras=('front_camera', 'gripper_camera'), size=256):
    """One inference. Returns a list of action vectors (a chunk), or raises."""
    obs = vla_observation(cameras, size)
    obs['prompt'] = prompt
    res = await window.robospaceVlaAct(json.dumps(obs))
    actions = res.actions.to_py() if hasattr(res.actions, 'to_py') else res.actions
    return [[float(v) for v in a] for a in actions]


async def vla_control_loop(prompt, duration=30.0, execute=25,
                           cameras=('front_camera', 'gripper_camera'),
                           size=256, pos_gain=1.0, verbose=True):
    """Drive the robot with a vision-language-action policy.

        await vla_control_loop("pick up the red block")

    The policy returns a chunk of 50 actions per inference. 'execute' says how
    many of them to run before asking again -- executing the whole chunk is
    cheapest, replanning sooner reacts better to what actually happened.

    (Note: no backticks anywhere in this prelude -- it lives inside a JS
    template literal and one would end it.)

    ADAPTER, and the part most likely to need tuning: the policy emits
    end-effector *deltas* (dx, dy, dz, droll, dpitch, dyaw, gripper), because it
    was trained under operational-space control. This simulator drives joint
    position targets. Each action is therefore integrated onto the current
    end-effector pose and converted with ik_solve(). That is a different plant
    from the one the policy learned on, so treat the transfer as something to
    measure rather than assume.

    IK failures are counted, not hidden -- a silent failure here looks exactly
    like a policy that cannot do the task.
    """
    t_end = get_time() + duration
    ik_fail = 0
    steps = 0
    try:
        while get_time() < t_end:
            await yield_control()          # settle transforms before capturing
            chunk = await vla_act(prompt, cameras, size)
            for action in chunk[:execute]:
                if get_time() >= t_end:
                    break
                pose = robot.get_ee_pose()
                target_pos = [float(pose['pos'][i]) + pos_gain * float(action[i])
                              for i in range(3)]
                rot = _vla_axisangle(pose['quat'])
                target_rot = [rot[i] + float(action[3 + i]) for i in range(3)]
                sol = ik_solve(robot.arm.target_frame, pos=target_pos,
                               quat=_vla_quat_from_axisangle(target_rot))
                if sol and sol.get('success'):
                    move_joints_immediate(sol['joints'])
                else:
                    ik_fail += 1
                if len(action) > 6:
                    _vla_set_gripper_raw(float(action[6]))
                steps += 1
                await yield_control()
    finally:
        window.robospaceVlaCancel()
        if verbose:
            print("vla: %d actions, %d IK failures (%.0f%%)"
                  % (steps, ik_fail, 100.0 * ik_fail / max(1, steps)))
    return {'steps': steps, 'ik_failures': ik_fail}


def move_joints_immediate(joints):
    """Write joint targets straight to ctrl -- no ramp, no stepping.

    move_joints() ramps over seconds and steps the sim itself, which would fight
    a control loop that is already yielding frames of its own.
    """
    for name, value in dict(joints).items():
        try:
            set_actuator(name, float(value))
        except Exception:
            pass


def _vla_set_gripper_raw(value01):
    """Map the policy's [0,1] gripper onto this robot's actuator range.

    Addressed by name rather than through set_gripper(), whose "the actuator
    with no joint transmission" heuristic breaks on any model with zero or two
    such actuators. Panda's actuator8 is 0..255 with 255 = open.
    """
    acts = _index()['actuators']
    for i, a in enumerate(acts):
        if a['joint'] is None or 'gripper' in (a['name'] or '').lower():
            lo, hi = (a['ctrlrange'] or (0.0, 1.0))
            v = max(0.0, min(1.0, value01))
            set_actuator(i, lo + v * (hi - lo))
            return


async def vla_benchmark(task='panda_pick_cube', episodes=10, duration=30.0, execute=25):
    """Score the VLA policy over N episodes and print a confidence interval.

        res = await vla_benchmark('panda_pick_cube', episodes=10)

    Reuses the teacher task's scene, domain randomisation and success check, so
    the result is directly comparable to the scripted teacher on that same task.

    Read the interval, not the rate. Ten episodes is a small sample -- 7/10 has a
    95% interval of roughly 40-89%, which is wide enough that a few points
    either way mean nothing.

    'ik_failure_rate' is a property of the adapter, not the policy: it counts
    poses the policy asked for that inverse kinematics could not reach. A high
    value means the harness is the bottleneck.
    """
    # Positional primitives only. Marshalling a dict across the Pyodide boundary
    # would need a dict_converter, and nothing else in this prelude does that.
    res = await window.robospaceVlaBenchmark(task, episodes, duration, execute)
    print("%s: %d/%d = %.0f%%  [95%% CI %.0f%%-%.0f%%]  IK failures %.0f%%  %.0fs"
          % (res.taskKey, res.successes, res.trials, 100 * res.rate,
             100 * res.ci_lo, 100 * res.ci_hi, 100 * res.ikFailureRate, res.wallSeconds))
    return res


async def control_loop(fn, duration=None, hz=None):
    """Call fn(t) every frame, where t is seconds since the loop started.

        async def policy(t):
            set_control(clamp_control([0.3 * math.sin(2 * t)] * get_num_actuators()))

        await control_loop(policy, duration=10)

    fn may be a plain function or a coroutine. Pass hz to call it at a fixed rate
    instead of every frame; the loop still yields each frame either way, so the
    simulation keeps running smoothly between calls.
    """
    t0 = get_time()
    interval = None if not hz else 1.0 / hz
    last_call = None
    stalled_since = None
    warned = False
    while True:
        t = get_time() - t0
        if duration is not None and t >= duration:
            return
        if interval is None or last_call is None or (t - last_call) >= interval:
            result = fn(t)
            if inspect.isawaitable(result):
                await result
            last_call = t
        # duration is measured in SIMULATION time, which does not advance while paused,
        # so say so rather than appearing to hang. Switching to wall clock instead would
        # make the trajectory depend on frame rate, which is worse.
        wall = window.performance.now() / 1000.0
        if stalled_since is None or t > 0:
            stalled_since = wall
        if not warned and is_paused() and wall - stalled_since > 1.0:
            warned = True
            print('  simulation is paused -- press Space or the play button to resume')
        await yield_control()

# Helper functions to interact with MuJoCo
def get_num_actuators():
    """Get number of actuators"""
    return window.getNumActuators()

def get_actuator_names():
    """Get list of actuator names"""
    return window.getActuatorNames().to_py()

def get_actuator_ranges():
    """Get actuator control ranges"""
    ranges = window.getActuatorRanges().to_py()
    return [(r[0], r[1]) for r in ranges]

def set_control(ctrl):
    """Set control values for all actuators"""
    if isinstance(ctrl, np.ndarray):
        ctrl = ctrl.tolist()
    # Explicitly convert to a JS Array — Pyodide 0.23 otherwise wraps
    # Python lists as PyProxy, which the JS bridge can't index directly.
    window.setControl(to_js(ctrl))

def get_control():
    """Get current control values"""
    return window.getControl().to_py()

def reset():
    """Reset to where the scene started and zero the clock.

    "Where it started" is the robot in its home pose, standing on its support and
    settled, exactly as it appeared when the scene loaded. It is not MuJoCo's qpos0:
    registry robots have their keyframe removed at load time, and qpos0 can leave a
    mobile robot floating a metre above the floor. reset_keyframe(k) still applies a
    keyframe your own scene declares.
    """
    window.resetSimulation()

def step(n=1):
    """Step the simulation forward n times. Returns the number of steps taken.

    Note this steps *in addition to* the render loop, which is already stepping to
    keep up with wall clock. For timed control, prefer awaiting yield_control() in a
    loop and reading get_time().
    """
    return window.stepSimulation(n)

def get_time():
    """Simulation time in seconds.

    This is real simulation time -- steps x timestep -- and it resets with reset()
    and with each scene load. It does not advance while the simulation is paused.
    """
    return window.getSimTime()

def get_steps():
    """Number of physics steps taken since the last reset or scene load."""
    return window.getSimSteps()

def dt():
    """The model's integration timestep, in seconds."""
    return window.getTimestep()

def is_paused():
    """True when the simulation is paused (press Space, or the pause button).

    Worth checking in a timed loop: get_time() does not advance while paused, so a
    loop conditioned on elapsed simulation time never finishes.

    NOTE TO EDITORS: no backticks anywhere in this string. Everything from the
    triple-quote after runPythonAsync( down to the closing one lives inside a JS
    template literal, so one raw backtick ends the literal and the whole module
    becomes a syntax error -- with a stack trace pointing at an unrelated function.
    """
    return bool(window.isPaused())

def get_qpos():
    """Get joint positions"""
    return np.array(window.getQpos().to_py())

def get_qvel():
    """Get joint velocities"""
    return np.array(window.getQvel().to_py())

def print_info():
    """Print system information"""
    n = get_num_actuators()
    names = get_actuator_names()
    ranges = get_actuator_ranges()
    
    print(f"\\nSystem Information:")
    print(f"  Number of actuators: {n}")
    print(f"\\nActuators:")
    for i in range(n):
        name = names[i] if i < len(names) else f"actuator_{i}"
        r = ranges[i] if i < len(ranges) else (-1, 1)
        print(f"  [{i:2d}] {name:20s} | Range: [{r[0]:6.2f}, {r[1]:6.2f}]")

# Camera functions
# ─── model introspection ────────────────────────────────────────────────────
# Cached on the model epoch, which changes on every scene load. Without a cache each
# lookup would re-decode the whole name buffer and cross the JS boundary again.

_model_index = None

def model_info(refresh=False):
    """The whole model index as a dict: names, joint table, actuator table, sensors.

    Keys: nq nv nu nbody njnt ngeom nsite ncam nsensor nkey timestep,
    bodies joints sites geoms cameras sensors (lists of names),
    actuators (name, joint, ctrlrange, qposadr, dofadr),
    jointInfo (name, type, typeName, limited, range, qposadr, dofadr, nqpos, ndof),
    sensorInfo (name, adr, dim, type).

    Use the named helpers below in preference; this is the escape hatch.
    """
    global _model_index
    raw = window.getModelIndex()
    if raw is None:
        return None
    index = raw.to_py()
    if refresh or _model_index is None or _model_index.get('epoch') != index.get('epoch'):
        _model_index = index
    return _model_index

def _index():
    info = model_info()
    if info is None:
        raise RuntimeError('No model is loaded yet.')
    return info

def _lookup(kind, key, entries, names):
    """Resolve a name or an integer index, or raise listing what does exist.

    The listing is the point: 'no site named "gripper". Available: attachment_site'
    replaces most of what a user currently learns by trial and error.
    """
    if isinstance(key, int) and not isinstance(key, bool):
        if 0 <= key < len(entries):
            return entries[key]
        raise ValueError(f'{kind} index {key} is out of range (0..{len(entries) - 1}).')
    for entry, name in zip(entries, names):
        if name == key:
            return entry
    listing = ', '.join(names) if names else '(none)'
    raise ValueError(f'no {kind} named {key!r}. Available: {listing}')

def actuator_names():
    """Names of the actuators, in ctrl order."""
    return [a['name'] for a in _index()['actuators']]

def joint_names():
    """Names of the joints, in model order."""
    return list(_index()['joints'])

def body_names():
    """Names of the bodies. Index 0 is always 'world'."""
    return list(_index()['bodies'])

def site_names():
    """Names of the sites. Sites are the usual way to mark a tool tip or a grasp point."""
    return list(_index()['sites'])

def geom_names():
    """Names of the geoms."""
    return list(_index()['geoms'])

def joint_info(joint):
    """Everything about one joint: type, limits, and where it lives in qpos/qvel."""
    info = _index()
    return _lookup('joint', joint, info['jointInfo'], info['joints'])

def joint_limits(joint):
    """(low, high) for a limited joint, or None when it is unlimited."""
    rng = joint_info(joint)['range']
    return tuple(rng) if rng else None

def joint_qpos_index(joint):
    """Index of this joint's first value in get_qpos().

    A free joint occupies 7 slots and a ball joint 4, so joint number and qpos index
    are not the same thing on any model with a floating base.
    """
    return joint_info(joint)['qposadr']

def actuator_info(actuator):
    """Name, driven joint, control range and qpos/dof addresses for one actuator."""
    info = _index()
    return _lookup('actuator', actuator, info['actuators'], [a['name'] for a in info['actuators']])

def actuator_joint(actuator):
    """Name of the joint this actuator drives, or None if it drives something else
    (a tendon, a site, ...)."""
    return actuator_info(actuator)['joint']

def actuator_range(actuator):
    """(low, high) control range, or None when the actuator is unlimited.

    Differs from get_actuator_ranges(), which fabricates (-1, 1) for unlimited
    actuators; that value is not real and should not be clamped against.
    """
    rng = actuator_info(actuator)['ctrlrange']
    return tuple(rng) if rng else None

def actuator_qpos_index(actuator):
    """Index in get_qpos() of the joint this actuator drives, or None.

    This is the correct way to pair an actuator with its measured position. Indexing
    qpos by actuator number happens to work on a 6-joint arm and is wrong the moment
    the model has a floating base or a gripper.
    """
    return actuator_info(actuator)['qposadr']

def sensors():
    """All sensors as {name: value}, each already sliced to its own width."""
    out = {}
    for s in window.getSensors().to_py():
        value = s['value']
        out[s['name']] = value[0] if s['dim'] == 1 else np.array(value)
    return out

def sensor(name):
    """One sensor's value: a float when it is scalar, else a numpy array.

    Sliced by sensor_adr/sensor_dim, so a framepos (3 values) or framequat (4) comes
    back whole rather than as a single misaligned number.
    """
    found = sensors()
    if name not in found:
        listing = ', '.join(found.keys()) if found else '(none)'
        raise ValueError(f'no sensor named {name!r}. Available: {listing}')
    return found[name]

def print_model():
    """Print the model: actuators with their joints and limits, then joints and sites."""
    info = _index()
    print("")
    print(f"nq={info['nq']} nv={info['nv']} nu={info['nu']} nbody={info['nbody']} "
          f"njnt={info['njnt']} nsite={info['nsite']} nsensor={info['nsensor']} "
          f"timestep={info['timestep']}")
    print("")
    print("actuators (index: name -> joint, ctrl range):")
    for i, a in enumerate(info['actuators']):
        rng = f"[{a['ctrlrange'][0]:.4g}, {a['ctrlrange'][1]:.4g}]" if a['ctrlrange'] else 'unlimited'
        print(f"  {i}: {a['name']} -> {a['joint'] or '(not a joint)'}, {rng}")
    print("")
    print("joints (qpos index: name, type, range):")
    for j in info['jointInfo']:
        rng = f"[{j['range'][0]:.4g}, {j['range'][1]:.4g}]" if j['range'] else 'unlimited'
        print(f"  {j['qposadr']}: {j['name']}, {j['typeName']}, {rng}")
    if info['sites']:
        print("")
        print("sites: " + ', '.join(info['sites']))
    if info['sensors']:
        print("")
        print("sensors: " + ', '.join(f"{s['name']}(dim {s['dim']})" for s in info['sensorInfo']))

# ─── task space ─────────────────────────────────────────────────────────────
# Everything here is in RAW MuJoCo coordinates: Z-up, metres, the same frame the scene
# XML is written in. The renderer swizzles to Y-up internally; that never leaks here.

def frame(kind, name):
    """World pose of a body, site, geom or camera.

    Returns {'pos': [x, y, z], 'quat': [w, x, y, z], 'mat': [9 row-major]}.
    'kind' is 'body', 'site', 'geom' or 'camera'; 'name' may be a name or an index.
    """
    info = _index()
    listing = {'body': info['bodies'], 'site': info['sites'],
               'geom': info['geoms'], 'camera': info['cameras']}
    if kind not in listing:
        raise ValueError(f"kind must be 'body', 'site', 'geom' or 'camera', not {kind!r}")
    names = listing[kind]
    if isinstance(name, int) and not isinstance(name, bool):
        idx = name
        if not (0 <= idx < len(names)):
            raise ValueError(f'{kind} index {idx} is out of range (0..{len(names) - 1}).')
    else:
        if name not in names:
            available = ', '.join(names) if names else '(none)'
            raise ValueError(f'no {kind} named {name!r}. Available: {available}')
        idx = names.index(name)
    pose = window.getFramePose(kind, idx)
    if pose is None:
        raise RuntimeError(f'could not read the pose of {kind} {name!r}.')
    out = pose.to_py()
    return {'pos': np.array(out['pos']), 'quat': np.array(out['quat']), 'mat': np.array(out['mat'])}

def site_pos(site):
    """World position of a site. Sites are how a scene marks a tool tip or grasp point."""
    return frame('site', site)['pos']

def site_quat(site):
    """World orientation of a site as [w, x, y, z].

    Derived from site_xmat, because MuJoCo stores no site_xquat.
    """
    return frame('site', site)['quat']

def site_mat(site):
    """World orientation of a site as a 3x3 row-major matrix (9 values)."""
    return frame('site', site)['mat']

def body_pos(body):
    """World position of a body's frame origin."""
    return frame('body', body)['pos']

def body_quat(body):
    """World orientation of a body as [w, x, y, z]."""
    return frame('body', body)['quat']

def geom_pos(geom):
    """World position of a geom."""
    return frame('geom', geom)['pos']

def com(body='world'):
    """Centre of mass of a body's subtree. Defaults to the whole model."""
    names = _index()['bodies']
    idx = body if isinstance(body, int) and not isinstance(body, bool) else (
        names.index(body) if body in names else None)
    if idx is None:
        raise ValueError(f'no body named {body!r}. Available: ' + ', '.join(names))
    value = window.getSubtreeCom(idx)
    if value is None:
        raise RuntimeError('could not read the centre of mass.')
    return np.array(value.to_py())

def axis(kind, name, which=2):
    """One axis of a frame, in world coordinates. which: 0=x, 1=y, 2=z.

    axis('site', 'attachment_site', 2) is the direction the tool points.
    """
    m = frame(kind, name)['mat']
    return np.array([m[which], m[3 + which], m[6 + which]])

# ─── writing state ──────────────────────────────────────────────────────────
# These teleport the model. They are for setting up and for analysis; control goes
# through set_control(), which the physics actually follows.

def set_qpos(q):
    """Write joint positions and recompute derived quantities. Teleports the model."""
    if isinstance(q, np.ndarray):
        q = q.tolist()
    return window.setQpos(to_js(list(q)))

def set_qvel(v):
    """Write joint velocities and recompute derived quantities."""
    if isinstance(v, np.ndarray):
        v = v.tolist()
    return window.setQvel(to_js(list(v)))

def get_joint(joint):
    """This joint's slice of qpos: a float for a hinge or slide, an array otherwise."""
    j = joint_info(joint)
    q = get_qpos()
    values = q[j['qposadr']:j['qposadr'] + j['nqpos']]
    return float(values[0]) if j['nqpos'] == 1 else values

def set_joint(joint, value):
    """Write one joint's position, leaving every other joint alone. Teleports it."""
    j = joint_info(joint)
    q = get_qpos()
    values = [value] if np.isscalar(value) else list(value)
    if len(values) != j['nqpos']:
        raise ValueError(f"joint {j['name']!r} is a {j['typeName']} joint and needs "
                         f"{j['nqpos']} value(s), got {len(values)}.")
    for k, v in enumerate(values):
        q[j['qposadr'] + k] = v
    return set_qpos(q)

def forward():
    """Run the full forward dynamics without integrating. Updates poses and sensors."""
    window.mjForward()

def kinematics():
    """Update body/site/geom poses only. Much cheaper than forward(); use it when
    probing poses for many candidate configurations."""
    window.mjKinematics()

def reset_keyframe(k=0):
    """Reset to keyframe k, including its recorded time.

    Note registry robots have their <keyframe> stripped at load time (it aborts
    mj_makeData once a scene adds any joint), so this applies to keyframes your own
    scene declares.
    """
    if not window.resetKeyframe(k):
        raise ValueError(f'no keyframe {k} in this model (nkey={_index()["nkey"]}).')

# ─── orientation helpers ────────────────────────────────────────────────────
# Quaternions are [w, x, y, z], MuJoCo's order.

def quat_mul(a, b):
    """Hamilton product. quat_mul(a, b) applies b first, then a."""
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return np.array([
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    ])

def quat_conj(q):
    """Conjugate, i.e. the inverse rotation for a unit quaternion."""
    return np.array([q[0], -q[1], -q[2], -q[3]])

def quat_from_axis_angle(ax, angle):
    """Quaternion for a rotation of 'angle' radians about 'ax'. 'ax' need not be unit."""
    a = np.array(ax, dtype=float)
    n = np.linalg.norm(a)
    if n == 0:
        return np.array([1.0, 0.0, 0.0, 0.0])
    s = math.sin(angle / 2) / n
    return np.array([math.cos(angle / 2), a[0] * s, a[1] * s, a[2] * s])

def quat_angle(a, b):
    """Smallest angle in radians between two orientations."""
    d = quat_mul(b, quat_conj(a))
    w = min(1.0, abs(float(d[0])))
    return 2 * math.acos(w)

def tool_down(yaw=0.0):
    """Orientation whose z-axis points straight down, rotated by yaw about world Z.

    This is what almost every top-down pick wants. For an axis-aligned box, yaw=0
    closes a Panda's fingers along world Y.
    """
    return quat_mul(quat_from_axis_angle([0, 0, 1], yaw), np.array([0.0, 0.0, 1.0, 0.0]))

# ─── inverse kinematics ─────────────────────────────────────────────────────

def ik_solve(target, pos=None, quat=None, joints=None, seed=None,
             pos_weight=1.0, rot_weight=0.5, restarts=16, max_iters=60,
             max_ms=50.0, pos_tol=1e-4, rot_tol=1e-3, respect_limits=True):
    """Find joint values that put a frame at a pose. Does not move the robot.

        r = ik_solve('attachment_site', pos=[0.5, 0, 0.2], quat=tool_down())
        print(r['success'], r['pos_err'], r['ms'])

    'target' is a site name, or 'body:name' / 'geom:name' to aim at one of those
    instead. Give 'pos', 'quat', or both -- omitting one leaves that axis free, so
    "reach this point, any orientation" is a natural 3-DoF request rather than a hack.

    Returns a dict: success, reason, qpos (the full vector), joints ({name: value}),
    pos_err, rot_err, iters, seeds_tried, ms.

    Solves against the joints an actuator can actually drive, so the answer is always
    commandable. Synchronous and side-effect free: qpos and qvel are restored before it
    returns, so nothing you are looking at moves.
    """
    kind = 'site'
    name = target
    if isinstance(target, str) and ':' in target:
        kind, name = target.split(':', 1)

    info = _index()
    listing = {'site': info['sites'], 'body': info['bodies'], 'geom': info['geoms']}
    if kind not in listing:
        raise ValueError(f"target must be a site, or 'body:name' / 'geom:name', not {kind!r}")
    names = listing[kind]
    if isinstance(name, int) and not isinstance(name, bool):
        idx = name
    elif name in names:
        idx = names.index(name)
    else:
        available = ', '.join(names) if names else '(none)'
        raise ValueError(f'no {kind} named {name!r}. Available: {available}')

    joint_indices = None
    if joints is not None:
        joint_indices = []
        for j in joints:
            if isinstance(j, int) and not isinstance(j, bool):
                joint_indices.append(j)
            elif j in info['joints']:
                joint_indices.append(info['joints'].index(j))
            else:
                raise ValueError(f'no joint named {j!r}. Available: ' + ', '.join(info['joints']))

    spec = {
        'kind': kind, 'index': int(idx),
        'pos': None if pos is None else [float(v) for v in pos],
        'quat': None if quat is None else [float(v) for v in quat],
        'joints': joint_indices,
        'seed': None if seed is None else [float(v) for v in seed],
        'posWeight': float(pos_weight), 'rotWeight': float(rot_weight),
        'restarts': int(restarts), 'maxIters': int(max_iters), 'maxMs': float(max_ms),
        'posTol': float(pos_tol), 'rotTol': float(rot_tol),
        'respectLimits': bool(respect_limits),
    }
    # Passed as JSON so no PyProxy crosses the boundary; the solver reads plain numbers.
    raw = window.ikSolve(json.dumps(spec)).to_py()

    joint_names_all = info['joints']
    named = {joint_names_all[int(k)]: v for k, v in raw['jointValues'].items()}
    if raw['reason'] == 'stopped':
        raise KeyboardInterrupt('Stopped by user')
    return {
        'success': raw['success'], 'reason': raw['reason'],
        'qpos': np.array(raw['qpos']), 'joints': named,
        'pos_err': raw['posErr'], 'rot_err': raw['rotErr'],
        'iters': raw['iters'], 'seeds_tried': raw['seedsTried'], 'ms': raw['ms'],
    }

# ─── motion: synchronous, no await ──────────────────────────────────────────
#
# These run the physics to completion and return. No 'await', no coroutines.
#
# It works because stepping is far faster than real time -- 2 s of simulation is ~1000
# steps, which is tens of milliseconds of wall clock -- so a motion can simply run inside
# the call. Nothing repaints while it does, so each motion records itself and the render
# loop replays the recording at normal speed. You get correct physics immediately and
# still watch the robot move.
#
# If you would rather not wait for the replay, call skip_playback().

def run(seconds=1.0):
    """Let the simulation run for 'seconds', holding the current control targets.

        set_control([0.5] * get_num_actuators())
        run(2)
    """
    return window.robospaceRunMotion(json.dumps({'seconds': float(seconds)})).to_py()

# 'wait' and 'sleep' step simulation physics for 'seconds'
wait = run
sleep = run

import time
import sys
time.sleep = run
sys.modules['time'].sleep = run

def skip_playback():
    """Jump straight to the current state instead of watching the recorded motion."""
    return bool(window.robospaceSkipPlayback())

def move_joints(mapping, seconds=1.0):
    """Move the actuators driving these joints to the given values.

        move_joints({'joint1': 0.5, 'joint2': -0.3}, seconds=1.5)

    Ramping over 'seconds' rather than jumping matters: these are stiff position
    actuators, and a step change snaps hard enough to fling whatever the robot was
    about to pick up.
    """
    info = _index()
    targets = {}
    missing = []
    for joint, value in mapping.items():
        found = None
        for i, a in enumerate(info['actuators']):
            if a['joint'] == joint:
                found = i
                break
        if found is None:
            missing.append(str(joint))
        else:
            targets[found] = float(value)
    if missing:
        raise ValueError('no position actuator drives ' + ', '.join(missing)
                         + '. Those joints cannot be commanded directly.')

    start = list(get_control())
    goal = list(start)
    for i, value in targets.items():
        goal[i] = value
    return window.robospaceRunMotion(json.dumps({
        'start': start, 'goal': goal, 'seconds': float(seconds),
    })).to_py()

def move_to(target, pos=None, quat=None, seconds=2.0, **ik_kwargs):
    """Move a frame to a pose, solving the joint angles for you. This is the one you want.

        move_to('body:hand', pos=[0.5, 0, 0.3], quat=tool_down())

    'target' is a site name, or 'body:name' / 'geom:name'. Give pos, quat, or both --
    omitting one leaves that free, so "reach this point, any orientation" is natural.

    Raises if the pose cannot be reached, rather than moving somewhere approximate: a
    silent near-miss makes the next step fail for a reason that looks like physics.
    """
    result = ik_solve(target, pos=pos, quat=quat, **ik_kwargs)
    if not result['success']:
        raise ValueError(
            f"could not reach that pose ({result['reason']}): position error "
            f"{result['pos_err'] * 1000:.1f} mm, orientation error {result['rot_err']:.3f} rad "
            f"after {result['seeds_tried']} attempt(s). Try a nearer target, or relax the "
            f"orientation by passing quat=None."
        )
    move_joints(result['joints'], seconds=seconds)
    return result

def set_gripper(opening, seconds=0.8):
    """Open or close the gripper. 1.0 is fully open, 0.0 fully closed.

        set_gripper(1.0)     # open
        set_gripper(0.0)     # close on the object

    Finds the gripper actuator by looking for one that drives no single joint (a
    parallel gripper is usually tendon-driven), and maps 0..1 onto its control range.
    Raise with the actuator list if it cannot tell which one it is.
    """
    acts = _index()['actuators']
    candidates = [i for i, a in enumerate(acts) if a['joint'] is None]
    if len(candidates) != 1:
        names = ', '.join(a['name'] for a in acts)
        raise ValueError(
            'could not identify a gripper actuator automatically'
            + (f' ({len(candidates)} candidates)' if candidates else '')
            + '. Drive it yourself with set_actuator(name, value) and run(seconds). '
            + 'Actuators: ' + names)
    idx = candidates[0]
    rng = acts[idx]['ctrlrange'] or (0.0, 1.0)
    value = rng[0] + max(0.0, min(1.0, float(opening))) * (rng[1] - rng[0])
    start = list(get_control())
    goal = list(start)
    goal[idx] = value
    return window.robospaceRunMotion(json.dumps({
        'start': start, 'goal': goal, 'seconds': float(seconds),
    })).to_py()

def open_gripper(seconds=0.5):
    """Open the gripper fully."""
    return set_gripper(1.0, seconds)

def close_gripper(seconds=0.8):
    """Close the gripper fully."""
    return set_gripper(0.0, seconds)

class JointRef:
    """Convenience wrapper for a named robot joint."""
    def __init__(self, name):
        self.name = name

    @property
    def angle(self):
        return get_joint(self.name)

    @property
    def angle_deg(self):
        import math
        val = get_joint(self.name)
        return math.degrees(val) if val is not None else 0.0

    @property
    def limits(self):
        return joint_limits(self.name)

    @property
    def limits_deg(self):
        import math
        lim = joint_limits(self.name)
        return [math.degrees(l) for l in lim] if lim else None

    def set_angle(self, value, seconds=0.5):
        import math
        if isinstance(value, (int, float)):
            rad = math.radians(value) if abs(value) > 6.283185307179586 else float(value)
        else:
            rad = float(value)
        move_joints({self.name: rad}, seconds=seconds)

    def __repr__(self):
        return f"<Joint '{self.name}': {self.angle:.4f} rad>"

class ArmComponent:
    """High-level arm component for task-space motion and IK."""
    def __init__(self, target_frame=None):
        self._target_frame = target_frame

    @property
    def target_frame(self):
        if self._target_frame:
            return self._target_frame
        sn = site_names()
        if 'attachment_site' in sn:
            return 'site:attachment_site'
        if sn:
            return f'site:{sn[0]}'
        bn = body_names()
        if 'hand' in bn:
            return 'body:hand'
        if 'link7' in bn:
            return 'body:link7'
        return f'body:{bn[-1]}' if bn else 'body:world'

    def move_to(self, pos, quat=None, seconds=1.0):
        """Move the end-effector to (pos, quat) using IK."""
        target_quat = quat if quat is not None else tool_down()
        return move_to(self.target_frame, pos=pos, quat=target_quat, seconds=seconds)

    def home(self, seconds=1.0):
        """Return all arm joints to zero / home position."""
        info = _index()
        home_map = {}
        for a in info['actuators']:
            if a['joint']:
                home_map[a['joint']] = 0.0
        if home_map:
            return move_joints(home_map, seconds=seconds)

    @property
    def pos(self):
        tf = self.target_frame
        kind, name = tf.split(':', 1) if ':' in tf else ('body', tf)
        return frame(kind, name)['pos']

class GripperComponent:
    """High-level gripper or hand component."""
    def open(self, seconds=0.5):
        try:
            return open_gripper(seconds=seconds)
        except Exception as e:
            print(f"Gripper note: {e}")

    def close(self, seconds=0.8):
        try:
            return close_gripper(seconds=seconds)
        except Exception as e:
            print(f"Gripper note: {e}")

    def set(self, opening=1.0, seconds=0.8):
        try:
            return set_gripper(opening, seconds=seconds)
        except Exception as e:
            print(f"Gripper note: {e}")

class DriveBaseComponent:
    """High-level mobile drive base component."""
    def __init__(self):
        acts = actuator_names()
        self.left = 'left_wheel_vel' if 'left_wheel_vel' in acts else None
        self.right = 'right_wheel_vel' if 'right_wheel_vel' in acts else None

    def drive(self, forward=0.0, turn=0.0, seconds=1.0):
        if not self.left or not self.right:
            print("Drive base velocity actuators not detected for this robot.")
            return
        set_actuator(self.left, forward + turn)
        set_actuator(self.right, forward - turn)
        run(seconds)

    def stop(self):
        if self.left and self.right:
            set_actuator(self.left, 0.0)
            set_actuator(self.right, 0.0)

class Robot:
    """High-level, component-based Robot API for easy education and control."""
    def __init__(self):
        self.arm = ArmComponent()
        self.gripper = GripperComponent()
        self.base = DriveBaseComponent()
        self._joints = {j: JointRef(j) for j in joint_names()}

    def get_joint(self, name):
        if name in self._joints:
            return self._joints[name]
        return JointRef(name)

    @property
    def joints(self):
        return self._joints

    def move_to(self, pos, quat=None, seconds=1.0):
        """Move the robot arm's end-effector to (pos, quat) using IK."""
        return self.arm.move_to(pos, quat=quat, seconds=seconds)

    def reach_pose(self, *args, **kwargs):
        """Move the robot end-effector to (x, y, z) using inverse kinematics.

        Accepts:
            robot.reach_pose(x, y, z)
            robot.reach_pose(x, y, z, quat=tool_down(), seconds=1.0)
            robot.reach_pose([x, y, z], quat=tool_down(), seconds=1.0)
        """
        seconds = kwargs.get('seconds', 1.0)
        quat = kwargs.get('quat', None)
        if len(args) == 3 and all(isinstance(a, (int, float)) for a in args):
            pos = [float(args[0]), float(args[1]), float(args[2])]
        elif len(args) >= 1:
            pos = args[0]
            if len(args) >= 2 and quat is None:
                quat = args[1]
            if len(args) >= 3:
                seconds = args[2]
        else:
            raise ValueError("reach_pose requires (x, y, z) or ([x, y, z], quat=...)")
        return self.move_to(pos, quat=quat, seconds=seconds)

    def get_ee_pose(self):
        """Get 6-DoF end-effector world pose as a dict: {'pos': array, 'quat': array, 'mat': array}."""
        tf = self.arm.target_frame
        kind, name = tf.split(':', 1) if ':' in tf else ('body', tf)
        f = frame(kind, name)
        return {'pos': f['pos'], 'quat': f['quat'], 'mat': f['mat']}

    def get_joint_angles(self):
        """Get present robot joint angles (qpos)."""
        return get_qpos()

    def get_joint_velocities(self):
        """Get present robot joint velocities (qvel)."""
        return get_qvel()

    def home(self, seconds=1.0):
        """Return all arm joints to zero / home position."""
        return self.arm.home(seconds=seconds)

    def open_gripper(self, seconds=0.5):
        return self.gripper.open(seconds=seconds)

    def close_gripper(self, seconds=0.8):
        return self.gripper.close(seconds=seconds)

    def set_gripper(self, opening=1.0, seconds=0.8):
        return self.gripper.set(opening=opening, seconds=seconds)

    @property
    def pos(self):
        return self.arm.pos

    def wait(self, seconds=1.0):
        return run(seconds)

    def sleep(self, seconds=1.0):
        return run(seconds)

    def __repr__(self):
        return f"<Robot with {len(self._joints)} joints, arm={self.arm.target_frame}>"

def get_robot():
    """Get the high-level Robot instance for the active model."""
    return Robot()

# Pre-instantiated global robot for intuitive scripting
robot = Robot()

class SimulatorCheatingAPI:
    """Privileged simulator API for teacher macro policies and domain randomization.
    Provides ground truth world poses and direct object manipulation."""

    def get_exact_object_pose(self, name):
        """Read ground-truth world pose of any body, geom or site."""
        res = window.simGetObjectPose(name)
        if not res:
            raise ValueError(f"no object, body, geom or site named {name!r}")
        py_res = res.to_py()
        return {
            'pos': np.array(py_res['pos']),
            'quat': np.array(py_res['quat']),
            'mat': np.array(py_res['mat']),
        }

    def set_exact_object_pose(self, name, pos, quat=None):
        """Teleport an object with a free joint and zero its velocities."""
        q = quat if quat is not None else [1.0, 0.0, 0.0, 0.0]
        ok = window.simSetObjectPose(name, to_js(list(pos)), to_js(list(q)))
        if not ok:
            raise ValueError(f"could not set pose for {name!r} (must be a body with a freejoint)")

    def randomize_object_pose(self, name, x_range=None, y_range=None, z=None, yaw_range=None):
        """Domain randomization helper for object spawning."""
        xr = x_range or [0.45, 0.55]
        yr = y_range or [-0.12, 0.12]
        zv = 0.025 if z is None else float(z)
        ywr = yaw_range or [-0.5, 0.5]
        return bool(window.simRandomizeObjectPose(name, to_js(list(xr)), to_js(list(yr)), zv, to_js(list(ywr))))

    def reset(self):
        """Reset simulation and sim clock."""
        reset()

    def step(self, n=1):
        """Step simulation physics."""
        return step(n)

    def forward(self):
        """Run forward dynamics."""
        forward()

    def get_robot_state(self):
        """Get privileged internal simulator state for evaluation."""
        return {
            'time': get_time(),
            'steps': get_steps(),
            'qpos': get_qpos(),
            'qvel': get_qvel(),
        }

# Pre-instantiated global sim object for teacher macros
sim = SimulatorCheatingAPI()

def get_selected_body():
    """Get name of the 3D body currently selected in the canvas."""
    val = window.getSelectedBodyName()
    return str(val) if val else None

def print_selection():
    """Print details of the currently selected 3D body."""
    body = get_selected_body()
    if not body:
        print("No 3D body currently selected. Double-click any object in the 3D scene to select it.")
        return
    pos = body_pos(body)
    print(f"Selected 3D Body: {body!r}")
    print(f"  Position: {pos.round(4)}")
    print(f"  Snippet:  body_pos({body!r})")

def help_api():
    """List every helper, generated from what is actually defined.

    Printed rather than hand-maintained because the old startup banner listed 9 of
    ~30 functions, omitted load_robot and load_scene entirely, and was wiped from the
    panel by the first Run and never came back.
    """
    groups = [
        ('robot (high-level API)', ['get_robot', 'Robot', 'ArmComponent', 'GripperComponent',
                                   'DriveBaseComponent', 'JointRef', 'get_selected_body', 'print_selection']),
        ('model', ['print_model', 'model_info', 'actuator_names', 'joint_names',
                   'body_names', 'site_names', 'geom_names']),
        ('lookups', ['joint_info', 'joint_limits', 'joint_qpos_index', 'actuator_info',
                     'actuator_joint', 'actuator_range', 'actuator_qpos_index']),
        ('task space', ['frame', 'site_pos', 'site_quat', 'body_pos', 'body_quat',
                        'geom_pos', 'com', 'axis']),
        ('orientation', ['tool_down', 'quat_mul', 'quat_conj', 'quat_from_axis_angle',
                         'quat_angle']),
        ('move (no await needed)', ['move_to', 'move_joints', 'open_gripper', 'close_gripper',
                                    'set_gripper', 'run', 'wait', 'skip_playback', 'ik_solve']),
        ('live control (advanced, needs await)', ['control_loop', 'yield_control']),
        ('vla policy (needs await, RoboSpace app only)',
            ['load_task_scene', 'vla_ready', 'vla_profile', 'vla_control_loop_so101',
             'vla_act_so101', 'vla_observation_so101', 'vla_benchmark']),
        ('meta-world vla (needs await, RoboSpace app only)',
            ['load_metaworld', 'vla_metaworld', 'metaworld_selftest',
             'metaworld_reset', 'metaworld_rehome', 'metaworld_state',
             'metaworld_observation']),
        ('control', ['set_control', 'get_control', 'get_actuator_ranges']),
        ('state', ['get_qpos', 'get_qvel', 'set_qpos', 'set_qvel', 'get_joint',
                   'set_joint', 'reset', 'reset_keyframe', 'step', 'forward', 'kinematics']),
        ('time', ['get_time', 'get_steps', 'dt', 'is_paused', 'real_time_factor']),
        ('physics settings', ['physics_options', 'set_physics']),
        ('room fixtures', ['fixtures', 'drawer_open_fraction']),
        ('diagnostics', ['scene_health']),
        ('research', ['export_scene']),
        ('scenes (these DO need await)', ['list_robots', 'load_robot', 'load_scene',
                                          'list_environments', 'load_environment', 'environment_info']),
        ('sensors', ['sensor', 'sensors', 'sensor_names', 'sensor_info', 'get_sensor_data', 'print_sensors']),
        ('cameras', ['camera_names', 'camera_info', 'camera_image', 'show_camera', 'hide_camera', 'get_camera_names', 'get_camera_info', 'print_cameras']),
        ('rendering', ['set_lighting', 'set_render_profile']),
        ('teaching overlays and plots', ['visualize', 'contacts', 'energy', 'plot']),
    ]
    g = globals()
    print("")
    for title, names in groups:
        available = [n for n in names if n in g and callable(g[n])]
        if not available:
            continue
        print(f"{title}:")
        for name in available:
            doc = (g[name].__doc__ or '').strip().split('\\n')[0]
            marker = 'await ' if asyncio.iscoroutinefunction(g[name]) else ''
            print(f"  {marker}{name}()".ljust(34) + doc)
    print("")
    print("np, math and json are imported. window is the browser's window object.")

def get_num_cameras():
    """Get number of cameras in the model."""
    return window.getNumCameras()

def camera_names():
    """List of all available camera names."""
    return list(window.getCameraNames().to_py())

def get_camera_names():
    """List of all available camera names."""
    return camera_names()

def camera_info(camera_id=0):
    """Information and world pose of a camera by name or index."""
    info = window.getCameraInfo(camera_id)
    return info.to_py() if info else None

def get_camera_info(camera_id=0):
    """Information and world pose of a camera by name or index."""
    return camera_info(camera_id)

def show_camera(camera_id=None):
    """Open the camera PiP window in the viewport."""
    if window.getNumCameras() == 0:
        raise RuntimeError('No camera or end-effector available on this robot model.')
    window.showCameraViewer(camera_id)

def hide_camera():
    """Hide the camera PiP window."""
    window.hideCameraViewer()

def camera_image(camera_id=0, width=320, height=240, format="numpy", profile="mujoco"):
    """Capture an image from a camera sensor.

    format='numpy': returns uint8 numpy array of shape (height, width, 3).
    format='base64': returns base64 PNG data URL string.
    profile='mujoco' (default) draws it the way MuJoCo's own renderer does, which is
    what policies are trained on. profile='studio' draws it the way the screen does:
    tone mapped, with image lighting and the model's PBR materials.
    """
    if profile not in ('mujoco', 'studio'):
        raise ValueError("profile must be 'mujoco' or 'studio'")
    res = window.renderCameraImage(camera_id, width, height, format, profile)
    if not res:
        return None
    if format == 'numpy':
        arr = np.array(res.data.to_py(), dtype=np.uint8)
        return arr.reshape((res.height, res.width, res.channels))
    return str(res)

def get_camera_image(camera_id=0, width=320, height=240, format="numpy"):
    """Capture an image from a camera sensor."""
    return camera_image(camera_id, width, height, format)

def set_lighting(mood="noon"):
    """Light the scene on screen for a time of day: 'morning', 'noon' or 'evening'.

    Only what you see changes. camera_image() keeps its default profile, so the
    frames a policy is shown do not depend on the mood.
    """
    return str(window.robospaceSetLighting(mood))

def fixtures():
    """The room's moving parts, such as the kitchen drawer, as a list of dicts.

    Each has name (the body, for body_pos), label, joint, position (metres out from
    closed), range, open_fraction (0.0 closed, 1.0 all the way out) and grip (the point
    to hold it by, in the same Z-up metres as body_pos and move_to, or None).
    Empty when no room is loaded or the room has none.
    """
    return json.loads(window.robospaceFixtures())

def drawer_open_fraction(name=None):
    """How far a drawer is open: 0.0 closed, 1.0 all the way out.

    With no name, the room's only drawer. Name it ('drawer' or 'rs_env_drawer') when
    a room has several.

        print(drawer_open_fraction())     # 0.0 in a freshly loaded kitchen
    """
    found = fixtures()
    if name is not None:
        want = str(name)
        found = [f for f in found if f['name'] == want or f['name'] == 'rs_env_' + want or f['label'] == want]
    if not found:
        raise ValueError("No drawer here. Load the kitchen first: await load_environment('kitchen')")
    if len(found) > 1:
        raise ValueError("Several drawers: name one of " + ", ".join(f['label'] for f in found))
    return found[0]['open_fraction']

def physics_options():
    """The solver settings this scene runs with, as a dict.

    timestep (s), integrator ('Euler', 'RK4', 'implicit', 'implicitfast'), cone
    ('pyramidal', 'elliptic'), solver ('PGS', 'CG', 'Newton'), jacobian, iterations,
    ls_iterations, noslip_iterations, tolerance, impratio, density, viscosity,
    gravity and wind. These are MuJoCo's own option names, so a value here can be
    copied into an <option> element of a scene file.
    """
    return json.loads(window.robospacePhysicsOptions())

def set_physics(**settings):
    """Change solver settings by name, for example
    set_physics(integrator='RK4', timestep=0.001) or set_physics(gravity=[0, 0, -1.62]).

    Every value is checked before any is written, so a mistake changes nothing.
    Returns the settings as they are afterwards. The change lasts until the scene is
    loaded again (E, Reload Env, a new robot or room), because each robot file is
    tuned for its own settings. A smaller timestep is more accurate and costs more
    steps per simulated second; real_time_factor() shows whether the device keeps up.
    """
    if not settings:
        raise ValueError("set_physics needs at least one setting, e.g. set_physics(timestep=0.001)")
    clean = {}
    for k, v in settings.items():
        if hasattr(v, 'tolist'):
            v = v.tolist()
        elif isinstance(v, tuple):
            v = list(v)
        if isinstance(v, list):
            # numpy scalars in a plain list, e.g. [0, 0, np.float32(-9.8)]: json cannot
            # write them, and they would skip the finiteness check below.
            v = [x.item() if hasattr(x, 'item') and not isinstance(x, (list, tuple, str)) else x for x in v]
        if v is None:
            raise ValueError(k + " needs a value (got None)")
        # NaN and infinity would reach JavaScript as invalid JSON, a SyntaxError that
        # names neither the setting nor the value.
        for x in (v if isinstance(v, list) else [v]):
            if isinstance(x, float) and not math.isfinite(x):
                raise ValueError(k + " must be a finite number (got " + repr(settings[k]) + ")")
        try:
            json.dumps(v, allow_nan=False)
        except (TypeError, ValueError):
            raise ValueError(k + " must be a number, a name or a list of numbers (got " + repr(settings[k]) + ")")
        clean[k] = v
    return json.loads(window.robospaceSetPhysics(json.dumps(clean, allow_nan=False)))

def export_scene(download=True):
    """Download the running scene as a zip that loads in native MuJoCo 3.14.

    It holds the scene's folder as compiled (for a room: the composed scene, the room,
    the props and the robot's files), the physics options as they are now (including
    any set_physics() change), the state now and the spawn state, and
    load_in_mujoco.py, which loads it with pip's mujoco in that state:

        pip install mujoco==3.14.0
        python load_in_mujoco.py          # steps 2 s and prints qpos
        python load_in_mujoco.py --view   # opens MuJoCo's viewer

    The scene is captured when you call this; the download follows a moment later.
    Returns a summary dict. download=False builds the summary without downloading.
    """
    info = json.loads(window.robospaceExportScene(bool(download)))
    if download:
        print("Exporting " + info["name"] + ": " + str(info["files"]) + " files, " + str(info["megabytes"]) + " MB before compression")
    return info

def real_time_factor():
    """Simulated seconds per wall-clock second over the last second of live stepping.

    1.0 means real time. Below about 0.9 this device cannot step the physics as fast
    as real time and the status bar says so; the results are the same, only slower.
    None while paused, while a recorded motion is replaying, or before a full second
    has run. A script runs without the screen updating, so read this between runs.
    """
    f = window.robospaceRealTimeFactor()
    return None if f is None else float(f)

def set_render_profile(name="studio"):
    """Draw the screen in 'studio' (tone mapped, image lighting, PBR materials) or
    'mujoco' (the capture's materials and textures, untoned, for comparing). The
    screen is still sRGB-encoded and lit by the app's ambient light, so it is not the
    captured pixels: camera_image() returns those."""
    return str(window.robospaceSetRenderProfile(name))

def visualize(contacts=None, com=None, joint_axes=None, frames=None):
    """Draw teaching overlays on the screen, from the simulation as it runs.

    contacts    a dot at every contact, and an arrow for its force (normal and
                friction together, scaled so the robot's weight is half its size)
    com         each robot's centre of mass and, for one that stands on its own,
                a line down to the point under it (it is balanced while that point is
                inside its feet)
    joint_axes  every hinge (green) and slide (blue) joint's axis, at the joint
    frames      each robot body's frame: x red, y green, z blue

    Pass True or False for each; one left out keeps its current setting. Returns
    which are on. Only the screen shows them: camera_image() and a policy never do.
    The Show button in the toolbar has the same four switches.

        visualize(contacts=True, com=True)
        visualize(contacts=False)
    """
    changes = {}
    for key, value in (('contacts', contacts), ('com', com), ('joint_axes', joint_axes), ('frames', frames)):
        if value is None:
            continue
        if not isinstance(value, bool):
            raise ValueError(key + " must be True or False (got " + repr(value) + ")")
        changes[key] = value
    return json.loads(window.robospaceVisualize(json.dumps(changes)))

def contacts():
    """The contacts the solver is using right now, as a list of dicts.

    Each has geom1 and geom2 (names), body1 and body2 (the bodies they belong to),
    pos (where, in the same Z-up metres as body_pos), normal (a unit vector from geom1
    towards geom2), dist (metres apart; negative means overlapping), normal_force
    (newtons, pushing them apart) and force (the force geom1 puts on geom2, in world
    axes, friction included). A body pushes back on the other with minus that force.

        total = sum(c['normal_force'] for c in contacts())
        print(total, 'N')       # a robot standing still: its weight, mass times 9.81
    """
    return json.loads(window.robospaceContacts())

def energy():
    """Mechanical energy now, in joules: a dict with potential (height and springs),
    kinetic (motion) and total.

    With no friction, damping, motors or collisions, the total stays constant, and how
    well it does depends on the integrator. Compare set_physics(integrator='Euler')
    with set_physics(integrator='RK4') on a swinging pendulum. plot('energy') draws all
    three while the simulation runs.
    """
    return json.loads(window.robospaceEnergy())

def plot(source=None, show=True):
    """Show the live plot, and choose what it draws:

    'joints'         the first eight joint positions (the default)
    'energy'         potential, kinetic and total energy, in joules
    'contact_force'  the force on the robot from everything else, in newtons; for a
                     robot that stands on its own (mobile, legged), its weight too,
                     and standing still the two are equal

    plot() shows it as it is, plot(show=False) hides it. Returns the source and
    whether the plot is visible. Energy and contact force are sampled while the
    simulation steps live, not while a recorded motion replays: a replay shows saved
    poses, with no velocities, so it has no energy to show.

        plot('energy')
    """
    if source is not None and source not in ('joints', 'energy', 'contact_force'):
        raise ValueError("plot source must be 'joints', 'energy' or 'contact_force' (got " + repr(source) + ")")
    return json.loads(window.robospacePlot(source, bool(show)))

# Sensor functions
def get_sensor_data():
    """Get raw flat sensordata array."""
    return window.getSensorData().to_py()

def get_num_sensors():
    """Get number of sensors in the model."""
    return window.getNumSensors()

def sensor_names():
    """List of all sensor names."""
    return list(window.getSensorNames().to_py())

def get_sensor_names():
    """List of all sensor names."""
    return sensor_names()

def sensor_info(name_or_id):
    """Metadata for a sensor: name, address, dimension, type."""
    names = sensor_names()
    target = None
    if isinstance(name_or_id, int):
        if 0 <= name_or_id < len(names):
            target = names[name_or_id]
    else:
        target = str(name_or_id)
    for s in window.getSensors().to_py():
        if s['name'] == target:
            return s
    listing = ', '.join(names) if names else '(none)'
    raise ValueError(f"no sensor named {name_or_id!r}. Available: {listing}")

def print_sensors():
    """Print all available sensors with live readings."""
    n_sensors = get_num_sensors()
    print(f"\\nSensors ({n_sensors}):")
    if n_sensors > 0:
        vals = sensors()
        for i, (name, val) in enumerate(vals.items()):
            if isinstance(val, np.ndarray):
                v_str = '[' + ', '.join(f"{x:7.3f}" for x in val) + ']'
            else:
                v_str = f"{val:7.4f}"
            print(f"  [{i:2d}] {name:22s} = {v_str}")
    cams = camera_names()
    print(f"\\nCameras ({len(cams)}):")
    for i, name in enumerate(cams):
        print(f"  [{i:2d}] {name}")

def print_cameras():
    """Print all available cameras."""
    cams = camera_names()
    print(f"\\nCameras ({len(cams)}):")
    for i, name in enumerate(cams):
        info = camera_info(name)
        fov_str = f"fov={info['fov']:.1f}" if info else ""
        print(f"  [{i:2d}] {name:20s} {fov_str}")

def list_robots():
    """Names accepted by load_robot()."""
    return list(window.robospaceListRobots())

async def load_robot(name='franka_panda'):
    """Download a robot from MuJoCo Menagerie and stand it on a floor.

    Must be awaited:

        await load_robot('stretch_3')
        print(get_actuator_names())
        set_control([0.3, 0.3, 0.6, 0.1, 0, 0, 0, 0, 0, 0])   # drive the wheels

    The first call for a robot downloads its meshes (Panda about 33 MB,
    Stretch 3 about 73 MB) and caches them in the browser, so later calls are
    instant. The scene is stepped until it comes to rest before rendering, so the
    robot appears settled rather than dropping into place.

    See list_robots() for the available names.
    """
    result = await window.robospaceLoadRobot(name)
    if result is None:
        return None
    stats = result.modelStats
    print(f"Loaded {name}: nq={stats.nq} nv={stats.nv} nu={stats.nu} nbody={stats.nbody} ngeom={stats.ngeom}")
    print("Actuators: " + ", ".join(list(stats.actuatorNames)))
    return result

async def load_scene(xml, robot=None, name='python_scene'):
    """Compile and load a scene you author yourself. Must be awaited.

        SCENE = '''<mujoco model="pick">
          <include file="panda.xml"/>
          <worldbody>
            <geom name="floor" size="0 0 0.05" type="plane"/>
            <body name="cube" pos="0.5 0 0.025">
              <freejoint/>
              <geom type="box" size="0.025 0.025 0.025" density="300"/>
            </body>
          </worldbody>
        </mujoco>'''

        await load_scene(SCENE, robot='franka_panda', name='pick')

    The 'robot' argument names a registry pack (see list_robots()); its meshes
    are fetched and written beside your scene, so <include file="..."> resolves.
    The entry file to include is "panda.xml" for franka_panda and "stretch.xml"
    for stretch_3.

    Rules the loader cannot fix for you:
      * <include> must be the FIRST element inside <mujoco>, or the robot's home
        pose lands on the wrong joints.
      * The robot cannot be moved by wrapping the <include> in <body pos=...>;
        that does not compile. Move everything else instead, for example inside
        a <frame pos=... quat=...>, which is what load_environment() does.
      * Planes are drawn at their own size (size 0 means 100 m). Use thin boxes
        for walls and ramps; a plane's rotation is honoured but a box is safer.

    For a ready-made room around the robot, see load_environment().

    Raises on a compile error, with MuJoCo's diagnostic when it gave one.
    """
    result = await window.robospaceLoadScene(xml, robot or '', name)
    if result is None:
        return None
    stats = result.modelStats
    print(f"Loaded '{name}': nq={stats.nq} nv={stats.nv} nu={stats.nu} nbody={stats.nbody} ngeom={stats.ngeom}")
    print("Actuators: " + ", ".join(list(stats.actuatorNames)))
    return result

def list_environments():
    """Rooms accepted by load_environment()."""
    return [e['id'] for e in json.loads(window.robospaceListEnvironments())]

async def load_environment(name, robot=None):
    """Put a robot in a room: 'living_room', 'kitchen' or 'warehouse'. Must be awaited.

        await load_environment('kitchen')                       # the robot already loaded
        await load_environment('warehouse', robot='stretch_3')
        info = environment_info()
        print(info['surface']['height'], [p['name'] for p in info['props']])

    The robot keeps its own frame: (0, 0, 0) is still its base, and the room is
    placed around it. A fixed arm stands on a work surface (a counter, a desk, or
    a pedestal beside a conveyor), a mobile robot stands on the floor next to one,
    and a few task objects are set on that surface within reach. So a script
    written for the robot alone keeps working: for an arm on a counter,
    move_to('body:hand', pos=[0.5, 0, 0.13]) is 13 cm above the counter.

    'robot' is a pack id: see list_robots(), and every robot in the Robot picker
    is one. Leave it out to use the robot already loaded, including an upload.
    The robot is measured from its own model and placed where MuJoCo reports
    nothing touching; if no such spot exists you get a warning naming what
    overlaps. Returns environment_info().
    """
    raw = await window.robospaceLoadEnvironment(name, robot or '')
    info = json.loads(raw) if raw else None
    if info:
        print(f"{info['robotLabel']} is at the {info['slot']['label']} in the {info['envLabel'].lower()}.")
        if info.get('surface'):
            sf = info['surface']
            print(f"Work surface: {sf['label']}, top at z = {sf['height']:.3f} m.")
        if info.get('props'):
            print("Objects: " + ", ".join(p['name'] for p in info['props']))
        for w in info.get('warnings') or []:
            print("Warning: " + w)
    return info

def scene_health(quiet=False):
    """Check the scene for the problems that make a robot float, freeze or fall.

    Prints a short report and returns it as a dict with keys ok, issues and metrics.
    It checks that any recorded motion still replaying belongs to this robot, that the
    simulation is not paused after an error, that Reset has a starting state to return
    to, that a mobile or legged robot is standing on something (and how far above or
    into it), whether the robot can stand without a controller, and how much of the
    2 GB simulator memory is in use. Every issue has a plain-language message.

        report = scene_health()
        if not report['ok']:
            print([i['code'] for i in report['issues']])
    """
    report = json.loads(window.robospaceSceneHealth())
    if not quiet:
        for line in report.pop('lines', []):
            print(line)
    else:
        report.pop('lines', None)
    return report

def environment_info():
    """The current room, in the robot's frame (metres, Z up), or None.

    Keys: envId, envLabel, robotLabel, slot, floorHeight (z of the floor),
    surface (label, height, corners), props (name, type, size, mass, pos),
    camera, warnings, notes. A prop's pos is where it started; body_pos(name)
    says where it is now. Coordinates match body_pos() and move_to().
    """
    raw = window.robospaceEnvironmentInfo()
    return json.loads(raw) if raw else None

def print_cameras():
    """Print all camera information"""
    n_cams = get_num_cameras()
    print(f"\\nCameras: {n_cams}")
    
    if n_cams > 0:
        cam_names = get_camera_names()
        for i in range(n_cams):
            info = get_camera_info(i)
            if info:
                print(f"  [{i}] {info['name']:20s}")
                print(f"      Body ID: {info['bodyId']}")
                print(f"      FOV: {info['fov']:.1f}°")
                print(f"      Position: {info['position']}")
                print(f"      Offset: {info['offset']}")

def get_sensor_data():
    """Get all sensor readings"""
    data = window.getSensorData()
    if data:
        return data.to_py()
    return []

def print_sensors():
    """Print all available sensors"""
    n_sensors = get_num_sensors()
    print(f"\\nSensors: {n_sensors}")
    
    if n_sensors > 0:
        names = get_sensor_names()
        data = get_sensor_data()
        for i in range(min(n_sensors, len(names))):
            value = data[i] if i < len(data) else 0
            print(f"  [{i}] {names[i]:20s} = {value:.4f}")
    
    print_cameras()

# Default high-level robot instance for the current model
robot = get_robot()

`);

        demo.pythonApiReady = true;
        demo.pythonApiFailed = false;
        _refreshRunAvailability(demo);
        console.log("Python environment initialized");

    } catch (error) {
        demo.pythonApiFailed = true;
        _refreshRunAvailability(demo);
        console.error('Error initializing Python environment:', error);
        throw error;
    }
}

// Shared interrupt buffer — allows stopping Python from JS
let _interruptBuffer = null;

function _setupInterruptBuffer() {
    try {
        if (typeof SharedArrayBuffer !== 'undefined') {
            _interruptBuffer = new Uint8Array(new SharedArrayBuffer(1));
            window.pyodide.setInterruptBuffer(_interruptBuffer);
        } else {
            console.warn('SharedArrayBuffer not available; Stop button will use soft interrupt.');
            _interruptBuffer = null;
        }
    } catch (e) {
        // SharedArrayBuffer unavailable (missing COOP/COEP headers) — stop button
        // will fall back to a best-effort approach without hard interrupts
        console.warn('SharedArrayBuffer not available; Stop button will use soft interrupt.');
        _interruptBuffer = null;
    }
}

/**
 * Reports a failed script run with the line numbers the user can act on.
 *
 * What this replaces threw the traceback away:
 *
 *     if (msg.includes('KeyboardInterrupt') || msg.includes('PythonError')) ...
 *     const errorMsg = msg.split('\n').slice(-1)[0] || msg;
 *
 * Two separate defects. The `'PythonError'` substring test matches the stringified
 * form of *every* Python exception, so genuine errors were reported as "Stopped by
 * user". And `slice(-1)` keeps only the final line, discarding every
 * `File "<exec>", line N` frame — so no error ever carried a line number, and a
 * SyntaxError lost its location entirely.
 *
 * The line numbers were always correct and simply unused: Pyodide compiles the
 * submitted code with the filename `<exec>` and prepends no wrapper, so `<exec>`
 * frames map 1:1 onto the editor's gutter. This keeps those frames and their source
 * lines, drops Pyodide's own internal frames, and sets `lastUserErrorLine` so the
 * editor can jump there.
 */
function reportPythonError(error) {
    // Unconditionally, and first: the live object is the only place the full trace
    // survives, and the old code did not log it at all.
    console.error(error);

    // Pyodide's PythonError carries the exception class name on `.type`. Use it
    // rather than substring-matching the message, which is what misclassified errors.
    if (error && error.type === 'KeyboardInterrupt') {
        window.pythonOutput('\n⏹ Stopped by user', 'warn');
        return;
    }

    const message = (error && error.message) ? error.message : String(error);
    const lines = message.split('\n');

    // Keep: the traceback header, every frame in the user's own code and the source
    // line under it, the caret line a SyntaxError adds, and the final
    // "ExceptionType: message". Drop frames from Pyodide's own machinery.
    const kept = [];
    let lastLine = null;
    let userFrames = 0;
    for (let i = 0; i < lines.length; i++) {
        const line = lines[i];
        const frame = /^\s*File "([^"]*)", line (\d+)/.exec(line);
        if (frame) {
            if (frame[1] === '<exec>') {
                userFrames++;
                lastLine = Number(frame[2]);
                kept.push(`  line ${frame[2]}:`);
                // The source line, and a caret line if one follows it.
                if (lines[i + 1] && !/^\s*File "/.test(lines[i + 1])) kept.push(`    ${lines[++i].trim()}`);
                if (lines[i + 1] && /^\s*\^/.test(lines[i + 1])) kept.push(`    ${lines[++i].trim()}`);
            }
            continue;
        }
        if (/^\s*$/.test(line)) continue;
        if (/^Traceback/.test(line)) continue;
        // The final, unindented "SomeError: message" line.
        if (!/^\s/.test(line)) kept.push(line);
    }

    // If nothing matched, the failure is in our own helper code rather than the
    // user's — show everything rather than nothing.
    const detail = userFrames > 0 || kept.length ? kept : lines.filter((l) => l.trim());

    window.pythonOutput('\n✗ Error', 'error');
    for (const line of detail) window.pythonOutput(line, 'error');
    window.lastUserErrorLine = lastLine;
    if (lastLine !== null) {
        window.pythonOutput(`  (in your script at line ${lastLine})`, 'error');
    }
}

/**
 * Reflects Python's readiness onto the Run button.
 *
 * The button used to ship enabled from first paint (index.html), while Pyodide,
 * numpy and the ~94 kB prelude load from a CDN. Clicking in that window hit the
 * guard in the Run handler, which told the user to RELOAD THE PAGE -- the one
 * action that throws away the progress they were waiting on. A first-time visitor
 * who is merely impatient was being sent around the loop again.
 *
 * Derives its state from the flag rather than being toggled by callers, so it is
 * safe to call from anywhere and in any order -- the editor is set up and the
 * environment initialised on separate paths with no guaranteed ordering.
 */
function _refreshRunAvailability(demoRef) {
    const runButton = document.getElementById('run-python');
    if (!runButton) return;
    // Takes the demo explicitly. Every call site has it in scope, and reading
    // window._roboDemo instead would make this depend on the constructor having
    // assigned it first -- true today (main.js:366, long before Python init), but
    // an implicit ordering coupling whose failure mode is a Run button that never
    // turns on for anyone. The fallback covers a stray call with no argument.
    const demo = demoRef ?? window._roboDemo;
    const ready = Boolean(demo?.pythonApiReady);
    // On failure re-enable, so a click reaches the handler's explanation instead
    // of leaving a dead button labelled "Starting" for the rest of the session.
    const failed = Boolean(demo?.pythonApiFailed);
    runButton.disabled = !ready && !failed;
    runButton.textContent = ready || failed ? '\u25b6 Run' : '\u231b Starting\u2026';
    runButton.title = ready || failed
        ? 'Run script (Ctrl+Enter)'
        : 'Python is still starting \u2014 Pyodide and the RoboSpace API are loading.';
}

function _setRunning(isRunning) {
    window._pythonIsRunning = isRunning;
    const runButton = document.getElementById('run-python');
    const stopButton = document.getElementById('stop-python');
    if (!runButton || !stopButton) return;
    if (isRunning) {
        runButton.style.display = 'none';
        stopButton.style.display = '';
    } else {
        runButton.style.display = '';
        stopButton.style.display = 'none';
    }
}

const STORAGE_KEY_SCRIPT = 'robospace_last_script';
const DEFAULT_SCRIPT = STARTER_SCRIPT;

export function setupPythonIDE(demo) {
    const runButton = document.getElementById('run-python');
    // Reflect whatever Python's state already is. Called here rather than hard-coding
    // `disabled` in index.html on purpose: if this module never loads, the button
    // keeps its old always-enabled behaviour instead of being dead with no explanation.
    _refreshRunAvailability(demo);
    const clearButton = document.getElementById('clear-python');
    const codeArea = document.getElementById('python-code');        // hidden fallback
    const outputArea = document.getElementById('python-output');
    if (!outputArea.childElementCount) showConsoleWelcome(outputArea);
    const editorHost = document.getElementById('python-code-editor');
    const stopButton = document.getElementById('stop-python');

    const editorStorage = createEditorStorage(() => window.localStorage, () => {
        window.pythonOutput('Browser storage is unavailable. Your edits work for this session; use Save to download a copy before closing the page.', 'warn');
    });

    // ── CodeMirror editor ──────────────────────────────────────
    const savedScript = editorStorage.getItem(STORAGE_KEY_SCRIPT);
    const initialScript = savedScript !== null ? savedScript : DEFAULT_SCRIPT;

    let _suppressDirty = false;
    let _saveTimer = null;
    const _onInput = () => {
        if (_suppressDirty) return;
        clearTimeout(_saveTimer);
        _saveTimer = setTimeout(() => {
            if (_currentMode === 'python') {
                editorStorage.setItem(STORAGE_KEY_SCRIPT, getCode());
            }
            if (_blockEditor?.workspace) {
                editorStorage.setItem('robospace_block_workspace', JSON.stringify(_blockEditor.serialize()));
            }
            window._roboDemo?.parentBridge?.emitDirty('script');
        }, 500);
    };

    let _editor = null;
    try {
        _editor = createCodeEditor(editorHost, initialScript, () => {
            _onInput();
        });
    } catch (e) {
        console.warn('CodeMirror failed to load, falling back to textarea:', e);
        editorHost.style.display = 'none';
        codeArea.style.display = '';
        codeArea.value = initialScript;
    }

    let _currentMode = editorStorage.getItem('robospace_editor_mode') || 'python';

    const getCode = () => {
        if (_currentMode === 'blocks') {
            return _blockEditor ? _blockEditor.generatePython() : '';
        }
        return _editor ? _editor.getValue() : codeArea.value;
    };

    /** @returns {boolean} whether the text was applied (false in blocks mode). */
    const setCode = (text, options = {}) => {
        const silent = options?.silent ?? false;
        if (_currentMode === 'blocks') return false;
        if (silent) _suppressDirty = true;
        try {
            if (_editor) _editor.setValue(text);
            else codeArea.value = text;
            editorStorage.setItem(STORAGE_KEY_SCRIPT, text);
        } finally {
            if (silent) _suppressDirty = false;
        }
        if (!silent) {
            window._roboDemo?.parentBridge?.emitDirty('script');
        }
        return true;
    };

    /**
     * True when the editor still holds starter content nobody has edited.
     *
     * Exists so an *automatic* reset can tell "this is still the default" from
     * "this is the user's work". Compared trimmed: CodeMirror normalises trailing
     * whitespace on load, so an exact match would read every untouched editor as
     * modified and defeat the check.
     */
    const isScriptUntouched = () => {
        const current = getCode().trim();
        if (!current) return true;
        if (current === DEFAULT_SCRIPT.trim()) return true;
        return false;
    };

    // Expose getter/setter/reset for top-level controls (Save, Import, Reset)
    window.getPythonScript = getCode;
    /**
     * External entry point for loading text into the editor.
     *
     * Wrapped rather than assigned straight from setCode so blocks mode is not a
     * silent dead end. setCode returns early there, which made BOTH the Examples
     * menu (main.js) and file Import (main.js) do precisely nothing -- the dropdown
     * closed, no code appeared, no error. The editor mode is persisted, so a user
     * who tried Blocks once landed in that state on every subsequent visit.
     *
     * It does NOT switch modes automatically: that would discard the user's blocks,
     * which is the same class of bug as the robot-load script wipe.
     */
    window.setPythonScript = (text, options = {}) => {
        const applied = setCode(text, options);
        if (!applied && _currentMode === 'blocks') {
            window.pythonOutput('That loads into the Python editor, but Blocks mode is active. Switch to Python to see it \u2014 your blocks are kept.');
        }
        return applied;
    };
    window.isScriptUntouched = isScriptUntouched;

    /**
     * Replace the editor contents with the starter script.
     *
     * `onlyIfUntouched` is for callers that reset as a SIDE EFFECT of doing
     * something else — loading a robot, say. Without it this overwrote the editor,
     * localStorage, and — through setCode's emitDirty, the parent's dirty
     * subscription and its autosave — the saved project in Firestore. Picking a
     * robot from the Scene dropdown therefore destroyed whatever the user had
     * written, permanently and with no undo.
     *
     * Passing `{ silent: true }` to setCode would NOT have fixed it: that only
     * suppresses the autosave, leaving the editor wiped while Firestore still held
     * the old script — a divergence worse than the original bug. Refusing to
     * overwrite user content is the fix; suppressing the symptom is not.
     *
     * The Reset menu item passes nothing and always resets. New projects use
     * freshEditorState so a cold IDE receives the same small starting point.
     *
     * @param {{onlyIfUntouched?: boolean}} [options]
     * @returns {boolean} whether the script was actually replaced.
     */
    window.resetPythonScript = (options = {}) => {
        const onlyIfUntouched = options?.onlyIfUntouched ?? false;
        if (_currentMode === 'blocks') {
            // A blocks workspace has no persisted baseline to diff against, so
            // "untouched" is unknowable here. Refuse the automatic path rather
            // than discard a workspace the user assembled.
            if (onlyIfUntouched) return false;
            _blockEditor?.loadDefaultBlocks();
            return true;
        }
        if (onlyIfUntouched && !isScriptUntouched()) return false;
        setCode(DEFAULT_SCRIPT);
        return true;
    };

    if (_editor) {
        editorHost.addEventListener('input', _onInput);
        _editor.addKeyHandler((e) => {
            if ((e.ctrlKey || e.metaKey) && e.key === 'Enter') { e.preventDefault(); runButton.click(); }
            if (e.key === 'Escape' && stopButton && stopButton.style.display !== 'none') stopButton.click();
        });
    } else {
        codeArea.addEventListener('input', _onInput);
    }

    // ── Blockly Dual-Mode Integration (Phase 3) ────────────────
    const blocklyHost = document.getElementById('blockly-editor-container');
    const modeBtnPython = document.getElementById('mode-btn-python');
    const modeBtnBlocks = document.getElementById('mode-btn-blocks');

    let _blockEditor = null;
    if (blocklyHost) {
        _blockEditor = new BlockEditor(blocklyHost, () => _onInput());
        window._blockEditor = _blockEditor;
    }

    const setEditorMode = (mode, { silent = false } = {}) => {
        const previousMode = _currentMode;
        mode = mode === 'blocks' ? 'blocks' : 'python';
        // Blockly loads from a CDN. When that is blocked the BlockEditor constructor
        // bails and leaves _blockEditor null, but this function used to show the
        // (empty) Blockly host and hide both Python editors regardless -- a blank
        // white panel with no editor, no blocks and no message. Because the mode is
        // persisted, it came back blank on every subsequent visit, with no way out
        // except clearing storage. Fall back to Python and say why.
        if (mode === 'blocks' && !_blockEditor?.workspace) {
            window.pythonOutput('Blocks mode is unavailable: the Blockly library could not be loaded. Staying in the Python editor.', 'warn');
            mode = 'python';
        }
        _currentMode = mode;
        editorStorage.setItem('robospace_editor_mode', mode);
        [modeBtnPython, modeBtnBlocks].forEach((btn) => {
            if (btn) {
                btn.classList.remove('active');
                btn.setAttribute('aria-selected', 'false');
            }
        });

        if (mode === 'blocks') {
            if (modeBtnBlocks) {
                modeBtnBlocks.classList.add('active');
                modeBtnBlocks.setAttribute('aria-selected', 'true');
            }
            if (blocklyHost) blocklyHost.style.display = 'block';
            if (editorHost) editorHost.style.display = 'none';
            codeArea.style.display = 'none';
            _blockEditor?.resize();
        } else { // default 'python'
            if (modeBtnPython) {
                modeBtnPython.classList.add('active');
                modeBtnPython.setAttribute('aria-selected', 'true');
            }
            if (blocklyHost) blocklyHost.style.display = 'none';
            if (editorHost) editorHost.style.display = _editor ? 'block' : 'none';
            codeArea.style.display = _editor ? 'none' : 'block';
            _editor?.focus();
        }
        if (!silent && previousMode !== _currentMode) _onInput();
    };

    if (modeBtnPython) modeBtnPython.addEventListener('click', () => setEditorMode('python'));
    if (modeBtnBlocks) modeBtnBlocks.addEventListener('click', () => setEditorMode('blocks'));

    const initialMode = editorStorage.getItem('robospace_editor_mode') || 'python';
    const savedWorkspace = editorStorage.getItem('robospace_block_workspace');
    if (savedWorkspace && _blockEditor?.workspace) {
        try { _blockEditor.restore(JSON.parse(savedWorkspace)); }
        catch (_) { window.pythonOutput('Saved blocks could not be loaded. Your cloud project can still restore its saved workspace.', 'warn'); }
    }
    setEditorMode(initialMode, { silent: true });

    window.getEditorState = () => ({
        mode: _currentMode,
        python: _editor ? _editor.getValue() : codeArea.value,
        workspace: _blockEditor?.workspace ? _blockEditor.serialize() : null,
    });
    window.restoreEditorState = (state, { silent = true } = {}) => {
        if (!state || !['python', 'blocks'].includes(state.mode) || typeof state.python !== 'string') throw new Error('Invalid editor snapshot.');
        if (state.mode === 'blocks' && !_blockEditor?.workspace) throw new Error('Blockly is unavailable; the saved blocks have not been discarded.');
        const empty = { blocks: { languageVersion: 0, blocks: [] } };
        if (_blockEditor?.workspace) _blockEditor.restore(state.workspace || empty);
        clearTimeout(_saveTimer);
        setEditorMode('python', { silent: true });
        setCode(state.python, { silent: true });
        setEditorMode(state.mode, { silent: true });
        if (_blockEditor?.workspace) editorStorage.setItem('robospace_block_workspace', JSON.stringify(_blockEditor.serialize()));
        delete window.__robospacePendingEditorState;
        if (!silent) window._roboDemo?.parentBridge?.emitDirty('editor');
        return true;
    };
    window.applyPythonProposal = text => window.restoreEditorState({ ...window.getEditorState(), mode: 'python', python: text }, { silent: false });
    window.applyBlockProgram = program => {
        if (!_blockEditor?.workspace) throw new Error('Blockly is unavailable.');
        _blockEditor.applyProgram(program);
        delete window.__robospacePendingEditorState;
        setEditorMode('blocks', { silent: true });
        _onInput();
        return true;
    };
    if (window.__robospacePendingEditorState) {
        const pending = window.__robospacePendingEditorState;
        try { window.restoreEditorState(pending.editor); delete window.__robospacePendingEditorState; }
        catch (error) { window.pythonOutput(`Could not restore the editor: ${error.message}`, 'error'); }
    }
    // Loading the saved editor state is not a user edit. New projects already
    // schedule their first save in the parent, including a cold pending editor.

    // Clear output
    if (clearButton) clearButton.addEventListener('click', () => {
        outputArea.innerHTML = '';
        const status = document.getElementById('console-feedback');
        if (status) status.textContent = 'Console cleared';
    });

    // Copy the whole buffer in one click.
    //
    // navigator.clipboard is unavailable here more often than not: it requires a
    // secure context, and the dev-server route onto this board is plain HTTP on a
    // tailnet hostname, which is not one (localhost would be). So try it, and
    // fall back to the execCommand path, which has no such requirement. Without
    // the fallback the button would work on the deployed HTTPS site and silently
    // do nothing exactly where it is needed most.
    const copyButton = document.getElementById('copy-python');
    if (copyButton) copyButton.addEventListener('click', async () => {
        // innerText, not textContent: it honours line breaks between the divs,
        // where textContent would run every line together.
        const text = (outputArea.innerText || '').replace(/^OUTPUT\n?/, '').trim();
        const flash = (msg, state = 'success') => {
            copyButton.dataset.state = state;
            const status = document.getElementById('console-feedback');
            if (status) status.textContent = msg;
            setTimeout(() => { delete copyButton.dataset.state; }, 1200);
        };
        if (!text) { flash('Console is empty', 'warn'); return; }
        try {
            if (navigator.clipboard && window.isSecureContext) {
                await navigator.clipboard.writeText(text);
                flash('Console output copied');
                return;
            }
        } catch { /* fall through to execCommand */ }
        try {
            const ta = document.createElement('textarea');
            ta.value = text;
            // Off-screen but focusable: display:none or visibility:hidden would
            // make select() a no-op and the copy would silently fail.
            ta.style.position = 'fixed';
            ta.style.top = '-1000px';
            ta.setAttribute('readonly', '');
            document.body.appendChild(ta);
            ta.select();
            const ok = document.execCommand('copy');
            document.body.removeChild(ta);
            flash(ok ? 'Console output copied' : 'Select the console text to copy it', ok ? 'success' : 'warn');
        } catch {
            flash('Select the console text to copy it', 'warn');
        }
    });

    // Stop button — sends SIGINT to Pyodide
    if (stopButton) stopButton.addEventListener('click', () => {
        if (_interruptBuffer) _interruptBuffer[0] = 2; // SIGINT
        window._pythonShouldStop = true; // soft fallback
    });

    // Run Python code
    runButton.addEventListener('click', async () => {
        if (!demo.pythonApiReady) {
            // Never say "reload" here: reloading restarts the very download the
            // user is waiting on. Say what is happening and that it is temporary.
            window.pythonOutput(demo.pythonApiFailed
                ? 'Python failed to start. See the error panel for the startup error.'
                : 'Python is still starting (loading Pyodide and the RoboSpace API). The Run button turns on by itself when it is ready.');
            return;
        }

        const code = getCode();
        if (!code.trim()) return;

        editorStorage.setItem(STORAGE_KEY_SCRIPT, _editor ? _editor.getValue() : codeArea.value);
        window._roboDemo?.parentBridge?.emitDirty('script');

        if (_interruptBuffer) _interruptBuffer[0] = 0;
        window._pythonShouldStop = false;

        window.lastUserErrorLine = null;
        outputArea.innerHTML = '';
        _setRunning(true);
        if (window.setSimStatus) window.setSimStatus('running');

        let runOk = false;
        let runError = null;
        try {
            try {
                await window.pyodide.loadPackagesFromImports(code);
            } catch (error) {
                // Distinguish "that package does not exist in Pyodide" from a bug in
                // the user's code; otherwise it surfaces as a mangled internal trace.
                console.error(error);
                runError = error?.message || String(error);
                window.pythonOutput(`\n✗ Could not load an imported package: ${error.message || error}`, 'error');
                window.pythonOutput('  Pyodide ships a fixed set of packages; numpy is available, most PyPI packages are not.', 'warn');
                return;
            }
            // A script starts from the true state. Between frames the simulation always
            // holds it (a replay borrows it only while a frame is drawn, motionRunner.js),
            // so the sync is defence in depth. Here, after the package await, so no frame
            // can run between this and the script's first line.
            if (window._roboDemo) {
                syncPlayback(window._roboDemo);
                // Where this script's own motions start, for its RUN_COMPLETE report: a
                // motion run while the last script's replay is still going appends to it.
                const pb = window._roboDemo.playback;
                window._roboDemo.runStart = { playback: pb || null, frames: pb && pb.frames ? pb.frames.length : 0 };
            }
            await window.pyodide.runPythonAsync(code);
            runOk = true;
        } catch (error) {
            runError = error?.message || String(error);
            reportPythonError(error);
            const errorLine = window.lastUserErrorLine;
            if (_currentMode === 'python' && Number.isInteger(errorLine) && errorLine > 0) {
                const jump = document.createElement('button');
                jump.type = 'button';
                jump.className = 'ide-button save';
                jump.textContent = `Go to error line ${errorLine}`;
                jump.addEventListener('click', () => {
                    if (_editor) _editor.goToLine(errorLine);
                    else {
                        const lines = codeArea.value.split('\n');
                        const line = Math.min(errorLine, lines.length) - 1;
                        const start = lines.slice(0, line).reduce((n, text) => n + text.length + 1, 0);
                        codeArea.focus();
                        codeArea.setSelectionRange(start, start + lines[line].length);
                    }
                });
                outputArea.appendChild(jump);
            }
        } finally {
            // Flush a trailing partial line, e.g. print("x", end="") before a throw.
            try { window.pyodide.runPython('import sys; sys.stdout.flush(); sys.stderr.flush()'); } catch (_) { }
            const wasStopped = Boolean(window._pythonShouldStop);
            _setRunning(false);
            window._pythonShouldStop = false;
            if (window.setSimStatus) window.setSimStatus('ready');
            window._roboDemo?.parentBridge?.emitRunComplete?.({
                ok: runOk && !wasStopped,
                stopped: wasStopped,
                mode: _currentMode,
                error: runError,
            });
        }
    });

    // Keyboard shortcut for plain textarea fallback
    if (!_editor && stopButton) {
        codeArea.addEventListener('keydown', (e) => {
            if ((e.ctrlKey || e.metaKey) && e.key === 'Enter') { e.preventDefault(); runButton.click(); }
            if (e.key === 'Escape' && stopButton.style.display !== 'none') stopButton.click();
        });
    }
}

// Example code snippets for different scenarios
export const PYTHON_EXAMPLES = {
    vla_policy: `# Drive the robot with a vision-language-action model.
#
# The policy looks at two camera views plus the arm's own pose, reads your
# instruction, and returns a chunk of 50 actions. It runs on a Qualcomm NPU,
# roughly 0.6 s per chunk, so the arm moves in bursts rather than continuously.
#
# Requires the simulator to be running inside the RoboSpace app (the standalone
# demo page has no way to reach the inference server), and a Franka Panda scene:
# the policy was trained on that arm and does not transfer to others.

await load_robot('franka_panda')

result = await vla_control_loop(
    "pick up the black bowl and place it on the plate",
    duration=30.0,   # simulation seconds to keep trying
    execute=25,      # actions to run per inference; lower replans more often
)

print(result)
# {'steps': ..., 'ik_failures': ...}
#
# A high ik_failures count means the pose the policy asked for was unreachable,
# not that the policy is confused -- try a scene where the object is closer in.
`,
    basic_control: `# The smallest thing that moves a robot.
#
# set_control writes the targets; run() lets the physics play out. No await.
names = actuator_names()
print("actuators:", names)

# Everything to zero, then hold for a moment so it settles.
set_control([0.0] * len(names))
run(1.0)
print("at zero:", get_qpos().round(3))

# Now move one actuator by name. set_actuator leaves the others alone.
set_actuator(names[0], 0.5)
run(1.5)
print("after moving", names[0], ":", get_qpos().round(3))

print("")
print("Try 'Where things are' next to see WHERE the robot ended up.")`,

    info: `# What is loaded, and where everything lives.
print_model()

print("")
print(f"sim time {get_time():.3f}s, {get_steps()} steps, timestep {dt()}")
print(f"paused: {is_paused()}")
print("")
print("help_api() lists everything available.")`,

    task_space: `# Where things are -- in the same coordinates as your scene XML (Z-up, metres).
import numpy as np

print("bodies:", body_names())
print("sites: ", site_names() or "(this model declares none)")

# Watch a site if the model has one, otherwise the last body.
if site_names():
    kind, name = 'site', site_names()[0]
else:
    kind, name = 'body', body_names()[-1]

pose = frame(kind, name)
print("")
print(f"{kind} {name!r}:")
print("  position", np.round(pose['pos'], 4))
print("  z-axis  ", np.round(axis(kind, name, 2), 4), "(which way it points)")
print("  model centre of mass:", np.round(com(), 4))

# Poses update as the simulation runs. Unpause to see this move.
async def watch(t):
    if t % 1.0 < 0.02:
        print(f"  t={t:4.1f}s  {name} at {np.round(frame(kind, name)['pos'], 4)}")

await control_loop(watch, duration=5)`,

    sine_wave: `# A sine wave that actually oscillates.
#
# control_loop calls your function once per rendered frame and passes elapsed
# SIMULATION time, so the motion is identical at 60 fps and at 20 -- and it stops
# cleanly when you press Stop.
import math

n = get_num_actuators()
AMPLITUDE, FREQ = 0.4, 0.25

async def policy(t):
    phase = [i * math.pi / max(1, n) for i in range(n)]
    set_control(clamp_control(
        [AMPLITUDE * math.sin(2 * math.pi * FREQ * t + phase[i]) for i in range(n)]
    ))

print(f"driving {n} actuators for 12 s of simulation time")
await control_loop(policy, duration=12)
print("done")`,

    pd_control: `# A PD controller, with the qpos indices looked up properly.
#
# Indexing qpos by actuator number happens to work on a plain 6-joint arm and is wrong
# the moment the model has a floating base or a gripper: a free joint alone occupies 7
# qpos slots. Go through the joint each actuator drives instead.
import numpy as np

KP, KD = 8.0, 0.5

names = actuator_names()
joints = [joint_info(actuator_joint(n)) if actuator_joint(n) else None for n in names]
targets = []
for n in names:
    rng = actuator_range(n)
    targets.append(0.0 if rng is None else 0.5 * (rng[0] + rng[1]))

print("actuator -> qpos slot:")
for n, j in zip(names, joints):
    print(f"  {n} -> {j['qposadr'] if j else '(not a joint actuator)'}")

async def policy(t):
    q, v = get_qpos(), get_qvel()
    ctrl = []
    for i, j in enumerate(joints):
        if j is None:
            ctrl.append(get_control()[i])
        else:
            ctrl.append(KP * (targets[i] - q[j['qposadr']]) - KD * v[j['dofadr']])
    set_control(clamp_control(ctrl))

await control_loop(policy, duration=8)
print("settled at", np.round(get_qpos()[:6], 3))`,

    load_a_robot: `# Fetch a real robot from MuJoCo Menagerie and stand it on a floor.
#
# The first load downloads meshes (Panda about 33 MB, Stretch 3 about 73 MB) and caches
# them in your browser, so later loads are instant. Progress appears below.
print("available:", list_robots())

await load_robot('franka_panda')
print_model()

print("")
print("Now try the 'Build a scene' example to put objects around it.")`,

    build_scene: `# Build the Panda + block scene. Start here, then run a manipulation example.
#
# This is the workbench the 'Pick up a block', 'Pick and place' and 'Sweep a joint'
# examples expect: a Panda, a red block at (0.5, 0), and a green pad to place it on.
#
# Rules the loader cannot fix for you:
#   * <include> must be FIRST inside <mujoco>, or the robot's home pose lands on the
#     wrong joints.
#   * one floor plane is enough; a plane is drawn at its own size (0 means 100 m).
# For a furnished room around the robot instead, try load_environment('kitchen').
SCENE = """<mujoco model="workbench">
  <include file="panda.xml"/>
  <compiler angle="radian" autolimits="true"/>
  <option integrator="implicitfast"/>
  <asset>
    <texture type="skybox" builtin="gradient" rgb1="0.3 0.5 0.7" rgb2="0 0 0"
             width="512" height="3072"/>
    <texture type="2d" name="grid" builtin="checker" mark="edge"
             rgb1="0.2 0.3 0.4" rgb2="0.1 0.2 0.3" markrgb="0.8 0.8 0.8"
             width="300" height="300"/>
    <material name="grid" texture="grid" texuniform="true" texrepeat="5 5"/>
  </asset>
  <worldbody>
    <light pos="0 0 3" dir="0 0 -1" directional="true"/>
    <geom name="floor" size="0 0 0.05" type="plane" material="grid"/>
    <geom name="target_pad" type="box" size="0.05 0.05 0.001" pos="0.4 0.25 0.001"
          rgba="0.25 0.6 0.35 1"/>
    <body name="cube" pos="0.5 0 0.025">
      <freejoint/>
      <geom type="box" size="0.025 0.025 0.025" rgba="0.85 0.3 0.3 1"
            density="300" friction="1.5 0.02 0.001"/>
    </body>
  </worldbody>
</mujoco>"""

await load_scene(SCENE, robot='franka_panda', name='workbench')
print_model()

print("")
print("cube at      ", body_pos('cube').round(3))
print("target pad at (0.4, 0.25)")
print("")
print("Now run 'Pick up a block' or 'Pick and place'.")`,

    pick_block: `# Pick the block up. Six lines of motion, no await anywhere.
#
# Needs the workbench: run 'Build the Panda + block scene' first.
if 'cube' not in body_names():
    raise SystemExit("Run 'Build the Panda + block scene' first -- this needs the block.")

# The Panda declares no site, so we aim its "hand" body; with the tool pointing down the
# hand frame sits 0.1034 m above the fingertips.
def tips(z):
    return [0.5, 0.0, z + 0.1034]

print("cube starts at z =", round(float(body_pos('cube')[2]), 4))

open_gripper()
move_to('body:hand', pos=tips(0.13), quat=tool_down())
move_to('body:hand', pos=tips(0.03), quat=tool_down())
close_gripper()
move_to('body:hand', pos=tips(0.28), quat=tool_down())
run(1.0)

cube_z = float(body_pos('cube')[2])
print(f"cube height    {cube_z:.4f} m")
print(f"finger opening {float(get_joint('finger_joint1')):.4f} m")
print("PICK SUCCEEDED" if cube_z > 0.15 else "PICK FAILED")`,

    pick_and_place: `# Pick the block up and set it down on the green pad.
#
# Needs the workbench: run 'Build the Panda + block scene' first.
if 'cube' not in body_names():
    raise SystemExit("Run 'Build the Panda + block scene' first -- this needs the block.")

def tips(x, y, z):
    """Hand position putting the fingertips at (x, y, z). Panda has no site, so we aim
    the hand body; with the tool down, that frame sits 0.1034 m above the tips."""
    return [x, y, z + 0.1034]

GRASP = 0.030
print("cube starts at", body_pos('cube').round(3))

open_gripper()
move_to('body:hand', pos=tips(0.5, 0.0, GRASP + 0.10), quat=tool_down())
move_to('body:hand', pos=tips(0.5, 0.0, GRASP), quat=tool_down())
close_gripper()

move_to('body:hand', pos=tips(0.5, 0.0, GRASP + 0.20), quat=tool_down())
move_to('body:hand', pos=tips(0.4, 0.25, GRASP + 0.20), quat=tool_down())
move_to('body:hand', pos=tips(0.4, 0.25, GRASP + 0.01), quat=tool_down())
open_gripper()
move_to('body:hand', pos=tips(0.4, 0.25, GRASP + 0.20), quat=tool_down())
run(1.0)

landed = body_pos('cube')
print("cube ended at", landed.round(3), "(target pad is at 0.4, 0.25)")
on_target = abs(float(landed[0]) - 0.4) < 0.08 and abs(float(landed[1]) - 0.25) < 0.08
print("PLACED ON THE PAD" if on_target else "released, but not on the pad")`,

    stack_blocks: `# Stack one block on another. The same four moves, twice.
#
# Builds its own scene because it needs a SECOND block -- the workbench only has one.
SCENE = """<mujoco model="stack">
  <include file="panda.xml"/>
  <compiler angle="radian" autolimits="true"/>
  <option integrator="implicitfast"/>
  <asset>
    <texture type="2d" name="grid" builtin="checker" mark="edge"
             rgb1="0.2 0.3 0.4" rgb2="0.1 0.2 0.3" markrgb="0.8 0.8 0.8"
             width="300" height="300"/>
    <material name="grid" texture="grid" texuniform="true" texrepeat="5 5"/>
  </asset>
  <worldbody>
    <light pos="0 0 3" dir="0 0 -1" directional="true"/>
    <geom name="floor" size="0 0 0.05" type="plane" material="grid"/>
    <body name="base_cube" pos="0.45 0.15 0.025">
      <freejoint/>
      <geom type="box" size="0.025 0.025 0.025" rgba="0.3 0.5 0.85 1"
            density="400" friction="1.5 0.02 0.001"/>
    </body>
    <body name="top_cube" pos="0.5 -0.1 0.025">
      <freejoint/>
      <geom type="box" size="0.025 0.025 0.025" rgba="0.85 0.3 0.3 1"
            density="300" friction="1.5 0.02 0.001"/>
    </body>
  </worldbody>
</mujoco>"""

await load_scene(SCENE, robot='franka_panda', name='stack')

def tips(x, y, z):
    return [x, y, z + 0.1034]

def grasp_at(x, y, z):
    """Approach from above, close, and lift clear."""
    move_to('body:hand', pos=tips(x, y, z + 0.10), quat=tool_down())
    move_to('body:hand', pos=tips(x, y, z), quat=tool_down())
    close_gripper()
    move_to('body:hand', pos=tips(x, y, z + 0.15), quat=tool_down())

def release_at(x, y, z):
    move_to('body:hand', pos=tips(x, y, z + 0.12), quat=tool_down())
    move_to('body:hand', pos=tips(x, y, z), quat=tool_down())
    open_gripper()
    move_to('body:hand', pos=tips(x, y, z + 0.15), quat=tool_down())

base = body_pos('base_cube')
top = body_pos('top_cube')
print("base at", base.round(3), " top at", top.round(3))

open_gripper()
grasp_at(float(top[0]), float(top[1]), 0.030)
# A cube is 0.05 tall, so the stacked one sits one full cube higher.
release_at(float(base[0]), float(base[1]), 0.030 + 0.05)
run(1.5)

final = body_pos('top_cube')
print("top cube ended at", final.round(3))
print("STACKED" if float(final[2]) > 0.06 else "NOT STACKED (it is still on the floor)")`,

    drive_stretch: `# Drive a mobile robot. Stretch 3 has a real differential-drive base.
#
# Its wheels are VELOCITY actuators, so a control value is a wheel speed, not a
# position -- set it, let time pass, and the robot travels.
await load_robot('stretch_3')
print_model()

start = body_pos('base_link')
print("")
print("base starts at", start.round(3))

# Equal speeds drive straight; opposite speeds spin in place.
set_actuator('left_wheel_vel', 2.0)
set_actuator('right_wheel_vel', 2.0)
run(2.0)
print("after driving forward:", body_pos('base_link').round(3))

set_actuator('left_wheel_vel', 1.5)
set_actuator('right_wheel_vel', -1.5)
run(1.5)
print("after spinning:      ", body_pos('base_link').round(3))

# Stop, then use the arm. lift and arm are POSITION actuators, so their control value
# is a target, not a speed. Addressed by actuator name rather than joint name, because
# the wheels above are the same API and this keeps the example uniform.
set_actuator('left_wheel_vel', 0.0)
set_actuator('right_wheel_vel', 0.0)
set_actuator('lift', 0.8)
run(2.0)
set_actuator('arm', 0.3)
run(1.5)

travelled = float(np.linalg.norm(body_pos('base_link')[:2] - start[:2]))
print("")
print(f"travelled {travelled:.3f} m")`,

    sweep_joint: `# Sweep a joint through its range and watch where the tool ends up.
#
# Works on whatever is loaded -- no scene setup needed.
#
# Nothing here is robot-specific: the joint, its limits and the frame to watch are all
# read from the model, so this runs unchanged on any robot you load.
import numpy as np

acts = model_info()['actuators']

joint = None
for name in joint_names():
    driven = any(a['joint'] == name for a in acts)
    if driven and joint_limits(name):
        joint = name
        break

if joint is None:
    print("this model has no limited joint with a position actuator driving it")
else:
    lo, hi = joint_limits(joint)
    watch_kind = 'site' if site_names() else 'body'
    watch = site_names()[0] if site_names() else body_names()[-1]
    print(f"sweeping {joint} over [{lo:.3f}, {hi:.3f}] rad")
    print(f"watching {watch_kind} {watch!r}")
    print("")
    for frac in [0.0, 0.2, 0.4, 0.6, 0.8, 1.0]:
        value = lo + frac * (hi - lo)
        move_joints({joint: value}, seconds=0.5)
        print(f"  {value:7.3f} rad -> {np.round(frame(watch_kind, watch)['pos'], 3)}")
    print("")
    print("Those positions are the reachable arc of that one joint.")`,

    live_control: `# The advanced path: a closed loop that reacts every frame.
#
# Most scripts do not need this -- move_to() and run() are synchronous and simpler.
# Reach for control_loop when the command has to depend on what just happened.
#
# This is the one place 'await' is unavoidable: the loop has to hand the browser a frame
# between iterations, or the tab would freeze.
import math

n = get_num_actuators()

async def policy(t):
    # Recomputed every frame from the live state.
    q = get_qpos()
    set_control(clamp_control([0.3 * math.sin(2 * math.pi * 0.3 * t) for _ in range(n)]))

await control_loop(policy, duration=10)
print("done, final qpos:", get_qpos()[:4].round(3))`,

    robot_sdk: `# High-level Robot API (Tier 1 & Tier 2)
#
# No index math or raw float arrays required.
# Move arms, drive wheels, and read joint limits by name.

robot = get_robot()
print("Loaded robot:", robot)

# Inspect joints and limits in degrees
for name, joint in robot.joints.items():
    print(f"  {name:20s}: {joint.angle_deg:6.1f}°  limits: {joint.limits_deg}")

# Move end-effector (arm) using IK in task space
print("\\nMoving arm to target position...")
robot.arm.move_to(pos=[0.4, 0.0, 0.25], seconds=1.0)
print("Current arm position:", robot.arm.pos.round(3))

# Operate gripper
robot.gripper.open()
run(0.5)
robot.gripper.close()
run(0.5)

print("\\nHigh-level control completed cleanly.")`,
};

// Menu labels, beside the examples on purpose: an example missing from this map is
// silently absent from the UI, which is how load_robot and load_scene went unlisted
// while being two of the most useful things in the API.
export const EXAMPLE_LABELS = {
    vla_policy: 'VLA policy (AI control)',
    // Roughly a learning path: what is loaded -> make it move -> where things are ->
    // load a real robot -> build a scene -> manipulate -> advanced.
    info: 'What is loaded',
    robot_sdk: 'High-level Robot API',
    basic_control: 'Make it move',
    task_space: 'Where things are',
    sweep_joint: 'Sweep a joint',
    load_a_robot: 'Load a real robot',
    build_scene: 'Build the Panda + block scene',
    pick_block: '└ Pick up a block',
    pick_and_place: '└ Pick and place',
    stack_blocks: 'Stack two blocks',
    drive_stretch: 'Drive a mobile robot',
    pd_control: 'PD controller',
    sine_wave: 'Sine wave',
    live_control: 'Live control loop (advanced)',
};
