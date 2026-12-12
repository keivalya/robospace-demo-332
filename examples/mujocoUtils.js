// mujocoUtils.js
import * as THREE from 'three';
import { clearMjLog, drainMjLog } from './utils/mujocoLog.js';
import { disposeSceneGraph } from './utils/disposeThree.js';
import { recordHeap } from './utils/wasmHeap.js';
// NOTE: do NOT `import { RoboSpaceDemo } from './main.js'`.
// It was used only for JSDoc @param types, but importing main.js without the
// cache-bust query string causes the browser to load it as a *separate* module
// instance — running `new RoboSpaceDemo()` a second time, producing two
// simulations, two render loops, and duplicate event listeners.

const TEXT_DECODER = new TextDecoder('utf-8');
const NULL_CHAR = '\0';

export async function reloadFunc() {
  // Delete the old scene and load the new scene
  const oldRoot = this.scene.getObjectByName("MuJoCo Root");
  if (oldRoot && oldRoot.parent) {
    oldRoot.parent.remove(oldRoot);
  }
  [this.model, this.state, this.simulation, this.bodies, this.lights] =
    await loadSceneFromURL(this.mujoco, this.params.scene, this);
  this.simulation.forward();
  for (let i = 0; i < this.updateGUICallbacks.length; i++) {
    this.updateGUICallbacks[i](this.model, this.simulation, this.params);
  }
}

/** @param {RoboSpaceDemo} parentContext*/
export function setupGUI(parentContext) {

  // Make sure we reset the camera when the scene is changed or reloaded.
  parentContext.updateGUICallbacks.length = 0;
  parentContext.updateGUICallbacks.push((model, simulation, params) => {
    // TODO: Use free camera parameters from MuJoCo
    parentContext.camera.position.set(2.0, 1.7, 1.7);
    parentContext.controls.target.set(0, 0.7, 0);
    parentContext.controls.update(); });

  // Add scene selection dropdown.
  // let reload = reloadFunc.bind(parentContext);
  // parentContext.gui.add(parentContext.params, 'scene', {
  //   "Spot Robot with Arm": "boston_dynamics_spot/scene_arm.xml",
  //   "Spot Robot": "boston_dynamics_spot/scene.xml",
  //   "Unitree G1": "unitree_g1/scene.xml",
  //   "Universal Robots UR5e": "universal_robots_ur5e/scene.xml",
  // }).name('Example Scene').onChange(reload);

  // Add a help menu.
  // Parameters:
  //  Name: "Help".
  //  When pressed, a help menu is displayed in the top left corner. When pressed again
  //  the help menu is removed.
  //  Can also be triggered by pressing F1.
  // Has a dark transparent background.
  // Has two columns: one for putting the action description, and one for the action key trigger.keyframeNumber
  let keyInnerHTML = '';
  let actionInnerHTML = '';
  const displayHelpMenu = () => {
    if (parentContext.params.help) {
      const helpMenu = document.createElement('div');
      helpMenu.style.position = 'absolute';
      helpMenu.style.top = '10px';
      helpMenu.style.left = '10px';
      helpMenu.style.color = 'white';
      helpMenu.style.font = 'normal 18px Arial';
      helpMenu.style.backgroundColor = 'rgba(0, 0, 0, 0.5)';
      helpMenu.style.padding = '10px';
      helpMenu.style.borderRadius = '10px';
      helpMenu.style.display = 'flex';
      helpMenu.style.flexDirection = 'column';
      helpMenu.style.alignItems = 'center';
      helpMenu.style.justifyContent = 'center';
      helpMenu.style.width = '400px';
      helpMenu.style.height = '400px';
      helpMenu.style.overflow = 'auto';
      helpMenu.style.zIndex = '1000';

      const helpMenuTitle = document.createElement('div');
      helpMenuTitle.style.font = 'bold 24px Arial';
      helpMenuTitle.innerHTML = '';
      helpMenu.appendChild(helpMenuTitle);

      const helpMenuTable = document.createElement('table');
      helpMenuTable.style.width = '100%';
      helpMenuTable.style.marginTop = '10px';
      helpMenu.appendChild(helpMenuTable);

      const helpMenuTableBody = document.createElement('tbody');
      helpMenuTable.appendChild(helpMenuTableBody);

      const helpMenuRow = document.createElement('tr');
      helpMenuTableBody.appendChild(helpMenuRow);

      const helpMenuActionColumn = document.createElement('td');
      helpMenuActionColumn.style.width = '50%';
      helpMenuActionColumn.style.textAlign = 'right';
      helpMenuActionColumn.style.paddingRight = '10px';
      helpMenuRow.appendChild(helpMenuActionColumn);

      const helpMenuKeyColumn = document.createElement('td');
      helpMenuKeyColumn.style.width = '50%';
      helpMenuKeyColumn.style.textAlign = 'left';
      helpMenuKeyColumn.style.paddingLeft = '10px';
      helpMenuRow.appendChild(helpMenuKeyColumn);

      const helpMenuActionText = document.createElement('div');
      helpMenuActionText.innerHTML = actionInnerHTML;
      helpMenuActionColumn.appendChild(helpMenuActionText);

      const helpMenuKeyText = document.createElement('div');
      helpMenuKeyText.innerHTML = keyInnerHTML;
      helpMenuKeyColumn.appendChild(helpMenuKeyText);

      // Close buttom in the top.
      const helpMenuCloseButton = document.createElement('button');
      helpMenuCloseButton.innerHTML = 'Close';
      helpMenuCloseButton.style.position = 'absolute';
      helpMenuCloseButton.style.top = '10px';
      helpMenuCloseButton.style.right = '10px';
      helpMenuCloseButton.style.zIndex = '1001';
      helpMenuCloseButton.onclick = () => {
        helpMenu.remove();
      };
      helpMenu.appendChild(helpMenuCloseButton);

      document.body.appendChild(helpMenu);
    } else {
      document.body.removeChild(document.body.lastChild);
    }
  }
  document.addEventListener('keydown', (event) => {
    if (event.key === 'F1') {
      parentContext.params.help = !parentContext.params.help;
      displayHelpMenu();
      event.preventDefault();
    }
  });
  keyInnerHTML += 'F1<br>';
  actionInnerHTML += 'Help<br>';

  let simulationFolder = parentContext.gui.addFolder("Simulation");

  // Add pause simulation checkbox.
  // Parameters:
  //  Under "Simulation" folder.
  //  Name: "Pause Simulation".
  //  When paused, a "pause" text in white is displayed in the top left corner.
  //  Can also be triggered by pressing the spacebar.
  const pauseSimulation = simulationFolder.add(parentContext.params, 'paused').name('Pause Simulation');
  pauseSimulation.onChange((value) => {
    if (value) {
      const pausedText = document.createElement('div');
      pausedText.style.position = 'absolute';
      pausedText.style.top = '10px';
      pausedText.style.left = '10px';
      pausedText.style.color = 'white';
      pausedText.style.font = 'normal 18px Arial';
      pausedText.innerHTML = 'pause';
      parentContext.container.appendChild(pausedText);
    } else {
      parentContext.container.removeChild(parentContext.container.lastChild);
    }
  });
  document.addEventListener('keydown', (event) => {
    if (event.code === 'Space') {
      parentContext.params.paused = !parentContext.params.paused;
      pauseSimulation.setValue(parentContext.params.paused);
      event.preventDefault();
    }
  });
  actionInnerHTML += 'Play / Pause<br>';
  keyInnerHTML += 'Space<br>';

  // Add reload model button.
  // Parameters:
  //  Under "Simulation" folder.
  //  Name: "Reload".
  //  When pressed, calls the reload function.
  //  Can also be triggered by pressing ctrl + L.
  simulationFolder.add({reload: () => { reload(); }}, 'reload').name('Reload');
  document.addEventListener('keydown', (event) => {
    if (event.ctrlKey && event.code === 'KeyL') { reload();  event.preventDefault(); }});
  actionInnerHTML += 'Reload XML<br>';
  keyInnerHTML += 'Ctrl L<br>';

  // Add reset simulation button.
  // Parameters:
  //  Under "Simulation" folder.
  //  Name: "Reset".
  //  When pressed, resets the simulation to the initial state.
  //  Can also be triggered by pressing backspace.
  const resetSimulation = () => {
    parentContext.simulation.resetData();
    parentContext.simulation.forward();
  };
  simulationFolder.add({reset: () => { resetSimulation(); }}, 'reset').name('Reset');
  document.addEventListener('keydown', (event) => {
    if (event.code === 'Backspace') { resetSimulation(); event.preventDefault(); }});
  actionInnerHTML += 'Reset simulation<br>';
  keyInnerHTML += 'Backspace<br>';

  // Add keyframe slider.
  let nkeys = parentContext.model.nkey;
  let keyframeGUI = simulationFolder.add(parentContext.params, "keyframeNumber", 0, nkeys - 1, 1).name('Load Keyframe').listen();
  keyframeGUI.onChange((value) => {
    if (value < parentContext.model.nkey) {
      parentContext.simulation.qpos.set(parentContext.model.key_qpos.slice(
        value * parentContext.model.nq, (value + 1) * parentContext.model.nq)); }});
  parentContext.updateGUICallbacks.push((model, simulation, params) => {
    let nkeys = parentContext.model.nkey;
    console.log("new model loaded. has " + nkeys + " keyframes.");
    if (nkeys > 0) {
      keyframeGUI.max(nkeys - 1);
      keyframeGUI.domElement.style.opacity = 1.0;
    } else {
      // Disable keyframe slider if no keyframes are available.
      keyframeGUI.max(0);
      keyframeGUI.domElement.style.opacity = 0.5;
    }
  });

  // Add sliders for ctrlnoiserate and ctrlnoisestd; min = 0, max = 2, step = 0.01.
  simulationFolder.add(parentContext.params, 'ctrlnoiserate', 0.0, 2.0, 0.01).name('Noise rate' );
  simulationFolder.add(parentContext.params, 'ctrlnoisestd' , 0.0, 2.0, 0.01).name('Noise scale');

  // Add actuator sliders.
  let actuatorFolder = simulationFolder.addFolder("Actuators");
  const addActuators = (model, simulation, params) => {
    let act_range = model.actuator_ctrlrange;
    let actuatorGUIs = [];
    for (let i = 0; i < model.nu; i++) {
      if (!model.actuator_ctrllimited[i]) { continue; }
      let name = TEXT_DECODER.decode(
        parentContext.model.names.subarray(
          parentContext.model.name_actuatoradr[i])).split(NULL_CHAR)[0];

      parentContext.params[name] = 0.0;
      let actuatorGUI = actuatorFolder.add(parentContext.params, name, act_range[2 * i], act_range[2 * i + 1], 0.01).name(name).listen();
      actuatorGUIs.push(actuatorGUI);
      actuatorGUI.onChange((value) => {
        simulation.ctrl[i] = value;
      });
    }
    return actuatorGUIs;
  };
  let actuatorGUIs = addActuators(parentContext.model, parentContext.simulation, parentContext.params);
  parentContext.updateGUICallbacks.push((model, simulation, params) => {
    for (let i = 0; i < actuatorGUIs.length; i++) {
      actuatorGUIs[i].destroy();
    }
    actuatorGUIs = addActuators(model, simulation, parentContext.params);
  });
  actuatorFolder.close();

  // Add function that resets the camera to the default position.
  // Can be triggered by pressing ctrl + A.
  document.addEventListener('keydown', (event) => {
    if (event.ctrlKey && event.code === 'KeyA') {
      // TODO: Use free camera parameters from MuJoCo
      parentContext.camera.position.set(2.0, 1.7, 1.7);
      parentContext.controls.target.set(0, 0.7, 0);
      parentContext.controls.update(); 
      event.preventDefault();
    }
  });
  actionInnerHTML += 'Reset free camera<br>';
  keyInnerHTML += 'Ctrl A<br>';

  parentContext.gui.open();
}


/** Compiles an MJCF file into a Model, throwing on any compile failure.
 *
 * Detecting failure here is awkward, because none of the obvious signals work:
 *
 *   - load_from_xml does NOT reliably throw. For most *semantic* errors
 *     (wrong size arity, duplicate names, unresolved actuator target) it
 *     returns a Model wrapping a NULL mjModel*.
 *   - model.ptr() is not callable at all — embind never registered mjModel*,
 *     so it raises "Cannot call Model.ptr due to unbound types: P8mjModel_".
 *   - Reading fields off the null model does not trap, it returns garbage
 *     from low memory (nq came back as 1668509029 in testing). So a field
 *     sanity-check would silently accept a broken model.
 *
 * What is reliable is stdout: finish() printf's the error buffer, and it is
 * only called on failure (src/main.template.cc:17-35). Measured over 16 broken
 * models plus the primitives scene and the full ur5e scene (30 geoms, 20
 * meshes, a texture): zero false negatives, zero false positives.
 *
 * Caveat on message *quality*, which is a limitation of the shipped binary:
 * src/CMakeLists.txt links with EXCEPTION_CATCHING_ALLOWED=['load_from_xml'],
 * which strips the catch handler inside mj_loadXML that would normally turn an
 * internal mjXError into readable text. So tinyxml2 parse errors arrive with
 * full detail, while MJCF semantic errors arrive as an empty string or a bare
 * "mjXError". Rebuilding to fix that is blocked: main.genned.cc is generated
 * against an older MuJoCo than include/ (references tex_rgb, nmeshtexvert,
 * nstack, mjtCollision, ...), so the bindings need porting to 3.3.2 first.
 * Until then, callers should pre-validate semantics in JS — see the scene
 * validator on the agent side, which owns the checks MuJoCo cannot explain.
 *
 * If a *valid* model is ever rejected here, the cause is MuJoCo printing a
 * non-fatal warning during compile; the warning text will be in err.message.
 *
 * @param {mujoco} mujoco The mujoco namespace object
 * @param {string} path Absolute path inside the Emscripten FS, e.g. /working/foo/scene.xml
 * @returns {Model}
 */
export function compileModel(mujoco, path) {
  clearMjLog();

  let model = null;
  let thrown = null;
  try {
    model = mujoco.Model.load_from_xml(path);
  } catch (e) {
    thrown = e;
  }
  // Count lines, don't test the text: a failed compile often prints a single
  // EMPTY line (MuJoCo left the error buffer blank — see the caveat above), and
  // that empty line is still the signal. Testing truthiness of the joined text
  // silently accepts every one of those models.
  const lines = drainMjLog();
  const printed = lines.join('\n').trim();

  if (thrown !== null || lines.length > 0) {
    const err = new Error(formatCompileFailure(printed, thrown));
    err.code = 'MJCF_COMPILE_ERROR';
    err.mujocoDiagnostic = printed;          // '' when MuJoCo gave us nothing
    throw err;
  }

  return model;
}

function formatCompileFailure(printed, thrown) {
  if (printed) return printed;

  // Thrown-but-silent: the embind wrapper stringifies mjXError to just its type
  // name, and getExceptionMessage() raises on it, so there is no text to
  // recover. Say so plainly rather than surfacing "mjXError" as if it were a
  // diagnostic — a caller (or a model) trying to act on it needs to know the
  // reason is genuinely unavailable, not just terse.
  const raw = thrown && thrown.message ? thrown.message : String(thrown ?? '');
  // The official 3.14 build throws a real Error carrying MuJoCo's own text ("MuJoCo
  // Error: Loading error: XML Error: plugin mujoco.pid not found"). That IS the
  // reason; prefixing it with "did not report a reason" told the reader the opposite.
  const reported = /\b(MuJoCo Error|XML Error|Loading error)\b/.exec(raw);
  if (reported) {
    return `MuJoCo rejected this model: ${raw.slice(reported.index).replace(/^(MuJoCo Error: )?(Loading error: )?/, '').trim()}`;
  }
  const detail = raw && raw !== 'mjXError' ? ` (${raw})` : '';
  return 'MuJoCo rejected this model but did not report a reason' + detail +
    '. This is usually a structural problem: a geom size with the wrong number ' +
    'of values for its type, a duplicate name, a reference to an asset or joint ' +
    'that does not exist, or an element in the wrong place.';
}

/**
 * Decodes `count` names out of `model.names` using an address table.
 *
 * `model.names` is one packed buffer of NUL-terminated strings and each `name_*adr`
 * entry is a **byte offset** into it. The only correct way to read one is to slice
 * from that offset and stop at the first NUL:
 *
 *     decoder.decode(model.names.subarray(addr)).split('\0')[0]
 *
 * Three call sites in pythonIntegration.js instead did
 * `decode(model.names).split('\0')[addr]`, treating the byte offset as an index into
 * the split array. That is almost always out of range, so the fallback fired every
 * time and `get_sensor_names()` returned ["sensor_0", "sensor_1", ...] rather than the
 * real names from the XML. `mujocoUtils.js`'s body-name assignment had the same bug.
 *
 * Do NOT reach for the WASM's `id2name` as an alternative: for any unnamed object
 * `mj_id2name` returns NULL and the binding does `std::string(NULL)`, which reads from
 * wasm address 0 — ur5e's unnamed visual geoms come back as the literal string
 * "emsc". `name2id` is safe (it returns -1 on a miss); id→name must always go through
 * an address table.
 *
 * @param {Model} model
 * @param {Int32Array} adrArray e.g. model.name_jntadr
 * @param {number} count e.g. model.njnt
 * @param {string} fallbackPrefix used when an object has no name
 * @returns {string[]}
 */
export function readNames(model, adrArray, count, fallbackPrefix) {
  const out = [];
  if (!model || !adrArray || !(count > 0)) return out;
  for (let i = 0; i < count; i++) {
    const addr = adrArray[i];
    let name = '';
    if (Number.isInteger(addr) && addr >= 0 && addr < model.names.length) {
      name = TEXT_DECODER.decode(model.names.subarray(addr)).split(NULL_CHAR)[0] || '';
    }
    out.push(name || `${fallbackPrefix}_${i}`);
  }
  return out;
}

/** Reads the names of a model's actuators and joints out of model.names.
 *
 * The return shape is asserted in three test suites and travels over postMessage in
 * ParentBridge — keep it. New callers should use readNames() directly.
 *
 * @param {Model} model
 * @returns {{ actuatorNames: string[], jointNames: string[] }}
 */
export function readModelNames(model) {
  return {
    actuatorNames: readNames(model, model.name_actuatoradr, model.nu, 'actuator'),
    jointNames: readNames(model, model.name_jntadr, model.njnt, 'joint'),
  };
}

/** Loads a scene for MuJoCo
 * @param {mujoco} mujoco This is a reference to the mujoco namespace object
 * @param {string} filename This is the name of the .xml file in the /working/ directory of the MuJoCo/Emscripten Virtual File System
 * @param {RoboSpaceDemo} parent The three.js Scene Object to add the MuJoCo model elements to
 */
export async function loadSceneFromURL(mujoco, filename, parent) {
    // Compile FIRST, before destroying anything.
    //
    // This used to free and null model/state/simulation up front and only then
    // compile, which made a compile failure catastrophic in two ways: the caller was
    // left with a null model (and render() dereferenced it, killing the animation
    // loop for the session), and the previously working scene was already gone.
    //
    // Compiling first makes a failed load a true no-op — the old robot keeps
    // rendering and stepping while the caller repairs its XML, which is exactly what
    // the agent's compile-fail-and-repair loop needs. Safe even though the caller
    // may already have rmrf'd the scene directory (sceneWriter.writeGeneratedScene
    // does), because the live model lives in WASM memory, not in MEMFS.
    const newModel = compileModel(mujoco, "/working/"+filename);

    // Past this point the load cannot fail on the model itself, so it is safe to
    // tear down the old one.
    if (parent.simulation != null) {
      parent.simulation.free();
      parent.model      = null;
      parent.state      = null;
      parent.simulation = null;
    }
    // A drag captured against the old model holds a bodyID that means nothing in the
    // new one; left in place it becomes a NaN force applied to whatever body now
    // happens to sit at that index.
    if (parent.dragStateManager && typeof parent.dragStateManager.reset === 'function') {
      parent.dragStateManager.reset();
    }

    // scene.background survives a load, because the scene object is reused and
    // only the "MuJoCo Root" group below is rebuilt. The Meta-World path sets it
    // to MuJoCo's grey so the policy sees the background it was trained on;
    // without this restore, that grey would follow every scene loaded after it.
    if (parent.defaultBackground && parent.scene) {
      parent.scene.background = parent.defaultBackground.clone();
      if (parent.scene.fog) parent.scene.fog.color.copy(parent.defaultBackground);
    }

    // Clean up any existing MuJoCo Root group in the three.js scene.
    //
    // Must happen BEFORE the geometry-building loop below, so a texture the next
    // scene is about to use is never disposed out from under it.
    const toRemove = [];
    parent.scene.traverse((node) => {
      if (node.name === "MuJoCo Root") {
        toRemove.push(node);
      }
    });
    for (const rootObj of toRemove) {
      const freed = disposeSceneGraph(rootObj);
      parent._lastDisposeCounts = freed;   // read by the reload-lifecycle test
    }
    parent.mujocoRoot = null;

    // Load in the state from XML (compiled above, before the teardown).
    parent.model       = newModel;
    parent.state       = new mujoco.State(parent.model);
    parent.simulation  = new mujoco.Simulation(parent.model, parent.state);

    // mj_makeData's arena is what actually grows the heap, so sample after State
    // exists rather than after the compile.
    recordHeap(parent, parent.model);

    // Every id, address and name from the previous model is now meaningless. The
    // Python side caches the model index and keys it on this, so it must change before
    // anything can read a stale entry.
    parent.modelEpoch = (parent.modelEpoch || 0) + 1;

    let model = parent.model;
    let state = parent.state;
    let simulation = parent.simulation;

    // Decode the null-terminated string names.
    let fullString = TEXT_DECODER.decode(model.names);
    let names = fullString.split(NULL_CHAR);

    // Create the root object.
    let mujocoRoot = new THREE.Group();
    mujocoRoot.name = "MuJoCo Root"
    parent.scene.add(mujocoRoot);

    /** @type {Object.<number, THREE.Group>} */
    let bodies = {};
    /** @type {Object.<number, THREE.BufferGeometry>} */
    let meshes = {};
    /** @type {THREE.Light[]} */
    let lights = [];

    // Default material definition.
    let material = new THREE.MeshPhysicalMaterial();
    material.color = new THREE.Color(1, 1, 1);

    // Per material: does its texture repeat per metre (texuniform) or per object?
    // Read once: on the official build the array is rebuilt from per-element
    // accessors on every access (mujocoCompat.js). A build that cannot read it at
    // all falls back to "per object", which is what this code always assumed.
    let texUniform = null;
    try { texUniform = model.mat_texuniform || null; } catch (_) { texUniform = null; }

    // Loop through the MuJoCo geoms and recreate them in three.js.
    for (let g = 0; g < model.ngeom; g++) {
      // Only visualize geom groups up to 2 (same default behavior as simulate).
      if (!(model.geom_group[g] < 3)) { continue; }

      // Get the body ID and type of the geom.
      let b = model.geom_bodyid[g];
      let type = model.geom_type[g];
      let size = [
        model.geom_size[(g*3) + 0],
        model.geom_size[(g*3) + 1],
        model.geom_size[(g*3) + 2]
      ];

      // Create the body if it doesn't exist.
      if (!(b in bodies)) {
        bodies[b] = new THREE.Group();
        bodies[b].name = names[model.name_bodyadr[b]];
        bodies[b].bodyID = b;
        bodies[b].has_custom_mesh = false;
      }

      // Set the default geometry. In MuJoCo, this is a sphere.
      let geometry = new THREE.SphereGeometry(size[0] * 0.5);
      if (type == mujoco.mjtGeom.mjGEOM_PLANE.value) {
        // Special handling for plane later.
      } else if (type == mujoco.mjtGeom.mjGEOM_HFIELD.value) {
        // Terrain. It used to draw a small sphere, so locomotion scenes on uneven
        // ground showed the robot walking on nothing.
        geometry = hfieldGeometry(model, model.geom_dataid[g]) || geometry;
      } else if (type == mujoco.mjtGeom.mjGEOM_SPHERE.value) {
        geometry = new THREE.SphereGeometry(size[0]);
      } else if (type == mujoco.mjtGeom.mjGEOM_CAPSULE.value) {
        geometry = new THREE.CapsuleGeometry(size[0], size[1] * 2.0, 20, 20);
      } else if (type == mujoco.mjtGeom.mjGEOM_ELLIPSOID.value) {
        geometry = new THREE.SphereGeometry(1); // Stretch this below
      } else if (type == mujoco.mjtGeom.mjGEOM_CYLINDER.value) {
        geometry = new THREE.CylinderGeometry(size[0], size[0], size[1] * 2.0);
      } else if (type == mujoco.mjtGeom.mjGEOM_BOX.value) {
        geometry = new THREE.BoxGeometry(size[0] * 2.0, size[2] * 2.0, size[1] * 2.0);
      } else if (type == mujoco.mjtGeom.mjGEOM_MESH.value) {
        let meshID = model.geom_dataid[g];

        if (!(meshID in meshes)) {
          geometry = new THREE.BufferGeometry(); // TODO: Populate the Buffer Geometry with Generic Mesh Data

          let vertex_buffer = model.mesh_vert.subarray(
             model.mesh_vertadr[meshID] * 3,
            (model.mesh_vertadr[meshID]  + model.mesh_vertnum[meshID]) * 3);
          for (let v = 0; v < vertex_buffer.length; v+=3){
            //vertex_buffer[v + 0] =  vertex_buffer[v + 0];
            let temp             =  vertex_buffer[v + 1];
            vertex_buffer[v + 1] =  vertex_buffer[v + 2];
            vertex_buffer[v + 2] = -temp;
          }

          let normal_buffer = model.mesh_normal.subarray(
             model.mesh_vertadr[meshID] * 3,
            (model.mesh_vertadr[meshID]  + model.mesh_vertnum[meshID]) * 3);
          for (let v = 0; v < normal_buffer.length; v+=3){
            //normal_buffer[v + 0] =  normal_buffer[v + 0];
            let temp             =  normal_buffer[v + 1];
            normal_buffer[v + 1] =  normal_buffer[v + 2];
            normal_buffer[v + 2] = -temp;
          }

          let triangle_buffer = model.mesh_face.subarray(
             model.mesh_faceadr[meshID] * 3,
            (model.mesh_faceadr[meshID]  + model.mesh_facenum[meshID]) * 3);
          geometry.setAttribute("position", new THREE.BufferAttribute(vertex_buffer, 3));
          geometry.setAttribute("normal"  , new THREE.BufferAttribute(normal_buffer, 3));

          // Only attach uvs when the mesh actually has them. MuJoCo sets
          // mesh_texcoordadr to -1 for a mesh with no texture coordinates, and
          // subarray(-2, ...) does not error -- a negative start counts from the
          // end, so it quietly returns a SHORT array. The old code then set a uv
          // attribute claiming 0 vertices against however many positions the
          // mesh has, and WebGL rejected every draw call with
          //
          //   GL_INVALID_OPERATION: glDrawElements: Vertex buffer is not big
          //   enough for the draw call
          //
          // All 16 meshes in Meta-World's drawer scene have texcoordadr = -1, so
          // the whole scene rendered as errors. A mesh without uvs simply does
          // not get the attribute; three.js is fine with that.
          const uvAdr = model.mesh_texcoordadr[meshID];
          if (uvAdr >= 0) {
            const uv_buffer = model.mesh_texcoord.subarray(
              uvAdr * 2, (uvAdr + model.mesh_vertnum[meshID]) * 2);
            if (uv_buffer.length === model.mesh_vertnum[meshID] * 2) {
              geometry.setAttribute("uv", new THREE.BufferAttribute(uv_buffer, 2));
            }
          }
          geometry.setIndex    (Array.from(triangle_buffer));
          meshes[meshID] = geometry;
        } else {
          geometry = meshes[meshID];
        }

        bodies[b].has_custom_mesh = true;
      }
      // Done with geometry creation.

      // Set the Material Properties of incoming bodies
      let texture = undefined;
      let color = [
        model.geom_rgba[(g * 4) + 0],
        model.geom_rgba[(g * 4) + 1],
        model.geom_rgba[(g * 4) + 2],
        model.geom_rgba[(g * 4) + 3]];
      if (model.geom_matid[g] != -1) {
        let matId = model.geom_matid[g];
        color = [
          model.mat_rgba[(matId * 4) + 0],
          model.mat_rgba[(matId * 4) + 1],
          model.mat_rgba[(matId * 4) + 2],
          model.mat_rgba[(matId * 4) + 3]];

        // Construct Texture from model.tex_rgb
        texture = undefined;
        let texId = model.mat_texid[matId];
        if (texId != -1) {
          let width    = model.tex_width [texId];
          let height   = model.tex_height[texId];
          let offset   = model.tex_adr   [texId];
          let rgbArray = model.tex_rgb   ;
          // Channels per texel. The official build stores PNGs with alpha as 4
          // channels and grey images as 1 (tex_nchannel); reading every texture as RGB
          // scrambled those. The legacy build has no tex_nchannel and is always 3.
          const nch = (model.tex_nchannel && model.tex_nchannel[texId] > 0) ? model.tex_nchannel[texId] : 3;

          // ADD BOUNDS CHECKING HERE - This is the fix for the error
          if (rgbArray && offset >= 0 && width > 0 && height > 0) {
            let totalPixels = width * height;
            let requiredRGBLength = offset + (totalPixels * nch);

            // Check if we have enough data in the RGB array
            if (rgbArray.length >= requiredRGBLength) {
              let rgbaArray = new Uint8Array(width * height * 4);
              for (let p = 0; p < totalPixels; p++){
                let rgbIndex = offset + (p * nch);
                if (nch >= 3) {
                  rgbaArray[(p * 4) + 0] = rgbArray[rgbIndex + 0];
                  rgbaArray[(p * 4) + 1] = rgbArray[rgbIndex + 1];
                  rgbaArray[(p * 4) + 2] = rgbArray[rgbIndex + 2];
                  rgbaArray[(p * 4) + 3] = nch === 4 ? rgbArray[rgbIndex + 3] : 255;
                } else {
                  const v = rgbArray[rgbIndex];
                  rgbaArray[(p * 4) + 0] = v;
                  rgbaArray[(p * 4) + 1] = v;
                  rgbaArray[(p * 4) + 2] = v;
                  rgbaArray[(p * 4) + 3] = nch === 2 ? rgbArray[rgbIndex + 1] : 255;
                }
              }
              texture = new THREE.DataTexture(rgbaArray, width, height, THREE.RGBAFormat, THREE.UnsignedByteType);
              // Tiling comes from the material, not from a guess. This used to
              // be `texId == 2 ? 50 : 1`, which is a scene-specific accident:
              // in Meta-World texture 2 is the floor, which MuJoCo declares as
              // texrepeat="12 12", so the browser tiled it 50x where the
              // inference board tiled it 12x. A vision policy is shown that
              // difference directly.
              let rx = model.mat_texrepeat ? model.mat_texrepeat[matId * 2]     : 1;
              let ry = model.mat_texrepeat ? model.mat_texrepeat[matId * 2 + 1] : 1;
              rx = rx > 0 ? rx : 1;
              ry = ry > 0 ? ry : 1;
              // A plane's quad has UVs 0..1 edge to edge, so the repeat is per quad.
              // MuJoCo's rule, measured with native 3.14 (docs/rendering.md): with
              // texuniform the texture repeats texrepeat times per 2 m, i.e.
              // texrepeat x half-size across the plane; without it, texrepeat times
              // across a finite plane; and an infinite plane (size 0) tiles as if its
              // half-size were 1 either way. The quad below is 100 m when infinite,
              // half-size 50. Ignoring this drew every Menagerie floor
              // (texuniform, texrepeat 5, infinite) with checks 50x too large.
              //
              // The screen ("studio") gets MuJoCo's tiling. Policy captures
              // ("mujoco") keep the tiling they have always had, until a board run
              // says the change is safe: the Panda and SO-101 policies see these
              // floors, and at 0.2 m checks this texture's 1-texel edge lines alias
              // under the capture's nearest-texel sampling, where native mipmaps
              // them. renderProfile.adopt() gives the studio copy rsStudioRepeat.
              let sx = rx, sy = ry;
              if (type == 0) {
                const hx = model.geom_size[g * 3], hy = model.geom_size[g * 3 + 1];
                const uniform = !!(texUniform && texUniform[matId]);
                if (uniform || !(hx > 0)) sx *= hx > 0 ? hx : 50;
                if (uniform || !(hy > 0)) sy *= hy > 0 ? hy : 50;
              }
              texture.repeat = new THREE.Vector2(rx, ry);
              texture.userData.rsStudioRepeat = [sx, sy];
              texture.wrapS = THREE.RepeatWrapping;
              texture.wrapT = THREE.RepeatWrapping;
              texture.needsUpdate = true;
            } else {
              console.warn(`Texture data insufficient. Required: ${requiredRGBLength}, Available: ${rgbArray ? rgbArray.length : 0}`);
              texture = undefined;
            }
          } else {
            console.warn("Texture data not available or invalid parameters:", {
              rgbArrayExists: !!rgbArray,
              rgbArrayLength: rgbArray ? rgbArray.length : 0,
              offset: offset,
              width: width,
              height: height,
              texId: texId
            });
            texture = undefined;
          }
        }
      }

      if (material.color.r != color[0] ||
          material.color.g != color[1] ||
          material.color.b != color[2] ||
          material.opacity != color[3] ||
          material.map     != texture) {
        // `map` is spread in only when there is a texture. three.js warns
        // "Material: 'map' parameter is undefined" for every explicitly-undefined
        // parameter, and most geoms are untextured — that was ~36 console warnings per
        // scene load, which buries the diagnostics people actually need to read.
        material = new THREE.MeshPhysicalMaterial({
          color: new THREE.Color(color[0], color[1], color[2]),
          transparent: color[3] < 1.0,
          opacity: color[3],
          // Spread these in only when the geom has a material. Passing an
          // explicit `undefined` is not the same as omitting a key: three.js
          // warns "THREE.Material: 'roughness' parameter is undefined" for each
          // one, which on a scene this size is hundreds of console lines that
          // bury real errors.
          ...(model.geom_matid[g] != -1 ? {
            specularIntensity:       model.mat_specular   [model.geom_matid[g]] * 0.5,
            reflectivity     :       model.mat_reflectance[model.geom_matid[g]],
            roughness        : 1.0 - model.mat_shininess  [model.geom_matid[g]],
            metalness        : 0.1,
          } : {}),
          ...(texture ? { map: texture } : {}),
        });
      }
      // The two render profiles (utils/renderProfile.js): "mujoco" keeps exactly the
      // values above for the camera capture; "studio" uses MJCF's PBR values on screen.
      if (parent.renderProfiles) {
        const mid = model.geom_matid[g];
        const has = mid != -1;
        parent.renderProfiles.adopt(material, {
          hasMaterial: has,
          specular: has ? model.mat_specular[mid] : 0.5,
          reflectance: has ? model.mat_reflectance[mid] : 0,
          shininess: has ? model.mat_shininess[mid] : 0.5,
          metallic: has && model.mat_metallic ? model.mat_metallic[mid] : -1,
          roughness: has && model.mat_roughness ? model.mat_roughness[mid] : -1,
          emission: has && model.mat_emission ? model.mat_emission[mid] : 0,
          rgb: [color[0], color[1], color[2]],
        });
      }

      let mesh = new THREE.Mesh();
      if (type == 0) {
        // A plain mesh, not a Reflector, and this is load-bearing rather than
        // cosmetic. CameraViewer.captureImage sets visible = false on every
        // isReflector object for the duration of the capture, because a
        // Reflector renders the scene into its own render target and doing that
        // inside an offscreen pass corrupts render-target and viewport state.
        // The consequence was that ground planes appeared in the viewport but
        // were absent from every captured frame -- so data collection and any
        // vision policy saw objects floating over the background.
        //
        // A matte floor is also closer to what a policy is trained on: LIBERO
        // and Meta-World frames have a textured matte ground, so a mirrored one
        // is a feature no checkpoint has ever seen.
        //
        // MuJoCo's plane size is [halfX, halfY, spacing], where 0 means
        // infinite. A fixed 100x100 quad was used here for every plane on the
        // grounds that 0 has to be handled -- but when the size is finite,
        // ignoring it makes the floor far too large, and that is not cosmetic:
        // Meta-World's floor is size="4 4 .1", an 8x8 quad, so 100x100 is
        // 12.5x oversized per axis and fills with lit floor what should be
        // empty background. Measured against the board's corner4 render, the
        // nine tiles of its 8x8 luma grid that are pure background came back
        // +21.5 of 255 too bright for exactly this reason.
        //
        // So honour a finite size and keep the large quad only for the
        // genuinely infinite case.
        const gsx = model.geom_size[g * 3], gsy = model.geom_size[g * 3 + 1];
        const planeW = gsx > 0 ? gsx * 2 : 100;
        const planeH = gsy > 0 ? gsy * 2 : 100;
        // Lay the quad in the plane's own XY (three's XZ) by rotating the
        // geometry, not the mesh, so the mesh's quaternion is free to take the
        // geom's orientation below like every other type. Rotating the mesh and
        // then skipping geom_quat for planes drew every plane horizontal at the
        // origin's heading — wrong as soon as a room is turned around a robot
        // (environmentComposer.js rotates the whole room by the robot's yaw).
        const planeGeometry = new THREE.PlaneGeometry(planeW, planeH);
        planeGeometry.rotateX( - Math.PI / 2 );
        mesh = new THREE.Mesh(planeGeometry, material);
      } else {
        mesh = new THREE.Mesh(geometry, material);
      }

      // Planes receive shadows but never cast them. This was `g == 0`, which
      // assumed the floor is geom 0: in a composed environment it is not, and
      // the robot's first geom never cast a shadow.
      mesh.castShadow = type != 0;
      mesh.receiveShadow = type != 7;
      mesh.bodyID = b;
      bodies[b].add(mesh);
      getPosition  (model.geom_pos, g, mesh.position  );
      getQuaternion(model.geom_quat, g, mesh.quaternion);
      if (type == 4) { mesh.scale.set(size[0], size[2], size[1]) } // Stretch the Ellipsoid
    }

    // Parse tendons.
    let tendonMat = new THREE.MeshPhongMaterial();
    tendonMat.color = new THREE.Color(0.8, 0.3, 0.3);
    mujocoRoot.cylinders = new THREE.InstancedMesh(
        new THREE.CylinderGeometry(1, 1, 1),
        tendonMat, 1023);
    mujocoRoot.cylinders.receiveShadow = true;
    mujocoRoot.cylinders.castShadow    = true;
    mujocoRoot.add(mujocoRoot.cylinders);
    mujocoRoot.spheres = new THREE.InstancedMesh(
        new THREE.SphereGeometry(1, 10, 10),
        tendonMat, 1023);
    mujocoRoot.spheres.receiveShadow = true;
    mujocoRoot.spheres.castShadow    = true;
    mujocoRoot.add(mujocoRoot.spheres);

    // Parse lights.
    for (let l = 0; l < model.nlight; l++) {
      let light = new THREE.SpotLight();
      if (model.light_directional[l]) {
        light = new THREE.DirectionalLight();
      } else {
        light = new THREE.SpotLight();
      }

      // Use the diffuse color specified in the MuJoCo model
      const diffuse = model.light_diffuse.subarray(l * 3, (l + 1) * 3);
      light.color.setRGB(diffuse[0], diffuse[1], diffuse[2]);

      light.decay = model.light_attenuation[l] * 100;
      light.penumbra = 0.5;
      light.castShadow = true; // default false

      light.shadow.mapSize.width = 1024; // default
      light.shadow.mapSize.height = 1024; // default
      light.shadow.camera.near = 1; // default
      light.shadow.camera.far = 10; // default
      //bodies[model.light_bodyid()].add(light);
      if (bodies[0]) {
        bodies[0].add(light);
      } else {
        mujocoRoot.add(light);
      }
      lights.push(light);
    }
    if (model.nlight == 0) {
      let light = new THREE.DirectionalLight();
      mujocoRoot.add(light);
    }

    for (let b = 0; b < model.nbody; b++) {
      //let parent_body = model.body_parentid()[b];
      if (b == 0 || !bodies[0]) {
        mujocoRoot.add(bodies[b]);
      } else if(bodies[b]){
        bodies[0].add(bodies[b]);
      } else {
        console.log("Body without Geometry detected; adding to bodies", b, bodies[b]);
        bodies[b] = new THREE.Group(); bodies[b].name = names[b + 1]; bodies[b].bodyID = b; bodies[b].has_custom_mesh = false;
        bodies[0].add(bodies[b]);
      }
    }
  
    parent.mujocoRoot = mujocoRoot;

    return [model, state, simulation, bodies, lights]
}

/**
 * A height field as a three.js surface, in the geom's frame with this file's Y-up
 * swizzle (MuJoCo x, y, z -> three x, z, -y). MuJoCo's hfield_size is
 * [radius_x, radius_y, elevation_z, base_z]; hfield_data holds nrow x ncol elevations
 * normalised to [0, 1], row-major, row 0 at -radius_y. The base (the box under the
 * surface MuJoCo also collides with) is not drawn. Returns null when the build does
 * not expose the arrays (the legacy build).
 */
export function hfieldGeometry(model, id) {
  if (!(id >= 0) || !model.hfield_nrow || !model.hfield_data || !model.hfield_size) return null;
  const nrow = model.hfield_nrow[id];
  const ncol = model.hfield_ncol[id];
  const adr = model.hfield_adr[id];
  const [rx, ry, hz] = [model.hfield_size[id * 4], model.hfield_size[id * 4 + 1], model.hfield_size[id * 4 + 2]];
  if (!(nrow > 1 && ncol > 1)) return null;
  const pos = new Float32Array(nrow * ncol * 3);
  const uv = new Float32Array(nrow * ncol * 2);
  for (let r = 0; r < nrow; r++) {
    for (let c = 0; c < ncol; c++) {
      const i = r * ncol + c;
      const x = -rx + (2 * rx * c) / (ncol - 1);
      const y = -ry + (2 * ry * r) / (nrow - 1);
      const z = hz * model.hfield_data[adr + i];
      pos[i * 3] = x; pos[i * 3 + 1] = z; pos[i * 3 + 2] = -y;
      uv[i * 2] = c / (ncol - 1); uv[i * 2 + 1] = r / (nrow - 1);
    }
  }
  const index = [];
  for (let r = 0; r < nrow - 1; r++) {
    for (let c = 0; c < ncol - 1; c++) {
      const a = r * ncol + c, b = a + 1, d = a + ncol, e = d + 1;
      // Counter-clockwise seen from above (+three Y).
      index.push(a, b, e, a, e, d);
    }
  }
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute('position', new THREE.BufferAttribute(pos, 3));
  geometry.setAttribute('uv', new THREE.BufferAttribute(uv, 2));
  geometry.setIndex(index);
  geometry.computeVertexNormals();
  return geometry;
}

/** Downloads the scenes/examples folder to MuJoCo's virtual filesystem
 * @param {mujoco} mujoco */
export async function downloadExampleScenesFolder(mujoco) {
  let allFiles = [
    "universal_robots_ur5e/assets/base_0.obj",
    "universal_robots_ur5e/assets/base_1.obj",
    "universal_robots_ur5e/assets/forearm_0.obj",
    "universal_robots_ur5e/assets/forearm_1.obj",
    "universal_robots_ur5e/assets/forearm_2.obj",
    "universal_robots_ur5e/assets/forearm_3.obj",
    "universal_robots_ur5e/assets/shoulder_0.obj",
    "universal_robots_ur5e/assets/shoulder_1.obj",
    "universal_robots_ur5e/assets/shoulder_2.obj",
    "universal_robots_ur5e/assets/upperarm_0.obj",
    "universal_robots_ur5e/assets/upperarm_1.obj",
    "universal_robots_ur5e/assets/upperarm_2.obj",
    "universal_robots_ur5e/assets/upperarm_3.obj",
    "universal_robots_ur5e/assets/wrist1_0.obj",
    "universal_robots_ur5e/assets/wrist1_1.obj",
    "universal_robots_ur5e/assets/wrist1_2.obj",
    "universal_robots_ur5e/assets/wrist2_0.obj",
    "universal_robots_ur5e/assets/wrist2_1.obj",
    "universal_robots_ur5e/assets/wrist2_2.obj",
    "universal_robots_ur5e/assets/wrist3.obj",
    "universal_robots_ur5e/scene.xml",
    "universal_robots_ur5e/ur5e.png",
    "universal_robots_ur5e/ur5e.xml"
  ];

  const failed = [];

  // Bounded concurrency, and each body is consumed before the next request is
  // issued on that worker.
  //
  // The previous version started all 23 fetches, awaited Promise.all, and only
  // then read the bodies in a loop. That deadlocks over a real network. A
  // browser allows ~6 connections per host; fetch() resolves as soon as the
  // *headers* arrive, but the connection is not released until the *body* is
  // consumed. So Promise.all waits for 23 sets of headers, requests 7+ wait for
  // a free connection, and the connections are pinned by bodies nobody has read
  // yet. The browser buffers the small responses and frees those sockets, which
  // is why it partly works: in the failure we diagnosed, the server logged 17
  // of 23 completed and the remaining 6 never arrived at all, and the app died
  // on its 30 s boot timeout.
  //
  // It never showed up locally because on loopback every response completes
  // before the buffers can saturate.
  const CONCURRENCY = 4;
  let next = 0;
  const worker = async () => {
    while (true) {
      const i = next++;
      if (i >= allFiles.length) return;
      const rel = allFiles[i];
      let res;
      try {
        res = await fetch("./examples/scenes/" + rel);
      } catch (e) {
        failed.push(`${rel} (${e && e.message ? e.message : e})`);
        continue;
      }
      // Check the status. Without this, a 404 or 500 writes the server's error page
      // *body* into scene.xml or a .obj, and the failure resurfaces much later as an
      // inexplicable MJCF_COMPILE_ERROR pointing at the wrong thing entirely. Skip
      // the file instead: a missing asset produces a compile error that names it.
      if (!res.ok) {
        failed.push(`${rel} (HTTP ${res.status})`);
        continue;
      }

      // Read the body here, which is what frees the connection for the next
      // request. Everything after this await is synchronous, so the
      // analyzePath/mkdir/writeFile sequence cannot interleave with another
      // worker and needs no locking.
      const binary = rel.endsWith(".png") || rel.endsWith(".stl") || rel.endsWith(".skn");
      const data = binary
        ? new Uint8Array(await res.arrayBuffer())
        : await res.text();

      const split = rel.split("/");
      let working = '/working/';
      for (let f = 0; f < split.length - 1; f++) {
          working += split[f];
          if (!mujoco.FS.analyzePath(working).exists) { mujoco.FS.mkdir(working); }
          working += "/";
      }
      mujoco.FS.writeFile("/working/" + rel, data);
    }
  };
  await Promise.all(Array.from({ length: CONCURRENCY }, worker));
  if (failed.length) {
      console.error(`[robospace] ${failed.length} bundled scene file(s) failed to download:\n  `
        + failed.join('\n  '));
  }
}

/** Access the vector at index, swizzle for three.js, and apply to the target THREE.Vector3
 * @param {Float32Array|Float64Array} buffer
 * @param {number} index
 * @param {THREE.Vector3} target */
export function getPosition(buffer, index, target, swizzle = true) {
  if (swizzle) {
    return target.set(
       buffer[(index * 3) + 0],
       buffer[(index * 3) + 2],
      -buffer[(index * 3) + 1]);
  } else {
    return target.set(
       buffer[(index * 3) + 0],
       buffer[(index * 3) + 1],
       buffer[(index * 3) + 2]);
  }
}

/** Access the quaternion at index, swizzle for three.js, and apply to the target THREE.Quaternion
 * @param {Float32Array|Float64Array} buffer
 * @param {number} index
 * @param {THREE.Quaternion} target */
export function getQuaternion(buffer, index, target, swizzle = true) {
  if (swizzle) {
    return target.set(
      -buffer[(index * 4) + 1],
      -buffer[(index * 4) + 3],
       buffer[(index * 4) + 2],
      -buffer[(index * 4) + 0]);
  } else {
    return target.set(
       buffer[(index * 4) + 0],
       buffer[(index * 4) + 1],
       buffer[(index * 4) + 2],
       buffer[(index * 4) + 3]);
  }
}

/** Converts this Vector3's Handedness to MuJoCo's Coordinate Handedness
 * @param {THREE.Vector3} target */
export function toMujocoPos(target) { return target.set(target.x, -target.z, target.y); }

/** Standard normal random number generator using Box-Muller transform */
export function standardNormal() {
  return Math.sqrt(-2.0 * Math.log( Math.random())) *
         Math.cos ( 2.0 * Math.PI * Math.random()); }

