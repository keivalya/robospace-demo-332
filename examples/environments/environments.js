// examples/environments/environments.js
//
// The environment library: what each room offers a robot, in the room's own
// coordinates (origin at the centre of the floor, +x east, +y toward the back wall,
// z up, metres). The geometry itself is in the sibling .xml files; this file only
// says where a robot may be put and what to hand it.
//
// A robot is never hand-placed per robot. utils/placement.js measures the robot
// (utils/robotProfile.js) and picks one of these slots:
//
//   workstations  where a fixed-base robot goes. `rect` is the work surface
//                 [xmin, ymin, xmax, ymax] with its top at `top`; `approach` is the
//                 edge the robot stands at ('south' means the ymin edge, facing +y).
//                 mount 'surface': the robot's base sits on the surface, just inside
//                 that edge, the way an arm is clamped to a table. mount 'pedestal':
//                 the robot stands beside the edge on a pedestal the composer builds
//                 to the surface height, the way an arm is installed at a conveyor.
//                 `along` lists positions along the edge to try, as fractions.
//
//   floorAreas    where a mobile or floating robot goes: a clear circle on the floor
//                 and a heading. A robot with a reaching arm turns that arm toward
//                 `facing`; `serves` names the workstation whose surface it works at,
//                 which is where its task props are put.
//
//   camera        per slot: the direction the camera looks *from*, as an azimuth in
//                 room degrees (0 = from +x, 90 = from +y) and an elevation. Chosen by
//                 hand for each slot so that walls and racking never block the view.
//
//   props         the task objects put within the robot's reach on its surface, sized
//                 for an arm with ~0.85 m reach and scaled down for smaller robots.
//
// Bump `version` whenever a room's geometry or slots change: it is recorded in every
// saved scene (robospace_env.json) and in the physics-parity fixtures, so a stale
// reference fails loudly instead of comparing against a different room.

export const ENVIRONMENTS_VERSION = 1;

export const ENVIRONMENTS = {
  living_room: {
    id: 'living_room',
    label: 'Living room',
    version: 1,
    file: 'living_room.xml',
    description: 'Sofa, coffee table, desk and bookshelf in a 6 m by 5 m room.',
    workstations: [
      {
        id: 'desk', label: 'desk', rect: [2.1, -0.7, 2.9, 0.9], top: 0.75,
        approach: 'west', mount: 'surface', along: [0.45, 0.25, 0.7],
        camera: { azimuth: -140, elevation: 28 },
      },
      {
        id: 'coffee_table', label: 'coffee table', rect: [-0.6, 0.35, 0.6, 0.95], top: 0.45,
        approach: 'south', mount: 'surface', along: [0.5, 0.3, 0.7],
        camera: { azimuth: -65, elevation: 32 },
      },
    ],
    floorAreas: [
      { id: 'rug', label: 'rug', center: [0, -0.15], radius: 0.6, facing: 90, serves: 'coffee_table', camera: { azimuth: -60, elevation: 30 } },
      { id: 'desk_side', label: 'beside the desk', center: [1.55, 0.1], radius: 0.5, facing: 0, serves: 'desk', camera: { azimuth: -120, elevation: 30 } },
      { id: 'open_floor', label: 'open floor', center: [-0.2, -1.4], radius: 0.9, facing: 90, camera: { azimuth: -75, elevation: 30 } },
    ],
    props: [
      { name: 'cup', type: 'cylinder', size: [0.04, 0.045], mass: 0.25, rgba: [0.93, 0.92, 0.88, 1] },
      { name: 'book', type: 'box', size: [0.10, 0.07, 0.016], mass: 0.40, rgba: [0.20, 0.36, 0.56, 1] },
      { name: 'remote', type: 'box', size: [0.09, 0.025, 0.012], mass: 0.12, rgba: [0.10, 0.10, 0.11, 1] },
    ],
  },

  kitchen: {
    id: 'kitchen',
    label: 'Kitchen',
    version: 2,                // 2: the counter drawer (rs_env_drawer)
    file: 'kitchen.xml',
    description: 'Island, counter run with sink and hob, fridge and a small table in a 5 m by 4.4 m room.',
    workstations: [
      {
        id: 'island', label: 'kitchen island', rect: [-0.9, -0.5, 0.9, 0.4], top: 0.90,
        approach: 'south', mount: 'surface', along: [0.5, 0.3, 0.7],
        camera: { azimuth: -60, elevation: 32 },
      },
      {
        id: 'counter', label: 'counter', rect: [-2.5, 1.58, 1.1, 2.2], top: 0.90,
        approach: 'south', mount: 'surface', along: [0.62, 0.45, 0.25],
        camera: { azimuth: -75, elevation: 35 },
      },
    ],
    floorAreas: [
      { id: 'aisle', label: 'aisle by the counter', center: [-0.2, 1.0], radius: 0.55, facing: 90, serves: 'counter', camera: { azimuth: -40, elevation: 38 } },
      { id: 'island_front', label: 'in front of the island', center: [0.3, -1.05], radius: 0.5, facing: 90, serves: 'island', camera: { azimuth: -55, elevation: 30 } },
      { id: 'open_floor', label: 'open floor', center: [0.9, -1.55], radius: 0.65, facing: 90, camera: { azimuth: -60, elevation: 30 } },
    ],
    props: [
      { name: 'mug', type: 'cylinder', size: [0.04, 0.05], mass: 0.30, rgba: [0.76, 0.24, 0.20, 1] },
      { name: 'bowl', type: 'cylinder', size: [0.065, 0.025], mass: 0.25, rgba: [0.94, 0.93, 0.89, 1] },
      { name: 'cereal_box', type: 'box', size: [0.05, 0.025, 0.08], mass: 0.38, rgba: [0.88, 0.64, 0.18, 1] },
    ],
  },

  warehouse: {
    id: 'warehouse',
    label: 'Warehouse',
    version: 1,
    file: 'warehouse.xml',
    description: 'Racking, a conveyor, a packing bench and a dock in a 10 m by 8 m hall.',
    workstations: [
      {
        id: 'conveyor', label: 'conveyor', rect: [-3.5, -1.9, 0.5, -1.3], top: 0.80,
        approach: 'south', mount: 'pedestal', along: [0.5, 0.3, 0.7],
        camera: { azimuth: -55, elevation: 30 },
      },
      {
        id: 'packing_bench', label: 'packing bench', rect: [2.4, 1.2, 4.4, 2.0], top: 0.85,
        approach: 'south', mount: 'pedestal', along: [0.4, 0.6, 0.25],
        camera: { azimuth: -70, elevation: 30 },
      },
    ],
    floorAreas: [
      { id: 'aisle', label: 'racking aisle', center: [-1.6, 1.75], radius: 0.5, facing: -90, serves: 'rack_deck', camera: { azimuth: 0, elevation: 35 } },
      { id: 'bench_side', label: 'beside the packing bench', center: [3.4, 0.65], radius: 0.5, facing: 90, serves: 'packing_bench', camera: { azimuth: -60, elevation: 30 } },
      { id: 'dock', label: 'dock', center: [2.5, -2.4], radius: 1.2, facing: 90, camera: { azimuth: -70, elevation: 28 } },
    ],
    // Surfaces a mobile robot can work at without being mounted there.
    surfaces: [
      { id: 'rack_deck', label: 'racking deck', rect: [-4.6, 0.32, 1.4, 1.18], top: 1.00 },
    ],
    props: [
      { name: 'carton', type: 'box', size: [0.08, 0.06, 0.05], mass: 0.40, rgba: [0.72, 0.56, 0.38, 1] },
      { name: 'parcel', type: 'box', size: [0.10, 0.07, 0.03], mass: 0.30, rgba: [0.86, 0.82, 0.74, 1] },
      { name: 'tin', type: 'cylinder', size: [0.04, 0.05], mass: 0.35, rgba: [0.62, 0.64, 0.66, 1] },
    ],
  },
};

export const ENVIRONMENT_IDS = Object.keys(ENVIRONMENTS);

/** Own-property lookup: ids arrive from Python and the bridge. */
export function getEnvironment(id) {
  return Object.prototype.hasOwnProperty.call(ENVIRONMENTS, id) ? ENVIRONMENTS[id] : null;
}

/** Every surface in a room a robot could work at: workstations plus extra surfaces. */
export function surfacesOf(env) {
  return [...env.workstations, ...(env.surfaces || [])];
}

export function listEnvironments() {
  return ENVIRONMENT_IDS.map((id) => {
    const e = ENVIRONMENTS[id];
    return { id, label: e.label, version: e.version, description: e.description };
  });
}
