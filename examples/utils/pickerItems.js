// examples/utils/pickerItems.js
//
// What the toolbar's two pickers show: the Robot <select>'s options, and how each
// option of either select becomes a tile (tilePicker.js `describe`).
//
// The catalog comes in as an argument rather than a static import. main.js imports
// robotCatalog.js with its ?v= cache-buster, and a static import here would resolve
// without one and could serve a stale catalog after a re-render.

export const DEFAULT_ROBOT_SCENE = 'universal_robots_ur5e/scene.xml';

/**
 * @param {{catalog: object, groups: {id: string, label: string}[], rooms: object,
 *   thumbUrl?: (rel: string) => string|null}} deps  robotCatalog.js's exports
 */
export function makePickerItems({ catalog, groups, rooms, thumbUrl = (rel) => rel || null }) {
  /**
   * Fill the Robot <select>: the default robot first, then one optgroup per filter
   * group in order, each in Menagerie order. `current` is marked selected.
   */
  function buildRobotOptions(select, models, current) {
    const doc = select.ownerDocument;
    select.textContent = '';
    const add = (parent, value, text) => {
      const option = doc.createElement('option');
      option.value = value;
      option.textContent = text;
      if (value === current) option.selected = true;
      parent.appendChild(option);
    };
    const nameOf = (m) => catalog[m.xml_path]?.name || `${m.name} — ${m.maker}`;

    const first = doc.createElement('optgroup');
    first.label = 'Default';
    add(first, DEFAULT_ROBOT_SCENE, catalog[DEFAULT_ROBOT_SCENE]?.name || 'Universal Robots UR5e');
    select.appendChild(first);

    const byGroup = new Map(groups.map((g) => [g.id, []]));
    for (const m of Array.isArray(models) ? models : []) {
      if (!m.xml_path || m.xml_path === DEFAULT_ROBOT_SCENE) continue;
      (byGroup.get(catalog[m.xml_path]?.group) || byGroup.get('more'))?.push(m);
    }
    for (const g of groups) {
      const list = byGroup.get(g.id);
      if (!list?.length) continue;
      const optGroup = doc.createElement('optgroup');
      optGroup.label = `${g.label} (${list.length})`;
      for (const m of list) add(optGroup, m.xml_path, nameOf(m));
      select.appendChild(optGroup);
    }
  }

  /** A Robot-picker tile: catalog robots by name, anything else under "Yours". */
  function describeRobot(option) {
    const entry = catalog[option.value];
    if (entry) {
      const facts = [entry.name];
      if (entry.dof) facts.push(`${entry.dof} DoF`);
      if (entry.unavailable) facts.push(entry.unavailable);
      else if (entry.downloadBytes && option.value !== DEFAULT_ROBOT_SCENE) {
        facts.push(`~${Math.max(1, Math.round(entry.downloadBytes / 1e6))} MB download on first use`);
      }
      return {
        label: entry.model,
        // Menagerie names no maker for a few models; their DoF says more than a
        // category that repeats the name ("UMI Gripper / Gripper").
        sublabel: entry.unavailable ? 'Unavailable'
          : (entry.maker || (entry.dof ? `${entry.dof} DoF` : entry.category)),
        title: facts.join(' · '),
        thumb: thumbUrl(entry.thumb),
        glyph: 'robot',
        group: entry.group,
        search: [entry.name, entry.model, entry.maker, entry.category, option.value.split('/')[0]].join(' '),
        unavailable: entry.unavailable || null,
      };
    }
    // Uploads and custom scenes. ParentBridge._ensureSceneOption names them from the
    // file's <mujoco model>, or "Custom: <scene>"; old snapshots can leave a bare path.
    const text = (option.textContent || option.value || '').replace(/^Custom:\s*/, '').trim();
    const fromPath = /^custom_scenes\/([^/]+)\//.exec(text);
    const label = fromPath ? fromPath[1] : text;
    const upload = option.value.startsWith('custom_scenes/');
    return {
      label,
      sublabel: upload ? 'Uploaded' : 'Custom scene',
      title: `${label} · ${option.value}`,
      thumb: null,
      glyph: 'robot',
      group: 'yours',
      search: `${label} ${option.value}`,
    };
  }

  /**
   * An Environment card. environmentUI.mount() puts the room's description in the
   * option's title. "Robot only" ('') shows whichever robot `robotOption` is.
   */
  function describeRoom(option, robotOption) {
    if (!option.value) {
      const robot = robotOption ? describeRobot(robotOption) : null;
      return {
        label: 'Robot only',
        sublabel: 'No room: the robot in its own scene.',
        title: 'The robot alone, the way it loads from the Robot picker',
        thumb: robot?.thumb || null,
        glyph: 'robot',
        stage: 'floor',
      };
    }
    return {
      label: option.textContent,
      sublabel: option.title,
      title: option.title,
      thumb: thumbUrl(rooms[option.value]),
      glyph: 'room',
    };
  }

  return { buildRobotOptions, describeRobot, describeRoom };
}
