// Shared verbatim with the simulator's examples/utils/blockProgram.js.
// Proposals describe known blocks; no source strings or automatic execution.
export const BLOCK_STATEMENTS = Object.freeze({
  robospace_arm_move: { X: [-10, 10], Y: [-10, 10], Z: [-10, 10] },
  robospace_arm_home: {}, robospace_gripper_open: {}, robospace_gripper_close: {},
  robospace_gripper_set: { POS: [0, 0.2] },
  robospace_base_drive: { VX: [-10, 10], WZ: [-10, 10], DURATION: [0, 60] },
  robospace_base_stop: {}, robospace_joint_set: { JOINT: 80, ANGLE: [-360, 360] },
  robospace_sleep: { SECONDS: [0, 60] }, robospace_print: { TEXT: 500 },
});

export function validateBlockProgram(program) {
  if (!program || program.version !== 1 || !Array.isArray(program.statements)) throw new Error('Invalid block program.');
  let count = 0;
  function statements(items, depth) {
    if (!Array.isArray(items) || depth > 8) throw new Error('Block nesting is too deep.');
    return items.map(item => {
      if (++count > 200 || !item || typeof item.type !== 'string') throw new Error('Too many or invalid blocks.');
      if (item.type === 'controls_repeat_ext') {
        if (!Number.isSafeInteger(item.times) || item.times < 1 || item.times > 100) throw new Error('Repeat count must be between 1 and 100.');
        return { type: item.type, times: item.times, statements: statements(item.statements, depth + 1) };
      }
      if (!Object.hasOwn(BLOCK_STATEMENTS, item.type)) throw new Error(`Unsupported block: ${item.type}`);
      const spec = BLOCK_STATEMENTS[item.type], fields = {};
      for (const [name, range] of Object.entries(spec)) {
        const value = item.fields?.[name];
        if (Array.isArray(range)) {
          if (typeof value !== 'number' || !Number.isFinite(value) || value < range[0] || value > range[1]) throw new Error(`Invalid ${name} for ${item.type}.`);
        } else if (typeof value !== 'string' || value.length > range || (name === 'JOINT' && !value.trim())) throw new Error(`Invalid ${name} for ${item.type}.`);
        fields[name] = value;
      }
      return { type: item.type, fields };
    });
  }
  return { version: 1, statements: statements(program.statements, 0) };
}

export function blockProgramWorkspace(value) {
  const program = validateBlockProgram(value);
  function sequence(items) {
    let next = null;
    for (const item of [...items].reverse()) {
      const block = item.type === 'controls_repeat_ext' ? {
        type: item.type, inputs: {
          TIMES: { shadow: { type: 'math_number', fields: { NUM: item.times } } },
          ...(item.statements.length ? { DO: { block: sequence(item.statements) } } : {}),
        },
      } : { type: item.type, fields: item.fields };
      if (next) block.next = { block: next };
      next = block;
    }
    return next;
  }
  const first = sequence(program.statements);
  return { blocks: { languageVersion: 0, blocks: first ? [{ ...first, x: 30, y: 30 }] : [] } };
}
