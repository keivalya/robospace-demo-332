import test from 'node:test';
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { execFileSync } from 'node:child_process';
import * as Blockly from 'blockly';
import { pythonGenerator } from 'blockly/python';
import { BlockEditor } from '../examples/utils/BlockEditor.js';
import { validateBlockProgram, blockProgramWorkspace } from '../examples/utils/blockProgram.js';

globalThis.Blockly = { ...Blockly, Python: pythonGenerator };
globalThis.window = { Blockly: globalThis.Blockly };
const editor = Object.create(BlockEditor.prototype);
editor.initCustomBlocks();
editor.workspace = new Blockly.Workspace();
editor.resize = () => {};
const program = { version: 1, statements: [
  { type: 'robospace_print', fields: { TEXT: 'Say "hello"\\ and return' } },
  { type: 'controls_repeat_ext', times: 3, statements: [{ type: 'robospace_sleep', fields: { SECONDS: 0.1 } }] },
  { type: 'robospace_joint_set', fields: { JOINT: 'joint"name', ANGLE: 30 } },
] };

test('proposal contracts are identical across parent and simulator', () => {
  assert.equal(readFileSync(new URL('../examples/utils/blockProgram.js',import.meta.url),'utf8'),readFileSync(new URL('../../robospace-nextjs/src/lib/agent/blockProgram.js',import.meta.url),'utf8'));
  assert.throws(()=>validateBlockProgram({version:1,statements:[{type:'unknown'}]}));
  assert.throws(()=>validateBlockProgram({version:1,statements:[{type:'robospace_sleep',fields:{SECONDS:Infinity}}]}));
  assert.throws(()=>validateBlockProgram({version:1,statements:[{type:'controls_repeat_ext',times:1000,statements:[]}]}));
});

test('real Blockly generates parseable Python and preserves editable blocks on save/load',()=>{
  editor.applyProgram(program);
  const script=editor.generatePython();
  assert.ok(script.includes('for count in range(3)'));
  assert.ok(script.includes('wait(0.1)'));
  execFileSync('python3',['-c','import ast,sys; ast.parse(sys.stdin.read())'],{input:script});
  const state=editor.serialize();
  const restored=Object.create(BlockEditor.prototype);
  restored.workspace=new Blockly.Workspace();restored.resize=()=>{};
  restored.restore(JSON.parse(JSON.stringify(state)));
  assert.equal(restored.generatePython(),script);
  assert.equal(restored.workspace.getAllBlocks(false).length,5);
  const before=restored.generatePython();
  assert.throws(()=>restored.restore({blocks:{languageVersion:0,blocks:[{type:'not_a_registered_block'}]}}));
  assert.equal(restored.generatePython(),before);
  restored.workspace.dispose();
});

test('empty block proposals clear only the workspace and run nothing',()=>{
  assert.deepEqual(blockProgramWorkspace({version:1,statements:[]}).blocks.blocks,[]);
  editor.applyProgram({version:1,statements:[]});
  assert.equal(editor.workspace.getAllBlocks(false).length,0);
});
test.after(()=>editor.workspace.dispose());
