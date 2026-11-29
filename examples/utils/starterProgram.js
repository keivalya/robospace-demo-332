// Shared by cold project creation and the editor's Reset action.
export const STARTER_SCRIPT = 'print("Hello, RoboSpace!")\nrobot.arm.move_to([0.4, 0.0, 0.25])\n';
export function freshEditorState() {
  return { mode: 'python', python: STARTER_SCRIPT, workspace: { blocks: { languageVersion: 0, blocks: [] } } };
}
