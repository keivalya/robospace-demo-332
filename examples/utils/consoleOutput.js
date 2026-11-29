// Keep program output literal; use semantic levels only for known diagnostics.
const LEVELS = new Set(['output', 'info', 'success', 'warn', 'error']);
export function appendConsoleLine(area, text, level = 'output', limit = 2000) {
  if (!area) return;
  const line = area.ownerDocument.createElement('div');
  line.className = `console-line console-line--${LEVELS.has(level) ? level : 'output'}`;
  line.textContent = String(text);
  area.appendChild(line);
  while (area.childElementCount > limit) area.removeChild(area.firstElementChild);
  area.scrollTop = area.scrollHeight;
}

export function showConsoleWelcome(area) {
  if (!area || area.childElementCount) return;
  const welcome = area.ownerDocument.createElement('div');
  welcome.className = 'console-welcome';
  const mark = area.ownerDocument.createElement('span');
  mark.className = 'console-welcome-mark';
  mark.setAttribute('aria-hidden', 'true');
  mark.textContent = '›_';
  const copy = area.ownerDocument.createElement('div');
  const title = area.ownerDocument.createElement('strong');
  title.textContent = 'Ready when you are.';
  const hint = area.ownerDocument.createElement('p');
  hint.textContent = 'Press Run and see what happens.';
  copy.append(title, hint);
  welcome.append(mark, copy);
  area.appendChild(welcome);
}
