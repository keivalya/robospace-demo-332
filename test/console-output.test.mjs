import { test } from 'node:test';
import assert from 'node:assert/strict';
import { parseHTML } from 'linkedom';
import { appendConsoleLine, showConsoleWelcome } from '../examples/utils/consoleOutput.js';

test('console keeps output literal and preserves lines while bounding the tail', () => {
  const { document } = parseHTML('<div id="output"></div>');
  const area = document.getElementById('output');
  appendConsoleLine(area, '<img src=x onerror=alert(1)>\nnext line', 'error');
  assert.equal(area.querySelector('img'), null);
  assert.equal(area.firstElementChild.textContent, '<img src=x onerror=alert(1)>\nnext line');
  assert.ok(area.firstElementChild.classList.contains('console-line--error'));
  appendConsoleLine(area, 'user output', 'success injected-class');
  assert.equal(area.lastElementChild.className, 'console-line console-line--output');
  appendConsoleLine(area, 'done', 'success', 2);
  assert.equal(area.childElementCount, 2);
  assert.equal(area.firstElementChild.textContent, 'user output');
  assert.ok(area.lastElementChild.classList.contains('console-line--success'));
});

test('welcome is brief, does not replace diagnostics, and never inserts a program', () => {
  const { document } = parseHTML('<div id="output"></div>');
  const area = document.getElementById('output');
  showConsoleWelcome(area);
  assert.equal(area.querySelector('strong').textContent, 'Ready when you are.');
  assert.equal(area.querySelector('p').textContent, 'Press Run and see what happens.');
  showConsoleWelcome(area);
  assert.equal(area.childElementCount, 1);
  area.replaceChildren();
  appendConsoleLine(area, 'Startup diagnostic', 'error');
  showConsoleWelcome(area);
  assert.equal(area.textContent, 'Startup diagnostic');
});
