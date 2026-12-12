// tools/browser/cdpPage.mjs
//
// The real simulator page in headless Chrome, driven over the DevTools protocol with
// nothing installed: Node's built-in WebSocket and fetch. Serves a checkout (`root`)
// with a static server, and this repo's examples/utils/ under /__harness/ so
// measurement code can be imported into any checkout's page.
//
// switch-fuzz.mjs predates this and carries its own copy; new tools use this.
//
// Always: a separate --user-data-dir (never the user's Chrome profile), a timeout on
// every wait, and close() to kill Chrome and the server.

import http from 'node:http';
import fs from 'node:fs';
import path from 'node:path';
import { spawn } from 'node:child_process';
import { fileURLToPath } from 'node:url';

const REPO = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '../..');
const TYPES = {
  '.html': 'text/html; charset=utf-8', '.js': 'text/javascript; charset=utf-8', '.mjs': 'text/javascript; charset=utf-8',
  '.css': 'text/css; charset=utf-8', '.json': 'application/json', '.wasm': 'application/wasm', '.xml': 'text/xml',
  '.png': 'image/png', '.webp': 'image/webp', '.svg': 'image/svg+xml', '.jpg': 'image/jpeg', '.py': 'text/plain',
};
export const sleep = (ms) => new Promise((r) => setTimeout(r, ms));

export async function openPage({
  root = REPO, port = 8797, cdpPort = 9337,
  profile = path.join(REPO, '.cache/browser-profile'),
  chrome = '/Applications/Google Chrome.app/Contents/MacOS/Google Chrome',
  width = 1280, height = 800,
} = {}) {
  const ROOT = path.resolve(root);
  fs.mkdirSync(profile, { recursive: true });
  const server = http.createServer((req, res) => {
    const url = new URL(req.url, 'http://x');
    let file;
    if (url.pathname.startsWith('/__harness/')) {
      file = path.join(REPO, 'examples/utils', path.normalize(url.pathname.slice('/__harness/'.length)));
      if (!file.startsWith(path.join(REPO, 'examples/utils'))) { res.writeHead(403).end(); return; }
    } else {
      file = path.join(ROOT, path.normalize(decodeURIComponent(url.pathname)));
      if (!file.startsWith(ROOT)) { res.writeHead(403).end(); return; }
      if (url.pathname === '/') file = path.join(ROOT, 'index.html');
    }
    fs.readFile(file, (err, data) => {
      if (err) { res.writeHead(404).end(); return; }
      res.writeHead(200, { 'Content-Type': TYPES[path.extname(file)] || 'application/octet-stream', 'Cache-Control': 'no-store' });
      res.end(data);
    });
  });
  await new Promise((r) => server.listen(port, '127.0.0.1', r));

  const proc = spawn(chrome, [
    '--headless=new', `--remote-debugging-port=${cdpPort}`, `--user-data-dir=${profile}`,
    '--use-angle=swiftshader', '--enable-unsafe-swiftshader', '--no-first-run', '--no-default-browser-check',
    'about:blank',
  ], { stdio: 'ignore' });
  const close = () => { try { proc.kill('SIGKILL'); } catch (_) {} try { server.close(); } catch (_) {} };
  process.on('exit', close);

  let targets = null;
  for (let i = 0; i < 60 && !targets; i++) {
    try { targets = await (await fetch(`http://127.0.0.1:${cdpPort}/json/list`)).json(); } catch (_) { await sleep(250); }
  }
  if (!targets) { close(); throw new Error('Chrome did not start'); }
  const ws = new WebSocket(targets.find((t) => t.type === 'page').webSocketDebuggerUrl);
  await new Promise((r, j) => { ws.addEventListener('open', r, { once: true }); ws.addEventListener('error', j, { once: true }); });
  let msgId = 0;
  const pending = new Map();
  const events = [];
  ws.addEventListener('message', (e) => {
    const m = JSON.parse(e.data);
    if (m.id && pending.has(m.id)) { pending.get(m.id)(m); pending.delete(m.id); return; }
    if (m.method === 'Runtime.exceptionThrown') {
      events.push({ kind: 'exception', text: m.params.exceptionDetails.exception?.description || m.params.exceptionDetails.text });
    } else if (m.method === 'Runtime.consoleAPICalled' && m.params.type === 'error') {
      events.push({ kind: 'console.error', text: m.params.args.map((a) => a.value ?? a.description ?? '').join(' ').slice(0, 400) });
    }
  });
  const send = (method, params = {}, timeoutMs = 120000) => new Promise((res, rej) => {
    const i = ++msgId;
    const t = setTimeout(() => { pending.delete(i); rej(new Error(`${method} timed out`)); }, timeoutMs);
    pending.set(i, (m) => { clearTimeout(t); m.error ? rej(new Error(m.error.message)) : res(m.result); });
    ws.send(JSON.stringify({ id: i, method, params }));
  });
  const ev = async (expr, timeoutMs = 120000) => {
    const r = await send('Runtime.evaluate', { expression: expr, awaitPromise: true, returnByValue: true }, timeoutMs);
    if (r.exceptionDetails) throw new Error(r.exceptionDetails.exception?.description || r.exceptionDetails.text);
    return r.result.value;
  };
  const until = async (what, expr, ms = 180000) => {
    const t0 = Date.now();
    while (Date.now() - t0 < ms) {
      try { if (await ev(expr, 10000)) return true; } catch (_) { /* busy or navigating */ }
      await sleep(400);
    }
    throw new Error(`timed out waiting for ${what}`);
  };
  await send('Runtime.enable');
  await send('Page.enable');
  await send('Emulation.setDeviceMetricsOverride', { width, height, deviceScaleFactor: 1, mobile: false });

  /** Navigates to the simulator and waits for it to boot. */
  const boot = async (query = '') => {
    await send('Page.navigate', { url: `http://127.0.0.1:${port}/index.html${query}` });
    await until('boot', `window.__robospaceBootStage === 'ready'`, 240000);
  };
  const screenshot = async (clip) => Buffer.from((await send('Page.captureScreenshot', { format: 'png', ...(clip ? { clip: { scale: 1, ...clip } } : {}) }, 60000)).data, 'base64');
  return { send, ev, until, boot, events, screenshot, close, port };
}
