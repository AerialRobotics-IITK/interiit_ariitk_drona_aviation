// Headless Chrome over the DevTools protocol, for the browser tests in this folder (run one with: node tests/browser/<file>.mjs).
// Only localhost can be reached. Pictures go to /tmp/drona-shots.
import { spawn } from 'node:child_process';
import { writeFileSync, mkdtempSync, mkdirSync, rmSync } from 'node:fs';
import os from 'node:os';
import path from 'node:path';
export const shots = '/tmp/drona-shots';
mkdirSync(shots, { recursive: true });
export const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
export async function browser() {
  const profile = mkdtempSync(path.join(os.tmpdir(), 'drona-chrome-'));
  const chrome = spawn('google-chrome', ['--headless=new', '--remote-debugging-port=0', `--user-data-dir=${profile}`, '--no-first-run', '--hide-scrollbars',
    '--host-resolver-rules=MAP * ~NOTFOUND, EXCLUDE localhost', 'about:blank'], { stdio: ['ignore', 'ignore', 'pipe'] });
  const port = await new Promise((resolve, reject) => {
    let buf = '';
    chrome.stderr.on('data', (d) => { buf += d; const m = buf.match(/DevTools listening on ws:\/\/127\.0\.0\.1:(\d+)/); if (m) resolve(m[1]); });
    setTimeout(() => reject(new Error('chrome did not start')), 15000);
  });
  async function open(url, { width = 1600, height = 900, wait = 2500 } = {}) {
    const tab = await (await fetch(`http://127.0.0.1:${port}/json/new?about:blank`, { method: 'PUT' })).json();
    const ws = new WebSocket(tab.webSocketDebuggerUrl);
    await new Promise((r) => (ws.onopen = r));
    let id = 0; const pending = new Map(); const errors = [];
    ws.onmessage = (e) => {
      const m = JSON.parse(e.data);
      if (m.id) pending.get(m.id)?.(m);
      if (m.method === 'Runtime.exceptionThrown') errors.push((m.params.exceptionDetails.exception?.description || m.params.exceptionDetails.text).slice(0, 300));
      if (m.method === 'Runtime.consoleAPICalled' && m.params.type === 'error') errors.push(m.params.args.map((a) => a.value || a.description).join(' ').slice(0, 300));
    };
    const send = (method, params = {}) => new Promise((r) => { pending.set(++id, r); ws.send(JSON.stringify({ id, method, params })); });
    await send('Runtime.enable'); await send('Page.enable');
    await send('Emulation.setDeviceMetricsOverride', { width, height, deviceScaleFactor: 1, mobile: false });
    await send('Page.navigate', { url }); await sleep(wait);
    const page = {
      errors, send,
      async eval(js) {
        const r = await send('Runtime.evaluate', { expression: js, awaitPromise: true, returnByValue: true });
        if (r.result.exceptionDetails) throw new Error('eval: ' + (r.result.exceptionDetails.exception?.description || '').slice(0, 300) + ' in ' + js.slice(0, 120));
        return r.result.result.value;
      },
      async click(sel) {
        const p = await page.eval(`(() => { const e = [...document.querySelectorAll(${JSON.stringify(sel)})].find(x => x.getClientRects().length); if (!e) return null; e.scrollIntoView({block: 'nearest'}); const r = e.getBoundingClientRect(); return { x: r.left + r.width / 2, y: r.top + r.height / 2 }; })()`);
        if (!p) return false;
        for (const type of ['mouseMoved', 'mousePressed', 'mouseReleased']) await send('Input.dispatchMouseEvent', { type, ...p, button: 'left', clickCount: 1 });
        await sleep(150); return true;
      },
      async shot(file, full = false) {
        if (full) { const h = await page.eval('document.documentElement.scrollHeight'); await send('Emulation.setDeviceMetricsOverride', { width, height: h, deviceScaleFactor: 1, mobile: false }); await sleep(900); }
        const s = await send('Page.captureScreenshot', { format: 'png' });
        writeFileSync(path.join(shots, file), Buffer.from(s.result.data, 'base64'));
      },
      async close() { ws.close(); await fetch(`http://127.0.0.1:${port}/json/close/${tab.id}`); },
    };
    return page;
  }
  return { open, stop: () => { chrome.kill(); try { rmSync(profile, { recursive: true, force: true }); } catch (e) { /* in use */ } } };
}
let failures = 0;
export function check(name, ok, detail = '') { if (!ok) failures++; console.log(`${ok ? 'PASS' : 'FAIL'} ${name}${detail === '' ? '' : ' :: ' + (typeof detail === 'string' ? detail : JSON.stringify(detail))}`); }
export const summary = () => { console.log(`--- ${failures} failed`); process.exitCode = failures ? 1 : 0; };
