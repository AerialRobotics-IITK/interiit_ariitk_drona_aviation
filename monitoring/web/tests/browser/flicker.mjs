// Needs: python3 tools/serve.py --console 8137 web <drone repo>   (nothing runs: the start screen)
import { browser, check, summary, sleep } from './lib.mjs';
const b = await browser();
const p = await b.open('http://localhost:8137/', { width: 1920, height: 1200, wait: 3000 });
const q = (js) => p.eval(js);
await q(`localStorage.removeItem('drona-launch'); sessionStorage.clear(); 1`);
// everything that changes on the page is written down: screens shown, reloads
await q(`window.__marker = 'same page'; window.__log = []; new MutationObserver(() => __log.push(document.documentElement.dataset.screen)).observe(document.documentElement, { attributes: true, attributeFilter: ['data-screen'] }); 1`);
for (const n of [4, 1, 3, 2]) { await p.click(`#drone_${n}`); await sleep(1200); }
await p.click('#case_real_camera'); await sleep(800); await p.click('#drone_3'); await sleep(1500); await p.click('#case_gazebo_camera'); await sleep(1200);
check('the page was not loaded again', await q(`window.__marker === 'same page'`));
check('no other screen was shown meanwhile', (await q('JSON.stringify(__log)')) === '[]', await q('JSON.stringify(__log)'));
check('the start screen stays complete', await q(`document.querySelectorAll('#launchCases button').length === 5 && !launchStart.disabled`));
// leaving the screen builds the page for the chosen drones, once, and lands on the screen asked for
await p.click('#drone_1'); await p.click('#drone_2'); await p.click('#drone_3'); await p.click('#drone_4');; await sleep(500);
await q(`DW.app.show('preflight'); 1`); await sleep(2500);
check('pre-flight: loaded again once for 4 drones', await q(`window.__marker === undefined && DW.config.drones.length === 4 && document.documentElement.dataset.screen === 'preflight' && document.querySelectorAll('#linkCards > *').length === 4`), await q(`DW.config.drones.length + ' ' + document.documentElement.dataset.screen`));
// a page that opens: no screen is drawn before the laptop answered, then the start screen at once
const p2 = await b.open('http://localhost:8137/', { width: 1920, height: 1200, wait: 0 });
const seen = [];
for (let i = 0; i < 50; i++) { try { const s = await p2.eval(`document.documentElement.dataset.screen + '|' + (document.getElementById('launchCases') ? document.querySelectorAll('#launchCases button').length : '-')`); if (seen[seen.length - 1] !== s) seen.push(s); } catch (e) { /* loading */ } await sleep(30); }
console.log(seen);
check('a page opens on nothing, then the complete start screen: never the pre-flight screen', !seen.some((x) => x.startsWith('preflight')) && seen[seen.length - 1] === 'launch|5', seen);
check('no errors', !p.errors.length && !p2.errors.length, [...p.errors, ...p2.errors].slice(0, 3));
await p.close(); await p2.close(); b.stop(); summary();
