const { chromium } = require('playwright');
(async () => {
  const b = await chromium.launch();
  const p = await b.newPage({ viewport: { width: 1400, height: 1000 }, deviceScaleFactor: 1 });
  const errs = []; p.on('pageerror', e => errs.push(e.message)); p.on('console', m => { if (m.type()==='error') errs.push(m.text()); });
  await p.goto('process.env.DS_URL || 'http://localhost:8090/'');
  const state = async () => (await p.textContent('#stateName')).trim();
  const wait = async (s, ms=15000) => { const t=Date.now(); while (Date.now()-t<ms){ if (await state()===s) return true; await p.waitForTimeout(200);} throw new Error('timeout waiting '+s+' got '+await state()); };
  await wait('IDLE');
  await p.click('[data-sim=sim_button_short]'); await wait('RUNNING');
  await p.waitForTimeout(3000);
  await p.screenshot({ path: './1_running.png', fullPage: true });
  await p.click('[data-sim=sim_fault]');
  await wait('AWAIT_ARM_UP');
  await p.screenshot({ path: './2_stopped.png' });
  await p.click('#ovClose');
  await p.click('#actions button'); // arm up
  await wait('AWAIT_REPLACEMENT');
  await p.waitForTimeout(800);
  await p.click('#ovClose').catch(()=>{});
  await p.screenshot({ path: './3_change_tip.png', fullPage: true });
  await p.click('#actions button'); // replaced
  await wait('AWAIT_ARM_DOWN');
  await p.click('#actions button'); // arm down
  await wait('READY_TO_RESTART');
  await p.click('#actions button'); // dashboard confirm
  await p.waitForTimeout(600);
  if (await state() !== 'READY_TO_RESTART') throw new Error('dashboard alone started motor!');
  await p.screenshot({ path: './4_ready.png', fullPage: true });
  await p.click('[data-sim=sim_button_short]'); await wait('RUNNING');
  const cyc = await p.textContent('#cyclePill');
  await p.setViewportSize({ width: 390, height: 844 });
  await p.waitForTimeout(800);
  await p.screenshot({ path: './5_mobile.png' });
  console.log('OK', cyc, 'errors:', JSON.stringify(errs));
  await b.close();
})().catch(e => { console.error('FAIL', e.message); process.exit(1); });
