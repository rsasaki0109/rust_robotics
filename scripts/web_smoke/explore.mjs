// A robot maps a building that it does not know, and then finds the cup in it.
import assert from 'node:assert/strict';
import { join } from 'node:path';

const state = (page) => page.locator('canvas').evaluate((c) => Object.fromEntries(
  Object.entries(c.dataset).filter(([key]) => key.startsWith('finder'))));

async function press(page, name, touch) {
  const { width, height } = page.viewportSize();
  const place = async () => JSON.parse((await state(page)).finderActions)[name];
  for (let i = 0; i < 40; i++) {
    const p = await place();
    if (p && p[1] > 60 && p[1] < height - 20) {
      // Not while the page still glides.
      await page.waitForTimeout(200);
      if ((await place())?.[1] !== p[1]) continue;
      if (touch) await page.touchscreen.tap(...p); else await page.mouse.click(...p);
      return;
    }
    // On phones the controls are below the scene.
    await page.mouse.move(width / 2, height - 30);
    await page.mouse.wheel(0, p && p[1] <= 60 ? -150 : 150);
    await page.waitForTimeout(300);
  }
  throw Error(`explore control unreachable: ${name}`);
}

const until = (page, test, arg, timeout) => page.waitForFunction(
  test, arg, { timeout, polling: 500 });

export async function checkExplore(page, shots, touch) {
  const shot = async (name) => {
    if (shots) await page.screenshot({ path: join(shots, `explore${touch ? '-phone' : ''}-${name}.png`) });
  };
  await until(page, () => Number(document.querySelector('canvas')?.dataset.finderTime) > 20, null, 90000);
  assert.equal((await state(page)).finderTask, 'explore');
  await shot('begins');
  await until(page, () => document.querySelector('canvas').dataset.finderTask === 'idle', null, 420000);
  let d = await state(page);
  assert.match(d.finderLog, /The map is ready: 1[45]\d m²/);
  assert(Number(d.finderThings) >= 3, d.finderLog);
  await shot('map');
  await press(page, 'ask0', touch);
  await until(page, () => /Where is the cup/.test(document.querySelector('canvas').dataset.finderLog), null, 20000);
  await until(page, () => document.querySelector('canvas').dataset.finderTask === 'idle', null, 180000);
  d = await state(page);
  assert.match(d.finderLog, /Found the cup/);
  await shot('found');
}
