// Look at failed plans of an arm again: made in the page, and from a file.
import assert from 'node:assert/strict';
import { readFile } from 'node:fs/promises';
import { join } from 'node:path';
import { fileURLToPath } from 'node:url';

const fixture = fileURLToPath(new URL('./fixtures/goal_in_table.rrarm', import.meta.url));
const state = (page) => page.locator('canvas').evaluate((c) => Object.fromEntries(
  Object.entries(c.dataset).filter(([key]) => key.startsWith('plan'))));

async function ready(page, title) {
  await page.waitForFunction((title) => {
    const d = document.querySelector('canvas')?.dataset;
    return d?.planTitle === title && d.planWorking === '0' && d.planWaypoints !== undefined;
  }, title, { timeout: 60000 });
  return state(page);
}

// On phones the controls are below the scene.
async function press(page, name, touch) {
  const { width, height } = page.viewportSize();
  const place = async () => JSON.parse((await state(page)).planActions)[name];
  for (let i = 0; i < 25; i++) {
    const p = await place();
    if (p && p[1] > 60 && p[1] < height - 20) {
      // Not while the page still glides.
      await page.waitForTimeout(150);
      if ((await place())?.[1] !== p[1]) continue;
      if (touch) await page.touchscreen.tap(...p); else await page.mouse.click(...p);
      return;
    }
    // Not over the scene, where scrolling zooms.
    await page.mouse.move(touch ? width / 2 : 150, height - 30);
    await page.mouse.wheel(0, p && p[1] <= 60 ? -150 : 150);
    await page.waitForTimeout(300);
  }
  throw Error(`plan control unreachable: ${name}`);
}

export async function checkPlanReplay(page, base, shots, touch) {
  const shot = async (name) => {
    if (shots) await page.screenshot({ path: join(shots, `plan-replay${touch ? '-phone' : ''}-${name}.png`) });
  };
  let d = await ready(page, 'Too far away');
  assert.match(d.planWhy, /out of reach/);
  assert.match(d.planWhy, /move the goal by/);
  assert.equal(d.planShow, 'goal');
  assert.equal(d.planWaypoints, '0');
  // Turn it around.
  if (!touch) {
    const box = page.viewportSize();
    await page.mouse.move(box.width * 0.6, box.height * 0.3);
    await page.mouse.down();
    await page.mouse.move(box.width * 0.6 + 120, box.height * 0.3 + 20, { steps: 4 });
    await page.mouse.up();
    await page.waitForFunction((yaw) => document.querySelector('canvas').dataset.planYaw !== yaw, d.planYaw);
  }
  await page.waitForTimeout(300);
  await shot('why');
  await press(page, 'try0', touch);
  d = await ready(page, 'Too far away (fixed)');
  assert.equal(d.planWhy, '');
  assert(Number(d.planWaypoints) >= 2);
  assert.equal(d.planTouching, '');
  await page.waitForFunction(() => document.querySelector('canvas').dataset.planPlaying === '0', null, { timeout: 60000 });
  await shot('path');
  await press(page, 'back', touch);
  await ready(page, 'Too far away');

  // A file that was recorded on another kind of computer.
  const choosing = page.waitForEvent('filechooser');
  await press(page, 'open', touch);
  await (await choosing).setFiles(fixture);
  d = await ready(page, 'goal_in_table.rrarm');
  assert.match(d.planWhy, /between 'gripper' and 'table'/);
  assert.match(d.planTouching, /gripper touches table/);
  await page.waitForTimeout(300);
  await shot('file');
  await press(page, 'start', touch);
  await page.waitForFunction(() => {
    const d = document.querySelector('canvas').dataset;
    return d.planShow === 'start' && d.planTouching === '';
  });

  // Something else says so, and the plan stays.
  const again = page.waitForEvent('filechooser');
  await press(page, 'open', touch);
  await (await again).setFiles({ name: 'notes.txt', mimeType: 'text/plain', buffer: Buffer.from('not a plan at all') });
  await page.waitForFunction(() => document.querySelector('canvas').dataset.planError !== '');
  assert.equal((await state(page)).planTitle, 'goal_in_table.rrarm');
  if (touch) return;

  // Dropped on another tab, it opens this one.
  await page.goto(`${base}?tab=grid`, { waitUntil: 'load' });
  await page.waitForFunction(() => !document.getElementById('loading'));
  const bytes = [...await readFile(fixture)];
  await page.evaluate((bytes) => {
    const data = new DataTransfer();
    data.items.add(new File([new Uint8Array(bytes)], 'dropped.rrarm'));
    document.querySelector('canvas').dispatchEvent(new DragEvent('drop', { dataTransfer: data, bubbles: true, cancelable: true }));
  }, bytes);
  await ready(page, 'dropped.rrarm');
}
