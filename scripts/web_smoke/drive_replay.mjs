// Look at failed drives again: made in the page, and from a recorded file.
import assert from 'node:assert/strict';
import { readFile } from 'node:fs/promises';
import { join } from 'node:path';
import { fileURLToPath } from 'node:url';

const fixture = fileURLToPath(new URL('./fixtures/box_in_door.rrnav', import.meta.url));
const state = (page) => page.locator('canvas').evaluate((c) => Object.fromEntries(
  Object.entries(c.dataset).filter(([key]) => key.startsWith('replay'))));

async function ready(page, title) {
  await page.waitForFunction((title) => {
    const d = document.querySelector('canvas')?.dataset;
    return d?.replayTitle === title && d.replayComplete === '1';
  }, title, { timeout: 60000 });
  return state(page);
}

// On phones the controls are below the scene.
async function visible(page, name) {
  const { width, height } = page.viewportSize();
  const place = async () => JSON.parse((await state(page)).replayActions)[name];
  for (let i = 0; i < 40; i++) {
    const p = await place();
    if (p && p[1] > 60 && p[1] < height - 20) {
      // Not while the page still glides, or moves up as what was in it is gone.
      await page.waitForTimeout(150);
      if ((await place())?.[1] !== p[1]) continue;
      return p;
    }
    // Not over the scene, where scrolling zooms.
    await page.mouse.move(width / 2, height - 30);
    await page.mouse.wheel(0, p && p[1] <= 60 ? -150 : 150);
    await page.waitForTimeout(300);
  }
  throw Error(`replay control unreachable: ${name}`);
}

async function press(page, name, touch) {
  const p = await visible(page, name);
  if (touch) await page.touchscreen.tap(...p); else await page.mouse.click(...p);
}

export async function checkDriveReplay(page, base, shots, touch) {
  const shot = async (name) => {
    if (shots) await page.screenshot({ path: join(shots, `drive-replay${touch ? '-phone' : ''}-${name}.png`) });
  };
  // A box stands in the only door: the robot says so, and it was tried.
  let d = await ready(page, 'Box in the only door');
  assert.equal(d.replayEnd, 'gave up');
  assert.match(d.replayLastWhy, /not on the map/);
  assert.match(d.replayLastWhy, /clear the way at/);
  assert.equal(d.replayDiffer, '0');
  // The link opened it at a moment, standing still.
  assert.equal(d.replayPlaying, '0');
  assert(Number(d.replayCursor) > 0 && Number(d.replayCursor) < Number(d.replayFrames) - 1);
  await page.waitForTimeout(1000);
  assert.equal((await state(page)).replayCursor, d.replayCursor, 'a paused drive moved');
  // Go to the end on the coloured strip.
  const strip = await visible(page, 'strip');
  const right = [page.viewportSize().width - 20, strip[1]];
  if (touch) await page.touchscreen.tap(...right); else await page.mouse.click(...right);
  await page.waitForFunction(() => document.querySelector('canvas').dataset.replayWhy !== '');
  await shot('why');
  await press(page, 'try0', touch);
  d = await ready(page, 'Box in the only door (fixed)');
  assert.equal(d.replayEnd, 'reached');

  // A zone to keep out of lies across the room. Without it there is a way, on which
  // a slow zone is kept to.
  await press(page, 'zone', touch);
  d = await ready(page, 'Zone to keep out of');
  assert.equal(d.replayEnd, 'gave up');
  assert.match(d.replayLastWhy, /closed by a zone to keep out of/);
  await visible(page, 'strip');
  await shot('zone');
  await press(page, 'try0', touch);
  d = await ready(page, 'Zone to keep out of (fixed)');
  assert.equal(d.replayEnd, 'reached');

  // A file that was recorded on another kind of computer.
  const choosing = page.waitForEvent('filechooser');
  await press(page, 'open', touch);
  await (await choosing).setFiles(fixture);
  d = await ready(page, 'box_in_door.rrnav');
  console.log(`     recording: ${d.replayDiffer} of ${d.replayFrames} commands differ`);
  assert.equal(d.replayEnd, 'gave up');
  assert.match(d.replayLastWhy, /not on the map/);
  await page.waitForFunction(() => document.querySelector('canvas').dataset.replayPlaying === '0', null, { timeout: 60000 });
  await shot('file');

  // Something else says so, and the drive stays.
  const again = page.waitForEvent('filechooser');
  await press(page, 'open', touch);
  await (await again).setFiles({ name: 'notes.txt', mimeType: 'text/plain', buffer: Buffer.from('not a drive at all') });
  await page.waitForFunction(() => document.querySelector('canvas').dataset.replayError !== '');
  assert.equal((await state(page)).replayTitle, 'box_in_door.rrnav');
  if (touch) return;

  // Dropped on another tab, it opens this one.
  await page.goto(`${base}?tab=grid`, { waitUntil: 'load' });
  await page.waitForFunction(() => !document.getElementById('loading'));
  const bytes = [...await readFile(fixture)];
  await page.evaluate((bytes) => {
    const data = new DataTransfer();
    data.items.add(new File([new Uint8Array(bytes)], 'dropped.rrnav'));
    document.querySelector('canvas').dispatchEvent(new DragEvent('drop', { dataTransfer: data, bubbles: true, cancelable: true }));
  }, bytes);
  await ready(page, 'dropped.rrnav');
}
