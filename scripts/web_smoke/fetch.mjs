// A robot on legs with an arm fetches a box, with all that it sees and plans beside it.
import assert from 'node:assert/strict';
import { join } from 'node:path';

const state = (page) => page.locator('canvas').evaluate((c) => Object.fromEntries(
  Object.entries(c.dataset).filter(([key]) => key.startsWith('fetch'))));
const until = (page, test, arg, timeout) => page.waitForFunction(
  test, arg, { timeout, polling: 300 });
const ready = (page, at) => until(page, (at) => {
  const d = document.querySelector('canvas')?.dataset;
  if (d.fetchError) throw Error(d.fetchError);
  return d.fetchReady === '1' && Number(d.fetchAt) >= at;
}, at, 240000);

export async function checkFetch(page, base, shots, touch) {
  const shot = async (name) => {
    if (shots) await page.screenshot({ path: join(shots, `fetch${touch ? '-phone' : ''}-${name}.png`) });
  };
  // It plays by itself.
  await ready(page, 3);
  let d = await state(page);
  assert.equal(d.fetchRoutes, 'lift');
  assert(Number(d.fetchPoints) > 1000, d.fetchPoints);
  await shot('begins');
  // Links lead to a moment.
  for (const [at, what, found] of [[32, 'takes the lift', 0], [64, 'opens the door', 2], [89, 'takes the box', 1], [115, 'brings it down', 0]]) {
    await page.goto(`${base}?tab=fetch&fetch_wait=12&fetch_at=${at}`, { waitUntil: 'load' });
    await ready(page, at - 1);
    await page.waitForTimeout(800);
    d = await state(page);
    assert.equal(d.fetchWhat, what);
    // What it recognized: the door and its bar, the box.
    assert.equal(Number(d.fetchFound), found, what);
    await shot(what.replaceAll(' ', '-'));
  }
  // The stairs where the lift takes long, and all of it to the end.
  // It finds the box elsewhere on the table too.
  await page.goto(`${base}?tab=fetch&fetch_wait=60&fetch_along=45&fetch_turned=70&fetch_at=300`, { waitUntil: 'load' });
  await ready(page, 100);
  d = await state(page);
  assert.equal(d.fetchDone, '1');
  assert.equal(d.fetchRoutes, 'stairs,stairs');
  const [x, , z] = JSON.parse(d.fetchBox);
  assert(x > 15.2 && Math.abs(z - 0.615) < 0.02, d.fetchBox);
  await shot('done');
  // Someone gets in its way: it notices, and brings the box all the same.
  await page.goto(`${base}?tab=fetch&fetch_wait=12&fetch_at=104`, { waitUntil: 'load' });
  await ready(page, 103);
  d = await state(page);
  const places = JSON.parse(d.fetchPlaces);
  const [left, top, right, bottom] = places.drops;
  // All buttons are in the picture, however narrow that is.
  const inside = (d) => {
    const { world, moves, drops, sticks, nolift } = JSON.parse(d.fetchPlaces);
    for (const b of [moves, drops, sticks, nolift]) {
      assert(b[0] >= world[0] && b[1] >= world[1] && b[2] <= world[2] && b[3] <= world[3], d.fetchPlaces);
    }
  };
  inside(d);
  // The controls are beside the pictures, or below all of them.
  if (touch) assert(places.wait[1] > places.world[3] + 300, d.fetchPlaces);
  const canvas = await page.locator('canvas').boundingBox();
  const at = [canvas.x + (left + right) / 2, canvas.y + (top + bottom) / 2];
  if (touch) await page.touchscreen.tap(...at);
  else await page.mouse.click(...at);
  await until(page, () => document.querySelector('canvas').dataset.fetchWhat === 'looks for the box around it', undefined, 60000);
  await shot('lost-it');
  const size = page.viewportSize();
  for (const width of [600, 820, 1280]) {
    await page.setViewportSize({ width, height: 800 });
    await page.waitForTimeout(1000);
    inside(await state(page));
  }
  await page.setViewportSize(size);
  await page.goto(`${base}?tab=fetch&fetch_wait=12&fetch_wrong=moves.86_drops.104_sticks.0&fetch_at=400`, { waitUntil: 'load' });
  await until(page, () => document.querySelector('canvas').dataset.fetchDone === '1', undefined, 240000);
  d = await state(page);
  assert.equal(d.fetchError, '');
  assert(JSON.parse(d.fetchBox)[0] > 15.2, d.fetchBox);
}
