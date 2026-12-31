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
  for (const [at, what] of [[34, 'takes the lift'], [58, 'opens the door'], [78, 'takes the box'], [110, 'brings it down']]) {
    await page.goto(`${base}?tab=fetch&fetch_wait=12&fetch_at=${at}`, { waitUntil: 'load' });
    await ready(page, at - 1);
    await page.waitForTimeout(800);
    d = await state(page);
    assert.equal(d.fetchWhat, what);
    await shot(what.replaceAll(' ', '-'));
  }
  // The stairs where the lift takes long, and all of it to the end.
  await page.goto(`${base}?tab=fetch&fetch_wait=60&fetch_at=300`, { waitUntil: 'load' });
  await ready(page, 100);
  d = await state(page);
  assert.equal(d.fetchDone, '1');
  assert.equal(d.fetchRoutes, 'stairs,stairs');
  const [x, , z] = JSON.parse(d.fetchBox);
  assert(x > 15.2 && Math.abs(z - 0.615) < 0.02, d.fetchBox);
  await shot('done');
}
