// The page for one's own 3D map: the example with two storeys, a robot that is too
// tall for the signs in it and the limits that would do, and files with points.
import assert from 'node:assert/strict';
import { mkdtemp, rm, writeFile } from 'node:fs/promises';
import { tmpdir } from 'node:os';
import { join } from 'node:path';

const state = (page) => page.locator('canvas').evaluate((c) => Object.fromEntries(
  Object.entries(c.dataset).filter(([key]) => key.startsWith('map3d'))));

// All is worked out for the map with this name.
async function settled(page, title) {
  await page.waitForFunction((title) => {
    const d = document.querySelector('canvas')?.dataset;
    return d?.map3dReady === '1' && d.map3dTitle === title;
  }, title, { timeout: 180000 });
  return state(page);
}

async function until(page, key, pattern) {
  await page.waitForFunction(([key, pattern]) => {
    const d = document.querySelector('canvas').dataset;
    return d.map3dReady === '1' && new RegExp(pattern).test(d[key]);
  }, [key, pattern], { timeout: 180000 });
  return state(page);
}

const tap = (page, at, touch) => (touch ? page.touchscreen.tap(...at) : page.mouse.click(...at));

// On phones the controls are below the scene.
async function press(page, name, touch) {
  const { width, height } = page.viewportSize();
  const place = async () => JSON.parse((await state(page)).map3dActions)[name];
  for (let i = 0; i < 40; i++) {
    const p = await place();
    if (p && p[1] > 60 && p[1] < height - 20) {
      // Not while the page still glides.
      await page.waitForTimeout(150);
      if ((await place())?.[1] !== p[1]) continue;
      return tap(page, p, touch);
    }
    // Not over the scene, where scrolling zooms.
    await page.mouse.move(touch ? width / 2 : 150, height - 30);
    await page.mouse.wheel(0, p && p[1] <= 60 ? -150 : 150);
    await page.waitForTimeout(300);
  }
  throw Error(`map control unreachable: ${name}`);
}

// Two rooms next to each other, with a gap in the ground of `gap` metres between, whose
// points scatter by `rough` metres. With `twice` a part of the second one is at two heights.
function rooms(gap, rough = 0, twice = false) {
  const points = [];
  let k = 1;
  const up = () => { k = (k * 48271) % 2147483647; return 1 + rough * (k / 2147483647 - 0.5); };
  for (let x = 0; x < 9; x += 0.04) {
    for (let y = 0; y < 4; y += 0.04) if (x < 4 || x > 4 + gap) {
      const other = twice && x > 4.4 && x < 6 && Math.floor((x + y) / 0.1) % 2 === 0;
      points.push([x, y, up() + (other ? 0.09 : 0)]);
    }
    for (let z = 1; z < 3; z += 0.05) points.push([x, 4, z]);
  }
  const head = `# .PCD v0.7\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH ${points.length}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS ${points.length}\nDATA binary\n`;
  return Buffer.concat([Buffer.from(head), Buffer.from(Float32Array.from(points.flat()).buffer)]);
}

export async function checkYourMap(page, shots, touch) {
  const shot = async (name) => {
    await page.waitForTimeout(300);
    if (shots) await page.screenshot({ path: join(shots, `your-map${touch ? '-phone' : ''}-${name}.png`) });
  };
  let d = await settled(page, 'Two storeys');
  assert.equal(d.map3dError, '');
  assert(Number(d.map3dWay) > 35, d.map3dWay);
  await shot('storeys');

  // The other way about: the start where the goal was, by a click.
  await press(page, 'sets-start', touch);
  const before = d.map3dStart;
  await press(page, 'goal-mark', touch);
  await page.waitForFunction((b) => document.querySelector('canvas').dataset.map3dStart !== b, before);
  d = await settled(page, 'Two storeys');
  assert(JSON.parse(d.map3dStart)[2] > 2.3, d.map3dStart);
  assert(Number(d.map3dWay) < 1.5, d.map3dWay);

  // Too tall for the signs, until the limits are taken that would do.
  await press(page, 'signs', touch);
  await settled(page, 'With low signs');
  await press(page, 'tall', touch);
  d = await until(page, 'map3dWhy', 'room');
  assert.equal(d.map3dWay, '');
  await shot('signs');
  await press(page, 'limits', touch);
  d = await until(page, 'map3dWay', '\\d');
  assert.equal(d.map3dWhy, '');
  assert(JSON.parse(d.map3dLimits)[1] < 0.65, d.map3dLimits);

  // A drive in which the robot gives up: it is said why, and one can plan on from there.
  await press(page, 'drive', touch);
  d = await until(page, 'map3dDrive', 'gave up');
  assert.match(d.map3dDrive, /differ 0 .*\n.*not on the map/);
  assert.equal(d.map3dError, '');
  await shot('drive');
  await press(page, 'stay', touch);
  await shot('drive-near');
  await press(page, 'from-here', touch);
  d = await until(page, 'map3dWay', '\\d');
  assert.equal(d.map3dDrive, '');

  const folder = await mkdtemp(join(tmpdir(), 'your-map-'));
  try {
    const open = async (name, file) => {
      await writeFile(join(folder, name), file);
      const choosing = page.waitForEvent('filechooser');
      await press(page, 'open', touch);
      await (await choosing).setFiles([join(folder, name)]);
    };
    await open('narrow.pcd', rooms(0.1));
    d = await settled(page, 'narrow.pcd');
    assert.equal(d.map3dError, '');
    assert(Number(d.map3dWay) > 6, d.map3dWay);

    await open('wide.pcd', rooms(1.5));
    d = await settled(page, 'wide.pcd');
    // Both ends are in one room, the larger one.
    assert(Number(d.map3dWay) > 3 && Number(d.map3dWay) < 6, d.map3dWay);
    await shot('file');

    await open('rough.pcd', rooms(0.1, 0.12));
    d = await settled(page, 'rough.pcd');
    assert.equal(JSON.parse(d.map3dLimits)[5], -1);
    await press(page, 'smooth', touch);
    d = await until(page, 'map3dLimits', ',0\\.0\\d+\\]$');
    assert(Number(d.map3dWay) > 6, d.map3dWay);
    await shot('smooth');

    await open('broken.pcd', rooms(0.1).subarray(0, 5000));
    d = await until(page, 'map3dError', 'broken');
    assert.match(d.map3dError, /broken\.pcd: .*ends before its last point/);
    if (touch) return;

    // The floor falls into parts where it was mapped twice. That is said, and what helps.
    await open('twice.pcd', rooms(0.1, 0, true));
    d = await settled(page, 'twice.pcd');
    const marks = JSON.parse(d.map3dActions);
    const [from, to] = [marks['start-mark'], marks['goal-mark']];
    const [dx, dy] = [from[0] - to[0], from[1] - to[1]];
    // In the other room, as seen from both marks.
    await tap(page, [from[0] + 0.31 * dx - 0.43 * dy, from[1] + 0.31 * dy + 0.43 * dx]);
    d = await until(page, 'map3dFaults', 'the map is rough');
    assert(JSON.parse(d.map3dGoal)[0] > 6, d.map3dGoal);
    assert.notEqual(d.map3dWhy, '');
    await shot('twice');
    await press(page, 'try-smooth', touch);
    d = await until(page, 'map3dWay', '\\d');
    assert.equal(d.map3dFaults, '');
    assert.equal(d.map3dWhy, '');
    await shot('twice-smooth');

    // Dropped on the page.
    const cdp = await page.context().newCDPSession(page);
    const data = { items: [], files: [join(folder, 'narrow.pcd')], dragOperationsMask: 1 };
    for (const type of ['dragEnter', 'dragOver', 'drop']) {
      await cdp.send('Input.dispatchDragEvent', { type, x: 700, y: 400, data });
    }
    await cdp.detach();
    d = await settled(page, 'narrow.pcd');
    assert.equal(d.map3dError, '');
  } finally {
    await rm(folder, { recursive: true, force: true });
  }
}
