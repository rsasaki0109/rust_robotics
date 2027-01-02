// A robot from its parameters for Nav2: examples, a file, a folder, a bad file.
import assert from 'node:assert/strict';
import { mkdir, mkdtemp, readFile, rm, writeFile } from 'node:fs/promises';
import { tmpdir } from 'node:os';
import { join } from 'node:path';

const PARAMS = `controller_server:
  ros__parameters:
    controller_plugins: ["FollowPath"]
    FollowPath:
      plugin: "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController"
      desired_linear_vel: 0.6
      allow_reversing: false
local_costmap:
  local_costmap:
    ros__parameters:
      footprint: "[[0.50, 0.25], [0.50, -0.25], [-0.50, -0.25], [-0.50, 0.25]]"
`;

const state = (page) => page.locator('canvas').evaluate((c) => Object.fromEntries(
  Object.entries(c.dataset).filter(([key]) => /^(nav2|replay)/.test(key))));

const waitFor = (page, key, value) => page.waitForFunction(
  ([key, value]) => document.querySelector('canvas')?.dataset[key] === value, [key, value], { timeout: 60000 });

// The drive with this file was worked out to its end.
async function arrived(page, file) {
  await waitFor(page, 'nav2File', file);
  await waitFor(page, 'replayComplete', '1');
  const d = await state(page);
  assert.equal(d.nav2Error, '');
  assert.equal(d.replayEnd, 'reached');
  return d;
}

// On phones the controls are below the scene.
async function press(page, name, touch) {
  const { width, height } = page.viewportSize();
  const place = async () => JSON.parse((await state(page)).nav2Actions)[name];
  for (let i = 0; i < 40; i++) {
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
  throw Error(`robot control unreachable: ${name}`);
}

async function dropped(page, path) {
  // As from the desktop: the only way to a folder.
  const cdp = await page.context().newCDPSession(page);
  const { width, height } = page.viewportSize();
  const data = { items: [], files: [path], dragOperationsMask: 1 };
  for (const type of ['dragEnter', 'dragOver', 'drop']) {
    await cdp.send('Input.dispatchDragEvent', { type, x: width * 0.6, y: height * 0.5, data });
  }
  await cdp.detach();
}

export async function checkYourRobot(page, shots, touch) {
  const shot = async (name) => {
    if (shots) await page.screenshot({ path: join(shots, `your-robot${touch ? '-phone' : ''}-${name}.png`) });
  };
  let d = await arrived(page, 'Small and round');
  assert.equal(d.nav2Cautions, '');
  assert(Number(d.nav2Taken) > 10);
  assert.match(d.nav2Check, /Stop it: 0, ignored: 0/);

  // Another goal, in the same room.
  const [left, bottom, scale] = JSON.parse(d.replayMap);
  const at = [left + 3.0 * scale, bottom - 3.0 * scale];
  if (touch) await page.touchscreen.tap(...at); else await page.mouse.click(...at);
  await page.waitForFunction(() => document.querySelector('canvas').dataset.nav2Goal !== '');
  d = await arrived(page, 'Small and round');
  const goal = JSON.parse(d.nav2Goal);
  assert(Math.hypot(goal[0] - 3, goal[1] - 3) < 0.1, d.nav2Goal);
  await shot('round');

  // What makes trouble on the way is said, and set otherwise if one wants that.
  assert.match(d.nav2Check, /trouble on the way: 1$/);
  const tuning = page.waitForEvent('download');
  await press(page, 'tune', touch);
  const tuned = await readFile(await (await tuning).path(), 'utf8');
  assert.match(tuned, /MPPIController"\n      enforce_path_inversion: true\n/);
  d = await arrived(page, 'Small and round (corrected)');
  assert.doesNotMatch(d.nav2Check, /trouble on the way/);
  await shot('tuned');

  await press(page, 'mistakes', touch);
  d = await arrived(page, 'With mistakes');
  assert.match(d.nav2Cautions, /vx_maxx: this looks like vx_max misspelt/);
  assert.match(d.nav2Cautions, /inflation_raduis: this looks like inflation_radius misspelt/);
  assert.equal(d.nav2Goal, '');
  assert.match(d.nav2Check, /Stop it: 1, ignored: 2/);
  assert.match(d.nav2Check, /line 12, controller_server FollowPath\.vx_maxx: .* it is vx_max/);
  await shot('mistakes');

  // Another Nav2, and what is different from the one before.
  const checked = (pattern) => page.waitForFunction(
    (p) => new RegExp(p).test(document.querySelector('canvas').dataset.nav2Check), pattern);
  await press(page, 'for-lyrical', touch);
  await checked('those of Nav2 1\\.5');
  await press(page, 'from-jazzy', touch);
  await page.waitForFunction(() => document.querySelector('canvas').dataset.nav2Moved !== '');
  d = await state(page);
  assert.doesNotMatch(d.nav2Check, /vx_maxx/);
  assert.match(d.nav2Moved, /enable_stamped_cmd_vel: true instead of false/);
  await shot('upgrade');
  await press(page, 'for-jazzy', touch);
  await checked('Stop it: 1, ignored: 2');

  // Nav2's file is saved without the mistakes, and drives.
  const saving = page.waitForEvent('download');
  await press(page, 'correct', touch);
  const saved = await saving;
  assert.equal(saved.suggestedFilename(), 'nav2_params.yaml');
  const text = await readFile(await saved.path(), 'utf8');
  assert.match(text, / vx_max: 0\.3 +# Nav2 drives/);
  assert.match(text, / cost_scaling_factor: 3\.0 +# Nav2 does not start/);
  d = await arrived(page, 'With mistakes (corrected)');
  assert.match(d.nav2Check, /Stop it: 0, ignored: 0/);
  assert.match(d.nav2Saved, /vx_maxx -> vx_max/);
  await shot('corrected');

  // A behavior tree is checked, saved without the mistakes, and carried over.
  await press(page, 'tree', touch);
  await waitFor(page, 'nav2File', 'A behavior tree');
  d = await state(page);
  assert.equal(d.nav2Error, '');
  assert.equal(d.nav2Taken, '');
  assert.match(d.nav2Check, /line 8, ComputePathToPose goal: .* it is \{goal\}/);
  assert.match(d.nav2Check, /Stop it: 1, ignored: 2/);
  await page.waitForTimeout(300);
  await shot('tree');
  await press(page, 'for-lyrical', touch);
  await press(page, 'from-jazzy', touch);
  await checked('RoundRobin wrap_around');
  const savingTree = page.waitForEvent('download');
  await press(page, 'correct', touch);
  const tree = await savingTree;
  assert.equal(tree.suggestedFilename(), 'navigate.xml');
  const xml = await readFile(await tree.path(), 'utf8');
  assert.match(xml, /<RoundRobin name="RecoveryActions" wrap_around="true">/);
  assert.match(xml, /goal="\{goal\}"/);
  await checked('Stop it: 0, ignored: 0');
  await press(page, 'for-jazzy', touch);
  await checked('those of Nav2 1\\.3');

  const folder = await mkdtemp(join(tmpdir(), 'your-robot-'));
  try {
    const long = PARAMS;
    const robot = join(folder, 'robot');
    await mkdir(join(robot, 'config'), { recursive: true });
    await writeFile(join(robot, 'config', 'nav2_params.yaml'), long);
    await writeFile(join(robot, 'config', 'slam.yaml'), 'slam:\n  ros__parameters:\n    a: 1\n');
    await writeFile(join(folder, 'broken.yaml'), long.replace('desired_linear_vel: 0.6', 'desired_linear_vel: $(var speed)'));

    const choosing = page.waitForEvent('filechooser');
    await press(page, 'open', touch);
    await (await choosing).setFiles([join(robot, 'config', 'nav2_params.yaml')]);
    d = await arrived(page, 'nav2_params.yaml');
    assert.match(d.nav2Cautions, /only goes forwards/);
    await page.waitForTimeout(300);
    await shot('long');
    if (touch) return;

    await dropped(page, join(folder, 'broken.yaml'));
    await waitFor(page, 'nav2File', 'broken.yaml');
    d = await state(page);
    assert.match(d.nav2Error, /broken\.yaml: .*FollowPath\.desired_linear_vel/);
    assert.equal(d.nav2Taken, '');
    assert.match(d.nav2Check, /settings, compared with those of Nav2/);

    await dropped(page, robot);
    d = await arrived(page, 'robot/config/nav2_params.yaml');
    assert.match(d.nav2Cautions, /only goes forwards/);

    // A tree next to it that asks for a controller with another name.
    // Jazzy has no wrap_around.
    const jazzy = xml.replace(' wrap_around="true"', '');
    await writeFile(join(robot, 'navigate.xml'), jazzy.replace('controller_id="FollowPath"', 'controller_id="FolowPath"'));
    await dropped(page, robot);
    await page.waitForFunction(() => document.querySelector('canvas').dataset.nav2Actions.includes('file-1'));
    await press(page, 'file-1', touch);
    await waitFor(page, 'nav2File', 'robot/navigate.xml');
    await checked('no controller FolowPath, only FollowPath \\(robot/config/nav2_params\\.yaml line 3\\)');
    await page.waitForTimeout(300);
    await shot('pair');
    const savingPair = page.waitForEvent('download');
    await press(page, 'correct', touch);
    const pair = await readFile(await (await savingPair).path(), 'utf8');
    assert.match(pair, /controller_id="FollowPath"/);
    // The other one is for its owner to decide.
    await checked('Stop it: 1, ignored: 0');
  } finally {
    await rm(folder, { recursive: true, force: true });
  }
}
