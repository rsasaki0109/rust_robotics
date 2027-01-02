// An arm from the folder of its URDF: chosen, dropped, and put together.
import assert from 'node:assert/strict';
import { mkdir, mkdtemp, readFile, rm, writeFile } from 'node:fs/promises';
import { tmpdir } from 'node:os';
import { join } from 'node:path';

const state = (page) => page.locator('canvas').evaluate((c) => Object.fromEntries(
  Object.entries(c.dataset).filter(([key]) => /^(plan|urdf)/.test(key))));

async function ready(page, robot) {
  await page.waitForFunction((robot) => {
    const d = document.querySelector('canvas')?.dataset;
    return d?.urdfReady === '1' && d.urdfRobot === robot
      && d.planWorking === '0' && d.planWaypoints !== undefined && d.planShow === 'path';
  }, robot, { timeout: 60000 });
  return state(page);
}

// On phones the controls are below the scene.
async function press(page, name, touch) {
  const { width, height } = page.viewportSize();
  const place = async () => JSON.parse((await state(page)).planActions)[name];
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
  throw Error(`arm control unreachable: ${name}`);
}

// Six joints, one after the other; the third link is a mesh.
function urdf() {
  const link = (k) => {
    const shape = k === 2
      ? '<mesh filename="package://my_arm/meshes/link2.obj"/>'
      : '<cylinder radius="0.03" length="0.08"/>';
    return `<link name="l${k}"><collision><origin xyz="0 0 0.05"/><geometry>${shape}</geometry></collision></link>`;
  };
  const joint = (k) => `<joint name="j${k}" type="revolute"><parent link="l${k}"/><child link="l${k + 1}"/>
    <origin xyz="0 0 0.15"/><axis xyz="${k % 2 ? '0 1 0' : '0 0 1'}"/>
    <limit lower="-2.8" upper="2.8" velocity="2" effort="9"/></joint>`;
  const each = (n, f) => Array.from({ length: n }, (_, k) => f(k)).join('\n');
  return `<robot name="my_arm">${each(7, link)}${each(6, joint)}</robot>`;
}
const mesh = 'v -0.03 -0.03 -0.04\nv 0.03 -0.03 -0.04\nv 0 0.03 -0.04\nv 0 0 0.05\nf 1 3 2\nf 1 2 4\nf 2 3 4\nf 1 4 3\n';

async function dropped(page, paths) {
  // As from the desktop: the only way to a folder.
  const cdp = await page.context().newCDPSession(page);
  const { width, height } = page.viewportSize();
  const data = { items: [], files: paths, dragOperationsMask: 1 };
  for (const type of ['dragEnter', 'dragOver', 'drop']) {
    await cdp.send('Input.dispatchDragEvent', { type, x: width * 0.6, y: height * 0.5, data });
  }
  await cdp.detach();
}

export async function checkYourArm(page, shots, touch) {
  const shot = async (name) => {
    if (shots) await page.screenshot({ path: join(shots, `your-arm${touch ? '-phone' : ''}-${name}.png`) });
  };
  let d = await ready(page, 'arm.urdf');
  assert.equal(d.urdfArm, 'base_link -> tool0, 6 joints');
  assert.equal(d.urdfFindings, '');
  assert(Number(d.planWaypoints) >= 2, 'it moves at once');
  await page.waitForTimeout(600);
  await shot('sample');
  await page.waitForFunction(() => document.querySelector('canvas').dataset.planPlaying === '0', null, { timeout: 60000 });

  // Drag the tool, and send it there.
  await press(page, 'goal', touch);
  await page.waitForTimeout(300);
  const before = (await state(page)).urdfGoal;
  if (!touch) {
    const [x, y] = JSON.parse((await state(page)).urdfTool);
    await page.mouse.move(x, y);
    await page.mouse.down();
    await page.mouse.move(x + 20, y + 45, { steps: 5 });
    await page.mouse.up();
    await page.waitForFunction((goal) => document.querySelector('canvas').dataset.urdfGoal !== goal, before);
    assert.equal((await state(page)).planWaypoints, '0', 'not planned yet');
    await press(page, 'plan', touch);
    await ready(page, 'arm.urdf');
  }
  // It may plan for less time than there is between two looks at it, so note it.
  await page.evaluate(() => {
    const canvas = document.querySelector('canvas');
    window.planned = false;
    new MutationObserver(() => { window.planned ||= canvas.dataset.planWorking === '1'; })
      .observe(canvas, { attributes: true, attributeFilter: ['data-plan-working'] });
  });
  await press(page, 'box', touch);
  await page.waitForFunction(() => window.planned);
  await page.waitForFunction(() => document.querySelector('canvas').dataset.planWorking === '0', null, { timeout: 60000 });
  assert(Number((await state(page)).planWaypoints) >= 2, 'past the box');
  await page.waitForTimeout(400);
  await shot('box');
  await press(page, 'trial', touch);
  await page.waitForFunction(() => document.querySelector('canvas').dataset.urdfTrial.endsWith('/50'), null, { timeout: 60000 });
  assert(parseInt((await state(page)).urdfTrial, 10) >= 45);
  const saving = page.waitForEvent('download');
  await press(page, 'srdf', touch);
  assert.equal((await saving).suggestedFilename(), 'robot.srdf');

  // With a cup in the hand, from here to there.
  const planned = async () => {
    await page.waitForFunction(() => document.querySelector('canvas').dataset.planWorking === '0', null, { timeout: 60000 });
    return state(page);
  };
  await press(page, 'box', touch);
  await planned();
  await press(page, 'upright', touch);
  await page.waitForFunction(() => document.querySelector('canvas').dataset.urdfUpright === '5');
  await page.waitForTimeout(300);
  assert(Number((await planned()).planWaypoints) >= 2, 'upright');
  await press(page, 'start_there', touch);
  await page.waitForFunction(() => document.querySelector('canvas').dataset.urdfStart === 'there');
  await page.waitForTimeout(300);
  d = await planned();
  assert(Number(d.planWaypoints) >= 2, 'from there');
  await page.waitForTimeout(500);
  await shot('upright');
  await press(page, 'upright', touch);
  await page.waitForFunction(() => document.querySelector('canvas').dataset.urdfUpright === '');
  await planned();

  // What is wrong with a file.
  await press(page, 'mistakes', touch);
  d = await ready(page, 'mistakes.urdf');
  assert.match(d.urdfFindings, /1 mesh was not read, so link2 goes through things/);
  assert.match(d.urdfFindings, /must be degrees/);
  await page.waitForTimeout(300);
  await shot('mistakes');

  const folder = await mkdtemp(join(tmpdir(), 'your-arm-'));
  try {
    const robot = join(folder, 'my_arm');
    await mkdir(join(robot, 'urdf'), { recursive: true });
    await mkdir(join(robot, 'meshes'));
    await mkdir(join(folder, 'alone'));
    await writeFile(join(robot, 'package.xml'), '<package><name>my_arm</name></package>');
    await writeFile(join(robot, 'urdf', 'my_arm.urdf'), urdf());
    await writeFile(join(robot, 'meshes', 'link2.obj'), mesh);
    await writeFile(join(folder, 'alone', 'robot.urdf'), urdf());
    // The same arm as a xacro file, which has to be told how long its links are.
    const xacro = join(folder, 'in_xacro');
    for (const size of ['short', 'long']) {
      await mkdir(join(xacro, 'config', size), { recursive: true });
      await writeFile(join(xacro, 'config', size, 'size.yaml'), `length: ${size === 'long' ? 0.2 : 0.15}\n`);
    }
    await mkdir(join(xacro, 'urdf'));
    await writeFile(join(xacro, 'package.xml'), '<package><name>in_xacro</name></package>');
    await writeFile(join(xacro, 'urdf', 'arm.urdf.xacro'), urdf()
      .replace('<robot name="my_arm">', `<robot name="my_arm" xmlns:xacro="http://www.ros.org/wiki/xacro">
        <xacro:arg name="size" default="unknown"/>
        <xacro:property name="size" value="\${xacro.load_yaml('$(find in_xacro)/config/$(arg size)/size.yaml')}"/>`)
      .replaceAll('xyz="0 0 0.15"', 'xyz="0 0 ${size.length}"'));

    if (touch) {
      // Phones have no folders to choose: the files alone.
      const choosing = page.waitForEvent('filechooser');
      await press(page, 'files', touch);
      await (await choosing).setFiles([join(robot, 'urdf', 'my_arm.urdf'), join(robot, 'meshes', 'link2.obj')]);
      d = await ready(page, 'my_arm.urdf');
      assert.equal(d.urdfFindings, '');
      return;
    }
    const choosing = page.waitForEvent('filechooser');
    await press(page, 'folder', touch);
    await (await choosing).setFiles(robot);
    d = await ready(page, 'my_arm/urdf/my_arm.urdf');
    assert.equal(d.urdfFindings, '');
    assert.equal(d.urdfArm, 'l0 -> l6, 6 joints');

    // The URDF first, and then the folder with what it lacks.
    await dropped(page, [join(folder, 'alone', 'robot.urdf')]);
    d = await ready(page, 'robot.urdf');
    assert.match(d.urdfFindings, /1 mesh was not read, so l2 goes/);
    await dropped(page, [join(robot, 'meshes')]);
    await page.waitForFunction(() => document.querySelector('canvas').dataset.urdfFindings === '', null, { timeout: 60000 });
    d = await ready(page, 'robot.urdf');
    assert.equal(d.urdfError, '');
    await page.waitForTimeout(300);
    await shot('folder');

    await dropped(page, [xacro]);
    d = await ready(page, 'in_xacro/urdf/arm.urdf.xacro');
    assert.equal(d.urdfArguments, 'size:=long', 'one that is there');
    await press(page, 'argument_size', touch);
    await page.waitForTimeout(400);
    // The list opens below: long, short.
    const [x, y] = JSON.parse((await state(page)).planActions).argument_size;
    await shot('xacro');
    await page.mouse.click(x - 15, y + 68);
    await page.waitForFunction(() => document.querySelector('canvas').dataset.urdfArguments === 'size:=short');
    d = await ready(page, 'in_xacro/urdf/arm.urdf.xacro');
    assert.equal(d.urdfArm, 'l0 -> l6, 6 joints');

    // Settings made for MoveIt are added to it.
    const moveit = join(folder, 'arm_moveit_config');
    await mkdir(join(moveit, 'config'), { recursive: true });
    await writeFile(join(moveit, 'package.xml'), '<package><name>arm_moveit_config</name></package>');
    const joints = [...urdf().matchAll(/<joint name="([^"]+)" type="revolute"/g)].map((m) => m[1]);
    assert.equal(joints.length, 6);
    await writeFile(join(moveit, 'config', 'arm.srdf'), `<robot name="my_arm">
      <group name="six"><chain base_link="l0" tip_link="l6"/></group>
      <group_state name="bent" group="six">${joints.map((j) => `<joint name="${j}" value="0.3"/>`).join('')}</group_state>
      ${[0, 1, 2, 3, 4].map((k) => `<disable_collisions link1="l${k}" link2="l6" reason="Never"/>`).join('\n')}</robot>`);
    // The first number without a point, a joint that is not there, and a setting that is misspelt.
    await writeFile(join(moveit, 'config', 'joint_limits.yaml'), `joint_limits:\n${joints.map((j, k) => `  ${k === 5 ? 'j55' : j}: # joint ${k}
    has_velocity_limits: true
    max_velocity: ${k ? 1.5 : 1}
    has_acceleration_limits: true
    max_acceleration: 3.0\n`).join('')}`);
    await writeFile(join(moveit, 'config', 'kinematics.yaml'), `six:
  kinematics_solver: kdl_kinematics_plugin/KDLKinematicsPlugin
  kinematics_solver_search_resolution: 0.005
  kinematics_solver_timout: 0.05\n`);
    await dropped(page, [moveit]);
    await page.waitForFunction(() => document.querySelector('canvas').dataset.urdfGroup === 'six');
    d = await ready(page, 'in_xacro/urdf/arm.urdf.xacro');
    assert.equal(d.urdfPoses, 'bent');
    assert.equal(d.urdfArguments, 'size:=short', 'as it was chosen');
    const goal = d.urdfGoal;
    await press(page, 'pose_bent', touch);
    await page.waitForFunction((old) => document.querySelector('canvas').dataset.urdfGoal !== old, goal);
    await ready(page, 'in_xacro/urdf/arm.urdf.xacro');
    await shot('moveit');
    assert.match(d.urdfConfig, /joint_limits.yaml:4 joint_limits.j0.max_velocity: has to be a number with a point/);
    assert.match(d.urdfConfig, /kinematics.yaml:4 six.kinematics_solver_timout: /);
    const both = new Map();
    const saved = (file) => both.set(file.suggestedFilename(), file);
    page.on('download', saved);
    await press(page, 'fix_config', touch);
    for (let i = 0; both.size < 2 && i < 100; i++) await page.waitForTimeout(100);
    page.off('download', saved);
    assert.deepEqual([...both.keys()].sort(), ['joint_limits.yaml', 'kinematics.yaml']);
    const limits = await readFile(await both.get('joint_limits.yaml').path(), 'utf8');
    assert.match(limits, /j0: # joint 0\n    has_velocity_limits: true\n    max_velocity: 1.0\n/);
    assert.match(limits, /  j55: # joint 5/, 'too short a name to be sure');
    await page.waitForTimeout(300);
    await shot('config');
    const fixing = page.waitForEvent('download', { timeout: 60000 });
    await press(page, 'fix_srdf', touch);
    const fixed = await fixing;
    assert.equal(fixed.suggestedFilename(), 'arm.srdf');
    const srdf = await readFile(await fixed.path(), 'utf8');
    assert.match(srdf, /<!-- They do touch: <disable_collisions link1="l\d" link2="l6" reason="Never"\/> -->/);
    await page.waitForTimeout(300);
    await shot('fixed');

    // Nothing is wrong with this one, and the planner looks too seldom for collisions.
    const ompl = `planning_plugins: [ompl_interface/OMPLPlanner]
response_adapters: [default_planning_response_adapters/AddTimeOptimalParameterization]\n`;
    await writeFile(join(moveit, 'config', 'ompl_planning.yaml'), ompl);
    await dropped(page, [moveit]);
    await page.waitForFunction(() => document.querySelector('canvas').dataset.urdfAdvice?.includes('longest_valid_segment_fraction'));
    await ready(page, 'in_xacro/urdf/arm.urdf.xacro');
    await press(page, 'advice', touch);
    await page.waitForTimeout(500);
    const all = new Map();
    const tuned = (file) => all.set(file.suggestedFilename(), file);
    page.on('download', tuned);
    await press(page, 'tune_config', touch);
    for (let i = 0; all.size < 3 && i < 100; i++) await page.waitForTimeout(100);
    page.off('download', tuned);
    await page.waitForTimeout(300);
    await shot('advice');
    const better = await readFile(await all.get('ompl_planning.yaml').path(), 'utf8');
    assert.ok(better.startsWith(`${ompl}six:\n  longest_valid_segment_fraction: 0.00`), better);

    // What is good for Humble has to change before Lyrical, and only that is shown and put right.
    await writeFile(join(moveit, 'config', 'ompl_planning.yaml'), `planning_plugin: ompl_interface/OMPLPlanner
request_adapters: >-
  default_planner_request_adapters/AddTimeOptimalParameterization
  default_planner_request_adapters/FixStartStateBounds\n`);
    await dropped(page, [moveit]);
    const about = (wanted) => page.waitForFunction((wanted) => {
      const said = document.querySelector('canvas').dataset.urdfConfig ?? '';
      return said.includes('ompl_planning.yaml:1') === wanted.ompl && said.includes('kinematics.yaml:4') === wanted.solver;
    }, wanted);
    await about({ ompl: true, solver: true });
    await ready(page, 'in_xacro/urdf/arm.urdf.xacro');
    await press(page, 'for-humble', touch);
    await about({ ompl: false, solver: true });
    await press(page, 'for-lyrical', touch);
    await about({ ompl: true, solver: true });
    await press(page, 'from-humble', touch);
    await about({ ompl: true, solver: false });
    await page.waitForTimeout(300);
    await shot('upgrade');
    const renewing = page.waitForEvent('download', { timeout: 60000 });
    await press(page, 'fix_config', touch);
    const renewed = await renewing;
    assert.equal(renewed.suggestedFilename(), 'ompl_planning.yaml');
    assert.match(await readFile(await renewed.path(), 'utf8'), /^planning_plugins: \[ompl_interface\/OMPLPlanner\]\nrequest_adapters:\n  - default_planning_request_adapters\/CheckStartStateBounds\nresponse_adapters:/);
  } finally {
    await rm(folder, { recursive: true });
  }
}
