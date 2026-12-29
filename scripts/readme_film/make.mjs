// Makes the film at the top of README.md, docs/assets/intro.webp, and intro.mp4 in FOLDER:
//   npm install three   (anywhere: THREE is its node_modules)
//   node scripts/readme_film/make.mjs THREE PACKAGES FOLDER
// PACKAGES is the share folder of a ROS 2 with moveit_resources_panda_description and
// moveit_resources_panda_moveit_config, for the looks and the settings of the arm. Needs
// Playwright, ffmpeg, Python with Pillow, Rust and the fonts Inter and DejaVu Sans Mono. Takes some minutes.
import { execFileSync } from 'node:child_process';
import { mkdir, readFile, writeFile } from 'node:fs/promises';
import { createServer } from 'node:http';
import { createRequire } from 'node:module';
import { extname, join, normalize, resolve } from 'node:path';
import { fileURLToPath } from 'node:url';

const { chromium } = createRequire(import.meta.url)('playwright');
const here = fileURLToPath(new URL('.', import.meta.url));
const root = join(here, '../..');
const [three, packages, out] = process.argv.slice(2).map((path) => resolve(path));
const FPS = 20;
const WORKERS = 3;
const run = (program, args) => execFileSync(program, args, {
  cwd: root, maxBuffer: 1 << 28, stdio: ['ignore', 'pipe', 'inherit'],
});

// The motions: with the file as it is, and as rr-nav corrects it.
await mkdir(join(out, 'frames'), { recursive: true });
const wrong = join(here, 'nav2_params.yaml');
const right = join(out, 'corrected.yaml');
run('cargo', ['run', '--release', '-p', 'rust_robotics', '--bin', 'rr-nav', '--', wrong, '--fix', right]);
await writeFile(join(out, 'motion.json'), run('cargo', ['run', '--release',
  '--manifest-path', join(here, 'motion/Cargo.toml'), '--target-dir', join(out, 'target'), '--',
  wrong, right, join(packages, 'moveit_resources_panda_moveit_config'), packages]));

const places = [
  ['/three/', join(three, 'three/')],
  ['/panda/', join(packages, 'moveit_resources_panda_description/meshes/visual/')],
  ['/motion.json', join(out, 'motion.json')],
  ['/film.html', join(here, 'film.html')],
];
const types = { '.html': 'text/html', '.js': 'text/javascript' };
const server = createServer(async (request, response) => {
  const path = normalize(decodeURIComponent(new URL(request.url, 'http://x').pathname));
  const [from, to] = places.find(([from]) => path.startsWith(from)) ?? [];
  try {
    const body = await readFile(to + path.slice(from.length));
    response.writeHead(200, { 'content-type': types[extname(path)] ?? 'application/octet-stream' }).end(body);
  } catch {
    response.writeHead(404).end();
  }
});
await new Promise((done) => server.listen(0, '127.0.0.1', done));

await Promise.all([...Array(WORKERS).keys()].map(async (worker) => {
  const browser = await chromium.launch({
    args: ['--use-gl=angle', '--use-angle=swiftshader', '--enable-unsafe-swiftshader', '--ignore-gpu-blocklist'],
  });
  const page = await browser.newPage({ viewport: { width: 1280, height: 720 } });
  page.on('pageerror', (error) => { throw error; });
  await page.goto(`http://127.0.0.1:${server.address().port}/film.html`);
  await page.waitForFunction('window.render', null, { timeout: 60000 });
  const frames = Math.round(await page.evaluate('SECONDS') * FPS);
  for (let k = worker; k < frames; k += WORKERS) {
    await page.evaluate(`render(${k / FPS})`);
    await page.screenshot({ path: join(out, 'frames', `${String(k).padStart(4, '0')}.png`) });
  }
  await browser.close();
}));
server.close();

const frames = ['-v', 'error', '-y', '-framerate', String(FPS), '-i', join(out, 'frames', '%04d.png')];
run('ffmpeg', [...frames, '-pix_fmt', 'yuv420p', '-crf', '18', '-preset', 'slow', '-movflags', '+faststart', join(out, 'intro.mp4')]);
run('python3', [join(here, 'webp.py'), join(out, 'frames'), String(1000 / FPS), join(root, 'docs/assets/intro.webp')]);
