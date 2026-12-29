// Makes the film at the top of README.md, docs/assets/intro.gif, and intro.mp4 next to
// the pictures that it is made of:
//   node scripts/readme_film/make.mjs DIST FOLDER
// DIST is the built playground, FOLDER one for the pictures. Needs Playwright, ffmpeg and the
// fonts Inter and DejaVu Sans Mono, and on a computer without a screen xvfb-run in front.
import { execFileSync } from 'node:child_process';
import { mkdir, readFile } from 'node:fs/promises';
import { createServer } from 'node:http';
import { createRequire } from 'node:module';
import { extname, join, normalize, resolve } from 'node:path';
import { fileURLToPath } from 'node:url';

const { chromium } = createRequire(import.meta.url)('playwright');
const here = fileURLToPath(new URL('.', import.meta.url));
const [dist, out] = process.argv.slice(2).map((path) => resolve(path));
const FPS = 12.5;
const SECONDS = 26;

const types = { '.html': 'text/html', '.js': 'text/javascript', '.wasm': 'application/wasm', '.png': 'image/png' };
const server = createServer(async (request, response) => {
  const path = normalize(decodeURIComponent(new URL(request.url, 'http://x').pathname));
  const file = path === '/film.html' ? join(here, path)
    : path.startsWith('/shots/') ? join(out, path.slice(7)) : join(dist, path === '/' ? 'index.html' : path);
  try {
    const body = await readFile(file);
    response.writeHead(200, { 'content-type': types[extname(file)] ?? 'application/octet-stream' }).end(body);
  } catch {
    response.writeHead(404).end();
  }
});
await new Promise((done) => server.listen(0, '127.0.0.1', done));
const origin = `http://127.0.0.1:${server.address().port}`;
const name = (k) => `${String(k).padStart(4, '0')}.png`;

// Pulls the slider of a tab along, from x0 to x1, and takes a picture at each of n places.
async function shoot(folder, query, ready, [x0, x1, y], n) {
  await mkdir(join(out, folder), { recursive: true });
  const browser = await chromium.launch({
    headless: false,
    args: ['--use-gl=angle', '--use-angle=swiftshader', '--enable-unsafe-swiftshader',
      '--ignore-gpu-blocklist', '--force-device-scale-factor=1.5'],
  });
  const page = await (await browser.newContext({
    viewport: { width: 1120, height: 630 }, deviceScaleFactor: 1.5,
  })).newPage();
  await page.goto(`${origin}/?${query}`);
  await page.waitForFunction((ready) => {
    const d = document.querySelector('canvas')?.dataset;
    return d && Object.entries(ready).every(([key, value]) => d[key] === value);
  }, ready, { timeout: 90000 });
  await page.waitForTimeout(6000);
  await page.mouse.move(x0, y);
  await page.mouse.down();
  for (let k = 0; k < n; k++) {
    await page.mouse.move(x0 + (x1 - x0) * k / (n - 1), y);
    await page.waitForTimeout(120);
    await page.screenshot({ path: join(out, folder, name(k)) });
  }
  await browser.close();
}

await Promise.all([
  shoot('drive', 'tab=nav2&nav2_sample=mistakes', { replayComplete: '1' }, [437, 1014, 455], 72),
  shoot('arm', 'tab=urdf&urdf_sample=arm&urdf_box=1', { urdfReady: '1', planWorking: '0' }, [343, 925, 523], 48),
]);

await mkdir(join(out, 'film'), { recursive: true });
const browser = await chromium.launch();
const page = await browser.newPage({ viewport: { width: 1200, height: 675 }, deviceScaleFactor: 1.6 });
await page.goto(`${origin}/film.html`);
await page.evaluate('load()');
for (let k = 0; k < SECONDS * FPS; k++) {
  await page.evaluate(`render(${k / FPS})`);
  await page.screenshot({ path: join(out, 'film', name(k)) });
}
await browser.close();
server.close();

const frames = ['-v', 'error', '-y', '-framerate', String(FPS), '-i', join(out, 'film', '%04d.png')];
execFileSync('ffmpeg', [...frames, '-pix_fmt', 'yuv420p', '-r', '25', '-crf', '20', '-movflags', '+faststart', join(out, 'intro.mp4')]);
execFileSync('ffmpeg', [...frames, '-filter_complex',
  'scale=1200:-1:flags=lanczos,split[a][b];[a]palettegen=max_colors=96:stats_mode=full[p];[b][p]paletteuse=dither=none:diff_mode=rectangle',
  join(here, '../../docs/assets/intro.gif')]);
