const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const { chromium } = require('C:/Users/Admin/.cache/codex-runtimes/codex-primary-runtime/dependencies/node/node_modules/playwright');

const READY = 'body[data-ready="true"]';
const WALL = 'maze_03_low';
const WALL_RUN = '20261124T135421034514Z-c5f1af6d';
const SNOW = 't327_snow_transitions';
const SNOW_RUN = '20261125T061821014862Z-25581455';
const D164 = 'd164-t288';

async function json(base, endpoint, params = {}) {
  const url = `${base}/api/exploration/${endpoint}?${new URLSearchParams(params)}`;
  const response = await fetch(url);
  assert.ok(response.ok, `${response.status} ${url}`);
  return response.json();
}

async function openReplay(page, base, params) {
  const response = await page.goto(`${base}/exploration.html?${new URLSearchParams(params)}`);
  assert.ok(response.ok());
  try {
    await page.locator(READY).waitFor();
  } catch (error) {
    throw new Error(`回放未就绪 ${page.url()} · ${await page.locator('#status').textContent()}`, { cause: error });
  }
}

async function rendered(canvas) {
  await canvas.evaluate(() => new Promise(resolve => requestAnimationFrame(() => requestAnimationFrame(resolve))));
  return canvas.evaluate(element => element.toDataURL());
}

function assertWallEvidence(scene) {
  const { base, terrain, seen_tiles: tiles } = scene.spatial;
  const frame = tick => scene.frames.find(item => item.t === tick).spatial;
  const isBlock = (x, y, z) => block => block[0] === x && block[1] === y && block[2] === z;
  const groundBehindWall = isBlock(15, base - 1, 10);
  assert.equal(terrain.find(isBlock(15, base, 9))[5][0][4], 1);
  assert.equal(frame(83).p[1], base);
  assert.ok(frame(83).p[1] + frame(83).eye_height > base + 1);
  assert.equal(frame(83).seen.some(id => groundBehindWall(tiles[id])), false);
  assert.equal(frame(85).seen.some(id => groundBehindWall(tiles[id])), true);
  assert.equal(frame(92).ground, true);
  assert.equal(frame(92).p[1], base + 1);
}

async function main() {
  const base = (process.argv[2] ?? 'http://127.0.0.1:8766').replace(/\/$/, '');
  const output = path.resolve(process.argv[3] ?? path.join(__dirname, '../../output/playwright/navigation-replay'));
  const { sources } = await json(base, 'catalog');
  const wall = sources.find(source => source.fabric && source.label.includes(WALL_RUN) && source.scenes[WALL]);
  const snow = sources.find(source => source.fabric && source.label.includes(SNOW_RUN) && source.scenes[SNOW]);
  assert.ok(wall && snow, '需要薄雪及矮墙的两份封存实机记录');
  const legacy = sources.find(source => source.id === 'design');
  assert.ok(legacy?.scenes[WALL], '需要无配套夹具的平面档案');
  const projected = sources.find(source => source.id === D164);
  assert.ok(projected?.scenes[WALL], '需要 D164 T288 模拟回放及配套夹具');
  const wallScene = await json(base, 'scene', { source: wall.id, scene: WALL });
  assertWallEvidence(wallScene);
  const simulation = await json(base, 'scene', { source: D164, scene: WALL });
  assert.equal(simulation.spatial?.projected, true, '匹配夹具的 D164 模拟应提供 3D 地形');
  assert.equal(simulation.spatial.vision, null);
  assert.ok(simulation.spatial.terrain.some(([x, y, z, , , boxes]) =>
    x === 0 && y === simulation.spatial.base && z === 0 && boxes[0][4] === 1));
  assert.ok(simulation.frames.every(frame => !Object.hasOwn(frame.spatial ?? {}, 'p')),
    '平面档案不补写逐帧三维位置');

  const browser = await chromium.launch({ channel: 'msedge', headless: true, args: ['--disable-accelerated-2d-canvas'] });
  try {
    const page = await browser.newPage({ viewport: { width: 1440, height: 1000 }, colorScheme: 'dark' });
    const errors = [];
    page.on('pageerror', error => errors.push(error.message));
    await openReplay(page, base, {});
    assert.ok(sources.find(source => source.id === new URL(page.url()).searchParams.get('src'))?.spatial,
      '正式入口应优先展示可用的 Fabric 记录');
    assert.equal(await page.locator('#map').getAttribute('data-projection'), 'orthographic');

    await openReplay(page, base, { src: wall.id, scene: WALL, t: 83 });
    const canvas = page.locator('#map');
    await page.waitForFunction(() => document.querySelector('#map')?.dataset.projection === 'orthographic');
    const slider = page.locator('#slider');
    assert.equal(await slider.inputValue(), '83');
    assert.match(await page.locator('#state').innerText(), /脚高/);
    const chart = page.locator('#height-chart');
    assert.ok(await chart.isVisible());
    const before = await rendered(canvas);
    await page.locator('#fwd1').click();
    await page.locator('#fwd1').click();
    assert.equal(await slider.inputValue(), '85');
    assert.notEqual(await rendered(canvas), before, '同一时间轴应更新三维画布');
    await page.locator('#back1').click();
    await page.locator('#back1').click();
    assert.equal(await slider.inputValue(), '83');

    const bounds = await canvas.boundingBox();
    const [x, y] = [bounds.x + bounds.width * .55, bounds.y + bounds.height * .46];
    await page.mouse.move(x, y);
    await page.mouse.down();
    await page.mouse.move(x + 50, y - 10, { steps: 6 });
    await page.mouse.up();
    await page.waitForFunction(() => document.querySelector('#map')?.dataset.projection === 'perspective');
    await page.getByRole('button', { name: '重置相机', exact: true }).click();
    await page.waitForFunction(() => document.querySelector('#map')?.dataset.projection === 'orthographic');
    await page.getByRole('button', { name: '俯视', exact: true }).click();
    assert.notEqual(await rendered(canvas), before);
    await page.getByRole('button', { name: '跟随', exact: true }).click();
    assert.equal(await canvas.getAttribute('data-camera-mode'), 'follow');
    await page.getByRole('button', { name: '环绕', exact: true }).click();

    const withTruth = await rendered(canvas);
    await page.locator('#layer-truth').uncheck();
    assert.notEqual(await rendered(canvas), withTruth, '关闭真实地图应去掉未观察几何');
    await page.locator('#layer-truth').check();
    const withVision = await rendered(canvas);
    await page.locator('#layer-vision').uncheck();
    assert.notEqual(await rendered(canvas), withVision, '视野可独立切换');
    await page.locator('#layer-vision').check();

    await chart.click({ position: { x: 6, y: 18 } });
    assert.equal(await slider.inputValue(), '0');
    await page.locator('#play').click();
    await page.waitForFunction(() => Number(document.querySelector('#slider').value) > 2);
    await page.locator('#play').click();
    await page.locator('#slider').fill('83');

    fs.mkdirSync(output, { recursive: true });
    await page.evaluate(() => window.scrollTo(0, 0));
    await page.screenshot({ path: path.join(output, 'exploration-3d-wall.png') });
    await page.locator('#mapMode').selectOption('2d');
    await page.waitForURL(url => url.searchParams.get('map') === '2d');
    assert.equal(await slider.inputValue(), '83');
    assert.equal(await page.locator('#map').getAttribute('data-projection'), null);
    await page.reload();
    await page.locator(READY).waitFor();
    assert.equal(await page.locator('#mapMode').inputValue(), '2d');
    assert.equal(await slider.inputValue(), '83');

    await openReplay(page, base, { sources: `${legacy.id},${wall.id}`, scene: WALL, t: 83 });
    const panels = page.locator('.canvas-panel');
    assert.equal(await panels.count(), 2);
    assert.equal(await panels.locator('canvas[data-projection]').count(), 1, '混合对照保留旧来源的平面画布');
    assert.equal(await slider.inputValue(), '83');

    await openReplay(page, base, { src: wall.id, scene: WALL, t: 83 });
    await page.locator('#source').selectOption(D164);
    await page.locator(READY).waitFor();
    const projectedPanel = page.locator(`.canvas-panel[data-source="${D164}"]`);
    assert.match(await projectedPanel.innerText(), /3D 地形.*平面轨迹/);
    assert.equal(await canvas.getAttribute('data-projection'), 'orthographic');
    assert.equal(await slider.inputValue(), '83');
    assert.equal(await chart.isVisible(), false);
    assert.equal(await page.locator('#layer-vision').isVisible(), false);
    assert.equal(await page.locator('#layer-seen').isVisible(), false);
    assert.equal(await page.locator('#layer-air').isVisible(), false);
    assert.equal(await page.locator('#state dt:text-is("脚高 Y")').count(), 0);
    const projectedImage = await rendered(canvas);
    await page.locator('#layer-shadow').uncheck();
    assert.notEqual(await rendered(canvas), projectedImage, '影子路线在旧档的 3D 视图中仍可切换');
    await page.locator('#layer-shadow').check();
    assert.equal(await rendered(canvas), projectedImage);
    await page.locator('#slider').fill('100');
    assert.notEqual(await rendered(canvas), projectedImage, 'D164 的旧轨迹应随时间轴推进');
    await page.locator('#slider').fill('83');
    assert.equal(await rendered(canvas), projectedImage, '回拖应恢复同一帧的已知地形和轨迹');
    await page.evaluate(() => window.scrollTo(0, 0));
    await page.screenshot({ path: path.join(output, 'exploration-3d-d164.png') });
    await openReplay(page, base, { sources: `${D164},${wall.id},${legacy.id}`, scene: WALL, t: 83 });
    assert.equal(await panels.count(), 3);
    assert.equal(await panels.locator('canvas[data-projection]').count(), 2);
    assert.ok(await page.locator('#layer-vision').isVisible());

    await openReplay(page, base, { src: snow.id, scene: SNOW, t: 92 });
    assert.ok(await page.locator('#height-chart').isVisible());
    assert.equal(await page.locator('#state dt:text-is("脚高 Y") + dd').innerText(), '64.375');
    await page.setViewportSize({ width: 390, height: 844 });
    assert.ok(await page.evaluate(() => document.documentElement.scrollWidth <= innerWidth));
    assert.deepEqual(errors, []);
    console.log('Fabric 3D, D164 projected replay, legacy 2D, camera, timeline, observation layers, and mixed comparison passed.');
  } finally {
    await browser.close();
  }
}

main().catch(error => {
  console.error(error);
  process.exitCode = 1;
});
