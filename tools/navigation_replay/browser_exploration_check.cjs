const assert = require('node:assert/strict');
const fs = require('node:fs');
const http = require('node:http');
const https = require('node:https');
const path = require('node:path');
const { chromium } = require('C:/Users/Admin/.cache/codex-runtimes/codex-primary-runtime/dependencies/node/node_modules/playwright');

const SCENES = [
  'dead-end', 'long-dead-end-45', 'long-wall', 'scatter-5-s1',
  'maze_03_low', 'maze_05_floating', 'maze_06_low', 'maze_08',
];
const BASELINE = 'route-reset';
const D162 = 'd162';
const LEGACY = ['design', 'main', 'impl', 'fab_main', 'fab_latest'];
const READY = 'body[data-ready="true"]';
const SHADOW_LABELS = { full: '全部动作（影子）', walk: '只走路（影子）' };
const shadowActions = data => data?.shadow_actions ?? (data?.shadow_full_actions ? 'full' : null);

function json(url) {
  const client = new URL(url).protocol === 'https:' ? https : http;
  return new Promise((resolve, reject) => {
    client.get(url, response => {
      const chunks = [];
      response.on('data', chunk => chunks.push(chunk));
      response.on('error', reject);
      response.on('end', () => {
        try {
          assert.equal(response.statusCode, 200, url);
          resolve(JSON.parse(Buffer.concat(chunks)));
        } catch (error) {
          reject(error);
        }
      });
    }).on('error', reject);
  });
}

function sceneUrl(base, source, scene) {
  return base + '/api/exploration/scene?' + new URLSearchParams({ source, scene });
}

function replayUrl(base, params) {
  return base + '/exploration.html?' + new URLSearchParams({ map: '2d', ...params });
}

async function openReplay(page, base, params) {
  const response = await page.goto(replayUrl(base, params));
  assert.ok(response.ok());
  try {
    await page.locator(READY).waitFor();
  } catch (error) {
    throw new Error(`探索回放未就绪 ${page.url()} · ${await page.locator('#status').textContent()}`, { cause: error });
  }
}

function screenshotTick(oldScene, newScene) {
  const last = Math.min(oldScene.frames.at(-1).t, newScene.frames.at(-1).t);
  const middle = last * 0.67;
  const usable = newScene.frames.filter(frame => frame.t >= last * 0.25 && frame.t <= last);
  const routes = usable.filter(frame => frame.route != null);
  const straightened = routes.filter(frame => newScene.routes[frame.route].straightened?.length);
  const candidates = straightened.length ? straightened : routes;
  return candidates.reduce(
    (best, frame) => best === null || Math.abs(frame.t - middle) < Math.abs(best - middle) ? frame.t : best,
    null,
  ) ?? Math.round(middle);
}

async function assertDrawn(panel) {
  const painted = await panel.locator('canvas').evaluate(canvas => {
    const pixels = canvas.getContext('2d').getImageData(0, 0, canvas.width, canvas.height).data;
    const colors = new Set();
    for (let i = 0; i < pixels.length && colors.size < 8; i += 4 * 131) {
      const [r, g, b, a] = pixels.subarray(i, i + 4);
      colors.add((r << 24) | (g << 16) | (b << 8) | a);
    }
    return colors.size;
  });
  assert.ok(painted >= 8, '地图画布应包含地形和轨迹图层');
}

async function checkExistingPages(page, base) {
  const navigation = await json(base + '/api/catalog');
  const physics = await json(base + '/api/physics/catalog');
  await page.goto(base + '/');
  assert.equal(await page.locator('a[href$="exploration.html"]').count(), 1, '首页应有探索回放入口');
  if (!navigation.batches.length) {
    await page.getByText('没有找到可识别的导航实验记录', { exact: true }).waitFor();
    assert.ok(await page.locator('#play').isDisabled());
  }
  await page.goto(base + '/physics.html');
  if (!physics.runs.some(run => run.complete)) {
    await page.getByText('没有找到完整的 B08 / B09 物理证据', { exact: true }).waitFor();
    assert.ok(await page.locator('#play').isDisabled());
    await page.keyboard.press('Space');
  }
}

async function checkShadow(page, base, source, output) {
  const scene = 'maze_03_pits';
  const walkOnly = shadowActions(source) === 'walk';
  const label = SHADOW_LABELS[shadowActions(source)];
  const payload = await json(sceneUrl(base, source.id, scene));
  const frame = payload.frames.find(f => {
    const result = payload.routes[f.route]?.shadow;
    return walkOnly ? result?.route.length > 1 && Number.isFinite(result.actual_route_cost_ticks)
      : result?.legs.some(leg => leg.kind === 'jump_gap');
  });
  assert.ok(frame, '坑迷宫应有与影子动作集对应的搜索');
  const shadow = payload.routes[frame.route].shadow;
  await openReplay(page, base, { scene, src: source.id, t: frame.t });
  const layer = page.getByRole('checkbox', { name: label });
  assert.ok(await layer.isVisible());
  assert.ok(await layer.isChecked());
  assert.ok(await page.locator('#legend').getByText(label, { exact: true }).isVisible());
  assert.ok(await page.locator('#state').getByText('影子路线', { exact: true }).isVisible());
  const readout = page.locator('#state dt:text-is("影子路线") + dd');
  const actual = Object.hasOwn(shadow, 'actual_route_cost_ticks');
  const ticks = actual ? shadow.actual_route_cost_ticks : shadow.route_cost_ticks;
  assert.ok((await readout.innerText()).includes(
    `${actual ? '实际' : '全部动作'} ${ticks} tick · 只走路 ${shadow.walk_route_cost_ticks} tick`,
  ));
  if (walkOnly) assert.deepEqual(shadow.legs, []);
  else assert.match(await readout.innerText(), /跨坑/);
  const canvas = page.locator('#map');
  const image = () => canvas.evaluate(element => element.toDataURL());
  const enabled = await image();
  await layer.uncheck();
  assert.notEqual(await image(), enabled, '关闭影子图层应改变画布');
  await layer.check();
  assert.equal(await image(), enabled, '重新打开应恢复原图层');
  const shots = [];
  for (const scheme of ['light', 'dark']) {
    await page.emulateMedia({ colorScheme: scheme });
    if (scheme === 'dark') {
      await page.waitForFunction(light => document.getElementById('map').toDataURL() !== light, enabled);
    }
    await assertDrawn(page.locator('.canvas-panel'));
    const screenshot = path.join(output, `shadow-pits-${scheme}.png`);
    await page.screenshot({ path: screenshot, fullPage: true });
    shots.push({ scene, t: frame.t, screenshot });
  }
  await page.emulateMedia({ colorScheme: 'light' });

  const costly = await json(sceneUrl(base, source.id, 'maze_07'));
  const costlyFrame = costly.frames.find(f => {
    const result = costly.routes[f.route]?.shadow;
    if (!Number.isFinite(result?.walk_route_cost_ticks)) return false;
    const cost = Object.hasOwn(result, 'actual_route_cost_ticks') ? result.actual_route_cost_ticks : result.route_cost_ticks;
    return Number.isFinite(cost) && cost > result.walk_route_cost_ticks;
  });
  assert.ok(costlyFrame, 'maze_07 应有对照代价更高的搜索');
  await openReplay(page, base, { scene: 'maze_07', src: source.id, t: costlyFrame.t });
  const warning = page.locator('#state dd.shadow-costlier');
  assert.match(await warning.innerText(), /更贵$/);
  assert.notEqual(await warning.evaluate(element => getComputedStyle(element).color),
    await page.locator('#state dd').first().evaluate(element => getComputedStyle(element).color));
  const screenshot = path.join(output, 'shadow-costlier.png');
  await page.screenshot({ path: screenshot, fullPage: true });
  shots.push({ scene: 'maze_07', t: costlyFrame.t, screenshot });

  await page.locator('#source').selectOption(BASELINE);
  await page.locator(READY).waitFor();
  assert.equal(await layer.isVisible(), false, '旧来源应隐藏影子图层控件');
  assert.equal(await page.locator('#state').getByText('影子路线', { exact: true }).count(), 0);
  assert.equal(await page.locator('#legend').getByText(label, { exact: true }).count(), 0);
  return shots;
}

async function main() {
  const base = (process.argv[2] ?? 'http://127.0.0.1:8766').replace(/\/$/, '');
  const output = path.resolve(process.argv[3] ?? path.join(__dirname, '../../artifacts/exploration-replay/shots/d162'));
  const catalog = await json(base + '/api/exploration/catalog');
  assert.equal(catalog.baseline, BASELINE);
  const sources = new Map(catalog.sources.map(source => [source.id, source]));
  for (const id of [...LEGACY, BASELINE, D162]) {
    assert.ok(sources.has(id), `来源目录缺少 ${id}`);
  }
  const shadow = process.argv[4] ? sources.get(process.argv[4])
    : catalog.sources.find(source => shadowActions(source));
  if (process.argv[4]) assert.ok(shadowActions(shadow), '需要带影子数据的来源');
  const fabric = catalog.sources.find(source => source.id.startsWith('fabric-'));
  assert.ok(fabric?.fabric, '需要一份自动发现的 Fabric 实机记录');
  const fabricScene = Object.keys(fabric.scenes)[0];
  assert.ok(fabricScene, '实机来源应有可回放的场景');

  // Keep pixel comparisons on one raster backend when Edge reads the canvas back.
  const browser = await chromium.launch({ channel: 'msedge', headless: true, args: ['--disable-accelerated-2d-canvas'] });
  try {
    const page = await browser.newPage({ viewport: { width: 1440, height: 1050 }, colorScheme: 'light' });
    const errors = [];
    const sceneRequests = [];
    page.on('pageerror', error => errors.push(error.message));
    page.on('request', request => {
      const url = new URL(request.url());
      if (url.pathname === '/api/exploration/scene') sceneRequests.push(url.searchParams.get('source'));
    });
    page.on('response', response => {
      if (response.url().startsWith(base + '/api/') && !response.ok()) {
        errors.push(`${response.status()}: ${response.url()}`);
      }
    });

    await checkExistingPages(page, base);
    await openReplay(page, base, { scene: 'dead-end', src: BASELINE });
    assert.deepEqual(sceneRequests, [BASELINE], '单份回放只应读取当前来源的这一场');
    const panel = page.locator(`.canvas-panel[data-source="${BASELINE}"]`);
    assert.ok(await panel.isVisible());
    assert.ok(await page.locator('#overview tr[data-id]').count() >= 33);
    const slider = page.locator('#slider');
    const initialTick = Number(await slider.inputValue());
    await page.locator('#fwd1').click();
    assert.equal(Number(await slider.inputValue()), initialTick + 1);
    await page.locator('#back1').click();
    assert.equal(Number(await slider.inputValue()), initialTick);

    const events = page.locator('#timeline li[data-t]');
    assert.ok(await events.count(), '回放应显示逐 tick 事件');
    const eventTick = await events.first().getAttribute('data-t');
    await events.first().click();
    assert.equal(await slider.inputValue(), eventTick);
    assert.match(await page.locator('#state').innerText(), /身体/);
    await page.locator('#layer-truth').uncheck();
    await page.locator('#layer-truth').check();
    await assertDrawn(panel);

    await page.locator('#source').selectOption(D162);
    const newPanel = page.locator(`.canvas-panel[data-source="${D162}"]:visible`);
    await newPanel.waitFor();
    await page.locator(READY).waitFor();
    const headers = await page.locator('#overviewHead th').allTextContents();
    const deltaColumn = headers.findIndex(label => label.includes('D162 拉直模拟 比主线模拟'));
    assert.ok(deltaColumn > 0, 'D162 总览应与新主线模拟对照');
    const delta = sources.get(D162).scenes.dead_end.stats.ticks - sources.get(BASELINE).scenes.dead_end.stats.ticks;
    assert.equal(await page.locator('#overview tr[data-id="dead_end"] td').nth(deltaColumn).innerText(),
      delta > 0 ? '+' + delta : String(delta));

    await openReplay(page, base, { scene: fabricScene, src: fabric.id, t: 40 });
    const fabricPanel = page.locator(`.canvas-panel[data-source="${fabric.id}"]`);
    assert.ok(await fabricPanel.isVisible());
    assert.ok(Number(await slider.getAttribute('max')) > 0);
    assert.match(await page.locator('#state').innerText(), /探索状态/);
    await assertDrawn(fabricPanel);

    fs.mkdirSync(output, { recursive: true });
    const shots = [];
    if (shadow) shots.push(...await checkShadow(page, base, shadow, output));
    for (const name of SCENES) {
      const scene = name.replaceAll('-', '_');
      const [oldScene, newScene] = await Promise.all([
        json(sceneUrl(base, BASELINE, scene)),
        json(sceneUrl(base, D162, scene)),
      ]);
      const t = screenshotTick(oldScene, newScene);
      sceneRequests.length = 0;
      await openReplay(page, base, { scene, sources: [BASELINE, D162].join(','), t, shot: 1 });
      assert.deepEqual([...sceneRequests].sort(), [BASELINE, D162].sort());
      const panels = page.locator('.canvas-panel:visible');
      assert.equal(await panels.count(), 2);
      const [left, right] = await Promise.all([panels.first().boundingBox(), panels.last().boundingBox()]);
      assert.ok(right.x >= left.x + left.width && Math.abs(left.y - right.y) < 2, '两份路线应水平并排');
      await Promise.all([assertDrawn(panels.first()), assertDrawn(panels.last())]);
      assert.equal(Number(await slider.inputValue()), t);
      const screenshot = path.join(output, `${name}.png`);
      await page.screenshot({ path: screenshot, fullPage: true });
      shots.push({ scene, t, screenshot });
    }

    await page.setViewportSize({ width: 390, height: 844 });
    await openReplay(page, base, { scene: 'dead-end', sources: [BASELINE, D162].join(',') });
    assert.ok(await page.evaluate(() => document.documentElement.scrollWidth <= innerWidth), '移动布局不应横向溢出');
    assert.deepEqual(errors, []);
    console.log(JSON.stringify({ passed: true, fabric: fabric.id, fabricScene, shadow, shots }));
  } finally {
    await browser.close();
  }
}

main().catch(error => {
  console.error(error);
  process.exitCode = 1;
});
