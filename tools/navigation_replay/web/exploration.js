import { createReplay3D } from './exploration-3d.mjs';

const $ = id => document.getElementById(id);
const palette = new Map();
function css(name) {
  if (!palette.has(name)) palette.set(name, getComputedStyle(document.documentElement).getPropertyValue(name).trim());
  return palette.get(name);
}
const escape = value => String(value).replace(/[&<>"']/g, char => ({
  '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;',
})[char]);
const metric = value => value ?? '未记录';
const distance = value => Number.isFinite(value) ? value.toFixed(2) : '未记录';
const KIND = {
  route: ['建议路线', '--route'], handover: ['交接', '--handover'],
  nav_update: ['导航接续', '--nav'], pass: ['经过', '--cp'],
  op: ['观察点', '--op'], place: ['放置方块', '--place'], mine: ['挖掘方块', '--mine'],
  accident: ['意外', '--goal'], arrive: ['到达', '--goal'],
};
const MODE = { direct: '直线', search: '搜索', known: '终点已知' };
const STATE = { candidate: '候选', handed: '已交给导航', pending: '已交出、等经过', passed: '经过', superseded: '被取代', seen: '看到了' };
const SHADOW_LABELS = { full: '全部动作（影子）', walk: '只走路（影子）' };
const SHADOW_ACTIONS = { jump_gap: '跨坑', long_jump: '长跳', jump_up: '跳上', step: '台阶', controlled_drop: '下落' };
const actionName = kind => SHADOW_ACTIONS[kind] || kind;
const SPEED_BANDS = [
  [5, '--speed-sprint', '≥5 格/秒'],
  [4, '--speed-cruise', '4–5 格/秒'],
  [2.5, '--speed-slow', '2.5–4 格/秒'],
  [0, '--speed-crawl', '<2.5 格/秒'],
];
const speedColor = v => css(SPEED_BANDS.find(([min]) => v >= min)?.[1] || '--speed-crawl');
const layerDefs = [
  ['truth', '真实地图'], ['known', '已知地图'], ['vision', '视野'], ['route', '建议路线'],
  ['shadow', ''],
  ['straightened', 'D162 拉直段'], ['advice', '交给导航的建议段'], ['nav', '导航路线'], ['gates', '检查点的门'],
  ['trail', '轨迹'], ['speed', '速度'], ['handover', '交接'],
];
const spatialLayers = [
  ['seen', '本帧观察'], ['air', '已观测空气'], ['checkpoints', '检查点'],
  ['explore', '探索点'], ['look', '头部朝向'], ['target', '导航目标'],
];
const layers = Object.fromEntries([...layerDefs, ...spatialLayers].map(([key]) => [key, key !== 'air']));
const initial = new URLSearchParams(location.search || location.hash.slice(1));
const shot = initial.get('shot') === '1';
const requestedTick = initial.get('t');
let mapMode = initial.get('map') === '2d' ? '2d' : '3d';
let compare = initial.has('sources') || initial.get('view') === 'compare';
let selected = new Set((initial.get('sources') || '').split(',').filter(Boolean));
let sources = [], source, baseline, sceneId, panels = [];
let t = 0, playing = false, timer, eventTicks = [], request;
document.body.classList.toggle('shot', shot);

for (const [key, label] of [...layerDefs, ...spatialLayers]) {
  const wrapper = document.createElement('label');
  const input = document.createElement('input');
  input.type = 'checkbox';
  input.id = 'layer-' + key;
  input.checked = layers[key];
  input.addEventListener('change', () => { layers[key] = input.checked; draw(); });
  wrapper.hidden = key === 'shadow' || spatialLayers.some(([spatialKey]) => spatialKey === key);
  wrapper.append(input, label);
  $('layers').append(wrapper);
}

async function getJSON(path, signal) {
  const response = await fetch(path, { signal });
  if (!response.ok) {
    const payload = await response.json();
    throw new Error(payload.message || 'HTTP ' + response.status);
  }
  return response.json();
}

const sourceById = id => sources.find(s => s.id === id);
const activeSources = () => compare ? [...selected].map(sourceById).filter(Boolean) : [source].filter(Boolean);
const shadowActions = data => data.shadow_actions ?? (data.shadow_full_actions ? 'full' : null);
const shadowLabels = () => [...new Set(activeSources().map(data => SHADOW_LABELS[shadowActions(data)]).filter(Boolean))];
const sceneIds = collection => [...new Set(collection.flatMap(s => Object.keys(s.scenes)))];
const sceneTitle = id => source?.scenes[id]?.title || sources.find(s => s.scenes[id])?.scenes[id]?.title || id;
const shortName = data => ({
  design: '设计推演', main: '旧主线模拟', impl: '旧最新模拟', fab_main: '旧主线实机',
  fab_latest: 'D154 完成实机', 'route-reset': '主线模拟', d162: 'D162 拉直模拟',
})[data.id] || data.label;
const lastTick = sc => sc.frames.at(-1).t;
const maxTick = () => Math.max(0, ...panels.map(panel => lastTick(panel.scene)));
const frameIndex = (sc, tick) => Math.max(0, sc.frames.findLastIndex(f => f.t <= tick));
const routeOf = (frame, sc) => frame.route == null ? null : sc.routes[frame.route];
const navOf = (frame, sc) => frame.nav == null ? null : sc.navs[frame.nav];
const unrec = (data, field) => data.fabric && (data.missing_fields || []).includes(field);

function setStatus(message) {
  $('status').textContent = message;
  $('status').hidden = !message;
}

function updateURL() {
  if (!sceneId || !source || shot) return;
  const url = new URL(location.href);
  url.hash = '';
  url.searchParams.set('scene', sceneId);
  url.searchParams.set('src', source.id);
  url.searchParams.set('t', String(t));
  url.searchParams.delete('view');
  if (mapMode === '2d') url.searchParams.set('map', '2d');
  else url.searchParams.delete('map');
  if (compare) url.searchParams.set('sources', [...selected].join(','));
  else url.searchParams.delete('sources');
  history.replaceState(null, '', url);
}

function defaultComparison() {
  const ids = [baseline].filter(sourceById);
  if (!ids.includes(source.id)) ids.unshift(source.id);
  return new Set(ids.slice(0, 2));
}

async function loadCatalog(refresh = false) {
  $('refresh').disabled = true;
  setStatus('正在查找探索记录…');
  try {
    const data = await getJSON('/api/exploration/catalog' + (refresh ? '?refresh=1' : ''));
    sources = data.sources;
    baseline = data.baseline;
    const defaultSpatial = mapMode === '3d' && !compare && !initial.has('src')
      ? sources.find(data => data.spatial) : undefined;
    source = sourceById(source?.id || initial.get('src')) || sourceById([...selected][0])
      || defaultSpatial || sourceById(data.latest) || sourceById(baseline) || sources[0];
    selected = new Set([...selected].filter(sourceById));
    if (!source) {
      await load(undefined);
      setStatus('暂无探索回放来源');
      return;
    }
    if (!selected.size) selected = defaultComparison();
    const activeIds = sceneIds(activeSources());
    const defaultScene = activeIds.includes('dead_end') ? 'dead_end' : activeIds[0];
    const requested = sceneId || initial.get('scene') || defaultScene || 'dead_end';
    const allIds = sceneIds(sources);
    const id = allIds.includes(requested) ? requested : requested.replaceAll('-', '_');
    const tick = refresh ? t : requestedTick === 'last' ? 'last' : Number(requestedTick) || 0;
    await load(allIds.includes(id) ? id : activeIds[0], tick);
  } catch (error) {
    setStatus('读取目录失败：' + error.message);
    if (!panels.length) setPlaybackEnabled(false);
  } finally {
    $('refresh').disabled = false;
  }
}

const GROUPS = [
  ['标准迷宫', id => /^maze_\d+$/.test(id)], ['全坑迷宫', id => id.endsWith('_pits')],
  ['矮墙迷宫', id => id.endsWith('_low')], ['悬浮墙迷宫', id => id.endsWith('_floating')],
  ['其他场地', () => true],
];

function grouped(ids) {
  const remaining = new Set(ids);
  return GROUPS.map(([label, matches]) => {
    const group = [...remaining].filter(matches);
    group.forEach(id => remaining.delete(id));
    return [label, group];
  }).filter(([, group]) => group.length);
}

function renderSelectors() {
  document.body.classList.toggle('compare', compare);
  $('viewMode').setAttribute('aria-pressed', String(compare));
  $('viewMode').disabled = sources.length < 2;
  $('mapMode').value = mapMode;
  $('sourceLabel').hidden = compare;
  $('compareSources').hidden = !compare;
  $('source').replaceChildren(...sources.map(data => new Option(data.label, data.id)));
  $('source').value = source?.id || '';
  $('sourceChecks').replaceChildren(...sources.map(data => {
    const label = document.createElement('label');
    const input = document.createElement('input');
    input.type = 'checkbox';
    input.checked = selected.has(data.id);
    input.disabled = input.checked && selected.size === 1;
    input.value = data.id;
    input.addEventListener('change', () => {
      if (input.checked) selected.add(data.id);
      else selected.delete(data.id);
      load(sceneId, t);
    });
    label.append(input, data.label);
    return label;
  }));

  const scenes = sceneIds(activeSources());
  const selector = $('sceneSel');
  selector.replaceChildren();
  if (sceneId && !scenes.includes(sceneId)) selector.add(new Option(sceneTitle(sceneId) + ' · 未跑', sceneId));
  for (const [label, group] of grouped(scenes)) {
    const options = document.createElement('optgroup');
    options.label = label;
    options.append(...group.map(id => new Option(sceneTitle(id), id)));
    selector.append(options);
  }
  selector.value = sceneId || '';
  selector.disabled = !selector.options.length;
}

function renderOverview() {
  const subject = compare ? activeSources().find(data => data.id !== baseline) || activeSources()[0] : source;
  const comparisonBase = subject?.fabric ? sourceById('fab_main') : sourceById(baseline);
  const cohort = sources.filter(data => !data.fabric || ['fab_main', 'fab_latest'].includes(data.id));
  const columns = [...new Set([...cohort, ...activeSources()])];
  const showMinings = Object.values(subject?.scenes ?? {}).some(scene => scene.stats.minings != null);
  const headers = ['场景', ...columns.map(data => shortName(data) + ' · tick'),
    comparisonBase ? shortName(subject) + ' 比' + shortName(comparisonBase) + ' · tick' : '用时差 · tick',
    '路程 · 格', '检查点／提交', '观察点', '意外', '低速 tick',
    ...(showMinings ? ['挖掘方块'] : [])];
  $('overviewHead').replaceChildren(...headers.map((label, index) => {
    const th = document.createElement('th');
    th.scope = 'col';
    th.textContent = label;
    if (columns[index - 1]) th.title = columns[index - 1].label;
    return th;
  }));
  const overview = $('overview');
  overview.replaceChildren();
  for (const [label, group] of grouped(sceneIds(sources))) {
    const heading = overview.insertRow();
    heading.className = 'group';
    const cell = heading.insertCell();
    cell.colSpan = headers.length;
    cell.textContent = label;
    for (const id of group) {
      const row = overview.insertRow();
      row.dataset.id = id;
      row.classList.toggle('cur', id === sceneId);
      const cell = row.insertCell();
      const button = document.createElement('button');
      button.type = 'button';
      button.className = 'scene-link';
      button.textContent = sceneTitle(id);
      cell.append(button);
      row.addEventListener('click', () => load(id));
      for (const data of columns) {
        const stats = data.scenes[id]?.stats;
        row.insertCell().textContent = stats ? stats.arrived ? stats.ticks : `未到（${stats.ticks}）` : '—';
      }
      const stats = subject?.scenes[id]?.stats;
      const reference = comparisonBase?.scenes[id]?.stats;
      const delta = stats?.arrived && reference?.arrived ? stats.ticks - reference.ticks : null;
      const difference = row.insertCell();
      difference.textContent = delta == null ? '—' : delta > 0 ? '+' + delta : delta;
      difference.className = delta < 0 ? 'good' : delta > 0 ? 'bad' : '';
      for (const value of [stats?.distance == null ? null : distance(stats.distance), stats?.checkpoints, stats?.ops, stats?.accidents, stats?.slow]) {
        row.insertCell().textContent = value ?? '—';
      }
      if (showMinings) row.insertCell().textContent = stats?.minings == null ? '—' : `${stats.minings} 块`;
    }
  }
}

function renderParams() {
  const note = $('sourceNote');
  const chips = $('params');
  chips.replaceChildren();
  const data = compare ? null : source;
  const missing = data?.missing_fields || [];
  note.textContent = data?.fabric && missing.length ? '实机未记录：' + missing.join('、')
    : data?.id === 'design' ? '设计推演采用简化运动。' : '';
  note.hidden = !note.textContent;
  if (!data) return;
  const p = data.params || {};
  const tc = p.terrain_change_policy;
  const items = [
    ['检查点间距', p.checkpoint_spacing_blocks ?? p.spacing, ' 格'], ['提前量', p.checkpoint_lead_blocks ?? p.lead, ' 格'], ['换路门槛', p.margin, ' 格'],
    ['视野', p.vision, ' 格'], ['水平视角', p.fov_deg, '°'],
    ['探索 worker', p.search_worker_mode, ''],
  ];
  if (tc && (Object.hasOwn(tc, 'placement') || Object.hasOwn(tc, 'mining'))) {
    const { placement, mining } = tc;
    items.push(
      ['D156 预设', tc.preset, ''],
      ['放置', placement == null ? '关闭' : '开启', ''],
      ['挖掘', mining == null ? '关闭' : '开启', ''],
      ['未知绕路倍率', tc.unknown_detour_factor, '×'],
    );
    if (placement != null) {
      const budget = tc.empty_hotbar ? '0（空方块栏）' : placement.task_budget;
      items.push(
        ['放置预算', budget ?? '不限（按背包）', typeof budget === 'number' ? ' 块' : ''],
        ['放置绕路等价', placement.block_cost_equiv_blocks, ' 格/块'],
      );
    }
    if (mining != null) {
      items.push(
        ['挖掘预算', mining.task_budget ?? '不限', mining.task_budget == null ? '' : ' 块'],
        ['挖掘等价', mining.dig_equiv_blocks, ' 格/块'],
      );
    }
  } else if (tc) {
    items.push(
      ['D156 放置预算', tc.empty_hotbar ? '0（空方块栏）' : (tc.task_budget == null ? '不限（按背包）' : tc.task_budget), (tc.empty_hotbar || tc.task_budget == null) ? '' : ' 块'],
      ['绕路阈值', tc.block_cost_equiv_blocks, ' 格/块'],
    );
  }
  for (const [label, value, unit] of items) {
    if (value == null) continue;
    const span = document.createElement('span');
    span.className = 'chip';
    span.textContent = `${label} ${value}${unit}`;
    chips.append(span);
  }
}

const activeScene = () => panels[0]?.scene;
function renderStats() {
  const box = $('stats');
  box.replaceChildren();
  if (compare || !activeScene()) return;
  const s = activeScene().stats;
  const reference = sourceById(source.fabric ? 'fab_main' : baseline)?.scenes[sceneId]?.stats;
  const items = [
    ['用时', s.ticks + ' tick', reference ? `主线 ${reference.ticks} tick` : ''],
    ['路程', distance(s.distance) + ' 格', reference ? `主线 ${distance(reference.distance)} 格` : ''],
    ...(s.placements != null ? [['放置方块', s.placements + ' 块']] : []),
    ...(s.minings != null ? [['挖掘方块', s.minings + ' 块']] : []),
    [unrec(source, '检查点事件') ? '提交记录数' : '检查点／提交', metric(s.checkpoints)],
    ['观察点', metric(s.ops)], ['意外', metric(s.accidents)], ['结果', s.arrived ? '到达' : '未到达'],
  ];
  box.innerHTML = items.map(([key, value, ref]) => `<div class="stat"><div class="k">${key}</div><div class="v">${escape(value)}</div>${ref ? `<div class="ref">${escape(ref)}</div>` : ''}</div>`).join('');
}

function setPlaybackEnabled(enabled) {
  for (const id of ['slider', 'play', 'back1', 'fwd1', 'back10', 'fwd10', 'prevEv', 'nextEv', 'speed']) {
    $(id).disabled = !enabled;
  }
}

async function load(id, tick = 0) {
  stop(false);
  request?.abort();
  const { signal } = request = new AbortController();
  delete document.body.dataset.ready;
  sceneId = id;
  for (const panel of panels) {
    panel.cameraObserver?.disconnect();
    panel.renderer?.destroy();
  }
  panels = [];
  eventTicks = [];
  $('canvases').replaceChildren();
  $('state').replaceChildren();
  delete $('state').dataset.minHeight;
  $('state').style.minHeight = '';
  $('timeline').replaceChildren();
  renderPresentation();
  $('sceneEmpty').hidden = true;
  $('boardTitle').textContent = sceneTitle(id) || '选择场景';
  $('tickLabel').textContent = '';
  setPlaybackEnabled(false);
  renderSelectors();
  const shadowLayer = $('layer-shadow').parentElement;
  const shadowLabel = shadowLabels().join(' / ');
  shadowLayer.hidden = !shadowLabel;
  shadowLayer.lastChild.textContent = shadowLabel;
  legend();
  renderOverview();
  renderParams();
  renderStats();
  setStatus('正在载入场景…');
  const available = activeSources().filter(data => data.scenes[id]);
  const query = await Promise.allSettled(available.map(async data => {
    const url = '/api/exploration/scene?' + new URLSearchParams({ source: data.id, scene: id });
    const scene = await getJSON(url, signal);
    for (const f of scene.frames) {
      if (typeof f.cps === 'number') f.cps = scene.checkpoint_snapshots[f.cps];
    }
    if (!scene.frames.length) throw new Error('没有逐 tick 记录');
    return scene;
  }));
  if (signal.aborted) return;
  const errors = [];
  query.forEach((result, index) => {
    const data = available[index];
    if (result.status === 'fulfilled') panels.push(createPanel(data, result.value));
    else errors.push(shortName(data) + '：' + result.reason.message);
  });
  $('sceneEmpty').hidden = panels.length > 0;
  setStatus(errors.join('；'));
  const flatPanels = panels.filter(panel => !panel.renderer);
  if (flatPanels.length) {
    const bounds = mapBounds(panels.map(panel => panel.scene));
    for (const panel of flatPanels) panel.knownAt = knownCells(panel.scene, bounds);
  }
  eventTicks = [...new Set(panels.flatMap(({ scene, events }) =>
    scene.frames.filter((_, index) => events[index].length).map(f => f.t)))].sort((a, b) => a - b);
  t = tick === 'last' ? maxTick() : Math.max(0, Math.min(maxTick(), tick));
  $('slider').max = maxTick();
  setPlaybackEnabled(panels.length > 0);
  renderPresentation();
  renderStats();
  renderTimeline();
  draw();
  updateURL();
  document.body.dataset.ready = 'true';
}

function createPanel(data, scene) {
  const element = document.createElement('article');
  element.className = 'canvas-panel';
  element.dataset.source = data.id;
  const projected = scene.spatial?.projected === true;
  const spatial = mapMode === '3d' && Boolean(scene.spatial) && (projected || scene.frames.some(f => isXYZ(f.spatial?.p)));
  element.dataset.map = spatial ? '3d' : '2d';
  const title = document.createElement('div');
  title.className = 'panel-title';
  const heading = document.createElement('h3');
  heading.textContent = data.label;
  title.append(heading);
  if (spatial && projected) {
    const note = document.createElement('span');
    note.className = 'map-projection projection-note';
    note.textContent = '3D 地形 · 平面轨迹';
    note.title = '此档案提供 X/Z 与水平朝向，轨迹投影在地形的基准面。';
    title.append(note);
  } else if (mapMode === '3d' && !spatial) {
    const fallback = document.createElement('span');
    fallback.className = 'map-projection';
    fallback.textContent = '2D · 此来源仅有平面记录';
    title.append(fallback);
  }
  let endLabel;
  if (compare && spatial) {
    endLabel = document.createElement('span');
    endLabel.className = 'map-projection';
    endLabel.textContent = `已结束 @ ${lastTick(scene)} tick`;
    endLabel.hidden = true;
    title.append(endLabel);
  }
  const summary = document.createElement('p');
  summary.className = 'canvas-summary';
  const s = scene.stats, marks = trailMarks(scene);
  if (scene.missing_fields) data = { ...data, missing_fields: scene.missing_fields };
  let spatialHandoffs = 0;
  const events = scene.frames.map(f => {
    if (!spatial || projected || !isXYZ(f.spatial?.handoff)) return f.ev;
    spatialHandoffs++;
    if (f.ev.some(event => event.kind === 'handover')) return f.ev;
    return [...f.ev, { kind: 'handover', text: '路线输入交接' }];
  });
  const legacyHandoffs = unrec(data, '检查点事件') ? '未记录' : marks.handoverCount;
  const handoffs = spatial && !projected ? spatialHandoffs || marks.handoverCount || legacyHandoffs : legacyHandoffs;
  summary.textContent = [
    s.arrived ? '到达' : '未到达', `${s.ticks} tick`, `${distance(s.distance)} 格`,
    ...(s.placements != null ? [`放置 ${s.placements} 块`] : []),
    ...(s.minings != null ? [`挖掘方块 ${s.minings} 块`] : []),
    `检查点／提交 ${metric(s.checkpoints)}`, `观察点 ${metric(s.ops)}`,
    `交接 ${handoffs}`, `停顿 ${marks.pauses.length}`,
  ].join(' · ');
  const canvas = document.createElement('canvas');
  canvas.setAttribute('aria-label', data.label + ' · ' + scene.title + (spatial ? '三维地图' : '地图'));
  canvas.classList.toggle('spatial-map', spatial);
  if (!$('map')) canvas.id = 'map';
  const state = compare ? document.createElement('div') : $('state');
  element.append(title, summary, canvas);
  if (compare && !shot) {
    state.className = 'compare-state';
    element.append(state);
  }
  $('canvases').append(element);
  const renderer = spatial ? createReplay3D(canvas, scene) : null;
  const cameraObserver = renderer && !shot ? addCameraControls(canvas, renderer) : null;
  const heights = spatial && !projected && !compare ? heightSeries(scene) : null;
  return { data, scene, canvas, state, renderer, cameraObserver, endLabel, events, heights, projected };
}

function isXYZ(point) {
  return Array.isArray(point) && point.length === 3 && point.every(Number.isFinite);
}

function addCameraControls(canvas, renderer) {
  const toolbar = document.createElement('div');
  toolbar.className = 'camera-toolbar';
  const modes = document.createElement('div');
  modes.className = 'camera-modes';
  modes.setAttribute('role', 'group');
  modes.setAttribute('aria-label', '相机视角');
  const button = (label, action) => {
    const control = document.createElement('button');
    control.className = 'btn';
    control.type = 'button';
    control.textContent = label;
    control.addEventListener('click', action);
    return control;
  };
  const modeButtons = new Map([['orbit', '环绕'], ['top', '俯视'], ['follow', '跟随']].map(([mode, label]) => {
    const control = button(label, () => renderer.setMode(mode));
    modes.append(control);
    return [mode, control];
  }));
  const projection = document.createElement('span');
  projection.className = 'map-projection';
  const sync = () => {
    projection.textContent = canvas.dataset.projection === 'perspective' ? '透视' : '正交';
    const mode = canvas.dataset.cameraMode || 'orbit';
    for (const [name, control] of modeButtons) control.setAttribute('aria-pressed', String(name === mode));
  };
  const observer = new MutationObserver(sync);
  observer.observe(canvas, { attributes: true, attributeFilter: ['data-projection', 'data-camera-mode'] });
  const [minY, maxY] = renderer.getYBounds();
  let sliceControl = null;
  if (maxY > minY) {
    sliceControl = document.createElement('label');
    sliceControl.className = 'slice-control';
    const text = document.createElement('span');
    const value = document.createElement('strong');
    value.textContent = String(maxY);
    text.append('高度 Y ≤ ', value);
    const slider = document.createElement('input');
    slider.type = 'range';
    slider.min = String(minY);
    slider.max = String(maxY);
    slider.step = '1';
    slider.value = String(maxY);
    slider.setAttribute('aria-label', '最大显示高度');
    const resetSlice = button('全高', () => {
      slider.value = String(maxY);
      applySlice(maxY);
    });
    resetSlice.classList.add('slice-reset');
    resetSlice.hidden = true;
    const applySlice = nextY => {
      renderer.setSliceY(nextY);
      const current = renderer.getSliceY();
      value.textContent = String(current);
      const sliced = current < maxY;
      sliceControl.classList.toggle('sliced', sliced);
      resetSlice.hidden = !sliced;
    };
    slider.addEventListener('input', () => applySlice(Number(slider.value)));
    sliceControl.append(text, slider, resetSlice);
  }
  toolbar.append(modes, button('定位身体', () => renderer.focus()), button('重置相机', () => renderer.reset()),
    ...(sliceControl ? [sliceControl] : []), projection);
  canvas.before(toolbar);
  sync();
  return observer;
}

function renderPresentation() {
  const spatial = panels.some(panel => panel.renderer);
  const observedSpatial = panels.some(panel => panel.renderer && !panel.projected);
  const flat = panels.some(panel => !panel.renderer);
  document.body.classList.toggle('spatial-only', spatial && !flat);
  $('spatialLegend').hidden = !spatial;
  $('legacyLegend').open = !spatial || flat;
  for (const [key] of spatialLayers) {
    $('layer-' + key).parentElement.hidden = !(key === 'seen' || key === 'air' ? observedSpatial : spatial);
  }
  $('layer-vision').parentElement.hidden = spatial && !observedSpatial;
  for (const item of $('spatialLegend').querySelectorAll('[data-observed-only]')) item.hidden = !observedSpatial;
  const heights = panels[0]?.heights;
  $('heightTrack').hidden = !heights;
  if (heights) {
    if (!heightChart.isConnected) $('heightTrack').append(heightChart);
    const low = heights.minimum.toFixed(2), high = heights.maximum.toFixed(2);
    $('heightRange').textContent = low === high ? `${low} Y` : `${low}–${high} Y`;
  } else heightChart.remove();
}

// Use only the displayed prefix, so scrubbing never exposes future events or stops.
function trailMarks(sc, index = sc.frames.length - 1) {
  const handovers = [], pauses = [];
  let handoverCount = 0, zeroRun = 0;
  for (let i = 0; i <= index; i++) {
    const f = sc.frames[i];
    zeroRun = f.v === 0 ? zeroRun + 1 : 0;
    if (zeroRun === 2) pauses.push(sc.frames[i - 1].b);
    const count = f.ev.filter(e => e.kind === 'handover').length;
    if (!count) continue;
    handoverCount += count;
    const nearby = handovers.find(m => Math.hypot(m.b[0] - f.b[0], m.b[1] - f.b[1]) <= .3);
    if (nearby) nearby.count += count;
    else handovers.push({ b: f.b, yaw: f.move_yaw ?? f.yaw, count });
  }
  return { handovers, pauses, handoverCount };
}

function knownCells(sc, bounds) {
  const known = new Map();
  for (const f of sc.frames) for (const [x, z, ...column] of f.new) {
    const key = x + ',' + z;
    if (!known.has(key)) known.set(key, []);
    known.get(key).push([f.t, ...column]);
  }
  return {
    bounds, known,
    truth: new Map(sc.walls.map(([x, z, kind]) => [x + ',' + z, kind])),
  };
}

function columnAt(history, tick) {
  if (!history) return null;
  let lo = 0, hi = history.length;
  while (lo < hi) {
    const mid = (lo + hi) >>> 1;
    if (history[mid][0] <= tick) lo = mid + 1;
    else hi = mid;
  }
  return lo ? history[lo - 1] : null;
}

// Frame the walls, start, goal and trajectories of the displayed sources in the same coordinates.
function mapBounds(scenes) {
  let x0 = Infinity, z0 = Infinity, x1 = -Infinity, z1 = -Infinity;
  const add = (x, z) => {
    x0 = Math.min(x0, x);
    z0 = Math.min(z0, z);
    x1 = Math.max(x1, x);
    z1 = Math.max(z1, z);
  };
  for (const sc of scenes) {
    if (!sc.bounds) {
      add(0, 0);
      add(...sc.size);
    }
    for (const [x, z, kind] of sc.walls) {
      if (kind === 4) continue;
      add(x, z);
      add(x + 1, z + 1);
    }
    add(sc.start[0], sc.start.at(-1));
    add(sc.goal[0], sc.goal.at(-1));
    for (const f of sc.frames) add(...f.b);
    for (const route of sc.routes) {
      for (const point of route.shadow?.route || []) add(...point);
    }
  }
  return [Math.floor(x0) - 2, Math.floor(z0) - 2, Math.ceil(x1) + 2, Math.ceil(z1) + 2];
}

function partialMarks(ctx, x, z, size, states) {
  ctx.save(); ctx.strokeStyle = css('--cell-partial-mark'); ctx.fillStyle = css('--cell-partial-mark');
  ctx.lineWidth = Math.max(1, size * .055);
  const q = size * .15;
  states.forEach((state, i) => {
    const cx = x + size * (.22 + i * .28), cz = z + size * .5;
    if (state === 2) ctx.fillRect(cx - q / 2, cz - q / 2, q, q);
    else if (state === 1) { ctx.beginPath(); ctx.moveTo(cx - q / 2, cz); ctx.lineTo(cx + q / 2, cz); ctx.stroke(); }
    else ctx.strokeRect(cx - q / 2, cz - q / 2, q, q);
  });
  ctx.restore();
}

function evRow(event, tick, spatial) {
  const [label, themeColor] = KIND[event.kind] || [event.kind, '--muted'];
  const color = spatial && event.kind === 'handover' ? '--spatial-handover' : themeColor;
  return `<span class="t">${tick}</span><span><span class="tag" style="background:var(${color})" title="${escape(label)}"></span>${escape(event.text)}</span>`;
}

function renderTimeline() {
  if (compare || shot || !activeScene()) return;
  const ul = $('timeline');
  const { scene, events, renderer } = panels[0];
  scene.frames.forEach((frame, index) => {
    for (const event of events[index]) {
      const li = document.createElement('li');
      li.dataset.t = frame.t;
      const button = document.createElement('button');
      button.type = 'button';
      button.innerHTML = evRow(event, frame.t, Boolean(renderer));
      button.addEventListener('click', () => go(frame.t));
      li.append(button);
      ul.append(li);
    }
  });
}

function renderState(container, { data, scene, events, renderer, projected }, index) {
  const f = scene.frames[index];
  const route = routeOf(f, scene);
  const handed = f.cps.find(c => c.id === f.handed);
  const destination = f.op ? `观察点 ${f.op.id}${f.op.at_end ? '（已知尽头）' : ''}` : '目标点';
  const target = handed ? handed.final ? '终点' : handed.op ? '观察点' : `检查点 ${handed.id}`
    : f.tp ? `临时点（${f.tp[0].toFixed(1)}, ${f.tp[1].toFixed(1)}）` : '无';
  const rows = [
    ['tick', f.t], ['身体 X / Z', f.b.map(value => value.toFixed(2)).join(' / ')],
    ['速度', f.v.toFixed(1) + ' 格/秒'], ['目的地', destination], ['导航目标', target],
    ['建议路线', route ? [MODE[route.mode] || route.mode, route.cost == null ? '' : `代价 ${Number.isFinite(route.cost) ? route.cost.toFixed(2) : route.cost} 格`].filter(Boolean).join(' · ')
      : unrec(data, '建议路线') ? '实机未记录' : '无'],
  ];
  if (renderer && !projected) {
    const { p, speed, ground, keys } = f.spatial || {};
    rows.splice(2, 0, ['脚高 Y', isXYZ(p) ? p[1].toFixed(3) : '—'],
      ['实机水平速度', Number.isFinite(speed) ? `${speed.toFixed(2)} 格/秒` : '—'],
      ['接地', typeof ground === 'boolean' ? ground ? '是' : '否' : '—'],
      ['实际输入', Array.isArray(keys) ? keys.join(' / ') || '中立' : '—']);
  }
  if (shadowActions(data)) {
    const shadow = route?.shadow;
    if (shadow) {
      const { route_cost_ticks: selected, walk_route_cost_ticks: walk } = shadow;
      const hasActual = Object.hasOwn(shadow, 'actual_route_cost_ticks');
      const cost = hasActual ? shadow.actual_route_cost_ticks : selected;
      const ticks = value => Number.isFinite(value) ? `${value} tick` : '未记录';
      const actions = [...new Set(shadow.legs.map(({ kind }) => actionName(kind)))].join('、');
      const costlier = Number.isFinite(cost) && Number.isFinite(walk) && cost > walk;
      rows.push(['影子路线',
        [`${hasActual ? '实际' : '全部动作'} ${ticks(cost)}`, `只走路 ${ticks(walk)}`,
          actions, shadow.route.length ? '' : '无路线', costlier ? '更贵' : ''].filter(Boolean).join(' · '),
        costlier,
      ]);
    } else rows.push(['影子路线', '暂无搜索结果']);
  }
  const details = f.state || {};
  const fields = {
    exploration: '探索状态', navigation: '导航状态', reason: '原因', search: '搜索',
    search_pending: '搜索待决', planning: '规划', action: '动作', collision: '碰撞', released: '释放输入',
  };
  for (const [key, label] of Object.entries(fields)) {
    const value = details[key];
    if (value != null && value !== '') rows.push([label, typeof value === 'boolean' ? value ? '是' : '否' : value]);
  }
  const checkpoints = f.cps.filter(c => !['passed', 'superseded', 'seen'].includes(c.s));
  const readout = rows.map(([label, value, costlier]) => {
    const attrs = costlier ? ' class="shadow-costlier"' : '';
    return `<dt${attrs}>${label}</dt><dd${attrs}>${escape(typeof value === 'object' ? JSON.stringify(value) : value)}</dd>`;
  });
  container.innerHTML =
    '<dl>' + readout.join('') + '</dl>' +
    '<div class="cps">' + checkpoints.map(c => `<span class="cpchip ${Object.hasOwn(STATE, c.s) ? c.s : ''}">${escape(c.final ? '终点' : c.op ? '观察点' : c.id)} · ${escape(STATE[c.s] || c.s)}</span>`).join('') + '</div>' +
    '<ul class="events"' + (compare ? '' : ' id="nowEvents"') + '>' + (events[index].length ? events[index].map(event => `<li>${evRow(event, f.t, Boolean(renderer))}</li>`).join('')
      : `<li class="empty"><span></span><span>${unrec(data, '检查点事件') ? '实机未记录检查点事件' : '本 tick 无事件'}</span></li>`) + '</ul>';
  if (!compare) {
    const minHeight = Number(container.dataset.minHeight || 0);
    const height = Math.ceil(container.getBoundingClientRect().height);
    if (height > minHeight) {
      container.dataset.minHeight = String(height);
      container.style.minHeight = height + 'px';
    }
  }
}

const CHART_INSET = 6;

function heightSeries(scene) {
  let minimum = Infinity, maximum = -Infinity;
  const points = scene.frames.map(frame => {
    const value = frame.spatial?.p?.[1];
    if (!Number.isFinite(value)) return null;
    minimum = Math.min(minimum, value);
    maximum = Math.max(maximum, value);
    return [frame.t, value];
  });
  return minimum === Infinity ? null : { points, minimum, maximum };
}

function drawHeightChart() {
  const panel = panels[0];
  if (!panel?.heights || shot) return;
  const canvas = heightChart;
  const width = canvas.clientWidth, height = canvas.clientHeight;
  if (width <= 2 * CHART_INSET || !height) return;
  const dpr = devicePixelRatio || 1;
  const pixelWidth = Math.round(width * dpr), pixelHeight = Math.round(height * dpr);
  if (canvas.width !== pixelWidth || canvas.height !== pixelHeight) {
    canvas.width = pixelWidth;
    canvas.height = pixelHeight;
  }
  const ctx = canvas.getContext('2d');
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, width, height);
  const { points, minimum, maximum } = panel.heights;
  const span = Math.max(.125, maximum - minimum);
  const average = (minimum + maximum) / 2;
  const tickSpan = Math.max(1, lastTick(panel.scene));
  const x = tick => CHART_INSET + tick / tickSpan * (width - 2 * CHART_INSET);
  const y = level => height / 2 - (level - average) / span * (height - 2 * CHART_INSET);
  const rule = (x1, y1, x2, y2, ink) => {
    ctx.strokeStyle = ink;
    ctx.beginPath();
    ctx.moveTo(x1, y1);
    ctx.lineTo(x2, y2);
    ctx.stroke();
  };
  ctx.lineWidth = 1;
  for (const level of new Set([minimum, maximum])) rule(CHART_INSET, y(level), width - CHART_INSET, y(level), css('--rule'));
  panel.events.forEach((events, index) => {
    if (!events.length) return;
    const at = x(panel.scene.frames[index].t);
    const placed = events.some(event => event.kind === 'place'), mined = events.some(event => event.kind === 'mine');
    ctx.lineWidth = placed || mined ? 1.8 : 1;
    if (placed) rule(at - (mined ? 1 : 0), 0, at - (mined ? 1 : 0), height, css('--place'));
    if (mined) rule(at + (placed ? 1 : 0), 0, at + (placed ? 1 : 0), height, css('--mine'));
    if (!placed && !mined) {
      rule(at, 0, at, height, css(events.some(event => event.kind === 'handover') ? '--spatial-handover' : '--rule'));
    }
    ctx.lineWidth = 1;
  });
  const point = (tick, level, radius) => {
    ctx.beginPath();
    ctx.arc(x(tick), y(level), radius, 0, 2 * Math.PI);
    ctx.fill();
  };
  ctx.strokeStyle = ctx.fillStyle = css('--route');
  ctx.lineWidth = 1.5;
  ctx.beginPath();
  let previous;
  for (const sample of points) {
    if (sample) {
      const [tick, level] = sample;
      if (previous?.[0] === tick - 1) ctx.lineTo(x(tick), y(level));
      else ctx.moveTo(x(tick), y(level));
    }
    previous = sample;
  }
  ctx.stroke();
  points.forEach((sample, index) => {
    if (sample && points[index - 1]?.[0] !== sample[0] - 1 && points[index + 1]?.[0] !== sample[0] + 1) point(...sample, 1.5);
  });
  ctx.lineWidth = 1;
  rule(x(t), 0, x(t), height, css('--body'));
  const selected = points[frameIndex(panel.scene, t)];
  if (selected?.[0] === t) {
    ctx.fillStyle = css('--body');
    point(...selected, 2.7);
  }
}

function seekHeightChart(event) {
  const { left, width } = event.currentTarget.getBoundingClientRect();
  if (width <= 2 * CHART_INSET) return;
  const fraction = (event.clientX - left - CHART_INSET) / (width - 2 * CHART_INSET);
  go(Math.round(fraction * maxTick()));
}


// Each source uses the same world bounds in a comparison.
function drawMap(canvas, scene, t, { bounds, known, truth }) {
  const ctx = canvas.getContext('2d');
  const [x0, z0, x1, z1] = bounds;
  const width = x1 - x0, height = z1 - z0;
  const box = Math.min(canvas.parentElement.clientWidth || 800, Math.max(200, innerHeight * .73) * width / height);
  const dpr = devicePixelRatio || 1;
  const w = Math.max(1, Math.round(box * dpr)), h = Math.max(1, Math.round(box * dpr * height / width));
  canvas.style.width = 'min(100%, ' + box + 'px)';
  if (canvas.width !== w || canvas.height !== h) {
    canvas.width = w;
    canvas.height = h;
  }
  const S = w / width;
  const X = x => (x - x0) * S, Z = z => (z - z0) * S;

  function line(points, color, width, dash = []) {
    if (!points || points.length < 2) return;
    ctx.save(); ctx.strokeStyle = color; ctx.lineWidth = width; ctx.lineJoin = 'round'; ctx.lineCap = 'round';
    ctx.setLineDash(dash); ctx.beginPath(); ctx.moveTo(X(points[0][0]), Z(points[0][1]));
    for (let i = 1; i < points.length; i++) ctx.lineTo(X(points[i][0]), Z(points[i][1]));
    ctx.stroke(); ctx.restore();
  }

  const index = frameIndex(scene, t);
  const f = scene.frames[index];
  ctx.fillStyle = css('--cell-unknown'); ctx.fillRect(0, 0, w, h);
  const fillFor = k => ({ 2: '--cell-solid', 3: '--cell-low', 4: '--cell-pit', 5: '--cell-float' })[k] || '--cell-free';
  ctx.save(); ctx.strokeStyle = css('--cell-hatch'); ctx.lineWidth = Math.max(1, S * .06);
  for (let d = -height; d < width + height; d += 2) {
    ctx.beginPath(); ctx.moveTo(X(x0 + d), Z(z0)); ctx.lineTo(X(x0 + d + height), Z(z1)); ctx.stroke();
  }
  ctx.restore();

  for (let x = x0; x < x1; x++) for (let z = z0; z < z1; z++) {
    const key = x + ',' + z;
    const k = layers.known ? columnAt(known.get(key), f.t) : null;
    const states = k?.length === 5 ? k.slice(2) : null;
    const partial = states && k[1] === 0 && states.some(v => v !== 0);
    if (partial) {
      ctx.fillStyle = css('--cell-partial'); ctx.fillRect(X(x), Z(z), S + .5, S + .5);
      partialMarks(ctx, X(x), Z(z), S, states);
    } else if (k && (!states || k[1] !== 0)) {
      ctx.fillStyle = css(fillFor(k[1])); ctx.fillRect(X(x), Z(z), S + .5, S + .5);
      if (k[1] === 5) {
        ctx.strokeStyle = css('--cell-free'); ctx.lineWidth = Math.max(1, S * .08);
        ctx.beginPath(); ctx.moveTo(X(x), Z(z + .5)); ctx.lineTo(X(x + 1), Z(z + .5)); ctx.stroke();
      }
    }
    const actual = layers.truth ? truth.get(key) : null;
    if (actual && (!k || partial || k[1] === 0)) {
      ctx.strokeStyle = actual === 4 ? css('--cell-pit') : css('--true-wall'); ctx.lineWidth = Math.max(1, S * .08);
      if (actual === 4) { ctx.beginPath(); ctx.arc(X(x + .5), Z(z + .5), S * .3, 0, 7); ctx.stroke(); }
      else ctx.strokeRect(X(x) + S * .15, Z(z) + S * .15, S * .7, S * .7);
    }
  }

  if (layers.vision) {
    ctx.save(); ctx.fillStyle = css('--vision'); ctx.strokeStyle = css('--vision-edge'); ctx.lineWidth = 1;
    ctx.beginPath(); ctx.moveTo(X(f.b[0]), Z(f.b[1]));
    ctx.arc(X(f.b[0]), Z(f.b[1]), 16 * S, f.yaw - Math.PI / 3, f.yaw + Math.PI / 3);
    ctx.closePath(); ctx.fill(); ctx.stroke(); ctx.restore();
  }
  const r = routeOf(f, scene);
  if (layers.route && r) {
    line(r.opt, css('--route-opt'), Math.max(1.5, S * .12), [S * .35, S * .3]);
    line(r.known, css('--route'), Math.max(2, S * .18));
  }
  if (layers.straightened) for (const segment of r?.straightened || []) {
    line(segment, css('--straightened'), Math.max(2.8, S * .23), [S * .5, S * .18]);
  }
  if (layers.advice) line(f.advice, css('--advice'), Math.max(2, S * .16), [S * .22, S * .17]);
  if (layers.nav) line(navOf(f, scene), css('--nav'), Math.max(1.5, S * .09));
  const shadow = r?.shadow;
  if (layers.shadow && shadow) {
    const color = css('--shadow'), edge = Math.max(2 * dpr, S * .18), dash = [S * .45, S * .31];
    line(shadow.route, css('--panel'), edge + 2 * dpr, dash);
    line(shadow.route, color, edge, dash);
    for (const { start, end } of shadow.legs) {
      line([start, end], css('--panel'), edge + 5 * dpr);
      line([start, end], color, edge + 3 * dpr);
    }
  }
  for (const checkpoint of f.cps) {
    if (layers.gates && checkpoint.g && !checkpoint.op && !checkpoint.final && checkpoint.s !== 'superseded') {
      const [a, b, c, d] = checkpoint.g;
      line([[a, b], [c, d]], css('--cp'), Math.max(2, S * .14));
    }
    drawCp(checkpoint);
  }
  // observation point
  if (f.op) {
    ctx.save(); ctx.strokeStyle = css('--op'); ctx.lineWidth = Math.max(1.5, S * .1);
    for (const [x, z] of f.op.targets || []) ctx.strokeRect(X(x) + 1, Z(z) + 1, S - 2, S - 2);
    ctx.setLineDash([S * .15, S * .2]);
    for (const [x, z] of f.op.targets || []) { ctx.beginPath(); ctx.moveTo(X(f.op.x), Z(f.op.z)); ctx.lineTo(X(x + .5), Z(z + .5)); ctx.stroke(); }
    ctx.restore();
    diamond(f.op.x, f.op.z, S * .45, css('--op'), true);
  }
  // the navigation target the explorer submitted (mainline temporary point)
  if (f.tp) { ctx.save(); ctx.strokeStyle = css('--nav'); ctx.lineWidth = Math.max(1.5, S * .1); const q = S * .32;
    ctx.strokeRect(X(f.tp[0]) - q, Z(f.tp[1]) - q, 2 * q, 2 * q); ctx.restore(); }
  // look target
  if (f.look) { ctx.save(); ctx.strokeStyle = css('--op'); ctx.lineWidth = Math.max(1, S * .07); const lx = X(f.look[0]), lz = Z(f.look[1]), q = S * .25;
    ctx.beginPath(); ctx.moveTo(lx - q, lz); ctx.lineTo(lx + q, lz); ctx.moveTo(lx, lz - q); ctx.lineTo(lx, lz + q); ctx.stroke(); ctx.restore(); }
  // Historical motion remains visible over route and checkpoint overlays.
  const marks = trailMarks(scene, index);
  if (layers.trail) {
    const width = Math.max(1.5, S * .1);
    if (layers.speed) {
      for (let i = 1; i <= index; i++) {
        line([scene.frames[i - 1].b, scene.frames[i].b], speedColor(scene.frames[i].v), width);
      }

    } else line(scene.frames.slice(0, index + 1).map(fr => fr.b), css('--body'), width, [S * .25, S * .25]);
  }
  if (layers.handover) {
    for (const m of marks.handovers) {
      const x = X(m.b[0]), z = Z(m.b[1]), q = Math.max(4, S * .34);
      const dx = Math.cos(m.yaw), dz = Math.sin(m.yaw);
      ctx.save(); ctx.fillStyle = css('--handover'); ctx.strokeStyle = css('--panel'); ctx.lineWidth = Math.max(1, S * .06);
      ctx.beginPath(); ctx.moveTo(x + dx * q, z + dz * q);
      ctx.lineTo(x - dx * q * .65 - dz * q * .7, z - dz * q * .65 + dx * q * .7);
      ctx.lineTo(x - dx * q * .65 + dz * q * .7, z - dz * q * .65 - dx * q * .7);
      ctx.closePath(); ctx.fill(); ctx.stroke();
      ctx.font = `${Math.max(10, Math.min(15, S * .65))}px sans-serif`;
      ctx.textAlign = 'left'; ctx.textBaseline = 'bottom'; ctx.lineWidth = 3;
      ctx.strokeText('×' + m.count, x + q + 2, z - q * .4);
      ctx.fillStyle = css('--ink'); ctx.fillText('×' + m.count, x + q + 2, z - q * .4);
      ctx.restore();
    }
  }
  if (layers.trail && layers.speed) {
    for (const b of marks.pauses) {
      ctx.save(); ctx.fillStyle = css('--ink'); ctx.strokeStyle = css('--panel'); ctx.lineWidth = Math.max(1, S * .06);
      ctx.beginPath(); ctx.arc(X(b[0]), Z(b[1]), Math.max(2.5, S * .13), 0, Math.PI * 2);
      ctx.fill(); ctx.stroke(); ctx.restore();
    }
  }
  // goal and start
  const [startX] = scene.start;
  ctx.save(); ctx.strokeStyle = css('--body'); ctx.lineWidth = Math.max(1.5, S * .1);
  ctx.beginPath(); ctx.arc(X(startX), Z(scene.start.at(-1)), S * .23, 0, 7); ctx.stroke(); ctx.restore();
  star(scene.goal[0], scene.goal.at(-1), S * .55, css('--goal'));
  // body
  ctx.save(); ctx.fillStyle = css('--body'); ctx.beginPath(); ctx.arc(X(f.b[0]), Z(f.b[1]), S * .3, 0, Math.PI * 2); ctx.fill();
  ctx.strokeStyle = css('--body'); ctx.lineWidth = Math.max(1.5, S * .1); ctx.beginPath(); ctx.moveTo(X(f.b[0]), Z(f.b[1]));
  ctx.lineTo(X(f.b[0] + Math.cos(f.yaw) * .9), Z(f.b[1] + Math.sin(f.yaw) * .9)); ctx.stroke(); ctx.restore();

  if (layers.shadow && shadow?.legs.length) {
    ctx.save();
    ctx.font = `700 ${12 * dpr}px sans-serif`;
    ctx.textAlign = 'center'; ctx.textBaseline = 'bottom'; ctx.lineJoin = 'round';
    ctx.lineWidth = 3 * dpr; ctx.strokeStyle = css('--panel'); ctx.fillStyle = css('--shadow');
    for (const { kind, start, end } of shadow.legs) {
      const x = X((start[0] + end[0]) / 2), z = Z((start[1] + end[1]) / 2) - 4 * dpr;
      ctx.strokeText(actionName(kind), x, z); ctx.fillText(actionName(kind), x, z);
    }
    ctx.restore();
  }

  function drawCp(c) {
    const x = X(c.x), z = Z(c.z), rr = S * .32;
    ctx.save(); ctx.lineWidth = Math.max(1.5, S * .1);
    if (c.final) { ctx.restore(); return; }
    if (c.op) { if (c.s === 'seen') diamond(c.x, c.z, S * .3, css('--op'), false); ctx.restore(); return; }
    if (c.s === 'superseded') { ctx.strokeStyle = css('--muted'); ctx.beginPath(); ctx.moveTo(x - rr, z - rr); ctx.lineTo(x + rr, z + rr); ctx.moveTo(x + rr, z - rr); ctx.lineTo(x - rr, z + rr); ctx.stroke(); }
    else {
      ctx.beginPath(); ctx.arc(x, z, rr, 0, Math.PI * 2);
      if (c.s === 'handed') { ctx.fillStyle = css('--cp'); ctx.fill(); }
      else if (c.s === 'passed') { ctx.fillStyle = css('--cp-soft'); ctx.fill(); ctx.strokeStyle = css('--cp'); ctx.stroke(); }
      else if (c.s === 'pending') { ctx.strokeStyle = css('--cp'); ctx.stroke(); }
      else { ctx.setLineDash([S * .12, S * .12]); ctx.strokeStyle = css('--muted'); ctx.stroke(); }
    }
    ctx.restore();
  }
  function diamond(cx, cz, rr, color, fill) {
    const x = X(cx), z = Z(cz); ctx.save(); ctx.beginPath(); ctx.moveTo(x, z - rr); ctx.lineTo(x + rr, z); ctx.lineTo(x, z + rr); ctx.lineTo(x - rr, z); ctx.closePath();
    if (fill) { ctx.fillStyle = color; ctx.fill(); } else { ctx.strokeStyle = color; ctx.lineWidth = Math.max(1.5, S * .1); ctx.stroke(); } ctx.restore();
  }
  function star(cx, cz, rr, color) {
    const x = X(cx), z = Z(cz); ctx.save(); ctx.fillStyle = color; ctx.beginPath();
    for (let i = 0; i < 10; i++) { const a = -Math.PI / 2 + i * Math.PI / 5, q = i % 2 ? rr * .45 : rr; ctx.lineTo(x + Math.cos(a) * q, z + Math.sin(a) * q); }
    ctx.closePath(); ctx.fill(); ctx.restore();
  }
}

function drawFlatPanel(panel) {
  drawMap(panel.canvas, panel.scene, t, panel.knownAt);
  if (compare && t >= lastTick(panel.scene)) {
    const ctx = panel.canvas.getContext('2d'), dpr = devicePixelRatio || 1;
    ctx.save(); ctx.scale(dpr, dpr); ctx.font = '13px sans-serif';
    const label = `已结束 @ ${lastTick(panel.scene)} tick`, width = ctx.measureText(label).width + 18;
    ctx.fillStyle = css('--panel'); ctx.fillRect(8, 8, width, 27);
    ctx.fillStyle = css('--ink'); ctx.fillText(label, 17, 26); ctx.restore();
  }
}

function draw() {
  for (const panel of panels) {
    const index = frameIndex(panel.scene, t);
    if (panel.renderer) panel.renderer.draw(index, layers);
    else drawFlatPanel(panel);
    if (panel.endLabel) panel.endLabel.hidden = t < lastTick(panel.scene);
    if (!shot) renderState(panel.state, panel, index);
  }
  drawHeightChart();
  $('slider').value = t;
  $('tickLabel').textContent = panels.length ? `tick ${t} / ${maxTick()}` : '';
  if (compare) return;
  const timeline = $('timeline');
  let activeItem = null;
  for (const li of timeline.children) {
    const isNow = Number(li.dataset.t) === t;
    li.classList.toggle('now', isNow);
    if (isNow && !activeItem) activeItem = li;
  }
  if (playing && activeItem && !timeline.matches(':hover')) {
    // Only adjust #timeline's own scrollTop; never scroll the outer page.
    const itemTop = activeItem.offsetTop - timeline.offsetTop;
    const itemBottom = itemTop + activeItem.offsetHeight;
    if (itemTop < timeline.scrollTop) timeline.scrollTop = itemTop;
    else if (itemBottom > timeline.scrollTop + timeline.clientHeight) {
      timeline.scrollTop = itemBottom - timeline.clientHeight;
    }
  }
}
function legend() {
  const shadows = shadowLabels();
  const spatialShadows = $('spatialShadowLegend');
  spatialShadows.hidden = !shadows.length;
  spatialShadows.innerHTML = shadows.map(label => `<span><i class="spatial-shadow-key"></i>${escape(label)}</span>`).join('');
  $('motionLegend').innerHTML = SPEED_BANDS.map(([, color, label]) => `<span><i style="--swatch:var(${color})"></i>${label}</span>`).join('') +
    '<span><i class="pause-key"></i>停顿：连续零速 ≥2 帧</span>' +
    '<span><i class="handover-key"></i>交接：朝前进方向，×次数（0.3 格内合并）</span>' +
    '<span><i style="--swatch:var(--route)"></i>建议路线</span>' +
    '<span><i style="--swatch:var(--straightened)"></i>D162 拉直段</span>' +
    '<span><i style="--swatch:var(--advice)"></i>交给导航的建议段</span>' +
    '<span><i style="--swatch:var(--nav)"></i>导航路线</span>' +
    shadows.map(label => `<span><i style="--swatch:var(--shadow)"></i>${label}</span>`).join('');
  const items = [
    ['已知空地', c => { c.fillStyle = css('--cell-free'); c.fillRect(2, 2, 18, 12); }],
    ['已知墙（3 格高，挡视线）', c => { c.fillStyle = css('--cell-solid'); c.fillRect(2, 2, 18, 12); }],
    ['已知一格矮墙（视线能越过）', c => { c.fillStyle = css('--cell-low'); c.fillRect(2, 2, 18, 12); }],
    ['已知悬浮墙（墙下能看过去）', c => { c.fillStyle = css('--cell-float'); c.fillRect(2, 2, 18, 12); c.strokeStyle = css('--cell-free'); c.beginPath(); c.moveTo(2, 8); c.lineTo(20, 8); c.stroke(); }],
    ['已知无支撑（脚下为空气／坑，不能走，不挡视线）', c => { c.fillStyle = css('--cell-pit'); c.fillRect(2, 2, 18, 12); }],
    ['看到空气、地面未知（□ — —）', c => { c.fillStyle = css('--cell-partial'); c.fillRect(2, 2, 18, 12); partialMarks(c, 2, 0, 18, [0, 1, 1]); }],
    ['看到地面、头顶未知（■ — □）', c => { c.fillStyle = css('--cell-partial'); c.fillRect(2, 2, 18, 12); partialMarks(c, 2, 0, 18, [2, 1, 0]); }],
    ['部分已知：左→右为地面／脚／头（■方块、—空气、□未知）', c => { c.fillStyle = css('--cell-partial'); c.fillRect(2, 2, 18, 12); partialMarks(c, 2, 0, 18, [2, 1, 0]); }],
    ['未知', c => { c.fillStyle = css('--cell-unknown'); c.fillRect(2, 2, 18, 12); c.strokeStyle = css('--cell-hatch'); c.beginPath(); c.moveTo(4, 14); c.lineTo(14, 2); c.moveTo(10, 14); c.lineTo(20, 2); c.stroke(); }],
    ['真实的墙和坑（还没看到）', c => { c.strokeStyle = css('--true-wall'); c.lineWidth = 1.5; c.strokeRect(3, 3, 8, 10); c.strokeStyle = css('--cell-pit'); c.beginPath(); c.arc(16, 8, 4, 0, 7); c.stroke(); }],
    ['建议路线：已知部分', c => { c.strokeStyle = css('--route'); c.lineWidth = 3; c.beginPath(); c.moveTo(1, 8); c.lineTo(21, 8); c.stroke(); }],
    ['建议路线：乐观部分（穿过未知）', c => { c.strokeStyle = css('--route-opt'); c.lineWidth = 2; c.setLineDash([4, 3]); c.beginPath(); c.moveTo(1, 8); c.lineTo(21, 8); c.stroke(); }],
    ['导航正在走的路线', c => { c.strokeStyle = css('--nav'); c.lineWidth = 1; c.beginPath(); c.moveTo(1, 8); c.lineTo(21, 8); c.stroke(); }],
    ['检查点：已交给导航', c => { c.fillStyle = css('--cp'); c.beginPath(); c.arc(11, 8, 5, 0, 7); c.fill(); }],
    ['检查点：已交出、等经过', c => { c.strokeStyle = css('--cp'); c.lineWidth = 2; c.beginPath(); c.arc(11, 8, 5, 0, 7); c.stroke(); }],
    ['检查点：候选（还没交）', c => { c.strokeStyle = css('--muted'); c.lineWidth = 1.5; c.setLineDash([2, 2]); c.beginPath(); c.arc(11, 8, 5, 0, 7); c.stroke(); }],
    ['检查点：经过了', c => { c.fillStyle = css('--cp-soft'); c.strokeStyle = css('--cp'); c.beginPath(); c.arc(11, 8, 5, 0, 7); c.fill(); c.stroke(); }],
    ['检查点：被取代', c => { c.strokeStyle = css('--muted'); c.lineWidth = 1.5; c.beginPath(); c.moveTo(7, 4); c.lineTo(15, 12); c.moveTo(15, 4); c.lineTo(7, 12); c.stroke(); }],
    ['门（经过判定范围）', c => { c.strokeStyle = css('--cp'); c.lineWidth = 3; c.beginPath(); c.moveTo(11, 1); c.lineTo(11, 15); c.stroke(); }],
    ['观察点和要看的格', c => { c.fillStyle = css('--op'); c.beginPath(); c.moveTo(6, 1); c.lineTo(11, 8); c.lineTo(6, 15); c.lineTo(1, 8); c.fill(); c.strokeStyle = css('--op'); c.lineWidth = 1.5; c.strokeRect(13, 3, 8, 10); }],
    ['交给导航的目标点', c => { c.strokeStyle = css('--nav'); c.lineWidth = 1.5; c.strokeRect(6, 3, 10, 10); }],
    ['头正在看的地方', c => { c.strokeStyle = css('--op'); c.lineWidth = 1.5; c.beginPath(); c.moveTo(6, 8); c.lineTo(16, 8); c.moveTo(11, 3); c.lineTo(11, 13); c.stroke(); }],
    ['身体、朝向和轨迹', c => { c.fillStyle = css('--body'); c.beginPath(); c.arc(8, 8, 4, 0, 7); c.fill(); c.strokeStyle = css('--body'); c.lineWidth = 2; c.beginPath(); c.moveTo(8, 8); c.lineTo(20, 8); c.stroke(); }],
    ['终点', c => { c.fillStyle = css('--goal'); c.beginPath(); for (let i = 0; i < 10; i++) { const a = -Math.PI / 2 + i * Math.PI / 5, q = i % 2 ? 3 : 7; c.lineTo(11 + Math.cos(a) * q, 8 + Math.sin(a) * q); } c.fill(); }],
  ];
  for (const label of shadows) items.push([label, c => {
    c.strokeStyle = css('--shadow'); c.lineWidth = 2; c.setLineDash([4, 3]);
    c.beginPath(); c.moveTo(1, 8); c.lineTo(21, 8); c.stroke();
    c.lineWidth = 5; c.setLineDash([]); c.beginPath(); c.moveTo(8, 8); c.lineTo(14, 8); c.stroke();
  }]);
  $('legend').innerHTML = '';
  for (const [label, paint] of items) {
    const cv = document.createElement('canvas'); cv.width = 22; cv.height = 16; paint(cv.getContext('2d'));
    const span = document.createElement('span'); span.textContent = label;
    $('legend').append(cv, span);
  }
}

function go(i) {
  if (!panels.length) return;
  t = Math.max(0, Math.min(maxTick(), i));
  draw();
  if (!playing) updateURL();
}

function stop(write = true) {
  playing = false;
  clearInterval(timer);
  $('play').textContent = '播放';
  if (write) updateURL();
}

function play() {
  if (!panels.length) return;
  if (t >= maxTick()) go(0);
  playing = true;
  $('play').textContent = '暂停';
  timer = setInterval(() => {
    if (t >= maxTick()) stop();
    else go(t + 1);
  }, 50 / Number($('speed').value));
}

$('source').addEventListener('change', () => {
  source = sourceById($('source').value);
  const sameScene = Boolean(source.scenes[sceneId]);
  load(sameScene ? sceneId : Object.keys(source.scenes)[0], sameScene ? t : 0);
});
$('sceneSel').addEventListener('change', () => load($('sceneSel').value));
$('mapMode').addEventListener('change', () => {
  mapMode = $('mapMode').value;
  load(sceneId, t);
});
$('viewMode').addEventListener('click', () => { compare = !compare; load(sceneId, t); });
$('refresh').addEventListener('click', () => loadCatalog(true));
$('play').addEventListener('click', () => playing ? stop() : play());
$('speed').addEventListener('change', () => { if (playing) { stop(); play(); } });
$('slider').addEventListener('input', event => go(Number(event.target.value)));
const heightChart = $('height-chart');
heightChart.addEventListener('pointerdown', event => {
  if (event.button !== 0 || !panels[0]?.heights) return;
  stop(false);
  heightChart.setPointerCapture(event.pointerId);
  seekHeightChart(event);
});
heightChart.addEventListener('pointermove', event => {
  if (heightChart.hasPointerCapture(event.pointerId)) seekHeightChart(event);
});
for (const [id, step] of [['back1', -1], ['fwd1', 1], ['back10', -10], ['fwd10', 10]]) {
  $(id).addEventListener('click', () => go(t + step));
}
$('nextEv').addEventListener('click', () => go(eventTicks.find(i => i > t) ?? t));
$('prevEv').addEventListener('click', () => go(eventTicks.findLast(i => i < t) ?? t));
document.addEventListener('keydown', event => {
  if (event.target.closest('select,input:not([type=range])')) return;
  if (event.key === 'ArrowRight') go(t + (event.shiftKey ? 10 : 1));
  else if (event.key === 'ArrowLeft') go(t - (event.shiftKey ? 10 : 1));
  else if (event.key === ' ' && !event.target.closest('button,a,summary')) playing ? stop() : play();
  else return;
  event.preventDefault();
});
window.addEventListener('resize', () => {
  for (const panel of panels) if (!panel.renderer) drawFlatPanel(panel);
  drawHeightChart();
});
matchMedia('(prefers-color-scheme: dark)').addEventListener('change', () => { palette.clear(); legend(); draw(); });
legend();
renderPresentation();
setPlaybackEnabled(false);
loadCatalog();
