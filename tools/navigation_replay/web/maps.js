const $ = (id) => document.getElementById(id);

const MATERIALS = {
  grass:       { top: [108, 166, 76],  sideA: [128, 95, 63],   sideB: [103, 75, 49],   rim: [95, 150, 66],  label: '草方块' },
  dirt:        { top: [142, 103, 68],  sideA: [124, 89, 58],   sideB: [100, 71, 46],   label: '泥土' },
  coarse_dirt: { top: [126, 90, 61],   sideA: [110, 77, 51],   sideB: [88, 61, 40],    label: '砂土' },
  moss:        { top: [93, 140, 62],   sideA: [78, 118, 52],   sideB: [63, 97, 41],    label: '苔藓块' },
  stone:       { top: [152, 158, 162], sideA: [130, 136, 141], sideB: [108, 114, 119], label: '石头' },
  bedrock:     { top: [61, 63, 70],    sideA: [50, 52, 58],    sideB: [39, 41, 47],    label: '基岩' },
  magma:       { top: [224, 91, 43],   sideA: [184, 67, 35],   sideB: [144, 51, 31],   label: '岩浆块' },
  andesite:    { top: [137, 143, 150], sideA: [118, 124, 131], sideB: [97, 103, 110],  label: '安山岩' },
  cobble:      { top: [122, 127, 132], sideA: [104, 109, 114], sideB: [84, 89, 94],    label: '圆石' },
  deepslate:   { top: [92, 98, 108],   sideA: [76, 82, 91],    sideB: [61, 66, 74],    label: '深板岩' },
  snow_block:  { top: [241, 248, 253], sideA: [216, 230, 241], sideB: [191, 209, 224], label: '雪块' },
  snow:        { top: [236, 246, 255], sideA: [204, 224, 240], sideB: [179, 202, 221], label: '2-4层积雪' },
  snow_thin:   { top: [218, 237, 252], sideA: [184, 212, 234], sideB: [162, 192, 216], label: '1层薄雪（零碰撞）' },
  wood:        { top: [116, 85, 56],   sideA: [89, 63, 41],    sideB: [69, 48, 31],    label: '云杉树干' },
  leaves:      { top: [59, 104, 68],   sideA: [48, 86, 55],    sideB: [38, 70, 44],    label: '云杉树叶' },
  foliage:     { top: [112, 174, 72],  sideA: [94, 150, 58],   sideB: [76, 124, 46],   label: '草丛' },
  flower:      { top: [222, 68, 56],   sideA: [190, 52, 42],   sideB: [158, 41, 33],   label: '虞美人' },
  slab:        { top: [176, 179, 182], sideA: [151, 155, 159], sideB: [128, 132, 136], label: '半砖' },
  stairs:      { top: [186, 146, 98],  sideA: [162, 124, 80],  sideB: [137, 103, 65],  label: '楼梯' },
  carpet:      { top: [232, 229, 220], sideA: [206, 202, 193], sideB: [182, 178, 170], label: '地毯' },
  fence:       { top: [166, 126, 78],  sideA: [144, 108, 64],  sideB: [120, 88, 51],   label: '栅栏' },
  ice:         { top: [142, 194, 242], sideA: [118, 172, 224], sideB: [95, 149, 204],  label: '冰' },
  soul_sand:   { top: [106, 82, 69],   sideA: [90, 69, 57],    sideB: [74, 56, 46],    label: '灵魂沙' },
  honey:       { top: [232, 168, 56],  sideA: [206, 144, 42],  sideB: [178, 122, 33],  label: '蜂蜜块' },
  slime:       { top: [128, 204, 110], sideA: [106, 178, 90],  sideB: [88, 154, 74],   label: '史莱姆块' },
  planks:      { top: [178, 141, 90],  sideA: [154, 120, 74],  sideB: [132, 101, 61],  label: '木板' },
};

const LEGEND_ORDER = [
  'grass', 'dirt', 'stone', 'andesite', 'cobble', 'deepslate',
  'snow_block', 'snow', 'snow_thin', 'wood', 'leaves', 'slab',
];

const FOLIAGE_KINDS = new Set(['leaves', 'foliage', 'flower']);

const state = {
  catalog: null,
  scene: null,
  cam: { yaw: 0.72, pitch: 0.58, zoom: 1.0, panX: 0, panY: 0 },
  sliceY: 999,
  hoverCell: null,
  drag: null,
  rafPending: false,
};

function rgb(c, mul = 1) {
  const r = Math.max(0, Math.min(255, Math.round(c[0] * mul)));
  const g = Math.max(0, Math.min(255, Math.round(c[1] * mul)));
  const b = Math.max(0, Math.min(255, Math.round(c[2] * mul)));
  return `rgb(${r},${g},${b})`;
}

function mixRgb(a, b, t) {
  return [
    a[0] + (b[0] - a[0]) * t,
    a[1] + (b[1] - a[1]) * t,
    a[2] + (b[2] - a[2]) * t,
  ];
}

function elevationColor(t) {
  const clamped = Math.max(0, Math.min(1, t));
  const stops = [
    [0.00, [74, 148, 86]],
    [0.25, [126, 174, 88]],
    [0.50, [202, 176, 98]],
    [0.72, [168, 134, 108]],
    [0.88, [170, 182, 198]],
    [1.00, [242, 248, 255]],
  ];
  for (let i = 0; i < stops.length - 1; i++) {
    const [t0, c0] = stops[i];
    const [t1, c1] = stops[i + 1];
    if (clamped <= t1) {
      return mixRgb(c0, c1, (clamped - t0) / Math.max(1e-6, t1 - t0));
    }
  }
  return stops[stops.length - 1][1];
}

function cellKey(x, y, z) {
  return ((x + 512) * 1048576) + ((y + 512) * 1024) + (z + 512);
}

function scheduleRender() {
  if (state.rafPending) return;
  state.rafPending = true;
  requestAnimationFrame(() => {
    state.rafPending = false;
    render3D();
    render2D();
  });
}

function renderLegend() {
  const host = $('matLegend');
  const present = new Set((state.scene?.tiles || []).map((t) => t[3]));
  const items = LEGEND_ORDER.filter((k) => present.size === 0 || present.has(k));
  for (const k of present) {
    if (!items.includes(k) && MATERIALS[k]) items.push(k);
  }
  const html = items.map((k) => {
    const m = MATERIALS[k];
    return `<span class="mat-item"><i class="swatch" style="background:${rgb(m.top)}"></i>${m.label}</span>`;
  });
  html.push('<span class="mat-item"><i class="swatch" style="background:#26c478"></i>起点</span>');
  html.push('<span class="mat-item"><i class="swatch" style="background:#ef4444"></i>终点</span>');
  host.innerHTML = html.join('');
}

function renderStats(scene) {
  const s = scene.stats;
  const ref = scene.reference_path;
  const cards = [
    { k: '水平尺寸', v: `${s.size[0]} × ${s.size[2]}`, ref: '方块列' },
    { k: '净爬升高度', v: `${s.elevation_gain >= 0 ? '+' : ''}${s.elevation_gain} 格`, ref: `Y ${s.min_feet_y} → ${s.max_feet_y}` },
    { k: '表面可见方块', v: `${s.surface_blocks}`, ref: `总计 ${s.total_blocks} 块（已剔除内部）` },
    { k: 'Fabric 强加载', v: `${s.fabric_chunks} 区块`, ref: '上限 256 区块' },
    { k: '参考可达步数', v: ref.reachable ? `${ref.steps} 步` : '不可达', ref: ref.reachable ? `跳上 ${ref.jump_ups} 次 · 转向 ${ref.turns} 次` : '请检查地形' },
  ];
  $('stats').innerHTML = cards.map((c) => (
    `<div class="stat"><div class="k">${c.k}</div><div class="v">${c.v}</div><div class="ref">${c.ref}</div></div>`
  )).join('');

  $('sceneTitle').textContent = `${scene.title}  (${scene.id})`;
  $('sceneDesc').textContent = scene.description || '';

  const rows = [
    ['起点', `(${scene.start.map((n) => n.toFixed(1)).join(', ')})`],
    ['终点', `(${scene.goal.map((n) => n.toFixed(1)).join(', ')})`],
    ['初始朝向 yaw', `${scene.yaw.toFixed(0)}°`],
    ['参考连通', ref.reachable ? '可达 ✓' : '不可达 ✗'],
    ['参考步数 / +1 跳上', ref.reachable ? `${ref.steps} 步 / ${ref.jump_ups} 次` : '—'],
    ['转向次数', ref.reachable ? `${ref.turns} 次` : '—'],
    ['最大连续同向跳上', ref.reachable ? `${ref.max_straight_jump} 步` : '—'],
  ];
  $('pathMetrics').innerHTML = rows.map(([k, v]) => `<dt>${k}</dt><dd>${v}</dd>`).join('');

  const dirs = ref.jump_dirs || {};
  const maxD = Math.max(1, ...Object.values(dirs));
  const dirNames = ['E(+X)', 'W(-X)', 'S(+Z)', 'N(-Z)'];
  $('dirBars').innerHTML = dirNames.map((d) => {
    const val = dirs[d] || 0;
    const pct = Math.round((val / maxD) * 100);
    return (
      `<div class="dir-row"><span>${d}</span>` +
      `<div class="dir-track"><div class="dir-fill" style="width:${pct}%"></div></div>` +
      `<span class="dir-val">${val}</span></div>`
    );
  }).join('');
}

function buildProjection(scene, width, height) {
  const b = scene.bounds;
  const cxW = (b.x0 + b.x1 + 1) * 0.5;
  const cyW = (b.y0 + b.y1 + 1) * 0.5;
  const czW = (b.z0 + b.z1 + 1) * 0.5;

  const spanX = b.x1 - b.x0 + 1;
  const spanY = b.y1 - b.y0 + 1;
  const spanZ = b.z1 - b.z0 + 1;

  const { yaw, pitch, zoom, panX, panY } = state.cam;
  const cosY = Math.cos(yaw);
  const sinY = Math.sin(yaw);
  const cosP = Math.cos(pitch);
  const sinP = Math.sin(pitch);

  // Use angle-invariant scene extents so orbiting never triggers automatic zoom.
  const diagXZ = Math.hypot(spanX, spanZ);
  const diag3D = Math.hypot(spanX, spanY, spanZ);
  const baseScale = Math.min(
    (width - 40) / Math.max(6, diagXZ + 1.0),
    (height - 40) / Math.max(6, diag3D * 0.78 + 1.6),
  );
  const scale = baseScale * zoom;
  const ox = width * 0.5 + panX;
  const oy = height * 0.54 + panY;

  const project = (x, y, z) => {
    const dx = x - cxW;
    const dy = y - cyW;
    const dz = z - czW;
    const sx = (dx * cosY - dz * sinY) * scale + ox;
    const fwd = dx * sinY + dz * cosY;
    const sy = (fwd * sinP - dy * cosP) * scale + oy;
    return [sx, sy];
  };

  return {
    project, scale, cosY, sinY, cosP, sinP,
    sxDir: sinY >= 0 ? 1 : -1,
    szDir: cosY >= 0 ? 1 : -1,
    camDirX: sinY * cosP,
    camDirY: sinP,
    camDirZ: cosY * cosP,
  };
}

function drawQuad(ctx, pts, fill, stroke = null) {
  ctx.beginPath();
  ctx.moveTo(pts[0][0], pts[0][1]);
  ctx.lineTo(pts[1][0], pts[1][1]);
  ctx.lineTo(pts[2][0], pts[2][1]);
  ctx.lineTo(pts[3][0], pts[3][1]);
  ctx.closePath();
  ctx.fillStyle = fill;
  ctx.fill();
  if (stroke) {
    ctx.strokeStyle = stroke;
    ctx.lineWidth = 0.7;
    ctx.stroke();
  }
}

function render3D() {
  const canvas = $('canvas3d');
  const scene = state.scene;
  if (!scene) return;

  const dpr = Math.min(window.devicePixelRatio || 1, 2);
  const cssW = canvas.clientWidth || 860;
  const cssH = canvas.clientHeight || 560;
  if (canvas.width !== Math.round(cssW * dpr) || canvas.height !== Math.round(cssH * dpr)) {
    canvas.width = Math.round(cssW * dpr);
    canvas.height = Math.round(cssH * dpr);
  }
  const ctx = canvas.getContext('2d');
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);

  // Subtle sky-to-slate backdrop
  const grad = ctx.createLinearGradient(0, 0, 0, cssH);
  grad.addColorStop(0, '#16242f');
  grad.addColorStop(1, '#0f171d');
  ctx.fillStyle = grad;
  ctx.fillRect(0, 0, cssW, cssH);

  const proj = buildProjection(scene, cssW, cssH);
  const showFoliage = $('optFoliage').checked;
  const elevTint = $('optElevTint').checked;
  const showGrid = $('optGrid').checked;
  const showMarkers = $('optMarkers').checked;
  const showRefPath = $('optRefPath').checked;
  const sliceY = state.sliceY;
  const minFeet = scene.stats.min_feet_y;
  const elevSpan = Math.max(1, scene.stats.max_feet_y - minFeet);

  // Filter active tiles & build active opaque occupancy set for hidden-face culling + AO
  const active = [];
  const opaque = new Set();
  for (let i = 0; i < scene.tiles.length; i++) {
    const t = scene.tiles[i];
    const y = t[1];
    if (y > sliceY) continue;
    const kind = t[3];
    if (!showFoliage && FOLIAGE_KINDS.has(kind)) continue;
    active.push(t);
    if (t.length === 4 && kind !== 'leaves') {
      opaque.add(cellKey(t[0], y, t[2]));
    }
  }

  const { sxDir, szDir, camDirX, camDirY, camDirZ, project } = proj;
  active.sort((a, b) => {
    const ka = sxDir * a[0] + szDir * a[2] + a[1];
    const kb = sxDir * b[0] + szDir * b[2] + b[1];
    if (ka !== kb) return ka - kb;
    return (a[0] * camDirX + a[2] * camDirZ + a[1] * camDirY)
         - (b[0] * camDirX + b[2] * camDirZ + b[1] * camDirY);
  });

  const strokeStyle = showGrid ? 'rgba(10,16,20,0.38)' : 'rgba(10,16,20,0.12)';
  const xFaceHigh = sxDir > 0;
  const zFaceHigh = szDir > 0;

  for (let i = 0; i < active.length; i++) {
    const t = active[i];
    const x = t[0], y = t[1], z = t[2], kind = t[3];
    const isFull = t.length === 4;
    const mat = MATERIALS[kind] || MATERIALS.stone;

    let topC = mat.top;
    let sideAC = mat.sideA;
    let sideBC = mat.sideB;
    if (elevTint && !FOLIAGE_KINDS.has(kind) && kind !== 'wood') {
      const ec = elevationColor((y + 1 - minFeet) / elevSpan);
      topC = mixRgb(topC, ec, 0.72);
      sideAC = mixRgb(sideAC, ec, 0.55);
      sideBC = mixRgb(sideBC, ec, 0.45);
    }

    if (isFull) {
      const hasTop = kind === 'leaves' || !opaque.has(cellKey(x, y + 1, z));
      const hasX = kind === 'leaves' || !opaque.has(cellKey(x + sxDir, y, z));
      const hasZ = kind === 'leaves' || !opaque.has(cellKey(x, y, z + szDir));
      if (!hasTop && !hasX && !hasZ) continue;

      if (hasX) {
        const xf = xFaceHigh ? x + 1 : x;
        const pts = [
          project(xf, y, z),
          project(xf, y, z + 1),
          project(xf, y + 1, z + 1),
          project(xf, y + 1, z),
        ];
        drawQuad(ctx, pts, rgb(xFaceHigh ? sideAC : sideBC), strokeStyle);
        if (kind === 'grass' && !elevTint && mat.rim) {
          const rimPts = [
            project(xf, y + 0.78, z),
            project(xf, y + 0.78, z + 1),
            project(xf, y + 1, z + 1),
            project(xf, y + 1, z),
          ];
          drawQuad(ctx, rimPts, rgb(mat.rim, xFaceHigh ? 0.96 : 0.85));
        }
      }
      if (hasZ) {
        const zf = zFaceHigh ? z + 1 : z;
        const pts = [
          project(x, y, zf),
          project(x + 1, y, zf),
          project(x + 1, y + 1, zf),
          project(x, y + 1, zf),
        ];
        drawQuad(ctx, pts, rgb(zFaceHigh ? sideBC : sideAC), strokeStyle);
        if (kind === 'grass' && !elevTint && mat.rim) {
          const rimPts = [
            project(x, y + 0.78, zf),
            project(x + 1, y + 0.78, zf),
            project(x + 1, y + 1, zf),
            project(x, y + 1, zf),
          ];
          drawQuad(ctx, rimPts, rgb(mat.rim, zFaceHigh ? 0.85 : 0.96));
        }
      }
      if (hasTop) {
        let ao = 0;
        if (kind !== 'leaves') {
          if (opaque.has(cellKey(x + 1, y + 1, z))) ao++;
          if (opaque.has(cellKey(x - 1, y + 1, z))) ao++;
          if (opaque.has(cellKey(x, y + 1, z + 1))) ao++;
          if (opaque.has(cellKey(x, y + 1, z - 1))) ao++;
        }
        const mul = 1 - ao * 0.068;
        const pts = [
          project(x, y + 1, z),
          project(x + 1, y + 1, z),
          project(x + 1, y + 1, z + 1),
          project(x, y + 1, z + 1),
        ];
        drawQuad(ctx, pts, rgb(topC, mul), strokeStyle);
      }
    } else {
      const boxes = t[4];
      for (let bi = 0; bi < boxes.length; bi++) {
        const [bx0, by0, bz0, bx1, by1, bz1] = boxes[bi];
        const x0 = x + bx0, y0 = y + by0, z0 = z + bz0;
        const x1 = x + bx1, y1 = y + by1, z1 = z + bz1;
        const xf = xFaceHigh ? x1 : x0;
        const zf = zFaceHigh ? z1 : z0;
        drawQuad(ctx, [project(xf, y0, z0), project(xf, y0, z1), project(xf, y1, z1), project(xf, y1, z0)],
                 rgb(xFaceHigh ? sideAC : sideBC), 'rgba(10,16,20,0.18)');
        drawQuad(ctx, [project(x0, y0, zf), project(x1, y0, zf), project(x1, y1, zf), project(x0, y1, zf)],
                 rgb(zFaceHigh ? sideBC : sideAC), 'rgba(10,16,20,0.18)');
        drawQuad(ctx, [project(x0, y1, z0), project(x1, y1, z0), project(x1, y1, z1), project(x0, y1, z1)],
                 rgb(topC), 'rgba(10,16,20,0.18)');
      }
    }
  }

  // Optional hover crosshair synced from 2D elevation map
  if (state.hoverCell) {
    const { x, z, y } = state.hoverCell;
    const hy = Math.min(y, sliceY + 1);
    const ring = [
      project(x, hy + 0.05, z),
      project(x + 1, hy + 0.05, z),
      project(x + 1, hy + 0.05, z + 1),
      project(x, hy + 0.05, z + 1),
    ];
    ctx.beginPath();
    ctx.moveTo(ring[0][0], ring[0][1]);
    for (let k = 1; k < 4; k++) ctx.lineTo(ring[k][0], ring[k][1]);
    ctx.closePath();
    ctx.fillStyle = 'rgba(56, 217, 245, 0.28)';
    ctx.fill();
    ctx.strokeStyle = '#38d9f5';
    ctx.lineWidth = 2;
    ctx.stroke();
  }

  // Reference climb polyline
  if (showRefPath && scene.reference_path?.reachable && scene.reference_path.points.length > 1) {
    const pts = scene.reference_path.points;
    ctx.save();
    ctx.lineJoin = 'round';
    ctx.lineCap = 'round';

    const tracePath = () => {
      ctx.beginPath();
      for (let i = 0; i < pts.length; i++) {
        const [px, py, pz] = pts[i];
        const [sx, sy] = project(px, py + 0.16, pz);
        if (i === 0) ctx.moveTo(sx, sy);
        else ctx.lineTo(sx, sy);
      }
    };

    tracePath();
    ctx.strokeStyle = 'rgba(15, 22, 28, 0.82)';
    ctx.lineWidth = 5;
    ctx.stroke();

    tracePath();
    ctx.strokeStyle = '#f8c547';
    ctx.lineWidth = 2.6;
    ctx.setLineDash([7, 4]);
    ctx.stroke();
    ctx.setLineDash([]);

    // Highlight +1 jump-up spots along the reference path
    for (let i = 1; i < pts.length; i++) {
      if (pts[i][1] - pts[i - 1][1] > 0.6) {
        const [sx, sy] = project(pts[i][0], pts[i][1] + 0.18, pts[i][2]);
        ctx.beginPath();
        ctx.arc(sx, sy, 3.2, 0, Math.PI * 2);
        ctx.fillStyle = '#fff3c4';
        ctx.fill();
        ctx.strokeStyle = '#995c00';
        ctx.lineWidth = 1.2;
        ctx.stroke();
      }
    }
    ctx.restore();
  }

  // Start & Goal beacons
  if (showMarkers) {
    drawBeacon(ctx, project, scene.start, '#26c478', `起点 Y=${scene.start[1].toFixed(0)}`, 1.8);
    drawBeacon(ctx, project, scene.goal, '#ef4444', `终点 Y=${scene.goal[1].toFixed(0)}`, 2.4);
  }

  drawCompass(ctx, cssW - 44, 44, state.cam.yaw);

  // Subtle HUD note
  ctx.fillStyle = 'rgba(220, 232, 240, 0.72)';
  ctx.font = '12px "Microsoft YaHei", system-ui, sans-serif';
  ctx.textAlign = 'left';
  ctx.fillText('左键拖动旋转 · 右键或 Shift+左键平移 · 滚轮缩放', 12, cssH - 12);
}

function drawBeacon(ctx, project, pos, color, label, height) {
  const [x, y, z] = pos;
  const base = project(x, y + 0.04, z);
  const top = project(x, y + height, z);
  const ring = [
    project(x - 0.42, y + 0.05, z - 0.42),
    project(x + 0.42, y + 0.05, z - 0.42),
    project(x + 0.42, y + 0.05, z + 0.42),
    project(x - 0.42, y + 0.05, z + 0.42),
  ];

  ctx.save();
  ctx.beginPath();
  ctx.moveTo(ring[0][0], ring[0][1]);
  for (let i = 1; i < 4; i++) ctx.lineTo(ring[i][0], ring[i][1]);
  ctx.closePath();
  ctx.fillStyle = color + '44';
  ctx.fill();
  ctx.strokeStyle = color;
  ctx.lineWidth = 2;
  ctx.stroke();

  ctx.beginPath();
  ctx.moveTo(base[0], base[1]);
  ctx.lineTo(top[0], top[1]);
  ctx.strokeStyle = '#0d1418';
  ctx.lineWidth = 4.5;
  ctx.stroke();
  ctx.strokeStyle = color;
  ctx.lineWidth = 2.4;
  ctx.stroke();

  ctx.beginPath();
  ctx.arc(top[0], top[1], 4.5, 0, Math.PI * 2);
  ctx.fillStyle = color;
  ctx.fill();
  ctx.strokeStyle = '#ffffff';
  ctx.lineWidth = 1.4;
  ctx.stroke();

  ctx.font = '600 12px "Microsoft YaHei", system-ui, sans-serif';
  const tw = ctx.measureText(label).width + 12;
  const bx = top[0] - tw * 0.5;
  const by = top[1] - 26;
  ctx.fillStyle = 'rgba(14, 21, 27, 0.86)';
  ctx.strokeStyle = color;
  ctx.lineWidth = 1.2;
  ctx.beginPath();
  ctx.roundRect(bx, by, tw, 20, 5);
  ctx.fill();
  ctx.stroke();

  ctx.fillStyle = '#f3f7fa';
  ctx.textAlign = 'center';
  ctx.textBaseline = 'middle';
  ctx.fillText(label, top[0], by + 10);
  ctx.restore();
}

function drawCompass(ctx, cx, cy, yaw) {
  ctx.save();
  ctx.beginPath();
  ctx.arc(cx, cy, 26, 0, Math.PI * 2);
  ctx.fillStyle = 'rgba(13, 21, 27, 0.78)';
  ctx.fill();
  ctx.strokeStyle = 'rgba(210, 224, 236, 0.25)';
  ctx.lineWidth = 1;
  ctx.stroke();

  const cosY = Math.cos(yaw);
  const sinY = Math.sin(yaw);
  const dirs = [
    { label: 'N', dx: 0, dz: -1, color: '#ff7b72' },
    { label: 'S', dx: 0, dz: 1,  color: '#cbd5e1' },
    { label: 'E', dx: 1, dz: 0,  color: '#7ee787' },
    { label: 'W', dx: -1, dz: 0, color: '#cbd5e1' },
  ];
  ctx.font = '700 10px ui-monospace, Consolas, monospace';
  ctx.textAlign = 'center';
  ctx.textBaseline = 'middle';
  for (const d of dirs) {
    const px = cx + (d.dx * cosY - d.dz * sinY) * 16;
    const py = cy + (d.dx * sinY + d.dz * cosY) * 16;
    if (d.label === 'N') {
      ctx.beginPath();
      ctx.moveTo(cx, cy);
      ctx.lineTo(px, py);
      ctx.strokeStyle = '#ff7b72';
      ctx.lineWidth = 1.6;
      ctx.stroke();
    }
    ctx.fillStyle = d.color;
    ctx.fillText(d.label, px, py);
  }
  ctx.restore();
}

function render2D() {
  const canvas = $('canvas2d');
  const scene = state.scene;
  if (!scene) return;
  const hm = scene.heightmap;
  const dpr = Math.min(window.devicePixelRatio || 1, 2);
  const cssW = canvas.clientWidth || 320;
  const cssH = canvas.clientHeight || 320;
  if (canvas.width !== Math.round(cssW * dpr) || canvas.height !== Math.round(cssH * dpr)) {
    canvas.width = Math.round(cssW * dpr);
    canvas.height = Math.round(cssH * dpr);
  }
  const ctx = canvas.getContext('2d');
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.fillStyle = '#141c21';
  ctx.fillRect(0, 0, cssW, cssH);

  const pad = 12;
  const cell = Math.min((cssW - pad * 2) / hm.nx, (cssH - pad * 2) / hm.nz);
  const ox = (cssW - hm.nx * cell) * 0.5;
  const oy = (cssH - hm.nz * cell) * 0.5;
  const span = Math.max(1, hm.max_y - hm.min_y);

  const hAt = (ix, iz) => {
    if (ix < 0 || ix >= hm.nx || iz < 0 || iz >= hm.nz) return null;
    return hm.grid[iz * hm.nx + ix];
  };

  for (let iz = 0; iz < hm.nz; iz++) {
    for (let ix = 0; ix < hm.nx; ix++) {
      const h = hAt(ix, iz);
      const px = ox + ix * cell;
      const py = oy + iz * cell;
      if (h === null) {
        ctx.fillStyle = '#212b33';
      } else {
        ctx.fillStyle = rgb(elevationColor((h - hm.min_y) / span));
      }
      ctx.fillRect(px, py, Math.ceil(cell), Math.ceil(cell));
    }
  }

  // Cliff edge lines where |Δh| >= 2
  ctx.strokeStyle = 'rgba(18, 20, 22, 0.85)';
  ctx.lineWidth = Math.max(1.2, cell * 0.16);
  ctx.beginPath();
  for (let iz = 0; iz < hm.nz; iz++) {
    for (let ix = 0; ix < hm.nx; ix++) {
      const h = hAt(ix, iz);
      if (h === null) continue;
      const hr = hAt(ix + 1, iz);
      if (hr !== null && Math.abs(h - hr) >= 1.9) {
        const x = ox + (ix + 1) * cell;
        ctx.moveTo(x, oy + iz * cell);
        ctx.lineTo(x, oy + (iz + 1) * cell);
      }
      const hd = hAt(ix, iz + 1);
      if (hd !== null && Math.abs(h - hd) >= 1.9) {
        const y = oy + (iz + 1) * cell;
        ctx.moveTo(ox + ix * cell, y);
        ctx.lineTo(ox + (ix + 1) * cell, y);
      }
    }
  }
  ctx.stroke();

  // Reference path on 2D map
  if ($('optRefPath').checked && scene.reference_path?.reachable && scene.reference_path.points.length > 1) {
    const pts = scene.reference_path.points;
    ctx.save();
    ctx.beginPath();
    for (let i = 0; i < pts.length; i++) {
      const x = ox + (pts[i][0] - hm.x0) * cell;
      const y = oy + (pts[i][2] - hm.z0) * cell;
      if (i === 0) ctx.moveTo(x, y);
      else ctx.lineTo(x, y);
    }
    ctx.strokeStyle = 'rgba(15, 22, 28, 0.85)';
    ctx.lineWidth = 3.5;
    ctx.stroke();
    ctx.strokeStyle = '#f8c547';
    ctx.lineWidth = 1.8;
    ctx.stroke();
    ctx.restore();
  }

  // Start & Goal dots
  if ($('optMarkers').checked) {
    const drawDot = (pt, fill) => {
      const x = ox + (pt[0] - hm.x0) * cell;
      const y = oy + (pt[2] - hm.z0) * cell;
      ctx.beginPath();
      ctx.arc(x, y, Math.max(4, cell * 0.45), 0, Math.PI * 2);
      ctx.fillStyle = fill;
      ctx.fill();
      ctx.strokeStyle = '#ffffff';
      ctx.lineWidth = 1.5;
      ctx.stroke();
    };
    drawDot(scene.start, '#26c478');
    drawDot(scene.goal, '#ef4444');
  }

  // Hover highlight
  if (state.hoverCell) {
    const ix = state.hoverCell.x - hm.x0;
    const iz = state.hoverCell.z - hm.z0;
    ctx.strokeStyle = '#38d9f5';
    ctx.lineWidth = 2;
    ctx.strokeRect(ox + ix * cell, oy + iz * cell, cell, cell);
  }

  canvas._layout = { ox, oy, cell };
}

function defaultIsoYaw(scene) {
  if (!scene) return 0.72;
  // Position camera on the start side slightly offset so start sits in foreground
  // and the mountain rises cleanly behind it without beacons overlapping.
  const dx = scene.start[0] - scene.goal[0];
  const dz = scene.start[2] - scene.goal[2];
  if (Math.hypot(dx, dz) < 1) return 0.72;
  return Math.atan2(dx, dz) + 0.55;
}

function setPreset(name) {
  const presets = {
    iso:   { yaw: defaultIsoYaw(state.scene), pitch: 0.54, zoom: 1.12, panX: 0, panY: 0 },
    top:   { yaw: 0.001, pitch: 1.52, zoom: 1.04, panX: 0, panY: 0 },
    south: { yaw: 0.001, pitch: 0.45, zoom: 1.08, panX: 0, panY: 0 },
    east:  { yaw: Math.PI * 0.5, pitch: 0.45, zoom: 1.08, panX: 0, panY: 0 },
    north: { yaw: Math.PI, pitch: 0.45, zoom: 1.08, panX: 0, panY: 0 },
    west:  { yaw: -Math.PI * 0.5, pitch: 0.45, zoom: 1.08, panX: 0, panY: 0 },
  };
  if (presets[name]) {
    Object.assign(state.cam, presets[name]);
    document.querySelectorAll('[data-preset]').forEach((btn) => {
      btn.classList.toggle('active', btn.dataset.preset === name);
    });
    scheduleRender();
  }
}

async function loadScene(sceneId, { refresh = false } = {}) {
  $('status').textContent = `正在载入地形 ${sceneId}…`;
  try {
    const url = `/api/maps/scene?scene=${encodeURIComponent(sceneId)}${refresh ? '&refresh=1' : ''}`;
    const res = await fetch(url);
    const data = await res.json();
    if (!res.ok) throw new Error(data.message || `HTTP ${res.status}`);
    state.scene = data;
    state.hoverCell = null;

    const slider = $('sliceSlider');
    slider.min = String(data.bounds.y0);
    slider.max = String(data.bounds.y1);
    slider.value = String(data.bounds.y1);
    state.sliceY = data.bounds.y1;
    $('sliceValue').textContent = `${data.bounds.y1}（全部）`;

    const params = new URLSearchParams(location.search);
    params.set('scene', sceneId);
    history.replaceState(null, '', `${location.pathname}?${params.toString()}`);

    renderStats(data);
    renderLegend();
    setPreset('iso');
    $('status').textContent = `已载入：${data.title} · 共 ${data.stats.surface_blocks} 个可见表面方块`;
  } catch (err) {
    $('status').textContent = `载入失败：${err.message}`;
  }
}

async function init() {
  try {
    const res = await fetch('/api/maps/catalog');
    const data = await res.json();
    if (!res.ok) throw new Error(data.message || `HTTP ${res.status}`);
    state.catalog = data;

    const sel = $('sceneSel');
    sel.innerHTML = '';
    const validIds = new Set();
    for (const group of data.groups) {
      const og = document.createElement('optgroup');
      og.label = group.name;
      for (const s of group.scenes) {
        const opt = document.createElement('option');
        opt.value = s.id;
        opt.textContent = s.title === s.id ? s.id : `${s.title} (${s.id})`;
        og.appendChild(opt);
        validIds.add(s.id);
      }
      sel.appendChild(og);
    }

    const wanted = new URLSearchParams(location.search).get('scene');
    const initial = (wanted && validIds.has(wanted)) ? wanted : data.default_scene;
    sel.value = initial;
    await loadScene(initial);
  } catch (err) {
    $('status').textContent = `目录载入失败：${err.message}`;
  }
}

function bindEvents() {
  $('sceneSel').addEventListener('change', (e) => loadScene(e.target.value));
  $('refreshBtn').addEventListener('click', () => {
    if (state.scene) loadScene(state.scene.id, { refresh: true });
  });
  $('resetCam').addEventListener('click', () => setPreset('iso'));
  document.querySelectorAll('[data-preset]').forEach((btn) => {
    btn.addEventListener('click', () => setPreset(btn.dataset.preset));
  });
  $('zoomIn').addEventListener('click', () => {
    state.cam.zoom = Math.min(4.0, state.cam.zoom * 1.2);
    scheduleRender();
  });
  $('zoomOut').addEventListener('click', () => {
    state.cam.zoom = Math.max(0.45, state.cam.zoom / 1.2);
    scheduleRender();
  });

  $('sliceSlider').addEventListener('input', (e) => {
    const v = Number(e.target.value);
    state.sliceY = v;
    const isMax = state.scene && v >= state.scene.bounds.y1;
    $('sliceValue').textContent = isMax ? `${v}（全部）` : String(v);
    scheduleRender();
  });

  for (const id of ['optMarkers', 'optRefPath', 'optFoliage', 'optElevTint', 'optGrid']) {
    $(id).addEventListener('change', scheduleRender);
  }

  // 3D canvas orbit / pan / zoom
  const c3 = $('canvas3d');
  c3.addEventListener('contextmenu', (e) => e.preventDefault());
  c3.addEventListener('pointerdown', (e) => {
    c3.setPointerCapture(e.pointerId);
    c3.classList.add('dragging');
    state.drag = {
      mode: (e.button === 2 || e.shiftKey) ? 'pan' : 'orbit',
      x: e.clientX, y: e.clientY,
      yaw: state.cam.yaw, pitch: state.cam.pitch,
      panX: state.cam.panX, panY: state.cam.panY,
    };
    document.querySelectorAll('[data-preset]').forEach((b) => b.classList.remove('active'));
  });
  c3.addEventListener('pointermove', (e) => {
    if (!state.drag) return;
    const dx = e.clientX - state.drag.x;
    const dy = e.clientY - state.drag.y;
    if (state.drag.mode === 'pan') {
      state.cam.panX = state.drag.panX + dx;
      state.cam.panY = state.drag.panY + dy;
    } else {
      state.cam.yaw = state.drag.yaw - dx * 0.009;
      state.cam.pitch = Math.max(0.12, Math.min(1.54, state.drag.pitch + dy * 0.007));
    }
    scheduleRender();
  });
  const endDrag = () => {
    state.drag = null;
    c3.classList.remove('dragging');
  };
  c3.addEventListener('pointerup', endDrag);
  c3.addEventListener('pointercancel', endDrag);
  c3.addEventListener('wheel', (e) => {
    e.preventDefault();
    const factor = e.deltaY < 0 ? 1.12 : 1 / 1.12;
    state.cam.zoom = Math.max(0.45, Math.min(4.0, state.cam.zoom * factor));
    scheduleRender();
  }, { passive: false });

  // 2D heightmap hover probe synced to 3D viewport
  const c2 = $('canvas2d');
  c2.addEventListener('pointermove', (e) => {
    if (!state.scene || !c2._layout) return;
    const rect = c2.getBoundingClientRect();
    const { ox, oy, cell } = c2._layout;
    const hm = state.scene.heightmap;
    const ix = Math.floor((e.clientX - rect.left - ox) / cell);
    const iz = Math.floor((e.clientY - rect.top - oy) / cell);
    if (ix < 0 || ix >= hm.nx || iz < 0 || iz >= hm.nz) {
      if (state.hoverCell) {
        state.hoverCell = null;
        $('probe2d').textContent = '悬停 2D 地图查看坐标与落差';
        scheduleRender();
      }
      return;
    }
    const h = hm.grid[iz * hm.nx + ix];
    if (h === null) return;
    let maxDiff = 0;
    for (const [dx, dz] of [[1, 0], [-1, 0], [0, 1], [0, -1]]) {
      const nx = ix + dx, nz = iz + dz;
      if (nx >= 0 && nx < hm.nx && nz >= 0 && nz < hm.nz) {
        const nh = hm.grid[nz * hm.nx + nx];
        if (nh !== null) maxDiff = Math.max(maxDiff, Math.abs(h - nh));
      }
    }
    const wx = hm.x0 + ix, wz = hm.z0 + iz;
    state.hoverCell = { x: wx, y: h, z: wz };
    $('probe2d').textContent = `列 (${wx}, ${wz}) · 脚高 Y=${h} · 最大邻接落差 ΔY=${maxDiff.toFixed(1)}`;
    scheduleRender();
  });
  c2.addEventListener('pointerleave', () => {
    if (state.hoverCell) {
      state.hoverCell = null;
      $('probe2d').textContent = '悬停 2D 地图查看坐标与落差';
      scheduleRender();
    }
  });

  window.addEventListener('resize', scheduleRender);
}

bindEvents();
init();
