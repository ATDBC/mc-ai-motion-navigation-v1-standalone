const overhead = Math.PI / 2;
const presets = {
  orbit: { yaw: -2.04, pitch: .66, zoom: 1 },
  top: { yaw: -Math.PI / 2, pitch: overhead, zoom: 1 },
  follow: { yaw: -2.25, pitch: .52, zoom: 2.05 },
};
const ink = {
  body: '#68edb0', nav: '#b8a8fa', checkpoint: '#ffcf85', gate: '#e5aa61',
  handoff: '#d2a3ff', explore: '#f0a9d4', suggestion: '#6fa2ff', optimistic: '#7893be',
  straightened: '#d69af6', advice: '#6ed8e4', shadow: '#c0e65b', target: '#e4e8e4', look: '#f2b736',
};
const speedBands = [[5, '#47d8ba'], [4, '#78adff'], [2.5, '#ffc15a'], [0, '#ff83c2']];
const materials = {
  dirt: [116, 137, 113], stone: [121, 136, 138], snow: [224, 234, 226],
  carpet: [227, 218, 190], fence: [169, 126, 82], placed: [242, 178, 76],
  bedrock: [52, 54, 61], magma: [219, 90, 44],
};
const boxFaces = [
  [[0, 1, 5, 4], [0, 0, -1], .66],
  [[2, 3, 7, 6], [0, 0, 1], .79],
  [[0, 3, 7, 4], [-1, 0, 0], .78],
  [[1, 2, 6, 5], [1, 0, 0], .65],
  [[4, 5, 6, 7], [0, 1, 0], 1],
];
const gateStates = {
  放下: 'pending', 临时门: 'pending', 到达: 'passed', 穿过: 'passed',
  被取代: 'superseded', 意外: 'retired', 偏离: 'retired',
};

const clamp = (value, min, max) => Math.min(max, Math.max(min, value));
const raised = ([x, y, z], height) => [x, y + height, z];
const cellKey = (x, y, z) => [x, y, z].join(',');
const mix = (a, b, fraction) => a.map((value, i) => value * (1 - fraction) + b[i] * fraction);
const rgb = (color, brightness) => 'rgb(' + color.map(value => Math.round(clamp(value * brightness, 0, 255))).join(',') + ')';

function framePosition(frame, geometry) {
  if (!geometry.projected) return frame.spatial?.p;
  if (!frame.b) return null;
  return [frame.b[0], geometry.base, frame.b[1]];
}

function terrainYBounds(geometry) {
  let minY = Infinity, maxY = -Infinity;
  for (const tile of geometry.terrain ?? []) {
    const y = tile[1];
    if (Number.isFinite(y)) {
      if (y < minY) minY = y;
      if (y > maxY) maxY = y;
    }
  }
  for (const tile of geometry.seen_tiles ?? []) {
    const y = tile[1];
    if (Number.isFinite(y)) {
      if (y < minY) minY = y;
      if (y > maxY) maxY = y;
    }
  }
  if (!Number.isFinite(minY) || !Number.isFinite(maxY)) {
    const base = Math.floor(geometry.base ?? 64);
    return [base - 1, base + 4];
  }
  return [Math.floor(minY), Math.ceil(maxY)];
}

function sceneBounds(geometry, frames) {
  let minX = Infinity, maxX = -Infinity, minZ = Infinity, maxZ = -Infinity;
  function include(point, size = 0) {
    if (!point) return;
    const [x, , z] = point;
    minX = Math.min(minX, x);
    maxX = Math.max(maxX, x + size);
    minZ = Math.min(minZ, z);
    maxZ = Math.max(maxZ, z + size);
  }
  include(geometry.start);
  include(geometry.goal);
  for (const tile of geometry.terrain) include(tile, 1);
  for (const frame of frames) include(framePosition(frame, geometry));
  return [minX, Math.max(maxX, minX + 1), minZ, Math.max(maxZ, minZ + 1)];
}

function headDirection(yaw, pitch) {
  const horizontal = Math.cos(pitch);
  return [-Math.sin(yaw) * horizontal, -Math.sin(pitch), Math.cos(yaw) * horizontal];
}

function handoffDirection(frame) {
  const { p, handoff, yaw } = frame;
  if (p) {
    const dx = p[0] - handoff[0], dz = p[2] - handoff[2];
    const distance = Math.hypot(dx, dz);
    if (distance > .001) return [dx / distance, dz / distance];
  }
  return Number.isFinite(yaw) ? [-Math.sin(yaw), Math.cos(yaw)] : null;
}

function projectedHandoff(frame, geometry, previous) {
  if (!frame.ev?.some(event => event.kind === 'handover')) return null;
  const p = framePosition(frame, geometry);
  if (!p) return null;
  // The legacy replay groups handovers within 0.3 blocks of the first marker.
  for (const handoff of previous) {
    if (Math.hypot(handoff.p[0] - p[0], handoff.p[2] - p[2]) <= .3) return null;
  }
  const yaw = frame.move_yaw ?? frame.yaw;
  const direction = Number.isFinite(yaw) ? [Math.cos(yaw), Math.sin(yaw)] : null;
  return { p, direction };
}

// Store only inverse changes for the visited prefix. Reversing a frame replays
// its changes in reverse order, including repeated writes to the same air cell.
function replayHistory(scene) {
  const geometry = scene.spatial;
  const tiles = new Map(), air = new Map(), gates = new Map(), handoffs = new Map();
  const mined = new Set();
  const inverses = [];
  let position = -1;

  function assign(collection, key, value) {
    if (value === undefined) collection.delete(key);
    else if (collection instanceof Set) collection.add(key);
    else collection.set(key, value);
  }

  function at(index) {
    while (position < index) {
      const record = scene.frames[++position], frame = record.spatial ?? {};
      const operations = [];
      function change(collection, key, value) {
        const previous = collection instanceof Set ? collection.has(key) || undefined : collection.get(key);
        if (previous === value) return;
        operations.push([collection, key, previous]);
        assign(collection, key, value);
      }
      for (const [key, added] of frame.delta ?? []) {
        change(tiles, key, added ? geometry.seen_tiles[key] : undefined);
      }
      inverses.push(operations);
      if (geometry.projected) {
        const handoff = projectedHandoff(record, geometry, handoffs.values());
        if (handoff) change(handoffs, position, handoff);
        continue;
      }
      for (const [x, y, z, added] of frame.air_delta ?? []) {
        change(air, cellKey(x, y, z), added ? [x, y, z] : undefined);
      }
      for (const [x, y, z, added] of frame.mined_delta ?? []) {
        change(mined, cellKey(x, y, z), added ? true : undefined);
      }
      for (const event of frame.gates ?? []) {
        const id = String(event.id), prior = gates.get(id);
        const p = event.p ?? prior?.p;
        if (!p) continue;
        change(gates, id, {
          id, p, direction: event.direction ?? prior?.direction, widths: event.widths ?? prior?.widths,
          status: gateStates[event.state] ?? prior?.status ?? 'pending',
        });
      }
      if (frame.handoff) change(handoffs, position, { p: frame.handoff, direction: handoffDirection(frame) });
    }
    while (position > index) {
      const operations = inverses.pop();
      for (let i = operations.length - 1; i >= 0; i--) assign(...operations[i]);
      position--;
    }
  }

  return { tiles, air, mined, gates, handoffs, at };
}

function makeProjection(camera, aim, width, height, now) {
  const cosYaw = Math.cos(camera.yaw), sinYaw = Math.sin(camera.yaw);
  const cosPitch = Math.cos(camera.pitch), sinPitch = Math.sin(camera.pitch);
  const [ax, ay, az] = aim;
  const forward = [sinYaw * cosPitch, sinPitch, cosYaw * cosPitch];
  const progress = camera.turnStartedAt === null ? 0 : clamp((now - camera.turnStartedAt) / 150, 0, 1);
  const inverseDistance = (1 - (1 - progress) ** 3) / camera.distance;
  const scale = Math.min(Math.max(1, width - 52) / camera.fitWidth,
    Math.max(1, height - 105) / camera.fitHeight) * camera.zoom;

  function rotate(x, y, z) {
    const depth = x * sinYaw + z * cosYaw;
    return [x * cosYaw - z * sinYaw, depth * sinPitch - y * cosPitch, depth * cosPitch + y * sinPitch];
  }

  function project([x, y, z]) {
    const [u, v, depth] = rotate(x - ax, y - ay, z - az);
    const depthScale = scale / (1 - depth * inverseDistance);
    return [width * .5 + u * depthScale, height * .53 + v * depthScale, depth];
  }

  function visible([nx, ny, nz], x, y, z) {
    return nx * (forward[0] + (ax - x) * inverseDistance) + ny * (forward[1] + (ay - y) * inverseDistance) +
      nz * (forward[2] + (az - z) * inverseDistance) >= .001;
  }

  return { rotate, project, visible, progress, scale, cosPitch };
}

function collectBox(faces, tile, box, { project, visible }, tiles, status) {
  const [x, y, z, kind] = tile;
  const [minX, minY, minZ, maxX, maxY, maxZ] = box;
  const corners = [
    [minX, minY, minZ], [maxX, minY, minZ], [maxX, minY, maxZ], [minX, minY, maxZ],
    [minX, maxY, minZ], [maxX, maxY, minZ], [maxX, maxY, maxZ], [minX, maxY, maxZ],
  ];
  const vertices = corners.map(([u, v, w]) => project([x + u, y + v, z + w]));
  const texture = (((x * 97 + z * 67 + y * 19) % 13 + 13) % 13 - 6) * .009;
  for (const [ids, normal, light] of boxFaces) {
    const [u, v, w] = corners[ids[0]], top = normal[1] === 1;
    if (!visible(normal, x + u, y + v, z + w)) continue;
    if (kind === 'dirt') {
      const neighbor = tiles?.get(cellKey(x + normal[0], y + normal[1], z + normal[2]));
      if (!top && neighbor) continue;
      if (top && neighbor?.[3] === 'snow' && neighbor[5].length) continue;
    }
    const points = ids.map(i => vertices[i]), unknown = status === 'unknown';
    let color = unknown ? [48, 58, 65] : materials[kind] ?? materials.stone;
    if (!unknown) {
      if (kind === 'snow') color = mix(color, [172, 203, 226], clamp((maxY - .125) * 1.1, 0, .58));
      if (kind === 'stone' && maxY < .99) color = mix(color, [202, 212, 206], .55);
      if (kind === 'dirt' && !top) color = mix(color, [126, 91, 60], .76);
      if (status === 'observed') color = mix(color, [153, 236, 255], .5);
    }
    const hatch = unknown && top ? [x, y + maxY, z, minX, minZ, maxX, maxZ] : null;
    faces.push({
      points, top, kind, hatch, texture, depth: points.reduce((sum, p) => sum + p[2], 0) / 4,
      fill: rgb(color, light + texture),
      edge: unknown ? '#4f606a' : kind === 'placed' ? '#ffe29e' : rgb(color, light * (status === 'observed' ? .82 : .76)),
    });
  }
}

function painter(ctx) {
  function line(points, color, width = 1, dash = []) {
    if (points.length < 2) return;
    ctx.beginPath();
    ctx.moveTo(points[0][0], points[0][1]);
    for (let i = 1; i < points.length; i++) ctx.lineTo(points[i][0], points[i][1]);
    ctx.strokeStyle = color;
    ctx.lineWidth = width;
    ctx.lineJoin = 'round';
    ctx.lineCap = 'round';
    ctx.setLineDash(dash);
    ctx.stroke();
    ctx.setLineDash([]);
  }

  function face(points, fill, edge, width) {
    ctx.beginPath();
    ctx.moveTo(points[0][0], points[0][1]);
    for (let i = 1; i < points.length; i++) ctx.lineTo(points[i][0], points[i][1]);
    ctx.closePath();
    ctx.fillStyle = fill;
    ctx.fill();
    if (edge) {
      ctx.strokeStyle = edge;
      ctx.lineWidth = width;
      ctx.stroke();
    }
  }

  function dot([x, y], radius, color) {
    ctx.beginPath();
    ctx.arc(x, y, radius, 0, 2 * Math.PI);
    ctx.fillStyle = color;
    ctx.fill();
  }

  function ring([x, y], radius, color, width, dash = []) {
    ctx.beginPath();
    ctx.arc(x, y, radius, 0, 2 * Math.PI);
    ctx.strokeStyle = color;
    ctx.lineWidth = width;
    ctx.setLineDash(dash);
    ctx.stroke();
    ctx.setLineDash([]);
  }

  function cross([x, y], size, color, diagonal = false) {
    const offset = diagonal ? size : 0;
    const across = [[x - size, y - offset], [x + size, y + offset]];
    const down = [[x + offset, y - size], [x - offset, y + size]];
    line(across, '#20202a', 3.4);
    line(down, '#20202a', 3.4);
    line(across, color, 1.8);
    line(down, color, 1.8);
  }

  return { line, face, dot, ring, cross };
}

function visionCone(frame, vision) {
  const { yaw, pitch, eye_height: height } = frame;
  const { horizontal, vertical, range } = vision;
  if (![yaw, pitch, height, horizontal, vertical, range].every(Number.isFinite) ||
    height <= 0 || range <= 0 || horizontal <= 0 || horizontal >= 180 || vertical <= 0 || vertical >= 180) return null;
  const eye = raised(frame.p, height), forward = headDirection(yaw, pitch);
  const across = [Math.cos(yaw), 0, Math.sin(yaw)];
  const up = [-Math.sin(yaw) * Math.sin(pitch), Math.cos(pitch), Math.cos(yaw) * Math.sin(pitch)];
  const horizontalSpread = Math.tan(horizontal * Math.PI / 360), verticalSpread = Math.tan(vertical * Math.PI / 360);
  const rim = Array.from({ length: 48 }, (_, i) => {
    const angle = i * Math.PI / 24;
    const h = horizontalSpread * Math.cos(angle), v = verticalSpread * Math.sin(angle);
    const ray = forward.map((value, axis) => value + across[axis] * h + up[axis] * v);
    const scale = range / Math.hypot(...ray);
    return eye.map((value, axis) => value + ray[axis] * scale);
  });
  return { eye, rim };
}

function drawVision(ctx, line, frame, vision, project) {
  const cone = visionCone(frame, vision);
  if (!cone) return;
  const eye = project(cone.eye), rim = cone.rim.map(project);
  const sides = rim.map((point, i) => {
    const next = rim[(i + 1) % rim.length];
    return (point[0] - eye[0]) * (next[1] - eye[1]) >= (point[1] - eye[1]) * (next[0] - eye[0]);
  });
  ctx.beginPath();
  // A uniform winding fills overlapping projected faces only once.
  for (let i = 0; i < rim.length; i++) {
    const a = rim[i], b = rim[(i + 1) % rim.length];
    const [first, second] = sides[i] ? [a, b] : [b, a];
    ctx.moveTo(eye[0], eye[1]);
    ctx.lineTo(first[0], first[1]);
    ctx.lineTo(second[0], second[1]);
    ctx.closePath();
  }
  ctx.fillStyle = '#f2b7360c';
  ctx.fill();
  line([...rim, rim[0]], '#f2b73654', .9);
  for (let i = 0; i < rim.length; i++) {
    if (sides[i] !== sides[(i + rim.length - 1) % rim.length]) line([eye, rim[i]], '#f2b73662', .9);
  }
}

function drawTerrain(ctx, paint, geometry, history, frame, layers, projection, maxSliceY) {
  const { project, scale } = projection;
  const tiles = new Map(), remembered = new Set(), observed = new Set();
  const visibleY = tile => tile[1] <= maxSliceY;
  if (layers.truth) {
    for (const tile of geometry.terrain) {
      const key = cellKey(...tile);
      if (visibleY(tile) && !history.mined.has(key)) tiles.set(key, tile);
    }
  }
  if (layers.known) {
    for (const tile of history.tiles.values()) {
      if (!visibleY(tile)) continue;
      const key = cellKey(...tile);
      tiles.set(key, tile);
      remembered.add(key);
    }
  }
  if (!geometry.projected && layers.seen) {
    for (const id of frame.seen ?? []) {
      const tile = geometry.seen_tiles[id];
      if (!tile || !visibleY(tile)) continue;
      const key = cellKey(...tile);
      tiles.set(key, tile);
      observed.add(key);
    }
  }
  const faces = [], covers = [];
  for (const [key, tile] of tiles) {
    const [x, y, z, kind, , boxes] = tile;
    const status = observed.has(key) ? 'observed' : remembered.has(key) || !layers.known ? 'regular' : 'unknown';
    if (kind === 'snow' && !boxes.length) covers.push({ point: project([x + .5, y + .015, z + .5]), status });
    for (const box of boxes) collectBox(faces, tile, box, projection, tiles, status);
  }
  for (const { points, top, texture, kind, hatch, fill, edge } of faces.sort((a, b) => a.depth - b.depth)) {
    paint.face(points, fill, edge, .72);
    if (hatch && scale > 6) {
      const [x, y, z, minX, minZ, maxX, maxZ] = hatch;
      ctx.beginPath();
      for (const offset of [.45, 1, 1.55]) {
        const start = Math.max(minX, offset - maxZ), end = Math.min(maxX, offset - minZ);
        if (end <= start) continue;
        const a = project([x + start, y, z + offset - start]), b = project([x + end, y, z + offset - end]);
        ctx.moveTo(a[0], a[1]);
        ctx.lineTo(b[0], b[1]);
      }
      ctx.strokeStyle = '#657e8a9c';
      ctx.lineWidth = .85;
      ctx.stroke();
    } else if (top && scale > 10) {
      const [p, a, , b] = points;
      ctx.fillStyle = kind === 'dirt' ? '#e1c79e2c' : '#5d777926';
      for (let i = 0; i < 3; i++) {
        const u = .22 + i * .22 + texture, v = .35 + ((i * 19 + texture * 63) % 13) / 33;
        ctx.fillRect(p[0] + (a[0] - p[0]) * u + (b[0] - p[0]) * v,
          p[1] + (a[1] - p[1]) * u + (b[1] - p[1]) * v, 1.2, 1);
      }
    }
  }
  for (const { point, status } of covers) {
    ctx.beginPath();
    ctx.ellipse(point[0], point[1], scale * .18, scale * .08, 0, 0, 2 * Math.PI);
    ctx.strokeStyle = status === 'observed' ? '#b4f6ffd9' : status === 'unknown' ? '#657e8ab5' : '#d5f2ec86';
    ctx.lineWidth = status === 'observed' ? 1.2 : .8;
    ctx.stroke();
  }
  if (layers.truth || layers.known || layers.seen) {
    for (const key of history.mined) {
      const [x, y, z] = key.split(',').map(Number);
      if (y > maxSliceY) continue;
      const corners = [[x, z], [x + 1, z], [x + 1, z + 1], [x, z + 1]];
      const bottom = corners.map(([u, v]) => project([u, y, v]));
      const top = corners.map(([u, v]) => project([u, y + 1, v]));
      const stroke = '#ef6c57a6', dash = [3, 3];
      paint.line([...bottom, bottom[0]], stroke, 1, dash);
      paint.line([...top, top[0]], stroke, 1, dash);
      for (let i = 0; i < corners.length; i++) paint.line([bottom[i], top[i]], stroke, 1, dash);
    }
  }
}

function drawAir(ctx, history, frame, layers, project, width, height, maxSliceY) {
  const observed = (layers.seen ? frame.air ?? [] : []).filter(cell => cell[1] <= maxSliceY);
  const observedKeys = new Set(observed.map(cell => cellKey(...cell)));
  function mark(cells, color, fill) {
    ctx.beginPath();
    for (const [x, y, z] of cells) {
      const [px, py] = project([x + .5, y + .5, z + .5]);
      if (px < 0 || px > width || py < 0 || py > height) continue;
      const corners = [[.34, .34], [.66, .34], [.66, .66], [.34, .66]]
        .map(([u, v]) => project([x + u, y + .5, z + v]));
      ctx.moveTo(corners[0][0], corners[0][1]);
      for (const [u, v] of corners.slice(1)) ctx.lineTo(u, v);
      ctx.closePath();
    }
    if (fill) {
      ctx.fillStyle = fill;
      ctx.fill();
    }
    ctx.strokeStyle = color;
    ctx.lineWidth = .8;
    ctx.stroke();
  }
  if (layers.known) {
    mark([...history.air.values()].filter(cell => cell[1] <= maxSliceY && !observedKeys.has(cellKey(...cell))), '#a486d54d');
  }
  mark(observed, '#7cc7e477', '#7cc7e429');
}

function drawRoutes(line, scene, frame, spatial, layers, project) {
  const planeY = scene.spatial.base + .045;
  const onPlane = ([x, z]) => project([x, planeY, z]);
  const route = scene.routes?.[frame.route];
  if (layers.route && route) {
    line((route.opt ?? []).map(onPlane), ink.optimistic, 1.6, [5, 4]);
    line((route.known ?? []).map(onPlane), ink.suggestion, 2.2);
  }
  if (layers.straightened) {
    for (const section of route?.straightened ?? []) line(section.map(onPlane), ink.straightened, 2.4, [7, 3]);
  }
  if (layers.advice && frame.advice) line(frame.advice.map(onPlane), ink.advice, 2, [4, 3]);
  if (layers.nav) {
    const points = spatial.nav?.map(p => project(raised(p, .15))) ?? (scene.navs?.[frame.nav] ?? []).map(onPlane);
    line(points, ink.nav, 2, [4, 5]);
  }
  if (layers.shadow && route?.shadow) {
    line((route.shadow.route ?? []).map(onPlane), ink.shadow, 2.1, [6, 5]);
    for (const { start, end } of route.shadow.legs ?? []) line([onPlane(start), onPlane(end)], ink.shadow, 3.1);
  }
}

function drawTrail(paint, scene, index, colored, project) {
  const { frames, spatial: geometry } = scene;
  const path = [], pauses = [];
  let zeroRun = 0, previous = null;
  for (let i = 0; i <= index; i++) {
    const frame = frames[i], p = framePosition(frame, geometry);
    if (!p) {
      if (!colored) paint.line(path, ink.body, 2.5);
      path.length = 0;
      zeroRun = 0;
      previous = null;
      continue;
    }
    const point = project(raised(p, .075));
    if (!colored) {
      path.push(point);
      continue;
    }
    const spatialSpeed = frame.spatial?.speed, speed = spatialSpeed === undefined ? frame.v : spatialSpeed;
    if (previous) {
      const band = Number.isFinite(speed) ? speedBands.find(([minimum]) => speed >= minimum) : null;
      paint.line([previous, point], band?.[1] ?? ink.body, 2.5);
    }
    if (frame.t !== frames[i - 1]?.t + 1) zeroRun = 0;
    zeroRun = speed === 0 ? zeroRun + 1 : 0;
    if (zeroRun === 2) pauses.push(previous);
    previous = point;
  }
  if (!colored) paint.line(path, ink.body, 2.5);
  for (const point of pauses) paint.dot(point, 2.2, '#edf6f2');
}

function drawCheckpoints(paint, scene, frame, spatial, history, layers, project) {
  const { line, dot, ring, cross } = paint;
  const planar = Array.isArray(frame.cps) ? frame.cps : scene.checkpoint_snapshots?.[frame.cps] ?? [];
  const checkpoints = [...history.gates.values()];
  for (const checkpoint of planar) {
    const id = String(checkpoint.id);
    if (checkpoint.op || checkpoint.final || history.gates.has(id)) continue;
    checkpoints.push({
      id, p: [checkpoint.x, scene.spatial.base, checkpoint.z], endpoints: checkpoint.g, status: checkpoint.s,
    });
  }
  const active = spatial.active_gate === undefined ? frame.handed : spatial.active_gate;
  for (const gate of checkpoints) {
    if (gate.status === 'retired') continue;
    const [x, y, z] = gate.p, height = y + .05;
    const current = gate.id === String(active) && gate.status !== 'passed' && gate.status !== 'superseded';
    if (layers.gates && gate.status !== 'superseded' && gate.status !== 'candidate') {
      let endpoints = null;
      if (gate.direction && gate.widths) {
        const [dx, dz] = gate.direction;
        endpoints = gate.widths.map(width => [x - dz * width, height, z + dx * width]);
      } else if (gate.endpoints) {
        const [x1, z1, x2, z2] = gate.endpoints;
        endpoints = [[x1, height, z1], [x2, height, z2]];
      }
      if (endpoints) {
        const [left, right] = endpoints;
        if (gate.status === 'passed') {
          line([project(left), project(right)], ink.gate + '66', 1, [3, 3]);
        } else if (scene.spatial.projected) {
          line([project(left), project(right)], current ? ink.gate : ink.gate + '99', current ? 2.3 : 1.4);
        } else {
          const color = current ? ink.gate : ink.gate + '99';
          const gateFrame = [left, raised(left, .58), raised(right, .58), right].map(project);
          line(gateFrame, '#182020d9', current ? 4.5 : 3);
          line(gateFrame, color, current ? 2.3 : 1.4);
          line([gateFrame[0], gateFrame[3]], color, 1.35, [3, 3]);
        }
      }
    }
    if (layers.checkpoints) {
      const position = project(raised(gate.p, .19));
      if (gate.status === 'superseded') {
        cross(position, 3.1, '#afa99d99', true);
      } else if (current) {
        dot(position, 7, '#202123');
        dot(position, 4.7, ink.checkpoint);
      } else {
        const passed = gate.status === 'passed';
        ring(position, 4.8, passed ? '#b9aa93bb' : '#d1b78f', 1.4, gate.status === 'candidate' ? [2, 2] : []);
      }
    }
  }
}

function drawHandoff(face, { p, direction }, project) {
  const origin = raised(p, .1), [x, y] = project(origin);
  const [tipX, tipY] = direction ? project([origin[0] + direction[0], origin[1], origin[2] + direction[1]]) : [x, y];
  const length = Math.hypot(tipX - x, tipY - y);
  if (length < .5) {
    face([[x, y - 5], [x + 5, y], [x, y + 5], [x - 5, y]], ink.handoff);
    return;
  }
  const dx = (tipX - x) / length, dy = (tipY - y) / length;
  const tailX = x - 4 * dx, tailY = y - 4 * dy;
  face([[x + 7 * dx, y + 7 * dy], [tailX - 4.5 * dy, tailY + 4.5 * dx],
    [tailX + 4.5 * dy, tailY - 4.5 * dx]], ink.handoff);
}

function drawObservations(paint, frame, spatial, planeY, layers, project) {
  const { cross, face, line } = paint;
  if (layers.target) {
    const target = spatial.target ?? (frame.tp && [frame.tp[0], planeY, frame.tp[1]]);
    if (target) {
      const [x, y] = project(target);
      for (const sx of [-1, 1]) for (const sy of [-1, 1]) {
        const corner = [x + sx * 7, y + sy * 7];
        line([[x + sx * 3, corner[1]], corner, [corner[0], y + sy * 3]], ink.target, 1.65);
      }
    }
  }
  if (layers.explore && spatial.explore) cross(project(raised(spatial.explore, .12)), 5, ink.explore);
  if (layers.explore && frame.op) {
    const { x, z, targets } = frame.op;
    const point = project([x, planeY, z]);
    for (const [tx, tz] of targets ?? []) {
      const square = [[tx, tz], [tx + 1, tz], [tx + 1, tz + 1], [tx, tz + 1], [tx, tz]];
      line(square.map(([u, v]) => project([u, planeY, v])), ink.look, 1);
      line([point, project([tx + .5, planeY, tz + .5])], ink.look + '99', 1, [3, 3]);
    }
    const [u, v] = point;
    face([[u, v - 5], [u + 5, v], [u, v + 5], [u - 5, v]], ink.look);
  }
}

function drawBody(ctx, paint, frame, projection, showLook) {
  const { project } = projection;
  const { p, yaw, pitch, eye_height: eyeHeight } = frame;
  if (p) {
    const foot = project(raised(p, .06)), head = project(raised(p, 1.8));
    const body = [];
    collectBox(body, [p[0] - .3, p[1], p[2] - .3, 'body'], [0, 0, 0, .6, 1.8, .6], projection, null);
    ctx.beginPath();
    ctx.ellipse(foot[0], foot[1], 8.5, 4.8, 0, 0, 2 * Math.PI);
    ctx.strokeStyle = ink.body;
    ctx.lineWidth = 1.5;
    ctx.stroke();
    for (const { points, top } of body.sort((a, b) => a.depth - b.depth)) {
      paint.face(points, top ? '#adffd497' : '#68e9b03d', '#8cf2bb', 1.5);
    }
    paint.dot(head, 3.2, '#e5fff1');
    if (showLook && [yaw, pitch, eyeHeight].every(Number.isFinite)) {
      const eye = raised(p, eyeHeight), direction = headDirection(yaw, pitch);
      const tip = eye.map((value, axis) => value + direction[axis] * 1.1);
      paint.line([project(eye), project(tip)], '#d8ffec', 1.45);
    }
  }
  if (showLook && frame.look) paint.cross(project(frame.look), 6, ink.look);
}

function drawProjectedBody(paint, frame, geometry, project, showLook) {
  const position = framePosition(frame, geometry);
  if (!position) return;
  const marker = raised(position, .075), point = project(marker);
  paint.dot(point, 4.3, ink.body);
  if (showLook && Number.isFinite(frame.yaw)) {
    const [x, y, z] = marker;
    const tip = [x + Math.cos(frame.yaw) * .9, y, z + Math.sin(frame.yaw) * .9];
    paint.line([point, project(tip)], '#d8ffec', 1.45);
  }
}

function drawEndpoints(paint, geometry, project) {
  if (geometry.start) paint.ring(project(raised(geometry.start, .07)), 3.7, '#94b3a9', 1.2);
  if (!geometry.goal) return;
  const goal = project(raised(geometry.goal, .07));
  const star = Array.from({ length: 10 }, (_, i) => {
    const angle = i * Math.PI / 5 - Math.PI / 2, radius = i % 2 ? 4 : 8;
    return [goal[0] + radius * Math.cos(angle), goal[1] + radius * Math.sin(angle)];
  });
  paint.dot(goal, 4, '#a8f1c6');
  paint.line([...star, star[0]], '#a8f1c6', 1.3);
}

function drawBackdrop(ctx, line, geometry, bounds, projection, width, height) {
  const background = ctx.createRadialGradient(width * .48, height * .52, 22,
    width * .48, height * .52, Math.max(width * .6, height * .8));
  background.addColorStop(0, '#27383b');
  background.addColorStop(1, '#101719');
  ctx.fillStyle = background;
  ctx.fillRect(0, 0, width, height);
  ctx.fillStyle = '#77989b24';
  for (let x = 11; x < width; x += 19) {
    for (let y = 11; y < height; y += 19) ctx.fillRect(x, y, 1, 1);
  }

  const { cosPitch, project } = projection;
  if (cosPitch <= .001) return;
  const [x0, x1, z0, z1] = bounds, gridHeight = geometry.base - 1.04;
  ctx.globalAlpha = clamp(cosPitch / .18, 0, 1);
  for (let x = x0 - 3; x <= x1 + 3; x += 2) {
    line([project([x, gridHeight, z0 - 3]), project([x, gridHeight, z1 + 3])], '#829ea222', .8);
  }
  for (let z = z0 - 3; z <= z1 + 3; z += 2) {
    line([project([x0 - 3, gridHeight, z]), project([x1 + 3, gridHeight, z])], '#829ea222', .8);
  }
  ctx.globalAlpha = 1;
}

function drawAxes(ctx, line, rotate, width) {
  const origin = [width - 42, 45];
  for (const [name, axis, color] of [
    ['X', [1, 0, 0], '#f1ad9d'], ['Y', [0, 1, 0], ink.body], ['Z', [0, 0, 1], '#94c4ec'],
  ]) {
    const [u, v] = rotate(...axis), tip = [origin[0] + u * 18, origin[1] + v * 18];
    line([origin, tip], color, 1.45);
    if (Math.hypot(u, v) * 18 > 3) {
      ctx.font = '10px Consolas';
      ctx.fillStyle = color;
      ctx.textBaseline = 'middle';
      ctx.fillText(name, tip[0] + 4, tip[1]);
    }
  }
}

export function createReplay3D(canvas, scene) {
  const geometry = scene.spatial;
  const ctx = canvas.getContext('2d'), paint = painter(ctx);
  const view = canvas.ownerDocument.defaultView;
  const [x0, x1, z0, z1] = sceneBounds(geometry, scene.frames);
  const [minY, maxY] = terrainYBounds(geometry);
  const bounds = [x0, x1, z0, z1];
  const center = [(x0 + x1) / 2, geometry.base - .3, (z0 + z1) / 2];
  const history = replayHistory(scene);
  const listenerController = new view.AbortController();
  let mode = 'orbit', camera, targeted = false, drag = null;
  let maxSliceY = maxY;
  let index = null, layers, requestedFrame = null, destroyed = false;
  canvas.dataset.sliceY = String(maxSliceY);

  function render(now) {
    const width = canvas.clientWidth, height = canvas.clientHeight;
    if (!width || !height) return;
    const dpr = Math.min(view.devicePixelRatio || 1, 2);
    const pixelWidth = Math.round(width * dpr), pixelHeight = Math.round(height * dpr);
    if (canvas.width !== pixelWidth || canvas.height !== pixelHeight) {
      canvas.width = pixelWidth;
      canvas.height = pixelHeight;
    }
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    const frame = scene.frames[index], spatial = frame.spatial ?? {};
    const aim = mode === 'follow' || targeted ? framePosition(frame, geometry) ?? center : center;
    const projection = makeProjection(camera, aim, width, height, now);
    const { project, rotate, progress } = projection;
    if (camera.turnStartedAt !== null && progress < 1) schedule();
    history.at(index);
    drawBackdrop(ctx, paint.line, geometry, bounds, projection, width, height);
    drawTerrain(ctx, paint, geometry, history, spatial, layers, projection, maxSliceY);
    if (!geometry.projected) {
      if (layers.vision && geometry.vision && spatial.p) drawVision(ctx, paint.line, spatial, geometry.vision, project);
      if (layers.air) drawAir(ctx, history, spatial, layers, project, width, height, maxSliceY);
    }
    drawRoutes(paint.line, scene, frame, spatial, layers, project);
    if (layers.trail) drawTrail(paint, scene, index, layers.speed, project);
    if (layers.checkpoints || layers.gates) drawCheckpoints(paint, scene, frame, spatial, history, layers, project);
    drawObservations(paint, frame, spatial, geometry.base + .045, layers, project);
    if (layers.handover) {
      for (const handoff of history.handoffs.values()) drawHandoff(paint.face, handoff, project);
    }
    drawEndpoints(paint, geometry, project);
    if (geometry.projected) drawProjectedBody(paint, frame, geometry, project, layers.look);
    else drawBody(ctx, paint, spatial, projection, layers.look);
    drawAxes(ctx, paint.line, rotate, width);
  }

  function schedule() {
    if (destroyed || index === null || requestedFrame !== null) return;
    requestedFrame = view.requestAnimationFrame(now => {
      requestedFrame = null;
      render(now);
    });
  }

  function cancelFrame() {
    if (requestedFrame === null) return;
    view.cancelAnimationFrame(requestedFrame);
    requestedFrame = null;
  }

  function draw(nextIndex, nextLayers) {
    if (destroyed) return;
    index = clamp(nextIndex, 0, scene.frames.length - 1);
    layers = nextLayers;
    cancelFrame();
    render(view.performance.now());
  }

  function setMode(next) {
    if (destroyed || !Object.hasOwn(presets, next)) return;
    const { yaw, pitch, zoom } = presets[next], dx = x1 - x0, dz = z1 - z0;
    const cosYaw = Math.abs(Math.cos(yaw)), sinYaw = Math.abs(Math.sin(yaw));
    const distance = Math.max(Math.hypot(dx + 6, dz + 6, 5) * 1.18,
      Math.hypot(dx, dz) / 2 + (geometry.vision?.range ?? 0) + 2);
    camera = {
      yaw, pitch, zoom, fitWidth: dx * cosYaw + dz * sinYaw,
      fitHeight: (dx * sinYaw + dz * cosYaw) * Math.sin(pitch),
      distance, turnStartedAt: null,
    };
    mode = next;
    targeted = false;
    canvas.dataset.cameraMode = mode;
    canvas.dataset.projection = 'orthographic';
    schedule();
  }

  function focus() {
    if (destroyed) return;
    targeted = true;
    camera.zoom = Math.max(1.58, camera.zoom);
    schedule();
  }

  function getYBounds() {
    return [minY, maxY];
  }

  function getSliceY() {
    return maxSliceY;
  }

  function setSliceY(nextY) {
    if (destroyed) return;
    const clamped = clamp(Math.round(Number(nextY)), minY, maxY);
    if (!Number.isFinite(clamped) || clamped === maxSliceY) return;
    maxSliceY = clamped;
    canvas.dataset.sliceY = String(maxSliceY);
    schedule();
  }

  function reset() {
    setMode(mode);
  }

  function listen(event, handler, options) {
    canvas.addEventListener(event, handler, { ...options, signal: listenerController.signal });
  }

  listen('pointerdown', event => {
    if (!event.isPrimary || event.button !== 0 || drag) return;
    drag = { id: event.pointerId, x: event.clientX, y: event.clientY };
    canvas.setPointerCapture(event.pointerId);
  });
  listen('pointermove', event => {
    if (drag?.id !== event.pointerId) return;
    const dx = event.clientX - drag.x, dy = event.clientY - drag.y;
    drag.x = event.clientX;
    drag.y = event.clientY;
    const sensitivity = Math.PI / Math.max(300, canvas.clientHeight);
    const yaw = camera.yaw - dx * sensitivity, pitch = clamp(camera.pitch + dy * sensitivity, .12, overhead);
    if (yaw === camera.yaw && pitch === camera.pitch) return;
    camera.yaw = yaw;
    camera.pitch = pitch;
    if (camera.turnStartedAt === null) {
      camera.turnStartedAt = view.performance.now();
      canvas.dataset.projection = 'perspective';
    }
    if (mode === 'top' && pitch < overhead) {
      mode = 'orbit';
      canvas.dataset.cameraMode = mode;
    }
    schedule();
  });
  for (const event of ['pointerup', 'pointercancel', 'lostpointercapture']) {
    listen(event, pointer => {
      if (drag?.id === pointer.pointerId) drag = null;
    });
  }
  listen('wheel', event => {
    event.preventDefault();
    camera.zoom = clamp(camera.zoom * Math.exp(-event.deltaY * .001), .55, 3.6);
    schedule();
  }, { passive: false });

  const resize = new view.ResizeObserver(schedule);
  resize.observe(canvas);
  setMode('orbit');

  function destroy() {
    if (destroyed) return;
    destroyed = true;
    cancelFrame();
    resize.disconnect();
    listenerController.abort();
    if (drag && canvas.hasPointerCapture(drag.id)) canvas.releasePointerCapture(drag.id);
    drag = null;
  }

  return { draw, setMode, focus, reset, destroy, getYBounds, getSliceY, setSliceY };
}
