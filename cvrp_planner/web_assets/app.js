'use strict';
const $ = (id) => document.getElementById(id);
const icons = {
  route:
    '<circle cx="5" cy="17" r="2.5"/><circle cx="19" cy="7" r="2.5"/><path d="M5 14.5v-4a3 3 0 0 1 3-3h1m10 2v4a3 3 0 0 1-3 3h-1M9 14l6-5"/>',
  settings:
    '<path d="M4 7h7m4 0h5M4 17h3m4 0h9"/><circle cx="13" cy="7" r="2"/><circle cx="9" cy="17" r="2"/>',
  robot:
    '<rect x="4" y="7" width="16" height="12" rx="3"/><path d="M12 3v4M2 11v4m20-4v4m-14 1h8"/><path d="M8 11h1m6 0h1"/>',
  pin: '<path d="M19 10c0 5-7 11-7 11S5 15 5 10a7 7 0 0 1 14 0Z"/><circle cx="12" cy="10" r="2.4"/>',
  load: '<path d="m12 3 8 4.5v9L12 21l-8-4.5v-9zM4 7.5l8 4.5 8-4.5M12 12v9M8 5.5l8 4.5"/>',
  download: '<path d="M12 3v11m-4-4 4 4 4-4M4 15v4h16v-4"/>',
  cursor: '<path d="m5 3 13 10-7 1-3 6z"/>',
  pinplus:
    '<path d="M16 15c-2 3-5 6-5 6S4 15 4 10a7 7 0 0 1 12-5"/><circle cx="11" cy="10" r="2"/><path d="M18 7v6m-3-3h6"/>',
  plus: '<path d="M12 5v14M5 12h14"/>',
  fit: '<path d="M4 9V4h5m6 0h5v5m0 6v5h-5m-6 0H4v-5"/>',
};
function icon(name) {
  return '<svg viewBox="0 0 24 24" aria-hidden="true">' + icons[name] + '</svg>';
}
document.querySelectorAll('[data-icon]').forEach((el) => (el.innerHTML = icon(el.dataset.icon)));
document.querySelector('.brand-mark').innerHTML = icon('route');
const colors = ['#c8eb70', '#6cdbcf', '#ffb56b', '#b0a3f4', '#86baf6', '#f29cb8'];
const two = (n) => String(n).padStart(2, '0');
const fleetColors = new Map();
const color = (i) => {
  const name = draft.robots[i].name;
  if (!fleetColors.has(name)) fleetColors.set(name, colors[fleetColors.size % colors.length]);
  return fleetColors.get(name);
};
const badge = (robot, i) =>
  /^robot_(\d+)$/.test(robot.name) ? 'R' + robot.name.slice(6) : '#' + (i + 1);
const el = (tag, cls, txt) => {
  const node = document.createElement(tag);
  node.className = cls;
  if (txt !== undefined) node.textContent = txt;
  return node;
};
let config,
  draft,
  result,
  tab = 'tasks',
  placing = null,
  selected = -1,
  revision = 0,
  busy = false,
  finished = false;
let zoom = 1,
  pan = [0, 0],
  scale = 1,
  center = [0, 0],
  width = 1,
  height = 1;
let submittedYaml;
let presets = [], activePreset = null, staticPaths = null, previewError = false;
let mappedRun = null, liveFrame = '';
let pointer = null,
  dialogSave = null,
  noticeTimer;
const map = $('map'),
  ctx = map.getContext('2d'),
  image = new Image();
async function api(path, body) {
  const response = await fetch(
    path,
    body === undefined
      ? {}
      : {
          method: 'POST',
          headers: { 'Content-Type': 'application/json' },
          body: JSON.stringify(body),
        },
  );
  const data = await response.json();
  if (!response.ok) throw Error(data.error || '请求失败');
  return data;
}
function notice(message, error = false) {
  clearTimeout(noticeTimer);
  $('notice').textContent = message;
  if (!error) noticeTimer = setTimeout(() => ($('notice').textContent = ''), 3200);
}
function changed() {
  revision++;
  mappedRun = null;
  showLiveFrame('');
  staticPaths = null;
  previewError = false;
  result = null;
  selected = -1;
  notice('参数已修改，重新计算可更新路线');
  render();
}
function showLiveFrame(url) {
  if (liveFrame === url) return;
  liveFrame = url;
  const img = $('work-live-map');
  if (url) img.src = url;
  else img.removeAttribute('src');
  img.hidden = !url;
  $('map-wrap').classList.toggle('live', Boolean(url));
  updateLegend();
}
function updateLegend() {
  $('map-legend').textContent = liveFrame ? '实时 Nav2 路径与实际轨迹'
    : staticPaths ? '静态 Nav2 路径 · 按车着色' : '任务按分配车辆着色';
}
function worldToPx(p) {
  const g = config.grid,
    c = Math.cos(g.yaw),
    s = Math.sin(g.yaw),
    x = p[0] - g.origin[0],
    y = p[1] - g.origin[1];
  return [
    g.anchor[0] + (c * x + s * y) / g.resolution,
    g.anchor[1] + (s * x - c * y) / g.resolution,
  ];
}
function pxToWorld(p) {
  const g = config.grid,
    c = Math.cos(g.yaw),
    s = Math.sin(g.yaw),
    x = (p[0] - g.anchor[0]) * g.resolution,
    y = (g.anchor[1] - p[1]) * g.resolution;
  return [g.origin[0] + c * x - s * y, g.origin[1] + s * x + c * y];
}
// Rotate portrait warehouse maps so the long aisle axis fills the viewport.
function portrait() {
  return config.grid.height > config.grid.width;
}
function screen(p) {
  const g = config.grid,
    x = p[0] - g.width / 2,
    y = p[1] - g.height / 2;
  return portrait()
    ? [center[0] - y * scale, center[1] + x * scale]
    : [center[0] + x * scale, center[1] + y * scale];
}
function pixel(p) {
  const g = config.grid,
    x = (p[0] - center[0]) / scale,
    y = (p[1] - center[1]) / scale;
  return portrait() ? [g.width / 2 + y, g.height / 2 - x] : [g.width / 2 + x, g.height / 2 + y];
}
function line(points, stroke, lineWidth) {
  ctx.beginPath();
  points.forEach((p, i) => (i ? ctx.lineTo(...p) : ctx.moveTo(...p)));
  ctx.strokeStyle = stroke;
  ctx.lineWidth = lineWidth;
  ctx.stroke();
}
function draw() {
  if (!config) return;
  const g = config.grid,
    box = map.getBoundingClientRect(),
    dpr = window.devicePixelRatio || 1;
  width = box.width;
  height = box.height;
  if (!width || !height) return;
  if (map.width !== Math.round(width * dpr) || map.height !== Math.round(height * dpr)) {
    map.width = Math.round(width * dpr);
    map.height = Math.round(height * dpr);
  }
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.fillStyle = '#ffffff';
  ctx.fillRect(0, 0, width, height);
  scale =
    zoom *
    Math.min(
      (width - 54) / (portrait() ? g.height : g.width),
      (height - 64) / (portrait() ? g.width : g.height),
    );
  center = [width / 2 + pan[0], height / 2 + pan[1]];
  for (let x = 10; x < width; x += 17)
    for (let y = 10; y < height; y += 17) {
      ctx.fillStyle = '#e7eced';
      ctx.fillRect(x, y, 1, 1);
    }
  ctx.save();
  ctx.translate(...center);
  if (portrait()) ctx.rotate(Math.PI / 2);
  ctx.scale(scale, scale);
  ctx.translate(-g.width / 2, -g.height / 2);
  ctx.imageSmoothingEnabled = false;
  if (image.complete && image.naturalWidth) ctx.drawImage(image, 0, 0, g.width, g.height);
  const unit = 5 / g.resolution;
  for (let x = 0; x < g.width; x += unit)
    line(
      [
        [x, 0],
        [x, g.height],
      ],
      '#83949430',
      0.7 / scale,
    );
  for (let y = 0; y < g.height; y += unit)
    line(
      [
        [0, y],
        [g.width, y],
      ],
      '#83949430',
      0.7 / scale,
    );
  ctx.strokeStyle = '#718087';
  ctx.lineWidth = 1 / scale;
  ctx.strokeRect(0, 0, g.width, g.height);
  ctx.restore();
  const assigned = new Map();
  if (staticPaths) {
    ctx.save();
    ctx.lineJoin = ctx.lineCap = 'round';
    staticPaths.forEach((legs, i) => {
      ctx.globalAlpha = selected < 0 || selected === i ? 1 : 0.18;
      for (const leg of legs) {
        const points = leg.map(p => screen(worldToPx(p)));
        line(points, '#34434a', 4);
        line(points, color(i), 2.5);
      }
    });
    ctx.restore();
  }
  if (result)
    result.routes.forEach((r, i) => {
      r.stops.forEach((s) => assigned.set(s.task - 1, i));
    });
  ctx.globalAlpha = 1;
  function marker(world, label, shade, robot, dim) {
    if (!world) return;
    const [x, y] = screen(worldToPx(world));
    ctx.globalAlpha = dim ? 0.38 : 1;
    ctx.fillStyle = robot ? shade : '#1b2b32';
    ctx.strokeStyle = robot ? '#18212a' : shade;
    ctx.lineWidth = 1.7;
    ctx.beginPath();
    if (robot) ctx.roundRect(x - 11, y - 8, 22, 16, 3);
    else ctx.arc(x, y, 8.5, 0, Math.PI * 2);
    ctx.fill();
    ctx.stroke();
    ctx.fillStyle = robot ? '#17251f' : '#f0f5ea';
    ctx.font = 'bold 10px monospace';
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillText(label, x, y + 0.5);
  }
  draft.robots.forEach((r, i) =>
    marker(r.position, badge(r, i), color(i), true, selected >= 0 && selected !== i),
  );
  draft.tasks.forEach((t, i) =>
    marker(
      t.position,
      String(i + 1),
      assigned.has(i) ? color(assigned.get(i)) : '#dce6cf',
      false,
      selected >= 0 && selected !== assigned.get(i),
    ),
  );
  ctx.globalAlpha = 1;
}
function render() {
  const robots = draft.robots,
    tasks = draft.tasks;
  $('m-robots').textContent = two(robots.length);
  $('m-tasks').textContent = two(tasks.length);
  $('m-load').textContent = tasks.reduce((a, t) => a + t.demand, 0);
  $('m-cap').textContent = '/ ' + robots.reduce((a, r) => a + r.capacity, 0);
  $('m-distance').textContent = result ? result.total.toFixed(1) : '—';
  $('tc').textContent = tasks.length;
  $('rc').textContent = robots.length;
  $('map-status').textContent = placing
    ? placing.kind === 'task'
      ? placing.index == null
        ? '点击地图添加任务'
        : '点击地图重标任务 ' + two(placing.index + 1)
      : '点击通道标注 ' + placing.item.name + ' 的起点'
    : busy
      ? (result ? '正在生成静态 Nav2 路径' : '正在计算')
      : result
        ? (staticPaths ? '静态 Nav2 路径' : previewError ? 'Nav2 预览不可用' : '已规划')
        : '待规划';
  updateLegend();
  $('preset-choice').disabled = $('preset-new').disabled = busy || finished;
  const presetDirty = activePreset && JSON.stringify(draft) !== JSON.stringify(activePreset.draft);
  $('preset-save').disabled = busy || finished || !presetDirty;
  $('preset-status').textContent = activePreset ? (presetDirty ? '有未保存的修改' : '已保存') : '';
  $('solve').disabled =
    busy || finished || !tasks.length || !robots.length || robots.some((r) => !r.position);
  $('open-sim').disabled = busy || finished || !robots.length ||
    robots.some((r) => !r.position) || (tasks.length > 0 && !result);
  $('open-sim').lastElementChild.textContent = tasks.length ? '运行仿真' : '预览空场景';
  $('open-sim').title = tasks.length && !result ? '先计算当前任务的路线' : '';
  $('open-sim').classList.toggle('primary', Boolean(result));
  $('solve').classList.toggle('primary', !result);
  $('solve').lastElementChild.textContent = busy ? '计算中…' : result ? '重新规划' : '计算路线';
  $('export').disabled = !result || busy;
  $('submit').disabled = !result || busy || finished;
  for (const id of ['add', 'place', 'settings']) $(id).disabled = finished;
  const full = robots.length >= 32;
  $('add').disabled = finished || (tab === 'fleet' && full);
  $('add').title =
    tab === 'tasks' ? '按坐标新增任务' : full ? '最多可规划 32 台机器人' : '新增机器人';
  $('add').setAttribute('aria-label', $('add').title);
  $('place-robot').disabled = finished || (full && placing?.kind !== 'robot');
  const tool = placing?.kind === 'task' ? 'place' : placing ? 'place-robot' : 'inspect';
  for (const id of ['inspect', 'place', 'place-robot']) {
    $(id).classList.toggle('active', id === tool);
    $(id).setAttribute('aria-pressed', String(id === tool));
  }
  map.classList.toggle('placing', Boolean(placing));
  $('editor-foot').replaceChildren();
  if (tab === 'fleet' && config.live) {
    const refresh = el('button', '', '读取实时位姿');
    refresh.disabled = finished;
    refresh.onclick = () => refreshPoses(true);
    $('editor-foot').append(refresh);
  } else
    $('editor-foot').textContent =
      tab === 'tasks' ? '选择任务可编辑坐标、需求和停留时间' : '点击地图上的机器人或列表行，可修改起点与容量';
  for (const k of ['tasks', 'fleet']) {
    $(k + '-tab').classList.toggle('selected', tab === k);
    $(k + '-tab').setAttribute('aria-selected', tab === k);
  }
  const entries = $('entries');
  entries.replaceChildren();
  const rows = tab === 'tasks' ? tasks : robots;
  rows.forEach((item, i) => {
    const isRobot = tab === 'fleet',
      row = el('button', 'entry');
    const num = el('span', 'number', isRobot ? badge(item, i) : two(i + 1));
    if (isRobot) num.style.background = color(i);
    const info = el('span', ''),
      qty = el('span', 'quantity', isRobot ? '容量 ' : '需求 ');
    info.append(
      el('strong', '', isRobot ? item.name : '任务 ' + two(i + 1)),
      el(
        'small',
        '',
        item.position
          ? item.position.map((n) => n.toFixed(2)).join(', ') +
              ' m' +
              (isRobot ? '' : ' · 停留 ' + (item.dwell_seconds ?? 0) + ' s') +
              (isRobot && config.live && item.manual ? ' · 手动' : '')
          : '等候位姿',
      ),
    );
    qty.append(el('b', '', isRobot ? item.capacity : item.demand));
    row.append(num, info, qty);
    row.disabled = finished;
    row.onclick = () => {
      place(null);
      if (isRobot) robotDialog(i);
      else taskDialog(i);
    };
    entries.append(row);
  });
  if (!rows.length)
    entries.append(
      el(
        'p',
        'empty',
        tab === 'tasks'
          ? '还没有任务点。点击 + 输入坐标，或在地图上放任务点。'
          : '还没有机器人。点击「放机器人」在地图上添加第一台。',
      ),
    );
  $('result-info').textContent = result
    ? '预计全部完成 ' + result.makespan_seconds.toFixed(1) + ' s · 求解 ' + result.elapsed.toFixed(2) + ' s'
    : '计算后显示各车的访问顺序';
  $('result-info').title = result
    ? '按 ' + result.planning_speed_mps + ' m/s 估算行驶时间，再加各任务的停留时间'
    : '';
  const cards = $('routes');
  cards.replaceChildren();
  robots.forEach((r, i) => {
    const route = result?.routes[i],
      card = el('button', 'route');
    card.disabled = !result;
    card.setAttribute('aria-pressed', String(selected === i));
    card.style.setProperty('--color', color(i));
    const top = el('div', 'route-top');
    top.append(
      el('i', ''),
      el('strong', '', r.name),
      el('em', '', route ? route.distance.toFixed(1) + ' m' : '— m'),
    );
    const bottom = el('div', 'route-bottom');
    if (route?.stops.length) {
      route.stops.forEach((s, j) => {
        if (j) bottom.append(' → ');
        bottom.append(el('span', 'stop', 'T' + two(s.task)));
      });
      bottom.title = '载荷 ' + route.load + ' / ' + route.capacity;
    } else bottom.textContent = result ? '待命' : '待规划';
    card.append(top, bottom);
    if (route) {
      card.append(el('div', 'route-time', '预计 ' + route.estimated_seconds.toFixed(1) +
        ' s · 其中停留 ' + Number(route.dwell_seconds.toFixed(3)) + ' s'));
      const load = el('div', 'route-load');
      const meter = document.createElement('progress');
      meter.max = route.capacity;
      meter.value = route.load;
      meter.setAttribute('aria-label', '已分配载荷');
      load.append(meter, el('span', '', '载荷 ' + route.load + ' / ' + route.capacity));
      card.append(load);
    }
    card.onclick = () => {
      selected = selected === i ? -1 : i;
      render();
    };
    cards.append(card);
  });
  draw();
}
async function solve() {
  if (busy || finished) return;
  const rev = revision;
  mappedRun = null;
  showLiveFrame('');
  staticPaths = null;
  previewError = false;
  result = null;
  placing = null;
  busy = true;
  notice('');
  render();
  try {
    const response = await api('/api/plan', draft);
    if (rev !== revision) return;
    result = response;
    render();
    const preview = await api('/api/nav2-preview', draft);
    if (rev === revision) staticPaths = preview.paths;
  } catch (e) {
    if (rev === revision) {
      previewError = Boolean(result);
      notice(e.message, true);
    }
  } finally {
    busy = false;
    render();
  }
}
function dialog(title, fields, save, remove) {
  dialogSave = save;
  $('dialog-title').textContent = title;
  $('fields').replaceChildren();
  $('location-tools').hidden = true;
  $('use-live').hidden = true;
  $('dialog-error').textContent = '';
  $('remove').textContent = '删除任务';
  $('confirm').textContent = '保存';
  fields.forEach((f) => {
    const label = el('label', '', f.label),
      input = document.createElement('input');
    input.name = f.name;
    input.type = f.type || 'number';
    input.required = true;
    if (input.type === 'number') input.step = f.step || '1';
    if (f.min !== undefined) input.min = f.min;
    if (f.max !== undefined) input.max = f.max;
    input.value = f.value;
    label.append(input);
    $('fields').append(label);
  });
  $('remove').hidden = !remove;
  $('remove').onclick = () => {
    remove();
    $('dialog').close();
  };
  $('dialog').showModal();
}
function enableMapPick(kind, index, values) {
  $('location-tools').hidden = false;
  $('pick-position').onclick = () => {
    const item = values(Object.fromEntries(new FormData($('dialog-form'))));
    $('dialog').close();
    place({ kind, index, item });
    map.scrollIntoView({ block: 'nearest' });
  };
}
function checkPosition(kind, position) {
  return api('/api/check-position', { kind, position, inflation: draft.inflation });
}
function newTask() {
  return { position: null, demand: 1, dwell_seconds: 3 };
}
function taskDialog(i, t = i === null ? newTask() : draft.tasks[i]) {
  const adding = i === null;
  const values = ({ x, y, d, dwell }) => ({
    position: [+x, +y], demand: d === '' ? '' : +d, dwell_seconds: dwell === '' ? '' : +dwell,
  });
  dialog(
    adding ? '新增任务点' : '编辑任务 ' + two(i + 1),
    [
      { name: 'x', label: '世界坐标 X（m）', value: t.position?.[0] ?? '', step: 'any' },
      { name: 'y', label: '世界坐标 Y（m）', value: t.position?.[1] ?? '', step: 'any' },
      { name: 'd', label: '任务需求', value: t.demand, min: 1, max: 1000000 },
      { name: 'dwell', label: '到点停留时间（秒）', value: t.dwell_seconds ?? 0, min: 0, max: 86400, step: 'any' },
    ],
    async (v) => {
      const task = values(v);
      await checkPosition('task', task.position);
      if (adding) draft.tasks.push(task);
      else draft.tasks[i] = task;
      changed();
    },
    adding
      ? null
      : () => {
          draft.tasks.splice(i, 1);
          changed();
        },
  );
  enableMapPick('task', i, values);
}
function newRobot() {
  let id = 0;
  while (draft.robots.some((r) => r.name === 'robot_' + id)) id++;
  return { name: 'robot_' + id, position: null, capacity: 20, manual: true };
}
function robotDialog(i, robot = i === null ? newRobot() : draft.robots[i]) {
  const adding = i === null;
  const fields = [
    { name: 'x', label: '起点 X（m）', value: robot.position?.[0] ?? '', step: 'any' },
    { name: 'y', label: '起点 Y（m）', value: robot.position?.[1] ?? '', step: 'any' },
    { name: 'capacity', label: '运载容量', value: robot.capacity, min: 1, max: 1000000 },
  ];
  if (adding)
    fields.unshift({ name: 'name', label: '机器人名称', type: 'text', value: robot.name });
  function values(v) {
    const position = [v.x, v.y].every((s) => s !== '' && Number.isFinite(+s)) ? [+v.x, +v.y] : null;
    return {
      name: adding ? v.name.trim() : robot.name,
      position,
      capacity: v.capacity === '' ? '' : +v.capacity,
      manual: Boolean(
        robot.manual || (position && position.some((n, k) => n !== robot.position?.[k])),
      ),
    };
  }
  dialog(
    adding ? '新增机器人' : robot.name,
    fields,
    async (v) => {
      const edited = values(v);
      if (adding && draft.robots.some((r) => r.name === edited.name))
        throw Error('机器人名称已存在');
      if (
        adding &&
        !config.draft.robots.some((r) => r.name === edited.name) &&
        !/^[a-zA-Z_][a-zA-Z_0-9]*(\/[a-zA-Z_][a-zA-Z_0-9]*)*$/.test(edited.name)
      )
        throw Error('名称需使用 ROS 命名空间，如 robot_4');
      await checkPosition('robot', edited.position);
      if (adding) draft.robots.push(edited);
      else draft.robots[i] = edited;
      changed();
    },
    adding
      ? null
      : () => {
          draft.robots.splice(i, 1);
          changed();
        },
  );
  $('remove').textContent = '移除机器人';
  enableMapPick('robot', i, values);
  $('use-live').hidden =
    !config.live || adding || !config.draft.robots.some((r) => r.name === robot.name);
  $('use-live').onclick = async () => {
    try {
      const p = (await api('/api/poses')).by_name[robot.name];
      if (!p) throw Error('尚未收到这台机器人的实时位姿');
      robot = { ...robot, position: p, manual: false };
      const inputs = $('dialog-form').elements;
      inputs.x.value = p[0];
      inputs.y.value = p[1];
      $('dialog-error').textContent = '';
    } catch (e) {
      $('dialog-error').textContent = e.message;
    }
  };
}
$('dialog-form').onsubmit = async (e) => {
  e.preventDefault();
  const form = e.target;
  if (form.inert) return;
  const data = Object.fromEntries(new FormData(form));
  form.inert = true;
  try {
    await dialogSave(data);
    $('dialog').close();
  } catch (err) {
    $('dialog-error').textContent = err.message;
  } finally {
    form.inert = false;
  }
};
$('dialog').oncancel = (e) => {
  if ($('dialog-form').inert) e.preventDefault();
};
$('close').onclick = $('cancel').onclick = () => $('dialog').close();
$('settings').onclick = () => {
  if (!draft) return;
  dialog(
    '规划设置',
    [
      { name: 'seconds', label: '求解时限（秒）', value: draft.seconds, min: 1, max: 120 },
      { name: 'inflation', label: '膨胀核直径（像素）', value: draft.inflation, min: 1, max: 101 },
    ],
    (v) => {
      draft.seconds = +v.seconds;
      draft.inflation = +v.inflation;
      changed();
    },
  );
};
$('add').onclick = () => {
  place(null);
  if (tab === 'fleet') robotDialog(null);
  else taskDialog(null);
};
$('solve').onclick = solve;
for (const t of ['tasks', 'fleet'])
  $(t + '-tab').onclick = () => {
    tab = t;
    place(null);
  };
function place(value) {
  if (value) {
    mappedRun = null;
    showLiveFrame('');
  }
  placing = value;
  if (value) tab = value.kind === 'robot' ? 'fleet' : 'tasks';
  render();
}
$('place').onclick = () => place({ kind: 'task', index: null, item: newTask(), repeat: true });
$('place-robot').onclick = () => {
  if (placing?.kind === 'robot') place(null);
  else place({ kind: 'robot', index: null, item: newRobot() });
};
$('inspect').onclick = () => place(null);
document.addEventListener('keydown', (e) => {
  if (e.key === 'Escape' && placing && !$('dialog').open) place(null);
});
function point(e) {
  const r = map.getBoundingClientRect();
  return [e.clientX - r.left, e.clientY - r.top];
}
function zoomAt(factor, p) {
  const next = Math.min(6, Math.max(0.6, zoom * factor)),
    ratio = next / zoom;
  pan = [
    p[0] - (p[0] - center[0]) * ratio - width / 2,
    p[1] - (p[1] - center[1]) * ratio - height / 2,
  ];
  zoom = next;
  draw();
}
$('zoomin').onclick = () => zoomAt(1.25, [width / 2, height / 2]);
$('zoomout').onclick = () => zoomAt(0.8, [width / 2, height / 2]);
$('fit').onclick = () => {
  zoom = 1;
  pan = [0, 0];
  draw();
};
map.onwheel = (e) => {
  e.preventDefault();
  zoomAt(e.deltaY < 0 ? 1.12 : 1 / 1.12, point(e));
};
map.onpointerdown = (e) => {
  if (e.button !== 0 || !config) return;
  map.setPointerCapture(e.pointerId);
  pointer = { start: point(e), pan: [...pan], moved: false };
};
map.onpointermove = (e) => {
  if (!config) return;
  const p = point(e),
    w = pxToWorld(pixel(p));
  $('coordinates').textContent = 'X ' + w[0].toFixed(2) + '  Y ' + w[1].toFixed(2) + ' m';
  if (pointer) {
    const dx = p[0] - pointer.start[0],
      dy = p[1] - pointer.start[1];
    if (Math.hypot(dx, dy) > 4) pointer.moved = true;
    if (pointer.moved) {
      pan = [pointer.pan[0] + dx, pointer.pan[1] + dy];
      draw();
    }
  }
};
map.onpointercancel = () => (pointer = null);
map.onpointerup = (e) => {
  if (!pointer) return;
  const p = point(e),
    moved = pointer.moved;
  pointer = null;
  if (moved) return;
  if (finished) return;
  if (placing) {
    const px = pixel(p),
      g = config.grid;
    if (px[0] < 0 || px[1] < 0 || px[0] >= g.width || px[1] >= g.height) {
      notice('请选择地图范围内的位置');
      return;
    }
    const position = pxToWorld(px).map((n) => +n.toFixed(3));
    const { kind, index, item, repeat } = placing;
    if (!repeat) place(null);
    if (kind === 'robot') robotDialog(index, { ...item, position, manual: true });
    else taskDialog(index, { ...item, position });
    return;
  }
  const hit = (item) => {
    if (!item.position) return false;
    const v = screen(worldToPx(item.position));
    return Math.hypot(v[0] - p[0], v[1] - p[1]) < 12;
  };
  const robot = draft.robots.findIndex(hit),
    task = draft.tasks.findIndex(hit);
  if (robot >= 0 && (tab === 'fleet' || task < 0)) {
    tab = 'fleet';
    render();
    robotDialog(robot);
  } else if (task >= 0) taskDialog(task);
};
function download(name, content, type) {
  const url = URL.createObjectURL(new Blob([content], { type })),
    a = document.createElement('a');
  a.href = url;
  a.download = name;
  a.click();
  setTimeout(() => URL.revokeObjectURL(url), 1000);
}
$('export').onclick = () => {
  dialog('导出方案', [], async (values) => {
    try {
      if (values.format === 'yaml') {
        const r = submittedYaml ? { yaml: submittedYaml } : await api('/api/export', draft);
        download('mission.yaml', r.yaml, 'text/yaml');
      } else {
        const routes = result.routes.map((r, i) => ({
          ...r, path_world: r.path.map(pxToWorld), nav2_paths_world: staticPaths?.[i] ?? null,
        }));
        download(
          'cvrp-routes.json',
          JSON.stringify({ grid: config.grid, mission: draft, ...result, routes }, null, 2),
          'application/json',
        );
      }
    } catch (e) {
      notice(e.message, true);
    }
  });
  const label = el('label', '', '文件格式'),
    select = document.createElement('select');
  select.name = 'format';
  select.add(new Option('路线与任务（JSON）', 'json'));
  select.add(new Option('ROS 任务参数（YAML）', 'yaml'));
  label.append(select);
  $('fields').append(label);
  $('confirm').textContent = '下载';
};
$('submit').onclick = () => {
  dialog($('submit').textContent, [], async () => {
    try {
      const submitted = await api('/api/submit', draft);
      submittedYaml = submitted.yaml;
      placing = null;
      finished = true;
      render();
      notice(
        config.launch_planner
          ? '任务已交给 ROS 规划节点，执行结果见启动终端。'
          : '参数已保存到 ' + submitted.file,
        true,
      );
    } catch (e) {
      notice(e.message, true);
    }
  });
  $('fields').textContent = !config.launch_planner
    ? '保存任务参数并关闭编辑服务。'
    : config.dispatch
      ? 'ROS 将读取当前配置、重新规划并向已启动的 Nav2 发送航点。'
      : 'ROS 将重新规划并写入结果文件。';
  $('confirm').textContent = '确认提交';
};
async function refreshPoses(show) {
  try {
    const data = await api('/api/poses');
    let count = 0;
    draft.robots.forEach((r) => {
      const p = data.by_name[r.name];
      if (Array.isArray(p) && !r.manual) {
        r.position = p;
        count++;
      }
    });
    if (count) {
      changed();
      if (show) notice('已读取 ' + count + ' 台机器人位姿');
    } else if (show) notice('没有可更新的实时位姿，手动标注的起点会保留');
  } catch (e) {
    notice(e.message, true);
  }
}
function presetOptions() {
  const choice = $('preset-choice');
  choice.replaceChildren(new Option('默认草稿', ''), ...presets.map(p => new Option(p.name, p.name)));
  choice.value = activePreset?.name ?? '';
}
function selectPreset(preset) {
  activePreset = preset;
  draft = structuredClone(preset?.draft ?? config.draft);
  placing = null;
  submittedYaml = null;
  localStorage.setItem('cvrp.preset.' + config.map_key, preset?.name ?? '');
  presetOptions();
  changed();
  notice(preset ? '已载入「' + preset.name + '」' : '已载入默认草稿');
}
async function storePreset(name, contents, version) {
  const saved = await api('/api/presets', {name, draft: contents, version});
  presets = [...presets.filter(p => p.name !== saved.name), saved]
    .sort((a, b) => a.name.localeCompare(b.name));
  return saved;
}
$('preset-new').onclick = () => {
  let replacement = null;
  dialog('新建配置', [{name: 'name', label: '配置名称', type: 'text', value: ''}], async v => {
    const contents = structuredClone(draft);
    if (v.source === 'empty') contents.tasks = [];
    const existing = (await api('/api/presets')).find(p => p.name === v.name.trim());
    if (existing && (replacement?.name !== existing.name ||
        replacement.version !== existing.version || replacement.source !== v.source)) {
      replacement = {name: existing.name, version: existing.version, source: v.source};
      $('confirm').textContent = '确认覆盖';
      throw Error('已有同名配置。点击「确认覆盖」替换它，或输入新的名称。');
    }
    const saved = await storePreset(v.name, contents, existing?.version ?? null);
    selectPreset(saved);
    notice((existing ? '已更新「' : '已新建「') + saved.name + '」');
  });
  const label = el('label', '', '初始任务集'), source = document.createElement('select');
  source.name = 'source';
  source.add(new Option('复制当前任务和车队', 'copy'));
  source.add(new Option('空任务集，保留当前车队', 'empty'));
  label.append(source);
  $('fields').append(label);
  $('fields').querySelector('input').maxLength = 64;
  $('confirm').textContent = '新建';
};
$('preset-save').onclick = () => {
  if (!activePreset) return;
  dialog('覆盖保存「' + activePreset.name + '」', [], async () => {
    activePreset = await storePreset(activePreset.name, draft, activePreset.version);
    presetOptions();
    render();
    notice('配置已更新');
  });
  $('fields').textContent = '用当前任务、车队和规划设置替换这套预设。';
  $('confirm').textContent = '覆盖保存';
};
$('preset-choice').onchange = async e => {
  const name = e.target.value;
  e.target.value = activePreset?.name ?? '';
  const load = async () => {
    presets = await api('/api/presets');
    const preset = presets.find(p => p.name === name);
    if (name && !preset) throw Error('配置不存在，请重新选择');
    selectPreset(preset ?? null);
  };
  if (JSON.stringify(draft) !== JSON.stringify(activePreset?.draft ?? config.draft)) {
    dialog('切换任务配置', [], load);
    $('fields').textContent = '当前修改尚未保存。切换后会载入所选配置。';
    $('confirm').textContent = '切换配置';
  } else {
    try { await load(); } catch (err) { notice(err.message, true); }
  }
};

async function init() {
  config = await api('/api/state');
  presets = await api('/api/presets');
  activePreset = presets.find(p => p.name === localStorage.getItem('cvrp.preset.' + config.map_key));
  draft = structuredClone(activePreset?.draft ?? config.draft);
  presetOptions();
  const g = config.grid;
  $('map-info').textContent = g.name + ' · ' + g.width + ' × ' + g.height + ' px';
  $('resolution').textContent = g.resolution.toFixed(3) + ' m/px';
  $('mode').textContent = config.ros ? 'ROS 2 工作台' : '离线规划';
  $('submit').hidden = !config.ros;
  $('submit').textContent = !config.launch_planner
    ? '保存任务文件'
    : config.dispatch
      ? '提交给 Nav2'
      : '提交给 ROS';
  const northAngle = (portrait() ? 0 : -90) + (g.yaw * 180) / Math.PI;
  $('north').textContent = 'N ';
  const arrow = el('span', '', '→');
  arrow.style.display = 'inline-block';
  arrow.style.transform = 'rotate(' + northAngle + 'deg)';
  $('north').append(arrow);
  image.onload = draw;
  image.src = '/map.png';
  new ResizeObserver(draw).observe(map);
  render();
  if (config.live && !activePreset) await refreshPoses(false);
}
init().catch((e) => notice('工作台载入失败：' + e.message, true));
