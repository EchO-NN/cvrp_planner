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
const color = (i) => colors[i % colors.length];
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
  placing = false,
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
  result = null;
  selected = -1;
  notice('参数已修改，重新计算可更新路线');
  render();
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
  ctx.fillStyle = '#142027';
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
      ctx.fillStyle = '#2d3b40';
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
  if (result)
    result.routes.forEach((r, i) => {
      r.stops.forEach((s) => assigned.set(s.task - 1, i));
      ctx.globalAlpha = selected < 0 || selected === i ? 1 : 0.2;
      ctx.lineJoin = 'round';
      ctx.lineCap = 'round';
      line(r.path.map(screen), '#111f25', 4.5);
      line(r.path.map(screen), color(i), 2.4);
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
    marker(r.position, 'R' + i, color(i), true, selected >= 0 && selected !== i),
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
    ? '点击地图添加任务'
    : busy
      ? '正在计算'
      : result
        ? '已规划'
        : '待规划';
  $('solve').disabled = busy || finished || !tasks.length || robots.some((r) => !r.position);
  $('solve').lastElementChild.textContent = busy ? '计算中…' : result ? '重新规划' : '计算路线';
  $('export').disabled = !result || busy;
  $('submit').disabled = !result || busy || finished;
  for (const id of ['add', 'place', 'settings']) $(id).disabled = finished;
  $('add').hidden = tab !== 'tasks';
  $('editor-foot').replaceChildren();
  if (tab === 'fleet' && config.live) {
    const refresh = el('button', '', '读取实时位姿');
    refresh.disabled = finished;
    refresh.onclick = () => refreshPoses(true);
    $('editor-foot').append(refresh);
  } else
    $('editor-foot').textContent =
      tab === 'tasks' ? '选择任务可编辑坐标与需求' : '选择机器人可编辑起点与容量';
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
    const num = el('span', 'number', isRobot ? 'R' + i : two(i + 1));
    if (isRobot) num.style.background = color(i);
    const info = el('span', ''),
      qty = el('span', 'quantity', isRobot ? '容量 ' : '需求 ');
    info.append(
      el('strong', '', isRobot ? item.name : '任务 ' + two(i + 1)),
      el(
        'small',
        '',
        item.position ? item.position.map((n) => n.toFixed(2)).join(', ') + ' m' : '等候位姿',
      ),
    );
    qty.append(el('b', '', isRobot ? item.capacity : item.demand));
    row.append(num, info, qty);
    row.disabled = finished;
    row.onclick = () => (isRobot ? robotDialog(i) : taskDialog(i));
    entries.append(row);
  });
  if (!rows.length)
    entries.append(el('p', 'empty', '还没有任务点。点击 + 输入坐标，或在地图上布点。'));
  $('result-info').textContent = result
    ? '最长路线 ' + result.longest.toFixed(1) + ' m · 耗时 ' + result.elapsed.toFixed(2) + ' s'
    : '计算后显示各车的访问顺序';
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
  busy = true;
  notice('');
  render();
  try {
    const response = await api('/api/plan', draft);
    if (rev === revision) result = response;
  } catch (e) {
    notice(e.message, true);
  } finally {
    busy = false;
    render();
  }
}
function dialog(title, fields, save, remove) {
  dialogSave = save;
  $('dialog-title').textContent = title;
  $('fields').replaceChildren();
  $('confirm').textContent = '保存';
  fields.forEach((f) => {
    const label = el('label', '', f.label),
      input = document.createElement('input');
    input.name = f.name;
    input.type = 'number';
    input.required = true;
    input.step = f.step || '1';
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
function taskDialog(i, coords) {
  const adding = i === null,
    t = adding ? { position: coords || [0, 0], demand: 1 } : draft.tasks[i];
  dialog(
    adding ? '新增任务点' : '编辑任务 ' + two(i + 1),
    [
      { name: 'x', label: '世界坐标 X（m）', value: t.position[0], step: 'any' },
      { name: 'y', label: '世界坐标 Y（m）', value: t.position[1], step: 'any' },
      { name: 'd', label: '任务需求', value: t.demand, min: 1, max: 1000000 },
    ],
    ({ x, y, d }) => {
      const task = { position: [+x, +y], demand: +d };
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
}
function robotDialog(i) {
  const r = draft.robots[i];
  const fields = [{ name: 'capacity', label: '运载容量', value: r.capacity, min: 1, max: 1000000 }];
  if (!config.live) {
    fields.unshift(
      { name: 'x', label: '起点 X（m）', value: r.position?.[0] ?? '', step: 'any' },
      { name: 'y', label: '起点 Y（m）', value: r.position?.[1] ?? '', step: 'any' },
    );
  }
  dialog(r.name, fields, (v) => {
    if (!config.live) r.position = [+v.x, +v.y];
    r.capacity = +v.capacity;
    changed();
  });
}
$('dialog-form').onsubmit = (e) => {
  e.preventDefault();
  dialogSave(Object.fromEntries(new FormData(e.target)));
  $('dialog').close();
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
$('add').onclick = () => taskDialog(null);
$('solve').onclick = solve;
for (const t of ['tasks', 'fleet'])
  $(t + '-tab').onclick = () => {
    tab = t;
    render();
  };
function place(value) {
  placing = value;
  $('inspect').classList.toggle('active', !value);
  $('place').classList.toggle('active', value);
  $('inspect').setAttribute('aria-pressed', !value);
  $('place').setAttribute('aria-pressed', value);
  map.classList.toggle('placing', value);
  render();
}
$('place').onclick = () => place(true);
$('inspect').onclick = () => place(false);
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
    taskDialog(
      null,
      pxToWorld(px).map((n) => +n.toFixed(3)),
    );
    return;
  }
  const i = draft.tasks.findIndex((t) => {
    const v = screen(worldToPx(t.position));
    return Math.hypot(v[0] - p[0], v[1] - p[1]) < 12;
  });
  if (i >= 0) taskDialog(i);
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
        const routes = result.routes.map((r) => ({ ...r, path_world: r.path.map(pxToWorld) }));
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
      placing = false;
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
    data.positions.forEach((p, i) => {
      if (p) {
        draft.robots[i].position = p;
        count++;
      }
    });
    if (count) {
      changed();
      if (show) notice('已读取 ' + count + ' 台机器人位姿');
    } else if (show) notice('尚未收到位姿消息，可稍后再试');
  } catch (e) {
    notice(e.message, true);
  }
}
async function init() {
  config = await api('/api/state');
  draft = config.draft;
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
  if (config.live) await refreshPoses(false);
  if (draft.tasks.length && draft.robots.every((r) => r.position)) await solve();
}
init().catch((e) => notice('工作台载入失败：' + e.message, true));
