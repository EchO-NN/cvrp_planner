'use strict';
function readPreference(key) {
  try { return localStorage.getItem(key); } catch { return null; }
}
function savePreference(key, value) {
  try { localStorage.setItem(key, value); } catch { /* Storage may be disabled. */ }
}
function supportedLanguage(value) {
  if (value === 'en') return 'en';
  if (value === 'zh-CN' || value === 'zh') return 'zh-CN';
  return null;
}
const languageKey = 'cvrp.language';
let language = supportedLanguage(new URLSearchParams(location.search).get('lang'))
  ?? supportedLanguage(readPreference(languageKey)) ?? 'en';
const chinese = {
  'Language': '语言',
  'CVRP Planner · Warehouse missions': 'CVRP Planner · 仓库任务规划',
  'Planning workbench': '规划工作台',
  'Local planner': '本地规划',
  'Planning settings': '规划设置',
  'Workbench': '工作台',
  'Route planning': '路线规划',
  'Warehouse mission planner': '仓库任务规划',
  'Calculate routes': '计算路线',
  'Run simulation': '运行仿真',
  'Last simulation': '查看上次仿真',
  'Export plan': '导出方案',
  'Mission configuration': '任务配置',
  'Current draft': '当前草稿',
  'New configuration': '新建配置',
  'Overwrite': '覆盖保存',
  'Fleet size': '车队规模',
  'robots': '台',
  'Tasks': '任务点',
  'stops': '个',
  'Demand / capacity': '总需求 / 运力',
  'Estimated distance': '分配估算里程',
  'Route map': '路线地图',
  'Loading map…': '读取地图中…',
  'Inspect': '查看',
  'Place task': '放任务点',
  'Place robot': '放机器人',
  'Loading': '正在载入',
  'Robots': '机器人',
  'Tasks colored by robot': '任务按分配车辆着色',
  'Select a task to edit its position, demand and dwell time.': '选择任务可编辑坐标、需求和停留时间',
  'Robot assignments': '车辆分配',
  'Pick on map': '地图选点',
  'Use live pose': '使用实时位姿',
  'Delete task': '删除任务',
  'Cancel': '取消',
  'Save': '保存',
  'Warehouse simulation': '仓库仿真',
  'Preparing the scene…': '正在准备仿真场景…',
  'Start': '开始运行',
  'Camera': '视角',
  'Warehouse overview': '仓库全景',
  'The previous mission is running. End it to run the new plan.': '正在显示上一套任务。结束这次仿真后，可以运行新计算的路线。',
  'Download videos': '下载本次视频',
  'Download USD scene': '下载 USD 场景',
  'Run log': '运行日志',
  'Run current plan': '按当前方案重新运行',
  'End simulation': '结束仿真',
  'Planning overview': '规划概览',
  'Total route distance estimated during task allocation': '按任务分配时的估算路线统计',
  'Inspect the map': '查看地图',
  'Place a task on the map': '在地图上添加任务点',
  'Place a robot on the map': '在地图上新增机器人',
  'Warehouse occupancy map showing robots, tasks and planned routes': '仓库占据地图，显示机器人、任务点和规划路线',
  'Live Nav2 paths, driven tracks and robot poses': '当前仿真的实时 Nav2 路径、实际轨迹和机器人位姿',
  'Zoom in': '放大',
  'Zoom out': '缩小',
  'Fit map': '适应地图',
  'Add task by coordinates': '按坐标新增任务',
  'Close': '关闭',
  'Return to the workbench': '返回规划工作台',
  'Live Isaac Sim warehouse camera': 'Isaac Sim 仓库相机实时画面',
  'Request failed': '请求失败',
  'Mission changed. Calculate routes to update the plan.': '参数已修改，重新计算可更新路线',
  'Live Nav2 paths and driven tracks': '实时 Nav2 路径与实际轨迹',
  'Static Nav2 paths by robot': '静态 Nav2 路径 · 按车着色',
  'Click the map to place a task': '点击地图添加任务',
  'Click the map to move task {0}': '点击地图重标任务 {0}',
  'Click an aisle to place {0}': '点击通道标注 {0} 的起点',
  'Generating static Nav2 paths': '正在生成静态 Nav2 路径',
  'Calculating routes': '正在计算',
  'Static Nav2 paths': '静态 Nav2 路径',
  'Nav2 preview unavailable': 'Nav2 预览不可用',
  'Plan ready': '已规划',
  'Awaiting plan': '待规划',
  'Unsaved changes': '有未保存的修改',
  'Saved': '已保存',
  'Preview empty scene': '预览空场景',
  'Calculate the routes first': '先计算当前任务的路线',
  'Calculating…': '计算中…',
  'Recalculate routes': '重新规划',
  'A mission supports up to 32 robots': '最多可规划 32 台机器人',
  'Add robot': '新增机器人',
  'Read live poses': '读取实时位姿',
  'Select a robot to edit its start and capacity.': '点击地图上的机器人或列表行，可修改起点与容量',
  'Capacity ': '容量 ',
  'Demand ': '需求 ',
  'Task {0}': '任务 {0}',
  ' · Dwell {0} s': ' · 停留 {0} s',
  ' · Manual': ' · 手动',
  'Awaiting pose': '等候位姿',
  'Use + to enter coordinates or place a task on the map.': '还没有任务点。点击 + 输入坐标，或在地图上放任务点。',
  'Select Place robot to add the first robot on the map.': '还没有机器人。点击「放机器人」在地图上添加第一台。',
  'Estimated finish {0} s · Solver {1} s': '预计全部完成 {0} s · 求解 {1} s',
  'Calculate routes to see each robot’s stops.': '计算后显示各车的访问顺序',
  'Travel time at {0} m/s plus time spent at stops': '按 {0} m/s 估算行驶时间，再加各任务的停留时间',
  'Load {0} / {1}': '载荷 {0} / {1}',
  'Idle': '待命',
  'Estimate {0} s · Dwell {1} s': '预计 {0} s · 其中停留 {1} s',
  'Assigned load': '已分配载荷',
  'Add task': '新增任务点',
  'Edit task {0}': '编辑任务 {0}',
  'World X (m)': '世界坐标 X（m）',
  'World Y (m)': '世界坐标 Y（m）',
  'Task demand': '任务需求',
  'Dwell time (seconds)': '到点停留时间（秒）',
  'Start X (m)': '起点 X（m）',
  'Start Y (m)': '起点 Y（m）',
  'Carrying capacity': '运载容量',
  'Robot name': '机器人名称',
  'This robot name is already in use.': '机器人名称已存在',
  'Use a ROS namespace such as robot_4.': '名称需使用 ROS 命名空间，如 robot_4',
  'Remove robot': '移除机器人',
  'No live pose received for this robot yet.': '尚未收到这台机器人的实时位姿',
  'Solver time limit (seconds)': '求解时限（秒）',
  'Inflation diameter (pixels)': '膨胀核直径（像素）',
  'Choose a position inside the map.': '请选择地图范围内的位置',
  'File format': '文件格式',
  'Routes and tasks (JSON)': '路线与任务（JSON）',
  'ROS mission parameters (YAML)': 'ROS 任务参数（YAML）',
  'Download': '下载',
  'Mission submitted to ROS. See the launch terminal for results.': '任务已交给 ROS 规划节点，执行结果见启动终端。',
  'Parameters saved to {0}': '参数已保存到 {0}',
  'Save mission parameters and close the editor.': '保存任务参数并关闭编辑服务。',
  'ROS will replan this mission and send the waypoints to Nav2.': 'ROS 将读取当前配置、重新规划并向已启动的 Nav2 发送航点。',
  'ROS will replan the mission and write the results to disk.': 'ROS 将重新规划并写入结果文件。',
  'Confirm submission': '确认提交',
  'Received live poses for {0} robots.': '已读取 {0} 台机器人位姿',
  'No new live poses. The manual starts are still in use.': '没有可更新的实时位姿，手动标注的起点会保留',
  'Default draft': '默认草稿',
  'Loaded “{0}”': '已载入「{0}」',
  'Loaded default draft': '已载入默认草稿',
  'Configuration name': '配置名称',
  'Confirm overwrite': '确认覆盖',
  'This name is in use. Confirm overwrite or enter a new name.': '已有同名配置。点击「确认覆盖」替换它，或输入新的名称。',
  'Updated “{0}”': '已更新「{0}」',
  'Created “{0}”': '已新建「{0}」',
  'Initial tasks': '初始任务集',
  'Copy current tasks and fleet': '复制当前任务和车队',
  'Keep fleet and start with no tasks': '空任务集，保留当前车队',
  'Create': '新建',
  'Overwrite “{0}”': '覆盖保存「{0}」',
  'Configuration updated': '配置已更新',
  'Replace this preset with the current tasks, fleet and planning settings.': '用当前任务、车队和规划设置替换这套预设。',
  'This preset no longer exists. Choose another one.': '配置不存在，请重新选择',
  'Switch configuration': '切换任务配置',
  'Switching presets will discard your unsaved edits.': '当前修改尚未保存。切换后会载入所选配置。',
  'Switch preset': '切换配置',
  'ROS 2 workbench': 'ROS 2 工作台',
  'Offline planning': '离线规划',
  'Save mission file': '保存任务文件',
  'Submit to Nav2': '提交给 Nav2',
  'Submit to ROS': '提交给 ROS',
  'Could not load the workbench. {0}': '工作台载入失败：{0}',
  'Building scene': '搭建中',
  'Paused': '已暂停',
  'Running': '运行中',
  'Saving videos': '正在保存视频',
  'Completed': '已完成',
  'Run failed': '运行失败',
  'Ended': '已结束',
  'No scene yet': '尚未生成',
  'Moving': '行驶中',
  'Turning': '对准航点',
  'Pause': '暂停',
  'Stopped': '已停止',
  'Blocked': '受阻',
  'Braking': '正在停车',
  'Waiting': '停留中',
  'Run complete': '运行完成',
  'Resume': '继续运行',
  'Fleet map': '运行地图',
  'Live map': '实时地图',
  'Aisle view': '仓内透视',
  'Chase · {0}': '跟随 · {0}',
  'Building warehouse…': '正在搭建仓库…',
  'Recording · {0}': '本次仿真{0}',
  'Tasks {0} / {1}': '任务 {0} / {1}',
  '{0} s left': '剩余 {0} s',
  'Visited {0}': '已完成 {0}',
  ', ': '、',
  'No tasks completed yet': '尚未完成任务点',
  'Final fleet state': '结束时的车队状态',
};

function msg(key, ...values) {
  const text = language === 'en' ? key : chinese[key] ?? key;
  return values.length ? text.replace(/\{(\d+)\}/g, (_, i) => values[i]) : text;
}

// Bind only the original template, before the workbench inserts user data.
const templateTranslations = [];
const walker = document.createTreeWalker(document.documentElement, NodeFilter.SHOW_TEXT);
while (walker.nextNode()) {
  const node = walker.currentNode;
  const original = node.data;
  const key = original.trim();
  if (Object.hasOwn(chinese, key)) {
    templateTranslations.push(() => { node.data = original.replace(key, () => msg(key)); });
  }
}
for (const element of document.querySelectorAll('[title], [aria-label], [alt]')) {
  for (const name of ['title', 'aria-label', 'alt']) {
    const key = element.getAttribute(name);
    if (Object.hasOwn(chinese, key)) {
      templateTranslations.push(() => element.setAttribute(name, msg(key)));
    }
  }
}
const languageSelect = document.getElementById('language');
function translateTemplate() {
  document.documentElement.lang = language;
  for (const translate of templateTranslations) translate();
  languageSelect.value = language;
}
translateTemplate();
languageSelect.addEventListener('change', () => {
  language = languageSelect.value;
  savePreference(languageKey, language);
  const url = new URL(location.href);
  url.searchParams.set('lang', language);
  history.replaceState(history.state, '', url);
  translateTemplate();
  document.dispatchEvent(new Event('workbench-language-change'));
});
