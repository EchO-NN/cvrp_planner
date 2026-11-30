'use strict';
(() => {
  const panel = $('sim-dialog');
  let state = { phase: 'idle' },
    timer,
    pending = false,
    generation = 0,
    lastImage = '',
    buildPreview = '';
  const labels = {
    building: '搭建中',
    paused: '已暂停',
    running: '运行中',
    encoding: '正在保存视频',
    completed: '已完成',
    failed: '运行失败',
    stopped: '已结束',
    idle: '尚未生成',
  };
  const statusLabels = {
    moving: '行驶中', turning: '对准航点', idle: '待命', done: '已完成',
    paused: '暂停', stopped: '已停止', blocked: '受阻', braking: '正在停车', dwelling: '停留中',
  };
  function showRecording() {
    const player = $('sim-recording');
    const url = '/sim/' + state.run + '/' + $('sim-camera').value;
    if (player.getAttribute('src') !== url) player.src = url;
  }
  function display(s) {
    state = s;
    if (mappedRun === s.run && mappedRun) {
      if (s.frame && (s.phase === 'running' || (s.phase === 'paused' && s.time > 0))) {
        showLiveFrame('/sim/' + s.run + '/live-map.jpg?v=' + s.frame);
      } else if (['completed', 'stopped', 'failed', 'encoding'].includes(s.phase)) {
        mappedRun = null;
        showLiveFrame('');
      }
    }
    const ready = ['paused', 'running'].includes(s.phase);
    const terminal = ['completed', 'failed', 'stopped', 'idle'].includes(s.phase);
    const names = s.names || [];
    const recorded = Boolean(s.videos?.length);
    if (s.run) $('last-sim').hidden = false;
    $('sim-play').disabled = pending || !ready || !s.tasks;
    $('sim-play').textContent =
      s.phase === 'completed'
        ? '运行完成'
        : s.phase === 'running'
          ? '暂停'
          : s.time
            ? '继续运行'
            : '开始运行';
    $('sim-camera').disabled = pending || (!ready && !recorded);
    $('sim-stop').disabled = pending || !s.active || terminal || s.phase === 'encoding';
    $('sim-rebuild').disabled = pending || Boolean(s.active) || $('open-sim').disabled;
    const camera = $('sim-camera');
    const key = (s.run || '') + (recorded ? '/video' : '/live');
    if (camera.dataset.run !== key) {
      if (recorded) {
        camera.replaceChildren(...s.videos.map((v) => new Option(v.label, v.file)));
        const selected = typeof s.view === 'number' ? 'robot-' + (s.view + 1) + '.mp4'
          : s.view === 'map' ? 'map.mp4' : 'overview.mp4';
        if (s.videos.some((v) => v.file === selected)) camera.value = selected;
        $('sim-downloads').replaceChildren(...s.videos.map((v) => {
          const link = el('a', '', v.label + ' · MP4');
          link.href = '/sim/' + s.run + '/' + v.file;
          link.download = v.label + '.mp4';
          return link;
        }));
      } else {
        camera.replaceChildren(new Option('仓库全景', ''), new Option('实时地图', 'map'),
          new Option('仓内透视', 'aisle'));
        names.forEach((name, i) => camera.add(new Option('跟随 · ' + name, i)));
      }
      camera.dataset.run = key;
    }
    if (recorded) showRecording();
    else camera.value = s.view ?? '';
    $('sim-recording').hidden = !recorded;
    $('sim-videos').hidden = !recorded;
    const shown = s.frame && s.run;
    const image = $('sim-image');
    if (s.phase !== 'building' || s.different) buildPreview = '';
    const url = shown ? '/sim/' + s.run + '/frame.jpg?v=' + s.frame : buildPreview;
    if (url && !recorded && lastImage !== url) image.src = url;
    lastImage = url;
    image.hidden = !url || recorded;
    $('sim-placeholder').hidden = Boolean(url || recorded);
    $('sim-placeholder').textContent =
      s.message || (s.phase === 'building' ? '正在搭建仓库…' : labels[s.phase]);
    const robots = s.robots || [];
    const visited = robots.reduce((n, r) => n + r.done.length, 0);
    $('sim-status').textContent = [
      (recorded ? '本次仿真' : '') + labels[s.phase],
      buildPreview ? '静态 Nav2 路径' : '',
      s.time != null ? s.time.toFixed(1) + ' s' : '',
      s.tasks != null ? '任务 ' + visited + ' / ' + s.tasks : '',
    ]
      .filter(Boolean)
      .join(' · ');
    const fleet = $('sim-fleet');
    fleet.replaceChildren(
      ...robots.map((r) => {
        const row = el('span', 'sim-robot');
        row.append(
          el('b', '', r.name),
          document.createTextNode([statusLabels[r.status], r.next_task && '→ T' + r.next_task,
            r.dwell_remaining > 0 && '剩余 ' + r.dwell_remaining.toFixed(1) + ' s']
            .filter(Boolean).join(' ')),
          document.createTextNode(r.xy.map((x) => x.toFixed(2)).join(', ') + ' m'),
        );
        row.title = r.done.length
          ? '已完成 ' + r.done.map((n) => 'T' + two(n)).join('、')
          : '尚未完成任务点';
        return row;
      }),
    );
    if (recorded && robots.length) fleet.prepend(el('small', '', '结束时的车队状态'));
    $('sim-usd').hidden = !s.stage;
    $('sim-log').hidden = !s.run;
    if (s.run) {
      $('sim-usd').href = '/sim/' + s.run + '/warehouse.usd';
      $('sim-log').href = '/sim/' + s.run + '/isaac.log';
    }
    if (s.phase === 'failed') $('sim-error').textContent = s.message;
  }
  function schedule() {
    clearTimeout(timer);
    if ((!panel.open && !mappedRun) || pending || (!state.active && state.phase !== 'building')) return;
    const ticket = generation;
    timer = setTimeout(async () => {
      try {
        const s = await api('/api/sim/state');
        if (ticket === generation) display(s);
      } catch (e) {
        if (ticket === generation) $('sim-error').textContent = e.message;
      } finally {
        if (ticket === generation) schedule();
      }
    }, 300);
  }
  async function operation(fn) {
    if (pending) return;
    pending = true;
    generation++;
    clearTimeout(timer);
    $('sim-error').textContent = '';
    display(state);
    try {
      display(await fn());
    } catch (e) {
      $('sim-error').textContent = e.message;
      try {
        display(await api('/api/sim/state'));
      } catch {}
    } finally {
      pending = false;
      display(state);
      schedule();
    }
  }
  function command(name, extra = {}) {
    return api('/api/sim/control', { run: state.run, command: name, ...extra });
  }
  async function launch(path) {
    const rev = revision;
    buildPreview = staticPaths ? map.toDataURL('image/png') : '';
    display({ phase: 'building', message: '正在搭建仓库…' });
    const s = await api(path, draft);
    if (rev === revision && s.active && !s.different && s.tasks) mappedRun = s.run;
    return s;
  }
  function build() {
    $('sim-changed').hidden = true;
    return launch('/api/sim/start');
  }
  $('open-sim').onclick = () => {
    panel.showModal();
    operation(async () => {
      const s = await launch('/api/sim/open');
      $('sim-changed').hidden = !s.different;
      return s;
    });
  };
  $('sim-rebuild').onclick = () =>
    operation(build);
  $('last-sim').onclick = () => {
    $('sim-changed').hidden = true;
    panel.showModal();
    operation(() => api('/api/sim/state'));
  };
  api('/api/sim/state').then((s) => { if (s.run) $('last-sim').hidden = false; }).catch(() => {});
  $('sim-stop').onclick = () => operation(() => command('stop'));
  $('sim-play').onclick = () =>
    operation(() => command(state.phase === 'running' ? 'pause' : 'play'));
  $('sim-camera').onchange = (e) => {
    if (state.videos?.length) return showRecording();
    const value = e.target.value;
    const view = value === '' ? null : ['aisle', 'map'].includes(value) ? value : +value;
    operation(() => command('view', { view }));
  };
  $('sim-close').onclick = () => panel.close();
  panel.onclose = () => {
    $('sim-recording').pause();
    clearTimeout(timer);
    generation++;
    schedule();
  };
})();
