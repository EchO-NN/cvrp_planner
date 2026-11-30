'use strict';
(() => {
  const panel = $('sim-dialog');
  let state = { phase: 'idle' },
    timer,
    pending = false,
    generation = 0,
    lastImage = '';
  const labels = {
    building: '搭建中',
    paused: '已暂停',
    running: '运行中',
    completed: '已完成',
    failed: '运行失败',
    stopped: '已结束',
    idle: '尚未生成',
  };
  function display(s) {
    state = s;
    const ready = ['paused', 'running'].includes(s.phase);
    const terminal = ['completed', 'failed', 'stopped', 'idle'].includes(s.phase);
    const names = s.names || [];
    $('sim-play').disabled = pending || !ready || !s.tasks;
    $('sim-play').textContent =
      s.phase === 'completed'
        ? '运行完成'
        : s.phase === 'running'
          ? '暂停'
          : s.time
            ? '继续运行'
            : '开始运行';
    $('sim-camera').disabled = pending || !ready;
    $('sim-stop').disabled = pending || !s.active || terminal;
    $('sim-rebuild').disabled = pending || (terminal && s.active);
    const camera = $('sim-camera');
    if (camera.dataset.run !== (s.run || '')) {
      camera.replaceChildren(new Option('仓库全景', ''), new Option('仓内透视', 'aisle'));
      names.forEach((name, i) => camera.add(new Option('跟随 ' + name, i)));
      camera.dataset.run = s.run || '';
    }
    camera.value = s.view ?? '';
    const shown = s.frame && s.run;
    const image = $('sim-image');
    const url = shown ? '/sim/' + s.run + '/frame.jpg?v=' + s.frame : '';
    if (url && lastImage !== url) image.src = url;
    lastImage = url;
    image.hidden = !shown;
    $('sim-placeholder').hidden = Boolean(shown);
    $('sim-placeholder').textContent =
      s.message || (s.phase === 'building' ? '正在搭建仓库…' : labels[s.phase]);
    const robots = s.robots || [];
    const visited = robots.reduce((n, r) => n + r.done.length, 0);
    $('sim-status').textContent = [
      labels[s.phase],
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
          document.createTextNode(r.xy.map((x) => x.toFixed(2)).join(', ') + ' m'),
        );
        row.title = r.done.length
          ? '已到达 ' + r.done.map((n) => 'T' + two(n)).join('、')
          : '尚未到达任务点';
        return row;
      }),
    );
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
    if (!panel.open || pending || (!state.active && state.phase !== 'building')) return;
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
  function build() {
    $('sim-changed').hidden = true;
    display({ phase: 'building', message: '正在校验标注并生成场景…' });
    return api('/api/sim/start', draft);
  }
  $('open-sim').onclick = () => {
    panel.showModal();
    operation(async () => {
      const s = await api('/api/sim/open', draft);
      $('sim-changed').hidden = !s.different;
      return s;
    });
  };
  $('sim-rebuild').onclick = () =>
    operation(async () => {
      if (state.active) await command('stop');
      return build();
    });
  $('sim-stop').onclick = () => operation(() => command('stop'));
  $('sim-play').onclick = () =>
    operation(() => command(state.phase === 'running' ? 'pause' : 'play'));
  $('sim-camera').onchange = (e) => {
    const value = e.target.value;
    const view = value === '' ? null : value === 'aisle' ? value : +value;
    operation(() => command('view', { view }));
  };
  $('sim-close').onclick = () => panel.close();
  panel.onclose = () => {
    clearTimeout(timer);
    generation++;
  };
})();
