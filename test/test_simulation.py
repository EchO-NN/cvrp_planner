"""Check the map-to-warehouse handoff and lifecycle of a workbench simulation."""

import json
from pathlib import Path
import time

from cvrp_planner.config import DEFAULT_PARAMS, read_params, Scenario
from cvrp_planner.language import language
from cvrp_planner.map_scene import make_scene
from cvrp_planner.planner import plan
from cvrp_planner.web import Workspace
import pytest


def test_current_fleet_and_coincident_tasks():
    scenario = Scenario(read_params(DEFAULT_PARAMS))
    r = dict(scenario.draft['robots'][0], name='my_cart', position=[-21.8, 10.0])
    task = {'position': [-21.8, 11.5], 'demand': 1}
    tasks = [task, dict(task, dwell_seconds=2.5)]
    draft = dict(scenario.draft, robots=[r], tasks=tasks, seconds=1)
    scene = make_scene(scenario, draft, plan(scenario.grid, **draft))
    assert scene['environment'] == '/Isaac/Environments/Simple_Warehouse/full_warehouse.usd'
    assert [robot['name'] for robot in scene['robots']] == ['my_cart']
    robot = scene['robots'][0]
    assert robot['start'] == r['position']
    arrivals = [wp for wp in robot['waypoints'] if wp['task']]
    assert sorted(wp['task'] for wp in arrivals) == [1, 2]
    assert {wp['task']: wp['dwell_seconds'] for wp in arrivals} == {1: 0, 2: 2.5}
    assert all(wp['xy'] == pytest.approx(task['position']) for wp in arrivals)
    with pytest.raises(ValueError, match='起点过近'):
        make_scene(scenario, dict(draft, robots=[r, dict(r, name='spare')]), None)


def test_english_scene_uses_english_map_camera_and_recording_labels(tmp_path, monkeypatch):
    pytest.importorskip('PIL')
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1] / 'scripts/isaac'))
    from mission_map import MissionMap
    from mission_video import MissionVideos
    from PIL import ImageDraw

    scenario = Scenario(read_params(DEFAULT_PARAMS))
    ws = Workspace(scenario)
    draft = dict(scenario.draft, tasks=[])
    monkeypatch.setattr(ws.simulation, 'start', lambda scene, *_: scene)
    token = language.set('en')
    try:
        scene = ws.handle('/api/sim/open', draft)
        assert scene['language'] == 'en'
        with pytest.raises(ValueError, match='Calculate routes'):
            ws.handle('/api/sim/open', scenario.draft)
    finally:
        language.reset(token)
    assert ws.handle('/api/sim/open', draft)['language'] == 'zh-CN'
    monkeypatch.setenv('CVRP_LANGUAGE', scene['language'])
    name = scene['robots'][0]['name']
    tracks = MissionVideos(tmp_path, [name]).tracks
    assert [v['label'] for v in tracks] == ['Warehouse overview', 'Fleet map', 'Chase · ' + name]

    scene['robots'] = scene['robots'][:1]
    start = scene['robots'][0]['start']
    scene['tasks'] = [{'position': start, 'dwell_seconds': 3}]
    (tmp_path / 'map.png').write_bytes(ws.png)
    renderer = MissionMap(tmp_path, scene, [(1, 0, 0)])
    drawn = []
    monkeypatch.setattr(ImageDraw.ImageDraw, 'text',
                        lambda self, xy, text, **kw: drawn.append(text))
    telemetry = [{'name': name, 'xy': start, 'yaw': 0, 'speed': 0.0, 'status': 'dwelling',
                  'next_task': 1, 'dwell_remaining': 2.5, 'done': [], 'nav2_path': []}]
    frame = renderer.frame(telemetry, 10.5)
    renderer.camera_status(frame, telemetry, 10.5, 'running', None)
    renderer.camera_status(frame, telemetry, 10.5, 'running', 0)
    assert 'Fleet map' in drawn and '0 navigating   1 waiting' in drawn
    assert any('Dashed: Nav2 path' in text for text in drawn)
    assert any('Waiting · T1' in text and '2.5 s left' in text for text in drawn)
    assert not any('\u4e00' <= char <= '\u9fff' for text in drawn for char in text)


def test_dwell_requires_continuous_standstill_and_sim_time(monkeypatch):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1] / 'scripts/isaac'))
    from run_map_simulation import TaskProgress

    hold = TaskProgress([{'xy': [0, 0], 'dwell_seconds': s} for s in [2, 0, 30]])
    hold.observe([0, 0], 5, False)
    assert hold.holding and hold.stationary_since is None
    hold.observe([0, 0], 6, True)
    hold.observe([0, 0], 7, True)
    assert hold.remaining(7) == 1
    hold.observe([0, 0], 7, True)  # paused physics clock
    assert hold.remaining(7) == 1
    hold.observe([0, 0], 7.5, False)  # movement inside the arrival radius
    assert hold.remaining(7.5) == 2
    hold.observe([1, 0], 8, True)
    assert not hold.holding and hold.cursor == 0
    hold.observe([0, 0], 10, True)
    hold.observe([0, 0], 12, True)
    assert hold.cursor == 2 and hold.remaining(12) == 30
    hold.observe([0, 0], 41.9, True)
    assert hold.cursor == 2
    hold.observe([0, 0], 42, True)
    assert hold.cursor == 3 and not hold.holding


def test_drive_brakes_for_service_and_restarts_from_rest(monkeypatch):
    from types import SimpleNamespace

    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1] / 'scripts/isaac'))
    from run_map_simulation import drive

    xy = [0, 0]
    wheels = []
    robot = SimpleNamespace(get_world_pose=lambda: (xy, [1, 0, 0, 0]),
                            apply_wheel_actions=wheels.append)
    target = [2, 0]
    path = [target]
    _, cruise = drive(robot, path, 0, SimpleNamespace, 0.85, target)
    xy[0] = 1.75
    _, approach = drive(robot, path, 0, SimpleNamespace, cruise, target)
    assert 0 < approach < cruise
    _, holding = drive(robot, [], 0, SimpleNamespace, approach, target)
    assert holding == 0 and list(wheels[-1].joint_velocities) == [0, 0]
    _, departing = drive(robot, [[4, 0]], 0, SimpleNamespace, holding, None)
    assert 0 < departing < approach


def test_simulation_ownership_and_empty_task_scene(tmp_path, monkeypatch):
    root = tmp_path / 'isaac'
    root.mkdir()
    (root / 'python.sh').touch(mode=0o755)
    (root / 'run_isaac.sh').write_text(
        'printf \'{"phase":"paused"}\' > "$2/build.tmp"\n'
        'mv "$2/build.tmp" "$2/state.json"\nexec sleep 60\n'
    )
    monkeypatch.setenv('ISAAC_SIM_ROOT', str(root))
    monkeypatch.setenv('ROS_HOME', str(tmp_path / 'ros'))
    monkeypatch.setattr('cvrp_planner.simulation.isaac_scripts', lambda: root)
    scenario = Scenario(read_params(DEFAULT_PARAMS))
    ws = Workspace(scenario)
    sim = ws.simulation
    draft = dict(scenario.draft, tasks=[], robots=scenario.draft['robots'][1:3])
    try:
        first = ws.handle('/api/sim/open', draft)
        assert first['active'] and first['tasks'] == 0
        assert first['names'] == ['robot_1', 'robot_2']
        for _ in range(100):
            if sim.status()['phase'] == 'paused':
                break
            time.sleep(0.02)
        assert ws.handle('/api/sim/open', draft)['run'] == first['run']
        other = dict(draft, robots=draft['robots'][:1])
        assert ws.handle('/api/sim/open', other)['different']
        sim.command({'command': 'view', 'view': 1, 'run': first['run']})
        assert json.loads((sim.directory / 'control.json').read_text())['view'] == 1
        assert sim.file(first['run'], '../../elsewhere') is None
        sim.command({'command': 'stop', 'run': first['run']})
        assert sim.status()['phase'] == 'stopped' and not sim.status()['active']
        second = ws.handle('/api/sim/open', other)
        assert second['run'] != first['run']
        with pytest.raises(ValueError, match='已被替换'):
            sim.command({'command': 'stop', 'run': first['run']})
        assert sim.status()['active']
    finally:
        sim.stop()


def test_mission_requires_current_plan_and_uses_exact_route(monkeypatch):
    scenario = Scenario(read_params(DEFAULT_PARAMS))
    ws = Workspace(scenario)
    draft = dict(scenario.draft, seconds=1)
    monkeypatch.setattr(ws.simulation, 'start', lambda scene, draft, image, nav: (scene, image))
    with pytest.raises(ValueError, match='先计算'):
        ws.handle('/api/sim/open', draft)
    result = ws.handle('/api/plan', draft)
    scene, image = ws.handle('/api/sim/start', draft)
    assert scene == make_scene(scenario, draft, result)
    assert image.startswith(b'\x89PNG')
    with pytest.raises(ValueError, match='先计算'):
        ws.handle('/api/sim/open', dict(draft, tasks=draft['tasks'][:-1]))


def test_published_video_paths_survive_run_change(tmp_path, monkeypatch):
    monkeypatch.setenv('ROS_HOME', str(tmp_path))
    sim = Workspace(Scenario(read_params(DEFAULT_PARAMS))).simulation
    old = tmp_path / 'cvrp_planner/scenes/scene-old'
    old.mkdir(parents=True)
    sim.directory = old.parent / 'scene-new'
    for name in ('overview.mp4', 'map.mp4', 'robot-2.mp4'):
        (old / name).touch()
        assert sim.file(old.name, name) == old / name
    assert sim.file('../scene-old', 'map.mp4') is None
    assert sim.file(old.name, 'robot-2.mp4.part') is None


def test_static_nav2_preview_requires_current_allocation_and_caches_only_that_draft(monkeypatch):
    scenario = Scenario(read_params(DEFAULT_PARAMS))
    ws = Workspace(scenario)
    draft = dict(scenario.draft, seconds=1, tasks=scenario.draft['tasks'][:2])
    calls = []

    def preview(robots, routes, nav_map):
        calls.append(routes)
        return [[[robot['position'], stop['target']] for stop in route['stops']]
                for robot, route in zip(robots, routes)]

    monkeypatch.setattr('cvrp_planner.web.static_nav_paths', preview)
    with pytest.raises(ValueError, match='重新规划'):
        ws.handle('/api/nav2-preview', draft)
    plan = ws.handle('/api/plan', draft)
    paths = ws.handle('/api/nav2-preview', draft)['paths']
    assert [len(p) for p in paths] == [len(r['stops']) for r in plan['routes']]
    assert ws.handle('/api/nav2-preview', draft)['paths'] == paths
    other = dict(draft, tasks=draft['tasks'][:1])
    ws.handle('/api/plan', other)
    ws.handle('/api/nav2-preview', other)
    assert len(calls) == 2
