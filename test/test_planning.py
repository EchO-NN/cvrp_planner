"""Regression tests for route geometry, task accounting and the editor handoff."""

import json
import math

import cv2
from cvrp_planner.config import DEFAULT_PARAMS, dwell_seconds, read_params, Scenario
from cvrp_planner.map_loader import OccupancyMap
from cvrp_planner.map_scene import navigation_map
from cvrp_planner.planner import plan, visible
from cvrp_planner.web import Workspace
import numpy as np
import pytest
import yaml


def raster(tmp_path, image, **options):
    cv2.imwrite(str(tmp_path / 'floor.pgm'), image)
    path = tmp_path / 'floor.yaml'
    path.write_text(
        yaml.safe_dump(
            dict(image='floor.pgm', resolution=0.1, origin=[-2, 3, math.pi / 6], **options)
        )
    )
    return OccupancyMap(path, {})


def test_nav2_map_preserves_rotated_world_coordinates(tmp_path):
    image = np.full((24, 30), 254, dtype=np.uint8)
    image[3:9, 17:23] = 0
    image[14:20, 3:9] = 205
    grid = raster(tmp_path, image, free_thresh=0.196)
    pgm, meta = navigation_map(grid)
    north_up = cv2.imdecode(np.frombuffer(pgm, np.uint8), cv2.IMREAD_GRAYSCALE)
    x0, y0, yaw = meta['origin']
    assert yaw == 0
    for px, py in [(20, 6), (6, 17), (14, 13)]:
        x, y = grid.world((px + 0.5, py + 0.5))
        col = math.floor((x - x0) / grid.resolution)
        row = north_up.shape[0] - 1 - math.floor((y - y0) / grid.resolution)
        assert north_up[row, col] == image[py, px]


def test_default_mission():
    scenario = Scenario(read_params(DEFAULT_PARAMS))
    params = dict(scenario.draft, seconds=1)
    solution = plan(scenario.grid, **params)
    free = scenario.grid.inflated(params['inflation'])
    stops = []
    for route in solution['routes']:
        stops.extend(stop['task'] for stop in route['stops'])
        assert route['load'] <= route['capacity']
        for a, b in zip(route['path'], route['path'][1:]):
            assert visible(free, a, b)
    assert sorted(stops) == list(range(1, 7))
    assert solution['total'] == pytest.approx(sum(r['distance'] for r in solution['routes']))


def test_obstacles_rotation_and_inflation(tmp_path):
    image = np.full((20, 25), 254, dtype=np.uint8)
    image[:15, 10] = 0
    image[19, :] = 205  # unknown in a trinary ROS map
    grid = raster(tmp_path, image, free_thresh=0.196, occupied_thresh=0.65)
    assert grid.pixel(grid.world([6.5, 9.5])) == pytest.approx([6.5, 9.5])
    assert not grid.free[19, 0]
    assert not grid.inflated(3)[8, 11]
    robot = {'name': 'A', 'capacity': 2, 'position': grid.world([4.5, 4.5])}
    target = {'position': grid.world([16.5, 4.5]), 'demand': 1}
    result = plan(grid, [robot], [target, target], 1, 1)['routes'][0]
    assert result['distance'] > 1.2
    assert len(result['stops']) == 2
    assert all(visible(grid.free, a, b) for a, b in zip(result['path'], result['path'][1:]))
    assert not visible(np.array([[1, 0], [0, 1]]), [0.5, 0.5], [1.5, 1.5])
    with pytest.raises(ValueError, match='运力不足'):
        plan(grid, [robot], [dict(target, demand=3)], 1, 1)
    with pytest.raises(ValueError, match='障碍物'):
        plan(grid, [robot], [dict(target, position=grid.world([10.5, 7.5]))], 1, 1)
    with pytest.raises(ValueError, match='地图之外'):
        plan(grid, [robot], [dict(target, position=grid.world([-0.1, 7]))], 1, 1)


def test_disconnected_fleets(tmp_path):
    image = np.zeros((12, 20), dtype=np.uint8)
    image[:, 10] = 255
    grid = raster(tmp_path, image, negate=1)
    robots = [
        {'name': str(x), 'capacity': 2, 'position': grid.world([x, 1.5])} for x in (2.5, 14.5)
    ]
    tasks = [{'position': grid.world([x, 8.5]), 'demand': 2} for x in (3.5, 16.5)]
    with pytest.raises(ValueError, match='没有可通行路径'):
        plan(grid, robots[:1], tasks[1:], 1, 1)
    solution = plan(grid, robots, tasks, 1, 1)
    assert [[s['task'] for s in r['stops']] for r in solution['routes']] == [[1], [2]]


def test_service_time_changes_assignment_and_includes_last_stop(tmp_path):
    grid = raster(tmp_path, np.full((30, 40), 254, dtype=np.uint8))
    robots = [{'name': str(x), 'capacity': 2, 'position': grid.world([x, 5])} for x in (3, 29)]
    tasks = [{'position': grid.world([x, 5]), 'demand': 1} for x in (6, 10)]
    plain = plan(grid, robots, tasks, 1, 1)
    assert [len(r['stops']) for r in plain['routes']] == [2, 0]
    timed = plan(grid, robots, [dict(t, dwell_seconds=10.5) for t in tasks], 1, 1)
    assert [len(r['stops']) for r in timed['routes']] == [1, 1]
    for r in timed['routes']:
        assert r['dwell_seconds'] == r['stops'][0]['dwell_seconds'] == 10.5
        travel = r['distance'] / timed['planning_speed_mps']
        assert r['estimated_seconds'] == pytest.approx(10.5 + travel)
    assert timed['makespan_seconds'] == max(r['estimated_seconds'] for r in timed['routes'])


@pytest.mark.parametrize('value', [-1, None, True, '3', float('nan'), float('inf'), 86401])
def test_invalid_dwell(value):
    with pytest.raises(ValueError, match='停留时间'):
        dwell_seconds(value, '任务点 1')


def test_handoff_is_explicit_and_preserves_configuration(tmp_path):
    params = dict(read_params(DEFAULT_PARAMS), auto_dispatch=False)
    scenario = Scenario(params)
    file = tmp_path / 'mission.yaml'
    editor = Workspace(scenario, file)
    task = dict(scenario.draft['tasks'][0], dwell_seconds=2.75)
    draft = dict(scenario.draft, seconds=1, tasks=[task])
    editor.handle('/api/plan', draft)
    assert not file.exists()
    with pytest.raises(ValueError, match='重新规划'):
        editor.handle('/api/submit', dict(draft, seconds=2))
    editor.handle('/api/submit', draft)
    saved = read_params(file)
    assert saved['auto_dispatch'] is False
    assert saved['follow_waypoints_actions'] == params['follow_waypoints_actions']
    assert json.loads(saved['customers']) == [draft['tasks'][0]['position']]
    assert Scenario(saved).draft['tasks'] == draft['tasks']
    assert Scenario(dict(saved, task_dwell_seconds='[]')).draft['tasks'][0]['dwell_seconds'] == 0
    with pytest.raises(ValueError, match='已经提交'):
        editor.handle('/api/submit', draft)


def test_transparent_pixels_and_legacy_origin(tmp_path):
    image = np.full((5, 5, 4), 255, dtype=np.uint8)
    image[2, 2, 3] = 0
    cv2.imwrite(str(tmp_path / 'floor.png'), image)
    path = tmp_path / 'floor.yaml'
    path.write_text("image: floor.png\nresolution: 0.1\norigin: [0, 0]\nnegate: '0'\n")
    grid = OccupancyMap(path, {})
    assert grid.free.sum() == 24
    assert not grid.free[2, 2]
    assert not grid.occupied[2, 2]
    assert grid.yaw == 0


def test_edited_fleet_round_trip(tmp_path):
    params = read_params(DEFAULT_PARAMS)
    params['robot_pose_topics'] = json.dumps(['/pose/A', '/pose/B', '/pose/C', '/pose/D'])
    params['follow_waypoints_actions'] = json.dumps(['/nav/A', '/nav/B', '/nav/C', '/nav/D'])
    scenario = Scenario(params)
    file = tmp_path / 'mission.yaml'
    editor = Workspace(scenario, file)
    initial = scenario.draft['robots']
    robots = [
        dict(initial[3], position=initial[0]['position'], manual=True),
        dict(initial[1]),
        dict(initial[2], name='spare', manual=True),
    ]
    draft = dict(scenario.draft, robots=robots, seconds=1, tasks=scenario.draft['tasks'][:1])
    solution = editor.handle('/api/plan', draft)
    assert [r['robot'] for r in solution['routes']] == ['robot_3', 'robot_1', 'spare']
    exported = editor.handle('/api/export', draft)
    editor.handle('/api/submit', draft)
    assert file.read_text() == exported['yaml']
    saved = Scenario(read_params(file))
    assert saved.params['num_vehicles'] == 3
    assert saved.draft['robots'] == robots
    assert saved.topics == ['/pose/D', '/pose/B', '/spare/chassis/odom']
    assert saved.actions == ['/nav/D', '/nav/B', '/spare/follow_waypoints']
    assert saved.origins == [initial[3]['position'], initial[1]['position'], robots[2]['position']]
    assert saved.yaws == [90, 90, 0]


def test_fleet_and_map_pick_validation():
    scenario = Scenario(read_params(DEFAULT_PARAMS))
    editor = Workspace(scenario)
    r = scenario.draft['robots'][0]
    for robots, message in [
        ([], '1 至 32'), ([r, r], '名称重复'), ([dict(r, name='../oops')], '命名空间'),
        ([dict(r, name=f'r{i}') for i in range(33)], '1 至 32'),
    ]:
        with pytest.raises(ValueError, match=message):
            editor.handle('/api/plan', dict(scenario.draft, robots=robots))
    pick = {'position': r['position'], 'inflation': scenario.draft['inflation']}
    assert editor.handle('/api/check-position', pick)['valid']
    blocked_y, blocked_x = map(int, np.argwhere(scenario.grid.occupied)[0])
    blocked = scenario.grid.world([blocked_x + 0.5, blocked_y + 0.5])
    for kind, label in [('robot', '机器人起点'), ('task', '任务点')]:
        with pytest.raises(ValueError, match=label + '位于障碍物'):
            editor.handle('/api/check-position', dict(pick, position=blocked, kind=kind))


def test_named_presets_persist_without_solving_and_detect_stale_saves(tmp_path, monkeypatch):
    monkeypatch.setenv('ROS_HOME', str(tmp_path))
    scenario = Scenario(read_params(DEFAULT_PARAMS))
    editor = Workspace(scenario)
    draft = dict(scenario.draft, tasks=[])
    params = {'name': '晚班', 'draft': draft, 'version': None}
    saved = editor.handle('/api/presets', params)
    assert saved['version'] == 1
    with pytest.raises(ValueError, match='同名'):
        editor.handle('/api/presets', params)
    second = Workspace(scenario)
    assert second.presets.entries() == [saved]
    modified = dict(params, draft=scenario.draft, version=1)
    updated = second.handle('/api/presets', modified)
    assert updated['version'] == 2
    with pytest.raises(ValueError, match='其他窗口'):
        editor.handle('/api/presets', modified)
    editor.handle('/api/presets', dict(params, name='白班'))
    assert len(second.presets.entries()) == 2
    assert next(p for p in editor.presets.entries() if p['name'] == '晚班') == updated
