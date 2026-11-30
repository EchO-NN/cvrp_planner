"""Check the map-to-warehouse handoff and lifecycle of a workbench simulation."""

import json
import time

from cvrp_planner.config import DEFAULT_PARAMS, read_params, Scenario
from cvrp_planner.map_scene import make_scene
from cvrp_planner.planner import plan
from cvrp_planner.web import Workspace
import pytest


def test_current_fleet_and_coincident_tasks():
    scenario = Scenario(read_params(DEFAULT_PARAMS))
    r = dict(scenario.draft['robots'][0], name='my_cart', position=[-21.8, 10.0])
    task = {'position': [-21.8, 11.5], 'demand': 1}
    draft = dict(scenario.draft, robots=[r], tasks=[task, task], seconds=1)
    scene = make_scene(scenario, draft, plan(scenario.grid, **draft))
    assert scene['environment'] == '/Isaac/Environments/Simple_Warehouse/full_warehouse.usd'
    assert [robot['name'] for robot in scene['robots']] == ['my_cart']
    robot = scene['robots'][0]
    assert robot['start'] == r['position']
    arrivals = [wp for wp in robot['waypoints'] if wp['task']]
    assert sorted(wp['task'] for wp in arrivals) == [1, 2]
    assert all(wp['xy'] == pytest.approx(task['position']) for wp in arrivals)
    with pytest.raises(ValueError, match='起点过近'):
        make_scene(scenario, dict(draft, robots=[r, dict(r, name='spare')]), None)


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
