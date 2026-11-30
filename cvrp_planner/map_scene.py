"""Convert the planner's map, routes and annotated starts into a metric scene."""

import math

from .planner import integer, navigable_pixel


def make_scene(scenario, draft, result):
    grid = scenario.grid

    scenario.validate_fleet(draft['robots'])
    integer(len(draft['robots']), '机器人数量', 1, 32)
    size = integer(draft['inflation'], '膨胀核尺寸', 1, 101)
    free = grid.inflated(size)
    robots = []
    for index, r in enumerate(draft['robots']):
        start = r.get('position')
        navigable_pixel(grid, free, start, r['name'])
        for other in robots:
            if math.dist(start, other['start']) < 1.4:
                raise ValueError(f"{other['name']} 与 {r['name']} 的起点过近，Carter 需留 1.40 m 间距")
        route = result['routes'][index] if result else {'path': [], 'stops': []}
        points = [grid.world(p) for p in route['path'][1:]]
        stops = {s['path_index']: s['task'] for s in route['stops']}
        waypoints = [{'xy': p, 'task': stops.get(j)} for j, p in enumerate(points, 1)]
        first = next((p for p in points if math.dist(p, start) > 1e-6), None)
        yaw = math.atan2(first[1] - start[1], first[0] - start[0]) if first else 0.0
        robots.append({'name': r['name'], 'start': start, 'yaw': yaw, 'waypoints': waypoints})
    return {
        'environment': '/Isaac/Environments/Simple_Warehouse/full_warehouse.usd',
        'bounds': [grid.world(p) for p in [(0, grid.height), (grid.width, grid.height),
                                           (grid.width, 0), (0, 0)]],
        'robots': robots, 'tasks': draft['tasks'],
    }
