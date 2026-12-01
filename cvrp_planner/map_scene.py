"""Convert the planner's map, routes and annotated starts into a metric scene."""

import math

import cv2
import numpy as np

from .language import language, msg
from .planner import integer, navigable_pixel


def navigation_map(grid):
    """Export a north-up occupancy raster for Nav2, including rotated editor maps."""
    pixels = [(0, 0), (grid.width, 0), (0, grid.height)]
    corners = np.array([grid.world(p) for p in pixels + [(grid.width, grid.height)]])
    lower = corners.min(axis=0)
    extent = (corners.max(axis=0) - lower) / grid.resolution
    width, height = np.ceil(extent - 1e-8).astype(int)
    top = lower[1] + height * grid.resolution
    destination = []
    for x, y in pixels:
        wx, wy = grid.world((x + 0.5, y + 0.5))
        destination.append(((wx - lower[0]) / grid.resolution - 0.5,
                            (top - wy) / grid.resolution - 0.5))
    matrix = cv2.getAffineTransform(np.float32(pixels), np.float32(destination))
    raster = np.full(grid.free.shape, 205, dtype=np.uint8)
    raster[grid.free.astype(bool)] = 254
    raster[grid.occupied] = 0
    aligned = cv2.warpAffine(raster, matrix, (int(width), int(height)),
                             flags=cv2.INTER_NEAREST, borderValue=205)
    meta = {
        'image': 'nav-map.pgm', 'resolution': grid.resolution, 'origin': [*map(float, lower), 0.0],
        'negate': 0, 'occupied_thresh': 0.65, 'free_thresh': 0.196,
    }
    return cv2.imencode('.pgm', aligned)[1].tobytes(), meta


def make_scene(scenario, draft, result):
    grid = scenario.grid

    scenario.validate_fleet(draft['robots'])
    integer(len(draft['robots']), msg('Robot count'), 1, 32)
    size = integer(draft['inflation'], msg('Inflation diameter'), 1, 101)
    free = grid.inflated(size)
    robots = []
    for index, r in enumerate(draft['robots']):
        start = r.get('position')
        navigable_pixel(grid, free, start, r['name'])
        for other in robots:
            if math.dist(start, other['start']) < 1.4:
                raise ValueError(msg(
                    'Keep at least 1.40 m between the starts for {first} and {second}.',
                    first=other['name'], second=r['name']))
        route = result['routes'][index] if result else {'path': [], 'stops': []}
        points = [grid.world(p) for p in route['path'][1:]]
        stops = {s['path_index']: s for s in route['stops']}
        waypoints = []
        for j, point in enumerate(points, 1):
            stop = stops.get(j)
            waypoints.append({'xy': point, 'task': stop['task'] if stop else None,
                              'dwell_seconds': stop['dwell_seconds'] if stop else 0})
        first = next((p for p in points if math.dist(p, start) > 1e-6), None)
        yaw = math.atan2(first[1] - start[1], first[0] - start[0]) if first else 0.0
        robots.append({'name': r['name'], 'start': start, 'yaw': yaw, 'waypoints': waypoints})
    return {
        'language': language.get(),
        'environment': '/Isaac/Environments/Simple_Warehouse/full_warehouse.usd',
        'bounds': [grid.world(p) for p in [(0, grid.height), (grid.width, grid.height),
                                           (grid.width, 0), (0, 0)]],
        'robots': robots, 'tasks': draft['tasks'],
    }
