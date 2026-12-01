"""Capacity-constrained open routes on the navigable cells of an occupancy map."""

import math
import time

import numpy as np
from ortools.constraint_solver import pywrapcp, routing_enums_pb2
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import dijkstra

from .config import dwell_seconds
from .language import msg

PLANNING_SPEED_MPS = 0.85


def integer(value, label, lower, upper):
    if type(value) is not int or not lower <= value <= upper:
        raise ValueError(msg(
            '{label} must be an integer between {lower} and {upper}.',
            label=label, lower=lower, upper=upper))
    return value


def position(value, label):
    if (
        not isinstance(value, (tuple, list))
        or len(value) != 2
        or not all(type(n) in (int, float) and math.isfinite(n) for n in value)
    ):
        raise ValueError(msg('{label} requires finite X and Y coordinates.', label=label))
    return value


def navigable_pixel(grid, free, coords, label):
    p = grid.pixel(position(coords, label))
    if not (0 <= p[0] < grid.width and 0 <= p[1] < grid.height):
        raise ValueError(msg('{label} is outside the map.', label=label))
    if not free[int(p[1]), int(p[0])]:
        raise ValueError(msg(
            '{label} is inside an obstacle, unknown area or inflation zone.', label=label))
    return p


def visible(free, a, b):
    """Traverse the cells intersected by a segment, including both sides of corners."""
    x, y = map(math.floor, a)
    tx, ty = map(math.floor, b)
    dx, dy = b[0] - a[0], b[1] - a[1]
    sx, sy = (1 if dx > 0 else -1), (1 if dy > 0 else -1)
    ix = abs(1 / dx) if dx else math.inf
    iy = abs(1 / dy) if dy else math.inf
    nx = abs((x + (dx > 0) - a[0]) / dx) if dx else math.inf
    ny = abs((y + (dy > 0) - a[1]) / dy) if dy else math.inf
    while (x, y) != (tx, ty):
        if y == ty or (x != tx and nx < ny - 1e-10):
            x += sx
            nx += ix
        elif x == tx or ny < nx - 1e-10:
            y += sy
            ny += iy
        else:
            if not free[y, x + sx] or not free[y + sy, x]:
                return False
            x, y = x + sx, y + sy
            nx, ny = nx + ix, ny + iy
        if not free[y, x]:
            return False
    return True


def grid_graph(free):
    """Build eight-connected edges. A diagonal requires both side cells to be free."""
    h, w = free.shape
    ids = np.arange(h * w, dtype=np.int32).reshape(h, w)
    starts, ends, weights = [], [], []
    for dx, dy in ((1, 0), (0, 1), (1, 1), (-1, 1)):
        a = (slice(0, h - dy), slice(max(0, -dx), min(w, w - dx)))
        b = (slice(dy, h), slice(max(0, dx), min(w, w + dx)))
        mask = free[a] & free[b]
        if dx and dy:
            mask &= free[a[0], b[1]] & free[b[0], a[1]]
        mask = mask.astype(bool)
        src, dst = ids[a][mask], ids[b][mask]
        starts.extend((src, dst))
        ends.extend((dst, src))
        weights.append(np.full(2 * len(src), math.hypot(dx, dy)))
    return coo_matrix(
        (np.concatenate(weights), (np.concatenate(starts), np.concatenate(ends))),
        shape=(h * w, h * w),
    ).tocsr()


def simplify(free, path):
    result = [path[0]]
    i = 0
    while i < len(path) - 1:
        low, high = i + 1, len(path) - 1
        while low < high:
            mid = (low + high + 1) // 2
            if visible(free, path[i], path[mid]):
                low = mid
            else:
                high = mid - 1
        i = low
        result.append(path[i])
    return result


def leg_paths(free, points, robots):
    paths = {}
    graph = None
    width = free.shape[1]
    cells = [int(p[1]) * width + int(p[0]) for p in points]
    for i, start in enumerate(points):
        predecessors = None
        for j in range(max(i + 1, robots), len(points)):
            end = points[j]
            if visible(free, start, end):
                path = [start, end]
            else:
                if graph is None:
                    graph = grid_graph(free)
                if predecessors is None:
                    _, predecessors = dijkstra(graph, indices=cells[i], return_predecessors=True)
                cell = cells[j]
                if predecessors[cell] < 0:
                    continue
                backward = [end]
                while cell != cells[i]:
                    backward.append([cell % width + 0.5, cell // width + 0.5])
                    cell = int(predecessors[cell])
                backward.extend(([cell % width + 0.5, cell // width + 0.5], start))
                path = simplify(free, backward[::-1])
            paths[i, j] = path
            paths[j, i] = path[::-1]
    return paths


def allocate(travel_ms, service_ms, demands, capacities, seconds):
    vehicles, count = len(capacities), len(capacities) + len(demands)
    ends = list(range(count, count + vehicles))
    manager = pywrapcp.RoutingIndexManager(
        count + vehicles, vehicles, list(range(vehicles)), ends
    )
    model = pywrapcp.RoutingModel(manager)
    horizon = max(travel_ms.values(), default=0) * len(demands) + sum(service_ms) + 1
    service = [0] * vehicles + service_ms + [0] * vehicles

    def cost(a, b):
        i, j = manager.IndexToNode(a), manager.IndexToNode(b)
        # Charge service on departure, including the last task's arc to the open end.
        travel = 0 if j >= count or i == j else travel_ms.get((i, j), horizon + 1)
        return service[i] + travel

    transit = model.RegisterTransitCallback(cost)
    model.SetArcCostEvaluatorOfAllVehicles(transit)
    model.AddDimension(transit, 0, horizon, True, 'Time')
    model.GetDimensionOrDie('Time').SetGlobalSpanCostCoefficient(10000)
    loads = [0] * vehicles + demands + [0] * vehicles
    demand = model.RegisterUnaryTransitCallback(lambda i: loads[manager.IndexToNode(i)])
    model.AddDimensionWithVehicleCapacity(demand, 0, capacities, True, 'Load')
    params = pywrapcp.DefaultRoutingSearchParameters()
    params.first_solution_strategy = (
        routing_enums_pb2.FirstSolutionStrategy.PARALLEL_CHEAPEST_INSERTION
    )
    params.local_search_metaheuristic = (
        routing_enums_pb2.LocalSearchMetaheuristic.GUIDED_LOCAL_SEARCH
    )
    params.time_limit.seconds = seconds
    solution = model.SolveWithParameters(params)
    if not solution:
        raise ValueError(msg(
            'No feasible assignment. Check capacity in each region and task loads, '
            'or allow more time.'))
    orders = []
    for vehicle in range(vehicles):
        route = []
        idx = solution.Value(model.NextVar(model.Start(vehicle)))
        while not model.IsEnd(idx):
            route.append(manager.IndexToNode(idx))
            idx = solution.Value(model.NextVar(idx))
        orders.append(route)
    return orders


def plan(grid, robots, tasks, seconds, inflation):
    started = time.monotonic()
    integer(seconds, msg('Solver time limit (seconds)'), 1, 120)
    integer(inflation, msg('Inflation diameter (pixels)'), 1, 101)
    if not isinstance(robots, list) or not 1 <= len(robots) <= 32:
        raise ValueError(msg('A mission needs 1 to 32 robots.'))
    if not isinstance(tasks, list) or not 1 <= len(tasks) <= 128:
        raise ValueError(msg('A mission needs 1 to 128 tasks.'))
    free = grid.inflated(inflation)
    points, capacities, demands = [], [], []
    for entries, field, amounts, kind in (
        (robots, 'capacity', capacities, msg('Robot')),
        (tasks, 'demand', demands, msg('Task')),
    ):
        for index, entry in enumerate(entries, 1):
            label = f'{kind} {index}'
            if not isinstance(entry, dict):
                raise ValueError(msg('Invalid format for {label}.', label=label))
            quantity = msg('{label} quantity', label=label)
            amounts.append(integer(entry.get(field), quantity, 1, 1000000))
            points.append(navigable_pixel(grid, free, entry.get('position'), label))
    if sum(demands) > sum(capacities) or max(demands) > max(capacities):
        raise ValueError(msg('Insufficient capacity. Adjust robot capacities or task demands.'))
    dwell = [dwell_seconds(t.get('dwell_seconds', 0), msg('Task {i}', i=i))
             for i, t in enumerate(tasks, 1)]
    n = len(robots)
    paths = leg_paths(free, points, n)
    lengths = {
        k: sum(math.dist(a, b) for a, b in zip(p, p[1:])) * grid.resolution
        for k, p in paths.items()
    }
    for j in range(n, len(points)):
        if not any((i, j) in paths for i in range(n)):
            raise ValueError(msg(
                'Task {number} is unreachable from every robot start.', number=j - n + 1))
    orders = allocate(
        {k: round(v / PLANNING_SPEED_MPS * 1000) for k, v in lengths.items()},
        [round(s * 1000) for s in dwell], demands, capacities, seconds,
    )
    routes = []
    for i, order in enumerate(orders):
        path, stops, distance, prev = [points[i]], [], 0.0, i
        for node in order:
            leg = paths[prev, node]
            distance += lengths[prev, node]
            path.extend(leg[1:])
            target = tasks[node - n]['position']
            approach_from = grid.world(leg[-2])
            dx, dy = target[0] - approach_from[0], target[1] - approach_from[1]
            angle = math.atan2(dy, dx)
            offset = min(1.0, math.hypot(dx, dy))
            stops.append(
                {
                    'task': node - n + 1,
                    'dwell_seconds': dwell[node - n],
                    'path_index': len(path) - 1,
                    'target': target,
                    'approach': [
                        target[0] - offset * math.cos(angle),
                        target[1] - offset * math.sin(angle),
                    ],
                    'quat_z': math.sin(angle / 2),
                    'quat_w': math.cos(angle / 2),
                }
            )
            prev = node
        service_time = sum(dwell[node - n] for node in order)
        routes.append(
            {
                'robot': robots[i]['name'],
                'path': path,
                'stops': stops,
                'distance': distance,
                'dwell_seconds': service_time,
                'estimated_seconds': distance / PLANNING_SPEED_MPS + service_time,
                'load': sum(demands[node - n] for node in order),
                'capacity': capacities[i],
            }
        )
    return {
        'routes': routes,
        'total': sum(r['distance'] for r in routes),
        'longest': max(r['distance'] for r in routes),
        'makespan_seconds': max(r['estimated_seconds'] for r in routes),
        'planning_speed_mps': PLANNING_SPEED_MPS,
        'elapsed': time.monotonic() - started,
    }
