"""Configuration shared by the browser editor and ROS executables."""

import ast
import json
import math
import os
from pathlib import Path
import re

import yaml

from .language import msg
from .map_loader import OccupancyMap, resource_path

DEFAULT_MAP = 'maps/manual_map_from_MAP.yaml'
DEFAULT_PARAMS = 'params/params.yaml'
DEFAULTS = {
    'real_length': 50.0,
    'origin_pixel': '[0, 0]',
    'origin_world': '[0.0, 0.0]',
    'robot_names': '[]',
    'robot_pose_topics': '[]',
    'robot_pose_type': 'pose_with_covariance_stamped',
    'robot_starts': '[]',
    'use_robot_starts_as_world_pose': False,
    'manual_start_robots': '[]',
    'odometry_is_relative': False,
    'odometry_origin_positions': '[]',
    'odometry_origin_yaws_deg': '[]',
    'customers': '[]',
    'demands': '[]',
    'task_dwell_seconds': '[]',
    'num_vehicles': 0,
    'vehicle_capacities': '[]',
    'follow_waypoints_actions': '[]',
    'auto_dispatch': True,
    'calculating_time': 10,
    'inflate_size': 0,
    'inflation_size': 0,
    'map_path': DEFAULT_MAP,
    'frame_id': 'map',
    'pose_wait_timeout': 10.0,
    'nav2_wait_timeout': 15.0,
    'visualize': False,
    'output_dir': '',
}


def output_dir(params):
    return Path(
        params['output_dir']
        or Path(os.environ.get('ROS_HOME', Path.home() / '.ros')) / 'cvrp_planner'
    ).expanduser()


def read_params(path):
    path = resource_path(path)
    data = yaml.safe_load(path.read_text())
    params = dict(DEFAULTS, **data['cvrp_planner_node']['ros__parameters'])
    candidate = path.parent / (params['map_path'] or DEFAULT_MAP)
    if candidate.is_file():
        params['map_path'] = str(candidate.resolve())
    return params


def ros_params(node, defaults=None):
    values = node.declare_parameters('', list((defaults or DEFAULTS).items()))
    return {p.name: p.value for p in values}


def items(params, key):
    val = params[key]
    if isinstance(val, str):
        val = ast.literal_eval(val) if val.strip() else []
    if not isinstance(val, list):
        raise ValueError(f'{key} 应为列表')
    return val


def dwell_seconds(value, label):
    if type(value) not in (int, float) or not 0 <= value <= 86400:
        raise ValueError(msg(
            '{label} dwell time must be a number between 0 and 86400 seconds.', label=label))
    return value


class Scenario:

    def __init__(self, params):
        self.params = params.copy()
        self.grid = OccupancyMap(
            params['map_path'] or DEFAULT_MAP,
            {
                'real_length': params['real_length'],
                'origin_pixel': items(params, 'origin_pixel'),
                'origin_world': items(params, 'origin_world'),
            },
        )
        starts = items(params, 'robot_starts')
        names = items(params, 'robot_names') or [
            f'robot_{i}' for i in range(len(starts) or params['num_vehicles'])
        ]
        self.names = [name.strip('/') for name in names]
        if not self.names or len(set(self.names)) != len(self.names) or '' in self.names:
            raise ValueError('机器人名称必须非空且唯一')
        n = len(self.names)
        self.starts = starts or [None] * n
        caps = items(params, 'vehicle_capacities')
        if len(self.starts) != n or len(caps) != n:
            raise ValueError('起点或容量的数量与机器人数量不一致')
        self.pose_type = params['robot_pose_type']
        suffixes = {
            'odometry': 'chassis/odom',
            'pose_stamped': 'pose',
            'pose_with_covariance_stamped': 'amcl_pose',
        }
        if self.pose_type not in suffixes:
            raise ValueError(f'未知位姿类型 {self.pose_type}')
        self.pose_suffix = suffixes[self.pose_type]
        self.topics = items(params, 'robot_pose_topics') or [
            f'/{name}/{self.pose_suffix}' for name in self.names
        ]
        self.actions = items(params, 'follow_waypoints_actions') or [
            f'/{name}/follow_waypoints' for name in self.names
        ]
        if len(self.topics) != n or len(self.actions) != n:
            raise ValueError('话题或 action 数量与机器人数量不一致')
        self.origins = items(params, 'odometry_origin_positions') or self.starts
        self.yaws = items(params, 'odometry_origin_yaws_deg') or [0] * n
        if params['odometry_is_relative'] and (
            self.pose_type != 'odometry'
            or len(self.origins) != n
            or None in self.origins
            or len(self.yaws) != n
        ):
            raise ValueError('相对里程计需要每台机器人的出生位置和朝向')
        customers, demands = items(params, 'customers'), items(params, 'demands')
        if len(customers) != len(demands):
            raise ValueError('任务点数量与需求数量不一致')
        dwell = items(params, 'task_dwell_seconds') or [0] * len(customers)
        if len(dwell) != len(customers):
            raise ValueError('任务点数量与停留时间数量不一致')
        self.manual_names = set(items(params, 'manual_start_robots'))
        if self.manual_names.difference(self.names):
            raise ValueError('手动起点的机器人必须在车队中')
        self.draft = {
            'robots': [
                {'name': name, 'position': start, 'capacity': cap,
                 'manual': name in self.manual_names}
                for name, start, cap in zip(self.names, self.starts, caps)
            ],
            'tasks': [{'position': p, 'demand': d,
                       'dwell_seconds': dwell_seconds(s, msg('Task {i}', i=i))}
                      for i, (p, d, s) in enumerate(zip(customers, demands, dwell), 1)],
            'seconds': params['calculating_time'],
            'inflation': params['inflate_size'] or params['inflation_size'] or 10,
        }

    def world_pose(self, i, x, y):
        if not self.params['odometry_is_relative']:
            return [x, y]
        yaw = math.radians(self.yaws[i])
        c, s = math.cos(yaw), math.sin(yaw)
        ox, oy = self.origins[i]
        return [ox + c * x - s * y, oy + s * x + c * y]

    def yaml(self, draft):
        robots = draft['robots']
        names = [r['name'] for r in robots]

        def aligned(values, fallback):
            by_name = dict(zip(self.names, values))
            return json.dumps([by_name.get(r['name'], fallback(r)) for r in robots])

        params = dict(
            self.params,
            map_path=(DEFAULT_MAP if self.grid.path == resource_path(DEFAULT_MAP)
                      else str(self.grid.path)),
            calculating_time=draft['seconds'],
            inflate_size=draft['inflation'],
            customers=json.dumps([t['position'] for t in draft['tasks']]),
            demands=json.dumps([t['demand'] for t in draft['tasks']]),
            task_dwell_seconds=json.dumps([t.get('dwell_seconds', 0) for t in draft['tasks']]),
            num_vehicles=len(robots),
            robot_names=json.dumps(names),
            robot_starts=json.dumps([r['position'] for r in robots]),
            vehicle_capacities=json.dumps([r['capacity'] for r in robots]),
            manual_start_robots=json.dumps([r['name'] for r in robots if r.get('manual')]),
            robot_pose_topics=aligned(self.topics, lambda r: f"/{r['name']}/{self.pose_suffix}"),
            follow_waypoints_actions=aligned(
                self.actions, lambda r: f"/{r['name']}/follow_waypoints"
            ),
            odometry_origin_yaws_deg=aligned(self.yaws, lambda r: 0.0),
        )
        if params['odometry_is_relative'] or items(self.params, 'odometry_origin_positions'):
            params['odometry_origin_positions'] = aligned(self.origins, lambda r: r['position'])
        return yaml.safe_dump(
            {
                name: {'ros__parameters': dict(params)}
                for name in ('params_generator', 'cvrp_planner_node')
            },
            sort_keys=False,
            allow_unicode=True,
        )

    def validate_fleet(self, robots):
        if not isinstance(robots, list):
            raise ValueError(msg('Invalid fleet list'))
        seen = set()
        for r in robots:
            name = r.get('name') if isinstance(r, dict) else None
            if not isinstance(name, str) or (name not in self.names and not re.fullmatch(
                r'[a-zA-Z_][a-zA-Z_0-9]*(/[a-zA-Z_][a-zA-Z_0-9]*)*', name
            )):
                raise ValueError(msg('Use a valid ROS namespace for each robot name.'))
            if name in seen:
                raise ValueError(msg('Duplicate robot name: {name}', name=name))
            if not isinstance(r.get('manual', False), bool):
                raise ValueError(msg('Invalid robot start source'))
            seen.add(name)
