"""Store editable mission presets on this machine, scoped to the calibrated map."""

from contextlib import closing
import json
import os
from pathlib import Path
import sqlite3

from .config import dwell_seconds
from .planner import integer, position


class Presets:

    def __init__(self, map_key):
        root = Path(os.environ.get('ROS_HOME', Path.home() / '.ros'))
        self.path = root / 'cvrp_planner' / 'presets.sqlite3'
        self.map_key = map_key

    def entries(self):
        if not self.path.is_file():
            return []
        with closing(self.connect()) as db:
            rows = db.execute('SELECT name, version, draft FROM presets WHERE map=? ORDER BY name',
                              (self.map_key,))
            return [{'name': n, 'version': v, 'draft': json.loads(d)} for n, v, d in rows]

    def connect(self):
        self.path.parent.mkdir(parents=True, exist_ok=True)
        db = sqlite3.connect(self.path)
        db.execute('CREATE TABLE IF NOT EXISTS presets (map TEXT, name TEXT, version INTEGER, '
                   'draft TEXT NOT NULL, PRIMARY KEY(map, name))')
        return db

    def save(self, data, scenario):
        if not isinstance(data, dict):
            raise ValueError('配置格式无效')
        name = data.get('name')
        if not isinstance(name, str) or not 1 <= len(name.strip()) <= 64:
            raise ValueError('请输入 1 至 64 个字符的配置名称')
        name = name.strip()
        version = data.get('version')
        if version is not None:
            integer(version, '配置版本', 1, 2**31-1)
        draft = data.get('draft')
        required = {'robots', 'tasks', 'seconds', 'inflation'}
        if not isinstance(draft, dict) or set(draft) != required:
            raise ValueError('配置参数不完整')
        integer(draft['seconds'], '求解时限', 1, 120)
        integer(draft['inflation'], '膨胀核尺寸', 1, 101)
        scenario.validate_fleet(draft['robots'])
        integer(len(draft['robots']), '机器人数量', 0, 32)
        for robot in draft['robots']:
            integer(robot.get('capacity'), '运力', 1, 1000000)
            if robot.get('position') is not None:
                position(robot['position'], '机器人')
        if not isinstance(draft['tasks'], list) or len(draft['tasks']) > 128:
            raise ValueError('每套配置最多保存 128 个任务点')
        for task in draft['tasks']:
            if not isinstance(task, dict):
                raise ValueError('任务点格式无效')
            position(task.get('position'), '任务点')
            integer(task.get('demand'), '任务需求', 1, 1000000)
            dwell_seconds(task.get('dwell_seconds', 0), '任务点')
        encoded = json.dumps(draft, allow_nan=False, ensure_ascii=False)
        with closing(self.connect()) as db, db:
            if version is None:
                try:
                    db.execute('INSERT INTO presets VALUES (?, ?, 1, ?)',
                               (self.map_key, name, encoded))
                except sqlite3.IntegrityError as exc:
                    raise ValueError('已有同名配置，请换个名称，或选择已有配置覆盖保存') from exc
            else:
                updated = db.execute('UPDATE presets SET draft=?, version=version+1 '
                                     'WHERE map=? AND name=? AND version=?',
                                     (encoded, self.map_key, name, version))
                if not updated.rowcount:
                    raise ValueError('配置已在其他窗口修改，请重新载入后再保存，或另存为新配置')
        return {'name': name, 'version': (version or 0) + 1, 'draft': draft}
