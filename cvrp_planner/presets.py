"""Store editable mission presets on this machine, scoped to the calibrated map."""

from contextlib import closing
import json
import os
from pathlib import Path
import sqlite3

from .config import dwell_seconds
from .language import msg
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
            raise ValueError(msg('Invalid preset format'))
        name = data.get('name')
        if not isinstance(name, str) or not 1 <= len(name.strip()) <= 64:
            raise ValueError(msg('Enter a configuration name between 1 and 64 characters.'))
        name = name.strip()
        version = data.get('version')
        if version is not None:
            integer(version, msg('Preset version'), 1, 2**31-1)
        draft = data.get('draft')
        required = {'robots', 'tasks', 'seconds', 'inflation'}
        if not isinstance(draft, dict) or set(draft) != required:
            raise ValueError(msg('Missing configuration parameters'))
        integer(draft['seconds'], msg('Solver time limit'), 1, 120)
        integer(draft['inflation'], msg('Inflation diameter'), 1, 101)
        scenario.validate_fleet(draft['robots'])
        integer(len(draft['robots']), msg('Robot count'), 0, 32)
        for robot in draft['robots']:
            integer(robot.get('capacity'), msg('Capacity'), 1, 1000000)
            if robot.get('position') is not None:
                position(robot['position'], msg('Robot'))
        if not isinstance(draft['tasks'], list) or len(draft['tasks']) > 128:
            raise ValueError(msg('Each preset can contain up to 128 tasks.'))
        for task in draft['tasks']:
            if not isinstance(task, dict):
                raise ValueError(msg('Invalid task format'))
            position(task.get('position'), msg('Task'))
            integer(task.get('demand'), msg('Task demand'), 1, 1000000)
            dwell_seconds(task.get('dwell_seconds', 0), msg('Task'))
        encoded = json.dumps(draft, allow_nan=False, ensure_ascii=False)
        with closing(self.connect()) as db, db:
            if version is None:
                try:
                    db.execute('INSERT INTO presets VALUES (?, ?, 1, ?)',
                               (self.map_key, name, encoded))
                except sqlite3.IntegrityError as exc:
                    raise ValueError(msg(
                        'This name is in use. Choose another name or overwrite the '
                        'existing preset.')) from exc
            else:
                updated = db.execute('UPDATE presets SET draft=?, version=version+1 '
                                     'WHERE map=? AND name=? AND version=?',
                                     (encoded, self.map_key, name, version))
                if not updated.rowcount:
                    raise ValueError(msg(
                        'This preset changed in another window. Reload it or save '
                        'as a new preset.'))
        return {'name': name, 'version': (version or 0) + 1, 'draft': draft}
