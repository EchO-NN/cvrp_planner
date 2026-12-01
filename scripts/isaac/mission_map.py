"""Draw the occupancy map and measured fleet poses for both the live view and MP4."""

import math
from pathlib import Path

from mission_video import SIZE
from PIL import Image, ImageDraw, ImageFont


class MissionMap:

    def __init__(self, directory, spec, palette):
        self.colors = [tuple(round(c * 165) for c in rgb) for rgb in palette]
        self.robots = spec['robots']
        self.tasks = spec['tasks']
        with Image.open(directory / 'map.png') as source:
            image = source.convert('RGB')
        self.portrait = image.height > image.width
        if self.portrait:
            image = image.transpose(Image.Transpose.ROTATE_270)
        self.paths = Image.new('RGB', SIZE, 'white')
        image.thumbnail((SIZE[0] - 32, SIZE[1] - 86), Image.Resampling.NEAREST)
        self.width, self.height = image.size
        self.left = (SIZE[0] - self.width) // 2
        self.top = 45 + (SIZE[1] - 86 - self.height) // 2
        self.paths.paste(image, (self.left, self.top))
        corners = spec['bounds']
        self.origin = corners[0]
        self.axes = []
        for corner in (corners[1], corners[3]):
            x, y = (corner[j] - self.origin[j] for j in range(2))
            self.axes.append((x / (x*x + y*y), y / (x*x + y*y)))
        border = (self.left, self.top, self.left+self.width-1, self.top+self.height-1)
        ImageDraw.Draw(self.paths).rectangle(border, outline='#b6bfc2')
        self.last = [self.project(r['start']) for r in self.robots]
        font = Path('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')
        self.zh = spec.get('language', 'zh-CN') == 'zh-CN' and font.is_file()
        self.font = ImageFont.truetype(str(font) if self.zh else 'DejaVuSans.ttf', 14)
        self.title = ImageFont.truetype(str(font) if self.zh else 'DejaVuSans.ttf', 21)

    def color(self, index):
        return self.colors[index % len(self.colors)]

    def project(self, xy):
        x, y = (xy[i] - self.origin[i] for i in range(2))
        u, v = (a*x + b*y for a, b in self.axes)
        u, v = (v, u) if self.portrait else (u, 1-v)
        return (round(self.left + u*self.width), round(self.top + v*self.height))

    def status_label(self, status):
        labels = {'moving': '行驶中', 'turning': '对准航点', 'idle': '待命', 'done': '任务完成',
                  'paused': '已暂停', 'stopped': '已停止', 'blocked': '受阻',
                  'dwelling': '到点等待', 'braking': '正在停车'}
        english = {'dwelling': 'Waiting', 'done': 'Complete', 'turning': 'Turning'}
        return labels[status] if self.zh else english.get(status, status.capitalize())

    def camera_status(self, image, telemetry, elapsed, phase, view):
        draw = ImageDraw.Draw(image)
        clock = ('仿真 ' if self.zh else 'Sim ') + f'{elapsed:.1f} s'
        phase_labels = {'running': '仿真运行中', 'paused': '仿真已暂停', 'completed': '仿真完成',
                        'stopped': '仿真结束', 'failed': '仿真受阻'}
        title = phase_labels[phase] if self.zh else 'Sim ' + phase
        progress = None
        if isinstance(view, int):
            row = telemetry[view]
            task = row['next_task']
            if phase in ('running', 'completed'):
                title = self.status_label(row['status'])
            if task is not None:
                title += f' · T{task}'
            detail = f"{row['name']}   {row['speed']:.2f} m/s"
            if row['dwell_remaining'] > 0:
                remaining = row['dwell_remaining']
                if self.zh:
                    title += f'   剩余 {remaining:.1f} 秒'
                else:
                    title += f'   {remaining:.1f} s left'
                duration = self.tasks[task - 1]['dwell_seconds']
                progress = 1 - min(1.0, remaining / duration)
        else:
            moving = sum(r['status'] in ('moving', 'turning', 'braking') for r in telemetry)
            waiting = sum(r['status'] == 'dwelling' for r in telemetry)
            detail = (f'行进 {moving} 台   到点等待 {waiting} 台' if self.zh else
                      f'{moving} navigating   {waiting} waiting')

        # Keep the image center clear. The clock and wait bar use physics time in live and MP4.
        right = max(268, int(draw.textlength(title, font=self.title)) + 38,
                    int(draw.textlength(detail + '    ' + clock, font=self.font)) + 38)
        right = min(right, image.width - 12)
        draw.rounded_rectangle((12, 12, right, 86), radius=8, fill='#142328')
        draw.text((24, 18), title, font=self.title, fill='#ffdb88' if progress is not None
                  else '#f5f8f6')
        draw.text((24, 53), detail, font=self.font, fill='#d9e6e6')
        draw.text((right-12, 53), clock, font=self.font, fill='#d9e6e6', anchor='ra')
        if progress is not None:
            draw.rectangle((24, 77, right-12, 80), fill='#425356')
            width = round((right-36) * progress)
            if width:
                draw.rectangle((24, 77, 24 + width, 80), fill='#ffcc69')

    def frame(self, telemetry, elapsed):
        traces = ImageDraw.Draw(self.paths)
        for i, robot in enumerate(telemetry):
            point = self.project(robot['xy'])
            if point != self.last[i]:
                traces.line((self.last[i], point), fill=self.color(i), width=3)
                self.last[i] = point
        image = self.paths.copy()
        draw = ImageDraw.Draw(image)
        for i, robot in enumerate(telemetry):
            path = [self.project(p) for p in robot['nav2_path']]
            offset = 0.0
            for a, b in zip(path, path[1:]):
                length = math.dist(a, b)
                at = 0.0
                while at < length - 1e-6:
                    ink = offset < 7
                    segment = min(length - at, (7 if ink else 12) - offset)
                    if ink:
                        start = tuple(x + (y-x)*at/length for x, y in zip(a, b))
                        end = tuple(x + (y-x)*(at+segment)/length for x, y in zip(a, b))
                        draw.line((start, end), fill=self.color(i), width=3)
                    at += segment
                    offset = (offset + segment) % 12
        done = {t for robot in telemetry for t in robot['done']}
        headline = '运行地图' if self.zh else 'Fleet map'
        tasks = '任务' if self.zh else 'Tasks'
        draw.text((16, 7), headline, font=self.title, fill='#182b32')
        summary = f'{elapsed:.1f} s     {tasks}  {len(done)} / {len(self.tasks)}'
        draw.text((SIZE[0]-16, 14), summary,
                  font=self.font, fill='#263940', anchor='rt')
        for i, task in enumerate(self.tasks, 1):
            x, y = self.project(task['position'])
            fill = '#89e09e' if i in done else '#f4d683'
            draw.ellipse((x-5, y-5, x+5, y+5), fill=fill, outline='#172729', width=2)
            draw.text((x+5, y+5), f'T{i}', font=self.font,
                      fill='#214335' if i in done else '#694213',
                      stroke_width=2, stroke_fill='white')
        for i, robot in enumerate(telemetry):
            x, y = self.last[i]
            wx, wy = robot['xy']
            ahead = self.project((wx + math.cos(robot['yaw']), wy + math.sin(robot['yaw'])))
            angle = math.atan2(ahead[1]-y, ahead[0]-x)
            arrow = [(x+r*math.cos(angle+a), y+r*math.sin(angle+a))
                     for r, a in ((10, 0), (7, 2.45), (7, -2.45))]
            draw.polygon(arrow, fill=self.color(i), outline='white')
            status = self.status_label(robot['status'])
            tag = f"{robot['name']}  {status}"
            if robot['next_task'] is not None:
                tag += f"  → T{robot['next_task']}"
            if robot['status'] == 'dwelling':
                tag += f"  {robot['dwell_remaining']:.1f} s"
            label_x = min(x+11, SIZE[0] - 6 - draw.textlength(tag, font=self.font))
            draw.text((max(4, label_x), max(37, y-22)), tag, font=self.font, fill='#192d36',
                      stroke_width=2, stroke_fill='white')
        legend = ('虚线  Nav2 当前路径      实线  实际轨迹      ▲  车头朝向      黄点  未完成      绿点  已完成'
                  if self.zh else 'Dashed: Nav2 path     Solid: driven path     Triangle: heading'
                  '     Yellow: pending     Green: completed')
        draw.text((16, SIZE[1]-30), legend, font=self.font, fill='#3a4e53')
        return image
