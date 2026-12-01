"""Encode one synchronized H.264 recording per camera without caching frame sequences."""

import os
from pathlib import Path
import subprocess

from mission_language import msg


FPS = 30
SIZE = (960, 540)


class MissionVideos:

    def __init__(self, directory, names):
        self.directory = directory
        tracks = [('overview.mp4', msg('Warehouse overview')), ('map.mp4', msg('Fleet map'))]
        tracks.extend((f'robot-{i + 1}.mp4', msg('Chase · ') + n) for i, n in enumerate(names))
        self.tracks = [{'file': file, 'label': label} for file, label in tracks]
        self.encoders = []
        self.frames = 0

    def __enter__(self):
        env = os.environ.copy()
        # The standalone Kit runtime bundles libraries for its own interpreter.
        env.pop('LD_LIBRARY_PATH', None)
        env.pop('LD_PRELOAD', None)
        try:
            for track in self.tracks:
                self.encoders.append(subprocess.Popen([
                    'ffmpeg', '-hide_banner', '-loglevel', 'error', '-nostdin', '-y',
                    '-f', 'rawvideo', '-pixel_format', 'rgb24',
                    '-video_size', f'{SIZE[0]}x{SIZE[1]}', '-framerate', str(FPS),
                    '-i', 'pipe:0', '-an', '-filter_threads', '1', '-c:v', 'libx264',
                    '-threads', '1', '-preset', 'veryfast', '-crf', '21',
                    '-pix_fmt', 'yuv420p', '-movflags', '+faststart', '-f', 'mp4',
                    str(self.directory / (track['file'] + '.part')),
                ], stdin=subprocess.PIPE, env=env))
        except BaseException:
            self.close()
            raise
        return self

    def write(self, index, image):
        self.encoders[index].stdin.write(image.tobytes())

    def finish(self):
        for encoder in self.encoders:
            encoder.stdin.close()
        if any(encoder.wait() != 0 for encoder in self.encoders):
            raise RuntimeError(msg(
                'Video encoding failed. Check the run log and free disk space.'))
        for track in self.tracks:
            path = self.directory / track['file']
            Path(str(path) + '.part').replace(path)
        return self.tracks

    def close(self):
        for encoder in self.encoders:
            if encoder.poll() is None:
                encoder.kill()
            encoder.wait()
            if not encoder.stdin.closed:
                try:
                    encoder.stdin.close()
                except BrokenPipeError:
                    pass
        for track in self.tracks:
            (self.directory / (track['file'] + '.part')).unlink(missing_ok=True)

    def __exit__(self, *_):
        self.close()
