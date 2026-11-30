"""Read occupancy maps and convert between image-edge and world coordinates."""

import math
from pathlib import Path

import cv2
import numpy as np
import yaml


def resource_path(path):
    """Resolve source, pip-installed and ament-installed package resources."""
    path = Path(path).expanduser()
    candidates = [path, Path(__file__).parent / path]
    if not path.is_absolute():
        try:
            from ament_index_python.packages import get_package_share_directory

            candidates.append(Path(get_package_share_directory('cvrp_planner')) / path)
        except (ImportError, LookupError):
            pass
    for candidate in candidates:
        if candidate.is_file():
            return candidate.resolve()
    raise FileNotFoundError(f'找不到文件 {path}')


class OccupancyMap:

    def __init__(self, path, params):
        self.path = resource_path(path)
        is_yaml = self.path.suffix.lower() in ('.yaml', '.yml')
        meta = yaml.safe_load(self.path.read_text()) if is_yaml else {}
        image_path = self.path.parent / meta['image'] if is_yaml else self.path
        image = cv2.imread(str(image_path), cv2.IMREAD_GRAYSCALE)
        if image is None:
            raise ValueError(f'无法读取地图图像 {image_path}')
        self.height, self.width = image.shape
        if is_yaml:
            self.resolution = float(meta['resolution'])
            x, y, self.yaw = (float(n) for n in meta['origin'])
            self.anchor = (0, self.height)
            self.origin = (x, y)
        else:
            self.resolution = params['real_length'] / self.width
            self.yaw = 0.0
            self.anchor = params['origin_pixel']
            self.origin = params['origin_world']
        if self.resolution <= 0 or not all(
            map(
                math.isfinite,
                (
                    self.resolution,
                    self.yaw,
                    *self.anchor,
                    *self.origin,
                ),
            )
        ):
            raise ValueError('地图分辨率或原点无效')
        self.cos, self.sin = math.cos(self.yaw), math.sin(self.yaw)
        if meta.get('mode', 'trinary') not in ('trinary', 'scale'):
            raise ValueError('支持 trinary 和 scale 占据地图')
        occupancy = (image if meta.get('negate', 0) else 255 - image) / 255
        free, occupied = meta.get('free_thresh', 0.5), meta.get('occupied_thresh', 0.65)
        if not 0 <= free < occupied <= 1:
            raise ValueError('地图占据阈值无效')
        self.free = (occupancy < free).astype(np.uint8)
        self.occupied = occupancy > occupied

    def pixel(self, point):
        x, y = (point[i] - self.origin[i] for i in range(2))
        return [
            self.anchor[0] + (self.cos * x + self.sin * y) / self.resolution,
            self.anchor[1] + (self.sin * x - self.cos * y) / self.resolution,
        ]

    def world(self, pixel):
        x = (pixel[0] - self.anchor[0]) * self.resolution
        y = (self.anchor[1] - pixel[1]) * self.resolution
        return [
            self.origin[0] + self.cos * x - self.sin * y,
            self.origin[1] + self.sin * x + self.cos * y,
        ]

    def inflated(self, size):
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (size, size))
        return cv2.erode(self.free, kernel, borderType=cv2.BORDER_CONSTANT, borderValue=0)
