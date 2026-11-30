"""Read occupancy maps and convert between image-edge and world coordinates."""

import math
from pathlib import Path

import cv2
import numpy as np
import yaml


def resource_path(path):
    """Resolve source, pip-installed and ament-installed package resources."""
    path = Path(path).expanduser()
    package_dir = Path(__file__).parent
    relative = Path(*path.parts[1:]) if path.parts[:1] == ('cvrp_planner',) else path
    candidates = [path, package_dir / relative]
    if not path.is_absolute():
        try:
            from ament_index_python.packages import get_package_share_directory

            candidates.append(Path(get_package_share_directory('cvrp_planner')) / relative)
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
        image = cv2.imread(str(image_path), cv2.IMREAD_UNCHANGED)
        if image is None:
            raise ValueError(f'无法读取地图图像 {image_path}')
        self.height, self.width = image.shape[:2]
        full = np.iinfo(image.dtype).max
        opaque = True
        if image.ndim == 3:
            if image.shape[2] == 4:
                opaque = image[:, :, 3] == full
            image = image[:, :, :3].mean(axis=2)
        shade = image / full
        if is_yaml:
            self.resolution = float(meta['resolution'])
            origin = meta.get('origin', [0, 0, 0])
            if len(origin) not in (2, 3):
                raise ValueError('地图原点应包含 x、y 和可选的 yaw')
            x, y = map(float, origin[:2])
            self.yaw = float(origin[2]) if len(origin) == 3 else 0.0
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
        negate = str(meta.get('negate', 0)).lower()
        if negate not in ('0', '1', 'false', 'true'):
            raise ValueError('地图 negate 应为 0 或 1')
        occupancy = shade if negate in ('1', 'true') else 1 - shade
        free, occupied = meta.get('free_thresh', 0.5), meta.get('occupied_thresh', 0.65)
        if not 0 <= free < occupied <= 1:
            raise ValueError('地图占据阈值无效')
        self.free = ((occupancy < free) & opaque).astype(np.uint8)
        self.occupied = (occupancy > occupied) & opaque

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
