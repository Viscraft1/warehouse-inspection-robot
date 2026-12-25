"""Map-bound patrol points and a cancellation-safe sequential mission."""
import hashlib
import math
import os
from pathlib import Path
import sys

from PIL import Image, ImageChops, ImageFilter
import yaml

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO/'simulation/warehouse'))
from make_keepout import has_shelf_clearance


class PatrolMap:
    def __init__(self, path):
        self.path = Path(path).resolve()
        self.meta = yaml.safe_load(self.path.read_text())
        if self.meta.get('negate', 0) or self.meta['origin'][2] != 0:
            raise ValueError('Only unrotated, non-negated maps are supported')
        image_path = self.path.parent/self.meta['image']
        self.image = Image.open(image_path).convert('L')
        self.safe = self.image.point(lambda p: 255 if p >= 250 else 0)
        digest = hashlib.sha256(self.path.read_bytes()+image_path.read_bytes())
        mask_path = self.path.with_name(self.path.stem+'_keepout.yaml')
        self.mask = None
        if mask_path.exists():
            meta = yaml.safe_load(mask_path.read_text())
            if any(meta[k] != self.meta[k] for k in ('origin', 'resolution')):
                raise ValueError('Keepout geometry differs from map')
            image = mask_path.parent/meta['image']
            self.mask = Image.open(image).convert('L')
            if self.mask.size != self.image.size:
                raise ValueError('Keepout dimensions differ from map')
            digest.update(mask_path.read_bytes()+image.read_bytes())
            margin = 2*math.ceil(.05/self.meta['resolution'])+1
            self.safe = ImageChops.darker(self.safe, self.mask.filter(ImageFilter.MinFilter(margin)))
        self.fingerprint = digest.hexdigest()

    def world(self, px, py):
        res = self.meta['resolution']
        return (self.meta['origin'][0]+px*res,
                self.meta['origin'][1]+(self.image.height-py)*res)

    def pixel(self, x, y):
        res = self.meta['resolution']
        return ((x-self.meta['origin'][0])/res,
                self.image.height-(y-self.meta['origin'][1])/res)

    def validate(self, points):
        if not isinstance(points, list) or len(points) > 100:
            raise ValueError('巡检点必须为列表，最多 100 个')
        for p in points:
            if not isinstance(p, dict) or set(p) != {'x', 'y', 'yaw'}:
                raise ValueError('巡检点需要 x、y、yaw')
            if not all(type(v) in (float, int) and math.isfinite(v) for v in p.values()):
                raise ValueError('巡检点坐标必须为有限数值')
            px, py = self.pixel(p['x'], p['y'])
            radius = .30/self.meta['resolution']
            if not (radius < px < self.image.width-radius and radius < py < self.image.height-radius):
                raise ValueError('巡检点过于靠近地图边缘')
            if not has_shelf_clearance(self.safe, self.meta, p['x'], p['y']):
                raise ValueError('该位置靠近障碍、未知区域或货架，请选更宽敞的位置')

    def load(self, path):
        path = Path(path)
        if not path.exists():
            return []
        data = yaml.safe_load(path.read_text())
        if not isinstance(data, dict) or data.get('map_sha256') != self.fingerprint:
            raise ValueError('已保存路线不属于当前地图，禁止沿用')
        self.validate(data['points'])
        return data['points']

    def save(self, path, points):
        self.validate(points)
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        temporary = path.with_suffix('.tmp')
        temporary.write_text(yaml.safe_dump(dict(map_sha256=self.fingerprint,
                            map=self.path.name, points=points)), encoding='utf-8')
        os.replace(temporary, path)


class Patrol:
    def __init__(self):
        self.running = False
        self.generation = 0
        self.index = 0

    def start(self, points):
        if self.running or not points:
            raise ValueError('任务正在运行，或尚未设置巡检点')
        self.points = [dict(p) for p in points]
        self.generation += 1
        self.index = 0
        self.running = True
        return self.generation, self.points[0]

    def stop(self):
        self.running = False
        self.generation += 1

    def advance(self, generation, success):
        if not self.running or generation != self.generation:
            return None
        if not success:
            self.stop()
            return None
        self.index += 1
        if self.index == len(self.points):
            self.running = False
            return None
        return self.generation, self.points[self.index]
