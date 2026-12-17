"""Single configuration source for the live vision prototype."""
from dataclasses import dataclass
from pathlib import Path
import json
from urllib.parse import urlsplit

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_CONFIG = ROOT / 'config' / 'settings.json'

@dataclass(frozen=True)
class CameraConfig:
    host: str
    port: int
    path: str
    timeout_s: float
    reconnect_s: float
    stale_s: float
    max_jpeg_bytes: int
    mirror_horizontal: bool

    @property
    def url(self):
        return f'http://{self.host}:{self.port}{self.path}'

    def __post_init__(self):
        if not isinstance(self.host, str) or not self.host or any(c in self.host for c in '/:@?# '):
            raise ValueError('camera.host must be an IPv4 address or hostname, without a URL or port')
        if type(self.port) is not int or not 1 <= self.port <= 65535:
            raise ValueError('camera.port must be 1..65535')
        if not isinstance(self.path, str) or not self.path.startswith('/') or self.path.startswith('//'):
            raise ValueError('camera.path must start with /')
        for field in ('timeout_s', 'reconnect_s', 'stale_s'):
            value = getattr(self, field)
            if not isinstance(value, (int, float)) or not 0 < value <= 120:
                raise ValueError(f'camera.{field} must be positive and <=120')
        if type(self.max_jpeg_bytes) is not int or not 1024 <= self.max_jpeg_bytes <= 20000000:
            raise ValueError('camera.max_jpeg_bytes out of range')
        if type(self.mirror_horizontal) is not bool:
            raise ValueError('camera.mirror_horizontal must be true or false')

@dataclass(frozen=True)
class VisionConfig:
    hsv_lower: list
    hsv_upper: list
    kernel_size: int
    min_area_px: float
    min_circularity: float
    min_aspect: float
    max_aspect: float
    centre_deadband: float

    def __post_init__(self):
        if len(self.hsv_lower) != 3 or len(self.hsv_upper) != 3:
            raise ValueError('HSV limits must each contain three integers')
        for lo, hi, cap in zip(self.hsv_lower, self.hsv_upper, (179,255,255)):
            if type(lo) is not int or type(hi) is not int or not 0 <= lo <= hi <= cap:
                raise ValueError('Invalid HSV range (OpenCV H=0..179, S/V=0..255)')
        if type(self.kernel_size) is not int or not 1 <= self.kernel_size <= 31 or self.kernel_size % 2 == 0:
            raise ValueError('vision.kernel_size must be odd, 1..31')
        if not self.min_area_px > 0 or not 0 < self.min_circularity <= 1:
            raise ValueError('Invalid area/circularity')
        if not 0 < self.min_aspect <= self.max_aspect or not 0 < self.centre_deadband < 1:
            raise ValueError('Invalid aspect/deadband')

@dataclass(frozen=True)
class Settings:
    camera: CameraConfig
    vision: VisionConfig

def load_settings(path=DEFAULT_CONFIG):
    with Path(path).open(encoding='utf-8-sig') as file:
        raw = json.load(file)
    if set(raw) != {'camera', 'vision'}:
        raise ValueError('Settings must contain camera and vision sections only')
    return Settings(CameraConfig(**raw['camera']), VisionConfig(**raw['vision']))
