"""Explicit USB capture-provider boundary; no guessed UVC or vendor SDK calls."""
import importlib
import json
import math
import time
import numpy as np


def open_provider(factory_name, options_json):
    if not isinstance(factory_name, str) or factory_name.count(':') != 1:
        raise ValueError('海康取图驱动待提供：capture_factory需为module:function，不自动选择USB设备')
    module, name = factory_name.split(':')
    if not module or not name or not name.isidentifier():
        raise ValueError('capture_factory需为module:function')
    options = json.loads(options_json)
    if not isinstance(options, dict):
        raise ValueError('capture_options_json必须为JSON对象')
    factory = getattr(importlib.import_module(module), name)
    provider = factory(options)
    if not callable(getattr(provider, 'read', None)) or not callable(getattr(provider, 'close', None)):
        if callable(getattr(provider, 'close', None)):
            provider.close()
        raise ValueError('海康驱动适配器必须提供read()和close()')
    return provider


class CameraContract:
    """Reject wrong size, stale buffers and invalid calibration before publishing."""
    def __init__(self, width, height, matrix, distortion, calibrated,
                 calibration_width, calibration_height):
        if type(width) is not int or type(height) is not int or min(width, height) <= 0:
            raise ValueError('图像宽高必须为正整数')
        self.width, self.height = width, height
        self.last_acquired_ns = -1
        self.matrix = [0.0] * 9
        self.distortion = []
        if calibrated:
            values = np.asarray(matrix, dtype=float)
            d = np.asarray(distortion, dtype=float)
            if (values.shape != (9,) or not np.all(np.isfinite(values)) or
                    values[0] <= 0 or values[4] <= 0 or
                    not np.allclose(values[6:9], [0, 0, 1]) or
                    d.ndim != 1 or d.size not in (4, 5, 8) or
                    not np.all(np.isfinite(d))):
                raise ValueError('海康相机内参/畸变无效，不使用Go2旧值或视场角估计')
            if (calibration_width, calibration_height) != (width, height):
                raise ValueError('标定分辨率必须匹配实际图像；不自动缩放、裁剪或旋转')
            self.matrix, self.distortion = values.tolist(), d.tolist()

    def frame(self, packet, max_age_s, now_ns=None):
        if not isinstance(packet, dict):
            raise ValueError('read()必须返回图像/编码/采集时间字典，暂时无帧时返回None')
        now_ns = time.monotonic_ns() if now_ns is None else now_ns
        acquired = packet.get('acquired_monotonic_ns')
        if (type(acquired) is not int or acquired <= self.last_acquired_ns or
                acquired > now_ns or acquired < 0 or not math.isfinite(max_age_s) or
                max_age_s <= 0 or now_ns-acquired > max_age_s*1e9):
            raise ValueError('海康图像采集时间过期、重复、超前或无效')
        encoding = packet.get('encoding')
        image = packet.get('image')
        if encoding not in ('mono8', 'bgr8', 'rgb8') or not isinstance(image, np.ndarray):
            raise ValueError('驱动须显式转换为mono8/bgr8/rgb8，不猜测Bayer/压缩格式')
        shape = ((self.height, self.width) if encoding == 'mono8'
                 else (self.height, self.width, 3))
        if image.dtype != np.uint8 or image.shape != shape:
            raise ValueError('图像类型或尺寸不匹配配置；不自动变形')
        self.last_acquired_ns = acquired
        # Copy buffers before a vendor capture backend can reuse them.
        return np.array(image, copy=True, order='C'), encoding, now_ns-acquired
