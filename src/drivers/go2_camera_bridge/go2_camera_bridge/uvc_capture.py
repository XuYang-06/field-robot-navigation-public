"""UVC/V4L2 capture isolated from ROS so a blocked read has a bounded timeout."""
import math
import multiprocessing as mp
from pathlib import PurePosixPath
import queue
import time
import numpy as np


def validate_options(options):
    device = options.get('device')
    if (not isinstance(device,str) or not device.startswith('/dev/') or
            not PurePosixPath(device).is_absolute() or '..' in PurePosixPath(device).parts):
        raise ValueError('UVC device需为明确的/dev/设备路径，不自动选择video0')
    for key in ('width','height','read_timeout_ms'):
        if type(options.get(key)) is not int or options[key] <= 0:
            raise ValueError('UVC '+key+'待配置为正整数')
    rate = options.get('frame_rate_fps')
    if isinstance(rate,bool) or not isinstance(rate,(int,float)) or not math.isfinite(rate) or rate <= 0:
        raise ValueError('UVC frame_rate_fps需为正有限数')


def latest(output, value):
    try:
        output.put_nowait(value)
    except queue.Full:
        try:
            output.get_nowait()
        except queue.Empty:
            return  # in-flight IPC copy; do not block the capture loop
        try:
            output.put_nowait(value)
        except queue.Full:
            pass


def capture_worker(options, output, stop, ready_ack, cv=None):
    camera = None
    try:
        if cv is None:
            import cv2 as cv
        camera = cv.VideoCapture(options['device'], cv.CAP_V4L2)
        if not camera.isOpened():
            raise RuntimeError('V4L2无法打开指定USB相机')
        for prop, value in ((cv.CAP_PROP_FRAME_WIDTH,options['width']),
                            (cv.CAP_PROP_FRAME_HEIGHT,options['height']),
                            (cv.CAP_PROP_FPS,options['frame_rate_fps'])):
            if not camera.set(prop,value):
                raise RuntimeError('V4L2拒绝图像尺寸/帧率请求，须核对设备支持的模式')
        actual = (camera.get(cv.CAP_PROP_FRAME_WIDTH),camera.get(cv.CAP_PROP_FRAME_HEIGHT))
        if actual != (options['width'],options['height']):
            raise RuntimeError('V4L2协商尺寸与配置不一致，不自动缩放或交换宽高')
        latest(output, dict(kind='ready',reported_fps=camera.get(cv.CAP_PROP_FPS)))
        # Do not overwrite the initial handshake with a frame before the parent receives it.
        while not ready_ack.wait(.05):
            if stop.is_set():
                return
        while not stop.is_set():
            started = time.monotonic_ns()
            ok, image = camera.read()
            if not ok or image is None:
                raise RuntimeError('UVC/V4L2取帧失败')
            if image.dtype != np.uint8 or image.shape not in (
                    (options['height'],options['width']), (options['height'],options['width'],3)):
                raise ValueError('UVC输出帧尺寸/格式不匹配，不猜测原始像素排列')
            latest(output, dict(kind='frame', image=image.copy(),
                encoding='mono8' if image.ndim==2 else 'bgr8', acquired_monotonic_ns=started))
    except Exception as exc:
        latest(output, dict(kind='error',error=str(exc)))
    finally:
        if camera is not None:
            camera.release()


class UvcCapture:
    def __init__(self, options, *, context=None):
        validate_options(options)
        self.timeout = options['read_timeout_ms']/1000.
        context = context or mp.get_context('spawn')
        self.output = context.Queue(maxsize=1)
        self.stop = context.Event()
        self.ack = context.Event()
        self.process = context.Process(target=capture_worker,args=(options,self.output,self.stop,self.ack),daemon=True)
        self.started = False
        self.closed = False
        try:
            self.process.start()
            self.started = True
            first = self.receive()
            if first.get('kind') != 'ready':
                raise RuntimeError('UVC启动失败：'+first.get('error','无有效握手'))
            self.reported_fps = first['reported_fps']
            self.ack.set()
        except Exception:
            self.close()
            raise

    def receive(self):
        try:
            value = self.output.get(timeout=self.timeout)
        except queue.Empty as exc:
            raise RuntimeError('UVC打开/取帧超时，停止使用该相机流') from exc
        if value.get('kind') == 'error':
            raise RuntimeError(value['error'])
        return value

    def read(self):
        if self.closed or not self.process.is_alive():
            raise RuntimeError('UVC取图子进程已退出')
        packet = self.receive()
        if packet.get('kind') != 'frame':
            raise RuntimeError('UVC取图消息顺序无效')
        return packet

    def close(self):
        if self.closed:
            return
        self.closed = True
        self.stop.set()
        if self.started:
            self.process.join(timeout=1.)
            if self.process.is_alive():
                self.process.terminate()
                self.process.join(timeout=1.)
            if self.process.is_alive():
                self.process.kill()
                self.process.join(timeout=1.)
        self.output.close()
        self.output.cancel_join_thread()


def open_camera(options):
    return UvcCapture(options)
