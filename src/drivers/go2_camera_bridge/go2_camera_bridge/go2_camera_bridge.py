"""Compatibility entry point: exclusively Hikvision UVC/V4L2, never Go2 hardware."""
from .hikvision_camera_bridge import HikvisionCameraBridge, main
Go2CameraBridge = HikvisionCameraBridge
if __name__ == '__main__':
    main()
