#!/usr/bin/env python3
"""Standalone NX -> STM32 USB CDC -> chassis motor link test.

No ROS dependency is used. The packet format and CRC are identical to
ros2_usb_motor_bridge.py. Startup sends only STOP; movement requires an
explicit interactive selection and automatically ends with STOP.
"""

import argparse
import math
import struct
import sys
import time
import unicodedata
from typing import Optional


FRAME_HEADER = 0xA6
FRAME_SIZE = 32
PAYLOAD_SIZE = 30
STM32_USB_VID = 0x0483
STM32_USB_PID = 0x5740
_PAYLOAD_STRUCT = struct.Struct("<BBBBffffffH")


def crc16_mcrf4xx(data: bytes) -> int:
    """CRC used by the supplied STM32 CRC8_CRC16 implementation."""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ 0x8408 if crc & 1 else crc >> 1
    return crc & 0xFFFF


def build_velocity_frame(vx: float, wz: float) -> bytes:
    """Build one packed little-endian type=0 command frame."""
    if not math.isfinite(vx) or not math.isfinite(wz):
        raise ValueError("vx and wz must be finite")
    payload = _PAYLOAD_STRUCT.pack(
        FRAME_HEADER,
        0,          # fire_advice
        0,          # type=0: wz is angular velocity, rad/s
        0,          # reserved
        0.0,        # pitch, unused
        0.0,        # yaw, unused
        0.0,        # distance, unused
        float(vx),  # linx, m/s
        0.0,        # liny, zero for differential drive
        float(wz),  # wz, rad/s
        0,          # reserved uint16
    )
    if len(payload) != PAYLOAD_SIZE:
        raise AssertionError(f"payload is {len(payload)} bytes, expected 30")
    frame = payload + struct.pack("<H", crc16_mcrf4xx(payload))
    if len(frame) != FRAME_SIZE:
        raise AssertionError(f"frame is {len(frame)} bytes, expected 32")
    return frame


def protocol_self_test() -> None:
    """Compare output with four known-good serial-assistant frames."""
    cases = (
        (0.0, 0.0,
         "A60000000000000000000000000000000000000000000000000000000000CAA6"),
        (1.0, 0.0,
         "A60000000000000000000000000000000000803F000000000000000000008987"),
        (-1.0, 0.0,
         "A6000000000000000000000000000000000080BF000000000000000000009215"),
        (0.0, 1.0,
         "A600000000000000000000000000000000000000000000000000803F0000CD47"),
    )
    for vx, wz, expected in cases:
        actual = build_velocity_frame(vx, wz).hex().upper()
        if actual != expected:
            raise AssertionError(
                f"protocol mismatch at vx={vx}, wz={wz}\n"
                f"expected: {expected}\nactual:   {actual}"
            )
    print(f"[PASS] Protocol: {len(cases)} known frames matched byte for byte.")


def import_pyserial():
    try:
        import serial
        from serial.tools import list_ports
    except ImportError as exc:
        print(
            "[FAIL] pyserial unavailable. Install: sudo apt install python3-serial",
            file=sys.stderr,
        )
        raise SystemExit(2) from exc
    return serial, list_ports


def find_stm32_port(port_setting: str, list_ports) -> str:
    if port_setting.lower() != "auto":
        return port_setting
    matches = [
        item.device
        for item in list_ports.comports()
        if item.vid == STM32_USB_VID and item.pid == STM32_USB_PID
    ]
    if not matches:
        raise RuntimeError(
            "STM32 USB CDC 0483:5740 not found. Check the cable and run lsusb."
        )
    if len(matches) > 1:
        raise RuntimeError(
            "Multiple matching STM32 ports found: " + ", ".join(matches)
            + ". Select one with --port."
        )
    return matches[0]


class MotorLinkTester:
    def __init__(self, connection, serial_module, rate_hz: float) -> None:
        self.connection = connection
        self.serial = serial_module
        self.rate_hz = rate_hz
        self.period = 1.0 / rate_hz
        self.tx_frames = 0
        self.rx_bytes = 0

    def _drain_input(self) -> None:
        waiting = self.connection.in_waiting
        if waiting:
            self.rx_bytes += len(self.connection.read(min(waiting, 4096)))

    def write_once(self, vx: float, wz: float) -> None:
        self._drain_input()
        written = self.connection.write(build_velocity_frame(vx, wz))
        if written != FRAME_SIZE:
            raise self.serial.SerialTimeoutException(
                f"short USB write: {written}/{FRAME_SIZE} bytes"
            )
        self.tx_frames += 1

    def hold(self, vx: float, wz: float, duration: float) -> None:
        """Send one command at a fixed rate, then always send STOP."""
        count = max(1, int(math.ceil(duration * self.rate_hz)))
        start = time.monotonic()
        try:
            for index in range(count):
                next_send = start + index * self.period
                now = time.monotonic()
                if now < next_send:
                    time.sleep(next_send - now)
                self.write_once(vx, wz)
        finally:
            self.stop_for(0.30)

    def hold_until_interrupt(self, vx: float, wz: float) -> None:
        """Send one command until Ctrl+C, then always send STOP."""
        next_send = time.monotonic()
        try:
            while True:
                now = time.monotonic()
                if now < next_send:
                    time.sleep(next_send - now)
                self.write_once(vx, wz)
                next_send += self.period
                # If the process was paused, restart the schedule instead of
                # sending a burst of delayed frames.
                if time.monotonic() - next_send > self.period:
                    next_send = time.monotonic() + self.period
        finally:
            self.stop_for(0.50)

    def stop_for(self, duration: float = 0.30) -> None:
        count = max(1, int(math.ceil(duration * self.rate_hz)))
        stop_frame = build_velocity_frame(0.0, 0.0)
        for _ in range(count):
            self._drain_input()
            written = self.connection.write(stop_frame)
            if written != FRAME_SIZE:
                raise self.serial.SerialTimeoutException(
                    f"short USB STOP write: {written}/{FRAME_SIZE} bytes"
                )
            self.tx_frames += 1
            time.sleep(self.period)
        self.connection.flush()


def parse_args():
    parser = argparse.ArgumentParser(
        description="Interactive standalone STM32 differential chassis link test"
    )
    parser.add_argument(
        "--port", default="auto",
        help="CDC port or auto for VID:PID 0483:5740 (default: auto)",
    )
    parser.add_argument(
        "--baud-rate", type=int, default=115200,
        help="CDC compatibility value; firmware ignores it (default: 115200)",
    )
    parser.add_argument(
        "--rate", type=float, default=20.0,
        help="transmission rate in Hz (default: 20)",
    )
    parser.add_argument(
        "--speed", type=float, default=0.20,
        help="test speed in m/s (default: 0.20, maximum: 0.50)",
    )
    parser.add_argument(
        "--yaw-rate", type=float, default=0.10,
        help="test yaw rate in rad/s (default: 0.10, maximum: 0.20)",
    )
    parser.add_argument(
        "--continuous-yaw-rate", type=float, default=0.50,
        help="continuous left-turn rate in rad/s (default: 0.50, maximum: 0.80)",
    )
    parser.add_argument(
        "--duration", type=float, default=1.0,
        help="each motion duration in seconds (default: 1.0, maximum: 3.0)",
    )
    parser.add_argument(
        "--self-test", action="store_true",
        help="validate packet encoding only; do not open USB",
    )
    return parser.parse_args()


def validate_args(args) -> None:
    if args.baud_rate <= 0:
        raise ValueError("--baud-rate must be positive")
    if not math.isfinite(args.rate) or not 1.0 <= args.rate <= 100.0:
        raise ValueError("--rate must be between 1 and 100 Hz")
    if not math.isfinite(args.speed) or not 0.0 < args.speed <= 0.50:
        raise ValueError("--speed must be greater than 0 and at most 0.50 m/s")
    if not math.isfinite(args.yaw_rate) or not 0.0 < args.yaw_rate <= 0.20:
        raise ValueError("--yaw-rate must be greater than 0 and at most 0.20 rad/s")
    if (
        not math.isfinite(args.continuous_yaw_rate)
        or not 0.0 < args.continuous_yaw_rate <= 0.80
    ):
        raise ValueError(
            "--continuous-yaw-rate must be greater than 0 and at most 0.80 rad/s"
        )
    if not math.isfinite(args.duration) or not 0.1 <= args.duration <= 3.0:
        raise ValueError("--duration must be between 0.1 and 3.0 seconds")


def print_menu(
    speed: float, yaw_rate: float, continuous_yaw_rate: float, duration: float
) -> None:
    print("\nChoose one test; every movement automatically ends with STOP:")
    print(f"  1  Forward    vx=+{speed:.3f} m/s for {duration:.1f} s")
    print(f"  2  Backward   vx=-{speed:.3f} m/s for {duration:.1f} s")
    print(f"  3  Turn left  wz=+{yaw_rate:.3f} rad/s for {duration:.1f} s")
    print(f"  4  Turn right wz=-{yaw_rate:.3f} rad/s for {duration:.1f} s")
    print("  5  Send STOP only")
    print(
        f"  6  Continuous left turn wz=+{continuous_yaw_rate:.3f} rad/s; "
        "press Ctrl+C to STOP and exit"
    )
    print("  q  Send STOP and quit")


def normalize_console_input(value: str) -> str:
    """Normalize case, full-width text, and terminal paste markers."""
    value = value.replace("\x1b[200~", "").replace("\x1b[201~", "")
    return unicodedata.normalize("NFKC", value).strip().lower()


def interactive_loop(tester: MotorLinkTester, args) -> None:
    actions = {
        "1": (args.speed, 0.0, "forward"),
        "2": (-args.speed, 0.0, "backward"),
        "3": (0.0, args.yaw_rate, "left turn"),
        "4": (0.0, -args.yaw_rate, "right turn"),
    }
    while True:
        print_menu(
            args.speed,
            args.yaw_rate,
            args.continuous_yaw_rate,
            args.duration,
        )
        choice = normalize_console_input(input("Selection: "))
        if choice in actions:
            vx, wz, name = actions[choice]
            print(
                f"[RUN] {name}: vx={vx:+.3f}, wz={wz:+.3f}; "
                f"automatic STOP in {args.duration:.1f} s"
            )
            tester.hold(vx, wz, args.duration)
            print("[STOP] Zero velocity sent for 0.30 s.")
        elif choice == "5":
            tester.stop_for()
            print("[STOP] Zero velocity sent for 0.30 s.")
        elif choice == "6":
            print(
                f"[RUN] Continuous left turn: wz=+{args.continuous_yaw_rate:.3f} "
                "rad/s. Press Ctrl+C to STOP and exit."
            )
            tester.hold_until_interrupt(0.0, args.continuous_yaw_rate)
        elif choice in ("q", "quit", "exit"):
            return
        else:
            print("Unknown selection; no movement command was sent.")


def main() -> int:
    args = parse_args()
    try:
        validate_args(args)
        protocol_self_test()
    except (ValueError, AssertionError) as exc:
        print(f"[FAIL] {exc}", file=sys.stderr)
        return 2
    if args.self_test:
        print("[SAFE] USB was not opened and no command was transmitted.")
        return 0

    serial, list_ports = import_pyserial()
    try:
        port = find_stm32_port(args.port, list_ports)
    except RuntimeError as exc:
        print(f"[FAIL] {exc}", file=sys.stderr)
        return 3

    connection: Optional[serial.Serial] = None
    tester: Optional[MotorLinkTester] = None
    try:
        connection = serial.Serial(
            port=port,
            baudrate=args.baud_rate,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=0,
            write_timeout=0.20,
            exclusive=True,
        )
        connection.reset_input_buffer()
        connection.reset_output_buffer()
        tester = MotorLinkTester(connection, serial, args.rate)
        tester.stop_for()
        print(f"[PASS] Opened {port}; initial STOP frames were written.")
        print(
            "Before motion: raise the wheels, keep the remote online, set the "
            "chassis switch to the verified AUTO/UP position, and keep a hand on it."
        )
        enable = normalize_console_input(
            input("Type RUN to enable the movement menu: ")
        )
        if enable != "run":
            print("Movement was not enabled; exiting after STOP.")
            return 0
        interactive_loop(tester, args)
        return 0
    except KeyboardInterrupt:
        print("\n[STOP] Interrupted by user.")
        return 130
    except (OSError, serial.SerialException) as exc:
        print(f"[FAIL] USB communication error on {port}: {exc}", file=sys.stderr)
        return 4
    finally:
        if tester is not None:
            try:
                tester.stop_for(0.50)
                print(
                    f"[SAFE] Final STOP sent. TX frames={tester.tx_frames}, "
                    f"RX bytes discarded={tester.rx_bytes}."
                )
            except (OSError, serial.SerialException):
                print(
                    "[WARN] Final STOP failed; use the remote stop position.",
                    file=sys.stderr,
                )
        if connection is not None:
            try:
                connection.close()
            except (OSError, serial.SerialException):
                pass


if __name__ == "__main__":
    raise SystemExit(main())

