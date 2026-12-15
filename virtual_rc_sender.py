"""Send the CANtest003 virtual-controller V1 protocol over a PC serial port."""

import argparse
import binascii
import math
import struct
import time


def make_rc_frame(seq, stick, angle_mode, enabled, stopped=False, *,
                  forward=0, left=0, yaw=0, gear=0):
    active = enabled and not stopped
    axes = [0, 0, 0, 0]
    if active:
        # 与 rc-tune 一致，右摇杆向右为正，命令行的 left 则以车体左侧为正。
        axes = [max(-1000, min(1000, int(x))) for x in (stick, yaw, -left, forward)]
    slider0 = 1000 if active and angle_mode else 0
    flags = int(active) | (int(stopped) << 1)

    body = struct.pack(
        "<BB4h2HBB",
        1, seq & 0xFF,
        *axes,
        slider0, gear if active else 0,
        flags, 0,
    )
    crc = binascii.crc_hqx(body, 0xFFFF)
    return b"\xA5\x5A" + body + struct.pack("<H", crc)


def send_frames(port, args):
    seq = 0

    def send(**controls):
        nonlocal seq
        frame = make_rc_frame(seq, **controls)
        if port.write(frame) != len(frame):
            raise OSError("Incomplete UART8 frame")
        seq = (seq + 1) & 0xFF

    def repeat(seconds, **controls):
        deadline = time.monotonic() + seconds if seconds is not None else None
        while deadline is None or time.monotonic() < deadline:
            send(**controls)
            time.sleep(0.02)

    try:
        mode = args.mode == "angle"
        if args.gear:
            # 先跨过上一次会话的 300 ms 超时窗口，再保持摇杆回中进入行驶档。
            repeat(0.4, stick=0, angle_mode=False, enabled=False)
            repeat(0.1, stick=args.stick, angle_mode=mode, enabled=True, gear=args.gear)
        repeat(args.duration, stick=args.stick, angle_mode=mode, enabled=args.enable,
               forward=args.forward, left=args.left, yaw=args.yaw, gear=args.gear)
    finally:
        send(stick=0, angle_mode=False, enabled=False, stopped=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port", help="Serial port attached to STM32 UART8, e.g. COM5")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--stick", type=int, default=0, help="GM6020, -1000 to 1000")
    parser.add_argument("--mode", choices=("speed", "angle"), default="speed")
    parser.add_argument("--enable", action="store_true", help="Set the frame enable bit")
    parser.add_argument("--gear", type=int, choices=(0, 1, 2), default=0,
                        help="Chassis: 0 off (default), 1 half speed, 2 normal")
    parser.add_argument("--forward", type=int, default=0, help="Forward (+) / back (-)")
    parser.add_argument("--left", type=int, default=0, help="Left (+) / right (-)")
    parser.add_argument("--yaw", type=int, default=0, help="CCW (+) / CW (-)")
    parser.add_argument("--duration", type=float, help="Command duration in seconds (chassis default: 1)")
    args = parser.parse_args()
    for name in ("stick", "forward", "left", "yaw"):
        if not -1000 <= getattr(args, name) <= 1000:
            parser.error(f"--{name} must be in the range -1000 to 1000")
    if not args.gear and any((args.forward, args.left, args.yaw)):
        parser.error("Chassis commands require --gear 1 or --gear 2")
    if args.gear and not args.enable:
        parser.error("Chassis gears require --enable")
    if args.gear and args.duration is None:
        args.duration = 1.0
    if args.duration is not None and (not math.isfinite(args.duration) or args.duration <= 0):
        parser.error("--duration must be positive and finite")

    try:
        import serial
    except ImportError:
        parser.exit(1, "Install pyserial with: python -m pip install pyserial\n")

    try:
        with serial.Serial(args.port, args.baud, write_timeout=0.1) as port:
            send_frames(port, args)
    except KeyboardInterrupt:
        pass
    except (serial.SerialException, OSError) as exc:
        parser.exit(1, f"Serial error: {exc}\n")


if __name__ == "__main__":
    main()
