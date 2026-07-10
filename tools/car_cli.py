#!/usr/bin/env python3
"""ESP32 麦轮小车串口调试工具。

速度/RPM 命令会以 10 Hz 自动续发，因此固件的 500 ms 失联保护仍然有效。
命令结束后工具会主动发送零速度。
"""

from __future__ import annotations

import argparse
import sys
import time

try:
    import serial
except ImportError:
    print("缺少 pyserial。请执行：python -m pip install pyserial", file=sys.stderr)
    raise SystemExit(2)


def open_port(name: str, baud: int) -> serial.Serial:
    port = serial.Serial(name, baudrate=baud, timeout=0.03)
    # ESP32 打开串口时经常会自动复位，给它一点启动时间。
    time.sleep(1.5)
    port.reset_input_buffer()
    return port


def write_line(port: serial.Serial, line: str) -> None:
    port.write((line + "\n").encode("ascii"))
    port.flush()


def print_available(port: serial.Serial) -> None:
    while port.in_waiting:
        line = port.readline().decode("utf-8", errors="replace").rstrip()
        if line:
            print(line)


def run_for_duration(
    port: serial.Serial, command: str, stop_command: str, duration: float
) -> None:
    period = 0.1  # 10 Hz，小于固件的 500 ms 超时
    deadline = time.monotonic() + duration
    next_send = 0.0
    try:
        while time.monotonic() < deadline:
            now = time.monotonic()
            if now >= next_send:
                write_line(port, command)
                next_send = now + period
            print_available(port)
            time.sleep(0.01)
    except KeyboardInterrupt:
        print("\n用户中断，正在停车……")
    finally:
        write_line(port, stop_command)
        time.sleep(0.15)
        print_available(port)


def add_optional_pid_arguments(command_parser: argparse.ArgumentParser) -> None:
    command_parser.add_argument(
        "--kp", type=float, default=None, help="测试前先设置 Kp"
    )
    command_parser.add_argument("--ki", type=float, default=0.0)
    command_parser.add_argument("--kd", type=float, default=0.0)


def apply_optional_pid(port: serial.Serial, args: argparse.Namespace) -> None:
    if args.kp is None:
        return
    if args.kp < 0.0 or args.ki < 0.0 or args.kd < 0.0:
        raise ValueError("PID 参数不能为负数")
    write_line(port, f"PID {args.kp:.6g} {args.ki:.6g} {args.kd:.6g}")
    time.sleep(0.1)
    print_available(port)


def main() -> int:
    parser = argparse.ArgumentParser(description="ESP32 麦轮小车调试工具")
    parser.add_argument("--port", required=True, help="串口，例如 COM5")
    parser.add_argument("--baud", type=int, default=115200)
    subparsers = parser.add_subparsers(dest="action", required=True)

    drive = subparsers.add_parser("drive", help="发送底盘临时速度")
    drive.add_argument("--vx", type=float, default=0.0, help="前进速度 m/s")
    drive.add_argument("--vy", type=float, default=0.0, help="向左速度 m/s")
    drive.add_argument("--wz", type=float, default=0.0, help="逆时针角速度 rad/s")
    drive.add_argument("--duration", type=float, default=1.0, help="持续秒数")
    add_optional_pid_arguments(drive)

    wheel = subparsers.add_parser("wheel", help="发送四轮临时目标 RPM")
    wheel.add_argument("--fl", type=float, default=0.0)
    wheel.add_argument("--fr", type=float, default=0.0)
    wheel.add_argument("--rl", type=float, default=0.0)
    wheel.add_argument("--rr", type=float, default=0.0)
    wheel.add_argument("--duration", type=float, default=1.0, help="持续秒数")
    add_optional_pid_arguments(wheel)

    pid = subparsers.add_parser("pid", help="设置四轮 PID 参数")
    pid.add_argument("--kp", type=float, required=True)
    pid.add_argument("--ki", type=float, required=True)
    pid.add_argument("--kd", type=float, default=0.0)

    send = subparsers.add_parser("send", help="发送一条原始命令")
    send.add_argument("command", help='例如 "STATUS" 或 "STOP"')

    args = parser.parse_args()
    with open_port(args.port, args.baud) as port:
        if args.action == "drive":
            apply_optional_pid(port, args)
            command = f"VEL {args.vx:.6g} {args.vy:.6g} {args.wz:.6g}"
            run_for_duration(port, command, "VEL 0 0 0", args.duration)
        elif args.action == "wheel":
            apply_optional_pid(port, args)
            command = (
                f"RPM {args.fl:.6g} {args.fr:.6g} "
                f"{args.rl:.6g} {args.rr:.6g}"
            )
            run_for_duration(port, command, "RPM 0 0 0 0", args.duration)
        elif args.action == "pid":
            write_line(port, f"PID {args.kp:.6g} {args.ki:.6g} {args.kd:.6g}")
            time.sleep(0.2)
            print_available(port)
        elif args.action == "send":
            write_line(port, args.command)
            time.sleep(0.2)
            print_available(port)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
