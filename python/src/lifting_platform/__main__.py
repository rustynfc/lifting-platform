"""Command line: ``lifting-platform [--port P] COMMAND`` (or ``python -m lifting_platform``)

Examples::

    lifting-platform ports
    lifting-platform info
    lifting-platform home
    lifting-platform move 12.5
    lifting-platform status
    lifting-platform sweep 0 60 1        # 0 to 60 mm in 1 mm steps, prints the positions
"""
from __future__ import annotations

import argparse
import sys

from . import LiftError, connect, find_ports


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="lifting-platform", description="Control the Lifting Platform")
    ap.add_argument("--port", help="serial port (default: detect automatically)")
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("ports", help="list connected devices")
    sub.add_parser("info", help="firmware and mechanical data")
    sub.add_parser("status", help="state and position")
    sub.add_parser("home", help="home against the hard stop")
    sub.add_parser("stop", help="stop immediately")
    p = sub.add_parser("move", help="move to an absolute position in mm")
    p.add_argument("mm", type=float)
    p = sub.add_parser("speed", help="set the speed in half-steps/s")
    p.add_argument("steps_per_s", type=int)
    p = sub.add_parser("hold", help="keep the coils energised after a move")
    p.add_argument("on", choices=["on", "off"])
    p = sub.add_parser("sweep", help="visit positions one after another")
    p.add_argument("start", type=float)
    p.add_argument("stop", type=float)
    p.add_argument("step", type=float)
    p.add_argument("--settle", type=float, default=0.2)
    args = ap.parse_args(argv)

    if args.cmd == "ports":
        for port in find_ports():
            print(port)
        return 0

    try:
        with connect(args.port) as lift:
            if args.cmd == "info":
                print(lift.info())
            elif args.cmd == "status":
                print(lift.status())
            elif args.cmd == "home":
                print(lift.home())
            elif args.cmd == "stop":
                print(lift.stop())
            elif args.cmd == "move":
                lift.ensure_homed()
                print(f"{lift.move_to(args.mm):.3f} mm")
            elif args.cmd == "speed":
                print(lift.set_speed(args.steps_per_s))
            elif args.cmd == "hold":
                print(lift.set_hold(args.on == "on"))
            elif args.cmd == "sweep":
                lift.ensure_homed()
                n = int(round((args.stop - args.start) / args.step))
                positions = [args.start + i * args.step for i in range(n + 1)]
                for pos, _ in lift.scan(positions, lambda p: None, settle=args.settle):
                    print(f"{pos:.3f}")
    except LiftError as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
