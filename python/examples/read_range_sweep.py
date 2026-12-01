"""Example: measure the read range over distance.

Moves from 0 to 60 mm in 0.5 mm steps, calls ``read_card()`` at every position and
writes the result as CSV. Replace ``read_card`` with a query of your reader.

Run from ``python/``:  uv run examples/read_range_sweep.py > range.csv
"""
from __future__ import annotations

import csv
import sys

import lifting_platform


def read_card(position_mm: float) -> bool:
    """Query your reader here. True = card detected."""
    return False


def main() -> int:
    positions = [i * 0.5 for i in range(int(60 / 0.5) + 1)]
    with lifting_platform.connect() as lift:
        print(lift.info(), file=sys.stderr)
        lift.home()
        results = lift.scan(positions, read_card, settle=0.2)
        lift.move_to(0)

    writer = csv.writer(sys.stdout)
    writer.writerow(["position_mm", "detected"])
    for pos, ok in results:
        writer.writerow([f"{pos:.3f}", int(ok)])

    detected = [p for p, ok in results if ok]
    if detected:
        print(f"maximum read range: {max(detected):.1f} mm", file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main())
