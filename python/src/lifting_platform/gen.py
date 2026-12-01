"""``uv run python -m lifting_platform.gen`` - regenerates lifting_platform_pb2.py from proto/lifting_platform.proto.

Run this after every change to the .proto file (the firmware regenerates its types
automatically on the next ``cargo build``).
"""
from __future__ import annotations

import sys

from ._proto import generate


def main() -> int:
    path = generate(force=True)
    print(f"generated: {path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
