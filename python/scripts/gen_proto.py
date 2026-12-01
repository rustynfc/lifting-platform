"""Regenerates ``src/lifting_platform/lifting_platform_pb2.py`` from ``../proto/lifting_platform.proto``.

Development tool, not part of the published package. Run it after every change to the .proto
file and commit the result (``tests/test_proto.py`` fails while the two are out of sync):

    uv run scripts/gen_proto.py

The firmware regenerates its own types on the next ``cargo build``.
"""
from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
PROTO = ROOT.parent / "proto" / "lifting_platform.proto"
PACKAGE = ROOT / "src" / "lifting_platform"
MODULE = "lifting_platform_pb2.py"


def generate(out_dir: Path) -> Path:
    """Runs protoc (from grpcio-tools) on the .proto file and returns the generated module's path."""
    from grpc_tools import protoc  # dev dependency

    rc = protoc.main(["protoc", f"-I{PROTO.parent}", f"--python_out={out_dir}", str(PROTO)])
    if rc != 0:
        raise RuntimeError(f"protoc failed with exit code {rc}")
    return out_dir / MODULE


def main() -> int:
    print(f"generated: {generate(PACKAGE)}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
