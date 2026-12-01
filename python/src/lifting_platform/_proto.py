"""Loads the Python classes generated from ``proto/lifting_platform.proto``.

``lifting_platform_pb2.py`` is generated from the shared .proto file - the same file the
firmware builds its types from. If it is missing, it is generated automatically on first
import (requires ``grpcio-tools``, part of the uv dev group); alternatively run
``uv run python -m lifting_platform.gen``.
"""
from __future__ import annotations

import importlib
import os
from pathlib import Path

_PKG_DIR = Path(__file__).resolve().parent
_MODULE = "lifting_platform_pb2"


def proto_path() -> Path:
    """Path of the .proto file: env var LIFTING_PLATFORM_PROTO, or ../../../proto in the repository."""
    env = os.environ.get("LIFTING_PLATFORM_PROTO")
    if env:
        return Path(env).resolve()
    return (_PKG_DIR.parents[2] / "proto" / "lifting_platform.proto").resolve()


def generate(force: bool = False) -> Path:
    """Generates lifting_platform_pb2.py in the package directory and returns its path."""
    target = _PKG_DIR / f"{_MODULE}.py"
    if target.exists() and not force:
        return target
    src = proto_path()
    if not src.exists():
        raise FileNotFoundError(
            f"{src} not found. Set LIFTING_PLATFORM_PROTO to the .proto file or work inside the repository."
        )
    try:
        from grpc_tools import protoc  # type: ignore[import-not-found]
    except ImportError as exc:  # pragma: no cover - depends on the environment
        raise ImportError(
            f"{_MODULE}.py is missing and grpcio-tools is not installed: run `uv sync` in python/"
        ) from exc
    rc = protoc.main(["protoc", f"-I{src.parent}", f"--python_out={_PKG_DIR}", str(src)])
    if rc != 0:
        raise RuntimeError(f"protoc failed with exit code {rc}")
    importlib.invalidate_caches()
    return target


def load():
    """Returns the lifting_platform_pb2 module (generating it if needed)."""
    try:
        return importlib.import_module(f"lifting_platform.{_MODULE}")
    except ImportError:
        generate()
        return importlib.import_module(f"lifting_platform.{_MODULE}")


pb = load()
