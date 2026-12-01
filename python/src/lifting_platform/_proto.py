"""Python classes generated from ``proto/lifting_platform.proto``.

``lifting_platform_pb2.py`` is generated once from the shared .proto file (the same file the
firmware builds its types from) and checked in, so the package needs only the protobuf runtime.
After a change to the .proto file run ``uv run scripts/gen_proto.py`` and commit the result.
"""
from . import lifting_platform_pb2 as pb

__all__ = ["pb"]
