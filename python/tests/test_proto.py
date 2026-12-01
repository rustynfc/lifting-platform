"""The checked-in lifting_platform_pb2.py must match proto/lifting_platform.proto."""
import importlib.util
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
GEN = ROOT / "scripts" / "gen_proto.py"


def _load_generator():
    spec = importlib.util.spec_from_file_location("gen_proto", GEN)
    module = importlib.util.module_from_spec(spec)
    sys.modules["gen_proto"] = module
    spec.loader.exec_module(module)
    return module


def test_generated_module_is_up_to_date(tmp_path):
    # only in a clone of the repository (the sdist has neither the generator nor the .proto file)
    if not GEN.exists():
        pytest.skip("scripts/gen_proto.py not available")
    gen_proto = _load_generator()
    if not gen_proto.PROTO.exists():
        pytest.skip(f"{gen_proto.PROTO} not available")
    pytest.importorskip("grpc_tools")
    fresh = gen_proto.generate(tmp_path).read_text(encoding="utf-8")
    checked_in = (gen_proto.PACKAGE / gen_proto.MODULE).read_text(encoding="utf-8")
    assert fresh == checked_in, (
        "lifting_platform_pb2.py is out of date (or was generated with another grpcio-tools version): "
        "run `uv run scripts/gen_proto.py` and commit the result"
    )


def test_package_imports_without_generator():
    # the published package must not need grpcio-tools or the .proto file at runtime
    from lifting_platform import _proto

    assert _proto.pb.Request(seq=1).seq == 1
