"""The C++ encoder (which will run on the ESP32) and the Python decoder agree.

make_stream (C++) prints 300 encoded IMU frames as hex. The Python side
re-encodes the same samples and must get identical bytes, then parses the
C++ stream and must get every sample back.

Build the C++ code first (see README), otherwise this test is skipped.
On CI (where the CI environment variable is set) a missing build is a
failure instead, so the check can never be skipped silently.
"""

import os
import subprocess
from pathlib import Path

import pytest

from pc.protocol import MSG_IMU, ImuSample, StreamParser, encode_frame, pack_imu, unpack_imu

BUILD = Path(__file__).resolve().parent.parent / "protocol" / "build"
EXE = next((p for p in (BUILD / "make_stream.exe", BUILD / "make_stream") if p.exists()), None)
N = 300   # more than 256, so the sequence counter wraps


def expected_sample(k):
    """Same formula as protocol/tools/make_stream.cpp."""
    return ImuSample(1000 * k, (7 * k - 300, -5 * k, 16384), (3 * k, -11 * k, k - 128))


@pytest.mark.skipif(EXE is None and not os.environ.get("CI"),
                    reason="C++ not built: cmake --build protocol/build")
def test_cpp_stream_matches_python():
    assert EXE is not None, "make_stream not built: run cmake --build protocol/build"
    out = subprocess.run([str(EXE), str(N)], capture_output=True, text=True, check=True).stdout
    cpp_bytes = bytes.fromhex(out.strip())

    py_bytes = b"".join(encode_frame(MSG_IMU, k % 256, pack_imu(expected_sample(k)))
                        for k in range(N))
    assert cpp_bytes == py_bytes

    p = StreamParser()
    frames = p.feed(cpp_bytes)
    assert len(frames) == N
    assert [unpack_imu(f.payload) for f in frames] == [expected_sample(k) for k in range(N)]
    assert p.stats.crc_errors == 0 and p.stats.lost_frames == 0
