"""Unit tests for ``museum_pointing_selector.tf_validation``.

The validator is a thin wrapper around
``tf2_ros.buffer.Buffer.can_transform``, but the wrapper itself is
load-bearing: it must:

  * always return a :class:`TfStatus` (never raise),
  * never block longer than ``timeout_sec``,
  * render the missing edge in the canonical ``"source -> target"``
    form so downstream tooling, runbooks, and the memory checkpoint
    (plan task-15) can grep for it.

We cover the wrapper logic with a tiny stub buffer that records its
arguments and returns a configured bool/exception. The stub avoids
spinning up rclpy and tf2_ros inside the test process, so the test
runs in the same isolated pytest invocation that the rest of the
package already uses.
"""

from __future__ import annotations

import sys
from pathlib import Path
from typing import Any, List, Optional

import pytest

# Bootstrap: make the package importable when pytest is invoked from
# a checkout without a colcon install overlay (mirrors conftest.py).
_PKG_SRC = Path(__file__).resolve().parents[1] / "museum_pointing_selector"
if str(_PKG_SRC.parent) not in sys.path:
    sys.path.insert(0, str(_PKG_SRC.parent))

from museum_pointing_selector.tf_validation import (  # noqa: E402,F401
    TfStatus,
    format_missing_edge,
    validate_map_to_camera_link,
)


# ---------------------------------------------------------------------------
# Stub Buffer
# ---------------------------------------------------------------------------


class _StubBuffer:
    """Drop-in replacement for ``tf2_ros.buffer.Buffer`` for unit tests.

    Records every call to ``can_transform`` and returns a configurable
    value or raises a configurable exception. It implements the exact
    call shape used by the validator, so the wrapper logic (and only
    the wrapper logic) is exercised.
    """

    def __init__(
        self,
        return_value: bool = False,
        raise_exc: Optional[BaseException] = None,
    ) -> None:
        self.return_value = return_value
        self.raise_exc = raise_exc
        self.calls: List[dict] = []

    def can_transform(
        self,
        target_frame: str,
        source_frame: str,
        time: Any,
        timeout: Any,
    ) -> bool:
        self.calls.append(
            {
                "target_frame": target_frame,
                "source_frame": source_frame,
                "time": time,
                "timeout": timeout,
            }
        )
        if self.raise_exc is not None:
            raise self.raise_exc
        return self.return_value


# ---------------------------------------------------------------------------
# format_missing_edge
# ---------------------------------------------------------------------------


class TestFormatMissingEdge:
    def test_canonical_arrow_form(self) -> None:
        assert format_missing_edge("map", "camera_link") == "map -> camera_link"

    def test_round_trip_format(self) -> None:
        # Symmetric for any frame pair: the wrapper builds the
        # missing_edges list using this exact string.
        out = format_missing_edge("base_footprint", "base_link")
        assert out == "base_footprint -> base_link"
        assert " -> " in out


# ---------------------------------------------------------------------------
# validate_map_to_camera_link - happy / missing / error
# ---------------------------------------------------------------------------


class TestValidateMapToCameraLink:
    def test_available_when_buffer_returns_true(self) -> None:
        buf = _StubBuffer(return_value=True)
        status = validate_map_to_camera_link(
            buf, target_frame="camera_link", source_frame="map",
            timeout_sec=0.5,
        )
        assert status.available is True
        assert status.missing_edges == []
        assert status.last_error is None
        # The buffer must have been called exactly once with the
        # expected frame pair and a non-negative timeout.
        assert len(buf.calls) == 1
        call = buf.calls[0]
        assert call["target_frame"] == "camera_link"
        assert call["source_frame"] == "map"
        # The rclpy Duration exposes ``nanoseconds``; check it is
        # in the right ballpark for the 0.5 s we asked for.
        ns = int(call["timeout"].nanoseconds)
        assert 400_000_000 <= ns <= 600_000_000

    def test_missing_edge_in_canonical_form(self) -> None:
        buf = _StubBuffer(return_value=False)
        status = validate_map_to_camera_link(
            buf, target_frame="camera_link", source_frame="map",
            timeout_sec=0.1,
        )
        assert status.available is False
        assert status.missing_edges == ["map -> camera_link"]
        assert status.last_error is not None
        # The last_error string should mention the source->target
        # edge so a log-grepping operator can find it.
        assert "map -> camera_link" in status.last_error
        # And it should also mention the timeout used.
        assert "0.100" in status.last_error or "0.1" in status.last_error

    def test_custom_frames_round_trip(self) -> None:
        buf = _StubBuffer(return_value=False)
        status = validate_map_to_camera_link(
            buf, target_frame="base_link", source_frame="odom",
            timeout_sec=0.0,
        )
        assert status.available is False
        assert status.missing_edges == ["odom -> base_link"]
        # The default arguments (target=camera_link, source=map)
        # must not leak in when the caller overrides them.
        assert "map" not in status.missing_edges[0]

    def test_buffer_exception_is_surfaced(self) -> None:
        class _Boom(RuntimeError):
            pass

        buf = _StubBuffer(raise_exc=_Boom("simulated tf2_ros failure"))
        status = validate_map_to_camera_link(
            buf, target_frame="camera_link", source_frame="map",
            timeout_sec=0.2,
        )
        assert status.available is False
        assert status.missing_edges == ["map -> camera_link"]
        assert status.last_error is not None
        assert "can_transform raised" in status.last_error
        assert "simulated tf2_ros failure" in status.last_error

    def test_none_buffer_is_reported_as_missing(self) -> None:
        # A None buffer is a programming error but the wrapper
        # must surface it as a structured TfStatus, not raise.
        status = validate_map_to_camera_link(
            None, target_frame="camera_link", source_frame="map",
            timeout_sec=0.1,
        )
        assert status.available is False
        assert status.missing_edges == ["map -> camera_link"]
        assert status.last_error == "tf buffer is None"

    @pytest.mark.parametrize("bad", [-1.0, -0.0001])
    def test_negative_timeout_is_clamped(self, bad: float) -> None:
        buf = _StubBuffer(return_value=True)
        # The wrapper must not raise on a negative timeout; the
        # underlying Duration(0) is the documented "non-blocking"
        # semantics.
        status = validate_map_to_camera_link(
            buf, target_frame="camera_link", source_frame="map",
            timeout_sec=bad,
        )
        assert status.available is True
        ns = int(buf.calls[0]["timeout"].nanoseconds)
        assert ns == 0

    def test_non_numeric_timeout_falls_back_to_zero(self) -> None:
        buf = _StubBuffer(return_value=True)
        status = validate_map_to_camera_link(
            buf, target_frame="camera_link", source_frame="map",
            timeout_sec="not-a-number",  # type: ignore[arg-type]
        )
        # No exception; the wrapper normalises to a 0-s timeout.
        assert status.available is True
        ns = int(buf.calls[0]["timeout"].nanoseconds)
        assert ns == 0

    def test_default_arguments(self) -> None:
        buf = _StubBuffer(return_value=True)
        status = validate_map_to_camera_link(buf)
        assert status.available is True
        call = buf.calls[0]
        assert call["target_frame"] == "camera_link"
        assert call["source_frame"] == "map"
        # 1.0 s default => 1e9 ns.
        assert int(call["timeout"].nanoseconds) == 1_000_000_000
