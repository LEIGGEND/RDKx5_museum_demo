import json
import os
import sys
from pathlib import Path

_SRC_PARENT = os.path.abspath(os.path.join(os.path.dirname(__file__), os.pardir))
if _SRC_PARENT not in sys.path:
    sys.path.insert(0, _SRC_PARENT)

from museum_pointing_selector.pointing_status_file_bridge_node import (
    _parse_debug_payload,
    _should_write_status,
    _status_write_key,
    _status_document,
    _write_status_file,
)


def test_parse_debug_payload_accepts_object():
    payload, error = _parse_debug_payload('{"state":"CANDIDATE","confidence":0.8}')

    assert error is None
    assert payload == {"state": "CANDIDATE", "confidence": 0.8}


def test_parse_debug_payload_rejects_non_object():
    payload, error = _parse_debug_payload('["NO_RESULT"]')

    assert payload is None
    assert error == "expected JSON object, got list"


def test_status_document_wraps_payload():
    document = _status_document(
        source_topic="/museum_pointing/debug",
        raw_payload='{"state":"NO_RESULT"}',
        payload={"state": "NO_RESULT", "reason": "no_joints"},
        received_wall_time=42.5,
    )

    assert document["ok"] is True
    assert document["source_topic"] == "/museum_pointing/debug"
    assert document["payload"]["reason"] == "no_joints"
    assert document["received_wall_time"] == 42.5


def test_write_status_file_creates_parent_and_json(tmp_path: Path):
    output_path = tmp_path / "web" / "pointing_status.json"

    _write_status_file(output_path, {"ok": True, "payload": {"state": "TF_FAILURE"}})

    assert json.loads(output_path.read_text(encoding="utf-8")) == {
        "ok": True,
        "payload": {"state": "TF_FAILURE"},
    }
    assert output_path.stat().st_mode & 0o777 == 0o644


def test_status_write_key_tracks_visible_payload_fields():
    document = _status_document(
        source_topic="/museum_pointing/debug",
        raw_payload='{"state":"CANDIDATE"}',
        payload={
            "state": "CANDIDATE",
            "reason": "candidate_ready",
            "exhibit_id": "exhibit_001",
            "confidence": 0.92,
        },
        received_wall_time=1.0,
    )

    assert _status_write_key(document) == (
        "CANDIDATE",
        "candidate_ready",
        "exhibit_001",
        0.92,
        True,
    )


def test_should_write_status_rate_limits_unchanged_updates():
    key = ("NO_RESULT", "arm_withdrawn", None, 0.0, True)

    assert _should_write_status(
        last_write_monotonic=None,
        now_monotonic=10.0,
        min_write_interval_sec=0.5,
        last_write_key=None,
        write_key=key,
    ) is True
    assert _should_write_status(
        last_write_monotonic=10.0,
        now_monotonic=10.2,
        min_write_interval_sec=0.5,
        last_write_key=key,
        write_key=key,
    ) is False
    assert _should_write_status(
        last_write_monotonic=10.0,
        now_monotonic=10.6,
        min_write_interval_sec=0.5,
        last_write_key=key,
        write_key=key,
    ) is True
    assert _should_write_status(
        last_write_monotonic=10.0,
        now_monotonic=10.2,
        min_write_interval_sec=0.5,
        last_write_key=key,
        write_key=("TF_FAILURE", "tf_unavailable", None, 0.0, True),
    ) is True
