from __future__ import annotations

import pytest

from museum_pointing_selector_gui.localization_client import (
    LocalizationClientError,
    Ros2CliLocalizationClient,
)


def test_parse_state_snapshot_extracts_pose_fields() -> None:
    client = Ros2CliLocalizationClient()
    snapshot = client._parse_trigger_output(
        "success=True, message='state=SUCCEEDED; x=1.250; y=-0.500; yaw=1.570; cov=(0.1, 0.1, 0.1)'"
    )
    assert snapshot.state == 'SUCCEEDED'
    assert snapshot.x == pytest.approx(1.25)
    assert snapshot.y == pytest.approx(-0.5)
    assert snapshot.yaw == pytest.approx(1.57)


def test_parse_state_snapshot_rejects_failed_non_state_response() -> None:
    client = Ros2CliLocalizationClient()
    with pytest.raises(LocalizationClientError):
        client._parse_trigger_output(
            "success=False, message='global localization service unavailable'"
        )
