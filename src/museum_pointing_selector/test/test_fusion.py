"""Tests for ``museum_pointing_selector.fusion``.

The fusion module is the integration glue between:

  * the upstream TROS ``hand_lmk_detection`` chain (joints
    observations, duck-typed as ``PerceptionTargets``),
  * the v1 shoulder / elbow / wrist pointing-geometry core
    (:mod:`museum_pointing_selector.geometry`), and
  * the semantic-map exhibit annotations produced by the annotation
    loader (:mod:`museum_pointing_selector.annotation_loader`).

These tests pin the public contract of :func:`joints_from_perception_targets`
and :func:`lift_and_resolve`. The three load-bearing scenarios
called out in the plan task-10 QA section are covered explicitly:

  1. **Synthetic valid case resolves to expected exhibit id.**
  2. **Missing-depth fallback lowers confidence or emits no-result**
     rather than a false hit.
  3. **Ray that misses all exhibits returns None.**

The tests are pure-Python. No ``rclpy``, no ROS runtime, no colcon
install overlay required. The joints fixtures are plain ``dict``
literals (the "deterministic joints fixture" the plan calls out for
offline integration evidence) and the exhibit fixtures are
``ExhibitAnnotation`` instances constructed directly in-process so
the tests are independent of the sample semantic-map file.
"""

from __future__ import annotations

import math
import os
import sys
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import pytest

# Make the package importable when pytest is invoked from a checkout
# without the colcon install overlay. Mirrors test_geometry.py /
# test_annotation_loader.py.
_PKG_SRC_PARENT = Path(__file__).resolve().parents[1]
if str(_PKG_SRC_PARENT) not in sys.path:
    sys.path.insert(0, str(_PKG_SRC_PARENT))

from museum_pointing_selector.annotation_loader import (  # noqa: E402
    ExhibitAnnotation,
    ExhibitPose,
    ExhibitRegion,
)
from museum_pointing_selector.fusion import (  # noqa: E402
    DEFAULT_MAP_FRAME,
    DEFAULT_POSE_HIT_RADIUS,
    RankedRaySelection,
    ResolvedCandidate,
    joints_from_perception_targets,
    lift_and_resolve,
    rank_prepared_ray,
    prepare_annotations,
    select_prepared_ray,
)
from museum_pointing_selector.geometry import (  # noqa: E402
    PointingRayCandidate,
    compute_pointing_ray,
)


# ---------------------------------------------------------------------------
# Deterministic joints fixture
# ---------------------------------------------------------------------------
#
# The plan explicitly requires the per-rosbag integration test to be
# driven by a deterministic joints fixture, not by rclpy. The fixture
# below is a hand-built, fully reproducible representation of what
# the upstream perception chain would emit in a "visitor pointing
# straight ahead in the +x direction" scenario:
#
#   shoulder  (0.00, 0.00, 1.20)   at the visitor's shoulder
#   elbow     (0.20, 0.00, 1.10)   bent slightly downward
#   wrist     (0.55, 0.00, 1.20)   extended forward
#   hand      (0.60, 0.00, 1.20)   a few cm past the wrist
#
# All three arm joints are collinear along the +x direction so the
# fused SEW direction is exactly (+1, 0, 0). The wrist sits at
# x = 0.55 m in front of the robot, which is inside the v1 visitor
# operating range (0.5 m to 1.5 m in front of the robot).
_NOMINAL_JOINTS_RAW: Dict[str, Tuple[float, float, float]] = {
    "left_shoulder": (0.00, 0.00, 1.20),
    "left_elbow": (0.20, 0.00, 1.10),
    "left_wrist": (0.55, 0.00, 1.20),
    "left_hand": (0.60, 0.00, 1.20),
}


# ---------------------------------------------------------------------------
# Exhibit fixture builders
# ---------------------------------------------------------------------------


def _region_exhibit(
    exhibit_id: str,
    x_min: float,
    y_min: float,
    x_max: float,
    y_max: float,
    *,
    frame: str = DEFAULT_MAP_FRAME,
    label: str = "",
) -> ExhibitAnnotation:
    """Build an exhibit with only a region (the most common shape)."""
    return ExhibitAnnotation(
        id=exhibit_id,
        frame=frame,
        label=label or exhibit_id,
        pose=None,
        region=ExhibitRegion(
            x_min=x_min, y_min=y_min, x_max=x_max, y_max=y_max
        ),
        aliases=[],
    )


def _pose_exhibit(
    exhibit_id: str,
    x: float,
    y: float,
    yaw: Optional[float] = None,
    *,
    frame: str = DEFAULT_MAP_FRAME,
    label: str = "",
) -> ExhibitAnnotation:
    """Build an exhibit with only a pose (no region)."""
    return ExhibitAnnotation(
        id=exhibit_id,
        frame=frame,
        label=label or exhibit_id,
        pose=ExhibitPose(x=x, y=y, yaw=yaw),
        region=None,
        aliases=[],
    )


# ---------------------------------------------------------------------------
# joints_from_perception_targets
# ---------------------------------------------------------------------------


class TestJointsFromDictFixture:
    """The deterministic joints fixture path: a plain ``dict``."""

    def test_full_sew_dict_yields_all_four_joints(self) -> None:
        joints = joints_from_perception_targets(_NOMINAL_JOINTS_RAW)
        assert joints["shoulder"] == _NOMINAL_JOINTS_RAW["left_shoulder"]
        assert joints["elbow"] == _NOMINAL_JOINTS_RAW["left_elbow"]
        assert joints["wrist"] == _NOMINAL_JOINTS_RAW["left_wrist"]
        assert joints["hand"] == _NOMINAL_JOINTS_RAW["left_hand"]
        # Frame is recorded as metadata.
        assert joints["_frame_id"] == "camera_link"

    def test_right_side_aliases_are_accepted(self) -> None:
        # A two-arm visitor (or a right-arm-only one) must work the
        # same way: the *_right_* aliases are the symmetric fallback.
        joints = joints_from_perception_targets(
            {
                "right_shoulder": (1.0, 0.0, 1.2),
                "right_elbow": (1.2, 0.0, 1.1),
                "right_wrist": (1.4, 0.0, 1.2),
                "right_hand": (1.5, 0.0, 1.2),
            }
        )
        assert joints["shoulder"] == (1.0, 0.0, 1.2)
        assert joints["elbow"] == (1.2, 0.0, 1.1)
        assert joints["wrist"] == (1.4, 0.0, 1.2)
        assert joints["hand"] == (1.5, 0.0, 1.2)

    def test_longer_side_wins_when_both_present(self) -> None:
        joints = joints_from_perception_targets(
            {
                "left_shoulder": (0.0, 0.0, 1.2),
                "left_elbow": (0.1, 0.0, 1.2),
                "left_wrist": (0.2, 0.0, 1.2),
                "left_hand": (0.25, 0.0, 1.2),
                "right_shoulder": (0.0, 0.0, 1.2),
                "right_elbow": (0.4, 0.0, 1.2),
                "right_wrist": (0.8, 0.0, 1.2),
                "right_hand": (1.0, 0.0, 1.2),
            }
        )
        assert joints["shoulder"] == (0.0, 0.0, 1.2)
        assert joints["elbow"] == (0.4, 0.0, 1.2)
        assert joints["wrist"] == (0.8, 0.0, 1.2)
        assert joints["hand"] == (1.0, 0.0, 1.2)

    def test_falls_back_to_left_when_side_scores_tie(self) -> None:
        joints = joints_from_perception_targets(
            {
                "left_shoulder": (0.0, 0.0, 1.2),
                "right_shoulder": (9.0, 9.0, 9.0),
            }
        )
        assert joints["shoulder"] == (0.0, 0.0, 1.2)

    def test_missing_keys_become_none(self) -> None:
        joints = joints_from_perception_targets(
            {"left_shoulder": (0.0, 0.0, 0.0), "left_elbow": (0.2, 0.0, 0.0)}
        )
        assert joints["shoulder"] == (0.0, 0.0, 0.0)
        assert joints["elbow"] == (0.2, 0.0, 0.0)
        assert joints["wrist"] is None
        assert joints["hand"] is None

    def test_empty_dict_yields_all_none(self) -> None:
        joints = joints_from_perception_targets({})
        assert joints == {
            "shoulder": None,
            "elbow": None,
            "wrist": None,
            "hand": None,
            "_frame_id": "camera_link",
        }

    def test_none_input_is_treated_as_empty(self) -> None:
        joints = joints_from_perception_targets(None)
        assert joints["shoulder"] is None
        assert joints["elbow"] is None
        assert joints["wrist"] is None
        assert joints["hand"] is None

    def test_frame_id_is_recorded(self) -> None:
        joints = joints_from_perception_targets(
            {"left_wrist": (0.5, 0.0, 1.0)}, frame_id="odom"
        )
        assert joints["_frame_id"] == "odom"

    def test_wrong_length_coords_are_dropped(self) -> None:
        joints = joints_from_perception_targets(
            {
                "left_shoulder": (0.0, 0.0),  # 2D, not 3D
                "left_wrist": (0.5, 0.0, 1.0),  # OK
            }
        )
        assert joints["shoulder"] is None
        assert joints["wrist"] == (0.5, 0.0, 1.0)

    def test_nan_coords_are_dropped(self) -> None:
        joints = joints_from_perception_targets(
            {
                "left_wrist": (float("nan"), 0.0, 1.0),
                "left_elbow": (0.2, 0.0, 1.0),
            }
        )
        assert joints["wrist"] is None
        assert joints["elbow"] == (0.2, 0.0, 1.0)


class TestJointsFromListFixture:
    """Sequence-of-entries input (the ``ai_msgs/msg/Point`` shape)."""

    def test_list_of_dicts(self) -> None:
        joints = joints_from_perception_targets(
            [
                {"type": "left_shoulder", "point": (0.0, 0.0, 0.0)},
                {"type": "left_wrist", "point": (0.55, 0.0, 1.20)},
            ]
        )
        assert joints["shoulder"] == (0.0, 0.0, 0.0)
        assert joints["wrist"] == (0.55, 0.0, 1.20)
        assert joints["elbow"] is None
        assert joints["hand"] is None

    def test_list_of_tuples(self) -> None:
        joints = joints_from_perception_targets(
            [
                ("left_elbow", (0.20, 0.0, 1.10)),
                ("left_hand", (0.60, 0.0, 1.20)),
            ]
        )
        assert joints["elbow"] == (0.20, 0.0, 1.10)
        assert joints["hand"] == (0.60, 0.0, 1.20)

    def test_alternate_dict_keys_point_xyz_position(self) -> None:
        # The helper accepts point / xyz / position as the coordinate
        # field, matching the variants seen in different TROS message
        # generations.
        joints = joints_from_perception_targets(
            [
                {"type": "left_wrist", "xyz": (0.55, 0.0, 1.20)},
                {"type": "left_hand", "position": (0.60, 0.0, 1.20)},
            ]
        )
        assert joints["wrist"] == (0.55, 0.0, 1.20)
        assert joints["hand"] == (0.60, 0.0, 1.20)


class TestJointsFromDuckTypedPerceptionTargets:
    """Live TROS ``PerceptionTargets``-like object: ``.targets`` with
    per-ROI ``.points`` (or ``.keypoints``) carrying ``.type`` and
    ``.point`` attributes."""

    def test_duck_typed_object_with_attributes(self) -> None:
        class _FakePoint:
            def __init__(self, type_: str, xyz: Tuple[float, float, float]):
                self.type = type_
                self.point = xyz

        class _FakeRoi:
            def __init__(self, points: List[_FakePoint]):
                self.points = points

        class _FakeTargets:
            def __init__(self, targets: List[_FakeRoi]):
                self.targets = targets

        fake = _FakeTargets(
            [
                _FakeRoi(
                    [
                        _FakePoint("left_shoulder", (0.0, 0.0, 0.0)),
                        _FakePoint("left_wrist", (0.55, 0.0, 1.20)),
                    ]
                )
            ]
        )
        joints = joints_from_perception_targets(fake)
        assert joints["shoulder"] == (0.0, 0.0, 0.0)
        assert joints["wrist"] == (0.55, 0.0, 1.20)

    def test_duck_typed_object_with_keypoints_alias(self) -> None:
        class _FakePoint:
            def __init__(self, type_: str, xyz: Tuple[float, float, float]):
                self.type = type_
                self.point = xyz

        class _FakeRoi:
            def __init__(self, keypoints: List[_FakePoint]):
                self.keypoints = keypoints  # alternate attribute name

        class _FakeTargets:
            def __init__(self, targets: List[_FakeRoi]):
                self.targets = targets

        fake = _FakeTargets(
            [
                _FakeRoi(
                    [
                        _FakePoint("left_elbow", (0.20, 0.0, 1.10)),
                    ]
                )
            ]
        )
        joints = joints_from_perception_targets(fake)
        assert joints["elbow"] == (0.20, 0.0, 1.10)


class TestJointsIntoGeometryCore:
    """The output of :func:`joints_from_perception_targets` feeds the
    geometry core directly. This test pins that hand-off."""

    def test_nominal_fixture_runs_through_geometry_core(self) -> None:
        joints = joints_from_perception_targets(_NOMINAL_JOINTS_RAW)
        ray = compute_pointing_ray(joints)
        # Collinear SEW -> fused axis is +x (unit vector).
        assert ray.is_accepted
        assert ray.fallback_used == "sew_hand"
        assert ray.confidence == pytest.approx(0.95, abs=1e-9)
        # Origin is the hand (refinement).
        assert ray.origin_3d == _NOMINAL_JOINTS_RAW["left_hand"]
        # Direction is +x.
        assert ray.direction_3d == pytest.approx((1.0, 0.0, 0.0), abs=1e-9)


# ---------------------------------------------------------------------------
# lift_and_resolve: synthetic valid case
# ---------------------------------------------------------------------------


class TestLiftAndResolveHit:
    """A well-formed ray, lifted into the map frame, must resolve to
    the exhibit whose region the ray enters first."""

    def test_resolves_to_closest_region_along_ray(self) -> None:
        # The robot is at the map origin. The visitor points along
        # +x in the map frame, with the SEW geometry producing a
        # ray at (0, 0, 1.20) pointing in (+1, 0, 0). Two exhibits
        # are placed along the ray at different distances; the
        # closer one must win.
        ray = PointingRayCandidate(
            origin_3d=(0.0, 0.0, 1.20),
            direction_3d=(1.0, 0.0, 0.0),
            confidence=0.90,
            fallback_used="sew",
        )
        exhibits = [
            _region_exhibit("near", x_min=1.5, y_min=-0.5, x_max=2.5, y_max=0.5),
            _region_exhibit("far", x_min=3.5, y_min=-0.5, x_max=4.5, y_max=0.5),
        ]
        cand = lift_and_resolve(ray, exhibits)
        assert cand is not None
        assert isinstance(cand, ResolvedCandidate)
        assert cand.exhibit_id == "near"
        # The hit is at the entry of the near region (x = 1.5).
        assert cand.ray_distance == pytest.approx(1.5, abs=1e-9)
        assert cand.confidence == pytest.approx(0.90, abs=1e-9)
        assert cand.frame_id == "map"

    def test_ray_origin_inside_region_is_ignored(self) -> None:
        ray = PointingRayCandidate(
            origin_3d=(2.0, 0.0, 1.20),
            direction_3d=(1.0, 0.0, 0.0),
            confidence=0.90,
            fallback_used="sew",
        )
        exhibits = [
            _region_exhibit("inside", x_min=1.5, y_min=-0.5, x_max=2.5, y_max=0.5),
        ]
        cand = lift_and_resolve(ray, exhibits)
        assert cand is None

    def test_ray_origin_inside_one_region_can_select_next_region(self) -> None:
        ray = PointingRayCandidate(
            origin_3d=(0.0, 0.0, 1.20),
            direction_3d=(1.0, 0.0, 0.0),
            confidence=0.95,
            fallback_used="sew_hand",
        )
        exhibits = [
            _region_exhibit("origin_region", x_min=-0.5, y_min=-0.5, x_max=0.5, y_max=0.5),
            _region_exhibit("pointed_region", x_min=0.7, y_min=-0.5, x_max=1.2, y_max=0.5),
        ]
        cand = lift_and_resolve(ray, exhibits)
        assert cand is not None
        assert cand.exhibit_id == "pointed_region"
        assert cand.ray_distance == pytest.approx(0.7, abs=1e-9)

    def test_pose_only_exhibit_hit_within_radius(self) -> None:
        # No region: the function must fall back to the pose-point
        # hit model. Here the ray comes within 0.3 m of the pose
        # (default radius is 0.5 m), so it counts as a hit.
        ray = PointingRayCandidate(
            origin_3d=(0.0, 0.0, 1.20),
            direction_3d=(1.0, 0.0, 0.0),
            confidence=0.90,
            fallback_used="sew",
        )
        exhibits = [
            _pose_exhibit("pose_only", x=2.0, y=0.20, yaw=0.0),
        ]
        cand = lift_and_resolve(ray, exhibits)
        assert cand is not None
        assert cand.exhibit_id == "pose_only"
        # Closest approach: the perpendicular foot from the pose to
        # the ray. The ray passes (0, 0, 1.2) along +x. The pose is
        # at (2.0, 0.20). Perpendicular foot is at (2.0, 0.0), so
        # t = 2.0 and the closest-approach distance is 0.20 m
        # (well within the 0.5 m radius).
        assert cand.ray_distance == pytest.approx(2.0, abs=1e-9)

    def test_pose_only_exhibit_misses_when_outside_radius(self) -> None:
        # Same setup as above but the pose is 0.8 m off-axis, which
        # is outside the 0.5 m pose_hit_radius. The pose-only
        # exhibit must NOT be hit.
        ray = PointingRayCandidate(
            origin_3d=(0.0, 0.0, 1.20),
            direction_3d=(1.0, 0.0, 0.0),
            confidence=0.90,
            fallback_used="sew",
        )
        exhibits = [
            _pose_exhibit("pose_only_far", x=2.0, y=0.80, yaw=0.0),
        ]
        cand = lift_and_resolve(ray, exhibits)
        assert cand is None

    def test_tie_break_prefers_closest_positive_t(self) -> None:
        # Three exhibits, all intersected, with overlapping
        # forward-facing ranges. The function must pick the one
        # with the smallest positive t.
        ray = PointingRayCandidate(
            origin_3d=(0.0, 0.0, 1.20),
            direction_3d=(1.0, 0.0, 0.0),
            confidence=0.90,
            fallback_used="sew",
        )
        exhibits = [
            _region_exhibit("middle", x_min=2.0, y_min=-0.5, x_max=3.0, y_max=0.5),
            _region_exhibit("first", x_min=0.5, y_min=-0.5, x_max=1.0, y_max=0.5),
            _region_exhibit("last", x_min=4.0, y_min=-0.5, x_max=5.0, y_max=0.5),
        ]
        cand = lift_and_resolve(ray, exhibits)
        assert cand is not None
        assert cand.exhibit_id == "first"
        assert cand.ray_distance == pytest.approx(0.5, abs=1e-9)

    def test_mixed_pose_and_region_exhibits(self) -> None:
        # Region-style and pose-style exhibits must be intersected
        # uniformly. The region is closer, so it wins.
        ray = PointingRayCandidate(
            origin_3d=(0.0, 0.0, 1.20),
            direction_3d=(1.0, 0.0, 0.0),
            confidence=0.90,
            fallback_used="sew",
        )
        exhibits = [
            _pose_exhibit("pose_late", x=5.0, y=0.0, yaw=0.0),
            _region_exhibit("region_early", x_min=1.0, y_min=-0.3, x_max=1.4, y_max=0.3),
        ]
        cand = lift_and_resolve(ray, exhibits)
        assert cand is not None
        assert cand.exhibit_id == "region_early"
        assert cand.ray_distance == pytest.approx(1.0, abs=1e-9)

    def test_z_component_does_not_affect_2d_intersection(self) -> None:
        # The visitor's arm is at z = 1.20 m; the resolver
        # operates on the (x, y) plane and ignores z. A ray with a
        # strong z component but no x/y footprint must still miss
        # all exhibits.
        ray = PointingRayCandidate(
            origin_3d=(0.0, 0.0, 1.20),
            direction_3d=(0.0, 0.0, 1.0),  # straight up
            confidence=0.90,
            fallback_used="sew",
        )
        exhibits = [
            _region_exhibit("ground", x_min=0.5, y_min=-0.5, x_max=1.5, y_max=0.5),
        ]
        cand = lift_and_resolve(ray, exhibits)
        # The ray has (dx, dy) = (0, 0): it never enters the box.
        assert cand is None

    def test_rank_prepared_ray_returns_sorted_candidates(self) -> None:
        ray = PointingRayCandidate(
            origin_3d=(0.0, 0.0, 1.20),
            direction_3d=(1.0, 0.0, 0.0),
            confidence=0.90,
            fallback_used="sew",
        )
        exhibits = prepare_annotations(
            [
                _region_exhibit("near", x_min=1.0, y_min=-0.3, x_max=1.4, y_max=0.3),
                _pose_exhibit("later", x=4.0, y=0.1, yaw=0.0),
            ]
        )

        ranked = rank_prepared_ray(ray, exhibits, top_k=2)

        assert [candidate.exhibit_id for candidate in ranked] == ["near", "later"]
        assert ranked[0].score >= ranked[1].score

    def test_select_prepared_ray_returns_margin(self) -> None:
        ray = PointingRayCandidate(
            origin_3d=(0.0, 0.0, 1.20),
            direction_3d=(1.0, 0.0, 0.0),
            confidence=0.90,
            fallback_used="sew",
        )
        exhibits = prepare_annotations(
            [
                _region_exhibit("first", x_min=0.8, y_min=-0.2, x_max=1.2, y_max=0.2),
                _region_exhibit("second", x_min=2.5, y_min=-0.2, x_max=2.9, y_max=0.2),
            ]
        )

        selection = select_prepared_ray(ray, exhibits, top_k=2)

        assert selection is not None
        assert isinstance(selection, RankedRaySelection)
        assert selection.primary.exhibit_id == "first"
        assert selection.margin > 0.0


# ---------------------------------------------------------------------------
# lift_and_resolve: missing-depth / no-result path
# ---------------------------------------------------------------------------


class TestLiftAndResolveMissingDepth:
    """When the upstream depth sampler cannot produce a usable 3D
    point at the hand/wrist pixel, the joints dict that reaches the
    geometry core is empty or only partially populated. The
    geometry core drops to the ``"insufficient"`` rule and returns
    a rejected candidate; :func:`lift_and_resolve` must short-circuit
    to ``None`` rather than fabricating a hit."""

    def test_empty_joints_dict_produces_no_result(self) -> None:
        # No joints at all -> the geometry core returns a rejected
        # candidate (the "no depth sampled" case end-to-end).
        joints = joints_from_perception_targets({})
        ray = compute_pointing_ray(joints)
        assert not ray.is_accepted
        assert ray.fallback_used == "insufficient"
        assert ray.confidence == 0.0

        # The fusion must return None (no-result), not a fabricated
        # hit on the closest exhibit.
        exhibits = [
            _region_exhibit("any", x_min=1.0, y_min=-0.5, x_max=2.0, y_max=0.5),
        ]
        cand = lift_and_resolve(ray, exhibits)
        assert cand is None

    def test_none_joints_input_produces_no_result(self) -> None:
        joints = joints_from_perception_targets(None)
        ray = compute_pointing_ray(joints)
        assert not ray.is_accepted
        exhibits = [
            _region_exhibit("any", x_min=1.0, y_min=-0.5, x_max=2.0, y_max=0.5),
        ]
        cand = lift_and_resolve(ray, exhibits)
        assert cand is None

    def test_partial_joints_missing_wrist_produces_no_result(self) -> None:
        # v1 SEW fused axis requires the wrist. If the wrist is
        # missing because its depth is unreliable, the geometry
        # core drops to the partial-joint ladder; with only the
        # shoulder and elbow, there is no usable ray either.
        joints = joints_from_perception_targets(
            {
                "left_shoulder": (0.0, 0.0, 1.20),
                "left_elbow": (0.20, 0.0, 1.10),
                # No wrist: depth sampler returned NaN/Inf.
            }
        )
        ray = compute_pointing_ray(joints)
        assert not ray.is_accepted
        assert ray.fallback_used == "insufficient"

        exhibits = [
            _region_exhibit(
                "in_front", x_min=0.5, y_min=-0.5, x_max=1.5, y_max=0.5
            ),
        ]
        cand = lift_and_resolve(ray, exhibits)
        # No false hit: the resolver refuses to guess.
        assert cand is None

    def test_rejected_ray_with_exhibits_returns_none(self) -> None:
        # A directly-constructed rejected candidate (the
        # geometry-core's "insufficient" output) is also a no-result
        # for the fusion. This is the unit-level shortcut path
        # used by the ROS node when the geometry core bails.
        rejected = PointingRayCandidate(
            origin_3d=None,
            direction_3d=None,
            confidence=0.0,
            fallback_used="insufficient",
        )
        exhibits = [
            _region_exhibit(
                "any", x_min=1.0, y_min=-0.5, x_max=2.0, y_max=0.5
            ),
        ]
        assert lift_and_resolve(rejected, exhibits) is None

    def test_missing_depth_does_not_emit_low_confidence_hit(self) -> None:
        # Contract: the missing-depth path must NOT silently lower
        # the confidence to produce a hit. The function either
        # returns the original confidence (ray accepted) or None
        # (ray rejected). It must not interpolate.
        joints = joints_from_perception_targets({})
        rejected_ray = compute_pointing_ray(joints)
        exhibits = [
            _region_exhibit("any", x_min=1.0, y_min=-0.5, x_max=2.0, y_max=0.5),
        ]
        cand = lift_and_resolve(rejected_ray, exhibits)
        assert cand is None, (
            "missing-depth must emit no-result, not a low-confidence hit"
        )


# ---------------------------------------------------------------------------
# lift_and_resolve: ray that misses all exhibits
# ---------------------------------------------------------------------------


class TestLiftAndResolveMiss:
    """The third QA scenario: a ray that does not intersect any
    exhibit's region/pose returns ``None``."""

    def test_ray_pointing_away_from_all_exhibits(self) -> None:
        # Ray points in -x; all exhibits are in +x.
        ray = PointingRayCandidate(
            origin_3d=(0.0, 0.0, 1.20),
            direction_3d=(-1.0, 0.0, 0.0),
            confidence=0.90,
            fallback_used="sew",
        )
        exhibits = [
            _region_exhibit(
                "east", x_min=2.0, y_min=-0.5, x_max=3.0, y_max=0.5
            ),
        ]
        assert lift_and_resolve(ray, exhibits) is None

    def test_ray_pointing_off_to_the_side(self) -> None:
        # Ray points in +y; exhibits are in +x.
        ray = PointingRayCandidate(
            origin_3d=(0.0, 0.0, 1.20),
            direction_3d=(0.0, 1.0, 0.0),
            confidence=0.90,
            fallback_used="sew",
        )
        exhibits = [
            _region_exhibit(
                "east", x_min=2.0, y_min=-0.5, x_max=3.0, y_max=0.5
            ),
        ]
        assert lift_and_resolve(ray, exhibits) is None

    def test_ray_parallel_to_axis_outside_box_misses(self) -> None:
        # Ray runs parallel to the y axis at x = 5.0; the region
        # is at x in [0, 4], y in [2, 3]. The x-slab test sees a
        # parallel ray whose origin is outside the x range and
        # reports a miss without consulting the y-slab.
        ray = PointingRayCandidate(
            origin_3d=(5.0, 0.0, 1.20),
            direction_3d=(0.0, 1.0, 0.0),
            confidence=0.90,
            fallback_used="sew",
        )
        exhibits = [
            _region_exhibit(
                "side", x_min=0.0, y_min=2.0, x_max=4.0, y_max=3.0
            ),
        ]
        assert lift_and_resolve(ray, exhibits) is None

    def test_ray_parallel_to_axis_inside_box_hits(self) -> None:
        # Symmetric case: the parallel ray IS inside the x slab,
        # so the x-slab test defers to the y-slab test, which
        # must report a hit. This guards against a regression
        # where the parallel-axis shortcut rejects a valid hit.
        ray = PointingRayCandidate(
            origin_3d=(2.0, 0.0, 1.20),
            direction_3d=(0.0, 1.0, 0.0),
            confidence=0.90,
            fallback_used="sew",
        )
        exhibits = [
            _region_exhibit(
                "front", x_min=1.5, y_min=0.5, x_max=2.5, y_max=1.5
            ),
        ]
        cand = lift_and_resolve(ray, exhibits)
        assert cand is not None
        assert cand.exhibit_id == "front"
        # Entry point on the y-slab: y = 0.5 with dy = 1.0, so
        # t = 0.5.
        assert cand.ray_distance == pytest.approx(0.5, abs=1e-9)


# ---------------------------------------------------------------------------
# lift_and_resolve: frame and list handling
# ---------------------------------------------------------------------------


class TestLiftAndResolveFrameAwareness:
    """The function must only consider exhibits in ``map_frame``."""

    def test_exhibits_in_other_frames_are_ignored(self) -> None:
        ray = PointingRayCandidate(
            origin_3d=(0.0, 0.0, 1.20),
            direction_3d=(1.0, 0.0, 0.0),
            confidence=0.90,
            fallback_used="sew",
        )
        # An exhibit in odom (not in map) is invisible to the
        # resolver: the function must not match it.
        exhibits = [
            _region_exhibit(
                "in_odom",
                x_min=1.0,
                y_min=-0.5,
                x_max=2.0,
                y_max=0.5,
                frame="odom",
            ),
        ]
        assert lift_and_resolve(ray, exhibits) is None

    def test_mixed_frames_only_map_exhibits_considered(self) -> None:
        ray = PointingRayCandidate(
            origin_3d=(0.0, 0.0, 1.20),
            direction_3d=(1.0, 0.0, 0.0),
            confidence=0.90,
            fallback_used="sew",
        )
        # Mixed: one in odom (ignored), one in map (considered).
        exhibits = [
            _region_exhibit(
                "in_odom",
                x_min=0.5,
                y_min=-0.5,
                x_max=0.9,
                y_max=0.5,
                frame="odom",
            ),
            _region_exhibit(
                "in_map",
                x_min=1.5,
                y_min=-0.5,
                x_max=2.5,
                y_max=0.5,
                frame="map",
            ),
        ]
        cand = lift_and_resolve(ray, exhibits)
        assert cand is not None
        assert cand.exhibit_id == "in_map"

    def test_custom_map_frame_is_respected(self) -> None:
        # A non-default map_frame is honoured: exhibits must be
        # declared in that frame to be considered.
        ray = PointingRayCandidate(
            origin_3d=(0.0, 0.0, 1.20),
            direction_3d=(1.0, 0.0, 0.0),
            confidence=0.90,
            fallback_used="sew",
        )
        exhibits = [
            _region_exhibit(
                "in_map", x_min=1.0, y_min=-0.5, x_max=2.0, y_max=0.5,
                frame="map",
            ),
            _region_exhibit(
                "in_world", x_min=1.0, y_min=-0.5, x_max=2.0, y_max=0.5,
                frame="world",
            ),
        ]
        # Default map_frame: only "in_map" is a candidate.
        assert lift_and_resolve(ray, exhibits).exhibit_id == "in_map"
        # Switch the requested map_frame: only "in_world" counts.
        cand = lift_and_resolve(ray, exhibits, map_frame="world")
        assert cand is not None
        assert cand.exhibit_id == "in_world"
        assert cand.frame_id == "world"


class TestLiftAndResolveListHandling:
    """Edge cases on the ``exhibits`` argument."""

    def test_empty_exhibits_returns_none(self) -> None:
        ray = PointingRayCandidate(
            origin_3d=(0.0, 0.0, 1.20),
            direction_3d=(1.0, 0.0, 0.0),
            confidence=0.90,
            fallback_used="sew",
        )
        assert lift_and_resolve(ray, []) is None

    def test_none_exhibits_returns_none(self) -> None:
        ray = PointingRayCandidate(
            origin_3d=(0.0, 0.0, 1.20),
            direction_3d=(1.0, 0.0, 0.0),
            confidence=0.90,
            fallback_used="sew",
        )
        # The function must not crash on a None list; it returns None.
        assert lift_and_resolve(ray, None) is None

    def test_no_exhibits_in_map_frame_returns_none(self) -> None:
        ray = PointingRayCandidate(
            origin_3d=(0.0, 0.0, 1.20),
            direction_3d=(1.0, 0.0, 0.0),
            confidence=0.90,
            fallback_used="sew",
        )
        exhibits = [
            _region_exhibit(
                "a", x_min=1.0, y_min=-0.5, x_max=2.0, y_max=0.5,
                frame="odom",
            ),
            _region_exhibit(
                "b", x_min=1.0, y_min=-0.5, x_max=2.0, y_max=0.5,
                frame="base_link",
            ),
        ]
        assert lift_and_resolve(ray, exhibits) is None


# ---------------------------------------------------------------------------
# lift_and_resolve: input validation
# ---------------------------------------------------------------------------


class TestLiftAndResolveInputValidation:
    """Defensive: the function must reject malformed inputs loudly."""

    def test_non_candidate_ray_raises(self) -> None:
        # Passing a plain dict instead of a PointingRayCandidate is
        # a contract violation; the function raises TypeError so
        # the caller is forced to fix the wiring.
        with pytest.raises(TypeError):
            lift_and_resolve(
                {"origin_3d": (0, 0, 0), "direction_3d": (1, 0, 0)},
                [],
            )

    def test_resolved_candidate_is_frozen(self) -> None:
        ray = PointingRayCandidate(
            origin_3d=(0.0, 0.0, 1.20),
            direction_3d=(1.0, 0.0, 0.0),
            confidence=0.90,
            fallback_used="sew",
        )
        cand = lift_and_resolve(
            ray,
            [
                _region_exhibit(
                    "x", x_min=1.0, y_min=-0.5, x_max=2.0, y_max=0.5
                )
            ],
        )
        assert cand is not None
        with pytest.raises(Exception):
            cand.exhibit_id = "tampered"  # type: ignore[misc]

    def test_non_unit_direction_ray_is_rejected(self) -> None:
        # A direction vector that is not unit length is a contract
        # violation by the upstream geometry core. The fusion
        # guards against accidental misuse by refusing it.
        bad_ray = PointingRayCandidate(
            origin_3d=(0.0, 0.0, 1.20),
            direction_3d=(2.0, 0.0, 0.0),  # norm = 2.0, not unit
            confidence=0.90,
            fallback_used="sew",
        )
        # The is_accepted property does NOT enforce unit length
        # (that is the geometry core's contract); the fusion adds
        # its own belt-and-braces check and refuses the ray.
        exhibits = [
            _region_exhibit(
                "x", x_min=1.0, y_min=-0.5, x_max=2.0, y_max=0.5
            )
        ]
        assert lift_and_resolve(bad_ray, exhibits) is None
