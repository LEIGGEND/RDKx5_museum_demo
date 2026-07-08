import pytest

from museum_pointing_selector.depth_enrichment import (
    CameraIntrinsics,
    deproject_pixel_to_camera_point,
    raw_keypoints_with_depth_details,
    raw_keypoints_with_depth,
    sample_depth_observation,
    sample_depth_meters,
)


def test_sample_depth_exact_pixel() -> None:
    depth = [
        [0.0, 0.0, 0.0],
        [0.0, 1.25, 0.0],
        [0.0, 0.0, 0.0],
    ]

    assert sample_depth_meters(depth, 1.0, 1.0) == pytest.approx(1.25, abs=1e-9)


def test_sample_depth_falls_back_to_neighbor() -> None:
    depth = [
        [0.0, 0.0, 0.0],
        [0.0, 0.0, 1.4],
        [0.0, 0.0, 0.0],
    ]

    assert sample_depth_meters(depth, 1.0, 1.0, search_radius=1) == pytest.approx(1.4, abs=1e-9)


def test_sample_depth_observation_uses_patch_median_and_quality() -> None:
    depth = [
        [0.0, 0.0, 0.0],
        [1.2, 1.4, 1.6],
        [0.0, 0.0, 0.0],
    ]

    observation = sample_depth_observation(depth, 1.0, 1.0, search_radius=1)

    assert observation is not None
    assert observation.depth_m == pytest.approx(1.4, abs=1e-9)
    assert observation.valid_samples == 3
    assert observation.total_samples == 9
    assert 0.0 <= observation.confidence <= 1.0


def test_sample_depth_rejects_out_of_range_values() -> None:
    depth = [[99.0]]

    assert sample_depth_meters(depth, 0.0, 0.0, max_depth_m=8.0) is None


def test_deproject_pixel_to_camera_point() -> None:
    intrinsics = CameraIntrinsics(fx=400.0, fy=400.0, cx=320.0, cy=240.0)

    point = deproject_pixel_to_camera_point(360.0, 260.0, 2.0, intrinsics)

    assert point == pytest.approx((0.2, 0.1, 2.0), abs=1e-9)


def test_raw_keypoints_with_depth_from_sequence_dicts() -> None:
    intrinsics = CameraIntrinsics(fx=400.0, fy=400.0, cx=320.0, cy=240.0)
    depth = [
        [0.0] * 5,
        [0.0, 0.0, 1.5, 0.0, 0.0],
        [0.0] * 5,
    ]

    enriched = raw_keypoints_with_depth(
        [
            {'type': 'left_wrist', 'point': (2.0, 1.0, 0.0)},
        ],
        depth,
        intrinsics,
    )

    assert enriched['left_wrist'] == pytest.approx((-1.1925, -0.89625, 1.5), abs=1e-9)


def test_raw_keypoints_with_depth_from_duck_typed_targets() -> None:
    intrinsics = CameraIntrinsics(fx=100.0, fy=100.0, cx=1.0, cy=1.0)
    depth = [
        [0.0, 0.0, 0.0],
        [0.0, 2.0, 0.0],
        [0.0, 0.0, 0.0],
    ]

    class FakePoint:
        def __init__(self, type_, point):
            self.type = type_
            self.point = point

    class FakeRoi:
        def __init__(self, points):
            self.points = points

    class FakeTargets:
        def __init__(self, targets):
            self.targets = targets

    enriched = raw_keypoints_with_depth(
        FakeTargets([FakeRoi([FakePoint('left_hand', (1.0, 1.0, 0.0))])]),
        depth,
        intrinsics,
    )

    assert enriched['left_hand'] == pytest.approx((0.0, 0.0, 2.0), abs=1e-9)


def test_raw_keypoints_with_depth_skips_points_without_depth() -> None:
    intrinsics = CameraIntrinsics(fx=100.0, fy=100.0, cx=0.0, cy=0.0)
    depth = [[0.0]]

    enriched = raw_keypoints_with_depth(
        {'left_hand': (0.0, 0.0, 0.0)},
        depth,
        intrinsics,
    )

    assert enriched == {}


def test_raw_keypoints_with_depth_details_exposes_quality() -> None:
    intrinsics = CameraIntrinsics(fx=100.0, fy=100.0, cx=1.0, cy=1.0)
    depth = [
        [0.0, 0.0, 0.0],
        [1.9, 2.0, 2.1],
        [0.0, 0.0, 0.0],
    ]

    enriched = raw_keypoints_with_depth_details(
        {'left_hand': (1.0, 1.0, 0.0)},
        depth,
        intrinsics,
    )

    assert 'left_hand' in enriched
    measurement = enriched['left_hand']
    assert measurement.point_3d == pytest.approx((0.0, 0.0, 2.0), abs=1e-9)
    assert measurement.valid_samples == 3
    assert measurement.spread_m == pytest.approx(0.2, abs=1e-9)
