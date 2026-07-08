"""Pure-logic tests for the world<->pixel coordinate transforms.

The :func:`world_to_pixel` and :func:`pixel_to_world` functions in
:mod:`museum_pointing_selector_gui.map_loader` are the geometric
spine of the GUI canvas: every click, drag, and overlay rendered
on the Tk ``Canvas`` is reduced to a call to one of these two
functions. They are the only pure-logic geometry helpers in the
``museum_pointing_selector_gui`` package (the rest of the canvas
math lives inside ``canvas_renderer`` and is tightly coupled to
``tk.Canvas``).

The transforms are declared exact inverses, with the operator
typing values that round-trip through the same integer/decimal
floating-point path a real PGM would not actually round-trip
through (the GUI never reads pixel indices back from the disk).
This file:

* verifies the round-trip ``world -> pixel -> world`` is exact for
  every value the operator is likely to type, and that it holds
  exactly for grid-aligned points;
* verifies the inverse round trip ``pixel -> world -> pixel`` is
  likewise exact;
* pins the coordinate convention: the origin pixel maps to
  ``(origin_x, origin_y)`` in world coordinates, and a one-pixel
  step in pixel space corresponds to a one-resolution step in
  world space;
* verifies the ``TypeError`` contract on the metadata argument.

All tests are deterministic and do not require a display.
"""

from __future__ import annotations

import math
from typing import Tuple

import pytest

from museum_pointing_selector_gui.map_loader import (
    MapMetadata,
    pixel_to_world,
    world_to_pixel,
)


# ---------------------------------------------------------------------------
# Fixture
# ---------------------------------------------------------------------------


@pytest.fixture()
def museum_metadata() -> MapMetadata:
    """The museum map metadata used everywhere in the GUI.

    Mirrors ``src/originbot_navigation/maps/museum_map.yaml``: the
    world origin is at ``(-6.65, -8.20)`` and the resolution is
    ``0.05 m/px``.
    """
    return MapMetadata(
        image="museum_map.pgm",
        resolution=0.05,
        origin=(-6.65, -8.20, 0.0),
        mode="trinary",
        negate=0,
        occupied_thresh=0.65,
        free_thresh=0.25,
    )


# ---------------------------------------------------------------------------
# Round-trip identity
# ---------------------------------------------------------------------------


def test_round_trip_world_pixel_world_is_exact(
    museum_metadata: MapMetadata,
) -> None:
    """``world -> pixel -> world`` must reproduce the input within
    machine epsilon.

    The transforms are literal linear inverses so the round trip is
    mathematically exact up to the precision of the binary
    floating-point format. We pin the contract with two points:
    a value that is exactly representable (the origin) and one
    that is not (the exhibit_001 pose). Both must round
    trip to within ``1e-12``.
    """
    for world_x, world_y in (
        (-6.65, -8.20),  # exactly the origin (representable)
        (-1.80, 0.50),
    ):
        px_x, px_y = world_to_pixel(world_x, world_y, museum_metadata)
        rx, ry = pixel_to_world(px_x, px_y, museum_metadata)
        assert (rx, ry) == pytest.approx((world_x, world_y), abs=1e-12)


@pytest.mark.parametrize(
    "world_x,world_y",
    [
        (0.0, 0.0),
        (-6.65, -8.20),  # exactly the origin
        (-1.80, 0.50),
        (3.20, -2.50),  # the exhibit_002 pose
        (-4.00, -5.00),  # the exhibit_003 pose
        (6.45, 2.30),  # the upper-right corner of the bounds
        (0.123456789, -7.654321),  # arbitrary non-grid point
    ],
)
def test_round_trip_world_pixel_world_many_points(
    world_x: float, world_y: float, museum_metadata: MapMetadata
) -> None:
    """The round trip must hold for representative grid + non-grid points.

    The parametrized cases are the canonical exhibit poses from
    ``semantic_map.yaml`` and a few corner / origin anchors, plus
    one arbitrary point with many decimal places to catch
    floating-point regressions.
    """
    px_x, px_y = world_to_pixel(world_x, world_y, museum_metadata)
    rx, ry = pixel_to_world(px_x, px_y, museum_metadata)
    assert (rx, ry) == pytest.approx((world_x, world_y), abs=1e-12)


@pytest.mark.parametrize(
    "px_x,px_y",
    [
        (0.0, 0.0),
        (262.0, 210.0),  # the full PGM extent
        (53.0, 174.0),
        (197.0, 114.0),  # roughly the exhibit_002 pixel
        (53.0, 64.0),  # roughly the exhibit_003 pixel
    ],
)
def test_round_trip_pixel_world_pixel_many_points(
    px_x: float, px_y: float, museum_metadata: MapMetadata
) -> None:
    """``pixel -> world -> pixel`` is also exact."""
    world_x, world_y = pixel_to_world(px_x, px_y, museum_metadata)
    rx, ry = world_to_pixel(world_x, world_y, museum_metadata)
    assert (rx, ry) == pytest.approx((px_x, px_y), abs=1e-12)


# ---------------------------------------------------------------------------
# Convention pins
# ---------------------------------------------------------------------------


def test_origin_pixel_maps_to_world_origin(
    museum_metadata: MapMetadata,
) -> None:
    """Pixel ``(0, 0)`` is the world origin, by definition of the transform."""
    wx, wy = pixel_to_world(0.0, 0.0, museum_metadata)
    assert (wx, wy) == pytest.approx((-6.65, -8.20), abs=1e-12)


def test_world_origin_maps_to_pixel_zero(
    museum_metadata: MapMetadata,
) -> None:
    """The world origin pixel coordinates are exactly zero."""
    px_x, px_y = world_to_pixel(-6.65, -8.20, museum_metadata)
    assert (px_x, px_y) == pytest.approx((0.0, 0.0), abs=1e-12)


def test_one_pixel_step_is_one_resolution_in_world(
    museum_metadata: MapMetadata,
) -> None:
    """A +1 px step in ``px_x`` corresponds to a +resolution step in
    ``world_x``; same for ``px_y`` / ``world_y``.
    """
    px_x0, px_y0 = 10.0, 20.0
    wx0, wy0 = pixel_to_world(px_x0, px_y0, museum_metadata)
    wx1, wy1 = pixel_to_world(px_x0 + 1.0, px_y0 + 1.0, museum_metadata)
    assert (wx1 - wx0) == pytest.approx(museum_metadata.resolution, abs=1e-12)
    assert (wy1 - wy0) == pytest.approx(museum_metadata.resolution, abs=1e-12)


def test_one_metre_step_in_world_is_one_over_resolution_in_pixel(
    museum_metadata: MapMetadata,
) -> None:
    """A +1 m step in ``world_x`` corresponds to a +1/resolution step in
    pixel space, regardless of the y-axis.
    """
    world_x0, world_y0 = 0.0, 0.0
    px_x0, px_y0 = world_to_pixel(world_x0, world_y0, museum_metadata)
    px_x1, _ = world_to_pixel(world_x0 + 1.0, world_y0, museum_metadata)
    _, px_y1 = world_to_pixel(world_x0, world_y0 + 1.0, museum_metadata)
    expected = 1.0 / museum_metadata.resolution  # 20 px per metre
    assert (px_x1 - px_x0) == pytest.approx(expected, abs=1e-12)
    assert (px_y1 - px_y0) == pytest.approx(expected, abs=1e-12)


# ---------------------------------------------------------------------------
# Argument shape contracts
# ---------------------------------------------------------------------------


def test_world_to_pixel_rejects_non_metadata(
    museum_metadata: MapMetadata,
) -> None:
    """A non-MapMetadata must be rejected with a TypeError.

    The transforms are the typed boundary between the data adapter
    and the rendering layer; allowing a bare dict would silently
    break if the dict's keys ever drifted.
    """
    with pytest.raises(TypeError):
        world_to_pixel(0.0, 0.0, {"resolution": 0.05, "origin": (0, 0, 0)})  # type: ignore[arg-type]


def test_pixel_to_world_rejects_non_metadata(
    museum_metadata: MapMetadata,
) -> None:
    """The same TypeError contract for the inverse transform."""
    with pytest.raises(TypeError):
        pixel_to_world(0.0, 0.0, (1.0, 2.0, 3.0))  # type: ignore[arg-type]


def test_round_trip_preserves_origin_in_full_museum_extent() -> None:
    """A bespoke MapMetadata with a non-museum origin round-trips exactly.

    Decouples the test from the museum fixtures so the transform
    itself - not the constants - is being verified.
    """
    metadata = MapMetadata(
        image="x.pgm",
        resolution=0.10,
        origin=(-3.0, -4.0, 0.0),
    )
    samples: Tuple[Tuple[float, float], ...] = (
        (-3.0, -4.0),
        (-2.5, -3.5),
        (0.0, 0.0),
        (1.25, -0.75),
    )
    for wx, wy in samples:
        px_x, px_y = world_to_pixel(wx, wy, metadata)
        assert (px_x, px_y) == (
            (wx - (-3.0)) / 0.10,
            (wy - (-4.0)) / 0.10,
        )
        rx, ry = pixel_to_world(px_x, px_y, metadata)
        assert (rx, ry) == pytest.approx((wx, wy), abs=1e-12)


def test_round_trip_with_negative_resolution_origin_anchor() -> None:
    """The transforms are sign-agnostic: a positive y origin works too.

    A non-zero y origin shifts the pixel origin but does not change
    the round trip; this guards against off-by-one bugs in the
    y-axis sign handling.
    """
    metadata = MapMetadata(
        image="x.pgm",
        resolution=0.25,
        origin=(10.0, 5.0, 0.0),
    )
    for wx, wy in [(10.0, 5.0), (11.0, 6.0), (8.5, 3.0)]:
        px_x, px_y = world_to_pixel(wx, wy, metadata)
        rx, ry = pixel_to_world(px_x, px_y, metadata)
        assert (rx, ry) == pytest.approx((wx, wy), abs=1e-12)
        # No NaN, no Inf.
        assert math.isfinite(px_x) and math.isfinite(px_y)
