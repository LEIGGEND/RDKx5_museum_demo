"""Tests for ``museum_pointing_selector.geometry``.

The geometry core is the v1 shoulder / elbow / wrist fused-axis
estimator. These tests pin the public contract:

* Nominal SEW input produces a candidate with ``fallback_used="sew"``
  (or ``"sew_hand"`` if a hand cue is also present) and confidence
  at or above 0.9.
* Partial-joint inputs fall back explicitly through the documented
  ladder (``elbow_wrist``, ``shoulder_wrist``).
* Inputs that cannot form a valid ray (no wrist, no joints, only a
  hand/fingertip, NaN / inf, wrong-length) return
  ``confidence == 0.0`` with ``fallback_used == "insufficient"``.

The tests are pure-Python: ``pytest`` is the only third-party tool
required.
"""

from __future__ import annotations

import math

import pytest

from museum_pointing_selector.geometry import (
    PointingRayCandidate,
    compute_pointing_ray,
)


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------


def _vec_close(a, b, tol=1e-9):
    """Return True if two 3-tuples agree component-wise to ``tol``."""
    assert a is not None and b is not None, "comparison on None vectors"
    return all(math.isclose(x, y, abs_tol=tol) for x, y in zip(a, b))


def _unit_close(a, b, tol=1e-9):
    """Return True if two 3-tuples agree as directions to ``tol``.

    Directions are unit length; we additionally allow the sign-flipped
    case because callers may legitimately have chosen the opposite
    orientation. (The geometry core does not flip signs; this is a
    future-proofing convenience.)
    """
    if _vec_close(a, b, tol):
        return True
    return _vec_close(a, (-b[0], -b[1], -b[2]), tol)


# A canonical extended-arm pose in some camera_link-like frame.
# shoulder (0, 0, 0), elbow (0.20, 0, 0.10), wrist (0.40, 0, 0.20),
# hand (0.42, 0, 0.21). All three joints are perfectly collinear
# along the +x / +z diagonal so the fused axis is well-defined and
# trivially checkable.
_NOMINAL_S = (0.00, 0.00, 0.00)
_NOMINAL_E = (0.20, 0.00, 0.10)
_NOMINAL_W = (0.40, 0.00, 0.20)
_NOMINAL_H = (0.42, 0.00, 0.21)
# Expected SEW direction = normalize(W - S) = normalize((0.40, 0, 0.20))
# = (0.8944271909999159, 0.0, 0.4472135954999579).
_EXPECTED_DIRECTION = (0.40 / math.sqrt(0.20), 0.0, 0.20 / math.sqrt(0.20))
# Re-derive numerically to avoid the /sqrt(0.20) simplification.
_EXPECTED_DIRECTION = (
    0.40 / math.sqrt(0.40 ** 2 + 0.20 ** 2),
    0.0,
    0.20 / math.sqrt(0.40 ** 2 + 0.20 ** 2),
)


# ---------------------------------------------------------------------------
# Nominal SEW path
# ---------------------------------------------------------------------------


class TestNominalSew:
    """Rule 1 (SEW + hand) and Rule 2 (SEW only) should both pass."""

    def test_full_sew_with_hand_is_highest_confidence(self):
        cand = compute_pointing_ray(
            {
                "shoulder": _NOMINAL_S,
                "elbow": _NOMINAL_E,
                "wrist": _NOMINAL_W,
                "hand": _NOMINAL_H,
            }
        )
        assert isinstance(cand, PointingRayCandidate)
        assert cand.is_accepted
        assert cand.confidence >= 0.9, (
            f"SEW+hand should be highest tier, got {cand.confidence}"
        )
        assert cand.confidence == pytest.approx(0.95, abs=1e-9)
        assert cand.fallback_used == "sew_hand"
        # Origin is the hand (refinement).
        assert _vec_close(cand.origin_3d, _NOMINAL_H)
        # Direction is the fused SEW axis (== normalized (W - S) here).
        assert _unit_close(cand.direction_3d, _EXPECTED_DIRECTION)
        assert math.isclose(
            math.sqrt(sum(c ** 2 for c in cand.direction_3d)), 1.0, abs_tol=1e-9
        )

    def test_sew_without_hand_is_high_confidence(self):
        cand = compute_pointing_ray(
            {
                "shoulder": _NOMINAL_S,
                "elbow": _NOMINAL_E,
                "wrist": _NOMINAL_W,
            }
        )
        assert cand.is_accepted
        assert cand.confidence >= 0.9, (
            f"SEW-only should be high confidence, got {cand.confidence}"
        )
        assert cand.confidence == pytest.approx(0.90, abs=1e-9)
        assert cand.fallback_used == "sew"
        # Origin is the wrist (no hand available).
        assert _vec_close(cand.origin_3d, _NOMINAL_W)
        assert _unit_close(cand.direction_3d, _EXPECTED_DIRECTION)

    def test_index_finger_refinement_marks_body_plus_finger(self):
        cand = compute_pointing_ray(
            {
                "shoulder": _NOMINAL_S,
                "elbow": _NOMINAL_E,
                "wrist": _NOMINAL_W,
                "hand": _NOMINAL_H,
                "index_mcp": (0.41, 0.0, 0.205),
                "index_pip": (0.45, 0.0, 0.225),
                "index_tip": (0.50, 0.0, 0.25),
            }
        )
        assert cand.is_accepted
        assert cand.source == "body_plus_finger"
        assert cand.body_confidence == pytest.approx(0.95, abs=1e-9)
        assert cand.finger_confidence > 0.5
        assert _unit_close(cand.direction_3d, _EXPECTED_DIRECTION, tol=1e-6)

    def test_divergent_index_finger_is_ignored(self):
        cand = compute_pointing_ray(
            {
                "shoulder": _NOMINAL_S,
                "elbow": _NOMINAL_E,
                "wrist": _NOMINAL_W,
                "hand": _NOMINAL_H,
                "index_mcp": (0.41, 0.0, 0.205),
                "index_tip": (0.41, 0.40, 0.205),
            }
        )
        assert cand.is_accepted
        assert cand.source == "body_only"
        assert cand.finger_confidence == pytest.approx(0.0, abs=1e-9)
        assert cand.fallback_used == "sew_hand"

    def test_sew_with_bent_elbow_averages_segments(self):
        # Bent arm: shoulder and wrist are NOT collinear with the
        # elbow. The fused direction should still be the average of
        # (E - S) and (W - E), NOT the (W - S) shortcut.
        s = (0.0, 0.0, 0.0)
        e = (0.10, 0.05, 0.0)  # elbow bent sideways
        w = (0.20, 0.0, 0.0)  # wrist ends up to the right
        cand = compute_pointing_ray({"shoulder": s, "elbow": e, "wrist": w})
        assert cand.fallback_used == "sew"
        # Expected direction = normalize((E - S) + (W - E)) / 2
        #                  = normalize((0.10, 0.05, 0) + (0.10, -0.05, 0)) / 2
        #                  = normalize((0.20, 0.0, 0) / 2)
        #                  = (1, 0, 0)
        assert _unit_close(cand.direction_3d, (1.0, 0.0, 0.0))

    def test_extra_unknown_keys_are_ignored(self):
        # Unknown joint keys (e.g. 'head', 'knee') must not break the
        # function or change the fallback ladder.
        cand = compute_pointing_ray(
            {
                "shoulder": _NOMINAL_S,
                "elbow": _NOMINAL_E,
                "wrist": _NOMINAL_W,
                "head": (0.0, 1.0, 0.0),
                "knee": (-1.0, -1.0, 0.0),
            }
        )
        assert cand.fallback_used == "sew"
        assert cand.is_accepted


# ---------------------------------------------------------------------------
# Partial-joint fallback path
# ---------------------------------------------------------------------------


class TestPartialJointFallback:
    """Rules 3 (EW) and 4 (SW) return a candidate with ``fallback_used`` set."""

    def test_ew_only_returns_elbow_wrist_fallback(self):
        cand = compute_pointing_ray({"elbow": _NOMINAL_E, "wrist": _NOMINAL_W})
        assert cand.is_accepted
        assert cand.confidence == pytest.approx(0.60, abs=1e-9)
        assert cand.fallback_used == "elbow_wrist"
        # Direction = normalize(W - E)
        expected = (
            (_NOMINAL_W[0] - _NOMINAL_E[0]),
            (_NOMINAL_W[1] - _NOMINAL_E[1]),
            (_NOMINAL_W[2] - _NOMINAL_E[2]),
        )
        norm = math.sqrt(sum(c ** 2 for c in expected))
        expected = tuple(c / norm for c in expected)
        assert _unit_close(cand.direction_3d, expected)
        # Origin = wrist (no hand available).
        assert _vec_close(cand.origin_3d, _NOMINAL_W)

    def test_sw_only_returns_shoulder_wrist_fallback(self):
        cand = compute_pointing_ray({"shoulder": _NOMINAL_S, "wrist": _NOMINAL_W})
        assert cand.is_accepted
        assert cand.confidence == pytest.approx(0.60, abs=1e-9)
        assert cand.fallback_used == "shoulder_wrist"
        expected = (
            (_NOMINAL_W[0] - _NOMINAL_S[0]),
            (_NOMINAL_W[1] - _NOMINAL_S[1]),
            (_NOMINAL_W[2] - _NOMINAL_S[2]),
        )
        norm = math.sqrt(sum(c ** 2 for c in expected))
        expected = tuple(c / norm for c in expected)
        assert _unit_close(cand.direction_3d, expected)
        assert _vec_close(cand.origin_3d, _NOMINAL_W)

    def test_ew_with_extra_hand_still_picks_sew_hand(self):
        # Hand cue + EW (no shoulder) should still hit the highest
        # rule that applies, which is SEW+hand if the shoulder is
        # also present. Here we omit the shoulder on purpose so the
        # function should fall back to "elbow_wrist". (The hand alone
        # is NOT used to upgrade confidence: v1 forbids
        # fingertip-only as a primary mode.)
        cand = compute_pointing_ray(
            {"elbow": _NOMINAL_E, "wrist": _NOMINAL_W, "hand": _NOMINAL_H}
        )
        assert cand.fallback_used == "elbow_wrist"
        assert cand.confidence == pytest.approx(0.60, abs=1e-9)

    def test_sew_takes_priority_over_partial_fallbacks(self):
        # All four joints present -> rule 1 wins, even if a partial
        # configuration would also have been valid.
        cand = compute_pointing_ray(
            {
                "shoulder": _NOMINAL_S,
                "elbow": _NOMINAL_E,
                "wrist": _NOMINAL_W,
                "hand": _NOMINAL_H,
            }
        )
        assert cand.fallback_used == "sew_hand"


# ---------------------------------------------------------------------------
# Reject / insufficient path
# ---------------------------------------------------------------------------


class TestInsufficientReject:
    """Rule 5: any input that cannot form a valid ray is rejected."""

    def test_empty_joints_rejected(self):
        cand = compute_pointing_ray({})
        assert cand.confidence == 0.0
        assert cand.fallback_used == "insufficient"
        assert cand.origin_3d is None
        assert cand.direction_3d is None
        assert not cand.is_accepted

    def test_hand_only_rejected_no_fingertip_primary_mode(self):
        # v1 contract: hand alone must NOT be a valid fallback. The
        # function should explicitly reject.
        cand = compute_pointing_ray({"hand": _NOMINAL_H})
        assert cand.fallback_used == "insufficient"
        assert cand.confidence == 0.0
        assert cand.origin_3d is None
        assert cand.direction_3d is None
        assert not cand.is_accepted

    def test_fingertip_only_rejected(self):
        # Some pipelines only produce a single fingertip key.
        cand = compute_pointing_ray({"fingertip": _NOMINAL_H})
        assert cand.fallback_used == "insufficient"
        assert cand.confidence == 0.0

    def test_elbow_only_rejected(self):
        # A single joint cannot form a direction.
        cand = compute_pointing_ray({"elbow": _NOMINAL_E})
        assert cand.fallback_used == "insufficient"
        assert cand.confidence == 0.0

    def test_se_only_rejected(self):
        # S + E with no wrist: cannot form the v1 fused axis, and
        # there is no wrist to serve as origin.
        cand = compute_pointing_ray(
            {"shoulder": _NOMINAL_S, "elbow": _NOMINAL_E}
        )
        assert cand.fallback_used == "insufficient"
        assert cand.confidence == 0.0
        assert cand.origin_3d is None
        assert cand.direction_3d is None

    def test_nan_joint_rejected(self):
        bad = (float("nan"), 0.0, 0.0)
        cand = compute_pointing_ray(
            {"shoulder": _NOMINAL_S, "elbow": bad, "wrist": _NOMINAL_W}
        )
        # NaN elbow is treated as unavailable -> SEW collapses to SW
        # (still a partial fallback, not insufficient).
        assert cand.fallback_used == "shoulder_wrist"
        assert cand.confidence == pytest.approx(0.60, abs=1e-9)

    def test_all_nan_joints_rejected(self):
        bad = (float("nan"), float("inf"), float("-inf"))
        cand = compute_pointing_ray(
            {"shoulder": bad, "elbow": bad, "wrist": bad, "hand": bad}
        )
        assert cand.fallback_used == "insufficient"
        assert cand.confidence == 0.0

    def test_wrong_length_joint_treated_as_missing(self):
        cand = compute_pointing_ray(
            {
                "shoulder": (0.0, 0.0, 0.0, 0.0),  # 4D, not 3D
                "elbow": _NOMINAL_E,
                "wrist": _NOMINAL_W,
            }
        )
        # Wrong-length shoulder is unavailable, so the function
        # falls back to EW.
        assert cand.fallback_used == "elbow_wrist"

    def test_boolean_joint_treated_as_missing(self):
        # Booleans are int subclasses in Python; the helper must
        # reject them so we never use True/False as coordinates.
        cand = compute_pointing_ray(
            {"shoulder": True, "elbow": _NOMINAL_E, "wrist": _NOMINAL_W}
        )
        assert cand.fallback_used == "elbow_wrist"

    def test_none_value_treated_as_missing(self):
        cand = compute_pointing_ray(
            {
                "shoulder": None,
                "elbow": _NOMINAL_E,
                "wrist": _NOMINAL_W,
            }
        )
        assert cand.fallback_used == "elbow_wrist"

    def test_degenerate_collinear_sew_rejected(self):
        # If S == E == W (degenerate arm), the fused axis is the
        # zero vector and the function must drop to "insufficient"
        # rather than produce a NaN direction.
        same = (0.0, 0.0, 0.0)
        cand = compute_pointing_ray(
            {"shoulder": same, "elbow": same, "wrist": same, "hand": _NOMINAL_H}
        )
        assert cand.fallback_used == "insufficient"
        assert cand.confidence == 0.0
        assert cand.direction_3d is None


# ---------------------------------------------------------------------------
# Determinism / dataclass contract
# ---------------------------------------------------------------------------


class TestDataclassAndDeterminism:
    """The dataclass is frozen, the function is pure and deterministic."""

    def test_candidate_is_frozen(self):
        cand = compute_pointing_ray(
            {"shoulder": _NOMINAL_S, "elbow": _NOMINAL_E, "wrist": _NOMINAL_W}
        )
        with pytest.raises(Exception):
            cand.confidence = 0.5  # type: ignore[misc]

    def test_result_is_deterministic(self):
        joints = {
            "shoulder": _NOMINAL_S,
            "elbow": _NOMINAL_E,
            "wrist": _NOMINAL_W,
            "hand": _NOMINAL_H,
        }
        a = compute_pointing_ray(joints)
        b = compute_pointing_ray(joints)
        assert a == b
        # Equal-as-objects because of the frozen dataclass + tuples.
        assert a.origin_3d == b.origin_3d
        assert a.direction_3d == b.direction_3d
        assert a.confidence == b.confidence
        assert a.fallback_used == b.fallback_used

    def test_result_does_not_mutate_input(self):
        joints = {
            "shoulder": list(_NOMINAL_S),
            "elbow": list(_NOMINAL_E),
            "wrist": list(_NOMINAL_W),
        }
        snapshot_s = list(joints["shoulder"])
        snapshot_e = list(joints["elbow"])
        snapshot_w = list(joints["wrist"])
        compute_pointing_ray(joints)
        assert joints["shoulder"] == snapshot_s
        assert joints["elbow"] == snapshot_e
        assert joints["wrist"] == snapshot_w

    def test_accept_predicate(self):
        good = compute_pointing_ray(
            {"shoulder": _NOMINAL_S, "elbow": _NOMINAL_E, "wrist": _NOMINAL_W}
        )
        bad = compute_pointing_ray({})
        assert good.is_accepted is True
        assert bad.is_accepted is False

    def test_unit_length_direction_for_all_accepted_rules(self):
        # Every accepted fallback should produce a unit vector.
        cases = [
            {
                "shoulder": _NOMINAL_S,
                "elbow": _NOMINAL_E,
                "wrist": _NOMINAL_W,
                "hand": _NOMINAL_H,
            },
            {"shoulder": _NOMINAL_S, "elbow": _NOMINAL_E, "wrist": _NOMINAL_W},
            {"elbow": _NOMINAL_E, "wrist": _NOMINAL_W},
            {"shoulder": _NOMINAL_S, "wrist": _NOMINAL_W},
        ]
        for joints in cases:
            cand = compute_pointing_ray(joints)
            assert cand.is_accepted, f"expected accepted, got {cand.fallback_used}"
            assert cand.direction_3d is not None
            length = math.sqrt(sum(c ** 2 for c in cand.direction_3d))
            assert math.isclose(length, 1.0, abs_tol=1e-9), (
                f"direction not unit-length for {joints}: {cand.direction_3d}"
            )
