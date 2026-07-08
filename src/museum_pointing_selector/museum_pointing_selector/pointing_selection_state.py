from __future__ import annotations

import json
import math
import time
from dataclasses import dataclass, field
from enum import Enum
from typing import Any, Dict, List, Mapping, Optional, Sequence

from .pointing_debug_state import DEFAULT_FRAME_ID


class PointingSelectionStateKind(str, Enum):
    CANDIDATE = 'CANDIDATE'
    CONFIRMED = 'CONFIRMED'
    AMBIGUOUS = 'AMBIGUOUS'
    NO_RESULT = 'NO_RESULT'
    TF_FAILURE = 'TF_FAILURE'


def _is_finite_number(value: Any) -> bool:
    if isinstance(value, bool):
        return False
    if not isinstance(value, (int, float)):
        return False
    return math.isfinite(float(value))


def _clamp_unit(value: float) -> float:
    if not _is_finite_number(value):
        raise ValueError(f'value must be a finite number, got {value!r}')
    if value <= 0.0:
        return 0.0
    if value >= 1.0:
        return 1.0
    return float(value)


def _coerce_xyz(values: Optional[Sequence[float]]) -> Optional[List[float]]:
    if values is None:
        return None
    if not isinstance(values, (list, tuple)) or len(values) != 3:
        raise ValueError('3-vector must be a 3-element sequence')
    result: List[float] = []
    for component in values:
        if not _is_finite_number(component):
            raise ValueError(f'3-vector component must be finite, got {component!r}')
        result.append(float(component))
    return result


@dataclass
class SelectionCandidate:
    exhibit_id: str
    score: float
    ray_distance: float
    lateral_distance: float
    alignment: float
    hit_type: str

    def _validate(self) -> None:
        if not isinstance(self.exhibit_id, str) or not self.exhibit_id:
            raise ValueError('SelectionCandidate.exhibit_id must be a non-empty string')
        self.score = _clamp_unit(self.score)
        if not _is_finite_number(self.ray_distance) or float(self.ray_distance) < 0.0:
            raise ValueError('SelectionCandidate.ray_distance must be a non-negative finite number')
        if not _is_finite_number(self.lateral_distance) or float(self.lateral_distance) < 0.0:
            raise ValueError('SelectionCandidate.lateral_distance must be a non-negative finite number')
        self.alignment = _clamp_unit(self.alignment)
        if not isinstance(self.hit_type, str) or not self.hit_type:
            raise ValueError('SelectionCandidate.hit_type must be a non-empty string')
        self.ray_distance = float(self.ray_distance)
        self.lateral_distance = float(self.lateral_distance)

    def to_dict(self) -> Dict[str, Any]:
        return {
            'exhibit_id': self.exhibit_id,
            'score': float(self.score),
            'ray_distance': float(self.ray_distance),
            'lateral_distance': float(self.lateral_distance),
            'alignment': float(self.alignment),
            'hit_type': self.hit_type,
        }

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> 'SelectionCandidate':
        candidate = cls(
            exhibit_id=str(data.get('exhibit_id', '')),
            score=float(data.get('score', 0.0)),
            ray_distance=float(data.get('ray_distance', 0.0)),
            lateral_distance=float(data.get('lateral_distance', 0.0)),
            alignment=float(data.get('alignment', 0.0)),
            hit_type=str(data.get('hit_type', '')),
        )
        candidate._validate()
        return candidate


@dataclass
class PointingSelectionState:
    state: str
    reason: str
    selected_exhibit_id: Optional[str] = None
    confidence: float = 0.0
    margin: Optional[float] = None
    source: str = 'unknown'
    fallback_used: str = 'insufficient'
    body_confidence: float = 0.0
    finger_confidence: float = 0.0
    depth_confidence: float = 0.0
    frame_id: str = DEFAULT_FRAME_ID
    header_stamp: float = field(default_factory=time.time)
    ray_origin_3d: Optional[List[float]] = None
    ray_direction_3d: Optional[List[float]] = None
    candidates: List[SelectionCandidate] = field(default_factory=list)

    def _validate(self) -> None:
        if self.state not in PointingSelectionStateKind.__members__:
            raise ValueError(f'unknown selection state: {self.state!r}')
        if not isinstance(self.reason, str) or not self.reason:
            raise ValueError('reason must be a non-empty string')
        if not isinstance(self.frame_id, str) or not self.frame_id:
            raise ValueError('frame_id must be a non-empty string')
        if not _is_finite_number(self.header_stamp):
            raise ValueError('header_stamp must be finite')
        self.confidence = _clamp_unit(self.confidence)
        self.body_confidence = _clamp_unit(self.body_confidence)
        self.finger_confidence = _clamp_unit(self.finger_confidence)
        self.depth_confidence = _clamp_unit(self.depth_confidence)
        if self.margin is not None:
            if not _is_finite_number(self.margin):
                raise ValueError('margin must be finite when present')
            self.margin = _clamp_unit(float(self.margin))
        if self.selected_exhibit_id is not None:
            if not isinstance(self.selected_exhibit_id, str) or not self.selected_exhibit_id:
                raise ValueError('selected_exhibit_id must be a non-empty string when present')
        self.ray_origin_3d = _coerce_xyz(self.ray_origin_3d)
        self.ray_direction_3d = _coerce_xyz(self.ray_direction_3d)
        validated_candidates: List[SelectionCandidate] = []
        for candidate in self.candidates:
            if isinstance(candidate, SelectionCandidate):
                candidate._validate()
                validated_candidates.append(candidate)
                continue
            validated_candidates.append(SelectionCandidate.from_dict(candidate))
        self.candidates = validated_candidates
        if self.state in {
            PointingSelectionStateKind.CANDIDATE.value,
            PointingSelectionStateKind.CONFIRMED.value,
            PointingSelectionStateKind.AMBIGUOUS.value,
        }:
            if self.selected_exhibit_id is None:
                raise ValueError(f'{self.state} requires selected_exhibit_id')
            if self.ray_origin_3d is None or self.ray_direction_3d is None:
                raise ValueError(f'{self.state} requires ray_origin_3d and ray_direction_3d')
        if self.state in {
            PointingSelectionStateKind.NO_RESULT.value,
            PointingSelectionStateKind.TF_FAILURE.value,
        }:
            if self.confidence != 0.0:
                raise ValueError(f'{self.state} must have confidence 0.0')

    def to_dict(self) -> Dict[str, Any]:
        payload: Dict[str, Any] = {
            'state': self.state,
            'reason': self.reason,
            'confidence': float(self.confidence),
            'source': self.source,
            'fallback_used': self.fallback_used,
            'body_confidence': float(self.body_confidence),
            'finger_confidence': float(self.finger_confidence),
            'depth_confidence': float(self.depth_confidence),
            'frame_id': self.frame_id,
            'header_stamp': float(self.header_stamp),
            'candidates': [candidate.to_dict() for candidate in self.candidates],
        }
        if self.selected_exhibit_id is not None:
            payload['selected_exhibit_id'] = self.selected_exhibit_id
        if self.margin is not None:
            payload['margin'] = float(self.margin)
        if self.ray_origin_3d is not None:
            payload['ray_origin_3d'] = list(self.ray_origin_3d)
        if self.ray_direction_3d is not None:
            payload['ray_direction_3d'] = list(self.ray_direction_3d)
        return payload

    def to_json(self) -> str:
        return json.dumps(self.to_dict(), sort_keys=True, separators=(',', ':'))

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> 'PointingSelectionState':
        state = cls(
            state=str(data.get('state', '')),
            reason=str(data.get('reason', '')),
            selected_exhibit_id=(str(data['selected_exhibit_id']) if data.get('selected_exhibit_id') is not None else None),
            confidence=float(data.get('confidence', 0.0)),
            margin=(float(data['margin']) if data.get('margin') is not None else None),
            source=str(data.get('source', 'unknown')),
            fallback_used=str(data.get('fallback_used', 'insufficient')),
            body_confidence=float(data.get('body_confidence', 0.0)),
            finger_confidence=float(data.get('finger_confidence', 0.0)),
            depth_confidence=float(data.get('depth_confidence', 0.0)),
            frame_id=str(data.get('frame_id', DEFAULT_FRAME_ID)),
            header_stamp=float(data.get('header_stamp', 0.0)),
            ray_origin_3d=_coerce_xyz(data.get('ray_origin_3d')),
            ray_direction_3d=_coerce_xyz(data.get('ray_direction_3d')),
            candidates=[SelectionCandidate.from_dict(item) for item in data.get('candidates', [])],
        )
        state._validate()
        return state

    @classmethod
    def from_json(cls, payload: str) -> 'PointingSelectionState':
        return cls.from_dict(json.loads(payload))

    @classmethod
    def candidate(
        cls,
        *,
        selected_exhibit_id: str,
        confidence: float,
        reason: str,
        margin: Optional[float],
        source: str,
        fallback_used: str,
        body_confidence: float,
        finger_confidence: float,
        depth_confidence: float,
        ray_origin_3d: Sequence[float],
        ray_direction_3d: Sequence[float],
        candidates: Sequence[SelectionCandidate],
        frame_id: str = DEFAULT_FRAME_ID,
        header_stamp: Optional[float] = None,
    ) -> 'PointingSelectionState':
        state = cls(
            state=PointingSelectionStateKind.CANDIDATE.value,
            reason=reason,
            selected_exhibit_id=selected_exhibit_id,
            confidence=confidence,
            margin=margin,
            source=source,
            fallback_used=fallback_used,
            body_confidence=body_confidence,
            finger_confidence=finger_confidence,
            depth_confidence=depth_confidence,
            frame_id=frame_id,
            header_stamp=time.time() if header_stamp is None else float(header_stamp),
            ray_origin_3d=_coerce_xyz(ray_origin_3d),
            ray_direction_3d=_coerce_xyz(ray_direction_3d),
            candidates=list(candidates),
        )
        state._validate()
        return state

    @classmethod
    def confirmed(cls, **kwargs) -> 'PointingSelectionState':
        state = cls.candidate(**kwargs)
        state.state = PointingSelectionStateKind.CONFIRMED.value
        state._validate()
        return state

    @classmethod
    def ambiguous(cls, **kwargs) -> 'PointingSelectionState':
        state = cls.candidate(**kwargs)
        state.state = PointingSelectionStateKind.AMBIGUOUS.value
        state._validate()
        return state

    @classmethod
    def no_result(
        cls,
        *,
        reason: str,
        frame_id: str = DEFAULT_FRAME_ID,
        header_stamp: Optional[float] = None,
    ) -> 'PointingSelectionState':
        state = cls(
            state=PointingSelectionStateKind.NO_RESULT.value,
            reason=reason,
            confidence=0.0,
            frame_id=frame_id,
            header_stamp=time.time() if header_stamp is None else float(header_stamp),
        )
        state._validate()
        return state

    @classmethod
    def tf_failure(
        cls,
        *,
        reason: str,
        frame_id: str = DEFAULT_FRAME_ID,
        header_stamp: Optional[float] = None,
    ) -> 'PointingSelectionState':
        state = cls(
            state=PointingSelectionStateKind.TF_FAILURE.value,
            reason=reason,
            confidence=0.0,
            frame_id=frame_id,
            header_stamp=time.time() if header_stamp is None else float(header_stamp),
        )
        state._validate()
        return state


__all__ = [
    'PointingSelectionState',
    'PointingSelectionStateKind',
    'SelectionCandidate',
]
