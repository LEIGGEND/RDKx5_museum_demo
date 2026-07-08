from __future__ import annotations

from dataclasses import asdict, dataclass, field
from enum import Enum
from typing import Dict, Optional, Sequence, Tuple


class NavigationMode(str, Enum):
    NONE = 'NONE'
    GUIDANCE = 'GUIDANCE'
    CRUISE = 'CRUISE'


class NavigationPhase(str, Enum):
    IDLE = 'IDLE'
    PLANNING = 'PLANNING'
    MOVING = 'MOVING'
    ARRIVED = 'ARRIVED'
    FAILED = 'FAILED'
    CANCELLED = 'CANCELLED'


@dataclass(frozen=True)
class NavigationSnapshot:
    phase: NavigationPhase = NavigationPhase.IDLE
    mode: NavigationMode = NavigationMode.NONE
    active_exhibit_id: Optional[str] = None
    pending_route_ids: Tuple[str, ...] = ()
    completed_route_ids: Tuple[str, ...] = ()
    failure_reason: Optional[str] = None
    message: str = ''

    def as_dict(self) -> Dict[str, object]:
        payload = asdict(self)
        payload['phase'] = self.phase.value
        payload['mode'] = self.mode.value
        payload['pending_route_ids'] = list(self.pending_route_ids)
        payload['completed_route_ids'] = list(self.completed_route_ids)
        return payload


class NavigationStateMachine:
    def __init__(self, ordered_exhibit_ids: Sequence[str]):
        if not ordered_exhibit_ids:
            raise ValueError('ordered_exhibit_ids must not be empty')
        self._ordered_exhibit_ids = tuple(ordered_exhibit_ids)
        self._snapshot = NavigationSnapshot()

    def snapshot(self) -> NavigationSnapshot:
        return self._snapshot

    def start_guidance(self, exhibit_id: str) -> NavigationSnapshot:
        exhibit_id = exhibit_id.strip()
        if not exhibit_id:
            raise ValueError('guidance exhibit_id must not be empty')
        self._snapshot = NavigationSnapshot(
            phase=NavigationPhase.PLANNING,
            mode=NavigationMode.GUIDANCE,
            active_exhibit_id=exhibit_id,
            message=f'planning guidance to {exhibit_id}',
        )
        return self._snapshot

    def mark_planning_message(self, message: str) -> NavigationSnapshot:
        """Update only the ``message`` field of a PLANNING snapshot.

        Used by the localization-ready orchestration path to publish
        intermediate progress (e.g. ``waiting for AMCL localization``) while
        keeping the same phase / mode / target so the touch panel can show
        a clear waiting text instead of a generic ``FAILED`` later.
        """

        text = message.strip() or 'planning'
        if self._snapshot.phase not in (NavigationPhase.PLANNING,):
            raise RuntimeError(
                f'cannot update planning message from phase={self._snapshot.phase.value}'
            )
        self._snapshot = NavigationSnapshot(
            phase=self._snapshot.phase,
            mode=self._snapshot.mode,
            active_exhibit_id=self._snapshot.active_exhibit_id,
            pending_route_ids=self._snapshot.pending_route_ids,
            completed_route_ids=self._snapshot.completed_route_ids,
            failure_reason=self._snapshot.failure_reason,
            message=text,
        )
        return self._snapshot

    def start_cruise(self, ordered_route_ids: Optional[Sequence[str]] = None) -> NavigationSnapshot:
        route_ids = tuple(ordered_route_ids or self._ordered_exhibit_ids)
        if not route_ids:
            raise ValueError('cruise route must not be empty')
        self._snapshot = NavigationSnapshot(
            phase=NavigationPhase.PLANNING,
            mode=NavigationMode.CRUISE,
            active_exhibit_id=route_ids[0],
            pending_route_ids=route_ids[1:],
            message=f'planning cruise to {route_ids[0]}',
        )
        return self._snapshot

    def mark_dispatched(self) -> NavigationSnapshot:
        if self._snapshot.phase != NavigationPhase.PLANNING:
            raise RuntimeError('cannot dispatch when state is not PLANNING')
        self._snapshot = NavigationSnapshot(
            phase=NavigationPhase.MOVING,
            mode=self._snapshot.mode,
            active_exhibit_id=self._snapshot.active_exhibit_id,
            pending_route_ids=self._snapshot.pending_route_ids,
            completed_route_ids=self._snapshot.completed_route_ids,
            message=f'moving to {self._snapshot.active_exhibit_id}',
        )
        return self._snapshot

    def mark_arrived(self) -> NavigationSnapshot:
        active_exhibit_id = self._snapshot.active_exhibit_id
        if active_exhibit_id is None:
            raise RuntimeError('cannot mark arrived without an active exhibit')
        if self._snapshot.phase not in (
            NavigationPhase.PLANNING,
            NavigationPhase.MOVING,
            NavigationPhase.FAILED,
        ):
            raise RuntimeError('cannot mark arrived unless planning, moving, or failed')

        completed = self._snapshot.completed_route_ids + (active_exhibit_id,)
        self._snapshot = NavigationSnapshot(
            phase=NavigationPhase.ARRIVED,
            mode=self._snapshot.mode,
            active_exhibit_id=active_exhibit_id,
            pending_route_ids=self._snapshot.pending_route_ids,
            completed_route_ids=completed,
            message=f'arrived at {active_exhibit_id}',
        )
        return self._snapshot

    def resume_cruise(self) -> NavigationSnapshot:
        if self._snapshot.mode != NavigationMode.CRUISE:
            raise RuntimeError('cannot resume when mode is not CRUISE')
        if self._snapshot.phase != NavigationPhase.ARRIVED:
            raise RuntimeError('cannot resume cruise unless state is ARRIVED')
        if not self._snapshot.pending_route_ids:
            raise RuntimeError('cannot resume cruise without a pending route')

        next_exhibit_id = self._snapshot.pending_route_ids[0]
        self._snapshot = NavigationSnapshot(
            phase=NavigationPhase.PLANNING,
            mode=NavigationMode.CRUISE,
            active_exhibit_id=next_exhibit_id,
            pending_route_ids=self._snapshot.pending_route_ids[1:],
            completed_route_ids=self._snapshot.completed_route_ids,
            message=f'planning cruise to {next_exhibit_id}',
        )
        return self._snapshot

    def mark_failed(self, reason: str) -> NavigationSnapshot:
        reason = reason.strip() or 'navigation failed'
        self._snapshot = NavigationSnapshot(
            phase=NavigationPhase.FAILED,
            mode=self._snapshot.mode,
            active_exhibit_id=self._snapshot.active_exhibit_id,
            pending_route_ids=self._snapshot.pending_route_ids,
            completed_route_ids=self._snapshot.completed_route_ids,
            failure_reason=reason,
            message=reason,
        )
        return self._snapshot

    def reject_request(self, reason: str) -> NavigationSnapshot:
        reason = reason.strip() or 'navigation request rejected'
        self._snapshot = NavigationSnapshot(
            phase=NavigationPhase.FAILED,
            mode=NavigationMode.NONE,
            failure_reason=reason,
            message=reason,
        )
        return self._snapshot

    def cancel(self) -> NavigationSnapshot:
        self._snapshot = NavigationSnapshot(
            phase=NavigationPhase.CANCELLED,
            mode=self._snapshot.mode,
            active_exhibit_id=self._snapshot.active_exhibit_id,
            pending_route_ids=self._snapshot.pending_route_ids,
            completed_route_ids=self._snapshot.completed_route_ids,
            message='navigation cancelled',
        )
        return self._snapshot

    def reset(self) -> NavigationSnapshot:
        self._snapshot = NavigationSnapshot()
        return self._snapshot
