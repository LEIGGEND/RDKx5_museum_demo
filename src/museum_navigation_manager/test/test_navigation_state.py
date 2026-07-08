import pytest

from museum_navigation_manager.navigation_state import (
    NavigationMode,
    NavigationPhase,
    NavigationStateMachine,
)


def test_guidance_flow_moves_from_planning_to_arrived() -> None:
    state_machine = NavigationStateMachine(('a', 'b'))

    planning = state_machine.start_guidance('b')
    moving = state_machine.mark_dispatched()
    arrived = state_machine.mark_arrived()

    assert planning.phase == NavigationPhase.PLANNING
    assert planning.mode == NavigationMode.GUIDANCE
    assert planning.active_exhibit_id == 'b'
    assert moving.phase == NavigationPhase.MOVING
    assert arrived.phase == NavigationPhase.ARRIVED
    assert arrived.completed_route_ids == ('b',)


def test_cruise_holds_arrived_state_after_each_stop() -> None:
    state_machine = NavigationStateMachine(('x', 'y', 'z'))

    state_machine.start_cruise()
    state_machine.mark_dispatched()
    arrived = state_machine.mark_arrived()

    assert arrived.phase == NavigationPhase.ARRIVED
    assert arrived.mode == NavigationMode.CRUISE
    assert arrived.active_exhibit_id == 'x'
    assert arrived.pending_route_ids == ('y', 'z')
    assert arrived.completed_route_ids == ('x',)


def test_resume_cruise_plans_next_target() -> None:
    state_machine = NavigationStateMachine(('x', 'y', 'z'))

    state_machine.start_cruise()
    state_machine.mark_dispatched()
    state_machine.mark_arrived()
    next_planning = state_machine.resume_cruise()

    assert next_planning.phase == NavigationPhase.PLANNING
    assert next_planning.mode == NavigationMode.CRUISE
    assert next_planning.active_exhibit_id == 'y'
    assert next_planning.pending_route_ids == ('z',)
    assert next_planning.completed_route_ids == ('x',)


def test_cruise_arrives_on_final_target() -> None:
    state_machine = NavigationStateMachine(('x', 'y'))

    state_machine.start_cruise()
    state_machine.mark_dispatched()
    state_machine.mark_arrived()
    state_machine.resume_cruise()
    state_machine.mark_dispatched()
    arrived = state_machine.mark_arrived()

    assert arrived.phase == NavigationPhase.ARRIVED
    assert arrived.active_exhibit_id == 'y'
    assert arrived.completed_route_ids == ('x', 'y')


def test_cancel_preserves_active_target_context() -> None:
    state_machine = NavigationStateMachine(('x',))

    state_machine.start_guidance('x')
    state_machine.mark_dispatched()
    cancelled = state_machine.cancel()

    assert cancelled.phase == NavigationPhase.CANCELLED
    assert cancelled.active_exhibit_id == 'x'


def test_soft_arrival_can_upgrade_failed_state() -> None:
    state_machine = NavigationStateMachine(('x',))

    state_machine.start_guidance('x')
    state_machine.mark_dispatched()
    state_machine.mark_failed('planner failed')
    arrived = state_machine.mark_arrived()

    assert arrived.phase == NavigationPhase.ARRIVED
    assert arrived.active_exhibit_id == 'x'


def test_reject_request_marks_failed_without_target() -> None:
    state_machine = NavigationStateMachine(('x',))

    rejected = state_machine.reject_request('unknown exhibit')

    assert rejected.phase == NavigationPhase.FAILED
    assert rejected.mode == NavigationMode.NONE
    assert rejected.active_exhibit_id is None


def test_mark_dispatched_requires_planning() -> None:
    state_machine = NavigationStateMachine(('x',))

    with pytest.raises(RuntimeError):
        state_machine.mark_dispatched()


def test_resume_cruise_requires_arrived_cruise_with_pending_route() -> None:
    state_machine = NavigationStateMachine(('x',))

    with pytest.raises(RuntimeError):
        state_machine.resume_cruise()
