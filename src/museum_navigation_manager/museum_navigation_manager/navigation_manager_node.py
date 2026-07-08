from __future__ import annotations

import json
import math

import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from .executor import create_navigation_executor
from .exhibit_lookup import ExhibitCatalog, ExhibitTarget, load_exhibit_catalog
from .localization_readiness import (
    LocalizationReadiness,
    LocalizationReadinessConfig,
)
from .navigation_state import NavigationPhase, NavigationSnapshot, NavigationStateMachine
from .runtime_checks import RuntimeCheckResult, check_nav_runtime


class MuseumNavigationManager(Node):
    def __init__(self, **kwargs) -> None:
        super().__init__('museum_navigation_manager', **kwargs)

        guide_share = get_package_share_directory('museum_guide')
        pointing_share = get_package_share_directory('museum_pointing_selector')

        self.declare_parameter('guide_config_file', f'{guide_share}/config/museum_guide.yaml')
        self.declare_parameter(
            'semantic_map_file',
            f'{pointing_share}/config/semantic_map_museum_map_v5.yaml',
        )
        self.declare_parameter('status_topic', '/museum_navigation/status')
        self.declare_parameter('status_summary_topic', '/museum_navigation/status_summary')
        self.declare_parameter('arrival_event_topic', '/museum_navigation/arrival_event')
        self.declare_parameter('go_to_exhibit_topic', '/museum_navigation/go_to_exhibit')
        self.declare_parameter('active_target_topic', '/museum_navigation/active_target')
        self.declare_parameter('start_cruise_service', '/museum_navigation/start_cruise')
        self.declare_parameter('resume_cruise_service', '/museum_navigation/resume_cruise')
        self.declare_parameter('cancel_service', '/museum_navigation/cancel')
        self.declare_parameter('mock_arrive_service', '/museum_navigation/mock_arrive')
        self.declare_parameter('mock_fail_service', '/museum_navigation/mock_fail')
        self.declare_parameter('reset_service', '/museum_navigation/reset')
        self.declare_parameter('guide_tts_busy_topic', '/museum_guide/tts_busy')
        self.declare_parameter('guide_dialog_active_topic', '/museum_guide/dialog_active')
        self.declare_parameter('auto_resume_on_tts_idle', True)
        self.declare_parameter('nav_share_dir', 'auto')
        self.declare_parameter('executor_type', 'mock')
        self.declare_parameter('status_publish_period_sec', 1.0)
        self.declare_parameter('enable_auto_localization', True)
        self.declare_parameter('amcl_pose_topic', '/amcl_pose')
        self.declare_parameter('amcl_localize_service', '/amcl_global_localizer/localize')
        self.declare_parameter('amcl_state_service', '/amcl_global_localizer/state')
        self.declare_parameter('amcl_pose_freshness_sec', 2.0)
        self.declare_parameter('amcl_localization_wait_timeout_sec', 30.0)
        self.declare_parameter('arrival_validation_xy_tolerance', 0.25)
        self.declare_parameter('arrival_validation_yaw_tolerance', 0.35)
        self.declare_parameter('soft_arrival_xy_tolerance', 0.35)

        guide_config_file = str(self.get_parameter('guide_config_file').value)
        semantic_map_file = str(self.get_parameter('semantic_map_file').value)
        self.status_topic = str(self.get_parameter('status_topic').value)
        self.status_summary_topic = str(self.get_parameter('status_summary_topic').value)
        self.arrival_event_topic = str(self.get_parameter('arrival_event_topic').value)
        self.go_to_exhibit_topic = str(self.get_parameter('go_to_exhibit_topic').value)
        self.active_target_topic = str(self.get_parameter('active_target_topic').value)
        self.start_cruise_service_name = str(self.get_parameter('start_cruise_service').value)
        self.resume_cruise_service_name = str(self.get_parameter('resume_cruise_service').value)
        self.cancel_service_name = str(self.get_parameter('cancel_service').value)
        self.mock_arrive_service_name = str(self.get_parameter('mock_arrive_service').value)
        self.mock_fail_service_name = str(self.get_parameter('mock_fail_service').value)
        self.reset_service_name = str(self.get_parameter('reset_service').value)
        self.guide_tts_busy_topic = str(self.get_parameter('guide_tts_busy_topic').value)
        self.guide_dialog_active_topic = str(
            self.get_parameter('guide_dialog_active_topic').value
        )
        self.auto_resume_on_tts_idle = bool(self.get_parameter('auto_resume_on_tts_idle').value)
        nav_share_dir = str(self.get_parameter('nav_share_dir').value)
        self.executor_type = str(self.get_parameter('executor_type').value)
        self.status_publish_period_sec = float(self.get_parameter('status_publish_period_sec').value)
        self.enable_auto_localization = bool(
            self.get_parameter('enable_auto_localization').value
        )
        self.amcl_pose_topic = str(self.get_parameter('amcl_pose_topic').value)
        self.amcl_localize_service = str(
            self.get_parameter('amcl_localize_service').value
        )
        self.amcl_state_service = str(self.get_parameter('amcl_state_service').value)
        self.amcl_pose_freshness_sec = float(
            self.get_parameter('amcl_pose_freshness_sec').value
        )
        self.amcl_localization_wait_timeout_sec = float(
            self.get_parameter('amcl_localization_wait_timeout_sec').value
        )
        self.arrival_validation_xy_tolerance = float(
            self.get_parameter('arrival_validation_xy_tolerance').value
        )
        self.arrival_validation_yaw_tolerance = float(
            self.get_parameter('arrival_validation_yaw_tolerance').value
        )
        self.soft_arrival_xy_tolerance = float(
            self.get_parameter('soft_arrival_xy_tolerance').value
        )

        self.catalog: ExhibitCatalog = load_exhibit_catalog(guide_config_file, semantic_map_file)
        self.state_machine = NavigationStateMachine(self.catalog.ordered_ids())
        self.runtime_check: RuntimeCheckResult = check_nav_runtime(nav_share_dir)
        self.localization_readiness: LocalizationReadiness | None = None
        if self.enable_auto_localization:
            self.localization_readiness = LocalizationReadiness(
                self,
                config=LocalizationReadinessConfig(
                    amcl_pose_topic=self.amcl_pose_topic,
                    localize_service=self.amcl_localize_service,
                    state_service=self.amcl_state_service,
                    pose_freshness_sec=self.amcl_pose_freshness_sec,
                    wait_for_succeeded_timeout_sec=self.amcl_localization_wait_timeout_sec,
                ),
            )
        self.navigation_executor = create_navigation_executor(
            self.executor_type,
            self,
            localization_readiness=self.localization_readiness,
        )
        self.waiting_for_guide_completion = False
        self.guide_busy_seen_for_stop = False
        self.guide_tts_busy = False
        self.guide_dialog_active = False
        self._goal_generation = 0
        self._active_goal_generation = 0
        self._last_arrival_validated: bool | None = None
        self._last_arrival_validation_message: str | None = None
        self._last_arrival_kind: str | None = None

        self.status_pub = self.create_publisher(String, self.status_topic, 10)
        self.status_summary_pub = self.create_publisher(String, self.status_summary_topic, 10)
        self.arrival_event_pub = self.create_publisher(String, self.arrival_event_topic, 10)
        self.active_target_pub = self.create_publisher(String, self.active_target_topic, 10)
        self.go_to_exhibit_sub = self.create_subscription(
            String,
            self.go_to_exhibit_topic,
            self._on_go_to_exhibit,
            10,
        )
        self.guide_tts_busy_sub = self.create_subscription(
            Bool,
            self.guide_tts_busy_topic,
            self._on_guide_tts_busy,
            10,
        )
        self.guide_dialog_active_sub = self.create_subscription(
            Bool,
            self.guide_dialog_active_topic,
            self._on_guide_dialog_active,
            10,
        )
        self.start_cruise_srv = self.create_service(
            Trigger,
            self.start_cruise_service_name,
            self._on_start_cruise,
        )
        self.cancel_srv = self.create_service(
            Trigger,
            self.cancel_service_name,
            self._on_cancel,
        )
        self.resume_cruise_srv = self.create_service(
            Trigger,
            self.resume_cruise_service_name,
            self._on_resume_cruise,
        )
        self.mock_arrive_srv = self.create_service(
            Trigger,
            self.mock_arrive_service_name,
            self._on_mock_arrive,
        )
        self.mock_fail_srv = self.create_service(
            Trigger,
            self.mock_fail_service_name,
            self._on_mock_fail,
        )
        self.reset_srv = self.create_service(
            Trigger,
            self.reset_service_name,
            self._on_reset,
        )
        self.status_timer = self.create_timer(
            self.status_publish_period_sec,
            self._publish_current_status,
        )

        self._publish_current_status()
        if self.runtime_check.ready:
            self.get_logger().info(
                f'museum_navigation_manager ready with {len(self.catalog.ordered_targets)} exhibits'
            )
        else:
            self.get_logger().warn(
                'museum_navigation_manager running in scaffold mode; missing nav runtime packages: '
                + ', '.join(self.runtime_check.missing)
            )

    def _resolve_target(self, payload: str) -> ExhibitTarget | None:
        target = self.catalog.resolve_exact(payload)
        if target is not None:
            return target
        return self.catalog.resolve_first_in_text(payload)

    def _clear_guide_wait(self) -> None:
        self.waiting_for_guide_completion = False
        self.guide_busy_seen_for_stop = False

    def _current_target(self) -> ExhibitTarget | None:
        active_exhibit_id = self.state_machine.snapshot().active_exhibit_id
        if active_exhibit_id is None:
            return None
        return self.catalog.get_by_id(active_exhibit_id)

    def _distance_to_target_xy(self, target: ExhibitTarget) -> tuple[float | None, str]:
        if self.localization_readiness is None:
            return None, 'localization readiness unavailable'
        pose_info = self.localization_readiness.current_pose_info()
        if pose_info is None:
            return None, 'localized pose is unavailable'
        pose_frame = str(pose_info['frame_id'])
        if pose_frame != target.frame:
            return None, (
                f'pose frame={pose_frame} does not match target frame={target.frame}'
            )
        robot_x = float(pose_info['x'])
        robot_y = float(pose_info['y'])
        dx = float(target.pose.x) - robot_x
        dy = float(target.pose.y) - robot_y
        dist = math.hypot(dx, dy)
        detail = (
            f'robot=({robot_x:.3f},{robot_y:.3f}) '
            f'target=({float(target.pose.x):.3f},{float(target.pose.y):.3f}) '
            f'd=({dx:.3f},{dy:.3f}) dist={dist:.3f}'
        )
        return dist, detail

    def _publish_arrival_event(
        self,
        snapshot: NavigationSnapshot,
        *,
        arrival_kind: str,
        message: str,
    ) -> None:
        if snapshot.phase != snapshot.phase.ARRIVED:
            return
        if not snapshot.active_exhibit_id:
            return
        target = self.catalog.get_by_id(snapshot.active_exhibit_id)
        payload = {
            'exhibit_id': snapshot.active_exhibit_id,
            'exhibit_name': target.name if target is not None else snapshot.active_exhibit_id,
            'mode': snapshot.mode.value,
            'arrival_kind': arrival_kind,
            'message': message,
        }
        self.arrival_event_pub.publish(
            String(data=json.dumps(payload, ensure_ascii=False, sort_keys=True))
        )
        if self.auto_resume_on_tts_idle and snapshot.mode == snapshot.mode.CRUISE and snapshot.pending_route_ids:
            self.waiting_for_guide_completion = True
            self.guide_busy_seen_for_stop = False

    def _resume_cruise_if_ready(self) -> None:
        if not self.waiting_for_guide_completion:
            return
        if self.guide_tts_busy:
            return
        if self.guide_dialog_active:
            return
        if not self.guide_busy_seen_for_stop:
            return
        try:
            snapshot = self.state_machine.resume_cruise()
        except RuntimeError:
            self._clear_guide_wait()
            return
        self._clear_guide_wait()
        self._publish_status(snapshot)
        self._dispatch_active_target()

    def _maybe_complete_soft_arrival(self) -> bool:
        snapshot = self.state_machine.snapshot()
        if snapshot.phase not in (
            NavigationPhase.PLANNING,
            NavigationPhase.MOVING,
            NavigationPhase.FAILED,
        ):
            return False
        target = self._current_target()
        if target is None:
            return False
        dist, detail = self._distance_to_target_xy(target)
        if dist is None or dist > self.soft_arrival_xy_tolerance:
            return False
        if snapshot.phase in (NavigationPhase.PLANNING, NavigationPhase.MOVING):
            self.navigation_executor.cancel()
        self._active_goal_generation += 1
        self._goal_generation = max(self._goal_generation, self._active_goal_generation)
        arrival_message = (
            f'soft arrival accepted: {detail} '
            f'(tol_xy={self.soft_arrival_xy_tolerance:.3f})'
        )
        self.get_logger().info(arrival_message)
        self._last_arrival_validated = True
        self._last_arrival_validation_message = arrival_message
        self._last_arrival_kind = 'soft'
        snapshot = self.state_machine.mark_arrived()
        self._publish_arrival_event(snapshot, arrival_kind='soft', message=arrival_message)
        self._publish_status(snapshot)
        return True

    def _dispatch_active_target(self) -> NavigationSnapshot:
        active_exhibit_id = self.state_machine.snapshot().active_exhibit_id
        if active_exhibit_id is None:
            raise RuntimeError('cannot dispatch without an active exhibit')
        target = self.catalog.get_by_id(active_exhibit_id)
        if target is None:
            snapshot = self.state_machine.mark_failed(f'unknown active exhibit: {active_exhibit_id}')
            self._publish_status(snapshot)
            return snapshot

        yaw_text = 'none'
        if target.pose.yaw is not None and math.isfinite(float(target.pose.yaw)):
            yaw_text = f'{float(target.pose.yaw):.3f}'
        self.get_logger().info(
            f'dispatching target {target.exhibit_id} ({target.name}) '
            f'frame={target.frame} x={target.pose.x:.3f} y={target.pose.y:.3f} yaw={yaw_text}'
        )

        self._goal_generation += 1
        self._active_goal_generation = self._goal_generation
        self._last_arrival_validated = None
        self._last_arrival_validation_message = None
        self._last_arrival_kind = None

        accepted = self.navigation_executor.dispatch(
            target,
            lambda event_type, message, target_id=target.exhibit_id, generation=self._active_goal_generation: self._on_executor_event(target_id, generation, event_type, message),
        )
        if not accepted.accepted:
            snapshot = self.state_machine.mark_failed(accepted.message)
            self._publish_status(snapshot)
            return snapshot

        snapshot = self.state_machine.mark_dispatched()
        payload_message = accepted.message.strip()
        if payload_message:
            snapshot = NavigationSnapshot(
                phase=snapshot.phase,
                mode=snapshot.mode,
                active_exhibit_id=snapshot.active_exhibit_id,
                pending_route_ids=snapshot.pending_route_ids,
                completed_route_ids=snapshot.completed_route_ids,
                failure_reason=snapshot.failure_reason,
                message=payload_message,
            )
            self.state_machine._snapshot = snapshot
        self._publish_status(snapshot)
        return snapshot

    def _validate_arrival(self, target: ExhibitTarget) -> tuple[bool, str]:
        dist, detail = self._distance_to_target_xy(target)
        if dist is None:
            return (
                True,
                'arrival validation skipped after Nav2 success: '
                + detail,
            )
        if dist <= self.arrival_validation_xy_tolerance:
            return (
                True,
                f'arrival validated: {detail} '
                f'(tol_xy={self.arrival_validation_xy_tolerance:.3f})',
            )
        return (
            False,
            'navigate_to_pose reported success but arrival validation failed: '
            f'{detail} '
            f'(tol_xy={self.arrival_validation_xy_tolerance:.3f})',
        )

    def _on_executor_event(self, target_id: str, generation: int, event_type: str, message: str) -> None:
        current_snapshot = self.state_machine.snapshot()
        if generation != self._active_goal_generation or current_snapshot.active_exhibit_id != target_id:
            self.get_logger().warn(
                f'ignoring stale executor event for target={target_id} generation={generation}: {event_type} {message}'
            )
            return
        if event_type == 'accepted':
            self.get_logger().info(message)
            return
        if event_type == 'waiting_localization':
            try:
                snapshot = self.state_machine.mark_planning_message(message)
            except RuntimeError:
                self.get_logger().warn(
                    f'ignoring waiting_localization event in phase '
                    f'{self.state_machine.snapshot().phase.value}: {message}'
                )
                return
            self._publish_status(snapshot)
            return
        if event_type == 'arrived':
            self.get_logger().info(message)
            target = self.catalog.get_by_id(target_id)
            if target is None:
                snapshot = self.state_machine.mark_failed(
                    f'navigate_to_pose reported success for unknown target: {target_id}'
                )
                self._last_arrival_validated = False
                self._last_arrival_validation_message = snapshot.message
                self._last_arrival_kind = 'failed'
                self._publish_status(snapshot)
                return
            arrival_ok, arrival_message = self._validate_arrival(target)
            self._last_arrival_validated = arrival_ok
            self._last_arrival_validation_message = arrival_message
            if not arrival_ok:
                self.get_logger().warn(arrival_message)
                self._clear_guide_wait()
                self._last_arrival_kind = 'failed'
                snapshot = self.state_machine.mark_failed(arrival_message)
                self._publish_status(snapshot)
                return
            self._last_arrival_kind = 'hard'
            snapshot = self.state_machine.mark_arrived()
            self._publish_arrival_event(snapshot, arrival_kind='hard', message=arrival_message)
            self._publish_status(snapshot)
            return
        if event_type == 'cancelled':
            self.get_logger().info(message)
            self._clear_guide_wait()
            snapshot = self.state_machine.cancel()
            self._publish_status(snapshot)
            return
        self.get_logger().warn(message)
        self._clear_guide_wait()
        self._last_arrival_kind = 'failed'
        snapshot = self.state_machine.mark_failed(message)
        self._publish_status(snapshot)
        return

    def _publish_status(self, snapshot: NavigationSnapshot) -> None:
        payload = snapshot.as_dict()
        payload['runtime_ready'] = self.runtime_check.ready
        payload['runtime_missing_packages'] = list(self.runtime_check.missing)
        payload['runtime_share_dir'] = str(self.runtime_check.share_dir)
        payload['executor_type'] = self.executor_type
        active_target = None
        if snapshot.active_exhibit_id is not None:
            active_target = self.catalog.get_by_id(snapshot.active_exhibit_id)
        payload['active_target_name'] = active_target.name if active_target is not None else None
        if active_target is not None:
            payload['target_frame'] = active_target.frame
            payload['target_x'] = round(float(active_target.pose.x), 3)
            payload['target_y'] = round(float(active_target.pose.y), 3)
            payload['target_yaw'] = (
                round(float(active_target.pose.yaw), 3)
                if active_target.pose.yaw is not None and math.isfinite(float(active_target.pose.yaw))
                else None
            )
        else:
            payload['target_frame'] = None
            payload['target_x'] = None
            payload['target_y'] = None
            payload['target_yaw'] = None
        payload['can_resume_cruise'] = (
            snapshot.mode.value == 'CRUISE'
            and snapshot.phase.value == 'ARRIVED'
            and bool(snapshot.pending_route_ids)
        )
        payload['waiting_for_guide_completion'] = self.waiting_for_guide_completion
        payload['guide_dialog_active'] = self.guide_dialog_active
        payload['goal_generation'] = self._active_goal_generation
        payload['arrival_validated'] = self._last_arrival_validated
        payload['arrival_validation_message'] = self._last_arrival_validation_message
        payload['arrival_kind'] = self._last_arrival_kind
        if self.localization_readiness is not None:
            payload['localization_ready'] = self.localization_readiness.is_ready()
            payload['localization_pose_summary'] = (
                self.localization_readiness.last_pose_summary()
            )
            payload['localization_pose_age_sec'] = self.localization_readiness.pose_age_sec()
            payload['localization_tf_age_sec'] = self.localization_readiness.transform_age_sec()
        else:
            payload['localization_ready'] = None
            payload['localization_pose_summary'] = None
            payload['localization_pose_age_sec'] = None
            payload['localization_tf_age_sec'] = None

        self.status_pub.publish(String(data=json.dumps(payload, ensure_ascii=False, sort_keys=True)))
        self.status_summary_pub.publish(String(data=self._format_status_summary(payload)))
        self.active_target_pub.publish(String(data=snapshot.active_exhibit_id or ''))

    def _format_status_summary(self, payload: dict[str, object]) -> str:
        phase = payload.get('phase', 'UNKNOWN')
        mode = payload.get('mode', 'UNKNOWN')
        executor = payload.get('executor_type', 'unknown')
        name = payload.get('active_target_name') or payload.get('active_exhibit_id') or '无'
        message = payload.get('message') or ''
        return f'导航状态: {phase} / {mode} / 执行器: {executor} / 目标: {name} / {message}'.strip()

    def _publish_current_status(self) -> None:
        if self._maybe_complete_soft_arrival():
            return
        self._publish_status(self.state_machine.snapshot())

    def _on_guide_tts_busy(self, msg: Bool) -> None:
        self.guide_tts_busy = bool(msg.data)
        if not self.waiting_for_guide_completion:
            return
        if msg.data:
            self.guide_busy_seen_for_stop = True
            return
        self._resume_cruise_if_ready()

    def _on_guide_dialog_active(self, msg: Bool) -> None:
        self.guide_dialog_active = bool(msg.data)
        if msg.data:
            return
        self._resume_cruise_if_ready()

    def _on_go_to_exhibit(self, msg: String) -> None:
        payload = msg.data.strip()
        if not payload:
            self._publish_status(self.state_machine.reject_request('empty exhibit request'))
            return

        self.get_logger().info(f'received go_to_exhibit request: {payload}')

        target = self._resolve_target(payload)
        if target is None:
            self.get_logger().warn(f'unknown go_to_exhibit request: {payload}')
            self._publish_status(self.state_machine.reject_request(f'unknown exhibit request: {payload}'))
            return

        yaw_text = 'none'
        if target.pose.yaw is not None and math.isfinite(float(target.pose.yaw)):
            yaw_text = f'{float(target.pose.yaw):.3f}'
        self.get_logger().info(
            f'resolved request {payload!r} -> {target.exhibit_id} ({target.name}) '
            f'frame={target.frame} x={target.pose.x:.3f} y={target.pose.y:.3f} yaw={yaw_text}'
        )

        current_snapshot = self.state_machine.snapshot()
        if (
            current_snapshot.active_exhibit_id == target.exhibit_id
            and current_snapshot.phase in (
                NavigationPhase.PLANNING,
                NavigationPhase.MOVING,
                NavigationPhase.ARRIVED,
            )
        ):
            self.get_logger().info(
                f'duplicate go_to_exhibit request for {target.exhibit_id} while phase={current_snapshot.phase.value}; keeping current state'
            )
            self._publish_status(current_snapshot)
            return
        if current_snapshot.phase in (NavigationPhase.PLANNING, NavigationPhase.MOVING):
            self.get_logger().info(
                f'replacing active navigation target {current_snapshot.active_exhibit_id} -> {target.exhibit_id}'
            )
            self.navigation_executor.cancel()

        snapshot = self.state_machine.start_guidance(target.exhibit_id)
        self._clear_guide_wait()
        self._last_arrival_validated = None
        self._last_arrival_validation_message = None
        self._publish_status(snapshot)
        self._dispatch_active_target()

    def _on_start_cruise(self, request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        del request
        snapshot = self.state_machine.start_cruise()
        self._clear_guide_wait()
        self._publish_status(snapshot)
        dispatched = self._dispatch_active_target()
        response.success = True
        response.message = dispatched.message
        return response

    def _on_cancel(self, request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        del request
        self.navigation_executor.cancel()
        self._clear_guide_wait()
        snapshot = self.state_machine.cancel()
        self._publish_status(snapshot)
        response.success = True
        response.message = snapshot.message
        return response

    def _on_resume_cruise(self, request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        del request
        try:
            snapshot = self.state_machine.resume_cruise()
            self._clear_guide_wait()
            self._publish_status(snapshot)
            dispatched = self._dispatch_active_target()
            response.success = True
            response.message = dispatched.message
        except RuntimeError as exc:
            response.success = False
            response.message = str(exc)
        return response

    def _on_mock_arrive(self, request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        del request
        try:
            self._last_arrival_validated = True
            self._last_arrival_validation_message = 'mock arrival accepted'
            self._last_arrival_kind = 'mock'
            snapshot = self.state_machine.mark_arrived()
            self._publish_arrival_event(snapshot, arrival_kind='mock', message='mock arrival accepted')
            self._publish_status(snapshot)
            response.success = True
            response.message = snapshot.message
        except RuntimeError as exc:
            response.success = False
            response.message = str(exc)
        return response

    def _on_mock_fail(self, request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        del request
        snapshot = self.state_machine.mark_failed('mock navigation failure')
        self._publish_status(snapshot)
        response.success = True
        response.message = snapshot.message
        return response

    def _on_reset(self, request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        del request
        snapshot = self.state_machine.reset()
        self._clear_guide_wait()
        self._publish_status(snapshot)
        response.success = True
        response.message = 'navigation state reset'
        return response


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MuseumNavigationManager()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
