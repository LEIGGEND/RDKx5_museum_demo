"""Localization readiness checks and orchestration for the navigation manager.

The museum robot's AMCL stack is "active" long before the operator has given it
an initial pose. ``Invalid frame ID "map"`` and ``AMCL cannot publish a pose or
update the transform. Please set the initial pose`` are the surface symptoms;
the underlying root cause is that no fresh, low-covariance ``/amcl_pose`` has
been published yet, so Nav2's controller server will reject every
``navigate_to_pose`` goal.

``LocalizationReadiness`` provides two pieces of plumbing that the navigation
manager needs in order to act on that root cause:

* ``is_ready()`` — a quick, in-process check based on the most recent
  ``/amcl_pose`` sample (covariance thresholds) plus live ``map -> odom`` TF.
* ``trigger_and_wait()`` — a synchronous block that calls
  ``/amcl_global_localizer/localize`` and polls
  ``/amcl_global_localizer/state`` until the helper reports ``SUCCEEDED`` or
  ``FAILED`` (or the overall timeout elapses).

Both pieces are designed to be driven from the manager's existing rclpy
context: there is no subprocess or shell-out, and the helper's existing
``std_srvs/Trigger`` interface is reused verbatim. The class is intentionally
side-effect free with respect to Nav2 itself — it only calls the
``amcl_global_localizer`` services and watches ``/amcl_pose``.
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass
from typing import Optional, Tuple

import rclpy
from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import PoseWithCovarianceStamped
from geometry_msgs.msg import TransformStamped
from rclpy.client import Client
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from std_srvs.srv import Trigger
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener


DEFAULT_AMCL_POSE_TOPIC = '/amcl_pose'
DEFAULT_LOCALIZE_SERVICE = '/amcl_global_localizer/localize'
DEFAULT_STATE_SERVICE = '/amcl_global_localizer/state'

# Reuse the helper's own thresholds as the default acceptance window for
# ``/amcl_pose`` covariance. This keeps the manager's "ready" definition
# consistent with the helper's "converged" definition.
DEFAULT_POSE_FRESHNESS_SEC = 2.0
DEFAULT_POSE_XY_THRESHOLD = 0.35
DEFAULT_POSE_YAW_THRESHOLD = 0.40
DEFAULT_TF_TARGET_FRAME = 'map'
DEFAULT_TF_SOURCE_FRAME = 'odom'
DEFAULT_TF_LOOKUP_TIMEOUT_SEC = 0.1
DEFAULT_TF_FRESHNESS_SEC = DEFAULT_POSE_FRESHNESS_SEC

# Synchronous wait timings when calling the helper.
DEFAULT_LOCALIZE_TIMEOUT_SEC = 5.0
DEFAULT_STATE_TIMEOUT_SEC = 2.0
DEFAULT_STATE_POLL_INTERVAL_SEC = 0.5
DEFAULT_WAIT_FOR_SUCCEEDED_TIMEOUT_SEC = 30.0
DEFAULT_WAIT_FOR_SERVICES_TIMEOUT_SEC = 3.0


@dataclass(frozen=True)
class LocalizationReadinessConfig:
    """Tuning knobs for :class:`LocalizationReadiness`."""

    amcl_pose_topic: str = DEFAULT_AMCL_POSE_TOPIC
    localize_service: str = DEFAULT_LOCALIZE_SERVICE
    state_service: str = DEFAULT_STATE_SERVICE
    pose_freshness_sec: float = DEFAULT_POSE_FRESHNESS_SEC
    pose_covariance_xy_threshold: float = DEFAULT_POSE_XY_THRESHOLD
    pose_covariance_yaw_threshold: float = DEFAULT_POSE_YAW_THRESHOLD
    tf_target_frame: str = DEFAULT_TF_TARGET_FRAME
    tf_source_frame: str = DEFAULT_TF_SOURCE_FRAME
    tf_lookup_timeout_sec: float = DEFAULT_TF_LOOKUP_TIMEOUT_SEC
    tf_freshness_sec: float = DEFAULT_TF_FRESHNESS_SEC
    localize_request_timeout_sec: float = DEFAULT_LOCALIZE_TIMEOUT_SEC
    state_request_timeout_sec: float = DEFAULT_STATE_TIMEOUT_SEC
    state_poll_interval_sec: float = DEFAULT_STATE_POLL_INTERVAL_SEC
    wait_for_succeeded_timeout_sec: float = DEFAULT_WAIT_FOR_SUCCEEDED_TIMEOUT_SEC
    wait_for_services_timeout_sec: float = DEFAULT_WAIT_FOR_SERVICES_TIMEOUT_SEC


@dataclass(frozen=True)
class LocalizationOutcome:
    """Final outcome of a ``trigger_and_wait`` call."""

    ready: bool
    message: str
    stage: str  # 'skipped' | 'localize' | 'state'


class LocalizationReadiness:
    """Track AMCL pose freshness and orchestrate the localizer helper.

    The class is meant to live for the lifetime of the navigation manager
    node: it holds a subscription to ``/amcl_pose`` and two service clients to
    the helper. All public methods are safe to call from a single rclpy
    callback context (they use ``spin_once_until_future_complete`` internally)
    and are pure with respect to the navigation manager's state machine.
    """

    def __init__(
        self,
        node: Node,
        config: Optional[LocalizationReadinessConfig] = None,
        *,
        tf_buffer: Optional[Buffer] = None,
        tf_listener_factory=TransformListener,
    ) -> None:
        self.node = node
        self.config = config or LocalizationReadinessConfig()

        pose_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self._last_pose: Optional[PoseWithCovarianceStamped] = None
        self._last_pose_time: Optional[rclpy.time.Time] = None
        self._tf_buffer = tf_buffer or Buffer()
        self._tf_listener = None
        if tf_listener_factory is not None:
            self._tf_listener = tf_listener_factory(self._tf_buffer, self.node)

        self._amcl_pose_sub = self.node.create_subscription(
            PoseWithCovarianceStamped,
            self.config.amcl_pose_topic,
            self._on_amcl_pose,
            pose_qos,
        )
        self._localize_client = self.node.create_client(
            Trigger, self.config.localize_service
        )
        self._state_client = self.node.create_client(
            Trigger, self.config.state_service
        )

    # ------------------------------------------------------------------
    # Service / subscription introspection
    # ------------------------------------------------------------------

    @property
    def services_available(self) -> bool:
        """``True`` when both helper services are reachable without waiting."""

        return (
            self._localize_client.service_is_ready()
            and self._state_client.service_is_ready()
        )

    def wait_for_services(self, timeout_sec: Optional[float] = None) -> bool:
        """Block until both helper services are reachable.

        Returns ``True`` if both services are up, ``False`` on timeout.
        """

        timeout = self._config_timeout(timeout_sec, self.config.wait_for_services_timeout_sec)
        if self.services_available:
            return True
        try:
            localize_ok = self._localize_client.wait_for_service(timeout_sec=timeout)
        except Exception:
            localize_ok = False
        remaining = max(0.0, timeout)
        try:
            state_ok = self._state_client.wait_for_service(timeout_sec=remaining)
        except Exception:
            state_ok = False
        return bool(localize_ok) and bool(state_ok)

    # ------------------------------------------------------------------
    # Freshness / readiness evaluation
    # ------------------------------------------------------------------

    def is_ready(self) -> bool:
        if self._last_pose is None or self._last_pose_time is None:
            return False
        if not self._covariance_within_thresholds(self._last_pose):
            return False
        return self._transform_is_fresh()

    def last_pose_summary(self) -> str:
        """One-line human readable summary of the most recent ``/amcl_pose``."""

        if self._last_pose is None or self._last_pose_time is None:
            return 'pose=unavailable'
        age = self.pose_age_sec()
        cov = self._last_pose.pose.covariance
        if age is None:
            pose_state = 'unknown'
        elif age <= max(0.0, float(self.config.pose_freshness_sec)):
            pose_state = 'fresh'
        else:
            pose_state = 'stale'
        tf_age = self.transform_age_sec()
        if tf_age is None:
            tf_state = 'missing'
        elif tf_age <= max(0.0, float(self.config.tf_freshness_sec)):
            tf_state = 'ready'
        else:
            tf_state = 'stale'
        return (
            f'age={age:.2f}s '
            f'pose={pose_state} '
            f'cov=({cov[0]:.4f},{cov[7]:.4f},{cov[35]:.4f}) '
            f'tf={self.config.tf_target_frame}->{self.config.tf_source_frame}:{tf_state}'
            + (f' tf_age={tf_age:.2f}s' if tf_age is not None else '')
        )

    def pose_age_sec(self) -> Optional[float]:
        if self._last_pose_time is None:
            return None
        return max(
            0.0,
            (self.node.get_clock().now() - self._last_pose_time).nanoseconds / 1_000_000_000.0,
        )

    def transform_age_sec(self) -> Optional[float]:
        transform = self._lookup_transform()
        if transform is None:
            return None
        stamp = transform.header.stamp
        if int(stamp.sec) == 0 and int(stamp.nanosec) == 0:
            return None
        transform_time = rclpy.time.Time.from_msg(stamp)
        return max(
            0.0,
            (self.node.get_clock().now() - transform_time).nanoseconds / 1_000_000_000.0,
        )

    def current_pose_info(self) -> Optional[dict[str, float | str]]:
        if self._last_pose is None or self._last_pose_time is None:
            return None
        pose = self._last_pose.pose.pose.position
        orientation = self._last_pose.pose.pose.orientation
        return {
            'frame_id': str(self._last_pose.header.frame_id),
            'x': float(pose.x),
            'y': float(pose.y),
            'yaw': self._yaw_from_quaternion(orientation.x, orientation.y, orientation.z, orientation.w),
            'age_sec': float(self.pose_age_sec() or 0.0),
        }

    @staticmethod
    def _yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
        siny_cosp = 2.0 * (w * z + x * y)
        cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
        return math.atan2(siny_cosp, cosy_cosp)

    def _pose_is_fresh(self) -> bool:
        age = self.pose_age_sec()
        if age is None:
            return False
        return age <= max(0.0, float(self.config.pose_freshness_sec))

    def _transform_is_fresh(self) -> bool:
        age = self.transform_age_sec()
        if age is None:
            return False
        return age <= max(0.0, float(self.config.tf_freshness_sec))

    def _lookup_transform(self) -> Optional[TransformStamped]:
        try:
            timeout = Duration(
                seconds=max(0.0, float(self.config.tf_lookup_timeout_sec))
            )
            if not self._tf_buffer.can_transform(
                target_frame=self.config.tf_target_frame,
                source_frame=self.config.tf_source_frame,
                time=rclpy.time.Time(),
                timeout=timeout,
            ):
                return None
            return self._tf_buffer.lookup_transform(
                target_frame=self.config.tf_target_frame,
                source_frame=self.config.tf_source_frame,
                time=rclpy.time.Time(),
                timeout=timeout,
            )
        except Exception:
            return None

    def _covariance_within_thresholds(self, pose_msg: PoseWithCovarianceStamped) -> bool:
        cov = pose_msg.pose.covariance
        x_var = float(cov[0])
        y_var = float(cov[7])
        yaw_var = float(cov[35])
        if not all(
            math.isfinite(value) and value >= 0.0 for value in (x_var, y_var, yaw_var)
        ):
            return False
        return (
            x_var <= self.config.pose_covariance_xy_threshold
            and y_var <= self.config.pose_covariance_xy_threshold
            and yaw_var <= self.config.pose_covariance_yaw_threshold
        )

    def _on_amcl_pose(self, msg: PoseWithCovarianceStamped) -> None:
        self._last_pose = msg
        stamp: TimeMsg = msg.header.stamp
        if int(stamp.sec) == 0 and int(stamp.nanosec) == 0:
            self._last_pose_time = self.node.get_clock().now()
            return
        self._last_pose_time = rclpy.time.Time.from_msg(stamp)

    # ------------------------------------------------------------------
    # Helper orchestration
    # ------------------------------------------------------------------

    def trigger_and_wait(
        self,
        timeout_sec: Optional[float] = None,
        progress_callback=None,
    ) -> LocalizationOutcome:
        """Drive the helper until it converges, fails, or times out.

        ``progress_callback`` (if supplied) is invoked periodically with
        ``(message, summary)`` so the caller can republish a "waiting for
        localization" status to the touch panel.
        """

        if not self._localize_client.service_is_ready():
            if not self.wait_for_services(self.config.wait_for_services_timeout_sec):
                return LocalizationOutcome(
                    ready=False,
                    message=(
                        f'amcl_global_localizer services unavailable '
                        f'({self.config.localize_service}, '
                        f'{self.config.state_service}); start the helper alongside the nav stack'
                    ),
                    stage='localize',
                )

        ok, message = self._call_trigger(
            self._localize_client,
            'amcl_global_localizer/localize',
            self.config.localize_request_timeout_sec,
        )
        if not ok:
            return LocalizationOutcome(
                ready=False,
                message=f'failed to start amcl localization: {message or "localize request failed"}',
                stage='localize',
            )

        return self._wait_for_succeeded(
            timeout_sec=timeout_sec,
            progress_callback=progress_callback,
        )

    def _wait_for_succeeded(
        self,
        timeout_sec: Optional[float],
        progress_callback,
    ) -> LocalizationOutcome:
        timeout = self._config_timeout(
            timeout_sec, self.config.wait_for_succeeded_timeout_sec
        )
        deadline = time.monotonic() + timeout
        last_state = ''
        last_message = ''

        # Emit at least one progress event so the UI shows "waiting" immediately.
        if progress_callback is not None:
            progress_callback(
                'waiting for AMCL localization to converge',
                self.last_pose_summary(),
            )

        while time.monotonic() < deadline:
            ok, message = self._call_trigger(
                self._state_client,
                'amcl_global_localizer/state',
                self.config.state_request_timeout_sec,
            )
            last_message = message
            if ok and message:
                state = self._parse_state(message)
                last_state = state
                if state == 'SUCCEEDED':
                    return LocalizationOutcome(
                        ready=True,
                        message=f'AMCL localization converged: {message}',
                        stage='state',
                    )
                if state == 'FAILED':
                    return LocalizationOutcome(
                        ready=False,
                        message=f'AMCL localization failed: {message}',
                        stage='state',
                    )
            elif not ok and message:
                # Service call itself failed (timeout, transport); surface
                # the helper's error text verbatim so the operator can act.
                return LocalizationOutcome(
                    ready=False,
                    message=f'AMCL localization state query failed: {message}',
                    stage='state',
                )
            if progress_callback is not None:
                progress_callback(
                    f'waiting for AMCL localization (state={last_state or "UNKNOWN"})',
                    self.last_pose_summary(),
                )
            # Yield to the executor so the /amcl_pose subscription updates
            # can refresh our readiness state.
            try:
                rclpy.spin_once(
                    self.node,
                    timeout_sec=max(0.0, self.config.state_poll_interval_sec),
                )
            except Exception:
                pass
            # Also sleep so we don't busy-loop the helper.
            remaining = deadline - time.monotonic()
            if remaining > 0.0:
                time.sleep(min(self.config.state_poll_interval_sec, remaining))

        return LocalizationOutcome(
            ready=False,
            message=(
                f'AMCL localization timed out after {timeout:.1f}s '
                f'(last state={last_state or "UNKNOWN"}): {last_message}'
            ),
            stage='state',
        )

    def _call_trigger(
        self,
        client: Client,
        label: str,
        timeout_sec: float,
    ) -> Tuple[bool, str]:
        try:
            if not client.service_is_ready():
                if not client.wait_for_service(
                    timeout_sec=self.config.wait_for_services_timeout_sec
                ):
                    return False, f'{label} service unavailable'
        except Exception as exc:
            return False, f'{label} service wait raised: {exc}'
        future = client.call_async(Trigger.Request())
        try:
            rclpy.spin_until_future_complete(
                self.node, future, timeout_sec=timeout_sec
            )
        except Exception as exc:
            return False, f'{label} request raised: {exc}'
        if not future.done():
            return False, f'{label} request timed out after {timeout_sec:.1f}s'
        try:
            response = future.result()
        except Exception as exc:
            return False, f'{label} request raised: {exc}'
        return bool(response.success), str(response.message or '')

    @staticmethod
    def _parse_state(message: str) -> str:
        if not message:
            return ''
        for token in message.split(';'):
            token = token.strip()
            if token.startswith('state='):
                return token.split('=', 1)[1].strip()
        return ''

    @staticmethod
    def _config_timeout(timeout_sec: Optional[float], default: float) -> float:
        if timeout_sec is None:
            return max(0.1, float(default))
        return max(0.1, float(timeout_sec))


__all__ = [
    'DEFAULT_AMCL_POSE_TOPIC',
    'DEFAULT_LOCALIZE_SERVICE',
    'DEFAULT_STATE_SERVICE',
    'DEFAULT_POSE_FRESHNESS_SEC',
    'DEFAULT_POSE_XY_THRESHOLD',
    'DEFAULT_POSE_YAW_THRESHOLD',
    'LocalizationOutcome',
    'LocalizationReadiness',
    'LocalizationReadinessConfig',
]
