"""Museum pointing selector ROS 2 node.

This module wires the pure-Python pointing pipeline into ROS 2:

  * subscribes to the reuse-first hand landmark detection topic,
  * extracts shoulder/elbow/wrist/hand joints,
  * computes a pointing ray in ``camera_link``,
  * lifts that ray into ``map`` using the live TF chain,
  * resolves the lifted ray against the semantic-map exhibit database,
  * publishes the intermediate ``PointingDebugState`` JSON payload on
    ``/museum_pointing/debug``,
  * gates stable candidates through :class:`StabilityGate` and forwards
    them to ``/sign`` as ``EXHIBIT:{id}``.

The periodic TF guard remains active: when ``map -> camera_link`` is
missing, the node publishes ``TF_FAILURE`` on the debug topic and keeps
``/sign`` silent.
"""

from __future__ import annotations

import math
import json
import struct
import time
from pathlib import Path
from typing import Optional, Sequence

from ai_msgs.msg import PerceptionTargets
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Point, TransformStamped
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from visualization_msgs.msg import Marker, MarkerArray

from std_msgs.msg import String as StringMsg

from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

from .annotation_loader import ExhibitAnnotation, load_annotations
from .depth_enrichment import (
    CameraIntrinsics,
    EnrichedKeypoint,
    raw_keypoints_with_depth,
    raw_keypoints_with_depth_details,
)
from .fusion import (
    DEFAULT_MAP_FRAME,
    Point3D,
    PreparedExhibitAnnotation,
    RankedExhibitCandidate,
    joints_from_perception_targets,
    prepare_annotations,
    resolve_prepared_ray,
    select_prepared_ray,
)
from .geometry import PointingRayCandidate, compute_pointing_ray
from .pointing_debug_state import (
    DEFAULT_DEBUG_TOPIC,
    DEFAULT_FRAME_ID,
    REASON_AMBIGUOUS_EXHIBIT_HIT,
    REASON_ARM_WITHDRAWN,
    REASON_NO_EXHIBIT_HIT,
    REASON_NO_JOINTS,
    REASON_RESOLVED,
    REASON_TF_UNAVAILABLE,
    PointingDebugState,
)
from .pointing_selection_state import PointingSelectionState, SelectionCandidate
from .stability_gate import StabilityGate
from .semantic_map_validator import SemanticMapError
from .tf_validation import TfStatus, validate_map_to_camera_link


# Default period for the periodic TF re-check timer.
# Plan task-9 only requires that the validator can be called on init
# and re-checked periodically; 2.0 s is a small, deterministic
# default that does not flood the debug topic.
DEFAULT_TF_RECHECK_PERIOD_SEC: float = 2.0
# Default per-call timeout. Matches the function default of 1.0 s
# so a missing transform is reported within roughly one re-check
# period plus the per-call timeout.
DEFAULT_TF_CHECK_TIMEOUT_SEC: float = 1.0
DEFAULT_TF_FAILURE_DEBOUNCE_COUNT: int = 2
DEFAULT_TF_RECENT_AVAILABLE_GRACE_SEC: float = 10.0
DEFAULT_PERCEPTION_ACTIVITY_GRACE_SEC: float = 3.0
DEFAULT_STABILITY_HOLD_WINDOW_SEC: float = 0.5
DEFAULT_STABILITY_MIN_CONFIDENCE: float = 0.7
DEFAULT_STABILITY_OSCILLATION_WINDOW: int = 5
DEFAULT_STABILITY_REARM_IDLE_SEC: float = 2.0
DEFAULT_DEBUG_MIN_PUBLISH_INTERVAL_SEC: float = 0.5
DEFAULT_WARNING_THROTTLE_SEC: float = 5.0
DEFAULT_SIGN_PREFIX: str = 'EXHIBIT:'
DEFAULT_DEBUG_MARKER_TOPIC: str = '/museum_pointing/debug_markers'
DEFAULT_SELECTION_TOPIC: str = '/museum_pointing/selection'
DEFAULT_DEBUG_RAY_LENGTH_M: float = 1.5
DEFAULT_DEBUG_RAY_LIFETIME_SEC: float = 1.5
DEFAULT_SELECTION_TOP_K: int = 3
DEFAULT_SELECTION_MIN_MARGIN: float = 0.08
DEFAULT_SELECTION_MIN_CONFIDENCE: float = 0.55
DEFAULT_DEPTH_SAMPLE_MIN_VALID: int = 2
DEFAULT_DEPTH_SAMPLE_MAX_SPREAD_M: float = 0.12


class _DepthGridRow:
    def __init__(self, grid: '_LazyDepthGrid', row_index: int) -> None:
        self._grid = grid
        self._row_index = row_index

    def __len__(self) -> int:
        return self._grid.width

    def __getitem__(self, index):
        if isinstance(index, slice):
            return [self[column] for column in range(*index.indices(self._grid.width))]
        return self._grid.value_at(int(index), self._row_index)


class _LazyDepthGrid:
    def __init__(
        self,
        *,
        width: int,
        height: int,
        step: int,
        encoding: str,
        data: bytes,
    ) -> None:
        self.width = width
        self.height = height
        self.step = step
        self.encoding = encoding
        self._data = data
        self._bytes_per_pixel = 4 if encoding == '32FC1' else 2

    def __len__(self) -> int:
        return self.height

    def __getitem__(self, index):
        if isinstance(index, slice):
            return [self[row] for row in range(*index.indices(self.height))]
        row_index = int(index)
        if row_index < 0:
            row_index += self.height
        if row_index < 0 or row_index >= self.height:
            raise IndexError(row_index)
        return _DepthGridRow(self, row_index)

    def value_at(self, x: int, y: int) -> float:
        if x < 0 or x >= self.width or y < 0 or y >= self.height:
            raise IndexError((x, y))
        offset = y * self.step + x * self._bytes_per_pixel
        if self.encoding == '32FC1':
            return float(struct.unpack_from('<f', self._data, offset)[0])
        return float(struct.unpack_from('<H', self._data, offset)[0]) / 1000.0


class _PerceptionFrameData:
    def __init__(
        self,
        *,
        raw_entries: list[tuple[str, tuple[float, float, float]]],
        depth_measurements: dict[str, EnrichedKeypoint],
        depth_entries: dict[str, tuple[float, float, float]],
        joints: dict,
        raw_joint_types: list[str],
        depth_joint_types: list[str],
    ) -> None:
        self.raw_entries = raw_entries
        self.depth_measurements = depth_measurements
        self.depth_entries = depth_entries
        self.joints = joints
        self.raw_joint_types = raw_joint_types
        self.depth_joint_types = depth_joint_types


class MuseumPointingSelector(Node):
    _BODY_KPS_INDEX_ALIASES: dict[str, tuple[int, ...]] = {
        'left_shoulder': (5,),
        'right_shoulder': (6,),
        'left_elbow': (7,),
        'right_elbow': (8,),
        'left_wrist': (9,),
        'right_wrist': (10,),
        'left_hand': (17, 9, 11),
        'right_hand': (18, 10, 12),
    }

    _HAND_KPS_FALLBACK_INDEX: int = 0
    _HAND_KPS_INDEX_ALIASES: dict[str, int] = {
        'hand': 0,
        'index_mcp': 5,
        'index_pip': 6,
        'index_tip': 8,
    }
    """Selector node with explicit TF-path validation and stable forwarding.

    Parameters
    ----------
    enable_pointing (bool):
        Master disable switch (plan guardrail). When false, the node
        must NOT forward anything to ``/sign``. The scaffold already
        never publishes to ``/sign``; the parameter is declared so
        Task 11 can read it without changing the launch surface.
    enable_camera_frame_tf (bool):
        Mirrors the ``enable_camera_frame_tf`` launch arg. Documented
        here for symmetry; the actual static_transform_publisher
        nodes are launched by ``museum_pointing_selector.launch.py``,
        not by this node.
    camera_frame (str):
        Destination frame for the TF check. Defaults to
        ``"camera_link"`` to match the plan contract.
    tf_recheck_period_sec (float):
        How often the periodic TF check runs. Clamped to a small
        positive minimum to avoid a hot loop on misconfiguration.
    tf_check_timeout_sec (float):
        Per-call timeout passed to
        :func:`validate_map_to_camera_link`. Must be > 0 to honour
        the "must NOT block longer than timeout_sec" contract.
    debug_topic (str):
        Topic the TF-failure debug state is published on. Mirrors
        the launch arg of the same name.
    sign_topic (str):
        Downstream exhibit-selection contract consumed by
        ``museum_guide``/``museum_ui``.
    """

    def __init__(self, *, parameter_overrides=None) -> None:
        super().__init__('museum_pointing_selector', parameter_overrides=parameter_overrides)

        # Master disable switch (plan guardrail).
        self.declare_parameter('enable_pointing', True)

        # Configuration / annotation files.
        self.declare_parameter('config_file', '')
        self.declare_parameter('semantic_map_file', '')

        # TF / frame.
        self.declare_parameter('camera_frame', 'camera_optical_frame')

        # TF prerequisite (plan task-9 launch arg, mirrored as a
        # ROS parameter for documentation + symmetry).
        self.declare_parameter('enable_camera_frame_tf', False)
        self.declare_parameter(
            'base_footprint_to_base_link_xyz', '0 0 0')
        self.declare_parameter(
            'base_footprint_to_base_link_ypr', '0 0 0')
        self.declare_parameter(
            'base_link_to_camera_link_xyz', '0 0 0.20')
        self.declare_parameter(
            'base_link_to_camera_link_ypr', '0 0 0')

        # TF re-check / timeout.
        self.declare_parameter(
            'tf_recheck_period_sec',
            float(DEFAULT_TF_RECHECK_PERIOD_SEC))
        self.declare_parameter(
            'tf_check_timeout_sec',
            float(DEFAULT_TF_CHECK_TIMEOUT_SEC))

        # Stereo input topics.
        self.declare_parameter('stereo_depth_topic',
                               '/StereoNetNode/stereonet_depth')
        self.declare_parameter('stereo_pointcloud_topic',
                               '/StereoNetNode/stereonet_pointcloud2')
        self.declare_parameter('stereo_left_image_topic',
                               '/StereoNetNode/rectify_left_image')
        self.declare_parameter('stereo_camera_info_topic',
                               '/StereoNetNode/rectify_left_image/camera_info')
        self.declare_parameter('stereo_depth_search_radius', 1)
        self.declare_parameter('stereo_depth_min_m', 0.05)
        self.declare_parameter('stereo_depth_max_m', 8.0)

        # Reuse-first detector input (TROS hand_lmk_detection chain).
        self.declare_parameter('perception_topic',
                               '/hobot_hand_lmk_detection')

        # Debug output (intermediate, before /sign).
        self.declare_parameter('debug_topic', DEFAULT_DEBUG_TOPIC)
        self.declare_parameter('debug_marker_topic', DEFAULT_DEBUG_MARKER_TOPIC)
        self.declare_parameter('selection_topic', DEFAULT_SELECTION_TOPIC)
        self.declare_parameter(
            'debug_min_publish_interval_sec',
            float(DEFAULT_DEBUG_MIN_PUBLISH_INTERVAL_SEC),
        )

        # Downstream /sign forwarding contract.
        self.declare_parameter('sign_topic', '/sign')
        self.declare_parameter('device_state_topic', '/museum_guide/device_state')
        self.declare_parameter(
            'stability_hold_window_sec',
            float(DEFAULT_STABILITY_HOLD_WINDOW_SEC),
        )
        self.declare_parameter(
            'stability_min_confidence',
            float(DEFAULT_STABILITY_MIN_CONFIDENCE),
        )
        self.declare_parameter(
            'stability_oscillation_window',
            int(DEFAULT_STABILITY_OSCILLATION_WINDOW),
        )
        self.declare_parameter(
            'stability_rearm_idle_sec',
            float(DEFAULT_STABILITY_REARM_IDLE_SEC),
        )
        self.declare_parameter('selection_top_k', int(DEFAULT_SELECTION_TOP_K))
        self.declare_parameter('selection_min_margin', float(DEFAULT_SELECTION_MIN_MARGIN))
        self.declare_parameter('selection_min_confidence', float(DEFAULT_SELECTION_MIN_CONFIDENCE))
        self.declare_parameter('stereo_depth_sample_min_valid', int(DEFAULT_DEPTH_SAMPLE_MIN_VALID))
        self.declare_parameter('stereo_depth_sample_max_spread_m', float(DEFAULT_DEPTH_SAMPLE_MAX_SPREAD_M))

        # ---- TF plumbing (plan task-9) ---------------------------------
        self._tf_buffer = Buffer()
        # spin_thread=False: the executor we attach to is the rclpy
        # one used by ``rclpy.spin`` in ``main``. Keeping the listener
        # in the same thread avoids a second executor that would
        # complicate the QA harness.
        self._tf_listener = TransformListener(self._tf_buffer, self)

        # ---- Debug publisher (plan task-9) -----------------------------
        # The TF-failure state is the only thing this scaffold
        # publishes. Once Task 7 lands, the same topic will also
        # carry CANDIDATE / NO_RESULT states; the dataclass schema
        # is shared with the harness script.
        debug_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self._debug_publisher = self.create_publisher(
            StringMsg, self.get_parameter('debug_topic').value, debug_qos)
        self._selection_publisher = self.create_publisher(
            StringMsg, self.get_parameter('selection_topic').value, debug_qos)
        self._sign_publisher = self.create_publisher(
            StringMsg, self.get_parameter('sign_topic').value, debug_qos)
        self._device_state_subscription = self.create_subscription(
            StringMsg,
            self.get_parameter('device_state_topic').value,
            self._on_device_state,
            debug_qos,
        )
        marker_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._debug_marker_publisher = self.create_publisher(
            MarkerArray,
            self.get_parameter('debug_marker_topic').value,
            marker_qos,
        )

        hold_window = self._coerce_positive_float(
            self.get_parameter('stability_hold_window_sec').value,
            default=DEFAULT_STABILITY_HOLD_WINDOW_SEC,
            minimum=0.01,
        )
        min_confidence = self._coerce_unit_interval_float(
            self.get_parameter('stability_min_confidence').value,
            default=DEFAULT_STABILITY_MIN_CONFIDENCE,
        )
        oscillation_window = self._coerce_positive_int(
            self.get_parameter('stability_oscillation_window').value,
            default=DEFAULT_STABILITY_OSCILLATION_WINDOW,
            minimum=1,
        )
        rearm_idle = self._coerce_positive_float(
            self.get_parameter('stability_rearm_idle_sec').value,
            default=DEFAULT_STABILITY_REARM_IDLE_SEC,
            minimum=0.01,
        )
        self._gate = StabilityGate(
            hold_window_sec=hold_window,
            min_confidence=min_confidence,
            oscillation_window=oscillation_window,
            rearm_idle_sec=rearm_idle,
        )
        self._stability_min_confidence = min_confidence
        self._annotations = self._load_annotations()
        self._prepared_annotations: tuple[PreparedExhibitAnnotation, ...] = ()
        self._prepared_annotations_source = None
        self._prepared_annotations_source_len = -1
        self._latest_depth_grid: Optional[Sequence[Sequence[float]]] = None
        self._latest_intrinsics: Optional[CameraIntrinsics] = None
        self._latest_joint_debug: dict[str, object] = {}
        self._camera_frame = str(self.get_parameter('camera_frame').value)
        self._enable_pointing = bool(self.get_parameter('enable_pointing').value)
        self._device_state = 'IDLE'
        self._device_state_valid = False
        self._stereo_depth_search_radius = self._coerce_positive_int(
            self.get_parameter('stereo_depth_search_radius').value,
            default=1,
            minimum=0,
        )
        self._stereo_depth_min_m = self._coerce_positive_float(
            self.get_parameter('stereo_depth_min_m').value,
            default=0.05,
            minimum=0.0,
        )
        self._stereo_depth_max_m = self._coerce_positive_float(
            self.get_parameter('stereo_depth_max_m').value,
            default=8.0,
            minimum=self._stereo_depth_min_m,
        )
        self._debug_min_publish_interval_sec = self._coerce_positive_float(
            self.get_parameter('debug_min_publish_interval_sec').value,
            default=DEFAULT_DEBUG_MIN_PUBLISH_INTERVAL_SEC,
            minimum=0.0,
        )
        self._selection_top_k = self._coerce_positive_int(
            self.get_parameter('selection_top_k').value,
            default=DEFAULT_SELECTION_TOP_K,
            minimum=1,
        )
        self._selection_min_margin = self._coerce_unit_interval_float(
            self.get_parameter('selection_min_margin').value,
            default=DEFAULT_SELECTION_MIN_MARGIN,
        )
        self._selection_min_confidence = self._coerce_unit_interval_float(
            self.get_parameter('selection_min_confidence').value,
            default=DEFAULT_SELECTION_MIN_CONFIDENCE,
        )
        self._depth_sample_min_valid = self._coerce_positive_int(
            self.get_parameter('stereo_depth_sample_min_valid').value,
            default=DEFAULT_DEPTH_SAMPLE_MIN_VALID,
            minimum=1,
        )
        self._depth_sample_max_spread_m = self._coerce_positive_float(
            self.get_parameter('stereo_depth_sample_max_spread_m').value,
            default=DEFAULT_DEPTH_SAMPLE_MAX_SPREAD_M,
            minimum=0.0,
        )
        self._last_debug_publish_time_sec: Optional[float] = None
        self._last_debug_publish_key: Optional[tuple[object, object, object]] = None
        self._warning_last_times: dict[str, float] = {}

        # ---- Periodic TF re-check timer --------------------------------
        recheck_period = self._coerce_positive_float(
            self.get_parameter('tf_recheck_period_sec').value,
            default=DEFAULT_TF_RECHECK_PERIOD_SEC,
            minimum=0.1,
        )
        self._tf_check_timeout = self._coerce_positive_float(
            self.get_parameter('tf_check_timeout_sec').value,
            default=DEFAULT_TF_CHECK_TIMEOUT_SEC,
            minimum=0.0,
        )
        self._last_tf_status: Optional[TfStatus] = None
        self._consecutive_tf_failures: int = 0
        self._last_tf_available_time_sec: Optional[float] = None
        self._last_perception_time_sec: Optional[float] = None
        self._tf_check_timer = self.create_timer(
            recheck_period, self._on_tf_check_timer)
        # Run one immediate check so the very first published state
        # is meaningful (and so the operator can see TF status
        # without waiting a full re-check period).
        self._on_tf_check_timer()

        self._perception_subscription = None
        self._depth_subscription = None
        self._camera_info_subscription = None
        if self._enable_pointing:
            self._perception_subscription = self.create_subscription(
                PerceptionTargets,
                self.get_parameter('perception_topic').value,
                self._on_perception,
                debug_qos,
            )
            self._depth_subscription = self.create_subscription(
                Image,
                self.get_parameter('stereo_depth_topic').value,
                self._on_depth_image,
                debug_qos,
            )
            self._camera_info_subscription = self.create_subscription(
                CameraInfo,
                self.get_parameter('stereo_camera_info_topic').value,
                self._on_camera_info,
                debug_qos,
            )

        self.get_logger().info(
            'museum_pointing_selector started '
            '(debug_topic=%s, selection_topic=%s, debug_marker_topic=%s, sign_topic=%s, '
            'camera_frame=%s, tf_recheck_period_sec=%.2f, '
            'tf_check_timeout_sec=%.2f, '
            'enable_camera_frame_tf=%s, enable_pointing=%s, '
            'device_state_topic=%s, annotations=%d)' % (
                self.get_parameter('debug_topic').value,
                self.get_parameter('selection_topic').value,
                self.get_parameter('debug_marker_topic').value,
                self.get_parameter('sign_topic').value,
                self._camera_frame,
                recheck_period,
                self._tf_check_timeout,
                self.get_parameter('enable_camera_frame_tf').value,
                self._enable_pointing,
                self.get_parameter('device_state_topic').value,
                len(self._annotations),
            )
        )

    def _on_device_state(self, msg: StringMsg) -> None:
        text = msg.data.strip()
        if not text:
            self._device_state = 'IDLE'
            self._device_state_valid = False
            return
        try:
            payload = json.loads(text)
        except json.JSONDecodeError:
            self._warn_throttled(
                'device_state_parse',
                'Failed to parse museum device state; suppressing /sign forwarding.',
            )
            self._device_state = 'IDLE'
            self._device_state_valid = False
            return
        if not isinstance(payload, dict):
            self._device_state = 'IDLE'
            self._device_state_valid = False
            return
        self._device_state = str(payload.get('state') or 'IDLE').upper()
        self._device_state_valid = True

    def _device_state_allows_sign(self) -> bool:
        return self._device_state_valid and self._device_state in {'IDLE', 'ARRIVED', 'SPEAKING'}

    # ------------------------------------------------------------------
    # Periodic TF re-check
    # ------------------------------------------------------------------

    def _on_tf_check_timer(self) -> None:
        """Run the TF check, log the result, and publish a debug state.

        Behaviour:

        * If the transform is available: log an INFO line at most
          once per state transition. Do NOT spam the debug topic -
          a stable ``map -> camera_link`` path is the boring case.
        * If the transform is missing: log a WARN line with the
          missing edge, and publish a ``PointingDebugState`` with
          ``state == TF_FAILURE`` on the debug topic. The selector
          MUST NOT publish to ``/sign`` while the chain is down.
        """
        target_frame = self._camera_frame
        status = validate_map_to_camera_link(
            self._tf_buffer,
            target_frame=target_frame,
            source_frame='map',
            timeout_sec=self._tf_check_timeout,
        )
        previous_available = (
            self._last_tf_status.available
            if self._last_tf_status is not None
            else None
        )
        self._last_tf_status = status

        if status.available:
            self._consecutive_tf_failures = 0
            self._last_tf_available_time_sec = self.get_clock().now().nanoseconds / 1_000_000_000.0
            if previous_available is False:
                self.get_logger().info(
                    'TF path map -> %s is now available; '
                    'pointing resolution can proceed.' % target_frame
                )
            return

        now_sec = self._now_sec()
        if self._last_tf_available_time_sec is not None:
            since_last_available = now_sec - self._last_tf_available_time_sec
            if since_last_available < DEFAULT_TF_RECENT_AVAILABLE_GRACE_SEC:
                self._warn_throttled(
                    'tf_recently_available',
                    'TF path %s is temporarily unavailable: missing=%s, last_error=%s. '
                    'Suppressing TF_FAILURE because the chain was available %.2fs ago.' % (
                        target_frame,
                        status.missing_edges,
                        status.last_error,
                        since_last_available,
                    )
                )
                return

        if self._last_perception_time_sec is not None:
            since_last_perception = now_sec - self._last_perception_time_sec
            if since_last_perception < DEFAULT_PERCEPTION_ACTIVITY_GRACE_SEC:
                self._warn_throttled(
                    'tf_active_perception',
                    'TF path %s is temporarily unavailable during active perception: missing=%s, '
                    'last_error=%s. Suppressing timer-driven TF_FAILURE because a perception '
                    'message arrived %.2fs ago.' % (
                        target_frame,
                        status.missing_edges,
                        status.last_error,
                        since_last_perception,
                    )
                )
                return

        self._consecutive_tf_failures += 1
        if previous_available is True and self._consecutive_tf_failures < DEFAULT_TF_FAILURE_DEBOUNCE_COUNT:
            self._warn_throttled(
                'tf_debounce_failure',
                'TF path %s is transiently unavailable: missing=%s, last_error=%s. '
                'Waiting for one more failed re-check before publishing TF_FAILURE.' % (
                    target_frame, status.missing_edges, status.last_error,
                )
            )
            return

        # Missing path: log + publish debug state.
        self._warn_throttled(
            'tf_unavailable',
            'TF path %s is unavailable: missing=%s, last_error=%s. '
            'Pointing resolution is withheld; the selector will NOT '
            'publish to /sign until the chain is wired.' % (
                target_frame, status.missing_edges, status.last_error,
            )
        )
        self._publish_debug_tf_failure(status, target_frame)

    def _publish_debug_tf_failure(
        self,
        status: TfStatus,
        target_frame: str,
    ) -> None:
        """Emit a ``TF_FAILURE`` debug payload on the debug topic.

        The payload is a :class:`PointingDebugState` serialised to
        JSON (matching the contract from plan task-7). The same
        topic is also used by Task 7 for ``CANDIDATE`` / ``NO_RESULT``
        states, so a downstream subscriber can switch on ``state``
        regardless of who produced the message.
        """
        self._clear_debug_markers()
        debug = PointingDebugState.tf_failure(
            reason=REASON_TF_UNAVAILABLE,
            frame_id=DEFAULT_FRAME_ID,
        )
        self._publish_debug_state(
            debug,
            payload_overrides={
                'missing_edges': list(status.missing_edges),
                'last_error': status.last_error,
                'camera_frame': target_frame,
            },
        )
        self._publish_selection_state(
            PointingSelectionState.tf_failure(
                reason=REASON_TF_UNAVAILABLE,
                frame_id=DEFAULT_FRAME_ID,
            )
        )

    def _publish_debug_state(
        self,
        debug: PointingDebugState,
        *,
        payload_overrides: Optional[dict] = None,
    ) -> None:
        msg = StringMsg()
        payload = debug.to_dict()
        if payload_overrides:
            payload.update(payload_overrides)
        publish_key = self._debug_publish_key(payload)
        now_sec = self._now_sec()
        if not self._should_publish_debug_state(now_sec, publish_key):
            return
        msg.data = json.dumps(payload, sort_keys=True, separators=(',', ':'))
        self._debug_publisher.publish(msg)
        self._last_debug_payload = payload
        self._last_debug_publish_time_sec = now_sec
        self._last_debug_publish_key = publish_key

    def _on_perception(self, msg: PerceptionTargets) -> None:
        if not self._enable_pointing:
            return

        self._last_perception_time_sec = self.get_clock().now().nanoseconds / 1_000_000_000.0

        frame_data = self._frame_data_from_perception(msg)
        self._latest_joint_debug = self._joint_debug_overrides(frame_data)
        joints = frame_data.joints
        ray = self._validated_metric_ray(compute_pointing_ray(joints))
        if not ray.is_accepted:
            fallback_joints = self._raw_entry_joints(frame_data.raw_entries)
            if fallback_joints != joints:
                joints = fallback_joints
                ray = self._validated_metric_ray(compute_pointing_ray(joints))
        if not ray.is_accepted:
            reason = self._infer_no_result_reason(msg, joints, observed_entries=bool(frame_data.raw_entries))
            self._publish_selection_state(
                PointingSelectionState.no_result(reason=reason, frame_id=DEFAULT_FRAME_ID)
            )
            self._publish_no_result(
                reason,
                gate_update=True,
                payload_overrides=self._latest_joint_debug,
            )
            return

        lifted_ray = self._lift_ray_to_map(ray, msg)
        if lifted_ray is None:
            return

        selection = select_prepared_ray(
            lifted_ray,
            self._prepared_annotations_for_map(),
            map_frame=DEFAULT_MAP_FRAME,
            top_k=self._selection_top_k,
        )
        if selection is None:
            self._publish_debug_ray_marker(lifted_ray, resolved=False)
            self._publish_selection_state(
                PointingSelectionState.no_result(reason=REASON_NO_EXHIBIT_HIT, frame_id=DEFAULT_FRAME_ID)
            )
            self._publish_no_result(REASON_NO_EXHIBIT_HIT, gate_update=True)
            return

        selection_candidates = self._selection_candidates(selection.candidates)
        body_confidence = max(0.0, min(1.0, ray.body_confidence))
        finger_confidence = max(0.0, min(1.0, ray.finger_confidence))
        depth_confidence = self._selection_depth_confidence(frame_data, ray)
        selection_confidence = self._selection_confidence(
            primary=selection.primary,
            ray=ray,
            depth_confidence=depth_confidence,
        )

        if len(selection.candidates) > 1 and selection.margin < self._selection_min_margin:
            if lifted_ray.origin_3d is None or lifted_ray.direction_3d is None:
                self._publish_selection_state(
                    PointingSelectionState.no_result(reason=REASON_NO_JOINTS, frame_id=DEFAULT_FRAME_ID)
                )
                self._publish_no_result(REASON_NO_JOINTS, gate_update=True)
                return
            ambiguous_state = PointingSelectionState.ambiguous(
                selected_exhibit_id=selection.primary.exhibit_id,
                confidence=selection_confidence,
                reason=REASON_AMBIGUOUS_EXHIBIT_HIT,
                margin=selection.margin,
                source=ray.source,
                fallback_used=ray.fallback_used,
                body_confidence=body_confidence,
                finger_confidence=finger_confidence,
                depth_confidence=depth_confidence,
                ray_origin_3d=lifted_ray.origin_3d,
                ray_direction_3d=lifted_ray.direction_3d,
                candidates=selection_candidates,
                frame_id=DEFAULT_MAP_FRAME,
            )
            self._publish_selection_state(ambiguous_state)
            self._publish_debug_ray_marker(lifted_ray, resolved=False)
            self._publish_no_result(
                REASON_AMBIGUOUS_EXHIBIT_HIT,
                gate_update=True,
                payload_overrides={
                    'candidate_margin': selection.margin,
                    'candidate_source': ray.source,
                    'body_confidence': body_confidence,
                    'finger_confidence': finger_confidence,
                    'depth_confidence': depth_confidence,
                    'selection_candidates': [candidate.to_dict() for candidate in selection_candidates],
                },
            )
            return

        self._publish_debug_ray_marker(lifted_ray, resolved=True)
        if lifted_ray.origin_3d is None or lifted_ray.direction_3d is None:
            self._publish_selection_state(
                PointingSelectionState.no_result(reason=REASON_NO_JOINTS, frame_id=DEFAULT_FRAME_ID)
            )
            self._publish_no_result(REASON_NO_JOINTS, gate_update=True)
            return

        debug = PointingDebugState.candidate(
            exhibit_id=selection.primary.exhibit_id,
            confidence=selection_confidence,
            reason=REASON_RESOLVED,
            ray_origin_3d=lifted_ray.origin_3d,
            ray_direction_3d=lifted_ray.direction_3d,
            frame_id=DEFAULT_MAP_FRAME,
        )
        self._publish_debug_state(
            debug,
            payload_overrides={
                'ray_distance': selection.primary.ray_distance,
                'candidate_margin': selection.margin,
                'candidate_source': ray.source,
                'body_confidence': body_confidence,
                'finger_confidence': finger_confidence,
                'depth_confidence': depth_confidence,
                'selection_candidates': [candidate.to_dict() for candidate in selection_candidates],
            },
        )
        stable_id = self._gate.update(debug)
        selection_state_factory = PointingSelectionState.confirmed if stable_id else PointingSelectionState.candidate
        self._publish_selection_state(
            selection_state_factory(
                selected_exhibit_id=selection.primary.exhibit_id,
                confidence=selection_confidence,
                reason=REASON_RESOLVED,
                margin=selection.margin,
                source=ray.source,
                fallback_used=ray.fallback_used,
                body_confidence=body_confidence,
                finger_confidence=finger_confidence,
                depth_confidence=depth_confidence,
                ray_origin_3d=lifted_ray.origin_3d,
                ray_direction_3d=lifted_ray.direction_3d,
                candidates=selection_candidates,
                frame_id=DEFAULT_MAP_FRAME,
            )
        )
        if stable_id:
            self._publish_sign(stable_id)

    def _joints_from_message(self, msg: PerceptionTargets) -> dict:
        return self._frame_data_from_perception(msg).joints

    def _frame_data_from_perception(self, msg: PerceptionTargets) -> _PerceptionFrameData:
        raw_entries = self._perception_targets_to_entries(msg)
        depth_measurements = self._depth_enriched_measurements(raw_entries)
        depth_entries = {
            name: measurement.point_3d
            for name, measurement in depth_measurements.items()
        }
        raw_joint_types = self._limited_sorted_names(name for name, _ in raw_entries)
        depth_joint_types = self._limited_sorted_names(depth_entries.keys())
        joints = self._joints_from_entries(
            raw_entries,
            depth_entries,
        )
        return _PerceptionFrameData(
            raw_entries=raw_entries,
            depth_measurements=depth_measurements,
            depth_entries=depth_entries,
            joints=joints,
            raw_joint_types=raw_joint_types,
            depth_joint_types=depth_joint_types,
        )

    def _raw_entry_joints(
        self,
        raw_entries: list[tuple[str, tuple[float, float, float]]],
    ) -> dict:
        return joints_from_perception_targets(
            raw_entries,
            frame_id=self._camera_frame,
        )

    def _joints_from_entries(
        self,
        raw_entries: list[tuple[str, tuple[float, float, float]]],
        depth_entries: dict[str, tuple[float, float, float]],
        *,
        raw_entry_joints: Optional[dict] = None,
    ) -> dict:
        if depth_entries:
            return joints_from_perception_targets(
                depth_entries,
                frame_id=self._camera_frame,
            )
        if raw_entry_joints is not None:
            return raw_entry_joints
        return self._raw_entry_joints(raw_entries)

    def _joint_debug_overrides(
        self,
        frame_data: _PerceptionFrameData,
    ) -> dict[str, object]:
        return {
            'raw_joint_entries': len(frame_data.raw_entries),
            'raw_joint_types': frame_data.raw_joint_types,
            'depth_joint_entries': len(frame_data.depth_entries),
            'depth_joint_types': frame_data.depth_joint_types,
            'has_depth_cache': self._latest_depth_grid is not None,
            'has_camera_info': self._latest_intrinsics is not None,
            'depth_valid_samples_min': min(
                (measurement.valid_samples for measurement in frame_data.depth_measurements.values()),
                default=0,
            ),
            'depth_spread_max_m': max(
                (measurement.spread_m for measurement in frame_data.depth_measurements.values()),
                default=0.0,
            ),
        }

    def _validated_metric_ray(self, ray: PointingRayCandidate) -> PointingRayCandidate:
        if not ray.is_accepted:
            return ray
        origin = ray.origin_3d
        if origin is None:
            return PointingRayCandidate()

        min_depth_m = self._stereo_depth_min_m
        max_depth_m = self._stereo_depth_max_m
        max_component_m = max(4.0, max_depth_m * 2.0)
        if (
            not all(math.isfinite(float(component)) for component in origin)
            or origin[2] < min_depth_m
            or origin[2] > max_component_m
            or abs(origin[0]) > max_component_m
            or abs(origin[1]) > max_component_m
        ):
            self._warn_throttled(
                'non_metric_ray',
                'Rejecting non-metric pointing ray in %s: origin=%r, fallback=%s' % (
                    self._camera_frame,
                    origin,
                    ray.fallback_used,
                )
            )
            return PointingRayCandidate()
        return ray

    def _depth_enriched_entries(
        self,
        raw_entries: list[tuple[str, tuple[float, float, float]]],
    ) -> dict[str, tuple[float, float, float]]:
        measurements = self._depth_enriched_measurements(raw_entries)
        return {
            key: measurement.point_3d
            for key, measurement in measurements.items()
        }

    def _depth_enriched_measurements(
        self,
        raw_entries: list[tuple[str, tuple[float, float, float]]],
    ) -> dict[str, EnrichedKeypoint]:
        if self._latest_intrinsics is None or self._latest_depth_grid is None:
            return {}
        measurements = raw_keypoints_with_depth_details(
            raw_entries,
            self._latest_depth_grid,
            self._latest_intrinsics,
            search_radius=self._stereo_depth_search_radius,
            min_depth_m=self._stereo_depth_min_m,
            max_depth_m=self._stereo_depth_max_m,
        )
        filtered: dict[str, EnrichedKeypoint] = {}
        for key, measurement in measurements.items():
            if measurement.valid_samples < self._depth_sample_min_valid:
                continue
            if measurement.spread_m > self._depth_sample_max_spread_m:
                continue
            filtered[key] = measurement
        return filtered

    def _on_depth_image(self, msg: Image) -> None:
        self._latest_depth_grid = self._depth_image_to_grid(msg)

    def _on_camera_info(self, msg: CameraInfo) -> None:
        self._latest_intrinsics = self._camera_info_to_intrinsics(msg)

    def _publish_no_result(
        self,
        reason: str,
        *,
        gate_update: bool,
        payload_overrides: Optional[dict[str, object]] = None,
        publish_selection: bool = False,
    ) -> None:
        debug = PointingDebugState.no_result(reason=reason, frame_id=DEFAULT_FRAME_ID)
        if payload_overrides is None and reason == REASON_NO_JOINTS:
            payload_overrides = self._latest_joint_debug
        self._publish_debug_state(debug, payload_overrides=payload_overrides)
        if publish_selection:
            self._publish_selection_state(
                PointingSelectionState.no_result(reason=reason, frame_id=DEFAULT_FRAME_ID)
            )
        if gate_update:
            self._gate.update(debug)

    def _publish_sign(self, exhibit_id: str) -> None:
        if not exhibit_id:
            return
        if not self._enable_pointing:
            return
        if not self._device_state_allows_sign():
            self._warn_throttled(
                'device_state_blocks_sign',
                f'Suppressing /sign for {exhibit_id}; device_state={self._device_state}',
            )
            return
        msg = StringMsg()
        msg.data = f'{DEFAULT_SIGN_PREFIX}{exhibit_id}'
        self._sign_publisher.publish(msg)

    def _publish_debug_ray_marker(
        self,
        ray: PointingRayCandidate,
        *,
        resolved: bool,
    ) -> None:
        if ray.origin_3d is None or ray.direction_3d is None:
            self._clear_debug_markers()
            return

        stamp = self.get_clock().now().to_msg()
        marker_array = MarkerArray()
        marker = Marker()
        marker.header.frame_id = DEFAULT_MAP_FRAME
        marker.header.stamp = stamp
        marker.ns = 'pointing_debug_ray'
        marker.id = 0
        marker.type = Marker.ARROW
        marker.action = Marker.ADD
        marker.scale.x = 0.04
        marker.scale.y = 0.08
        marker.scale.z = 0.14
        marker.lifetime.sec = int(DEFAULT_DEBUG_RAY_LIFETIME_SEC)
        marker.lifetime.nanosec = int(
            (DEFAULT_DEBUG_RAY_LIFETIME_SEC - int(DEFAULT_DEBUG_RAY_LIFETIME_SEC))
            * 1_000_000_000
        )
        marker.color.a = 0.95
        if resolved:
            marker.color.r = 0.15
            marker.color.g = 0.95
            marker.color.b = 0.25
        else:
            marker.color.r = 0.98
            marker.color.g = 0.67
            marker.color.b = 0.20

        start = Point()
        start.x = float(ray.origin_3d[0])
        start.y = float(ray.origin_3d[1])
        start.z = float(ray.origin_3d[2])
        end = Point()
        end.x = float(ray.origin_3d[0] + ray.direction_3d[0] * DEFAULT_DEBUG_RAY_LENGTH_M)
        end.y = float(ray.origin_3d[1] + ray.direction_3d[1] * DEFAULT_DEBUG_RAY_LENGTH_M)
        end.z = float(ray.origin_3d[2] + ray.direction_3d[2] * DEFAULT_DEBUG_RAY_LENGTH_M)
        marker.points = [start, end]
        marker_array.markers.append(marker)

        person = Marker()
        person.header.frame_id = DEFAULT_MAP_FRAME
        person.header.stamp = stamp
        person.ns = 'pointing_person_position'
        person.id = 0
        person.type = Marker.SPHERE
        person.action = Marker.ADD
        person.pose.position.x = float(ray.origin_3d[0])
        person.pose.position.y = float(ray.origin_3d[1])
        person.pose.position.z = 0.08
        person.pose.orientation.w = 1.0
        person.scale.x = 0.18
        person.scale.y = 0.18
        person.scale.z = 0.18
        person.color.r = 0.20
        person.color.g = 0.55
        person.color.b = 1.0
        person.color.a = 0.95
        person.lifetime.sec = marker.lifetime.sec
        person.lifetime.nanosec = marker.lifetime.nanosec
        marker_array.markers.append(person)

        label = Marker()
        label.header.frame_id = DEFAULT_MAP_FRAME
        label.header.stamp = stamp
        label.ns = 'pointing_person_label'
        label.id = 0
        label.type = Marker.TEXT_VIEW_FACING
        label.action = Marker.ADD
        label.pose.position.x = float(ray.origin_3d[0])
        label.pose.position.y = float(ray.origin_3d[1])
        label.pose.position.z = 0.45
        label.pose.orientation.w = 1.0
        label.scale.z = 0.18
        label.color.r = 1.0
        label.color.g = 1.0
        label.color.b = 1.0
        label.color.a = 0.95
        label.text = 'person'
        label.lifetime.sec = marker.lifetime.sec
        label.lifetime.nanosec = marker.lifetime.nanosec
        marker_array.markers.append(label)
        self._debug_marker_publisher.publish(marker_array)

    def _clear_debug_markers(self) -> None:
        stamp = self.get_clock().now().to_msg()
        marker_array = MarkerArray()
        for namespace in (
            'pointing_debug_ray',
            'pointing_person_position',
            'pointing_person_label',
        ):
            marker = Marker()
            marker.header.frame_id = DEFAULT_MAP_FRAME
            marker.header.stamp = stamp
            marker.ns = namespace
            marker.id = 0
            marker.action = Marker.DELETE
            marker_array.markers.append(marker)
        self._debug_marker_publisher.publish(marker_array)

    def _lift_ray_to_map(
        self,
        ray: PointingRayCandidate,
        msg: PerceptionTargets,
    ) -> Optional[PointingRayCandidate]:
        status = self._last_tf_status
        camera_frame = self._camera_frame
        if status is None or not status.available:
            self._publish_debug_tf_failure(
                status or TfStatus(False, [f'map -> {camera_frame}'], 'tf unavailable'),
                camera_frame,
            )
            self._gate.update(PointingDebugState.tf_failure(reason=REASON_TF_UNAVAILABLE))
            return None

        message_time = self._message_time(msg)
        try:
            transform = self._tf_buffer.lookup_transform(
                DEFAULT_MAP_FRAME,
                camera_frame,
                message_time,
            )
        except Exception as exc:  # noqa: BLE001
            if self._is_future_extrapolation(exc):
                try:
                    transform = self._tf_buffer.lookup_transform(
                        DEFAULT_MAP_FRAME,
                        camera_frame,
                        Time(),
                    )
                    self._warn_throttled(
                        'tf_future_extrapolation',
                        'TF lookup %s -> %s at message stamp failed with future extrapolation; '
                        'falling back to latest available transform for stationary demo: %r' % (
                            camera_frame,
                            DEFAULT_MAP_FRAME,
                            exc,
                        )
                    )
                except Exception as fallback_exc:  # noqa: BLE001
                    self._warn_throttled(
                        'tf_future_extrapolation_fallback_failed',
                        'TF lookup %s -> %s failed during pointing lift: %r; '
                        'fallback to latest transform also failed: %r' % (
                            camera_frame,
                            DEFAULT_MAP_FRAME,
                            exc,
                            fallback_exc,
                        )
                    )
                    self._publish_debug_tf_failure(
                        TfStatus(
                            available=False,
                            missing_edges=[f'{DEFAULT_MAP_FRAME} -> {camera_frame}'],
                            last_error=(
                                f'lookup_transform at message stamp raised: {exc!r}; '
                                f'latest fallback raised: {fallback_exc!r}'
                            ),
                        ),
                        camera_frame,
                    )
                    self._gate.update(PointingDebugState.tf_failure(reason=REASON_TF_UNAVAILABLE))
                    return None
            else:
                self._warn_throttled(
                    'tf_lookup_failed',
                    'TF lookup %s -> %s failed during pointing lift: %r' % (
                        camera_frame,
                        DEFAULT_MAP_FRAME,
                        exc,
                    )
                )
                self._publish_debug_tf_failure(
                    TfStatus(
                        available=False,
                        missing_edges=[f'{DEFAULT_MAP_FRAME} -> {camera_frame}'],
                        last_error=f'lookup_transform raised: {exc!r}',
                    ),
                    camera_frame,
                )
                self._gate.update(PointingDebugState.tf_failure(reason=REASON_TF_UNAVAILABLE))
                return None

        if ray.origin_3d is None or ray.direction_3d is None:
            return None
        lifted_origin = self._transform_point(transform, ray.origin_3d)
        lifted_direction = self._normalize_vector(
            self._rotate_vector(transform, ray.direction_3d)
        )
        if lifted_direction is None:
            self._publish_no_result(REASON_NO_JOINTS, gate_update=True)
            return None
        return PointingRayCandidate(
            origin_3d=lifted_origin,
            direction_3d=lifted_direction,
            confidence=ray.confidence,
            fallback_used=ray.fallback_used,
            source=ray.source,
            body_confidence=ray.body_confidence,
            finger_confidence=ray.finger_confidence,
        )

    @staticmethod
    def _is_future_extrapolation(exc: Exception) -> bool:
        message = str(exc).lower()
        return 'extrapolation' in message and 'future' in message

    def _load_annotations(self) -> list[ExhibitAnnotation]:
        semantic_map_path = str(self.get_parameter('semantic_map_file').value).strip()
        if not semantic_map_path:
            semantic_map_path = str(
                Path(get_package_share_directory('museum_pointing_selector'))
                / 'config'
                / 'semantic_map_museum_map_v5.yaml'
            )
            self.set_parameters([
                Parameter('semantic_map_file', Parameter.Type.STRING, semantic_map_path)
            ])
        try:
            return load_annotations(semantic_map_path)
        except (SemanticMapError, OSError) as exc:
            raise RuntimeError(
                f'failed to load semantic map from {semantic_map_path}: {exc}'
            ) from exc

    def _prepared_annotations_for_map(self) -> tuple[PreparedExhibitAnnotation, ...]:
        annotations = self._annotations
        if (
            annotations is not self._prepared_annotations_source
            or len(annotations) != self._prepared_annotations_source_len
        ):
            self._prepared_annotations = prepare_annotations(
                annotations,
                map_frame=DEFAULT_MAP_FRAME,
            )
            self._prepared_annotations_source = annotations
            self._prepared_annotations_source_len = len(annotations)
        return self._prepared_annotations

    def _message_time(self, msg: PerceptionTargets) -> Time:
        header = getattr(msg, 'header', None)
        stamp = getattr(header, 'stamp', None)
        sec = getattr(stamp, 'sec', 0)
        nanosec = getattr(stamp, 'nanosec', 0)
        try:
            sec_int = int(sec)
            nanosec_int = int(nanosec)
        except (TypeError, ValueError):
            return Time()
        if sec_int == 0 and nanosec_int == 0:
            return Time()
        return Time(seconds=sec_int, nanoseconds=nanosec_int)

    @staticmethod
    def _perception_targets_to_entries(msg: PerceptionTargets) -> list[tuple[str, tuple[float, float, float]]]:
        entries: list[tuple[str, tuple[float, float, float]]] = []
        for target in getattr(msg, 'targets', []):
            for point in getattr(target, 'points', []):
                point_type = getattr(point, 'type', None)
                point_value = getattr(point, 'point', None)
                if not isinstance(point_type, str) or point_value is None:
                    continue
                direct_point = MuseumPointingSelector._coerce_xyz_point(point_value)
                if direct_point is not None:
                    entries.append((point_type, direct_point))
                    continue

                nested_points = MuseumPointingSelector._coerce_xyz_point_sequence(point_value)
                if nested_points is None:
                    continue

                if point_type == 'body_kps':
                    entries.extend(MuseumPointingSelector._body_kps_entries(nested_points))
                    continue

                if point_type == 'hand_kps':
                    entries.extend(MuseumPointingSelector._hand_kps_entries(target, nested_points))
        return entries

    @staticmethod
    def _coerce_xyz_point(value: object) -> Optional[tuple[float, float, float]]:
        x = getattr(value, 'x', None)
        y = getattr(value, 'y', None)
        z = getattr(value, 'z', None)
        if None in (x, y, z):
            return None
        return (float(x), float(y), float(z))

    @staticmethod
    def _coerce_xyz_point_sequence(value: object) -> Optional[list[tuple[float, float, float]]]:
        try:
            iterator = iter(value)
        except TypeError:
            return None
        points: list[tuple[float, float, float]] = []
        for item in iterator:
            point = MuseumPointingSelector._coerce_xyz_point(item)
            if point is None:
                return None
            points.append(point)
        return points or None

    @classmethod
    def _body_kps_entries(
        cls,
        points: list[tuple[float, float, float]],
    ) -> list[tuple[str, tuple[float, float, float]]]:
        entries: list[tuple[str, tuple[float, float, float]]] = []
        for point_type, aliases in cls._BODY_KPS_INDEX_ALIASES.items():
            for index in aliases:
                if 0 <= index < len(points):
                    entries.append((point_type, points[index]))
                    break
        return entries

    @classmethod
    def _hand_kps_entries(
        cls,
        target,
        points: list[tuple[float, float, float]],
    ) -> list[tuple[str, tuple[float, float, float]]]:
        hand_side = cls._infer_hand_side_from_target(target)
        if hand_side is None:
            return []
        entries: list[tuple[str, tuple[float, float, float]]] = []
        for suffix, index in cls._HAND_KPS_INDEX_ALIASES.items():
            if 0 <= index < len(points):
                entries.append((f'{hand_side}_{suffix}', points[index]))
        return entries

    @staticmethod
    def _infer_hand_side_from_target(target) -> Optional[str]:
        rois = getattr(target, 'rois', [])
        best_hand_roi = None
        best_area = -1
        body_roi = None
        for roi in rois:
            roi_type = str(getattr(roi, 'type', '')).lower()
            rect = getattr(roi, 'rect', None)
            width = int(getattr(rect, 'width', 0) or 0)
            height = int(getattr(rect, 'height', 0) or 0)
            area = width * height
            if roi_type == 'hand' and area > best_area:
                best_hand_roi = rect
                best_area = area
            elif roi_type == 'body':
                body_roi = rect
        if best_hand_roi is None or body_roi is None:
            return None
        hand_center_x = float(getattr(best_hand_roi, 'x_offset', 0)) + float(getattr(best_hand_roi, 'width', 0)) / 2.0
        body_center_x = float(getattr(body_roi, 'x_offset', 0)) + float(getattr(body_roi, 'width', 0)) / 2.0
        return 'left' if hand_center_x <= body_center_x else 'right'

    @staticmethod
    def _infer_no_result_reason(
        msg: PerceptionTargets,
        joints: dict,
        *,
        observed_entries: bool = False,
    ) -> str:
        if not getattr(msg, 'targets', []):
            return REASON_ARM_WITHDRAWN
        if all(joints.get(key) is None for key in ('shoulder', 'elbow', 'wrist', 'hand')):
            return REASON_NO_JOINTS if observed_entries else REASON_ARM_WITHDRAWN
        return REASON_NO_JOINTS

    @staticmethod
    def _camera_info_to_intrinsics(msg: CameraInfo) -> Optional[CameraIntrinsics]:
        matrix = list(getattr(msg, 'k', []))
        if len(matrix) < 9:
            return None
        fx = float(matrix[0])
        fy = float(matrix[4])
        cx = float(matrix[2])
        cy = float(matrix[5])
        if not all(math.isfinite(value) and value > 0.0 for value in (fx, fy)):
            return None
        if not all(math.isfinite(value) for value in (cx, cy)):
            return None
        return CameraIntrinsics(fx=fx, fy=fy, cx=cx, cy=cy)

    @staticmethod
    def _depth_image_to_grid(msg: Image) -> Optional[Sequence[Sequence[float]]]:
        width = int(getattr(msg, 'width', 0))
        height = int(getattr(msg, 'height', 0))
        encoding = str(getattr(msg, 'encoding', '')).upper()
        if width <= 0 or height <= 0:
            return None
        data = bytes(getattr(msg, 'data', b''))
        if encoding == '32FC1':
            bytes_per_pixel = 4
            default_step = width * bytes_per_pixel
            step = int(getattr(msg, 'step', 0)) or default_step
            expected = step * height
            if len(data) < expected:
                return None
            return _LazyDepthGrid(
                width=width,
                height=height,
                step=step,
                encoding=encoding,
                data=data[:expected],
            )
        if encoding in ('16UC1', 'MONO16'):
            bytes_per_pixel = 2
            default_step = width * bytes_per_pixel
            step = int(getattr(msg, 'step', 0)) or default_step
            expected = step * height
            if len(data) < expected:
                return None
            return _LazyDepthGrid(
                width=width,
                height=height,
                step=step,
                encoding=encoding,
                data=data[:expected],
            )
        return None

    @staticmethod
    def _transform_point(transform: TransformStamped, point: Point3D) -> Point3D:
        rotated = MuseumPointingSelector._rotate_with_quaternion(
            transform.transform.rotation,
            point,
        )
        translation = transform.transform.translation
        return (
            rotated[0] + float(translation.x),
            rotated[1] + float(translation.y),
            rotated[2] + float(translation.z),
        )

    @staticmethod
    def _rotate_vector(transform: TransformStamped, vector: Point3D) -> Point3D:
        return MuseumPointingSelector._rotate_with_quaternion(
            transform.transform.rotation,
            vector,
        )

    @staticmethod
    def _rotate_with_quaternion(rotation, vector: Point3D) -> Point3D:
        x = float(rotation.x)
        y = float(rotation.y)
        z = float(rotation.z)
        w = float(rotation.w)
        vx, vy, vz = vector
        tx = 2.0 * (y * vz - z * vy)
        ty = 2.0 * (z * vx - x * vz)
        tz = 2.0 * (x * vy - y * vx)
        return (
            vx + w * tx + (y * tz - z * ty),
            vy + w * ty + (z * tx - x * tz),
            vz + w * tz + (x * ty - y * tx),
        )

    @staticmethod
    def _normalize_vector(vector: Point3D) -> Optional[Point3D]:
        norm = math.sqrt(sum(component * component for component in vector))
        if not math.isfinite(norm) or norm <= 1e-9:
            return None
        return tuple(component / norm for component in vector)

    # ------------------------------------------------------------------
    # Helpers
    # ------------------------------------------------------------------

    @staticmethod
    def _coerce_positive_float(
        raw: object,
        default: float,
        minimum: float,
    ) -> float:
        """Coerce a parameter value to a finite float >= ``minimum``.

        Robust against the parameter system handing us a string, an
        int, a None, or a non-finite float. The fallback is
        ``default``; the lower bound is ``minimum`` (exclusive on
        Python's ``max`` semantics, but we only need "strictly
        positive-ish" - ``0.1`` and up is fine).
        """
        try:
            value = float(raw)  # type: ignore[arg-type]
        except (TypeError, ValueError):
            return default
        if value != value:  # NaN
            return default
        if value < minimum:
            return minimum
        return value

    @staticmethod
    def _coerce_unit_interval_float(raw: object, default: float) -> float:
        try:
            value = float(raw)
        except (TypeError, ValueError):
            return default
        if value != value:
            return default
        return max(0.0, min(1.0, value))

    @staticmethod
    def _coerce_positive_int(raw: object, default: int, minimum: int) -> int:
        try:
            value = int(raw)
        except (TypeError, ValueError):
            return default
        if value < minimum:
            return minimum
        return value

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds / 1_000_000_000.0

    def _warn_throttled(
        self,
        key: str,
        message: str,
        *,
        min_interval_sec: float = DEFAULT_WARNING_THROTTLE_SEC,
    ) -> None:
        now_monotonic = time.monotonic()
        last_time = self._warning_last_times.get(key)
        if last_time is not None and (now_monotonic - last_time) < min_interval_sec:
            return
        self._warning_last_times[key] = now_monotonic
        self.get_logger().warn(message)

    @staticmethod
    def _limited_sorted_names(names, limit: int = 12) -> list[str]:
        unique_names = {name for name in names if isinstance(name, str)}
        if not unique_names:
            return []
        return sorted(unique_names)[:limit]

    @staticmethod
    def _debug_publish_key(payload: dict[str, object]) -> tuple[object, object, object]:
        return (
            payload.get('state'),
            payload.get('reason'),
            payload.get('exhibit_id'),
        )

    def _should_publish_debug_state(
        self,
        now_sec: float,
        publish_key: tuple[object, object, object],
    ) -> bool:
        if self._last_debug_publish_time_sec is None or self._last_debug_publish_key is None:
            return True
        if publish_key != self._last_debug_publish_key:
            return True
        if self._debug_min_publish_interval_sec <= 0.0:
            return True
        return (now_sec - self._last_debug_publish_time_sec) >= self._debug_min_publish_interval_sec

    def _publish_selection_state(self, selection: PointingSelectionState) -> None:
        msg = StringMsg()
        msg.data = selection.to_json()
        self._selection_publisher.publish(msg)
        self._last_selection_payload = selection.to_dict()

    @staticmethod
    def _selection_candidates(
        ranked_candidates: Sequence[RankedExhibitCandidate],
    ) -> list[SelectionCandidate]:
        return [
            SelectionCandidate(
                exhibit_id=candidate.exhibit_id,
                score=candidate.score,
                ray_distance=candidate.ray_distance,
                lateral_distance=candidate.lateral_distance,
                alignment=candidate.alignment,
                hit_type=candidate.hit_type,
            )
            for candidate in ranked_candidates
        ]

    def _selection_depth_confidence(
        self,
        frame_data: _PerceptionFrameData,
        ray: PointingRayCandidate,
    ) -> float:
        measurements = frame_data.depth_measurements
        if not measurements:
            return 0.55 if ray.is_accepted else 0.0
        preferred_keys = (
            'left_shoulder',
            'right_shoulder',
            'left_elbow',
            'right_elbow',
            'left_wrist',
            'right_wrist',
            'left_hand',
            'right_hand',
            'left_index_mcp',
            'right_index_mcp',
            'left_index_tip',
            'right_index_tip',
        )
        confidences = [
            measurement.depth_confidence
            for key, measurement in measurements.items()
            if key in preferred_keys
        ]
        if not confidences:
            confidences = [measurement.depth_confidence for measurement in measurements.values()]
        return max(0.0, min(1.0, sum(confidences) / max(len(confidences), 1)))

    def _selection_confidence(
        self,
        *,
        primary: RankedExhibitCandidate,
        ray: PointingRayCandidate,
        depth_confidence: float,
    ) -> float:
        base_score = primary.score
        body_confidence = max(0.0, min(1.0, ray.body_confidence or ray.confidence))
        finger_confidence = max(0.0, min(1.0, ray.finger_confidence))
        confidence = (
            base_score * 0.60
            + depth_confidence * 0.20
            + body_confidence * 0.15
            + finger_confidence * 0.05
        )
        return max(0.0, min(1.0, confidence))

    # ------------------------------------------------------------------
    # Test/introspection hooks
    # ------------------------------------------------------------------

    @property
    def last_tf_status(self) -> Optional[TfStatus]:
        """Return the most recent :class:`TfStatus` (or ``None``)."""
        return self._last_tf_status

    @property
    def last_debug_payload(self) -> Optional[dict]:
        """Return the structured payload of the last published debug state."""
        return getattr(self, '_last_debug_payload', None)

    @property
    def last_selection_payload(self) -> Optional[dict]:
        return getattr(self, '_last_selection_payload', None)


def main(args=None):
    rclpy.init(args=args)
    node = MuseumPointingSelector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
