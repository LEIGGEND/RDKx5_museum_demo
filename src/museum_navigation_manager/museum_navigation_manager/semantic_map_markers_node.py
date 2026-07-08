from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable, Mapping, Sequence

import rclpy
from geometry_msgs.msg import Point
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from visualization_msgs.msg import Marker, MarkerArray

from museum_pointing_selector.annotation_loader import ExhibitAnnotation, load_annotations


DEFAULT_MARKER_TOPIC = '/museum_navigation/semantic_map_markers'
DEFAULT_PUBLISH_PERIOD_SEC = 5.0


@dataclass(frozen=True)
class RotatedBox:
    center_x: float
    center_y: float
    width: float
    height: float
    yaw: float


def _quaternion_from_yaw(yaw: float) -> tuple[float, float, float, float]:
    half = yaw / 2.0
    return (0.0, 0.0, math.sin(half), math.cos(half))


def _point(x: float, y: float, z: float = 0.0) -> Point:
    point = Point()
    point.x = float(x)
    point.y = float(y)
    point.z = float(z)
    return point


def _rotated_box_from_metadata(metadata: Mapping[str, object]) -> RotatedBox | None:
    exhibit_box = metadata.get('exhibit_box')
    if not isinstance(exhibit_box, Mapping):
        return None
    try:
        return RotatedBox(
            center_x=float(exhibit_box['center_x']),
            center_y=float(exhibit_box['center_y']),
            width=float(exhibit_box['width']),
            height=float(exhibit_box['height']),
            yaw=float(exhibit_box.get('yaw', 0.0) or 0.0),
        )
    except (KeyError, TypeError, ValueError):
        return None


def build_semantic_map_markers(annotations: Sequence[ExhibitAnnotation]) -> MarkerArray:
    marker_array = MarkerArray()
    marker_id = 0
    now = None

    def _base_marker(annotation: ExhibitAnnotation, namespace: str, marker_type: int) -> Marker:
        nonlocal marker_id, now
        marker = Marker()
        marker.header.frame_id = annotation.frame
        if now is not None:
            marker.header.stamp = now
        marker.ns = namespace
        marker.id = marker_id
        marker_id += 1
        marker.type = marker_type
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        return marker

    for annotation in annotations:
        if annotation.region is not None:
            marker = _base_marker(annotation, 'semantic_region', Marker.LINE_STRIP)
            marker.scale.x = 0.04
            marker.color.r = 0.12
            marker.color.g = 0.80
            marker.color.b = 0.95
            marker.color.a = 0.95
            region = annotation.region
            marker.points = [
                _point(region.x_min, region.y_min, 0.02),
                _point(region.x_max, region.y_min, 0.02),
                _point(region.x_max, region.y_max, 0.02),
                _point(region.x_min, region.y_max, 0.02),
                _point(region.x_min, region.y_min, 0.02),
            ]
            marker_array.markers.append(marker)

        exhibit_box = _rotated_box_from_metadata(annotation.metadata)
        if exhibit_box is not None:
            marker = _base_marker(annotation, 'semantic_exhibit_box', Marker.CUBE)
            marker.pose.position.x = exhibit_box.center_x
            marker.pose.position.y = exhibit_box.center_y
            marker.pose.position.z = 0.05
            _, _, marker.pose.orientation.z, marker.pose.orientation.w = _quaternion_from_yaw(exhibit_box.yaw)
            marker.scale.x = exhibit_box.width
            marker.scale.y = exhibit_box.height
            marker.scale.z = 0.08
            marker.color.r = 0.98
            marker.color.g = 0.67
            marker.color.b = 0.20
            marker.color.a = 0.35
            marker_array.markers.append(marker)

        exhibit_position = annotation.metadata.get('exhibit_position')
        if isinstance(exhibit_position, Mapping):
            try:
                marker = _base_marker(annotation, 'semantic_exhibit_position', Marker.SPHERE)
                marker.pose.position.x = float(exhibit_position['x'])
                marker.pose.position.y = float(exhibit_position['y'])
                marker.pose.position.z = 0.08
                marker.scale.x = 0.10
                marker.scale.y = 0.10
                marker.scale.z = 0.10
                marker.color.r = 0.95
                marker.color.g = 0.20
                marker.color.b = 0.25
                marker.color.a = 0.95
                marker_array.markers.append(marker)
            except (KeyError, TypeError, ValueError):
                pass

        if annotation.pose is not None:
            marker = _base_marker(annotation, 'semantic_parking_pose', Marker.ARROW)
            marker.pose.position.x = float(annotation.pose.x)
            marker.pose.position.y = float(annotation.pose.y)
            marker.pose.position.z = 0.10
            _, _, marker.pose.orientation.z, marker.pose.orientation.w = _quaternion_from_yaw(float(annotation.pose.yaw or 0.0))
            marker.scale.x = 0.45
            marker.scale.y = 0.08
            marker.scale.z = 0.08
            marker.color.r = 0.15
            marker.color.g = 0.95
            marker.color.b = 0.25
            marker.color.a = 0.95
            marker_array.markers.append(marker)

        label_marker = _base_marker(annotation, 'semantic_label', Marker.TEXT_VIEW_FACING)
        label_marker.pose.position.x = float(annotation.pose.x) if annotation.pose is not None else 0.0
        label_marker.pose.position.y = float(annotation.pose.y) if annotation.pose is not None else 0.0
        label_marker.pose.position.z = 0.40
        if annotation.region is not None and annotation.pose is None:
            label_marker.pose.position.x = (annotation.region.x_min + annotation.region.x_max) / 2.0
            label_marker.pose.position.y = (annotation.region.y_min + annotation.region.y_max) / 2.0
        label_marker.scale.z = 0.22
        label_marker.color.r = 1.0
        label_marker.color.g = 1.0
        label_marker.color.b = 1.0
        label_marker.color.a = 0.95
        label_marker.text = annotation.id
        marker_array.markers.append(label_marker)

    return marker_array


class SemanticMapMarkersNode(Node):
    def __init__(self) -> None:
        super().__init__('museum_semantic_map_markers')
        self.declare_parameter(
            'semantic_map_file',
            str(
                Path('/root/robot_ws/src/museum_pointing_selector/config/semantic_map_museum_map_v5.yaml')
            ),
        )
        self.declare_parameter('marker_topic', DEFAULT_MARKER_TOPIC)
        self.declare_parameter('publish_period_sec', DEFAULT_PUBLISH_PERIOD_SEC)

        self.semantic_map_file = str(self.get_parameter('semantic_map_file').value)
        self.marker_topic = str(self.get_parameter('marker_topic').value)
        self.publish_period_sec = max(0.5, float(self.get_parameter('publish_period_sec').value))

        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.marker_pub = self.create_publisher(MarkerArray, self.marker_topic, qos)
        self.annotations = load_annotations(self.semantic_map_file)
        self.create_timer(self.publish_period_sec, self._publish_markers)
        self._publish_markers()
        self.get_logger().info(
            f'museum_semantic_map_markers started: semantic_map={self.semantic_map_file}, topic={self.marker_topic}, exhibits={len(self.annotations)}'
        )

    def _publish_markers(self) -> None:
        marker_array = build_semantic_map_markers(self.annotations)
        stamp = self.get_clock().now().to_msg()
        for marker in marker_array.markers:
            marker.header.stamp = stamp
        self.marker_pub.publish(marker_array)


def main(args: Iterable[str] | None = None) -> None:
    rclpy.init(args=args)
    node = SemanticMapMarkersNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
