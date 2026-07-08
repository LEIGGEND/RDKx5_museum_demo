from museum_navigation_manager.semantic_map_markers_node import build_semantic_map_markers
from museum_pointing_selector.annotation_loader import load_annotations


def test_build_semantic_map_markers_contains_region_box_pose_and_label_markers():
    annotations = load_annotations(
    '/root/robot_ws/src/museum_pointing_selector/config/semantic_map_museum_map_v5.yaml'
    )

    marker_array = build_semantic_map_markers(annotations)

    assert marker_array.markers
    namespaces = {marker.ns for marker in marker_array.markers}
    assert 'semantic_region' in namespaces
    assert 'semantic_exhibit_box' in namespaces
    assert 'semantic_exhibit_position' in namespaces
    assert 'semantic_parking_pose' in namespaces
    assert 'semantic_label' in namespaces
