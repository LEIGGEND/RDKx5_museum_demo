import json

from nav_msgs.msg import Odometry
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from std_msgs.msg import Float32, String

from museum_navigation_manager.debug_status_node import MuseumDebugStatus


class StubPublisher:
    def __init__(self) -> None:
        self.messages = []

    def publish(self, msg) -> None:
        self.messages.append(msg)


def test_debug_status_node_publishes_aggregated_json() -> None:
    rclpy.init()
    node = MuseumDebugStatus()
    stub = StubPublisher()
    summary_stub = StubPublisher()
    node.status_pub = stub
    node.debug_pose_summary_pub = summary_stub
    try:
        node._on_navigation_status(String(data=json.dumps({
            'active_exhibit_id': 'exhibit_001',
            'active_target_name': '越王勾践剑',
            'target_frame': 'map',
            'target_x': 1.5,
            'target_y': -0.5,
            'target_yaw': 0.3,
        })))
        node._on_status_summary(String(data='导航状态: MOVING / GUIDANCE'))
        node._on_tts(String(data='欢迎来到越王勾践剑展区'))
        node._on_asr(String(data='带我去后母戊鼎'))

        amcl = PoseWithCovarianceStamped()
        amcl.header.frame_id = 'map'
        amcl.pose.pose.position.x = 1.25
        amcl.pose.pose.position.y = -0.75
        amcl.pose.pose.orientation.w = 1.0
        amcl.pose.covariance[0] = 0.12
        amcl.pose.covariance[7] = 0.08
        amcl.pose.covariance[35] = 0.33
        node._on_amcl_pose(amcl)

        node._on_pointing_debug(String(data=json.dumps({'state': 'RESOLVED', 'candidate_exhibit_id': 'exhibit_002'})))

        twist = Twist()
        twist.linear.x = 0.2
        twist.angular.z = -0.1
        node._on_cmd_vel(twist)

        odom = Odometry()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_footprint'
        odom.pose.pose.position.x = 1.2
        odom.pose.pose.position.y = -0.7
        odom.pose.pose.orientation.w = 1.0
        odom.twist.twist.linear.x = 0.18
        odom.twist.twist.angular.z = -0.08
        node._on_odom(odom)
        node._on_battery(Float32(data=11.86))

        node._publish_status()

        assert stub.messages
        assert summary_stub.messages
        payload = json.loads(stub.messages[-1].data)
        summary_text = summary_stub.messages[-1].data
        assert payload['topics']['navigation_status']['value']['target_x'] == 1.5
        assert payload['topics']['navigation_status_summary']['value'] == '导航状态: MOVING / GUIDANCE'
        assert payload['topics']['tts_text']['value'] == '欢迎来到越王勾践剑展区'
        assert payload['topics']['asr_text']['value'] == '带我去后母戊鼎'
        assert payload['topics']['amcl_pose']['value']['frame_id'] == 'map'
        assert payload['topics']['amcl_pose']['value']['yaw'] == 0.0
        assert payload['topics']['museum_pointing_debug']['value']['candidate_exhibit_id'] == 'exhibit_002'
        assert payload['topics']['cmd_vel']['value']['linear_x'] == 0.2
        assert payload['topics']['odom']['value']['linear_x'] == 0.18
        assert payload['topics']['navigation_debug']['value']['dx'] == 0.25
        assert payload['topics']['navigation_debug']['value']['dy'] == 0.25
        assert payload['topics']['battery_voltage']['value'] == 11.86
        assert 'tgt=(1.500,-0.500,0.300)' in summary_text
        assert 'robot=(1.250,-0.750,0.000)' in summary_text
        assert 'd=(0.250,0.250,0.300)' in summary_text
        assert 'cmd=(0.200,0.000,-0.100)' in summary_text
        assert 'odom=(0.180,0.000,-0.080)' in summary_text
        assert payload['recent_audio']['tts']
        assert payload['recent_audio']['asr']
    finally:
        node.destroy_node()
        rclpy.shutdown()
