import os
import yaml
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import PushRosNamespace
from launch.actions import GroupAction
from launch.actions import DeclareLaunchArgument,ExecuteProcess,IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource

def generate_launch_description():

    # 机器人坐标frame
    base_frame = LaunchConfiguration('base_frame', default='base_footprint')
    odom_frame = LaunchConfiguration('odom_frame', default='odom')
    imu_frame  = LaunchConfiguration('imu_frame', default='imu_link')
    
    # 发布的话题    
    odom_topic = LaunchConfiguration('odom_topic', default='odom')
    imu_topic = LaunchConfiguration('imu_topic', default='imu')
    battery_topic = LaunchConfiguration('battery_topic', default='bat_vol')

    # 订阅的话题
    cmd_vel_topic = LaunchConfiguration('cmd_vel_topic', default='cmd_vel')

    # 机器人配置参数
    robot_port = LaunchConfiguration('robot_port', default='/dev/ttyACM0')
    robot_port_baud = LaunchConfiguration('robot_port_baud', default='230400')

    # 是否发布odom坐标
    pub_odom_tf = LaunchConfiguration('pub_odom_tf', default='true')

    # 获取路径
    #tarkbot_config = os.path.join(get_package_share_directory('tarkbot_robot'),'config','tarkbot_config.yaml')

    # 启动机器人底盘驱动节点
    tarkbot_robot_group = GroupAction([

        # 声明启动配置项参数
        DeclareLaunchArgument('base_frame',default_value=base_frame),
        DeclareLaunchArgument('odom_frame',default_value=odom_frame),
        DeclareLaunchArgument('imu_frame',default_value=imu_frame),
        DeclareLaunchArgument('odom_topic',default_value=odom_topic),
        DeclareLaunchArgument('imu_topic',default_value=imu_topic),
        DeclareLaunchArgument('battery_topic',default_value=battery_topic),
        DeclareLaunchArgument('cmd_vel_topic',default_value=cmd_vel_topic),
        DeclareLaunchArgument('robot_port',default_value=robot_port),
        DeclareLaunchArgument('robot_port_baud',default_value=robot_port_baud),
        DeclareLaunchArgument('pub_odom_tf',default_value=pub_odom_tf),

        # 启动机器人驱动节点
        Node(
            package= "tarkbot_robot",              
            executable= "tarkbot_robot",
            name= 'tarkbot_robot',
            parameters=[{'base_frame':base_frame,
                        'odom_frame': odom_frame,
                        'imu_frame': imu_frame,
                        'odom_topic': odom_topic,
                        'imu_topic': imu_topic,
                        'battery_topic': battery_topic,
                        'robot_port': robot_port,
                        'robot_port_baud': robot_port_baud,
                        'pub_odom_tf': pub_odom_tf}],           
            output= 'screen',)
    ])

    return LaunchDescription([
        tarkbot_robot_group,
    ])




