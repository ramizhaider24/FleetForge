import os
import subprocess
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _spawn(context, *args, **kwargs):
    share = get_package_share_directory('fleetforge_ros')
    robots = int(LaunchConfiguration('robots').perform(context))
    xacro_file = os.path.join(share, 'urdf', 'fleetbot.urdf.xacro')
    nodes = [
        Node(package='fleetforge_ros', executable='sim_bridge', name='sim_bridge', output='screen',
             parameters=[os.path.join(share, 'config', 'params.yaml'), {
                 'robots': robots,
                 'seed': int(LaunchConfiguration('seed').perform(context)),
                 'speed': float(LaunchConfiguration('speed').perform(context)),
                 'order_rate': float(LaunchConfiguration('order_rate').perform(context)),
                 'noise_level': LaunchConfiguration('noise_level').perform(context)}]),
        Node(package='fleetforge_ros', executable='marker_detector', name='marker_detector', output='screen'),
    ]
    for i in range(robots):
        urdf = subprocess.check_output(['xacro', xacro_file, f'prefix:=robot_{i}/']).decode()
        nodes.append(Node(package='robot_state_publisher', executable='robot_state_publisher', name=f'rsp_{i}',
                          namespace=f'robot_{i}', parameters=[{'robot_description': urdf}]))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robots', default_value='5'),
        DeclareLaunchArgument('seed', default_value='1'),
        DeclareLaunchArgument('speed', default_value='1.0'),
        DeclareLaunchArgument('order_rate', default_value='0.05'),
        DeclareLaunchArgument('noise_level', default_value='low'),
        OpaqueFunction(function=_spawn),
    ])
