from os.path import join

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch.actions import ExecuteProcess

def generate_launch_description():
    params = join(
        get_package_share_directory('dvsense_ros2_publisher'), 'params', 'param.yaml'
    )

    dvsense_ros2_publisher_node = Node(
        package='dvsense_ros2_publisher',
        executable='dvsense_ros2_publisher_node',
        name='dvsense_ros2_publisher_node',
        output='screen',
        parameters=[params],
        arguments=['--ros-args', '--log-level', 'DEBUG']
    )


    return LaunchDescription([
        dvsense_ros2_publisher_node,
    ])