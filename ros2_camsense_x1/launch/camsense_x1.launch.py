from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():

    # Lấy đường dẫn package
    pkg_path = get_package_share_directory('camsense_x1')

    # Đường dẫn file config
    config_file = os.path.join(
        pkg_path,
        'config',
        'config.yaml'
    )

    camsense_node = Node(
        package='camsense_x1',
        executable='camsense_x1_node',
        name='camsense_x1_node',
        output='screen',
        parameters=[config_file]
    )

    return LaunchDescription([
        camsense_node
    ])
