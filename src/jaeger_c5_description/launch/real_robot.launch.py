import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('jaeger_c5_description')
    urdf_file = os.path.join(pkg_share, 'urdf', 'jaeger_c5.urdf')

    with open(urdf_file, 'r') as f:
        robot_description = f.read()

    serial_port_arg = DeclareLaunchArgument(
        'serial_port',
        default_value='/dev/ttyUSB0',
        description='Puerto serial de la ESP32 (/dev/ttyUSB0 o /dev/ttyACM0)'
    )
    baud_rate_arg = DeclareLaunchArgument(
    'baud_rate',
    default_value='460800',
    description='Baudrate configurado en SystemConfig.cpp'
)

    return LaunchDescription([
        serial_port_arg,
        baud_rate_arg,
        Node(
            package='jaeger_c5_hardware',
            executable='serial_bridge',
            output='screen',
            parameters=[{
                'serial_port': LaunchConfiguration('serial_port'),
                'baud_rate': LaunchConfiguration('baud_rate'),
            }],
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_description}],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            output='screen',
        ),
    ])
