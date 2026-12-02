import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    desc_share = get_package_share_directory('jaeger_c5_description')
    ctrl_share = get_package_share_directory('jaeger_c5_control')

    urdf_path = os.path.join(desc_share, 'urdf', 'jaeger_c5.urdf')
    rviz_path = os.path.join(desc_share, 'rviz', 'urdf.rviz')
    ik_params = os.path.join(ctrl_share, 'config', 'kinematics_params.yaml')

    with open(urdf_path, 'r') as f:
        robot_desc = f.read()

    return LaunchDescription([
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': robot_desc}],
            output='screen',
        ),
        Node(
            package='joint_state_publisher',
            executable='joint_state_publisher',
            parameters=[{'source_list': ['/joint_commands']}],
            output='screen',
        ),
        Node(
            package='jaeger_c5_control',
            executable='ik_node',
            parameters=[ik_params],
            output='screen',
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', rviz_path] if os.path.exists(rviz_path) else [],
            output='screen',
        ),
    ])
