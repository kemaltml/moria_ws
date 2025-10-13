import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, Command, PythonExpression
from launch_ros.actions import Node

def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    urdf_name = 'moria_fixed.urdf.xacro'
    frame_prefix = LaunchConfiguration('frame_prefix', default='')

    urdf_file = os.path.join(get_package_share_directory('moria_description'), 'urdf', urdf_name)
    robot_description_config = Command(['xacro ', urdf_file])

    with open(urdf_file, 'r') as info:
        moria_description = info.read()

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use simulation (gazebo) clock if true'
        ),
        DeclareLaunchArgument(
            'frame_prefix',
            default_value='',
            description='Optional prefix applied to all frames (include trailing slash if desired)'
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                #'robot_description': robot_description_config,
                'robot_description': moria_description,
                'frame_prefix': PythonExpression(["'", frame_prefix, "/'"])
            }],
        ),
    ])
