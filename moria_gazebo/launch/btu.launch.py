
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, RegisterEventHandler
from launch.event_handlers import OnProcessStart
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, FindExecutable, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.event_handlers import OnProcessExit
from launch.actions import AppendEnvironmentVariable

def generate_launch_description():
    pkg_share = os.path.join(get_package_share_directory('moria_gazebo'))
    launch_file_dir = os.path.join(pkg_share, 'launch')
    ros_gz_sim = get_package_share_directory('ros_gz_sim')
    rsp_file_dir = os.path.join(get_package_share_directory('moria_bringup'), 'launch')

    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    x_pose = LaunchConfiguration('x_pose', default='0.0')
    y_pose = LaunchConfiguration('y_pose', default='0.0')

    world = os.path.join(
        pkg_share,
        'worlds',
        'btu.world'
    )

    gzserver_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim, 'launch', 'gz_sim.launch.py')
            ),
        launch_arguments = {'gz_args': ['-r -s -v4 ', world], 'on_exit_shutdown': 'true'}.items()
    )

    gzclient_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments = {'gz_args': '-g -v4 '}.items()
    )

    robot_state_publisher_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(rsp_file_dir, 'state_publisher.launch.py')
        ),
        launch_arguments = {'use_sim_time': use_sim_time}.items()
    )

    spawn_moria_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(launch_file_dir, 'spawn_moria.launch.py')
        ),
        launch_arguments = {
            'x_pose': x_pose,
            'y_pose': y_pose
            }.items()
    )

    set_env_vars_resources = AppendEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH',
        os.path.join(pkg_share, 'models')
    )
    os.environ['GZ_SIM_RESOURCE_PATH'] = os.path.join(pkg_share, 'models') + ':' + os.getenv('GZ_SIM_RESOURCE_PATH', '')

    ld = LaunchDescription()

    ld.add_action(gzserver_cmd)
    ld.add_action(gzclient_cmd)
    ld.add_action(spawn_moria_cmd)
    ld.add_action(robot_state_publisher_cmd)
    ld.add_action(set_env_vars_resources)

    return ld
