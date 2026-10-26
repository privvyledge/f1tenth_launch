"""
Forward the running stack to Rerun for live viewing on another computer.

Runs rerun_ros2_bridge with the streams in config/visualization/rerun_bridge.yaml.
Every stream is throttled, downscaled and JPEG-compressed on the robot before it
leaves. Colour and IR images are also republished on viz/<topic>/compressed so a
remote RViz can show the same reduced images (config/f1tenth.rviz).

rerun-sdk >= 0.24 requires numpy >= 2, which the robot image does not have, so the
node runs under a separate virtualenv's Python (`rerun_python`).

Examples:
    # stream to a relay on another machine (rerun --serve-web there)
    ros2 launch f1tenth_launch rerun_bridge.launch.py \
        connect_url:=rerun+http://192.168.2.13:9876/proxy

    # also keep a recording on the robot
    ros2 launch f1tenth_launch rerun_bridge.launch.py \
        connect_url:=rerun+http://192.168.2.13:9876/proxy save_path:=/mnt/shared_dir/rerun/run.rrd
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context, *args, **kwargs):
    f1tenth_launch_dir = get_package_share_directory('f1tenth_launch')
    config_file_path = os.path.join(f1tenth_launch_dir, 'config', 'visualization', 'rerun_bridge.yaml')

    namespace = LaunchConfiguration('namespace', default='')
    config_file = LaunchConfiguration('rerun_config_file', default=config_file_path)
    base_dir = LaunchConfiguration('rerun_base_dir', default=f1tenth_launch_dir)
    rerun_python = LaunchConfiguration(
        'rerun_python', default=os.environ.get('RERUN_PYTHON', '/mnt/shared_dir/rerun_venv/bin/python'))
    save_path = LaunchConfiguration('save_path', default='')
    connect_url = LaunchConfiguration('connect_url', default='')
    serve = LaunchConfiguration('serve', default='False')
    use_sim_time = LaunchConfiguration('use_sim_time', default='False')

    launch_args = [
        DeclareLaunchArgument('namespace', default_value=namespace,
                              description='Robot namespace; topics in the config are relative to it.'),
        DeclareLaunchArgument('rerun_config_file', default_value=config_file,
                              description='Stream list and layout for the bridge.'),
        DeclareLaunchArgument('rerun_base_dir', default_value=base_dir,
                              description='Directory that relative asset paths in the config resolve against.'),
        DeclareLaunchArgument('rerun_python', default_value=rerun_python,
                              description='Python with rerun-sdk installed (a numpy-2 virtualenv). '
                                          'Defaults to $RERUN_PYTHON when set.'),
        DeclareLaunchArgument('save_path', default_value=save_path,
                              description='Write an .rrd recording here. Empty = off.'),
        DeclareLaunchArgument('connect_url', default_value=connect_url,
                              description='Push to a Rerun gRPC server, e.g. rerun+http://<host>:9876/proxy. '
                                          'Empty = off.'),
        DeclareLaunchArgument('serve', default_value=serve,
                              description='Host the gRPC server and a web viewer on the robot itself.'),
        DeclareLaunchArgument('use_sim_time', default_value=use_sim_time,
                              description='Use simulation (bag) clock.'),
    ]

    bridge_node = Node(
        package='rerun_ros2_bridge',
        executable='bridge',
        name='rerun_bridge',
        namespace=namespace,
        output='screen',
        prefix=rerun_python.perform(context),
        parameters=[{
            'config_file': config_file,
            'base_dir': base_dir,
            'save_path': save_path,
            'connect_url': connect_url,
            'serve': serve.perform(context).lower() == 'true',
            'use_sim_time': use_sim_time.perform(context).lower() == 'true',
        }],
    )

    return launch_args + [bridge_node]


def generate_launch_description():
    return LaunchDescription([OpaqueFunction(function=launch_setup)])
