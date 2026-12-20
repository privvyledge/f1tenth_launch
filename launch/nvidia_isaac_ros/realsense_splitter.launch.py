import os
from launch import LaunchDescription, LaunchContext
from launch_ros.actions import Node, ComposableNodeContainer, LoadComposableNodes, SetRemap, PushRosNamespace, \
    SetParametersFromFile, \
    SetParameter
from launch_ros.descriptions import ParameterFile, ComposableNode
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution, PythonExpression, \
    EnvironmentVariable
from launch_ros.substitutions import FindPackageShare
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, ExecuteProcess, TimerAction, GroupAction, \
    OpaqueFunction, SetEnvironmentVariable
from launch.conditions import IfCondition, UnlessCondition, LaunchConfigurationEquals, LaunchConfigurationNotEquals
from launch_xml.launch_description_sources import XMLLaunchDescriptionSource
from launch.launch_description_sources import PythonLaunchDescriptionSource, FrontendLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory


def launch_setup(context, *args, **kwargs):
    # Get package directories
    # realsense_config_dir = get_package_share_directory('nvblox_examples_bringup')  # todo: switch to my realsense config
    realsense_config_dir = get_package_share_directory('f1tenth_launch')

    # Setup default directories
    # realsense_config.yaml, realsense.yaml
    realsense_config_file_path = os.path.join(realsense_config_dir, 'config', 'sensors', 'realsense_config.yaml')

    # Setup launch configuration variables
    use_sim_time = LaunchConfiguration('use_sim_time', default=False)
    use_namespace = LaunchConfiguration('use_namespace', default=False)
    namespace = LaunchConfiguration('namespace', default='')
    camera_name = LaunchConfiguration('camera_name', default='camera')
    launch_realsense_driver = LaunchConfiguration('launch_realsense_driver', default=False)
    attach_to_shared_component_container = LaunchConfiguration('attach_to_shared_component_container',
                                                               default=False)
    component_container_name = LaunchConfiguration('component_container_name', default='realsense_container')
    intra_process_comms = LaunchConfiguration("intra_process_comms", default=True)
    realsense_config_file = LaunchConfiguration('realsense_config_file', default=realsense_config_file_path)
    # Relative to the camera namespace (e.g. 'depth/image_rect_raw'), or absolute.
    depth_topic = LaunchConfiguration('depth_topic', default='depth/image_rect_raw')
    input_qos = LaunchConfiguration('input_qos', default='SENSOR_DATA')
    # DEFAULT (reliable) reaches both best-effort subscribers (VSLAM, nvblox) and reliable ones
    # (depth_image_proc); SENSOR_DATA would leave the depth registration starved.
    output_qos = LaunchConfiguration('output_qos', default='DEFAULT')
    register_depth_to_color = LaunchConfiguration('register_depth_to_color', default='True')

    # Declare launch arguments
    use_sim_time_la = DeclareLaunchArgument(
            'use_sim_time', default_value=use_sim_time,
            description='Use simulation (Gazebo) clock if true')
    use_namespace_la = DeclareLaunchArgument(
            'use_namespace',
            default_value=use_namespace,
            description='Whether to apply a namespace to the entire the LIDAR launch.')
    namespace_la = DeclareLaunchArgument(
            'namespace', default_value=namespace,
            description='Namespace for the nodes')
    camera_name_launch_arg = DeclareLaunchArgument('camera_name', default_value=camera_name,
                                                description='The name of the camera node.')
    launch_realsense_driver_launch_arg = DeclareLaunchArgument('launch_realsense_driver',
                                                               default_value=launch_realsense_driver,
                                                               description="Whether or not to "
                                                                           "launch the Realsense Camera.")

    attach_to_shared_component_container_arg = DeclareLaunchArgument('attach_to_shared_component_container',
                                                                     default_value=attach_to_shared_component_container,
                                                                     description="Whether or not to join a container")

    component_container_name_arg = DeclareLaunchArgument('component_container_name',
                                                         default_value=component_container_name,
                                                         description="The name of the optional container to join")

    intra_process_comms_arg = DeclareLaunchArgument('intra_process_comms',
                                                    default_value=intra_process_comms,
                                                    description="Whether to launch "
                                                                "components with intra process communication.")

    realsense_config_file_arg = DeclareLaunchArgument('realsense_config_file', default_value=realsense_config_file,
                                                      description="Path to a config file")

    depth_topic_arg = DeclareLaunchArgument('depth_topic', default_value=depth_topic,
                                            description="The depth topic to remap.")

    input_qos_arg = DeclareLaunchArgument('input_qos', default_value=input_qos,
                                          description="The QoS of the realsense topic published by the driver.")

    output_qos_arg = DeclareLaunchArgument('output_qos', default_value=output_qos,
                                           description="The output QoS of the topics published by the "
                                                       "realsense splitter node.")

    register_depth_to_color_arg = DeclareLaunchArgument(
            'register_depth_to_color', default_value=register_depth_to_color,
            description='Also publish the emitter-on depth registered to the colour camera on '
                        '<camera>/realsense_splitter_node/output/depth_registered (for RGB-D RTABMap).')

    # Add launch arguments to a list
    launch_args = [
        register_depth_to_color_arg,
        use_sim_time_la,
        use_namespace_la,
        namespace_la,
        camera_name_launch_arg,
        launch_realsense_driver_launch_arg,
        attach_to_shared_component_container_arg,
        component_container_name_arg,
        intra_process_comms_arg,
        realsense_config_file_arg,
        depth_topic_arg,
        input_qos_arg,
        output_qos_arg
    ]

    camera_name_str = camera_name.perform(context)
    depth_topic_str = depth_topic.perform(context)
    namespace_str = namespace.perform(context)
    use_ns = use_namespace.perform(context).lower() == 'true' and namespace_str != ''
    attach = attach_to_shared_component_container.perform(context).lower() == 'true'
    register_depth = register_depth_to_color.perform(context).lower() == 'true'

    # The splitter lives in the camera's namespace (as in nvblox_examples_bringup), so its
    # private outputs land on <ns>/<camera>/realsense_splitter_node/output/{infra_1,infra_2,depth},
    # the topics mapping.launch.py and localization.launch.py subscribe to. Its input remaps are
    # therefore relative to the camera namespace: 'infra1/image_rect_raw', not 'camera/infra1/...'.
    # The namespace is spelled out rather than pushed, exactly like the camera node in
    # realsense_d435i.launch.py, so both resolve the same way wherever this file is included.
    node_namespace = '/'.join(p for p in [namespace_str if use_ns else '', camera_name_str] if p)

    # LoadComposableNodes resolves a relative container name from the root, not from a pushed
    # namespace, so the target must carry the robot namespace itself (same convention as
    # container_name_full in realsense_d435i.launch.py). When attaching, the caller passes the
    # container's full name.
    container_name_str = component_container_name.perform(context)
    if attach:
        target_container = container_name_str
    else:
        target_container = (namespace_str + '/' if use_ns else '') + container_name_str

    # Run nodes
    '''Create a container if not joining one for the realsense splitter'''
    realsense_splitter_container = Node(
            name=component_container_name,
            package='rclcpp_components',
            executable='component_container_mt',
            output='screen',
            condition=UnlessCondition(attach_to_shared_component_container)
    )

    realsense_splitter_component = ComposableNode(
            namespace=node_namespace,
            name='realsense_splitter_node',
            package='realsense_splitter',
            plugin='nvblox::RealsenseSplitterNode',
            parameters=[{
                'use_sim_time': use_sim_time,
                'input_qos': input_qos,
                'output_qos': output_qos,
            }],
            remappings=[
                ('input/infra_1', 'infra1/image_rect_raw'),
                ('input/infra_1_metadata', 'infra1/metadata'),
                ('input/infra_2', 'infra2/image_rect_raw'),
                ('input/infra_2_metadata', 'infra2/metadata'),
                ('input/depth', depth_topic_str),
                ('input/depth_metadata', 'depth/metadata'),
                ('input/pointcloud', 'depth/color/points'),
                ('input/pointcloud_metadata', 'depth/metadata'),
                ('/tf', 'tf'),
                ('/tf_static', 'tf_static')
            ]
    )

    # The splitter's depth is the raw depth stream (emitter-on frames only), not aligned to colour.
    # RGB-D consumers (RTABMap) need it registered into the colour camera; nvblox takes the raw
    # depth with depth/camera_info and does not need this. depth_image_proc subscribes RELIABLE,
    # so output_qos must not be SENSOR_DATA (best-effort) or this node silently receives nothing.
    depth_register_component = ComposableNode(
            namespace=node_namespace,
            name='splitter_depth_register',
            package='depth_image_proc',
            plugin='depth_image_proc::RegisterNode',
            parameters=[{'use_sim_time': use_sim_time}],
            remappings=[
                ('depth/image_rect', 'realsense_splitter_node/output/depth'),
                ('depth/camera_info', 'depth/camera_info'),
                ('rgb/camera_info', 'color/camera_info'),
                ('depth_registered/image_rect', 'realsense_splitter_node/output/depth_registered'),
                ('depth_registered/camera_info', 'realsense_splitter_node/output/depth_registered/camera_info'),
                ('/tf', 'tf'),
                ('/tf_static', 'tf_static')
            ]
    )

    realsense_driver_component = LoadComposableNodes(
            condition=IfCondition(launch_realsense_driver),
            target_container=target_container,
            composable_node_descriptions=[
                # Realsense Driver Node Factory
                ComposableNode(
                        namespace=namespace_str if use_ns else '',
                        name=camera_name_str if camera_name_str else None,
                        package='realsense2_camera',
                        plugin='realsense2_camera::RealSenseNodeFactory',
                        parameters=[realsense_config_file],  # todo: pass the input QoS
                        extra_arguments=[{'use_intra_process_comms': intra_process_comms}]
                )
            ]
    )

    load_composable_nodes = LoadComposableNodes(
            target_container=target_container,
            composable_node_descriptions=[realsense_splitter_component]
                                         + ([depth_register_component] if register_depth else [])
    )

    realsense_splitter_group = GroupAction(
            actions=[
                PushRosNamespace(
                        condition=IfCondition(use_namespace),
                        namespace=namespace
                ),
                realsense_splitter_container,
            ]
    )

    # Add launch arguments and nodes to the launch description
    ld = launch_args + [realsense_splitter_group, realsense_driver_component, load_composable_nodes]
    return ld


def generate_launch_description():
    return LaunchDescription(
            [
                SetEnvironmentVariable(name='RCUTILS_COLORIZED_OUTPUT', value='1'),
                OpaqueFunction(function=launch_setup)
            ]
    )
