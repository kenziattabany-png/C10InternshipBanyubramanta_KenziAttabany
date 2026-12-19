import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def launch_setup(context, *args, **kwargs):
    pkg_share_path = get_package_share_directory('banyu_description')
    workspace_share_path = os.path.dirname(pkg_share_path)
    ros_gz_sim_share = get_package_share_directory('ros_gz_sim')

    world_path = context.launch_configurations['world']
    use_sim_time_val = context.launch_configurations['use_sim_time'].lower() == 'true'
    compressed_val = context.launch_configurations['compressed'].lower() == 'true'
    gui_val = context.launch_configurations['gui'].lower() == 'true'
    mission_val = context.launch_configurations['mission']
    target_wall_val = context.launch_configurations['target_wall']

    actions = []

    # Prepend workspace share path to GZ_SIM_RESOURCE_PATH
    gz_resource_path = os.environ.get('GZ_SIM_RESOURCE_PATH', '')
    if workspace_share_path not in gz_resource_path.split(':'):
        new_resource_path = f'{workspace_share_path}:{gz_resource_path}'.strip(':')
        actions.append(SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', new_resource_path))

    # Prepend ~/ardupilot_gazebo/build to GZ_SIM_SYSTEM_PLUGIN_PATH if present
    ardupilot_gazebo_path = os.path.expanduser('~/ardupilot_gazebo/build')
    gz_plugin_path = os.environ.get('GZ_SIM_SYSTEM_PLUGIN_PATH', '')
    if os.path.exists(ardupilot_gazebo_path) and ardupilot_gazebo_path not in gz_plugin_path.split(':'):
        new_plugin_path = f'{ardupilot_gazebo_path}:{gz_plugin_path}'.strip(':')
        actions.append(SetEnvironmentVariable('GZ_SIM_SYSTEM_PLUGIN_PATH', new_plugin_path))

    # Launch Gazebo Harmonic (headless server by default so only split-screen camera window opens)
    gz_flags = '-r' if gui_val else '-r -s --headless-rendering'
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_share, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': f'{gz_flags} {world_path}'}.items(),
    )
    actions.append(gz_sim)

    # ROS-Gazebo Bridge Node
    bridge_args = [
        '/camera_front/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
        '/camera_bottom/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
        '/camera_down/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
        '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
        '/world/kolam/dynamic_pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
        '/model/waduh/pose@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
        '/model/payload/pose@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
        '/model/drop_ball/pose@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
        '/model/target_ball/pose@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
        '/model/waduh/drop_ball_gate_cmd@std_msgs/msg/Float64]gz.msgs.Double',
        '/model/waduh/drop_ball_attach@std_msgs/msg/Empty]gz.msgs.Empty',
        '/model/waduh/drop_ball_detach@std_msgs/msg/Empty]gz.msgs.Empty',
        '/model/waduh/take_ball_left_cmd@std_msgs/msg/Float64]gz.msgs.Double',
        '/model/waduh/take_ball_right_cmd@std_msgs/msg/Float64]gz.msgs.Double',
        '/model/waduh/gripper_cmd@std_msgs/msg/Float64]gz.msgs.Double',
        '/model/waduh/take_ball_attach@std_msgs/msg/Empty]gz.msgs.Empty',
        '/model/waduh/take_ball_detach@std_msgs/msg/Empty]gz.msgs.Empty',
        '/model/waduh/payload_attach@std_msgs/msg/Empty]gz.msgs.Empty',
        '/model/waduh/payload_detach@std_msgs/msg/Empty]gz.msgs.Empty',
    ]

    actions.append(
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='ros_gz_bridge',
            arguments=bridge_args,
            remappings=[
                ('/camera_front/image_raw', '/front_camera/image_raw'),
                ('/camera_bottom/image_raw', '/bottom_camera/image_raw'),
                ('/camera_down/image_raw', '/down_camera/image_raw'),
                ('/world/kolam/dynamic_pose/info', '/gazebo/dynamic_pose/info'),
            ],
            parameters=[{'use_sim_time': use_sim_time_val}],
            output='screen',
        )
    )

    if compressed_val:
        for cam in ('front', 'bottom', 'down'):
            actions.append(
                Node(
                    package='image_transport',
                    executable='republish',
                    name=f'{cam}_camera_compressed',
                    arguments=['raw', 'compressed'],
                    remappings=[
                        ('in', f'/{cam}_camera/image_raw'),
                        ('out/compressed', f'/{cam}_camera/image_raw/compressed'),
                    ],
                    parameters=[{'use_sim_time': use_sim_time_val}],
                )
            )

    # Spawn Kolam KKI
    actions.append(
        Node(
            package='ros_gz_sim',
            executable='create',
            name='spawn_kolam',
            arguments=[
                '-world', 'kolam',
                '-file', os.path.join(pkg_share_path, 'urdf', 'kolam_kki.sdf'),
                '-name', 'kolam',
                '-x', '0', '-y', '0', '-z', '-0.9',
            ],
            output='screen',
        )
    )

    # Spawn 4 Pipa Hook & Label Dinding A, B, C, D
    pi = math.pi
    koor_pipa = [
        (2.45, 0.0, pi),
        (0.0, -2.45, pi / 2),
        (0.0, 2.45, -pi / 2),
        (-2.45, 0.0, 0),
    ]
    for i, (px, py, pyaw) in enumerate(koor_pipa):
        actions.append(
            Node(
                package='ros_gz_sim',
                executable='create',
                name=f'spawn_pipa_{i}',
                arguments=[
                    '-world', 'kolam',
                    '-file', os.path.join(pkg_share_path, 'urdf', 'comp_pipe.sdf'),
                    '-name', f'pipa_{i}',
                    '-x', str(px), '-y', str(py), '-z', '-0.45',
                    '-R', '0', '-P', '0', '-Y', str(pyaw),
                ],
            )
        )

    # Label huruf A, B, C, D di 4 dinding kolam (sedikit di samping pipa agar jelas terlihat)
    koor_label = [
        ('A', 2.49, 0.65, -0.35, pi),       # Tembok Timur (+X)
        ('B', 0.65, -2.49, -0.35, pi / 2),  # Tembok Selatan (-Y)
        ('C', -0.65, 2.49, -0.35, -pi / 2), # Tembok Utara (+Y)
        ('D', -2.49, -0.65, -0.35, 0.0),    # Tembok Barat (-X)
    ]
    for letter, lx, ly, lz, lyaw in koor_label:
        actions.append(
            Node(
                package='ros_gz_sim',
                executable='create',
                name=f'spawn_wall_label_{letter}',
                arguments=[
                    '-world', 'kolam',
                    '-file', os.path.join(pkg_share_path, 'urdf', f'wall_label_{letter}.sdf'),
                    '-name', f'wall_label_{letter}',
                    '-x', str(lx), '-y', str(ly), '-z', str(lz),
                    '-R', '0', '-P', '0', '-Y', str(lyaw),
                ],
            )
        )

    wall_configs = {
        'A': {
            'payload': {'x': 2.401810, 'y': 0.005785, 'z': -0.457689, 'R': -0.162566, 'P': -1.089390, 'Y': 3.111171},
            'rov': {'x': 2.15, 'y': 0.0, 'z': -0.12, 'R': 0.0, 'P': 0.0, 'Y': 0.0},
        },
        'B': {
            'payload': {'x': 0.005785, 'y': -2.401810, 'z': -0.457689, 'R': -0.162566, 'P': -1.089390, 'Y': 1.540375},
            'rov': {'x': 0.0, 'y': -2.15, 'z': -0.12, 'R': 0.0, 'P': 0.0, 'Y': -pi / 2},
        },
        'C': {
            'payload': {'x': -0.005785, 'y': 2.401810, 'z': -0.457689, 'R': -0.162566, 'P': -1.089390, 'Y': -1.601218},
            'rov': {'x': 0.0, 'y': 2.15, 'z': -0.12, 'R': 0.0, 'P': 0.0, 'Y': pi / 2},
        },
        'D': {
            'payload': {'x': -2.401810, 'y': -0.005785, 'z': -0.457689, 'R': -0.162566, 'P': -1.089390, 'Y': -0.030422},
            'rov': {'x': -2.15, 'y': 0.0, 'z': -0.12, 'R': 0.0, 'P': 0.0, 'Y': pi},
        },
    }

    if mission_val in ['5', 'autonomous', 'auto']:
        cfg = wall_configs[target_wall_val]
        payload_pose = dict(cfg['payload'])
        payload_pose['x'] = 0.0
        payload_pose['y'] = 0.0
        payload_args = [
            '-world', 'kolam',
            '-file', os.path.join(pkg_share_path, 'urdf', 'payload.sdf'),
            '-name', 'payload',
            '-x', str(payload_pose['x']), '-y', str(payload_pose['y']), '-z', str(payload_pose['z']),
            '-R', str(payload_pose['R']), '-P', str(payload_pose['P']), '-Y', str(payload_pose['Y']),
        ]
        rov_spawn_pose = cfg['rov']
        rov_args = [
            '-world', 'kolam',
            '-topic', 'robot_description',
            '-name', 'waduh',
            '-x', str(cfg['rov']['x']), '-y', str(cfg['rov']['y']), '-z', str(cfg['rov']['z']),
            '-R', str(cfg['rov']['R']), '-P', str(cfg['rov']['P']), '-Y', str(cfg['rov']['Y']),
        ]
    else:
        payload_pose = {'x': 0.0, 'y': 0.0, 'z': -0.95, 'Y': 0.0}
        payload_args = [
            '-world', 'kolam',
            '-file', os.path.join(pkg_share_path, 'urdf', 'payload.sdf'),
            '-name', 'payload',
            '-x', str(payload_pose['x']), '-y', str(payload_pose['y']), '-z', str(payload_pose['z']),
            '-P', '-1.57',
        ]
        rov_spawn_pose = {'x': 0.0, 'y': 0.0, 'z': -0.2, 'R': 0.0, 'P': 0.0, 'Y': 0.0}
        rov_args = [
            '-world', 'kolam',
            '-topic', 'robot_description',
            '-name', 'waduh',
            '-x', '0', '-y', '0', '-z', '-0.2',
            '-R', '0', '-P', '0', '-Y', '0',
        ]

    # Spawn Payload & Backdrop
    actions.append(
        Node(
            package='ros_gz_sim',
            executable='create',
            name='spawn_payload',
            arguments=payload_args,
        )
    )
    actions.append(
        Node(
            package='ros_gz_sim',
            executable='create',
            name='spawn_backdrop_hitam',
            arguments=[
                '-world', 'kolam',
                '-file', os.path.join(pkg_share_path, 'urdf', 'backdrop_hitam.sdf'),
                '-name', 'backdrop_hitam',
                '-x', str(payload_pose['x']), '-y', str(payload_pose['y']),
                '-z', str(float(payload_pose['z'])),
                '-R', '1.57', '-P', '0', '-Y', str(payload_pose['Y']),
            ],
        )
    )

    # Robot State Publisher & Spawn ROV (WADUH)
    urdf_xacro = Command(['xacro ', os.path.join(pkg_share_path, 'urdf', 'waduh.xacro')])
    actions.append(
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            parameters=[{'robot_description': ParameterValue(urdf_xacro, value_type=str)}],
        )
    )

    rov_spawn_node = Node(
        package='ros_gz_sim',
        executable='create',
        name='ROV_KKI',
        arguments=rov_args,
        output='screen',
    )
    actions.append(rov_spawn_node)

    # Detach payload 2s after ROV spawns so DetachableJoint is fully initialized first
    actions.append(
        RegisterEventHandler(
            OnProcessExit(
                target_action=rov_spawn_node,
                on_exit=[
                    TimerAction(
                        period=2.0,
                        actions=[
                            ExecuteProcess(
                                cmd=['gz', 'topic', '-t', '/model/waduh/payload_detach', '-m', 'gz.msgs.Empty', '-p', ' '],
                                name='gz_initial_payload_detach',
                                output='log',
                            )
                        ],
                    )
                ],
            )
        )
    )

    # Mechanism Controller Node (Drop Ball & Take Ball)
    actions.append(
        Node(
            package='banyu_description',
            executable='mechanism_controller.py',
            name='waduh_mechanism_controller',
            parameters=[{'use_sim_time': use_sim_time_val}],
            output='screen',
        )
    )

    # QR & Wall Object Detection + Matching Node (Front & Bottom Cameras)
    actions.append(
        Node(
            package='banyu_description',
            executable='qr_wall_detector.py',
            name='qr_wall_detector',
            parameters=[{'use_sim_time': use_sim_time_val}],
            output='screen',
        )
    )

    # Split-Screen Camera Viewer (Front | Bottom)
    actions.append(
        Node(
            package='banyu_description',
            executable='camera_split_view.py',
            name='camera_split_view',
            parameters=[{'use_sim_time': use_sim_time_val}],
            output='screen',
        )
    )

    # Separate Window Camera Viewer (3rd Camera - Downward)
    actions.append(
        Node(
            package='banyu_description',
            executable='camera_down_view.py',
            name='camera_down_view',
            parameters=[{'use_sim_time': use_sim_time_val}],
            output='screen',
        )
    )

    return actions


def generate_launch_description():
    pkg_share_path = get_package_share_directory('banyu_description')
    default_world = os.path.join(pkg_share_path, 'worlds', 'world.sdf')

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=default_world),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('compressed', default_value='true'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('mission', default_value='1', choices=['1', '5', 'autonomous']),
        DeclareLaunchArgument('target_wall', default_value='D', choices=['A', 'B', 'C', 'D']),
        OpaqueFunction(function=launch_setup),
    ])
