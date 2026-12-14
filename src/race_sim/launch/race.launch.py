"""Launch Gazebo Harmonic race track, bridge topics, spawn 3 cars, and start race nodes."""

import os
import random
import subprocess
from typing import Any, List, Tuple

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext, LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    TimerAction,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


def _launch_setup(context: LaunchContext, *args: Any, **kwargs: Any) -> List[Any]:
    pkg_race_sim = get_package_share_directory('race_sim')
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')

    config_path = os.path.join(pkg_race_sim, 'config', 'race.yaml')
    world_path = os.path.join(pkg_race_sim, 'worlds', 'race_track.sdf')
    xacro_path = os.path.join(pkg_race_sim, 'models', 'car.sdf.xacro')

    with open(config_path, 'r', encoding='utf-8') as f:
        cfg = yaml.safe_load(f)

    race_cfg = cfg.get('race', {})
    track_cfg = cfg.get('track', {})
    cars_cfg = cfg.get('cars', [])

    gui_str = LaunchConfiguration('gui').perform(context).lower()
    laps_str = LaunchConfiguration('laps').perform(context)
    delay_str = LaunchConfiguration('auto_start_delay').perform(context)

    total_laps = int(laps_str) if laps_str else int(race_cfg.get('total_laps', 1))
    auto_start_delay = (
        float(delay_str) if delay_str else float(race_cfg.get('auto_start_delay', 5.0))
    )
    race_timeout = float(race_cfg.get('race_timeout', 180.0))
    player_max_speed = float(race_cfg.get('player_max_speed', 2.5))

    half_x = float(track_cfg.get('half_x', 7.5))
    half_y = float(track_cfg.get('half_y', 4.0))
    waypoint_spacing = float(track_cfg.get('waypoint_spacing', 0.5))

    gz_args = f'-r {world_path}' if gui_str in ('true', '1', 'yes') else f'-r -s {world_path}'

    actions: List[Any] = []

    # 1. Start Gazebo Harmonic
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': gz_args, 'on_exit_shutdown': 'true'}.items(),
    )
    actions.append(gz_sim)

    # 2. Bridge /clock and /world_poses + per-car cmd_vel and odom
    bridge_args = [
        '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
        '/keyboard/keypress@std_msgs/msg/Int32[gz.msgs.Int32',
    ]
    car_names: List[str] = []
    pose_remappings: List[Tuple[str, str]] = []

    spawn_actions: List[Any] = []
    ai_nodes: List[Any] = []

    for car in cars_cfg:
        name = str(car['name'])
        car_names.append(name)
        pose_topic = f'/model/{name}/pose'
        bridge_args.append(f'{pose_topic}@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V')
        pose_remappings.append((pose_topic, '/world_poses'))
        role = str(car.get('role', 'ai'))
        color = car.get('color', [0.8, 0.2, 0.2])
        spawn = car.get('spawn', [-1.0, -4.0, 0.0])

        # Expand xacro to SDF XML string
        sdf_xml = subprocess.check_output(
            [
                'xacro',
                xacro_path,
                f'name:={name}',
                f'r:={color[0]}',
                f'g:={color[1]}',
                f'b:={color[2]}',
            ],
            text=True,
        )

        spawn_node = Node(
            package='ros_gz_sim',
            executable='create',
            name=f'spawn_{name}',
            output='log',
            arguments=[
                '-world', 'race_track',
                '-string', sdf_xml,
                '-name', name,
                '-x', str(spawn[0]),
                '-y', str(spawn[1]),
                '-z', '0.01',
                '-Y', str(spawn[2]),
            ],
        )
        spawn_actions.append(spawn_node)

        bridge_args.append(f'/{name}/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist')
        bridge_args.append(f'/{name}/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry')

        if role == 'ai':
            default_speed = float(car.get('speed', 1.6))
            min_speed = float(car.get('min_speed', default_speed))
            max_speed = float(car.get('max_speed', default_speed))
            if min_speed < 0.0 or min_speed > max_speed:
                raise ValueError(
                    f'Invalid AI speed range for {name}: '
                    f'min_speed={min_speed}, max_speed={max_speed}'
                )
            ai_speed = random.uniform(min_speed, max_speed)
            ai_node = Node(
                package='race_nodes',
                executable='ai_driver',
                name=f'ai_driver_{name}',
                output='log',
                parameters=[
                    {
                        'use_sim_time': True,
                        'car_name': name,
                        'speed': ai_speed,
                        'lane_offset': float(car.get('lane_offset', 0.0)),
                        'chamfer': float(car.get('chamfer', 1.2)),
                        'half_x': half_x,
                        'half_y': half_y,
                        'waypoint_spacing': waypoint_spacing,
                        'lookahead_distance': 0.9,
                        'max_angular_speed': 2.5,
                        'ignore_race_state': False,
                    }
                ],
            )
            ai_nodes.append(ai_node)

    # Single unified ros_gz_bridge node for efficiency
    gz_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='race_gz_bridge',
        output='log',
        parameters=[{'use_sim_time': True}],
        arguments=bridge_args,
        remappings=[
            *pose_remappings,
        ],
    )
    actions.append(gz_bridge)

    # Delay spawning slightly so Gazebo world is ready
    actions.append(TimerAction(period=2.0, actions=spawn_actions))

    # 3. Runtime ROS 2 nodes
    pose_relay_params = {
        'use_sim_time': True,
        'car_names': car_names,
    }
    for car in cars_cfg:
        cname = str(car['name'])
        sp = car.get('spawn', [-1.0, -4.0, 0.0])
        pose_relay_params[f'spawn_{cname}'] = [float(sp[0]), float(sp[1]), float(sp[2])]

    pose_relay_node = Node(
        package='race_nodes',
        executable='pose_relay',
        name='pose_relay',
        output='log',
        parameters=[pose_relay_params],
    )

    cmd_vel_gate_node = Node(
        package='race_nodes',
        executable='cmd_vel_gate',
        name='cmd_vel_gate',
        output='log',
        parameters=[
            {
                'use_sim_time': True,
                'player_max_speed': player_max_speed,
                'max_angular_speed': 3.0,
                'command_timeout': 0.35,
            }
        ],
    )

    race_manager_node = Node(
        package='race_nodes',
        executable='race_manager',
        name='race_manager',
        output='screen',
        parameters=[
            {
                'use_sim_time': True,
                'car_names': car_names,
                'total_laps': total_laps,
                'auto_start_delay': auto_start_delay,
                'race_timeout': race_timeout,
            }
        ],
    )
    race_manager_exit_handler = RegisterEventHandler(
        OnProcessExit(
            target_action=race_manager_node,
            on_exit=[
                EmitEvent(event=Shutdown(reason='All race cars have finished.'))
            ],
        )
    )

    race_hud_node = Node(
        package='race_nodes',
        executable='race_hud',
        name='race_hud',
        output='screen',
        parameters=[{'use_sim_time': True}],
    )

    teleop_node = Node(
        package='race_nodes',
        executable='teleop_car',
        name='teleop_car',
        output='screen',
        parameters=[{'read_stdin': gui_str not in ('true', '1', 'yes')}],
    )

    actions.extend(
        [
            pose_relay_node,
            cmd_vel_gate_node,
            race_manager_exit_handler,
            race_manager_node,
            race_hud_node,
            teleop_node,
        ]
    )
    actions.extend(ai_nodes)
    return actions


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'gui',
                default_value='true',
                description='Start Gazebo with GUI (set false for headless -s mode).',
            ),
            DeclareLaunchArgument(
                'laps',
                default_value='',
                description='Override total_laps from race.yaml.',
            ),
            DeclareLaunchArgument(
                'auto_start_delay',
                default_value='',
                description='Override auto_start_delay seconds from race.yaml.',
            ),
            OpaqueFunction(function=_launch_setup),
        ]
    )
