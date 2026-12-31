"""fast-lio2-slam: continuous odometry, mapping, localization or continuation."""
from datetime import datetime
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def nodes(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    def flag(name):
        value = arg(name).lower()
        if value not in ('true', 'false', '1', '0'):
            raise ValueError(f'Invalid {name} flag')
        return value in ('true', '1')

    mode = arg('mode')
    if flag('incremental'):
        if mode not in ('slam', 'incremental'):
            raise ValueError('incremental conflicts with mode')
        mode = 'incremental'
    if not flag('with_slam'):
        if mode != 'slam':
            raise ValueError('with_slam is a legacy switch. Select one mode.')
        mode = 'lio'
    source = arg('map_dir')
    output = Path(arg('output_dir')).expanduser().resolve()
    if mode in ('lio', 'slam') and source:
        raise ValueError('Use localization or incremental when passing map_dir')
    if mode == 'localization' and not source:
        raise ValueError('Localization needs map_dir')
    if source and not (Path(source).expanduser() / 'optimized.pcd').is_file():
        raise ValueError('Missing optimized.pcd in map_dir')
    if mode in ('slam', 'incremental') and any(
        (output / p).exists() for p in ('keyframes.bin', 'optimized.pcd', 'graph.json', 'current')
    ):
        raise ValueError('Select a fresh output_dir, separate from map_dir')
    result = [
        Node(
            package='fast_lio',
            executable='fastlio_mapping',
            output='screen',
            parameters=[
                arg('config'),
                {'indoor.enabled': mode != 'lio', 'publish.high_rate_en': flag('high_rate')},
            ],
        )
    ]
    if mode != 'lio':
        result.append(
            Node(
                package='fast_lio',
                executable='indoor_slam',
                output='screen',
                parameters=[
                    dict(
                        mode=mode,
                        map_dir=source,
                        output_dir=str(output),
                        anchor_sigma=float(arg('anchor_sigma')),
                        keyframe_radius=float(arg('keyframe_radius')),
                        tracking_period=float(arg('tracking_period')),
                        submap_window=int(arg('submap_window')),
                        coast_max_s=float(arg('coast_max_s')),
                        coast_max_m=float(arg('coast_max_m')),
                        save_on_loop=flag('save_on_loop'),
                    )
                ],
            )
        )
    return result


def generate_launch_description():
    config = PathJoinSubstitution([FindPackageShare('fast_lio'), 'config', 'xiaoban_isaac.yaml'])
    output = Path.home() / 'slam_result' / datetime.now().strftime('%Y%m%d-%H%M%S-%f')
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'mode', default_value='slam', choices=['lio', 'slam', 'localization', 'incremental']
            ),
            DeclareLaunchArgument('config', default_value=config),
            DeclareLaunchArgument('map_dir', default_value=''),
            DeclareLaunchArgument('output_dir', default_value=str(output)),
            DeclareLaunchArgument('incremental', default_value='false'),
            DeclareLaunchArgument('high_rate', default_value='true'),
            DeclareLaunchArgument('save_on_loop', default_value='true'),
            DeclareLaunchArgument('anchor_sigma', default_value='0.35'),
            DeclareLaunchArgument('keyframe_radius', default_value='5.15'),
            DeclareLaunchArgument('tracking_period', default_value='0.45'),
            DeclareLaunchArgument('submap_window', default_value='14'),
            DeclareLaunchArgument(
                'coast_max_s', default_value='20.0',
                description='Localization only. Maximum seconds since last verified map fix, 0 disables coasting.',
            ),
            DeclareLaunchArgument(
                'coast_max_m', default_value='7.0',
                description='Localization only. Maximum cumulative LIO path since last fix, 0 disables coasting.',
            ),
            DeclareLaunchArgument(
                'with_slam',
                default_value='true',
                description='Legacy alias. Set false for pure LIO.',
            ),
            OpaqueFunction(function=nodes),
        ]
    )
