"""Локализация на конкретном этаже.

Запускает ТОЛЬКО rtabmap (с БД этажа) и pose_initializer (с PGM-картой этажа).
Остальное (камеры, rgbdx_sync, lidar_odometry, rviz, Nav2) не трогаем —
они живут в основном лаунче и переживают смену этажа.

Сценарий: робот доехал до выхода с лестницы нового этажа ->
floor_manager убивает этот лаунч и стартует с новым floor:=.
pose_initializer сам выстрелит (auto_initialize) по зоне этажа.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context, *args, **kwargs):
    floor = LaunchConfiguration('floor').perform(context)
    use_sim = LaunchConfiguration('use_sim_time').perform(context)
    use_rear_str = LaunchConfiguration('use_rear_camera').perform(context)
    use_rear = use_rear_str.lower() == 'true'
    auto_area = LaunchConfiguration('auto_area').perform(context)

    asump_dir = get_package_share_directory('asump_localization')
    maps_dir = os.path.join(asump_dir, 'maps', 'floors', floor)
    database_path = os.path.join(maps_dir, f'{floor}.db')
    map_yaml = os.path.join(maps_dir, f'{floor}_map.yaml')

    # Жёсткая проверка: лучше упасть сразу, чем локализоваться не на той карте
    for path in (database_path, map_yaml):
        if not os.path.exists(path):
            raise RuntimeError(f'[floor {floor}] not found: {path}')

    params_file = os.path.join(
        asump_dir, 'config',
        'rtabmap_params.yaml' if use_rear else 'rtabmap_params_1cam.yaml')

    if use_rear:
        remappings = [('rgbd_images', '/rgbd_images')]
    else:
        remappings = [('rgbd_image', '/front_camera/rgbd_image')]
    remappings += [('scan', '/scan'), ('odom', '/lidar_odometry')]

    return [
        Node(
            package='rtabmap_slam',
            executable='rtabmap',
            output='screen',
            parameters=[params_file,
                        {'use_sim_time': use_sim.lower() == 'true',
                         'database_path': database_path,
                         'Mem/IncrementalMemory': 'False',
                         'Mem/InitWMWithAllNodes': 'True'}],
            remappings=remappings,
            # arguments=['-d'] СТРОГО НЕЛЬЗЯ: здесь наша карта
        ),
        Node(
            package='asump_localization',
            executable='pose_initializer_node',
            name='pose_initializer',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim.lower() == 'true',
                'map_from_file': True,
                'map_file': map_yaml,
                'auto_initialize': True,
                # после смены этажа робот стартует у выхода с лестницы
                'auto_area': auto_area,
            }],
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('floor', description='floor id, e.g. floor_1'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('use_rear_camera', default_value='true'),
        DeclareLaunchArgument('auto_area', default_value='stairs'),
        OpaqueFunction(function=launch_setup),
    ])
