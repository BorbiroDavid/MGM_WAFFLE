#!/usr/bin/env python3
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_mgm_waffle = get_package_share_directory('mgm_waffle')
    pkg_nav2_bringup = get_package_share_directory('nav2_bringup')

    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    use_gz_client = LaunchConfiguration('use_gz_client', default='false')
    use_rviz = LaunchConfiguration('use_rviz', default='true')
    x_pose = LaunchConfiguration('x_pose', default='-2.0')
    y_pose = LaunchConfiguration('y_pose', default='-0.5')

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        'use_sim_time', default_value='true', description='Use simulation clock'
    )
    declare_use_gz_client_cmd = DeclareLaunchArgument(
        'use_gz_client', default_value='false', description='Start Gazebo UI client'
    )
    declare_use_rviz_cmd = DeclareLaunchArgument(
        'use_rviz', default_value='true', description='Start RViz2'
    )
    declare_x_pose_cmd = DeclareLaunchArgument(
        'x_pose', default_value='-2.0', description='Initial robot X pose'
    )
    declare_y_pose_cmd = DeclareLaunchArgument(
        'y_pose', default_value='-0.5', description='Initial robot Y pose'
    )

    # 1. Szimuláció (és RViz2, ha use_rviz=true)
    simulation_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_mgm_waffle, 'launch', 'simulation.launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'use_gz_client': use_gz_client,
            'use_rviz': use_rviz,
            'x_pose': x_pose,
            'y_pose': y_pose
        }.items()
    )

    # 2. SLAM
    slam_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_mgm_waffle, 'launch', 'slam.launch.py')
        ),
        launch_arguments={'use_sim_time': use_sim_time}.items()
    )

    # 3. Nav2 navigációs stack
    nav2_params_path = os.path.join(pkg_mgm_waffle, 'params', 'nav2_params.yaml')
    nav2_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_nav2_bringup, 'launch', 'navigation_launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'params_file': nav2_params_path
        }.items()
    )

    # 4. Saját detektáló és vezérlő node-ok
    pillar_det_node = Node(
        package='mgm_waffle',
        executable='pillar_det_node',
        name='pillar_det_node',
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen'
    )

    gate_finder_node = Node(
        package='mgm_waffle',
        executable='gate_finder',
        name='gate_finder',
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen'
    )

    mission_controller_node = Node(
        package='mgm_waffle',
        executable='Mission_controller',
        name='Mission_controller',
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen'
    )

    # 5. Felderítés (mrtsp_exploration_ros2) késleltetve, hogy a SLAM és a Nav2 biztosan elinduljon
    explorer_params = os.path.join(
    get_package_share_directory('mrtsp_exploration_ros2'),
    'config',
    'params.yaml'
    )
    
    exploration_cmd = TimerAction(
        period=5.0,
        actions=[
            Node(
                package='mrtsp_exploration_ros2',
                executable='mrtsp_explorer',
                name='mrtsp_explorer',
                parameters=[explorer_params, {'use_sim_time': True}],
                output='screen'
            )
        ]
    )



    ld = LaunchDescription()
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_use_gz_client_cmd)
    ld.add_action(declare_use_rviz_cmd)
    ld.add_action(declare_x_pose_cmd)
    ld.add_action(declare_y_pose_cmd)

    ld.add_action(simulation_cmd)
    ld.add_action(slam_cmd)
    ld.add_action(nav2_cmd)
    ld.add_action(pillar_det_node)
    ld.add_action(gate_finder_node)
    ld.add_action(mission_controller_node)
    ld.add_action(exploration_cmd)

    return ld