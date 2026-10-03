from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.conditions import LaunchConfigurationEquals
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():

    mode = LaunchConfiguration('mode')
    mode_arg = DeclareLaunchArgument(
        'mode',
        default_value='sim',
        description='Run profile: sim or real',
    )
    
    node_1 = Node(
        package='online_motion_planning',
        executable='localization_node',
        name='localization_node',
        output='screen',
        parameters=[{'mode': mode}]
    )

    node_2 = Node(
        package='online_motion_planning',
        executable='grid_mapping',
        name='grid_mapping',
        output='screen',
        parameters=[{'mode': mode}]
    )

    node_3 = Node(
        package='online_motion_planning',
        executable='planning_node',
        name='planning_node',
        output='screen',
        parameters=[{'mode': mode}]
    )
    node_4 = Node(
        package='online_motion_planning',
        executable='control_node',
        name='control_node',
        output='screen',
        parameters=[{'mode': mode}]
    )

    node_6 = Node(
        package='online_motion_planning',
        executable='frontier_exploration',
        name='frontier_exploration',
        output='screen',
        parameters=[{'mode': mode}]
    )

    node_5_sim = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2_sim',
        condition=LaunchConfigurationEquals('mode', 'sim'),
        output='screen',
        arguments=[
            '-d',
            PathJoinSubstitution(
                [FindPackageShare('online_motion_planning'), 'rviz', 'rviz_HOP_sim.rviz']
            ),
        ],
    )

    node_5_real = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2_real',
        condition=LaunchConfigurationEquals('mode', 'real'),
        output='screen',
        arguments=[
            '-d',
            PathJoinSubstitution(
                [FindPackageShare('online_motion_planning'), 'rviz', 'rviz_HOP_real.rviz']
            ),
        ],
    )

    ld = LaunchDescription([
        mode_arg,
        node_1,
        node_2,
        node_3,
        node_4,
        node_6,
    ])
    ld.add_action(node_5_sim)
    ld.add_action(node_5_real)

    return ld
