from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    TimerAction
)
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():

    enable_navigation = LaunchConfiguration('enable_navigation')
    enable_px4_control = LaunchConfiguration('enable_px4_control')
    enable_auto_arm = LaunchConfiguration('enable_auto_arm')
    target_color = LaunchConfiguration('target_color')
    min_height = LaunchConfiguration('min_height_m')
    drop_height = LaunchConfiguration('drop_height_m')
    use_magnet_feedback = LaunchConfiguration('use_magnet_feedback')
    sim_report_attached = LaunchConfiguration('sim_report_attached')
    use_px4_actuator = LaunchConfiguration('use_px4_actuator')

    return LaunchDescription([

        DeclareLaunchArgument(
            'enable_navigation',
            default_value='false'
        ),

        DeclareLaunchArgument(
            'enable_px4_control',
            default_value='false'
        ),

        DeclareLaunchArgument(
            'enable_auto_arm',
            default_value='false'
        ),

        DeclareLaunchArgument(
            'target_color',
            default_value='blue'
        ),

        # Camera height at pickup (approach_node descends to this).
        DeclareLaunchArgument(
            'min_height_m',
            default_value='1.0'
        ),

        # Height at which the object is released over the drop marker.
        DeclareLaunchArgument(
            'drop_height_m',
            default_value='1.0'
        ),

        # Wait for /magnet/attached (IR sensor) before leaving the pickup.
        DeclareLaunchArgument(
            'use_magnet_feedback',
            default_value='false'
        ),

        # Simulation only: magnet node fakes the IR "attached" signal.
        DeclareLaunchArgument(
            'sim_report_attached',
            default_value='false'
        ),

        # Hardware: drive the relay from a Cube AUX output.
        DeclareLaunchArgument(
            'use_px4_actuator',
            default_value='false'
        ),

        Node(
            package='drone_control',
            executable='px4_tf_broadcaster',
            output='screen'
        ),

        TimerAction(
            period=1.0,
            actions=[
                Node(
                    package='drone_control',
                    executable='camera_tf_broadcaster',
                    output='screen'
                )
            ]
        ),

        TimerAction(
            period=2.0,
            actions=[
                Node(
                    package='drone_control',
                    executable='aruco_detector',
                    output='screen'
                )
            ]
        ),

        TimerAction(
            period=3.0,
            actions=[
                Node(
                    package='drone_control',
                    executable='aruco_localizer',
                    output='screen'
                )
            ]
        ),

        TimerAction(
            period=3.0,
            actions=[
                Node(
                    package='drone_control',
                    executable='color_detector',
                    output='screen',
                    parameters=[{
                        'target_color': target_color
                    }]
                )
            ]
        ),

        TimerAction(
            period=4.0,
            actions=[
                Node(
                    package='drone_control',
                    executable='target_localizer',
                    output='screen'
                )
            ]
        ),

        TimerAction(
            period=5.0,
            actions=[
                Node(
                    package='drone_control',
                    executable='coordinate_transformer',
                    output='screen'
                )
            ]
        ),

        # Colour approach / alignment / descent (co-pilot).
        TimerAction(
            period=6.0,
            actions=[
                Node(
                    package='drone_control',
                    executable='approach_node',
                    output='screen',
                    parameters=[{
                        'min_height_m': ParameterValue(
                            min_height,
                            value_type=float
                        )
                    }]
                )
            ],
            condition=IfCondition(enable_navigation)
        ),

        # Magnet: logs ON/OFF in simulation. For hardware, add
        # parameters use_px4_actuator:=true (see magnet_controller.py).
        TimerAction(
            period=6.5,
            actions=[
                Node(
                    package='drone_control',
                    executable='magnet_controller',
                    output='screen',
                    parameters=[{
                        'use_px4_actuator': ParameterValue(
                            use_px4_actuator,
                            value_type=bool
                        ),
                        'sim_report_attached': ParameterValue(
                            sim_report_attached,
                            value_type=bool
                        )
                    }]
                )
            ],
            condition=IfCondition(enable_navigation)
        ),

        # Mission sequence (pilot).
        TimerAction(
            period=7.0,
            actions=[
                Node(
                    package='drone_control',
                    executable='mission_manager',
                    output='screen',
                    parameters=[{
                        'drop_height_m': ParameterValue(
                            drop_height,
                            value_type=float
                        ),
                        'use_magnet_feedback': ParameterValue(
                            use_magnet_feedback,
                            value_type=bool
                        )
                    }]
                )
            ],
            condition=IfCondition(enable_navigation)
        ),

        # Sole publisher of PX4 trajectory setpoints.
        TimerAction(
            period=8.0,
            actions=[
                Node(
                    package='drone_control',
                    executable='offboard_commander',
                    output='screen',
                    parameters=[{
                        'enable_auto_arm': ParameterValue(
                            enable_auto_arm,
                            value_type=bool
                        )
                    }]
                )
            ],
            condition=IfCondition(enable_px4_control)
        )

    ])