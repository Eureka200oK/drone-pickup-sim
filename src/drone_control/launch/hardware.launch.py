"""Launch file for the real drone (Jetson Xavier + ZED 2i + Cube Orange).

Safe by default: with no arguments it runs PERCEPTION ONLY (camera,
detection, localization). Navigation and PX4 control must be enabled
explicitly, and auto-arm does not exist here: arm with the RC transmitter
and switch to Offboard yourself, keeping the ability to take over.
"""

import os

from ament_index_python.packages import (
    PackageNotFoundError,
    get_package_share_directory,
)
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    ExecuteProcess,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from drone_control import hardware_config as HW


def build(context):
    def val(name):
        return LaunchConfiguration(name).perform(context)

    def flag(name):
        return val(name).strip().lower() in ('true', '1', 'yes')

    enable_navigation = flag('enable_navigation')
    enable_px4_control = flag('enable_px4_control')
    use_magnet_gpio = flag('use_magnet_gpio')
    magnet_pin = int(val('magnet_gpio_pin'))

    # The magnet pin is wired by hand later: refuse to run the mission
    # until it has been set, rather than driving an unknown pin.
    if enable_navigation and use_magnet_gpio and magnet_pin <= 0:
        return [
            LogInfo(msg=(
                'REFUSING TO START: enable_navigation is true but '
                'magnet_gpio_pin is not set. Pass magnet_gpio_pin:=<40-pin '
                'header number>, or use_magnet_gpio:=false for a flight '
                'without the magnet.'
            )),
            EmitEvent(event=Shutdown(reason='magnet_gpio_pin not set')),
        ]

    hover_height = float(val('hover_height_m'))
    min_height = float(val('min_height_m'))
    blind_height = float(val('blind_height_m'))
    drop_height = float(val('drop_height_m'))
    max_speed = float(val('max_speed_mps'))
    use_feedback = flag('use_magnet_feedback')

    actions = [
        LogInfo(msg=(
            f'HARDWARE launch | navigation={enable_navigation} '
            f'px4_control={enable_px4_control} color={val("target_color")} '
            f'hover={hover_height} m pickup={min_height} m '
            f'speed={max_speed} m/s | AUTO-ARM IS OFF'
        )),
    ]

    # ---- Cube link: Micro XRCE-DDS agent over the Jetson UART ----
    if flag('start_dds_agent'):
        actions.append(ExecuteProcess(
            cmd=['MicroXRCEAgent', 'serial',
                 '--dev', val('uart_device'),
                 '-b', val('uart_baud')],
            output='screen'
        ))

    # ---- ZED 2i driver ----
    if flag('start_zed'):
        try:
            zed_dir = get_package_share_directory('zed_wrapper')
            actions.append(IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(
                    zed_dir, 'launch', 'zed_camera.launch.py'
                )),
                launch_arguments={
                    'camera_model': val('zed_camera_model')
                }.items()
            ))
        except PackageNotFoundError:
            actions.append(LogInfo(msg=(
                'zed_wrapper not found: start the ZED driver yourself '
                '(or install zed-ros2-wrapper).'
            )))

    def later(seconds, node):
        return TimerAction(period=seconds, actions=[node])

    # ---- Perception (always on) ----
    actions += [
        Node(package='drone_control', executable='px4_tf_broadcaster',
             output='screen'),
        later(1.0, Node(package='drone_control',
                        executable='camera_tf_broadcaster',
                        output='screen')),
        later(2.0, Node(package='drone_control',
                        executable='aruco_detector', output='screen')),
        later(3.0, Node(package='drone_control',
                        executable='aruco_localizer', output='screen')),
        later(3.0, Node(
            package='drone_control', executable='color_detector',
            output='screen',
            parameters=[{'target_color': val('target_color')}],
            # color_detector listens on a fixed topic: point it at the ZED.
            remappings=[('/camera/image_raw', HW.CAMERA_IMAGE_TOPIC)]
        )),
        later(4.0, Node(package='drone_control',
                        executable='target_localizer', output='screen')),
        later(5.0, Node(package='drone_control',
                        executable='coordinate_transformer',
                        output='screen')),
    ]

    # ---- Navigation ----
    if enable_navigation:
        actions += [
            later(6.0, Node(
                package='drone_control', executable='approach_node',
                output='screen',
                parameters=[{
                    'hover_height_m': hover_height,
                    'min_height_m': min_height,
                    'blind_height_m': blind_height,
                    'z_tol_m': 0.05,
                    'magnet_offset_body_m': [
                        float(v) for v in HW.EM_TRANSLATION_BODY_M
                    ],
                }]
            )),
            later(6.5, Node(
                package='drone_control', executable='magnet_controller',
                output='screen',
                parameters=[{
                    'use_gpio': use_magnet_gpio,
                    'gpio_pin': magnet_pin,
                    'sim_report_attached': False,
                }]
            )),
            later(7.0, Node(
                package='drone_control', executable='mission_manager',
                output='screen',
                parameters=[{
                    'hover_height_m': hover_height,
                    'drop_height_m': drop_height,
                    'use_magnet_feedback': use_feedback,
                }]
            )),
        ]

    # ---- PX4 setpoints (never auto-arms) ----
    if enable_px4_control:
        actions.append(later(8.0, Node(
            package='drone_control', executable='offboard_commander',
            output='screen',
            parameters=[{
                'enable_auto_arm': False,
                'max_speed_mps': max_speed,
            }]
        )))

    return actions


def generate_launch_description():
    args = [
        ('target_color', 'blue', 'red, green, blue or yellow'),
        ('enable_navigation', 'false', 'start approach, magnet and mission'),
        ('enable_px4_control', 'false', 'start the offboard commander'),
        ('hover_height_m', str(HW.INITIAL_HOVER_HEIGHT_M),
         'mission hover height'),
        ('min_height_m', f'{HW.PICKUP_BODY_HEIGHT_M:.3f}',
         'flight-controller height at pickup (magnet just above the cube)'),
        ('blind_height_m', '0.45',
         'below this the cube is out of view: finish the descent blind'),
        ('drop_height_m', '1.0', 'height at which the object is released'),
        ('max_speed_mps', '0.5', 'commander speed limit'),
        ('use_magnet_gpio', 'true', 'drive the relay from a Jetson GPIO'),
        ('magnet_gpio_pin', '0', '40-pin header number of the relay signal'),
        ('use_magnet_feedback', 'false', 'require the IR attached signal'),
        ('start_dds_agent', 'true', 'run MicroXRCEAgent on the UART'),
        ('uart_device', '/dev/ttyTHS0', 'Jetson UART wired to Cube TELEM2'),
        ('uart_baud', '921600', 'must match SER_TEL2_BAUD in PX4'),
        ('start_zed', 'true', 'include the ZED driver launch file'),
        ('zed_camera_model', 'zed2i', 'ZED camera model'),
    ]

    return LaunchDescription(
        [DeclareLaunchArgument(n, default_value=d, description=h)
         for n, d, h in args]
        + [
            SetEnvironmentVariable('DRONE_ENV', 'hardware'),
            OpaqueFunction(function=build),
        ]
    )