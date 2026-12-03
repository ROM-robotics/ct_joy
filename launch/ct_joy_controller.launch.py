from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'px4_namespace',
            default_value='px4_1',
            description='Namespace for the PX4 controller node',
        ),
        Node(
            package='joy',
            executable='joy_node',
            output='screen',
        ),
        Node(
            package='ct_joy',
            executable='ct_joy',
            namespace=LaunchConfiguration('px4_namespace'),
            name='f710_px4_controller',
            output='screen',
            parameters=[{
                'joy_topic': '/joy',
                'takeoff_altitude_m': 2.0,
                # Set to the full config/params.yaml ceiling for maximum controllable
                # speed; declare_command_limits() clamps to that ceiling regardless,
                # so these values cannot exceed it even if raised further.
                'max_horizontal_speed_mps': 12.0,  # ceiling: horizontal_speed
                'max_position_mode_horizontal_speed_mps': 10.0,  # ceiling: position_mode_horizontal_speed
                'max_vertical_speed_up_mps': 3.0,  # ceiling: z_vel_max_speed_up
                'max_vertical_speed_down_mps': 1.5,  # ceiling: z_vel_max_speed_down
                'max_yaw_rate_rps': 2.618,  # ceiling: mpc_man_y_max (150 deg/s)
            }],
        ),
    ])
