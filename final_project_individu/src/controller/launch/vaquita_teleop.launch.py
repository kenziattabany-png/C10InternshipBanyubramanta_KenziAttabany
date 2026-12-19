from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    use_joy = LaunchConfiguration('use_joy')
    pwm_min = LaunchConfiguration('pwm_min')
    pwm_max = LaunchConfiguration('pwm_max')
    max_speed = LaunchConfiguration('max_speed')

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_joy',
            default_value='true',
            description='Launch joy_node and controller_node for joystick teleop',
        ),
        DeclareLaunchArgument(
            'pwm_min',
            default_value='1300',
            description='Minimum PWM output for MAVROS RC override',
        ),
        DeclareLaunchArgument(
            'pwm_max',
            default_value='1700',
            description='Maximum PWM output for MAVROS RC override',
        ),
        DeclareLaunchArgument(
            'max_speed',
            default_value='1.0',
            description='Maximum linear/angular speed corresponding to pwm_min/pwm_max',
        ),
        Node(
            package='joy',
            executable='joy_node',
            name='joy_node',
            condition=IfCondition(use_joy),
            output='screen',
        ),
        Node(
            package='controller',
            executable='controller_node',
            name='controller_node',
            condition=IfCondition(use_joy),
            parameters=[{'max_speed': ParameterValue(max_speed, value_type=float)}],
            output='screen',
        ),
        Node(
            package='controller',
            executable='cmd_vel_to_mavros',
            name='cmd_vel_to_mavros',
            parameters=[{
                'pwm_min': ParameterValue(pwm_min, value_type=int),
                'pwm_max': ParameterValue(pwm_max, value_type=int),
                'max_speed': ParameterValue(max_speed, value_type=float),
            }],
            output='screen',
        ),
    ])
