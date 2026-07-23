import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import TimerAction
from launch_ros.actions import Node

def generate_launch_description():
    mecanum_share = get_package_share_directory('mecanum_controller')
    bno08x_share = get_package_share_directory('bno08x_driver')
    ultrasonic_share = get_package_share_directory('ultrasonic_driver')

    bno_config_path = os.path.join(bno08x_share, 'config', 'bno085_i2c.yaml')
    ekf_config_path = os.path.join(mecanum_share, 'config', 'ekf.yaml')
    ult_config_path = os.path.join(ultrasonic_share, 'params', 'config.yaml')

    # imu node
    imu_node = Node(
        package='bno08x_driver',  
        executable='bno08x_driver',  
        name='bno08x_driver',
        output='screen',
        parameters=[bno_config_path]
    )

    unified_controller_node = Node(
        package='mecanum_controller', 
        executable='unified_mecanum_controller',
        name='unified_mecanum_controller',
        output='screen',
        emulate_tty=True,
    )

    # transform imu
    static_transform_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='imu_static_transform',
        output='screen',
        arguments=['-0.0', '0.0', '0', '0', '3.14159', '0', 'base_link', 'bno085']
        # arguments=['-0.0390', '0.001', '0', '0', '3.14159', '0', 'base_link', 'bno085']
    )

    # wheel encoder to odometry publisher node
    wheel_encoder_node = Node(
        package='mecanum_controller',
        executable='wheel_encoder_node',
        name='wheel_encoder_publisher',
        output='screen',
    )

    # motor controller node
    motor_controller_node = Node(
        package='mecanum_controller',
        executable='mecanum_motor_node',
        name='mecanum_motor_node',
        output='screen',
        emulate_tty=True
    )

    ultrasonic_node = Node(
        package='ultrasonic_driver',  
        executable='ultrasonic_driver_node',
        namespace='ultrasonic',  
        name='ultrasonic_driver_node',
        output='screen',
        parameters=[ult_config_path]
    )

    # kalman filter node
    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[ekf_config_path]
    )

    distance_cmd_node = Node(
        package='mecanum_controller',
        executable='distance_cmd_controller',
        name='distance_cmd_controller',
        output='screen',
    )
    
    return LaunchDescription([
        static_transform_node,
        TimerAction(period=0.5, actions=[imu_node]),
        TimerAction(period=1.0, actions=[unified_controller_node]),
        #TimerAction(period=1.5, actions=[wheel_encoder_node]),
        #TimerAction(period=2.5, actions=[motor_controller_node]),
        TimerAction(period=3.5, actions=[ultrasonic_node]),
        TimerAction(period=4.5, actions=[distance_cmd_node]),
        TimerAction(period=5.5, actions=[ekf_node])
    ])