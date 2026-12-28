import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(
        get_package_share_directory('carbot_launch'), 'config', 'road_vision.yaml')
    start_camera = LaunchConfiguration('start_camera')
    start_websocket = LaunchConfiguration('start_websocket')
    video_device = LaunchConfiguration('video_device')
    steering_config = os.path.join(
        get_package_share_directory('carbot_launch'), 'config', 'visual_steering.yaml')
    control_persistent = os.path.join(
        get_package_share_directory('carbot_launch'), 'config', 'control_persistent.yaml')
    vision_persistent = os.path.join(
        get_package_share_directory('carbot_launch'), 'config', 'vision_persistent.yaml')
    start_steering = LaunchConfiguration('start_steering')
    serial_device = LaunchConfiguration('serial_device')
    start_yolo = LaunchConfiguration('start_yolo')
    yolo_model = LaunchConfiguration('yolo_model')
    yolo_config = os.path.join(get_package_share_directory('carbot_launch'), 'config', 'yolo.yaml')
    yolo_persistent = os.path.join(get_package_share_directory('carbot_launch'), 'config', 'yolo_persistent.yaml')
    start_imu_attitude = LaunchConfiguration('start_imu_attitude')
    start_inertial_path = LaunchConfiguration('start_inertial_path')
    imu_config = os.path.join(get_package_share_directory('carbot_launch'), 'config', 'inertial_attitude.yaml')
    inertial_path_config = os.path.join(get_package_share_directory('carbot_launch'), 'config', 'inertial_path.yaml')

    usb_camera = Node(
        package='hobot_usb_cam',
        executable='hobot_usb_cam',
        parameters=[{'video_device': video_device}],
        condition=IfCondition(start_camera),
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('start_camera', default_value='false'),
        DeclareLaunchArgument('start_websocket', default_value='false'),
        DeclareLaunchArgument('video_device', default_value='/dev/video0'),
        DeclareLaunchArgument('start_steering', default_value='true'),
        DeclareLaunchArgument('serial_device', default_value='/dev/ttyACM0'),
        DeclareLaunchArgument('start_yolo', default_value='false'),
        DeclareLaunchArgument('yolo_model', default_value='/root/tros_ws/best.onnx'),
        DeclareLaunchArgument('start_imu_attitude', default_value='true'),
        DeclareLaunchArgument('start_inertial_path', default_value='true'),
        # Default false: use the camera node already supplied by TROS. Set true only
        # after verifying hobot_usb_cam and the USB camera device on the target board.
        usb_camera,
        # A USB reconnect makes hobot_usb_cam exit with its old V4L2 handle.
        # Stop this launch so systemd can restart the complete image pipeline.
        RegisterEventHandler(
            OnProcessExit(
                target_action=usb_camera,
                on_exit=[EmitEvent(event=Shutdown(
                    reason='hobot_usb_cam exited; restart road vision'))],
            ),
        ),
        Node(
            package='carbot_vision',
            executable='vision_node',
            name='carbot_vision_node',
            parameters=[config, vision_persistent, {'persistence_file': vision_persistent}],
            output='screen',
        ),
        Node(
            package='carbot_control_cpp',
            executable='carbot_control_node',
            name='visual_steering',
            parameters=[
                steering_config, control_persistent,
                {'serial_device': serial_device, 'persistence_file': control_persistent}],
            condition=IfCondition(start_steering),
            output='screen',
        ),
        Node(
            package='carbot_launch', executable='tuner_web', name='carbot_tuner_web',
            output='screen'),
        # Preserve the existing start_websocket switch for the port-8000 preview.
        Node(
            package='carbot_launch', executable='image_web', name='carbot_image_web',
            condition=IfCondition(start_websocket),
            output='screen',
        ),
        Node(
            package='carbot_vision', executable='yolo_node', name='carbot_yolo',
            parameters=[yolo_config, yolo_persistent,
                        {'model_path': yolo_model, 'persistence_file': yolo_persistent}],
            condition=IfCondition(start_yolo),
            output='screen',
        ),
        Node(
            package='carbot_control_cpp', executable='imu_attitude_node', name='imu_attitude',
            parameters=[imu_config], condition=IfCondition(start_imu_attitude), output='screen'),
        Node(
            package='carbot_control_cpp', executable='wheel_odometry_node', name='wheel_odometry',
            condition=IfCondition(start_steering), output='screen'),
        Node(
            package='carbot_control_cpp', executable='inertial_path_node', name='inertial_path',
            parameters=[inertial_path_config], condition=IfCondition(start_inertial_path), output='screen'),
    ])
