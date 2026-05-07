import os
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import AnyLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    """启动文件: 启动小车完整系统"""
    
    # 获取包路径
    pkg_camera = get_package_share_directory('astra_camera')
    pkg_vision = get_package_share_directory('orion_vision')
    pkg_driver = get_package_share_directory('orion_driver')
    pkg_bringup = get_package_share_directory('orion_bringup')

    # 1. 启动相机
    camera_cmd = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(
            os.path.join(pkg_camera, 'launch', 'astra.launch.xml')
        )
    )

    # 2. 视觉节点
    yolo_node = Node(
        package='orion_vision',
        executable='yolo_detector_node',
        name='yolo_detector',
        parameters=[os.path.join(pkg_bringup, 'config', 'vision_params.yaml')],
        output='screen'
    )

    tracker_node = Node(
        package='orion_vision',
        executable='pose_tracker_node',
        name='pose_tracker',
        parameters=[os.path.join(pkg_bringup, 'config', 'vision_params.yaml')],
        output='screen'
    )

    # 3. 串口驱动
    serial_node = Node(
        package='orion_driver',
        executable='serial_bridge',
        name='serial_bridge',
        parameters=[os.path.join(pkg_bringup, 'config', 'serial_params.yaml')],
        output='screen'
    )

    return LaunchDescription([
        camera_cmd,
        yolo_node,
        tracker_node,
        serial_node
    ])