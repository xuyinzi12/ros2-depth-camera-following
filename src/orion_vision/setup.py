from setuptools import find_packages, setup

package_name = 'orion_vision'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/models', ['models/yolov8n.onnx']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Leo',
    maintainer_email='leo@todo.todo',
    description='小车视觉处理包 - YOLO目标检测和PID跟随控制',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'data_bridge_node = orion_vision.data_bridge_node:main',
            'yolo_detector_node = orion_vision.yolo_detector_node:main',
            'pose_tracker_node = orion_vision.pose_tracker_node:main',
        ],
    },
)
