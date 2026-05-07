from setuptools import find_packages, setup

package_name = 'orion_driver'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Leo',
    maintainer_email='leo@todo.todo',
    description='小车串口通信驱动 - 连接ROS2与STM32下位机',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'serial_bridge = orion_driver.serial_bridge:main',
        ],
    },
)
