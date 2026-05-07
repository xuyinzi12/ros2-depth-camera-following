# 配置文件目录

此目录用于存放小车的配置文件。

## 文件说明

### 计划添加的配置文件

1. **serial_params.yaml** - 串口驱动参数配置
2. **pid_params.yaml** - PID控制参数配置  
3. **camera_params.yaml** - 相机参数配置
4. **navigation_params.yaml** - 导航参数配置

## 使用方式

配置文件可以通过launch文件加载：

```python
# 在launch文件中
from launch_ros.actions import Node

serial_node = Node(
    package='orion_driver',
    executable='serial_bridge',
    name='serial_bridge',
    parameters=[os.path.join(pkg_bringup, 'config', 'serial_params.yaml')],
    output='screen'
)
```

## 参数格式示例

```yaml
serial_bridge:
  ros__parameters:
    port: "/dev/ttyACM0"
    baudrate: 115200
    counts_per_meter: 11005.0
    wheel_track: 0.095
    base_frame: "base_link"
    odom_frame: "odom"
    imu_frame: "imu_link"
```