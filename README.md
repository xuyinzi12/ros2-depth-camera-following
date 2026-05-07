# 小车跟随项目

一个基于ROS2的小车跟随项目，使用深度相机和YOLO检测实现人体跟随。

## 项目结构

```
src/
├── orion_bringup/     # 启动包
├── orion_driver/      # 串口通信
└── orion_vision/      # 视觉处理
```

## 节点说明

### 视觉处理 (`orion_vision`)
- **yolo_detector_node**: YOLO目标检测，输入彩色和深度图像，输出目标坐标
- **pose_tracker_node**: PID控制，根据目标位置计算速度指令
- **data_bridge_node**: 测试节点，验证相机数据流

### 串口驱动 (`orion_driver`)  
- **serial_bridge**: ROS2与STM32之间的双向通信，处理速度指令和传感器数据

### 启动包 (`orion_bringup`)
- **car_follow.launch.py**: 启动所有节点的launch文件

## ROS2通信

项目使用了ROS2的话题通信机制：

```
相机节点
    ↓ 发布 /camera/color/image_raw, /camera/depth/image_raw
yolo_detector_node
    ↓ 订阅图像，发布 /vision/target_point  
pose_tracker_node
    ↓ 订阅坐标，发布 /cmd_vel
serial_bridge
    ↓ 订阅 /cmd_vel，发布 /odom, /imu/data, /tf
```

### 主要话题
- `/camera/color/image_raw`: 彩色图像 (sensor_msgs/Image)
- `/camera/depth/image_raw`: 深度图像 (sensor_msgs/Image)  
- `/vision/target_point`: 目标坐标 (geometry_msgs/Point)
- `/cmd_vel`: 速度指令 (geometry_msgs/Twist)
- `/odom`: 里程计数据 (nav_msgs/Odometry)
- `/imu/data`: IMU数据 (sensor_msgs/Imu)

## 串口协议

### ROS2 → STM32 (控制指令)
```
$v,w#  # v:线速度(m/s), w:角速度(rad/s)
```

### STM32 → ROS2 (传感器数据)
```
$DAT,tickL,tickR,ax,ay,az,gx,gy,gz#
# tickL,tickR: 编码器增量
# ax,ay,az: 加速度 (m/s²)
# gx,gy,gz: 角速度 (rad/s)
```

## 配置文件

### 串口参数
```yaml
port: "/dev/ttyACM0"
baudrate: 115200
counts_per_meter: 11005.0  # 编码器每米脉冲数
wheel_track: 0.095         # 轮距 (米)
```

### 视觉参数
```yaml
target_dist_mm: 1200.0    # 目标跟随距离
kp_linear: 0.0008         # 线性PID系数
kp_angular: 0.003         # 角度PID系数
max_linear: 0.4           # 最大线速度
```

## 使用说明

### 编译
```bash
# 单核编译 (内存不足时使用)
colcon build --symlink-install --parallel-workers 1
source install/setup.bash
```

### 运行
```bash
# 启动所有节点
ros2 launch orion_bringup car_follow.launch.py

# 或单独启动
ros2 launch astra_camera astra.launch.xml      # 相机
ros2 run orion_vision yolo_detector_node       # YOLO检测
ros2 run orion_vision pose_tracker_node        # PID控制
ros2 run orion_driver serial_bridge            # 串口驱动
```

### 调试
```bash
ros2 topic list      # 查看话题
ros2 node list       # 查看节点
ros2 topic echo /vision/target_point  # 查看目标坐标
rviz2                # 可视化
```

## 注意事项

1. **串口权限**: 需要将用户添加到dialout组
   ```bash
   sudo usermod -a -G dialout $USER
   ```

2. **内存不足**: 编译时使用单核
   ```bash
   colcon build --symlink-install --parallel-workers 1
   ```

3. **相机连接**: 确保astra_camera包已安装，相机USB连接正常