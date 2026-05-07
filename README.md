# 小车跟随项目

基于ROS2的小车跟随项目，使用深度相机和YOLO检测实现人体跟随。

## 系统架构
```
相机 → YOLO检测 → PID控制 → 串口驱动 → 小车
```

## 项目结构
```
src/
├── orion_bringup/     # 启动包
├── orion_driver/      # 串口通信 (ROS2 ↔ STM32)
└── orion_vision/      # 视觉处理 (YOLO检测 + PID控制)
```

## 编译运行

### 环境要求
- Ubuntu 22.04 + ROS2 Humble
- 或 Ubuntu 20.04 + ROS2 Foxy

### 安装依赖
```bash
# ROS2基础包
sudo apt install ros-humble-desktop python3-colcon-common-extensions

# Python依赖
pip3 install opencv-python onnxruntime numpy pyserial

# ROS2包依赖
sudo apt install ros-humble-cv-bridge ros-humble-tf2-ros \
                 ros-humble-message-filters ros-humble-geometry-msgs \
                 ros-humble-sensor-msgs ros-humble-nav-msgs
```

### 编译项目
```bash
# 进入工作空间
cd ~/ros2_ws

# 单核编译 (内存不足时使用)
colcon build --symlink-install --parallel-workers 1

# 设置环境
source install/setup.bash
```

### 启动系统
```bash
# 完整启动
ros2 launch orion_bringup car_follow.launch.py

# 或单独启动
ros2 launch astra_camera astra.launch.xml  # 相机
ros2 run orion_vision yolo_detector_node   # YOLO检测
ros2 run orion_vision pose_tracker_node    # PID控制
ros2 run orion_driver serial_bridge        # 串口驱动
```

## 节点说明

### 1. YOLO检测节点 (`yolo_detector_node`)
- 输入: `/camera/color/image_raw`, `/camera/depth/image_raw`
- 输出: `/vision/target_point` (Point消息: x,y像素, z深度mm)
- 功能: 使用YOLOv8检测人体，计算深度

### 2. PID控制节点 (`pose_tracker_node`)
- 输入: `/vision/target_point`
- 输出: `/cmd_vel` (Twist消息: 线速度, 角速度)
- 功能: PID跟随控制，定时发布，安全超时

### 3. 串口驱动节点 (`serial_bridge`)
- 下行: `/cmd_vel` → STM32
- 上行: STM32传感器数据 → `/odom`, `/imu/data`, `/tf`
- 功能: 串口通信，里程计计算，TF发布

## 数据流
```
/camera/color/image_raw   → yolo_detector_node → /vision/target_point
/camera/depth/image_raw   ↗
                                 ↓
/vision/target_point      → pose_tracker_node  → /cmd_vel
                                 ↓
/cmd_vel                  → serial_bridge      → STM32 (串口)
                                 ↑
/odom, /imu/data, /tf     ← serial_bridge      ← STM32传感器数据
```

## 通信协议

### 下行 (ROS2 → STM32)
```
$v,w#  # v:线速度(m/s), w:角速度(rad/s)
```

### 上行 (STM32 → ROS2)
```
$DAT,tickL,tickR,ax,ay,az,gx,gy,gz#
# tickL,tickR: 编码器增量
# ax,ay,az: 加速度 (m/s²)
# gx,gy,gz: 角速度 (rad/s)
```

## 配置文件

### 串口参数 (`src/orion_bringup/config/serial_params.yaml`)
```yaml
port: "/dev/ttyACM0"
baudrate: 115200
counts_per_meter: 11005.0  # 编码器每米脉冲数
wheel_track: 0.095         # 轮距 (米)
```

### 视觉参数 (`src/orion_bringup/config/vision_params.yaml`)
```yaml
target_dist_mm: 1200.0    # 目标跟随距离 (毫米)
kp_linear: 0.0008         # 线性PID系数
kp_angular: 0.003         # 角度PID系数
max_linear: 0.4           # 最大线速度 (米/秒)
```

## 常见问题

### 1. 串口权限问题
```bash
sudo usermod -a -G dialout $USER
# 重新登录生效
```

### 2. 内存不足编译
```bash
# 使用单核编译
colcon build --symlink-install --parallel-workers 1

# 或使用构建脚本
chmod +x build_and_test.sh
./build_and_test.sh build
```

### 3. 相机连接失败
- 检查USB连接
- 确认astra_camera包已安装
- 查看日志: `ros2 launch astra_camera astra.launch.xml --debug`

### 4. 调试工具
```bash
ros2 topic list      # 查看话题
ros2 node list       # 查看节点
ros2 topic echo /vision/target_point  # 查看目标坐标
rviz2                # 可视化
```