#!/bin/bash
# 小车控制脚本
# 用法: ./quick_start.sh [start|stop|status|help]

set -e

# 检查环境
check_env() {
    if [ ! -f "install/setup.bash" ]; then
        echo "错误: 请先构建项目: ./build_and_test.sh build"
        exit 1
    fi
    source install/setup.bash
}

# 启动系统
start_system() {
    check_env
    
    echo "启动小车系统..."
    
    # 检查硬件
    if [ ! -c "/dev/video0" ] && [ ! -c "/dev/video1" ]; then
        echo "警告: 未检测到相机设备"
    fi
    
    if [ ! -c "/dev/ttyACM0" ] && [ ! -c "/dev/ttyUSB0" ]; then
        echo "警告: 未检测到串口设备"
    fi
    
    # 启动
    ros2 launch orion_bringup car_follow.launch.py &
    PID=$!
    echo $PID > /tmp/car_launch.pid
    echo "系统已启动 (PID: $PID)"
    echo "使用 './quick_start.sh stop' 停止"
}

# 停止系统
stop_system() {
    if [ -f "/tmp/car_launch.pid" ]; then
        PID=$(cat /tmp/car_launch.pid)
        if kill -0 $PID 2>/dev/null; then
            echo "停止系统 (PID: $PID)..."
            kill $PID
            wait $PID 2>/dev/null || true
            rm -f /tmp/car_launch.pid
            echo "系统已停止"
        else
            echo "进程 $PID 不存在"
            rm -f /tmp/car_launch.pid
        fi
    else
        echo "未找到运行中的系统"
        pkill -f "ros2 launch orion_bringup car_follow" || true
        pkill -f "yolo_detector_node" || true
        pkill -f "pose_tracker_node" || true
        pkill -f "serial_bridge" || true
    fi
}

# 系统状态
system_status() {
    check_env
    
    echo "系统状态:"
    echo "--------------------------------"
    
    # 检查节点
    NODES=$(ros2 node list 2>/dev/null || echo "")
    if [ -n "$NODES" ]; then
        echo "运行中的节点:"
        echo "$NODES"
    else
        echo "未检测到运行中的节点"
    fi
    
    echo "--------------------------------"
    
    # 检查话题
    TOPICS=$(ros2 topic list 2>/dev/null || echo "")
    if [ -n "$TOPICS" ]; then
        echo "活跃的话题:"
        echo "$TOPICS" | head -10
    else
        echo "未检测到活跃的话题"
    fi
}

# 显示帮助
show_help() {
    echo "小车控制脚本"
    echo "用法: ./quick_start.sh [命令]"
    echo ""
    echo "命令:"
    echo "  start   - 启��系统"
    echo "  stop    - 停止系统"
    echo "  status  - 查看状态"
    echo "  help    - 显示帮助"
}

# 主逻辑
case "$1" in
    "start")
        start_system
        ;;
    "stop")
        stop_system
        ;;
    "status")
        system_status
        ;;
    "help"|"-h"|"--help")
        show_help
        ;;
    *)
        if [ -z "$1" ]; then
            show_help
        else
            echo "错误: 未知命令: $1"
            show_help
            exit 1
        fi
        ;;
esac