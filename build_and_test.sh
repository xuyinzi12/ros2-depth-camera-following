#!/bin/bash

# 小车项目构建与测试脚本
# 用法: ./build_and_test.sh [clean|build|test|all]

set -e  # 遇到错误时退出

# 颜色定义
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
NC='\033[0m' # No Color

# 函数定义
print_info() {
    echo -e "${GREEN}[INFO]${NC} $1"
}

print_warning() {
    echo -e "${YELLOW}[WARNING]${NC} $1"
}

print_error() {
    echo -e "${RED}[ERROR]${NC} $1"
}

# 检查是否在ROS2工作空间
check_workspace() {
    if [ ! -d "src" ]; then
        print_error "未找到ROS2工作空间，请在ros2_ws目录下运行此脚本"
        exit 1
    fi
    
    # 检查是否有ROS2包
    if [ ! -d "src/orion_bringup" ] && [ ! -d "src/orion_driver" ] && [ ! -d "src/orion_vision" ]; then
        print_warning "未找到小车项目包，但继续执行..."
    fi
}

# 清理构建
clean_build() {
    print_info "清理构建文件..."
    rm -rf build install log
    print_info "清理完成"
}

# 构建项目
build_project() {
    print_info "开始构建项目..."
    # 单核编译，避免内存不足
    colcon build --symlink-install --parallel-workers 1 --packages-select orion_bringup orion_driver orion_vision
    print_info "构建完成"
}

# 测试项目
test_project() {
    print_info "开始测试项目..."
    
    # 检查构建是否成功
    if [ ! -d "install" ]; then
        print_error "请先构建项目 (运行: ./build_and_test.sh build)"
        exit 1
    fi
    
    # 设置环境
    source install/setup.bash
    
    # 运行代码检查
    print_info "运行代码检查..."
    colcon test --packages-select orion_driver orion_vision --event-handlers console_cohesion+
    
    # 显示测试结果
    print_info "测试结果:"
    colcon test-result --verbose
    
    print_info "测试完成"
}

# 完整流程
full_process() {
    check_workspace
    clean_build
    build_project
    test_project
}

# 主逻辑
case "$1" in
    "clean")
        check_workspace
        clean_build
        ;;
    "build")
        check_workspace
        build_project
        ;;
    "test")
        check_workspace
        test_project
        ;;
    "all"|"")
        full_process
        ;;
    *)
        echo "用法: $0 [clean|build|test|all]"
        echo "  clean - 清理构建文件"
        echo "  build - 构建项目"
        echo "  test  - 运行测试"
        echo "  all   - 执行完整流程 (默认)"
        exit 1
        ;;
esac

print_info "脚本执行完成"