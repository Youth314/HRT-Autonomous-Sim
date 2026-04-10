#!/bin/bash
set -e  # 在脚本中遇到错误时立即退出

# 构建项目
colcon build --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
