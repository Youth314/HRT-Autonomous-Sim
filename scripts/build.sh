#!/bin/bash
set -e  # 在脚本中遇到错误时立即退出

# 如果不存在则创建必要的目录
mkdir -p .config/xdg_config_home .sim_log

# 构建项目
colcon build --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON --symlink-install --packages-select hps_bringup hps_core hps_description hps_gazebo hps_msgs hps_rqt_launch hps_rqt_control hps_testing
