#!/bin/bash
set -e      # 任何一条指令失败就退出

ENV_DIR=${ENV_DIR:-$HOME/traveluav_envs/Japanese_Street}                # UE 环境目录
ENV_SH=${ENV_SH:-Japanese_Street.sh}                                    # 环境自带的启动脚本名
SETTINGS=${SETTINGS:-$(realpath configs/airsim/settings_px4.json)}      # AirSim settings 文件， realpath 把相对路径转换成绝对路径

cd "$ENV_DIR"
./"$ENV_SH" -windowed -ResX=1280 -ResY=720 -settings="$SETTINGS" "$@"   # 窗口模式，1280 * 720 分辨率，默认启动，并且接受额外参数