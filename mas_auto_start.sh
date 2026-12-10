#!/bin/bash

sleep 5 

WORKSPACE_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)/build" # 当前工程构建目录
data_home="${XDG_DATA_HOME:-${HOME:?HOME is not set}/.local/share}"
if [ -f "$data_home/mas-vision/linux.env" ]; then
    source "$data_home/mas-vision/linux.env"
fi
PROG="./mas_vision"                          # 要执行的程序
PROG_NAME="mas_vision"                       # 进程名（用于pgrep精确匹配）
CHECK_INTERVAL=30                             # 检测间隔（秒）
# 进入工作目录（失败则退出）
cd "$WORKSPACE_DIR" || { echo "无法进入目录: $WORKSPACE_DIR"; exit 1; }

# 启动函数
start_program() {
    echo "启动程序: $PROG" 
    # 打开新终端执行程序，程序退出后保持终端开启
    gnome-terminal --working-directory="$WORKSPACE_DIR" -- bash -c '"$1"; exec bash' _ "$PROG"
    
}

# 首次启动
start_program

# 看门狗循环
#while true; do
#    sleep "$CHECK_INTERVAL"
    
    # 检测进程是否存在（-x：精确匹配进程名）
#    if ! pgrep -x "$PROG_NAME" > /dev/null; then
#        echo "程序已退出，正在重启..."
#        start_program
#    fi
#done
