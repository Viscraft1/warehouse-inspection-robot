#!/bin/bash
# ==============================================================================
# Origincar 智慧医疗小车 导航主启动脚本 (交互式速度选择)
# 脚本路径: /root/digua/scripts/start_nav.sh
# ==============================================================================
set -e

# 1. 环境变量加载
source /opt/ros/humble/setup.bash 2>/dev/null || true
source /opt/tros/humble/setup.bash 2>/dev/null || true
source /userdata/dev_ws/install/setup.bash 2>/dev/null || true
source /root/racing_ws/install/setup.bash 2>/dev/null || true
source /root/digua/install/setup.bash 2>/dev/null || true

# 2. 路径定义
CONFIG_DIR="/root/digua/install/origincar_nav_standalone/share/origincar_nav_standalone/config"
if [ ! -d "$CONFIG_DIR" ]; then
    CONFIG_DIR="/root/digua/src/origincar_nav_standalone/config"
fi
MAPS_DIR="/root/digua/maps/real"

# 3. 交互式菜单选择 (支持传参或直接回车选择)
INPUT_MODE="$1"

if [ -z "$INPUT_MODE" ]; then
    echo "=========================================================="
    echo "       Origincar 智慧医疗小车 导航启动器"
    echo "=========================================================="
    echo " 请选择本次运行的速度模式 (输入数字 1-5, 直接回车默认 1):"
    echo "   [1] 默认模式 (standalone_params.yaml + costmap_global_routes.yaml) [默认]"
    echo "   [2] 高速模式 (standalone_params_fast.yaml + costmap_global_routes_fast.yaml)"
    echo "   [3] 中速-前半程 (standalone_params_medium_qian.yaml + costmap_global_routes_medium_qian.yaml)"
    echo "   [4] 中速-后半程 (standalone_params_medium_hou.yaml + costmap_global_routes_medium_hou.yaml)"
    echo "   [5] 低速模式 (standalone_params_low.yaml + costmap_global_routes_low.yaml)"
    echo "   [6] 极速模式 (standalone_params_max.yaml + costmap_global_routes_max.yaml)"
    echo "=========================================================="

    read -r -p "请输入模式编号 [1-6] (默认 1): " USER_CHOICE
    INPUT_MODE="${USER_CHOICE:-1}"
fi

USER_CHOICE=$(echo "$INPUT_MODE" | tr -d ' /\\')

case "$USER_CHOICE" in
    1|default|normal)
        MODE_NAME="默认模式 (Default)"
        PARAM_FILE="standalone_params.yaml"
        COSTMAP_ROUTES_FILE="costmap_global_routes.yaml"
        ;;
    2|fast)
        MODE_NAME="高速模式 (Fast)"
        PARAM_FILE="standalone_params_fast.yaml"
        COSTMAP_ROUTES_FILE="costmap_global_routes_fast.yaml"
        ;;
    3|medium_qian|mid_qian|qian)
        MODE_NAME="中速-前半程 (Medium Qian)"
        PARAM_FILE="standalone_params_medium_qian.yaml"
        COSTMAP_ROUTES_FILE="costmap_global_routes_medium_qian.yaml"
        ;;
    4|medium_hou|mid_hou|hou)
        MODE_NAME="中速-后半程 (Medium Hou)"
        PARAM_FILE="standalone_params_medium_hou.yaml"
        COSTMAP_ROUTES_FILE="costmap_global_routes_medium_hou.yaml"
        ;;
    5|low|slow)
        MODE_NAME="低速模式 (Low)"
        PARAM_FILE="standalone_params_low.yaml"
        COSTMAP_ROUTES_FILE="costmap_global_routes_low.yaml"
        ;;
    6|max)
        MODE_NAME="极速模式 (Max)"
        PARAM_FILE="standalone_params_max.yaml"
        COSTMAP_ROUTES_FILE="costmap_global_routes_max.yaml"
        ;;
    *)
        echo "未识别的输入 [$USER_CHOICE]，自动使用默认模式。"
        MODE_NAME="默认模式 (Default)"
        PARAM_FILE="standalone_params.yaml"
        COSTMAP_ROUTES_FILE="costmap_global_routes.yaml"
        ;;
esac

TARGET_PARAM_PATH="$CONFIG_DIR/$PARAM_FILE"
TARGET_COSTMAP_ROUTES="$MAPS_DIR/$COSTMAP_ROUTES_FILE"

# 若 standalone_params 文件为空，回退到默认（保持对应的 costmap_routes 不变）
if [ ! -f "$TARGET_PARAM_PATH" ] || [ ! -s "$TARGET_PARAM_PATH" ]; then
    echo "----------------------------------------------------------"
    echo "提示: 参数文件 [$PARAM_FILE] 暂为空白，"
    echo "      自动回退到 [standalone_params.yaml] 确保小车正常运行。"
    TARGET_PARAM_PATH="$CONFIG_DIR/standalone_params.yaml"
fi

# 若对应 costmap_routes 文件不存在，回退到默认路由文件
if [ ! -f "$TARGET_COSTMAP_ROUTES" ]; then
    echo "----------------------------------------------------------"
    echo "提示: 路由文件 [$COSTMAP_ROUTES_FILE] 不存在，"
    echo "      自动回退到 [costmap_global_routes.yaml]。"
    TARGET_COSTMAP_ROUTES="$MAPS_DIR/costmap_global_routes.yaml"
fi

echo "----------------------------------------------------------"
echo " [运行模式确认]"
echo "   * 模式名称: $MODE_NAME"
echo "   * 参数文件: $TARGET_PARAM_PATH"
echo "   * 路由文件: $TARGET_COSTMAP_ROUTES"
echo "----------------------------------------------------------"

# 4. 启动导航 (exec 接管进程，Ctrl+C 由 ROS2 官方优雅处理)
echo "正在启动导航系统..."
exec ros2 launch origincar_bringup real_navigation.launch.py \
    use_standalone_nav:=true \
    controller_id:=PurePursuit \
    gui:=true \
    global_planner_executable:=costmap_global_planner_node \
    local_planner_mode:=rollout \
    standalone_params_file:="$TARGET_PARAM_PATH" \
    costmap_routes_file:="$TARGET_COSTMAP_ROUTES"
