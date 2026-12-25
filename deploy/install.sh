#!/bin/bash
# ==============================================================================
# Digua 巡检 —— 开机自启一键安装 / 卸载
#
# 用法：
#   sudo bash /root/digua/deploy/install.sh              安装并立即启动
#   sudo bash /root/digua/deploy/install.sh --no-start   只装自启，不立刻启动
#   sudo bash /root/digua/deploy/install.sh --uninstall  卸载，恢复原状
#   sudo bash /root/digua/deploy/install.sh --status     查看运行状态
#
# 安装后启用两个 systemd 服务：
#   digua-nav.service  导航栈，开机自动拉起并停在待命状态（不会自己开跑）
#   digua-web.service  网页控制台，手机浏览器打开 http://<车IP>:8080
#
# 本脚本只向 /etc/systemd/system/ 写入两个服务文件，不改动仓库里的任何代码。
# 卸载会把这两个文件一并删除，系统回到安装前的状态。
# ==============================================================================

set -e

REPO_DIR="/root/digua"
DEPLOY_DIR="$REPO_DIR/deploy"
UNIT_DIR="/etc/systemd/system"
SERVICES=("digua-nav" "digua-web")

RED=$'\033[31m'; GREEN=$'\033[32m'; YELLOW=$'\033[33m'; CYAN=$'\033[36m'; DIM=$'\033[2m'; NC=$'\033[0m'

info() { echo "${CYAN}[信息]${NC} $*"; }
ok()   { echo "${GREEN}[成功]${NC} $*"; }
warn() { echo "${YELLOW}[注意]${NC} $*"; }
fail() { echo "${RED}[失败]${NC} $*" >&2; exit 1; }

require_root() {
    if [ "$(id -u)" -ne 0 ]; then
        fail "需要 root 权限，请用 sudo 重新执行本脚本"
    fi
}

print_access_hint() {
    echo
    info "手机访问地址（确保手机和小车在同一网络）："
    local ips found=0 ip
    ips=$(hostname -I 2>/dev/null || true)
    for ip in $ips; do
        case "$ip" in
            *:*|127.*) continue ;;
        esac
        echo "    http://$ip:8080"
        found=1
    done
    if [ "$found" -eq 0 ]; then
        echo "    （暂时读不到 IP，可用 ip -4 addr 自行查看）"
    fi
    echo
    echo "${DIM}  若 8080 已被占用，改端口的方法：${NC}"
    echo "${DIM}    编辑 $UNIT_DIR/digua-web.service 里的 -p port:=8080${NC}"
    echo "${DIM}    然后 systemctl daemon-reload && systemctl restart digua-web${NC}"
}

do_status() {
    for svc in "${SERVICES[@]}"; do
        echo
        echo "=============== ${svc}.service ==============="
        if [ -f "$UNIT_DIR/${svc}.service" ]; then
            systemctl status "${svc}.service" --no-pager -l 2>/dev/null | head -n 12 || true
        else
            warn "未安装"
        fi
    done
    echo
    echo "${DIM}最近日志： journalctl -u digua-nav -n 50 --no-pager${NC}"
    echo "${DIM}          journalctl -u digua-web -n 50 --no-pager${NC}"
}

do_uninstall() {
    require_root
    info "开始卸载……"

    for svc in "${SERVICES[@]}"; do
        if [ -f "$UNIT_DIR/${svc}.service" ]; then
            systemctl stop "${svc}.service" 2>/dev/null || true
            systemctl disable "${svc}.service" 2>/dev/null || true
            rm -f "$UNIT_DIR/${svc}.service"
            info "已停止、禁用并移除 ${svc}.service"
        else
            warn "${svc}.service 未安装，跳过"
        fi
    done

    systemctl daemon-reload
    systemctl reset-failed 2>/dev/null || true

    ok "卸载完成，开机自启已取消。"
    echo "${DIM}  deploy/ 目录与脚本本身保留，随时可重新安装。${NC}"
}

do_install() {
    local autostart_now="$1"
    require_root

    [ -d "$REPO_DIR" ] || fail "找不到工作区 $REPO_DIR"
    [ -f "$DEPLOY_DIR/web_control.py" ] || fail "找不到 $DEPLOY_DIR/web_control.py"
    [ -f "$REPO_DIR/scripts/start_nav.sh" ] || fail "找不到 $REPO_DIR/scripts/start_nav.sh"
    command -v python3 >/dev/null 2>&1 || fail "系统里没有 python3"
    [ -f /opt/ros/humble/setup.bash ] || fail "找不到 /opt/ros/humble/setup.bash，ROS 2 Humble 是否已装好？"

    # 从 Windows 拷过来的文件常丢可执行位，这里补一下
    chmod +x "$DEPLOY_DIR/web_control.py" 2>/dev/null || true
    chmod +x "$REPO_DIR/scripts/start_nav.sh" 2>/dev/null || true

    info "写入 systemd 服务……"
    for svc in "${SERVICES[@]}"; do
        cp -f "$DEPLOY_DIR/${svc}.service" "$UNIT_DIR/${svc}.service"
        info "已写入 $UNIT_DIR/${svc}.service"
    done

    systemctl daemon-reload
    for svc in "${SERVICES[@]}"; do
        systemctl enable "${svc}.service" >/dev/null
        info "已设置开机自启：${svc}.service"
    done

    if [ "$autostart_now" = "yes" ]; then
        info "立即启动服务（导航栈要几十秒才真正就绪）……"
        systemctl restart digua-nav.service
        systemctl restart digua-web.service
    fi

    ok "安装完成。"
    print_access_hint
    echo "${DIM}  查看状态： sudo bash $0 --status${NC}"
    echo "${DIM}  跟随日志： journalctl -u digua-nav -f${NC}"
    echo "${DIM}  取消自启： sudo bash $0 --uninstall${NC}"
}

main() {
    case "${1:-}" in
        --uninstall|-u)  do_uninstall ;;
        --status|-s)     do_status ;;
        --no-start)      do_install "no" ;;
        ""|--install|-i) do_install "yes" ;;
        -h|--help)       sed -n '2,17p' "$0" | sed 's/^# \{0,1\}//' ;;
        *)               fail "未知参数：$1（可用 --help 查看用法）" ;;
    esac
}

main "$@"
