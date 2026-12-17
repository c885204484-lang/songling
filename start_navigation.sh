#!/usr/bin/env bash

navigation_url=http://127.0.0.1:8080/simple
workspace=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P) || exit 1
can_ports=()
restore_can=false

show_error() {
    local message=$1
    printf '%s\n' "$message" >&2
    if [[ -n ${DISPLAY:-}${WAYLAND_DISPLAY:-} ]]; then
        if command -v zenity >/dev/null; then
            zenity --error --title='松灵导航' --text="$message" 2>/dev/null || true
        elif command -v xmessage >/dev/null; then
            xmessage -center "$message" 2>/dev/null || true
        fi
    fi
}

fail() {
    show_error "$1"
    exit 1
}

if [[ ${1:-} == --from-file-manager ]]; then
    [[ ${2:-} -ef "$workspace/start_navigation.sh" ]] || fail '请双击工作区中的 start_navigation.sh。'
    shift 2
fi

# Only undo link changes made by this launch. Never reconfigure an active bus.
cleanup_can() {
    if [[ $restore_can == true ]]; then
        sudo -n ip link set dev "$port_name" down &&
            sudo -n ip link set dev "$port_name" type can listen-only off ||
            show_error "请检查 $port_name 是否已关闭。"
    fi
}
trap cleanup_can EXIT

start_mxes_listener() {
    local details flags
    if ! details=$(ip -details link show dev "$port_name" 2>/dev/null); then
        echo "未检测到 $port_name，启动地图并等待 CAN 接口。"
        return
    fi
    flags=${details#*<}
    flags=${flags%%>*}
    if [[ ,$flags, == *,UP,* ]]; then
        echo "$port_name 已启用，沿用现有配置，仅接收反馈。"
        return
    fi
    if ! sudo -n ip link set dev "$port_name" type can bitrate "$bitrate" listen-only on; then
        echo "无法配置 $port_name 只听模式，启动地图并等待接口启用。" >&2
        return
    fi
    restore_can=true
    if ! ip -details link show dev "$port_name" | grep -q LISTEN-ONLY; then
        fail "$port_name 未进入只听模式。"
    fi
    if ! sudo -n ip link set dev "$port_name" up; then
        echo "$port_name 启用失败，继续启动地图。" >&2
    fi
}

watch_navigation() {
    local port page_opened=false page_deadline=$((SECONDS + 60))
    local -A missing=()

    while kill -0 "$launch_pid" 2>/dev/null; do
        for port in "${can_ports[@]}"; do
            if ip link show dev "$port" >/dev/null 2>&1; then
                unset 'missing[$port]'
            elif [[ -z ${missing[$port]:-} ]]; then
                missing[$port]=1
                show_error "CAN 接口 $port 已丢失，请检查连接。" &
            fi
        done

        if [[ $page_opened == false ]]; then
            if curl --noproxy '*' --fail --silent --max-time 2 --output /dev/null "$navigation_url"; then
                echo "导航页面 $navigation_url"
                if [[ -n ${DISPLAY:-}${WAYLAND_DISPLAY:-} ]] && command -v firefox >/dev/null; then
                    firefox --new-tab "$navigation_url" &
                fi
                page_opened=true
            elif ((page_deadline && SECONDS >= page_deadline)); then
                show_error "导航页面在 60 秒内未就绪。请检查此终端中的 ROS 日志。" &
                page_deadline=0
            fi
        fi
        sleep 1
    done
}

cd "$workspace" || fail '无法进入工作区。'
mode=${1:---mxes}
case "$mode" in
    --mxes)
        port_name=${2:-can0}
        bitrate=${3:-500000}
        [[ $port_name =~ ^can[0-9]+$ && $bitrate =~ ^(500000|1000000)$ && $# -le 3 ]] ||
            fail '用法：./start_navigation.sh --mxes can0 500000'
        ;;
    --hunter|--preview)
        (( $# == 1 )) || fail '该模式不接受额外参数。'
        ;;
    *) fail '用法：./start_navigation.sh [--mxes [CAN接口 [500000|1000000]] | --preview | --hunter]' ;;
esac
source /opt/ros/humble/setup.bash || fail '无法加载 ROS 2 Humble 环境。'
source install/setup.bash || fail '无法加载 songling_ws 环境。'
if curl --noproxy '*' --silent --max-time 2 --output /dev/null "$navigation_url"; then
    fail '本机 8080 端口已有网页服务，请关闭该服务后再启动导航。'
fi

launch_args=(gps_navigation.launch.py use_offline_map:=True)
case "$mode" in
    --mxes)
        echo "美信双驱只读联调 · $port_name · 运动关闭"
        start_mxes_listener
        launch_args+=(use_hunter_base:=False offline_enable_motion:=False
                      use_lidar:=False "mxes_interface:=$port_name")
        if [[ ! -c /dev/wheeltec_gnss ]]; then
            echo '未检测到 G90 串口，接入后请重新启动脚本。'
            launch_args+=(start_gps_driver:=False)
        fi
        ;;
    --preview)
        export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=93
        launch_args=(offline_navigation.launch.py demo:=true sample_map:=true
                     use_lidar:=false enable_motion:=false
                     "store:=$HOME/.local/share/songling/offline_maps/mxes_demo"
                     "vehicle_preview_file:=$workspace/src/songling_navigation/config/large_vehicle_preview.yaml")
        ;;
    --hunter)
        can_ports=(can0)
        details=$(ip -details link show dev can0) || fail 'Hunter 小车需要 can0。'
        if [[ $details == *LISTEN-ONLY* ]]; then
            fail 'can0 处于只听模式，请检查小车 CAN 配置。'
        fi
        if [[ $details != *"bitrate 500000 "* || ! $details =~ [\<,]UP[,\>] ]]; then
            sudo ip link set dev can0 down || fail '无法关闭 can0。'
            sudo ip link set dev can0 up type can bitrate 500000 || fail '无法启用 Hunter 的 can0。'
        fi
        launch_args+=(use_hunter_base:=True offline_enable_motion:=True)
        ;;
esac

env --default-signal=INT ros2 launch songling_navigation "${launch_args[@]}" </dev/null &
launch_pid=$!
watch_navigation &
watch_pid=$!

stop_watcher() {
    kill "$watch_pid" 2>/dev/null || true
    wait "$watch_pid" 2>/dev/null || true
}

stop_navigation() {
    trap '' INT TERM
    stop_watcher
    kill -INT "$launch_pid" 2>/dev/null || true
    wait "$launch_pid" 2>/dev/null
    exit "$1"
}

trap 'stop_navigation 130' INT
trap 'stop_navigation 143' TERM
wait "$launch_pid"
launch_status=$?
stop_watcher
if ((launch_status != 0)); then
    show_error "导航启动进程已退出，状态码 $launch_status。请检查此终端中的 ROS 日志。"
fi
exit "$launch_status"
