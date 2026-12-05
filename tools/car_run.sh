#!/bin/bash
# 车上一键脚本：启动/停止/建图/存图/定位/录航点
#
# 用法（在车上的终端里）：
#   bash ~/smartcar_ws/tools/car_run.sh line      # 只跑巡线+感知+HUD（最常用）
#   bash ~/smartcar_ws/tools/car_run.sh navonly   # 底盘+雷达+彩色+nav2（录航点用，能遥控）
#   bash ~/smartcar_ws/tools/car_run.sh upper     # 在 navonly 之上再起感知/巡线/任务/HUD
#   bash ~/smartcar_ws/tools/car_run.sh nav       # 冷启动全部（感知+nav2，⑬）
#   bash ~/smartcar_ws/tools/car_run.sh map       # 建图：起 SLAM，走完按回车自动存图
#   bash ~/smartcar_ws/tools/car_run.sh pose 0 0 0    # 给 AMCL 初始位姿（x y yaw度）
#   bash ~/smartcar_ws/tools/car_run.sh record door_3 # 把车当前位置录成航点 door_3
#   bash ~/smartcar_ws/tools/car_run.sh url http://192.168.0.100:3000/api/food
#                                                # 不拿实物码，模拟扫到 URL 码
#   bash ~/smartcar_ws/tools/car_run.sh run       # 比赛流程：起点→1号点→墙码
#                                                # →加工区停5s→5号点等5s→巡线
#   bash ~/smartcar_ws/tools/car_run.sh stop      # 全停
#
# 为什么录航点要用 navonly：仲裁器 idle 时也会 20Hz 发零速，会跟遥控抢 /cmd_vel。
# navonly 里没有仲裁器，nav2 没有目标也不发速度，遥控才能干净地开。
#
# 建图约定：把车停在以后每次启动 nav2 的位置再建图，则之后 pose 永远是 0 0 0。

# 注意：不要开 set -u，ROS 的 setup.bash 会引用未定义变量，开了会直接退出
WS="$HOME/smartcar_ws"
MAP_YAML="$HOME/wheeltec_ros2/install/wheeltec_nav2/share/wheeltec_nav2/map/WHEELTEC.yaml"
# 场地参数（AMCL 自动定位到起点 + 过滤雷达 + 全局只用静态地图 + 0.3 m/s）：
#   python3 tools/make_cone_nav2_params.py <原参数> /tmp/nav2_field.yaml \
#       --vx-max 0.3 --scan-topic /scan_filtered --global-obstacle-layer off \
#       --initial-pose -0.777 -2.187 -170.1
#   NAV_PARAMS=/tmp/nav2_field.yaml bash tools/car_run.sh navonly
# 不指定时用厂家原参数（注意：原参数订 /scan，起点贴墙时可能规划失败）
NAV_PARAMS="${NAV_PARAMS:-$HOME/wheeltec_ros2/install/wheeltec_nav2/share/wheeltec_nav2/param/wheeltec_params/param_mini_mec.yaml}"

source /opt/ros/humble/setup.bash 2>/dev/null
source "$HOME/wheeltec_ros2/install/setup.bash" 2>/dev/null
source "$WS/install/setup.bash" 2>/dev/null
export ROS2CLI_NO_DAEMON=1

say() { echo -e "\033[1;32m[car_run]\033[0m $*"; }

stop_all() {
    say "停止所有 ROS 进程…"
    pkill -f 'ros2 launc[h]' 2>/dev/null
    pkill -f 'ros2 ru[n]' 2>/dev/null
    pkill -f '/opt/ros/humble/' 2>/dev/null
    pkill -f 'smartcar_ws/instal[l]' 2>/dev/null
    pkill -f 'wheeltec_ros2/instal[l]' 2>/dev/null
    pkill -f 'component_containe[r]' 2>/dev/null
    pkill -f 'slam_gmappin[g]' 2>/dev/null
    sleep 3
    # 反复 kill 后 FastDDS 共享内存会脏（现象：话题都在但收不到数据）
    rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null
    sudo -n rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null
    say "已停止"
}

start_sensors() {
    say "启动底盘+雷达+深度（等 14s）…"
    nohup ros2 launch turn_on_wheeltec_robot wheeltec_sensors.launch.py \
        > /tmp/car_sensors.log 2>&1 &
    sleep 14
}

start_color() {
    say "启动彩色相机 usb_cam（等 5s）…"
    nohup ros2 launch smartcar_bringup color_usbcam.launch.py \
        > /tmp/car_color.log 2>&1 &
    sleep 5
}

start_bringup() {
    say "启动比赛上层：感知/巡线/避障/任务/HUD/网页（等 20s）…"
    # 3000 端口的物品查询服务由 systemd qr-item-server 常驻，别再起第二个
    nohup ros2 launch smartcar_bringup bringup.launch.py start_web_video:=true \
        start_qr_server:=false > /tmp/car_bringup.log 2>&1 &
    sleep 20
}

start_scan_filter() {
    say "启动雷达过滤 /scan -> /scan_filtered（等 2s）…"
    nohup ros2 run scan_filter scan_filter_node \
        > /tmp/car_scan_filter.log 2>&1 &
    sleep 2
}

start_nav2() {
    say "启动 nav2（等 25s）…"
    nohup ros2 launch wheeltec_nav2 bringup_launch.py \
        map:="$MAP_YAML" params_file:="$NAV_PARAMS" \
        use_sim_time:=false autostart:=true use_composition:=False \
        > /tmp/car_nav2.log 2>&1 &
    sleep 25
}

show_url() {
    ip=$(hostname -I | awk '{print $1}')
    say "HUD/网页： http://$ip:8080/stream?topic=/hud/image"
    say "调试掩膜： http://$ip:8080/snapshot?topic=/perception/debug_image"
}

case "${1:-}" in
    line)
        stop_all
        start_sensors
        start_color
        start_bringup
        show_url
        # 巡线默认关闭（避免一上电就动），单跑巡线时显式打开
        say "单独巡线模式：打开巡线输出…"
        timeout 8 ros2 topic pub -r 2 -t 3 /control/line_enable \
            std_msgs/msg/Bool "{data: true}" > /dev/null 2>&1
        say "巡线就绪。发任务： ros2 topic pub --once /mission/start std_msgs/msg/String '{data: door_3}'"
        say "URL 码：      bash $0 url http://192.168.0.100:3000/api/food"
        ;;
    navonly)
        stop_all
        start_sensors
        start_color
        start_scan_filter
        start_nav2
        say "nav2 就绪（无仲裁器，可以遥控）。用厂家原参数时车停在建图起点就发： bash $0 pose 0 0 0"
        ;;
    upper)
        start_bringup
        show_url
        say "上层已起。发任务： ros2 topic pub --once /mission/start std_msgs/msg/String '{data: door_3}'"
        say "URL 码：      bash $0 url http://192.168.0.100:3000/api/food"
        ;;
    nav)
        stop_all
        start_sensors
        start_color
        start_scan_filter
        start_bringup
        start_nav2
        show_url
        say "nav2 就绪。用厂家原参数时若车停在建图起点： bash $0 pose 0 0 0"
        ;;
    map)
        stop_all
        say "启动 SLAM 建图…"
        nohup ros2 launch slam_gmapping slam_gmapping.launch.py \
            > /tmp/car_slam.log 2>&1 &
        sleep 15
        cat <<'EOT'

========== 建图操作 ==========
1) 另开一个终端：
     source ~/rosenv.sh
     ros2 run wheeltec_robot_keyboard wheeltec_keyboard
2) w/a/s/d 开，空格停。慢速（<0.3 m/s）沿场地四周绕一圈，回到起点。
3) 走完按空格停住，回到本终端按回车存图。
EOT
        read -r -p "按回车存图（Ctrl-C 放弃）…"
        map_dir=$(dirname "$MAP_YAML")
        cp -n "$map_dir/WHEELTEC.pgm" "$map_dir/WHEELTEC_orig.pgm" 2>/dev/null
        cp -n "$map_dir/WHEELTEC.yaml" "$map_dir/WHEELTEC_orig.yaml" 2>/dev/null
        say "已备份旧图（WHEELTEC_orig.*），保存新地图到 $MAP_YAML …"
        timeout 40 ros2 launch wheeltec_nav2 save_map.launch.py
        sleep 2
        stop_all
        say "地图已保存。启动导航： bash $0 nav"
        ;;
    pose)
        shift
        python3 "$WS/tools/set_initial_pose.py" "${1:-0}" "${2:-0}" "${3:-0}"
        ;;
    record)
        name="${2:-}"
        if [ -z "$name" ]; then
            say "用法： bash $0 record <航点名字>"; exit 1
        fi
        wp="$WS/src/smartcar_bringup/config/waypoints.yaml"
        if ! pgrep -f 'record_waypoin[t]' > /dev/null; then
            say "启动航点录制器（后台）…"
            nohup ros2 run waypoint_nav record_waypoint --ros-args \
                -p waypoints_file:="$wp" \
                > /tmp/car_record.log 2>&1 &
            sleep 4
        fi
        # FastDDS 发现慢，单发 --once 会丢（实测：同一录制器单发无反应、1Hz 连发必中）
        for _ in $(seq 1 10); do
            n=$(ros2 topic info /mission/record_waypoint 2>/dev/null \
                | awk '/Subscription count:/{print $3; exit}')
            [ -n "$n" ] && [ "$n" -ge 1 ] 2>/dev/null && break
            sleep 1
        done
        say "连发 3 次航点名 $name …"
        t0=$(stat -c %y "$wp" 2>/dev/null)
        timeout 20 ros2 topic pub -r 1 -t 3 /mission/record_waypoint \
            std_msgs/msg/String "{data: $name}" > /dev/null 2>&1
        sleep 1
        t1=$(stat -c %y "$wp" 2>/dev/null)
        if [ -n "$t1" ] && [ "$t1" != "$t0" ] && grep -q "^  ${name}: " "$wp"; then
            say "已录制航点 $name -> $(grep "^  ${name}: " "$wp" | sed 's/^ *//')"
        else
            say "⚠ 航点 $name 没写进文件！先看： tail -20 /tmp/car_record.log"
            say "  最常见原因：nav2/AMCL 没起来（没有 map->base_link），先 navonly + pose 0 0 0"
        fi
        ;;
    url)
        url="${2:-}"
        if [ -z "$url" ]; then
            say "用法： bash $0 url <http://host:3000/api/<key>>"; exit 1
        fi
        python3 "$WS/tools/publish_qr_url.py" --url "$url"
        ;;
    run)
        say "复位并发起比赛流程（起点→1号点→扫码→加工区停5s→5号点等5s→巡线）…"
        timeout 8 ros2 topic pub -r 2 -t 3 /mission/reset \
            std_msgs/msg/Bool "{data: true}" > /dev/null 2>&1
        sleep 1
        timeout 8 ros2 topic pub -r 2 -t 3 /mission/start \
            std_msgs/msg/String "{data: run}" > /dev/null 2>&1
        say "已发起。状态： ros2 topic echo /mission/status"
        say "中途停车：   bash $0 stop"
        ;;
    stop)
        stop_all
        ;;
    *)
        sed -n '4,16p' "$0"
        ;;
esac
