#!/bin/bash
# 一键：在起点全局定位（带匹配分数校验）→ 跑 leg1（起点→1号点）
# 车不在场地/扫描对不上地图时会 BAD_MATCH 拒绝，不会乱发位姿、不会开车。
source /opt/ros/humble/setup.bash
source /home/wheeltec/wheeltec_ros2/install/setup.bash 2>/dev/null
cd /home/wheeltec

echo "== localize =="
python3 localize_scan.py set
rc=$?
if [ $rc -ne 0 ]; then
    echo "GO_ABORT localize rc=$rc"
    exit $rc
fi

sleep 3
python3 /tmp/tfchk.py

echo "== launch drive_v5 leg1 =="
nohup env ROUTE=/home/wheeltec/drive4/route_leg1.json START_LEG=0 \
    python3 /home/wheeltec/drive4/drive_v5.py > /tmp/drive_leg1.log 2>&1 < /dev/null &
echo "GO_STARTED pid $!"
sleep 3
tail -n 12 /tmp/drive_leg1.log
