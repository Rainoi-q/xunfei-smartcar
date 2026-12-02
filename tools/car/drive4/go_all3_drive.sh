#!/bin/bash
# 只发车（定位和录制另行完成）：起点→1号点→2号点→3号点
source /opt/ros/humble/setup.bash
source /home/wheeltec/wheeltec_ros2/install/setup.bash 2>/dev/null
cd /home/wheeltec
nohup env ROUTE=/home/wheeltec/drive4/route_all3.json START_LEG=0 \
    python3 /home/wheeltec/drive4/drive_v5.py > /tmp/drive_all3.log 2>&1 < /dev/null &
echo "GO_STARTED pid $!"
sleep 2
tail -n 6 /tmp/drive_all3.log
