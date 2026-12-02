#!/bin/bash
# 起点 → 直达车位 → 泊入（不经过一号点）
source /opt/ros/humble/setup.bash
source /home/wheeltec/wheeltec_ros2/install/setup.bash 2>/dev/null
cd /home/wheeltec
echo "== localize =="
python3 localize_scan.py set
rc=$?
if [ $rc -ne 0 ]; then echo "DEMO_ABORT localize rc=$rc"; exit $rc; fi
sleep 3
echo "== drive direct to park approach =="
env ROUTE=/home/wheeltec/drive4/route_direct_park.json START_LEG=0 \
    python3 /home/wheeltec/drive4/drive_v5.py
rc=$?
echo "DRIVE_DONE rc=$rc"
if [ $rc -ne 0 ]; then echo "DEMO_ABORT drive rc=$rc"; exit $rc; fi
echo "== park into bay =="
python3 /tmp/park_odom.py /home/wheeltec/drive4/park_bay.json 0.04 /tmp/park_final.jpg
rc=$?
echo "PARK_DONE rc=$rc"
echo "DEMO_FINISHED rc=$rc"
exit $rc
