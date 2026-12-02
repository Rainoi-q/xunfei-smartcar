#!/bin/bash
# 起点 → 2 号点车位前（直达，不经 1 号点）。到站停车后等待泊车三段。
source /opt/ros/humble/setup.bash
source /home/wheeltec/wheeltec_ros2/install/setup.bash 2>/dev/null
source /home/wheeltec/smartcar_ws/install/setup.bash 2>/dev/null
cd /home/wheeltec
echo "== localize (global scan match) =="
python3 localize_scan.py set
rc=$?
if [ $rc -ne 0 ]; then echo "DEMO_ABORT localize rc=$rc"; exit $rc; fi
sleep 3
echo "== drive direct to park standoff =="
env ROUTE=/home/wheeltec/drive4/route_direct_park.json START_LEG=0 \
    python3 /home/wheeltec/drive4/drive_v5.py
rc=$?
echo "DRIVE_DONE rc=$rc"
exit $rc
