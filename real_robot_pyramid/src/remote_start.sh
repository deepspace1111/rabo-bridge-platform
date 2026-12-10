#!/bin/bash
cd /home/liboshi/robot || exit 1
source ./setup_humble.sh >/dev/null 2>&1
cd sub_workspace/work/pyramid_task || exit 1
pkill -f robotd.py 2>/dev/null
rm -f logs/robotd_cmd.json logs/robotd_status.json
setsid nohup python3 robotd.py > logs/robotd.out 2>&1 < /dev/null &
sleep 2
pgrep -af robotd.py
echo "---"
cat logs/robotd_status.json 2>/dev/null
echo "---out---"
tail -5 logs/robotd.out 2>/dev/null
