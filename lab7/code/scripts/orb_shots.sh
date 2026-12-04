#!/bin/bash
# Second ORB-SLAM3 run only for screenshots: switch the map viewer to "Follow Camera" + "Top View", output kept apart.
cd $HOME/Desktop/LAB7
export DISPLAY=:0 XAUTHORITY=/run/user/1000/gdm/Xauthority
mkdir -p results/orb_run2_out/orbslam
OUT=$HOME/Desktop/LAB7/results/orb_run2_out scripts/run_bg.sh orbslam > logs/orbslam_run2.log 2>&1 &
sleep 50
scripts/raise.sh "Map Viewer"; sleep 1
python3 scripts/click.py 87 81; sleep 1      # Follow Camera
python3 scripts/click.py 160 135; sleep 2    # Top View
(sleep 45; scripts/raise.sh "Map Viewer" >/dev/null; sleep 1; python3 scripts/click.py 160 135) &
i=1
while [ -n "$(docker ps -q -f name=orbslam_run)" ] && [ $i -lt 12 ]; do
  scripts/raise.sh "Map Viewer" >/dev/null; sleep 1.2; scripts/shot.sh orb2_map_t$i
  scripts/raise.sh "Current Frame" >/dev/null; sleep 1.2; scripts/shot.sh orb2_frame_t$i
  i=$((i+1)); sleep 17
done
wait
echo done
