#!/bin/bash
# Same docker run as lab9/run_docker.sh, without sudo/-it so it can run detached. Usage: run_bg.sh orbslam|kimera
NAME=$1
LAB=$HOME/Desktop/LAB7/lab9
OUT=${OUT:-$LAB/output}
export DISPLAY=:0 XAUTHORITY=/run/user/1000/gdm/Xauthority
xhost +si:localuser:root
docker rm -f ${NAME}_run >/dev/null 2>&1
docker run --name ${NAME}_run \
    -v /tmp/.X11-unix/X0:/tmp/.X11-unix/X0 \
    -v $HOME/vnav/data:/datasets:ro \
    -v $OUT:/output:rw \
    -v $LAB/params:/kimera_params:ro \
    -e DISPLAY \
    --net=host \
    -t ${NAME}:latest
echo "EXIT CODE $?"
xhost -si:localuser:root
