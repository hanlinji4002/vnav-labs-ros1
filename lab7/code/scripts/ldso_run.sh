#!/bin/bash
# Run LDSO with its viewer. The viewer keeps the program alive after the sequence,
# so the container is stopped once results.txt has been written.
cd $HOME/Desktop/LAB7
LAB=$HOME/Desktop/LAB7/lab9
export DISPLAY=:0 XAUTHORITY=/run/user/1000/gdm/Xauthority
xhost +si:localuser:root
docker rm -f ldso_run >/dev/null 2>&1
rm -f $LAB/output/ldso/results.txt $LAB/output/ldso/results.txt.noloop
docker run -d --name ldso_run \
    -v /tmp/.X11-unix/X0:/tmp/.X11-unix/X0 \
    -v $HOME/vnav/data:/datasets:ro \
    -v $LAB/output:/output:rw \
    -e DISPLAY --net=host ldso:latest
i=1
while [ ! -s $LAB/output/ldso/results.txt ] && [ -n "$(docker ps -q -f name=ldso_run)" ] && [ $i -lt 90 ]; do
  sleep 15; scripts/shot.sh ldso_t$i; i=$((i+1))
done
sleep 6; scripts/shot.sh ldso_final
docker logs ldso_run > logs/ldso_run.log 2>&1
docker stop -t 3 ldso_run >/dev/null
xhost -si:localuser:root
echo "ldso_run finished after $i screenshots"
