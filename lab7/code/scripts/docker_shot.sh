#!/bin/bash
# Open a terminal on the desktop that shows the Docker setup, and grab the screen.
# The desktop session was started before evan joined the docker group, hence "sg docker".
cd $HOME/Desktop/LAB7
export DISPLAY=:0 XAUTHORITY=/run/user/1000/gdm/Xauthority DBUS_SESSION_BUS_ADDRESS=unix:path=/run/user/1000/bus
gnome-terminal --geometry=100x27+90+40 -- bash -c "
echo \"evan@evan:~\\\$ docker --version\"; docker --version
echo \"evan@evan:~\\\$ docker images\"; sg docker -c \"docker images\"
echo \"evan@evan:~\\\$ docker run --rm hello-world\"; sg docker -c \"docker run --rm hello-world\" | sed -n 1,10p
sleep 20"
sleep 9
scripts/shot.sh docker_terminal_full
