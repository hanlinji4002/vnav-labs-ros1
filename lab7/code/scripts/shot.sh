#!/bin/bash
# Grab the whole VM desktop into shots/<name>.png
export DISPLAY=:0 XAUTHORITY=/run/user/1000/gdm/Xauthority
S=$(xrandr | awk "/\*/{print \$1; exit}")
ffmpeg -loglevel error -y -f x11grab -video_size $S -i :0 -frames:v 1 $HOME/Desktop/LAB7/shots/$1.png
