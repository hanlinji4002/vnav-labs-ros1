# 公共环境：独立 ROS master（不影响别的实验）+ VM 桌面显示
L=~/Desktop/LAB6
source $L/env.sh
export DISPLAY=:0
export ROS_MASTER_URI=http://localhost:11316
G=$L/results/logs; F=$L/results/figures; mkdir -p $G $F $L/ros_home
BAG=$L/downloads/office_ros1.bag
