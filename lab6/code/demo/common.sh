# 演示脚本公共部分：独立 ROS master（随 roslaunch 一起关掉），窗口显示在虚拟机桌面
L=~/Desktop/LAB6
source $L/env.sh
export DISPLAY=${DISPLAY:-:0}
[ -n "$XAUTHORITY" ] || export XAUTHORITY=/run/user/$(id -u)/gdm/Xauthority
export ROS_MASTER_URI=http://localhost:11318
OUT=/tmp/lab6_demo; mkdir -p $OUT
BAG=$L/downloads/office_ros1.bag
# Ctrl-C：roslaunch 自己关掉所有节点，脚本记下来，不再往下跑
trap 'STOP=1' INT
# 运行 roslaunch，输出写日志；出错时显示日志末尾
run() { local log=$1; shift; roslaunch "$@" > $log 2>&1 || { [ -n "$STOP" ] || tail -20 $log; }; }
# results/stats.md 里方法名含 $1 的行（之前完整跑出的结果）
table() { head -2 $L/results/stats.md; grep -E "^\| ($1) " $L/results/stats.md; }
