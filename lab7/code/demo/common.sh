# 演示脚本公共部分：窗口开在虚拟机桌面，每个脚本 10 秒内结束，输出只写 /tmp/lab7_demo
L=~/Desktop/LAB7
T=$L/results/traj                       # 报告用的轨迹文件
OUT=/tmp/lab7_demo; mkdir -p $OUT/orbslam $OUT/kimera $OUT/ldso
RH=$HOME
export DISPLAY=${DISPLAY:-:0}
[ -n "$XAUTHORITY" ] || export XAUTHORITY=/run/user/$(id -u)/gdm/Xauthority
[ -n "$DBUS_SESSION_BUS_ADDRESS" ] || export DBUS_SESSION_BUS_ADDRESS=unix:path=/run/user/$(id -u)/bus
gdbus call --session --dest org.gnome.ScreenSaver --object-path /org/gnome/ScreenSaver \
  --method org.gnome.ScreenSaver.SetActive false >/dev/null 2>&1      # 唤醒黑屏

T0=$(date +%s.%N)
# 离 10 秒还剩几秒（至少 1 秒）
left() { echo "x = 9.5 - ($(date +%s.%N) - $T0); if (x < 1) x = 1; x" | bc; }
title() { echo; echo -e "\e[1;36m== $* ==\e[0m"; }

# evo 弹窗：临时 HOME 里放一份 plot_backend=TkAgg 的设置，~/.evo 不改
EH=$OUT/evo_home; mkdir -p $EH/.evo
sed 's/"plot_backend": *"[^"]*"/"plot_backend": "TkAgg"/' $RH/.evo/settings.json > $EH/.evo/settings.json
cp $RH/.evo/assets_version $EH/.evo/ 2>/dev/null
evo() { HOME=$EH MPLCONFIGDIR=$RH/.cache/matplotlib "$L/evo_env/bin/$@"; }
# 弹出 evo 窗口，到 10 秒时自动关掉
evo_show() { HOME=$EH MPLCONFIGDIR=$RH/.cache/matplotlib timeout --foreground $(left) "$L/evo_env/bin/$@"; local r=$?; [ $r = 124 ] && r=0; return $r; }

# docker：和实验的 run_docker.sh 一样挂载数据集和参数，容器里跑镜像自带的命令
stop() { docker rm -f lab7demo >/dev/null 2>&1; xhost -si:localuser:root >/dev/null 2>&1; [ -n "$PG" ] && kill $PG 2>/dev/null; return 0; }
trap 'stop; exit 130' INT
dock() {
  stop; xhost +si:localuser:root >/dev/null
  docker run -d --name lab7demo -v /tmp/.X11-unix/X0:/tmp/.X11-unix/X0 \
    -v $RH/vnav/data:/datasets:ro -v $OUT:/output -v $L/lab9/params:/kimera_params:ro \
    -e DISPLAY --net=host $1:latest >/dev/null
  : > $OUT/$1.log; (docker logs -f lab7demo > $OUT/$1.log 2>&1 &)
}
# 显示日志里匹配 $2 的行，到 10 秒时关掉容器
follow() { timeout --foreground $(left) tail -n +1 -F $OUT/$1.log 2>/dev/null | grep --line-buffered -aE "$2" | cut -c1-110; stop; }
# 按标题挪窗口：move 标题 x y（负数表示贴右/下边）
move() {
  gdbus call --session --dest org.gnome.Shell --object-path /org/gnome/Shell --method org.gnome.Shell.Eval \
    "let W=global.stage.width,H=global.stage.height; global.get_window_actors().map(a=>a.meta_window).filter(w=>w.title=='$1').map(w=>{let r=w.get_frame_rect(); w.move_frame(true,$2<0?W-r.width:$2,$3<0?H-r.height:$3); return 1}).length" 2>/dev/null
}
# 等窗口出现再挪（后台用）
move_when_up() { for i in $(seq 25); do sleep 0.3; [[ $(move "$@") == *"'1'"* ]] && return; done; }
# 打开报告第 $1 页（PDF 页码），到 10 秒时关掉
page() { evince -i $1 $L/Lab7_Report.pdf >/dev/null 2>&1 & PG=$!; sleep $(left); stop; }
