#!/bin/bash
# LAB6 下载：在 Mac 终端运行，可重复运行（断点续传，做完的跳过）
#   bash download_lab6.sh opengv   # OpenGV 源码，约 6 MB
#   bash download_lab6.sh data     # 数据集 8.6 GB -> 转成 ROS 1 bag -> 传到 VM
set -e
VM=evan@192.168.64.5
REMOTE=Desktop/LAB6/downloads
D=~/Downloads/lab6_data
mkdir -p "$D"; cd "$D"
ssh "$VM" "mkdir -p $REMOTE"

send() {  # 本地文件 -> VM（先传 .part 再改名）
  if ssh "$VM" "test -f $REMOTE/$1"; then echo "VM 上已有 $1，跳过"; return; fi
  echo "== 传到 VM: $1"
  scp "$1" "$VM:$REMOTE/$1.part"
  ssh "$VM" "mv $REMOTE/$1.part $REMOTE/$1"
}

case "$1" in
opengv)
  curl -L --fail --retry 5 -o opengv-master.tar.gz https://codeload.github.com/ethz-asl/opengv/tar.gz/refs/heads/master
  send opengv-master.tar.gz
  ;;
data)
  # 1. 数据集 zip（Google Drive，8.6 GB）。整文件下载会被 "Quota exceeded" 拦下，
  #    小的 Range 请求（8 MB）大多能过：分块下载，4 路并行，下完的块跳过，被拦就等几秒重试。
  #    用自己 Drive 里的副本（共享为"知道链接的任何人"）：ID=<副本的文件 ID> bash download_lab6.sh data
  #    用浏览器下好的：~/Downloads 里大小正好 8574812697 字节的 zip（名字随意），脚本直接用
  Z=vnav-lab6-office.zip
  export SIZE=8574812697 CH=$((8*1024*1024))
  export URL="https://drive.usercontent.google.com/download?id=${ID:-1TohOnfjR_FKf_y9wYTEkmv-XCuFPFRPt}&export=download&confirm=t"
  B=$(find ~/Downloads -maxdepth 1 -name "*.zip" -size ${SIZE}c | head -1)
  [ -n "$B" ] && [ ! -f $Z ] && { echo "== 用浏览器下好的 $B"; mv "$B" $Z; rm -rf parts parts8m; }
  if [ -n "$ID" ] && [ "$(stat -f %z $Z 2>/dev/null)" != "$SIZE" ]; then
    echo "== 从你的副本整包下载（可断点续传）"
    curl -L --fail -C - --retry 10 --retry-delay 5 -o $Z.part "$URL"
    [ "$(stat -f %z $Z.part)" = "$SIZE" ] || { echo "大小不对：$(head -c 300 $Z.part | grep -o '<title>[^<]*')"; rm -f $Z.part; exit 1; }
    mv $Z.part $Z
  fi
  if [ "$(stat -f %z $Z 2>/dev/null)" != "$SIZE" ]; then
    rm -rf $Z $Z.done parts; mkdir -p parts8m
    NP=$(( (SIZE - 1) / CH + 1 ))
    echo "== 下载 ${Z}（8.6 GB，$NP 块，每块 8 MB）"
    fetch() {  # 下载第 $1 块，大小不对（被拦时拿到的是 2 KB 网页）就等一下重试
      local s=$(($1 * CH)) e=$(($1 * CH + CH - 1)) f=parts8m/p$(printf %04d $1)
      [ $e -ge $SIZE ] && e=$((SIZE - 1))
      for try in $(seq 30); do
        [ "$(stat -f %z $f 2>/dev/null)" = "$((e - s + 1))" ] && return 0
        curl -s -m 300 -r $s-$e -o $f "$URL" || true
        [ "$(stat -f %z $f 2>/dev/null)" = "$((e - s + 1))" ] || sleep $((try < 10 ? try : 10))
      done
      [ "$(stat -f %z $f 2>/dev/null)" = "$((e - s + 1))" ] && return 0
      echo "块 $1 30 次都失败"; return 1
    }
    export -f fetch
    ( while sleep 30; do echo "  $(ls parts8m | wc -l | tr -d ' ')/$NP 块，$(du -sh parts8m | cut -f1)"; done ) &
    PROG=$!
    seq 0 $((NP - 1)) | xargs -P 4 -I{} bash -c 'fetch {}' || { kill $PROG; echo "有块没下完，过一会儿重跑本命令（已下的块会保留）"; exit 1; }
    kill $PROG
    cat parts8m/p* > $Z.tmp
    [ "$(stat -f %z $Z.tmp)" = "$SIZE" ] || { rm -f $Z.tmp; echo "拼接后大小不对，重跑本命令"; exit 1; }
    mv $Z.tmp $Z && rm -rf parts8m
  fi
  # 2. 解压到 unz/（Python zipfile，支持 >4 GB 的 zip64）
  [ -f unz.done ] || { rm -rf unz; mkdir unz; /opt/homebrew/bin/python3.11 -m zipfile -e $Z unz; touch unz.done; }
  SRC=$(dirname "$(find unz -name metadata.yaml | head -1)")
  echo "== ROS 2 bag: $SRC"
  # 3. rosbags 装在独立 venv（0.11.9 需要 Python >= 3.10）
  [ -x venv/bin/rosbags-convert ] || { /opt/homebrew/bin/python3.11 -m venv venv; venv/bin/pip install rosbags==0.11.9; }
  # 4. ROS 2 -> ROS 1，只要 lab6 用到的话题（全部 20 GB，VM 放不下；这些约 9.4 GB）
  if [ ! -f office_ros1.bag ]; then
    echo "== 转换成 ROS 1 bag（几分钟）"
    rm -f tmp_office_ros1.bag
    venv/bin/rosbags-convert --src "$SRC" --dst tmp_office_ros1.bag --include-topic \
      /tesse/odom /tesse/left_cam/rgb/image_raw /tesse/left_cam/camera_info \
      /tesse/depth_cam/mono/image_raw /tesse/depth_cam/camera_info /clock
    mv tmp_office_ros1.bag office_ros1.bag
  fi
  ls -lh office_ros1.bag
  # 5. 检查 VM 空间后传过去
  need=$(stat -f %z office_ros1.bag)
  free=$(ssh "$VM" "df -B1 --output=avail ~ | tail -1")
  if [ "$need" -gt $((free - 2*1024*1024*1024)) ]; then
    echo "VM 剩余空间不够（需要 $need 字节，剩 $free），先别传"; exit 1
  fi
  send office_ros1.bag
  ;;
*)
  echo "用法: bash $0 opengv | data"; exit 1 ;;
esac
echo "完成: $1"
