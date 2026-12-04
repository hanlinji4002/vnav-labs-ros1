#!/bin/bash
# 加分 1. 运行 LDSO：容器里跑 run_ldso.sh（单目直接法 + 回环），10 秒后关掉
source $(dirname $0)/common.sh
title "加分 1. LDSO 运行（5 分）  MH_01_easy，单目"
dock ldso
follow ldso 'Use fast loop|init success|taking frame [0-9]*00 '
echo "这几秒 LDSO 处理了 $(grep -ac 'taking frame' $OUT/ldso.log) 帧，关键帧 $(grep -ac 'marked as key frame' $OUT/ldso.log) 个"
