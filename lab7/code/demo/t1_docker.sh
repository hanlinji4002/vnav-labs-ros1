#!/bin/bash
# 1. Docker 安装并构建环境：版本、三个镜像、hello-world 测试容器
source $(dirname $0)/common.sh
title "团队 1. Docker 安装并构建相关环境（10 分）"
docker --version
echo
docker images --format 'table {{.Repository}}:{{.Tag}}\t{{.Size}}\t{{.CreatedSince}}' | grep -E 'REPOSITORY|orbslam|kimera|ldso'
echo
docker run --rm hello-world | grep -m1 Hello
