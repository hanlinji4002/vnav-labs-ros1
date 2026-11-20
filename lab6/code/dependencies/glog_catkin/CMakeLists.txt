cmake_minimum_required(VERSION 3.0.2)
project(glog_catkin)

# LAB4 改动：原版构建时从 GitHub 下载 glog 源码；这里改用系统库 libgoogle-glog-dev
# LAB6：lab_6 直接用 gflags（DEFINE_bool 等），一并导出 libgflags
find_package(catkin REQUIRED)
find_path(GLOG_INCLUDE_DIR glog/logging.h)
find_library(GLOG_LIBRARY glog)
find_library(GFLAGS_LIBRARY gflags)
if(NOT GLOG_INCLUDE_DIR OR NOT GLOG_LIBRARY OR NOT GFLAGS_LIBRARY)
  message(FATAL_ERROR "glog/gflags not found: sudo apt install libgoogle-glog-dev")
endif()
catkin_package(LIBRARIES ${GLOG_LIBRARY} ${GFLAGS_LIBRARY})
