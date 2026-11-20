cmake_minimum_required(VERSION 3.0.2)
project(eigen_catkin)

# LAB6 改动：原版从 GitHub 下载 Eigen；这里直接导出系统的 Eigen3（libeigen3-dev）
find_package(catkin REQUIRED)
find_package(Eigen3 REQUIRED)
catkin_package(INCLUDE_DIRS ${EIGEN3_INCLUDE_DIRS})
