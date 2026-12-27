cmake_minimum_required(VERSION 3.0.2)
project(decomp_ros_utils)
find_package(catkin REQUIRED COMPONENTS decomp_ros_msgs roscpp)
catkin_package(INCLUDE_DIRS include CATKIN_DEPENDS decomp_ros_msgs roscpp)
