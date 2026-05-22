cmake_minimum_required(VERSION 3.0.2)
project(yolo)

## Compile as C++11, supported in ROS Kinetic and newer
# add_compile_options(-std=c++11)

## Find catkin macros and libraries
## if COMPONENTS list like find_package(catkin REQUIRED COMPONENTS xyz)
## is used, also find other catkin packages
find_package(catkin REQUIRED COMPONENTS
  std_msgs
  roscpp
  rospy
  std_msgs
  cv_bridge
  ${ROS_DEPENDENCIES}
)

## System dependencies are found with CMake's conventions
# find_package(Boost REQUIRED COMPONENTS system)
find_package(OpenCV REQUIRED)


catkin_package(
#  INCLUDE_DIRS include
#  LIBRARIES yolo
#  CATKIN_DEPENDS roscpp rospy std_msgs
#  DEPENDS system_lib
)

###########
## Build ##
###########

## Specify additional locations of header files
## Your package locations should be listed before other locations
include_directories(
  include/yolo
  ${catkin_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
)



add_library(libcJSON SHARED src/cJSON.c)



add_executable(detect_node src/detect_node.cpp)
add_executable(take_img_node src/take_img_node.cpp)
add_executable(data_get_node src/data_get_node.cpp)

add_definitions(-DWITH_V4L)



target_link_libraries(detect_node
  ${catkin_LIBRARIES}
  libcJSON
)


target_link_libraries(take_img_node 
  ${catkin_LIBRARIES}
  ${OpenCV_LIBS}
)

target_link_libraries(data_get_node 
  ${catkin_LIBRARIES}
  ${OpenCV_LIBS}
)


catkin_install_python(PROGRAMS
  scripts/demo.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

catkin_install_python(PROGRAMS
  scripts/img_detect_demo.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

