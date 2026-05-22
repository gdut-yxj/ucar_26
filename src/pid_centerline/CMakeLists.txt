cmake_minimum_required(VERSION 3.0.2)
project(pid_centerline)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  geometry_msgs
  sensor_msgs
  image_transport
  cv_bridge
  # dynamic_reconfigure
)

find_package(OpenCV REQUIRED)

# generate_dynamic_reconfigure_options(
#   cfg/PID.cfg
# )

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES ${PROJECT_NAME}
  CATKIN_DEPENDS 
  std_msgs
    roscpp 
    geometry_msgs 
    sensor_msgs 
    image_transport 
    cv_bridge
  DEPENDS OpenCV
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
)

add_executable(pid_centerline src/main.cpp)
target_link_libraries(pid_centerline
  ${catkin_LIBRARIES}
  ${OpenCV_LIBRARIES}
)