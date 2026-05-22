cmake_minimum_required(VERSION 3.0.2)
project(qrcode)


find_package(catkin REQUIRED COMPONENTS
  roscpp
  rospy
  sensor_msgs
  std_msgs
  image_transport
  cv_bridge
  ucar_msgs        
)

find_package(OpenCV REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(ZBar REQUIRED zbar)


catkin_package(
  CATKIN_DEPENDS 
    roscpp 
    std_msgs 
    sensor_msgs 
    image_transport 
    cv_bridge 
    ucar_msgs          
  DEPENDS 
    OpenCV 
    ZBar
)

## 包含目录
include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
  ${ZBar_INCLUDE_DIRS}
)

## 添加可执行文件
add_executable(${PROJECT_NAME}
  src/main.cpp
  src/qrcode_detect_ser.cpp        
)

## 链接依赖库
target_link_libraries(${PROJECT_NAME}
  ${catkin_LIBRARIES}
  ${OpenCV_LIBRARIES}
  ${ZBar_LIBRARIES}                
)
