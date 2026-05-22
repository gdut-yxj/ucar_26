cmake_minimum_required(VERSION 3.0.2)
project(ucar_msgs)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_MODULE_PATH ${CMAKE_SOURCE_DIR})

find_package(catkin REQUIRED COMPONENTS
        std_msgs
        nav_msgs
        geometry_msgs
        message_generation 
        sensor_msgs
        )

# message
add_message_files(
        DIRECTORY msg
        FILES
        LocationInfo.msg
        Detectresult.msg
        Gazebo.msg 
        TargetInfo.msg
)

add_service_files(
        FILES
        Relocate.srv
        RunOnce.srv
        yolov5_infer.srv
        QRCode.srv
)

# dependencies
generate_messages(
        DEPENDENCIES
        std_msgs
        geometry_msgs
        nav_msgs
        sensor_msgs
)

catkin_package(CATKIN_DEPENDS std_msgs geometry_msgs nav_msgs message_runtime)
