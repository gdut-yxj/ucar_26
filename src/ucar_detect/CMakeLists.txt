cmake_minimum_required(VERSION 3.0.2)
project(ucar_detect)
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_FLAGS "-pthread")

set(SOURCE_FILES src/ucar_detect.cpp )
set(ROS_DEPENDENCIES
        roscpp
        std_msgs
        geometry_msgs
        rospy
        tf2_geometry_msgs
        tf2_ros
        tf2
	ucar_msgs
        sensor_msgs
        )
        
        
        
# rknn api
set(RKNN_RT_LIB ${CMAKE_CURRENT_SOURCE_DIR}/include/librknnrt.so)
include_directories(${CMAKE_CURRENT_SOURCE_DIR}/include)

# utils
set(UTILS_LIB 
    ${CMAKE_CURRENT_SOURCE_DIR}/include/utils/libfileutils.a
    ${CMAKE_CURRENT_SOURCE_DIR}/include/utils/libimagedrawing.a
    ${CMAKE_CURRENT_SOURCE_DIR}/include/utils/libimageutils.a
)
include_directories(${CMAKE_CURRENT_SOURCE_DIR}/include/utils)

# rga
set(RGA_LIB ${CMAKE_CURRENT_SOURCE_DIR}/include/rga/lib/librga.so)
include_directories(${CMAKE_CURRENT_SOURCE_DIR}/include/rga/include)

# jpeg_turbo
set(JPEG_TURBO_LIB 
    ${CMAKE_CURRENT_SOURCE_DIR}/include/jpeg_turbo/lib/libturbojpeg.a
)
include_directories(${CMAKE_CURRENT_SOURCE_DIR}/include/jpeg_turbo/include)

# stb
include_directories(${CMAKE_CURRENT_SOURCE_DIR}/include/stb)

######python推理依赖库1.5.0
set(RKNN_RT_LIB_PY ${CMAKE_CURRENT_SOURCE_DIR}/scripts/include/librknnrt.so)
set(RKNN_API_LIB_PY ${CMAKE_CURRENT_SOURCE_DIR}/scripts/include/librknn_api.so)
include_directories(${CMAKE_CURRENT_SOURCE_DIR}/scripts/include)



find_package(catkin REQUIRED COMPONENTS
        cv_bridge
        ${ROS_DEPENDENCIES})
find_package(OpenCV REQUIRED)

catkin_package(
        LIBRARIES
        CATKIN_DEPENDS
        ${ROS_DEPENDENCIES}
)

include_directories(
        include/
        scripts/include/
        ${OpenCV_INCLUDE_DIRS}
        ${catkin_INCLUDE_DIRS}

)

add_executable(
	ucar_detect 
	src/ucar_detect.cpp
 	src/main.cpp
 	src/postprocess.cpp
        src/yolov5.cpp

 	)
 
 
 
target_link_libraries(ucar_detect 
	${OpenCV_LIBS}
 	${catkin_LIBRARIES}
 	${RKNN_RT_LIB}
 	${UTILS_LIB}
	${JPEG_TURBO_LIB}
	${RGA_LIB}

        ${RKNN_RT_LIB_PY}
	${RKNN_API_LIB_PY}
 	)

install(
        PROGRAMS scripts/run_yolov5_service.sh
        DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
     

catkin_install_python(PROGRAMS
  scripts/rknn_detect.py
  scripts/rknn_detect_text.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

