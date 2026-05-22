cmake_minimum_required(VERSION 3.0.2)
project(ucar_scan)
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_FLAGS "-pthread")

set(SOURCE_FILES src/ucar_scan.cpp )
set(ROS_DEPENDENCIES
        roscpp
        std_msgs
        geometry_msgs
        rospy
        tf2_geometry_msgs
        tf2_ros
        tf2
		pcl_ros
		pcl_conversions
                laser_geometry
        )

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
        ${catkin_INCLUDE_DIRS}

)
add_executable(
		ucar_scan
		src/ucar_scan.cpp
		src/main.cpp
 	)

 
target_link_libraries(ucar_scan
 	${catkin_LIBRARIES}
 	)






