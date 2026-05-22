cmake_minimum_required(VERSION 3.0.2)
project(ucar_slam_solution)
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_FLAGS "-pthread")

set(SOURCE_FILES src/ucar_solution_track.cpp )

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
        ucar_msgs
        sensor_msgs
        nav_msgs
        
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

link_directories(${ZBar_LIBRARY_DIRS})

include_directories(
        include/
        ${catkin_INCLUDE_DIRS}

)
add_executable(
		ucar_slam_solution
		src/ucar_solution_track.cpp
		src/main.cpp
                src/broadcast.cpp
                src/ucar_solution_text.cpp
                src/ucar_solution_text_two.cpp
                src/ucar_solution_nv.cpp
               
 	)

 

target_link_libraries(ucar_slam_solution
 	${catkin_LIBRARIES}

 	)





