cmake_minimum_required(VERSION 3.0.2)
project(ucar_solution)
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_FLAGS "-pthread")

# set(SOURCE_FILES src/ucar_solution.cpp )
set(SOURCE_FILES src/ucar_solution_test.cpp )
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
# add_executable(
# 		ucar_solution
# 		src/ucar_solution.cpp
#                 # src/test1.cpp
# 		src/main.cpp
#  	)
add_executable(
                ucar_solution_test
                src/ucar_solution_test.cpp
                src/main.cpp
)

# target_link_libraries(ucar_solution
#  	${catkin_LIBRARIES}
#  	)

target_link_libraries(ucar_solution_test
        ${catkin_LIBRARIES}

        )



