//
// Created by yu on 2024/1/16.
//
#include <ucar_solution.h>
#include <iostream>
using namespace std;
int main(int argc, char **argv) {
    ucar_solution::Solution_test* solution_task;
    ros::init(argc, argv,"ucar_solution_test");
    ros::NodeHandle nd("~");
    ros::Rate loop_rate(50);
    solution_task = new ucar_solution::Solution_test(nd);
    while (ros::ok())
    {
        // ROS_INFO("wait");
        solution_task->runSolution();
        ros::spinOnce();
        loop_rate.sleep();
    }

    return 0;

}
