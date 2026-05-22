
// Created by yu on 2024/1/16.

#include <ucar_solution.h>
#include <iostream>
using namespace std;
using namespace ucar_slam_solution;
int main(int argc, char **argv)
{

    ucar_slam_solution::Solution *solution_task;
    ros::init(argc, argv, "ucar_slam_solution");
    ros::NodeHandle nd("~");
    ros::Rate loop_rate(50);
    solution_task = new ucar_slam_solution::Solution(nd);
    while (ros::ok())
    {
        if (solution_task->solution == 1)
        {
            solution_task->runSolution_track();
        }
        else if (solution_task->solution == 2)
        {
            solution_task->runSolutiontext();
        }
        else if (solution_task->solution == 3)
        {
            solution_task->runSolutiontext_two();
        }
        else if(solution_task->solution == 4){
             solution_task->runSolution_nv();
        } 
        ros::spinOnce();
        loop_rate.sleep();
    }

    return 0;
}