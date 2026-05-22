#include "bizhang.h"
#include<iostream>

using namespace std;
int main(int argc, char **argv){
    laser_avoidance::Avoid* avoid_task;
    ros::init(argc, argv, "bizhang");
    ros::NodeHandle nd("~");
    ros::Rate rate(10);
    avoid_task =new laser_avoidance::Avoid(nd);
    while (ros::ok()){
        avoid_task->run();
        ros::spinOnce();
        rate.sleep();
    }
    return 0;
}