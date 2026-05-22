//
// Created by yu on 2024/1/16.
//
#include <ucar_detect.h>
#include <iostream>
using namespace std;
int main(int argc, char **argv) {

    ucar_detect::Detect* detect_task;
    ros::init(argc, argv,"ucar_detect");
    ros::NodeHandle nd("~");
    ros::Rate loop_rate(100);
    detect_task = new ucar_detect::Detect(nd);
    while (ros::ok())
    {
        //ROS_INFO("wait");
        detect_task->runDetect();
        ros::spinOnce();
        loop_rate.sleep();
    }

    return 0;

}
// int main(int argc, char **argv) {

//     ros::init(argc, argv,"ucar_detect");
//     ros::NodeHandle nd("~");
//     ros::Rate loop_rate(100);
//     ucar_detect::Detect* detect_task = new ucar_detect::Detect(nd);

//     ros::spin();
//     return 0;
// }