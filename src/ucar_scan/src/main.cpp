//
// Created by yu on 2024/1/16.
//
#include <ucar_scan.h>
#include <iostream>
using namespace std;
int main(int argc, char **argv) {

    ucar_scan::Scan* scan_task;
    ros::init(argc, argv,"ucar_scan");
    ros::NodeHandle nd("~");
    ros::Rate loop_rate(50);
    scan_task = new ucar_scan::Scan(nd);
    while (ros::ok())
    {
        //ROS_INFO("wait");
        scan_task->publishPointCloud2();
        scan_task->runScanProcess();
        ros::spinOnce();
        loop_rate.sleep();
    }

    return 0;

}
