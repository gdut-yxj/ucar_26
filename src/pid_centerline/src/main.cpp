#include "pid_centerline.h"

int main(int argc, char** argv) {
    ros::init(argc, argv, "pid_centerline");
    ros::NodeHandle nh("~");
    pid_controller_sp::LineFollower* follower;
    follower = new pid_controller_sp::LineFollower(nh);
    ros::Rate loop_rate(10);

    while(ros::ok()){
        follower->pid_pub();
        ros::spinOnce();
        loop_rate.sleep();
    }

    return 0;
}