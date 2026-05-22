#include <ros/ros.h>
#include <string>

int main(int argc, char **argv) {
    ros::init(argc, argv, "listen_node");
    ros::NodeHandle nh;

    bool   start_flag;
    std::string need_project_name;
    bool finish_flag;
    std::string get_project_name;

    while(ros::ok){ 
    nh.getParam("/gazebo/start_flag", start_flag);
    nh.getParam("/gazebo/need_project_name",need_project_name);
    nh.getParam("/gazebo/finish_flag",finish_flag);
    nh.getParam("gazebo/get_project_name",get_project_name);


    ROS_INFO("Params: start_flag=%d, need_project_name=%s,finish_flag=%d,get_project_name=%s",
             start_flag,need_project_name,finish_flag,get_project_name);  
    }
}