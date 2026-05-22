#include <ros/ros.h>
#include <ucar_msgs/Gazebo.h>
int main(int argc ,char **argv){
    ros::init(argc,argv,"pub_node");
    ros::NodeHandle n;
    ros::Publisher pub=n.advertise<ucar_msgs::Gazebo>("/gazebo",10);

    while(ros::ok() ){
        ucar_msgs::Gazebo msg;
        msg.start_flag=true;
        msg.need_project_name="vegetable";
        msg.finish_flag=true;
        msg.get_project_name="potato";
        ROS_INFO("Published message: start_flag=%d, need_project_name=%s, finish_flag=%d, get_project_name=%s",
                 msg.start_flag,
                 msg.need_project_name.c_str(),
                 msg.finish_flag,
                 msg.get_project_name.c_str());

        pub.publish(msg); 
    }
    

}