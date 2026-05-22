//
// Created by l on 25-4-30.
//
#include <ros/ros.h>
#include <tf/transform_listener.h>
#include <yaml-cpp/yaml.h>
#include <control_toolbox/pid.h>
#include <geometry_msgs/Twist.h>
#include <std_msgs/Bool.h>

double current_x = 0, current_y = 0, current_theta = 0;
double target_x = 0.25, target_y = 0.0, target_theta = 0;
bool stop_flag = false;
bool start_track_flag = false;
bool first_time = true;
std_msgs::Bool track_finish_flag;

void trackCallback(const std_msgs::Bool::ConstPtr &track_ptr)
{
    start_track_flag = track_ptr->data;
}

int main(int argc, char **argv)
{
    ros::init(argc, argv, "tf_tracker");
    ros::NodeHandle n;
    tf::TransformListener listener;
    ros::Rate rate(10);
    tf::StampedTransform transform;
    geometry_msgs::Twist cmd_vel;
    ros::Publisher speed_pub = n.advertise<geometry_msgs::Twist>("/cmd_vel", 10);
    ros::Subscriber track_sub = n.subscribe<std_msgs::Bool>("/track_start", 10, &trackCallback);
    ros::Publisher track_finish_pub = n.advertise<std_msgs::Bool>("/track_finish", 10);
    ros::Time last_time = ros::Time::now();
    YAML::Node pid_params = YAML::LoadFile("/home/iflytek/ucar_ws/src/pid_pkg/params/pid_params.yaml");
    double p_x = pid_params["pid_x"]["p"].as<double>();
    double i_x = pid_params["pid_x"]["i"].as<double>();
    double d_x = pid_params["pid_x"]["d"].as<double>();

    double p_y = pid_params["pid_y"]["p"].as<double>();
    double i_y = pid_params["pid_y"]["i"].as<double>();
    double d_y = pid_params["pid_y"]["d"].as<double>();

    double p_theta = pid_params["pid_theta"]["p"].as<double>();
    double i_theta = pid_params["pid_theta"]["i"].as<double>();
    double d_theta = pid_params["pid_theta"]["d"].as<double>();

    control_toolbox::Pid pid_x, pid_y, pid_theta;
    pid_x.initPid(p_x, i_x, d_x, 10, -10);
    pid_y.initPid(p_y, i_y, d_y, 10, -10);
    pid_theta.initPid(p_theta, i_theta, d_theta, 10, -10);

    while (ros::ok())
    {
        if (start_track_flag)
        {
            ROS_INFO("enter");
            try
            {
                //  if(first_time){
                listener.waitForTransform("base_link", "object_static", ros::Time(0), ros::Duration(3.0));
                listener.lookupTransform("base_link", "object_static", ros::Time(0), transform);
                //   }else{
                //   listener.waitForTransform("base_link","object_static_",ros::Time(0),ros::Duration(3.0));
                //   listener.lookupTransform("base_link","object_static_",ros::Time(0),transform);
                //   }
                double roll, pitch, yaw;
                transform.getBasis().getRPY(roll, pitch, yaw);
                current_x = transform.getOrigin().x();
                current_y = transform.getOrigin().y();
                current_theta = yaw;

                double error_x = current_x - target_x;
                double error_y = current_y - target_y;
                double error_theta = current_theta - target_theta;
                double cmd_x = 0;
                double cmd_y = 0;
                double cmd_theta = 0;

                if ((fabs(error_x) < 0.05 && fabs(error_y) < 0.01 && fabs(error_theta) < 0.04 && stop_flag == false))
                {
                    cmd_vel.linear.x = 0;
                    cmd_vel.linear.y = 0;
                    cmd_vel.angular.z = 0;
                    speed_pub.publish(cmd_vel);
                    ROS_INFO("finish");
                    start_track_flag = false;
                    track_finish_flag.data = true;
                    track_finish_pub.publish(track_finish_flag);
                    first_time = false;
                }
                else if (stop_flag == false)
                {
                    ros::Time current_time = ros::Time::now();
                    ros::Duration dt = current_time - last_time;
                    last_time = current_time;
                    cmd_x = pid_x.computeCommand(error_x, dt);
                    cmd_y = pid_y.computeCommand(error_y, dt);
                    cmd_theta = pid_theta.computeCommand(error_theta, dt);
                    if (fabs(cmd_x) > 0.5)
                    {
                        cmd_x = (cmd_x > 0) ? 0.3 : -0.3;
                    }
                    if (fabs(cmd_y) > 0.5)
                    {
                        cmd_y = (cmd_y > 0) ? 0.2 : -0.2;
                    }
                    if (fabs(cmd_theta) > 0.3)
                    {
                        cmd_theta = (cmd_theta > 0) ? 0.3 : -0.3;
                    }
                    if (fabs(cmd_x) > 0.04 && fabs(cmd_x) < 0.2)
                    {
                        cmd_x = (cmd_x > 0) ? 0.2 : -0.2;
                    }
                    if (fabs(cmd_y) > 0.02 && fabs(cmd_y) < 0.15)
                    {
                        cmd_y = (cmd_y > 0) ? 0.15 : -0.15;
                    }
                    if (fabs(cmd_theta) > 0.03 && fabs(cmd_theta) < 0.1)
                    {
                        cmd_theta = (cmd_theta > 0) ? 0.05 : -0.05;
                    }

                    if (fabs(cmd_x) <= 0.04 && fabs(cmd_y) <= 0.02 && fabs(cmd_theta) <= 0.03)
                    {
                        cmd_vel.linear.x = 0;
                        cmd_vel.linear.y = 0;
                        cmd_vel.angular.z = 0;
                        speed_pub.publish(cmd_vel);
                        ROS_INFO("finish");
                        start_track_flag = false;
                        track_finish_flag.data = true;
                        track_finish_pub.publish(track_finish_flag);
                        first_time = false;
                    }
                    cmd_vel.linear.x = cmd_x;
                    cmd_vel.linear.y = cmd_y;
                    cmd_vel.angular.z = cmd_theta;
                    speed_pub.publish(cmd_vel);
                    ROS_INFO("cmd: [x: %.2f, y: %.2f, theta: %.2f]",
                             cmd_x,
                             cmd_y,
                             cmd_theta);
                }
            }
            catch (tf::TransformException &ex)
            {
                ROS_ERROR("%s", ex.what());
                continue;
            }
        }
        rate.sleep();
        ros::spinOnce();
    }
}
