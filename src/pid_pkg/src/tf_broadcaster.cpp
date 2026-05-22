//
// Created by l on 25-4-30.
//
#include <ros/ros.h>
#include <tf/transform_broadcaster.h>
#include <tf/tf.h>

double target_x=1.0 ,target_y=3.0,target_z=0.0;
double roll = 0.0, pitch = 0.0, yaw =M_PI/3 ;

int main (int argc, char **argv)
{
    ros::init(argc,argv,"tf_broadcaster");
    ros::NodeHandle n;
    tf::TransformBroadcaster broadcaster;
    tf::Transform transform;
    ros::Rate rate(10);
    tf::Quaternion q;
    q.setRPY(roll, pitch, yaw);
    q.normalize();
    transform.setOrigin(tf::Vector3(target_x,target_y,target_z));
    transform.setRotation(q);

    while (ros::ok())
    {
      broadcaster.sendTransform(tf::StampedTransform(transform,ros::Time::now(),"map","target_tf"));
        ros::spinOnce();
        rate.sleep();

    }
}