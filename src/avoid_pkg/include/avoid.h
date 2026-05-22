//
// Created by l on 25-3-19.
//

#ifndef AVOID_H
#define AVOID_H
#include <ros/ros.h>
#include <geometry_msgs/Twist.h>
#include <sensor_msgs/LaserScan.h>
#include <nav_msgs/Odometry.h>
#include <tf2/utils.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <std_msgs/UInt8.h>
#include <std_msgs/Bool.h>
namespace AVOID{


    class avoid{
   public:
     explicit avoid(ros::NodeHandle& nh);
     void judge();

   private:
       double distance,start_position_x,position_x,barrier_distance,target_distance_x,position_y,start_position_y,target_distance_y;
        bool avoid_begin_flag{false},execute_flag{true},scan_flag{true},avoid_finish_flag{false},patrolline_begin{true};
        ros::Publisher speed_pub;
        ros::Publisher patrolline_begin_pub;
        ros::Subscriber laser_sub;
        ros::Subscriber odom_sub;
        geometry_msgs::Twist cmd_vel;
        std_msgs::Bool patrolline_msg;

        void Speed();
        void laserScanCallback(const sensor_msgs::LaserScan::ConstPtr& laser_scan);
        void odomCallback(const nav_msgs::Odometry::ConstPtr& odom);
        void avoid_barrier();
        void back();
      };
    }
#endif
