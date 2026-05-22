//
// Created by ye on 25-3-12.
//

#ifndef BIZHANG_H
#define BIZHANG_H

#include <ros/ros.h>
#include <geometry_msgs/Twist.h>
#include <sensor_msgs/LaserScan.h>
#include <nav_msgs/Odometry.h>


namespace laser_avoidance{

    class Avoid{
    public:
       explicit Avoid(ros::NodeHandle& nh);
        void laserScanCallback(const sensor_msgs::LaserScan::ConstPtr & scan);
        void run();


      private:
        void bizhang();
        void Parking();
        float findMinDistance(const sensor_msgs::LaserScan::ConstPtr& scan,
                         float angle_min, float angle_max) const;
        geometry_msgs::Twist cmd_vel_;
        sensor_msgs::LaserScan laser_msg_;
        nav_msgs::Odometry odom_msg_;

        ros::Subscriber laser_sub_;
        ros::Publisher vel_pub_;

        float front_distance_min_{0.30};
        float min_front;
        float front_angle_deg_;
        float front_angle_rad_;
        int a=0;
        const double TURN_LEFT_DURATION=2.0;
        const double TURN_RIGHT_DURATION=2.0;
        const double FORWARD_DURATION=4.0;
    };
}

#endif