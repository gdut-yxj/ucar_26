//
// Created by ye on 25-3-12.
//
#include "bizhang.h"

using namespace std;
namespace laser_avoidance{
        Avoid::Avoid(ros::NodeHandle& nh){
            vel_pub_ = nh.advertise<geometry_msgs::Twist>("/cmd_vel", 1);
            laser_sub_ = nh.subscribe<sensor_msgs::LaserScan>("/scan", 1, &Avoid::laserScanCallback, this);
            nh.param("front_angle", front_angle_deg_, 30.0f);
            front_angle_rad_ = front_angle_deg_ * M_PI / 180.0;
        }

        void Avoid::laserScanCallback(const sensor_msgs::LaserScan::ConstPtr& scan)
        {
            float min_front = findMinDistance(scan, -front_angle_rad_, front_angle_rad_);
            ROS_INFO("min_front: %f", min_front);
            if (a==0)
            {
                if((min_front <= front_distance_min_)){
                    cmd_vel_.linear.x = 0.0;
                    cmd_vel_.linear.y = 0.0;
                    a++;
                    vel_pub_.publish(cmd_vel_);
                    ROS_INFO("finish parking");

                } else {
                        cmd_vel_.linear.x = 0.1;
                        ROS_INFO("linear.x:%fm/s,, linear.y:%fm/s", cmd_vel_.linear.x, cmd_vel_.linear.y);
                        vel_pub_.publish(cmd_vel_);
                }
            }
        }
        // void Avoid::Parking(){

        //     if((min_front <= front_distance_min_)){
        //         cmd_vel_.linear.x = 0.0;
        //         cmd_vel_.linear.y = 0.0;
        //         a++;
        //         vel_pub_.publish(cmd_vel_);
        //         ROS_INFO("finish parking");

        //     } else {
        //             cmd_vel_.linear.x = 0.1;
        //             ROS_INFO("linear.x:%fm/s,, linear.y:%fm/s", cmd_vel_.linear.x, cmd_vel_.linear.y);
        //             vel_pub_.publish(cmd_vel_);
        //     }
        // }

        void Avoid::bizhang() {
            ros::Rate rate(10);
            //往左走
            double start_time = ros::Time::now().toSec();
            while(ros::Time::now().toSec() - start_time<TURN_LEFT_DURATION) {
                cmd_vel_.linear.y = -0.3;
                ROS_INFO("linear.x:%fm/s, linear.y:%fm/s", cmd_vel_.linear.x, cmd_vel_.linear.y);
                vel_pub_.publish(cmd_vel_);
                rate.sleep();
                ros::spinOnce();
            }
            cmd_vel_.linear.y = 0;
            vel_pub_.publish(cmd_vel_);
            ROS_INFO("linear.x:%fm/s, linear.y:%fm/s", cmd_vel_.linear.x, cmd_vel_.linear.y);
            ros::Duration(1.0).sleep();
            //直走
            start_time = ros::Time::now().toSec();
            while(ros::Time::now().toSec() - start_time < FORWARD_DURATION) {
                cmd_vel_.linear.x = 0.2;
                ROS_INFO("linear.x:%fm/s, linear.y:%fm/s", cmd_vel_.linear.x, cmd_vel_.linear.y);
                vel_pub_.publish(cmd_vel_);
                rate.sleep();
                ros::spinOnce();
            }
            cmd_vel_.linear.x = 0.0;
            ROS_INFO("linear.x:%fm/s, linear.y:%fm/s", cmd_vel_.linear.x, cmd_vel_.linear.y);
            vel_pub_.publish(cmd_vel_);
            ros::Duration(1.0).sleep();
            //往右走
            start_time = ros::Time::now().toSec();
            while(ros::Time::now().toSec() - start_time < TURN_RIGHT_DURATION) {
                cmd_vel_.linear.y = 0.3;
                ROS_INFO("linear.x:%fm/s, linear.y:%fm/s", cmd_vel_.linear.x, cmd_vel_.linear.y);
                vel_pub_.publish(cmd_vel_);
                rate.sleep();
                ros::spinOnce();
            }
            cmd_vel_.linear.y = 0.0;
            ROS_INFO("linear.x:%fm/s, linear.y:%fm/s", cmd_vel_.linear.x, cmd_vel_.linear.y);
            vel_pub_.publish(cmd_vel_);
            a++;
        }
        float Avoid::findMinDistance(const sensor_msgs::LaserScan::ConstPtr& scan,
                             float angle_min, float angle_max) const {
                // 确保角度顺序正确
                if (angle_min > angle_max) std::swap(angle_min, angle_max);

                // 转换为扫描索引
                int min_idx = (angle_min - scan->angle_min) / scan->angle_increment;
                int max_idx = (angle_max - scan->angle_min) / scan->angle_increment;

                // 限制索引范围
                min_idx = std::max(0, min_idx);
                max_idx = std::min(static_cast<int>(scan->ranges.size()-1), max_idx);

                // 遍历找到最小距离
                float min_dist = std::numeric_limits<float>::infinity();
                for (int i = min_idx; i <= max_idx; ++i) {
                    float dist = scan->ranges[i];
                    if (std::isfinite(dist) && dist >= scan->range_min && dist <= scan->range_max) {
                        min_dist = std::min(min_dist, dist);
                    }
                }
                return min_dist;
            }
        void Avoid::run(){
           switch(a)
           {
               case 0:
                   ROS_INFO("Parking");
                    break;
               case 1:
                   bizhang();
                    break;
               default:
                   ROS_INFO("Success");
                   break;
           }
        }
}