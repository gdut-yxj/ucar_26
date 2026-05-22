//
// Created by l on 25-3-19.
//
#include "avoid.h"
namespace AVOID{

   double distance=0,start_position_x=0,position_x=0,barrier_distance=0,
          target_distance_x=0,position_y=0,start_position_y=0,target_distance_y=0,back_y=0,yaw=0;

   ros::Publisher speed_pub;
   ros::Publisher patrolline_begin_pub;
   ros::Subscriber laser_sub;
   ros::Subscriber odom_sub;
   geometry_msgs::Twist cmd_vel;


  avoid::avoid(ros::NodeHandle &nh){
  ros::NodeHandle navi_nh(nh,"avoid");
  speed_pub=navi_nh.advertise<geometry_msgs::Twist>("/cmd_vel",10);
  patrolline_begin_pub = navi_nh.advertise<std_msgs::Bool>("/ucar_avoid", 10);
  laser_sub=navi_nh.subscribe("/scan",100,&avoid::laserScanCallback, this);
  odom_sub=navi_nh.subscribe("/odom",100,&avoid::odomCallback,this);
}

void avoid::judge(){
   avoid::Speed();
   if(avoid_begin_flag==true){
     if(execute_flag==true){
         barrier_distance=distance;
         start_position_x=position_x;
         start_position_y=position_y;
         target_distance_x=start_position_x+barrier_distance;
         target_distance_y=start_position_y+0.27;
         execute_flag=false;
         ROS_INFO("target_distance_y=%f",target_distance_y);
      }      
      avoid::avoid_barrier();
      if(position_y>target_distance_y+0.15){
        ROS_INFO("1");
        avoid_begin_flag=false;
        avoid_finish_flag=true;
      }
    }
  if (avoid_finish_flag==true){
     avoid::back();
  }
}

void avoid::Speed(){
  if(avoid_finish_flag==false){
  cmd_vel.linear.x=0.2;
  if(avoid_begin_flag==true){
    cmd_vel.linear.x=0.0;
  }
  }
    speed_pub.publish(cmd_vel);
}

void avoid::laserScanCallback(const sensor_msgs::LaserScan::ConstPtr& laser_scan) {
  if (scan_flag == true) {
    // const double target_min_angle = -0.5;  
    // const double target_max_angle = 0.5;

    if (!std::isfinite(yaw)) {
      ROS_WARN("Yaw not initialized yet.");
      return;
    }

    double expected_yaw = -M_PI / 2; // 目标直线方向为右侧
    double delta_yaw = yaw - expected_yaw;

    while (delta_yaw > M_PI) delta_yaw -= 2*M_PI;
    while (delta_yaw < -M_PI) delta_yaw += 2*M_PI;

    const double scan_width = 0.5; // 扫描宽度 ±0.5rad 共1.0rad
    double target_min_angle = -delta_yaw - scan_width;
    double target_max_angle = -delta_yaw + scan_width;   

    int start_index = static_cast<int>((target_min_angle - laser_scan->angle_min) / laser_scan->angle_increment);
    int end_index = static_cast<int>((target_max_angle - laser_scan->angle_min) / laser_scan->angle_increment);

    start_index = std::max(0, start_index);
    end_index = std::min(static_cast<int>(laser_scan->ranges.size() - 1), end_index);

    for (int i = start_index; i <= end_index; ++i) {
      if ((std::isfinite(laser_scan->ranges[i]))&&(laser_scan->ranges[i]>0.01&&laser_scan->ranges[i] < 0.3)) {
        ROS_INFO("Avoidance triggered! Distance: %.2f m", laser_scan->ranges[i]);
        distance = laser_scan->ranges[i];

        patrolline_begin = false;
        patrolline_msg.data = patrolline_begin;
        patrolline_begin_pub.publish(patrolline_msg);
        
        avoid_begin_flag = true;
        scan_flag = false;
        break;  
      }
    }
  }
}

 void avoid::odomCallback(const nav_msgs::Odometry::ConstPtr& odom){
   position_x =odom->pose.pose.position.x;
   position_y =odom->pose.pose.position.y;

    tf2::Quaternion q(
      odom->pose.pose.orientation.x,
      odom->pose.pose.orientation.y,
      odom->pose.pose.orientation.z,
      odom->pose.pose.orientation.w);
    tf2::Matrix3x3 m(q);
    double roll, pitch;
    m.getRPY(roll, pitch, yaw);
 }

void avoid::avoid_barrier(){
  cmd_vel.linear.y=0.25;
  ROS_INFO("position_y=%f",position_y);
  speed_pub.publish(cmd_vel);
}

void avoid::back(){
  if (avoid_finish_flag==true){
   cmd_vel.linear.x=0.2;
   cmd_vel.linear.y=0.0;
   if(position_x>target_distance_x+0.27){
    cmd_vel.linear.x=0.0;
    cmd_vel.linear.y=-0.2;
   }

   if(position_y<=start_position_y){
    ROS_INFO("3");
    cmd_vel.linear.y=0.0;

    patrolline_begin = true;
    patrolline_msg.data = patrolline_begin;
    patrolline_begin_pub.publish(patrolline_msg);
   }
  }
  ROS_INFO("start_position_y=%f",start_position_y);
  ROS_INFO("position_Y=%f",position_y);
  speed_pub.publish(cmd_vel);
}


}