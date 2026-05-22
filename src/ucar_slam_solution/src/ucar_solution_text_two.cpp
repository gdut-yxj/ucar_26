//
// Created by hanzimo on 23-4-21.
//

//

#include "ucar_solution.h"

using namespace std;
using namespace Eigen;

// 标准

namespace ucar_slam_solution
{

    void Solution::runSolutiontext_two()
    {
        ros::Duration duration(1);
        ros::Duration detect_dt(1);
        ros::Duration tf_duration(0.3);
        follow_start_pub_.publish(start_follow_flag_);
        switch (g_logic_id)
        {
        case 0: // 唤醒词启动
            if (g_start_flag && ros::Time::now() - g_start_time > duration)
            {
                g_logic_id = g_logic_id + 1;
                ROS_INFO("START");
            }
            break;
        case 1: // 到达二维码识别点位
            Send_explore_Goal_();
            if (goal_reach[0])
            {
                // 识别二维码的处理
                ucar_msgs::QRCode QRCode_srv;
                if (!qrcode_client_.call(QRCode_srv))
                {
                    ROS_ERROR("Failed to call service");
                    break;
                }
                if (QRCode_srv.response.success)
                {
                    if (QRCode_srv.response.qrcode_data == "Dessert")
                        kind = 0;
                    if (QRCode_srv.response.qrcode_data == "Vegetable")
                        kind = 1;
                    if (QRCode_srv.response.qrcode_data == "Fruit")
                        kind = 2;
                }
                else
                {
                    ROS_ERROR("Failed to lookup QRCode");
                    break;
                }

                Broadcast_kind();
                g_start_time = ros::Time::now();
                g_logic_id = g_logic_id + 1;
                explore_goal_id++;
                g_start_time = ros::Time::now();
                system("rosnode kill /speech_command_node");
                system("rosnode kill /qrcode_service_node");
            }
            break;
        case 2:
            // 探索部分
            if (ros::Time::now() - g_start_time > duration)
            {
                Send_explore_Goal_();
                if (goal_reach[1] && explore_cnt == 0)
                {
                    searchTarget();
                    if (!find_target_flag)
                    {
                        explore_goal_id++;
                    }
                }
                if (goal_reach[2])
                {
                    searchTarget();
                }
                if (find_target_flag)
                {
                    scan_angle_pub_.publish(scan_angle_);
                    start_scan_flag_.data = true;
                    scan_start_pub_.publish(start_scan_flag_);
                    find_target_flag = false;
                    g_start_time = ros::Time::now();
                    g_logic_id = g_logic_id + 1;
                }
            }
            break;
        case 3:
            if (ros::Time::now() - g_start_time > tf_duration)
            {
                if (nv_goal)
                {
                    move_base_msgs::MoveBaseGoal mbf_goal;
                    mbf_goal.target_pose.header.stamp = ros::Time::now();
                    mbf_goal.target_pose.header.frame_id = "object";
                    mbf_goal.target_pose.pose.position.x = tf_msg.transform.translation.x;
                    mbf_goal.target_pose.pose.position.y = tf_msg.transform.translation.y;
                    mbf_goal.target_pose.pose.orientation = tf_msg.transform.rotation;
                    mbf_client_->sendGoal(mbf_goal);
                    g_logic_id = g_logic_id + 1;
                }
            }
            break;
        case 4:
            if (mbf_client_->getState() == actionlib::SimpleClientGoalState::SUCCEEDED)
            {
                if (!find_target_flag)
                {
                    searchTarget();
                }
                else if (pub_once)
                {
                    scan_angle_pub_.publish(scan_angle_);
                    start_scan_flag_.data = true;
                    scan_start_pub_.publish(start_scan_flag_);
                    track_tf_flag.data = true;
                    track_tf_pub.publish(track_tf_flag);
                    start_track_flag_.data = true;
                    track_start_pub_.publish(start_track_flag_);
                    pub_once = false;
                }
                if (track_finish)
                {
                    Broadcast_object();
                    g_start_time = ros::Time::now();
                    g_logic_id = g_logic_id + 1;
                    explore_goal_id = 3;
                    track_finish = false;
                }
            }
            break;

        case 5:
            if (ros::Time::now() - g_start_time > duration)
            {
                Send_explore_Goal_();
                if (goal_reach[3])
                {
                    // 仿真启动发布/gazebo/start_flag
                    std_msgs::String msg;
                    /// gazebo/need_project_name

                    if (kind == 0)
                        msg.data = Dessert;
                    if (kind == 1)
                        msg.data = Vegetable;
                    if (kind == 2)
                        msg.data = Fruit;
                    string_pub_.publish(msg);
                    start_gazebo_flag_.data = true;
                    gazebo_start_pub_.publish(start_gazebo_flag_);

                    g_logic_id = g_logic_id + 1;
                    explore_goal_id = explore_goal_id + 1;
                    g_start_time = ros::Time::now();
                }
                // if (gazebo_flag)
                // {
                //     Gazebo_obj(objectname);
                //     record_freight = object_id + gazebo_obj_id;
                //     Broadcast_Room();
                //     g_start_time = ros::Time::now();
                //     g_logic_id = g_logic_id + 1;
                //     explore_goal_id++;
                // system("rosnode kill /rosbridge_websocket");
                // system("rosnode kill /ucar_scan");
                // system("rosnode kill /tf_tracker");
                //  }
            }
            break;
        case 6:
            if (ros::Time::now() - g_start_time > duration)
            {
                Send_explore_Goal_();
                if (goal_reach[4])
                {
                    ucar_msgs::yolov5_infer srv;
                    if (!detect_client_.call(srv))
                    {
                        ROS_ERROR("Failed to call service");
                        break;
                    }
                    if (srv.response.success)
                    {
                        if (srv.response.class_ids.size() >= 2)
                        {
                            if (srv.response.class_ids[0] == 6)
                            {
                                green_light_x1 = srv.response.boxes[0];
                                green_light_x2 = srv.response.boxes[2];
                                if (green_light_x1 > srv.response.boxes[4])
                                {
                                    pass_way = 2;
                                    ROS_INFO("pass 2");
                                }
                                else
                                {
                                    pass_way = 1;
                                    ROS_INFO("pass 1");
                                };
                            }
                            else if (srv.response.class_ids[1] == 6)
                            {
                                green_light_x1 = srv.response.boxes[4];
                                green_light_x2 = srv.response.boxes[6];
                                if (green_light_x1 > srv.response.boxes[0])
                                {
                                    pass_way = 2;
                                    ROS_INFO("pass 2");
                                }
                                else
                                {
                                    pass_way = 1;
                                    ROS_INFO("pass 1");
                                };
                            }
                            // 需要改yaml
                            if (pass_way == 1)
                            {
                                explore_goal_id = 5;
                            }
                            else
                            {
                                explore_goal_id = 6;
                            }
                            g_logic_id = g_logic_id + 1;
                        }
                    }
                }
            }
            break;
        case 7:
            Send_explore_Goal_();
            if (goal_reach[explore_goal_id])
            {
                ucar_msgs::yolov5_infer srv;
                if (!detect_client_.call(srv))
                {
                    ROS_ERROR("Failed to call service");
                    break;
                }
                if (srv.response.success)
                {
                    if (srv.response.class_ids.size() >= 2)
                    {
                        if (srv.response.class_ids[0] == 6)
                        {
                            green_light_x1 = srv.response.boxes[0];
                            green_light_x2 = srv.response.boxes[2];
                            scan_angle_.data = Caculate_angle(green_light_x1, green_light_x2);
                        }
                        else if (srv.response.class_ids[1] == 6)
                        {
                            green_light_x1 = srv.response.boxes[4];
                            green_light_x2 = srv.response.boxes[6];
                            scan_angle_.data = Caculate_angle(green_light_x1, green_light_x2);
                        }
                    }
                    else
                    {
                        green_light_x1 = srv.response.boxes[0];
                        green_light_x2 = srv.response.boxes[2];
                        scan_angle_.data = Caculate_angle(green_light_x1, green_light_x2);
                    }
                    scan_angle_pub_.publish(scan_angle_);
                    start_scan_flag_.data = true;
                    scan_start_pub_.publish(start_scan_flag_);
                    start_track_flag_.data = true;
                    track_start_pub_.publish(start_track_flag_);
                    g_logic_id = g_logic_id + 1;
                }
            }
            break;
        case 8:
            if (track_finish)
            {
                Broadcast_pass();
                if (pass_way == 1)
                {
                    explore_goal_id = 7;
                }
                else
                {
                    explore_goal_id = 8;
                }
                g_start_time = ros::Time::now();
                g_logic_id = g_logic_id + 1;
            }
            break;
        case 9:
            if (ros::Time::now() - g_start_time > duration)
            {
                Send_explore_Goal_();
                if (goal_reach[explore_goal_id])
                {
                    if (pass_way == 1)
                    {
                        pass_flag.data = false;
                    }
                    else
                    {
                        pass_flag.data = true;
                    }

                    start_patrolline.data = true;
                    pass_pub.publish(pass_flag);
                    patrolline_pub.publish(start_patrolline);
                    system("rosnode kill /yolov5_service_node");
                }
                if (patrolline_finish_flag)
                {
                    Broadcast_all_object();
                    start_patrolline.data = false;
                    patrolline_pub.publish(start_patrolline);
                    g_start_time = ros::Time::now();
                    g_logic_id = g_logic_id + 1;
                }
            }
            break;
        case 10:
             break;    
            // if (avoid_flag)
            // {
            //     ROS_INFO("avoid begin");
            //     start_patrolline.data = false;
            //     patrolline_pub.publish(start_patrolline);
            //     move_base_msgs::MoveBaseGoal mbf_goal;
            //     mbf_goal.target_pose.header.stamp = ros::Time::now();
            //     mbf_goal.target_pose.header.frame_id = "base_link";
            //     // mbf_goal.target_pose.pose.position.x = odom_msg_.pose.pose.position.x;
            //     // mbf_goal.target_pose.pose.position.y = odom_msg_.pose.pose.position.y + 0.5;
            //     mbf_goal.target_pose.pose.position.x = 0.5;
            //     mbf_goal.target_pose.pose.position.y = 0;
            //     tf2::Quaternion q;
            //     geometry_msgs::Quaternion orientation;
            //     q.setRPY(0, 0, 0);
            //     orientation = tf2::toMsg(q);
            //     mbf_goal.target_pose.pose.orientation = orientation;
            //     mbf_client_->sendGoal(mbf_goal);
            //     send_once = false;
            //     g_logic_id++;
            //     break;
            // }
            //         }
            //     }

            //     break;
            // case 10:

            //     if (mbf_client_->getState() == actionlib::SimpleClientGoalState::SUCCEEDED)
            //     {
            //         start_patrolline.data = true;
            //         patrolline_pub.publish(start_patrolline);
            //     }
            //     if (patrolline_finish_flag)
            //     {
            //         Broadcast_all_object();
            //         start_patrolline.data = false;
            //         patrolline_pub.publish(start_patrolline);
            //         g_start_time = ros::Time::now();
            //         g_logic_id = g_logic_id + 1;
            //     }
            //     break;
            // case 11:
            //     break;
        }
    }
}
