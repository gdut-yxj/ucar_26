//
// Created by hanzimo on 23-4-21.
//

//

#include "ucar_solution.h"

using namespace std;
using namespace Eigen;


//标准

namespace ucar_solution {

    Solution::Solution(ros::NodeHandle &nh) {
        ros::NodeHandle navi_nh(nh, "navigation");
        //ros::NodeHandle speed_nh(nh, "speed");

        mbf_client_ =
                std::make_unique<actionlib::SimpleActionClient<move_base_msgs::MoveBaseAction>>("move_base", true);
        if (!mbf_client_->waitForServer(ros::Duration(10.0))) {
            ROS_INFO("Waiting for the move_base action server to come up");
        }

        target_sub = nh.subscribe("/target_msg", 100, &Solution::solutionCallback, this);
        start_sub = nh.subscribe("/ucar/is_start", 100, &Solution::startCallback, this);
        cmd_pub = nh.advertise<geometry_msgs::Twist>("/cmd_vel", 50);
        scan_sub_ = nh.subscribe("/scan", 1000, &Solution::scanCallback, this);
        rpy_sub_ = nh.subscribe("/rpy_topic", 100, &Solution::rpyCallback, this);

        scan_mode_pub_ = nh.advertise<std_msgs::Int32>("/scan_mode", 10);
        scan_start_pub_ = nh.advertise<std_msgs::Bool>("/scan_start", 10);
        detect_start_pub_ = nh.advertise<std_msgs::Bool>("/detect_start", 10);
        follow_start_pub_ = nh.advertise<std_msgs::Bool>("/follow_start", 10);

        pidInit(0.01, 0.003, 0.005, 960,-0.3);

        XmlRpc::XmlRpcValue patrol_list;
        navi_nh.getParam("speed", MAX_LIMIT);
        navi_nh.getParam("goal_list", patrol_list);
        for (int i = 0; i < patrol_list.size(); ++i) {
            ROS_ASSERT(patrol_list[i].getType() == XmlRpc::XmlRpcValue::TypeArray);
            geometry_msgs::PoseStamped pose_stamped;
            pose_stamped.header.frame_id = "map";

            ROS_ASSERT(patrol_list[i][0].getType() == XmlRpc::XmlRpcValue::TypeDouble and
                       patrol_list[i][1].getType() == XmlRpc::XmlRpcValue::TypeDouble and
                       patrol_list[i][2].getType() == XmlRpc::XmlRpcValue::TypeDouble);

            pose_stamped.pose.position.x = static_cast<double>(patrol_list[i][0]);
            pose_stamped.pose.position.y = static_cast<double>(patrol_list[i][1]);
            tf2::Quaternion quat;
            quat.setRPY(0.0, 0.0, static_cast<double>(patrol_list[i][2]));
            pose_stamped.pose.orientation = toMsg(quat);
            g_patrol_list_.push_back(pose_stamped);
            // cout<<quat.z()<<endl;
        }
        XmlRpc::XmlRpcValue explore_goal_list;
        navi_nh.getParam("explore_goal_list", explore_goal_list);
        for (int i = 0; i < explore_goal_list.size(); ++i) {
            ROS_ASSERT(explore_goal_list[i].getType() == XmlRpc::XmlRpcValue::TypeArray);
            geometry_msgs::PoseStamped pose_stamped;
            pose_stamped.header.frame_id = "map";

            ROS_ASSERT(explore_goal_list[i][0].getType() == XmlRpc::XmlRpcValue::TypeDouble and
                       explore_goal_list[i][1].getType() == XmlRpc::XmlRpcValue::TypeDouble and
                       explore_goal_list[i][2].getType() == XmlRpc::XmlRpcValue::TypeDouble);

            pose_stamped.pose.position.x = static_cast<double>(explore_goal_list[i][0]);
            pose_stamped.pose.position.y = static_cast<double>(explore_goal_list[i][1]);

            explor_time_out_angle_[i] =static_cast<double>(explore_goal_list[i][2]);

            tf2::Quaternion quat;
            quat.setRPY(0.0, 0.0, static_cast<double>(explore_goal_list[i][2]));
            pose_stamped.pose.orientation = toMsg(quat);
            explore_goal_list_.push_back(pose_stamped);
            // cout<<quat.z()<<endl;
        }


    }

    void Solution::rpyCallback(const geometry_msgs::Vector3 &rpy_data) {
        rpy_data_ = rpy_data;
        //ROS_INFO("rpy_data %f", rpy_data_.z);
    }

    void Solution::solutionCallback(const ucar_msgs::Detectresult &detect_result) {
        // cout<<detect_result<<endl;
        g_detect_result = detect_result;

    }

    void Solution::startCallback(const std_msgs::Bool &start_flag) {
        if (start_flag.data && !g_start_flag) {
            g_start_flag = true;
            g_start_time = ros::Time::now();
        }
    }

    void Solution::scanCallback(const sensor_msgs::LaserScan::ConstPtr &scan_ptr) {
        scan_msg_ = *scan_ptr;
    }

    void Solution::pidInit(float kp, float ki, float kd, int target,float limit_z) {
        ucar_pid.Kp = kp;
        ucar_pid.Kd = kd;
        ucar_pid.target = target;
        ucar_pid.last_err = 0;
        ucar_pid.err_acc = 0;
        ucar_pid.limit_z = limit_z;
    }

    bool Solution::endApproaching() {
        float distence = 0;
        size_t j = 0;
        for (size_t i = 0; i < scan_msg_.ranges.size(); ++i) {
            //起始角度
            float startOri = scan_msg_.angle_min;
            //最后一个点角度
            float endOri = scan_msg_.angle_max;
            //角度分辨率
            float angleIncrement = scan_msg_.angle_increment;
            float obstacleMayangle = i * angleIncrement + startOri;
            //三维坐标系下判断距离,如果小于就跳过,大于就保存下来

            if (obstacleMayangle > -0.08 && obstacleMayangle < 0.08) {

                if (scan_msg_.ranges[i] < 1) {
                    j = j + 1;
                    distence += scan_msg_.ranges[i];
                }

            }
        }
        //ROS_WARN("distence %.2f",distence);
        distence = distence / j;
        // ROS_WARN("distence22 %.2f",distence);
//        cout<<distence<<endl;
        if (distence > 0.25) {
            cmd_vel_.linear.x = 0.15;
            cmd_vel_.angular.z = 0.00;
            cmd_pub.publish(cmd_vel_);
            //ROS_WARN("APPROACHING");

            return false;
        } else {
            cmd_vel_.linear.x = 0.00;
            cmd_vel_.angular.z = 0.00;
            cmd_pub.publish(cmd_vel_);
            return true;
        }

    }

    bool Solution::findTarget(ucar_msgs::Detectresult &result) {

        //cmd_vel_.angular.z = 0.06;
        //cout<<g_detect_result<<endl;
         ROS_WARN("CALSS IS %d",result.class_id);
        if (!g_finding_flag) {   //没找到则寻找
            //static int restlt_fre;
            if (result.class_id == g_rescue_items) {
                result_fre_ = result_fre_ + 1;
                // ROS_WARN("ID%d",result.class_id);
            }
            if (result_fre_ < 20) {

                //***************寻找逻辑可在这里添加***************
                pid_limit_time_ = ros::Time::now();

                if ( (rpy_data_.z < 0.90 || rpy_data_.z > 0.94) && first_flag) {
                    cmd_vel_.angular.z = MAX_LIMIT;
                    cmd_pub.publish(cmd_vel_);
                    pid_limit_time_ = ros::Time::now();

                } else {     //转圈超时发第二个探索点
                    first_flag = false;
                    if (first_turning_flag) {
                        cmd_vel_.angular.z = 0;
                        cmd_pub.publish(cmd_vel_);
                        first_turning_flag = false;
                    }

                    explore_Goal_Set_Send();
                    if (goal_reach[0] && !goal_reach[1] && !goal_reach[2]) { //到第二个点就转圈
                        if ( (abs(rpy_data_.z) < 3.12)) {
                            turning_flag = true;
                            cmd_vel_.angular.z = MAX_LIMIT;
                            cmd_pub.publish(cmd_vel_);
                            pid_limit_time_ = ros::Time::now();
                        }
                        else {
                            if (turning_flag) {
                                cmd_vel_.angular.z = 0;
                                cmd_pub.publish(cmd_vel_);
                                turning_flag = false;
                            }
                            goal_reach[0] = false;
                            explore_goal_id++;
                        }

                    } else if (!goal_reach[0] && goal_reach[1] && !goal_reach[2]) {  //到过渡点
                        goal_reach[1] = false;
                        explore_goal_id++;
                    } else if (!goal_reach[0] && !goal_reach[1] && goal_reach[2]) { //到第三个点就转圈

                        if (abs(rpy_data_.z) < 3.12) {
                            turning_flag = true;
                            cmd_vel_.angular.z = -MAX_LIMIT;
                            cmd_pub.publish(cmd_vel_);
                            pid_limit_time_ = ros::Time::now();
                        } else {
                            if (turning_flag) {
                                cmd_vel_.angular.z = 0;
                                cmd_pub.publish(cmd_vel_);
                                turning_flag = false;
                            }
                            goal_reach[2] = false;
                            g_logic_id = g_logic_id+1;
                        }
                    }
                }


                //***********************************************


            } else {                              //换成pid *********************************************pid超时处理
                mbf_client_->cancelGoal();
                if(ros::Time::now() - pid_limit_time_<explore_time_limit_){
                    if (result.class_id == g_rescue_items) {
                        ROS_INFO("CX%d",result.c_x);
                        if (result.c_x > 920 && result.c_x < 1000) {
                            g_finding_flag = true;//找到目标目标物品
                            ROS_ERROR("FINGDING");
                        } else {
                            pidCalculate(result.c_x);
                            cmd_vel_.angular.z = ucar_pid.output;
                            cmd_pub.publish(cmd_vel_);
                            ROS_WARN("PID");
                            //ROS_WARN("PID");
                        }
                    }
                } else{
                    result_fre_ = 0;
                    ROS_ERROR("time out");
                }


            }
            return false;
        } else {//找到了就发点 并返回true


            target_nav_time_out_ = false;
            target_goal_pub_flag_ = false;
            target_goal_reach_flag_ = false;
            target_nav_time_ = ros::Time::now();
            pid_limit_time_2 = ros::Time::now();

//            scan_mode_ = 1;
//            std_msgs::Int32 temp_m;
//            temp_m.data = scan_mode_;
//            scan_mode_pub_.publish(temp_m);
//            ROS_WARN("PUB CHANGEMODE");
            ROS_ERROR("FIRST NAV");
            return true;
        }


    }

    void Solution::pidCalculate(int &loc_x) {
        ucar_pid.err = ucar_pid.target - loc_x;

        ucar_pid.output = ucar_pid.Kp * ucar_pid.err +ucar_pid.Ki*ucar_pid.err_acc+ ucar_pid.Kd * (ucar_pid.err - ucar_pid.last_err);
        ucar_pid.last_err = ucar_pid.err;
        ucar_pid.err_acc = ucar_pid.err_acc+ucar_pid.err;
        //cout<<"err is:"<<ucar_pid.err<<"    ";
        if (ucar_pid.output > -ucar_pid.limit_z) ucar_pid.output = -ucar_pid.limit_z;
        if (ucar_pid.output < ucar_pid.limit_z) ucar_pid.output = ucar_pid.limit_z;

        //cout<<"output is"<<ucar_pid.output<<endl;

    }

    void Solution::goalSetSend() {

        if (g_goal_flag[g_goal_id]) {

            move_base_msgs::MoveBaseGoal mbf_goal;
            mbf_goal.target_pose.header.stamp = ros::Time::now();
            mbf_goal.target_pose = g_patrol_list_[g_goal_id];
            mbf_client_->sendGoal(mbf_goal);
            g_goal_flag[g_goal_id] = false;
            ori_run_time_ = ros::Time::now();
            ori_goal_flag_ = false;
            ROS_ERROR("G111SE");
        }
        if(ros::Time::now() - ori_run_time_ > ros::Duration(100) && !ori_goal_flag_){//探索点超时
            ori_goal_flag_ = true;
            //g_goal_flag[g_goal_id] = false;
            mbf_client_->cancelGoal();
            ROS_ERROR("TIMING EXPLOER OUT");
            geometry_msgs::PoseStamped target_nv_stamped;
            target_nv_stamped.header.frame_id = "map";
            //tf2::Quaternion quat_temp;
            //quat_temp.setRPY(0.0, 0.0, explor_time_out_angle_[explore_goal_id]);
            //target_nv_stamped.pose.orientation = toMsg(quat_temp);
            target_nv_stamped.pose.orientation =g_patrol_list_[g_goal_id].pose.orientation;
//            target_nv_stamped.pose.orientation.x = transform.getRotation().x();
//            target_nv_stamped.pose.orientation.y = transform.getRotation().y();
//            target_nv_stamped.pose.orientation.z = transform.getRotation().z();
//            target_nv_stamped.pose.orientation.w = transform.getRotation().y();

            // 等待并获取当前的机器人位置
            listener.waitForTransform("map", "base_link", ros::Time(0), ros::Duration(10.0));
            listener.lookupTransform("map", "base_link", ros::Time(0), transform);
            target_nv_stamped.pose.position.x = transform.getOrigin().x();
            target_nv_stamped.pose.position.y = transform.getOrigin().y();

            move_base_msgs::MoveBaseGoal mbf_goal;
            mbf_goal.target_pose.header.stamp = ros::Time::now();
            mbf_goal.target_pose = target_nv_stamped;
            mbf_client_->sendGoal(mbf_goal);


        }



    }

    void Solution::explore_Goal_Set_Send() {
        if (send_goal_flag[explore_goal_id]) {
            move_base_msgs::MoveBaseGoal mbf_goal;
            mbf_goal.target_pose.header.stamp = ros::Time::now();
            mbf_goal.target_pose = explore_goal_list_[explore_goal_id];
            mbf_client_->sendGoal(mbf_goal);
            send_goal_flag[explore_goal_id] = false;
            timing_out_flag_ = false;
            explore_run_time_ = ros::Time::now();
            ROS_ERROR("GOAL EXPLOR");
        }
        if(ros::Time::now() - explore_run_time_ > explore_time_limit_ && !timing_out_flag_){//探索点超时
            timing_out_flag_ = true;
            mbf_client_->cancelGoal();
            ROS_ERROR("TIMING EXPLOER OUT");
            geometry_msgs::PoseStamped target_nv_stamped;
            target_nv_stamped.header.frame_id = "map";
            tf2::Quaternion quat_temp;
            quat_temp.setRPY(0.0, 0.0, explor_time_out_angle_[explore_goal_id]);
            target_nv_stamped.pose.orientation = toMsg(quat_temp);
            // 等待并获取当前的机器人位置
            listener.waitForTransform("map", "base_link", ros::Time(0), ros::Duration(10.0));
            listener.lookupTransform("map", "base_link", ros::Time(0), transform);
            target_nv_stamped.pose.position.x = transform.getOrigin().x();
            target_nv_stamped.pose.position.y = transform.getOrigin().y();

            move_base_msgs::MoveBaseGoal mbf_goal;
            mbf_goal.target_pose.header.stamp = ros::Time::now();
            mbf_goal.target_pose = target_nv_stamped;
            mbf_client_->sendGoal(mbf_goal);


        }
        if (mbf_client_->getState() == actionlib::SimpleClientGoalState::SUCCEEDED) {
            goal_reach[explore_goal_id] = true;
        }
    }
    void Solution::targetGoalSend() {//每次发点都要把  target_goal_pub_flag_  target_goal_reach_flag_变为false


        if (!target_goal_pub_flag_) {
            target_goal_pub_flag_ = true;
            listener.lookupTransform("/map", "/object_nv", ros::Time(0), transform);
            geometry_msgs::PoseStamped target_nv_stamped;
            target_nv_stamped.header.frame_id = "map";
            target_nv_stamped.pose.position.x = transform.getOrigin().x();
            target_nv_stamped.pose.position.y = transform.getOrigin().y();

            // 旋转信息（四元数形式）
            tf::Quaternion quat = transform.getRotation();
            target_nv_stamped.pose.orientation.x = quat.x();
            target_nv_stamped.pose.orientation.y = quat.y();
            target_nv_stamped.pose.orientation.z = quat.z();
            target_nv_stamped.pose.orientation.w = quat.w();
            move_base_msgs::MoveBaseGoal target_nv_goal;
            target_nv_goal.target_pose.header.stamp = ros::Time::now();
            target_nv_goal.target_pose = target_nv_stamped;
            mbf_client_->sendGoal(target_nv_goal);
        }

        if (ros::Time::now() - target_nav_time_ > explore_time_limit_ && !target_nav_time_out_) {//探索点超时
            target_nav_time_out_ = true;
            mbf_client_->cancelGoal();
            target_goal_reach_flag_ = true;

        }

        if (mbf_client_->getState() == actionlib::SimpleClientGoalState::SUCCEEDED) {
            target_goal_reach_flag_ = true;
        }

    }

    void Solution::speedPlay() {
        if (g_speech_flag[g_speech_id]) {
            switch (g_speech_id) {
                case 0://播报恐怖分子任务
                    if (g_detect_result.class_id == 0) {
                        system("aplay /home/iflytek/ucar_ws/src/ucar_tts/1.3speed/terrorist_1.wav &");
                        //一个恐怖分子对应物品为警棍  id为4
                        g_rescue_items = 4;

                    }
                    if (g_detect_result.class_id == 1) {
                        system("aplay /home/iflytek/ucar_ws/src/ucar_tts/1.3speed/terrorist_2.wav &");
                        //两个恐怖分子对应物品为防弹衣  id为6
                        g_rescue_items = 6;
                    }
                    if (g_detect_result.class_id == 2) {
                        system("aplay /home/iflytek/ucar_ws/src/ucar_tts/1.3speed/terrorist_3.wav &");
                        //三个恐怖分子对应物品为烟雾弹  id为5
                        g_rescue_items = 5;
                    }
                    break;
                case 2://播报找到救援物资
                    if (g_rescue_items == 4) {  //
                        system("aplay /home/iflytek/ucar_ws/src/ucar_tts/1.3speed/get_spontoon.wav &");
                        //警棍

                    }
                    if (g_rescue_items == 6) {
                        system("aplay /home/iflytek/ucar_ws/src/ucar_tts/1.3speed/get_bulletproof_vest.wav &");
                        //防弹衣

                    }
                    if (g_rescue_items == 5) {
                        system("aplay /home/iflytek/ucar_ws/src/ucar_tts/1.3speed/get_teargas.wav &");
                        //为烟雾弹  id为5

                    }
                    ROS_WARN("SPEECH AID");
                    break;
                case 1://播报找到救援包
                    system("aplay /home/iflytek/ucar_ws/src/ucar_tts/1.3speed/get_first_aid_kit.wav &");
                    break;

                default:
                    break;

            }
            g_speech_flag[g_speech_id] = false;
            g_start_time = ros::Time::now();
        }
        if (g_speech_flag[g_speech_id]) {
            g_start_time = ros::Time::now();
        }

    }

    void Solution::runSolution() {

        ucar_msgs::Detectresult temp_result = g_detect_result;
        ros::Duration duration(2);
        ros::Duration detect_dt(1);
        detect_start_pub_.publish(start_detect_flag_);
        scan_start_pub_.publish(start_scan_flag_);
        follow_start_pub_.publish(start_follow_flag_);

        switch (g_logic_id) {
            case 0:         //唤醒词启动
                if (g_start_flag && ros::Time::now() - g_start_time > duration) {
                    g_logic_id = g_logic_id + 1;
                    ROS_INFO("START");



                }
                break;
            case 1:         //到达识别恐怖分子点位
                goalSetSend();
                if (mbf_client_->getState() == actionlib::SimpleClientGoalState::SUCCEEDED) {
                    g_logic_id = g_logic_id + 1;
                    g_goal_id = g_goal_id + 1;
                    ROS_INFO("goal 0 success ");
                    start_detect_flag_.data = true;
                    g_start_time = ros::Time::now();
                    ROS_INFO("open detect ");
                    system("rosnode kill /speech_command_node");
                }
                break;
            case 2:       //识别恐怖分子数量并播报
                if (ros::Time::now() - g_start_time > detect_dt) {
                    if (temp_result.class_id == 0 || temp_result.class_id == 1 || temp_result.class_id == 2) {
                        speedPlay();
                        if (ros::Time::now() - g_start_time > duration) {
                            g_logic_id = g_logic_id + 1;
                            g_speech_id = g_speech_id + 1;
                            start_detect_flag_.data = false;
                            ROS_INFO("logic 2");
                            ROS_INFO("close detect");
                        }
                    }
                }

                break;
            case 3:      //到达上桥点
                goalSetSend();
                if (mbf_client_->getState() == actionlib::SimpleClientGoalState::SUCCEEDED) {
                    g_logic_id = g_logic_id + 1;
                    g_goal_id = g_goal_id + 1;
                    ROS_INFO("goal 1 success ");
                    ROS_INFO("logic 3");
                }
                break;
            case 4:      //过桥到达点
                goalSetSend();
                if (mbf_client_->getState() == actionlib::SimpleClientGoalState::SUCCEEDED) {
                    g_logic_id = g_logic_id + 1;
                    g_goal_id = g_goal_id + 1;
                    ROS_INFO("goal 2 success ");
                    ROS_INFO("logic 4");
                    start_scan_flag_.data = true;
                    ROS_INFO("open scan");

                }
                break;
            case 5://找到急救包 播报语音
                goalSetSend();
                static bool rescue_track_flag;
                if (mbf_client_->getState() == actionlib::SimpleClientGoalState::SUCCEEDED) {
                    if (rescue_track_flag) {
                        speedPlay();
                        if (ros::Time::now() - g_start_time > duration) {
                            g_speech_id = g_speech_id + 1;
                            g_logic_id = g_logic_id + 1;
                            g_goal_id = g_goal_id + 1;
                            ROS_INFO("goal 3 success ");
                            ROS_INFO("logic 5");
                        }
                    } else {
                        rescue_track_flag = endApproaching();
                    }
                }

                break;

            case 6://到达过桥点
                goalSetSend();
                if (mbf_client_->getState() == actionlib::SimpleClientGoalState::SUCCEEDED) {
                    g_logic_id = g_logic_id + 1;
                    g_goal_id = g_goal_id + 1;
                    ROS_INFO("goal 4 success ");
                    ROS_INFO("logic 6");
                    ROS_INFO("NONONONO");
                    start_detect_flag_.data = true;
                    ROS_INFO("open detect");
                }
                //ROS_INFO("logic 7");
                break;
            case 7:      //寻找物资并成功追踪  播报追踪成功语音
                static bool find_flag;
                targetGoalSend();
                if (find_flag) {
                    //找到目标后处理部分***********************************************
                    static bool track_flag;
                    if (target_goal_reach_flag_ &&
                        track_close_flag&&track_close2_flag) {//是第三次发点成功
                        // track_flag = true;
                        if (track_flag) {
                            speedPlay();
                            ROS_INFO("Track sucess");
                            if (ros::Time::now() - g_start_time > duration) {
                                g_logic_id = g_logic_id + 1;
                                g_speech_id = g_speech_id + 1;
                                ROS_INFO("logic 7");

                            }
                        } else {
                            track_flag = endApproaching();
                            //ROS_INFO("Tracking 2");
                        }

                    } else if (target_goal_reach_flag_ &&
                               !track_close_flag&&!track_close2_flag) {  //第二次发点

//                                if (ros::Time::now() - pid_limit_time_2 < explore_time_limit_) {//二次对准  第二次发点

                        if(temp_result.class_id == g_rescue_items){
                            if (temp_result.c_x > 940 && temp_result.c_x < 980) {
                                //g_finding_flag = true;//找到目标物品
                                //                                    if(explore_goal_id<2)  explore_goal_id++;
                                ROS_ERROR("FINGDING2");
                                cmd_vel_.angular.z = 0;
                                cmd_pub.publish(cmd_vel_);
                                track_close_flag = true;
                                target_nav_time_out_ = false;
                                target_goal_pub_flag_ = false;
                                target_goal_reach_flag_ = false;
                                target_nav_time_ = ros::Time::now();

                                ROS_WARN("SECOND NAV2");
                                scan_mode_ = 1;
                                std_msgs::Int32 temp_m;
                                temp_m.data = scan_mode_;
                                scan_mode_pub_.publish(temp_m);
                            } else {
                                pid2_time_ = ros::Time::now();
                                pidCalculate(temp_result.c_x);
                                cmd_vel_.angular.z = ucar_pid.output;
                                cmd_pub.publish(cmd_vel_);
                                ROS_WARN("PID2");
                            }
                        }else if(ros::Time::now() - pid2_time_ >ros::Duration(0.5)){
                            cmd_vel_.angular.z = MAX_LIMIT;
                            cmd_pub.publish(cmd_vel_);
                            ROS_ERROR("sround2");

                        }
                        if(ros::Time::now()-pid2_time_ >ros::Duration(10)){
                            //g_logic_id = g_logic_id+1;
                            result_fre_ = 0;
                            g_finding_flag = false;
                            find_flag = false;
                            ROS_WARN("NOTICE");
                        }




                    } else if(target_goal_reach_flag_&&track_close_flag&&!track_close2_flag){//发布聚类点  法之前 先对准
                        //ROS_INFO("Tracking 1");
                        // track_flag = false;
//                        if(target_nav_time_out_){
                        if (temp_result.class_id == g_rescue_items) {
                            if (temp_result.c_x > 940 && temp_result.c_x < 980) {
                                //g_finding_flag = true;//找到目标物品
                                //                                    if(explore_goal_id<2)  explore_goal_id++;
                                ROS_ERROR("FINGDING3");
                                cmd_vel_.angular.z = 0;
                                cmd_pub.publish(cmd_vel_);
                                track_close2_flag = true;
                                target_nav_time_out_ = false;
                                target_goal_pub_flag_ = false;
                                target_goal_reach_flag_ = false;
                                target_nav_time_ = ros::Time::now();

                            } else {
                                pid2_time_ = ros::Time::now();
                                pidCalculate(temp_result.c_x);
                                cmd_vel_.angular.z = ucar_pid.output;
                                cmd_pub.publish(cmd_vel_);
                                ROS_WARN("PID3");
                            }
                        }else if(ros::Time::now() - pid2_time_ >ros::Duration(0.5)){
                            cmd_vel_.angular.z = MAX_LIMIT;
                            cmd_pub.publish(cmd_vel_);
                            ROS_ERROR("sround3");
                            //pid2_time_ = ros::Time::now();
                        }
                        if(ros::Time::now()-pid2_time_ >ros::Duration(10)){
                            // cmd_vel_.linear.x = -0.08;
                            //  g_logic_id = g_logic_id+1;
                            result_fre_ = 0;
                            g_finding_flag = false;
                            find_flag = false;
                            ROS_WARN("NOTICE");
                        }
//                            else if(temp_result.class_id == 7){
//                                cmd_vel_.angular.z = MAX_LIMIT;
//                                cmd_pub.publish(cmd_vel_);
//                                ROS_ERROR("sround3");
//                            }
//                        } else{
//                            track_close2_flag = true;
//                            target_nav_time_out_ = false;
//                            target_goal_pub_flag_ = false;
//                            target_goal_reach_flag_ = false;
//                            target_nav_time_ = ros::Time::now();
//                        }


                    }

                } else {
                    find_flag = findTarget(temp_result);

                }

                break;
            case 8:      //到达过桥点
                goalSetSend();
                if (mbf_client_->getState() == actionlib::SimpleClientGoalState::SUCCEEDED) {
                    start_detect_flag_.data = false;
                    ROS_INFO("close detect");
                    start_scan_flag_.data = false;
                    ROS_INFO("close scan");
                    g_logic_id = g_logic_id + 1;
                    g_goal_id = g_goal_id + 1;
                    ROS_INFO("goal 5 success ");
                    ROS_INFO("logic 8");
                }
                break;
            case 9://到达原点
                goalSetSend();
                if (mbf_client_->getState() == actionlib::SimpleClientGoalState::SUCCEEDED) {
                    g_logic_id = g_logic_id + 1;
                    g_goal_id = g_goal_id + 1;
                    ROS_INFO("goal 6 success ");
                    ROS_INFO("logic 9");
                }
                //ROS_INFO("logic 7");
                break;
            case 10://到达寻线
//                goalSetSend();
//                if (mbf_client_->getState() == actionlib::SimpleClientGoalState::SUCCEEDED) {
//                    g_logic_id = g_logic_id + 1;
//                    g_goal_id = g_goal_id + 1;
//                    ROS_INFO("goal 7 success ");
//                    ROS_INFO("logic 10");
//                    system("rosnode kill /ucar_detect");
//                }
                if (rpy_data_.z > -1.57) {
                    cmd_vel_.angular.z = MAX_LIMIT;
                    cmd_pub.publish(cmd_vel_);
                } else{
                    g_logic_id = g_logic_id + 1;
                    ROS_INFO("goal 7 success ");
                    ROS_INFO("logic 10");
                    system("rosnode kill /ucar_detect");
                    system("rosnode kill /ucar_scan");
                }
                break;
            case 11:
                //ROS_INFO("logic 11");
                start_follow_flag_.data = true;
                //system("aplay /home/iflytek/ucar_ws/src/ucar_tts/1.3speed/terrorist_2.wav &");
                //follow_start_pub_.publish(start_detect_flag_);
                break;

            default:
                break;

        }
        //识别恐怖分子人数

        //到达救援场地

        //寻找目标
        //ucar_msgs::Detectresult temp_result = g_detect_result;
        //findTarget(temp_result);

    }

}


/*

ros::Time before_time_ = ros::Time::now();
process();
ros::Time now = ros::Time::now();    //单位: s
std::cout << "time:" << (now - before_time_).toSec()*1000 << std::endl;
before_time_ = now;

 */