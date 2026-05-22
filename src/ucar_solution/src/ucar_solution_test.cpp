#include "ucar_solution.h"


namespace ucar_solution{
    Solution_test::Solution_test(ros::NodeHandle &nh) {
        ros::NodeHandle navi_nh(nh, "navigation");
        mbf_client_ =
                std::make_unique<actionlib::SimpleActionClient<move_base_msgs::MoveBaseAction>>("move_base", true);
        if (!mbf_client_->waitForServer(ros::Duration(10.0))) {
            ROS_INFO("Waiting for the move_base action server to come up");
        }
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
        }
    }
        void Solution_test::goalSetSend() {

        if (g_goal_flag[g_goal_id]) {

            move_base_msgs::MoveBaseGoal mbf_goal;
            mbf_goal.target_pose.header.stamp = ros::Time::now();
            mbf_goal.target_pose = g_patrol_list_[g_goal_id];
            mbf_client_->sendGoal(mbf_goal);
            g_goal_flag[g_goal_id] = false;
        }


    }
        void Solution_test::explore_Goal_Set_Send() {
        if (send_goal_flag[explore_goal_id]) {
            move_base_msgs::MoveBaseGoal mbf_goal;
            mbf_goal.target_pose.header.stamp = ros::Time::now();
            mbf_goal.target_pose = explore_goal_list_[explore_goal_id];
            mbf_client_->sendGoal(mbf_goal);
            send_goal_flag[explore_goal_id] = false;
            timing_out_flag_ = false;
            g_start_time = ros::Time::now();
        }
        if(ros::Time::now() - g_start_time > explore_time_limit_ && !timing_out_flag_){//探索点超时
            timing_out_flag_ = true;
            mbf_client_->cancelGoal();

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
        void Solution_test::targetGoalSend() {//每次发点都要把  target_goal_pub_flag_  target_goal_reach_flag_变为false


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

    void Solution_test::runSolution() {
        
        ros::Duration duration(2);
        ros::Duration detect_dt(1);
        switch (g_logic_id) {
            case 0:        
                    g_logic_id = g_logic_id + 1;
                    ROS_INFO("START");
                break;
            case 1:
                goalSetSend();
                if(mbf_client_->getState() == actionlib::SimpleClientGoalState::SUCCEEDED){
                    g_logic_id = g_logic_id + 1;
                    g_goal_id = g_goal_id + 1;
                    g_start_time = ros::Time::now();
                    ros::Duration duration(1.0);
                    duration.sleep();                 
                }    
                break;
            case 2:
                goalSetSend();
                if(mbf_client_->getState() == actionlib::SimpleClientGoalState::SUCCEEDED){
                    g_logic_id = g_logic_id + 1;
                    g_goal_id = g_goal_id + 1;
                    g_start_time = ros::Time::now();
                    ros::Duration duration(1.0);
                    duration.sleep();                
                }    
                break;
            case 3:
                goalSetSend();
                if(mbf_client_->getState() == actionlib::SimpleClientGoalState::SUCCEEDED){
                    g_logic_id = g_logic_id + 1;
                    g_goal_id = g_goal_id + 1;
                    g_start_time = ros::Time::now();
                    ros::Duration duration(1.0);
                    duration.sleep();                
                }    
                break;
            case 4:
                goalSetSend();
                if (mbf_client_->getState() == actionlib::SimpleClientGoalState::SUCCEEDED) {
                    g_logic_id = g_logic_id + 1;
                    g_goal_id = g_goal_id + 1;
                break;
            
                
                default:
                break;
            }      
        }
    }
}