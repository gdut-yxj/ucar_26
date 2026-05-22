
// Created by hanzimo on 23-4-21.
//

//

#include "ucar_solution.h"

using namespace std;
using namespace Eigen;

// 标准

namespace ucar_slam_solution
{

    Solution::Solution(ros::NodeHandle &nh)
    {
        ros::NodeHandle navi_nh(nh, "navigation");

        mbf_client_ =
            std::make_unique<actionlib::SimpleActionClient<move_base_msgs::MoveBaseAction>>("move_base", true);
        if (!mbf_client_->waitForServer(ros::Duration(10.0)))
        {
            ROS_INFO("Waiting for the move_base action server to come up");
        }
        clear_costmaps_client = nh.serviceClient<std_srvs::Empty>("/move_base/clear_costmaps");
        //     if (!clear_costmaps_client.waitForExistence(ros::Duration(10.0))) {
        //     ROS_ERROR("Clear costmaps service not available!");
        // }
        detect_client_ = nh.serviceClient<ucar_msgs::yolov5_infer>("/yolov5_infer");
        qrcode_client_ = nh.serviceClient<ucar_msgs::QRCode>("/qrcode_detect_service");

        start_sub = nh.subscribe("/ucar/is_start", 100, &Solution::startCallback, this);
        scan_sub_ = nh.subscribe("/scan", 1000, &Solution::scanCallback, this);
        rpy_sub_ = nh.subscribe("/rpy_topic", 100, &Solution::rpyCallback, this);
        track_sub = nh.subscribe("/track_finish", 10, &Solution::trackfinishCallback, this);
        object_pose_sub = nh.subscribe("/object_pose", 100, &Solution::objectPoseCallback, this);
        name_sub = nh.subscribe("/gazebo/name", 10, &Solution::objectNameCallback, this);
        tf_sub = nh.subscribe("/tf_msg", 10, &Solution::tfCallback, this);
        nv_goal_sub = nh.subscribe("/nv_goal_msg", 10, &Solution::nv_goalCallback, this);
        room_id_sub = nh.subscribe("/gazebo/room_id", 10, &Solution::Room_idCallback, this);
        finish_sub = nh.subscribe("/gazebo/finish_flag", 10, &Solution::FinishflagCallback, this);
        patrolline_finish_sub = nh.subscribe("/ucar_patrolline_finish_flag", 10, &Solution::PatrollinefinishCallback, this);
        odom_sub = nh.subscribe("/odom", 10, &Solution::odomCallback, this);
        scan_beginning_sub = nh.subscribe("/scan_beginning_flag", 10, &Solution::ScanbeginningCallback, this);
        send_goal_sub = nh.subscribe("/send_goal", 10, &Solution::SendgoalCallback, this);

        cmd_pub = nh.advertise<geometry_msgs::Twist>("/cmd_vel", 50);
        scan_mode_pub_ = nh.advertise<std_msgs::Int32>("/scan_mode", 10);
        scan_start_pub_ = nh.advertise<std_msgs::Bool>("/scan_start", 10);
        detect_start_pub_ = nh.advertise<std_msgs::Bool>("/detect_start", 10);
        follow_start_pub_ = nh.advertise<std_msgs::Bool>("/follow_start", 10);
        scan_angle_pub_ = nh.advertise<std_msgs::Float64>("/scan_angle", 10);       // 发布雷达与相机坐标系的角度差
        track_start_pub_ = nh.advertise<std_msgs::Bool>("/track_start", 10);        // 开始track
        gazebo_start_pub_ = nh.advertise<std_msgs::Bool>("/gazebo/start_flag", 10); // 开始仿真任务
        patrolline_pub = nh.advertise<std_msgs::Bool>("/ucar_patrolline", 10);
        pass_pub = nh.advertise<std_msgs::Bool>("/ucar_detect/traffic_light", 10);
        track_tf_pub = nh.advertise<std_msgs::Bool>("/track_tf", 10);

        string_pub_ = nh.advertise<std_msgs::String>("/gazebo/need_project_name", 10);

        nh.getParam("solution", solution);
        navi_nh.getParam("speed", MAX_LIMIT);
        XmlRpc::XmlRpcValue explore_goal;
        navi_nh.getParam("explore_goal", explore_goal);
        for (int i = 0; i < explore_goal.size(); ++i)
        {
            ROS_ASSERT(explore_goal[i].getType() == XmlRpc::XmlRpcValue::TypeArray);
            geometry_msgs::PoseStamped pose_stamped;
            pose_stamped.header.frame_id = "map";

            ROS_ASSERT(explore_goal[i][0].getType() == XmlRpc::XmlRpcValue::TypeDouble and
                       explore_goal[i][1].getType() == XmlRpc::XmlRpcValue::TypeDouble and
                       explore_goal[i][2].getType() == XmlRpc::XmlRpcValue::TypeDouble);

            pose_stamped.pose.position.x = static_cast<double>(explore_goal[i][0]);
            pose_stamped.pose.position.y = static_cast<double>(explore_goal[i][1]);

            explor_time_out_angle_[i] = static_cast<double>(explore_goal[i][2]);

            tf2::Quaternion quat;
            quat.setRPY(0.0, 0.0, static_cast<double>(explore_goal[i][2]));
            pose_stamped.pose.orientation = toMsg(quat);
            explore_goal_.push_back(pose_stamped);
            // cout<<quat.z()<<endl;
        }
        XmlRpc::XmlRpcValue explore_goal_two;
        navi_nh.getParam("explore_goal_two", explore_goal_two);
        for (int i = 0; i < explore_goal_two.size(); ++i)
        {
            ROS_ASSERT(explore_goal_two[i].getType() == XmlRpc::XmlRpcValue::TypeArray);
            geometry_msgs::PoseStamped pose_stamped;
            pose_stamped.header.frame_id = "map";

            ROS_ASSERT(explore_goal_two[i][0].getType() == XmlRpc::XmlRpcValue::TypeDouble and
                       explore_goal_two[i][1].getType() == XmlRpc::XmlRpcValue::TypeDouble and
                       explore_goal_two[i][2].getType() == XmlRpc::XmlRpcValue::TypeDouble);

            pose_stamped.pose.position.x = static_cast<double>(explore_goal_two[i][0]);
            pose_stamped.pose.position.y = static_cast<double>(explore_goal_two[i][1]);

            explor_time_out_angle_[i] = static_cast<double>(explore_goal_two[i][2]);

            tf2::Quaternion quat;
            quat.setRPY(0.0, 0.0, static_cast<double>(explore_goal_two[i][2]));
            pose_stamped.pose.orientation = toMsg(quat);
            explore_goal_two_.push_back(pose_stamped);
            // cout<<quat.z()<<endl;
        }
    }

    void Solution::nv_goalCallback(const std_msgs::Bool &msg)
    {
        nv_goal = msg.data;
    }
    void Solution::objectPoseCallback(const geometry_msgs::PoseStamped &msg)
    {
        target_pose = msg;
    }

    void Solution::rpyCallback(const geometry_msgs::Vector3 &rpy_data)
    {
        rpy_data_ = rpy_data;
        // ROS_INFO("rpy_data %f", rpy_data_.z);
    }

    void Solution::objectNameCallback(const std_msgs::String::ConstPtr &name)
    {
        objectname = name->data;
    }

    void Solution::Room_idCallback(const std_msgs::Int32 &id)
    {
        room_num = id.data;
    }

    void Solution::FinishflagCallback(const std_msgs::Bool &flag)
    {
        gazebo_flag = flag.data;
    }
    void Solution::startCallback(const std_msgs::Bool &start_flag)
    {
        if (start_flag.data && !g_start_flag)
        {
            g_start_flag = true;
            g_start_time = ros::Time::now();
        }
    }

    void Solution::scanCallback(const sensor_msgs::LaserScan::ConstPtr &scan_ptr)
    {
        scan_msg_ = *scan_ptr;
    }

    void Solution::trackfinishCallback(const std_msgs::Bool &track_finish_flag)
    {
        track_finish = track_finish_flag.data;
    }

    void Solution::PatrollinefinishCallback(const std_msgs::Bool &patrolline_finish)
    {
        patrolline_finish_flag = patrolline_finish.data;
    }

    void Solution::odomCallback(const nav_msgs::Odometry::ConstPtr &odom_msg)
    {
        odom_msg_ = *odom_msg;
    }
    void Solution::ScanbeginningCallback(const std_msgs::Bool &scan)
    {
        avoid_flag = scan.data;
    }

    void Solution::tfCallback(const geometry_msgs::TransformStamped &tf)
    {
        tf_msg = tf;
    }
    void Solution::SendgoalCallback(const std_msgs::Bool &flag)
    {
         send_goal=flag.data;    
    }
    // 0  蛋糕：0可乐：1 牛奶：2
    // 1  辣椒：3   西红柿：4  土豆：5
    // 2   苹果：6   香蕉：7   西瓜：8
    void Solution::searchTarget()
    {
        if (explore_cnt <= 3)
        {
            bool first_rotation = true;
            rotation_count = 0;
            while ((!find_target_flag) && (rotation_count <= 3))
            {
                ucar_msgs::yolov5_infer srv;
                if (!detect_client_.call(srv))
                {
                    ROS_ERROR("Failed to call service");
                    break;
                }

                if (srv.response.success && Judge_obj(kind, srv.response.class_ids))
                {
                    // 目标找到的处理
                    ROS_INFO("Target found!");
                    find_target_flag = true;
                    start_scan_flag_.data = true;
                    int obj_result = 0;
                    int num_object = srv.response.class_ids.size();
                    if (num_object == 1)
                    {
                        float x1 = srv.response.boxes[0];
                        float x2 = srv.response.boxes[2];
                        ROS_INFO("class_id=%d", srv.response.class_ids[0]);
                        object_id = srv.response.class_ids[0];
                        scan_angle_.data = Caculate_angle(x1, x2);
                    }
                    else
                    {
                        int class_id[11];
                        for (int i = 0; i < num_object; i++)
                        {
                            class_id[i] = srv.response.class_ids[i];
                            ROS_INFO("class_id=%d", class_id[i]);
                        }
                        obj_result = Find_obj(kind, class_id, num_object);
                        object_id = class_id[obj_result];
                        ROS_INFO("obj_result=%d", obj_result);
                        int index = obj_result * 4;
                        float x1 = srv.response.boxes[index];
                        float x2 = srv.response.boxes[index + 2];
                        scan_angle_.data = Caculate_angle(x1, x2);
                    }
                    rotation_flag = true;
                }
                else
                {
                    ROS_INFO("Rotating to search target");
                    ros::spinOnce();
                    current_yaw = rpy_data_.z;

                    if (first_rotation)
                    {
                        start_yaw = current_yaw;
                        first_rotation = false;
                        rotation_flag = true;
                    }

                    if (rotation_flag)
                    {
                        start_yaw = current_yaw;
                        rotation_flag = false;
                    }

                    target_yaw = normalizeAngle(start_yaw + yaw_diff);
                    angle_error = angularError(target_yaw, current_yaw);

                    do
                    {
                        ros::spinOnce();
                        current_yaw = rpy_data_.z;
                        angle_error = angularError(target_yaw, current_yaw);
                        double speed_gain = 0.8;
                        double direction = (angle_error > 0) ? 1.0 : -1.0;
                        cmd_vel_.angular.z = direction * std::min(
                                                             1.0,
                                                             speed_gain + 0.8 * fabs(angle_error));
                        cmd_pub.publish(cmd_vel_);
                        ros::Duration(0.02).sleep();
                    } while (fabs(angle_error) > 0.05 && ros::ok());
                    cmd_vel_.angular.z = 0;
                    cmd_pub.publish(cmd_vel_);
                    rotation_flag = true;
                    rotation_count++;
                }
                ros::Duration(0.5).sleep();
            }

            if (rotation_count > 6)
            {
                ROS_WARN("Target search failed after %d rotations", rotation_count);
            }
        }
        else
        {
            ROS_INFO("Fail after three exploring");
        }
        explore_cnt++;
    }

    void Solution::Send_explore_Goal()
    {
        if (send_goal_flag[explore_goal_id])
        {
            std_srvs::Empty srv;
            if (clear_costmaps_client.call(srv))
            {
                ROS_INFO("Costmaps cleared successfully!");
            }
            else
            {
                ROS_ERROR("Failed to call clear_costmaps service");
            }
            move_base_msgs::MoveBaseGoal mbf_goal;
            mbf_goal.target_pose.header.stamp = ros::Time::now();
            mbf_goal.target_pose.header.frame_id = "map";
            ROS_INFO("explore_id=%d", explore_goal_id);
            mbf_goal.target_pose = explore_goal_[explore_goal_id];
            mbf_client_->sendGoal(mbf_goal);
            send_goal_flag[explore_goal_id] = false;
            timing_out_flag_ = false;
            explore_run_time_ = ros::Time::now();
            ROS_ERROR("GOAL EXPLOR");
        }
        if (mbf_client_->getState() == actionlib::SimpleClientGoalState::SUCCEEDED)
        {
            goal_reach[explore_goal_id] = true;
        }
    }
    void Solution::Send_explore_Goal_()
    {
        if (send_goal_flag[explore_goal_id])
        {
            std_srvs::Empty srv;
            if (clear_costmaps_client.call(srv))
            {
                ROS_INFO("Costmaps cleared successfully!");
            }
            else
            {
                ROS_ERROR("Failed to call clear_costmaps service");
            }
            move_base_msgs::MoveBaseGoal mbf_goal;
            mbf_goal.target_pose.header.stamp = ros::Time::now();
            mbf_goal.target_pose.header.frame_id = "map";
            ROS_INFO("explore_id=%d", explore_goal_id);
            mbf_goal.target_pose = explore_goal_two_[explore_goal_id];
            mbf_client_->sendGoal(mbf_goal);
            send_goal_flag[explore_goal_id] = false;
            timing_out_flag_ = false;
            explore_run_time_ = ros::Time::now();
            ROS_ERROR("GOAL EXPLOR");
        }
        if (mbf_client_->getState() == actionlib::SimpleClientGoalState::SUCCEEDED)
        {
            goal_reach[explore_goal_id] = true;
        }
    }

    float Solution::Caculate_angle(float x1, float x2)
    {
        float x_center = (x1 + x2) / 2.0f;
        float cx = width / 2.0f;  // 图像中心
        float dx = x_center - cx; // 像素偏移量（带方向）
        ROS_INFO("x_center=%f", x_center);
        ROS_INFO("dx=%f", dx);
        // 将视场角从角度转换为弧度
        float fov_rad = camera_horizontal_fov * M_PI / 180.0f;
        // 计算焦距 (像素单位)
        float focal_length = (width / 2.0f) / std::tan(fov_rad / 2.0f);
        // 计算角度（弧度），再转为角度
        float angle_rad = std::atan2(dx, focal_length);
        float angle_deg = angle_rad * 180.0f / M_PI;
        ROS_INFO("Corrected angle: %f deg", angle_deg);
        return angle_deg; // 返回角度制结果
        // float  x_center = (x1+x2) / 2.0;
        // float dx = x_center - (width / 2.0);
    }

    int Solution::Find_obj(int kind, int object_id[], int num_object)
    {
        for (int i = 0; i < num_object; i++)
        {
            if (kind == 0)
            {
                if (object_id[i] == 2 || object_id[i] == 3 || object_id[i] == 9)
                {
                    return i;
                }
            }
            if (kind == 1)
            {
                if (object_id[i] == 4 || object_id[i] == 5 || object_id[i] == 10)
                {
                    return i;
                }
            }
            if (kind == 2)
            {
                if (object_id[i] == 0 || object_id[i] == 7 || object_id[i] == 8)
                {
                    return i;
                }
            }
        }
    }

    void Solution::Gazebo_obj(std::string name)
    {
        if (name == "pepper")
            gazebo_obj_id = 4;
        if (name == "coke")
            gazebo_obj_id = 2;
        if (name == "apple")
            gazebo_obj_id = 7;
        if (name == "milk")
            gazebo_obj_id = 3;
        if (name == "banana")
            gazebo_obj_id = 8;
        if (name == "potato")
            gazebo_obj_id = 10;
        if (name == "tomato")
            gazebo_obj_id = 5;
        if (name == "cake")
            gazebo_obj_id = 9;
        if (name == "watermelon")
            gazebo_obj_id = 0;
    }
    bool Solution::Judge_obj(int kind, const std::vector<unsigned char> &object_id)
    {
        int num_object = object_id.size();
        for (int i = 0; i < num_object; i++)
        {
            if (kind == 0)
            {
                if (object_id[i] == 2 || object_id[i] == 3 || object_id[i] == 9)
                {
                    return true;
                }
            }
            if (kind == 1)
            {
                if (object_id[i] == 4 || object_id[i] == 5 || object_id[i] == 10)
                {
                    return true;
                }
            }
            if (kind == 2)
            {
                if (object_id[i] == 0 || object_id[i] == 7 || object_id[i] == 8)
                {
                    return true;
                }
            }
        }
        return false;
    }

    double Solution::angularError(double target, double current)
    {
        double error = target - current;
        while (error > M_PI)
            error -= 2 * M_PI;
        while (error < -M_PI)
            error += 2 * M_PI;
        return error;
    }

    double Solution::normalizeAngle(double angle)
    {
        angle = fmod(angle, 2 * M_PI);
        if (angle < 0)
            angle += 2 * M_PI;
        return angle;
    }

    void Solution::goDestination()
    {
        if (find_target_flag)
        {
            if (pub_once)
            {
                scan_angle_pub_.publish(scan_angle_);
                start_scan_flag_.data = true;
                track_tf_flag.data = true;
                track_tf_pub.publish(track_tf_flag);
                scan_start_pub_.publish(start_scan_flag_);
                start_track_flag_.data = true;
                track_start_pub_.publish(start_track_flag_);
                ROS_INFO("successs");
                pub_once = false;
            }
        }
        else
        {
            if ((goal_reach[1]) && (!goal_reach[2]) && explore_cnt == 0)
            {
                searchTarget();
                if (!find_target_flag)
                {
                    explore_goal_id++;
                }
            }
            else if ((goal_reach[1]) && (goal_reach[2]))
            {
                searchTarget();
            }
        }
    }

    void Solution::Laser_stop()
    {
        double target_min_angle = -0.1;
        double target_max_angle = 0.1;
        int start_index = static_cast<int>((target_min_angle - scan_msg_.angle_min) / scan_msg_.angle_increment);
        int end_index = static_cast<int>((target_max_angle - scan_msg_.angle_min) / scan_msg_.angle_increment);

        start_index = std::max(0, start_index);
        end_index = std::min(static_cast<int>(scan_msg_.ranges.size() - 1), end_index);

        for (int i = start_index; i <= end_index; ++i)
        {
            if ((std::isfinite(scan_msg_.ranges[i])) && (scan_msg_.ranges[i] > 0.1 && scan_msg_.ranges[i] < 0.25))
            {
                stop_flag = true;
                break;
            }
        }
        if (!stop_flag)
        {
            cmd_vel_.linear.x = 0.25;
        }
        else
        {
            cmd_vel_.linear.x = 0.0;
        }
        cmd_pub.publish(cmd_vel_);
    }
    bool Solution::timer(double second)
    {
        if (!time_flag)
        {
            start_time_ = ros::Time::now();
            time_flag = true;
        }
        duration_ = ros::Time::now() - start_time_;
        if (duration_.toSec() > second)
        {
            time_flag = false;
            return true;
        }
        else
        {
            return false;
        }
    }

    void Solution::runSolution_track()
    {
        ros::Duration duration(0.5);
        ros::Duration duration_start(1);
        ros::Duration duration_finish_fangzhen(1);
        follow_start_pub_.publish(start_follow_flag_);
        switch (g_logic_id)
        {
        case 0: // 唤醒词启动
            if (g_start_flag && ros::Time::now() - g_start_time > duration_start)
            {
                g_logic_id = g_logic_id + 1;
                ROS_INFO("START");
            }
            break;
        case 1: // 到达二维码识别点位
            Send_explore_Goal();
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
                if (timer(0.5))
                {
                    Broadcast_kind();
                    g_start_time = ros::Time::now();
                    g_logic_id = g_logic_id + 1;
                    explore_goal_id++;
                    system("rosnode kill /speech_command_node");
                    system("rosnode kill /qrcode_service_node");
                }
            }
            break;
        case 2:
            // 探索部分
            if (ros::Time::now() - g_start_time > duration)
            {
                Send_explore_Goal();
                goDestination();
                if (track_finish && timer(0.5))
                {
                    send_goal=false;
                    Broadcast_object();
                    g_start_time = ros::Time::now();
                    g_logic_id = g_logic_id + 1;
                    explore_goal_id = 3; // 反真导航点
                    track_finish = false;
                }
            }
            break;
        case 3:
            if (ros::Time::now() - g_start_time > duration)
            {
                Send_explore_Goal();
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
                //     system("rosnode kill /rosbridge_websocket");
                // }
            }
            break;
        case 4:
            if (ros::Time::now() - g_start_time > duration_finish_fangzhen)
            {
                system("rosnode kill /detect_results_to_ucar");
                system("rosnode kill /ucar_to_detect");
                Send_explore_Goal();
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
        case 5:
            Send_explore_Goal();
            if (goal_reach[explore_goal_id])
            {
                Laser_stop();
                if (stop_flag && timer(0.5))
                {
                    Broadcast_pass();
                    g_start_time = ros::Time::now();
                    g_logic_id = g_logic_id + 1;
                }
            }
            break;
        case 6:
            if (ros::Time::now() - g_start_time > duration)
            {
                if (pass_way == 1)
                {
                    explore_goal_id = 7;
                }
                else
                {
                    explore_goal_id = 8;
                }
                g_logic_id = g_logic_id + 1;
            }
            break;
        case 7:
            Send_explore_Goal();
            if (goal_reach[explore_goal_id])
            {   
                // system("rosnode kill /cartographer_ros");
                // system("rosnode kill /move_base"); 
                system("rosnode kill /yolov5_service_node");
                system("rosnode kill /tf_tracker");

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
                // system("rosnode kill /yolov5_service_node");

                //             if (patrolline_finish_flag)
                //             {
                //                 Broadcast_all_object();
                //                 start_patrolline.data = false;
                //                 patrolline_pub.publish(start_patrolline);
                //                 g_start_time = ros::Time::now();
                //                 g_logic_id = g_logic_id + 1;
                //             }
                //             break;
                //         case 8:
                //             break;
                //         }
                //     }
                // }

                if (avoid_flag)
                {   
                 
                    ROS_INFO("avoid begin");
                    start_patrolline.data = false;
                    patrolline_pub.publish(start_patrolline);
                    scan_angle_.data = 0.0; 
                    scan_angle_pub_.publish(scan_angle_);
                    start_scan_flag_.data = true;
                    scan_start_pub_.publish(start_scan_flag_);
                    if(send_goal){
                    move_base_msgs::MoveBaseGoal mbf_goal;
                    mbf_goal.target_pose.header.stamp = ros::Time::now();
                    mbf_goal.target_pose.header.frame_id = "object_static";
                    mbf_goal.target_pose.pose.position.x = 0.5;
                    mbf_goal.target_pose.pose.position.y = 0;
                    ROS_INFO("x=%.2ff", mbf_goal.target_pose.pose.position.x);
                    ROS_INFO("y=%.2ff", mbf_goal.target_pose.pose.position.y);
                    tf2::Quaternion q;
                    geometry_msgs::Quaternion orientation;
                    q.setRPY(0, 0, 0);
                    orientation = tf2::toMsg(q);
                    mbf_goal.target_pose.pose.orientation = orientation;
                    mbf_client_->sendGoal(mbf_goal);
                    send_once = false;
                    g_logic_id++;
                    }
                }
            }

            break;
        case 8:
            if (mbf_client_->getState() == actionlib::SimpleClientGoalState::SUCCEEDED)
            {
                start_patrolline.data = true;
                patrolline_pub.publish(start_patrolline);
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
        case 9:
            break;
        }
    }
}