//
// Created by hanzimo on 23-4-21.
//
#include <iostream>
#include <stdio.h>
#include <string>
#include <vector>
#include <algorithm>

#include <ros/ros.h>
#include <eigen3/Eigen/Core>
#include <eigen3/Eigen/Geometry>
#include <std_msgs/String.h>
#include <geometry_msgs/PoseStamped.h>
#include <tf/transform_datatypes.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/CameraInfo.h>

#include "geometry_msgs/TransformStamped.h"
#include "tf2_ros/transform_broadcaster.h"
#include <std_msgs/UInt8.h>
#include <std_msgs/UInt32.h>
#include <std_msgs/Int32.h>
#include <std_msgs/Bool.h>
#include <geometry_msgs/Twist.h>
#include <sensor_msgs/PointCloud.h>

#include <sensor_msgs/LaserScan.h>
#include <geometry_msgs/Point32.h>
#include <sensor_msgs/PointCloud2.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/filters/radius_outlier_removal.h>
#include <sensor_msgs/point_cloud_conversion.h>
#include <pcl/filters/passthrough.h>
#include <pcl/common/centroid.h>
#include <pcl/features/normal_3d.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <actionlib/client/simple_action_client.h>
#include <move_base_msgs/MoveBaseAction.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

#include "ucar_msgs/Detectresult.h"
#include <tf/transform_listener.h>

using namespace std;


//标准
namespace ucar_solution{
    struct PID{
        float Kp;
        float Ki;
        float Kd;
        int err;
        int last_err;
        int err_acc;
        float output;
        float input;
        int target;
        float limit_z;

    };

    class Solution{

    public:
        explicit Solution(ros::NodeHandle &nh);
        void runSolution();


    private:
        void solutionCallback(const ucar_msgs::Detectresult & detect_result);
        void startCallback(const std_msgs::Bool &start_flag);

        void scanCallback(const sensor_msgs::LaserScan::ConstPtr& scan_ptr);

        bool findTarget(ucar_msgs::Detectresult & result);
        void pidInit(float kp,float ki,float kd,int target,float limit_z);
        void pidCalculate(int &loc_x);
        void goalSetSend();
        void speedPlay();
        bool endApproaching();

        void rpyCallback(const geometry_msgs::Vector3& rpy_data);
        void targetGoalSend();




        ros::Subscriber target_sub;
        ros::Subscriber  start_sub;
        ros::Subscriber  scan_sub_;

        ros::Subscriber  rpy_sub_;

        ros::Publisher     cmd_pub;
        ros::Publisher     scan_mode_pub_;
        ros::Publisher     scan_start_pub_;//雷达开关发布
        ros::Publisher     detect_start_pub_;//检测开关发布
        ros::Publisher     follow_start_pub_;//寻线开关发布

        ros::Time     g_start_time;
        ros::Time     pid_limit_time_;


        tf::StampedTransform transform;
        tf::TransformListener listener;
        geometry_msgs::Vector3 rpy_data_;

        ucar_msgs::Detectresult g_detect_result;
        geometry_msgs::PointStamped save_target_map_;
        geometry_msgs::PointStamped convert_target_camera_;

        std::vector<geometry_msgs::PoseStamped> g_patrol_list_;
        std::unique_ptr<actionlib::SimpleActionClient<move_base_msgs::MoveBaseAction>> mbf_client_;
        sensor_msgs::LaserScan scan_msg_;
        std_msgs::Bool start_scan_flag_ ;//雷达开关标志
        std_msgs::Bool start_detect_flag_;//目标检测开关标志
        std_msgs::Bool start_follow_flag_;//寻线开启

        PID ucar_pid;

        bool track_close_flag = false;
        bool g_start_flag = false;
        bool g_finding_flag = false;
        bool g_goal_flag[9] = {true,true,true,true,true,true,true,true,true};
        bool g_speech_flag[8] = {true,true,true,true,true,true,true,true};//0 恐怖分子数量播报 1其他救援物品 2急救包
        bool turning_flag{true};
        bool first_flag{true};
        bool first_turning_flag{true};
        bool timing_out_flag_{true};
//        ros::Time turning_time[3];
//        bool turning_time_flag[3]={true,true, true};
//        ros::Duration turn_duration[3] = {ros::Duration(9.0), ros::Duration(5.0), ros::Duration(5.0)};
//
        ros::Duration explore_time_limit_ = {ros::Duration(5)};
        bool send_goal_flag[3]{true, true,true};

        void explore_Goal_Set_Send();

        bool goal_reach[3]={false,false, false};
        int explore_goal_id = 0;

        std::vector<geometry_msgs::PoseStamped> explore_goal_list_;
        int explore_goal_id_;

        int g_logic_id  = 0;    //switch状态机切换
        int g_goal_id   = 0;     // 导航点位id
        int g_speech_id = 0;     //播放id
        int g_rescue_items = 7;//指定所要拿到的救援物品
        int scan_mode_;
        int result_fre_ = 0;
        int result_cx_ = 0;

        double fx_ = 929.7204791370024;
        double cx_ = 960;

        float MAX_LIMIT={0.0};
        double explor_time_out_angle_[3];


        bool target_goal_pub_flag_{true};
        ros::Time target_nav_time_;
        bool target_nav_time_out_{true};
        bool target_goal_reach_flag_{false};
        bool track_close2_flag{false};
        ros::Time pid_limit_time_2;
        bool second_point_pub_flag{false};
        ros::Time pid2_time_;
        ros::Duration pid2_time_limit_={ros::Duration(5)};
        ros::Time explore_run_time_;
        ros::Time first_explor_run_time_;

        ros::Time ori_run_time_;
        bool ori_goal_flag_;






    };


    class Solution_test{

        public:
            explicit Solution_test(ros::NodeHandle& nh);
            void runSolution();


        private:
            void solutionCallback(const ucar_msgs::Detectresult & detect_result);
            void startCallback(const std_msgs::Bool &start_flag);

            void scanCallback(const sensor_msgs::LaserScan::ConstPtr& scan_ptr);

            bool findTarget(ucar_msgs::Detectresult & result);
            void pidInit(float kp,float ki,float kd,int target,float limit_z);
            void pidCalculate(int &loc_x);
            void goalSetSend();
            void speedPlay();
            bool endApproaching();

            void rpyCallback(const geometry_msgs::Vector3& rpy_data);
            void targetGoalSend();




            ros::Subscriber target_sub;
            ros::Subscriber  start_sub;
            ros::Subscriber  scan_sub_;

            ros::Subscriber  rpy_sub_;

            ros::Publisher     cmd_pub;
            ros::Publisher     scan_mode_pub_;
            ros::Publisher     scan_start_pub_;//雷达开关发布
            ros::Publisher     detect_start_pub_;//检测开关发布
            ros::Publisher     follow_start_pub_;//寻线开关发布

            ros::Time     g_start_time;
            ros::Time     pid_limit_time_;


            tf::StampedTransform transform;
            tf::TransformListener listener;
            geometry_msgs::Twist cmd_vel_;
            geometry_msgs::Vector3 rpy_data_;

            ucar_msgs::Detectresult g_detect_result;
            geometry_msgs::PointStamped save_target_map_;
            geometry_msgs::PointStamped convert_target_camera_;

            std::vector<geometry_msgs::PoseStamped> g_patrol_list_;
            std::unique_ptr<actionlib::SimpleActionClient<move_base_msgs::MoveBaseAction>> mbf_client_;
            sensor_msgs::LaserScan scan_msg_;
            std_msgs::Bool start_scan_flag_ ;//雷达开关标志
            std_msgs::Bool start_detect_flag_;//目标检测开关标志
            std_msgs::Bool start_follow_flag_;//寻线开启

            PID ucar_pid;

            bool track_close_flag = false;
            bool g_start_flag = false;
            bool g_finding_flag = false;
            bool g_goal_flag[9] = {true,true,true,true,true,true,true,true,true};
            bool g_speech_flag[8] = {true,true,true,true,true,true,true,true};//0 恐怖分子数量播报 1其他救援物品 2急救包
            bool turning_flag{true};
            bool first_flag{true};
            bool first_turning_flag{true};
            bool timing_out_flag_{true};
    //        ros::Time turning_time[3];
    //        bool turning_time_flag[3]={true,true, true};
    //        ros::Duration turn_duration[3] = {ros::Duration(9.0), ros::Duration(5.0), ros::Duration(5.0)};
    //
            ros::Duration explore_time_limit_ = {ros::Duration(5)};
            bool send_goal_flag[3]{true, true,true};

            void explore_Goal_Set_Send();

            bool goal_reach[3]={false,false, false};
            int explore_goal_id = 0;

            std::vector<geometry_msgs::PoseStamped> explore_goal_list_;
            int explore_goal_id_;

            int g_logic_id  = 0;    //switch状态机切换
            int g_goal_id   = 0;     // 导航点位id
            int g_speech_id = 0;     //播放id
            int g_rescue_items = 7;//指定所要拿到的救援物品
            int scan_mode_;
            int result_fre_ = 0;
            int result_cx_ = 0;

            double fx_ = 929.7204791370024;
            double cx_ = 960;

            float MAX_LIMIT={0.0};
            double explor_time_out_angle_[3];


            bool target_goal_pub_flag_{true};
            ros::Time target_nav_time_;
            bool target_nav_time_out_{true};
            bool target_goal_reach_flag_{false};
            bool track_close2_flag{false};
            ros::Time pid_limit_time_2;
            bool second_point_pub_flag{false};
            ros::Time pid2_time_;
            ros::Duration pid2_time_limit_={ros::Duration(5)};
            ros::Time explore_run_time_;
            ros::Time first_explor_run_time_;

            ros::Time ori_run_time_;
            bool ori_goal_flag_;
            




        };
}