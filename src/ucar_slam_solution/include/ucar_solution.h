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
#include <std_srvs/Empty.h> 

#include "geometry_msgs/TransformStamped.h"
#include "tf2_ros/transform_broadcaster.h"
#include <std_msgs/UInt8.h>
#include <std_msgs/UInt32.h>
#include <std_msgs/Int32.h>
#include <std_msgs/Bool.h>
#include <std_msgs/Float64.h>
#include <std_msgs/String.h>
#include <geometry_msgs/Twist.h>
#include <sensor_msgs/PointCloud.h>

#include <sensor_msgs/LaserScan.h>
#include <geometry_msgs/Point32.h>
#include <sensor_msgs/PointCloud2.h>
#include <nav_msgs/Odometry.h>
#include <memory>

#include <actionlib/client/simple_action_client.h>
#include <move_base_msgs/MoveBaseAction.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>


#include <ucar_msgs/yolov5_infer.h>
#include <ucar_msgs/QRCode.h>
#include <tf/transform_listener.h>

using namespace std;


//标准
namespace ucar_slam_solution{
    class Solution{

    public:
        explicit Solution(ros::NodeHandle& nh);
        void runSolution_track();
        void runSolutiontext();
        void runSolutiontext_two();
        void runSolution_nv();
        int solution;

    private:
        void startCallback(const std_msgs::Bool &start_flag);
        void objectPoseCallback(const geometry_msgs::PoseStamped& msg);
        void scanCallback(const sensor_msgs::LaserScan::ConstPtr& scan_ptr);
        void trackfinishCallback(const std_msgs::Bool &track_finish_flag);
        void objectNameCallback(const std_msgs::String::ConstPtr& name);
        void Room_idCallback(const std_msgs::Int32 &id);
        void FinishflagCallback(const std_msgs::Bool &flag);
        void PatrollinefinishCallback(const std_msgs::Bool &pratrolline_finish);
        void odomCallback(const nav_msgs::Odometry::ConstPtr& odom_msg);
        void ScanbeginningCallback(const std_msgs::Bool &scan);
        void tfCallback(const geometry_msgs::TransformStamped &tf);
        void nv_goalCallback(const std_msgs::Bool &msg);
        void SendgoalCallback(const std_msgs::Bool &flag);

        void rpyCallback(const geometry_msgs::Vector3& rpy_data);

        void searchTarget();
        void goDestination();
        double normalizeAngle(double angle);
        double angularError(double target, double current);


        //新的
        int Find_obj(int kind,int object_id[],int num_object);
        float Caculate_angle(float x1,float x2);
        bool timer(double second);
        void Laser_stop();
        void Send_explore_Goal();
        void Send_explore_Goal_();
        bool Judge_obj(int kind,const std::vector<unsigned char>& object_id);
        void Gazebo_obj(std::string name);
        //语音播报
        void Broadcast_kind();
        void Broadcast_object();
        void Broadcast_Room();
        void Broadcast_pass();
        void Broadcast_all_object();

        ros::ServiceClient detect_client_;
        ros::ServiceClient qrcode_client_;
        ros::ServiceClient clear_costmaps_client;

        ros::Subscriber  start_sub;
        ros::Subscriber  scan_sub_;

        ros::Subscriber  image_sub_;
        ros::Subscriber  object_pose_sub;
        ros::Subscriber  rpy_sub_;
        ros::Subscriber  track_sub;
        ros::Subscriber  patrolline_finish_sub;

        ros::Subscriber  odom_sub;
        ros::Subscriber  scan_beginning_sub;
        ros::Subscriber  tf_sub;
        ros::Subscriber  nv_goal_sub;
        ros::Subscriber  send_goal_sub;
        //订阅仿真端话题
        ros::Subscriber  name_sub;
        ros::Subscriber  room_id_sub;
        ros::Subscriber  finish_sub;


        ros::Publisher     cmd_pub;
        ros::Publisher     scan_mode_pub_;
        ros::Publisher     scan_start_pub_;//雷达开关发布
        ros::Publisher     detect_start_pub_;//检测开关发布
        ros::Publisher     follow_start_pub_;//寻线开关发布
        ros::Publisher     scan_angle_pub_;//发布雷达角度
        ros::Publisher     track_tf_pub;
        ros::Publisher     track_start_pub_;//发布track开关
        ros::Publisher     gazebo_start_pub_;//仿真启动开关
        ros::Publisher     patrolline_pub;
        ros::Publisher     pass_pub;
        ros::Publisher     string_pub_;//发布品种给仿真
        ros::Time     g_start_time;
        ros::Time     pid_limit_time_;
        ros::Duration duration_;
        ros::Time start_time_;

        ros::Publisher goal_pub;

        tf::StampedTransform transform;
        tf::TransformListener listener;
        geometry_msgs::Twist cmd_vel_;
        geometry_msgs::Vector3 rpy_data_;
        geometry_msgs::TransformStamped tf_msg;

        geometry_msgs::PointStamped save_target_map_;
        geometry_msgs::PointStamped convert_target_camera_;
        geometry_msgs::PoseStamped target_pose;

        nav_msgs::Odometry  odom_msg_;

        std::vector<geometry_msgs::PoseStamped> g_patrol_list_;
        std::unique_ptr<actionlib::SimpleActionClient<move_base_msgs::MoveBaseAction>> mbf_client_;
        sensor_msgs::LaserScan scan_msg_;
        std_msgs::Bool start_scan_flag_ ;//雷达开关标志
        std_msgs::Bool start_detect_flag_;//目标检测开关标志
        std_msgs::Bool start_follow_flag_;//寻线开启
        std_msgs::Bool start_track_flag_;
        std_msgs::Bool track_tf_flag;
        std_msgs::Bool start_gazebo_flag_;
        std_msgs::Float64 scan_angle_;
        std::string objectname;
        std_msgs::Bool  start_patrolline;
        std_msgs::Bool  pass_flag;


        bool g_start_flag = false;


        bool goal_reach[10]={false,false,false,false,false,false,false,false,false,false};
        bool turning_flag{true};
        bool first_flag{true};
        bool first_turning_flag{true};
        bool timing_out_flag_{true};

        bool track_finish{false};
        bool stop_flag{false};
        bool patrolline_finish_flag{false};

        //新加的
        bool find_target_flag{false};
        double current_yaw;
        double start_yaw;
        double target_yaw;
        double angle_error;
        double yaw_diff=M_PI/2; //旋转停止区间
        bool rotation_flag{true};
        bool time_flag{false};
        bool first_message{true};
        bool first_time_{true};
        bool pub_once{true};
        bool runonce{true};
        bool gazebo_flag{false};
        bool avoid_flag{false};
        bool nv_goal{false};
        bool send_once{true};
        bool explore_goal{false};
        bool send_goal{false};
        int width=1920;
        const float camera_horizontal_fov = 124.8f;
        int object_id;
        int explore_cnt=0;
        int gazebo_obj_id;
        int pass_way;
        float green_light_x1;
        float green_light_x2;
        



        ros::Duration explore_time_limit_ = {ros::Duration(5)};
        bool send_goal_flag[10]{true,true,true,true,true,true,true,true,true,true};

        void explore_Goal_Set_Send();

        int explore_goal_id = 0;

        std::vector<geometry_msgs::PoseStamped> explore_goal_;
        std::vector<geometry_msgs::PoseStamped> explore_goal_two_;
        int explore_goal_id_;
        int g_logic_id  = 0;
           //switch状态机切换
        int g_goal_id   = 0;     // 导航点位id
        int g_speech_id = 0;     //播放id
        int g_rescue_items = 7;//指定所要拿到的救援物品
        int scan_mode_;
        int result_fre_ = 0;
        int result_cx_ = 0;
        int rotation_count=0;
        int explore_count=0;
        int room_num;
        int record_freight;
        int start_index;
        int end_index;
        int kind;
       



        double fx_ = 929.7204791370024;
        double cx_ = 960;

        float MAX_LIMIT=0.0;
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

        const string Vegetable = "Vegetable";
        const string Fruit = "Fruit";
        const string Dessert = "Dessert";





    };
}