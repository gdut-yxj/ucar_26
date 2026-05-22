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
#include <tf/tf.h>

#include "geometry_msgs/TransformStamped.h"
#include "tf2_ros/transform_broadcaster.h"
#include <std_msgs/UInt8.h>
#include <std_msgs/UInt32.h>
#include <std_msgs/Int32.h>
#include <std_msgs/Bool.h>
#include <std_msgs/Float64.h>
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
#include <pcl/segmentation/extract_clusters.h>
//点云测试
#include <laser_geometry/laser_geometry.h>
//发布静态tf
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

using namespace std;


//标准
namespace ucar_scan{

    class Scan{

    public:
        explicit Scan(ros::NodeHandle& nh);
        void runScanProcess();
        void publishPointCloud2();
        void publishPointCloud(const sensor_msgs::LaserScan &scan_ptr);
    private:

        void scanCallback(const sensor_msgs::LaserScan::ConstPtr& scan_ptr);
        void scanModeCallback(const std_msgs::Int32 &mode);
        void scanStartCallback(const std_msgs::Bool &start);
        void scanAngleCallback(const std_msgs::Float64::ConstPtr& angle_ptr);
        void tracktfCallback(const std_msgs::Bool &track_tf);

        void removeClosedPointCloud(const sensor_msgs::LaserScan &scan_in,sensor_msgs::LaserScan &scan_out, float thres);
        void TransformCoord(const sensor_msgs::LaserScan &laserCloudIn, sensor_msgs::PointCloud &obstacleCoord);
        void bandFilter(const sensor_msgs::LaserScan &scan_in,sensor_msgs::LaserScan &scan_out,float angle_begin,float angle_end);
        void coordinateClassification(pcl::PointCloud<pcl::PointXYZ>::Ptr &coordinate_in,std::vector<pcl::PointCloud<pcl::PointXYZ>::Ptr> &cloud_out);
        void coordinateClassTarget(pcl::PointCloud<pcl::PointXYZ>::Ptr &coordinate_in,pcl::PointCloud<pcl::PointXYZ>::Ptr &coordinate_out);
        void pclFilter(sensor_msgs::PointCloud &coordinate_in,pcl::PointCloud<pcl::PointXYZ>::Ptr &coordinate_out);
        void removeInvalidPoints(pcl::PointCloud<pcl::PointXYZ>::Ptr cloud);
        void computeRotation(pcl::PointCloud<pcl::PointXYZ>::Ptr &coordinate_input,geometry_msgs::Quaternion &output_q,pcl::PointXYZ &output_pan);
        void coordinateClassClose(pcl::PointCloud<pcl::PointXYZ>::Ptr &coordinate_in,pcl::PointCloud<pcl::PointXYZ>::Ptr &coordinate_out);
        void scan_range(double angle);
        void Reset_scan_msg(sensor_msgs::LaserScan &scan_points);
        ros::Subscriber scan_sub_;
        ros::Subscriber scan_mode_sub_;
        ros::Subscriber scan_start_sub_;
        ros::Subscriber scan_angle_sub_; 
        ros::Subscriber track_tf_sub;

        ros::Publisher scan_process_pub;
        ros::Publisher point_cloud_pub;
        ros::Publisher point_cloud2_pub;
        ros::Publisher rslidar_points_pub;
        ros::Publisher scan_range_pub;
        ros::Publisher cloud_pub_;
        ros::Publisher object_pose_pub;
        ros::Publisher nv_msg_pub;
        ros::Publisher tf_pub;
        ros::Publisher send_goal_pub;
       // geometry_msgs::TransformStamped ts;
    
        tf2_ros::Buffer tfBuffer;
        tf2_ros::TransformListener tfListener;
        tf2_ros::StaticTransformBroadcaster static_broadcaster;
        tf2_ros::TransformBroadcaster broadcaster;
        laser_geometry::LaserProjection projector_;
        geometry_msgs::TransformStamped ts;
        std::shared_ptr<tf2_ros::Buffer> tfBuffer_;
        std::shared_ptr<tf2_ros::TransformListener> tfListener_;
        std_msgs::Bool nv_goal_flag;
        std_msgs::Bool send_goal;
           

        sensor_msgs::LaserScan scan_msg;//订阅到的雷达数据
        sensor_msgs::LaserScan scan_process_points;
        int scan_mode_ = 0;
        bool scan_start_;
        bool first_time_{true};
        bool angle_flag{true};
        bool pub_tf{true};
        bool explore_goal{false};
        bool run_once{true};
        bool distent_flag_ = false;//目标远距标
        float FILTER_DISTENCE = 0.05;//雷达数据跳变范围
        float CLASS_DISTENCE = 0.05; //雷达分类最小间隔
        int index_range=5;//获取帧数范围
        int target_index;
        int min_index;
        int max_index;
        double scan_angle;


    };
}
