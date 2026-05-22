//
// Created by hanzimo on 23-4-21.
//
#include <iostream>
#include <stdio.h>
#include <opencv2/highgui.hpp>
#include <opencv2/imgproc/imgproc.hpp>
#include <string>
#include <vector>
#include <algorithm>
#include <opencv2/opencv.hpp>
#include <ros/ros.h>
#include <eigen3/Eigen/Core>
#include <eigen3/Eigen/Geometry>
#include <std_msgs/String.h>
#include <geometry_msgs/PoseStamped.h>
#include <tf/transform_datatypes.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/CameraInfo.h>
#include <cv_bridge/cv_bridge.h>
#include "geometry_msgs/TransformStamped.h"
#include "tf2_ros/transform_broadcaster.h"
#include <std_msgs/UInt8.h>
#include <std_msgs/UInt32.h>
#include <std_msgs/Bool.h>
#include <geometry_msgs/Twist.h>

#include<tf2/LinearMath/Quaternion.h>
#include<tf2/LinearMath/Transform.h>
#include "image_utils.h"
#include "file_utils.h"
#include "image_drawing.h"
#include "yolov5.h"
#include "ucar_msgs/Detectresult.h"
#include <ucar_msgs/RunOnce.h>


using namespace std;
using namespace cv;

//标准
namespace ucar_detect{


    class Detect{

    public:
        explicit Detect(ros::NodeHandle& nh);
        void runDetect();


    private:

        void imageRgbCallback(const sensor_msgs::ImageConstPtr& msg);
        void detectStartCallback(const std_msgs::Bool start_f);
        vector<Point> reorderPoints(vector<Point> myPoints);
        vector<vector<Point>> ContourProcess(Mat& mask, Mat& img);
        bool detectCallback(ucar_msgs::RunOnce::Request &req, ucar_msgs::RunOnce::Response &res);
        void detectInit();

        //*******目标发布
        ros::Publisher target_pub_;         //夹取目标的发布者
        ros::Publisher target_msg_pub_;      //发布目标中心像素坐标 以及id
        ros::Subscriber image_sub_;
        ros::Subscriber detect_start_sub_;

        ros::ServiceServer detect_service_;

        const char *model_path ="/home/iflytek/ucar_ws/src/ucar_detect/model/yolov5s_relu.rknn";
        Mat imageRgbRaw;
        rknn_app_context_t rknn_app_ctx;
        int ret;
        bool detect_start_flag;
        std::string cls_name;
        const float camera_horizontal_fov = 124.8f;

    };
}
