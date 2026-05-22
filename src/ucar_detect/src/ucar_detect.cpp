//
// Created by hanzimo on 23-4-21.
//
#include <iostream>
#include <stdio.h>
#include <stdlib.h>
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
#include <cv_bridge/cv_bridge.h>



#include <std_msgs/UInt32.h>

#include "image_utils.h"
#include "file_utils.h"
#include "image_drawing.h"

#include <ucar_detect.h>

#include <opencv2/core/core.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/imgproc/imgproc.hpp>
#include <opencv2/opencv.hpp>

#include "yolov5.h"
#include <opencv2/imgproc.hpp>

using namespace std;
using namespace cv;
using namespace Eigen;


//标准
namespace ucar_detect{

    Detect::Detect(ros::NodeHandle &nh) {
        image_sub_ = nh.subscribe("/ucar_camera/image_raw", 1000, &Detect::imageRgbCallback,this);
        detect_start_sub_ = nh.subscribe("/detect_start",100,&Detect::detectStartCallback,this);
        target_pub_=nh.advertise<std_msgs::UInt32>("/vision/target",100);
        target_msg_pub_ = nh.advertise<ucar_msgs::Detectresult>("/target_msg",100);
        detect_service_ = nh.advertiseService("/run_detect_once", &Detect::detectCallback, this);

        detectInit();
    }
    void Detect::detectInit(){

        memset(&rknn_app_ctx, 0, sizeof(rknn_app_context_t));
        init_post_process();
        ret = init_yolov5_model(model_path, &rknn_app_ctx);
        if (ret != 0)
        {
            printf("init_yolov5_model fail! ret=%d model_path=%s\n", ret, model_path);
        }

    }

    void Detect::imageRgbCallback(const sensor_msgs::ImageConstPtr& msg){
        try{
            cv_bridge::CvImagePtr cv_ptr_compressed = cv_bridge::toCvCopy(msg,sensor_msgs::image_encodings::BGR8);
            imageRgbRaw = cv_ptr_compressed->image;
        }
        catch (cv_bridge::Exception& e){
            ROS_ERROR("Could not convert from '%s' to 'bgr8'.", msg->encoding.c_str());
        }

    }
    void Detect::detectStartCallback(const std_msgs::Bool start_f){
        detect_start_flag = start_f.data;
    }


    vector<Point> Detect::reorderPoints(vector<Point> myPoints) {
        if (myPoints.size() != 4) return myPoints;
        vector<Point> reorderPoints;
        vector<int> sumPoint, diffPoint;

        for (int i = 0; i < 4; i++) {
            sumPoint.push_back(myPoints[i].x + myPoints[i].y);
            diffPoint.push_back(myPoints[i].x - myPoints[i].y);
        }

        reorderPoints.push_back(myPoints[min_element(sumPoint.begin(), sumPoint.end()) - sumPoint.begin()]);  // 左上角
        reorderPoints.push_back(myPoints[max_element(diffPoint.begin(), diffPoint.end()) - diffPoint.begin()]);  // 右上角
        reorderPoints.push_back(myPoints[min_element(diffPoint.begin(), diffPoint.end()) - diffPoint.begin()]);  // 左下角
        reorderPoints.push_back(myPoints[max_element(sumPoint.begin(), sumPoint.end()) - sumPoint.begin()]);  // 右下角

        return reorderPoints;
    }

    vector<vector<Point>> Detect::ContourProcess(Mat& mask, Mat& img) {
        vector<vector<Point>> contours;
        vector<Vec4i> hierarchy;
        findContours(mask, contours, hierarchy, RETR_EXTERNAL, CHAIN_APPROX_SIMPLE);
        vector<vector<Point>> resultPoint;

        for (int i = 0; i < contours.size(); i++) {
            int area = contourArea(contours[i]);
            if (area > 1000) {  // 除噪
                double epsilon = 0.02 * arcLength(contours[i], true);
                vector<Point> approxcon;
                approxPolyDP(contours[i], approxcon, epsilon, true);

                if (approxcon.size() == 4 && isContourConvex(approxcon)) {
                    approxcon = reorderPoints(approxcon);
                    resultPoint.push_back(approxcon);
                }
            }
        }

        for (int i = 0; i < resultPoint.size(); i++) {
            if (resultPoint[i].size() != 4) continue;  // 确保有4个点
            for (int j = 0; j < 4; j++) {
                putText(img, to_string(j), resultPoint[i][j], FONT_HERSHEY_SIMPLEX, 1, Scalar(255, 0, 255), 2);
            }
        }
        drawContours(img, resultPoint, -1, Scalar(255, 9, 255), 2);
        return resultPoint;
    }


    void Detect::runDetect() {
        if (!imageRgbRaw.empty()&&detect_start_flag) {
            Mat frame = imageRgbRaw;
            // int original_width = frame.cols;
            // int original_height = frame.rows;
            // float scale_x = static_cast<float>(original_width) / 640.0f;
            // float scale_y = static_cast<float>(original_height) / 640.0f;

            // cv::Mat resized_frame;
            // cv::resize(frame, resized_frame, cv::Size(640, 640));

            // Mat img_hsv, img_mask;
            // Scalar lower = {0, 0, 131};
            // Scalar upper = {179, 80, 255};

            // cvtColor(frame, img_hsv, COLOR_BGR2HSV);
            // inRange(img_hsv, lower, upper, img_mask);

            // ContourProcess(img_mask, frame);

            image_buffer_t src_image;
            memset(&src_image, 0, sizeof(image_buffer_t));
            int width = frame.cols;
            int height = frame.rows;
            int channels = frame.channels();

            // 设置图片属性
            src_image.width = width;
            src_image.height = height;
            src_image.width_stride = width;
            src_image.height_stride = height;
            src_image.format = (channels == 1) ? IMAGE_FORMAT_GRAY8 : IMAGE_FORMAT_RGB888;
            src_image.virt_addr = frame.data;
            src_image.size = width * height * channels;
            src_image.fd = -1;


            // 进行 YOLO 推理
            object_detect_result_list od_results;
            ret = inference_yolov5_model(&rknn_app_ctx, &src_image, &od_results);
            if (ret != 0) {
                printf("init_yolov5_model fail! ret=%d\n", ret);
            }

            // 处理推理结果
            for (int i = 0; i < od_results.count; i++) {
                object_detect_result *det_result = &(od_results.results[i]);

                // // 提取YOLO的矩形框坐标
                float x1 = det_result->box.left;
                float y1 = det_result->box.top;
                float x2 = det_result->box.right;
                float y2 = det_result->box.bottom;

                // float x1 = det_result->box.left * scale_x;
                // float y1 = det_result->box.top * scale_y;
                // float x2 = det_result->box.right * scale_x;
                // float y2 = det_result->box.bottom * scale_y;


                // ------------------ 新增：边界框合法性检查 ------------------
                // 获取当前图像尺寸
                // int img_width = frame.cols;
                // int img_height = frame.rows;

                // // 检查坐标是否超出图像范围
                // if (x1 < 0 || y1 < 0 || x2 > img_width || y2 > img_height) {
                //     ROS_WARN("Invalid box coordinates: x1=%.2f, y1=%.2f, x2=%.2f, y2=%.2f", x1, y1, x2, y2);
                //     continue; // 跳过无效框
                // }

                // // 检查框的尺寸是否合理（避免零宽度/高度）
                // if (x2 <= x1 || y2 <= y1) {
                //     ROS_WARN("Invalid box size: width=%.2f, height=%.2f", x2 - x1, y2 - y1);
                //     continue;
                // }

                // // ======== 新增：小目标过滤 ========
                // // 1. 面积过滤 (排除小面积误检)
                // float area = width * height;
                // const float MIN_AREA_THRESHOLD = 100.0f;  // 最小像素面积，根据实际调整
                
                // 2. 边缘区域过滤 (排除边缘10%区域的误检)
                // const float EDGE_MARGIN = 0.1f;  // 边缘10%范围
                // bool is_near_edge = (x1 < img_width * EDGE_MARGIN) || 
                //                     (x2 > img_width * (1 - EDGE_MARGIN)) ||
                //                     (y1 < img_height * EDGE_MARGIN) || 
                //                     (y2 > img_height * (1 - EDGE_MARGIN));
                
                // // 3. 置信度二次过滤 (提高边缘区域阈值)
                // const float BASE_CONF_THRESH = 0.3f;       // 基础阈值
                // const float EDGE_CONF_THRESH = 0.6f;        // 边缘区域更高阈值
                // float actual_threshold = is_near_edge ? EDGE_CONF_THRESH : BASE_CONF_THRESH;
                
                // // 综合过滤条件
                // if (area < MIN_AREA_THRESHOLD || 
                // (is_near_edge && det_result->prop < actual_threshold)) {
                //     ROS_WARN("过滤小目标/边缘目标: 类别=%s, 面积=%.1f, 置信度=%.2f, 边缘=%d",
                //             coco_cls_to_name(det_result->cls_id).c_str(),
                //             area, det_result->prop, is_near_edge);
                //     continue;
                // }
                //======== 过滤结束 ========
                
                // 绘制YOLO的矩形框
                
                draw_rectangle(&src_image, x1, y1, x2 - x1, y2 - y1, COLOR_BLUE, 3);

                // 绘制矩形框的标签
                char text[256];
                sprintf(text, "%s %.1f%%", coco_cls_to_name(det_result->cls_id).c_str(), det_result->prop * 100);
                draw_text(&src_image, text, x1, y1 - 20, COLOR_RED, 10);

                // 发布目标信息
                ucar_msgs::Detectresult target_msg;
                target_msg.c_x = (x1 + x2) / 2;
                target_msg.c_y = (y1 + y2) / 2;
                target_msg.class_id = det_result->cls_id;
                target_msg_pub_.publish(target_msg);

                // tf2_ros::TransformBroadcaster br;

                // vector<Point3f> world_points = {
                //     {0.0, 0.0, 0.0},           // 左上角
                //     {0.0, 0.5, 0.0},           // 右上角
                //     {0.3, 0.5, 0.0},           // 右下角
                //     {0.3, 0.0, 0.0}            // 左下角
                // };

                //     vector<Point2f> image_points = {
                //     {x1, y1},  // 左上角
                //     {x2, y1},  // 右上角
                //     {x2, y2},  // 右下角
                //     {x1, y2}   // 左下角
                // };

                // Mat camera_matrix = (Mat_<double>(3, 3) <<1010.5478, 0, 927.03933, 0, 1019.61753, 516.96764, 0, 0, 1);

                // Mat dist_coeffs = (Mat_<double>(1, 5) <<-0.246906, 0.037197, -0.001756, 0.003222,0);
                
                // Mat rvec, tvec;
                // bool success = solvePnP(world_points, image_points, camera_matrix, dist_coeffs, rvec, tvec);

                // if (!success) {
                // ROS_ERROR("PnP解算失败！");
                // return;
                // }

                // ROS_INFO("PnP解算成功！");
                // cout << "旋转向量 (rvec): " << rvec.t() << endl;
                // cout << "平移向量 (tvec): " << tvec.t() << endl;


                // Mat rot_mat;
                // Rodrigues(rvec, rot_mat);

                // tf2::Matrix3x3 tf_rot(
                //     rot_mat.at<double>(0, 0), rot_mat.at<double>(0, 1), rot_mat.at<double>(0, 2),
                //     rot_mat.at<double>(1, 0), rot_mat.at<double>(1, 1), rot_mat.at<double>(1, 2),
                //     rot_mat.at<double>(2, 0), rot_mat.at<double>(2, 1), rot_mat.at<double>(2, 2)
                // );

                // tf2::Quaternion tf_quat;
                // tf_rot.getRotation(tf_quat);

                // geometry_msgs::TransformStamped transform;
                // transform.header.stamp = ros::Time::now();
                // transform.header.frame_id = "camera_frame";    // 相机坐标系
                // transform.child_frame_id = "world_frame";      // 世界坐标系

                // // 平移部分
                // transform.transform.translation.x = tvec.at<double>(0);
                // transform.transform.translation.y = tvec.at<double>(1);
                // transform.transform.translation.z = tvec.at<double>(2);

                // // 旋转部分
                // transform.transform.rotation.x = tf_quat.x();
                // transform.transform.rotation.y = tf_quat.y();
                // transform.transform.rotation.z = tf_quat.z();
                // transform.transform.rotation.w = tf_quat.w();

                // br.sendTransform(transform);
                // ROS_INFO_STREAM("发布TF：世界坐标系 -> 相机坐标系");
            }

            
        
            // 将处理后的图像传递给输出
            memcpy(frame.data, src_image.virt_addr, src_image.size);
            imshow("Processed Image", frame);
            // imshow("Mask", img_mask);
            waitKey(1);

        }
    }

    bool Detect::detectCallback(ucar_msgs::RunOnce::Request &req, ucar_msgs::RunOnce::Response &res) {
        if (imageRgbRaw.empty()) {
            ROS_WARN("Image is empty, skipping detection");
            res.success = false;
            return true;
        }

        Mat frame = imageRgbRaw.clone();
        image_buffer_t src_image;
        memset(&src_image, 0, sizeof(image_buffer_t));
        int width = frame.cols;
        int height = frame.rows;
        int channels = frame.channels();

        src_image.width = width;
        src_image.height = height;
        src_image.width_stride = width;
        src_image.height_stride = height;
        src_image.format = (channels == 1) ? IMAGE_FORMAT_GRAY8 : IMAGE_FORMAT_RGB888;
        src_image.virt_addr = frame.data;
        src_image.size = width * height * channels;
        src_image.fd = -1;

        object_detect_result_list od_results;
        ret = inference_yolov5_model(&rknn_app_ctx, &src_image, &od_results);
        if (ret != 0 || od_results.count == 0) {
            ROS_WARN("Detection failed or no object detected.");
            res.success=false;
            return true;
        }

        for (int i = 0; i < od_results.count; i++) {
            object_detect_result *det_result = &(od_results.results[i]);

            // 提取YOLO的矩形框坐标
            float x1 = det_result->box.left;
            float y1 = det_result->box.top;
            float x2 = det_result->box.right;
            float y2 = det_result->box.bottom;

            // 绘制YOLO的矩形框
            draw_rectangle(&src_image, x1, y1, x2 - x1, y2 - y1, COLOR_BLUE, 3);

            // 绘制矩形框的标签
            char text[256];
            cls_name = coco_cls_to_name(det_result->cls_id);
            sprintf(text, "%s %.1f%%", coco_cls_to_name(det_result->cls_id).c_str(), det_result->prop * 100);
            draw_text(&src_image, text, x1, y1 - 20, COLOR_RED, 10);

            // 发布目标信息
            ucar_msgs::Detectresult target_msg;
            target_msg.c_x = (x1 + x2) / 2;
            target_msg.c_y = (y1 + y2) / 2;
            target_msg.class_id = det_result->cls_id;
            target_msg_pub_.publish(target_msg);


            float x_center = (det_result->box.left + det_result->box.right) / 2.0;
            float dx = x_center - (frame.cols / 2.0);
            // ROS_INFO("x_center=%f",x_center);
            // ROS_INFO("dx=%f",dx);
            float angle = dx / frame.cols * camera_horizontal_fov;

            ucar_msgs::TargetInfo target;
            target.class_name = coco_cls_to_name(det_result->cls_id);
            target.class_id = det_result->cls_id;
            target.angle = angle;

            res.targets.push_back(target);
            
        }
        // 在循环外 imshow（只显示一次即可）
        memcpy(frame.data, src_image.virt_addr, src_image.size);
        // imshow("Processed Image", frame);
        // waitKey(0);
        res.success=true;
        return true;
    }



}

//图片大小为1080X1920******************************8


