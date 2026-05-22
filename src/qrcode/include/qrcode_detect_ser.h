#ifndef QRCODE_DETECT_SER_H
#define QRCODE_DETECT_SER_H

#include <ros/ros.h>
#include <image_transport/image_transport.h>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>
#include <sensor_msgs/image_encodings.h>
#include <sensor_msgs/Image.h>
#include <std_msgs/String.h>
#include <zbar.h>

#include <ucar_msgs/QRCode.h> 

namespace qrcode {

class QRCodeDetector {
public:
    explicit QRCodeDetector(ros::NodeHandle& nh);

private:
    ros::NodeHandle nh_;
    image_transport::ImageTransport it_;
    image_transport::Subscriber image_sub_;
    ros::ServiceServer service_;

    sensor_msgs::ImageConstPtr latest_image_;  // 缓存最新图像帧

    // 图像话题回调
    void imageCallback(const sensor_msgs::ImageConstPtr& msg);

    // 服务处理函数
    bool handleQRCode(ucar_msgs::QRCode::Request& req,
                            ucar_msgs::QRCode::Response& res);
};

}

#endif  
