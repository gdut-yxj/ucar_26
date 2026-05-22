#include "qrcode_detect_ser.h"

namespace qrcode {

QRCodeDetector::QRCodeDetector(ros::NodeHandle& nh)
    : nh_(nh), it_(nh_)
{
    image_sub_ = it_.subscribe("/ucar_camera/image_raw", 1, &QRCodeDetector::imageCallback, this);
    // 注册服务
    service_ = nh_.advertiseService("/qrcode_detect_service", &QRCodeDetector::handleQRCode, this);
    ROS_INFO("QRCodeDetector initialization");
}

void QRCodeDetector::imageCallback(const sensor_msgs::ImageConstPtr& msg) {
    latest_image_ = msg;
}

bool QRCodeDetector::handleQRCode(ucar_msgs::QRCode::Request& req,
                                ucar_msgs::QRCode::Response& res)
{
    if (!latest_image_) {
        ROS_WARN("未接收到图像，无法处理二维码识别");
        res.success = false;
        return false;
    }

    try {
        cv_bridge::CvImagePtr cv_ptr = cv_bridge::toCvCopy(latest_image_, sensor_msgs::image_encodings::BGR8);
        cv::Mat gray;
        cv::cvtColor(cv_ptr->image, gray, cv::COLOR_BGR2GRAY);

        zbar::ImageScanner scanner;
        zbar::Image zbar_image(gray.cols, gray.rows, "Y800", gray.data, gray.cols * gray.rows);

        int n = scanner.scan(zbar_image);
        if (n > 0) {
            for (zbar::Image::SymbolIterator symbol = zbar_image.symbol_begin();
                 symbol != zbar_image.symbol_end(); ++symbol) {
                res.success = true;
                res.qrcode_data = symbol->get_data();
                ROS_INFO("%s", res.qrcode_data.c_str());

                return true;
            }
        } else {
            ROS_INFO("未识别到二维码");
            res.success = false;
            return true;
        }

    } catch (cv_bridge::Exception& e) {
        ROS_ERROR("CV Bridge 错误: %s", e.what());
        res.success = false;
        return true;
    }
}

} 
