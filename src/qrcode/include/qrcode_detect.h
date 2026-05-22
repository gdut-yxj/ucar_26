#include <ros/ros.h>
#include <image_transport/image_transport.h>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>
#include <sensor_msgs/image_encodings.h>
#include <std_msgs/String.h>
#include <zbar.h>

class QRCodeDetector {
public:
    QRCodeDetector() : it_(nh_) {
        image_sub_ = it_.subscribe("/ucar_camera/image_raw", 1, &QRCodeDetector::imageCallback, this);
        qr_pub_ = nh_.advertise<std_msgs::String>("/ucar_detect/qrcode", 1);
    }

    void imageCallback(const sensor_msgs::ImageConstPtr& msg) {
        cv_bridge::CvImagePtr cv_ptr;
        try {
            cv_ptr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8);
        } catch (cv_bridge::Exception& e) {
            ROS_ERROR("CV Bridge Error: %s", e.what());
            return;
        }

        // 转换为 ZBar 兼容的灰度图
        cv::Mat gray;
        cv::cvtColor(cv_ptr->image, gray, cv::COLOR_BGR2GRAY);

        // ZBar 图像配置
        zbar::ImageScanner scanner;
        // scanner.set_config(zbar::ZBAR_QRCODE, zbar::ZBAR_CFG_ENABLE_MIRROR, 1);
        zbar::Image zbar_image(gray.cols, gray.rows, "Y800", gray.data, gray.cols * gray.rows);

        // 扫描二维码
        int n = scanner.scan(zbar_image);
        if (n > 0) {
            for (zbar::Image::SymbolIterator symbol = zbar_image.symbol_begin(); 
                symbol != zbar_image.symbol_end(); ++symbol) {
                std::string decoded_data = symbol->get_data();
                std_msgs::String data_pub;
                data_pub.data = decoded_data;
                // 发布数据...
                qr_pub_.publish(data_pub);
                ROS_INFO("ZBar Decoded: %s", decoded_data.c_str());
            }
        }
    }

private:
    ros::NodeHandle nh_;
    image_transport::ImageTransport it_;
    image_transport::Subscriber image_sub_;
    ros::Publisher qr_pub_;
};