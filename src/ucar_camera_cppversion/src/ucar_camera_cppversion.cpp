#include <ros/ros.h>
#include <nodelet/nodelet.h>
#include <image_transport/image_transport.h>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>
#include <sensor_msgs/image_encodings.h>
#include <pluginlib/class_list_macros.h>
#include <boost/thread/thread.hpp>

namespace ucar_camera_cppversion {

class CameraNodelet : public nodelet::Nodelet
{
public:
    CameraNodelet() : img_width_(1920), img_height_(1080), cam_pub_rate_(30) {}
    
    virtual void onInit()
    {
        ros::NodeHandle& nh = getPrivateNodeHandle();
        
        // 读取参数
        nh.param("image_width", img_width_, 1920);
        nh.param("image_height", img_height_, 1080);
        nh.param("cam_pub_rate", cam_pub_rate_, 30);
        
        // 初始化发布器
        image_transport::ImageTransport it(nh);
        cam_pub_ = it.advertise("image_raw", 1);
        
        // 初始化相机
        std::string device_path;
        nh.param<std::string>("device_path", device_path, "/dev/video0");
        
        cap_.open(device_path);
        if(!cap_.isOpened()) {
            NODELET_FATAL("Failed to open camera!");
            return;
        }
        
        cap_.set(cv::CAP_PROP_FRAME_WIDTH, img_width_);
        cap_.set(cv::CAP_PROP_FRAME_HEIGHT, img_height_);
        cap_.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc('M','J','P','G'));
        
        // 初始化去畸变参数
        initUndistortParams();
        
        // 启动发布线程
        publish_thread_ = boost::thread(boost::bind(&CameraNodelet::publishLoop, this));
    }
    
private:
    void initUndistortParams()
    {
        cv::Mat camera_matrix = (cv::Mat_<double>(3,3) << 
            1010.5478, 0, 927.03933,
            0, 1019.61753, 516.96764,
            0, 0, 1);
        
        cv::Mat distortion_coeffs = (cv::Mat_<double>(5,1) <<
            -0.246906, 0.037197, -0.001756, 0.003222, 0);
        
        cv::Size img_size(img_width_, img_height_);
        cv::Mat new_camera_matrix = cv::getOptimalNewCameraMatrix(
            camera_matrix, distortion_coeffs, img_size, 1, img_size);
        
        cv::initUndistortRectifyMap(
            camera_matrix, distortion_coeffs, cv::Mat(),
            new_camera_matrix, img_size, CV_32FC1, 
            mapx_, mapy_);
    }
    
    void publishLoop()
    {
        ros::Rate rate(cam_pub_rate_);
        cv::Mat frame, frame_rgb;
        
        while (ros::ok()) {
            if (!cap_.read(frame)) {
                NODELET_ERROR("Failed to read frame!");
                continue;
            }
            
            // 图像处理
            cv::flip(frame, frame, 1);
            cv::cvtColor(frame, frame_rgb, cv::COLOR_BGR2RGB);
            cv::remap(frame_rgb, frame_rgb, mapx_, mapy_, cv::INTER_LINEAR);
            
            // 转换为ROS消息
            sensor_msgs::ImagePtr msg = cv_bridge::CvImage(
                std_msgs::Header(), "rgb8", frame_rgb).toImageMsg();
            
            msg->header.stamp = ros::Time::now();
            msg->header.frame_id = "opencv";
            
            cam_pub_.publish(msg);
            rate.sleep();
        }
    }
    
    // 成员变量
    int img_width_, img_height_, cam_pub_rate_;
    cv::VideoCapture cap_;
    image_transport::Publisher cam_pub_;
    cv::Mat mapx_, mapy_;
    boost::thread publish_thread_;
};

PLUGINLIB_EXPORT_CLASS(ucar_camera_cppversion::CameraNodelet, nodelet::Nodelet)

} // namespace ucar_camera_cppversion