#include <ros/ros.h>
#include <image_transport/image_transport.h>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>
#include <geometry_msgs/Twist.h>
#include <std_msgs/Bool.h>

namespace pid_controller_sp{

class PIDController {
private:
    double Kp, Ki, Kd;
    double integral;
    double prev_error;
    ros::Time prev_time;
    double integral_limit;

public:
    PIDController(double p, double i, double d, double limit) 
        : Kp(p), Ki(i), Kd(d), integral(0), prev_error(0), integral_limit(limit) {
        prev_time = ros::Time::now();
    }

    double compute(double error) {
        ros::Time now = ros::Time::now();
        double dt = (now - prev_time).toSec();
        prev_time = now;

        // Anti-windup clamping
        integral += error * dt;
        integral = std::max(std::min(integral, integral_limit), -integral_limit);

        double derivative = (dt > 0) ? (error - prev_error) / dt : 0;
        prev_error = error;

        return Kp * error + Ki * integral + Kd * derivative;
    }

    void reset() {
        integral = 0;
        prev_error = 0;
        prev_time = ros::Time::now();
    }
};

class LineFollower {
private:
    image_transport::ImageTransport it;
    ros::NodeHandle _nh;
    image_transport::Subscriber image_sub;
    ros::Subscriber traffic_light_detect_sub;
    image_transport::Publisher mask_pub;
    ros::Publisher cmd_vel_pub;
    
    ros::Subscriber stop_sub;

    PIDController pid;
    
    double max_angular_speed,integral_limit;
    int roi_height;
    double Kp, Ki, Kd, normal_speed_linear_x, noline_speed_linear_x, noline_speed_yaw;
    
    cv::Mat frame;
    std::vector<cv::Point> points;

    bool left_entrance;
    bool isstop;


public:
    LineFollower(ros::NodeHandle &nh) 
        : it(nh),left_entrance(false),_nh(nh),isstop(false),
          pid(0.5,0.01,0.001,10) {  // 默认PID参数

        ros::NodeHandle pid_nh(nh,"pid_controller_sp");
            
        // 从参数服务器读取固定参数
        pid_nh.param("kp", Kp, 1.0);
        pid_nh.param("ki", Ki, 0.0001);
        pid_nh.param("kd", Kd, 0.0);
        pid_nh.param("integral_limit", integral_limit, 0.05);
        pid_nh.param("max_angular_speed", max_angular_speed, 0.35);
        pid_nh.param("normal_speed_linear_x", normal_speed_linear_x, 0.2);
        pid_nh.param("noline_speed_linear_x", noline_speed_linear_x, 0.15);
        pid_nh.param("noline_speed_yaw", noline_speed_yaw, 0.3);


        // 更新PID参数
        pid = PIDController(Kp, Ki, Kd, integral_limit);

        // 订阅图像话题
        image_sub = it.subscribe("/ucar_camera_cppversion/image_raw_pid_centerline", 30, &LineFollower::imageCallback, this);
        traffic_light_detect_sub = _nh.subscribe("/ucar_detect/traffic_light",10,&LineFollower::traffic_light_detect_callback,this);
        cmd_vel_pub = nh.advertise<geometry_msgs::Twist>("/cmd_vel", 30);
        stop_sub = nh.subscribe("/ucar_camera_cppversion/stop_ucar",10,&LineFollower::stop_ucar_callback,this);

    }

    void stop_ucar_callback(const std_msgs::BoolConstPtr& msg){
        isstop = msg->data;
    }

    // 回调函数获取图像信息 存放到frame中 并进行预处理
    void imageCallback(const sensor_msgs::ImageConstPtr& msg) {
        try {
            frame = cv_bridge::toCvShare(msg, "bgr8")->image;

            // 设置ROI（关注图像底部区域）
            roi_height = 120;
            cv::Rect roi(0,880,1000,roi_height);
            cv::Mat roi_frame = frame(roi);

            // 转换到HSV颜色空间
            cv::Mat hsv;
            cv::cvtColor(roi_frame, hsv, cv::COLOR_BGR2HSV);

            // 红色的HSV通道值(+-10)
            cv::Scalar lower(0, 240, 240);
            cv::Scalar upper(10, 255, 255);
            
            // 筛选出红色
            cv::Mat mask;
            cv::inRange(hsv, lower, upper, mask);

            // 把筛选出来的红点连起来
            cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, 
                cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(5,5)));
            cv::morphologyEx(mask, mask, cv::MORPH_OPEN, 
                cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(5,5)));

            // 计算中线位置，存放到点集中
            cv::findNonZero(mask, points);

        } catch (cv_bridge::Exception& e) {
            ROS_ERROR("Image processing error: %s", e.what());
        }
    }

    //红绿灯检测回调函数
    void traffic_light_detect_callback(const std_msgs::BoolConstPtr& msg){
        left_entrance = msg->data;
    }

    void pid_pub(){

        int width = frame.cols;
        int height = frame.rows;
        
        if(points.empty() && !isstop) {
            ROS_INFO("points:%ld",points.size());
            ROS_WARN_THROTTLE(1, "No line detected! Move forward slowly. linear.x = 0.5");
            publishSlowVel();// 丢线时会缓慢前进
        }
        else{
            // // 计算横向位置加权平均值（底部权重更高）
            // double weighted_sum = 0;
            // double total_weight = 0;
            // for(auto& p : points) {
            //     double weight = (p.y - roi_height) * 1.0; // y越大（越靠近底部），权重越大
            //     weighted_sum += p.x * weight;
            //     total_weight += weight;
            // }
            
            // double target_x = weighted_sum / total_weight;
            // double error = (width/2) - target_x; // 中心与目标的横向偏差

            // // PID计算
            // double angular_z = pid.compute(error);
            // angular_z = std::min(std::max(angular_z, -max_angular_speed), max_angular_speed);

            //这里是利用起始点和中间点连线与画面中垂线的夹角计算error
            //注意这里的点数组是从上往下排序的
            cv::Point pstart = points[points.size()-1];
            cv::Point pmid = points[points.size()/2];

            double del_x = pmid.x - pstart.x;
            double del_y = abs(pmid.y - pstart.y);

            // ROS_INFO("del_x=%lf,del_y=%lf",del_x,del_y);
            ROS_INFO("pstart.x=%d,pstart.y=%d",pstart.x,pstart.y);
            ROS_INFO("pmid.x=%d,pmid.y=%d",pmid.x,pmid.y);

            double cos_theta = del_y/sqrt((pow(del_x,2) + pow(del_y,2)));   //利用向量求夹角的cos，法向量设为(0,1)

            double angle_error = acos(cos_theta);   //反解出角度(弧度），并进行二次区分
            double angular_z;

            if(del_x>0){
                angle_error = -angle_error;
            }

            angular_z = pid.compute(angle_error);    //pid参数也要调
            angular_z = std::min(std::max(angular_z, -max_angular_speed), max_angular_speed);

            if(abs(angle_error) < 0.1) angular_z = 0.0;

            // 发布控制指令
            geometry_msgs::Twist cmd;

            if(isstop){
                cmd.linear.x = 0.0;
                cmd.angular.z = 0.0;
            }
            else{
                cmd.linear.x = normal_speed_linear_x;
                cmd.angular.z = angular_z;//yaw角逆时针为正方向               
            }

            cmd_vel_pub.publish(cmd);

            ROS_INFO("linear_x = %lf, angular_z(l+,r-) = %lf", cmd.linear.x, cmd.angular.z);//调试用
            // ROS_INFO("kp = %lf,ki = %lf,kd = %lf",Kp,Ki,Kd);
            ROS_INFO("theta:%lf",angle_error);
        } 

    }

    void publishSlowVel() {
        geometry_msgs::Twist cmd;
        if(left_entrance){
            cmd.linear.x = noline_speed_linear_x;
            cmd.angular.z = noline_speed_yaw;            
        }
        else{
            cmd.linear.x = noline_speed_linear_x;
            cmd.angular.z = -noline_speed_yaw; 
        }

        cmd_vel_pub.publish(cmd);
    }
};
}
