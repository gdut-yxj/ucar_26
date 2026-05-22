#include "ros/ros.h"
#include "opencv2/opencv.hpp"
#include "iostream"
#include "string"
#include "unistd.h"
#include "stdlib.h"
#include <std_msgs/Int8.h>
#include <termio.h>
#include <cv_bridge/cv_bridge.h>


using namespace std;
using namespace cv;

//话题名：/ucar_camera/image_raw
// 移植更改此处路径
string writePath = "/home/iflytek/Pictures/";
string filename = "/home/iflytek/Pictures/output.avi"; // 修改为保存的路径

VideoCapture cap;
Mat img;
int cnt = 0;

ros::Subscriber img_sub_;
cv::Mat imageRgbRaw;


void mySigintHandler(int sig)
{
    // All the default sigint handler does is call shutdown()
    ros::shutdown();
}

// 读取键盘状态,返回值是该键的ASCII码值
int scanKeyboard()
{
    int in = 0;
    struct termios new_settings;
    struct termios stored_settings;

    fd_set rfds;
    struct timeval tv;
    //获取终端属性，并用于后续重新恢复终端
    tcgetattr(0, &stored_settings);
    new_settings = stored_settings;

    //使终端输入为非阻塞
    new_settings.c_lflag &= (~ICANON);
    new_settings.c_cc[VTIME] = 0;
    new_settings.c_cc[VMIN] = 0;    //不需要等待输入
//    tcgetattr(0, &stored_settings);
    //应用新的终端属性
    tcsetattr(0, TCSANOW, &new_settings);

    FD_ZERO(&rfds);
    FD_SET(STDIN_FILENO, &rfds);
    tv.tv_sec = 0;
    tv.tv_usec = 0.01; //设置等待超时时间

    //检测键盘是否有输入
    if(select(STDIN_FILENO+1,&rfds,NULL,NULL,&tv)>0){
        in = getchar();
    }

    tcsetattr(0, TCSANOW, &stored_settings);

    return in;
}


void take_img()
{
    if (cap.open(0,CAP_V4L2)){
        ROS_INFO("cap open!");
    }else{
        perror("cap open error");
    }
    cap.set(CAP_PROP_FPS, 30); // 帧率 帧/秒
    cap.set(CAP_PROP_FRAME_WIDTH, 1920);
    cap.set(CAP_PROP_FRAME_HEIGHT, 1080);
    ROS_INFO("width=%.2f, height=%.2f, FPS=%.2f", cap.get(CAP_PROP_FRAME_WIDTH),
             cap.get(CAP_PROP_FRAME_HEIGHT), cap.get(CAP_PROP_FPS));

    if (cap.read(img)){
        ROS_INFO("cap read!");
    }else{
        perror("cap read error");
    }
    cv::cvtColor(img, img, cv::COLOR_BGR2RGB);
    char img_name[512];
    // string img_name = to_string(cnt++);
    sprintf(img_name, "%06d", cnt++);

    if (imwrite(writePath + "0705_" + img_name + ".jpg", img)){
        ROS_INFO("save to %s%s.jpg", writePath.c_str(), img_name);
    }else{
        perror("cap write error");
    }
    cap.release();
}

void take_img(Mat &frame)
{
    if(!frame.empty()){
//        cv::cvtColor(frame, img, cv::COLOR_BGR2RGB);
        img = frame;
        // namedWindow("photo",WINDOW_NORMAL);
        // resizeWindow("photo",768,432);
        // imshow("photo",img);

        char img_name[512];
        // string img_name = to_string(cnt++);
        sprintf(img_name, "%06d", cnt++);

        if (imwrite(writePath + "0708_" + img_name + ".jpg", img)){
            ROS_INFO("save to %s%s.jpg", writePath.c_str(), img_name);
        }else{
            perror("photo write error");
        }
    }else{
        ROS_INFO("photo is empty");
    }

}

// 拍照
void data_get_callback(const std_msgs::Int8 &msg)
{
    if (msg.data == 1)
    {
        take_img();
    }
    else
    {
        ROS_INFO("Non-standard data: %d, the data must be 1", msg.data);
    }
}

void imageRgbCallback(const sensor_msgs::ImageConstPtr& msg)
{
    try
    {
        cv_bridge::CvImagePtr cv_ptr_compressed = cv_bridge::toCvCopy(msg,sensor_msgs::image_encodings::BGR8);
        imageRgbRaw = cv_ptr_compressed->image;

        //cout<<"cv_ptr_compressed: "<<cv_ptr_compressed->image.cols<<" h: "<<cv_ptr_compressed->image.rows<<endl;
    }
    catch (cv_bridge::Exception& e)
    {
        ROS_ERROR("Could not convert from '%s' to 'bgr8'.", msg->encoding.c_str());
    }

}

int main(int argc, char **argv)
{
    // setlocale(LC_ALL,"");
    bool start_recording = false;
    ros::init(argc, argv, "data_get_node");
    ros::NodeHandle nh; // 该类封装了 ROS 中的一些常用功能

    ROS_INFO("data_get_node Init success!!!!!");
    img_sub_ = nh.subscribe("/ucar_camera/image_raw",10,imageRgbCallback);

    ros::Subscriber data_get_sub = nh.subscribe("data_get", 10, data_get_callback);

    ros::Rate loop_rate(100); // 频率为100hz

    ROS_INFO("Press the space to record video.");

    VideoWriter outputVideo;
    namedWindow("image_raw",WINDOW_NORMAL);
    resizeWindow("image_raw",640,360);
    while (ros::ok())
    {
        if(!imageRgbRaw.empty()){
            imshow("image_raw",imageRgbRaw);

            if(start_recording){
                outputVideo.write(imageRgbRaw);
            }

 	    // namedWindow("image_raw",WINDOW_NORMAL);
        //     resizeWindow("image_raw",640,360);
        //     imshow("image_raw",imageRgbRaw);

//            imwrite("/home/iflytek/Pictures/image_raw.png",imageRgbRaw);
//            waitKey(1);
//            ROS_INFO("get image");
        }
//        signal(SIGINT, mySigintHandler);

            int key = scanKeyboard();
        if (key == 32) { // 空格
            take_img(imageRgbRaw);
        } else if (key == 'r') {
            if (!start_recording) {
                string timestamped_filename = filename;
                outputVideo.open(timestamped_filename, VideoWriter::fourcc('D', 'I', 'V', 'X'), 30.0, Size(1920, 1080));
                if (outputVideo.isOpened()) {
                    start_recording = true;
                    ROS_INFO("开始录制视频：%s", filename.c_str());
                } else {
                    ROS_ERROR("打开视频文件失败！");
                }
            } else {
                ROS_INFO("已经在录制中...");
            }
        } else if (key == 's') {
            if (start_recording) {
                start_recording = false;
                outputVideo.release();
                ROS_INFO("停止录制，视频已保存到：%s", filename.c_str());
            } else {
                ROS_INFO("当前未在录制状态");
            }
        } else if (key == 'q') {
            if (start_recording) {
                outputVideo.release();
                ROS_INFO("已停止录制并退出");
            }
            break;
        }

        // namedWindow("photo",WINDOW_NORMAL);
        // resizeWindow("photo",768,432);
        // imshow("photo",img);
        waitKey(1);
        ros::spinOnce();
        loop_rate.sleep(); // 配合执行频率，sleep一段时间，然后进入下一个循环。
    }
    exit(0);
}

