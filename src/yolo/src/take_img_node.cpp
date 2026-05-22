//#include "ros/ros.h"
//#include "opencv2/opencv.hpp"
//#include "iostream"
//#include "string"
//#include "unistd.h"
//#include "stdlib.h"
//#include <signal.h>
//#include <std_msgs/Int8.h>
//
//using namespace std;
//using namespace cv;
//
//// 移植更改此处路径
//string writePath = "/ucar/gao/ucar_ws/src/yolo/img/";
//
//string img_txt_save = writePath + "detect.txt";
//string img_clean_path = writePath + "*.jpg";
//FILE *fp;
//VideoCapture cap;
//Mat img;
//int flag_img_unique[100];
//
//void mySigintHandler(int sig)
//{
//  // All the default sigint handler does is call shutdown()
//  ros::shutdown();
//}
//
//
//// 拍照
//void take_img_callback(const std_msgs::Int8& msg){
//    /*      十位:（2～6）分别代表BCDEF，个位:表示第几张
//     * B区： 21: B1 （B区第一张）
//     * C区： 32: C2 （C区第二张）
//     * D区： 同理
//     * E区： 同理
//     * F区： 同理
//     *      即传入20～69数据才有效，每个区域最多十张照片
//     */
//    if(msg.data / 10 >= 2 && msg.data / 10 <= 6)
//    {
//        if(cap.open(0)) ROS_INFO("cap open!");
//        else perror("cap open error");
//        cap.set(CAP_PROP_FPS, 30);//帧率 帧/秒
//        cap.set(CAP_PROP_FRAME_WIDTH, 1920);
//        cap.set(CAP_PROP_FRAME_HEIGHT, 1080);
//        ROS_INFO("width=%.2f, height=%.2f, FPS=%.2f",cap.get(CAP_PROP_FRAME_WIDTH), \
//            cap.get(CAP_PROP_FRAME_HEIGHT), cap.get(CAP_PROP_FPS));
//
//        if(cap.read(img)) ROS_INFO("cap read!");
//        else perror("cap read error");
//
//        string img_name;
//        img_name.push_back((char)(msg.data / 10 + 'B' - 2));
//        img_name.push_back((char)(msg.data % 10 + '0'));
//
//        if(imwrite(writePath + img_name +".jpg", img)) ROS_INFO("save to %s%s.jpg", writePath.c_str(), img_name.c_str());
//        else perror("cap write error");
//
//        cap.release();
//        fp = fopen(img_txt_save.c_str(), "a");
//        // 考虑的是每张照片不会重复
//        if(flag_img_unique[msg.data] == 0)
//        {
//            fprintf(fp, "%s%s.jpg\n", writePath.c_str(), img_name.c_str());
//            flag_img_unique[msg.data] = 1;
//        }
//        fclose(fp);
//    }
//    else
//    {
//        ROS_INFO("Non-standard data: %d， the data must be 20 to 69", msg.data);
//    }
//}
//
//int main(int argc, char** argv)
//{
//    // setlocale(LC_ALL,"");
//    ros::init(argc, argv, "take_img_node");
//    ros::NodeHandle nh; // 该类封装了 ROS 中的一些常用功能
//
//    ROS_INFO("take_img_node Init success!!!");
//
//    ros::Subscriber take_img_sub = nh.subscribe("take_img", 10, take_img_callback);
//
//    ros::Rate loop_rate(100); //频率为100hz
//
//    // 创建一个用于写入的空文件。如果文件名称与已存在的文件相同，则会删除已有文件的内容，文件被视为一个新的空文件
//    string img_txt_save = writePath + "detect.txt";
//    fp = fopen(img_txt_save.c_str(), "w");
//    // 开始前先清空txt
//    fclose(fp);
//
//    // 清空img
//    system(("sudo rm -rf " + img_clean_path).c_str());
//
//    while(ros::ok())
//    {
//        signal(SIGINT, mySigintHandler);
//
//        ros::spinOnce();
//        loop_rate.sleep(); //配合执行频率，sleep一段时间，然后进入下一个循环。
//    }
//    exit(0);
//}
#include "ros/ros.h"
#include "opencv2/opencv.hpp"
#include "iostream"
#include "string"
#include "unistd.h"
#include "stdlib.h"
#include <signal.h>
#include <std_msgs/Int8.h>
#include <termio.h>
#include <cv_bridge/cv_bridge.h>


using namespace std;
using namespace cv;

//话题名：/ucar_camera/image_raw
// 移植更改此处路径
string writePath = "/home/iflytek/Pictures/";
string filename = "/home/iflytek/Pictures/output.avi"; // 修改为保存的路径
bool is_recording = false;
VideoWriter outputVideo;


VideoCapture cap;
Mat img;
int cnt;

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

    if (imwrite(writePath + img_name + ".jpg", img)){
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
        namedWindow("photo",WINDOW_NORMAL);
        resizeWindow("photo",768,432);
        imshow("photo",img);

        char img_name[512];
        // string img_name = to_string(cnt++);
        sprintf(img_name, "%06d", cnt++);

        if (imwrite(writePath + img_name + ".jpg", img)){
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
    ros::init(argc, argv, "data_get_node");
    ros::NodeHandle nh;

    ROS_INFO("data_get_node Init success!!!!!");

    img_sub_ = nh.subscribe("/ucar_camera/image_raw",10,imageRgbCallback);
    ros::Subscriber data_get_sub = nh.subscribe("data_get", 10, data_get_callback);

    ros::Rate loop_rate(100);

    ROS_INFO("按键控制：空格=拍照，r=开始录像，s=停止录像，q=退出");

    while (ros::ok())
    {
        if(!imageRgbRaw.empty()){
            if (is_recording) {
                outputVideo.write(imageRgbRaw);
            }

            namedWindow("image_raw",WINDOW_NORMAL);
            resizeWindow("image_raw",640,360);
            imshow("image_raw",imageRgbRaw);
        }

        int key = scanKeyboard();
        if (key == 32) { // 空格
            take_img(imageRgbRaw);
        } else if (key == 'r') {
            if (!is_recording) {
                string timestamped_filename = filename;
                outputVideo.open(timestamped_filename, VideoWriter::fourcc('D', 'I', 'V', 'X'), 30.0, Size(1920, 1080));
                if (outputVideo.isOpened()) {
                    is_recording = true;
                    ROS_INFO("开始录制视频：%s", filename.c_str());
                } else {
                    ROS_ERROR("打开视频文件失败！");
                }
            } else {
                ROS_INFO("已经在录制中...");
            }
        } else if (key == 's') {
            if (is_recording) {
                is_recording = false;
                outputVideo.release();
                ROS_INFO("停止录制，视频已保存到：%s", filename.c_str());
            } else {
                ROS_INFO("当前未在录制状态");
            }
        } else if (key == 'q') {
            if (is_recording) {
                outputVideo.release();
                ROS_INFO("已停止录制并退出");
            }
            break;
        }

        waitKey(1);
        ros::spinOnce();
        loop_rate.sleep();
    }

    return 0;
}

