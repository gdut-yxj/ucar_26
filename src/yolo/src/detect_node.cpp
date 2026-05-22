#include "ros/ros.h"
#include "stdio.h"
#include "stdlib.h"
#include "unistd.h"
#include "cJSON.h" 
#include "sys/types.h"
#include "sys/stat.h"
#include "fcntl.h"
#include "string"
#include <signal.h>
#include <std_msgs/Int8.h>
#include <std_msgs/Int8MultiArray.h>

using namespace std;

#define BUF_SIZE 100*1024
#define CLASS_SIZE 100  // 识别类别总数
#define AREA_SIZE 5     // 5个区域，分别是BCDEF五个区域

// yolo4-tiny相关配置路径(注意不要有空格)
string darknet_path = "~/2023xf/2023car/src/darknet/";
string yolo_data = darknet_path + "cfg/coco.data";
string yolo_cfg = darknet_path + "cfg/yolov4-tiny.cfg";
string yolo_weight = darknet_path + "backup/yolov4-tiny.weights";
string thresh = "0.5";

//读取识别的照片以及结果输出路径(注意不要有空格)
string save_path = "/home/yu/2023xf/2023car/src/yolo/img/";
string json_file = save_path + "results.json";
string img_txt = save_path + "detect.txt";

// 储存各区域识别信息
struct 
{
    int class_num[CLASS_SIZE];
    int class_size;
    char area;
}Area[AREA_SIZE];

char buf[BUF_SIZE];
bool detect_flag = false;

ros::Publisher detect_pub;
std_msgs::Int8MultiArray Area_msg;

void mySigintHandler(int sig)
{
  // All the default sigint handler does is call shutdown()
  ros::shutdown();
}

void detect_start_callback(const std_msgs::Int8& msg){
    ROS_INFO("Information received : %d", msg.data);
    if(msg.data == 1) detect_flag = true;
}

int detect()
{
    ROS_INFO("Detection is beginning...");
    // 启动yolo检测照片，检测detect.txt里面记录的jpg，并把结果输出到json文件
    system((darknet_path + "darknet detector test " + yolo_data + " " + yolo_cfg + " " + yolo_weight + " -dont_show -ext_output -out " + json_file + " < " + img_txt + " -thresh " + thresh).c_str());
    puts("");
    ROS_INFO("Detection has ended!");
    puts("");

    // 开始解析json文件
    int fd = open(json_file.c_str(), O_RDWR);
	if(fd < 0)
	{
		perror("open fail\n");
		return -1;
	}
    int ret = read(fd, buf, BUF_SIZE);
    if(ret == -1)
    {
        perror("read error\n");
        return -1;
    }
    close(fd);

    cJSON *root = cJSON_Parse(buf);
    if(!root) {
        printf("no json\n");
        return -1;
    }
    int img_size = cJSON_GetArraySize(root);
    printf("Enter the number of imgs:%d\n", img_size);
    for(int i = 0; i < img_size; i++)
    {
        cJSON *frame = cJSON_GetArrayItem(root, i);
        if(frame != NULL && frame->type == cJSON_Object)
        {
            // 处理分开各个区域的识别结果
            cJSON *file_name = cJSON_GetObjectItem(frame, "filename");
            cJSON *obj = cJSON_GetObjectItem(frame, "objects");
            if(obj != NULL && obj->type == cJSON_Array && file_name != NULL && file_name->type == cJSON_String)
            {
                string str_f = file_name->valuestring;
                printf("%s\n", str_f.c_str());
                // 判断倒数第6个元素就可以
                char *temp = (char *)str_f.substr(str_f.size() - 6, 1).c_str();
                // printf("%d\n", *temp - 'B');
                
                int img_class_num = cJSON_GetArraySize(obj); 

                Area[*temp - 'B'].class_size = img_class_num;

                printf("The %dth img has %d classes : ", i + 1, img_class_num);
                for(int j = 0; j < img_class_num; j++)
                {
                    cJSON *obj_class = cJSON_GetArrayItem(obj, j);
                    if(obj_class != NULL && obj_class->type == cJSON_Object)
                    {
                        cJSON *class_id = cJSON_GetObjectItem(obj_class, "class_id");
                        if(class_id != NULL && class_id->type == cJSON_Number)
                        {
                            printf("%d ", class_id->valueint);
                            Area[*temp - 'B'].class_num[class_id->valueint]++;
                        }
                        cJSON *class_name = cJSON_GetObjectItem(obj_class, "name");
                        if(class_name != NULL && class_name->type == cJSON_String)
                        {
                            printf("%s, ", class_name->valuestring);
                        }
                        
                    }
                }
                puts("");
            }
        }
    }
    for(int l = 0; l < AREA_SIZE; l++)
    {
        printf("------------Area %c ------------\n", 'B' + l);
        for(int k = 0; k < CLASS_SIZE; k++)
        {
            if(Area[l].class_num[k] != 0)
            {
                printf("class_id:%d has %d\n", k, Area[l].class_num[k]);
            }
        }
        printf("--------------------------------\n");
    }
}


void judge_resluts()
{
    

}

void msg_detect_result()
{
    // 要发送AREA_SIZE+2 个元素，第一个判断信息是否有效，1：有效，BCDE分别是第1～4，F房间要占两个数据第5～7，哪种及数量
    Area_msg.data.resize(AREA_SIZE + 2);
    Area_msg.data[0] = 1;
    for(int ii = 1; ii < AREA_SIZE + 1; ii++)
    {
        
        if(ii <= 4)
        {
            Area_msg.data[ii] = 1;
        }
        else
        {
            Area_msg.data[ii] = 1;
            Area_msg.data[ii + 1] = 1;
        }
    }
    
}

int main(int argc, char** argv)
{
    // setlocale(LC_ALL,"");
    ros::init(argc, argv, "detect_node");
    ros::NodeHandle nh; // 该类封装了 ROS 中的一些常用功能

    ROS_INFO("detect_node Init success!!!");
    
    ros::Subscriber take_img_sub = nh.subscribe("detect_start", 10, detect_start_callback);
    detect_pub = nh.advertise<std_msgs::Int8MultiArray>("detect_results", 10);
    ros::Rate loop_rate(100); //频率为100hz

    while(ros::ok()) 
    {
        // ROS_INFO("receiving...");
        signal(SIGINT, mySigintHandler);
        if(detect_flag)
        {
            detect_flag = false;
            // 获取到识别结果
            if(detect() == -1) exit(-1);
            // 判断区域类型
            judge_resluts();
            // 装载要发送的信息
            msg_detect_result();
        }
        // 发布信息
        detect_pub.publish(Area_msg);
        ros::spinOnce();
        loop_rate.sleep(); //配合执行频率，sleep一段时间，然后进入下一个循环。
    }
    exit(0);
}



